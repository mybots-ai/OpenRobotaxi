"""mybots-ros2: MyBots Studio recordings on ROS 2.

  export   a recording -> a ROS 2 bag (MCAP). Offline; needs no ROS install and no GPU.
  live     follow a run that is being recorded and publish it on ROS 2 (needs ROS 2 Jazzy rclpy; reads only)."""
from __future__ import annotations

import argparse
import json
import sys
from dataclasses import asdict
from pathlib import Path

from .plan import Options
from .reader import RecordingError


def _print(report):
    print(f"wrote {report.output}")
    print(f"scene time {report.t_first_ns} .. {report.t_last_ns} ns "
          f"({(report.t_last_ns - report.t_first_ns) / 1e9:.3f} s); all stamps are scene time")
    print("topics:")
    for t, d in report.topics.items():
        print(f"  {t:52s} {d['type']:32s} {d['messages']:6d}{'  latched' if d['latched'] else ''}")
    print("frames:")
    for f in report.frames:
        print(f"  {f['parent']:22s} -> {f['child']:28s} {f['kind']:8s} {f['note']}")
    for cid, c in report.cameras.items():
        ci, e = c["camera_info"], c["camera_info_error"]
        state = "not published" if not ci["published"] else ("exact" if ci["exact"] else "APPROXIMATION")
        print(f"camera {cid}: {c['model']} -> CameraInfo {ci['distortion_model'] or '-'}: {state}"
              + (f" (max {e['max_px']:.2e} px, rms {e['rms_px']:.2e} px over the image)" if e.get("max_px") is not None else ""))
    if report.qos_overrides:
        print(f"play:  FASTRTPS_DEFAULT_PROFILES_FILE={report.fastdds_player} \\\n"
              f"           ros2 bag play {report.output} --qos-profile-overrides-path {report.qos_overrides}")
        print("       (subscribers: use_sim_time:=true; without the QoS file rosbag2 can drop messages in a burst)")
    if report.warnings:
        print("notes:")
        for w in report.warnings:
            print(f"  - {w}")


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(prog="mybots-ros2", description=__doc__)
    sub = ap.add_subparsers(dest="cmd", required=True)
    ex = sub.add_parser("export", help="recording directory -> ROS 2 bag (MCAP)")
    ex.add_argument("recording_dir")
    ex.add_argument("-o", "--output", required=True, help="output .mcap file")
    ex.add_argument("--image-transport", choices=("raw", "compressed"), default="raw",
                    help="raw: sensor_msgs/Image rgb8 (default); compressed: sensor_msgs/CompressedImage holding the "
                         "recorded PNG/JPEG file bytes unchanged")
    ex.add_argument("--deskew", action="store_true",
                    help="also export de-skewed clouds (the recording's deskew_to_map) on their own topic")
    ex.add_argument("--deskew-frame", choices=("sensor", "map"), default=None,
                    help="sensor (default): .../points_deskewed, float32, sensor frame, as if every point had been "
                         "captured at header.stamp = scan start; map: .../points_deskewed_map, float64, the function's "
                         "output unchanged. Giving this option turns --deskew on")
    ex.add_argument("--camera-info-max-error-px", type=float, default=0.5,
                    help="do not publish a CameraInfo that misrepresents the recorded lens by more than this (default 0.5)")
    ex.add_argument("--sensors", help="comma-separated sensor ids (default: all)")
    ex.add_argument("--compression", choices=("zstd", "lz4", "none"), default="zstd")
    ex.add_argument("--report", help="also write the export report as JSON to this file")
    ex.add_argument("--force", action="store_true", help="overwrite an existing output file")
    ex.add_argument("--no-qos-overrides", action="store_true",
                    help="do not write <out>.qos_overrides.yaml and <out>.fastdds_player.xml (the two files for `ros2 bag play`)")
    lv = sub.add_parser("live", help="follow a run directory while it is recorded and publish it on ROS 2 (read-only)")
    lv.add_argument("run_dir")
    lv.add_argument("--image-transport", choices=("raw", "compressed"), default="raw")
    lv.add_argument("--deskew", action="store_true")
    lv.add_argument("--deskew-frame", choices=("sensor", "map"), default=None)
    lv.add_argument("--camera-info-max-error-px", type=float, default=0.5)
    lv.add_argument("--sensors", help="comma-separated sensor ids (default: all)")
    lv.add_argument("--wait-start", type=float, default=30.0, help="seconds to wait for the run to appear (default 30)")
    lv.add_argument("--poll", type=float, default=0.02, help="seconds between looks at the run directory (default 0.02)")
    lv.add_argument("--stall-timeout", type=float, default=None,
                    help="format 1 only (no pose track): wall seconds after which a sensor that shows nothing new stops "
                         "holding the others back; its later messages are published late. Formats 2 and 3 publish each "
                         "topic as soon as its data is complete, so no sensor holds another back and this has no effect")
    lv.add_argument("--max-idle", type=float, default=None,
                    help="stop when nothing new appears for this many wall seconds (a crashed run never closes)")
    lv.add_argument("--qos-depth", type=int, default=10, help="keep-last depth of the data publishers (default 10)")
    lv.add_argument("--qos-keep-all", action="store_true",
                    help="keep-all history: a slow reliable subscriber slows this publisher (never the run) instead of "
                         "losing messages")
    lv.add_argument("--wait-subscribers", type=float, default=0.0,
                    help="before the first data message, wait up to this many seconds until every data topic has a subscriber")
    lv.add_argument("--publish-log", help="write one JSON line per published message (topic, scene time, wall time)")
    lv.add_argument("--linger", type=float, default=2.0, help="seconds to stay up after the run closed (default 2)")
    lv.add_argument("--allow-lan", action="store_true",
                    help="do not force ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST (default: topics stay on this machine)")
    a = ap.parse_args(argv)
    if a.cmd == "live":
        from . import live
        opt = Options(image_transport=a.image_transport, deskew=a.deskew or a.deskew_frame is not None,
                      deskew_frame=a.deskew_frame or "sensor", camera_info_max_error_px=a.camera_info_max_error_px,
                      sensors=a.sensors.split(",") if a.sensors else None)
        return live.run(a.run_dir, opt, wait_start=a.wait_start, poll=a.poll, stall_timeout=a.stall_timeout,
                        qos_depth=a.qos_depth, keep_all=a.qos_keep_all, publish_log=a.publish_log, linger=a.linger,
                        allow_lan=a.allow_lan, max_idle=a.max_idle, wait_subscribers=a.wait_subscribers,
                        log=lambda m: print(m, file=sys.stderr, flush=True))
    from .export import export
    out = Path(a.output)
    if out.exists() and not a.force:
        print(f"error: {out} exists (use --force to overwrite)", file=sys.stderr)
        return 2
    opt = Options(image_transport=a.image_transport, deskew=a.deskew or a.deskew_frame is not None,
                  deskew_frame=a.deskew_frame or "sensor", camera_info_max_error_px=a.camera_info_max_error_px,
                  compression=a.compression, sensors=a.sensors.split(",") if a.sensors else None)
    tmp = out.with_name(out.name + ".part")
    try:
        qos = None if a.no_qos_overrides else out.with_suffix(".qos_overrides.yaml")
        report = export(a.recording_dir, tmp, opt, qos_overrides=qos)
    except (RecordingError, ValueError) as e:
        tmp.unlink(missing_ok=True)
        print(f"error: {e}", file=sys.stderr)
        return 1
    tmp.replace(out)
    report.output = str(out)
    _print(report)
    if a.report:
        Path(a.report).write_text(json.dumps(asdict(report), indent=1) + "\n")
    return 0


if __name__ == "__main__":
    sys.exit(main())
