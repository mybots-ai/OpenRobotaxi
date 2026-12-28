"""Recording -> ROS 2 bag (MCAP). See docs/ROS2_ADAPTER.md for the topic, frame and time conventions.

Time: every header.stamp, every /clock value and every MCAP log time is SCENE time (integer nanoseconds). No wall time
is written anywhere, so the same recording and options give the same file, byte for byte.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Dict, List, Optional

from . import messages as M, naming as N
from .bag import FASTDDS_PLAYER_XML, BagWriter, qos_overrides_yaml
from .plan import EXPORT_SCHEMA, Item, O_CLOCK, O_LATCHED, Options, Plan, _json, select_streams  # noqa: F401
from .reader import RecordingError, load


@dataclass
class Report:
    output: str
    topics: Dict[str, dict] = field(default_factory=dict)
    frames: List[dict] = field(default_factory=list)
    cameras: Dict[str, dict] = field(default_factory=dict)
    lidars: Dict[str, dict] = field(default_factory=dict)
    warnings: List[str] = field(default_factory=list)
    t_first_ns: Optional[int] = None
    t_last_ns: Optional[int] = None
    qos_overrides: Optional[str] = None     # path of the QoS override file for `ros2 bag play` (None: not written)
    fastdds_player: Optional[str] = None    # path of the Fast DDS player profile (50 ms heartbeat), written with it


def export(recording_dir, output, opt: Optional[Options] = None, qos_overrides=None) -> Report:
    """qos_overrides: path for the bag's QoS override file (rosbag2 --qos-profile-overrides-path); None = none."""
    plan = Plan(opt)                                        # checks the options
    opt = plan.opt
    rec = load(recording_dir)
    streams = select_streams(rec, opt)
    if rec.t_first_ns is None:
        raise RecordingError("the recording holds no frames, poses or events: nothing to export")
    for s in streams:                                       # naming problems (duplicate topics, bad names) stop here,
        plan.add_stream(s)                                  # before any file is created
    plan.declare_clock()
    t0 = rec.t_first_ns
    report = Report(output=str(output), t_first_ns=rec.t_first_ns, t_last_ns=rec.t_last_ns)

    items: List[Item] = [plan.static_item(t0)]
    twist = {e.t_ns: e for e in rec.events}
    for t in rec.poses.times_ns:
        items += plan.pose_items(t, rec.poses.pose_at(t), twist.get(t))
    for s in streams:
        items += plan.latched_items(s, t0)
        for f in s.frames:
            items += plan.frame_items(s, f, rec.poses)
        doc = dict(topics=plan.sensor_topics[s.id], frames=len(s.frames))
        if s.type == "camera":
            ld = plan.lens_doc(s)
            report.cameras[s.id] = dict(doc, frame_id=ld["frame_id"], model=s.camera.kind, camera_info=ld["camera_info"],
                                        camera_info_error=ld["camera_info_error"])
        else:
            report.lidars[s.id] = dict(doc, scans=len(s.frames), frame_id=N.sensor_frame(s.id), anomalies=s.anomalies,
                                       deskewed=bool(plan.deskew_on.get(s.id)), deskew_frame=opt.deskew_frame,
                                       has_point_time="t_offset_ns" in s.point_columns)
    info = plan.recording_info(rec)
    report.warnings = list(info["warnings"])
    _, report.frames = plan.static_transforms(t0)
    items.append(Item(t0, O_LATCHED, N.RECORDING_INFO, lambda: M.string(_json(info))))
    # /clock: every scene time that appears in the bag (stamps and log times), plus every control tick of the run
    stamps = {i.t_log for i in items} | {i.t_stamp for i in items if i.t_stamp is not None} | {e.t_ns for e in rec.events}
    items += [Item(t, O_CLOCK, N.CLOCK, lambda t=t: M.clock(t)) for t in sorted(stamps)]

    bag = BagWriter(output, opt.compression)
    for topic, (typ, latched) in plan.topics.items():
        bag.add_topic(topic, typ, latched=latched)
    # same log time and kind on different topics (sensors whose frames end together): by topic name, as live does
    order = sorted(range(len(items)), key=lambda k: (items[k].t_log, items[k].order, items[k].topic, k))
    for k in order:
        bag.write(items[k].topic, items[k].build(), items[k].t_log)
    bag.add_metadata("mybots.recording_info", {"json": _json(info)})
    counts = bag.counts()
    bag.close()
    report.topics = {t: dict(type=bag.types[t], messages=counts[t], latched=bag.latched[t]) for t in sorted(counts)}
    if qos_overrides is not None:
        from pathlib import Path
        Path(qos_overrides).write_text(qos_overrides_yaml({t: d["latched"] for t, d in report.topics.items()}))
        report.qos_overrides = str(qos_overrides)
        fd = Path(str(qos_overrides).replace(".qos_overrides.yaml", "") + ".fastdds_player.xml")
        fd.write_text(FASTDDS_PLAYER_XML)
        report.fastdds_player = str(fd)
    return report
