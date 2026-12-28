"""What a recording becomes on ROS 2: the topics, the static transforms and, for every pose, frame and scan, the
messages. The offline export (export.py) and the live publisher (live.py) both go through this module, so a live
message and an exported message of the same frame are the same message.

Time: every header.stamp and every log time is SCENE time (integer nanoseconds). See docs/ROS2_ADAPTER.md.
"""
from __future__ import annotations

import hashlib
import json
from dataclasses import dataclass, field
from typing import Callable, Dict, List, NamedTuple, Optional, Tuple

import numpy as np

from mybots_runtime import frames, profile_verification

from . import __version__, camera_info as ci_mod, messages as M, naming as N
from .reader import CameraFrame, EventTick, Frame, LidarScan, Pose, PoseTrack, Recording, RecordingError, SensorStream, fmt

EXPORT_SCHEMA = "mybots.ros2_export/2"
# order of messages that share one log time (a bag is written, and live messages are published, in this order)
O_CLOCK, O_STATIC, O_LATCHED, O_TF, O_ODOM, O_DATA, O_INFO, O_DESKEW = range(8)


@dataclass
class Options:
    image_transport: str = "raw"            # raw (sensor_msgs/Image rgb8) | compressed (sensor_msgs/CompressedImage)
    deskew: bool = False                    # also publish de-skewed clouds on their own topic
    deskew_frame: str = "sensor"            # sensor (float32, as if all points were captured at scan start) | map (float64)
    camera_info_max_error_px: float = 0.5   # a CameraInfo that misrepresents the lens by more is not published
    compression: str = "zstd"
    sensors: Optional[List[str]] = None     # default: all

    def check(self):
        if self.image_transport not in ("raw", "compressed"):
            raise ValueError("image_transport must be raw or compressed")
        if self.deskew_frame not in ("sensor", "map"):
            raise ValueError("deskew_frame must be sensor or map")


class Item(NamedTuple):
    t_log: int                      # scene time at which the message is complete (bag log time, live publish order)
    order: int
    topic: str
    build: Callable[[], dict]
    t_stamp: Optional[int] = None   # header.stamp when it differs from t_log (lidar: scan start)


def _json(obj) -> str:
    return json.dumps(obj, sort_keys=True, separators=(",", ":"))


def verification_table() -> dict:
    """Which verification table the export looked at (recordings do not store the status)."""
    f = profile_verification.FILE
    try:
        raw = f.read_bytes()
        doc = json.loads(raw)
        return dict(file="data/" + f.name, schema=doc.get("schema"), created=doc.get("created"), isaac_sim=doc.get("isaac_sim"),
                    sha256=hashlib.sha256(raw).hexdigest())
    except (OSError, ValueError):
        return dict(file="data/" + f.name, schema=None, created=None, isaac_sim=None, sha256=None)


def verification(stream: SensorStream) -> dict:
    if stream.recorded_verification is not None:            # format 2: the status the run itself recorded
        r = stream.recorded_verification
        return dict(status=r.get("status"), reasons=list(r.get("reasons") or []),
                    looked_up="recorded in the manifest at run time (sensor_verification)",
                    table=stream.recorded_verification_table)
    src = dict(looked_up="at export (the recording does not store the status)", table=verification_table())
    v = profile_verification.verification(stream.profile.get("name", ""), stream.type)
    if v is None:
        return dict(status="not covered", reasons=["this profile is not in the verification table"], **src)
    return dict(status="verified" if v.get("verified") else "not verified", reasons=list(v.get("reasons") or []), **src)


class Plan:
    def __init__(self, opt: Optional[Options] = None):
        self.opt = opt or Options()
        self.opt.check()
        self.topics: Dict[str, Tuple[str, bool]] = {}           # topic -> (pkg/Type, latched), in declaration order
        self.streams: List[SensorStream] = []
        self.sensor_topics: Dict[str, dict] = {}
        self.cam: Dict[str, ci_mod.CameraInfoResult] = {}
        self.deskew_on: Dict[str, bool] = {}
        self._registry = N.TopicRegistry()
        for t, typ, latched in ((N.TF_STATIC, "tf2_msgs/TFMessage", True), (N.RECORDING_INFO, "std_msgs/String", True),
                                (N.TF, "tf2_msgs/TFMessage", False), (N.ODOMETRY, "nav_msgs/Odometry", False)):
            self.topics[t] = (typ, latched)

    def declare_clock(self):
        self.topics[N.CLOCK] = ("rosgraph_msgs/Clock", False)

    # ------------------------------------------------------------------------------------------------ streams
    def add_stream(self, s: SensorStream) -> List[str]:
        """Claim the sensor's topics (refused if another sensor has them) and declare the ones it will publish."""
        claimed = self._registry.claim(s.id, s.type, s.output_topic)
        before = set(self.topics)
        if s.type == "camera":
            N.optical_frame(s.id)
            res = self.cam[s.id] = ci_mod.build(s.camera, self.opt.camera_info_max_error_px)
            raw = self.opt.image_transport == "raw"
            img = claimed["image_raw"] if raw else claimed["image_compressed"]
            self.topics[img] = ("sensor_msgs/Image" if raw else "sensor_msgs/CompressedImage", False)
            self.topics[claimed["lens_model"]] = ("std_msgs/String", True)
            topics = dict(image=img, lens_model=claimed["lens_model"])
            if res.fields is not None:
                self.topics[claimed["camera_info"]] = ("sensor_msgs/CameraInfo", False)
                topics["camera_info"] = claimed["camera_info"]
        else:
            self.topics[claimed["points"]] = ("sensor_msgs/PointCloud2", False)
            self.topics[claimed["scan_info"]] = ("std_msgs/String", False)
            topics = dict(points=claimed["points"], scan_info=claimed["scan_info"])
            self.deskew_on[s.id] = bool(self.opt.deskew and not s.deskew_unavailable)
            if self.deskew_on[s.id]:
                key = "points_deskewed" if self.opt.deskew_frame == "sensor" else "points_deskewed_map"
                self.topics[claimed[key]] = ("sensor_msgs/PointCloud2", False)
                topics[key] = claimed[key]
        self.streams.append(s)
        self.sensor_topics[s.id] = topics
        return [t for t in self.topics if t not in before]

    def lens_doc(self, s: SensorStream) -> dict:
        res, topics = self.cam[s.id], self.sensor_topics[s.id]
        limit = self.opt.camera_info_max_error_px
        mx = res.error.get("max_px")
        return dict(
            sensor_id=s.id, frame_id=N.optical_frame(s.id), width=s.camera.width, height=s.camera.height, model=s.camera.kind,
            exact_model=s.camera.lens_model if s.camera.lens_model is not None else s.camera.projection_model,
            projection="mybots_runtime.sensors.projection.project(exact_model, points_optical) -> pixels of the image",
            lens_status=s.camera.lens_status,
            camera_info=dict(published=res.fields is not None, topic=topics.get("camera_info"), exact=res.exact,
                             distortion_model=(res.fields or {}).get("distortion_model"), d=(res.fields or {}).get("d"),
                             k=(res.fields or {}).get("k"), source=res.source,
                             not_published_reason=res.not_published_reason, opencv_note=res.opencv_note,
                             max_error_limit_px=limit, margin_to_limit_px=(limit - mx) if mx is not None else None,
                             beyond_90_deg=res.beyond_90),
            camera_info_error=res.error)

    def latched_items(self, s: SensorStream, t0: int) -> List[Item]:
        if s.type != "camera":
            return []
        doc = self.lens_doc(s)
        return [Item(t0, O_LATCHED, self.sensor_topics[s.id]["lens_model"], lambda d=doc: M.string(_json(d)))]

    # ------------------------------------------------------------------------------------------------ transforms
    def static_transforms(self, t0: int) -> Tuple[List[dict], List[dict]]:
        tfs = [M.transform(t0, N.MAP, N.ODOM, (0.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0))]
        doc = [dict(parent=N.MAP, child=N.ODOM, kind="static", note="identity: the exported motion is ground truth (no drift)"),
               dict(parent=N.ODOM, child=N.BASE_LINK, kind="dynamic", note="recorded ground-truth base_link pose, every recorded sample")]
        for s in sorted(self.streams, key=lambda x: x.id):
            e = s.extrinsic
            if s.type == "camera":
                q_body = M.camera_body_from_optical(e.q_wxyz)
                tfs.append(M.transform(t0, N.BASE_LINK, N.sensor_frame(s.id), e.xyz, q_body))
                tfs.append(M.transform(t0, N.sensor_frame(s.id), N.optical_frame(s.id), (0.0, 0.0, 0.0), frames.Q_MOUNT_TO_ROS_OPTICAL))
                doc.append(dict(parent=N.BASE_LINK, child=N.sensor_frame(s.id), kind="static", sensor=s.id,
                                note="camera body: +X forward, +Y left, +Z up"))
                doc.append(dict(parent=N.sensor_frame(s.id), child=N.optical_frame(s.id), kind="static", sensor=s.id,
                                note="camera optical: +Z forward, +X right, +Y down (images, CameraInfo)"))
            else:
                tfs.append(M.transform(t0, N.BASE_LINK, N.sensor_frame(s.id), e.xyz, e.q_wxyz))
                doc.append(dict(parent=N.BASE_LINK, child=N.sensor_frame(s.id), kind="static", sensor=s.id,
                                note="lidar: +X forward, +Y left, +Z up (points)"))
        return tfs, doc

    def static_item(self, t0: int) -> Item:
        tfs, _ = self.static_transforms(t0)
        return Item(t0, O_STATIC, N.TF_STATIC, lambda: M.tf_message(tfs))

    def pose_items(self, t: int, p: Pose, e: Optional[EventTick]) -> List[Item]:
        return [Item(t, O_TF, N.TF, lambda: M.tf_message([M.transform(t, N.ODOM, N.BASE_LINK, p.xyz, p.q_wxyz)])),
                Item(t, O_ODOM, N.ODOMETRY, lambda: M.odometry(t, N.MAP, N.BASE_LINK, p.xyz, p.q_wxyz,
                                                                e.v_long_mps if e else None, e.yaw_rate_rps if e else None))]

    # ------------------------------------------------------------------------------------------------ data
    def frame_items(self, s: SensorStream, f: Frame, poses: PoseTrack) -> List[Item]:
        T = self.sensor_topics[s.id]
        if s.type == "camera":
            assert isinstance(f, CameraFrame)
            fid, res = N.optical_frame(s.id), self.cam[s.id]
            if self.opt.image_transport == "raw":
                out = [Item(f.t_ns, O_DATA, T["image"], lambda: M.image(f.t_ns, fid, f.read_rgb()), f.t_ns)]
            else:
                out = [Item(f.t_ns, O_DATA, T["image"], lambda: M.compressed_image(f.t_ns, fid, f.file_format, f.read_bytes()), f.t_ns)]
            if res.fields is not None:
                out.append(Item(f.t_ns, O_INFO, T["camera_info"], lambda: M.camera_info(f.t_ns, fid, res.fields), f.t_ns))
            return out
        assert isinstance(f, LidarScan)
        fid = N.sensor_frame(s.id)

        def cloud():
            p = f.read_points()
            return M.point_cloud(f.scan_start_ns, fid, p.xyz, p.intensity, p.t_offset_ns, p.ring, p.channel)

        def info():
            d = dict(sensor_id=s.id, i=f.index, t_ns=f.t_ns, scan_start_ns=f.scan_start_ns, scan_end_ns=f.scan_end_ns,
                     delivered_t_ns=f.delivered_t_ns, n_points=f.n_points, collapsed=f.collapsed,
                     azimuth_max_slice_share=f.azimuth_max_slice_share, thinned=f.thinned,
                     skipped_before_t_ns=list(f.skipped_before_t_ns), pose_map=list(f.pose.xyz) + list(f.pose.q_wxyz),
                     incomplete=f.incomplete, coverage_gap_ns=f.coverage_gap_ns,
                     severely_thinned=f.severely_thinned,
                     insufficient_data=None if f.insufficient_data is None else list(f.insufficient_data),
                     pose_map_approximate=f.pose_map_approximate, pose_map_gap_m=pose_map_gap_m(f, poses),
                     **tf_at_stamp(f, poses))
            if f.thinned_provisional:           # live only: the flag is not final (the offline export is authoritative)
                d["thinned_provisional"] = True
            return M.string(_json(d))

        out = [Item(f.scan_end_ns, O_DATA, T["points"], cloud, f.scan_start_ns),
               Item(f.scan_end_ns, O_INFO, T["scan_info"], info)]
        if self.deskew_on.get(s.id) and not s.deskew_unavailable:
            if self.opt.deskew_frame == "map":
                def deskewed():
                    p = f.read_points()
                    return M.point_cloud_map(f.scan_start_ns, N.MAP, s.deskew_to_map(f, poses), p.intensity, p.t_offset_ns)
                out.append(Item(f.scan_end_ns, O_DESKEW, T["points_deskewed_map"], deskewed, f.scan_start_ns))
            else:
                def deskewed():
                    p = f.read_points()
                    xyz = sensor_frame_at_scan_start(s, f, poses, s.deskew_to_map(f, poses))
                    return M.point_cloud(f.scan_start_ns, fid, xyz, p.intensity, p.t_offset_ns)
                out.append(Item(f.scan_end_ns, O_DESKEW, T["points_deskewed"], deskewed, f.scan_start_ns))
        return out

    # ------------------------------------------------------------------------------------------------ notes, metadata
    def warnings(self, rec: Recording) -> List[str]:
        w = []
        if not rec.events:
            w.append("no events.jsonl: odometry twist is not recorded (twist covariance[0] = -1)")
        for s in sorted(self.streams, key=lambda x: x.id):
            T = self.sensor_topics[s.id]
            if s.type == "camera":
                res = self.cam[s.id]
                if res.fields is not None:
                    if not res.exact:
                        w.append(f"camera {s.id}: CameraInfo is an approximation ({res.fields['distortion_model']} for "
                                 f"{s.camera.kind}): max {res.error['max_px']:.4f} px, rms {res.error['rms_px']:.4f} px over the "
                                 f"image (limit {self.opt.camera_info_max_error_px} px); the exact model is on {T['lens_model']}")
                    if res.opencv_note:
                        w.append(f"camera {s.id}: {res.opencv_note}")
                else:
                    w.append(f"camera {s.id}: NO CameraInfo published: {res.not_published_reason}; "
                             f"the exact model is on {T['lens_model']}")
            else:
                if self.opt.deskew and s.deskew_unavailable:
                    w.append(f"lidar {s.id}: --deskew not applied: {s.deskew_unavailable}")
                an = s.anomalies or {}
                if s.anomalies is None:
                    w.append(f"lidar {s.id}: the recording has no RTX anomaly summary")
                for key, label in (("skipped", "skipped scan(s) (no message exists for them)"),
                                   ("incomplete", "incomplete scan(s) (RTX left a gap in the scan period; exported, "
                                                  "flagged in scan_info)"),
                                   ("collapsed", "collapsed scan(s) (exported, flagged in scan_info)"),
                                   ("severely_thinned", "severely thinned scan(s) (exported, flagged in scan_info)"),
                                   ("thinned", "thinned scan(s) (exported, flagged in scan_info)")):
                    if an.get(key):
                        extra = f" at t_ns {an.get('skipped_t_ns')}" if key == "skipped" else f" at index {an.get(key + '_indices')}"
                        w.append(f"lidar {s.id}: {an[key]} {label}{extra}")
                if an.get("bad_gaps"):
                    w.append(f"lidar {s.id}: {len(an['bad_gaps'])} bad gap(s): {an['bad_gaps']}")
                prim = s.meta.get("rtx_prim")
                if isinstance(prim, dict) and prim.get("omni:sensor:Core:accumulateOutputs") is False:
                    w.append(f"lidar {s.id}: recorded without NVIDIA scan accumulation (rtx_prim accumulateOutputs is "
                             f"false); exported as recorded")
                no_tf = scans_without_tf(s, rec.poses)
                if no_tf["count"]:
                    w.append(f"lidar {s.id}: {no_tf['count']} scan(s) (index {no_tf['indices']}) start outside the recorded "
                             f"base_link poses: no TF exists at their stamp (scan_info: tf_unavailable_at_stamp)")
            v = verification(s)
            if v["status"] != "verified":
                w.append(f"sensor {s.id}: profile {s.profile.get('name')!r} is {v['status']}"
                         + (f" ({'; '.join(v['reasons'])})" if v["reasons"] else ""))
        approx = approximate_pose_summary(self.streams, rec.poses)
        if approx:                                          # ONE warning for the whole export (criteria 16)
            w.append(approximate_pose_warning(approx))
        w += [k.note for _, k in sorted(rec.skipped.items())]   # streams not exported (criteria 19)
        return w

    def recording_info(self, rec: Recording, provisional: bool = False) -> dict:
        m, opt = rec.manifest, self.opt
        pins = {k: {kk: v.get(kk) for kk in ("tag", "commit")} for k, v in (m.get("pins") or {}).items() if isinstance(v, dict)}
        rig_m = m.get("rig") or {}
        sensors = {}
        for s in sorted(self.streams, key=lambda x: x.id):
            d = dict(type=s.type, profile=s.profile, mount=s.mount, rate_hz=s.rate_hz, frames=len(s.frames),
                     verification=verification(s), topics=self.sensor_topics[s.id],
                     topic_prefix=N.prefix(s.id, s.type, s.output_topic),
                     topic_prefix_source="rig output.topic" if s.output_topic else "sensor id (the rig sets no output.topic)")
            if s.type == "camera":
                r = self.cam[s.id]
                d.update(frame_id=N.optical_frame(s.id), lens=s.camera.lens_status, lens_model=s.camera.kind,
                         camera_info=dict(published=r.fields is not None, exact=r.exact, error=r.error, source=r.source,
                                          distortion_model=(r.fields or {}).get("distortion_model"),
                                          not_published_reason=r.not_published_reason, opencv_note=r.opencv_note,
                                          max_error_limit_px=opt.camera_info_max_error_px, beyond_90_deg=r.beyond_90),
                         image=dict(transport=opt.image_transport, file_format=(s.frames[0].file_format if s.frames else None)))
            else:
                on = bool(self.deskew_on.get(s.id) and not s.deskew_unavailable)
                sensor = opt.deskew_frame == "sensor"
                d.update(frame_id=N.sensor_frame(s.id), anomalies=s.anomalies, point_columns=list(s.point_columns),
                         rtx_prim=s.meta.get("rtx_prim"), scan_flags_source=s.flags_source,
                         far_field_report=((m.get("rtx_anomalies") or {}).get(s.id) or {}).get("far_field_report"),
                         point_fields=["x", "y", "z"] + [n for n, c in (("intensity", "intensity"), ("t", "t_offset_ns"),
                                                                      ("channel", "channel")) if c in s.point_columns],
                         channel_note=("RTX channel id per point, as recorded. It is a laser line (a ROS `ring`) only for "
                                       "rotary profiles; the recording does not say which profiles those are, so no "
                                       "`ring` field is published") if "channel" in s.point_columns else None,
                         scan_period_ns=s.scan_period_ns, scans_without_tf_at_stamp=scans_without_tf(s, rec.poses),
                         deskewed=dict(
                             exported=on, unavailable_reason=s.deskew_unavailable,
                             function=s.deskew_rule,
                             topic=self.sensor_topics[s.id].get("points_deskewed" if sensor else "points_deskewed_map"),
                             frame_id=N.sensor_frame(s.id) if sensor else N.MAP,
                             dtype="float32" if sensor else "float64",
                             reference_time=("header.stamp = scan start: every point is where the sensor would have seen it "
                                             "had the whole scan been captured at the scan start (deskew_to_map output taken "
                                             "into the sensor frame with the base_link pose at the scan start, interpolated "
                                             "between the two recorded poses around it by tf2's rule)") if sensor else
                                            ("none: the points are in the map frame (deskew_to_map output, unchanged); "
                                             "header.stamp = scan start")))
            sensors[s.id] = d
        _, tree = self.static_transforms(0)
        info = dict(
            schema=EXPORT_SCHEMA, adapter="mybots-ros2", adapter_version=__version__,
            recording=dict(schema=m.get("schema"), format_version=rec.format_version, sensor_timing=m.get("sensor_timing"),
                           name=rec.path.name, created_utc=m.get("created_utc"), route_id=m.get("route_id"),
                           runtime_version=m.get("runtime_version"),      # provenance only; nothing is decided on it
                           studio=m.get("studio"), isaac_sim=m.get("isaac_sim"), pins=pins, time_of_day=m.get("time_of_day"),
                           session_mode=m.get("session_mode"), step_mode=m.get("step_mode"), physics_hz=m.get("physics_hz"),
                           control_hz=m.get("control_hz"), recording=m.get("recording"),
                           camera_lens_models=m.get("camera_lens_models"), cameras_with_profile_lens=m.get("cameras_with_profile_lens"),
                           estimates_in_use=[e.get("name") for e in (m.get("estimates_in_use") or [])],
                           gpu_environment_warning=((m.get("gpu_environment") or {}).get("at_start") or {}).get("warning"),
                           events_sha256=m.get("events_sha256")),
            rig=dict(name=rig_m.get("name"), sha256=rig_m.get("sha256"), issues=rig_m.get("issues"),
                     mount_category_overrides=rig_m.get("mount_category_overrides"), file=rec.rig),
            rtx_anomalies=m.get("rtx_anomalies"), render_settings=m.get("render_settings"),
            pose_map_approximate=approximate_pose_summary(self.streams, rec.poses),
            verification_table=verification_table(),
            sensors=sensors,
            time=dict(clock="scene time: physics step count x dt, nanoseconds since the timeline start; never wall time",
                      t_first_ns=rec.t_first_ns, t_last_ns=rec.t_last_ns,
                      camera_stamp="the frame's t_ns (render scene time)",
                      lidar_stamp=fmt(rec.format_version).lidar_stamp_text,
                      log_time="scene time at which the measurement was complete (camera: t_ns; lidar: scan end)"),
            frames=dict(map="campus world = Lanelet2 local: +X east, +Y north, +Z up, metres (REP-103 ENU, no conversion)",
                        odom="identical to map (static identity): the dynamic transform is ground truth",
                        base_link="the vehicle's axle midpoint on the ground: +X forward, +Y left, +Z up",
                        tree=tree),
            odometry=dict(topic=N.ODOMETRY, ground_truth=True, frame_id=N.MAP, child_frame_id=N.BASE_LINK,
                          pose="GROUND TRUTH: the recorded base_link pose in the map ("
                               + fmt(rec.format_version).pose_text + "); "
                               "exact, covariance 0. Not an odometry estimate: it has no drift and no noise",
                          reserved=f"{N.RESERVED_ODOMETRY} is not published: it is reserved for a simulated wheel odometry",
                          twist_recorded=["linear.x (longitudinal speed)", "angular.z (yaw rate)"],
                          twist_note="other twist components are not recorded and are 0; twist covariance[0] = -1 where "
                                     "no twist was recorded at that time"),
            export=dict(image_transport=opt.image_transport, deskew=opt.deskew, deskew_frame=opt.deskew_frame if opt.deskew else None,
                        camera_info_max_error_px=opt.camera_info_max_error_px, sensors=sorted(s.id for s in self.streams)),
            warnings=self.warnings(rec))
        if fmt(rec.format_version).skip_other_types:       # criteria 19: every stream that is not exported, with its note
            info["skipped_streams"] = [dict(id=k.id, type=k.type, note=k.note) for _, k in sorted(rec.skipped.items())]
        if provisional:
            info["provisional"] = True
            info["provisional_note"] = ("the run is still being recorded: frame counts, the time range, the anomaly "
                                        "summaries and the manifest's closing fields are not final; the final message "
                                        "replaces this one when the run closes")
        return info


def pose_map_gap_m(f: LidarScan, poses: PoseTrack) -> Optional[float]:
    """Distance (m) between a flagged scan's recorded pose_map and the pose-track pose at its stamp; None when the scan
    is not flagged or the track holds no pose at the stamp."""
    if not f.pose_map_approximate or f.scan_start_ns not in poses:
        return None
    return float(np.linalg.norm(np.array(f.pose.xyz, float) - np.array(poses.pose_at(f.scan_start_ns).xyz, float)))


def approximate_pose_summary(streams, poses: PoseTrack) -> dict:
    """{lidar id: {scans, indices, max_gap_m}} for the lidars with flagged scans (the scan-0 pose defect)."""
    out = {}
    for s in sorted(streams, key=lambda x: x.id):
        hit = [f for f in s.frames if isinstance(f, LidarScan) and f.pose_map_approximate]
        if hit:
            gaps = [g for g in (pose_map_gap_m(f, poses) for f in hit) if g is not None]
            out[s.id] = dict(scans=len(hit), indices=[f.index for f in hit], max_gap_m=max(gaps) if gaps else None)
    return out


def approximate_pose_warning(approx: dict) -> str:
    gaps = [v["max_gap_m"] for v in approx.values() if v["max_gap_m"] is not None]
    return ("recorded pose not at the stamp: " + ", ".join(f"lidar {k} scan {v['indices']}" for k, v in approx.items())
            + ": the recording's pose_map / scene_poses of these scans lack the pose at the scan start (a defect of "
              "recordings made up to v0.1.0). scan_info.pose_map is the recorded, approximate pose (pose_map_approximate "
              "= true"
            + (f", largest gap {max(gaps) * 1e3:.3f} mm" if gaps else "")
            + "); /tf, odometry and de-skew use poses.jsonl and are not affected")


def tf_at_stamp(f: LidarScan, poses: PoseTrack) -> dict:
    """What a TF lookup at the scan's header.stamp (scan start) rests on, for scan_info.
    tf_at_stamp: 'exact' (a pose was recorded at that time) | 'interpolated' (between two recorded poses) |
    'before_first' | 'after_last' (outside the recorded poses).
    tf_unavailable_at_stamp: true when the stamp is outside the recorded pose span: no TF exists there, because no
    pose is ever repeated or extrapolated. The reason says which times."""
    how = poses.at_or_interpolated(f.scan_start_ns)[1]
    ts = poses.times_ns
    if how == "before_first":
        why = (f"the scan starts at {f.scan_start_ns} ns, before the first recorded base_link pose at {ts[0]} ns; "
               f"no pose is recorded there and none is repeated or extrapolated")
    elif how == "after_last":
        why = (f"the scan starts at {f.scan_start_ns} ns, after the last recorded base_link pose at {ts[-1]} ns; "
               f"no pose is recorded there and none is repeated or extrapolated")
    else:
        why = None
    return dict(tf_at_stamp=how, tf_unavailable_at_stamp=why is not None, tf_unavailable_reason=why)


def scans_without_tf(s: SensorStream, poses: PoseTrack) -> dict:
    idx = [f.index for f in s.frames if tf_at_stamp(f, poses)["tf_unavailable_at_stamp"]] if len(poses) else []
    return dict(count=len(idx), indices=idx,
                note="scans whose start stamp lies outside the recorded base_link poses: TF does not exist at their "
                     "stamp (their scan_info says tf_unavailable_at_stamp = true)")


def sensor_frame_at_scan_start(s: SensorStream, f: LidarScan, poses: PoseTrack, xyz_map: np.ndarray) -> np.ndarray:
    """De-skewed map points -> the sensor frame at the scan start (float32): where the sensor would have seen each
    point had the whole scan been captured at header.stamp. The base_link pose at the scan start is the recorded one
    or, between two recorded poses, the one tf2 interpolates, so that a TF lookup at header.stamp takes the cloud back
    to the de-skewed map points. A scan that starts before the first recorded pose (a recording's first scan) uses the
    first recorded pose, as the recording's de-skew rule does for that part of the window; its scan_info says
    tf_unavailable_at_stamp = true."""
    pose0, _ = poses.at_or_interpolated(f.scan_start_ns)
    t, q = frames.compose(pose0.xyz, pose0.q_wxyz, s.extrinsic.xyz, s.extrinsic.q_wxyz)
    R = np.array(frames.matrix(q), float)                   # map <- sensor
    return ((np.asarray(xyz_map, float) - np.array(t, float)) @ R).astype(np.float32)


def refuse_skipped(rec: Recording, sensors) -> None:
    """--sensors naming a stream that is not exported (criteria 19) is refused with that stream's note."""
    named = [rec.skipped[s].note for s in sensors if s in rec.skipped]
    if named:
        raise RecordingError("--sensors names a stream that is not exported: " + "; ".join(named))


def select_streams(rec: Recording, opt: Options) -> List[SensorStream]:
    if opt.sensors is not None:
        refuse_skipped(rec, opt.sensors)
        unknown = [s for s in opt.sensors if s not in rec.sensors]
        if unknown:
            raise RecordingError(f"no such sensor(s) in the recording: {unknown} (has: {sorted(rec.sensors)})")
    return [s for k, s in sorted(rec.sensors.items()) if opt.sensors is None or k in opt.sensors]
