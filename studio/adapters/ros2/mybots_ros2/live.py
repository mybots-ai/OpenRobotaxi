"""Live follow mode: publish a run on ROS 2 while the runtime is recording it.

    mybots-ros2 live <run_dir>

A separate process. It only READS the run directory (reader.Follower): the runtime is not changed and cannot be slowed,
blocked or broken by it. Messages are built by the same plan (plan.py) as the offline export, so a live message equals
the exported message of the same frame.

Two parts:
  Sequencer   no ROS: turns what the follower finds into an ordered stream of messages (scene-time order, /clock).
  run()       standard ROS 2 Jazzy rclpy: publishes that stream.

Order (formats 2 and 3, with a pose track; criteria 18.1). Like a real sensor driver: each topic in strict stamp
order, each message published as soon as its data is complete. /clock and /tf come from the pose track (poses.jsonl,
one line per render-grid step); a message is published only once /clock has reached its log time and stamp, so /tf
holds the pose at its stamp before it. That is the only wait: no sensor waits for another. Odometry also waits for the
events line at its time (its twist), on its own topic only. The offline export keeps one global order; per topic the
two are identical. Latched topics (/tf_static, lens_model, recording_info) are published once at the start.

Format 1 (no pose track) keeps the earlier global merge: everything up to the smallest source frontier is published
in the offline bag's order; with --stall-timeout a source that shows nothing new for that many wall seconds stops
holding the others back, and what it delivers later is published late (per topic still in order) and counted.
"""
from __future__ import annotations

import heapq
import json
import math
import time
from dataclasses import dataclass
from typing import Callable, Dict, List, Optional

from . import messages as M, naming as N
from .plan import Item, O_CLOCK, Options, Plan, _json, refuse_skipped
from .reader import Follower, LidarScan, RecordingError, fmt

INF = math.inf


@dataclass
class Out:
    topic: str
    msg_type: str                   # pkg/Type
    latched: bool
    build: Callable[[], dict]
    t_log: Optional[int]            # scene time (None: a latched message published at the start)
    late: bool = False
    t_stamp: Optional[int] = None   # header.stamp when it differs from t_log (lidar: scan start)


class Sequencer:
    def __init__(self, run_dir, opt: Optional[Options] = None, stall_timeout: Optional[float] = None,
                 now: Callable[[], float] = time.monotonic):
        self.follower = Follower(run_dir)
        self.opt = opt or Options()
        self.opt.check()
        self.plan: Optional[Plan] = None
        self.stall_timeout, self._now = stall_timeout, now
        self._heap: List[tuple] = []            # (t_log, order, seq, Item | None for a clock tick)
        self._seq = 0
        self.notices: List[str] = []                        # messages for the log, taken by the publisher loop
        self._approx_warned = False
        self._frontier: Dict[str, float] = {}
        self._stalled: Dict[str, bool] = {}
        self._clock_seen: set = set()
        self._pose_seen: set = set()
        self._twist: Dict[int, object] = {}
        self._advanced_at: Dict[str, float] = {}
        self.watermark: float = -INF            # everything up to here has been published
        self.clock: Optional[int] = None        # last /clock value published
        self.started = self.done = False
        self.counts: Dict[str, int] = {}
        self.late: Dict[str, int] = {}
        self.clock_skipped = 0
        self.waiting_for: List[str] = []
        self._held_events: list = []            # found before the sequencer started
        self._held_frames: list = []
        self._held_poses: list = []
        self._finished = False
        # per-topic mode (formats with a pose track): one heap per lane, released against /clock
        self.per_topic: Optional[bool] = None
        self._grid: List[tuple] = []                        # /clock ticks and /tf, by (t, order, topic, seq)
        self._odom: List[tuple] = []
        self._lanes: Dict[str, List[tuple]] = {}            # sensor id -> its items
        self._pose_front: float = -INF
        self._ev_front: float = -INF

    # ------------------------------------------------------------------------------------------------ state
    def status(self) -> dict:
        f = self.follower
        return dict(state="finished" if self.done else f.status() if not self.started else "running",
                    clock_ns=self.clock, published=dict(self.counts), late=dict(self.late), clock_skipped=self.clock_skipped,
                    waiting_for=list(self.waiting_for), stalled=sorted(k for k, v in self._stalled.items() if v),
                    queued=len(self._heap) + len(self._grid) + len(self._odom) + sum(len(v) for v in self._lanes.values()))

    def _push(self, t: int, order: int, item: Optional[Item]):
        # ties (same log time and kind): by topic name, then arrival: the offline export's order
        heapq.heappush(self._heap, (int(t), order, item.topic if item is not None else "", self._seq, item))
        self._seq += 1

    def _lane_push(self, heap: list, item: Item):
        heapq.heappush(heap, (int(item.t_log), item.order, item.topic, self._seq, item))
        self._seq += 1

    def _clock_tick(self, t: int):
        if t in self._clock_seen:
            return
        self._clock_seen.add(t)
        self._push(t, O_CLOCK, None)

    def _advance(self, source: str, t: float):
        if t > self._frontier.get(source, -INF):
            self._frontier[source] = t
            self._stalled[source] = False
            self._advanced_at[source] = self._now()

    # ------------------------------------------------------------------------------------------------ one step
    def step(self) -> List[Out]:
        out: List[Out] = []
        up = self.follower.poll()
        rec = self.follower.recording
        self._held_events += up.events
        self._held_frames += up.frames
        self._held_poses += up.poses
        self._finished = self._finished or up.finished
        if rec is None or self.follower.status() == "no_sensor_data":
            return out
        if self.plan is None:
            self.plan = Plan(self.opt)
            self.plan.declare_clock()
        plan = self.plan
        selected = lambda sid: self.opt.sensors is None or sid in self.opt.sensors
        if not self.started:
            # a stream that is not exported (criteria 19) is not waited for once its folder has shown its type
            want = [s for s in (rec.manifest.get("sensors_active") or sorted(rec.sensors))
                    if selected(s) and s not in rec.skipped]
            if self.opt.sensors is not None:
                refuse_skipped(rec, self.opt.sensors)
                unknown = [s for s in self.opt.sensors if s not in (rec.manifest.get("sensors_active") or self.opt.sensors)]
                if unknown:
                    raise RecordingError(f"no such sensor(s) in the run: {unknown}")
            self.waiting_for = [s for s in want if s not in rec.sensors]
            if self.waiting_for or not want:
                return out                                   # the stream folders are not all there yet
            for sid in sorted(want):
                plan.add_stream(rec.sensors[sid])            # refuses duplicate topics / bad names
                self._frontier[sid] = -INF
                self._advanced_at[sid] = self._now()
            if (self.follower.dir / "events.jsonl").exists():
                self._frontier["events"] = -INF
                self._advanced_at["events"] = self._now()
            if fmt(rec.format_version).pose_source == "poses_jsonl":
                self._frontier["poses"] = -INF
                self._advanced_at["poses"] = self._now()
            # latched topics, once, at the start (they have no scene time of their own; static TF stamps are 0)
            out.append(self._out(plan.static_item(0), None))
            for s in sorted(plan.streams, key=lambda x: x.id):
                out += [self._out(i, None) for i in plan.latched_items(s, 0)]
            info = plan.recording_info(rec, provisional=True)
            out.append(Out(N.RECORDING_INFO, "std_msgs/String", True, lambda info=info: M.string(_json(info)), None))
            self.started = True
        events, frames_new, finished = self._held_events, self._held_frames, self._finished
        self._held_events, self._held_frames = [], []
        if "events" not in self._frontier and events:
            self._frontier["events"] = -INF
            self._advanced_at["events"] = self._now()
        for e in events:
            self._twist[e.t_ns] = e
            self._clock_tick(e.t_ns)
            self._advance("events", e.t_ns)
        own_poses = fmt(rec.format_version).pose_source == "poses_jsonl"
        if self.per_topic is None:
            self.per_topic = own_poses
        if self.per_topic:
            for e in events:
                self._ev_front = max(self._ev_front, e.t_ns)
        for t in self._held_poses:                          # the pose track is its own source (poses.jsonl)
            if t not in self._pose_seen:
                self._pose_seen.add(t)
                p = rec.poses.pose_at(t)
                for it in plan.pose_items(t, p, None):
                    if it.topic == N.ODOMETRY:
                        it = it._replace(build=lambda t=t, p=p: plan.pose_items(t, p, self._twist.get(t))[1].build())
                    if self.per_topic:
                        self._lane_push(self._odom if it.topic == N.ODOMETRY else self._grid, it)
                    else:
                        self._push(it.t_log, it.order, it)
                if self.per_topic:
                    heapq.heappush(self._grid, (int(t), O_CLOCK, "", self._seq, None))
                    self._seq += 1
                else:
                    self._clock_tick(t)
            self._pose_front = max(self._pose_front, t)
            self._advance("poses", t)
        self._held_poses = []
        for s, f in frames_new:
            if s.id not in self._frontier:
                continue
            times = [f.t_ns] + ([t for t, _ in f.scene_poses] if isinstance(f, LidarScan) else [])
            for t in [] if own_poses else times:
                if t not in self._pose_seen:
                    self._pose_seen.add(t)
                    p = rec.poses.pose_at(t)
                    for it in plan.pose_items(t, p, None):
                        if it.topic == N.ODOMETRY:          # the twist is looked up when the message is built
                            it = it._replace(build=lambda t=t, p=p: plan.pose_items(t, p, self._twist.get(t))[1].build())
                        self._push(it.t_log, it.order, it)
                    self._clock_tick(t)
            if isinstance(f, LidarScan) and f.pose_map_approximate and not self._approx_warned:
                self._approx_warned = True                  # ONE warning per live session (criteria 16)
                self.notices.append(f"warning: lidar {s.id} scan {f.index}: the recording's pose_map / scene_poses lack the "
                                    "pose at the scan start (a defect of recordings made up to v0.1.0); scan_info flags such "
                                    "scans (pose_map_approximate); /tf, odometry and de-skew use poses.jsonl and are not "
                                    "affected. The final recording_info lists every such scan")
            for it in plan.frame_items(s, f, rec.poses):
                if self.per_topic:
                    self._lane_push(self._lanes.setdefault(s.id, []), it)
                    continue
                self._push(it.t_log, it.order, it)
                self._clock_tick(it.t_log)
                if it.t_stamp is not None:
                    self._clock_tick(it.t_stamp)
            # a camera's next frame is later than this one; a lidar's next line brings poses later than its last
            self._advance(s.id, max(times))
        if finished:
            for k in self._frontier:
                self._frontier[k] = INF
        if self.per_topic:
            self._release_per_topic(out, finished)
        # ---- watermark: publish everything up to the smallest frontier, in the offline bag's order
        while not self.per_topic:
            active = {k: v for k, v in self._frontier.items() if not self._stalled.get(k)}
            w = min(active.values()) if active else (max(self._frontier.values()) if self._frontier else -INF)
            while self._heap and self._heap[0][0] <= w:
                t, order, _, _, item = heapq.heappop(self._heap)
                if item is None:
                    if self.clock is not None and t <= self.clock:
                        self.clock_skipped += 1             # /clock never goes back
                        continue
                    self.clock = t
                    out.append(Out(N.CLOCK, "rosgraph_msgs/Clock", False, lambda t=t: M.clock(t), t))
                else:
                    if self.clock is None or t > self.clock:    # (not in order; a late item never raises /clock)
                        self.clock = t
                        out.append(Out(N.CLOCK, "rosgraph_msgs/Clock", False, lambda t=t: M.clock(t), t))
                    out.append(self._out(item, t, late=t < self.watermark))
                self.watermark = max(self.watermark, t)
            self.waiting_for = sorted(k for k, v in active.items() if v == w and w != INF)
            if self.stall_timeout is None or finished or not self._heap or not active:
                break
            # something newer is waiting. A source that holds it back and has shown nothing for stall_timeout
            # seconds stops holding the others back (until it delivers again)
            now = self._now()
            holders = [k for k, v in active.items() if v == w]
            if not all(now - self._advanced_at[k] > self.stall_timeout for k in holders):
                break
            for k in holders:
                self._stalled[k] = True
        if finished and not self.done:
            info = plan.recording_info(rec)
            out.append(Out(N.RECORDING_INFO, "std_msgs/String", True, lambda info=info: M.string(_json(info)), None))
            self.done = True
        for o in out:
            self.counts[o.topic] = self.counts.get(o.topic, 0) + 1
            if o.late:
                self.late[o.topic] = self.late.get(o.topic, 0) + 1
        return out

    def _emit_clock(self, out: List[Out], t: int):
        self.clock = t
        out.append(Out(N.CLOCK, "rosgraph_msgs/Clock", False, lambda t=t: M.clock(t), t))

    def _release_per_topic(self, out: List[Out], finished: bool):
        """Criteria 18.1. /clock and /tf up to the pose track's frontier; then every lane (odometry, each sensor) up to
        /clock, each in its own order. No lane waits for another."""
        front = INF if finished else self._pose_front
        while self._grid and self._grid[0][0] <= front:
            t, _, _, _, item = heapq.heappop(self._grid)
            if item is None:
                if self.clock is None or t > self.clock:
                    self._emit_clock(out, t)
            else:
                out.append(self._out(item, t))
        clock = -INF if self.clock is None else self.clock
        need = lambda it: max(it.t_log, it.t_stamp if it.t_stamp is not None else it.t_log)     # noqa: E731
        ev_ok = lambda t: finished or self._ev_front >= t or "events" not in self._frontier    # noqa: E731
        while self._odom and self._odom[0][0] <= clock and ev_ok(self._odom[0][0]):
            out.append(self._pop_out(self._odom))
        blocked = []
        for sid in sorted(self._lanes):
            lane = self._lanes[sid]
            while lane and need(lane[0][4]) <= clock:
                out.append(self._pop_out(lane))
            if lane:
                blocked.append(sid)
        if finished:                                        # anything beyond the last pose (not seen on any recording):
            rest = [heapq.heappop(h) for h in [self._odom, *self._lanes.values()] for _ in range(len(h))]
            for t, order, topic, k, item in sorted(rest, key=lambda r: (r[0], r[1], r[2], r[3])):
                if self.clock is None or need(item) > self.clock:      # /clock first, never back
                    self._emit_clock(out, need(item))
                out.append(self._out(item, t))
        self.waiting_for = ["poses"] if blocked and not finished else []
        self.watermark = self.clock if self.clock is not None else -INF

    def _pop_out(self, heap: list) -> Out:
        t, _, _, _, item = heapq.heappop(heap)
        return self._out(item, t)

    def _out(self, item: Item, t_log: Optional[int], late: bool = False) -> Out:
        typ, latched = self.plan.topics[item.topic]
        return Out(item.topic, typ, latched, item.build, t_log, late, item.t_stamp)


# ---------------------------------------------------------------------------------------------------- ROS 2 side
def _to_ros(cls, d: dict):
    """A message dict (messages.py) -> an rclpy message of class `cls`."""
    import array
    import importlib
    msg = cls()
    types = dict(zip(cls.__slots__, cls.SLOT_TYPES))
    for k, v in d.items():
        if isinstance(v, dict):
            setattr(msg, k, _to_ros(type(getattr(msg, k)), v))
        elif isinstance(v, (bytes, bytearray)):
            setattr(msg, k, array.array("B", v))            # uint8[]: the fast path of the generated setter
        elif isinstance(v, list) and v and isinstance(v[0], dict):
            vt = types["_" + k].value_type
            sub = getattr(importlib.import_module(".".join(vt.namespaces)), vt.name)
            setattr(msg, k, [_to_ros(sub, x) for x in v])
        else:
            setattr(msg, k, v)
    return msg


EXIT_OK, EXIT_ERROR, EXIT_NO_SENSOR_DATA, EXIT_NO_RUN = 0, 1, 3, 4
PROFILE_VARS = ("FASTRTPS_DEFAULT_PROFILES_FILE", "FASTDDS_DEFAULT_PROFILES_FILE")
FASTDDS_RMWS = ("rmw_fastrtps_cpp", "rmw_fastrtps_dynamic_cpp")


def apply_dds_profile(environ, directory) -> Optional[str]:
    """Criteria 18.3: the publisher's own process gets the Fast DDS writer profile of `ros2 bag play` (50 ms heartbeat
    instead of Fast DDS's 3 s), so a lost fragment of a large image is re-sent at once and image_proc's pairing of
    image and camera_info is not starved. Must run before rclpy starts. A profile file the user set is kept (returns
    None), and nothing is done for another middleware. Returns the path written."""
    from pathlib import Path
    from .dds import FASTDDS_PLAYER_XML
    if any(environ.get(v) for v in PROFILE_VARS):
        return None
    if environ.get("RMW_IMPLEMENTATION", FASTDDS_RMWS[0]) not in FASTDDS_RMWS:
        return None
    f = Path(directory) / "mybots_live_fastdds.xml"
    f.write_text(FASTDDS_PLAYER_XML)
    environ["FASTRTPS_DEFAULT_PROFILES_FILE"] = str(f)
    return str(f)


def run(run_dir, opt: Options, wait_start: float = 30.0, poll: float = 0.02, stall_timeout: Optional[float] = None,
        qos_depth: int = 10, keep_all: bool = False, publish_log: Optional[str] = None, linger: float = 2.0,
        wait_subscribers: float = 0.0,
        allow_lan: bool = False, max_idle: Optional[float] = None, log=print) -> int:
    import importlib
    import os
    from pathlib import Path
    seq = Sequencer(run_dir, opt, stall_timeout)
    t_start = time.monotonic()
    # ---- is there a run that records sensor data? Decided before any ROS node exists: nothing is published otherwise
    while True:
        try:
            first = seq.step()
        except (RecordingError, ValueError) as e:
            log(f"error: {e}")
            return EXIT_ERROR
        st = seq.follower.status()
        if st == "no_sensor_data":
            log(f"live ROS topics are unavailable: the run in {run_dir} records no sensor data (its manifest says "
                f"produces_sensor_data = false, e.g. Preview drive). Follow mode publishes what a run records; start a "
                f"run that records sensors.")
            return EXIT_NO_SENSOR_DATA
        if seq.started:
            break
        if time.monotonic() - t_start > wait_start:
            why = (f"{run_dir} does not exist" if not Path(run_dir).exists() else
                   f"no readable manifest.json appeared in {run_dir}" if st == "no_run" else
                   f"the sensor folders {seq.waiting_for} did not appear in {run_dir}")
            log(f"live ROS topics are unavailable: {why} within {wait_start:g} s. Nothing was published. "
                f"Is recording switched on for this run, and is this the run directory?")
            return EXIT_NO_RUN
        time.sleep(poll)

    if not allow_lan:                                       # project rule: nothing leaves this machine by default
        os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"
    import tempfile
    prof = apply_dds_profile(os.environ, tempfile.mkdtemp(prefix="mybots_live_"))
    log(f"Fast DDS writer profile: 50 ms heartbeat ({prof})" if prof else
        "Fast DDS writer profile: the one you set is used" if any(os.environ.get(v) for v in PROFILE_VARS) else
        "Fast DDS writer profile: not applied (another middleware)")
    import rclpy
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
    rclpy.init()
    node = rclpy.create_node("mybots_live")
    pubs, classes = {}, {}

    def publisher(o: Out):
        if o.topic not in pubs:
            pkg, name = o.msg_type.split("/")
            classes[o.topic] = getattr(importlib.import_module(pkg + ".msg"), name)
            if o.latched:
                qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                 durability=DurabilityPolicy.TRANSIENT_LOCAL)
            elif keep_all:
                qos = QoSProfile(history=HistoryPolicy.KEEP_ALL, reliability=ReliabilityPolicy.RELIABLE)
            else:
                qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=qos_depth, reliability=ReliabilityPolicy.RELIABLE)
            pubs[o.topic] = node.create_publisher(classes[o.topic], o.topic, qos)
        return pubs[o.topic]

    from std_msgs.msg import String
    status_pub = node.create_publisher(String, N.LIVE_STATUS, QoSProfile(
        history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    plog = open(publish_log, "w") if publish_log else None
    n = 0

    def emit(outs: List[Out]):
        nonlocal n
        for o in outs:
            pub = publisher(o)
            pub.publish(_to_ros(classes[o.topic], o.build()))
            if plog:
                plog.write(json.dumps(dict(n=n, topic=o.topic, t_log=o.t_log, t_stamp=o.t_stamp, late=o.late, wall=time.time())) + "\n")
            n += 1
        if plog and outs:
            plog.flush()

    def status():
        status_pub.publish(String(data=json.dumps(seq.status(), sort_keys=True)))

    for t in seq.plan.topics:                               # every topic exists from the start (subscribers can match)
        typ, latched = seq.plan.topics[t]
        publisher(Out(t, typ, latched, lambda: {}, None))
    rc = EXIT_OK
    try:
        t_end = time.monotonic() + wait_subscribers          # optional: let subscribers match before the first data
        while time.monotonic() < t_end and not all(p.get_subscription_count() for t, p in pubs.items()
                                                    if not seq.plan.topics[t][1]):
            time.sleep(0.05)
        emit(first)
        status()
        last_status = last_activity = time.monotonic()
        while not seq.done:
            if not rclpy.ok():                              # Ctrl+C / SIGINT: rclpy's handler has shut the context down
                raise KeyboardInterrupt
            outs = seq.step()
            emit(outs)
            while seq.notices:
                log(seq.notices.pop(0))
            now = time.monotonic()
            if outs:
                last_activity = now
            elif max_idle is not None and now - last_activity > max_idle:
                log(f"no new data for {max_idle:g} s and the run has not closed: stopping (the run may have crashed)")
                break
            else:
                time.sleep(poll)
            if now - last_status > 1.0:
                status()
                last_status = now
        status()
        log(f"published {n} messages; " + ("the run closed" if seq.done else "stopped before the run closed")
            + (f"; late: {seq.late}" if seq.late else ""))
        from rclpy.duration import Duration
        for p in pubs.values():                              # reliable subscribers get everything before we leave
            p.wait_for_all_acked(Duration(seconds=10))
        t_end = time.monotonic() + linger                    # leave the latched topics up for late subscribers
        while time.monotonic() < t_end:
            rclpy.spin_once(node, timeout_sec=0.1)
    except (RecordingError, ValueError) as e:
        log(f"error: {e}")
        rc = EXIT_ERROR
    except KeyboardInterrupt:
        log(f"interrupted: published {n} messages; stopped before the run closed")
        rc = 130
    finally:
        if plog:
            plog.close()
        node.destroy_node()
        if rclpy.ok():                                      # after Ctrl+C rclpy's own signal handler has already shut down
            rclpy.shutdown()
    return rc
