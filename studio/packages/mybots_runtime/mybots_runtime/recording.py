"""Sensor recording (pure; format: docs/RECORDING_FORMAT.md; writes format 3; format 4, ultrasonic, only inside an internal-tool process, never in the v0.2.0 product). Not a ROS bag (the ROS 2
adapter comes after v0.1.0).

    <run_dir>/sensors/<sensor_id>/meta.json      type, profile, extrinsic (base_link -> data frame), intrinsics/model
    <run_dir>/sensors/<sensor_id>/index.jsonl    one line per frame: {i, t_ns, file, pose_map, ...}
    <run_dir>/sensors/<sensor_id>/<i:06d>.png    camera: RGB8, optical-frame image (row 0 = top); lossless default
    <run_dir>/sensors/<sensor_id>/<i:06d>.jpg    camera with the opt-in lossy format (meta.json "encoding")
    <run_dir>/sensors/<sensor_id>/<i:06d>.npy    lidar: float32 (N, 4) = x, y, z [m, sensor frame], intensity
    <run_dir>/sensors/<sensor_id>/<i:06d>.npz    ultrasonic (format 4; internal, not written by the v0.2.0 product): numpy.savez arrays, no pickle
t_ns = physics sim time in integer nanoseconds (physics step count x dt) at which the data was acquired: camera = the
render's sim time (Replicator ReferenceTime, equal to the physics clock); lidar = the sim time of the scene the scan
measured (the render 2 control ticks before delivery: RTX lidar pipeline latency, measured in M4; RTX's own frameEnd
stamp and the delivery time are kept as rtx_scan_end_ns / delivered_t_ns). pose_map = base_link pose in the map frame
at t_ns (x, y, z, qw, qx, qy, qz), so every frame can be placed in the map directly.
"""
from __future__ import annotations

import hashlib
import json
import os
import struct
import zlib
from pathlib import Path
from typing import Optional

import numpy as np


# Provenance: OS (mybots-workspace) @ 3acbaf201bfbffef727241e19baf6c5fd17e19da :
#   studio-kit/exts/mybots.studio/mybots/studio/rtx_runtime.py  _write_png  (reuse as-is; returns bytes written)
def _write_png(path, w, h, rgb_bytes) -> str:
    def chunk(tag, payload):
        c = tag + payload
        return struct.pack(">I", len(payload)) + c + struct.pack(">I", zlib.crc32(c) & 0xFFFFFFFF)
    raw = b"".join(b"\x00" + rgb_bytes[y * w * 3:(y + 1) * w * 3] for y in range(h))
    png = (b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 2, 0, 0, 0))
           + chunk(b"IDAT", zlib.compress(raw, 6)) + chunk(b"IEND", b""))
    Path(path).write_bytes(png)
    return str(path)
# --- end of harvested block


def read_image(path) -> np.ndarray:
    """RGB8 array from a recorded camera frame (.png lossless or .jpg opt-in lossy)."""
    if str(path).endswith(".jpg"):
        from PIL import Image
        return np.asarray(Image.open(path).convert("RGB"))
    return read_png(path)


def read_png(path) -> np.ndarray:
    """Read back a PNG written by _write_png (RGB8, filter 0) without PIL."""
    b = Path(path).read_bytes()
    w, h = struct.unpack(">II", b[16:24])
    pos, idat = 8, b""
    while pos < len(b):
        n = struct.unpack(">I", b[pos:pos + 4])[0]
        tag = b[pos + 4:pos + 8]
        if tag == b"IDAT":
            idat += b[pos + 8:pos + 8 + n]
        pos += 12 + n
    raw = np.frombuffer(zlib.decompress(idat), np.uint8).reshape(h, 1 + w * 3)
    return raw[:, 1:].reshape(h, w, 3)


# Recording format versions (GATES_V010 R5c-format; table in docs/RECORDING_FORMAT.md):
#   1 = before 2026-11-26 (stream schema mybots.recording/1, manifest mybots.run/2): lidar t_ns = the measured scene's
#       sim time (2-tick pipeline latency), points x y z intensity [t_offset_ns]
#   2 = any-rate (stream schema mybots.recording/2, manifest mybots.run/3): lidar t_ns = RTX scan start, points + channel;
#       lidar points rendered from the latest render-grid scene (de-skew: grid floor)
#   3 = motion BVH (stream schema mybots.recording/3, manifest mybots.run/4, 2026-11-29): each lidar beam is cast from
#       the sensor pose at its firing time (de-skew: the pose at the point's own time); severe-thinning flags
#   4 = ultrasonic (stream schema mybots.recording/4, manifest mybots.run/5; RECORDING_FORMAT_PROPOSAL.md D1 option A,
#       APPROVED 2026-12-16): was written ONLY for runs that contain an ultrasonic stream (ultrasonic_raycast,
#       ultrasonic_acoustic). Camera and lidar stream content in a format-4 run is the format-3 content (same keys, same
#       meanings); only schema / format_version differ. A run without an ultrasonic stream stays format 3, unchanged.
#       v0.2.0 (user decision 2026-12-22: cameras and the roof lidar only): the product writes NO format-4 run. An old
#       format-4 recording still opens: its camera and lidar streams play, its ultrasonic streams are skipped with a
#       note (skip_note). The writer refuses an ultrasonic_raycast stream (removed) and writes an ultrasonic_acoustic
#       stream only inside an internal-tool process (rig/sensor_types.py, THE INTERNAL SWITCH; v0.3.0 work).
FORMAT_VERSION = 3                       # every run the product writes
STREAM_SCHEMA = "mybots.recording/3"
RUN_SCHEMA = "mybots.run/4"
FORMAT_VERSION_ULTRASONIC = 4            # internal (v0.3.0): runs with an ultrasonic_acoustic stream
SCHEMAS = {3: ("mybots.recording/3", "mybots.run/4"), 4: ("mybots.recording/4", "mybots.run/5")}   # writable versions
REMOVED_STREAM_TYPES = ("ultrasonic_raycast",)       # NVIDIA Physics Raycast: removed from the product (2026-12-22)
PLANNED_STREAM_TYPES = ("ultrasonic_acoustic",)      # NVIDIA RTX Acoustic: not available in v0.2.0, planned for v0.3.0
# The two stream types format 4 added. Kept under this name for the format description and the internal tools; the
# product reads neither (STREAM_TYPES) and writes neither (StreamWriter._check_type).
ULTRASONIC_TYPES = REMOVED_STREAM_TYPES + PLANNED_STREAM_TYPES
# Stream types a reader of this code opens, per format version. D2 (APPROVED 2026-12-16): from format 4 on a reader that
# meets a stream type it does not open skips that stream with a visible note and opens the rest.
STREAM_TYPES = {1: ("camera", "lidar"), 2: ("camera", "lidar"), 3: ("camera", "lidar"), 4: ("camera", "lidar")}
_KNOWN = {("mybots.recording/1", None): 1, ("mybots.recording/2", 2): 2, ("mybots.recording/3", 3): 3,
          ("mybots.recording/4", 4): 4}
_KNOWN_RUN = {("mybots.run/2", None): 1, ("mybots.run/3", 2): 2, ("mybots.run/4", 3): 3, ("mybots.run/5", 4): 4}
READ_VERSIONS = (1, 2, 3, 4)


def run_format(stream_types) -> dict:
    """The format a new run is written in (D1 option A): 3 for every run of the product (cameras, lidar). 4 only for
    an ultrasonic_acoustic stream, which exists only inside an internal-tool process (the writer refuses it otherwise).
    A removed type (ultrasonic_raycast) is refused here, before anything is written.
    {'format_version', 'stream_schema', 'run_schema'}."""
    stream_types = list(stream_types)
    for t in stream_types:
        if t in REMOVED_STREAM_TYPES:
            raise ValueError(_removed_text(t))
    v = FORMAT_VERSION_ULTRASONIC if any(t in PLANNED_STREAM_TYPES for t in stream_types) else FORMAT_VERSION
    return dict(format_version=v, stream_schema=SCHEMAS[v][0], run_schema=SCHEMAS[v][1])


def _removed_text(stream_type) -> str:
    from mybots_runtime.rig import sensor_types
    return f"a {stream_type} stream cannot be recorded: {sensor_types.RAYCAST_REMOVED_MESSAGE}"


def skip_note(sensor_id: str, stream_type) -> Optional[str]:
    """The visible note for a stream this reader does not open, else None.
    - ultrasonic_raycast (old recordings): NVIDIA Physics Raycast was removed in v0.2.0; the stream is skipped and the
      rest of the recording opens (user decision 2026-12-22: "Old recordings still open; those streams are skipped
      with a note").
    - ultrasonic_acoustic (recordings of internal jobs): not available in v0.2.0, no player (user decision 2026-12-22:
      "No coverage zones, live view, sample data or player for either").
    - any other unknown type: the D2 rule (APPROVED 2026-12-16)."""
    if stream_type in STREAM_TYPES[max(STREAM_TYPES)]:
        return None
    from mybots_runtime.rig import sensor_types
    if stream_type in REMOVED_STREAM_TYPES:
        return (f"stream {sensor_id}: {sensor_types.RAYCAST_LABEL} (type {stream_type}) was removed in "
                f"{sensor_types.VERSION}; this stream is skipped, the rest of the recording opens")
    if stream_type in PLANNED_STREAM_TYPES:
        return (f"stream {sensor_id}: {sensor_types.ACOUSTIC_LABEL} (type {stream_type}): {sensor_types.PLANNED_TEXT} "
                f"This stream is skipped, the rest of the recording opens")
    return f"stream {sensor_id}: type {stream_type} is not supported by this reader; skipped"


class UnsupportedRecording(ValueError):
    """A recording whose format version this reader does not know (or does not state)."""


def format_version(meta: dict, what: str = "stream") -> int:
    """The recording format version of a stream meta.json (or a manifest, what='run'); refuses unknown / missing."""
    known = _KNOWN if what == "stream" else _KNOWN_RUN
    key = (meta.get("schema"), meta.get("format_version"))
    if key not in known:
        raise UnsupportedRecording(
            f"unsupported recording {what} format: schema={key[0]!r} format_version={key[1]!r}; this reader knows "
            f"{sorted(f'{s} v{v}' for (s, _), v in known.items())} (docs/RECORDING_FORMAT.md, 'Format versions')")
    return known[key]


_FLUSH = os.environ.get("MYBOTS_FLUSH_INDEX", "1") != "0"   # measurement switch only (RTF cost of flushing)
CAMERA_ENCODINGS = ("png", "jpeg")          # png = lossless default; jpeg = opt-in lossy for long runs


class StreamWriter:
    def __init__(self, run_dir: Path, sensor_id: str, meta: dict, camera_encoding: str = "png", jpeg_quality: int = 90,
                 format_version: int = FORMAT_VERSION):
        """format_version: the run's format (run_format()); 3 (default) or 4. An ultrasonic stream needs 4 (D1) and
        is refused in the product (_check_type)."""
        if camera_encoding not in CAMERA_ENCODINGS:
            raise ValueError(f"camera_encoding must be one of {CAMERA_ENCODINGS}")
        if format_version not in SCHEMAS:
            raise ValueError(f"format_version {format_version!r}: this writer writes only {sorted(SCHEMAS)}")
        self._check_type(sensor_id, meta)
        if meta.get("type") in ULTRASONIC_TYPES and format_version < FORMAT_VERSION_ULTRASONIC:
            raise ValueError(f"{sensor_id}: a {meta.get('type')} stream needs format {FORMAT_VERSION_ULTRASONIC} "
                             f"(run_format(); RECORDING_FORMAT_PROPOSAL.md D1 option A)")
        self.dir = Path(run_dir) / "sensors" / sensor_id
        self.dir.mkdir(parents=True, exist_ok=True)
        self.id = sensor_id
        self.camera_encoding, self.jpeg_quality = camera_encoding, int(jpeg_quality)
        if meta.get("type") == "camera":
            meta = dict(meta, encoding=dict(format=camera_encoding, lossless=camera_encoding == "png",
                                            **({"jpeg_quality": self.jpeg_quality} if camera_encoding == "jpeg" else {})))
        self.format_version = int(format_version)
        self.meta = dict(schema=SCHEMAS[self.format_version][0], format_version=self.format_version, sensor_id=sensor_id,
                         **meta)
        (self.dir / "meta.json").write_text(json.dumps(self.meta, indent=1) + "\n")
        self._index = open(self.dir / "index.jsonl", "w")
        self._lidar_rows = []
        self._last_el_hist = None
        self._fp = None
        if self.meta.get("type") == "lidar":                    # density fingerprint (GATES_V010 R5-fingerprint)
            from mybots_runtime.sensors.density import Fingerprint
            self._fp = Fingerprint()
        self.count = 0
        self.t_first_ns: Optional[int] = None
        self.t_last_ns: Optional[int] = None

    def _check_type(self, sensor_id, meta) -> None:
        """v0.2.0 (user decision 2026-12-22): no Physics Raycast stream is ever written (removed), and an RTX Acoustic
        stream only inside an internal-tool process (rig/sensor_types.py, THE INTERNAL SWITCH)."""
        typ = meta.get("type")
        if typ in REMOVED_STREAM_TYPES:
            raise ValueError(f"{sensor_id}: {_removed_text(typ)}")
        if typ in PLANNED_STREAM_TYPES:
            from mybots_runtime.rig import sensor_types
            sensor_types.require_acoustic_internal(f"{sensor_id}: recording a {typ} stream")

    def _row(self, t_ns: int, file: str, pose_map, extra: dict):
        row = dict(i=self.count, t_ns=int(t_ns), file=file, pose_map=[round(float(v), 7) for v in pose_map], **extra)
        if self.meta.get("type") == "lidar":                    # kept for the anomaly summary at close
            self._lidar_rows.append(dict(t_ns=row["t_ns"], n=row.get("n", 0), collapsed=row.get("collapsed"),
                                         incomplete=row.get("incomplete"), el_hist=self._last_el_hist))
        self._index.write(json.dumps(row, sort_keys=True, separators=(",", ":")) + "\n")
        if _FLUSH:
            self._index.flush()                                   # live consumers (ROS 2 adapter): flush, not fsync
        self.t_first_ns = int(t_ns) if self.t_first_ns is None else self.t_first_ns
        self.t_last_ns = int(t_ns)
        self.count += 1

    def write_image(self, t_ns: int, rgb: np.ndarray, pose_map, **extra):
        rgb = np.ascontiguousarray(np.asarray(rgb)[..., :3], dtype=np.uint8)
        if self.camera_encoding == "jpeg":
            from PIL import Image                       # lazy: only for the opt-in lossy format
            name = f"{self.count:06d}.jpg"
            Image.fromarray(rgb).save(self.dir / name, format="JPEG", quality=self.jpeg_quality, subsampling=0, optimize=False)
        else:
            name = f"{self.count:06d}.png"
            _write_png(self.dir / name, rgb.shape[1], rgb.shape[0], rgb.tobytes())
        self._row(t_ns, name, pose_map, dict(shape=list(rgb.shape), **extra))

    def write_points(self, t_ns: int, xyzi: np.ndarray, pose_map, **extra):
        a = np.ascontiguousarray(xyzi, dtype=np.float32)
        name = f"{self.count:06d}.npy"
        np.save(self.dir / name, a)
        if self._fp is not None:
            self._fp.add(a[:, :3])
            from mybots_runtime.sensors.lidar_quality import elevation_hist
            self._last_el_hist = elevation_hist(a[:, :3])
        self._row(t_ns, name, pose_map, dict(n=int(a.shape[0]), **extra))

    def write_arrays(self, t_ns: int, arrays: dict, pose_map, **row):
        """Format 4 (RECORDING_FORMAT_PROPOSAL.md section 3): one .npz payload per row, written with numpy.savez
        (uncompressed, no pickle: object arrays are refused; readers open it with allow_pickle=False), then the index
        row (after the file, as for images and points). `row` adds the type's row fields."""
        if self.format_version < FORMAT_VERSION_ULTRASONIC:
            raise ValueError(f"{self.id}: .npz payload rows exist only from format {FORMAT_VERSION_ULTRASONIC}")
        clash = {"i", "t_ns", "file", "pose_map"} & set(row)
        if clash:
            raise ValueError(f"{self.id}: row fields {sorted(clash)} are set by the writer")
        out = {}
        for k, a in arrays.items():
            a = np.ascontiguousarray(a)
            if a.dtype.hasobject:
                raise ValueError(f"{self.id}: array {k!r} has dtype object (pickle is not allowed)")
            out[k] = a
        name = f"{self.count:06d}.npz"
        with open(self.dir / name, "wb") as f:                # a file object: numpy adds no second suffix
            np.savez(f, **out)
        self._row(t_ns, name, pose_map, dict(row))

    def side_path(self, name: str) -> Path:
        """A per-stream extra file (prim_paths.json, invalid_reads.jsonl): sensors/<id>/<name>, never a payload name."""
        if "/" in name or name in ("meta.json", "index.jsonl") or name.split(".")[0].isdigit():
            raise ValueError(f"{name!r} is not a side-file name")
        return self.dir / name

    def close(self) -> dict:
        self._index.close()
        out = dict(sensor_id=self.id, type=self.meta.get("type"), frames=self.count, t_first_ns=self.t_first_ns,
                   t_last_ns=self.t_last_ns, rate_hz=self.meta.get("rate_hz"), dir=f"sensors/{self.id}")
        if self.meta.get("type") == "lidar" and self.meta.get("rate_hz"):
            # RTX anomaly summary (owner requirement 2026-11-22): in meta.json and in the manifest stream entry
            from mybots_runtime.sensors.lidar_quality import stream_anomalies
            self.meta["anomalies"] = out["anomalies"] = stream_anomalies(self._lidar_rows, self.meta["rate_hz"])
            self.meta["density_fingerprint"] = out["density_fingerprint"] = self._fp.as_dict()
            # per-scan flags known only at the end (R5d-thinned needs +-5 neighbours): scan_flags.json, merged by load_index
            sev = set(out["anomalies"]["severely_thinned_indices"])
            (self.dir / "scan_flags.json").write_text(json.dumps(
                dict(definition="GATES_V010 R5d-thinned", severely_thinned=sorted(sev))) + "\n")
            (self.dir / "meta.json").write_text(json.dumps(self.meta, indent=1) + "\n")
        return out


def read_arrays(path) -> dict:
    """The arrays of one format-4 .npz payload ({name: ndarray}); allow_pickle=False (no object arrays can load)."""
    with np.load(path, allow_pickle=False) as z:
        return {k: z[k] for k in z.files}


def load_index(run_dir, sensor_id, versions=READ_VERSIONS):
    """(meta, rows) of a stream. Dispatches on the format version (meta['format_version'] is set to the resolved
    version) and refuses unknown or missing versions, or versions outside `versions`."""
    d = Path(run_dir) / "sensors" / sensor_id
    meta = json.loads((d / "meta.json").read_text())
    v = format_version(meta)
    if v not in versions:
        raise UnsupportedRecording(f"{d}: recording format version {v}, this code path reads only {list(versions)} "
                                   f"(docs/RECORDING_FORMAT.md, 'Format versions')")
    meta = dict(meta, format_version=v)
    rows = [json.loads(l) for l in open(d / "index.jsonl")]
    fl = d / "scan_flags.json"
    if fl.is_file():                                        # end-of-recording per-scan flags (R5d-thinned)
        f = json.loads(fl.read_text())
        sev = set(f.get("severely_thinned", []))
        ins = {c: set(v) for c, v in (f.get("insufficient_data") or {}).items()}
        for r in rows:
            r["severely_thinned"] = r["i"] in sev
            r["insufficient_data"] = sorted(c for c, v in ins.items() if r["i"] in v)
    return meta, rows


def list_streams(run_dir) -> tuple:
    """(sensor ids this reader opens, notes) of a run, sorted. A stream whose `type` this reader does not open is
    skipped with a visible note (skip_note: the removed Physics Raycast, the not-yet-available RTX Acoustic, the D2
    unknown-type rule); the rest opens. Every note is also written to the log (logger "mybots.recording", WARNING).
    An unknown or missing format_version is still refused (format_version(), unchanged rule)."""
    d = Path(run_dir) / "sensors"
    ids, notes = [], []
    for s in sorted(p for p in d.iterdir() if p.is_dir()) if d.is_dir() else []:
        mp = s / "meta.json"
        if not mp.is_file():
            continue
        meta = json.loads(mp.read_text())
        format_version(meta)                                  # refuses an unknown / missing version
        note = skip_note(s.name, meta.get("type"))
        if note:
            notes.append(note)
            log_skip(run_dir, note)
        else:
            ids.append(s.name)
    return ids, notes


def log_skip(run_dir, note: str) -> None:
    """A skipped stream goes to the log as well as to the screen (user decision 2026-12-22)."""
    import logging
    logging.getLogger("mybots.recording").warning("%s: %s", Path(run_dir).name, note)


def load_index_v1(run_dir, sensor_id):
    """The pre-any-rate reading path (lidar t_ns = scene time, legacy de-skew). Refuses version-2 recordings loudly
    instead of producing wrong stamps / de-skew (regression: GATES_V010 R5c-format)."""
    return load_index(run_dir, sensor_id, versions=(1,))


def file_sha256(path) -> str:
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for b in iter(lambda: f.read(1 << 20), b""):
            h.update(b)
    return h.hexdigest()
