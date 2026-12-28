"""Room lidar material IDs (GMO matId) and object IDs (GMO objId) per return (D5, user decision 2026-12-17: the same
recording method as the campus objId branch and tools/gates/or68/matid_run.py). Pure numpy, no Kit at import.

MIRRORS the campus repo's isaac/lidar_objid.py at commit fd599f36174e2e6f86ca2943cf2d85ddb28458a8 ("v0.6.7 lidar objid:
never-raising recording, ..."): objid_rows, full_ids, table, merge_stable_id_map are copied with the same decoding; the
campus file is not imported (other repo) and not edited. Tests mirror its tests/test_lidar_objid.py
(tests/v020_calibration/test_room_lidar_objid.py).

Method (NVIDIA Isaac Sim 6.1, files under /opt/IsaacSim):
  * Kit launch argument  --/rtx-transient/stableIds/enabled=true  ("StableIdMap output must be enabled via
    --/rtx-transient/stableIds/enabled=true", passed as SimulationApp extra_args:
    standalone_examples/api/isaacsim.sensors.experimental.rtx/resolve_lidar_object_ids.py:31 and :48-56). The room
    passes it as a launch argument of its own Kit process (Session.extra_kit_args), never in a global Kit config
    (kit_isolation unchanged).
  * annotator "stable-id-map" on the LidarSensor next to "generic-model-output" (exts/isaacsim.sensors.experimental.rtx/
    isaacsim/sensors/experimental/rtx/impl/_common.py:16-19 ANNOTATOR_SPEC, _sensor_base.py:41-44 ANNOTATOR; read with
    get_data, _sensor_base.py:754-764; usage example impl/utils.py:130-136).
  * GMO objId: one 128-bit stable ID per return, 16 bytes little-endian; the integer equals the key of
    parse_stable_id_map_data (impl/utils.py:150-171 parse_object_ids; impl/utils.py:95-147 parse_stable_id_map_data).
    objId is filled at aux_output_level EXTRA or FULL (resolve_lidar_object_ids.py:32); the room lidar is created with
    "EXTRA" (session.py Lidar.create kw).
  * IDs with no map entry are legal (procedural geometry, unexpanded submeshes, renderer-internal instances):
    map.get(id) (impl/utils.py:104-121). They are kept with path None.
  * matId: the GMO matId per return, as tools/gates/or68/matid_run.py keeps it (`mat`); it is NVIDIA's encoded ID of
    the non-visual material (base + coating << 8 + attributes << 11, exts/isaacsim.core.experimental.materials/
    isaacsim/core/experimental/materials/impl/non_visual_material.py:243-258; CONFIRMED in our data:
    docs/LIDAR_MATERIAL_IDS.md:57, painted steel = 258).

Room layout (differs from the campus' one npz per station because the room records a stream): two extra columns of the
lidar stream's points array, "matId" and "obj" (float32 like the other columns; exact for integers below 2**24), and one
table per lidar, sensors/<id>/<id>_objects.json (index -> stable ID, prim path, points), written at close. The local
index is per run and per lidar: an ID gets the next index the first time it is seen (the IDs new in one scan in
(high, low) 64-bit order, as campus local_index orders them; matid_run.py INDEX.setdefault likewise). Local indexes are
NOT comparable across runs; pair runs by prim path. A return whose objId could not be read has obj = -1; a missing
matId is -1. Never raises into the recorder: errors are counted and listed in the table file.
"""
from __future__ import annotations

import json
from pathlib import Path

KIT_SETTING = "/rtx-transient/stableIds/enabled"
LAUNCH_ARG = f"--{KIT_SETTING}=true"
ANNOTATOR = "stable-id-map"
COLUMNS = ("matId", "obj")
UNKNOWN = None                        # path of an ID without a StableIdMap entry
MISSING = -1                          # column value when the GMO field could not be read
SOURCE_COMMIT = "fd599f36174e2e6f86ca2943cf2d85ddb28458a8"   # campus isaac/lidar_objid.py mirrored


# ---------------------------------------------------------------------------- copied from campus isaac/lidar_objid.py
def objid_rows(obj_id, n: int) -> "np.ndarray":
    """The first n 128-bit object IDs of a GMO objId buffer as an (n, 16) uint8 copy (little-endian bytes).
    Accepts the dtypes parse_object_ids accepts (uint8 flat or (n,16), uint32 (n,4), uint64 (n,2))."""
    import numpy as np
    a = np.ascontiguousarray(obj_id)
    if a.dtype not in (np.uint8, np.uint32, np.uint64):
        raise ValueError(f"objId dtype {a.dtype}: expected uint8, uint32 or uint64 (as parse_object_ids)")
    b = a.view(np.uint8).reshape(-1, 16)
    if b.shape[0] < n:
        raise ValueError(f"objId has {b.shape[0]} IDs for {n} points")
    return b[:n].copy()


def full_ids(rows: "np.ndarray") -> list:
    """(k, 16) uint8 rows -> Python ints, identical to int.from_bytes(row, 'little') (parse_object_ids)."""
    import numpy as np
    q = np.ascontiguousarray(rows, dtype=np.uint8).view("<u8").reshape(-1, 2)
    return [(int(hi) << 64) | int(lo) for lo, hi in q]


def table(ids: list, names: dict, counts=None) -> list:
    """Index -> {stable_id (decimal string), path (None if the StableIdMap has no entry), points}."""
    rows = []
    for k, f in enumerate(ids):
        p = names.get(f, UNKNOWN)
        rows.append(dict(index=k, stable_id=str(f), path=p if p is None else str(p),
                         points=None if counts is None else int(counts[k])))
    return rows


def _err(e: BaseException) -> str:
    return f"{type(e).__name__}: {e}"


def merge_stable_id_map(names: dict, fetch, parse):
    """One frame's StableIdMap into names: fetch() -> (data, info) (sensor.get_data(ANNOTATOR)), parse(data) ->
    {id: path} (parse_stable_id_map_data). Any exception is returned as a string (None on success) and never raised.
    names is updated all at once or not at all."""
    try:
        sid, _ = fetch()
        if sid is not None and len(sid):
            names.update({int(k): str(v) for k, v in parse(sid).items()})
        return None
    except Exception as e:  # noqa: BLE001 - recorded into the lidar's objects table, never stops the recording
        return _err(e)


# ---------------------------------------------------------------------------- room: one table per lidar and run
class RunObjects:
    """Run-wide 128-bit ID -> local index of one lidar stream, the merged StableIdMap and the error counts."""

    def __init__(self, sensor_id: str):
        self.sensor_id = sensor_id
        self.index = {}                    # full 128-bit ID -> local index
        self.counts = []                   # returns per local index
        self.names = {}                    # merged StableIdMap
        self.errors = {}                   # message -> count

    def _error(self, msg: str) -> None:
        self.errors[msg] = self.errors.get(msg, 0) + 1

    def columns(self, gm, n: int, fetch_map, parse_map) -> dict:
        """{"matId": float32 (n,), "obj": float32 (n,)} for one GMO frame with n returns. fetch_map() ->
        (stable-id-map data, info), parse_map = parse_stable_id_map_data; the map is fetched only when the frame has
        an ID that has no name yet (as matid_run.py). Never raises: a field that cannot be read gives MISSING."""
        import numpy as np
        out = {}
        try:
            out["matId"] = np.asarray(gm.matId[:n]).astype(np.float32)
            if len(out["matId"]) != n:
                raise ValueError(f"matId has {len(out['matId'])} values for {n} returns")
        except Exception as e:  # noqa: BLE001
            self._error(f"matId: {_err(e)}")
            out["matId"] = np.full(n, MISSING, np.float32)
        try:
            rows = objid_rows(gm.objId, n)
            q = rows.view("<u8").reshape(-1, 2)
            uniq, inv = np.unique(q[:, ::-1], axis=0, return_inverse=True)     # (hi, lo): campus local_index order
            ids = [(int(hi) << 64) | int(lo) for hi, lo in uniq]
            local = np.empty(len(ids), np.int64)
            for k, f in enumerate(ids):
                j = self.index.get(f)
                if j is None:
                    j = self.index[f] = len(self.counts)
                    self.counts.append(0)
                local[k] = j
            cnt = np.bincount(np.asarray(inv).reshape(-1), minlength=len(ids))
            for k, c in enumerate(cnt):
                self.counts[int(local[k])] += int(c)
            out["obj"] = local[np.asarray(inv).reshape(-1)].astype(np.float32)
            if any(f not in self.names for f in ids):
                err = merge_stable_id_map(self.names, fetch_map, parse_map)
                if err:
                    self._error(f"stable-id-map: {err}")
        except Exception as e:  # noqa: BLE001
            self._error(f"objId: {_err(e)}")
            out["obj"] = np.full(n, MISSING, np.float32)
        return out

    def rows(self) -> list:
        ids = [None] * len(self.index)
        for f, k in self.index.items():
            ids[k] = f
        return table(ids, self.names, self.counts)

    def write(self, path: Path) -> dict:
        """sensors/<id>/<id>_objects.json; returns its summary."""
        rows = self.rows()
        summary = dict(objects=len(rows), objects_unmapped=sum(r["path"] is None for r in rows),
                       points=int(sum(self.counts)), points_unmapped=int(sum(r["points"] for r in rows if r["path"] is None)),
                       names_in_map=len(self.names), errors=dict(self.errors))
        Path(path).write_text(json.dumps(dict(
            sensor=self.sensor_id, method="stable-id-map + GMO objId (tools/v020/calibration/lidar_objid.py, mirrors "
                                          f"campus isaac/lidar_objid.py at {SOURCE_COMMIT[:7]})",
            kit_setting=LAUNCH_ARG, columns=dict(matId="GMO matId per return", obj="local index into objects; -1 = "
                                                 "objId not read"),
            summary=summary, objects=rows), indent=1) + "\n")
        return dict(summary, table=Path(path).name)


def load_objects(path) -> dict:
    """{local index: prim path or None} from a <id>_objects.json."""
    d = json.loads(Path(path).read_text())
    return {int(r["index"]): r["path"] for r in d["objects"]}
