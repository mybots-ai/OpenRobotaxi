"""Room camera recording thinning, rule C38 (APPROVED 2026-12-16, user, round 1 D18 with its condition, round 2 item 1).
Pure python (no Kit). Deletes recorded camera frames, so every precondition below is checked and any failure refuses
the whole thinning with nothing deleted.

C38, Value cell verbatim (CALIBRATION_PASS_RULES_DRAFT.md section 8, revision 8, FROZEN):
"""
from __future__ import annotations

import hashlib
import json
import os
import time
from pathlib import Path

RULE_ROW = "C38"
RULE_TEXT = ("keep every 10th frame, all detections, all checksums; delete the rest only after the camera estimator "
             "output AND all frame checksums are written AND verified (every kept and to-be-deleted frame re-hashed "
             "against the manifest, `result.json` hash recorded); write a thinning log (rule text, list of deleted "
             "frames with their sha256) kept with the recording; recording marked \"thinned\"")
__doc__ += f'\n"{RULE_TEXT}"\n' + """
How each part is met here:
- "all checksums": write_checksums() hashes every recorded frame of the stream (sha256) into
  sensors/<id>/checksums.json BEFORE anything is deleted; the file is never deleted.
- "verified (every kept and to-be-deleted frame re-hashed against the manifest)": thin_stream() re-hashes every frame
  against checksums.json first; one mismatch or missing frame refuses.
- "camera estimator output ... written": the estimator output file must exist and hold one entry per recorded frame
  under "frames" (the detections of every frame: "all detections"); its sha256 goes into the log.
- "result.json hash recorded": result.json must exist (the runner thins after writing it); its sha256 goes into the log.
- "keep every 10th frame": rows with i % 10 == 0 are kept (i = the recording's own frame index).
- "thinning log": sensors/<id>/thinning_log.json: rule row and text, every deleted frame with i, file, t_ns, sha256;
  the kept frames are re-hashed after the deletion and the result is in the log.
- "recording marked thinned": meta.json gets a "thinning" block (additive key; S's readers ignore unknown keys) and the
  manifest's stream entry is not changed; index.jsonl is not changed (it still lists every recorded frame, so the
  frame count of the recording stays visible; a reader must check the file exists: `kept_files` in the log).
"""

KEEP_EVERY = int(json.loads((Path(__file__).resolve().parent / "frozen_limits_rev8.json").read_text())
                 ["values"]["THIN_keep_every"]["value"])      # C38 "keep every 10th frame", from the frozen values file


class ThinningRefused(RuntimeError):
    """A C38 precondition failed: nothing was deleted."""


def sha256_file(path) -> str:
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for b in iter(lambda: f.read(1 << 20), b""):
            h.update(b)
    return h.hexdigest()


def _stream(run_dir, sensor_id):
    d = Path(run_dir) / "sensors" / sensor_id
    meta = json.loads((d / "meta.json").read_text())
    rows = [json.loads(l) for l in open(d / "index.jsonl")]
    return d, meta, rows


def write_checksums(run_dir, sensor_id) -> Path:
    """sha256 of every recorded frame of the stream -> sensors/<id>/checksums.json (refuses to overwrite)."""
    d, meta, rows = _stream(run_dir, sensor_id)
    p = d / "checksums.json"
    if p.exists():
        raise ThinningRefused(f"{p} exists already: checksums are written once")
    missing = [r["file"] for r in rows if not (d / r["file"]).is_file()]
    if missing:
        raise ThinningRefused(f"{sensor_id}: {len(missing)} recorded frames missing before checksums ({missing[:3]})")
    doc = dict(schema="mybots.calibration.frame_checksums/1", sensor_id=sensor_id, algorithm="sha256",
               written_utc=time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
               frames={r["file"]: sha256_file(d / r["file"]) for r in rows})
    tmp = p.with_name(p.name + ".tmp")
    tmp.write_text(json.dumps(doc, indent=0, sort_keys=True))
    os.replace(tmp, p)
    return p


def verify(d: Path, files, checksums: dict) -> list:
    """Re-hash files against checksums; returns the problems (empty = all verified)."""
    bad = []
    for f in files:
        want = checksums.get(f)
        if want is None:
            bad.append(f"{f}: not in checksums.json")
        elif not (d / f).is_file():
            bad.append(f"{f}: missing")
        elif sha256_file(d / f) != want:
            bad.append(f"{f}: sha256 differs from checksums.json")
    return bad


def plan(rows, keep_every: int = KEEP_EVERY):
    """(kept rows, rows to delete): i % keep_every == 0 is kept."""
    if int(keep_every) != keep_every or keep_every < 1:
        raise ValueError("keep_every must be a positive integer")
    keep = [r for r in rows if r["i"] % keep_every == 0]
    drop = [r for r in rows if r["i"] % keep_every != 0]
    return keep, drop


def thin_stream(run_dir, sensor_id: str, estimator_output, result_json, keep_every: int = KEEP_EVERY) -> dict:
    """C38 on one camera stream. Refuses (ThinningRefused, nothing deleted) unless: the stream is a camera, not thinned
    yet; checksums.json exists and EVERY frame re-hashes to it; the estimator output exists with one entry per recorded
    frame under "frames"; result.json exists. Then deletes the frames with i % keep_every != 0, re-hashes the kept
    frames, writes thinning_log.json and marks meta.json."""
    d, meta, rows = _stream(run_dir, sensor_id)
    if meta.get("type") != "camera":
        raise ThinningRefused(f"{sensor_id}: type {meta.get('type')}, C38 thins camera recordings only")
    if meta.get("thinning") or (d / "thinning_log.json").exists():
        raise ThinningRefused(f"{sensor_id}: already thinned")
    cpath = d / "checksums.json"
    if not cpath.is_file():
        raise ThinningRefused(f"{sensor_id}: no checksums.json (write_checksums first)")
    checks = json.loads(cpath.read_text())["frames"]
    if len(checks) != len(rows):
        raise ThinningRefused(f"{sensor_id}: checksums.json has {len(checks)} frames, the index {len(rows)}")
    bad = verify(d, [r["file"] for r in rows], checks)
    if bad:
        raise ThinningRefused(f"{sensor_id}: verification failed before deletion: {bad[:5]}")
    est = Path(estimator_output)
    if not est.is_file():
        raise ThinningRefused(f"{sensor_id}: estimator output {est} missing")
    ed = json.loads(est.read_text())
    frames = ed.get("frames")
    if not isinstance(frames, list) or sorted(int(f["i"]) for f in frames) != [r["i"] for r in rows]:
        raise ThinningRefused(f"{sensor_id}: estimator output must hold one entry per recorded frame under 'frames' "
                              f"(all detections) before any frame is deleted")
    res = Path(result_json)
    if not res.is_file():
        raise ThinningRefused(f"{sensor_id}: {res} missing (its hash is recorded before deletion)")
    keep, drop = plan(rows, keep_every)
    log = dict(schema="mybots.calibration.thinning/1", rule_row=RULE_ROW, rule_text=RULE_TEXT, keep_every=keep_every,
               sensor_id=sensor_id, started_utc=time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
               frames_recorded=len(rows), frames_kept=len(keep), frames_deleted=len(drop),
               checksums=dict(file="checksums.json", sha256=sha256_file(cpath), verified_before_deletion=len(rows)),
               estimator_output=dict(path=str(est), sha256=sha256_file(est), frames=len(frames)),
               result_json=dict(path=str(res), sha256=sha256_file(res)),
               kept_files=[r["file"] for r in keep],
               deleted=[dict(i=r["i"], file=r["file"], t_ns=r.get("t_ns"), sha256=checks[r["file"]]) for r in drop])
    lp = d / "thinning_log.json"
    tmp = lp.with_name(lp.name + ".tmp")
    tmp.write_text(json.dumps(dict(log, status="deleting"), indent=0))
    os.replace(tmp, lp)                                   # the log exists before the first deletion
    for r in drop:
        (d / r["file"]).unlink()
    after = verify(d, [r["file"] for r in keep], checks)
    log.update(status="thinned" if not after else "thinned, kept-frame verification FAILED",
               kept_reverified=len(keep) - len(after), kept_problems=after,
               finished_utc=time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()))
    tmp.write_text(json.dumps(log, indent=0))
    os.replace(tmp, lp)
    meta["thinning"] = dict(thinned=True, rule_row=RULE_ROW, keep_every=keep_every, frames_recorded=len(rows),
                            frames_kept=len(keep), log="thinning_log.json", log_sha256=sha256_file(lp))
    mp = d / "meta.json"
    tmp = mp.with_name(mp.name + ".tmp")
    tmp.write_text(json.dumps(meta, indent=1) + "\n")
    os.replace(tmp, mp)
    return dict(sensor_id=sensor_id, status=log["status"], kept=len(keep), deleted=len(drop),
                log=str(lp), kept_problems=after)


def main(argv=None):
    import argparse
    ap = argparse.ArgumentParser(description="C38 thinning of one recorded room camera stream (deletes frames)")
    ap.add_argument("run_dir")
    ap.add_argument("sensor_id")
    ap.add_argument("--estimator-output", required=True)
    ap.add_argument("--result-json", required=True)
    a = ap.parse_args(argv)
    d = Path(a.run_dir) / "sensors" / a.sensor_id
    if not (d / "checksums.json").exists():
        write_checksums(a.run_dir, a.sensor_id)
    print(json.dumps(thin_stream(a.run_dir, a.sensor_id, a.estimator_output, a.result_json), indent=1))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
