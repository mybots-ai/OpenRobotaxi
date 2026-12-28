"""Profile verification (gate G2, data/profile_verification_v010.json). Pure; shared by the runtime (run manifest) and
the Studio (Inspector).

Since v0.1.1 only verified lidars exist in the product (mybots_runtime.supported, config/supported_lidars.json); the
table is the single source of "verified", including the owner rules for RTX-defective profiles (applied by
tools/gates/r5/update_verification_table.py).

- `verification(name, type)`: the table row {'verified', 'reasons', ...} or None (not covered: the custom pinhole camera);
- `status(source, name, type)`: {'status', 'reasons'} for the run manifest.
"""
from __future__ import annotations

import json
from functools import lru_cache
from pathlib import Path
from typing import Optional

REPO = Path(__file__).resolve().parents[3]
FILE = REPO / "data" / "profile_verification_v010.json"


@lru_cache(maxsize=1)
def _raw_table() -> dict:
    try:
        return json.loads(FILE.read_text())
    except (OSError, ValueError):
        return {}


def _table() -> dict:
    return _raw_table().get("profiles", {})


def table_info() -> dict:
    """Version of the verification table (written into run manifests)."""
    t = _raw_table()
    return dict(file=str(FILE.relative_to(REPO)), schema=t.get("schema"), created=t.get("created"),
                timing=t.get("timing"), source=t.get("source"))


def verification(name: str, sensor_type: str) -> Optional[dict]:
    v = _table().get(name)
    if not v or v.get("type") != sensor_type:
        return None
    return v


def status(source: str, name: str, sensor_type: str) -> dict:
    """{'status': 'verified' | 'not verified' | 'not covered', 'reasons': [...]} for the run manifest."""
    v = verification(name, sensor_type)
    if v is None:
        return dict(status="not covered", reasons=["not in the verification table (e.g. a custom sensor)"])
    return dict(status="verified" if v.get("verified") else "not verified", reasons=list(v.get("reasons") or []))
