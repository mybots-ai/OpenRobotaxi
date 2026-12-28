"""Repository root of this Studio checkout."""
import os
from pathlib import Path


def repo_root() -> Path:
    env = os.environ.get("MYBOTS_STUDIO_REPO")
    # .../packages/mybots_studio/exts/mybots.studio/mybots/studio/core/paths.py -> parents[7] = repo
    return Path(env) if env else Path(__file__).resolve().parents[7]
