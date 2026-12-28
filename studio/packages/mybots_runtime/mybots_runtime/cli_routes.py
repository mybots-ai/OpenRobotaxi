"""`mybots-routes` (system python, Lanelet2): export the pinned campus's named routes and lane bounds as JSON for the
Studio's Drive setup map (the Kit app has no Lanelet2).

    python3 -m mybots_runtime.cli_routes --out workspace/cache/routes-<campus tag>.json
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

from mybots_runtime.pins import Pins
from mybots_runtime.route import Route


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    a = ap.parse_args(argv)
    env = Pins.load().environment
    routes_doc = json.loads((env.checkout / "data" / "routes.json").read_text())
    out = dict(schema="mybots.studio_routes/1", campus=env.tag, routes={}, lane_bounds=[])
    for name, r in routes_doc["routes"].items():
        rt = Route.from_lanelet2(env.checkout, name, step_m=1.0)
        out["routes"][name] = dict(length_m=round(rt.length_m, 1), description=r.get("description", ""),
                                   points=[[round(x, 2), round(y, 2)] for x, y in rt.points])
    import lanelet2
    from lanelet2.io import Origin
    from lanelet2.projection import UtmProjector
    org = json.loads((env.checkout / "maps" / "map_origin.json").read_text())
    lmap, _ = lanelet2.io.loadRobust(str(env.checkout / routes_doc["map"]), UtmProjector(Origin(org["latitude"], org["longitude"])))
    for p in lmap.pointLayer:
        if "local_x" in p.attributes:
            p.x, p.y = float(p.attributes["local_x"]), float(p.attributes["local_y"])
    for ll in lmap.laneletLayer:
        for b in (ll.leftBound, ll.rightBound):
            out["lane_bounds"].append([[round(q.x, 2), round(q.y, 2)] for q in b])
    Path(a.out).parent.mkdir(parents=True, exist_ok=True)
    Path(a.out).write_text(json.dumps(out))
    print(f"[routes] {len(out['routes'])} routes, {len(out['lane_bounds'])} lane bounds -> {a.out}")


if __name__ == "__main__":
    main()
