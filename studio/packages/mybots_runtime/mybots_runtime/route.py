"""Campus routes: load a named Lanelet2 route and expose its centreline in the map frame (pure; lanelet2 lazily).

Map frame = campus world = Lanelet2 local coordinates (campus `data/routes.json`, `maps/mybots_campus.osm`; the
local_x/local_y point tags are the map frame, as in the campus's tools/export_routes.py).

    route = Route.from_lanelet2(campus_checkout, "garage_hall_loop")   # system python (lanelet2 in the user site)
    route.to_json(path)                                                # the Isaac process reads the JSON copy
    route = Route.from_json(path)

The centreline is the concatenation of each lanelet's Lanelet2 centreline, resampled every `step_m`.
"""
from __future__ import annotations

import json
import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import List, Optional, Tuple

import numpy as np


@dataclass
class Route:
    name: str
    lanelet_ids: List[int]
    points: np.ndarray                  # (N, 2) map frame, resampled centreline
    source: dict = field(default_factory=dict)

    # ------------------------------------------------------------------ construction
    @classmethod
    def from_lanelet2(cls, campus_root, name: str, step_m: float = 0.5) -> "Route":
        import lanelet2  # noqa: F401  (system python; not available inside Isaac)
        from lanelet2.io import Origin
        from lanelet2.projection import UtmProjector
        root = Path(campus_root)
        routes = json.loads((root / "data" / "routes.json").read_text())
        r = routes["routes"][name]
        org = json.loads((root / "maps" / "map_origin.json").read_text())
        lmap, errs = lanelet2.io.loadRobust(str(root / routes["map"]), UtmProjector(Origin(org["latitude"], org["longitude"])))
        for p in lmap.pointLayer:                                # local_x/local_y = map frame
            if "local_x" in p.attributes:
                p.x, p.y = float(p.attributes["local_x"]), float(p.attributes["local_y"])
        pts: List[Tuple[float, float]] = []
        for lid in r["lanelet_ids"]:
            cl = lmap.laneletLayer[lid].centerline
            seg = [(float(q.x), float(q.y)) for q in cl]
            if pts and math.hypot(seg[0][0] - pts[-1][0], seg[0][1] - pts[-1][1]) < 1e-6:
                seg = seg[1:]
            pts += seg
        return cls(name=name, lanelet_ids=list(r["lanelet_ids"]), points=resample(np.array(pts), step_m),
                   source=dict(routes_file="data/routes.json", map=routes["map"], length_m_campus=r["length_m"],
                               lanelets=r["lanelets"], load_errors=len(errs)))

    @classmethod
    def from_json(cls, path) -> "Route":
        d = json.loads(Path(path).read_text())
        return cls(name=d["name"], lanelet_ids=d["lanelet_ids"], points=np.array(d["points"], float), source=d.get("source", {}))

    def to_json(self, path):
        Path(path).write_text(json.dumps(dict(schema="mybots.route/1", name=self.name, lanelet_ids=self.lanelet_ids,
                                              source=self.source, points=np.round(self.points, 4).tolist())) + "\n")

    # ------------------------------------------------------------------ geometry
    @property
    def s(self) -> np.ndarray:
        d = np.hypot(*np.diff(self.points, axis=0).T)
        return np.concatenate([[0.0], np.cumsum(d)])

    @property
    def length_m(self) -> float:
        return float(self.s[-1])

    def project(self, xy, hint: Optional[int] = None, window: int = 200) -> Tuple[float, float, int]:
        """(s along the route, signed lateral offset (+ = left of travel), segment index) of point xy.
        `hint` restricts the search to segments near a previous index (keeps loops from snapping to the wrong pass)."""
        P = self.points
        lo, hi = (0, len(P) - 1) if hint is None else (max(0, hint - window), min(len(P) - 1, hint + window))
        a, b = P[lo:hi], P[lo + 1:hi + 1]
        ab = b - a
        L2 = np.maximum((ab ** 2).sum(1), 1e-12)
        t = np.clip(((np.asarray(xy) - a) * ab).sum(1) / L2, 0.0, 1.0)
        proj = a + ab * t[:, None]
        d = np.hypot(*(np.asarray(xy) - proj).T)
        i = int(np.argmin(d))
        seg = lo + i
        cross = ab[i, 0] * (xy[1] - a[i, 1]) - ab[i, 1] * (xy[0] - a[i, 0])
        s = float(self.s[seg] + t[i] * math.sqrt(L2[i]))
        return s, float(math.copysign(d[i], cross)), seg

    def point_at(self, s: float) -> np.ndarray:
        S = self.s
        s = min(max(s, 0.0), S[-1])
        i = min(int(np.searchsorted(S, s, side="right")) - 1, len(S) - 2)
        f = (s - S[i]) / max(S[i + 1] - S[i], 1e-12)
        return self.points[i] + f * (self.points[i + 1] - self.points[i])

    def heading_at(self, s: float) -> float:
        a, b = self.point_at(s - 0.5), self.point_at(s + 0.5)
        return math.atan2(b[1] - a[1], b[0] - a[0])

    def curvature_at(self, s: float, ds: float = 2.0) -> float:
        h1, h2 = self.heading_at(s - ds), self.heading_at(s + ds)
        dh = (h2 - h1 + math.pi) % (2 * math.pi) - math.pi
        return dh / (2 * ds)


def resample(pts: np.ndarray, step: float) -> np.ndarray:
    d = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(pts, axis=0).T))])
    n = max(2, int(math.ceil(d[-1] / step)) + 1)
    s = np.linspace(0.0, d[-1], n)
    return np.stack([np.interp(s, d, pts[:, 0]), np.interp(s, d, pts[:, 1])], 1)
