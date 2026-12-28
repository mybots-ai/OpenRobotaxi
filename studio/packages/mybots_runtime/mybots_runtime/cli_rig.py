"""``mybots-rig``: validate a rig, print a rig's coverage (pure; system python3).

    python3 -m mybots_runtime.cli_rig validate rigs/examples/or68_first_drive.rig.json
    python3 -m mybots_runtime.cli_rig coverage rigs/examples/or68_first_drive.rig.json [--png out.png]
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

from mybots_runtime import coverage as cov
from mybots_runtime.pins import Pins, VehicleNotInstalled
from mybots_runtime.profiles import ProfileTable
from mybots_runtime.supported import UnsupportedProfile
from mybots_runtime.rig.model import Rig
from mybots_runtime.rig.validate import errors, validate
from mybots_runtime.vehicle.release import VehicleRelease


def _ctx(rig_file):
    tag = (json.loads(Path(rig_file).read_text()).get("vehicle") or {}).get("tag") or ""   # the vehicle the rig was made for
    try:
        pins = Pins.load(vehicle_tag=tag)
        if tag and not Pins.installed(tag):
            raise VehicleNotInstalled(tag)
    except VehicleNotInstalled as e:
        print(f"REFUSED: {rig_file}: {e}", file=sys.stderr)
        sys.exit(2)
    r = pins.check_all()
    if not r.ok:
        print("PINS FAIL: " + "; ".join(r.problems), file=sys.stderr)
        sys.exit(2)
    veh = VehicleRelease.from_pin(pins.vehicle)
    est = veh.estimates_in_use()
    if est:
        print(f"WARNING: vehicle {pins.vehicle.tag} declares ESTIMATE values: {[e['name'] for e in est]} - turning radius "
              f"and braking/stopping distances are not trustworthy until real vehicle data is provided", file=sys.stderr)
    return pins, veh, ProfileTable.load(pins.isaac_version)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(prog="mybots-rig")
    sub = ap.add_subparsers(dest="cmd", required=True)
    v = sub.add_parser("validate"); v.add_argument("rig")
    c = sub.add_parser("coverage"); c.add_argument("rig"); c.add_argument("--png"); c.add_argument("--height", type=float, default=0.5)
    a = ap.parse_args(argv)
    pins, veh, prof = _ctx(a.rig)
    try:
        rig = Rig.load(a.rig)
    except UnsupportedProfile as e:                          # V11-supported
        print(f"ERROR   profile_not_supported  {e}", file=sys.stderr)
        return 1
    except ValueError as e:                                  # design mounts (RigRefused), damaged file
        print(f"ERROR   rig_refused            {e}", file=sys.stderr)
        return 1
    issues = validate(rig, veh, prof, pins.vehicle.tag)
    for x in issues:
        print(f"{x.level.upper():7s} {x.code:22s} {x.where:28s} {x.message}")
    if a.cmd == "coverage" and not errors(issues):
        fovs = [cov.sensor_fov(s, veh.mounts[s.mount], prof.get(s.profile["source"], s.type, s.profile["name"]))
                for s in rig.sensors if s.enabled and s.profile.get("source") != "design_placeholder"
                and s.type in ("camera", "lidar")]                    # as the Studio coverage view (v0.2.0: no radar or ultrasonic zones)
        cm = cov.compute(fovs, veh.geometry)
        print(json.dumps(cm.stats[a.height], indent=1))
        for w in cov.coverage_warnings(cm, a.height):
            print("WARNING coverage", w)
        if a.png:
            from PIL import Image
            Image.fromarray(cov.render_rgb(cm, a.height)).resize((600, 600), 0).save(a.png)
    print(f"{len(errors(issues))} error(s), {len(issues) - len(errors(issues))} warning(s)")
    from mybots_runtime.rig.validate import simulation_blockers
    blockers = simulation_blockers(rig, veh, prof)
    print("simulation: " + ("REFUSED - " + "; ".join(blockers) if blockers else "allowed"))
    return 1 if errors(issues) else 0


if __name__ == "__main__":
    sys.exit(main())
