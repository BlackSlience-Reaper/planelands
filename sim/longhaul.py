"""Long-haul jet-ferry routes between landing sites (shared/sites.json "routes"): Shanghai -> Tokyo,
Shanghai -> Edwards, ...  A what-if on top of the jet ferry (sim/engines.py, sim/gnc/powered.py).

Every landing site is its own 204.8 km map (and its own Simulator), so a route between two of them is
flown in three parts:

    leg 1    the departure: take-off from the origin site's own runway and the climb out along the
             great circle to the exit point EXIT_R from the runway, near the edge of the map.  Flown by
             the full simulation, by the autopilot or by hand.
    cruise   the ocean crossing between the two maps: not simulated step by step (hours of straight
             and level flight at 6.8 km), but computed here - distance along the great circle from
             where leg 1 really ended to the entry point, time at the cruise speed, fuel, and the
             air-to-air refuellings it takes.  The client shows it time-compressed (web/js/ui/longhaul.js).
    leg 2    the arrival: from the entry point ENTRY_R out on the destination site's map, at the cruise
             altitude and speed, engines running - the jet ferry's own en-route, cut and glide approach.

Fuel: the tank holds JET_CAP (9.5 t) and the orbiter burns ~20 t an hour at the cruise (a lifting body
with a lift-to-drag ratio near 4.5 needs ~200 kN of thrust), so no tank it could carry would cross an
ocean.  The cruise is therefore flown with tankers: whenever the tank is down to REFUEL_AT it is filled
again, and a last top-up before the entry point brings it into leg 2 with at least TOPUP_MIN.  The
refuellings are counted, not flown.

Geometry: the sites' maps are azimuthal equidistant around their runway centre (worldgen/realsite.py),
so a great circle through the centre is a straight line on the map with true distances - the exit
and entry points lie on the course line exactly.  Everything here is on a sphere of radius R_EARTH;
the maps use the local Gaussian sphere, a difference of a few hundred metres over 85 km.
"""
from __future__ import annotations

import json
import math
import os

from .atmosphere import RHO0, atmosphere

R_EARTH = 6371008.8
EXIT_R = 85000.0          # leg 1 ends this far from the origin runway centre (map half-width 102.4 km)
EXIT_MIN_AGL = 1500.0     # ... and at least this high above the ground (else it goes on to EXIT_R_MAX)
EXIT_R_MAX = 98000.0      # ... or here at any height: the edge of the map
ENTRY_R = 90000.0         # leg 2 starts this far from the destination runway centre
CRUISE_ALT = 6800.0       # m: the ceiling of the four turbojets at cruise weight (sim/gnc/powered.py)
CRUISE_KEAS = 260.0
CRUISE_FLOW = 5.6         # kg/s at 260 KEAS / 6.8 km, ~95 t (measured in leg-2 cruise, sim/engines.py TSFC)
CLIMB_RATE = 6.0          # m/s: the rest of the climb to CRUISE_ALT after leg 1 (heavy, near the ceiling)
CLIMB_FLOW = 7.0          # kg/s at full power up there
JET_CAP = 9500.0          # sim/systems.py JET_CAP
REFUEL_AT = 2500.0        # kg: the tanker meets the orbiter when the tank is down to this
TOPUP_MIN = 8500.0        # kg: less than this left at the entry point: a last top-up ~3 min before it
LEG1_S = 660.0            # s: typical leg 1 (roll, climb out to EXIT_R) - for the route preview only
LEG2_S = 720.0            # s: typical leg 2 (ENTRY_R to wheels stop)


def _root():
    return os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def _load(name):
    p = os.path.join(_root(), "shared", name)
    if not os.path.exists(p):                 # browser build: sim/ only (one site, no long routes)
        return {}
    with open(p, "r", encoding="utf-8") as f:
        return json.load(f)


def sites() -> dict:
    """Site id -> {id, name_zh, short_zh, lat, lon, elev, ends} (the runway centre: the map's origin)."""
    s = _load("sites.json")
    world = _load("world.json")
    out = {}
    for site in s.get("sites", []):
        w = site.get("world") or {}
        geo = {**world.get("geo", {}), **w.get("geo", {})}
        rw = {**world.get("runway", {}), **w.get("runway", {})}
        if "lat" not in geo:
            continue
        out[site["id"]] = {"id": site["id"], "name_zh": site.get("name_zh", site["id"]),
                           "short_zh": site.get("short_zh") or site.get("name_zh") or site["id"],
                           "lat": float(geo["lat"]), "lon": float(geo["lon"]),
                           "elev": float(rw.get("elevation", 0.0)), "ends": list(rw.get("ends", []))}
    return out


def routes() -> dict:
    """Route id -> its entry of sites.json "routes" (only those whose two sites exist)."""
    ss = sites()
    return {r["id"]: r for r in _load("sites.json").get("routes", []) if r.get("from") in ss and r.get("to") in ss}


# ---------------------------------------------------------------------- sphere
def gc_dist(a, b):
    p1, l1, p2, l2 = map(math.radians, (a[0], a[1], b[0], b[1]))
    h = math.sin((p2 - p1) / 2) ** 2 + math.cos(p1) * math.cos(p2) * math.sin((l2 - l1) / 2) ** 2
    return 2.0 * R_EARTH * math.asin(min(1.0, math.sqrt(h)))


def gc_bearing(a, b):
    """Initial true course from a to b [deg]."""
    p1, l1, p2, l2 = map(math.radians, (a[0], a[1], b[0], b[1]))
    y = math.sin(l2 - l1) * math.cos(p2)
    x = math.cos(p1) * math.sin(p2) - math.sin(p1) * math.cos(p2) * math.cos(l2 - l1)
    return math.degrees(math.atan2(y, x)) % 360.0


def gc_point(a, brg, d):
    """The point d metres from a on the initial course brg [deg]."""
    p1, l1, th, c = math.radians(a[0]), math.radians(a[1]), math.radians(brg), d / R_EARTH
    p2 = math.asin(math.sin(p1) * math.cos(c) + math.cos(p1) * math.sin(c) * math.cos(th))
    l2 = l1 + math.atan2(math.sin(th) * math.sin(c) * math.cos(p1), math.cos(c) - math.sin(p1) * math.sin(p2))
    return (math.degrees(p2), (math.degrees(l2) + 540.0) % 360.0 - 180.0)


def gc_interp(a, b, f):
    """The point a fraction f of the way from a to b along the great circle."""
    d = gc_dist(a, b)
    return gc_point(a, gc_bearing(a, b), f * d) if d > 1.0 else a


def en_to_ll(site, e, n):
    """Map E / N of a site (azimuthal equidistant around its runway centre) -> lat / lon."""
    return gc_point((site["lat"], site["lon"]), math.degrees(math.atan2(e, n)), math.hypot(e, n))


def ll_to_en(site, ll):
    d = gc_dist((site["lat"], site["lon"]), ll)
    b = math.radians(gc_bearing((site["lat"], site["lon"]), ll))
    return (d * math.sin(b), d * math.cos(b))


# ---------------------------------------------------------------------- the route
def cruise_tas(alt=CRUISE_ALT, keas=CRUISE_KEAS):
    return keas * 0.514444 * math.sqrt(RHO0 / atmosphere(alt)[2])


def cruise(dep_site, dest_site, exit_ll, exit_alt, exit_fuel):
    """The ocean crossing from where leg 1 ended (exit_ll, m MSL, kg of fuel) to the entry point of the
    destination map: distance, time, fuel, the refuellings (fractions along the way) and the state at
    the entry point.  The entry point is ENTRY_R from the destination on the great circle from the exit
    point, so the arrival comes in on the course actually flown."""
    dll = (dest_site["lat"], dest_site["lon"])
    brg_in = gc_bearing(dll, exit_ll)                    # from the destination toward where we come from
    entry_ll = gc_point(dll, brg_in, ENTRY_R)
    D = gc_dist(exit_ll, entry_ll)
    V = cruise_tas()
    # the rest of the climb to the cruise altitude, at a slower ground speed and a higher fuel flow
    t_climb = max(CRUISE_ALT - float(exit_alt), 0.0) / CLIMB_RATE
    d_climb = min(t_climb * 0.85 * V, D)
    t = t_climb + (D - d_climb) / V
    burn = CLIMB_FLOW * t_climb + CRUISE_FLOW * (t - t_climb)
    # fuel along the way: a refuelling whenever the tank is down to REFUEL_AT, a last top-up before the
    # entry point if the tank would bring less than TOPUP_MIN into leg 2
    fuel = float(exit_fuel)
    refuels = []
    tt, step = 0.0, 10.0
    while tt < t:
        flow = CLIMB_FLOW if tt < t_climb else CRUISE_FLOW
        fuel -= flow * step
        tt += step
        if fuel <= REFUEL_AT and tt < t:
            refuels.append({"f": tt / t, "took": JET_CAP - fuel})
            fuel = JET_CAP
    if fuel < TOPUP_MIN:
        # the top-up ~3 min before the entry point: fills the tank, minus what is burnt after it
        f_last = max(0.0, 1.0 - 180.0 / max(t, 1.0))
        after = CRUISE_FLOW * t * (1.0 - f_last)
        took = JET_CAP - (fuel + after)
        refuels.append({"f": f_last, "took": took})
        fuel = JET_CAP - after
    took = sum(r["took"] for r in refuels)
    return {"dist": D, "time": t, "burn": burn, "refuels": refuels, "n_refuel": len(refuels), "took": took,
            "fuel_in": float(exit_fuel), "fuel_out": fuel, "tas": V, "alt": CRUISE_ALT,
            "exit": list(exit_ll), "entry": list(entry_ll), "brg_in": brg_in,
            "entry_en": list(ll_to_en(dest_site, entry_ll))}


def plan(route_id, exit_fuel=None):
    """Route preview: the two sites, the great-circle distance, the exit point on the origin's map, the
    nominal cruise and the total time and fuel.  exit_fuel: fuel at the end of leg 1 (default: a full tank
    less a typical climb-out)."""
    r = routes().get(route_id)
    if r is None:
        raise ValueError(f"unknown long-haul route {route_id!r}")
    ss = sites()
    a, b = ss[r["from"]], ss[r["to"]]
    all_ll, bll = (a["lat"], a["lon"]), (b["lat"], b["lon"])
    D = gc_dist(all_ll, bll)
    brg = gc_bearing(all_ll, bll)
    exit_ll = gc_point(all_ll, brg, EXIT_R)
    f1 = JET_CAP - 4000.0 if exit_fuel is None else float(exit_fuel)
    c = cruise(a, b, exit_ll, 5000.0, f1)
    burn = (JET_CAP - f1) + c["burn"] + 3500.0
    return {"route": route_id, "name_zh": r.get("name_zh") or f"{a['short_zh']} → {b['short_zh']}",
            "desc_zh": r.get("desc_zh", ""), "group": r.get("group", ""),
            "from": a["id"], "to": b["id"], "from_zh": a["short_zh"], "to_zh": b["short_zh"],
            "from_ll": list(all_ll), "to_ll": list(bll), "dist": D, "course": brg,
            "exit_en": [EXIT_R * math.sin(math.radians(brg)), EXIT_R * math.cos(math.radians(brg))],
            "cruise": c, "leg1": LEG1_S, "leg2": LEG2_S, "total": LEG1_S + c["time"] + LEG2_S,
            "burn": burn, "n_refuel": c["n_refuel"], "cap": JET_CAP, "alt": CRUISE_ALT,
            "keas": CRUISE_KEAS, "tas": c["tas"]}


def all_plans():
    out = []
    for rid in routes():
        try:
            out.append(plan(rid))
        except Exception:
            pass
    return out
