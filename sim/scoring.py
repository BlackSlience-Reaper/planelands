"""Landing report: what the touchdown and the rollout looked like, and a score for it.

The simulator records the facts (touchdown state, bounces, structural scrapes, where the wheels
stopped, a crash); :func:`score` turns them into points.  The bands follow the Orbiter's landing
targets: touchdown about 2500 ft past the threshold at 195..205 KEAS and under 3 ft/s, on the
centreline, stopped on the runway.

    item        full marks                       zero
    sink        <= 1.0 m/s (3.3 ft/s)            3.5 m/s (the gear collapses at 6 m/s)
    point       300..1100 m past the threshold   short of it / 2400 m and more / off the runway
    centreline  <= 3 m                           30 m
    speed       180..215 KEAS                    150 / 245 KEAS
    rollout     stopped on the runway            off the runway; -5 per scraped region, -3 per bounce
"""
from __future__ import annotations

KT = 1.0 / 0.514444

ITEMS = (("sink", 30.0), ("point", 20.0), ("centreline", 20.0), ("speed", 15.0), ("rollout", 15.0))
# Bands per difficulty: (zero, full, full, zero) as in the table above ("real" is that table).  The easier
# levels widen what counts as a good landing - a first landing that stays on the runway in one piece
# should not read as a failure - and take less off for scrapes and bounces.
BANDS = {
    "real": {"sink": (-1.0, 0.0, 1.0, 3.5), "point": (-50.0, 300.0, 1100.0, 2400.0), "centreline": (-1.0, 0.0, 3.0, 30.0),
             "speed": (150.0, 180.0, 215.0, 245.0), "scrape": 5.0, "bounce": 3.0},
    "normal": {"sink": (-1.0, 0.0, 1.6, 4.8), "point": (-50.0, 200.0, 1500.0, 2800.0), "centreline": (-1.0, 0.0, 6.0, 35.0),
               "speed": (140.0, 170.0, 225.0, 255.0), "scrape": 4.0, "bounce": 2.0},
    "easy": {"sink": (-1.0, 0.0, 2.4, 6.5), "point": (-50.0, 100.0, 2000.0, 3300.0), "centreline": (-1.0, 0.0, 10.0, 42.0),
             "speed": (130.0, 160.0, 235.0, 265.0), "scrape": 2.5, "bounce": 1.0},
}
GRADES = ((90.0, "S"), (80.0, "A"), (65.0, "B"), (50.0, "C"))


def _band(x, zero_lo, full_lo, full_hi, zero_hi):
    """1 inside [full_lo, full_hi], falling linearly to 0 at zero_lo / zero_hi."""
    if x < full_lo:
        return max(0.0, min(1.0, (x - zero_lo) / max(full_lo - zero_lo, 1e-9)))
    if x > full_hi:
        return max(0.0, min(1.0, (zero_hi - x) / max(zero_hi - full_hi, 1e-9)))
    return 1.0


def score(td: dict, stop: dict | None, scrapes, bounces: int, difficulty: str = "real") -> dict:
    """Points per item (see the module table), their sum and the grade.  ``td`` / ``stop`` are the
    simulator's touchdown / wheels-stop records; ``stop`` is None while the vehicle still rolls."""
    on_rwy = bool(td.get("on_runway"))
    B = BANDS.get(difficulty, BANDS["real"])
    f = {
        "sink": _band(td["sink"], *B["sink"]),
        "point": _band(td["past_thr"], *B["point"]) if on_rwy else 0.0,
        "centreline": _band(abs(td["cross_rwy"]), *B["centreline"]) if on_rwy else 0.0,
        "speed": _band(td["eas"] * KT, *B["speed"]),
    }
    pts = {k: f[k] * m for k, m in ITEMS if k in f}
    roll = 0.0
    if stop is not None and stop.get("on_runway"):
        roll = max(0.0, 15.0 - B["scrape"] * len(scrapes) - B["bounce"] * min(int(bounces), 2))
    pts["rollout"] = roll
    total = sum(pts.values())
    grade = next((g for lim, g in GRADES if total >= lim), "D")
    return {"items": [{"key": k, "pts": round(pts[k], 1), "max": m} for k, m in ITEMS],
            "total": round(total, 1), "grade": grade}


VIOLATION = 25.0     # points lost for landing on a runway the tower had closed


def report(td, stop, crash, scrapes, bounces, pilot, manual_share, hull=None, incidents=None,
           difficulty="real") -> dict:
    """The landing record sent to the clients (state message, key ``landing``).

    ``final`` once the vehicle has stopped or crashed - only then is there a score.  A crash scores
    nothing (grade F), whatever the touchdown was like.  ``hull`` (airframe health, %) and
    ``incidents`` (ids of this flight's incidents, sim/incidents.py) are notes only: they do not
    enter the score."""
    out = {"final": bool(crash) or stop is not None, "pilot": pilot, "manual_share": round(float(manual_share), 3),
           "crash": crash, "scrapes": sorted(scrapes), "bounces": int(bounces), "td": None, "stop": None,
           "score": None, "hull": None if hull is None else round(float(hull), 1),
           "incidents": list(incidents or []),
           # what counted as full marks at this difficulty (the score card prints its targets from here)
           "difficulty": difficulty if difficulty in BANDS else "real",
           "targets": {k: list(BANDS.get(difficulty, BANDS["real"])[k][1:3]) for k in ("sink", "point", "centreline", "speed")}}
    if td is not None:
        out["td"] = {"sink": td["sink"], "keas": td["eas"] * KT, "gs_kt": td["gs"] * KT, "past_thr": td["past_thr"],
                     "cross": td["cross_rwy"], "on_runway": bool(td["on_runway"]), "pitch": td["pitch"],
                     "bank": td["bank"], "rwy": td["rwy"], "t": td["t"],
                     # consumables at touchdown: CG against its limits, hydraulic systems left, weight
                     "cg": td.get("cg", "ok"), "hyd": td.get("hyd", 3), "mass": td.get("mass"),
                     # over the maximum landing weight; landed although the tower had the runway closed
                     "heavy": bool(td.get("heavy", False)), "closed": bool(td.get("closed", False))}
    if stop is not None:
        out["stop"] = {"past_thr": stop["past_thr"], "cross": stop["cross_rwy"], "on_runway": bool(stop["on_runway"]),
                       "roll": stop["past_thr"] - td["past_thr"] if td is not None else 0.0,
                       "time": stop["t"] - td["t"] if td is not None else 0.0,
                       # heat in the wheel brakes at the stop (fraction of the brake energy limit)
                       "brake": stop.get("brake")}
    if crash:
        out["score"] = {"items": [{"key": k, "pts": 0.0, "max": m} for k, m in ITEMS], "total": 0.0, "grade": "F"}
    elif td is not None and stop is not None:
        out["score"] = score(td, stop, scrapes, bounces, difficulty)
        if td.get("closed"):
            sc = out["score"]
            sc["total"] = round(max(0.0, sc["total"] - VIOLATION), 1)
            sc["grade"] = next((g for lim, g in GRADES if sc["total"] >= lim), "D")
            sc["violation"] = VIOLATION
    return out
