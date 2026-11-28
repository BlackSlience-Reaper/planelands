"""Consumables of the gliding orbiter: APU fuel -> hydraulics, and the propellant left in the tanks.

The orbiter lands without engines, but two kinds of fuel still decide whether it can be flown:

* **APU hydrazine.**  Three auxiliary power units, each with its own tank, drive the three hydraulic
  systems that move the elevons, rudder / speedbrake and body flap, the brakes and the nose-wheel
  steering.  An APU burns fuel while it runs - more when the surfaces work hard, and more per unit
  when fewer units share the load.  A unit can be shut down to save its fuel and started again
  (about 8 s to full pressure); a dry tank is the end of that system.  With fewer systems the
  surfaces move more slowly, with none they do not move at all.
* **RCS / OMS propellant** left after the deorbit: one tank in the nose (forward RCS) and one in each
  aft pod.  It is ballast now: it sets the landing weight and, because the tanks sit far from the
  centre of gravity, where that centre is.  Dumping the forward or the aft tanks moves the CG along
  the fuselage, the crossfeed between the pods moves it sideways.

With the nominal load (the default) the mass is the geometry's and the CG offset is zero, the APU
tanks are full for many flights, so the vehicle is exactly the one the rest of the simulator assumes.
The flight-simulator mode gives the expected length of its flight and gets what an orbiter has left at
that point of a mission: most of the hydrazine is gone, the rest covers the flight with a sensible
reserve (``APU_MISSION``); its other loads are in ``PRESETS``.
"""
from __future__ import annotations

APU_CAP = 160.0            # kg of hydrazine per APU tank (about 350 lb)
APU_IDLE = 1.3 / 60.0      # kg/s at no hydraulic load (about 3 lb/min)
APU_LOAD = 3.2 / 60.0      # kg/s more at full hydraulic demand, shared by the running units
APU_SPOOL = 8.0            # s from start to full pressure (and about as long to run down)
APU_LOW = 1.5             # kg: low-fuel caution (well under a minute of running)
RATE_BY_SYSTEMS = (0.0, 0.45, 0.8, 1.0)     # surface rate capability with 0 / 1 / 2 / 3 hydraulic systems

# tanks: capacity, nominal load (kg) and position relative to the nominal CG (m; x forward, y right)
TANKS = {
    "fwd": {"cap": 4200.0, "nom": 600.0, "x": 13.2, "y": 0.0},
    "aft_l": {"cap": 6000.0, "nom": 900.0, "x": -11.4, "y": -2.6},
    "aft_r": {"cap": 6000.0, "nom": 900.0, "x": -11.4, "y": 2.6},
}
DUMP_RATE = 90.0           # kg/s through the dump (forward: the RCS jets fired in opposing pairs) - several
                           # times the real flow, so that a dump fits into the minutes a flight here lasts
XFEED_RATE = 60.0          # kg/s from one pod to the other (same remark)
JET_CAP = 9500.0           # kg of jet fuel of the powered orbiter (sim/engines.py; empty in an unpowered flight)
JET_X = -1.0               # its tank, in the payload bay just aft of the CG [m] (unloads the nose wheel for the
                           # rotation); the CG creeps forward ~9 cm as it burns
JET_LOW = 1200.0           # kg: low-fuel caution (~4 min at cruise thrust)
CG_X_LIMIT = (-0.22, 0.25)  # allowed CG travel from nominal along x (aft, forward) [m]
CG_Y_LIMIT = 0.035          # ... and sideways (the Orbiter's limit is +-1.5 in)

# APU fuel of a flight whose expected length is known (the flight-simulator mode), per unit:
#   APU_REF x (APU_MISSION[0] x expected time + APU_MISSION[1])
# APU_REF is the flow of one of three units flown actively (measured flights use 1.4..1.8 kg/min); the
# factor covers a flight that takes longer than estimated (extra HAC turn, a slow hand), the fixed part the
# rollout and a few minutes after wheels stop.  A flown route ends with roughly half of it left: enough
# that the gauges move and matter, never so little that a normal flight cannot be finished.  The three
# tanks are not drawn down evenly on a real mission, hence the small spread.
APU_REF = APU_IDLE + 0.5 * APU_LOAD / 3.0
APU_MISSION = (1.4, 3.0 * 60.0)
APU_LOW_EXTRA = 60.0       # s added to the expected time for the low loads (rollout, a late estimate): without it
                           # the shortest flights, which work the surfaces hardest, ended on the last drops
APU_SPREAD = (1.0, 0.94, 1.05)

# starting states.  apu: fuel of each unit as a fraction of what one unit burns over the flight's expected
# duration at APU_REF (None = the mission load above, or full tanks when no duration is given); tanks: kg.
# The low loads are a management task, not a dead end: left alone the weakest unit runs dry about three
# quarters of the way and the second is nearly empty at the stop, the first always outlasts the flight (even
# one a quarter longer than estimated); shutting a unit down in the quiet part of the flight keeps all
# three for the landing.
PRESETS = {
    "nominal": {"apu": None, "tanks": {}},
    "apu_low": {"apu": (1.25, 0.85, 0.5), "tanks": {}},
    "cg_fwd": {"apu": None, "tanks": {"fwd": 3600.0}},
    "lateral": {"apu": None, "tanks": {"aft_l": 2300.0, "aft_r": 300.0}},
    "heavy": {"apu": (1.4, 1.0, 0.7), "tanks": {"fwd": 2600.0, "aft_l": 3400.0, "aft_r": 1500.0}},
}


class Systems:
    def __init__(self, mass_nominal: float):
        self.m0 = float(mass_nominal)
        self.dry = self.m0 - sum(t["nom"] for t in TANKS.values())
        self.reset()

    # ------------------------------------------------------------------ set-up
    def reset(self, preset: str = "nominal", minutes: float | None = None, rng=None):
        """Start state.  ``minutes``: expected length of the flight - sizes the APU fuel (mission load,
        or the preset's low loads); None = full tanks, the vehicle of every flight outside the
        flight-simulator mode.  'random' draws one of the non-nominal presets."""
        if preset == "random":
            names = [k for k in PRESETS if k != "nominal"]
            preset = names[int(rng.integers(len(names)))] if rng is not None else names[0]
        p = PRESETS.get(preset, PRESETS["nominal"])
        self.preset = preset if preset in PRESETS else "nominal"
        T = None if minutes is None else max(float(minutes), 0.5) * 60.0
        if T is None:
            fuel = [APU_CAP] * 3
        elif p["apu"] is None:
            fuel = [min(APU_CAP, s * APU_REF * (APU_MISSION[0] * T + APU_MISSION[1])) for s in APU_SPREAD]
        else:
            fuel = [min(APU_CAP, f * (T + APU_LOW_EXTRA) * APU_REF) for f in p["apu"]]
        self.apu_fuel = fuel
        self.apu_on = [True, True, True]          # switch positions
        self.apu_p = [1.0, 1.0, 1.0]              # hydraulic pressure of each system, 0..1
        self.tank = {k: float(p["tanks"].get(k, t["nom"])) for k, t in TANKS.items()}
        self.dump_fwd = False
        self.dump_aft = False
        self.xfeed = 0                            # +1: left pod -> right pod, -1: right -> left
        self.demand = 0.0                         # hydraulic demand 0..1 (filtered)
        self.burn = 0.0                           # total APU fuel flow [kg/s]
        self.events = []
        self._low = [False, False, False]
        self._dead = [f <= 0.0 for f in fuel]
        self._cg_out = False
        # incidents (sim/incidents.py): fuel-flow factor of a leaking tank (1 = tight), and a unit that
        # has failed and cannot be started again (like a dry tank, but the tank display keeps its fuel)
        self.apu_leak = [1.0, 1.0, 1.0]
        self.apu_failed = [False, False, False]
        self.flow = [0.0, 0.0, 0.0]                 # fuel flow of each unit [kg/s]
        # jet fuel of the powered orbiter: zero (and out of every sum below) unless set_jet() fills it
        self.jet = 0.0
        self.jet_cap = 0.0
        self._jet_low = False

    def set_jet(self, kg: float, cap: float = JET_CAP):
        """Fill the jet tank for a powered flight (sim/engines.py)."""
        self.jet_cap = float(cap)
        self.jet = float(min(max(kg, 0.0), cap))
        self._jet_low = self.jet < JET_LOW

    def burn_jet(self, kg: float):
        if self.jet_cap <= 0.0 or kg <= 0.0:
            return
        self.jet = max(0.0, self.jet - kg)
        if self.jet < JET_LOW and not self._jet_low:
            self._jet_low = True
            self.events.append(("warn", f"jet fuel low: {self.jet:.0f} kg"))

    def command(self, msg: dict):
        """Pilot's switches: apu [on|None x3], dump_fwd, dump_aft (bool), xfeed (-1 | 0 | 1)."""
        apu = msg.get("apu")
        if isinstance(apu, (list, tuple)):
            for i, v in enumerate(apu[:3]):
                if v is not None:
                    self.apu_on[i] = bool(v)
        if msg.get("dump_fwd") is not None:
            self.dump_fwd = bool(msg["dump_fwd"])
        if msg.get("dump_aft") is not None:
            self.dump_aft = bool(msg["dump_aft"])
        if msg.get("xfeed") is not None:
            self.xfeed = max(-1, min(1, int(msg["xfeed"])))

    # ------------------------------------------------------------------ state
    @property
    def systems(self) -> int:
        """Hydraulic systems with usable pressure."""
        return sum(1 for p in self.apu_p if p > 0.6)

    @property
    def rate_factor(self) -> float:
        """Surface rate capability: the systems' pressures weighted like RATE_BY_SYSTEMS."""
        s = sum(min(max((p - 0.2) / 0.6, 0.0), 1.0) for p in self.apu_p)
        i = min(int(s), 2)
        return RATE_BY_SYSTEMS[i] + (RATE_BY_SYSTEMS[i + 1] - RATE_BY_SYSTEMS[i]) * (s - i)

    @property
    def mass(self) -> float:
        m = self.dry + sum(self.tank.values())
        return m + self.jet if self.jet > 0.0 else m

    @property
    def cg(self):
        """CG offset from nominal in the body frame (x forward, y right) [m]."""
        m = self.mass
        dx = sum((self.tank[k] - t["nom"]) * t["x"] for k, t in TANKS.items())
        if self.jet > 0.0:
            dx += self.jet * JET_X
        dx /= m
        dy = sum((self.tank[k] - t["nom"]) * t["y"] for k, t in TANKS.items()) / m
        return dx, dy

    @property
    def nominal(self) -> bool:
        return (all(abs(self.tank[k] - t["nom"]) < 1e-6 for k, t in TANKS.items())
                and not (self.dump_fwd or self.dump_aft or self.xfeed) and self.jet <= 0.0)

    def cg_state(self) -> str:
        dx, dy = self.cg
        if dx > CG_X_LIMIT[1]:
            return "fwd"
        if dx < CG_X_LIMIT[0]:
            return "aft"
        if abs(dy) > CG_Y_LIMIT:
            return "left" if dy < 0 else "right"
        return "ok"

    # ------------------------------------------------------------------ time step
    def step(self, dt: float, demand: float):
        """demand: hydraulic demand 0..1 (how hard the surfaces are being moved)."""
        self.demand += (max(0.0, min(1.0, demand)) - self.demand) * min(1.0, dt / 0.5)
        running = [self.apu_on[i] and self.apu_fuel[i] > 0.0 and not self.apu_failed[i] for i in range(3)]
        n = sum(running)
        burn = 0.0
        self.flow = [0.0, 0.0, 0.0]
        for i in range(3):
            if self.apu_leak[i] > 1.0 and not running[i]:
                # the unit's isolation valve closes with its switch (or the tank is dry): the leak stops
                self.apu_leak[i] = 1.0
                if self.apu_fuel[i] > 0.0:
                    self.events.append(("info", f"APU {i + 1} isolated: fuel leak stopped at {self.apu_fuel[i]:.1f} kg"))
            if running[i]:
                rate = (APU_IDLE + APU_LOAD * self.demand / n) * self.apu_leak[i]
                self.apu_fuel[i] = max(0.0, self.apu_fuel[i] - rate * dt)
                burn += rate
                self.flow[i] = rate
                if self.apu_fuel[i] <= 0.0 and not self._dead[i]:
                    self._dead[i] = True
                    self.events.append(("error", f"APU {i + 1} fuel depleted - hydraulic system {i + 1} lost"))
                elif self.apu_fuel[i] < APU_LOW and not self._low[i]:
                    self._low[i] = True
                    self.events.append(("warn", f"APU {i + 1} fuel low: {self.apu_fuel[i]:.1f} kg"))
            target = 1.0 if running[i] else 0.0
            self.apu_p[i] += (target - self.apu_p[i]) * min(1.0, dt / (APU_SPOOL / 3.0))
        self.burn = burn
        # propellant: dumps and crossfeed
        if self.dump_fwd:
            self.tank["fwd"] = max(0.0, self.tank["fwd"] - DUMP_RATE * dt)
            if self.tank["fwd"] <= 0.0:
                self.dump_fwd = False
                self.events.append(("info", "forward RCS dump complete: tank empty"))
        if self.dump_aft:
            for k in ("aft_l", "aft_r"):
                self.tank[k] = max(0.0, self.tank[k] - 0.5 * DUMP_RATE * dt)
            if self.tank["aft_l"] <= 0.0 and self.tank["aft_r"] <= 0.0:
                self.dump_aft = False
                self.events.append(("info", "aft propellant dump complete: tanks empty"))
        if self.xfeed:
            src, dst = ("aft_l", "aft_r") if self.xfeed > 0 else ("aft_r", "aft_l")
            q = min(XFEED_RATE * dt, self.tank[src], TANKS[dst]["cap"] - self.tank[dst])
            self.tank[src] -= q
            self.tank[dst] += q
            if q <= 0.0:
                self.xfeed = 0
                self.events.append(("info", "crossfeed closed: source tank empty or destination full"))
        out = self.cg_state() != "ok"
        if out != self._cg_out:
            self._cg_out = out
            dx, dy = self.cg
            self.events.append(("warn", f"CG out of limits: {dx:+.2f} m along, {dy:+.3f} m across") if out
                               else ("info", "CG back within limits"))

    def drain_events(self):
        ev, self.events = self.events, []
        return ev

    # ------------------------------------------------------------------ telemetry
    def telemetry(self) -> dict:
        dx, dy = self.cg
        out = self._telemetry(dx, dy)
        if self.jet_cap > 0.0:
            out["jet"] = {"fuel": self.jet, "cap": self.jet_cap, "low": bool(self.jet < JET_LOW)}
        return out

    def _telemetry(self, dx, dy) -> dict:
        return {
            "preset": self.preset,
            "apu": [{"fuel": self.apu_fuel[i], "pct": 100.0 * self.apu_fuel[i] / APU_CAP, "on": bool(self.apu_on[i]),
                     "p": self.apu_p[i], "dead": bool(self.apu_fuel[i] <= 0.0 or self.apu_failed[i]),
                     "failed": bool(self.apu_failed[i]), "leak": bool(self.apu_leak[i] > 1.0),
                     # minutes left at the present flow of this unit
                     "min": (self.apu_fuel[i] / max(self.flow[i] or self.burn / max(sum(
                                 1 for j in range(3) if self.apu_on[j] and self.apu_fuel[j] > 0.0
                                 and not self.apu_failed[j]), 1), 1e-6) / 60.0
                             if self.apu_on[i] and self.apu_fuel[i] > 0.0 and not self.apu_failed[i] else None)}
                    for i in range(3)],
            "hyd": self.systems, "rate": self.rate_factor, "demand": self.demand, "burn": self.burn * 60.0,
            "tank": dict(self.tank), "cap": {k: t["cap"] for k, t in TANKS.items()},
            "dump_fwd": bool(self.dump_fwd), "dump_aft": bool(self.dump_aft), "xfeed": int(self.xfeed),
            "mass": self.mass, "cg": {"x": dx, "y": dy, "state": self.cg_state(),
                                      "x_lim": list(CG_X_LIMIT), "y_lim": CG_Y_LIMIT},
        }
