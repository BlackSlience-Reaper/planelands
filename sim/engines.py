"""Air-breathing jet engines of the powered orbiter (a what-if modelled on BTS-002 / OK-GLI).

The Soviet Buran analogue BTS-002 carried four AL-31 turbojets on its aft fuselage and flew from a
runway under its own power: take-off, climb, then the unpowered approach and landing with the
engines at idle or shut down.  Here the same idea is grafted onto this simulator's Orbiter for the
flight-simulator mode's "jet ferry" flights.  Nothing in this module is used by an unpowered flight
(the Simulator only builds the thrust when a reset asks for a powered flight).

Model, deliberately one engine type and one law:

* static sea-level thrust ``T_SL`` per engine (4 x 98 kN, about BTS-002's 392 kN with two of its
  engines on reheat - here without afterburner staging), scaled by the throttle between idle and full;
* thrust lapse with density ``sigma**0.7`` (a turbojet loses less than the air density because the
  compressor pressure ratio rises with falling temperature) and a mild Mach term with a shallow
  minimum near Mach 0.75 (the ram drag is partly made up by the ram pressure rise);
* first-order spool lag: ``TAU_UP`` accelerating, ``TAU_DN`` decelerating, so a slam to full power
  from idle needs ~9 s to 95 %;
* fuel flow from a constant thrust-specific fuel consumption, 0.08 kg/(N h) (0.8 kg/kgf/h, a dry
  turbojet's figure), growing mildly with Mach;
* an engine that is shut down, failed or out of fuel runs down to zero (no windmill drag).  One that was
  only shut down or flamed out (not ``failed``) can be relit in the air: the windmilling compressor needs
  ``RELIGHT_KEAS`` of airspeed, and there must be fuel at the feed;
* a fire (sim/incidents.py) burns while the engine runs; shutting the engine down fires its extinguisher,
  the fire is out ``FIRE_OUT_S`` later and the engine is lost for the flight;
* an engine with a vibration (a bearing on its way out, sim/incidents.py vib) lasts ``vib_left`` more seconds
  above ``VIB_N`` of spool and then burns; run below that, or shut down and relit when it is needed, it
  keeps what it has left.

Each engine pushes along the body x axis at its mount (body FRD, metres from the nominal CG): in
nacelles on the wing roots beside the aft fuselage, 0.6 m below the CG (power gives a small nose-up
moment the flight control trims out) and 2.9 / 4.0 m off the centreline (one engine out gives a
yawing moment the rudder has to hold).  Not above the CG: the orbiter's nose wheel carries a fifth of
the weight 18 m ahead of the main gear, and at full elevon the nose only comes off the runway near
220 KEAS; a thrust line a metre above the CG (5.9 m above the wheels) pushed that to ~245 KEAS and
the lift-off to ~255.  Engine and nacelle weight is taken to equal the three SSMEs they replace, at
about the same station, so the dry vehicle keeps the geometry's mass and CG; only the jet fuel
(sim/systems.py) changes them.
"""
from __future__ import annotations

import numpy as np

N_ENG = 4
T_SL = 98.0e3              # static sea-level thrust per engine at full throttle [N]
IDLE = 0.05                # idle thrust as a fraction of full (also the lowest running setting)
TAU_UP = 3.0               # spool-up time constant [s]
TAU_DN = 2.0               # spool-down time constant [s]
TSFC = 0.0816 / 3600.0     # thrust-specific fuel consumption [kg/(N s)] (0.8 kg per kgf per hour)
RHO0 = 1.225
RELIGHT_KEAS = 170.0       # windmill relight: equivalent airspeed needed [kt]
FIRE_OUT_S = 4.0           # an engine shut down with a fire: extinguished after this long [s]
VIB_N = 0.6                # spool above which a vibrating engine wears toward its failure
# mounts (body FRD, from the nominal CG): left outer, left inner, right inner, right outer
MOUNTS = np.array([[-8.6, -4.0, 0.6], [-8.6, -2.9, 0.6], [-8.6, 2.9, 0.6], [-8.6, 4.0, 0.6]])


def lapse(rho, mach):
    """Thrust available at full throttle as a fraction of the static sea-level value."""
    return (rho / RHO0) ** 0.7 * (1.0 - 0.3 * mach + 0.2 * mach * mach)


class Engines:
    def __init__(self):
        self.reset(False)

    def reset(self, active: bool):
        self.active = bool(active)
        self.n = np.full(N_ENG, IDLE if active else 0.0)      # spool (thrust fraction of full, at sea level)
        self.run = np.full(N_ENG, bool(active))                # running (switched on, lit)
        self.failed = np.zeros(N_ENG, dtype=bool)              # failed: cannot run again
        self.fire = np.zeros(N_ENG, dtype=bool)                # burning (sim/incidents.py)
        self.fire_t = np.zeros(N_ENG)                          # ... for how long [s]
        self._out_t = np.zeros(N_ENG)                          # ... time since its engine was shut down [s]
        self.vib = np.zeros(N_ENG, dtype=bool)                 # vibrating (sim/incidents.py vib)
        self.vib_left = np.zeros(N_ENG)                        # ... seconds above VIB_N it still has [s]
        self.thrust = np.zeros(N_ENG)                          # [N]
        self.thr = 0.0                                         # throttle command in use, 0 (idle) .. 1 (full)
        self.flow = 0.0                                        # total fuel flow [kg/s]
        self.F = np.zeros(3)
        self.M = np.zeros(3)
        self.events = []

    # ------------------------------------------------------------------ state
    @property
    def running(self) -> int:
        return int(self.run.sum())

    @property
    def total(self) -> float:
        return float(self.thrust.sum())

    def spooled(self) -> float:
        """Mean spool of the running engines (0 when none runs)."""
        return float(self.n[self.run].mean()) if self.run.any() else 0.0

    def cut(self, why="shutdown"):
        """All engines off (the pilot's cut, the autopilot's cut at the hand-over, fuel exhaustion)."""
        if self.run.any():
            self.run[:] = False
            return True
        return False

    def fail(self, i, why=""):
        i = int(i)
        if not self.run[i] and self.failed[i]:
            return False
        self.run[i] = False
        self.failed[i] = True
        return True

    def shutdown(self, i):
        """One engine off by the pilot (it can be relit unless it has failed or burnt)."""
        i = int(i)
        if not 0 <= i < N_ENG or not self.run[i]:
            return False
        self.run[i] = False
        return True

    def relight(self, i, keas, fuel):
        """Start engine i again in the air.  Returns None when it lit, else why not."""
        i = int(i)
        if not self.active or not 0 <= i < N_ENG:
            return "no such engine"
        if self.run[i]:
            return "already running"
        if self.failed[i] or self.fire[i]:
            return "engine failed"
        if fuel <= 0.0:
            return "no fuel at the feed"
        if keas < RELIGHT_KEAS:
            return f"too slow to windmill ({keas:.0f} KEAS, needs {RELIGHT_KEAS:.0f})"
        self.run[i] = True
        return None

    def flameout(self, i):
        """Engine i goes out without damage (it can be relit)."""
        i = int(i)
        if not self.run[i]:
            return False
        self.run[i] = False
        return True

    def ignite(self, i):
        i = int(i)
        if self.fire[i] or self.failed[i]:
            return False
        self.fire[i] = True
        self.fire_t[i] = self._out_t[i] = 0.0
        return True

    # ------------------------------------------------------------------ time step
    def step(self, dt, thr, rho, mach, fuel):
        """Advance the spools by dt at throttle ``thr`` (0..1) in air of density rho / Mach mach, with
        ``fuel`` kg in the tank.  Returns the fuel burnt [kg]; sets the body force F and the moment M
        about the nominal CG."""
        if not self.active:
            return 0.0
        self.thr = float(np.clip(thr, 0.0, 1.0))
        if fuel <= 0.0 and self.run.any():
            self.run[:] = False
            self.events.append(("error", "jet fuel exhausted - all engines flamed out"))
        if self.fire.any():
            for i in np.flatnonzero(self.fire):
                self.fire_t[i] += dt
                if self.run[i]:
                    self._out_t[i] = 0.0
                    continue
                # shut down: the extinguisher puts it out; the engine is lost
                self._out_t[i] += dt
                self.failed[i] = True
                if self._out_t[i] >= FIRE_OUT_S:
                    self.fire[i] = False
                    self.events.append(("info", f"engine {i + 1} fire out"))
        if self.vib.any():
            for i in np.flatnonzero(self.vib & self.run & (self.n > VIB_N)):
                self.vib_left[i] -= dt
                if self.vib_left[i] <= 0.0:
                    self.vib[i] = False
                    if self.ignite(i):
                        self.events.append(("error", f"engine {i + 1} bearing failed - engine fire"))
        target = np.where(self.run, IDLE + (1.0 - IDLE) * self.thr, 0.0)
        tau = np.where(target > self.n, TAU_UP, TAU_DN)
        self.n += (target - self.n) * np.minimum(1.0, dt / tau)
        self.thrust = T_SL * self.n * max(lapse(rho, mach), 0.0)
        lit = self.thrust * self.run
        self.flow = TSFC * (1.0 + 0.3 * mach) * float(lit.sum())
        # thrust along body x at each mount: F = (T, 0, 0), M = r x F = (0, z T, -y T)
        T = self.thrust
        self.F = np.array([float(T.sum()), 0.0, 0.0])
        self.M = np.array([0.0, float(MOUNTS[:, 2] @ T), -float(MOUNTS[:, 1] @ T)])
        return min(self.flow * dt, max(fuel, 0.0))

    def drain_events(self):
        ev, self.events = self.events, []
        return ev

    def telemetry(self) -> dict:
        return {"n": [round(float(v) * 100.0, 1) for v in self.n], "run": [bool(v) for v in self.run],
                "failed": [bool(v) for v in self.failed], "fire": [bool(v) for v in self.fire],
                "vib": [bool(v) for v in self.vib], "vib_left": [round(float(v), 1) for v in self.vib_left], "thrust": [round(float(v) / 1000.0, 1) for v in self.thrust],
                "total": round(self.total / 1000.0, 1), "thr": round(self.thr, 3), "flow": round(self.flow * 3600.0, 0)}
