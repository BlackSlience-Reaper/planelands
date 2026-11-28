"""Airframe health and random in-flight incidents (flight-simulator mode).

Two things live here, both owned by the Simulator and stepped with every physics step:

* **Airframe health** ``hull`` 0..100 %: a game-level summary of how much structural margin the
  vehicle has used up.  It is always tracked.  It drops for
    - load factor beyond the Orbiter's 2.5 g limit load (or below -1 g), at a rate that grows with
      the excess and reaches tens of %/s near the 3.75 g ultimate load (limit x 1.5 safety factor);
    - flying past VMO / VLE (``envelope.out["overspeed"]``): flutter margin, hinge-moment and gear-door
      loads, from 0.3 %/s growing by 0.06 %/s per knot of excess speed;
    - each structural ground contact region as it first happens (``Simulator.scrape_regions``);
    - a hard touchdown: the main gear and its backup structure are designed for about 2.9 m/s
      (9.6 ft/s) at landing weight, so nothing below 2 m/s, then a quadratic rise;
    - the incidents below.
  At 0 the airframe fails (``Simulator._crash``).  The failure is armed only for flights whose reset
  message carried an ``incidents`` block (the flight-simulator mode always sends one, also with the
  level 'off'): headless / legacy callers keep exactly the behaviour they had.
  A normal approach (about 1.6 g in the pull-up, below VMO, 0.7 m/s touchdown) loses nothing.

* **Incidents** drawn from this object's own seeded RNG (the simulator's RNG is never touched, so
  the spawn sequence is the same with incidents on or off).  ``level``: 'off' | 'some' | 'many'.
  Every incident acts through hooks the simulator already has (actuator rates, APU switches, the
  gear command, nose-wheel steering, wheel brakes) and logs one English event line:

    bird        below ~1500 m AGL and above 40 m/s: hull damage and one or two of windshield
                cracked / one elevon actuator damaged (rate x 0.25) / air-data probe hit (airspeed
                blanked on the displays for 20..40 s)
    lightning   only inside the storm forcing (wind._st > 0.3): small hull damage, the flight
                director display drops out for 12 s (the guidance keeps running), one running APU
                trips off (it can be started again)
    apu_fail    one running APU shuts down by itself; sometimes for good (cannot be restarted)
    fuel_leak   one APU tank leaks (fuel flow x LEAK_FACTOR) until dry or until that APU is shut
                down (the unit's isolation valve stops the leak)
    gear_fault  the first gear-down command does not release the uplock: in MANUAL the lever has to
                be cycled (up, down again), in AUTO the backup release lowers it after 4 s
    tyre        a main tyre fails at touchdown (certain above the 225 kt tyre speed limit or a 2.5 m/s
                sink; otherwise only by chance at 'many'): the vehicle pulls to that side, the brake
                on that side is lost
"""
from __future__ import annotations

import math

import numpy as np

KT = 1.0 / 0.514444
G0 = 9.80665

# ---- airframe limits
N_LIMIT = 2.5              # Orbiter limit load factor (positive) [g]
N_LIMIT_NEG = -1.0         # ... negative [g]
N_RATE = 15.0              # %/s per g of excess, times (1 + 2 excess): ~15 %/s at 3 g, ~65 %/s at 3.75 g
N_TAU = 0.1                # s: load-factor filter (no damage from one-sample spikes of the integrator)
OVS_RATE = 0.3             # %/s from the first knot past VMO / VLE ...
OVS_PER_KT = 0.06          # ... plus 0.06 %/s per knot beyond it (20 kt over: 1.5 %/s, 60 kt over: 3.9 %/s)
SINK_OK = 2.0              # m/s: touchdown sink without airframe damage
SCRAPE_HIT = {"wing_l": 8.0, "wing_r": 8.0, "tail": 6.0, "nozzle": 5.0, "belly": 10.0, "fin": 12.0,
              "upper": 15.0, "nose": 15.0}

# ---- incidents
TYRE_LIMIT_KT = 225.0      # main-gear tyre speed rating (ground speed)
TYRE_SINK = 2.5            # m/s: sink at which a tyre / wheel is overloaded on impact
TYRE_STEER = 2.0           # deg of nose-wheel-equivalent pull toward the failed side (the AUTO rollout
                           # steering holds it about 30 m off the centreline; 3 deg took it near the edge)
TYRE_ROLL = 0.05           # rolling-resistance coefficient of a wheel running on a flat tyre (0.015 inflated)
LEAK_FACTOR = 40.0         # fuel flow of a leaking APU tank (x its normal flow: ~0.9 kg/s at idle)
ELEVON_RATE = 0.25         # rate of a damaged elevon actuator (fraction of normal)
FD_LOST_S = 12.0           # flight-director display loss after a lightning strike [s]
GEAR_BACKUP_S = 4.0        # AUTO: backup (pyrotechnic) uplock release after the gear command [s]

# per-flight probabilities (bird, apu_fail, fuel_leak, gear_fault), lightning strikes per minute at full
# storm, chance of a tyre failure on an otherwise normal touchdown
LEVELS = {
    "off": None,
    "some": {"bird": 0.25, "apu_fail": 0.12, "fuel_leak": 0.12, "gear_fault": 0.10, "lightning": 0.6, "tyre": 0.0},
    "many": {"bird": 0.6, "apu_fail": 0.35, "fuel_leak": 0.35, "gear_fault": 0.30, "lightning": 1.5, "tyre": 0.2},
}
# powered (jet ferry) flights only, sim/engines.py: chance per flight of an engine failure / a bird ingested
# into an engine during the take-off and climb
POWERED = {"some": {"engine_fail": 0.15, "ingest": 0.15}, "many": {"engine_fail": 0.4, "ingest": 0.35}}
NAMES = ("bird", "lightning", "apu_fail", "fuel_leak", "gear_fault", "tyre", "engine_fail", "ingest")
ENGINE_NAME = ("left outer", "left inner", "right inner", "right outer")
ELEVON_NAME = ("left inboard", "left outboard", "right inboard", "right outboard")


class Incidents:
    def __init__(self, sim):
        self.sim = sim
        self._mu_brake0 = [w.mu_brake for w in sim.gear.wheels]
        self._mu_roll0 = [w.mu_roll for w in sim.gear.wheels]
        self.reset()

    # ------------------------------------------------------------------ set-up
    def reset(self, spec=None, minutes: float = 5.0):
        """spec: the reset message's ``incidents`` block ({"level", "seed"}) or None (legacy caller:
        level off and no structural failure)."""
        self.structure = isinstance(spec, dict)
        spec = spec if isinstance(spec, dict) else {}
        level = str(spec.get("level", "off"))
        self.level = level if level in LEVELS else "off"
        seed = spec.get("seed")
        self.rng = np.random.default_rng(int(seed) if seed is not None else None)
        self.hull = 100.0
        self.cause = None                    # what did the last damage
        self.windshield = False
        self.crack = None                    # seed of the crack pattern on the display
        self.airdata_until = -1.0
        self.fd_lost_until = -1.0
        self.gear_state = None               # None | 'armed' | 'stuck' | 'released'
        self._gear_t = 0.0
        self._lever_up = False
        self.tyre = None                     # None | 'left' | 'right'
        self._tyre_armed = False
        self.elevon = None
        self.rate_mult = np.ones(7)
        self.steer_bias = 0.0                # rad, added to the nose-wheel steering on the ground
        self.log = []
        self._done = set()
        self._scraped = set()
        self._td_done = False
        self._nz = 1.0
        self._dirty = False
        for w, b, r in zip(self.sim.gear.wheels, self._mu_brake0, self._mu_roll0):
            w.mu_brake, w.mu_roll = b, r
        # the flight's draws, always all of them in this order (the same seed gives the same flight)
        P = LEVELS[self.level]
        u = self.rng.random(8)
        T = max(float(minutes), 0.5) * 60.0
        self.plan = {}
        if P is not None:
            if u[0] < P["bird"]:
                self.plan["bird"] = 60.0 + 1440.0 * u[1] ** 2       # AGL [m]: most strikes happen low
            if u[2] < P["apu_fail"]:
                self.plan["apu_fail"] = (0.1 + 0.6 * u[3]) * T      # flight time [s]
            if u[4] < P["fuel_leak"]:
                self.plan["fuel_leak"] = (0.05 + 0.5 * u[5]) * T
            if u[6] < P["gear_fault"]:
                self.gear_state = "armed"
            self.plan["tyre"] = u[7] < P["tyre"]
        # powered flights: engine failure / bird ingestion on the take-off roll or the climb-out, drawn after
        # (and only in addition to) the draws above, so an unpowered flight's incidents are unchanged
        if P is not None and getattr(self.sim, "pwg", None) is not None:
            v = self.rng.random(4)
            Q = POWERED[self.level]
            if v[0] < Q["engine_fail"]:
                # a fifth on the take-off roll (at 120..220 KEAS, given as a negative number), the rest in the
                # climb, more of them low
                self.plan["engine_fail"] = -(120.0 + 500.0 * v[1]) if v[1] < 0.2 else 30.0 + 2500.0 * v[1] ** 2
            if v[2] < Q["ingest"]:
                self.plan["ingest"] = 15.0 + 600.0 * v[3]            # AGL [m]: birds live low

    # ------------------------------------------------------------------ helpers
    def _log(self, iid, level, text, short):
        self.sim.event(level, text)
        self.log.append({"t": round(self.sim.t, 2), "id": iid, "text": short})
        self._done.add(iid)
        self._dirty = True

    def damage(self, pct, cause):
        pct *= getattr(self, "damage_scale", 1.0)       # difficulty (simulator.ASSIST): gentler airframe on the easy levels
        if pct <= 0.0 or self.hull <= 0.0:
            return
        self.hull = max(0.0, self.hull - pct)
        self.cause = cause
        self._dirty = True

    def _running_apus(self):
        s = self.sim.sys
        return [i for i in range(3) if s.apu_on[i] and s.apu_fuel[i] > 0.0 and not s.apu_failed[i]]

    @property
    def airdata_bad(self):
        return self.sim.t < self.airdata_until

    @property
    def fd_lost(self):
        return self.sim.t < self.fd_lost_until

    # ------------------------------------------------------------------ incidents
    def force(self, name) -> bool:
        """Debug: trigger ``name`` now, skipping the altitude / storm conditions it normally needs."""
        name = str(name)
        if self.sim.status == "CRASHED" or name not in NAMES:
            return False
        return getattr(self, "_" + name)(forced=True)

    def _bird(self, forced=False):
        sim, o, rng = self.sim, self.sim.obs, self.rng
        hit = 3.0 + 9.0 * rng.random()                 # % : a gull to a goose on the nose cap / windows
        effects = list(rng.permutation(3)[: 1 + int(rng.random() < 0.45)])
        what = []
        if 0 in effects:
            self.windshield = True
            self.crack = int(rng.integers(1, 2 ** 31 - 1))
            what.append("windshield cracked")
        if 1 in effects and self.elevon is None:
            self.elevon = int(rng.integers(4))
            self.rate_mult[self.elevon] = ELEVON_RATE
            sim._apply_systems()
            what.append(f"{ELEVON_NAME[self.elevon]} elevon actuator damaged (rate {ELEVON_RATE * 100:.0f}%)")
        if 2 in effects:
            dur = 20.0 + 20.0 * rng.random()
            self.airdata_until = sim.t + dur
            what.append(f"air-data probe hit (airspeed lost for {dur:.0f} s)")
        self.damage(hit, "bird strike")
        self._log("bird", "warn", f"bird strike at {o['agl']:.0f} m AGL, {o['eas'] * KT:.0f} KEAS: airframe damage "
                                  f"{hit:.0f}% - " + ", ".join(what or ["no system damage"]),
                  "bird strike: " + ", ".join(w.split(" (")[0] for w in what))
        return True

    def _lightning(self, forced=False):
        sim, rng = self.sim, self.rng
        hit = 2.0 + 2.0 * rng.random()                 # % : burn-through at the attachment / exit points
        self.fd_lost_until = sim.t + FD_LOST_S
        run = self._running_apus()
        trip = ""
        if run:
            i = run[int(rng.integers(len(run)))]
            sim.sys.apu_on[i] = False
            trip = f", APU {i + 1} tripped off"
        self.damage(hit, "lightning strike")
        self._log("lightning", "warn", f"lightning strike: airframe damage {hit:.0f}%, flight director lost for "
                                       f"{FD_LOST_S:.0f} s{trip}", "lightning strike" + trip)
        return True

    def _apu_fail(self, forced=False):
        run = self._running_apus()
        if not run:
            if forced:
                self.sim.event("warn", "incident apu_fail: no APU running")
            return False
        i = run[int(self.rng.integers(len(run)))]
        dead = bool(self.rng.random() < 0.4)
        self.sim.sys.apu_on[i] = False
        if dead:
            self.sim.sys.apu_failed[i] = True
            self._log("apu_fail", "error", f"APU {i + 1} failed - shut down, cannot be restarted",
                      f"APU {i + 1} failed for good")
        else:
            self._log("apu_fail", "warn", f"APU {i + 1} shut down by itself (underspeed) - restart possible",
                      f"APU {i + 1} shut down")
        return True

    def _fuel_leak(self, forced=False):
        s = self.sim.sys
        run = [i for i in self._running_apus() if s.apu_leak[i] <= 1.0]
        if not run:
            if forced:
                self.sim.event("warn", "incident fuel_leak: no APU running")
            return False
        i = run[int(self.rng.integers(len(run)))]
        s.apu_leak[i] = LEAK_FACTOR
        self._log("fuel_leak", "warn", f"APU {i + 1} fuel leak - shut APU {i + 1} down to isolate it",
                  f"APU {i + 1} fuel leak")
        return True

    def _gear_fault(self, forced=False):
        g = self.sim.gear
        if g.pos > 0.02 or self.gear_state is not None:
            if forced:
                self.sim.event("warn", "incident gear_fault: already armed" if self.gear_state == "armed"
                               else "incident gear_fault: gear already released")
            return False
        self.gear_state = "armed"                      # shows itself at the gear-down command
        if forced:
            self.sim.event("info", "incident gear_fault armed: the next gear-down command will not release the uplock")
        return True

    def _running_engines(self):
        e = getattr(self.sim, "eng", None)
        if e is None or not e.active:
            return []
        return [i for i in range(len(e.run)) if e.run[i]]

    def _engine_fail(self, forced=False):
        run = self._running_engines()
        if not run:
            if forced:
                self.sim.event("warn", "incident engine_fail: no engine running")
            return False
        i = run[int(self.rng.integers(len(run)))]
        self.sim.eng.fail(i)
        o = self.sim.obs
        self._log("engine_fail", "error", f"engine {i + 1} ({ENGINE_NAME[i]}) failed at {o['eas'] * KT:.0f} KEAS, "
                                          f"{max(o['agl_gear'], 0.0):.0f} m AGL - thrust lost on that side",
                  f"engine {i + 1} failed")
        return True

    def _ingest(self, forced=False):
        run = self._running_engines()
        if not run:
            if forced:
                self.sim.event("warn", "incident ingest: no engine running")
            return False
        i = run[int(self.rng.integers(len(run)))]
        self.sim.eng.fail(i)
        hit = 1.0 + 2.0 * self.rng.random()
        self.damage(hit, "bird strike")
        o = self.sim.obs
        self._log("ingest", "error", f"bird ingested by engine {i + 1} ({ENGINE_NAME[i]}) at {max(o['agl_gear'], 0.0):.0f} m AGL - "
                                     f"engine failed, airframe damage {hit:.0f}%", f"engine {i + 1} bird ingestion")
        return True

    def _tyre(self, forced=False):
        if self.tyre is not None:
            return False
        if not any(self.sim.gear.wow):
            self._tyre_armed = True                    # fails at the touchdown
            if forced:
                self.sim.event("info", "incident tyre armed: a main tyre will fail at touchdown")
            return True
        self._tyre_fail("forced" if forced else "chance")
        return True

    def _tyre_fail(self, why):
        side = "left" if self.rng.random() < 0.5 else "right"
        k = 1 if side == "left" else 2
        self.tyre = side
        w = self.sim.gear.wheels[k]
        w.mu_brake = 0.0                               # the brake on that strut is lost with the tyre
        w.mu_roll = TYRE_ROLL
        self.steer_bias = math.radians(-TYRE_STEER if side == "left" else TYRE_STEER)
        self.damage(6.0, "tyre failure")
        self._log("tyre", "error", f"{side} main tyre failed at touchdown ({why}) - pulling {side}, {side} brake lost",
                  f"{side} main tyre failed")

    # ------------------------------------------------------------------ gear command
    def gear_cmd(self, want_down: bool, lever: bool, mode: str) -> bool:
        """Filter of the gear-down command (Simulator._commands): the jammed uplock."""
        st = self.gear_state
        if st is None or st == "released":
            return want_down
        sim = self.sim
        if st == "armed":
            if not want_down:
                return False
            if sim.gear.pos > 0.02:
                self.gear_state = None
                return want_down
            self.gear_state = "stuck"
            self._gear_t = sim.t
            self._lever_up = False
            fix = "cycle the gear lever (up, then down)" if mode == "MANUAL" else \
                f"backup release in {GEAR_BACKUP_S:.0f} s"
            self._log("gear_fault", "error", f"gear fault: uplock did not release - {fix}", "gear uplock jammed")
            return False
        # stuck
        if mode == "MANUAL":
            if not lever:
                self._lever_up = True
                return False
            if not self._lever_up:
                return False
            how = "lever cycled"
        else:
            if sim.t - self._gear_t < GEAR_BACKUP_S:
                return False
            how = "backup release"
        self.gear_state = "released"
        sim.event("info", f"gear released ({how})")
        self._dirty = True
        return want_down

    # ------------------------------------------------------------------ time step
    def step(self, dt):
        sim = self.sim
        if sim.status == "CRASHED":
            return
        o = sim.obs
        wow = any(sim.gear.wow)
        airborne = sim.status == "FLIGHT" and not wow
        # ---- airframe health: load factor (airborne only: the touchdown is judged by its sink rate)
        nz = -float(sim.last_Fb[2]) / (sim.sys.mass * G0)
        self._nz += (nz - self._nz) * min(1.0, dt / N_TAU)
        if airborne:
            e = max(self._nz - N_LIMIT, N_LIMIT_NEG - self._nz, 0.0)
            if e > 0.0:
                self.damage(N_RATE * e * (1.0 + 2.0 * e) * dt, f"overload {self._nz:.1f} g")
        env = sim.envelope.out
        if env.get("valid") and env.get("overspeed"):
            over = max(o["eas"] * KT - float(env.get("vmo") or 0.0), 0.0)
            self.damage((OVS_RATE + OVS_PER_KT * over) * dt, "overspeed")
        for r in sim.scrape_regions - self._scraped:
            self._scraped.add(r)
            self.damage(SCRAPE_HIT.get(r, 8.0), f"ground contact ({r})")
        td = sim.touchdown
        if td is not None and not self._td_done:
            self._td_done = True
            s = float(td["sink"])
            if s > SINK_OK:
                d = 10.0 * (s - SINK_OK) + 6.0 * (s - SINK_OK) ** 2
                self.damage(d, f"hard landing {s:.1f} m/s")
                if self.structure:          # legacy callers: tracked silently, their event stream stays as it was
                    sim.event("warn", f"hard landing: sink {s:.1f} m/s - airframe damage {d:.0f}%")
            if self.level != "off" and self.tyre is None:
                over = td["gs"] * KT > TYRE_LIMIT_KT or s > TYRE_SINK
                if over:
                    self._tyre_fail("tyre limit exceeded")
                elif self._tyre_armed:
                    self._tyre_fail("forced")
                elif self.plan.get("tyre") and "tyre" not in self._done:
                    self._tyre_fail("chance")
        # ---- incidents
        if self.level != "off":
            P = LEVELS[self.level]
            # powered flights: engine failure (roll: KEAS, climb: AGL) and bird ingestion (AGL) while the engines
            # make the climb, before the cut
            pw = getattr(sim, "pwg", None) is not None and not sim.pw_glide
            ef = self.plan.get("engine_fail")
            if pw and ef is not None and "engine_fail" not in self._done:
                if (ef < 0 and sim.status == "TAKEOFF" and wow and o["eas"] * KT >= -ef) or                         (ef >= 0 and airborne and o["agl_gear"] >= ef and sim.x[5] > 0.0):
                    if not self._engine_fail():
                        self.plan.pop("engine_fail")
            hi = self.plan.get("ingest")
            if pw and hi is not None and "ingest" not in self._done and airborne and o["agl_gear"] >= hi:
                if not self._ingest():
                    self.plan.pop("ingest")
            h = self.plan.get("bird")
            if h is not None and "bird" not in self._done and airborne and o["agl"] <= h and o["V"] > 40.0:
                self._bird()
            if sim.status in ("FLIGHT", "ROLLOUT"):
                for k in ("apu_fail", "fuel_leak"):
                    tk = self.plan.get(k)
                    if tk is not None and k not in self._done and sim.t >= tk:
                        if not getattr(self, "_" + k)():
                            self.plan.pop(k)
            st = float(getattr(sim.wind, "_st", 0.0))
            if airborne and st > 0.3 and "lightning" not in self._done:
                if self.rng.random() < P["lightning"] / 60.0 * st * dt:
                    self._lightning()
        # ---- the end of the airframe
        if self.hull <= 0.0 and self.structure:
            sim._crash(f"airframe structural failure ({self.cause})")
            return
        if self._dirty:
            self._dirty = False
            if sim.landing is not None:
                sim._landing_update()

    # ------------------------------------------------------------------ telemetry
    def telemetry(self) -> dict:
        return {"level": self.level, "hull": round(self.hull, 2), "windshield": bool(self.windshield),
                "crack": self.crack, "airdata_bad": bool(self.airdata_bad), "fd_lost": bool(self.fd_lost),
                "gear_fault": self.gear_state == "stuck", "tyre": self.tyre, "elevon": self.elevon,
                # the damaged elevon's actual rate as a fraction of its normal one (hydraulics included)
                "elevon_rate": (None if self.elevon is None else
                                round(float(self.sim.act.rate[self.elevon] / self.sim._act_rate0[self.elevon]), 3)),
                "log": self.log[-8:]}

    def ids(self):
        return [e["id"] for e in self.log]
