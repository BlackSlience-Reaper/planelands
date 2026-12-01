"""Guidance of the powered (jet ferry) flight: take-off, climb, cruise to the landing site.

The jet-powered orbiter (sim/engines.py) starts at rest on a departure runway.  This law flies it -
in mode AUTO - or shows the pilot what to do - in MANUAL, as the flight director (``st.fd``) and the
targets of the cue line - until the engines are cut; from then on the unpowered guidance
(guidance_scpmpc) takes over from wherever the vehicle is, exactly as in an unpowered flight.  The
hand-over (when the present state lets the nominal approach fit the energy band) is decided by the
Simulator, which owns the reachability estimate; this module only flies the route.

Command interface: the same as the unpowered guidance (alpha, wind-axis bank, speedbrake, gear,
brakes, nose-wheel steering, the pitch-rate override used here for the rotation) plus a throttle.

Phases
    HOLD     brakes set, engines spooling up to take-off power (AUTO); the pilot's own pace in MANUAL
    ROLL     brakes off, full power, nose-wheel steering on the centreline
    ROTATE   from VR: pitch rate onto the lift-off attitude (tail clearance), held until lift-off
    CLIMB    initial climb, gear up at positive climb, then the climb to the cruise altitude
    ENROUTE  direct to the gate (on the extended centreline of the landing runway, GATE_D out) - or to the
             fix FIX_D out when arriving from the runway side, so the turn is done before the cut point
    ORBIT    circling there while still below the cruise altitude
    INBOUND  along the extended centreline toward the runway, at the cruise altitude and speed
    RTO      rejected take-off: idle, full brakes

The tower (sim/incidents.py) can hold the flight (``hold``: it circles at the gate at the cruise altitude
until cleared, and the Simulator cuts no engine meanwhile) and send it to another runway (``retarget``).

Long-haul routes (sim/longhaul.py) fly two legs with this law.  mode "depart" (leg 1): the destination
is the exit point near the edge of the origin's map - ENROUTE straight to it, climbing to the cruise
altitude all the way, never ORBIT or INBOUND (the Simulator ends the leg there).  mode "arrive" (leg 2):
the flight starts in the air at the edge of the destination's map, in ENROUTE, gear up, the throttle at
thr0 - from there it is the jet ferry's own approach.

Laws: the vertical channel commands a flight-path angle - the smaller of an altitude-capture law
(climb rate from the altitude error) and a speed-on-pitch law (while the throttle is at full the
speed sets the climb angle) - turned into an angle of attack through the trimmed lift curve plus a
flight-path-angle loop with an integrator; the throttle holds the speed with a PI law (full power
while climbing); the lateral channel banks toward the course: the gate, then the centreline.  When
full power stops climbing (an engine lost, the ceiling) the cruise altitude becomes the present one
(``ceiling``); a go-around (go_around) sends the vehicle back out to the gate when the energy band was
missed on the way in.
"""
from __future__ import annotations

import math

import numpy as np

from ..guidance import GuidanceCommand
from .approach import rollout_steer

KT = 1.0 / 0.514444
G0 = 9.80665
D2R = math.pi / 180.0
R2D = 180.0 / math.pi

VR_KEAS = 185.0          # rotation speed at the take-off weight REF_MASS (scaled with sqrt(weight))
V1_KEAS = 150.0          # AUTO: an engine lost below this speed rejects the take-off, above it the take-off goes on
REF_MASS = 109000.0
THETA_TO = 9.0           # attitude the rotation aims for on the runway [deg] (tail strike near 10.5 deg)
CLIMB_KEAS = 255.0       # climb speed (a little above the minimum-drag speed: about the best climb rate)
CRUISE_KEAS = 280.0      # cruise speed (260 above 5500 m, where full power holds no more: see cruise_keas)
GATE_D = 34000.0         # gate distance before the landing threshold, on the extended centreline [m]
FIX_D = 46000.0          # ... the fix used when arriving from the runway side of the gate [m]
GEAR_UP_AGL = 15.0       # gear up at positive climb above this height [m]
BANK_MAX = 25.0          # en-route bank limit [deg]


def _wrap(a):
    return (a + 180.0) % 360.0 - 180.0


class _Rwy:
    """Minimal runway end for rollout_steer(): centreline through c along unit d."""

    def __init__(self, c, d):
        self.c = np.asarray(c, float)
        self.d = np.asarray(d, float) / np.linalg.norm(d)
        self.r = np.array([self.d[1], -self.d[0]])
        self.heading = math.atan2(self.d[0], self.d[1])

    def to_rwy(self, e, n):
        p = np.array([e, n]) - self.c
        return float(p @ self.d), float(p @ self.r)


class PoweredGuidance:
    rate_hz = 10.0

    def __init__(self, sim, dep: dict, dest: dict, cruise_alt: float, mode: str = "ferry", thr0: float = 0.75):
        """dep: take-off runway {c (E, N of the centre), d (unit, take-off direction), half (half length),
        elev, start (E, N of the take-off position)}; dest: landing end {end, thr (E, N), d (unit,
        landing direction), elev}; cruise_alt: m MSL.  mode: "ferry" | "depart" (dest: a pseudo runway
        whose gate is the exit point) | "arrive" (airborne start, throttle thr0)."""
        self.sim = sim
        self.mode = mode
        self.thr0 = float(thr0)
        self.dep = dep
        self.dest = dest
        self.cruise_alt = float(cruise_alt)
        self.cruise_keas = CRUISE_KEAS if self.cruise_alt < 5500.0 else 260.0
        self.dep_rwy = _Rwy(dep["c"], dep["d"])
        self.dest_rwy = _Rwy(dest["thr"], dest["d"])
        thr = np.asarray(dest["thr"], float)
        self.gate = thr - GATE_D * np.asarray(dest["d"], float)
        self.fix = thr - FIX_D * np.asarray(dest["d"], float)
        self.hold = False          # the tower's hold: circle at the gate until it is lifted
        self.reset()

    def retarget(self, dest, cruise_alt=None):
        """Another landing end (the other end of the runway, or a diversion): back out to its gate."""
        self.dest = dest
        self.dest_rwy = _Rwy(dest["thr"], dest["d"])
        thr = np.asarray(dest["thr"], float)
        self.gate = thr - GATE_D * np.asarray(dest["d"], float)
        self.fix = thr - FIX_D * np.asarray(dest["d"], float)
        if cruise_alt is not None:
            self.cruise_alt = float(cruise_alt)
            self.cruise_keas = CRUISE_KEAS if self.cruise_alt < 5500.0 else 260.0
            self.ceiling = False
        self.target_pt = None
        if self.phase in ("ENROUTE", "ORBIT", "INBOUND"):
            self.phase = "ENROUTE"
            self.must_gate = True

    def set_hold(self, on):
        """The tower's hold: on - go (back) to the gate and circle there; off - carry on inbound."""
        self.hold = bool(on)
        if on and self.phase == "INBOUND":
            self.phase = "ENROUTE"
            self.target_pt = self.gate
            self.must_gate = True
        if on and self.phase in ("ENROUTE", "CLIMB"):
            self.target_pt = self.gate

    def reset(self):
        air = self.mode == "arrive"
        self.phase = "ENROUTE" if air else "HOLD"
        self.gi = 0.0 if air else None     # speed-on-pitch integrator (flight-path angle, rad)
        self.ti = self.thr0 if air else None   # throttle integrator
        self.gam_i = 0.0           # flight-path-angle loop integrator (rad)
        self.gear = not air
        self.orbit_dir = 1.0
        self.target_pt = None      # en-route waypoint: the gate, or the fix when arriving from the runway side
        self.must_gate = False     # after a go-around: back out to the gate / fix before joining the centreline
        self.t_last = None
        self.tel = {}
        self.target = {"alt": None, "hdg": None, "keas": None}
        self.rto_why = None
        self.ceiling = False       # full power no longer climbs (an engine out, or heavy and high): cruise where it is
        self._slow_t = None
        self._sink = False         # cruise: full power does not hold the speed, the height gives way
        self._sink_t = None

    # ------------------------------------------------------------------ helpers
    def vr(self):
        return VR_KEAS * math.sqrt(max(self.sim.sys.mass, 1.0) / REF_MASS)

    def _alpha_for_gamma(self, s, gam_c, dt, bank_deg):
        """Angle of attack for the commanded flight-path angle: the lift for the turn and the
        path-angle change, minus what the thrust carries, through the trimmed lift curve."""
        sim = self.sim
        g = math.radians(s.gamma)
        V = max(s.tas, 30.0)
        err = gam_c - g
        self.gam_i = float(np.clip(self.gam_i + err * dt, -0.15, 0.15))
        n = math.cos(g) + V * (0.35 * err + 0.06 * self.gam_i) / G0
        m = sim.sys.mass
        cb = max(math.cos(math.radians(bank_deg)), 0.5)
        thrust = sim.eng.total if sim.eng is not None else 0.0
        lift = n * m * G0 / cb - thrust * math.sin(math.radians(max(s.alpha, 0.0)))
        cl = lift / max(s.qbar * sim.geo.S, 1.0)
        gear = 1.0 if s.gear_pos > 0.5 else 0.0
        a = float(sim.tables.alpha_for_cl(cl, s.mach, 0.0, gear))
        if not math.isfinite(a):
            a = 14.0
        amax = float(sim._spawn_pm.alpha_max(s.mach)) + 1.0
        if s.agl_gear < 60.0:
            # tail clearance close to the runway (the same pitch limit as the landing flare)
            amax = min(amax, 9.7 + float(np.clip((s.agl_gear - 10.0) / 50.0, 0.0, 1.0)) * 5.3 - s.gamma)
        return float(np.clip(a, 0.0, amax))

    def _bank_to(self, s, psi_c, lim=BANK_MAX):
        err = _wrap(psi_c - s.track)
        lim = lim if s.agl_gear > 150.0 else min(lim, 10.0)
        if self.phase == "INBOUND":
            lim = min(lim + 5.0, 30.0)          # a tighter capture of the centreline
        return float(np.clip(1.5 * err, -lim, lim))

    def _throttle(self, s, v_t, dt):
        """PI on the equivalent airspeed (m/s) - the integrator starts where the throttle is."""
        e = v_t / KT - s.eas
        if self.ti is None:
            self.ti = float(self.sim.eng.thr) if self.sim.eng is not None else 0.6
        thr = self.ti + 0.05 * e
        if 0.0 < thr < 1.0 or (thr >= 1.0 and e < 0) or (thr <= 0.0 and e > 0):
            self.ti = float(np.clip(self.ti + 0.006 * e * dt, 0.0, 1.0))
        return float(np.clip(self.ti + 0.05 * e, 0.0, 1.0))

    def dist_thr(self, s):
        return float(math.hypot(s.pos[0] - self.dest["thr"][0], s.pos[1] - self.dest["thr"][1]))

    # ------------------------------------------------------------------ main
    def update(self, t, s) -> GuidanceCommand:
        dt = 0.1 if self.t_last is None else min(max(t - self.t_last, 0.0), 0.5)
        self.t_last = t
        sim = self.sim
        eng = sim.eng
        keas = s.eas * KT
        wow = any(s.wow)
        ph = self.phase
        cmd = GuidanceCommand(alpha_deg=0.0, gear_down=True, throttle=1.0, info="")
        # ---------------------------------------------------------- on the runway
        if ph in ("HOLD", "ROLL", "ROTATE", "RTO") and (wow or ph != "ROTATE"):
            steer, _, _ = rollout_steer(self.dep_rwy, s)
            cmd.steer_deg = steer
            if ph == "HOLD":
                cmd.brakes = 1.0
                cmd.throttle = 1.0
                if eng is not None and eng.running == 4 and eng.spooled() > 0.9:
                    self.phase = "ROLL"
                if eng is not None and eng.running < 4:
                    self._reject("engine lost before the roll")
            elif ph == "ROLL":
                if eng is not None and eng.running < 4 and keas < V1_KEAS:
                    self._reject(f"engine lost at {keas:.0f} KEAS (below V1 {V1_KEAS:.0f})")
                elif keas >= self.vr():
                    self.phase = "ROTATE"
            if self.phase == "ROTATE":
                # pitch rate onto the lift-off attitude; the elevons are at full travel until the nose wheel
                # comes off (about 220 KEAS at the full take-off weight), then the rate law stops the rotation
                # before the tail reaches the runway
                q = float(np.clip(1.2 * (THETA_TO - s.theta), -2.0, 3.0))
                cmd.pitch_rate_dps = q if (q > 0.0 or not s.wow[0]) else None
            if self.phase == "RTO":
                cmd.throttle = 0.0
                cmd.brakes = 1.0
                cmd.speedbrake_deg = 98.6 if s.ground_speed > 5.0 else 0.0
            self.target = {"alt": None, "hdg": math.degrees(self.dep_rwy.heading) % 360.0,
                           "keas": round(self.vr()) if self.phase in ("ROLL", "HOLD") else None}
            cmd.info = f"PWR/{self.phase}"
            self._tel(s)
            return cmd
        # ---------------------------------------------------------- airborne
        if ph in ("ROTATE",):
            self.phase = ph = "CLIMB"
            self.gi = math.radians(max(s.gamma, 3.0))
            self.gam_i = 0.0
        if self.gear and s.agl_gear > GEAR_UP_AGL and s.vs > 2.0:
            self.gear = False
        h = s.alt
        hc = self.cruise_alt
        # lateral: runway heading until 150 m, then direct to the gate - or, coming from the runway side of it,
        # to the fix FIX_D further out, so the turn back toward the runway (~13 km wide at 25 deg of bank) is
        # finished well before the cut point - circling there while still below the cruise altitude
        # (ORBIT), then along the extended centreline (INBOUND)
        x, y = self.dest_rwy.to_rwy(s.pos[0], s.pos[1])
        if ph == "CLIMB" and s.agl_gear > 150.0:
            self.phase = ph = "ENROUTE"
        if ph in ("ENROUTE", "CLIMB") and self.target_pt is None:
            self.target_pt = self.gate if (x < -GATE_D - 2000.0 or self.mode == "depart") else self.fix
        tp = self.target_pt if self.target_pt is not None else self.gate
        dg = float(math.hypot(tp[0] - s.pos[0], tp[1] - s.pos[1]))
        if ph == "ENROUTE" and dg < 3000.0 and self.mode != "depart":
            if h < hc - 400.0 or self.hold:
                self.phase = ph = "ORBIT"
                self.orbit_dir = 1.0 if y < 0.0 else -1.0       # circle toward the centreline side
            else:
                self.phase = ph = "INBOUND"
                self.target_pt = None
        if ph == "ORBIT" and h >= hc - 150.0 and not self.hold:
            self.phase = ph = "ENROUTE"
            self.target_pt = None
        if ph == "ENROUTE" and not self.must_gate and not self.hold and self.mode != "depart":
            # between the gate and the runway, near the centreline and flying toward the runway: join it
            along = abs(_wrap(s.track - math.degrees(self.dest_rwy.heading))) < 60.0
            if -GATE_D < x < -6000.0 and abs(y) < 4000.0 and h >= hc - 400.0 and along:
                self.phase = ph = "INBOUND"
                self.target_pt = None
        if ph == "INBOUND":
            self.must_gate = False
        if ph == "CLIMB":
            psi_c = math.degrees(self.dep_rwy.heading)
        elif ph == "ORBIT":
            psi_c = None
        elif ph == "INBOUND":
            psi_c = math.degrees(self.dest_rwy.heading) + float(np.clip(-y / 45.0, -45.0, 45.0))
        else:
            psi_c = math.degrees(math.atan2(tp[0] - s.pos[0], tp[1] - s.pos[1]))
        if psi_c is None:
            bank = BANK_MAX * self.orbit_dir
            hdg_t = None
        else:
            bank = self._bank_to(s, psi_c)
            hdg_t = psi_c % 360.0
        # vertical: altitude capture vs speed on pitch
        climbing = h < hc - 250.0
        # climb performance exhausted (an engine lost, or the ceiling): less than 1 m/s at full power for 45 s -
        # the cruise altitude becomes this one (the Simulator then also accepts a shortened glide approach)
        # - or the speed itself gives way at full power (an engine lost in the turn of the orbit, a downdraught):
        # 15 kt under the climb speed for 12 s
        if climbing and ph in ("ENROUTE", "ORBIT") and eng is not None and eng.thr > 0.98:
            slow = keas < CLIMB_KEAS - 15.0
            if s.vs < 1.0 or slow:
                self._slow_t = t if self._slow_t is None else self._slow_t
                if t - self._slow_t > (12.0 if slow else 45.0):
                    self.cruise_alt = hc = float(h)
                    self.cruise_keas = CRUISE_KEAS if hc < 5500.0 else 260.0
                    self.ceiling = True
                    climbing = False
                    self._slow_t = None
                    self.sim.event("warn", f"climb performance exhausted at {h:.0f} m: cruising there")
            else:
                self._slow_t = None
        # level at full power and the speed still gives way (engines lost on a long-haul crossing, the drag of a
        # damaged wing, a storm's downdraught): 15 kt under the climb speed for 12 s - then the height gives way
        # before the wing stalls: down at 3 deg (6 deg when 40 kt short) until the climb speed is back, and the
        # cruise goes on at that height and at that speed, where the thrust needed is the least
        if not climbing and ph in ("ENROUTE", "ORBIT", "INBOUND") and eng is not None:
            if self._sink:
                # (the cruise altitude comes down with the vehicle: nothing below asks to climb back meanwhile)
                self.cruise_alt = hc = float(min(h, hc))
                if keas >= CLIMB_KEAS or eng.thr < 0.9 or s.agl_gear < 700.0:
                    self._sink = False
            elif eng.thr > 0.98 and keas < CLIMB_KEAS - 15.0 and s.agl_gear > 900.0:
                self._sink_t = t if self._sink_t is None else self._sink_t
                if t - self._sink_t > 12.0:
                    self._sink = True
                    self._sink_t = None
                    self.cruise_keas = CLIMB_KEAS
                    self.ceiling = True
                    self.sim.event("warn", f"full power does not hold the speed at {h:.0f} m ({keas:.0f} KEAS): descending to keep it")
            else:
                self._sink_t = None
        else:
            self._sink, self._sink_t = False, None
        v_t = CLIMB_KEAS if (climbing and ph != "INBOUND") else self.cruise_keas
        if s.agl_gear < 450.0:
            # close to the ground: climb at the speed there is, accelerate higher up
            v_t = min(v_t, max(keas, self.vr() + 15.0))
        V = max(s.tas, 30.0)
        hdot_c = float(np.clip(0.04 * (hc - h), -12.0, 15.0))
        gam_alt = math.asin(float(np.clip(hdot_c / V, -0.5, 0.5)))
        e_v = (keas - v_t) / KT                                   # m/s, positive = fast
        if self.gi is None:
            self.gi = math.radians(s.gamma)
        # while climbing the speed law never asks for a descent (it trades the climb for speed, not height),
        # and close to the ground it keeps at least a 2 deg climb
        # (but well under the climb speed and high enough, the height gives way before the wing stalls)
        lo_g = math.radians(2.0 if s.agl_gear < 1500.0 else (-3.0 if e_v < -8.0 else 0.0)) if climbing else math.radians(-3.0)
        if self._sink and keas < CLIMB_KEAS - 40.0:
            lo_g = math.radians(-6.0)
        hi_g = math.radians(14.0)
        gam_spd = float(np.clip(self.gi + 0.006 * e_v, lo_g, hi_g))
        if climbing:
            # full power: the speed sets the climb angle (unless the altitude capture asks for less)
            spd = gam_spd < gam_alt
        else:
            # cruise: the throttle holds the speed; the speed law only steps in when full power cannot stop
            # a slow-down (then the altitude gives way, not the speed)
            spd = (self._sink or (self.ti is not None and self.ti >= 0.99 and e_v < -4.0)) and gam_spd < gam_alt
        gam_c = gam_spd if spd else gam_alt
        if spd:
            self.gi = float(np.clip(self.gi + 0.0012 * e_v * dt, lo_g, hi_g))
        else:
            # the other law governs: keep the speed law's integrator at the command (no wind-up)
            self.gi = float(np.clip(gam_c - 0.006 * e_v, lo_g, hi_g))
        thr = 1.0 if climbing else self._throttle(s, v_t, dt)
        if climbing:
            self.ti = None
        alpha = self._alpha_for_gamma(s, gam_c, dt, bank)
        cmd.alpha_deg = alpha
        cmd.bank_deg = bank
        cmd.throttle = thr
        cmd.gear_down = self.gear
        cmd.info = f"PWR/{self.phase}"
        self.target = {"alt": round(hc), "hdg": None if hdg_t is None else round(hdg_t), "keas": round(v_t)}
        self._tel(s)
        return cmd

    def go_around(self, why, climb=800.0):
        """Inbound and the energy band never fitted: back to the gate, higher if it was too low."""
        self.cruise_alt = min(self.cruise_alt + climb, 6800.0)
        self.cruise_keas = CRUISE_KEAS if self.cruise_alt < 5500.0 else 260.0
        self.phase = "ENROUTE"
        self.ti = None
        self.target_pt = None
        self.must_gate = True
        if climb > 0.0:
            self.sim.event("warn", f"too low for the glide ({why}): back to the gate, climbing to {self.cruise_alt:.0f} m")
        else:
            self.sim.event("warn", f"too high for the glide ({why}): back to the gate for another try")

    def _reject(self, why):
        self.phase = "RTO"
        self.rto_why = why
        self.sim.event("warn", f"take-off rejected: {why}")

    def _tel(self, s):
        x, y = self.dest_rwy.to_rwy(s.pos[0], s.pos[1])
        self.tel = {"phase": self.phase, "target": dict(self.target), "dist_thr": self.dist_thr(s), "hold": bool(self.hold),
                    "gate": [float(self.gate[0]), float(self.gate[1])],
                    # the point being flown to en route (the gate or the fix; None once inbound on the centreline)
                    "wp": None if self.target_pt is None else [float(self.target_pt[0]), float(self.target_pt[1])],
                    "dist_gate": float(math.hypot(self.gate[0] - s.pos[0], self.gate[1] - s.pos[1])),
                    "vr": round(self.vr()), "x_thr": x, "y_thr": y}
