"""Simulation orchestrator: plant (6-DOF + aero + gear) + FCS + guidance + telemetry."""
from __future__ import annotations

import math
import time

import numpy as np

from .aero import AeroModel
from .atmosphere import RHO0, atmosphere, gravity
from .envelope import VMO_KEAS, EnvelopeMonitor
from .dynamics import Context, RigidBody, R_to_euler_ned, R_to_quat, euler_ned_to_R, quat_to_R
from .engines import Engines
from .fcs import Actuators, FcsInput, FlightControl, wrap
from .gear import ANTISKID, LandingGear
from .hazards import Hazards
from .incidents import ENGINE_LOSS, Incidents
from .geometry import CH_BF, CH_LI, CH_LO, CH_RI, CH_RO, CH_RUD, CH_SB, CTRL_NAMES, build_geometry
from .guidance import REGISTRY, GuidanceCommand, GuidanceContext, SimState
from .gnc import guidance_scpmpc as _gnc_register  # noqa: F401  (registers "scp_mpc")
from .gnc.approach import ground_effect_lift
from .gnc.geometry import ApproachConfig, runway_ends, select_plan
from .gnc.model import PlanningModel
from .reduced_model import ReducedModel, TrimTables
from .scoring import report as landing_report
from .spawn import InitialState, approach_state, custom_spawn, random_spawn
from .systems import BRAKE_FUSE, MAX_LANDING, RCS_M, Systems
from .terrain import Terrain
from .trim import load_or_build_trim_tables
from .wind import WindModel

D2R = math.pi / 180.0
R2D = 180.0 / math.pi
DT = 0.01            # physics macro step
SUBSTEPS = 4         # near the ground
FCS_DT = 0.02
ENV_DT = 0.04        # envelope (overspeed / stall) monitor, 25 Hz like the GPC flight-control cycle
KT = 1.0 / 0.514444


def _default_field():
    try:
        from worldgen.build import default_field
        return default_field()
    except ImportError:              # browser build: sim/ without worldgen, always the default site
        return "ksc"
# per-channel autopilot of the Orbiter's panel (PITCH AUTO/CSS, ROLL/YAW AUTO/CSS, SPD BK AUTO/MAN,
# BODY FLAP AUTO/MAN); only consulted while mode == "MANUAL" (mode AUTO flies every channel)
# thr: the autothrottle of the jet engines (powered flights only, sim/engines.py; MAN = the pilot's lever)
# Manual-flight difficulty (reset message "difficulty"; absent = "real", which is the vehicle as it always was):
#   law       "css": the stick moves the commanded angle of attack and bank (the Orbiter's CSS; the pilot can
#             pull the wing past its lift maximum).  "path": the stick flies the flight path (_path_law):
#             pull / push is a load-factor increment, hands off the path that is being flown is held, and
#             the angle of attack is the law's business.  Nothing steers toward the guidance: the pilot
#             flies where he likes and the law only keeps the vehicle inside what it can do -
#   ground    (tau s, vs0 m/s): never a sink rate above height / tau + vs0, i.e. the path is pulled up in
#             time before the ground (an exponential flare with that time constant if the pilot does nothing)
#   float     (tau s, vs0 m/s): below 150 m and no longer fast, never a sink rate below height / tau + vs0 -
#             the path is not allowed to level off and float the speed away; between this curve and the
#             "ground" one the flare is the pilot's
#   bank      bank command limit [deg] (and less close to the ground: 10 deg + 0.15 deg per metre)
#             The path law also holds the angle of attack below a ceiling (no stall; low down no slower
#             than a flare takes, PATH_V_PROT), pulls up at the speed limit, and closes an automatic
#             speedbrake for a pilot who is on that ceiling.
#   auto_gear the gear comes down by itself this many seconds after the guidance called for it (None: never)
#   collapse  touchdown sink rate that breaks the gear [m/s]
#   damage    scale of all airframe-health losses
# A reset with "assist": false flies the level with the "real" handling (the lesson: its judging and airframe,
# the Orbiter's own control law).
ASSIST = {
    "easy": {"law": "path", "ground": (6.0, 1.5), "float": (7.0, 1.0), "bank": 60.0, "auto_gear": 0.0, "collapse": 9.0, "damage": 0.4},
    "normal": {"law": "path", "ground": (5.0, 2.5), "float": (7.0, 0.7), "bank": 70.0, "auto_gear": 3.0, "collapse": 7.5, "damage": 0.7},
    "real": {"law": "css", "ground": None, "float": None, "bank": 80.0, "auto_gear": None, "collapse": 6.0, "damage": 1.0},
}
# path law: full back / forward stick [g], the most the commanded path turns [rad/s], path loop gain [1/s] and
# trim integrator [1/s], load-factor ceiling
PATH_PULL_G, PATH_PUSH_G = 1.3, 0.9
PATH_RATE = math.radians(5.0)
PATH_K, PATH_KI = 0.7, 0.15
PATH_NZ_MAX = 2.5
PATH_A_OVER = 2.5        # alpha ceiling above the best-glide alpha [deg]
PATH_V_PROT = 240.0      # KEAS: low down the alpha ceiling holds this speed (what a flare takes) ...
PATH_V_H0, PATH_V_H1 = 150.0, 400.0     # ... in full above H1 [m above the ground], not at all below H0
PATH_LEAD = 0.6          # s: on releasing the stick the path still turns for about this long

AXIS_DEFAULT = {"pitch": "CSS", "roll": "CSS", "sb": "MAN", "bf": "AUTO", "thr": "MAN"}
AXIS_OPTS = {"pitch": ("AUTO", "CSS"), "roll": ("AUTO", "CSS"), "sb": ("AUTO", "MAN"), "bf": ("AUTO", "MAN"),
             "thr": ("AUTO", "MAN")}
AXIS_NAME = {"pitch": "pitch", "roll": "roll/yaw", "sb": "speedbrake", "bf": "body flap", "thr": "autothrottle"}
ROLL_SL = 2645.0         # powered take-off roll to lift-off at sea level with 108 t, no wind [m] (measured; scales
                         # with weight^2 / sigma^1.7)
WING_DESTROYED = 1.2    # m of crush + wear: the outer wing box (tip chord ~3.5 m, ~0.4 m deep) is gone


class Simulator:
    def __init__(self, seed=None, guidance="scp_mpc", verbose=True, planner="sync", spawn="feasible", field=None):
        """planner: 'sync' (headless, deterministic) or 'async' (worker process, real time).
        spawn: 'feasible' (energy band reachable by the GNC) or 'any' (unconstrained).
        field: landing site id from shared/sites.json (None = world.json, the default site).  The site
        is fixed for the life of the instance: terrain, runway, planning model and guidance are all
        built for it, so another site means another Simulator (server.py swaps them)."""
        self.verbose = verbose
        self.spawn_mode = spawn
        self.geo = build_geometry(field=field)
        # the active site's id as the clients see it (hello / state "field"); world.json carries no
        # "field" entry, so the default site is named by sites.json's default
        self.field = self.geo.world.get("field", {}).get("id") or _default_field()
        rw = self.geo.world["runway"]
        # runway ends as named in world.json: ends[1] is the landing direction of heading_deg
        # ("33" at KSC), ends[0] the reciprocal
        self.end_fwd, self.end_rev = str(rw["ends"][1]), str(rw["ends"][0])
        self.aero = AeroModel(self.geo)
        self.terrain = Terrain(self.geo.world, verbose=verbose)
        self.tables = TrimTables(load_or_build_trim_tables(self.aero, verbose=verbose))
        self.model = ReducedModel(self.tables, self.geo.mass, self.geo.S)
        self.gear = LandingGear(self.geo)
        self.body = RigidBody(self.geo, self.aero, self.gear, self.terrain)
        self.fcs = FlightControl(self.geo, self.body)
        self.envelope = EnvelopeMonitor(self.aero, self.tables, self.geo.mass, self.geo.S)
        self.act = Actuators(self.geo)
        self._act_rate0 = self.act.rate.copy()      # surface rates with all three hydraulic systems
        self.sys = Systems(self.geo.mass)           # APU fuel / hydraulics, propellant tanks (mass, CG)
        self._pending_sys = None                    # systems start state asked for with the next reset
        self._pending_inc = None                    # incidents block of the next reset (sim/incidents.py)
        self._pending_axis = None                   # per-channel autopilot switches of the next reset
        self.axis = dict(AXIS_DEFAULT)
        self.bf_man = 0.0                           # body-flap position commanded by hand (axis bf MAN) [rad]
        self.ctx = Context()
        self.wind = WindModel(seed)
        self.gctx = GuidanceContext(tables=self.tables, model=self.model, world=self.geo.world,
                                    geometry=self.geo.raw, mass=self.geo.mass, S=self.geo.S)
        self.gctx.options = {"planner": planner}
        self.gctx.terrain = self.terrain
        self.gctx.wind_info = lambda: (self.wind.speed, self.wind.dir_from)
        self._spawn_pm = PlanningModel(self.tables, self.geo.mass, self.geo.S,
                                       ground_elev=self.geo.world["runway"]["elevation"])
        self._spawn_ends = runway_ends(self.geo.world)
        # the landing runway of the flight: the site's own, or after a diversion (divert) another strip of
        # its map - then ``alt`` describes it for the clients
        self.rw = self.geo.world["runway"]
        self.alt = None
        self.rwy_only = None                        # destination runway end chosen by the pilot (None: guidance picks)
        self.difficulty = "real"                    # manual-flight assistance and judging (ASSIST), set with a reset
        self.assist = True                          # False: the level's judging without its piloting help
        self.man_gamma = 0.0                        # path law: the commanded flight-path angle [rad]
        self.a_trim = None                          # ... its alpha trim (None: taken from the vehicle on entry)
        self._path_on = False                       # ... flying the command right now
        self._path_held = False                     # ... the stick was deflected in the last step
        self._sb_hold = 0.0                         # ... time the automatic speedbrake is still held closed [s]
        self.prot = None                            # ... what it is protecting against: ground | speed | alpha
        self._gear_wait = 0.0                       # ASSIST auto_gear: time since the unanswered gear call [s]
        self._gear_auto = False                     # ... the gear was lowered for the pilot, lever not yet adopted
        self.guidance_name = guidance
        self.guidance = REGISTRY[guidance](self.gctx)
        self.rng = np.random.default_rng(seed)
        self.mode = "AUTO"
        self.manual = dict(pitch=0.0, roll=0.0, yaw=0.0, speedbrake=0.0, gear=False, brakes=0.0, chute=False,
                           bodyflap=0.0)
        self.events = []
        # powered (jet ferry) flights: engines, their guidance and the hand-over state (sim/engines.py,
        # sim/gnc/powered.py); inactive and None in every unpowered flight
        self.eng = Engines()
        self.pwg = None
        self._pending_pw = None
        self._pw_pool = None
        self.haz = Hazards(self)                    # weather cells, wind shear, traffic (sim/hazards.py)
        self._cmd_last = None                       # the last FCS command (the reaction-jet backup holds it)
        self._rcs_ev = 0
        self.inc = Incidents(self)                  # airframe health + in-flight incidents (off by default)
        self.paused = False
        self.time_scale = 1.0
        self.reset(seed=seed)

    # ------------------------------------------------------------------ events
    def event(self, level, text):
        self.events.append({"type": "event", "level": level, "text": text})
        if self.verbose:
            print(f"[sim] {level}: {text}", flush=True)

    def drain_events(self):
        ev, self.events = self.events, []
        return ev

    def drain_messages(self):
        """Events + guidance messages (plan / mpc / guidance events) for the clients."""
        out = []
        pop = getattr(self.guidance, "pop_messages", None)
        if pop is not None:
            for m in pop():
                if m.get("type") == "event" and self.verbose:
                    print(f"[gnc] {m['level']}: {m['text']}", flush=True)
                if m.get("type") == "event" and self.mode == "MANUAL":
                    m = dict(m, fd=True)        # advice of the flight director, not something done
                out.append(m)
        return self.drain_events() + out

    def latest_plan_message(self):
        f = getattr(self.guidance, "latest_plan_message", None)
        return f() if f else None

    def _ends(self, only=None):
        """Runway ends the guidance may plan to: both, or only the pilot's destination runway."""
        o = only if only is not None else self.rwy_only
        return {o: self._spawn_ends[o]} if o in self._spawn_ends else self._spawn_ends

    def _spawn_feasible(self, x3):
        pm = self._spawn_pm
        pm.set_wind(self.wind.speed, self.wind.dir_from)
        # the trimmed alpha must be flyable (below the control-margin ceiling)
        try:
            from .atmosphere import atmosphere as _atm
            T_, p_, rho_, a_, mu_ = _atm(x3[2])
            M = x3[3] / a_
            q = 0.5 * rho_ * x3[3] ** 2
            cl = self.geo.mass * 9.80665 * math.cos(x3[4]) / (q * self.geo.S)
            if self.tables.alpha_for_cl(cl, M) > float(pm.alpha_max(M)) + 0.5:
                return False
            cand, ok, note = select_plan(pm, x3, self._ends(), ApproachConfig())
        except Exception:
            return False
        return bool(ok) and cand.level == 0 and not cand.relaxed and cand.band_pos < 0.9

    # ------------------------------------------------------------------ reset
    def reset(self, seed=None, init: InitialState | None = None):
        if seed is not None:
            self.rng = np.random.default_rng(seed)
        self.episode = getattr(self, "episode", -1) + 1
        self._home_runway()
        self.haz.reset()             # (before a spawn is drawn: a microburst left blowing is in wind.steady())
        if init is None:
            init = random_spawn(self.rng, self.tables, self.terrain, self.geo.mass, self.geo.S,
                                wind_fn=self.wind.steady,
                                feasible=self._spawn_feasible if self.spawn_mode == "feasible" else None)
        self.x = np.concatenate([init.pos, init.vel, init.quat, init.omega]).astype(float)
        self.t = 0.0
        de, bf = math.radians(init.de_deg), math.radians(init.bf_deg)
        self.act.reset([de, de, de, de, bf, 0.0, 0.0])
        spec, self._pending_sys = self._pending_sys, None
        if isinstance(spec, dict):
            self.sys.reset(preset=str(spec.get("preset", "nominal")), minutes=float(spec.get("minutes", 5.0)),
                           rng=self.rng)
        else:
            self.sys.reset()
        # powered flight (jet ferry): engines, jet fuel, take-off runway, guidance; nothing at all for an
        # unpowered one (before the incidents, which draw the engine failures of a powered flight)
        pspec, self._pending_pw = self._pending_pw, None
        self._pw_reset(pspec)
        # incidents: own RNG (the simulator's is not touched); timed ones are spread over the expected
        # length of the flight, which the systems block carries
        ispec, self._pending_inc = self._pending_inc, None
        mins = 5.0
        if isinstance(ispec, dict):
            mins = float(ispec.get("minutes", spec.get("minutes", 5.0) if isinstance(spec, dict) else 5.0))
        self.haz.reset()
        self._cmd_last, self._rcs_ev = None, 0
        self.inc.reset(ispec, minutes=mins)
        # long haul leg 2: what the crossing left of the vehicle (propellant, APU fuel, damage, engines)
        lst = ((self.pw or {}).get("lh") or {}).get("state")
        if isinstance(lst, dict):
            self._lh_apply(lst)
        self.axis = dict(AXIS_DEFAULT)
        aspec, self._pending_axis = self._pending_axis, None
        if isinstance(aspec, dict):
            self.set_axis(aspec, quiet=True)
        self.bf_man = float(self.act.pos[CH_BF])
        self._act_prev = self.act.pos.copy()
        self._apply_systems()
        self.fcs.reset()
        self.fcs.cmd = self.act.pos.copy()
        self.gear.reset(down=init.gear_down)
        self.wind.reset_turbulence()
        # a powered flight starts on the runway: the landing logic (touchdown, rollout, score) arms only
        # once it has been airborne (_status_logic)
        self.status = "TAKEOFF" if self.pwg is not None and not self.pw.get("airborne") else "FLIGHT"
        self.chute_cmd = False
        self.chute_state = 0.0      # inflated area fraction
        self.chute_t = None
        self.chute_jettisoned = False
        self._air_hold = None
        self.brakes = 0.0
        self.steer = 0.0
        self.touchdown = None
        self.stop_info = None
        # landing report (sim/scoring.py): bounces, scraped regions, crash reason, time flown by hand
        self.landing = None
        self.crash_why = None
        self.bounces = 0
        self.scrape_regions = set()
        self._air_since = None
        self._t_manual = 0.0
        self._manual_share = 0.0
        # the stick starts centred and the manual levers where the vehicle is (gear as spawned)
        self.manual.update(pitch=0.0, roll=0.0, yaw=0.0, speedbrake=0.0, gear=bool(init.gear_down),
                           brakes=0.0, chute=False, bodyflap=0.0,
                           throttle=float(self.pw.get("thr0", 0.0)) if self.pw else 0.0)
        self.hydro_on = False       # hydroplaning reported (re-armed when the tyres grip again)
        self.scrape_last = {}       # region -> sim time of its last structural contact
        self.damage_reported = {}   # region -> damage depth already reported
        self.nose_td_reported = False
        self._fcs_acc = 0.0
        self._env_acc = 0.0
        self.envelope.reset()
        self._gd_acc = 1e9
        self.gcmd = GuidanceCommand(alpha_deg=init.alpha_deg, gear_down=init.gear_down)
        self.man_alpha = init.alpha_deg * D2R
        self.man_mu = 0.0
        self.man_gamma, self.a_trim, self._path_on, self.prot = 0.0, None, False, None
        self._sb_hold = 0.0
        self._gear_wait, self._gear_auto = 0.0, False
        self.last_Fb = np.zeros(3)
        self.last_Mg = np.zeros(3)
        self.last_aero = None
        self.last_detail = None
        self.last_hinge = {k: 0.0 for k in CTRL_NAMES}
        self.obs = self.observe()
        self.guidance.only = self.rwy_only          # before its reset: the first plan already honours it
        if self.pwg is None:
            self.guidance.reset(self.snapshot())
        else:
            # the unpowered guidance waits for the engine cut (_pw_handover); a plan from the runway
            # would only be thrown away, and its old flight's plan must not be shown or polled
            self._guidance_idle()
            self.pwg.reset()
        self.event("info", init.desc)

    def reset_to(self, init: InitialState):
        self.reset(init=init)

    # ------------------------------------------------------------------ user-placed start
    def _route_alt(self, sp: dict, only=None) -> float:
        """Start altitude (m MSL) for a route that only names a place: the lowest altitude from which the
        nominal approach fits the energy band with some margin, in the present wind and to the runway
        end(s) allowed.  Lower starts need the shortened low-energy approach, much higher ones extra
        HAC loops - neither is what "arriving from that place" should mean.  The band position is not
        monotonic in altitude (the route changes), hence a scan instead of a bisection; it starts at
        the altitude a best-glide straight line would need, which is always below the answer."""
        base = {k: v for k, v in sp.items() if k not in ("alt", "alt_km")}
        if "e" in base and "n" in base:
            d = math.hypot(float(base["e"]), float(base["n"]))
        else:
            d = float(base.get("dist_km", 40.0)) * 1000.0
        elev = float(self.geo.world["runway"]["elevation"])
        first = None
        for alt in np.arange(max(4000.0, round(0.17 * d, -3)), 26001.0, 1000.0) + elev:
            init, _ = self._custom_init({**base, "alt": float(alt)})
            a = self.assess_spawn(init, only=only)
            if not a.get("reachable"):
                continue
            if first is None:
                first = float(alt)
            if a.get("level") == 0 and not a.get("relaxed") and a.get("band", 0.0) >= 0.25:
                return float(alt)
        return first if first is not None else 15000.0 + elev

    def _custom_init(self, sp: dict, only=None):
        """InitialState from a client spawn spec: e, n (m) or dist_km + bearing_deg (from the runway
        centre), alt (m MSL) or alt_km - "auto" = matched to the distance (_route_alt), heading_deg
        (None/'runway' = toward the runway), speed + speed_unit (auto | mach | keas | tas), gamma_deg,
        gear_down."""
        if sp.get("alt", sp.get("alt_km")) == "auto":
            sp = {**{k: v for k, v in sp.items() if k not in ("alt", "alt_km")}, "alt": self._route_alt(sp, only)}
        if "e" in sp and "n" in sp:
            e, n = float(sp["e"]), float(sp["n"])
        else:
            d = float(sp.get("dist_km", 40.0)) * 1000.0
            b = math.radians(float(sp.get("bearing_deg", 0.0)))
            e, n = d * math.sin(b), d * math.cos(b)
        alt = float(sp["alt"]) if "alt" in sp else float(sp.get("alt_km", 15.0)) * 1000.0
        hd = sp.get("heading_deg")
        hd = None if hd is None or hd == "runway" else float(hd)
        rc = self.geo.world["runway"]["center_en"]
        return custom_spawn(self.tables, self.terrain, self.geo.mass, self.geo.S, e, n, alt, heading_deg=hd,
                            speed=sp.get("speed"), speed_unit=sp.get("speed_unit", "auto"),
                            gamma_deg=float(sp.get("gamma_deg", -8.0)), wind_fn=self.wind.steady,
                            gear_down=sp.get("gear_down"), rwy_center=(float(rc[0]), float(rc[1])))

    def assess_spawn(self, init: InitialState, only=None) -> dict:
        """Energy-band reachability of a start state (same estimate the guidance plans with).
        only: runway end to assess for (default: the one pinned for the flight, else both)."""
        agl = init.pos[2] - self.terrain.height(init.pos[0], init.pos[1])
        v_air = init.vel - self.wind.steady(agl)
        V = float(np.linalg.norm(v_air))
        x3 = np.array([init.pos[0], init.pos[1], init.pos[2], V,
                       math.asin(max(-1.0, min(1.0, v_air[2] / max(V, 1e-3)))), math.atan2(v_air[0], v_air[1])])
        pm = self._spawn_pm
        pm.set_wind(self.wind.speed, self.wind.dir_from)
        try:
            cand, ok, note = select_plan(pm, x3, self._ends(only), ApproachConfig())
        except Exception as ex:
            return {"reachable": False, "note": f"assessment failed: {ex!r}", "summary": "assessment failed"}
        # ground track to the autoland interface and a flight-time estimate (to wheels stop) for the route
        # preview: the speed falls from V to the ~170 m/s of the outer glide slope, most of the way spent
        # nearer the low end, then ~2 min of approach, landing and rollout (fits flown routes within ~10 s)
        track = float(cand.L_taem)
        out = {"reachable": bool(ok), "rwy": cand.rwy.name, "side": int(cand.side), "loops": int(cand.path.loops),
               "band": float(cand.band_pos), "level": int(cand.level), "note": note,
               "e_avail": float(cand.dE_avail), "e_min": float(cand.dE_min), "e_max": float(cand.dE_max),
               "relaxed": bool(cand.relaxed), "hac_r": float(cand.path.r2), "head": float(cand.head),
               "hac_c": cand.hac()["center"], "track": track, "eta": track / (0.42 * (V + 170.0)) + 120.0,
               "v0": V, "mach0": float(V / atmosphere(init.pos[2])[3])}
        if ok:
            out["summary"] = (f"reachable: RWY{cand.rwy.name} {'right' if cand.side > 0 else 'left'} HAC, "
                              f"energy band {cand.band_pos:.2f}" + (f" ({note})" if note else ""))
        else:
            out["summary"] = note or "not reachable"
        return out

    def _final_init(self, x_thr, V=None, rwy=None):
        """InitialState on the approach-and-land reference profile, ``x_thr`` metres along the
        runway from the threshold (negative = before it).  V: true airspeed, default the OGS
        equivalent airspeed; rwy: a runway end name (default the heading_deg direction, '33' at KSC),
        or 'wind' (the end with the headwind)."""
        from .gnc.approach import vertical_profile
        cfg = ApproachConfig()
        H, _, _ = vertical_profile(cfg)
        h_cg = float(H(x_thr))
        gam = math.degrees(math.atan((float(H(x_thr + 5.0)) - float(H(x_thr - 5.0))) / 10.0))
        hfwd = float(self.geo.world["runway"]["heading_deg"])
        end = str(rwy or self.end_fwd)
        if end == "wind":
            end = self.end_fwd if math.cos(math.radians(self.wind.dir_from - hfwd)) >= 0.0 else self.end_rev
        sgn, hdg = (1.0, hfwd) if end != self.end_rev else (-1.0, hfwd + 180.0)
        if V is None:
            V = cfg.eas_ogs * math.sqrt(RHO0 / atmosphere(self.terrain.rwy_elev + h_cg)[2])
        return approach_state(self.terrain, self.tables, height_agl=h_cg - 4.9, V=V, gamma_deg=gam,
                              offset_along=sgn * (-self.terrain.rwy_half_len + x_thr), runway_dir_deg=hdg,
                              gear_down=h_cg < 600.0)

    # ------------------------------------------------------------------ in-flight edit
    def adjust(self, spec: dict) -> bool:
        """Change the airborne state in place: airspeed, air-relative heading / flight-path angle
        (the direction of the velocity through the air) and altitude, each optional.

        spec: speed + speed_unit (mach | keas | tas m/s), heading_deg or d_heading_deg,
        gamma_deg, alt (m MSL) or d_alt (m).  The attitude turns with the velocity, so angle of
        attack, sideslip, bank and body rates stay what they were, an altitude change alone keeps the
        equivalent airspeed; the time keeps running and the
        guidance plans afresh from the new state.  Clamped like a custom spawn (>= 150 m above the
        terrain, 75 m/s .. Mach 3); returns False when the vehicle is not in free flight."""
        if self.status != "FLIGHT" or any(self.gear.wow) or self.chute_state > 0.0:
            self.event("warn", "adjust: only possible in free flight")
            return False
        x = self.x
        R = quat_to_R(x[6:10])
        pos = x[0:3].copy()

        def wind_at(p):                                   # mean wind (no gusts) at a position
            agl_ = p[2] - self.terrain.height(p[0], p[1])
            w = np.array(self.wind.steady(agl_), dtype=float)
            w[2] += self.wind.vertical(agl_)
            return w

        v_air = x[3:6] - wind_at(pos)
        V = float(np.linalg.norm(v_air))
        if V < 1.0:
            return False
        psi0 = math.atan2(v_air[0], v_air[1])
        gam0 = math.asin(max(-1.0, min(1.0, v_air[2] / V)))
        warn = []
        # altitude
        moved = False
        if spec.get("alt") is not None or spec.get("d_alt") is not None:
            alt = float(spec["alt"]) if spec.get("alt") is not None else pos[2] + float(spec["d_alt"])
            hg = float(self.terrain.height(pos[0], pos[1]))
            if alt - hg < 150.0:
                alt = hg + 150.0
                warn.append(f"altitude raised to {alt:.0f} m (150 m above the terrain)")
            if alt > 40000.0:
                alt = 40000.0
                warn.append("altitude limited to 40 km")
            moved = abs(alt - pos[2]) > 0.5
            pos[2] = alt
        rho_old = atmosphere(x[2])[2]
        T, p, rho, a, mu = atmosphere(pos[2])
        # speed: an altitude change alone keeps the equivalent airspeed (dynamic pressure), so the
        # vehicle stays on its trimmed angle of attack instead of stalling high up / overspeeding low
        V *= math.sqrt(rho_old / rho)
        if spec.get("speed") is not None:
            unit = str(spec.get("speed_unit", "tas")).lower()
            s = float(spec["speed"])
            V = s * a if unit == "mach" else s / KT * math.sqrt(RHO0 / rho) if unit == "keas" else s
        Vmin, Vmax = 75.0, 3.0 * a
        if not Vmin <= V <= Vmax:
            V = float(np.clip(V, Vmin, Vmax))
            warn.append(f"speed clamped to {V:.0f} m/s")
        # direction through the air
        psi = psi0
        if spec.get("heading_deg") is not None:
            psi = math.radians(float(spec["heading_deg"]))
        elif spec.get("d_heading_deg") is not None:
            psi = psi0 + math.radians(float(spec["d_heading_deg"]))
        gam = gam0 if spec.get("gamma_deg") is None else math.radians(float(np.clip(float(spec["gamma_deg"]), -45.0, 30.0)))
        # rotate the body with the wind axes: R_new = W_new W_old^T R (alpha, beta, bank kept)
        Wo = euler_ned_to_R(psi0, gam0, 0.0)
        Wn = euler_ned_to_R(psi, gam, 0.0)
        Rn = Wn @ Wo.T @ R
        v_dir = np.array([math.cos(gam) * math.sin(psi), math.cos(gam) * math.cos(psi), math.sin(gam)])
        self.x[0:3] = pos
        self.x[3:6] = V * v_dir + wind_at(pos)
        self.x[6:10] = R_to_quat(Rn)
        self.obs = self.observe()
        self._gd_acc = 1e9                                # guidance runs on the next step
        if moved:
            self.episode += 1                             # a jump: the clients start a fresh trail
        self.guidance.reset(self.snapshot())
        for w in warn:
            self.event("warn", f"adjust: {w}")
        o = self.obs
        self.event("info", f"adjust: alt {pos[2] / 1000:.2f} km, Mach {o['mach']:.2f}, "
                           f"{o['eas'] * KT:.0f} KEAS, heading {math.degrees(psi) % 360.0:.0f} deg, "
                           f"gamma {math.degrees(gam):.1f} deg - replanning")
        return True

    # ------------------------------------------------------------------ observation
    def observe(self, F_aero=None):
        x = self.x
        R = quat_to_R(x[6:10])
        pos, vel, w = x[0:3], x[3:6], x[10:13]
        T, p, rho, a, mu = atmosphere(pos[2])
        hg = self.terrain.height(pos[0], pos[1])
        agl = pos[2] - hg
        self.ctx.wind_w = self.wind.steady(agl)
        self.ctx.wind_w[2] += self.wind.vertical(agl)
        wind = self.ctx.wind_w + R @ self.wind.gust_body
        v_air_w = vel - wind
        v_air = R.T @ v_air_w
        V = float(np.linalg.norm(v_air))
        Vs = max(V, 1e-3)
        alpha = math.atan2(v_air[2], v_air[0])
        beta = math.asin(max(-1.0, min(1.0, v_air[1] / Vs)))
        # wind-axis bank
        xw = v_air_w / Vs
        ca, sa = math.cos(alpha), math.sin(alpha)
        zw = R @ np.array([-sa, 0.0, ca])
        d = np.array([0.0, 0.0, -1.0])
        zr = d - (d @ xw) * xw
        nzr = np.linalg.norm(zr)
        if nzr > 1e-6:
            zr /= nzr
            yr = np.cross(zr, xw)
            mu_b = math.atan2(-(zw @ yr), zw @ zr)
        else:
            mu_b = 0.0
        gamma_air = math.asin(max(-1.0, min(1.0, v_air_w[2] / Vs)))
        gs = math.hypot(vel[0], vel[1])
        gamma_i = math.atan2(vel[2], max(gs, 1e-6))
        track = math.degrees(math.atan2(vel[0], vel[1])) % 360.0
        psi, theta, phi = R_to_euler_ned(R)
        qbar = 0.5 * rho * V * V
        rm = self.geo.gear_pts["main_l"]
        pm = pos + R @ rm
        pm2 = pos + R @ self.geo.gear_pts["main_r"]
        agl_gear = min(pm[2] - self.terrain.height(pm[0], pm[1]), pm2[2] - self.terrain.height(pm2[0], pm2[1]))
        along, cross = self.terrain.runway_frame(pos[0], pos[1])
        o = dict(R=R, rho=rho, a=a, mu_visc=mu, T=T, agl=agl, wind=wind, v_air=v_air, V=V, alpha=alpha,
                 beta=beta, mu=mu_b, gamma=gamma_air, gamma_i=gamma_i, track=track, psi=psi, theta=theta,
                 phi=phi, qbar=qbar, mach=V / a, gs=gs, agl_gear=agl_gear, along=along, cross=cross,
                 eas=V * math.sqrt(rho / RHO0), g=gravity(pos[2]))
        return o

    def snapshot(self) -> SimState:
        o = self.obs
        x = self.x
        ld = 0.0
        if self.last_aero is not None:
            ld = self.last_aero.get("ld", 0.0)
        return SimState(
            t=self.t, pos=x[0:3].copy(), vel=x[3:6].copy(), quat=x[6:10].copy(), omega=x[10:13].copy(),
            alpha=o["alpha"] * R2D, beta=o["beta"] * R2D, bank=o["mu"] * R2D, gamma=o["gamma"] * R2D,
            gamma_i=o["gamma_i"] * R2D, track=o["track"], heading=(o["psi"] * R2D) % 360.0,
            phi=o["phi"] * R2D, theta=o["theta"] * R2D, mach=o["mach"], tas=o["V"], eas=o["eas"],
            qbar=o["qbar"], rho=o["rho"], alt=x[2], agl=o["agl"], agl_gear=o["agl_gear"], vs=x[5],
            status=self.status, wow=list(self.gear.wow), gear_pos=self.gear.pos, ground_speed=o["gs"],
            rwy_along=o["along"], rwy_cross=o["cross"], rwy_heading=self.rw["heading_deg"],
            mass=self.geo.mass, ld=ld, wind=o["wind"].copy())

    # ------------------------------------------------------------------ inputs
    def set_mode(self, mode):
        mode = "MANUAL" if str(mode).upper() == "MANUAL" else "AUTO"
        if mode != self.mode:
            self.mode = mode
            o = self.obs
            self.man_alpha = o["alpha"]
            self.man_mu = o["mu"]
            self._path_on = False            # the path law starts again from the path being flown
            if mode == "MANUAL":
                self.manual["gear"] = self.gear.cmd_down
                self.manual["speedbrake"] = self.act.pos[CH_SB] / self.geo.limits["speedbrake"][1]
                self.bf_man = float(self.act.pos[CH_BF])
            self.event("info", f"mode -> {mode}")

    def set_control(self, msg):
        # a client that has not seen the reset yet still sends the previous flight's levers (gear
        # down after a landing): messages stamped with another episode are dropped
        ep = msg.get("ep")
        if ep is not None and int(ep) != int(self.episode):
            return
        m = self.manual
        for k in ("pitch", "roll", "yaw"):
            if k in msg and msg[k] is not None:
                m[k] = float(np.clip(float(msg[k]), -1.0, 1.0))
        if msg.get("speedbrake") is not None:
            m["speedbrake"] = float(np.clip(float(msg["speedbrake"]), 0.0, 1.0))
        if "gear" in msg and msg["gear"] is not None:
            m["gear"] = bool(msg["gear"])
        if "brakes" in msg and msg["brakes"] is not None:
            m["brakes"] = float(np.clip(float(msg["brakes"]), 0.0, 1.0))
        if "chute" in msg and msg["chute"] is not None:
            m["chute"] = bool(msg["chute"])
        if msg.get("bodyflap") is not None:
            m["bodyflap"] = float(np.clip(float(msg["bodyflap"]), -1.0, 1.0))

    def set_axis(self, msg, quiet=False):
        """Per-channel autopilot switches (any subset of pitch / roll: AUTO|CSS, sb / bf: AUTO|MAN).
        Bumpless both ways: while a channel is AUTO the pilot's integrators follow what is commanded
        (see _commands), and a body flap taken to MAN starts from where the flap is."""
        for k, opts in AXIS_OPTS.items():
            v = msg.get(k)
            if v is None:
                continue
            v = str(v).upper()
            if v not in opts or v == self.axis[k]:
                continue
            if k == "bf" and v == "MAN":
                self.bf_man = float(self.act.pos[CH_BF])
                self.manual["bodyflap"] = 0.0
            self.axis[k] = v
            if not quiet:
                self.event("info", f"{AXIS_NAME[k]} channel -> {v}")

    # ------------------------------------------------------------------ FCS / guidance
    def _eval_batch(self, ctrls):
        o = self.obs
        r = self.aero.evaluate(o["v_air"], self.x[10:13], o["rho"], o["a"], o["mu_visc"], o["agl"],
                               o["R"][2, :], ctrls, gear_pos=self.gear.pos, chute=self.chute_state)
        return r.F, r.M

    def _commands(self, dt):
        """Assemble FCS commands from guidance (AUTO) or the stick (MANUAL)."""
        o = self.obs
        on_ground = any(self.gear.wow)
        if self.mode == "AUTO":
            g = self.gcmd
            cmd = dict(alpha=g.alpha_deg * D2R, bank=g.bank_deg * D2R, beta=g.beta_deg * D2R,
                       sb=g.speedbrake_deg * D2R, steer=g.steer_deg * D2R,
                       pitch_rate=None if g.pitch_rate_dps is None else g.pitch_rate_dps * D2R)
            self.gear.cmd_down = bool(g.gear_down) or self.gear.cmd_down and on_ground
            self.brakes = g.brakes
            self.chute_cmd = g.chute
        else:
            m = self.manual
            ax = self.axis
            g = self.gcmd
            # (a flight computer restarting, sim/incidents.py gpc: the plain CSS and nothing else until it is back)
            A = ASSIST[self.difficulty if self.assist and not self.inc.law_lost else "real"]
            # (the path law also in a powered flight - only not on the ground and the take-off run)
            path = A["law"] == "path" and not on_ground and self.status != "TAKEOFF" and o["qbar"] > 300.0
            lim_b = A["bank"] * D2R
            if path:
                lim_b = min(lim_b, (10.0 + 0.15 * max(o["agl_gear"], 0.0)) * D2R)     # no wing tip into the ground
            self.man_mu = float(np.clip(wrap(self.man_mu + m["roll"] * 15.0 * D2R * dt), -lim_b, lim_b))
            self.prot = None
            if path and ax["pitch"] != "AUTO":
                self.man_alpha = self._path_law(dt, m["pitch"], A)
            else:
                # the Orbiter's CSS: no alpha protection, the pilot can pull the wing past its lift maximum
                self.man_alpha = float(np.clip(self.man_alpha + m["pitch"] * 5.0 * D2R * dt, -2.0 * D2R, 40.0 * D2R))
                self._path_on = False
            cmd = dict(alpha=self.man_alpha, bank=self.man_mu, beta=m["yaw"] * 4.0 * D2R,
                       sb=m["speedbrake"] * self.geo.limits["speedbrake"][1],
                       steer=m["yaw"] * 10.0 * D2R,
                       pitch_rate=(m["pitch"] * 3.0 - 1.0) * D2R if abs(m["pitch"]) > 0.05 else None)
            # channels the autopilot holds: the guidance's command, with the pilot's integrator kept on it
            # so that handing the channel back does not step the command
            if ax["pitch"] == "AUTO":
                a = g.alpha_deg * D2R
                if not on_ground:       # the same control-margin ceiling as in mode AUTO (_fcs_step)
                    a = min(a, math.radians(float(self._spawn_pm.alpha_max(o["mach"])) + 1.5))
                self.man_alpha = float(np.clip(a, -2.0 * D2R, 40.0 * D2R))
                cmd["alpha"] = a
                cmd["pitch_rate"] = None if g.pitch_rate_dps is None else g.pitch_rate_dps * D2R
            if ax["roll"] == "AUTO":
                self.man_mu = float(np.clip(wrap(g.bank_deg * D2R), -80 * D2R, 80 * D2R))
                cmd["bank"] = g.bank_deg * D2R
                cmd["beta"] = g.beta_deg * D2R
            if ax["sb"] == "AUTO":
                cmd["sb"] = g.speedbrake_deg * D2R
                # path law, low and slow: a pilot holding the stick against the alpha ceiling (or below any
                # approach speed) has no energy to give away - the brake closes whatever the guidance, which
                # plans for a vehicle on its own profile, asks; held a few seconds so it does not chatter
                if path and o["agl_gear"] < 3000.0:
                    # (the ceiling of the last 30 m is the tail's: every flare touches it, with speed in hand)
                    keas = o["eas"] * KT
                    if (self.prot == "alpha" and keas < 240.0 and o["agl_gear"] > 30.0) or keas < 192.0:
                        self._sb_hold = 3.0
                if self._sb_hold > 0.0:
                    self._sb_hold -= dt
                    cmd["sb"] = 0.0
                m["speedbrake"] = float(np.clip(cmd["sb"] / self.geo.limits["speedbrake"][1], 0.0, 1.0))
            if on_ground:
                cmd["beta"] = 0.0
                self.man_alpha = o["alpha"]
                self.man_mu = 0.0
            # (a powered flight: only once its glide has begun - the climb-out retracts the gear on purpose)
            ag = A["auto_gear"]
            if ag is not None and g.gear_down and not m["gear"] and not on_ground and not self._pw_flying():
                # a forgotten gear lever ends the flight: lowered for the pilot - at once on the easy level,
                # after a few seconds without an answer on the next.  The client's lever follows the event;
                # until it does its control messages still say "up", which the latch overrides
                self._gear_wait += dt
                if self._gear_auto or self._gear_wait >= ag:
                    m["gear"] = True
                    if not self._gear_auto:
                        self._gear_auto = True
                        self.event("info", "gear down (automatic)" if ag <= 0.0 else "gear down (automatic, the lever was still up)")
            else:
                self._gear_wait = 0.0
                if m["gear"]:
                    self._gear_auto = False
            self.gear.cmd_down = m["gear"] or (self.gear.cmd_down and on_ground)
            self.brakes = m["brakes"]
            self.chute_cmd = m["chute"]
        if self.pwg is not None:
            self._pw_commands(cmd)
        # a jammed uplock (sim/incidents.py) holds the gear up until it is released
        self.gear.cmd_down = self.inc.gear_cmd(self.gear.cmd_down, bool(self.manual["gear"]), self.mode)
        return cmd

    def _path_law(self, dt, stick, A):
        """Manual pitch law of the assisted levels (ASSIST law "path"): the stick flies the flight path.

        The stick is a load-factor increment, i.e. a rate of the flight-path angle: while it is deflected the
        law only delivers that lift (the reference rides along with the path, as in any rate-command /
        attitude-hold system - a reference running ahead of the vehicle is what makes a pilot who follows a
        director oscillate).  Released, the path the vehicle is about to settle on is taken as the reference
        and held.  The angle of attack follows from the lift needed (trim tables, the bank and the ground
        effect counted in) plus a slow trim integrator for what the tables miss.  Three protections,
        reported in self.prot: the sink rate the remaining height can still arrest ("ground"), a pull-up at
        the speed limit ("speed"), and the control-margin / tail-scrape ceiling of the angle of attack
        ("alpha") - there the commanded path gives way to what the wing can hold instead of stalling it;
        and low without speed to spare the path is kept from levelling off ("flare").
        Returns the alpha command [rad]."""
        o = self.obs
        V, g0, gam = max(o["V"], 40.0), o["g"], o["gamma"]
        if not self._path_on:
            self._path_on, self._path_held, self.man_gamma, self.a_trim = True, False, gam, None
            stick = 0.0         # (the entry step takes its trim from the path being flown, not from a held stick)
        held = abs(stick) > 0.05
        dn = stick * (PATH_PULL_G if stick > 0.0 else PATH_PUSH_G) if held else 0.0
        rate = float(np.clip(dn * g0 / V, -PATH_RATE, PATH_RATE))
        if held:
            gc = gam
        elif self._path_held:
            # just released: where the path settles once the lift excess has gone (the alpha loop's lag)
            la = self.last_aero
            gdot_now = ((la["lift"] * math.cos(o["mu"]) / self.sys.mass - g0 * math.cos(gam)) / V) if la else 0.0
            gc = gam + float(np.clip(gdot_now * PATH_LEAD, -2.0 * D2R, 2.0 * D2R))
        else:
            gc = self.man_gamma
        self._path_held = held
        prot, ff = None, 0.0
        over = o["eas"] * KT - (VMO_KEAS - 8.0)
        if over > 0.0:
            ff, prot = min(0.3 * over, 4.0) * D2R, "speed"      # pull up: a rate of the path, whatever the stick says
        if A["ground"] is not None:
            tau, vs0 = A["ground"]
            vs = float(self.x[5])
            h = max(o["agl_gear"] + min(vs, 0.0) * PATH_LEAD, 0.0)      # the height left when the pull has built up
            g_min = -math.asin(min((h / tau + vs0) / V, 0.95))
            if gc < g_min:
                # on the limit the sink has to fall as fast as the height does: that rate of the path is fed
                # forward, the loop only closes what is left
                gc, prot, ff = g_min, "ground", max(ff, max(-vs, 0.0) / tau / V)
            else:
                # above it the push runs out as the path nears the limit, so it is met without diving through
                rate = max(rate, -(gam - g_min))
            # ... and no levelling off high either: below 150 m a vehicle that is no longer fast has the speed
            # for one flare, and a pilot who holds the stick back floats it away and drops the rest of the
            # way.  The path there is kept at least as steep as a slower flare curve - between the two curves
            # the landing is the pilot's.  (Fast - a low pass - nothing is asked.)
            tau2, vs2 = A["float"]
            w = float(np.clip((290.0 - o["eas"] * KT) / 20.0, 0.0, 1.0))
            if w > 0.0 and o["agl_gear"] < 150.0 and not self._pw_flying():       # (under power: a climb-out)
                g_flat = -math.asin(min((max(o["agl_gear"], 0.0) / tau2 + vs2) / V, 0.95)) * w
                if gc > g_flat and prot != "ground":
                    gc, prot = g_flat, prot or "flare"
                rate = min(rate, max(g_flat - gam, 0.0))    # (also on top of the ground protection)
        if prot is not None and rate < 0.0:
            rate = 0.0                              # no pushing into a protection
        # the lift this path needs
        gdot = PATH_K * (gc - gam) + ff
        # (a pull on top of a protection is not added to it: whichever of the two asks for more)
        gdot = max(gdot, rate) if prot is not None and rate > 0.0 else gdot + rate
        n = float(np.clip((math.cos(gam) + V * gdot / g0) / max(math.cos(o["mu"]), 0.35), 0.15, PATH_NZ_MAX))
        cl = n * self.sys.mass * g0 / (max(o["qbar"], 1.0) * self.geo.S) / ground_effect_lift(o["agl"])
        a_ff = float(self._spawn_pm.alpha_for_cl(cl, o["mach"], self.act.pos[CH_SB] * R2D, self.gear.pos)) * D2R
        if self.a_trim is None:
            self.a_trim = float(np.clip(self.man_alpha - a_ff, -4.0 * D2R, 4.0 * D2R))      # no step on entry
        a = a_ff + self.a_trim
        # ceiling.  Up high the control-margin one, which is also as far as the guidance goes (its turns and
        # its energy dumps of the return fly well past the best glide).  Below 3000 m it comes down, from
        # 1500 m to a little past the best glide: held against it the vehicle settles near 210 KEAS with
        # something left to flare on, where the control-margin ceiling would let it mush down at 160.  The
        # pilot's own flare (the last 60 m) gets two degrees more, the ground protection all of the margin,
        # and close to the runway the tail sets the limit
        a_max = float(self._spawn_pm.alpha_max(o["mach"])) + 1.5
        if prot != "ground":
            hg = o["agl_gear"]
            low = float(self._spawn_pm.alpha_best(o["mach"])) + PATH_A_OVER + (2.0 if hg < 60.0 else 0.0)
            # ... and above PATH_V_H0 (in full from PATH_V_H1) no more than carries the weight at PATH_V_PROT: held
            # against that the vehicle comes down the approach with the speed a flare takes, instead of
            # arriving at the ground slow with nothing left to pull
            cl_v = self.sys.mass * g0 * math.cos(gam) / (0.5 * RHO0 * (PATH_V_PROT / KT) ** 2 * self.geo.S)
            a_v = float(self._spawn_pm.alpha_for_cl(cl_v, o["mach"], self.act.pos[CH_SB] * R2D, self.gear.pos)) + self.a_trim * R2D
            if not self._pw_flying():           # (the engines' climb is flown slower than that)
                low += (min(low, a_v) - low) * float(np.clip((hg - PATH_V_H0) / (PATH_V_H1 - PATH_V_H0), 0.0, 1.0))
            a_max = min(a_max, low + (a_max - low) * float(np.clip((hg - 1500.0) / 1500.0, 0.0, 1.0)))
        a_max = min(math.radians(a_max),
                    math.radians(9.7 + float(np.clip((o["agl_gear"] - 10.0) / 50.0, 0.0, 1.0)) * 5.3) - gam)
        if a > a_max:
            a, prot = a_max, prot or "alpha"
            gc = min(gc, gam + 1.0 * D2R)           # the commanded path does not run away from the wing
        elif not held:
            self.a_trim = float(np.clip(self.a_trim + PATH_KI * (gc - gam) * dt, -4.0 * D2R, 4.0 * D2R))
        self.man_gamma, self.prot = gc, prot
        return max(a, -2.0 * D2R)

    def _fd_stick(self, o, g):
        """Flight director of the path law: the pitch stick deflection (-1..1) with which the commanded path
        turns as fast as the guidance's angle of attack (at its bank) would turn the real one - pull when the
        guidance wants more lift than level-path flight takes, nothing on a straight reference."""
        if any(self.gear.wow) or o["qbar"] < 300.0:
            return 0.0
        V, g0 = max(o["V"], 40.0), o["g"]
        cl = float(self._spawn_pm.coeffs(g.alpha_deg, o["mach"], self.act.pos[CH_SB] * R2D, self.gear.pos)[0])
        n = cl * o["qbar"] * self.geo.S * ground_effect_lift(o["agl"]) / (self.sys.mass * g0)
        dn = n * math.cos(g.bank_deg * D2R) - math.cos(o["gamma"])
        return float(np.clip(dn / (PATH_PULL_G if dn > 0.0 else PATH_PUSH_G), -1.0, 1.0))

    def _fcs_step(self):
        o = self.obs
        cmd = self._commands(FCS_DT)
        self._cmd_last = cmd
        # AUTO: the guidance alpha command is limited to the control-margin ceiling (trimmable with
        # roll / yaw authority left), for every guidance law.  Manual flight is not limited.
        if not any(self.gear.wow) and self.mode == "AUTO":
            a_lim = math.radians(float(self._spawn_pm.alpha_max(o["mach"])) + 1.5)
            cmd["alpha"] = min(cmd["alpha"], a_lim)
        self.steer = float(np.clip(cmd.get("steer", 0.0), -10 * D2R, 10 * D2R))
        if o["qbar"] >= 150.0:
            Fa, M0 = self.fcs.precompute(self._eval_batch, self.act.pos.copy())
            Mo = M0[None, :]
        else:
            F, Mo = self._eval_batch(self.act.pos[None, :])
            Fa = F[0]
        ca, sa = math.cos(o["alpha"]), math.sin(o["alpha"])
        cb, sb = math.cos(o["beta"]), math.sin(o["beta"])
        lift = Fa[0] * sa - Fa[2] * ca
        side = -Fa[0] * ca * sb + Fa[1] * cb - Fa[2] * sa * sb
        drag = -(Fa[0] * ca * cb + Fa[1] * sb + Fa[2] * sa * cb)
        self.last_aero = dict(lift=lift, side=side, drag=drag, F=Fa, M=Mo[0], ld=lift / drag if abs(drag) > 1 else 0.0)
        s = FcsInput(alpha=o["alpha"], beta=o["beta"], mu=o["mu"], gamma=o["gamma"], V=o["V"],
                     qbar=o["qbar"], mach=o["mach"], omega=self.x[10:13].copy(), phi=o["phi"],
                     theta=o["theta"], lift=lift, side=side, g=o["g"], u_act=self.act.pos.copy(),
                     M_now=Mo[0], M_gear=self.last_Mg if self.ctx.thrust is None else self.last_Mg + self.ctx.thrust[1],
                     wow_main=self.gear.wow[1] or self.gear.wow[2],
                     wow_nose=self.gear.wow[0], gear_pos=self.gear.pos)
        self.act.cmd = self.fcs.update(FCS_DT, s, cmd, self._eval_batch)
        # body flap by hand (axis bf MAN): the pilot's position replaces the FCS auto-trim.  The command
        # moves at the actuator's own rate, so the flap stops where it is when the key is let go
        if self.mode == "MANUAL" and self.axis["bf"] == "MAN":
            lo, hi = self.geo.limits["bodyflap"]
            self.bf_man = float(np.clip(self.bf_man + self.manual["bodyflap"] * self.act.rate[CH_BF] * FCS_DT, lo, hi))
            self.act.cmd[CH_BF] = self.bf_man
            self.inc.bf_cmd(True)
        else:
            self.bf_man = float(self.act.pos[CH_BF])
            # a runaway of the auto-trim channel (sim/incidents.py bf_run) has the flap, not the FCS
            bf = self.inc.bf_cmd(False)
            if bf is not None:
                self.act.cmd[CH_BF] = bf

    # ------------------------------------------------------------------ OMS engines, reaction jets
    def _rcs_step(self, dt):
        """Reaction jets as the attitude backup: with no hydraulic system left the surfaces stand still and
        the jets hold the commanded angle of attack and bank as well as their few kN can (sim/systems.py
        RCS_M) - enough to keep the wings level until an APU is back, not to fly an approach.  Returns the
        body moment [N m] or None."""
        s = self.sys
        if (not self.inc.structure or s.systems > 0 or self.status != "FLIGHT" or any(self.gear.wow)
                or self._cmd_last is None):
            s.rcs_on = False
            if self._rcs_ev == 1 and s.systems > 0:
                self._rcs_ev = 0
                self.event("info", f"hydraulics back: reaction jets off ({s.rcs_burnt:.0f} kg of propellant used)")
            return None
        o, w, c = self.obs, self.x[10:13], self._cmd_last
        rate = np.array([np.clip(1.2 * wrap(c["bank"] - o["mu"]), -0.12, 0.12),
                         np.clip(1.0 * (c["alpha"] - o["alpha"]), -0.06, 0.06),
                         np.clip(0.8 * o["beta"], -0.05, 0.05)])
        lim = np.array(RCS_M)
        M = np.clip(np.array([4.0e5, 3.0e6, 3.0e6]) * (rate - w), -lim, lim)
        f = s.rcs_use(dt, float(np.sum(np.abs(M) / lim)))
        if self._rcs_ev == 0 and f > 0.0:
            self._rcs_ev = 1
            self.event("warn", f"no hydraulics: reaction jets holding the attitude - {sum(s.tank.values()):.0f} kg of propellant")
        elif self._rcs_ev == 1 and f <= 0.0:
            self._rcs_ev = 2
            self.event("error", "reaction jets out: propellant exhausted")
        return M * f if f > 0.0 else None

    def _extra_thrust(self, dt):
        """OMS thrust (along the body x axis, gimballed through the CG) and the reaction jets' moment, on top
        of the jet engines' (which _pw_step has just set, or nothing)."""
        T = float(sum(self.sys.oms_thrust))
        M = self._rcs_step(dt)
        if self.pwg is None:
            self.ctx.thrust = None
        if T <= 0.0 and M is None:
            return
        F0, M0 = self.ctx.thrust if self.ctx.thrust is not None else (np.zeros(3), np.zeros(3))
        self.ctx.thrust = (F0 + np.array([T, 0.0, 0.0]), M0 if M is None else M0 + M)

    # ------------------------------------------------------------------ chute
    def _chute(self, dt):
        o = self.obs
        if self.chute_jettisoned:
            self.chute_state = 0.0
            return
        can = self.touchdown is not None and self.status == "ROLLOUT"
        if self.chute_cmd and can and self.chute_t is None and o["gs"] > 30.0 and self.inc.chute_cmd():
            self.chute_t = self.t
            self.event("info", f"drag chute deploy at {o['gs']*KT:.0f} KGS")
        if self.chute_t is not None:
            te = self.t - self.chute_t
            if te < 0.6:
                target = 0.02                       # pilot chute
            elif te < 4.0:
                target = 0.40                       # reefed
            else:
                target = 1.0                        # disreefed
            self.chute_state += (target - self.chute_state) * min(1.0, dt / 0.35)
            if o["gs"] < 30.0 or (self.mode == "MANUAL" and not self.chute_cmd and te > 1.0):
                self.chute_jettisoned = True
                self.chute_state = 0.0
                self.event("info", f"drag chute jettison at {o['gs']*KT:.0f} KGS")

    # ------------------------------------------------------------------ physics step
    def step(self):
        """Advance one macro step DT.  After a crash the plant keeps going (the wreck slides, tumbles
        and comes to rest on its structural contacts); guidance and flight control are off, the
        surfaces stay where they were."""
        crashed = self.status == "CRASHED"
        dt = DT
        # guidance: flown in AUTO; in MANUAL it keeps planning and tracking from wherever the pilot
        # has taken the vehicle and its command is only displayed (flight director, state key "fd")
        self._gd_acc += dt
        if self.mode == "MANUAL" and self.status == "FLIGHT":
            self._t_manual += dt
        if self._gd_acc >= 1.0 / self.guidance.rate_hz - 1e-9:
            self._gd_acc = 0.0
            try:
                if self._pw_flying():
                    self.gcmd = self.pwg.update(self.t, self.snapshot())
                else:
                    self.gcmd = self.guidance.update(self.t, self.snapshot())
            except Exception as e:  # guidance must never crash the plant
                self.event("error", f"guidance error: {e!r}")
        self._fcs_acc += dt
        if self._fcs_acc >= FCS_DT - 1e-9:
            self._fcs_acc = 0.0
            if not crashed:
                self._fcs_step()
        if self.pwg is not None:
            self._pw_step(dt)
        self._extra_thrust(dt)
        self.haz.step(dt)
        self.wind.step(dt, self.obs["V"], self.obs["agl"])
        self.ctx.gust_b = self.wind.gust_body
        self.gear.animate(dt)
        self._chute(dt)
        self.ctx.gear_pos = self.gear.pos
        self.ctx.chute = self.chute_state
        # brakes and nose-wheel steering are hydraulic: half the brakes on one system, none without
        hyd = self.sys.systems
        self.ctx.brakes = self.brakes * min(1.0, hyd / 2.0) * self.sys.brake_factor      # (hot brakes fade)
        # a failed main tyre (sim/incidents.py) pulls toward its side
        self.ctx.steer = (self.steer if hyd > 0 and not self.inc.nws_lost else 0.0) + self.inc.steer_bias
        R = self.obs["R"]
        o = self.obs
        self.gear.upper_on = crashed or abs(o["phi"]) > math.radians(40.0) or abs(o["theta"]) > math.radians(40.0)
        near = self.gear.any_near_ground(self.x[0:3], R, self.terrain.height, margin=6.0) or any(self.gear.wow)
        if near:
            h = dt / SUBSTEPS
            for _ in range(SUBSTEPS):
                self.ctx.ctrl = self.act.step(h).copy()
                res, _, _, _, _, _ = self.body.aero_eval(self.x, self.ctx)
                self.ctx.frozen_aero = (res.F[0], res.M[0])
                self.ctx.gear_active = True
                self.x, Fb, Mb = self.body.rk4(self.x, h, self.ctx)
                self.gear.accumulate(h)
                self.ctx.frozen_aero = None
        else:
            self.ctx.ctrl = self.act.step(dt).copy()
            self.ctx.gear_active = False
            self.gear.wow = [False, False, False]
            self.gear.compress = [0.0, 0.0, 0.0]
            self.gear.struct_contact[:] = False
            self.x, Fb, Mb = self.body.rk4(self.x, dt, self.ctx)
            self.ctx.gear_active = True
        self.last_Fb = Fb
        if near and self.ctx.brakes > 0.0 and self.obs["gs"] > 0.5:
            # heat into the wheel brakes: their friction force times the speed (sim/systems.py BRAKE_REF)
            g = self.gear
            fb = sum(g.load[k] * min(self.ctx.brakes * g.wheels[k].mu_brake, ANTISKID * g.mu[k]) for k in (1, 2) if g.wow[k])
            self.sys.brake_energy(fb * self.obs["gs"] * dt)
        # consumables: the hydraulic demand is how hard the surfaces were moved in this step
        moved = np.abs(self.act.pos - self._act_prev) / (self._act_rate0 * dt)
        self._act_prev = self.act.pos.copy()
        self.sys.step(dt, 3.0 * float(moved.mean()), agl=float(self.obs["agl"]), gear_down=bool(self.gear.cmd_down),
                      p_amb=float(atmosphere(self.x[2])[1]), airborne=self.status == "FLIGHT" and not any(self.gear.wow))
        self._apply_systems()
        for level, text in self.sys.drain_events():
            self.event(level, text)
        if near:
            _, self.last_Mg = self.gear.forces(self.x[0:3], self.x[3:6], quat_to_R(self.x[6:10]),
                                               self.x[10:13], self.terrain.height, self.brakes,
                                               self.steer + self.inc.steer_bias)
        else:
            self.last_Mg = np.zeros(3)
        if self.status == "STOPPED" and self.brakes >= 0.5:
            # parked on the brakes: no horizontal creep / yaw drift (the gear springs still settle)
            self.x[3:5] = 0.0
            self.x[12] = 0.0
        self.t += dt
        if not np.all(np.isfinite(self.x)):
            self.event("warn", "state became non-finite - resetting")
            self.reset()
            return
        self.obs = self.observe()
        self._status_logic()
        self._env_acc += dt
        if self._env_acc >= ENV_DT - 1e-9:
            self._envelope_step(self._env_acc)
            self._env_acc = 0.0
        self.inc.step(dt)       # airframe health and incidents (sim/incidents.py)

    def _envelope_step(self, dt):
        """Overspeed / stall monitor (sim/envelope.py) on the current state and surface positions."""
        if self.status == "CRASHED":
            return
        o = self.obs
        on_ground = any(self.gear.wow) or self.status in ("ROLLOUT", "STOPPED")
        lift = (self.last_aero or {}).get("lift", self.geo.mass * o["g"])
        for level, text in self.envelope.update(self.t, dt, o, self.x[10:13], self.act.pos, self.gear.pos,
                                                on_ground, lift):
            self.event(level, text)

    def _status_logic(self):
        if self.status == "CRASHED":
            return
        o = self.obs
        wow = self.gear.wow
        vz = self.x[5]
        if self.status == "TAKEOFF":
            self._pw_takeoff_logic(o)
        if self.status == "FLIGHT":
            if wow[1] or wow[2]:
                end, d_thr, cross = self._landing_frame(o)
                on_rwy = self.terrain.on_runway(self.x[0], self.x[1])
                self.touchdown = dict(t=self.t, sink=-vz, gs=o["gs"], along=o["along"], cross=o["cross"],
                                      rwy=end, past_thr=d_thr, cross_rwy=cross, on_runway=bool(on_rwy),
                                      pitch=o["theta"] * R2D, tas=o["V"], eas=o["eas"], bank=o["phi"] * R2D,
                                      mode=self.mode, cg=self.sys.cg_state(), hyd=self.sys.systems,
                                      mass=self.sys.mass, heavy=bool(self.sys.mass - self.sys.jet > MAX_LANDING),
                                      # the tower had this runway closed (a hold in force)
                                      closed=self.inc.hold_until is not None)
                self._manual_share = self._t_manual / max(self.t, 1e-6)
                txt = (f"main gear touchdown: sink {-vz:.2f} m/s ({-vz/0.3048:.1f} ft/s), "
                       f"{o['gs']*KT:.0f} KGS, pitch {o['theta']*R2D:.1f} deg, "
                       + (f"{d_thr:.0f} m past RWY{end} threshold, {cross:+.1f} m off centreline"
                          if on_rwy else "OFF RUNWAY"))
                if -vz > ASSIST[self.difficulty]["collapse"]:
                    self._crash(f"gear collapse: sink rate {-vz:.1f} m/s", gear_failed=True)
                    return
                self.event("warn" if (-vz > 3.0 or not on_rwy) else "info", txt)
                self.status = "ROLLOUT"
                self._landing_update()
            elif wow[0]:
                self._crash("nose gear first contact")
                return
        if self.gear.struct_contact.any() and self._structure_logic():
            return
        if self.status in ("ROLLOUT", "STOPPED"):
            self._hydro_logic(o)
        if self.status == "ROLLOUT":
            # a bounce: the main gear back on the runway after more than 0.2 s in the air
            if wow[1] or wow[2]:
                if self._air_since is not None and self.t - self._air_since > 0.2:
                    self.bounces += 1
                    self._landing_update()
                self._air_since = None
            elif self._air_since is None:
                self._air_since = self.t
            if wow[0] and not self.nose_td_reported:
                self.nose_td_reported = True
                self.event("info", f"nose gear touchdown at {o['gs']*KT:.0f} KGS")
            if o["gs"] < 0.3 and all(wow):
                self.status = "STOPPED"
                end, d, cross = self._landing_frame(o, self.touchdown.get("rwy") if self.touchdown else None)
                self.stop_info = dict(rwy=end, past_thr=d, cross_rwy=cross, t=self.t, brake=float(self.sys.brake_heat),
                                      on_runway=bool(self.terrain.on_runway(self.x[0], self.x[1])))
                if self.sys.brake_heat >= BRAKE_FUSE:
                    self.inc.damage(5.0, "brake overheat", {"gear_l": 1.0, "gear_r": 1.0})
                    self.event("error", f"wheel fuse plugs melted: main tyres deflated (brake heat {self.sys.brake_heat * 100:.0f}%)")
                self._landing_update()
                self.event("info", f"wheels stop: {d:.0f} m from RWY{end} threshold, {cross:+.1f} m off centreline")

    def _hydro_logic(self, o):
        """Report the main gear hydroplaning (most of the load on the water wedge) and its end."""
        g = self.gear
        hp = max(g.hydro[1] if g.wow[1] else 0.0, g.hydro[2] if g.wow[2] else 0.0)
        if not self.hydro_on and hp > 0.5:
            self.hydro_on = True
            mu = min(g.mu[1], g.mu[2])
            self.event("warn", f"hydroplaning: main gear at {o['gs'] * KT:.0f} KGS on {g.water * 1000:.1f} mm of water - "
                               f"tyre friction {mu:.2f} (dry {0.85:.2f}), braking and steering lost")
        elif self.hydro_on and hp < 0.2:
            self.hydro_on = False
            self.event("info", f"hydroplaning over at {o['gs'] * KT:.0f} KGS - tyre friction "
                               f"{min(g.mu[1], g.mu[2]):.2f}")

    def _structure_logic(self):
        """Structural ground contact: a scrape (sparks, damage) or the end of the flight.  Returns True
        after a crash.

        Rigid structure (body-flap / tail, nozzles, belly) is judged by the impact speed as before;
        a wing tip by what the contact did to it (gear.py: the outer wing bends, crushes above its
        crush strength and is ground away while sliding): a scraped or crumpled tip is damage the
        vehicle rolls out with, the end comes when the outer wing is destroyed (crush + wear deeper
        than the tip box) or the vehicle rolls over onto it.  A hard tip impact does not break the
        wing by itself: it crushes the tip (gear.py), which counts toward the destroyed depth."""
        g = self.gear
        hit = np.flatnonzero(g.struct_contact)
        names = [g.struct_names[i] for i in hit]
        regions = sorted({g.struct_region[i] for i in hit})
        sink = {}                                   # impact (vertical) speed per region
        for i in hit:
            r = g.struct_region[i]
            sink[r] = max(sink.get(r, 0.0), -float(g._c_v[i, 2]))
        rigid = max((v for r, v in sink.items() if not r.startswith("wing")), default=None)
        if not g.locked or "nose" in regions or (rigid is not None and rigid > 3.0):
            self._crash("ground impact: " + ", ".join(names) + f" (sink {g.struct_sink:.1f} m/s)")
            return True
        for r in regions:
            if r.startswith("wing"):
                d = g.damage_depth(r)
                side = "left" if r == "wing_l" else "right"
                if d > WING_DESTROYED:
                    self._crash(f"{side} wing destroyed: tip crushed / ground away {d:.2f} m")
                    return True
        if abs(self.obs["phi"]) > math.radians(50.0):
            self._crash(f"rolled over onto the wing (bank {self.obs['phi'] * R2D:.0f} deg)")
            return True
        # report each scrape once per contact episode (re-armed after 1.5 s clear of the ground)
        for r in regions:
            if self.t - self.scrape_last.get(r, -1e9) > 1.5:
                gs = self.obs["gs"] * KT
                if r.startswith("wing"):
                    self.event("warn", f"{'left' if r == 'wing_l' else 'right'} wing tip scrape at {gs:.0f} KGS "
                                       f"(sink {sink[r]:.1f} m/s)")
                else:
                    self.event("warn", f"tail scrape: {r} at {gs:.0f} KGS (sink {sink[r]:.1f} m/s)")
            self.scrape_last[r] = self.t
            if r not in self.scrape_regions:
                self.scrape_regions.add(r)
                self._landing_update()
            d = g.damage_depth(r)
            if d - self.damage_reported.get(r, 0.0) >= (0.05 if r not in self.damage_reported else 0.25):
                self.damage_reported[r] = d
                what = {"wing_l": "left wing tip", "wing_r": "right wing tip", "tail": "body flap",
                        "upper": "upper fuselage", "fin": "vertical tail",
                        "nozzle": "engine nozzle", "belly": "belly"}.get(r, r)
                self.event("warn", f"structural damage: {what} crushed / worn {d * 100:.0f} cm")
        return False

    def _landing_frame(self, o, end=None):
        """Runway end in use (by ground track unless given), distance past its threshold and
        cross-track offset (positive right of the landing direction)."""
        hfwd = self.rw["heading_deg"]
        if end is None:
            d = abs((o["track"] - hfwd + 180.0) % 360.0 - 180.0)
            end = self.end_fwd if d <= 90.0 else self.end_rev
        L2 = self.terrain.rwy_half_len
        if end == self.end_fwd:
            return end, o["along"] + L2, o["cross"]
        return end, L2 - o["along"], -o["cross"]

    def _crash(self, why, gear_failed=False):
        """End of the flight.  The state is NOT frozen: the physics continues with the flight control
        off (surfaces held where they are, no brakes / steering); a collapsed gear carries no load."""
        self.status = "CRASHED"
        self.act.cmd = self.act.pos.copy()
        self.brakes = 0.0
        self.steer = 0.0
        if gear_failed:
            self.gear.pos = 0.0
            self.gear.cmd_down = False
        self.envelope.reset()
        self.crash_why = why
        self._landing_update()
        self.event("error", "CRASH - " + why)

    def _apply_systems(self):
        """Mass, CG offset and surface rates from the consumables (sim/systems.py).  With the nominal
        load and three hydraulic systems these are exactly the geometry's values."""
        s = self.sys
        self.body.m = s.mass
        if s.nominal:
            self.ctx.cg_off = None
        else:
            dx, dy = s.cg
            self.ctx.cg_off = np.array([dx, dy, 0.0])
        # per-channel factor: an actuator damaged by an incident (all ones otherwise)
        self.act.rate = self._act_rate0 * s.rate_factor * self.inc.rate_mult

    # ------------------------------------------------------------------ powered flight (jet ferry)
    # A what-if modelled on BTS-002: the orbiter takes off from a runway on four turbojets
    # (sim/engines.py), climbs and cruises to the landing site on the powered guidance
    # (sim/gnc/powered.py), and when the present state lets the nominal unpowered approach fit the energy
    # band the engines are cut and the existing guidance takes over from there (_pw_handover) - HAC,
    # approach, landing and scoring are the unpowered flight's own code.  Nothing here runs in an
    # unpowered flight (self.pwg is None).
    PW_CHECK_DT = 2.0           # s between reachability checks near the site
    PW_CHECK_R = 45000.0        # m from the landing threshold inside which they run
    PW_BAND = (0.25, 0.85)      # energy-band window that counts as "fits with margin"
    PW_FORCE_D = 15000.0        # m: inbound and still no fit this close - too high: cut anyway, too low: go around

    def _pw_flying(self):
        """The powered guidance is in charge (take-off to the engine cut)."""
        return self.pwg is not None and not self.pw_glide

    def _guidance_idle(self):
        """Park the unpowered guidance until the hand-over: no plan of the previous flight in flight."""
        gd = self.guidance
        if hasattr(gd, "planner") and hasattr(gd.planner, "cancel"):
            gd.planner.cancel()
        if hasattr(gd, "episode"):
            gd.episode += 1                 # a plan still being computed for the old flight is dropped
        if hasattr(gd, "_reset_state"):
            gd._reset_state()
        if hasattr(gd, "pop_messages"):
            gd.pop_messages()

    def _pw_airports(self):
        """Departure airports of this site (shared/sites.json "airports"), {} when not available."""
        try:
            from .geometry import ROOT, load_json
            import os
            sites = load_json(os.path.join(ROOT, "shared", "sites.json"))
            for s in sites.get("sites", []):
                if s.get("id") == self.field:
                    return {a["id"]: a for a in s.get("airports", [])}
        except Exception:
            pass
        return {}

    def _pw_project(self, lat, lon):
        """WGS84 -> world E / N: azimuthal equidistant on the local Gaussian sphere, as worldgen builds
        the terrain (worldgen/realsite.py)."""
        g = self.geo.world["geo"]
        lat0, lon0 = float(g["lat"]), float(g["lon"])
        a, e2 = 6378137.0, 0.00669437999014
        s2 = math.sin(math.radians(lat0)) ** 2
        R = math.sqrt(a * (1 - e2) / (1 - e2 * s2) ** 1.5 * a / math.sqrt(1 - e2 * s2))
        p0, p, dl = math.radians(lat0), math.radians(lat), math.radians(lon - lon0)
        c = math.acos(max(-1.0, min(1.0, math.sin(p0) * math.sin(p) + math.cos(p0) * math.cos(p) * math.cos(dl))))
        k = c / math.sin(c) if c > 1e-9 else 1.0
        return (R * k * math.cos(p) * math.sin(dl),
                R * k * (math.cos(p0) * math.sin(p) - math.sin(p0) * math.cos(p) * math.cos(dl)))

    def _pw_grid_heading(self, lat, lon, hdg_true):
        """True heading at (lat, lon) -> heading on the world's grid (grid north = true north only at the
        origin): project a point 1 km along the great circle."""
        p, l, th, dl = math.radians(lat), math.radians(lon), math.radians(hdg_true), 1000.0 / 6371000.0
        p2 = math.asin(math.sin(p) * math.cos(dl) + math.cos(p) * math.sin(dl) * math.cos(th))
        l2 = l + math.atan2(math.sin(th) * math.sin(dl) * math.cos(p), math.cos(dl) - math.sin(p) * math.sin(p2))
        e0, n0 = self._pw_project(lat, lon)
        e1, n1 = self._pw_project(math.degrees(p2), math.degrees(l2))
        return math.degrees(math.atan2(e1 - e0, n1 - n0)) % 360.0

    def _pw_route_terrain(self, pts, half_w=3000.0):
        """Highest terrain within half_w of the polyline pts [(E, N), ...]."""
        top = -1e9
        for (e0, n0), (e1, n1) in zip(pts[:-1], pts[1:]):
            L = math.hypot(e1 - e0, n1 - n0)
            m = max(int(L / 1000.0), 1)
            ux, uy = ((e1 - e0) / L, (n1 - n0) / L) if L > 1.0 else (0.0, 1.0)
            for i in range(m + 1):
                f = i / m
                for off in (-half_w, 0.0, half_w):
                    top = max(top, float(self.terrain.height(e0 + (e1 - e0) * f + uy * off, n0 + (n1 - n0) * f - ux * off)))
        return top

    def _pw_init(self, spec: dict) -> InitialState:
        """Start state of a powered flight (see _pw_plan); the destination runway end is pinned for the
        flight and the setup goes to _pw_reset() with the reset."""
        setup, init = self._pw_plan(spec, self.rwy_only)
        self.rwy_only = setup["dest_end"]
        self._pending_pw = setup
        return init

    def _pw_plan(self, spec: dict, only=None):
        """Setup and start state of a powered flight: at rest at the start of the take-off runway, gear
        down, brakes set, engines at idle.  spec: {"airport": id from sites.json | "local" (the site's own
        runway), or "dep": {name, lat, lon, heading_deg, length, width, elev, ends}; "end": take-off
        runway end (default: into the wind, else toward the destination); "fuel": kg of jet fuel;
        "cruise_alt": m MSL}.  only: destination runway end (None: into the wind).  No side effects
        (the route preview of the start dialog uses it too).  "longhaul": a leg of a long-haul route
        (_lh_plan)."""
        from .gnc.powered import GATE_D
        from .systems import JET_CAP
        if spec.get("longhaul"):
            return self._lh_plan(spec, only)
        rw = self.geo.world["runway"]
        dep = spec.get("dep")
        aid = spec.get("airport", "local" if dep is None else None)
        if dep is None and aid not in (None, "local"):
            dep = self._pw_airports().get(str(aid))
            if dep is None:
                self.event("warn", f"powered: unknown airport {aid!r} - taking off from the site's own runway")
                aid = "local"
        if aid == "local" or dep is None:
            c = np.array(rw["center_en"], float)
            hd = float(rw["heading_deg"])
            ends = [str(e) for e in rw["ends"]]
            L, W, elev = float(rw["length"]), float(rw["width"]), float(rw["elevation"])
            name, aid, local = self.geo.world.get("field", {}).get("name_zh") or "本场", "local", True
        else:
            c = np.array(self._pw_project(float(dep["lat"]), float(dep["lon"])))
            hd = self._pw_grid_heading(float(dep["lat"]), float(dep["lon"]), float(dep["heading_deg"]))
            ends = [str(e) for e in dep.get("ends", ["A", "B"])]
            L, W, elev = float(dep["length"]), float(dep["width"]), float(dep["elev"])
            name, aid, local = dep.get("name_zh") or dep.get("name") or aid or "airport", dep.get("id", aid), False
        dest, wv = self._pw_dest(c, only)
        # take-off direction: the end asked for, else into the wind, else toward the destination's gate
        d1 = np.array([math.sin(math.radians(hd)), math.cos(math.radians(hd))])     # direction of ends[1]
        want = spec.get("end")
        if want in ends:
            d = d1 if want == ends[1] else -d1
        else:
            head = float(wv @ d1)
            if abs(head) > 1.5:
                d = d1 if head > 0 else -d1
            else:
                # (a long-haul departure: toward its exit point)
                gate = dest.thr - GATE_D * dest.d if spec.get("_toward") is None else np.asarray(spec["_toward"], float)
                d = d1 if float((gate - c) @ d1) >= 0.0 else -d1
        end = ends[1] if float(d @ d1) > 0 else ends[0]
        start = c - d * (0.5 * L - 60.0)
        # cruise altitude: 5 km above the destination - from 4.2 km the straight-in glide only fits the
        # shortened (low-energy) approach, from 5 km the nominal one ~20 km out - raised to clear the
        # terrain along the route (departure -> gate -> threshold, 3 km either side) by 1200 m, and kept
        # below the ceiling (full power just holds 260 KEAS at ~6.8 km with ~105 t)
        gate = dest.thr - GATE_D * dest.d
        top = self._pw_route_terrain([tuple(c + d * 3000.0), tuple(gate), tuple(dest.thr)])
        cruise = float(spec.get("cruise_alt") or max(float(dest.elev) + 5000.0, top + 1200.0))
        cruise = float(min(cruise, 6800.0))
        # expected fuel for the route (climb at ~8 m/s and ~8.2 kg/s, cruise at ~180 m/s and ~6 kg/s, to a cut
        # ~20 km out); the flight time adds the roll and ~5 min of glide, approach and rollout
        route = float(np.linalg.norm(gate - start)) + 14000.0
        t_climb = max(cruise - elev, 0.0) / 8.0
        d_climb = t_climb * 140.0
        t_cruise = max(route - d_climb, 0.0) / 180.0
        est_fuel = 120.0 + 8.2 * t_climb + 6.0 * t_cruise
        est = {"fuel": est_fuel, "eta": 60.0 + t_climb + t_cruise + 300.0, "route": route, "climb_s": t_climb}
        # fuel: the tank is filled (a climb to 5 km takes 6-8 t already, and there must be fuel for a second
        # try) unless the runway is too short for the take-off weight - then only as much as leaves 15 % of
        # it spare.  Roll: 2645 m at sea level with 108 t (measured), with the weight squared and sigma^-1.7
        # (true airspeed squared and the thrust lapse)
        sig = float(atmosphere(elev)[2] / RHO0)
        m_max = 108000.0 * math.sqrt(L / 1.15 * sig ** 1.7 / ROLL_SL)
        fuel = float(spec.get("fuel", min(JET_CAP, max(m_max - self.geo.mass, 0.0))))
        setup = dict(id=aid, name=name, local=local, c=c, d=d, half=0.5 * L, width=W, elev=elev,
                                end=end, start=start, dest_end=dest.name, dest_thr=dest.thr.copy(),
                                dest_d=dest.d.copy(), dest_elev=float(dest.elev), cruise=cruise, fuel=fuel,
                                terrain_top=top, est=est)
        psi = math.atan2(d[0], d[1])
        R = euler_ned_to_R(psi, 0.0, 0.0)
        de, bf = self.tables.trim_surfaces(9.0, 0.3, 0.0, 1.0)
        return setup, InitialState(pos=np.array([start[0], start[1], elev + 4.9]), vel=np.zeros(3), quat=R_to_quat(R),
                            omega=np.zeros(3), alpha_deg=0.0, de_deg=0.0, bf_deg=float(bf), gear_down=True,
                            desc=f"powered: take-off from {aid} RWY{end} (heading {math.degrees(psi) % 360:.0f}), "
                                 f"destination RWY{dest.name}, cruise {cruise:.0f} m, jet fuel {fuel:.0f} kg")

    def _pw_dest(self, c, only=None):
        """Destination runway end of a powered flight from (E, N) c: the pinned one, else the one with the
        headwind (ties: the one whose gate is nearer c, so a calm day does not send the flight round the
        far side of the site).  Returns it and the wind vector."""
        from .gnc.powered import GATE_D
        dends = self._spawn_ends
        wv = np.array([math.sin(math.radians(self.wind.dir_from)), math.cos(math.radians(self.wind.dir_from))]) * self.wind.speed
        if only in dends:
            return dends[only], wv

        def score(e):
            head = float(wv @ e.d)                          # wind blowing from ahead (+)
            gate = e.thr - GATE_D * e.d
            return (round(head / 2.0) if abs(head) > 1.5 else 0, -math.hypot(*(gate - c)))
        return max(dends.values(), key=score), wv

    # ------------------------------------------------------------------ long-haul routes (sim/longhaul.py)
    LH_THR0 = 0.88              # throttle of the leg-2 start (what holds 260 KEAS level at 5.7-6.8 km, measured)

    def _lh_plan(self, spec: dict, only=None):
        """Setup and start state of a leg of a long-haul route.  spec["longhaul"]: the route id (leg 1) or
        {"route": id, "leg": 1 | 2, "carry": what leg 1 handed over (leg 2: "cruise" from
        longhaul.cruise(), "leg1" notes)}.  Leg 1 is a jet ferry from this site's own runway whose
        destination is the exit point near the edge of the map (the guidance's "depart" mode: a pseudo
        runway end whose gate is the exit point); leg 2 starts in the air at the entry point of this
        site's map, at the cruise altitude and speed, engines running, and flies the jet ferry's approach."""
        from . import longhaul as LH
        from .gnc.powered import CRUISE_KEAS, GATE_D
        lh = spec["longhaul"]
        lh = {"route": lh} if isinstance(lh, str) else dict(lh)
        rid = str(lh.get("route"))
        r = LH.routes().get(rid)
        if r is None:
            raise ValueError(f"unknown long-haul route {rid!r}")
        leg = 2 if int(lh.get("leg", 1)) == 2 else 1
        want = r["from"] if leg == 1 else r["to"]
        if self.field != want:
            raise ValueError(f"leg {leg} of route {rid} is flown at {want}, this simulator is at {self.field}")
        pl = LH.plan(rid)
        rc = np.array(self.geo.world["runway"].get("center_en", [0.0, 0.0]), float)
        info = {"route": rid, "leg": leg, "name": pl["name_zh"], "from": r["from"], "to": r["to"],
                "from_zh": pl["from_zh"], "to_zh": pl["to_zh"], "dist": pl["dist"]}
        if leg == 1:
            ex = rc + np.array(pl["exit_en"], float)
            sub = {"airport": "local", "end": spec.get("end"), "_toward": ex}
            if "fuel" in spec:
                sub["fuel"] = spec["fuel"]
            setup, init = self._pw_plan(sub, only)
            du = (ex - rc) / np.linalg.norm(ex - rc)
            run = float(np.linalg.norm(ex - setup["start"]))
            t1 = 60.0 + run / 150.0
            setup.update(mode="depart", cruise=LH.CRUISE_ALT, exit=ex, exit_d=du,
                         est={"fuel": 120.0 + 8.2 * t1, "eta": t1, "route": run, "climb_s": t1},
                         lh=dict(info, exit=[float(ex[0]), float(ex[1])], course=pl["course"]))
            init.desc = (f"long haul {rid} leg 1: take-off from RWY{setup['end']}, climb out on course "
                         f"{pl['course']:.0f} to the exit point {LH.EXIT_R / 1000:.0f} km out")
            return setup, init
        # leg 2: the cruise that leg 1 handed over, else the nominal one
        carry = lh.get("carry") or {}
        cr = carry.get("cruise") or pl["cruise"]
        entry = rc + np.array(cr["entry_en"], float)
        dest, wv = self._pw_dest(entry, only)
        gate = dest.thr - GATE_D * dest.d
        top = self._pw_route_terrain([tuple(entry), tuple(gate), tuple(dest.thr)])
        cruise = float(min(max(float(dest.elev) + 5000.0, top + 1200.0), 6800.0))
        keas = CRUISE_KEAS if cruise < 5500.0 else 260.0
        fuel = float(min(cr.get("fuel_out", LH.JET_CAP), LH.JET_CAP))
        u = (rc - entry) / max(float(np.linalg.norm(rc - entry)), 1.0)        # inbound, toward the runway
        hdg = math.degrees(math.atan2(u[0], u[1])) % 360.0
        init, _ = custom_spawn(self.tables, self.terrain, self.geo.mass + fuel, self.geo.S, float(entry[0]),
                               float(entry[1]), cruise, heading_deg=hdg, speed=keas, speed_unit="keas",
                               gamma_deg=0.0, wind_fn=self.wind.steady, gear_down=False,
                               rwy_center=(float(rc[0]), float(rc[1])))
        init.desc = (f"long haul {rid} leg 2: {np.linalg.norm(entry - rc) / 1000:.0f} km out on course {hdg:.0f}, "
                     f"{cruise:.0f} m, {keas:.0f} KEAS, jet fuel {fuel:.0f} kg, destination RWY{dest.name}")
        route = float(np.linalg.norm(gate - entry)) + 14000.0
        setup = dict(id=rid, name=pl["from_zh"], local=False, c=entry, d=u, half=0.0, width=0.0,
                     elev=float(dest.elev), end="", start=entry, dest_end=dest.name, dest_thr=dest.thr.copy(),
                     dest_d=dest.d.copy(), dest_elev=float(dest.elev), cruise=cruise, fuel=fuel, terrain_top=top,
                     est={"fuel": 6.0 * route / 180.0, "eta": route / 180.0 + 300.0, "route": route, "climb_s": 0.0},
                     mode="arrive", airborne=True, thr0=self.LH_THR0,
                     lh=dict(info, cruise=cr, leg1=carry.get("leg1") or {}, state=carry.get("state")))
        return setup, init

    def _lh_check_exit(self, o):
        """Leg 1 of a long-haul route: out at the exit radius (high enough, or at the edge of the map at
        any height) - the leg is over: the cruise is computed from here and the simulation holds (the
        client shows the crossing and loads the destination site)."""
        from . import longhaul as LH
        lh = self.pw.get("lh")
        if not lh or lh["leg"] != 1 or self.lh_exit is not None or self.status != "FLIGHT":
            return
        rc = np.array(self.geo.world["runway"].get("center_en", [0.0, 0.0]), float)
        rel = self.x[0:2] - rc
        d = float(np.linalg.norm(rel))
        if not ((d >= LH.EXIT_R and o["agl"] >= LH.EXIT_MIN_AGL) or d >= LH.EXIT_R_MAX):
            return
        ss = LH.sites()
        ll = LH.en_to_ll(ss[self.field], float(rel[0]), float(rel[1]))
        cr = LH.cruise(ss[self.field], ss[lh["to"]], ll, float(self.x[2]), self.sys.jet)
        rec = self.pw_rec
        lof = rec["lof"]
        self.lh_exit = {
            "t": self.t, "dist": d, "alt": float(self.x[2]), "keas": o["eas"] * KT, "fuel": self.sys.jet,
            "cruise": {**cr, "refuels": [{"f": round(x["f"], 4), "took": round(x["took"])} for x in cr["refuels"]]},
            "leg1": {"t": round(self.t), "dep_end": self.pw["end"], "roll": None if lof is None else round(lof["dist"]),
                     "lof_keas": None if lof is None else round(lof["keas"]), "fuel_used": round(rec["fuel0"] - self.sys.jet),
                     "manual": round(self._t_manual / max(self.t, 1e-6), 3)},
            # the vehicle as it leaves: what the crossing (the client's, ui/longhaul.js) starts from
            "state": {"tanks": {k: round(v, 1) for k, v in self.sys.tank.items()},
                      "apu": [round(v, 2) for v in self.sys.apu_fuel],
                      "parts": {k: round(v, 1) for k, v in self.inc.parts.items()},
                      "eng_failed": [bool(v) for v in self.eng.failed], "mass": round(self.sys.mass, 0)}}
        self.paused = True
        self.event("info", f"long haul: leg 1 complete {d / 1000:.0f} km out at {self.x[2]:.0f} m - cruise "
                           f"{cr['dist'] / 1000:.0f} km, {cr['time'] / 3600:.1f} h, {cr['n_refuel']} refuellings")

    def _lh_apply(self, st: dict):
        """Leg 2 of a long-haul route: the vehicle as the crossing left it (ui/longhaul.js: its events and the
        pilot's choices) - propellant, APU fuel, the airframe's parts, engines failed or shut down."""
        from .systems import APU_CAP, TANKS
        s, inc, e = self.sys, self.inc, self.eng
        for k, v in (st.get("tanks") or {}).items():
            if k in s.tank:
                s.tank[k] = float(np.clip(float(v), 0.0, TANKS[k]["cap"]))
        apu = st.get("apu")
        if isinstance(apu, (list, tuple)):
            for i, v in enumerate(apu[:3]):
                s.apu_fuel[i] = float(np.clip(float(v), 0.0, APU_CAP))
                s._dead[i] = s.apu_fuel[i] <= 0.0
        for k, v in (st.get("parts") or {}).items():
            if k in inc.parts and float(v) < inc.parts[k]:
                inc.parts[k] = float(np.clip(float(v), 30.0, 100.0))
                inc.part_cause[k] = "the crossing"
                inc._dirty = True
        for i, bad in enumerate((st.get("eng_failed") or [])[:len(e.run)]):
            if bad:
                e.fail(i)
                e.n[i] = 0.0
                self.event("warn", f"engine {i + 1} failed earlier on this route")
        if e.failed.any():
            # (one engine is gone already: this leg does not take a second one, sim/incidents.py ENGINE_LOSS)
            for k in ENGINE_LOSS:
                inc.plan.pop(k, None)
        # (an engine only shut down out there is running again: the crew relit it for the arrival - on two engines
        # the vehicle does not hold its height, and the hand-over is no place to find that out)
        for i, cold in enumerate((st.get("eng_cold") or [])[:len(e.run)]):
            if cold and not e.failed[i]:
                self.event("info", f"engine {i + 1} relit for the arrival (shut down in the crossing)")
        # the weather at the destination as the crossing left it: the storm or the front it said, or - where the
        # pilot waited it out or outran it - none at all
        if st.get("wx") in ("storm", "front") and inc.level != "off":
            inc.wx_kind = st["wx"]
            inc.plan["wx"] = 45.0
        elif any(isinstance(l, dict) and l.get("id") == "dest_wx" for l in (st.get("log") or [])):
            inc.plan.pop("wx", None)
        s._heavy = s.mass - s.jet > MAX_LANDING

    def _pw_summary(self, setup):
        """What the start dialog shows about a powered route."""
        from .gnc.powered import GATE_D
        from .systems import JET_CAP
        e = setup["est"]
        sig = atmosphere(setup["elev"])[2] / RHO0
        m = self.geo.mass + setup["fuel"]
        # take-off roll: ~2.65 km at sea level with 108 t (measured), with the weight squared, the true
        # airspeed squared (1 / sigma) and the thrust lapse (sigma^0.7)
        roll = ROLL_SL * (m / 108000.0) ** 2 / sig ** 1.7
        return {"dep": setup["id"], "name": setup["name"], "end": setup["end"], "dest": setup["dest_end"],
                "cruise": setup["cruise"], "terrain_top": setup["terrain_top"], "route": e["route"], "eta": e["eta"],
                "fuel": setup["fuel"], "fuel_est": e["fuel"], "cap": JET_CAP, "mass": m, "roll": roll,
                "length": 2.0 * setup["half"], "elev": setup["elev"], "local": setup["local"],
                "start": [float(setup["start"][0]), float(setup["start"][1])],
                "gate": [float(v) for v in (setup["dest_thr"] - GATE_D * setup["dest_d"])]}

    def _pw_reset(self, setup):
        """Engines, jet fuel, take-off strip and guidance for the new flight (setup from _pw_init), or
        everything off (None: an unpowered flight)."""
        from .gnc.powered import PoweredGuidance
        self.pw_glide = False
        self.pw = setup
        self.terrain.extra = []
        self.ctx.thrust = None
        if setup is None:
            self.pwg = None
            self.eng.reset(False)
            return
        self.eng.reset(True)
        self.sys.set_jet(setup["fuel"])
        self.lh_exit = None                 # long haul: where leg 1 ended (_lh_check_exit)
        if not setup["local"] and not setup.get("airborne"):
            # the departure runway is exactly level at its elevation (the heightmap is flattened there
            # too, but it is sampled at 100 m)
            self.terrain.add_strip(setup["c"], setup["d"], setup["half"] + 60.0, 0.5 * setup["width"] + 15.0,
                                   setup["elev"])
        mode = setup.get("mode", "ferry")
        if mode == "depart":
            # long haul leg 1: a pseudo runway end whose gate is the exit point
            from .gnc.powered import GATE_D
            dest = dict(end="EXIT", thr=setup["exit"] + GATE_D * setup["exit_d"], d=setup["exit_d"], elev=0.0)
        else:
            dest = dict(end=setup["dest_end"], thr=setup["dest_thr"], d=setup["dest_d"], elev=setup["dest_elev"])
        self.pwg = PoweredGuidance(self, dict(c=setup["c"], d=setup["d"], half=setup["half"], elev=setup["elev"],
                                              start=setup["start"]),
                                   dest, setup["cruise"], mode=mode, thr0=setup.get("thr0", 0.75))
        air = bool(setup.get("airborne"))
        self.park = not air                 # parking brake: released by itself at take-off power
        self.thr_cmd = float(setup.get("thr0", 0.0)) if air else 0.0
        if air:
            # long haul leg 2: the engines at the cruise setting already
            from .engines import IDLE
            self.eng.n[:] = IDLE + (1.0 - IDLE) * self.thr_cmd
        self.pw_cut = None                  # the hand-over: where, why, energy band
        self.pw_ready = False               # cut annunciated
        self.pw_rto = False
        self._pw_t_check = -1e9
        self._pw_job = None
        self._pw_dbl = -1e9
        self.pw_rec = dict(fuel0=self.sys.jet, roll_t=None, roll_p=None, lof=None, vs_max=0.0, agl_min=1e9,
                           alt_max=0.0, cruise=[], fuel_cut=None)

    def _pw_commands(self, cmd):
        """Powered-flight parts of the FCS command: take-off mode, parking brake, throttle."""
        g = self.gcmd
        if self.status == "TAKEOFF":
            cmd["takeoff"] = True
            if self.mode == "MANUAL" and self.axis["pitch"] != "AUTO":
                # the stick commands a pitch rate on the runway (the rotation); released: hold the attitude
                p = self.manual["pitch"]
                cmd["pitch_rate"] = p * 3.0 * D2R if abs(p) > 0.05 else None
        if self.park:
            self.brakes = max(self.brakes, 1.0)
        auto = self.mode == "AUTO" or self.axis["thr"] == "AUTO"
        if self.pw_glide:
            # after the hand-over the autothrottle holds idle (in AUTO the engines are off anyway)
            want = 0.0 if auto else self.manual["throttle"]
        else:
            want = (g.throttle if g.throttle is not None else 0.0) if auto else self.manual["throttle"]
        if auto:
            self.manual["throttle"] = float(want)          # bumpless hand-back to the lever
        self.thr_cmd = float(np.clip(want, 0.0, 1.0))

    def _pw_step(self, dt):
        o = self.obs
        if self.status == "CRASHED":
            self.eng.cut()
        thr = getattr(self, "thr_cmd", 0.0)
        burnt = self.eng.step(dt, thr, o["rho"], o["mach"], self.sys.jet_usable)      # (what the feed reaches)
        self.sys.burn_jet(burnt)
        self.ctx.thrust = (self.eng.F.copy(), self.eng.M.copy()) if self.eng.n.any() else None
        for level, text in self.eng.drain_events():
            self.event(level, text)
        # parking brake off at take-off power (the pilot's lever or the autothrottle)
        if self.park and self.eng.running >= 3 and self.eng.spooled() > 0.9 and thr > 0.85:
            self.park = False
            self.event("info", "brakes released: take-off power")
        if self.status == "STOPPED" and self.eng.running:
            self.eng.cut()
            self.event("info", "engines shut down after the landing")
        rec = self.pw_rec
        if self.status == "FLIGHT" and not any(self.gear.wow):
            rec["vs_max"] = max(rec["vs_max"], float(self.x[5]))
            rec["alt_max"] = max(rec["alt_max"], float(self.x[2]))
            if self._pw_flying() and self.pwg.phase in ("ENROUTE", "ORBIT", "INBOUND"):
                rec["agl_min"] = min(rec["agl_min"], float(o["agl"]))
                if self.pwg.phase == "INBOUND" or abs(self.x[2] - self.pwg.cruise_alt) < 150.0:
                    if len(rec["cruise"]) < 20000:
                        rec["cruise"].append((o["eas"] * KT, self.eng.thr, self.eng.total, self.eng.flow * 3600.0,
                                              float(self.x[2])))
        if not self._pw_flying():
            return
        # all engines out in the air (fuel, failures, the pilot's cut): the glide starts now, reachable or not
        airborne = self.status == "FLIGHT"
        if airborne and self.eng.running == 0:
            self._pw_handover("engines out" if self.sys.jet > 0.0 else "fuel exhausted")
            return
        if airborne and self.pw.get("mode") == "depart":
            self._lh_check_exit(o)              # long haul leg 1: no cut point, the leg ends at the exit
            return
        if airborne and self.t - self._pw_t_check >= (self.PW_CHECK_DT if self.gctx.options.get("planner") != "external" else 4.0):
            self._pw_t_check = self.t
            self._pw_check_cut()
        if self._pw_job is not None and self._pw_job.done():
            res, self._pw_job = self._pw_job.result(), None
            self._pw_cut_decide(res)

    def _pw_assess(self, pos, vel):
        """Energy-band reachability of the present state (Simulator.assess_spawn on a private planning
        model, so a worker thread does not share one with the main loop)."""
        pm = getattr(self, "_pw_pm", None)
        if pm is None:
            pm = self._pw_pm = PlanningModel(self.tables, self.geo.mass, self.geo.S,
                                             ground_elev=self.rw["elevation"])
        agl = pos[2] - self.terrain.height(pos[0], pos[1])
        v_air = vel - self.wind.steady(agl)
        V = float(np.linalg.norm(v_air))
        x3 = np.array([pos[0], pos[1], pos[2], V, math.asin(max(-1.0, min(1.0, v_air[2] / max(V, 1e-3)))),
                       math.atan2(v_air[0], v_air[1])])
        pm.set_wind(self.wind.speed, self.wind.dir_from)
        try:
            cand, ok, note = select_plan(pm, x3, self._ends(self.pw["dest_end"]), ApproachConfig())
        except Exception as ex:
            return {"ok": False, "note": repr(ex)}
        return {"ok": bool(ok), "band": float(cand.band_pos), "level": int(cand.level), "relaxed": bool(cand.relaxed),
                "loops": int(cand.path.loops), "side": int(cand.side), "pos": pos, "note": note}

    def _pw_check_cut(self):
        """Near the site at cruise: is the nominal unpowered approach reachable from here?  The estimate
        costs 40-120 ms, so it runs every PW_CHECK_DT s and only within PW_CHECK_R of the threshold -
        synchronously in a headless (sync planner) run, in a worker thread when the simulator runs in
        real time, so the physics loop is not stalled."""
        g = self.pwg
        # (held by the tower: no cut - the flight circles at the gate under power)
        if self.pw_ready or g.hold or g.phase not in ("ENROUTE", "ORBIT", "INBOUND") or self._pw_job is not None:
            return
        d = g.dist_thr(self.snapshot())
        if d > self.PW_CHECK_R:
            return
        pos, vel = self.x[0:3].copy(), self.x[3:6].copy()
        if self.gctx.options.get("planner") == "async":
            if self._pw_pool is None:
                from concurrent.futures import ThreadPoolExecutor
                self._pw_pool = ThreadPoolExecutor(max_workers=1)
            self._pw_job = self._pw_pool.submit(self._pw_assess, pos, vel)
        else:
            self._pw_cut_decide(self._pw_assess(pos, vel))

    def _pw_cut_decide(self, a):
        if self.pw_ready or not self._pw_flying() or self.status != "FLIGHT" or self.pwg.hold:
            return
        g = self.pwg
        lo, hi = self.PW_BAND
        # with an engine out or at the ceiling the nominal approach may be out of reach for good: then a
        # shortened (low-energy) approach is taken as well, and the vehicle comes closer before giving up
        degraded = self.eng.running < 4 or g.ceiling
        lvl = 2 if degraded else 0
        fits = a.get("ok") and a.get("level", 9) <= lvl and not a.get("relaxed") and lo <= a.get("band", -1.0) <= hi
        d = g.dist_thr(self.snapshot())
        if fits:
            self._pw_handover("cut point", band=a.get("band"))
        elif g.phase == "INBOUND" and d < (9000.0 if degraded else self.PW_FORCE_D):
            # inbound this close and still no fit: too high - cut anyway, the glide guidance has the
            # speedbrake and S-turns for it; too low - power is still there: back to the gate, higher
            band = a.get("band", float("nan"))
            if a.get("ok") and band > hi:
                self._pw_handover("cut point passed (energy high)", band=band)
            else:
                g.go_around(f"energy band {band:.2f} at {d / 1000:.0f} km", climb=0.0 if band > hi else 800.0)

    def _pw_handover(self, why, band=None):
        """Engine cut point / engine-out: the unpowered guidance takes over from the present state.  AUTO
        cuts the engines; a pilot is told to (MANUAL keeps whatever thrust the lever sets - a powered
        landing is allowed, unguided; the autothrottle goes to idle)."""
        o = self.obs
        self.pw_glide = True
        self.pw_ready = True
        d = self.pwg.dist_thr(self.snapshot())
        if self.pw.get("mode") == "depart":
            # long haul leg 1 (engines lost on the climb-out): the glide goes back to this site's runway
            d = float(np.linalg.norm(self.x[0:2] - self._spawn_ends[self.pw["dest_end"]].thr))
        self.pw_cut = {"t": self.t, "why": why, "band": band, "dist": d, "alt": float(self.x[2]),
                       "keas": o["eas"] * KT, "fuel": self.sys.jet, "pos": [float(self.x[0]), float(self.x[1])]}
        self.pw_rec["fuel_cut"] = self.sys.jet
        if self.mode == "AUTO" and self.eng.running:
            self.eng.cut()
        self.event("warn" if band is None else "info",
                   f"engine cut / glide hand-over ({why}): {d / 1000:.1f} km from RWY{self.pw['dest_end']}, "
                   f"{self.x[2]:.0f} m, {o['eas'] * KT:.0f} KEAS" + ("" if band is None else f", energy band {band:.2f}"))
        self.guidance.only = self.rwy_only
        self.guidance.reset(self.snapshot())
        self._gd_acc = 1e9
        if self.mode == "MANUAL":
            # the pilot's integrators continue from the vehicle (no jump of the commanded alpha / bank)
            self.man_alpha, self.man_mu = o["alpha"], o["mu"]

    def _pw_command(self, msg):
        """Pilot's engine controls: throttle (0..1, the lever; used while the throttle channel is MAN),
        cut (all engines off; in the take-off roll that is the rejected take-off)."""
        if msg.get("throttle") is not None:
            self.manual["throttle"] = float(np.clip(float(msg["throttle"]), 0.0, 1.0))
        # one engine: shut down (a fire) / relit in the air (a flame-out)
        if msg.get("stop") is not None:
            i = int(msg["stop"])
            if self.eng.shutdown(i):
                self.event("warn", f"engine {i + 1} shut down by the pilot")
        if msg.get("start") is not None:
            i = int(msg["start"])
            why = self.eng.relight(i, self.obs["eas"] * KT, self.sys.jet_usable)
            self.event("info" if why is None else "warn", f"engine {i + 1} relit" if why is None else f"engine {i + 1} relight failed: {why}")
        if msg.get("cut"):
            if self.eng.cut():
                self.event("warn", "engines cut by the pilot")
                if self.status == "TAKEOFF":
                    self.pwg._reject("engines cut by the pilot")

    def _pw_takeoff_logic(self, o):
        """Take-off roll bookkeeping, lift-off (TAKEOFF -> FLIGHT once 10 m up), a rejected take-off."""
        rec = self.pw_rec
        wow = self.gear.wow
        if rec["roll_t"] is None and o["gs"] > 0.5:
            rec["roll_t"], rec["roll_p"] = self.t, self.x[0:2].copy()
        if rec["lof"] is None and not any(wow) and rec["roll_p"] is not None:
            rec["lof"] = {"t": self.t, "keas": o["eas"] * KT, "dist": float(np.linalg.norm(self.x[0:2] - rec["roll_p"])),
                          "theta": o["theta"] * R2D}
            self.event("info", f"lift-off at {o['eas'] * KT:.0f} KEAS after {rec['lof']['dist']:.0f} m "
                               f"({self.t - rec['roll_t']:.0f} s)")
        if rec["lof"] is not None and any(wow) and o["agl_gear"] < 1.0:
            rec["lof"] = None                         # settled back onto the runway: not airborne yet
        if not any(wow) and o["agl_gear"] > 10.0:
            self.status = "FLIGHT"
            return
        # stopped on the runway after a roll: a rejected take-off (the flight can be restarted with R)
        if not self.pw_rto and rec["roll_t"] is not None and o["gs"] < 0.3 and all(wow) \
                and self.t - rec["roll_t"] > 5.0 and (getattr(self, "thr_cmd", 0.0) < 0.3 or self.eng.running == 0):
            self.pw_rto = True
            end, d, cross = self._dep_frame()
            self.event("warn", f"rejected take-off: stopped {d:.0f} m from the RWY{end} threshold")

    def _dep_frame(self):
        p = self.pw
        thr = p["c"] - p["d"] * p["half"]
        v = self.x[0:2] - thr
        return p["end"], float(v @ p["d"]), float(v @ np.array([p["d"][1], -p["d"][0]]))

    def _pw_telemetry(self):
        p, g, e = self.pw, self.pwg, self.eng
        rec = self.pw_rec
        cr = rec["cruise"]
        return {"eng": e.telemetry(), "fuel": self.sys.jet, "cap": self.sys.jet_cap, "lever": self.manual.get("throttle", 0.0),
                "cmd": getattr(self, "thr_cmd", 0.0), "park": bool(self.park), "phase": g.phase,
                "glide": bool(self.pw_glide), "cut": self.pw_cut, "rto": bool(self.pw_rto),
                "rto_why": g.rto_why, "tel": g.tel, "cruise_alt": g.cruise_alt, "dest": p["dest_end"],
                "dep": {"id": p["id"], "name": p["name"], "end": p["end"], "c": [float(p["c"][0]), float(p["c"][1])],
                        "d": [float(p["d"][0]), float(p["d"][1])], "half": p["half"], "half_w": 0.5 * p["width"],
                        "elev": p["elev"], "local": p["local"]},
                "lof": rec["lof"], "used": rec["fuel0"] - self.sys.jet,
                "keas_cruise": (float(np.mean([c[0] for c in cr[-300:]])) if cr else None),
                "lh": self._lh_telemetry()}

    def _lh_telemetry(self):
        """Long haul: the route, the leg, and where leg 1 ended (with the cruise from there) once it has."""
        lh = self.pw.get("lh")
        if not lh:
            return None
        out = {k: lh[k] for k in ("route", "leg", "name", "from", "to", "from_zh", "to_zh", "dist")}
        if lh["leg"] == 1:
            out["exit"] = lh["exit"]
            out["done"] = self.lh_exit
        return out

    def _pw_notes(self):
        """Powered-flight notes of the landing report (they do not enter the score)."""
        rec = self.pw_rec
        lof = rec["lof"]
        return {"dep": self.pw["name"], "dep_end": self.pw["end"], "local": self.pw["local"],
                "roll": None if lof is None else round(lof["dist"]), "lof_keas": None if lof is None else round(lof["keas"]),
                "fuel_used": round(rec["fuel0"] - (rec["fuel_cut"] if rec["fuel_cut"] is not None else self.sys.jet)),
                "fuel_left": round(self.sys.jet), "cut": self.pw_cut, "rto": bool(self.pw_rto),
                "lh": self._lh_notes()}

    def _lh_notes(self):
        """Long haul (leg 2's landing report): the whole route - leg 1, the cruise, this leg."""
        lh = self.pw.get("lh")
        if not lh or lh["leg"] != 2:
            return None
        cr = lh.get("cruise") or {}
        return {"route": lh["route"], "name": lh["name"], "dist": round(lh["dist"]), "leg1": lh.get("leg1") or {},
                "cruise_dist": round(cr.get("dist", 0.0)), "cruise_time": round(cr.get("time", 0.0)),
                "refuels": int(cr.get("n_refuel", 0)), "took": round(cr.get("took", 0.0)),
                "cruise_burn": round(cr.get("burn", 0.0)),
                # the crossing's events and what the pilot chose (ui/longhaul.js)
                "events": list(((lh.get("state") or {}).get("log") or []))[:8]}

    def _landing_update(self):
        """Rebuild the landing report (touchdown, bounces, scrapes, stop, crash) for the clients."""
        td = self.touchdown
        share = self._manual_share if td is not None else self._t_manual / max(self.t, 1e-6)
        self.landing = landing_report(td, self.stop_info, self.crash_why, self.scrape_regions, self.bounces,
                                      td["mode"] if td is not None else self.mode, share,
                                      hull=self.inc.hull, incidents=self.inc.ids(), difficulty=self.difficulty)
        if self.pwg is not None:
            self.landing["powered"] = self._pw_notes()
        if self.alt is not None:
            self.landing["alt"] = {"id": self.alt["id"], "name": self.alt["name"]}
        # propellant: burnt in the OMS engines and the reaction jets, dumped, leaked [kg]
        self.landing["prop"] = {"oms": round(self.sys.oms_burnt), "rcs": round(self.sys.rcs_burnt),
                                "dumped": round(self.sys.dumped), "leaked": round(self.sys.leaked),
                                "left": round(sum(self.sys.tank.values()))}
        # the airframe part by part, and what burnt
        self.landing["parts"] = {k: round(v, 1) for k, v in self.inc.parts.items()}
        self.landing["fires"] = list(self.inc.fire_seen)

    def advance(self, sim_dt, max_wall=0.25):
        """Advance by sim_dt seconds (fixed DT steps, remainder carried)."""
        self._acc = getattr(self, "_acc", 0.0) + sim_dt
        t0 = time.perf_counter()
        n = 0
        while self._acc >= DT - 1e-12:
            self.step()
            self._acc -= DT
            n += 1
            if time.perf_counter() - t0 > max_wall:
                self._acc = 0.0           # cannot keep up: drop the backlog
                break
        return n

    # ------------------------------------------------------------------ telemetry
    def _display_air(self, o):
        """Air-data / inertial quantities as the displays show them.  Angles derived from a
        near-zero velocity are meaningless (alpha / bank flip through +-180 deg, the ground track
        follows millimetre-per-second creep), so like a real air-data system the vane angles are
        flagged invalid below ~50 KTAS on the ground and held at the last valid value, airspeeds
        come from the steady wind only, and the track / flight-path angle fall back to the heading /
        0 when the vehicle is (almost) not moving over the ground."""
        on_ground = any(self.gear.wow) or self.status in ("ROLLOUT", "STOPPED")
        la = self.last_aero or {}
        air_ok = not (on_ground and o["V"] < 25.0)
        if air_ok or getattr(self, "_air_hold", None) is None:
            self._air_hold = {"alpha": o["alpha"] * R2D if air_ok else o["theta"] * R2D,
                              "beta": o["beta"] * R2D if air_ok else 0.0,
                              "bank": o["mu"] * R2D if air_ok else o["phi"] * R2D,
                              "gamma_air": o["gamma"] * R2D if air_ok else 0.0,
                              "ld": la.get("ld", 0.0) if air_ok else 0.0}
        d = dict(self._air_hold, air_valid=bool(air_ok))
        x = self.x
        if air_ok:
            V, eas, qbar, mach = o["V"], o["eas"], o["qbar"], o["mach"]
        else:
            V = float(np.linalg.norm(x[3:6] - self.ctx.wind_w))      # steady wind only (no gusts)
            eas, qbar, mach = V * math.sqrt(o["rho"] / RHO0), 0.5 * o["rho"] * V * V, V / o["a"]
        d.update(tas=V, eas=eas, keas=eas * KT, qbar=qbar, mach=mach)
        moving = not on_ground or o["gs"] > 1.5
        d["track"] = o["track"] if moving else (o["psi"] * R2D) % 360.0
        d["gamma"] = o["gamma_i"] * R2D if moving else 0.0
        d["gs"] = o["gs"] if (not on_ground or o["gs"] > 0.3) else 0.0
        d["vs"] = x[5] if not (self.status == "STOPPED") else 0.0
        return d

    def state_message(self, seq=0):
        o = self.obs
        x = self.x
        R = o["R"]
        Fb = self.last_Fb
        n = Fb / (self.sys.mass * 9.80665)
        s = self.act.pos * R2D
        sb = self.act.pos[CH_SB]
        la = self.last_aero or {}
        # thresholds in the runway frame: the heading_deg end lands from the -along side
        thr_fwd = np.array([-self.terrain.rwy_half_len, 0.0])
        thr_rev = np.array([self.terrain.rwy_half_len, 0.0])
        rw = np.array([o["along"], o["cross"]])
        cmd_alpha = self.gcmd.alpha_deg if self.mode == "AUTO" else self.man_alpha * R2D
        cmd_bank = self.gcmd.bank_deg if self.mode == "AUTO" else self.man_mu * R2D
        cmd_sb = self.fcs.cmd[CH_SB] * R2D
        da = self._display_air(o)
        # flight director: what the guidance asks for right now (flown in AUTO, displayed in MANUAL)
        g = self.gcmd
        fd_alpha = g.alpha_deg
        fd_stick = self._fd_stick(o, g)
        if not any(self.gear.wow):
            fd_alpha = min(fd_alpha, float(self._spawn_pm.alpha_max(o["mach"])) + 1.5)
        msg = {
            "type": "state", "field": self.field, "t": self.t, "seq": seq, "episode": int(self.episode), "paused": self.paused,
            "time_scale": self.time_scale,
            "mode": self.mode, "status": self.status, "guidance": self.guidance.name + (f":{self.gcmd.info}" if self.gcmd.info else ""),
            "pos": x[0:3].tolist(), "vel": x[3:6].tolist(), "quat": x[6:10].tolist(), "omega": x[10:13].tolist(),
            "air": {
                "alpha": da["alpha"], "beta": da["beta"], "mach": da["mach"], "tas": da["tas"],
                "eas": da["eas"], "keas": da["keas"], "qbar": da["qbar"], "rho": o["rho"],
                "nz": -n[2], "ny": n[1], "nx": n[0], "gamma": da["gamma"], "gamma_air": da["gamma_air"],
                "track": da["track"], "bank": da["bank"], "phi": o["phi"] * R2D, "theta": o["theta"] * R2D,
                "psi": (o["psi"] * R2D) % 360.0, "alt": x[2], "agl": o["agl"], "agl_gear": o["agl_gear"],
                "vs": da["vs"], "gs": da["gs"], "ld": da["ld"], "air_valid": da["air_valid"], "wind": o["wind"].tolist(),
                "p": x[10] * R2D, "q": x[11] * R2D, "r": x[12] * R2D,
            },
            "surf": {"elevon_li": s[CH_LI], "elevon_lo": s[CH_LO], "elevon_ri": s[CH_RI], "elevon_ro": s[CH_RO],
                     "bodyflap": s[CH_BF], "rudder": s[CH_RUD], "speedbrake": sb * R2D},
            "surf_cmd": {k: float(v) for k, v in zip(CTRL_NAMES, self.fcs.cmd * R2D)},
            "hinge": self.last_hinge,
            "cmd": {"alpha": cmd_alpha, "bank": cmd_bank, "speedbrake": cmd_sb,
                    "p": self.fcs.omega_cmd[0] * R2D, "q": self.fcs.omega_cmd[1] * R2D, "r": self.fcs.omega_cmd[2] * R2D},
            "gear": {"pos": self.gear.pos, "down_cmd": bool(self.gear.cmd_down), "wow": [bool(w) for w in self.gear.wow],
                     "compress": [float(c) for c in self.gear.compress], "load": [float(v) for v in self.gear.load],
                     # available tyre friction and the share of the load on the water (hydroplaning)
                     "mu": [float(v) for v in self.gear.mu], "hydro": [float(v) for v in self.gear.hydro]},
            # structural ground contacts since the previous state message (sparks / dust on the display)
            "scrape": self.gear.drain_scrape(),
            "chute": self.chute_state, "chute_jettisoned": self.chute_jettisoned, "brakes": self.brakes,
            "steer": self.steer * R2D,
            # along / cross are measured in the heading_deg direction (ends[1]); dist_thr is keyed by end name
            "rwy": {"along": o["along"], "cross": o["cross"],
                    "dist_thr": {self.end_fwd: float(np.linalg.norm(rw - thr_fwd)),
                                 self.end_rev: float(np.linalg.norm(rw - thr_rev))}},
            "gnc": self._gnc_telemetry(),
            "fd": {"alpha": fd_alpha, "bank": g.bank_deg, "speedbrake": g.speedbrake_deg, "gear": bool(g.gear_down),
                   # path law: the pitch stick (-1..1) that turns the path as fast as the guidance's alpha would
                   "stick": fd_stick,
                   "chute": bool(g.chute), "brakes": float(g.brakes), "steer": g.steer_deg},
            "landing": self.landing,
            "sys": self._sys_telemetry(s),
            # the tower: a hold in force, a closed runway, the weather it announced, its last messages; and
            # the runway the flight was diverted to (None: the site's own)
            "atc": self.inc.tower(), "alt": self.alt,
            # weather cells, wind shear, traffic around the flight (sim/hazards.py; None: nothing out there)
            "haz": self.haz.telemetry(),
            # airframe health and this flight's incidents (sim/incidents.py)
            "inc": self.inc.telemetry(),
            # per-channel autopilot switches (consulted in MANUAL only) and the hand-set body flap [deg]
            "axis": dict(self.axis), "bf_man": self.bf_man * R2D,
            # the manual control law in force (ASSIST law) and, with the path law, its commanded flight-path
            # angle [deg] and the protection that is acting (ground | speed | alpha)
            "law": ASSIST[self.difficulty if self.assist and not self.inc.law_lost else "real"]["law"],
            "path": {"gamma": self.man_gamma * R2D, "on": bool(self._path_on and self.mode == "MANUAL"),
                     "prot": self.prot if self.mode == "MANUAL" else None},
            # how far the glide still goes (None on the ground and under power)
            "reach": self._reach(o),
            # envelope warnings (sim/envelope.py): overspeed, stall, stall margin, low-speed band
            "warn": self.envelope.out,
            "env": {"wind": self.wind.speed, "dir": self.wind.dir_from, "turb": self.wind.intensity,
                    "draft": self.wind.vertical(o["agl"]), "storm": self.wind._st, "auto": self.wind.auto,
                    "water_mm": self.gear.water * 1000.0},
        }
        if self.pwg is not None:
            # powered flight: engines, jet fuel, the powered guidance's phase / targets and the hand-over
            msg["pw"] = self._pw_telemetry()
            msg["fd"]["throttle"] = g.throttle
            msg["fd"]["pitch_rate"] = g.pitch_rate_dps
            if self._pw_flying():
                msg["gnc"] = None          # the unpowered guidance has not started yet: no plan to show
        return msg

    def _sys_telemetry(self, surf):
        """Consumables, with the pitch trim the load asks for: mean elevon and body flap against their travel
        (a heavy nose trims the elevons up and the flap up, a heavy tail the other way, to the stops)."""
        out = self.sys.telemetry()
        lim = self.geo.limits
        out["trim"] = {"elevon": float(np.mean(surf[[CH_LI, CH_LO, CH_RI, CH_RO]])), "bodyflap": float(surf[CH_BF]),
                       "el_lim": [lim["elevon"][0] * R2D, lim["elevon"][1] * R2D],
                       "bf_lim": [lim["bodyflap"][0] * R2D, lim["bodyflap"][1] * R2D]}
        return out

    # ------------------------------------------------------------------ the tower: another runway, another airport
    def _home_runway(self):
        """Back to the site's own runway (every new flight starts there)."""
        if self.rw is not self.geo.world["runway"]:
            self._set_runway(None)
        self.alt = None

    def _set_runway(self, rw=None):
        """The landing runway: the site's own (None) or another strip of its map (a dict like
        world["runway"]).  Terrain frame, planning models, runway ends and the guidance follow; the caller
        resets the guidance."""
        home = self.geo.world["runway"]
        rw = home if rw is None else rw
        self.rw = rw
        self.terrain.set_runway(None if rw is home else rw)
        world = self.geo.world if rw is home else {**self.geo.world, "runway": rw}
        self.gctx.world = world
        self.end_fwd, self.end_rev = str(rw["ends"][1]), str(rw["ends"][0])
        self._spawn_pm = PlanningModel(self.tables, self.geo.mass, self.geo.S, ground_elev=rw["elevation"])
        self._pw_pm = None
        self._spawn_ends = runway_ends(world)
        if hasattr(self.guidance, "retarget"):
            self.guidance.retarget(world, home=rw is home)

    def _alt_rw(self, ap):
        """A runway dict (like world["runway"]) for an airport of shared/sites.json."""
        c = self._pw_project(float(ap["lat"]), float(ap["lon"]))
        hd = self._pw_grid_heading(float(ap["lat"]), float(ap["lon"]), float(ap["heading_deg"]))
        return {"name": str(ap["id"]).upper(), "center_en": [float(c[0]), float(c[1])], "elevation": float(ap["elev"]),
                "heading_deg": float(hd), "length": float(ap["length"]), "width": float(ap["width"]), "overrun": 150.0,
                "shoulder": 7.5, "ends": [str(e) for e in ap.get("ends", ["A", "B"])]}

    def landing_end(self):
        """The runway end the flight is going to (None: not decided yet)."""
        if self.pwg is not None and not self.pw_glide:
            return self._spawn_ends.get(self.pw.get("dest_end"))
        r = getattr(self.guidance, "rwy", None)
        if r is not None:
            return self._spawn_ends.get(r.name)
        return self._spawn_ends.get(self.rwy_only)

    def _assess_ends(self, ends, pm):
        """The approach the present state allows to one of ``ends`` (the guidance's own estimate), or None."""
        pos, vel = self.x[0:3], self.x[3:6]
        agl = pos[2] - self.terrain.height(pos[0], pos[1])
        v_air = vel - self.wind.steady(agl)
        V = float(np.linalg.norm(v_air))
        x3 = np.array([pos[0], pos[1], pos[2], V, math.asin(max(-1.0, min(1.0, v_air[2] / max(V, 1e-3)))),
                       math.atan2(v_air[0], v_air[1])])
        pm.set_wind(self.wind.speed, self.wind.dir_from)
        try:
            cand, ok, _ = select_plan(pm, x3, ends, ApproachConfig())
        except Exception:
            return None
        return cand if ok else None

    def tower_runway(self):
        """The tower changes the landing direction to the other end of the runway in use - if the flight can
        still make it: under power always (it goes back out to the new gate) unless already close in, in a
        glide when the nominal approach to that end fits the energy band from here.  Returns the new end's
        name, or None when nothing was changed."""
        if self.status != "FLIGHT" or any(self.gear.wow):
            return None
        cur = self.landing_end()
        if cur is None:
            return None
        other = next((e for n, e in self._spawn_ends.items() if n != cur.name), None)
        if other is None:
            return None
        if self.pwg is not None and not self.pw_glide:
            if self.pw.get("mode") == "depart" or (self.pwg.phase == "INBOUND" and self.pwg.dist_thr(self.snapshot()) < 22000.0):
                return None
            self.rwy_only = other.name
            self.pw.update(dest_end=other.name, dest_thr=other.thr.copy(), dest_d=other.d.copy(), dest_elev=float(other.elev))
            self.pwg.retarget(dict(end=other.name, thr=other.thr, d=other.d, elev=other.elev))
            return other.name
        if self.obs["agl"] < 3500.0:
            return None
        c = self._assess_ends({other.name: other}, self._spawn_pm)
        if c is None or c.level != 0 or c.relaxed or not 0.15 <= c.band_pos <= 0.9:
            return None
        self.rwy_only = other.name
        self.guidance.only = other.name
        self.guidance.reset(self.snapshot())
        self._gd_acc = 1e9
        return other.name

    def divert(self, aid=None):
        """The tower sends the flight to another airport of this map (shared/sites.json "airports"; aid: that
        one, else the best).  Under power: the nearest the fuel reaches - the powered guidance goes to its
        gate, and the glide from the cut lands there.  In a glide: the one whose nominal approach fits the
        energy band best from here.  The landing, its judging and the score then refer to that runway.
        Returns {id, name, end, dist} or None when no airport can be reached (nothing is changed)."""
        from .gnc.powered import GATE_D
        if self.status != "FLIGHT" or any(self.gear.wow) or self.alt is not None:
            return None
        powered = self.pwg is not None and not self.pw_glide
        if powered and self.pw.get("mode") == "depart":
            return None
        if not powered and self.obs["agl"] < 3500.0:
            return None
        pos = self.x[0:2].copy()
        best = None
        for ap in self._pw_airports().values():
            if aid is not None and ap.get("id") != aid:
                continue
            rw = self._alt_rw(ap)
            dist = float(np.linalg.norm(np.array(rw["center_en"]) - pos))
            if powered:
                # to its gate and in at the cruise flow, and a reserve
                if self.sys.jet < 6.0 * (dist + 40000.0) / 180.0 + 1500.0:
                    continue
                score = dist
            else:
                pm = PlanningModel(self.tables, self.geo.mass, self.geo.S, ground_elev=rw["elevation"])
                c = self._assess_ends(runway_ends({**self.geo.world, "runway": rw}), pm)
                if c is None or c.level != 0 or c.relaxed or not 0.2 <= c.band_pos <= 0.85:
                    continue
                score = abs(c.band_pos - 0.5)
            if best is None or score < best[0]:
                best = (score, ap, rw, dist)
        if best is None:
            return None
        _, ap, rw, dist = best
        self._set_runway(rw)
        self.alt = {"id": ap["id"], "name": ap.get("name_zh") or ap.get("name") or ap["id"], "center": list(rw["center_en"]),
                    "heading": rw["heading_deg"], "length": rw["length"], "width": rw["width"], "elev": rw["elevation"],
                    "ends": list(rw["ends"])}
        if powered:
            dest, _ = self._pw_dest(pos, None)
            gate = dest.thr - GATE_D * dest.d
            top = self._pw_route_terrain([tuple(pos), tuple(gate), tuple(dest.thr)])
            cruise = float(min(max(float(dest.elev) + 5000.0, top + 1200.0), 6800.0))
            self.rwy_only = dest.name
            self.pw.update(dest_end=dest.name, dest_thr=dest.thr.copy(), dest_d=dest.d.copy(), dest_elev=float(dest.elev))
            self.pwg.retarget(dict(end=dest.name, thr=dest.thr, d=dest.d, elev=dest.elev), cruise)
            end = dest.name
        else:
            self.rwy_only = None
            self.guidance.reset(self.snapshot())
            self._gd_acc = 1e9
            end = "/".join(rw["ends"])
        self.event("warn", f"diverting to {ap['id']} ({dist / 1000.0:.0f} km): runway {end}, {rw['length']:.0f} x {rw['width']:.0f} m, "
                           f"elevation {rw['elevation']:.0f} m")
        return {"id": ap["id"], "name": self.alt["name"], "end": end, "dist": dist}

    def _reach(self, o):
        """Glide range for the map: "r" is the still-air ground distance [m] straight ahead to the runway's
        elevation, flown at the best lift-to-drag ratio with the flare's energy kept back (the estimate of the
        guidance's own best-range mode, guidance_scpmpc._maxrange_aim), "turn" the turn radius [m] at 40 deg
        of bank - every radian turned costs about that much of the range."""
        if any(self.gear.wow) or self._pw_flying() or self.status in ("CRASHED", "STOPPED"):
            return None
        pm, mach = self._spawn_pm, o["mach"]
        ldb = float(pm.ld_best(mach))
        ld = 0.9 * (ldb if mach < 0.9 else 0.5 * (ldb + float(pm.ld_best(0.6))))
        eh = float(self.x[2]) - self.terrain.rwy_elev + o["V"] ** 2 / (2.0 * o["g"])
        return {"r": float(max(eh - 600.0, 0.0) * ld), "turn": float(o["V"] ** 2 / (o["g"] * math.tan(40.0 * D2R)))}

    def _gnc_telemetry(self):
        f = getattr(self.guidance, "telemetry", None)
        try:
            return (f() or {}).get("gnc") if f else None
        except Exception:
            return None

    def aero_message(self):
        o = self.obs
        r = self.aero.evaluate(o["v_air"], self.x[10:13], o["rho"], o["a"], o["mu_visc"], o["agl"], o["R"][2, :],
                               self.act.pos, gear_pos=self.gear.pos, chute=self.chute_state, detail=True)
        self.last_detail = r
        self.last_hinge = r.hinge
        rd = lambda a, n=3: [round(float(v), n) for v in a]
        return {"type": "aero", "t": self.t, "f": r.elem_f.tolist(), "comp": r.comp, "coef": r.coef,
                "xcp": r.xcp, "lift": r.lift, "drag": r.drag, "side": r.side,
                "mach": r.mach, "qbar": r.qbar,
                # flow visualisation (web/js/world/airflow.js): strip circulations + the flow they sit in
                "flow": {"gam": rd(r.gam, 2), "fst": rd(r.fst), "va": rd(o["v_air"]), "w": rd(self.x[10:13], 4),
                         "up": rd(o["R"][2, :], 4), "h": round(float(o["agl"]), 2), "mach": round(float(r.mach), 3),
                         "cn": rd(r.cn_parts.ravel(), 4), "qr": rd(r.qr), "eq": rd(r.etaq), "as": rd(r.a_s)}}

    def hello_message(self):
        return {"type": "hello", "version": 1, "field": self.field, "geometry": self.geo.raw, "world": self.geo.world,
                "elements": self.geo.elements, "flow_geo": self.geo.flow, "controls": CTRL_NAMES,
                "guidance": {"active": self.guidance.name, "available": sorted(REGISTRY.keys())}}

    # ------------------------------------------------------------------ messages
    def handle(self, msg):
        t = msg.get("type")
        if t == "control":
            self.set_control(msg)
        elif t == "systems":
            # APU switches, propellant dumps, crossfeed (same episode stamp as the stick messages)
            ep = msg.get("ep")
            if ep is None or int(ep) == int(self.episode):
                self.sys.command(msg)
        elif t == "axis":
            ep = msg.get("ep")
            if ep is None or int(ep) == int(self.episode):
                self.set_axis(msg)
        elif t == "engines":
            # throttle lever, engine cut (powered flights; same episode stamp as the stick messages)
            ep = msg.get("ep")
            if (ep is None or int(ep) == int(self.episode)) and self.pwg is not None:
                self._pw_command(msg)
        elif t == "incident":
            # debug: trigger a named incident now (only in a flight with incidents, or marked debug)
            if self.inc.level != "off" or msg.get("debug"):
                self.inc.force(msg.get("force"))
        elif t == "mode":
            self.set_mode(msg.get("mode", "AUTO"))
        elif t == "sim":
            a = msg.get("action")
            if a == "reset":
                seed = msg.get("seed")
                self._home_runway()                          # (the start states below are laid out for it)
                self.haz.reset()                             # (... in the mean wind, not in the last flight's microburst)
                self._pending_sys = msg.get("systems")     # consumables start state (default: nominal)
                self._pending_inc = msg.get("incidents")   # airframe health / incidents (default: none)
                self._pending_axis = msg.get("axis")       # per-channel autopilot (default: AXIS_DEFAULT)
                # destination runway: a runway end name pins that end for the whole flight; anything else
                # ("wind", absent) leaves the choice to the guidance as before
                rwy = str(msg.get("rwy"))
                self.rwy_only = rwy if rwy in self._spawn_ends else None
                self.difficulty = msg.get("difficulty") if msg.get("difficulty") in ASSIST else "real"
                self.assist = msg.get("assist") is not False
                self.inc.damage_scale = ASSIST[self.difficulty]["damage"]
                if isinstance(msg.get("powered"), dict):
                    # jet ferry: at rest on a departure runway, engines at idle (sim/engines.py)
                    self.reset(init=self._pw_init(msg["powered"]))
                elif msg.get("scenario") == "final":
                    # short-final demo (the rwy end, else ends[1]): on the A/L reference profile 1 km before the threshold
                    # (end of the pull-up, ~260 KEAS); exercises the transition onto the inner glide
                    # slope, final flare, touchdown, derotation, chute and rollout
                    self.reset(init=self._final_init(-1000.0, V=135.0, rwy=msg.get("rwy")))
                elif msg.get("scenario") == "approach":
                    # straight-in from the autoland interface: on the outer glide slope 3000 m above
                    # the runway (~9.7 km before the threshold), 290 KEAS, gear up - the whole
                    # approach-and-land segment (OGS, pull-up, inner glide slope, flare, rollout)
                    self.reset(init=self._final_init(ApproachConfig().x_ali, rwy=msg.get("rwy")))
                elif msg.get("scenario") == "custom":
                    init, warn = self._custom_init(msg.get("spawn") or {})
                    a = self.assess_spawn(init)
                    self.reset(init=init)
                    for w in warn:
                        self.event("warn", f"custom spawn: {w}")
                    self.event("info" if a.get("reachable") else "warn", f"custom spawn {a['summary']}")
                else:
                    self.reset(seed=int(seed) if seed is not None else None)
                if msg.get("mode") is not None:
                    self.set_mode(msg["mode"])        # start the new flight in this control mode
            elif a == "spawn_check":
                # reachability preview of a spawn spec, without moving the vehicle
                rwy = str(msg.get("rwy"))
                only = rwy if rwy in self._spawn_ends else ""      # "": both ends, whatever the flight has pinned
                init, warn = self._custom_init(msg.get("spawn") or {}, only=only)
                r = self.assess_spawn(init, only=only)
                hg = float(self.terrain.height(init.pos[0], init.pos[1]))
                self.events.append({"type": "spawn_check", "id": msg.get("id"), "warnings": warn,
                                    "pos": [float(v) for v in init.pos], "agl": float(init.pos[2] - hg),
                                    "alpha": float(init.alpha_deg), "desc": init.desc, **r})
            elif a == "pw_check":
                # route preview of a powered flight (start dialog): take-off runway, destination, cruise
                # altitude, distance, flight time, fuel, take-off roll estimate - without moving the vehicle
                rwy = str(msg.get("rwy"))
                if (msg.get("powered") or {}).get("longhaul") is not None:
                    # long-haul routes: every route's plan (sim/longhaul.py; they do not depend on this site)
                    from . import longhaul as LH
                    try:
                        self.events.append({"type": "pw_check", "id": msg.get("id"), "lh": True, "here": self.field,
                                            "routes": LH.all_plans()})
                    except Exception as ex:
                        self.events.append({"type": "pw_check", "id": msg.get("id"), "lh": True, "error": repr(ex)})
                    return
                try:
                    setup, _ = self._pw_plan(msg.get("powered") or {}, rwy if rwy in self._spawn_ends else None)
                    self.events.append({"type": "pw_check", "id": msg.get("id"), **self._pw_summary(setup)})
                except Exception as ex:
                    self.events.append({"type": "pw_check", "id": msg.get("id"), "error": repr(ex)})
            elif a == "adjust":
                self.adjust(msg.get("spec") or {})
            elif a == "pause":
                self.paused = True
            elif a == "resume":
                self.paused = False
            elif a == "toggle_pause":
                self.paused = not self.paused
            elif a == "set_time_scale":
                self.time_scale = float(np.clip(float(msg.get("value", 1.0)), 0.25, 8.0))
            elif a == "set_guidance":
                name = msg.get("value")
                if name in REGISTRY:
                    old = self.guidance
                    self.guidance_name = name
                    self.guidance = REGISTRY[name](self.gctx)
                    if hasattr(old, "close"):
                        old.close()
                    self.guidance.reset(self.snapshot())
                    self.event("info", f"guidance -> {name}")
        elif t == "env":
            self.wind.set(speed=msg.get("wind_speed"), dir_from=msg.get("wind_dir"),
                          intensity=msg.get("turbulence"), auto=msg.get("auto"), ramp=msg.get("ramp"))
            if not msg.get("quiet"):
                self.event("info", f"wind {self.wind.base_speed:.1f} m/s from {self.wind.base_dir:.0f} deg, "
                                   f"turbulence {self.wind.base_int:.2f}" + (" (auto)" if self.wind.auto else ""))
        elif t == "storm":
            self.wind.set_storm(turb=float(msg.get("turb", 0.0)), gust=float(msg.get("gust", 0.0)),
                                draft=float(msg.get("draft", 0.0)))
        elif t == "surface":
            # water film on the runway (from the ground wetness on the display): tyre friction
            self.gear.water = float(np.clip(float(msg.get("water_mm", 0.0)), 0.0, 20.0)) / 1000.0
