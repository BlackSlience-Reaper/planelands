"""Airframe health and random in-flight incidents (flight-simulator mode).

Two things live here, both owned by the Simulator and stepped with every physics step:

* **Airframe health**, part by part (``parts``: nose, left / right wing, fuselage, tail, aft fuselage, nose
  gear, left / right main gear; each 0..100 %): a game-level account of how much structural margin each
  has used up.  A loss goes to the parts its cause loads (``HIT``: an overload bends the wings, flutter
  takes the tail first, a hard touchdown the main gear and the fuselage above it ...): the part hit
  hardest takes all of it, the others their share.  ``hull`` is the worst part.  A damaged part stops
  doing its job (``_part_effects``: sluggish elevons on a damaged wing, rudder and speedbrake on a damaged
  tail, a hydraulic system lost with the aft fuselage, a tyre with a main gear, the steering with the
  nose gear), a structural part at 0 fails, a gear leg at 0 collapses on the ground.
  **Fire** (``fires``): a hard touchdown can set a main gear on fire (hydraulic fluid on hot brakes), a
  hydrazine leak left running sets the aft fuselage on fire; a fire eats its part, spreads to the next
  one after a while, and goes out when its cause is removed - the vehicle stopped (the fire crews), the
  leaking APU shut down.
  It is always tracked.  It drops for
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
    sb_jam      the speedbrake loses most of its drive: it moves at a tenth of its rate, so the energy has to
                be managed ahead of time and with the path
    chute       the drag chute does not deploy when called for: the rollout is the wheel brakes'
    wx          the weather turns: the wind picks up and veers, turbulence, rain or a thunderstorm over
                the field (wet runway); a tailwind on the runway in use makes the tower change it
    rwy         the tower changes the landing direction (the other end of the runway), when the energy
                still allows it
    closed      the runway is closed (a disabled aircraft on it).  A flight under power is held at the
                gate, and then either cleared or sent to another airport of the map; a glider cannot
                wait: it is diverted at once to an airport its energy still reaches (Simulator.divert)

  Jet ferry only (sim/engines.py), besides the engine failure and bird ingestion of the take-off:

    hold        traffic: hold at the gate for a few minutes (fuel)
    engine_out  an engine fails in the cruise
    fire        engine fire: it burns (airframe damage) until that engine is shut down; left running it
                destroys the engine.  In AUTO the engine is shut down after a few seconds
    flameout    an engine flames out; it can be relit above the windmill speed (AUTO relights it)
    feed        the feed valve of one fuel tank fails shut: its fuel only reaches the engines through
                the transfer pump, and burning from the other tank alone moves the centre of gravity

The vehicle's own systems and structure (all flights):

    prop_leak   a propellant tank leaks (sim/systems.py): hypergolic vapours ignite after PROP_FIRE_S unless the
                tank is empty by then - dumped, pumped over to the other pod, or burnt in the OMS engines
    bf_run      body-flap runaway: the auto-trim channel drives the flap to a stop; taking the flap to manual
                stops it (AUTO: isolated and driven back after a few seconds), the elevons carry the trim
    gpc         flight-computer restart: no flight director and, on the assisted levels, no path law and no
                envelope protection until it is back (the stick flies the Orbiter's plain CSS meanwhile)
    airdata     air-data probe heater failure: no airspeed on the displays for half a minute or more
    bus         electrical bus undervoltage: the head-up display is off for a while, one APU trips
    smoke       smoke in the flight deck: the view inside is hazy until it has cleared
    apu_hot     an APU overheats: shut down it cools and can be started again, left running it seizes
    crack       a fatigue crack in a wing spar: the load limit drops to N_CRACK g
    panel       a leading-edge panel works loose: above V_PANEL it tears further (damage with the airspeed)
    jam         an elevon or the rudder seizes where it is; the other surfaces have to do its work
    shift       a payload in the bay breaks loose and slides: the CG jumps (only with a payload)
    brake       one wheel brake fails at touchdown: braking pulls to the other side
    nws         the nose-wheel steering fails at touchdown
    vib         jet ferry: an engine vibrates (sim/engines.py) - throttle it back / shut it down, or it burns
    jet_leak    jet ferry: one fuel tank leaks - feed from it first

And what is in the air around the flight (sim/hazards.py): cell (a thunderstorm on the route), shear (a
microburst on final), traffic (an airliner on a collision course).

Level 'random' (what the flight-simulator mode asks for): every probability above is scaled by the flight's
own luck (0.3 .. 2.2, most flights below 1) - a quiet flight now and then, usually one or two things,
sometimes a bad day.

The tower's messages are events whose text begins with "tower: "; the state they leave (a hold, a closed
runway, the weather) is in ``tower()`` for the clients.
"""
from __future__ import annotations

import math

import numpy as np

KT = 1.0 / 0.514444
G0 = 9.80665
CH_SB = 6                  # speedbrake channel (sim/geometry.py CTRL_NAMES)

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
SB_JAM_RATE = 0.1          # speedbrake rate left by the sb_jam incident
WX_RAMP = 40.0             # s over which the wind of a weather change builds up
WX_CHECK = 30.0            # s after it: the tower looks at the tailwind on the runway in use
TAILWIND = 2.5             # m/s of tailwind that makes the tower change the runway
FIRE_RATE = 0.5            # %/s of airframe damage while an engine burns
FIRE_KILL_S = 30.0         # an engine left running on fire is destroyed after this long [s]
FIRE_AUTO_S = 3.0          # AUTO: the burning engine is shut down after this long [s]
RELIGHT_AUTO_S = 6.0       # AUTO: a flamed-out engine is relit after this long [s]
HOLD_FUEL = 2800.0         # kg of jet fuel at which the tower ends a hold whatever its reason

# per-flight probabilities (bird, apu_fail, fuel_leak, gear_fault), lightning strikes per minute at full
# storm, chance of a tyre failure on an otherwise normal touchdown
LEVELS = {
    "off": None,
    "some": {"bird": 0.25, "apu_fail": 0.12, "fuel_leak": 0.12, "gear_fault": 0.10, "lightning": 0.6, "tyre": 0.0,
             "wx": 0.22, "rwy": 0.12, "closed": 0.14, "sb_jam": 0.06, "chute": 0.10},
    "many": {"bird": 0.6, "apu_fail": 0.35, "fuel_leak": 0.35, "gear_fault": 0.30, "lightning": 1.5, "tyre": 0.2,
             "wx": 0.5, "rwy": 0.3, "closed": 0.35, "sb_jam": 0.2, "chute": 0.3},
}
# powered (jet ferry) flights only, sim/engines.py: chance per flight of an engine failure / a bird ingested
# into an engine during the take-off and climb
POWERED = {"some": {"engine_fail": 0.15, "ingest": 0.15, "hold": 0.2, "engine_out": 0.1, "fire": 0.12, "flameout": 0.14, "feed": 0.12},
           "many": {"engine_fail": 0.4, "ingest": 0.35, "hold": 0.45, "engine_out": 0.25, "fire": 0.3, "flameout": 0.35, "feed": 0.3}}
# level 'random': the base probabilities (times the flight's luck), and for every level the later additions
# (MORE, times FACTOR or the luck)
RANDOM = {"bird": 0.16, "apu_fail": 0.09, "fuel_leak": 0.09, "gear_fault": 0.08, "lightning": 0.7, "tyre": 0.04,
          "wx": 0.18, "rwy": 0.09, "closed": 0.10, "sb_jam": 0.05, "chute": 0.08}
RANDOM_PW = {"engine_fail": 0.1, "ingest": 0.1, "hold": 0.18, "engine_out": 0.07, "fire": 0.09, "flameout": 0.1, "feed": 0.09}
MORE = {"prop_leak": 0.10, "bf_run": 0.07, "gpc": 0.07, "airdata": 0.06, "bus": 0.06, "smoke": 0.05, "apu_hot": 0.09,
        "crack": 0.05, "panel": 0.06, "brake": 0.07, "nws": 0.05, "jam": 0.05, "shift": 0.3,
        "cell": 0.30, "cell2": 0.3, "shear": 0.12, "traffic": 0.16, "vib": 0.14, "jet_leak": 0.10}
FACTOR = {"some": 0.7, "many": 2.0}
TIMED = ("prop_leak", "bf_run", "gpc", "airdata", "bus", "smoke", "apu_hot", "crack", "panel", "jam", "shift", "traffic")
TIMED_PW = ("vib", "jet_leak")
NAMES = ("bird", "lightning", "apu_fail", "fuel_leak", "gear_fault", "tyre", "engine_fail", "ingest",
         "sb_jam", "chute", "wx", "rwy", "closed", "hold", "engine_out", "fire", "flameout", "feed", "burn",
         "cell", "shear", "brake", "nws") + TIMED + TIMED_PW
ENGINE_LOSS = ("engine_fail", "ingest", "engine_out", "fire", "vib")     # incidents that cost an engine for good
CH_BF = 4                  # body flap channel
PROP_FIRE_S = 40.0         # s a propellant leak runs before its vapours ignite
BF_AUTO_S = 5.0            # AUTO: the body-flap runaway is isolated after this long [s]
N_CRACK = 1.9              # load limit with a cracked wing spar [g]
V_PANEL = 300.0            # KEAS above which a loose panel tears further (above the autoland's 290 on the glide slope)
TANK_NAME = {"fwd": "forward", "aft_l": "left aft", "aft_r": "right aft"}
TANK_PART = {"fwd": "nose", "aft_l": "aft", "aft_r": "aft"}
SURF_NAME = {0: "left inboard elevon", 1: "left outboard elevon", 2: "right inboard elevon", 3: "right outboard elevon", 5: "rudder"}
ENGINE_NAME = ("left outer", "left inner", "right inner", "right outer")
ELEVON_NAME = ("left inboard", "left outboard", "right inboard", "right outboard")

# ---- the airframe's parts
PARTS = ("nose", "wing_l", "wing_r", "fuselage", "tail", "aft", "gear_n", "gear_l", "gear_r")
STRUCT = ("nose", "wing_l", "wing_r", "fuselage", "tail", "aft")       # at 0 the airframe fails
PART_NAME = {"nose": "nose", "wing_l": "left wing", "wing_r": "right wing", "fuselage": "fuselage", "tail": "vertical tail",
             "aft": "aft fuselage", "gear_n": "nose gear", "gear_l": "left main gear", "gear_r": "right main gear"}
# what a loss does to which part (weights: the largest takes the whole loss)
HIT = {
    "overload": {"wing_l": 1.0, "wing_r": 1.0, "fuselage": 0.35, "tail": 0.2},
    "overspeed": {"tail": 1.0, "wing_l": 0.8, "wing_r": 0.8, "fuselage": 0.3},
    "hard": {"gear_l": 1.0, "gear_r": 1.0, "fuselage": 0.5, "gear_n": 0.3, "wing_l": 0.25, "wing_r": 0.25},
    "lightning": {"tail": 1.0, "nose": 0.6},
    "bird": {"nose": 1.0},
    "engine": {"aft": 1.0},
    "brakes": {"gear_l": 1.0, "gear_r": 1.0},
}
SCRAPE_PART = {"wing_l": "wing_l", "wing_r": "wing_r", "tail": "aft", "nozzle": "aft", "belly": "fuselage", "fin": "tail",
               "upper": "fuselage", "nose": "nose"}
# fire
FIRE_PART = 0.8            # %/s a burning part loses
FIRE_SPREAD_S = 25.0       # s after which a fire reaches the next part ...
FIRE_NEXT = {"gear_l": "wing_l", "gear_r": "wing_r", "gear_n": "nose", "wing_l": "fuselage", "wing_r": "fuselage",
             "aft": "fuselage", "nose": "fuselage", "tail": "aft"}
FIRE_CREW_S = 8.0          # s after the wheels stop until the fire crews have a ground fire out
FIRE_SINK = (2.8, 4.5)     # touchdown sink [m/s]: no gear fire below ... a certain one above
LEAK_FIRE_S = 12.0         # s a hydrazine leak runs before it ignites (it empties the tank in 15 - 25 s)
LEAK_OUT_S = 6.0           # s after the leak is isolated until that fire is out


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
        self.level = level if level in LEVELS or level == "random" else "off"
        seed = spec.get("seed")
        self.rng = np.random.default_rng(int(seed) if seed is not None else None)
        self.parts = {k: 100.0 for k in PARTS}
        self.part_cause = {}                 # part -> what damaged it last
        self._part_fx = set()                # effects of damaged parts already in force
        self.nws_lost = False                # nose-wheel steering gone with the nose gear
        self.fires = {}                      # part -> {t, why, kind ('ground' | 'apu'), spread, out}
        self.fire_seen = []                  # parts that burnt in this flight
        self._leak_t = [0.0, 0.0, 0.0]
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
        self.sb_jam = False
        self.chute_fail = None               # None | 'armed' | 'failed'
        self.wx = None                       # the weather change: {n, kind, wind, dir, turb, t}
        self._wx_n = 0
        self._wx_check = None
        self.atc = []                        # the tower's messages [{t, code, text}]
        self.hold_until = None               # the tower's hold: end time [s]
        self.hold_then = None                # ... and what follows: 'open' | 'divert'
        self.closed = False                  # the site's own runway is closed for good (diverted)
        self._relight = None                 # AUTO: (engine, time) of the relight
        # the later failures
        self.law_lost_until = -1.0           # flight computer restarting
        self.hud_lost_until = -1.0
        self.smoke_until = -1.0
        self.bf = None                       # body-flap runaway {state: run | man | hold, to, t, pos0, hold}
        self.n_limit = N_LIMIT               # load limit (a cracked spar lowers it)
        self.v_limit = None                  # (KEAS, part): a loose panel
        self.jam = None                      # seized surface channel
        self.brake_fail = None               # None | 'armed' | 'left' | 'right'
        self.nws_fail = None                 # None | 'armed' | 'failed'
        self._prop_t = {}                    # leaking tank -> time the leak began
        self._auto = set()                   # what AUTO has already done about them
        self._trip = {}                      # APU index -> time a lightning strike tripped it (AUTO restarts it)
        self.wx_kind = None                  # 'storm' | 'front': the weather turn's kind when it is known beforehand
        self.log = []
        self._done = set()
        self._scraped = set()
        self._td_done = False
        self._nz = 1.0
        self._dirty = False
        for w, b, r in zip(self.sim.gear.wheels, self._mu_brake0, self._mu_roll0):
            w.mu_brake, w.mu_roll = b, r
        # the flight's draws, always all of them in this order (the same seed gives the same flight)
        luck = 1.0
        if self.level == "random":
            luck = 0.3 + 1.9 * self.rng.random() ** 2
            P = {k: v * luck for k, v in RANDOM.items()}
            Q = {k: v * luck for k, v in RANDOM_PW.items()}
        else:
            P, Q = LEVELS[self.level], POWERED.get(self.level)
            luck = FACTOR.get(self.level, 0.0)
        self.P, self.luck = P, luck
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
            if v[0] < Q["engine_fail"]:
                # a fifth on the take-off roll (at 120..220 KEAS, given as a negative number), the rest in the
                # climb, more of them low
                self.plan["engine_fail"] = -(120.0 + 500.0 * v[1]) if v[1] < 0.2 else 30.0 + 2500.0 * v[1] ** 2
            if v[2] < Q["ingest"]:
                self.plan["ingest"] = 15.0 + 600.0 * v[3]            # AGL [m]: birds live low
        # the later additions, drawn after everything above so the older incidents of a seed stay what they were
        if P is not None:
            w = self.rng.random(9)
            if w[0] < P["wx"]:
                self.plan["wx"] = (0.12 + 0.45 * w[1]) * T
            if w[2] < P["rwy"]:
                self.plan["rwy"] = (0.10 + 0.35 * w[3]) * T
            if w[4] < P["closed"]:
                self.plan["closed"] = (0.06 + 0.30 * w[5]) * T
            if w[6] < P["sb_jam"]:
                self.plan["sb_jam"] = (0.30 + 0.50 * w[7]) * T
            if w[8] < P["chute"]:
                self.chute_fail = "armed"
            if getattr(self.sim, "pwg", None) is not None:
                y = self.rng.random(10)
                if y[0] < Q["hold"]:
                    self.plan["hold"] = (0.30 + 0.30 * y[1]) * T
                if y[2] < Q["engine_out"]:
                    self.plan["engine_out"] = (0.20 + 0.50 * y[3]) * T
                if y[4] < Q["fire"]:
                    self.plan["fire"] = (0.15 + 0.50 * y[5]) * T
                if y[6] < Q["flameout"]:
                    self.plan["flameout"] = (0.15 + 0.55 * y[7]) * T
                if y[8] < Q["feed"]:
                    self.plan["feed"] = (0.10 + 0.40 * y[9]) * T
        # the vehicle's own failures and the hazards in the air (sim/hazards.py), again after everything above
        if P is not None:
            z = self.rng.random(36)
            M = {k: v * luck for k, v in MORE.items()}
            hz = self.sim.haz
            times = {"prop_leak": (0.08, 0.5), "bf_run": (0.15, 0.55), "gpc": (0.15, 0.6), "airdata": (0.2, 0.5), "bus": (0.1, 0.6),
                     "smoke": (0.1, 0.5), "apu_hot": (0.1, 0.5), "crack": (0.05, 0.5), "panel": (0.05, 0.4), "jam": (0.2, 0.4),
                     "shift": (0.15, 0.5), "traffic": (0.1, 0.4), "vib": (0.2, 0.4), "jet_leak": (0.15, 0.4)}
            pw = getattr(self.sim, "pwg", None) is not None
            long = T >= 170.0                 # (room for a cell or a crossing aircraft: not on the approach starts)
            for i, k in enumerate(TIMED + TIMED_PW):
                if z[2 * i] >= M[k] or (k in TIMED_PW and not pw) or (k == "traffic" and not long):
                    continue
                if k == "shift" and self.sim.sys.payload <= 0.0:
                    continue
                a, b = times[k]
                self.plan[k] = (a + b * z[2 * i + 1]) * T
            if z[28] < M["brake"]:
                self.brake_fail = "armed"
            if z[29] < M["nws"]:
                self.nws_fail = "armed"
            if long and z[30] < M["cell"]:
                self._cell()
                if z[31] < M["cell2"]:
                    self._cell()
            if z[32] < M["shear"]:
                hz.arm_shear(8.0 + 5.0 * z[33])
            if self.level == "random":
                # one engine at most is lost for good on a flight (a failure, a bird, a fire, the bearing of a
                # vibrating one): on two the vehicle no longer holds its height, and that is no incident to handle
                lose = [k for k in ENGINE_LOSS if k in self.plan]
                for k in lose[1:]:
                    del self.plan[k]
                # no flight without its incident: where the dice left nothing at all, one of the timed ones, a
                # microburst or a storm cell after all (drawn always: the same seed gives the same flight)
                e = self.rng.random(2)
                live = [k for k, v in self.plan.items() if not (isinstance(v, (bool, np.bool_)) and not v)]
                if not live and not hz.cells and hz.shear is None and self.brake_fail is None and self.nws_fail is None:
                    cand = [k for k in TIMED + TIMED_PW if not ((k in TIMED_PW and not pw) or (k == "traffic" and not long)
                                                                or (k == "shift" and self.sim.sys.payload <= 0.0))]
                    cand += ["shear"] + (["cell"] if long else [])
                    k = cand[min(int(e[0] * len(cand)), len(cand) - 1)]
                    if k == "cell" and not self._cell():
                        # (no room for a cell between here and the runway: one of the others)
                        cand.remove("cell")
                        k = cand[min(int(e[0] * len(cand)), len(cand) - 1)]
                    if k == "shear":
                        hz.arm_shear(8.0 + 5.0 * e[1])
                    elif k == "cell":
                        pass
                    else:
                        a, b = times[k]
                        self.plan[k] = (a + b * e[1]) * T

    # ------------------------------------------------------------------ helpers
    def _log(self, iid, level, text, short):
        self.sim.event(level, text)
        self.log.append({"t": round(self.sim.t, 2), "id": iid, "text": short})
        self._done.add(iid)
        self._dirty = True

    @property
    def hull(self):
        """Airframe health as one number: the worst part."""
        return min(self.parts.values())

    def damage(self, pct, cause, parts=None):
        """A loss of pct % to the parts named (weights, HIT; default: the fuselage): the one with the largest
        weight takes all of it."""
        pct *= getattr(self, "damage_scale", 1.0)       # difficulty (simulator.ASSIST): gentler airframe on the easy levels
        if pct <= 0.0:
            return
        parts = parts or {"fuselage": 1.0}
        top = max(parts.values())
        for k, w in parts.items():
            if self.parts[k] > 0.0 and w > 0.0:
                self.parts[k] = max(0.0, self.parts[k] - pct * w / top)
                self.part_cause[k] = cause
        self.cause = cause
        self._dirty = True

    def _part_effects(self):
        """What damaged parts stop doing (each once)."""
        sim, P, fx = self.sim, self.parts, self._part_fx

        def once(key, cond):
            if cond and key not in fx:
                fx.add(key)
                return True
            return False
        for side, ch in (("wing_l", (0, 1)), ("wing_r", (2, 3))):
            if once(side, P[side] < 55.0):
                for c in ch:
                    self.rate_mult[c] = min(self.rate_mult[c], 0.5)
                sim._apply_systems()
                sim.event("warn", f"{PART_NAME[side]} damaged ({P[side]:.0f}%): its elevons move at half rate")
        if once("tail", P["tail"] < 50.0):
            self.rate_mult[5] = min(self.rate_mult[5], 0.5)
            self.rate_mult[CH_SB] = min(self.rate_mult[CH_SB], 0.5)
            sim._apply_systems()
            sim.event("warn", f"vertical tail damaged ({P['tail']:.0f}%): rudder and speedbrake move at half rate")
        if once("aft", P["aft"] < 45.0):
            run = self._running_apus()
            if run:
                i = run[-1]
                sim.sys.apu_on[i] = False
                sim.sys.apu_failed[i] = True
                sim.event("error", f"aft fuselage damaged ({P['aft']:.0f}%): hydraulic system {i + 1} lost")
        if once("nose", P["nose"] < 60.0) and not self.windshield:
            self.windshield = True
            self.crack = int(self.rng.integers(1, 2 ** 31 - 1))
            sim.event("warn", f"nose damaged ({P['nose']:.0f}%): windshield cracked")
        if once("gear_n", P["gear_n"] < 40.0):
            self.nws_lost = True
            sim.event("warn", f"nose gear damaged ({P['gear_n']:.0f}%): nose-wheel steering lost")
        for side, k in (("left", "gear_l"), ("right", "gear_r")):
            if once(k, P[k] < 50.0) and self.tyre is None and self.level != "off" and any(sim.gear.wow):
                self._tyre_fail("gear damaged", side)

    def ignite(self, part, why, kind="ground"):
        if part in self.fires or self.sim.status == "CRASHED":
            return False
        self.fires[part] = {"t": self.sim.t, "why": why, "kind": kind, "spread": False, "out": None}
        if part not in self.fire_seen:
            self.fire_seen.append(part)
        self.sim.event("error", f"FIRE: {PART_NAME[part]} ({why})")
        self.log.append({"t": round(self.sim.t, 2), "id": "burn", "text": f"fire: {PART_NAME[part]}"})
        self._dirty = True
        return True

    def _fire_step(self, dt):
        sim = self.sim
        # a hydrazine leak left running ignites in the aft fuselage
        leaking = False
        for i in range(3):
            if sim.sys.apu_leak[i] > 1.0:
                leaking = True
                self._leak_t[i] += dt
                if self._leak_t[i] > LEAK_FIRE_S:
                    self.ignite("aft", f"APU {i + 1} hydrazine leak", "apu")
            else:
                self._leak_t[i] = 0.0
        # so do the vapours of a propellant leak, where the tank is
        for k in list(self._prop_t):
            if k not in sim.sys.tank_leak:
                del self._prop_t[k]
            elif sim.t - self._prop_t[k] > PROP_FIRE_S:
                self.ignite(TANK_PART[k], f"{TANK_NAME[k]} propellant leak", "prop")
        prop = {TANK_PART[k] for k in sim.sys.tank_leak}
        if not self.fires:
            return
        stopped = sim.status == "STOPPED" and sim.stop_info is not None
        for part, f in list(self.fires.items()):
            self.damage(FIRE_PART * dt, "fire", {part: 1.0})
            if not f["spread"] and sim.t - f["t"] > FIRE_SPREAD_S:
                f["spread"] = True
                nxt = FIRE_NEXT.get(part)
                if nxt is not None:
                    self.ignite(nxt, f"spread from the {PART_NAME[part]}", f["kind"])
            gone = ((stopped and sim.t - sim.stop_info["t"] > FIRE_CREW_S) if f["kind"] == "ground" else
                    not prop if f["kind"] == "prop" else not leaking)
            if not gone:
                f["out"] = None
                continue
            if f["kind"] == "ground":
                del self.fires[part]
                sim.event("info", f"fire out: {PART_NAME[part]} (fire crews)")
            else:
                f["out"] = sim.t if f["out"] is None else f["out"]
                if sim.t - f["out"] > LEAK_OUT_S or stopped:
                    del self.fires[part]
                    sim.event("info", f"fire out: {PART_NAME[part]}")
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

    def _burn(self, forced=False):
        """Debug only (never drawn): a main gear catches fire now, as after a hard landing."""
        side = "gear_l" if self.rng.random() < 0.5 else "gear_r"
        if side in self.fires:
            return False
        self.ignite(side, "forced")
        return True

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
            self.rate_mult[self.elevon] = min(self.rate_mult[self.elevon], ELEVON_RATE)
            sim._apply_systems()
            what.append(f"{ELEVON_NAME[self.elevon]} elevon actuator damaged (rate {ELEVON_RATE * 100:.0f}%)")
        if 2 in effects:
            dur = 20.0 + 20.0 * rng.random()
            self.airdata_until = sim.t + dur
            what.append(f"air-data probe hit (airspeed lost for {dur:.0f} s)")
        self.damage(hit, "bird strike", {("wing_l" if self.elevon < 2 else "wing_r"): 1.0, "nose": 0.4}
                    if 1 in effects and self.elevon is not None else HIT["bird"])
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
            self._trip[i] = sim.t
            trip = f", APU {i + 1} tripped off"
        self.damage(hit, "lightning strike", HIT["lightning"])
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
        self.damage(hit, "bird strike", HIT["engine"])
        o = self.sim.obs
        self._log("ingest", "error", f"bird ingested by engine {i + 1} ({ENGINE_NAME[i]}) at {max(o['agl_gear'], 0.0):.0f} m AGL - "
                                     f"engine failed, airframe damage {hit:.0f}%", f"engine {i + 1} bird ingestion")
        return True

    # ------------------------------------------------------------------ the later incidents
    def _say(self, code, text, level="warn"):
        """A message of the tower: an event ("tower: ...") and an entry of its log."""
        self.sim.event(level, "tower: " + text)
        self.atc.append({"t": round(self.sim.t, 1), "code": code, "text": "tower: " + text})
        self._dirty = True

    def _powered(self):
        """Under power on the way to a landing runway (not the departure leg of a long-haul route)."""
        sim = self.sim
        return (getattr(sim, "pwg", None) is not None and not sim.pw_glide and sim.status == "FLIGHT"
                and sim.pw.get("mode") != "depart")

    def _sb_jam(self, forced=False):
        if self.sb_jam:
            return False
        sim = self.sim
        self.sb_jam = True
        self.rate_mult[CH_SB] = min(self.rate_mult[CH_SB], SB_JAM_RATE)
        sim._apply_systems()
        pct = 100.0 * float(sim.act.pos[CH_SB]) / sim.geo.limits["speedbrake"][1]
        self._log("sb_jam", "error", f"speedbrake drive degraded at {pct:.0f}%: it moves at {SB_JAM_RATE * 100:.0f}% of its rate - plan the energy ahead",
                  f"speedbrake drive degraded")
        return True

    def _chute(self, forced=False):
        if self.chute_fail is not None or self.sim.chute_t is not None:
            return False
        self.chute_fail = "armed"                  # shows itself when the chute is called for
        if forced:
            self.sim.event("info", "incident chute armed: the drag chute will not deploy")
        return True

    def chute_cmd(self) -> bool:
        """Simulator._chute, at the deploy command: False when the chute stays in (the incident)."""
        if self.chute_fail is None:
            return True
        if self.chute_fail == "armed":
            self.chute_fail = "failed"
            self._log("chute", "error", f"drag chute failed to deploy at {self.sim.obs['gs'] * KT:.0f} KGS - wheel brakes only",
                      "drag chute failed")
        return False

    def _wx(self, forced=False):
        sim, rng, w = self.sim, self.rng, self.sim.wind
        if self.wx is not None and not forced:
            return False
        storm = bool(rng.random() < 0.6)
        if self.wx_kind in ("storm", "front"):
            storm = self.wx_kind == "storm"            # (a long-haul crossing has already said which it is)
        spd = min(w.base_speed + 5.0 + 7.0 * rng.random(), 16.0 if storm else 13.0)
        d = (w.base_dir + (30.0 + 60.0 * rng.random()) * (1.0 if rng.random() < 0.5 else -1.0)) % 360.0
        turb = min(max(w.base_int, 0.25) + 0.15 + 0.2 * rng.random(), 0.75)
        self._wx_n += 1
        self.wx = {"n": self._wx_n, "kind": "storm" if storm else "front", "wind": round(float(spd), 1),
                   "dir": int(round(d)) % 360, "turb": round(float(turb), 2), "t": round(sim.t, 1), "ramp": WX_RAMP}
        # the wind builds up over WX_RAMP; a display client sends the same values with its own clouds and rain
        w.set(speed=self.wx["wind"], dir_from=self.wx["dir"], intensity=self.wx["turb"], ramp=WX_RAMP)
        if storm:
            sim.gear.water = max(sim.gear.water, 0.003)
        self._wx_check = sim.t + WX_CHECK
        self._done.add("wx")
        self.log.append({"t": round(sim.t, 2), "id": "wx", "text": "weather deteriorating"})
        self._say("wx", f"weather deteriorating - wind {self.wx['dir']:03d}/{spd:.0f} m/s, "
                        + ("thunderstorm over the field, runway wet" if storm else "rain and low cloud, turbulence"))
        return True

    def _wx_followup(self):
        """The new wind has built up: a tailwind on the runway in use makes the tower change it."""
        sim = self.sim
        end = sim.landing_end()
        if end is None:
            return
        dfrom = math.radians(sim.wind.base_dir)
        head = sim.wind.base_speed * (math.sin(dfrom) * end.d[0] + math.cos(dfrom) * end.d[1])
        if head < -TAILWIND:
            new = sim.tower_runway()
            if new is not None:
                self._say("rwy", f"wind shift - runway {new} in use, {-head:.0f} m/s tailwind on {end.name}")

    def _rwy(self, forced=False):
        sim = self.sim
        old = sim.landing_end()
        new = sim.tower_runway()
        if new is None:
            if forced:
                sim.event("warn", "incident rwy: the other end is out of reach from here")
            return False
        self._done.add("rwy")
        self.log.append({"t": round(sim.t, 2), "id": "rwy", "text": f"runway change to {new}"})
        self._say("rwy", f"runway change - runway {new} in use" + (f", vehicle on the first part of {old.name}" if old else ""))
        return True

    def _closed(self, forced=False):
        sim, rng = self.sim, self.rng
        if self.closed or self.hold_until is not None or sim.status != "FLIGHT":
            return False
        if self._powered():
            hold_s = 90.0 + 150.0 * rng.random()
            self.hold_until = sim.t + hold_s
            self.hold_then = "divert" if rng.random() < 0.5 else "open"
            sim.pwg.set_hold(True)
            self._done.add("closed")
            self.log.append({"t": round(sim.t, 2), "id": "closed", "text": "runway closed: holding"})
            self._say("hold", f"runway closed, disabled aircraft on the runway - hold at the gate, expect {hold_s / 60.0:.0f} min")
            return True
        if getattr(sim, "pwg", None) is not None and not sim.pw_glide:
            return False                              # the departure leg of a long-haul route: not its runway
        info = sim.divert()
        if info is None:
            if forced:
                sim.event("warn", "incident closed: no other airport within reach from here")
            return False
        self.closed = True
        self._done.add("closed")
        self.log.append({"t": round(sim.t, 2), "id": "closed", "text": f"runway closed: diverted to {info['id']}"})
        self._say("divert", f"runway closed, disabled aircraft on the runway - divert to {info['id']} runway {info['end']}, {info['dist'] / 1000.0:.0f} km")
        return True

    def _hold(self, forced=False):
        sim, rng = self.sim, self.rng
        if not self._powered() or self.hold_until is not None:
            if forced:
                sim.event("warn", "incident hold: only for a flight under power on its way to the runway")
            return False
        hold_s = 60.0 + 120.0 * rng.random()
        self.hold_until = sim.t + hold_s
        self.hold_then = "open"
        sim.pwg.set_hold(True)
        self._done.add("hold")
        self.log.append({"t": round(sim.t, 2), "id": "hold", "text": "holding"})
        self._say("hold", f"traffic on the runway - hold at the gate, expect {hold_s / 60.0:.0f} min")
        return True

    def _hold_end(self, why=None):
        sim = self.sim
        then, self.hold_until, self.hold_then = self.hold_then, None, None
        if getattr(sim, "pwg", None) is not None:
            sim.pwg.set_hold(False)
        if why is not None:
            self._say("clear", why, "info")
            return
        if then == "divert":
            info = sim.divert()
            if info is not None:
                self.closed = True
                self._say("divert", f"runway stays closed - divert to {info['id']} runway {info['end']}, {info['dist'] / 1000.0:.0f} km")
                return
        self._say("clear", "runway open - cleared for the approach", "info")

    def _engine_out(self, forced=False):
        self._done.add("engine_out")
        return self._engine_fail(forced)

    def _fire(self, forced=False):
        run = [i for i in self._running_engines() if not self.sim.eng.fire[i]]
        if not run:
            if forced:
                self.sim.event("warn", "incident fire: no engine running")
            return False
        i = run[int(self.rng.integers(len(run)))]
        self.sim.eng.ignite(i)
        self._log("fire", "error", f"engine {i + 1} ({ENGINE_NAME[i]}) fire - shut that engine down", f"engine {i + 1} fire")
        return True

    def _flameout(self, forced=False):
        run = self._running_engines()
        if not run:
            if forced:
                self.sim.event("warn", "incident flameout: no engine running")
            return False
        i = run[int(self.rng.integers(len(run)))]
        self.sim.eng.flameout(i)
        self._relight = (i, self.sim.t + RELIGHT_AUTO_S)
        self._log("flameout", "warn", f"engine {i + 1} ({ENGINE_NAME[i]}) flamed out - relight possible", f"engine {i + 1} flameout")
        return True

    def _feed(self, forced=False):
        s = self.sim.sys
        if s.jet_cap <= 0.0 or s.feed_fault is not None or not self._running_engines():
            if forced:
                self.sim.event("warn", "incident feed: no jet fuel system in use")
            return False
        k = "a" if self.rng.random() < 0.6 else "f"
        s.feed_fault = k
        name = "aft" if k == "a" else "forward"
        self._log("feed", "warn", f"{name} fuel tank feed valve failed shut - {s.jet_t[k]:.0f} kg there reach the engines "
                                 f"only through the transfer pump", f"{name} tank feed valve failed")
        return True

    def tower(self) -> dict:
        """What the tower's messages have left in force (state message, key ``atc``)."""
        hold = None if self.hold_until is None else round(max(self.hold_until - self.sim.t, 0.0), 1)
        return {"hold": hold, "closed": bool(self.closed or self.hold_until is not None), "wx": self.wx, "log": self.atc[-5:]}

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

    def _tyre_fail(self, why, side=None):
        side = side or ("left" if self.rng.random() < 0.5 else "right")
        k = 1 if side == "left" else 2
        self.tyre = side
        w = self.sim.gear.wheels[k]
        w.mu_brake = 0.0                               # the brake on that strut is lost with the tyre
        w.mu_roll = TYRE_ROLL
        self.steer_bias = math.radians(-TYRE_STEER if side == "left" else TYRE_STEER)
        self.damage(6.0, "tyre failure", {"gear_l" if side == "left" else "gear_r": 1.0})
        self._log("tyre", "error", f"{side} main tyre failed {'on the runway' if why == 'gear damaged' else 'at touchdown'} ({why}) - pulling {side}, {side} brake lost",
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
            e = max(self._nz - self.n_limit, N_LIMIT_NEG - self._nz, 0.0)
            if e > 0.0:
                self.damage(N_RATE * e * (1.0 + 2.0 * e) * dt, f"overload {self._nz:.1f} g", HIT["overload"])
        env = sim.envelope.out
        if env.get("valid") and env.get("overspeed"):
            over = max(o["eas"] * KT - float(env.get("vmo") or 0.0), 0.0)
            self.damage((OVS_RATE + OVS_PER_KT * over) * dt, "overspeed", HIT["overspeed"])
        if self.v_limit is not None and airborne:
            over = o["eas"] * KT - self.v_limit[0]
            if over > 0.0:
                self.damage((0.1 + 0.02 * over) * dt, "loose panel", {self.v_limit[1]: 1.0})
        for r in sim.scrape_regions - self._scraped:
            self._scraped.add(r)
            self.damage(SCRAPE_HIT.get(r, 8.0), f"ground contact ({r})", {SCRAPE_PART.get(r, "fuselage"): 1.0})
        td = sim.touchdown
        if td is not None and not self._td_done:
            self._td_done = True
            s = float(td["sink"])
            if s > SINK_OK:
                d = 10.0 * (s - SINK_OK) + 6.0 * (s - SINK_OK) ** 2
                # (the gear on the low wing's side takes all of it, the other a little less)
                low = "gear_r" if td.get("bank", 0.0) > 0.5 else "gear_l" if td.get("bank", 0.0) < -0.5 else None
                self.damage(d, f"hard landing {s:.1f} m/s", HIT["hard"] if low is None else {**HIT["hard"], ("gear_l" if low == "gear_r" else "gear_r"): 0.8})
                if self.structure:          # legacy callers: tracked silently, their event stream stays as it was
                    sim.event("warn", f"hard landing: sink {s:.1f} m/s - airframe damage {d:.0f}%")
                    # hydraulic fluid from a broken line on the hot brakes: a gear fire
                    pf = (s - FIRE_SINK[0]) / (FIRE_SINK[1] - FIRE_SINK[0])
                    if pf > 0.0 and self.rng.random() < pf:
                        side = low or ("gear_l" if self.rng.random() < 0.5 else "gear_r")
                        self.ignite(side, f"hard landing {s:.1f} m/s")
            if self.brake_fail == "armed":
                self._brake_fail()
            if self.nws_fail == "armed":
                self.nws_fail, self.nws_lost = "failed", True
                self._log("nws", "warn", "nose-wheel steering failed - hold the centreline with the rudder", "nose-wheel steering failed")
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
            P = self.P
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
            self._step_new(dt, airborne, pw)
            st = float(getattr(sim.wind, "_st", 0.0))
            if airborne and st > 0.3 and "lightning" not in self._done:
                if self.rng.random() < P["lightning"] / 60.0 * st * dt:
                    self._lightning()
        self._step_state(dt)
        if self.structure:
            self._fire_step(dt)
        if self._dirty:
            self._part_effects()
        # ---- the end of the airframe: a structural part gone, a gear leg gone on the ground
        if self.structure:
            for k in STRUCT:
                if self.parts[k] <= 0.0:
                    sim._crash(f"airframe structural failure ({self.part_cause.get(k, self.cause)}) - {PART_NAME[k]}")
                    return
            if any(sim.gear.wow):
                for k in ("gear_l", "gear_r", "gear_n"):
                    if self.parts[k] <= 0.0:
                        sim._crash(f"{PART_NAME[k]} collapsed ({self.part_cause.get(k, self.cause)})", gear_failed=True)
                        return
        if self._dirty:
            self._dirty = False
            if sim.landing is not None:
                sim._landing_update()

    def _step_new(self, dt, airborne, pw):
        """The timed incidents added later: weather, runway, tower, speedbrake, engines in the cruise."""
        sim = self.sim
        if sim.status != "FLIGHT" or not airborne:
            return
        for k in ("wx", "rwy", "closed", "sb_jam"):
            tk = self.plan.get(k)
            if tk is not None and k not in self._done and sim.t >= tk:
                # (a runway change or closure that cannot be flown from here is tried again for a while)
                if not getattr(self, "_" + k)():
                    if k in ("rwy", "closed") and sim.t < tk + 60.0 and not self._too_late():
                        self.plan[k] = sim.t + 10.0
                    else:
                        self.plan.pop(k)
        if pw:
            for k in ("hold", "engine_out", "fire", "flameout", "feed"):
                tk = self.plan.get(k)
                if tk is not None and k not in self._done and sim.t >= tk:
                    if not getattr(self, "_" + k)():
                        self.plan.pop(k)
        for k in TIMED + (TIMED_PW if pw else ()):
            tk = self.plan.get(k)
            if tk is not None and sim.t >= tk:
                self.plan.pop(k)
                getattr(self, "_" + k)()

    # ------------------------------------------------------------------ the vehicle's own failures
    def _prop_leak(self, forced=False):
        sim, s = self.sim, self.sim.sys
        ks = [k for k in TANK_NAME if s.tank[k] > 150.0 and k not in s.tank_leak]
        if not ks:
            return False
        k = ks[int(self.rng.integers(len(ks)))]
        from .systems import PROP_LEAK
        s.tank_leak[k] = PROP_LEAK
        self._prop_t[k] = sim.t
        fix = "dump the forward tank" if k == "fwd" else "dump the aft tanks, pump it over to the other pod or burn it in the OMS engines"
        self._log("prop_leak", "error", f"propellant leak: {TANK_NAME[k]} tank losing {PROP_LEAK:.0f} kg/s, {s.tank[k]:.0f} kg in it - "
                                        f"{fix} before the vapours ignite", f"{TANK_NAME[k]} propellant leak")
        return True

    def _bf_run(self, forced=False):
        sim = self.sim
        if self.bf is not None or any(sim.gear.wow):
            return False
        lo, hi = sim.geo.limits["bodyflap"]
        pos = float(sim.act.pos[CH_BF])
        to = hi if self.rng.random() < 0.5 else lo
        self.bf = {"state": "run", "to": to, "t": sim.t, "pos0": pos, "hold": pos}
        self._log("bf_run", "error", f"body flap runaway {'down' if to > pos else 'up'}: the auto-trim channel is driving it to the stop - "
                                     f"take the body flap to manual and drive it back", "body flap runaway")
        return True

    def bf_cmd(self, manual: bool):
        """Simulator._fcs_step: the body-flap position the failed auto-trim channel forces (None: no fault, or the
        pilot has the flap in manual - that is what stops the runaway)."""
        b = self.bf
        if b is None:
            return None
        sim = self.sim
        if manual:
            if b["state"] != "man":
                b["state"] = "man"
                sim.event("info", "body flap in manual: the runaway is stopped")
                self._dirty = True
            return None
        if b["state"] == "run":
            if sim.mode == "AUTO" and sim.t - b["t"] > BF_AUTO_S:
                b["state"] = "hold"
                sim.event("info", "body flap runaway stopped: auto-trim isolated, flap driven back (automatic)")
                self._dirty = True
                return b["hold"]
            return b["to"]
        if b["state"] == "man":           # handed back to the dead channel: the flap stays where it was left
            b["state"], b["hold"] = "hold", float(sim.act.pos[CH_BF])
        return b["hold"]

    @property
    def law_lost(self):
        return self.sim.t < self.law_lost_until

    @property
    def hud_lost(self):
        return self.sim.t < self.hud_lost_until

    def _gpc(self, forced=False):
        sim = self.sim
        dur = 18.0 + 14.0 * self.rng.random()
        self.law_lost_until = sim.t + dur
        self.fd_lost_until = max(self.fd_lost_until, sim.t + dur)
        self._log("gpc", "error", f"flight computer fault: restart takes {dur:.0f} s - no flight director and no envelope protection until then",
                  "flight computer restart")
        return True

    def _airdata(self, forced=False):
        dur = 30.0 + 30.0 * self.rng.random()
        self.airdata_until = max(self.airdata_until, self.sim.t + dur)
        self._log("airdata", "warn", f"air-data probe heater failed: airspeed lost for {dur:.0f} s", "air-data probe failure")
        return True

    def _bus(self, forced=False):
        sim = self.sim
        dur = 18.0 + 14.0 * self.rng.random()
        self.hud_lost_until = sim.t + dur
        run = self._running_apus()
        trip = ""
        if len(run) > 1:
            i = run[int(self.rng.integers(len(run)))]
            sim.sys.apu_on[i] = False
            trip = f", APU {i + 1} tripped off"
        self._log("bus", "error", f"main bus undervoltage: head-up display off for {dur:.0f} s{trip}", "electrical bus fault")
        return True

    def _smoke(self, forced=False):
        dur = 35.0 + 25.0 * self.rng.random()
        self.smoke_until = self.sim.t + dur
        self._log("smoke", "warn", f"smoke in the flight deck (avionics bay) - clears in about {dur:.0f} s", "smoke in the flight deck")
        return True

    def _apu_hot(self, forced=False):
        s = self.sim.sys
        run = [i for i in self._running_apus() if s.apu_hot[i] is None and s.apu_leak[i] <= 1.0]
        if not run:
            return False
        i = run[int(self.rng.integers(len(run)))]
        s.apu_hot[i] = [0.0, 0.0]
        from .systems import APU_COOL, APU_HOT_FAIL
        self._log("apu_hot", "warn", f"APU {i + 1} exhaust temperature high - shut it down to cool for {APU_COOL:.0f} s, "
                                     f"running it seizes in {APU_HOT_FAIL:.0f} s", f"APU {i + 1} overheat")
        return True

    def _crack(self, forced=False):
        if self.n_limit < N_LIMIT:
            return False
        part = "wing_l" if self.rng.random() < 0.5 else "wing_r"
        self.n_limit = N_CRACK
        self.damage(12.0, "fatigue crack", {part: 1.0})
        self._log("crack", "error", f"fatigue crack in the {PART_NAME[part]} spar: load limit down to {N_CRACK:.1f} g - "
                                    f"gentle turns, gentle pull-up", f"{PART_NAME[part]} spar crack")
        return True

    def _panel(self, forced=False):
        if self.v_limit is not None:
            return False
        part = ("wing_l", "wing_r", "nose")[int(self.rng.integers(3))]
        self.v_limit = (V_PANEL, part)
        self.damage(6.0, "loose panel", {part: 1.0})
        self._log("panel", "warn", f"{PART_NAME[part]} leading-edge panel loose: above {V_PANEL:.0f} KEAS it tears further - keep the speed down",
                  f"{PART_NAME[part]} panel loose")
        return True

    def _jam(self, forced=False):
        sim = self.sim
        if self.jam is not None or any(sim.gear.wow):
            return False
        c = (0, 1, 2, 3, 5)[int(self.rng.integers(5))]
        self.jam = c
        self.rate_mult[c] = 0.0
        sim._apply_systems()
        self._log("jam", "error", f"{SURF_NAME[c]} actuator seized at {math.degrees(float(sim.act.pos[c])):+.0f} deg - "
                                  f"the other surfaces carry its share", f"{SURF_NAME[c]} seized")
        return True

    def _shift(self, forced=False):
        s = self.sim.sys
        if s.payload <= 0.0:
            return False
        d = (1.2 + 0.8 * self.rng.random()) * (1.0 if self.rng.random() < 0.5 else -1.0)
        s.payload_x += d
        dx, _ = s.cg
        self._log("shift", "error", f"payload broke loose and slid {abs(d):.1f} m {'forward' if d > 0 else 'aft'} in the bay: "
                                    f"CG now {dx:+.2f} m - re-trim with the propellant", "payload shifted")
        return True

    def _traffic(self, forced=False):
        return self.sim.haz.arm_traffic()

    def _cell(self, forced=False):
        sim = self.sim
        c = sim.haz.add_cell(self.rng, forced)
        if c is None:
            if forced:
                sim.event("warn", "incident cell: no room for a cell on the rest of this flight")
            return False
        rel = c["c"] - sim.x[0:2]
        brg = math.degrees(math.atan2(rel[0], rel[1])) % 360.0
        self._say("cell", f"weather radar - thunderstorm cell bearing {brg:03.0f}, {np.linalg.norm(rel) / 1000.0:.0f} km, "
                          f"{2.0 * c['r'] / 1000.0:.0f} km across, tops {c['top']:.0f} m")
        return True

    def _shear(self, forced=False):
        return self.sim.haz.arm_shear(8.0 + 5.0 * self.rng.random())

    def _brake(self, forced=False):
        if self.brake_fail is not None:
            return False
        if any(self.sim.gear.wow):
            self._brake_fail()
        else:
            self.brake_fail = "armed"
        return True

    def _brake_fail(self):
        side = "left" if self.rng.random() < 0.5 else "right"
        if self.tyre == side:
            side = "right" if side == "left" else "left"
        self.brake_fail = side
        self.sim.gear.wheels[1 if side == "left" else 2].mu_brake = 0.0
        other = "right" if side == "left" else "left"
        self._log("brake", "error", f"{side} wheel brake failed - braking pulls {other}: hold the centreline with the rudder",
                  f"{side} brake failed")

    def _nws(self, forced=False):
        if self.nws_fail is not None:
            return False
        self.nws_fail = "armed"
        return True

    def _vib(self, forced=False):
        e = self.sim.eng
        run = [i for i in self._running_engines() if not e.vib[i] and not e.fire[i]]
        if not run:
            return False
        i = run[int(self.rng.integers(len(run)))]
        e.vib[i] = True
        e.vib_left[i] = 50.0 + 50.0 * self.rng.random()
        self._log("vib", "warn", f"engine {i + 1} ({ENGINE_NAME[i]}) vibration high - below 60 % it holds, at power it fails in "
                                 f"about {e.vib_left[i]:.0f} s", f"engine {i + 1} vibration")
        return True

    def _jet_leak(self, forced=False):
        s = self.sim.sys
        if s.jet_cap <= 0.0 or s.jet_leak is not None:
            return False
        k = "a" if self.rng.random() < 0.5 else "f"
        if s.jet_t[k] < 300.0:
            return False
        s.jet_leak = k
        from .systems import JET_LEAK
        name = "aft" if k == "a" else "forward"
        self._log("jet_leak", "error", f"fuel leak: {name} fuel tank losing {JET_LEAK:.1f} kg/s, {s.jet_t[k]:.0f} kg in it - feed from that tank first",
                  f"{name} fuel tank leak")
        return True

    def _too_late(self):
        """The approach has begun: the tower sends nobody anywhere else any more."""
        sim = self.sim
        return sim.obs["agl"] < 3500.0 and getattr(sim, "pwg", None) is None or sim.status != "FLIGHT"

    def _step_state(self, dt):
        """What the later incidents leave running: the weather follow-up, the hold, a burning engine, AUTO's
        own handling of the engines and the fuel feed."""
        sim = self.sim
        if self._wx_check is not None and sim.t >= self._wx_check:
            self._wx_check = None
            if sim.status == "FLIGHT":
                self._wx_followup()
        if self.hold_until is not None:
            if not self._powered():
                self._hold_end("hold cancelled - cleared to land")       # the glide has begun: nothing to wait with
            elif sim.sys.jet < HOLD_FUEL:
                self._hold_end(f"fuel {sim.sys.jet:.0f} kg - runway cleared for you, cleared for the approach")
            elif sim.t >= self.hold_until:
                self._hold_end()
        auto = sim.mode == "AUTO"
        s = sim.sys
        if auto and self.structure:
            # the autopilot's flight engineer: dumps a leaking tank, rests an overheating APU
            for k, t0 in self._prop_t.items():
                if sim.t - t0 > 6.0 and ("leak", k) not in self._auto and s.dump_ok:
                    self._auto.add(("leak", k))
                    s.command({"dump_fwd": True} if k == "fwd" else {"dump_aft": True})
                    sim.event("info", f"{TANK_NAME[k]} tank dump started (automatic)")
            for i, t0 in list(self._trip.items()):
                if sim.t - t0 > 8.0:
                    del self._trip[i]
                    if not s.apu_on[i] and not s.apu_failed[i] and s.apu_fuel[i] > 0.0:
                        s.apu_on[i] = True
                        sim.event("info", f"APU {i + 1} restarted (automatic)")
            for i in range(3):
                hot = s.apu_hot[i]
                if hot is not None and s.apu_on[i] and hot[0] > 5.0:
                    s.apu_on[i] = False
                    self._auto.add(("hot", i))
                    sim.event("info", f"APU {i + 1} shut down to cool (automatic)")
                elif hot is None and ("hot", i) in self._auto and not s.apu_failed[i]:
                    self._auto.discard(("hot", i))
                    s.apu_on[i] = True
                    sim.event("info", f"APU {i + 1} restarted (automatic)")
        e = getattr(sim, "eng", None)
        if e is None or not e.active:
            return
        if auto:
            for i in np.flatnonzero(e.vib & e.run):
                if e.vib_left[i] < 25.0:
                    e.shutdown(int(i))
                    sim.event("warn", f"engine {i + 1} shut down (vibration)")
            if s.jet_leak is not None and s.feed_fault is None:
                want = "fwd" if s.jet_leak == "f" else "aft"
                if s.feed != want and s.jet_t[s.jet_leak] > 50.0:
                    s.feed = want
                    self._auto.add("jetleak")
                    sim.event("info", f"fuel feed -> {want} (automatic: the leaking tank first)")
            elif "jetleak" in self._auto:
                self._auto.discard("jetleak")
                s.feed = "both"
        if s.jet_leak is not None and s.feed != "both" and s.jet_usable <= 0.0 and s.jet > 1.0 and auto:
            s.feed = "both"
        for i in range(len(e.run)):
            if not e.fire[i]:
                continue
            if e.run[i]:
                self.damage(FIRE_RATE * dt, "engine fire", HIT["engine"])
                if auto and e.fire_t[i] >= FIRE_AUTO_S:
                    e.shutdown(i)
                    sim.event("warn", f"engine {i + 1} shut down (fire)")
                elif e.fire_t[i] >= FIRE_KILL_S:
                    e.fail(i)
                    self.damage(6.0, "engine fire", HIT["engine"])
                    sim.event("error", f"engine {i + 1} destroyed by the fire")
        if self._relight is not None and auto and sim.t >= self._relight[1]:
            i, self._relight = self._relight[0], None
            if not e.run[i] and not e.failed[i]:
                why = e.relight(i, sim.obs["eas"] * KT, sim.sys.jet_usable)
                sim.event("info" if why is None else "warn", f"engine {i + 1} relit" if why is None else f"engine {i + 1} relight failed: {why}")
        if auto and s.feed_fault is not None and s.jet_cap > 0.0 and e.run.any():
            # the autopilot's flight engineer: keeps the feeding tank supplied through the transfer pump
            src = s.feed_fault
            dst = "f" if src == "a" else "a"
            want = (1 if src == "f" else -1) if (s.jet_t[dst] < 1200.0 and s.jet_t[src] > 1.0) else 0
            if s.feed != "both":
                s.feed = "both"
            if want and not s.xfer:
                s.xfer = want
                sim.event("info", "fuel transfer started (automatic)")

    # ------------------------------------------------------------------ telemetry
    def telemetry(self) -> dict:
        e = getattr(self.sim, "eng", None)
        fires = list(self.fires)
        if e is not None and e.active and e.fire.any() and "aft" not in fires:
            fires.append("aft")
        return {"level": self.level, "hull": round(self.hull, 2), "windshield": bool(self.windshield),
                # the airframe part by part [%], what is burning, the steering lost with the nose gear
                "parts": {k: round(v, 1) for k, v in self.parts.items()}, "fires": fires, "nws_lost": bool(self.nws_lost),
                "crack": self.crack, "airdata_bad": bool(self.airdata_bad), "fd_lost": bool(self.fd_lost),
                "gear_fault": self.gear_state == "stuck", "tyre": self.tyre, "elevon": self.elevon,
                "sb_jam": bool(self.sb_jam), "chute_fail": self.chute_fail == "failed",
                # the later failures: computer restart (no path law / protections), head-up display, smoke, body flap
                # (run | man | hold), load and speed limits of a damaged structure, seized surface, brake side
                "law_lost": bool(self.law_lost), "hud_lost": bool(self.hud_lost), "smoke": bool(self.sim.t < self.smoke_until),
                "bf_run": None if self.bf is None else self.bf["state"],
                "n_limit": self.n_limit if self.n_limit < N_LIMIT else None,
                "v_limit": None if self.v_limit is None else {"keas": self.v_limit[0], "part": self.v_limit[1]},
                "jam": self.jam, "brake_fail": self.brake_fail if self.brake_fail in ("left", "right") else None,
                "luck": round(self.luck, 2),
                # the damaged elevon's actual rate as a fraction of its normal one (hydraulics included)
                "elevon_rate": (None if self.elevon is None else
                                round(float(self.sim.act.rate[self.elevon] / self.sim._act_rate0[self.elevon]), 3)),
                "log": self.log[-8:]}

    def ids(self):
        return [e["id"] for e in self.log]
