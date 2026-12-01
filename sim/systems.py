"""Consumables of the gliding orbiter: APU fuel -> hydraulics, and the propellant left in the tanks.

The orbiter lands without engines, but two kinds of fuel still decide whether it can be flown:

* **APU hydrazine.**  Three auxiliary power units, each with its own tank, drive the three hydraulic
  systems that move the elevons, rudder / speedbrake and body flap, the brakes and the nose-wheel
  steering.  An APU burns fuel while it runs - more when the surfaces work hard, and more per unit
  when fewer units share the load.  A unit can be shut down to save its fuel and started again
  (about 8 s to full pressure); a dry tank is the end of that system.  With fewer systems the
  surfaces move more slowly, with none they do not move at all.
* **RCS / OMS propellant** left after the deorbit: one tank in the nose (forward RCS) and one in each
  aft pod.  It is ballast - it sets the landing weight and, because the tanks sit far from the
  centre of gravity, where that centre is: dumping the forward or the aft tanks moves the CG along
  the fuselage, the crossfeed between the pods moves it sideways.  And it is still propellant:

  - the two **OMS engines** (one in each aft pod, fed from that pod's tank) can be fired in the glide.
    26.7 kN each in vacuum; in the air the back pressure on a nozzle built for vacuum takes up to half
    of it (``oms_lapse``).  Against ~200 kN of drag that is no engine to fly on, but it is the only
    energy a glider can add: a minute and a half of burn stretches the glide by several kilometres -
    more the faster the vehicle still flies (thrust x speed), so it is worth most early and high;
  - the **reaction jets** take over the attitude when all hydraulics are gone (Simulator._rcs_step):
    far too weak to fly an approach with, enough to hold the wings level until an APU is back.  They
    draw on the forward and the aft tanks.

  So a kilogram dumped for the weight or the CG is a kilogram that is missing when the runway turns
  out to be a few kilometres too far, and a pod burnt empty for the range no longer balances the nose.

Managing that load is a procedure, not a switch:

* the dumps and the crossfeed run through lines of limited flow (``DUMP_FWD``, ``DUMP_AFT``,
  ``XFEED_RATE``): a correction takes tens of seconds to minutes and has to be started in time;
* the dump valves are locked below ``DUMP_MIN_AGL`` above the ground and with the landing gear down
  (the propellants are toxic and hypergolic: no plume near the ground or into the wheel wells) - a
  dump that is still running is closed there, a late one is refused;
* every kilogram dumped changes both the weight and the centre of gravity: the forward tank is the
  only ballast against a payload in the aft of the bay, the aft tanks the only one against a heavy
  nose, and the aft dump drains both pods at the same rate, so a lateral imbalance is levelled with
  the crossfeed, not with the dump;
* ``MAX_LANDING``: above it the landing is an overweight one - faster, with more energy into the
  wheel brakes (``BRAKE_REF``: brake heat, fade, the fuse plugs);
* a payload brought back (``payload``) cannot be dumped at all.

The jet ferry (sim/engines.py) adds two fuel tanks in the payload bay, one ahead of and one behind the
centre of gravity.  Fed from both they empty together and the CG stays where it is; with the feed
selector on one tank (the pilot's choice, or a feed valve that has failed shut) the burn moves the CG,
and a transfer pump moves fuel between the two.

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
APU_HOT_FAIL = 45.0       # s an overheating unit (sim/incidents.py apu_hot) survives running ...
APU_COOL = 30.0           # ... and how long it has to stay shut down to be usable again
RATE_BY_SYSTEMS = (0.0, 0.45, 0.8, 1.0)     # surface rate capability with 0 / 1 / 2 / 3 hydraulic systems

# tanks: capacity, nominal load (kg) and position relative to the nominal CG (m; x forward, y right)
TANKS = {
    "fwd": {"cap": 4200.0, "nom": 600.0, "x": 13.2, "y": 0.0},
    "aft_l": {"cap": 6000.0, "nom": 900.0, "x": -11.4, "y": -2.6},
    "aft_r": {"cap": 6000.0, "nom": 900.0, "x": -11.4, "y": 2.6},
}
DUMP_FWD = 30.0            # kg/s through the forward dump (the RCS jets fired in opposing pairs) - several times
                           # the real flow, so that a dump fits into the minutes a flight here lasts, but slow
                           # enough that it has to be started in time
DUMP_AFT = 40.0            # kg/s through the aft dump, both pods together (each pod half of it)
XFEED_RATE = 25.0          # kg/s from one pod to the other (same remark)
DUMP_MIN_AGL = 1500.0      # m above the ground: below it, and with the gear down, the dump valves are locked
MAX_LANDING = 104000.0     # kg: maximum landing weight (the Orbiter's 230 000 lb)
# OMS engines: one per aft pod, each burning its own pod's propellant
OMS_T = 26700.0            # N: vacuum thrust of one engine
OMS_FLOW = OMS_T / (316.0 * 9.80665)    # kg/s of one engine (specific impulse 316 s): 8.6 kg/s
OMS_PODS = ("aft_l", "aft_r")
# reaction jets as the attitude backup without hydraulics: moment authority about the body axes [N m]
# (aft jets 3.87 kN at ~3.5 m for roll, forward + aft jets at ~12 m for pitch and yaw) and the flow at
# full demand on one axis [kg/s]
RCS_M = (27000.0, 140000.0, 140000.0)
RCS_FLOW = 2.8
PROP_LEAK = 7.0            # kg/s out of a leaking propellant tank (sim/incidents.py prop_leak)
JET_LEAK = 3.5             # kg/s out of a leaking jet-fuel tank (jet_leak)
PAYLOAD_X = -3.2           # m: a payload sits in the aft half of the bay
JET_CAP = 9500.0           # kg of jet fuel of the powered orbiter (sim/engines.py; empty in an unpowered flight) ...
JET_X = {"f": 3.0, "a": -5.0}   # ... in two bay tanks of JET_CAP / 2, ahead of and behind the CG [m]: fed from both
                           # their common centre is 1 m aft of the CG (unloads the nose wheel for the
                           # rotation) and the CG creeps forward ~9 cm as they empty together
JET_XFER = 20.0            # kg/s of the transfer pump between the two
JET_LOW = 1200.0           # kg: low-fuel caution (~4 min at cruise thrust)
FEEDS = ("both", "fwd", "aft")
CG_X_LIMIT = (-0.22, 0.25)  # allowed CG travel from nominal along x (aft, forward) [m]
CG_Y_LIMIT = 0.035          # ... and sideways (the Orbiter's limit is +-1.5 in)
# wheel brakes: heat taken up as a fraction of BRAKE_REF.  The four carbon brakes are good for ~110 MJ each;
# a landing at the nominal weight with the drag chute and braking from ~140 kt puts 30-45 % of BRAKE_REF into
# them, a heavy one braked from the touchdown without the chute goes past it.
BRAKE_REF = 300.0e6        # J: brake heat = 1.0 (the limit of full effectiveness)
BRAKE_FADE = (1.0, 1.6)    # heat where the brakes begin to fade ... and where only FADE_MIN of them is left
BRAKE_FADE_MIN = 0.35
BRAKE_FUSE = 1.45          # heat at which the wheel fuse plugs let the tyres down after the stop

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
# duration at APU_REF (None = the mission load above, or full tanks when no duration is given); tanks: kg;
# payload: kg brought back in the bay.
# The low loads are a management task, not a dead end: left alone the weakest unit runs dry about three
# quarters of the way and the second is nearly empty at the stop, the first always outlasts the flight (even
# one a quarter longer than estimated); shutting a unit down in the quiet part of the flight keeps all
# three for the landing.
# The off-nominal tank loads are scaled down for short flights (``_scale``): what has to be dumped or moved
# must fit into the time above DUMP_MIN_AGL, and a flight that starts on the approach has almost none.
PRESETS = {
    "nominal": {"apu": None, "tanks": {}},
    "apu_low": {"apu": (1.25, 0.85, 0.5), "tanks": {}},
    "cg_fwd": {"apu": None, "tanks": {"fwd": 3600.0}},
    "lateral": {"apu": None, "tanks": {"aft_l": 2300.0, "aft_r": 300.0}},
    "heavy": {"apu": (1.4, 1.0, 0.7), "tanks": {"fwd": 2600.0, "aft_l": 3400.0, "aft_r": 1500.0}},
    # a satellite brought back: beyond the aft limit and over the landing weight until the aft pods are dumped -
    # and the forward tank is now the ballast that must stay
    "payload": {"apu": None, "tanks": {"aft_l": 1300.0, "aft_r": 900.0}, "payload": 8000.0},
}


def oms_lapse(p_amb: float) -> float:
    """Thrust of an OMS engine in air of pressure p_amb [Pa] as a fraction of its vacuum thrust: the
    nozzle (area ratio 55) is over-expanded anywhere in the atmosphere, its flow separates and the back
    pressure works on the exit - nearly all of the thrust above 20 km, half of it below 7 km."""
    return 1.0 - 0.5 * min(1.0, max(p_amb, 0.0) / 40000.0)


def _scale(minutes):
    """Share of a preset's off-nominal load given to a flight of this expected length."""
    if minutes is None:
        return 1.0
    return max(0.3, min(1.0, (float(minutes) - 1.0) / 3.5))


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
        k = _scale(minutes)
        self.tank = {n: float(t["nom"] + k * (p["tanks"].get(n, t["nom"]) - t["nom"])) for n, t in TANKS.items()}
        self.payload = float(k * p.get("payload", 0.0))
        self.dump_fwd = False
        self.dump_aft = False
        self.xfeed = 0                            # +1: left pod -> right pod, -1: right -> left
        self.dump_ok = True                       # dump valves free (above DUMP_MIN_AGL, gear up)
        self.dumped = 0.0                         # kg dumped in this flight
        # OMS engines (switch, thrust [N] of each, propellant burnt), the reaction-jet backup, leaks
        self.oms = False
        self.oms_thrust = [0.0, 0.0]
        self.oms_burnt = 0.0
        self.oms_ok = True                        # interlock: airborne (Simulator.step)
        self.rcs_on = False                       # the jets are holding the attitude (no hydraulics)
        self.rcs_burnt = 0.0
        self.tank_leak = {}                       # tank -> kg/s (sim/incidents.py prop_leak)
        self.leaked = 0.0
        self.payload_x = PAYLOAD_X                # where the payload sits (shift: it has moved)
        self.apu_hot = [None, None, None]         # an overheating unit: [s run hot, s cooling]
        self.jet_leak = None                      # 'f' | 'a': that jet tank leaks
        self.demand = 0.0                         # hydraulic demand 0..1 (filtered)
        self.burn = 0.0                           # total APU fuel flow [kg/s]
        self.events = []
        self._low = [False, False, False]
        self._dead = [f <= 0.0 for f in fuel]
        self._cg_out = False
        self._heavy = self.mass_of(self.tank, self.payload) > MAX_LANDING
        # incidents (sim/incidents.py): fuel-flow factor of a leaking tank (1 = tight), and a unit that
        # has failed and cannot be started again (like a dry tank, but the tank display keeps its fuel)
        self.apu_leak = [1.0, 1.0, 1.0]
        self.apu_failed = [False, False, False]
        self.flow = [0.0, 0.0, 0.0]                 # fuel flow of each unit [kg/s]
        # jet fuel of the powered orbiter: zero (and out of every sum below) unless set_jet() fills it
        self.jet_t = {"f": 0.0, "a": 0.0}
        self.jet_cap = 0.0
        self.feed = "both"                          # feed selector: both tanks | fwd | aft
        self.feed_fault = None                      # 'f' | 'a': that tank's feed valve has failed shut
        self.xfer = 0                               # transfer pump: +1 forward tank -> aft tank, -1 aft -> forward
        self._jet_low = False
        self._starved = False
        # wheel brakes: heat as a fraction of BRAKE_REF
        self.brake_heat = 0.0
        self._brake_ev = 0

    # ------------------------------------------------------------------ jet fuel
    @property
    def jet(self) -> float:
        return self.jet_t["f"] + self.jet_t["a"]

    def set_jet(self, kg: float, cap: float = JET_CAP):
        """Fill the jet tanks for a powered flight (sim/engines.py): the same in both."""
        self.jet_cap = float(cap)
        kg = float(min(max(kg, 0.0), cap))
        self.jet_t = {"f": 0.5 * kg, "a": 0.5 * kg}
        self._jet_low = kg < JET_LOW
        self._starved = False

    def _feeding(self):
        """Tanks the engines can draw from: the selector's, less one whose feed valve has failed."""
        ks = {"both": ("f", "a"), "fwd": ("f",), "aft": ("a",)}[self.feed]
        return [k for k in ks if k != self.feed_fault]

    @property
    def jet_usable(self) -> float:
        """Fuel the engines can reach right now."""
        return sum(self.jet_t[k] for k in self._feeding()) if self.jet_cap > 0.0 else 0.0

    def burn_jet(self, kg: float):
        if self.jet_cap <= 0.0 or kg <= 0.0:
            return
        ks = [k for k in self._feeding() if self.jet_t[k] > 0.0]
        # from both tanks alike while both have fuel (the CG then stays put), the rest from the one that has
        for _ in range(2):
            if not ks or kg <= 0.0:
                break
            part = kg / len(ks)
            kg = 0.0
            for k in list(ks):
                q = min(part, self.jet_t[k])
                self.jet_t[k] -= q
                kg += part - q
                if self.jet_t[k] <= 0.0:
                    ks.remove(k)
        if self.jet < JET_LOW and not self._jet_low:
            self._jet_low = True
            self.events.append(("warn", f"jet fuel low: {self.jet:.0f} kg"))
        starved = self.jet_usable <= 0.0 and self.jet > 1.0
        if starved and not self._starved:
            self.events.append(("error", f"fuel starvation: the feeding tank is empty, {self.jet:.0f} kg left in the other"))
        self._starved = starved

    def command(self, msg: dict):
        """Pilot's switches: apu [on|None x3], dump_fwd, dump_aft (bool), xfeed (-1 | 0 | 1); jet ferry:
        feed ('both' | 'fwd' | 'aft'), xfer (-1 | 0 | 1)."""
        apu = msg.get("apu")
        if isinstance(apu, (list, tuple)):
            for i, v in enumerate(apu[:3]):
                if v is not None:
                    self.apu_on[i] = bool(v)
        if msg.get("oms") is not None:
            want = bool(msg["oms"])
            if want and not self.oms_ok:
                self.events.append(("warn", "OMS ignition inhibited: on the ground"))
            elif want and not any(self.tank[k] > 0.0 for k in OMS_PODS):
                self.events.append(("warn", "OMS ignition: no propellant in the aft pods"))
            elif want != self.oms:
                self.oms = want
                self.events.append(("info", f"OMS engines on: {self.tank['aft_l'] + self.tank['aft_r']:.0f} kg in the aft pods"
                                    if want else f"OMS engines off: {self.oms_burnt:.0f} kg burnt"))
        for key in ("dump_fwd", "dump_aft"):
            if msg.get(key) is None:
                continue
            want = bool(msg[key])
            if want and not self.dump_ok:
                self.events.append(("warn", "dump valves locked: below the dump floor or gear down"))
                continue
            setattr(self, key, want)
        if msg.get("xfeed") is not None:
            self.xfeed = max(-1, min(1, int(msg["xfeed"])))
        if self.jet_cap > 0.0:
            if msg.get("feed") in FEEDS and msg["feed"] != self.feed:
                self.feed = msg["feed"]
                self.events.append(("info", f"fuel feed -> {self.feed}"))
            if msg.get("xfer") is not None:
                self.xfer = max(-1, min(1, int(msg["xfer"])))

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

    def mass_of(self, tank, payload=0.0, jet=0.0) -> float:
        return self.dry + sum(tank.values()) + payload + jet

    @property
    def mass(self) -> float:
        m = self.dry + sum(self.tank.values())
        if self.payload > 0.0:
            m += self.payload
        return m + self.jet if self.jet > 0.0 else m

    @property
    def cg(self):
        """CG offset from nominal in the body frame (x forward, y right) [m]."""
        m = self.mass
        dx = sum((self.tank[k] - t["nom"]) * t["x"] for k, t in TANKS.items())
        if self.payload > 0.0:
            dx += self.payload * self.payload_x
        if self.jet > 0.0:
            dx += self.jet_t["f"] * JET_X["f"] + self.jet_t["a"] * JET_X["a"]
        dx /= m
        dy = sum((self.tank[k] - t["nom"]) * t["y"] for k, t in TANKS.items()) / m
        return dx, dy

    @property
    def nominal(self) -> bool:
        return (all(abs(self.tank[k] - t["nom"]) < 1e-6 for k, t in TANKS.items())
                and not (self.dump_fwd or self.dump_aft or self.xfeed or self.oms or self.tank_leak)
                and self.jet <= 0.0 and self.payload <= 0.0)

    def cg_state(self) -> str:
        dx, dy = self.cg
        if dx > CG_X_LIMIT[1]:
            return "fwd"
        if dx < CG_X_LIMIT[0]:
            return "aft"
        if abs(dy) > CG_Y_LIMIT:
            return "left" if dy < 0 else "right"
        return "ok"

    @property
    def brake_factor(self) -> float:
        """What is left of the wheel brakes at their present heat (1 = all of it)."""
        lo, hi = BRAKE_FADE
        f = min(max((self.brake_heat - lo) / (hi - lo), 0.0), 1.0)
        return 1.0 - (1.0 - BRAKE_FADE_MIN) * f

    def brake_energy(self, joules: float):
        """Heat put into the wheel brakes in this step (Simulator.step: brake force x speed)."""
        if joules <= 0.0:
            return
        self.brake_heat += joules / BRAKE_REF
        lvl = 2 if self.brake_heat >= BRAKE_FADE[0] else 1 if self.brake_heat >= 0.8 else 0
        if lvl > self._brake_ev:
            self._brake_ev = lvl
            self.events.append(("warn", f"brakes hot: {self.brake_heat * 100:.0f}% of the brake energy limit") if lvl == 1 else
                               ("error", f"brake energy limit exceeded ({self.brake_heat * 100:.0f}%): the brakes are fading"))

    # ------------------------------------------------------------------ time step
    def rcs_use(self, dt: float, duty: float) -> float:
        """The reaction jets fired with ``duty`` (sum of the three axes' demands, each 0..1) for dt: the
        propellant comes out of the forward tank and the two aft tanks alike.  Returns the share of the
        demand the tanks could feed (0: empty)."""
        ks = [k for k in TANKS if self.tank[k] > 0.0]
        self.rcs_on = bool(ks) and duty > 0.0
        if not ks or duty <= 0.0:
            return 0.0 if not ks else 1.0
        q = RCS_FLOW * duty * dt / len(ks)
        for k in ks:
            d = min(q, self.tank[k])
            self.tank[k] -= d
            self.rcs_burnt += d
        return len(ks) / len(TANKS)

    def step(self, dt: float, demand: float, agl: float | None = None, gear_down: bool = False,
             p_amb: float = 0.0, airborne: bool = True):
        """demand: hydraulic demand 0..1 (how hard the surfaces are being moved); agl [m] and the gear
        command decide whether the dump valves are free (None: always, the legacy caller); p_amb [Pa]
        and airborne: for the OMS engines."""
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
            hot = self.apu_hot[i]
            if hot is not None and (self.apu_failed[i] or self.apu_fuel[i] <= 0.0):
                self.apu_hot[i] = hot = None           # (a unit that cannot run again has nothing left to cool for)
            if hot is not None:
                # an overheating unit: left running it fails for good, shut down it cools and can run again
                if running[i]:
                    hot[0] += dt
                    hot[1] = 0.0
                    if hot[0] >= APU_HOT_FAIL:
                        self.apu_hot[i] = None
                        self.apu_on[i] = False
                        self.apu_failed[i] = True
                        running[i] = False
                        self.events.append(("error", f"APU {i + 1} overheated and seized - hydraulic system {i + 1} lost"))
                else:
                    hot[1] += dt
                    if hot[1] >= APU_COOL and not self.apu_failed[i]:
                        self.apu_hot[i] = None
                        self.events.append(("info", f"APU {i + 1} cooled down - restart possible"))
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
        # propellant: the dump valves are locked low down and with the gear down
        ok = agl is None or (agl >= DUMP_MIN_AGL and not gear_down)
        if not ok and (self.dump_fwd or self.dump_aft):
            self.dump_fwd = self.dump_aft = False
            self.events.append(("warn", f"dump valves closed and locked: {'gear down' if gear_down else f'below {DUMP_MIN_AGL:.0f} m'}"
                                        f" - {self.mass / 1000.0:.1f} t on board"))
        self.dump_ok = ok
        m0 = sum(self.tank.values())
        if self.dump_fwd:
            self.tank["fwd"] = max(0.0, self.tank["fwd"] - DUMP_FWD * dt)
            if self.tank["fwd"] <= 0.0:
                self.dump_fwd = False
                self.events.append(("info", "forward RCS dump complete: tank empty"))
        if self.dump_aft:
            for k in ("aft_l", "aft_r"):
                self.tank[k] = max(0.0, self.tank[k] - 0.5 * DUMP_AFT * dt)
            if self.tank["aft_l"] <= 0.0 and self.tank["aft_r"] <= 0.0:
                self.dump_aft = False
                self.events.append(("info", "aft propellant dump complete: tanks empty"))
        self.dumped += m0 - sum(self.tank.values())
        # a leaking tank: until it is empty (dumping it or pumping it over to the other pod gets there sooner)
        for k in list(self.tank_leak):
            q = min(self.tank_leak[k] * dt, self.tank[k])
            self.tank[k] -= q
            self.leaked += q
            if self.tank[k] <= 0.0:
                del self.tank_leak[k]
                self.events.append(("info", f"propellant leak over: {k} tank empty"))
        # OMS engines: each burns its own pod
        self.oms_ok = bool(airborne)
        if self.oms and not airborne:
            self.oms = False
            self.events.append(("info", f"OMS engines off (on the ground): {self.oms_burnt:.0f} kg burnt"))
        self.oms_thrust = [0.0, 0.0]
        if self.oms:
            lap = oms_lapse(p_amb)
            for i, k in enumerate(OMS_PODS):
                q = min(OMS_FLOW * dt, self.tank[k])
                if q <= 0.0:
                    continue
                self.tank[k] -= q
                self.oms_burnt += q
                self.oms_thrust[i] = OMS_T * lap * q / (OMS_FLOW * dt)
            if not any(self.tank[k] > 0.0 for k in OMS_PODS):
                self.oms = False
                self.events.append(("warn", f"OMS engines out: aft pods empty ({self.oms_burnt:.0f} kg burnt)"))
        if self.jet_leak is not None and self.jet_cap > 0.0:
            k = self.jet_leak
            self.jet_t[k] = max(0.0, self.jet_t[k] - JET_LEAK * dt)
            if self.jet_t[k] <= 0.0:
                self.jet_leak = None
                self.events.append(("info", f"fuel leak over: {'forward' if k == 'f' else 'aft'} fuel tank empty"))
        if self.xfeed:
            src, dst = ("aft_l", "aft_r") if self.xfeed > 0 else ("aft_r", "aft_l")
            q = min(XFEED_RATE * dt, self.tank[src], TANKS[dst]["cap"] - self.tank[dst])
            self.tank[src] -= q
            self.tank[dst] += q
            if q <= 0.0:
                self.xfeed = 0
                self.events.append(("info", "crossfeed closed: source tank empty or destination full"))
        if self.xfer and self.jet_cap > 0.0:
            src, dst = ("f", "a") if self.xfer > 0 else ("a", "f")
            q = min(JET_XFER * dt, self.jet_t[src], 0.5 * self.jet_cap - self.jet_t[dst])
            self.jet_t[src] -= q
            self.jet_t[dst] += q
            if q <= 0.0:
                self.xfer = 0
                self.events.append(("info", "fuel transfer stopped: source tank empty or destination full"))
        out = self.cg_state() != "ok"
        if out != self._cg_out:
            self._cg_out = out
            dx, dy = self.cg
            self.events.append(("warn", f"CG out of limits: {dx:+.2f} m along, {dy:+.3f} m across") if out
                               else ("info", "CG back within limits"))
        heavy = self.mass - self.jet > MAX_LANDING
        if self._heavy and not heavy:
            self.events.append(("info", f"below the maximum landing weight: {(self.mass - self.jet) / 1000.0:.1f} t"))
        self._heavy = heavy

    def drain_events(self):
        ev, self.events = self.events, []
        return ev

    # ------------------------------------------------------------------ telemetry
    def telemetry(self) -> dict:
        dx, dy = self.cg
        out = self._telemetry(dx, dy)
        if self.jet_cap > 0.0:
            out["jet"] = {"fuel": self.jet, "cap": self.jet_cap, "low": bool(self.jet < JET_LOW),
                          "tanks": dict(self.jet_t), "cap_t": 0.5 * self.jet_cap, "feed": self.feed,
                          "feed_fault": self.feed_fault, "xfer": int(self.xfer), "usable": self.jet_usable,
                          "leak": self.jet_leak}
        return out

    def _moves(self, m):
        """How the CG moves per second with each valve open (x, y) [m/s]: the arrows of the CG plot."""
        return {"oms": [-2.0 * OMS_FLOW * TANKS["aft_l"]["x"] / m, 0.0],
                "dump_fwd": [-DUMP_FWD * TANKS["fwd"]["x"] / m, 0.0],
                "dump_aft": [-DUMP_AFT * TANKS["aft_l"]["x"] / m, 0.0],
                "xfeed": [0.0, XFEED_RATE * (TANKS["aft_r"]["y"] - TANKS["aft_l"]["y"]) / m],
                "xfer": [JET_XFER * (JET_X["a"] - JET_X["f"]) / m, 0.0]}

    def _telemetry(self, dx, dy) -> dict:
        m = self.mass
        return {
            "preset": self.preset,
            "apu": [{"fuel": self.apu_fuel[i], "pct": 100.0 * self.apu_fuel[i] / APU_CAP, "on": bool(self.apu_on[i]),
                     "p": self.apu_p[i], "dead": bool(self.apu_fuel[i] <= 0.0 or self.apu_failed[i]),
                     "failed": bool(self.apu_failed[i]), "leak": bool(self.apu_leak[i] > 1.0),
                     # overheating: seconds left before it seizes (running) / until it has cooled (shut down)
                     "hot": (None if self.apu_hot[i] is None else
                             {"left": APU_HOT_FAIL - self.apu_hot[i][0], "cool": APU_COOL - self.apu_hot[i][1]}),
                     # minutes left at the present flow of this unit
                     "min": (self.apu_fuel[i] / max(self.flow[i] or self.burn / max(sum(
                                 1 for j in range(3) if self.apu_on[j] and self.apu_fuel[j] > 0.0
                                 and not self.apu_failed[j]), 1), 1e-6) / 60.0
                             if self.apu_on[i] and self.apu_fuel[i] > 0.0 and not self.apu_failed[i] else None)}
                    for i in range(3)],
            "hyd": self.systems, "rate": self.rate_factor, "demand": self.demand, "burn": self.burn * 60.0,
            "tank": dict(self.tank), "cap": {k: t["cap"] for k, t in TANKS.items()},
            "nom": {k: t["nom"] for k, t in TANKS.items()},
            "dump_fwd": bool(self.dump_fwd), "dump_aft": bool(self.dump_aft), "xfeed": int(self.xfeed),
            # the dump valves: free or locked, the floor [m above the ground], the flows [kg/s]
            "dump_ok": bool(self.dump_ok), "dump_floor": DUMP_MIN_AGL,
            "rates": {"dump_fwd": DUMP_FWD, "dump_aft": DUMP_AFT, "xfeed": XFEED_RATE, "xfer": JET_XFER},
            "dumped": self.dumped, "payload": self.payload,
            # the OMS engines (thrust [kN] of each, seconds of burn left in each pod) and the reaction-jet backup
            "oms": {"on": bool(self.oms), "ok": bool(self.oms_ok), "thrust": [round(t / 1000.0, 1) for t in self.oms_thrust],
                    "left": [self.tank[k] / OMS_FLOW for k in OMS_PODS], "burnt": self.oms_burnt, "flow": OMS_FLOW},
            "rcs": {"on": bool(self.rcs_on), "burnt": self.rcs_burnt},
            "leak": sorted(self.tank_leak), "leaked": self.leaked,
            # landing weight (the jet fuel left is not counted: it is burnt or cut off before the landing)
            "mass": m, "mass_ldg": m - self.jet, "mass_max": MAX_LANDING, "heavy": bool(m - self.jet > MAX_LANDING),
            "cg": {"x": dx, "y": dy, "state": self.cg_state(), "x_lim": list(CG_X_LIMIT), "y_lim": CG_Y_LIMIT,
                   "moves": self._moves(m)},
            "brake": {"heat": self.brake_heat, "factor": self.brake_factor, "fuse": BRAKE_FUSE},
        }
