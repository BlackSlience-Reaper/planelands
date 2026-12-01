"""Things in the air around the flight (flight-simulator mode): weather and traffic with a place on the map.

Unlike the failures of sim/incidents.py these can be seen coming and flown around - at a price in energy
or fuel - or flown through at a price in airframe:

    cell      a thunderstorm cell between the vehicle and where it is going (reported by the tower's weather
              radar at the start, drawn on the radar scope, drifting with the wind).  Inside the cloud:
              severe turbulence, an updraft in the core and downdrafts on the flanks, lightning, hail in
              the core (airframe damage growing with the airspeed, the windshield in the end), and rain or
              hail swallowed by a running jet engine puts it out.  Under the base: the rain shaft's
              downdraft.  Above the tops: only a little turbulence - a glider still high up passes over it.
    shear     a microburst on final: the headwind rises, then the air sinks and the wind comes round to the
              tail - airspeed and height lost low down, where a glider cannot go around.
    traffic   an airliner crossing at the vehicle's level on a collision course (only for a pilot flying by
              hand): a traffic call, then a resolution - turn to pass behind it.  A near miss is its wake
              (a jolt and some airframe damage), less than 70 m the end of both.

Owned and stepped by the Simulator; the draws and the log are the incidents' (sim/incidents.py), the forcing
goes into the wind model (haz_turb, haz_draft, haz_wind).  Nothing here exists in a flight without incidents.
"""
from __future__ import annotations

import math

import numpy as np

KT = 1.0 / 0.514444
CELL_STRIKES = 2             # lightning strikes one flight can collect in the cells
CELL_LIGHTNING = 1.4         # strikes per minute in the middle of a cell
CELL_HAIL = 0.3              # %/s of airframe damage in the hail core at 200 m/s
CELL_INGEST = 1.5            # flame-outs per minute of a jet engine in the core
SHEAR_S = (5.0, 12.0, 20.0, 32.0)    # s: headwind built / sink over, tailwind built / tailwind held / gone
CELL_BASE, CELL_THICK = 1200.0, 8000.0    # m above the runway: the cloud layer the display gives a flight with a cell
TRAFFIC_T = 40.0             # s from the traffic call to the closest point of approach
TRAFFIC_V = 235.0            # m/s: an airliner in the cruise
TRAFFIC_HIT = 70.0           # m: closer than this is a collision
TRAFFIC_NEAR = (450.0, 120.0)        # m horizontally and vertically: a near miss (the wake)


def _ss(a, b, x):
    t = min(1.0, max(0.0, (x - a) / (b - a)))
    return t * t * (3.0 - 2.0 * t)


class Hazards:
    def __init__(self, sim):
        self.sim = sim
        self.reset()

    def reset(self):
        self.cells = []
        self.shear = None            # {state: armed | on | done, amp, t0, d (unit, landing direction)}
        self.traffic = None          # {state: armed | on | done, p, v, t0, ra, turn, min, near}
        self._strikes = 0
        self._hail = 0.0
        self._wake = 0.0
        self._turb = 0.0
        w = self.sim.wind
        w.haz_turb = w.haz_draft = 0.0
        w.haz_wind = np.zeros(3)

    # ------------------------------------------------------------------ set-up (sim/incidents.py)
    def _target(self):
        """Where the flight is going right now (E, N): the exit point of a departure, the gate of a jet
        ferry, else the runway."""
        sim = self.sim
        if sim._pw_flying():
            if sim.pw.get("mode") == "depart":
                return np.array(sim.pw["exit"], float)
            return np.array(sim.pwg.gate, float)
        return np.array(sim.rw.get("center_en", [0.0, 0.0]), float)

    def add_cell(self, rng, forced=False):
        """A cell ahead on the way to the target, far enough out that it can still be flown around.
        Returns it, or None when the flight is too short for one."""
        sim = self.sim
        tgt, p0 = self._target(), sim.x[0:2].copy()
        v = p0 - tgt
        D = float(np.linalg.norm(v))
        R = 5000.0 + 4000.0 * rng.random()
        # (a glider: where it will be down in the cloud by then - below 9 km from some 25 km out - with the last
        # 7 km to the runway left clear; under power: anywhere on the cruise)
        if sim._pw_flying():
            lo, hi = 13000.0 + R, min(70000.0, D - R - 9000.0)
        else:
            lo, hi = 7000.0 + R, min(25000.0, D - R - 9000.0)
        u1, u2 = rng.random(), rng.random()
        if hi <= lo:
            if not forced or D < 3000.0:
                return None
            lo = hi = max(0.5 * D, R)
        u = v / max(D, 1.0)
        c = tgt + u * (lo + (hi - lo) * u1) + np.array([u[1], -u[0]]) * (u2 - 0.5) * 1.5 * R
        w = sim.wind.steady(3000.0)[0:2] * 0.6          # the cell drifts with the wind at the steering level
        base = float(sim.geo.world["runway"].get("elevation", 0.0)) + CELL_BASE
        cell = {"id": len(self.cells) + 1, "c": c, "r": R, "top": base + CELL_THICK, "base": base, "v": w, "in": 0.0,
                "hit": False, "ingest": False}
        self.cells.append(cell)
        return cell

    def arm_shear(self, amp):
        if self.shear is None:
            self.shear = {"state": "armed", "amp": float(amp), "t0": 0.0, "d": None}
            return True
        return False

    def arm_traffic(self):
        if self.traffic is None:
            self.traffic = {"state": "armed"}
            return True
        return False

    # ------------------------------------------------------------------ time step
    def step(self, dt):
        sim = self.sim
        w = sim.wind
        if sim.status == "CRASHED" or (not self.cells and self.shear is None and self.traffic is None and self._wake <= 0.0):
            if self._turb > 0.0 or w.haz_draft != 0.0:
                self._turb = w.haz_turb = w.haz_draft = 0.0
                w.haz_wind = np.zeros(3)
            return
        o = sim.obs
        airborne = sim.status == "FLIGHT" and not any(sim.gear.wow)
        turb, draft = self._cells(dt, o, airborne)
        wind = np.zeros(3)
        if self.shear is not None and self.shear["state"] != "done":
            d2, wind = self._shear(o, airborne)
            draft += d2
        if self.traffic is not None and self.traffic["state"] != "done":
            self._traffic(dt, o, airborne)
        if self._wake > 0.0:
            self._wake -= dt
            turb = max(turb, 1.0)
        self._turb += (turb - self._turb) * min(1.0, dt / 1.0)
        w.haz_turb = self._turb
        w.haz_draft += (draft - w.haz_draft) * min(1.0, dt / 1.5)
        w.haz_wind = wind

    def _cells(self, dt, o, airborne):
        sim, inc = self.sim, self.sim.inc
        turb = draft = 0.0
        pos = sim.x
        for c in self.cells:
            c["c"] = c["c"] + c["v"] * dt
            d = math.hypot(pos[0] - c["c"][0], pos[1] - c["c"][1])
            I = 1.0 - _ss(0.45 * c["r"], c["r"], d)
            core = _ss(0.45, 0.85, 1.0 - d / c["r"])
            alt = float(pos[2])
            if alt > c["top"]:
                I *= 0.3 * math.exp(-(alt - c["top"]) / 1500.0)
                zone = "over"
            else:
                zone = "in" if alt > c["base"] else "under"
            c["in"] = I if zone != "over" else 0.0
            if I <= 0.0 or not airborne:
                continue
            if zone == "in":
                turb = max(turb, 0.95 * I)
                draft += I * (13.0 * core - 5.0 * (1.0 - core))
            elif zone == "under":
                turb = max(turb, 0.55 * I)
                draft -= 6.0 * I * min(1.0, o["agl"] / 400.0)
            else:
                turb = max(turb, I)
                continue
            if I > 0.3 and not c["hit"]:
                c["hit"] = True
                inc._log("cell", "warn", f"in the thunderstorm cell at {alt:.0f} m, {o['eas'] * KT:.0f} KEAS: severe turbulence"
                                         + (", hail and lightning in the core" if zone == "in" else ", downdraft under the base"),
                         "flew through a thunderstorm cell")
            if zone != "in":
                continue
            if self._strikes < CELL_STRIKES and inc.rng.random() < CELL_LIGHTNING / 60.0 * I * dt:
                self._strikes += 1
                inc._lightning()
            if core > 0.3:
                h = CELL_HAIL * core * (o["V"] / 200.0) ** 2 * dt
                if self._hail <= 0.0:
                    inc._log("hail", "warn", f"hail in the storm core at {o['eas'] * KT:.0f} KEAS: the nose and the wing "
                                             f"leading edges are taking damage - slow down or get out", "hail")
                self._hail += h
                inc.damage(h, "hail", {"nose": 1.0, "wing_l": 0.6, "wing_r": 0.6})
                if self._hail > 4.0 and not inc.windshield:
                    inc.windshield = True
                    inc.crack = int(inc.rng.integers(1, 2 ** 31 - 1))
                    sim.event("warn", "hail: windshield cracked")
                if not c["ingest"] and inc._running_engines() and inc.rng.random() < CELL_INGEST / 60.0 * core * dt:
                    c["ingest"] = True
                    inc._flameout()
        return turb, draft

    def _shear(self, o, airborne):
        """The microburst: armed until the vehicle is on final between 900 and 350 m, then a fixed sequence
        along the landing direction d: head wind (-d), sink, tail wind (+d)."""
        sim, s = self.sim, self.shear
        if s["state"] == "armed":
            end = sim.landing_end()
            if end is None or not airborne or sim._pw_flying():
                return 0.0, np.zeros(3)
            rel = sim.x[0:2] - end.thr
            along, cross = float(rel @ end.d), float(rel @ np.array([end.d[1], -end.d[0]]))
            if not (-9000.0 < along < -2200.0 and abs(cross) < 1200.0 and 350.0 < o["agl_gear"] < 900.0 and sim.x[5] < -5.0):
                return 0.0, np.zeros(3)
            s.update(state="on", t0=sim.t, d=np.array(end.d, float))
            sim.inc._log("shear", "error", f"wind shear on final at {o['agl_gear']:.0f} m: microburst - the headwind rises "
                                           f"{s['amp']:.0f} m/s, then sink and a tailwind", "microburst on final")
        t, A = sim.t - s["t0"], s["amp"]
        a, b, c, e = SHEAR_S
        if t >= e or any(sim.gear.wow):
            s["state"] = "done"
            return 0.0, np.zeros(3)
        # wind along the landing direction (+ = tailwind) and the vertical draft
        if t < a:
            u, wz, ph = -A * _ss(0.0, a, t), 0.0, "head"
        elif t < b:
            k = _ss(a, b, t)
            u, wz, ph = -A * (1.0 - k) + A * k, -0.75 * A * math.sin(math.pi * (t - a) / (b - a)), "sink"
        else:
            u, wz, ph = A * (1.0 - _ss(c, e, t)), 0.0, "tail"
        s["phase"] = ph
        return wz, np.array([u * s["d"][0], u * s["d"][1], 0.0])

    def _traffic(self, dt, o, airborne):
        sim, inc, tr = self.sim, self.sim.inc, self.traffic
        pos, vel = sim.x[0:3], sim.x[3:6]
        if tr["state"] == "armed":
            if not (airborne and sim.mode == "MANUAL" and o["agl"] > 2500.0 and o["V"] > 110.0):
                return
            end = sim.landing_end()
            if end is not None and not sim._pw_flying() and np.linalg.norm(pos[0:2] - end.thr) < 16000.0:
                return                                  # on the approach: the tower keeps everybody else away
            T = TRAFFIC_T
            cpa = pos + vel * T
            if cpa[2] - sim.terrain.height(cpa[0], cpa[1]) < 1800.0:
                return
            side = 1.0 if inc.rng.random() < 0.5 else -1.0          # +1: it comes from the left, crossing to the right
            th = math.atan2(vel[0], vel[1]) + side * math.radians(60.0 + 60.0 * inc.rng.random())
            v = np.array([math.sin(th) * TRAFFIC_V, math.cos(th) * TRAFFIC_V, 0.0])
            p = cpa - v * T
            rel = p - pos
            brg = (math.degrees(math.atan2(rel[0], rel[1])) - o["track"]) % 360.0
            clock = int(round(brg / 30.0)) % 12 or 12
            tr.update(state="on", p=p, v=v, t0=sim.t, ra=False, turn="left" if side > 0 else "right", min=1e9, near=False,
                      hdg=math.degrees(th) % 360.0)
            # (it flies level where the vehicle will be by then: a glider coming down sees it well below at first)
            lvl = ("at your level" if abs(rel[2]) < 300.0
                   else f"{abs(rel[2]):.0f} m {'below' if rel[2] < 0.0 else 'above'} on your path")
            inc._say("traffic", f"traffic alert - airliner at your {clock} o'clock, {np.linalg.norm(rel[0:2]) / 1000.0:.0f} km, "
                                f"crossing {'left to right' if side > 0 else 'right to left'} {lvl}")
            return
        tr["p"] = tr["p"] + tr["v"] * dt
        left = tr["t0"] + TRAFFIC_T - sim.t
        if not tr["ra"] and left > 0.0:
            # until the resolution it stays a collision course whatever the vehicle's speed does meanwhile (a glider
            # slows down, a climb changes the level): from then on it flies straight and the pilot makes the miss
            tr["p"] = pos + vel * left - tr["v"] * left
        rel, rv = tr["p"] - pos, tr["v"] - vel
        d3, dh, dv = float(np.linalg.norm(rel)), float(np.hypot(rel[0], rel[1])), float(abs(rel[2]))
        tr["min"] = min(tr["min"], d3)
        tc = -float(rel @ rv) / max(float(rv @ rv), 1e-6)
        miss = float(np.linalg.norm(rel + rv * max(tc, 0.0)))
        tr["range"], tr["tcpa"], tr["miss"] = d3, tc, miss
        if not tr["ra"] and 0.0 < tc < 22.0 and miss < 700.0:
            tr["ra"] = True
            sim.event("error", f"TCAS: turn {tr['turn']} - pass behind the traffic ({d3 / 1000.0:.1f} km, {tc:.0f} s)")
        if d3 < TRAFFIC_HIT and airborne:
            inc._log("traffic", "error", "mid-air collision with the crossing traffic", "mid-air collision")
            sim._crash("mid-air collision with the crossing traffic")
            tr["state"] = "done"
            return
        # a near miss: inside the box, told at the closest point (with the distance it really passed at), where its
        # wake is met
        if dh < TRAFFIC_NEAR[0] and dv < TRAFFIC_NEAR[1] and airborne:
            tr["box"] = True
        if not tr["near"] and tr.get("box") and tc <= 0.0:
            tr["near"] = True
            self._wake = 4.0
            inc.damage(2.0 + 3.0 * inc.rng.random(), "wake turbulence", {"wing_l": 1.0, "wing_r": 1.0, "tail": 0.6})
            inc._log("traffic", "error", f"near miss: the traffic passed {tr['min']:.0f} m away - wake turbulence", "near miss with traffic")
        if tc < -4.0 and d3 > 3000.0 or sim.t - tr["t0"] > TRAFFIC_T + 40.0:
            tr["state"] = "done"
            if not tr["near"]:
                inc.log.append({"t": round(sim.t, 2), "id": "traffic", "text": f"traffic passed {tr['min']:.0f} m away"})
                inc._done.add("traffic")
            inc._say("clear", f"traffic clear - it passed {tr['min']:.0f} m from you", "info")

    # ------------------------------------------------------------------ telemetry
    def telemetry(self):
        if not self.cells and self.shear is None and self.traffic is None:
            return None
        s, tr = self.shear, self.traffic
        return {"cells": [{"id": c["id"], "e": float(c["c"][0]), "n": float(c["c"][1]), "r": c["r"], "top": c["top"],
                           "base": c["base"], "in": round(c["in"], 3)} for c in self.cells],
                "shear": (None if s is None or s["state"] != "on" else
                          {"phase": s.get("phase", "head"), "t": self.sim.t - s["t0"], "amp": s["amp"]}),
                "traffic": (None if tr is None or tr["state"] != "on" else
                            {"e": float(tr["p"][0]), "n": float(tr["p"][1]), "alt": float(tr["p"][2]), "hdg": tr["hdg"],
                             "v": TRAFFIC_V, "ra": bool(tr["ra"]), "turn": tr["turn"], "range": tr.get("range"),
                             "tcpa": tr.get("tcpa"), "miss": tr.get("miss"), "near": bool(tr["near"])})}
