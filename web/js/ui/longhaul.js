// Long-haul routes between two landing sites (sim/longhaul.py, shared/sites.json "routes").
//
//   route map     the start dialog's map in the 长线航程 mode: the routes as great circles on a world map
//                 (land mask web/img/world_land.png, tools/build_worldmap.py), azimuthal equidistant around
//                 their middle so a trans-Pacific route is not cut by the date line
//   crossing      when leg 1 (take-off and climb-out at the origin site) is over the simulator holds at the
//                 exit point and sends the cruise it computed (state pw.lh.done).  This page then shows the
//                 ocean crossing time-compressed and asks the simulator for the destination site; the page
//                 reloads for it, and the crossing screen goes on there (sessionStorage) while the new site
//                 loads, then leg 2 starts at the entry point of the destination's map
//                 (FlightSim.startLongArrival).  The crossing can be skipped (Space / Enter / the button).
//   en-route      the crossing is a short decision game: 1-4 events (weather, tankers, engines, propellant ...)
//                 stop the playback until the pilot has chosen (1 / 2 / 3).  What they cost goes into the cruise
//                 handed to leg 2 (s.cruise: time, distance, burn, refuellings, the fuel at the entry point) and
//                 into s.state (propellant, APU fuel, airframe, engines, destination weather, the log).
//
// Everything here is outside the 6-DOF simulation: the cruise is the simulator's own calculation, replayed as
// bookkeeping with the events' costs on top.

const D2R = Math.PI / 180;
const R_EARTH = 6371008.8;
const KEY = 'pl.lh';                 // sessionStorage: the crossing in progress
const clamp = (v, a, b) => Math.min(b, Math.max(a, v));

// ---------------------------------------------------------------------- sphere (as sim/longhaul.py)
export function gcDist(a, b) {
  const p1 = a[0] * D2R, p2 = b[0] * D2R, dl = (b[1] - a[1]) * D2R;
  const h = Math.sin((p2 - p1) / 2) ** 2 + Math.cos(p1) * Math.cos(p2) * Math.sin(dl / 2) ** 2;
  return 2 * R_EARTH * Math.asin(Math.min(1, Math.sqrt(h)));
}
export function gcBearing(a, b) {
  const p1 = a[0] * D2R, p2 = b[0] * D2R, dl = (b[1] - a[1]) * D2R;
  return (Math.atan2(Math.sin(dl) * Math.cos(p2), Math.cos(p1) * Math.sin(p2) - Math.sin(p1) * Math.cos(p2) * Math.cos(dl)) / D2R + 360) % 360;
}
export function gcPoint(a, brg, d) {
  const p1 = a[0] * D2R, l1 = a[1] * D2R, th = brg * D2R, c = d / R_EARTH;
  const p2 = Math.asin(Math.sin(p1) * Math.cos(c) + Math.cos(p1) * Math.sin(c) * Math.cos(th));
  const l2 = l1 + Math.atan2(Math.sin(th) * Math.sin(c) * Math.cos(p1), Math.cos(c) - Math.sin(p1) * Math.sin(p2));
  return [p2 / D2R, ((l2 / D2R + 540) % 360) - 180];
}
export function gcInterp(a, b, f) { const d = gcDist(a, b); return d > 1 ? gcPoint(a, gcBearing(a, b), f * d) : a; }

// ---------------------------------------------------------------------- world map
let landP = null;
/** the land mask: { w, h, m: Uint8Array land fraction 0..255 }, or null when it cannot be read */
export function landMask() {
  if (!landP) {
    landP = new Promise((res) => {
      const img = new Image();
      img.onload = () => {
        const c = document.createElement('canvas'); c.width = img.width; c.height = img.height;
        const g = c.getContext('2d', { willReadFrequently: true }); g.drawImage(img, 0, 0);
        const d = g.getImageData(0, 0, c.width, c.height).data, m = new Uint8Array(c.width * c.height);
        for (let i = 0; i < m.length; i++) m[i] = d[i * 4];
        res({ w: c.width, h: c.height, m });
      };
      img.onerror = () => res(null);
      img.src = new URL('../../img/world_land.png', import.meta.url).href;
    });
  }
  return landP;
}

/** azimuthal equidistant view around `center` [lat, lon] showing `radius` metres from it in a square of S px */
class GlobeView {
  constructor(center, radius, S) { this.c = center; this.k = S / 2 / radius; this.S = S; this.radius = radius; }
  xy(ll) {
    const d = gcDist(this.c, ll), b = gcBearing(this.c, ll) * D2R;
    return [this.S / 2 + Math.sin(b) * d * this.k, this.S / 2 - Math.cos(b) * d * this.k];
  }
  ll(x, y) {
    const e = (x - this.S / 2) / this.k, n = (this.S / 2 - y) / this.k, d = Math.hypot(e, n);
    return d > Math.PI * R_EARTH * 0.98 ? null : gcPoint(this.c, Math.atan2(e, n) / D2R, d);
  }
  /** the land mask drawn in this view (an S x S canvas; physical pixels) */
  ground(mask) {
    const S = Math.round(this.S), cv = document.createElement('canvas'); cv.width = cv.height = S;
    const g = cv.getContext('2d'), img = g.createImageData(S, S), px = img.data;
    const sea = [14, 30, 47], land = [58, 70, 62], grid = [30, 48, 68];
    const hw = 0.6 / this.k / 111195;            // half a graticule line: 0.6 px in degrees of latitude
    for (let y = 0; y < S; y++) {
      for (let x = 0; x < S; x++) {
        const ll = this.ll(x + 0.5, y + 0.5), i = (y * S + x) * 4;
        if (!ll) { px[i + 3] = 0; continue; }
        let f = 0;
        if (mask) {
          // bilinear on the equirectangular mask: smooth coasts when it is scaled up
          const fx = (ll[1] + 180) / 360 * mask.w - 0.5, fy = (90 - ll[0]) / 180 * mask.h - 0.5;
          const x0 = Math.floor(fx), y0 = clamp(Math.floor(fy), 0, mask.h - 2), tx = fx - x0, ty = clamp(fy - y0, 0, 1);
          const xa = (x0 + mask.w) % mask.w, xb = (x0 + 1 + mask.w) % mask.w, m = mask.m, w = mask.w;
          f = ((m[y0 * w + xa] * (1 - tx) + m[y0 * w + xb] * tx) * (1 - ty) + (m[(y0 + 1) * w + xa] * (1 - tx) + m[(y0 + 1) * w + xb] * tx) * ty) / 255;
          f = clamp((f - 0.5) * 3 + 0.5, 0, 1);
        }
        // graticule every 15 deg (thin, on the sea only)
        const gl = Math.abs(((ll[0] + 7.5) % 15 + 15) % 15 - 7.5) < hw || Math.abs(((ll[1] + 7.5) % 15 + 15) % 15 - 7.5) < hw / Math.max(Math.cos(ll[0] * D2R), 0.05);
        const s = gl ? grid : sea;
        px[i] = s[0] + (land[0] - s[0]) * f; px[i + 1] = s[1] + (land[1] - s[1]) * f; px[i + 2] = s[2] + (land[2] - s[2]) * f; px[i + 3] = 255;
      }
    }
    g.putImageData(img, 0, 0);
    return cv;
  }
}

/** a view that holds every point of `pts` ([lat, lon]) with a margin */
function fitView(pts, S, margin = 1.16, minR = 900e3) {
  let x = 0, y = 0, z = 0;
  for (const [la, lo] of pts) { x += Math.cos(la * D2R) * Math.cos(lo * D2R); y += Math.cos(la * D2R) * Math.sin(lo * D2R); z += Math.sin(la * D2R); }
  const c = [Math.atan2(z, Math.hypot(x, y)) / D2R, Math.atan2(y, x) / D2R];
  let r = minR;
  for (const p of pts) r = Math.max(r, gcDist(c, p) * margin);
  return new GlobeView(c, r, S);
}
const arc = (a, b, n = 72) => Array.from({ length: n + 1 }, (_, i) => gcInterp(a, b, i / n));

function label(g, s, x, y, col, right) {
  g.font = '500 11px Bahnschrift, "Microsoft YaHei UI", "Microsoft YaHei", "PingFang SC", sans-serif'; g.textAlign = right ? 'left' : 'right';
  g.lineWidth = 3; g.strokeStyle = 'rgba(0,0,0,0.75)'; g.strokeText(s, x + (right ? 8 : -8), y + 4);
  g.fillStyle = col; g.fillText(s, x + (right ? 8 : -8), y + 4);
}

/** the start dialog's map in the long-haul mode: every route, `sel` highlighted.  cv: the dialog's canvas
 *  (S css px, k device pixels per px); cache: an object kept by the caller */
export function drawRouteMap(cv, S, k, plans, sel, cache) {
  const g = cv.getContext('2d');
  g.setTransform(1, 0, 0, 1, 0, 0);
  g.fillStyle = '#060a12'; g.fillRect(0, 0, cv.width, cv.height);
  if (!plans || !plans.length) return;
  const pts = plans.flatMap((p) => arc(p.from_ll, p.to_ll, 24));
  const key = plans.map((p) => p.route).join(',') + '|' + cv.width;
  if (cache.key !== key) {
    cache.key = key; cache.view = fitView(pts, cv.width); cache.img = null;
    landMask().then((m) => { if (cache.key === key) { cache.img = cache.view.ground(m); cache.redraw?.(); } });
  }
  const v = cache.view;
  if (cache.img) g.drawImage(cache.img, 0, 0);
  g.setTransform(k, 0, 0, k, 0, 0);
  const P = (ll) => { const [x, y] = v.xy(ll); return [x / k, y / k]; };
  const ends = new Map();
  for (const on of [false, true]) {
    for (const p of plans) {
      if ((p.route === sel) !== on) continue;
      g.strokeStyle = on ? '#ff4cf5' : 'rgba(162,164,166,0.5)'; g.lineWidth = on ? 2 : 1.2; g.setLineDash(on ? [] : [4, 4]);
      g.beginPath(); arc(p.from_ll, p.to_ll).forEach((ll, i) => { const [x, y] = P(ll); if (i) g.lineTo(x, y); else g.moveTo(x, y); }); g.stroke();
      g.setLineDash([]);
      if (on) {
        // direction: a chevron in the middle
        const [x1, y1] = P(gcInterp(p.from_ll, p.to_ll, 0.48)), [x2, y2] = P(gcInterp(p.from_ll, p.to_ll, 0.52)), a = Math.atan2(y2 - y1, x2 - x1);
        g.fillStyle = '#ff4cf5'; g.beginPath(); g.moveTo(x2 + Math.cos(a) * 5, y2 + Math.sin(a) * 5);
        g.lineTo(x2 + Math.cos(a + 2.5) * 6, y2 + Math.sin(a + 2.5) * 6); g.lineTo(x2 + Math.cos(a - 2.5) * 6, y2 + Math.sin(a - 2.5) * 6); g.fill();
      }
      for (const [id, ll, name] of [[p.from, p.from_ll, p.from_zh], [p.to, p.to_ll, p.to_zh]]) {
        const e = ends.get(id) || { ll, name, on: false }; e.on = e.on || on; ends.set(id, e);
      }
    }
  }
  const pts2 = [...ends.values()].map((e) => { const [x, y] = P(e.ll); return { ...e, x, y, right: x < S * 0.62 }; });
  // two sites close together (Shanghai and Tokyo): the western one's name to the left, the other's to the right
  for (const a of pts2) for (const b of pts2) if (a !== b && a.x <= b.x && b.x - a.x < 90 && Math.abs(a.y - b.y) < 16) { a.right = false; b.right = true; }
  for (const e of pts2) {
    g.beginPath(); g.arc(e.x, e.y, e.on ? 4 : 3, 0, 2 * Math.PI); g.fillStyle = e.on ? '#45e0ff' : 'rgba(240,240,238,0.8)'; g.fill();
    g.strokeStyle = 'rgba(0,0,0,0.6)'; g.lineWidth = 1; g.stroke();
    label(g, e.name, e.x, e.y, e.on ? '#45e0ff' : 'rgba(240,240,238,0.85)', e.right);
  }
}

// ---------------------------------------------------------------------- texts
export const fmtH = (s) => { const m = Math.round(s / 60); return m < 60 ? `${m} 分钟` : `${Math.floor(m / 60)} 小时${m % 60 ? ` ${m % 60} 分` : ''}`; };
export const fmtKm = (m) => Math.round(m / 1000).toLocaleString('en-US');

/** the dialog's route buttons, grouped */
export function routeButtons(plans) {
  const groups = [...new Set(plans.map((p) => p.group || ''))];
  return groups.map((gr) => `<label>${gr}</label><div>${plans.filter((p) => (p.group || '') === gr).map((p) => `<button data-id="${p.route}" title="${p.desc_zh || ''}"><b>${p.name_zh}</b><em>${fmtKm(p.dist)} km · ${fmtH(p.total)}</em></button>`).join('')}</div>`).join('');
}

/** the dialog's route summary */
export function routeInfo(p, here, siteName) {
  const cr = p.cruise;
  const away = p.from !== here;
  return `<em>长线航程 · 全程 ${fmtKm(p.dist)} km · 真实约 ${fmtH(p.total)}</em>`
    + `<span><b>起飞爬升</b>：从${p.from_zh}自己的跑道起飞，沿大圆航线（初始航向 ${String(Math.round(p.course)).padStart(3, '0')}°）爬升，飞出 85 km 外的出境点，约 ${Math.round(p.leg1 / 60)} 分钟。</span>`
    + `<span><b>跨洋巡航</b>：${fmtKm(cr.dist)} km，在 ${p.alt} m、${p.keas} kt（真空速约 ${Math.round(p.tas / 0.514444)} kt）巡航约 ${fmtH(cr.time)}，时间压缩到半分钟左右。途中的天气、加油机和故障要你来决断，后果会带进进场段；跳过巡航则一律按稳妥方案处理。`
    + `油箱只有 ${(p.cap / 1000).toFixed(1)} t、巡航每小时要烧约 20 t，所以沿途由加油机接力：空中加油 <b>${p.n_refuel} 次</b>，全程耗油约 ${Math.round(p.burn / 1000)} t。</span>`
    + `<span><b>进场着陆</b>：在${p.to_zh}地图边上、离跑道 90 km 处接回操纵，飞到入口点、关车滑翔着陆，约 ${Math.round(p.leg2 / 60)} 分钟。</span>`
    + (away ? `<span class="dim">开始后先切换到出发地${siteName(p.from)}（重新载入场景），再从那里起飞。</span>` : '')
    + `<span class="dim">${p.desc_zh || ''}</span>`;
}

// ---------------------------------------------------------------------- the crossing as a game (no DOM)
// The cruise the simulator computed is flown again here as bookkeeping over the route fraction f = 0..1 (its
// time, distance and burn spread evenly), with 1-4 en-route events the pilot has to decide.  s.ev (saved with
// the crossing) holds where it is, the jet fuel, what was flown and taken so far, the events, and the tanker
// fleet's total offload: the planned one plus a reserve.  Every tonne burnt beyond the plan comes out of that
// reserve; once it is gone the tankers give only what gets the orbiter to the entry point, and leg 2 starts
// short of fuel.  s.state is what leg 2 inherits besides the fuel: propellant, APU fuel, airframe, engines,
// the weather waiting at the destination, and the log of the decisions.
const REFUEL_AT = 2500;        // kg: a tanker meets the orbiter when the tank is down to this (sim/longhaul.py)
const TOPUP_MIN = 8500;        // kg: less than this at the entry point: a last top-up 3 min before it
const FUEL_FLOOR = 600;        // kg: what the tankers still get to the entry point when their reserve is gone
const SKIP_MIN_OUT = 5000;     // kg: a crossing skipped from the start never arrives with less
const TK_RESERVE = [1250, 0.026];  // the tankers' reserve: kg + a fraction of the planned burn (2.5 t on a short
                                   // sea crossing, 9 t across the Pacific: about two cautious decisions' worth)
const PART_MIN = 35;           // %: the crossing never takes a part below this
const PARTS = ['nose', 'wing_l', 'wing_r', 'fuselage', 'tail', 'aft', 'gear_n', 'gear_l', 'gear_r'];
const PART_ZH = { nose: '机头', wing_l: '左翼', wing_r: '右翼', fuselage: '机身', tail: '垂尾', aft: '后机身', gear_n: '前起', gear_l: '左主起', gear_r: '右主起' };
const T1 = (kg) => (kg / 1000).toFixed(1);
const SG = (kg) => (kg < 0 ? '−' : '+') + T1(Math.abs(kg));
const MIN = (sec) => Math.max(1, Math.round(sec / 60));
const KM = (m) => Math.round(m / 1000);
const KG = (kg) => Math.round(kg).toLocaleString('en-US');

function hash32(str) { let h = 2166136261; for (let i = 0; i < str.length; i++) { h ^= str.charCodeAt(i); h = Math.imul(h, 16777619); } return h >>> 0; }
function prng(a) {             // mulberry32
  return () => { a = (a + 0x6D2B79F5) | 0; let t = Math.imul(a ^ (a >>> 15), 1 | a); t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t; return ((t ^ (t >>> 14)) >>> 0) / 4294967296; };
}
const numOr = (v, d) => (v !== null && v !== undefined && Number.isFinite(+v) ? +v : d);

/** what leg 1 handed over (lh.done.state, every field optional) -> s.state */
function normState(h) {
  h = h || {};
  const tk = h.tanks || {}, pa = h.parts || {}, apu = h.apu || [], ef = h.eng_failed || [];
  return {
    tanks: { fwd: Math.max(0, numOr(tk.fwd, 600)), aft_l: Math.max(0, numOr(tk.aft_l, 900)), aft_r: Math.max(0, numOr(tk.aft_r, 900)) },
    apu: [20, 19, 21].map((d, i) => Math.max(0, numOr(apu[i], d))),
    parts: Object.fromEntries(PARTS.map((k) => [k, clamp(numOr(pa[k], 100), 0, 100)])),
    eng_failed: [0, 1, 2, 3].map((i) => !!ef[i]), eng_cold: [false, false, false, false],
    wx: null, log: [],
  };
}
const propSum = (S) => S.tanks.fwd + S.tanks.aft_l + S.tanks.aft_r;

/** speed and fuel flow against the planned cruise: engines out, propellant dumped, what the events left */
function rates(s) {
  const E = s.ev, S = s.state, n = 4 - S.eng_failed.filter((v, i) => v || S.eng_cold[i]).length;
  const [ks, kf] = n >= 4 ? [1, 1] : n === 3 ? [0.975, 1.015] : n === 2 ? [0.88, 1.07] : [0.78, 1.12];
  return { ks: ks * E.ks, kf: kf * E.kf * (1 - clamp((E.p0 - propSum(S)) / E.mass, -0.05, 0.05)) };
}
/** kg burnt per unit of f */
function perF(s) { const r = rates(s); return s.ev.base.burn * r.kf / r.ks; }
const topF = (E) => Math.max(0, 1 - 180 / E.base.time);
/** tanker reserve left: the offload still available less what a full arrival still needs */
function margin(s) {
  const E = s.ev, g = perF(s);
  return E.tk - E.took - (g * (1 - E.f) + s.cap - g * (1 - topF(E)) - E.fuel);
}
function flyTo(s, f1) {
  const E = s.ev, B = E.base, r = rates(s), df = f1 - E.f;
  if (!(df > 0)) return;
  const b = B.burn * r.kf / r.ks * df;
  E.f = f1; E.t += df * B.time / r.ks; E.d += df * B.dist; E.fuel -= b; E.burn += b;
}
/** a tanker contact: a full tank while the fleet has it, else what it takes to reach the entry point (+ extra) */
function refuel(s, extra = 0) {
  const E = s.ev, wanted = s.cap - E.fuel;
  if (!(wanted > 0)) return 0;
  const need = perF(s) * (1 - E.f) + extra + FUEL_FLOOR + 20 - E.fuel;
  const take = Math.min(wanted, Math.max(E.tk - E.took, need, 0));
  if (!(take > 0)) return 0;
  E.fuel += take; E.took += take;
  E.refuels.push({ f: Math.round(E.f * 1e4) / 1e4, took: Math.round(take) });
  return take;
}
/** time / distance / burn on top of the route (a detour, a hold, a descent and climb back), the tankers
 *  following; hold: no tanker here, it comes out of the tank */
function lump(s, x, hold = false) {
  const E = s.ev;
  E.t = Math.max(0, E.t + (x.dt || 0)); E.d += x.dd || 0;
  let left = Math.max(0, x.db || 0);
  if (hold) { const b = Math.min(left, Math.max(0, E.fuel - 150)); E.fuel -= b; E.burn += b; return; }
  for (let guard = 0; left > 1e-6 && guard < 50; guard++) {
    const thr = E.tk - E.took > 0 ? REFUEL_AT : FUEL_FLOOR, b = Math.min(left, Math.max(0, E.fuel - thr));
    E.fuel -= b; E.burn += b; left -= b;
    if (left > 1e-6 && !refuel(s, left)) break;
  }
}
/** fly on to the fraction `to`: refuellings on the way, the last top-up; stops at the next event
 *  (-> 'event', before a tanker event's refuelling) unless stop is false.  -> 'event' | 'to' | 'end' */
function advance(s, to, stop = true) {
  const E = s.ev, fTop = topF(E);
  to = Math.min(1, to);
  for (let guard = 0; E.f < to && guard < 5000; guard++) {
    const g = perF(s), avail = E.tk - E.took, thr = avail > 0 ? REFUEL_AT : FUEL_FLOOR;
    const e = stop ? E.list[E.i] : null, tanker = !!e && !!EV[e.id].tanker && avail > 0;
    let next = to, what = 'to';
    if (e && !tanker && Math.max(e.f, E.f) <= next) { next = Math.max(e.f, E.f); what = 'event'; }
    if (!E.top && Math.max(fTop, E.f) < next) { next = Math.max(fTop, E.f); what = 'top'; }
    const fr = E.f + Math.max(0, E.fuel - thr) / g;
    if (fr < next) { next = fr; what = 'refuel'; }
    flyTo(s, next);
    if (what === 'event') return 'event';
    const wait = tanker && E.f >= e.f;            // the tanker event is about this contact
    if (what === 'top') {
      if (avail > 0 && E.fuel - g * (1 - E.f) < TOPUP_MIN) { if (wait) return 'event'; refuel(s); }
      E.top = true;
    } else if (what === 'refuel') { if (wait) return 'event'; refuel(s); }
  }
  if (E.f < 1) return 'to';
  E.f = 1; E.i = E.list.length;
  return 'end';
}
/** the rest of the crossing as things stand (no further events) */
function outlook(s) {
  const E = s.ev, c = { cap: s.cap, state: s.state, ev: { ...E, refuels: [] } };
  advance(c, 1, false);
  return { out: c.ev.fuel, time: c.ev.t, dist: c.ev.d, n: E.refuels.length + c.ev.refuels.length, margin: margin(s) };
}

/** what an event's text and choices work with.  k: the choice whose dice are rolled (-1: none - every roll
 *  comes out well: the previews, the skipped crossing) */
function ctx(s, i, k = -1) {
  const E = s.ev, S = s.state, B = E.base;
  const dice = k >= 0 ? prng(hash32(`${E.seed}|${i}|c${k}`)) : null;
  const u = (key) => prng(hash32(`${E.seed}|${i}|${key}`))();
  const c = {
    E, S, dest: s.to_zh || '目的地',
    roll: (p) => !!dice && dice() < p,
    // the event's own numbers: the same after a reload
    num: (key, lo, hi, step = 1) => Math.round((lo + (hi - lo) * u(key)) / step) * step,
    pick: (key, arr) => arr[Math.min(arr.length - 1, Math.floor(u(key) * arr.length))],
    V: () => B.dist / B.time * rates(s).ks,                // m/s over the ground
    q: () => B.burn / B.time * rates(s).kf,                // kg/s
    rem: () => (1 - E.f) * B.dist,
    remT: () => (1 - E.f) * B.time / rates(s).ks,
    remB: () => (1 - E.f) * perF(s),
    atTanker: () => E.tk - E.took > 0 && E.fuel > 1500 && E.fuel <= REFUEL_AT + 300,
    detour: (m) => { const dt = m / c.V(); return { dt, dd: m, db: dt * c.q() }; },
    // a stretch of L metres flown slower and thirstier: fractions of its time and of its burn on top
    slow: (L, kt, kb) => { const T = L / c.V(); return { dt: kt * T, db: kb * T * c.q() }; },
    lump: (x, hold) => lump(s, x, hold),
    refuel: () => refuel(s),
    // on along the route until the tank is down to kg
    ahead: (kg) => flyTo(s, Math.min(0.995, E.f + Math.max(0, E.fuel - kg) / perF(s))),
    hit: (part, n) => { S.parts[part] = Math.min(S.parts[part], Math.max(PART_MIN, S.parts[part] - n)); },
    running: () => [0, 1, 2, 3].filter((j) => !S.eng_failed[j] && !S.eng_cold[j]),
    canFail: () => !E.lost,                                // the crossing costs one engine at most
    fail: (j) => { E.lost = true; S.eng_failed[j] = true; S.eng_cold[j] = false; },
    cold: (j) => { S.eng_cold[j] = true; },
    prop: () => propSum(S),
    aft: () => S.tanks.aft_l + S.tanks.aft_r,
    dump: (...keys) => { let kg = 0; for (const key of keys) { kg += S.tanks[key]; S.tanks[key] = 0; } return kg; },
    // an OMS burn: out of the two aft pods, evenly
    oms: (kg) => {
      const a = S.tanks.aft_l, b = S.tanks.aft_r, tot = Math.min(kg, a + b);
      const y = Math.min(b, Math.max(tot / 2, tot - a)), x = tot - y;
      S.tanks.aft_l = a - x; S.tanks.aft_r = b - y;
      return tot;
    },
  };
  return c;
}

// The events.  id; p: weight of the draw; w: the stretch of the cruise it can happen in; tanker: it happens at a
// refuelling (the playback stops with the tank down, before the contact); ok(c): it makes sense now (else another
// one takes its place); make(c) -> { title, text, opts: [{ label, cost, need, run }] }.  cost: what the choice
// costs or risks beyond time and fuel (those are worked out and shown under it); need: why it cannot be taken;
// run() does it and returns [level, what happened] - level 0 fine, 1 a loss, 2 serious.  The first choice is
// the conservative one: no dice, never unavailable (the skipped crossing takes it).
const EVENTS = [
  { id: 'storm', p: 1.2, w: [0.12, 0.88], make(c) {
    const ahead = c.num('a', 120, 220, 10), dd = c.num('d', 120, 200, 10) * 1000, side = c.pick('s', ['wing_l', 'wing_r']);
    const full = c.detour(dd), part = c.detour(dd / 3);
    return {
      title: '航路上的雷暴线',
      text: `前方 ${ahead} km 有一条雷暴线横在航路上，云顶 13 km，远在升限之上。雷达上只看得到一处窄缝。`,
      opts: [
        { label: '绕到雷暴线的尽头', cost: `机体不受影响；多飞 ${KM(dd)} km，多烧约 ${T1(full.db)} t`,
          run: () => { c.lump(full); return [0, `绕飞 ${KM(dd)} km，多用 ${MIN(full.dt)} 分钟、${T1(full.db)} t 油，机体无损。`]; } },
        { label: '从窄缝里钻过去', cost: `只多飞 ${KM(dd / 3)} km；25% 的可能窄缝合上，挨一阵冰雹`,
          run: () => {
            c.lump(part);
            if (c.roll(0.25)) { c.hit(side, 11); c.hit('tail', 6); return [1, `窄缝在半路合上了：冰雹打伤了${PART_ZH[side]}前缘和垂尾。`]; }
            return [0, '窄缝一直开着，颠了几下就过去了。'];
          } },
        { label: '保持航向直穿', cost: '不费油；两翼前缘肯定挨冰雹，40% 的可能再遭一次雷击',
          run: () => {
            c.hit('wing_l', 7); c.hit('wing_r', 7);
            if (c.roll(0.4)) { c.hit('nose', 14); c.hit('tail', 8); return [2, '穿云时遭雷击：机头和垂尾受损，两翼前缘被冰雹打伤。']; }
            return [1, '强颠簸加冰雹，两翼前缘受损；没有遭雷击。'];
          } },
      ],
    };
  } },
  { id: 'tanker_late', p: 1.2, w: [0.12, 0.85], tanker: true, ok: (c) => c.atTanker(), make(c) {
    const wait = c.num('w', 6, 8), km = c.num('k', 100, 130, 5), j = c.pick('e', c.running());
    const hold = Math.min(wait * 60 * 0.7 * c.q(), Math.max(0, c.E.fuel - 400));
    return {
      title: '加油机没有到位',
      text: `该在这里会合的加油机因故障返航。备份机从后面追上来还要 ${wait} 分钟；前面下一架在 ${km} km 外，按巡航推力飞过去油不够——现在只有 ${T1(c.E.fuel)} t。`,
      opts: [
        { label: '减速盘旋，等备份机', cost: `稳妥；多花 ${wait} 分钟，多烧约 ${T1(hold)} t`,
          run: () => { c.lump({ dt: wait * 60, db: hold }, true); const k = c.refuel(); return [0, `以最大续航速度等了 ${wait} 分钟，备份机到位，加了 ${T1(k)} t。`]; } },
        { label: '收油门前出，一次对接', cost: '不耽误时间；对接时只剩约 0.4 t，30% 的可能没接上、两台发动机断油熄火',
          run: () => {
            c.ahead(400);
            if (!c.roll(0.3)) { const k = c.refuel(); return [0, `剩 0.4 t 时一次接上，加了 ${T1(k)} t，没有耽误时间。`]; }
            c.refuel(); c.lump({ dt: 480, db: 2200 });
            if (c.roll(0.5) && c.canFail() && j !== undefined) { c.fail(j); return [2, `第一次没接上，两台发动机断油熄火，掉了 1,800 m 才接上油；${j + 1} 号重起时超温，失效。`]; }
            return [1, '第一次没接上，两台发动机断油熄火；接上油后全部重起，多花 8 分钟、2.2 t 油。'];
          } },
        { label: '前出，差的那一段用 OMS 点火顶上', need: c.aft() >= 800 ? null : '后舱推进剂不足',
          cost: '不耽误时间，对接时油量宽裕；烧掉后舱约 1,000 kg OMS 推进剂',
          run: () => { const p = c.oms(1000); c.ahead(900); c.refuel(); return [1, `OMS 点火一分钟顶住了速度，带着 0.9 t 油接上加油机；后舱推进剂少了 ${KG(p)} kg。`]; } },
      ],
    };
  } },
  { id: 'drogue', w: [0.12, 0.85], tanker: true, ok: (c) => c.atTanker(), make(c) {
    const low = { dt: 480, db: 2600 };
    return {
      title: '颠簸里的空中加油',
      text: `会合点在锋面云系里，中度到强颠簸，加油机的锥套上下甩动一两米。油箱里的 ${T1(c.E.fuel)} t 只够再飞 ${MIN(c.E.fuel / c.q())} 分钟。`,
      opts: [
        { label: '跟加油机降到 4,000 m 的平稳层再接', cost: '稳妥；下降再爬回来，多花 8 分钟，多烧约 2.6 t',
          run: () => { const k = c.refuel(); c.lump(low); return [0, `在 4,000 m 的平稳气层接上，加了 ${T1(k)} t；爬回巡航高度多用 8 分钟、2.6 t 油。`]; } },
        { label: '就在颠簸里硬接', cost: '不费时间和油；35% 的可能锥套砸中机头，机头受损',
          run: () => {
            if (c.roll(0.35)) { c.hit('nose', 18); c.refuel(); c.lump({ db: 500 }); return [2, '锥套甩上来砸中机头右侧，蒙皮砸出一片凹坑；第二次才接上。']; }
            c.refuel(); return [0, '第三次尝试接上了，机体无损。'];
          } },
      ],
    };
  } },
  { id: 'eng_vib', p: 1.2, w: [0.12, 0.8], ok: (c) => c.running().length >= 3, make(c) {
    const j = c.pick('e', c.running()), n = j + 1;
    return {
      title: `${n} 号发动机振动超限`,
      text: `${n} 号发动机低压转子的振动一直在涨，滑油温度也在升，像是轴承在坏。离${c.dest}还有 ${KM(c.rem()).toLocaleString('en-US')} km。`,
      opts: [
        { label: `${n} 号现在关车`, cost: '这台发动机保住，进场可以冷车重起；余下航程少一台发动机，又慢又费油',
          run: () => { c.cold(j); return [0, `${n} 号关车，余下航程少一台发动机巡航；它留到进场再起动。`]; } },
        { label: '收到慢车，带着飞', cost: '速度和油耗的损失减半；18% 的可能它还是坏在半路',
          run: () => {
            if (c.roll(0.18)) {
              if (c.canFail()) { c.fail(j); return [2, `慢车运转一阵后轴承抱死，${n} 号发动机失效，进场少一台。`]; }
              c.cold(j); return [1, `振动继续恶化，${n} 号只能关车。`];
            }
            c.E.ks *= 0.988; c.E.kf *= 1.008; return [0, `慢车状态下振动稳住了，${n} 号进场还能用。`];
          } },
        { label: '保持推力，不管它', cost: '不损失速度和油；40% 的可能轴承抱死、发动机起火，烧伤后机身',
          run: () => {
            if (!c.roll(0.4)) return [0, `振动没有再恶化，${n} 号撑到了最后。`];
            c.hit('aft', 22);
            if (c.canFail()) { c.fail(j); return [2, `${n} 号发动机轴承抱死并起火。灭火瓶把火打掉了，后机身被烧伤，进场少一台发动机。`]; }
            c.cold(j); return [2, `${n} 号发动机舱起火，紧急关车后火灭了，后机身被烧伤。`];
          } },
      ],
    };
  } },
  { id: 'jet', w: [0.12, 0.85], make(c) {
    const L = Math.min(c.num('l', 350, 450, 10) * 1000, c.rem()), kt = c.num('k', 55, 75, 5);
    const under = c.slow(L, 0.24, 0.36), thru = c.slow(L, 0.21, 0.21);
    return {
      title: '急流逆风',
      text: `前方 ${KM(L)} km 的航段正顶着一股 ${kt} kt 的高空急流，急流核附近有晴空颠簸的报告。`,
      opts: [
        { label: '降到 5,000 m，从急流下面过', cost: `平稳；空气密、真空速低：多花约 ${MIN(under.dt)} 分钟，多烧约 ${T1(under.db)} t`,
          run: () => { c.lump(under); return [0, `在 5,000 m 飞过了急流区，多用 ${MIN(under.dt)} 分钟、${T1(under.db)} t 油。`]; } },
        { label: '保持高度，顶风穿过急流核', cost: `多花约 ${MIN(thru.dt)} 分钟，多烧约 ${T1(thru.db)} t；机身肯定挨颠，30% 的可能遇上强晴空颠簸`,
          run: () => {
            c.lump(thru); c.hit('fuselage', 4);
            if (c.roll(0.3)) { c.hit('wing_l', 9); c.hit('wing_r', 9); c.hit('tail', 7); return [2, '在急流核里撞上强晴空颠簸，过载两次超限：两翼、垂尾和机身结构受损。']; }
            return [1, '顶风颠了半个多小时，机身结构有轻微损伤。'];
          } },
      ],
    };
  } },
  { id: 'apu', w: [0.2, 0.9], ok: (c) => c.S.apu.every((v) => v > 2), make(c) {
    const j = c.pick('u', [0, 1, 2]), n = j + 1, a = c.S.apu, rest = [0, 1, 2].filter((x) => x !== j);
    return {
      title: `${n} 号 APU 燃料泄漏`,
      text: `${n} 号 APU 的燃料泵舱温度升高，肼量比另外两台掉得快：管路在漏。它带着一套液压系统，进场和着陆都要用；现在还剩 ${a[j].toFixed(1)} kg。`,
      opts: [
        { label: '降到低速档，负载转给另外两台', cost: `稳妥；${n} 号还会漏掉约 30%，另外两台各多烧约 15%`,
          run: () => { a[j] *= 0.7; for (const x of rest) a[x] *= 0.85; return [1, `${n} 号降到低速档，剩 ${a[j].toFixed(1)} kg；另外两台多担了负载，各少了约 15%。`]; } },
        { label: '关机隔离，进场前再起动', cost: '只损失约 10%；冷浸几小时后有 25% 的可能起动不了，进场少一套液压',
          run: () => {
            if (c.roll(0.25)) { a[j] = 0; return [2, `${n} 号 APU 冷浸后起动失败，进场只有两套液压。`]; }
            a[j] *= 0.9; return [0, `隔离后泄漏停了，进场前 ${n} 号正常起动，肼量剩 ${a[j].toFixed(1)} kg。`];
          } },
        { label: '照常运转', cost: `另外两台不受影响；${n} 号要漏掉一半以上，15% 的可能漏出的肼在后舱起火`,
          run: () => {
            if (c.roll(0.15)) { a[j] = 0; c.hit('aft', 14); return [2, `漏出的肼在后舱烧了起来，${n} 号 APU 自动停机，后机身受损。`]; }
            a[j] *= 0.45; return [1, `${n} 号一路漏到进场，只剩 ${a[j].toFixed(1)} kg。`];
          } },
      ],
    };
  } },
  { id: 'ice', w: [0.12, 0.88], make(c) {
    const melt = { dt: 540, db: 3200 }, out = c.detour(70e3), j = c.pick('e', c.running());
    return {
      title: '机翼和进气道结冰',
      text: '航路进入过冷水滴云层，机翼前缘和进气道唇口开始积冰——轨道器没有任何除冰设备。阻力在涨，保持速度要的推力越来越大。',
      opts: [
        { label: '降到 3,000 m 的暖层化冰，再爬回来', cost: '冰能化干净；多花约 9 分钟，多烧约 3.2 t',
          run: () => { c.lump(melt); return [0, '在 3,000 m 把冰化干净了，爬回巡航高度多用 9 分钟、3.2 t 油。']; } },
        { label: '转向 30°，从侧面飞出云区', cost: `多飞 70 km，多烧约 ${T1(out.db)} t；20% 的可能残冰脱落打伤垂尾`,
          run: () => {
            c.lump(out);
            if (c.roll(0.2)) { c.hit('tail', 11); return [1, '出云后残冰成片脱落，打伤了垂尾前缘。']; }
            return [0, '6 分钟后出云，积冰慢慢升华掉了。'];
          } },
        { label: '加推力，保持航向', cost: '带冰飞到出云，只多烧约 1.1 t；35% 的可能冰块被吸进发动机',
          run: () => {
            c.lump({ db: 1100 });
            if (!c.roll(0.35) || j === undefined) return [0, '带着冰飞出了云区，发动机都没事。'];
            if (c.canFail()) { c.fail(j); return [2, `进气道唇口的冰整块脱落，打坏了 ${j + 1} 号发动机的压气机：发动机失效。`]; }
            c.cold(j); return [1, `${j + 1} 号发动机吸冰后喘振，只能关车。`];
          } },
      ],
    };
  } },
  { id: 'warm', p: 1.3, w: [0.12, 0.85], ok: (c) => c.prop() >= 1200, make(c) {
    const L = Math.min(c.num('l', 450, 600, 10) * 1000, c.rem()), low = c.slow(L, 0.07, 0.15), P = c.prop();
    return {
      title: '暖气团：升限不够',
      text: `前方 ${KM(L)} km 是一片比标准大气高 12 °C 的暖气团，发动机推力下降。满油时在 6,800 m 已经没有爬升余量，加油对接时保持不住高度。`,
      opts: [
        { label: '降到 5,600 m 飞过这一段', cost: `稳妥；多花约 ${MIN(low.dt)} 分钟，多烧约 ${T1(low.db)} t`,
          run: () => { c.lump(low); return [0, `在 5,600 m 飞过了暖气团，多用 ${MIN(low.dt)} 分钟、${T1(low.db)} t 油。`]; } },
        { label: '放掉全部 RCS / OMS 推进剂减重', cost: `保持高度，不费时间，机体轻 ${T1(P)} t 后油耗还略降；到达时没有 OMS 点火，也没有 RCS 备份`,
          run: () => { c.dump('fwd', 'aft_l', 'aft_r'); return [1, `三个贮箱的 ${KG(P)} kg 推进剂全部放空，6,800 m 保持住了；最后的滑翔没有 OMS 可用。`]; } },
        { label: '只放前 RCS 舱，其余硬撑', need: c.S.tanks.fwd >= 300 ? null : '前舱已经空了',
          cost: '保住后舱的 OMS；余量很薄，30% 的可能加油对接时掉高度、锥套打到机头',
          run: () => {
            const kg = c.dump('fwd');
            if (c.roll(0.3)) { c.hit('nose', 14); c.lump({ db: 600 }); return [2, `放掉前舱 ${KG(kg)} kg 还是不够：一次对接时掉了高度，锥套打在机头上。`]; }
            return [1, `放掉前舱 ${KG(kg)} kg，贴着升限把这一段撑过去了；后舱的 OMS 推进剂还在。`];
          } },
      ],
    };
  } },
  { id: 'flameout', p: 1.1, w: [0.15, 0.88], ok: (c) => c.running().length >= 3, make(c) {
    const dive = { dt: 420, db: 2400 }, j = c.pick('e', c.running());
    return {
      title: '发动机全部熄火',
      text: '穿过对流云砧时大量冰晶进了进气道，发动机在 20 秒内先后熄火。现在是一架 95 t 的滑翔机，每秒掉 40 m；重新起动要一分多钟。',
      opts: [
        { label: '俯冲保持速度，到 4,000 m 风车起动', cost: '最可靠；掉 2,800 m 再爬回来，多花约 7 分钟，多烧约 2.4 t',
          run: () => { c.lump(dive); return [0, '俯冲到 4,000 m 逐台风车起动成功，爬回巡航高度多用 7 分钟、2.4 t 油。']; } },
        { label: 'OMS 点火托住速度，在巡航高度逐台重起', need: c.aft() >= 800 ? null : '后舱推进剂不足',
          cost: '不掉高度，不费时间和油；烧掉后舱约 900 kg OMS 推进剂',
          run: () => { const p = c.oms(900); return [1, `OMS 点火 50 秒托住了速度，发动机在巡航高度逐台点着；后舱推进剂少了 ${KG(p)} kg。`]; } },
        { label: '不俯冲，立刻在高度上重起', cost: '55% 的可能直接成功，毫无损失；否则有一台热起动超温，还得照样俯冲',
          run: () => {
            if (!c.roll(0.45)) return [0, '第一台 40 秒后点着，其余陆续恢复，只掉了 600 m。'];
            c.lump(dive);
            if (c.canFail()) { c.fail(j); return [2, `稀薄空气里 ${j + 1} 号热起动超温，涡轮烧坏；其余几台俯冲到 4,000 m 才点着。`]; }
            c.cold(j); return [1, `高度上起动不成，俯冲到 4,000 m 才点着；${j + 1} 号超温后关车。`];
          } },
      ],
    };
  } },
  { id: 'oms_press', w: [0.12, 0.9], ok: (c) => Math.max(c.S.tanks.aft_l, c.S.tanks.aft_r) >= 300, make(c) {
    const t = c.S.tanks;
    let k = c.pick('s', ['aft_l', 'aft_r']);
    if (t[k] < 300) k = k === 'aft_l' ? 'aft_r' : 'aft_l';
    const o = k === 'aft_l' ? 'aft_r' : 'aft_l', zh = k === 'aft_l' ? '左' : '右', ozh = k === 'aft_l' ? '右' : '左', kg = t[k];
    return {
      title: `${zh}后舱 OMS 贮箱超压`,
      text: `${zh}后舱 OMS 氧化剂贮箱的压力调节器失效，压力在慢慢上涨，离泄压膜片的破裂压力不到 20%。舱里有 ${KG(kg)} kg 推进剂。`,
      opts: [
        { label: `把${zh}后舱的推进剂放掉`, cost: `彻底排除隐患；少 ${KG(kg)} kg OMS 推进剂，左右也不再对称`,
          run: () => { c.dump(k); return [1, `${zh}后舱的 ${KG(kg)} kg 推进剂放空，超压排除。`]; } },
        { label: `交输到${ozh}后舱`, cost: `推进剂一点不丢；${KG(kg + t[o])} kg 全压在${ozh}侧，进场和着陆时横向重心偏`,
          run: () => { t[o] += t[k]; t[k] = 0; return [1, `推进剂全部交输到${ozh}后舱（${KG(t[o])} kg），${zh}舱排空；着陆时要压住横向不平衡。`]; } },
        { label: '手动放气降压，原地保住', cost: '推进剂和配平都不变；30% 的可能膜片还是破了：推进剂全丢，后机身受损',
          run: () => {
            if (c.roll(0.3)) { c.dump(k); c.hit('aft', 14); return [2, `放气没跟上，泄压膜片破裂：${zh}后舱的推进剂全部喷掉，后机身被腐蚀损伤。`]; }
            return [0, '手动放气把压力稳住了，推进剂一点没丢。'];
          } },
      ],
    };
  } },
  { id: 'dest_wx', p: 1.2, w: [0.55, 0.9], ok: (c) => !c.S.wx, make(c) {
    const kind = c.pick('k', ['storm', 'front']), zh = kind === 'storm' ? '雷暴' : '锋面天气';
    const hold = { dt: 1080, db: 1080 * 0.72 * c.q() }, T = Math.min(c.remT(), 3000), fast = { dt: -0.08 * T, db: 0.16 * T * c.q() };
    return {
      title: `${c.dest}天气转坏`,
      text: kind === 'storm' ? `${c.dest}的预报更新了：按现在的预计到达时间，一片雷暴群正压在机场上空，大约 20 分钟后才移走。`
        : `${c.dest}的预报更新了：按现在的预计到达时间，一条冷锋正好过境——低云、阵雨、大侧风，大约 20 分钟后转好。`,
      opts: [
        { label: '到进场点外盘旋，等它过去', cost: `到达时天气已经转好；多花 18 分钟，多烧约 ${T1(hold.db)} t`,
          run: () => { c.lump(hold); return [0, `在进场点外等了 18 分钟，多烧 ${T1(hold.db)} t；${c.dest}的天气转好了。`]; } },
        { label: '按计划时间到', cost: `不费油；进场和着陆要在${zh}里飞`,
          run: () => { c.S.wx = kind; return [1, `按计划到达，${c.dest}上空正是${zh}。`]; } },
        { label: '加速到 285 kt，抢在它前面到', cost: `最后一段多烧约 ${T1(fast.db)} t；35% 的可能还是没抢到`,
          run: () => {
            c.lump(fast);
            if (c.roll(0.35)) { c.S.wx = kind; return [1, `多烧了 ${T1(fast.db)} t 还是晚了一步，${c.dest}上空正是${zh}。`]; }
            return [0, `抢在前面到了：多烧 ${T1(fast.db)} t，${c.dest}的天气还没变坏。`];
          } },
      ],
    };
  } },
  { id: 'winds', p: 1.3, w: [0.12, 0.6], ok: (c) => c.prop() >= 1200, make(c) {
    const cut = Math.round((800 + 0.02 * c.remB()) / 100) * 100, aft = c.aft(), P = c.prop();
    return {
      title: '加油机余量下调',
      text: `后半程的高空风比预报的不利，每一架加油机都要多飞一段。机队通报：能给你的总油量比计划少 ${T1(cut)} t。任务控制建议放掉用不上的推进剂减重，由你决定。`,
      opts: [
        { label: '不放，推进剂全留着', cost: 'OMS 点火和 RCS 备份都在；余量白白少一截',
          run: () => { c.E.tk -= cut; return [0, `推进剂没动，加油机余量少了 ${T1(cut)} t。`]; } },
        { label: '放掉两个后舱的 OMS 推进剂', need: aft >= 600 ? null : '后舱推进剂不足',
          cost: `机体轻 ${T1(aft)} t，余下航程省油；到达时没有 OMS 点火可用`,
          run: () => { c.E.tk -= cut; c.dump('aft_l', 'aft_r'); return [1, `两个后舱的 ${KG(aft)} kg 推进剂放空，换回一部分余量；最后的滑翔没有 OMS 可用。`]; } },
        { label: '三个贮箱全放', cost: `省得最多（轻 ${T1(P)} t）；OMS 点火和 RCS 备份都没有了`,
          run: () => { c.E.tk -= cut; c.dump('fwd', 'aft_l', 'aft_r'); return [1, `三个贮箱的 ${KG(P)} kg 推进剂全部放空，换回的余量最多；到达时没有任何推进剂。`]; } },
      ],
    };
  } },
  { id: 'tyre', w: [0.45, 0.9], make(c) {
    const k = c.pick('s', ['gear_l', 'gear_r']), zh = k === 'gear_l' ? '左' : '右', low = c.slow(Math.min(400e3, c.rem()), 0.15, 0.3);
    return {
      title: `${zh}主轮胎压下降`,
      text: `在 −30 °C 里冷浸了几个小时，${zh}主起落架外侧轮胎的压力掉到了下限，还在慢慢降。`,
      opts: [
        { label: '降到 3,500 m 飞一段，让轮舱回温', cost: `胎压能回来；多花约 ${MIN(low.dt)} 分钟，多烧约 ${T1(low.db)} t`,
          run: () => { c.lump(low); return [0, `在 3,500 m 飞了一段，胎压回到正常范围；多用 ${MIN(low.dt)} 分钟、${T1(low.db)} t 油。`]; } },
        { label: '保持高度，不管它', cost: '不费油；55% 的可能胎压继续掉，着陆时这只轮胎可能爆',
          run: () => {
            if (c.roll(0.55)) { c.hit(k, 30); return [2, `胎压一路掉到了下限以下：${zh}主起落架有一只轮胎着陆时可能爆。`]; }
            c.hit(k, 6); return [0, '胎压在下限附近稳住了，问题不大。'];
          } },
      ],
    };
  } },
];
const EV = Object.fromEntries(EVENTS.map((e) => [e.id, e]));

/** the crossing's events: one per ~1.5 h of cruise (1-4), each in its own stretch of 0.12..0.9 */
function drawEvents(seed, B) {
  const r = prng(seed ^ 0x9e3779b9), n = clamp(Math.round(B.time / 5400), 1, 4), lo = 0.12, w = (0.9 - lo) / n;
  const tankHi = 0.95 - 7400 / Math.max(B.burn, 1);      // a tanker event needs a regular refuelling after it
  const out = [], used = new Set();
  for (let i = 0; i < n; i++) {
    const f = lo + w * (i + 0.15 + 0.7 * r());
    const pool = EVENTS.filter((e) => !used.has(e.id) && f >= e.w[0] && f <= (e.tanker ? Math.min(e.w[1], tankHi) : e.w[1]));
    let x = r() * pool.reduce((a, e) => a + (e.p || 1), 0);
    const e = pool.find((d) => (x -= d.p || 1) < 0) || pool[pool.length - 1];
    if (!e) continue;
    used.add(e.id); out.push({ id: e.id, f: Math.round(f * 1e4) / 1e4 });
  }
  return out;
}

/** s as LongHaul.begin made it (s.state: what leg 1 handed over, or nothing) -> the game set up in s.ev, s.state */
function initGame(s) {
  if (s.ev && s.ev.v === 1) return s;
  const cr = s.cruise, raw = s.state || null;
  s.cap = s.cap || 9500;
  s.state = normState(raw);
  const seed = hash32(`${s.t0}|${s.route}`);
  const E = s.ev = {
    v: 1, seed, list: [], i: 0, open: false, tp: Date.now(),
    base: { time: Math.max(numOr(cr.time, 1), 1), dist: numOr(cr.dist, 0), burn: Math.max(numOr(cr.burn, 1), 1) },
    f: 0, fuel: clamp(numOr(cr.fuel_in, s.cap), 0, s.cap), t: 0, d: 0, burn: 0, took: 0, refuels: [], top: false,
    tk: 0, kf: 1, ks: 1, mass: Math.max(numOr(raw && raw.mass, 95000), 50000), p0: propSum(s.state), lost: s.state.eng_failed.some(Boolean), fin: false,
    h0: { tanks: { ...s.state.tanks }, apu: [...s.state.apu] },      // as leg 1 handed them over
  };
  E.tk = TK_RESERVE[0] + TK_RESERVE[1] * E.base.burn - margin(s);
  E.list = drawEvents(seed, E.base);
  return s;
}

/** the event the playback stopped at: checked (another one if it makes no sense now) and opened.  -> false:
 *  nothing fits, dropped */
function openEvent(s) {
  const E = s.ev, e = E.list[E.i];
  if (!e) return false;
  const c = ctx(s, E.i), fits = (d) => !d.ok || d.ok(c);
  if (!fits(EV[e.id])) {
    const used = new Set(E.list.map((x) => x.id));
    let pool = EVENTS.filter((d) => !used.has(d.id) && !d.tanker && fits(d));
    const here = pool.filter((d) => E.f >= d.w[0] && E.f <= d.w[1]);
    if (here.length) pool = here;
    if (!pool.length) { E.i++; return false; }
    e.id = pool[Math.min(pool.length - 1, Math.floor(prng(hash32(`${E.seed}|${E.i}|sub`))() * pool.length))].id;
  }
  e.at = Math.round(E.f * 1e4) / 1e4;
  E.open = true;
  return true;
}

function effect(a, b) {        // outlook before and after a choice -> [text, level]
  const out = [], dt = Math.round((b.time - a.time) / 60), dm = b.margin - a.margin;
  if (dt) out.push(`时间 ${dt > 0 ? '+' : '−'}${Math.abs(dt)} 分`);
  let lvl = 0;
  if (Math.abs(dm) >= 50) {
    // the reserve while there is one, then what it means: the fuel at the entry point
    if (b.margin >= 0) out.push(`加油机余量 ${SG(a.margin)} → ${SG(b.margin)} t`);
    else {
      out.push(a.margin >= 0 ? `加油机余量用尽，进场燃油约 ${T1(b.out)} t` : `进场燃油 ${T1(a.out)} → ${T1(b.out)} t`);
      if (b.out < a.out - 50) lvl = b.out < 3000 ? 2 : 1;
    }
  }
  return [out.length ? out.join(' · ') : '时间和燃油不变', lvl];
}
/** the open event as the card shows it: { id, n, of, title, text, opts: [{ label, cost, need, eff, lvl }] };
 *  eff: what the choice does to time and fuel when its dice come out well (tried on a copy) */
function card(s) {
  const E = s.ev, e = E.list[E.i];
  if (!E.open || !e) return null;
  const m = EV[e.id].make(ctx(s, E.i)), now = outlook(s);
  const opts = m.opts.map((o, k) => {
    if (o.need) return { label: o.label, cost: o.cost, need: o.need, eff: '', lvl: 0 };
    const t = { cap: s.cap, to_zh: s.to_zh, state: JSON.parse(JSON.stringify(s.state)), ev: JSON.parse(JSON.stringify(E)) };
    EV[e.id].make(ctx(t, E.i)).opts[k].run();
    const [eff, lvl] = effect(now, outlook(t));
    return { label: o.label, cost: o.cost, need: null, eff, lvl };
  });
  return { id: e.id, n: E.i + 1, of: E.list.length, title: m.title, text: m.text, opts };
}
/** take choice k of the open event (auto: the skipped crossing - the first one, no dice).  -> the log entry */
function choose(s, k, auto = false) {
  const E = s.ev, e = E.list[E.i];
  if (!E.open || !e) return null;
  const m = EV[e.id].make(ctx(s, E.i, auto ? -1 : k));
  if (auto) k = m.opts.findIndex((o) => !o.need);
  const o = m.opts[k];
  if (!o || o.need) return null;
  const [lvl, result] = o.run();
  const rec = { id: e.id, title: m.title, choice: o.label, result, lvl };
  if (auto) rec.auto = true;
  s.state.log.push(rec);
  e.c = k; e.lvl = lvl;
  E.open = false; E.i++;
  return rec;
}
/** the crossing is over: s.cruise as it was really flown, s.state rounded */
function finalize(s) {
  const E = s.ev, cr = s.cruise, S = s.state;
  if (E.fin) return s;
  E.fin = true; E.f = 1; E.open = false; E.i = E.list.length;
  cr.time = E.t; cr.dist = E.d; cr.burn = E.burn;
  cr.refuels = E.refuels.map((r) => ({ f: r.f, took: r.took }));
  cr.n_refuel = cr.refuels.length; cr.took = cr.refuels.reduce((a, r) => a + r.took, 0);
  cr.fuel_out = Math.round(clamp(E.fuel, FUEL_FLOOR, s.cap));
  for (const k of Object.keys(S.tanks)) S.tanks[k] = Math.round(S.tanks[k]);
  S.apu = S.apu.map((v) => Math.round(v * 10) / 10);
  for (const k of PARTS) S.parts[k] = Math.round(S.parts[k]);
  return s;
}
/** skip: the rest of the crossing at once, every remaining event with its first choice and no dice */
function autoRun(s) {
  const E = s.ev;
  if (E.fin) return s;
  for (let guard = 0; guard < 40 && E.f < 1; guard++) {
    if (E.open || (advance(s, 1) === 'event' && openEvent(s))) choose(s, 0, true);
  }
  if (E.fuel < SKIP_MIN_OUT && s.state.log.every((l) => l.auto)) {
    const k = SKIP_MIN_OUT - E.fuel;
    E.fuel += k; E.took += k; E.refuels.push({ f: 1, took: Math.round(k) });
  }
  return finalize(s);
}
/** the game without the screen (tests) */
export const Crossing = { EVENTS, init: initGame, advance, open: openEvent, card, choose, auto: autoRun, finalize, outlook, normState };

// ---------------------------------------------------------------------- the crossing screen
/** what the crossing needs to carry over the page reload */
function load() { try { return JSON.parse(sessionStorage.getItem(KEY) || 'null'); } catch { return null; } }
function save(s) { try { sessionStorage.setItem(KEY, JSON.stringify(s)); } catch { /* private mode */ } }
export function clearCrossing() { sessionStorage.removeItem(KEY); }
export function crossingPending() { return !!load(); }

const LVL = ['ok', 'mid', 'bad'];

class CrossingScreen {
  constructor(s, onAbort) {
    this.s = initGame(s); this.onAbort = onAbort;
    this.ready = false; this.done = null; this._shown = s.ev.refuels.length; this._saved = 0; this._html = {};
    const el = this.el = document.createElement('div');
    el.id = 'lh-cross';
    el.innerHTML = `<div class="lh-box glass">
      <div class="lh-head"><span class="lh-tag">跨洋巡航</span><h2>${s.name}</h2><span class="lh-x dim"></span></div>
      <div class="lh-body"><div class="lh-mapw"><canvas class="lh-map"></canvas><div class="lh-log" data-r="log"></div><div class="lh-card" data-r="card"></div></div>
        <div class="lh-side">
          <dl class="lh-read">
            <div><dt>已飞</dt><dd data-r="dist"></dd></div>
            <div><dt>巡航时间</dt><dd data-r="time"></dd></div>
            <div><dt>高度 · 速度</dt><dd data-r="alt"></dd></div>
            <div><dt>空中加油</dt><dd data-r="ref"></dd></div>
            <div><dt>加油机余量</dt><dd data-r="margin"></dd></div>
            <div><dt>预计进场燃油</dt><dd data-r="out"></dd></div>
          </dl>
          <div class="lh-fuel"><span>燃油</span><div class="fs-gauge"><i></i></div><b data-r="fuel"></b></div>
          <div class="lh-event" data-r="event"></div>
          <dl class="lh-state" data-r="state"></dl>
          <p class="lh-note dim">起飞和爬升你已经飞完了。几个小时的平飞在这里按时间压缩走完，加油机沿途接力；途中遇到的情况由你决断，后果会带进${s.to_zh}的进场。</p>
          <div class="lh-status" data-r="status"></div>
          <div class="lh-go"><button class="lh-abort" data-a="abort">放弃这次航程</button><button class="accent" data-a="skip">跳过巡航 <kbd>Space</kbd></button></div>
        </div></div></div>`;
    document.body.appendChild(el);
    this.r = Object.fromEntries([...el.querySelectorAll('[data-r]')].map((e) => [e.dataset.r, e]));
    this.bar = el.querySelector('.lh-fuel i');
    this.cv = el.querySelector('.lh-map');
    this.btnSkip = el.querySelector('[data-a="skip"]');
    el.addEventListener('click', (e) => {
      const b = e.target.closest('button');
      if (!b || b.disabled) return;
      if (b.dataset.c !== undefined) this.choose(+b.dataset.c);
      else if (b.dataset.a === 'skip') this.skip();
      else if (b.dataset.a === 'abort') this.abort();
    });
    this._key = (e) => {
      const open = this.s.ev.open, d = /^(?:Digit|Numpad)([1-3])$/.exec(e.code);
      const eat = () => { e.preventDefault(); e.stopImmediatePropagation(); };
      if (open && d) { eat(); if (!e.repeat) this.choose(+d[1] - 1); }
      else if (e.code === 'Space' || e.code === 'Enter' || e.code === 'NumpadEnter') { eat(); if (!e.repeat) this.skip(); }
      else if (e.code === 'Escape') eat();
    };
    addEventListener('keydown', this._key, true);
    addEventListener('pagehide', this._ph = () => this._save());
    const cr = s.cruise, E = s.ev;
    this.view = fitView(arc(s.from_ll, s.to_ll, 24), 1);
    this.path = arc(s.from_ll, s.to_ll, 120);
    // the cruise in its own frame: the exit point to the entry point
    this.cpath = arc(cr.exit, cr.entry, 120);
    this._size();
    addEventListener('resize', this._rs = () => this._size());
    landMask().then((m) => { this.mask = m; this._img = null; });
    // back after the reload for the destination site: the open event's card again, or the crossing went on
    // meanwhile (as far as the next event)
    if (s.skip && !E.fin) autoRun(s);
    if (E.open) this._card();
    else if (!E.fin) this._step(clamp((Date.now() - E.tp) / 1000, 0, 15));
    this._logs(); this._save();
    this._last = performance.now();
    this._raf = requestAnimationFrame(this._loop = () => { this.tick(); this._raf = requestAnimationFrame(this._loop); });
  }
  _size() {
    const r = this.cv.getBoundingClientRect(), dpr = Math.min(devicePixelRatio || 1, 2), S = Math.max(160, Math.round(Math.min(r.width, r.height || r.width)));
    this.S = S; this.k = dpr;
    this.cv.width = this.cv.height = S * dpr;
    const v = fitView(arc(this.s.from_ll, this.s.to_ll, 24), S * dpr);
    this.view = v; this._img = null;
  }
  _save() { this.s.ev.tp = Date.now(); this._saved = performance.now(); save(this.s); }
  /** fraction of the crossing flown so far: the playback's own clock, which stops while an event is open */
  frac() { return this.s.ev.f; }
  /** dt seconds of playback */
  _step(dt) {
    const s = this.s, E = s.ev;
    if (E.open || E.f >= 1) return;
    if (advance(s, E.f + dt / s.wall) === 'event') { if (openEvent(s)) this._card(); this._save(); }
    if (E.f >= 1) { finalize(s); this._save(); }
  }
  /** Space / Enter / the button: not while an event waits for its decision */
  skip() {
    const s = this.s;
    if (s.ev.open) { const c = this.r.card; c.classList.remove('nudge'); void c.offsetWidth; c.classList.add('nudge'); return; }
    if (!s.skip) { s.skip = true; autoRun(s); this._logs(); this._save(); }
    this._finish();
  }
  choose(k) {
    const rec = choose(this.s, k);
    if (!rec) return;
    this.r.card.classList.remove('on', 'nudge');
    this._logs(true); this._save();
    this._last = performance.now();
  }
  abort() {
    clearCrossing();
    this.close();
    this.onAbort?.();
  }
  setReady(fn) { this.ready = true; this.done = fn; this._finish(); }
  setStatus(t, bad = false) { this._status = t; this._bad = bad; }
  _finish() { if (this.ready && this.frac() >= 1 && this.done) { const f = this.done; this.done = null; finalize(this.s); this.close(); f(this.s); } }
  close() {
    cancelAnimationFrame(this._raf); removeEventListener('keydown', this._key, true); removeEventListener('resize', this._rs); removeEventListener('pagehide', this._ph);
    this.el.remove();
  }
  /** the open event's card */
  _card() {
    const m = card(this.s), el = this.r.card;
    if (!m) return;
    el.innerHTML = `<div class="lh-chead"><span class="lh-ctag">航路事件 ${m.n} / ${m.of}</span><h3>${m.title}</h3></div>
      <p>${m.text}</p>
      <div class="lh-opts">${m.opts.map((o, k) => `<button data-c="${k}"${o.need ? ' disabled' : ''}><kbd>${k + 1}</kbd><span><b>${o.label}</b><em>${o.cost}</em>${o.need ? `<i class="na">不可用：${o.need}</i>` : `<i class="${LVL[o.lvl]}">${o.eff}</i>`}</span></button>`).join('')}</div>
      <div class="lh-cfoot"><b>按 ${m.opts.map((_, k) => `<kbd>${k + 1}</kbd>`).join(' ')} 或点击选择</b><span>巡航已暂停 · 做出选择之前不能跳过</span></div>`;
    el.classList.add('on');
    el.scrollTop = 0;
  }
  /** what was decided so far, over the foot of the map (flash: the newest just came in) */
  _logs(flash = false) {
    const log = this.s.state.log.slice(-4), el = this.r.log;
    el.innerHTML = log.map((l) => `<div class="${LVL[l.lvl] || 'ok'}"><b>${l.title}</b><span>${l.auto ? '自动 · ' : ''}${l.choice}</span><p>${l.result}</p></div>`).join('');
    if (flash && el.lastElementChild) el.lastElementChild.classList.add('new');
  }
  /** airframe, engines, propellant, APU fuel, destination weather: the rows that are not as they should be */
  _state() {
    const S = this.s.state, rows = [];
    const hurt = PARTS.filter((k) => S.parts[k] < 99.5);
    if (hurt.length) rows.push(['机体', hurt.map((k) => `<i class="${S.parts[k] < 60 ? 'bad' : S.parts[k] < 90 ? 'mid' : ''}">${PART_ZH[k]} ${Math.round(S.parts[k])}%</i>`).join('')]);
    if (S.eng_failed.some(Boolean) || S.eng_cold.some(Boolean)) rows.push(['发动机', [0, 1, 2, 3].map((j) => (S.eng_failed[j] ? `<i class="bad">${j + 1} 失效</i>` : S.eng_cold[j] ? `<i class="mid">${j + 1} 关车</i>` : `<i class="ok">${j + 1}</i>`)).join('')]);
    const t = S.tanks, h0 = this.s.ev.h0, p = (v) => `<i class="${v < 1 ? 'mid' : ''}">${KG(v)}</i>`;
    if (Object.keys(t).some((k) => Math.abs(t[k] - h0.tanks[k]) > 0.5)) { rows.push(['推进剂', `<i>前</i>${p(t.fwd)}<i>左</i>${p(t.aft_l)}<i>右</i>${p(t.aft_r)}<i class="u">kg</i>`]); }
    if (S.apu.some((v, j) => Math.abs(v - h0.apu[j]) > 0.05)) rows.push(['APU 肼', S.apu.map((v) => `<i class="${v <= 0 ? 'bad' : ''}">${v.toFixed(1)}</i>`).join('') + '<i class="u">kg</i>']);
    if (S.wx) rows.push([this.s.to_zh, `<i class="${S.wx === 'storm' ? 'bad' : 'mid'}">${S.wx === 'storm' ? '雷暴' : '锋面天气'}</i>`]);
    return rows.map(([k, v]) => `<div><dt>${k}</dt><dd>${v}</dd></div>`).join('');
  }
  _set(key, html, cls = '') {
    const el = this.r[key];
    if (this._html[key] !== html) { this._html[key] = html; el.innerHTML = html; }
    if (el.className !== cls) el.className = cls;
  }
  tick() {
    const s = this.s, E = s.ev, cr = s.cruise, now = performance.now();
    const dt = Math.min((now - this._last) / 1000, 0.5); this._last = now;
    this._step(dt);
    const f = E.f, o = outlook(s), n = E.refuels.length, fuel = clamp(E.fuel, 0, s.cap);
    if (n > this._shown) {
      const r = E.refuels[n - 1];
      this.r.event.innerHTML = `<b>第 ${n} 次空中加油</b>：加了 ${(r.took / 1000).toFixed(1)} t${E.top && r.f >= topF(E) - 1e-3 ? '（进场前最后一次）' : ''}`;
      this.r.event.classList.remove('on'); void this.r.event.offsetWidth; this.r.event.classList.add('on');
      this._shown = n;
    }
    this._set('dist', `${fmtKm(s.leg1_dist + E.d)} / ${fmtKm(s.dist + o.dist - E.base.dist)} km`);
    const tm = Math.round(E.t / 60);
    this._set('time', `${Math.floor(tm / 60)}:${String(tm % 60).padStart(2, '0')} / ${fmtH(o.time)}`);
    this._set('alt', `${cr.alt} m · ${Math.round(cr.tas * rates(s).ks / 0.514444)} kt`);
    this._set('ref', `${n} / ${o.n} 次`);
    this._set('margin', `${SG(o.margin)} t`, o.margin < 0 ? 'bad' : o.margin < 2000 ? 'mid' : '');
    this._set('out', `${T1(o.out)} t`, o.out < 3000 ? 'bad' : o.out < 5000 ? 'mid' : '');
    this._set('state', this._state(), 'lh-state');
    this.r.fuel.textContent = `${(fuel / 1000).toFixed(1)} t`;
    this.bar.style.width = `${(fuel / s.cap * 100).toFixed(0)}%`;
    this.bar.className = fuel < 1200 ? 'bad' : fuel < 3000 ? 'mid' : '';
    this.btnSkip.disabled = E.open;
    this.el.querySelector('.lh-x').textContent = f < 1 ? `时间压缩 ×${Math.round(E.base.time / s.wall)}` : '';
    const st = this._status || (this.ready ? `${s.to_zh}已就绪` : `正在载入${s.to_zh}…`);
    this.r.status.textContent = E.open ? `${st} · 巡航暂停，等你决断` : f < 1 ? `${st} · 约 ${Math.ceil((1 - f) * s.wall)} 秒后到达` : this.ready ? '到达，交还操纵…' : `已到达${s.to_zh}外海 · ${st}`;
    this.r.status.classList.toggle('bad', !!this._bad);
    if (!E.open && f < 1 && now - this._saved > 400) this._save();
    this.draw(f);
    this._finish();
  }
  draw(f) {
    const v = this.view, g = this.cv.getContext('2d'), k = this.k, E = this.s.ev;
    if (!this._img && this.mask !== undefined) this._img = v.ground(this.mask);
    g.setTransform(1, 0, 0, 1, 0, 0);
    g.clearRect(0, 0, this.cv.width, this.cv.height);
    if (this._img) g.drawImage(this._img, 0, 0); else { g.fillStyle = '#060a12'; g.fillRect(0, 0, this.cv.width, this.cv.height); }
    const line = (pts, col, w, dash = []) => {
      g.strokeStyle = col; g.lineWidth = w * k; g.setLineDash(dash.map((d) => d * k)); g.beginPath();
      pts.forEach((ll, i) => { const [x, y] = v.xy(ll); if (i) g.lineTo(x, y); else g.moveTo(x, y); }); g.stroke(); g.setLineDash([]);
    };
    const cr = this.s.cruise, i = Math.round(f * (this.cpath.length - 1));
    line(this.path, '#ff4cf5', 1.4, [5, 4]);
    // flown: leg 1 (the origin to the exit point), then the cruise so far
    line([this.s.from_ll, cr.exit], '#f0f0ee', 2);
    line(this.cpath.slice(0, i + 1), '#f0f0ee', 2);
    // the refuellings so far
    g.fillStyle = '#45e0ff';
    for (const r of E.refuels) {
      const [x, y] = v.xy(gcInterp(cr.exit, cr.entry, r.f));
      g.beginPath(); g.arc(x, y, 2.2 * k, 0, 2 * Math.PI); g.fill();
    }
    // the events met so far: a diamond in the colour of how it went, the open one outlined and blinking
    E.list.forEach((e, j) => {
      const open = j === E.i && E.open;
      if (e.at === undefined || !(j < E.i || open) || (open && Date.now() % 900 > 600)) return;
      const [x, y] = v.xy(gcInterp(cr.exit, cr.entry, e.at)), r = (open ? 7 : 5) * k;
      g.beginPath(); g.moveTo(x, y - r); g.lineTo(x + r, y); g.lineTo(x, y + r); g.lineTo(x - r, y); g.closePath();
      g.fillStyle = open ? '#060a12' : ['#3dff6e', '#ffe04a', '#ff3b30'][e.lvl] || '#f0f0ee'; g.fill();
      g.strokeStyle = open ? '#ffe04a' : '#060a12'; g.lineWidth = (open ? 1.5 : 1) * k; g.stroke();
    });
    for (const [ll, name] of [[this.s.from_ll, this.s.from_zh], [this.s.to_ll, this.s.to_zh]]) {
      const [x, y] = v.xy(ll);
      g.beginPath(); g.arc(x, y, 4 * k, 0, 2 * Math.PI); g.fillStyle = '#f0f0ee'; g.fill();
      g.setTransform(k, 0, 0, k, 0, 0); label(g, name, x / k, y / k, '#f0f0ee', x < this.cv.width * 0.6); g.setTransform(1, 0, 0, 1, 0, 0);
    }
    // the orbiter: a chevron along the course
    const p = gcInterp(cr.exit, cr.entry, f), q = gcInterp(cr.exit, cr.entry, Math.min(1, f + 0.01));
    const [x, y] = v.xy(p), [x2, y2] = v.xy(f < 0.99 ? q : cr.entry);
    const a = f < 0.99 ? Math.atan2(y2 - y, x2 - x) : this._a ?? Math.atan2(y2 - y, x2 - x); this._a = a;
    g.save(); g.translate(x, y); g.rotate(a); g.scale(k, k);
    g.fillStyle = '#060a12'; g.strokeStyle = '#f0f0ee'; g.lineWidth = 1.5;
    g.beginPath(); g.moveTo(9, 0); g.lineTo(-6, -6); g.lineTo(-3, 0); g.lineTo(-6, 6); g.closePath(); g.stroke(); g.fill();
    g.restore();
  }
}

// ---------------------------------------------------------------------- controller
/** One per page.  begin(): leg 1 is over (FlightSim calls frame() every frame); attach(): the page is built -
 *  the crossing screen that came over a reload finds its flight-sim and starts leg 2 once the link is up. */
export class LongHaul {
  constructor() {
    this.screen = null;
    this._ep = null;
    // a crossing carried over the reload for the destination site: up at once, over the loading screen
    const s = load();
    const field = new URL(location.href).searchParams.get('field');
    if (s && s.phase === 'cross') {
      if (field === s.to) this.screen = new CrossingScreen(s, () => this.hooks?.toast?.('已放弃这次长线航程'));
      else if (Date.now() - s.t0 > 10 * 60e3 || field === s.from) clearCrossing();
    }
  }
  /** fs: the FlightSim, link: the simulator link, field: this page's site, hooks: { switchField, toast } */
  attach(fs, link, field, hooks) {
    this.fs = fs; this.link = link; this.field = field; this.hooks = hooks;
    if (!this.screen) return;
    const t0 = performance.now();
    const iv = setInterval(() => {
      if (!this.screen) { clearInterval(iv); return; }
      if (!link.connected) {
        if (performance.now() - t0 > 30000) this.screen.setStatus('仿真后端没有连上，没法开始进场', true);
        return;
      }
      clearInterval(iv);
      this.screen.setReady((s) => { this.screen = null; clearCrossing(); fs.startLongArrival(s); });
    }, 300);
  }
  /** per frame (FlightSim._jet): leg 1 over -> the crossing */
  frame(st) {
    const lh = st?.pw?.lh;
    if (!lh || lh.leg !== 1 || !lh.done || this.screen || this._ep === st.episode) return;
    this._ep = st.episode;
    this.begin(st, lh);
  }
  begin(st, lh) {
    const plan = (this.fs?.lhPlans || []).find((p) => p.route === lh.route);
    const cr = lh.done.cruise;
    const from_ll = plan?.from_ll || cr.exit, to_ll = plan?.to_ll || cr.entry;
    const s = {
      phase: 'cross', route: lh.route, name: lh.name, from: lh.from, to: lh.to, from_zh: lh.from_zh, to_zh: lh.to_zh,
      from_ll, to_ll, dist: lh.dist, leg1_dist: gcDist(from_ll, cr.exit), cap: plan?.cap || 9500,
      cruise: cr, leg1: lh.done.leg1, t0: Date.now(),
      // propellant, APU fuel, airframe and engines as leg 1 left them (the crossing screen completes it)
      state: lh.done.state || null,
      // wall time of the crossing: ~20 s for a short sea crossing, ~40 s across the Pacific
      wall: clamp(14 + cr.time / 3600 * 1.8, 20, 42), skip: false,
      settings: this.fs?.lhSettings?.() || {},
    };
    save(s);
    this.screen = new CrossingScreen(s, () => { this.hooks?.toast?.('已放弃这次长线航程：飞机停在出境点，按 R 重飞第一段'); this.screen = null; });
    this.fs?.lhSuspend?.();
    this.screen.setStatus(`正在切换到${s.to_zh}…`);
    if (lh.to === this.field) { this.screen.setReady((x) => { this.screen = null; clearCrossing(); this.fs.startLongArrival(x); }); return; }
    // the destination site: the simulator builds it, then the page reloads for it (main.js switchField); the
    // screen comes back up there from sessionStorage
    this.hooks?.switchField?.(lh.to);
    const sc = this.screen;
    setTimeout(() => { if (this.screen === sc && document.visibilityState !== 'hidden') sc.setStatus(`切换到${s.to_zh}失败或太慢：可以放弃这次航程后重试`, true); }, 180000);
  }
}
