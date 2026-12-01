// Head-up display (conformal, orbiter style), flight data panel, control-surface
// diagram and the navigation map.
import * as THREE from 'three';
import { satelliteMap } from './satmap.js';
import { enuToThree } from '../core/frames.js';
import { strokeText, textW } from './strokefont.js';

const D2R = Math.PI / 180;
const _v = new THREE.Vector3(), _p = new THREE.Vector3();
// radar scope: the ranges it steps through by itself [m]; temporaries of drawNavMarks
const RADAR_RANGES = [5000, 10000, 20000, 40000, 80000, 160000];
const _nv = new THREE.Vector3(), _np = new THREE.Vector3(), _nq = new THREE.Quaternion();
const UI_FACE = 'Bahnschrift, "Microsoft YaHei UI", "Microsoft YaHei", "PingFang SC", sans-serif';
const ASCII = /^[\x20-\x7e°·—]*$/;
// half-width of the map's far-field picture [m]: the widest range (180 km) around a vehicle 200 km from the runway
const MAP_FAR_HALF = 420000;
function mapLabel(c, str, x, y, px, col, align = 'left') {
  if (ASCII.test(str)) { strokeText(c, str, x, y, px, col, align, '400', 'middle', 2); return; }
  c.save();
  c.font = `500 ${px}px ${UI_FACE}`; c.textAlign = align; c.textBaseline = 'middle'; c.lineJoin = 'round';
  c.lineWidth = 3; c.strokeStyle = 'rgba(0, 0, 0, 0.85)'; c.strokeText(str, x, y);
  c.fillStyle = col; c.fillText(str, x, y);
  c.restore();
}
const fmt = (v, d = 0) => (v === undefined || v === null || !isFinite(v) ? '—' : v.toFixed(d));

/** Outline of the glide range around the vehicle (simulator state "reach": r = still-air range straight ahead,
 *  turn = turn radius), as [forward, right] in metres along the track: turn by an angle on that radius, then
 *  glide what is left of the range straight - so behind the vehicle the outline comes in by what the turn costs.
 *  A range that ends before the half turn is closed along the two turning circles back to the vehicle. */
export function reachOutline(reach, n = 36) {
  const pts = [], r = Math.max(reach.turn, 1), R0 = Math.max(reach.r, 0), cap = R0 / r;
  for (let i = -n; i <= n; i++) {
    let th = Math.abs(i) / n * Math.PI, rem = R0 - r * th;
    if (th > cap) { th = cap * (Math.PI - th) / Math.max(Math.PI - cap, 1e-6); rem = 0; }
    pts.push([r * Math.sin(th) + rem * Math.cos(th), Math.sign(i) * (r * (1 - Math.cos(th)) + rem * Math.sin(th))]);
  }
  return pts;
}
/** is the point (forward, right) [m] inside that outline */
export function reachHas(reach, f, rt) {
  const P = reachOutline(reach);
  let inside = false;
  for (let i = 0, j = P.length - 1; i < P.length; j = i++) {
    const [xi, yi] = P[i], [xj, yj] = P[j];
    if ((yi > rt) !== (yj > rt) && f < (xj - xi) * (rt - yi) / (yj - yi) + xi) inside = !inside;
  }
  return inside;
}

export class Hud {
  constructor({ canvas, panel, surfCanvas, mapCanvas, vsitCanvas, geometry, world, terrain, imagery = null }) {
    this.dclt = 0;            // HUD MODE DCLT level (SCOM): 0 full, 1 no runway, 2 digital, 3 boresight only
    this.bright = 1;          // HUD BRIGHT knob
    this.vs = vsitCanvas; this.vctx = vsitCanvas ? vsitCanvas.getContext('2d') : null;
    this.profHist = [];
    this.cv = canvas; this.ctx = canvas.getContext('2d');
    this.panel = panel;
    this.surf = surfCanvas; this.sctx = surfCanvas.getContext('2d');
    this.map = mapCanvas; this.mctx = mapCanvas.getContext('2d');
    this.geom = geometry; this.world = world; this.terrain = terrain;
    this.trail = [];
    this._lastPanel = 0;
    this.mapRange = 90000;
    this.mapAuto = true;               // radar scope: the range follows the distance to the target (until the wheel is used)
    this._radarR = 40000;              // ... the range shown, eased toward it [m]
    this._echo = null;                 // ... precipitation echoes: { cv, e, n, half, t }
    // the real ground on the map where the site has satellite imagery (nested levels, drawn coarse to fine over
    // the land-cover picture, which stays under the sea and wherever the imagery has no data)
    this.sat = satelliteMap(imagery, {
      // water as the land-cover picture below draws it: the water mask, or below sea level (the open sea)
      isWater: (e, n) => terrain.landcoverAt(e, n)[3] > 0.05 || terrain.heightAt(e, n) < 0,
      // the map under the imagery takes the sea colour the imagery has, so its edge off the coast does not show
      // ... and the ground beyond the imagery the land colour it has along its rim
      onSea: (sea, land) => { this._buildMapImage(sea || undefined, land); },
    });
    // wheel over the map: zoom (half-width shown, 6..180 km)
    mapCanvas.addEventListener('wheel', (e) => {
      e.preventDefault();
      if (this._radar && this.mapAuto) { this.mapAuto = false; this.mapRange = this._radarR; }
      this.mapRange = Math.max(this._radar ? 3000 : 6000, Math.min(180000, this.mapRange * Math.exp(e.deltaY * 0.0015)));
    }, { passive: false });
    this._buildMapImage();
    this.fields = {};
    panel.querySelectorAll('[data-f]').forEach((el) => { this.fields[el.dataset.f] = el; });
    this.gfields = {};
    panel.querySelectorAll('[data-g]').forEach((el) => { this.gfields[el.dataset.g] = el; });
    this.phaseEls = [...panel.querySelectorAll('#phases span')];
    this.ebar = panel.querySelector('#ebar');
    this._lastGnc = 0;
  }

  resize(w, h, dpr) {
    this.cv.width = Math.round(w * dpr); this.cv.height = Math.round(h * dpr);
    this.cv.style.width = w + 'px'; this.cv.style.height = h + 'px';
    this.dpr = dpr;
  }

  /** the land-cover picture of the whole map; sea: its water colour (the satellite imagery's, once that is known).
   *  Two pictures: the terrain data's own extent (mapImg), and under it the far field beyond its edge (mapFar: the
   *  coast and the land the world continues with out there, render/terrain.js farHeightJS) - a flight that starts
   *  100 km out, or a map zoomed out, has ground under the whole display and not only where the data reaches */
  _buildMapImage(sea = [22, 52, 78], land = null) {
    const T = this.terrain; if (!T) return;
    const N = 512, ext = T.extent / 2;
    // (smooth value noise, 0..1: the far field's land is mottled with it, a flat slab of one colour reads as "no map")
    const hash = (i, j) => { const v = Math.sin(i * 127.1 + j * 311.7) * 43758.5453; return v - Math.floor(v); };
    const noise = (x, y) => {
      const i = Math.floor(x), j = Math.floor(y), u = x - i, v = y - j, a = u * u * (3 - 2 * u), b = v * v * (3 - 2 * v);
      return (hash(i, j) * (1 - a) + hash(i + 1, j) * a) * (1 - b) + (hash(i, j + 1) * (1 - a) + hash(i + 1, j + 1) * a) * b;
    };
    const paint = (half) => {
      const img = document.createElement('canvas');
      img.width = N; img.height = N;
      const c = img.getContext('2d');
      const id = c.createImageData(N, N);
      for (let j = 0; j < N; j++) for (let i = 0; i < N; i++) {
        const e = -half + (i + 0.5) / N * 2 * half, n = half - (j + 0.5) / N * 2 * half;
        const h = T.heightAt(e, n), hx = T.heightAt(e + 300, n), hy = T.heightAt(e, n + 300);
        const lc = T.landcoverAt(e, n);
        let r, g, b;
        if (lc[3] > 0.05 || h < 0) { [r, g, b] = sea; }
        else if (land && (Math.abs(e) >= ext || Math.abs(n) >= ext)) {
          // beyond the data: the imagery's own land colour, mottled (fields and woods at 30 km and 8 km)
          const k = 0.85 + 0.12 * noise(e / 30000, n / 30000) + 0.08 * noise(e / 8000 + 7.3, n / 8000 + 1.9), t = Math.min(1, h / 2600);
          r = land[0] * k + 60 * t; g = land[1] * k + 40 * t; b = land[2] * k + 50 * t;
          if (h > 2300) { r = g = b = 225; }
        } else {
          const t = Math.min(1, h / 2600);
          r = 70 + 90 * t; g = 92 + 60 * t; b = 58 + 70 * t;
          r = r * (1 - lc[0] * 0.45); g = g * (1 - lc[0] * 0.3); b = b * (1 - lc[0] * 0.45);
          if (lc[1] > 0.3) { r += 18; g += 12; }
          if (lc[2] > 0.3) { r = g = b = 120; }
          if (h > 2300) { r = g = b = 225; }
        }
        const sh = THREE.MathUtils.clamp(1 + ((hx - h) - (hy - h)) * -0.004, 0.6, 1.4);
        const o = (j * N + i) * 4;
        id.data[o] = r * sh; id.data[o + 1] = g * sh; id.data[o + 2] = b * sh; id.data[o + 3] = 255;
      }
      c.putImageData(id, 0, 0);
      return img;
    };
    this.mapImg = paint(T.extent / 2);
    this.mapFarHalf = Math.max(T.extent * 2, MAP_FAR_HALF);
    this.mapFar = paint(this.mapFarHalf);
  }

  pushTrail(pos) {
    const last = this.trail[this.trail.length - 1];
    if (!last || Math.hypot(pos[0] - last[0], pos[1] - last[1]) > 150) this.trail.push([pos[0], pos[1], pos[2]]);
    if (this.trail.length > 3000) this.trail.shift();
  }
  clearTrail() { this.trail = []; this.profHist = []; this.mapAuto = true; }
  /** vertical-situation history, fed from every raw simulator state */
  pushProfile(state) {
    const g = state && state.gnc;
    if (!g || !isFinite(g.range_to_go)) return;
    const rtg = g.range_to_go, alt = state.air?.alt ?? state.pos[2];
    if (rtg < 50 && (state.air?.agl ?? alt) > 300) return;          // no plan yet (placeholder range)
    const last = this.profHist[this.profHist.length - 1];
    if (!last || Math.abs(last[0] - rtg) > 120 || Math.abs(last[1] - alt) > 60) this.profHist.push([rtg, alt]);
    if (this.profHist.length > 1500) this.profHist.shift();
  }

  // ------------------------------------------------------------------ HUD optics
  // The symbology is drawn once, in a single flat colour and without any canvas shadow, into an
  // offscreen layer; that layer is then put on screen the way a collimated stroke HUD looks through a
  // camera: a thin bright core, a faint halation from a quarter-resolution blurred copy (the eye's /
  // lens's scatter around a very bright line, not a neon glow), and in the cockpit a weak ghost from the
  // combiner's rear surface.  Brightness follows the ambient light like the real HUD's photocell.
  static SYM = 'rgb(84, 255, 64)';                      // P1 phosphor green (~525 nm) of the orbiter HUD's CRT

  _hudLayers(W, H) {
    let L = this._hl;
    if (!L) {
      const mk = () => { const c = document.createElement('canvas'); return [c, c.getContext('2d')]; };
      const [sym, sctx] = mk(), [halo, hctx] = mk();
      L = this._hl = { sym, sctx, halo, hctx };
    }
    if (L.sym.width !== W || L.sym.height !== H) { L.sym.width = W; L.sym.height = H; }
    const hw = Math.max(1, Math.ceil(W / 2)), hh = Math.max(1, Math.ceil(H / 2));
    if (L.halo.width !== hw || L.halo.height !== hh) { L.halo.width = hw; L.halo.height = hh; }
    return L;
  }

  _composeHud(L, r, clip, night, cockpit) {
    const ctx = this.ctx;
    // halation: half-resolution, slightly blurred copy of the symbol layer (~1.5 mrad, <= 30 %)
    const h = L.hctx, hx = Math.floor(r.x / 2), hy = Math.floor(r.y / 2), hw = Math.ceil(r.w / 2) + 1, hh = Math.ceil(r.h / 2) + 1;
    h.clearRect(hx, hy, hw, hh);
    h.filter = `blur(${(Math.min(3, Math.max(1, 0.07 * (this._ppd || 20))) / 2).toFixed(2)}px)`;
    h.drawImage(L.sym, hx * 2, hy * 2, hw * 2, hh * 2, hx, hy, hw, hh);
    h.filter = 'none';
    // BRIGHT knob x photocell: dimmed at night (if the glow shows, it is too bright)
    const bright = this.bright * (1 - 0.6 * night);
    ctx.save();
    if (clip) { ctx.beginPath(); clip.forEach(([x, y], i) => (i ? ctx.lineTo(x, y) : ctx.moveTo(x, y))); ctx.closePath(); ctx.clip(); }
    // halo and core add up (a brighter core where they overlap); the layer itself is composited
    // normally, which stands in for a symbol luminance far above the sky behind it (pure additive
    // blending in display-referred colour would turn the green cyan over blue sky)
    ctx.globalCompositeOperation = 'lighter';
    ctx.imageSmoothingEnabled = true;
    ctx.globalAlpha = 0.25 * bright;
    ctx.drawImage(L.halo, hx, hy, hw, hh, hx * 2, hy * 2, hw * 2, hh * 2);
    if (cockpit) {                                           // secondary reflection off the combiner's rear face
      ctx.globalAlpha = 0.04 * bright;
      ctx.drawImage(L.sym, r.x, r.y, r.w, r.h, r.x, r.y + Math.max(1, 0.03 * (this._ppd || 20)), r.w, r.h);
    }
    ctx.globalAlpha = bright;
    ctx.drawImage(L.sym, r.x, r.y, r.w, r.h, r.x, r.y, r.w, r.h);
    ctx.restore();
  }

  // ------------------------------------------------------------------ orbiter HUD (cockpit view)
  // Approach-and-land format after the SCOM: boresight, velocity vector, guidance diamond, airspeed
  // (KEAS) and altitude tapes (R = radar altitude), horizon with heading marks, pitch scale, runway
  // outline, flare triangles, normal acceleration, commanded speedbrake, guidance mode.  The display
  // is collimated: symbols are placed by angle in the vehicle frame (or the world frame for the
  // conformal ones) and clipped to the combiner glass.
  drawOrbiterHud(ctx, camera, s, W = this.cv.width, H = this.cv.height) {
    const D = this.dclt | 0;
    const q = s.bodyQuat, a = s.air || {}, g = s.gnc || {};
    const proj = (dir) => {
      _p.copy(camera.position).addScaledVector(dir, 1000).project(camera);
      if (_p.z > 1) return null;
      return [(_p.x * 0.5 + 0.5) * W, (1 - (_p.y * 0.5 + 0.5)) * H];
    };
    const _d = new THREE.Vector3();
    const hp = (azDeg, elDeg) => {            // vehicle-fixed direction (az right, el up), degrees
      const az = azDeg * D2R, el = elDeg * D2R;
      return proj(_d.set(Math.cos(el) * Math.cos(az), Math.sin(el), Math.cos(el) * Math.sin(az)).applyQuaternion(q));
    };
    const c0 = hp(0, 0), c1 = hp(0, 1);
    if (!c0 || !c1) return false;
    // air-data smoothing: the tapes follow a critically damped low-pass of KEAS / altitude (the raw
    // values carry turbulence and sample jitter), the digital windows are sampled and held at 5 Hz
    const now = performance.now(), F = this._hudF || (this._hudF = { t: now, keas: NaN, kv: 0, alt: NaN, av: 0, hold: 0, keasD: NaN, altD: NaN });
    const dts = Math.min(0.1, Math.max(0, (now - F.t) / 1000)); F.t = now;
    const agl0 = a.agl ?? a.alt, radar0 = isFinite(a.agl) && a.agl * 3.28084 < 5000;
    const altRaw = (radar0 ? agl0 : a.alt) * 3.28084;
    const damp = (x, v, target, w) => {                 // critically damped spring, natural frequency w
      if (!isFinite(x) || Math.abs(target - x) > 2000) return [target, 0];
      const acc = w * w * (target - x) - 2 * w * v;
      v += acc * dts; x += v * dts;
      return [x, v];
    };
    if (isFinite(a.keas)) [F.keas, F.kv] = damp(F.keas, F.kv, a.keas, 2 * Math.PI / 0.9);
    if (isFinite(altRaw)) {
      if (F.radar !== radar0) { F.alt = NaN; F.radar = radar0; }
      [F.alt, F.av] = damp(F.alt, F.av, altRaw, 2 * Math.PI / (altRaw < 200 ? 0.35 : 0.9));
    }
    if (now - F.hold > 200 || !isFinite(F.keasD)) { F.hold = now; F.keasD = F.keas; F.altD = F.alt; F.nzD = a.nz; }
    const ppd = Math.hypot(c1[0] - c0[0], c1[1] - c0[1]);              // pixels per degree
    this._ppd = ppd;
    ctx.strokeStyle = Hud.SYM; ctx.fillStyle = Hud.SYM;
    ctx.lineWidth = Math.max(1.1, 0.06 * ppd);                         // ~1 mrad stroke
    ctx.lineCap = 'round'; ctx.lineJoin = 'round';
    let fs = 12;                                                       // character size (px), stroke-written
    const font = (deg) => { fs = Math.max(9, deg * ppd); };
    const fillText = (t, x, y) => strokeText(ctx, t, x, y, fs, Hud.SYM, ctx.textAlign, '400', 'alphabetic', 0, ctx.lineWidth);
    const seg = (p, q2) => { if (p && q2) { ctx.moveTo(p[0], p[1]); ctx.lineTo(q2[0], q2[1]); } };
    // ---- world-referenced: horizon with heading marks, pitch scale
    const fwd = _d.set(1, 0, 0).applyQuaternion(q).clone();
    const hdgV = Math.atan2(fwd.x, -fwd.z);
    const wdir = (hdg, el) => new THREE.Vector3(Math.sin(hdg) * Math.cos(el), Math.sin(el), -Math.cos(hdg) * Math.cos(el));
    // ---- boresight (vehicle x axis): the one symbol every declutter level keeps
    ctx.beginPath();
    ctx.moveTo(c0[0] - 0.9 * ppd, c0[1]); ctx.lineTo(c0[0] - 0.35 * ppd, c0[1]); ctx.lineTo(c0[0] - 0.18 * ppd, c0[1] + 0.25 * ppd);
    ctx.lineTo(c0[0], c0[1]); ctx.lineTo(c0[0] + 0.18 * ppd, c0[1] + 0.25 * ppd); ctx.lineTo(c0[0] + 0.35 * ppd, c0[1]); ctx.lineTo(c0[0] + 0.9 * ppd, c0[1]);
    ctx.stroke();
    if (D >= 3) return true;
    ctx.beginPath();
    const hz = [];
    for (let d = -14; d <= 14; d += 1) hz.push(proj(wdir(hdgV + d * D2R, 0)));
    hz.forEach((p, i) => { if (p) { if (i && hz[i - 1]) ctx.lineTo(p[0], p[1]); else ctx.moveTo(p[0], p[1]); } });
    ctx.stroke();
    const hdgDeg = ((hdgV / D2R) % 360 + 360) % 360;
    font(0.55);
    ctx.textAlign = 'center';
    for (let hv = Math.ceil((hdgDeg - 12) / 5) * 5; hv <= hdgDeg + 12; hv += 5) {
      const p = proj(wdir(hv * D2R, 0)), pu = proj(wdir(hv * D2R, (hv % 10 === 0 ? 0.55 : 0.3) * D2R));
      ctx.beginPath(); seg(p, pu); ctx.stroke();
      if (hv % 10 === 0 && pu) fillText(String(((hv / 10) % 36 + 36) % 36).padStart(2, '0'), pu[0], pu[1] - 0.15 * ppd);
    }
    for (let p = -25; p <= 20 && D < 2; p += 5) {
      if (p === 0) continue;
      const L = proj(wdir(hdgV - 1.6 * D2R, p * D2R)), Lm = proj(wdir(hdgV - 0.5 * D2R, p * D2R));
      const R = proj(wdir(hdgV + 1.6 * D2R, p * D2R)), Rm = proj(wdir(hdgV + 0.5 * D2R, p * D2R));
      if (!L || !R) continue;
      ctx.setLineDash(p < 0 ? [0.35 * ppd, 0.25 * ppd] : []);
      ctx.beginPath(); seg(L, Lm); seg(Rm, R); ctx.stroke();
      ctx.setLineDash([]);
      font(0.5); ctx.textAlign = 'right'; fillText(String(Math.abs(p)), L[0] - 0.2 * ppd, L[1] + 0.18 * ppd);
    }
    // ---- runway outline (conformal)
    const rw = s.rwNow || (this.world && this.world.runway);   // (the alternate after a divert: main.js)
    if (rw && D < 1) {
      const h = rw.heading_deg * D2R, u = [Math.sin(h), Math.cos(h)], v = [u[1], -u[0]], c = rw.center_en || [0, 0];
      const L2 = rw.length / 2, W2 = rw.width / 2, el = rw.elevation || 0;
      const corner = (su, sv) => { const e = c[0] + u[0] * L2 * su + v[0] * W2 * sv, n = c[1] + u[1] * L2 * su + v[1] * W2 * sv; return enuToThree(e, n, el, new THREE.Vector3()).sub(camera.position).normalize(); };
      const pts = [corner(-1, -1), corner(1, -1), corner(1, 1), corner(-1, 1)].map(proj);
      if (pts.every(Boolean)) { ctx.beginPath(); pts.forEach((p, i) => (i ? ctx.lineTo(p[0], p[1]) : ctx.moveTo(p[0], p[1]))); ctx.closePath(); ctx.stroke(); }
    }
    // ---- velocity vector (removed after main gear touchdown) and guidance diamond
    const onGnd = !!s.gear?.wow?.some((w) => w);
    const vv = s.vel3 && s.vel3.lengthSq() > 1 ? proj(s.vel3.clone().normalize()) : null;
    if (vv && !onGnd) {
      const r = 0.42 * ppd;
      ctx.beginPath(); ctx.arc(vv[0], vv[1], r, 0, Math.PI * 2);
      ctx.moveTo(vv[0] - r, vv[1]); ctx.lineTo(vv[0] - 1.25 * ppd, vv[1]);
      ctx.moveTo(vv[0] + r, vv[1]); ctx.lineTo(vv[0] + 1.25 * ppd, vv[1]);
      ctx.moveTo(vv[0], vv[1] - r); ctx.lineTo(vv[0], vv[1] - 0.85 * ppd);
      ctx.stroke();
    }
    // (flown by hand in the game mode the diamond is a director: where the velocity vector has to go - above
    // it: pull, right of it: roll right; ui/flightsim.js fdCue - otherwise the point of the plan ~8 s ahead)
    const cue = s.fdCue && vv && !onGnd ? s.fdCue : null;
    const gd = cue ? [vv[0] + cue.x * 5 * ppd, vv[1] - cue.y * 4 * ppd] : s.guideDir ? proj(s.guideDir) : null;
    if (gd) {
      const r = 0.5 * ppd;
      if (cue && Math.hypot(gd[0] - vv[0], gd[1] - vv[1]) > 1.1 * ppd) {
        const dx = gd[0] - vv[0], dy = gd[1] - vv[1], d = Math.hypot(dx, dy);
        ctx.save(); ctx.setLineDash([0.18 * ppd, 0.18 * ppd]);
        ctx.beginPath(); ctx.moveTo(vv[0] + dx / d * 0.5 * ppd, vv[1] + dy / d * 0.5 * ppd); ctx.lineTo(gd[0] - dx / d * r, gd[1] - dy / d * r); ctx.stroke();
        ctx.restore();
      }
      ctx.beginPath(); ctx.moveTo(gd[0], gd[1] - r); ctx.lineTo(gd[0] + r, gd[1]); ctx.lineTo(gd[0], gd[1] + r); ctx.lineTo(gd[0] - r, gd[1]); ctx.closePath(); ctx.stroke();
      // flare triangles during the pull-up to the inner glideslope and the final flare
      if (/PREFLARE|IGS|FLARE/.test(g.sub || '')) {
        for (const sg of [-1, 1]) {
          const x = gd[0] + sg * 1.9 * ppd, y = gd[1];
          ctx.beginPath(); ctx.moveTo(x, y - 0.35 * ppd); ctx.lineTo(x + 0.3 * ppd, y + 0.25 * ppd); ctx.lineTo(x - 0.3 * ppd, y + 0.25 * ppd); ctx.closePath(); ctx.stroke();
        }
      }
    }
    // ---- airspeed tape (left) and altitude tape (right), vehicle-fixed
    const tape = (az, val, span, minor, major, label, align, rLetter, digital) => {
      if (!isFinite(val)) return;
      const top = hp(az, 4.2), bot = hp(az, -4.2);
      if (!top || !bot) return;
      const dir = align === 'right' ? -1 : 1;
      if (D < 2) {                                // DCLT 2: the tapes become digital windows
      ctx.beginPath(); seg(top, bot); ctx.stroke();
      font(0.55);
      ctx.textAlign = align;
      for (let t = Math.ceil((val - span) / minor) * minor; t <= val + span; t += minor) {
        const el = (t - val) / span * 4.2;
        const p = hp(az, el); if (!p) continue;
        const big = Math.abs(t % major) < 1e-6;
        ctx.beginPath(); ctx.moveTo(p[0], p[1]); ctx.lineTo(p[0] + dir * (big ? 0.5 : 0.28) * ppd, p[1]); ctx.stroke();
        if (big && Math.abs(el) > 0.8) fillText(label(t), p[0] + dir * 0.65 * ppd, p[1] + 0.2 * ppd);
      }
      }
      // current value window: the moving scale is masked behind it (the stroke HUD never draws there)
      const m = hp(az, 0);
      const bw = 2.5 * ppd, bh = 0.85 * ppd, bx = align === 'right' ? m[0] - 0.55 * ppd - bw : m[0] + 0.55 * ppd;
      ctx.clearRect(bx, m[1] - bh / 2, bw, bh);
      ctx.beginPath(); ctx.rect(bx, m[1] - bh / 2, bw, bh); ctx.stroke();
      ctx.beginPath(); ctx.moveTo(m[0] + dir * 0.05 * ppd, m[1]); ctx.lineTo(m[0] + dir * 0.55 * ppd, m[1] - 0.3 * ppd); ctx.lineTo(m[0] + dir * 0.55 * ppd, m[1] + 0.3 * ppd); ctx.closePath(); ctx.stroke();
      font(0.68); ctx.textAlign = 'center';
      fillText(label(digital ?? val, true), bx + bw / 2, m[1] + 0.25 * ppd);
      if (rLetter) { font(0.6); fillText('R', bx + bw / 2, m[1] + 1.15 * ppd); }
    };
    tape(-6.3, F.keas, 25, 5, 10, (t) => String(Math.round(t)), 'right', false, F.keasD);
    const radar = radar0, altFt = F.alt;
    const span = altFt > 3000 ? 1000 : altFt > 600 ? 250 : 60;
    tape(6.3, altFt, span, span / 5, span, (t, cur) => (cur ? String(Math.round(t / (altFt > 1000 ? 10 : 1)) * (altFt > 1000 ? 10 : 1)) : String(Math.round(t))), 'left', radar, F.altD);
    // ---- lower status line: Nz, guidance mode, commanded speedbrake
    font(0.62);
    const b1 = hp(-5.6, -6.0), b2 = hp(0, -6.0), b3 = hp(5.6, -6.0);
    if (b1) { ctx.textAlign = 'center'; fillText(`${isFinite(F.nzD) ? F.nzD.toFixed(1) : '-'} G`, b1[0], b1[1]); }
    const mode = { ACQ: 'TAEM ACQ', HAC: 'TAEM HDG', PRF: 'TAEM PRFNL', MAXRANGE: 'MXRNG', HOLD: 'HOLD', OGS: 'OGS', PREFLARE: 'FLARE', IGS: 'FLARE', FLARE: 'FNLFL' }[g.sub] || (g.phase === 'TOUCHDOWN' ? 'DEROT' : g.phase === 'ROLLOUT' ? 'ROLLOUT' : '');
    if (b2 && mode) { ctx.textAlign = 'center'; fillText(mode, b2[0], b2[1]); }
    const sbc = s.cmd && isFinite(s.cmd.speedbrake) ? s.cmd.speedbrake : (s.surf ? s.surf.speedbrake : NaN);
    if (b3 && isFinite(sbc)) { ctx.textAlign = 'center'; fillText(`SB ${Math.round(sbc / 98.6 * 100)}`, b3[0], b3[1]); }
    if (onGnd && b1) {                          // rollout: groundspeed with G after nose gear touchdown
      const gsKt = Math.hypot(s.vel[0], s.vel[1]) * 1.943844, ng = s.gear?.wow?.[0];
      const p = hp(-5.6, 3.4); if (p) { ctx.textAlign = 'center'; fillText(`${Math.round(gsKt)}${ng ? ' G' : ''}`, p[0], p[1]); }
    }
    return true;
  }

  // ------------------------------------------------------------------ HUD
  // The flight deck outside the game mode keeps the orbiter's own HUD on its combiner glass; everywhere else (the
  // chase views, and the flight deck in the game mode) the head-up symbology covers the whole view.  Both go
  // through the same optics: drawn flat into the symbol layer, then composited with halation (and in the flight
  // deck the combiner ghost).
  drawHud(camera, state, visible, cockpit = false, clip = null) {
    const ctx = this.ctx, W = this.cv.width, H = this.cv.height;
    ctx.clearRect(0, 0, W, H);
    if (state?.navMarks) this.drawNavMarks(camera, state.navMarks);
    if (!state) return;
    const combiner = cockpit && !state.game;
    if (combiner ? !(clip && state.bodyQuat) : !visible) return;
    let r = { x: 0, y: 0, w: W, h: H };
    if (combiner) {
      // region the symbology can reach: the combiner's screen footprint
      const xs = clip.map((p) => p[0]), ys = clip.map((p) => p[1]);
      const x0 = Math.max(0, Math.floor(Math.min(...xs)) - 2), y0 = Math.max(0, Math.floor(Math.min(...ys)) - 2);
      const x1 = Math.min(W, Math.ceil(Math.max(...xs)) + 2), y1 = Math.min(H, Math.ceil(Math.max(...ys)) + 2);
      if (x1 <= x0 || y1 <= y0) return;
      r = { x: x0, y: y0, w: x1 - x0, h: y1 - y0 };
    }
    const L = this._hudLayers(W, H), s = L.sctx;
    s.setTransform(1, 0, 0, 1, 0, 0);
    s.clearRect(0, 0, W, H);
    s.save();
    const ok = combiner ? this.drawOrbiterHud(s, camera, state) : this.drawFlightHud(s, camera, state, cockpit);
    s.restore();
    if (ok) this._composeHud(L, r, combiner ? clip : null, state.night || 0, cockpit);
  }

  /** the part of the width [canvas px] the panels docked at the sides leave free between y0 and y1 (re-measured
   *  twice a second: a layout read) */
  _clearBand(W, y0, y1) {
    const now = performance.now(), B = this._band, k = this.dpr || 1;
    if (B && now - B.t < 500 && B.W === W) return B.v;
    let l = 0, r = W;
    for (const el of document.querySelectorAll('#flight, #settings, #vsit, #fs-sys')) {
      if (!el.getClientRects().length) continue;                       // display: none
      const b = el.getBoundingClientRect();
      if (b.width < 2 || b.bottom * k < y0 || b.top * k > y1) continue;
      if ((b.left + b.right) / 2 * k < W / 2) l = Math.max(l, b.right * k); else r = Math.min(r, b.left * k);
    }
    this._band = { t: now, W, v: [l, r] };
    return this._band.v;
  }

  /** Head-up symbology over the whole view (the chase camera, and the flight deck in the game mode), sized with
   *  the window.  Conformal: horizon and pitch ladder, runway outline, the nose (waterline), the velocity vector
   *  and the director diamond.  Fixed on the screen: heading tape with the track and the runway-bearing bugs, bank
   *  scale, airspeed and altitude tapes with digital windows, and around them Mach, ground speed, angle of attack,
   *  load factor, vertical speed, flight-path angle, runway and distance, energy against the plan, guidance mode,
   *  speedbrake, gear, wind on the runway, throttle and fuel.  s.game: metres and m/s (the game mode's units),
   *  otherwise feet; s.lip: the bottom of the outside view in the flight deck (world/cockpit.js lipPoint).
   *  DCLT: 1 drops the runway, 2 the pitch ladder and the moving tape scales, 3 everything but the nose, the
   *  velocity vector and the director. */
  drawFlightHud(ctx, camera, s, cockpit = false) {
    const W = this.cv.width, H = this.cv.height, k = this.dpr || 1, D = this.dclt | 0;
    const a = s.air || {}, g = s.gnc || {}, pw = s.pw && !s.pw.glide ? s.pw : null, metric = !!s.game;
    const u = k * Math.max(0.7, Math.min(1.7, Math.min(W / k / 1500, H / k / 800)));     // size unit [px]
    const proj = (dir) => {
      _p.copy(camera.position).addScaledVector(dir, 1000).project(camera);
      if (_p.z > 1) return null;
      return [(_p.x * 0.5 + 0.5) * W, (1 - (_p.y * 0.5 + 0.5)) * H];
    };
    // ---- layout: the band of the screen the symbology may use, the tapes in its middle
    const top = H * (cockpit ? 0.04 : 0.06);
    const bot = cockpit ? (s.lip ? Math.max(H * 0.45, Math.min(s.lip[1] - 4 * u, H * 0.82)) : H * 0.62) : H * (s.game ? 0.85 : 0.92);
    const cx = W / 2, cTop = top + 64 * u, cBot = bot - 184 * u;
    const th = Math.max(56 * u, Math.min(0.2 * H, (cBot - cTop) / 2)), cy = cTop + th;
    // (the tapes, their windows and the rows under them stay clear of the panels docked at the sides)
    const [bl, br] = this._clearBand(W, cy - th - 40 * u, cy + th + 190 * u);
    const half = Math.max(170 * u, Math.min(0.29 * W, 520 * u, cx - bl - 140 * u, br - cx - 176 * u)), xl = cx - half, xr = cx + half;
    // ---- values: the tapes follow a short low-pass, the digital windows are held at ~5 Hz
    const now = performance.now(), F = this._fh || (this._fh = { t: now, hold: 0, d: {} });
    const dt = Math.min(0.1, Math.max(0, (now - F.t) / 1000)); F.t = now;
    const lp = (key, v, jump) => {
      if (!isFinite(v)) return NaN;
      const x = F[key];
      return (F[key] = !isFinite(x) || Math.abs(v - x) > jump ? v : x + (v - x) * Math.min(1, dt / 0.12));
    };
    const tick = now - F.hold > 180; if (tick) F.hold = now;
    const dig = (key, v) => { if (tick || !(key in F.d)) F.d[key] = v; return F.d[key]; };
    const aglG = a.agl_gear ?? a.agl, radar = isFinite(aglG) && aglG < 1500;
    const AU = metric ? 1 : 3.28084, altV = (radar ? Math.max(aglG, 0) : a.alt) * AU;
    if (F.radar !== radar) { F.alt = NaN; F.radar = radar; }
    const altS = lp('alt', altV, 600), keasS = lp('keas', a.keas, 60);
    const onGnd = !!s.gear?.wow?.some(Boolean), w = s.warn || {};
    const wrap = (d) => ((d + 540) % 360) - 180;
    // ---- pens: one phosphor green, caution yellow and warning red; no canvas glow and no dark edging - the
    // layer's optics add the halation, and the characters are stroke-written with the symbols' own pen
    const SYM = Hud.SYM, CAU = 'rgb(255, 224, 74)', WRN = 'rgb(255, 72, 56)';
    this._ppd = 16 * u;
    ctx.save();
    ctx.lineCap = 'round'; ctx.lineJoin = 'round';
    const pen = (c = SYM, lw = 1.8) => { ctx.strokeStyle = c; ctx.fillStyle = c; ctx.lineWidth = Math.max(1.1, lw * 0.8 * u); };
    let fs = 14 * u, fb = false;
    const font = (px, bold = false) => { fs = px * u; fb = bold; };
    const txt = (str, x, y, align = 'left') => strokeText(ctx, str, x, y, fs, ctx.strokeStyle, align, '400', 'alphabetic', 0, Math.max(1.1, fs * (fb ? 0.085 : 0.075)));
    // (a digital window masks whatever lies under it: a stroke HUD never draws there)
    const mask = () => { ctx.save(); ctx.globalCompositeOperation = 'destination-out'; ctx.fill(); ctx.restore(); };
    const line = (x0, y0, x1, y1) => { ctx.moveTo(x0, y0); ctx.lineTo(x1, y1); };
    pen();

    // ================================================================= conformal symbology
    const fwdC = camera.getWorldDirection(_v).clone();
    const azC = Math.atan2(fwdC.x, -fwdC.z);                        // camera azimuth from north (three -Z), clockwise
    const dirFrom = (hdg, el) => new THREE.Vector3(Math.sin(hdg) * Math.cos(el), Math.sin(el), -Math.cos(hdg) * Math.cos(el));
    // ---- horizon and pitch ladder (kept between the tapes, out of the heading tape and the bank scale)
    font(14);
    ctx.save();
    ctx.beginPath();
    ctx.rect(xl + 26 * u, top + 74 * u, 2 * half - 52 * u, bot - 30 * u - (top + 74 * u));
    ctx.rect(cx - 132 * u, top + 74 * u, 264 * u, 96 * u);
    ctx.clip('evenodd');
    for (let p = -45; p <= 45; p += 5) {
      if (D >= 2 && p !== 0) continue;
      const el = p * D2R, A = proj(dirFrom(azC - 4 * D2R, el)), B = proj(dirFrom(azC + 4 * D2R, el));
      if (!A || !B) continue;
      const mx = (A[0] + B[0]) / 2, my = (A[1] + B[1]) / 2;
      if (my < top + 92 * u || my > bot - 10 * u) continue;
      const dx = B[0] - A[0], dy = B[1] - A[1], L = Math.hypot(dx, dy) || 1, ux = dx / L, uy = dy / L;
      const gap = (p === 0 ? 130 : 64) * u, len = p === 0 ? Math.max(120 * u, half - 190 * u) : 88 * u;
      ctx.setLineDash(p < 0 ? [8 * u, 6 * u] : []);
      ctx.beginPath();
      line(mx - ux * (gap + len), my - uy * (gap + len), mx - ux * gap, my - uy * gap);
      line(mx + ux * gap, my + uy * gap, mx + ux * (gap + len), my + uy * (gap + len));
      if (p !== 0) {
        // end ticks toward the horizon
        const t = (p > 0 ? 10 : -10) * u;
        line(mx - ux * (gap + len), my - uy * (gap + len), mx - ux * (gap + len) - uy * t, my - uy * (gap + len) + ux * t);
        line(mx + ux * (gap + len), my + uy * (gap + len), mx + ux * (gap + len) - uy * t, my + uy * (gap + len) + ux * t);
      }
      ctx.stroke();
      ctx.setLineDash([]);
      if (p !== 0) {
        const lx = gap + len + 16 * u;
        txt(String(Math.abs(p)), mx + ux * lx, my + uy * lx + 5 * u, 'center');
        txt(String(Math.abs(p)), mx - ux * lx, my - uy * lx + 5 * u, 'center');
      }
    }
    ctx.restore();
    // ---- runway outline
    const rw = s.rwNow || (this.world && this.world.runway);
    if (rw && D < 1) {
      const h = rw.heading_deg * D2R, ru = [Math.sin(h), Math.cos(h)], rv = [ru[1], -ru[0]], c = rw.center_en || [0, 0];
      const L2 = rw.length / 2, W2 = rw.width / 2, el = rw.elevation || 0;
      const corner = (su, sv) => proj(enuToThree(c[0] + ru[0] * L2 * su + rv[0] * W2 * sv, c[1] + ru[1] * L2 * su + rv[1] * W2 * sv, el, new THREE.Vector3()).sub(camera.position).normalize());
      const pts = [corner(-1, -1), corner(1, -1), corner(1, 1), corner(-1, 1)];
      if (pts.every(Boolean)) {
        ctx.save(); ctx.lineWidth = 1.3 * u;
        ctx.beginPath(); pts.forEach((p, i) => (i ? ctx.lineTo(p[0], p[1]) : ctx.moveTo(p[0], p[1]))); ctx.closePath(); ctx.stroke();
        ctx.restore();
      }
    }
    // ---- the nose (waterline)
    if (s.bodyQuat) {
      const n = proj(_v.set(1, 0, 0).applyQuaternion(s.bodyQuat).clone());
      if (n && n[1] > top && n[1] < bot + 40 * u) {
        ctx.beginPath();
        ctx.moveTo(n[0] - 26 * u, n[1]); ctx.lineTo(n[0] - 10 * u, n[1]); ctx.lineTo(n[0] - 5 * u, n[1] + 7 * u); ctx.lineTo(n[0], n[1]);
        ctx.lineTo(n[0] + 5 * u, n[1] + 7 * u); ctx.lineTo(n[0] + 10 * u, n[1]); ctx.lineTo(n[0] + 26 * u, n[1]);
        ctx.stroke();
      }
    }
    // ---- velocity vector, and the director diamond (flown by hand in the game mode: where the velocity vector has
    // to go - above it: pull, right of it: roll right; ui/flightsim.js fdCue - otherwise the plan's point ~8 s ahead)
    const v3 = s.vel3;
    let fpm = null;
    if (v3 && v3.lengthSq() > 1 && !(cockpit && onGnd)) {
      const m = fpm = proj(v3.clone().normalize());
      if (m) {
        const r = 10 * u;
        ctx.save(); ctx.lineWidth = 2.2 * u;
        ctx.beginPath(); ctx.arc(m[0], m[1], r, 0, Math.PI * 2);
        line(m[0] - r, m[1], m[0] - 30 * u, m[1]); line(m[0] + r, m[1], m[0] + 30 * u, m[1]); line(m[0], m[1] - r, m[0], m[1] - 21 * u);
        ctx.stroke(); ctx.restore();
      }
    }
    const cue = s.fdCue && fpm ? s.fdCue : null;
    const gd = cue ? [fpm[0] + cue.x * 118 * u, fpm[1] - cue.y * 92 * u] : s.guideDir ? proj(s.guideDir) : null;
    if (gd) {
      const on = cue && Math.abs(cue.x) < 0.1 && Math.abs(cue.y) < 0.13, r = (cue ? 16 : 13) * u;
      ctx.save();
      pen(SYM, cue ? 2.4 : 2.0);
      ctx.beginPath(); ctx.moveTo(gd[0], gd[1] - r); ctx.lineTo(gd[0] + r, gd[1]); ctx.lineTo(gd[0], gd[1] + r); ctx.lineTo(gd[0] - r, gd[1]); ctx.closePath(); ctx.stroke();
      if (cue && !on) {
        const dx = gd[0] - fpm[0], dy = gd[1] - fpm[1], d = Math.hypot(dx, dy);
        if (d > 32 * u) {
          ctx.lineWidth = 1.3 * u; ctx.setLineDash([5 * u, 5 * u]);
          ctx.beginPath(); line(fpm[0] + dx / d * 12 * u, fpm[1] + dy / d * 12 * u, gd[0] - dx / d * r, gd[1] - dy / d * r); ctx.stroke();
        }
      }
      // flare triangles during the pull-up to the inner glideslope and the final flare
      if (/PREFLARE|IGS|FLARE/.test(g.sub || '')) {
        ctx.setLineDash([]); ctx.lineWidth = 1.8 * u;
        for (const sg of [-1, 1]) {
          const x = gd[0] + sg * 46 * u, y = gd[1];
          ctx.beginPath(); ctx.moveTo(x, y - 9 * u); ctx.lineTo(x + 8 * u, y + 7 * u); ctx.lineTo(x - 8 * u, y + 7 * u); ctx.closePath(); ctx.stroke();
        }
      }
      ctx.restore();
    }
    if (D >= 3) { ctx.restore(); return true; }

    // ================================================================= fixed on the screen
    pen();
    // ---- heading tape: vehicle heading, the ground track (circle) and the bearing of the runway (diamond)
    const hdg = isFinite(a.psi) ? a.psi : ((azC / D2R) % 360 + 360) % 360;
    {
      const ty = top + 30 * u, ppd = 8.6 * u, hs = Math.min(30, (half - 20 * u) / ppd);
      ctx.beginPath();
      line(cx - hs * ppd, ty, cx + hs * ppd, ty);
      for (let hv = Math.ceil((hdg - hs) / 5) * 5; hv <= hdg + hs; hv += 5) {
        const x = cx + (hv - hdg) * ppd;
        line(x, ty, x, ty - (hv % 10 === 0 ? 11 : 6) * u);
      }
      ctx.stroke();
      font(14);
      for (let hv = Math.ceil((hdg - hs) / 10) * 10; hv <= hdg + hs; hv += 10) {
        const d = ((hv % 360) + 360) % 360;
        txt({ 0: 'N', 90: 'E', 180: 'S', 270: 'W' }[d] || String(d).padStart(3, '0'), cx + (hv - hdg) * ppd, ty - 16 * u, 'center');
      }
      // window with the heading
      ctx.beginPath();
      ctx.moveTo(cx, ty + 3 * u); ctx.lineTo(cx - 7 * u, ty + 11 * u); ctx.lineTo(cx - 34 * u, ty + 11 * u); ctx.lineTo(cx - 34 * u, ty + 37 * u);
      ctx.lineTo(cx + 34 * u, ty + 37 * u); ctx.lineTo(cx + 34 * u, ty + 11 * u); ctx.lineTo(cx + 7 * u, ty + 11 * u); ctx.closePath(); mask(); ctx.stroke();
      font(20, true); txt(String(Math.round(dig('hdg', hdg)) % 360).padStart(3, '0'), cx, ty + 31 * u, 'center');
      // bugs
      const bug = (deg, draw) => { const d = wrap(deg - hdg), cl = Math.max(-hs, Math.min(hs, d)); draw(cx + cl * ppd, Math.abs(d) > hs); };
      if (isFinite(a.track) && (a.gs ?? 99) > 10) bug(a.track, (x, off) => { if (off) return; ctx.beginPath(); ctx.arc(x, ty + 6 * u, 4.2 * u, 0, Math.PI * 2); ctx.stroke(); });
      if (rw && s.pos) {
        const c = rw.center_en || [0, 0], brg = Math.atan2(c[0] - s.pos[0], c[1] - s.pos[1]) / D2R;
        if (Math.hypot(c[0] - s.pos[0], c[1] - s.pos[1]) > 2500) {
          bug(brg, (x, off) => {
            ctx.save(); pen(SYM, 1.8); if (off) ctx.globalAlpha = 0.6;
            const y = ty - 4 * u, r = 6 * u;
            ctx.beginPath(); ctx.moveTo(x, y - r); ctx.lineTo(x + r, y); ctx.lineTo(x, y + r); ctx.lineTo(x - r, y); ctx.closePath(); ctx.stroke();
            ctx.restore();
          });
        }
      }
      // ---- bank scale under it: fixed marks on a short arc, the pointer inside it shows the bank
      const Rb = 120 * u, by0 = ty + 58 * u + Rb;
      ctx.beginPath();
      for (const d of [-60, -45, -30, -20, -10, 0, 10, 20, 30, 45, 60]) {
        const an = d * D2R, l = (d === 0 ? 15 : d % 30 === 0 ? 12 : 7) * u, sx = Math.sin(an), cs = Math.cos(an);
        line(cx + sx * Rb, by0 - cs * Rb, cx + sx * (Rb + l), by0 - cs * (Rb + l));
      }
      ctx.stroke();
      if (isFinite(a.phi)) {
        const an = -Math.max(-70, Math.min(70, a.phi)) * D2R, sx = Math.sin(an), cs = Math.cos(an), big = Math.abs(a.phi) > 50;
        const tip = [cx + sx * (Rb - 3 * u), by0 - cs * (Rb - 3 * u)], bx = cx + sx * (Rb - 18 * u), by = by0 - cs * (Rb - 18 * u);
        ctx.save(); if (big) pen(CAU, 2.0);
        ctx.beginPath(); ctx.moveTo(tip[0], tip[1]); ctx.lineTo(bx + cs * 8 * u, by + sx * 8 * u); ctx.lineTo(bx - cs * 8 * u, by - sx * 8 * u); ctx.closePath(); ctx.stroke();
        if (Math.abs(a.phi) >= 5) { font(13); txt(`${Math.round(Math.abs(dig('phi', a.phi)))}°`, cx + sx * (Rb - 34 * u), by0 - cs * (Rb - 34 * u) + 5 * u, 'center'); }
        ctx.restore();
      }
    }
    // ---- airspeed tape (left)
    const kt = isFinite(a.gs) ? a.gs * 1.943844 : (s.vel ? Math.hypot(s.vel[0], s.vel[1]) * 1.943844 : NaN);
    if (isFinite(keasS)) {
      const span = 55, ppk = th / span;
      if (D < 2) {
      ctx.beginPath();
      line(xl, cy - th, xl, cy + th);
      for (let t = Math.max(0, Math.ceil((keasS - span) / 5) * 5); t <= keasS + span; t += 5) {
        const y = cy - (t - keasS) * ppk;
        line(xl, y, xl - (t % 10 === 0 ? 13 : 7) * u, y);
      }
      ctx.stroke();
      font(14);
      for (let t = Math.max(0, Math.ceil((keasS - span) / 20) * 20); t <= keasS + span; t += 20) {
        const y = cy - (t - keasS) * ppk;
        if (Math.abs(y - cy) > 30 * u) txt(String(t), xl - 20 * u, y + 5 * u, 'right');
      }
      }
      // the speed the jet's guidance holds (amber caret on the tape)
      const vt = pw?.tel?.target?.keas;
      if (isFinite(vt) && Math.abs(vt - keasS) < span) {
        const y = cy - (vt - keasS) * ppk;
        ctx.save(); pen(SYM, 1.8); ctx.beginPath(); ctx.moveTo(xl + 3 * u, y); ctx.lineTo(xl + 15 * u, y - 7 * u); ctx.lineTo(xl + 15 * u, y + 7 * u); ctx.closePath(); ctx.stroke(); ctx.restore();
      }
      // digital window
      const bad = s.inc?.airdata_bad, alarm = w.valid && (w.overspeed || w.stall);
      ctx.save(); if (alarm || bad) pen(WRN, 2.0);
      const x0 = xl - 132 * u, x1 = xl - 18 * u;
      ctx.beginPath(); ctx.moveTo(xl - 3 * u, cy); ctx.lineTo(x1, cy - 9 * u); ctx.lineTo(x1, cy - 23 * u); ctx.lineTo(x0, cy - 23 * u); ctx.lineTo(x0, cy + 23 * u); ctx.lineTo(x1, cy + 23 * u); ctx.lineTo(x1, cy + 9 * u); ctx.closePath();
      mask();
      ctx.stroke();
      font(32, true); txt(bad ? '---' : String(Math.round(dig('keas', keasS))), x1 - 8 * u, cy + 11.5 * u, 'right');
      ctx.restore();
      font(12.5); txt('KEAS kt', x0, cy - 30 * u);
    }
    // (rows under the two tapes: label left, value right)
    const rows = (x, wd) => {
      const y0 = cy + th + 28 * u, dy = 22 * u;
      return (i, lab, val, c) => {
        ctx.save(); if (c) pen(c); font(16); txt(lab, x, y0 + i * dy); font(16, true); txt(val, x + wd, y0 + i * dy, 'right'); ctx.restore();
      };
    };
    {
      // under it: Mach, ground speed, angle of attack, load factor, speedbrake (actual, and the command when it
      // differs), gear, and the thrust of the jet / on the ground the brakes and the chute
      const row = rows(xl - 132 * u, 132 * u);
      row(0, 'M', fmt(a.mach, 2));
      row(1, 'GS', isFinite(kt) ? `${Math.round(dig('gs', kt))} kt` : '—');
      row(2, 'α', `${fmt(dig('alpha', a.alpha), 1)}°`, w.valid && w.stall ? WRN : null);
      row(3, 'G', fmt(dig('nz', a.nz), 2), Math.abs(a.nz ?? 1) > 2.2 ? CAU : null);
      const sb = s.surf && isFinite(s.surf.speedbrake) ? s.surf.speedbrake / 98.6 * 100 : NaN;
      const sbc = s.surf_cmd && isFinite(s.surf_cmd.speedbrake) ? s.surf_cmd.speedbrake / 98.6 * 100 : NaN;
      if (isFinite(sb)) row(4, 'SB', `${isFinite(sbc) && Math.abs(sbc - sb) > 8 ? `→${Math.round(sbc)} ` : ''}${Math.round(sb)}%`);
      const gp = s.gear?.pos ?? 0, moving = gp >= 0.03 && gp <= 0.95;
      row(5, 'GEAR', gp > 0.95 ? 'DN' : gp < 0.03 ? 'UP' : `${Math.round(gp * 100)}%`, moving ? CAU : null);
      if (onGnd && ((s.brakes || 0) > 0.05 || (s.chute || 0) > 0.01)) {
        row(6, (s.chute || 0) > 0.01 ? 'CHUTE' : 'BRK', (s.brakes || 0) > 0.05 ? `${(s.chute || 0) > 0.01 ? 'BRK ' : ''}${Math.round(s.brakes * 100)}%` : 'OUT');
      } else if (pw?.eng) {
        const n1 = pw.eng.n.reduce((x, y) => x + y, 0) / pw.eng.n.length;
        row(6, 'THR', `${Math.round(n1)}%`);
      }
    }
    // ---- altitude tape (right): height of the wheels over the ground below 1500 m (R), else altitude
    if (isFinite(altS)) {
      const [span, minor, major] = altS > 3000 ? [1000, 100, 500] : altS > 600 ? [250, 50, 100] : altS > 100 ? [60, 10, 20] : [25, 5, 10];
      const ppu = th / span;
      if (D < 2) {
      ctx.beginPath();
      line(xr, cy - th, xr, cy + th);
      for (let t = Math.max(0, Math.ceil((altS - span) / minor) * minor); t <= altS + span; t += minor) {
        const y = cy - (t - altS) * ppu;
        line(xr, y, xr + (Math.abs(t % major) < 1e-6 ? 13 : 7) * u, y);
      }
      ctx.stroke();
      font(14);
      for (let t = Math.max(0, Math.ceil((altS - span) / major) * major); t <= altS + span; t += major) {
        const y = cy - (t - altS) * ppu;
        if (y - cy < -42 * u || y - cy > 48 * u) txt(String(Math.round(t)), xr + 20 * u, y + 5 * u, 'left');
      }
      }
      const x0 = xr + 18 * u, x1 = xr + 148 * u;
      ctx.beginPath(); ctx.moveTo(xr + 3 * u, cy); ctx.lineTo(x0, cy - 9 * u); ctx.lineTo(x0, cy - 23 * u); ctx.lineTo(x1, cy - 23 * u); ctx.lineTo(x1, cy + 23 * u); ctx.lineTo(x0, cy + 23 * u); ctx.lineTo(x0, cy + 9 * u); ctx.closePath();
      mask();
      ctx.stroke();
      const av = dig('alt', altS);
      font(32, true); txt(av >= 1000 ? String(Math.round(av / 10) * 10) : av < 100 && radar ? av.toFixed(1) : String(Math.round(av)), x1 - 8 * u, cy + 11.5 * u, 'right');
      font(12.5); txt(`${radar ? 'R ' : ''}${metric ? 'ALT m' : 'ALT FT'}`, x0, cy - 30 * u);
      // the other unit under the window
      font(13); txt(metric ? `${Math.round(av * 3.28084 / (av > 300 ? 10 : 1)) * (av > 300 ? 10 : 1)} FT` : `${Math.round(av / 3.28084)} m`, x1, cy + 40 * u, 'right');
    }
    {
      // under it: vertical speed, flight-path angle, the runway and its distance, energy against the plan (or the
      // height the jet's guidance holds), the wind and its parts along and across the runway, the jet's fuel
      const row = rows(xr + 18 * u, 150 * u);
      const vs = dig('vs', a.vs);
      row(0, 'VS', isFinite(vs) ? (metric ? `${vs > 0.05 ? '▲' : vs < -0.05 ? '▼' : ''}${Math.abs(vs) < 10 ? Math.abs(vs).toFixed(1) : Math.round(Math.abs(vs))} m/s` : `${Math.round(vs * 196.85 / 10) * 10} FPM`) : '—',
        w.valid && w.sink ? WRN : null);
      row(1, 'γ', `${fmt(dig('gam', a.gamma), 1)}°`);
      const end = g.rwy || s.pw?.dest, dthr = s.rwy?.dist_thr || {}, dist = isFinite(dthr[end]) ? dthr[end] : (rw && s.pos ? Math.hypot((rw.center_en?.[0] || 0) - s.pos[0], (rw.center_en?.[1] || 0) - s.pos[1]) : NaN);
      if (isFinite(dist)) {
        const dv = dig('dist', dist);
        row(2, `RWY ${end || ''}`, metric ? `${(dv / 1000).toFixed(dv < 20000 ? 1 : 0)} km` : `${(dv / 1852).toFixed(dv < 37000 ? 1 : 0)} NM`);
      }
      if (isFinite(g.energy_err) && /TAEM/.test(g.phase || '') && !pw) {
        const e = dig('en', g.energy_err);
        row(3, 'E', `${e >= 0 ? '+' : ''}${Math.round(e * AU / 10) * 10} ${metric ? 'm' : 'FT'}`, Math.abs(e) > 600 ? CAU : null);
      } else if (pw?.tel?.target && isFinite(pw.tel.target.alt) && !onGnd) {
        row(3, 'TGT', `${Math.round(pw.tel.target.alt * AU / 10) * 10} ${metric ? 'm' : 'FT'}`);
      }
      const e = s.env;
      if (e && isFinite(e.wind)) {
        const K = metric ? 1 : 1.943844, gusty = (e.turb ?? 0) > 0.28 ? CAU : null;
        row(4, 'WIND', `${String(Math.round(e.dir) % 360).padStart(3, '0')}°/${Math.round(e.wind * K)}${metric ? 'm/s' : 'kt'}`, gusty);
        if (rw && end && e.wind >= 1) {
          const d = (e.dir - (rw.heading_deg + (String(end) === String(rw.ends?.[1]) ? 0 : 180))) * D2R;
          const hw = e.wind * Math.cos(d) * K, xw = e.wind * Math.sin(d) * K;
          row(5, `${hw >= 0 ? 'HW' : 'TW'} ${Math.round(Math.abs(hw))}`, `XW ${Math.round(Math.abs(xw))}${Math.abs(xw) >= 0.5 ? (xw > 0 ? 'R' : 'L') : ''}`, gusty);
        }
      }
      if (pw?.eng && isFinite(pw.fuel)) row(6, 'FUEL', `${(pw.fuel / 1000).toFixed(1)} t`, pw.fuel < 1200 ? WRN : null);
    }
    // ---- bottom centre: the guidance mode
    {
      const mode = pw ? `PWR ${pw.phase || ''}` : ({ ACQ: 'TAEM ACQ', HAC: 'TAEM HDG', PRF: 'TAEM PRFNL', MAXRANGE: 'MAX RANGE', HOLD: 'HOLD', OGS: 'OGS', PREFLARE: 'FLARE', IGS: 'FLARE', FLARE: 'FNL FLARE' }[g.sub]
        || (g.phase === 'TOUCHDOWN' ? 'DEROT' : g.phase === 'ROLLOUT' ? 'ROLLOUT' : `${g.phase || ''}${g.sub ? ' ' + g.sub : ''}`.toUpperCase()));
      font(18, true); txt(`${mode}${s.mode ? ` · ${s.mode === 'AUTO' ? 'AUTO' : 'CSS'}` : ''}`, cx, bot - 10 * u, 'center');
    }
    ctx.restore();
    return true;
  }

  // ------------------------------------------------------------------ where to fly (game mode)
  /** marks: [{ p: THREE.Vector3 (world), name, dist [m], next }] - a labelled marker over each point; one that is
   *  outside the view (or behind the camera) becomes an arrow at the edge of the screen pointing toward it.
   *  next: the one to fly to now (magenta, the active waypoint of a navigation display); the others white. */
  drawNavMarks(camera, marks) {
    const ctx = this.ctx, W = this.cv.width, H = this.cv.height, k = this.dpr || 1, C = Hud.DC;
    const km = (d) => (d >= 9950 ? `${Math.round(d / 1000)} KM` : d >= 1000 ? `${(d / 1000).toFixed(1)} KM` : `${Math.round(d / 10) * 10} M`);
    ctx.save();
    ctx.setLineDash([]); ctx.lineJoin = 'miter';
    _nq.copy(camera.quaternion).invert();
    for (const m of marks) {
      const col = m.col || (m.next ? C.mag : C.dat);
      _nv.copy(m.p).sub(camera.position).applyQuaternion(_nq);          // camera frame: x right, y up, -z ahead
      let x = 0, y = 0, off = true;
      if (_nv.z < 0) {
        _np.copy(m.p).project(camera);
        x = (_np.x * 0.5 + 0.5) * W; y = (1 - (_np.y * 0.5 + 0.5)) * H;
        off = x < W * 0.05 || x > W * 0.95 || y < H * 0.15 || y > H * 0.76;
      }
      // tag: a square display-black box with a hairline edge; the name in the UI face, the distance in the
      // stroke font (grey, magenta for the active mark)
      const name = String(m.name || ''), dist = km(m.dist), fpx = 13 * k;
      ctx.font = `500 ${fpx}px ${UI_FACE}`;
      const nw = ctx.measureText(name).width, dw = textW(dist, fpx), pad = 7 * k, gap = name ? 8 * k : 0;
      const ph = Math.round(21 * k), pw = Math.round(pad + nw + gap + dw + pad);
      const tag = (cx, cy) => {
        const x0 = Math.round(cx - pw / 2) + 0.5, y0 = Math.round(cy - ph / 2) + 0.5;
        ctx.fillStyle = 'rgba(6, 10, 18, 0.84)'; ctx.fillRect(x0, y0, pw, ph);
        ctx.strokeStyle = m.col || (m.next ? 'rgba(255, 76, 245, 0.75)' : '#4a5868'); ctx.lineWidth = 1; ctx.strokeRect(x0, y0, pw, ph);
        ctx.fillStyle = col; ctx.textAlign = 'left'; ctx.textBaseline = 'middle'; ctx.fillText(name, x0 + pad, y0 + ph / 2 + 0.5 * k);
        strokeText(ctx, dist, x0 + pad + nw + gap, y0 + ph / 2, fpx, m.next ? col : C.lbl, 'left', '400', 'middle');
      };
      ctx.strokeStyle = col; ctx.fillStyle = col; ctx.lineWidth = 1.5 * k;
      if (!off) {
        // over the point: a diamond on a short stem, the tag above it
        const r = 8 * k;
        ctx.beginPath(); ctx.moveTo(x, y - r); ctx.lineTo(x + r, y); ctx.lineTo(x, y + r); ctx.lineTo(x - r, y); ctx.closePath(); ctx.stroke();
        ctx.fillRect(x - 1.5 * k, y - 1.5 * k, 3 * k, 3 * k);
        ctx.beginPath(); ctx.moveTo(x, y - r); ctx.lineTo(x, y - r - 12 * k); ctx.stroke();
        tag(Math.max(pw / 2 + 6 * k, Math.min(W - pw / 2 - 6 * k, x)), y - r - 12 * k - ph / 2);
      } else {
        // outside the view: a chevron on the edge of a box inside the screen, toward the point
        let dx = _nv.x, dy = -_nv.y;
        const n = Math.hypot(dx, dy) || 1; dx /= n; dy /= n;
        const cx = W / 2, cy = H * 0.45, hx = W * 0.44, hy = H * 0.3;
        const t = Math.min(hx / Math.max(Math.abs(dx), 1e-6), hy / Math.max(Math.abs(dy), 1e-6));
        x = cx + dx * t; y = cy + dy * t;
        const a = 12 * k, nx = -dy, ny = dx;
        ctx.lineWidth = 2 * k;
        ctx.beginPath(); ctx.moveTo(x - dx * a * 0.4 + nx * a * 0.75, y - dy * a * 0.4 + ny * a * 0.75); ctx.lineTo(x + dx * a * 0.6, y + dy * a * 0.6);
        ctx.lineTo(x - dx * a * 0.4 - nx * a * 0.75, y - dy * a * 0.4 - ny * a * 0.75); ctx.stroke();
        // the tag on the inner side of the chevron
        const lx = x - dx * (a + 8 * k + pw / 2 * Math.abs(dx)), ly = y - dy * (a + 8 * k + ph / 2);
        tag(Math.max(pw / 2 + 6 * k, Math.min(W - pw / 2 - 6 * k, lx)), ly);
      }
    }
    ctx.restore();
  }

  // ------------------------------------------------------------------ text panel
  updatePanel(s, extra) {
    const now = performance.now();
    if (now - this._lastPanel < 90 || !s) return;
    this._lastPanel = now;
    const a = s.air || {}, f = this.fields;
    const set = (k, v) => { if (f[k]) f[k].textContent = v; };
    set('alt', fmt(a.alt)); set('agl', fmt(a.agl)); set('tas', fmt(a.tas)); set('keas', fmt(a.keas));
    set('mach', fmt(a.mach, 2)); set('qbar', fmt((a.qbar || 0) / 1000, 2)); set('alpha', fmt(a.alpha, 1)); set('beta', fmt(a.beta, 2));
    set('bank', fmt(a.bank, 1)); set('gamma', fmt(a.gamma, 1)); set('hdg', fmt(a.psi ?? a.track, 0)); set('trk', fmt(a.track, 0));
    set('nz', fmt(a.nz, 2)); set('vs', fmt(a.vs, 1)); set('ld', fmt(a.ld, 2));
    this._rng = extra ? extra.range : NaN;
    set('rng', extra && isFinite(extra.range) ? (extra.range / 1000).toFixed(1) : '—');
    set('t', fmt(s.t, 1)); set('status', s.status || '—'); set('mode', s.mode || '—'); set('guid', s.guidance || '—');
    set('gear', s.gear ? (s.gear.pos > 0.98 ? '放下' : s.gear.pos < 0.02 ? '收起' : `${Math.round(s.gear.pos * 100)}%`) : '—');
    // wet runway: water film the simulator brakes on, available friction of the main tyres on the ground
    const g = s.gear;
    set('water', s.env && isFinite(s.env.water_mm) ? s.env.water_mm.toFixed(1) : '—');
    const mains = g && g.mu ? [1, 2].filter((i) => g.wow && g.wow[i]) : [];
    if (mains.length) {
      const mu = Math.min(...mains.map((i) => g.mu[i])), hp = Math.max(...mains.map((i) => g.hydro?.[i] || 0));
      set('tyremu', `${mu.toFixed(2)}${hp > 0.5 ? ' 滑水' : ''}`);
    } else set('tyremu', '—');
    const e = Math.max(0, (a.alt || 0) + (a.tas || 0) ** 2 / (2 * 9.81));
    set('energy', (e / 1000).toFixed(1));
  }

  // ------------------------------------------------------------------ GNC panel
  static phaseKey(g) {
    const t = `${g.phase || ''} ${g.sub || ''}`.toUpperCase();
    if (/ROLL|STOP/.test(t)) return 'ROLLOUT';
    if (/FLARE|TOUCH/.test(t)) return 'FLARE';
    if (/OGS|IGS|A\/L|APPR|GLIDE|FINAL\b/.test(t) && !/PREFINAL/.test(t)) return 'OGS';
    if (/HAC/.test(t)) return 'HAC';
    if (/TAEM|ACQ|PREFINAL|S-?TURN|CRUISE|RETURN/.test(t)) return 'TAEM';
    if (/PLAN|INIT/.test(t)) return 'PLAN';
    return '';
  }
  updateGnc(s) {
    const now = performance.now();
    if (now - this._lastGnc < 120 || !s) return;
    this._lastGnc = now;
    const g = s.gnc, f = this.gfields, a = s.air || {}, sf = s.surf || {};
    const set = (k, v) => { if (f[k]) f[k].textContent = v; };
    if (!g) {
      set('phase', s.guidance || '—');
      this.phaseEls.forEach((e) => e.classList.remove('on', 'done'));
      set('aa', fmt(a.alpha, 1)); set('ab', fmt(a.bank, 1)); set('as', fmt(sf.speedbrake, 0));
      return;
    }
    set('phase', g.sub ? `${g.phase} · ${g.sub}` : g.phase);
    set('rwy', g.rwy ? `RWY ${g.rwy}` : '—');
    set('rtg', isFinite(g.range_to_go) ? (g.range_to_go / 1000).toFixed(1) : '—');
    set('ttg', isFinite(g.time_to_go) ? g.time_to_go.toFixed(0) : '—');
    set('eerr', isFinite(g.energy_err) ? `${g.energy_err >= 0 ? '+' : ''}${g.energy_err.toFixed(0)}` : '—');
    if (this.ebar && isFinite(g.energy_err)) {
      this.ebar.style.left = `${50 + Math.max(-1, Math.min(1, g.energy_err / 2500)) * 50}%`;
      this.ebar.classList.toggle('peg', Math.abs(g.energy_err) > 2500);
    }
    const r = g.ref || {};
    set('ra', fmt(r.alpha, 1)); set('rb', fmt(r.bank, 1)); set('rs', fmt(r.sb, 0));
    set('aa', fmt(a.alpha, 1)); set('ab', fmt(a.bank, 1)); set('as', fmt(sf.speedbrake, 0));
    const sc = g.scp || {};
    set('scp', sc.iter !== undefined ? `${sc.converged ? '收敛' : (sc.fallback ? '备用参考' : '未收敛')} · ${sc.iter} 次迭代 · ${fmt(sc.ms, 0)} ms · 缺陷 ${sc.defect !== undefined ? sc.defect.toExponential(1) : '—'} · ${fmt(sc.age, 0)} s 前` : '—');
    const mp = g.mpc || {};
    set('mpc', mp.ms !== undefined ? `${mp.status || ''} · ${fmt(mp.ms, 1)} ms` : '—');
    f.scp?.parentElement.classList.toggle('bad', !!(sc.fallback || (sc.iter !== undefined && !sc.converged)));
    const key = Hud.phaseKey(g);
    const order = ['PLAN', 'TAEM', 'HAC', 'OGS', 'FLARE', 'ROLLOUT'];
    const ki = order.indexOf(key);
    this.phaseEls.forEach((e) => {
      const i = order.indexOf(e.dataset.k);
      e.classList.toggle('on', i === ki);
      e.classList.toggle('done', ki >= 0 && i < ki);
    });
  }

  // ------------------------------------------------------------------ overlay instrument canvases
  // Drawn like the MEDS formats they duplicate (SPI, VERT SIT, HSIT): display black, white data, grey
  // labels and scales, magenta for the commanded / planned path, green for the active MPC prediction,
  // amber for a fallback reference; characters in the avionics stroke font.  CJK captions use the UI face.
  static DC = { lbl: '#a2a4a6', dat: '#f0f0ee', dim: '#55585b', grid: 'rgba(44, 56, 70, 0.8)', mag: '#ff4cf5', green: '#3dff6e', yellow: '#ffe04a', disp: '#060a12' };
  static CJK = '500 11px Bahnschrift, "Microsoft YaHei UI", "Microsoft YaHei", "PingFang SC", sans-serif';

  // ------------------------------------------------------------------ control surface diagram
  drawSurfaces(surf, cmd) {
    const c = this.sctx, W = this.surf.width, H = this.surf.height, C = Hud.DC;
    c.clearRect(0, 0, W, H);
    if (!surf) return;
    const g = this.geom;
    const top = 8, areaH = H - 82;
    const L = g.fuselage.nose_x - (g.bodyflap.hinge_x - g.bodyflap.chord);
    const sc = Math.min((W - 90) / (2 * g.wing.tip_y), areaH / L);
    const ox = W / 2, oy = top;
    const P = (x, y) => [ox + y * sc, oy + (g.fuselage.nose_x - x) * sc];
    c.strokeStyle = C.lbl; c.lineWidth = 1; c.fillStyle = 'rgba(162, 164, 166, 0.06)';
    c.beginPath();
    const le = g.wing.le, te = g.wing.te;
    const pts = [[g.fuselage.nose_x, 0], [le[0][0], le[0][1]], [le[1][0], le[1][1]], [le[2][0], le[2][1]], [te[1][0], te[1][1]], [te[0][0], te[0][1]], [g.bodyflap.hinge_x - g.bodyflap.chord, g.bodyflap.half_span]];
    const all = [...pts, ...pts.slice().reverse().map(([x, y]) => [x, -y])];
    all.forEach(([x, y], i) => { const [px, py] = P(x, y); i ? c.lineTo(px, py) : c.moveTo(px, py); });
    c.closePath(); c.fill(); c.stroke();
    // surfaces: white, brighter with deflection (trailing edge down = +)
    const fillFor = (d, lim) => `rgba(240, 240, 238, ${(0.18 + 0.62 * Math.min(1, Math.abs(d) / lim)).toFixed(3)})`;
    const teX = (y) => te[0][0] + (Math.abs(y) - te[0][1]) * (te[1][0] - te[0][0]) / (te[1][1] - te[0][1]);
    const drawEl = (y0, y1, chord, d, labelRow) => {
      const q = [P(teX(y0) + chord, y0), P(teX(y1) + chord, y1), P(teX(y1), y1), P(teX(y0), y0)];
      c.fillStyle = fillFor(d, 25); c.beginPath(); q.forEach(([px, py], i) => (i ? c.lineTo(px, py) : c.moveTo(px, py))); c.closePath(); c.fill();
      c.strokeStyle = C.dat; c.lineWidth = 1; c.stroke();
      // value outboard of the wing tip, one row per elevon
      const side = Math.sign(y0);
      const [tx, ty] = P(teX(11.9) + 1.5, side * 11.9);
      const y = ty - 14 + (labelRow === 'O' ? 0 : 13), x = tx + side * 6;
      const val = `${d >= 0 ? '+' : ''}${d.toFixed(1)}`;
      if (side < 0) { strokeText(c, val, x, y, 12, C.dat, 'right', '400'); strokeText(c, labelRow, x - 36, y, 11, C.lbl, 'right', '400'); }
      else { strokeText(c, labelRow, x, y, 11, C.lbl, 'left', '400'); strokeText(c, val, x + 36, y, 12, C.dat, 'right', '400'); }
    };
    drawEl(-3.05, -7.2, 2.55, surf.elevon_li ?? 0, 'I'); drawEl(-7.3, -11.45, 2.05, surf.elevon_lo ?? 0, 'O');
    drawEl(3.05, 7.2, 2.55, surf.elevon_ri ?? 0, 'I'); drawEl(7.3, 11.45, 2.05, surf.elevon_ro ?? 0, 'O');
    const bf = g.bodyflap;
    const b0 = P(bf.hinge_x, -bf.half_span), b1 = P(bf.hinge_x - bf.chord, bf.half_span);
    c.fillStyle = fillFor(surf.bodyflap ?? 0, 22); c.fillRect(b0[0], b0[1], b1[0] - b0[0], b1[1] - b0[1]);
    c.strokeStyle = C.dat; c.strokeRect(b0[0], b0[1], b1[0] - b0[0], b1[1] - b0[1]);
    // horizontal scales: slot with a zero index, white fill from zero, magenta commanded index
    const bar = (y, zh, tag, v, lo, hi, vc) => {
      const x0 = 8, w = W - 16;
      const X = (u) => x0 + w * (u - lo) / (hi - lo), z = X(0), p = X(v);
      c.fillStyle = C.grid; c.fillRect(x0, y + 2, w, 1);
      c.fillStyle = C.lbl; c.fillRect(Math.round(z), y - 1, 1, 7);
      c.fillStyle = 'rgba(240, 240, 238, 0.85)'; c.fillRect(Math.min(z, p), y, Math.abs(p - z) || 1, 5);
      if (isFinite(vc)) { const pc = X(vc); c.fillStyle = C.mag; c.fillRect(Math.round(pc) - 1, y - 3, 2, 11); }
      c.font = Hud.CJK; c.fillStyle = C.lbl; c.textAlign = 'left'; c.fillText(zh, x0, y - 4);
      const zw = c.measureText(zh).width;
      strokeText(c, tag, x0 + zw + 6, y - 4, 10, C.dim, 'left', '400');
      strokeText(c, `${v.toFixed(1)}`, W - 8, y - 4, 12, C.dat, 'right', '400');
    };
    const sbc = cmd && isFinite(cmd.speedbrake) ? cmd.speedbrake : NaN;
    bar(H - 58, '体襟翼', 'BF', surf.bodyflap ?? 0, -11.7, 22.5, NaN);
    bar(H - 34, '方向舵', 'RUD', surf.rudder ?? 0, -27.1, 27.1, NaN);
    bar(H - 10, '减速板', 'SB', surf.speedbrake ?? 0, 0, 98.6, sbc);
  }

  // ------------------------------------------------------------------ vertical situation (altitude vs range-to-go)
  drawProfile(state, plan) {
    const c = this.vctx; if (!c) return;
    const W = this.vs.width, H = this.vs.height, C = Hud.DC;
    c.clearRect(0, 0, W, H);
    const g = state && state.gnc;
    const alt = state ? state.air?.alt ?? state.pos[2] : 0;
    const rtg = g && isFinite(g.range_to_go) ? g.range_to_go : null;
    // reference profile from the plan: range-to-go along plan + approach
    let ref = [];
    if (plan && plan.nodes && plan.nodes.length > 1) {
      const ap = plan.approach || [];
      let Lapp = 0;
      for (let i = 1; i < ap.length; i++) Lapp += Math.hypot(ap[i][0] - ap[i - 1][0], ap[i][1] - ap[i - 1][1]);
      const appRef = []; let acc = Lapp;
      for (let i = 0; i < ap.length; i++) { if (i) acc -= Math.hypot(ap[i][0] - ap[i - 1][0], ap[i][1] - ap[i - 1][1]); appRef.push([acc, ap[i][2]]); }
      const nd = plan.nodes; const pr = []; let d = Lapp;
      for (let i = nd.length - 1; i >= 0; i--) { if (i < nd.length - 1) d += Math.hypot(nd[i + 1][1] - nd[i][1], nd[i + 1][2] - nd[i][2]); pr.push([d, nd[i][3]]); }
      ref = { plan: pr.reverse(), app: appRef };
    }
    const xs = [rtg ?? 0, ...(ref.plan ? ref.plan.map((p) => p[0]) : []), ...this.profHist.map((p) => p[0])];
    const ys = [alt, ...(ref.plan ? ref.plan.map((p) => p[1]) : []), ...this.profHist.map((p) => p[1])];
    const xmax = Math.max(15000, ...xs) * 1.05, ymax = Math.max(4000, ...ys) * 1.08;
    const pl = 34, pr_ = 8, pt = 20, pb = 18;
    const X = (r) => W - pr_ - (r / xmax) * (W - pl - pr_);
    const Y = (h) => H - pb - (h / ymax) * (H - pt - pb);
    // title line
    strokeText(c, 'VERT SIT', 8, 13, 11, C.dat, 'left', '400');
    c.font = Hud.CJK; c.fillStyle = C.lbl; c.textAlign = 'left'; c.fillText('高度 / 待飞距离', 62, 13);
    strokeText(c, 'KM', W - 8, 13, 10, C.dim, 'right', '400');
    // grid
    c.strokeStyle = C.grid; c.lineWidth = 1;
    const stepX = xmax > 80000 ? 20000 : xmax > 30000 ? 10000 : 5000, stepY = ymax > 15000 ? 5000 : ymax > 6000 ? 2000 : 1000;
    c.beginPath();
    for (let r = 0; r <= xmax; r += stepX) { c.moveTo(Math.round(X(r)) + 0.5, pt); c.lineTo(Math.round(X(r)) + 0.5, H - pb); }
    for (let h = 0; h <= ymax; h += stepY) { c.moveTo(pl, Math.round(Y(h)) + 0.5); c.lineTo(W - pr_, Math.round(Y(h)) + 0.5); }
    c.stroke();
    for (let r = 0; r <= xmax; r += stepX * 2) strokeText(c, `${(r / 1000).toFixed(0)}`, X(r), H - 4, 10, C.lbl, 'center', '400');
    for (let h = stepY; h <= ymax; h += stepY * (ymax > 12000 ? 2 : 1)) strokeText(c, `${(h / 1000).toFixed(0)}K`, pl - 5, Y(h) + 4, 10, C.lbl, 'right', '400');
    const line = (pts, col, w = 1.5, dash = []) => { if (pts.length < 2) return; c.strokeStyle = col; c.lineWidth = w; c.setLineDash(dash); c.beginPath(); pts.forEach(([r, h], i) => (i ? c.lineTo(X(r), Y(h)) : c.moveTo(X(r), Y(h)))); c.stroke(); c.setLineDash([]); };
    if (ref.plan) { line(ref.plan, plan.fallback ? C.yellow : C.mag, 1.5, plan.fallback ? [6, 4] : []); line(ref.app, C.mag, 1.5, [5, 3]); }
    line(this.profHist, 'rgba(240, 240, 238, 0.75)', 1.2);
    if (rtg !== null) {
      // own vehicle: white triangle pointing toward the runway (left to right), altitude readout
      const x = X(rtg), y = Y(alt);
      c.fillStyle = C.dat; c.beginPath(); c.moveTo(x + 5, y); c.lineTo(x - 4, y - 4.5); c.lineTo(x - 4, y + 4.5); c.closePath(); c.fill();
      strokeText(c, `${(alt / 1000).toFixed(1)}`, Math.min(x + 8, W - 30), y - 6, 11, C.dat, 'left', '400');
    } else { c.font = Hud.CJK; c.fillStyle = C.lbl; c.textAlign = 'center'; c.fillText('等待制导数据', W / 2, H / 2); }
  }

  // ------------------------------------------------------------------ navigation map
  drawMap(pos, track, rwy, plan = null, opts = {}) {
    // the canvas follows its CSS size (small in the game mode, enlarged to the middle of the screen as the big
    // map) at the screen's pixel density.  Drawn in logical units: 300 across for the small sizes, so they keep
    // their look, and at most 1.25 CSS px each when enlarged - the big map shows more, not just bigger
    const cw = this.map.clientWidth, ch = this.map.clientHeight;
    if (!cw || !ch) return;
    const dpr = Math.min(devicePixelRatio || 1, 2), z = Math.min(1.25, cw / 300);
    const bw = Math.round(cw * dpr), bh = Math.round(ch * dpr);
    if (this.map.width !== bw || this.map.height !== bh) { this.map.width = bw; this.map.height = bh; }
    const c = this.mctx, W = cw / z, H = ch / z, C = Hud.DC;
    c.setTransform(z * dpr, 0, 0, z * dpr, 0, 0);
    c.clearRect(0, 0, W, H);
    this._radar = !!opts.radar;
    if (!this.mapImg || !pos) return;
    if (opts.radar) { this._drawRadar(c, W, H, z * dpr, pos, track, rwy, plan, opts); return; }
    const T = this.terrain;
    const R = this.mapRange;
    // centred half way between the vehicle and the runway; zoomed in, on the vehicle
    const f = 0.5 + 0.5 * Math.max(0, Math.min(1, (60000 - R) / 45000));
    const cx = pos[0] * f, cy = pos[1] * f;
    const s = W / (2 * R);
    const toPx = (e, n) => [W / 2 + (e - cx) * s, H / 2 - (n - cy) * s];
    // terrain image, dimmed so the symbology reads like a display page laid over a chart
    // (with satellite imagery the land-cover picture is only the sea around it and the ground beyond it: as bright as
    // the imagery, or its edge shows as a step in the sea)
    const [x0, y0] = toPx(-T.extent / 2, T.extent / 2), fh = this.mapFarHalf, [fx, fy] = toPx(-fh, fh);
    // (two opaque pictures, one over the other: without imagery they are dimmed together, once)
    c.drawImage(this.mapFar, fx, fy, 2 * fh * s, 2 * fh * s);
    c.drawImage(this.mapImg, x0, y0, T.extent * s, T.extent * s);
    if (!(this.sat && this.sat.levels.length)) { c.globalAlpha = 0.38; c.fillStyle = C.disp; c.fillRect(0, 0, W, H); c.globalAlpha = 1; }
    if (this.sat) {
      c.imageSmoothingQuality = 'high';
      for (const lv of this.sat.levels) {
        const [lx, ly] = toPx(lv.e - lv.half, lv.n + lv.half);
        c.drawImage(lv.canvas, lx, ly, 2 * lv.half * s, 2 * lv.half * s);
      }
    }
    if (opts.reach) this._drawReach(c, toPx, pos, track, opts.reach);
    this._mapOverlays(c, toPx, s, rwy, plan, pos);
    this._mapHaz(c, toPx, s, pos, opts.haz);
    // orbiter symbol: white outline, black core so it stays visible over the plan lines
    const [px, py] = toPx(pos[0], pos[1]);
    c.save(); c.translate(px, py); c.rotate(track * D2R);
    c.fillStyle = C.disp; c.strokeStyle = C.dat; c.lineWidth = 1.5; c.lineJoin = 'miter';
    c.beginPath(); c.moveTo(0, -9); c.lineTo(6, 6); c.lineTo(0, 3); c.lineTo(-6, 6); c.closePath(); c.fill(); c.stroke();
    c.restore();
    // scale bar and north mark
    const bar = [50000, 20000, 10000, 5000, 2000, 1000].find((b) => b * s <= 90) || 1000, bl = `${bar / 1000} KM`;
    c.fillStyle = 'rgba(6, 10, 18, 0.75)'; c.fillRect(6, H - 22, bar * s + textW(bl, 10) + 18, 16);
    c.strokeStyle = C.dat; c.lineWidth = 1; c.beginPath();
    c.moveTo(12, H - 13); c.lineTo(12, H - 9); c.lineTo(12 + bar * s, H - 9); c.lineTo(12 + bar * s, H - 13); c.stroke();
    strokeText(c, bl, 18 + bar * s, H - 9, 10, C.dat, 'left', '400');
    c.fillStyle = 'rgba(6, 10, 18, 0.75)'; c.fillRect(W - 20, 4, 16, 16);
    strokeText(c, 'N', W - 12, 17, 11, C.dat, 'center', '400');
    if (cw > 500) { c.font = Hud.CJK; c.textAlign = 'right'; c.fillStyle = C.lbl; c.fillText('滚轮缩放 · 点击或 Esc 收起', W - 10, H - 10); c.textAlign = 'left'; }
  }

  /** hazards of the flight (sim/hazards.py) on the north-up map, as the radar scope shows them: a storm cell with
   *  its red core, dashed caution ring and tops [km]; crossing traffic as its TCAS symbol (amber circle: advisory,
   *  red square: resolution) with its track and its height against the vehicle's in hundreds of metres */
  _mapHaz(c, toPx, s, pos, haz) {
    if (!haz) return;
    for (const cl of haz.cells || []) {
      const [x, y] = toPx(cl.e, cl.n), r = cl.r * s;
      c.fillStyle = 'rgba(255, 59, 48, 0.2)'; c.beginPath(); c.arc(x, y, r, 0, 2 * Math.PI); c.fill();
      c.fillStyle = 'rgba(255, 59, 48, 0.34)'; c.beginPath(); c.arc(x, y, r * 0.45, 0, 2 * Math.PI); c.fill();
      c.strokeStyle = '#ffe04a'; c.lineWidth = 1.2; c.setLineDash([4, 3]); c.beginPath(); c.arc(x, y, r, 0, 2 * Math.PI); c.stroke(); c.setLineDash([]);
      mapLabel(c, `CB ${(cl.top / 1000).toFixed(0)} KM`, x, y, 10, '#ffe04a', 'center');
    }
    const tf = haz.traffic;
    if (tf) {
      const [x, y] = toPx(tf.e, tf.n), col = tf.ra ? '#ff3b30' : '#ffe04a', a = tf.hdg * D2R, dz = tf.alt - pos[2];
      c.strokeStyle = col; c.fillStyle = col; c.lineWidth = 1.5;
      c.beginPath(); c.moveTo(x, y); c.lineTo(x + Math.sin(a) * 16, y - Math.cos(a) * 16); c.stroke();
      c.beginPath(); if (tf.ra) c.rect(x - 5, y - 5, 10, 10); else c.arc(x, y, 5, 0, 2 * Math.PI); c.fill();
      mapLabel(c, `${dz >= 0 ? '+' : '-'}${String(Math.min(99, Math.round(Math.abs(dz) / 100))).padStart(2, '0')}`, x, y + 13, 10, col, 'center');
    }
  }

  /** the glide range (opts.reach: { r, turn, ok } - ok: the runway is inside) as a dashed outline on the map */
  _drawReach(c, toPx, pos, track, reach) {
    const t = track * D2R, sn = Math.sin(t), cs = Math.cos(t);
    c.save();
    c.beginPath();
    reachOutline(reach).forEach(([f, r], i) => { const q = toPx(pos[0] + f * sn + r * cs, pos[1] + f * cs - r * sn); i ? c.lineTo(...q) : c.moveTo(...q); });
    c.closePath();
    c.fillStyle = reach.ok ? 'rgba(69, 224, 255, 0.06)' : 'rgba(255, 59, 48, 0.08)'; c.fill();
    c.strokeStyle = reach.ok ? '#45e0ff' : '#ff3b30'; c.lineWidth = 1.5; c.setLineDash([6, 4]); c.stroke();
    c.restore();
  }

  /** what both forms of the map draw over the ground picture: runway, extended centrelines, the plan, the trail */
  _mapOverlays(c, toPx, s, rwy, plan, pos) {
    const C = Hud.DC;
    // runway
    const L = rwy.length, h = rwy.heading_deg * D2R;
    const a = toPx(-Math.sin(h) * L / 2, -Math.cos(h) * L / 2), b = toPx(Math.sin(h) * L / 2, Math.cos(h) * L / 2);
    c.strokeStyle = C.dat; c.lineWidth = 3; c.beginPath(); c.moveTo(...a); c.lineTo(...b); c.stroke();
    // approach centreline extensions
    c.strokeStyle = 'rgba(240, 240, 238, 0.4)'; c.lineWidth = 1; c.setLineDash([4, 4]); c.beginPath();
    const ext = 20000;
    c.moveTo(...a); c.lineTo(...toPx(-Math.sin(h) * (L / 2 + ext), -Math.cos(h) * (L / 2 + ext)));
    c.moveTo(...b); c.lineTo(...toPx(Math.sin(h) * (L / 2 + ext), Math.cos(h) * (L / 2 + ext)));
    c.stroke(); c.setLineDash([]);
    // planned trajectory, HAC, approach
    if (plan && plan.prev) {
      // approach abandoned by a HAC switch (inactive: dark grey, dashed)
      const pv = plan.prev; c.strokeStyle = 'rgba(162, 164, 166, 0.6)'; c.lineWidth = 1.2; c.setLineDash([5, 4]);
      if (pv.track && pv.track.length > 1) { c.beginPath(); pv.track.forEach((p, i) => { const q = toPx(p[0], p[1]); i ? c.lineTo(...q) : c.moveTo(...q); }); c.stroke(); }
      if (pv.hac) { const [hx, hy] = toPx(pv.hac.center[0], pv.hac.center[1]); c.beginPath(); c.arc(hx, hy, pv.hac.radius * s, 0, Math.PI * 2); c.stroke(); }
      if (pv.approach && pv.approach.length > 1) { c.beginPath(); pv.approach.forEach((p, i) => { const q = toPx(p[0], p[1]); i ? c.lineTo(...q) : c.moveTo(...q); }); c.stroke(); }
      c.setLineDash([]);
    }
    if (plan && plan.pts && plan.pts.length > 1) {
      c.strokeStyle = plan.fallback ? C.yellow : C.mag; c.lineWidth = 1.6; c.setLineDash(plan.fallback ? [6, 4] : []);
      c.beginPath(); plan.pts.forEach((p, i) => { const q = toPx(p[0], p[1]); i ? c.lineTo(...q) : c.moveTo(...q); }); c.stroke(); c.setLineDash([]);
      if (plan.hac) { const [hx, hy] = toPx(plan.hac.center[0], plan.hac.center[1]); c.strokeStyle = C.mag; c.lineWidth = 1.2; c.setLineDash([3, 3]); c.beginPath(); c.arc(hx, hy, plan.hac.radius * s, 0, Math.PI * 2); c.stroke(); c.setLineDash([]); }
      if (plan.approach) { c.strokeStyle = C.mag; c.lineWidth = 1.6; c.beginPath(); plan.approach.forEach((p, i) => { const q = toPx(p[0], p[1]); i ? c.lineTo(...q) : c.moveTo(...q); }); c.stroke(); }
      if (plan.ali) { const [ax, ay] = toPx(plan.ali[0], plan.ali[1]); c.strokeStyle = C.mag; c.lineWidth = 1.4; c.beginPath(); c.moveTo(ax, ay - 5); c.lineTo(ax + 5, ay); c.lineTo(ax, ay + 5); c.lineTo(ax - 5, ay); c.closePath(); c.stroke(); }
    }
    if (plan && plan.mpc && plan.mpc.length > 1) {
      c.strokeStyle = C.green; c.lineWidth = 2; c.beginPath();
      plan.mpc.forEach((p, i) => { const q = toPx(p[0], p[1]); i ? c.lineTo(...q) : c.moveTo(...q); }); c.stroke();
    }
    // history: grey
    if (this.trail.length > 1) {
      c.strokeStyle = 'rgba(200, 208, 220, 0.7)'; c.lineWidth = 1.2; c.beginPath();
      this.trail.forEach((p, i) => { const q = toPx(p[0], p[1]); i ? c.lineTo(...q) : c.moveTo(...q); });
      c.lineTo(...toPx(pos[0], pos[1]));
      c.stroke();
    }
  }

  /** The small map of the game mode as a navigation display in ROSE mode: round, track up, the vehicle in the
   *  middle.  The ground picture (satellite imagery where the site has it) is laid dimmed on the display black and
   *  fades out toward the rim; over it range rings, weather-radar echoes (opts.rain(e, n) -> 0..1) and the targets
   *  (opts.marks: [{ e, n, name, next }]) - one beyond the range is pinned on the rim in its direction. */
  _drawRadar(c, W, H, kpx, pos, track, rwy, plan, opts) {
    const T = this.terrain, cx = W / 2, cy = H / 2, RP = Math.min(W, H) / 2 - 1, rot = -track * D2R;
    // (hazard marks - a storm cell, traffic - are the view's: the scope draws them itself from opts.haz)
    const marks = (opts.marks || []).filter((m) => !m.haz), tgt = marks.find((m) => m.next) || marks[0] || { e: 0, n: 0 };
    const dT = Math.hypot(tgt.e - pos[0], tgt.n - pos[1]);
    if (this.mapAuto) {
      const want = RADAR_RANGES.find((r) => r * 0.8 >= dT) || RADAR_RANGES[RADAR_RANGES.length - 1];
      this._radarR += (want - this._radarR) * 0.06;
      if (Math.abs(want - this._radarR) < 20) this._radarR = want;
    } else this._radarR = this.mapRange;
    const R = this._radarR, s = RP / R;
    const toPx = (e, n) => [(e - pos[0]) * s, -(n - pos[1]) * s];             // in the rotated frame, origin = vehicle
    const scr = (e, n) => { const [x, y] = toPx(e, n), co = Math.cos(rot), si = Math.sin(rot); return [cx + x * co - y * si, cy + x * si + y * co]; };
    // ---- ground picture: opaque into a buffer, faded toward the rim, then translucent onto the glass
    const bw = c.canvas.width, bh = c.canvas.height;
    if (!this._rcv) { this._rcv = document.createElement('canvas'); this._rctx = this._rcv.getContext('2d'); }
    const o = this._rctx;
    if (this._rcv.width !== bw || this._rcv.height !== bh) { this._rcv.width = bw; this._rcv.height = bh; }
    o.setTransform(kpx, 0, 0, kpx, 0, 0); o.globalCompositeOperation = 'source-over'; o.clearRect(0, 0, W, H);
    o.save(); o.translate(cx, cy); o.rotate(rot); o.imageSmoothingQuality = 'high';
    const [x0, y0] = toPx(-T.extent / 2, T.extent / 2), fh = this.mapFarHalf, [fx, fy] = toPx(-fh, fh);
    o.drawImage(this.mapFar, fx, fy, 2 * fh * s, 2 * fh * s);
    o.drawImage(this.mapImg, x0, y0, T.extent * s, T.extent * s);
    if (this.sat) for (const lv of this.sat.levels) { const [lx, ly] = toPx(lv.e - lv.half, lv.n + lv.half); o.drawImage(lv.canvas, lx, ly, 2 * lv.half * s, 2 * lv.half * s); }
    o.restore();
    const fade = o.createRadialGradient(cx, cy, RP * 0.55, cx, cy, RP);
    fade.addColorStop(0, 'rgba(0,0,0,1)'); fade.addColorStop(0.75, 'rgba(0,0,0,0.8)'); fade.addColorStop(1, 'rgba(0,0,0,0.25)');
    o.globalCompositeOperation = 'destination-in'; o.fillStyle = fade; o.beginPath(); o.arc(cx, cy, RP, 0, 2 * Math.PI); o.fill();
    c.save(); c.globalAlpha = 0.55; c.drawImage(this._rcv, 0, 0, W, H); c.restore();
    // ---- inside the scope, in the ground's frame: precipitation echoes, runway, plan, trail
    c.save(); c.beginPath(); c.arc(cx, cy, RP, 0, 2 * Math.PI); c.clip();
    c.translate(cx, cy); c.rotate(rot);
    if (opts.rain) {
      const now = performance.now(), E = this._echo;
      if (!E || now - E.t > 700 || Math.abs(E.half - R * 1.25) > R * 0.2 || Math.hypot(E.e - pos[0], E.n - pos[1]) > R * 0.2) this._echo = this._rainEchoes(opts.rain, pos, R * 1.25, now, E && E.cv);
      const e = this._echo;
      if (e.any) { const [ex, ey] = toPx(e.e - e.half, e.n + e.half); c.globalAlpha = 0.7; c.imageSmoothingEnabled = true; c.drawImage(e.cv, ex, ey, 2 * e.half * s, 2 * e.half * s); c.globalAlpha = 1; }
    }
    // thunderstorm cells (sim/hazards.py): the red core of the weather radar, a dashed caution ring at their edge
    for (const cl of opts.haz?.cells || []) {
      const [x, y] = toPx(cl.e, cl.n), r = cl.r * s;
      c.fillStyle = 'rgba(255, 59, 48, 0.2)'; c.beginPath(); c.arc(x, y, r, 0, 2 * Math.PI); c.fill();
      c.fillStyle = 'rgba(255, 59, 48, 0.34)'; c.beginPath(); c.arc(x, y, r * 0.45, 0, 2 * Math.PI); c.fill();
      c.strokeStyle = '#ffe04a'; c.lineWidth = 1.2; c.setLineDash([4, 3]); c.beginPath(); c.arc(x, y, r, 0, 2 * Math.PI); c.stroke(); c.setLineDash([]);
    }
    if (opts.reach) this._drawReach(c, toPx, pos, track, opts.reach);
    this._mapOverlays(c, toPx, s, rwy, plan, pos);
    c.restore();
    // ---- the display itself (screen frame): range rings, compass rose, lubber mark
    const C = Hud.DC;
    c.save();
    const step = [500, 1000, 2000, 5000, 10000, 20000, 50000, 100000].find((d) => R / d <= 3.4) || 100000;
    c.strokeStyle = 'rgba(162, 164, 166, 0.4)'; c.lineWidth = 1; c.setLineDash([2, 4]);
    for (let d = step; d < R * 0.97; d += step) { c.beginPath(); c.arc(cx, cy, d * s, 0, 2 * Math.PI); c.stroke(); }
    c.setLineDash([]);
    for (let d = step; d < R * 0.97; d += step) strokeText(c, `${d / 1000}`, cx + d * s * 0.7071 + 3, cy - d * s * 0.7071 - 3, 9, C.lbl, 'left', '400', 'alphabetic', 2);
    // compass rose: a tick every 10 deg (longer every 30), the heading every 30 (N E S W at the cardinals)
    c.strokeStyle = C.dat; c.lineWidth = 1;
    c.beginPath();
    for (let d = 0; d < 360; d += 10) {
      const a = d * D2R + rot - Math.PI / 2, co = Math.cos(a), si = Math.sin(a), l = d % 30 === 0 ? 7 : 4;
      c.moveTo(cx + co * RP, cy + si * RP); c.lineTo(cx + co * (RP - l), cy + si * (RP - l));
    }
    c.stroke();
    for (let d = 0; d < 360; d += 30) {
      const a = d * D2R + rot - Math.PI / 2;
      strokeText(c, d % 90 === 0 ? 'NESW'[d / 90] : String(d / 10), cx + Math.cos(a) * (RP - 15), cy + Math.sin(a) * (RP - 15), 10, C.dat, 'center', '400', 'middle', 2);
    }
    c.strokeStyle = C.lbl; c.beginPath(); c.arc(cx, cy, RP - 0.5, 0, 2 * Math.PI); c.stroke();
    // lubber mark: the track, straight up
    c.fillStyle = C.dat; c.beginPath(); c.moveTo(cx - 5, cy - RP); c.lineTo(cx + 5, cy - RP); c.lineTo(cx, cy - RP + 8); c.closePath(); c.fill();
    // ---- targets: the active one magenta, the others white; one beyond the range is a pin on the rim
    const km = (d) => (d >= 9950 ? `${Math.round(d / 1000)} KM` : d >= 1000 ? `${(d / 1000).toFixed(1)} KM` : `${Math.round(d / 10) * 10} M`);
    c.lineJoin = 'miter';
    for (const m of marks) {
      const col = m.col || (m.next ? C.mag : C.dat);
      let [x, y] = scr(m.e, m.n);
      const dx = x - cx, dy = y - cy, d = Math.hypot(dx, dy) || 1, far = d > RP * 0.86;
      if (far) { x = cx + dx / d * RP * 0.84; y = cy + dy / d * RP * 0.84; }
      c.strokeStyle = col; c.fillStyle = col; c.lineWidth = 1.5;
      c.beginPath();
      if (far) { const ux = dx / d, uy = dy / d; c.moveTo(x + ux * 8, y + uy * 8); c.lineTo(x - ux * 3 - uy * 5.5, y - uy * 3 + ux * 5.5); c.lineTo(x - ux * 3 + uy * 5.5, y - uy * 3 - ux * 5.5); c.closePath(); c.fill(); }
      else { c.moveTo(x, y - 6); c.lineTo(x + 6, y); c.lineTo(x, y + 6); c.lineTo(x - 6, y); c.closePath(); c.fillStyle = C.disp; c.fill(); c.stroke(); }
      if (m.next || !far) {
        const txt = far ? km(Math.hypot(m.e - pos[0], m.n - pos[1])) : m.name, left = x > cx + RP * 0.25;
        const tx = far ? x - dx / d * 12 : x + (left ? -10 : 10), ty = far ? y - dy / d * 12 : y;
        mapLabel(c, txt, tx, ty, 10.5, col, far ? 'center' : left ? 'right' : 'left');
      }
    }
    // hazards: a cell's name and tops [km], crossing traffic as its TCAS symbol (amber circle: traffic advisory,
    // red square: resolution) with its track and its height against the vehicle's in hundreds of metres
    for (const cl of opts.haz?.cells || []) {
      const [x, y] = scr(cl.e, cl.n);
      if (Math.hypot(x - cx, y - cy) < RP * 0.9) mapLabel(c, `CB ${(cl.top / 1000).toFixed(0)} KM`, x, y, 10, '#ffe04a', 'center');
    }
    const tf = opts.haz?.traffic;
    if (tf) {
      let [x, y] = scr(tf.e, tf.n);
      const dx = x - cx, dy = y - cy, d = Math.hypot(dx, dy) || 1;
      if (d > RP * 0.9) { x = cx + dx / d * RP * 0.9; y = cy + dy / d * RP * 0.9; }
      const col = tf.ra ? '#ff3b30' : '#ffe04a', a = (tf.hdg - track) * D2R, dz = tf.alt - pos[2];
      c.strokeStyle = col; c.fillStyle = col; c.lineWidth = 1.5;
      c.beginPath(); c.moveTo(x, y); c.lineTo(x + Math.sin(a) * 16, y - Math.cos(a) * 16); c.stroke();
      c.beginPath(); if (tf.ra) c.rect(x - 5, y - 5, 10, 10); else c.arc(x, y, 5, 0, 2 * Math.PI); c.fill();
      mapLabel(c, `${dz >= 0 ? '+' : '-'}${String(Math.min(99, Math.round(Math.abs(dz) / 100))).padStart(2, '0')}`, x, y + 13, 10, col, 'center');
    }
    // the vehicle: always in the middle, nose up (white outline, black core)
    c.translate(cx, cy);
    c.fillStyle = C.disp; c.strokeStyle = C.dat; c.lineWidth = 1.5;
    c.beginPath(); c.moveTo(0, -9); c.lineTo(6, 6); c.lineTo(0, 3); c.lineTo(-6, 6); c.closePath(); c.fill(); c.stroke();
    c.restore();
    // data boxes on the vertical axis: the distance to the target below (with its name while it is only a pin on
    // the rim), the glide range above
    const box = (str, y, col) => {
      c.font = `500 10.5px ${UI_FACE}`;
      const w = Math.round((ASCII.test(str) ? textW(str, 10.5) : c.measureText(str).width) + 12);
      const x0 = Math.round(cx - w / 2) + 0.5, y0 = Math.round(y - 8) + 0.5;
      c.fillStyle = 'rgba(6, 10, 18, 0.86)'; c.fillRect(x0, y0, w, 16);
      c.strokeStyle = '#2c3846'; c.lineWidth = 1; c.strokeRect(x0, y0, w, 16);
      mapLabel(c, str, cx, y0 + 8, 10.5, col, 'center');
    };
    box(marks.length ? (dT * s > RP * 0.86 ? `${tgt.name} ${km(dT)}` : km(dT)) : `RNG ${Math.round(R / 1000)} KM`, cy + RP * 0.62, marks.length && tgt.next ? C.mag : C.dat);
    if (opts.reach) box(opts.reach.ok ? `滑翔 ${km(opts.reach.r)}` : `滑翔 ${km(opts.reach.r)} · 够不到跑道`, cy - RP * 0.62, opts.reach.ok ? '#45e0ff' : '#ff3b30');
  }

  /** precipitation as radar echoes: a coarse grid around (pos), green -> yellow -> red with the rain rate */
  _rainEchoes(rain, pos, half, t, cv) {
    const N = 36;
    if (!cv) { cv = document.createElement('canvas'); cv.width = cv.height = N; }
    const g = cv.getContext('2d'), img = g.createImageData(N, N), px = img.data;
    let any = false;
    for (let j = 0; j < N; j++) for (let i = 0; i < N; i++) {
      const v = rain(pos[0] - half + (i + 0.5) / N * 2 * half, pos[1] + half - (j + 0.5) / N * 2 * half);
      // (light rain is left out and the echoes stay see-through: in a storm most of the scope is under some rain,
      // and the ground picture, the runway and the plan have to stay readable through it)
      if (!(v > 0.15)) continue;
      any = true;
      const o = (j * N + i) * 4, u = Math.min(1, v);
      px[o] = u < 0.55 ? 0 : 255; px[o + 1] = u < 0.55 ? 200 : u < 0.85 ? 224 : 40; px[o + 2] = u < 0.55 ? 40 : 30; px[o + 3] = Math.round(40 + 110 * u);
    }
    g.putImageData(img, 0, 0);
    return { cv, e: pos[0], n: pos[1], half, t, any };
  }
}
