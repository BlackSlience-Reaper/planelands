// Head-up display (conformal, orbiter style), flight data panel, control-surface
// diagram and the navigation map.
import * as THREE from 'three';
import { satelliteMap } from './satmap.js';
import { enuToThree } from '../core/frames.js';

const D2R = Math.PI / 180;
const _v = new THREE.Vector3(), _p = new THREE.Vector3();
// radar scope: the ranges it steps through by itself [m]; temporaries of drawNavMarks
const RADAR_RANGES = [5000, 10000, 20000, 40000, 80000, 160000];
const _nv = new THREE.Vector3(), _np = new THREE.Vector3(), _nq = new THREE.Quaternion();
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
      onSea: (rgb) => { this._buildMapImage(rgb); },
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

  /** the land-cover picture of the whole map; sea: its water colour (the satellite imagery's, once that is known) */
  _buildMapImage(sea = [22, 52, 78]) {
    const T = this.terrain; if (!T) return;
    const N = 512, img = document.createElement('canvas');
    img.width = N; img.height = N;
    const c = img.getContext('2d');
    const id = c.createImageData(N, N);
    const half = T.extent / 2;
    for (let j = 0; j < N; j++) for (let i = 0; i < N; i++) {
      const e = -half + (i + 0.5) / N * T.extent, n = half - (j + 0.5) / N * T.extent;
      const h = T.heightAt(e, n), hx = T.heightAt(e + 300, n), hy = T.heightAt(e, n + 300);
      const lc = T.landcoverAt(e, n);
      let r, g, b;
      if (lc[3] > 0.05 || h < 0) { [r, g, b] = sea; }
      else {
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
    this.mapImg = img;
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

  // ------------------------------------------------------------------ orbiter HUD (cockpit view)
  // Approach-and-land format after the SCOM: boresight, velocity vector, guidance diamond, airspeed
  // (KEAS) and altitude tapes (R = radar altitude), horizon with heading marks, pitch scale, runway
  // outline, flare triangles, normal acceleration, commanded speedbrake, guidance mode.  The display
  // is collimated: symbols are placed by angle in the vehicle frame (or the world frame for the
  // conformal ones) and clipped to the combiner glass.
  drawOrbiterHud(camera, s, clip) {
    const ctx = this.ctx, W = this.cv.width, H = this.cv.height, k = this.dpr || 1;
    if (!clip || !s || !s.bodyQuat) return;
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
    if (!c0 || !c1) return;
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
    const col = 'rgba(110,255,140,0.95)';
    ctx.save();
    ctx.beginPath(); clip.forEach(([x, y], i) => (i ? ctx.lineTo(x, y) : ctx.moveTo(x, y))); ctx.closePath(); ctx.clip();
    ctx.strokeStyle = col; ctx.fillStyle = col; ctx.lineWidth = Math.max(1.2, 0.075 * ppd);
    ctx.shadowColor = 'rgba(70,255,110,0.9)'; ctx.shadowBlur = 0.35 * ppd;
    ctx.lineCap = 'round';
    const font = (deg) => { ctx.font = `600 ${Math.max(9, deg * ppd).toFixed(1)}px "Arial Narrow", "Roboto Condensed", Arial, sans-serif`; };
    const seg = (p, q2) => { if (p && q2) { ctx.moveTo(p[0], p[1]); ctx.lineTo(q2[0], q2[1]); } };
    // ---- world-referenced: horizon with heading marks, pitch scale
    const fwd = _d.set(1, 0, 0).applyQuaternion(q).clone();
    const hdgV = Math.atan2(fwd.x, -fwd.z);
    const wdir = (hdg, el) => new THREE.Vector3(Math.sin(hdg) * Math.cos(el), Math.sin(el), -Math.cos(hdg) * Math.cos(el));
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
      if (hv % 10 === 0 && pu) ctx.fillText(String(((hv / 10) % 36 + 36) % 36).padStart(2, '0'), pu[0], pu[1] - 0.15 * ppd);
    }
    for (let p = -25; p <= 20; p += 5) {
      if (p === 0) continue;
      const L = proj(wdir(hdgV - 1.6 * D2R, p * D2R)), Lm = proj(wdir(hdgV - 0.5 * D2R, p * D2R));
      const R = proj(wdir(hdgV + 1.6 * D2R, p * D2R)), Rm = proj(wdir(hdgV + 0.5 * D2R, p * D2R));
      if (!L || !R) continue;
      ctx.setLineDash(p < 0 ? [0.35 * ppd, 0.25 * ppd] : []);
      ctx.beginPath(); seg(L, Lm); seg(Rm, R); ctx.stroke();
      ctx.setLineDash([]);
      font(0.5); ctx.textAlign = 'right'; ctx.fillText(String(Math.abs(p)), L[0] - 0.2 * ppd, L[1] + 0.18 * ppd);
    }
    // ---- runway outline (conformal)
    const rw = s.rwNow || (this.world && this.world.runway);   // (the alternate after a divert: main.js)
    if (rw) {
      const h = rw.heading_deg * D2R, u = [Math.sin(h), Math.cos(h)], v = [u[1], -u[0]], c = rw.center_en || [0, 0];
      const L2 = rw.length / 2, W2 = rw.width / 2, el = rw.elevation || 0;
      const corner = (su, sv) => { const e = c[0] + u[0] * L2 * su + v[0] * W2 * sv, n = c[1] + u[1] * L2 * su + v[1] * W2 * sv; return enuToThree(e, n, el, new THREE.Vector3()).sub(camera.position).normalize(); };
      const pts = [corner(-1, -1), corner(1, -1), corner(1, 1), corner(-1, 1)].map(proj);
      if (pts.every(Boolean)) { ctx.beginPath(); pts.forEach((p, i) => (i ? ctx.lineTo(p[0], p[1]) : ctx.moveTo(p[0], p[1]))); ctx.closePath(); ctx.stroke(); }
    }
    // ---- boresight (vehicle x axis)
    ctx.beginPath();
    ctx.moveTo(c0[0] - 0.9 * ppd, c0[1]); ctx.lineTo(c0[0] - 0.35 * ppd, c0[1]); ctx.lineTo(c0[0] - 0.18 * ppd, c0[1] + 0.25 * ppd);
    ctx.lineTo(c0[0], c0[1]); ctx.lineTo(c0[0] + 0.18 * ppd, c0[1] + 0.25 * ppd); ctx.lineTo(c0[0] + 0.35 * ppd, c0[1]); ctx.lineTo(c0[0] + 0.9 * ppd, c0[1]);
    ctx.stroke();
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
      ctx.beginPath(); seg(top, bot); ctx.stroke();
      font(0.55);
      ctx.textAlign = align;
      const dir = align === 'right' ? -1 : 1;
      for (let t = Math.ceil((val - span) / minor) * minor; t <= val + span; t += minor) {
        const el = (t - val) / span * 4.2;
        const p = hp(az, el); if (!p) continue;
        const big = Math.abs(t % major) < 1e-6;
        ctx.beginPath(); ctx.moveTo(p[0], p[1]); ctx.lineTo(p[0] + dir * (big ? 0.5 : 0.28) * ppd, p[1]); ctx.stroke();
        if (big && Math.abs(el) > 0.8) ctx.fillText(label(t), p[0] + dir * 0.65 * ppd, p[1] + 0.2 * ppd);
      }
      // current value window
      const m = hp(az, 0);
      const bw = 2.5 * ppd, bh = 0.85 * ppd, bx = align === 'right' ? m[0] - 0.55 * ppd - bw : m[0] + 0.55 * ppd;
      ctx.save(); ctx.shadowBlur = 0; ctx.fillStyle = 'rgba(0,0,0,0.0)'; ctx.restore();
      ctx.beginPath(); ctx.rect(bx, m[1] - bh / 2, bw, bh); ctx.stroke();
      ctx.beginPath(); ctx.moveTo(m[0] + dir * 0.05 * ppd, m[1]); ctx.lineTo(m[0] + dir * 0.55 * ppd, m[1] - 0.3 * ppd); ctx.lineTo(m[0] + dir * 0.55 * ppd, m[1] + 0.3 * ppd); ctx.closePath(); ctx.stroke();
      font(0.68); ctx.textAlign = 'center';
      ctx.fillText(label(digital ?? val, true), bx + bw / 2, m[1] + 0.25 * ppd);
      if (rLetter) { font(0.6); ctx.fillText('R', bx + bw / 2, m[1] + 1.15 * ppd); }
    };
    tape(-6.3, F.keas, 25, 5, 10, (t) => String(Math.round(t)), 'right', false, F.keasD);
    const radar = radar0, altFt = F.alt;
    const span = altFt > 3000 ? 1000 : altFt > 600 ? 250 : 60;
    tape(6.3, altFt, span, span / 5, span, (t, cur) => (cur ? String(Math.round(t / (altFt > 1000 ? 10 : 1)) * (altFt > 1000 ? 10 : 1)) : String(Math.round(t))), 'left', radar, F.altD);
    // ---- lower status line: Nz, guidance mode, commanded speedbrake
    font(0.62);
    const b1 = hp(-5.6, -6.0), b2 = hp(0, -6.0), b3 = hp(5.6, -6.0);
    if (b1) { ctx.textAlign = 'center'; ctx.fillText(`${isFinite(F.nzD) ? F.nzD.toFixed(1) : '-'} G`, b1[0], b1[1]); }
    const mode = { ACQ: 'TAEM ACQ', HAC: 'TAEM HDG', PRF: 'TAEM PRFNL', MAXRANGE: 'MXRNG', HOLD: 'HOLD', OGS: 'OGS', PREFLARE: 'FLARE', IGS: 'FLARE', FLARE: 'FNLFL' }[g.sub] || (g.phase === 'TOUCHDOWN' ? 'DEROT' : g.phase === 'ROLLOUT' ? 'ROLLOUT' : '');
    if (b2 && mode) { ctx.textAlign = 'center'; ctx.fillText(mode, b2[0], b2[1]); }
    const sbc = s.cmd && isFinite(s.cmd.speedbrake) ? s.cmd.speedbrake : (s.surf ? s.surf.speedbrake : NaN);
    if (b3 && isFinite(sbc)) { ctx.textAlign = 'center'; ctx.fillText(`SB ${Math.round(sbc / 98.6 * 100)}`, b3[0], b3[1]); }
    if (onGnd && b1) {                          // rollout: groundspeed with G after nose gear touchdown
      const gsKt = Math.hypot(s.vel[0], s.vel[1]) * 1.943844, ng = s.gear?.wow?.[0];
      const p = hp(-5.6, 3.4); if (p) { ctx.textAlign = 'center'; ctx.fillText(`${Math.round(gsKt)}${ng ? ' G' : ''}`, p[0], p[1]); }
    }
    ctx.restore();
  }

  // ------------------------------------------------------------------ full-screen HUD
  drawHud(camera, state, visible, cockpit = false, clip = null) {
    const ctx = this.ctx, W = this.cv.width, H = this.cv.height;
    ctx.clearRect(0, 0, W, H);
    // the flight deck outside the game mode keeps the Orbiter's own HUD on its combiner glass
    if (cockpit && !state?.game) { this.drawOrbiterHud(camera, state, clip); if (state?.navMarks) this.drawNavMarks(camera, state.navMarks); return; }
    if (state?.navMarks) this.drawNavMarks(camera, state.navMarks);
    if (!visible || !state) return;
    this.drawFlightHud(camera, state, cockpit);
  }

  /** Head-up symbology over the whole view (the chase camera, and the flight deck in the game mode), sized with
   *  the window.  Conformal: horizon and pitch ladder, runway outline, the nose (waterline), the velocity vector
   *  and the director diamond.  Fixed on the screen: heading tape with the track and the runway-bearing bugs, bank
   *  scale, airspeed and altitude tapes with digital windows, and around them Mach, ground speed, angle of attack,
   *  load factor, vertical speed, flight-path angle, runway and distance, energy against the plan, guidance mode,
   *  speedbrake, gear, wind on the runway, throttle and fuel.  s.game: metres and m/s (the game mode's units),
   *  otherwise feet; s.lip: the bottom of the outside view in the flight deck (world/cockpit.js lipPoint). */
  drawFlightHud(camera, s, cockpit = false) {
    const ctx = this.ctx, W = this.cv.width, H = this.cv.height, k = this.dpr || 1;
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
    const half = Math.min(0.29 * W, 520 * u), xl = cx - half, xr = cx + half;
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
    // ---- pens
    const GREEN = 'rgba(120,255,160,0.96)', AMBER = 'rgba(255,196,84,1)', RED = 'rgba(255,112,92,1)', MAG = 'rgba(255,128,224,1)';
    ctx.save();
    ctx.lineCap = 'round'; ctx.lineJoin = 'round'; ctx.textBaseline = 'alphabetic';
    const pen = (c = GREEN, lw = 1.8) => {
      ctx.strokeStyle = c; ctx.fillStyle = c; ctx.lineWidth = lw * u;
      ctx.shadowColor = c === GREEN ? 'rgba(60,255,120,0.8)' : c; ctx.shadowBlur = 6 * u;
    };
    const font = (px, bold = false) => { ctx.font = `${bold ? 700 : 500} ${(px * u).toFixed(1)}px "JetBrains Mono", Consolas, monospace`; };
    // (text: a dark edge under the glow, so it reads over cloud and the white runway as well)
    const txt = (str, x, y, align = 'left') => {
      ctx.textAlign = align;
      const sb = ctx.shadowBlur, ss = ctx.strokeStyle, lw = ctx.lineWidth;
      ctx.shadowBlur = 0; ctx.strokeStyle = 'rgba(0,16,8,0.62)'; ctx.lineWidth = 3.4 * u; ctx.strokeText(str, x, y);
      ctx.shadowBlur = sb; ctx.strokeStyle = ss; ctx.lineWidth = lw; ctx.fillText(str, x, y);
    };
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
    if (rw) {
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
      const on = cue && Math.abs(cue.x) < 0.1 && Math.abs(cue.y) < 0.13, r = (cue ? 18 : 13) * u;
      ctx.save();
      pen(on || !cue ? GREEN : AMBER, cue ? 2.8 : 2.0);
      if (!cue) { ctx.strokeStyle = AMBER; ctx.shadowColor = AMBER; }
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
      ctx.lineTo(cx + 34 * u, ty + 37 * u); ctx.lineTo(cx + 34 * u, ty + 11 * u); ctx.lineTo(cx + 7 * u, ty + 11 * u); ctx.closePath(); ctx.stroke();
      font(20, true); txt(String(Math.round(dig('hdg', hdg)) % 360).padStart(3, '0'), cx, ty + 31 * u, 'center');
      // bugs
      const bug = (deg, draw) => { const d = wrap(deg - hdg), cl = Math.max(-hs, Math.min(hs, d)); draw(cx + cl * ppd, Math.abs(d) > hs); };
      if (isFinite(a.track) && (a.gs ?? 99) > 10) bug(a.track, (x, off) => { if (off) return; ctx.beginPath(); ctx.arc(x, ty + 6 * u, 4.2 * u, 0, Math.PI * 2); ctx.stroke(); });
      if (rw && s.pos) {
        const c = rw.center_en || [0, 0], brg = Math.atan2(c[0] - s.pos[0], c[1] - s.pos[1]) / D2R;
        if (Math.hypot(c[0] - s.pos[0], c[1] - s.pos[1]) > 2500) {
          bug(brg, (x, off) => {
            ctx.save(); pen(MAG, 2.0); if (off) ctx.globalAlpha = 0.6;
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
        ctx.save(); if (big) pen(AMBER, 2.0);
        ctx.beginPath(); ctx.moveTo(tip[0], tip[1]); ctx.lineTo(bx + cs * 8 * u, by + sx * 8 * u); ctx.lineTo(bx - cs * 8 * u, by - sx * 8 * u); ctx.closePath(); ctx.stroke();
        if (Math.abs(a.phi) >= 5) { font(13); txt(`${Math.round(Math.abs(dig('phi', a.phi)))}°`, cx + sx * (Rb - 34 * u), by0 - cs * (Rb - 34 * u) + 5 * u, 'center'); }
        ctx.restore();
      }
    }
    // ---- airspeed tape (left)
    const kt = isFinite(a.gs) ? a.gs * 1.943844 : (s.vel ? Math.hypot(s.vel[0], s.vel[1]) * 1.943844 : NaN);
    if (isFinite(keasS)) {
      const span = 55, ppk = th / span;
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
      // the speed the jet's guidance holds (amber caret on the tape)
      const vt = pw?.tel?.target?.keas;
      if (isFinite(vt) && Math.abs(vt - keasS) < span) {
        const y = cy - (vt - keasS) * ppk;
        ctx.save(); pen(AMBER, 2.0); ctx.beginPath(); ctx.moveTo(xl + 3 * u, y); ctx.lineTo(xl + 15 * u, y - 7 * u); ctx.lineTo(xl + 15 * u, y + 7 * u); ctx.closePath(); ctx.stroke(); ctx.restore();
      }
      // digital window
      const bad = s.inc?.airdata_bad, alarm = w.valid && (w.overspeed || w.stall);
      ctx.save(); if (alarm || bad) pen(RED, 2.0);
      const x0 = xl - 132 * u, x1 = xl - 18 * u;
      ctx.beginPath(); ctx.moveTo(xl - 3 * u, cy); ctx.lineTo(x1, cy - 9 * u); ctx.lineTo(x1, cy - 23 * u); ctx.lineTo(x0, cy - 23 * u); ctx.lineTo(x0, cy + 23 * u); ctx.lineTo(x1, cy + 23 * u); ctx.lineTo(x1, cy + 9 * u); ctx.closePath();
      ctx.save(); ctx.shadowBlur = 0; ctx.fillStyle = 'rgba(0,14,6,0.42)'; ctx.fill(); ctx.restore();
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
      row(2, 'α', `${fmt(dig('alpha', a.alpha), 1)}°`, w.valid && w.stall ? RED : null);
      row(3, 'G', fmt(dig('nz', a.nz), 2), Math.abs(a.nz ?? 1) > 2.2 ? AMBER : null);
      const sb = s.surf && isFinite(s.surf.speedbrake) ? s.surf.speedbrake / 98.6 * 100 : NaN;
      const sbc = s.surf_cmd && isFinite(s.surf_cmd.speedbrake) ? s.surf_cmd.speedbrake / 98.6 * 100 : NaN;
      if (isFinite(sb)) row(4, 'SB', `${isFinite(sbc) && Math.abs(sbc - sb) > 8 ? `→${Math.round(sbc)} ` : ''}${Math.round(sb)}%`);
      const gp = s.gear?.pos ?? 0, moving = gp >= 0.03 && gp <= 0.95;
      row(5, 'GEAR', gp > 0.95 ? 'DN' : gp < 0.03 ? 'UP' : `${Math.round(gp * 100)}%`, moving ? AMBER : null);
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
      const x0 = xr + 18 * u, x1 = xr + 148 * u;
      ctx.beginPath(); ctx.moveTo(xr + 3 * u, cy); ctx.lineTo(x0, cy - 9 * u); ctx.lineTo(x0, cy - 23 * u); ctx.lineTo(x1, cy - 23 * u); ctx.lineTo(x1, cy + 23 * u); ctx.lineTo(x0, cy + 23 * u); ctx.lineTo(x0, cy + 9 * u); ctx.closePath();
      ctx.save(); ctx.shadowBlur = 0; ctx.fillStyle = 'rgba(0,14,6,0.42)'; ctx.fill(); ctx.restore();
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
        w.valid && w.sink ? RED : null);
      row(1, 'γ', `${fmt(dig('gam', a.gamma), 1)}°`);
      const end = g.rwy || s.pw?.dest, dthr = s.rwy?.dist_thr || {}, dist = isFinite(dthr[end]) ? dthr[end] : (rw && s.pos ? Math.hypot((rw.center_en?.[0] || 0) - s.pos[0], (rw.center_en?.[1] || 0) - s.pos[1]) : NaN);
      if (isFinite(dist)) {
        const dv = dig('dist', dist);
        row(2, `RWY ${end || ''}`, metric ? `${(dv / 1000).toFixed(dv < 20000 ? 1 : 0)} km` : `${(dv / 1852).toFixed(dv < 37000 ? 1 : 0)} NM`, MAG);
      }
      if (isFinite(g.energy_err) && /TAEM/.test(g.phase || '') && !pw) {
        const e = dig('en', g.energy_err);
        row(3, 'E', `${e >= 0 ? '+' : ''}${Math.round(e * AU / 10) * 10} ${metric ? 'm' : 'FT'}`, Math.abs(e) > 600 ? AMBER : null);
      } else if (pw?.tel?.target && isFinite(pw.tel.target.alt) && !onGnd) {
        row(3, 'TGT', `${Math.round(pw.tel.target.alt * AU / 10) * 10} ${metric ? 'm' : 'FT'}`, AMBER);
      }
      const e = s.env;
      if (e && isFinite(e.wind)) {
        const K = metric ? 1 : 1.943844, gusty = (e.turb ?? 0) > 0.28 ? AMBER : null;
        row(4, 'WIND', `${String(Math.round(e.dir) % 360).padStart(3, '0')}°/${Math.round(e.wind * K)}${metric ? 'm/s' : 'kt'}`, gusty);
        if (rw && end && e.wind >= 1) {
          const d = (e.dir - (rw.heading_deg + (String(end) === String(rw.ends?.[1]) ? 0 : 180))) * D2R;
          const hw = e.wind * Math.cos(d) * K, xw = e.wind * Math.sin(d) * K;
          row(5, `${hw >= 0 ? 'HW' : 'TW'} ${Math.round(Math.abs(hw))}`, `XW ${Math.round(Math.abs(xw))}${Math.abs(xw) >= 0.5 ? (xw > 0 ? 'R' : 'L') : ''}`, gusty);
        }
      }
      if (pw?.eng && isFinite(pw.fuel)) row(6, 'FUEL', `${(pw.fuel / 1000).toFixed(1)} t`, pw.fuel < 1200 ? RED : null);
    }
    // ---- bottom centre: the guidance mode
    {
      const mode = pw ? `PWR ${pw.phase || ''}` : ({ ACQ: 'TAEM ACQ', HAC: 'TAEM HDG', PRF: 'TAEM PRFNL', MAXRANGE: 'MAX RANGE', HOLD: 'HOLD', OGS: 'OGS', PREFLARE: 'FLARE', IGS: 'FLARE', FLARE: 'FNL FLARE' }[g.sub]
        || (g.phase === 'TOUCHDOWN' ? 'DEROT' : g.phase === 'ROLLOUT' ? 'ROLLOUT' : `${g.phase || ''}${g.sub ? ' ' + g.sub : ''}`.toUpperCase()));
      font(18, true); txt(`${mode}${s.mode ? ` · ${s.mode === 'AUTO' ? 'AUTO' : 'CSS'}` : ''}`, cx, bot - 10 * u, 'center');
    }
    ctx.restore();
    ctx.shadowBlur = 0;
  }

  // ------------------------------------------------------------------ where to fly (game mode)
  /** marks: [{ p: THREE.Vector3 (world), name, dist [m], next }] - a labelled marker over each point; one that is
   *  outside the view (or behind the camera) becomes an arrow at the edge of the screen pointing toward it.
   *  next: the one to fly to now (magenta, as on an airliner's map); the others are white. */
  drawNavMarks(camera, marks) {
    const ctx = this.ctx, W = this.cv.width, H = this.cv.height, k = this.dpr || 1;
    const km = (d) => (d >= 9950 ? `${Math.round(d / 1000)} km` : d >= 1000 ? `${(d / 1000).toFixed(1)} km` : `${Math.round(d / 10) * 10} m`);
    ctx.save();
    ctx.setLineDash([]); ctx.textBaseline = 'middle';
    _nq.copy(camera.quaternion).invert();
    for (const m of marks) {
      const col = m.next ? '#ff8fe6' : 'rgba(255,255,255,0.92)', glow = m.next ? 'rgba(255,90,220,0.9)' : 'rgba(255,255,255,0.5)';
      _nv.copy(m.p).sub(camera.position).applyQuaternion(_nq);          // camera frame: x right, y up, -z ahead
      let x = 0, y = 0, off = true;
      if (_nv.z < 0) {
        _np.copy(m.p).project(camera);
        x = (_np.x * 0.5 + 0.5) * W; y = (1 - (_np.y * 0.5 + 0.5)) * H;
        off = x < W * 0.05 || x > W * 0.95 || y < H * 0.15 || y > H * 0.76;
      }
      const label = `${m.name}  ${km(m.dist)}`;
      ctx.font = `600 ${13 * k}px "Segoe UI", "PingFang SC", "Microsoft YaHei", sans-serif`;
      const tw = ctx.measureText(label).width, ph = 22 * k, pw = tw + 18 * k;
      const pill = (cx, cy) => {
        ctx.shadowBlur = 0;
        ctx.fillStyle = 'rgba(10,14,20,0.62)'; ctx.beginPath(); ctx.roundRect(cx - pw / 2, cy - ph / 2, pw, ph, ph / 2); ctx.fill();
        ctx.strokeStyle = m.next ? 'rgba(255,143,230,0.55)' : 'rgba(255,255,255,0.28)'; ctx.lineWidth = 1 * k; ctx.stroke();
        ctx.fillStyle = col; ctx.textAlign = 'center'; ctx.fillText(label, cx, cy + 0.5 * k);
      };
      ctx.strokeStyle = col; ctx.fillStyle = col; ctx.shadowColor = glow; ctx.shadowBlur = 8 * k; ctx.lineWidth = 2 * k;
      if (!off) {
        // over the point: a diamond on a short stem, the label above it
        const r = 9 * k;
        ctx.beginPath(); ctx.moveTo(x, y - r); ctx.lineTo(x + r, y); ctx.lineTo(x, y + r); ctx.lineTo(x - r, y); ctx.closePath(); ctx.stroke();
        ctx.beginPath(); ctx.arc(x, y, 2 * k, 0, 2 * Math.PI); ctx.fill();
        ctx.beginPath(); ctx.moveTo(x, y - r); ctx.lineTo(x, y - r - 12 * k); ctx.stroke();
        pill(Math.max(pw / 2 + 6 * k, Math.min(W - pw / 2 - 6 * k, x)), y - r - 12 * k - ph / 2 - 2 * k);
      } else {
        // outside the view: on the edge of a box inside the screen, toward the point
        let dx = _nv.x, dy = -_nv.y;
        const n = Math.hypot(dx, dy) || 1; dx /= n; dy /= n;
        const cx = W / 2, cy = H * 0.45, hx = W * 0.44, hy = H * 0.3;
        const t = Math.min(hx / Math.max(Math.abs(dx), 1e-6), hy / Math.max(Math.abs(dy), 1e-6));
        x = cx + dx * t; y = cy + dy * t;
        const a = 13 * k, nx = -dy, ny = dx;
        ctx.beginPath(); ctx.moveTo(x + dx * a, y + dy * a); ctx.lineTo(x - dx * a * 0.5 + nx * a * 0.8, y - dy * a * 0.5 + ny * a * 0.8);
        ctx.lineTo(x - dx * a * 0.1, y - dy * a * 0.1); ctx.lineTo(x - dx * a * 0.5 - nx * a * 0.8, y - dy * a * 0.5 - ny * a * 0.8); ctx.closePath(); ctx.fill();
        // the label on the inner side of the arrow
        const lx = x - dx * (a + 8 * k + pw / 2 * Math.abs(dx)), ly = y - dy * (a + 8 * k + ph / 2);
        pill(Math.max(pw / 2 + 6 * k, Math.min(W - pw / 2 - 6 * k, lx)), ly);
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
    if (this.ebar && isFinite(g.energy_err)) this.ebar.style.left = `${50 + Math.max(-1, Math.min(1, g.energy_err / 2500)) * 48}%`;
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

  // ------------------------------------------------------------------ control surface diagram
  drawSurfaces(surf, cmd) {
    const c = this.sctx, W = this.surf.width, H = this.surf.height;
    c.clearRect(0, 0, W, H);
    if (!surf) return;
    const g = this.geom;
    const top = 8, areaH = H - 82;
    const L = g.fuselage.nose_x - (g.bodyflap.hinge_x - g.bodyflap.chord);
    const sc = Math.min((W - 90) / (2 * g.wing.tip_y), areaH / L);
    const ox = W / 2, oy = top;
    const P = (x, y) => [ox + y * sc, oy + (g.fuselage.nose_x - x) * sc];
    c.strokeStyle = 'rgba(200,215,230,0.55)'; c.lineWidth = 1; c.fillStyle = 'rgba(160,180,200,0.07)';
    c.beginPath();
    const le = g.wing.le, te = g.wing.te;
    const pts = [[g.fuselage.nose_x, 0], [le[0][0], le[0][1]], [le[1][0], le[1][1]], [le[2][0], le[2][1]], [te[1][0], te[1][1]], [te[0][0], te[0][1]], [g.bodyflap.hinge_x - g.bodyflap.chord, g.bodyflap.half_span]];
    const all = [...pts, ...pts.slice().reverse().map(([x, y]) => [x, -y])];
    all.forEach(([x, y], i) => { const [px, py] = P(x, y); i ? c.lineTo(px, py) : c.moveTo(px, py); });
    c.closePath(); c.fill(); c.stroke();
    const colFor = (d) => d >= 0 ? `rgba(255,${Math.round(170 - Math.min(d, 20) * 4)},60,0.9)` : `rgba(80,${Math.round(170 + Math.min(-d, 30) * 2)},255,0.9)`;
    c.font = '10px "JetBrains Mono", Consolas, monospace';
    const teX = (y) => te[0][0] + (Math.abs(y) - te[0][1]) * (te[1][0] - te[0][0]) / (te[1][1] - te[0][1]);
    const drawEl = (y0, y1, chord, d, labelRow) => {
      const q = [P(teX(y0) + chord, y0), P(teX(y1) + chord, y1), P(teX(y1), y1), P(teX(y0), y0)];
      c.fillStyle = colFor(d); c.beginPath(); q.forEach(([px, py], i) => (i ? c.lineTo(px, py) : c.moveTo(px, py))); c.closePath(); c.fill();
      // value label outboard of the wing tip, one row per elevon
      const side = Math.sign(y0);
      const [tx, ty] = P(teX(11.9) + 1.5, side * 11.9);
      c.fillStyle = '#dfe8f1'; c.textAlign = side < 0 ? 'right' : 'left';
      c.fillText(`${labelRow}${d >= 0 ? '+' : ''}${d.toFixed(1)}`, tx + side * 6, ty - 14 + (labelRow.startsWith('o') ? 0 : 12));
      c.textAlign = 'left';
    };
    drawEl(-3.05, -7.2, 2.55, surf.elevon_li ?? 0, 'i '); drawEl(-7.3, -11.45, 2.05, surf.elevon_lo ?? 0, 'o ');
    drawEl(3.05, 7.2, 2.55, surf.elevon_ri ?? 0, 'i '); drawEl(7.3, 11.45, 2.05, surf.elevon_ro ?? 0, 'o ');
    const bf = g.bodyflap;
    const b0 = P(bf.hinge_x, -bf.half_span), b1 = P(bf.hinge_x - bf.chord, bf.half_span);
    c.fillStyle = colFor(surf.bodyflap ?? 0); c.fillRect(b0[0], b0[1], b1[0] - b0[0], b1[1] - b0[1]);
    const bar = (y, label, v, lo, hi) => {
      const x0 = 8, w = W - 16;
      c.fillStyle = 'rgba(255,255,255,0.08)'; c.fillRect(x0, y, w, 5);
      const z = x0 + w * (0 - lo) / (hi - lo), p = x0 + w * (v - lo) / (hi - lo);
      c.fillStyle = colFor(v); c.fillRect(Math.min(z, p), y, Math.abs(p - z) || 1, 5);
      c.fillStyle = '#9fb2c6'; c.fillText(`${label} ${v.toFixed(1)}°`, x0, y - 3);
    };
    bar(H - 58, '体襟翼 BF', surf.bodyflap ?? 0, -11.7, 22.5);
    bar(H - 34, '方向舵 RUD', surf.rudder ?? 0, -27.1, 27.1);
    bar(H - 10, '减速板 SB', surf.speedbrake ?? 0, 0, 98.6);
  }

  // ------------------------------------------------------------------ vertical situation (altitude vs range-to-go)
  drawProfile(state, plan) {
    const c = this.vctx; if (!c) return;
    const W = this.vs.width, H = this.vs.height;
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
    const pl = 34, pr_ = 8, pt = 16, pb = 18;
    const X = (r) => W - pr_ - (r / xmax) * (W - pl - pr_);
    const Y = (h) => H - pb - (h / ymax) * (H - pt - pb);
    c.font = '10px "JetBrains Mono", Consolas, monospace';
    c.fillStyle = '#9fb2c6'; c.fillText('VERT SIT  高度 / 待飞距离', 8, 11);
    // grid
    c.strokeStyle = 'rgba(160,190,220,0.12)'; c.lineWidth = 1;
    const stepX = xmax > 80000 ? 20000 : xmax > 30000 ? 10000 : 5000, stepY = ymax > 15000 ? 5000 : ymax > 6000 ? 2000 : 1000;
    c.beginPath();
    for (let r = 0; r <= xmax; r += stepX) { c.moveTo(X(r), pt); c.lineTo(X(r), H - pb); }
    for (let h = 0; h <= ymax; h += stepY) { c.moveTo(pl, Y(h)); c.lineTo(W - pr_, Y(h)); }
    c.stroke();
    c.fillStyle = 'rgba(159,178,198,0.8)';
    for (let r = 0; r <= xmax; r += stepX * 2) c.fillText(`${(r / 1000).toFixed(0)}`, X(r) - 6, H - 5);
    for (let h = stepY; h <= ymax; h += stepY * (ymax > 12000 ? 2 : 1)) c.fillText(`${(h / 1000).toFixed(0)}k`, 4, Y(h) + 3);
    const line = (pts, col, w = 1.6, dash = []) => { if (pts.length < 2) return; c.strokeStyle = col; c.lineWidth = w; c.setLineDash(dash); c.beginPath(); pts.forEach(([r, h], i) => (i ? c.lineTo(X(r), Y(h)) : c.moveTo(X(r), Y(h)))); c.stroke(); c.setLineDash([]); };
    if (ref.plan) { line(ref.plan, plan.fallback ? 'rgba(255,190,90,0.9)' : 'rgba(110,220,255,0.95)', 1.8); line(ref.app, 'rgba(255,190,80,0.95)', 1.8); }
    line(this.profHist, 'rgba(255,160,70,0.9)', 1.4);
    if (rtg !== null) {
      c.fillStyle = '#ffd36a'; c.beginPath(); c.arc(X(rtg), Y(alt), 3.5, 0, Math.PI * 2); c.fill();
      c.fillStyle = '#dfe8f1'; c.fillText(`${(alt / 1000).toFixed(1)} km`, Math.min(X(rtg) + 6, W - 60), Y(alt) - 5);
    } else { c.fillStyle = '#7f93a8'; c.fillText('等待制导数据…', W / 2 - 40, H / 2); }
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
    const c = this.mctx, W = cw / z, H = ch / z;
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
    // terrain image
    const [x0, y0] = toPx(-T.extent / 2, T.extent / 2);
    c.globalAlpha = 0.95;
    c.drawImage(this.mapImg, x0, y0, T.extent * s, T.extent * s);
    c.globalAlpha = 1;
    if (this.sat) {
      c.imageSmoothingQuality = 'high';
      for (const lv of this.sat.levels) {
        const [lx, ly] = toPx(lv.e - lv.half, lv.n + lv.half);
        c.drawImage(lv.canvas, lx, ly, 2 * lv.half * s, 2 * lv.half * s);
      }
    }
    if (opts.reach) this._drawReach(c, toPx, pos, track, opts.reach);
    this._mapOverlays(c, toPx, s, rwy, plan, pos);
    // orbiter icon
    const [px, py] = toPx(pos[0], pos[1]);
    c.save(); c.translate(px, py); c.rotate(track * D2R);
    c.fillStyle = '#ffd36a'; c.strokeStyle = '#000'; c.lineWidth = 1;
    c.beginPath(); c.moveTo(0, -9); c.lineTo(6, 6); c.lineTo(0, 3); c.lineTo(-6, 6); c.closePath(); c.fill(); c.stroke();
    c.restore();
    // scale bar
    const bar = [50000, 20000, 10000, 5000, 2000, 1000].find((b) => b * s <= 90) || 1000;
    c.fillStyle = 'rgba(0,0,0,0.5)'; c.fillRect(8, H - 22, bar * s + 50, 16);
    c.strokeStyle = '#fff'; c.lineWidth = 1; c.beginPath(); c.moveTo(12, H - 10); c.lineTo(12 + bar * s, H - 10); c.stroke();
    c.fillStyle = '#fff'; c.font = '10px "JetBrains Mono", Consolas, monospace'; c.textAlign = 'left'; c.fillText(`${bar / 1000} km`, 16 + bar * s, H - 9);
    c.fillText('N', W - 14, 14);
    if (cw > 500) { c.textAlign = 'right'; c.fillStyle = 'rgba(255,255,255,0.75)'; c.fillText('滚轮缩放 · 点击或 Esc 收起', W - 10, H - 9); c.textAlign = 'left'; }
  }

  /** the glide range (opts.reach: { r, turn, ok } - ok: the runway is inside) as a dashed outline on the map */
  _drawReach(c, toPx, pos, track, reach) {
    const t = track * D2R, sn = Math.sin(t), cs = Math.cos(t);
    c.save();
    c.beginPath();
    reachOutline(reach).forEach(([f, r], i) => { const q = toPx(pos[0] + f * sn + r * cs, pos[1] + f * cs - r * sn); i ? c.lineTo(...q) : c.moveTo(...q); });
    c.closePath();
    c.fillStyle = reach.ok ? 'rgba(120,225,255,0.07)' : 'rgba(255,110,80,0.09)'; c.fill();
    c.strokeStyle = reach.ok ? 'rgba(140,230,255,0.9)' : 'rgba(255,130,100,0.95)'; c.lineWidth = 1.5; c.setLineDash([6, 4]); c.stroke();
    c.restore();
  }

  /** what both forms of the map draw over the ground picture: runway, extended centrelines, the plan, the trail */
  _mapOverlays(c, toPx, s, rwy, plan, pos) {
    // runway
    const L = rwy.length, h = rwy.heading_deg * D2R;
    const a = toPx(-Math.sin(h) * L / 2, -Math.cos(h) * L / 2), b = toPx(Math.sin(h) * L / 2, Math.cos(h) * L / 2);
    c.strokeStyle = '#fff'; c.lineWidth = 3; c.beginPath(); c.moveTo(...a); c.lineTo(...b); c.stroke();
    // approach centreline extensions
    c.strokeStyle = 'rgba(255,255,255,0.35)'; c.lineWidth = 1; c.setLineDash([4, 4]); c.beginPath();
    const ext = 20000;
    c.moveTo(...a); c.lineTo(...toPx(-Math.sin(h) * (L / 2 + ext), -Math.cos(h) * (L / 2 + ext)));
    c.moveTo(...b); c.lineTo(...toPx(Math.sin(h) * (L / 2 + ext), Math.cos(h) * (L / 2 + ext)));
    c.stroke(); c.setLineDash([]);
    // planned trajectory, HAC, approach
    if (plan && plan.prev) {
      // approach abandoned by a HAC switch (grey, dashed)
      const pv = plan.prev; c.strokeStyle = 'rgba(190,190,190,0.55)'; c.lineWidth = 1.5; c.setLineDash([5, 4]);
      if (pv.track && pv.track.length > 1) { c.beginPath(); pv.track.forEach((p, i) => { const q = toPx(p[0], p[1]); i ? c.lineTo(...q) : c.moveTo(...q); }); c.stroke(); }
      if (pv.hac) { const [hx, hy] = toPx(pv.hac.center[0], pv.hac.center[1]); c.beginPath(); c.arc(hx, hy, pv.hac.radius * s, 0, Math.PI * 2); c.stroke(); }
      if (pv.approach && pv.approach.length > 1) { c.beginPath(); pv.approach.forEach((p, i) => { const q = toPx(p[0], p[1]); i ? c.lineTo(...q) : c.moveTo(...q); }); c.stroke(); }
      c.setLineDash([]);
    }
    if (plan && plan.pts && plan.pts.length > 1) {
      c.strokeStyle = plan.fallback ? 'rgba(255,190,90,0.9)' : 'rgba(110,220,255,0.95)'; c.lineWidth = 2; c.setLineDash([]);
      c.beginPath(); plan.pts.forEach((p, i) => { const q = toPx(p[0], p[1]); i ? c.lineTo(...q) : c.moveTo(...q); }); c.stroke();
      if (plan.hac) { const [hx, hy] = toPx(plan.hac.center[0], plan.hac.center[1]); c.strokeStyle = 'rgba(255,120,240,0.8)'; c.setLineDash([3, 3]); c.beginPath(); c.arc(hx, hy, plan.hac.radius * s, 0, Math.PI * 2); c.stroke(); c.setLineDash([]); }
      if (plan.approach) { c.strokeStyle = 'rgba(255,190,80,0.95)'; c.lineWidth = 2; c.beginPath(); plan.approach.forEach((p, i) => { const q = toPx(p[0], p[1]); i ? c.lineTo(...q) : c.moveTo(...q); }); c.stroke(); }
      if (plan.ali) { const [ax, ay] = toPx(plan.ali[0], plan.ali[1]); c.fillStyle = '#ffcf6a'; c.fillRect(ax - 3, ay - 3, 6, 6); }
    }
    if (plan && plan.mpc && plan.mpc.length > 1) {
      c.strokeStyle = 'rgba(120,255,150,0.95)'; c.lineWidth = 2.5; c.beginPath();
      plan.mpc.forEach((p, i) => { const q = toPx(p[0], p[1]); i ? c.lineTo(...q) : c.moveTo(...q); }); c.stroke();
    }
    // trail
    if (this.trail.length > 1) {
      c.strokeStyle = 'rgba(255,190,90,0.9)'; c.lineWidth = 1.6; c.beginPath();
      this.trail.forEach((p, i) => { const q = toPx(p[0], p[1]); i ? c.lineTo(...q) : c.moveTo(...q); });
      c.lineTo(...toPx(pos[0], pos[1]));
      c.stroke();
    }
  }

  /** The small map of the game mode as a radar scope: round, track up, the vehicle in the middle.  The ground
   *  picture (satellite imagery where the site has it) is laid translucent over the frosted glass of the panel and
   *  fades out toward the rim; over it range rings, a sweep, precipitation echoes (opts.rain(e, n) -> 0..1) and
   *  the targets (opts.marks: [{ e, n, name, next }]) - one beyond the range is pinned on the rim in its direction. */
  _drawRadar(c, W, H, kpx, pos, track, rwy, plan, opts) {
    const T = this.terrain, cx = W / 2, cy = H / 2, RP = Math.min(W, H) / 2 - 1, rot = -track * D2R;
    const marks = opts.marks || [], tgt = marks.find((m) => m.next) || marks[0] || { e: 0, n: 0 };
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
    const [x0, y0] = toPx(-T.extent / 2, T.extent / 2);
    o.drawImage(this.mapImg, x0, y0, T.extent * s, T.extent * s);
    if (this.sat) for (const lv of this.sat.levels) { const [lx, ly] = toPx(lv.e - lv.half, lv.n + lv.half); o.drawImage(lv.canvas, lx, ly, 2 * lv.half * s, 2 * lv.half * s); }
    o.restore();
    const fade = o.createRadialGradient(cx, cy, RP * 0.55, cx, cy, RP);
    fade.addColorStop(0, 'rgba(0,0,0,1)'); fade.addColorStop(0.75, 'rgba(0,0,0,0.8)'); fade.addColorStop(1, 'rgba(0,0,0,0.25)');
    o.globalCompositeOperation = 'destination-in'; o.fillStyle = fade; o.beginPath(); o.arc(cx, cy, RP, 0, 2 * Math.PI); o.fill();
    c.save(); c.globalAlpha = 0.7; c.drawImage(this._rcv, 0, 0, W, H); c.restore();
    // ---- inside the scope, in the ground's frame: precipitation echoes, runway, plan, trail
    c.save(); c.beginPath(); c.arc(cx, cy, RP, 0, 2 * Math.PI); c.clip();
    c.translate(cx, cy); c.rotate(rot);
    if (opts.rain) {
      const now = performance.now(), E = this._echo;
      if (!E || now - E.t > 700 || Math.abs(E.half - R * 1.25) > R * 0.2 || Math.hypot(E.e - pos[0], E.n - pos[1]) > R * 0.2) this._echo = this._rainEchoes(opts.rain, pos, R * 1.25, now, E && E.cv);
      const e = this._echo;
      if (e.any) { const [ex, ey] = toPx(e.e - e.half, e.n + e.half); c.globalAlpha = 0.7; c.imageSmoothingEnabled = true; c.drawImage(e.cv, ex, ey, 2 * e.half * s, 2 * e.half * s); c.globalAlpha = 1; }
    }
    if (opts.reach) this._drawReach(c, toPx, pos, track, opts.reach);
    this._mapOverlays(c, toPx, s, rwy, plan, pos);
    c.restore();
    // ---- the scope itself (screen frame): rings, compass rim, sweep
    c.save();
    const step = [500, 1000, 2000, 5000, 10000, 20000, 50000, 100000].find((d) => R / d <= 3.4) || 100000;
    c.font = '9px "JetBrains Mono", Consolas, monospace'; c.textAlign = 'left'; c.textBaseline = 'middle';
    c.strokeStyle = 'rgba(255,255,255,0.2)'; c.lineWidth = 1;
    for (let d = step; d < R * 0.97; d += step) {
      c.beginPath(); c.arc(cx, cy, d * s, 0, 2 * Math.PI); c.stroke();
      c.fillStyle = 'rgba(255,255,255,0.62)'; c.fillText(`${d / 1000}`, cx + d * s * 0.7071 + 2, cy - d * s * 0.7071 - 2);
    }
    c.strokeStyle = 'rgba(255,255,255,0.12)'; c.beginPath(); c.moveTo(cx, cy - RP); c.lineTo(cx, cy + RP); c.moveTo(cx - RP, cy); c.lineTo(cx + RP, cy); c.stroke();
    // sweep: a soft wedge behind the turning line
    const ang = (performance.now() / 1000 * (2 * Math.PI / 4.5)) % (2 * Math.PI);
    if (c.createConicGradient) {
      const g = c.createConicGradient(ang, cx, cy);
      g.addColorStop(0, 'rgba(140,255,190,0)'); g.addColorStop(0.8, 'rgba(140,255,190,0)'); g.addColorStop(1, 'rgba(140,255,190,0.13)');
      c.fillStyle = g; c.beginPath(); c.arc(cx, cy, RP, 0, 2 * Math.PI); c.fill();
    }
    c.strokeStyle = 'rgba(160,255,200,0.5)'; c.lineWidth = 1; c.beginPath(); c.moveTo(cx, cy); c.lineTo(cx + Math.cos(ang) * RP, cy + Math.sin(ang) * RP); c.stroke();
    // compass rim: a tick every 30 deg, the cardinal letters, north in amber
    c.textAlign = 'center'; c.font = '600 10px "Segoe UI", sans-serif';
    for (let d = 0; d < 360; d += 30) {
      const a = d * D2R + rot - Math.PI / 2, co = Math.cos(a), si = Math.sin(a), card = d % 90 === 0;
      c.strokeStyle = 'rgba(255,255,255,0.5)'; c.lineWidth = 1; c.beginPath(); c.moveTo(cx + co * RP, cy + si * RP); c.lineTo(cx + co * (RP - (card ? 7 : 4)), cy + si * (RP - (card ? 7 : 4))); c.stroke();
      if (card) { c.fillStyle = d === 0 ? '#ffb547' : 'rgba(255,255,255,0.8)'; c.fillText('NESW'[d / 90], cx + co * (RP - 14), cy + si * (RP - 14)); }
    }
    c.strokeStyle = 'rgba(255,255,255,0.3)'; c.lineWidth = 1.5; c.beginPath(); c.arc(cx, cy, RP - 0.5, 0, 2 * Math.PI); c.stroke();
    // ---- targets
    const km = (d) => (d >= 9950 ? `${Math.round(d / 1000)} km` : d >= 1000 ? `${(d / 1000).toFixed(1)} km` : `${Math.round(d / 10) * 10} m`);
    c.font = '600 10.5px "Segoe UI", "PingFang SC", "Microsoft YaHei", sans-serif';
    for (const m of marks) {
      const col = m.next ? '#ff8fe6' : '#ffffff';
      let [x, y] = scr(m.e, m.n);
      const dx = x - cx, dy = y - cy, d = Math.hypot(dx, dy) || 1, far = d > RP * 0.86;
      if (far) { x = cx + dx / d * RP * 0.84; y = cy + dy / d * RP * 0.84; }
      c.strokeStyle = 'rgba(0,0,0,0.65)'; c.fillStyle = col; c.lineWidth = 2.5;
      c.beginPath();
      if (far) { const ux = dx / d, uy = dy / d; c.moveTo(x + ux * 8, y + uy * 8); c.lineTo(x - ux * 3 - uy * 5.5, y - uy * 3 + ux * 5.5); c.lineTo(x - ux * 3 + uy * 5.5, y - uy * 3 - ux * 5.5); c.closePath(); }
      else { c.moveTo(x, y - 6); c.lineTo(x + 6, y); c.lineTo(x, y + 6); c.lineTo(x - 6, y); c.closePath(); }
      c.stroke(); c.fill();
      if (m.next || !far) {
        const txt = far ? km(Math.hypot(m.e - pos[0], m.n - pos[1])) : m.name, left = x > cx + RP * 0.25;
        const tx = far ? x - dx / d * 12 : x + (left ? -10 : 10), ty = far ? y - dy / d * 12 : y;
        c.textAlign = far ? 'center' : left ? 'right' : 'left';
        c.lineWidth = 3; c.strokeStyle = 'rgba(0,0,0,0.7)'; c.strokeText(txt, tx, ty); c.fillStyle = col; c.fillText(txt, tx, ty);
      }
    }
    // the vehicle: always in the middle, nose up
    c.translate(cx, cy);
    c.fillStyle = '#ffd36a'; c.strokeStyle = 'rgba(0,0,0,0.8)'; c.lineWidth = 1;
    c.beginPath(); c.moveTo(0, -9); c.lineTo(6, 6); c.lineTo(0, 3); c.lineTo(-6, 6); c.closePath(); c.fill(); c.stroke();
    c.restore();
    // the distance to the target on the lower rim (with its name while it is only a pin on the rim)
    c.save();
    c.font = '600 10px "Segoe UI", "PingFang SC", "Microsoft YaHei", sans-serif'; c.textAlign = 'center'; c.textBaseline = 'middle';
    const foot = marks.length ? (dT * s > RP * 0.86 ? `${tgt.name} ${km(dT)}` : km(dT)) : `半径 ${Math.round(R / 1000)} km`;
    const fw = c.measureText(foot).width + 14;
    c.fillStyle = 'rgba(10,14,20,0.6)'; c.beginPath(); c.roundRect(cx - fw / 2, cy + RP * 0.62 - 8, fw, 16, 8); c.fill();
    c.fillStyle = marks.length && tgt.next ? '#ff8fe6' : 'rgba(255,255,255,0.9)'; c.fillText(foot, cx, cy + RP * 0.62 + 0.5);
    if (opts.reach) {
      const head = opts.reach.ok ? `滑翔 ${km(opts.reach.r)}` : `滑翔 ${km(opts.reach.r)} · 够不到跑道`, hw = c.measureText(head).width + 14;
      c.fillStyle = 'rgba(10,14,20,0.6)'; c.beginPath(); c.roundRect(cx - hw / 2, cy - RP * 0.62 - 8, hw, 16, 8); c.fill();
      c.fillStyle = opts.reach.ok ? 'rgba(150,232,255,0.95)' : '#ff9a7a'; c.fillText(head, cx, cy - RP * 0.62 + 0.5);
    }
    c.restore();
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
      px[o] = u < 0.55 ? 60 : 255; px[o + 1] = u < 0.85 ? 230 - (u < 0.55 ? 0 : 60) : 70; px[o + 2] = u < 0.55 ? 110 : 40; px[o + 3] = Math.round(40 + 110 * u);
    }
    g.putImageData(img, 0, 0);
    return { cv, e: pos[0], n: pos[1], half, t, any };
  }
}
