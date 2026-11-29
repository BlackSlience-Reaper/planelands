// Head-up display (conformal, orbiter style), flight data panel, control-surface
// diagram and the navigation map.
import * as THREE from 'three';
import { satelliteMap } from './satmap.js';
import { enuToThree } from '../core/frames.js';

const D2R = Math.PI / 180;
const _v = new THREE.Vector3(), _v2 = new THREE.Vector3(), _p = new THREE.Vector3();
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
  drawOrbiterHud(camera, s, clip, game = false) {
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
    const rw = s.rwNow || (this.world && this.world.runway);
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
    // (game mode: the windshield HUD carries the velocity vector, the director and the air data, large - drawDeckHud)
    if (game) { ctx.restore(); return; }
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

  // ------------------------------------------------------------------ conformal HUD
  drawHud(camera, state, visible, cockpit = false, clip = null) {
    const ctx = this.ctx, W = this.cv.width, H = this.cv.height, k = this.dpr || 1;
    ctx.clearRect(0, 0, W, H);
    if (cockpit) {
      const game = !!state?.game;
      this.drawOrbiterHud(camera, state, clip, game);
      if (state?.navMarks) this.drawNavMarks(camera, state.navMarks);
      if (game) this.drawDeckHud(camera, state);
      return;
    }
    if (state?.navMarks) this.drawNavMarks(camera, state.navMarks);
    if (!visible || !state) return;
    const proj = (dir) => {
      _p.copy(camera.position).addScaledVector(dir, 1000).project(camera);
      if (_p.z > 1) return null;
      return [(_p.x * 0.5 + 0.5) * W, (1 - (_p.y * 0.5 + 0.5)) * H];
    };
    const up = new THREE.Vector3(camera.position.x / 6371000, 1, camera.position.z / 6371000).normalize();
    const fwd = camera.getWorldDirection(new THREE.Vector3());
    const hdgV = Math.atan2(fwd.x, -fwd.z); // from north (three -Z) clockwise
    const col = 'rgba(120,255,160,0.95)';
    ctx.strokeStyle = col; ctx.fillStyle = col; ctx.lineWidth = 1.6 * k;
    ctx.shadowColor = 'rgba(60,255,120,0.8)'; ctx.shadowBlur = 6 * k;
    ctx.font = `${12 * k}px "JetBrains Mono", Consolas, monospace`;
    const dirFrom = (hdg, el) => _v.set(Math.sin(hdg) * Math.cos(el), Math.sin(el), -Math.cos(hdg) * Math.cos(el)).clone();
    // pitch ladder
    for (let p = -30; p <= 30; p += 5) {
      const el = p * D2R;
      const a = proj(dirFrom(hdgV - 4.5 * D2R, el)), b = proj(dirFrom(hdgV + 4.5 * D2R, el));
      if (!a || !b) continue;
      const mx = (a[0] + b[0]) / 2, my = (a[1] + b[1]) / 2;
      if (my < H * 0.12 || my > H * 0.88) continue;
      const dx = (b[0] - a[0]), dy = (b[1] - a[1]), L = Math.hypot(dx, dy), ux = dx / L, uy = dy / L;
      const gap = p === 0 ? 70 * k : 40 * k, len = p === 0 ? 260 * k : 70 * k;
      ctx.setLineDash(p < 0 ? [6 * k, 5 * k] : []);
      ctx.beginPath();
      ctx.moveTo(mx - ux * (gap + len), my - uy * (gap + len)); ctx.lineTo(mx - ux * gap, my - uy * gap);
      ctx.moveTo(mx + ux * gap, my + uy * gap); ctx.lineTo(mx + ux * (gap + len), my + uy * (gap + len));
      if (p !== 0) {
        const tick = p > 0 ? 8 * k : -8 * k;
        ctx.moveTo(mx - ux * (gap + len), my - uy * (gap + len)); ctx.lineTo(mx - ux * (gap + len) - uy * -tick, my - uy * (gap + len) + ux * -tick);
        ctx.moveTo(mx + ux * (gap + len), my + uy * (gap + len)); ctx.lineTo(mx + ux * (gap + len) - uy * -tick, my + uy * (gap + len) + ux * -tick);
      }
      ctx.stroke();
      ctx.setLineDash([]);
      if (p !== 0) { ctx.fillText(String(Math.abs(p)), mx + ux * (gap + len + 10 * k) - 6 * k, my + uy * (gap + len + 10 * k) + 4 * k); }
    }
    // flight path marker (inertial velocity direction)
    const v = state.vel3;
    let fpm = null;
    if (v && v.lengthSq() > 1) {
      const m = fpm = proj(v.clone().normalize());
      if (m) {
        ctx.beginPath(); ctx.arc(m[0], m[1], 7 * k, 0, Math.PI * 2);
        ctx.moveTo(m[0] - 7 * k, m[1]); ctx.lineTo(m[0] - 20 * k, m[1]);
        ctx.moveTo(m[0] + 7 * k, m[1]); ctx.lineTo(m[0] + 20 * k, m[1]);
        ctx.moveTo(m[0], m[1] - 7 * k); ctx.lineTo(m[0], m[1] - 15 * k);
        ctx.stroke();
      }
    }
    // guidance diamond.  Flown by hand in the game mode it is a director (state.fdCue, ui/flightsim.js fdCue):
    // it sits where the flight-path marker has to go - above it: pull, right of it: roll right - joined to it
    // by a dashed line, and turns green once the circle is inside.  Otherwise: the point of the plan ~8 s ahead
    const cue = state.fdCue && fpm ? state.fdCue : null;
    const gd = cue ? [fpm[0] + cue.x * 92 * k, fpm[1] - cue.y * 72 * k] : state.guideDir ? proj(state.guideDir) : null;
    if (gd) {
      const on = cue && Math.abs(cue.x) < 0.1 && Math.abs(cue.y) < 0.13, r = (cue ? 14 : 10) * k;
      ctx.save();
      if (!on) { ctx.strokeStyle = 'rgba(255,196,84,1)'; ctx.shadowColor = 'rgba(255,170,40,0.95)'; }
      if (cue) { ctx.lineWidth = 2.6 * k; ctx.shadowBlur = 10 * k; }
      ctx.beginPath(); ctx.moveTo(gd[0], gd[1] - r); ctx.lineTo(gd[0] + r, gd[1]); ctx.lineTo(gd[0], gd[1] + r); ctx.lineTo(gd[0] - r, gd[1]); ctx.closePath(); ctx.stroke();
      if (cue && !on) {
        const dx = gd[0] - fpm[0], dy = gd[1] - fpm[1], d = Math.hypot(dx, dy);
        if (d > 24 * k) {
          ctx.lineWidth = 1.2 * k; ctx.setLineDash([4 * k, 4 * k]);
          ctx.beginPath(); ctx.moveTo(fpm[0] + dx / d * 9 * k, fpm[1] + dy / d * 9 * k); ctx.lineTo(gd[0] - dx / d * r, gd[1] - dy / d * r); ctx.stroke();
        }
      }
      ctx.restore();
    }
    if (state.gnc) {
      ctx.fillText(`${state.gnc.phase || ''}${state.gnc.sub ? ' ' + state.gnc.sub : ''}`.toUpperCase(), W / 2 - 40 * k, H * 0.83);
    }
    // boresight
    ctx.beginPath(); ctx.moveTo(W / 2 - 10 * k, H / 2); ctx.lineTo(W / 2 - 3 * k, H / 2); ctx.moveTo(W / 2 + 3 * k, H / 2); ctx.lineTo(W / 2 + 10 * k, H / 2);
    ctx.moveTo(W / 2, H / 2 - 10 * k); ctx.lineTo(W / 2, H / 2 - 3 * k); ctx.stroke();
    // heading tape
    const hdg = ((hdgV / D2R) % 360 + 360) % 360;
    const tx = W / 2, ty = H * 0.1;
    ctx.beginPath();
    for (let d = -30; d <= 30; d += 5) {
      const hv = Math.round(hdg / 5) * 5 + d;
      const x = tx + (hv - hdg) * 6 * k;
      ctx.moveTo(x, ty); ctx.lineTo(x, ty + (hv % 10 === 0 ? 10 : 5) * k);
      if (hv % 10 === 0) ctx.fillText(String(((hv % 360) + 360) % 360).padStart(3, '0'), x - 10 * k, ty - 4 * k);
    }
    ctx.stroke();
    ctx.strokeRect(tx - 22 * k, ty + 14 * k, 44 * k, 18 * k);
    ctx.fillText(String(Math.round(hdg)).padStart(3, '0'), tx - 12 * k, ty + 28 * k);
    // airspeed / altitude boxes
    const a = state.air || {};
    ctx.font = `${15 * k}px "JetBrains Mono", Consolas, monospace`;
    ctx.strokeRect(W * 0.22 - 50 * k, H / 2 - 14 * k, 100 * k, 28 * k);
    ctx.fillText(`${fmt(a.keas)} KEAS`, W * 0.22 - 44 * k, H / 2 + 6 * k);
    ctx.strokeRect(W * 0.78 - 60 * k, H / 2 - 14 * k, 120 * k, 28 * k);
    const alt = a.agl ?? a.alt;
    ctx.fillText(alt > 3048 ? `${fmt((a.alt || 0) / 0.3048 / 1000, 1)}K FT` : `${fmt(alt / 0.3048)} FT`, W * 0.78 - 52 * k, H / 2 + 6 * k);
    ctx.font = `${12 * k}px "JetBrains Mono", Consolas, monospace`;
    ctx.fillText(`M ${fmt(a.mach, 2)}`, W * 0.22 - 44 * k, H / 2 + 34 * k);
    ctx.fillText(`α ${fmt(a.alpha, 1)}°`, W * 0.22 - 44 * k, H / 2 + 52 * k);
    ctx.fillText(`G ${fmt(a.nz, 2)}`, W * 0.22 - 44 * k, H / 2 + 70 * k);
    ctx.fillText(`VS ${fmt((a.vs || 0) * 196.85)} FPM`, W * 0.78 - 52 * k, H / 2 + 34 * k);
    ctx.fillText(`γ ${fmt(a.gamma, 1)}°`, W * 0.78 - 52 * k, H / 2 + 52 * k);
    if (state.gear && state.gear.pos > 0.95) ctx.fillText('GEAR DN', W / 2 - 28 * k, H * 0.86);
    if (state.surf && state.surf.speedbrake > 1) ctx.fillText(`SB ${fmt(state.surf.speedbrake)}%`.replace('%', '°'), W / 2 - 28 * k, H * 0.89);
    ctx.shadowBlur = 0;
  }

  // ------------------------------------------------------------------ windshield HUD (game mode, flight deck)
  /** Large flight data on the windshield for flying from the flight deck in the game mode, readable without the
   *  flight panel: speed with gear and speedbrake on the left, height, vertical speed, distance to the runway and
   *  heading on the right, both beside the middle of the view; the active warnings and the "what next" line (and
   *  a fresh tower message) along the top; the flight-path circle and the director diamond in the view itself,
   *  unclipped.  The middle (runway, guidance) and the top-right corner (the situation card of ui/flightsim.js,
   *  #fs-why) stay free.  s.deck: flightsim.deck ({ cue, warn[], atc[] }); s.lip: screen point of the glareshield
   *  lip (world/cockpit.js lipPoint), where the outside view ends. */
  drawDeckHud(camera, s) {
    const ctx = this.ctx, W = this.cv.width, H = this.cv.height, k = this.dpr || 1;
    if (!s) return;
    const u = k * Math.min(1.3, Math.max(0.74, H / k / 900));          // layout unit: CSS px, grows with the window
    const a = s.air || {}, deck = s.deck || {}, gear = s.gear || {}, g = s.gnc || {}, w = s.warn || {};
    const onGnd = !!gear.wow?.some(Boolean);
    const now = performance.now();
    // ---- flight-path marker and the director (as the outside HUD, a size up: it is the thing flown)
    const proj = (dir) => {
      _p.copy(camera.position).addScaledVector(dir, 1000).project(camera);
      if (_p.z > 1) return null;
      return [(_p.x * 0.5 + 0.5) * W, (1 - (_p.y * 0.5 + 0.5)) * H];
    };
    const GRN = 'rgba(130,255,165,0.97)', AMB = 'rgba(255,196,84,1)';
    ctx.save();
    ctx.lineCap = 'round'; ctx.lineJoin = 'round'; ctx.setLineDash([]);
    const fpm = s.vel3 && s.vel3.lengthSq() > 1 && !onGnd ? proj(_v.copy(s.vel3).normalize()) : null;
    if (fpm) {
      const r = 8.5 * u;
      ctx.strokeStyle = GRN; ctx.lineWidth = 2.2 * u; ctx.shadowColor = 'rgba(0,40,10,0.9)'; ctx.shadowBlur = 4 * u;
      ctx.beginPath(); ctx.arc(fpm[0], fpm[1], r, 0, Math.PI * 2);
      ctx.moveTo(fpm[0] - r, fpm[1]); ctx.lineTo(fpm[0] - 25 * u, fpm[1]);
      ctx.moveTo(fpm[0] + r, fpm[1]); ctx.lineTo(fpm[0] + 25 * u, fpm[1]);
      ctx.moveTo(fpm[0], fpm[1] - r); ctx.lineTo(fpm[0], fpm[1] - 17 * u);
      ctx.stroke();
      const cue = s.fdCue;
      if (cue) {
        const gd = [fpm[0] + cue.x * 100 * u, fpm[1] - cue.y * 78 * u], on = Math.abs(cue.x) < 0.1 && Math.abs(cue.y) < 0.13, rd = 16 * u;
        ctx.strokeStyle = on ? GRN : AMB; ctx.lineWidth = 2.8 * u;
        ctx.beginPath(); ctx.moveTo(gd[0], gd[1] - rd); ctx.lineTo(gd[0] + rd, gd[1]); ctx.lineTo(gd[0], gd[1] + rd); ctx.lineTo(gd[0] - rd, gd[1]); ctx.closePath(); ctx.stroke();
        const dx = gd[0] - fpm[0], dy = gd[1] - fpm[1], d = Math.hypot(dx, dy);
        if (!on && d > 28 * u) {
          ctx.lineWidth = 1.4 * u; ctx.setLineDash([4 * u, 4 * u]);
          ctx.beginPath(); ctx.moveTo(fpm[0] + dx / d * 11 * u, fpm[1] + dy / d * 11 * u); ctx.lineTo(gd[0] - dx / d * rd, gd[1] - dy / d * rd); ctx.stroke();
          ctx.setLineDash([]);
        }
      }
    }
    ctx.shadowBlur = 0;
    // the data panels belong to the forward view: looking out of a side window or down at the panel they fade out
    if (s.bodyQuat) {
      const ang = Math.acos(THREE.MathUtils.clamp(camera.getWorldDirection(_v).dot(_v2.set(1, 0, 0).applyQuaternion(s.bodyQuat)), -1, 1)) / D2R;
      ctx.globalAlpha = 1 - THREE.MathUtils.smoothstep(ang, 26, 40);
      if (ctx.globalAlpha < 0.02) { ctx.restore(); return; }
    }

    // ---- values: sampled and held at 5 Hz (readable, not flickering with the turbulence)
    const Hd = this._deckH || (this._deckH = { t: -1e9 });
    if (now - Hd.t > 200) {
      Hd.t = now;
      const dt = s.rwy?.dist_thr || {}, dv = Object.values(dt).filter(isFinite);
      Hd.keas = s.inc?.airdata_bad ? NaN : a.keas;
      Hd.gsKt = isFinite(a.gs) ? a.gs * 1.943844 : NaN;
      Hd.mach = a.mach;
      Hd.h = a.agl_gear ?? a.agl;
      Hd.vs = a.vs;
      Hd.thr = dt[g.rwy] ?? (dv.length ? Math.min(...dv) : (s.pos ? Math.hypot(s.pos[0], s.pos[1]) : NaN));
      Hd.hdg = a.psi ?? a.track; Hd.trk = a.track;
    }
    const warn = Array.isArray(deck.warn) ? deck.warn : [];
    const lvlOf = (id) => warn.find((x) => x.id === id)?.level || 0;
    const COL = { txt: 'rgba(150,255,180,1)', lab: 'rgba(175,235,195,0.82)', amb: '#ffc24a', red: '#ff5a4a', wht: '#f2f6f8', cyan: '#7fe3ff' };
    const CJK = '"Microsoft YaHei", "PingFang SC", "Noto Sans SC", "Segoe UI", sans-serif';
    const NUM = '"Bahnschrift", "DIN Alternate", "Segoe UI", "Microsoft YaHei", sans-serif';
    const font = (px, wt = 600, f = CJK) => { ctx.font = `${wt} ${px.toFixed(1)}px ${f}`; };
    const text = (str, x, y, col, align = 'left') => { ctx.textAlign = align; ctx.fillStyle = col; ctx.fillText(str, x, y); };
    const panel = (x, y, bw, bh, edge = 'rgba(140,255,175,0.30)') => {
      ctx.fillStyle = 'rgba(3,10,8,0.50)'; ctx.beginPath(); ctx.roundRect(x, y, bw, bh, 7 * u); ctx.fill();
      ctx.strokeStyle = edge; ctx.lineWidth = 1 * u; ctx.stroke();
    };
    ctx.textBaseline = 'alphabetic';
    // where the outside view ends (glareshield) and the card in the top-right corner (CSS px from the DOM layout)
    // (low-passed: the panels should not shake with the pilot's head; they follow a look up or down)
    const lip0 = Math.min(H * 0.9, Math.max(H * 0.42, s.lip ? s.lip[1] : H * 0.62));
    const ldt = Math.min(0.2, (now - (this._lipT ?? now)) / 1000); this._lipT = now;
    this._lipY = !isFinite(this._lipY) || Math.abs(lip0 - this._lipY) > H * 0.3 ? lip0 : this._lipY + (lip0 - this._lipY) * (1 - Math.exp(-ldt / 0.35));
    const lipY = this._lipY;
    // (the card's own box, read a few times a second; until it shows: the corner it is given, 340 x ~190 px)
    if (!this._cardT || now - this._cardT > 250) {
      this._cardT = now;
      const r = document.getElementById('fs-why')?.getBoundingClientRect();
      this._card = r && r.width > 0 && r.height > 0 ? [r.left, r.bottom] : null;
    }
    const cardL = this._card ? (this._card[0] - 12) * k : W - 364 * k, cardB = this._card ? (this._card[1] + 12) * k : 214 * k;
    const yc = Math.max(170 * u, Math.min(lipY - 120 * u, lipY * 0.58));
    const off = Math.max(0.155 * W, 205 * u);

    // ---- left: speed, then gear / speedbrake chips
    {
      const bw = 196 * u, bh = 116 * u, x0 = W / 2 - off - bw, y0 = yc - bh / 2;
      const bad = w.valid && (w.overspeed || w.stall), low = lvlOf('slow');
      panel(x0, y0, bw, bh, bad ? 'rgba(255,90,74,0.8)' : 'rgba(140,255,175,0.30)');
      font(15 * u, 600); text('速度', x0 + 13 * u, y0 + 23 * u, COL.lab);
      font(12.5 * u, 500); text('KEAS · kt', x0 + bw - 13 * u, y0 + 23 * u, COL.lab, 'right');
      font(50 * u, 700, NUM);
      text(isFinite(Hd.keas) ? String(Math.round(Hd.keas)) : s.inc?.airdata_bad ? '- - -' : '—', x0 + bw - 13 * u, y0 + 76 * u, bad ? COL.red : low ? COL.amb : COL.txt, 'right');
      font(14.5 * u, 500);
      const pw = s.pw, sub = pw && pw.eng && !pw.glide
        ? `推力 ${Math.round(pw.eng.n.reduce((t, v) => t + v, 0) / pw.eng.n.length)}% · 燃油 ${(pw.fuel / 1000).toFixed(1)} t`
        : `地速 ${isFinite(Hd.gsKt) ? Math.round(Hd.gsKt) : '—'}${isFinite(Hd.mach) && Hd.mach > 0.5 ? ` · M ${Hd.mach.toFixed(2)}` : ''}`;
      text(sub, x0 + 13 * u, y0 + bh - 14 * u, COL.lab);
      // chips: gear (what matters most on the way down), speedbrake; on the ground the chute and the brakes
      const chips = [];
      const gp = gear.pos ?? 0, gf = s.inc?.gear_fault;
      // (up while the director asks for it: amber; with the TOO LOW warning: red)
      if (!onGnd) chips.push(gf ? ['起落架 卡住', COL.red] : gp > 0.98 ? ['起落架 放下', COL.txt] : gp > 0.02 ? ['起落架 放下中', COL.amb]
        : ['起落架 收起', lvlOf('gear') ? COL.red : s.fd?.gear && !gear.down_cmd ? COL.amb : COL.wht]);
      const sb = isFinite(s.surf?.speedbrake) ? Math.round(s.surf.speedbrake / 98.6 * 100) : null;
      if (sb !== null) chips.push([`减速板 ${sb}%`, sb > 5 ? COL.amb : COL.wht]);
      if (onGnd) {
        chips.push([s.chute_jettisoned ? '减速伞 已抛' : (s.chute || 0) > 0.01 ? '减速伞 展开' : '减速伞 收', (s.chute || 0) > 0.01 ? COL.txt : COL.wht]);
        chips.push([(s.brakes || 0) > 0.05 ? '刹车 ●' : '刹车', (s.brakes || 0) > 0.05 ? COL.txt : COL.wht]);
      }
      font(15 * u, 600);
      let cy = y0 + bh + 8 * u;
      const ch = 27 * u;
      // two per row, right-aligned under the box
      for (let i = 0; i < chips.length; i += 2) {
        let x = x0 + bw;
        for (const [t, c] of chips.slice(i, i + 2).reverse()) {
          const tw = ctx.measureText(t).width + 20 * u;
          x -= tw;
          ctx.fillStyle = 'rgba(3,10,8,0.55)'; ctx.beginPath(); ctx.roundRect(x, cy, tw, ch, ch / 2); ctx.fill();
          const a0 = ctx.globalAlpha;
          ctx.strokeStyle = c; ctx.globalAlpha = a0 * 0.55; ctx.lineWidth = 1 * u; ctx.stroke(); ctx.globalAlpha = a0;
          text(t, x + tw / 2, cy + ch / 2 + 5.5 * u, c, 'center');
          x -= 6 * u;
        }
        cy += ch + 6 * u;
      }
    }

    // ---- right: height, vertical speed, distance to the runway, heading
    {
      const bw = 214 * u, bh = 168 * u;
      let x0 = W / 2 + off, y0 = yc - 116 * u / 2;
      // clear of the situation card: under it if there is room above the glareshield, else further in
      if (x0 + bw > cardL && y0 < cardB) {
        if (cardB + bh + 40 * u < lipY) y0 = cardB; else x0 = Math.max(W / 2 + 70 * u, cardL - bw - 8 * u);
      }
      panel(x0, y0, bw, bh, lvlOf('pullup') || lvlOf('sink') ? (lvlOf('pullup') ? 'rgba(255,90,74,0.8)' : 'rgba(255,194,74,0.7)') : 'rgba(140,255,175,0.30)');
      font(15 * u, 600); text('高度', x0 + 13 * u, y0 + 23 * u, COL.lab);
      font(12.5 * u, 500); text('离地 · m', x0 + bw - 13 * u, y0 + 23 * u, COL.lab, 'right');
      font(50 * u, 700, NUM);
      const h = Hd.h;
      text(isFinite(h) ? (h < 100 ? Math.max(h, 0).toFixed(h < 10 ? 1 : 0) : String(Math.round(h / (h > 3000 ? 10 : 1)) * (h > 3000 ? 10 : 1))) : '—', x0 + bw - 13 * u, y0 + 76 * u, COL.txt, 'right');
      // vertical speed: arrow and m/s, amber / red with the sink-rate warnings
      const vs = Hd.vs, sink = lvlOf('pullup') ? COL.red : lvlOf('sink') ? COL.amb : COL.txt;
      font(15 * u, 600); text('升降', x0 + 13 * u, y0 + 108 * u, COL.lab);
      font(28 * u, 700, NUM);
      const vsT = isFinite(vs) ? `${vs > 0.05 ? '▲' : vs < -0.05 ? '▼' : ''} ${Math.abs(vs) < 10 ? Math.abs(vs).toFixed(1) : Math.round(Math.abs(vs))}` : '—';
      text(vsT, x0 + bw - 50 * u, y0 + 110 * u, sink, 'right');
      font(12.5 * u, 500); text('m/s', x0 + bw - 13 * u, y0 + 110 * u, COL.lab, 'right');
      // distance to the threshold of the runway in use
      ctx.strokeStyle = 'rgba(140,255,175,0.22)'; ctx.lineWidth = 1 * u;
      ctx.beginPath(); ctx.moveTo(x0 + 10 * u, y0 + 122 * u); ctx.lineTo(x0 + bw - 10 * u, y0 + 122 * u); ctx.stroke();
      font(15 * u, 600); text(g.rwy ? `跑道 ${g.rwy}` : '跑道', x0 + 13 * u, y0 + 150 * u, COL.lab);
      font(26 * u, 700, NUM);
      const d = Hd.thr;
      text(isFinite(d) ? (d < 9950 ? (d / 1000).toFixed(1) : String(Math.round(d / 1000))) : '—', x0 + bw - 42 * u, y0 + 152 * u, COL.wht, 'right');
      font(12.5 * u, 500); text('km', x0 + bw - 13 * u, y0 + 152 * u, COL.lab, 'right');
      // heading / track under the box
      if (isFinite(Hd.hdg)) {
        const p3 = (v) => String(Math.round(((v % 360) + 360) % 360) % 360).padStart(3, '0');
        font(15 * u, 600);
        const t = `航向 ${p3(Hd.hdg)}°${isFinite(Hd.trk) && Math.abs(((Hd.trk - Hd.hdg + 540) % 360) - 180) > 2 ? `  航迹 ${p3(Hd.trk)}°` : ''}`;
        const tw = ctx.measureText(t).width + 20 * u, ch = 27 * u, cy = y0 + bh + 8 * u;
        ctx.fillStyle = 'rgba(3,10,8,0.55)'; ctx.beginPath(); ctx.roundRect(x0, cy, tw, ch, ch / 2); ctx.fill();
        text(t, x0 + 10 * u, cy + ch / 2 + 5.5 * u, COL.wht);
      }
    }

    // ---- top: warnings, then the "what next" line, then a fresh tower message
    {
      const xMin = 14 * u, xMax = cardL - 10 * k;
      let y = 14 * u;
      // fit one line of text into [xMin, xMax] around the middle: smaller font, then two lines
      const lines = (str, px, maxW) => {
        font(px, 700);
        if (ctx.measureText(str).width <= maxW) return [[str], px];
        const px2 = Math.max(px * 0.82, 13 * u);
        font(px2, 700);
        if (ctx.measureText(str).width <= maxW) return [[str], px2];
        // two lines, split at a separator near the middle (or anywhere)
        const cut = [' · ', '，', '：', ' — ', ' '].map((sep) => {
          let best = -1;
          for (let i = str.indexOf(sep); i >= 0; i = str.indexOf(sep, i + 1)) if (best < 0 || Math.abs(i - str.length / 2) < Math.abs(best - str.length / 2)) best = i;
          return best >= 0 ? [best, sep.length] : null;
        }).find(Boolean);
        const i = cut ? cut[0] : Math.ceil(str.length / 2);
        return [[str.slice(0, i), str.slice(i + (cut ? cut[1] : 0))], px2];
      };
      const banner = (str, px, col, back, edge) => {
        const maxW = xMax - xMin - 28 * u;
        const [ls, fp] = lines(str, px, maxW);
        font(fp, 700);
        const tw = Math.min(maxW, Math.max(...ls.map((l) => ctx.measureText(l).width))) + 28 * u;
        const lh = fp * 1.32, bh = ls.length * lh + 12 * u;
        const cx = Math.max(xMin + tw / 2, Math.min(W / 2, xMax - tw / 2));
        ctx.fillStyle = back; ctx.beginPath(); ctx.roundRect(cx - tw / 2, y, tw, bh, 8 * u); ctx.fill();
        if (edge) { ctx.strokeStyle = edge; ctx.lineWidth = 2 * u; ctx.stroke(); }
        ls.forEach((l, i) => text(l, cx, y + 6 * u + lh * (i + 0.78), col, 'center'));
        y += bh + 7 * u;
      };
      const flash = Math.floor(now / 450) % 2 === 0;
      for (const x of warn.slice(0, 2)) {
        const red = x.level >= 2;
        banner(`${x.text}${x.zh ? `  ${x.zh}` : ''}`, 23 * u, red ? '#fff' : '#1a1204', red ? 'rgba(200,30,22,0.82)' : 'rgba(255,190,60,0.88)',
          red && flash ? 'rgba(255,230,220,0.95)' : null);
      }
      if (warn.length > 2) { font(14 * u, 600); text(`还有 ${warn.length - 2} 条告警`, W / 2, y + 12 * u, COL.amb, 'center'); y += 22 * u; }
      const cue = typeof deck.cue === 'string' ? deck.cue.trim() : '';
      if (cue) banner(cue, 22 * u, COL.wht, 'rgba(3,10,8,0.58)', 'rgba(140,255,175,0.45)');
      // tower: the newest message, for 12 s after it arrives
      const atc = Array.isArray(deck.atc) && deck.atc.length ? deck.atc[deck.atc.length - 1] : null;
      const atcKey = atc ? `${atc.t}|${atc.text}` : '';
      if (atcKey !== this._atcKey) { this._atcKey = atcKey; this._atcT = now; }
      if (atc && now - this._atcT < 12000) banner(`塔台：${atc.text}`, 17 * u, COL.cyan, 'rgba(3,10,14,0.55)', null);
    }
    ctx.restore();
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
