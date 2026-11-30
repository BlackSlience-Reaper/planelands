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
//
// Everything here is outside the 6-DOF simulation: the cruise is the simulator's own calculation, only shown.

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
    + `<span><b>跨洋巡航</b>：${fmtKm(cr.dist)} km，在 ${p.alt} m、${p.keas} kt（真空速约 ${Math.round(p.tas / 0.514444)} kt）巡航约 ${fmtH(cr.time)}，时间压缩到半分钟左右，随时可以跳过。`
    + `油箱只有 ${(p.cap / 1000).toFixed(1)} t、巡航每小时要烧约 20 t，所以沿途由加油机接力：空中加油 <b>${p.n_refuel} 次</b>，全程耗油约 ${Math.round(p.burn / 1000)} t。</span>`
    + `<span><b>进场着陆</b>：在${p.to_zh}地图边上、离跑道 90 km 处接回操纵，飞到入口点、关车滑翔着陆，约 ${Math.round(p.leg2 / 60)} 分钟。</span>`
    + (away ? `<span class="dim">开始后先切换到出发地${siteName(p.from)}（重新载入场景），再从那里起飞。</span>` : '')
    + `<span class="dim">${p.desc_zh || ''}</span>`;
}

// ---------------------------------------------------------------------- the crossing
/** what the crossing needs to carry over the page reload */
function load() { try { return JSON.parse(sessionStorage.getItem(KEY) || 'null'); } catch { return null; } }
function save(s) { try { sessionStorage.setItem(KEY, JSON.stringify(s)); } catch { /* private mode */ } }
export function clearCrossing() { sessionStorage.removeItem(KEY); }
export function crossingPending() { return !!load(); }

class CrossingScreen {
  constructor(s, onAbort) {
    this.s = s; this.onAbort = onAbort;
    this.ready = false; this.done = null; this._shown = 0;
    const el = this.el = document.createElement('div');
    el.id = 'lh-cross';
    el.innerHTML = `<div class="lh-box glass">
      <div class="lh-head"><span class="lh-tag">跨洋巡航</span><h2>${s.name}</h2><span class="lh-x dim"></span></div>
      <div class="lh-body"><canvas class="lh-map"></canvas>
        <div class="lh-side">
          <dl class="lh-read">
            <div><dt>已飞</dt><dd data-r="dist"></dd></div>
            <div><dt>巡航时间</dt><dd data-r="time"></dd></div>
            <div><dt>高度 · 速度</dt><dd data-r="alt"></dd></div>
            <div><dt>空中加油</dt><dd data-r="ref"></dd></div>
          </dl>
          <div class="lh-fuel"><span>燃油</span><div class="fs-gauge"><i></i></div><b data-r="fuel"></b></div>
          <div class="lh-event" data-r="event"></div>
          <p class="lh-note dim">起飞和爬升你已经飞完了。几个小时的平飞在这里按时间压缩走完，加油机沿途接力加油；到了${s.to_zh}地图边上再把飞机交还给你。</p>
          <div class="lh-status" data-r="status"></div>
          <div class="lh-go"><button class="lh-abort" data-a="abort">放弃这次航程</button><button class="accent" data-a="skip">跳过巡航 <kbd>Space</kbd></button></div>
        </div></div></div>`;
    document.body.appendChild(el);
    this.r = Object.fromEntries([...el.querySelectorAll('[data-r]')].map((e) => [e.dataset.r, e]));
    this.bar = el.querySelector('.lh-fuel i');
    this.cv = el.querySelector('.lh-map');
    el.addEventListener('click', (e) => {
      const a = e.target.closest('button')?.dataset.a;
      if (a === 'skip') this.skip();
      else if (a === 'abort') this.abort();
    });
    this._key = (e) => {
      if (e.code === 'Space' || e.code === 'Enter' || e.code === 'NumpadEnter') { e.preventDefault(); e.stopImmediatePropagation(); this.skip(); }
      else if (e.code === 'Escape') { e.preventDefault(); e.stopImmediatePropagation(); }
    };
    addEventListener('keydown', this._key, true);
    const cr = s.cruise;
    this.view = fitView(arc(s.from_ll, s.to_ll, 24), 1);
    this.path = arc(s.from_ll, s.to_ll, 120);
    // the cruise in its own frame: the exit point to the entry point
    this.cpath = arc(cr.exit, cr.entry, 120);
    this._size();
    addEventListener('resize', this._rs = () => this._size());
    landMask().then((m) => { this.mask = m; this._img = null; });
    this._raf = requestAnimationFrame(this._loop = () => { this.tick(); this._raf = requestAnimationFrame(this._loop); });
  }
  _size() {
    const r = this.cv.getBoundingClientRect(), dpr = Math.min(devicePixelRatio || 1, 2), S = Math.max(160, Math.round(Math.min(r.width, r.height || r.width)));
    this.S = S; this.k = dpr;
    this.cv.width = this.cv.height = S * dpr;
    const v = fitView(arc(this.s.from_ll, this.s.to_ll, 24), S * dpr);
    this.view = v; this._img = null;
  }
  /** fraction of the crossing shown so far (wall clock since leg 1 ended, or skipped) */
  frac() { return this.s.skip ? 1 : clamp((Date.now() - this.s.t0) / 1000 / this.s.wall, 0, 1); }
  skip() { if (!this.s.skip) { this.s.skip = true; save(this.s); } this._finish(); }
  abort() {
    clearCrossing();
    this.close();
    this.onAbort?.();
  }
  setReady(fn) { this.ready = true; this.done = fn; this._finish(); }
  setStatus(t, bad = false) { this._status = t; this._bad = bad; }
  _finish() { if (this.ready && this.frac() >= 1 && this.done) { const f = this.done; this.done = null; this.close(); f(this.s); } }
  close() {
    cancelAnimationFrame(this._raf); removeEventListener('keydown', this._key, true); removeEventListener('resize', this._rs);
    this.el.remove();
  }
  /** jet fuel at fraction f: the average burn and the refuellings up to there */
  fuel(f) {
    const cr = this.s.cruise, rate = cr.burn / Math.max(cr.time, 1);
    let fuel = cr.fuel_in - rate * cr.time * f, n = 0;
    for (const r of cr.refuels) if (r.f <= f) { fuel += r.took; n++; }
    return { fuel: clamp(fuel, 0, this.s.cap), n };
  }
  tick() {
    const s = this.s, cr = s.cruise, f = this.frac();
    const { fuel, n } = this.fuel(f);
    if (n > this._shown) {
      const r = cr.refuels[n - 1];
      this.r.event.innerHTML = `<b>第 ${n} 次空中加油</b>：加了 ${(r.took / 1000).toFixed(1)} t${n === cr.refuels.length && r.f > 0.98 ? '（进场前最后一次加满）' : ''}`;
      this.r.event.classList.remove('on'); void this.r.event.offsetWidth; this.r.event.classList.add('on');
      this._shown = n;
    }
    const dist = s.leg1_dist + f * cr.dist;
    this.r.dist.textContent = `${fmtKm(dist)} / ${fmtKm(s.dist)} km`;
    const tm = Math.round(f * cr.time / 60);
    this.r.time.textContent = `${Math.floor(tm / 60)}:${String(tm % 60).padStart(2, '0')} / ${fmtH(cr.time)}`;
    this.r.alt.textContent = `${cr.alt} m · ${Math.round(cr.tas / 0.514444)} kt`;
    this.r.ref.textContent = `${n} / ${cr.n_refuel} 次`;
    this.r.fuel.textContent = `${(fuel / 1000).toFixed(1)} t`;
    this.bar.style.width = `${(fuel / s.cap * 100).toFixed(0)}%`;
    this.bar.className = fuel < 3000 ? 'mid' : '';
    const wallLeft = Math.max(0, s.wall - (Date.now() - s.t0) / 1000);
    this.el.querySelector('.lh-x').textContent = f < 1 ? `时间压缩 ×${Math.round(cr.time / s.wall)}` : '';
    const st = this._status || (this.ready ? `${s.to_zh}已就绪` : `正在载入${s.to_zh}…`);
    this.r.status.textContent = f < 1 ? `${st}${this.ready ? '' : ''} · 约 ${Math.ceil(wallLeft)} 秒后到达` : this.ready ? '到达，交还操纵…' : `已到达${s.to_zh}外海 · ${st}`;
    this.r.status.classList.toggle('bad', !!this._bad);
    this.draw(f);
    this._finish();
  }
  draw(f) {
    const v = this.view, g = this.cv.getContext('2d'), k = this.k;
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
    // the refuelling points
    for (const r of cr.refuels) {
      const [x, y] = v.xy(gcInterp(cr.exit, cr.entry, r.f));
      g.beginPath(); g.arc(x, y, 2.2 * k, 0, 2 * Math.PI); g.fillStyle = r.f <= f ? '#45e0ff' : 'rgba(69,224,255,0.35)'; g.fill();
    }
    for (const [ll, name] of [[this.s.from_ll, this.s.from_zh], [this.s.to_ll, this.s.to_zh]]) {
      const [x, y] = v.xy(ll);
      g.beginPath(); g.arc(x, y, 4 * k, 0, 2 * Math.PI); g.fillStyle = '#f0f0ee'; g.fill();
      g.setTransform(k, 0, 0, k, 0, 0); label(g, name, x / k, y / k, '#f0f0ee', x < this.cv.width * 0.6); g.setTransform(1, 0, 0, 1, 0, 0);
    }
    // the orbiter: a chevron along the course
    const p = gcInterp(cr.exit, cr.entry, f), q = gcInterp(cr.exit, cr.entry, Math.min(1, f + 0.01));
    const [x, y] = v.xy(p), [x2, y2] = v.xy(f < 0.99 ? q : cr.entry);
    const a = f < 0.99 ? Math.atan2(y2 - y, x2 - x) : this._a ?? 0; this._a = a;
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
