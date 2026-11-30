// Landing debrief for the score card: what the approach and the last seconds looked like, drawn from the flight
// recorder's track (core/net.js: [t, E, N, h, KEAS, vertical speed, main-gear height] at 20 Hz).
//
//   left   the approach from the side: height above the runway against the distance to the threshold, the flown
//          path over the guidance's approach profile (plan message), the runway with its touchdown zone
//   right  the last 15 s before the touchdown: main-gear height and sink rate, with the sink-rate target

// MEDS colours: grey grid and labels, the flown path white (the vehicle), the guidance's profile amber (as on the
// flight director), green for the target band
const C = { grid: 'rgba(44,56,70,0.9)', axis: 'rgba(162,164,166,0.7)', dim: '#a2a4a6', flown: '#f0f0ee',
  ref: 'rgba(255,174,26,0.95)', sink: '#ffae1a', good: '#3dff6e', rwy: 'rgba(240,240,238,0.75)', mark: '#f0f0ee' };
const FONT = '10px Bahnschrift, "DIN Alternate", "Roboto Mono", Consolas, "Microsoft YaHei UI", monospace';

/** a tick step of 1 / 2 / 5 x 10^n giving about n ticks over span */
function niceStep(span, n) {
  const raw = span / Math.max(n, 1), p = 10 ** Math.floor(Math.log10(raw)), f = raw / p;
  return (f < 1.5 ? 1 : f < 3.5 ? 2 : f < 7.5 ? 5 : 10) * p;
}

/**
 * cv: canvas (its CSS size is kept, the backing store follows the device pixel ratio)
 * track: SimLink.track; runway: world.json runway ({ center_en, heading_deg, length, elevation, ends });
 * end: the runway end landed on ('33'); td: landing.td or null; tEnd: flight time the flight ended at (crash / stop);
 * targets: landing.targets; approach: plan.approach ([[E, N, h], ...]) or null
 * Returns false when there is nothing to draw (no track near the runway).
 */
export function drawDebrief(cv, { track, runway, end, td, tEnd, targets, approach }) {
  if (!track || track.length < 4 || !runway) return false;
  const tA = td ? td.t : tEnd ?? track[track.length - 1][0];
  const hd = runway.heading_deg * Math.PI / 180, ux = Math.sin(hd), uy = Math.cos(hd);
  const [cE, cN] = runway.center_en || [0, 0], L = runway.length, elev = runway.elevation || 0;
  const along = (E, N) => (E - cE) * ux + (N - cN) * uy;
  // landing direction: the end named by the report, else the way the vehicle was moving at the end
  let sign = end && runway.ends ? (String(end) === String(runway.ends[1]) ? 1 : -1) : 0;
  if (!sign) {
    const i = Math.max(1, track.findIndex((r) => r[0] >= tA)), a = track[Math.max(0, i - 20)], b = track[i] || track[track.length - 1];
    sign = along(b[1], b[2]) >= along(a[1], a[2]) ? 1 : -1;
  }
  const X = (E, N) => sign * along(E, N) + L / 2;            // distance past the threshold [m]

  const dpr = Math.min(devicePixelRatio || 1, 2), W = cv.clientWidth || 520, H = cv.clientHeight || 150;
  cv.width = Math.round(W * dpr); cv.height = Math.round(H * dpr);
  const g = cv.getContext('2d');
  g.setTransform(dpr, 0, 0, dpr, 0, 0);
  g.clearRect(0, 0, W, H);
  g.font = FONT; g.lineJoin = 'round';

  // ---------------------------------------------------------------- left: approach profile
  const gap = 34, wA = Math.round((W - gap) * 0.56), wB = W - gap - wA;
  const pad = { l: 34, r: 6, t: 16, b: 18 };
  const prof = track.filter((r) => r[0] >= tA - 150 && r[0] <= tA + 6).map((r) => [X(r[1], r[2]), r[3] - elev]).filter((p) => p[0] > -14000 && p[0] < L + 400);
  if (prof.length < 4) return false;
  const tdX = td ? td.past_thr : prof[prof.length - 1][0];
  const x0 = Math.min(-1500, Math.max(-13000, Math.min(...prof.map((p) => p[0])))), x1 = Math.max(1500, Math.min(L + 300, tdX + 500));
  const hTop = Math.max(300, ...prof.filter((p) => p[0] >= x0).map((p) => p[1])) * 1.08;
  const ax = (x) => pad.l + (x - x0) / (x1 - x0) * (wA - pad.l - pad.r), ay = (h) => H - pad.b - Math.max(0, h) / hTop * (H - pad.t - pad.b);
  g.lineWidth = 1; g.textBaseline = 'middle';
  const hs = niceStep(hTop, 4);
  for (let h = 0; h <= hTop; h += hs) {
    g.strokeStyle = C.grid; g.beginPath(); g.moveTo(pad.l, ay(h)); g.lineTo(wA - pad.r, ay(h)); g.stroke();
    g.fillStyle = C.dim; g.textAlign = 'right'; g.fillText(h >= 1000 ? `${(h / 1000).toFixed(h % 1000 ? 1 : 0)}k` : String(h), pad.l - 4, ay(h));
  }
  const xs = niceStep(x1 - x0, 5);
  g.textAlign = 'center'; g.textBaseline = 'top';
  for (let x = Math.ceil(x0 / xs) * xs; x <= x1; x += xs) {
    g.strokeStyle = C.grid; g.beginPath(); g.moveTo(ax(x), pad.t); g.lineTo(ax(x), H - pad.b); g.stroke();
    g.fillStyle = C.dim; g.fillText(x === 0 ? '入口' : `${(x / 1000).toFixed(Math.abs(xs) < 1000 ? 1 : 0)} km`, ax(x), H - pad.b + 4);
  }
  g.textAlign = 'left'; g.textBaseline = 'top'; g.fillStyle = C.axis;
  g.fillText('进近剖面  高度 m / 距入口', pad.l, 2);
  // runway and its touchdown zone
  g.lineWidth = 3; g.strokeStyle = C.rwy; g.beginPath(); g.moveTo(ax(0), ay(0)); g.lineTo(ax(Math.min(x1, L)), ay(0)); g.stroke();
  if (targets && targets.point) {
    g.strokeStyle = C.good; g.beginPath(); g.moveTo(ax(Math.max(x0, targets.point[0])), ay(0)); g.lineTo(ax(Math.min(x1, targets.point[1])), ay(0)); g.stroke();
  }
  g.save(); g.beginPath(); g.rect(pad.l, pad.t - 2, wA - pad.l - pad.r, H - pad.t - pad.b + 4); g.clip();
  g.lineWidth = 1.8; g.strokeStyle = C.flown; g.beginPath();
  prof.forEach((p, i) => (i ? g.lineTo(ax(p[0]), ay(p[1])) : g.moveTo(ax(p[0]), ay(p[1]))));
  g.stroke();
  // the guidance's approach profile, if it leads to this runway end (dashed, over the flown path: a flight that
  // followed it exactly still shows both)
  const ref = (approach || []).map((p) => [X(p[0], p[1]), p[2] - elev]);
  if (ref.length > 2 && ref[0][0] < -2000 && Math.abs(ref[ref.length - 1][0]) < 3500) {
    g.lineWidth = 1.2; g.strokeStyle = C.ref; g.setLineDash([5, 4]); g.beginPath();
    ref.forEach((p, i) => (i ? g.lineTo(ax(p[0]), ay(p[1])) : g.moveTo(ax(p[0]), ay(p[1]))));
    g.stroke(); g.setLineDash([]);
  }
  g.restore();
  if (td) { g.fillStyle = C.mark; g.beginPath(); g.arc(ax(tdX), ay(0), 3, 0, 7); g.fill(); }
  // legend
  g.textBaseline = 'middle'; g.textAlign = 'left';
  const lx = wA - pad.r - 92;
  g.strokeStyle = C.flown; g.lineWidth = 1.8; g.beginPath(); g.moveTo(lx, pad.t + 8); g.lineTo(lx + 16, pad.t + 8); g.stroke();
  g.fillStyle = C.dim; g.fillText('实际航迹', lx + 20, pad.t + 8);
  g.strokeStyle = C.ref; g.lineWidth = 1.2; g.setLineDash([5, 4]); g.beginPath(); g.moveTo(lx, pad.t + 22); g.lineTo(lx + 16, pad.t + 22); g.stroke(); g.setLineDash([]);
  g.fillText('制导剖面', lx + 20, pad.t + 22);

  // ---------------------------------------------------------------- right: the last seconds
  const oB = wA + gap, T0 = -15, T1 = 2, padB = { l: 26, r: 28, t: 16, b: 18 };
  const last = track.filter((r) => r[0] >= tA + T0 && r[0] <= tA + T1).map((r) => [r[0] - tA, r[6], -r[5]]);
  if (last.length > 3) {
    const hMax = Math.max(10, ...last.map((p) => p[1])) * 1.08, sMax = Math.max(4, targets?.sink ? targets.sink[1] * 1.6 : 0, ...last.map((p) => p[2])) * 1.08;
    const bx = (t) => oB + padB.l + (t - T0) / (T1 - T0) * (wB - padB.l - padB.r);
    const yh = (h) => H - padB.b - Math.max(0, h) / hMax * (H - padB.t - padB.b), ys = (s) => H - padB.b - Math.max(0, s) / sMax * (H - padB.t - padB.b);
    g.lineWidth = 1;
    const st = niceStep(hMax, 4);
    g.textBaseline = 'middle';
    for (let h = 0; h <= hMax; h += st) {
      g.strokeStyle = C.grid; g.beginPath(); g.moveTo(oB + padB.l, yh(h)); g.lineTo(oB + wB - padB.r, yh(h)); g.stroke();
      g.fillStyle = C.flown; g.textAlign = 'right'; g.fillText(String(h), oB + padB.l - 4, yh(h));
    }
    const ss = niceStep(sMax, 4);
    g.fillStyle = C.sink; g.textAlign = 'left';
    for (let s = 0; s <= sMax; s += ss) g.fillText(String(+s.toFixed(1)), oB + wB - padB.r + 4, ys(s));
    g.textAlign = 'center'; g.textBaseline = 'top'; g.fillStyle = C.dim;
    for (let t = T0; t <= T1; t += 5) {
      g.strokeStyle = t === 0 ? C.axis : C.grid; g.beginPath(); g.moveTo(bx(t), padB.t); g.lineTo(bx(t), H - padB.b); g.stroke();
      g.fillText(t === 0 ? (td ? '接地' : '终点') : `${t} s`, bx(t), H - padB.b + 4);
    }
    g.textAlign = 'left'; g.fillStyle = C.axis;
    g.fillText('最后 15 秒  ', oB + padB.l, 2);
    const tw = g.measureText('最后 15 秒  ').width;
    g.fillStyle = C.flown; g.fillText('轮高 m', oB + padB.l + tw, 2);
    g.fillStyle = C.sink; g.fillText('下沉率 m/s', oB + padB.l + tw + g.measureText('轮高 m  ').width, 2);
    if (targets && targets.sink) {
      g.strokeStyle = C.good; g.setLineDash([3, 3]); g.beginPath(); g.moveTo(oB + padB.l, ys(targets.sink[1])); g.lineTo(oB + wB - padB.r, ys(targets.sink[1])); g.stroke(); g.setLineDash([]);
    }
    g.save(); g.beginPath(); g.rect(oB + padB.l, padB.t - 2, wB - padB.l - padB.r, H - padB.t - padB.b + 4); g.clip();
    const air = last.filter((p) => p[0] <= 0.05);          // the sink rate means something until the wheels are down
    g.lineWidth = 1.5; g.strokeStyle = C.sink; g.beginPath();
    air.forEach((p, i) => (i ? g.lineTo(bx(p[0]), ys(p[2])) : g.moveTo(bx(p[0]), ys(p[2]))));
    g.stroke();
    g.lineWidth = 1.8; g.strokeStyle = C.flown; g.beginPath();
    last.forEach((p, i) => (i ? g.lineTo(bx(p[0]), yh(p[1])) : g.moveTo(bx(p[0]), yh(p[1]))));
    g.stroke();
    g.restore();
    if (td) { g.fillStyle = C.sink; g.beginPath(); g.arc(bx(0), ys(td.sink), 3, 0, 7); g.fill(); }
  }
  return true;
}
