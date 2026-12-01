// The site's satellite imagery (worldgen/imagery.py; Sentinel-2 surface reflectance, CC BY 4.0) as map pictures
// for the 2-D maps.  The files hold sRGB-encoded reflectance premultiplied by the data coverage - what the terrain
// shader lights as the ground's albedo.  Vegetation reflects only 3-5 %, so shown as it is the land would be
// nearly black: here every level is brought to display brightness once (gain, soft shoulder for bright sand and
// concrete) and kept as a canvas.  Where a level has no data its pixels stay transparent and whatever was drawn
// underneath (the next coarser level, the land-cover map) shows.
//
// The imagery stops a few kilometres off the coast, along the edges of its source tiles.  So that the open sea
// does not show those steps, the edge of the data is feathered, and the colour the imagery has over the water
// right at that edge is reported (sea): the map underneath paints its sea with it.
//
// The conversion runs after loading, one level per timer tick, coarse to fine; maps draw what is ready.

const GAIN = 5.5;                    // reflectance -> display: 4 % vegetation lands near mid grey-green
const SHOULDER = 16;                 // white point of the tone curve, squared
const FEATHER = 24;                  // texels over which a level fades out towards the edge of its data

/** fade the alpha towards the edge of the covered area: alpha x ramp of its own box blur (0 at the edge, 1 from
 *  FEATHER texels inside) */
function featherEdge(px, w, h) {
  const r = FEATHER, n = w * h, a = new Float32Array(n), t = new Float32Array(n);
  let open = false;
  for (let i = 0; i < n; i++) { a[i] = px[i * 4 + 3]; if (a[i] < 255) open = true; }
  if (!open) return;                                      // fully covered: nothing to fade
  const pass = (src, dst, len, lines, step, stride) => {  // running box mean along one axis (clamped ends)
    for (let l = 0; l < lines; l++) {
      const o = l * stride;
      let sum = 0;
      for (let k = -r; k <= r; k++) sum += src[o + Math.min(len - 1, Math.max(0, k)) * step];
      for (let k = 0; k < len; k++) {
        dst[o + k * step] = sum / (2 * r + 1);
        sum += src[o + Math.min(len - 1, k + r + 1) * step] - src[o + Math.max(0, k - r) * step];
      }
    }
  };
  pass(a, t, w, h, 1, w);
  pass(t, a, h, w, w, 1);
  for (let i = 0; i < n; i++) {
    const o = i * 4 + 3;
    if (px[o]) px[o] = Math.round(px[o] * Math.max(0, Math.min(1, (a[i] / 255 - 0.5) * 2)));
  }
}

/** imagery: assets.js imagery ({ levels: [{ bitmap, half, center, size }] }) or null;
 *  isWater(e, n): the site's own water mask; onSea([r, g, b] | null, [r, g, b] | null): the imagery's colour over
 *  water and its mean colour over the land along the rim of the coarsest level (what the map paints the ground
 *  beyond the imagery with), once known.
 *  Returns { levels: [{ canvas, e, n, half }], sea, land } - the levels filled coarse to fine as they become ready,
 *  sea and land the same colours once known - or null without imagery. */
export function satelliteMap(imagery, { isWater = null, onSea = null } = {}) {
  const src = (imagery?.levels || []).filter((lv) => lv.bitmap).sort((a, b) => b.half - a.half);
  if (!src.length) return null;
  const out = { levels: [], sea: null, land: null };
  // file value at full coverage -> display value: sRGB decode, gain, tone curve, sRGB encode
  const lut = new Uint8ClampedArray(256);
  for (let i = 0; i < 256; i++) {
    const c = i / 255, lin = c <= 0.04045 ? c / 12.92 : ((c + 0.055) / 1.055) ** 2.4;
    const x = lin * GAIN, y = Math.min(1, x * (1 + x / SHOULDER) / (1 + x));
    lut[i] = Math.round((y <= 0.0031308 ? y * 12.92 : 1.055 * y ** (1 / 2.4) - 0.055) * 255);
  }
  const convert = (i) => {
    const lv = src[i];
    try {
      const w = lv.bitmap.width, h = lv.bitmap.height;
      const cv = document.createElement('canvas'); cv.width = w; cv.height = h;
      const g = cv.getContext('2d', { willReadFrequently: true });
      g.drawImage(lv.bitmap, 0, 0);
      const img = g.getImageData(0, 0, w, h), px = img.data;
      for (let o = 0; o < px.length; o += 4) {
        const a = px[o + 3];
        if (a === 255) { px[o] = lut[px[o]]; px[o + 1] = lut[px[o + 1]]; px[o + 2] = lut[px[o + 2]]; }
        else if (a > 24) {
          // partly covered texel: the colour was scaled by its coverage
          const k = 255 / a;
          px[o] = lut[Math.min(255, Math.round(px[o] * k))]; px[o + 1] = lut[Math.min(255, Math.round(px[o + 1] * k))]; px[o + 2] = lut[Math.min(255, Math.round(px[o + 2] * k))];
        } else px[o + 3] = 0;
      }
      const c = lv.center || [0, 0];
      featherEdge(px, w, h);
      // the coarsest level: what the sea looks like where this imagery ends - the mean over the water texels in
      // the feathered band (the ones the fade left partly transparent)
      if (i === 0 && isWater && onSea) {
        const sum = [0, 0, 0]; let cnt = 0;
        for (let y = 2; y < h; y += 4) for (let x = 2; x < w; x += 4) {
          const o = (y * w + x) * 4, a = px[o + 3];
          if (a < 40 || a > 215 || !isWater(c[0] - lv.half + (x + 0.5) / w * 2 * lv.half, c[1] + lv.half - (y + 0.5) / h * 2 * lv.half)) continue;
          sum[0] += px[o]; sum[1] += px[o + 1]; sum[2] += px[o + 2]; cnt++;
        }
        if (cnt > 50) out.sea = sum.map((v) => Math.round(v / cnt));
        // ... and the land out at the rim of the imagery (the outer fifth of the box, fully covered texels): the
        // median of each channel - the open country, not the mean its towns and sand pull towards white
        const hist = [new Uint32Array(256), new Uint32Array(256), new Uint32Array(256)]; let ln = 0;
        for (let y = 4; y < h; y += 8) for (let x = 4; x < w; x += 8) {
          if (Math.max(Math.abs(x / w - 0.5), Math.abs(y / h - 0.5)) < 0.4) continue;
          const o = (y * w + x) * 4;
          if (px[o + 3] < 250 || isWater(c[0] - lv.half + (x + 0.5) / w * 2 * lv.half, c[1] + lv.half - (y + 0.5) / h * 2 * lv.half)) continue;
          hist[0][px[o]]++; hist[1][px[o + 1]]++; hist[2][px[o + 2]]++; ln++;
        }
        if (ln > 50) out.land = hist.map((hg) => { let k = 0, acc = 0; while (k < 255 && (acc += hg[k]) < ln / 2) k++; return k; });
        if (out.sea || out.land) onSea(out.sea, out.land);
      }
      g.putImageData(img, 0, 0);
      out.levels.push({ canvas: cv, e: c[0], n: c[1], half: lv.half });
    } catch (e) { console.warn('satellite map level', lv.name, e); }
    if (i + 1 < src.length) setTimeout(() => convert(i + 1), 60);
  };
  setTimeout(() => convert(0), 400);
  return out;
}
