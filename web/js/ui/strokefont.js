// Avionics stroke font, shared by the MEDS formats, the HUD and the overlay instrument canvases.
//
// Avionics symbol generators do not use typefaces: every character is a short list of vectors that
// the display generator strokes with the same pen as the symbology (the orbiter's MCDS was a stroke
// writer; EFIS / MEDS character sets keep the same look).  Glyphs live on an 8 x 12 grid (y up from
// the baseline), are drawn condensed (0.6 horizontal scale) with round caps and joins, upper case
// only (lower case is drawn as small capitals).  Pen width follows the weight; 700 is the normal
// display weight.  `▲ ▼` are filled.
const GLYPH_SRC = {
  '0': '2,0 6,0 8,2 8,10 6,12 2,12 0,10 0,2 2,0', '1': '1.5,9.5 4,12 4,0;1.5,0 6.5,0',
  '2': '0,10 2,12 6,12 8,10 8,8 0,1 0,0 8,0', '3': '0,10 2,12 6,12 8,10 8,8 6,6 3,6;6,6 8,4 8,2 6,0 2,0 0,2',
  '4': '6,0 6,12 0,4 0,3 8,3', '5': '8,12 1,12 0,7 2,8 6,8 8,6 8,2 6,0 2,0 0,2',
  '6': '7,12 4,12 1,9 0,6 0,2 2,0 6,0 8,2 8,5 6,7 2,7 0,5', '7': '0,12 8,12 8,11 3,0',
  '8': '2,6 0,8 0,10 2,12 6,12 8,10 8,8 6,6 2,6 0,4 0,2 2,0 6,0 8,2 8,4 6,6', '9': '8,7 6,5 2,5 0,7 0,10 2,12 6,12 8,10 8,6 7,3 4,0 1,0',
  A: '0,0 0,8 4,12 8,8 8,0;0,5 8,5', B: '0,0 0,12 6,12 8,10 8,8 6,6 0,6;6,6 8,4 8,2 6,0 0,0', C: '8,10 6,12 2,12 0,10 0,2 2,0 6,0 8,2',
  D: '0,0 0,12 5,12 8,9 8,3 5,0 0,0', E: '8,12 0,12 0,0 8,0;0,6 5.5,6', F: '8,12 0,12 0,0;0,6 5.5,6',
  G: '8,10 6,12 2,12 0,10 0,2 2,0 6,0 8,2 8,6 4.5,6', H: '0,0 0,12;8,0 8,12;0,6 8,6', I: '4,0 4,12;2,12 6,12;2,0 6,0',
  J: '8,12 8,2 6,0 2,0 0,2 0,4', K: '0,0 0,12;8,12 0,4;2.7,6.7 8,0', L: '0,12 0,0 8,0', M: '0,0 0,12 4,6 8,12 8,0',
  N: '0,0 0,12 8,0 8,12', O: '2,0 6,0 8,2 8,10 6,12 2,12 0,10 0,2 2,0', P: '0,0 0,12 6,12 8,10 8,8 6,6 0,6',
  Q: '2,0 6,0 8,2 8,10 6,12 2,12 0,10 0,2 2,0;5,3 8.5,-0.5', R: '0,0 0,12 6,12 8,10 8,8 6,6 0,6;4,6 8,0',
  S: '8,10 6,12 2,12 0,10 0,8 2,6 6,6 8,4 8,2 6,0 2,0 0,2', T: '0,12 8,12;4,12 4,0', U: '0,12 0,2 2,0 6,0 8,2 8,12',
  V: '0,12 4,0 8,12', W: '0,12 1.5,0 4,7 6.5,0 8,12', X: '0,0 8,12;0,12 8,0', Y: '0,12 4,6 8,12;4,6 4,0', Z: '0,12 8,12 0,0 8,0',
  '.': ['1,0 2,0 2,1 1,1 1,0', 3], ':': ['1,1 2,1 2,2 1,2 1,1;1,7 2,7 2,8 1,8 1,7', 3], ',': ['2,1 2,0 0.5,-2', 3],
  "'": ['1,12 1,9', 2], '-': '1,6 7,6', '_': '0,-1.5 8,-1.5', '+': '0,6 8,6;4,2 4,10', '=': '0,4 8,4;0,8 8,8',
  '/': '0,0 8,12', '|': ['1,-1 1,13', 2], '(': ['4,12 2,10 2,2 4,0', 5], ')': ['1,12 3,10 3,2 1,0', 5],
  '[': ['4,12 1,12 1,0 4,0', 5], ']': ['1,12 4,12 4,0 1,0', 5], '<': '8,12 0,6 8,0', '>': '0,12 8,6 0,0',
  '*': '4,2 4,10;0.5,8 7.5,4;0.5,4 7.5,8', '?': '0,10 2,12 6,12 8,10 8,8 4,5 4,3;4,0.6 4,0', '!': ['1,12 1,3;1,0.6 1,0', 2],
  '%': '0,12 2.5,12 2.5,9 0,9 0,12;5.5,3 8,3 8,0 5.5,0 5.5,3;8,12 0,0', '&': '8,0 1,9 1,11 2,12 4,12 5,11 5,9 0,4 0,2 2,0 5,0 8,4',
  '#': '2,0 3,12;5,0 6,12;0,4 8,4;0,8 8,8', '°': ['1,12 3,12 4,11 4,9 3,8 1,8 0,9 0,11 1,12', 5], '×': '1,3 7,9;1,9 7,3',
  'Δ': '0,0 4,12 8,0 0,0', 'γ': '0,8 1,8 4,1;8,8 4,1 4,-3', '·': ['1,5.5 2,5.5 2,6.5 1,6.5 1,5.5', 3], '—': ['0,6 12,6', 12], 'α': '8,8 5,1 3,0 1,0 0,2 0,6 2,8 4,8 6,4 8,0', 'β': '0,-3 0,10 2,12 5,12 7,10 7,8 5,6 2,6;5,6 8,4 8,2 6,0 2,0 0,2',
  '↑': '4,0 4,12;1,9 4,12 7,9', '↓': '4,12 4,0;1,3 4,0 7,3', '→': '0,6 8,6;5,9 8,6 5,3', '←': '8,6 0,6;3,9 0,6 3,3',
  'Ḣ': '0,0 0,12;8,0 8,12;0,6 8,6;3.5,14.5 4.5,14.5 4.5,15.5 3.5,15.5 3.5,14.5', '▲': ['0,0 14,0 7,10 0,0', 14, true], '▼': ['0,11 14,11 7,1 0,11', 14, true],
};
const GLYPH = {};
for (const [k, v] of Object.entries(GLYPH_SRC)) {
  const [src, w, fill] = Array.isArray(v) ? v : [v, 8, false];
  GLYPH[k] = { w, fill, s: src.split(';').map((st) => st.trim().split(/\s+/).map((p) => p.split(',').map(Number))) };
}
const SF_X = 0.6, SF_GAP = 3.0;                   // horizontal condensation, inter-character gap (grid units)
function sfGlyph(ch) {
  const gl = GLYPH[ch]; if (gl) return [gl, 1];
  const up = GLYPH[ch.toUpperCase()]; if (up) return [up, 0.8];       // lower case: small capitals
  return [null, 1];
}
/** advance width (px) of a string in the stroke font at `size` (nominal em, cap height 0.72 em) */
export function textW(s, size) {
  const u = size * 0.72 / 12; let w = 0; s = String(s);
  for (const ch of s) { const [gl, k] = sfGlyph(ch); w += ((gl ? gl.w * k : 8) * SF_X + SF_GAP) * u; }
  return Math.max(0, w - SF_GAP * u);
}
/** stroke-font text; halo: black outline under the characters (labels drawn over map symbology);
 *  pen: explicit pen width in px (the HUD writes characters with the same pen as its symbols) */
export function strokeText(g, s, x, y, size, color, align = 'left', weight = '700', base = 'alphabetic', halo = 0, pen = 0) {
  s = String(s); if (!s) return;
  const capH = size * 0.72, u = capH / 12, W = textW(s, size);
  let x0 = align === 'center' ? x - W / 2 : align === 'right' ? x - W : x;
  if (base === 'middle') y += capH / 2; else if (base === 'top' || base === 'hanging') y += capH;
  const lw = pen || (String(weight) === '700' ? Math.max(1, capH * 0.145) : Math.max(0.85, capH * 0.11));
  const path = new Path2D(), fills = new Path2D(); let anyFill = false;
  for (const ch of s) {
    const [gl, k] = sfGlyph(ch);
    if (gl) {
      const P = gl.fill ? (anyFill = true, fills) : path;
      for (const st of gl.s) st.forEach(([px, py], i) => P[i ? 'lineTo' : 'moveTo'](x0 + px * k * SF_X * u, y - py * k * u));
    }
    x0 += ((gl ? gl.w * k : 8) * SF_X + SF_GAP) * u;
  }
  g.save(); g.lineCap = 'round'; g.lineJoin = 'round'; g.setLineDash([]);
  if (halo) { g.strokeStyle = '#000'; g.lineWidth = lw + halo; g.stroke(path); if (anyFill) { g.fillStyle = '#000'; g.fill(fills); g.stroke(fills); } }
  g.strokeStyle = color; g.lineWidth = lw; g.stroke(path);
  if (anyFill) { g.fillStyle = color; g.fill(fills); g.stroke(fills); }
  g.restore();
}
