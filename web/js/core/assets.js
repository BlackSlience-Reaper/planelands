// Loads the generated world data (web/data) and the shared JSON definitions.
import * as THREE from 'three';
import { decodeHeights, PLH1 } from './terrain_codec.js';

// Browser build (tools/build_web.py): small JSON files live in the release folder, the big binaries
// under content-hashed URLs - both immutable, so the HTTP cache may keep them. Dev: ./data/, revalidated.
const PL = globalThis.PLANELANDS || {};
const CACHE = PL.ver ? 'default' : 'no-cache';
// The page is built for one landing site ("field", shared/sites.json), named by ?field= (else the
// default one). The default site's files are in data/, every other site's terrain and world are in
// data/sites/<id>/; the orbiter and the site list are shared. Set by loadAssets once sites.json
// is in, before any per-site file is requested.
const SITE_FILES = new Set(['world.json', 'terrain_meta.json', 'terrain_height.f32', 'terrain_landcover.u8', 'terrain_ground.u8', 'cloud_weather.u8',
  'terrain_sat_near.webp', 'terrain_sat_mid.webp', 'terrain_sat_far.webp']);
let siteBase = null;
export const dataURL = (name) => PL.files?.[name] || (siteBase && SITE_FILES.has(name) ? siteBase : (PL.data || './data/')) + name;
/** the field the page asks for in its URL (may be unknown or the default one) */
export const urlField = () => new URLSearchParams(location.search).get('field') || '';

async function fetchBin(url, onProgress, size = 0) {
  const res = await fetch(url, { cache: CACHE });
  if (!res.ok) throw new Error(`${url}: HTTP ${res.status}`);
  // progress against the real size: with Content-Encoding (gzip) Content-Length is the compressed size
  const total = size || (res.headers.get('Content-Encoding') ? 0 : +res.headers.get('Content-Length') || 0);
  if (!res.body || !total || !onProgress) return new Uint8Array(await res.arrayBuffer());
  const reader = res.body.getReader();
  const chunks = [];
  let got = 0;
  for (;;) {
    const { done, value } = await reader.read();
    if (done) break;
    chunks.push(value); got += value.length;
    onProgress(Math.min(got / total, 1));
  }
  const out = new Uint8Array(got);
  let o = 0;
  for (const c of chunks) { out.set(c, o); o += c.length; }
  return out;
}
async function fetchJSON(url) {
  const res = await fetch(url, { cache: CACHE });
  if (!res.ok) throw new Error(`${url}: HTTP ${res.status}`);
  return res.json();
}

// cloud shape / detail noise volumes: computed here rather than downloaded (render/cloud_noise.js)
function cloudNoise() {
  const direct = () => import('../render/cloud_noise.js').then((m) => ({ shape: m.shapeVolume(128, 11), detail: m.detailVolume(32, 23) }));
  return new Promise((resolve) => {
    let w;
    try { w = new Worker(new URL('../render/cloud_noise_worker.js', import.meta.url), { type: 'module' }); } catch { resolve(direct()); return; }
    w.onmessage = (e) => { resolve(e.data); w.terminate(); };
    w.onerror = () => { w.terminate(); resolve(direct()); };
    w.postMessage(0);
  });
}

export async function loadAssets(progress = () => {}) {
  // landing sites: a build without sites.json (the browser release) has the default site only
  let sites = null;
  try { sites = await fetchJSON(dataURL('sites.json')); } catch { sites = null; }
  const ids = (sites?.sites || []).map((s) => s.id);
  const fallback = sites?.default || 'ksc';
  const field = ids.includes(urlField()) ? urlField() : fallback;
  siteBase = sites && field !== sites.default ? `./data/sites/${field}/` : null;
  const [world, geometry, meta] = await Promise.all([
    fetchJSON(dataURL('world.json')),
    fetchJSON(dataURL('orbiter_geometry.json')),
    fetchJSON(dataURL('terrain_meta.json')),
  ]);
  const clouds = cloudNoise();                     // generated in a worker meanwhile
  progress('地形高程', 0);
  let hBytes = await fetchBin(dataURL('terrain_height.f32'), (f) => progress('地形高程', f), PL.sizes?.['terrain_height.f32']);
  if (PL.enc?.['terrain_height.f32'] === PLH1) hBytes = decodeHeights(hBytes);
  progress('地表覆盖', 0);
  const lcBytes = await fetchBin(dataURL('terrain_landcover.u8'), (f) => progress('地表覆盖', f), PL.sizes?.['terrain_landcover.u8']);
  // desert ground layer (worldgen/realsite.py), only for sites that have one
  const ground = meta.ground?.file ? await fetchBin(dataURL(meta.ground.file)) : null;
  // satellite ground imagery (worldgen/imagery.py, built with --imagery): only when the site has it; a level
  // that fails to load is left out and the land-cover shading takes its place
  let imagery = null;
  if (Array.isArray(meta.imagery?.levels)) {
    progress('卫星影像', 0);
    let done = 0;
    const levels = await Promise.all(meta.imagery.levels.map(async (lv) => {
      try {
        const bytes = await fetchBin(dataURL(lv.file));
        // straight from the file: no premultiplication or colour management (the texels are sRGB reflectance
        // already premultiplied by their coverage)
        const bitmap = await createImageBitmap(new Blob([bytes], { type: 'image/webp' }), { premultiplyAlpha: 'none', colorSpaceConversion: 'none', imageOrientation: 'none' });
        progress('卫星影像', ++done / meta.imagery.levels.length);
        return { ...lv, bitmap };
      } catch (e) { console.warn('imagery level', lv.file, e); return null; }
    }));
    imagery = { ...meta.imagery, levels: levels.filter(Boolean) };
    if (!imagery.levels.length) imagery = null;
  }
  progress('体积云噪声', 0);
  const [{ shape, detail }, weather] = await Promise.all([clouds, fetchBin(dataURL('cloud_weather.u8'))]);
  progress('体积云噪声', 1);
  const height = new Float32Array(hBytes.buffer, hBytes.byteOffset, hBytes.byteLength / 4);

  const tex3 = (data, n) => {
    const t = new THREE.Data3DTexture(data, n, n, n);
    t.format = THREE.RGBAFormat; t.type = THREE.UnsignedByteType;
    t.minFilter = THREE.LinearFilter; t.magFilter = THREE.LinearFilter;
    t.wrapS = t.wrapT = t.wrapR = THREE.RepeatWrapping;
    t.unpackAlignment = 1;
    t.needsUpdate = true;
    return t;
  };
  const shapeTex = tex3(shape, 128);
  const detailTex = tex3(detail, 32);
  const weatherTex = new THREE.DataTexture(weather, 512, 512, THREE.RGBAFormat, THREE.UnsignedByteType);
  weatherTex.wrapS = weatherTex.wrapT = THREE.RepeatWrapping;
  weatherTex.minFilter = THREE.LinearMipmapLinearFilter; weatherTex.magFilter = THREE.LinearFilter;
  weatherTex.generateMipmaps = true;
  weatherTex.needsUpdate = true;
  const site = (sites?.sites || []).find((s) => s.id === field) || { id: field, places: [] };
  return { field, defaultField: sites?.default || field, sites: sites?.sites || [site], site, world, geometry, meta, height, landcover: lcBytes, ground, imagery, shapeTex, detailTex, weatherTex, weatherData: weather };
}
