// Real weather: current conditions at the site from Open-Meteo (free, no key), translated into
// the environment settings the page already understands.
//
//   const { set, text, raw } = await fetchRealWeather(world);
//   applyEnv(set);  toast(text);
//
// Input: the world definition (shared/world.json).  The query holds only world.geo.lat / world.geo.lon
// and fixed parameters; no referrer or credentials are sent (the browser still adds the page's Origin
// header to a cross-origin request - for the desktop and local builds that is a 127.0.0.1 address).
//
// Resolves to:
//   set  - every key optional, the units and ranges of the environment panel:
//          tod      local solar time [h], clamped to the slider range 4.5..20.5 (night -> edge)
//          doy      day of the year 1..365 (the sun's declination follows today's date)
//          preset   'fair' | 'scattered' | 'broken' | 'overcast' | 'storm' (PRESETS in main.js;
//                   rain and lightning exist only with 'storm', so thunderstorms, heavy rain and
//                   violent showers map to it)
//          cbase    cloud base [m], 300..9000 (lifting condensation level from T - dewpoint,
//                   lowered for fog / precipitation)
//          cthick   cloud thickness [m], 200..8000
//          ccov     cloud coverage parameter 0..1 of the volumetric deck (observed LOW + MID cover
//                   mapped onto the presets' scale)
//          cirrus   high-cloud layer 0..1 (observed high cover): a cirrus-only sky stays a blue sky
//                   with cirrus instead of becoming a solid deck
//          wind     mean 10 m wind [m/s], 0..30
//          winddir  direction the wind blows FROM [deg true], 0..359
//          turb     turbulence 0..1 from the gust spread (gust - mean)
//          auto     false: hold the observed wind instead of letting the simulator vary it
//   text - one-line Chinese summary for a toast
//   raw  - Open-Meteo's `current` object (plus `utc_offset_seconds`), for debugging / display
// Rejects with an Error whose message is a Chinese one-liner when the request fails or times out.

const ENDPOINT = 'https://api.open-meteo.com/v1/forecast';
const FIELDS = [
  'temperature_2m', 'dew_point_2m', 'relative_humidity_2m', 'weather_code', 'cloud_cover',
  'cloud_cover_low', 'cloud_cover_mid', 'cloud_cover_high', 'wind_speed_10m', 'wind_direction_10m',
  'wind_gusts_10m', 'precipitation', 'visibility', 'is_day',
];
const TIMEOUT_MS = 10000;

// WMO weather interpretation codes (Open-Meteo `weather_code`)
const WMO = {
  0: '晴', 1: '大致晴朗', 2: '局部多云', 3: '阴',
  45: '雾', 48: '冻雾',
  51: '小毛毛雨', 53: '毛毛雨', 55: '大毛毛雨', 56: '冻毛毛雨', 57: '强冻毛毛雨',
  61: '小雨', 63: '中雨', 65: '大雨', 66: '冻雨', 67: '强冻雨',
  71: '小雪', 73: '中雪', 75: '大雪', 77: '雪粒',
  80: '小阵雨', 81: '阵雨', 82: '强阵雨', 85: '阵雪', 86: '强阵雪',
  95: '雷暴', 96: '雷暴伴小冰雹', 99: '雷暴伴大冰雹',
};
// codes that only the 'storm' preset can show (it is the only one with rain / lightning)
const STORM_CODES = new Set([65, 67, 82, 95, 96, 99]);
const PRECIP_CODES = new Set([51, 53, 55, 56, 57, 61, 63, 66, 71, 73, 75, 77, 80, 81, 85, 86]);

// observed total cover (0..1) -> the renderer's coverage parameter, anchored on the presets
// (fair 0.30, scattered 0.48, broken 0.66, overcast 0.92)
const COVER_MAP = [[0, 0.12], [0.25, 0.30], [0.45, 0.48], [0.70, 0.66], [1.0, 0.92]];
const PRESET_THICK = { fair: 1300, scattered: 2200, broken: 2600, overcast: 900, storm: 7500 };

const clamp = (x, a, b) => Math.min(b, Math.max(a, x));
const fin = (x) => typeof x === 'number' && Number.isFinite(x);
function interp(table, x) {
  if (x <= table[0][0]) return table[0][1];
  for (let i = 1; i < table.length; i++) {
    const [x1, y1] = table[i], [x0, y0] = table[i - 1];
    if (x <= x1) return y0 + (y1 - y0) * (x - x0) / (x1 - x0);
  }
  return table[table.length - 1][1];
}

/** Local apparent solar time [h] at longitude lonDeg for a UTC instant (ms), and the day of the year. */
function solarTime(utcMs, lonDeg) {
  const d = new Date(utcMs);
  const start = Date.UTC(d.getUTCFullYear(), 0, 1);
  const doy = Math.floor((utcMs - start) / 86400000) + 1;
  const utcH = d.getUTCHours() + d.getUTCMinutes() / 60 + d.getUTCSeconds() / 3600;
  // equation of time (minutes), NOAA approximation
  const g = 2 * Math.PI / 365 * (doy - 1 + (utcH - 12) / 24);
  const eot = 229.18 * (0.000075 + 0.001868 * Math.cos(g) - 0.032077 * Math.sin(g)
    - 0.014615 * Math.cos(2 * g) - 0.040849 * Math.sin(2 * g));
  return { h: ((utcH + lonDeg / 15 + eot / 60) % 24 + 24) % 24, doy: Math.min(doy, 365) };
}

function pickPreset(code, cover) {
  if (STORM_CODES.has(code)) return 'storm';
  if (code === 45 || code === 48 || PRECIP_CODES.has(code) && code < 80) return 'overcast';
  if (code >= 80 && code <= 86) return cover > 0.85 ? 'overcast' : 'broken';
  if (cover < 0.20) return 'fair';
  if (cover < 0.50) return 'scattered';
  if (cover < 0.85) return 'broken';
  return 'overcast';
}

function hhmm(h) {
  const m = Math.round(h * 60) % 1440;
  return `${String(Math.floor(m / 60)).padStart(2, '0')}:${String(m % 60).padStart(2, '0')}`;
}

export async function fetchRealWeather(world) {
  const geo = world && world.geo;
  if (!geo || !fin(geo.lat) || !fin(geo.lon)) throw new Error('实况天气：world.json 缺少 geo 坐标');
  const q = new URLSearchParams({
    latitude: geo.lat.toFixed(4),
    longitude: geo.lon.toFixed(4),
    current: FIELDS.join(','),
    wind_speed_unit: 'ms',
    timezone: 'GMT',
    timeformat: 'unixtime',
  });
  const ctl = new AbortController();
  const timer = setTimeout(() => ctl.abort(), TIMEOUT_MS);
  let json;
  try {
    const r = await fetch(`${ENDPOINT}?${q}`, {
      signal: ctl.signal, credentials: 'omit', referrerPolicy: 'no-referrer', cache: 'no-store',
    });
    if (!r.ok) throw new Error(`HTTP ${r.status}`);
    json = await r.json();
  } catch (e) {
    const why = e && e.name === 'AbortError' ? '请求超时' : (e && e.message) || String(e);
    throw new Error(`实况天气获取失败：${why}`);
  } finally {
    clearTimeout(timer);
  }
  const c = json && json.current;
  if (!c) throw new Error('实况天气获取失败：返回数据里没有 current');

  const set = {};
  const code = fin(c.weather_code) ? c.weather_code : 0;
  const total = fin(c.cloud_cover) ? clamp(c.cloud_cover / 100, 0, 1) : 0.3;
  // the volumetric deck stands for low and mid cloud; high cloud is the separate cirrus layer
  const cover = fin(c.cloud_cover_low) || fin(c.cloud_cover_mid)
    ? clamp(Math.max(c.cloud_cover_low ?? 0, c.cloud_cover_mid ?? 0) / 100, 0, 1) : total;
  const preset = pickPreset(code, cover);
  set.preset = preset;

  // time of day: local apparent solar time at the site (the sun model uses solar time)
  const utcMs = fin(c.time) ? c.time * 1000 : Date.now();
  const { h: solar, doy } = solarTime(utcMs, geo.lon);
  set.tod = Math.round(clamp(solar, 4.5, 20.5) * 100) / 100;
  set.doy = doy;
  const night = solar < 4.5 || solar > 20.5;

  // cloud base: lifting condensation level ~125 m per degree of dewpoint spread
  let cbase = null;
  if (fin(c.temperature_2m) && fin(c.dew_point_2m)) cbase = 125 * Math.max(c.temperature_2m - c.dew_point_2m, 0) + 150;
  if (code === 45 || code === 48) cbase = 300;
  else if (PRECIP_CODES.has(code) || STORM_CODES.has(code)) cbase = Math.min(cbase ?? 900, 1000);
  else if (cbase != null && fin(c.cloud_cover_low) && c.cloud_cover_low < 10 && cover > 0.2) {
    // no low cloud: what is there is mid level
    cbase = Math.max(cbase, 2500);
  }
  if (cbase != null) set.cbase = Math.round(clamp(cbase, 300, 9000));

  // thickness: the preset's, deepened by mid-level layers (a deck with cloud above it)
  let cthick = PRESET_THICK[preset];
  if (preset !== 'storm' && fin(c.cloud_cover_mid)) cthick += 2500 * clamp(c.cloud_cover_mid / 100, 0, 1);
  set.cthick = Math.round(clamp(cthick, 200, 8000));

  if (fin(c.cloud_cover_high)) set.cirrus = Math.round(clamp(c.cloud_cover_high / 100, 0, 1) * 100) / 100;
  set.ccov = Math.round(clamp(preset === 'storm' ? Math.max(0.58, interp(COVER_MAP, cover)) : interp(COVER_MAP, cover), 0, 1) * 100) / 100;

  const wind = fin(c.wind_speed_10m) ? c.wind_speed_10m : 0;
  set.wind = Math.round(clamp(wind, 0, 30) * 10) / 10;
  if (fin(c.wind_direction_10m)) set.winddir = Math.round(((c.wind_direction_10m % 360) + 360) % 360) % 360;
  const gust = fin(c.wind_gusts_10m) ? Math.max(c.wind_gusts_10m, wind) : wind;
  // gust spread of ~15 m/s is severe; convective weather adds its own
  let turb = 0.03 + (gust - wind) / 15;
  if (preset === 'storm') turb += 0.25;
  set.turb = Math.round(clamp(turb, 0, 1) * 100) / 100;
  set.auto = false;

  const name = geo.name || `${geo.lat.toFixed(2)}, ${geo.lon.toFixed(2)}`;
  const parts = [`${WMO[code] ?? `天气代码 ${code}`}`];
  if (fin(c.temperature_2m)) parts[0] += ` ${Math.round(c.temperature_2m)}°C`;
  parts.push(`风 ${String(set.winddir ?? 0).padStart(3, '0')}° ${set.wind.toFixed(1)} m/s` + (gust > wind + 0.5 ? `（阵风 ${gust.toFixed(1)}）` : ''));
  parts.push(`云量 ${Math.round(total * 100)}%` + (set.cbase != null ? `，云底约 ${set.cbase} m` : ''));
  parts.push(`当地太阳时 ${hhmm(solar)}` + (night ? '（夜间，时间已调到可选范围的边缘）' : ''));
  const text = `实况天气 · ${name}：${parts.join('，')}`;

  return { set, text, raw: { ...c, utc_offset_seconds: json.utc_offset_seconds } };
}
