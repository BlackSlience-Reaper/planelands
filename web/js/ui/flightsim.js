// Flight-simulator mode: the orbiter flown by hand as a game.
//
//   start dialog   route (departure place on the map -> destination runway) + consumables + environment
//   flight panel   flight director (what the guidance would command: angle of attack, bank, speedbrake,
//                  next to what the pilot commands and what the vehicle does), levers, a one-line cue
//   warnings       cockpit cautions and warnings from the telemetry (stall, overspeed, sink rate / pull up,
//                  gear, bank angle, energy ...) with a master light, edge flash, tones and voice call-outs
//   score card     the simulator's landing report (sim/scoring.py) once the wheels stop or the flight ends
//
// The control law is the simulator's (sim/simulator.py ASSIST, st.law): on the assisted levels the stick flies
// the flight path ('path': pull / push turns it, hands off it is held, the angle of attack is the law's business
// and it protects against the stall, the speed limit and the ground - st.path.prot), on 'real' the Orbiter's CSS
// (stick -> angle-of-attack / bank command).  In MANUAL the guidance keeps running and its command arrives as
// st.fd (flight director): shown in the view as the diamond the flight-path marker is flown into (fdCue) and,
// with the panel unfolded, on its instrument.  Nothing forces the pilot onto it: st.reach says how far the glide
// still goes (the outline on the radar scope), the rest is his choice.
import { airportRunway } from '../world/airport.js';
import { drawDebrief } from './debrief.js';
import { reachHas } from './hud.js';
import { drawRouteMap, routeButtons, routeInfo as lhRouteInfo, fmtH, fmtKm } from './longhaul.js';

const clamp = (v, a, b) => Math.max(a, Math.min(b, v));
const wrap180 = (a) => ((a + 180) % 360 + 360) % 360 - 180;
const D2R = Math.PI / 180;
const SB_MAX = 98.6;                 // speedbrake full open (deg)
const FT = 3.28084;

// Where a flight begins.  The real places around the landing site come from shared/sites.json (WGS84 lat / lon,
// projected to the world's E / N like the terrain); the simulator matches the start altitude to the distance
// (spawn alt 'auto': the lowest altitude from which the nominal approach fits the energy band).  'approach'
// and 'final' start on the approach itself, 'pick' where the map was clicked, 'random' anywhere in the sky.
const STARTS_FIRST = [
  { id: 'approach', group: '五边', name: '外下滑道起点', level: '入门', minutes: 1.8, reset: { scenario: 'approach' },
    desc: '正对跑道，从 3000 m 的外下滑道开始：20° 陡下滑 → 拉起 → 放起落架 → 拉平接地 → 滑跑刹停。' },
  { id: 'final', group: '五边', name: '短五边', level: '练接地', minutes: 1.0, reset: { scenario: 'final' },
    desc: '跑道入口前 1 km、离地约 65 m，起落架已放下。只练最后的拉平、接地和滑跑。' },
];
const STARTS_LAST = [
  { id: 'pick', group: '自选', name: '地图选点', desc: '在左边的地图上点一下，从那里出发。' },
  { id: 'random', group: '自选', name: '随机高空', level: '完整', minutes: 7, reset: {},
    desc: '随机出现在 8–25 km 高空、最高 Mach 2.6、朝向随意：自己管理能量，全程飞回跑道。' },
];
/** the route starts of a landing site: the approach, its places (sites.json), a map pick, random */
export function departures(site) {
  const places = (site?.places || []).map((p) => ({ id: p.id, group: p.group || '远场', name: p.name_zh || p.id, lat: p.lat, lon: p.lon, desc: p.desc_zh || '' }));
  return [...STARTS_FIRST, ...places, ...STARTS_LAST];
}
// the environments' wind directions are written for KSC's RWY 33 (heading 330 deg): turned with the runway
// so "clear" is a headwind and "crosswind" a crosswind at every site
const ENV_RWY_HDG = 330;
const COMPASS = ['北', '东北', '东', '东南', '南', '西南', '西', '西北'];
const MAP_PX = 320;                  // route map side (CSS px)
// the phone layout of style.css (the same query as main.js MOBILE_MQ)
const PHONE_MQ = matchMedia('(max-width: 760px), (pointer: coarse) and (max-height: 540px)');

/** lat / lon (deg) -> E / N (m) around geo: azimuthal equidistant on the local Gaussian sphere, the projection
 *  the real-terrain world is built with (worldgen/realsite.py), so a place lands on its own terrain */
function geoToEN(lat, lon, geo) {
  const a = 6378137, e2 = 0.00669437999014, s2 = Math.sin(geo.lat * D2R) ** 2;
  const R = Math.sqrt(a * (1 - e2) / (1 - e2 * s2) ** 1.5 * a / Math.sqrt(1 - e2 * s2));
  const p0 = geo.lat * D2R, p = lat * D2R, dl = (lon - geo.lon) * D2R;
  const c = Math.acos(clamp(Math.sin(p0) * Math.sin(p) + Math.cos(p0) * Math.cos(p) * Math.cos(dl), -1, 1));
  const k = c > 1e-9 ? c / Math.sin(c) : 1;
  return [R * k * Math.cos(p) * Math.sin(dl), R * k * (Math.cos(p0) * Math.sin(p) - Math.sin(p0) * Math.cos(p) * Math.cos(dl))];
}

// environments: applied through the page's own weather / light / wind controls (main.js applyEnv)
export const ENVS = [
  { id: 'keep', name: '保持当前', desc: '不改动现在的天气和时间' },
  { id: 'live', name: '实况天气', desc: '着陆场此刻的真实天气和时间（联网获取）', live: true },
  { id: 'clear', name: '晴朗白天', desc: '少云、微风、能见度好', set: { tod: 10.5, preset: 'fair', wind: 3, winddir: 330, turb: 0.05, auto: false } },
  { id: 'dusk', name: '黄昏', desc: '低角度阳光、疏云', set: { tod: 18.9, preset: 'scattered', wind: 5, winddir: 300, turb: 0.1, auto: false } },
  { id: 'night', name: '夜航', desc: '只有跑道灯和仪表', set: { tod: 20.5, preset: 'fair', wind: 4, winddir: 330, turb: 0.05, auto: false } },
  { id: 'overcast', name: '低云阴天', desc: '云底 600 m，穿云后才见跑道', set: { tod: 13, preset: 'overcast', cbase: 600, wind: 8, winddir: 310, turb: 0.2, auto: false } },
  { id: 'crosswind', name: '强侧风', desc: '9 m/s 正侧风 + 中度湍流', set: { tod: 15, preset: 'scattered', wind: 9, winddir: 250, turb: 0.35, auto: false } },
  { id: 'storm', name: '雷暴', desc: '大雨、闪电、阵风、湿跑道滑水', set: { tod: 17, preset: 'storm', wind: 11, winddir: 300, turb: 0.5, auto: true } },
];

// consumables at the start of the flight (sim/systems.py PRESETS): APU hydrazine -> hydraulics, and the
// propellant left in the forward / aft tanks -> weight and centre of gravity
export const FUELS = [
  { id: 'nominal', name: '标准', desc: 'APU 燃料按航程带足余量（停稳后还剩一半多），配载正常' },
  { id: 'apu_low', name: 'APU 燃料告急', desc: '不管的话一台 APU 中途烧干、另一台也所剩无几：平稳段关一台省油，落地前再开' },
  { id: 'cg_fwd', name: '重心偏前', desc: '前舱推进剂没排掉：落地前把它排放掉' },
  { id: 'lateral', name: '左右不平衡', desc: '左后舱比右后舱重：用交输配平' },
  { id: 'heavy', name: '超重 + 缺油', desc: '推进剂多、重心偏、APU 油少' },
  { id: 'random', name: '随机', desc: '起飞后自己看系统面板' },
];

// in-flight incidents (sim/incidents.py): how often they happen
// how much the simulator helps and how strictly it judges (sim/simulator.py ASSIST, sim/scoring.py BANDS)
export const DIFFICULTIES = [
  { id: 'easy', name: '轻松', desc: '看着窗外飞：推拉杆直接抬高 / 压低飞行轨迹，松杆就保持；想往哪飞都行，系统只在快失速、超速、要撞地时出手，接地前自动拉平；起落架和减速板自动；评分宽松，机体更耐摔' },
  { id: 'normal', name: '标准', desc: '同样是推拉杆飞轨迹、松杆保持，带失速 / 超速 / 近地保护，但近地保护介入更晚、更硬，想落得轻、落得准要自己拉平；减速板默认自动，忘了放起落架会替你放；评分和机体强度比真实标准宽一些' },
  { id: 'real', name: '真实', desc: '轨道器原本的操纵：推拉杆改变迎角指令，没有任何保护；按真实着陆指标评分（下沉率 ≤ 1 m/s、接地点 300–1100 m……）' },
];

export const INC_LEVELS = [
  { id: 'off', name: '关', desc: '不出意外（机体健康仍会记录过载、超速和硬着陆）' },
  { id: 'some', name: '偶尔', desc: '偶尔出点状况：鸟撞、APU 故障、起落架卡住……' },
  { id: 'many', name: '频繁', desc: '状况不断，考验处置能力' },
];

// per-channel autopilot (the Orbiter's PITCH / ROLL-YAW AUTO-CSS, SPD BK and BODY FLAP AUTO-MAN switches)
const AXES = [
  { id: 'pitch', name: '俯仰', key: 'U', auto: 'AUTO', man: 'CSS' },
  { id: 'roll', name: '滚转', key: 'I', auto: 'AUTO', man: 'CSS' },
  { id: 'sb', name: '减速板', key: 'O', auto: 'AUTO', man: 'MAN' },
  { id: 'bf', name: '体襟翼', key: 'L', auto: 'AUTO', man: 'MAN' },
  // the jet-ferry flights' autothrottle (sim/engines.py; the button shows only in a powered flight)
  { id: 'thr', name: '油门', key: 'Y', auto: 'AUTO', man: 'MAN', jet: true },
];
const AXIS_KEYS = { KeyU: 'pitch', KeyI: 'roll', KeyO: 'sb', KeyL: 'bf', KeyY: 'thr' };
const ELEVON = ['左内侧', '左外侧', '右内侧', '右外侧'];

const KEYS = [
  ['W / S 或 ↑ / ↓', '推杆（轨迹向下）/ 带杆（轨迹向上），松开保持'], ['A / D 或 ← / →', '向左 / 向右压杆（滚转），松开保持坡度'], ['Q / E', '左 / 右方向舵，地面为前轮转向'],
  ['Z / X', '收 / 开减速板'], ['G', '起落架（只能放一次，别放早）'], ['C', '减速伞（主轮接地后）'], ['B', '刹车（按住）'],
  ['按住 Shift', '精细操纵：杆量减到三成（按键本身也是点按轻、按住重）'],
  ['M', '手动 ⇄ 自动驾驶'], ['R', '重飞本场景'], ['1 / 2', '视角：机外追随 / 驾驶舱'], ['Esc', '暂停，菜单里有重飞、换航线、退出'],
  ['N', '放大 / 收起地图（滚轮缩放，也可以直接点地图）'],
  ['Tab', '显示 / 隐藏完整数据面板'], ['F1', '显示 / 隐藏本说明'],
  ['U / I', '俯仰 / 滚转通道交给自动驾驶 ⇄ 自己飞'], ['O', '减速板：自动 ⇄ 手动'],
  ['L', '体襟翼：自动配平 ⇄ 手动'], ['[ / ]', '体襟翼上收 / 下放（按住，手动时）'],
  ['T', '显示 / 隐藏系统面板（APU、液压、油舱、重心、舵面）'], ['8 / 9 / 0', '关停 / 启动 APU 1 / 2 / 3'],
  ['J / K', '前舱 / 后舱推进剂排放（再按一次停止）'], [', / .', '后舱交输：向左舱 / 向右舱（再按一次关闭）'],
];
// the jet-ferry flights' own keys (shown in the help while one is flown)
const JET_KEYS = [
  ['= / -', '加 / 减油门（按住连续；Shift+= 起飞推力，Shift+- 慢车）'], ['Y', '油门：自动油门 ⇄ 手动'],
  ['V V', '关车（两秒内按两次；滑跑中 = 中止起飞）'], ['S（地面）', '抬前轮：带杆，飞机按俯仰速率抬头'], ['G', '起落架收 / 放（喷气转场可以收）'],
];

// protections of the path law (st.path.prot): the chip, and what the cue line says about it
const PROT = {
  ground: ['近地保护', '<span class="hot">近地保护：系统在拉起</span>'],
  speed: ['超速保护', '<span class="hot">超速保护：系统在抬头减速</span>，开减速板 <kbd>X</kbd> 更快'],
  alpha: ['迎角上限', '迎角到上限：系统不让再抬头（防失速、保住拉平要的速度）'],
  flare: ['拉平限制', '离地近、速度不富余：系统不让飘高，沿拉平曲线落地'],
};

// phases of a jet-ferry flight (sim/gnc/powered.py), as the systems panel names them
const JET_PHASE = { HOLD: '等待起飞', ROLL: '起飞滑跑', ROTATE: '抬轮', RTO: '中止起飞', CLIMB: '爬升', ENROUTE: '飞向入口点', ORBIT: '盘旋爬高', INBOUND: '对正跑道' };
const GRADE_TEXT = { S: '教科书式着陆', A: '漂亮的着陆', B: '合格', C: '勉强落地', D: '硬着陆', F: '坠毁' };
const ITEM_LABEL = { sink: '接地下沉率', point: '接地点', centreline: '偏离中线', speed: '接地速度', rollout: '滑跑' };
const REGION = { wing_l: '左翼尖', wing_r: '右翼尖', tail: '体襟翼', nozzle: '发动机喷管', belly: '机腹', upper: '机背', fin: '垂尾', nose: '机头' };

// ------------------------------------------------------------------------------------------ warnings
/**
 * Cautions (level 1, amber) and warnings (level 2, red) from one telemetry sample, most urgent first.
 * Ground proximity uses the deceleration needed to arrest the sink before the ground, sink^2 / (2 h):
 * the nominal approach (20 deg glide slope, 0.3 g pull-up from ~480 m, flare) stays below ~3 m/s^2.
 */
export function evalWarnings(st) {
  const out = [];
  if (!st || st.status === 'CRASHED' || st.status === 'STOPPED' || st.mode === 'PREVIEW') return out;
  const a = st.air || {}, g = st.gnc || {}, w = st.warn || {}, gear = st.gear || {};
  const onGnd = !!gear.wow?.some(Boolean) || st.status === 'ROLLOUT';
  if (onGnd) {
    const hy = Math.max(...(gear.hydro || [0]));
    if (hy > 0.5) out.push({ id: 'hydro', level: 1, text: 'HYDROPLANING', zh: '轮胎滑水，刹车和转向失效' });
    // take-off roll of a jet-ferry flight: the departure runway's edges, not the landing runway's
    const dep = st.status === 'TAKEOFF' && st.pw?.dep, half = dep ? dep.half_w ?? 22 : 45.7;
    const cross = dep ? Math.abs((st.pos[0] - dep.c[0]) * dep.d[1] - (st.pos[1] - dep.c[1]) * dep.d[0]) : Math.abs(st.rwy?.cross ?? 0);
    if (cross > half - 7.7 && (a.gs ?? 0) > 5) out.push({ id: 'edge', level: 2, text: 'RUNWAY EDGE', zh: '快偏出跑道了，蹬舵修正', say: 'Runway edge' });
    out.push(...sysWarnings(st).filter((x) => x.id !== 'cg'), ...incWarnings(st, true), ...jetWarnings(st));
    return out.sort((x, y) => y.level - x.level);
  }
  const hG = a.agl_gear ?? a.agl ?? 1e9, h = Math.max(Math.min(hG, a.agl ?? 1e9), 0.5);
  const sink = -(a.vs ?? 0);
  const need = sink > 5 && h > 2 ? sink * sink / (2 * h) : 0;            // m/s^2
  if (need > 7 || g.terrain_conflict) out.push({ id: 'pullup', level: 2, text: 'PULL UP', zh: g.terrain_conflict && need <= 7 ? '前方地形' : '拉起！下沉太快', say: 'Pull up' });
  else if (need > 4.5) out.push({ id: 'sink', level: 1, text: 'SINK RATE', zh: '下沉率过大，开始带杆', say: 'Sink rate' });
  if (w.valid && w.stall) out.push({ id: 'stall', level: 2, text: 'STALL', zh: '失速：推杆减小迎角', say: 'Stall' });
  else if (w.valid && w.stall_caution) out.push({ id: 'alpha', level: 1, text: 'ALPHA', zh: '迎角接近失速' });
  if (w.valid && w.overspeed) out.push({ id: 'overspeed', level: 2, text: 'OVERSPEED', zh: '超速：带杆或开减速板', say: 'Overspeed' });
  if (hG < 60 && !gear.down_cmd && !(st.pw && !st.pw.glide)) out.push({ id: 'gear', level: 2, text: 'TOO LOW · GEAR', zh: '起落架没放！按 G', say: 'Too low. Gear' });
  const phi = Math.abs(a.phi ?? a.bank ?? 0);
  if (phi > 70 || (hG < 300 && phi > 35) || (hG < 50 && phi > 12)) out.push({ id: 'bank', level: hG < 50 ? 2 : 1, text: 'BANK ANGLE', zh: '坡度过大，改平', say: 'Bank angle' });
  if (hG < 12 && (a.theta ?? 0) > 13) out.push({ id: 'tail', level: 1, text: 'PITCH · TAIL STRIKE', zh: '俯仰过大，会擦尾' });
  if (hG < 600 && hG > 4 && a.air_valid !== false && !st.inc?.airdata_bad && (a.keas ?? 999) < 165) out.push({ id: 'slow', level: 1, text: 'AIRSPEED LOW', zh: '速度过低', say: 'Airspeed' });
  out.push(...sysWarnings(st), ...incWarnings(st, false), ...jetWarnings(st));
  if (g.reachable === false && !/A\/L|TOUCH|ROLL/.test(g.phase || '')) {
    out.push(g.energy_high ? { id: 'ehigh', level: 1, text: 'ENERGY HIGH', zh: '能量过高：开减速板、绕大圈' }
      : g.energy === 'turn' ? { id: 'eturn', level: 1, text: 'TURN LIMIT', zh: '速度太快，暂时转不回来' }
        : { id: 'elow', level: 1, text: 'ENERGY LOW', zh: '能量不足，可能飞不到跑道' });
  }
  return out.sort((x, y) => y.level - x.level);
}

/** jet ferry (sim/engines.py): engines lost, fuel, the cut point, take-off configuration */
function jetWarnings(st) {
  const p = st.pw, out = [];
  if (!p || !p.eng) return out;
  const e = p.eng, a = st.air || {}, gear = st.gear || {};
  const failed = e.failed.map((f, i) => (f ? i + 1 : 0)).filter(Boolean);
  if (failed.length && !p.glide) {
    out.push({ id: 'engfail', level: 2, text: `ENG ${failed.join(' ')} FAIL`, say: 'Engine failure',
      zh: st.status === 'TAKEOFF' && (a.keas ?? 0) < 150 ? '发动机失效：中止起飞 — 收油门（Shift+-），按住刹车 B' : `${failed.join('、')} 号发动机失效：蹬舵保持方向，继续爬升` });
  }
  if (p.cap > 0 && !p.glide && p.fuel < 1200) out.push({ id: 'jetfuel', level: p.fuel < 400 ? 2 : 1, text: 'FUEL LOW', zh: `燃油只剩 ${Math.round(p.fuel)} kg`, say: 'Fuel' });
  if (p.glide && e.run.some(Boolean) && st.status === 'FLIGHT') out.push({ id: 'cutnow', level: 1, text: 'ENGINE CUT', zh: '到关车点了：按两次 V 关车，转入滑翔进场', say: 'Cut engines' });
  // take-off configuration: power up on the runway with the speedbrake open
  if (st.status === 'TAKEOFF' && p.phase !== 'RTO' && !p.rto && e.run.some(Boolean) && gear.wow?.some(Boolean) && (p.cmd ?? 0) > 0.5 && (st.surf?.speedbrake ?? 0) > 5) {
    out.push({ id: 'tocfg', level: 2, text: 'TAKEOFF CONFIG', zh: '起飞形态不对：减速板开着，按 Z 收起', say: 'Takeoff config' });
  }
  // climb-out: speed decaying toward the stall with the gear still down
  if (!p.glide && st.status === 'FLIGHT' && (a.agl_gear ?? 1e9) < 300 && (a.keas ?? 999) < 205 && (a.vs ?? 0) > -5) {
    out.push({ id: 'climbslow', level: 1, text: 'CLIMB SPEED', zh: '爬升速度太低：推杆减小抬头，保持 230 kt 以上' });
  }
  return out;
}

/** engine sound: filtered noise (the roar) and a low tone (the spool), both following the thrust */
class EngineAudio {
  constructor(warn) { this.w = warn; this.n = null; }
  _build(c) {
    const len = Math.floor(c.sampleRate * 2), buf = c.createBuffer(1, len, c.sampleRate), d = buf.getChannelData(0);
    let b = 0;
    for (let i = 0; i < len; i++) { b = 0.97 * b + 0.03 * (Math.random() * 2 - 1); d[i] = b * 6; }       // brownish noise
    const src = c.createBufferSource(); src.buffer = buf; src.loop = true;
    const lp = c.createBiquadFilter(); lp.type = 'lowpass'; lp.frequency.value = 400; lp.Q.value = 0.7;
    const g = c.createGain(); g.gain.value = 0;
    src.connect(lp).connect(g).connect(c.destination); src.start();
    const osc = c.createOscillator(); osc.type = 'sawtooth'; osc.frequency.value = 60;
    const lp2 = c.createBiquadFilter(); lp2.type = 'lowpass'; lp2.frequency.value = 500;
    const g2 = c.createGain(); g2.gain.value = 0;
    osc.connect(lp2).connect(g2).connect(c.destination); osc.start();
    this.n = { src, lp, g, osc, lp2, g2 };
  }
  /** st: the state (null: silence); the loudness follows the spool, the pitch the spool and the thrust */
  update(st, paused = false, cockpit = false) {
    const c = this.w.ctx;
    if (!c || c.state !== 'running') return;
    const e = st?.pw?.eng, on = !!e && this.w.on && !paused;
    const n = on ? e.n.reduce((s, v) => s + v, 0) / (100 * e.n.length) : 0;
    if (!this.n) { if (!on || n < 0.01) return; this._build(c); }
    const t = c.currentTime, k = cockpit ? 0.45 : 1;
    this.n.g.gain.setTargetAtTime(on ? (0.04 + 0.22 * n) * k * Math.min(1, n * 8) : 0, t, 0.25);
    this.n.lp.frequency.setTargetAtTime(250 + 2600 * n * n, t, 0.3);
    this.n.osc.frequency.setTargetAtTime(45 + 160 * n, t, 0.4);
    this.n.g2.gain.setTargetAtTime(on ? 0.025 * n * k : 0, t, 0.25);
  }
}

/** consumables: hydraulic systems lost, APU tanks nearly dry, CG outside its limits */
function sysWarnings(st) {
  const s = st.sys, out = [];
  if (!s) return out;
  if (s.hyd === 0) out.push({ id: 'hyd0', level: 2, text: 'HYD FAIL', zh: '液压全失，舵面不动了：马上启动一台有油的 APU', say: 'Hydraulics' });
  else if (s.hyd === 1) out.push({ id: 'hyd1', level: 2, text: 'HYD PRESS LOW', zh: '只剩一套液压：舵面迟缓、刹车减半', say: 'Hydraulic pressure' });
  else if (s.hyd === 2) out.push({ id: 'hyd2', level: 1, text: 'HYD SYS', zh: '少了一套液压，舵面略慢' });
  const low = s.apu.map((a, i) => (a.on && !a.dead && a.min !== null && a.min < 0.6 ? i + 1 : 0)).filter(Boolean);
  if (low.length) out.push({ id: 'apufuel', level: 1, text: `APU ${low.join(' ')} FUEL`, zh: 'APU 燃料将尽', say: 'A P U fuel' });
  // incidents (sim/incidents.py): a leaking tank is isolated by shutting its unit down
  const leak = s.apu.map((a, i) => (a.leak ? i + 1 : 0)).filter(Boolean);
  if (leak.length) out.push({ id: 'apuleak', level: 1, text: `APU ${leak.join(' ')} LEAK`, zh: `燃料泄漏：关掉 APU ${leak.join('、')}（按 ${leak.map((n) => [8, 9, 0][n - 1]).join(' / ')}）隔离`, say: 'A P U leak' });
  const cg = s.cg && s.cg.state;
  if (cg && cg !== 'ok') {
    out.push({ id: 'cg', level: 1, text: `CG ${{ fwd: 'FWD', aft: 'AFT', left: 'LEFT', right: 'RIGHT' }[cg]}`,
      zh: { fwd: '重心偏前：排放前舱 J', aft: '重心偏后：排放后舱 K', left: '重心偏左：向右舱交输 .', right: '重心偏右：向左舱交输 ,' }[cg] });
  }
  return out;
}

/** incidents and airframe health (sim/incidents.py); ground: only what matters on the runway */
function incWarnings(st, ground) {
  const c = st.inc, out = [];
  if (!c) return out;
  const last = (id) => { for (let i = c.log.length - 1; i >= 0; i--) if (c.log[i].id === id) return c.log[i]; return null; };
  const bird = last('bird');
  if (!ground && bird && st.t - bird.t < 4) out.push({ id: 'bird', level: 2, text: 'BIRD STRIKE', zh: '鸟撞！稳住飞机，检查告警', say: 'Bird strike' });
  if (c.gear_fault) {
    out.push({ id: 'gearfault', level: 2, text: 'GEAR FAULT', say: 'Gear fault',
      zh: st.mode === 'MANUAL' ? '起落架卡在上锁：再按两次 G（收 → 放）重新放' : '起落架卡在上锁：备用释放 4 秒内放下' });
  }
  if (c.hull < 40) out.push({ id: 'hull', level: 2, text: 'HULL', zh: `机体严重受损（${Math.round(c.hull)}%）：别再拉大过载、别超速`, say: 'Structure' });
  if (c.tyre) {
    const sd = c.tyre === 'left' ? '左' : '右', other = c.tyre === 'left' ? '右' : '左';
    out.push({ id: 'tyre', level: 1, text: 'TYRE', zh: `${sd}主轮爆胎：向${other}蹬舵 ${c.tyre === 'left' ? 'E' : 'Q'} 保持中线，${sd}侧刹车失效` });
  }
  if (ground) return out;
  if (c.fd_lost) out.push({ id: 'fdfail', level: 1, text: 'FD FAIL', zh: '雷击：飞行指引暂时失效，保持姿态，十几秒后恢复' });
  if (c.airdata_bad) out.push({ id: 'airdata', level: 1, text: 'AIR DATA', zh: '大气数据探头受损：空速不可用，看高度、升降率和指引' });
  if (c.elevon !== null && c.elevon !== undefined) out.push({ id: 'elevon', level: 1, text: 'ELEVON', zh: `${ELEVON[c.elevon]}升降副翼作动器受损：操纵变迟钝，动作要柔和` });
  if (c.windshield) out.push({ id: 'windshield', level: 1, text: 'WINDSHIELD', zh: '风挡破裂：看不清就看仪表' });
  return out;
}

/** tones for the warnings (Web Audio oscillators, nothing kept between patterns) + voice call-outs */
class WarnAudio {
  constructor() { this.ctx = null; this.voice = true; this.next = 0; this.said = {}; }
  get on() { const s = document.querySelector('#sound'); return !s || s.checked; }
  /** call from a click / key press: browsers only start audio on a user gesture */
  unlock() {
    if (!this.ctx) { try { this.ctx = new (window.AudioContext || window.webkitAudioContext)(); } catch { this.ctx = null; } }
    if (this.ctx && this.ctx.state === 'suspended') this.ctx.resume();
  }
  _tone(t, f0, f1, dur, type = 'square', gain = 0.05) {
    const c = this.ctx, o = c.createOscillator(), gn = c.createGain();
    o.type = type; o.frequency.setValueAtTime(f0, t); if (f1 !== f0) o.frequency.linearRampToValueAtTime(f1, t + dur);
    gn.gain.setValueAtTime(0, t); gn.gain.linearRampToValueAtTime(gain, t + 0.008);
    gn.gain.setValueAtTime(gain, t + dur - 0.012); gn.gain.linearRampToValueAtTime(0, t + dur);
    o.connect(gn).connect(c.destination); o.start(t); o.stop(t + dur + 0.02);
    o.onended = () => { o.disconnect(); gn.disconnect(); };
  }
  /** one cycle of the sound for a warning id; returns its repeat period (s) */
  _pattern(id) {
    const t = this.ctx.currentTime + 0.02;
    switch (id) {
      case 'pullup': this._tone(t, 420, 900, 0.32, 'sawtooth', 0.07); this._tone(t + 0.4, 420, 900, 0.32, 'sawtooth', 0.07); return 1.25;
      case 'stall': for (let i = 0; i < 18; i++) this._tone(t + i * 0.04, 95, 80, 0.022, 'square', 0.09); return 0.95;    // stick shaker
      case 'overspeed': for (let i = 0; i < 9; i++) this._tone(t + i * 0.085, 1900, 1400, 0.018, 'square', 0.05); return 1.0;   // clacker
      case 'gear': this._tone(t, 310, 310, 0.55, 'square', 0.05); return 1.1;                                              // horn
      case 'chime': this._tone(t, 880, 880, 0.14, 'sine', 0.09); this._tone(t + 0.18, 660, 660, 0.22, 'sine', 0.09); return 0;
      default: this._tone(t, 760, 760, 0.16, 'square', 0.045); this._tone(t + 0.22, 980, 980, 0.16, 'square', 0.045); return 1.2;
    }
  }
  /** a hit on the airframe: a low thud (falling sine) under a short burst of filtered noise (the crack).
   *  heavy = bird strike, light = lightning (a sharper, brighter crack) */
  thump(heavy = true) {
    if (!this.ctx || this.ctx.state !== 'running' || !this.on) return;
    const c = this.ctx, t = c.currentTime + 0.01;
    if (heavy) {
      const o = c.createOscillator(), g = c.createGain();
      o.type = 'sine'; o.frequency.setValueAtTime(120, t); o.frequency.exponentialRampToValueAtTime(38, t + 0.35);
      g.gain.setValueAtTime(0, t); g.gain.linearRampToValueAtTime(0.5, t + 0.006); g.gain.exponentialRampToValueAtTime(0.001, t + 0.45);
      o.connect(g).connect(c.destination); o.start(t); o.stop(t + 0.5);
      o.onended = () => { o.disconnect(); g.disconnect(); };
    }
    const n = Math.floor(c.sampleRate * (heavy ? 0.18 : 0.3)), buf = c.createBuffer(1, n, c.sampleRate), d = buf.getChannelData(0);
    for (let i = 0; i < n; i++) d[i] = (Math.random() * 2 - 1) * (1 - i / n) ** (heavy ? 3 : 1.5);
    const s = c.createBufferSource(), f = c.createBiquadFilter(), g2 = c.createGain();
    s.buffer = buf; f.type = heavy ? 'lowpass' : 'highpass'; f.frequency.value = heavy ? 900 : 1200;
    g2.gain.value = heavy ? 0.35 : 0.25;
    s.connect(f).connect(g2).connect(c.destination); s.start(t);
    s.onended = () => { s.disconnect(); f.disconnect(); g2.disconnect(); };
  }
  say(text, urgent = false) {
    if (!this.voice || !this.on || !window.speechSynthesis) return;
    try {
      if (urgent) speechSynthesis.cancel();
      else if (speechSynthesis.speaking || speechSynthesis.pending) return;
      const u = new SpeechSynthesisUtterance(text);
      u.lang = 'en-US'; u.rate = 1.15; u.pitch = 0.9; u.volume = 0.9;
      speechSynthesis.speak(u);
    } catch { /* no speech engine */ }
  }
  /** per frame: list = evalWarnings() result; fresh = ids that appeared in this frame */
  update(list, fresh) {
    if (!this.ctx || this.ctx.state !== 'running' || !this.on) return;
    const now = this.ctx.currentTime;
    const top = list[0];
    if (fresh.some((x) => x.level === 1) && !(top && top.level === 2)) this._pattern('chime');
    for (const x of fresh) if (x.say) { this.say(x.say, x.level === 2); this.said[x.id] = now; }
    if (top && top.level === 2 && now >= this.next) {
      this.next = now + this._pattern(top.id);
      if (top.say && now - (this.said[top.id] || 0) > 3.2) { this.say(top.say, true); this.said[top.id] = now; }
    }
  }
  silence() { this.next = 0; try { window.speechSynthesis?.cancel(); } catch { /* */ } }
}

// ------------------------------------------------------------------------------------------ view
const html = String.raw;

export class FlightSim {
  /**
   * hooks: setMode(mode, send), setCam(name), applyEnv(set), setHud(on) -> previous, prepare(),
   *        clearEpisode(), zh(text), toast(text, level)
   */
  constructor({ root, button, link, hooks, world, terrain, sites = [], field = '', defaultField = field }) {
    this.root = root; this.link = link; this.hooks = hooks;
    this.world = world; this.terrain = terrain;
    // landing sites (shared/sites.json) and the one this page was built for; switching site reloads the page
    // (hooks.switchField), so everything below belongs to this one site
    this.sites = sites; this.field = field;
    this.site = sites.find((s) => s.id === field) || { id: field, places: [] };
    this.deps = departures(this.site);
    this.active = false;
    // route: departure (a departures() id), destination runway ('auto' = into the wind, or a runway end);
    // remembered per site (the default site keeps the keys it always had), the places and runway names differ
    this._key = (k) => `pl.fs.${k}${field !== defaultField ? '.' + field : ''}`;
    this.from = localStorage.getItem(this._key('from')) || 'approach';
    if (!this.deps.some((d) => d.id === this.from)) this.from = 'approach';
    this.rwy = localStorage.getItem(this._key('rwy')) || 'auto';
    if (this.rwy !== 'auto' && !(world?.runway?.ends || []).includes(this.rwy)) this.rwy = 'auto';
    try { this.pick = JSON.parse(localStorage.getItem(this._key('pick')) || 'null'); } catch { this.pick = null; }
    if (!Array.isArray(this.pick)) this.pick = null;
    if (this.from === 'pick' && !this.pick) this.from = 'approach';
    // jet ferry (sim/engines.py): the flight type and its departure ('local' = take off from the site's own runway)
    this.kind = { jet: 'jet', long: 'long' }[localStorage.getItem(this._key('kind'))] || 'glide';
    // long-haul routes between two sites (ui/longhaul.js): offered where the simulator can switch sites
    this.lhOk = sites.length > 1; this.defaultField = defaultField;
    if (this.kind === 'long' && !this.lhOk) this.kind = 'glide';
    this.lroute = localStorage.getItem('pl.fs.lroute') || 'pvg-edw';
    this.lhPlans = null; this._lhMap = { redraw: () => this._mapDraw() };
    this.lh = null;                    // the LongHaul controller (main.js)
    this._lhLeg2 = null;               // leg 2 of a long-haul route being flown: { route, carry } (startLongArrival)
    this.airports = (this.site.airports || []).map((a) => ({ ...a, rw: world?.geo ? airportRunway(a, world.geo) : null }));
    this.jfrom = localStorage.getItem(this._key('jfrom')) || 'local';
    if (this.jfrom !== 'local' && !this.airports.some((a) => a.id === this.jfrom)) this.jfrom = 'local';
    this._pwc = null; this._pwcKey = ''; this._pwcId = 0;
    this._cutArm = 0;
    link.onPwCheck = (m) => this.onPwCheck(m);
    this._check = null; this._checkId = 0; this._checkKey = '';
    this.env = 'keep';
    this.fuel = 'nominal';
    this.incLevel = 'off';             // incidents of the next flight (not remembered: every session starts calm)
    this.difficulty = localStorage.getItem('pl.fs.diff') || 'easy';
    if (!DIFFICULTIES.some((d) => d.id === this.difficulty)) this.difficulty = 'easy';
    this._lesson = false;              // the tutorial's flights: never any incidents
    this.cockpit = false;              // camera in the flight deck (main.js passes it every frame)
    // the flight panel folded to one line (mode, levers, cue): by default in the flight deck, where the full panel
    // would sit on the MDUs and the HUD already shows what its flight director and read-outs do; the player's own
    // choice is remembered per view (in the flight deck / outside).  null = that default
    // ('fold2': the default changed with the path law - folded also outside the flight deck - so choices
    // stored under the old key do not apply)
    const lsFold = (k) => ({ 1: true, 0: false }[localStorage.getItem('pl.fs.fold2.' + k)] ?? null);
    this.fold = { in: lsFold('in'), out: lsFold('out') };
    this._fold = null;
    this._incLast = -1; this._crackSeed = null;
    this.view = localStorage.getItem('pl.fs.view') || 'chase';
    this.audio = new WarnAudio();
    this.audio.voice = localStorage.getItem('pl.fs.voice') !== '0';
    this.engAudio = new EngineAudio(this.audio);
    this.warn = [];
    this._warnIds = new Set();
    this._ep = null; this._scored = false; this._finalT = 0; this._lastFt = null;
    this._build();
    button.addEventListener('click', () => (this.active ? this.toggleHelp(true) : this.open()));
    this.button = button;
  }

  _build() {
    this.root.innerHTML = html`
      <canvas id="fs-crack"></canvas>
      <div id="fs-impact"></div>
      <div id="fs-vignette"></div>
      <div id="fs-alert"><div class="fs-master"><b>MASTER</b><span></span></div><ul></ul></div>
      <div id="fs-panel" class="glass">
        <canvas id="fs-fd" width="344" height="118" title="飞行指引：琥珀色 = 制导建议，青色 = 你的指令，白色 = 飞机实际状态"></canvas>
        <div class="fs-side">
          <div class="fs-axes" title="自动驾驶通道：点一下或按键在自动和手动之间切换">
            <span data-c="mode" title="M：整机手动 ⇄ 自动驾驶"></span>${AXES.map((x) => `<button data-axis="${x.id}" title="${x.key}：${x.name}通道 自动 ⇄ 手动"><b>${x.name}</b><i></i></button>`).join('')}
          </div>
          <div class="fs-chips">
            <span data-c="hull" class="fs-hull" title="机体健康：过载、超速、擦地、硬着陆和意外都会扣"><em></em><s></s></span><span data-c="gear">起落架</span><span data-c="sb">减速板</span>
            <span data-c="chute">减速伞</span><span data-c="brake">刹车</span><button data-a="sys" class="fs-sysbtn" title="T：APU、液压、油舱、重心、舵面">系统</button>
          </div>
          <div class="fs-read">
            <div><label>空速</label><b data-r="keas">—</b><small>kt</small></div>
            <div><label>离地高度</label><b data-r="agl">—</b><small>m</small></div>
            <div><label>升降率</label><b data-r="vs">—</b><small>m/s</small></div>
            <div><label>距跑道</label><b data-r="rng">—</b><small>km</small></div>
          </div>
          <div class="fs-eng" id="fs-eng" title="油门（青 = 油门杆，白 = 发动机转速 N1，琥珀 = 自动油门 / 指引）、总推力、燃油"></div>
          <div class="fs-cue" id="fs-cue">—</div>
          <div class="fs-info" id="fs-info"></div>
          <div class="fs-btns">
            <button data-a="help" title="F1">按键说明</button><button data-a="mode" title="M">交给自动驾驶</button>
            <button data-a="restart" title="R">重飞</button><button data-a="menu">换航线</button><button data-a="exit">退出</button>
          </div>
        </div>
        <div class="fs-edge"><button data-a="pause" class="fs-menubtn" title="Esc：暂停，菜单里有重飞、换航线、按键说明、退出">❚❚</button><button data-a="fold" class="fs-foldbtn"></button></div>
      </div>
      <div id="fs-sys" class="glass">
        <h3>系统</h3>
        <h4>液压动力 <span class="dim">APU</span><em id="fs-sys-hyd"></em></h4>
        <div class="fs-apus">${[1, 2, 3].map((n) => `<div class="fs-apu" data-i="${n - 1}"><label>${n} 号</label><div class="fs-gauge"><i></i></div><b></b><button data-apu="${n - 1}" title="${[8, 9, 0][n - 1]}：关停 / 启动"></button></div>`).join('')}</div>
        <h4 class="fs-sec">配重 <span class="dim">剩余推进剂</span><em id="fs-mass"></em></h4>
        <div class="fs-tanks">
          <canvas id="fs-cg" width="96" height="96" title="重心位置：方框 = 允许范围，上 = 机头"></canvas>
          <div class="fs-tk">
            <div data-t="fwd"><label>前舱</label><div class="fs-gauge"><i></i></div><b></b></div>
            <div data-t="aft_l"><label>左后舱</label><div class="fs-gauge"><i></i></div><b></b></div>
            <div data-t="aft_r"><label>右后舱</label><div class="fs-gauge"><i></i></div><b></b></div>
          </div>
        </div>
        <div class="fs-valves">
          <button data-v="dump_fwd" title="J：把前舱的推进剂排到机外（再按一次停止）">排掉前舱 <kbd>J</kbd></button><button data-v="dump_aft" title="K：把两个后舱的推进剂排到机外（再按一次停止）">排掉后舱 <kbd>K</kbd></button>
          <button data-v="xl" title=",：把右后舱的推进剂抽到左后舱（再按一次关闭）">◀ 往左舱调 <kbd>,</kbd></button><button data-v="xr" title=".：把左后舱的推进剂抽到右后舱（再按一次关闭）">往右舱调 ▶ <kbd>.</kbd></button>
        </div>
        <div class="fs-jetsys" id="fs-jetsys"></div>
        <div class="fs-surf" title="舵面实际位置：升降副翼 左 / 右（内外侧平均，正 = 后缘向下），体襟翼（正 = 向下），方向舵，减速板">
          <div><label>升降副翼 左</label><b data-s="el"></b></div><div><label>右</label><b data-s="er"></b></div>
          <div><label>体襟翼</label><b data-s="bf"></b></div><div><label>方向舵</label><b data-s="rud"></b></div>
          <div><label>减速板</label><b data-s="sb"></b></div>
        </div>
      </div>
      <div id="fs-help" class="glass"><h3>手动驾驶 <span class="dim">按键</span></h3>
        <table>${KEYS.map(([k, t]) => `<tr><td><kbd>${k}</kbd></td><td>${t}</td></tr>`).join('')}</table>
        <table class="fs-jetkeys"><tr><th colspan="2">喷气转场</th></tr>${JET_KEYS.map(([k, t]) => `<tr><td><kbd>${k}</kbd></td><td>${t}</td></tr>`).join('')}</table>
        <p class="note"><b>轻松 / 标准</b>：推拉杆直接移动窗外的<b>绿色圆圈</b>（飞机正飞向哪里），松杆保持；压杆改变坡度。想按规划的航迹回到跑道，把圆圈套进<b>琥珀色菱形</b>就行 — 不套也可以，雷达上的<b>虚线</b>是还滑得到的范围，跑道在圈里就来得及。失速、超速和撞地由系统拦着。<br><b>真实</b>：推拉杆改变<b>迎角</b>指令，没有保护；展开面板（▴），让青色标记对准琥珀色指引。</p>
      </div>
      <div id="fs-start" class="fs-modal"><div class="fs-box glass">
        <button class="fs-x" data-a="close" title="Esc">✕</button>
        <div class="fs-kindrow"><h2>模拟飞行</h2><span class="fs-seg fs-kind" id="fs-kind"><button data-id="glide" title="航天飞机的真实返场：没有发动机，从高空滑翔回来">无动力返场</button><button data-id="jet" title="假想：仿照苏联暴风雪号的大气层试验机 BTS-002，装四台涡喷发动机，从附近机场自己起飞，飞到着陆场上空关车，再滑翔进场着陆">喷气转场</button>${this.lhOk ? '<button data-id="long" title="喷气转场的跨洲版：在一个着陆场起飞爬升，跨洋巡航按时间压缩（沿途空中加油），到另一个着陆场进场着陆">长线航程</button>' : ''}</span>
          <span class="fs-kindnote dim" id="fs-kindnote"></span></div>
        <div class="fs-route">
          <canvas id="fs-map" title="点一下地图：从那里出发"></canvas>
          <div class="fs-rside">
            <div class="fs-deps" id="fs-dep">${['五边', '近场', '远场', '自选'].map((g) => `<label>${g}</label><div>${this.deps.filter((d) => d.group === g).map((d) => `<button data-id="${d.id}" title="${d.desc}"><b>${d.name}</b><em></em></button>`).join('')}</div>`).join('')}</div>
            <div class="fs-deps fs-jdeps" id="fs-jdep"><label>本场</label><div><button data-id="local" title="从着陆场自己的跑道起飞，飞一圈回来"><b>本场起落</b><em></em></button></div>
              <label>机场</label><div>${this.airports.map((a) => `<button data-id="${a.id}" title="${a.desc_zh || ''}"><b>${a.name_zh}</b><em></em></button>`).join('') || '<span class="dim">这个着陆场附近没有可用的机场</span>'}</div></div>
            <div class="fs-deps fs-ldeps" id="fs-ldep"></div>
            <div class="fs-dest"><span class="fs-lbl">目的地</span><span class="fs-seg fs-sites" id="fs-site">${(this.sites.length ? this.sites : [this.site]).map((x) => `<button data-id="${x.id}" title="${x.name_zh || x.name || x.id}${x.id === this.field ? '（当前着陆场）' : '：切换后重新载入场景，再接着选航线'}">${x.short_zh || x.name_zh || x.id}</button>`).join('')}</span>
              <b id="fs-dest-name" class="fs-lbl"></b><span class="fs-seg" id="fs-rwy"><button data-id="auto" title="由制导按风向选：顶风的一头">自动（顶风）</button>${(this.world?.runway?.ends || []).map((e) => `<button data-id="${e}">${e}</button>`).join('')}</span></div>
            <div class="fs-rinfo" id="fs-rinfo"></div>
          </div>
        </div>
        <div class="fs-pick">
          <label>配载</label><div class="fs-envs fs-fuels" id="fs-fuel">${FUELS.map((e) => `<button data-id="${e.id}" title="${e.desc}"><b>${e.name}</b></button>`).join('')}</div><em id="fs-fuel-desc"></em>
          <label>环境</label><div class="fs-envs" id="fs-env">${ENVS.map((e) => `<button data-id="${e.id}" title="${e.desc}"><b>${e.name}</b></button>`).join('')}</div><em id="fs-env-desc"></em>
        </div>
        <div class="fs-opts">
          <span class="fs-optg" title="操纵辅助和评分的严格程度"><span class="fs-lbl">难度</span><span class="fs-seg" id="fs-diff">${DIFFICULTIES.map((e) => `<button data-id="${e.id}" title="${e.desc}">${e.name}</button>`).join('')}</span></span>
          <span class="fs-optg" title="飞行中的意外：鸟撞、雷击、APU 故障、燃料泄漏、起落架卡住、爆胎"><span class="fs-lbl">意外情况</span><span class="fs-seg" id="fs-inc">${INC_LEVELS.map((e) => `<button data-id="${e.id}" title="${e.desc}">${e.name}</button>`).join('')}</span></span>
          <label>起始视角 <select id="fs-view"><option value="chase">机外追随</option><option value="cockpit">驾驶舱</option></select></label>
          <label><input type="checkbox" id="fs-voice"> 语音告警和高度播报（英文）</label>
        </div>
        <div class="fs-go"><span class="fs-hint dim">按键说明起飞后会显示几秒，飞行中按 <kbd>F1</kbd> 再看</span><button data-a="tutorial" title="第一次飞？一步步带你完成一次进近着陆">新手教程</button><button class="accent" data-a="start">开始飞行 <kbd>Enter</kbd></button></div>
      </div></div>
      <div id="fs-pause" class="fs-modal"><div class="fs-box glass">
        <div class="fs-phead"><span class="fs-picon"><svg viewBox="0 0 18 18"><rect x="3.5" y="2.5" width="4" height="13" rx="1.4"/><rect x="10.5" y="2.5" width="4" height="13" rx="1.4"/></svg></span><h2>已暂停</h2><p>飞行停在这一刻，继续时从这里接着飞</p></div>
        <div class="fs-pmenu">
          <button class="accent fs-pmain" data-a="resume">继续飞行 <kbd>Esc</kbd></button>
          <div class="fs-pgroup">
            <button data-a="restart">重飞 <kbd>R</kbd></button>
            <button data-a="menu">换航线</button>
            <button data-a="help">按键说明 <kbd>F1</kbd></button>
            <button data-a="tutorial">新手教程</button>
          </div>
          <div class="fs-pgroup"><button class="fs-pexit" data-a="exit">退出模拟飞行</button></div>
        </div>
      </div></div>
      <div id="fs-score" class="fs-modal"><div class="fs-box glass"><div id="fs-score-body"></div>
        <div class="fs-go"><button class="accent" data-a="restart">再飞一次 <kbd>R</kbd></button><button data-a="replay" title="从接地前 20 秒起回放这次飞行，可以换任意视角">看回放</button><button data-a="menu">换航线</button><button data-a="closescore">关闭</button></div>
      </div></div>`;
    const q = (s) => this.root.querySelector(s);
    this.el = { vignette: q('#fs-vignette'), alert: q('#fs-alert'), alertList: q('#fs-alert ul'), master: q('.fs-master'), panel: q('#fs-panel'),
      fd: q('#fs-fd'), cue: q('#fs-cue'), info: q('#fs-info'), help: q('#fs-help'), start: q('#fs-start'), score: q('#fs-score'), scoreBody: q('#fs-score-body'),
      pause: q('#fs-pause') };
    this.chips = Object.fromEntries([...this.root.querySelectorAll('.fs-chips [data-c]')].map((e) => [e.dataset.c, e]));
    this.el.sys = q('#fs-sys'); this.el.sysHyd = q('#fs-sys-hyd'); this.el.cg = q('#fs-cg'); this.el.mass = q('#fs-mass');
    this.apuRows = [...this.root.querySelectorAll('.fs-apu')].map((r) => ({ bar: r.querySelector('i'), val: r.querySelector('b'), btn: r.querySelector('button') }));
    this.tankRows = Object.fromEntries([...this.root.querySelectorAll('.fs-tk [data-t]')].map((r) => [r.dataset.t, { bar: r.querySelector('i'), val: r.querySelector('b') }]));
    this.valves = Object.fromEntries([...this.root.querySelectorAll('.fs-valves [data-v]')].map((b) => [b.dataset.v, b]));
    this.reads = Object.fromEntries([...this.root.querySelectorAll('.fs-read [data-r]')].map((e) => [e.dataset.r, e]));
    this.chips.mode = q('.fs-axes [data-c="mode"]');
    this.axisBtns = Object.fromEntries([...this.root.querySelectorAll('.fs-axes [data-axis]')].map((b) => [b.dataset.axis, b]));
    this.surfReads = Object.fromEntries([...this.root.querySelectorAll('.fs-surf [data-s]')].map((e) => [e.dataset.s, e]));
    this.el.crack = q('#fs-crack'); this.el.impact = q('#fs-impact');
    addEventListener('resize', () => { if (this._crackSeed !== null) this._drawCrack(this._crackSeed, this._crackPt); });
    this.modeBtn = q('.fs-btns [data-a="mode"]');
    this.foldBtn = q('.fs-foldbtn');
    this.sysBtn = q('.fs-sysbtn');
    const dpr = Math.min(devicePixelRatio || 1, 2);
    this.el.fd.width = 344 * dpr; this.el.fd.height = 118 * dpr; this.fdDpr = dpr;
    this.root.addEventListener('click', (e) => {
      const b = e.target.closest('button'); if (!b) return;
      if (b.closest('#fs-dep')) {
        if (b.dataset.id === 'pick' && !this.pick) { this.hooks.toast('在左边的地图上点一下，选一个出发位置'); return; }
        this.from = b.dataset.id; this._syncDialog(); return;
      }
      if (b.closest('#fs-jdep')) { this.jfrom = b.dataset.id; this._syncDialog(); return; }
      if (b.closest('#fs-ldep')) { this.lroute = b.dataset.id; localStorage.setItem('pl.fs.lroute', this.lroute); this._syncDialog(); return; }
      if (b.parentElement.id === 'fs-kind') { this.kind = b.dataset.id; this._checkKey = ''; this._syncDialog(); return; }
      if (b.parentElement.id === 'fs-rwy') { this.rwy = b.dataset.id; this._syncDialog(); return; }
      if (b.parentElement.id === 'fs-site') { if (b.dataset.id !== this.field) this.hooks.switchField?.(b.dataset.id); return; }
      if (b.parentElement.id === 'fs-env') { this.env = b.dataset.id; this._syncDialog(); return; }
      if (b.parentElement.id === 'fs-fuel') { this.fuel = b.dataset.id; this._syncDialog(); return; }
      if (b.parentElement.id === 'fs-inc') { this.incLevel = b.dataset.id; this._syncDialog(); return; }
      if (b.parentElement.id === 'fs-diff') {
        this.difficulty = b.dataset.id; localStorage.setItem('pl.fs.diff', this.difficulty);
        this.hooks.toast(DIFFICULTIES.find((d) => d.id === this.difficulty).desc);
        this._syncDialog(); return;
      }
      if (b.dataset.axis) { this._axis(b.dataset.axis); b.blur(); return; }
      if (b.dataset.apu) { this._apu(+b.dataset.apu); b.blur(); return; }
      if (b.dataset.v) { this._valve(b.dataset.v); b.blur(); return; }
      const a = b.dataset.a;
      if (a === 'pause') { this.pause(); b.blur(); return; }
      if (b.closest('#fs-pause')) this.pause(false);        // every item of the Esc menu lets the flight go on
      if (a === 'start') this.start();
      else if (a === 'tutorial') { this.close(); this.hooks.tutorial?.(); }
      else if (a === 'close') this.close();
      else if (a === 'restart') this.restart();
      else if (a === 'menu') this.open();
      else if (a === 'exit') this.exit();
      else if (a === 'help') this.toggleHelp();
      else if (a === 'mode') this.toggleMode();
      else if (a === 'sys') document.body.classList.toggle('fs-sys');
      else if (a === 'fold') this.toggleFold();
      else if (a === 'closescore') this.el.score.classList.remove('on');
      else if (a === 'replay') { this.el.score.classList.remove('on'); this.hooks.replay?.(this._report); }
      b.blur();
    });
    this.el.map = q('#fs-map'); this.el.rinfo = q('#fs-rinfo');
    // the site's buttons already name it: only "runway" here, the full name as a tooltip (one line instead of two)
    q('#fs-dest-name').textContent = '跑道';
    q('#fs-dest-name').title = this.site.name_zh || this.world?.geo?.name || '';
    this.depBtns = [...this.root.querySelectorAll('#fs-dep button')];
    this._mapInit();
    q('#fs-view').value = this.view;
    q('#fs-view').addEventListener('change', (e) => { this.view = e.target.value; localStorage.setItem('pl.fs.view', this.view); });
    q('#fs-voice').checked = this.audio.voice;
    q('#fs-voice').addEventListener('change', (e) => { this.audio.voice = e.target.checked; localStorage.setItem('pl.fs.voice', e.target.checked ? '1' : '0'); });
    this._syncDialog();
  }

  _syncDialog() {
    this.depBtns.forEach((b) => {
      b.classList.toggle('on', b.dataset.id === this.from);
      const d = this.deps.find((x) => x.id === b.dataset.id), g = this._geom(d);
      b.querySelector('em').textContent = g ? `${COMPASS[Math.round(g.brg / 45) % 8]} ${Math.round(g.dist / 1000)} km` : d.level || '';
    });
    const jet = this.kind === 'jet', long = this.kind === 'long';
    this.el.start.classList.toggle('jet', jet);
    this.el.start.classList.toggle('long', long);
    this.root.querySelectorAll('#fs-kind button').forEach((b) => b.classList.toggle('on', b.dataset.id === this.kind));
    this.root.querySelector('#fs-kindnote').textContent = long
      ? '同一架喷气轨道器飞跨洲航线：起飞爬升和进场着陆真飞，中间的跨洋巡航按时间压缩'
      : jet ? '假想机型：仿暴风雪号 BTS-002 装四台喷气发动机，自己起飞，到场上空关车后滑翔着陆'
        : '航天飞机的真实返场：没有发动机，一次进场的机会';
    if (long) this._lhButtons();
    this.root.querySelectorAll('#fs-jdep button').forEach((b) => {
      b.classList.toggle('on', b.dataset.id === this.jfrom);
      const a = this.airports.find((x) => x.id === b.dataset.id), r = a?.rw;
      b.querySelector('em').textContent = r ? `${COMPASS[Math.round(((Math.atan2(r.center_en[0], r.center_en[1]) / D2R + 360) % 360) / 45) % 8]} ${Math.round(Math.hypot(...r.center_en) / 1000)} km · ${(a.length / 1000).toFixed(1)} km` : b.dataset.id === 'local' ? `${((this.world?.runway?.length || 0) / 1000).toFixed(1)} km` : '';
    });
    this.root.querySelectorAll('#fs-rwy button').forEach((b) => b.classList.toggle('on', b.dataset.id === this.rwy));
    this.root.querySelectorAll('#fs-site button').forEach((b) => b.classList.toggle('on', b.dataset.id === this.field));
    this._routeCheck();
    this._routeInfo();
    this._mapDraw();
    this.root.querySelectorAll('#fs-env button').forEach((b) => b.classList.toggle('on', b.dataset.id === this.env));
    this.root.querySelectorAll('#fs-fuel button').forEach((b) => b.classList.toggle('on', b.dataset.id === this.fuel));
    this.root.querySelector('#fs-env-desc').textContent = (ENVS.find((e) => e.id === this.env) || {}).desc || '';
    this.root.querySelector('#fs-fuel-desc').textContent = (FUELS.find((e) => e.id === this.fuel) || {}).desc || '';
    this.root.querySelectorAll('#fs-inc button').forEach((b) => b.classList.toggle('on', b.dataset.id === this.incLevel));
    this.root.querySelectorAll('#fs-diff button').forEach((b) => b.classList.toggle('on', b.dataset.id === this.difficulty));
  }

  get dialogOpen() { return this.el.start.classList.contains('on'); }
  open() { this.el.score.classList.remove('on'); this.el.start.classList.add('on'); this._checkKey = ''; this._syncDialog(); }
  close() { this.el.start.classList.remove('on'); }
  toggleHelp(on) { this.el.help.classList.toggle('on', on); }
  get pauseOpen() { return this.el.pause.classList.contains('on'); }
  /** the Esc menu: the flight is held while it is up, and goes on afterwards if it was running before */
  pause(on = !this.pauseOpen) {
    if (on === this.pauseOpen || (on && !this.active)) return;
    this.el.pause.classList.toggle('on', on);
    if (on) {
      this._pauseHeld = !this.link.latest?.paused;
      this.link.send({ type: 'sim', action: 'pause' });
      this.audio.silence();
    } else if (this._pauseHeld) { this._pauseHeld = false; this.link.send({ type: 'sim', action: 'resume' }); }
  }
  /** fold / unfold the flight panel in the view flown now (remembered for that view) */
  toggleFold() {
    const k = this.cockpit ? 'in' : 'out';
    this.fold[k] = !this._fold;
    localStorage.setItem('pl.fs.fold2.' + k, this.fold[k] ? '1' : '0');
  }
  /** per frame: the panel's shape for this view.  The lesson spotlights parts of the full panel, and the phone
   *  layout has its own compact panel: both stay unfolded */
  _syncFold(cockpit) {
    // (unless the pilot chose: folded in the flight deck, and wherever the stick flies the path - the diamond in
    // the view is the guidance there; the 'real' level's angle-of-attack law needs the instrument)
    const fold = !this._lesson && !PHONE_MQ.matches && (this.fold[cockpit ? 'in' : 'out'] ?? (cockpit || this.difficulty !== 'real'));
    if (fold === this._fold) return;
    this._fold = fold;
    document.body.classList.toggle('fs-fold', fold);
    this.foldBtn.textContent = fold ? '▴' : '▾';
    this.foldBtn.title = fold ? '展开面板（飞行指引、读数、按钮）' : '收成一行，不挡仪表和视野';
  }

  // ------------------------------------------------------------------ route
  _dep() { return this.deps.find((d) => d.id === this.from) || this.deps[0]; }
  /** E / N (m), distance (m) and bearing from the runway (deg true) of a departure with a position */
  _geom(d) {
    let en = null;
    if (d.id === 'pick') en = this.pick;
    else if (d.lat !== undefined && this.world?.geo) en = geoToEN(d.lat, d.lon, this.world.geo);
    if (!en) return null;
    return { e: en[0], n: en[1], dist: Math.hypot(en[0], en[1]), brg: (Math.atan2(en[0], en[1]) / D2R + 360) % 360 };
  }
  _spawn(g) { return { e: Math.round(g.e), n: Math.round(g.n), alt: 'auto', heading_deg: 'runway', gamma_deg: -8 }; }
  /** the simulator's reset fields for the route in the dialog */
  _resetMsg() {
    if (this._lhLeg2 && !this._lesson) {
      // long haul leg 2: from the entry point of this site's map (the cruise leg 1 handed over)
      return { powered: { longhaul: { route: this._lhLeg2.route, leg: 2, carry: this._lhLeg2.carry } }, rwy: this.rwy === 'auto' ? 'wind' : this.rwy, minutes: 16 };
    }
    if (this.kind === 'long' && !this._lesson) return { powered: { longhaul: this.lroute }, rwy: 'wind', minutes: 20 };
    if (this.kind === 'jet' && !this._lesson) {
      const c = this._pwc && this._pwc.key === this._routeKey() ? this._pwc : null;
      return { powered: { airport: this.jfrom }, rwy: this.rwy === 'auto' ? 'wind' : this.rwy, minutes: c ? c.eta / 60 : 15 };
    }
    const d = this._dep(), g = this._geom(d);
    // the lesson always lands into the wind, whatever the dialog last had
    const rwy = this.rwy === 'auto' || this._lesson ? 'wind' : this.rwy;
    if (!g) return { ...d.reset, rwy, minutes: d.minutes };
    // flight time: the simulator's estimate for this route when it has answered, else from the distance
    const eta = this._check && this._check.key === this._routeKey() ? this._check.eta : null;
    return { scenario: 'custom', rwy, spawn: this._spawn(g), minutes: eta ? eta / 60 : 2.5 + g.dist / 14000 };
  }
  _routeKey() {
    if (this.kind === 'long') return 'long';
    if (this.kind === 'jet') return `jet|${this.jfrom}|${this.rwy}`;
    return `${this.from}|${this.rwy}|${this.from === 'pick' && this.pick ? this.pick.join(',') : ''}`;
  }
  /** ask the simulator what this route starts like (altitude, speed, runway, HAC, flight time) */
  _routeCheck() {
    const key = this._routeKey();
    if (key === this._checkKey) return;
    this._checkKey = key;
    if (this.kind === 'long') {
      // long-haul routes: the simulator plans them all at once (sim/longhaul.py)
      if (!this.link.connected) return;
      this._pwcId += 1;
      this.link.send({ type: 'sim', action: 'pw_check', id: `fs:${this._pwcId}:${key}`, powered: { longhaul: '*' } });
      return;
    }
    if (this.kind === 'jet') {
      // powered route: the simulator lays it out (take-off runway, cruise altitude, distance, time, fuel)
      if (!this.link.connected) { this._pwc = null; return; }
      this._pwcId += 1;
      this.link.send({ type: 'sim', action: 'pw_check', id: `fs:${this._pwcId}:${key}`, rwy: this.rwy === 'auto' ? 'wind' : this.rwy, powered: { airport: this.jfrom } });
      return;
    }
    const g = this._geom(this._dep());
    if (!g || !this.link.connected) { this._check = null; return; }
    if (this._check && this._check.key !== key) this._check = null;
    this._checkId += 1;
    this.link.send({ type: 'sim', action: 'spawn_check', id: `fs:${this._checkId}:${key}`, rwy: this.rwy === 'auto' ? 'wind' : this.rwy, spawn: this._spawn(g) });
  }
  /** spawn_check answers (net.js); returns true when the answer was for this dialog */
  onCheck(m) {
    if (typeof m.id !== 'string' || !m.id.startsWith('fs:')) return false;
    const key = m.id.split(':').slice(2).join(':');
    if (key === this._routeKey()) { this._check = { ...m, key }; this._routeInfo(); this._mapDraw(); }
    return true;
  }
  /** pw_check answers (net.js) */
  onPwCheck(m) {
    if (typeof m.id !== 'string' || !m.id.startsWith('fs:')) return;
    const key = m.id.split(':').slice(2).join(':');
    if (m.lh) {
      if (m.routes) { this.lhPlans = m.routes; this._lhHtml = null; }
      if (this.kind === 'long') { this._lhButtons(); this._routeInfo(); this._mapDraw(); }
      return;
    }
    if (key === this._routeKey()) { this._pwc = { ...m, key }; this._routeInfo(); this._mapDraw(); }
  }
  // ------------------------------------------------------------------ long-haul routes (ui/longhaul.js)
  _lhPlan() { return (this.lhPlans || []).find((p) => p.route === this.lroute) || null; }
  _lhSite(id) { const s = this.sites.find((x) => x.id === id); return s ? s.short_zh || s.name_zh || id : id; }
  _lhButtons() {
    const el = this.root.querySelector('#fs-ldep');
    if (!this.lhPlans) { if (!this._lhHtml) el.innerHTML = `<span class="dim">${this.link.connected ? '正在读取航线…' : '长线航程需要连接 Python 仿真后端'}</span>`; return; }
    if (!this.lhPlans.some((p) => p.route === this.lroute) && this.lhPlans.length) this.lroute = this.lhPlans[0].route;
    if (!this._lhHtml) { this._lhHtml = routeButtons(this.lhPlans); el.innerHTML = this._lhHtml; }
    el.querySelectorAll('button').forEach((b) => b.classList.toggle('on', b.dataset.id === this.lroute));
  }
  /** what leg 2 of a crossing takes over from this page (the dialog's choices) */
  lhSettings() { return { fuel: this.fuel, incLevel: this.incLevel, view: this.view, rwy: this.rwy }; }
  /** leg 1 over: the crossing screen covers the flight */
  lhSuspend() { this.audio.silence(); this.engAudio.update(null); this.pause(false); this.el.score.classList.remove('on'); }
  /** leg 2 of a long-haul route (ui/longhaul.js, after the crossing): the flight goes on from the entry point */
  startLongArrival(s) {
    const set = s.settings || {};
    if (set.fuel) this.fuel = set.fuel;
    if (set.incLevel) this.incLevel = set.incLevel;
    if (set.view) this.view = set.view;
    this.kind = 'long'; this.lroute = s.route;
    this._lhLeg2 = { route: s.route, carry: { cruise: s.cruise, leg1: s.leg1 }, name: s.name };
    this.start({ lhLeg2: true });
    this.hooks.toast(`${s.to_zh}到了：${fmtKm(s.cruise.dist)} km 的跨洋巡航飞了 ${fmtH(s.cruise.time)}，空中加油 ${s.cruise.n_refuel} 次。从这里接着飞进场`, 'info', 9000);
  }
  _jdepName() {
    if (this.jfrom === 'local') return `${this.site.short_zh || this.site.name_zh || ''}本场`;
    return (this.airports.find((a) => a.id === this.jfrom) || {}).name_zh || this.jfrom;
  }
  _routeName() {
    if (this._lhLeg2 && !this._lesson) return `长线航程：${this._lhLeg2.name}`;
    if (this.kind === 'long' && !this._lesson) return `长线航程：${this._lhPlan()?.name_zh || this.lroute}`;
    if (this.kind === 'jet' && !this._lesson) {
      const c = this._pwc && this._pwc.key === this._routeKey() ? this._pwc : null;
      const rwy = this.rwy !== 'auto' ? this.rwy : c ? c.dest : null;
      return `喷气转场：${this._jdepName()}${c ? ` ${c.end} 号跑道` : ''} → ${this.site.short_zh || this.site.name_zh || ''}${rwy ? ` ${rwy} 号跑道` : ''}`;
    }
    const d = this._dep(), c = this._check && this._check.key === this._routeKey() ? this._check : null;
    const rwy = this.rwy !== 'auto' ? this.rwy : c ? c.rwy : null;
    return `${d.id === 'pick' ? '自选位置' : d.name} → ${this.site.short_zh || this.site.name_zh || ''}${rwy ? ` ${rwy} 号跑道` : ''}`;
  }
  _routeInfo() {
    if (this.kind === 'long') {
      const p = this._lhPlan();
      this.el.rinfo.innerHTML = `<b>${this._routeName()}</b>` + (p ? lhRouteInfo(p, this.field, (id) => this._lhSite(id)) : `<em>${this.link.connected ? '正在计算航线…' : '离线预览'}</em>`) + this._bestHtml();
      return;
    }
    if (this.kind === 'jet') { this._jetInfo(); return; }
    const d = this._dep(), g = this._geom(d), el = this.el.rinfo;
    const c = this._check && this._check.key === this._routeKey() ? this._check : null;
    let h = `<b>${this._routeName()}</b>`;
    if (!g) h += `<em>${d.level}${d.minutes ? ` · 约 ${d.minutes < 1.5 ? '20 秒' : d.minutes < 3 ? '70 秒' : '4–6 分钟'}` : ''}</em><span>${d.desc}</span>`;
    else {
      const where = `跑道${COMPASS[Math.round(g.brg / 45) % 8]}面 ${(g.dist / 1000).toFixed(0)} km`;
      if (c) {
        const min = c.eta / 60, how = c.loops ? `绕对准锥 ${c.loops + 1} 圈` : `${c.side > 0 ? '右' : '左'}转绕对准锥`;
        h += `<em>${min < 4.5 ? '进阶' : '完整'} · 约 ${Math.round(min)} 分钟</em>`
          + `<span>${where}，起始高度 <b>${(c.pos[2] / 1000).toFixed(0)} km</b>、Mach <b>${c.mach0.toFixed(1)}</b>；航程 ${(c.track / 1000 + 10).toFixed(0)} km，${how}后对正 ${c.rwy} 号跑道。</span>`
          + (c.reachable ? '' : '<span class="bad">这个位置在现在的风里能量不够，到不了跑道：换近一点的出发地。</span>');
      } else h += `<em>${this.link.connected ? '正在计算航线…' : '离线预览'}</em><span>${where}。</span>`;
      h += `<span class="dim">${d.desc}</span>`;
    }
    el.innerHTML = h + this._bestHtml();
  }
  /** the route dialog's line with the personal record of the selected route at the selected difficulty */
  _bestHtml() {
    const r = this._records()[this._recordKey()];
    return r && r.n ? `<span class="fs-rbest">${r.best >= 0 ? `个人最好 <b>${r.grade} · ${r.best} 分</b>` : '还没有成功落地'}（手动 ${r.n} 次）</span>` : '';
  }

  // map of the world's real land cover with the departure places; a click picks a place or a free position
  _mapInit() {
    const cv = this.el.map, dpr = Math.min(devicePixelRatio || 1, 2);
    cv.width = cv.height = MAP_PX * dpr; this.mapDpr = dpr;
    const at = (ev) => {
      const r = cv.getBoundingClientRect(), ext = this.world?.map?.extent || 204800;
      const x = (ev.clientX - r.left) / r.width, y = (ev.clientY - r.top) / r.height;
      const en = [(x - 0.5) * ext, (0.5 - y) * ext];
      // a place within a few pixels wins over the free position
      let best = null;
      for (const d of this.deps) {
        const g = d.id !== 'pick' && this._geom(d); if (!g) continue;
        const px = Math.hypot(g.e - en[0], g.n - en[1]) / ext * r.width;
        if (px < 9 && (!best || px < best.px)) best = { d, px };
      }
      return { en, place: best && best.d };
    };
    cv.addEventListener('mousemove', (ev) => { const h = at(ev).place; if ((h && h.id) !== this._hover) { this._hover = h && h.id; this._mapDraw(); } });
    cv.addEventListener('mouseleave', () => { if (this._hover) { this._hover = null; this._mapDraw(); } });
    cv.addEventListener('click', (ev) => {
      if (this.kind === 'long') return;
      if (this.kind === 'jet') {
        const r = cv.getBoundingClientRect(), ext = this.world?.map?.extent || 204800;
        const en = [((ev.clientX - r.left) / r.width - 0.5) * ext, (0.5 - (ev.clientY - r.top) / r.height) * ext];
        let best = null;
        for (const a of [{ id: 'local', rw: { center_en: this.world?.runway?.center_en || [0, 0] } }, ...this.airports]) {
          if (!a.rw) continue;
          const px = Math.hypot(a.rw.center_en[0] - en[0], a.rw.center_en[1] - en[1]) / ext * r.width;
          if (px < 12 && (!best || px < best.px)) best = { id: a.id, px };
        }
        if (best) { this.jfrom = best.id; this._syncDialog(); }
        return;
      }
      const { en, place } = at(ev);
      if (place) this.from = place.id;
      else {
        // not on top of the runway (nothing to fly) and inside the map the simulator can spawn in
        const ext = this.world?.map?.extent || 204800, lim = ext / 2 - 4000, d = Math.hypot(en[0], en[1]);
        if (d < 6000) return;
        this.pick = [Math.round(clamp(en[0], -lim, lim)), Math.round(clamp(en[1], -lim, lim))];
        localStorage.setItem(this._key('pick'), JSON.stringify(this.pick));
        this.from = 'pick';
      }
      this._syncDialog();
    });
  }
  /** land cover -> a small picture, once (worldgen channels: R forest, G farmland, B urban, A water depth) */
  _mapBase() {
    // (built again once the satellite imagery's sea colour is known: the sea under the imagery matches it)
    const sea = this.hooks.sat?.()?.sea || null;
    if (this._mapImg !== undefined && this._mapSea === !!sea) return this._mapImg;
    this._mapSea = !!sea;
    const t = this.terrain, S = this.el.map.width;
    if (!t || !t.landcover) return (this._mapImg = null);
    const img = new ImageData(S, S), px = img.data, lc = t.landcover, n = t.size;
    const mix = (c, k, r, g, b) => { c[0] += (r - c[0]) * k; c[1] += (g - c[1]) * k; c[2] += (b - c[2]) * k; };
    // desert sites: dry scrub instead of meadow, and the ground layer's bare soil and lakebed / gypsum crust
    const gd = this.world?.ground ? t.ground : null, base = gd ? [96, 90, 68] : [58, 74, 60];
    // the open sea carries no land-cover water depth: there the height (below sea level) says it is water
    const ext = t.extent || this.world?.map?.extent || 204800, below = (x, y) => !!t.heightAt && t.heightAt(((x + 0.5) / S - 0.5) * ext, (0.5 - (y + 0.5) / S) * ext) < 0;
    for (let y = 0; y < S; y++) {
      const ty = Math.min(n - 1, Math.floor((1 - (y + 0.5) / S) * n));         // row 0 of the data is south
      for (let x = 0; x < S; x++) {
        const o = (ty * n + Math.min(n - 1, Math.floor((x + 0.5) / S * n))) * 4, c = [...base];
        if (gd) { mix(c, gd[o / 2] / 255 * 0.85, 138, 118, 86); mix(c, gd[o / 2 + 1] / 255, 214, 208, 192); }
        mix(c, lc[o] / 255 * 0.8, 30, 52, 38); mix(c, lc[o + 1] / 255 * 0.7, 86, 96, 60); mix(c, lc[o + 2] / 255 * 0.9, 132, 132, 140);
        if (lc[o + 3] > 0 || below(x, y)) {
          if (sea) { c[0] = sea[0]; c[1] = sea[1]; c[2] = sea[2]; }
          else { c[0] = 22; c[1] = 44; c[2] = 68; mix(c, lc[o + 3] > 0 ? Math.min(1, lc[o + 3] / 60) : 1, 12, 26, 46); }
        }
        const i = (y * S + x) * 4; px[i] = c[0]; px[i + 1] = c[1]; px[i + 2] = c[2]; px[i + 3] = 255;
      }
    }
    const cv = document.createElement('canvas'); cv.width = cv.height = S;
    cv.getContext('2d').putImageData(img, 0, 0);
    return (this._mapImg = cv);
  }
  _mapDraw() {
    const cv = this.el.map; if (!cv || !this.dialogOpen) return;
    if (this.kind === 'long') { drawRouteMap(cv, MAP_PX, this.mapDpr, this.lhPlans, this.lroute, this._lhMap); return; }
    const g = cv.getContext('2d'), k = this.mapDpr, S = MAP_PX, ext = this.world?.map?.extent || 204800;
    const X = (e) => (e / ext + 0.5) * S, Y = (n) => (0.5 - n / ext) * S;
    g.setTransform(1, 0, 0, 1, 0, 0);
    const base = this._mapBase();
    if (base) g.drawImage(base, 0, 0); else { g.fillStyle = '#16283a'; g.fillRect(0, 0, cv.width, cv.height); }
    g.setTransform(k, 0, 0, k, 0, 0);
    // the real ground where the site has satellite imagery (ui/satmap.js), slightly dimmed so the route stands out
    const sat = this.hooks.sat?.();
    if (sat && sat.levels.length) {
      g.imageSmoothingQuality = 'high';
      for (const lv of sat.levels) g.drawImage(lv.canvas, X(lv.e - lv.half), Y(lv.n + lv.half), 2 * lv.half / ext * S, 2 * lv.half / ext * S);
      g.fillStyle = 'rgba(6, 12, 20, 0.28)'; g.fillRect(0, 0, S, S);
    }
    // range rings
    g.strokeStyle = 'rgba(255,255,255,0.13)'; g.lineWidth = 1; g.fillStyle = 'rgba(255,255,255,0.4)'; g.font = '9px sans-serif'; g.textAlign = 'left';
    for (const km of [25, 50, 75, 100]) {
      g.beginPath(); g.arc(X(0), Y(0), km * 1000 / ext * S, 0, 2 * Math.PI); g.stroke();
      if (km < 100) g.fillText(`${km} km`, X(0) + 3, Y(km * 1000) - 2);
    }
    const jet = this.kind === 'jet';
    const dep = this._dep(), gm = jet ? null : this._geom(dep), c = this._check && this._check.key === this._routeKey() ? this._check : null;
    if (jet) this._mapJet(g, X, Y, S, ext);
    // route: departure -> heading alignment cone -> runway
    if (gm) {
      g.strokeStyle = '#ffb547'; g.lineWidth = 1.5; g.setLineDash([5, 4]); g.beginPath(); g.moveTo(X(gm.e), Y(gm.n));
      if (c && c.hac_c) g.lineTo(X(c.hac_c[0]), Y(c.hac_c[1]));
      g.lineTo(X(0), Y(0)); g.stroke(); g.setLineDash([]);
      if (c && c.hac_c) { g.beginPath(); g.arc(X(c.hac_c[0]), Y(c.hac_c[1]), Math.max(2.5, c.hac_r / ext * S), 0, 2 * Math.PI); g.stroke(); }
    }
    // runway (drawn longer than to scale, or it would be 6 px)
    const hd = (this.world?.runway?.heading_deg ?? 0) * D2R, L = 7;
    g.strokeStyle = '#fff'; g.lineWidth = 2.5; g.beginPath();
    g.moveTo(X(0) - Math.sin(hd) * L, Y(0) + Math.cos(hd) * L); g.lineTo(X(0) + Math.sin(hd) * L, Y(0) - Math.cos(hd) * L); g.stroke();
    // places
    g.font = '600 10.5px sans-serif';
    for (const d of (jet ? [] : this.deps)) {
      const p = this._geom(d); if (!p) continue;
      const on = d.id === this.from, hov = d.id === this._hover;
      g.beginPath(); g.arc(X(p.e), Y(p.n), on ? 4.5 : 3, 0, 2 * Math.PI);
      g.fillStyle = on ? '#ffb547' : hov ? '#fff' : 'rgba(255,255,255,0.75)'; g.fill();
      g.strokeStyle = 'rgba(0,0,0,0.6)'; g.lineWidth = 1; g.stroke();
      if (on || hov) {
        const name = d.id === 'pick' ? '自选位置' : d.name, right = X(p.e) < S * 0.6;
        g.textAlign = right ? 'left' : 'right';
        g.lineWidth = 3; g.strokeStyle = 'rgba(0,0,0,0.7)'; g.strokeText(name, X(p.e) + (right ? 8 : -8), Y(p.n) + 3.5);
        g.fillStyle = on ? '#ffd08a' : '#fff'; g.fillText(name, X(p.e) + (right ? 8 : -8), Y(p.n) + 3.5);
      }
    }
    g.fillStyle = 'rgba(255,255,255,0.55)'; g.font = '9px sans-serif'; g.textAlign = 'right'; g.fillText('北 ↑', S - 5, 12);
  }

  // ------------------------------------------------------------------ session
  /** o: { scenario, env, fuel } to start a given flight (the tutorial; scenario = a departures() id); otherwise
   *  what the dialog shows */
  start(o = {}) {
    if (o.scenario) this.from = o.scenario;
    if (o.env) this.env = o.env;
    if (o.fuel) this.fuel = o.fuel;
    this._lesson = !!o.lesson;           // the lesson's flights: no incidents, default autopilot channels
    if (!this.link.connected) { this.hooks.toast('模拟飞行需要 6-DOF 仿真（现在是离线预览，没有气动模型）', 'warn'); return; }
    if (!o.lhLeg2) this._lhLeg2 = null;
    if (this.kind === 'long' && !o.lesson && !o.lhLeg2) {
      // a long-haul route starts at its origin site: switch there first (the dialog reopens there, route chosen)
      const p = this._lhPlan();
      if (!p) { this.hooks.toast('航线还没算好，稍等一下再开始', 'warn'); return; }
      if (p.from !== this.field) {
        localStorage.setItem(`pl.fs.kind${p.from !== this.defaultField ? '.' + p.from : ''}`, 'long');
        this.hooks.toast(`这条航线从${p.from_zh}起飞：先切换过去，再按“开始飞行”`, 'info', 7000);
        this.hooks.switchField?.(p.from);
        return;
      }
    }
    const env = ENVS.find((e) => e.id === this.env);
    if (!o.lesson && !o.lhLeg2) {
      localStorage.setItem(this._key('from'), this.from); localStorage.setItem(this._key('rwy'), this.rwy);
      localStorage.setItem(this._key('kind'), this.kind); localStorage.setItem(this._key('jfrom'), this.jfrom);
    }
    this.audio.unlock();
    this.hooks.prepare();
    if (env && env.set) {
      const hd = this.world?.runway?.heading_deg ?? ENV_RWY_HDG, set = { ...env.set };
      if (set.winddir != null) set.winddir = Math.round(((set.winddir - ENV_RWY_HDG + hd) % 360 + 360) % 360);
      this.hooks.applyEnv(set);
    }
    // (the chase camera comes round to nearly straight behind: the flight-path marker and the diamond it is flown
    // into then sit beside the vehicle near the middle of the view, not out at the edge; the mouse still orbits)
    if (!this.active) { this._hudWas = this.hooks.setHud(true); this._yawWas = this.hooks.chaseYaw(Math.PI - 0.3); }
    this.active = true;
    document.body.classList.add('flightsim');
    this.button.classList.add('on');
    this.close();
    // live weather is fetched first: the flight starts in the wind it will be flown in (the runway end and the
    // start altitude of a route are chosen by the wind at the reset)
    if (env && env.live) {
      this.hooks.toast('正在获取着陆场的实况天气…');
      const seq = this._startSeq = (this._startSeq || 0) + 1;
      this.hooks.liveWeather().then(() => { if (this.active && seq === this._startSeq) this._fly(); });
    } else this._fly();
    this.hooks.setCam(this.view);
    // first flight: the key list for a few seconds (not over the lesson, which explains the keys itself)
    if (o.lesson) this.toggleHelp(false);
    else if (!this._helped) { this._helped = true; this.toggleHelp(true); setTimeout(() => this.toggleHelp(false), 9000); }
  }
  _fly() {
    const { minutes, ...route } = this._resetMsg();
    this.routeName = this._routeName();
    this.el.score.classList.remove('on');
    this.el.pause.classList.remove('on'); this._pauseHeld = false;
    this.hooks.clearEpisode();
    // the simulator starts the new flight in MANUAL itself (one message: no stale stick or levers)
    // incidents always ride along (also 'off'): the simulator then arms the airframe's structural failure at 0 %;
    // the autopilot channels start at the Orbiter's defaults with every flight (the simulator resets them)
    this.link.send({ type: 'sim', action: 'reset', ...route, mode: 'MANUAL', systems: { preset: this.fuel, minutes },
      incidents: { level: this._lesson ? 'off' : this.incLevel },
      // the lesson teaches the handling itself: no assistance there (assist: false), but not the strict judging either
      difficulty: this._lesson ? 'normal' : this.difficulty, assist: !this._lesson,
      // the speedbrake starts on the autopilot except on the strict level (the Orbiter flew its approaches
      // that way; left closed by a pilot busy with the stick, the approach ends 80 kt fast)
      ...(!this._lesson && this.difficulty !== 'real' ? { axis: { sb: 'AUTO' } } : {}) });
    // the systems panel comes up by itself when there is something to manage
    document.body.classList.toggle('fs-sys', this.fuel !== 'nominal');
    this.link.send({ type: 'sim', action: 'resume' });
    this.hooks.setMode('MANUAL', false);
    this._scored = false; this._finalT = 0; this._lastFt = null; this._report = null;
    this._flightKey = this._lesson ? null : this._recordKey();
    this._clearIncidents();
    this.audio.silence();
  }
  restart() {
    if (!this.active) return;
    this._fly();
  }
  toggleMode() {
    if (!this.active) return;
    this.audio.unlock();
    this.hooks.setMode(this._mode === 'MANUAL' ? 'AUTO' : 'MANUAL', true);
  }
  exit() {
    if (!this.active) return;
    this.pause(false);
    this.active = false;
    document.body.classList.remove('flightsim', 'fs-full', 'fs-sys', 'fs-fold');
    this._fold = null;
    this.button.classList.remove('on');
    this.el.score.classList.remove('on'); this.toggleHelp(false); this.close();
    this._showWarnings([]);
    this._clearIncidents();
    this.audio.silence();
    this.engAudio.update(null);
    this.hooks.setHud(!!this._hudWas);
    if (this._yawWas != null) { this.hooks.chaseYaw(this._yawWas); this._yawWas = null; }
    this.hooks.setMode('AUTO', true);
    this.hooks.onExit?.();
  }

  /** keyboard; returns true when the key was used here */
  onKey(e) {
    if (e.code === 'Escape') {
      if (this.dialogOpen) { this.close(); return true; }
      if (this.el.score.classList.contains('on')) { this.el.score.classList.remove('on'); return true; }
      if (this.el.help.classList.contains('on')) { this.toggleHelp(false); return true; }
      if (this.active) { this.pause(); return true; }
      return false;
    }
    if (this.dialogOpen) { if (e.code === 'Enter' || e.code === 'NumpadEnter') this.start(); return true; }   // the dialog swallows the flight keys
    if (!this.active) return false;
    // the Esc menu holds the flight: its keys do nothing, except flying again
    if (this.pauseOpen) { if (e.code === 'KeyR') this.restart(); if (e.code === 'F1') e.preventDefault(); return true; }
    if (e.code === 'KeyN' && !document.body.classList.contains('fs-full')) { if (!e.repeat) this.hooks.mapBig?.(); return true; }
    if (e.code === 'F1') { e.preventDefault(); this.toggleHelp(); return true; }
    if (e.code === 'Tab') { e.preventDefault(); document.body.classList.toggle('fs-full'); return true; }
    if (e.code === 'KeyM') { this.toggleMode(); return true; }
    if (e.code === 'KeyT') { document.body.classList.toggle('fs-sys'); return true; }
    if (this._jetKey(e)) return true;
    // body flap [ / ] are held: main.js reads them with the other flight keys and sends them as 'bodyflap'
    if ((e.code === 'BracketLeft' || e.code === 'BracketRight') && !e.repeat && this.link.latest?.axis?.bf !== 'MAN') {
      this.hooks.toast('体襟翼在自动配平：先按 L 切到手动');
    }
    if (!e.repeat) {
      if (AXIS_KEYS[e.code]) { this._axis(AXIS_KEYS[e.code]); return true; }
      const apu = { Digit8: 0, Digit9: 1, Digit0: 2 }[e.code];
      if (apu !== undefined) { this._apu(apu); return true; }
      const valve = { KeyJ: 'dump_fwd', KeyK: 'dump_aft', Comma: 'xl', Period: 'xr' }[e.code];
      if (valve) { this._valve(valve); return true; }
    }
    if (e.code === 'KeyR') { this.restart(); return true; }
    if (e.code === 'Enter' && this.el.score.classList.contains('on')) { this.restart(); return true; }
    return false;
  }

  // ------------------------------------------------------------------ per frame
  /** st: interpolated simulator state; inp: { pitch, roll, yaw, sb, gear, chute, brakes } as sent to it;
   *  cockpit: the camera is in the flight deck (the windshield crack is drawn strong there, faint outside) */
  update(st, inp, cockpit = false) {
    if (!this.active || !st) return;
    this._mode = st.mode;
    if (st._ep !== this._ep) { this._ep = st._ep; this._lever = null; this._cutArm = 0; this._scored = false; this._finalT = 0; this._lastFt = null; this.el.score.classList.remove('on'); this._clearIncidents(); }
    const manual = st.mode === 'MANUAL';
    if (cockpit !== this.cockpit) { this.cockpit = cockpit; this.el.crack.classList.toggle('cockpit', cockpit); }
    this._syncFold(cockpit);
    this._incidents(st);
    this._drawFd(st, inp, manual);
    this._chips(st, inp, manual);
    this._sys(st);
    this._jet(st, inp, manual);
    this.el.cue.innerHTML = this._cue(st, manual);
    // warnings
    const list = st.paused ? [] : evalWarnings(st);
    const fresh = list.filter((x) => !this._warnIds.has(x.id));
    this._warnIds = new Set(list.map((x) => x.id));
    this._showWarnings(list);
    if (st.paused || st._replay) this.audio.silence(); else { this.audio.update(list, fresh); this._callouts(st, list); }
    // landing report
    const L = st.landing;
    if (L && L.final && !this._scored) {
      this._finalT = this._finalT || performance.now();
      if (performance.now() - this._finalT > (L.crash ? 2200 : 900)) { this._scored = true; this._showScore(L); }
    }
  }

  // ------------------------------------------------------------------ autopilot channels
  /** flip one channel between the autopilot and the pilot; the simulator logs the change (toast via i18n) */
  _axis(id) {
    const st = this.link.latest, x = AXES.find((a) => a.id === id);
    if (!this.active || !st || !x) return;
    if (x.jet && !st.pw) return;
    this.audio.unlock();
    const cur = st.axis?.[id] ?? (id === 'bf' ? 'AUTO' : x.man);
    const v = cur === 'AUTO' ? x.man : 'AUTO';
    this.link.send({ type: 'axis', ep: st.episode, [id]: v });
    if (st.mode !== 'MANUAL') this.hooks.toast(`现在整机在自动驾驶：${x.name}通道设为${v === 'AUTO' ? '自动' : '手动'}，按 M 接手后生效`);
  }

  // ------------------------------------------------------------------ jet ferry (sim/engines.py, sim/gnc/powered.py)
  /** throttle and engine-cut keys; true when the key was used.  = / - step the lever (held: repeat), with Shift to the
   *  stops; V twice within 2 s cuts the engines (on the runway: the rejected take-off) */
  _jetKey(e) {
    const st = this.link.latest, p = st?.pw;
    if (!p) return false;
    const up = e.code === 'Equal' || e.code === 'NumpadAdd', dn = e.code === 'Minus' || e.code === 'NumpadSubtract';
    if (up || dn) {
      if (st.mode === 'MANUAL' && st.axis?.thr === 'AUTO') { if (!e.repeat) this.hooks.toast('油门在自动油门：先按 Y 切到手动'); return true; }
      const lv = e.shiftKey ? (up ? 1 : 0) : clamp((this._lever ?? p.lever ?? 0) + (up ? 0.05 : -0.05), 0, 1);
      this._lever = lv;
      this.link.send({ type: 'engines', ep: st.episode, throttle: lv });
      return true;
    }
    if (e.code === 'KeyV' && !e.repeat) {
      if (!p.eng.run.some(Boolean)) { this.hooks.toast('发动机已经关了'); return true; }
      const now = performance.now();
      if (now - this._cutArm < 2000) {
        this._cutArm = 0;
        this.link.send({ type: 'engines', ep: st.episode, cut: true });
        this.hooks.toast(st.status === 'TAKEOFF' ? '关车：中止起飞，按住 B 刹车' : '关车：发动机全部停车，转入滑翔', 'warn');
      } else {
        this._cutArm = now;
        this.hooks.toast('再按一次 V 关车（发动机不能再启动）', 'warn', 2000);
      }
      return true;
    }
    return false;
  }
  /** per frame: engine row of the flight panel, engines + jet fuel in the systems panel, the engine sound */
  _jet(st, inp, manual) {
    const p = st.pw, jet = !!p;
    if (p?.lh) this.lh?.frame(st);           // long haul: leg 1 over -> the crossing (ui/longhaul.js)
    if (this._isJet !== jet) { this._isJet = jet; this.root.classList.toggle('jet', jet); }
    this.engAudio.update(st, st.paused, this.cockpit);
    if (!jet) { this._lever = null; return; }
    if (st.mode !== 'MANUAL' || st.axis?.thr === 'AUTO') this._lever = p.lever;
    const e = p.eng, n1 = e.n.reduce((s, v) => s + v, 0) / e.n.length;
    const flow = e.flow || 0, mins = flow > 1 ? p.fuel / flow * 60 : null;
    const dots = e.run.map((r, i) => `<i class="${e.failed[i] ? 'bad' : r ? 'on' : ''}" title="${['左外', '左内', '右内', '右外'][i]} N1 ${Math.round(e.n[i])}%"></i>`).join('');
    const auto = !manual || st.axis?.thr === 'AUTO';
    const html1 = `<label>油门${auto ? '<em>自动</em>' : ''}</label><div class="fs-thr"><i style="width:${n1.toFixed(0)}%"></i>`
      + `${manual && !auto ? `<s style="left:${(p.lever * 100).toFixed(0)}%"></s>` : ''}${isFinite(st.fd?.throttle) && !p.glide ? `<u style="left:${(st.fd.throttle * 100).toFixed(0)}%"></u>` : ''}</div>`
      + `<b>${Math.round(n1)}%</b><span class="fs-engs">${dots}</span><b>${Math.round(e.total)}</b><small>kN</small>`
      + `<b class="${p.fuel < 1200 ? 'bad' : ''}">${(p.fuel / 1000).toFixed(1)}</b><small>t${mins !== null && mins < 99 ? ` · ${Math.round(mins)} 分` : ''}</small>`;
    if (this._engHtml !== html1) { this._engHtml = html1; this.root.querySelector('#fs-eng').innerHTML = html1; }
    if (!document.body.classList.contains('fs-sys')) return;
    const names = ['左外', '左内', '右内', '右外'];
    const left = mins !== null && mins < 99 ? `还能飞 ${Math.round(mins)} 分` : '';
    const html2 = `<h4>发动机燃油 <span class="dim">${p.glide ? '已转入滑翔' : JET_PHASE[p.phase] || p.phase}</span><em title="现在每小时烧 ${Math.round(flow)} kg">${left}</em></h4>`
      + `<div class="fs-engcells">${e.n.map((v, i) => `<div class="${e.failed[i] ? 'bad' : e.run[i] ? 'on' : ''}"><label>${names[i]}</label><b>${e.failed[i] ? '失效' : e.run[i] ? `${Math.round(v)}%` : '停车'}</b><small>${e.thrust[i].toFixed(0)} kN</small></div>`).join('')}</div>`
      + `<div class="fs-jetfuel"><label>油箱</label><div class="fs-gauge"><i class="${p.fuel < 1200 ? 'bad' : p.fuel < 3000 ? 'mid' : ''}" style="width:${Math.min(100, p.fuel / p.cap * 100).toFixed(0)}%"></i></div><b>${(p.fuel / 1000).toFixed(1)} t</b></div>`;
    if (this._jetSysHtml !== html2) { this._jetSysHtml = html2; this.root.querySelector('#fs-jetsys').innerHTML = html2; }
  }
  /** the cue line while the engines fly the vehicle: take-off, climb, cruise, the cut */
  _jetCue(st, manual) {
    const p = st.pw, k = (s) => `<kbd>${s}</kbd>`, a = st.air || {}, gear = st.gear || {}, fd = st.fd || {}, ax = st.axis || {};
    const tg = p.tel?.target || {}, ph = p.phase, vr = p.tel?.vr ?? 185;
    if (p.rto) return `<span class="hot">已中止起飞</span>${p.rto_why ? `（${this.hooks.zh('take-off rejected: ' + p.rto_why).replace(/^中止起飞：/, '')}）` : ''} — 按 ${k('R')} 重新开始`;
    if (ph === 'RTO') return `<span class="hot">中止起飞</span>：油门收到慢车，按住刹车 ${k('B')}`;
    const lhOut = p.lh?.leg === 1 ? `飞向出境点（还有 ${Math.max(0, (p.tel?.dist_gate ?? 0) / 1000).toFixed(0)} km），出境后跨洋巡航飞往${p.lh.to_zh}` : null;
    const goal = tg.alt == null ? '保持抬头姿态，继续爬升'
      : lhOut && ph === 'ENROUTE' ? `爬升到 ${tg.alt} m、航向 ${String(tg.hdg ?? 0).padStart(3, '0')}°，${lhOut}`
      : ph === 'ORBIT' ? `在入口点盘旋爬升到 ${tg.alt} m`
      : ph === 'INBOUND' ? `沿跑道延长线进场，保持 ${tg.alt} m、${tg.keas} kt — 到关车点会提示`
        : (a.alt ?? 0) < (tg.alt ?? 0) - 250 ? `爬升到 ${tg.alt} m，保持 ${tg.keas} kt${tg.hdg !== null && tg.hdg !== undefined ? `，航向 ${String(tg.hdg).padStart(3, '0')}°` : ''}`
          : `航向 ${String(tg.hdg ?? 0).padStart(3, '0')}°，高度 ${tg.alt} m，保持 ${tg.keas} kt`;
    if (!manual) {
      const what = { HOLD: '刹住飞机，发动机加速到起飞推力', ROLL: `起飞滑跑，${vr} kt 开始抬轮`, ROTATE: '抬轮离地' }[ph] || goal;
      return `自动驾驶：${what} — 按 ${k('M')} 接手`;
    }
    const thrMan = ax.thr !== 'AUTO';
    if (st.status === 'TAKEOFF' && gear.wow?.some(Boolean)) {
      const keas = a.keas ?? 0;
      if (thrMan && (p.lever ?? 0) < 0.9) return `<span class="hot">加油门到起飞推力</span>：${k('Shift')}+${k('=')}（或按住 ${k('=')}）`;
      if (p.park) return '发动机加速中 — 推力到了刹车会自动松开';
      if (keas < vr - 3) return `起飞滑跑：用 ${k('Q')} / ${k('E')} 保持中线，${vr} kt 抬轮（现在 ${Math.round(keas)} kt）`;
      if (gear.wow[0]) return `<span class="hot">抬轮：带杆 ${k('S')}</span> — 机头抬起要到 220 kt 左右，别松杆`;
      return `保持 9° 左右的抬头姿态等飞机离地，别超过 10°（会擦尾）`;
    }
    const out = [];
    if (gear.down_cmd && (a.vs ?? 0) > 2 && (a.agl_gear ?? 0) > 15) out.push(`<span class="hot">收起落架 ${k('G')}</span>`);
    if (thrMan && isFinite(fd.throttle)) { const d = fd.throttle - (p.lever ?? 0); if (d > 0.08) out.push(`加油门 ${k('=')}`); else if (d < -0.08) out.push(`收油门 ${k('-')}`); }
    const cmd = st.cmd || {};
    const dB = wrap180(fd.bank - (cmd.bank ?? 0)), dA = fd.alpha - (cmd.alpha ?? fd.alpha);
    // (path law: the stick the director asks for against the one held; a protection at work says so instead)
    const prot = st.path?.prot, pth = st.law === 'path' && st.path?.on;
    if (prot) out.push(PROT[prot][1]);
    if (ax.roll !== 'AUTO') { if (dB > 4) out.push(`向右压杆 ${k('D')}`); else if (dB < -4) out.push(`向左压杆 ${k('A')}`); }
    if (ax.pitch !== 'AUTO' && !prot) {
      const d = pth ? ((fd.stick ?? 0) - (this._stickF || 0)) * 5.5 : dA;    // (as the diamond: 0.15 of the stick)
      if (d > 0.8) out.push(`带杆 ${k('S')}`); else if (d < -0.8) out.push(`推杆 ${k('W')}`);
    }
    return (out.length ? out.join(' · ') + ' — ' : '') + `<span class="ok">${goal}</span>`;
  }
  /** flight-director column of the throttle (in place of the speedbrake before the cut) */
  _fdThrottle(g, st, manual, text, c) {
    const x0 = 236, y0 = 20, hh = 78, p = st.pw, e = p.eng, n1 = clamp(e.n.reduce((s, v) => s + v, 0) / e.n.length / 100, 0, 1);
    const autoT = manual && st.axis?.thr === 'AUTO';
    text(autoT ? '油门 自动' : '油门', x0 + 7, 9, autoT ? c.FDc : c.DIM, 9.5);
    g.fillStyle = 'rgba(255,255,255,0.07)'; g.fillRect(x0, y0, 14, hh);
    g.fillStyle = 'rgba(238,244,250,0.75)'; g.fillRect(x0, y0 + hh * (1 - n1), 14, hh * n1);
    g.strokeStyle = c.DIM; g.lineWidth = 1; g.strokeRect(x0 + 0.5, y0 + 0.5, 13, hh - 1);
    if (manual && !autoT) { const yy = y0 + hh * (1 - clamp(p.lever ?? 0, 0, 1)); g.strokeStyle = c.CMDc; g.lineWidth = 2.2; g.beginPath(); g.moveTo(x0 - 4, yy); g.lineTo(x0 + 18, yy); g.stroke(); }
    const ft = st.fd?.throttle;
    if (isFinite(ft) && !st.inc?.fd_lost) {
      const yy = y0 + hh * (1 - clamp(ft, 0, 1));
      g.fillStyle = c.FDc; g.beginPath(); g.moveTo(x0 + 15, yy); g.lineTo(x0 + 24, yy - 5); g.lineTo(x0 + 24, yy + 5); g.closePath(); g.fill();
    }
    text(`${Math.round(n1 * 100)}%`, x0 + 7, 110, c.ACT, 11, 'center', 600);
  }
  /** route summary of a jet-ferry flight in the start dialog */
  _jetInfo() {
    const el = this.el.rinfo, c = this._pwc && this._pwc.key === this._routeKey() ? this._pwc : null;
    const a = this.airports.find((x) => x.id === this.jfrom);
    let h = `<b>${this._routeName()}</b>`;
    if (!c) h += `<em>${this.link.connected ? '正在计算航线…' : '离线预览'}</em>`;
    else if (c.error) h += `<span class="bad">航线算不出来：${c.error}</span>`;
    else {
      const short = c.roll > 0.9 * c.length;
      h += `<em>喷气转场 · 约 ${Math.round(c.eta / 60)} 分钟</em>`
        + `<span>${c.local ? '本场' : c.name} <b>${c.end}</b> 号跑道起飞（长 ${(c.length / 1000).toFixed(1)} km，海拔 ${Math.round(c.elev)} m），`
        + `预计滑跑 <b>${(c.roll / 1000).toFixed(1)} km</b>；爬升到 <b>${Math.round(c.cruise)} m</b> 巡航，经跑道延长线上的入口点对正 <b>${c.dest}</b> 号跑道，`
        + `离跑道约 20 km 关车，滑翔进场着陆。航程约 ${Math.round(c.route / 1000)} km，预计耗油 ${(c.fuel_est / 1000).toFixed(1)} t，加油 ${(c.fuel / 1000).toFixed(1)} t${c.fuel < c.cap - 1 ? '（跑道长度只允许带这么多）' : '（满油）'}，起飞重量 ${(c.mass / 1000).toFixed(1)} t。</span>`
        + (short ? '<span class="bad">跑道偏短：起飞要用到跑道尽头。</span>' : '')
        + (c.fuel < c.fuel_est * 1.15 ? '<span class="bad">带的油不够这条航线：中途可能要滑翔。</span>' : '');
    }
    h += `<span class="dim">${this.jfrom === 'local' ? '从着陆场自己的跑道起飞，绕出去爬到巡航高度再回来。' : a?.desc_zh || ''}</span>`;
    el.innerHTML = h + this._bestHtml();
  }
  /** route map in the jet mode: the airports as runway symbols, the planned route */
  _mapJet(g, X, Y, S, ext) {
    const c = this._pwc && this._pwc.key === this._routeKey() ? this._pwc : null;
    if (c && !c.error) {
      g.strokeStyle = '#ffb547'; g.lineWidth = 1.5; g.setLineDash([5, 4]); g.beginPath();
      g.moveTo(X(c.start[0]), Y(c.start[1])); g.lineTo(X(c.gate[0]), Y(c.gate[1])); g.lineTo(X(0), Y(0)); g.stroke(); g.setLineDash([]);
      g.fillStyle = '#ffb547'; g.beginPath(); g.arc(X(c.gate[0]), Y(c.gate[1]), 3, 0, 2 * Math.PI); g.fill();
    }
    g.font = '600 10.5px sans-serif';
    for (const a of this.airports) {
      const r = a.rw; if (!r) continue;
      const on = a.id === this.jfrom, hd = r.heading_deg * D2R, L = Math.max(5, r.length / ext * S * 1.6);
      const x = X(r.center_en[0]), y = Y(r.center_en[1]);
      g.strokeStyle = 'rgba(0,0,0,0.7)'; g.lineWidth = on ? 5.5 : 4.5; g.beginPath();
      g.moveTo(x - Math.sin(hd) * L, y + Math.cos(hd) * L); g.lineTo(x + Math.sin(hd) * L, y - Math.cos(hd) * L); g.stroke();
      g.strokeStyle = on ? '#ffb547' : 'rgba(255,255,255,0.85)'; g.lineWidth = on ? 3 : 2; g.beginPath();
      g.moveTo(x - Math.sin(hd) * L, y + Math.cos(hd) * L); g.lineTo(x + Math.sin(hd) * L, y - Math.cos(hd) * L); g.stroke();
      const right = x < S * 0.6;
      g.textAlign = right ? 'left' : 'right';
      g.lineWidth = 3; g.strokeStyle = 'rgba(0,0,0,0.7)'; g.strokeText(a.name_zh, x + (right ? 9 : -9), y + 3.5);
      g.fillStyle = on ? '#ffd08a' : 'rgba(255,255,255,0.85)'; g.fillText(a.name_zh, x + (right ? 9 : -9), y + 3.5);
    }
    if (this.jfrom === 'local') {
      g.strokeStyle = '#ffb547'; g.lineWidth = 1.5; g.beginPath(); g.arc(X(0), Y(0), 9, 0, 2 * Math.PI); g.stroke();
    }
  }

  // ------------------------------------------------------------------ incidents: impact flash, thump, windshield crack
  _clearIncidents() {
    this._incLast = -1; this._crackSeed = null;
    this.el.crack.classList.remove('on');
    this.el.impact.className = '';
  }
  _incidents(st) {
    const c = st.inc;
    if (!c) return;
    // new log entries (the log is the last few of this flight, ordered by time)
    for (const e of c.log) {
      if (e.t <= this._incLast) continue;
      this._incLast = e.t;
      if (e.id === 'bird' || e.id === 'lightning') {
        const el = this.el.impact, kind = e.id === 'bird' ? 'bird' : 'light';
        el.className = ''; void el.offsetWidth; el.className = kind;        // restart the flash animation
        if (!st.paused) this.audio.thump(e.id === 'bird');
      }
    }
    const seed = c.windshield && c.crack ? c.crack : null;
    if (seed !== this._crackSeed) {
      this._crackSeed = seed;
      if (seed === null) this.el.crack.classList.remove('on');
      else { this._drawCrack(seed); this.el.crack.classList.add('on'); }
    }
  }
  /** cracked windshield from the impact point: radial cracks (jagged, some branching) joined by ring cracks,
   *  a crushed spot in the middle.  Drawn once per incident from its seed, so it looks the same all flight. */
  _drawCrack(seed) {
    const cv = this.el.crack, W = innerWidth, H = innerHeight, k = Math.min(devicePixelRatio || 1, 1.5);
    cv.width = Math.round(W * k); cv.height = Math.round(H * k);
    const g = cv.getContext('2d');
    g.setTransform(k, 0, 0, k, 0, 0); g.clearRect(0, 0, W, H);
    let a = seed >>> 0;
    const rnd = () => { a = (a + 0x6D2B79F5) >>> 0; let t = a; t = Math.imul(t ^ (t >>> 15), t | 1); t ^= t + Math.imul(t ^ (t >>> 7), t | 61); return ((t ^ (t >>> 14)) >>> 0) / 4294967296; };
    const cx = W * (0.25 + 0.5 * rnd()), cy = H * (0.18 + 0.4 * rnd()), R = Math.hypot(W, H) * (0.35 + 0.25 * rnd());
    const n = 9 + Math.floor(rnd() * 8), rays = [];
    for (let i = 0; i < n; i++) {
      const ang0 = (i + 0.3 + 0.4 * rnd()) / n * Math.PI * 2, len = R * (0.35 + 0.65 * rnd()), pts = [[cx, cy]];
      let x = cx, y = cy, ang = ang0, r = 0;
      while (r < len) { const st = 10 + 24 * rnd(); ang += (rnd() - 0.5) * 0.45; x += Math.cos(ang) * st; y += Math.sin(ang) * st; r += st; pts.push([x, y]); }
      rays.push({ ang0, len, pts });
    }
    const path = (pts) => { g.beginPath(); g.moveTo(pts[0][0], pts[0][1]); for (const p of pts.slice(1)) g.lineTo(p[0], p[1]); };
    const along = (ray, r) => { const i = Math.min(ray.pts.length - 1, Math.max(1, Math.round(r / ray.len * (ray.pts.length - 1)))); return ray.pts[i]; };
    const lines = [];
    for (const r of rays) {
      lines.push({ pts: r.pts, w: 1.3 });
      // branches off the outer part of a ray
      if (rnd() < 0.6) {
        const p = along(r, r.len * (0.35 + 0.4 * rnd())), b = [[p[0], p[1]]];
        let x = p[0], y = p[1], ang = r.ang0 + (rnd() < 0.5 ? -1 : 1) * (0.4 + 0.5 * rnd());
        for (let j = 0, m = 3 + Math.floor(rnd() * 5); j < m; j++) { ang += (rnd() - 0.5) * 0.5; x += Math.cos(ang) * (10 + 18 * rnd()); y += Math.sin(ang) * (10 + 18 * rnd()); b.push([x, y]); }
        lines.push({ pts: b, w: 0.9 });
      }
    }
    // ring cracks: between neighbouring rays at a few radii, not every gap
    const rings = 2 + Math.floor(rnd() * 3);
    for (let k2 = 0; k2 < rings; k2++) {
      const rr = R * (0.05 + 0.1 * k2 + 0.06 * rnd());
      for (let i = 0; i < n; i++) {
        const r0 = rays[i], r1 = rays[(i + 1) % n];
        if (rr > Math.min(r0.len, r1.len) || rnd() < 0.3) continue;
        const p0 = along(r0, rr), p1 = along(r1, rr * (0.85 + 0.3 * rnd()));
        const mx = (p0[0] + p1[0]) / 2 + (rnd() - 0.5) * 10, my = (p0[1] + p1[1]) / 2 + (rnd() - 0.5) * 10;
        lines.push({ pts: [p0, [mx, my], p1], w: 0.8 });
      }
    }
    g.lineJoin = 'round'; g.lineCap = 'round';
    for (const l of lines) { path(l.pts); g.strokeStyle = 'rgba(0,0,0,0.35)'; g.lineWidth = l.w + 1.8; g.stroke(); }
    for (const l of lines) { path(l.pts); g.strokeStyle = 'rgba(232,242,255,0.85)'; g.lineWidth = l.w; g.stroke(); }
    // the crushed spot where it hit
    const sp = g.createRadialGradient(cx, cy, 0, cx, cy, 26);
    sp.addColorStop(0, 'rgba(240,246,255,0.75)'); sp.addColorStop(0.5, 'rgba(220,232,245,0.35)'); sp.addColorStop(1, 'rgba(220,232,245,0)');
    g.fillStyle = sp; g.beginPath(); g.arc(cx, cy, 26, 0, Math.PI * 2); g.fill();
  }

  // ------------------------------------------------------------------ consumables
  _sysSend(o) { this.link.send({ type: 'systems', ep: this.link.latest?.episode, ...o }); }
  _apu(i) {
    const s = this.link.latest?.sys; if (!this.active || !s) return;
    const a = s.apu[i];
    if (a.dead) { this.hooks.toast(a.failed ? `APU ${i + 1} 已故障，启动不了` : `APU ${i + 1} 的燃料已经耗尽，启动不了`, 'warn'); return; }
    const apu = [null, null, null]; apu[i] = !a.on;
    this._sysSend({ apu });
    this.hooks.toast(`APU ${i + 1} ${a.on ? '关停：这套液压约 3 秒后失压' : '启动：约 8 秒后建立液压'}`);
  }
  _valve(v) {
    const s = this.link.latest?.sys; if (!this.active || !s) return;
    if (v === 'dump_fwd') this._sysSend({ dump_fwd: !s.dump_fwd });
    else if (v === 'dump_aft') this._sysSend({ dump_aft: !s.dump_aft });
    else this._sysSend({ xfeed: v === 'xl' ? (s.xfeed === -1 ? 0 : -1) : (s.xfeed === 1 ? 0 : 1) });
  }
  _sys(st) {
    const s = st.sys, root = this.el.sys;
    if (!s || !document.body.classList.contains('fs-sys')) return;
    const put = (el, text) => { if (el._t !== text) { el._t = text; el.textContent = text; } };
    const cls = (el, c) => { if (el._c !== c) { el._c = c; el.className = c; } };
    put(this.el.sysHyd, `${s.hyd}/3 套 · 舵面速度 ${Math.round(s.rate * 100)}%`);
    cls(this.el.sysHyd, s.hyd >= 3 ? '' : s.hyd === 2 ? 'mid' : 'bad');
    s.apu.forEach((a, i) => {
      const r = this.apuRows[i];
      r.bar.style.width = `${Math.min(100, a.fuel / 30 * 100).toFixed(0)}%`;          // gauge full scale 30 kg: about what a long route starts with
      cls(r.bar, a.dead ? 'bad' : a.min !== null && a.min < 0.6 ? 'bad' : a.fuel < 4 ? 'mid' : '');
      // how long it lasts first: that is what the pilot plans with
      const kg = `${a.fuel > 12 ? Math.round(a.fuel) : a.fuel.toFixed(1)} kg`;
      put(r.val, a.failed ? '故障' : a.dead ? '烧完了' : a.leak ? `漏油 ${a.fuel.toFixed(1)} kg` : a.min !== null && a.min < 600 && a.fuel < 60 ? `还剩 ${a.min < 10 ? a.min.toFixed(1) : Math.round(a.min)} 分 · ${kg}` : kg);
      put(r.btn, a.dead ? '—' : a.on ? (a.p > 0.6 ? '运行' : '启动中') : '已关');
      cls(r.btn, a.dead ? 'bad' : a.on ? (a.p > 0.6 ? 'on' : 'mid') : '');
    });
    for (const k of ['fwd', 'aft_l', 'aft_r']) {
      const r = this.tankRows[k];
      r.bar.style.width = `${Math.min(100, s.tank[k] / s.cap[k] * 100).toFixed(0)}%`;
      put(r.val, `${Math.round(s.tank[k])} kg`);
    }
    put(this.el.mass, `全机 ${(s.mass / 1000).toFixed(1)} t`);
    const v = this.valves;
    cls(v.dump_fwd, s.dump_fwd ? 'on' : ''); cls(v.dump_aft, s.dump_aft ? 'on' : '');
    cls(v.xl, s.xfeed === -1 ? 'on' : ''); cls(v.xr, s.xfeed === 1 ? 'on' : '');
    // the real surfaces as they move (elevons: mean of inboard + outboard of each side; + = trailing edge down)
    const sf = st.surf || {}, sr = this.surfReads, deg = (v) => (isFinite(v) ? `${v >= 0 ? '+' : ''}${v.toFixed(1)}°` : '—');
    put(sr.el, deg(((sf.elevon_li ?? NaN) + (sf.elevon_lo ?? NaN)) / 2));
    put(sr.er, deg(((sf.elevon_ri ?? NaN) + (sf.elevon_ro ?? NaN)) / 2));
    put(sr.bf, deg(sf.bodyflap) + (st.axis?.bf === 'MAN' && st.mode === 'MANUAL' ? ' 手' : ''));
    put(sr.rud, deg(sf.rudder));
    put(sr.sb, isFinite(sf.speedbrake) ? `${Math.round(sf.speedbrake / SB_MAX * 100)}%` : '—');
    // CG plot: nose up, the box is the allowed travel
    const g = this.el.cg.getContext('2d'), k = this.fdDpr, W = 96, c = s.cg;
    g.setTransform(k, 0, 0, k, 0, 0); g.clearRect(0, 0, W, W);
    const sx = 26 / c.y_lim * 0.5, sy = 30 / Math.max(c.x_lim[1], -c.x_lim[0]) * 0.5;
    const X = (y) => W / 2 + y * sx, Y = (x) => W / 2 - x * sy;
    g.strokeStyle = 'rgba(160,190,220,0.22)'; g.lineWidth = 1;
    g.beginPath(); g.moveTo(W / 2, 6); g.lineTo(W / 2, W - 6); g.moveTo(6, W / 2); g.lineTo(W - 6, W / 2); g.stroke();
    g.strokeStyle = c.state === 'ok' ? 'rgba(108,240,160,0.8)' : '#ff6b5a'; g.lineWidth = 1.5;
    g.strokeRect(X(-c.y_lim), Y(c.x_lim[1]), X(c.y_lim) - X(-c.y_lim), Y(c.x_lim[0]) - Y(c.x_lim[1]));
    const px = Math.max(5, Math.min(W - 5, X(c.y))), py = Math.max(5, Math.min(W - 5, Y(c.x)));
    g.fillStyle = c.state === 'ok' ? '#6cf0a0' : '#ff6b5a'; g.beginPath(); g.arc(px, py, 4.5, 0, Math.PI * 2); g.fill();
    g.fillStyle = 'rgba(160,190,220,0.6)'; g.font = '500 9px sans-serif'; g.textAlign = 'center'; g.fillText('机头', W / 2, 10);
  }

  /** radio-altitude call-outs on the way down (voice, when there is nothing more urgent to say) */
  _callouts(st, list) {
    const a = st.air || {}, hG = a.agl_gear;
    if (!isFinite(hG) || st.status !== 'FLIGHT') { this._lastFt = null; return; }
    const ft = hG * FT, last = this._lastFt;
    this._lastFt = ft;
    if (last === null || ft >= last || list.some((x) => x.level === 2)) return;
    for (const c of [1000, 500, 300, 200, 100, 50, 30, 20, 10]) if (last > c && ft <= c) { this.audio.say(String(c), c <= 50); break; }
  }

  _showWarnings(list) {
    const top = list[0], lvl = top ? top.level : 0;
    const key = list.map((x) => x.id).join(',');
    if (key !== this._warnKey) {
      this._warnKey = key;
      this.el.alertList.innerHTML = list.slice(0, 4).map((x) => `<li class="l${x.level}"><b>${x.text}</b><span>${x.zh || ''}</span></li>`).join('');
      this.el.alert.className = lvl === 2 ? 'warn' : lvl === 1 ? 'caution' : '';
      this.el.vignette.className = lvl === 2 ? 'warn' : lvl === 1 ? 'caution' : '';
      this.el.master.querySelector('span').textContent = lvl === 2 ? 'WARNING' : lvl === 1 ? 'CAUTION' : '';
    }
  }

  _chips(st, inp, manual) {
    const gear = st.gear || {}, c = this.chips;
    const set = (el, text, cls) => { if (el._t !== text) { el._t = text; el.textContent = text; } if (el._c !== cls) { el._c = cls; el.className = cls; } };
    // a protection of the path law at work (sim _path_law: ground | speed | alpha) shows where the mode is
    const prot = manual && st.path?.prot;
    set(c.mode, manual ? (prot ? `手动·${PROT[prot][0]}` : '手动') : '全自动', manual ? (prot ? 'auto' : 'on') : 'auto');
    // autopilot channels: in mode AUTO every channel is flown by the guidance whatever its switch says
    for (const x of AXES) {
      const b = this.axisBtns[x.id], v = st.axis?.[x.id] ?? (x.id === 'bf' ? 'AUTO' : x.man), auto = !manual || v === 'AUTO';
      const txt = auto ? '自动' : '手动', cls = `${auto ? 'auto' : 'man'}${manual ? '' : ' dim'}`;
      if (b._t !== txt) { b._t = txt; b.querySelector('i').textContent = txt; }
      if (b._c !== cls) { b._c = cls; b.className = cls; }
    }
    // the row has room for five chips: gear only matters in the air, chute and brakes only on the ground
    const onGnd = !!gear.wow?.some(Boolean) || st.status === 'ROLLOUT' || st.status === 'STOPPED';
    const show = (el, on) => { if (el._on !== on) { el._on = on; el.style.display = on ? '' : 'none'; } };
    show(c.gear, !onGnd); show(c.chute, onGnd); show(c.brake, onGnd);
    // airframe health: a chip with a thin bar, amber below 70 %, red below 40 %
    const hull = st.inc ? st.inc.hull : 100, hc = `fs-hull${hull < 40 ? ' bad' : hull < 70 ? ' mid' : ''}`;
    const ht = `机体 ${Math.round(hull)}%`;
    if (c.hull._t !== ht) { c.hull._t = ht; c.hull.querySelector('em').textContent = ht; c.hull.querySelector('s').style.transform = `scaleX(${Math.max(0, hull) / 100})`; }
    if (c.hull._c !== hc) { c.hull._c = hc; c.hull.className = hc; }
    const gp = gear.pos ?? 0, gf = st.inc?.gear_fault;
    set(c.gear, gf ? '起落架 卡住' : gp > 0.98 ? '起落架 已放' : gp > 0.02 ? '起落架 放下中' : '起落架 收起', gf ? 'bad' : gp > 0.98 ? 'ok' : gp > 0.02 ? 'mid' : '');
    const sb = (st.surf?.speedbrake ?? 0) / SB_MAX * 100;
    set(c.sb, `减速板 ${Math.round(sb)}%`, sb > 5 ? 'mid' : '');
    set(c.chute, st.chute_jettisoned ? '减速伞 已抛' : (st.chute || 0) > 0.01 ? '减速伞 展开' : '减速伞', (st.chute || 0) > 0.01 ? 'ok' : '');
    set(c.brake, (st.brakes || 0) > 0.05 ? (st.inc?.tyre ? `刹车 ● ${st.inc.tyre === 'left' ? '仅右' : '仅左'}` : '刹车 ●') : '刹车', (st.brakes || 0) > 0.05 ? 'ok' : '');
    // the systems button carries the hydraulic state, so a lost system shows without opening the panel
    const hyd = st.sys ? st.sys.hyd : 3, cgBad = st.sys && st.sys.cg.state !== 'ok';
    const sysT = `液压 ${hyd}/3${cgBad ? ' · 重心' : ''}`, sysC = `fs-sysbtn${hyd < 2 ? ' bad' : hyd < 3 || cgBad ? ' mid' : ''}`;
    if (this.sysBtn._t !== sysT) { this.sysBtn._t = sysT; this.sysBtn.textContent = sysT; }
    if (this.sysBtn._c !== sysC) { this.sysBtn._c = sysC; this.sysBtn.className = sysC; }
    const t = manual ? '交给自动驾驶' : '我来驾驶';
    if (this.modeBtn._t !== t) { this.modeBtn._t = t; this.modeBtn.textContent = t; }
    // the four numbers a pilot flies by: speed, height, sink, distance to the runway in use
    const g = st.gnc || {}, a = st.air || {}, r = this.reads;
    const put = (el, text, cls = '') => { if (el._t !== text) { el._t = text; el.textContent = text; } if (el._c !== cls) { el._c = cls; el.className = cls; } };
    const w = st.warn || {};
    // a bird in the air-data probe: no airspeed on the displays (the simulator still flies the real one)
    if (st.inc?.airdata_bad) put(r.keas, '- - -', 'bad');
    else put(r.keas, isFinite(a.keas) ? String(Math.round(a.keas)) : '—', w.valid && (w.overspeed || w.stall) ? 'bad' : '');
    const hG = a.agl_gear ?? a.agl;
    put(r.agl, isFinite(hG) ? (hG < 100 ? Math.max(hG, 0).toFixed(1) : String(Math.round(hG))) : '—');
    put(r.vs, isFinite(a.vs) ? (Math.abs(a.vs) < 10 ? a.vs.toFixed(1) : String(Math.round(a.vs))) : '—');
    const dt = st.rwy?.dist_thr || {}, thr = dt[g.rwy] ?? Math.min(...Object.values(dt).filter(isFinite));
    put(r.rng, isFinite(thr) ? (thr / 1000).toFixed(thr < 20000 ? 1 : 0) : '—');
    // second line: energy against the plan, runway, Mach, wind
    const parts = [];
    if (g.rwy) parts.push(`RWY <b>${g.rwy}</b>`);
    if (isFinite(g.energy_err) && /TAEM/.test(g.phase || '')) parts.push(`能量 <b class="${Math.abs(g.energy_err) > 600 ? 'bad' : ''}">${g.energy_err >= 0 ? '+' : ''}${Math.round(g.energy_err)}</b> m`);
    if (isFinite(a.mach) && a.mach > 0.6) parts.push(`Mach <b>${a.mach.toFixed(2)}</b>`);
    if (st.env) parts.push(`风 <b>${st.env.wind.toFixed(0)}</b> m/s ${String(Math.round(st.env.dir)).padStart(3, '0')}°`);
    const info = parts.join(' · ');
    if (this.el.info._t !== info) { this.el.info._t = info; this.el.info.innerHTML = info; }
  }

  /** the one line that tells the pilot what to do next */
  _cue(st, manual) {
    const g = st.gnc || {}, fd = st.fd, gear = st.gear || {}, a = st.air || {}, cmd = st.cmd || {};
    const k = (s) => `<kbd>${s}</kbd>`;
    if (st.status === 'CRASHED') return `<span class="bad">坠毁</span> — 按 ${k('R')} 重飞`;
    if (st.status === 'STOPPED') return `<span class="ok">已停稳</span> — 按 ${k('R')} 再飞一次`;
    // jet ferry: the powered part of the flight has its own cues; after the hand-over a pilot who has not cut
    // the engines yet is told to first
    if (st.pw && (!st.pw.glide || st.pw.rto)) return this._jetCue(st, manual);
    if (st.pw && manual && st.pw.eng.run.some(Boolean) && st.status === 'FLIGHT') return `<span class="hot">关车：按两次 ${k('V')}</span> — 转入滑翔进场，跟上指引`;
    if (!manual) return `自动驾驶中 — 按 ${k('M')} 接手`;
    if (!fd) return '等待制导…';
    const ax = st.axis || {}, inc = st.inc || {};
    const onGnd = !!gear.wow?.some(Boolean);
    if (onGnd) {
      const gs = a.gs ?? 0, out = [];
      if (!gear.wow[0]) out.push('松杆，让机头落下');
      if (fd.chute && !(st.chute > 0.005) && !st.chute_jettisoned && gs > 32) out.push(`放减速伞 ${k('C')}`);
      if (fd.brakes > 0 && !(st.brakes > 0.05)) out.push(`按住刹车 ${k('B')}`);
      const cross = st.rwy?.cross ?? 0;
      if (Math.abs(cross) > 6 || Math.abs(fd.steer) > 2) out.push(`保持中线 ${k(fd.steer < 0 ? 'Q' : 'E')}`);
      return out.join(' · ') || '保持中线滑跑';
    }
    const out = [];
    if (inc.gear_fault) out.push(`<span class="hot">起落架卡住：再按两次 ${k('G')}</span>`);
    // lightning took the flight-director display: no guidance to follow (the autopilot channels still fly)
    if (inc.fd_lost) {
      out.push('<span class="bad">飞行指引失效</span>，保持姿态和速度，十几秒后恢复');
      return out.join(' · ');
    }
    if (fd.gear && !gear.down_cmd && !inc.gear_fault) out.push(`<span class="hot">放起落架 ${k('G')}</span>`);
    if (g.phase === 'PLAN') out.push('制导规划中，先保持滑翔');
    // channels the autopilot holds are not the pilot's to correct
    const dB = wrap180(fd.bank - (cmd.bank ?? 0)), dA = fd.alpha - (cmd.alpha ?? fd.alpha);
    // (path law: the stick the director asks for against the one held; a protection at work says so instead)
    const prot = st.path?.prot, pth = st.law === 'path' && st.path?.on;
    if (prot) out.push(PROT[prot][1]);
    if (ax.roll !== 'AUTO') { if (dB > 4) out.push(`向右压杆 ${k('D')}`); else if (dB < -4) out.push(`向左压杆 ${k('A')}`); }
    if (ax.pitch !== 'AUTO' && !prot) {
      const d = pth ? ((fd.stick ?? 0) - (this._stickF || 0)) * 5.5 : dA;    // (as the diamond: 0.15 of the stick)
      if (d > 0.8) out.push(`带杆 ${k('S')}`); else if (d < -0.8) out.push(`推杆 ${k('W')}`);
    }
    const dS = (fd.speedbrake - (st.surf?.speedbrake ?? 0)) / SB_MAX;
    if (ax.sb !== 'AUTO') { if (dS > 0.18) out.push(`开减速板 ${k('X')}`); else if (dS < -0.18) out.push(`收减速板 ${k('Z')}`); }
    if (/FLARE/.test(g.sub || '') && !out.length && ax.pitch !== 'AUTO') out.push('拉平：轻轻带杆，让下沉率降到 1 m/s 以内');
    const held = AXES.filter((x) => x.id !== 'bf' && ax[x.id] === 'AUTO').map((x) => x.name);
    // (the glide no longer reaches the runway: said first, whatever else there is to do)
    const rc = this.reach(st);
    if (!out.length && held.length && !(rc && !rc.ok)) return `<span class="ok">${held.join('、')}自动</span> · ${pth ? '想按规划飞，就把圆圈套进菱形' : '其余跟上指引'}`;
    if (rc && !rc.ok) out.unshift(`<span class="bad">照现在的能量可能滑不到跑道</span>：对准跑道少转弯${(st.surf?.speedbrake ?? 0) > 20 ? '，收减速板' : ''}`);
    return out.join(' · ') || `<span class="ok">${pth ? '圆圈在菱形里，保持' : '跟上指引了，保持'}</span>`;
  }

  // ------------------------------------------------------------------ the guidance in the view
  /** The flight director as one mark for the HUD (ui/hud.js): where the guidance diamond sits relative to the
   *  flight-path marker - x right, y up, -1..1; the pilot flies the circle into the diamond.  y is the pitch stick
   *  the director asks for less the one held (path law; the stick is smoothed, a keyboard taps it) or the error
   *  of the angle-of-attack command ('real'), x the error of the bank command.  A channel the autopilot or a
   *  protection is flying asks for nothing.  null: no director (autopilot, on the ground, display lost). */
  fdCue(st, inp) {
    const now = performance.now(), dt = clamp((now - (this._cueT || now)) / 1000, 0, 0.1);
    this._cueT = now;
    this._stickF = (this._stickF || 0) + ((inp?.pitch || 0) - (this._stickF || 0)) * (1 - Math.exp(-dt / 0.25));
    if (!this.active || !st || st.mode !== 'MANUAL' || st._replay) return null;
    if (st.status !== 'FLIGHT' || st.gear?.wow?.some(Boolean)) return null;
    const fd = st.fd, cmd = st.cmd || {}, ax = st.axis || {};
    if (!fd || !isFinite(fd.alpha) || st.inc?.fd_lost || st.gnc?.phase === 'PLAN') return null;
    if (!st.gnc && !(st.pw && !st.pw.glide)) return null;
    const pth = st.law === 'path' && st.path?.on, prot = st.path?.prot;
    let y = ax.pitch === 'AUTO' || prot === 'ground' || prot === 'speed' ? 0
      : pth ? (fd.stick ?? 0) - this._stickF : (fd.alpha - (cmd.alpha ?? fd.alpha)) / 3.5;
    if ((prot === 'alpha' || prot === 'flare') && y > 0) y = 0;         // nothing more to pull there
    const x = ax.roll === 'AUTO' ? 0 : wrap180(fd.bank - (cmd.bank ?? 0)) / 30;
    return { x: clamp(x, -1, 1), y: clamp(y, -1, 1) };
  }

  /** The glide range for the maps (ui/hud.js _drawReach): the simulator's estimate (st.reach) and whether the
   *  landing runway's threshold is inside it.  null under power and on the ground; from the pull-up of the
   *  approach on, where the estimate's reserve for the flare is what is being flown, nothing is judged. */
  reach(st) {
    const r = st?.reach;
    if (!this.active || !r || st.status !== 'FLIGHT' || st._replay) return null;
    const d = Math.hypot(st.pos[0], st.pos[1]);
    const thr = st.rwy?.dist_thr?.[st.gnc?.rwy] ?? d;
    // (toward the runway, at the distance of its threshold; track clockwise from north)
    const brg = Math.atan2(-st.pos[0], -st.pos[1]) - (st.air?.track ?? 0) * D2R;
    const fin = /PREFLARE|IGS|FLARE/.test(st.gnc?.sub || '') || ((st.air?.agl ?? 0) < 600 && thr < 4000);
    return { r: r.r, turn: r.turn, ok: fin || reachHas(r, thr * Math.cos(brg), thr * Math.sin(brg)) };
  }

  // ------------------------------------------------------------------ where to fly
  /** The targets of this flight for the HUD markers and the radar scope (ui/hud.js): [{ e, n, h, name, next }] in
   *  the site frame [m], next = the one to fly to now.  Always the destination runway; in a jet ferry that is
   *  still under power also the en-route point its guidance steers to (the gate on the extended centreline, or
   *  the fix beyond it).  Nothing on the ground after landing and on short final, where the runway is the view. */
  navMarks(st) {
    if (!this.active || !st || !this.world?.runway) return null;
    if (st.status !== 'FLIGHT' && st.status !== 'TAKEOFF') return null;
    const rw = this.world.runway, d = Math.hypot(st.pos[0], st.pos[1]);
    const end = st.gnc?.rwy || st.pw?.dest || '';
    const out = [];
    const tel = st.pw && !st.pw.glide ? st.pw.tel : null;
    if (tel && st.pw.lh?.leg === 1 && st.pw.lh.exit) {
      // long haul leg 1: the exit point toward the destination is all there is to fly to
      const x = st.pw.lh.exit;
      return [{ e: x[0], n: x[1], h: tel.target?.alt ?? st.pos[2], name: `出境点 · 飞往${st.pw.lh.to_zh}`, next: true }];
    }
    const wp = tel && (tel.wp || (tel.phase === 'ENROUTE' || tel.phase === 'CLIMB' || tel.phase === 'ORBIT' ? tel.gate : null));
    if (wp) {
      const gate = tel.gate && Math.hypot(wp[0] - tel.gate[0], wp[1] - tel.gate[1]) < 50;
      out.push({ e: wp[0], n: wp[1], h: tel.target?.alt ?? st.pos[2], name: tel.phase === 'ORBIT' ? '入口点 · 盘旋爬升' : gate ? '入口点' : '转弯点', next: true });
    }
    if (d > 3000 || (st.air?.agl ?? 0) > 600) {
      out.push({ e: 0, n: 0, h: rw.elevation || 0, name: `${this.site.short_zh || this.site.name_zh || '目的地'}${end ? ` ${end} 号跑道` : ''}`, next: !wp });
    }
    return out.length ? out : null;
  }

  // ------------------------------------------------------------------ flight director instrument
  _drawFd(st, inp, manual) {
    const cv = this.el.fd, g = cv.getContext('2d'), k = this.fdDpr;
    g.setTransform(k, 0, 0, k, 0, 0);
    g.clearRect(0, 0, 344, 118);
    const a = st.air || {}, fd = st.fd || {}, cmd = st.cmd || {}, w = st.warn || {};
    const FDc = '#ffb547', CMDc = '#59d2ff', ACT = '#eef4fa', DIM = 'rgba(160,190,220,0.45)';
    g.lineCap = 'round'; g.textBaseline = 'middle';
    const text = (s, x, y, col = DIM, size = 10, align = 'center', wt = 500) => { g.font = `${wt} ${size}px "JetBrains Mono", Consolas, monospace`; g.fillStyle = col; g.textAlign = align; g.fillText(s, x, y); };
    // lightning: the flight-director display is lost (no amber marks); a channel the autopilot holds is flown
    // onto the amber mark for the pilot, so it gets no cyan mark of its own: its title says AUTO instead
    const ax = st.axis || {}, fdLost = !!st.inc?.fd_lost;
    const showFd = isFinite(fd.alpha) && !fdLost;
    const autoA = manual && ax.pitch === 'AUTO', autoB = manual && ax.roll === 'AUTO', autoS = manual && ax.sb === 'AUTO';
    const showCmdA = manual && !autoA && isFinite(cmd.alpha), showCmdB = manual && !autoB && isFinite(cmd.bank);

    // ---- angle of attack tape (moving scale, +-7 deg around the present alpha)
    {
      const x0 = 34, yc = 62, half = 42, span = 7, al = a.alpha ?? 0, y = (v) => yc - clamp((v - al) / span, -1.08, 1.08) * half;
      text(autoA ? '迎角 α 自动' : '迎角 α', x0 + 4, 9, autoA ? FDc : DIM, 9.5);
      g.strokeStyle = DIM; g.lineWidth = 1; g.beginPath(); g.moveTo(x0, yc - half); g.lineTo(x0, yc + half); g.stroke();
      if (w.valid && isFinite(w.alpha_stall) && w.alpha_stall - al < span) {         // lift maximum and beyond
        g.strokeStyle = '#ff6b5a'; g.lineWidth = 4; g.beginPath(); g.moveTo(x0 + 3, y(w.alpha_stall)); g.lineTo(x0 + 3, yc - half); g.stroke();
      }
      g.lineWidth = 1; g.strokeStyle = DIM;
      for (let v = Math.ceil(al - span); v <= al + span; v++) {
        const big = v % 5 === 0, yy = y(v);
        g.beginPath(); g.moveTo(x0, yy); g.lineTo(x0 - (big ? 7 : 3.5), yy); g.stroke();
        if (big && Math.abs(yy - yc) > 9) text(String(v), x0 - 10, yy, DIM, 9, 'right');
      }
      if (showCmdA) { const yy = y(cmd.alpha); g.strokeStyle = CMDc; g.lineWidth = 2.2; g.beginPath(); g.moveTo(x0 + 2, yy); g.lineTo(x0 + 13, yy); g.stroke(); }
      if (showFd) {
        const yy = y(fd.alpha);
        g.fillStyle = FDc; g.beginPath(); g.moveTo(x0 + 2, yy); g.lineTo(x0 + 12, yy - 5.5); g.lineTo(x0 + 12, yy + 5.5); g.closePath(); g.fill();
        text(fd.alpha.toFixed(1), x0 + 15, clamp(yy, yc - half, yc + half) + (Math.abs(yy - yc) < 9 ? (yy < yc ? -11 : 11) : 0), FDc, 9.5, 'left');
      }
      g.fillStyle = ACT; g.beginPath(); g.moveTo(x0 - 1, yc); g.lineTo(x0 - 9, yc - 4.5); g.lineTo(x0 - 9, yc + 4.5); g.closePath(); g.fill();
      text(`${al.toFixed(1)}°`, x0 + 4, 110, ACT, 11, 'center', 600);
    }
    // ---- bank: roll scale with the vehicle seen from behind
    {
      const cx = 148, cy = 70, r = 46, bank = a.bank ?? a.phi ?? 0;
      const pt = (deg, rr) => [cx + Math.sin(deg * D2R) * rr, cy - Math.cos(deg * D2R) * rr];
      text(autoB ? '倾侧 自动' : '倾侧', cx, 9, autoB ? FDc : DIM, 9.5);
      g.strokeStyle = DIM; g.lineWidth = 1; g.beginPath(); g.arc(cx, cy, r, (-90 - 70) * D2R, (-90 + 70) * D2R); g.stroke();
      for (const d of [-60, -45, -30, -20, -10, 0, 10, 20, 30, 45, 60]) {
        const L = d % 30 === 0 ? 7 : 4, p = pt(d, r), q = pt(d, r + L);
        g.beginPath(); g.moveTo(p[0], p[1]); g.lineTo(q[0], q[1]); g.stroke();
      }
      const bug = (deg, col, rr, size) => {
        const d = clamp(deg, -72, 72), p = pt(d, rr), ang = d * D2R;
        g.save(); g.translate(p[0], p[1]); g.rotate(ang); g.fillStyle = col;
        g.beginPath(); g.moveTo(0, 0); g.lineTo(-size, -size * 1.5); g.lineTo(size, -size * 1.5); g.closePath(); g.fill(); g.restore();
      };
      if (showFd) bug(fd.bank, FDc, r + 9, 5.5);
      if (showCmdB) { const p = pt(clamp(cmd.bank, -72, 72), r - 1), q = pt(clamp(cmd.bank, -72, 72), r - 11); g.strokeStyle = CMDc; g.lineWidth = 2.4; g.beginPath(); g.moveTo(p[0], p[1]); g.lineTo(q[0], q[1]); g.stroke(); }
      // vehicle symbol, banked
      g.save(); g.translate(cx, cy); g.rotate(clamp(bank, -85, 85) * D2R);
      g.strokeStyle = ACT; g.lineWidth = 2.2;
      g.beginPath(); g.moveTo(-30, 0); g.lineTo(-7, 0); g.moveTo(7, 0); g.lineTo(30, 0); g.moveTo(0, -5); g.lineTo(0, -16); g.stroke();
      g.beginPath(); g.arc(0, 0, 5, 0, Math.PI * 2); g.stroke();
      g.fillStyle = ACT; g.beginPath(); g.moveTo(0, -r + 2); g.lineTo(-4, -r + 10); g.lineTo(4, -r + 10); g.closePath(); g.fill();
      g.restore();
      const side = (v) => (Math.abs(v) < 0.5 ? '0' : `${v > 0 ? 'R' : 'L'}${Math.abs(v).toFixed(0)}`);
      text(side(bank) + '°', cx - 26, 110, ACT, 11, 'center', 600);
      if (showFd) text('指引 ' + side(fd.bank), cx + 26, 110, FDc, 10);
    }
    // ---- speedbrake (jet ferry before the cut: the throttle)
    if (st.pw && !st.pw.glide && st.pw.eng) this._fdThrottle(g, st, manual, text, { DIM, FDc, CMDc, ACT });
    else {
      const x0 = 236, y0 = 20, hh = 78, sb = clamp((st.surf?.speedbrake ?? 0) / SB_MAX, 0, 1);
      text(autoS ? '减速板 自动' : '减速板', x0 + 7, 9, autoS ? FDc : DIM, 9.5);
      g.fillStyle = 'rgba(255,255,255,0.07)'; g.fillRect(x0, y0, 14, hh);
      g.fillStyle = 'rgba(238,244,250,0.75)'; g.fillRect(x0, y0 + hh * (1 - sb), 14, hh * sb);
      g.strokeStyle = DIM; g.lineWidth = 1; g.strokeRect(x0 + 0.5, y0 + 0.5, 13, hh - 1);
      if (manual && !autoS) { const yy = y0 + hh * (1 - clamp(inp.sb ?? 0, 0, 1)); g.strokeStyle = CMDc; g.lineWidth = 2.2; g.beginPath(); g.moveTo(x0 - 4, yy); g.lineTo(x0 + 18, yy); g.stroke(); }
      if (isFinite(fd.speedbrake) && !fdLost) {
        const yy = y0 + hh * (1 - clamp(fd.speedbrake / SB_MAX, 0, 1));
        g.fillStyle = FDc; g.beginPath(); g.moveTo(x0 + 15, yy); g.lineTo(x0 + 24, yy - 5); g.lineTo(x0 + 24, yy + 5); g.closePath(); g.fill();
      }
      text(`${Math.round(sb * 100)}%`, x0 + 7, 110, ACT, 11, 'center', 600);
    }
    // ---- stick position (what the keys / the touch stick are asking for)
    {
      const cx = 304, cy = 60, s = 27;
      text('操纵杆', cx, 9, DIM, 9.5);
      g.strokeStyle = DIM; g.lineWidth = 1; g.strokeRect(cx - s + 0.5, cy - s + 0.5, 2 * s - 1, 2 * s - 1);
      g.beginPath(); g.moveTo(cx - s, cy); g.lineTo(cx + s, cy); g.moveTo(cx, cy - s); g.lineTo(cx, cy + s); g.stroke();
      const px = cx + clamp(inp.roll ?? 0, -1, 1) * (s - 5), py = cy + clamp(inp.pitch ?? 0, -1, 1) * (s - 5);
      g.fillStyle = manual ? CMDc : DIM; g.beginPath(); g.arc(px, py, 4.5, 0, Math.PI * 2); g.fill();
      const yw = clamp(inp.yaw ?? 0, -1, 1);
      g.fillStyle = 'rgba(255,255,255,0.07)'; g.fillRect(cx - s, cy + s + 6, 2 * s, 5);
      g.fillStyle = manual ? CMDc : DIM; g.fillRect(cx + Math.min(0, yw) * s, cy + s + 6, Math.abs(yw) * s || 1, 5);
      text('舵', cx, 110, DIM, 9.5);
    }
    if (fdLost) {
      g.fillStyle = 'rgba(8,10,14,0.75)'; g.fillRect(96, 26, 104, 18);
      text('飞行指引失效', 148, 35, '#ff6b5a', 11, 'center', 700);
    }
  }

  // ------------------------------------------------------------------ score card
  /** the replay was left: back to the score card it was started from (not after a new flight has begun) */
  replayEnded() { if (this.active && this._scored && this._report) this.el.score.classList.add('on'); }

  /** personal records, per site / kind of flight / departure / difficulty: { best, grade, n } (hand-flown landings) */
  _records() { try { return JSON.parse(localStorage.getItem('pl.fs.records') || '{}') || {}; } catch { return {}; } }
  _recordKey(difficulty = this.difficulty) { return [this.field || 'ksc', this.kind, this.kind === 'long' ? this.lroute : this.kind === 'jet' ? this.jfrom : this.from, difficulty].join('|'); }
  /** count this landing; returns the line for the score card ('' for the autopilot's and the lesson's landings) */
  _record(L, total, grade) {
    if (!this._flightKey || L.pilot !== 'MANUAL') return '';
    const all = this._records(), r = all[this._flightKey] || { best: -1, grade: '', n: 0 };
    const prev = r.best, first = r.n === 0;
    r.n++;
    if (!L.crash && Math.round(total) > r.best) { r.best = Math.round(total); r.grade = grade; }
    all[this._flightKey] = r;
    try { localStorage.setItem('pl.fs.records', JSON.stringify(all)); } catch { /* private mode */ }
    const nth = `这条航线第 ${r.n} 次手动着陆`;
    if (first) return nth;
    if (!L.crash && Math.round(total) > prev) return `<span class="ok">新纪录！</span>${prev >= 0 ? `之前最好 ${prev} 分 · ` : ''}${nth}`;
    return `${r.best >= 0 ? `个人最好 ${r.best} 分（${r.grade}）· ` : ''}${nth}`;
  }

  _showScore(L) {
    this._report = L;
    const s = L.score || { items: [], total: 0, grade: 'F' };
    const td = L.td, stop = L.stop;
    // full-mark bands of this flight's difficulty (sim/scoring.py); the strict set if the simulator sent none
    const T = L.targets || { sink: [0, 1.0], point: [300, 1100], centreline: [0, 3], speed: [180, 215] };
    const val = {
      sink: td ? `${td.sink.toFixed(2)} m/s <i>（${(td.sink * FT).toFixed(1)} ft/s，目标 ≤ ${T.sink[1].toFixed(1)}）</i>` : '—',
      point: td ? (td.on_runway ? `RWY${td.rwy} 入口后 ${Math.round(td.past_thr)} m <i>（目标 ${T.point[0]}–${T.point[1]}）</i>` : '<span class="bad">落在跑道外</span>') : '—',
      centreline: td ? `${Math.abs(td.cross).toFixed(1)} m ${Math.abs(td.cross) < 0.5 ? '' : td.cross > 0 ? '偏右' : '偏左'} <i>（目标 ≤ ${T.centreline[1]}）</i>` : '—',
      speed: td ? `${Math.round(td.keas)} KEAS <i>（目标 ${T.speed[0]}–${T.speed[1]}）</i>` : '—',
      rollout: stop ? (stop.on_runway ? `滑跑 ${Math.round(stop.roll)} m，${Math.round(stop.time)} s 停稳` : '<span class="bad">冲出跑道</span>') : '—',
    };
    const notes = [];
    if (L.crash) notes.push(`<span class="bad">${this.hooks.zh('CRASH - ' + L.crash)}</span>`);
    if (L.scrapes && L.scrapes.length) notes.push(`擦地：${L.scrapes.map((r) => REGION[r] || r).join('、')}`);
    if (L.bounces) notes.push(`弹跳 ${L.bounces} 次`);
    if (td) notes.push(`接地姿态：俯仰 ${td.pitch.toFixed(1)}°，坡度 ${Math.abs(td.bank).toFixed(1)}°`);
    if (td && td.cg && td.cg !== 'ok') notes.push(`<span class="bad">接地时重心超限（偏${{ fwd: '前', aft: '后', left: '左', right: '右' }[td.cg]}）</span>`);
    if (td && td.hyd < 3) notes.push(`<span class="bad">接地时只剩 ${td.hyd} 套液压</span>`);
    if (td && td.mass) notes.push(`着陆重量 ${(td.mass / 1000).toFixed(1)} t`);
    // airframe health and the incidents of this flight (notes only: they do not change the score)
    if (L.hull !== null && L.hull !== undefined) {
      const h = Math.round(L.hull);
      notes.push(h >= 100 ? '机体完好 100%' : `<span class="${h < 40 ? 'bad' : ''}">机体健康 ${h}%</span>`);
    }
    if (L.incidents && L.incidents.length) {
      const name = { bird: '鸟撞', lightning: '雷击', apu_fail: 'APU 故障', fuel_leak: '燃料泄漏', gear_fault: '起落架卡住', tyre: '爆胎', engine_fail: '发动机失效', ingest: '发动机吸鸟' };
      const counts = {};
      for (const id of L.incidents) counts[id] = (counts[id] || 0) + 1;
      const list = Object.entries(counts).map(([id, n]) => (name[id] || id) + (n > 1 ? ` ×${n}` : '')).join('、');
      notes.push(L.crash ? `遭遇的意外：${list}` : `<span class="ok">化解了 ${L.incidents.length} 次意外：${list}</span>`);
    }
    const pw = L.powered;
    if (pw && pw.lh) {
      const lh = pw.lh, l1 = lh.leg1 || {};
      notes.push(`长线航程 ${fmtKm(lh.dist)} km：${l1.roll ? `${l1.dep_end} 号跑道起飞滑跑 ${l1.roll} m、${l1.lof_keas} KEAS 离地，` : ''}爬升出境用了 ${fmtH(l1.t || 0)}；`
        + `跨洋巡航 ${fmtKm(lh.cruise_dist)} km、${fmtH(lh.cruise_time)}，空中加油 ${lh.refuels} 次（共加 ${Math.round(lh.took / 1000)} t）`);
    }
    if (pw) {
      if (pw.roll) notes.push(`起飞：${pw.local ? '本场' : pw.dep} ${pw.dep_end} 号跑道，滑跑 ${pw.roll} m，${pw.lof_keas} KEAS 离地`);
      notes.push(`${pw.lh ? '进场段' : ''}耗油 ${(pw.fuel_used / 1000).toFixed(1)} t，剩 ${(pw.fuel_left / 1000).toFixed(1)} t`);
      if (pw.cut) {
        const why = { 'cut point': '关车点', 'cut point passed (energy high)': '已过关车点（能量偏高）', 'engines out': '发动机全部停车', 'fuel exhausted': '燃油耗尽' }[pw.cut.why] || pw.cut.why;
        notes.push(pw.cut.band !== null && pw.cut.band !== undefined
          ? `${why}：距跑道 ${(pw.cut.dist / 1000).toFixed(1)} km、${Math.round(pw.cut.alt)} m 关车转入滑翔（能量带位置 ${pw.cut.band.toFixed(2)}）`
          : `<span class="bad">${why}：距跑道 ${(pw.cut.dist / 1000).toFixed(1)} km、${Math.round(pw.cut.alt)} m 开始无动力滑翔</span>`);
      }
    }
    notes.push(L.pilot === 'MANUAL' ? `手动接地（空中 ${Math.round((L.manual_share || 0) * 100)}% 的时间由你驾驶）` : '由自动驾驶接地');
    this.el.scoreBody.innerHTML = html`
      <div class="fs-flown">${this.routeName || ''}${L.difficulty ? ` · 难度：${(DIFFICULTIES.find((d) => d.id === L.difficulty) || {}).name || L.difficulty}` : ''}</div>
      <div class="fs-grade g${s.grade}"><b>${s.grade}</b><div><strong>${GRADE_TEXT[s.grade] || ''}</strong><span>${s.total.toFixed(0)} / 100 分</span><em class="fs-best">${this._record(L, s.total, s.grade)}</em></div></div>
      <table class="fs-items">${s.items.map((it) => `<tr><td>${ITEM_LABEL[it.key] || it.key}</td><td>${val[it.key] ?? ''}</td>
        <td><div class="fs-bar"><i style="width:${(it.pts / it.max * 100).toFixed(0)}%"></i></div></td><td>${it.pts.toFixed(0)}<em>/${it.max}</em></td></tr>`).join('')}</table>
      <canvas class="fs-debrief" title="左：进近剖面（实际航迹对比制导剖面）；右：接地前 15 秒的主轮高度和下沉率"></canvas>
      <ul class="fs-notes">${notes.map((n) => `<li>${n}</li>`).join('')}</ul>`;
    this.el.score.classList.add('on');
    // the lesson has its own closing card over this one: no replay from there
    this.el.score.querySelector('[data-a="replay"]').style.display = this._lesson || !this.link.recSpan ? 'none' : '';
    // debrief chart from the flight recorder (the recording runs on for 12 s after the flight has ended)
    const cv = this.el.scoreBody.querySelector('.fs-debrief'), track = this.link.track;
    const drawn = drawDebrief(cv, { track, runway: this.world?.runway, end: td?.rwy, td, tEnd: track.length ? track[track.length - 1][0] : null,
      targets: L.targets, approach: this.hooks.plan?.()?.approach });
    if (!drawn) cv.remove();
  }
}
