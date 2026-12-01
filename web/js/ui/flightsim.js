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
import { strokeText } from './strokefont.js';
import { drawRouteMap, routeButtons, routeInfo as lhRouteInfo, fmtH, fmtKm } from './longhaul.js';
// canvas faces: the UI face for Chinese captions, the avionics stroke font for numbers (ui/strokefont.js)
const UIF = 'Bahnschrift, "Microsoft YaHei UI", "Microsoft YaHei", "PingFang SC", sans-serif';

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
// propellant left in the forward / aft tanks -> weight and centre of gravity, and what the OMS engines and the
// reaction-jet backup still have to burn
export const FUELS = [
  { id: 'nominal', name: '标准', desc: 'APU 燃料按航程带足余量（停稳后还剩一半多），配载正常；后舱推进剂够 OMS 发动机烧一分半钟' },
  { id: 'apu_low', name: 'APU 燃料告急', desc: '不管的话一台 APU 中途烧干、另一台也所剩无几：平稳段关一台省油，落地前再开' },
  { id: 'cg_fwd', name: '重心偏前', desc: '前舱推进剂没排掉：落地前把它排放掉（后舱别跟着排，那是 OMS 发动机的燃料）' },
  { id: 'lateral', name: '左右不平衡', desc: '左后舱比右后舱重：用交输配平' },
  { id: 'heavy', name: '超重 + 缺油', desc: '推进剂多、重心偏、APU 油少：推进剂可以排掉减重，也可以留给 OMS 发动机补能，自己权衡' },
  { id: 'payload', name: '带载返场', desc: '货舱里带回一颗卫星：重心超后限、超过最大着陆重量。排后舱把重心拉回来——前舱是唯一的配重，别排；重量减不下来，按超重着陆' },
  { id: 'random', name: '随机', desc: '起飞后自己看系统面板' },
];

// in-flight incidents (sim/incidents.py) are not a choice: every flight draws its own (level 'random'; the lesson
// has none)
// how much the simulator helps and how strictly it judges (sim/simulator.py ASSIST, sim/scoring.py BANDS)
export const DIFFICULTIES = [
  { id: 'easy', name: '轻松', desc: '看着窗外飞：推拉杆直接抬高 / 压低飞行轨迹，松杆就保持；想往哪飞都行，系统只在快失速、超速、要撞地时出手，接地前自动拉平；起落架和减速板自动；评分宽松，机体更耐摔' },
  { id: 'normal', name: '标准', desc: '同样是推拉杆飞轨迹、松杆保持，带失速 / 超速 / 近地保护，但近地保护介入更晚、更硬，想落得轻、落得准要自己拉平；减速板默认自动，忘了放起落架会替你放；评分和机体强度比真实标准宽一些' },
  { id: 'real', name: '真实', desc: '轨道器原本的操纵：推拉杆改变迎角指令，没有任何保护；按真实着陆指标评分（下沉率 ≤ 1 m/s、接地点 300–1100 m……）' },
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
  ['J / K', '前舱 / 后舱推进剂排放（再按一次停止；离地 1500 m 以下或放轮后阀门锁死）：减重、调重心，但排掉的就不能再烧了'],
  ['F', 'OMS 发动机点火 / 关机：烧后舱推进剂换推力，滑翔距离不够时补能量（越高越快越划算）'], [', / .', '后舱交输：向左舱 / 向右舱（再按一次关闭）'],
];
// the jet-ferry flights' own keys (shown in the help while one is flown)
const JET_KEYS = [
  ['↑ / ↓', '加 / 减油门（按住连续；发动机运转时方向键上下是油门，推拉杆用 W / S）'],
  ['= / -', '也是加 / 减油门；Shift+= 起飞推力，Shift+- 慢车'], ['Y', '油门：自动油门 ⇄ 手动'],
  ['V V', '关车（两秒内按两次；滑跑中 = 中止起飞）'], ['Shift+1…4', '单台发动机：关车（起火时）/ 空中重新点火（熄火后，170 kt 以上）'],
  ['/', '供油选择：两箱 → 只用前箱 → 只用后箱'], ["; / '", '燃油转输泵：往前箱调 / 往后箱调（再按一次停）'], ['S（地面）', '抬前轮：带杆，飞机按俯仰速率抬头'], ['G', '起落架收 / 放（喷气转场可以收）'],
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
// the airframe's parts (sim/incidents.py PARTS)
const PART = { nose: '机头', wing_l: '左翼', wing_r: '右翼', fuselage: '机身', tail: '垂尾', aft: '后机身', gear_n: '前起落架', gear_l: '左主起落架', gear_r: '右主起落架' };
const ENG = ['左外', '左内', '右内', '右外'];
const TANK = { fwd: '前舱', aft_l: '左后舱', aft_r: '右后舱' };
/** the worst part of the airframe: [id, health %] */
function worstPart(inc) {
  let id = null, h = 100;
  for (const [k, v] of Object.entries(inc?.parts || {})) if (v < h) { h = v; id = k; }
  return [id, id === null ? (inc?.hull ?? 100) : h];
}
/** head (+ = from ahead) and cross (+ = from the right) wind [m/s] on the landing runway end in use */
function rwyWind(st, rw) {
  const end = st.gnc?.rwy || st.pw?.dest, e = st.env;
  if (!rw || !e || !end || !(e.wind > 0)) return null;
  const hdg = rw.heading_deg + (String(end) === String(rw.ends?.[1]) ? 0 : 180), d = (e.dir - hdg) * D2R;
  return { head: e.wind * Math.cos(d), cross: e.wind * Math.sin(d), end };
}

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
  out.push(...sysWarnings(st), ...incWarnings(st, false), ...jetWarnings(st), ...hazWarnings(st));
  if (g.reachable === false && !/A\/L|TOUCH|ROLL/.test(g.phase || '')) {
    out.push(g.energy_high ? { id: 'ehigh', level: 1, text: 'ENERGY HIGH', zh: '能量过高：开减速板、绕大圈' }
      : g.energy === 'turn' ? { id: 'eturn', level: 1, text: 'TURN LIMIT', zh: '速度太快，暂时转不回来' }
        : { id: 'elow', level: 1, text: 'ENERGY LOW', zh: '能量不足，可能飞不到跑道' });
  }
  return out.sort((x, y) => y.level - x.level);
}

/** what is in the air around the flight (sim/hazards.py): a microburst, crossing traffic, a thunderstorm cell */
function hazWarnings(st) {
  const h = st.haz, out = [];
  if (!h) return out;
  if (h.shear) {
    out.push({ id: 'shear', level: 2, text: 'WINDSHEAR', say: 'Windshear',
      zh: { head: '风切变：顶风突增，空速上涨是假象，别推杆、别开减速板', sink: '风切变：下沉气流，带杆跟住下滑线，收减速板', tail: '风切变：转成顺风，空速在掉，收减速板、别提前拉平' }[h.shear.phase] });
  }
  const tf = h.traffic;
  if (tf) {
    const km = ((tf.range ?? 0) / 1000).toFixed(1), zh = tf.turn === 'left' ? '左' : '右';
    out.push(tf.ra ? { id: 'tcasra', level: 2, text: `TURN ${tf.turn.toUpperCase()}`, say: `Turn ${tf.turn}`, zh: `冲突飞机只剩 ${km} km：向${zh}转，从它后面过` }
      : { id: 'tcasta', level: 1, text: 'TRAFFIC', say: 'Traffic', zh: `有客机横穿你的航迹（${km} km，雷达上的琥珀色圆点）：准备向${zh}避让` });
  }
  const tr = (st.air?.track ?? 0) * D2R;
  for (const c of h.cells || []) {
    if (c.in > 0.3) { out.push({ id: 'cellin', level: 1, text: 'WEATHER', zh: '在雷暴单体里：强颠簸、冰雹和雷击，减速、尽快飞出去' }); break; }
    const dx = c.e - st.pos[0], dy = c.n - st.pos[1], d = Math.hypot(dx, dy);
    const along = dx * Math.sin(tr) + dy * Math.cos(tr), off = Math.abs(dx * Math.cos(tr) - dy * Math.sin(tr));
    if (st.status === 'FLIGHT' && along > 0 && d - c.r < 25000 && off < c.r * 1.1 && st.pos[2] < c.top + 1500) {
      out.push({ id: 'cellahead', level: 1, text: 'WX AHEAD', say: 'Weather ahead', zh: `正前方 ${Math.max(0, (d - c.r) / 1000).toFixed(0)} km 是雷暴单体（雷达上的红色区域）：绕开，绕不开就减速穿过` });
      break;
    }
  }
  return out;
}

/** jet ferry (sim/engines.py): engines lost, fuel, the cut point, take-off configuration */
function jetWarnings(st) {
  const p = st.pw, out = [];
  if (!p || !p.eng) return out;
  const e = p.eng, a = st.air || {}, gear = st.gear || {};
  const failed = e.failed.map((f, i) => (f ? i + 1 : 0)).filter(Boolean);
  // (a burning engine is reported as the fire, not as the failure it becomes once shut down)
  const out1 = e.run.map((r, i) => (!r && !e.failed[i] && !e.fire?.[i] ? i + 1 : 0)).filter(Boolean);
  if (out1.length && out1.length < e.run.length && !p.glide && st.status === 'FLIGHT' && e.run.some(Boolean)) {
    out.push({ id: 'flameout', level: 1, text: `ENG ${out1.join(' ')} OUT`, zh: `${out1.join('、')} 号发动机熄火（没坏）：保持 170 kt 以上，按 Shift+${out1[0]} 重新点火`, say: 'Engine out' });
  }
  if (failed.length && !p.glide && !failed.every((n) => e.fire?.[n - 1])) {
    out.push({ id: 'engfail', level: 2, text: `ENG ${failed.join(' ')} FAIL`, say: 'Engine failure',
      zh: st.status === 'TAKEOFF' && (a.keas ?? 0) < 150 ? '发动机失效：中止起飞 — 按住 ↓ 收油门，按住刹车 B' : `${failed.join('、')} 号发动机失效：蹬舵保持方向，继续爬升` });
  }
  const vib = (e.vib || []).map((v, i) => (v && e.run[i] ? i + 1 : 0)).filter(Boolean);
  if (vib.length) {
    const left = Math.min(...vib.map((n) => e.vib_left[n - 1])), hi = vib.some((n) => e.n[n - 1] > 60);
    out.push({ id: 'engvib', level: hi && left < 25 ? 2 : 1, text: `ENG ${vib.join(' ')} VIB`, say: 'Engine vibration',
      zh: `${vib.join('、')} 号发动机振动大：${hi ? `收油门到 60% 以下，或按 Shift+${vib[0]} 关掉它；照这样约 ${Math.round(left)} 秒后起火` : '转速在 60% 以下，暂时撑得住'}` });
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
  const hot = s.apu.map((a, i) => (a.hot && a.on && !a.dead ? i + 1 : 0)).filter(Boolean);
  if (hot.length) {
    const left = Math.min(...s.apu.filter((a) => a.hot && a.on).map((a) => a.hot.left));
    out.push({ id: 'apuhot', level: left < 15 ? 2 : 1, text: `APU ${hot.join(' ')} TEMP`, say: 'A P U temperature',
      zh: `APU ${hot.join('、')} 排气超温：关掉它冷却 30 秒（按 ${hot.map((n) => [8, 9, 0][n - 1]).join(' / ')}），硬撑 ${Math.max(0, Math.round(left))} 秒后抱死` });
  }
  if (s.leak?.length) {
    const aft = s.leak.some((k) => k !== 'fwd');
    out.push({ id: 'propleak', level: 2, text: 'PROP LEAK', say: 'Propellant leak',
      zh: `${s.leak.map((k) => TANK[k]).join('、')}推进剂泄漏：${s.dump_ok ? (aft ? '排放后舱 K，或交输到另一舱、点 OMS 烧掉 F' : '排放前舱 J') : (aft ? '排放阀已锁，交输到另一舱或点 OMS 烧掉 F' : '排放阀已锁，只能等它漏完')}；漏满 40 秒会起火` });
  }
  if (s.rcs?.on) out.push({ id: 'rcs', level: 2, text: 'RCS BACKUP', zh: '姿控喷口在用推进剂勉强稳住姿态：烧完就没了，马上启动 APU' });
  const cg = s.cg && s.cg.state;
  if (cg && cg !== 'ok') {
    // the dump valves are locked low down and with the gear down (sim/systems.py DUMP_MIN_AGL): then the CG stays
    const locked = s.dump_ok === false && (cg === 'fwd' || cg === 'aft');
    out.push({ id: 'cg', level: cg === 'aft' ? 2 : 1, text: `CG ${{ fwd: 'FWD', aft: 'AFT', left: 'LEFT', right: 'RIGHT' }[cg]}`,
      zh: locked ? { fwd: '重心偏前，排放阀已锁：提前带杆、柔和拉平', aft: '重心偏后，排放阀已锁：飞机不稳，动作要小' }[cg]
        : { fwd: '重心偏前：排放前舱 J', aft: '重心偏后：排放后舱 K（飞机会越来越不稳，尽快）', left: '重心偏左：向右舱交输 .', right: '重心偏右：向左舱交输 ,' }[cg] });
  }
  if (s.heavy && st.status === 'FLIGHT' && (!st.pw || st.pw.glide)) {
    out.push({ id: 'heavy', level: 1, text: 'OVERWEIGHT', zh: `超过最大着陆重量 ${((s.mass_ldg - s.mass_max) / 1000).toFixed(1)} t${s.dump_ok ? '：排放推进剂减重，注意重心' : '：接地后先放伞，慢点上刹车'}` });
  }
  const bh = s.brake?.heat ?? 0;
  if (bh >= 0.8) out.push({ id: 'brakehot', level: bh >= 1 ? 2 : 1, text: bh >= 1 ? 'BRAKE OVERHEAT' : 'BRAKES HOT', zh: bh >= 1 ? `刹车超过能量上限（${Math.round(bh * 100)}%），正在衰退：松刹车，靠减速伞` : `刹车很热（${Math.round(bh * 100)}%）：松一点，让减速伞多干活`, say: bh >= 1 ? 'Brakes' : undefined });
  const j = s.jet;
  if (j && st.pw && !st.pw.glide) {
    if (j.usable <= 0 && j.fuel > 1) out.push({ id: 'starve', level: 2, text: 'FUEL STARVATION', zh: '供油的油箱空了：按 / 换供油箱，或用转输泵把油调过来', say: 'Fuel' });
    if (j.leak) out.push({ id: 'jetleak', level: 2, text: 'FUEL LEAK', say: 'Fuel leak', zh: `${j.leak === 'a' ? '后' : '前'}油箱漏油：按 / 改成只用${j.leak === 'a' ? '后' : '前'}箱供油，先把会漏掉的油烧掉` });
    if (j.usable > 0 && j.feed_fault) out.push({ id: 'feed', level: 1, text: 'FUEL FEED', zh: `${j.feed_fault === 'a' ? '后' : '前'}油箱供油阀卡死：用转输泵把那箱油调到${j.feed_fault === 'a' ? "前箱（;）" : "后箱（'）"}` });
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
  // fire first: where, and what puts it out (an engine fire: sim/engines.py; a leak fire: the APU; else the stop)
  const ef = (st.pw?.eng?.fire || []).map((f, i) => (f ? i + 1 : 0)).filter(Boolean);
  if (ef.length) out.push({ id: 'engfire', level: 2, text: `ENG ${ef.join(' ')} FIRE`, zh: `${ef.join('、')} 号发动机起火：按 Shift+${ef[0]} 关掉它`, say: 'Engine fire' });
  {
    const leak = st.sys?.apu?.some((a) => a.leak), down = ground || !!st.gear?.wow?.some(Boolean);
    const burn = (c.fires || []).filter((f) => !(f === 'aft' && (ef.length || leak)));
    if (leak && c.fires?.includes('aft')) out.push({ id: 'fire_apu', level: 2, text: 'FIRE · AFT', say: 'Fire', zh: '后机身起火：泄漏的联氨烧起来了，关掉漏油的 APU' });
    if (burn.length) {
      const names = burn.map((f) => PART[f]).join('、');
      out.push({ id: 'fire', level: 2, text: `FIRE · ${burn[0].toUpperCase().replace('_', ' ')}${burn.length > 1 ? ` +${burn.length - 1}` : ''}`, say: 'Fire',
        zh: down ? `${names}起火：尽快刹停，停稳后消防车来灭` : `${names}起火：尽快落地` });
    }
  }
  const [wp, wh] = worstPart(c);
  if (wh < 40) out.push({ id: 'hull', level: 2, text: 'STRUCTURE', zh: `${PART[wp] || '机体'}严重受损（${Math.round(wh)}%）：别再拉大过载、别超速`, say: 'Structure' });
  if (c.chute_fail) out.push({ id: 'chutefail', level: 1, text: 'CHUTE FAIL', zh: '减速伞没放出来：只能靠刹车，分几次踩，别把刹车烧了' });
  if (c.nws_lost && ground) out.push({ id: 'nws', level: 1, text: 'NWS FAIL', zh: '前轮转向失效：用方向舵和差动刹车保持中线' });
  if (c.tyre) {
    const sd = c.tyre === 'left' ? '左' : '右', other = c.tyre === 'left' ? '右' : '左';
    out.push({ id: 'tyre', level: 1, text: 'TYRE', zh: `${sd}主轮爆胎：向${other}蹬舵 ${c.tyre === 'left' ? 'E' : 'Q'} 保持中线，${sd}侧刹车失效` });
  }
  if (c.brake_fail) {
    const sd = c.brake_fail === 'left' ? '左' : '右', other = c.brake_fail === 'left' ? '右' : '左';
    out.push({ id: 'brakefail', level: 1, text: `BRAKE ${c.brake_fail === 'left' ? 'L' : 'R'} FAIL`, zh: `${sd}轮刹车失效：一刹车就往${other}偏，蹬${sd}舵 ${c.brake_fail === 'left' ? 'Q' : 'E'} 顶住，多靠减速伞` });
  }
  if (ground) return out;
  const hail = last('hail');
  if (hail && st.t - hail.t < 5) out.push({ id: 'hail', level: 2, text: 'HAIL', zh: '冰雹在砸机头和机翼前缘：减速，朝单体边缘飞出去', say: 'Hail' });
  if (c.bf_run === 'run') out.push({ id: 'bfrun', level: 2, text: 'BODY FLAP', say: 'Body flap', zh: st.mode === 'MANUAL' ? '体襟翼失控偏转：按 L 切到手动把它停住，再用 [ / ] 调回来' : '体襟翼失控偏转：自动驾驶几秒内把它隔离并调回' });
  else if (c.bf_run) out.push({ id: 'bftrim', level: 1, text: 'BF TRIM', zh: c.bf_run === 'man' ? '体襟翼自动配平已坏：保持手动别切回去，用 [ / ] 配平' : '体襟翼自动配平已隔离：襟翼不再动，由升降副翼独自配平' });
  if (c.law_lost) out.push({ id: 'gpc', level: 2, text: 'FCS RESTART', say: 'Flight computer', zh: '飞控计算机重启中：没有指引、没有包线保护，推拉杆直接改迎角，动作要小' });
  if (c.hud_lost) out.push({ id: 'hudoff', level: 1, text: 'HUD OFF', zh: '电源故障：平显熄灭，看面板上的空速和高度（Tab 展开全部数据）' });
  if (c.smoke) out.push({ id: 'smoke', level: 1, text: 'SMOKE', zh: '驾驶舱冒烟：看不清就切机外视角 1，一会儿散去' });
  if (c.n_limit) {
    const nz = st.air?.nz ?? 1;
    out.push({ id: 'glimit', level: nz > c.n_limit - 0.15 ? 2 : 1, text: `G LIMIT ${c.n_limit.toFixed(1)}`, zh: `翼梁有裂纹：过载别超过 ${c.n_limit.toFixed(1)} g（现在 ${nz.toFixed(1)}），转弯和拉起都要柔和` });
  }
  if (c.v_limit) {
    const lim = Math.round(c.v_limit.keas), over = (st.air?.keas ?? 0) > c.v_limit.keas;
    out.push({ id: 'vlimit', level: over ? 2 : 1, text: `SPEED LIMIT ${lim}`, zh: over ? `${PART[c.v_limit.part]}前缘蒙皮正在撕裂：减到 ${lim} kt 以下（开减速板 X、带杆）` : `${PART[c.v_limit.part]}前缘蒙皮松动：速度别超过 ${lim} kt` });
  }
  if (c.jam !== null && c.jam !== undefined) out.push({ id: 'jam', level: 1, text: c.jam === 5 ? 'RUDDER JAM' : 'ELEVON JAM', zh: c.jam === 5 ? '方向舵卡死：侧风靠坡度修，接地后用前轮转向和刹车保持方向' : `${ELEVON[c.jam]}升降副翼卡死：其余舵面在补偿，余量变小，动作要柔和` });
  // (a restarting flight computer says so itself: FCS RESTART, no flight director either)
  if (c.fd_lost && !c.law_lost) out.push({ id: 'fdfail', level: 1, text: 'FD FAIL', zh: '雷击：飞行指引暂时失效，保持姿态，十几秒后恢复' });
  if (c.airdata_bad) out.push({ id: 'airdata', level: 1, text: 'AIR DATA', zh: '大气数据探头受损：空速不可用，看高度、升降率和指引' });
  if (c.sb_jam) out.push({ id: 'sbjam', level: 1, text: 'SPEEDBRAKE', zh: '减速板驱动受损，只剩一成速度：能量要提前管' });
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
    this._thrToast = 0;
    this._ep = null; this._scored = false; this._finalT = 0; this._lastFt = null;
    this._build();
    button.addEventListener('click', () => (this.active ? this.toggleHelp(true) : this.open()));
    this.button = button;
  }

  _build() {
    this.root.innerHTML = html`
      <canvas id="fs-crack"></canvas>
      <div id="fs-impact"></div>
      <div id="fs-smoke"></div>
      <div id="fs-vignette"></div>
      <div id="fs-alert"><div class="fs-master"><b>MASTER</b><span></span></div><ul></ul></div>
      <div id="fs-why" class="glass" title="现在发生了什么，为什么这样建议"><h4>态势 <span class="dim">原因 → 建议</span></h4><ul></ul></div>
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
        <h4 class="fs-sec">推进剂 <span class="dim">OMS · 姿控 · 配重</span><em id="fs-mass"></em></h4>
        <div class="fs-wbar" id="fs-wbar" title="着陆重量（不含会烧掉的喷气燃油）；竖线 = 最大着陆重量 104 t，超过就是超重着陆：接地更快、刹车更热"><i></i><s></s><b></b></div>
        <div class="fs-tanks">
          <canvas id="fs-cg" width="96" height="96" title="重心位置：方框 = 允许范围，上 = 机头；箭头 = 现在开着的阀门正把重心往哪边带"></canvas>
          <div class="fs-tk">
            <div data-t="fwd"><label>前舱</label><div class="fs-gauge"><i></i></div><b></b></div>
            <div data-t="aft_l"><label>左后舱</label><div class="fs-gauge"><i></i></div><b></b></div>
            <div data-t="aft_r"><label>右后舱</label><div class="fs-gauge"><i></i></div><b></b></div>
            <div data-t="payload" title="货舱里带回来的载荷：排不掉"><label>货舱</label><div class="fs-gauge"><i></i></div><b></b></div>
          </div>
        </div>
        <div class="fs-dumpst" id="fs-dumpst" title="排放和交输都有流量限制，要提前做；离地 1500 m 以下或起落架放下后排放阀锁死（推进剂有毒、遇火即燃，不能在近地面和轮舱附近排）"></div>
        <div class="fs-valves">
          <button data-v="dump_fwd" title="J：把前舱的推进剂排到机外（再按一次停止）">排掉前舱 <kbd>J</kbd></button><button data-v="dump_aft" title="K：把两个后舱的推进剂排到机外（再按一次停止）">排掉后舱 <kbd>K</kbd></button>
          <button data-v="xl" title=",：把右后舱的推进剂抽到左后舱（再按一次关闭）">◀ 往左舱调 <kbd>,</kbd></button><button data-v="xr" title=".：把左后舱的推进剂抽到右后舱（再按一次关闭）">往右舱调 ▶ <kbd>.</kbd></button>
        </div>
        <div class="fs-valves fs-omsrow" id="fs-oms" title="OMS 轨道机动发动机：左右后舱各一台，烧各自舱里的推进剂。真空里每台 26.7 kN，低空被背压吃掉一半。推力 × 速度 = 补进来的能量，所以越高越快越划算；烧掉的推进剂同时也是配重和应急姿控的储备">
          <button data-oms="1">OMS 点火 <kbd>F</kbd></button><span></span></div>
        <div class="fs-trimrow" id="fs-trim" title="配平：重心偏前，升降副翼和体襟翼要上偏才抬得住机头，拉平时剩下的行程就少；偏后则下偏，体襟翼顶到头说明重心太靠后"></div>
        <div class="fs-jetsys" id="fs-jetsys"></div>
        <h4 class="fs-sec">机体 <span class="dim">各部件</span><em id="fs-hullt"></em></h4>
        <div class="fs-body"><canvas id="fs-parts" width="84" height="112" title="各部件健康：绿 = 完好，黄 = 受损，红 = 严重，闪烁 = 起火"></canvas><ul id="fs-partlist"></ul></div>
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
<span class="fs-optg fs-incnote" title="鸟撞、雷击、雷暴单体、风切变、空中交通冲突，APU / 液压 / 推进剂 / 发动机 / 舵面 / 起落架 / 结构的各种故障：每次飞行随机抽，至少一样，也可能连着来几样（新手教程里没有）"><span class="fs-lbl">意外情况</span><em>每次随机，事先不知道</em></span>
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
    this.el.why = q('#fs-why'); this.el.whyList = q('#fs-why ul'); this.el.wbar = q('#fs-wbar'); this.el.dumpst = q('#fs-dumpst');
    this.el.trim = q('#fs-trim'); this.el.parts = q('#fs-parts'); this.el.partList = q('#fs-partlist'); this.el.hullT = q('#fs-hullt');
    this.apuRows = [...this.root.querySelectorAll('.fs-apu')].map((r) => ({ bar: r.querySelector('i'), val: r.querySelector('b'), btn: r.querySelector('button') }));
    this.tankRows = Object.fromEntries([...this.root.querySelectorAll('.fs-tk [data-t]')].map((r) => [r.dataset.t, { bar: r.querySelector('i'), val: r.querySelector('b') }]));
    this.valves = Object.fromEntries([...this.root.querySelectorAll('.fs-valves [data-v]')].map((b) => [b.dataset.v, b]));
    this.reads = Object.fromEntries([...this.root.querySelectorAll('.fs-read [data-r]')].map((e) => [e.dataset.r, e]));
    this.chips.mode = q('.fs-axes [data-c="mode"]');
    this.axisBtns = Object.fromEntries([...this.root.querySelectorAll('.fs-axes [data-axis]')].map((b) => [b.dataset.axis, b]));
    this.surfReads = Object.fromEntries([...this.root.querySelectorAll('.fs-surf [data-s]')].map((e) => [e.dataset.s, e]));
    this.el.crack = q('#fs-crack'); this.el.impact = q('#fs-impact'); this.el.smoke = q('#fs-smoke');
    this.el.oms = q('#fs-oms button'); this.el.omsT = q('#fs-oms span');
    addEventListener('resize', () => { if (this._crackSeed !== null) this._drawCrack(this._crackSeed, this._crackPt); });
    this.modeBtn = q('.fs-btns [data-a="mode"]');
    this.foldBtn = q('.fs-foldbtn');
    this.sysBtn = q('.fs-sysbtn');
    const dpr = Math.min(devicePixelRatio || 1, 2);
    this.el.fd.width = 344 * dpr; this.el.fd.height = 118 * dpr; this.fdDpr = dpr;
    // (the small canvases are drawn in CSS pixels scaled by dpr: their bitmaps have to be that large)
    this.el.cg.width = this.el.cg.height = 96 * dpr; this.el.parts.width = 84 * dpr; this.el.parts.height = 112 * dpr;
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
      if (b.parentElement.id === 'fs-diff') {
        this.difficulty = b.dataset.id; localStorage.setItem('pl.fs.diff', this.difficulty);
        this.hooks.toast(DIFFICULTIES.find((d) => d.id === this.difficulty).desc);
        this._syncDialog(); return;
      }
      if (b.dataset.axis) { this._axis(b.dataset.axis); b.blur(); return; }
      if (b.dataset.apu) { this._apu(+b.dataset.apu); b.blur(); return; }
      if (b.dataset.v) { this._valve(b.dataset.v); b.blur(); return; }
      if (b.dataset.oms) { this._oms(); b.blur(); return; }
      if (b.dataset.eng) { this._engine(+b.dataset.eng); b.blur(); return; }
      if (b.dataset.feed) { this._sysSend({ feed: b.dataset.feed }); b.blur(); return; }
      if (b.dataset.xfer) { this._xfer(+b.dataset.xfer); b.blur(); return; }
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
  lhSettings() { return { fuel: this.fuel, view: this.view, rwy: this.rwy }; }
  /** leg 1 over: the crossing screen covers the flight */
  lhSuspend() { this.audio.silence(); this.engAudio.update(null); this.pause(false); this.el.score.classList.remove('on'); }
  /** leg 2 of a long-haul route (ui/longhaul.js, after the crossing): the flight goes on from the entry point */
  startLongArrival(s) {
    const set = s.settings || {};
    if (set.fuel) this.fuel = set.fuel;
    if (set.view) this.view = set.view;
    this.kind = 'long'; this.lroute = s.route;
    // (state: what the crossing's events left of the vehicle - propellant, APU fuel, damage, engines)
    this._lhLeg2 = { route: s.route, carry: { cruise: s.cruise, leg1: s.leg1, state: s.state || null }, name: s.name };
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
    g.strokeStyle = 'rgba(162,164,166,0.3)'; g.lineWidth = 1; g.setLineDash([2, 4]);
    for (const km of [25, 50, 75, 100]) { g.beginPath(); g.arc(X(0), Y(0), km * 1000 / ext * S, 0, 2 * Math.PI); g.stroke(); }
    g.setLineDash([]);
    for (const km of [25, 50, 75]) strokeText(g, `${km} KM`, X(0) + 3, Y(km * 1000) - 3, 9, '#a2a4a6', 'left', '400', 'alphabetic', 2);
    const jet = this.kind === 'jet';
    const dep = this._dep(), gm = jet ? null : this._geom(dep), c = this._check && this._check.key === this._routeKey() ? this._check : null;
    if (jet) this._mapJet(g, X, Y, S, ext);
    // route: departure -> heading alignment cone -> runway
    if (gm) {
      g.strokeStyle = '#ff4cf5'; g.lineWidth = 1.5; g.setLineDash([5, 4]); g.beginPath(); g.moveTo(X(gm.e), Y(gm.n));
      if (c && c.hac_c) g.lineTo(X(c.hac_c[0]), Y(c.hac_c[1]));
      g.lineTo(X(0), Y(0)); g.stroke(); g.setLineDash([]);
      if (c && c.hac_c) { g.beginPath(); g.arc(X(c.hac_c[0]), Y(c.hac_c[1]), Math.max(2.5, c.hac_r / ext * S), 0, 2 * Math.PI); g.stroke(); }
    }
    // runway (drawn longer than to scale, or it would be 6 px)
    const hd = (this.world?.runway?.heading_deg ?? 0) * D2R, L = 7;
    g.strokeStyle = '#f0f0ee'; g.lineWidth = 2.5; g.beginPath();
    g.moveTo(X(0) - Math.sin(hd) * L, Y(0) + Math.cos(hd) * L); g.lineTo(X(0) + Math.sin(hd) * L, Y(0) - Math.cos(hd) * L); g.stroke();
    // places
    g.font = `500 11px ${UIF}`;
    for (const d of (jet ? [] : this.deps)) {
      const p = this._geom(d); if (!p) continue;
      const on = d.id === this.from, hov = d.id === this._hover;
      g.beginPath(); g.arc(X(p.e), Y(p.n), on ? 4.5 : 3, 0, 2 * Math.PI);
      g.fillStyle = on ? '#45e0ff' : hov ? '#f0f0ee' : 'rgba(240,240,238,0.75)'; g.fill();
      g.strokeStyle = 'rgba(0,0,0,0.7)'; g.lineWidth = 1; g.stroke();
      if (on || hov) {
        const name = d.id === 'pick' ? '自选位置' : d.name, right = X(p.e) < S * 0.6;
        g.textAlign = right ? 'left' : 'right';
        g.lineWidth = 3; g.strokeStyle = 'rgba(0,0,0,0.7)'; g.strokeText(name, X(p.e) + (right ? 8 : -8), Y(p.n) + 3.5);
        g.fillStyle = on ? '#45e0ff' : '#f0f0ee'; g.fillText(name, X(p.e) + (right ? 8 : -8), Y(p.n) + 3.5);
      }
    }
    g.fillStyle = 'rgba(6,10,18,0.75)'; g.fillRect(S - 20, 4, 16, 16); strokeText(g, 'N', S - 12, 17, 11, '#f0f0ee', 'center', '400');
  }

  // ------------------------------------------------------------------ session
  /** o: { scenario, env, fuel } to start a given flight (the tutorial; scenario = a departures() id); otherwise
   *  what the dialog shows */
  start(o = {}) {
    if (o.scenario) this.from = o.scenario;
    if (o.env) this.env = o.env;
    if (o.fuel) this.fuel = o.fuel;
    this._lesson = !!o.lesson;           // the lesson's flights: no incidents, default autopilot channels
    this._envRestore();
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
      incidents: { level: this._lesson ? 'off' : 'random' },
      // the lesson teaches the handling itself: no assistance there (assist: false), but not the strict judging either
      difficulty: this._lesson ? 'normal' : this.difficulty, assist: !this._lesson,
      // the speedbrake starts on the autopilot except on the strict level (the Orbiter flew its approaches
      // that way; left closed by a pilot busy with the stick, the approach ends 80 kt fast)
      ...(!this._lesson && this.difficulty !== 'real' ? { axis: { sb: 'AUTO' } } : {}) });
    // the systems panel comes up by itself when there is something to manage (a long-haul arrival: whatever the
    // crossing left)
    document.body.classList.toggle('fs-sys', this.fuel !== 'nominal' || !!this._lhLeg2?.carry?.state?.log?.length);
    this.link.send({ type: 'sim', action: 'resume' });
    this.hooks.setMode('MANUAL', false);
    this._scored = false; this._finalT = 0; this._lastFt = null; this._report = null;
    this._flightKey = this._lesson ? null : this._recordKey();
    // (the states still arriving from the flight that just ended are not the new flight's: its tower is ignored)
    this._wxEp = this.link.latest?.episode ?? null;
    this._clearIncidents();
    this.audio.silence();
  }
  restart() {
    if (!this.active) return;
    this._envRestore();
    this._fly();
  }
  /** the weather as it was before an incident turned it (sim/incidents.py wx): for the next flight */
  _envRestore() {
    clearTimeout(this._wxT);
    if (this._envSaved) { this.hooks.envSet?.(this._envSaved); this._envSaved = null; }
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
    document.body.style.removeProperty('--why-h');
    this._fold = null;
    this.button.classList.remove('on');
    this.el.score.classList.remove('on'); this.toggleHelp(false); this.close();
    this._envRestore();
    this._showWarnings([]); this._showWhy([]);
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
      if (e.code === 'KeyF') { this._oms(); return true; }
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
    this._hazards(st);
    this._drawFd(st, inp, manual);
    this._chips(st, inp, manual);
    this._sys(st);
    this._jet(st, inp, manual);
    const cue = this._cue(st, manual);
    if (cue !== this._cueHtml) { this._cueHtml = cue; this.el.cue.innerHTML = cue; }
    // warnings
    const list = st.paused ? [] : evalWarnings(st);
    const fresh = list.filter((x) => !this._warnIds.has(x.id));
    this._warnIds = new Set(list.map((x) => x.id));
    this._showWarnings(list);
    if (st.paused || st._replay) this.audio.silence(); else { this.audio.update(list, fresh); this._callouts(st, list); }
    const why = st.paused || st._replay ? [] : this._why(st, manual);
    this._showWhy(why);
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
    // one engine: Shift+1..4 (shut down / relight); fuel feed selector and transfer pump
    const en = e.shiftKey ? { Digit1: 0, Digit2: 1, Digit3: 2, Digit4: 3 }[e.code] : undefined;
    if (en !== undefined) { if (!e.repeat) this._engine(en); return true; }
    if (e.code === 'Slash' && st.sys?.jet) { if (!e.repeat) { const j = st.sys.jet, n = { both: 'fwd', fwd: 'aft', aft: 'both' }[j.feed] || 'both'; this._sysSend({ feed: n }); this.hooks.toast(`供油：${{ both: '前后两箱一起', fwd: '只用前油箱', aft: '只用后油箱' }[n]}`); } return true; }
    if ((e.code === 'Semicolon' || e.code === 'Quote') && st.sys?.jet) { if (!e.repeat) this._xfer(e.code === 'Semicolon' ? -1 : 1); return true; }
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
  /** the throttle keys held (main.js, every control tick of a jet flight with engines running): move the lever by d.
   *  true: the arrows are the throttle now (false: no engines to set - they are the stick) */
  throttleStep(d) {
    const st = this.link.latest, p = st?.pw;
    if (!this.active || !p || !p.eng?.run?.some(Boolean)) return false;
    if (!d) return true;
    if (st.mode === 'MANUAL' && st.axis?.thr === 'AUTO') {
      const now = performance.now();
      if (now - this._thrToast > 3000) { this._thrToast = now; this.hooks.toast('油门在自动油门：先按 Y 切到手动'); }
      return true;
    }
    const lv = clamp((this._lever ?? p.lever ?? 0) + d, 0, 1);
    if (lv !== this._lever) { this._lever = lv; this.link.send({ type: 'engines', ep: st.episode, throttle: lv }); }
    return true;
  }
  /** one engine by hand: a running one is shut down (at once when it burns, else asked twice), a stopped one relit */
  _engine(i) {
    const st = this.link.latest, e = st?.pw?.eng;
    if (!this.active || !e) return;
    if (e.failed[i]) { this.hooks.toast(`${i + 1} 号发动机已经坏了，点不着`, 'warn'); return; }
    if (!e.run[i]) { this.link.send({ type: 'engines', ep: st.episode, start: i }); return; }
    const now = performance.now();
    if (e.fire?.[i] || (this._engArm?.[0] === i && now - this._engArm[1] < 2500)) {
      this._engArm = null;
      this.link.send({ type: 'engines', ep: st.episode, stop: i });
    } else {
      this._engArm = [i, now];
      this.hooks.toast(`再按一次 Shift+${i + 1} 关掉 ${i + 1} 号发动机（${ENG[i]}）`, 'warn', 2500);
    }
  }
  /** transfer pump between the two jet tanks: dir -1 toward the forward tank, +1 toward the aft one; again = off */
  _xfer(dir) {
    const j = this.link.latest?.sys?.jet; if (!this.active || !j) return;
    this._sysSend({ xfer: j.xfer === dir ? 0 : dir });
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
    // (built once and updated in place: a block rebuilt whenever a number changes swallows the clicks on its
    // buttons - the element under the pointer is replaced between the press and the release)
    const box = this.root.querySelector('#fs-jetsys');
    let J = this._jetEl;
    if (!J || J.n !== e.n.length || !box.firstChild) {
      box.innerHTML = `<h4>发动机燃油 <span class="dim"></span><em></em></h4>`
        + `<div class="fs-engcells">${e.n.map((v, i) => `<button data-eng="${i}"><label>${i + 1} ${ENG[i] || ''}</label><b></b><small></small></button>`).join('')}</div>`
        + [['f', '前油箱'], ['a', '后油箱']].map(([k, name]) => `<div class="fs-jetfuel" data-jt="${k}"><label>${name}</label><div class="fs-gauge"><i></i></div><b></b></div>`).join('')
        + `<div class="fs-valves fs-fuelv"><span class="fs-seg" title="/：供油选择。两箱一起烧重心不动；只烧一箱重心会移动">${[['both', '两箱'], ['fwd', '前箱'], ['aft', '后箱']].map(([id, n]) => `<button data-feed="${id}">${n}</button>`).join('')}</span>`
        + `<button data-xfer="-1" title=";：把后油箱的油抽到前油箱（重心前移）">◀ 调前 <kbd>;</kbd></button><button data-xfer="1" title="'：把前油箱的油抽到后油箱（重心后移）">调后 ▶ <kbd>'</kbd></button></div>`;
      const qa = (sel) => [...box.querySelectorAll(sel)];
      J = this._jetEl = { n: e.n.length, phase: box.querySelector('h4 span'), left: box.querySelector('h4 em'),
        eng: qa('[data-eng]').map((el) => ({ el, b: el.querySelector('b'), small: el.querySelector('small') })),
        tank: Object.fromEntries(qa('[data-jt]').map((el) => [el.dataset.jt, { el, bar: el.querySelector('i'), b: el.querySelector('b') }])),
        feed: qa('[data-feed]'), xfer: qa('[data-xfer]') };
    }
    const put = (el, prop, v) => { const key = '_' + prop; if (el[key] !== v) { el[key] = v; el[prop] = v; } };
    put(J.phase, 'textContent', p.glide ? '已转入滑翔' : st.atc?.hold != null ? '盘旋等待' : JET_PHASE[p.phase] || p.phase);
    put(J.left, 'textContent', mins !== null && mins < 99 ? `还能飞 ${Math.round(mins)} 分` : '');
    put(J.left, 'title', `现在每小时烧 ${Math.round(flow)} kg`);
    J.eng.forEach((c, i) => {
      const fire = !!e.fire?.[i], failed = !!e.failed[i], run = !!e.run[i];
      const vib = run && !!e.vib?.[i];
      put(c.el, 'className', fire ? 'fire' : failed ? 'bad' : run ? (vib ? 'on vib' : 'on') : 'out');
      put(c.el, 'title', `Shift+${i + 1}：${failed ? '已损坏' : run ? '关车（没起火时要按两次）' : '重新点火（170 kt 以上）'}`);
      put(c.b, 'textContent', fire ? '起火' : failed ? '失效' : run ? `${Math.round(e.n[i])}%${vib ? ' 振动' : ''}` : '熄火');
      put(c.small, 'textContent', `${e.thrust[i].toFixed(0)} kN`);
    });
    const j = st.sys?.jet || {}, jt = j.tanks || { f: p.fuel / 2, a: p.fuel / 2 }, capT = j.cap_t || p.cap / 2;
    for (const k of ['f', 'a']) {
      const c = J.tank[k], feeding = (j.feed === 'both' || j.feed === (k === 'f' ? 'fwd' : 'aft')) && j.feed_fault !== k;
      put(c.el, 'className', `fs-jetfuel${feeding ? '' : ' off'}`);
      put(c.el, 'title', j.feed_fault === k ? '这一箱的供油阀卡死了：油只能靠转输泵调到另一箱' : feeding ? '正在向发动机供油' : '没有供油（供油选择在另一箱）');
      put(c.bar, 'className', j.leak === k ? 'bad flow' : jt[k] < 300 ? 'bad' : jt[k] < 1200 ? 'mid' : '');
      const w = `${Math.min(100, jt[k] / capT * 100).toFixed(0)}%`;
      if (c.bar._w !== w) { c.bar._w = w; c.bar.style.width = w; }
      put(c.b, 'textContent', `${(jt[k] / 1000).toFixed(2)} t${j.leak === k ? ' 漏' : ''}${j.feed_fault === k ? ' ✕' : feeding ? ' ▸' : ''}`);
    }
    for (const el of J.feed) put(el, 'className', j.feed === el.dataset.feed ? 'on' : '');
    for (const el of J.xfer) put(el, 'className', j.xfer === +el.dataset.xfer ? 'on' : '');
  }
  /** the cue line while the engines fly the vehicle: take-off, climb, cruise, the cut */
  _jetCue(st, manual) {
    const p = st.pw, k = (s) => `<kbd>${s}</kbd>`, a = st.air || {}, gear = st.gear || {}, fd = st.fd || {}, ax = st.axis || {};
    const tg = p.tel?.target || {}, ph = p.phase, vr = p.tel?.vr ?? 185;
    if (p.rto) return `<span class="hot">已中止起飞</span>${p.rto_why ? `（${this.hooks.zh('take-off rejected: ' + p.rto_why).replace(/^中止起飞：/, '')}）` : ''} — 按 ${k('R')} 重新开始`;
    if (ph === 'RTO') return `<span class="hot">中止起飞</span>：按住 ${k('↓')} 把油门收到慢车，按住刹车 ${k('B')}`;
    const lhOut = p.lh?.leg === 1 ? `飞向出境点（还有 ${Math.max(0, (p.tel?.dist_gate ?? 0) / 1000).toFixed(0)} km），出境后跨洋巡航飞往${p.lh.to_zh}` : null;
    const hold = st.atc?.hold;
    const goal = hold != null ? `塔台要求等待：在入口点盘旋，保持 ${tg.alt} m、${tg.keas} kt（还剩 ${Math.floor(hold / 60)}:${String(Math.floor(hold % 60)).padStart(2, '0')}）`
      : tg.alt == null ? '保持抬头姿态，继续爬升'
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
      if (thrMan && (p.lever ?? 0) < 0.9) return `<span class="hot">加油门到起飞推力</span>：按住 ${k('↑')}（或 ${k('Shift')}+${k('=')}）`;
      if (p.park) return '发动机加速中 — 推力到了刹车会自动松开';
      if (keas < vr - 3) return `起飞滑跑：用 ${k('Q')} / ${k('E')} 保持中线，${vr} kt 抬轮（现在 ${Math.round(keas)} kt）`;
      if (gear.wow[0]) return `<span class="hot">抬轮：带杆 ${k('S')}</span> — 机头抬起要到 220 kt 左右，别松杆`;
      return `保持 9° 左右的抬头姿态等飞机离地，别超过 10°（会擦尾）`;
    }
    const out = [];
    if (gear.down_cmd && (a.vs ?? 0) > 2 && (a.agl_gear ?? 0) > 15) out.push(`<span class="hot">收起落架 ${k('G')}</span>`);
    if (thrMan && isFinite(fd.throttle)) { const d = fd.throttle - (p.lever ?? 0); if (d > 0.08) out.push(`加油门 ${k('↑')}`); else if (d < -0.08) out.push(`收油门 ${k('↓')}`); }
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
    g.fillStyle = '#060a12'; g.fillRect(x0, y0, 14, hh);
    g.fillStyle = 'rgba(240,240,238,0.8)'; g.fillRect(x0, y0 + hh * (1 - n1), 14, hh * n1);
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
      g.strokeStyle = '#ff4cf5'; g.lineWidth = 1.5; g.setLineDash([5, 4]); g.beginPath();
      g.moveTo(X(c.start[0]), Y(c.start[1])); g.lineTo(X(c.gate[0]), Y(c.gate[1])); g.lineTo(X(0), Y(0)); g.stroke(); g.setLineDash([]);
      g.strokeStyle = '#ff4cf5'; g.lineWidth = 1.4; const gx = X(c.gate[0]), gy = Y(c.gate[1]);
      g.beginPath(); g.moveTo(gx, gy - 4); g.lineTo(gx + 4, gy); g.lineTo(gx, gy + 4); g.lineTo(gx - 4, gy); g.closePath(); g.stroke();
    }
    g.font = `500 11px ${UIF}`;
    for (const a of this.airports) {
      const r = a.rw; if (!r) continue;
      const on = a.id === this.jfrom, hd = r.heading_deg * D2R, L = Math.max(5, r.length / ext * S * 1.6);
      const x = X(r.center_en[0]), y = Y(r.center_en[1]);
      g.strokeStyle = 'rgba(0,0,0,0.7)'; g.lineWidth = on ? 5.5 : 4.5; g.beginPath();
      g.moveTo(x - Math.sin(hd) * L, y + Math.cos(hd) * L); g.lineTo(x + Math.sin(hd) * L, y - Math.cos(hd) * L); g.stroke();
      g.strokeStyle = on ? '#45e0ff' : 'rgba(240,240,238,0.85)'; g.lineWidth = on ? 3 : 2; g.beginPath();
      g.moveTo(x - Math.sin(hd) * L, y + Math.cos(hd) * L); g.lineTo(x + Math.sin(hd) * L, y - Math.cos(hd) * L); g.stroke();
      const right = x < S * 0.6;
      g.textAlign = right ? 'left' : 'right';
      g.lineWidth = 3; g.strokeStyle = 'rgba(0,0,0,0.7)'; g.strokeText(a.name_zh, x + (right ? 9 : -9), y + 3.5);
      g.fillStyle = on ? '#45e0ff' : 'rgba(240,240,238,0.85)'; g.fillText(a.name_zh, x + (right ? 9 : -9), y + 3.5);
    }
    if (this.jfrom === 'local') {
      g.strokeStyle = '#45e0ff'; g.lineWidth = 1.5; g.beginPath(); g.arc(X(0), Y(0), 9, 0, 2 * Math.PI); g.stroke();
    }
  }

  // ------------------------------------------------------------------ incidents: impact flash, thump, windshield crack
  _clearIncidents() {
    this._incLast = -1; this._crackSeed = null; this._wxN = 0; this._whyT = 0; this._engArm = null;
    this._cellId = 0; this._cellAt = null; this._cellEnv = false;
    this.hooks.stormCell?.(null);
    this.el.smoke.className = '';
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
      if (e.id === 'bird' || e.id === 'lightning' || e.id === 'burn' || e.id === 'hail') {
        const el = this.el.impact, kind = e.id === 'bird' ? 'bird' : e.id === 'burn' ? 'fire' : 'light';
        el.className = ''; void el.offsetWidth; el.className = kind;        // restart the flash animation
        if (!st.paused) this.audio.thump(e.id === 'bird' || e.id === 'hail');
      }
    }
    this._tower(st);
    const smoke = c.smoke ? (this.cockpit ? 'on cockpit' : 'on') : '';
    if (this.el.smoke.className !== smoke) this.el.smoke.className = smoke;
    const seed = c.windshield && c.crack ? c.crack : null;
    if (seed !== this._crackSeed) {
      this._crackSeed = seed;
      if (seed === null) this.el.crack.classList.remove('on');
      else { this._drawCrack(seed); this.el.crack.classList.add('on'); }
    }
  }
  /** thunderstorm cells of the flight (st.haz.cells, sim/hazards.py): the nearest one is the forced cumulonimbus of
   *  the cloud field (main.js stormCell), and the cloud layer is made as deep as the simulator's cell is */
  _hazards(st) {
    if (st.episode === this._wxEp || st._replay) return;        // (states of the flight that just ended)
    const cells = st.haz?.cells || [];
    let best = null, bd = 1e12;
    for (const c of cells) { const d = Math.hypot(c.e - st.pos[0], c.n - st.pos[1]) - c.r; if (d < bd) { bd = d; best = c; } }
    const key = best ? best.id : 0;
    if (key !== this._cellId || (best && this._cellAt && Math.hypot(best.e - this._cellAt[0], best.n - this._cellAt[1]) > 150)) {
      this._cellId = key; this._cellAt = best ? [best.e, best.n] : null;
      this.hooks.stormCell?.(best ? { e: best.e, n: best.n, r: best.r } : null);
    }
    if (cells.length && !this._cellEnv) {
      this._cellEnv = true;
      if (!this._envSaved) this._envSaved = this.hooks.envGet?.() || null;
      this.hooks.applyEnv({ cbase: 1200, cthick: 8000 });
    }
  }
  /** the weather the tower announced (st.atc.wx): the clouds, the rain and
   *  the wind sliders follow in two steps while the simulator's wind builds up (sim/incidents.py WX_RAMP) */
  _tower(st) {
    const a = st.atc; if (!a || st.episode === this._wxEp) return;
    const wx = a.wx;
    if (!wx || wx.n === this._wxN || st._replay) return;
    this._wxN = wx.n;
    if (st.t - wx.t > 20) return;                           // (joined late: the page keeps the weather it has)
    if (!this._envSaved) this._envSaved = this.hooks.envGet?.() || null;
    const storm = wx.kind === 'storm';
    // (a storm cell of the flight keeps the deep cloud layer it stands in: sim/hazards.py CELL_BASE, CELL_THICK)
    const cell = () => (this._cellEnv ? { cbase: 1200, cthick: 8000 } : null);
    this.hooks.applyEnv({ preset: 'broken', wind: Math.round(wx.wind), winddir: wx.dir, turb: wx.turb, ramp: wx.ramp, ...cell() });
    clearTimeout(this._wxT);
    this._wxT = setTimeout(() => {
      if (!this.active || this._wxN !== wx.n) return;
      this.hooks.applyEnv(storm ? { preset: 'storm', wind: Math.round(wx.wind), winddir: wx.dir, turb: wx.turb, auto: true, ramp: 25, ...cell() }
        : { preset: 'overcast', cbase: 500, rain: 0.6, wind: Math.round(wx.wind), winddir: wx.dir, turb: wx.turb, ramp: 25, ...cell() });
    }, 15000);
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
  /** OMS engines on / off (the simulator refuses on the ground and with empty pods, and says so) */
  _oms() {
    const s = this.link.latest?.sys; if (!this.active || !s?.oms) return;
    this._sysSend({ oms: !s.oms.on });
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
      put(r.val, a.failed ? '故障' : a.dead ? '烧完了' : a.hot ? (a.on ? `超温 · ${Math.max(0, Math.round(a.hot.left))} 秒后抱死` : `冷却中 · 还要 ${Math.max(0, Math.round(a.hot.cool))} 秒`) : a.leak ? `漏油 ${a.fuel.toFixed(1)} kg` : a.min !== null && a.min < 600 && a.fuel < 60 ? `还剩 ${a.min < 10 ? a.min.toFixed(1) : Math.round(a.min)} 分 · ${kg}` : kg);
      put(r.btn, a.dead ? '—' : a.on ? (a.p > 0.6 ? '运行' : '启动中') : '已关');
      cls(r.btn, a.dead ? 'bad' : a.on ? (a.p > 0.6 && !a.hot ? 'on' : 'mid') : '');
    });
    for (const k of ['fwd', 'aft_l', 'aft_r']) {
      const r = this.tankRows[k];
      r.bar.style.width = `${Math.min(100, s.tank[k] / s.cap[k] * 100).toFixed(0)}%`;
      const leak = s.leak?.includes(k), burn = k !== 'fwd' && s.oms?.on && s.tank[k] > 0;
      put(r.val, `${Math.round(s.tank[k])} kg${leak ? ' 漏' : ''}`);
      cls(r.bar, leak ? 'bad flow' : (k === 'fwd' ? s.dump_fwd : s.dump_aft) || (s.xfeed && k !== 'fwd') || burn ? 'flow' : '');
    }
    {
      const r = this.tankRows.payload, pl = s.payload || 0, row = r.bar.closest('[data-t]');
      if (row._on !== pl > 0) { row._on = pl > 0; row.style.display = pl > 0 ? '' : 'none'; }
      if (pl > 0) { r.bar.style.width = `${Math.min(100, pl / 12000 * 100).toFixed(0)}%`; put(r.val, `${(pl / 1000).toFixed(1)} t`); }
    }
    put(this.el.mass, `全机 ${(s.mass / 1000).toFixed(1)} t`);
    // landing weight against its limit (bar: 96 .. 112 t)
    const ml = s.mass_ldg ?? s.mass, mm = s.mass_max ?? 104000, wb = this.el.wbar, f = (m) => clamp((m - 96000) / 16000, 0, 1) * 100;
    wb.querySelector('i').style.width = `${f(ml).toFixed(1)}%`;
    wb.querySelector('s').style.left = `${f(mm).toFixed(1)}%`;
    put(wb.querySelector('b'), ml > mm ? `着陆重量 ${(ml / 1000).toFixed(1)} t · 超重 ${((ml - mm) / 1000).toFixed(1)} t` : `着陆重量 ${(ml / 1000).toFixed(1)} t · 余量 ${((mm - ml) / 1000).toFixed(1)} t`);
    cls(wb, `fs-wbar${ml > mm ? ' bad' : ''}`);
    // the dump valves: free / locked, and how long the open valves still take to bring the CG inside
    {
      const c = s.cg, mv = c.moves || {}, agl = st.air?.agl ?? 0, rate = s.rates || {};
      let t = '', k = '';
      if (s.dump_ok === false) { t = (st.gear?.down_cmd ? '排放阀已锁：起落架已放下' : `排放阀已锁：低于 ${Math.round(s.dump_floor || 1500)} m`); k = 'bad'; }
      else {
        const sink = -(st.air?.vs ?? 0), left = sink > 3 ? (agl - (s.dump_floor || 1500)) / sink : null;
        const open = [s.dump_fwd && `前舱 −${rate.dump_fwd ?? 30} kg/s`, s.dump_aft && `后舱 −${rate.dump_aft ?? 40} kg/s`, s.xfeed && `交输 ${rate.xfeed ?? 25} kg/s`, s.oms?.on && `OMS −${(2 * (s.oms.flow ?? 8.6)).toFixed(0)} kg/s`].filter(Boolean);
        // seconds until the CG is inside its limits with what is open now
        let eta = null;
        const vx = (s.dump_fwd ? mv.dump_fwd?.[0] ?? 0 : 0) + (s.dump_aft ? mv.dump_aft?.[0] ?? 0 : 0) + (s.oms?.on ? mv.oms?.[0] ?? 0 : 0), vy = (mv.xfeed?.[1] ?? 0) * (s.xfeed || 0);
        if (c.x > c.x_lim[1] && vx < 0) eta = (c.x - c.x_lim[1]) / -vx; else if (c.x < c.x_lim[0] && vx > 0) eta = (c.x_lim[0] - c.x) / vx;
        else if (Math.abs(c.y) > c.y_lim && vy * c.y < 0) eta = (Math.abs(c.y) - c.y_lim) / Math.abs(vy);
        t = open.length ? `${open.join(' · ')}${eta !== null ? ` · 约 ${Math.ceil(eta)} 秒回到范围` : ''}` : '排放阀可用';
        if (left !== null && left < 90 && agl > (s.dump_floor || 1500)) { t += ` · ${Math.max(0, Math.round(left))} 秒后到锁阀高度`; k = left < 30 ? 'bad' : 'mid'; }
        else if (open.length) k = 'on';
      }
      put(this.el.dumpst, t); cls(this.el.dumpst, `fs-dumpst ${k}`);
    }
    // OMS engines: what is left to burn and what it is worth right now - thrust x speed over the weight is the
    // energy height gained per second, times the glide ratio the distance (sim/systems.py oms_lapse)
    if (s.oms) {
      const o = s.oms, aft = s.tank.aft_l + s.tank.aft_r, T = o.thrust[0] + o.thrust[1], secs = Math.max(o.left[0], o.left[1]);
      const lap = 1 - 0.5 * Math.min(1, 101325 * Math.exp(-(st.air?.alt ?? 0) / 7400) / 40000);
      const km = 26.7e3 * lap * (o.left[0] + o.left[1]) * (st.air?.tas ?? 0) / (s.mass * 9.81) * 4 / 1000;
      put(this.el.omsT, o.on ? `推力 ${T.toFixed(0)} kN · 还能烧 ${Math.round(secs)} 秒` : aft > 1 ? `后舱 ${Math.round(aft)} kg · 可烧 ${Math.round(secs)} 秒${km >= 0.5 && st.status === 'FLIGHT' ? ` · 现在烧约 +${km.toFixed(km < 10 ? 1 : 0)} km` : ''}` : '后舱没有推进剂了');
      put(this.el.oms.firstChild, o.on ? 'OMS 关机 ' : 'OMS 点火 ');
      cls(this.el.oms, o.on ? 'on' : aft > 1 && o.ok ? '' : 'lock');
    }
    // pitch trim the load asks for: elevons and body flap against their travel
    if (s.trim) {
      const tr = s.trim, bfm = Math.min(tr.bodyflap - tr.bf_lim[0], tr.bf_lim[1] - tr.bodyflap), elm = Math.min(tr.elevon - tr.el_lim[0], tr.el_lim[1] - tr.elevon);
      const d = (v) => `${v >= 0 ? '+' : ''}${v.toFixed(1)}°`;
      const h = `<label>配平</label><span>升降副翼 <b>${d(tr.elevon)}</b></span><span class="${bfm < 1.5 ? 'bad' : bfm < 4 ? 'mid' : ''}">体襟翼 <b>${d(tr.bodyflap)}</b>${bfm < 1.5 ? ' 到头' : ''}</span><span class="${elm < 6 ? 'bad' : ''}">余量 <b>${Math.max(0, Math.min(bfm, elm)).toFixed(0)}°</b></span>`;
      if (this.el.trim._h !== h) { this.el.trim._h = h; this.el.trim.innerHTML = h; }
    }
    this._parts(st);
    const v = this.valves;
    const lk = s.dump_ok === false ? 'lock' : '';
    cls(v.dump_fwd, s.dump_fwd ? 'on' : lk); cls(v.dump_aft, s.dump_aft ? 'on' : lk);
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
    g.strokeStyle = 'rgba(44,56,70,0.9)'; g.lineWidth = 1;
    g.beginPath(); g.moveTo(W / 2, 6); g.lineTo(W / 2, W - 6); g.moveTo(6, W / 2); g.lineTo(W - 6, W / 2); g.stroke();
    g.strokeStyle = c.state === 'ok' ? 'rgba(162,164,166,0.8)' : '#ff3b30'; g.lineWidth = 1.2;
    g.strokeRect(X(-c.y_lim), Y(c.x_lim[1]), X(c.y_lim) - X(-c.y_lim), Y(c.x_lim[0]) - Y(c.x_lim[1]));
    const px = Math.max(5, Math.min(W - 5, X(c.y))), py = Math.max(5, Math.min(W - 5, Y(c.x)));
    // where the open valves are taking it: an arrow 20 s long
    {
      const mv = c.moves || {};
      let vx = (s.dump_fwd ? mv.dump_fwd?.[0] ?? 0 : 0) + (s.dump_aft ? mv.dump_aft?.[0] ?? 0 : 0) + (s.oms?.on ? mv.oms?.[0] ?? 0 : 0) + (s.jet ? (mv.xfer?.[0] ?? 0) * (s.jet.xfer || 0) : 0);
      const vy = (mv.xfeed?.[1] ?? 0) * (s.xfeed || 0);
      if (vx || vy) {
        // (20 s of movement, drawn at least 14 px long so the direction always reads)
        let dx = X(c.y + vy * 20) - X(c.y), dy = Y(c.x + vx * 20) - Y(c.x);
        const dl = Math.hypot(dx, dy) || 1, ml = Math.max(dl, 14);
        dx *= ml / dl; dy *= ml / dl;
        const ex = Math.max(4, Math.min(W - 4, px + dx)), ey = Math.max(4, Math.min(W - 4, py + dy));
        g.strokeStyle = '#ffae1a'; g.lineWidth = 1.5; g.beginPath(); g.moveTo(px, py); g.lineTo(ex, ey); g.stroke();
        const an = Math.atan2(ey - py, ex - px);
        g.fillStyle = '#ffae1a'; g.beginPath(); g.moveTo(ex, ey); g.lineTo(ex - 6 * Math.cos(an - 0.5), ey - 6 * Math.sin(an - 0.5)); g.lineTo(ex - 6 * Math.cos(an + 0.5), ey - 6 * Math.sin(an + 0.5)); g.closePath(); g.fill();
      }
    }
    // the CG: white diamond (green inside the limits, red outside)
    g.fillStyle = c.state === 'ok' ? '#3dff6e' : '#ff3b30'; g.strokeStyle = '#000'; g.lineWidth = 1;
    g.beginPath(); g.moveTo(px, py - 5); g.lineTo(px + 5, py); g.lineTo(px, py + 5); g.lineTo(px - 5, py); g.closePath(); g.fill(); g.stroke();
    g.fillStyle = '#a2a4a6'; g.font = `400 9px ${UIF}`; g.textAlign = 'center'; g.fillText('机头', W / 2, 10);
  }

  /** the airframe part by part (st.inc.parts): a plan view coloured by health, burning parts flicker; the list
   *  names what is damaged and what it has cost */
  _parts(st) {
    const inc = st.inc, P = inc?.parts; if (!P) return;
    const fires = new Set(inc.fires || []), key = Object.values(P).map((v) => Math.round(v)).join(',') + '|' + [...fires].join(',');
    const blink = fires.size ? Math.floor(performance.now() / 180) % 2 : 0;
    if (key === this._partsKey && blink === this._partsBlink) return;
    this._partsKey = key; this._partsBlink = blink;
    const g = this.el.parts.getContext('2d'), k = this.fdDpr, W = 84, H = 112;
    g.setTransform(k, 0, 0, k, 0, 0); g.clearRect(0, 0, W, H);
    const col = (id) => (fires.has(id) && blink ? '#ff9a2e' : P[id] <= 0 ? '#2c3846' : P[id] < 40 ? '#ff3b30' : P[id] < 75 ? '#ffe04a' : 'rgba(61,255,110,0.5)');
    const poly = (id, pts) => { g.beginPath(); pts.forEach(([x, y], i) => (i ? g.lineTo(x, y) : g.moveTo(x, y))); g.closePath(); g.fillStyle = col(id); g.fill(); g.strokeStyle = '#060a12'; g.lineWidth = 1; g.stroke(); };
    const cx = W / 2;
    poly('wing_l', [[cx - 7, 44], [cx - 7, 88], [cx - 38, 88], [cx - 34, 76]]);
    poly('wing_r', [[cx + 7, 44], [cx + 7, 88], [cx + 38, 88], [cx + 34, 76]]);
    poly('nose', [[cx, 4], [cx + 6, 12], [cx + 7, 30], [cx - 7, 30], [cx - 6, 12]]);
    poly('fuselage', [[cx - 7, 30], [cx + 7, 30], [cx + 7, 80], [cx - 7, 80]]);
    poly('aft', [[cx - 9, 80], [cx + 9, 80], [cx + 8, 100], [cx - 8, 100]]);
    poly('tail', [[cx - 2, 78], [cx + 2, 78], [cx + 2.5, 108], [cx - 2.5, 108]]);
    for (const [id, x, y] of [['gear_n', cx, 20], ['gear_l', cx - 15, 74], ['gear_r', cx + 15, 74]]) {
      g.beginPath(); g.arc(x, y, 3.6, 0, Math.PI * 2); g.fillStyle = col(id); g.fill(); g.strokeStyle = '#060a12'; g.lineWidth = 1.2; g.stroke();
    }
    const [wp, wh] = worstPart(inc);
    const tx = fires.size ? '起火' : wh >= 99.5 ? '完好' : `${PART[wp]} ${Math.round(wh)}%`;
    if (this.el.hullT._t !== tx) { this.el.hullT._t = tx; this.el.hullT.textContent = tx; this.el.hullT.className = fires.size || wh < 40 ? 'bad' : wh < 75 ? 'mid' : ''; }
    const rows = Object.entries(P).filter(([id, v]) => v < 99.5 || fires.has(id)).sort((a, b) => a[1] - b[1]).slice(0, 5)
      .map(([id, v]) => `<li class="${fires.has(id) || v < 40 ? 'bad' : v < 75 ? 'mid' : ''}"><label>${PART[id]}</label><b>${fires.has(id) ? '起火 ' : ''}${Math.round(v)}%</b></li>`).join('');
    const bh = st.sys?.brake?.heat ?? 0;
    const h = (rows || '<li class="ok"><label>各部件完好</label></li>') + (bh > 0.02 ? `<li class="${bh >= 1 ? 'bad' : bh >= 0.8 ? 'mid' : ''}"><label>刹车热量</label><b>${Math.round(bh * 100)}%</b></li>` : '');
    if (this.el.partList._h !== h) { this.el.partList._h = h; this.el.partList.innerHTML = h; }
  }

  // ------------------------------------------------------------------ the situation card: what is going on, and why
  /** [{ level, cause, act }] most important first: what has happened or is acting on the flight right now and what
   *  that asks of the pilot - the reasons behind the cue line (fires and failures, the tower, the law's
   *  protections, energy, weather, the load).  Evaluated twice a second. */
  _why(st, manual) {
    const now = performance.now();
    if (now - (this._whyT || 0) < 500 && this._whyList) return this._whyList;
    this._whyT = now;
    const out = [], add = (level, cause, act = '') => out.push({ level, cause, act });
    const a = st.air || {}, g = st.gnc || {}, s = st.sys, inc = st.inc || {}, atc = st.atc || {}, env = st.env || {}, ax = st.axis || {}, p = st.pw;
    const flying = st.status === 'FLIGHT', ground = !!st.gear?.wow?.some(Boolean) || st.status === 'ROLLOUT';
    if (st.status === 'CRASHED' || st.status === 'STOPPED') return (this._whyList = out);
    const rw = this.activeRunway(st), w = rwyWind(st, rw), agl = a.agl_gear ?? a.agl ?? 0;
    // ---- fire and failures
    const ef = (p?.eng?.fire || []).map((f, i) => (f ? i + 1 : 0)).filter(Boolean);
    if (ef.length) add(2, `${ef.join('、')} 号发动机起火：烧着就一直伤后机身，30 秒不管发动机报废`, `按 Shift+${ef[0]} 关掉它，灭火瓶自动喷，几秒后火灭；之后少一台推力`);
    {
      const leak = s?.apu?.some((x) => x.leak), burn = (inc.fires || []).filter((f) => !(f === 'aft' && (ef.length || leak)));
      if (leak && inc.fires?.includes('aft')) add(2, '后机身起火：泄漏的联氨（APU 燃料）被点着了，不管它会烧进机身', `关掉漏油的 APU（${s.apu.map((x, i) => (x.leak ? [8, 9, 0][i] : null)).filter((x) => x !== null).join(' / ')}），断了燃料几秒后火灭；会少一套液压`);
      if (burn.length) {
        const names = burn.map((f) => PART[f]).join('、'), gear = burn.some((f) => f.startsWith('gear'));
        if (ground) add(2, `${names}起火${gear ? '：硬着陆震断了液压管，油喷到高温刹车上' : ''}；每多烧一秒部件就多坏一分，约 25 秒蔓延到相邻部件`, '尽快刹停：放伞、踩刹车，停稳后消防车 8 秒内扑灭');
        else add(2, `${names}起火，正在蔓延：烧着的部件一直在掉强度`, '尽快落地，动作要柔和；停稳后才有消防车');
      }
    }
    if (p?.eng && !p.glide && flying) {
      const dead = p.eng.failed.map((f, i) => (f && !p.eng.fire?.[i] ? i : -1)).filter((i) => i >= 0);
      if (dead.length && p.eng.run.some(Boolean)) {
        const left = dead.filter((i) => i < 2).length, right = dead.length - left;
        if (left !== right) add(1, `${dead.map((i) => i + 1).join('、')} 号发动机失效：推力不对称，机头往${left > right ? '左' : '右'}偏；爬升率下降`, `蹬${left > right ? '右' : '左'}舵 ${left > right ? 'E' : 'Q'} 保持航向；爬不到巡航高度就在现有高度飞`);
      }
    }
    if (inc.gear_fault) add(2, '起落架上锁没打开（液压卡滞）', '把手柄收起再放下：按两次 G');
    // ---- what is in the air: a microburst, traffic, a thunderstorm cell
    const hz = st.haz, aftKg = s ? s.tank.aft_l + s.tank.aft_r : 0;
    const omsHint = s?.oms && !s.oms.on && aftKg > 150 && flying ? `；还不够就点 OMS 补能 F（后舱 ${Math.round(aftKg)} kg，能烧 ${Math.round(Math.max(...s.oms.left))} 秒）` : '';
    if (hz?.shear) add(2, `五边上有微下击暴流：先是顶风突增 ${Math.round(hz.shear.amp)} m/s（空速虚高），接着整团空气下沉，最后转成顺风（空速和高度一起掉）`, '空速涨的时候别减速、别开减速板；下沉时带杆跟住菱形；宁可快一点接地，别提前拉平');
    if (hz?.traffic) {
      const tf = hz.traffic, zh = tf.turn === 'left' ? '左' : '右';
      add(tf.ra ? 2 : 1, `一架客机正横穿你的航迹，约 ${Math.max(0, Math.round(tf.tcpa ?? 0))} 秒后最接近（照现在的航迹只差 ${Math.round(tf.miss ?? 0)} m）`, `向${zh}压杆 ${tf.turn === 'left' ? 'A' : 'D'} 转弯，从它后面过，或者改变高度 150 m 以上；离得太近会被它的尾流掀一下，更近就是相撞`);
    }
    for (const c of hz?.cells || []) {
      const d = Math.hypot(c.e - st.pos[0], c.n - st.pos[1]) - c.r;
      if (c.in > 0.3) { add(1, '在雷暴单体里：核心是强上升气流和冰雹，边缘是下沉气流；冰雹的伤害随速度的平方涨', `减速、稳住姿态别追着修，朝最近的边缘飞出去${p && !p.glide ? '；发动机可能吸进雨雹熄火（熄了就重新点）' : ''}`); break; }
      // (only while it lies ahead on the track, as the WX AHEAD warning: a cell that is passed is no advice)
      const tk = (st.air?.track ?? 0) * D2R, dx = c.e - st.pos[0], dy = c.n - st.pos[1];
      const ahead = dx * Math.sin(tk) + dy * Math.cos(tk) > 0 && Math.abs(dx * Math.cos(tk) - dy * Math.sin(tk)) < c.r * 1.6;
      if (flying && ahead && d < 30000 && d > 0 && st.pos[2] < c.top + 1500) {
        add(1, `前方 ${(d / 1000).toFixed(0)} km 有雷暴单体（宽 ${(2 * c.r / 1000).toFixed(0)} km，云顶 ${(c.top / 1000).toFixed(0)} km）：雷达上的红色区域`, p && !p.glide ? '绕飞多烧一点油；硬穿就减速，准备好发动机熄火重新点火' : `绕飞要多花能量：看雷达上的滑翔范围圈还够不够${omsHint}；硬穿就先减速`);
        break;
      }
    }
    // ---- the propellant: a leak, the OMS engines, the reaction jets
    if (s?.leak?.length) {
      const aft = s.leak.some((k) => k !== 'fwd');
      add(2, `${s.leak.map((k) => TANK[k]).join('、')}推进剂泄漏（每秒 7 kg）：自燃推进剂的蒸气积在舱里，漏满 40 秒就起火，烧到这一舱空了才灭`,
        aft ? (s.dump_ok ? '最快：排放后舱 K（两舱一起排空，OMS 就没得用了）。想留着：交输到另一舱 , / .（重心会偏），或者点 OMS 把它烧成能量 F' : '排放阀已锁：交输到另一舱 , / .，或点 OMS 烧掉 F')
          : (s.dump_ok ? '排放前舱 J；前舱是抗后重心的配重，排完看一眼重心' : '排放阀已锁：只能等它漏完，尽快落地'));
    }
    if (s?.rcs?.on) add(2, '三套液压全失，舵面不动了：姿控喷口在烧推进剂顶住姿态，力气只够稳住机翼', '马上启动一台有油的 APU（8 / 9 / 0）；推进剂烧完之前必须恢复液压');
    else if (s?.oms?.on) add(0, `OMS 发动机在烧后舱推进剂：推力 ${(s.oms.thrust[0] + s.oms.thrust[1]).toFixed(0)} kN，还能烧 ${Math.round(Math.max(...s.oms.left))} 秒；后舱变轻，重心在往前走`, '能量够了就关掉 F：推进剂同时是配重，也是液压全失时姿控喷口的储备');
    // ---- the vehicle's own failures
    {
      const hot = (s?.apu || []).map((x, i) => (x.hot && x.on && !x.dead && !x.failed ? i : -1)).filter((i) => i >= 0);
      if (hot.length) add(1, `APU ${hot.map((i) => i + 1).join('、')} 排气超温：再运行 ${Math.max(0, Math.round(Math.min(...hot.map((i) => s.apu[i].hot.left))))} 秒就抱死报废`, `现在关掉它（${hot.map((i) => [8, 9, 0][i]).join(' / ')}），冷却 30 秒后再启动；这段时间少一套液压，拉平前要开回来`);
    }
    if (inc.bf_run === 'run' && manual) add(2, '体襟翼被故障的自动配平通道推向极限：俯仰配平被打乱，升降副翼在硬顶，余量越来越小', '按 L 把体襟翼切到手动（立刻停住），再按住 [ 或 ] 调回原位；之后别切回自动');
    if (inc.law_lost && manual) add(2, '飞控计算机在重启：飞行轨迹操纵和失速 / 超速 / 近地保护都没了，推拉杆现在直接改迎角', '小幅操纵，自己盯住空速和下沉率；二三十秒后恢复');
    if (inc.n_limit) add(1, `翼梁疲劳裂纹：结构限制从 2.5 g 降到 ${inc.n_limit.toFixed(1)} g，超过就继续裂`, '坡度别超过 45°，拉起和拉平都提前、放缓');
    if (inc.v_limit) add(1, `${PART[inc.v_limit.part]}前缘蒙皮松动：超过 ${Math.round(inc.v_limit.keas)} kt 气流会把它越撕越大`, '外下滑道别冲到 290 kt：开减速板 X、把下滑放缓一点，多出来的能量靠航迹消耗');
    if (inc.jam !== null && inc.jam !== undefined && flying) add(1, inc.jam === 5 ? '方向舵作动器卡死：偏航只能靠坡度和侧滑自己稳定' : `${ELEVON[inc.jam]}升降副翼卡死在原位：其余三块在替它出力，滚转和俯仰的余量都小了`, inc.jam === 5 ? '侧风里别指望蹬舵修正，接地后用前轮转向和差动刹车' : '动作柔和，别同时要大坡度又要大过载');
    if (p?.eng?.vib?.some((v, i) => v && p.eng.run[i]) && !p.glide) {
      const i = p.eng.vib.findIndex((v, k) => v && p.eng.run[k]);
      add(1, `${i + 1} 号发动机轴承振动：转速高于 60% 还能撑约 ${Math.round(p.eng.vib_left[i])} 秒，然后起火`, `收油门到 60% 以下它就不再恶化（推力不够会掉高度）；或者关掉它 Shift+${i + 1}，要用的时候再点着顶一小段`);
    }
    if (s?.jet?.leak && p && !p.glide) add(2, `${s.jet.leak === 'a' ? '后' : '前'}油箱在漏油（每秒 3.5 kg，和两台发动机烧的差不多）`, `按 / 改为只用${s.jet.leak === 'a' ? '后' : '前'}箱供油，让发动机先把会漏掉的油烧掉；别往那一箱转油`);
    // ---- the tower
    if (atc.hold != null) add(1, `塔台：跑道暂时关闭，在入口点盘旋等待（还剩 ${Math.floor(atc.hold / 60)}:${String(Math.floor(atc.hold % 60)).padStart(2, '0')}）`, `跟着指引盘旋，别进场${p ? `；燃油 ${(p.fuel / 1000).toFixed(1)} t，油不够塔台会先放行` : ''}`);
    if (st.alt) add(1, `塔台：本场跑道关闭，备降${st.alt.name}（跑道 ${(st.alt.length / 1000).toFixed(1)} km × ${Math.round(st.alt.width)} m）`, '指引已改到那条跑道，跟着飞；它比着陆场短而窄：对准中线，接地后马上放伞、刹车');
    const last = (code, secs) => { const l = atc.log || []; for (let i = l.length - 1; i >= 0; i--) if (l[i].code === code) return st.t - l[i].t < secs ? l[i] : null; return null; };
    if (last('rwy', 90)) add(1, `塔台：改用 ${g.rwy || p?.dest || ''} 号跑道${atc.wx && st.t - atc.wx.t < 150 ? '（风向变了，原来那头成了顺风）' : '（原来那头被占用）'}`, '制导已经按新跑道重新规划：跟着新的菱形飞，会多绕一段');
    if (last('clear', 40)) add(0, '塔台：跑道已开放，可以进场', '跟指引飞向跑道延长线');
    if (atc.wx && st.t - atc.wx.t < 150) {
      const x = atc.wx;
      add(1, `天气转坏：风转到 ${String(x.dir).padStart(3, '0')}° / ${Math.round(x.wind)} m/s${x.kind === 'storm' ? '，雷暴压到机场上空，跑道积水' : '，降雨、云底压低'}`,
        x.kind === 'storm' ? '颠簸会加剧：速度留余量；湿跑道刹车距离变长、可能滑水，接地后先放伞' : '穿出云底才看得见跑道：跟紧指引；颠簸里小幅修正');
    }
    // ---- the control law's protections
    const prot = manual && st.path?.prot;
    if (prot === 'ground') add(2, '下沉太快、离地太近：再不改出就来不及了', '近地保护已经接管俯仰在拉起，别推杆');
    else if (prot === 'speed') add(1, `速度到结构限制（${Math.round(a.keas ?? 0)} kt）`, `超速保护在抬头减速；${ax.sb === 'AUTO' ? '减速板也会自动开' : '开减速板 X 更快'}`);
    else if (prot === 'alpha') add(1, '迎角到上限：再抬头机翼就要失速', '系统不让再带杆；想少掉高度只能靠速度，别硬拉');
    else if (prot === 'flare') add(0, '离地很近、速度不富余：现在拉平会飘起来再砸下去', '系统让飞机沿拉平曲线下去，轻带杆配合即可');
    // ---- energy against the plan, and the wind that explains it
    if (flying && manual && /TAEM/.test(g.phase || '') && isFinite(g.energy_err)) {
      const e = g.energy_err;
      if (e > 600) add(1, `能量偏高 ${Math.round(e)} m${w && w.head < -3 ? `（顺风 ${Math.round(-w.head)} m/s 在推着你）` : ''}：照这样到跑道会又高又快`, ax.sb === 'AUTO' ? '减速板已自动开大，指引会绕大一点消耗能量：跟着菱形飞' : '开减速板 X，按指引绕大一点');
      else if (e < -600) add(1, `能量偏低 ${Math.round(-e)} m${w && w.head > 5 ? `（顶风 ${Math.round(w.head)} m/s 比计划多吃能量）` : ''}：再这样可能滑不到跑道`, `${(st.surf?.speedbrake ?? 0) > 15 && ax.sb !== 'AUTO' ? '收减速板 Z，' : ''}少压坡度、对准跑道直飞${omsHint}`);
    }
    if (flying && g.reachable === false && !/A\/L/.test(g.phase || '') && !p?.eng?.run?.some(Boolean)) add(2, g.energy_high ? '能量太高：离跑道太近，正常进场消耗不完' : '能量不够：按正常航线到不了跑道', g.energy_high ? '开足减速板，跟指引多绕' : `保持最佳滑翔（圆圈对准菱形），不要转弯，直飞跑道${omsHint}`);
    // ---- the air
    if (flying) {
      const turb = env.turb ?? 0, storm = env.storm ?? 0;
      if (turb > 0.28 || storm > 0.3) add(storm > 0.5 ? 1 : 0, `气流颠簸${storm > 0.3 ? '（雷暴云附近）' : ''}：阵风在推飞机，姿态和圆圈会来回晃`, '小幅、柔和地修正，盯住趋势别追着打杆；速度多留一点');
      const dr = env.draft ?? 0;
      if (dr < -2.5) add(1, `下沉气流 ${Math.round(-dr)} m/s：飞机被往下压，能量在流失`, '带杆把圆圈拉回菱形，必要时收减速板');
      else if (dr > 2.5) add(0, `上升气流 ${Math.round(dr)} m/s：飞机被往上托，能量变多`, '推杆保持轨迹，减速板会多开一些');
      if (w && (agl < 1500 || /A\/L/.test(g.phase || ''))) {
        if (Math.abs(w.cross) > 4) add(1, `侧风 ${Math.round(Math.abs(w.cross))} m/s 从${w.cross > 0 ? '右' : '左'}边吹来：飞机会被吹向跑道${w.cross > 0 ? '左' : '右'}侧`, `机头稍偏向${w.cross > 0 ? '右' : '左'}（上风）压住航迹，接地前蹬${w.cross > 0 ? '左' : '右'}舵 ${w.cross > 0 ? 'Q' : 'E'} 把机头摆正`);
        if (w.head < -2.5) add(1, `顺风 ${Math.round(-w.head)} m/s 着陆：地速更快，接地点会靠后、滑跑更长`, '瞄近一点，接地后尽早放伞刹车');
      }
    }
    if (ground && st.status !== 'TAKEOFF') {
      if (Math.max(...(st.gear?.hydro || [0])) > 0.5) add(1, '跑道积水，轮胎浮在水膜上（滑水）：刹车和转向几乎没用', '别猛踩刹车；靠减速伞和方向舵，速度掉下来轮胎才会重新抓地');
      if (inc.tyre) add(1, `${inc.tyre === 'left' ? '左' : '右'}主轮爆胎：那一侧阻力大，飞机往${inc.tyre === 'left' ? '左' : '右'}拽`, `蹬${inc.tyre === 'left' ? '右' : '左'}舵 ${inc.tyre === 'left' ? 'E' : 'Q'} 顶住，刹车只剩另一侧`);
      if (inc.chute_fail) add(1, '减速伞没放出来：少了最大的一份阻力', '全靠刹车：分段踩，留意刹车热量');
    }
    // ---- the vehicle: hydraulics, load, damage
    if (s) {
      if (s.hyd === 1) add(1, '只剩一套液压：舵面只有不到一半的速度，刹车减半', '所有动作提前、放慢；能重启的 APU 赶紧启动');
      else if (s.hyd === 2) add(0, '少了一套液压：舵面慢了两成', '动作柔和一点，别来回猛打');
      const c = s.cg, st0 = c?.state;
      if (st0 === 'aft') add(2, `重心超后限 ${Math.abs(c.x).toFixed(2)} m${s.payload > 0 ? `（货舱里 ${(s.payload / 1000).toFixed(1)} t 载荷压着后面）` : ''}：飞机俯仰不稳，拉起时容易越拉越猛直到失速`, s.dump_ok ? `排放后舱 K 把重心拉回来${s.payload > 0 ? '；前舱是配重，别排' : ''}` : '排放阀已锁：俯仰动作一定要小，提前、缓慢地拉平');
      else if (st0 === 'fwd') add(1, `重心超前限 ${Math.abs(c.x).toFixed(2)} m：机头沉，升降副翼已经上偏配平，拉平时不够用，接地会又快又重`, s.dump_ok ? '排放前舱 J（要几十秒，早点开始）' : '排放阀已锁：提前带杆，宁可早拉平');
      else if (st0 === 'left' || st0 === 'right') add(1, `重心偏${st0 === 'left' ? '左' : '右'}：飞机一直想往${st0 === 'left' ? '左' : '右'}滚，副翼要一直顶着`, `交输：把推进剂调到${st0 === 'left' ? '右舱 .' : '左舱 ,'}`);
      if (s.heavy && flying && (!p || p.glide)) add(st0 === 'ok' ? 1 : 0, `超过最大着陆重量 ${((s.mass_ldg - s.mass_max) / 1000).toFixed(1)} t：进场和接地更快，刹车要吸收更多能量`, s.dump_ok ? '还能排的话排掉一些（看着重心箭头，别排出范围）' : '接地后先放伞，速度降到 140 kt 以下再用力刹车');
      if ((s.dump_fwd || s.dump_aft) && s.dump_ok && flying) {
        const sink = -(a.vs ?? 0), left = sink > 3 ? ((a.agl ?? 0) - (s.dump_floor || 1500)) / sink : null;
        if (left !== null && left < 45) add(1, `正在排放，${Math.max(0, Math.round(left))} 秒后降到 ${Math.round(s.dump_floor || 1500)} m 阀门就锁死`, '排不完就得带着现在的重心和重量着陆');
      }
      if (s.jet?.feed_fault && p && !p.glide) add(1, `${s.jet.feed_fault === 'a' ? '后' : '前'}油箱供油阀卡死：发动机只烧另一箱，重心在慢慢往${s.jet.feed_fault === 'a' ? '后' : '前'}走，那一箱烧完就断油`, `开转输泵把这箱油调过去（${s.jet.feed_fault === 'a' ? ';' : "'"}），供油的那箱别让它见底`);
      const bh = s.brake?.heat ?? 0;
      if (ground && bh >= 0.8) add(bh >= 1 ? 2 : 1, `刹车吸收的能量到上限的 ${Math.round(bh * 100)}%${s.heavy ? '（超重着陆）' : ''}：${bh >= 1 ? '已经在衰退，再踩可能烧穿易熔塞' : '再踩会开始衰退'}`, '松开一些，让减速伞和气动阻力多干活');
    }
    if (inc.sb_jam && flying) add(1, '减速板驱动受损，只剩一成速度：它跟不上指引的要求', '能量要提前管：靠航迹和坡度调整，别等偏差大了再动');
    const [wp, wh] = worstPart(inc);
    if (wp && wh < 55) {
      const fx = { wing_l: '左侧升降副翼只剩一半速度', wing_r: '右侧升降副翼只剩一半速度', tail: '方向舵和减速板只剩一半速度', aft: '丢了一套液压', nose: '风挡破裂', gear_n: '前轮转向失效', gear_l: '左主轮可能爆胎', gear_r: '右主轮可能爆胎', fuselage: '' }[wp];
      add(wh < 40 ? 2 : 1, `${PART[wp]}受损，只剩 ${Math.round(wh)}%${fx ? `：${fx}` : ''}`, wp.startsWith('gear') ? '接地一定要轻（下沉率 1 m/s 以内），那条腿再受力会垮' : '别再拉大过载、别超速，这个部件再受力会断');
    }
    // ---- nothing wrong: what this part of the flight is about
    if (out.length < 2 && flying && manual && !p?.eng?.run?.some(Boolean)) {
      const sub = g.sub || '';
      if (/FLARE/.test(sub)) add(0, '最后拉平：把下沉率从每秒十几米收到 1 米以内', '轻带杆，别拉飘；主轮接地后松杆让机头落下');
      else if (/PREFLARE|IGS/.test(sub)) add(0, '拉起改平：陡下滑结束，转入 1.5° 的浅下滑', `跟着菱形带杆${st.gear?.down_cmd ? '' : '；离地 90 m 左右放起落架 G'}`);
      else if (/A\/L/.test(g.phase || '')) add(0, '外下滑道：机头朝下约 20° 俯冲是正常的，用它保持 290 kt 的进场速度', '把圆圈放在菱形里；速度由减速板管，离地约 500 m 开始拉起');
      else if (/TAEM/.test(g.phase || '') && Math.abs(st.fd?.bank ?? 0) > 18) add(0, '绕对准锥转弯：一边把多余的高度和速度转掉，一边对正跑道延长线', '跟着菱形保持坡度，转出来就对着跑道了');
      else if (/TAEM/.test(g.phase || '')) add(0, `飞向对准锥：到跑道还有 ${isFinite(g.range_to_go) ? (g.range_to_go / 1000).toFixed(0) : '—'} km 航程`, '圆圈套住菱形；雷达上的虚线是还滑得到的范围');
    }
    out.sort((x, y) => y.level - x.level);
    return (this._whyList = out.slice(0, 3));
  }
  _showWhy(list) {
    const key = list.map((x) => x.level + x.cause + x.act).join('|');
    if (key === this._whyKey) return;
    this._whyKey = key;
    this.el.whyList.innerHTML = list.map((x) => `<li class="l${x.level}"><b>${x.cause}</b>${x.act ? `<span>${x.act}</span>` : ''}</li>`).join('');
    this.el.why.className = `glass${list.length ? ' on' : ''}${list[0]?.level === 2 ? ' warn' : list[0]?.level === 1 ? ' caution' : ''}`;
    // the toasts line up under the card
    document.body.style.setProperty('--why-h', list.length ? `${this.el.why.offsetHeight + 8}px` : '0px');
  }
  /** the runway the flight lands on: the site's own, or the one the tower diverted it to (st.alt) - shaped like
   *  world.runway for the map, the markers and the displays */
  activeRunway(st) {
    const a = st?.alt;
    if (!a) return this.world?.runway || null;
    if (this._altRw?.id !== a.id) this._altRw = { id: a.id, name: a.name, center_en: a.center, heading_deg: a.heading, length: a.length, width: a.width, elevation: a.elev, ends: a.ends, overrun: 150, shoulder: 7.5 };
    return this._altRw;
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
    } else {
      // the same warnings as before: their figures (a distance, a time left) and their level keep moving
      const li = this.el.alertList.children;
      for (let i = 0; i < li.length; i++) {
        const x = list[i], hd = li[i].firstElementChild, sp = li[i].lastElementChild, zh = x.zh || '', cls = `l${x.level}`;
        if (hd.textContent !== x.text) hd.textContent = x.text;
        if (sp.textContent !== zh) sp.textContent = zh;
        if (li[i].className !== cls) li[i].className = cls;
      }
    }
    if (lvl !== this._warnLvl) {
      this._warnLvl = lvl;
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
    const [wpart, hull] = st.inc ? worstPart(st.inc) : [null, 100], burning = !!st.inc?.fires?.length;
    const hc = `fs-hull${hull < 40 || burning ? ' bad' : hull < 70 ? ' mid' : ''}`;
    const ht = burning ? `起火 · ${PART[st.inc.fires[0]] || ''}` : wpart && hull < 99.5 ? `${PART[wpart]} ${Math.round(hull)}%` : '机体 100%';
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
    if (st.sys?.oms?.on) parts.push(`OMS <b>${(st.sys.oms.thrust[0] + st.sys.oms.thrust[1]).toFixed(0)}</b> kN`);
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
      if (fd.chute && !(st.chute > 0.005) && !st.chute_jettisoned && gs > 32 && !inc.chute_fail) out.push(`放减速伞 ${k('C')}`);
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
    if (rc && !rc.ok) out.unshift(`<span class="bad">照现在的能量可能滑不到跑道</span>：对准跑道少转弯${(st.surf?.speedbrake ?? 0) > 20 ? '，收减速板' : ''}${st.sys?.oms && !st.sys.oms.on && st.sys.tank.aft_l + st.sys.tank.aft_r > 150 ? `，点 OMS 补能 ${k('F')}` : ''}`);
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
    const c = this.activeRunway(st)?.center_en || [0, 0];
    const d = Math.hypot(st.pos[0] - c[0], st.pos[1] - c[1]);
    const thr = st.rwy?.dist_thr?.[st.gnc?.rwy] ?? d;
    // (toward the runway, at the distance of its threshold; track clockwise from north)
    const brg = Math.atan2(c[0] - st.pos[0], c[1] - st.pos[1]) - (st.air?.track ?? 0) * D2R;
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
    const rw = this.activeRunway(st), rc = rw.center_en || [0, 0], d = Math.hypot(st.pos[0] - rc[0], st.pos[1] - rc[1]);
    const end = st.gnc?.rwy || st.pw?.dest || '';
    const out = [];
    // hazards (sim/hazards.py): crossing traffic, thunderstorm cells within 80 km - the view's marks, in caution
    // colours (the radar scope draws them itself)
    const hz = [];
    if (st.haz?.traffic) { const tf = st.haz.traffic; hz.push({ e: tf.e, n: tf.n, h: tf.alt, name: tf.ra ? `冲突飞机 · 向${tf.turn === 'left' ? '左' : '右'}转` : '冲突飞机', next: false, haz: true, col: tf.ra ? '#ff3b30' : '#ffe04a' }); }
    for (const c of st.haz?.cells || []) {
      if (Math.hypot(c.e - st.pos[0], c.n - st.pos[1]) < 80000) hz.push({ e: c.e, n: c.n, h: clamp(st.pos[2], c.base + 500, c.top - 500), name: '雷暴单体', next: false, haz: true, col: '#ffe04a' });
    }
    const tel = st.pw && !st.pw.glide ? st.pw.tel : null;
    if (tel && st.pw.lh?.leg === 1 && st.pw.lh.exit) {
      // long haul leg 1: the exit point toward the destination is all there is to fly to
      const x = st.pw.lh.exit;
      return [{ e: x[0], n: x[1], h: tel.target?.alt ?? st.pos[2], name: `出境点 · 飞往${st.pw.lh.to_zh}`, next: true }, ...hz];
    }
    const wp = tel && (tel.wp || (tel.phase === 'ENROUTE' || tel.phase === 'CLIMB' || tel.phase === 'ORBIT' ? tel.gate : null));
    if (wp) {
      const gate = tel.gate && Math.hypot(wp[0] - tel.gate[0], wp[1] - tel.gate[1]) < 50;
      out.push({ e: wp[0], n: wp[1], h: tel.target?.alt ?? st.pos[2], name: st.atc?.hold != null ? '入口点 · 盘旋等待' : tel.phase === 'ORBIT' ? '入口点 · 盘旋爬升' : gate ? '入口点' : '转弯点', next: true });
    }
    if (d > 3000 || (st.air?.agl ?? 0) > 600) {
      // (at the threshold of the end in use, so the label reads the same distance as the displays)
      const hd = rw.heading_deg * D2R, sg = String(end) === String(rw.ends?.[1]) ? -1 : String(end) === String(rw.ends?.[0]) ? 1 : 0;
      out.push({ e: rc[0] + Math.sin(hd) * rw.length / 2 * sg, n: rc[1] + Math.cos(hd) * rw.length / 2 * sg, h: rw.elevation || 0, name: `${st.alt ? `备降 · ${st.alt.name}` : this.site.short_zh || this.site.name_zh || '目的地'}${end ? ` ${end} 号跑道` : ''}`, next: !wp });
    }
    out.push(...hz);
    return out.length ? out : null;
  }

  // ------------------------------------------------------------------ flight director instrument
  _drawFd(st, inp, manual) {
    const cv = this.el.fd, g = cv.getContext('2d'), k = this.fdDpr;
    g.setTransform(k, 0, 0, k, 0, 0);
    g.clearRect(0, 0, 344, 118);
    const a = st.air || {}, fd = st.fd || {}, cmd = st.cmd || {}, w = st.warn || {};
    const FDc = '#ffae1a', CMDc = '#45e0ff', ACT = '#f0f0ee', DIM = '#a2a4a6';
    g.lineCap = 'round'; g.textBaseline = 'middle';
    const text = (s, x, y, col = DIM, size = 10, align = 'center', wt = 500) => {
      if (/^[\x20-\x7e°%·]*$/.test(s)) { strokeText(g, s, x, y, size * 1.12, col, align, wt >= 600 ? '700' : '400', 'middle'); return; }
      g.font = `${wt} ${size}px ${UIF}`; g.fillStyle = col; g.textAlign = align; g.fillText(s, x, y);
    };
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
        g.strokeStyle = '#ff3b30'; g.lineWidth = 4; g.beginPath(); g.moveTo(x0 + 3, y(w.alpha_stall)); g.lineTo(x0 + 3, yc - half); g.stroke();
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
      g.fillStyle = '#060a12'; g.fillRect(x0, y0, 14, hh);
      g.fillStyle = 'rgba(240,240,238,0.8)'; g.fillRect(x0, y0 + hh * (1 - sb), 14, hh * sb);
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
      g.fillStyle = '#060a12'; g.fillRect(cx - s, cy + s + 6, 2 * s, 5); g.strokeStyle = 'rgba(44,56,70,0.9)'; g.strokeRect(cx - s + 0.5, cy + s + 6.5, 2 * s - 1, 4);
      g.fillStyle = manual ? CMDc : DIM; g.fillRect(cx + Math.min(0, yw) * s, cy + s + 6, Math.abs(yw) * s || 1, 5);
      text('舵', cx, 110, DIM, 9.5);
    }
    if (fdLost) {
      g.fillStyle = '#060a12'; g.fillRect(96, 26, 104, 18); g.strokeStyle = '#ff3b30'; g.lineWidth = 1; g.strokeRect(96.5, 26.5, 103, 17);
      text('飞行指引失效', 148, 35, '#ff3b30', 11, 'center', 700);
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
    if (td && td.mass) notes.push(td.heavy ? `<span class="bad">超重着陆：${(td.mass / 1000).toFixed(1)} t（最大着陆重量 104 t）</span>` : `着陆重量 ${(td.mass / 1000).toFixed(1)} t`);
    if (L.alt) notes.push(`<span class="ok">备降成功：${L.alt.name}</span>`);
    if (td && td.closed) notes.push(`<span class="bad">无视塔台指令，在关闭的跑道上着陆：扣 ${s.violation || 25} 分</span>`);
    if (stop && stop.brake > 0.6) notes.push(`<span class="${stop.brake >= 1 ? 'bad' : ''}">刹车吸收的能量：上限的 ${Math.round(stop.brake * 100)}%${stop.brake >= 1.45 ? '，易熔塞熔化，主轮泄气' : stop.brake >= 1 ? '，已衰退' : ''}</span>`);
    // airframe health and the incidents of this flight (notes only: they do not change the score)
    if (L.parts) {
      const hurt = Object.entries(L.parts).filter(([, v]) => v < 99.5).sort((x, y) => x[1] - y[1]);
      notes.push(hurt.length ? `<span class="${hurt[0][1] < 40 ? 'bad' : ''}">机体受损：${hurt.map(([id, v]) => `${PART[id]} ${Math.round(v)}%`).join('、')}</span>` : '机体各部件完好');
      if (L.fires && L.fires.length) notes.push(`<span class="bad">起火：${L.fires.map((id) => PART[id] || id).join('、')}</span>`);
    } else if (L.hull !== null && L.hull !== undefined) {
      const h = Math.round(L.hull);
      notes.push(h >= 100 ? '机体完好 100%' : `<span class="${h < 40 ? 'bad' : ''}">机体健康 ${h}%</span>`);
    }
    if (L.incidents && L.incidents.length) {
      const name = { bird: '鸟撞', lightning: '雷击', apu_fail: 'APU 故障', fuel_leak: '燃料泄漏', gear_fault: '起落架卡住', tyre: '爆胎', engine_fail: '发动机失效', ingest: '发动机吸鸟',
        sb_jam: '减速板故障', chute: '减速伞失效', wx: '天气转坏', rwy: '换跑道', closed: '跑道关闭', hold: '盘旋等待', fire: '发动机起火', flameout: '发动机熄火', feed: '供油阀故障', burn: '起火', engine_out: '发动机失效',
        cell: '穿越雷暴单体', hail: '冰雹', shear: '风切变', traffic: '空中交通冲突', prop_leak: '推进剂泄漏', bf_run: '体襟翼失控', gpc: '飞控计算机重启',
        airdata: '空速管故障', bus: '电源故障', smoke: '驾驶舱冒烟', apu_hot: 'APU 超温', crack: '翼梁裂纹', panel: '蒙皮松动', jam: '舵面卡死', shift: '载荷移位',
        brake: '刹车失效', nws: '前轮转向失效', vib: '发动机振动', jet_leak: '油箱漏油' };
      const counts = {};
      for (const id of L.incidents) counts[id] = (counts[id] || 0) + 1;
      const list = Object.entries(counts).map(([id, n]) => (name[id] || id) + (n > 1 ? ` ×${n}` : '')).join('、');
      notes.push(L.crash ? `遭遇的意外：${list}` : `<span class="ok">化解了 ${L.incidents.length} 次意外：${list}</span>`);
    }
    if (L.prop && (L.prop.oms || L.prop.rcs || L.prop.dumped || L.prop.leaked)) {
      const q = L.prop;
      notes.push(`推进剂：${[q.oms && `OMS 烧掉 ${q.oms} kg`, q.rcs && `姿控喷口用了 ${q.rcs} kg`, q.dumped && `排放 ${q.dumped} kg`, q.leaked && `泄漏 ${q.leaked} kg`].filter(Boolean).join('，')}，落地时还剩 ${q.left} kg`);
    }
    const pw = L.powered;
    if (pw && pw.lh) {
      const lh = pw.lh, l1 = lh.leg1 || {};
      notes.push(`长线航程 ${fmtKm(lh.dist)} km：${l1.roll ? `${l1.dep_end} 号跑道起飞滑跑 ${l1.roll} m、${l1.lof_keas} KEAS 离地，` : ''}爬升出境用了 ${fmtH(l1.t || 0)}；`
        + `跨洋巡航 ${fmtKm(lh.cruise_dist)} km、${fmtH(lh.cruise_time)}，空中加油 ${lh.refuels} 次（共加 ${Math.round(lh.took / 1000)} t）`);
      if (lh.events?.length) notes.push(`跨洋途中：${lh.events.map((e) => `${e.title}${e.choice ? `（${e.choice}）` : ''}`).join('；')}`);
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
