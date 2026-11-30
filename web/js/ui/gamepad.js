// Gamepads and flight sticks (browser Gamepad API) for the manual flight.
//
// Polled by main.js's 30 Hz control sender, next to the keyboard and the touch stick: the analog stick goes into
// the same pitch / roll / yaw rate commands (the simulator's law is unchanged - full deflection = 5 deg/s alpha,
// 15 deg/s bank), the trigger into the wheel brakes, the throttle into the lever.  One-shot functions (gear, chute,
// view, autopilot hand-over, restart, pause) are delivered as the keyboard's own key presses, so the game mode, the
// lesson and the free-flight page react to them exactly as to the keys.
//
// Two kinds of device:
//  * "standard" mapping (Xbox / PlayStation / most USB pads in Chrome): fixed layout, sensible defaults below.
//  * anything else (flight sticks, throttles, pedals: raw HID axes in whatever order the driver reports): a guess
//    for the common sticks, and a small panel where the player assigns each function by moving the axis / pressing
//    the button.  Mappings are remembered per device name in localStorage.
//
// Nothing here runs or changes anything while no gamepad is connected: poll() returns zeros.

const LS = 'pl.pad.v1';

/** analog functions. center: a spring-centred axis (-1..1); otherwise a lever / pedal (0..1) */
export const PAD_AXES = [
  { id: 'pitch', name: '俯仰', note: '前推 = 低头', center: true },
  { id: 'roll', name: '滚转', center: true },
  { id: 'yaw', name: '偏航（方向舵 / 杆扭转）', center: true },
  // the Shuttle's SBTC: one lever that is the throttle while engines run and the speedbrake in the glide
  { id: 'lever', name: '油门 / 减速板杆', note: '绝对位置：发动机工作时是油门，滑翔时是减速板', center: false },
  { id: 'leverRate', name: '油门 / 减速板（推拉）', note: '回中摇杆：推 = 加，拉 = 减', center: true },
  { id: 'brakes', name: '机轮刹车', note: '扳机 / 脚踏，按下程度 = 刹车力度', center: false },
];
/** buttons. key: delivered as that key press; hold: read every tick while held */
export const PAD_BUTTONS = [
  { id: 'gear', name: '起落架', key: 'KeyG' },
  { id: 'chute', name: '减速伞', key: 'KeyC' },
  { id: 'brakes', name: '刹车（按住）', hold: true },
  { id: 'sbOpen', name: '减速板 开（按住）', hold: true },
  { id: 'sbClose', name: '减速板 收（按住）', hold: true },
  { id: 'thrUp', name: '油门 +（按住）', hold: true },
  { id: 'thrDn', name: '油门 −（按住）', hold: true },
  { id: 'view', name: '切换视角' },
  { id: 'mode', name: '自动 / 手动 交接', key: 'KeyM' },
  { id: 'restart', name: '重新开始（按住 1 秒）', key: 'KeyR', longPress: 1000 },
  { id: 'pause', name: '暂停 / 继续', key: 'KeyP' },
];

// a = axis index, b = button index (its analog .value; triggers of standard pads are buttons), inv = reversed,
// dir = the half of an axis that acts as a button (hat switches, throttles used as buttons)
const STANDARD = {
  axes: { pitch: { a: 1 }, roll: { a: 0 }, yaw: { a: 2 }, leverRate: { a: 3, inv: true }, brakes: { b: 6 } },
  buttons: { gear: { b: 0 }, chute: { b: 1 }, mode: { b: 2 }, view: { b: 3 }, sbClose: { b: 4 }, sbOpen: { b: 5 },
    brakes: { b: 7 }, restart: { b: 8 }, pause: { b: 9 }, thrUp: { b: 12 }, thrDn: { b: 13 } },
};
/** non-standard device: Chrome reports generic HID axes by usage (X, Y, Z, Rx, Ry, Rz, slider, dial); the common
 *  twist sticks have the twist on Rz (5) and the throttle wheel on the slider (6) or on Z (2) */
function stickDefaults(pad) {
  const n = pad.axes.length;
  const axes = { pitch: { a: 1 }, roll: { a: 0 } };
  if (n > 5) axes.yaw = { a: 5 };
  if (n > 6) axes.lever = { a: 6, inv: true };
  else if (n > 2) axes.lever = { a: 2, inv: true };
  if (!axes.yaw && n > 3) axes.yaw = { a: 3 };
  return { axes, buttons: { brakes: { b: 0 }, gear: { b: 1 }, chute: { b: 2 }, mode: { b: 3 }, view: { b: 4 }, pause: { b: 5 },
    sbClose: { b: 6 }, sbOpen: { b: 7 }, restart: { b: 8 } } };
}
const clone = (o) => JSON.parse(JSON.stringify(o));
const padKey = (pad) => (pad.mapping === 'standard' ? 'std:' : 'raw:') + pad.id;
const padName = (pad) => pad.id.replace(/\s*\((STANDARD GAMEPAD\s*)?Vendor: \w+ Product: \w+\)\s*/i, '').trim() || pad.id;
// a hat switch reports about 3.3 when centred: anything beyond full scale is "no input"
const axisVal = (pad, i) => { const v = pad.axes[i]; return v === undefined || !isFinite(v) || Math.abs(v) > 1.05 ? 0 : v; };

export class GamepadInput {
  /**
   * hooks: key(code) - deliver a key press; view() - next camera; toast(text, level, ms)
   */
  constructor(hooks) {
    this.hooks = hooks;
    this.cfg = { enabled: true, dz: 0.08, expo: 0.35, maps: {} };
    try { Object.assign(this.cfg, JSON.parse(localStorage.getItem(LS) || '{}')); } catch { /* defaults */ }
    this.known = new Map();          // index -> key of the pads seen last poll (hot-plug)
    this.prevBtn = {};               // function -> held last poll
    this.downAt = {};                // function -> time the press started (long presses)
    this.fired = {};                 // long press already delivered
    this.levers = {};                // pad key + function -> last applied absolute lever value
    this.capture = null;             // settings panel: { kind, id, base } while waiting for an input
    this.out = { connected: false, pitch: 0, roll: 0, yaw: 0, brakes: 0, lever: null, leverRate: 0, hold: {} };
    this._buildBadge();
    // connect events only nudge: the poll itself notices pads (Chrome only exposes one after a button press)
    addEventListener('gamepadconnected', () => this.poll());
    addEventListener('gamepaddisconnected', () => this.poll());
  }

  save() { try { localStorage.setItem(LS, JSON.stringify(this.cfg)); } catch { /* private mode */ } }
  pads() {
    let list = [];
    try { list = navigator.getGamepads ? [...navigator.getGamepads()] : []; } catch { list = []; }
    return list.filter((p) => p && p.connected !== false);
  }
  mapFor(pad) {
    const k = padKey(pad);
    if (!this.cfg.maps[k]) this.cfg.maps[k] = clone(pad.mapping === 'standard' ? STANDARD : stickDefaults(pad));
    return this.cfg.maps[k];
  }
  resetMap(pad) { delete this.cfg.maps[padKey(pad)]; this.mapFor(pad); this.save(); }

  /** stick shaping: dead zone around the centre, then a cubic blend (expo) for fine control near neutral */
  shape(v) {
    const dz = this.cfg.dz, a = Math.abs(v);
    if (a <= dz) return 0;
    const x = Math.min(1, (a - dz) / (1 - dz)), k = this.cfg.expo;
    return Math.sign(v) * ((1 - k) * x + k * x * x * x);
  }
  /** raw value of a source: -1..1 for axes, 0..1 for buttons */
  raw(pad, src) {
    if (!src) return null;
    if (src.b !== undefined) { const b = pad.buttons[src.b]; return b ? (b.value || (b.pressed ? 1 : 0)) : null; }
    if (src.a !== undefined) { if (src.a >= pad.axes.length) return null; return axisVal(pad, src.a); }
    return null;
  }
  pressed(pad, src) {
    if (!src) return false;
    if (src.b !== undefined) { const b = pad.buttons[src.b]; return !!b && (b.pressed || b.value > 0.5); }
    if (src.a !== undefined) return axisVal(pad, src.a) * (src.dir || 1) > 0.5;
    return false;
  }

  /** called at 30 Hz; returns the merged input of all pads (largest deflection wins) */
  poll() {
    const o = this.out, pads = this.cfg.enabled ? this.pads() : [];
    o.pitch = o.roll = o.yaw = o.brakes = o.leverRate = 0; o.lever = null;
    const held = {};
    // hot-plug
    const now = new Map(pads.map((p) => [p.index, padKey(p)]));
    for (const [i, k] of now) if (this.known.get(i) !== k) this.hooks.toast?.(`手柄已连接：${padName(pads.find((p) => p.index === i))}`, 'info', 3500);
    for (const [i] of this.known) if (!now.has(i)) this.hooks.toast?.('手柄已断开', 'warn', 3000);
    if (now.size !== this.known.size || [...now].some(([i, k]) => this.known.get(i) !== k)) { this.known = now; this._badge(); this._panelDevices(); }
    o.connected = pads.length > 0;
    if (this.capture) { this._capture(pads); return o; }
    const pick = (cur, v) => (Math.abs(v) > Math.abs(cur) ? v : cur);
    for (const pad of pads) {
      const m = this.mapFor(pad), pk = padKey(pad);
      for (const ax of PAD_AXES) {
        const src = m.axes[ax.id];
        let v = this.raw(pad, src);
        if (v === null) continue;
        if (src.inv) v = src.b !== undefined ? 1 - v : -v;
        if (ax.center) { o[ax.id] = pick(o[ax.id], this.shape(v)); continue; }
        // levers / pedals: an axis runs -1..1 over its travel, a button (trigger) 0..1
        let u = src.b !== undefined ? v : (v + 1) / 2;
        u = Math.max(0, Math.min(1, u));
        if (ax.id === 'brakes') { o.brakes = Math.max(o.brakes, u < 0.04 ? 0 : u); continue; }
        // the absolute lever takes over only once it is moved: a throttle left anywhere does not yank the
        // speedbrake / throttle set by the keys or the autopilot at connect time or after a hand-over
        const lk = pk + ':' + ax.id, prev = this.levers[lk];
        if (prev === undefined) { this.levers[lk] = u; continue; }
        if (Math.abs(u - prev) > 0.015) { this.levers[lk] = u; o.lever = u; }
      }
      for (const b of PAD_BUTTONS) if (this.pressed(pad, m.buttons[b.id])) held[b.id] = true;
    }
    // buttons: holds every tick, the rest on the press (a long press once it has been held long enough)
    const t = performance.now();
    for (const b of PAD_BUTTONS) {
      const on = !!held[b.id], was = !!this.prevBtn[b.id];
      if (on && !was) { this.downAt[b.id] = t; this.fired[b.id] = false; }
      if (!b.hold && on && !this.fired[b.id] && t - this.downAt[b.id] >= (b.longPress || 0)) {
        this.fired[b.id] = true;
        if (b.id === 'view') this.hooks.view?.(); else this.hooks.key?.(b.key);
      }
      if (b.longPress && on && !was) this.hooks.toast?.('按住 1 秒重新开始', 'info', 1100);
      this.prevBtn[b.id] = on;
    }
    o.hold = held;
    this._live();
    return o;
  }

  // ------------------------------------------------------------------ badge
  _buildBadge() {
    const el = this.badge = document.createElement('button');
    el.id = 'pad-badge';
    el.title = '手柄 / 摇杆设置';
    el.innerHTML = '<svg viewBox="0 0 24 24"><path d="M7 8h10a4 4 0 0 1 4 4.2l-.4 4.3a2.4 2.4 0 0 1-4.3 1.2L14.8 16H9.2l-1.5 1.7a2.4 2.4 0 0 1-4.3-1.2L3 12.2A4 4 0 0 1 7 8z"/><path d="M8 11v3M6.5 12.5h3"/><circle cx="16" cy="11.6" r=".6"/><circle cx="17.6" cy="13.2" r=".6"/></svg><span>手柄已连接</span>';
    el.addEventListener('click', () => this.open());
    // (a cell of the top strip, just left of the flight-sim key)
    const key = document.getElementById('btn-flightsim');
    if (key) key.before(el); else document.body.appendChild(el);
  }
  _badge() {
    const n = this.known.size;
    this.badge.classList.toggle('on', n > 0 && this.cfg.enabled);
    this.badge.querySelector('span').textContent = n > 1 ? `${n} 个手柄已连接` : '手柄已连接';
  }

  // ------------------------------------------------------------------ settings panel
  open() {
    if (!this.dlg) this._buildPanel();
    this.dlg.classList.add('on');
    this._panelDevices();
  }
  close() { this.dlg?.classList.remove('on'); this.capture = null; }
  get panelOpen() { return !!this.dlg?.classList.contains('on'); }

  _buildPanel() {
    const d = this.dlg = document.createElement('div');
    d.id = 'pad-dlg';
    d.innerHTML = `<div class="pad-box glass">
      <div class="pad-head"><h3>手柄 / 飞行摇杆</h3><button class="pad-x" title="关闭">✕</button></div>
      <div class="pad-row"><label><input type="checkbox" class="pad-en"> 使用手柄 / 摇杆（与键盘同时有效）</label></div>
      <div class="pad-row"><label>设备</label><select class="pad-dev"></select></div>
      <p class="pad-none">没有检测到手柄。插上后<b>按一下任意按钮</b>，浏览器才会报告它。</p>
      <div class="pad-row"><label>中心死区</label><input type="range" class="pad-dz" min="0" max="0.3" step="0.01"><output class="pad-dz-o"></output></div>
      <div class="pad-row" title="0 = 线性；越大，中心附近越细腻、满偏不变"><label>响应曲线</label><input type="range" class="pad-expo" min="0" max="0.9" step="0.05"><output class="pad-expo-o"></output></div>
      <h4>轴</h4><div class="pad-axes"></div>
      <h4>按钮</h4><div class="pad-btns"></div>
      <div class="pad-foot"><span class="pad-hint">点“分配”后移动要用的轴（油门 / 刹车往“加大”方向推）或按下按钮；Esc 取消。</span><button class="pad-reset">恢复此设备默认</button></div>
    </div>`;
    document.body.appendChild(d);
    const q = (s) => d.querySelector(s);
    q('.pad-x').addEventListener('click', () => this.close());
    d.addEventListener('pointerdown', (e) => { if (e.target === d) this.close(); });
    addEventListener('keydown', (e) => {
      if (!this.panelOpen || e.code !== 'Escape') return;
      e.stopImmediatePropagation();
      if (this.capture) { this.capture = null; this._panelRows(); } else this.close();
    }, true);
    const en = q('.pad-en');
    en.checked = this.cfg.enabled;
    en.addEventListener('change', () => { this.cfg.enabled = en.checked; this.save(); this._badge(); });
    const bindR = (cls, key, fmt) => {
      const el = q(cls), out = q(cls + '-o');
      el.value = this.cfg[key]; out.textContent = fmt(this.cfg[key]);
      el.addEventListener('input', () => { this.cfg[key] = +el.value; out.textContent = fmt(+el.value); this.save(); });
    };
    bindR('.pad-dz', 'dz', (v) => `${Math.round(v * 100)}%`);
    bindR('.pad-expo', 'expo', (v) => v.toFixed(2));
    q('.pad-dev').addEventListener('change', () => this._panelRows());
    q('.pad-reset').addEventListener('click', () => { const p = this._selPad(); if (p) { this.resetMap(p); this._panelRows(); } });
  }
  _selPad() {
    if (!this.dlg) return null;
    const k = this.dlg.querySelector('.pad-dev').value;
    return this.pads().find((p) => padKey(p) === k) || null;
  }
  _panelDevices() {
    if (!this.dlg) return;
    const sel = this.dlg.querySelector('.pad-dev'), pads = this.pads(), cur = sel.value;
    sel.innerHTML = pads.map((p) => `<option value="${padKey(p).replace(/"/g, '&quot;')}">${padName(p).replace(/</g, '&lt;')}${p.mapping === 'standard' ? '（标准手柄）' : '（摇杆 / 其他）'}</option>`).join('');
    if (pads.some((p) => padKey(p) === cur)) sel.value = cur;
    this.dlg.querySelector('.pad-none').style.display = pads.length ? 'none' : '';
    this._panelRows();
  }
  _srcText(src) {
    if (!src) return '未分配';
    if (src.b !== undefined) return `按钮 ${src.b}${src.inv ? ' 反向' : ''}`;
    return `轴 ${src.a}${src.dir ? (src.dir > 0 ? ' +' : ' −') : ''}${src.inv ? ' 反向' : ''}`;
  }
  _panelRows() {
    if (!this.dlg) return;
    const pad = this._selPad(), m = pad ? this.mapFor(pad) : null, cap = this.capture;
    const row = (kind, f) => {
      const src = m?.[kind]?.[f.id];
      const waiting = cap && cap.kind === kind && cap.id === f.id;
      return `<div class="pad-map" data-kind="${kind}" data-id="${f.id}"${f.note ? ` title="${f.note}"` : ''}>
        <label>${f.name}</label>${kind === 'axes' ? '<div class="pad-live"><i></i></div>' : '<i class="pad-dot"></i>'}
        <em>${waiting ? '等待输入…' : this._srcText(src)}</em>
        ${kind === 'axes' ? `<button data-act="inv" class="${src?.inv ? 'on' : ''}" title="反向">反</button>` : ''}
        <button data-act="set" class="${waiting ? 'on' : ''}">分配</button><button data-act="clr" title="清除">✕</button></div>`;
    };
    this.dlg.querySelector('.pad-axes').innerHTML = PAD_AXES.map((f) => row('axes', f)).join('');
    this.dlg.querySelector('.pad-btns').innerHTML = PAD_BUTTONS.map((f) => row('buttons', f)).join('');
    this.dlg.querySelectorAll('.pad-map button').forEach((b) => b.addEventListener('click', () => {
      const r = b.closest('.pad-map'), kind = r.dataset.kind, id = r.dataset.id, p = this._selPad();
      if (!p) return;
      const mm = this.mapFor(p);
      if (b.dataset.act === 'set') {
        // baseline of every input: the next one that moves well away from it is taken
        this.capture = { kind, id, key: padKey(p), base: { a: p.axes.map((_, i) => axisVal(p, i)), b: p.buttons.map((x) => x.value || (x.pressed ? 1 : 0)) } };
      } else if (b.dataset.act === 'clr') { delete mm[kind][id]; this.capture = null; this.save(); }
      else if (b.dataset.act === 'inv' && mm[kind][id]) { mm[kind][id].inv = !mm[kind][id].inv; this.save(); }
      this._panelRows();
    }));
  }
  _capture(pads) {
    const c = this.capture, pad = pads.find((p) => padKey(p) === c.key);
    if (!pad) return;
    let src = null;
    pad.buttons.forEach((x, i) => { const v = x.value || (x.pressed ? 1 : 0); if (!src && v - (c.base.b[i] || 0) > 0.5) src = { b: i }; });
    if (!src) {
      let best = 0.5;
      pad.axes.forEach((_, i) => {
        const d = axisVal(pad, i) - (c.base.a[i] || 0);
        if (Math.abs(d) > best) { best = Math.abs(d); src = { a: i, d }; }
      });
      if (src) {
        const d = src.d; delete src.d;
        // an axis for a button: the half it was pushed into.  For an axis: as moved, pushed forward / right = +
        if (c.kind === 'buttons') src.dir = d > 0 ? 1 : -1;
        else if (c.id === 'lever' || c.id === 'brakes') src.inv = d < 0;            // moved towards "more"
      }
    }
    if (!src) return;
    this.mapFor(pad)[c.kind][c.id] = src;
    this.capture = null;
    // a control used for the new function no longer acts as what it did before (one control, one function)
    this.prevBtn = {}; this.save(); this._panelRows();
  }
  /** live bars / dots of the panel while it is open */
  _live() {
    if (!this.panelOpen) return;
    const pad = this._selPad(); if (!pad) return;
    const m = this.mapFor(pad);
    this.dlg.querySelectorAll('.pad-map').forEach((r) => {
      const src = m[r.dataset.kind]?.[r.dataset.id];
      if (r.dataset.kind === 'buttons') { r.querySelector('.pad-dot').classList.toggle('on', this.pressed(pad, src)); return; }
      let v = this.raw(pad, src); const i = r.querySelector('.pad-live i');
      if (v === null) { i.style.cssText = 'left:50%;width:0'; return; }
      if (src.inv) v = src.b !== undefined ? 1 - v : -v;
      const f = PAD_AXES.find((x) => x.id === r.dataset.id);
      if (f.center) { const s = this.shape(v); i.style.cssText = `left:${50 + Math.min(0, s) * 50}%;width:${Math.abs(s) * 50}%`; }
      else { const u = src.b !== undefined ? v : (v + 1) / 2; i.style.cssText = `left:0;width:${Math.max(0, Math.min(1, u)) * 100}%`; }
    });
  }
}
