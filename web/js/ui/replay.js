// Flight replay: the bar that drives the simulator link's replay clock (core/net.js keeps the recording and
// returns it from sample() while a replay runs, so the vehicle, the cameras, the instruments and the sound all
// show the recorded flight).  Play / pause, seek, speed, a jump to the touchdown; every camera is available.
//
// The simulator is paused for the length of the replay and resumed afterwards if it was running.

const SPEEDS = [0.25, 0.5, 1, 2, 4];
const clock = (s) => `${Math.floor(s / 60)}:${String(Math.floor(s % 60)).padStart(2, '0')}`;

export class Replay {
  /** hooks: toast(text, level, ms); onEnd() - the replay was left (not called when a new flight ended it);
   *  cam() / setCam(name) - the camera, to put back the one the replay was started in */
  constructor({ link, hooks = {} }) {
    this.link = link;
    this.hooks = hooks;
    this.mark = null;                // flight time of the touchdown: the bar counts from it
    this.lead = 20;                  // seconds before the mark a replay starts at
    this._wasPaused = false;
    this._drag = false;
    this._build();
    link.onReplay = (r) => this._onLink(r);
  }

  get active() { return !!this.link.replay; }

  _build() {
    const el = this.el = document.createElement('div');
    el.id = 'replay-bar';
    el.className = 'glass';
    el.innerHTML = `<b class="rp-tag">回放</b>
      <button data-r="play" title="空格：播放 / 暂停"></button>
      <button data-r="back" title="←：后退 5 秒（Shift 1 秒）">−5 s</button>
      <button data-r="fwd" title="→：前进 5 秒（Shift 1 秒）">+5 s</button>
      <input type="range" class="rp-seek" step="0.05">
      <span class="rp-time"></span>
      <div class="rp-speed">${SPEEDS.map((v) => `<button data-v="${v}">${v}×</button>`).join('')}</div>
      <button data-r="mark" title="跳到接地前 12 秒">接地</button>
      <button data-r="exit" class="accent" title="Esc">结束回放</button>`;
    document.body.appendChild(el);
    this.seek = el.querySelector('.rp-seek');
    this.timeEl = el.querySelector('.rp-time');
    this.playBtn = el.querySelector('[data-r="play"]');
    this.markBtn = el.querySelector('[data-r="mark"]');
    el.addEventListener('click', (e) => {
      const b = e.target.closest('button'); if (!b || !this.active) return;
      if (b.dataset.v) this.link.replay.speed = +b.dataset.v;
      else if (b.dataset.r === 'play') this.toggle();
      else if (b.dataset.r === 'back') this.step(-5);
      else if (b.dataset.r === 'fwd') this.step(5);
      else if (b.dataset.r === 'mark') this.jump(this.mark - 12);
      else if (b.dataset.r === 'exit') this.close();
      b.blur();
    });
    this.seek.addEventListener('input', () => { if (this.active) this.link.replay.t = +this.seek.value; });
    this.seek.addEventListener('pointerdown', () => { this._drag = true; });
    addEventListener('pointerup', () => { this._drag = false; this.seek.blur(); });
  }

  /** mark: flight time of the touchdown (null: none, start `lead` seconds before the end of the recording) */
  open({ mark = null, lead = 20 } = {}) {
    const span = this.link.recSpan;
    if (!span) { this.hooks.toast?.('这次飞行没有可回放的记录', 'warn'); return false; }
    this.mark = mark !== null && mark > span[0] && mark <= span[1] ? mark : null;
    this.lead = lead;
    this._wasPaused = !!this.link.latest?.paused;
    this._cam = this.hooks.cam?.();
    this.link.send({ type: 'sim', action: 'pause' });
    return this.link.startReplay(this._start());
  }
  close() { this.link.stopReplay(); }
  _start() { const span = this.link.recSpan; return Math.max(span[0], (this.mark ?? span[1]) - this.lead); }

  _onLink(r) {
    document.body.classList.toggle('replay', !!r);
    if (r) {
      this.markBtn.style.display = this.mark === null ? 'none' : '';
      this.update();
      return;
    }
    // left by the player: the simulator goes on if it was running.  A replay ended by a new flight (the link
    // drops it with the recording) leaves the simulator to that flight
    const byPlayer = !!this.link.recSpan;
    if (this._cam && this.hooks.cam?.() !== this._cam) this.hooks.setCam?.(this._cam);
    if (byPlayer && !this._wasPaused) this.link.send({ type: 'sim', action: 'resume' });
    if (byPlayer) this.hooks.onEnd?.();
  }

  toggle() {
    const r = this.link.replay, span = this.link.recSpan;
    if (!r.playing && r.t >= span[1] - 0.05) r.t = this._start();      // at the end: once more from the start
    r.playing = !r.playing;
  }
  step(dt) { this.jump(this.link.replay.t + dt); }
  jump(t) { const span = this.link.recSpan; this.link.replay.t = Math.min(span[1], Math.max(span[0], t)); }

  /** keyboard while a replay runs; true when the key was used (the flight keys are swallowed) */
  onKey(e) {
    if (!this.active) return false;
    // cameras, hide the interface, the data panels, the key list, fly again: as in the flight
    if (/^Digit[1-7]$/.test(e.code) || ['KeyH', 'KeyR', 'Tab', 'F1'].includes(e.code)) return false;
    if (e.code === 'Space' || e.code === 'KeyP') { if (!e.repeat) this.toggle(); }
    else if (e.code === 'ArrowLeft') this.step(e.shiftKey ? -1 : -5);
    else if (e.code === 'ArrowRight') this.step(e.shiftKey ? 1 : 5);
    else if (e.code === 'Escape') this.close();
    e.preventDefault?.();
    return true;
  }

  /** per frame: the bar follows the replay clock */
  update() {
    const r = this.link.replay, span = this.link.recSpan;
    if (!r || !span) return;
    const [t0, t1] = span;
    if (+this.seek.min !== t0 || +this.seek.max !== t1) {
      this.seek.min = t0; this.seek.max = t1;
      // the touchdown on the seek bar
      this.seek.style.setProperty('--mark', this.mark === null ? '-10%' : `${((this.mark - t0) / (t1 - t0) * 100).toFixed(2)}%`);
    }
    if (!this._drag) this.seek.value = r.t;
    const d = this.mark === null ? null : r.t - this.mark;
    const text = `${d === null ? '' : `T${d < 0 ? '−' : '+'}${Math.abs(d).toFixed(1)} s · `}${clock(r.t - t0)} / ${clock(t1 - t0)}`;
    if (this.timeEl.textContent !== text) this.timeEl.textContent = text;
    const icon = r.playing ? '❚❚' : '▶';
    if (this.playBtn.textContent !== icon) this.playBtn.textContent = icon;
    this.el.querySelectorAll('.rp-speed button').forEach((b) => b.classList.toggle('on', +b.dataset.v === r.speed));
  }
}
