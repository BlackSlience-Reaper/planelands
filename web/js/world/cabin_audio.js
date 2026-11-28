// Vehicle sounds besides the airflow (WebAudio, everything synthesised, no recordings): the flight deck's
// ambience, the APUs, the landing gear, touchdown, tyres and brakes on the runway, the drag chute, and radio calls
// at the milestones of the approach.
//
// Runs on the storm / airflow audio context and its master bus (audio.js StormAudio: created on the first user
// gesture, switched off by the page's sound switch, scaled by the volume slider), so muting there silences this
// too.  The airflow / wind noise itself (dynamic pressure, Mach, the gear and speedbrake) is aero_audio.js.
//
// Levels are relative to the airflow sound: on final in the flight deck the airflow plays around -30 dBFS, the
// ambience sits ~10 dB under it, a firm touchdown peaks ~10 dB over it.
//
// Sources, all from the simulator's state per frame:
//   flight deck   avionics fans / air-conditioning (band-limited noise), the 400 Hz power hum; only in the cockpit view
//   APU           hydrazine turbine whine per running unit (sys.apu[i].on, not dead), spooling up / down
//   gear          uplock release clunk when the gear starts moving, the downlock thump when it reaches full travel
//   touchdown     main / nose gear: thud scaled by the sink rate at contact, tyre chirp scaled by the spin-up skid
//   rollout       tyre rumble with the runway's slab joints (ground speed), carbon brake groan / squeal (brakes)
//   drag chute    mortar crack, canopy inflation, flutter while it pulls; jettison click
//   radio         Web Speech utterances with mic-key squelch bursts around them: HAC, prefinal, on final, preflare,
//                 gear down, down and locked, touchdown, chute, wheels stop (and the ground's answer)

const clamp = (v, a, b) => Math.max(a, Math.min(b, v));

/** the Shuttle's real approach calls; who: 'crew' (commander / pilot) or 'ground' (CAPCOM / mission control) */
const CALLS = {
  hac: [['crew', 'On the HAC.']],
  prefinal: [['crew', 'Prefinal.']],
  final: [['ground', 'On final, on the outer glide slope.']],
  preflare: [['crew', 'Preflare.']],
  gear: [['crew', 'Gear down.']],
  locked: [['crew', 'Down and locked.']],
  main: [['ground', 'Main gear touchdown.']],
  nose: [['ground', 'Nose gear touchdown.']],
  chute: [['crew', 'Drag chute.']],
  stop: [['crew', 'Houston, wheels stop.'], ['ground', 'Roger, wheels stop. Welcome home.']],
};

export class CabinAudio {
  constructor() {
    this.ctx = null;
    this.n = null;
    this.radio = localStorage.getItem('pl.radio') !== '0';
    this.volume = 1;
    this.on = () => { const s = document.querySelector('#sound'); return !s || s.checked; };
    this.reset();
  }

  /** start on the shared context (StormAudio, after the user gesture), into its master bus */
  attach(ctx, dest) {
    if (this.ctx) return;
    this.ctx = ctx;
    const c = ctx, n = this.n = {};
    n.out = c.createGain(); n.out.connect(dest);
    // exterior sounds reach the flight deck through the hull: low-passed, quieter; the cockpit-only bus is direct
    n.ext = c.createGain();
    n.hull = c.createBiquadFilter(); n.hull.type = 'lowpass'; n.hull.Q.value = 0.5; n.hull.frequency.value = 20000;
    n.ext.connect(n.hull).connect(n.out);
    n.cab = c.createGain(); n.cab.gain.value = 0; n.cab.connect(n.out);
    const white = this._noise(3, 'white'), brown = this._noise(4, 'brown'), pink = this._noise(4, 'pink');
    this.buf = { white, brown, pink };
    const loop = (buf, rate = 1) => { const s = c.createBufferSource(); s.buffer = buf; s.loop = true; s.playbackRate.value = rate; s.start(); return s; };
    const filt = (type, f, q = 0.7) => { const b = c.createBiquadFilter(); b.type = type; b.frequency.value = f; b.Q.value = q; return b; };
    const gain = (v = 0) => { const g = c.createGain(); g.gain.value = v; return g; };

    // ---- flight deck ambience: fan / air-conditioning roar (broad, mid-heavy) + fan blade tone + 400 Hz power hum
    n.fanG = gain(0);
    loop(pink).connect(filt('bandpass', 700, 0.4)).connect(n.fanG).connect(n.cab);
    loop(white).connect(filt('highpass', 2500, 0.5)).connect(filt('lowpass', 7000)).connect(gain(0.18)).connect(n.fanG);
    const blade = c.createOscillator(); blade.type = 'triangle'; blade.frequency.value = 1180; blade.start();
    blade.connect(gain(0.05)).connect(n.fanG);
    n.humG = gain(0);
    for (const [f, a] of [[400, 1], [800, 0.35], [1200, 0.12]]) {
      const o = c.createOscillator(); o.frequency.value = f; o.start(); o.connect(gain(a)).connect(n.humG);
    }
    n.humG.connect(n.cab);

    // ---- APUs: turbine whine (fundamental + a gear mesh harmonic) with a little rasp, one voice per unit
    n.apu = [0, 1, 2].map((i) => {
      const g = gain(0), o1 = c.createOscillator(), o2 = c.createOscillator();
      o1.type = 'sawtooth'; o2.type = 'sine';
      o1.frequency.value = 60; o2.frequency.value = 60;
      const bp = filt('bandpass', 1400 + i * 90, 1.2);
      o1.connect(bp).connect(gain(0.6)).connect(g);
      o2.connect(gain(0.5)).connect(g);
      o1.start(); o2.start();
      g.connect(n.ext);
      return { g, o1, o2, spool: 0 };
    });

    // ---- tyres on the runway: rumble (brown noise, low-passed by speed) amplitude-modulated by the slab joints
    n.rumF = filt('lowpass', 120, 0.8);
    n.rumG = gain(0);
    n.rumAM = gain(1);
    n.joint = c.createOscillator(); n.joint.type = 'square'; n.joint.frequency.value = 1; n.joint.start();
    n.jointDepth = gain(0);
    n.joint.connect(filt('lowpass', 40)).connect(n.jointDepth).connect(n.rumAM.gain);
    loop(brown).connect(n.rumF).connect(n.rumAM).connect(n.rumG).connect(n.ext);
    // tyre hiss (tread on grooved concrete), rises with speed
    n.hissG = gain(0);
    loop(white, 0.9).connect(filt('bandpass', 1800, 0.6)).connect(n.hissG).connect(n.ext);

    // ---- carbon brakes: a resonant groan (two bands) and a squeal that comes in at low speed
    n.brkG = gain(0);
    loop(pink, 1.1).connect(filt('bandpass', 330, 6)).connect(gain(1.0)).connect(n.brkG);
    loop(pink, 0.95).connect(filt('bandpass', 610, 8)).connect(gain(0.6)).connect(n.brkG);
    n.brkG.connect(n.ext);
    n.sqG = gain(0);
    n.sq = c.createOscillator(); n.sq.type = 'sine'; n.sq.frequency.value = 2300; n.sq.start();
    const sqLfo = c.createOscillator(); sqLfo.frequency.value = 5.3; sqLfo.start();
    sqLfo.connect(gain(35)).connect(n.sq.frequency);
    n.sq.connect(n.sqG).connect(n.ext);

    // ---- drag chute flutter while it pulls (noise, amplitude-modulated at the canopy's breathing rate)
    n.flutG = gain(0);
    n.flutAM = gain(1);
    const flutLfo = c.createOscillator(); flutLfo.frequency.value = 7; flutLfo.start();
    n.flutLfo = flutLfo;
    flutLfo.connect(gain(0.6)).connect(n.flutAM.gain);
    loop(brown, 1.6).connect(filt('lowpass', 500, 0.7)).connect(n.flutAM).connect(n.flutG).connect(n.ext);

  }

  /** the page's volume (0..1): the master bus applies it to the sounds; kept here for the speech engine, which
   *  plays outside WebAudio */
  setVolume(v) { this.volume = v; }
  setRadio(on) { this.radio = !!on; localStorage.setItem('pl.radio', on ? '1' : '0'); if (!on) this._hush(); }
  hush() { this._hush(); }

  reset() {
    this.ep = null; this.prev = null; this.said = new Set(); this.vsPrev = 0; this.queue = [];
    this.stopT = 0;
  }

  _noise(seconds, kind) {
    const c = this.ctx, n = Math.floor(c.sampleRate * seconds), buf = c.createBuffer(1, n, c.sampleRate), d = buf.getChannelData(0);
    let b = 0, p0 = 0, p1 = 0, p2 = 0;
    for (let i = 0; i < n; i++) {
      const w = Math.random() * 2 - 1;
      if (kind === 'brown') { b = 0.98 * b + 0.02 * w; d[i] = b * 5; }
      else if (kind === 'pink') {            // Paul Kellet's economy filter
        p0 = 0.99765 * p0 + w * 0.099; p1 = 0.963 * p1 + w * 0.2965; p2 = 0.57 * p2 + w * 1.0526;
        d[i] = (p0 + p1 + p2 + w * 0.1848) * 0.2;
      } else d[i] = w;
    }
    // loop seam: cross-fade the last 50 ms into the start
    const m = Math.floor(c.sampleRate * 0.05);
    for (let i = 0; i < m; i++) { const k = i / m; d[n - m + i] = d[n - m + i] * (1 - k) + d[i] * k; }
    return buf;
  }

  // ------------------------------------------------------------------ one-shots
  /** low thud: a falling sine under low-passed noise; a = peak gain, f0 / f1 the pitch sweep, dur seconds */
  _thud(a, f0 = 95, f1 = 32, dur = 0.4, bus = this.n.ext, when = 0) {
    const c = this.ctx, t = c.currentTime + 0.005 + when;
    const o = c.createOscillator(), g = c.createGain();
    o.frequency.setValueAtTime(f0, t); o.frequency.exponentialRampToValueAtTime(f1, t + dur);
    g.gain.setValueAtTime(0, t); g.gain.linearRampToValueAtTime(a, t + 0.004); g.gain.exponentialRampToValueAtTime(0.0005, t + dur);
    o.connect(g).connect(bus); o.start(t); o.stop(t + dur + 0.05);
    o.onended = () => { o.disconnect(); g.disconnect(); };
    this._burst(a * 0.6, 'lowpass', 700, dur * 0.4, bus, when);
  }
  /** noise burst through one filter with an exponential decay */
  _burst(a, type, f, dur, bus = this.n.ext, when = 0, q = 0.7, buf = this.buf.white) {
    const c = this.ctx, t = c.currentTime + 0.005 + when;
    const s = c.createBufferSource(), fl = c.createBiquadFilter(), g = c.createGain();
    s.buffer = buf; s.loop = true; fl.type = type; fl.frequency.value = f; fl.Q.value = q;
    g.gain.setValueAtTime(0, t); g.gain.linearRampToValueAtTime(a, t + 0.003); g.gain.exponentialRampToValueAtTime(0.0005, t + dur);
    s.connect(fl).connect(g).connect(bus);
    s.start(t, Math.random() * 2); s.stop(t + dur + 0.05);
    s.onended = () => { s.disconnect(); fl.disconnect(); g.disconnect(); };
  }
  /** swell: noise rising and falling (canopy inflation) */
  _swell(a, f, up, down, bus = this.n.ext) {
    const c = this.ctx, t = c.currentTime + 0.01;
    const s = c.createBufferSource(), fl = c.createBiquadFilter(), g = c.createGain();
    s.buffer = this.buf.brown; s.loop = true; fl.type = 'lowpass'; fl.frequency.setValueAtTime(f * 0.4, t); fl.frequency.linearRampToValueAtTime(f, t + up);
    g.gain.setValueAtTime(0, t); g.gain.linearRampToValueAtTime(a, t + up); g.gain.exponentialRampToValueAtTime(0.0005, t + up + down);
    s.connect(fl).connect(g).connect(bus); s.start(t); s.stop(t + up + down + 0.05);
    s.onended = () => { s.disconnect(); fl.disconnect(); g.disconnect(); };
  }

  // ------------------------------------------------------------------ radio
  /** mic key: a click and a short burst of band-limited static (the squelch tail on release) */
  _squelch(open) {
    if (!this.n) return;
    this._burst(open ? 0.05 : 0.07, 'bandpass', 2200, open ? 0.06 : 0.16, this.n.out, 0, 0.9);
    this._burst(0.04, 'highpass', 4000, 0.012, this.n.out);
  }
  _hush() { this.queue = []; try { if (this._speaking) window.speechSynthesis?.cancel(); } catch { /* */ } this._speaking = false; }
  call(id) {
    if (this.said.has(id)) return;
    this.said.add(id);
    if (!this.radio || !this.on() || this.volume <= 0 || !window.speechSynthesis) return;
    for (const [who, text] of CALLS[id] || []) this.queue.push({ who, text, id });
    this._pump();
  }
  _pump() {
    if (this._speaking || !this.queue.length) return;
    const { who, text } = this.queue.shift();
    let u;
    try {
      u = new SpeechSynthesisUtterance(text);
      u.lang = 'en-US';
      // two voices on the loop: the crew a little lower and quicker, the ground steadier
      u.rate = who === 'crew' ? 1.12 : 1.0; u.pitch = who === 'crew' ? 0.85 : 1.1;
      u.volume = clamp(this.volume, 0, 1);
      const vs = speechSynthesis.getVoices().filter((v) => /^en[-_]US/i.test(v.lang));
      if (vs.length > 1) u.voice = vs[who === 'crew' ? 0 : 1];
    } catch { return; }
    this._speaking = true;
    this._squelch(true);
    const done = () => { if (!this._speaking) return; this._speaking = false; this._squelch(false); setTimeout(() => this._pump(), 350); };
    u.onend = done; u.onerror = done;
    // a speech engine that never reports the end (none installed) must not block the queue
    setTimeout(done, 1200 + 90 * text.length);
    try { speechSynthesis.speak(u); } catch { done(); }
  }

  // ------------------------------------------------------------------ per frame
  /**
   * st: interpolated simulator state (null: silence); dt: simulated seconds this frame; cabin: listener in the
   * flight deck; dist: camera to the vehicle (m), for the outside views; paused
   */
  update({ st, dt = 0, cabin = false, dist = 30, paused = false }) {
    const c = this.ctx, n = this.n;
    if (!c || !n || c.state !== 'running') return;
    const t = c.currentTime;
    const live = !!st && !paused && this.on();
    if (st && st._ep !== this.ep) { this.reset(); this.ep = st._ep; this._hush(); }
    // listener: in the flight deck the outside is heard through the hull; outside, by distance (inverse law from 25 m)
    const near = cabin ? 0.75 : clamp(25 / Math.max(dist, 1), 0, 1);
    n.hull.frequency.setTargetAtTime(cabin ? 1600 : 18000, t, 0.05);
    n.ext.gain.setTargetAtTime(live ? near : 0, t, 0.08);
    n.cab.gain.setTargetAtTime(live && cabin ? 1 : 0, t, 0.25);
    if (!st) return;
    const a = st.air || {}, g = st.gear || {}, wow = g.wow || [false, false, false];
    const gs = Math.hypot(st.vel?.[0] || 0, st.vel?.[1] || 0);
    const onGnd = wow.some(Boolean);
    const p = this.prev;

    // ---- flight deck ambience (always on while powered; a little more fan noise with the APUs running)
    const apus = (st.sys?.apu || [{ on: true }, { on: true }, { on: true }]).map((u) => !!u.on && !u.dead && !u.failed);
    n.fanG.gain.setTargetAtTime(0.012, t, 0.5);
    n.humG.gain.setTargetAtTime(0.0035, t, 0.5);

    // ---- APUs: spool (0..1) follows on / off over ~6 s up, ~12 s down; pitch and level follow the spool
    apus.forEach((on, i) => {
      const u = n.apu[i];
      // a flight starts with its APUs already at speed (or off): no spool-up heard at the start
      if (!p) u.spool = on ? 1 : 0;
      u.spool = clamp(u.spool + (on ? dt / 6 : -dt / 12), 0, 1);
      const f = 70 + 520 * u.spool + i * 7;
      u.o1.frequency.setTargetAtTime(f, t, 0.2);
      u.o2.frequency.setTargetAtTime(f * 2.02, t, 0.2);
      u.g.gain.setTargetAtTime(0.012 * u.spool * u.spool, t, 0.3);
    });

    // ---- gear: release clunk as it starts to move, the downlock thump at full travel
    const pos = g.pos ?? 0;
    if (p) {
      if (pos > 0.005 && p.pos <= 0.005 && g.down_cmd) { this._thud(0.22, 140, 45, 0.25); this._burst(0.08, 'bandpass', 1500, 0.12, n.ext, 0, 2); }
      if (pos >= 0.995 && p.pos < 0.995) { this._thud(0.4, 110, 38, 0.35); this._burst(0.12, 'bandpass', 900, 0.08, n.ext, 0.01, 3); }
      if (pos < 0.995 && p.pos >= 0.995) this._thud(0.15, 120, 50, 0.2);           // up (rare: a retraction)
    }

    // ---- touchdown: per gear, on first contact; strength from the sink rate just before it, chirp from the skid
    if (p) {
      const sink = Math.max(0, -(p.vs ?? 0));
      // events: the first main wheel down (the other one a moment later is part of it), the nose wheel down
      const ev = [];
      if ((wow[1] || wow[2]) && !(p.wow[1] || p.wow[2])) ev.push(wow[1] ? 1 : 2);
      if (wow[0] && !p.wow[0]) ev.push(0);
      for (const i of ev) {
        // the nose comes down at a small sink rate but still slams onto its strut: a floor for it
        const k = i === 0 ? clamp(0.45 + sink / 2, 0.45, 1.2) * 0.7 : clamp(sink / 2.5, 0.12, 1.6);
        this._thud(0.45 * k, i === 0 ? 120 : 85, 30, 0.5);
        const skid = clamp((p.gsAir ?? gs) / 100, 0, 1) * (p.spun?.[i] ? 0.2 : 1);
        if (skid > 0.05) { this._burst(0.12 * skid * Math.min(1, k + 0.3), 'bandpass', 1900, 0.28, n.ext, 0, 1.6); this._burst(0.05 * skid, 'bandpass', 3200, 0.18, n.ext, 0.02, 2); }
      }
    }

    // ---- rollout: rumble + hiss by ground speed, slab joints every ~6 m, brakes
    const roll = onGnd ? clamp(gs / 90, 0, 1) : 0;
    n.rumG.gain.setTargetAtTime(live ? 0.09 * Math.sqrt(roll) : 0, t, 0.06);
    n.rumF.frequency.setTargetAtTime(70 + 260 * roll, t, 0.1);
    n.joint.frequency.setTargetAtTime(clamp(gs / 6.1, 0.1, 30), t, 0.1);
    n.jointDepth.gain.setTargetAtTime(0.35 * roll, t, 0.1);
    n.hissG.gain.setTargetAtTime(live ? 0.02 * roll * roll : 0, t, 0.08);
    const brk = onGnd ? clamp(st.brakes || 0, 0, 1) : 0;
    const brkSpeed = clamp(gs / 25, 0, 1);
    n.brkG.gain.setTargetAtTime(live ? 0.05 * brk * brkSpeed : 0, t, 0.08);
    // the squeal of carbon brakes near the stop
    n.sqG.gain.setTargetAtTime(live && gs > 0.5 && gs < 14 ? 0.008 * brk * (1 - gs / 14) : 0, t, 0.1);

    // ---- drag chute: mortar + inflation on deploy, flutter while it pulls, a click when it lets go
    const ch = st.chute || 0;
    if (p) {
      if (ch > 0.005 && p.ch <= 0.005) { this._burst(0.35, 'highpass', 600, 0.06); this._thud(0.2, 160, 60, 0.15); this._swell(0.12, 700, 0.6, 0.9); }
      if (st.chute_jettisoned && !p.jett) this._burst(0.12, 'bandpass', 1200, 0.08, n.ext, 0, 3);
    }
    const pull = ch > 0.05 && !st.chute_jettisoned ? clamp(ch, 0, 1) * clamp(gs / 80, 0, 1) : 0;
    n.flutG.gain.setTargetAtTime(live ? 0.05 * pull : 0, t, 0.15);
    n.flutLfo.frequency.setTargetAtTime(5 + 6 * clamp(gs / 80, 0, 1), t, 0.3);

    // ---- radio calls at the milestones (once per flight each)
    if (live && p) {
      const ph = st.gnc?.phase, sub = st.gnc?.sub;
      const air = st.status === 'FLIGHT';
      if (air && ph === 'TAEM' && sub === 'HAC' && p.sub !== 'HAC') this.call('hac');
      if (air && ph === 'TAEM' && sub === 'PRF' && p.sub !== 'PRF') this.call('prefinal');
      if (air && ph === 'A/L' && p.ph !== 'A/L') this.call('final');
      if (air && sub === 'PREFLARE' && p.sub !== 'PREFLARE') this.call('preflare');
      if (g.down_cmd && !p.down && !onGnd) this.call('gear');
      if (pos >= 0.995 && p.pos < 0.995 && !onGnd) this.call('locked');
      if ((wow[1] || wow[2]) && !(p.wow[1] || p.wow[2])) this.call('main');
      if (wow[0] && !p.wow[0] && (wow[1] || wow[2])) this.call('nose');
      if (ch > 0.005 && p.ch <= 0.005) this.call('chute');
      if (st.status === 'STOPPED' && p.status !== 'STOPPED' && this.said.has('main')) this.call('stop');
    }
    if (!live && this.queue.length) this.queue = [];

    const spun = p?.spun ? p.spun.slice() : [false, false, false];
    for (let i = 0; i < 3; i++) if (wow[i]) spun[i] = true;
    this.prev = { pos, wow: wow.slice(), vs: a.vs ?? 0, gsAir: gs, ch, jett: !!st.chute_jettisoned, down: !!g.down_cmd,
      ph: st.gnc?.phase, sub: st.gnc?.sub, status: st.status, spun };
  }
}
