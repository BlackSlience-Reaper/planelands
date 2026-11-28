// Interactive flying lesson for the flight-simulator mode (ui/flightsim.js).
//
// A card at the top of the screen walks a first-time pilot through one "五边进近" flight (3000 m on the outer
// glide slope, ~70 s to touchdown). Two kinds of step:
//   brief      the simulation is paused, one thing is explained (with the part of the screen spotlit), Enter goes on
//   practice   the simulation runs and the step completes on a measured condition (cyan on amber, gear down ...)
// The ground does not wait for the lesson: steps tied to a height or an event (pull-up, gear, flare, touchdown,
// stop) take over when that moment comes, whatever the pilot was still practising, and every practice step can
// be skipped with Enter, so the lesson never stands between the pilot and the flight.
//
// The tutorial only reads the telemetry (st) and the key state (inp); the one thing it sends is sim pause /
// resume, and it always resumes what it paused.  A step can ask for a panel to be on screen while it is explained
// (show: a class on <body>); the lesson takes it away again unless the pilot had it open already.
const clamp = (v, a, b) => Math.max(a, Math.min(b, v));
const wrap180 = (a) => ((a + 180) % 360 + 360) % 360 - 180;
const SB_MAX = 98.6;                 // speedbrake full open (deg), as in flightsim.js
const FD_W = 344, FD_H = 118;        // design size of the flight-director canvas (#fs-fd), for spotlighting a part of it
const TOP = 104;                     // card top: clear of the top bar
const GRADE_TEXT = { S: '教科书式着陆', A: '漂亮的着陆', B: '合格', C: '勉强落地', D: '硬着陆', F: '坠毁' };

// ------------------------------------------------------------------------------------------ telemetry helpers
const k = (s) => `<kbd>${s}</kbd>`;
const AMB = (s) => `<span class="tut-amber">${s}</span>`;
const CYA = (s) => `<span class="tut-cyan">${s}</span>`;
const WHI = (s) => `<span class="tut-white">${s}</span>`;
const num = (v, d = 0) => (isFinite(v) ? v.toFixed(d) : '—');

const agl = (st) => { const v = st.air?.agl_gear; return isFinite(v) ? v : Infinity; };
const mainWow = (st) => !!(st.gear?.wow?.[1] || st.gear?.wow?.[2]);
const onGround = (st) => !!st.gear?.wow?.some(Boolean) || st.status === 'ROLLOUT' || st.status === 'STOPPED';
const airborne = (st) => st.status === 'FLIGHT' && !onGround(st);
const manual = (st) => st.mode === 'MANUAL';
// pilot's command minus the director (deg); NaN when either is missing, and NaN never counts as "off"
const dAlpha = (st) => (isFinite(st.cmd?.alpha) && isFinite(st.fd?.alpha) ? st.cmd.alpha - st.fd.alpha : NaN);
const dBank = (st) => (isFinite(st.cmd?.bank) && isFinite(st.fd?.bank) ? wrap180(st.cmd.bank - st.fd.bank) : NaN);
// actual speedbrake minus the director, as a fraction of full travel (+ = more open than asked)
const dSb = (st) => (isFinite(st.fd?.speedbrake) ? ((st.surf?.speedbrake ?? 0) - st.fd.speedbrake) / SB_MAX : NaN);
const chuteOut = (st) => (st.chute || 0) > 0.01 || !!st.chute_jettisoned;
const gsKt = (st) => (st.air?.gs ?? 0) * 1.94384;

/** accumulate the time a condition has held without a break; the card shows hold / need as a meter */
function held(s, ok, dt, need) { s.need = need; s.hold = ok ? (s.hold || 0) + dt : 0; return s.hold >= need; }

const AUTO_NOTE = `现在是自动驾驶在飞（面板上显示"自动驾驶"）— 按 ${k('M')} 接手，这一步才会计时`;

/** one line: which of the three director items the pilot is on, and the key that fixes the others */
function follow(st) {
  if (!manual(st)) return AUTO_NOTE;
  if (!st.fd) return '等待制导…';
  const a = dAlpha(st), b = dBank(st), s = dSb(st);
  const tag = (name, ok, fix) => (ok ? `<span class="tut-tag ok">${name} ✓</span>` : `<span class="tut-tag off">${name} ${fix}</span>`);
  return tag('迎角', !(Math.abs(a) > 1), a < 0 ? k('S') : k('W'))
    + tag('倾侧', !(Math.abs(b) > 4), b > 0 ? k('A') : k('D'))
    + tag('减速板', !(Math.abs(s) > 0.15), s < 0 ? k('X') : k('Z'));
}

/** keep-the-centreline advice on the runway: the director's steering if it has one, else the offset */
function steerKey(st) {
  const sd = st.fd?.steer, cross = st.rwy?.cross ?? 0;
  if (isFinite(sd) && Math.abs(sd) > 2) return sd < 0 ? 'Q' : 'E';
  return cross > 0 ? 'Q' : 'E';           // cross > 0 = right of the centreline (scoring convention)
}
function centreLine(st) {
  const c = st.rwy?.cross;
  if (!isFinite(c)) return '';
  const side = Math.abs(c) < 0.5 ? '在中线上' : `偏${c > 0 ? '右' : '左'} <b>${Math.abs(c).toFixed(1)}</b> m`;
  return `中线：${side}${Math.abs(c) > 3 ? `，按 ${k(steerKey(st))} 修正` : ''}`;
}

// spotlight targets; sub = part of the flight-director canvas in its design units
const SPOT = {
  fd: { sel: '#fs-fd' },
  alpha: { sel: '#fs-fd', sub: [0, 0, 82, FD_H] },
  bank: { sel: '#fs-fd', sub: [86, 0, 212, FD_H] },
  sb: { sel: '#fs-fd', sub: [220, 0, 268, FD_H] },
  read: { sel: '.fs-read' },
  cue: { sel: '#fs-cue' },
  chips: { sel: '.fs-chips' },
  sys: { sel: '#fs-sys' },
};

// ------------------------------------------------------------------------------------------ the lesson
// fields: id, kind ('brief' | 'practice' | 'end'), title, body(st, s, T), keys [[key, what]], spot,
//         live(st, s, T) status line (practice), done(st, inp, s, dt) completion (practice),
//         hint { after (s of sim time), text(st, s) }, at(st) = this step is due now (jumps forward to it),
//         skip(st) = nothing left to do here when the step comes up,
//         wait = a "fly until" step that the flight itself ends; Enter does not skip it (that would brief the
//                pull-up / gear / flare before their time), it only says what it waits for
const STEPS = [
  { id: 'welcome', kind: 'brief', title: '你要驾驶的是一架滑翔机',
    body: () => `<p>航天飞机轨道器重约 <b>100 吨</b>，返回时<b>没有发动机推力</b>，从高空一路无动力滑翔到跑道。它只有一次着陆机会，<b>不能复飞</b>。</p>
      <p>这次从"五边进近"开始：正对跑道、离地 3000 m、距跑道入口约 9.7 km，大约 70 秒后接地，再滑跑约 30 秒停下。</p>`,
    keys: [['Enter', '下一步'], ['Esc', '随时退出教程']] },

  { id: 'numbers', kind: 'brief', title: '先认识四个数字', spot: SPOT.read,
    body: (st) => `<p>面板上这四格是你最常看的：<b>空速</b> ${num(st.air?.keas)} kt、<b>离地高度</b> ${num(agl(st))} m（机轮离地）、<b>升降率</b> ${num(st.air?.vs)} m/s（负数 = 下降）、<b>距跑道</b>（到入口的 km）。</p>
      <p>下沉 50 m/s、下滑角 20° 看着吓人，但这是正常的（客机只有 3°）。快到地面时才会拉起减速。</p>`,
    keys: [['Enter', '下一步']] },

  { id: 'fd', kind: 'brief', title: '飞行指引：三种颜色', spot: SPOT.fd,
    body: () => `<p>这块仪表从左到右是<b>迎角</b>、<b>倾侧</b>、<b>减速板</b>和<b>操纵杆</b>。每一项都有三种颜色：</p>
      <p>${AMB('琥珀色')} = 制导希望你飞到的值；${CYA('青色')} = 你自己的指令；${WHI('白色')} = 飞机实际的状态。</p>
      <p><b>把青色对准琥珀色</b>，白色会自己跟上去，飞机就沿着规划好的航迹飞到跑道。这就是全部诀窍。</p>`,
    keys: [['Enter', '下一步']] },

  { id: 'stick', kind: 'brief', title: '杆是怎么工作的', spot: SPOT.fd,
    body: () => `<p>这是电传操纵：按住 ${k('S')}（带杆）迎角指令每秒加 5°，${k('W')}（推杆）每秒减 5°；${k('A')} / ${k('D')} 让倾侧指令每秒向左 / 向右变 15°。</p>
      <p><b>松开按键，飞机就保持当前姿态。</b>所以要点按、小幅修正，按一下等一下，不要一直按住。</p>`,
    keys: [['W / S', '推杆 / 带杆'], ['A / D', '向左 / 向右压杆'], ['Enter', '开始练习']] },

  { id: 'pitch', kind: 'practice', title: '练习：俯仰', spot: SPOT.alpha,
    body: () => `<p>看左边的迎角刻度：${CYA('青色短线')} 是你的迎角指令，${AMB('琥珀三角')} 是指引。先点一下 ${k('S')}，看青色线往上走；再用 ${k('W')} / ${k('S')} 把它放回琥珀三角上，误差 1° 以内保持 3 秒。</p>`,
    keys: [['S', '带杆（抬头）'], ['W', '推杆（低头）']],
    live: (st, s) => {
      if (!manual(st)) return AUTO_NOTE;
      const d = dAlpha(st);
      if (!isFinite(d)) return '等待制导…';
      if (!s.touched) return `先点一下 ${k('S')} 或 ${k('W')}，看青色线怎么动`;
      if (Math.abs(d) < 1) return `<span class="tut-ok">对准了（差 ${Math.abs(d).toFixed(1)}°），保持住</span>`;
      return d < 0 ? `青色比琥珀低 ${(-d).toFixed(1)}°：点 ${k('S')}` : `青色比琥珀高 ${d.toFixed(1)}°：点 ${k('W')}`;
    },
    done: (st, inp, s, dt) => {
      s.touched = s.touched || Math.abs(inp.pitch ?? 0) > 0.3;
      return held(s, manual(st) && s.touched && Math.abs(dAlpha(st)) < 1, dt, 3);
    },
    hint: { after: 15, text: () => `每次只按 0.2 秒左右，然后松开看青色线停在哪里。按 Enter 可以跳过这一步。` } },

  { id: 'roll1', kind: 'practice', title: '练习：滚转（1/2）', spot: SPOT.bank,
    body: () => `<p>看中间的倾侧仪：${WHI('白色飞机符号')} 是实际坡度，${CYA('青色短线')} 是倾侧指令，${AMB('琥珀三角')} 是指引。</p>
      <p>按住 ${k('D')} 大约半秒，把倾侧指令压到偏离指引 8° 以上（例如向右 10°），看飞机跟着倾斜。</p>`,
    keys: [['D', '向右压杆'], ['A', '向左压杆']],
    live: (st, s) => {
      if (!manual(st)) return AUTO_NOTE;
      const d = dBank(st);
      if (!isFinite(d)) return '等待制导…';
      return `青色偏离琥珀 <b>${Math.abs(d).toFixed(0)}°</b>（目标 ≥ 8°）· 实际坡度 ${num(Math.abs(st.air?.bank ?? 0))}°`;
    },
    done: (st, inp, s) => {
      s.touched = s.touched || Math.abs(inp.roll ?? 0) > 0.3;
      return manual(st) && s.touched && Math.abs(dBank(st)) >= 8;
    },
    hint: { after: 12, text: () => `按住 ${k('D')} 不放，数到"一"再松开。` } },

  { id: 'roll2', kind: 'practice', title: '练习：滚转（2/2）', spot: SPOT.bank,
    body: (st) => `<p>看到白色飞机符号跟着倾斜了吧——带坡度飞就是在转弯，下滑道上转久了会偏离跑道。</p>
      <p>现在用 ${k(dBank(st) < 0 ? 'D' : 'A')} 把青色短线放回琥珀三角上，误差 4° 以内保持 3 秒。</p>`,
    keys: [['A / D', '左 / 右压杆']],
    live: (st) => {
      if (!manual(st)) return AUTO_NOTE;
      const d = dBank(st);
      if (!isFinite(d)) return '等待制导…';
      if (Math.abs(d) < 4) return `<span class="tut-ok">对准了（差 ${Math.abs(d).toFixed(0)}°），保持住</span>`;
      return `青色偏${d > 0 ? '右' : '左'} ${Math.abs(d).toFixed(0)}°：点 ${k(d > 0 ? 'A' : 'D')}`;
    },
    done: (st, inp, s, dt) => held(s, manual(st) && Math.abs(dBank(st)) < 4, dt, 3),
    hint: { after: 12, text: () => `一下一下点按，快到琥珀三角时就松开。按 Enter 可以跳过。` } },

  { id: 'sb', kind: 'brief', title: '减速板：控制能量', spot: SPOT.sb,
    body: () => `<p>滑翔机没有油门：<b>速度和高度就是全部能量</b>。减速板是你唯一的"油门"——太快或太高就多开（${k('X')}），太慢就收（${k('Z')}）。这一段通常开 40–80%。</p>
      <p>右边这根柱子：${WHI('白色')} 是实际开度，${AMB('琥珀三角')} 是指引要的开度，${CYA('青色横线')} 是你的手柄。</p>`,
    keys: [['X', '开减速板'], ['Z', '收减速板'], ['Enter', '开始练习']] },

  { id: 'sbPr', kind: 'practice', title: '练习：减速板', spot: SPOT.sb,
    body: () => `<p>用 ${k('X')} / ${k('Z')} 把减速板开到琥珀三角的位置：实际开度和指引相差 15% 以内，保持 2 秒。减速板动得比较慢，按住后要等它跟上。</p>`,
    keys: [['X', '开'], ['Z', '收']],
    live: (st) => {
      const d = dSb(st);
      if (!isFinite(d)) return '等待制导…';
      const now = Math.round((st.surf?.speedbrake ?? 0) / SB_MAX * 100), want = Math.round(st.fd.speedbrake / SB_MAX * 100);
      const fix = Math.abs(d) < 0.15 ? '<span class="tut-ok">到位了，保持</span>' : d < 0 ? `再开一点 ${k('X')}` : `收一点 ${k('Z')}`;
      return `实际 <b>${now}%</b> · 指引 ${AMB(want + '%')} · ${fix}`;
    },
    done: (st, inp, s, dt) => held(s, Math.abs(dSb(st)) < 0.15, dt, 2),
    hint: { after: 10, text: () => `按住 ${k('X')} 时面板右侧的"减速板 %"会一直增加，到指引的数字附近就松开。` } },

  { id: 'glide', kind: 'practice', title: '沿外下滑道飞', spot: SPOT.cue,
    body: () => `<p>现在三项一起跟：迎角、倾侧、减速板都让青色贴住琥珀色。面板里这一行白字提示会直接告诉你该按哪个键。</p>
      <p>离地 800 m 时教程会暂停，讲接下来的拉起。</p>`,
    keys: [['W / S', '俯仰'], ['A / D', '滚转'], ['Z / X', '减速板']],
    live: (st) => {
      const h = agl(st), sink = -(st.air?.vs ?? 0);
      const eta = isFinite(h) && sink > 1 ? `，约 ${Math.max(0, Math.round((h - 800) / sink))} 秒到 800 m` : '';
      return `离地 <b>${num(h)}</b> m${eta}<br>${follow(st)}`;
    },
    done: () => false, wait: '离地 800 m 时会自动继续' },   // ends when the height brings the pull-up briefing

  { id: 'pullBrief', kind: 'brief', title: '马上要拉起了', spot: SPOT.alpha,
    at: (st) => airborne(st) && agl(st) < 800,
    body: (st) => `<p>现在离地 ${num(agl(st))} m。到约 <b>480 m</b> 时制导开始<b>拉起</b>：琥珀三角会往上走，你要跟着点 ${k('S')} 带杆，让青色一直贴着它。</p>
      <p>下沉率会从约 50 m/s 减到 5 m/s 左右，速度也开始往下掉。拉得太早太猛会把速度耗光；拉晚了会响 <b>SINK RATE / PULL UP</b> 告警。</p>`,
    keys: [['S', '带杆'], ['Enter', '继续飞']] },

  { id: 'pull', kind: 'practice', title: '拉起', spot: SPOT.alpha,
    body: (st) => (st.gnc?.sub === 'PREFLARE'
      ? `<p>拉起开始了：琥珀三角在往上走，点 ${k('S')} 让青色跟住它。看升降率的负数一点点变小。</p>`
      : `<p>继续跟指引，等离地约 480 m 时琥珀三角往上走，再跟着带杆。</p>`),
    keys: [['S', '带杆'], ['W', '推杆']],
    live: (st) => `离地 <b>${num(agl(st))}</b> m · 升降率 <b>${num(st.air?.vs)}</b> m/s · 空速 ${num(st.air?.keas)} kt<br>${follow(st)}`,
    done: () => false, wait: '指引要求放起落架时（约 90 m）会自动继续' },   // ends when the director calls for the gear

  { id: 'gearBrief', kind: 'brief', title: '放起落架', spot: SPOT.chips,
    at: (st) => airborne(st) && !!st.fd?.gear,
    skip: (st) => !!st.gear?.down_cmd || !airborne(st),
    body: (st) => `<p>离地约 ${num(agl(st))} m，指引要求放起落架（面板提示里闪烁"放起落架 G"）。</p>
      <p>按 ${k('G')}：起落架只能放、不能收，放早了阻力大、掉速度；低于 60 m 还没放会响 <b>TOO LOW · GEAR</b>。按 Enter 继续，然后马上按 G。</p>`,
    keys: [['G', '放起落架'], ['Enter', '继续飞']] },

  { id: 'gear', kind: 'practice', title: '按 G 放起落架', spot: SPOT.chips,
    skip: (st) => !!st.gear?.down_cmd || !airborne(st),
    body: () => `<p>按 ${k('G')}。面板上的"起落架"标签会变成"放下中"，几秒后变绿"已放"。</p>`,
    keys: [['G', '放起落架']],
    live: (st) => `离地 <b>${num(agl(st))}</b> m · 起落架 ${st.gear?.down_cmd ? '<span class="tut-ok">已指令放下</span>' : '<span class="tut-bad">收起</span>'}`,
    done: (st) => !!st.gear?.down_cmd,
    hint: { after: 2.5, text: () => `还没放！按 ${k('G')}，不然接地时没有轮子。` } },

  { id: 'flareBrief', kind: 'brief', title: '最后拉平', spot: SPOT.alpha,
    skip: (st) => !airborne(st) || agl(st) < 12,
    body: () => `<p>离地约 <b>25 m</b> 时琥珀三角会再往上走一次，这是<b>最后拉平</b>：轻轻点 ${k('S')} 跟上，让升降率在接地前降到 <b>−1 m/s 以内</b>。</p>
      <p>目标：约 200 kt、迎角 8–10° 时主轮先接地。别拉过头——俯仰超过 13° 会擦尾，拉太猛飞机会飘起来再重重落下。</p>`,
    keys: [['S', '轻轻带杆'], ['Enter', '继续飞']] },

  { id: 'flare', kind: 'practice', title: '拉平接地', spot: SPOT.alpha,
    at: (st) => airborne(st) && (st.gnc?.sub === 'FLARE' || agl(st) < 20),
    body: () => `<p>青色贴住琥珀，小幅点按 ${k('S')}。盯住<b>升降率</b>：接地前要在 −1 m/s 以内。</p>`,
    keys: [['S', '带杆'], ['W', '推杆']],
    live: (st) => {
      const vs = st.air?.vs;
      const vsTxt = isFinite(vs) ? `<span class="${vs > -1 ? 'tut-ok' : vs > -2.5 ? 'tut-warn' : 'tut-bad'}">${vs.toFixed(1)}</span>` : '—';
      return `离地 <b>${num(agl(st), 1)}</b> m · 升降率 <b>${vsTxt}</b> m/s · 空速 ${num(st.air?.keas)} kt · 迎角 ${num(st.air?.alpha, 1)}°<br>${follow(st)}`;
    },
    done: () => false, wait: '主轮接地时会自动继续' },   // ends at main-gear touchdown

  { id: 'tdBrief', kind: 'brief', title: '接地！现在是滑跑', spot: SPOT.chips,
    at: (st) => mainWow(st) || st.status === 'ROLLOUT',
    body: (st, s, T) => {
      const v = T._td.vs, sink = isFinite(v) ? Math.abs(v) : NaN;
      const how = !isFinite(sink) ? '' : sink <= 1 ? '（很轻，漂亮）' : sink <= 2 ? '（还行，目标 ≤ 1）' : '（偏重，目标 ≤ 1）';
      return `<p>主轮接地，接地下沉率约 <b>${num(sink, 1)}</b> m/s${how}，空速约 ${num(T._td.keas)} kt。</p>
        <p>接下来按顺序：① 松杆，让机头自己落下；② 前轮着地后按 ${k('C')} 放减速伞；③ 按住 ${k('B')} 刹车；④ 一直用 ${k('Q')} / ${k('E')} 保持在跑道中线上（前轮转向）。</p>`;
    },
    keys: [['C', '减速伞'], ['B', '刹车（按住）'], ['Q / E', '前轮转向'], ['Enter', '继续']] },

  { id: 'nose', kind: 'practice', title: '让机头落下', spot: SPOT.alpha,
    skip: (st) => !!st.gear?.wow?.[0],
    body: () => `<p>松开 ${k('W')} / ${k('S')}，机头会慢慢落下。别猛推杆，前轮砸下去会受损。</p>`,
    keys: [['W / S', '都松开']],
    live: (st) => `前轮 ${st.gear?.wow?.[0] ? '<span class="tut-ok">着地</span>' : '还在空中'} · 地速 ${num(gsKt(st))} kt`,
    done: (st) => !!st.gear?.wow?.[0],
    hint: { after: 6, text: () => `如果机头一直不落，点一下 ${k('W')}。` } },

  { id: 'chute', kind: 'practice', title: '放减速伞', spot: SPOT.chips,
    skip: (st) => chuteOut(st) || gsKt(st) < 60,
    body: () => `<p>按 ${k('C')} 放减速伞。面板上的"减速伞"标签变绿就是展开了，速度会掉得很快。</p>`,
    keys: [['C', '减速伞']],
    live: (st) => `减速伞 ${chuteOut(st) ? '<span class="tut-ok">展开</span>' : '未放'} · 地速 ${num(gsKt(st))} kt · ${centreLine(st)}`,
    done: (st) => chuteOut(st) || gsKt(st) < 50,  // too slow for the chute to matter: move on
    hint: { after: 4, text: () => `按一下 ${k('C')}。` } },

  { id: 'brakes', kind: 'practice', title: '刹车', spot: SPOT.chips,
    body: () => `<p>按住 ${k('B')} 刹车，一直按到停下。同时看中线偏差，用 ${k('Q')} / ${k('E')} 修正。</p>`,
    keys: [['B', '刹车（按住）'], ['Q / E', '前轮转向']],
    live: (st) => `刹车 ${(st.brakes || 0) > 0.05 ? '<span class="tut-ok">●</span>' : '未踩'} · 地速 ${num(gsKt(st))} kt · ${centreLine(st)}`,
    done: (st, inp, s, dt) => held(s, (st.brakes || 0) > 0.05, dt, 1.5),
    hint: { after: 5, text: () => `${k('B')} 要一直按住，不是点一下。` } },

  { id: 'stop', kind: 'practice', title: '刹停', spot: SPOT.cue,
    body: () => `<p>继续按住 ${k('B')}，用 ${k('Q')} / ${k('E')} 守住中线，直到停稳。</p>`,
    keys: [['B', '刹车（按住）'], ['Q / E', '前轮转向']],
    live: (st) => `地速 <b>${num(gsKt(st))}</b> kt · ${centreLine(st)}`,
    done: () => false, wait: '停稳后会自动继续' },   // ends when the wheels stop

  // the one panel the lesson's flight never needed: explained once the vehicle stands still
  { id: 'systems', kind: 'brief', title: '系统面板：三种互不相通的“油”', spot: SPOT.sys, show: 'fs-sys',
    at: (st) => st.status === 'STOPPED',
    body: () => `<p>左下角这块面板平时收着，飞行中按 ${k('T')} 打开。飞机上有三种“油”，谁也替不了谁：</p>
      <p><b>液压动力（APU）</b>：三台小涡轮各烧各的油，推动舵面、刹车和前轮转向。哪台的油烧完，那一套液压就停——剩两套舵面变慢，三套全停舵面就不动了。${k('8')} ${k('9')} ${k('0')} 关停或启动一台，用来省油。</p>
      <p><b>配重（剩余推进剂）</b>：前舱和左右后舱里剩下的姿控推进剂。它不能当燃料烧，只影响重量和重心（左边的小图：圆点在方框里就没问题）。偏了用 ${k('J')} / ${k('K')} 排掉，或用 ${k(',')} / ${k('.')} 在左右之间调平。</p>
      <p><b>发动机燃油</b>：只有“喷气转场”才有，是四台喷气发动机烧的油，烧完就只能滑翔。</p>
      <p>这次是标准配载，三样都不用管。在航线对话框的“燃油与配载”里选别的起始状态，才轮到它们出场。</p>`,
    keys: [['T', '系统面板'], ['Enter', '下一步']] },

  { id: 'end', kind: 'end', title: '教程完成',
    body: (st) => {
      const sc = st.landing?.score;
      const grade = sc ? `<div class="tut-grade g${sc.grade}"><b>${sc.grade}</b><span><strong>${GRADE_TEXT[sc.grade] || ''}</strong>${num(sc.total)} / 100 分</span></div>`
        : '<p class="tut-dim">成绩计算中…</p>';
      return `${grade}<p>你从 3000 m 一路手动飞到了停稳。弹出的成绩单里有每一项的得分。</p>
        <p>教程练的是轨道器原本的操纵（推拉杆改迎角指令），也就是<b>真实</b>难度。平时的<b>轻松 / 标准</b>难度更省心：推拉杆直接移动窗外的绿色圆圈（飞机正飞向哪里），松杆保持；把圆圈套进${AMB('琥珀色菱形')}就是照指引飞，失速、超速和撞地由系统拦着。雷达上的虚线圈是还滑得到的范围——跑道在圈里，路线随你选。</p>
        <p>接下来可以：点成绩单上的<b>换航线</b>（飞行中按 ${k('Esc')}，菜单里也有）——出发地选"短五边"专练拉平接地；选奥兰多、代托纳海滩这些真实地点，要先飞到航向对准锥、绕锥对正跑道；"随机高空"全程自己管理能量；换个<b>环境</b>（强侧风、低云、夜航、雷暴）；飞行中按 ${k('2')} 切到驾驶舱视角，${k('1')} 回到机外。</p>`;
    },
    keys: [['R', '再飞一次'], ['Enter', '结束教程']] },
];
const IX = Object.fromEntries(STEPS.map((s, i) => [s.id, i]));

// ------------------------------------------------------------------------------------------ view
export class Tutorial {
  /** root: empty element to fill; link: SimLink (only pause / resume are sent); startFlight(): the lesson flight in MANUAL */
  constructor({ root, link, startFlight }) {
    this.root = root; this.link = link; this.startFlight = startFlight;
    this._active = false;
    this.i = 0; this.s = { t: 0 };
    this._held = false;          // we paused the simulation and owe it a resume
    this._ep = undefined;        // episode the lesson is following
    this._lastEp = undefined;    // last episode seen at all (also while inactive), to recognise the next flight
    this._st = null; this._lastT = null;
    this._wait = null;           // { ep, since, target }: started a flight, waiting for its first state
    this._crash = false;
    this._maxI = 0;              // furthest step reached, to choose where a retry picks up
    this._okAt = 0;              // practice condition met at (performance.now()), the card shows a tick briefly
    this._td = {};               // last airborne sample: touchdown sink / speed for the rollout card
    root.classList.add('tut-root');
    root.innerHTML = `
      <div class="tut-spot"></div>
      <div class="tut-card glass">
        <div class="tut-head"><span class="tut-kind"></span><b class="tut-title"></b><span class="tut-count"></span></div>
        <div class="tut-prog"><i></i></div>
        <div class="tut-body"></div>
        <div class="tut-live"></div>
        <div class="tut-meter"><i></i></div>
        <div class="tut-hint"></div>
        <div class="tut-keys"></div>
        <div class="tut-foot"><button data-a="skip">跳过教程 <kbd>Esc</kbd></button><button class="accent" data-a="next"><span>下一步</span> <kbd>Enter</kbd></button></div>
      </div>`;
    const q = (s) => root.querySelector(s);
    this.el = { spot: q('.tut-spot'), card: q('.tut-card'), kind: q('.tut-kind'), title: q('.tut-title'), count: q('.tut-count'),
      prog: q('.tut-prog i'), body: q('.tut-body'), live: q('.tut-live'), meter: q('.tut-meter'), meterBar: q('.tut-meter i'),
      hint: q('.tut-hint'), keys: q('.tut-keys'), next: q('[data-a="next"] span') };
    root.addEventListener('click', (e) => {
      const b = e.target.closest('button[data-a]'); if (!b) return;
      b.blur();
      if (b.dataset.a === 'next') this.next(); else if (b.dataset.a === 'skip') this.end('skip');
    });
  }

  get active() { return this._active; }

  begin() {
    this._active = true;
    this.root.classList.add('on');
    this._crash = false; this._maxI = 0; this._td = {};
    this._held = false;          // startFlight() resumes the simulation; the welcome card pauses it again
    this._wait = { ep: this._lastEp, since: performance.now(), target: 0 };
    this.startFlight();
    this._go(0);
  }

  end(reason = 'exit') {
    if (!this._active) return;
    this._active = false;
    this.root.classList.remove('on');
    // never leave the flight frozen behind a lesson that is gone (also when P paused it during a briefing)
    if (this._held || this._st?.paused) this.link.send({ type: 'sim', action: 'resume' });
    this._held = false; this._wait = null; this._crash = false;
    this.el.spot.className = 'tut-spot';
    this._show(null);
    this.reason = reason;
  }
  /** the panel a step explains (a class on <body>, or none): put up for that step only */
  _show(cls) {
    if (this._shown && this._shown !== cls) { document.body.classList.remove(this._shown); this._shown = null; }
    if (cls && !document.body.classList.contains(cls)) { document.body.classList.add(cls); this._shown = cls; }
  }

  /** Enter: next briefing, skip a practice step, retry after a crash, close the final card */
  next() {
    if (!this._active) return;
    if (this._crash) { this._retry(); return; }
    const step = STEPS[this.i];
    if (step.kind === 'end') { this.end('done'); return; }
    if (step.wait && !this._wait) { this.s.nudged = true; this._render(); return; }
    this._go(this.i + 1);
  }

  onKey(e) {
    if (!this._active) return false;
    if (document.querySelector('#fs-start.on')) return false;      // the scenario dialog owns the keyboard
    if (e.code === 'Enter' || e.code === 'NumpadEnter') { if (!e.repeat) this.next(); e.preventDefault(); return true; }
    if (e.code === 'Escape') { this.end('skip'); return true; }
    // P would un-pause a briefing behind the card; the briefing holds the flight until Enter
    if (e.code === 'KeyP' && this._held) return true;
    return false;
  }

  // ------------------------------------------------------------------ step machine
  /** where a new flight (crash retry, R) picks the lesson up: the first practice that still teaches something */
  _rewindTarget() {
    const m = this._maxI;
    if (m >= IX.glide) return IX.glide;
    if (m >= IX.sb) return IX.sbPr;
    if (m >= IX.roll1) return IX.roll1;
    return IX.pitch;
  }

  _retry() {
    const target = this._rewindTarget();
    this._crash = false; this._held = false; this._td = {};
    this._wait = { ep: this._lastEp, since: performance.now(), target };
    this.startFlight();
    this._go(target);
  }

  _go(j) {
    const st = this._st;
    j = clamp(j, 0, STEPS.length - 1);
    while (j < STEPS.length - 1 && st && !this._wait && STEPS[j].skip?.(st)) j++;
    this.i = j; this.s = { t: 0 }; this._okAt = 0;
    this._show(STEPS[j].show);
    if (this._wait) this._wait.target = j;      // Enter before the new flight arrives still counts
    else this._maxI = Math.max(this._maxI, j);
    // a briefing holds the flight; anything else lets it run. Consecutive briefings keep the one pause.
    const brief = STEPS[j].kind === 'brief';
    if (brief && !this._held) { this.link.send({ type: 'sim', action: 'pause' }); this._held = true; }
    else if (!brief && this._held) { this.link.send({ type: 'sim', action: 'resume' }); this._held = false; }
    this._render();
  }

  update(st, inp) {
    if (st) this._lastEp = st._ep;
    this._st = st;
    if (!this._active) return;
    const now = performance.now();
    // after starting a flight, ignore the old one (it may be CRASHED or STOPPED) until the new one arrives
    if (this._wait) {
      const w = this._wait;
      if (st && (st._ep !== w.ep || (now - w.since > 2500 && st.t < 3 && st.status === 'FLIGHT'))) {
        this._wait = null; this._ep = st._ep; this._lastT = st.t;
        this._go(w.target);
      } else { this._render(); return; }
    }
    if (!st) { this._render(); return; }
    if (st._ep !== this._ep) {
      // a new flight we did not start: R (flightsim.restart resumes the sim) or the scenario was changed
      this._ep = st._ep; this._lastT = st.t; this._crash = false; this._held = false; this._td = {};
      if (STEPS[this.i].kind === 'end') { this.end('done'); return; }   // flying again after the lesson
      this._go(this._rewindTarget());
    }
    const dt = clamp(st.t - (this._lastT ?? st.t), 0, 0.25);
    this._lastT = st.t;
    if (airborne(st)) this._td = { vs: st.air?.vs, keas: st.air?.keas };

    if (st.status === 'CRASHED' && !this._crash && STEPS[this.i].kind !== 'end') {
      this._crash = true;
      if (this._held) { this.link.send({ type: 'sim', action: 'resume' }); this._held = false; }
    }
    if (this._crash) { this._render(); return; }

    // the flight moves on whether or not the pilot finished practising: jump to the latest step that is due
    const cur = STEPS[this.i];
    if (!(cur.kind === 'brief' && st.paused)) {
      for (let j = STEPS.length - 1; j > this.i; j--) if (STEPS[j].at?.(st)) { this._go(j); break; }
    }
    const step = STEPS[this.i];
    if (step.kind === 'practice') {
      this.s.t += dt;
      if (!this._okAt && step.done(st, inp || {}, this.s, dt)) this._okAt = now;
      if (this._okAt && now - this._okAt > 900) this._go(this.i + 1);
    }
    this._render();
  }

  // ------------------------------------------------------------------ drawing
  _set(el, key, v, prop = 'innerHTML') { if (el['_' + key] !== v) { el['_' + key] = v; el[prop] = v; } }

  _render() {
    const st = this._st || {}, step = STEPS[this.i], s = this.s;
    let kind, title, body, live = '', hint = '', keys, next = '下一步', spot = null, meter = null;
    if (this._crash) {
      const t = STEPS[this._rewindTarget()].title;
      kind = '提示'; title = '坠毁了';
      body = `<p>没关系，这正是模拟器的用处。按 Enter 重新起飞，教程从"${t}"继续；也可以按 Esc 退出教程。</p>`;
      keys = [['Enter', '重新起飞'], ['Esc', '退出教程']]; next = '重新起飞';
    } else {
      kind = step.kind === 'practice' ? '练习' : step.kind === 'end' ? '完成' : '讲解';
      title = step.title;
      body = step.body(st, s, this);
      keys = step.keys || [];
      spot = step.spot || null;
      if (step.kind === 'end') next = '结束教程';
      else if (step.wait) next = '自动继续';
      if (this._wait) live = '正在准备飞行…';
      else if (step.kind === 'practice' && this._st) {
        live = this._okAt ? '<span class="tut-ok">✓ 完成</span>' : (step.live ? step.live(st, s, this) : '');
        if (s.need && !this._okAt) meter = clamp((s.hold || 0) / s.need, 0, 1);
        if (step.hint && s.t > step.hint.after && !this._okAt) hint = step.hint.text(st, s);
        if (s.nudged) hint = `这一步不用按 Enter：${step.wait}。`;
      }
    }
    const e = this.el;
    this._set(e.kind, 'k', kind, 'textContent');
    this._set(e.card, 'kc', `tut-card glass tut-${this._crash ? 'crash' : step.kind}`, 'className');
    this._set(e.title, 't', title, 'textContent');
    this._set(e.count, 'c', `${this.i + 1} / ${STEPS.length}`, 'textContent');
    this._set(e.prog.style, 'w', `${((this.i + 1) / STEPS.length * 100).toFixed(1)}%`, 'width');
    this._set(e.body, 'b', body);
    this._set(e.live, 'l', live);
    this._set(e.live.style, 'd', live ? '' : 'none', 'display');
    this._set(e.meter.style, 'd', meter === null ? 'none' : '', 'display');
    if (meter !== null) this._set(e.meterBar.style, 'w', `${(meter * 100).toFixed(0)}%`, 'width');
    this._set(e.hint, 'h', hint);
    this._set(e.hint.style, 'd', hint ? '' : 'none', 'display');
    this._set(e.keys, 'y', keys.map(([key, what]) => `<span>${k(key)}${what}</span>`).join(''));
    this._set(e.next, 'n', next, 'textContent');
    this._place();
    this._spot(this._crash ? null : spot, step.kind === 'brief' && this._held && !this._crash);
  }

  /** top centre under the top bar; pushed down past the warnings / panel / score card when they are in the way */
  _place() {
    const card = this.el.card, vw = innerWidth, vh = innerHeight;
    const w = card.offsetWidth, h = card.offsetHeight;
    let x = Math.round((vw - w) / 2), y = TOP;
    const obst = [];
    for (const sel of ['#fs-alert', '#fs-panel', '#fs-score.on .fs-box']) {
      const el = document.querySelector(sel); if (!el) continue;
      const r = el.getBoundingClientRect();
      if (r.width > 0 && r.height > 0 && r.right > x && r.left < x + w) obst.push(r);
    }
    obst.sort((a, b) => a.top - b.top);
    for (const r of obst) if (y < r.bottom && y + h > r.top) y = Math.round(r.bottom + 8);
    if (y + h > vh - 8) { x = 12; y = TOP; }        // no room in the centre column: dock at the left edge
    this._set(card.style, 'x', `${x}px`, 'left');
    this._set(card.style, 'y', `${y}px`, 'top');
  }

  /** ring around a part of the screen; dim = darken everything else (briefings, while the flight is paused) */
  _spot(spec, dim) {
    const el = this.el.spot;
    const target = spec && document.querySelector(spec.sel);
    const r = target && target.getBoundingClientRect();
    if (!r || r.width < 2 || r.height < 2) { this._set(el, 'cls', 'tut-spot', 'className'); return; }
    let x0 = r.left, y0 = r.top, x1 = r.right, y1 = r.bottom;
    if (spec.sub) {
      const sx = r.width / FD_W, sy = r.height / FD_H;
      x0 = r.left + spec.sub[0] * sx; y0 = r.top + spec.sub[1] * sy; x1 = r.left + spec.sub[2] * sx; y1 = r.top + spec.sub[3] * sy;
    }
    const pad = 5;
    this._set(el.style, 'l', `${Math.round(x0 - pad)}px`, 'left');
    this._set(el.style, 't', `${Math.round(y0 - pad)}px`, 'top');
    this._set(el.style, 'w', `${Math.round(x1 - x0 + 2 * pad)}px`, 'width');
    this._set(el.style, 'h', `${Math.round(y1 - y0 + 2 * pad)}px`, 'height');
    this._set(el, 'cls', `tut-spot on${dim ? ' dim' : ''}`, 'className');
  }
}
