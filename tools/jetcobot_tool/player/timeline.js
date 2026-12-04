// 타임라인 탭 (2026-12-04): 로봇마다 시간 막대 위에 자세를 놓으면, 두 로봇이 각자 자기 시간대로 동시에 움직임
// 자세 = {t: 도착 시각(초), d: 이동 시간(초), name, angles}. 앞 자세에서 (t - d) 에 출발해 t 에 도착 (코사인), 그 사이는 머무름.
// 그리퍼 = [t, 값]. index.html 의 api, esc, $, st, motions, cmd, botColor, shortBot, loadMotions 를 씀.
(() => {
  const MOUNTS = ['robot2', 'robot1'];                          // 위: 웍 로봇 (로봇2 자리), 아래: 로봇1 자리
  const BOTS = {robot2: ['jetcobot_aab4'], robot1: ['jetcobot_aa85', 'jetcobot_aa1f']};
  const LABEL_W = 118, X0 = 16, SNAP = 0.1;                     // X0 = 0초 앞 여백 (이름 칸에 안 가리게)
  let bots = {robot2: 'jetcobot_aab4', robot1: 'jetcobot_aa85'};
  let tracks = {robot2: {keys: [], grips: []}, robot1: {keys: [], grips: []}};
  let pps = 40, playT = 0, playing = false, lastNow = 0, selLane = 'robot2', sel = null;   // sel = {m, kind: 'key'|'grip', i}
  let undo = [], dirty = false, curName = '', palBot = '', drag = null;
  let picked = new Set();                                         // 여러 개 고르기 (2026-12-04): 자세 객체·그리퍼 [t, 값] 배열
  let v3t = null, v3ready = false, v3info = null;
  let rev = 0;                                                    // 타임라인이 바뀔 때마다 +1 (3D 물체 들기 다시 계산)

  const snap = t => Math.max(0, Math.round(t / SNAP) * SNAP);
  const r2 = x => Math.round(x * 100) / 100;
  const sortTrack = tr => { tr.keys.sort((a, b) => a.t - b.t); tr.grips.sort((a, b) => a[0] - b[0]); };
  // 연속 동작 키 (2026-12-04): k.seq = [[도착 뒤 초, 6각도], ...] — 도착(k.t)한 뒤 이 궤적을 그대로 재생 (웍질·젓기). 끝 = 마지막 자세
  const kEnd = k => k.t + (k.seq && k.seq.length ? k.seq[k.seq.length - 1][0] : 0);
  const kLast = k => k.seq && k.seq.length ? k.seq[k.seq.length - 1][1] : k.angles;
  function seqAt(k, t) {
    const s = k.seq, u = t - k.t; let i = 1;
    while (i < s.length - 1 && s[i][0] < u) i++;
    const [ta, qa] = s[i - 1], [tb, qb] = s[i], f = tb > ta ? Math.min(1, Math.max(0, (u - ta) / (tb - ta))) : 1;
    return qa.map((x, j) => x + (qb[j] - x) * f);
  }
  const endT = () => Math.max(0, ...MOUNTS.flatMap(m => [...tracks[m].keys.map(kEnd), ...tracks[m].grips.map(g => g[0] + 1)]));
  const viewT = () => Math.max(20, Math.ceil(endT() + 8));
  const visible = () => $('tabTL') && $('tabTL').style.display !== 'none';

  function push() { undo.push(JSON.stringify({tracks, bots})); if (undo.length > 60) undo.shift(); setDirty(true); }
  function doUndo() { const s = undo.pop(); if (!s) return; ({tracks, bots} = JSON.parse(s)); sel = null; picked = new Set(); setDirty(true); render(); }
  function setDirty(v) { dirty = v; $('tlDirty').textContent = v ? '● 저장 안 됨' : ''; }

  // ── 시각 → 각도 (서버 _tl_sample 과 같은 계산) ──
  function angAt(tr, t) {
    const ks = tr.keys; if (!ks.length) return null;
    if (ks[0].seq && t >= ks[0].t && t < kEnd(ks[0])) return seqAt(ks[0], t);
    let q = kLast(ks[0]);
    for (let i = 1; i < ks.length; i++) {
      const b = ks[i], t1 = b.t, t0 = Math.max(kEnd(ks[i - 1]), t1 - Math.max(0.05, b.d)), a0 = kLast(ks[i - 1]);
      if (t >= t1) { if (b.seq && b.seq.length && t < kEnd(b)) return seqAt(b, t); q = kLast(b); continue; }
      if (t > t0) { const f = 0.5 - 0.5 * Math.cos(Math.PI * (t - t0) / (t1 - t0)); return a0.map((x, j) => x + (b.angles[j] - x) * f); }
      break;
    }
    return q;
  }
  const moving = (tr, t) => tr.keys.some((b, i) => (i && t > Math.max(kEnd(tr.keys[i - 1]), b.t - b.d) && t < b.t) || (b.seq && t >= b.t && t < kEnd(b)));
  const gripAt = (tr, t) => { const g = tr.grips.filter(x => x[0] <= t + 1e-6).pop(); return g ? g[1] : null; };

  // ── 그리기 ──
  function lanePick() {                                   // 툴바: 넣을 로봇(줄) 고르기 (2026-12-04) — 줄을 누르는 것과 같음
    const el = $('tlLanePick'); if (!el) return;
    el.innerHTML = MOUNTS.map(m => `<button data-lane="${m}" class="${selLane === m ? 'primary' : ''}" title="${m === 'robot2' ? '위' : '아래'} 줄 (${esc(bots[m])})">${esc(shortBot(bots[m]))}</button>`).join('');
    el.querySelectorAll('button').forEach(b => b.onclick = () => setLane(b.dataset.lane));
  }
  function setLane(m) {                                  // 줄 고르기: 줄 강조 + 툴바 버튼 바로 바꿈
    if (selLane === m) return;
    selLane = m; document.querySelectorAll('#tlLanes .tlrow').forEach(r => r.classList.toggle('lanesel', r.dataset.m === m)); lanePick();
  }
  function render() {
    rev++; lanePick();
    MOUNTS.forEach(m => sortTrack(tracks[m]));
    const W = X0 + viewT() * pps, step = pps >= 60 ? 1 : pps >= 20 ? 5 : 10, minor = pps >= 20 ? 1 : 5;
    let ruler = '';
    for (let s = 0; s <= viewT(); s += minor) {
      const big = s % step === 0;
      ruler += `<span class="tltick ${big ? 'big' : ''}" style="left:${X0 + s * pps}px">${big ? s + 's' : ''}</span>`;
    }
    let html = `<div class="tlrow tlrulerrow"><div class="tllab">시간</div><div class="tltrack tlruler" style="width:${W}px">${ruler}</div></div>`;
    MOUNTS.forEach(m => {
      const tr = tracks[m], bot = bots[m], col = botColor(bot);
      const opts = BOTS[m].map(b => `<option value="${b}" ${b === bot ? 'selected' : ''}>${shortBot(b)}</option>`).join('');
      let inner = '';
      tr.keys.forEach((k, i) => {
        const st0 = i ? Math.max(kEnd(tr.keys[i - 1]), k.t - k.d) : k.t, tight = i && k.t - k.d < kEnd(tr.keys[i - 1]) - 1e-6;
        const nextT = i + 1 < tr.keys.length ? tr.keys[i + 1].t : viewT();
        const se = kEnd(k);
        const isSel = picked.has(k) || (sel && sel.m === m && sel.kind === 'key' && sel.i === i);
        if (i) inner += `<div class="tlbar ${tight ? 'tight' : ''} ${isSel ? 'on' : ''}" data-k="${i}" style="left:${X0 + st0 * pps}px;width:${Math.max(2, (k.t - st0) * pps)}px;background:${col}"
            title="${esc(k.name)} · ${r2(st0)}s 출발 → ${r2(k.t)}s 도착${tight ? ' (앞 자세에 막혀 이동 시간이 줄었어요)' : ''}"><span class="tlh" data-h="${i}" title="끌어서 이동 시간 바꾸기"></span></div>`;
        if (se > k.t) inner += `<div class="tlseq ${isSel ? 'on' : ''}" data-k="${i}" style="left:${X0 + k.t * pps}px;width:${Math.max(2, (se - k.t) * pps)}px;--c:${col}" title="${esc(k.name)} · ${r2(k.t)}s ~ ${r2(se)}s 연속 동작 (${k.seq.length}점)"></div>`;
        inner += `<div class="tlkey ${isSel ? 'on' : ''}" data-k="${i}" style="left:${X0 + k.t * pps}px;border-color:${col}" title="${esc(k.name)} · ${r2(k.t)}s${i ? '' : ' (시작 자세)'}"></div>
          <div class="tlname ${isSel ? 'on' : ''}" data-k="${i}" style="left:${X0 + k.t * pps}px;max-width:${Math.max(24, (nextT - k.t) * pps - 6)}px">${esc(k.name)}</div>`;
      });
      tr.grips.forEach((g, i) => {
        const isSel = picked.has(g) || (sel && sel.m === m && sel.kind === 'grip' && sel.i === i);
        inner += `<div class="tlgrip ${g[1] >= 50 ? 'open' : 'close'} ${isSel ? 'on' : ''}" data-g="${i}" style="left:${X0 + g[0] * pps}px" title="그리퍼 ${g[1] >= 50 ? '열기' : '닫기'} · ${r2(g[0])}s">${g[1] >= 50 ? '열기' : '닫기'}</div>`;
      });
      html += `<div class="tlrow ${selLane === m ? 'lanesel' : ''}" data-m="${m}">
        <div class="tllab"><span class="rtag" style="background:${col}">${m === 'robot2' ? '로봇2' : '로봇1'}</span>
          <select data-bot="${m}" title="이 줄 로봇">${opts}</select><div class="hint">${tr.keys.length}자세${tr.grips.length ? ` · 그리퍼 ${tr.grips.length}` : ''}</div></div>
        <div class="tltrack tllane" style="width:${W}px">${inner}</div></div>`;
    });
    if (!MOUNTS.some(m => tracks[m].keys.length || tracks[m].grips.length))   // 비어 있으면 안내 (2026-12-04)
      html += `<div class="tlempty">비어 있어요. <b>위 '타임라인 고르기…'</b> 에서 저장된 타임라인을 열거나, <b>애니메이션을 골라 '애니메이션에서 불러오기'</b>, 또는 오른쪽 자세를 여기로 끌어다 놓으세요.</div>`;
    html += `<div class="tlplay" id="tlPlayhead" style="left:${LABEL_W + X0 + playT * pps}px"></div>`;
    $('tlLanes').innerHTML = html;
    $('tlLanes').querySelectorAll('[data-bot]').forEach(s => s.onchange = () => { push(); bots[s.dataset.bot] = s.value; render(); });
    renderDetail(); show();
  }

  function renderDetail() {
    const d = $('tlDetail');
    if (picked.size > 1) {                                       // 여러 개 골랐을 때
      const ks = [...picked].filter(o => !Array.isArray(o)).length, gs = picked.size - ks;
      d.innerHTML = `<h4>${ks ? `◆ ${ks}개` : ''}${ks && gs ? ' · ' : ''}${gs ? `그리퍼 ${gs}개` : ''} 골랐어요</h4>
        <div class="hint">고른 것 하나를 끌면 같이 움직여요. Shift+누르기 = 더하기/빼기, 빈 곳 누르기 = 고르기 풀기</div>
        <div class="row" style="flex-wrap:wrap;gap:4px"><span class="hint">같이 옮기기</span>
          ${[-1, -0.1, 0.1, 1].map(x => `<button data-shift="${x}">${x > 0 ? '+' : ''}${x}초</button>`).join('')}</div>
        <div class="row"><button id="tdDel" class="pdelall">고른 것 모두 삭제</button></div>`;
      d.querySelectorAll('[data-shift]').forEach(b => b.onclick = () => { push(); shiftPicked(+b.dataset.shift); render(); });
      $('tdDel').onclick = delSel;
      return;
    }
    if (!sel) { d.innerHTML = `<div class="hint">막대 위 자세(◆)나 그리퍼(열기·닫기)를 누르면 여기서 고쳐요. 빈 곳을 끌면 네모로 여러 개 골라요.<br>· 오른쪽 자세를 시간 막대로 끌어다 놓기<br>· ◆ 좌우로 끌기 = 도착 시각, 막대 왼쪽 끝 끌기 = 이동 시간<br>· 빈 곳을 끌면 네모로 여러 개 고르기 → 하나를 끌면 같이 이동 (Shift+누르기 = 더하기/빼기)<br>· Ctrl+C = 복사, Ctrl+V = 빨간 선 위치에 붙여넣기 (한 줄에서 복사하면 지금 고른 로봇 줄에)<br>· Delete = 지우기, Ctrl+Z = 되돌리기, Space = 재생</div>`; return; }
    const tr = tracks[sel.m], bot = bots[sel.m];
    if (sel.kind === 'grip') {
      const g = tr.grips[sel.i]; if (!g) { sel = null; return renderDetail(); }
      d.innerHTML = `<h4>그리퍼 · ${shortBot(bot)}</h4>
        <div class="row"><label>시각 <input type="number" step="0.1" min="0" id="tdT" value="${r2(g[0])}" style="width:80px"> 초</label>
        <select id="tdG"><option value="100" ${g[1] >= 50 ? 'selected' : ''}>열기</option><option value="0" ${g[1] < 50 ? 'selected' : ''}>닫기</option></select></div>
        <div class="row"><button id="tdDel" class="pdelall">삭제</button></div>`;
      $('tdT').onchange = () => { push(); g[0] = snap(+$('tdT').value); render(); };
      $('tdG').onchange = () => { push(); g[1] = +$('tdG').value; render(); };
    } else {
      const k = tr.keys[sel.i]; if (!k) { sel = null; return renderDetail(); }
      d.innerHTML = `<h4>◆ ${esc(shortBot(bot))} ${sel.i ? '' : '(시작 자세)'}</h4>
        <div class="row"><input id="tdN" value="${esc(k.name)}" style="flex:1"></div>
        <div class="row"><label>도착 <input type="number" step="0.1" min="0" id="tdT" value="${r2(k.t)}" style="width:72px">초</label>
          <label ${sel.i ? '' : 'style="opacity:.4"'}>이동 <input type="number" step="0.1" min="0.2" id="tdD" value="${r2(k.d)}" style="width:62px" ${sel.i ? '' : 'disabled'}>초</label></div>
        <code class="tdang">[${k.angles.map(x => r2(x)).join(', ')}]</code>${prevDiff(tr, sel.i)}
        <div class="row" style="flex-wrap:wrap;gap:4px">
          <button id="tdGo" class="needbot" title="${esc(bot)} 를 이 자세로 (천천히)">로봇을 이 자세로</button>
          <button id="tdNow" title="${esc(bot)} 의 지금 각도로 이 자세를 바꿈">지금 로봇 각도로</button>
          <button id="tdCopy" title="재생선 위치에 같은 자세 하나 더 (머물렀다 돌아오기 등)">재생선에 복사</button>
          <button id="tdDel" class="pdelall">삭제</button></div>`;
      $('tdN').onchange = () => { push(); k.name = $('tdN').value.trim() || k.name; render(); };
      $('tdT').onchange = () => { push(); k.t = snap(+$('tdT').value); sel.i = reselect(tr, k); render(); };
      if (sel.i) $('tdD').onchange = () => { push(); k.d = Math.max(0.2, snap(+$('tdD').value)); render(); };
      $('tdGo').onclick = () => cmd('angles', {values: k.angles, host: bot});
      $('tdNow').onclick = async () => { if (!liveAngles(bot)) return; const j = await api('/api/robot/angles_now', {host: bot}); if (!j || !j.angles) return; push(); k.angles = j.angles.map(r2); render(); };
      $('tdCopy').onclick = () => { push(); const c = {...k, angles: [...k.angles], t: snap(playT), d: 2, name: k.name}; tr.keys.push(c); sel.i = reselect(tr, c); render(); };
    }
    $('tdDel').onclick = delSel;
  }
  const reselect = (tr, obj) => { sortTrack(tr); return tr.keys.indexOf(obj); };
  const tOf = o => Array.isArray(o) ? o[0] : o.t;
  const setT = (o, t) => { if (Array.isArray(o)) o[0] = t; else o.t = t; };
  function shiftPicked(dt) {                                    // 고른 것 모두 dt 초 (0초 앞으로는 안 감)
    const lo = Math.min(...[...picked].map(tOf)); dt = Math.max(dt, -lo);
    picked.forEach(o => setT(o, snap(tOf(o) + dt)));
  }
  function delSel() {
    if (picked.size > 1) {
      push(); MOUNTS.forEach(m => { tracks[m].keys = tracks[m].keys.filter(k => !picked.has(k)); tracks[m].grips = tracks[m].grips.filter(g => !picked.has(g)); });
      picked = new Set(); sel = null; render(); return;
    }
    if (!sel) return; push();
    const tr = tracks[sel.m]; (sel.kind === 'grip' ? tr.grips : tr.keys).splice(sel.i, 1); sel = null; render();
  }
  function prevDiff(tr, i) {                    // 바로 앞 자세와 각도 차이 (2026-12-04)
    if (!i) return '';
    const p = kLast(tr.keys[i - 1]), dd = tr.keys[i].angles.map((x, j) => x - p[j]), mx = Math.max(...dd.map(Math.abs));
    return `<div class="hint" style="margin:2px 0 4px">앞 자세(${esc(tr.keys[i - 1].name)})와 차이: ${mx < 0.05 ? '<b>똑같아요</b>' : `<b>최대 ${r2(mx)}°</b> [${dd.map(x => r2(x)).join(', ')}]`}</div>`;
  }
  function liveAngles(bot) {
    const b = (st && st.fleet || []).find(x => x.host === bot);
    if (!b || !b.connected || !b.angles) { alert(`${shortBot(bot)} 가 연결돼 있지 않아요.`); return null; }
    return b.angles.map(r2);
  }

  // ── 3D: 두 로봇을 같은 시각으로 ──
  async function init3d() {
    if (v3t || !window.Viewer3D) return;
    v3t = new window.Viewer3D($('tlv3'));
    $('tlv3msg').textContent = '3D 모델 불러오는 중…';
    try {
      const scene = 'kitchen_table_wok_v4';   // 2026-12-04 실제 배치 (로봇 간격 31.5cm)
      const sv = ((await (await fetch('/api/scenes', {cache: 'no-store'})).json()).find(s => s.name === scene) || {}).hash || Date.now();
      v3info = await (await fetch(`/model/scenes/${scene}/scene.json?v=${sv}`)).json();
      await v3t.load(`/model/scenes/${scene}/scene.urdf`, `/model/scenes/${scene}/`, {target: [0.55, 0.38, 0.05], eye: [0.25, -0.62, 0.78]}, sv);
      v3ready = true; $('tlv3msg').textContent = '맵: kitchen_table_wok_v4 · 두 로봇 같은 시각';
    } catch (e) { $('tlv3msg').textContent = '3D 모델을 못 불러왔어요: ' + e; }
    show();
  }
  function show() {
    $('tlTime').textContent = `${playT.toFixed(1)} / ${endT().toFixed(1)}초`;
    const ph = $('tlPlayhead'); if (ph) ph.style.left = (LABEL_W + X0 + playT * pps) + 'px';
    const txt = [];
    MOUNTS.forEach(m => {
      const tr = tracks[m], g = gripAt(tr, playT);
      if (tr.keys.length) txt.push(`${shortBot(bots[m])} ${moving(tr, playT) ? '움직이는 중' : '멈춤'}${g == null ? '' : ' · 그리퍼 ' + (g >= 50 ? '열림' : '닫힘')}`);
    });
    $('tlState').textContent = txt.join('  |  ');
    if (!v3ready || !v3info) return;
    const valsAt = time => {
      const vals = {};
      MOUNTS.forEach(m => { const a = angAt(tracks[m], time) || [0, 0, 0, 0, 0, 0]; (v3info.joints[m] || []).forEach((n, i) => vals[n] = a[i] * Math.PI / 180); });
      return vals;
    };
    MOUNTS.forEach(m => {
      const g = gripAt(tracks[m], playT);
      v3t.setLinkColor(m + '_gripper', g == null ? null : g >= 50 ? [0.2, 0.75, 0.35] : [0.55, 0.3, 0.65]);
    });
    const evs = MOUNTS.flatMap(m => tracks[m].grips.map(g => ({t: g[0], v: g[1], mount: m})));
    const held = v3t.carry({spatula: [0, 0, 0.109]}, evs, valsAt, playT, rev);   // 그리퍼로 뒤집개 들기 (2026-12-04)
    if (held.spatula) $('tlState').textContent += '  |  뒤집개 들고 있음';
  }
  let real = null;   // 실제 로봇 재생 따라가기 (2026-12-04): {armAt, seen, id, t0, rate}. 서버 sync = 로봇이 출발한 순간
  function followReal(now) {
    const sy = st && st.sync;
    if (real.t0 == null) {                                   // 시작 자세로 가는 중 → 0초에서 기다림
      if (sy && sy.id !== real.seen && sy.live) { real.id = sy.id; real.rate = sy.rate; real.t0 = now - sy.age * 1000; $('tlMsg').textContent = '실제 로봇 재생 중 — 빨간 선이 로봇을 따라가요 (Esc = 정지)'; }
      else if (now - real.armAt > 120000) { real = null; $('tlMsg').textContent = '실제 로봇이 출발하지 않았어요.'; return; }
      playT = 0;
    } else {
      if (sy && sy.id === real.id) real.t0 = Math.min(real.t0, now - sy.age * 1000);
      playT = Math.min(endT(), (now - real.t0) / 1000 * real.rate);
      if (!(sy && sy.id === real.id && sy.live) || playT >= endT()) { real = null; $('tlMsg').textContent = '실제 로봇 재생 끝'; }
    }
    show(); followPlayhead();
  }
  function frame(now) {
    if (real) followReal(now);
    else if (playing) {
      playT += (now - lastNow) / 1000 * (+$('tlRate').value || 1);
      if (playT >= endT()) { playT = endT(); playing = false; $('tlPlay').textContent = '▶ 재생'; }
      show(); followPlayhead();
    }
    lastNow = now; requestAnimationFrame(frame);
  }
  function followPlayhead() {
    const sc = $('tlScroll'), x = LABEL_W + X0 + playT * pps;
    if (x > sc.scrollLeft + sc.clientWidth - 40) sc.scrollLeft = x - LABEL_W - 40;
  }
  function togglePlay() {
    if (real) { real = null; $('tlMsg').textContent = '빨간 선 따라가기를 멈췄어요 (로봇은 계속 움직여요, 정지는 Esc)'; }
    playing = !playing; if (playing && playT >= endT() - 0.01) playT = 0;
    $('tlPlay').textContent = playing ? '❚❚ 멈춤' : '▶ 재생';
  }

  // ── 마우스: 자세·그리퍼 끌기, 재생선 옮기기 ──
  const timeAt = (e, el) => (e.clientX - el.getBoundingClientRect().left - X0) / pps;
  const objOf = el => {                                         // 화면의 ◆/그리퍼 → 자세 객체·그리퍼 배열
    const m = el.closest('.tlrow').dataset.m, tr = tracks[m];
    return el.dataset.g != null ? tr.grips[+el.dataset.g] : tr.keys[+el.dataset.k];
  };
  $('tlLanes').addEventListener('pointerdown', e => {
    const row = e.target.closest('.tlrow'); if (!row) return;
    if (e.target.closest('.tllab')) { if (!e.target.closest('select') && row.dataset.m) setLane(row.dataset.m); return; }   // 이름 칸 눌러도 그 줄 고르기
    const track = row.querySelector('.tltrack'), m = row.dataset.m;
    const kEl = e.target.closest('[data-k]'), gEl = e.target.closest('[data-g]'), hEl = e.target.closest('[data-h]');
    if (m) setLane(m);
    if (m && (kEl || gEl)) {
      const kind = gEl ? 'grip' : 'key', i = +(hEl ? hEl.dataset.h : gEl ? gEl.dataset.g : kEl.dataset.k), tr = tracks[m];
      const obj = kind === 'grip' ? tr.grips[i] : tr.keys[i];
      e.preventDefault();
      if (e.shiftKey || e.ctrlKey || e.metaKey) {               // Shift/Ctrl+누르기: 고른 것에 더하기/빼기
        if (sel && !picked.size) { const o = (sel.kind === 'grip' ? tracks[sel.m].grips : tracks[sel.m].keys)[sel.i]; if (o) picked.add(o); }
        picked.has(obj) ? picked.delete(obj) : picked.add(obj);
        sel = picked.size === 1 ? {m, kind, i} : null; render(); return;
      }
      if (picked.size > 1 && picked.has(obj) && !hEl) {         // 고른 것 여러 개 같이 끌기
        drag = {mode: 'group', x0: e.clientX, items: [...picked].map(o => [o, tOf(o)]), pushed: false};
        return;
      }
      picked = new Set([obj]); sel = {m, kind, i};
      drag = {m, kind, obj, mode: hEl ? 'dur' : 'move', x0: e.clientX, t0: kind === 'grip' ? obj[0] : obj.t, d0: obj.d, pushed: false, track};
      render(); return;
    }
    if (!m) { drag = {mode: 'scrub', track}; playT = Math.max(0, timeAt(e, track)); show(); return; }   // 시간 눈금 = 재생선
    drag = {mode: 'box', x0: e.clientX, y0: e.clientY, add: e.shiftKey, base: new Set(e.shiftKey ? picked : []), moved: false, track};   // 빈 곳: 네모로 고르기 (안 끌면 재생선)
    e.preventDefault();
  });
  function boxSelect(e) {
    const L = $('tlLanes').getBoundingClientRect();
    const x1 = Math.min(drag.x0, e.clientX), x2 = Math.max(drag.x0, e.clientX), y1 = Math.min(drag.y0, e.clientY), y2 = Math.max(drag.y0, e.clientY);
    let bx = $('tlBox'); if (!bx) { bx = document.createElement('div'); bx.id = 'tlBox'; bx.className = 'tlbox'; $('tlLanes').appendChild(bx); }
    Object.assign(bx.style, {left: (x1 - L.left) + 'px', top: (y1 - L.top) + 'px', width: (x2 - x1) + 'px', height: (y2 - y1) + 'px'});
    picked = new Set(drag.base);
    $('tlLanes').querySelectorAll('.tlkey, .tlgrip').forEach(el => {
      const r = el.getBoundingClientRect(), cx = (r.left + r.right) / 2, cy = (r.top + r.bottom) / 2;
      const hit = cx >= x1 && cx <= x2 && cy >= y1 && cy <= y2;
      if (hit) picked.add(objOf(el));
      el.classList.toggle('on', picked.has(objOf(el)));
    });
  }
  window.addEventListener('pointermove', e => {
    if (!drag) return;
    if (drag.mode === 'scrub') { playT = Math.max(0, timeAt(e, drag.track)); show(); return; }
    if (drag.mode === 'box') {
      if (!drag.moved && Math.hypot(e.clientX - drag.x0, e.clientY - drag.y0) < 5) return;
      drag.moved = true; boxSelect(e); return;
    }
    const dt = (e.clientX - drag.x0) / pps; if (!drag.pushed && Math.abs(e.clientX - drag.x0) < 3) return;
    if (!drag.pushed) { push(); drag.pushed = true; }
    if (drag.mode === 'group') {
      const lo = Math.min(...drag.items.map(x => x[1])), d = Math.max(dt, -lo);
      drag.items.forEach(([o, t0]) => setT(o, snap(t0 + d)));
      render(); return;
    }
    if (drag.kind === 'grip') drag.obj[0] = snap(drag.t0 + dt);
    else if (drag.mode === 'dur') drag.obj.d = Math.max(0.2, snap(drag.d0 - dt));
    else drag.obj.t = snap(drag.t0 + dt);
    const tr = tracks[drag.m]; sortTrack(tr);
    sel = {m: drag.m, kind: drag.kind, i: (drag.kind === 'grip' ? tr.grips : tr.keys).indexOf(drag.obj)};
    if (drag.kind === 'key' && drag.mode === 'move') playT = drag.obj.t;
    render();
  });
  window.addEventListener('pointerup', e => {
    if (drag && drag.mode === 'box') {
      const bx = $('tlBox'); if (bx) bx.remove();
      if (!drag.moved) { playT = Math.max(0, timeAt(e, drag.track)); picked = new Set(); sel = null; }   // 그냥 누름 = 재생선 옮기고 고르기 풀기
      else if (picked.size === 1) {
        const o = [...picked][0], m = MOUNTS.find(mm => tracks[mm].keys.includes(o) || tracks[mm].grips.includes(o));
        sel = {m, kind: Array.isArray(o) ? 'grip' : 'key', i: (Array.isArray(o) ? tracks[m].grips : tracks[m].keys).indexOf(o)};
      } else sel = null;
      drag = null; render(); return;
    }
    drag = null;
  });

  // 오른쪽 자세 목록에서 끌어다 놓기
  $('tlLanes').addEventListener('dragover', e => { if (e.target.closest('.tllane')) e.preventDefault(); });
  $('tlLanes').addEventListener('drop', e => {
    const lane = e.target.closest('.tllane'); if (!lane) return; e.preventDefault();
    const m = lane.closest('.tlrow').dataset.m, p = palPoses().find(x => x.name === e.dataTransfer.getData('text/plain'));
    if (p) addKey(m, p.name, p.angles, snap(timeAt(e, lane)), p.robot);
  });
  function addKey(m, name, angles, t, fromBot) {
    if (fromBot && fromBot !== bots[m] && !confirm(`${shortBot(fromBot)} 로 저장한 자세를 ${shortBot(bots[m])} 줄에 넣을까요?`)) return;
    push(); const k = {t, d: 2, name, angles: angles.map(r2)}; const tr = tracks[m];
    tr.keys.push(k); selLane = m; picked = new Set([k]); sel = {m, kind: 'key', i: reselect(tr, k)}; playT = t; render();
  }

  // ── 오른쪽: 자세 목록 ──
  let palList = [];
  const palPoses = () => palList.filter(p => 'angles' in p);
  async function loadPal() { palList = await api('/api/poses'); renderPal(); }
  function renderPal() {
    const ps = palPoses().filter(p => !palBot || p.robot === palBot);
    const bs = [...new Set(palPoses().map(p => p.robot).filter(Boolean))];
    $('tlPalBots').innerHTML = ['', ...bs].map(b => `<button data-pb="${b}" class="${palBot === b ? 'on' : ''}" style="${b ? (palBot === b ? 'background:' + botColor(b) + ';border-color:' + botColor(b) : 'border-color:' + botColor(b)) : (palBot === '' ? 'background:var(--accent);border-color:var(--accent)' : '')}">${b ? esc(shortBot(b)) : '전체'}</button>`).join('');
    $('tlPalBots').querySelectorAll('[data-pb]').forEach(b => b.onclick = () => { palBot = b.dataset.pb; renderPal(); });
    $('tlPal').innerHTML = ps.length ? ps.map(p => `<div class="tlpi" draggable="true" data-pn="${esc(p.name)}" title="시간 막대로 끌어다 놓기 · ＋ = 그 로봇 줄 재생선 위치에">
      <span class="rtag" style="background:${botColor(p.robot)}">${esc(shortBot(p.robot))}</span><span class="tlpn">${esc(p.name)}</span><button data-padd="${esc(p.name)}">＋</button></div>`).join('')
      : '<div class="hint">자세가 없어요. 동작 녹화 탭에서 저장해요.</div>';
    $('tlPal').querySelectorAll('[data-pn]').forEach(el => el.ondragstart = e => { e.dataTransfer.setData('text/plain', el.dataset.pn); e.dataTransfer.effectAllowed = 'copy'; });
    $('tlPal').querySelectorAll('[data-padd]').forEach(b => b.onclick = () => {
      const p = palPoses().find(x => x.name === b.dataset.padd); if (!p) return;
      const m = MOUNTS.find(mm => bots[mm] === p.robot) || selLane;
      addKey(m, p.name, p.angles, snap(playT), p.robot);
    });
  }

  // ── 저장·불러오기 ──
  const out = () => Object.fromEntries(MOUNTS.filter(m => tracks[m].keys.length || tracks[m].grips.length).map(m => [bots[m], tracks[m]]));
  function setFrom(tr) {
    bots = {robot2: 'jetcobot_aab4', robot1: 'jetcobot_aa85'}; tracks = {robot2: {keys: [], grips: []}, robot1: {keys: [], grips: []}};
    Object.entries(tr || {}).forEach(([b, t]) => {
      const m = MOUNTS.find(mm => BOTS[mm].includes(b)); if (!m) return;
      bots[m] = b; tracks[m] = {keys: (t.keys || []).map(k => ({t: +k.t, d: +(k.d ?? 2), name: k.name || '', angles: k.angles, ...(k.seq ? {seq: k.seq} : {})})), grips: (t.grips || []).map(g => [+g[0], +g[1]])};
    });
    sel = null; picked = new Set(); playT = 0; undo = [];
  }
  async function loadList(pick) {
    const ls = await api('/api/timelines'), s = $('tlSel');
    s.innerHTML = '<option value="">타임라인 고르기…</option>' + ls.map(x => `<option value="${esc(x.name)}">${esc(x.name)} · ${esc(x.updated || '')}</option>`).join('');
    s.value = pick || curName || '';
    return ls;
  }
  $('tlSel').onchange = async () => {
    if (dirty && !confirm('저장 안 한 내용이 있어요. 버리고 열까요?')) { $('tlSel').value = curName; return; }
    const ls = await api('/api/timelines'), x = ls.find(y => y.name === $('tlSel').value);
    if (!x) return;
    setFrom(x.tracks); curName = x.name; $('tlName').value = x.name; setDirty(false); render();
  };
  $('tlNew').onclick = () => {
    if (dirty && !confirm('저장 안 한 내용이 있어요. 버리고 새로 만들까요?')) return;
    setFrom({}); curName = ''; $('tlName').value = ''; $('tlSel').value = ''; setDirty(false); render();
  };
  $('tlSave').onclick = async () => {
    const name = $('tlName').value.trim(); if (!name) return alert('타임라인 이름을 적어 주세요.');
    const j = await api('/api/timeline/save', {name, tracks: out()});
    if (j.ok) { curName = name; setDirty(false); await loadList(name); }
  };
  $('tlDel').onclick = async () => {
    const n = $('tlSel').value; if (!n) return alert('지울 타임라인을 위에서 골라 주세요.');
    if (!confirm(`타임라인 "${n}" 을 지울까요? (만든 애니메이션은 그대로)`)) return;
    await api('/api/timeline/delete', {name: n}); if (curName === n) { curName = ''; setDirty(true); } loadList('');
  };
  $('tlFromMotion').onclick = async () => {
    const f = $('tlMotionSel').value; if (!f) return alert('불러올 애니메이션을 골라 주세요.');
    if ((tracks.robot1.keys.length || tracks.robot2.keys.length) && !confirm('지금 타임라인을 바꿀까요? (되돌리기 Ctrl+Z 가능)')) return;
    const j = await api('/api/motion/to_timeline', {file: f, detail: $('tlDetailSel').value}); if (!j.tracks) return;
    push(); const u = undo; setFrom(j.tracks); undo = u;
    if (!$('tlName').value.trim()) $('tlName').value = j.name; if (!$('tlAnim').value.trim()) $('tlAnim').value = j.name + ' (타임라인)';
    setDirty(true); render();
    $('tlMsg').textContent = j.exact ? '타임라인에서 만든 애니메이션이라 그때 그대로 불러왔어요.' :
      `불러옴: ` + Object.entries(j.tracks).map(([b, t]) => `${shortBot(b)} 자세 ${t.keys.length}개`).join(', ') + ' — 멈춘 곳·꺾이는 곳만 남겼어요.';
  };
  // 내 컴퓨터 파일 → 타임라인 (2026-12-04): 타임라인 json 이면 그대로, 애니메이션 json 이면 목록에 올린 뒤 풀기
  $('tlUpBtn').onclick = () => $('tlUpFile').click();
  $('tlUpFile').onchange = async e => {
    const f = e.target.files[0]; e.target.value = ''; if (!f) return;
    let j; const txt = await f.text();
    try { j = JSON.parse(txt); } catch (_) { return alert('JSON 파일이 아니에요: ' + f.name); }
    if ((tracks.robot1.keys.length || tracks.robot2.keys.length) && !confirm('지금 타임라인을 바꿀까요? (되돌리기 Ctrl+Z 가능)')) return;
    if (j.tracks) {                                   // 타임라인 파일
      push(); const u = undo; setFrom(j.tracks); undo = u; $('tlName').value = j.name || f.name.replace(/\.json$/i, '');
      setDirty(true); render(); $('tlMsg').textContent = `불러옴 (타임라인 파일): ${f.name}`; return;
    }
    if (!Array.isArray(j.points)) return alert('애니메이션(points) 이나 타임라인(tracks) 파일이 아니에요.');
    const name = j.name || f.name.replace(/\.json$/i, ''), ow = await askOverwrite(name); if (ow === null) return;
    const up = await api('/api/motion/upload', {filename: f.name, content: txt, overwrite: ow}); if (up.ok === false) return;
    if (window.loadMotions) await window.loadMotions(); else motions = await api('/api/motions');
    fillMotions(); const file = motionSlug(name) + '.json'; $('tlMotionSel').value = file;
    const r = await api('/api/motion/to_timeline', {file, detail: $('tlDetailSel').value}); if (!r.tracks) return;
    push(); const u = undo; setFrom(r.tracks); undo = u;
    if (!$('tlName').value.trim()) $('tlName').value = r.name; setDirty(true); render();
    $('tlMsg').textContent = `올리고 불러옴: ${name} (애니메이션 목록에도 들어갔어요)`;
  };
  // 복사·붙여넣기 (2026-12-04): Ctrl+C = 고른 자세·그리퍼, Ctrl+V = 빨간 선 위치에 (한 줄에서 복사했으면 지금 고른 로봇 줄에)
  let clip = null;
  function copySel() {
    const items = [];
    MOUNTS.forEach(m => {
      tracks[m].keys.forEach((k, i) => { if (picked.has(k) || (sel && sel.m === m && sel.kind === 'key' && sel.i === i)) items.push({m, k: JSON.parse(JSON.stringify(k))}); });
      tracks[m].grips.forEach((g, i) => { if (picked.has(g) || (sel && sel.m === m && sel.kind === 'grip' && sel.i === i)) items.push({m, g: [...g]}); });
    });
    if (!items.length) return;
    const t0 = Math.min(...items.map(x => x.k ? x.k.t : x.g[0]));
    clip = {items, t0, one: new Set(items.map(x => x.m)).size === 1};
    $('tlMsg').textContent = `복사: ${items.length}개 — 빨간 선 놓고 Ctrl+V`;
  }
  function pasteClip() {
    if (!clip) return; push(); const at = snap(playT); picked = new Set(); sel = null;
    clip.items.forEach(x => {
      const m = clip.one ? selLane : x.m, tr = tracks[m];
      if (x.k) { const k = JSON.parse(JSON.stringify(x.k)); k.t = r2(at + k.t - clip.t0); tr.keys.push(k); picked.add(k); }
      else { const g = [r2(at + x.g[0] - clip.t0), x.g[1]]; tr.grips = tr.grips.filter(o => Math.abs(o[0] - g[0]) > 1e-6); tr.grips.push(g); picked.add(g); }
      sortTrack(tr);
    });
    render(); $('tlMsg').textContent = `붙여넣음: ${clip.items.length}개 @ ${at}초` + (clip.one ? ` (${shortBot(bots[selLane])})` : '');
  }
  async function makeAnim(dl) {
    const name = $('tlAnim').value.trim(); if (!name) return alert('새 애니메이션 이름을 적어 주세요.');
    const ow = dl ? false : await askOverwrite(name); if (ow === null) return;
    const j = await api('/api/motion/from_timeline', {name, tracks: out(), timeline: curName || $('tlName').value.trim(), download: dl, overwrite: ow});
    if (!j.file) return;
    if (dl) { const a = document.createElement('a'); a.href = URL.createObjectURL(new Blob([j.content], {type: 'application/json'})); a.download = j.file; a.click(); setTimeout(() => URL.revokeObjectURL(a.href), 2000); return; }
    await loadMotions(); fillMotions();
    alert(j.coop ? '두 로봇 협동 애니메이션으로 저장했어요. 애니메이션 탭에서 고르고 실제 로봇은 「협동 재생」으로 두 대를 같이 돌려요.' : '애니메이션으로 저장했어요.');
  }
  $('tlReal').onclick = async () => {            // 타임라인 그대로 실제 로봇 재생 (2026-12-04)
    const tr = out(), names = Object.keys(tr).filter(b => tr[b].keys.length);
    if (!names.length) return alert('타임라인에 자세가 없어요.');
    const rate = +$('tlRate').value || 1, nm = curName || $('tlName').value.trim() || '이름 없는 타임라인';
    if (!confirm(`실제 로봇으로 재생합니다 (×${rate}${rate > 1 ? ' ⚠ 빠른 재생' : ''})\n\n${nm}\n로봇: ${names.map(shortBot).join(' + ')}\n\n`
      + (names.length > 1 ? '두 로봇이 먼저 시작 자세로 천천히 움직인 뒤 같이 출발합니다.\n' : '로봇이 먼저 시작 자세로 천천히 움직인 뒤 출발합니다.\n')
      + (dirty ? '(저장 안 한 지금 화면 그대로 재생해요)\n' : '') + '팔 주변을 비웠나요? (Esc = 정지)')) return;
    const j = await api('/api/robot/play_timeline', {tracks: tr, name: nm, rate});
    if (!j || j.ok === false) return;
    playing = false; $('tlPlay').textContent = '▶ 재생'; playT = 0; $('tlScroll').scrollLeft = 0;
    real = {armAt: performance.now(), seen: (st && st.sync && st.sync.id) || 0, t0: null};
    $('tlMsg').textContent = '실제 로봇이 시작 자세로 가는 중 — 출발하면 빨간 선이 같이 움직여요 (Esc = 정지)';
  };
  $('tlRealStop').onclick = () => api('/api/robot/stop', {all: true});
  $('tlAnimSave').onclick = () => makeAnim(false);
  $('tlAnimDl').onclick = () => makeAnim(true);
  function fillMotions() {
    const s = $('tlMotionSel'), keep = s.value;
    s.innerHTML = '<option value="">애니메이션 고르기…</option>' + (motions || []).map(m => `<option value="${esc(m.file)}">${esc(m.name)}</option>`).join('');
    if ((motions || []).some(m => m.file === keep)) s.value = keep;
  }

  // ── 버튼·키보드 ──
  $('tlPlay').onclick = togglePlay;
  $('tlHome').onclick = () => { playT = 0; $('tlScroll').scrollLeft = 0; show(); };
  $('tlZoom').oninput = () => { pps = +$('tlZoom').value; render(); };
  $('tlUndo').onclick = doUndo;
  // 로봇 조작 줄 (2026-12-04): 고른 로봇(줄)에 바로 명령. 속도 = 조작 탭 속도
  document.querySelectorAll('[data-tlcmd]').forEach(b => b.onclick = () => {
    const h = bots[selLane], c = b.dataset.tlcmd;
    if (c === 'release' && !confirm(`${shortBot(h)} 서보를 풉니다. 팔이 처질 수 있어요. 팔을 손으로 받치고 있나요?`)) return;
    api('/api/robot/cmd', {cmd: c, speed: spd(), host: h});
  });
  document.querySelectorAll('[data-tlgrip]').forEach(b => b.onclick = () => api('/api/robot/cmd', {cmd: 'gripper', value: +b.dataset.tlgrip, speed: spd(), host: bots[selLane]}));
  setInterval(() => {
    const el = $('tlBotState'); if (!el || $('tabTL').style.display === 'none') return;
    const h = bots[selLane], b = (st && st.fleet || []).find(x => x.host === h);
    el.textContent = !b || !b.connected ? `${shortBot(h)} 연결 안 됨` : `${shortBot(h)} ${b.busy || '대기'} · 각도 [${(b.angles || []).map(v => Math.round(v)).join(', ')}]` + (b.grip == null ? '' : ` · 그리퍼 ${b.grip >= 50 ? '열림' : '닫힘'}`);
  }, 500);
  $('tlAddNow').onclick = async () => {         // ◆ 자세 저장: 로봇에서 지금 각도를 새로 읽음 + 지금 그리퍼 상태(바뀌었으면) 같이 (2026-12-04)
    const m = selLane, h = bots[m]; if (!liveAngles(h)) return;
    const btn = $('tlAddNow'); btn.disabled = true; $('tlMsg').textContent = `${shortBot(h)} 지금 각도 읽는 중…`;
    let j; try { j = await api('/api/robot/angles_now', {host: h}); } finally { btn.disabled = false; }
    if (!j || !j.angles) { $('tlMsg').textContent = '각도를 못 읽었어요.'; return; }
    const a = j.angles.map(r2);
    const t = snap(playT), b = (st && st.fleet || []).find(x => x.host === h), g = b && b.grip != null ? (b.grip >= 50 ? 100 : 0) : null;
    addKey(m, `기록 ${t}s`, a, t);
    const tr = tracks[m], same = tr.grips.find(x => Math.abs(x[0] - t) < 1e-6), before = same ? null : gripAt(tr, t);
    if (g != null && (same ? (same[1] >= 50) !== (g >= 50) : before == null || (before >= 50) !== (g >= 50))) {
      if (same) same[1] = g; else tr.grips.push([t, g]);   // 같은 시각 그리퍼 키가 있으면 값만 바꿈
      sortTrack(tr); render();                               // 같은 되돌리기 한 번에 자세와 같이 지워짐
      $('tlMsg').textContent = `◆ 자세와 그리퍼 ${g ? '열기' : '닫기'}를 ${t}초에 넣었어요.`;
    } else $('tlMsg').textContent = `◆ 자세를 ${t}초에 넣었어요` + (g == null ? (h.includes('aab4') ? '.' : ' (그리퍼 상태를 몰라서 그리퍼는 안 넣었어요 — 그리퍼 열기/닫기를 한 번 누르면 알게 돼요).') : ' (그리퍼는 그대로라 안 넣었어요).');
  };
  document.addEventListener('keydown', e => {
    if (!visible() || e.target.closest('input, select, textarea')) return;
    if ((e.key === 'Delete' || e.key === 'Backspace') && (sel || picked.size > 1)) { e.preventDefault(); delSel(); }
    else if (e.key === 'z' && (e.ctrlKey || e.metaKey)) { e.preventDefault(); doUndo(); }
    else if (e.key === 'c' && (e.ctrlKey || e.metaKey) && !String(window.getSelection())) { e.preventDefault(); copySel(); }
    else if (e.key === 'v' && (e.ctrlKey || e.metaKey)) { e.preventDefault(); pasteClip(); }
    else if (e.key === ' ') { e.preventDefault(); togglePlay(); }
  });
  window.addEventListener('beforeunload', e => { if (dirty && (tracks.robot1.keys.length || tracks.robot2.keys.length)) { e.preventDefault(); e.returnValue = ''; } });

  window.tlSeek = t => { playT = Math.max(0, +t); show(); };   // 재생선 옮기기 (시험·콘솔용)
  window.tlTheme = () => { if (v3t) v3t.setBackground(); };       // 테마 바꿀 때 (index.html setTheme)
  window.tlOpen = () => {                                      // 탭 열 때 (index.html showTab)
    loadPal(); fillMotions(); render();
    loadList().then(ls => {                                    // 비어 있으면 가장 최근에 저장된 타임라인을 바로 열기
      if (dirty || curName || MOUNTS.some(m => tracks[m].keys.length) || !ls.length) return;
      const x = ls[ls.length - 1]; setFrom(x.tracks); curName = x.name; $('tlName').value = x.name; $('tlSel').value = x.name; setDirty(false); render();
    });
    if (window.Viewer3D) init3d(); else window.addEventListener('viewer3d-ready', init3d, {once: true});
  };
  render(); requestAnimationFrame(frame);
})();
