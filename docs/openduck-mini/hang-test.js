'use strict';
// 吊るしテスト画面。サーバー API（openduck_wiring_server.py の /api/hang/*）を使う。

const JOINTS = [ // hang_test.py の配列順（HWI.joints と同じ）
  ['left_hip_yaw', 24], ['left_hip_roll', 23], ['left_hip_pitch', 22], ['left_knee', 21], ['left_ankle', 20],
  ['neck_pitch', 33], ['head_pitch', 32], ['head_yaw', 31], ['head_roll', 30],
  ['right_hip_yaw', 14], ['right_hip_roll', 13], ['right_hip_pitch', 12], ['right_knee', 11], ['right_ankle', 10],
];
const DIR_OPTIONS = [['', '未確認'], ['ok', '向き正しい'], ['reverse', '逆向き'], ['stuck', '動かない'], ['noise', '異音・発熱']];
const RESULT_LABELS = { '': '未実施', pass: '合格', fail: '不合格', skip: 'スキップ' };
const DEFAULT_PARAMS = { kp: 30, max_step: 0.08, max_offset: 0.6 };
const CONTROL_HZ = 50;

const HANG_CHECKS = [
  ['h_float', '足裏が床から 5cm 以上浮いている（床・机・手に触れていない。歩行で脚が 10〜20° 振れる）'],
  ['h_center', '吊り紐が胴体の左右で均等、重心の真上にかかっている'],
  ['h_cable', '紐・手・配線が脚や首のケーブルに触れない／挟まない'],
  ['h_squat', '起動すると脚がしゃがむので、足の周りに手や物を置いていない'],
  ['h_power', '電源は 5V 4A アダプタのみ（12V・安定化電源は繋いでいない）'],
  ['h_estop', '緊急停止の手段を確認した（画面の 🛑／アダプタを抜く／電源スイッチ OFF）'],
  ['h_remote', '画面リモコンの「■ 停止」ボタンの位置を確認した（入力を 0 に戻せる）'],
];

// 実行パネルの定義（step は記録・Pi 側の --step に使われる）
const RUNS = {
  s1: { mode: 'dry', scale: 0.05, duration: 40, auto: true, label: 'ドライラン（サーボ駆動なし）' },
  s4: { mode: 'live', scale: 0.05, duration: 15, label: '静止確認（入力なし）' },
  s5a: { mode: 'live', scale: 0.10, duration: 40, auto: true, label: '入力応答 scale 0.10' },
  s5b: { mode: 'live', scale: 0.25, duration: 40, auto: true, autoLevel: 1.0, autoPattern: 'demo', label: '入力応答 scale 0.25（入力は最大）' },
  s6: { mode: 'live', scale: 0.25, duration: 25, fault: { at: 8, for: 4 }, auto: true, autoLevel: 1.0, autoPattern: 'forward', label: 'IMU 異常の擬似注入（歩行中）' },
};

const STEPS = [
  { id: 's0', title: '0. 事前確認（電源・サーボ応答）', widget: 'ping', todo: [
    '5V 4A アダプタを 131227 #1 の DC ジャックへ。Pololu の micro-USB は Pi から抜いたまま、12V は厳禁',
    '「サーボ応答チェック」で 14 台すべて応答・電圧 4.5V 以上を確認',
  ] },
  { id: 's1', title: '1. ドライラン（サーボ駆動なし）', widget: 'run', todo: [
    'サーボにトルクは入りません。IMU・関節読み取り・ONNX・リモコン入力を実機で通すだけ',
    '「自動入力」にチェックが入っていれば、開始するだけで 前進→後退→左→右→左旋回→右旋回 の入力が順に送られます（強さは画面リモコンのスライダー）。手動で試したいときはチェックを外し、開始してから画面リモコンのボタンを押し続けてください',
    '※ トルク OFF のままなので、出力の大きさ自体は参考値（機体が初期姿勢でないため）',
  ] },
  { id: 's2', title: '2. 安全設定の確認', widget: 'params', todo: [
    '各ライブ実行は、初期姿勢 ± max_offset と 1 周期あたり max_step に目標を丸めます（Pi 側で強制）',
    '初期値は小さめ。変えるのは吊るしテストを一通り終えたあとで十分',
  ] },
  { id: 's3', title: '3. 吊り下げの確認（ライブ実行の鍵）', widget: 'gate', todo: [
    '全部チェックするまで、以降のライブ実行ボタンは押せません',
  ] },
  { id: 's4', title: '4. 静止確認（ライブ・scale 0.05・入力なし）', widget: 'run', todo: [
    '開始すると脚が初期姿勢（しゃがみ）へ移る。15 秒、異音・発熱・逆回転・暴れがないか見る。入力がなくても、その場で足踏みする小さな動き（約 1.9 回/秒）が出るのは正常（歩行リズムの位相が止まらない仕様）',
    '電源アダプタが落ちる／Pi が再起動する場合はすぐ停止して記録',
  ] },
  { id: 's5', title: '5. 入力応答と関節の向き（scale 0.10 → 0.25）', widget: 'run2', todo: [
    'scale 0.10 では動きが 1〜2° と小さく、見えにくいのが正常です。scale 0.25（入力は最大）の方で応答を見ます。「自動入力」で 前進→後退→左→右→左旋回→右旋回 が順に送られるので、どの時間にどの脚が動くかを見てください。問題なければ 0.25',
    '関節ごとの向きの表は、吊り下げでは目視で判定できないので任意です（未確認のままで構いません）。入力への応答は、実行後に数値で判定します',
  ] },
  { id: 's6', title: '6. IMU 異常時の保持（擬似注入）', widget: 'run', todo: [
    '前進入力で歩き続けている最中の、開始 8 秒後から 4 秒間、IMU が異常という扱いにします。その間、脚がその姿勢で止まり、トルクが入ったまま（ぐにゃっと脱力しない）こと、復帰後に歩きが再開することを目視',
    '自動判定: 異常の直前は動いていた／異常中は目標が完全に固定／異常中に方策が呼ばれない／復帰後に動きが再開',
  ] },
  { id: 's7', title: '7. まとめ', widget: 'summary', todo: [] },
];

// ---------------------------------------------------------------- 状態
let rec = null;            // 記録（サーバーの current.json）
let status = null;         // /api/hang/status
let saveTimer = null;
const $ = (sel, root = document) => root.querySelector(sel);
const esc = (s) => String(s ?? '').replace(/[&<>"']/g, (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;' }[c]));
const fmt = (v, d = 1) => (v === null || v === undefined || Number.isNaN(v) ? '–' : Number(v).toFixed(d));
const now = () => new Date().toLocaleString('ja-JP', { hour12: false });

function newRecord() {
  return {
    version: 1, created: now(), baseline_run_id: null,
    params: { ...DEFAULT_PARAMS }, checks: {}, steps: {}, joints: {}, runs: [], measure: {}, final_note: '',
  };
}
const stepState = (id) => (rec.steps[id] ||= { result: '', note: '' });
const gateOk = () => HANG_CHECKS.every(([k]) => rec.checks[k]);

async function api(path, opts) {
  const r = await fetch(path, { cache: 'no-store', ...opts });
  let body = {};
  try { body = await r.json(); } catch (e) { body = { ok: false, error: `応答を解釈できません (HTTP ${r.status})` }; }
  return body;
}
const post = (path, data) => api(path, { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(data || {}) });

// ---------------------------------------------------------------- 記録の保存
function touch() {
  $('#save-pill').textContent = '保存待ち…';
  clearTimeout(saveTimer);
  saveTimer = setTimeout(saveNow, 700);
}
async function saveNow() {
  try {
    const res = await post('/api/hang/record', { record: rec });
    $('#save-pill').textContent = res.ok ? `保存済み ${res.saved_at.slice(11)}` : `⚠ 保存失敗: ${res.error}`;
  } catch (e) {
    $('#save-pill').textContent = `⚠ 保存失敗: ${e}`;
  }
}

// ---------------------------------------------------------------- 自動判定
function criteria(step, s) {
  const out = [];
  const add = (label, ok, detail) => out.push({ label, ok, detail });
  const n = s.cycles || 0;
  const live = s.mode === 'live';
  add('異常終了していない', !s.error, s.error || s.stop_reason);
  if (live) add('終了時にトルク OFF できた', s.torque_off_ok === true, String(s.torque_off_ok));
  add('出力が有限（NaN/inf なし）', s.nonfinite === 0 && s.action_abs_max !== null, `最大|a|=${fmt(s.action_abs_max, 2)}`);
  add('ループ p99 ≤ 25ms（目標 20ms）', s.loop_ms.p99 !== null && s.loop_ms.p99 <= 25,
    `p50 ${fmt(s.loop_ms.p50)} / p99 ${fmt(s.loop_ms.p99)} / max ${fmt(s.loop_ms.max)} ms`);
  add('25ms 超の周期が 2% 以下', n > 0 && s.over_budget_cycles / n <= 0.02, `${s.over_budget_cycles} / ${n} 周期`);
  add('推論 p99 ≤ 5ms', s.infer_ms.p99 !== null && s.infer_ms.p99 <= 5, `p50 ${fmt(s.infer_ms.p50, 2)} / p99 ${fmt(s.infer_ms.p99, 2)} ms`);
  add('出力が ±1 に張り付かない（5% 未満）', s.action_saturated_frac !== null && s.action_saturated_frac < 0.05, `${fmt((s.action_saturated_frac || 0) * 100)}%`);
  if (step !== 's6') add('IMU の実際の異常が 0 回', s.imu.unhealthy_real_calls === 0, `${s.imu.unhealthy_real_calls} 回`);
  if (live) {
    add('目標の丸め（ガード）が 5% 以下', n > 0 && s.clipped_cycles / n <= 0.05, `${s.clipped_cycles} / ${n} 周期`);
    const worst = Math.max(...s.max_track_err_deg);
    add('目標と実測の差が 25° 以下', worst <= 25, `最大 ${fmt(worst)}°`);
  }
  if (['s1', 's5a', 's5b'].includes(step)) {
    const cmd = Math.max(...s.cmd_abs_max.slice(0, 3));
    add('リモコン入力が届いた', cmd > 0.05 ? true : null, cmd > 0.05 ? `最大 |cmd|=${fmt(cmd, 2)}` : '入力なし（「自動入力」にチェックを入れて再実行）');
  }
  if (step === 's6') {
    const p = s.params;
    add('異常を注入できた', s.imu.fault_injected_calls > 0, `${s.imu.fault_injected_calls} 回`);
    add('異常中に方策が呼ばれない（境界の 2 回は許容）', s.imu.infer_calls_in_fault <= 2, `${s.imu.infer_calls_in_fault} 回`);
    const need = Math.floor(0.8 * (p.imu_fault_for || 0) * CONTROL_HZ);
    add('異常中も目標を送り続けた', s.imu.hold_sends >= need, `${s.imu.hold_sends} 回（${need} 以上）`);
    const fc = s.fault_check;
    if (fc) {
      add('異常の直前は動いていた（目標の揺れ幅 1° 以上）', fc.pre_std_deg !== null && fc.pre_std_deg >= 1, `${fmt(fc.pre_std_deg, 2)}°`);
      add('異常中は目標が完全に固定（変化 0.05° 未満）', fc.during_range_deg !== null && fc.during_range_deg < 0.05, `${fmt(fc.during_range_deg, 3)}°`);
      add('復帰後に動きが再開（揺れ幅 1° 以上）', fc.post_std_deg !== null && fc.post_std_deg >= 1, `${fmt(fc.post_std_deg, 2)}°`);
    }
  }
  return out;
}
const critBadge = (ok) => (ok === true ? '<span class="ok-t">✔</span>' : ok === false ? '<span class="ng-t">✘</span>' : '<span class="na-t">–</span>');
const verdict = (list) => (list.some((c) => c.ok === false) ? 'fail' : list.some((c) => c.ok === null) ? 'check' : 'pass');

function renderCriteria(step, s) {
  const list = criteria(step, s);
  const v = verdict(list);
  const pill = v === 'pass' ? '<span class="pill ok">自動判定: すべて合格</span>'
    : v === 'fail' ? '<span class="pill err">自動判定: 不合格あり</span>' : '<span class="pill warn">自動判定: 要確認</span>';
  const rows = list.map((c) => `<tr><td>${critBadge(c.ok)}</td><td>${esc(c.label)}</td><td class="muted">${esc(c.detail)}</td></tr>`).join('');
  return `${pill} <span class="muted">run ${esc(s.run_id)} · ${s.cycles} 周期 · ${esc(s.stop_reason)}</span>
    <div class="scroll-x"><table><tbody>${rows}</tbody></table></div>`;
}

function latestRun(step) {
  return [...rec.runs].reverse().find((r) => r.step === step) || null;
}

// ---------------------------------------------------------------- 画面の組み立て
function runPanelHtml(step) {
  const c = RUNS[step];
  const fault = c.fault
    ? `<label>異常開始 <input type="number" name="fault_at" value="${c.fault.at}" step="1" min="0"> 秒</label>
       <label>継続 <input type="number" name="fault_for" value="${c.fault.for}" step="0.5" min="0.5"> 秒</label>` : '';
  return `<div class="run" id="run-${step}">
    <div class="row"><b>${esc(c.label)}</b> <span class="pill ${c.mode === 'live' ? 'warn' : ''}">${c.mode === 'live' ? 'ライブ（サーボ駆動）' : 'ドライ'}</span></div>
    <div class="row">
      <label>scale <input type="number" name="scale" value="${c.scale}" step="0.01" min="0.01" max="0.3"></label>
      <label>時間 <input type="number" name="duration" value="${c.duration}" step="5" min="3" max="${c.mode === 'live' ? 90 : 120}"> 秒</label>
      ${fault}
      ${c.auto ? `<label title="開始後、無入力 3 秒 → 前進 4 → 後退 4 → 左 3 → 右 3 → 左旋回 3 → 右旋回 3（各間は 2 秒の無入力）。合計 約 38 秒"><input type="checkbox" name="auto" checked> 自動入力（約 38 秒）</label>` : ''}
      <button class="btn primary" data-act="start" data-step="${step}">▶ 開始</button>
      <button class="btn" data-act="stop">■ 停止</button>
    </div>
    <div class="run-msg muted"></div>
    <div class="run-out"></div>
  </div>`;
}

function widgetHtml(step) {
  switch (step.widget) {
    case 'ping':
      return `<div class="row"><button class="btn primary" data-act="ping">サーボ応答チェック（読み取りのみ）</button><span id="ping-msg" class="muted"></span></div>
        <div id="ping-out" class="scroll-x"></div>
        <div class="row">${[['p_power', '5V 4A アダプタのみ接続（12V なし）'], ['p_pololu', 'Pololu の micro-USB は Pi から抜いてある']]
          .map(([k, t]) => `<label class="chk"><input type="checkbox" data-check="${k}"> ${t}</label>`).join('')}</div>`;
    case 'run': return runPanelHtml(step.id);
    case 'run2': return runPanelHtml('s5a') + runPanelHtml('s5b') + jointTableHtml();
    case 'params':
      return `<div class="row">
        <label>kp <input type="number" data-param="kp" min="4" max="30" step="1"> （4〜30。小さいほどやわらかい）</label>
        <label>max_step <input type="number" data-param="max_step" min="0.005" max="0.08" step="0.005"> rad/周期</label>
        <label>max_offset <input type="number" data-param="max_offset" min="0.1" max="0.8" step="0.05"> rad</label></div>
        <p class="muted">scale と時間は各実行パネルで指定します。値はサーバー側でも上限を検査します。</p>`;
    case 'gate':
      return HANG_CHECKS.map(([k, t]) => `<label class="chk"><input type="checkbox" data-check="${k}"> ${esc(t)}</label>`).join('')
        + '<div id="gate-pill"></div>';
    case 'summary': return '<div id="summary-out"></div>';
    default: return '';
  }
}

function jointTableHtml() {
  const rows = JOINTS.map(([name, id]) => `<tr><td>${esc(name)}</td><td>${id}</td>
    <td class="jmax" data-j="${name}">–</td>
    <td><select data-joint="${name}">${DIR_OPTIONS.map(([v, l]) => `<option value="${v}">${l}</option>`).join('')}</select></td></tr>`).join('');
  return `<h2 style="margin-top:12px">関節ごとの向き（目視）</h2>
    <div class="scroll-x"><table><thead><tr><th>関節</th><th>ID</th><th>最大ずれ(初期姿勢から) / 追従誤差</th><th>結果</th></tr></thead><tbody>${rows}</tbody></table></div>`;
}

function buildSteps() {
  $('#steps').innerHTML = STEPS.map((st) => `<div class="card" id="card-${st.id}">
      <h2>${esc(st.title)} <span class="pill" data-pill="${st.id}"></span></h2>
      ${st.todo.length ? `<ul class="todo">${st.todo.map((t) => `<li>${esc(t)}</li>`).join('')}</ul>` : ''}
      ${widgetHtml(st)}
      ${st.id === 's7' ? '' : `<div class="res">結果:
        ${Object.entries(RESULT_LABELS).map(([v, l]) => `<label><input type="radio" name="res-${st.id}" value="${v}" data-res="${st.id}"> ${l}</label>`).join('')}</div>
        <textarea placeholder="メモ（気づいたこと・数値・写真の場所など）" data-note="${st.id}"></textarea>`}
    </div>`).join('');
}

function bindInputs() {
  document.querySelectorAll('[data-check]').forEach((el) => {
    el.checked = !!rec.checks[el.dataset.check];
    el.addEventListener('change', () => { rec.checks[el.dataset.check] = el.checked; touch(); refresh(); });
  });
  document.querySelectorAll('[data-param]').forEach((el) => {
    el.value = rec.params[el.dataset.param];
    el.addEventListener('change', () => { rec.params[el.dataset.param] = Number(el.value); touch(); });
  });
  document.querySelectorAll('[data-res]').forEach((el) => {
    el.checked = stepState(el.dataset.res).result === el.value;
    el.addEventListener('change', () => { stepState(el.dataset.res).result = el.value; touch(); refresh(); });
  });
  document.querySelectorAll('[data-note]').forEach((el) => {
    el.value = stepState(el.dataset.note).note;
    el.addEventListener('input', () => { stepState(el.dataset.note).note = el.value; touch(); });
  });
  document.querySelectorAll('[data-joint]').forEach((el) => {
    el.value = (rec.joints[el.dataset.joint] || {}).dir || '';
    el.addEventListener('change', () => { rec.joints[el.dataset.joint] = { dir: el.value }; touch(); });
  });
}

// ---------------------------------------------------------------- 画面の更新
function refresh() {
  const running = !!(status && status.running);
  const batchBtn = $('#batch-start');
  if (batchBtn) {
    const batchRunning = !!(batchState && batchState.state === 'running');
    batchBtn.disabled = running || batchRunning || !$('#batch-confirm').checked;
    $('#batch-rehearsal').disabled = running || batchRunning;
  }
  const gate = gateOk();
  document.querySelectorAll('[data-act=start]').forEach((b) => {
    const live = RUNS[b.dataset.step].mode === 'live';
    b.disabled = running || (live && !gate);
    b.title = running ? '実行中' : live && !gate ? '「3. 吊り下げの確認」を全てチェックしてください' : '';
  });
  STEPS.forEach((st) => {
    const r = stepState(st.id).result;
    const pill = $(`[data-pill=${st.id}]`);
    if (pill) { pill.textContent = r ? RESULT_LABELS[r] : ''; pill.className = `pill ${r === 'pass' ? 'ok' : r === 'fail' ? 'err' : ''}`; }
    const card = $(`#card-${st.id}`);
    card.classList.toggle('done-pass', r === 'pass');
    card.classList.toggle('done-fail', r === 'fail');
  });
  const gp = $('#gate-pill');
  if (gp) gp.innerHTML = gate ? '<span class="pill ok">✔ 吊り下げ確認 完了 — ライブ実行できます</span>' : '<span class="pill warn">未完了 — ライブ実行は押せません</span>';
  Object.keys(RUNS).forEach((step) => {
    const r = latestRun(step);
    const out = $(`#run-${step} .run-out`);
    if (out) out.innerHTML = r ? renderCriteria(step, r.summary) : '<span class="muted">まだ実行していません</span>';
  });
  renderJointExtras();
  renderSummary();
}

function renderJointExtras() {
  const runs = ['s5b', 's5a'].map(latestRun).filter(Boolean);
  const s = runs.length ? runs[0].summary : null;
  document.querySelectorAll('.jmax').forEach((td) => {
    const i = JOINTS.findIndex(([n]) => n === td.dataset.j);
    td.textContent = s ? `${fmt(s.max_offset_deg[i])}° / ${fmt(s.max_track_err_deg[i])}°` : '–';
  });
}

function renderStatus() {
  const body = $('#status-body');
  const pill = $('#run-pill');
  if (!status || !status.ok) {
    pill.className = 'pill err'; pill.textContent = 'Pi に接続できません';
    body.textContent = status ? status.error : '取得できません';
    return;
  }
  pill.className = `pill ${status.running ? 'run' : 'ok'}`;
  pill.textContent = status.running ? '実行中' : '待機中';
  const svc = (n, v) => `<span class="pill ${v === 'active' ? 'ok' : ''}">${n}: ${esc(v)}</span>`;
  body.innerHTML = [svc('openduck-gamepad', status.gamepad_service),
    `<span class="pill ${status.gamepad_device ? 'ok' : 'err'}">仮想ゲームパッド: ${status.gamepad_device ? 'あり' : 'なし'}</span>`,
    `<span class="pill ${status.walk_service === 'active' ? 'err' : 'ok'}">openduck-walk: ${esc(status.walk_service)}${status.walk_service === 'active' ? '（先に止める）' : ''}</span>`].join(' ');
  const sd = status.sender;
  if (sd) {
    body.innerHTML += ` <span class="pill ${sd.running ? 'ok' : ''}">画面リモコン送信: ${sd.running ? '動作中' : '停止中'}</span>`;
    const padState = $('#pad-state');
    if (padState) padState.textContent = sd.running ? `送信中: ${sd.last}` : '送信は実行開始かボタン操作で自動的に始まります';
  }
  const log = $('#status-log');
  const atBottom = log.scrollTop + log.clientHeight >= log.scrollHeight - 8;
  log.textContent = (status.log || []).slice(-30).join('\n');
  if (atBottom) log.scrollTop = log.scrollHeight;
}

// 終わった実行を記録に取り込む（このテストの開始より前の実行は baseline で除外）
function absorbLastRun() {
  const last = status && status.last;
  if (!last || status.running || !rec) return false;
  if (rec.baseline_run_id === null) { rec.baseline_run_id = last.run_id; touch(); return false; }
  if (!RUNS[last.step]) return false; // リハーサル・動作確認の実行は記録に入れない
  if (last.run_id === rec.baseline_run_id || rec.runs.some((r) => r.run_id === last.run_id)) return false;
  rec.runs.push({ run_id: last.run_id, step: last.step, mode: last.mode, summary: last });
  touch();
  return true;
}

async function poll() {
  const wasRunning = !!(status && status.running);
  try {
    const next = await api(wasRunning ? '/api/hang/status?light=1' : '/api/hang/status');
    // 軽い問い合わせ（実行中）は一部の項目しか返さないので、前回の値に重ねる
    status = next.light && wasRunning ? { ...status, ...next } : next;
    if (next.light && !next.running) status = await api('/api/hang/status'); // 終わったら詳細を取り直す
  } catch (e) { status = { ok: false, error: String(e) }; }
  if (rec && status.ok && rec.baseline_run_id === null && !status.last) { rec.baseline_run_id = ''; touch(); }
  renderStatus();
  if (status.quiet) {
    // 測定のため、サーバーは終了予定まで Pi に問い合わせない
    const left = Math.max(0, Math.ceil(status.until - Date.now() / 1000));
    setRunMsg(status.step, `実行中（測定のため状態確認を止めています）。約 ${left} 秒後に結果を取り込みます。🛑 でいつでも止められます`);
  }
  const changed = absorbLastRun();
  refresh();
  if (changed) setRunMsg(null, '');
  setTimeout(poll, status && status.running ? 2000 : 3000);
}

function setRunMsg(step, text, isErr) {
  document.querySelectorAll('.run-msg').forEach((el) => { el.textContent = ''; el.className = 'run-msg muted'; });
  if (!step || !text) return;
  const el = $(`#run-${step} .run-msg`);
  el.textContent = text; el.className = `run-msg ${isErr ? 'ng-t' : 'muted'}`;
}

// ---------------------------------------------------------------- 操作
async function startRun(step) {
  const c = RUNS[step];
  const root = $(`#run-${step}`);
  const val = (n) => Number($(`[name=${n}]`, root).value);
  const body = { mode: c.mode, step, duration: val('duration'), action_scale: val('scale'),
    kp: rec.params.kp, max_step: rec.params.max_step, max_offset: rec.params.max_offset };
  if (c.auto) { body.auto_input = $('[name=auto]', root).checked; body.pad_level = c.autoLevel ?? Number($('#pad-level').value); body.auto_pattern = c.autoPattern || 'demo'; }
  if (c.fault) { body.imu_fault_at = val('fault_at'); body.imu_fault_for = val('fault_for'); }
  if (c.mode === 'live') {
    if (!gateOk()) { setRunMsg(step, '「3. 吊り下げの確認」を全てチェックしてください', true); return; }
    if (!confirm(`脚が動きます。足は床から浮いていますか？\n\nscale ${body.action_scale} / ${body.duration} 秒 / 開始すると脚がしゃがみます。`)) return;
    body.confirm_hanging = true;
  }
  setRunMsg(step, '起動中…（ランナー配置と起動確認に 3〜4 秒）');
  const res = await post('/api/hang/start', body);
  if (!res.ok) { setRunMsg(step, `開始できません: ${res.error}${res.log ? '\n' + res.log : ''}`, true); return; }
  setRunMsg(step, '実行中。右上の 🛑 でいつでも止められます');
  status = res.status; renderStatus(); refresh();
}

async function stopRun() {
  const res = await post('/api/hang/stop');
  $('#save-pill').textContent = res.ok ? `停止: ${(res.steps || []).join(' → ') || '実行中ではありません'}` : `⚠ 停止失敗: ${res.error}`;
}

async function emergency() {
  $('#estop').disabled = true;
  try {
    const stop = await post('/api/hang/stop');
    const off = await post('/api/calib/torque_off');
    $('#save-pill').textContent = `緊急停止: ランナー ${stop.ok ? '停止' : 'NG(' + stop.error + ')'} / トルクOFF ${off.ok ? 'OK' : 'NG(' + off.error + ')'}`;
    if (!stop.ok || !off.ok) alert('停止に失敗した可能性があります。アダプタを抜く／電源スイッチを切ってください。');
  } finally { $('#estop').disabled = false; }
}

async function pingServos() {
  $('#ping-msg').textContent = '読み取り中…';
  const res = await api('/api/servo/ping');
  if (!res.ok) { $('#ping-msg').textContent = `失敗: ${res.error}`; return; }
  const byId = res.servos;
  const rows = JOINTS.map(([name, id]) => {
    const s = byId[String(id)] || { ok: false };
    return `<tr><td>${esc(name)}</td><td>${id}</td><td class="${s.ok ? 'ok' : 'ng'}">${s.ok ? '応答' : '無応答'}</td>
      <td>${s.ok ? s.volt + ' V' : '–'}</td><td>${s.ok ? s.temp + ' ℃' : '–'}</td></tr>`;
  }).join('');
  $('#ping-out').innerHTML = `<table><thead><tr><th>関節</th><th>ID</th><th>応答</th><th>電圧</th><th>温度</th></tr></thead><tbody>${rows}</tbody></table>`;
  const all = JOINTS.map(([, id]) => byId[String(id)]);
  const okAll = all.every((s) => s && s.ok);
  const minV = Math.min(...all.filter((s) => s && s.ok).map((s) => s.volt));
  $('#ping-msg').textContent = okAll && minV >= 4.5 ? `✔ 14/14 応答・最低 ${minV} V` : `⚠ 要確認（応答 ${all.filter((s) => s && s.ok).length}/14・最低 ${Number.isFinite(minV) ? minV : '–'} V）`;
  $('#ping-msg').className = okAll && minV >= 4.5 ? 'ok-t' : 'ng-t';
}

// ---------------------------------------------------------------- まとめ
function makeMarkdown() {
  const lines = [`## 吊るしテスト記録（開始 ${rec.created}）`, '',
    `- 設定: kp ${rec.params.kp} / max_step ${rec.params.max_step} rad/周期 / max_offset ${rec.params.max_offset} rad`, '',
    '| ステップ | 結果 | メモ |', '|---|---|---|'];
  STEPS.filter((s) => s.id !== 's7').forEach((s) => {
    const st = stepState(s.id);
    lines.push(`| ${s.title} | ${RESULT_LABELS[st.result]} | ${(st.note || '').replace(/\n/g, ' ').replace(/\|/g, '/')} |`);
  });
  lines.push('', '### 実行', '', '| run | step | mode | scale | 周期 | ループp99(ms) | 最大追従誤差(°) | 自動判定 | 終了理由 |', '|---|---|---|---|---|---|---|---|---|');
  rec.runs.forEach((r) => {
    const s = r.summary;
    const v = verdict(criteria(r.step, s));
    lines.push(`| ${r.run_id} | ${r.step} | ${r.mode} | ${s.params.action_scale} | ${s.cycles} | ${fmt(s.loop_ms.p99)} | ${fmt(Math.max(...s.max_track_err_deg))} | ${v} | ${s.stop_reason} |`);
  });
  lines.push('', '### 関節の向き', '', '| 関節 | 結果 |', '|---|---|');
  JOINTS.forEach(([n]) => lines.push(`| ${n} | ${(DIR_OPTIONS.find(([v]) => v === (rec.joints[n] || {}).dir) || DIR_OPTIONS[0])[1]} |`));
  if (rec.feet) lines.push('', '### 足裏スイッチ', '', `- 左: ${rec.feet.left}`, `- 右: ${rec.feet.right}`);
  if (rec.final_note) lines.push('', '### 総括', '', rec.final_note);
  return lines.join('\n');
}

function renderSummary() {
  const el = $('#summary-out');
  if (!el || el.dataset.ready) return;
  el.dataset.ready = '1';
  el.innerHTML = `<p class="muted">各ステップの結果とメモ、実行の数値、関節の向きを Markdown にまとめます（handoff 書へ貼れます）。</p>
    <label class="muted">総括メモ</label><textarea id="final-note"></textarea>
    <div class="row"><button class="btn primary" data-act="copy">Markdown をコピー</button>
    <button class="btn" data-act="download">JSON を保存</button>
    <button class="btn" data-act="new">新しいテストを始める（今の記録をアーカイブ）</button><span id="sum-msg" class="muted"></span></div>
    <pre id="md-preview" style="max-height:260px;overflow:auto"></pre>`;
  $('#final-note').value = rec.final_note;
  $('#final-note').addEventListener('input', (e) => { rec.final_note = e.target.value; touch(); updatePreview(); });
  updatePreview();
}
function updatePreview() { const p = $('#md-preview'); if (p) p.textContent = makeMarkdown(); }

async function copyMarkdown() {
  const text = makeMarkdown();
  try { await navigator.clipboard.writeText(text); $('#sum-msg').textContent = 'コピーしました'; }
  catch (e) { const t = $('#md-preview'); const r = document.createRange(); r.selectNodeContents(t); getSelection().removeAllRanges(); getSelection().addRange(r); $('#sum-msg').textContent = '選択しました。Ctrl+C でコピーしてください'; }
}
function downloadJson() {
  const a = document.createElement('a');
  a.href = URL.createObjectURL(new Blob([JSON.stringify(rec, null, 1)], { type: 'application/json' }));
  a.download = `hang-test-${Date.now()}.json`; a.click();
}
async function startNew() {
  if (!confirm('今の記録をアーカイブして、空の記録で始めます。よろしいですか？')) return;
  const res = await post('/api/hang/record/new');
  if (!res.ok) { alert(`失敗: ${res.error}`); return; }
  location.reload();
}

// ---------------------------------------------------------------- 起動
document.addEventListener('click', (e) => {
  const b = e.target.closest('[data-act]');
  if (!b) return;
  const act = b.dataset.act;
  if (act === 'start') startRun(b.dataset.step);
  else if (act === 'stop') stopRun();
  else if (act === 'ping') pingServos();
  else if (act === 'feet-toggle') feetToggle();
  else if (act === 'batch-start') batchStart(false);
  else if (act === 'batch-rehearsal') batchStart(true);
  else if (act === 'copy') copyMarkdown();
  else if (act === 'download') downloadJson();
  else if (act === 'new') startNew();
});
$('#estop').addEventListener('click', emergency);
setInterval(() => { if (rec) updatePreview(); }, 2000);




// ---------------------------------------------------------------- 足裏スイッチの手動確認
let feetOn = false;
const feetSeen = { left: new Set(), right: new Set() };
const feetEdges = { left: 0, right: 0 };

function feetVerdict(side) {
  const seen = feetSeen[side];
  if (seen.has(true) && seen.has(false)) return ['ok', '正常（接触と離の両方に変化した）'];
  if (seen.has(true)) return ['ng', '常に「接触」のまま — スイッチが押されたまま、または配線の短絡の疑い（脚の下に物がないか確認）'];
  if (seen.has(false)) return ['unk', 'まだ「離」のみ — 指で押して離してください。押しても変わらなければ断線・接続不良の疑い'];
  return ['unk', '未読み取り'];
}

function renderFeet(cur) {
  const box = (side, label) => {
    const [cls, msg] = feetVerdict(side);
    const on = cur ? cur[side] : null;
    return `<div style="flex:1;min-width:220px;border:1px solid var(--border);border-radius:10px;padding:8px 12px">
      <b>${label}</b> <span class="pill ${on ? 'warn' : ''}">${on === null ? '–' : on ? '接触' : '離'}</span>
      <div class="muted">変化 ${feetEdges[side]} 回</div><div class="${cls === 'ok' ? 'ok-t' : cls === 'ng' ? 'ng-t' : 'muted'}">${esc(msg)}</div></div>`;
  };
  $('#feet-out').innerHTML = box('left', '左足') + box('right', '右足');
}

async function feetLoop() {
  while (feetOn) {
    const r = await api('/api/hang/feet');
    if (!r.ok) { $('#feet-msg').textContent = `読み取れません: ${r.error}`; feetOn = false; break; }
    $('#feet-msg').textContent = '読み取り中（押して・離してください）';
    feetEdges.left += r.left_edges; feetEdges.right += r.right_edges;
    ['left', 'right'].forEach((k) => feetSeen[k].add(r[k]));
    // 1 秒の間に変化した場合は、両方の状態を経由している
    if (r.left_edges > 0) { feetSeen.left.add(true); feetSeen.left.add(false); }
    if (r.right_edges > 0) { feetSeen.right.add(true); feetSeen.right.add(false); }
    renderFeet(r);
  }
  $('#feet-toggle').textContent = '確認を開始';
  if (rec) { rec.feet = { left: feetVerdict('left')[1], right: feetVerdict('right')[1], at: now() }; touch(); }
}

function feetToggle() {
  if (feetOn) { feetOn = false; return; }
  feetSeen.left.clear(); feetSeen.right.clear(); feetEdges.left = 0; feetEdges.right = 0;
  feetOn = true; $('#feet-toggle').textContent = '確認を終了'; feetLoop();
}

// ---------------------------------------------------------------- 最終テスト（一括実行）
// 事前確認 → 入力応答（scale 0.25・入力最大）→ IMU 異常の擬似注入 を、サーバーが順に自動で実行する。
let batchState = null;

function setupBatch() {
  $('#batch-confirm').addEventListener('change', refresh);
}

async function batchStart(rehearsal) {
  if (!rehearsal && !$('#batch-confirm').checked) return;
  if (!rehearsal) { HANG_CHECKS.forEach(([k]) => { rec.checks[k] = true; }); touch(); }
  const res = await post('/api/hang/batch/start', { rehearsal, confirm_hanging: !rehearsal,
    kp: rec.params.kp, max_step: rec.params.max_step, max_offset: rec.params.max_offset });
  if (!res.ok) { $('#batch-msg').textContent = `開始できません: ${res.error}`; return; }
  $('#batch-msg').textContent = '';
  pollBatch();
}

function absorbBatch() {
  let changed = false;
  (batchState.summaries || []).forEach((s) => {
    if (RUNS[s.step] && !rec.runs.some((r) => r.run_id === s.run_id)) {
      rec.runs.push({ run_id: s.run_id, step: s.step, mode: s.mode, summary: s });
      changed = true;
    }
  });
  if (changed) { touch(); refresh(); }
}

function renderBatch() {
  const b = batchState;
  const pill = { idle: ['', '待機中'], running: ['run', '実行中'], done: ['ok', '完了'], aborted: ['warn', '中断'], error: ['err', 'エラー'] }[b.state] || ['', b.state];
  const runs = (b.summaries || []).map((s) => {
    const step = s.step.replace(/^rh-/, '');
    return `<h3 style="margin:10px 0 2px;font-size:.95rem">${esc(s.step)}（${esc(s.mode)}・scale ${s.params.action_scale}）</h3>${renderCriteria(step, s)}`;
  }).join('');
  const snaps = (b.snapshots || []).map((n) => `<tr><td>${esc(n.label)}</td><td>${esc(n.at)}</td><td>${n.servos_ok}/14</td>
    <td>${fmt(n.volt_min)} V</td><td>${n.temp_max ?? '–'} ℃</td>
    <td class="${n.pi_throttled === '0x0' ? 'ok' : 'ng'}">${esc(n.pi_throttled ?? '–')}</td><td>${esc(n.pi_temp ?? '–')} ℃</td><td>${esc(n.feet ?? '–')}</td></tr>`).join('');
  $('#batch-out').innerHTML = `<div class="row"><span class="pill ${pill[0]}">${pill[1]}</span> <b>${esc(b.phase)}</b>${b.rehearsal ? ' <span class="pill warn">リハーサル（サーボは動かしていません）</span>' : b.state !== 'idle' ? ' <span class="pill err">実機を動かしました</span>' : ''}</div>
    ${b.error ? `<div class="callout danger">${esc(b.error)}</div>` : ''}
    ${snaps ? `<div class="scroll-x"><table><thead><tr><th>時点</th><th>時刻</th><th>サーボ応答</th><th>最低電圧</th><th>最高温度</th><th>Pi 電源異常フラグ(0x0=正常)</th><th>Pi 温度</th><th>足裏</th></tr></thead><tbody>${snaps}</tbody></table></div>` : ''}
    ${runs}`;
}

async function pollBatch() {
  batchState = await api('/api/hang/batch');
  renderBatch();
  if (rec) absorbBatch();
  refresh();
  if (batchState.state === 'running') setTimeout(pollBatch, 1000);
}

// ---------------------------------------------------------------- 画面リモコン
// ボタンを押している間だけ 100ms ごとに入力を送る。離す／画面を離れる／タブが隠れると 0 に戻す。
// 送信が途切れてもサーバー側が 0.5 秒でニュートラルに戻す。
const PAD_VECTORS = { fwd: { ly: -1 }, back: { ly: 1 }, left: { lx: -1 }, right: { lx: 1 }, ccw: { rx: -1 }, cw: { rx: 1 } };
let padTimer = null;
let padVec = null;

const padLevel = () => Number($('#pad-level').value);
function padPayload(vec) {
  const k = padLevel();
  return { lx: (vec.lx || 0) * k, ly: (vec.ly || 0) * k, rx: (vec.rx || 0) * k };
}
function padRelease() {
  if (padTimer) { clearInterval(padTimer); padTimer = null; }
  padVec = null;
  document.querySelectorAll('[data-pad].held').forEach((b) => b.classList.remove('held'));
  post('/api/hang/pad', { lx: 0, ly: 0, rx: 0 });
}
function padHold(name, btn) {
  padRelease();
  padVec = PAD_VECTORS[name];
  btn.classList.add('held');
  const send = () => post('/api/hang/pad', padPayload(padVec));
  send();
  padTimer = setInterval(send, 100);
}
function setupPad() {
  const level = $('#pad-level');
  level.addEventListener('input', () => { $('#pad-level-v').textContent = Number(level.value).toFixed(1); });
  document.querySelectorAll('[data-pad]').forEach((b) => {
    b.addEventListener('pointerdown', (e) => { b.setPointerCapture(e.pointerId); padHold(b.dataset.pad, b); });
    ['pointerup', 'pointercancel', 'lostpointercapture'].forEach((ev) => b.addEventListener(ev, () => { if (padVec) padRelease(); }));
  });
  document.querySelectorAll('[data-pad-press]').forEach((b) => {
    b.addEventListener('click', () => post('/api/hang/pad', { press: b.dataset.padPress }));
  });
  $('#pad-zero').addEventListener('click', padRelease);
  window.addEventListener('blur', () => { if (padVec) padRelease(); });
  document.addEventListener('visibilitychange', () => { if (document.hidden && padVec) padRelease(); });
}

(async function init() {
  const res = await api('/api/hang/record');
  rec = res.ok && res.record && res.record.version ? res.record : newRecord();
  rec.params = { ...DEFAULT_PARAMS, ...rec.params };
  if (rec.defaults_version !== 2) { // 初期値を見直した（max_step 0.04 → 0.08）。古い初期値のまま保存されていたら更新する
    if (rec.params.max_step === 0.04) rec.params.max_step = DEFAULT_PARAMS.max_step;
    rec.defaults_version = 2;
  }
  setupPad();
  setupBatch();
  renderFeet(null);
  buildSteps();
  bindInputs();
  refresh();
  touch();
  poll();
  pollBatch();
})();
