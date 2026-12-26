// GUI for f1tenth_sym. Speaks docs/PROTOCOL.md v1 over WebSocket, or to sim.js in the preview.
(() => {
const $ = id => document.getElementById(id), el = (tag, props, ...kids) => { const e = Object.assign(document.createElement(tag), props); e.append(...kids); return e; };
const fix = (v, n) => v === null || v === undefined ? '–' : v.toFixed(n);
const deg = v => v === null || v === undefined ? '–' : `${Math.round(v * 180 / Math.PI)}°`;

// ---- saved settings ---------------------------------------------------
const cfg = { dot: 2, trail: 20, tele: 2, headup: false, colors: {}, size: [0.3, 0.3, 0.3], topics: 280, settings: 290, lang: 'en' };
try { Object.assign(cfg, JSON.parse(localStorage.getItem('f1tenth_sym'))); } catch { /* first visit */ }
const save = () => { try { localStorage.setItem('f1tenth_sym', JSON.stringify(cfg)); } catch { /* private mode */ } };

// ---- language: English in the code and in index.html, Korean from this table ----
const KO = {
  'Topics': '토픽', 'Search all topics': '전체 토픽 검색', 'Clear all': '모두 끄기', 'Resize the topic list': '토픽 목록 너비 조절', 'Resize the control panel': '조작 패널 너비 조절', 'Follow car': '차 따라가기', 'Fit map': '전체 보기', 'Set initial pose': '초기 위치 잡기', 'Zoom in': '확대', 'Zoom out': '축소',
  'Launch command': '실행 명령', 'Full stack running': '풀스택 실행', 'Break localization': '위치 추정 깨뜨리기', 'Preview, example algorithm': '미리보기, 예제 알고리즘', 'Connecting': '연결 중', 'Main view': '메인 화면', '2D map with the cars': '2D 지도와 차량', '3D map with the cars': '3D 지도와 차량', 'View': '보기', 'Zoom': '확대와 축소', 'Topic values': '토픽 값',
  'Steering': '조향', 'Current lap': '현재 랩', 'Last lap': '최근 랩', 'Best lap': '최고 랩', 'Speed over the last 20 seconds': '최근 20초 속도 그래프', 'Controls': '조작과 설정',
  'Start': '출발', 'Pause': '일시정지', 'Resume': '다시 시작', 'Reset': '초기화', 'Setup': '주행 설정', 'Map': '맵', 'Opponent car': '상대 차', 'Place on map': '맵에 놓기', 'My car': '내 차', 'Opponent': '상대 차',
  'Obstacles': '장애물', 'Obstacle size in metres': '장애물 크기 (m)', 'Remove all': '모두 삭제', 'Remove': '삭제', 'Manual drive': '직접 운전', 'Drive buttons': '운전 버튼', 'Speed': '속도',
  'Laps': '랩 기록', 'Move start line': '출발선 옮기기', 'Clear laps': '기록 삭제', 'Car state': '차 상태', 'Display': '화면 설정', 'Language': '언어', 'Keep car pointing up': '차가 항상 위를 보게', 'Driven path': '지나온 길', 'LiDAR point size': 'LiDAR 점 크기',
  'Driving state': '주행 상태', 'Sensors and map': '센서와 지도', 'Localization': '위치 추정', 'Perception': '인지', 'Planning': '경로 계획', 'Control': '제어', 'Other topics': '목록 밖 토픽',
  'Car position and speed': '내 차 위치, 속도', 'Opponent position and speed': '상대 차 위치, 속도', 'Driving mode': '주행 모드', 'Published by': '발행 노드', 'Where localization puts the car': '알고리즘이 믿는 차 위치', 'Command that reached the car': '차에 실제로 들어간 명령', 'Joystick': '조이스틱', 'Motor state, battery, faults': '모터 상태, 배터리, 오류', 'LiDAR points where localization places them': '위치 추정이 맞춘 LiDAR 점', 'Scan expected at the estimated position': '추정 위치에서 예상되는 스캔', 'Position guesses': '위치 후보(파티클)', 'Path localization has recorded': '위치 추정이 기록한 경로', 'Loop closures': '루프 클로저', 'Odometry': '오도메트리', 'Detected objects': '검출한 물체', 'Drive command': '주행 명령', 'Speed control': '속도 제어', 'Path': '경로',
  'Off from the true position': '실제 위치와 오차', 'LiDAR matches the map': 'LiDAR와 맵 일치', 'Position jumps': '위치 튐', '{0}, last {1} m': '{0}번, 마지막 {1} m', 'none running': '실행 중 아님', 'Localization stopped': '위치 추정 멈춤', 'Localization is wrong': '위치 추정이 틀림', 'LiDAR does not match the map': 'LiDAR와 맵이 안 맞음', 'Position jumped': '위치가 튐',
  'Contact and where it happened': '충돌 여부와 위치', 'Wheel odometry': '바퀴 기준 위치, 속도', 'VESC motor state': 'VESC 모터 상태', 'Turn rate and acceleration': '회전 속도, 가속도', 'Estimated car position': '추정한 차 위치', 'Position along the track (s, d)': '트랙 기준 s, d',
  'Detected opponent': '검출한 상대 차', 'Detected static obstacles': '검출한 고정 장애물', 'Confirmed static obstacles': '확정된 고정 장애물', 'Global path: line and waypoints': '글로벌 패스: 선과 웨이포인트', 'Track boundaries': '트랙 경계', 'Path being followed now': '지금 따라갈 경로', 'Avoidance path': '회피 경로', 'Target speed and steering': '목표 속도, 조향', 'Speed limit': '속도 제한', 'Gap to the car ahead': '앞차와 간격',
  'No match': '검색 결과 없음', 'Nothing is being published': '발행 중인 토픽 없음', 'Waiting for data': '수신 기다리는 중', '{0} on': '{0}개 켜짐', 'Turn off {0}': '{0} 끄기', 'All of {0}': '{0} 전부', 'Colour of {0}': '{0} 색', 'Obstacle {0}': '장애물 {0}',
  'Lost the server, reconnecting': '서버 연결 끊김, 다시 연결 중', 'Could not start the preview: {0}': '미리보기를 시작하지 못함: {0}', '{0} failed: {1}': '{0} 실패: {1}',
  'That spot touches a wall or is off the map. Pick free space.': '벽에 닿거나 맵 밖입니다. 빈 곳을 누르세요.', 'A car is in the way. Pick a spot away from it.': '차와 겹치는 자리입니다. 차에서 떨어진 곳을 누르세요.', 'An obstacle is in the way. Pick another spot.': '장애물과 겹치는 자리입니다. 다른 곳을 누르세요.', 'Obstacle sizes go from 0.05 to 5 m.': '장애물 크기는 0.05~5 m로 입력하세요.',
  'Loading the map': '맵 불러오는 중', 'Turn on the map in the topic list first.': '왼쪽 토픽에서 맵을 먼저 켜세요.',
  'Press on the start line, then drag in the driving direction.': '출발선 위치를 누르고 달리는 방향으로 끄세요.', 'Press where the car is, then drag towards its front. Doing this while driving can make the steering jump.': '차가 있는 곳을 누르고 앞쪽으로 끄세요. 달리는 중에 바꾸면 조향이 튈 수 있습니다.', 'Press where the car should be, then drag towards its front. The simulator moves the car there.': '차가 있을 곳을 누르고 앞쪽으로 끄세요. 시뮬에서는 차도 그 자리로 옮겨집니다.', 'Click to drop an obstacle, drag to turn it. Esc to finish.': '누른 자리에 장애물이 생깁니다. 끌면 방향이 돌아가고, Esc로 끝냅니다.', 'Press where the car goes, then drag towards its front.': '차를 놓을 곳을 누르고 앞쪽으로 끄세요.', 'Initial pose sent: x {0}, y {1}, {2}': '초기 위치 보냄: x {0}, y {1}, {2}', '3D does not work in this browser.': '이 브라우저에서는 3D를 쓸 수 없습니다.',
  'No finished laps yet': '완주한 랩 없음', 'Lap': '랩', 'Time': '시간', 'Contacts': '충돌', 'best': '최고', '{0} s': '{0}초',
  'Turn rate': '회전 속도', 'Slip angle': '미끄럼각', 'Contact': '충돌', 'touching': '충돌 중', 'none': '없음', 'Driven by': '명령', 'algorithm': '알고리즘', 'keyboard': '직접 운전', 'Position signal': '위치 수신', 'LiDAR signal': 'LiDAR 수신', 'LiDAR signal lost': 'LiDAR 신호 끊김', 'LiDAR without position': 'LiDAR만 수신, 위치 없음', 'LiDAR driver only': 'LiDAR 드라이버만 실행', 'No localization is running, so the map is hidden. This is what the LiDAR sees, with the front of the car up.': '위치 추정이 실행되지 않아 맵을 숨겼습니다. 차 앞쪽을 위로 두고 LiDAR가 보는 장면입니다.', 'No localization is running. This is what the LiDAR sees, with the front of the car up.': '위치 추정이 실행되지 않았습니다. 차 앞쪽을 위로 두고 LiDAR가 보는 장면입니다.', 'Drive command signal': '주행 명령 수신', 'none yet': '아직 없음', 'lost {0} s ago': '{0}초 전 끊김', 'OK': '정상', 'Simulator speed': '시뮬 속도', '{0}× real time': '실시간의 {0}배', 'Drive command rate': '주행 명령 주기', 'Turn on the car position topic to see this.': '차 위치 토픽을 켜면 표시됩니다.',
  'Target {0}': '목표 {0}', 'off': '꺼짐', 'reversing': '후진', 'the car has no angle sensor': '실제 조향각은 재는 센서 없음', 'line: command, the car has no angle sensor': '세로선 명령, 실제 각은 센서 없음', 'joystick': '조이스틱', 'algorithm, not confirmed': '알고리즘 (전달 확인 안 됨)', 'Battery': '배터리', 'Motor fault': '모터 오류', 'Speed signal': '속도 수신', 'Motor controller signal': 'VESC 수신', 'code {0}': '코드 {0}', 'voltage too high': '전압 높음', 'voltage too low': '전압 낮음', 'motor driver': '모터 드라이버', 'too much current': '과전류', 'controller too hot': 'VESC 과열', 'motor too hot': '모터 과열', 'bar: actual, line: target': '막대 실제, 세로선 목표',
  '20 s ago': '20초 전', 'now': '지금', 'Actual speed (m/s)': '실제 속도 (m/s)', 'Target speed': '목표 속도', '{0} s ago · actual {1}': '{0}초 전 · 실제 {1}', ' · target {0}': ' · 목표 {0}',
  'Waiting for the car': '차 신호 기다리는 중', 'Car signal lost': '차 신호 끊김', 'Watching': '관전 중', 'Check car state': '차 상태 확인 필요', 'Simulator paused': '시뮬 일시정지', 'Ready': '출발 대기', 'Simulator running': '시뮬 실행 중', 'Simulator too slow': '시뮬이 실시간보다 느림',
  'No position for {0} s. Showing the last one.': '위치 신호가 {0}초째 들어오지 않아 마지막 위치를 표시합니다.', 'Waiting for the car. Topics appear once the stack is running.': '차 신호를 기다리는 중입니다. 풀스택을 켜면 토픽 목록이 나타납니다.', 'Check a topic on the left to show it here.': '왼쪽에서 토픽을 체크하면 여기에 하나씩 나타납니다.',
};
const T = (en, ...a) => (cfg.lang === 'ko' && KO[en] || en).replace(/\{(\d)\}/g, (_, i) => a[i]);
const fixed = []; // every text and label written in index.html
(function walk(n) {
  if (n.nodeType === 3) { const t = n.data.trim(); if (KO[t]) fixed.push([v => { n.data = v; }, t]); return; }
  if (n.nodeType !== 1 || n.tagName === 'SCRIPT') return;
  for (const k of ['aria-label', 'placeholder']) { const t = n.getAttribute(k); if (KO[t]) fixed.push([v => n.setAttribute(k, v), t]); }
  n.childNodes.forEach(walk);
})(document.body);
function setLang(l) {
  cfg.lang = l; document.documentElement.lang = l; fixed.forEach(([put, t]) => put(T(t)));
  document.querySelectorAll('#lang button').forEach(b => b.setAttribute('aria-pressed', b.dataset.lang === l));
}

// ---- connection -------------------------------------------------------
let topicsAt = '', hello = null, mapInfo = null, grid = null, state = null, laps = null, topics = [], overlays = {}, connected = false, dirty = true;
let trail = [], trace = [], tool = null, drag = null, ghost = null, obstacles = [], values = {}, view = '2d', v3 = null;
const checked = new Set(); // topics the user turned on; empty at every start
let send = () => {};
function link(text, cls) { $('link').className = cls; $('link').lastChild.textContent = text; }
function connect() {
  const ws = new WebSocket(`${location.protocol === 'https:' ? 'wss' : 'ws'}://${location.host}/ws`);
  send = m => ws.readyState === 1 && ws.send(JSON.stringify(m));
  ws.onmessage = e => receive(JSON.parse(e.data));
  ws.onclose = () => { connected = false; link(T('Lost the server, reconnecting'), 'bad'); setTimeout(connect, 1000); };
}
const can = c => hello && hello.commands.includes(c);
const handlers = {
  hello(m) {
    connected = true; hello = m; subscribed = new Set(); state = laps = null; trail = []; trace = []; overlays = {}; values = {}; topics = []; obstacles = []; checked.clear(); setTool(null); drawObstacles(); drawValues();
    if (m.mode === 'watch') { mapInfo = grid = null; }
    document.querySelectorAll('[data-cmd]').forEach(e => { e.hidden = !can(e.dataset.cmd); });
    drawTopics(); drawPlace(); drawLaps(); drawCars(); drawHud();
  },
  map(m) { mapAt = performance.now(); if (!mapInfo || mapInfo.name !== m.name) trail = []; const again = mapInfo && mapInfo.name === m.name; mapInfo = m; loadMap(m, again); drawMaps(); },
  state(m) {
    const c = m.cars[0], old = state && state.cars[0];
    if (state && m.time < state.time) { trail = []; trace = []; }
    if (c.pose && !(old && old.pose && Math.hypot(c.pose[0] - old.pose[0], c.pose[1] - old.pose[1]) < 0.02 && trail.length)) {
      const p = trail[trail.length - 1];
      trail.push([m.time, c.pose[0], c.pose[1], !p || Math.hypot(c.pose[0] - p[1], c.pose[1] - p[2]) > 1]);
    }
    if (!state || m.time > state.time) trace.push([m.time, c.speed, c.command.speed]);
    while (trail.length && trail[0][0] < m.time - 60) trail.shift();
    while (trace.length && trace[0][0] < m.time - 21) trace.shift();
    const first = !state || state.cars.length !== m.cars.length;
    if (m.scan && m.scan.mount) lidarAt = m.scan.mount; const key = JSON.stringify([m.from, m.cars.map(c => c.estimate ? c.estimate.from : 0)]), moved = key !== topicsAt; topicsAt = key;
    state = m; if (moved) drawTopics(); runButton(); if (first) drawPlace();
    drawHud();
  },
  laps(m) { laps = m; drawLaps(); },
  topics(m) { topicsAt = ''; topics = m.topics; for (const o of [overlays, values]) Object.keys(o).forEach(t => { if (!topics.some(x => x.topic === t)) delete o[t]; }); drawTopics(); drawValues(); },
  overlay(m) { if (m.kind === 'values') { delete m.kind; handlers.echo({ topic: m.topic, data: m.values }); } const e = (overlays[m.topic] || {}).error; overlays[m.topic] = m; if (e !== m.error) drawTopics(); },
  echo(m) { if (!checked.has(m.topic)) return; const had = values[m.topic]; values[m.topic] = m.data; had ? fillValue(m.topic) : drawValues(); },
  obstacles(m) { obstacles = m.obstacles; drawObstacles(); },
  error(m) { say(WHY[m.message] ? T(WHY[m.message]) : T('{0} failed: {1}', m.command, m.message), true); },
};
const WHY = { 'that position is not on free space': 'That spot touches a wall or is off the map. Pick free space.', 'a car is there': 'A car is in the way. Pick a spot away from it.', 'an obstacle is there': 'An obstacle is in the way. Pick another spot.', 'size must be between 0.05 and 5 m': 'Obstacle sizes go from 0.05 to 5 m.' };
function receive(m) { if (handlers[m.type]) handlers[m.type](m); dirty = true; }

let sayEnd = 0;
function say(text, bad) { const n = $('notice'); n.textContent = text; n.className = bad ? 'bad' : ''; n.hidden = false; sayEnd = performance.now() + 3500; }

// ---- topic list -------------------------------------------------------
// The server sends every topic that is published right now, under its real name. Nothing here adds a
// name. GROUPS sorts them by what the server uses them for, then by type and by words in the name.
// The first rule that fits wins. Topics without a group are internal: only the search box shows them.
const kind = t => (t.msg_type || '').split('/').pop();
const GROUPS = ['Driving state', 'Sensors and map', 'Localization', 'Perception', 'Planning', 'Control'];
const [RUN, SENSE, LOCAL, SEE, PLAN, ACT] = GROUPS;
const from = () => state && state.from || {}, source = k => { const f = from()[k]; return f && f.topic || f || null; };
const ownPose = () => source('pose'), estimate = () => state && state.cars[0] && state.cars[0].estimate, estTopic = () => { const e = estimate(); return e ? e.from.topic : null; };
const oppPose = i => state && state.cars[i] ? `/${state.cars[i].id}/odom` : null;
const RULES = [
  [t => t.topic === ownPose() && !(hello.mode === 'sim' && t.topic === estTopic()), RUN, 'Car position and speed'],
  [t => hello.mode === 'sim' && t.topic === estTopic(), LOCAL, 'Where localization puts the car'],
  [/^Odometry .*opp_racecar\d*\/odom$/, RUN, 'Opponent position and speed'], [/^Odometry .*\/opp_odom\d*$/],
  [t => t.topic === source('scan'), SENSE, 'LiDAR'], [t => t.topic === source('map'), SENSE, 'Map'], [t => t.topic === source('speed'), SENSE, 'Wheel odometry'],
  [t => t.topic === source('command'), ACT, 'Command that reached the car'], [t => t.topic === source('drive'), ACT, 'Target speed and steering'], [t => t.topic === source('joystick'), ACT, 'Joystick'],
  [/collision$/, RUN, 'Contact and where it happened'], [/^(TFMessage|Clock|Joy|Log|DiagnosticArray|ParameterEvent|Imu\w+Stamped|CompressedImage) /], [/_events?$|_shadow$|\/events$|_infos$|estimated_/],
  [/^VescStateStamped /, SENSE, 'Motor state, battery, faults'], [/^Imu /, SENSE, 'Turn rate and acceleration'], [/^OccupancyGrid /, SENSE, 'Map'],
  [/scan_matched/, LOCAL, 'LiDAR points where localization places them'], [/^LaserScan .*fake/, LOCAL, 'Scan expected at the estimated position'], [/particles|particle_?cloud/i, LOCAL, 'Position guesses'],
  [/trajectory_node_list/, LOCAL, 'Path localization has recorded'], [/constraint_list/, LOCAL, 'Loop closures'], [/submap_list|landmark_poses/], [/frenet/, LOCAL, 'Position along the track (s, d)'],
  [/^(PoseStamped|PoseWithCovarianceStamped|Odometry) .*(pose|amcl|local|slam|track|ekf|filter)/i, LOCAL, 'Estimated car position'], [/^Odometry /, SENSE, 'Odometry'],
  [/^LaserScan |^PointCloud2 /, SENSE, 'LiDAR'],
  [/bound/i, PLAN, 'Track boundaries'], [/(opp|obs|obj|detect|cluster|tracked|vehicle)/i, SEE, 'Detected objects'],
  [/state$|mode$/i, RUN, 'Driving mode'], [/^(AckermannDrive\w*|Twist\w*) /, ACT, 'Drive command'], [/cruise|gap|speed_limit/, ACT, 'Speed control'], [/commands\/|servo/],
  [/global|race_?line/i, PLAN, 'Global path: line and waypoints'], [/avoid|overtak/i, PLAN, 'Avoidance path'], [/local|lookahead/i, PLAN, 'Path being followed now'], [/^(Path|Marker|MarkerArray|PointStamped) |waypoint|path|plan|traj/i, PLAN, 'Path'],
];
function sortTopics(all) {
  const names = new Set(all.map(t => t.topic));
  return new Map(all.map(t => {
    const text = `${kind(t)} ${t.topic}`, rule = RULES.find(([m]) => typeof m === 'function' ? m(t) : m.test(text));
    const twin = names.has(t.topic + '/markers'); // the same content in a form that can be drawn
    return [t.topic, rule && rule[1] && !twin ? [rule[1], rule[2]] : [null, kind(t)]];
  }));
}
// Three ways to show a topic:
// from the state message, as an overlay (types the server converts), or as a card with its values.
const poseTopics = () => [ownPose()], OPP = () => state ? state.cars.slice(1).flatMap((c, i) => [oppPose(i + 1), `/${state.cars[0].id}/opp_odom${i ? i + 2 : ''}`]) : [];
const fromState = t => !!t && ([source('scan'), source('map'), source('drive'), source('command'), ownPose(), estTopic()].includes(t) || (hello && hello.mode === 'sim' && OPP().includes(t)));
const DRAWN = /^(OccupancyGrid|Path|Marker|MarkerArray|PoseArray|PoseStamped|PointStamped|PointCloud2|LaserScan)$/;
const isValue = t => !fromState(t.topic) && !DRAWN.test(kind(t));
const on = name => !!name && checked.has(name), anyOn = list => list.some(on), mapOn = () => source('map') || !hello || hello.mode !== 'sim' ? on(source('map')) : checked.size > 0, onDrive = () => on(source('drive')) || on(source('command'));
const PALETTE = ['#0a8f6a', '#c2306b', '#2589a3', '#8250df', '#b07600'], tinted = t => t.topic === estTopic() && hello.mode === 'sim' || /^(Path|Pose|Point|LaserScan)/.test(kind(t)) && !fromState(t.topic);
const colorOf = topic => cfg.colors[topic] || PALETTE[Math.max(0, topics.filter(tinted).findIndex(t => t.topic === topic)) % PALETTE.length];
const open = new Set(['Driving state', 'Sensors and map']); let find = '';
function allTopics() {
  if (!hello) return [];
  return [...topics].sort((a, b) => a.topic < b.topic ? -1 : 1);
}
function check(list, yes) {
  const had = anyOn(poseTopics()), map = mapOn();
  for (const t of list) { if (yes) checked.add(t.topic); else { checked.delete(t.topic); delete overlays[t.topic]; delete values[t.topic]; } }
  if (yes && !had && anyOn(poseTopics())) setFollow(true); else if (yes && !map && mapOn() && !had) fit();
  sync(); marks(); drawValues(); drawHud(); drawCars(); dirty = true;
}
function drawTopics() {
  const all = allTopics(), names = new Set(all.map(t => t.topic));
  for (const t of [...checked]) if (!names.has(t)) checked.delete(t);
  const sorted = sortTopics(all), hit = (t, note) => !find || `${t.topic} ${t.msg_type} ${note} ${T(note)} ${(t.nodes || []).join(' ')}`.toLowerCase().includes(find);
  const rows = all.map(t => [t, ...sorted.get(t.topic)]);
  const groups = GROUPS.map(name => [name, rows.filter(([t, g, note]) => g === name && hit(t, note)).map(([t, , note]) => [t, note])]);
  groups[0][1].sort((a, b) => (b[0].topic === ownPose()) - (a[0].topic === ownPose()));
  groups.push(['Other topics', rows.filter(([t, g, note]) => !g && (find ? hit(t, note) : on(t.topic))).map(([t, , note]) => [t, note])]);
  const box = el('div');
  for (const [name, l] of groups) {
    if (!l.length) continue; const ts = l.map(([t]) => t);
    const c = el('input', { type: 'checkbox', ariaLabel: T('All of {0}', T(name)) }); c.topicsOf = ts; c.onclick = e => e.stopPropagation(); c.onchange = () => check(ts, c.checked);
    const kids = el('div', { className: 'kids' }), d = el('details', { className: 'branch', open: !!find || open.has(name) }, el('summary', {}, c, el('b', { textContent: T(name) }), el('span', { className: 'count' })), kids);
    d.addEventListener('toggle', () => { if (!find) d.open ? open.add(name) : open.delete(name); });
    for (const [t, note] of l) {
      const cut = t.topic.lastIndexOf('/') + 1, id = 't' + t.topic.replace(/\W/g, '_'), b = el('input', { type: 'checkbox', id }); b.topicsOf = [t]; b.onchange = () => check([t], b.checked);
      const row = el('div', { className: 'topic', title: `${t.topic}\n${t.msg_type}` + (t.nodes ? `\n${T('Published by')} ${t.nodes.join(', ')}` : '') }, b, el('label', { htmlFor: id }, el('span', {}, el('i', { textContent: t.topic.slice(0, cut) }), el('wbr'), t.topic.slice(cut)), el('small', { textContent: T(note) })));
      if (tinted(t)) { const q = el('input', { type: 'color', value: colorOf(t.topic), ariaLabel: T('Colour of {0}', t.topic) }); q.oninput = () => { cfg.colors[t.topic] = q.value; save(); dirty = true; }; row.append(q); }
      const err = (overlays[t.topic] || {}).error; if (err && on(t.topic)) row.append(el('small', { className: 'err', textContent: err }));
      kids.append(row);
    }
    box.append(d);
  }
  if (!box.childElementCount) box.append(el('p', { className: 'empty', textContent: T(find ? 'No match' : 'Nothing is being published') }));
  $('tree').replaceChildren(box); marks(); sync();
}
function marks() {
  document.querySelectorAll('#tree input[type=checkbox]').forEach(c => {
    const n = c.topicsOf.filter(t => on(t.topic)).length; c.checked = n > 0 && n === c.topicsOf.length; c.indeterminate = n > 0 && n < c.topicsOf.length;
    const s = c.parentElement.querySelector('.count'); if (s) s.textContent = n ? `${n}/${c.topicsOf.length}` : c.topicsOf.length;
  });
  $('total').textContent = checked.size ? T('{0} on', checked.size) : ''; $('none').disabled = !checked.size;
}
$('find').oninput = e => { find = e.target.value.trim().toLowerCase(); drawTopics(); };
$('none').onclick = () => check(allTopics(), false);
let subscribed = new Set();
function sync() {
  const want = new Set(topics.map(t => t.topic).filter(t => on(t) && !fromState(t)));
  for (const topic of want) if (!subscribed.has(topic)) send({ type: 'subscribe', topic });
  for (const topic of subscribed) if (!want.has(topic)) send({ type: 'unsubscribe', topic });
  subscribed = want;
}

// ---- value cards --------------------------------------------------------
const cardOf = topic => [...$('values').children].find(c => c.dataset.topic === topic);
function fillValue(topic) {
  const c = cardOf(topic); if (!c) return; const rows = Object.entries(values[topic]);
  c.querySelector('dl').replaceChildren(...rows.map(([k, v]) => el('div', {}, el('dt', { textContent: k }), el('dd', { textContent: String(v) }))));
}
function drawValues() {
  $('values').replaceChildren(...topics.filter(t => on(t.topic) && isValue(t)).map(t => {
    const x = el('button', { textContent: '×', ariaLabel: T('Turn off {0}', t.topic) }); x.onclick = () => check([t], false);
    const c = el('section', {}, el('h3', {}, t.topic, x), el('dl', {}, values[t.topic] ? '' : el('p', { className: 'empty', textContent: T('Waiting for data') }))); c.dataset.topic = t.topic; return c;
  }));
  Object.keys(values).forEach(fillValue);
}

// ---- obstacles ------------------------------------------------------------
['x', 'y', 'z'].forEach((k, i) => { const f = $('size-' + k); f.value = cfg.size[i]; f.oninput = () => { const v = parseFloat(f.value); f.setAttribute('aria-invalid', !(v >= 0.05 && v <= 5)); if (v >= 0.05 && v <= 5) { cfg.size[i] = v; save(); dirty = true; } }; });
$('wipe').onclick = () => send({ type: 'clear_obstacles' });
function drawObstacles() {
  $('wipe').disabled = !obstacles.length; $('obs-n').textContent = obstacles.length || '';
  $('obstacles').replaceChildren(...obstacles.map(o => {
    const b = el('button', { className: 'quiet', textContent: '×', ariaLabel: T('Remove') + ' ' + T('Obstacle {0}', o.id) }); b.onclick = () => send({ type: 'remove_obstacle', id: o.id });
    return el('li', {}, el('span', {}, T('Obstacle {0}', o.id), el('small', { textContent: o.size.join(' × ') + ' m' })), b);
  }));
}

// ---- settings panel ---------------------------------------------------
function drawMaps() {
  const s = $('maps'); s.textContent = '';
  mapInfo.available.forEach(n => s.append(el('option', { value: n, textContent: n, selected: n === mapInfo.name })));
  s.disabled = false;
}
$('maps').onchange = e => { e.target.disabled = true; say(T('Loading the map')); send({ type: 'load_map', name: e.target.value }); };
$('pause').onclick = () => state && send(state.hold ? { type: 'start' } : { type: 'pause', paused: !state.paused });
function runButton() { const b = $('pause'), idle = state.hold || state.paused; b.textContent = T(state.hold ? 'Start' : state.paused ? 'Resume' : 'Pause'); b.classList.toggle('go', !!idle); $('opponent').checked = state.cars.length > 1; }
$('opponent').onchange = e => { if (!e.target.checked && tool === 'place:' + (state.cars[1] || {}).id) setTool(null); send({ type: 'opponent', on: e.target.checked }); };
$('reset').onclick = () => send({ type: 'reset' });
$('clear').onclick = () => { send({ type: 'clear_laps' }); };
function drawPlace() {
  const box = $('place'); box.textContent = ''; if (!state) return;
  state.cars.forEach((c, i) => box.append(toolButton(el('button', { textContent: i ? T('Opponent') + (i > 1 ? ' ' + i : '') : T('My car') }), 'place:' + c.id)));
}
const toolButton = (b, name) => { b.dataset.tool = name; b.onclick = () => setTool(tool === name ? null : name); return b; };
document.querySelectorAll('[data-tool]').forEach(b => toolButton(b, b.dataset.tool));
function setTool(name) {
  if (name && !mapOn()) { say(T('Turn on the map in the topic list first.'), true); return; }
  tool = name; drag = ghost = null; $('view').classList.toggle('tool', !!name);
  document.querySelectorAll('[data-tool]').forEach(b => { b.setAttribute('aria-pressed', b.dataset.tool === name); });
  if (name && state && !state.cars[0].pose) fit();
  if (name) { say(T(name === 'line' ? 'Press on the start line, then drag in the driving direction.' : name === 'init' ? hello.mode === 'watch' ? 'Press where the car is, then drag towards its front. Doing this while driving can make the steering jump.' : 'Press where the car should be, then drag towards its front. The simulator moves the car there.' : name === 'obstacle' ? 'Click to drop an obstacle, drag to turn it. Esc to finish.' : 'Press where the car goes, then drag towards its front.')); sayEnd = Infinity; } else if (sayEnd === Infinity) sayEnd = 0;
  dirty = true;
}
function drawLaps() {
  const box = $('laps'); box.textContent = '';
  const mine = laps && laps.cars[0].laps; if (!mine || !mine.length) { box.append(el('p', { className: 'empty', textContent: T('No finished laps yet') })); return; }
  const best = Math.min(...mine.map(l => l.time)), hits = hello.mode === 'sim';
  const head = el('tr', {}, el('th', { textContent: T('Lap') }), el('th', { textContent: T('Time') })); if (hits) head.append(el('th', { textContent: T('Contacts') }));
  const t = el('table', {}, head);
  mine.slice(-8).reverse().forEach(l => {
    const r = el('tr', { className: l.time === best ? 'best' : '' }, el('td', { textContent: l.n + (l.time === best ? ' ' + T('best') : '') }), el('td', { textContent: T('{0} s', l.time.toFixed(2)) }));
    if (hits) r.append(el('td', { textContent: l.collisions })); t.append(r);
  });
  box.append(t);
}
// How well the LiDAR fits the map at the position the car reports: the only check there is on the real
// car, where nobody knows the true position. A beam fits when it ends within 0.2 m of a wall. It does not
// when it ends on free ground, went through a wall to somewhere else, or starts where a finished map knows nothing.
// Otherwise, ending on unknown ground (SLAM has not been there yet) proves nothing and is left out.
// Beams count by the length of wall they cover, or a car touching a wall would see little else than that wall.
const OFF_M = 0.5, OFF_RAD = 0.35, MATCH = 0.6; let match = null, lidarAt = null, mapAt = 0;
function nearCells(k, w, h, n, kind) { // every cell within n cells of a wall (0) or of floor (2)
  const a = new Uint8Array(w * h), b = new Uint8Array(w * h);
  for (let y = 0; y < h; y++) { let to = -1; for (let x = 0; x < w; x++) if (k[y * w + x] === kind) { for (let i = Math.max(to + 1, x - n); i <= Math.min(w - 1, x + n); i++) a[y * w + i] = 1; to = Math.min(w - 1, x + n); } }
  for (let x = 0; x < w; x++) { let to = -1; for (let y = 0; y < h; y++) if (a[y * w + x]) { for (let i = Math.max(to + 1, y - n); i <= Math.min(h - 1, y + n); i++) b[i * w + x] = 1; to = Math.min(h - 1, y + n); } }
  return b;
}
const FAR = 3;
function fitOf(s, g, R, [ox, oy, oa], finished) {
  const { k, w, h } = g, near = g.near || (g.near = nearCells(k, w, h, Math.max(1, Math.ceil(0.2 / R)), 0)), c = Math.cos(oa), d = Math.sin(oa);
  const cell = (x, y) => { const u = Math.floor((c * (x - ox) + d * (y - oy)) / R), v = h - 1 - Math.floor((-d * (x - ox) + c * (y - oy)) / R); return u >= 0 && v >= 0 && u < w && v < h ? v * w + u : -1; };
  const [x, y, yaw] = s.pose; let lost = finished, all = 0, fits = 0, n0 = 0;
  for (const p of [0, 1, -1]) for (const q of [0, 1, -1]) { const i = cell(x + p * R, y + q * R); if (i >= 0 && k[i] === 2) lost = false; }
  for (let i = 0; i < s.ranges_mm.length; i += 4) {
    if (s.ranges_mm[i] === null) continue;
    const r = s.ranges_mm[i] / 1000, a = yaw + s.angle_min + i * s.angle_increment, e = Math.cos(a), f = Math.sin(a), n = Math.ceil(2 * r / R); let wall = false, through = false;
    for (let j = 0; j < n && !through; j++) { const q = cell(x + r * e * j / n, y + r * f * j / n); if (q >= 0 && !k[q]) wall = true; else if (wall && (q < 0 || !near[q])) through = true; }
    const q = cell(x + r * e, y + r * f), hit = q >= 0 && near[q];
    if (!(hit || through || lost || (q >= 0 && k[q] === 2))) continue;
    n0++; const m = Math.min(r, FAR); all += m; if (hit && !through) fits += m;
  }
  return n0 > 20 ? fits / all : null;
}
setInterval(() => {
  const s = state && state.scan; match = s && grid && mapInfo && state.cars[0].pose ? fitOf(s, grid.levels[0], mapInfo.resolution, mapInfo.origin, performance.now() - mapAt > 5000) : null; // SLAM keeps sending new maps
}, 250);
const FAULT = { 1: 'voltage too high', 2: 'voltage too low', 3: 'motor driver', 4: 'too much current', 5: 'controller too hot', 6: 'motor too hot' };
function drawCars() {
  const box = $('cars'); const rows = [];
  const add = (k, v, c = '') => rows.push(el('div', { className: c }, el('dt', { textContent: k }), el('dd', { textContent: v })));
  if (state) state.cars.forEach((c, i) => {
    if (!anyOn(i ? OPP() : poseTopics())) return;
    add(T(i ? 'Opponent' : 'My car'), fix(c.speed, 1) + ' m/s', 'car');
    add(T('Turn rate'), fix(c.yaw_rate, 2) + ' rad/s');
    if (hello.mode === 'sim') { add(T('Slip angle'), deg(c.slip)); add(T('Contact'), T(c.collision ? 'touching' : 'none'), c.collision ? 'bad' : ''); }
    add(T('Driven by'), T({ drive: c.command.applied === false ? 'algorithm, not confirmed' : 'algorithm', teleop: 'keyboard', joystick: 'joystick' }[c.command.source] || 'none'));
    if (c.vesc) { add(T('Battery'), c.vesc.voltage === null ? '–' : c.vesc.voltage.toFixed(1) + ' V'); add(T('Motor fault'), c.vesc.fault ? T(FAULT[c.vesc.fault] || 'code {0}', c.vesc.fault) : T('none'), c.vesc.fault ? 'bad' : ''); }
  });
  if (state && state.age) for (const [k, name] of [['pose', 'Position signal'], ['odom', 'Speed signal'], ['scan', 'LiDAR signal'], ['vesc', 'Motor controller signal'], ['drive', 'Drive command signal']]) {
    const a = state.age[k === 'drive' && !('drive' in state.age) ? 'command' : k]; if (a !== undefined) add(T(name), a === null ? T('none yet') : a > 0.5 ? T('lost {0} s ago', a.toFixed(1)) : T('OK'), a !== null && a > 0.5 ? 'bad' : '');
  }
  const est = estimate(), loc = est || state && state.cars[0] && state.cars[0].jumps && { ...state.cars[0], from: from().pose, age: state.age && state.age.pose };
  if (loc && loc.from) {
    rows.push(el('div', { className: 'car top' }, el('dt', { textContent: T('Localization') }), el('dd', { textContent: loc.from.frames.length ? loc.from.topic + ' ' + loc.from.frames.join(' → ') : loc.from.topic })));
    if (est && est.error) add(T('Off from the true position'), `${est.error.distance.toFixed(2)} m, ${deg(est.error.angle)}`, est.error.distance > OFF_M || Math.abs(est.error.angle) > OFF_RAD ? 'bad' : '');
    if (match !== null && !est) add(T('LiDAR matches the map'), Math.round(match * 100) + '%', match < MATCH ? 'bad' : '');
    add(T('Position jumps'), loc.jumps.count ? T('{0}, last {1} m', loc.jumps.count, fix(loc.jumps.size, 2)) : '0', loc.jumps.ago !== null && loc.jumps.ago < 3 ? 'bad' : '');
    if (est && est.age > 0.5) add(T('Position signal'), T('lost {0} s ago', est.age.toFixed(1)), 'bad');
  } else if (state && hello.mode === 'sim') { rows.push(el('div', { className: 'car top' }, el('dt', { textContent: T('Localization') }), el('dd', { textContent: T('none running') }))); }
  if (!rows.length) rows.push(el('p', { className: 'empty', textContent: T('Turn on the car position topic to see this.') }));
  if (state && state.sim && state.sim.rate !== null) { add(T('Simulator speed'), T('{0}× real time', state.sim.rate.toFixed(2)), state.sim.rate < 0.95 ? 'bad top' : 'top'); add(T('Drive command rate'), state.sim.drive_hz + ' Hz'); }
  box.replaceChildren(...rows);
}
const slider = (id, unit) => { const i = $(id), o = $(id + '-out'), show = () => { o.textContent = cfg[id] + unit; }; i.value = cfg[id]; show(); i.oninput = () => { cfg[id] = +i.value; show(); save(); dirty = true; }; };
slider('tele', ' m/s'); slider('trail', ' s'); slider('dot', ' px');
document.querySelectorAll('#lang button').forEach(b => { b.onclick = () => { setTool(null); sayEnd = 0; setLang(b.dataset.lang); save(); drawTopics(); drawValues(); drawObstacles(); drawPlace(); drawLaps(); drawCars(); if (state) { runButton(); drawHud(); } dirty = true; }; });
$('headup').checked = cfg.headup; $('headup').onchange = e => { cfg.headup = e.target.checked; save(); dirty = true; };

// ---- width of the side panels: drag the bar beside one, arrow keys, double click for the default --
const SIDE = { topics: { w: 280, min: 220, sign: 1 }, settings: { w: 290, min: 280, sign: -1 } }, WIDEST = 640, STAGE_MIN = 400;
// The main view keeps STAGE_MIN. cfg remembers the width that was asked for, also while a small window squeezes it.
// first: the panel being changed. It stops at the room that is left, and the other one keeps its width.
function setSides(first) {
  const main = document.querySelector('main'), room = main.clientWidth - 16 - 24 - STAGE_MIN, w = {}; // padding, two bars
  for (const k in SIDE) w[k] = Math.max(SIDE[k].min, Math.min(WIDEST, cfg[k] || SIDE[k].w));
  const over = w.topics + w.settings - room, spare = k => w[k] - SIDE[k].min;
  if (over > 0) {
    if (first) { const cut = Math.min(over, spare(first)), other = first === 'topics' ? 'settings' : 'topics'; w[first] -= cut; w[other] -= Math.min(over - cut, spare(other)); }
    else { const all = spare('topics') + spare('settings') || 1, part = Math.min(1, over / all); for (const k in SIDE) w[k] -= spare(k) * part; }
  }
  for (const k in SIDE) {
    const now = Math.round(w[k]); main.style.setProperty('--' + k, now + 'px'); if (k === first) cfg[k] = now;
    const g = document.querySelector(`.grip[data-for=${k}]`); for (const [a, v] of [['now', now], ['min', SIDE[k].min], ['max', WIDEST]]) g.setAttribute('aria-value' + a, v);
  }
}
document.querySelectorAll('.grip').forEach(g => {
  const k = g.dataset.for, { w, sign } = SIDE[k], set = v => { cfg[k] = v; setSides(k); };
  g.onpointerdown = e => {
    if (e.button) return; e.preventDefault(); g.focus({ preventScroll: true }); g.setPointerCapture(e.pointerId); g.classList.add('on');
    for (const q in SIDE) cfg[q] = $(q).offsetWidth; // start from what is on the screen
    const x = e.clientX, from = cfg[k]; g.onpointermove = q => set(from + sign * (q.clientX - x));
  };
  g.onlostpointercapture = () => { g.onpointermove = null; g.classList.remove('on'); save(); };
  g.ondblclick = () => { set(w); save(); };
  g.onkeydown = e => { const d = { ArrowLeft: -20, ArrowRight: 20 }[e.key]; if (d) { e.preventDefault(); e.stopPropagation(); set($(k).offsetWidth + sign * d); save(); } };
});
addEventListener('resize', () => setSides()); setSides();

// ---- driving by hand --------------------------------------------------
const held = new Set(), KEY = { KeyW: 'w', KeyA: 'a', KeyS: 's', KeyD: 'd', ArrowUp: 'w', ArrowLeft: 'a', ArrowDown: 's', ArrowRight: 'd' };
let teleTimer = null;
function teleop() {
  if (!held.size) { clearInterval(teleTimer); teleTimer = null; if (can('teleop')) send({ type: 'teleop', speed: 0, steer: 0 }); return; }
  const f = held.has('w') - held.has('s'), t = held.has('a') - held.has('d');
  if (can('teleop')) send({ type: 'teleop', speed: f * cfg.tele, steer: t * hello.vehicle.max_steer * 0.8 });
}
function press(k, down) {
  if (down === held.has(k)) return; down ? held.add(k) : held.delete(k);
  document.querySelector(`.pad [data-k=${k}]`).classList.toggle('on', down);
  if (down && !teleTimer) teleTimer = setInterval(teleop, 100); teleop();
}
const typing = e => /^(INPUT|SELECT)$/.test(e.target.tagName) && e.target.type !== 'checkbox';
addEventListener('keydown', e => {
  if (e.key === 'Escape') return setTool(null);
  if (typing(e) || e.ctrlKey || e.metaKey || e.altKey || !can('teleop')) return;
  if (KEY[e.code]) { e.preventDefault(); press(KEY[e.code], true); }
  else if (e.code === 'Space' && !/BUTTON|SUMMARY|INPUT/.test(e.target.tagName)) { e.preventDefault(); if (!e.repeat) $('pause').click(); }
});
addEventListener('keyup', e => KEY[e.code] && press(KEY[e.code], false));
addEventListener('blur', () => [...held].forEach(k => press(k, false)));
document.querySelectorAll('.pad button').forEach(b => {
  b.onpointerdown = e => { e.preventDefault(); b.setPointerCapture(e.pointerId); press(b.dataset.k, true); };
  b.onpointerup = b.onpointercancel = () => press(b.dataset.k, false); b.oncontextmenu = e => e.preventDefault();
});

// ---- status strip -----------------------------------------------------
let carsAt = 0;
const put = (id, t) => { if ($(id).textContent !== t) $(id).textContent = t; };
function drawHud() {
  const show = !!state && anyOn(poseTopics()); $('hud').hidden = $('trace').hidden = !show; if (state) put('clock', T('{0} s', state.time.toFixed(1))); if (!state) return;
  const c = state.cars[0], max = hello.vehicle.max_steer, showCmd = onDrive();
  put('speed', c.speed === null ? '–' : Math.abs(c.speed).toFixed(1)); put('target', T('Target {0}', showCmd ? fix(c.command.speed, 1) : T('off')) + (c.speed < -0.05 ? ' · ' + T('reversing') : ''));
  const now = c.steer, cmd = showCmd ? c.command.steer : null, x = v => 50 - 50 * Math.max(-1, Math.min(1, v / max));
  put('steer-text', now !== null ? deg(now) : cmd !== null ? T('Target {0}', deg(cmd)) : '–');
  put('steer-key', T(now === null ? cmd !== null ? 'line: command, the car has no angle sensor' : 'the car has no angle sensor' : 'bar: actual, line: target'));
  $('steer-now').hidden = now === null; $('steer-cmd').hidden = cmd === null;
  if (now !== null) { $('steer-now').style.left = Math.min(50, x(now)) + '%'; $('steer-now').style.width = Math.abs(x(now) - 50) + '%'; }
  if (cmd !== null) $('steer-cmd').style.left = x(cmd) + '%';
  put('lap-now', fix(c.lap.current, 1)); put('lap-last', fix(c.lap.last, 2)); put('lap-best', fix(c.lap.best, 2));
  if (performance.now() - carsAt > 200) { carsAt = performance.now(); drawCars(); }
}

// ---- colours ----------------------------------------------------------
const probe = document.body.appendChild(el('i', { hidden: true })), C = {};
function readColors() {
  for (const k of ['floor', 'unknown', 'duct', 'ego', 'opp', 'ink', 'dim', 'line', 'bad', 'panel', 'block']) { probe.style.color = `var(--${k})`; C[k] = getComputedStyle(probe).color; }
  C.rgb = ['duct', 'unknown', 'floor'].map(k => C[k].match(/[\d.]+/g).map(Number)); paintMap(); dirty = true;
}
new MutationObserver(readColors).observe(document.documentElement, { attributes: true, attributeFilter: ['data-theme'] });
matchMedia('(prefers-color-scheme: dark)').addEventListener('change', readColors);

// ---- map image: recoloured, with half sizes that keep thin walls visible --
// Only the edge of a wall is painted as wall. The ducts lie on it, and the solid ground behind them looks unknown.
function loadMap(m, again) {
  const img = new Image(); img.crossOrigin = 'anonymous';
  img.onload = () => {
    if (m !== mapInfo) return;
    const w = img.width, h = img.height, cx = Object.assign(document.createElement('canvas'), { width: w, height: h }).getContext('2d', { willReadFrequently: true });
    cx.drawImage(img, 0, 0); const px = cx.getImageData(0, 0, w, h).data, k = new Uint8Array(w * h);
    let x0 = w, y0 = h, x1 = 0, y1 = 0;
    for (let i = 0; i < k.length; i++) { const v = px[4 * i]; k[i] = v < 100 ? 0 : v < 230 ? 1 : 2; if (!k[i]) { const x = i % w, y = i / w | 0; if (x < x0) x0 = x; if (x > x1) x1 = x; if (y < y0) y0 = y; if (y > y1) y1 = y; } }
    if (x1 <= x0) { x0 = y0 = 0; x1 = w; y1 = h; }
    grid = { w, h, box: [x0, y0, x1, y1], levels: [{ w, h, k }] };
    for (let l = 0; l < 3; l++) {
      const a = grid.levels[l], W = a.w >> 1, H = a.h >> 1, b = new Uint8Array(W * H);
      for (let y = 0; y < H; y++) for (let x = 0; x < W; x++) { const i = 2 * y * a.w + 2 * x; b[y * W + x] = Math.min(a.k[i], a.k[i + 1], a.k[i + a.w], a.k[i + a.w + 1]); }
      grid.levels.push({ w: W, h: H, k: b });
    }
    grid.levels.forEach((a, l) => { a.edge = nearCells(a.k, a.w, a.h, Math.max(2, Math.ceil(0.1 / m.resolution / 2 ** l)), 2); });
    grid.ducts = ductPaths(window.traceDucts(grid.levels[0], m.resolution));
    paintMap(); if (sayEnd !== Infinity) sayEnd = 0; if (!follow && !again) fit(); dirty = true;
  };
  img.src = m.url;
}
// The ducts seen from above, in metres from the lower left corner of the map.
function ductPaths(runs) {
  const body = new Path2D(), ribs = new Path2D(), shine = new Path2D();
  for (const run of runs) {
    const n = run.length, side = run.map((p, i) => { const a = run[Math.max(0, i - 1)], b = run[Math.min(n - 1, i + 1)], d = Math.hypot(b[0] - a[0], b[1] - a[1]) || 1; return [-(b[1] - a[1]) / d * p[2], (b[0] - a[0]) / d * p[2]]; });
    const at = (i, k) => [run[i][0] + side[i][0] * k, run[i][1] + side[i][1] * k];
    for (let i = 0; i < n; i++) {
      const [x, y, r] = run[i]; body.moveTo(x + r, y); body.arc(x, y, r, 0, 7); // 4 cm apart, so the circles merge into a tube
      if (i % 2) { ribs.moveTo(...at(i, 0.96)); ribs.lineTo(...at(i, -0.96)); }
      i ? shine.lineTo(run[i][0], run[i][1]) : shine.moveTo(run[i][0], run[i][1]);
    }
  }
  return { runs, body, ribs, shine };
}
function paintMap() {
  if (!grid) return;
  for (const l of grid.levels) {
    l.cv = Object.assign(document.createElement('canvas'), { width: l.w, height: l.h });
    const cx = l.cv.getContext('2d'), im = cx.createImageData(l.w, l.h), u = new Uint32Array(im.data.buffer), pal = C.rgb.map(([r, g, b]) => (255 << 24 | b << 16 | g << 8 | r) >>> 0);
    for (let i = 0; i < u.length; i++) u[i] = pal[l.k[i] || (l.edge[i] ? 0 : 1)];
    cx.putImageData(im, 0, 0);
  }
  if (!v3) return;
  // In 3D a duct touches the ground at its middle, so the floor goes on under it.
  const a = grid.levels[0], R = mapInfo.resolution, by = nearCells(a.k, a.w, a.h, Math.ceil(0.17 / R), 2), rim = nearCells(a.k, a.w, a.h, Math.ceil(0.15 / R), 0);
  const cx = Object.assign(document.createElement('canvas'), { width: a.w, height: a.h }).getContext('2d'), im = cx.createImageData(a.w, a.h), u = new Uint32Array(im.data.buffer), [, unknown, floor] = C.rgb.map(([r, g, b]) => (255 << 24 | b << 16 | g << 8 | r) >>> 0);
  for (let i = 0; i < u.length; i++) u[i] = a.k[i] === 2 || by[i] && rim[i] ? floor : unknown;
  cx.putImageData(im, 0, 0); v3.setMap(grid, mapInfo, C, cx.canvas);
}

// ---- camera -----------------------------------------------------------
const cv = $('map'), c3 = $('map3'), g = cv.getContext('2d');
const cam = { x: 0, y: 0, s: 64, r: 0 }; let follow = true, W = 1, H = 1;
const toWorld = (px, py) => { const u = (px - W / 2) / cam.s, v = -(py - H / 2) / cam.s, c = Math.cos(cam.r), s = Math.sin(cam.r); return [cam.x + c * u + s * v, cam.y - s * u + c * v]; };
const world = (px, py) => view === '3d' ? v3.toWorld(px, py, W, H) : toWorld(px, py);
function setFollow(f) { follow = f; $('follow').setAttribute('aria-pressed', f); if (f && cam.s < 25) cam.s = 64; if (f && v3 && v3.cam.d > 20) v3.cam.d = 7; dirty = true; }
function fit() {
  if (local()) { // the whole scan, car in the middle
    const s = state.scan, far = Math.max(2, ...(s ? s.ranges_mm.map(r => (r || 0) / 1000) : [10])); setFollow(true); cam.s = Math.min(W, H) / 2.15 / far; if (v3) v3.cam.d = 2.2 * far; dirty = true; return;
  }
  if (!grid || !mapInfo) return; setFollow(false); cam.r = 0;
  const [x0, y0, x1, y1] = grid.box, R = mapInfo.resolution, o = mapInfo.origin, q = [(x0 + x1) / 2 * R, (grid.h - (y0 + y1) / 2) * R], c = Math.cos(o[2]), s = Math.sin(o[2]);
  cam.x = o[0] + c * q[0] - s * q[1]; cam.y = o[1] + s * q[0] + c * q[1];
  cam.s = Math.min((W - 40) / ((x1 - x0) * R), (H - 90) / ((y1 - y0) * R)); if (v3) Object.assign(v3.cam, { x: cam.x, y: cam.y, az: -Math.PI / 2, el: 0.95, d: 1.25 * Math.max((y1 - y0) * R, (x1 - x0) * R * H / W) }); cam.y += 24 / cam.s; dirty = true;
}
function zoom(k, px = W / 2, py = H / 2) { if (view === '3d') { v3.zoom(k); dirty = true; return; } const a = toWorld(px, py); cam.s = Math.max(2, Math.min(400, cam.s * k)); if (!follow) { const b = toWorld(px, py); cam.x += a[0] - b[0]; cam.y += a[1] - b[1]; } dirty = true; }
$('follow').onclick = () => setFollow(!follow); $('fit').onclick = fit; $('zin').onclick = () => zoom(1.4); $('zout').onclick = () => zoom(1 / 1.4);
function setView(name) {
  if (name === '3d' && !v3) { try { v3 = new window.View3D(c3); if (grid) paintMap(); if (!follow) { view = name; fit(); } } catch { say(T('3D does not work in this browser.'), true); return; } }
  view = name; cv.hidden = name === '3d'; c3.hidden = name !== '3d'; $('to2d').setAttribute('aria-pressed', name === '2d'); $('to3d').setAttribute('aria-pressed', name === '3d'); resize();
}
$('to2d').onclick = () => setView('2d'); $('to3d').onclick = () => setView('3d');
const ptr = new Map(), aim = d => { const dx = d.b[0] - d.a[0], dy = d.b[1] - d.a[1]; if (Math.hypot(dx, dy) > (view === '3d' ? 0.25 : 12 / cam.s)) d.yaw = Math.atan2(dy, dx); };
const pan3 = (p, q) => { const a = v3.toWorld(...p, W, H), b = v3.toWorld(...q, W, H); if (!a || !b) return; setFollow(false); const d = Math.hypot(a[0] - b[0], a[1] - b[1]), k = Math.min(1, v3.cam.d / (d || 1)); v3.cam.x += (a[0] - b[0]) * k; v3.cam.y += (a[1] - b[1]) * k; };
for (const c of [cv, c3]) {
  c.addEventListener('wheel', e => { e.preventDefault(); zoom(Math.exp(-e.deltaY * 0.0015), e.offsetX, e.offsetY); }, { passive: false });
  c.oncontextmenu = e => e.preventDefault();
  c.onpointerdown = e => {
    c.setPointerCapture(e.pointerId); ptr.set(e.pointerId, [e.offsetX, e.offsetY]);
    if (tool && ptr.size === 1 && e.button === 0) { const a = world(e.offsetX, e.offsetY); if (a) drag = { a, b: a, yaw: tool !== 'obstacle' && state && state.cars[0].pose ? state.cars[0].pose[2] : 0 }; dirty = true; }
  };
  c.onpointermove = e => {
    const p = ptr.get(e.pointerId), q = [e.offsetX, e.offsetY];
    if (!p) { if (tool === 'obstacle' && e.pointerType === 'mouse') { ghost = world(...q); dirty = true; } return; }
    if (drag) { drag.b = world(...q) || drag.b; aim(drag); }
    else if (ptr.size === 2) { const o = [...ptr].find(([i]) => i !== e.pointerId)[1]; zoom(Math.hypot(q[0] - o[0], q[1] - o[1]) / Math.max(1, Math.hypot(p[0] - o[0], p[1] - o[1])), (q[0] + o[0]) / 2, (q[1] + o[1]) / 2); if (view === '3d') pan3(p, [(p[0] + q[0]) / 2, (p[1] + q[1]) / 2]); }
    else if (view === '3d') { if (e.buttons & 2 || e.shiftKey) pan3(p, q); else v3.orbit(q[0] - p[0], q[1] - p[1]); }
    else { if (follow && Math.hypot(q[0] - p[0], q[1] - p[1]) < 4) return; const a = toWorld(...p), b = toWorld(...q); setFollow(false); cam.x += a[0] - b[0]; cam.y += a[1] - b[1]; }
    ptr.set(e.pointerId, q); dirty = true;
  };
  c.onpointerup = e => {
    ptr.delete(e.pointerId); if (!drag) return;
    const [x, y] = drag.a, yaw = drag.yaw;
    if (tool === 'obstacle') { drag = null; send({ type: 'add_obstacle', x, y, yaw, size: cfg.size }); return; }
    if (tool === 'init') { send({ type: 'initial_pose', x, y, yaw }); setTool(null); say(T('Initial pose sent: x {0}, y {1}, {2}', x.toFixed(2), y.toFixed(2), deg(yaw))); return; }
    send(tool === 'line' ? { type: 'start_line', x, y, yaw } : { type: 'place', car: tool.slice(6), x, y, yaw }); setTool(null);
  };
  c.onpointercancel = e => { ptr.delete(e.pointerId); drag = null; }; c.onpointerleave = () => { ghost = null; dirty = true; };
}

// ---- the scene: one list of primitives, drawn by the 2D canvas below or by view3d.js --
// line {pts,color,w px or m metres,a,close}  area {pts}  dots {pts,color,colors,px,z}
// box {pose,size,color,round,a3}  car {pose,color,steer,ghost}  text {pose,text}
const rgba = c => `rgba(${c.slice(0, 3).map(v => Math.round(v * 255))},${c[3]})`;
const arrow = (p, len, color, w) => { const c = Math.cos(p[2]), s = Math.sin(p[2]), q = (x, y) => [p[0] + c * x - s * y, p[1] + s * x + c * y]; return [{ t: 'line', pts: [[p[0], p[1]], q(len, 0)], color, w }, { t: 'line', pts: [q(len * .7, len * .2), q(len, 0), q(len * .7, -len * .2)], color, w }]; };
function startLine(p, half) {
  const c = Math.cos(p[2]), s = Math.sin(p[2]), q = (x, y) => [p[0] + c * x - s * y, p[1] + s * x + c * y], out = [], n = 10, w = 0.1, d = 2 * half / n;
  for (let i = 0; i < n; i++) for (let j = 0; j < 2; j++) out.push({ t: 'line', pts: [q((j - .5) * w, -half + i * d), q((j - .5) * w, -half + (i + 1) * d)], color: (i + j) % 2 ? C.ink : C.floor, m: w, flat: true });
  return [{ t: 'line', pts: [q(0, -half - .02), q(0, half + .02)], color: C.ink, m: 2 * w + .04, flat: true }, ...out];
}
function marker(m) {
  const color = rgba(m.color), P = m.points, colors = m.colors.length ? m.colors.map(rgba) : null, [sx] = m.scale;
  switch (m.shape) {
    case 'arrow': if (P.length > 1) { const [a, b] = P; return arrow([a[0], a[1], Math.atan2(b[1] - a[1], b[0] - a[0])], Math.hypot(b[0] - a[0], b[1] - a[1]), color, 3); } return arrow(m.pose, sx, color, 3);
    case 'cube': case 'mesh': return [{ t: 'box', pose: m.pose, size: m.scale, color, a3: 0.45, outline: true }];
    case 'sphere': case 'cylinder': return [{ t: 'box', round: true, pose: m.pose, size: m.scale, color }];
    case 'line_strip': return [{ t: 'line', pts: P, color, m: Math.max(sx, 0.02) }];
    case 'line_list': return P.flatMap((p, i) => i % 2 ? [{ t: 'line', pts: [P[i - 1], p], color: colors ? colors[i] : color, m: Math.max(sx, 0.02) }] : []);
    case 'triangle_list': return P.flatMap((p, i) => i % 3 === 2 ? [{ t: 'area', pts: [P[i - 2], P[i - 1], p], color: colors ? colors[i] : color }] : []);
    case 'cube_list': case 'sphere_list': case 'points': return [{ t: 'dots', pts: P, color, colors, px: Math.max(4, sx * cam.s) }];
    case 'text': return [{ t: 'text', pose: m.pose, text: m.text, color }];
  }
  return [];
}
// A waypoint topic only carries dots. Join them in order, close the loop, and leave real gaps open.
function joined(markers) {
  if (markers.some(m => m.shape.startsWith('line'))) return [];
  const pts = markers.flatMap(m => /_list$|^points$/.test(m.shape) ? m.points : /sphere|cube|cylinder|arrow/.test(m.shape) ? [m.pose] : []); if (pts.length < 3) return [];
  const far = (a, b) => Math.hypot(a[0] - b[0], a[1] - b[1]), d = pts.slice(1).map((p, i) => far(p, pts[i])), max = Math.max(0.3, 4 * [...d].sort((a, b) => a - b)[d.length >> 1]);
  const color = rgba(markers[0].color), out = []; let run = [pts[0]];
  d.forEach((v, i) => { if (v > max) { out.push(run); run = []; } run.push(pts[i + 1]); }); out.push(run);
  return out.filter(p => p.length > 1).map(p => ({ t: 'line', pts: p, color, w: 3, close: out.length === 1 && far(pts[0], pts[pts.length - 1]) <= max }));
}
function scanMarks(scan) {
  const pts = [], [x, y, a] = scan.pose, at = [x, y], seen = [at]; // no colour where no beam came back
  scan.ranges_mm.forEach((r, i) => { if (r === null) { if (seen[seen.length - 1] !== at) seen.push(at); return; } const t = a + scan.angle_min + i * scan.angle_increment, p = [x + r / 1000 * Math.cos(t), y + r / 1000 * Math.sin(t)]; pts.push(p); seen.push(p); });
  return [{ t: 'area', pts: seen, color: C.ego, a: 0.07 }, { t: 'dots', pts, color: C.ego, px: cfg.dot + 1, z: 0.14 }];
}
// No localization is running (only the LiDAR driver, for example): nobody knows where the car is on the
// map, so show what the sensors see around the car, front up, and leave everything on the map out.
const seesOnly = t => on(t.topic) && ((state.scan && state.scan.local && t.topic === source('scan')) || (overlays[t.topic] || {}).local);
const local = () => !!(hello && state && hello.mode === 'watch' && !state.cars[0].pose && !tool && topics.some(seesOnly)); // a tool needs the map
function scene() {
  const out = [], add = (...p) => out.push(...p), px = view === '3d' ? 0.0012 * v3.cam.d : 1 / cam.s;
  if (local()) {
    if (state.scan && on(source('scan'))) add(...scanMarks(state.scan));
    for (const t of topics) { const o = overlays[t.topic]; if (o && o.local && on(t.topic)) add({ t: 'dots', pts: o.points, color: colorOf(t.topic), px: cfg.dot + 1, z: 0.14 }); }
    add({ t: 'car', id: hello.ego, pose: [0, 0, 0], color: C.ego, steer: 0 }); return out;
  }
  if (grid && mapOn()) add({ t: 'map' });
  if (!hello) return out;
  const pose = anyOn(poseTopics());
  if (laps && laps.start_line && (pose || mapOn())) add(...startLine(laps.start_line.pose, laps.start_line.half_width));
  const scan = state && state.scan;
  if (scan && on(source('scan'))) {
    add(...scanMarks(scan));
  }
  const marks = [], late = [];
  for (const t of topics) {
    const o = overlays[t.topic]; if (!o || !on(t.topic)) continue; const color = colorOf(t.topic);
    if (o.kind === 'path') add({ t: 'line', pts: o.points, color, w: 3 });
    if (o.kind === 'points') add({ t: 'dots', pts: o.points, color, px: cfg.dot + (t.topic === '/map' ? 0 : 1), z: 0.14 });
    if (o.kind === 'poses') o.poses.forEach(p => add(...arrow(p, Math.max(0.25, 12 * px), color, 1.5)));
    if (o.kind === 'point') add({ t: 'dots', pts: [o.point], color, px: 13, z: 0.03 });
    if (o.kind === 'markers' && /waypoints\/markers$/.test(t.topic)) add(...joined(o.markers));
    if (o.kind === 'markers') marks.push(...o.markers.flatMap(marker));
  }
  add(...marks.filter(m => m.t !== 'text'));
  for (const o of obstacles) add({ t: 'box', pose: o.pose, size: o.size, color: C.block, outline: true, a3: 1 });
  if (state && pose) {
    let run = []; const flush = () => { if (run.length > 1) add({ t: 'line', pts: run, color: C.ego, w: 3, a: 0.55 }); run = []; };
    for (const q of trail) { if (q[0] < state.time - cfg.trail) continue; if (q[3]) flush(); run.push([q[1], q[2]]); } flush();
  }
  if (laps) for (const c of laps.cars) if (on(`/${c.id}/collision`)) for (const [x, y] of c.collisions) { const d = 7 * px; add({ t: 'line', pts: [[x - d, y - d], [x + d, y + d]], color: C.bad, w: 3 }, { t: 'line', pts: [[x - d, y + d], [x + d, y - d]], color: C.bad, w: 3 }); }
  if (state) state.cars.forEach((q, i) => { if (q.pose && anyOn(i ? OPP() : poseTopics())) add({ t: 'car', id: q.id, pose: q.pose, color: i ? C.opp : C.ego, steer: q.steer ?? (onDrive() && q.command.applied !== false ? q.command.steer : 0) }); });
  const est = estimate(); // where the algorithm believes the car is, next to where it really is
  if (est && on(est.from.topic)) {
    const c = colorOf(est.from.topic), me = state.cars[0].pose;
    if (Math.hypot(est.pose[0] - me[0], est.pose[1] - me[1]) > 0.05) late.push({ t: 'line', pts: [[me[0], me[1]], [est.pose[0], est.pose[1]]], color: c, w: 2 });
    late.push({ t: 'car', id: 'est', pose: est.pose, color: c, steer: 0, ghost: true });
  }
  add(...late, ...marks.filter(m => m.t === 'text'));
  if (tool === 'obstacle' && (drag || ghost)) add({ t: 'box', pose: drag ? [...drag.a, drag.yaw] : [...ghost, 0], size: cfg.size, color: C.block, outline: true, a3: 0.45, a: 0.35 });
  else if (drag) {
    const p = [...drag.a, drag.yaw]; if (tool === 'line') add(...startLine(p, 1.5)); else add({ t: 'car', id: 'ghost', pose: p, color: tool === 'init' || tool.slice(6) === hello.ego ? C.ego : C.opp, steer: 0, ghost: true });
    add(...arrow(p, Math.max(0.9, 40 * px), C.ink, 2));
  }
  return out;
}
function at(p, fn) { g.save(); g.translate(p[0], p[1]); g.rotate(p[2] || 0); fn(); g.restore(); }
function car(p, color, steer, faint) {
  const v = hello.vehicle, k = Math.max(1, 22 / (v.length * cam.s)), L = v.length, B = v.width, wb = v.wheelbase;
  at(p, () => {
    g.scale(k, k); g.translate(v.center_offset, 0); if (faint) g.globalAlpha = 0.5;
    g.fillStyle = C.ink;
    for (const [x, y, a] of [[-wb / 2, 1, 0], [-wb / 2, -1, 0], [wb / 2, 1, steer || 0], [wb / 2, -1, steer || 0]]) at([x, y * (B / 2 - 0.025), a], () => g.fillRect(-0.055, -0.025, 0.11, 0.05));
    g.fillStyle = color; g.beginPath(); g.moveTo(-L / 2, -B * .3); g.lineTo(-wb * .3, -B * .36); g.lineTo(wb * .25, -B * .2); g.lineTo(L / 2, -B * .17); g.lineTo(L / 2, B * .17); g.lineTo(wb * .25, B * .2); g.lineTo(-wb * .3, B * .36); g.lineTo(-L / 2, B * .3); g.closePath(); g.fill();
    g.fillRect(-L / 2, -B * .46, 0.04, B * .92); g.fillRect(L / 2 - 0.035, -B * .46, 0.035, B * .92);
    if (lidarAt) { g.translate(lidarAt[0] - v.center_offset, lidarAt[1]); g.fillStyle = C.ink; g.beginPath(); g.arc(0, 0, 0.05, 0, 7); g.fill(); g.fillStyle = C.floor; g.beginPath(); g.arc(0, 0, 0.026, 0, 7); g.fill(); }
  });
}
const trace2 = (pts, close) => { g.beginPath(); pts.forEach((p, i) => i ? g.lineTo(p[0], p[1]) : g.moveTo(p[0], p[1])); if (close) g.closePath(); };
const DRAW = {
  map(p, s) {
    if (!grid.levels[0].cv) return; const px = mapInfo.resolution * s, l = grid.levels[Math.max(0, Math.min(3, Math.ceil(Math.log2(1 / px))))], k = grid.w / l.w * mapInfo.resolution;
    at(mapInfo.origin, () => { g.scale(k, -k); g.imageSmoothingEnabled = px < 2; g.drawImage(l.cv, 0, -l.h); });
    at(mapInfo.origin, () => {
      const d = grid.ducts; g.lineCap = g.lineJoin = 'round'; g.fillStyle = g.strokeStyle = C.duct; g.fill(d.body);
      g.strokeStyle = '#fff'; for (const [w, a] of [[0.2, 0.06], [0.12, 0.08], [0.05, 0.12]]) { g.globalAlpha = a; g.lineWidth = w; g.stroke(d.shine); }
      if (s > 45) { g.strokeStyle = '#000'; g.lineCap = 'butt'; g.globalAlpha = 0.35; g.lineWidth = 0.014; g.stroke(d.ribs); } g.globalAlpha = 1;
    });
  },
  line(p) { if (p.pts.length < 2) return; g.lineCap = p.flat ? 'butt' : 'round'; g.globalAlpha = p.a ?? 1; trace2(p.pts, p.close); g.strokeStyle = p.color; g.lineWidth = p.m ? Math.max(p.m, 1.5 / cam.s) : p.w / cam.s; g.stroke(); g.globalAlpha = 1; },
  area(p) { g.globalAlpha = p.a ?? 1; trace2(p.pts, true); g.fillStyle = p.color; g.fill(); g.globalAlpha = 1; },
  dots(p) { const d = p.px / cam.s; g.fillStyle = p.color; p.pts.forEach((q, i) => { if (p.colors) g.fillStyle = p.colors[i]; if (p.px > 4) { g.beginPath(); g.arc(q[0], q[1], d / 2, 0, 7); g.fill(); } else g.fillRect(q[0] - d / 2, q[1] - d / 2, d, d); }); },
  box(p) {
    const [a, b] = [p.size[0], p.size[1]].map(v => Math.max(v, 3 / cam.s));
    at(p.pose, () => { g.beginPath(); p.round ? g.ellipse(0, 0, a / 2, b / 2, 0, 0, 7) : g.rect(-a / 2, -b / 2, a, b); g.fillStyle = p.color; g.globalAlpha = p.a ?? (p.a3 < 1 ? 0.25 : 1); g.fill(); g.globalAlpha = 1; if (p.outline) { g.lineWidth = 2 / cam.s; g.strokeStyle = p.a3 < 1 ? p.color : C.ink; g.stroke(); } });
  },
  car(p) { car(p.pose, p.color, p.steer, p.ghost); },
  text(p) { at([p.pose[0], p.pose[1], -cam.r], () => { g.scale(1 / cam.s, -1 / cam.s); g.fillStyle = p.color; g.font = '500 13px "IBM Plex Sans KR",sans-serif'; g.textAlign = 'center'; g.lineWidth = 4; g.strokeStyle = C.floor; g.strokeText(p.text, 0, 0); g.fillText(p.text, 0, 0); }); },
};
function draw() {
  const dpr = devicePixelRatio || 1, me = state && state.cars[0], p = follow && me && (me.pose || (local() ? [0, 0, 0] : null)), up = cfg.headup || local();
  if (view === '3d') {
    if (p) { Object.assign(v3.cam, { x: p[0], y: p[1] }); if (up) v3.cam.az = p[2] + Math.PI; }
    v3.draw(scene(), hello ? { ...hello.vehicle, lidar: lidarAt } : {}, W, H, dpr, C.unknown, cfg.dot + 1); return;
  }
  g.setTransform(1, 0, 0, 1, 0, 0); g.fillStyle = C.unknown; g.fillRect(0, 0, cv.width, cv.height);
  if (p) { cam.x = p[0]; cam.y = p[1]; cam.r = up ? Math.PI / 2 - p[2] : 0; }
  const s = cam.s * dpr, c = Math.cos(cam.r), n = Math.sin(cam.r);
  g.setTransform(s * c, -s * n, -s * n, -s * c, dpr * W / 2 - s * (c * cam.x - n * cam.y), dpr * H / 2 + s * (n * cam.x + c * cam.y)); g.lineJoin = 'round';
  scene().forEach(q => DRAW[q.t](q, s));
}

// ---- speed over the last 20 seconds ------------------------------------
const pl = $('plot'), q = pl.getContext('2d'); let hover = null;
pl.onpointermove = e => { hover = e.offsetX; dirty = true; }; pl.onpointerleave = () => { hover = null; $('tip').hidden = true; dirty = true; };
function drawPlot() {
  const w = pl.clientWidth, h = pl.clientHeight, dpr = devicePixelRatio || 1, L = 26, R = 6, top0 = 22, B = 18; q.setTransform(dpr, 0, 0, dpr, 0, 0); q.clearRect(0, 0, w, h);
  q.font = '13px "IBM Plex Sans KR",sans-serif'; q.textBaseline = 'middle';
  const now = state ? state.time : 0, vals = trace.flatMap(d => [d[1], d[2]]), top = Math.max(2, Math.ceil(Math.max(0, ...vals))), low = Math.min(0, Math.floor(Math.min(0, ...vals)));
  const X = t => L + (w - L - R) * (1 - (now - t) / 20), Y = v => top0 + (h - top0 - B) * (1 - (v - low) / (top - low));
  q.strokeStyle = C.line; q.lineWidth = 1; q.fillStyle = C.dim; q.textAlign = 'right';
  for (const v of [low, ...(low < 0 ? [0] : []), top]) { q.beginPath(); q.moveTo(L, Y(v)); q.lineTo(w - R, Y(v)); q.stroke(); q.fillText(v, L - 6, Y(v)); }
  q.textAlign = 'left'; q.fillText(T('20 s ago'), L, h - 8); q.textAlign = 'right'; q.fillText(T('now'), w - R, h - 8);
  const cmd = onDrive(), key = (x, col, dash, t) => { q.strokeStyle = col; q.lineWidth = 2; q.setLineDash(dash); q.beginPath(); q.moveTo(x, 9); q.lineTo(x + 18, 9); q.stroke(); q.setLineDash([]); q.fillStyle = C.ink; q.textAlign = 'left'; q.fillText(t, x + 24, 9); };
  const one = T('Actual speed (m/s)'); key(L, C.ego, [], one); if (cmd) key(L + 44 + q.measureText(one).width, C.dim, [4, 3], T('Target speed'));
  q.save(); q.beginPath(); q.rect(L, 0, w - L - R, h); q.clip(); q.lineJoin = 'round';
  for (const [i, col, dash] of cmd ? [[2, C.dim, [4, 3]], [1, C.ego, []]] : [[1, C.ego, []]]) { q.beginPath(); let pen = false; for (const d of trace) { if (d[i] === null) { pen = false; continue; } pen ? q.lineTo(X(d[0]), Y(d[i])) : q.moveTo(X(d[0]), Y(d[i])); pen = true; } q.strokeStyle = col; q.lineWidth = 2; q.setLineDash(dash); q.stroke(); q.setLineDash([]); }
  q.restore();
  if (hover !== null && trace.length) {
    const t = now - 20 * (1 - (hover - L) / (w - L - R)), d = trace.reduce((a, b) => Math.abs(b[0] - t) < Math.abs(a[0] - t) ? b : a), x = X(d[0]);
    q.strokeStyle = C.ink; q.lineWidth = 1; q.beginPath(); q.moveTo(x, top0); q.lineTo(x, h - B); q.stroke();
    const tip = $('tip'); tip.hidden = false; tip.textContent = T('{0} s ago · actual {1}', (now - d[0]).toFixed(1), fix(d[1], 2)) + (cmd ? T(' · target {0}', fix(d[2], 2)) : ''); tip.style.left = Math.max(0, Math.min(w - tip.offsetWidth, x - tip.offsetWidth / 2)) + 'px';
  }
}

// ---- main loop --------------------------------------------------------
function resize() { const dpr = devicePixelRatio || 1; for (const c of [cv, pl]) { c.width = Math.round(c.clientWidth * dpr); c.height = Math.round(c.clientHeight * dpr); } W = $('view').clientWidth; H = $('view').clientHeight; dirty = true; }
const ro = new ResizeObserver(resize); ro.observe($('view')); ro.observe(pl);
function status() {
  const n = $('notice'), a = state && state.age, lost = a && a.pose !== null && a.pose > 0.5 && checked.size > 0, wait = hello && hello.mode === 'watch' && (!a || a.pose === null), alone = wait && a && a.scan !== null, dead = alone && a.scan > 0.5;
  document.body.classList.toggle('stale', !!(lost || dead || (wait && !alone)));
  const est = estimate(), jump = est ? est.jumps : state && state.cars[0].jumps, bad = est ? est.age > 0.5 ? 'Localization stopped' : est.error && (est.error.distance > OFF_M || Math.abs(est.error.angle) > OFF_RAD) ? 'Localization is wrong' : '' : hello && hello.mode === 'watch' && match !== null && match < MATCH ? 'LiDAR does not match the map' : '';
  const broken = bad || (jump && jump.ago !== null && jump.ago < 3 ? 'Position jumped' : '');
  const slow = state && state.sim && state.sim.rate !== null && state.sim.rate < 0.95;
  const ill = a && (['odom', 'scan', 'vesc'].some(k => a[k] > 0.5) || !!(state.cars[0].vesc && state.cars[0].vesc.fault)); // a sensor went silent or the motor controller reports a fault
  if (connected) link(slow || broken && hello.mode === 'sim' && !state.paused ? [slow && T('Simulator too slow'), broken && T(broken)].filter(Boolean).join(', ') : T(hello.mode === 'watch' ? dead ? 'LiDAR signal lost' : alone ? 'LiDAR without position' : wait ? 'Waiting for the car' : lost ? 'Car signal lost' : broken || (ill ? 'Check car state' : 'Watching') : state && state.paused ? 'Simulator paused' : slow || broken ? '' : state && state.hold ? 'Ready' : 'Simulator running'), lost || dead || slow || (ill && !wait) || broken ? 'bad' : wait || state && (state.hold || state.paused) ? 'idle' : 'ok');
  if (performance.now() < sayEnd) return;
  const text = lost ? T('No position for {0} s. Showing the last one.', a.pose.toFixed(1)) : wait && !topics.length ? T('Waiting for the car. Topics appear once the stack is running.') : local() ? T(on(source('map')) ? 'No localization is running, so the map is hidden. This is what the LiDAR sees, with the front of the car up.' : 'No localization is running. This is what the LiDAR sees, with the front of the car up.') : hello && !checked.size ? T('Check a topic on the left to show it here.') : '';
  n.hidden = !text; n.className = lost ? 'bad' : local() ? 'low' : ''; if (text && n.textContent !== text) n.textContent = text;
}
function frame() { status(); if (dirty) { dirty = false; draw(); drawPlot(); } requestAnimationFrame(frame); }
setLang(cfg.lang === 'ko' ? 'ko' : 'en'); readColors(); resize(); drawTopics(); requestAnimationFrame(frame);

if (window.PreviewServer) {
  const s = new window.PreviewServer(), mark = () => { $('pv-sim').setAttribute('aria-pressed', s.mode === 'sim'); $('pv-watch').setAttribute('aria-pressed', s.mode === 'watch'); $('pv-lidar').parentElement.hidden = s.mode === 'sim'; $('pv-lidar').checked = false; only(); };
  const only = () => { const on = $('pv-lidar').checked; $('pv-stack').disabled = $('pv-break').disabled = on; $('pv-stack').checked = !on && s.stack; $('pv-break').checked = !on && !!s.broken; };
  $('preview').hidden = false; send = m => s.send(m);
  const go = m => { if (s.mode !== m) { subscribed = new Set(); s.setMode(m); mark(); } };
  $('pv-sim').onclick = () => go('sim'); $('pv-watch').onclick = () => go('watch'); $('pv-stack').onchange = e => s.setStack(e.target.checked); $('pv-break').onchange = e => s.setBroken(e.target.checked); $('pv-lidar').onchange = e => { subscribed = new Set(); s.setOnly(e.target.checked); only(); };
  mark(); s.start(receive).catch(e => link(T('Could not start the preview: {0}', e.message), 'bad')); window.__pv = s;
} else connect();
})();
