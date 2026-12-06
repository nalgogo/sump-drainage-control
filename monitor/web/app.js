/* View only: accepts real server packets. It never generates measurements. */
(() => {
  const root = document.getElementById('live-drainage-console');
  const q = id => root.querySelector('#' + id);
  const NS = 'http://www.w3.org/2000/svg';
  const fallback = { upper_cm: 5, danger_cm: 4, basic_on_cm: 3.5, early_on_cm: 2.5,
    drain_off_cm: 1.5, prediction_horizon_s: 40, calibration_min_cm: 1.4 };
  let packet = null, networkError = false, point = 'LT-01', view = 'overview';
  const visible = { level: true, forecast: true, drain: true, fill: true };
  const finite = v => typeof v === 'number' && Number.isFinite(v);
  const fmt = (v, d = 2) => finite(v) ? v.toFixed(d) : '—';
  const text = (id, value) => { q(id).textContent = value; };
  const stamp = at => finite(at) ? new Date(at * 1000).toLocaleString('ko-KR', { hour12: false }) : '—';
  const svgEl = (tag, attrs = {}, value) => {
    const n = document.createElementNS(NS, tag);
    Object.entries(attrs).forEach(([key, val]) => n.setAttribute(key, val));
    if (value !== undefined) n.textContent = value;
    return n;
  };
  const tx = (svg, x, y, value, attrs = {}) => svg.append(svgEl('text', { x, y, ...attrs }, value));
  function current() {
    const p = packet || {}, s = p.latest || {}, cfg = p.settings || fallback;
    const fresh = !!p.sensor_fresh && !networkError;
    const badQuality = ['WARMUP', 'UNCALIBRATED', 'ADC_SATURATED', 'BELOW_CAL_RANGE', 'ABOVE_CAL_RANGE', 'ABOVE_USABLE_RANGE'].includes(s.sensor_quality);
    const validLevel = fresh && !badQuality && finite(s.level_est_cm);
    const output = p.board_output || {};
    const outputFresh = !!output.fresh && !networkError;
    const lowQuality = ['LOW_SENS', 'EDGE_EST'].includes(s.sensor_quality);
    const op = p.operation || s;
    const phase = op.phase || s.phase;
    const method = Number(p.operation ? op.method : s.method) || null;
    const scenario = Number(p.operation ? op.scenario : s.scenario) || null;
    const automatic = ['PREPARE', 'SCENARIO', 'DRAIN_TAIL'].includes(phase) && [1, 2, 3].includes(method);
    const forecast = validLevel && !lowQuality && method === 3 && finite(s.predicted40_cm) &&
      s.pwm_A === 0 && (!outputFresh || output.a === 0) ? s.predicted40_cm : null;
    return { p, s, cfg, fresh, validLevel, output, outputFresh, lowQuality, op, phase,
      method, scenario, automatic, forecast, h: validLevel ? s.level_est_cm : null,
      a: outputFresh ? output.a : null, b: outputFresh ? output.b : null };
  }
  function modeName(c) {
    if (!c.p.connected || networkError) return '—';
    if (c.op.reason) return '실험 종료';
    if (['PREPARE', 'SCENARIO', 'DRAIN_TAIL'].includes(c.phase))
      return ({ 1: 'M1 기본 제어', 2: 'M2 조기 제어', 3: 'M3 상승속도 예측' })[c.method] || '자동 실험';
    if (c.phase === 'REMOTE') return 'Blynk 수동';
    if (['BEFORE', 'AFTER', 'DRAIN_STEP', 'FILL_STEP'].includes(c.phase)) return '펌프 스텝 시험';
    if (c.phase === 'CALIBRATE') return '센서 보정';
    if (c.phase === 'MONITOR') return '일반 모니터링';
    return c.phase || '장치 정보 대기';
  }
  function paintStatus(c) {
    let label = '연결 대기', message = '장치 데이터를 기다리고 있습니다.', color = 'var(--oc-sub)', bg = 'var(--oc-panel)';
    if (networkError) { label = '서버 연결 끊김'; message = '웹서버와 연결되지 않았습니다. 표시된 과거 기록은 현재 상태가 아닙니다.'; color = 'var(--oc-bad)'; bg = 'var(--oc-badbg)'; }
    else if (c.p.connected && c.p.freshness_known === false) { label = '갱신 시각 미확인'; message = 'Blynk 저장값입니다. PC 수신 시각을 보내는 텔레메트리를 연결하면 현재 상태를 판정할 수 있습니다.'; color = 'var(--oc-warn)'; bg = 'var(--oc-warnbg)'; }
    else if (c.p.logging_paused) { label = 'CSV 출력 중지'; message = '센서 행 출력이 중지되어 있습니다. 이 상태만으로 펌프 정지를 판단하지 않습니다.'; color = 'var(--oc-warn)'; bg = 'var(--oc-warnbg)'; }
    else if (packet && !c.p.connected && c.p.source !== 'none') { label = '장치 수신 중단'; message = '수집 입력을 확인하세요. 최종 수신값을 현재값으로 표시하지 않습니다.'; color = 'var(--oc-bad)'; bg = 'var(--oc-badbg)'; }
    else if (c.p.connected && !c.fresh) { label = '센서 수신 지연'; message = '새 센서 행이 들어오지 않아 현재 수위와 예측을 확인할 수 없습니다.'; color = 'var(--oc-warn)'; bg = 'var(--oc-warnbg)'; }
    else if (c.fresh && !c.validLevel) { label = '유효 수위 없음'; message = '센서 품질: ' + (c.s.sensor_quality || '미확인') + '. 수위를 0으로 대체하지 않습니다.'; color = 'var(--oc-warn)'; bg = 'var(--oc-warnbg)'; }
    else if (c.validLevel && c.h >= c.cfg.upper_cm) { label = '상한 수위'; message = '수위 추정 5.0 cm 이상. 장치의 정지 이벤트와 출력 보고값을 확인하세요.'; color = 'var(--oc-bad)'; bg = 'var(--oc-badbg)'; }
    else if (c.validLevel && c.h > c.cfg.danger_cm) { label = '위험 수위'; message = '수위 추정 4.0 cm 초과' + (c.lowQuality ? ' · 저감도로 변화율·예측 미표시' : ''); color = 'var(--oc-bad)'; bg = 'var(--oc-badbg)'; }
    else if (c.validLevel && c.lowQuality) { label = '센서 저감도'; message = '수위 추정값은 표시하며 변화율과 예측은 사용하지 않습니다.'; color = 'var(--oc-warn)'; bg = 'var(--oc-warnbg)'; }
    else if (c.validLevel) { label = '수신 정상'; message = c.a > 0 ? '배수 A 출력 중 · 예측값은 배수 중 표시하지 않습니다.' : '실제 센서 수신값을 표시하고 있습니다.'; color = 'var(--oc-good)'; }
    text('lm-connection', label);
    q('lm-connection').style.color = color;
    const severity = q('lm-severity'); severity.replaceChildren();
    const dot = document.createElement('span'); dot.className = 'oc-dot'; severity.append(dot, label);
    severity.style.color = color; text('lm-alert-text', message); q('lm-alert').style.background = bg;
    text('lm-age', finite(c.p.sample_age_s) ? '센서 수신 ' + c.p.sample_age_s.toFixed(1) + ' s 전' : '미수신');
    text('lm-source', c.p.source === 'blynk' ? 'Blynk 클라우드 조회' : c.p.source === 'serial' ? 'USB 직접 수집' : c.p.source === 'bridge' ? '브리지 수집' : '입력 연결 대기');
    text('lm-sensor-state', c.validLevel ? c.s.sensor_quality : '유효 센서 값 없음');
    text('lm-protocol', c.p.source === 'blynk' ? 'HTTPS · ' + (c.p.freshness_known === false ? '저장값' : '수신 시각 포함') : c.s.protocol_columns ? 'CSV ' + c.s.protocol_columns + '열' : 'CSV 형식 —');
    text('lm-method', modeName(c));
    text('lm-scenario', c.p.connected && c.method && c.scenario ? 'S' + c.scenario : '—');
    text('lm-phase', c.p.connected && !networkError ? c.phase || '—' : '—');
    text('lm-elapsed', c.fresh && finite(c.s.time_s) ? c.s.time_s.toFixed(1) + ' s' : '—');
    text('lm-updated', '마지막 센서 수신 ' + stamp(c.s.received_at));
    text('lm-reading-label', c.validLevel ? '현재 수위 · 센서 추정' : c.p.cloud_stored ? 'Blynk 저장 수위 · 시각 미확인' : c.p.last_valid ? '최종 유효값 · 현재 미확인' : '유효 수위 없음');
    text('lm-web-status', networkError ? '연결 끊김' : packet ? '정상' : '연결 대기');
    text('lm-input-status', c.p.source === 'blynk' ? 'Blynk HTTPS · ' + (c.p.connected ? '조회 성공' : '조회 중단') : c.p.source === 'serial' ? 'USB · ' + (c.p.connected ? '연결됨' : '연결 안 됨') : c.p.source === 'bridge' ? '브리지 · ' + (c.p.connected ? '수신 중' : '수신 중단') : '—');
    text('lm-device', c.p.device || '장치 정보 미수신');
    text('lm-sensor-at', stamp(c.s.received_at)); text('lm-output-at', stamp(c.output.received_at));
    text('lm-csv-state', !packet ? '미확인' : c.p.logging_paused ? '출력 중지' : c.s.received_at ? '센서 행 수신 이력 있음' : '센서 행 대기');
    text('lm-quality-full', c.s.sensor_quality || '미수신');
    text('lm-footer', c.p.connection_error ? '수집 연결: ' + c.p.connection_error : c.p.device || (c.p.connected ? '수집 입력 연결됨' : '장치 연결 전 · 측정값 없음'));
  }
  function detail(c) {
    text('lm-point-tag', point);
    let rows;
    if (point === 'LT-01') {
      text('lm-point-name', '수위 센서');
      rows = [['현재 수위 추정', fmt(c.h) + ' cm'], ['센서 품질', c.fresh ? c.s.sensor_quality || '—' : '현재 미확인'],
        ['필터 ADC', c.fresh ? fmt(c.s.adc_filtered, 1) : '—'],
        ['약 3 s 변화율', fmt(c.fresh && !c.lowQuality ? c.s.sensor_rate_cm_s : null, 3) + ' cm/s'],
        ['순유량 추정', fmt(c.fresh && !c.lowQuality ? c.s.sensor_net_ml_s : null) + ' mL/s'],
        [c.p.cloud_stored ? 'Blynk 저장 수위 · 시각 미확인' : '최종 유효수위', fmt((c.p.last_valid || {}).level_est_cm) + ' cm']];
      text('lm-detail-note', '순유량은 수위 변화율 기반 추정값이며 개별 펌프의 실제 토출 유량과 구분합니다.');
    } else {
      const a = point === 'P-01', value = a ? c.a : c.b, last = a ? c.output.a : c.output.b;
      text('lm-point-name', a ? '배수펌프 A' : '유입펌프 B');
      rows = [['현재 보드 PWM', finite(value) ? value + ' / 255' : '확인 불가'],
        ['듀티비', fmt(finite(value) ? value / 255 * 100 : null) + ' %'],
        ['출력 상태', value === null ? '확인 불가' : value > 0 ? '출력 ON' : '출력 OFF'],
        ['최종 보고 PWM', finite(last) ? last + ' / 255' : '—'],
        ['보고 근거', c.output.basis || '—'], ['운전 피드백', '미구성']];
      text('lm-detail-note', '보드의 출력 보고값입니다. 수신이 지연되면 ON·OFF를 추정하지 않습니다.');
    }
    q('lm-point-rows').replaceChildren(...rows.map(row => { const tr = document.createElement('tr'); row.forEach(value => { const td = document.createElement('td'); td.textContent = value; tr.append(td); }); return tr; }));
    q('lm-forecast-key').hidden = c.method !== 3;
    const message = c.method !== 3 ? '현재 제어 방식에서 예측을 사용하지 않습니다.' : !c.fresh ? '예측 데이터 수신 대기' : c.a > 0 || c.s.pwm_A > 0 ? 'DRAIN_ON · 배수 중 예측 중단' : '예측 상태 ' + (c.s.prediction_status || '미수신') + '  |  10 s 추세 ' + fmt(c.s.trend10_cm_s, 3) + ' cm/s  |  40 s 후 ' + fmt(c.forecast) + ' cm';
    text('lm-prediction', !packet ? '예측 데이터 미수신' : message);
  }
  function events(c) {
    const list = c.p.events || [];
    if (!list.length) {
      const tr = document.createElement('tr'), td = document.createElement('td'); td.colSpan = 3; td.textContent = '수신된 이벤트가 없습니다.'; tr.append(td); q('lm-event-rows').replaceChildren(tr); return;
    }
    q('lm-event-rows').replaceChildren(...list.map(event => { const tr = document.createElement('tr');
      [stamp(event.received_at), event.kind, event.message].forEach((value, i) => { const td = document.createElement('td'); td.textContent = value || '—'; if (i === 1 && /STOP|END|ERROR/.test(event.kind)) td.className = 'oc-warn'; tr.append(td); }); return tr; }));
  }
  function process(c) {
    if (view !== 'overview') return;
    const svg = q('lm-process'), w = Math.max(235, svg.getBoundingClientRect().width || 470), compact = w < 340;
    svg.setAttribute('viewBox', `0 0 ${w} ${compact ? 285 : 245}`); svg.replaceChildren();
    svg.append(svgEl('title', {}, c.validLevel ? '센서에서 수신한 수위와 보드 출력값' : '현재 유효 센서 수신값 없음. 표시 범위 0–5 cm.'));
    const x = w * .34, tw = w * .33, top = 58, bottom = 199, height = bottom - top, cx = x + tw / 2, py = compact ? 228 : 169;
    svg.append(svgEl('path', { d: `M ${x} ${top} V ${bottom} H ${x + tw} V ${top}`, fill: 'none', stroke: 'var(--oc-sub)', 'stroke-width': 2 }));
    const last = c.p.last_valid || {}, level = c.validLevel ? c.h : last.level_est_cm;
    if (finite(level)) { const hh = Math.min(5, Math.max(0, level)) / 5 * height;
      svg.append(svgEl('rect', { x: x + 2, y: bottom - hh, width: tw - 4, height: Math.max(0, hh - 1), fill: c.validLevel ? 'var(--oc-water)' : 'var(--oc-soft)' }));
      svg.append(svgEl('line', { x1: x + 2, x2: x + tw - 2, y1: bottom - hh, y2: bottom - hh, stroke: c.validLevel ? 'var(--oc-watersurface)' : 'var(--oc-sub)', 'stroke-width': 1.5 }));
    }
    const refs = [[5, c.automatic ? '상한 정지 5.0' : '표시 상한 5.0', 'var(--oc-bad)'], [4, '위험 4.0', 'var(--oc-warn)']];
    if (c.automatic) refs.push([1.5, 'OFF 1.5', 'var(--oc-sub)'], [c.method === 2 ? 2.5 : 3.5, 'ON ' + (c.method === 2 ? '2.5' : '3.5'), 'var(--oc-sub)']);
    refs.forEach(([v, label, color]) => { const yy = bottom - height * v / 5; svg.append(svgEl('line', { x1: x - 5, x2: x + tw + 5, y1: yy, y2: yy, stroke: color, 'stroke-width': 1, 'stroke-dasharray': '3 3' })); tx(svg, x + tw + 7, yy + (v === 5 ? 12 : -4), label, { style: `fill:${color}` }); });
    tx(svg, cx, 23, 'LT-01', { 'text-anchor': 'middle' });
    svg.append(svgEl('line', { x1: cx, x2: cx, y1: 28, y2: top + 5, stroke: 'var(--oc-sub)', 'stroke-width': 1 }));
    svg.append(svgEl('circle', { cx, cy: 41, r: 9, fill: 'var(--oc-panel)', stroke: point === 'LT-01' ? 'var(--oc-blue)' : 'var(--oc-sub)', 'stroke-width': 1.5 })); tx(svg, cx, 45, 'LT', { 'text-anchor': 'middle', style: 'font-size:11px' });
    tx(svg, cx, 139, finite(level) ? level.toFixed(2) : '—', { 'text-anchor': 'middle', class: 'oc-process-value' });
    tx(svg, cx, 156, c.validLevel ? 'cm' : finite(level) ? 'cm · 최종값' : '미수신', { 'text-anchor': 'middle' });
    const lx = w * .13, rx = w * .86;
    svg.append(svgEl('path', { d: compact ? `M ${lx} ${py - 16} V 105 H ${x}` : `M 8 105 H ${x}`, stroke: 'var(--oc-sub)', 'stroke-width': 2, fill: 'none' }));
    svg.append(svgEl('path', { d: compact ? `M ${x + tw} 177 H ${rx} V ${py - 16}` : `M ${x + tw} ${py} H ${w - 8}`, stroke: 'var(--oc-sub)', 'stroke-width': 2, fill: 'none' }));
    function pump(xx, yy, title, value, key) { const color = value > 0 ? 'var(--oc-blue)' : 'var(--oc-sub)'; svg.append(svgEl('circle', { cx: xx, cy: yy, r: 15, fill: 'var(--oc-panel)', stroke: point === key ? 'var(--oc-blue)' : color, 'stroke-width': point === key ? 2.5 : 1.5 }));
      if (finite(value)) svg.append(svgEl('path', { d: `M ${xx - 5} ${yy - 7} L ${xx + 7} ${yy} L ${xx - 5} ${yy + 7} Z`, fill: color }));
      else tx(svg, xx, yy + 4, '—', { 'text-anchor': 'middle' });
      tx(svg, xx, compact ? yy + 29 : yy - 35, title, { 'text-anchor': 'middle' }); tx(svg, xx, compact ? yy + 45 : yy - 20, finite(value) ? 'PWM ' + value : '미확인', { 'text-anchor': 'middle' }); }
    pump(lx, compact ? py : 105, 'B · 유입', c.b, 'P-02'); pump(rx, py, 'A · 배수', c.a, 'P-01');
    if (!compact) tx(svg, cx, 227, 'SUMP-01 · 실제 수심 기준', { 'text-anchor': 'middle', style: 'fill:var(--oc-sub)' });
  }
  function chart(c) {
    if (view !== 'overview') return;
    const svg = q('lm-chart'), d3 = window.d3; if (!d3) return;
    const w = Math.max(235, svg.getBoundingClientRect().width || 660), h = 266, left = 49, right = w - 13, top = 24, bottom = 170, ptop = 201, pbottom = 231;
    const now = finite(c.p.server_time) ? c.p.server_time : Date.now() / 1000, minutes = Number(q('lm-minutes').value);
    const gap = c.cfg.chart_gap_s || 2;
    const rows = (c.p.history || []).map(row => ['WARMUP', 'UNCALIBRATED', 'ADC_SATURATED', 'BELOW_CAL_RANGE', 'ABOVE_CAL_RANGE', 'ABOVE_USABLE_RANGE'].includes(row.sensor_quality) ? { ...row, level_est_cm: null } : row), future = c.forecast === null ? [] : [{ t: c.s.received_at, h: c.h }, { t: c.s.received_at + 40, h: c.forecast }];
    const x = d3.scaleLinear().domain([now - minutes * 60, now + (future.length ? 40 : 0)]).range([left, right]);
    const y = d3.scaleLinear().domain([0, 5]).range([bottom, top]), p = d3.scaleLinear().domain([0, 255]).range([pbottom, ptop]);
    svg.setAttribute('viewBox', `0 0 ${w} ${h}`); svg.replaceChildren();
    svg.append(svgEl('title', {}, rows.length ? '실제 수신 시간 기준 수위와 펌프 출력 기록' : '센서 데이터 미수신. 생성된 곡선이나 측정값 없음.'));
    svg.append(svgEl('rect', { x: left, y: top, width: right - left, height: bottom - top, fill: 'none', stroke: 'var(--oc-border)', 'stroke-width': 1, 'data-chart-frame': '' }));
    [0, 1, 2, 3, 4, 5].forEach(v => { svg.append(svgEl('line', { x1: left, x2: right, y1: y(v), y2: y(v), stroke: 'var(--oc-grid)', 'stroke-width': 1 })); tx(svg, left - 8, y(v) + 4, String(v), { 'text-anchor': 'end' }); });
    const references = [[5, c.automatic ? '상한 정지 5.0' : '표시 상한 5.0', 'var(--oc-bad)'], [4, '위험 4.0', 'var(--oc-warn)']];
    if (c.automatic) references.push([1.5, 'OFF 1.5', 'var(--oc-sub)']);
    references.forEach(([v, title, color]) => { svg.append(svgEl('line', { x1: left, x2: right, y1: y(v), y2: y(v), stroke: color, 'stroke-width': 1, 'stroke-dasharray': '3 4' })); tx(svg, right - 3, y(v) + (v === 5 ? 12 : -4), title, { 'text-anchor': 'end', style: `fill:${color}` }); });
    const defs = svgEl('defs'), clip = svgEl('clipPath', { id: 'lm-chart-clip' }); clip.append(svgEl('rect', { x: left, y: top, width: right - left, height: bottom - top })); defs.append(clip); svg.append(defs);
    // Split at missing/invalid readings, restarts, and source-specific reception gaps.
    const segments = []; let segment = [];
    for (const row of rows) { const previous = segment[segment.length - 1];
      if (!finite(row.level_est_cm) || (previous && (row.received_at - previous.received_at > gap || row.time_s < previous.time_s - 1))) { if (segment.length) segments.push(segment); segment = []; }
      if (finite(row.level_est_cm)) segment.push(row); }
    if (segment.length) segments.push(segment);
    if (visible.level) for (const group of segments) svg.append(svgEl('path', { d: d3.line().x(d => x(d.received_at)).y(d => y(d.level_est_cm))(group), fill: 'none', stroke: 'var(--oc-blue)', 'stroke-width': 1.8, 'clip-path': 'url(#lm-chart-clip)' }));
    if (visible.forecast && future.length) svg.append(svgEl('path', { d: d3.line().x(d => x(d.t)).y(d => y(d.h))(future), fill: 'none', stroke: 'var(--oc-purple)', 'stroke-width': 1.8, 'stroke-dasharray': '5 4', 'clip-path': 'url(#lm-chart-clip)' }));
    svg.append(svgEl('rect', { x: left, y: ptop, width: right - left, height: pbottom - ptop, fill: 'var(--oc-soft)' }));
    for (const key of ['drain', 'fill']) if (visible[key] && rows.length) { const field = key === 'drain' ? 'pwm_A' : 'pwm_B';
      const groups = []; let group = [];
      for (const row of rows) { if (group.length && row.received_at - group[group.length - 1].received_at > gap) { groups.push(group); group = []; } group.push(row); } if (group.length) groups.push(group);
      for (const g of groups) svg.append(svgEl('path', { d: d3.line().curve(d3.curveStepAfter).x(d => x(d.received_at)).y(d => p(d[field]))(g), fill: 'none', stroke: key === 'drain' ? 'var(--oc-sub)' : 'var(--oc-good)', 'stroke-width': 1.4, 'stroke-dasharray': key === 'fill' ? '4 2' : 'none' })); }
    if (!rows.length) tx(svg, (left + right) / 2, 105, '수신 데이터 없음', { 'text-anchor': 'middle', style: 'font-size:12px' });
    tx(svg, left, 13, '수위 추정 (cm)', { class: 'axis-title', 'data-axis': 'y' }); tx(svg, left, 191, '펌프 PWM (0–255)'); tx(svg, left - 7, ptop + 4, '255', { 'text-anchor': 'end' }); tx(svg, left - 7, pbottom + 3, '0', { 'text-anchor': 'end' });
    const ticks = x.ticks(w < 420 ? 3 : 5);
    ticks.forEach((t, i) => tx(svg, x(t), pbottom + 16, new Date(t * 1000).toLocaleTimeString('ko-KR', { hour12: false, minute: '2-digit', second: '2-digit' }), { 'text-anchor': i === 0 ? 'start' : i === ticks.length - 1 ? 'end' : 'middle' }));
    tx(svg, right, h - 3, '수신 시각', { class: 'axis-title', 'data-axis': 'x', 'text-anchor': 'end' });
    if (!rows.length) return;
    const guide = svgEl('line', { y1: top, y2: pbottom, stroke: 'var(--oc-sub)', 'stroke-width': 1, 'stroke-dasharray': '2 3', visibility: 'hidden', 'data-chart-hover-guide': '' }); svg.append(guide);
    const mark = svgEl('circle', { r: 3, fill: 'var(--oc-panel)', stroke: 'var(--oc-blue)', 'stroke-width': 1.5, visibility: 'hidden', 'data-chart-hover-marker': '' }); svg.append(mark);
    const hit = svgEl('rect', { x: left, y: top, width: right - left, height: pbottom - top, fill: 'transparent', 'data-chart-hit': '', 'data-chart-hover-overlay': 'cross-series' }); svg.append(hit);
    let pinned = false;
    const tip = q('lm-tooltip');
    function hover(event) {
      const [xx] = d3.pointer(event, svg), px = Math.min(right, Math.max(left, xx)), at = x.invert(px);
      const i = d3.bisector(d => d.received_at).left(rows, at), a = rows[Math.max(0, i - 1)], b = rows[Math.min(rows.length - 1, i)];
      let hValue = null;
      if (a && b && a !== b && b.received_at - a.received_at <= gap && finite(a.level_est_cm) && finite(b.level_est_cm)) hValue = a.level_est_cm + (b.level_est_cm - a.level_est_cm) * (at - a.received_at) / (b.received_at - a.received_at);
      const predValue = future.length && at >= future[0].t && at <= future[1].t ? future[0].h + (future[1].h - future[0].h) * (at - future[0].t) / 40 : null;
      const value = visible.level && finite(hValue) ? hValue : visible.forecast ? predValue : null;
      guide.setAttribute('x1', px); guide.setAttribute('x2', px); guide.setAttribute('visibility', 'visible'); mark.setAttribute('visibility', finite(value) && value >= 0 && value <= 5 ? 'visible' : 'hidden');
      if (finite(value)) { mark.setAttribute('cx', px); mark.setAttribute('cy', y(value)); }
      tip.replaceChildren();
      function tipRow(label, value) { const div = document.createElement('div'), one = document.createElement('span'), two = document.createElement('span'); one.textContent = label; two.textContent = value; div.append(one, two); tip.append(div); }
      tipRow('수신 시각', new Date(at * 1000).toLocaleTimeString('ko-KR', { hour12: false }));
      if (visible.level) tipRow('수위 추정', fmt(hValue) + ' cm'); if (visible.forecast && future.length) tipRow('외삽 예측', fmt(predValue) + ' cm');
      const held = a && at >= a.received_at && at - a.received_at <= gap ? a : null;
      if (visible.drain) tipRow('배수 A', held ? String(held.pwm_A) : '—'); if (visible.fill) tipRow('유입 B', held ? String(held.pwm_B) : '—');
      tip.hidden = false; tip.style.left = Math.max(8, Math.min(w - 185, px + 12)) + 'px'; tip.style.top = '45px';
    }
    hit.addEventListener('pointermove', e => { if (!pinned) hover(e); }); hit.addEventListener('pointerleave', () => { if (!pinned) { tip.hidden = true; guide.setAttribute('visibility', 'hidden'); mark.setAttribute('visibility', 'hidden'); } }); hit.addEventListener('click', e => { pinned = !pinned; hover(e); });
  }
  function render(value = packet, error = networkError) {
    packet = value; networkError = error;
    const c = current(); paintStatus(c); detail(c); events(c); q('lm-tooltip').hidden = true; process(c); chart(c);
  }
  root.querySelectorAll('[data-point]').forEach(button => button.addEventListener('click', () => { point = button.dataset.point; root.querySelectorAll('[data-point]').forEach(other => other.setAttribute('aria-pressed', String(other === button))); detail(current()); process(current()); }));
  root.querySelectorAll('[data-view]').forEach(button => button.addEventListener('click', () => { view = button.dataset.view; root.querySelectorAll('[data-view]').forEach(other => other.setAttribute('aria-selected', String(other === button))); q('lm-overview').hidden = view !== 'overview'; q('lm-events').hidden = view === 'connection'; q('lm-connection-panel').hidden = view !== 'connection'; render(); }));
  root.querySelectorAll('[data-series]').forEach(button => button.addEventListener('click', () => { const key = button.dataset.series; visible[key] = !visible[key]; button.setAttribute('aria-pressed', String(visible[key])); q('lm-tooltip').hidden = true; chart(current()); }));
  q('lm-minutes').addEventListener('change', () => { if (window.DrainageMonitor.onRangeChange) window.DrainageMonitor.onRangeChange(); else render(); });
  new ResizeObserver(() => { process(current()); chart(current()); }).observe(root.querySelector('.oc-main'));
  window.DrainageMonitor = { render, minutes: () => Number(q('lm-minutes').value), onRangeChange: null };
  render(null, false);
  if (document.fonts) document.fonts.ready.then(() => render());
})();
