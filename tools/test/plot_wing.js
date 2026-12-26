#!/usr/bin/env node
'use strict';

const fs = require('node:fs');

const columns = 'ms,leg,phase,wing,goal_mdeg,cmd_mdeg,actual_mdeg,servo_cmd_mdeg,servo_mdeg,ready,drive,fault'.split(',');
const labels = {
  leg: ['去程', '返程'],
  phase: ['待发', '巡航', '越野', '飞跃准备', '助跑', '滑翔', '已越障', '接地', '落地恢复', '掉头', '返程对齐', '完赛', '停车'],
  wing: ['中性', '地面下压力', '助跑减阻', '起飞升力', '滑翔'],
  ready: ['等待', '已确认'],
  drive: ['关闭', '允许'],
};

function readSamples(path) {
  const lines = fs.readFileSync(path, 'utf8').replace(/^\uFEFF/, '').split(/\r?\n/);
  if (lines[0].trim() !== columns.join(',')) throw new Error('CSV 表头不匹配');
  const rows = [];
  for (const [index, source] of lines.entries()) {
    const line = source.trim();
    if (!index || !line || line.startsWith('#')) continue;
    const cells = line.split(',').map((cell) => cell.trim());
    if (cells.length !== columns.length) throw new Error(`CSV 第 ${index + 1} 行需要 ${columns.length} 列`);
    const row = Object.fromEntries(columns.map((column, i) => [column, cells[i] ? Number(cells[i]) : NaN]));
    const invalid = columns.find((field) => !Number.isSafeInteger(row[field]) ||
      (labels[field] && !Object.hasOwn(labels[field], row[field])));
    if (invalid) throw new Error(`CSV 第 ${index + 1} 行的 ${invalid} 无效`);
    if (row.ms <= (rows.at(-1)?.ms ?? -1)) throw new Error(`CSV 第 ${index + 1} 行的时间需严格递增且非负`);
    rows.push(row);
  }
  if (!rows.length) throw new Error('CSV 缺少采样数据');
  return rows;
}

function browserReport(rows, labels) {
  const $ = (id) => document.getElementById(id);
  const number = new Intl.NumberFormat('zh-CN', { maximumFractionDigits: 3, useGrouping: false });
  const seconds = (ms) => (ms / 1000).toFixed(3) + ' s';
  const angle = (mdeg) => number.format(mdeg / 1000) + '°';
  const leg = (i) => labels.leg[rows[i].leg];
  const phase = (i) => labels.phase[rows[i].phase];
  const last = rows.length - 1;
  let first = 0, end = last, cursor = 0;
  let plotLeft, plotRight;

  function lowerBound(ms) {
    let low = 0, high = rows.length;
    while (low < high) {
      const mid = Math.floor((low + high) / 2);
      if (rows[mid].ms < ms) low = mid + 1;
      else high = mid;
    }
    return low;
  }

  rows.forEach((row, i) => {
    const prev = rows[i - 1];
    row.speed = prev ? (row.servo_mdeg - prev.servo_mdeg) / (row.ms - prev.ms) : null;
  });
  const changes = rows.flatMap((row, i) => !i || row.wing !== rows[i - 1].wing ? [i] : []);
  const events = changes.map((i, n) => {
    const finish = changes[n + 1] ?? rows.length;
    let ready = i;
    while (ready < finish && !rows[ready].ready) ready++;
    return { i, ready: ready < finish ? ready : null };
  });

  function addRow(table, values) {
    const tr = $(table).insertRow();
    for (const value of values) {
      const td = tr.insertCell();
      if (typeof value === 'string') td.textContent = value;
      else td.append(value);
    }
  }

  function button(text, onClick) {
    const item = document.createElement('button');
    item.type = 'button';
    item.textContent = text;
    item.addEventListener('click', onClick);
    return item;
  }

  function zoom(i, from, to, title) {
    first = Math.max(0, lowerBound(from) - 1);
    end = Math.min(last, lowerBound(to));
    $('view').textContent = title;
    $('cursor').min = first;
    $('cursor').max = end;
    select(i);
  }

  function showZoom(i, from, to, title) {
    zoom(i, from, to, title);
    $('cursor').focus({ preventScroll: true });
    $('charts').scrollIntoView({ block: 'start' });
  }

  function eventButton(event) {
    const { i, ready } = event;
    const start = rows[i].ms;
    return button(seconds(start), () => {
      const delay = ready === null ? '本档未到位' : '到位 ' + (rows[ready].ms - start) + ' ms';
      showZoom(i, start - 150, Math.max(start + 400, (rows[ready]?.ms ?? start) + 150),
        leg(i) + ' · ' + labels.wing[rows[i].wing] + ' · ' + delay);
    });
  }

  for (const event of events) {
    const { i, ready } = event;
    const row = rows[i];
    addRow('events', [eventButton(event), leg(i), phase(i),
      (i ? labels.wing[rows[i - 1].wing] : '初始') + ' → ' + labels.wing[row.wing], angle(row.goal_mdeg),
      ready === null ? '本档未到位' : (rows[ready].ms - row.ms) + ' ms',
      ready === null ? '—' : seconds(rows[ready].ms)]);
  }
  if (!events.length) addRow('events', ['未记录切档']);

  for (const [direction, name] of labels.leg.entries()) {
    const launch = events.find(({ i }) => rows[i].leg === direction && rows[i].wing === 3);
    const airborne = rows.findIndex((row) => row.leg === direction && row.phase === 5);
    const touchdown = airborne < 0 ? -1 : rows.findIndex((row, i) => i > airborne && row.leg === direction && row.phase === 7);
    const start = launch?.i ?? airborne;
    const ground = touchdown < 0 ? null : events.find(({ i }) => i >= touchdown &&
      rows[i].leg === direction && rows[i].wing === 1);
    const finish = ground ? (ground.ready ?? ground.i) : Math.max(start, airborne, touchdown);
    const overview = start < 0 ? '未记录' : button('查看过程', () => showZoom(start,
      rows[start].ms - 250, rows[finish].ms + 300, name + ' · 起飞至地面档恢复'));
    addRow('flights', [name, launch ? eventButton(launch) : '未记录',
      airborne < 0 ? '未记录' : seconds(rows[airborne].ms),
      touchdown < 0 ? '未记录' : seconds(rows[touchdown].ms),
      ground ? eventButton(ground) : '未记录',
      ground?.ready != null ? seconds(rows[ground.ready].ms) : '未确认', overview]);
  }

  const graph = $('timeline');
  const panels = [
    ['翼面相对安装角（°）', [['goal_mdeg', '#aa5809', [5, 4]], ['cmd_mdeg', '#6945ac', [8, 3]], ['actual_mdeg', '#1261a0', []]]],
    ['舵机轴角（°）', [['servo_cmd_mdeg', '#6945ac', [8, 3]], ['servo_mdeg', '#1261a0', []]]],
    ['舵机轴角速度（°/s）', [['speed', '#007763', []]]],
  ];
  const bands = [['ready', '到位', '#007763'], ['drive', '牵引', '#1261a0'], ['fault', '故障', '#ac2a3a']];

  function draw() {
    const width = graph.clientWidth, height = graph.clientHeight;
    const dpr = window.devicePixelRatio || 1;
    graph.width = Math.round(width * dpr);
    graph.height = Math.round(height * dpr);
    const ctx = graph.getContext('2d');
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.font = '12px system-ui, sans-serif';
    plotLeft = 55;
    plotRight = Math.max(plotLeft + 1, width - 30);
    const start = rows[first].ms, range = Math.max(1, rows[end].ms - start);
    const x = (ms) => plotLeft + (ms - start) / range * (plotRight - plotLeft);
    const value = (row, field) => field === 'speed' ? row.speed : row[field] / 1000;
    const activeX = x(rows[cursor].ms);

    function text(content, xx, yy, align = 'left') {
      ctx.fillStyle = '#42526a';
      ctx.textAlign = align;
      ctx.fillText(content, xx, yy);
    }

    function line(x1, y1, x2, y2, color) {
      ctx.beginPath();
      ctx.moveTo(x1, y1);
      ctx.lineTo(x2, y2);
      ctx.strokeStyle = color;
      ctx.lineWidth = 1;
      ctx.stroke();
    }

    const statusTop = height - 79;
    const ticks = first === end ? 0 : Math.max(1, Math.floor((plotRight - plotLeft) / 85));
    for (let i = 0; i <= ticks; i++) {
      const ms = start + range * i / (ticks || 1);
      line(x(ms), 21, x(ms), statusTop + 49, '#e5ebf3');
      text(seconds(ms), x(ms), height - 9, i === 0 ? 'left' : i === ticks ? 'right' : 'center');
    }

    for (const [p, [title, curves]] of panels.entries()) {
      const panelHeight = (statusTop - 8) / panels.length;
      const top = p * panelHeight + 22, bottom = (p + 1) * panelHeight - 6;
      let low = 0, high = 0;
      for (const [field] of curves) {
        for (let i = first; i <= end; i++) {
          const v = value(rows[i], field);
          low = Math.min(low, v);
          high = Math.max(high, v);
        }
      }
      if (high === low) { low--; high++; }
      const y = (v) => bottom - (v - low) / (high - low) * (bottom - top);
      text(title, 4, top - 8);
      for (let i = 0; i <= 4; i++) {
        const v = low + (high - low) * i / 4;
        line(plotLeft, y(v), plotRight, y(v), '#e5ebf3');
        text(number.format(v), plotLeft - 5, y(v) + 4, 'right');
      }
      line(activeX, top, activeX, bottom, '#4b5e76');
      for (const [field, color, dash] of curves) {
        const begin = field === 'speed' ? Math.max(1, first) : first;
        if (begin > end) continue;
        ctx.beginPath();
        ctx.moveTo(x(rows[begin].ms), y(value(rows[begin], field)));
        for (let i = begin + 1; i <= end; i++) {
          const xx = x(rows[i].ms);
          if (field === 'goal_mdeg') ctx.lineTo(xx, y(value(rows[i - 1], field)));
          ctx.lineTo(xx, y(value(rows[i], field)));
        }
        ctx.strokeStyle = color;
        ctx.lineWidth = 2;
        ctx.setLineDash(dash);
        ctx.stroke();
        ctx.setLineDash([]);
        const current = value(rows[cursor], field);
        if (current === null) continue;
        ctx.fillStyle = color;
        ctx.beginPath();
        ctx.arc(activeX, y(current), 3.2, 0, 2 * Math.PI);
        ctx.fill();
      }
    }

    for (const [j, [field, name, color]] of bands.entries()) {
      const top = statusTop + j * 17;
      text(name, 4, top + 11);
      ctx.fillStyle = '#e5ebf3';
      ctx.fillRect(plotLeft, top, plotRight - plotLeft, 12);
      ctx.fillStyle = color;
      let i = first;
      while (i <= end) {
        const begin = i++;
        while (i <= end && Boolean(rows[i][field]) === Boolean(rows[begin][field])) i++;
        if (rows[begin][field]) {
          const left = x(rows[begin].ms), right = i <= end ? x(rows[i].ms) : plotRight;
          ctx.fillRect(Math.min(left, plotRight - 2), top, Math.max(2, right - left), 12);
        }
      }
    }
    line(activeX, statusTop, activeX, statusTop + 46, '#4b5e76');
  }

  function select(i) {
    cursor = Math.max(first, Math.min(end, i));
    const row = rows[cursor];
    $('cursor').value = cursor;
    $('cursor').setAttribute('aria-valuetext', seconds(row.ms) + ' · ' + leg(cursor) + ' · ' + phase(cursor));
    $('readout').textContent = [seconds(row.ms), leg(cursor) + ' · ' + phase(cursor), labels.wing[row.wing],
      '翼面目标 / 指令 / 反馈 ' + [row.goal_mdeg, row.cmd_mdeg, row.actual_mdeg].map(angle).join(' / '),
      '舵机指令 / 反馈 ' + [row.servo_cmd_mdeg, row.servo_mdeg].map(angle).join(' / '),
      '舵机角速度 ' + (row.speed === null ? '—' : number.format(row.speed) + ' °/s'),
      '到位 ' + labels.ready[row.ready], '牵引 ' + labels.drive[row.drive], '故障 ' + (row.fault || '正常'),
    ].join('　');
    draw();
  }

  function point(event) {
    const x = event.clientX - graph.getBoundingClientRect().left;
    const fraction = Math.max(0, Math.min(1, (x - plotLeft) / (plotRight - plotLeft)));
    const ms = rows[first].ms + fraction * (rows[end].ms - rows[first].ms);
    const i = lowerBound(ms);
    const nearest = i > first && ms - rows[i - 1].ms <= rows[i].ms - ms ? i - 1 : i;
    if (nearest !== cursor) select(nearest);
  }

  graph.addEventListener('pointerdown', point);
  graph.addEventListener('pointermove', (event) => { if (event.pointerType !== 'touch') point(event); });
  $('cursor').addEventListener('input', () => select(Number($('cursor').value)));
  const overview = () => zoom(cursor, rows[0].ms, rows[last].ms, '全程');
  $('reset').addEventListener('click', overview);
  new ResizeObserver(draw).observe(graph);
  overview();
}

function makeReport(rows) {
  return `<!doctype html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>TC377 V0.21 机翼姿态与舵机仿真</title>
<style>
  * { box-sizing: border-box }
  body { margin: 0; background: #eff4f9; color: #182439; font: 15px/1.55 system-ui, sans-serif }
  main { max-width: 1200px; margin: auto; padding: 24px clamp(10px, 3vw, 32px) }
  h1 { font-size: clamp(24px, 4vw, 34px); margin: 0 }
  h2 { font-size: 18px; margin: 0 0 8px }
  section { background: #fff; border: 1px solid #dbe2ec; border-radius: 12px; padding: 14px; margin: 14px 0 }
  p { margin: 6px 0 }
  .note { color: #42526a; font-size: 13px }
  .scroll { overflow-x: auto }
  table { width: 100%; border-collapse: collapse; white-space: nowrap; font-variant-numeric: tabular-nums }
  th, td { text-align: left; padding: 6px 12px 6px 0; border-bottom: 1px solid #dbe2ec }
  button { font: inherit; color: #1261a0; cursor: pointer; background: none; border: 0; padding: 0; text-decoration: underline }
  .controls, .legend { display: flex; flex-wrap: wrap; align-items: center; gap: 6px 18px }
  .controls { margin-bottom: 8px }
  #cursor { flex: 1 0 120px; min-width: 0 }
  #timeline { display: block; width: 100%; height: 419px; cursor: crosshair }
  #readout { margin: 0; padding: 8px 10px; background: #eff4f9; border-radius: 6px; font-variant-numeric: tabular-nums }
</style>
</head>
<body>
<main>
  <h1>TC377 V0.21 机翼姿态与舵机仿真</h1>
  <p class="note"><strong>仿真参数未实测。</strong>角度、舵机响应和到位时间均为仿真值。</p>
  <section>
    <h2>去程与返程飞跃</h2>
    <div class="scroll"><table>
      <thead><tr><th>赛段</th><th>起飞升力档</th><th>离地进入滑翔</th><th>首次接地</th><th>切回地面档</th><th>地面档到位</th><th>时间窗</th></tr></thead>
      <tbody id="flights"></tbody>
    </table></div>
  </section>
  <section id="charts">
    <h2>角度、速度与状态</h2>
    <div class="controls"><strong id="view"></strong><button id="reset" type="button">查看全程</button>
      <input id="cursor" aria-label="采样帧" type="range" step="1">
    </div>
    <div class="legend note"><span style="color:#aa5809">╌ 翼面目标</span><span style="color:#6945ac">╌ 平滑指令 / 舵机指令</span>
      <span style="color:#1261a0">━ 角度反馈</span><span style="color:#007763">━ 舵机角速度</span></div>
    <canvas id="timeline" aria-label="机翼与舵机的角度、速度和状态时间线，可通过采样帧滑块逐帧查看"></canvas>
    <p id="readout"></p>
    <p class="note">在图上悬停、点击或移动滑块可逐帧查看。角速度取相邻舵机反馈角之差除以实际采样间隔。色带亮起分别表示到位确认、牵引允许与故障发生。</p>
  </section>
  <section>
    <h2>翼面切档与到位时间</h2>
    <div class="scroll"><table>
      <thead><tr><th>切档时间</th><th>赛段</th><th>阶段</th><th>翼面档位</th><th>目标角</th><th>到位耗时</th><th>确认时间</th></tr></thead>
      <tbody id="events"></tbody>
    </table></div>
    <p class="note">点击切档时间放大，再用「查看全程」复位。到位耗时从切档帧算起，取下一次切档前首个到位确认帧。</p>
  </section>
</main>
<script>(${browserReport.toString()})(${JSON.stringify(rows)},${JSON.stringify(labels)});</script>
</body>
</html>
`;
}

try {
  const args = process.argv.slice(2);
  if (args.length !== 2) throw new Error('用法：node plot_wing.js 输入.csv 输出.html');
  fs.writeFileSync(args[1], makeReport(readSamples(args[0])), 'utf8');
} catch (error) {
  console.error(error.message);
  process.exitCode = 1;
}
