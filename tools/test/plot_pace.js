#!/usr/bin/env node
'use strict';

const fs = require('node:fs');

const columns = 'ms,leg,along_mm,remaining_mm,obs,element,phase,lead_mm,goal,ref,fused,actual,late,gaps'.split(',');
const elements = ['无', '坡道', '颠簸路段', '人工草坪', '锥桶'];
const phases = ['停止', '巡航', '提前调速', '区内稳速', '恢复', '谨慎'];
const terrainColors = ['#6e7786', '#a44100', '#8548a4', '#14684e', '#2354a1'];

function readSamples(path) {
  const lines = fs.readFileSync(path, 'utf8').replace(/^\uFEFF/, '').split(/\r?\n/);
  if (lines[0].trim() !== columns.join(',')) {
    throw new Error('CSV 表头不匹配');
  }
  const samples = [];
  for (let i = 1; i < lines.length; i++) {
    const line = lines[i].trim();
    if (!line || /^#/.test(line) || /^BYPASS\b/i.test(line)) continue;
    const cells = line.split(',').map((cell) => cell.trim());
    if (cells.length !== columns.length) throw new Error(`CSV 第 ${i + 1} 行需要 ${columns.length} 列`);
    const row = Object.fromEntries(columns.map((column, j) => [
      column, column === 'obs' ? cells[j] : cells[j] === '' ? null : Number(cells[j]),
    ]));
    const invalid = columns.find((column) =>
      column !== 'obs' && !(column === 'remaining_mm' && row[column] === null) && !Number.isFinite(row[column]));
    if (invalid) throw new Error(`CSV 第 ${i + 1} 行的 ${invalid} 无效`);
    if (![0, 1].includes(row.leg) || !elements[row.element] || !phases[row.phase]) {
      throw new Error(`CSV 第 ${i + 1} 行的路段、类别或阶段无效`);
    }
    if (samples.length && row.ms <= samples.at(-1).ms) {
      throw new Error(`CSV 第 ${i + 1} 行的时间未递增`);
    }
    samples.push(row);
  }
  if (!samples.length) throw new Error('CSV 缺少采样数据');
  return samples;
}

function findZones(samples) {
  const zones = [];
  let previous, approach, entryEstimate, current;
  for (const row of samples) {
    if (previous?.leg !== row.leg) {
      approach = entryEstimate = current = null;
    }
    if (row.phase === 3 && row.element !== 0) {
      if (!current || current.element !== row.element) {
        const entryMm = entryEstimate ? entryEstimate.along_mm + entryEstimate.remaining_mm : row.along_mm;
        const travelled = row.along_mm - (previous?.along_mm ?? row.along_mm);
        const entryMs = travelled > 0 && entryMm >= previous.along_mm && entryMm <= row.along_mm
          ? previous.ms + (row.ms - previous.ms) * (entryMm - previous.along_mm) / travelled
          : row.ms;
        const trigger = approach?.element === row.element ? approach : null;
        current = {
          leg: row.leg, element: row.element, start: entryMs, end: row.ms,
          along: entryMm, approach: trigger, late: trigger?.late ?? false,
          goal: row.goal, entrySpeed: row.actual, peakError: 0,
        };
        zones.push(current);
      }
      current.end = row.ms + 20;
      current.peakError = Math.max(current.peakError, Math.abs(row.actual - row.goal));
      current.late ||= row.late === 1;
      approach = entryEstimate = null;
    } else {
      if (current) current.end = row.ms;
      current = null;
      if (row.remaining_mm !== null) entryEstimate = row;
      if (row.phase === 2 && row.remaining_mm !== null) {
        if (approach?.element !== row.element) {
          approach = { element: row.element, time: row.ms, distance: row.remaining_mm, lead: row.lead_mm, late: false };
        }
        approach.late ||= row.late === 1;
      }
    }
    previous = row;
  }
  return zones;
}

function browserReport({ samples, zones, elements, phases, terrainColors }) {
  const $ = (id) => document.getElementById(id);
  const canvas = $('chart');
  const ctx = canvas.getContext('2d');
  const scope = $('scope');
  const curves = [
    ['goal', '策略目标', '#903a90', [7, 5]],
    ['ref', '限斜率参考', '#ae5000', [3, 3]],
    ['fused', '融合地速', '#087b65', []],
    ['actual', '模型真值', '#2058ad', []],
  ];
  const legNames = ['去程', '返程'];
  const range = (rows) => [rows[0].ms, rows.at(-1).ms];
  const run = range(samples);
  const legs = legNames.map((_, leg) => samples.filter((row) => row.leg === leg));
  const resets = samples.filter((row, i) => i > 0 && row.leg !== samples[i - 1].leg);
  const number = new Intl.NumberFormat('zh-CN', { maximumFractionDigits: 1 });
  const seconds = (ms) => (ms / 1000).toFixed(2) + ' 秒';
  const mm = (value) => value === null ? '—' : number.format(value) + ' mm';
  const speed = (value) => number.format(value) + ' mm/s';
  const zoneName = (zone) => legNames[zone.leg] + ' · ' + elements[zone.element];
  const item = (tag, text = '') => {
    const el = document.createElement(tag);
    el.textContent = text;
    return el;
  };
  const views = [{ label: '全程', extent: run }];
  legs.forEach((rows, leg) => {
    if (rows.length) views.push({ label: legNames[leg], extent: range(rows), leg });
  });
  zones.forEach((zone) => {
    const [first, last] = range(legs[zone.leg]);
    const span = Math.max(1200, zone.end - (zone.approach?.time ?? zone.start));
    views.push({
      label: zoneName(zone) + ' · ' + seconds(zone.start),
      extent: [Math.max(first, (zone.approach?.time ?? zone.start) - span * 0.25), Math.min(last, zone.end + span * 0.25)],
      leg: zone.leg,
    });
  });
  for (const [index, view] of views.entries()) scope.add(new Option(view.label, index));

  for (const [field, label, color, dash] of curves) {
    const option = item('label');
    const input = item('input');
    input.type = 'checkbox';
    input.checked = true;
    input.id = field;
    input.addEventListener('change', draw);
    const swatch = item('span');
    swatch.className = 'swatch';
    swatch.style.borderTop = '3px ' + (dash.length ? 'dashed ' : 'solid ') + color;
    option.append(input, swatch, document.createTextNode(label));
    $('legend').append(option);
  }

  for (const [index, zone] of zones.entries()) {
    const row = item('tr');
    const name = item('td');
    const link = item('button', zoneName(zone));
    link.type = 'button';
    link.style.color = terrainColors[zone.element];
    link.addEventListener('click', () => {
      scope.value = views.length - zones.length + index;
      changeView();
      canvas.focus();
      canvas.scrollIntoView({ block: 'nearest' });
    });
    name.append(link);
    row.append(
      name, item('td', seconds(zone.start) + ' – ' + seconds(zone.end)), item('td', mm(zone.along)),
      item('td', zone.approach ? mm(zone.approach.distance) : '未记录'),
      item('td', zone.approach ? mm(zone.approach.lead) : '—'),
      item('td', speed(zone.goal)), item('td', speed(zone.entrySpeed)), item('td', speed(zone.peakError)),
      item('td', zone.late ? '是' : '—'),
    );
    $('zones').append(row);
  }
  $('empty').hidden = zones.length > 0;
  $('zone-table').hidden = zones.length === 0;

  let hover = null;
  let geometry;
  const view = () => views[Number(scope.value)];
  const inView = (row) => row.ms >= view().extent[0] && row.ms <= view().extent[1]
    && (view().leg === undefined || row.leg === view().leg);
  const text = (label, x, y, color = '#475569', alignment = 'left') => {
    ctx.fillStyle = color;
    ctx.textAlign = alignment;
    ctx.fillText(label, x, y);
  };
  const vertical = (x, top, bottom, color, dash = []) => {
    ctx.strokeStyle = color;
    ctx.setLineDash(dash);
    ctx.beginPath();
    ctx.moveTo(x, top);
    ctx.lineTo(x, bottom);
    ctx.stroke();
    ctx.setLineDash([]);
  };
  function draw() {
    const width = canvas.clientWidth;
    const height = canvas.clientHeight;
    if (!width || !height) return;
    const scale = window.devicePixelRatio || 1;
    canvas.width = Math.round(width * scale);
    canvas.height = Math.round(height * scale);
    ctx.setTransform(scale, 0, 0, scale, 0, 0);
    ctx.font = '12px system-ui, sans-serif';
    const left = 57, top = 42, right = width - 19, bottom = height - 46;
    const rows = samples.filter(inView);
    const [start, end] = view().extent;
    const timeSpan = Math.max(20, end - start);
    const x = (time) => left + (time - start) / timeSpan * (right - left);
    geometry = { left, right, rows, start, timeSpan };

    let max = 1, min = 0;
    for (const row of rows) {
      for (const [field] of curves) {
        max = Math.max(max, row[field]);
        min = Math.min(min, row[field]);
      }
    }
    const step = Math.max(1, Math.ceil((max - min) / 5 / 100) * 100);
    min = Math.floor(min / step) * step;
    max = Math.ceil(max / step) * step;
    const y = (value) => bottom - (value - min) / (max - min) * (bottom - top);
    text('mm/s', left, 16);

    const visibleZones = zones.filter((zone) => zone.end >= start && zone.start <= end);
    for (const zone of visibleZones) {
      const color = terrainColors[zone.element];
      const from = Math.max(left, x(zone.start));
      const to = Math.min(right, x(zone.end));
      if (zone.approach && zone.approach.time <= end) {
        const approachX = Math.max(left, x(zone.approach.time));
        ctx.fillStyle = color + '13';
        ctx.fillRect(approachX, top, from - approachX, bottom - top);
        if (zone.approach.time >= start) vertical(approachX, top, bottom, color, [2, 4]);
      }
      ctx.fillStyle = color + '28';
      ctx.fillRect(from, top, to - from, bottom - top);
      vertical(from, top, bottom, color, [5, 4]);
      if (to - from >= 29) text(elements[zone.element], (from + to) / 2, top - 8, color, 'center');
    }

    for (let value = min; value <= max; value += step) {
      ctx.strokeStyle = '#dbe2ec';
      ctx.beginPath();
      ctx.moveTo(left, y(value));
      ctx.lineTo(right, y(value));
      ctx.stroke();
      text(number.format(value), left - 8, y(value) + 4, '#475569', 'right');
    }
    const tickCount = Math.max(2, Math.floor((right - left) / 88));
    for (let index = 0; index <= tickCount; index++) {
      const time = start + timeSpan * index / tickCount;
      text((time / 1000).toFixed(timeSpan < 10000 ? 2 : 1), x(time), bottom + 20, '#475569', 'center');
    }
    text('累计时间（秒）', right, height - 5, '#475569', 'right');

    for (const [field, , color, dash] of curves) {
      if (!$(field).checked) continue;
      ctx.strokeStyle = color;
      ctx.lineWidth = field === 'actual' ? 2.2 : 1.6;
      ctx.setLineDash(dash);
      ctx.beginPath();
      let previous = null;
      for (const row of rows) {
        if (previous && previous.leg === row.leg) ctx.lineTo(x(row.ms), y(row[field]));
        else ctx.moveTo(x(row.ms), y(row[field]));
        previous = row;
      }
      ctx.stroke();
      ctx.setLineDash([]);
      for (let i = 0; i < rows.length; i++) {
        if (rows[i - 1]?.leg === rows[i].leg || rows[i + 1]?.leg === rows[i].leg) continue;
        ctx.fillStyle = color;
        ctx.beginPath();
        ctx.arc(x(rows[i].ms), y(rows[i][field]), 2.5, 0, Math.PI * 2);
        ctx.fill();
      }
    }
    ctx.lineWidth = 1;
    if (view().leg === undefined) {
      for (const row of resets) {
        if (!inView(row)) continue;
        const at = x(row.ms);
        vertical(at, top, bottom, '#475569', [4, 4]);
        const rightAligned = at + 66 > right;
        text('BYPASS', at + (rightAligned ? -4 : 4), top - 21, '#475569', rightAligned ? 'right' : 'left');
      }
    }
    if (hover) {
      vertical(x(hover.ms), top, bottom, '#182439');
      for (const [field, , color] of curves) {
        if (!$(field).checked) continue;
        ctx.fillStyle = color;
        ctx.beginPath();
        ctx.arc(x(hover.ms), y(hover[field]), 3.5, 0, Math.PI * 2);
        ctx.fill();
      }
    }
  }

  function setHover(row) {
    hover = row;
    if (!row) {
      $('readout').textContent = '悬停查看采样值，也可聚焦图表后按左右方向键。';
    } else {
      const observed = row.obs === '' ? '—' : elements[row.obs] ?? row.obs;
      const values = [
        seconds(row.ms), legNames[row.leg], '里程 ' + mm(row.along_mm),
        '距入口 ' + mm(row.remaining_mm), '模拟观测 ' + observed,
        '确认 ' + elements[row.element], phases[row.phase], '计算提前量 ' + mm(row.lead_mm),
        ...curves.map(([field, label]) => label + ' ' + speed(row[field])),
        '迟识别 ' + (row.late === 1 ? '是' : '否'), '已穿隙 ' + row.gaps,
      ];
      $('readout').replaceChildren(...values.map((value) => item('span', value)));
    }
    draw();
  }
  function changeView() {
    setHover(null);
  }
  canvas.addEventListener('pointermove', (event) => {
    if (!geometry) return;
    const { left, right, rows, start, timeSpan } = geometry;
    const position = event.clientX - canvas.getBoundingClientRect().left;
    const time = start + Math.max(0, Math.min(1, (position - left) / (right - left))) * timeSpan;
    let low = 0, high = rows.length - 1;
    while (low < high) {
      const middle = Math.floor((low + high) / 2);
      if (rows[middle].ms < time) low = middle + 1;
      else high = middle;
    }
    const previous = rows[low - 1], next = rows[low];
    const nearest = previous && time - previous.ms <= next.ms - time ? previous : next;
    if (hover !== nearest) setHover(nearest);
  });
  canvas.addEventListener('pointerleave', () => setHover(null));
  canvas.addEventListener('keydown', (event) => {
    if (!['ArrowLeft', 'ArrowRight', 'Home', 'End'].includes(event.key)) return;
    event.preventDefault();
    const rows = geometry.rows;
    let index = hover ? rows.indexOf(hover) + (event.key === 'ArrowLeft' ? -1 : 1) : 0;
    if (event.key === 'Home') index = 0;
    if (event.key === 'End') index = rows.length - 1;
    setHover(rows[Math.max(0, Math.min(rows.length - 1, index))]);
  });
  scope.addEventListener('change', changeView);
  new ResizeObserver(draw).observe(canvas);
  draw();
}

function makeReport(samples) {
  const data = JSON.stringify({ samples, zones: findZones(samples), elements, phases, terrainColors })
    .replace(/</g, '\\u003c');
  return `<!doctype html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>V0.19 越野配速仿真</title>
<style>
  * { box-sizing: border-box }
  body { margin: 0; background: #f0f4f9; color: #182439; font: 15px/1.55 system-ui, sans-serif }
  main { max-width: 1260px; margin: auto; padding: 30px clamp(12px, 3vw, 34px) }
  h1 { font-size: clamp(24px, 4vw, 36px); margin: 0 0 16px }
  h2 { font-size: 18px; margin: 0 0 12px }
  section { background: white; border: 1px solid #dbe2ec; border-radius: 12px; padding: 16px; margin-bottom: 16px }
  .controls, .legend, #readout { display: flex; flex-wrap: wrap; align-items: center; gap: 8px 20px }
  .controls { justify-content: space-between }
  .legend label { display: inline-flex; align-items: center; gap: 5px; cursor: pointer }
  .swatch { width: 20px }
  select, button { font: inherit }
  select { max-width: 100%; border: 1px solid #b5c2d5; border-radius: 5px; padding: 4px 7px; background: white; color: inherit }
  canvas { display: block; width: 100%; height: clamp(235px, 40vw, 400px); margin-top: 12px; cursor: crosshair }
  #readout { min-height: 74px; align-content: center; padding: 9px 12px; background: #f1f5fa; border-radius: 8px; font-variant-numeric: tabular-nums }
  .note { color: #475569; font-size: 13px; margin: 9px 0 0 }
  .table-scroll { overflow-x: auto }
  table { border-collapse: collapse; width: 100%; white-space: nowrap; font-variant-numeric: tabular-nums }
  th, td { text-align: left; padding: 7px 13px 7px 0; border-bottom: 1px solid #dbe2ec }
  button { cursor: pointer; background: transparent; border: 0; padding: 0; text-decoration: underline; text-underline-offset: 3px }
</style>
</head>
<body>
<main>
  <h1>V0.19 越野配速仿真</h1>
  <section aria-label="速度曲线">
    <div class="controls">
      <label for="scope">查看区间 <select id="scope"></select></label>
      <div class="legend" id="legend" aria-label="速度曲线开关"></div>
    </div>
    <canvas id="chart" tabindex="0" aria-label="速度曲线，按左右方向键读取采样"></canvas>
    <div id="readout">悬停查看采样值，也可聚焦图表后按左右方向键。</div>
    <p class="note">浅色带为提前调速，深色带为区内稳速。BYPASS 表示去返程之间重置车模，图中省略 2 秒预热。所有速度均为仿真值。</p>
  </section>
  <section>
    <h2>越野区间与入口调速距离</h2>
    <p id="empty" hidden>本次记录中没有已确认的区内稳速样本。</p>
    <div class="table-scroll">
      <table id="zone-table">
        <thead><tr><th>项目</th><th>累计时间区间</th><th>入口里程</th><th>触发时距入口</th><th>计算提前量</th><th>目标速度</th><th>入口速度</th><th>区内最大偏差</th><th>迟识别</th></tr></thead>
        <tbody id="zones"></tbody>
      </table>
    </div>
    <p class="note">点击项目名放大曲线。入口速度取区内首个 20 ms 采样点，偏差按模型真值与策略目标的差值统计。此表显示默认顺序，不含单独的速度扰动测试。</p>
  </section>
</main>
<script>({BROWSER})(${data});</script>
</body>
</html>
`.replace('{BROWSER}', () => browserReport.toString());
}

function main(args) {
  if (args.length !== 2) throw new Error('用法：node plot_pace.js 输入.csv 输出.html');
  const [input, output] = args;
  fs.writeFileSync(output, makeReport(readSamples(input)), 'utf8');
}

try {
  main(process.argv.slice(2));
} catch (error) {
  console.error(error.message);
  process.exitCode = 1;
}
