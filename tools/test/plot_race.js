#!/usr/bin/env node
'use strict';

const fs = require('node:fs');

const columns = 'ms,x_mm,y_mm,speed,ref,phase,leg,element,count,gaps,wing,drive,height_mm,steer,pace'.split(',');
const labels = {
  phase: ['待发', '巡航', '越野', '飞跃准备', '助跑', '滑翔', '已越障', '接地', '落地恢复', '掉头', '返程对齐', '完赛', '停车'],
  leg: ['去程', '返程'],
  element: ['无', '坡道', '颠簸路段', '人工草坪', '锥桶'],
  wing: ['中性', '地面', '助跑', '起飞', '滑翔'],
  drive: ['禁止', '允许'],
  pace: ['停止', '巡航', '提前调速', '区内稳速', '恢复', '谨慎'],
};

function readSamples(path) {
  const lines = fs.readFileSync(path, 'utf8').replace(/^\uFEFF/, '').split(/\r?\n/);
  if (lines[0].trim() !== columns.join(',')) throw new Error('CSV 表头不匹配');
  const rows = [];
  for (const [index, source] of lines.entries()) {
    if (index === 0) continue;
    const line = source.trim();
    if (!line || line.startsWith('#')) continue;
    const cells = line.split(',').map((cell) => cell.trim());
    if (cells.length !== columns.length) throw new Error(`CSV 第 ${index + 1} 行需要 ${columns.length} 列`);
    const row = Object.fromEntries(columns.map((column, i) => [column, cells[i] ? Number(cells[i]) : NaN]));
    const invalid = columns.find((column) => !Number.isFinite(row[column]) ||
      (labels[column] && !Object.hasOwn(labels[column], row[column])));
    if (invalid) throw new Error(`CSV 第 ${index + 1} 行的 ${invalid} 无效`);
    if (row.ms < (rows.at(-1)?.ms ?? 0)) throw new Error(`CSV 第 ${index + 1} 行的时间逆序`);
    rows.push(row);
  }
  if (!rows.length) throw new Error('CSV 缺少采样数据');
  return rows;
}

function browserReport(rows, labels) {
  const $ = (id) => document.getElementById(id);
  const last = rows.length - 1;
  const legColors = ['#2058ad', '#a44100'];
  const glideColor = '#087b65';
  const refColor = '#ae5000';
  const phaseColors = ['#64748b', '#5380bf', '#765491', '#a56831', '#bb601d', '#087b65', '#227666', '#45656a',
    '#5d7687', '#945782', '#7b5884', '#248457', '#a02e31'];
  const fmt = new Intl.NumberFormat('zh-CN', { maximumFractionDigits: 1 });
  const seconds = (ms) => (ms / 1000).toFixed(3) + ' s';
  const meters = (mm) => fmt.format(mm / 1000) + ' m';
  const node = (tag, label = '') => {
    const el = document.createElement(tag);
    el.textContent = label;
    return el;
  };
  const phaseName = (row) => labels.leg[row.leg] + ' · ' + labels.phase[row.phase] +
    (row.phase === 2 && row.element ? ' · ' + labels.element[row.element] : '');

  const stages = [];
  const stageAt = [];
  rows.forEach((row, i) => {
    const previous = rows[i - 1];
    if (!previous || row.phase !== previous.phase || row.leg !== previous.leg || row.element !== previous.element) {
      stages.push(i);
      $('stage').add(new Option(seconds(row.ms) + ' · ' + phaseName(row), i));
    }
    stageAt.push(stages.at(-1));
  });
  $('cursor').max = last;
  const start = rows[0].ms;
  const end = rows[last].ms;
  const span = Math.max(1, end - start);
  $('totals').textContent = '记录时长 ' + seconds(end - start) + ' · 阶段区间 ' + stages.length +
    ' · 越野累计 ' + rows[last].count + ' 项 · 穿隙累计 ' + rows[last].gaps + ' 次';

  const air = (row) => row.phase === 5 || row.phase === 6;
  const flights = labels.leg.map((legName, leg) => {
    const first = rows.findIndex((row) => row.leg === leg && row.phase === 5);
    const stageAfter = (phase) => first < 0 ? -1 : rows.findIndex((row, i) =>
      i > first && row.leg === leg && row.phase === phase);
    const cleared = stageAfter(6);
    const landed = stageAfter(7);
    const stable = landed < 0 ? -1 : rows.findIndex((row, i) => i > landed &&
      row.leg === leg && row.phase === (leg ? 1 : 8));
    const runup = first < 0
      ? rows.findIndex((row) => row.leg === leg && row.phase === 4)
      : rows.findLastIndex((row, i) => i < first && row.leg === leg && row.phase === 4);
    const launchStart = runup < 0 ? -1 : stageAt[runup];
    const airborne = first < 0 ? [] : rows.slice(first, landed < 0 ? undefined : landed)
      .filter((row) => row.leg === leg && air(row));
    const traction = airborne.filter((row) => row.drive).length;
    const peak = airborne.reduce((max, row) => Math.max(max, row.height_mm), 0);
    const cellAt = (index) => {
      const cell = node('td', index < 0 ? '未记录' : '');
      if (index >= 0) {
        const button = node('button', seconds(rows[index].ms));
        button.type = 'button';
        button.addEventListener('click', () => select(index));
        cell.append(button);
      }
      return cell;
    };
    const summary = node('tr');
    summary.append(
      node('th', legName), cellAt(launchStart), cellAt(first), cellAt(cleared), cellAt(landed), cellAt(stable),
      node('td', first < 0 ? '—' : fmt.format(rows[first].speed) + ' mm/s'),
      node('td', landed < 0 ? '—' : seconds(rows[landed].ms - rows[first].ms)),
      node('td', airborne.length ? peak + ' mm' : '—'),
      node('td', airborne.length ? traction + ' / ' + airborne.length : '—'),
    );
    $('flights').append(summary);
    return [first, cleared, landed].filter((index) => index >= 0);
  }).flat();

  function canvasFrame(id) {
    const canvas = $(id);
    const { clientWidth: width, clientHeight: height } = canvas;
    const dpr = window.devicePixelRatio || 1;
    canvas.width = Math.round(width * dpr);
    canvas.height = Math.round(height * dpr);
    const ctx = canvas.getContext('2d');
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.font = '12px system-ui, sans-serif';
    return { ctx, width, height };
  }
  function line(ctx, x1, y1, x2, y2, color, width = 1) {
    ctx.beginPath();
    ctx.moveTo(x1, y1);
    ctx.lineTo(x2, y2);
    ctx.strokeStyle = color;
    ctx.lineWidth = width;
    ctx.stroke();
  }
  function label(ctx, content, x, y, color = '#475569', align = 'left') {
    ctx.fillStyle = color;
    ctx.textAlign = align;
    ctx.fillText(content, x, y);
  }
  function dot(ctx, x, y, r, color) {
    ctx.fillStyle = color;
    ctx.beginPath();
    ctx.arc(x, y, r, 0, 2 * Math.PI);
    ctx.fill();
  }
  const bounds = rows.reduce((b, row) => ({
    west: Math.min(b.west, row.x_mm), east: Math.max(b.east, row.x_mm),
    south: Math.min(b.south, row.y_mm), north: Math.max(b.north, row.y_mm),
  }), { west: Infinity, east: -Infinity, south: Infinity, north: -Infinity });
  let index = 0;
  let mapPoints = [];
  let timeArea;

  function drawMap() {
    const { ctx, width, height } = canvasFrame('map');
    const { west, east, south, north } = bounds;
    const eastScale = Math.min(Math.max(1, width - 88) / Math.max(1, east - west),
      Math.max(1, height - 70) / Math.max(1, (north - south) * 3));
    const northScale = eastScale * 3;
    const left = (width - (east - west) * eastScale) / 2;
    const top = (height - (north - south) * northScale) / 2;
    const x = (row) => left + (row.x_mm - west) * eastScale;
    const y = (row) => top + (north - row.y_mm) * northScale;
    mapPoints = rows.map((row) => [x(row), y(row)]);
    const eastTicks = Math.max(1, Math.min(4, Math.floor((east - west) * eastScale / 70)));
    const northTicks = Math.max(1, Math.min(4, Math.floor((north - south) * northScale / 22)));
    for (let tick = 0; tick <= eastTicks; tick++) {
      const eastMm = west + (east - west) * tick / eastTicks;
      const gridX = x({ x_mm: eastMm });
      if (east !== west || tick === 0) {
        line(ctx, gridX, 23, gridX, height - 26, '#e3eaf3');
        label(ctx, meters(eastMm), gridX, height - 8, '#475569', 'center');
      }
    }
    for (let tick = 0; tick <= northTicks; tick++) {
      const northMm = south + (north - south) * tick / northTicks;
      const gridY = y({ y_mm: northMm });
      if (tick && (north - south) * northScale < 18) continue;
      if (north !== south || tick === 0) {
        line(ctx, 36, gridY, width - 22, gridY, '#e3eaf3');
        label(ctx, meters(northMm), 2, gridY - 5);
      }
    }
    label(ctx, '北 ↑', 2, 14);
    label(ctx, '东 →', width - 2, 14, '#475569', 'right');
    // 按实际进出区时刻标记各区间，切换项目顺序后标签随数据移动。
    for (const [j, begin] of stages.entries()) {
      const row = rows[begin];
      const finish = stages[j + 1] ?? last;
      if (row.phase !== 2) continue;
      const x1 = mapPoints[begin][0], x2 = mapPoints[finish][0];
      const ys = mapPoints.slice(begin, finish + 1).map((p) => p[1]);
      const low = Math.min(...ys), high = Math.max(...ys);
      const color = legColors[row.leg];
      ctx.fillStyle = color + '14';
      ctx.fillRect(Math.min(x1, x2), low - 7, Math.abs(x1 - x2), high - low + 14);
      if (width >= 560) {
        label(ctx, labels.element[row.element], (x1 + x2) / 2,
          row.leg ? high + 21 : low - 12, color, 'center');
      }
    }
    let arrowDistance = 0;
    let sectionStart = mapPoints[0];
    const trail = [];
    let previousStyle;
    for (let i = 0; i < last; i++) {
      const row = rows[i];
      const [x1, y1] = mapPoints[i];
      const [x2, y2] = mapPoints[i + 1];
      const airborne = air(row);
      const style = row.leg * 2 + Number(airborne);
      if (style !== previousStyle) {
        if (i) ctx.stroke();
        ctx.beginPath();
        ctx.moveTo(x1, y1);
        ctx.strokeStyle = airborne ? glideColor : legColors[row.leg];
        ctx.lineWidth = row.leg ? 2.4 : 4.4;
        ctx.setLineDash(airborne ? [5, 4] : []);
        previousStyle = style;
      }
      ctx.lineTo(x2, y2);
      arrowDistance += Math.hypot(x2 - x1, y2 - y1);
      if (arrowDistance < 85 && row.leg === rows[i + 1].leg) continue;
      const [sx, sy] = sectionStart;
      if (Math.hypot(x2 - sx, y2 - sy) >= 16) {
        trail.push([x2, y2, Math.atan2(y2 - sy, x2 - sx), legColors[row.leg]]);
      }
      arrowDistance = 0;
      sectionStart = mapPoints[i + 1];
    }
    if (last) ctx.stroke();
    ctx.setLineDash([]);
    for (const [x, y, angle, color] of trail) {
      for (const offset of [-0.55, 0.55]) {
        line(ctx, x, y, x - 9 * Math.cos(angle + offset), y - 9 * Math.sin(angle + offset), color, 2);
      }
    }
    for (const i of flights) {
      const [x, y] = mapPoints[i];
      dot(ctx, x, y, 4, '#fff');
      dot(ctx, x, y, 2.5, phaseColors[rows[i].phase]);
    }
    const [sx, sy] = mapPoints[0];
    const [fx, fy] = mapPoints[last];
    label(ctx, '起点', sx, sy - 10, legColors[0], 'center');
    label(ctx, rows[last].phase === 11 ? '终点' : '末帧', fx, fy + 18, legColors[1], 'center');
    const [cx, cy] = mapPoints[index];
    dot(ctx, cx, cy, 7, '#fff');
    dot(ctx, cx, cy, 5, '#182439');
  }

  function drawTime() {
    const { ctx, width, height } = canvasFrame('timeline');
    const left = 57, right = Math.max(left + 1, width - 27);
    const top = 27, middle = height * 0.54, bottom = height - 83;
    const x = (ms) => left + (ms - start) / span * (right - left);
    timeArea = { left, right };
    const [minSpeed, maxSpeed, maxHeight] = rows.reduce(([min, max, peak], row) => [
      Math.min(min, row.speed, row.ref), Math.max(max, row.speed, row.ref), Math.max(peak, row.height_mm),
    ], [0, 1, 1]);
    const speed = (value) => middle - (value - minSpeed) / (maxSpeed - minSpeed) * (middle - top);
    const altitude = (value) => bottom - value / maxHeight * (bottom - middle - 22);
    const bands = [bottom + 9, bottom + 25, bottom + 41];
    const palette = [phaseColors, ['#d2dae5', '#6790bd', '#bb601d', '#765491', glideColor], ['#d2dae5', '#426994']];
    for (const [j, name] of ['阶段', '翼面', '牵引'].entries()) label(ctx, name, 4, bands[j] + 10);
    for (const [j, field] of ['phase', 'wing', 'drive'].entries()) {
      let first = 0;
      for (let i = 1; i <= rows.length; i++) {
        if (rows[i]?.[field] === rows[first][field] && (j !== 0 || stageAt[i] === first)) continue;
        const from = x(rows[first].ms);
        const to = x(rows[i]?.ms ?? end);
        ctx.fillStyle = palette[j][rows[first][field]];
        ctx.fillRect(from, bands[j], Math.max(1, to - from), 12);
        if (j === 0 && to - from > 70) {
          label(ctx, labels.phase[rows[first].phase], from + 4, bands[j] + 10, '#fff');
        }
        first = i;
      }
    }
    for (let tick = 0; tick <= 4; tick++) {
      const value = minSpeed + (maxSpeed - minSpeed) * tick / 4;
      const y = speed(value);
      line(ctx, left, y, right, y, '#e3eaf3');
      label(ctx, fmt.format(value), left - 6, y + 4, '#475569', 'right');
    }
    label(ctx, '速度（mm/s）', 4, 15);
    label(ctx, '高度（mm）', 4, middle + 16, glideColor);
    label(ctx, fmt.format(maxHeight), left - 6, altitude(maxHeight) + 4, glideColor, 'right');
    label(ctx, '0', left - 6, bottom + 4, glideColor, 'right');
    line(ctx, left, bottom, right, bottom, '#e3eaf3');
    if (end > start) {
      const ticks = Math.max(1, Math.floor((right - left) / 80));
      for (let i = 0; i <= ticks; i++) {
        const ms = start + span * i / ticks;
        label(ctx, fmt.format(ms / 1000) + ' s', x(ms), height - 11, '#475569', 'center');
      }
    }
    const curves = [['ref', speed, refColor, [4, 4]], ['speed', speed, legColors[0], []],
      ['height_mm', altitude, glideColor, []]];
    for (const [field, y, color, dash] of curves) {
      ctx.beginPath();
      ctx.moveTo(x(start), y(rows[0][field]));
      for (const row of rows) ctx.lineTo(x(row.ms), y(row[field]));
      ctx.strokeStyle = color;
      ctx.lineWidth = 2;
      ctx.setLineDash(dash);
      ctx.stroke();
      ctx.setLineDash([]);
    }
    for (const i of flights) {
      const row = rows[i];
      ctx.setLineDash([2, 3]);
      line(ctx, x(row.ms), top, x(row.ms), bottom, phaseColors[row.phase] + '88');
      ctx.setLineDash([]);
    }
    const active = rows[index];
    const cursorX = x(active.ms);
    line(ctx, cursorX, top, cursorX, bands[2] + 12, '#182439');
    for (const [field, y, color] of curves) dot(ctx, cursorX, y(active[field]), 3.5, color);
  }

  function draw() {
    drawMap();
    drawTime();
  }
  function select(i) {
    index = Math.max(0, Math.min(last, i));
    const row = rows[index];
    $('stage').value = stageAt[index];
    $('cursor').value = index;
    $('cursor').setAttribute('aria-valuetext', seconds(row.ms) + ' · ' + phaseName(row));
    $('readout').replaceChildren(...[
      seconds(row.ms), phaseName(row),
      '东 ' + fmt.format(row.x_mm) + ' mm · 北 ' + fmt.format(row.y_mm) + ' mm',
      '车速 / 请求 ' + row.speed + ' / ' + row.ref + ' mm/s',
      '示意高度 ' + row.height_mm + ' mm', '翼面 ' + labels.wing[row.wing],
      '牵引 ' + labels.drive[row.drive], '转向 ' + row.steer + ' mrad',
      '越野调速 ' + (row.pace ? labels.pace[row.pace] : '未接管'), '越野 ' + row.count + ' · 穿隙 ' + row.gaps,
    ].map((value) => node('span', value)));
    draw();
  }
  function nearestTime(ms) {
    let low = 0, high = last;
    while (low < high) {
      const middle = Math.ceil((low + high) / 2);
      if (rows[middle].ms <= ms) low = middle;
      else high = middle - 1;
    }
    return rows[low + 1] && rows[low + 1].ms - ms < ms - rows[low].ms ? low + 1 : low;
  }
  $('timeline').addEventListener('pointermove', (event) => {
    if (event.pointerType === 'touch') return;
    moveTimeline(event);
  });
  $('timeline').addEventListener('pointerdown', moveTimeline);
  function moveTimeline(event) {
    const { left, right } = timeArea;
    const position = event.clientX - $('timeline').getBoundingClientRect().left;
    const ms = start + Math.max(0, Math.min(1, (position - left) / (right - left))) * (end - start);
    const next = nearestTime(ms);
    if (next !== index) select(next);
  }
  $('map').addEventListener('pointerdown', (event) => {
    const box = $('map').getBoundingClientRect();
    let nearest = index, best = Infinity;
    mapPoints.forEach(([x, y], i) => {
      const distance = Math.hypot(event.clientX - box.left - x, event.clientY - box.top - y);
      if (distance < best || (distance === best && Math.abs(i - index) < Math.abs(nearest - index))) {
        nearest = i;
        best = distance;
      }
    });
    select(nearest);
  });
  for (const id of ['map', 'timeline']) {
    $(id).addEventListener('keydown', (event) => {
      const target = { ArrowLeft: index - 1, ArrowRight: index + 1, Home: 0, End: last }[event.key];
      if (target === undefined) return;
      event.preventDefault();
      select(target);
    });
  }
  $('stage').addEventListener('change', () => select(Number($('stage').value)));
  $('cursor').addEventListener('input', () => select(Number($('cursor').value)));
  const observer = new ResizeObserver(draw);
  observer.observe($('map'));
  observer.observe($('timeline'));
  select(0);
}

function makeReport(rows) {
  return `<!doctype html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>TC377 V0.20 全赛程仿真</title>
<style>
  * { box-sizing: border-box }
  body { margin: 0; background: #f0f4f9; color: #182439; font: 15px/1.55 system-ui, sans-serif }
  main { max-width: 1260px; margin: auto; padding: 28px clamp(12px, 3vw, 34px) }
  h1 { font-size: clamp(24px, 4vw, 36px); margin: 0 }
  h2 { font-size: 18px; margin: 0 0 8px }
  section { background: white; border: 1px solid #dbe2ec; border-radius: 12px; padding: 16px; margin: 16px 0 }
  .controls, .legend, #readout { display: flex; flex-wrap: wrap; align-items: center; gap: 7px 20px }
  select, button { font: inherit }
  select { max-width: 100%; border: 1px solid #b5c2d5; border-radius: 5px; padding: 4px 7px; background: white; color: inherit }
  .controls label { max-width: 100% }
  #cursor { flex: 1 0 125px; min-width: 0 }
  canvas { display: block; width: 100%; cursor: crosshair }
  #map { height: clamp(190px, 26vw, 300px) }
  #timeline { height: 340px }
  #readout { min-height: 58px; align-content: center; padding: 9px 12px; background: #f1f5fa; border-radius: 8px; font-variant-numeric: tabular-nums }
  .note { color: #475569; font-size: 13px; margin: 6px 0 }
  .table-scroll { overflow-x: auto }
  table { border-collapse: collapse; width: 100%; white-space: nowrap; font-variant-numeric: tabular-nums }
  th, td { text-align: left; padding: 7px 13px 7px 0; border-bottom: 1px solid #dbe2ec }
  button { cursor: pointer; background: transparent; border: 0; color: #2058ad; padding: 0; text-decoration: underline; text-underline-offset: 3px }
</style>
</head>
<body>
<main>
  <h1>TC377 V0.20 全赛程仿真</h1>
  <p class="note">东、北坐标为仿真场地真值。飞跃轨迹、高度与事件用于展示仿真流程，不用于气动预测。</p>
  <p id="totals"></p>
  <section>
    <h2>全程轨迹</h2>
    <div class="legend"><span style="color:#2058ad">→ 去程</span><span style="color:#a44100">← 返程</span><span style="color:#087b65">╌ 滑翔及已越障</span></div>
    <canvas id="map" tabindex="0" aria-label="场地平面轨迹，点击定位或按左右方向键逐帧查看"></canvas>
    <p class="note">北向显示比例为东向的 3 倍，坐标刻度为实距。</p>
  </section>
  <section>
    <h2>速度、高度与阶段</h2>
    <div class="controls">
      <label for="stage">定位阶段 <select id="stage"></select></label>
      <input type="range" id="cursor" min="0" step="1" value="0" aria-label="采样游标">
      <div class="legend"><span style="color:#2058ad">━ 车速</span><span style="color:#ae5000">╌ 请求速度</span><span style="color:#087b65">━ 示意高度</span></div>
    </div>
    <canvas id="timeline" tabindex="0" aria-label="速度、高度与状态时间线，按左右方向键逐帧查看"></canvas>
    <div id="readout"></div>
    <p class="note">在时间线上悬停或点击定位，轨迹同步显示该采样点。阶段色带下方依次为翼面与牵引，牵引蓝色表示允许，灰色表示禁止。</p>
  </section>
  <section>
    <h2>飞跃事件与采样证据</h2>
    <div class="table-scroll">
      <table>
        <thead><tr><th>赛段</th><th>助跑开始</th><th>起飞</th><th>越障</th><th>首次接地</th><th>稳定恢复</th><th>起飞车速</th><th>起飞至接地</th><th>示意峰高</th><th>空中牵引允许 / 样本</th></tr></thead>
        <tbody id="flights"></tbody>
      </table>
    </div>
    <p class="note">点击时间定位事件。起飞、越障及首次接地取相应赛程阶段的首个样本。空中统计使用起飞至首次接地前的滑翔及已越障样本。</p>
  </section>
</main>
<script>(${browserReport.toString()})(${JSON.stringify(rows)},${JSON.stringify(labels)});</script>
</body>
</html>
`;
}

try {
  const args = process.argv.slice(2);
  if (args.length !== 2) throw new Error('用法：node plot_race.js 输入.csv 输出.html');
  fs.writeFileSync(args[1], makeReport(readSamples(args[0])), 'utf8');
} catch (error) {
  console.error(error.message);
  process.exitCode = 1;
}
