#!/usr/bin/env node
'use strict';

const fs = require('node:fs');

const CLEARANCE = [
  { column: 6, label: '车身', color: '#1359ae' },
  { column: 7, label: '全翼', color: '#8743a4' },
  { column: 8, label: '左翼尖', color: '#087766' },
  { column: 9, label: '右翼尖', color: '#b25519' },
];
const GEOMETRY_KEYS = ['front', 'rear', 'halfWidth', 'wingFront', 'wingRear', 'halfSpan', 'radius', 'margin'];

function readSimulation(filename) {
  const data = JSON.parse(fs.readFileSync(filename, 'utf8').replace(/^\uFEFF/, ''));
  function rows(list, name, width, minimum) {
    if (!Array.isArray(list) || list.length < minimum) {
      throw new Error(`${name} 至少需要 ${minimum} 行`);
    }
    for (const [index, row] of list.entries()) {
      if (!Array.isArray(row) || row.length !== width || !row.every(Number.isFinite)) {
        throw new Error(`${name} 第 ${index + 1} 行需要 ${width} 个有限数值`);
      }
    }
  }
  rows(data.cones, '锥桶位置', 2, 2);
  rows(data.path, '参考轨迹', 2, 2);
  rows(data.samples, '仿真样本', 12, 1);
  for (const key of GEOMETRY_KEYS) {
    const value = data.geometry?.[key];
    if (!Number.isFinite(value) || value < 0) {
      throw new Error(`geometry.${key} 需要非负有限数值`);
    }
  }
  for (const [index, sample] of data.samples.entries()) {
    if (index && sample[0] <= data.samples[index - 1][0]) {
      throw new Error(`第 ${index + 1} 行的时间未递增`);
    }
    if (!Number.isInteger(sample[10]) || sample[10] < 0 || sample[10] >= data.cones.length) {
      throw new Error(`第 ${index + 1} 行的已穿间隙数量无效`);
    }
  }
  return data;
}

function svgNumber(value) {
  return Number(value.toFixed(2));
}

function ticks(start, end, count) {
  const ideal = (end - start) / count;
  const degree = 10 ** Math.floor(Math.log10(ideal));
  const step = [1, 2, 2.5, 5, 10].map((number) => number * degree)
    .find((number) => number >= ideal);
  const values = [];
  for (let i = Math.ceil(start / step); i <= Math.floor(end / step); i += 1) {
    values.push(Number((i * step).toPrecision(12)));
  }
  return values;
}

function polyline(points, style) {
  const coordinates = points.map(([x, y]) => `${svgNumber(x)},${svgNumber(y)}`);
  return `<polyline class="${style}" points="${coordinates.join(' ')}"/>`;
}

function mapPlot({ cones, path, samples, geometry }) {
  const { front, rear, halfWidth, wingFront, wingRear, halfSpan, radius } = geometry;
  let eastMin = Infinity;
  let eastMax = -Infinity;
  let northMin = Infinity;
  let northMax = -Infinity;
  function include(east, north, width = 0, height = width) {
    eastMin = Math.min(eastMin, east - width);
    eastMax = Math.max(eastMax, east + width);
    northMin = Math.min(northMin, north - height);
    northMax = Math.max(northMax, north + height);
  }
  for (const [east, north] of cones) include(east, north, radius);
  for (const [east, north] of path) include(east, north);
  for (const [, east, north, yaw, targetEast, targetNorth] of samples) {
    const sin = Math.sin(yaw);
    const cos = Math.cos(yaw);
    for (const [forward, backward, half] of [[front, rear, halfWidth], [wingFront, wingRear, halfSpan]]) {
      for (const long of [-backward, forward]) {
        for (const lateral of [-half, half]) {
          include(east + long * sin + lateral * cos, north + long * cos - lateral * sin);
        }
      }
    }
    include(targetEast, targetNorth);
  }

  const left = 62;
  const right = 1180;
  const width = right - left;
  const eastSpan = eastMax - eastMin;
  const northSpan = northMax - northMin;
  const scale = Math.min(width / Math.max(eastSpan + 1000, 1000), 400 / (northSpan + 1300));
  const height = Math.max(145, Math.ceil((northSpan + 1300) * scale));
  const top = 24;
  const bottom = top + height;
  const eastOrigin = (left + right - (eastMin + eastMax) * scale) / 2;
  const northOrigin = (top + bottom + (northMin + northMax) * scale) / 2;
  const x = (east) => svgNumber(eastOrigin + east * scale);
  const y = (north) => svgNumber(northOrigin - north * scale);
  const drawing = [`<rect class="field" x="${left}" y="${top}" width="${width}" height="${height}"/>`];

  for (const east of ticks((left - eastOrigin) / scale, (right - eastOrigin) / scale, 12)) {
    drawing.push(`<line class="grid" x1="${x(east)}" x2="${x(east)}" y1="${top}" y2="${bottom}"/>`,
      `<text text-anchor="middle" x="${x(east)}" y="${bottom + 19}">${east / 1000}</text>`);
  }
  for (const north of ticks((northOrigin - bottom) / scale, (northOrigin - top) / scale, 5)) {
    drawing.push(`<line class="grid" x1="${left}" x2="${right}" y1="${y(north)}" y2="${y(north)}"/>`,
      `<text text-anchor="end" x="${left - 9}" y="${y(north) + 4}">${north / 1000}</text>`);
  }
  drawing.push(
    `<text class="axis" x="${left}" y="14">北向（m）</text>`,
    `<text class="axis" text-anchor="end" x="${right}" y="${bottom + 39}">东向（m）</text>`,
    polyline(cones.map(([east, north]) => [x(east), y(north)]), 'cone-axis'),
    polyline(path.map(([east, north]) => [x(east), y(north)]), 'trace reference'),
    polyline(samples.map(([, east, north]) => [x(east), y(north)]), 'trace truth'),
  );
  for (const [index, [east, north]] of cones.entries()) {
    drawing.push(
      `<circle class="cone" cx="${x(east)}" cy="${y(north)}" r="${svgNumber(radius * scale)}"><title>锥桶 ${index + 1} · ${east} mm 东，${north} mm 北 · 半径 ${radius} mm</title></circle>`,
      `<text class="cone-label" text-anchor="middle" x="${x(east)}" y="${y(north) - 12}">${index + 1}</text>`,
    );
  }
  for (const [index, [east, north]] of cones.slice(0, -1).entries()) {
    const [nextEast, nextNorth] = cones[index + 1];
    const gapX = x((east + nextEast) / 2);
    const gapY = y((north + nextNorth) / 2) + 18;
    drawing.push(`<g class="map-gap" id="map-gap-${index + 1}" transform="translate(${gapX} ${gapY})"><rect x="-16" y="-7" width="32" height="15" rx="7"/><text text-anchor="middle" y="4">${index + 1}–${index + 2}</text></g>`);
  }

  const length = (millimeters) => svgNumber(millimeters * scale);
  const tipY = length((wingRear - wingFront) / 2);
  drawing.push(
    '<line id="target-line" class="target-line"/>',
    '<circle id="target" class="target" r="4"><title>控制目标点</title></circle>',
    '<g id="vehicle">',
    `<rect class="wing" x="${-length(halfSpan)}" y="${-length(wingFront)}" width="${length(halfSpan * 2)}" height="${length(wingFront + wingRear)}"><title>全翼</title></rect>`,
    `<rect class="body-shape" x="${-length(halfWidth)}" y="${-length(front)}" width="${length(halfWidth * 2)}" height="${length(front + rear)}"><title>车身</title></rect>`,
    `<circle class="left-tip" cx="${-length(halfSpan)}" cy="${tipY}" r="3"><title>左翼尖</title></circle>`,
    `<circle class="right-tip" cx="${length(halfSpan)}" cy="${tipY}" r="3"><title>右翼尖</title></circle>`,
    '<circle class="axle" r="2.5"><title>后轴中心</title></circle>',
    `<line class="heading-line" x1="0" y1="0" x2="0" y2="${-length(front + 170)}" marker-end="url(#heading-arrow)"/>`,
    '</g>',
  );
  const definitions = '<defs><marker id="heading-arrow" markerWidth="7" markerHeight="7" refX="5.5" refY="3.5" orient="auto" markerUnits="userSpaceOnUse"><path d="M0 0 7 3.5 0 7z" fill="#0e2740"/></marker></defs>';
  return {
    svg: `<svg viewBox="0 0 1200 ${bottom + 47}" role="img" aria-label="东向和北向等比例绕桩轨迹图">${definitions}${drawing.join('')}</svg>`,
    scale, eastOrigin, northOrigin,
  };
}

function clearancePlot(samples, margin, timeStart, timeSpan) {
  const left = 60;
  const right = 1175;
  const top = 17;
  const bottom = 147;
  let low = 0;
  let high = margin;
  for (const sample of samples) {
    for (const { column } of CLEARANCE) {
      low = Math.min(low, sample[column]);
      high = Math.max(high, sample[column]);
    }
  }
  const padding = Math.max(10, (high - low) * 0.12);
  low -= padding;
  high += padding;
  const x = (time) => svgNumber(left + (right - left) * (time - timeStart) / timeSpan);
  const y = (value) => svgNumber(bottom - (bottom - top) * (value - low) / (high - low));
  const drawing = [`<rect class="field" x="${left}" y="${top}" width="${right - left}" height="${bottom - top}"/>`];
  for (const value of ticks(low, high, 4)) {
    drawing.push(`<line class="grid" x1="${left}" x2="${right}" y1="${y(value)}" y2="${y(value)}"/>`,
      `<text text-anchor="end" x="${left - 8}" y="${y(value) + 4}">${value}</text>`);
  }
  for (const value of ticks(timeStart, timeStart + timeSpan, 8)) {
    drawing.push(`<line class="grid" x1="${x(value)}" x2="${x(value)}" y1="${top}" y2="${bottom}"/>`,
      `<text text-anchor="middle" x="${x(value)}" y="${bottom + 18}">${value / 1000}</text>`);
  }
  drawing.push(
    `<line class="threshold" x1="${left}" y1="${y(margin)}" x2="${right}" y2="${y(margin)}"/>`,
    `<line class="zero" x1="${left}" y1="${y(0)}" x2="${right}" y2="${y(0)}"/>`,
    `<text class="axis" x="${left}" y="12">净空（mm）</text>`,
    `<text class="axis" text-anchor="end" x="${right}" y="${bottom + 36}">仿真时间（s）</text>`,
  );
  for (const { column, color } of CLEARANCE) {
    drawing.push(`<g style="color:${color}">${polyline(samples.map((sample) => [x(sample[0]), y(sample[column])]), 'trace clearance')}<circle id="clearance-${column}" class="clearance-marker" r="4"/></g>`);
  }
  drawing.push(`<line class="cursor" id="cursor" y1="${top}" y2="${bottom}"/>`);
  return {
    svg: `<svg id="clearance-chart" viewBox="0 0 1200 ${bottom + 44}" role="img" aria-label="车身、全翼和两翼尖净空随仿真时间变化">${drawing.join('')}</svg>`,
    left, right, top, bottom, low, high,
  };
}

function replay() {
  const { samples, geometry, map, chart, series, timeStart, timeSpan } = JSON.parse(
    document.getElementById('data').textContent,
  );
  const get = (id) => document.getElementById(id);
  const slider = get('sample');
  const plot = get('clearance-chart');
  const set = (element, attributes) => {
    for (const [name, value] of Object.entries(attributes)) element.setAttribute(name, value);
  };
  const eastToX = (east) => map.eastOrigin + east * map.scale;
  const northToY = (north) => map.northOrigin - north * map.scale;
  const graphX = (ms) => chart.left + (chart.right - chart.left) * (ms - timeStart) / timeSpan;
  const graphY = (mm) => chart.bottom - (chart.bottom - chart.top) * (mm - chart.low) / (chart.high - chart.low);
  const fmt = (value) => String(Number(value.toFixed(1)));
  function update() {
    const index = Number(slider.value);
    const values = samples[index];
    const [ms, east, north, yaw, targetEast, targetNorth, , , , , passed, steer] = values;
    const x = eastToX(east);
    const y = northToY(north);
    const tx = eastToX(targetEast);
    const ty = northToY(targetNorth);
    const angle = ((yaw * 180 / Math.PI) % 360 + 360) % 360;
    get('time').textContent = `${(ms / 1000).toFixed(3)} s · 第 ${index + 1} / ${samples.length} 点`;
    get('position').textContent = `${(east / 1000).toFixed(3)} / ${(north / 1000).toFixed(3)} m`;
    get('angle').textContent = `${Number(fmt(angle)) % 360}°`;
    get('steer').textContent = `${fmt(steer)} mrad`;
    set(get('vehicle'), { transform: `translate(${x} ${y}) rotate(${angle})` });
    set(get('target'), { cx: tx, cy: ty });
    set(get('target-line'), { x1: x, y1: y, x2: tx, y2: ty });
    const cursor = graphX(ms);
    set(get('cursor'), { x1: cursor, x2: cursor });
    for (const { column } of series) {
      get(`current-${column}`).textContent = `${fmt(values[column])} mm`;
      set(get(`clearance-${column}`), { cx: cursor, cy: graphY(values[column]) });
    }
    const safety = Math.min(...series.map(({ column }) => values[column])) - geometry.margin;
    get('safety').textContent = `${fmt(safety)} mm`;
    get('safety').classList.toggle('unsafe', safety < 0);
    for (const badge of document.querySelectorAll('[data-gap]')) {
      const gap = Number(badge.dataset.gap);
      const complete = gap <= passed;
      badge.querySelector('strong').textContent = complete ? '已穿' : '未穿';
      badge.classList.toggle('passed', complete);
      get(`map-gap-${gap}`).classList.toggle('passed', complete);
    }
    slider.setAttribute('aria-valuetext', `${(ms / 1000).toFixed(3)} 秒`);
  }
  function jump(index) {
    slider.value = index;
    update();
  }
  slider.addEventListener('input', update);
  for (const button of document.querySelectorAll('[data-sample]')) {
    button.addEventListener('click', () => jump(button.dataset.sample));
  }
  plot.addEventListener('click', (event) => {
    const point = new DOMPoint(event.clientX, event.clientY).matrixTransform(plot.getScreenCTM().inverse());
    const time = timeStart + timeSpan * (point.x - chart.left) / (chart.right - chart.left);
    let before = 0;
    let after = samples.length - 1;
    while (after - before > 1) {
      const middle = Math.floor((before + after) / 2);
      if (samples[middle][0] <= time) before = middle;
      else after = middle;
    }
    jump(Math.abs(samples[before][0] - time) <= Math.abs(samples[after][0] - time) ? before : after);
  });
  update();
}

function render(data) {
  const { cones, geometry, samples } = data;
  const { svg: mapSvg, ...map } = mapPlot(data);
  const timeStart = samples[0][0];
  const duration = samples.at(-1)[0] - timeStart;
  const timeSpan = duration || 1;
  const { svg: clearanceSvg, ...chart } = clearancePlot(samples, geometry.margin, timeStart, timeSpan);
  const minima = CLEARANCE.map(({ column, label, color }) => {
    const index = samples.reduce((lowest, sample, i) => sample[column] < samples[lowest][column] ? i : lowest, 0);
    return { label, color, index, value: samples[index][column] };
  });
  const closest = minima.reduce((a, b) => b.value < a.value || (b.value === a.value && b.index < a.index) ? b : a);
  const safety = closest.value - geometry.margin;
  const step = samples.length > 1 ? samples[1][0] - timeStart : 0;
  const cadence = step > 0 && samples.every((sample, index) => sample[0] - timeStart === index * step)
    ? `每 ${step} ms 一点 · ` : '';
  const fmt = (value) => String(Number(value.toFixed(1)));
  const summary = [...minima, {
    label: '最低安全余量', color: safety < 0 ? '#ab2931' : '#116856', index: closest.index, value: safety,
  }].map(({ label, color, index, value }) => `<button class="minimum" data-sample="${index}" style="--series:${color}"><span>${label}</span><strong>${fmt(value)} <small>mm</small></strong><span>${(samples[index][0] / 1000).toFixed(3)} s <span aria-hidden="true">↗</span></span></button>`).join('');
  const gaps = cones.slice(0, -1).map(([east, north], index) => {
    const [nextEast, nextNorth] = cones[index + 1];
    const distance = Math.hypot(nextEast - east, nextNorth - north) / 1000;
    const at = samples.findIndex(row => row[10] >= index + 1);
    const heading = at < 0 ? '' :
      ((samples[at][1] - east) * (nextNorth - north) - (samples[at][2] - north) * (nextEast - east) > 0
        ? '向右' : '向左');
    const stamp = at < 0 ? '' : `${heading} · ${(samples[at][0] / 1000).toFixed(3)} s`;
    return `<button class="gap" data-gap="${index + 1}" ${at < 0 ? 'disabled' : 'data-sample="' + at + '"'}><span>${index + 1}–${index + 2} 号桶 · ${distance.toFixed(2)} m</span><strong></strong><span>${stamp}</span></button>`;
  }).join('');
  const metrics = CLEARANCE.map(({ column, label, color }) => `<div><dt style="color:${color}">${label}净空</dt><dd id="current-${column}"></dd></div>`).join('');
  const clearanceLegend = CLEARANCE.map(({ label, color }) => `<span><i class="swatch" style="color:${color}"></i>${label}</span>`).join('');
  const payload = JSON.stringify({ samples, geometry, map, chart, series: CLEARANCE, timeStart, timeSpan });
  return `<!doctype html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>V0.18 锥桶连续穿隙仿真</title>
<style>
:root{color-scheme:light;--ink:#182c40;--muted:#516376;--border:#d9e2eb;--red:#bc2c38;--truth:#065b9b;--target:#755297;--green:#116856}
*{box-sizing:border-box}
body{margin:0;background:#edf2f7;color:var(--ink);font:15px/1.5 system-ui,"Microsoft YaHei",sans-serif}
main{max-width:1450px;margin:auto;padding:clamp(14px,3vw,40px)}
h1,h2,p{margin:0}
h1{font-size:clamp(27px,4vw,38px);line-height:1.13;letter-spacing:-.035em}
h2{font-size:19px}
header{margin-bottom:17px}
header p,.muted,.legend,.minimum span,.metrics dt{color:var(--muted)}
header p{margin-top:6px}
.panel{background:white;border:1px solid var(--border);border-radius:14px;padding:clamp(12px,2vw,20px);margin-bottom:12px}
.panel-head,.time-row{display:flex;justify-content:space-between;align-items:baseline;gap:6px 18px;flex-wrap:wrap}
.legend{display:flex;flex-wrap:wrap;align-items:center;gap:4px 18px;font-size:13px;margin:7px 0 5px}
.legend span{display:inline-flex;align-items:center;gap:7px}
.swatch{width:22px;border-top:3px solid;display:inline-block}
.legend .reference{color:var(--red);border-top-style:dashed}
.legend .truth{color:var(--truth)}
.legend .target-line{color:var(--target);border-top-style:dashed}
.legend .cone{width:9px;height:9px;border-radius:100%;background:var(--red);margin:0 6px}
.legend .threshold{color:#a45113;border-top-style:dashed}
.plot{overflow-x:auto}
.plot svg{width:100%;min-width:680px;height:auto;display:block}
svg text{fill:var(--muted);font-size:12px;font-variant-numeric:tabular-nums}
.axis{font-weight:650}
.field{fill:#f8fbfd;stroke:var(--border)}
.grid{stroke:#e1e9f0;stroke-width:1}
.cone-axis,.zero{fill:none;stroke:#9aafbf;stroke-width:1;stroke-dasharray:3 4}
.trace{fill:none;stroke-width:2.4;stroke-linecap:round;stroke-linejoin:round}
.trace.reference{stroke:var(--red);stroke-dasharray:7 5}
.trace.truth{stroke:var(--truth)}
svg .cone{fill:var(--red);stroke:#92212d;stroke-width:1}
.cone-label{fill:#92212d;font-weight:800;stroke:white;stroke-width:3;paint-order:stroke}
.map-gap rect{fill:#edf2f7;stroke:#cad7e2}
.map-gap text{font-size:10px;font-weight:700}
.map-gap.passed rect{fill:#e1f3e9;stroke:#a3cdb8}
.map-gap.passed text{fill:var(--green)}
svg .target-line{stroke:var(--target);stroke-width:1.5;stroke-dasharray:4 3}
.target{fill:var(--target);stroke:white;stroke-width:1.25}
.wing{fill:#d7b9ec;stroke:#703591;stroke-width:1.4}
.body-shape{fill:#81bbec;stroke:#134d82;stroke-width:1.4}
.axle{fill:white;stroke:#143655}
.left-tip{fill:#087766;stroke:white;stroke-width:1}
.right-tip{fill:#b25519;stroke:white;stroke-width:1}
.heading-line{stroke:#0e2740;stroke-width:1.3}
.gaps,.metrics,.minima{display:grid;grid-template-columns:repeat(auto-fit,minmax(126px,1fr));gap:8px;margin:0}
.gap,.metrics div,.minimum{background:#f3f6fa;border-radius:8px;padding:7px 9px}
.gap{display:flex;justify-content:space-between;gap:4px 8px;flex-wrap:wrap;font:inherit;font-size:13px;text-align:left;color:inherit;border:1px solid transparent;cursor:pointer}
.gap span:last-child{width:100%;font-weight:650}.gap:hover{border-color:var(--truth)}
.gap strong{color:var(--muted)}
.gap.passed{background:#eaf6ef}
.gap.passed strong{color:var(--green)}
.time-row{margin:12px 0 2px;font-weight:700}
input[type=range]{width:100%;margin:7px 0 11px;accent-color:var(--truth);cursor:pointer}
output,dd,strong{font-variant-numeric:tabular-nums}
.metrics dt{font-size:12px}
.metrics dd{font-weight:700;margin:0}
.unsafe{color:#ab2931}
.minima{margin-top:10px}
.minimum{font:inherit;text-align:left;color:var(--ink);border:1px solid var(--border);border-top:3px solid var(--series);cursor:pointer}
.minimum:hover{background:#e9f1f8}
.minimum span{font-size:12px}
.minimum strong{display:block;font-size:20px;line-height:1.3;color:var(--series)}
.minimum small{font-size:12px}
.clearance{stroke:currentColor;stroke-width:1.8}
.clearance-marker{fill:currentColor;stroke:white;stroke-width:1.4}
svg .threshold{stroke:#a45113;stroke-width:1.4;stroke-dasharray:5 4}
.cursor{stroke:#39495b;stroke-width:1;stroke-dasharray:3 3}
#clearance-chart{cursor:crosshair}
.notes{font-size:13px;margin-top:7px}
@media(max-width:760px){.gap{display:block}.gap strong{display:block}.minima{grid-template-columns:repeat(auto-fit,minmax(108px,1fr))}}
</style>
</head>
<body>
<main>
  <header><h1>V0.18 锥桶连续穿隙仿真</h1><p>软件仿真 · 二维平面投影 · ${cadence}${samples.length} 个控制阶段采样点</p></header>
  <section class="panel" aria-labelledby="map-heading">
    <div class="panel-head"><h2 id="map-heading">绕桶轨迹</h2><span class="muted">东向、北向等比例 · 点击下方间隙可跳到穿越时刻</span></div>
    <div class="legend"><span><i class="swatch reference"></i>自动生成的参考路径</span><span><i class="swatch truth"></i>车辆真值轨迹</span><span><i class="cone"></i>锥桶</span><span><i class="swatch target-line"></i>目标点连线</span><span><i class="swatch" style="color:#703591"></i>机翼</span><span><i class="swatch" style="color:#087766"></i>左翼尖</span><span><i class="swatch" style="color:#b25519"></i>右翼尖</span></div>
    <div class="plot">${mapSvg}</div>
    <div class="gaps" aria-label="相邻锥桶中心距离与穿越状态">${gaps}</div>
    <div class="time-row"><label for="sample">滑动时间查看车身方向与净空</label><output id="time" for="sample"></output></div>
    <input type="range" id="sample" min="0" max="${samples.length - 1}" step="1" value="${closest.index}"${samples.length === 1 ? ' disabled' : ''}>
    <dl class="metrics"><div><dt>后轴位置（东／北）</dt><dd id="position"></dd></div><div><dt>航向（北起顺时针）</dt><dd id="angle"></dd></div><div><dt>转向角</dt><dd id="steer"></dd></div>${metrics}<div><dt>安全余量</dt><dd id="safety"></dd></div></dl>
  </section>
  <section class="panel" aria-labelledby="clearance-heading">
    <div class="panel-head"><h2 id="clearance-heading">控制阶段最低净空</h2><span class="muted">点击数值跳到对应时刻</span></div>
    <div class="minima">${summary}</div>
    <div class="legend">${clearanceLegend}<span><i class="swatch threshold"></i>安全阈值 ${geometry.margin} mm</span></div>
    <div class="plot">${clearanceSvg}</div>
    <p class="muted notes">净空为扣除锥桶半径后的距离。安全余量为当时四项净空中的最小值减去安全阈值。图中极值取自采样点。</p>
  </section>
</main>
<script type="application/json" id="data">${payload}</script>
<script>(${replay.toString()})();</script>
</body>
</html>
`;
}

const [input, output] = process.argv.slice(2);
try {
  if (!input || !output) throw new Error('用法：node tools/test/plot_slalom.js 输入.json 输出.html');
  fs.writeFileSync(output, render(readSimulation(input)), 'utf8');
} catch (error) {
  console.error(error.message);
  process.exitCode = 1;
}
