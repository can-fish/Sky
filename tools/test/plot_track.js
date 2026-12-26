#!/usr/bin/env node
'use strict';

const fs = require('node:fs');
const path = require('node:path');

const HEADER = 'kind,ms,x_mm,y_mm,fx_mm,fy_mm,s_mm,lat_mm,look_mm,steer_mrad,v_mm_s,tx_mm,ty_mm';
const SERIES = [
  { index: 6, title: '融合位置的横向偏差', unit: 'mm', style: 'lateral', includeZero: true },
  { index: 7, title: '前视距离', unit: 'mm', style: 'look', includeZero: false },
  { index: 8, title: '等效前轮角', unit: 'mrad', style: 'steer', includeZero: true },
];

function readTrack(input) {
  const lines = fs.readFileSync(input, 'utf8').trim().split(/\r?\n/);
  if (lines[0].trim() !== HEADER) {
    throw new Error(`CSV 表头应为 ${HEADER}`);
  }

  const reference = [];
  const samples = [];
  function number(value, column, line) {
    if (value.trim() === '' || !Number.isFinite(Number(value))) {
      throw new Error(`CSV 第 ${line} 行的 ${column} 不是有限数值`);
    }
    return Number(value);
  }
  const columns = HEADER.split(',');
  for (let i = 1; i < lines.length; i += 1) {
    if (lines[i].trim() === '') continue;
    const fields = lines[i].split(',');
    const kind = fields[0].trim();
    if (kind === 'path' && fields.length >= 4 && fields.length <= columns.length) {
      reference.push([number(fields[2], columns[2], i + 1), number(fields[3], columns[3], i + 1)]);
    } else if (kind === 'car' && fields.length === columns.length) {
      const sample = fields.slice(1).map((value, index) => number(value, columns[index + 1], i + 1));
      if (samples.length && sample[0] <= samples[samples.length - 1][0]) {
        throw new Error(`CSV 第 ${i + 1} 行车辆采样时间未递增`);
      }
      samples.push(sample);
    } else {
      throw new Error(`CSV 第 ${i + 1} 行的行类型或列数无效`);
    }
  }
  if (reference.length < 2 || samples.length === 0) {
    throw new Error('CSV 至少需要两个参考路径点和一个车辆采样点');
  }
  return { reference, samples };
}

function svgNumber(value) {
  return Number(value.toFixed(2));
}

function tickLabel(value) {
  return String(Number(value.toPrecision(8)));
}

function line(x1, y1, x2, y2, style) {
  return `<line class="${style}" x1="${svgNumber(x1)}" y1="${svgNumber(y1)}" x2="${svgNumber(x2)}" y2="${svgNumber(y2)}"/>`;
}

function label(x, y, value, anchor = 'middle') {
  return `<text x="${svgNumber(x)}" y="${svgNumber(y)}" text-anchor="${anchor}">${value}</text>`;
}

function polyline(points, style) {
  const coordinates = points.map(([x, y]) => `${svgNumber(x)},${svgNumber(y)}`);
  return `<polyline class="trace ${style}" points="${coordinates.join(' ')}"/>`;
}

function gridStep(span, divisions) {
  const ideal = span / divisions;
  const base = 10 ** Math.floor(Math.log10(ideal));
  return [1, 2, 2.5, 5, 10].map((factor) => factor * base).find((step) => step >= ideal);
}

function mapPlot(reference, samples) {
  const model = samples.map((sample) => sample.slice(1, 3));
  const fused = samples.map((sample) => sample.slice(3, 5));
  let eastMin = 0;
  let northMin = 0;
  let eastMax = 15000;
  let northMax = 9200;
  for (const points of [reference, model, fused]) {
    for (const [east, north] of points) {
      eastMin = Math.min(eastMin, east);
      northMin = Math.min(northMin, north);
      eastMax = Math.max(eastMax, east);
      northMax = Math.max(northMax, north);
    }
  }
  const eastSpan = eastMax - eastMin;
  const northSpan = northMax - northMin;
  const scale = Math.min(634 / eastSpan, 374 / northSpan);
  const eastOrigin = 376 - (eastMin + eastMax) * scale / 2;
  const northOrigin = 224 + (northMin + northMax) * scale / 2;
  const x = (east) => eastOrigin + east * scale;
  const y = (north) => northOrigin - north * scale;
  const plot = [];

  const eastStep = gridStep(eastSpan, 8);
  for (let east = Math.ceil(eastMin / eastStep) * eastStep; east <= eastMax; east += eastStep) {
    plot.push(line(x(east), y(northMin) + 9, x(east), y(northMax) - 9, 'grid'));
    plot.push(label(x(east), y(northMin) + 28, tickLabel(east / 1000)));
  }
  const northStep = gridStep(northSpan, 5);
  for (let north = Math.ceil(northMin / northStep) * northStep; north <= northMax; north += northStep) {
    plot.push(line(x(eastMin) - 9, y(north), x(eastMax) + 9, y(north), 'grid'));
    plot.push(label(x(eastMin) - 15, y(north) + 4, tickLabel(north / 1000), 'end'));
  }
  plot.push(
    label(x(eastMin) - 15, y(northMax) - 18, '北向（m）', 'start'),
    label(x(eastMax) + 8, y(northMin) + 49, '东向（m）', 'end'),
    `<rect class="field" x="${svgNumber(x(0))}" y="${svgNumber(y(9200))}" width="${svgNumber(15000 * scale)}" height="${svgNumber(9200 * scale)}"/>`,
    polyline(reference.map(([east, north]) => [x(east), y(north)]), 'reference'),
    polyline(model.map(([east, north]) => [x(east), y(north)]), 'model'),
    polyline(fused.map(([east, north]) => [x(east), y(north)]), 'fused'),
    '<line id="sight" stroke="#585195" stroke-width="3"/>',
    '<circle id="target" fill="#585195" stroke="white" stroke-width="2" r="6"/>',
    '<circle id="model-marker" class="model-marker" r="7"/>',
    '<rect id="fused-marker" class="fused-marker" x="-4" y="-4" width="8" height="8"/>',
  );
  return {
    svg: `<svg viewBox="0 0 720 464" role="img" aria-label="东向与北向等比例轨迹图">${plot.join('')}</svg>`,
    transform: { scale, eastOrigin, northOrigin },
  };
}

function signalPlot(series, samples, timeFirst, timeSpan) {
  const { index, title, unit, style, includeZero } = series;
  let min = includeZero ? 0 : samples[0][index];
  let max = min;
  for (const sample of samples) {
    min = Math.min(min, sample[index]);
    max = Math.max(max, sample[index]);
  }
  const step = gridStep(Math.max(max - min, 4), 3);
  const low = Math.floor(min / step) * step;
  const high = Math.max(low + step, Math.ceil(max / step) * step);
  const x = (ms) => 62 + 410 * (ms - timeFirst) / timeSpan;
  const y = (value) => 96 - 76 * (value - low) / (high - low);
  const plot = [];
  for (let tick = low; tick <= high; tick += step) {
    plot.push(line(62, y(tick), 472, y(tick), tick === 0 ? 'zero' : 'grid'));
    plot.push(label(53, y(tick) + 4, tickLabel(tick), 'end'));
  }
  for (let tick = 0; tick <= 4; tick += 1) {
    const ms = timeFirst + timeSpan * tick / 4;
    plot.push(line(x(ms), 20, x(ms), 96, 'grid'));
    plot.push(label(x(ms), 115, tickLabel(Math.round(ms / 10) / 100)));
  }
  plot.push(
    polyline(samples.map((sample) => [x(sample[0]), y(sample[index])]), style),
    `<line id="${style}-cursor" class="cursor" y1="20" y2="96"/>`,
    `<circle id="${style}-point" class="point ${style}" r="4"/>`,
  );
  return {
    html: `<div class="signal"><h3>${title} <span>（${unit}）</span></h3><svg viewBox="0 4 500 120" role="img" aria-label="${title}随时间变化">${plot.join('')}</svg></div>`,
    transform: { index, style, low, high },
  };
}

function plotTrack({ reference, samples }) {
  const map = mapPlot(reference, samples);
  const timeFirst = samples[0][0];
  const timeSpan = samples[samples.length - 1][0] - timeFirst || 1;
  const signals = SERIES.map((series) => signalPlot(series, samples, timeFirst, timeSpan));
  const data = {
    samples, timeFirst, timeSpan, map: map.transform, signals: signals.map((signal) => signal.transform),
  };

  return `<!doctype html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>闭环路径跟踪仿真</title>
<style>
:root{color-scheme:light;--ink:#172e36;--muted:#52686d;--line:#d3dedc;--model:#087d73;--fused:#ab4b22;--lateral:#087d73;--look:#585195;--steer:#ab4b22}
*{box-sizing:border-box}
body{margin:0;background:#edf2f1;color:var(--ink);font:15px/1.5 system-ui,"Microsoft YaHei",sans-serif}
main{max-width:1360px;margin:0 auto;padding:clamp(16px,3vw,42px)}
h1,h2,h3,p{margin:0} h1{font-size:clamp(27px,4vw,40px);line-height:1.15;letter-spacing:-.035em} h2{font-size:19px} h3{font-size:14px}
.heading{margin-bottom:20px} .muted,.signal span,.metrics dt,.legend{color:var(--muted)} .heading p{margin-top:7px}
.panel{background:#fff;border:1px solid var(--line);border-radius:16px;padding:clamp(12px,2vw,22px);min-width:0}
.controls{margin-bottom:14px} .time-label{display:flex;justify-content:space-between;gap:10px;font-weight:650}
output,dd{font-variant-numeric:tabular-nums} input[type=range]{display:block;width:100%;margin:10px 0 14px;accent-color:var(--model)}
.metrics{display:grid;grid-template-columns:repeat(auto-fit,minmax(96px,1fr));gap:8px;margin:0}
.metrics div{background:#f2f6f5;padding:7px 10px;border-radius:8px} .metrics dt{font-size:12px} .metrics dd{margin:0;font-weight:650;overflow-wrap:anywhere}
.charts{display:grid;grid-template-columns:minmax(0,1.35fr) minmax(0,1fr);gap:14px;align-items:start}
.legend{display:flex;flex-wrap:wrap;gap:6px 18px;margin:9px 0 4px;font-size:13px} .legend span{display:inline-flex;align-items:center;gap:6px}
.swatch{display:inline-block;width:23px;border-top:3px solid} .swatch.reference{border-top-style:dashed;border-color:#52686d} .swatch.model{border-color:var(--model)} .swatch.fused{border-top-style:dotted;border-color:var(--fused)}
.signal{margin-top:11px} .signal span{font-weight:400} .sign-note{font-size:13px;margin-top:4px} .time-axis{text-align:center;font-size:13px;margin-top:-4px}
svg{display:block;width:100%;height:auto;overflow:visible} svg text{fill:var(--muted);font-size:13px;font-variant-numeric:tabular-nums}
.grid{stroke:#e0e9e6;stroke-width:1} .zero{stroke:#acbdb9;stroke-width:1.2} .field{fill:none;stroke:#bdceca;stroke-width:1.3}
.trace{fill:none;stroke-width:2;stroke-linejoin:round;stroke-linecap:round} .trace.reference{stroke:#52686d;stroke-dasharray:7 5} .trace.model{stroke:var(--model)} .trace.fused{stroke:var(--fused);stroke-dasharray:1 4;stroke-width:2.6}
.model-marker{stroke:var(--model);stroke-width:2;fill:#fff} .fused-marker{stroke:var(--fused);stroke-width:2;fill:#fff} .cursor{stroke:#657d86;stroke-width:1;stroke-dasharray:3 3}
.lateral{color:var(--lateral)} .look{color:var(--look)} .steer{color:var(--steer)} .trace.lateral,.trace.look,.trace.steer{stroke:currentColor} .point{fill:currentColor;stroke:white;stroke-width:1.5}
@media(max-width:760px){.charts{grid-template-columns:1fr}}
</style>
</head>
<body>
<main>
  <header class="heading"><h1>V0.17 地面路径跟踪</h1><p class="muted">软件闭环仿真 · 每 10 ms 采样一次 · 共 ${samples.length} 个控制点</p></header>
  <section class="panel controls" aria-label="车辆采样">
    <div class="time-label"><label for="sample">滑动时间查看采样</label><output for="sample" id="time"></output></div>
    <input id="sample" type="range" min="0" max="${samples.length - 1}" value="${Math.floor(samples.length * 0.64)}" step="1"${samples.length === 1 ? ' disabled' : ''}>
    <dl class="metrics">
      <div><dt>沿程（mm）</dt><dd id="distance"></dd></div>
      <div><dt>横向偏差（mm）</dt><dd id="lateral"></dd></div>
      <div><dt>前视距离（mm）</dt><dd id="look"></dd></div>
      <div><dt>等效前轮角（mrad）</dt><dd id="steer"></dd></div>
      <div><dt>速度（mm/s）</dt><dd id="speed"></dd></div>
    </dl>
  </section>
  <div class="charts">
    <section class="panel"><h2>场地轨迹</h2>
      <div class="legend"><span><i class="swatch reference"></i>参考路径</span><span><i class="swatch model"></i>车辆模型真值</span><span><i class="swatch fused"></i>融合位置</span><span class="look"><i class="swatch"></i>前视点连线</span></div>
      ${map.svg}
    </section>
    <section class="panel"><h2>跟踪量随时间变化</h2><p class="muted sign-note">横向偏差与转角均向右为正。</p>
      ${signals.map((signal) => signal.html).join('\n      ')}
      <p class="muted time-axis">时间（s）</p>
    </section>
  </div>
</main>
<script id="track-data" type="application/json">${JSON.stringify(data)}</script>
<script>
'use strict';
const byId = (id) => document.getElementById(id);
const data = JSON.parse(byId('track-data').textContent);
const slider = byId('sample');
const metrics = ['distance', 'lateral', 'look', 'steer', 'speed'].map(byId);
const modelMarker = byId('model-marker');
const fusedMarker = byId('fused-marker');
const signals = data.signals.map((signal) => ({
  ...signal, cursor: byId(signal.style + '-cursor'), point: byId(signal.style + '-point'),
}));

function moveMarker(marker, east, north) {
  const { scale, eastOrigin, northOrigin } = data.map;
  marker.setAttribute('transform', 'translate(' + (eastOrigin + east * scale) + ' ' + (northOrigin - north * scale) + ')');
}

function selectSample() {
  const sample = data.samples[Number(slider.value)];
  const [ms, east, north, fusedEast, fusedNorth] = sample;
  const timeLabel = (ms / 1000).toFixed(3) + ' s';
  byId('time').textContent = timeLabel;
  slider.setAttribute('aria-valuetext', timeLabel);
  metrics.forEach((metric, index) => { metric.textContent = sample[index + 5]; });
  moveMarker(modelMarker, east, north);
  moveMarker(fusedMarker, fusedEast, fusedNorth);
  moveMarker(byId('target'), sample[10], sample[11]);
  const { scale, eastOrigin, northOrigin } = data.map;
  const sight = byId('sight');
  sight.setAttribute('x1', eastOrigin + fusedEast * scale);
  sight.setAttribute('y1', northOrigin - fusedNorth * scale);
  sight.setAttribute('x2', eastOrigin + sample[10] * scale);
  sight.setAttribute('y2', northOrigin - sample[11] * scale);
  const x = 62 + 410 * (ms - data.timeFirst) / data.timeSpan;
  for (const { index, low, high, cursor, point } of signals) {
    cursor.setAttribute('x1', x);
    cursor.setAttribute('x2', x);
    point.setAttribute('cx', x);
    point.setAttribute('cy', 96 - 76 * (sample[index] - low) / (high - low));
  }
}

slider.addEventListener('input', selectSample);
selectSample();
</script>
</body>
</html>
`;
}

function main(args) {
  if (args.length !== 2) {
    throw new Error('用法：node tools/test/plot_track.js 输入.csv 输出.html');
  }
  const [input, output] = args;
  if (path.resolve(input) === path.resolve(output)) {
    throw new Error('输入与输出必须使用不同路径');
  }
  fs.writeFileSync(output, plotTrack(readTrack(input)), 'utf8');
}

try {
  main(process.argv.slice(2));
} catch (error) {
  console.error(error.message);
  process.exitCode = 1;
}
