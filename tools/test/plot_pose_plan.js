
"use strict";
// Offline trajectory report. No hardware or telemetry output.
const fs=require("node:fs");
const [, , src, dst]=process.argv;
if (!src || !dst) throw Error("usage: node plot_pose_plan.js input.csv output.html");
const [header,...lines]=fs.readFileSync(src,"utf8").trim().split(/\r?\n/);
const keys=header.split(",");
const groups=new Map();
for (const line of lines) {
  const cells=line.split(",");
  const name=cells.shift();
  if (!/^[a-z0-9_]+$/.test(name) || cells.length!==keys.length-1) throw Error("invalid record");
  const numbers=cells.map(Number);
  if (!numbers.every(Number.isFinite)) throw Error("invalid numeric cell");
  const row=Object.fromEntries(keys.slice(1).map((k,i)=>[k,numbers[i]]));
  if (!groups.has(name)) groups.set(name,[]);
  groups.get(name).push(row);
}
const sources=[["true","#d8e6ef"],["gps","#ffb360"],["odo","#b798ff"],["fused","#4ce3cd"]];
function mm(r,s) { return [r[s+"_e"],r[s+"_n"]]; }
function valid(r,s) {return s==="true" || r[s+"_ok"]===1;}
function plot(rows) {
  const data=rows.flatMap(r=>sources.filter(([s])=>valid(r,s)).map(([s])=>mm(r,s)));
  const x=data.map(p=>p[0]),y=data.map(p=>p[1]);
  const x0=Math.min(...x), x1=Math.max(...x), y0=Math.min(...y), y1=Math.max(...y);
  const scale=Math.min(730/Math.max(1000,x1-x0),330/Math.max(1000,y1-y0));
  const pt=(e,n)=>[410+(e-0.5*(x0+x1))*scale,200-(n-0.5*(y0+y1))*scale].map(v=>v.toFixed(1)).join(" ");
  const grid=[0,1,2,3,4,5,6,7,8,9,10].map(i=>'<path d="M'+(35+i*75)+' 25 v350 M35 '+(25+i*35)+' h750"/>').join("");
  const traces=sources.map(([s,color])=>{
    let active=false,d="";
    for(const r of rows) {
      if (!valid(r,s)) {active=false; continue;}
      d+=(active?" L":" M")+pt(...mm(r,s)); active=true;
    }
    return '<path d="'+d+'" fill="none" stroke="'+color+'" stroke-width="'+(s==="true"?3:2)+'"'+(s==="true"?' stroke-dasharray="5 4"':'')+'/>';
  }).join("");
  const states=rows.map((r,i)=>{
    const color=r.state===4?"#4ce3cd":r.state===5?"#ffb360":r.state===7?"#ff6f6f":"#586c81";
    return '<rect x="'+(35+i*750/rows.length).toFixed(2)+'" y="390" width="'+(750/rows.length+0.2).toFixed(2)+'" height="7" fill="'+color+'"/>';
  }).join("");
  return '<svg viewBox="0 0 820 405" role="img" aria-label="trajectory overlay"><g stroke="#26374c">'+grid+'</g>'+traces+states+'</svg>';
}
function rmse(rows,s) {
  if (!rows.length) return "n/a";
  return Math.sqrt(rows.reduce((z,r)=>z+((r[s+"_e"]-r.true_e)**2+(r[s+"_n"]-r.true_n)**2),0)/rows.length).toFixed(1);
}
let table="",sections="";
for (const [name,rows] of groups) {
  const common=rows.filter(r=>sources.every(([s])=>valid(r,s)));
  const coverage=sources.slice(1).map(([s])=>(100*rows.filter(r=>valid(r,s)).length/rows.length).toFixed(1)+"%").join(" / ");
  table+='<tr><th>'+name+'</th><td>'+common.length+'</td>'+sources.slice(1).map(([s])=>'<td>'+rmse(common,s)+'</td>').join("")+'<td>'+coverage+'</td><td>'+rows.at(-1).rejected+'</td></tr>';
  sections+='<section><h2>'+name+'</h2>'+plot(rows)+'</section>';
}
const html='<!doctype html><html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>Sky localization host simulation</title><style>body{background:#0c1623;color:#e2edf5;font:16px system-ui;margin:22px auto;padding:0 16px;max-width:1000px}svg{background:#111d2b;width:100%;height:auto;border-radius:9px}section{margin:35px 0}table{width:100%;border-collapse:collapse}th,td{padding:8px;border-bottom:1px solid #2e4055;text-align:left}.small{color:#a9bed0}</style><h1>Sky 软件定位仿真</h1><p>主机合成输入，不是实车定位精度。坐标为东/北，曲线不连接无效区间。下方色带：融合 / 预测 / 失效 / 其他。</p><p>'+sources.map(([s,c])=>'<span style="color:'+c+'">● '+s+'　</span>').join('')+'</p><table><thead><tr><th>工况</th><th>共有效样本</th><th>GNSS RMSE/mm</th><th>里程 RMSE/mm</th><th>融合 RMSE/mm</th><th>GNSS/里程/融合覆盖率</th><th>拒收次数</th></tr></thead><tbody>'+table+'</tbody></table><p class="small">误差比较只使用三个来源同时有效的样本，覆盖率单列，不以丢失样本美化误差。</p>'+sections+'</html>';
fs.writeFileSync(dst,html);
console.log("Saved trajectory overlay: "+dst);
