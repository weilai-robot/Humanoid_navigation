"""HTML 页骨架（原 gen_triage.py 的 TEMPLATE），只留命名插槽。

插槽由 nav_triage.py 填充：页头四处、KPI、总表、结论段、口径/边界段、
地图底图与逐腿数据 JSON。历史上 11 腿的硬编码叙述已拆走：
- 结论 / 口径/边界 → nav_triage.py 的图表组件（数据仍来自 trials）
- 近目标四包同窗口表 → NEAR_GOAL_BLOCK（固定四包产物，按 judgment 开关）
"""

TEMPLATE = r"""<!doctype html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>@@TITLE@@</title>
<style>
:root{
  color-scheme: light;
  --page:#f9f9f7; --surface:#fcfcfb; --ink:#0b0b0b; --ink2:#52514e;
  --muted:#898781; --grid:#e1e0d9; --axis:#c3c2b7; --border:rgba(11,11,11,.10);
  --series-1:#2a78d6; --series-2:#eb6834; --series-3:#1baf7a;
  --plan:#8b6fb3;
  --good:#0ca30c; --warn:#fab219; --crit:#c0392b; --start:#7a7870;
  --stall:rgba(250,178,25,.16);
}
@media (prefers-color-scheme: dark){
  :root{
    color-scheme: dark;
    --page:#111110; --surface:#1a1a19; --ink:#f2f1ec; --ink2:#c3c2b7;
    --muted:#898781; --grid:#2c2c2a; --axis:#46453f; --border:rgba(242,241,236,.12);
    --series-1:#3987e5; --series-2:#d95926; --series-3:#199e70;
    --plan:#b9a2dc;
    --good:#2fb82f; --warn:#f2b21c; --crit:#e05a4b; --start:#a8a69d;
    --stall:rgba(242,178,28,.14);
  }
}
*{box-sizing:border-box}
body{margin:0;background:var(--page);color:var(--ink);
  font:15px/1.65 -apple-system,BlinkMacSystemFont,"Segoe UI","PingFang SC","Noto Sans CJK SC","Microsoft YaHei",sans-serif}
main{max-width:1180px;margin:0 auto;padding:40px 28px 80px}
.kicker{font-size:12px;letter-spacing:.14em;text-transform:uppercase;color:var(--muted);margin:0 0 10px}
h1{font-size:30px;line-height:1.3;margin:0 0 14px;letter-spacing:-.01em;max-width:900px}
.lede{font-size:16px;color:var(--ink2);max-width:860px;margin:0 0 18px}
.meta{font-size:12.5px;color:var(--muted);border-top:1px solid var(--border);padding-top:12px}
h2{font-size:20px;margin:44px 0 12px;letter-spacing:-.01em}
h3{font-size:15px;margin:22px 0 8px}
p{margin:0 0 10px}
.kpis{display:grid;grid-template-columns:1.15fr 1fr 1fr 1fr 1fr;gap:1px;background:var(--border);
  border:1px solid var(--border);border-radius:10px;overflow:hidden;margin:24px 0 8px}
.kpi{background:var(--surface);padding:16px 14px}
.hero-tile{background:var(--surface)}
.kpi-num{font-size:32px;font-weight:650;font-variant-numeric:tabular-nums;line-height:1.1}
.kpi-den{font-size:15px;color:var(--muted);font-weight:400}
.kpi-label{font-size:12.5px;color:var(--ink2);margin-top:6px}
.kpi-note{font-size:11.5px;color:var(--muted);margin-top:3px}
.legend-row{display:flex;flex-wrap:wrap;gap:18px;align-items:center;margin:16px 0 4px;
  font-size:12.5px;color:var(--ink2)}
.view-row{display:flex;flex-wrap:wrap;gap:12px;align-items:center;margin:10px 0 0;
  font-size:12.5px;color:var(--ink2);max-width:960px}
.view-row button{font:inherit;font-size:12px;padding:4px 10px;border-radius:6px;
  border:1px solid var(--border);background:var(--surface);color:var(--ink);cursor:pointer}
.view-row button[aria-pressed="true"]{background:var(--ink);color:var(--surface)}
.lg{display:inline-flex;align-items:center;gap:7px}
.sw{width:22px;height:3px;border-radius:2px;display:inline-block}
.sw.cmd{background:var(--series-1)}
.sw.act{background:var(--series-2)}
.sw.plan{background:none;height:0;border-top:1px dotted var(--plan)}
.sw.map{height:12px;border-radius:2px;background:#8a8982;border:1px solid var(--border)}
.sw.stall{height:12px;border-radius:2px;background:var(--stall);border:1px solid rgba(250,178,25,.35)}
.ringkey{width:12px;height:12px;border:1px dashed var(--good);border-radius:50%;display:inline-block;flex:none}
.arrowkey{width:24px;height:10px;display:inline-block;flex:none;color:var(--series-1)}
.cards{display:grid;grid-template-columns:1fr;gap:14px;margin-top:14px}
.card{background:var(--surface);border:1px solid var(--border);border-radius:10px;padding:16px 18px}
.card-head{display:flex;align-items:center;gap:12px;flex-wrap:wrap}
.tid{font-size:18px;font-weight:650;font-variant-numeric:tabular-nums}
.date{font-size:12px;color:var(--muted);margin-left:2px}
.chip{display:inline-flex;align-items:center;gap:6px;font-size:12px;font-weight:550;
  padding:3px 9px;border-radius:999px;border:1px solid var(--border);white-space:nowrap}
.chip::before{content:"";width:7px;height:7px;border-radius:50%;background:currentColor}
.cat-arrive{color:var(--good);background:rgba(12,163,12,.09)}
.cat-nav{color:#9a6400;background:rgba(250,178,25,.14)}
.cat-legs{color:var(--crit);background:rgba(192,57,43,.10)}
.cat-start{color:var(--start);background:rgba(122,120,112,.10)}
.cat-unknown{color:var(--muted);background:rgba(137,135,129,.10)}
@media (prefers-color-scheme: dark){
  .cat-nav{color:#f2b21c}
  .cat-arrive{color:#2fb82f}
  .cat-legs{color:#e05a4b}
}
.reason{margin:10px 0 2px;color:var(--ink2);font-size:13.5px;max-width:1000px}
.manual{margin:6px 0 0;font-size:12px;color:var(--muted)}
.manual b{color:var(--ink2);font-weight:550}
.stats{display:flex;flex-wrap:wrap;gap:7px;margin:10px 0 6px}
.stat{font-size:11.5px;color:var(--ink2);background:var(--page);border:1px solid var(--border);
  border-radius:6px;padding:3px 7px;font-variant-numeric:tabular-nums}
.card-body{display:grid;grid-template-columns:minmax(260px,38%) 1fr;gap:16px;margin-top:8px;align-items:start}
figure{margin:0;position:relative}
figcaption{font-size:11.5px;color:var(--muted);margin-bottom:4px}
svg{display:block;width:100%;height:auto;overflow:visible}
.map-svg{background:var(--page);border-radius:8px;overflow:hidden}
.charts{display:grid;grid-template-rows:1fr 1fr;gap:8px}
.tip{position:absolute;pointer-events:none;background:var(--surface);color:var(--ink);
  border:1px solid var(--border);border-radius:6px;padding:4px 7px;font-size:11px;
  box-shadow:0 2px 8px rgba(0,0,0,.12);opacity:0;transition:opacity .08s;white-space:nowrap;z-index:3}
.table-wrap{margin-top:18px;overflow-x:auto;border:1px solid var(--border);border-radius:10px}
table{border-collapse:collapse;width:100%;background:var(--surface);font-size:12.5px}
th,td{padding:9px 10px;text-align:left;border-bottom:1px solid var(--border);vertical-align:top}
th{font-size:11px;color:var(--muted);font-weight:550;letter-spacing:.02em;white-space:nowrap}
tbody tr:last-child td{border-bottom:0}
td.num{text-align:right;font-variant-numeric:tabular-nums;white-space:nowrap}
td.mono{font-variant-numeric:tabular-nums;white-space:nowrap}
td.why{color:var(--ink2);min-width:220px}
.method{max-width:900px}
.method li{margin:4px 0;color:var(--ink2)}
.method code{font-size:12px;background:var(--page);border:1px solid var(--border);border-radius:4px;padding:1px 5px}
.note{background:var(--surface);border:1px solid var(--border);border-left:3px solid var(--warn);
  border-radius:8px;padding:12px 14px;font-size:13px;color:var(--ink2);margin:14px 0}
.note strong{color:var(--ink)}
footer{margin-top:48px;padding-top:16px;border-top:1px solid var(--border);
  font-size:12px;color:var(--muted)}
@media (max-width:820px){
  main{padding:24px 16px 60px}
  h1{font-size:24px}
  .kpis{grid-template-columns:1fr 1fr}
  .card-body{grid-template-columns:1fr}
}
</style>
</head>
<body>
<main>
<header>
  <p class="kicker">真机导航 · 试次分层审计</p>
  <h1>@@HEADLINE@@</h1>
  <p class="lede">@@LEDE@@</p>
  <div class="meta">@@META@@</div>
</header>

<section class="kpis">@@KPIS@@</section>

@@CONCLUSIONS@@

<section>
  <h2>逐次证据</h2>
  <div class="legend-row">
    <span class="lg"><span class="sw cmd"></span>导航命令（nav2 limiter 输出）</span>
    <span class="lg"><span class="sw act"></span>车身实际（激光雷达里程计）</span>
    <span class="lg"><span class="sw plan"></span>初始规划</span>
    <span class="lg"><span class="sw map"></span>底图：静态地图（深灰=障碍，浅灰=未知）</span>
    <span class="lg"><span class="sw stall"></span>脱节窗：命令在、车没跟上</span>
    <span class="lg"><span class="ringkey"></span>终点虚线圈 = 导航位置判定半径 0.35 m</span>
    <span class="lg"><svg class="arrowkey" viewBox="0 0 24 10" aria-hidden="true"><path d="M1 5h15M16 1.5 23 5l-7 3.5" fill="none" stroke="currentColor" stroke-width="1.8"/></svg>末端箭头 = 轨迹末端的车头朝向</span>
    <span class="lg" style="color:var(--muted)">两轴都取<b>大小</b>，只比“快不快”，不判方向</span>
  </div>
  <div class="view-row">
    <button id="flipView" type="button" aria-pressed="true">切到地图视角（RViz）</button>
    <span>轨迹默认按<b>现场俯视</b>画（y 翻转），与站在房间上方往下看一致；底图是静态地图
      <code>robot_lab_20261030</code>。轨迹位姿取激光雷达 <code>/Odometry</code>，经
      <code>/odom2map</code> 合成到 map；TF <code>odom→base_footprint</code> 只作对照（它多加了
      1.25m 垂直杆臂，随躯干摆动放大里程读数，见「口径与边界」）。地图系本身是
      实地的 <b>y 镜像</b>，“地图视角”会把它左右镜像回去，与 RViz 屏幕一致。</span>
  </div>
  <div class="cards" id="cards"></div>
</section>

<section>
  <h2>总表</h2>
  <div class="table-wrap">
    <table>
      <thead><tr>
        <th>试次</th><th>时间</th><th>归类</th><th>rc</th><th>末距目标 (m)</th>
        <th>首末净位移 (m)</th><th>累计位姿路程 / 规划 (m)</th><th>命令圈数</th><th>实际圈数</th>
        <th>命令饱和</th><th>长停占比</th><th>一句话</th>
      </tr></thead>
      <tbody>@@TABLE@@</tbody>
    </table>
  </div>
</section>

@@METHOD@@

<footer>
  生成器：<span class="mono">F1/navigation/tools/triage/nav_triage.py</span> ·
  数据源：<span class="mono">@@ROOT@@</span> ·
  本页只读，不改 F1 / navigation / nav-tools，不占 81，不动机器人。
</footer>
</main>

<script>
const MAP = @@MAP@@;
const DATA = @@DATA@@;

const NS = "http://www.w3.org/2000/svg";
function el(n, attrs={}) {
  const e = document.createElementNS(NS, n);
  for (const [k,v] of Object.entries(attrs)) e.setAttribute(k, v);
  return e;
}
function fmt(v, nd=2) { return (v===null || v===undefined) ? "—" : Number(v).toFixed(nd); }

function niceMax(v) {
  if (!v || v <= 0) return 0.45;
  return Math.max(0.45, Math.ceil(v * 1.15 * 10) / 10);
}

function extent(pts, pad=0.45) {
  const MIN = 10.0; // 视野至少 10m × 10m；地图不足 10m 时放全图
  const bx0=MAP.x0, bx1=MAP.x1;
  const by0=SITE_VIEW ? -MAP.y1 : MAP.y0;
  const by1=SITE_VIEW ? -MAP.y0 : MAP.y1;
  let xs = pts.map(p=>p[0]), ys = pts.map(p=>p[1]);
  let x0=Math.min(...xs)-pad, x1=Math.max(...xs)+pad;
  let y0=Math.min(...ys)-pad, y1=Math.max(...ys)+pad;
  [x0,x1]=place(x0,x1,bx0,bx1);
  [y0,y1]=place(y0,y1,by0,by1);
  return {x0,x1,y0,y1};
  // 窗口取 bbox 与 MIN 的较大者，但不超过地图本身；地图不足 MIN 时即为全图
  function place(a0,a1,b0,b1) {
    const w=Math.min(Math.max(MIN,a1-a0), b1-b0);
    let lo=(a0+a1)/2 - w/2;
    const loMin=Math.max(b0, a1-w), loMax=Math.min(b1-w, a0);
    if (loMin<=loMax) lo=Math.min(Math.max(lo,loMin),loMax);
    return [lo, lo+w];
  }
}

let SITE_VIEW = true; // true = 现场俯视（y 翻转，默认）；false = 地图系（RViz 视角）

function trajMap(t) {
  const W=380, H=320, P=34;
  const FY = v => SITE_VIEW ? -v : v;
  const pts = [...t.path, ...t.plan, [t.goal[0], t.goal[1]]]
    .map(p => [p[0], FY(p[1])]);
  const ex = extent(pts);
  const dx = ex.x1-ex.x0, dy = ex.y1-ex.y0;
  const sc = Math.min((W-2*P)/dx, (H-2*P)/dy);
  const ox = P + (W-2*P - dx*sc)/2, oy = P + (H-2*P - dy*sc)/2;
  const X = x => ox + (x-ex.x0)*sc;
  const Yf = fy => H - (oy + (fy-ex.y0)*sc); // fy 已经是“画布上的 y”
  const Y = y => Yf(FY(y));
  const svg = el("svg", {viewBox:`0 0 ${W} ${H}`, class:"map-svg", role:"img",
    "aria-label":"轨迹俯视图"});

  // 静态地图底图（PNG 第 0 行 = 地图最大 y；地图系，随 SITE_VIEW 一起翻转）
  const mw=(MAP.x1-MAP.x0)*sc, mh=(MAP.y1-MAP.y0)*sc;
  const clipId="clip_"+String(t.id).replace(/[^A-Za-z0-9_-]/g,"_");
  const defs=el("defs");
  const cp=el("clipPath",{id:clipId});
  cp.appendChild(el("rect",{x:P, y:P, width:W-2*P, height:H-2*P}));
  defs.appendChild(cp); svg.appendChild(defs);
  const gmap=el("g",{"clip-path":`url(#${clipId})`});
  if (SITE_VIEW) {
    gmap.appendChild(el("image",{href:MAP.uri, x:0, y:0, width:mw, height:mh,
      preserveAspectRatio:"none",
      transform:`translate(${X(MAP.x0)},${Y(MAP.y1)}) scale(1,-1)`}));
  } else {
    gmap.appendChild(el("image",{href:MAP.uri, x:X(MAP.x0), y:Y(MAP.y1),
      width:mw, height:mh, preserveAspectRatio:"none"}));
  }
  svg.appendChild(gmap);

  // 网格 + 刻度
  for (let i=0;i<=2;i++) {
    const xv = ex.x0 + dx*i/2, px = X(xv);
    svg.appendChild(el("line",{x1:px,y1:P-6,x2:px,y2:H-P+6,stroke:"var(--grid)","stroke-width":1}));
    svg.appendChild(el("text",{x:px,y:H-8,"text-anchor":"middle",fill:"var(--muted)","font-size":9},
      )).textContent = xv.toFixed(1);
  }
  for (let i=0;i<=2;i++) {
    const yv = ex.y0 + dy*i/2, py = Yf(yv);
    svg.appendChild(el("line",{x1:P-6,y1:py,x2:W-P+6,y2:py,stroke:"var(--grid)","stroke-width":1}));
    svg.appendChild(el("text",{x:8,y:py+3,fill:"var(--muted)","font-size":9})).textContent =
      (SITE_VIEW ? -yv : yv).toFixed(1);
  }
  // 目标位置容差圈：nav2_real.yaml general_goal_checker xy_goal_tolerance = 0.35 m
  const gx=X(t.goal[0]), gy=Y(t.goal[1]), gr=0.35*sc;
  svg.appendChild(el("circle",{cx:gx,cy:gy,r:gr,fill:"none",stroke:"var(--good)",
    "stroke-width":1,"stroke-dasharray":"3 3",opacity:.55}));
  // 目标十字
  svg.appendChild(el("path",{d:`M${gx-7},${gy}H${gx+7}M${gx},${gy-7}V${gy+7}`,
    stroke:"var(--good)","stroke-width":2,"stroke-linecap":"round"}));
  svg.appendChild(el("text",{x:gx+9,y:gy-7,fill:"var(--ink2)","font-size":10})).textContent="目标";

  // 实际采样点 → 初始规划的横向偏离（每 ~24 点一条虚线，别盖过轨迹）
  if (t.plan.length > 1 && t.path.length > 2) {
    const stride = Math.max(1, Math.round(t.path.length / 24));
    t.path.forEach((p,i)=>{
      if (i % stride) return;
      const q = nearestOnPlan(p[0], p[1], t.plan);
      if (!q) return;
      svg.appendChild(el("line",{x1:X(p[0]),y1:Y(p[1]),x2:X(q[1]),y2:Y(q[2]),
        stroke:"var(--muted)","stroke-width":0.8,"stroke-dasharray":"2 2",opacity:.35}));
    });
  }
  // 初始规划（实线，与蓝线同图；偏离多少直接看两线间距/虚线长度）
  if (t.plan.length > 1) {
    const d = t.plan.map((p,i)=>`${i?"L":"M"}${X(p[0])},${Y(p[1])}`).join(" ");
    svg.appendChild(el("path",{d,fill:"none",stroke:"var(--plan)","stroke-width":1.8,
      "stroke-linejoin":"round","stroke-linecap":"round",opacity:.9}));
  }
  // 实际轨迹
  const d = t.path.map((p,i)=>`${i?"L":"M"}${X(p[0])},${Y(p[1])}`).join(" ");
  svg.appendChild(el("path",{d,fill:"none",stroke:"var(--series-1)","stroke-width":2,
    "stroke-linejoin":"round","stroke-linecap":"round"}));
  // 起点 + 朝向
  const sx=X(t.start[0]), sy=Y(t.start[1]);
  const hx=Math.cos(t.start[2]), hy=(SITE_VIEW?1:-1)*Math.sin(t.start[2]);
  const arrow=el("line",{x1:sx,y1:sy,x2:sx+hx*16,y2:sy+hy*16,
    stroke:"var(--ink2)","stroke-width":1.5,"stroke-linecap":"round"});
  const at=el("title"); at.textContent="箭头=机器人朝向（TF odom→base_footprint 的 yaw）";
  arrow.appendChild(at); svg.appendChild(arrow);
  svg.appendChild(el("circle",{cx:sx,cy:sy,r:5,fill:"var(--ink)"}));
  svg.appendChild(el("text",{x:sx+8,y:sy-8,fill:"var(--ink2)","font-size":10})).textContent="起点";
  // 最近点（“进到目标附近又开走”的试次）
  if (t.nearest) {
    const [nx,ny,nd,nt]=t.nearest, px=X(nx), py=Y(ny);
    svg.appendChild(el("circle",{cx:px,cy:py,r:6,fill:"none",stroke:"var(--ink2)",
      "stroke-width":1.6,"stroke-dasharray":"2 2"}));
    svg.appendChild(el("circle",{cx:px,cy:py,r:1.8,fill:"var(--ink2)"}));
    const lab=el("text",{x:px+9,y:py+13,fill:"var(--ink2)","font-size":10});
    lab.textContent=`最近 ${nd.toFixed(2)}m（${nt.toFixed(0)}s）`;
    svg.appendChild(lab);
  }
  // 轨迹末端箭头：位置=画出来的轨迹终点，朝向=同一时刻 TF odom→base_footprint 的 yaw
  if (t.final) {
    const [fx,fy,fyaw]=t.final;
    const fpx=X(fx), fpy=Y(fy);
    const fhx=Math.cos(fyaw), fhy=(SITE_VIEW?1:-1)*Math.sin(fyaw);
    const flen=22, ftx=fpx+fhx*flen, fty=fpy+fhy*flen;
    const fang=Math.atan2(fty-fpy,ftx-fpx);
    const fdx=Math.cos(fang), fdy=Math.sin(fang), fnx=-fdy, fny=fdx;
    const fbx=ftx-8*fdx, fby=fty-8*fdy;
    svg.appendChild(el("line",{x1:fpx,y1:fpy,x2:ftx,y2:fty,
      stroke:"var(--series-1)","stroke-width":2.4,"stroke-linecap":"round"}));
    const fhead=el("polygon",{points:`${ftx},${fty} ${fbx+4.5*fnx},${fby+4.5*fny} `+
      `${fbx-4.5*fnx},${fby-4.5*fny}`,fill:"var(--series-1)"});
    svg.appendChild(fhead);
    // 不再给箭头起点加白色描边：那圈白会切断底下的实际轨迹
    svg.appendChild(el("circle",{cx:fpx,cy:fpy,r:2.4,fill:"var(--series-1)"}));
    const ft=el("title");
    ft.textContent="末端箭头 = 轨迹末端的车头朝向（TF odom→base_footprint 的 yaw）";
    fhead.appendChild(ft);
  }
  const gtt=el("title"); gtt.textContent=`目标 (${t.goal[0]}, ${t.goal[1]})`;
  svg.querySelectorAll("path").forEach(p=>p.appendChild(gtt.cloneNode(true)));
  return svg;
}

function timeChart(t, kind) {
  const W=600, H=150, L=40, R=12, T=10, B=24;
  const isTurn = kind==="wz";
  const cmd = isTurn ? t.cmd_wz : t.cmd_vx;
  const act = isTurn ? t.act_wz : t.act_v;
  const maxV = niceMax(Math.max(...cmd.filter(v=>v!=null), ...act.filter(v=>v!=null), 0));
  const dur = t.t[Math.max(0,t.t.length-1)] || 1;
  const X = s => L + (s/dur)*(W-L-R);
  const Y = v => H-B - (v/maxV)*(H-T-B);

  const svg = el("svg",{viewBox:`0 0 ${W} ${H}`, role:"img",
    "aria-label": isTurn?"转向速度对照":"前进速度对照"});

  // 脱节窗
  for (const [a,b] of t.stalls) {
    if (b < 0 || a > dur) continue;
    svg.appendChild(el("rect",{x:X(Math.max(0,a)),y:T,
      width:Math.max(1,X(Math.min(dur,b))-X(Math.max(0,a))),height:H-T-B,
      fill:"var(--stall)"}));
  }
  // 网格
  for (let i=0;i<=2;i++) {
    const v=maxV*i/2, y=Y(v);
    svg.appendChild(el("line",{x1:L,y1:y,x2:W-R,y2:y,stroke:"var(--grid)","stroke-width":1}));
    svg.appendChild(el("text",{x:L-6,y:y+3,"text-anchor":"end",fill:"var(--muted)","font-size":9}))
      .textContent = v.toFixed(2);
  }
  for (let i=0;i<=2;i++) {
    const s=dur*i/2, x=X(s);
    svg.appendChild(el("text",{x,y:H-8,"text-anchor":"middle",fill:"var(--muted)","font-size":9}))
      .textContent = Math.round(s)+"s";
  }
  const unit = isTurn ? "rad/s" : "m/s";

  function line(vals, color) {
    let d="", pen=false;
    vals.forEach((v,i)=>{
      if (v==null) { pen=false; return; }
      const cmdX=X(t.t[i]);
      d += (pen?"L":"M")+cmdX+","+Y(v);
      pen=true;
    });
    if (d) svg.appendChild(el("path",{d,fill:"none",stroke:color,"stroke-width":2,
      "stroke-linejoin":"round","stroke-linecap":"round"}));
  }
  line(cmd,"var(--series-1)");
  line(act,"var(--series-2)");

  // 悬停
  const hit = el("rect",{x:L,y:T,width:W-L-R,height:H-T-B,fill:"transparent"});
  svg.appendChild(hit);
  const cross = el("line",{x1:0,y1:T,x2:0,y2:H-B,stroke:"var(--axis)","stroke-width":1,
    "stroke-dasharray":"2 3",opacity:0});
  svg.appendChild(cross);
  svg._hover = ev => {
    const rect = svg.getBoundingClientRect();
    const px = (ev.clientX-rect.left) * W/rect.width;
    const s = Math.max(0, Math.min(dur, (px-L)/(W-L-R)*dur));
    const i = Math.max(0, Math.min(t.t.length-1, Math.round(s/0.5)));
    cross.setAttribute("x1",X(t.t[i])); cross.setAttribute("x2",X(t.t[i]));
    cross.setAttribute("opacity",1);
    return {i, label:`t=${t.t[i].toFixed(1)}s · 命令 ${fmt(cmd[i])} · 实际 ${fmt(act[i])} ${unit}`};
  };
  svg._leave = () => { cross.setAttribute("opacity",0); };
  return svg;
}

// 点到折线最近点：轨迹图里画“实际采样点 → 初始规划”的横向偏离连线用。
function nearestOnPlan(px, py, pts) {
  let best = null;
  for (let i=0;i<pts.length-1;i++) {
    const ax=pts[i][0], ay=pts[i][1], bx=pts[i+1][0], by=pts[i+1][1];
    const vx=bx-ax, vy=by-ay, L2=vx*vx+vy*vy;
    if (L2 < 1e-9) continue;
    const u=Math.max(0, Math.min(1, ((px-ax)*vx+(py-ay)*vy)/L2));
    const qx=ax+vx*u, qy=ay+vy*u;
    const d=Math.hypot(px-qx, py-qy);
    if (!best || d<best[0]) best=[d,qx,qy];
  }
  return best;
}

function stat(text) {
  const s=document.createElement("span"); s.className="stat"; s.textContent=text; return s;
}

function renderCard(t) {
  const m=t.metrics;
  const card=document.createElement("article"); card.className="card";

  const head=document.createElement("div"); head.className="card-head";
  const id=document.createElement("div");
  id.innerHTML=`<span class="tid">${t.id}</span> <span class="date">${t.date}</span>`;
  head.appendChild(id);
  const chip=document.createElement("span"); chip.className="chip "+t.cat_class;
  chip.textContent=t.cat_label; head.appendChild(chip);
  card.appendChild(head);

  const reason=document.createElement("p"); reason.className="reason";
  reason.textContent=t.reason; card.appendChild(reason);

  if (t.manual) {
    const man=document.createElement("p"); man.className="manual";
    man.innerHTML="<b>人工记录：</b>"+t.manual; card.appendChild(man);
  }

  const stats=document.createElement("div"); stats.className="stats";
  stats.appendChild(stat(`末距目标 ${fmt(m.goal_err_xy)}m`));
  stats.appendChild(stat(`首末净位移 ${fmt(m.net_m,2)}m`));
  if (m.span_m != null) stats.appendChild(stat(`离起点最远 ${fmt(m.span_m,1)}m`));
  stats.appendChild(stat(`累计位姿路程 ${fmt(m.path_m,1)}m / 规划 ${fmt(m.plan_m,1)}m`+
    (m.path_ratio?` (${fmt(m.path_ratio,1)}×)`:"") ));
  if (m.path_leg_m && m.path_m > 0.4 && m.path_leg_m > 1.25*m.path_m) {
    const leg=document.createElement("span"); leg.className="stat";
    leg.style.color="var(--muted)";
    leg.textContent=`TF 杆臂端点 ${fmt(m.path_leg_m,1)}m（${fmt(m.path_leg_m/m.path_m,1)}×，随躯干摆动放大）`;
    stats.appendChild(leg);
  }
  if (t.nearest) {
    stats.appendChild(stat(`最近 ${fmt(t.nearest[2])}m @${fmt(t.nearest[3],0)}s，随后离开`));
  }
  stats.appendChild(stat(`命令 ${fmt(m.cmd_turns,1)} 圈`));
  stats.appendChild(stat(`实际 ${fmt(m.body_turns,1)} 圈`));
  stats.appendChild(stat(`命令饱和 ${fmt(100*(m.wz_sat_frac||0),0)}%`));
  stats.appendChild(stat(`长停 ${fmt(100*(m.stall_frac||0),0)}%`));
  stats.appendChild(stat(`rc ${m.rc}`));
  card.appendChild(stats);

  const body=document.createElement("div"); body.className="card-body";

  const figMap=document.createElement("figure");
  const capMap=document.createElement("figcaption");
  let capTxt="轨迹（俯视，单位 m，雷达里程计）· "+
    (SITE_VIEW?"现场俯视（y 翻转）":"地图系 / RViz 视角")+
    " · 底图=静态地图（全图）· 蓝=实际（1.2s 平滑；横向摆幅仅厘米级，图上≈1px）"+
    " · 紫实线=初始规划（基本为直线；起点=规划触发时位姿，不是起点标记；"+
    "细虚线=采样点到规划的横向偏离）"+
    "，绿十字=目标，绿色虚线圈=导航位置判定半径 0.35 m，末端箭头=轨迹末端车头朝向"+
    (t.nearest?"，空心圈=最近点（之后离开）":"");
  if (m.plan_dev_med!=null) {
    capTxt+=` · 横偏中位 ${fmt(m.plan_dev_med)}m / 最大 ${fmt(m.plan_dev_max)}m`;
  }
  if (m.plan_prog_end!=null) {
    capTxt+=` · 沿线走到 ${fmt(m.plan_prog_end,1)}m / 规划 ${fmt(m.plan_m,1)}m`;
    if (m.plan_prog_frac!=null) capTxt+=`（${Math.round(100*m.plan_prog_frac)}%）`;
  }
  if (m.plan_prog_frac!=null && m.plan_prog_frac<0.25) {
    capTxt+=" · 车几乎没沿规划推进，横偏小是“没走出去”，不是“跟得准”";
  } else if (m.plan_prog_frac!=null && m.plan_prog_frac>0.9 && m.plan_dev_med!=null && m.plan_dev_med>0.3) {
    capTxt+=" · 沿线里程已到终点附近，但横偏大 = 绕圈经过目标，不是沿规划走";
  }
  capMap.textContent=capTxt;
  figMap.appendChild(capMap);
  figMap.appendChild(trajMap(t));
  body.appendChild(figMap);

  const charts=document.createElement("div"); charts.className="charts";
  for (const [kind,label] of [["wz","转向速度 |ω|（rad/s，只看大小）"],["vx","前进速度 |v|（m/s，只看大小）"]]) {
    const fig=document.createElement("figure");
    const cap=document.createElement("figcaption"); cap.textContent=label;
    fig.appendChild(cap);
    const svg=timeChart(t,kind); fig.appendChild(svg);
    const tip=document.createElement("div"); tip.className="tip"; fig.appendChild(tip);
    svg.addEventListener("mousemove", ev=>{
      const r=svg._hover(ev); if(!r) return;
      tip.textContent=r.label;
      const fr=fig.getBoundingClientRect();
      const x=ev.clientX-fr.left, y=ev.clientY-fr.top;
      tip.style.left=Math.min(x+12, fr.width-tip.offsetWidth-4)+"px";
      tip.style.top=Math.max(2,y-tip.offsetHeight-10)+"px";
      tip.style.opacity=1;
    });
    svg.addEventListener("mouseleave", ()=>{svg._leave(); tip.style.opacity=0;});
    charts.appendChild(fig);
  }
  body.appendChild(charts);

  card.appendChild(body);
  return card;
}

const cards=document.getElementById("cards");
function renderAll(){
  cards.innerHTML="";
  for (const t of DATA) cards.appendChild(renderCard(t));
}
renderAll();
const flipBtn=document.getElementById("flipView");
flipBtn.addEventListener("click", ()=>{
  SITE_VIEW=!SITE_VIEW;
  flipBtn.setAttribute("aria-pressed", SITE_VIEW?"true":"false");
  flipBtn.textContent=SITE_VIEW?"切到地图视角（RViz）":"切到现场俯视（y 翻转）";
  renderAll();
});
</script>
</body>
</html>"""

# 旧「近目标：命令右转 vs 车身实际右转（四包同窗口）」一节。
# 固定四包（160608/171816/155444/174851）的审计产物，不随 --only 重算；
# 由 judgment.include_near_goal_block 控制是否插入。
NEAR_GOAL_BLOCK = r"""  <h3>近目标：命令右转 vs 车身实际右转（四包同窗口）</h3>
  <p>这一节只分命令层和执行层，不碰规划层。窗口=激光首次进目标 2.0m 内 → 该包首个
    <code>/stand_mode</code> 事件（没有就取包尾）；这样不把站定后的零速令算进去。
    命令取 <code>/cmd_vel_limiter</code>（odom_bridge 反号之后、AimRT 之前，底盘口径
    <b>+wz=现场左</b>）；实际取雷达 map 位姿的 yaw 速率（地图系是实地的 y 镜像，
    <b>+yaw=现场右</b>）。两者原始符号相反，表中已分别换算成“该方向的幅值”
    （右转列按现场右为正，左转列按现场左为正），所以四列都读正数，不能拿原始
    话题值直接对号。</p>
  <div class="table-wrap">
    <table>
      <thead><tr>
        <th>包</th><th>结果</th><th>窗口</th><th>右转令占比</th>
        <th>右转：实际 / 命令</th><th>左转：实际 / 命令</th>
        <th>右转样本里真的右转</th><th>左转样本里真的左转</th>
      </tr></thead>
      <tbody>
        <tr><td class="mono">160608</td><td>到达</td><td class="num">40.9s</td><td class="num">76%</td>
          <td class="num">+0.187 / 0.398（47%）</td><td class="num">+0.054 / 0.25（22%）</td>
          <td class="num">80%</td><td class="num">56%</td></tr>
        <tr><td class="mono">171816</td><td>到达</td><td class="num">37.1s</td><td class="num">77%</td>
          <td class="num">+0.243 / 0.400（61%）</td><td class="num">+0.066 / 0.21（32%）</td>
          <td class="num">79%</td><td class="num">60%</td></tr>
        <tr><td class="mono">155444</td><td>失败</td><td class="num">99.5s</td><td class="num">59%</td>
          <td class="num">+0.005 / 0.400（1%）</td><td class="num">+0.051 / 0.40（13%）</td>
          <td class="num">36%</td><td class="num">60%</td></tr>
        <tr><td class="mono">174851</td><td>失败</td><td class="num">45.1s</td><td class="num">65%</td>
          <td class="num">+0.004 / 0.400（1%）</td><td class="num">+0.113 / 0.40（29%）</td>
          <td class="num">44%</td><td class="num">74%</td></tr>
      </tbody>
    </table>
  </div>
  <p class="note">“真的右转/左转”=该采样点实际角速度 &gt; 0.02rad/s。窗口截到首个 stand
    事件：160608 +63.7s、171816 +64.6s、155444 +125.8s；174851 全包没有 stand 事件。
    失败两包在窗口主体仍是 walk，不是站着不动。</p>
  <ul>
    <li><b>失败腿不是“导航没发右转令”</b>：右转令占 59–65%，中位 0.400rad/s；
      实际只执行 0.005 / 0.004（1%）。成功两包同一窗口执行 47–61%。同一个门口点、
      同一套栈，区别发生在命令之后，不在“导航选没选右转”。</li>
    <li><b>失败两包左右不对称</b>：同是 0.40 的命令，右转只执行 1%，左转还能执行
      13–29%；右转采样里只有 36–44% 真往右转，左转采样 60–74%。方向和你说的左偏一致。
      但成功两包反过来是右转执行更好（47–61% vs 左 22–32%，且左令中位只有 0.21–0.25，
      幅度不同，不能直接比比值）。所以不是“四包恒定左偏”，是失败腿的右转执行塌陷、
      左转还剩一点，方向选择性跟左偏相符。</li>
    <li><b>失败包“右转不执行”时车几乎停住</b>：这些采样点车速中位 0.03–0.05m/s；
      成功包同类采样 0.25–0.27m/s（在走，只是当刻没右转）。所以失败更像“低速/停住时
      转不动”，不是“边正常前进边不转”。包里没有关节、电流、接触或局部代价地图，
      分不清是小脑没跟、低层没收到（聋）、还是门框/墙顶住——三者都在执行层，修法不同。</li>
    <li><b>近直行段不能单独证明直行左偏</b>：只看 |wz|&lt;0.1 且前进的采样，
      曲率四分位跨正负（约 ±0.6rad/m）；成功包中位偏右，失败包近零/略偏左。
      这批旧包能独立加的是“右转令执行塌陷”，不是一条恒定的直行左偏曲线。
      直行左偏本身仍以你另做的直行试验为准。</li>
    <li><b>时间线</b>：11-18 的包在换下半身之前。现在新腿上证实/观察到的左偏，
      不能直接反推成 11-18 打圈的原因；反过来，11-18 也只能证明旧腿“右转不执行”，
      不能给出新腿左偏的幅度或固定符号。</li>
  </ul>
"""
