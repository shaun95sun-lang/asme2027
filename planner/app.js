/* ASME 2027 策略規劃器
 * 場地座標單位 mm；速度 m/s；時間秒。
 * 每個項目可存多套策略：機器人參數 r + 路徑點 wps（每點可掛一串動作 acts）。
 * simulate() 依梯形速度曲線算出每一段的時間，evaluate() 依規則算分。
 */
(function(){
"use strict";
var AUTO = 30, END = 150, KEY = "asme2027-planner-v1";

// ---------------------------------------------------------------- 小工具
function el(tag, attrs, html){ var e = document.createElement(tag); if (attrs) for (var k in attrs) e.setAttribute(k, attrs[k]); if (html != null) e.innerHTML = html; return e; }
function esc(s){ return String(s).replace(/[&<>"]/g, function(c){ return { "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;" }[c]; }); }
function fmt(x, d){ if (!isFinite(x)) return "—"; d = d == null ? 1 : d; var v = Math.round(x * Math.pow(10, d)) / Math.pow(10, d); var s = v.toFixed(d); if (s.indexOf(".") >= 0) s = s.replace(/0+$/, "").replace(/\.$/, ""); return s === "-0" ? "0" : s; }
function clamp(x, a, b){ return Math.max(a, Math.min(b, x)); }
function hyp(dx, dy){ return Math.sqrt(dx * dx + dy * dy); }
function R(id){ return '<a href="../rule-search/?q=' + encodeURIComponent(id) + '">' + id + "</a>"; }
function Q(n, t){ return '<a href="../rule-review/#i' + n + '">疑義 #' + n + (t ? " " + t : "") + "</a>"; }
function clock(t){ t = Math.max(0, t); var m = Math.floor(t / 60), s = t - 60 * m; return m + ":" + (s < 10 ? "0" : "") + s.toFixed(1); }
function angDiff(a, b){ var d = b - a; while (d > Math.PI) d -= 2 * Math.PI; while (d <= -Math.PI) d += 2 * Math.PI; return d; }
function clone(o){ return JSON.parse(JSON.stringify(o)); }
function toast(msg){ var t = document.getElementById("toast"); t.textContent = msg; t.classList.add("on"); clearTimeout(toast._h); toast._h = setTimeout(function(){ t.classList.remove("on"); }, 1800); }

// 從靜止加速到 v、再減速到停：走 d 公尺要幾秒
function profile(d, v, a){ if (d <= 0) return 0; var d1 = v * v / (2 * a); return 2 * d1 <= d ? 2 * v / a + (d - 2 * d1) / v : 2 * Math.sqrt(d / a); }
// 同一條曲線上，第 t 秒走了幾公尺
function sAt(d, v, a, t){
  if (d <= 0) return 0;
  var vp = Math.min(v, Math.sqrt(a * d)), t1 = vp / a, d1 = vp * vp / (2 * a), tc = Math.max(0, (d - 2 * d1) / vp);
  t = clamp(t, 0, 2 * t1 + tc);
  if (t < t1) return 0.5 * a * t * t;
  if (t < t1 + tc) return d1 + vp * (t - t1);
  var td = t - t1 - tc; return Math.min(d, d1 + vp * tc + vp * td - 0.5 * a * td * td);
}
// 機器人外框：中心 (x,y)、朝向 hd（由 +y 起算，順時針為正）
function corners(x, y, hd, W, L){
  var fx = Math.sin(hd), fy = Math.cos(hd), rx = Math.cos(hd), ry = -Math.sin(hd);
  return [[1, 1], [1, -1], [-1, -1], [-1, 1]].map(function(s){ return [x + s[0] * fx * L / 2 + s[1] * rx * W / 2, y + s[0] * fy * L / 2 + s[1] * ry * W / 2]; });
}
function halfX(hd, W, L){ return Math.abs(Math.sin(hd)) * L / 2 + Math.abs(Math.cos(hd)) * W / 2; }
function halfY(hd, W, L){ return Math.abs(Math.cos(hd)) * L / 2 + Math.abs(Math.sin(hd)) * W / 2; }
// 旋轉矩形和軸對齊矩形是否重疊（分離軸）
function hitBox(c, b){
  var bc = [[b.x0, b.y0], [b.x1, b.y0], [b.x1, b.y1], [b.x0, b.y1]];
  var axes = [[1, 0], [0, 1], [c[1][0] - c[0][0], c[1][1] - c[0][1]], [c[3][0] - c[0][0], c[3][1] - c[0][1]]];
  for (var i = 0; i < 4; i++){
    var ax = axes[i], a0 = Infinity, a1 = -Infinity, b0 = Infinity, b1 = -Infinity;
    c.forEach(function(p){ var v = p[0] * ax[0] + p[1] * ax[1]; a0 = Math.min(a0, v); a1 = Math.max(a1, v); });
    bc.forEach(function(p){ var v = p[0] * ax[0] + p[1] * ax[1]; b0 = Math.min(b0, v); b1 = Math.max(b1, v); });
    if (a1 <= b0 + 1e-6 || b1 <= a0 + 1e-6) return false;
  }
  return true;
}
// 機器人外緣到某個區域的距離（mm），區域在車身內為負
function gapTo(x, y, hd, W, L, b){
  var nx = clamp(x, b.x0, b.x1), ny = clamp(y, b.y0, b.y1), dx = nx - x, dy = ny - y, d = hyp(dx, dy);
  if (d < 1e-6) return -1;
  var ux = dx / d, uy = dy / d, ext = Math.abs(ux * Math.sin(hd) + uy * Math.cos(hd)) * L / 2 + Math.abs(ux * Math.cos(hd) - uy * Math.sin(hd)) * W / 2;
  return d - ext;
}
function nearest(list, x, y){ var best = null, bd = Infinity; list.forEach(function(b){ var d = hyp(clamp(x, b.x0, b.x1) - x, clamp(y, b.y0, b.y1) - y); if (d < bd){ bd = d; best = b; } }); return best; }

// ---------------------------------------------------------------- 儲存
var S = null;
try { S = JSON.parse(localStorage.getItem(KEY) || "null"); } catch (e) { S = null; }
if (!S || S.v !== 1) S = { v: 1, penOrder: "capFirst", disc: {}, ui: { overlay: true, snap: true, speed: 1 } };
S.ui = S.ui || { overlay: true, snap: true, speed: 1 };
function save(){ try { localStorage.setItem(KEY, JSON.stringify(S)); } catch (e) {} }

function finalScore(raw, cap, minor, voided){
  var a = Math.max(0, Math.min(raw, cap) - 10 * minor), b = Math.max(0, Math.min(raw - 10 * minor, cap));
  if (voided) return { score: 0, alt: null };
  var s = S.penOrder === "penFirst" ? b : a, o = S.penOrder === "penFirst" ? a : b;
  return { score: s, alt: o !== s ? o : null };
}

// ---------------------------------------------------------------- 共用欄位
var BASE = [
  { t: "legend", l: "底盤" },
  { k: "W", l: "車寬（左右）", t: "num", d: 400, u: "mm", min: 100, max: 1000 },
  { k: "L", l: "車長（前後）", t: "num", d: 400, u: "mm", min: 100, max: 1000 },
  { k: "v", l: "最高速度", t: "num", d: 1.2, u: "m/s", min: 0.1, step: 0.1 },
  { k: "a", l: "加減速度", t: "num", d: 1.5, u: "m/s²", min: 0.1, step: 0.1 },
  { k: "dt", l: "底盤型式", h: "差速底盤每次轉彎都要花時間原地轉向", t: "sel", d: "diff", o: [["diff", "差速／坦克"], ["holo", "全向（麥克納姆、全向輪、swerve）"]] },
  { k: "t90", l: "原地轉 90° 要幾秒", h: "只對差速底盤有效", t: "num", d: 0.5, u: "秒", min: 0, step: 0.1 },
  { k: "react", l: "自主結束到手動接手", h: "「等手動」動作會等到 30 秒＋這個時間", t: "num", d: 0.5, u: "秒", min: 0, step: 0.1 }
];
var PEN = [
  { t: "legend", l: "預估罰則" },
  { k: "minor", l: "輕微罰則次數", h: "每次 −10 分（10.1）", t: "num", d: 0, min: 0, step: 1 },
  { k: "voided", l: "無效回合", t: "chk", d: false }
];
var WAIT = { name: "等待", short: "等", color: "#888", f: [
  { k: "mode", l: "等到", t: "sel", d: "teleop", o: [["teleop", "人員操作階段開始（30 秒＋反應時間）"], ["sec", "固定秒數"]] },
  { k: "s", l: "秒數", h: "選「固定秒數」時才有用", t: "num", d: 1, u: "秒", min: 0, step: 0.5 }
], dur: null };

// ---------------------------------------------------------------- 場地繪圖
function painter(D){
  var V = D.view.V, fs = D.view.fs;
  function P(x, y){ var p = V(x, y); return Math.round(p[0] * 10) / 10 + "," + Math.round(p[1] * 10) / 10; }
  return {
    fs: fs,
    rect: function(x0, y0, x1, y1, a){ var p = V(x0, y0), q = V(x1, y1); return '<rect x="' + Math.min(p[0], q[0]) + '" y="' + Math.min(p[1], q[1]) + '" width="' + Math.abs(q[0] - p[0]) + '" height="' + Math.abs(q[1] - p[1]) + '" ' + (a || "") + "/>"; },
    line: function(x0, y0, x1, y1, a){ var p = V(x0, y0), q = V(x1, y1); return '<line x1="' + p[0] + '" y1="' + p[1] + '" x2="' + q[0] + '" y2="' + q[1] + '" ' + (a || "") + "/>"; },
    circ: function(x, y, r, a){ var p = V(x, y); return '<circle cx="' + p[0] + '" cy="' + p[1] + '" r="' + r + '" ' + (a || "") + "/>"; },
    poly: function(pts, a, open){ return "<" + (open ? "polyline" : "polygon") + ' points="' + pts.map(function(p){ return P(p[0], p[1]); }).join(" ") + '" ' + (a || "") + "/>"; },
    text: function(x, y, s, a, size){ var p = V(x, y); return '<text x="' + p[0] + '" y="' + p[1] + '" font-size="' + fs * (size || 1) + '" text-anchor="middle" dominant-baseline="middle" ' + (a || "") + ">" + esc(s) + "</text>"; }
  };
}
var FLOOR = 'fill="#f3f1ea" stroke="#777" stroke-width="20"';
var ZONE_START = 'fill="rgba(46,125,50,.14)" stroke="#2e7d32" stroke-width="12" stroke-dasharray="40 25"';

// ======================================================================
// 各項目
// ======================================================================
var D = [];

// ---------------------------------------------------------------- 短跑
(function(){
  var GATES = [
    { n: "G1", y: 1925, x0: 320, x1: 920 }, { n: "G2", y: 3575, x0: 1080, x1: 1680 },
    { n: "G3", y: 5225, x0: 320, x1: 920 }, { n: "G4", y: 6875, x0: 1080, x1: 1680 }
  ];
  var HURDLES = [{ n: "H1", y: 2875, x0: 1080, x1: 1680 }, { n: "H2", y: 5925, x0: 320, x1: 920 }];
  var FINISH = 7400, TRACK = { x0: 0, y0: 0, x1: 2000, y1: 7900 };
  var obstacles = [];
  HURDLES.forEach(function(h){
    obstacles.push({ x0: h.x0 - 20, x1: h.x0, y0: h.y - 75, y1: h.y + 75, name: h.n + " 立柱" }, { x0: h.x1, x1: h.x1 + 20, y0: h.y - 75, y1: h.y + 75, name: h.n + " 立柱" });
  });
  function wp(x, y, acts){ return { x: x, y: y, acts: acts || [] }; }
  var d = {
    id: "sprint", name: "短跑", en: "Sprint", cap: 100,
    view: { vb: [-200, -260, 8300, 2520], fs: 120, V: function(x, y){ return [y, x]; }, I: function(X, Y){ return [Y, X]; } },
    bounds: TRACK, start: { x0: 800, y0: 0, x1: 1200, y1: 400 }, obstacles: obstacles,
    fields: BASE.concat([
      { t: "legend", l: "規則判定" },
      { k: "overRule", l: "「越過」跨欄的判定", h: "規則沒定義（" + Q(23) + "）", t: "sel", d: "whole", o: [["whole", "整台車寬都在跨欄 600 mm 內"], ["any", "車身任一部分壓過即可"]] },
      { k: "round", l: "計時取整", h: "規則沒寫精度（" + Q(22) + "）", t: "sel", d: "ceil", o: [["ceil", "無條件進位到整秒"], ["round", "四捨五入"], ["none", "不取整"]] }
    ]).concat(PEN),
    defaults: { v: 1.5, a: 2, t90: 0.4 },
    acts: { wait: WAIT },
    refs: [R("12.1"), R("13-1"), Q(20, "終點緩衝"), Q(22, "計時精度"), Q(23, "跨欄判定")],
    hint: "點場地加路徑點，拖曳調整；點路徑線段可插入中間點。最後一點就是停車位置，要停在賽道內。",
    notes: [
      "閘門開口 600 mm、膠帶寬 20 mm；11/28 公告：機器人可以壓到膠帶，但不能超出膠帶外緣。這裡用「車身在膠帶外緣以內」判定通過。",
      "跨欄在 2875 mm（右側）和 5925 mm（左側），橫桿高 50 mm、立柱 120 mm。路徑壓到立柱會跳警告。",
      "完成時間以車尾完全越過終點線計；終點線後只剩 500 mm，最後一個路徑點就是煞停的位置（" + Q(20) + "）。",
      "差速底盤在每個路徑點都要轉向，轉向時間依「原地轉 90° 要幾秒」比例計算；全向底盤不用轉。"
    ],
    drawField: function(g){
      var h = g.rect(0, 0, 2000, 7900, FLOOR);
      h += g.rect(0, FINISH, 2000, 7900, 'fill="rgba(0,0,0,.05)"');
      for (var y = 1000; y < 7900; y += 1000) h += g.line(0, y, 2000, y, 'stroke="#d8d4c6" stroke-width="8"') + g.text(-90, y, y / 1000 + " m", 'fill="#999"', 0.7);
      h += g.rect(800, 0, 1200, 400, ZONE_START) + g.text(1000, 200, "起點", 'fill="#2e7d32"', 0.8);
      GATES.forEach(function(gt){
        h += g.rect(gt.x0 - 20, gt.y - 125, gt.x0, gt.y + 125, 'fill="#c62828"') + g.rect(gt.x1, gt.y - 125, gt.x1 + 20, gt.y + 125, 'fill="#c62828"');
        h += g.line(gt.x0, gt.y, gt.x1, gt.y, 'stroke="#c62828" stroke-width="10" stroke-dasharray="30 30"');
        h += g.text((gt.x0 + gt.x1) / 2, gt.y - 210, gt.n, 'fill="#c62828" font-weight="700"', 0.8);
      });
      HURDLES.forEach(function(hd){
        h += g.rect(hd.x0, hd.y - 10, hd.x1, hd.y + 10, 'fill="#8a5a00"') + g.rect(hd.x0 - 20, hd.y - 75, hd.x0, hd.y + 75, 'fill="#5a3a00"') + g.rect(hd.x1, hd.y - 75, hd.x1 + 20, hd.y + 75, 'fill="#5a3a00"');
        h += g.text((hd.x0 + hd.x1) / 2, hd.y - 200, hd.n + " 跨欄", 'fill="#8a5a00" font-weight="700"', 0.8);
      });
      h += g.rect(0, FINISH - 15, 2000, FINISH + 15, 'fill="#222"') + g.text(1000, FINISH + 250, "終點", 'fill="#222" font-weight="700"', 0.8);
      return h;
    },
    presets: function(){
      return [
        { name: "A 全程自主、兩個都越過", r: {}, wps: [wp(1000, 200), wp(620, 1925), wp(1380, 2600), wp(1380, 3575), wp(620, 5225), wp(620, 6200), wp(1380, 6875), wp(1200, 7650)] },
        { name: "B 繞過跨欄", r: {}, wps: [wp(1000, 200), wp(620, 1925), wp(720, 3000), wp(1380, 3575), wp(620, 5225), wp(1250, 5800), wp(1250, 6050), wp(1380, 6875), wp(1200, 7650)] },
        { name: "C 自主過 G1 後等手動", r: {}, wps: [wp(1000, 200), wp(620, 2150, [{ k: "wait", mode: "teleop", s: 1 }]), wp(1380, 2600), wp(1380, 3575), wp(620, 5225), wp(620, 6200), wp(1380, 6875), wp(1200, 7650)] }
      ];
    },
    evaluate: function(sim, st){
      var r = st.r, W = r.W, L = r.L, warns = [], lines = [], events = [];
      var smp = sample(sim, 0.01);
      function cross(y){
        for (var k = 1; k < smp.length; k++){
          var a = smp[k - 1], b = smp[k];
          if (a.y < y && b.y >= y){ var f = (y - a.y) / (b.y - a.y); return { t: a.t + f * (b.t - a.t), x: a.x + f * (b.x - a.x), hd: b.hd }; }
        }
        return null;
      }
      var miss = 0, around = 0, g1 = null, items = [];
      GATES.forEach(function(gt){ items.push({ kind: "gate", o: gt }); });
      HURDLES.forEach(function(hd){ items.push({ kind: "hurdle", o: hd }); });
      items.sort(function(a, b){ return a.o.y - b.o.y; });
      var marks = [];
      items.forEach(function(it){
        var c = cross(it.o.y), o = it.o;
        if (!c){ if (it.kind === "gate"){ miss++; marks.push(o.n + " 沒到"); } return; }
        var hx = halfX(c.hd, W, L), lo = c.x - hx, hi = c.x + hx;
        if (it.kind === "gate"){
          var ok = lo >= o.x0 - 20 - 0.5 && hi <= o.x1 + 20 + 0.5;
          if (!ok){ miss++; warns.push(o.n + "：車身在 " + fmt(lo, 0) + "～" + fmt(hi, 0) + " mm，超出膠帶外緣（" + (o.x0 - 20) + "～" + (o.x1 + 20) + "），算錯過，−15。"); }
          if (o.n === "G1") g1 = { t: c.t, ok: ok };
          events.push({ t: c.t, d: 0, label: o.n + (ok ? "✓" : "✗") });
          marks.push(o.n + (ok ? "✓" : "✗"));
        } else {
          var over = r.overRule === "any" ? hi > o.x0 && lo < o.x1 : lo >= o.x0 - 0.5 && hi <= o.x1 + 0.5;
          var clear = hi <= o.x0 - 20 + 0.5 || lo >= o.x1 + 20 - 0.5;
          if (!over){ around++; if (!clear) warns.push(o.n + "：車身 " + fmt(lo, 0) + "～" + fmt(hi, 0) + " mm 只有一部分在跨欄範圍（" + o.x0 + "～" + o.x1 + "），會撞到立柱，且不算越過。"); }
          events.push({ t: c.t, d: 0, label: o.n + (over ? "越過" : "繞過") });
          marks.push(o.n + (over ? "越過" : "繞過"));
        }
      });
      var fin = null;
      for (var k = 1; k < smp.length; k++){
        var a = smp[k - 1], b = smp[k], ra = a.y - halfY(a.hd, W, L), rb = b.y - halfY(b.hd, W, L);
        if (ra < FINISH && rb >= FINISH){ fin = a.t + (FINISH - ra) / (rb - ra) * (b.t - a.t); break; }
      }
      if (smp.length && smp[0].y - halfY(smp[0].hd, W, L) >= FINISH) fin = 0;
      var bonus = !!(g1 && g1.ok && g1.t <= AUTO);
      var T = fin == null ? null : r.round === "ceil" ? Math.ceil(fin - 1e-9) : r.round === "round" ? Math.round(fin) : fin;
      var done = fin != null && fin <= END;
      var raw = done ? clamp(100 - T - 15 * miss - 10 * around + (bonus ? 10 : 0), 0, 100) : 0;
      if (bonus) events.push({ t: g1.t, d: 10, label: "+10" });
      if (done) events.push({ t: fin, d: raw - (bonus ? 10 : 0), label: "終點" });
      else if (bonus) events.push({ t: Math.min(END, sim.tEnd), d: -10, label: "" });
      lines.push(["路徑長度", fmt(sim.dist / 1000, 2) + " m"]);
      lines.push(["完成時間", fin == null ? "沒有完全越過終點線" : fmt(fin, 2) + " 秒 → 計 " + fmt(T, 2) + " 秒"]);
      lines.push(["閘門／跨欄", marks.join("、")]);
      if (bonus) lines.push(["自主通過 G1", "+10"]);
      if (miss) lines.push(["錯過閘門 × " + miss, "−" + 15 * miss]);
      if (around) lines.push(["沒有越過跨欄 × " + around, "−" + 10 * around]);
      if (done){ var need = (bonus ? 10 : 0) - 10 * around - 15 * miss; lines.push(["拿滿 100 分需要", need > 0 ? "計時 ≤ " + need + " 秒" : "這條路線拿不到滿分"]); }
      // 出界
      var out = null;
      for (var j = 0; j < smp.length; j++){
        var s = smp[j], hx = halfX(s.hd, W, L), hy = halfY(s.hd, W, L);
        if (s.x - hx < -0.5 || s.x + hx > 2000.5 || s.y + hy > 7900.5){ out = s; break; }
      }
      if (out) warns.push(fmt(out.t, 1) + " 秒時車身超出賽道（" + (out.y + halfY(out.hd, W, L) > 7900 ? "終點後只有 500 mm，要更早煞停" : "側邊膠帶") + "）。11/28 公告場地只有膠帶，出界怎麼判還沒說（" + Q(20) + "）。");
      if (fin == null) warns.push("最後一個路徑點要讓車尾越過終點線（y ≥ " + (FINISH + L / 2) + " mm）。");
      if (W > 600) warns.push("車寬超過閘門開口 600 mm。");
      return { raw: raw, events: events, lines: lines, warns: warns, doneT: done ? fin : null, kpi: fin == null ? "未完成" : fmt(fin, 2) + " 秒" };
    }
  };
  D.push(d);
})();

// ---------------------------------------------------------------- 舉重
(function(){
  var LOADS = [{ m: 1, x0: 725, x1: 1175, y0: 1500, y1: 2100 }, { m: 2, x0: 1375, x1: 2025, y0: 1500, y1: 2100 }, { m: 4, x0: 2225, x1: 2875, y0: 1500, y1: 2100 }];
  var PEDS = [{ t: 20, x0: 1000, x1: 1400, y0: 3100, y1: 3500 }, { t: 40, x0: 1600, x1: 2000, y0: 3100, y1: 3500 }, { t: 60, x0: 2200, x1: 2600, y0: 3100, y1: 3500 }];
  var VAL = { 1: { 20: 5, 40: 10, 60: 15 }, 2: { 20: 10, 40: 20, 60: 30 }, 4: { 20: 20, 40: 40, 60: 60 } };
  function wp(x, y, acts){ return { x: x, y: y, acts: acts || [] }; }
  var d = {
    id: "lift", name: "舉重", en: "Lift", cap: 120,
    view: { vb: [-100, -100, 3800, 3800], fs: 90, V: function(x, y){ return [x, 3600 - y]; }, I: function(X, Y){ return [X, 3600 - Y]; } },
    bounds: { x0: 0, y0: 0, x1: 3600, y1: 3600 }, start: { x0: 1600, y0: 100, x1: 2000, y1: 500 },
    obstacles: PEDS.map(function(p){ return { x0: p.x0, y0: p.y0, x1: p.x1, y1: p.y1, name: p.t + " cm 置物台" }; }),
    fields: BASE.concat([
      { t: "legend", l: "機構" },
      { k: "reach", l: "夾爪伸出車身外多遠", h: "車身外緣到區域的距離超過這個就搆不到", t: "num", d: 250, u: "mm", min: 0 },
      { k: "grab", l: "夾取一個重物", t: "num", d: 1.5, u: "秒", step: 0.1 },
      { k: "lift", l: "升降速度", h: "抬到台面高度的時間另外算", t: "num", d: 0.3, u: "m/s", step: 0.05, min: 0.01 },
      { k: "place", l: "放下並鬆開", t: "num", d: 1.0, u: "秒", step: 0.1 },
      { k: "payload", l: "一次最多搬", t: "num", d: 4, u: "kg", step: 0.5 }
    ]).concat(PEN),
    defaults: { v: 1.0, a: 1.5, t90: 0.8 },
    acts: {
      grab: { name: "夾取重物", short: "夾", color: "#1f4e8c", f: [{ k: "n", l: "個數", h: "種類由最近的裝載區決定", t: "num", d: 1, min: 1, step: 1 }],
        dur: function(a, w, r){ return (a.n || 1) * r.grab; } },
      place: { name: "放上置物台", short: "放", color: "#8a1c1c", f: [{ k: "n", l: "個數", h: "0 = 手上全部；高度由最近的置物台決定", t: "num", d: 0, min: 0, step: 1 }],
        dur: function(a, w, r){ var p = nearest(PEDS, w.x, w.y); return p.t / 100 / Math.max(r.lift, 0.01) + r.place; } },
      wait: WAIT
    },
    refs: [R("12.2"), R("13-1"), Q(8, "4 kg 寶特瓶"), Q(16, "跨台"), Q(43, "自主 1.5 倍"), Q(44, "堆疊穩定")],
    hint: "在裝載區前加「夾取」，在置物台前加「放上」。種類和高度依最近的區域自動判定。",
    notes: [
      "裝載區分三區：1 kg（x 725–1175）、2 kg（1375–2025）、4 kg（2225–2875），y 1500–2100。",
      "置物台三個各 400 × 400，高 200／400／600 mm，中心 x = 1200／1800／2400，貼近遠端邊界。",
      "放置完成的時間 ≤ 30 秒才算自主階段（×1.5）。自主放一個 4 kg 到 60 cm 就有 90 分。",
      "11/28 版改成 2 公升寶特瓶裝水或沙，4 kg 怎麼做還沒說明（" + Q(8) + "）。"
    ],
    drawField: function(g){
      var h = g.rect(0, 0, 3600, 3600, FLOOR);
      h += g.rect(1600, 100, 2000, 500, ZONE_START) + g.text(1800, 300, "起點", 'fill="#2e7d32"', 0.9);
      LOADS.forEach(function(l){ h += g.rect(l.x0, l.y0, l.x1, l.y1, 'fill="rgba(31,78,140,.12)" stroke="#1f4e8c" stroke-width="10"') + g.text((l.x0 + l.x1) / 2, 1800, l.m + " kg", 'fill="#1f4e8c" font-weight="700"', 1.1); });
      h += g.text(1800, 1380, "裝載區", 'fill="#1f4e8c"', 0.8);
      PEDS.forEach(function(p){ var sh = p.t === 20 ? "#d9d4c4" : p.t === 40 ? "#bfb8a4" : "#a39b83"; h += g.rect(p.x0, p.y0, p.x1, p.y1, 'fill="' + sh + '" stroke="#555" stroke-width="10"') + g.text((p.x0 + p.x1) / 2, 3300, p.t + " cm", 'fill="#222" font-weight="700"', 1) + g.text((p.x0 + p.x1) / 2, 2980, "4kg " + VAL[4][p.t] + " 分", 'fill="#666"', 0.7); });
      return h;
    },
    presets: function(){
      return [
        { name: "A 4 kg → 60 cm，自主一趟", r: {}, wps: [wp(1800, 300), wp(2550, 1300, [{ k: "grab", n: 1 }]), wp(2400, 2800, [{ k: "place", n: 0 }, { k: "wait", mode: "teleop", s: 1 }]), wp(2550, 1300, [{ k: "grab", n: 1 }]), wp(2400, 2800, [{ k: "place", n: 0 }])] },
        { name: "B 自主兩趟", r: {}, wps: [wp(1800, 300), wp(2550, 1300, [{ k: "grab", n: 1 }]), wp(2400, 2800, [{ k: "place", n: 0 }]), wp(2550, 1300, [{ k: "grab", n: 1 }]), wp(2400, 2800, [{ k: "place", n: 0 }])] },
        { name: "C 2 kg 兩個一起搬", r: {}, wps: [wp(1800, 300), wp(1700, 1300, [{ k: "grab", n: 2 }]), wp(2400, 2800, [{ k: "place", n: 0 }]), wp(1700, 1300, [{ k: "grab", n: 2 }]), wp(2400, 2800, [{ k: "place", n: 0 }])] }
      ];
    },
    evaluate: function(sim, st){
      var r = st.r, warns = [], lines = [], events = [], held = [], used = { 1: 0, 2: 0, 4: 0 }, perTier = {}, raw = 0;
      sim.acts.forEach(function(a){
        if (a.t1 > END) return;
        var tag = "#" + a.wp + " ";
        if (a.k === "grab"){
          var z = nearest(LOADS, a.x, a.y), gap = gapTo(a.x, a.y, a.hd, r.W, r.L, z), n = a.a.n || 1;
          if (gap > r.reach) warns.push(tag + "離 " + z.m + " kg 裝載區還有 " + fmt(gap, 0) + " mm，夾爪只伸 " + r.reach + " mm。");
          var wt = held.reduce(function(s, m){ return s + m; }, 0) + n * z.m;
          if (wt > r.payload) warns.push(tag + "手上會有 " + wt + " kg，超過一次最多 " + r.payload + " kg。");
          for (var i = 0; i < n; i++) held.push(z.m);
          used[z.m] += n;
          events.push({ t: a.t1, d: 0, label: "夾" + n + "×" + z.m, wp: a.wp });
        } else if (a.k === "place"){
          var p = nearest(PEDS, a.x, a.y), gp = gapTo(a.x, a.y, a.hd, r.W, r.L, p);
          if (gp > r.reach) warns.push(tag + "離 " + p.t + " cm 置物台還有 " + fmt(gp, 0) + " mm，搆不到。");
          if (!held.length){ warns.push(tag + "手上沒有重物可以放。"); return; }
          var k = a.a.n > 0 ? Math.min(a.a.n, held.length) : held.length, auto = a.t1 <= AUTO, add = 0, desc = {};
          for (var j = 0; j < k; j++){ var m = held.shift(); add += VAL[m][p.t] * (auto ? 1.5 : 1); desc[m] = (desc[m] || 0) + 1; }
          perTier[p.t] = (perTier[p.t] || 0) + k;
          raw += add;
          var what = Object.keys(desc).map(function(m){ return desc[m] + " 個 " + m + " kg"; }).join("＋");
          lines.push([(auto ? "自主 " : "") + fmt(a.t1, 1) + " 秒 " + what + " → " + p.t + " cm", "+" + fmt(add)]);
          events.push({ t: a.t1, d: add, label: "+" + fmt(add), wp: a.wp });
        }
      });
      [1, 2, 4].forEach(function(m){ if (used[m] > 6) warns.push(m + " kg 用了 " + used[m] + " 個；規則只保證每種至少 6 個（12.2）。"); });
      for (var t in perTier) if (perTier[t] > 2) warns.push(t + " cm 台上有 " + perTier[t] + " 個重物，台面 400 × 400 大概要堆疊（" + Q(44) + "）。");
      if (held.length) lines.push(["結束時手上還有", held.length + " 個（不計分）"]);
      if (!lines.length) lines.push(["還沒有放置動作", "0"]);
      lines.push(["原始分數", fmt(raw)]);
      return { raw: raw, events: events, lines: lines, warns: warns };
    }
  };
  D.push(d);
})();

// ---------------------------------------------------------------- 循環
(function(){
  var POOL = { x0: 1000, y0: 1200, x1: 2600, y1: 1600 };
  var GOAL = { high: { x: 1190, y: 3495, v: 5, n: "高分門" }, low: { x: 2390, y: 3450, v: 2, n: "低分門" } };
  var GOALSEL = { k: "g", l: "射哪個門", t: "sel", d: "high", o: [["high", "高分門（5 分）"], ["low", "低分門（2 分）"]] };
  var ACC = { k: "acc", l: "命中率", h: "這個位置的命中率", t: "num", d: 60, u: "%", min: 0, max: 100 };
  function wp(x, y, acts){ return { x: x, y: y, acts: acts || [] }; }
  var d = {
    id: "cycle", name: "循環", en: "Cycle", cap: 140,
    view: { vb: [-100, -100, 3800, 3800], fs: 90, V: function(x, y){ return [x, 3600 - y]; }, I: function(X, Y){ return [X, 3600 - Y]; } },
    bounds: { x0: 0, y0: 0, x1: 3600, y1: 3600 }, start: { x0: 1600, y0: 100, x1: 2000, y1: 500 },
    obstacles: [{ x0: 990, y0: 1190, x1: 2610, y1: 1610, name: "球池邊框" }, { x0: 2180, y0: 3400, x1: 2600, y1: 3500, name: "低分門框" }],
    fields: BASE.concat([
      { t: "legend", l: "機構" },
      { k: "reach", l: "撿球機構伸出車身外多遠", t: "num", d: 150, u: "mm", min: 0 },
      { k: "pick", l: "撿一顆球", t: "num", d: 0.8, u: "秒", step: 0.1 },
      { k: "capN", l: "一次最多裝幾顆", h: "11/28 已取消三顆球的限制", t: "num", d: 5, min: 1, max: 25, step: 1 },
      { k: "aim", l: "每一輪發射前的瞄準", t: "num", d: 0.5, u: "秒", step: 0.1 },
      { k: "shot", l: "發射一顆", t: "num", d: 0.6, u: "秒", step: 0.1 }
    ]).concat(PEN),
    defaults: { v: 1.2, a: 1.5, t90: 0.6 },
    acts: {
      pick: { name: "撿球", short: "撿", color: "#1f4e8c", f: [{ k: "n", l: "顆數", t: "num", d: 5, min: 1, max: 25, step: 1 }],
        dur: function(a, w, r){ return (a.n || 1) * r.pick; } },
      shoot: { name: "發射", short: "射", color: "#8a1c1c", f: [{ k: "n", l: "顆數", t: "num", d: 5, min: 1, max: 25, step: 1 }, GOALSEL, ACC],
        dur: function(a, w, r){ return r.aim + (a.n || 1) * r.shot; } },
      loop: { name: "原地撿＋射（重複）", short: "循", color: "#6a3d9a", f: [{ k: "n", l: "每輪顆數", t: "num", d: 5, min: 1, max: 25, step: 1 }, { k: "rounds", l: "輪數", t: "num", d: 5, min: 1, max: 25, step: 1 }, GOALSEL, ACC],
        dur: function(a, w, r){ return (a.rounds || 1) * ((a.n || 1) * (r.pick + r.shot) + r.aim); } },
      wait: WAIT
    },
    refs: [R("12.3"), R("13-1"), Q(45, "不可再撿"), Q(46, "滿分靠自主"), Q(47, "送球過門")],
    hint: "在球池前「撿球」，到發射點「發射」；不想移動就用「原地撿＋射」。命中率可以依每個發射點的距離分別填。",
    notes: [
      "只有 25 顆球，射出去不管進不進都不能再撿（" + Q(45) + "）。只靠人員操作階段最多 125 分；要 140 分至少要在自主階段進 3 顆高分門（" + Q(46) + "）。",
      "高分門圓心高 1000 mm、開口 Ø300，在 x = 1190；低分門 400 × 400 在 x = 2390，後方邊界有 420 mm 缺口。",
      "球池 1600 × 400（x 1000–2600、y 1200–1600），邊框高 65 mm。車身壓到球池邊框會跳警告。",
      "發射完成時間 ≤ 30 秒的那幾顆才有 ×2。"
    ],
    drawField: function(g){
      var h = g.rect(0, 0, 3600, 3600, FLOOR);
      h += g.rect(1600, 100, 2000, 500, ZONE_START) + g.text(1800, 300, "起點", 'fill="#2e7d32"', 0.9);
      h += g.rect(990, 1190, 2610, 1610, 'fill="#e8e0c8" stroke="#8a7a50" stroke-width="20"');
      for (var i = 0; i < 25; i++) h += g.circ(1080 + (i % 13) * 112 + (i >= 13 ? 56 : 0), i < 13 ? 1330 : 1470, 32, 'fill="#e07b00" opacity=".75"');
      h += g.text(1800, 1100, "球池（25 顆）", 'fill="#8a7a50"', 0.8);
      h += g.rect(1040, 3485, 1340, 3505, 'fill="#8a1c1c"') + g.circ(1190, 3495, 40, 'fill="#8a1c1c"') + g.text(1190, 3330, "高分門 5 分（高 1 m）", 'fill="#8a1c1c" font-weight="700"', 0.8);
      h += g.rect(2180, 3400, 2600, 3500, 'fill="none" stroke="#1f4e8c" stroke-width="20"') + g.text(2390, 3290, "低分門 2 分", 'fill="#1f4e8c" font-weight="700"', 0.8);
      h += g.line(2180, 3600, 2600, 3600, 'stroke="#f3f1ea" stroke-width="30"') + g.text(2390, 3660, "邊界缺口", 'fill="#999"', 0.6);
      return h;
    },
    presets: function(){
      var b = [wp(1800, 300), wp(1800, 900, [{ k: "pick", n: 5 }]), wp(700, 900), wp(700, 1800), wp(1190, 2700, [{ k: "shoot", n: 5, g: "high", acc: 85 }])];
      for (var i = 0; i < 4; i++){
        b.push(wp(1190, 1900, [{ k: "pick", n: 5 }]));
        b.push(wp(1190, 2700, [{ k: "shoot", n: 5, g: "high", acc: 85 }]));
      }
      b[4].acts.push({ k: "wait", mode: "teleop", s: 1 });
      return [
        { name: "A 球池邊原地撿射", r: {}, wps: [wp(1800, 300), wp(1800, 900, [{ k: "loop", n: 5, rounds: 5, g: "high", acc: 60 }])] },
        { name: "B 開到高分門前射", r: {}, wps: b }
      ];
    },
    evaluate: function(sim, st){
      var r = st.r, warns = [], lines = [], events = [], held = 0, left = 25, raw = 0;
      var tally = { auto: { shots: 0, hits: 0, pts: 0 }, crew: { shots: 0, hits: 0, pts: 0 } };
      function pick(a, n, tag){
        var gap = gapTo(a.x, a.y, a.hd, r.W, r.L, POOL);
        if (gap > r.reach) warns.push(tag + "離球池還有 " + fmt(gap, 0) + " mm，撿不到（機構伸出 " + r.reach + " mm）。");
        var take = Math.min(n, left);
        if (take < n) warns.push(tag + "球池只剩 " + left + " 顆。");
        if (held + take > r.capN) warns.push(tag + "會裝 " + (held + take) + " 顆，超過一次最多 " + r.capN + " 顆。");
        held += take; left -= take;
      }
      function shoot(a, n, g, acc, t0, tag){
        var G = GOAL[g || "high"], dist = hyp(G.x - a.x, G.y - a.y) / 1000, fired = 0, add = 0;
        if (!held) { warns.push(tag + "手上沒有球。"); return 0; }
        n = Math.min(n, held);
        for (var i = 0; i < n; i++){
          var t = t0 + r.aim + (i + 1) * r.shot;
          if (t > END) break;
          var ph = t <= AUTO ? "auto" : "crew", v = (acc / 100) * G.v * (ph === "auto" ? 2 : 1);
          raw += v; add += v; fired++; held--;
          tally[ph].shots++; tally[ph].hits += acc / 100; tally[ph].pts += v;
          events.push({ t: t, d: v, label: "", wp: a.wp });
        }
        if (fired) events[events.length - 1].label = "+" + fmt(add);
        lines.push([fmt(t0, 1) + " 秒 #" + a.wp + " 射 " + fired + " 顆" + G.n + "（距 " + fmt(dist, 1) + " m、" + acc + "%）", "+" + fmt(add)]);
        return fired;
      }
      sim.acts.forEach(function(a){
        if (a.t0 > END) return;
        var tag = "#" + a.wp + " ", p = a.a;
        if (a.k === "pick") pick(a, p.n || 1, tag);
        else if (a.k === "shoot") shoot(a, p.n || 1, p.g, p.acc == null ? 60 : p.acc, a.t0, tag);
        else if (a.k === "loop"){
          var t0 = a.t0;
          for (var k = 0; k < (p.rounds || 1); k++){
            if (!left && !held) break;
            pick(a, p.n || 1, tag);
            var tShoot = t0 + (p.n || 1) * r.pick;
            shoot(a, p.n || 1, p.g, p.acc == null ? 60 : p.acc, tShoot, tag);
            t0 += (p.n || 1) * (r.pick + r.shot) + r.aim;
          }
        }
      });
      if (held) warns.push("結束時手上還有 " + held + " 顆球沒射。");
      lines.push(["自主階段", tally.auto.shots + " 顆 → 期望進 " + fmt(tally.auto.hits, 1) + " 顆（×2）"]);
      lines.push(["人員操作階段", tally.crew.shots + " 顆 → 期望進 " + fmt(tally.crew.hits, 1) + " 顆"]);
      lines.push(["球池剩下", left + " / 25"]);
      lines.push(["期望分數", fmt(raw)]);
      return { raw: raw, events: events, lines: lines, warns: warns };
    }
  };
  D.push(d);
})();

// ---------------------------------------------------------------- 射手
(function(){
  var LOADA = { x0: -1800, y0: 1100, x1: -900, y1: 1800 }, TGT = { x: 0, y: -1400 }, LINE = 1100;
  var RINGS = [[20, 50], [16, 110], [12, 180], [8, 240], [4, 300]];
  function wp(x, y, acts){ return { x: x, y: y, acts: acts || [] }; }
  function EV(r){ var s = r.p20 + r.p16 + r.p12 + r.p8 + r.p4; return { e: (20 * r.p20 + 16 * r.p16 + 12 * r.p12 + 8 * r.p8 + 4 * r.p4) / 100, sum: s }; }
  var N = function(l, dv){ return [{ k: "n", l: l, t: "num", d: dv, min: 1, max: 9, step: 1 }]; };
  var d = {
    id: "mark", name: "射手", en: "Marksman", cap: 160,
    view: { vb: [-100, -100, 3800, 3800], fs: 90, V: function(x, y){ return [x + 1800, y + 1800]; }, I: function(X, Y){ return [X - 1800, Y - 1800]; } },
    bounds: { x0: -1800, y0: -1800, x1: 1800, y1: 1800 }, start: { x0: -900, y0: 1100, x1: 1800, y1: 1800 },
    obstacles: [],
    fields: BASE.concat([
      { t: "legend", l: "準度（每發落在各環的機率）" },
      { k: "p20", l: "20 分環（Ø100）", t: "num", d: 10, u: "%", min: 0, max: 100 },
      { k: "p16", l: "16 分環（Ø220）", t: "num", d: 25, u: "%", min: 0, max: 100 },
      { k: "p12", l: "12 分環（Ø360）", t: "num", d: 30, u: "%", min: 0, max: 100 },
      { k: "p8", l: "8 分環（Ø480）", t: "num", d: 20, u: "%", min: 0, max: 100 },
      { k: "p4", l: "4 分環（Ø600）", t: "num", d: 10, u: "%", min: 0, max: 100 },
      { t: "legend", l: "機構與沙包" },
      { k: "pre", l: "開賽預載 1 個沙包", t: "chk", d: true },
      { k: "bags", l: "可用的沙包總數", h: "預載算不算在 8 個裡（" + Q(51) + "）", t: "sel", d: "8", o: [["8", "8 個（含預載）"], ["9", "9 個（8 個＋預載）"]] },
      { k: "aim", l: "瞄準＋發射一發", h: "含從零能量蓄能（12.4 不准預先拉緊）", t: "num", d: 3, u: "秒", step: 0.1 },
      { k: "hand", l: "裝填手遞交一個", t: "num", d: 3, u: "秒", step: 0.1 },
      { k: "pickBag", l: "機器人自己撿一個", t: "num", d: 2.5, u: "秒", step: 0.1 },
      { k: "reach", l: "收取機構伸出車身外多遠", t: "num", d: 150, u: "mm", min: 0 }
    ]).concat(PEN),
    defaults: { v: 1.0, a: 1.5, t90: 0.8 },
    acts: {
      fire: { name: "瞄準發射", short: "射", color: "#8a1c1c", f: N("發數", 1), dur: function(a, w, r){ return (a.n || 1) * r.aim; } },
      handoff: { name: "裝填手遞交", short: "遞", color: "#1f4e8c", f: N("個數", 1), dur: function(a, w, r){ return (a.n || 1) * r.hand; } },
      handfire: { name: "遞交＋發射（重複）", short: "遞射", color: "#6a3d9a", f: N("次數", 7), dur: function(a, w, r){ return (a.n || 1) * (r.hand + r.aim); } },
      collect: { name: "自己到裝填區撿", short: "撿", color: "#1f4e8c", f: N("個數", 1), dur: function(a, w, r){ return (a.n || 1) * r.pickBag; } },
      wait: WAIT
    },
    refs: [R("12.4"), R("13-1"), Q(48, "壓線判定"), Q(50, "裝填手"), Q(51, "預載")],
    hint: "發射時整台車要在禁止跨越線（紅虛線）後方。停在裝填區旁邊，裝填手就能直接遞。",
    notes: [
      "靶心距禁止跨越線 2.5 m；各環 Ø100／220／360／480／600，分數 20／16／12／8／4（工程圖）。",
      "10 × 10 cm 方沙包「超過一半在環內」才算該環（" + Q(48) + "）。",
      "裝填區（x −1800～−900）在起點區（−900～1800）左邊，兩區相鄰；停在交界附近，裝填手不用走就能遞（" + Q(50) + "）。",
      "8 個沙包全中 20 分環剛好 160 分；自主階段每發 ×2。"
    ],
    drawField: function(g){
      var h = g.rect(-1800, -1800, 1800, 1800, FLOOR);
      var shade = ["#8a1c1c", "#c0392b", "#e67e22", "#f1c40f", "#f7e9a8"];
      for (var i = RINGS.length - 1; i >= 0; i--) h += g.circ(TGT.x, TGT.y, RINGS[i][1], 'fill="' + shade[i] + '" stroke="#555" stroke-width="4"');
      h += g.text(TGT.x, TGT.y - 380, "靶（20／16／12／8／4）", 'fill="#555"', 0.8);
      h += g.line(-1800, LINE, 1800, LINE, 'stroke="#c62828" stroke-width="20" stroke-dasharray="60 40"') + g.text(0, LINE - 90, "禁止跨越線（距靶心 2.5 m）", 'fill="#c62828"', 0.8);
      h += g.rect(-1800, 1100, -900, 1800, 'fill="rgba(31,78,140,.12)" stroke="#1f4e8c" stroke-width="12"') + g.text(-1350, 1450, "裝填區", 'fill="#1f4e8c" font-weight="700"', 0.9);
      h += g.rect(-900, 1100, 1800, 1800, ZONE_START) + g.text(450, 1650, "起點區", 'fill="#2e7d32"', 0.9);
      return h;
    },
    presets: function(){
      return [
        { name: "A 停在裝填區旁、裝填手遞", r: {}, wps: [wp(-650, 1450, [{ k: "fire", n: 1 }, { k: "wait", mode: "teleop", s: 1 }, { k: "handfire", n: 7 }])] },
        { name: "B 自主也去撿沙包", r: {}, wps: [wp(-650, 1450, [{ k: "fire", n: 1 }, { k: "collect", n: 1 }, { k: "fire", n: 1 }, { k: "collect", n: 1 }, { k: "fire", n: 1 }, { k: "wait", mode: "teleop", s: 1 }, { k: "handfire", n: 5 }])] }
      ];
    },
    evaluate: function(sim, st){
      var r = st.r, warns = [], lines = [], events = [], E = EV(r), bags = r.pre ? 1 : 0, supply = +r.bags - (r.pre ? 1 : 0), raw = 0, n = { auto: 0, crew: 0 };
      if (E.sum > 100) warns.push("各環機率加起來 " + E.sum + "%，超過 100%。");
      function fire(a, t, tag){
        if (bags <= 0){ warns.push(tag + "沒有沙包可以射。"); return; }
        if (t > END) return;
        var hy = halfY(a.hd, r.W, r.L);
        if (a.y - hy < LINE - 0.5) warns.push(tag + "發射時車身越過禁止跨越線 " + fmt(LINE - (a.y - hy), 0) + " mm。");
        bags--;
        var ph = t <= AUTO ? "auto" : "crew", v = E.e * (ph === "auto" ? 2 : 1);
        raw += v; n[ph]++;
        events.push({ t: t, d: v, label: "+" + fmt(v), wp: a.wp });
      }
      function get(a, k, tag){
        var gap = gapTo(a.x, a.y, a.hd, r.W, r.L, LOADA);
        if (gap > r.reach + (k === "handoff" ? 300 : 0)) warns.push(tag + "離裝填區 " + fmt(gap, 0) + " mm，" + (k === "handoff" ? "裝填手不能離開裝填區，遞不到" : "撿不到") + "。");
        if (supply <= 0){ warns.push(tag + "沙包用完了。"); return false; }
        supply--; bags++; return true;
      }
      sim.acts.forEach(function(a){
        var tag = "#" + a.wp + " ", p = a.a, c = p.n || 1, t = a.t0;
        if (a.k === "fire"){ for (var i = 0; i < c; i++){ t += r.aim; fire(a, t, tag); } }
        else if (a.k === "handoff" || a.k === "collect"){ for (var j = 0; j < c; j++) get(a, a.k, tag); }
        else if (a.k === "handfire"){ for (var k = 0; k < c; k++){ t += r.hand; if (!get(a, "handoff", tag)) break; t += r.aim; fire(a, t, tag); } }
      });
      sim.samples = sim.samples || sample(sim, 0.05);
      for (var s = 0; s < sim.samples.length; s++){ var q = sim.samples[s]; if (q.y - halfY(q.hd, r.W, r.L) < LINE - 0.5){ warns.push(fmt(q.t, 1) + " 秒時車身越過禁止跨越線。"); break; } }
      var dist = sim.acts.length ? hyp(sim.acts[0].x - TGT.x, sim.acts[0].y - TGT.y) / 1000 : 0;
      lines.push(["每發期望分", fmt(E.e, 2) + " 分（命中靶 " + fmt(E.sum, 0) + "%）"]);
      if (dist) lines.push(["發射點到靶心", fmt(dist, 2) + " m"]);
      lines.push(["自主階段", n.auto + " 發（×2）"], ["人員操作階段", n.crew + " 發"]);
      lines.push(["沒用到的沙包", (supply + bags) + " 個"]);
      lines.push(["期望分數", fmt(raw)]);
      return { raw: raw, events: events, lines: lines, warns: warns };
    }
  };
  D.push(d);
})();

// ---------------------------------------------------------------- 攀登（牆面立面圖）
(function(){
  // CAD 量測：[頂面高度, x0, x1]
  var RUNGS = [[337.5, -200, 200], [587.5, -200, 200], [717.5, 1300, 1700], [837.5, -200, 200], [967.5, -1650, -1250], [967.5, 1300, 1700], [1087.5, -200, 200], [1217.5, -1650, -1250], [1337.5, -200, 200], [1417.5, 820, 1700], [1427.5, 320, 720], [1527.5, -695, -295], [1587.5, -200, 200], [1667.5, -1650, -770], [1677.5, 320, 720], [1777.5, -695, -295], [1837.5, -200, 200], [1927.5, 320, 720], [2027.5, -695, -295], [2087.5, -200, 200], [2137.5, 1275, 1675], [2177.5, 320, 1200], [2277.5, -1175, -295], [2317.5, -1650, -1250], [2337.5, -200, 200], [2387.5, 1275, 1675], [2567.5, -1650, -1250], [2587.5, -200, 200], [2587.5, 1275, 1675]];
  var PLATS = [[130, 300, 700], [230, -650, -250], [230, 800, 1200], [330, 1300, 1700], [430, -1150, -750], [630, -1650, -1250], [910, 820, 1220], [1040, 320, 720], [1060, -1195, -795], [1290, -695, -295], [1670, 775, 1175], [1780, -1150, -750], [1800, 1275, 1675], [1980, -1650, -1250]];
  var HOLDS = RUNGS.map(function(h){ return { kind: "rung", top: h[0], x0: h[1], x1: h[2] }; }).concat(PLATS.map(function(h){ return { kind: "plat", top: h[0], x0: h[1], x1: h[2] }; }));
  HOLDS.forEach(function(h, i){ h.i = i; });
  var BANDS = ["沒到 0.5 m", "帶 1（0.5 m）", "帶 2（1.0 m）", "帶 3（1.5 m）", "頂峰（2.0 m）"], PTS = [0, 30, 60, 90, 120];
  function bandOf(low){ return low >= 2000 ? 4 : low >= 1500 ? 3 : low >= 1000 ? 2 : low >= 500 ? 1 : 0; }
  function low(w, r){ var h = HOLDS[w.h]; if (!h) return 0; return h.kind === "rung" ? h.top - r.hang - r.mat : (r.platOK ? h.top + (w.raise || 0) - r.mat : 0); }
  function snap(x, y){
    var best = null, bd = Infinity;
    HOLDS.forEach(function(h){ var cx = clamp(x, h.x0, h.x1), dd = hyp(cx - x, (h.top - y) * 1.3); if (dd < bd){ bd = dd; best = h; } });
    if (y < 120 || (best && bd > 400 && y < best.top - 300)) return null;
    return best;
  }
  function H(h, x){ return { x: clamp(x, h.x0 + 20, h.x1 - 20), y: h.top, h: h.i, acts: [] }; }
  function byTop(t, x){ return HOLDS.filter(function(h){ return h.top === t && x >= h.x0 && x <= h.x1; })[0]; }
  var d = {
    id: "asc", name: "攀登", en: "Ascent", cap: 180, elevation: true,
    view: { vb: [-100, -200, 4000, 3000], fs: 85, V: function(x, y){ return [x + 1900, 2600 - y]; }, I: function(X, Y){ return [X - 1900, 2600 - Y]; } },
    bounds: { x0: -1900, y0: 0, x1: 1900, y1: 2600 }, start: { x0: -1700, y0: 0, x1: 1700, y1: 0 }, obstacles: [],
    fields: [
      { t: "legend", l: "機器人" },
      { k: "W", l: "車寬", t: "num", d: 400, u: "mm" },
      { k: "Hb", l: "車高（畫圖用）", t: "num", d: 500, u: "mm" },
      { k: "v", l: "地面最高速度", t: "num", d: 1.0, u: "m/s", step: 0.1, min: 0.1 },
      { k: "a", l: "加減速度", t: "num", d: 1.5, u: "m/s²", step: 0.1, min: 0.1 },
      { k: "dWall", l: "起點區到牆", t: "num", d: 0.6, u: "m", step: 0.1 },
      { k: "reach", l: "站在地上時夾爪最高能勾到", t: "num", d: 650, u: "mm" },
      { k: "attach", l: "對位並勾上第一個握點", t: "num", d: 3, u: "秒", step: 0.1 },
      { k: "hang", l: "掛著時，橫桿頂面到機器人最低點", t: "num", d: 450, u: "mm" },
      { k: "regrip", l: "每換一個握點的固定時間", t: "num", d: 1, u: "秒", step: 0.1 },
      { k: "rung", l: "每往上（或往下）250 mm", t: "num", d: 3, u: "秒", step: 0.1 },
      { k: "side", l: "每橫移 1 m", t: "num", d: 6, u: "秒", step: 0.1 },
      { k: "span", l: "一次最遠能換到多遠的握點", t: "num", d: 500, u: "mm" },
      { k: "react", l: "自主結束到手動接手", t: "num", d: 0.5, u: "秒", step: 0.1 },
      { t: "legend", l: "規則假設" },
      { k: "platOK", l: "站在平台上算「由牆壁支撐」", h: Q(40), t: "chk", d: true },
      { k: "mat", l: "緩衝墊厚度（高度從墊子量）", h: Q(40), t: "num", d: 0, u: "mm" }
    ].concat(PEN),
    defaults: {},
    acts: { wait: WAIT },
    refs: [R("12.5"), R("13-1"), Q(18, "握點配置"), Q(39, "掉落重爬"), Q(40, "平台與緩衝墊"), Q(42, "穩定維持")],
    hint: "牆面正視圖：深色細條是橫桿、淺色寬條是平台（數字是頂面高度）。點一下加握點，會自動吸附；第 0 點是地面起點。",
    notes: [
      "高度帶以機器人最低點計：掛在橫桿上 = 橫桿頂面 − 吊掛長度；站在平台上 = 平台頂面＋抬高量。",
      "1980 mm 平台正上方 337.5 mm 有橫桿：站上平台再抬高 20 mm，最低點就到 2000 mm（頂峰）。平台算不算「由牆壁支撐」規則沒寫（" + Q(40) + "）。",
      "高度帶在 30 秒內首次達到才 ×1.5（" + Q(39) + "）。蜂鳴器響時停在哪裡就算哪一帶，所以停在較低但自主內達成的帶，可能比爬更高還多分。",
      "牆面寬 3800、高 2600；中央梯子 10 根橫桿，間距 250 mm。"
    ],
    drawField: function(g){
      var h = g.rect(-1900, 0, 1900, 2600, 'fill="#f6f3ea" stroke="#777" stroke-width="16"');
      h += g.rect(-1900, -160, 1900, 0, 'fill="#e2ddd0"') + g.text(0, -90, "地面", 'fill="#888"', 0.7);
      [[500, "帶 1　0.5 m"], [1000, "帶 2　1.0 m"], [1500, "帶 3　1.5 m"], [2000, "頂峰　2.0 m"]].forEach(function(b){ h += g.line(-1900, b[0], 1900, b[0], 'stroke="#2e7d32" stroke-width="6" stroke-dasharray="30 30" opacity=".6"') + '<text x="' + (d.view.V(1880, 0)[0]) + '" y="' + (d.view.V(0, b[0])[1] - 18) + '" font-size="' + 0.65 * g.fs + '" text-anchor="end" fill="#2e7d32">' + b[1] + "</text>"; });
      HOLDS.forEach(function(o){
        if (o.kind === "plat") h += g.rect(o.x0, o.top - 90, o.x1, o.top, 'class="hold" data-h="' + o.i + '" fill="#b9b09a" stroke="#6b6350" stroke-width="6"') + g.text((o.x0 + o.x1) / 2, o.top - 45, String(o.top), 'fill="#6b6350" pointer-events="none"', 0.55);
        else h += g.rect(o.x0, o.top - 50, o.x1, o.top, 'class="hold" data-h="' + o.i + '" fill="#555"');
      });
      return h;
    },
    presets: function(){
      var a = [{ x: 0, y: 0, acts: [] }];
      for (var k = 1; k < 10; k++) a.push(H(byTop(337.5 + 250 * k, 0), 0));
      var b = [{ x: -1450, y: 0, acts: [] }, H(byTop(630, -1450), -1450), H(byTop(967.5, -1450), -1450), H(byTop(1217.5, -1450), -1450), H(byTop(1667.5, -1450), -1450), H(byTop(1980, -1450), -1450)];
      b[b.length - 1].raise = 20;
      var c = a.slice(0, 8).map(clone);
      return [{ name: "A 中央梯子爬到頂", r: {}, wps: a }, { name: "B 左側平台 1980 捷徑", r: {}, wps: b }, { name: "C 自主內停在帶 3", r: {}, wps: c }];
    },
    snap: snap, HOLDS: HOLDS,
    simulate: function(st){
      var r = st.r, w = st.wps, pieces = [], acts = [], arrive = [0], t = 0;
      function doActs(i){ (w[i].acts || []).forEach(function(a, ai){ var t0 = t; t += a.mode === "sec" ? (+a.s || 0) : Math.max(0, AUTO + r.react - t); var rec = { type: "wait", k: "wait", a: a, t0: t0, t1: t, wp: i, ai: ai, x: w[i].x, y: w[i].y, hd: 0 }; pieces.push(rec); acts.push(rec); }); }
      doActs(0);
      for (var i = 1; i < w.length; i++){
        var p = w[i - 1], q = w[i];
        if (i === 1){
          var td = profile(hyp(q.x - p.x, r.dWall * 1000) / 1000, r.v, r.a);
          pieces.push({ type: "drive", lin: true, t0: t, t1: t + td, a: [p.x, 0], b: [q.x, 0], label: "開到牆邊" }); t += td;
          pieces.push({ type: "act", lin: true, t0: t, t1: t + r.attach, a: [q.x, 0], b: [q.x, q.y], label: "勾上第一個握點", hold: true }); t += r.attach;
        } else {
          var tc = r.regrip + r.rung * Math.abs(q.y - p.y) / 250 + r.side * Math.abs(q.x - p.x) / 1000;
          pieces.push({ type: "act", lin: true, t0: t, t1: t + tc, a: [p.x, p.y], b: [q.x, q.y], label: "換握點", hold: true }); t += tc;
        }
        arrive[i] = t;
        doActs(i);
      }
      return { pieces: pieces, acts: acts, arrive: arrive, tEnd: t, dist: 0, start: { x: w[0].x, y: 0, hd: 0 } };
    },
    evaluate: function(sim, st){
      var r = st.r, w = st.wps, warns = [], lines = [], events = [], bandT = [0, null, null, null, null], cur = 0, curPts = 0, stops = [];
      if (w.length < 2) return { raw: 0, events: [], lines: [["還沒有握點", "0"]], warns: [] };
      var first = HOLDS[w[1].h];
      if (first && first.kind === "rung" && first.top > r.reach) warns.push("#1 橫桿頂面 " + first.top + " mm，站在地上只勾得到 " + r.reach + " mm。");
      if (first && first.kind === "plat" && first.top > r.reach) warns.push("#1 平台高 " + first.top + " mm，站在地上搆不到（" + r.reach + " mm）。");
      for (var i = 1; i < w.length; i++){
        var t = sim.arrive[i];
        if (i > 1){ var dd = hyp(w[i].x - w[i - 1].x, w[i].y - w[i - 1].y); if (dd > r.span) warns.push("#" + (i - 1) + " → #" + i + " 要跨 " + fmt(dd, 0) + " mm，超過一次最遠 " + r.span + " mm。"); }
        if (t > END) { warns.push("#" + i + " 到達時已超過 2:30，不計。"); break; }
        var lo = low(w[i], r), b = lo > 0 ? bandOf(lo) : 0;
        for (var k = 1; k <= b; k++) if (bandT[k] == null) bandT[k] = t;
        var pts = PTS[b] * (b > 0 && bandT[b] <= AUTO ? 1.5 : 1);
        stops.push({ i: i, low: lo, b: b, pts: pts, t: t });
        if (pts !== curPts){ events.push({ t: t, d: pts - curPts, label: b === 4 ? "頂峰" : "帶" + b, wp: i }); curPts = pts; }
        cur = b;
      }
      var raw = curPts, last = stops[stops.length - 1];
      if (last){
        var hd = HOLDS[w[last.i].h];
        lines.push(["最後停在", "#" + last.i + " " + (hd.kind === "rung" ? "橫桿 " : "平台 ") + hd.top + " mm"]);
        lines.push(["機器人最低點", fmt(last.low, 0) + " mm → " + BANDS[last.b]]);
      }
      for (var bb = 1; bb <= 4; bb++) lines.push([BANDS[bb] + " 首次達到", bandT[bb] == null ? "—" : fmt(bandT[bb], 1) + " 秒" + (bandT[bb] <= AUTO ? "（自主內 ×1.5）" : "")]);
      lines.push(["蜂鳴器響時的分數", fmt(raw)]);
      var best = stops.reduce(function(a, s){ return !a || s.pts > a.pts ? s : a; }, null);
      if (best && best.pts > raw) warns.push("停在 #" + best.i + "（" + BANDS[best.b] + "）有 " + fmt(best.pts) + " 分，比爬到最後的 " + fmt(raw) + " 分多。");
      if (last && last.b > 0 && bandT[last.b] > AUTO){
        var need = bandT[last.b] - AUTO;
        warns.push(BANDS[last.b] + " 在 " + fmt(bandT[last.b], 1) + " 秒才達到，差 " + fmt(need, 1) + " 秒就有 ×1.5。");
      }
      if (!r.platOK && w.some(function(x){ return HOLDS[x.h] && HOLDS[x.h].kind === "plat"; })) warns.push("目前設定站在平台上不算，平台握點的高度記為 0。");
      return { raw: raw, events: events, lines: lines, warns: warns };
    }
  };
  D.push(d);
})();

// ======================================================================
// 模擬
// ======================================================================
function simulate(Dd, st){
  if (Dd.simulate) return Dd.simulate(st);
  var r = st.r, w = st.wps, pieces = [], acts = [], arrive = [0], t = 0, hd = 0, dist = 0, diff = r.dt !== "holo";
  function doActs(i){
    (w[i].acts || []).forEach(function(a, ai){
      var A = Dd.acts[a.k]; if (!A) return;
      var t0 = t, dur = a.k === "wait" ? (a.mode === "sec" ? (+a.s || 0) : Math.max(0, AUTO + r.react - t)) : A.dur(a, w[i], r);
      t += Math.max(0, dur);
      var rec = { type: a.k === "wait" ? "wait" : "act", k: a.k, a: a, t0: t0, t1: t, wp: i, ai: ai, x: w[i].x, y: w[i].y, hd: hd, label: A.name };
      pieces.push(rec); acts.push(rec);
    });
  }
  doActs(0);
  var i = 1;
  while (i < w.length){
    var j = i;
    while (j < w.length - 1 && !(w[j].acts && w[j].acts.length)) j++;
    var pts = [[w[i - 1].x, w[i - 1].y]], cum = [0], hds = [], d = 0, turnV = 0;
    for (var k = i; k <= j; k++) pts.push([w[k].x, w[k].y]);
    for (k = 1; k < pts.length; k++){
      var L = hyp(pts[k][0] - pts[k - 1][0], pts[k][1] - pts[k - 1][1]); d += L; cum.push(d);
      hds.push(L > 1e-6 ? Math.atan2(pts[k][0] - pts[k - 1][0], pts[k][1] - pts[k - 1][1]) : (hds.length ? hds[hds.length - 1] : hd));
    }
    var turn0 = 0;
    if (diff && d > 0){
      turn0 = Math.abs(angDiff(hd, hds[0]));
      for (k = 1; k < hds.length; k++) turnV += Math.abs(angDiff(hds[k - 1], hds[k]));
    }
    var tT0 = turn0 / (Math.PI / 2) * r.t90, tTV = turnV / (Math.PI / 2) * r.t90, tp = profile(d / 1000, r.v, r.a), T = tT0 + tp + tTV;
    var pc = { type: "drive", t0: t, t1: t + T, pts: pts, cum: cum, hds: hds, d: d, tp: tp, tT0: tT0, hd0: hd, diff: diff, v: r.v, a: r.a, label: "移動" };
    if (T > 0) pieces.push(pc);
    for (k = i; k <= j; k++) arrive[k] = t + (k === j ? T : tT0 + timeAtS(pc, cum[k - i + 1]) * (T - tT0) / (tp || 1));
    t += T; dist += d;
    if (diff && d > 0) hd = hds[hds.length - 1];
    doActs(j);
    i = j + 1;
  }
  return { pieces: pieces, acts: acts, arrive: arrive, tEnd: t, dist: dist, start: { x: w[0].x, y: w[0].y, hd: 0 } };
}
function timeAtS(p, s){
  var lo = 0, hi = p.tp;
  for (var n = 0; n < 40; n++){ var m = (lo + hi) / 2; if (sAt(p.d / 1000, p.v, p.a, m) * 1000 < s) lo = m; else hi = m; }
  return hi;
}
function poseAt(sim, t){
  var P = sim.pieces, last = sim.start;
  for (var i = 0; i < P.length; i++){
    var p = P[i];
    if (t < p.t0) return last;
    if (t <= p.t1 || i === P.length - 1 && t <= p.t1) return piecePose(p, t);
    last = piecePose(p, p.t1);
  }
  return last;
}
function piecePose(p, t){
  if (p.lin){ var f = p.t1 > p.t0 ? clamp((t - p.t0) / (p.t1 - p.t0), 0, 1) : 1; return { x: p.a[0] + f * (p.b[0] - p.a[0]), y: p.a[1] + f * (p.b[1] - p.a[1]), hd: 0, hold: p.hold && (f > 0.5 || p.label !== "勾上第一個握點") }; }
  if (p.type !== "drive") return { x: p.x, y: p.y, hd: p.hd };
  var tau = t - p.t0;
  if (tau < p.tT0){ var f0 = tau / p.tT0; return { x: p.pts[0][0], y: p.pts[0][1], hd: p.hd0 + angDiff(p.hd0, p.hds[0]) * f0 }; }
  var Tm = p.t1 - p.t0 - p.tT0, u = Tm > 0 ? (tau - p.tT0) / Tm * p.tp : p.tp;
  var s = p.tp > 0 ? sAt(p.d / 1000, p.v, p.a, u) * 1000 : p.d;
  var k = 1; while (k < p.cum.length - 1 && p.cum[k] < s) k++;
  var L = p.cum[k] - p.cum[k - 1], g = L > 0 ? clamp((s - p.cum[k - 1]) / L, 0, 1) : 1;
  return { x: p.pts[k - 1][0] + g * (p.pts[k][0] - p.pts[k - 1][0]), y: p.pts[k - 1][1] + g * (p.pts[k][1] - p.pts[k - 1][1]), hd: p.diff ? p.hds[k - 1] : p.hd0 };
}
function sample(sim, dt){
  var out = [], T = Math.min(sim.tEnd, END);
  for (var t = 0; t <= T + 1e-9; t += dt){ var p = poseAt(sim, t); out.push({ t: t, x: p.x, y: p.y, hd: p.hd }); }
  var e = poseAt(sim, T); out.push({ t: T, x: e.x, y: e.y, hd: e.hd });
  return out;
}

// 完整分析：模擬＋計分＋碰撞檢查
function analyze(Dd, st){
  var sim = simulate(Dd, st);
  var ev = Dd.evaluate(sim, st);
  var r = st.r, warns = ev.warns.slice();
  if (!Dd.elevation){
    sim.samples = sim.samples || sample(sim, 0.05);
    var hitN = {}, b = Dd.bounds, outT = null;
    sim.samples.forEach(function(s){
      var c = corners(s.x, s.y, s.hd, r.W, r.L);
      Dd.obstacles.forEach(function(o){ if (!hitN[o.name] && hitBox(c, o)) hitN[o.name] = s.t; });
      if (outT == null && Dd.id !== "sprint" && c.some(function(p){ return p[0] < b.x0 - 0.5 || p[0] > b.x1 + 0.5 || p[1] < b.y0 - 0.5 || p[1] > b.y1 + 0.5; })) outT = s.t;
    });
    Object.keys(hitN).forEach(function(n){ warns.push(fmt(hitN[n], 1) + " 秒時車身壓到" + n + "。"); });
    if (outT != null) warns.push(fmt(outT, 1) + " 秒時車身超出場地邊界。");
  }
  if (sim.tEnd > END) warns.push("整個計畫要 " + fmt(sim.tEnd, 1) + " 秒，超過 2:30 的部分不計。");
  var events = ev.events.slice().sort(function(a, b){ return a.t - b.t; }).filter(function(e){ return e.t <= END + 1e-9; });
  // 累計分數（每個時間點最多到上限）
  var acc = 0, capT = null, autoPts = 0;
  events.forEach(function(e){ acc += e.d; e.cum = Math.min(acc, Dd.cap); if (capT == null && acc >= Dd.cap) capT = e.t; if (e.t <= AUTO) autoPts = Math.min(acc, Dd.cap); });
  var raw = ev.raw, fs = finalScore(raw, Dd.cap, r.minor || 0, !!r.voided);
  if (raw > Dd.cap) ev.lines.push(["超過上限 " + Dd.cap + "，不計", "−" + fmt(raw - Dd.cap)]);
  if (r.minor) ev.lines.push(["輕微罰則 × " + r.minor, "−" + 10 * r.minor]);
  var until = Math.min(END, capT != null ? capT : ev.doneT != null ? ev.doneT : Math.max(sim.tEnd, 0.001));
  var sum = { drive: 0, act: 0, wait: 0 };
  sim.pieces.forEach(function(p){ var a = Math.min(p.t1, until) - Math.min(p.t0, until); if (a > 0) sum[p.type] += a; });
  return { sim: sim, ev: ev, events: events, raw: raw, score: fs.score, alt: fs.alt, capT: capT, autoPts: autoPts, warns: warns, until: until, duty: sum, scoreAt: function(t){ var s = 0; events.forEach(function(e){ if (e.t <= t) s = e.cum; }); return s; } };
}

// ======================================================================
// 策略資料
// ======================================================================
function defaultsOf(Dd){ var o = {}; Dd.fields.forEach(function(f){ if (f.k) o[f.k] = f.d; }); for (var k in Dd.defaults) o[k] = Dd.defaults[k]; return o; }
function fixStrat(Dd, st){
  var def = defaultsOf(Dd);
  st.r = st.r || {};
  for (var k in def) if (!(k in st.r)) st.r[k] = def[k];
  st.wps = (st.wps || []).filter(function(w){ return w && isFinite(w.x) && isFinite(w.y); });
  if (!st.wps.length) st.wps.push({ x: (Dd.start.x0 + Dd.start.x1) / 2, y: (Dd.start.y0 + Dd.start.y1) / 2, acts: [] });
  st.wps.forEach(function(w){ w.acts = (w.acts || []).filter(function(a){ return Dd.acts[a.k]; }); });
  st.name = st.name || "未命名";
  return st;
}
function bucket(Dd){
  var b = S.disc[Dd.id];
  if (!b || !b.list || !b.list.length){ b = S.disc[Dd.id] = { cur: 0, list: Dd.presets().map(function(p){ return fixStrat(Dd, p); }) }; }
  b.list.forEach(function(s){ fixStrat(Dd, s); });
  b.cur = clamp(b.cur | 0, 0, b.list.length - 1);
  return b;
}
function curStrat(Dd){ var b = bucket(Dd); return b.list[b.cur]; }

// 分享連結：#項目/s=base64(JSON)
function encodeStrat(st){ return btoa(unescape(encodeURIComponent(JSON.stringify(st)))).replace(/\+/g, "-").replace(/\//g, "_").replace(/=+$/, ""); }
function decodeStrat(s){ s = s.replace(/-/g, "+").replace(/_/g, "/"); while (s.length % 4) s += "="; return JSON.parse(decodeURIComponent(escape(atob(s)))); }

// ======================================================================
// 介面
// ======================================================================
var tabs = document.getElementById("tabs"), main = document.getElementById("main");
var A = { d: null, sel: 0, t: 0, playing: false, undo: [], res: null };

D.forEach(function(Dd){ tabs.appendChild(el("button", { role: "tab", "aria-selected": "false", "data-tab": Dd.id }, Dd.name + '<span class="s" id="ts-' + Dd.id + '"></span>')); });
tabs.appendChild(el("button", { role: "tab", "aria-selected": "false", "data-tab": "total" }, '總分<span class="s" id="ts-total"></span>'));

function updateTabScores(){
  var sum = 0;
  D.forEach(function(Dd){ var r = analyze(Dd, curStrat(Dd)); sum += r.score; document.getElementById("ts-" + Dd.id).textContent = fmt(r.score, 0); });
  document.getElementById("ts-total").textContent = fmt(sum, 0);
}

function renderFields(host, obj, fields, onChange){
  fields.forEach(function(f){
    if (f.t === "legend"){ host.appendChild(el("div", { "class": "lg" }, f.l)); return; }
    var row = el("div", { "class": "f" }), id = "f-" + Math.random().toString(36).slice(2, 8);
    row.appendChild(el("label", { "for": id }, f.l + (f.h ? "<small>" + f.h + "</small>" : "")));
    var ctl = el("div", { "class": "ctl" }), inp;
    if (f.t === "sel"){
      inp = el("select", { id: id });
      f.o.forEach(function(o){ var op = el("option", { value: o[0] }, esc(o[1])); if (String(obj[f.k]) === String(o[0])) op.selected = true; inp.appendChild(op); });
      inp.addEventListener("change", function(){ obj[f.k] = inp.value; onChange(f.k); });
    } else if (f.t === "chk"){
      inp = el("input", { id: id, type: "checkbox" }); inp.checked = !!obj[f.k];
      inp.addEventListener("change", function(){ obj[f.k] = inp.checked; onChange(f.k); });
    } else {
      inp = el("input", { id: id, type: "number", inputmode: "decimal", step: f.step || "any" });
      if (f.min != null) inp.min = f.min; if (f.max != null) inp.max = f.max;
      inp.value = obj[f.k];
      inp.addEventListener("input", function(){ var v = parseFloat(inp.value); if (!isFinite(v)) return; if (f.min != null) v = Math.max(f.min, v); if (f.max != null) v = Math.min(f.max, v); obj[f.k] = v; onChange(f.k); });
    }
    ctl.appendChild(inp);
    if (f.u) ctl.appendChild(el("span", { "class": "u" }, f.u));
    row.appendChild(ctl);
    host.appendChild(row);
  });
}

// ---------------------------------------------------------------- 項目頁
var UI = {};
function buildDisc(Dd){
  A.d = Dd; A.sel = 0; A.t = 0; A.undo = []; stop();
  var b = bucket(Dd);
  main.innerHTML =
    '<div class="subtabs"><div class="stratbar" style="flex:1"><b style="font-size:13px;color:var(--mut)">策略</b><select id="stratSel" aria-label="選擇策略"></select>' +
    '<button class="b" data-cmd="dup">另存一份</button><button class="b" data-cmd="ren">改名</button><button class="b" data-cmd="share">分享連結</button><button class="b dng" data-cmd="del">刪除</button><button class="b" data-cmd="reset">恢復範例</button></div>' +
    '<span class="refs">' + Dd.refs.join("") + "</span></div>" +
    '<div class="plan"><div>' +
      '<div class="card"><div class="toolbar"><button class="b" data-cmd="undo" title="Ctrl+Z">↶ 復原</button><button class="b dng" data-cmd="delwp" title="Delete">刪除選取點</button>' +
      '<label><input type="checkbox" id="optSnap"> 對齊 50 mm</label><label><input type="checkbox" id="optOv"> 疊出其他策略</label><span class="sp"></span><span id="cursorXY"></span></div>' +
      '<div class="fieldbox"><svg id="fld" viewBox="' + Dd.view.vb.join(" ") + '" role="img" aria-label="' + Dd.name + '場地圖"><g id="gF"></g><g id="gO"></g><g id="gD"></g><g id="gR"></g></svg><div class="hint">' + Dd.hint + "</div></div>" +
      '<div class="player"><button class="b pri" id="play" aria-label="播放">▶ 播放</button><button class="b" id="rew" aria-label="回到開頭">⏮</button><select id="speed" aria-label="播放速度"><option value="0.5">0.5×</option><option value="1">1×</option><option value="2">2×</option><option value="4">4×</option></select>' +
      '<span class="time" id="clock">0:00.0</span><span id="phase"></span><span class="now">此刻 <b id="nowPts">0</b> 分</span></div>' +
      '<div id="tlHost"></div></div>' +
      '<div class="card"><h3>步驟與時間 <small>點一列選取該路徑點</small></h3><div style="overflow-x:auto"><table class="steps" id="steps"></table></div></div>' +
    '</div><div>' +
      '<div class="card" id="resCard"></div>' +
      '<div class="card" id="edCard"></div>' +
      '<div class="card"><details class="cfg" id="cfgBox"><summary>機器人與機構參數</summary><div id="cfg"></div></details></div>' +
      '<div class="card"><h3>策略比較 <small>點一列切換</small></h3><div id="cmp" style="overflow-x:auto"></div></div>' +
      '<div class="card"><details class="cfg"><summary>場地數據與規則重點</summary><ul class="notes">' + Dd.notes.map(function(n){ return "<li>" + n + "</li>"; }).join("") + "</ul></details></div>" +
    "</div></div>";
  UI = { svg: main.querySelector("#fld"), gF: main.querySelector("#gF"), gO: main.querySelector("#gO"), gD: main.querySelector("#gD"), gR: main.querySelector("#gR"), sel: main.querySelector("#stratSel") };
  UI.gF.innerHTML = Dd.drawField(painter(Dd));
  main.querySelector("#optSnap").checked = !!S.ui.snap;
  if (Dd.elevation) main.querySelector("#optSnap").parentNode.style.display = "none";
  main.querySelector("#optOv").checked = !!S.ui.overlay;
  main.querySelector("#speed").value = String(S.ui.speed || 1);
  main.querySelector("#optSnap").addEventListener("change", function(e){ S.ui.snap = e.target.checked; save(); });
  main.querySelector("#optOv").addEventListener("change", function(e){ S.ui.overlay = e.target.checked; save(); refresh(); });
  main.querySelector("#speed").addEventListener("change", function(e){ S.ui.speed = +e.target.value; save(); });
  main.querySelector("#play").addEventListener("click", togglePlay);
  main.querySelector("#rew").addEventListener("click", function(){ stop(); setT(0); });
  UI.sel.addEventListener("change", function(){ bucket(Dd).cur = +UI.sel.value; A.sel = 0; A.undo = []; save(); stop(); setT(0); refresh(true); });
  bindField(Dd);
  fillStratSel();
  buildCfg();
  refresh(true);
}
function fillStratSel(){
  var b = bucket(A.d);
  UI.sel.innerHTML = b.list.map(function(s, i){ return '<option value="' + i + '"' + (i === b.cur ? " selected" : "") + ">" + esc(s.name) + "</option>"; }).join("");
}
function buildCfg(){
  var host = main.querySelector("#cfg"); host.innerHTML = "";
  var st = curStrat(A.d);
  renderFields(host, st.r, A.d.fields, function(){ save(); refresh(); });
}
function pushUndo(){ A.undo.push(JSON.stringify(curStrat(A.d))); if (A.undo.length > 60) A.undo.shift(); }
function undo(){
  if (!A.undo.length){ toast("沒有可以復原的步驟"); return; }
  var b = bucket(A.d), prev = JSON.parse(A.undo.pop());
  b.list[b.cur] = fixStrat(A.d, prev); save();
  A.sel = Math.min(A.sel, prev.wps.length - 1); buildCfg(); refresh(true);
}

// ---------------------------------------------------------------- 場地互動
function svgPoint(e){
  var pt = UI.svg.createSVGPoint(); pt.x = e.clientX; pt.y = e.clientY;
  var p = pt.matrixTransform(UI.svg.getScreenCTM().inverse());
  return A.d.view.I(p.x, p.y);
}
function clampWp(Dd, i, x, y){
  if (S.ui.snap && !Dd.elevation){ x = Math.round(x / 50) * 50; y = Math.round(y / 50) * 50; }
  var z = i === 0 ? Dd.start : Dd.bounds;
  return [clamp(x, z.x0, z.x1), clamp(y, z.y0, z.y1)];
}
function bindField(Dd){
  var drag = null, raf = 0;
  UI.svg.addEventListener("pointerdown", function(e){
    if (e.button !== 0) return;
    var t = e.target, st = curStrat(Dd), p = svgPoint(e);
    if (t.closest && t.closest(".wp")){
      var i = +t.closest(".wp").dataset.i, wA = st.wps[i], wS = st.wps[A.sel];
      // 來回路線常有重疊的點：目前選取的點也在這裡時，優先拖它
      if (wS && A.sel !== i && hyp(wS.x - wA.x, wS.y - wA.y) < Dd.view.fs * 0.6) i = A.sel;
      A.sel = i; pushUndo(); drag = { i: i, moved: false };
    } else if (Dd.elevation){
      var h = t.classList && t.classList.contains("hold") ? Dd.HOLDS[+t.dataset.h] : Dd.snap(p[0], p[1]);
      if (!h){ return; }
      pushUndo();
      var nw = { x: clamp(p[0], h.x0 + 20, h.x1 - 20), y: h.top, h: h.i, acts: [] };
      st.wps.splice(A.sel + 1, 0, nw); A.sel = A.sel + 1; drag = { i: A.sel, moved: true };
    } else if (t.classList && t.classList.contains("leg")){
      var k = +t.dataset.i; pushUndo();
      var q = clampWp(Dd, k, p[0], p[1]);
      st.wps.splice(k, 0, { x: q[0], y: q[1], acts: [] }); A.sel = k; drag = { i: k, moved: true };
    } else {
      pushUndo();
      var q2 = clampWp(Dd, A.sel + 1, p[0], p[1]);
      st.wps.splice(A.sel + 1, 0, { x: q2[0], y: q2[1], acts: [] }); A.sel = A.sel + 1; drag = { i: A.sel, moved: true };
    }
    UI.svg.setPointerCapture(e.pointerId);
    e.preventDefault();
    save(); refresh(true);
  });
  UI.svg.addEventListener("pointermove", function(e){
    var p = svgPoint(e);
    var xy = main.querySelector("#cursorXY");
    if (xy) xy.textContent = Dd.elevation ? "x " + fmt(p[0], 0) + "、高 " + fmt(p[1], 0) + " mm" : "x " + fmt(p[0], 0) + "、y " + fmt(p[1], 0) + " mm";
    if (!drag) return;
    var st = curStrat(Dd), w = st.wps[drag.i];
    if (Dd.elevation){
      if (drag.i === 0){ w.x = clamp(p[0], Dd.start.x0, Dd.start.x1); }
      else { var h = Dd.snap(p[0], p[1]); if (h){ w.x = clamp(p[0], h.x0 + 20, h.x1 - 20); w.y = h.top; if (w.h !== h.i){ w.h = h.i; delete w.raise; } } }
    } else { var q = clampWp(Dd, drag.i, p[0], p[1]); w.x = q[0]; w.y = q[1]; }
    drag.moved = true;
    if (!raf) raf = requestAnimationFrame(function(){ raf = 0; refresh(false, true); });
  });
  function end(){ if (!drag) return; if (!drag.moved) A.undo.pop(); drag = null; save(); refresh(true); }
  UI.svg.addEventListener("pointerup", end);
  UI.svg.addEventListener("pointercancel", end);
}
function deleteWp(){
  var st = curStrat(A.d);
  if (A.sel === 0){ toast("起點不能刪除，可以拖曳移動"); return; }
  pushUndo(); st.wps.splice(A.sel, 1); A.sel = Math.min(A.sel, st.wps.length - 1); save(); refresh(true);
}

// ---------------------------------------------------------------- 繪製
function robotSvg(Dd, r, pose, cls){
  var g = painter(Dd);
  if (Dd.elevation){
    var W = r.W, top, bot;
    if (pose.hold){ top = pose.y; bot = pose.y - r.hang; } else { bot = pose.y; top = pose.y + r.Hb; }
    var h = g.rect(pose.x - W / 2, bot, pose.x + W / 2, top, 'class="' + cls + '" fill="rgba(31,78,140,.25)" stroke="#1f4e8c" stroke-width="10"');
    if (pose.hold) h += g.line(pose.x - W / 2 - 40, bot, pose.x + W / 2 + 40, bot, 'stroke="#e00" stroke-width="10"');
    return h;
  }
  var c = corners(pose.x, pose.y, pose.hd, r.W, r.L);
  var f = [pose.x + Math.sin(pose.hd) * r.L * 0.45, pose.y + Math.cos(pose.hd) * r.L * 0.45];
  return g.poly(c, 'class="' + cls + '" fill="rgba(31,78,140,.22)" stroke="#1f4e8c" stroke-width="12"') + g.line(pose.x, pose.y, f[0], f[1], 'stroke="#1f4e8c" stroke-width="16" stroke-linecap="round"');
}
function drawDyn(res){
  var Dd = A.d, st = curStrat(Dd), g = painter(Dd), fs = Dd.view.fs, w = st.wps, h = "";
  // 其他策略
  var o = "";
  if (S.ui.overlay){
    bucket(Dd).list.forEach(function(s, i){
      if (i === bucket(Dd).cur || s.wps.length < 2) return;
      o += g.poly(s.wps.map(function(p){ return [p.x, p.y]; }), 'fill="none" stroke="#999" stroke-width="' + fs * 0.18 + '" stroke-dasharray="' + fs * 0.4 + " " + fs * 0.3 + '" opacity=".7"', true);
    });
  }
  UI.gO.innerHTML = o;
  // 路徑
  for (var i = 1; i < w.length; i++){
    var a = w[i - 1], b = w[i];
    var p0 = Dd.elevation && i === 1 ? [a.x, 0] : [a.x, a.y];
    h += g.line(p0[0], p0[1], b.x, b.y, 'stroke="#1f4e8c" stroke-width="' + fs * 0.22 + '" stroke-linecap="round"');
    if (!Dd.elevation) h += g.line(a.x, a.y, b.x, b.y, 'class="leg" data-i="' + i + '" stroke="transparent" stroke-width="' + fs * 1.4 + '"');
  }
  // 選取點的車身外框
  if (!Dd.elevation && w[A.sel]){
    var hdSel = res.sim.pieces.length ? poseAt(res.sim, A.sel === 0 ? 0 : res.sim.arrive[A.sel] || 0).hd : 0;
    h += g.poly(corners(w[A.sel].x, w[A.sel].y, hdSel, st.r.W, st.r.L), 'fill="none" stroke="#e67e22" stroke-width="10" stroke-dasharray="40 25"');
  }
  // 路徑點
  w.forEach(function(p, i){
    var acts = p.acts || [], col = i === 0 ? "#2e7d32" : acts.length ? Dd.acts[acts[0].k].color : "#fff";
    var V = Dd.view.V(p.x, p.y), r0 = fs * 0.55;
    h += '<g class="wp" data-i="' + i + '"><circle cx="' + V[0] + '" cy="' + V[1] + '" r="' + r0 + '" fill="' + col + '" stroke="' + (i === A.sel ? "#e67e22" : "#1f4e8c") + '" stroke-width="' + (i === A.sel ? fs * 0.22 : fs * 0.1) + '"/>' +
      '<text x="' + V[0] + '" y="' + V[1] + '" font-size="' + fs * 0.6 + '" text-anchor="middle" dominant-baseline="central" fill="' + (i === 0 || acts.length ? "#fff" : "#1f4e8c") + '" font-weight="700" pointer-events="none">' + i + "</text>";
    if (acts.length) h += '<text x="' + (V[0] + r0 * 1.3) + '" y="' + (V[1] - r0 * 0.9) + '" font-size="' + fs * 0.6 + '" fill="#333" pointer-events="none" paint-order="stroke" stroke="#fff" stroke-width="' + fs * 0.15 + '">' + esc(acts.map(function(a){ var A2 = Dd.acts[a.k]; return A2.short + (a.n > 1 ? a.n : "") + (a.k === "loop" ? "×" + a.rounds : ""); }).join("·")) + "</text>";
    h += "</g>";
  });
  UI.gD.innerHTML = h;
  drawRobot();
}
function drawRobot(){
  if (!A.res) return;
  var pose = poseAt(A.res.sim, A.t);
  UI.gR.innerHTML = robotSvg(A.d, curStrat(A.d).r, pose, "bot");
}

// 時間軸
function timelineHtml(res){
  var pct = function(t){ return clamp(t, 0, END) / END * 100; };
  var h = '<div class="tl" id="tl"><div class="auto"></div>';
  res.sim.pieces.forEach(function(p){ if (p.t1 > p.t0) h += '<div class="seg ' + p.type + '" style="left:' + pct(p.t0) + "%;width:" + Math.max(0.15, pct(p.t1) - pct(p.t0)) + '%" title="' + esc((p.label || "") + " " + fmt(p.t0) + "–" + fmt(p.t1) + " 秒") + '"></div>'; });
  var last = -99;
  res.events.forEach(function(e){ if (!e.label || (!e.d && A.d.id !== "sprint")) return; var p = pct(e.t); if (p - last < 4.5) return; last = p; h += '<div class="ev" style="left:' + p + '%">' + esc(e.label) + "</div>"; });
  h += '<div class="cur" id="tlCur" style="left:' + pct(A.t) + '%"></div></div><div class="tlax">' + [[0, "0"], [30, "30 秒 自主結束"], [60, "60"], [90, "90"], [120, "120"], [150, "2:30"]].map(function(x){ return '<span style="left:' + pct(x[0]) + '%">' + x[1] + "</span>"; }).join("") + "</div>";
  h += '<div class="legend"><span><i style="background:var(--c-drive)"></i>移動</span><span><i style="background:var(--c-act)"></i>動作</span><span><i style="background:var(--c-wait)"></i>等待</span><span><i style="background:var(--c-auto);border:1px solid #e5d48a"></i>自主階段 0–30 秒</span></div>';
  return h;
}
function bindTimeline(){
  var tl = main.querySelector("#tl"); if (!tl) return;
  function seek(e){ var r = tl.getBoundingClientRect(); setT(clamp((e.clientX - r.left) / r.width, 0, 1) * END); }
  tl.addEventListener("pointerdown", function(e){ stop(); tl.setPointerCapture(e.pointerId); seek(e); tl._drag = true; });
  tl.addEventListener("pointermove", function(e){ if (tl._drag) seek(e); });
  tl.addEventListener("pointerup", function(){ tl._drag = false; });
}

function resultHtml(Dd, res){
  var h = '<h3>' + Dd.name + " " + Dd.en + "<small>上限 " + Dd.cap + " 分</small></h3>";
  h += '<div class="big"><span class="n">' + fmt(res.score, 1) + '</span><span class="of">/ ' + Dd.cap + " 分</span>";
  if (res.alt != null) h += '<span class="alt">另一種罰則順序是 ' + fmt(res.alt, 1) + " 分（" + Q(38) + "）</span>";
  h += "</div>";
  h += '<ul class="bd">' + res.ev.lines.map(function(l){ return "<li><span>" + l[0] + "</span><span>" + l[1] + "</span></li>"; }).join("") + "</ul>";
  var info = [["計畫結束", fmt(res.sim.tEnd, 1) + " 秒"], ["自主階段得分", fmt(res.autoPts, 1)]];
  if (res.capT != null) info.push(["達到上限", fmt(res.capT, 1) + " 秒"]);
  h += '<ul class="bd">' + info.map(function(l){ return "<li><span>" + l[0] + "</span><span>" + l[1] + "</span></li>"; }).join("") + "</ul>";
  res.warns.forEach(function(w){ h += '<div class="warn">' + w + "</div>"; });
  var u = res.until, s = res.duty, idle = Math.max(0, u - s.drive - s.act);
  h += '<div class="duty"><div>移動<b>' + fmt(100 * s.drive / u, 0) + "%</b>" + fmt(s.drive) + ' 秒</div><div>動作<b>' + fmt(100 * s.act / u, 0) + "%</b>" + fmt(s.act) + ' 秒</div><div>等待／閒置<b>' + fmt(100 * idle / u, 0) + "%</b>" + fmt(idle) + " 秒</div></div>";
  h += '<div class="info">占比以 0～' + fmt(u, 1) + " 秒計算（" + (res.capT != null ? "達到上限" : "計畫結束") + "為止）。</div>";
  return h;
}

function stepsHtml(Dd, res){
  var st = curStrat(Dd), w = st.wps, h = "<tr><th>#</th><th>位置</th><th>到達</th><th>動作</th><th style=\"text-align:right\">完成</th><th style=\"text-align:right\">分</th></tr>";
  var auto = true;
  w.forEach(function(p, i){
    var tA = res.sim.arrive[i] || 0;
    if (auto && tA > AUTO){ auto = false; h += '<tr class="secrow"><td colspan="6">── 30 秒：人員操作階段 ──</td></tr>'; }
    var acts = res.sim.acts.filter(function(a){ return a.wp === i; });
    var pts = res.events.filter(function(e){ return e.wp === i; }).reduce(function(s, e){ return s + e.d; }, 0);
    var pos = Dd.elevation ? (i === 0 ? "地面 x " + fmt(p.x, 0) : (Dd.HOLDS[p.h].kind === "rung" ? "橫桿 " : "平台 ") + Dd.HOLDS[p.h].top) : fmt(p.x, 0) + ", " + fmt(p.y, 0);
    var desc = acts.length ? acts.map(function(a){ return esc(Dd.acts[a.k].name + (a.a.n ? " " + a.a.n : "")) + ' <span style="color:var(--mut)">' + fmt(a.t1 - a.t0, 1) + "s</span>"; }).join("<br>") : (i === 0 ? "起點" : '<span style="color:var(--mut)">經過</span>');
    var tDone = acts.length ? acts[acts.length - 1].t1 : tA;
    h += '<tr data-i="' + i + '"' + (i === A.sel ? ' class="sel"' : "") + '><td><span class="dot" style="background:' + (i === 0 ? "#2e7d32" : acts.length ? Dd.acts[acts[0].k].color : "#bbb") + '"></span>' + i + "</td><td>" + pos + '</td><td class="n">' + fmt(tA, 1) + "</td><td>" + desc + '</td><td class="n">' + fmt(tDone, 1) + '</td><td class="n">' + (pts ? (pts > 0 ? "+" : "") + fmt(pts, 1) : "") + "</td></tr>";
  });
  return h;
}

function editorHtml(Dd){
  var st = curStrat(Dd), w = st.wps[A.sel], h;
  if (!w) return "";
  var title = A.sel === 0 ? "起點 #0" : "路徑點 #" + A.sel;
  h = "<h3>" + title + '<small><button class="b" data-cmd="prev" aria-label="上一點">◀</button> <button class="b" data-cmd="next" aria-label="下一點">▶</button></small></h3>';
  if (Dd.elevation){
    if (A.sel === 0) h += '<div class="info">地面起點，拖曳圓點可以左右移動。</div>';
    else { var ho = Dd.HOLDS[w.h]; h += '<div class="info">' + (ho.kind === "rung" ? "橫桿" : "平台") + " 頂面 " + ho.top + " mm（x " + ho.x0 + "～" + ho.x1 + "）</div>"; if (ho.kind === "plat") h += '<div class="f"><label>站上平台後再把自己抬高<small>例如 1980 平台抬高 20 mm 就到頂峰</small></label><div class="ctl"><input type="number" id="edRaise" value="' + (w.raise || 0) + '" step="10" min="0"><span class="u">mm</span></div></div>'; }
  } else {
    h += '<div class="f"><label>位置</label><div class="ctl">x <input type="number" id="edX" value="' + fmt(w.x, 0) + '" step="10"> y <input type="number" id="edY" value="' + fmt(w.y, 0) + '" step="10"><span class="u">mm</span></div></div>';
  }
  h += '<div class="lg">在這一點依序執行的動作</div><div id="edActs"></div>';
  var opts = Object.keys(Dd.acts).map(function(k){ return '<option value="' + k + '">' + esc(Dd.acts[k].name) + "</option>"; }).join("");
  h += '<div class="toolbar" style="margin-top:6px"><select id="edAdd" aria-label="選擇要新增的動作">' + opts + '</select><button class="b pri" data-cmd="addAct">＋ 加入動作</button>' + (A.sel > 0 ? '<span class="sp"></span><button class="b dng" data-cmd="delwp">刪除這一點</button>' : "") + "</div>";
  return h;
}
function buildEditor(){
  var Dd = A.d, card = main.querySelector("#edCard"), st = curStrat(Dd), w = st.wps[A.sel];
  card.innerHTML = editorHtml(Dd);
  if (!w) return;
  var ex = card.querySelector("#edX"), ey = card.querySelector("#edY"), er = card.querySelector("#edRaise");
  function mv(){ var q = clampWp(Dd, A.sel, +ex.value, +ey.value); w.x = q[0]; w.y = q[1]; save(); refresh(false); }
  if (ex){ ex.addEventListener("change", mv); ey.addEventListener("change", mv); }
  if (er) er.addEventListener("input", function(){ w.raise = Math.max(0, +er.value || 0); save(); refresh(false); });
  var host = card.querySelector("#edActs");
  if (!w.acts.length) host.innerHTML = '<div class="info">' + (A.sel === 0 ? "起點也可以掛動作（例如預載直接發射）。" : "沒有動作：機器人會不停車直接經過這一點。") + "</div>";
  w.acts.forEach(function(a, ai){
    var Ad = Dd.acts[a.k], box = el("div", { "class": "card", style: "padding:6px 8px;margin:6px 0;border-left:4px solid " + Ad.color });
    box.innerHTML = '<h3 style="font-size:14px">' + (ai + 1) + ". " + esc(Ad.name) + '<small><button class="b" data-act-up="' + ai + '" aria-label="上移">↑</button> <button class="b dng" data-act-del="' + ai + '" aria-label="移除">✕</button></small></h3>';
    renderFields(box, a, Ad.f, function(){ save(); refresh(false); });
    host.appendChild(box);
  });
}

function cmpHtml(Dd){
  var b = bucket(Dd), h = '<table class="cmp"><tr><th>策略</th><th>分數</th><th>自主分</th><th>完成／上限</th><th>移動</th><th>動作</th></tr>';
  b.list.forEach(function(s, i){
    var r = analyze(Dd, s), u = r.until;
    var fin = r.capT != null ? fmt(r.capT, 1) + " 秒" : r.ev.doneT != null ? fmt(r.ev.doneT, 1) + " 秒" : r.ev.kpi || fmt(Math.min(r.sim.tEnd, END), 1) + " 秒";
    h += '<tr data-pick="' + i + '"' + (i === b.cur ? ' class="on"' : "") + ' style="cursor:pointer"><td>' + esc(s.name) + "</td><td>" + fmt(r.score, 1) + "</td><td>" + fmt(r.autoPts, 1) + "</td><td>" + fin + "</td><td>" + fmt(100 * r.duty.drive / u, 0) + "%</td><td>" + fmt(100 * r.duty.act / u, 0) + "%</td></tr>";
  });
  return h + "</table>";
}

// 重新計算並更新畫面；full = 也重建動作編輯區
function refresh(full, light){
  var Dd = A.d; if (!Dd) return;
  var st = curStrat(Dd);
  A.sel = clamp(A.sel, 0, st.wps.length - 1);
  var res = A.res = analyze(Dd, st);
  drawDyn(res);
  if (light) { setT(A.t); return; }
  main.querySelector("#resCard").innerHTML = resultHtml(Dd, res);
  main.querySelector("#tlHost").innerHTML = timelineHtml(res);
  bindTimeline();
  main.querySelector("#steps").innerHTML = stepsHtml(Dd, res);
  main.querySelector("#cmp").innerHTML = cmpHtml(Dd);
  if (full) buildEditor();
  setT(A.t);
  updateTabScores();
}

// ---------------------------------------------------------------- 播放
function setT(t){
  A.t = clamp(t, 0, END);
  var c = main.querySelector("#clock"); if (!c || !A.res) return;
  c.textContent = clock(A.t) + " / 2:30";
  main.querySelector("#phase").textContent = A.t <= AUTO ? "自主階段" : "人員操作階段";
  main.querySelector("#phase").style.color = A.t <= AUTO ? "var(--auto)" : "var(--crew)";
  main.querySelector("#nowPts").textContent = fmt(A.res.scoreAt(A.t), 1);
  var cur = main.querySelector("#tlCur"); if (cur) cur.style.left = (A.t / END * 100) + "%";
  drawRobot();
}
var last = 0;
function frame(ts){
  if (!A.playing) return;
  var dt = last ? (ts - last) / 1000 : 0; last = ts;
  var stopAt = Math.min(END, Math.max(A.res.sim.tEnd, A.res.capT || 0) + 0.5);
  var t = A.t + dt * (S.ui.speed || 1);
  if (t >= stopAt){ setT(stopAt); stop(); return; }
  setT(t);
  requestAnimationFrame(frame);
}
function togglePlay(){
  if (A.playing){ stop(); return; }
  var stopAt = Math.min(END, Math.max(A.res.sim.tEnd, A.res.capT || 0) + 0.5);
  if (A.t >= stopAt - 0.01) setT(0);
  A.playing = true; last = 0;
  var b = main.querySelector("#play"); if (b) b.textContent = "⏸ 暫停";
  requestAnimationFrame(frame);
}
function stop(){ A.playing = false; var b = main.querySelector("#play"); if (b) b.textContent = "▶ 播放"; }

// ---------------------------------------------------------------- 總分頁
function buildTotal(){
  A.d = null; stop();
  var h = '<div class="card" style="margin-top:12px"><h3>總分 All-Around<small>上限 700 分</small></h3><table class="tot" id="tot"></table>' +
    '<div class="f" style="margin-top:10px"><label for="penOrder">輕微罰則與項目上限的順序<small>規則只說上限在加分後套用，沒說扣分在前或後（' + Q(38) + '）。影響所有項目。</small></label><div class="ctl"><select id="penOrder"><option value="capFirst">先套上限再扣分（較保守）</option><option value="penFirst">先扣分再套上限</option></select></div></div>' +
    '<p class="info">每個項目用下拉選單挑一套策略；分數就是那套策略的模擬結果。平手時先比最佳單項、再比第二佳，依此類推；再平手比短跑完成時間（' + R("13-3") + "）。</p></div>";
  main.innerHTML = h;
  var po = main.querySelector("#penOrder"); po.value = S.penOrder;
  po.addEventListener("change", function(){ S.penOrder = po.value; save(); renderTotal(); });
  renderTotal();
}
function renderTotal(){
  var t = main.querySelector("#tot"), sum = 0, rows = "";
  D.forEach(function(Dd){
    var b = bucket(Dd), r = analyze(Dd, b.list[b.cur]); sum += r.score;
    rows += '<tr><td><a href="#' + Dd.id + '">' + Dd.name + " " + Dd.en + '</a><br><select data-tot="' + Dd.id + '" aria-label="' + Dd.name + '策略">' + b.list.map(function(s, i){ return '<option value="' + i + '"' + (i === b.cur ? " selected" : "") + ">" + esc(s.name) + "</option>"; }).join("") + '</select></td><td><div class="bar"><i style="width:' + (100 * r.score / Dd.cap) + '%"></i></div></td><td class="n">' + fmt(r.score, 1) + '</td><td class="n" style="color:var(--mut);font-weight:400">/ ' + Dd.cap + "</td></tr>";
  });
  t.innerHTML = '<tr><th>項目／策略</th><th></th><th style="text-align:right">得分</th><th></th></tr>' + rows + '<tr class="sum"><td>總分</td><td><div class="bar"><i style="width:' + (sum / 7) + '%"></i></div></td><td class="n">' + fmt(sum, 1) + '</td><td class="n" style="color:var(--mut);font-weight:400">/ 700</td></tr>';
  t.querySelectorAll("select[data-tot]").forEach(function(s){ s.addEventListener("change", function(){ var Dd = D.filter(function(x){ return x.id === s.dataset.tot; })[0]; bucket(Dd).cur = +s.value; save(); renderTotal(); }); });
  updateTabScores();
}

// ---------------------------------------------------------------- 指令
document.addEventListener("click", function(e){
  var c = e.target.closest("[data-cmd]");
  var Dd = A.d;
  if (c && Dd){
    var b = bucket(Dd), st = curStrat(Dd), cmd = c.dataset.cmd;
    if (cmd === "undo") undo();
    else if (cmd === "delwp") deleteWp();
    else if (cmd === "prev"){ A.sel = Math.max(0, A.sel - 1); refresh(true); }
    else if (cmd === "next"){ A.sel = Math.min(st.wps.length - 1, A.sel + 1); refresh(true); }
    else if (cmd === "addAct"){
      var k = main.querySelector("#edAdd").value, Ad = Dd.acts[k], a = { k: k };
      Ad.f.forEach(function(f){ a[f.k] = f.d; });
      pushUndo(); st.wps[A.sel].acts.push(a); save(); refresh(true);
    }
    else if (cmd === "dup"){ var cp = clone(st); cp.name = st.name + "（複本）"; b.list.push(cp); b.cur = b.list.length - 1; save(); fillStratSel(); buildCfg(); refresh(true); toast("已另存一份，可以放心修改"); }
    else if (cmd === "ren"){ var n = prompt("策略名稱", st.name); if (n){ st.name = n.slice(0, 40); save(); fillStratSel(); refresh(); } }
    else if (cmd === "del"){
      if (b.list.length <= 1){ toast("至少要留一套策略"); return; }
      if (!confirm("刪除「" + st.name + "」？")) return;
      b.list.splice(b.cur, 1); b.cur = Math.max(0, b.cur - 1); A.sel = 0; A.undo = []; save(); fillStratSel(); buildCfg(); refresh(true);
    }
    else if (cmd === "reset"){
      if (!confirm("把範例策略加回清單？（你自己的策略會保留）")) return;
      Dd.presets().forEach(function(p){ b.list.push(fixStrat(Dd, p)); }); save(); fillStratSel(); refresh(); toast("已加入範例策略");
    }
    else if (cmd === "share"){
      var url = location.href.split("#")[0] + "#" + Dd.id + "/s=" + encodeStrat(st);
      (navigator.clipboard ? navigator.clipboard.writeText(url) : Promise.reject()).then(function(){ toast("連結已複製，打開就會匯入這套策略"); }, function(){ prompt("複製這個連結", url); });
    }
    return;
  }
  var up = e.target.closest("[data-act-up]"), del = e.target.closest("[data-act-del]");
  if ((up || del) && Dd){
    var w = curStrat(Dd).wps[A.sel], i = +(up || del).dataset[up ? "actUp" : "actDel"];
    pushUndo();
    if (del) w.acts.splice(i, 1); else if (i > 0){ var x = w.acts.splice(i, 1)[0]; w.acts.splice(i - 1, 0, x); }
    save(); refresh(true); return;
  }
  var tr = e.target.closest("#steps tr[data-i]");
  if (tr && Dd){ A.sel = +tr.dataset.i; refresh(true); return; }
  var pk = e.target.closest("#cmp tr[data-pick]");
  if (pk && Dd){ bucket(Dd).cur = +pk.dataset.pick; A.sel = 0; A.undo = []; save(); fillStratSel(); buildCfg(); stop(); setT(0); refresh(true); }
});
document.addEventListener("keydown", function(e){
  if (!A.d) return;
  var tag = (e.target.tagName || "").toLowerCase();
  if (tag === "input" || tag === "select" || tag === "textarea") return;
  if ((e.ctrlKey || e.metaKey) && e.key.toLowerCase() === "z"){ e.preventDefault(); undo(); }
  else if (e.key === "Delete" || e.key === "Backspace"){ e.preventDefault(); deleteWp(); }
  else if (e.key === " "){ e.preventDefault(); togglePlay(); }
});

// ---------------------------------------------------------------- 路由
function show(id){
  var m = /^([a-z]+)\/s=(.+)$/.exec(id);
  if (m){
    var Dd0 = D.filter(function(x){ return x.id === m[1]; })[0];
    try {
      var st = fixStrat(Dd0, decodeStrat(m[2])); st.name = st.name + "（分享）";
      var b = bucket(Dd0); b.list.push(st); b.cur = b.list.length - 1; save(); toast("已匯入分享的策略");
    } catch (err){ toast("分享連結壞了，沒辦法匯入"); }
    id = m[1];
    history.replaceState(null, "", "#" + id);
  }
  var ok = id === "total" || D.some(function(d){ return d.id === id; });
  if (!ok) id = "sprint";
  tabs.querySelectorAll("button").forEach(function(b){ b.setAttribute("aria-selected", b.dataset.tab === id ? "true" : "false"); });
  if (location.hash.slice(1) !== id) history.replaceState(null, "", "#" + id);
  if (id === "total") buildTotal(); else buildDisc(D.filter(function(d){ return d.id === id; })[0]);
}
tabs.addEventListener("click", function(e){ var b = e.target.closest("button[data-tab]"); if (b) show(b.dataset.tab); });
window.addEventListener("hashchange", function(){ show(location.hash.slice(1)); });
show(location.hash.slice(1) || "sprint");
save();
window.__planner = { D: D, analyze: analyze, curStrat: curStrat, S: S };
})();
