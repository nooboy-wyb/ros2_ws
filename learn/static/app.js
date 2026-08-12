"use strict";

// ==================== 网格状态 ====================
const COLS = 45;
const ROWS = 26;
const CELL = 26;

let grid = [];        // grid[r][c] === 1 表示障碍物
let start = null;     // {r, c}
let goal = null;      // {r, c}

// 动画层: 搜索过程中格子的染色状态
let expanded = new Set();   // 已展开(探索过) -> 蓝色
let frontier = new Set();   // 待选(前沿)      -> 黄色
let path = [];              // 最终路径, 成功后画成线

// 工具: start / goal / draw / eraser
let tool = "start";
let mouseDown = false;

// 动画控制
let ani = { steps: [], index: 0, timer: null, playing: false, data: null };

// ==================== 初始化 ====================
const canvas = document.getElementById("grid");
const ctx = canvas.getContext("2d");
canvas.width = COLS * CELL;
canvas.height = ROWS * CELL;

function init() {
  grid = Array.from({ length: ROWS }, () => Array(COLS).fill(0));
  start = null;
  goal = null;
  clearOverlay();
  // 初始随机障碍物, 约 20% 密度
  for (let r = 0; r < ROWS; r++) {
    for (let c = 0; c < COLS; c++) {
      if (Math.random() < 0.2) grid[r][c] = 1;
    }
  }
  render();
}

function clearOverlay() {
  expanded = new Set();
  frontier = new Set();
  path = [];
  stopAnimation();
  document.getElementById("s-explored").textContent = "0";
  document.getElementById("s-path").textContent = "-";
  document.getElementById("s-frontier").textContent = "0";
  document.getElementById("playpause").disabled = true;
  document.getElementById("playpause").textContent = "⏸ 暂停";
  document.getElementById("run").disabled = false;
}

// ==================== 渲染 ====================
function key(r, c) { return r * COLS + c; }

function drawCell(r, c, color) {
  const x = c * CELL, y = r * CELL;
  ctx.fillStyle = color;
  ctx.fillRect(x, y, CELL, CELL);
  ctx.strokeStyle = "#e2e8f0";
  ctx.lineWidth = 1;
  ctx.strokeRect(x, y, CELL, CELL);
}

function render() {
  // 底图: 障碍物 + 搜索染色
  for (let r = 0; r < ROWS; r++) {
    for (let c = 0; c < COLS; c++) {
      let color = "#ffffff";
      if (grid[r][c] === 1) color = "#1f2937";
      else if (frontier.has(key(r, c))) color = "#fbbf24";
      else if (expanded.has(key(r, c))) color = "#93c5fd";
      drawCell(r, c, color);
    }
  }
  // 最终路径: 成功后画一条贯穿格心的紫色线
  if (path.length > 1) {
    ctx.strokeStyle = "#7c3aed";
    ctx.lineWidth = 5;
    ctx.lineCap = "round";
    ctx.lineJoin = "round";
    ctx.beginPath();
    path.forEach((p, i) => {
      const x = p.c * CELL + CELL / 2, y = p.r * CELL + CELL / 2;
      if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y);
    });
    ctx.stroke();
  }
  drawMarkers();
}

function drawMarkers() {
  if (start) drawMarker(start, "#22c55e", "#166534");
  if (goal) drawMarker(goal, "#ef4444", "#7f1d1d");
}

function drawMarker(p, fill, ring) {
  drawCell(p.r, p.c, fill);
  ctx.strokeStyle = ring;
  ctx.lineWidth = 2.5;
  ctx.beginPath();
  ctx.arc(p.c * CELL + CELL / 2, p.r * CELL + CELL / 2, CELL / 2 - 3, 0, Math.PI * 2);
  ctx.stroke();
}

// ==================== 鼠标交互 ====================
function cellAt(e) {
  const rect = canvas.getBoundingClientRect();
  return {
    r: Math.floor((e.clientY - rect.top) / CELL),
    c: Math.floor((e.clientX - rect.left) / CELL),
  };
}

function inBounds(p) {
  return p.r >= 0 && p.r < ROWS && p.c >= 0 && p.c < COLS;
}

function isMarker(p) {
  return (start && p.r === start.r && p.c === start.c) ||
         (goal && p.r === goal.r && p.c === goal.c);
}

function handleClick(e) {
  const p = cellAt(e);
  if (!inBounds(p)) return;

  if (e.button === 2) {            // 右键: 总是擦除
    if (!isMarker(p)) grid[p.r][p.c] = 0;
    return;
  }
  if (e.button !== 0) return;

  if (tool === "start") {
    if (grid[p.r][p.c] === 1) return;
    start = p;
    setTool("goal");               // 自动切到下一步
  } else if (tool === "goal") {
    if (grid[p.r][p.c] === 1) return;
    goal = p;
    setTool("draw");
  } else if (tool === "draw") {
    if (!isMarker(p)) grid[p.r][p.c] = 1;
  } else if (tool === "eraser") {
    if (!isMarker(p)) grid[p.r][p.c] = 0;
  }
}

canvas.addEventListener("mousedown", e => {
  mouseDown = true;
  clearOverlay();                  // 编辑地图时清掉上次结果
  handleClick(e);
  render();
});
canvas.addEventListener("mousemove", e => {
  if (mouseDown && (tool === "draw" || tool === "eraser")) {
    handleClick(e);
    render();
  }
});
window.addEventListener("mouseup", () => { mouseDown = false; });
canvas.addEventListener("contextmenu", e => e.preventDefault());

// ==================== 工具栏 ====================
function setTool(name) {
  tool = name;
  document.querySelectorAll(".tool").forEach(btn => {
    btn.classList.toggle("active", btn.id === "tool-" + name);
  });
}
document.querySelectorAll(".tool").forEach(btn => {
  btn.addEventListener("click", () => setTool(btn.id.replace("tool-", "")));
});

// ==================== 寻路请求与动画 ====================
document.getElementById("run").addEventListener("click", runSearch);
document.getElementById("playpause").addEventListener("click", togglePlay);
document.getElementById("clear").addEventListener("click", () => { clearOverlay(); render(); });
document.getElementById("reset").addEventListener("click", init);
document.getElementById("speed").addEventListener("change", () => {
  if (ani.playing) restartTimer();
});

async function runSearch() {
  if (!start || !goal) {
    alert("请先点击格子设置起点和终点！");
    return;
  }
  clearOverlay();
  setTool("draw");

  const body = {
    grid,
    start: [start.r, start.c],
    goal: [goal.r, goal.c],
    algorithm: document.getElementById("algo").value,
  };

  document.getElementById("run").disabled = true;
  try {
    const resp = await fetch("/solve", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify(body),
    });
    const data = await resp.json();
    if (data.error) throw new Error(data.error);

    ani.data = data;
    ani.steps = data.steps;
    ani.index = 0;
    document.getElementById("playpause").disabled = false;
    startTimer();
  } catch (err) {
    alert("寻路失败: " + err.message);
    document.getElementById("run").disabled = false;
  }
}

function startTimer() {
  ani.playing = true;
  document.getElementById("playpause").textContent = "⏸ 暂停";
  restartTimer();
}

function restartTimer() {
  stopTimer();
  const fps = Number(document.getElementById("speed").value);
  ani.timer = setInterval(stepOnce, Math.round(1000 / fps));
}

function stopTimer() {
  if (ani.timer) { clearInterval(ani.timer); ani.timer = null; }
}

function stepOnce() {
  if (ani.index >= ani.steps.length) {
    finish();
    return;
  }
  const s = ani.steps[ani.index];
  // 待选 -> 已展开(黄变蓝); 本轮新发现 -> 待选(黄)
  for (const [r, c] of s.popped) {
    frontier.delete(key(r, c));
    expanded.add(key(r, c));
  }
  for (const [r, c] of s.added) {
    frontier.add(key(r, c));
  }
  ani.index++;
  document.getElementById("s-explored").textContent = expanded.size;
  render();
}

function finish() {
  stopTimer();
  ani.playing = false;
  const d = ani.data.stats;
  path = ani.data.path.map(([r, c]) => ({ r, c }));
  document.getElementById("s-explored").textContent = d.nodes_explored;
  document.getElementById("s-path").textContent = d.path_length;
  document.getElementById("s-frontier").textContent = d.max_frontier;
  document.getElementById("playpause").disabled = true;
  document.getElementById("playpause").textContent = "▶ 继续";
  document.getElementById("run").disabled = false;
  render();
}

function togglePlay() {
  if (ani.playing) {
    stopTimer();
    ani.playing = false;
    document.getElementById("playpause").textContent = "▶ 继续";
  } else {
    startTimer();
  }
}

function stopAnimation() {
  stopTimer();
  ani.playing = false;
}

// ==================== 启动 ====================
init();
