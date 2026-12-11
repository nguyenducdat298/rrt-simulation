(() => {
  const canvas = document.getElementById("canvas");
  const ctx = canvas.getContext("2d");

  // UI elements
  const btnPlay = document.getElementById("btn-play");
  const btnStep = document.getElementById("btn-step");
  const btnReset = document.getElementById("btn-reset");
  const btnClearObs = document.getElementById("btn-clear-obs");
  const chkRrtStar = document.getElementById("chk-rrt-star");
  const rewireGroup = document.getElementById("rewire-group");

  const sliderStep = document.getElementById("slider-step");
  const sliderBias = document.getElementById("slider-bias");
  const sliderSpeed = document.getElementById("slider-speed");
  const sliderRewire = document.getElementById("slider-rewire");

  const valStep = document.getElementById("val-step");
  const valBias = document.getElementById("val-bias");
  const valSpeed = document.getElementById("val-speed");
  const valRewire = document.getElementById("val-rewire");

  const statIter = document.getElementById("stat-iter");
  const statNodes = document.getElementById("stat-nodes");
  const statStatus = document.getElementById("stat-status");
  const statLength = document.getElementById("stat-length");

  // Simulation state
  let width = 800;
  let height = 600;
  let dpr = window.devicePixelRatio || 1;

  const GOAL_RADIUS = 18;
  const NODE_HIT_RADIUS = 16;

  let start = { x: 80, y: 300 };
  let goal = { x: 720, y: 300 };
  let obstacles = [];

  let nodes = [];
  let goalNode = null;
  let iterations = 0;
  let running = false;
  let rafId = null;

  // Last step visualization
  let lastSample = null; // { qRand, qNear, qNew, collided }

  // Interaction state
  let draggingPoint = null; // "start" | "goal" | null
  let drawingRect = null;   // { x0, y0, x1, y1 } | null

  // Parameters
  const params = {
    stepSize: Number(sliderStep.value),
    goalBias: Number(sliderBias.value) / 100,
    speed: Number(sliderSpeed.value),
    rewireRadius: Number(sliderRewire.value),
    rrtStar: chkRrtStar.checked,
  };

  function dist(a, b) {
    return Math.hypot(a.x - b.x, a.y - b.y);
  }

  function pointInRect(p, r, margin = 0) {
    return (
      p.x >= r.x - margin &&
      p.x <= r.x + r.w + margin &&
      p.y >= r.y - margin &&
      p.y <= r.y + r.h + margin
    );
  }

  function segmentsIntersect(p1, p2, p3, p4) {
    const ccw = (A, B, C) => (C.y - A.y) * (B.x - A.x) > (B.y - A.y) * (C.x - A.x);
    return ccw(p1, p3, p4) !== ccw(p2, p3, p4) && ccw(p1, p2, p3) !== ccw(p1, p2, p4);
  }

  function segmentIntersectsRect(a, b, r) {
    if (pointInRect(a, r) || pointInRect(b, r)) return true;
    const tl = { x: r.x, y: r.y };
    const tr = { x: r.x + r.w, y: r.y };
    const br = { x: r.x + r.w, y: r.y + r.h };
    const bl = { x: r.x, y: r.y + r.h };
    return (
      segmentsIntersect(a, b, tl, tr) ||
      segmentsIntersect(a, b, tr, br) ||
      segmentsIntersect(a, b, br, bl) ||
      segmentsIntersect(a, b, bl, tl)
    );
  }

  function isSegmentFree(a, b) {
    for (const obs of obstacles) {
      if (segmentIntersectsRect(a, b, obs)) return false;
    }
    return true;
  }

  function initTree() {
    nodes = [{ x: start.x, y: start.y, parent: null, cost: 0 }];
    goalNode = null;
    iterations = 0;
    lastSample = null;
    updateStats();
  }

  function updateStats() {
    statIter.textContent = iterations;
    statNodes.textContent = nodes.length;

    if (goalNode) {
      statStatus.textContent = params.rrtStar && running ? "Đang tối ưu (RRT*)" : "Đã tìm thấy!";
      statStatus.className = "stat-val status-ok";
      statLength.textContent = `${Math.round(goalNode.cost)} px`;
    } else if (running) {
      statStatus.textContent = "Đang tìm đường...";
      statStatus.className = "stat-val status-run";
      statLength.textContent = "—";
    } else {
      statStatus.textContent = iterations === 0 ? "Chờ chạy" : "Tạm dừng";
      statStatus.className = "stat-val status-wait";
      statLength.textContent = "—";
    }
  }

  function setRunning(state) {
    running = state;
    btnPlay.textContent = running ? "⏸ Tạm dừng" : "▶ Chạy";
    btnPlay.classList.toggle("running", running);
    updateStats();
    if (running && !rafId) {
      rafId = requestAnimationFrame(loop);
    }
  }

  function stepRRT() {
    iterations++;

    // 1. Sample q_rand (with goal bias)
    const qRand =
      Math.random() < params.goalBias
        ? { x: goal.x, y: goal.y }
        : { x: Math.random() * width, y: Math.random() * height };

    // 2. Find nearest node q_near
    let qNear = nodes[0];
    let minD = dist(qNear, qRand);
    for (let i = 1; i < nodes.length; i++) {
      const d = dist(nodes[i], qRand);
      if (d < minD) {
        minD = d;
        qNear = nodes[i];
      }
    }

    // 3. Steer from q_near toward q_rand by stepSize
    let qNewPos;
    if (minD <= params.stepSize) {
      qNewPos = { x: qRand.x, y: qRand.y };
    } else {
      const angle = Math.atan2(qRand.y - qNear.y, qRand.x - qNear.x);
      qNewPos = {
        x: qNear.x + Math.cos(angle) * params.stepSize,
        y: qNear.y + Math.sin(angle) * params.stepSize,
      };
    }

    // 4. Collision check
    if (!isSegmentFree(qNear, qNewPos)) {
      lastSample = { qRand, qNear, qNew: qNewPos, collided: true };
      updateStats();
      return;
    }

    let bestParent = qNear;
    let bestCost = qNear.cost + dist(qNear, qNewPos);
    let nearNodes = [];

    // RRT*: choose best parent within rewireRadius
    if (params.rrtStar) {
      for (const n of nodes) {
        const d = dist(n, qNewPos);
        if (d <= params.rewireRadius) {
          nearNodes.push(n);
          const candidateCost = n.cost + d;
          if (candidateCost < bestCost && isSegmentFree(n, qNewPos)) {
            bestParent = n;
            bestCost = candidateCost;
          }
        }
      }
    }

    const newNode = {
      x: qNewPos.x,
      y: qNewPos.y,
      parent: bestParent,
      cost: bestCost,
    };
    nodes.push(newNode);

    // RRT*: rewire neighbors through newNode if cheaper
    if (params.rrtStar) {
      for (const n of nearNodes) {
        if (n === bestParent) continue;
        const d = dist(newNode, n);
        const newCost = newNode.cost + d;
        if (newCost < n.cost && isSegmentFree(newNode, n)) {
          n.parent = newNode;
          const diff = n.cost - newCost;
          n.cost = newCost;
          propagateCost(n, diff);
        }
      }
    }

    lastSample = { qRand, qNear: bestParent, qNew: newNode, collided: false };

    // Check if reached goal
    const dGoal = dist(newNode, goal);
    if (dGoal <= GOAL_RADIUS) {
      if (!goalNode || newNode.cost < goalNode.cost) {
        goalNode = newNode;
      }
      if (!params.rrtStar) {
        setRunning(false);
      }
    }

    updateStats();
  }

  function propagateCost(parentNode, delta) {
    for (const n of nodes) {
      if (n.parent === parentNode) {
        n.cost -= delta;
        propagateCost(n, delta);
      }
    }
  }

  function loop() {
    rafId = null;
    if (!running) return;

    for (let i = 0; i < params.speed; i++) {
      if (!running) break;
      stepRRT();
    }

    draw();
    if (running) {
      rafId = requestAnimationFrame(loop);
    }
  }

  function draw() {
    ctx.clearRect(0, 0, width, height);

    // Subtle grid
    ctx.strokeStyle = "rgba(148, 163, 184, 0.06)";
    ctx.lineWidth = 1;
    const gridSize = 40;
    ctx.beginPath();
    for (let x = gridSize; x < width; x += gridSize) {
      ctx.moveTo(x, 0);
      ctx.lineTo(x, height);
    }
    for (let y = gridSize; y < height; y += gridSize) {
      ctx.moveTo(0, y);
      ctx.lineTo(width, y);
    }
    ctx.stroke();

    // Obstacles
    for (const obs of obstacles) {
      ctx.fillStyle = "rgba(51, 65, 85, 0.9)";
      ctx.strokeStyle = "#64748b";
      ctx.lineWidth = 1.5;
      ctx.beginPath();
      ctx.roundRect(obs.x, obs.y, obs.w, obs.h, 4);
      ctx.fill();
      ctx.stroke();
    }

    // Obstacle being drawn
    if (drawingRect) {
      const rx = Math.min(drawingRect.x0, drawingRect.x1);
      const ry = Math.min(drawingRect.y0, drawingRect.y1);
      const rw = Math.abs(drawingRect.x1 - drawingRect.x0);
      const rh = Math.abs(drawingRect.y1 - drawingRect.y0);
      ctx.fillStyle = "rgba(56, 189, 248, 0.2)";
      ctx.strokeStyle = "#38bdf8";
      ctx.setLineDash([5, 4]);
      ctx.strokeRect(rx, ry, rw, rh);
      ctx.fillRect(rx, ry, rw, rh);
      ctx.setLineDash([]);
    }

    // Tree edges
    ctx.strokeStyle = "rgba(56, 189, 248, 0.45)";
    ctx.lineWidth = 1.25;
    ctx.beginPath();
    for (let i = 1; i < nodes.length; i++) {
      const n = nodes[i];
      if (!n.parent) continue;
      ctx.moveTo(n.parent.x, n.parent.y);
      ctx.lineTo(n.x, n.y);
    }
    ctx.stroke();

    // Tree nodes (small dots)
    ctx.fillStyle = "rgba(125, 211, 252, 0.7)";
    for (let i = 1; i < nodes.length; i++) {
      ctx.beginPath();
      ctx.arc(nodes[i].x, nodes[i].y, 2, 0, Math.PI * 2);
      ctx.fill();
    }

    // Last sample visualization (q_rand, q_near, step)
    if (lastSample) {
      const { qRand, qNear, qNew, collided } = lastSample;

      // Dashed line from q_near to q_rand
      ctx.save();
      ctx.setLineDash([4, 4]);
      ctx.strokeStyle = "rgba(192, 132, 252, 0.65)";
      ctx.lineWidth = 1.2;
      ctx.beginPath();
      ctx.moveTo(qNear.x, qNear.y);
      ctx.lineTo(qRand.x, qRand.y);
      ctx.stroke();
      ctx.restore();

      // Step segment (red if collided, bright cyan if valid)
      ctx.strokeStyle = collided ? "#ef4444" : "#22d3ee";
      ctx.lineWidth = 2.2;
      ctx.beginPath();
      ctx.moveTo(qNear.x, qNear.y);
      ctx.lineTo(qNew.x, qNew.y);
      ctx.stroke();

      // q_rand marker
      ctx.fillStyle = "#c084fc";
      ctx.beginPath();
      ctx.arc(qRand.x, qRand.y, 4.5, 0, Math.PI * 2);
      ctx.fill();

      // q_near highlight
      ctx.strokeStyle = "#38bdf8";
      ctx.lineWidth = 2;
      ctx.beginPath();
      ctx.arc(qNear.x, qNear.y, 6, 0, Math.PI * 2);
      ctx.stroke();
    }

    // Final path if found
    if (goalNode) {
      ctx.save();
      ctx.strokeStyle = "#fbbf24";
      ctx.lineWidth = 3.5;
      ctx.lineJoin = "round";
      ctx.lineCap = "round";
      ctx.shadowColor = "rgba(251, 191, 36, 0.5)";
      ctx.shadowBlur = 8;
      ctx.beginPath();
      let cur = goalNode;
      ctx.moveTo(goal.x, goal.y);
      ctx.lineTo(cur.x, cur.y);
      while (cur.parent) {
        cur = cur.parent;
        ctx.lineTo(cur.x, cur.y);
      }
      ctx.stroke();
      ctx.restore();
    }

    // Goal zone
    ctx.fillStyle = "rgba(244, 63, 94, 0.16)";
    ctx.strokeStyle = "rgba(244, 63, 94, 0.7)";
    ctx.lineWidth = 1.5;
    ctx.beginPath();
    ctx.arc(goal.x, goal.y, GOAL_RADIUS, 0, Math.PI * 2);
    ctx.fill();
    ctx.stroke();

    // Goal center
    ctx.fillStyle = "#f43f5e";
    ctx.beginPath();
    ctx.arc(goal.x, goal.y, 7, 0, Math.PI * 2);
    ctx.fill();

    // Start node
    ctx.fillStyle = "rgba(34, 197, 94, 0.2)";
    ctx.beginPath();
    ctx.arc(start.x, start.y, 13, 0, Math.PI * 2);
    ctx.fill();

    ctx.fillStyle = "#22c55e";
    ctx.beginPath();
    ctx.arc(start.x, start.y, 7.5, 0, Math.PI * 2);
    ctx.fill();
  }

  function loadPreset(name) {
    setRunning(false);
    const w = width;
    const h = height;

    if (name === "empty") {
      obstacles = [];
      start = { x: w * 0.12, y: h * 0.5 };
      goal = { x: w * 0.88, y: h * 0.5 };
    } else if (name === "maze") {
      start = { x: w * 0.1, y: h * 0.5 };
      goal = { x: w * 0.9, y: h * 0.5 };
      obstacles = [
        { x: w * 0.26, y: 0, w: 22, h: h * 0.68 },
        { x: w * 0.5, y: h * 0.32, w: 22, h: h * 0.68 },
        { x: w * 0.74, y: 0, w: 22, h: h * 0.68 },
      ];
    } else if (name === "narrow") {
      start = { x: w * 0.12, y: h * 0.5 };
      goal = { x: w * 0.88, y: h * 0.5 };
      const gap = 48;
      obstacles = [
        { x: w * 0.48, y: 0, w: 26, h: h * 0.5 - gap / 2 },
        { x: w * 0.48, y: h * 0.5 + gap / 2, w: 26, h: h * 0.5 - gap / 2 },
      ];
    } else if (name === "blocks") {
      start = { x: w * 0.1, y: h * 0.82 };
      goal = { x: w * 0.9, y: h * 0.18 };
      obstacles = [
        { x: w * 0.22, y: h * 0.15, w: 80, h: 120 },
        { x: w * 0.25, y: h * 0.58, w: 110, h: 90 },
        { x: w * 0.46, y: h * 0.3, w: 95, h: 140 },
        { x: w * 0.66, y: h * 0.1, w: 85, h: 110 },
        { x: w * 0.68, y: h * 0.55, w: 90, h: 130 },
      ];
    }

    initTree();
    draw();
  }

  function resizeCanvas() {
    const rect = canvas.getBoundingClientRect();
    if (rect.width === 0 || rect.height === 0) return;

    const prevW = width;
    const prevH = height;
    width = rect.width;
    height = rect.height;
    dpr = window.devicePixelRatio || 1;

    canvas.width = Math.round(width * dpr);
    canvas.height = Math.round(height * dpr);
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);

    if (iterations === 0 && obstacles.length === 0) {
      loadPreset("maze");
    } else {
      start.x = Math.min(Math.max(20, (start.x / prevW) * width), width - 20);
      start.y = Math.min(Math.max(20, (start.y / prevH) * height), height - 20);
      goal.x = Math.min(Math.max(20, (goal.x / prevW) * width), width - 20);
      goal.y = Math.min(Math.max(20, (goal.y / prevH) * height), height - 20);
      draw();
    }
  }

  // Pointer helpers
  function getMousePos(e) {
    const rect = canvas.getBoundingClientRect();
    return {
      x: e.clientX - rect.left,
      y: e.clientY - rect.top,
    };
  }

  canvas.addEventListener("mousedown", (e) => {
    if (e.button === 2) return;
    const pos = getMousePos(e);

    if (dist(pos, start) <= NODE_HIT_RADIUS) {
      draggingPoint = "start";
      setRunning(false);
    } else if (dist(pos, goal) <= GOAL_RADIUS + 4) {
      draggingPoint = "goal";
      setRunning(false);
    } else {
      drawingRect = { x0: pos.x, y0: pos.y, x1: pos.x, y1: pos.y };
    }
  });

  canvas.addEventListener("mousemove", (e) => {
    const pos = getMousePos(e);
    if (draggingPoint === "start") {
      start.x = Math.min(Math.max(12, pos.x), width - 12);
      start.y = Math.min(Math.max(12, pos.y), height - 12);
      initTree();
      draw();
    } else if (draggingPoint === "goal") {
      goal.x = Math.min(Math.max(12, pos.x), width - 12);
      goal.y = Math.min(Math.max(12, pos.y), height - 12);
      initTree();
      draw();
    } else if (drawingRect) {
      drawingRect.x1 = pos.x;
      drawingRect.y1 = pos.y;
      draw();
    }
  });

  window.addEventListener("mouseup", () => {
    if (draggingPoint) {
      draggingPoint = null;
    }
    if (drawingRect) {
      const rx = Math.min(drawingRect.x0, drawingRect.x1);
      const ry = Math.min(drawingRect.y0, drawingRect.y1);
      const rw = Math.abs(drawingRect.x1 - drawingRect.x0);
      const rh = Math.abs(drawingRect.y1 - drawingRect.y0);
      if (rw >= 8 && rh >= 8) {
        obstacles.push({ x: rx, y: ry, w: rw, h: rh });
        setRunning(false);
        initTree();
      }
      drawingRect = null;
      draw();
    }
  });

  canvas.addEventListener("contextmenu", (e) => {
    e.preventDefault();
    const pos = getMousePos(e);
    const idx = obstacles.findIndex((o) => pointInRect(pos, o));
    if (idx !== -1) {
      obstacles.splice(idx, 1);
      setRunning(false);
      initTree();
      draw();
    }
  });

  // Button listeners
  btnPlay.addEventListener("click", () => {
    if (goalNode && !params.rrtStar) {
      initTree();
    }
    setRunning(!running);
  });

  btnStep.addEventListener("click", () => {
    setRunning(false);
    if (goalNode && !params.rrtStar) {
      initTree();
    }
    stepRRT();
    draw();
  });

  btnReset.addEventListener("click", () => {
    setRunning(false);
    initTree();
    draw();
  });

  btnClearObs.addEventListener("click", () => {
    setRunning(false);
    obstacles = [];
    initTree();
    draw();
  });

  chkRrtStar.addEventListener("change", () => {
    params.rrtStar = chkRrtStar.checked;
    rewireGroup.style.display = params.rrtStar ? "flex" : "none";
    setRunning(false);
    initTree();
    draw();
  });

  document.querySelectorAll(".preset-btn").forEach((btn) => {
    btn.addEventListener("click", () => loadPreset(btn.dataset.preset));
  });

  // Slider listeners
  sliderStep.addEventListener("input", () => {
    params.stepSize = Number(sliderStep.value);
    valStep.textContent = `${params.stepSize} px`;
  });

  sliderBias.addEventListener("input", () => {
    params.goalBias = Number(sliderBias.value) / 100;
    valBias.textContent = `${sliderBias.value}%`;
  });

  sliderSpeed.addEventListener("input", () => {
    params.speed = Number(sliderSpeed.value);
    valSpeed.textContent = `${params.speed} bước/khung`;
  });

  sliderRewire.addEventListener("input", () => {
    params.rewireRadius = Number(sliderRewire.value);
    valRewire.textContent = `${params.rewireRadius} px`;
  });

  window.addEventListener("resize", resizeCanvas);
  resizeCanvas();
})();
