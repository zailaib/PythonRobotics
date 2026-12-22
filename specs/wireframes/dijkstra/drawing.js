/* Canvas helpers for the Dijkstra lesson wireframe. */
(() => {
  "use strict";

  const DATA = window.DIJKSTRA_WIREFRAME;
  const FONT = '"Noto Sans SC", "PingFang SC", "Microsoft YaHei", "WenQuanYi Micro Hei", system-ui, sans-serif';
  const MONO = 'ui-monospace, SFMono-Regular, Menlo, Consolas, monospace';

  const C = {
    ink: "#14213d",
    inkSoft: "#4b5563",
    muted: "#8792a2",
    grid: "#dbe3ee",
    cell: "#ffffff",
    obstacle: "#334155",
    obstacleHatch: "#475569",
    settledFill: "#dbeafe",
    settledStroke: "#93c5fd",
    settledText: "#1e3a8a",
    openFill: "#fef3c7",
    openStroke: "#fbbf24",
    openText: "#92400e",
    current: "#6d28d9",
    currentFill: "#ede9fe",
    start: "#0f766e",
    goal: "#047857",
    path: "#0f766e",
    pathHalo: "#ffffff",
    routeA: "#0f766e",
    routeB: "#c2410c",
    candidate: "#b45309",
    invalid: "#b91c1c",
    graphEdge: "#9aa7b8",
    graphEdgeHot: "#0f766e",
    good: "#047857",
  };

  const keyOf = (cell) => `${cell[0]},${cell[1]}`;
  const itemCell = (item) => (Array.isArray(item) ? item : item.cell);
  const fmtG = (value) => Number(value).toFixed(3);

  function roundRectPath(ctx, x, y, w, h, r) {
    const radius = Math.min(r, w / 2, h / 2);
    ctx.beginPath();
    ctx.moveTo(x + radius, y);
    ctx.arcTo(x + w, y, x + w, y + h, radius);
    ctx.arcTo(x + w, y + h, x, y + h, radius);
    ctx.arcTo(x, y + h, x, y, radius);
    ctx.arcTo(x, y, x + w, y, radius);
    ctx.closePath();
  }

  function computeLayout(region, cols, rows, margins) {
    const m = Object.assign({ left: 46, right: 22, top: 20, bottom: 40 }, margins);
    const availW = Math.max(10, region.w - m.left - m.right);
    const availH = Math.max(10, region.h - m.top - m.bottom);
    const cell = Math.max(18, Math.min(availW / cols, availH / rows));
    const gridW = cell * cols;
    const gridH = cell * rows;
    return {
      region,
      margins: m,
      cols,
      rows,
      cell,
      left: region.x + m.left + (availW - gridW) / 2,
      top: region.y + m.top + (availH - gridH) / 2,
      width: gridW,
      height: gridH,
    };
  }

  function cellRect(layout, cell) {
    return {
      x: layout.left + cell[0] * layout.cell,
      y: layout.top + (layout.rows - 1 - cell[1]) * layout.cell,
      w: layout.cell,
      h: layout.cell,
    };
  }

  function cellCenter(layout, cell) {
    const rect = cellRect(layout, cell);
    return { x: rect.x + rect.w / 2, y: rect.y + rect.h / 2 };
  }

  function cellAtPoint(layout, x, y) {
    const localX = x - layout.left;
    const localY = y - layout.top;
    if (localX < 0 || localY < 0 || localX >= layout.width || localY >= layout.height) {
      return null;
    }
    const col = Math.floor(localX / layout.cell);
    const rowFromTop = Math.floor(localY / layout.cell);
    return [col, layout.rows - 1 - rowFromTop];
  }

  function drawBadge(ctx, layout, cell, label, color) {
    const rect = cellRect(layout, cell);
    const radius = Math.min(10, layout.cell * 0.19);
    const cx = rect.x + radius + 5;
    const cy = rect.y + radius + 5;
    ctx.save();
    ctx.beginPath();
    ctx.arc(cx, cy, radius, 0, Math.PI * 2);
    ctx.fillStyle = color;
    ctx.fill();
    ctx.fillStyle = "#ffffff";
    ctx.font = `700 ${Math.max(9, radius * 1.1)}px ${FONT}`;
    ctx.textAlign = "center";
    ctx.textBaseline = "middle";
    ctx.fillText(label, cx, cy + 0.5);
    ctx.restore();
  }

  function drawHatch(ctx, x, y, w, h) {
    ctx.save();
    ctx.beginPath();
    ctx.rect(x, y, w, h);
    ctx.clip();
    ctx.strokeStyle = "rgba(148, 163, 184, 0.28)";
    ctx.lineWidth = 1.3;
    const step = Math.max(7, Math.min(w, h) / 5);
    for (let offset = -h; offset < w + h; offset += step) {
      ctx.beginPath();
      ctx.moveTo(x + offset, y + h);
      ctx.lineTo(x + offset + h, y);
      ctx.stroke();
    }
    ctx.restore();
  }

  function drawAxes(ctx, layout) {
    ctx.save();
    ctx.fillStyle = C.muted;
    ctx.font = `500 11px ${MONO}`;
    ctx.textAlign = "center";
    ctx.textBaseline = "middle";
    for (let col = 0; col < layout.cols; col += 1) {
      const x = layout.left + (col + 0.5) * layout.cell;
      ctx.fillText(String(col), x, layout.top + layout.height + 17);
    }
    ctx.textAlign = "right";
    for (let row = 0; row < layout.rows; row += 1) {
      const y = layout.top + (layout.rows - 1 - row + 0.5) * layout.cell;
      ctx.fillText(String(row), layout.left - 12, y + 1);
    }
    ctx.restore();
  }

  function drawPath(ctx, layout, path) {
    if (!path || path.length < 2) return;
    const points = path.map((cell) => cellCenter(layout, cell));
    ctx.save();
    ctx.lineJoin = "round";
    ctx.lineCap = "round";
    ctx.beginPath();
    points.forEach((point, index) => {
      if (index === 0) ctx.moveTo(point.x, point.y);
      else ctx.lineTo(point.x, point.y);
    });
    ctx.strokeStyle = "rgba(255, 255, 255, 0.92)";
    ctx.lineWidth = Math.max(7, layout.cell * 0.17);
    ctx.stroke();
    ctx.strokeStyle = C.path;
    ctx.lineWidth = Math.max(3.5, layout.cell * 0.085);
    ctx.stroke();
    ctx.fillStyle = C.path;
    points.forEach((point) => {
      ctx.beginPath();
      ctx.arc(point.x, point.y, Math.max(3, layout.cell * 0.055), 0, Math.PI * 2);
      ctx.fill();
    });
    ctx.restore();
  }

  function drawRing(ctx, layout, cell, color, options = {}) {
    const rect = cellRect(layout, cell);
    const inset = options.inset ?? 3;
    ctx.save();
    ctx.lineWidth = options.width ?? 2.6;
    ctx.strokeStyle = color;
    if (options.dash) ctx.setLineDash(options.dash);
    roundRectPath(ctx, rect.x + inset, rect.y + inset, rect.w - inset * 2, rect.h - inset * 2, 7);
    if (options.fill) {
      ctx.fillStyle = options.fill;
      ctx.fill();
    }
    ctx.stroke();
    ctx.restore();
  }

  /**
   * Draw a 2D grid with optional settled/open sets. Returns the layout so
   * callers can map pointer coordinates back to cells.
   *
   * settled/open items: {cell, g}. Arrays of cells are also accepted.
   */
  function drawBaseMap(ctx, region, options = {}) {
    const o = Object.assign(
      {
        cols: 7,
        rows: 5,
        start: null,
        goal: null,
        obstacles: [],
        settled: [],
        open: [],
        path: [],
        current: null,
        rings: [],
        labels: [],
        showAxes: true,
        showOpenG: true,
        showSettledG: false,
        showBadges: true,
        showGoalRing: true,
        showGrid: true,
        margins: undefined,
      },
      options
    );

    const layout = computeLayout(region, o.cols, o.rows, o.margins);
    const obstacleSet = new Set((o.obstacles || []).map(keyOf));
    const settledMap = new Map();
    for (const item of o.settled || []) {
      settledMap.set(keyOf(itemCell(item)), Array.isArray(item) ? undefined : item.g);
    }
    const openMap = new Map();
    for (const item of o.open || []) {
      openMap.set(keyOf(itemCell(item)), item.g);
    }
    const startKey = o.start ? keyOf(o.start) : null;
    const goalKey = o.goal ? keyOf(o.goal) : null;

    // Cell fills.
    for (let col = 0; col < o.cols; col += 1) {
      for (let row = 0; row < o.rows; row += 1) {
        const cell = [col, row];
        const key = keyOf(cell);
        const rect = cellRect(layout, cell);
        let fill = C.cell;
        if (obstacleSet.has(key)) fill = C.obstacle;
        else if (settledMap.has(key)) fill = C.settledFill;
        else if (openMap.has(key)) fill = C.openFill;
        else if (key === goalKey) fill = "#f0fdf4";

        ctx.fillStyle = fill;
        ctx.fillRect(rect.x, rect.y, rect.w, rect.h);

        if (obstacleSet.has(key)) {
          drawHatch(ctx, rect.x, rect.y, rect.w, rect.h);
        }

        if (o.showGrid) {
          ctx.strokeStyle = C.grid;
          ctx.lineWidth = 1;
          ctx.strokeRect(rect.x + 0.5, rect.y + 0.5, rect.w - 1, rect.h - 1);
        }
      }
    }

    // Goal ring is drawn after fills but before path so the path reads clearly.
    if (o.goal && o.showGoalRing) {
      drawRing(ctx, layout, o.goal, C.goal, { inset: 2.5, width: 2.4 });
    }

    drawPath(ctx, layout, o.path);

    // Extra rings (candidate choices, inspected cells, etc.).
    for (const ring of o.rings || []) {
      drawRing(ctx, layout, ring.cell, ring.color, {
        inset: ring.inset ?? 3.5,
        width: ring.width ?? 2.4,
        dash: ring.dash,
        fill: ring.fill,
      });
    }
    if (o.current) {
      drawRing(ctx, layout, o.current, C.current, { inset: 2.5, width: 3.2 });
    }

    // Cell values.
    ctx.save();
    ctx.textAlign = "center";
    ctx.textBaseline = "middle";
    for (const [key, value] of openMap.entries()) {
      if (!o.showOpenG) continue;
      const cell = key.split(",").map(Number);
      const center = cellCenter(layout, cell);
      const rect = cellRect(layout, cell);
      const fontSize = Math.max(10, Math.min(14, rect.w * 0.23));
      ctx.font = `650 ${fontSize}px ${MONO}`;
      ctx.fillStyle = C.openText;
      ctx.fillText(fmtG(value), center.x, center.y + 1);
    }
    if (o.showSettledG) {
      for (const [key, value] of settledMap.entries()) {
        if (value === undefined) continue;
        const cell = key.split(",").map(Number);
        const center = cellCenter(layout, cell);
        const rect = cellRect(layout, cell);
        const fontSize = Math.max(10, Math.min(14, rect.w * 0.23));
        ctx.font = `650 ${fontSize}px ${MONO}`;
        ctx.fillStyle = C.settledText;
        ctx.fillText(fmtG(value), center.x, center.y + 1);
      }
    }
    ctx.restore();

    // Selective value labels (for example, the target's final distance).
    for (const label of o.labels || []) {
      const rect = cellRect(layout, label.cell);
      const center = cellCenter(layout, label.cell);
      ctx.save();
      ctx.font = `700 ${Math.max(10, Math.min(14, rect.w * 0.23))}px ${MONO}`;
      const width = ctx.measureText(label.text).width + 12;
      const height = 21;
      roundRectPath(ctx, center.x - width / 2, center.y - height / 2, width, height, 10);
      ctx.fillStyle = "rgba(255, 255, 255, 0.94)";
      ctx.fill();
      ctx.fillStyle = label.color || C.ink;
      ctx.textAlign = "center";
      ctx.textBaseline = "middle";
      ctx.fillText(label.text, center.x, center.y + 0.5);
      ctx.restore();
    }

    if (o.showBadges) {
      if (o.start) drawBadge(ctx, layout, o.start, "S", C.start);
      if (o.goal) drawBadge(ctx, layout, o.goal, "G", C.goal);
    }

    if (o.showAxes) drawAxes(ctx, layout);

    return layout;
  }

  function drawRoutePill(ctx, x, y, text) {
    ctx.save();
    ctx.font = `650 11px ${MONO}`;
    const width = ctx.measureText(text).width + 12;
    const height = 20;
    roundRectPath(ctx, x - width / 2, y - height / 2, width, height, 10);
    ctx.fillStyle = "rgba(255,255,255,0.96)";
    ctx.fill();
    ctx.strokeStyle = "rgba(148,163,184,0.55)";
    ctx.lineWidth = 1;
    ctx.stroke();
    ctx.fillStyle = C.ink;
    ctx.textAlign = "center";
    ctx.textBaseline = "middle";
    ctx.fillText(text, x, y + 0.5);
    ctx.restore();
  }

  function edgeWeight(from, to) {
    return from[0] !== to[0] && from[1] !== to[1] ? "√2" : "1";
  }

  function drawRoute(ctx, layout, route, options) {
    const points = route.points.map((cell) => cellCenter(layout, cell));
    const { color, alpha, showWeights } = options;
    ctx.save();
    ctx.globalAlpha = alpha;
    ctx.lineJoin = "round";
    ctx.lineCap = "round";

    ctx.beginPath();
    points.forEach((p, index) => {
      if (index === 0) ctx.moveTo(p.x, p.y);
      else ctx.lineTo(p.x, p.y);
    });
    ctx.strokeStyle = "rgba(255,255,255,0.9)";
    ctx.lineWidth = Math.max(7, layout.cell * 0.16);
    ctx.stroke();
    ctx.strokeStyle = color;
    ctx.lineWidth = Math.max(3.4, layout.cell * 0.075);
    ctx.stroke();
    ctx.restore();

    if (showWeights) {
      for (let i = 0; i < route.points.length - 1; i += 1) {
        const from = route.points[i];
        const to = route.points[i + 1];
        const a = cellCenter(layout, from);
        const b = cellCenter(layout, to);
        const mid = { x: (a.x + b.x) / 2, y: (a.y + b.y) / 2 };
        const dx = b.x - a.x;
        const dy = b.y - a.y;
        const length = Math.hypot(dx, dy) || 1;
        const off = Math.max(15, layout.cell * 0.22);
        const nx = -dy / length;
        const ny = dx / length;
        drawRoutePill(ctx, mid.x + nx * off, mid.y + ny * off, edgeWeight(from, to));
      }
    }
  }

  function drawRouteExample(ctx, region, activeRoute) {
    const example = DATA.route_example;
    const layout = drawBaseMap(ctx, region, {
      cols: example.cols,
      rows: example.rows,
      start: example.start,
      goal: example.goal,
      obstacles: [],
      showAxes: true,
      showOpenG: false,
      showSettledG: false,
      margins: { left: 46, right: 28, top: 28, bottom: 42 },
    });

    const active = activeRoute === "A" || activeRoute === "B" ? activeRoute : null;
    const routeA = example.route_a;
    const routeB = example.route_b;
    if (!active) {
      drawRoute(ctx, layout, routeB, { color: C.routeB, alpha: 0.5, showWeights: false });
      drawRoute(ctx, layout, routeA, { color: C.routeA, alpha: 0.5, showWeights: false });
    } else if (active === "A") {
      drawRoute(ctx, layout, routeB, { color: C.routeB, alpha: 0.16, showWeights: false });
      drawRoute(ctx, layout, routeA, { color: C.routeA, alpha: 1, showWeights: true });
    } else {
      drawRoute(ctx, layout, routeA, { color: C.routeA, alpha: 0.16, showWeights: false });
      drawRoute(ctx, layout, routeB, { color: C.routeB, alpha: 1, showWeights: true });
    }
    return layout;
  }

  function drawEdgeLabel(ctx, x, y, text) {
    ctx.save();
    ctx.font = `650 12px ${MONO}`;
    const width = ctx.measureText(text).width + 15;
    const height = 23;
    roundRectPath(ctx, x - width / 2, y - height / 2, width, height, 11);
    ctx.fillStyle = "rgba(255,255,255,0.97)";
    ctx.fill();
    ctx.strokeStyle = "rgba(148,163,184,0.6)";
    ctx.lineWidth = 1;
    ctx.stroke();
    ctx.fillStyle = C.inkSoft;
    ctx.textAlign = "center";
    ctx.textBaseline = "middle";
    ctx.fillText(text, x, y + 0.5);
    ctx.restore();
  }

  function drawGraphNode(ctx, node, x, y, options) {
    const radius = Math.min(38, Math.max(27, Math.min(options.width, options.height) * 0.07));
    const { label, fill, stroke, color, pill } = node;
    ctx.save();
    ctx.beginPath();
    ctx.arc(x, y, radius, 0, Math.PI * 2);
    ctx.fillStyle = fill;
    ctx.fill();
    ctx.lineWidth = options.current ? 3.2 : 2;
    ctx.strokeStyle = stroke;
    ctx.stroke();
    if (options.current) {
      ctx.beginPath();
      ctx.arc(x, y, radius + 6, 0, Math.PI * 2);
      ctx.strokeStyle = C.current;
      ctx.lineWidth = 2.2;
      ctx.setLineDash([5, 4]);
      ctx.stroke();
    }
    ctx.fillStyle = color;
    ctx.font = `750 18px ${FONT}`;
    ctx.textAlign = "center";
    ctx.textBaseline = "middle";
    ctx.fillText(label, x, y + 1);
    ctx.restore();

    // Distance capsule below the node.
    ctx.save();
    ctx.font = `650 12px ${MONO}`;
    const text = pill;
    const width = ctx.measureText(text).width + 18;
    const height = 25;
    roundRectPath(ctx, x - width / 2, y + radius + 12, width, height, 12);
    ctx.fillStyle = "rgba(255,255,255,0.98)";
    ctx.fill();
    ctx.strokeStyle = "rgba(148,163,184,0.55)";
    ctx.lineWidth = 1;
    ctx.stroke();
    ctx.fillStyle = C.inkSoft;
    ctx.fillText(text, x, y + radius + 12 + height / 2 + 0.5);
    ctx.restore();
  }

  function drawGraphEdge(ctx, a, b, options) {
    const { color, width = 3, dash = [], alpha = 1, arrow = false } = options;
    const angle = Math.atan2(b.y - a.y, b.x - a.x);
    const startX = a.x + Math.cos(angle) * (options.fromRadius ?? 34);
    const startY = a.y + Math.sin(angle) * (options.fromRadius ?? 34);
    const endX = b.x - Math.cos(angle) * (options.toRadius ?? 34);
    const endY = b.y - Math.sin(angle) * (options.toRadius ?? 34);
    ctx.save();
    ctx.globalAlpha = alpha;
    ctx.strokeStyle = color;
    ctx.fillStyle = color;
    ctx.lineWidth = width;
    ctx.lineCap = "round";
    ctx.setLineDash(dash);
    ctx.beginPath();
    ctx.moveTo(startX, startY);
    ctx.lineTo(endX, endY);
    ctx.stroke();
    if (arrow) {
      const head = 9;
      ctx.setLineDash([]);
      ctx.beginPath();
      ctx.moveTo(endX, endY);
      ctx.lineTo(
        endX - head * Math.cos(angle - Math.PI / 7),
        endY - head * Math.sin(angle - Math.PI / 7)
      );
      ctx.lineTo(
        endX - head * Math.cos(angle + Math.PI / 7),
        endY - head * Math.sin(angle + Math.PI / 7)
      );
      ctx.closePath();
      ctx.fill();
    }
    ctx.restore();
  }

  function drawMiniGraph(ctx, region, options = {}) {
    const answered = Boolean(options.answered);
    const graph = DATA.mini_graph;
    const w = region.w;
    const h = region.h;
    const positions = {
      S: { x: region.x + w * 0.16, y: region.y + h * 0.7 },
      A: { x: region.x + w * 0.5, y: region.y + h * 0.28 },
      B: { x: region.x + w * 0.84, y: region.y + h * 0.7 },
    };

    // A very light floor for the small graph.
    ctx.save();
    const radius = Math.min(38, Math.max(27, Math.min(w, h) * 0.07));
    const bDistance = answered ? graph.new_b : graph.old_b;

    // S -> B is the old parent route; after the update it recedes.
    drawGraphEdge(ctx, positions.S, positions.B, {
      color: C.graphEdge,
      width: answered ? 2 : 3,
      alpha: answered ? 0.25 : 0.8,
      fromRadius: radius + 4,
      toRadius: radius + 4,
    });
    drawEdgeLabel(ctx, (positions.S.x + positions.B.x) / 2, (positions.S.y + positions.B.y) / 2 + 19, "4");

    // S -> A is already established.
    drawGraphEdge(ctx, positions.S, positions.A, {
      color: C.graphEdge,
      width: 3,
      alpha: 0.9,
      fromRadius: radius + 4,
      toRadius: radius + 4,
    });
    drawEdgeLabel(
      ctx,
      (positions.S.x + positions.A.x) / 2 - 16,
      (positions.S.y + positions.A.y) / 2 + 6,
      "1"
    );

    // A -> B: candidate before answering, new parent after.
    drawGraphEdge(ctx, positions.A, positions.B, {
      color: answered ? C.graphEdgeHot : C.candidate,
      width: answered ? 3 : 2.6,
      dash: answered ? [] : [7, 5],
      alpha: 0.98,
      arrow: answered,
      fromRadius: radius + 4,
      toRadius: radius + 4,
    });
    drawEdgeLabel(
      ctx,
      (positions.A.x + positions.B.x) / 2 + 17,
      (positions.A.y + positions.B.y) / 2 + 6,
      "2"
    );

    // Candidate note, placed above the A-B edge.
    ctx.font = `650 12px ${MONO}`;
    const note = answered ? "g(B) 4.000 → 3.000" : "候选：1 + 2 = 3";
    const noteWidth = ctx.measureText(note).width + 20;
    roundRectPath(
      ctx,
      (positions.A.x + positions.B.x) / 2 - noteWidth / 2,
      region.y + h * 0.39,
      noteWidth,
      27,
      13
    );
    ctx.fillStyle = answered ? "#ecfdf5" : "#fff7ed";
    ctx.fill();
    ctx.strokeStyle = answered ? "rgba(4,120,87,0.35)" : "rgba(180,83,9,0.35)";
    ctx.lineWidth = 1;
    ctx.stroke();
    ctx.fillStyle = answered ? C.good : C.candidate;
    ctx.textAlign = "center";
    ctx.textBaseline = "middle";
    ctx.fillText(note, (positions.A.x + positions.B.x) / 2, region.y + h * 0.39 + 14);
    ctx.restore();

    drawGraphNode(
      ctx,
      {
        label: "S",
        fill: C.settledFill,
        stroke: C.settledStroke,
        color: C.settledText,
        pill: "g = 0.000",
      },
      positions.S.x,
      positions.S.y,
      { width: w, height: h, current: false }
    );
    drawGraphNode(
      ctx,
      {
        label: "A",
        fill: answered ? C.settledFill : C.currentFill,
        stroke: answered ? C.settledStroke : C.current,
        color: answered ? C.settledText : C.current,
        pill: "g = 1.000",
      },
      positions.A.x,
      positions.A.y,
      { width: w, height: h, current: !answered }
    );
    drawGraphNode(
      ctx,
      {
        label: "B",
        fill: C.openFill,
        stroke: C.openStroke,
        color: C.openText,
        pill: `g = ${fmtG(bDistance)}`,
      },
      positions.B.x,
      positions.B.y,
      { width: w, height: h, current: false }
    );

    if (answered) {
      ctx.save();
      ctx.font = `600 12px ${FONT}`;
      ctx.fillStyle = C.good;
      ctx.textAlign = "center";
      ctx.fillText("B 改由 A 到达", positions.B.x, positions.B.y - radius - 17);
      ctx.restore();
    } else {
      ctx.save();
      ctx.font = `600 12px ${FONT}`;
      ctx.fillStyle = C.current;
      ctx.textAlign = "center";
      ctx.fillText("A 是当前最小，正在处理", positions.A.x, positions.A.y - radius - 17);
      ctx.restore();
    }
  }

  function drawMapHeading(ctx, x, title, subtitle) {
    ctx.save();
    ctx.textAlign = "left";
    ctx.textBaseline = "middle";
    ctx.fillStyle = C.ink;
    ctx.font = `700 17px ${FONT}`;
    ctx.fillText(title, x, 27);
    if (subtitle) {
      ctx.fillStyle = C.muted;
      ctx.font = `500 12px ${FONT}`;
      ctx.fillText(subtitle, x, 49);
    }
    ctx.restore();
  }

  function drawComparison(ctx, region, options = {}) {
    const showCounts = Boolean(options.showCounts);
    const gap = Math.max(16, region.w * 0.035);
    const sideWidth = (region.w - gap) / 2;
    const sides = [
      {
        x: region.x,
        goal: DATA.near_goal.goal,
        selected: DATA.near_goal.selected,
        path: DATA.near_goal.path,
        count: DATA.near_goal.selected_count,
        title: "目标在 (2,0)",
      },
      {
        x: region.x + sideWidth + gap,
        goal: DATA.base.goal,
        selected: DATA.base.selected,
        path: DATA.base.path,
        count: DATA.base.selected_count,
        title: "目标在 (5,3)",
      },
    ];

    ctx.save();
    ctx.strokeStyle = "rgba(203,213,225,0.65)";
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.moveTo(region.x + sideWidth + gap / 2, region.y + 8);
    ctx.lineTo(region.x + sideWidth + gap / 2, region.y + region.h - 8);
    ctx.stroke();
    ctx.restore();

    for (const side of sides) {
      const localRegion = { x: side.x, y: region.y, w: sideWidth, h: region.h };
      drawMapHeading(
        ctx,
        side.x + 8,
        side.title,
        showCounts ? `共确定 ${side.count} 个节点` : "只改变目标位置"
      );
      drawBaseMap(ctx, localRegion, {
        cols: DATA.base.cols,
        rows: DATA.base.rows,
        start: DATA.base.start,
        goal: side.goal,
        obstacles: DATA.base.obstacles,
        settled: side.selected,
        open: [],
        path: side.path,
        showAxes: false,
        showOpenG: false,
        showSettledG: false,
        showBadges: true,
        showGoalRing: true,
        margins: { left: 18, right: 12, top: 62, bottom: 16 },
      });
    }
  }

  function drawOverviewMap(ctx, region) {
    return drawBaseMap(ctx, region, {
      cols: DATA.base.cols,
      rows: DATA.base.rows,
      start: DATA.base.start,
      goal: DATA.base.goal,
      obstacles: DATA.base.obstacles,
      settled: DATA.base.selected,
      open: DATA.base.target_selection.open,
      path: DATA.base.path,
      showAxes: false,
      showOpenG: false,
      showSettledG: false,
      showBadges: true,
      showGoalRing: true,
      margins: { left: 20, right: 20, top: 18, bottom: 18 },
    });
  }

  function prepareCanvas(canvas) {
    const rect = canvas.getBoundingClientRect();
    const width = Math.max(1, Math.round(rect.width));
    const height = Math.max(1, Math.round(rect.height));
    const dpr = window.devicePixelRatio || 1;
    const pixelWidth = Math.round(width * dpr);
    const pixelHeight = Math.round(height * dpr);
    if (canvas.width !== pixelWidth || canvas.height !== pixelHeight) {
      canvas.width = pixelWidth;
      canvas.height = pixelHeight;
    }
    const ctx = canvas.getContext("2d");
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.clearRect(0, 0, width, height);
    ctx.lineJoin = "round";
    ctx.lineCap = "round";
    return { ctx, width, height, dpr };
  }

  window.DijkstraDraw = {
    C,
    prepareCanvas,
    cellAtPoint,
    drawBaseMap,
    drawRouteExample,
    drawMiniGraph,
    drawComparison,
    drawOverviewMap,
  };
})();
