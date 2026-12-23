/* Canvas drawing helpers for the A* lesson wireframe. */
(() => {
  "use strict";

  const DATA = window.ASTAR_WIREFRAME;
  const FONT = '"Noto Sans SC", "PingFang SC", "Microsoft YaHei", "WenQuanYi Micro Hei", system-ui, sans-serif';
  const MONO = "ui-monospace, SFMono-Regular, Menlo, Consolas, monospace";

  const C = {
    ink: "#14213d",
    inkSoft: "#4b5563",
    muted: "#8792a2",
    grid: "#dbe3ee",
    cell: "#ffffff",
    obstacle: "#334155",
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
    suboptPath: "#c2410c",
    routeA: "#c2410c",
    routeB: "#0f766e",
    gLine: "#0f766e",
    hLine: "#d97706",
    candidate: "#b45309",
    invalid: "#b42318",
    graphEdge: "#9aa7b8",
    good: "#047857",
  };

  const keyOf = (cell) => `${cell[0]},${cell[1]}`;
  const itemCell = (item) => (Array.isArray(item) ? item : item.cell);
  const fmt3 = (value) => Number(value).toFixed(3);
  const fmt1 = (value) => Number(value).toFixed(1);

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
    const m = Object.assign({ left: 44, right: 20, top: 20, bottom: 38 }, margins);
    const availW = Math.max(10, region.w - m.left - m.right);
    const availH = Math.max(10, region.h - m.top - m.bottom);
    const cell = Math.max(16, Math.min(availW / cols, availH / rows));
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
    if (!layout) return null;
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
    const radius = Math.min(9.5, Math.max(6.5, layout.cell * 0.17));
    const cx = rect.x + radius + 4;
    const cy = rect.y + radius + 4;
    ctx.save();
    ctx.beginPath();
    ctx.arc(cx, cy, radius, 0, Math.PI * 2);
    ctx.fillStyle = color;
    ctx.fill();
    ctx.fillStyle = "#ffffff";
    ctx.font = `700 ${Math.max(8, radius * 1.08)}px ${FONT}`;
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
      ctx.fillText(String(col), x, layout.top + layout.height + 16);
    }
    ctx.textAlign = "right";
    for (let row = 0; row < layout.rows; row += 1) {
      const y = layout.top + (layout.rows - 1 - row + 0.5) * layout.cell;
      ctx.fillText(String(row), layout.left - 11, y + 1);
    }
    ctx.restore();
  }

  function drawPolyline(ctx, layout, cells, options = {}) {
    if (!cells || cells.length < 2) return;
    const points = cells.map((cell) => cellCenter(layout, cell));
    const color = options.color || C.path;
    const alpha = options.alpha ?? 1;
    const dash = options.dash || [];
    const halo = options.halo ?? true;
    ctx.save();
    ctx.globalAlpha = alpha;
    ctx.lineJoin = "round";
    ctx.lineCap = "round";

    if (halo) {
      ctx.beginPath();
      points.forEach((p, idx) => {
        if (idx === 0) ctx.moveTo(p.x, p.y);
        else ctx.lineTo(p.x, p.y);
      });
      ctx.strokeStyle = "rgba(255, 255, 255, 0.92)";
      ctx.lineWidth = Math.max(6, layout.cell * 0.16);
      ctx.stroke();
    }

    ctx.beginPath();
    ctx.setLineDash(dash);
    points.forEach((p, idx) => {
      if (idx === 0) ctx.moveTo(p.x, p.y);
      else ctx.lineTo(p.x, p.y);
    });
    ctx.strokeStyle = color;
    ctx.lineWidth = options.width ?? Math.max(3.2, layout.cell * 0.082);
    ctx.stroke();

    if (options.dots !== false) {
      ctx.setLineDash([]);
      ctx.fillStyle = color;
      points.forEach((p) => {
        ctx.beginPath();
        ctx.arc(p.x, p.y, Math.max(2.6, layout.cell * 0.052), 0, Math.PI * 2);
        ctx.fill();
      });
    }
    ctx.restore();
  }

  function drawRing(ctx, layout, cell, color, options = {}) {
    const rect = cellRect(layout, cell);
    const inset = options.inset ?? 3;
    ctx.save();
    ctx.lineWidth = options.width ?? 2.5;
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

  function drawPill(ctx, x, y, text, options = {}) {
    ctx.save();
    ctx.font = options.font || `650 11px ${MONO}`;
    const padX = options.padX ?? 12;
    const height = options.height ?? 21;
    const width = ctx.measureText(text).width + padX;
    roundRectPath(ctx, x - width / 2, y - height / 2, width, height, height / 2);
    ctx.fillStyle = options.bg || "rgba(255, 255, 255, 0.96)";
    ctx.fill();
    ctx.strokeStyle = options.border || "rgba(148, 163, 184, 0.55)";
    ctx.lineWidth = 1;
    ctx.stroke();
    ctx.fillStyle = options.color || C.ink;
    ctx.textAlign = "center";
    ctx.textBaseline = "middle";
    ctx.fillText(text, x, y + 0.5);
    ctx.restore();
  }

  /**
   * Draw an A* 2D grid with settled/open sets and optional metric labels.
   * valueMode: "none" | "f" | "f_and_gh" | "gh"
   */
  function drawBaseMap(ctx, region, options = {}) {
    const o = Object.assign(
      {
        cols: DATA.base.cols,
        rows: DATA.base.rows,
        start: DATA.base.start,
        goal: DATA.base.goal,
        obstacles: DATA.base.obstacles,
        settled: [],
        open: [],
        path: [],
        pathColor: C.path,
        extraRoutes: [],
        current: null,
        rings: [],
        labels: [],
        valueMode: "f",
        showSettledF: false,
        showAxes: true,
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
      settledMap.set(keyOf(itemCell(item)), Array.isArray(item) ? null : item);
    }
    const openMap = new Map();
    for (const item of o.open || []) {
      openMap.set(keyOf(itemCell(item)), Array.isArray(item) ? null : item);
    }
    const goalKey = o.goal ? keyOf(o.goal) : null;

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

    if (o.goal && o.showGoalRing) {
      drawRing(ctx, layout, o.goal, C.goal, { inset: 2.5, width: 2.2 });
    }

    for (const route of o.extraRoutes || []) {
      drawPolyline(ctx, layout, route.points, route);
    }

    drawPolyline(ctx, layout, o.path, { color: o.pathColor });

    for (const ring of o.rings || []) {
      drawRing(ctx, layout, ring.cell, ring.color, {
        inset: ring.inset ?? 3.5,
        width: ring.width ?? 2.4,
        dash: ring.dash,
        fill: ring.fill,
      });
    }
    if (o.current) {
      drawRing(ctx, layout, o.current, C.current, { inset: 2.5, width: 3.1 });
    }

    // Open-cell numeric labels.
    if (o.valueMode !== "none") {
      ctx.save();
      ctx.textAlign = "center";
      ctx.textBaseline = "middle";
      for (const [key, item] of openMap.entries()) {
        if (!item) continue;
        const cell = key.split(",").map(Number);
        const center = cellCenter(layout, cell);
        const w = layout.cell;

        if (o.extraRoutes && o.extraRoutes.length > 0 && w >= 52) {
          const plateW = Math.min(w - 10, 50);
          const plateH = Math.min(w - 14, 34);
          roundRectPath(ctx, center.x - plateW / 2, center.y - plateH / 2 + 1, plateW, plateH, 7);
          ctx.fillStyle = "rgba(254, 243, 199, 0.9)";
          ctx.fill();
        }

        if (o.valueMode === "f_and_gh" && w >= 56) {
          ctx.font = `750 ${Math.min(13, Math.max(10.5, w * 0.19))}px ${MONO}`;
          ctx.fillStyle = C.openText;
          ctx.fillText(fmt3(item.f), center.x, center.y - w * 0.1);

          ctx.font = `550 ${Math.min(10, Math.max(8.5, w * 0.14))}px ${MONO}`;
          ctx.fillStyle = "rgba(146, 64, 14, 0.82)";
          ctx.fillText(`${fmt1(item.g)}+${fmt1(item.h)}`, center.x, center.y + w * 0.16);
        } else if (o.valueMode === "gh" && w >= 56) {
          ctx.font = `700 ${Math.min(11.5, Math.max(9.5, w * 0.165))}px ${MONO}`;
          ctx.fillStyle = C.gLine;
          ctx.fillText(`g ${fmt3(item.g)}`, center.x, center.y - w * 0.11);

          ctx.fillStyle = C.hLine;
          ctx.fillText(`h ${fmt3(item.h)}`, center.x, center.y + w * 0.14);
        } else {
          ctx.font = `680 ${Math.min(13, Math.max(9.5, w * 0.2))}px ${MONO}`;
          ctx.fillStyle = C.openText;
          ctx.fillText(fmt3(item.f), center.x, center.y + 1);
        }
      }

      if (o.showSettledF) {
        for (const [key, item] of settledMap.entries()) {
          if (!item) continue;
          const cell = key.split(",").map(Number);
          const center = cellCenter(layout, cell);
          ctx.font = `650 ${Math.min(12, Math.max(9.5, layout.cell * 0.18))}px ${MONO}`;
          ctx.fillStyle = C.settledText;
          ctx.fillText(`g=${fmt1(item.g)}`, center.x, center.y + layout.cell * 0.18);
        }
      }
      ctx.restore();
    }

    for (const label of o.labels || []) {
      const center = cellCenter(layout, label.cell);
      drawPill(ctx, center.x, center.y + (label.dy || 0), label.text, {
        color: label.color || C.ink,
        border: label.border,
        bg: label.bg,
      });
    }

    if (o.showBadges) {
      if (o.start) drawBadge(ctx, layout, o.start, "S", C.start);
      if (o.goal) drawBadge(ctx, layout, o.goal, "G", C.goal);
    }

    if (o.showAxes) drawAxes(ctx, layout);
    return layout;
  }

  function edgeWeightText(from, to) {
    return from[0] !== to[0] && from[1] !== to[1] ? "√2" : "1";
  }

  function drawChapter1(ctx, region, state) {
    const grid = DATA.chapter1_grid;
    const rings = [];
    if (state.inspectedCell) {
      const nb = grid.neighbors.find(
        (item) => item.cell[0] === state.inspectedCell[0] && item.cell[1] === state.inspectedCell[1]
      );
      rings.push({
        cell: state.inspectedCell,
        color: nb && !nb.passable ? C.invalid : "#2563eb",
        dash: [6, 4],
        width: 2.6,
      });
    }

    const layout = drawBaseMap(ctx, region, {
      cols: grid.cols,
      rows: grid.rows,
      start: grid.start,
      goal: grid.goal,
      obstacles: grid.obstacles,
      valueMode: "none",
      rings,
      margins: { left: 46, right: 26, top: 26, bottom: 42 },
    });

    const active = state.activeRoute;
    const drawSingleRoute = (route, color, alpha, showWeights) => {
      drawPolyline(ctx, layout, route.points, { color, alpha, halo: alpha > 0.4 });
      if (showWeights) {
        for (let i = 0; i < route.points.length - 1; i += 1) {
          const a = cellCenter(layout, route.points[i]);
          const b = cellCenter(layout, route.points[i + 1]);
          const dx = b.x - a.x;
          const dy = b.y - a.y;
          const len = Math.hypot(dx, dy) || 1;
          const off = Math.max(15, layout.cell * 0.21);
          drawPill(
            ctx,
            (a.x + b.x) / 2 + (-dy / len) * off,
            (a.y + b.y) / 2 + (dx / len) * off,
            edgeWeightText(route.points[i], route.points[i + 1])
          );
        }
      }
    };

    if (!active) {
      drawSingleRoute(grid.route_a, C.routeA, 0.35, false);
      drawSingleRoute(grid.route_b, C.routeB, 0.35, false);
    } else if (active === "A") {
      drawSingleRoute(grid.route_b, C.routeB, 0.16, false);
      drawSingleRoute(grid.route_a, C.routeA, 1.0, true);
    } else if (active === "B") {
      drawSingleRoute(grid.route_a, C.routeA, 0.16, false);
      drawSingleRoute(grid.route_b, C.routeB, 1.0, true);
    }

    // If inspecting a passable neighbor of S without an active route stealing focus, show step segment.
    if (state.inspectedCell) {
      const nb = grid.neighbors.find(
        (item) => item.cell[0] === state.inspectedCell[0] && item.cell[1] === state.inspectedCell[1]
      );
      if (nb && nb.passable) {
        const sPos = cellCenter(layout, grid.start);
        const nPos = cellCenter(layout, nb.cell);
        ctx.save();
        ctx.strokeStyle = "#2563eb";
        ctx.lineWidth = 3;
        ctx.setLineDash([5, 4]);
        ctx.beginPath();
        ctx.moveTo(sPos.x, sPos.y);
        ctx.lineTo(nPos.x, nPos.y);
        ctx.stroke();
        ctx.restore();
        drawPill(
          ctx,
          (sPos.x + nPos.x) / 2,
          (sPos.y + nPos.y) / 2 - 14,
          nb.kind === "diagonal" ? "单步 √2" : "单步 1",
          { color: "#1d4ed8", border: "rgba(37,99,235,0.45)" }
        );
      }
    }

    drawBadge(ctx, layout, grid.start, "S", C.start);
    drawBadge(ctx, layout, grid.goal, "G", C.goal);
    return layout;
  }

  function shortenSegment(a, b, padStart, padEnd) {
    const dx = b.x - a.x;
    const dy = b.y - a.y;
    const len = Math.hypot(dx, dy) || 1;
    if (len <= padStart + padEnd + 4) return { start: a, end: b };
    return {
      start: { x: a.x + (dx / len) * padStart, y: a.y + (dy / len) * padStart },
      end: { x: b.x - (dx / len) * padEnd, y: b.y - (dy / len) * padEnd },
    };
  }

  function drawGHOverlay(ctx, layout, start, goal, item) {
    if (!item) return;
    const sCenter = cellCenter(layout, start);
    const nCenter = cellCenter(layout, item.cell);
    const gCenter = cellCenter(layout, goal);

    const padNode = Math.min(24, layout.cell * 0.34);
    const segG = shortenSegment(sCenter, nCenter, 12, padNode);
    const segH = shortenSegment(nCenter, gCenter, padNode, 14);

    // Walked g segment (solid teal)
    ctx.save();
    ctx.strokeStyle = "rgba(255,255,255,0.92)";
    ctx.lineWidth = 6.5;
    ctx.beginPath();
    ctx.moveTo(segG.start.x, segG.start.y);
    ctx.lineTo(segG.end.x, segG.end.y);
    ctx.stroke();

    ctx.strokeStyle = C.gLine;
    ctx.lineWidth = 3.4;
    ctx.beginPath();
    ctx.moveTo(segG.start.x, segG.start.y);
    ctx.lineTo(segG.end.x, segG.end.y);
    ctx.stroke();

    // Straight-line h segment to goal (dashed amber)
    ctx.strokeStyle = "rgba(255,255,255,0.85)";
    ctx.lineWidth = 5.5;
    ctx.setLineDash([7, 5]);
    ctx.beginPath();
    ctx.moveTo(segH.start.x, segH.start.y);
    ctx.lineTo(segH.end.x, segH.end.y);
    ctx.stroke();

    ctx.strokeStyle = C.hLine;
    ctx.lineWidth = 2.8;
    ctx.beginPath();
    ctx.moveTo(segH.start.x, segH.start.y);
    ctx.lineTo(segH.end.x, segH.end.y);
    ctx.stroke();
    ctx.restore();

    const gMidX = (sCenter.x + nCenter.x) / 2;
    const gMidY = (sCenter.y + nCenter.y) / 2;
    const gOffsetY = item.cell[1] <= start[1] ? 26 : -24;
    drawPill(ctx, gMidX, gMidY + gOffsetY, `g = ${fmt3(item.g)}`, {
      color: "#0f766e",
      border: "rgba(15,118,110,0.45)",
      bg: "#f0fdfa",
    });
    drawPill(
      ctx,
      (nCenter.x + gCenter.x) / 2 + 8,
      (nCenter.y + gCenter.y) / 2 - 14,
      `h = ${fmt3(item.h)}`,
      { color: "#92400e", border: "rgba(217,119,6,0.5)", bg: "#fffbeb" }
    );

    drawBadge(ctx, layout, start, "S", C.start);
    drawBadge(ctx, layout, goal, "G", C.goal);
  }

  function drawGraphEdge(ctx, a, b, options = {}) {
    const { color = C.graphEdge, width = 2.8, dash = [], alpha = 1, arrow = false } = options;
    const angle = Math.atan2(b.y - a.y, b.x - a.x);
    const rFrom = options.fromRadius ?? 34;
    const rTo = options.toRadius ?? 34;
    const sx = a.x + Math.cos(angle) * rFrom;
    const sy = a.y + Math.sin(angle) * rFrom;
    const ex = b.x - Math.cos(angle) * rTo;
    const ey = b.y - Math.sin(angle) * rTo;

    ctx.save();
    ctx.globalAlpha = alpha;
    ctx.strokeStyle = color;
    ctx.fillStyle = color;
    ctx.lineWidth = width;
    ctx.lineCap = "round";
    ctx.setLineDash(dash);
    ctx.beginPath();
    ctx.moveTo(sx, sy);
    ctx.lineTo(ex, ey);
    ctx.stroke();

    if (arrow) {
      const head = 9;
      ctx.setLineDash([]);
      ctx.beginPath();
      ctx.moveTo(ex, ey);
      ctx.lineTo(ex - head * Math.cos(angle - Math.PI / 7), ey - head * Math.sin(angle - Math.PI / 7));
      ctx.lineTo(ex - head * Math.cos(angle + Math.PI / 7), ey - head * Math.sin(angle + Math.PI / 7));
      ctx.closePath();
      ctx.fill();
    }
    ctx.restore();
  }

  function drawGoalMiniGraph(ctx, region, options = {}) {
    const popped = Boolean(options.popped);
    const graph = DATA.goal_mini_graph;
    const w = region.w;
    const h = region.h;
    const radius = Math.min(35, Math.max(26, Math.min(w, h) * 0.068));

    const pos = {
      S: { x: region.x + w * 0.14, y: region.y + h * 0.52 },
      A: { x: region.x + w * 0.48, y: region.y + h * 0.24 },
      B: { x: region.x + w * 0.48, y: region.y + h * 0.78 },
      G: { x: region.x + w * 0.84, y: region.y + h * 0.52 },
    };

    // S -> A
    drawGraphEdge(ctx, pos.S, pos.A, {
      color: C.graphEdge,
      width: 2.8,
      alpha: popped ? 0.4 : 0.9,
      fromRadius: radius + 4,
      toRadius: radius + 4,
    });
    drawPill(ctx, (pos.S.x + pos.A.x) / 2 - 10, (pos.S.y + pos.A.y) / 2 - 12, "边权 1");

    // S -> B
    drawGraphEdge(ctx, pos.S, pos.B, {
      color: popped ? C.path : C.graphEdge,
      width: popped ? 3.5 : 2.8,
      arrow: popped,
      fromRadius: radius + 4,
      toRadius: radius + 4,
    });
    drawPill(ctx, (pos.S.x + pos.B.x) / 2 - 10, (pos.S.y + pos.B.y) / 2 + 14, "边权 2");

    // A -> G (initially discovered costly route = 4)
    drawGraphEdge(ctx, pos.A, pos.G, {
      color: popped ? C.graphEdge : C.candidate,
      width: popped ? 2.2 : 3.0,
      dash: popped ? [5, 5] : [],
      alpha: popped ? 0.3 : 0.95,
      arrow: !popped,
      fromRadius: radius + 4,
      toRadius: radius + 4,
    });
    drawPill(ctx, (pos.A.x + pos.G.x) / 2 + 12, (pos.A.y + pos.G.y) / 2 - 12, "慢路 4");

    // B -> G (cheaper edge = 1)
    drawGraphEdge(ctx, pos.B, pos.G, {
      color: popped ? C.path : C.graphEdge,
      width: popped ? 3.6 : 2.4,
      dash: popped ? [] : [6, 5],
      alpha: popped ? 1 : 0.75,
      arrow: popped,
      fromRadius: radius + 4,
      toRadius: radius + 4,
    });
    drawPill(ctx, (pos.B.x + pos.G.x) / 2 + 12, (pos.B.y + pos.G.y) / 2 + 14, "快路 1");

    const nodes = [
      {
        id: "S",
        fill: C.settledFill,
        stroke: C.settledStroke,
        color: C.settledText,
        topTag: "h = 2.0",
        pill: "g=0.0 · f=2.0",
        current: false,
      },
      {
        id: "A",
        fill: C.settledFill,
        stroke: C.settledStroke,
        color: C.settledText,
        topTag: "h = 1.0",
        pill: "g=1.0 · f=2.0",
        current: !popped,
      },
      {
        id: "B",
        fill: popped ? C.settledFill : C.openFill,
        stroke: popped ? C.settledStroke : C.openStroke,
        color: popped ? C.settledText : C.openText,
        topTag: "h = 1.0",
        pill: "g=2.0 · f=3.0",
        current: false,
      },
      {
        id: "G",
        fill: popped ? C.settledFill : C.openFill,
        stroke: popped ? C.goal : C.openStroke,
        color: popped ? C.goal : C.openText,
        topTag: "h = 0.0",
        pill: popped ? "g=3.0 · f=3.0" : "g=5.0 · f=5.0",
        current: popped,
      },
    ];

    for (const n of nodes) {
      const p = pos[n.id];
      ctx.save();
      ctx.beginPath();
      ctx.arc(p.x, p.y, radius, 0, Math.PI * 2);
      ctx.fillStyle = n.fill;
      ctx.fill();
      ctx.lineWidth = n.current ? 3.2 : 2.2;
      ctx.strokeStyle = n.current ? C.current : n.stroke;
      ctx.stroke();

      if (n.current) {
        ctx.beginPath();
        ctx.arc(p.x, p.y, radius + 6, 0, Math.PI * 2);
        ctx.strokeStyle = C.current;
        ctx.lineWidth = 2;
        ctx.setLineDash([5, 4]);
        ctx.stroke();
      }

      ctx.fillStyle = n.color;
      ctx.font = `750 18px ${FONT}`;
      ctx.textAlign = "center";
      ctx.textBaseline = "middle";
      ctx.fillText(n.id, p.x, p.y + 1);

      ctx.font = `600 11px ${MONO}`;
      ctx.fillStyle = C.muted;
      ctx.fillText(n.topTag, p.x, p.y - radius - 12);
      ctx.restore();

      drawPill(ctx, p.x, p.y + radius + 18, n.pill, {
        bg: n.id === "G" && popped ? "#ecfdf5" : "rgba(255,255,255,0.98)",
        border: n.id === "G" && popped ? "rgba(4,120,87,0.45)" : "rgba(148,163,184,0.55)",
        color: n.id === "G" && popped ? C.good : C.inkSoft,
      });
    }

    if (!popped) {
      drawPill(
        ctx,
        region.x + w * 0.5,
        region.y + 22,
        "刚展开 A：终点 G 已进入开放集(f=5.0)，但 B 的 f=3.0 更小",
        { bg: "#fffbeb", border: "rgba(217,119,6,0.45)", color: "#92400e", font: `600 11.5px ${FONT}` }
      );
    } else {
      drawPill(
        ctx,
        region.x + w * 0.5,
        region.y + 22,
        "继续弹出 B(f=3.0) 后：G 被更新为 3.0 并作为最小 f 弹出！",
        { bg: "#ecfdf5", border: "rgba(4,120,87,0.45)", color: "#047857", font: `600 11.5px ${FONT}` }
      );
    }
  }

  function drawWeightComparison(ctx, region, options = {}) {
    const revealed = Boolean(options.revealed);
    const activeKey = options.activeKey || "w1";
    const runs = DATA.weight_experiments;
    const gap = Math.max(12, region.w * 0.022);
    const colW = (region.w - gap * 2) / 3;

    runs.forEach((run, idx) => {
      const x = region.x + idx * (colW + gap);
      const isHiddenRun = run.key === "w25" && !revealed;
      const isFocused = revealed && activeKey === run.key;

      ctx.save();
      roundRectPath(ctx, x + 1, region.y + 4, colW - 2, region.h - 8, 14);
      ctx.fillStyle = isFocused ? "rgba(15, 118, 110, 0.035)" : "rgba(248, 250, 252, 0.7)";
      ctx.fill();
      ctx.strokeStyle = isFocused
        ? run.optimal
          ? "rgba(15, 118, 110, 0.45)"
          : "rgba(194, 65, 12, 0.5)"
        : "rgba(203, 213, 225, 0.7)";
      ctx.lineWidth = isFocused ? 1.8 : 1;
      ctx.stroke();

      ctx.textAlign = "left";
      ctx.textBaseline = "middle";
      ctx.fillStyle = C.ink;
      ctx.font = `750 15px ${MONO}`;
      ctx.fillText(run.title, x + 12, region.y + 24);

      ctx.fillStyle = run.is_default ? "#0f766e" : C.muted;
      ctx.font = `600 11px ${FONT}`;
      ctx.fillText(run.is_default ? "仓库默认" : "教学变体", x + colW - 62, region.y + 24);

      ctx.fillStyle = isHiddenRun ? C.candidate : run.optimal ? C.inkSoft : C.suboptPath;
      ctx.font = `600 11.5px ${FONT}`;
      const subText = isHiddenRun
        ? "先在右侧完成预测"
        : `选中 ${run.selected_count} 格 · 代价 ${fmt3(run.path_cost)}`;
      ctx.fillText(subText, x + 12, region.y + 44);
      ctx.restore();

      const mapRegion = { x, y: region.y + 54, w: colW, h: region.h - 62 };
      const rings = [];
      if (!isHiddenRun && run.key === "w25" && run.blocked_optimal_entry) {
        rings.push({
          cell: run.blocked_optimal_entry.cell,
          color: C.candidate,
          dash: [4, 3],
          width: 2,
        });
      }

      const layout = drawBaseMap(ctx, mapRegion, {
        cols: DATA.base.cols,
        rows: DATA.base.rows,
        start: DATA.base.start,
        goal: DATA.base.goal,
        obstacles: DATA.base.obstacles,
        settled: isHiddenRun ? [] : run.selected,
        open: !isHiddenRun && run.key === "w25" ? [run.blocked_optimal_entry] : [],
        path: isHiddenRun ? [] : run.path,
        pathColor: run.optimal ? C.path : C.suboptPath,
        rings,
        valueMode: "none",
        showAxes: false,
        showBadges: true,
        showGoalRing: true,
        margins: { left: 10, right: 10, top: 8, bottom: 10 },
      });

      if (isHiddenRun) {
        drawPill(
          ctx,
          layout.left + layout.width / 2,
          layout.top + layout.height / 2,
          "预测后揭晓 w = 2.5",
          { bg: "#fffbeb", border: "rgba(217,119,6,0.5)", color: "#92400e", font: `650 11.5px ${FONT}` }
        );
      }
    });
  }

  function drawOverviewMap(ctx, region) {
    return drawBaseMap(ctx, region, {
      cols: DATA.base.cols,
      rows: DATA.base.rows,
      start: DATA.base.start,
      goal: DATA.base.goal,
      obstacles: DATA.base.obstacles,
      settled: DATA.base.goal_popped.settled_with_goal,
      open: DATA.base.goal_popped.open_remaining,
      path: DATA.base.path,
      valueMode: "none",
      showAxes: false,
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

  window.AStarDraw = {
    C,
    prepareCanvas,
    cellAtPoint,
    drawBaseMap,
    drawChapter1,
    drawGHOverlay,
    drawGoalMiniGraph,
    drawWeightComparison,
    drawOverviewMap,
  };
})();
