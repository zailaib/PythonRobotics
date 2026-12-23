/* Continuous 2D space, random tree edges, collision markers, and hit-testing for RRT wireframe. */
(() => {
  "use strict";

  const DATA = window.RRT_WIREFRAME;
  const SCENE = DATA.scene;
  const FONT = '"Noto Sans SC", "PingFang SC", "Microsoft YaHei", "WenQuanYi Micro Hei", system-ui, sans-serif';
  const MONO = "ui-monospace, SFMono-Regular, Menlo, Consolas, monospace";

  const C = {
    ink: "#14213d",
    inkSoft: "#475569",
    muted: "#8792a2",
    grid: "#e6edf5",
    tree: "#0f766e",
    treeFaint: "rgba(15, 118, 110, 0.28)",
    sample: "#6d28d9",
    goalRing: "#1d4ed8",
    path: "#d97706",
    altPath: "#1d4ed8",
    refShort: "#475569",
    reject: "#b42318",
    obsFill: "rgba(71, 85, 105, 0.17)",
    obsStroke: "#475569",
    start: "#0f766e",
    goal: "#b45309",
  };

  let ch2HitTargets = [];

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

  function createWorldView(region, bounds = { xMin: 0, xMax: 15, yMin: 0, yMax: 16.2 }, margins = {}) {
    const m = Object.assign({ left: 38, right: 20, top: 18, bottom: 28 }, margins);
    const availW = Math.max(20, region.w - m.left - m.right);
    const availH = Math.max(20, region.h - m.top - m.bottom);
    const spanX = bounds.xMax - bounds.xMin;
    const spanY = bounds.yMax - bounds.yMin;
    const scale = Math.min(availW / spanX, availH / spanY);
    const plotW = spanX * scale;
    const plotH = spanY * scale;
    const left = region.x + m.left + (availW - plotW) / 2;
    const top = region.y + m.top + (availH - plotH) / 2;

    return {
      left,
      top,
      width: plotW,
      height: plotH,
      scale,
      bounds,
      toX: (wx) => left + (wx - bounds.xMin) * scale,
      toY: (wy) => top + (bounds.yMax - wy) * scale,
      toPt: (pt) => ({
        x: left + (pt[0] - bounds.xMin) * scale,
        y: top + (bounds.yMax - pt[1]) * scale,
      }),
    };
  }

  function drawWorldGrid(ctx, view, step = 3) {
    const { bounds, left, top, width, height } = view;
    ctx.save();
    ctx.fillStyle = "#fbfdff";
    ctx.fillRect(left, top, width, height);

    ctx.beginPath();
    ctx.rect(left, top, width, height);
    ctx.clip();

    for (let gx = Math.ceil(bounds.xMin / step) * step; gx <= bounds.xMax + 1e-6; gx += step) {
      const px = view.toX(gx);
      ctx.strokeStyle = C.grid;
      ctx.lineWidth = 1;
      ctx.beginPath();
      ctx.moveTo(px, top);
      ctx.lineTo(px, top + height);
      ctx.stroke();
    }

    for (let gy = Math.ceil(bounds.yMin / step) * step; gy <= 15 + 1e-6; gy += step) {
      const py = view.toY(gy);
      ctx.strokeStyle = C.grid;
      ctx.lineWidth = 1;
      ctx.beginPath();
      ctx.moveTo(left, py);
      ctx.lineTo(left + width, py);
      ctx.stroke();
    }
    ctx.restore();

    ctx.save();
    ctx.strokeStyle = "#cbd6e4";
    ctx.lineWidth = 1.2;
    ctx.strokeRect(left + 0.5, top + 0.5, width - 1, height - 1);

    ctx.fillStyle = C.muted;
    ctx.font = `500 10.5px ${MONO}`;
    ctx.textAlign = "center";
    ctx.textBaseline = "top";
    for (let gx = Math.ceil(bounds.xMin / step) * step; gx <= bounds.xMax + 1e-6; gx += step) {
      ctx.fillText(`${gx}m`, view.toX(gx), top + height + 6);
    }
    ctx.textAlign = "right";
    ctx.textBaseline = "middle";
    for (let gy = Math.ceil(bounds.yMin / step) * step; gy <= 15 + 1e-6; gy += step) {
      ctx.fillText(`${gy}`, left - 7, view.toY(gy));
    }
    ctx.restore();
  }

  function drawPill(ctx, x, y, text, options = {}) {
    ctx.save();
    ctx.font = options.font || `650 11px ${MONO}`;
    const padX = options.padX ?? 12;
    const height = options.height ?? 21;
    const width = ctx.measureText(text).width + padX;
    const dpr = window.devicePixelRatio || 1;
    const maxW = ctx.canvas.width / dpr;
    const maxH = ctx.canvas.height / dpr;
    const cx = Math.min(maxW - width / 2 - 8, Math.max(width / 2 + 8, x));
    const cy = Math.min(maxH - height / 2 - 8, Math.max(height / 2 + 8, y));
    roundRectPath(ctx, cx - width / 2, cy - height / 2, width, height, height / 2);
    ctx.fillStyle = options.bg || "rgba(255, 255, 255, 0.95)";
    ctx.fill();
    ctx.strokeStyle = options.border || "rgba(148, 163, 184, 0.55)";
    ctx.lineWidth = 1;
    ctx.stroke();
    ctx.fillStyle = options.color || C.ink;
    ctx.textAlign = "center";
    ctx.textBaseline = "middle";
    ctx.fillText(text, cx, cy + 0.5);
    ctx.restore();
  }

  function drawObstacles(ctx, view, highlightId = null) {
    ctx.save();
    ctx.beginPath();
    ctx.rect(view.left, view.top, view.width, view.height);
    ctx.clip();

    SCENE.obstacles.forEach((obs) => {
      const c = view.toPt([obs.x, obs.y]);
      const r = obs.r * view.scale;
      const isHit = highlightId === obs.id;
      ctx.beginPath();
      ctx.arc(c.x, c.y, r, 0, Math.PI * 2);
      ctx.fillStyle = isHit ? "rgba(180, 35, 24, 0.22)" : C.obsFill;
      ctx.fill();
      ctx.lineWidth = isHit ? 2.2 : 1.5;
      ctx.strokeStyle = isHit ? C.reject : C.obsStroke;
      ctx.stroke();
    });
    ctx.restore();
  }

  function drawGoalRegion(ctx, view, expandDis = 3.0, options = {}) {
    const g = view.toPt(SCENE.goal);
    const rad = expandDis * view.scale;
    ctx.save();
    ctx.beginPath();
    ctx.rect(view.left, view.top, view.width, view.height);
    ctx.clip();

    ctx.beginPath();
    ctx.arc(g.x, g.y, rad, 0, Math.PI * 2);
    ctx.fillStyle = options.fill || "rgba(29, 78, 216, 0.055)";
    ctx.fill();
    ctx.setLineDash([6, 4]);
    ctx.lineWidth = options.width || 1.7;
    ctx.strokeStyle = options.stroke || "rgba(29, 78, 216, 0.65)";
    ctx.stroke();
    ctx.restore();
  }

  function drawStartGoalMarkers(ctx, view) {
    const s = view.toPt(SCENE.start);
    const g = view.toPt(SCENE.goal);

    // Start badge S
    ctx.save();
    roundRectPath(ctx, s.x - 10, s.y - 10, 20, 20, 6);
    ctx.fillStyle = C.start;
    ctx.fill();
    ctx.lineWidth = 2;
    ctx.strokeStyle = "#fff";
    ctx.stroke();
    ctx.fillStyle = "#fff";
    ctx.font = `800 11px ${FONT}`;
    ctx.textAlign = "center";
    ctx.textBaseline = "middle";
    ctx.fillText("S", s.x, s.y + 0.5);

    // Goal badge G
    ctx.beginPath();
    ctx.arc(g.x, g.y, 10.5, 0, Math.PI * 2);
    ctx.fillStyle = C.goal;
    ctx.fill();
    ctx.lineWidth = 2.2;
    ctx.strokeStyle = "#fff";
    ctx.stroke();
    ctx.fillStyle = "#fff";
    ctx.fillText("G", g.x, g.y + 0.5);
    ctx.restore();
  }

  function drawSampleDiamond(ctx, view, pt, label = "") {
    const p = view.toPt(pt);
    const sz = 7.5;
    ctx.save();
    ctx.beginPath();
    ctx.moveTo(p.x, p.y - sz);
    ctx.lineTo(p.x + sz, p.y);
    ctx.lineTo(p.x, p.y + sz);
    ctx.lineTo(p.x - sz, p.y);
    ctx.closePath();
    ctx.fillStyle = C.sample;
    ctx.fill();
    ctx.lineWidth = 2;
    ctx.strokeStyle = "#fff";
    ctx.stroke();
    ctx.restore();

    if (label) {
      drawPill(ctx, p.x, p.y - 20, label, {
        color: C.sample,
        border: "rgba(109, 40, 217, 0.45)",
        bg: "#f5f3ff",
      });
    }
  }

  function drawCollisionCross(ctx, view, pt, size = 6.5) {
    const p = view.toPt(pt);
    ctx.save();
    ctx.beginPath();
    ctx.arc(p.x, p.y, size + 2.5, 0, Math.PI * 2);
    ctx.fillStyle = "rgba(255, 241, 240, 0.92)";
    ctx.fill();

    ctx.strokeStyle = C.reject;
    ctx.lineWidth = 2.6;
    ctx.lineCap = "round";
    ctx.beginPath();
    ctx.moveTo(p.x - size, p.y - size);
    ctx.lineTo(p.x + size, p.y + size);
    ctx.moveTo(p.x + size, p.y - size);
    ctx.lineTo(p.x - size, p.y + size);
    ctx.stroke();
    ctx.restore();
  }

  function drawTree(ctx, view, nodes, options = {}) {
    const edgeColor = options.edgeColor || C.tree;
    const nodeColor = options.nodeColor || C.tree;
    const edgeWidth = options.edgeWidth ?? 2.1;
    const nodeRadius = options.nodeRadius ?? 3.6;

    ctx.save();
    ctx.beginPath();
    ctx.rect(view.left, view.top, view.width, view.height);
    ctx.clip();

    ctx.strokeStyle = edgeColor;
    ctx.lineWidth = edgeWidth;
    ctx.beginPath();
    nodes.forEach((nd) => {
      if (nd.parent === null || nd.parent === undefined) return;
      const par = nodes[nd.parent];
      if (!par) return;
      const a = view.toPt([par.x, par.y]);
      const b = view.toPt([nd.x, nd.y]);
      ctx.moveTo(a.x, a.y);
      ctx.lineTo(b.x, b.y);
    });
    ctx.stroke();

    nodes.forEach((nd) => {
      if (nd.id === 0) return;
      const p = view.toPt([nd.x, nd.y]);
      ctx.beginPath();
      ctx.arc(p.x, p.y, nodeRadius, 0, Math.PI * 2);
      ctx.fillStyle = nodeColor;
      ctx.fill();
      ctx.lineWidth = 1.2;
      ctx.strokeStyle = "#fff";
      ctx.stroke();
    });
    ctx.restore();
  }

  function drawPolylineWorld(ctx, view, pts, options = {}) {
    if (!pts || pts.length < 2) return;
    ctx.save();
    ctx.beginPath();
    ctx.rect(view.left, view.top, view.width, view.height);
    ctx.clip();

    if (options.halo) {
      ctx.beginPath();
      pts.forEach((pt, idx) => {
        const p = view.toPt(pt);
        if (idx === 0) ctx.moveTo(p.x, p.y);
        else ctx.lineTo(p.x, p.y);
      });
      ctx.strokeStyle = "rgba(255, 255, 255, 0.92)";
      ctx.lineWidth = (options.width || 3.4) + 3.5;
      ctx.stroke();
    }

    ctx.beginPath();
    ctx.setLineDash(options.dash || []);
    pts.forEach((pt, idx) => {
      const p = view.toPt(pt);
      if (idx === 0) ctx.moveTo(p.x, p.y);
      else ctx.lineTo(p.x, p.y);
    });
    ctx.strokeStyle = options.color || C.path;
    ctx.lineWidth = options.width || 3.4;
    ctx.stroke();
    ctx.restore();
  }

  function drawArrowWorld(ctx, view, fromPt, toPt, color, width = 2.6, dash = []) {
    const a = view.toPt(fromPt);
    const b = view.toPt(toPt);
    const angle = Math.atan2(b.y - a.y, b.x - a.x);
    const len = Math.hypot(b.x - a.x, b.y - a.y);
    if (len < 3) return;
    ctx.save();
    ctx.strokeStyle = color;
    ctx.fillStyle = color;
    ctx.lineWidth = width;
    ctx.setLineDash(dash);
    ctx.beginPath();
    ctx.moveTo(a.x, a.y);
    ctx.lineTo(b.x, b.y);
    ctx.stroke();

    const head = Math.min(9, len * 0.42);
    ctx.setLineDash([]);
    ctx.beginPath();
    ctx.moveTo(b.x, b.y);
    ctx.lineTo(b.x - head * Math.cos(angle - Math.PI / 7), b.y - head * Math.sin(angle - Math.PI / 7));
    ctx.lineTo(b.x - head * Math.cos(angle + Math.PI / 7), b.y - head * Math.sin(angle + Math.PI / 7));
    ctx.closePath();
    ctx.fill();
    ctx.restore();
  }

  /* ---------- Chapter Renderers ---------- */

  function drawOverview(ctx, region) {
    ch2HitTargets = [];
    const baseRun = DATA.chapter3_seeds[0].run;
    const view = createWorldView(region, { xMin: 0, xMax: 15, yMin: 0, yMax: 15 }, {
      left: 34,
      right: 16,
      top: 14,
      bottom: 24,
    });
    drawWorldGrid(ctx, view, 3);
    drawObstacles(ctx, view);
    drawGoalRegion(ctx, view, 3.0);
    drawTree(ctx, view, baseRun.nodes, { edgeWidth: 1.8, nodeRadius: 3.2 });
    drawPolylineWorld(ctx, view, baseRun.path, { color: C.path, width: 3.6, halo: true });
    drawStartGoalMarkers(ctx, view);
  }

  function drawChapter1(ctx, region, state) {
    ch2HitTargets = [];
    const view = createWorldView(region);
    drawWorldGrid(ctx, view, 3);

    const ch1 = DATA.chapter1_motivation;
    const baseRun = DATA.chapter3_seeds[0].run;

    if (state.spaceMode === "coarse") {
      const cg = ch1.coarse_grid;
      const cellPx = cg.resolution * view.scale;
      ctx.save();
      ctx.beginPath();
      ctx.rect(view.left, view.top, view.width, view.height);
      ctx.clip();

      cg.occupied.forEach(([c, r]) => {
        const x = view.toX(c * cg.resolution);
        const y = view.toY((r + 1) * cg.resolution);
        ctx.fillStyle = "rgba(180, 35, 24, 0.17)";
        ctx.fillRect(x, y, cellPx, cellPx);
      });

      const y15 = view.toY(15);
      ctx.strokeStyle = "rgba(71, 85, 105, 0.45)";
      ctx.lineWidth = 1.1;
      for (let i = 0; i <= cg.cols; i++) {
        const px = view.toX(i * cg.resolution);
        ctx.beginPath();
        ctx.moveTo(px, y15);
        ctx.lineTo(px, view.top + view.height);
        ctx.stroke();
      }
      for (let j = 0; j <= cg.rows; j++) {
        const py = view.toY(j * cg.resolution);
        ctx.beginPath();
        ctx.moveTo(view.left, py);
        ctx.lineTo(view.left + view.width, py);
        ctx.stroke();
      }
      ctx.restore();

      drawObstacles(ctx, view);
      drawStartGoalMarkers(ctx, view);
      drawPill(
        ctx,
        view.left + view.width / 2,
        view.top + 22,
        `粗栅格 6×6 = 36 格：23 格擦碰障碍被封死 → 上下通道全断（误判无解）`,
        { color: C.reject, border: "rgba(180, 35, 24, 0.45)", bg: "#fff1f0" }
      );
      return;
    }

    if (state.spaceMode === "fine") {
      const fg = ch1.fine_grid;
      ctx.save();
      ctx.beginPath();
      ctx.rect(view.left, view.top, view.width, view.height);
      ctx.clip();
      const y15 = view.toY(15);
      ctx.strokeStyle = "rgba(29, 78, 216, 0.16)";
      ctx.lineWidth = 0.7;
      for (let i = 0; i <= fg.cols; i++) {
        const px = view.toX(i * fg.resolution);
        ctx.beginPath();
        ctx.moveTo(px, y15);
        ctx.lineTo(px, view.top + view.height);
        ctx.stroke();
      }
      for (let j = 0; j <= fg.rows; j++) {
        const py = view.toY(j * fg.resolution);
        ctx.beginPath();
        ctx.moveTo(view.left, py);
        ctx.lineTo(view.left + view.width, py);
        ctx.stroke();
      }
      ctx.restore();

      drawObstacles(ctx, view);
      drawPolylineWorld(ctx, view, DATA.chapter5_path.shortest_reference.points, {
        color: C.altPath,
        width: 2.8,
        dash: [5, 4],
      });
      drawStartGoalMarkers(ctx, view);
      drawPill(
        ctx,
        view.left + view.width / 2,
        view.top + 22,
        `细栅格 60×60 = 3,600 格（若升到 6 维机械臂则是 60⁶ ≈ 466.6 亿格！）`,
        { color: C.goalRing, border: "rgba(29, 78, 216, 0.4)", bg: "#eff6ff" }
      );
      return;
    }

    // Continuous RRT view
    drawObstacles(ctx, view);
    drawGoalRegion(ctx, view, 3.0);
    drawTree(ctx, view, baseRun.nodes, { edgeWidth: 2.1, nodeRadius: 3.8 });
    drawPolylineWorld(ctx, view, baseRun.path, { color: C.path, width: 3.6, halo: true });
    drawStartGoalMarkers(ctx, view);
    drawPill(
      ctx,
      view.left + view.width / 2,
      view.top + 22,
      `连续空间采样树：不切网格，仅抽样 42 次、长出 30 个节点即打通可行路径`,
      { color: C.tree, border: "rgba(15, 118, 110, 0.45)", bg: "#e6f5f2" }
    );
  }

  function drawChapter2(ctx, region, state) {
    const caseData =
      state.caseKey === "rejected"
        ? DATA.chapter2_single_step.rejected
        : DATA.chapter2_single_step.accepted;
    const view = createWorldView(region);
    drawWorldGrid(ctx, view, 3);

    const hitObsId =
      !caseData.safe && state.microPhase >= 3 ? caseData.collision.obstacle_index : null;
    drawObstacles(ctx, view, hitObsId);
    drawGoalRegion(ctx, view, 3.0);

    // Existing tree edges
    drawTree(ctx, view, caseData.tree_nodes, { edgeWidth: 2.4, nodeRadius: 5.5 });

    const revealed = state.caseKey === "rejected" || state.selectedNodeId !== null;
    const phase = revealed ? state.microPhase : 0;

    // If user clicked a wrong node in Case A, compare selected node vs true nearest node
    if (
      state.caseKey === "accepted" &&
      state.selectedNodeId !== null &&
      state.selectedNodeId !== caseData.nearest_id
    ) {
      const wrongNd = caseData.tree_nodes.find((n) => n.id === state.selectedNodeId);
      if (wrongNd) {
        drawPolylineWorld(ctx, view, [[wrongNd.x, wrongNd.y], caseData.sample], {
          color: C.reject,
          width: 1.8,
          dash: [4, 4],
        });
        const midW = view.toPt([
          wrongNd.x * 0.68 + caseData.sample[0] * 0.32,
          wrongNd.y * 0.68 + caseData.sample[1] * 0.32,
        ]);
        drawPill(ctx, midW.x + 34, midW.y + 6, `${wrongNd.label} 距样本 ${wrongNd.dist_to_sample.toFixed(2)}m`, {
          color: C.reject,
          border: "rgba(180,35,24,0.45)",
          bg: "#fff1f0",
        });
      }
    }

    // Phase 1+: show dashed line from nearest node to sample x_rand
    if (phase >= 1) {
      drawPolylineWorld(ctx, view, [caseData.from, caseData.sample], {
        color: C.sample,
        width: 1.8,
        dash: [5, 5],
      });
    }

    // Phase 2+: show steered finite-step segment (expand_dis = 3.0 m)
    if (phase >= 2) {
      const segColor = phase >= 4 && !caseData.safe ? C.reject : C.tree;
      const segDash = phase >= 4 && !caseData.safe ? [6, 4] : [];
      drawArrowWorld(ctx, view, caseData.from, caseData.candidate, segColor, 3.2, segDash);

      // Show expand_dis = 3.0m circle centered at nearest node in Phase 2
      if (phase === 2) {
        const nearScreen = view.toPt(caseData.from);
        ctx.save();
        ctx.beginPath();
        ctx.rect(view.left, view.top, view.width, view.height);
        ctx.clip();
        ctx.beginPath();
        ctx.arc(nearScreen.x, nearScreen.y, DATA.params.expand_dis * view.scale, 0, Math.PI * 2);
        ctx.setLineDash([4, 4]);
        ctx.strokeStyle = "rgba(15, 118, 110, 0.45)";
        ctx.lineWidth = 1.4;
        ctx.stroke();
        ctx.restore();
      }
    }

    // Phase 3+: show 0.5m discretized collision check points
    if (phase >= 3) {
      caseData.check_points.forEach((pt, idx) => {
        const p = view.toPt(pt);
        const isHitPt = !caseData.safe && caseData.collision.point_index === idx;
        ctx.save();
        ctx.beginPath();
        ctx.arc(p.x, p.y, isHitPt ? 5.2 : 3.4, 0, Math.PI * 2);
        ctx.fillStyle = isHitPt ? C.reject : "#047857";
        ctx.fill();
        ctx.lineWidth = 1.3;
        ctx.strokeStyle = "#fff";
        ctx.stroke();
        ctx.restore();
      });

      if (!caseData.safe) {
        drawCollisionCross(ctx, view, caseData.collision.point, 7);
        const cp = view.toPt(caseData.collision.point);
        drawPill(ctx, cp.x + 88, cp.y + 4, "检查点 #5 撞入障碍圆！", {
          color: C.reject,
          border: "rgba(180,35,24,0.45)",
          bg: "#fff1f0",
        });
      }
    }

    // Phase 4: highlight newly accepted node N6 if safe
    if (phase >= 4 && caseData.safe) {
      const np = view.toPt(caseData.candidate);
      ctx.save();
      ctx.beginPath();
      ctx.arc(np.x, np.y, 7.5, 0, Math.PI * 2);
      ctx.fillStyle = "#047857";
      ctx.fill();
      ctx.lineWidth = 2.2;
      ctx.strokeStyle = "#fff";
      ctx.stroke();
      ctx.restore();
      drawPill(ctx, np.x + 68, np.y - 4, "新节点 N6 入树 (迈步 3.00m)", {
        color: "#047857",
        border: "rgba(4,120,87,0.45)",
        bg: "#eaf8f1",
      });
    }

    drawStartGoalMarkers(ctx, view);
    drawSampleDiamond(
      ctx,
      view,
      caseData.sample,
      `样本 x_rand (${caseData.sample[0].toFixed(2)}, ${caseData.sample[1].toFixed(2)})`
    );

    // Draw interactive clickable badges for all current tree nodes + store hit targets
    const labelOffsets = {
      0: [-24, 18],
      1: [0, 19],
      2: [26, 18],
      3: [-26, -4],
      4: [24, -12],
      5: [-26, -15],
      6: [-28, -4],
    };

    ch2HitTargets = [];
    caseData.tree_nodes.forEach((nd) => {
      const p = view.toPt([nd.x, nd.y]);
      const isNearest = revealed && nd.id === caseData.nearest_id;
      const isWrongClick =
        state.caseKey === "accepted" &&
        state.selectedNodeId === nd.id &&
        nd.id !== caseData.nearest_id;

      if (state.caseKey === "accepted") {
        ch2HitTargets.push({ id: nd.id, x: p.x, y: p.y, r: 20 });
      }

      // Highlight ring on interactive nodes
      ctx.save();
      ctx.beginPath();
      ctx.arc(p.x, p.y, isNearest ? 11 : 9, 0, Math.PI * 2);
      ctx.lineWidth = isNearest || isWrongClick ? 2.6 : 1.6;
      ctx.strokeStyle = isNearest
        ? "#047857"
        : isWrongClick
          ? C.reject
          : state.hoveredNodeId === nd.id
            ? C.sample
            : "rgba(15, 118, 110, 0.55)";
      ctx.stroke();
      ctx.restore();

      const [ox, oy] = labelOffsets[nd.id] || [0, -18];
      drawPill(ctx, p.x + ox, p.y + oy, nd.id === 0 ? "N0(S)" : `N${nd.id}`, {
        padX: 9,
        height: 18,
        font: `700 10px ${MONO}`,
        color: isNearest ? "#047857" : isWrongClick ? C.reject : C.ink,
        bg: isNearest ? "#eaf8f1" : isWrongClick ? "#fff1f0" : "rgba(255,255,255,0.94)",
        border: isNearest
          ? "rgba(4,120,87,0.55)"
          : isWrongClick
            ? "rgba(180,35,24,0.5)"
            : "rgba(148,163,184,0.5)",
      });
    });

    if (!revealed && state.caseKey === "accepted") {
      drawPill(
        ctx,
        view.left + view.width / 2,
        view.top + 20,
        "请直接点击画布上的树节点 N0 ~ N5，预测谁离紫色样本 x_rand 最近",
        { color: C.sample, border: "rgba(109, 40, 217, 0.45)", bg: "#f5f3ff" }
      );
    }
  }

  function drawChapter3(ctx, region, state) {
    ch2HitTargets = [];
    const seedEntry =
      DATA.chapter3_seeds.find((s) => s.key === state.seedKey) || DATA.chapter3_seeds[0];
    const run = seedEntry.run;
    const totalIters = run.iterations.length;
    const count = Math.max(1, Math.min(state.iterCount, totalIters));
    const shownIters = run.iterations.slice(0, count);
    const curStep = shownIters[shownIters.length - 1];

    // Reconstruct tree nodes up to `count` iterations
    let maxNodeId = 0;
    shownIters.forEach((st) => {
      if (st.added_node_id !== null && st.added_node_id > maxNodeId) {
        maxNodeId = st.added_node_id;
      }
    });
    const visibleNodes = run.nodes.slice(0, maxNodeId + 1);

    const view = createWorldView(region);
    drawWorldGrid(ctx, view, 3);
    drawObstacles(ctx, view);
    drawGoalRegion(ctx, view, 3.0);

    // Optional rejected branches up to current step
    if (state.showRejected) {
      shownIters.forEach((st) => {
        if (!st.safe) {
          drawPolylineWorld(ctx, view, [st.from, st.candidate], {
            color: "rgba(180, 35, 24, 0.38)",
            width: 1.5,
            dash: [4, 4],
          });
          if (st.collision) {
            drawCollisionCross(ctx, view, st.collision.point, 4.2);
          }
        }
      });
    }

    drawTree(ctx, view, visibleNodes, { edgeWidth: 2.2, nodeRadius: 3.8 });

    // Highlight latest step
    if (curStep) {
      drawSampleDiamond(ctx, view, curStep.sample);
      if (curStep.safe) {
        drawArrowWorld(ctx, view, curStep.from, curStep.candidate, "#047857", 3.0);
      } else {
        drawArrowWorld(ctx, view, curStep.from, curStep.candidate, C.reject, 2.8, [5, 4]);
        if (curStep.collision) {
          drawCollisionCross(ctx, view, curStep.collision.point, 6.5);
        }
      }
    }

    // If reached end and found, draw final path!
    if (count === totalIters && run.found && run.path) {
      drawPolylineWorld(ctx, view, run.path, { color: C.path, width: 3.6, halo: true });
    }

    drawStartGoalMarkers(ctx, view);

    const statusText = curStep.safe
      ? `入树节点 N${curStep.added_node_id}`
      : `碰撞弃枝（撞上障碍 C${curStep.collision.obstacle_index}）`;
    drawPill(
      ctx,
      view.left + view.width / 2,
      view.top + 20,
      `种子 ${seedEntry.seed} · 第 ${count}/${totalIters} 次采样${curStep.is_goal_sample ? "（目标偏置）" : ""} → ${statusText}`,
      { color: C.ink, bg: "rgba(255,255,255,0.95)" }
    );
  }

  function drawChapter4(ctx, region, state) {
    ch2HitTargets = [];
    const ch4 = DATA.chapter4_goal;
    const view = createWorldView(region);
    drawWorldGrid(ctx, view, 3);

    if (state.subView === "two_step") {
      const isBlocked = state.moment === "blocked";
      const moment = isBlocked ? ch4.blocked_moment : ch4.connected_moment;
      const nodes = isBlocked ? ch4.nodes_at_blocked : ch4.nodes_at_connected;

      drawObstacles(ctx, view, isBlocked ? moment.obstacle_index : null);
      drawGoalRegion(ctx, view, 3.0, {
        fill: "rgba(29, 78, 216, 0.09)",
        stroke: C.goalRing,
        width: 2.2,
      });
      drawTree(ctx, view, nodes, { edgeWidth: 2.1, nodeRadius: 3.8 });

      // Highlight the node inside the goal circle and its direct connection attempt to G
      if (isBlocked) {
        drawArrowWorld(ctx, view, moment.node, SCENE.goal, C.reject, 3.0, [6, 4]);
        drawCollisionCross(ctx, view, moment.collision_point, 7);
        const np = view.toPt(moment.node);
        drawPill(ctx, np.x - 74, np.y - 16, `N15 距终点 ${moment.dist_to_goal.toFixed(2)}m (≤ 3.0m)`, {
          color: C.goalRing,
          bg: "#eff6ff",
        });
        const cp = view.toPt(moment.collision_point);
        drawPill(ctx, cp.x - 72, cp.y + 22, "直连尝试撞上守门障 C7！", {
          color: C.reject,
          border: "rgba(180,35,24,0.45)",
          bg: "#fff1f0",
        });
      } else {
        drawPolylineWorld(ctx, view, DATA.chapter3_seeds[0].run.path, {
          color: C.path,
          width: 3.6,
          halo: true,
        });
        drawArrowWorld(ctx, view, moment.node, SCENE.goal, "#047857", 3.2);
        const np = view.toPt(moment.node);
        drawPill(ctx, np.x - 86, np.y - 6, `N29 距终点 ${moment.dist_to_goal.toFixed(2)}m → 直连无碰撞成功！`, {
          color: "#047857",
          border: "rgba(4,120,87,0.45)",
          bg: "#eaf8f1",
        });
      }

      drawStartGoalMarkers(ctx, view);
      const gp = view.toPt(SCENE.goal);
      drawPill(ctx, gp.x - 42, gp.y + 3.0 * view.scale + 14, "目标连接圆 (半径 expand_dis = 3.0 m)", {
        color: C.goalRing,
        bg: "#eff6ff",
      });
      return;
    }

    // SubView: Goal Bias Comparison
    const runItem =
      ch4.bias_runs.find((r) => r.key === state.biasKey) || ch4.bias_runs[1];
    drawObstacles(ctx, view);
    drawGoalRegion(ctx, view, 3.0);

    // Draw rejected branches faintly to make bias=80's 327 wall-slams visually unmistakable!
    runItem.rejected_branches.forEach((rb) => {
      drawPolylineWorld(ctx, view, [rb.from, rb.to], {
        color: "rgba(180, 35, 24, 0.25)",
        width: 1.4,
        dash: [4, 4],
      });
    });

    drawTree(ctx, view, runItem.nodes, { edgeWidth: 2.1, nodeRadius: 3.6 });
    if (runItem.path) {
      drawPolylineWorld(ctx, view, runItem.path, { color: C.path, width: 3.5, halo: true });
    }
    drawStartGoalMarkers(ctx, view);

    drawPill(
      ctx,
      view.left + view.width / 2,
      view.top + 20,
      `${runItem.label}：采样 ${runItem.iters_used} 次 · 入树 ${runItem.node_count} 节点 · 碰撞弃枝 ${runItem.rejected_count} 次`,
      {
        color: runItem.key === "bias_80" ? C.reject : C.ink,
        bg: runItem.key === "bias_80" ? "#fff1f0" : "rgba(255,255,255,0.95)",
      }
    );
  }

  function drawChapter5(ctx, region, state) {
    ch2HitTargets = [];
    const baseRun = DATA.chapter3_seeds[0].run;
    const altRun = DATA.chapter3_seeds[1].run;
    const ch5 = DATA.chapter5_path;

    const view = createWorldView(region);
    drawWorldGrid(ctx, view, 3);
    drawObstacles(ctx, view);
    drawGoalRegion(ctx, view, 3.0);

    // Non-path branches faded in background
    drawTree(ctx, view, baseRun.nodes, {
      edgeColor: C.treeFaint,
      nodeColor: "rgba(15, 118, 110, 0.4)",
      edgeWidth: 1.7,
      nodeRadius: 3.0,
    });

    if (state.showShortestRef) {
      drawPolylineWorld(ctx, view, ch5.shortest_reference.points, {
        color: C.refShort,
        width: 2.5,
        dash: [5, 5],
      });
    }

    if (state.showAltSeed && altRun.path) {
      drawPolylineWorld(ctx, view, altRun.path, {
        color: C.altPath,
        width: 2.8,
      });
    }

    // Backtracked hops from G back toward S
    const hops = ch5.backtrack_hops.slice(0, state.hopCount);
    hops.forEach((h) => {
      drawArrowWorld(ctx, view, h.from, h.to, C.path, 3.6);
    });

    drawStartGoalMarkers(ctx, view);

    // Label detour apex N29 / N19 when visible
    if (state.hopCount >= 3) {
      const n19 = view.toPt([9.581, 13.75]);
      drawPill(ctx, n19.x - 86, n19.y + 16, "北侧折返绕远 (+6.07 m)", {
        color: "#92400e",
        border: "rgba(217, 119, 6, 0.45)",
        bg: "#fffbeb",
      });
    }

    const cumLen = hops.length > 0 ? hops[hops.length - 1].cum_length : 0;
    drawPill(
      ctx,
      view.left + view.width / 2,
      view.top + 20,
      `父链回溯进度：${state.hopCount}/${ch5.backtrack_hops.length} 段 · 累计长度 ${cumLen.toFixed(2)} m`,
      { color: C.ink, bg: "rgba(255,255,255,0.95)" }
    );
  }

  function drawChapter6(ctx, region, state) {
    ch2HitTargets = [];
    const exps = DATA.chapter6_experiments;
    const list =
      state.expGroup === "max_iter"
        ? exps.by_max_iter
        : state.expGroup === "goal_rate"
          ? exps.by_goal_rate
          : exps.by_expand_dis;

    const revealed = state.prediction !== null || state.expGroup !== "expand_dis";
    const runItem = revealed
      ? list.find((item) => item.key === state.focusKey) || list[1]
      : list[1];

    const view = createWorldView(region);
    drawWorldGrid(ctx, view, 3);
    drawObstacles(ctx, view);
    drawGoalRegion(ctx, view, runItem.params.expand_dis, {
      fill: "rgba(29, 78, 216, 0.07)",
      stroke: C.goalRing,
      width: 1.9,
    });

    // Show rejected branches faintly so collision rate differences stand out
    runItem.rejected_branches.forEach((rb) => {
      drawPolylineWorld(ctx, view, [rb.from, rb.to], {
        color: "rgba(180, 35, 24, 0.25)",
        width: 1.4,
        dash: [4, 4],
      });
    });

    drawTree(ctx, view, runItem.nodes, { edgeWidth: 2.1, nodeRadius: 3.5 });
    if (runItem.found && runItem.path) {
      drawPolylineWorld(ctx, view, runItem.path, { color: C.path, width: 3.6, halo: true });
    }
    drawStartGoalMarkers(ctx, view);

    if (!revealed) {
      drawPill(
        ctx,
        view.left + view.width / 2,
        view.top + 20,
        "当前显示默认 expand_dis = 3.0 m；完成右侧预测后解锁全部受控实验对照",
        { color: "#92400e", border: "rgba(217,119,6,0.45)", bg: "#fffbeb" }
      );
    } else {
      const summaryLabel = runItem.found
        ? `${runItem.label}：${runItem.iters_used} 次迭代找到路径 (${runItem.path_length.toFixed(2)} m，碰撞 ${runItem.rejected_count} 次)`
        : `${runItem.label}：跑满 ${runItem.iters_used} 次未连上终点（返回 None，预算耗尽）`;
      drawPill(ctx, view.left + view.width / 2, view.top + 20, summaryLabel, {
        color: runItem.found ? C.ink : C.reject,
        bg: runItem.found ? "rgba(255,255,255,0.95)" : "#fff1f0",
      });
    }
  }

  function findHitNodeId(canvas, clientX, clientY) {
    if (!ch2HitTargets.length) return null;
    const rect = canvas.getBoundingClientRect();
    const x = clientX - rect.left;
    const y = clientY - rect.top;
    let best = null;
    let bestDist = Infinity;
    for (const t of ch2HitTargets) {
      const d = Math.hypot(x - t.x, y - t.y);
      if (d <= t.r && d < bestDist) {
        best = t.id;
        bestDist = d;
      }
    }
    return best;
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

  window.RRTDraw = {
    C,
    prepareCanvas,
    findHitNodeId,
    drawOverview,
    drawChapter1,
    drawChapter2,
    drawChapter3,
    drawChapter4,
    drawChapter5,
    drawChapter6,
  };
})();
