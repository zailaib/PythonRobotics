/* Continuous 2D space, candidate parent costs, old/new rewire edges, and synchronized
 * anytime cost & dynamic radius charts for the RRT* wireframe.
 */
(() => {
  "use strict";

  const DATA = window.RRT_STAR_WIREFRAME;
  const SCENE = DATA.scene;
  const FONT = '"Noto Sans SC", "PingFang SC", "Microsoft YaHei", "WenQuanYi Micro Hei", system-ui, sans-serif';
  const MONO = "ui-monospace, SFMono-Regular, Menlo, Consolas, monospace";

  const C = {
    ink: "#14213d",
    inkSoft: "#475569",
    muted: "#8792a2",
    grid: "#e6edf5",
    tree: "#0f766e",
    treeFaint: "rgba(15, 118, 110, 0.24)",
    optPath: "#047857",
    firstPath: "#c2410c",
    subtree: "#d97706",
    ball: "#6d28d9",
    oldEdge: "#b42318",
    refShort: "#475569",
    obsFill: "rgba(71, 85, 105, 0.16)",
    obsStroke: "#475569",
    start: "#0f766e",
    goal: "#b45309",
  };

  let hitTargets = [];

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
    const m = Object.assign({ left: 38, right: 20, top: 16, bottom: 26 }, margins);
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

  function drawWorldGrid(ctx, view, step = 3, maxGridY = 15) {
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

    const yCap = Math.min(bounds.yMax, maxGridY);
    for (let gy = Math.ceil(bounds.yMin / step) * step; gy <= yCap + 1e-6; gy += step) {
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
      if (gx < bounds.xMin - 1e-6) continue;
      ctx.fillText(`${gx}m`, view.toX(gx), top + height + 5);
    }
    ctx.textAlign = "right";
    ctx.textBaseline = "middle";
    for (let gy = Math.ceil(bounds.yMin / step) * step; gy <= yCap + 1e-6; gy += step) {
      if (gy < bounds.yMin - 1e-6) continue;
      ctx.fillText(`${gy}`, left - 7, view.toY(gy));
    }
    ctx.restore();
  }

  function drawPill(ctx, x, y, text, options = {}) {
    ctx.save();
    ctx.font = options.font || `650 11px ${MONO}`;
    const padX = options.padX ?? 12;
    const height = options.height ?? 20;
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
      ctx.lineWidth = isHit ? 2.1 : 1.4;
      ctx.strokeStyle = isHit ? C.oldEdge : C.obsStroke;
      ctx.stroke();
    });
    ctx.restore();
  }

  function drawStartGoalMarkers(ctx, view) {
    ctx.save();
    ctx.beginPath();
    ctx.rect(view.left, view.top, view.width, view.height);
    ctx.clip();

    const s = view.toPt(SCENE.start);
    const g = view.toPt(SCENE.goal);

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

  function drawTree(ctx, view, nodes, options = {}) {
    const nodeMap = new Map();
    nodes.forEach((n) => nodeMap.set(n.id, n));
    const edgeColor = options.edgeColor || "rgba(15, 118, 110, 0.36)";
    const nodeColor = options.nodeColor || "rgba(15, 118, 110, 0.65)";
    const edgeWidth = options.edgeWidth ?? 1.5;
    const nodeRadius = options.nodeRadius ?? 2.7;

    ctx.save();
    ctx.beginPath();
    ctx.rect(view.left, view.top, view.width, view.height);
    ctx.clip();

    ctx.strokeStyle = edgeColor;
    ctx.lineWidth = edgeWidth;
    ctx.beginPath();
    nodes.forEach((nd) => {
      if (nd.parent === null || nd.parent === undefined) return;
      const par = nodeMap.get(nd.parent);
      if (!par) return;
      const a = view.toPt([par.x, par.y]);
      const b = view.toPt([nd.x, nd.y]);
      ctx.moveTo(a.x, a.y);
      ctx.lineTo(b.x, b.y);
    });
    ctx.stroke();

    if (nodeRadius > 0) {
      nodes.forEach((nd) => {
        if (nd.id === 0) return;
        const p = view.toPt([nd.x, nd.y]);
        ctx.beginPath();
        ctx.arc(p.x, p.y, nodeRadius, 0, Math.PI * 2);
        ctx.fillStyle = nodeColor;
        ctx.fill();
      });
    }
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
      ctx.lineWidth = (options.width || 3.5) + 3.5;
      ctx.stroke();
    }

    ctx.beginPath();
    ctx.setLineDash(options.dash || []);
    pts.forEach((pt, idx) => {
      const p = view.toPt(pt);
      if (idx === 0) ctx.moveTo(p.x, p.y);
      else ctx.lineTo(p.x, p.y);
    });
    ctx.strokeStyle = options.color || C.optPath;
    ctx.lineWidth = options.width || 3.5;
    ctx.stroke();
    ctx.restore();
  }

  function drawArrowWorld(ctx, view, fromPt, toPt, color, width = 2.8, dash = []) {
    const a = view.toPt(fromPt);
    const b = view.toPt(toPt);
    const angle = Math.atan2(b.y - a.y, b.x - a.x);
    const len = Math.hypot(b.x - a.x, b.y - a.y);
    if (len < 3) return;
    ctx.save();
    ctx.beginPath();
    ctx.rect(view.left, view.top, view.width, view.height);
    ctx.clip();

    ctx.strokeStyle = color;
    ctx.fillStyle = color;
    ctx.lineWidth = width;
    ctx.setLineDash(dash);
    ctx.beginPath();
    ctx.moveTo(a.x, a.y);
    ctx.lineTo(b.x, b.y);
    ctx.stroke();

    const head = Math.min(9.5, len * 0.42);
    ctx.setLineDash([]);
    ctx.beginPath();
    ctx.moveTo(b.x, b.y);
    ctx.lineTo(b.x - head * Math.cos(angle - Math.PI / 7), b.y - head * Math.sin(angle - Math.PI / 7));
    ctx.lineTo(b.x - head * Math.cos(angle + Math.PI / 7), b.y - head * Math.sin(angle + Math.PI / 7));
    ctx.closePath();
    ctx.fill();
    ctx.restore();
  }

  function drawCollisionCross(ctx, view, pt, size = 6.5) {
    const p = view.toPt(pt);
    ctx.save();
    ctx.beginPath();
    ctx.arc(p.x, p.y, size + 2.5, 0, Math.PI * 2);
    ctx.fillStyle = "rgba(255, 241, 240, 0.94)";
    ctx.fill();
    ctx.strokeStyle = C.oldEdge;
    ctx.lineWidth = 2.5;
    ctx.beginPath();
    ctx.moveTo(p.x - size, p.y - size);
    ctx.lineTo(p.x + size, p.y + size);
    ctx.moveTo(p.x + size, p.y - size);
    ctx.lineTo(p.x - size, p.y + size);
    ctx.stroke();
    ctx.restore();
  }

  /* ---------- Chapter Renderers ---------- */

  function drawOverview(ctx, region) {
    hitTargets = [];
    const ch1 = DATA.chapter1_modes;
    const view = createWorldView(region, { xMin: 0, xMax: 15, yMin: 0, yMax: 15.6 }, {
      left: 34,
      right: 16,
      top: 12,
      bottom: 24,
    });
    drawWorldGrid(ctx, view, 3, 15);
    drawObstacles(ctx, view);
    drawTree(ctx, view, ch1.continue_300.nodes, {
      edgeColor: "rgba(15, 118, 110, 0.28)",
      nodeRadius: 2.0,
    });
    drawPolylineWorld(ctx, view, ch1.first_stop.path, {
      color: C.firstPath,
      width: 2.6,
      dash: [6, 4],
    });
    drawPolylineWorld(ctx, view, ch1.continue_300.path, {
      color: C.optPath,
      width: 3.8,
      halo: true,
    });
    drawStartGoalMarkers(ctx, view);
  }

  function drawChapter1(ctx, region, state) {
    hitTargets = [];
    const ch1 = DATA.chapter1_modes;
    const view = createWorldView(region);
    drawWorldGrid(ctx, view, 3, 15);
    drawObstacles(ctx, view);

    const active =
      state.modeKey === "first"
        ? ch1.first_stop
        : state.modeKey === "mid"
          ? ch1.mid_120
          : ch1.continue_300;

    drawTree(ctx, view, active.nodes, {
      edgeColor: "rgba(15, 118, 110, 0.34)",
      nodeRadius: state.modeKey === "first" ? 3.5 : 2.3,
    });

    // Always draw geometric lower-bound reference faintly
    drawPolylineWorld(ctx, view, SCENE.shortest_reference.points, {
      color: C.refShort,
      width: 1.9,
      dash: [4, 4],
    });

    if (state.modeKey !== "first") {
      drawPolylineWorld(ctx, view, ch1.first_stop.path, {
        color: C.firstPath,
        width: 2.5,
        dash: [6, 4],
      });
    }

    drawPolylineWorld(ctx, view, active.path, {
      color: state.modeKey === "first" ? C.firstPath : C.optPath,
      width: 3.8,
      halo: true,
    });
    drawStartGoalMarkers(ctx, view);

    const costVal = state.modeKey === "mid" ? active.best_cost : active.final_cost;
    const banner =
      state.modeKey === "first"
        ? `首解即停 (search_until_max_iter=False)：第 42 拍停止 · 路径 ${costVal.toFixed(2)} m`
        : state.modeKey === "mid"
          ? `继续搜索至第 114 拍：北侧大弯已被切直 → 路径降至 ${costVal.toFixed(2)} m`
          : `继续搜索至第 300 拍 (search_until_max_iter=True)：辐射树收紧至 ${costVal.toFixed(2)} m (省 5.06 m)`;

    drawPill(ctx, view.left + view.width / 2, view.top + 18, banner, {
      color: state.modeKey === "first" ? C.firstPath : C.optPath,
      bg: state.modeKey === "first" ? "#fff3ed" : "#eaf8f1",
      border: state.modeKey === "first" ? "rgba(194,65,12,0.4)" : "rgba(4,120,87,0.4)",
    });
  }

  function drawChapter2(ctx, region, state) {
    const isPrimary = state.caseKey === "primary";
    const data = isPrimary
      ? DATA.chapter2_choose_parent.primary
      : DATA.chapter2_choose_parent.secondary;

    const bounds = isPrimary
      ? { xMin: -2.6, xMax: 5.2, yMin: 0.2, yMax: 7.6 }
      : { xMin: -1.6, xMax: 6.0, yMin: 7.2, yMax: 14.6 };

    const view = createWorldView(region, bounds);
    drawWorldGrid(ctx, view, 1, 15);
    drawObstacles(ctx, view, !isPrimary ? 3 : null);

    // Existing tree faded
    drawTree(ctx, view, data.tree_before, {
      edgeColor: "rgba(15, 118, 110, 0.34)",
      nodeColor: "rgba(15, 118, 110, 0.55)",
      edgeWidth: 2.0,
      nodeRadius: 4.2,
    });

    // Neighborhood circle around new_node
    const newPt = [data.new_node.x, data.new_node.y];
    const np = view.toPt(newPt);
    ctx.save();
    ctx.beginPath();
    ctx.rect(view.left, view.top, view.width, view.height);
    ctx.clip();
    ctx.beginPath();
    ctx.arc(np.x, np.y, data.radius * view.scale, 0, Math.PI * 2);
    ctx.fillStyle = "rgba(109, 40, 217, 0.055)";
    ctx.fill();
    ctx.setLineDash([6, 4]);
    ctx.lineWidth = 1.8;
    ctx.strokeStyle = "rgba(109, 40, 217, 0.65)";
    ctx.stroke();
    ctx.restore();

    const revealed = !isPrimary || state.selectedCandId !== null;

    // Candidate parent edges
    data.candidates.forEach((cand) => {
      const cpt = [cand.x, cand.y];
      if (!cand.safe) {
        drawPolylineWorld(ctx, view, [cpt, newPt], {
          color: C.oldEdge,
          width: 2.2,
          dash: [4, 4],
        });
        if (cand.collision) {
          drawCollisionCross(ctx, view, cand.collision.point, 6);
        }
        return;
      }

      if (revealed && cand.is_chosen) {
        drawArrowWorld(ctx, view, cpt, newPt, C.optPath, 3.6);
      } else {
        const isPickedWrong =
          isPrimary && state.selectedCandId === cand.id && !cand.is_chosen;
        drawPolylineWorld(ctx, view, [cpt, newPt], {
          color: isPickedWrong ? C.oldEdge : "rgba(109, 40, 217, 0.45)",
          width: isPickedWrong ? 2.5 : 1.7,
          dash: [5, 4],
        });
      }
    });

    drawStartGoalMarkers(ctx, view);

    // Draw new_node star/circle
    ctx.save();
    ctx.beginPath();
    ctx.arc(np.x, np.y, 7.5, 0, Math.PI * 2);
    ctx.fillStyle = C.ball;
    ctx.fill();
    ctx.lineWidth = 2.2;
    ctx.strokeStyle = "#fff";
    ctx.stroke();
    ctx.restore();
    drawPill(
      ctx,
      np.x - 66,
      np.y - 16,
      `新节点 N${data.new_node.id} (${data.new_node.x.toFixed(2)}, ${data.new_node.y.toFixed(2)})`,
      { color: C.ball, border: "rgba(109,40,217,0.45)", bg: "#f5f3ff" }
    );

    const offsetsPrimary = {
      0: [0, 24],
      3: [74, -14],
      4: [84, -8],
      9: [74, 22],
    };
    const offsetsSecondary = {
      11: [86, 8],
      18: [-68, 22],
      23: [74, 22],
    };
    const offsetMap = isPrimary ? offsetsPrimary : offsetsSecondary;

    hitTargets = [];
    data.candidates.forEach((cand) => {
      const p = view.toPt([cand.x, cand.y]);
      if (isPrimary) {
        hitTargets.push({ kind: "ch2-cand", id: cand.id, x: p.x, y: p.y, r: 22 });
      }

      ctx.save();
      ctx.beginPath();
      ctx.arc(p.x, p.y, 10, 0, Math.PI * 2);
      ctx.lineWidth = 2.4;
      ctx.strokeStyle = !cand.safe
        ? C.oldEdge
        : revealed && cand.is_chosen
          ? C.optPath
          : state.selectedCandId === cand.id
            ? C.oldEdge
            : C.ball;
      ctx.stroke();
      ctx.restore();

      const [ox, oy] = offsetMap[cand.id] || [0, -20];
      const pillText = !cand.safe
        ? `${cand.label}: 撞障 (∞)`
        : revealed
          ? `${cand.label}: ${cand.parent_cost.toFixed(2)}+${cand.edge_cost.toFixed(2)}=${cand.total_cost.toFixed(2)}m`
          : `${cand.label} (父${cand.parent_cost.toFixed(2)} + 边${cand.edge_cost.toFixed(2)})`;

      drawPill(ctx, p.x + ox, p.y + oy, pillText, {
        padX: 10,
        height: 19,
        font: `650 10.2px ${MONO}`,
        color: !cand.safe
          ? C.oldEdge
          : revealed && cand.is_chosen
            ? C.optPath
            : C.ink,
        bg: !cand.safe
          ? "#fff1f0"
          : revealed && cand.is_chosen
            ? "#eaf8f1"
            : "rgba(255,255,255,0.95)",
        border: !cand.safe
          ? "rgba(180,35,24,0.45)"
          : revealed && cand.is_chosen
            ? "rgba(4,120,87,0.5)"
            : "rgba(148,163,184,0.55)",
      });
    });

    if (isPrimary && !revealed) {
      drawPill(
        ctx,
        view.left + view.width / 2,
        view.top + 18,
        "点击画布上的候选节点圆圈（S、N3、N4、N9），预测谁会成为 N14 的最省父节点",
        { color: C.ball, border: "rgba(109,40,217,0.45)", bg: "#f5f3ff" }
      );
    }
  }

  function drawChapter3(ctx, region, state) {
    hitTargets = [];
    const isCompact = state.caseKey === "compact";
    const data = isCompact ? DATA.chapter3_rewire.compact : DATA.chapter3_rewire.corridor;
    const bounds = isCompact
      ? { xMin: 0.7, xMax: 6.9, yMin: 0.8, yMax: 4.5 }
      : { xMin: 8.4, xMax: 14.8, yMin: 9.6, yMax: 15.6 };

    const view = createWorldView(region, bounds);
    drawWorldGrid(ctx, view, 1, 15);
    drawObstacles(ctx, view);

    const beforeMap = new Map(data.tree_before.map((n) => [n.id, n]));
    const afterMap = new Map(data.tree_after.map((n) => [n.id, n]));

    // Draw background tree (before rewire in phases 1-2, after rewire in phase 3)
    const baseTree = state.microPhase <= 2 ? data.tree_before : data.tree_after;
    drawTree(ctx, view, baseTree, {
      edgeColor: "rgba(15, 118, 110, 0.28)",
      nodeColor: "rgba(15, 118, 110, 0.55)",
      edgeWidth: 1.9,
      nodeRadius: 4.2,
    });

    // Draw new_node and its own chosen parent edge
    const newNd = data.new_node;
    const newParent = beforeMap.get(newNd.parent);
    if (newParent) {
      drawArrowWorld(ctx, view, [newParent.x, newParent.y], [newNd.x, newNd.y], C.tree, 2.8);
    }

    // Neighborhood circle
    const np = view.toPt([newNd.x, newNd.y]);
    ctx.save();
    ctx.beginPath();
    ctx.rect(view.left, view.top, view.width, view.height);
    ctx.clip();
    ctx.beginPath();
    ctx.arc(np.x, np.y, data.radius * view.scale, 0, Math.PI * 2);
    ctx.setLineDash([5, 4]);
    ctx.strokeStyle = "rgba(109, 40, 217, 0.45)";
    ctx.lineWidth = 1.5;
    ctx.stroke();
    ctx.restore();

    // Highlight old parent edges, candidate/new rewire edges, and affected subtree!
    data.rewires.forEach((rw) => {
      const oldPar = beforeMap.get(rw.old_parent_id);
      const targetBefore = beforeMap.get(rw.target_id);
      if (oldPar && targetBefore) {
        if (state.microPhase <= 2) {
          drawArrowWorld(
            ctx,
            view,
            [oldPar.x, oldPar.y],
            [targetBefore.x, targetBefore.y],
            C.oldEdge,
            2.8
          );
        } else {
          // Keep old parent edge visible as dashed line per Spec §4.6!
          drawPolylineWorld(
            ctx,
            view,
            [
              [oldPar.x, oldPar.y],
              [targetBefore.x, targetBefore.y],
            ],
            { color: C.oldEdge, width: 2.3, dash: [6, 4] }
          );
        }
      }

      if (state.microPhase === 2) {
        drawArrowWorld(
          ctx,
          view,
          [newNd.x, newNd.y],
          rw.target,
          C.ball,
          2.8,
          [6, 4]
        );
      } else if (state.microPhase >= 3) {
        drawArrowWorld(ctx, view, [newNd.x, newNd.y], rw.target, C.optPath, 3.6);
      }

      // Highlight descendant subtree edges
      rw.subtree_ids.forEach((subId) => {
        const subNd = (state.microPhase >= 3 ? afterMap : beforeMap).get(subId);
        if (!subNd || subNd.parent === null) return;
        const pNd = (state.microPhase >= 3 ? afterMap : beforeMap).get(subNd.parent);
        if (pNd) {
          drawArrowWorld(
            ctx,
            view,
            [pNd.x, pNd.y],
            [subNd.x, subNd.y],
            state.microPhase >= 3 ? C.subtree : "rgba(217, 119, 6, 0.55)",
            3.1
          );
        }
      });
    });

    drawStartGoalMarkers(ctx, view);

    // Crisp node badges
    ctx.save();
    ctx.beginPath();
    ctx.arc(np.x, np.y, 7.5, 0, Math.PI * 2);
    ctx.fillStyle = C.optPath;
    ctx.fill();
    ctx.lineWidth = 2.2;
    ctx.strokeStyle = "#fff";
    ctx.stroke();
    ctx.restore();

    if (isCompact) {
      const rw = data.rewires[0];
      const p9 = view.toPt([1.978, 2.406]);
      const p53 = view.toPt(rw.target);
      const p10 = view.toPt([6.028, 3.022]);
      const p50 = view.toPt([5.91, 3.194]);

      drawPill(ctx, p9.x - 36, p9.y - 38, "原父节点 N9 (cost=1.02m)", { color: C.inkSoft });
      drawPill(ctx, np.x + 18, np.y + 24, `新节点 N60 (cost=${newNd.cost.toFixed(2)}m)`, {
        color: C.optPath,
        bg: "#eaf8f1",
      });
      drawPill(
        ctx,
        (p9.x + p53.x) / 2,
        (p9.y + p53.y) / 2 - 20,
        state.microPhase >= 3 ? "旧父边 N9⇢N53 (已断开替换)" : "原父边 N9→N53",
        { color: C.oldEdge, bg: "#fff1f0", border: "rgba(180,35,24,0.45)" }
      );

      if (state.microPhase >= 2) {
        drawPill(
          ctx,
          (np.x + p53.x) / 2 + 12,
          (np.y + p53.y) / 2 + 22,
          state.microPhase === 2 ? "候选重连边 (3.65m < 3.89m)" : "新父边 N60→N53 (省 0.24m)",
          { color: C.optPath, bg: "#eaf8f1", border: "rgba(4,120,87,0.45)" }
        );
      }

      drawPill(
        ctx,
        p53.x - 4,
        p53.y - 24,
        state.microPhase >= 3 ? "N53: 3.89 → 3.65m" : "老节点 N53: 3.89m",
        { color: "#92400e", bg: "#fffbeb", border: "rgba(217,119,6,0.45)" }
      );
      drawPill(
        ctx,
        p50.x + 12,
        p50.y - 22,
        state.microPhase >= 3 ? "后代 N50: 5.12 → 4.88m" : "后代 N50: 5.12m",
        { color: "#92400e", bg: "#fffbeb" }
      );
      drawPill(
        ctx,
        p10.x + 16,
        p10.y + 22,
        state.microPhase >= 3 ? "后代 N10: 5.16 → 4.92m" : "后代 N10: 5.16m",
        { color: "#92400e", bg: "#fffbeb" }
      );
    } else {
      const rw = data.rewires[0];
      const p29 = view.toPt(rw.target);
      drawPill(ctx, np.x - 52, np.y - 18, `新节点 N54 (${newNd.cost.toFixed(2)}m)`, {
        color: C.optPath,
        bg: "#eaf8f1",
      });
      drawPill(
        ctx,
        p29.x - 40,
        p29.y - 18,
        state.microPhase >= 3 ? "N29: 20.69→19.93m (子树5节点同步降价)" : "北弯节点 N29: 20.69m",
        { color: "#92400e", bg: "#fffbeb", border: "rgba(217,119,6,0.45)" }
      );
    }
  }

  function drawChapter4(ctx, region, state) {
    const ch4 = DATA.chapter4_anytime;
    const ms =
      ch4.milestones.find((m) => m.iter === state.milestoneIter) || ch4.milestones[4];

    const topH = Math.round(region.h * 0.61);
    const botBox = {
      x: region.x + 44,
      y: region.y + topH + 24,
      w: region.w - 64,
      h: region.h - topH - 48,
    };

    const worldView = createWorldView(
      { x: region.x, y: region.y, w: region.w, h: topH },
      { xMin: 0, xMax: 15, yMin: 0, yMax: 16.2 },
      { left: 44, right: 20, top: 12, bottom: 20 }
    );
    drawWorldGrid(ctx, worldView, 3, 15);
    drawObstacles(ctx, worldView);
    drawTree(ctx, worldView, ms.nodes, {
      edgeColor: "rgba(15, 118, 110, 0.34)",
      nodeRadius: 2.3,
    });

    if (ms.path) {
      drawPolylineWorld(ctx, worldView, ms.path, {
        color: C.optPath,
        width: 3.6,
        halo: true,
      });
    }

    // Highlight local rewire if any occurred on this milestone!
    if (ms.rewired_here && ms.rewired_here.length > 0) {
      ms.rewired_here.forEach((rw) => {
        const p = worldView.toPt(rw.target);
        ctx.save();
        ctx.beginPath();
        ctx.arc(p.x, p.y, 10, 0, Math.PI * 2);
        ctx.strokeStyle = C.ball;
        ctx.lineWidth = 2.4;
        ctx.stroke();
        ctx.restore();
        drawPill(ctx, p.x + 58, p.y + 16, `本拍发生局部重连 (N${rw.target_id})`, {
          color: C.ball,
          bg: "#f5f3ff",
        });
      });
    }

    drawStartGoalMarkers(ctx, worldView);
    drawPill(
      ctx,
      worldView.left + worldView.width / 2,
      worldView.top + 16,
      `${ms.title}：${ms.best_cost !== null ? `当前终点最优路径 = ${ms.best_cost.toFixed(2)} m` : "尚未连通终点 (最优代价 = ∞)"}`,
      { color: ms.best_cost !== null ? C.optPath : C.firstPath, bg: "rgba(255,255,255,0.95)" }
    );

    // Bottom pane: best_cost(iter) step curve
    const yMin = 16.5;
    const yMax = 24.5;
    const toX = (it) => botBox.x + (it / 299) * botBox.w;
    const toY = (c) => botBox.y + ((yMax - c) / (yMax - yMin)) * botBox.h;

    ctx.save();
    ctx.fillStyle = "#fbfdff";
    ctx.fillRect(botBox.x, botBox.y, botBox.w, botBox.h);

    // Shade pre-solution region 0..40
    const xFirst = toX(41);
    ctx.fillStyle = "rgba(148, 163, 184, 0.12)";
    ctx.fillRect(botBox.x, botBox.y, xFirst - botBox.x, botBox.h);

    ctx.strokeStyle = "#cbd6e4";
    ctx.lineWidth = 1;
    ctx.strokeRect(botBox.x + 0.5, botBox.y + 0.5, botBox.w - 1, botBox.h - 1);

    // Title cleanly above box
    ctx.fillStyle = C.inkSoft;
    ctx.font = `650 11px ${FONT}`;
    ctx.textAlign = "left";
    ctx.textBaseline = "bottom";
    ctx.fillText("终点最佳路径代价曲线 best_cost(iter) [m]（点击圆点可定位阶段）", botBox.x + 2, botBox.y - 6);

    // Lower bound 17.10m line
    const yRef = toY(SCENE.shortest_reference.length);
    ctx.strokeStyle = "rgba(71, 85, 105, 0.4)";
    ctx.setLineDash([4, 4]);
    ctx.beginPath();
    ctx.moveTo(botBox.x, yRef);
    ctx.lineTo(botBox.x + botBox.w, yRef);
    ctx.stroke();
    ctx.setLineDash([]);

    // Y ticks & X ticks
    ctx.fillStyle = C.muted;
    ctx.font = `500 9.8px ${MONO}`;
    ctx.textAlign = "right";
    ctx.textBaseline = "middle";
    for (const yv of [24, 21, 18]) {
      ctx.fillText(`${yv}m`, botBox.x - 6, toY(yv));
    }
    ctx.textAlign = "center";
    ctx.textBaseline = "top";
    for (const xv of [0, 42, 100, 200, 300]) {
      ctx.fillText(`${xv}`, toX(Math.min(299, xv)), botBox.y + botBox.h + 4);
    }

    ctx.fillStyle = C.muted;
    ctx.font = `500 10px ${FONT}`;
    ctx.fillText("未连通", (botBox.x + xFirst) / 2, botBox.y + 16);

    // Step curve
    ctx.beginPath();
    let started = false;
    ch4.cost_history.forEach((rec) => {
      if (rec.best_cost === null) return;
      const px = toX(rec.iter);
      const py = toY(rec.best_cost);
      if (!started) {
        ctx.moveTo(px, py);
        started = true;
      } else {
        ctx.lineTo(px, py);
      }
    });
    ctx.strokeStyle = C.optPath;
    ctx.lineWidth = 2.6;
    ctx.stroke();

    // Vertical cursor at active milestone
    const curX = toX(ms.iter);
    ctx.strokeStyle = "rgba(109, 40, 217, 0.55)";
    ctx.setLineDash([3, 3]);
    ctx.beginPath();
    ctx.moveTo(curX, botBox.y);
    ctx.lineTo(curX, botBox.y + botBox.h);
    ctx.stroke();
    ctx.setLineDash([]);

    // Clickable milestone markers
    hitTargets = [];
    ch4.milestones.forEach((m) => {
      const mx = toX(m.iter);
      const my = m.best_cost !== null ? toY(m.best_cost) : botBox.y + botBox.h * 0.62;
      const active = m.iter === ms.iter;
      hitTargets.push({ kind: "ch4-ms", iter: m.iter, x: mx, y: my, r: 14 });
      ctx.beginPath();
      ctx.arc(mx, my, active ? 6.5 : 4.6, 0, Math.PI * 2);
      ctx.fillStyle = active ? C.ball : m.best_cost !== null ? C.optPath : C.inkSoft;
      ctx.fill();
      ctx.lineWidth = 1.8;
      ctx.strokeStyle = "#fff";
      ctx.stroke();
    });
    ctx.restore();
  }

  function drawChapter5(ctx, region, state) {
    hitTargets = [];
    const runs = DATA.chapter5_radius.runs;
    const revealed = state.prediction !== null;
    const curRun = revealed
      ? runs.find((r) => r.key === state.focusKey) || runs[2]
      : runs[2];

    const topH = Math.round(region.h * 0.61);
    const botBox = {
      x: region.x + 44,
      y: region.y + topH + 24,
      w: region.w - 64,
      h: region.h - topH - 48,
    };

    const worldView = createWorldView(
      { x: region.x, y: region.y, w: region.w, h: topH },
      { xMin: 0, xMax: 15, yMin: 0, yMax: 16.2 },
      { left: 44, right: 20, top: 12, bottom: 20 }
    );
    drawWorldGrid(ctx, worldView, 3, 15);
    drawObstacles(ctx, worldView);
    drawTree(ctx, worldView, curRun.nodes, {
      edgeColor: "rgba(15, 118, 110, 0.34)",
      nodeRadius: 2.2,
    });
    if (curRun.path) {
      drawPolylineWorld(ctx, worldView, curRun.path, {
        color: C.optPath,
        width: 3.7,
        halo: true,
      });
    }

    // Show representative neighborhood ball at node #140 so radius difference is visible on map!
    const sampleNd = curRun.nodes[Math.min(140, curRun.nodes.length - 1)];
    const rAt140 = curRun.radius_history[Math.min(139, curRun.radius_history.length - 1)][1];
    if (sampleNd) {
      const sp = worldView.toPt([sampleNd.x, sampleNd.y]);
      ctx.save();
      ctx.beginPath();
      ctx.rect(worldView.left, worldView.top, worldView.width, worldView.height);
      ctx.clip();
      ctx.beginPath();
      ctx.arc(sp.x, sp.y, rAt140 * worldView.scale, 0, Math.PI * 2);
      ctx.fillStyle = "rgba(109, 40, 217, 0.08)";
      ctx.fill();
      ctx.setLineDash([5, 4]);
      ctx.strokeStyle = C.ball;
      ctx.lineWidth = 1.8;
      ctx.stroke();
      ctx.restore();
    }

    drawStartGoalMarkers(ctx, worldView);
    drawPill(
      ctx,
      worldView.left + worldView.width / 2,
      worldView.top + 16,
      `${curRun.label}：碰撞检查 ${curRun.collision_checks} 次 · 重连 ${curRun.rewire_count} 次 · 最终代价 ${curRun.final_cost.toFixed(2)} m`,
      { color: C.ink, bg: "rgba(255,255,255,0.95)" }
    );

    // Bottom pane: dynamic radius r(n) = min(ccd * sqrt(ln n / n), 3.0)
    const nMax = 230;
    const rMax = 3.4;
    const toX = (n) => botBox.x + (n / nMax) * botBox.w;
    const toY = (rv) => botBox.y + ((rMax - rv) / rMax) * botBox.h;
    const colors = [C.firstPath, "#1d4ed8", C.optPath];

    ctx.save();
    ctx.fillStyle = "#fbfdff";
    ctx.fillRect(botBox.x, botBox.y, botBox.w, botBox.h);
    ctx.strokeStyle = "#cbd6e4";
    ctx.lineWidth = 1;
    ctx.strokeRect(botBox.x + 0.5, botBox.y + 0.5, botBox.w - 1, botBox.h - 1);

    ctx.fillStyle = C.inkSoft;
    ctx.font = `650 11px ${FONT}`;
    ctx.textAlign = "left";
    ctx.textBaseline = "bottom";
    ctx.fillText("邻域半径随树节点数收缩曲线 r(n) = min(ccd·√(ln n / n), 3.0m)", botBox.x + 2, botBox.y - 6);

    ctx.fillStyle = C.muted;
    ctx.font = `500 9.8px ${MONO}`;
    ctx.textAlign = "right";
    ctx.textBaseline = "middle";
    for (const rv of [3.0, 1.5, 0.0]) {
      ctx.fillText(`${rv.toFixed(1)}m`, botBox.x - 6, toY(rv));
    }
    ctx.textAlign = "center";
    ctx.textBaseline = "top";
    for (const nv of [2, 50, 100, 150, 230]) {
      ctx.fillText(`n=${nv}`, toX(nv), botBox.y + botBox.h + 4);
    }

    runs.forEach((run, idx) => {
      if (!revealed && !run.is_default) return;
      const focused = curRun.key === run.key;
      ctx.beginPath();
      run.radius_history.forEach(([nVal, rVal], i) => {
        const px = toX(nVal);
        const py = toY(rVal);
        if (i === 0) ctx.moveTo(px, py);
        else ctx.lineTo(px, py);
      });
      ctx.strokeStyle = colors[idx];
      ctx.globalAlpha = focused ? 1.0 : 0.45;
      ctx.lineWidth = focused ? 2.8 : 1.7;
      ctx.stroke();
    });
    ctx.restore();
  }

  function drawChapter6(ctx, region, state) {
    hitTargets = [];
    const group =
      DATA.chapter6_comparison.seed_groups.find((g) => g.key === state.seedKey) ||
      DATA.chapter6_comparison.seed_groups[0];

    const view = createWorldView(region);
    drawWorldGrid(ctx, view, 3, 15);
    drawObstacles(ctx, view);

    if (state.treeMode === "rrt") {
      drawTree(ctx, view, group.rrt.nodes, {
        edgeColor: "rgba(194, 65, 12, 0.48)",
        nodeColor: C.firstPath,
        edgeWidth: 2.1,
        nodeRadius: 3.4,
      });
      drawPolylineWorld(ctx, view, group.rrt.path, {
        color: C.firstPath,
        width: 3.6,
        halo: true,
      });
    } else if (state.treeMode === "rrt_star") {
      drawTree(ctx, view, group.rrts_cont.nodes, {
        edgeColor: "rgba(15, 118, 110, 0.35)",
        nodeRadius: 2.2,
      });
      drawPolylineWorld(ctx, view, group.rrts_cont.path, {
        color: C.optPath,
        width: 3.8,
        halo: true,
      });
    } else {
      // Overlay both paths on RRT*'s radial shortest-path tree
      drawTree(ctx, view, group.rrts_cont.nodes, {
        edgeColor: "rgba(15, 118, 110, 0.25)",
        nodeRadius: 1.9,
      });
      drawPolylineWorld(ctx, view, SCENE.shortest_reference.points, {
        color: C.refShort,
        width: 1.9,
        dash: [4, 4],
      });
      drawPolylineWorld(ctx, view, group.rrt.path, {
        color: C.firstPath,
        width: 2.8,
        dash: [7, 4],
      });
      drawPolylineWorld(ctx, view, group.rrts_cont.path, {
        color: C.optPath,
        width: 3.9,
        halo: true,
      });
    }

    drawStartGoalMarkers(ctx, view);

    const saved = (group.rrt.final_cost - group.rrts_cont.final_cost).toFixed(2);
    drawPill(
      ctx,
      view.left + view.width / 2,
      view.top + 18,
      `种子 ${group.seed}：基础 RRT 首解 ${group.rrt.final_cost.toFixed(2)} m → RRT* 继续采样 ${group.rrts_cont.final_cost.toFixed(2)} m (缩短 ${saved} m)`,
      { color: C.optPath, bg: "#eaf8f1", border: "rgba(4,120,87,0.45)" }
    );
  }

  function findHitTarget(canvas, clientX, clientY) {
    if (!hitTargets.length) return null;
    const rect = canvas.getBoundingClientRect();
    const x = clientX - rect.left;
    const y = clientY - rect.top;
    let best = null;
    let bestDist = Infinity;
    for (const t of hitTargets) {
      const d = Math.hypot(x - t.x, y - t.y);
      if (d <= t.r && d < bestDist) {
        best = t;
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

  window.RRTStarDraw = {
    C,
    prepareCanvas,
    findHitTarget,
    drawOverview,
    drawChapter1,
    drawChapter2,
    drawChapter3,
    drawChapter4,
    drawChapter5,
    drawChapter6,
  };
})();
