/* Pose-graph network tension vs relaxation, virtual landmark-pair back-projection
 * geometry, 6x6 (18x18) sparse block Hessian H assembly, loop-closure candidate
 * hit-testing, gauge-freedom + Gauss-Newton convergence curves, and batch window
 * retroactive smoothing charts for the Graph-Based SLAM wireframe.
 */
(() => {
  "use strict";

  const DATA = window.GRAPH_SLAM_WIREFRAME;
  const FONT = '"Noto Sans SC", "PingFang SC", "Microsoft YaHei", "WenQuanYi Micro Hei", system-ui, sans-serif';
  const MONO = "ui-monospace, SFMono-Regular, Menlo, Consolas, monospace";

  const C = {
    ink: "#14213d",
    inkSoft: "#475569",
    muted: "#8792a2",
    grid: "#e6edf5",
    trueLine: "#1d4ed8",
    dr: "#c2410c",
    opt: "#0f766e",
    tension: "#dc2626",
    rfid: "#d97706",
    lmEst: "#047857",
    purple: "#6d28d9",
  };

  const RFID_OFFSETS = [
    { dx: 0, dy: 15 },    // #0 [10, -2]
    { dx: 24, dy: 2 },    // #1 [15, 10]
    { dx: 0, dy: -13 },   // #2 [3, 15]
    { dx: -28, dy: 3 },   // #3 [-5, 20]
    { dx: 24, dy: 0 },    // #4 [-5, 5]
  ];

  let ch4HitTargets = [];

  function prepareCanvas(canvas) {
    const dpr = window.devicePixelRatio || 1;
    const rect = canvas.getBoundingClientRect();
    const width = Math.max(320, Math.round(rect.width || 680));
    const height = Math.max(240, Math.round(rect.height || 480));
    if (canvas.width !== Math.round(width * dpr) || canvas.height !== Math.round(height * dpr)) {
      canvas.width = Math.round(width * dpr);
      canvas.height = Math.round(height * dpr);
    }
    const ctx = canvas.getContext("2d");
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.clearRect(0, 0, width, height);
    return { ctx, width, height };
  }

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

  function createWorldView(
    region,
    bounds = { xMin: -12.8, xMax: 18.0, yMin: -5.4, yMax: 23.8 },
    margins = {}
  ) {
    const m = Object.assign({ left: 40, right: 18, top: 16, bottom: 26 }, margins);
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

  function drawWorldGrid(ctx, view, stepX = 5, stepY = 5, maxGridY = 20.5) {
    const { bounds, left, top, width, height } = view;
    ctx.save();
    ctx.fillStyle = "#fbfdff";
    ctx.fillRect(left, top, width, height);

    ctx.beginPath();
    ctx.rect(left, top, width, height);
    ctx.clip();

    for (let gx = Math.ceil(bounds.xMin / stepX) * stepX; gx <= bounds.xMax + 1e-6; gx += stepX) {
      const px = view.toX(gx);
      ctx.strokeStyle = Math.abs(gx) < 1e-6 ? "#cbd5e1" : C.grid;
      ctx.lineWidth = Math.abs(gx) < 1e-6 ? 1.3 : 1;
      ctx.beginPath();
      ctx.moveTo(px, top);
      ctx.lineTo(px, top + height);
      ctx.stroke();
    }

    const yCap = Math.min(bounds.yMax, maxGridY);
    for (let gy = Math.ceil(bounds.yMin / stepY) * stepY; gy <= yCap + 1e-6; gy += stepY) {
      const py = view.toY(gy);
      ctx.strokeStyle = Math.abs(gy) < 1e-6 ? "#cbd5e1" : C.grid;
      ctx.lineWidth = Math.abs(gy) < 1e-6 ? 1.3 : 1;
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
    ctx.font = `500 10px ${MONO}`;
    ctx.textAlign = "center";
    ctx.textBaseline = "top";
    for (let gx = Math.ceil(bounds.xMin / stepX) * stepX; gx <= bounds.xMax + 1e-6; gx += stepX) {
      ctx.fillText(`${gx}m`, view.toX(gx), top + height + 5);
    }
    ctx.textAlign = "right";
    ctx.textBaseline = "middle";
    for (let gy = Math.ceil(bounds.yMin / stepY) * stepY; gy <= yCap + 1e-6; gy += stepY) {
      ctx.fillText(`${gy}`, left - 6, view.toY(gy));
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
    const minBoundX = options.minX ?? 8;
    const maxBoundX = options.maxX ?? ctx.canvas.width / dpr - 8;
    const maxH = ctx.canvas.height / dpr;
    const cx = Math.min(maxBoundX - width / 2, Math.max(minBoundX + width / 2, x));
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
      ctx.strokeStyle = "rgba(255, 255, 255, 0.9)";
      ctx.lineWidth = (options.width || 3) + 2.8;
      ctx.stroke();
    }

    ctx.beginPath();
    ctx.setLineDash(options.dash || []);
    pts.forEach((pt, idx) => {
      const p = view.toPt(pt);
      if (idx === 0) ctx.moveTo(p.x, p.y);
      else ctx.lineTo(p.x, p.y);
    });
    ctx.strokeStyle = options.color || C.opt;
    ctx.globalAlpha = options.alpha ?? 1.0;
    ctx.lineWidth = options.width || 2.6;
    ctx.stroke();
    ctx.restore();
  }

  function drawPoseNodes(ctx, view, pts, color = C.opt, radius = 3.2, step = 1, alpha = 1.0) {
    if (!pts || !pts.length) return;
    ctx.save();
    ctx.beginPath();
    ctx.rect(view.left, view.top, view.width, view.height);
    ctx.clip();
    ctx.globalAlpha = alpha;
    for (let i = 0; i < pts.length; i += step) {
      const p = view.toPt(pts[i]);
      ctx.beginPath();
      ctx.arc(p.x, p.y, radius, 0, Math.PI * 2);
      ctx.fillStyle = color;
      ctx.fill();
      ctx.lineWidth = 1.1;
      ctx.strokeStyle = "#fff";
      ctx.stroke();
    }
    ctx.restore();
  }

  function drawAnchorPin(ctx, view, pt, label = "V0 原点锚") {
    const p = view.toPt(pt);
    ctx.save();
    ctx.beginPath();
    ctx.rect(view.left, view.top, view.width, view.height);
    ctx.clip();
    ctx.beginPath();
    ctx.arc(p.x, p.y, 7.2, 0, Math.PI * 2);
    ctx.fillStyle = "#1d4ed8";
    ctx.fill();
    ctx.lineWidth = 2.2;
    ctx.strokeStyle = "#fff";
    ctx.stroke();
    ctx.beginPath();
    ctx.arc(p.x, p.y, 2.5, 0, Math.PI * 2);
    ctx.fillStyle = "#fff";
    ctx.fill();
    ctx.restore();

    if (label) {
      drawPill(ctx, p.x - 42, p.y + 18, label, {
        bg: "#eaf1ff",
        border: "#93c5fd",
        color: "#1e40af",
        font: `700 9.5px ${MONO}`,
      });
    }
  }

  function drawTrueRfid(ctx, view, lx, ly, label, active = true, offset = { dx: 0, dy: -12 }) {
    const p = view.toPt([lx, ly]);
    ctx.save();
    ctx.beginPath();
    ctx.rect(view.left, view.top, view.width, view.height);
    ctx.clip();

    ctx.save();
    ctx.translate(p.x, p.y);
    ctx.rotate(Math.PI / 4);
    const s = 6.0;
    ctx.fillStyle = active ? C.rfid : "#cbd5e1";
    ctx.fillRect(-s, -s, s * 2, s * 2);
    ctx.lineWidth = 1.6;
    ctx.strokeStyle = "#fff";
    ctx.strokeRect(-s, -s, s * 2, s * 2);
    ctx.restore();

    if (label) {
      ctx.font = `700 9.5px ${MONO}`;
      ctx.fillStyle = active ? "#92400e" : C.muted;
      ctx.textAlign = "center";
      ctx.textBaseline = "middle";
      ctx.fillText(label, p.x + offset.dx, p.y + offset.dy);
    }
    ctx.restore();
  }

  function drawEstLandmarkCross(ctx, view, lx, ly, color = C.lmEst, size = 5.8) {
    const p = view.toPt([lx, ly]);
    ctx.save();
    ctx.beginPath();
    ctx.rect(view.left, view.top, view.width, view.height);
    ctx.clip();

    ctx.strokeStyle = "#ffffff";
    ctx.lineWidth = 4.2;
    ctx.beginPath();
    ctx.moveTo(p.x - size, p.y - size);
    ctx.lineTo(p.x + size, p.y + size);
    ctx.moveTo(p.x - size, p.y + size);
    ctx.lineTo(p.x + size, p.y - size);
    ctx.stroke();

    ctx.strokeStyle = color;
    ctx.lineWidth = 2.3;
    ctx.beginPath();
    ctx.moveTo(p.x - size, p.y - size);
    ctx.lineTo(p.x + size, p.y + size);
    ctx.moveTo(p.x - size, p.y + size);
    ctx.lineTo(p.x + size, p.y - size);
    ctx.stroke();
    ctx.restore();
  }

  function drawCovEllipse(ctx, view, centerPt, ell, options = {}) {
    if (!ell) return;
    const c = view.toPt(centerPt);
    const rx = Math.max(2.5, ell.a * view.scale);
    const ry = Math.max(2.5, ell.b * view.scale);
    const screenRot = -(ell.angle_rad || 0);

    ctx.save();
    ctx.beginPath();
    ctx.rect(view.left, view.top, view.width, view.height);
    ctx.clip();

    ctx.beginPath();
    ctx.ellipse(c.x, c.y, rx, ry, screenRot, 0, Math.PI * 2);
    if (options.fill) {
      ctx.fillStyle = options.fill;
      ctx.fill();
    }
    ctx.setLineDash(options.dash || []);
    ctx.lineWidth = options.width || 1.8;
    ctx.strokeStyle = options.stroke || C.opt;
    ctx.stroke();
    ctx.restore();
  }

  function drawArrowScreen(ctx, ax, ay, bx, by, color, width = 2.2, dash = []) {
    const angle = Math.atan2(by - ay, bx - ax);
    const len = Math.hypot(bx - ax, by - ay);
    if (len < 3) return;
    ctx.save();
    ctx.strokeStyle = color;
    ctx.fillStyle = color;
    ctx.lineWidth = width;
    ctx.setLineDash(dash);
    ctx.beginPath();
    ctx.moveTo(ax, ay);
    ctx.lineTo(bx, by);
    ctx.stroke();

    const head = Math.min(8.6, len * 0.42);
    ctx.setLineDash([]);
    ctx.beginPath();
    ctx.moveTo(bx, by);
    ctx.lineTo(bx - head * Math.cos(angle - Math.PI / 7), by - head * Math.sin(angle - Math.PI / 7));
    ctx.lineTo(bx - head * Math.cos(angle + Math.PI / 7), by - head * Math.sin(angle + Math.PI / 7));
    ctx.closePath();
    ctx.fill();
    ctx.restore();
  }

  function drawLoopSprings(ctx, view, poses, sampleEdges, color, dash = [], width = 1.8) {
    ctx.save();
    ctx.beginPath();
    ctx.rect(view.left, view.top, view.width, view.height);
    ctx.clip();
    ctx.strokeStyle = color;
    ctx.lineWidth = width;
    ctx.setLineDash(dash);

    sampleEdges.forEach(([u, v, kind]) => {
      if (kind !== "loop" || !poses[u] || !poses[v]) return;
      const pU = view.toPt(poses[u]);
      const pV = view.toPt(poses[v]);
      const mx = (pU.x + pV.x) / 2;
      const my = (pU.y + pV.y) / 2;
      const dx = pV.x - pU.x;
      const dy = pV.y - pU.y;
      const len = Math.hypot(dx, dy) || 1;
      const bend = Math.min(18, Math.max(8, len * 0.22));
      const cx = mx - (dy / len) * bend;
      const cy = my + (dx / len) * bend;

      ctx.beginPath();
      ctx.moveTo(pU.x, pU.y);
      ctx.quadraticCurveTo(cx, cy, pV.x, pV.y);
      ctx.stroke();
    });
    ctx.restore();
  }

  /* ---------- Overview ---------- */

  function drawOverview(ctx, region) {
    const ch1 = DATA.chapter1_pose_graph;
    const view = createWorldView(
      region,
      { xMin: -12.6, xMax: 17.8, yMin: -5.2, yMax: 23.8 },
      { left: 36, right: 14, top: 12, bottom: 22 }
    );
    drawWorldGrid(ctx, view, 5, 5, 20.5);

    drawPolylineWorld(ctx, view, ch1.true_poses, { color: C.trueLine, width: 2.0, dash: [6, 4] });
    drawPolylineWorld(ctx, view, ch1.dr_poses, { color: C.dr, width: 2.1, alpha: 0.8 });
    drawPoseNodes(ctx, view, ch1.dr_poses, C.dr, 2.5, 2, 0.72);

    // Tension lines between drifted loop closures (faint red) + relaxed loop arcs on opt
    drawLoopSprings(ctx, view, ch1.dr_poses, ch1.sample_edges, "rgba(220, 38, 38, 0.35)", [4, 3], 1.4);
    drawPolylineWorld(ctx, view, ch1.opt_poses, { color: C.opt, width: 3.0, halo: true });
    drawPoseNodes(ctx, view, ch1.opt_poses, C.opt, 3.0, 2, 0.95);
    drawLoopSprings(ctx, view, ch1.opt_poses, ch1.sample_edges, "rgba(109, 40, 217, 0.75)", [], 1.8);

    DATA.meta.rfid.forEach(([lx, ly], idx) => {
      drawTrueRfid(ctx, view, lx, ly, `L${idx}`, true, RFID_OFFSETS[idx]);
    });
    drawAnchorPin(ctx, view, ch1.opt_poses[0], "");

    drawPill(
      ctx,
      view.left + view.width / 2,
      view.top + 15,
      `51 节点全局平差：初值 ${ch1.dr_rmse.toFixed(2)}m → 图优化 ${ch1.opt_rmse.toFixed(2)}m (-${ch1.rmse_drop_pct}%)`,
      { bg: "rgba(230, 245, 242, 0.96)", border: "#86efac", color: "#115e59" }
    );
  }

  /* ---------- Chapter 1: Pose Graph Before vs After + Retroactive Error Chart ---------- */

  function drawNodeErrorChart(ctx, box, ch1, viewStage) {
    const m = { left: 48, right: 20, top: 24, bottom: 26 };
    const plotX = box.x + m.left;
    const plotY = box.y + m.top;
    const plotW = box.w - m.left - m.right;
    const plotH = box.h - m.top - m.bottom;
    const yCeil = 5.5;

    ctx.save();
    ctx.fillStyle = C.inkSoft;
    ctx.font = `700 11px ${FONT}`;
    ctx.textAlign = "left";
    ctx.textBaseline = "bottom";
    ctx.fillText(
      `全历史 51 节点定位误差对比 (t=0~100s)：橙线初值 hxDR (${ch1.dr_rmse.toFixed(3)}m) vs 青线全局图优化 (${ch1.opt_rmse.toFixed(3)}m)`,
      plotX,
      plotY - 6
    );

    ctx.fillStyle = "#fbfdff";
    ctx.fillRect(plotX, plotY, plotW, plotH);

    // Highlight t = 20s..40s historical retroactive zone
    const x20 = plotX + (20 / 100) * plotW;
    const x40 = plotX + (40 / 100) * plotW;
    ctx.fillStyle = "rgba(15, 118, 110, 0.07)";
    ctx.fillRect(x20, plotY, x40 - x20, plotH);

    ctx.strokeStyle = "#cbd6e4";
    ctx.strokeRect(plotX, plotY, plotW, plotH);

    const toX = (t) => plotX + (t / 100.0) * plotW;
    const toY = (v) => plotY + plotH - (Math.min(yCeil, v) / yCeil) * plotH;

    // DR orange curve
    ctx.strokeStyle = C.dr;
    ctx.lineWidth = viewStage === "before" ? 2.6 : 1.7;
    ctx.globalAlpha = viewStage === "before" ? 1.0 : 0.65;
    ctx.beginPath();
    ch1.dr_node_errs.forEach(([t, e], i) => {
      if (i === 0) ctx.moveTo(toX(t), toY(e));
      else ctx.lineTo(toX(t), toY(e));
    });
    ctx.stroke();

    // Opt teal curve (shown bold in "after", faint preview or hidden? Show bold in "after", dashed preview in "before")
    ctx.strokeStyle = C.opt;
    ctx.lineWidth = viewStage === "after" ? 2.8 : 1.5;
    ctx.globalAlpha = viewStage === "after" ? 1.0 : 0.45;
    ctx.setLineDash(viewStage === "after" ? [] : [4, 4]);
    ctx.beginPath();
    ch1.opt_node_errs.forEach(([t, e], i) => {
      if (i === 0) ctx.moveTo(toX(t), toY(e));
      else ctx.lineTo(toX(t), toY(e));
    });
    ctx.stroke();
    ctx.setLineDash([]);
    ctx.globalAlpha = 1.0;

    if (viewStage === "after") {
      drawArrowScreen(ctx, (x20 + x40) / 2, toY(2.25), (x20 + x40) / 2, toY(0.28), C.opt, 2.0);
      drawPill(
        ctx,
        (x20 + x40) / 2 + 86,
        plotY + 20,
        "20~40s 早期旧位姿同步反向修平!",
        { bg: "#eaf8f1", border: "#86efac", color: "#065f46", font: `650 9.5px ${FONT}`, height: 18 }
      );
    }

    ctx.fillStyle = C.muted;
    ctx.font = `500 9.5px ${MONO}`;
    ctx.textAlign = "right";
    ctx.textBaseline = "middle";
    [0, 2.5, 5.0].forEach((v) => {
      ctx.fillText(`${v}m`, plotX - 6, toY(v));
    });
    ctx.textAlign = "center";
    ctx.textBaseline = "top";
    [0, 20, 40, 60, 80, 100].forEach((t) => {
      ctx.fillText(`${t}s`, toX(t), plotY + plotH + 5);
    });
    ctx.restore();
  }

  function drawChapter1(ctx, region, state) {
    const ch1 = DATA.chapter1_pose_graph;
    const topH = Math.round(region.h * 0.65);
    const worldBox = { x: region.x, y: region.y, w: region.w, h: topH };
    const botBox = { x: region.x, y: region.y + topH + 4, w: region.w, h: region.h - topH - 4 };

    const view = createWorldView(
      worldBox,
      { xMin: -12.8, xMax: 18.2, yMin: -5.4, yMax: 24.2 },
      { left: 42, right: 18, top: 14, bottom: 24 }
    );
    drawWorldGrid(ctx, view, 5, 5, 20.5);

    drawPolylineWorld(ctx, view, ch1.true_poses, { color: C.trueLine, width: 2.0, dash: [6, 4] });

    DATA.meta.rfid.forEach(([lx, ly], idx) => {
      drawTrueRfid(ctx, view, lx, ly, `LM#${idx}`, true, RFID_OFFSETS[idx]);
    });

    if (state.viewStage === "before") {
      if (state.showLoopEdges) {
        drawLoopSprings(ctx, view, ch1.dr_poses, ch1.sample_edges, C.tension, [5, 3], 2.0);
      }
      drawPolylineWorld(ctx, view, ch1.dr_poses, { color: C.dr, width: 2.8, halo: true });
      drawPoseNodes(ctx, view, ch1.dr_poses, C.dr, 3.3, 1);
      drawAnchorPin(ctx, view, ch1.dr_poses[0], "V0 原点锚");

      const pEnd = view.toPt(ch1.dr_poses[50]);
      drawPill(ctx, pEnd.x - 56, pEnd.y + 18, `V50 偏离 ${ch1.dr_final_err.toFixed(2)}m`, {
        bg: "#fff1f0",
        border: "#f2c1bc",
        color: "#b42318",
        font: `650 9.5px ${MONO}`,
      });
    } else {
      drawPolylineWorld(ctx, view, ch1.dr_poses, { color: "#94a3b8", width: 1.8, dash: [4, 4], alpha: 0.55 });
      drawPoseNodes(ctx, view, ch1.dr_poses, "#94a3b8", 2.4, 2, 0.45);

      if (state.showLoopEdges) {
        drawLoopSprings(ctx, view, ch1.opt_poses, ch1.sample_edges, C.purple, [], 2.0);
      }
      drawPolylineWorld(ctx, view, ch1.opt_poses, { color: C.opt, width: 3.1, halo: true });
      drawPoseNodes(ctx, view, ch1.opt_poses, C.opt, 3.3, 1);
      drawAnchorPin(ctx, view, ch1.opt_poses[0], "V0 原点锚");
    }

    drawPill(
      ctx,
      view.left + view.width / 2,
      view.top + 15,
      state.viewStage === "before"
        ? `优化前 hxDR：跨圈回环橡皮筋紧绷撕裂 · 总能量 χ² = 2,976,505 · RMSE = ${ch1.dr_rmse.toFixed(3)}m`
        : `6 轮图优化收敛：弹簧网松弛归位 · χ² 暴跌至 ${ch1.final_cost.toFixed(1)} · 全史 RMSE = ${ch1.opt_rmse.toFixed(3)}m!`,
      {
        bg: state.viewStage === "before" ? "#fff7ed" : "#e6f5f2",
        border: state.viewStage === "before" ? "#fdba74" : "#86efac",
        color: state.viewStage === "before" ? "#9a3412" : "#115e59",
      }
    );

    drawNodeErrorChart(ctx, botBox, ch1, state.viewStage);
  }

  /* ---------- Chapter 2: Virtual Landmark-Pair Edge Geometry (calc_edge) ---------- */

  function drawChapter2(ctx, region, state) {
    const ch2 = DATA.chapter2_virtual_edge;
    const snap = state.stage === "before" ? ch2.before : ch2.after;

    const view = createWorldView(
      region,
      { xMin: -1.6, xMax: 12.8, yMin: -8.2, yMax: 2.8 },
      { left: 42, right: 18, top: 18, bottom: 26 }
    );
    drawWorldGrid(ctx, view, 2, 2, 2.0);

    // True Landmark #0
    drawTrueRfid(ctx, view, ch2.lm_true_xy[0], ch2.lm_true_xy[1], "真实 LM#0 (10, -2)", true, {
      dx: 24,
      dy: -24,
    });

    const p1 = view.toPt(snap.p1_xy);
    const p2 = view.toPt(snap.p2_xy);
    const proj1 = view.toPt(snap.proj1_xy);
    const proj2 = view.toPt(snap.proj2_xy);

    if (state.stage === "after") {
      // Show ghost of drifted V33 and pull arrow
      const p2Old = view.toPt(ch2.before.p2_xy);
      ctx.save();
      ctx.beginPath();
      ctx.arc(p2Old.x, p2Old.y, 5.5, 0, Math.PI * 2);
      ctx.fillStyle = "rgba(194, 65, 12, 0.35)";
      ctx.fill();
      ctx.restore();
      drawArrowScreen(ctx, p2Old.x, p2Old.y, p2.x, p2.y, C.opt, 2.4, [4, 3]);
      drawPill(ctx, p2Old.x + 26, p2Old.y + 20, "原漂移 V33 (0.43, -3.32)", {
        bg: "rgba(255,255,255,0.9)",
        border: "#cbd5e1",
        color: C.muted,
        font: `600 9.5px ${MONO}`,
      });
    }

    // Virtual spring connecting V2 and V33 directly
    ctx.save();
    ctx.strokeStyle = state.stage === "before" ? "rgba(220, 38, 38, 0.55)" : "rgba(109, 40, 217, 0.75)";
    ctx.lineWidth = 2.2;
    ctx.setLineDash([5, 4]);
    ctx.beginPath();
    ctx.moveTo(p1.x, p1.y);
    ctx.lineTo(p2.x, p2.y);
    ctx.stroke();
    ctx.restore();

    // Sightline 1: V2 -> proj1
    ctx.save();
    ctx.strokeStyle = "#0f766e";
    ctx.lineWidth = 2.0;
    ctx.setLineDash([6, 4]);
    ctx.beginPath();
    ctx.moveTo(p1.x, p1.y);
    ctx.lineTo(proj1.x, proj1.y);
    ctx.stroke();
    ctx.restore();

    // Sightline 2: V33 -> proj2
    ctx.save();
    ctx.strokeStyle = state.stage === "before" ? C.dr : C.purple;
    ctx.lineWidth = 2.0;
    ctx.setLineDash([6, 4]);
    ctx.beginPath();
    ctx.moveTo(p2.x, p2.y);
    ctx.lineTo(proj2.x, proj2.y);
    ctx.stroke();
    ctx.restore();

    // 3-sigma uncertainty circles around projected landmarks
    if (state.showCov) {
      drawCovEllipse(ctx, view, snap.proj1_xy, ch2.cov_ell_3sigma, {
        fill: "rgba(15, 118, 110, 0.12)",
        stroke: "#0f766e",
        width: 1.6,
      });
      drawCovEllipse(ctx, view, snap.proj2_xy, ch2.cov_ell_3sigma, {
        fill: state.stage === "before" ? "rgba(194, 65, 12, 0.12)" : "rgba(109, 40, 217, 0.12)",
        stroke: state.stage === "before" ? C.dr : C.purple,
        width: 1.6,
      });
    }

    drawEstLandmarkCross(ctx, view, snap.proj1_xy[0], snap.proj1_xy[1], "#0f766e", 6.0);
    drawEstLandmarkCross(
      ctx,
      view,
      snap.proj2_xy[0],
      snap.proj2_xy[1],
      state.stage === "before" ? C.dr : C.purple,
      6.0
    );

    // Pose vertices V2 & V33
    ctx.save();
    ctx.beginPath();
    ctx.arc(p1.x, p1.y, 7.0, 0, Math.PI * 2);
    ctx.fillStyle = "#0f766e";
    ctx.fill();
    ctx.lineWidth = 2;
    ctx.strokeStyle = "#fff";
    ctx.stroke();

    ctx.beginPath();
    ctx.arc(p2.x, p2.y, 7.0, 0, Math.PI * 2);
    ctx.fillStyle = state.stage === "before" ? C.dr : C.purple;
    ctx.fill();
    ctx.lineWidth = 2;
    ctx.strokeStyle = "#fff";
    ctx.stroke();
    ctx.restore();

    // Labels positioned cleanly in open regions
    drawPill(ctx, p1.x + 22, p1.y - 24, `V2 (t=4s · [${snap.p1_xy[0].toFixed(2)}, ${snap.p1_xy[1].toFixed(2)}])`, {
      bg: "#e6f5f2",
      border: "#86efac",
      color: "#115e59",
      font: `650 10px ${MONO}`,
    });

    if (state.stage === "before") {
      drawPill(ctx, p2.x + 36, p2.y - 24, `V33 (t=66s · [${snap.p2_xy[0].toFixed(2)}, ${snap.p2_xy[1].toFixed(2)}])`, {
        bg: "#fff3ed",
        border: "#fdba74",
        color: "#9a3412",
        font: `650 10px ${MONO}`,
      });
      drawPill(ctx, proj1.x + 42, proj1.y + 24, `m̂₁ (${snap.proj1_xy[0].toFixed(2)}, ${snap.proj1_xy[1].toFixed(2)})`, {
        bg: "#e6f5f2",
        border: "#86efac",
        color: "#115e59",
        font: `650 9.5px ${MONO}`,
      });
      drawPill(ctx, proj2.x + 12, proj2.y + 24, `m̂₂ (${snap.proj2_xy[0].toFixed(2)}, ${snap.proj2_xy[1].toFixed(2)})`, {
        bg: "#fff3ed",
        border: "#fdba74",
        color: "#9a3412",
        font: `650 9.5px ${MONO}`,
      });

      // Red tear vector e = m2_hat - m1_hat
      drawArrowScreen(ctx, proj1.x, proj1.y, proj2.x, proj2.y, C.tension, 3.0);
      drawPill(
        ctx,
        (proj1.x + proj2.x) / 2 - 78,
        (proj1.y + proj2.y) / 2 - 4,
        `撕裂残差 ||e|| = ${snap.e_norm.toFixed(2)}m`,
        { bg: "#fff1f0", border: "#f2c1bc", color: "#b42318", font: `700 10px ${MONO}` }
      );
    } else {
      drawPill(ctx, p2.x - 58, p2.y + 26, `V33 归位 [${snap.p2_xy[0].toFixed(2)}, ${snap.p2_xy[1].toFixed(2)}]`, {
        bg: "#f5f3ff",
        border: "#c4b5fd",
        color: "#5b21b6",
        font: `650 10px ${MONO}`,
      });
      drawPill(
        ctx,
        proj2.x - 16,
        proj2.y + 28,
        `m̂₁ ≈ m̂₂ 合拢! ||e|| = ${snap.e_norm.toFixed(3)}m`,
        { bg: "#eaf8f1", border: "#047857", color: "#065f46", font: `700 10px ${MONO}` }
      );
    }

    // Bottom-left equation inset card in open space [-1.4..4.5, -8..-6]
    const bx = view.left + 10;
    const by = view.top + view.height - 80;
    ctx.save();
    roundRectPath(ctx, bx, by, 248, 70, 11);
    ctx.fillStyle = "rgba(255, 255, 255, 0.95)";
    ctx.fill();
    ctx.strokeStyle = "#cbd6e4";
    ctx.stroke();

    ctx.fillStyle = C.opt;
    ctx.font = `750 9.5px ${FONT}`;
    ctx.textAlign = "left";
    ctx.textBaseline = "top";
    ctx.fillText("calc_edge 虚拟测量边公式：", bx + 10, by + 8);
    ctx.font = `700 9px ${MONO}`;
    ctx.fillStyle = C.ink;
    ctx.fillText("e₁₂ = (x₂ + d₂u₂) - (x₁ + d₁u₁)", bx + 10, by + 28);
    ctx.fillText("Ω₁₂ = (R₁ΣR₁ᵀ + R₂ΣR₂ᵀ)⁻¹", bx + 10, by + 47);
    ctx.restore();

    drawPill(
      ctx,
      view.left + view.width / 2,
      view.top + 16,
      state.stage === "before"
        ? `优化前撕裂态：同一颗 LM#0 反投分裂 ${snap.e_norm.toFixed(3)}m · 单边势能 eᵀΩe = ${snap.cost.toFixed(1)}`
        : `优化后合拢态：V33 被拉回正轨，两束视线交汇 · 残差缩至 ${snap.e_norm.toFixed(3)}m (eᵀΩe = ${snap.cost.toFixed(3)})`,
      {
        bg: state.stage === "before" ? "#fff1f0" : "#e6f5f2",
        border: state.stage === "before" ? "#f2c1bc" : "#86efac",
        color: state.stage === "before" ? "#b42318" : "#115e59",
      }
    );
  }

  /* ---------- Chapter 3: 6-Node Ring & 18x18 (6x6 Block) Hessian Assembly ---------- */

  function drawHessianMatrixCard(ctx, box, ch3, state) {
    ctx.save();
    roundRectPath(ctx, box.x + 4, box.y + 8, box.w - 8, box.h - 16, 15);
    ctx.fillStyle = "#f8fafc";
    ctx.fill();
    ctx.strokeStyle = "#cbd6e4";
    ctx.lineWidth = 1.2;
    ctx.stroke();

    const n = ch3.n_nodes; // 6 blocks (18x18)
    // Track block states: "zero" | "local" | "loop" | "anchor"
    const blockKind = Array.from({ length: n }, () => Array(n).fill("zero"));
    const blockTag = Array.from({ length: n }, () => Array(n).fill(""));

    ch3.edges.forEach((ed) => {
      if (!state.activeKeys.includes(ed.key)) return;
      const { u, v, kind } = ed;
      if (kind === "loop") {
        blockKind[u][u] = "loop_diag";
        blockKind[v][v] = "loop_diag";
        blockKind[u][v] = "loop_off";
        blockKind[v][u] = "loop_off";
        blockTag[u][v] = "AᵀΩB";
        blockTag[v][u] = "BᵀΩA";
        blockTag[u][u] = "+AᵀΩA";
        blockTag[v][v] = "+BᵀΩB";
      } else {
        if (blockKind[u][u] === "zero") blockKind[u][u] = "local_diag";
        if (blockKind[v][v] === "zero") blockKind[v][v] = "local_diag";
        blockKind[u][v] = "local_off";
        blockKind[v][u] = "local_off";
        blockTag[u][v] = "AᵀΩB";
        blockTag[v][u] = "BᵀΩA";
        if (!blockTag[u][u]) blockTag[u][u] = "AᵀΩA";
        if (!blockTag[v][v]) blockTag[v][v] = "BᵀΩB";
      }
    });

    if (state.anchorOrigin) {
      blockKind[0][0] = blockKind[0][0] === "loop_diag" ? "loop_diag" : "anchor_diag";
      blockTag[0][0] = blockTag[0][0] ? "+I₃锚" : "+I₃";
    }

    let nonZeroBlocks = 0;
    for (let r = 0; r < n; r++) {
      for (let c = 0; c < n; c++) {
        if (blockKind[r][c] !== "zero") nonZeroBlocks++;
      }
    }

    ctx.fillStyle = C.ink;
    ctx.font = `800 12px ${FONT}`;
    ctx.textAlign = "center";
    ctx.textBaseline = "middle";
    ctx.fillText("全局信息矩阵 H (18×18 = 6×6 个 3×3 分块)", box.x + box.w / 2, box.y + 28);

    const gridAvailW = box.w - 64;
    const gridAvailH = box.h - 118;
    const cell = Math.floor(Math.min(gridAvailW / n, gridAvailH / n));
    const gridW = cell * n;
    const mLeft = Math.round(box.x + (box.w - gridW) / 2 + 10);
    const mTop = box.y + 58;

    for (let i = 0; i < n; i++) {
      ctx.font = `750 10.5px ${MONO}`;
      ctx.fillStyle = C.inkSoft;
      ctx.textAlign = "center";
      ctx.fillText(`V${i}`, mLeft + (i + 0.5) * cell, mTop - 12);
      ctx.textAlign = "right";
      ctx.fillText(`V${i}`, mLeft - 7, mTop + (i + 0.5) * cell);
    }

    for (let r = 0; r < n; r++) {
      for (let c = 0; c < n; c++) {
        const k = blockKind[r][c];
        const x = mLeft + c * cell;
        const y = mTop + r * cell;

        let fill = "#ffffff";
        let stroke = "#dbe3ee";
        let textCol = "#cbd5e1";
        let lw = 1.0;

        if (k === "local_diag") {
          fill = "rgba(15, 118, 110, 0.22)";
          stroke = "#0f766e";
          textCol = "#115e59";
          lw = 1.6;
        } else if (k === "local_off") {
          fill = "rgba(15, 118, 110, 0.13)";
          stroke = "#0f766e";
          textCol = "#0f766e";
          lw = 1.5;
        } else if (k === "loop_diag") {
          fill = "rgba(109, 40, 217, 0.22)";
          stroke = "#6d28d9";
          textCol = "#5b21b6";
          lw = 1.8;
        } else if (k === "loop_off") {
          fill = "rgba(109, 40, 217, 0.28)";
          stroke = "#6d28d9";
          textCol = "#4c1d95";
          lw = 2.0;
        } else if (k === "anchor_diag") {
          fill = "rgba(29, 78, 216, 0.18)";
          stroke = "#1d4ed8";
          textCol = "#1e40af";
          lw = 1.8;
        }

        ctx.fillStyle = fill;
        ctx.fillRect(x, y, cell, cell);

        // Faint 3x3 subgrid inside each pose block
        ctx.strokeStyle = k === "zero" ? "rgba(226, 232, 240, 0.55)" : "rgba(100, 116, 139, 0.18)";
        ctx.lineWidth = 0.7;
        for (let s = 1; s < 3; s++) {
          ctx.beginPath();
          ctx.moveTo(x + (cell * s) / 3, y);
          ctx.lineTo(x + (cell * s) / 3, y + cell);
          ctx.moveTo(x, y + (cell * s) / 3);
          ctx.lineTo(x + cell, y + (cell * s) / 3);
          ctx.stroke();
        }

        ctx.strokeStyle = stroke;
        ctx.lineWidth = lw;
        ctx.strokeRect(x + 0.5, y + 0.5, cell - 1, cell - 1);

        ctx.font = k === "zero" ? `600 10px ${MONO}` : `750 9.5px ${MONO}`;
        ctx.fillStyle = textCol;
        ctx.textAlign = "center";
        ctx.textBaseline = "middle";
        ctx.fillText(k === "zero" ? "0" : blockTag[r][c], x + cell / 2, y + cell / 2);
      }
    }

    drawPill(
      ctx,
      box.x + box.w / 2,
      box.y + box.h - 26,
      `非零 3×3 分块: ${nonZeroBlocks}/36 · 零分块: ${36 - nonZeroBlocks}/36 (${Math.round(((36 - nonZeroBlocks) / 36) * 100)}% 空白!)`,
      {
        bg: "#f5f3ff",
        border: "#c4b5fd",
        color: "#5b21b6",
        font: `700 10px ${MONO}`,
        minX: box.x + 8,
        maxX: box.x + box.w - 8,
      }
    );
    ctx.restore();
  }

  function drawChapter3(ctx, region, state) {
    const ch3 = DATA.chapter3_assembly;
    const leftW = Math.round(region.w * 0.47);
    const graphBox = { x: region.x, y: region.y, w: leftW, h: region.h };
    const matBox = { x: region.x + leftW, y: region.y, w: region.w - leftW, h: region.h };

    const view = createWorldView(
      graphBox,
      { xMin: -5.2, xMax: 13.2, yMin: -3.4, yMax: 18.8 },
      { left: 34, right: 10, top: 18, bottom: 26 }
    );
    drawWorldGrid(ctx, view, 5, 5, 15.5);

    // Draw edges
    ch3.edges.forEach((ed) => {
      const active = state.activeKeys.includes(ed.key);
      const pU = view.toPt(ch3.nodes_xy[ed.u]);
      const pV = view.toPt(ch3.nodes_xy[ed.v]);
      ctx.save();
      if (!active) {
        ctx.strokeStyle = "#cbd5e1";
        ctx.lineWidth = 1.5;
        ctx.setLineDash([4, 4]);
      } else if (ed.kind === "loop") {
        ctx.strokeStyle = C.purple;
        ctx.lineWidth = 3.2;
        ctx.setLineDash([]);
      } else {
        ctx.strokeStyle = C.opt;
        ctx.lineWidth = 2.8;
        ctx.setLineDash([]);
      }
      ctx.beginPath();
      ctx.moveTo(pU.x, pU.y);
      ctx.lineTo(pV.x, pV.y);
      ctx.stroke();
      ctx.restore();
    });

    // Draw 6 nodes V0..V5
    const nodeOffsets = [
      { dx: 0, dy: 22 },   // V0 [0, 0]
      { dx: 24, dy: 18 },  // V1 [6.8, 1.5]
      { dx: 26, dy: 0 },   // V2 [9.8, 7.6]
      { dx: 0, dy: -22 },  // V3 [5.2, 13.8]
      { dx: -24, dy: -16 },// V4 [-1.8, 11.2]
      { dx: -26, dy: 0 },  // V5 [-1.4, 3.2]
    ];

    ch3.nodes_xy.forEach((xy, idx) => {
      const p = view.toPt(xy);
      const isOrigin = idx === 0 && state.anchorOrigin;
      ctx.save();
      ctx.beginPath();
      ctx.arc(p.x, p.y, 9.5, 0, Math.PI * 2);
      ctx.fillStyle = isOrigin ? "#1d4ed8" : "#0f766e";
      ctx.fill();
      ctx.lineWidth = 2.2;
      ctx.strokeStyle = "#fff";
      ctx.stroke();

      ctx.font = `750 10px ${MONO}`;
      ctx.fillStyle = "#fff";
      ctx.textAlign = "center";
      ctx.textBaseline = "middle";
      ctx.fillText(`V${idx}`, p.x, p.y + 0.5);
      ctx.restore();

      const off = nodeOffsets[idx];
      ctx.save();
      ctx.font = `700 10px ${MONO}`;
      ctx.fillStyle = isOrigin ? "#1e40af" : C.inkSoft;
      ctx.textAlign = "center";
      ctx.textBaseline = "middle";
      ctx.fillText(isOrigin ? "V0 (+I₃锚)" : `V${idx}`, p.x + off.dx, p.y + off.dy);
      ctx.restore();
    });

    drawPill(
      ctx,
      view.left + view.width / 2,
      view.top + 16,
      `左图激活 ${state.activeKeys.length} 条边 → 右图同步点亮四宫格`,
      {
        bg: "#eaf8f1",
        border: "#86efac",
        color: "#065f46",
        minX: view.left + 6,
        maxX: view.left + view.width - 6,
      }
    );

    drawHessianMatrixCard(ctx, matBox, ch3, state);
  }

  /* ---------- Chapter 4: Direct Canvas Hit-Testing on Loop-Closure Anchor ---------- */

  function hitTestChapter4(px, py) {
    let bestId = null;
    let bestDist = Infinity;
    for (const t of ch4HitTargets) {
      const d = Math.hypot(px - t.x, py - t.y);
      if (d <= t.r && d < bestDist) {
        bestDist = d;
        bestId = t.id;
      }
    }
    return bestId;
  }

  function drawChapter4(ctx, region, state) {
    const ch4 = DATA.chapter4_hit_test;
    const revealed = state.pickedId !== null;
    const view = createWorldView(
      region,
      { xMin: -13.0, xMax: 16.8, yMin: -6.4, yMax: 22.8 },
      { left: 42, right: 18, top: 18, bottom: 26 }
    );
    drawWorldGrid(ctx, view, 5, 5, 20.5);

    ch4HitTargets = [];

    // Local range circle around LM#0 [10, -2]
    const pLm = view.toPt(ch4.lm0_xy);
    ctx.save();
    ctx.beginPath();
    ctx.rect(view.left, view.top, view.width, view.height);
    ctx.clip();
    ctx.beginPath();
    ctx.arc(pLm.x, pLm.y, ch4.local_range * view.scale, 0, Math.PI * 2);
    ctx.fillStyle = "rgba(217, 119, 6, 0.06)";
    ctx.fill();
    ctx.strokeStyle = "rgba(217, 119, 6, 0.45)";
    ctx.setLineDash([6, 4]);
    ctx.lineWidth = 1.5;
    ctx.stroke();
    ctx.restore();

    drawTrueRfid(ctx, view, ch4.lm0_xy[0], ch4.lm0_xy[1], "重逢路标 LM#0 (测程 14.5m)", true, {
      dx: -12,
      dy: 18,
    });

    // True loop reference + drifted sub-trace V0..V31
    drawPolylineWorld(ctx, view, ch4.true_sub_trace, { color: C.trueLine, width: 1.8, dash: [6, 4], alpha: 0.7 });
    drawPolylineWorld(ctx, view, ch4.dr_sub_trace, { color: C.dr, width: 2.5 });
    drawPoseNodes(ctx, view, ch4.dr_sub_trace, "#94a3b8", 2.4, 2, 0.65);

    // Current drifted robot node V31
    const pCur = view.toPt(ch4.cur_node.xy);
    ctx.save();
    ctx.strokeStyle = "rgba(217, 119, 6, 0.6)";
    ctx.lineWidth = 1.6;
    ctx.setLineDash([4, 3]);
    ctx.beginPath();
    ctx.moveTo(pCur.x, pCur.y);
    ctx.lineTo(pLm.x, pLm.y);
    ctx.stroke();
    ctx.restore();

    ctx.save();
    ctx.beginPath();
    ctx.arc(pCur.x, pCur.y, 7.6, 0, Math.PI * 2);
    ctx.fillStyle = "#b42318";
    ctx.fill();
    ctx.lineWidth = 2.2;
    ctx.strokeStyle = "#fff";
    ctx.stroke();
    ctx.restore();
    drawPill(ctx, pCur.x + 18, pCur.y + 24, `当前 V31 (t=62s · 已漂移 ${ch4.cur_node.drift_m.toFixed(2)}m)`, {
      bg: "#fff1f0",
      border: "#f2c1bc",
      color: "#b42318",
      font: `700 9.5px ${MONO}`,
    });

    const candOffsets = {
      V1: { dx: 30, dy: -24 },
      V10: { dx: 12, dy: -22 },
      V18: { dx: 0, dy: -22 },
      V30: { dx: -56, dy: -22 },
    };

    ch4.candidates.forEach((cand) => {
      const p = view.toPt(cand.xy);
      ch4HitTargets.push({ id: cand.id, x: p.x, y: p.y, r: 28 });

      const isBest = cand.id === ch4.best_id;
      const isPicked = cand.id === state.pickedId;

      let col = "#334155";
      let border = "#64748b";
      let bg = "rgba(255,255,255,0.95)";
      if (revealed) {
        if (isBest) {
          col = "#047857";
          border = "#047857";
          bg = "#eaf8f1";
        } else if (isPicked) {
          col = "#b42318";
          border = "#b42318";
          bg = "#fff1f0";
        }
      }

      // Draw candidate edge to V31 once revealed (or faint dashed before reveal)
      ctx.save();
      if (revealed && isBest) {
        ctx.strokeStyle = "#047857";
        ctx.lineWidth = 3.2;
        ctx.setLineDash([]);
      } else if (revealed && cand.co_visible) {
        ctx.strokeStyle = "#f59e0b";
        ctx.lineWidth = 2.0;
        ctx.setLineDash([4, 3]);
      } else {
        ctx.strokeStyle = "rgba(148, 163, 184, 0.45)";
        ctx.lineWidth = 1.4;
        ctx.setLineDash([4, 4]);
      }
      ctx.beginPath();
      ctx.moveTo(pCur.x, pCur.y);
      ctx.lineTo(p.x, p.y);
      ctx.stroke();
      ctx.restore();

      // Clickable ring + circle
      ctx.save();
      ctx.beginPath();
      ctx.arc(p.x, p.y, 13.5, 0, Math.PI * 2);
      ctx.fillStyle = revealed && isBest ? "rgba(4, 120, 87, 0.16)" : "rgba(15, 118, 110, 0.09)";
      ctx.fill();
      ctx.strokeStyle = border;
      ctx.lineWidth = 1.5;
      ctx.stroke();

      ctx.beginPath();
      ctx.arc(p.x, p.y, 6.8, 0, Math.PI * 2);
      ctx.fillStyle = col;
      ctx.fill();
      ctx.lineWidth = 2;
      ctx.strokeStyle = "#fff";
      ctx.stroke();
      ctx.restore();

      const off = candOffsets[cand.id];
      const txt = revealed
        ? cand.co_visible
          ? `${cand.id}: 张力 eᵀΩe = ${cand.tension_cost.toFixed(1)}`
          : `${cand.id}: 超出测程无共视 (0)`
        : `点击候选 ${cand.id} (t=${cand.node_idx * 2}s)`;
      drawPill(ctx, p.x + off.dx, p.y + off.dy, txt, {
        bg,
        border,
        color: col,
        font: `650 9.5px ${MONO}`,
      });
    });

    drawPill(
      ctx,
      view.left + view.width / 2,
      view.top + 16,
      revealed
        ? "揭晓：早期低漂移 V1 爆发 1,706.3 强回环张力（相邻 V30 因共漂移张力仅 23.7）！"
        : "直接点击画布上的历史节点 V1 / V10 / V18 / V30：连谁才能把整圈 4.14m 漂移拽回来？",
      { bg: "rgba(230, 245, 242, 0.96)", border: "#86efac", color: "#115e59" }
    );
  }

  /* ---------- Chapter 5: Gauge Freedom & Gauss-Newton Convergence ---------- */

  function transformRigid(pts, dx, dy, dthetaDeg) {
    const rad = (dthetaDeg * Math.PI) / 180;
    const c = Math.cos(rad);
    const s = Math.sin(rad);
    return pts.map(([x, y]) => [x * c - y * s + dx, x * s + y * c + dy]);
  }

  function drawCostConvergenceChart(ctx, box, ch5, activeIter) {
    const m = { left: 54, right: 20, top: 24, bottom: 26 };
    const plotX = box.x + m.left;
    const plotY = box.y + m.top;
    const plotW = box.w - m.left - m.right;
    const plotH = box.h - m.top - m.bottom;

    const logMin = 2.5; // 10^2.5 ≈ 316
    const logMax = 6.7; // 10^6.7 ≈ 5,000,000

    ctx.save();
    ctx.fillStyle = C.inkSoft;
    ctx.font = `700 11px ${FONT}`;
    ctx.textAlign = "left";
    ctx.textBaseline = "bottom";
    ctx.fillText(
      "Gauss-Newton 迭代总势能 χ²(itr) 对数收敛曲线 (dx = -H⁻¹b · 收敛阈值 ||dx||² < 10⁻⁵)",
      plotX,
      plotY - 6
    );

    ctx.fillStyle = "#fbfdff";
    ctx.fillRect(plotX, plotY, plotW, plotH);
    ctx.strokeStyle = "#cbd6e4";
    ctx.strokeRect(plotX, plotY, plotW, plotH);

    const iters = ch5.iters;
    const toX = (itr) => plotX + (itr / (iters.length - 1)) * plotW;
    const toY = (cost) => {
      const lv = Math.log10(Math.max(1, cost));
      return plotY + plotH - ((lv - logMin) / (logMax - logMin)) * plotH;
    };

    ctx.strokeStyle = C.opt;
    ctx.lineWidth = 2.5;
    ctx.beginPath();
    iters.forEach((item, i) => {
      const x = toX(item.iter);
      const y = toY(item.cost);
      if (i === 0) ctx.moveTo(x, y);
      else ctx.lineTo(x, y);
    });
    ctx.stroke();

    iters.forEach((item) => {
      const x = toX(item.iter);
      const y = toY(item.cost);
      const isCur = item.iter === activeIter;
      ctx.beginPath();
      ctx.arc(x, y, isCur ? 6.5 : 4.2, 0, Math.PI * 2);
      ctx.fillStyle = isCur ? "#b42318" : C.opt;
      ctx.fill();
      ctx.lineWidth = 1.8;
      ctx.strokeStyle = "#fff";
      ctx.stroke();
    });

    const curObj = iters[activeIter] || iters[0];
    drawPill(
      ctx,
      toX(curObj.iter),
      Math.max(plotY + 15, toY(curObj.cost) - 18),
      `itr=${curObj.iter}: χ²=${curObj.cost >= 10000 ? Math.round(curObj.cost).toLocaleString() : curObj.cost.toFixed(1)}`,
      {
        bg: "#fff1f0",
        border: "#f2c1bc",
        color: "#b42318",
        font: `700 9.5px ${MONO}`,
        height: 18,
        minX: plotX + 6,
        maxX: plotX + plotW - 6,
      }
    );

    ctx.fillStyle = C.muted;
    ctx.font = `500 9.5px ${MONO}`;
    ctx.textAlign = "right";
    ctx.textBaseline = "middle";
    [
      [1e3, "10³"],
      [1e5, "10⁵"],
      [3e6, "3×10⁶"],
    ].forEach(([v, lbl]) => {
      ctx.fillText(lbl, plotX - 6, toY(v));
    });

    ctx.textAlign = "center";
    ctx.textBaseline = "top";
    iters.forEach((item) => {
      ctx.fillText(`第${item.iter}轮`, toX(item.iter), plotY + plotH + 5);
    });
    ctx.restore();
  }

  function drawChapter5(ctx, region, state) {
    const ch5 = DATA.chapter5_gauss_newton;
    const ch1 = DATA.chapter1_pose_graph;
    const snap = ch5.iters[state.iterIdx] || ch5.iters[6];

    const topH = Math.round(region.h * 0.65);
    const worldBox = { x: region.x, y: region.y, w: region.w, h: topH };
    const botBox = { x: region.x, y: region.y + topH + 4, w: region.w, h: region.h - topH - 4 };

    const view = createWorldView(
      worldBox,
      { xMin: -12.8, xMax: 18.6, yMin: -5.4, yMax: 24.2 },
      { left: 42, right: 18, top: 14, bottom: 24 }
    );
    drawWorldGrid(ctx, view, 5, 5, 20.5);

    drawPolylineWorld(ctx, view, ch1.true_poses, { color: C.trueLine, width: 2.0, dash: [6, 4] });
    if (state.iterIdx > 0) {
      drawPolylineWorld(ctx, view, ch5.iters[0].poses, {
        color: "#94a3b8",
        width: 1.7,
        dash: [4, 4],
        alpha: 0.55,
      });
    }

    // Optional Gauge-Freedom ghost copy (+4.2m, -1.8m, +14 deg) showing identical internal χ²!
    if (state.showGaugeGhost) {
      const ghostPoses = transformRigid(snap.poses, 4.2, -1.8, 14.0);
      drawPolylineWorld(ctx, view, ghostPoses, {
        color: C.purple,
        width: 2.3,
        dash: [5, 3],
        alpha: 0.72,
      });
      drawPoseNodes(ctx, view, ghostPoses, C.purple, 2.5, 3, 0.68);
      const pGhost = view.toPt([3.2, 9.6]);
      const pArc = view.toPt(ghostPoses[8]);
      drawArrowScreen(ctx, pGhost.x + 56, pGhost.y, pArc.x - 4, pArc.y, C.purple, 1.5, [3, 3]);
      drawPill(ctx, pGhost.x, pGhost.y, "未锚定漂移副本 (χ² 完全相同!)", {
        bg: "#f5f3ff",
        border: "#c4b5fd",
        color: "#5b21b6",
        font: `650 9.5px ${FONT}`,
        minX: view.left + 8,
        maxX: view.left + view.width - 8,
      });
    }

    drawPolylineWorld(ctx, view, snap.poses, {
      color: state.iterIdx === 0 ? C.dr : C.opt,
      width: 3.0,
      halo: true,
    });
    drawPoseNodes(ctx, view, snap.poses, state.iterIdx === 0 ? C.dr : C.opt, 3.0, 2);
    drawAnchorPin(ctx, view, snap.poses[0], "V0: H[0:3,0:3]+=I₃");

    DATA.meta.rfid.forEach(([lx, ly], idx) => {
      drawTrueRfid(ctx, view, lx, ly, `LM#${idx}`, true, RFID_OFFSETS[idx]);
    });

    const rmseMap = {
      0: ch1.dr_rmse,
      1: ch5.one_itr_rmse,
      2: 0.106,
      3: 0.106,
      6: ch5.full_itr_rmse,
    };
    const curRmse = rmseMap[snap.iter] ?? ch5.full_itr_rmse;

    drawPill(
      ctx,
      view.left + view.width / 2,
      view.top + 15,
      `Gauss-Newton 第 ${snap.iter} 轮：总势能 χ² = ${snap.cost >= 10000 ? Math.round(snap.cost).toLocaleString() : snap.cost.toFixed(2)} · 轨迹 RMSE = ${curRmse.toFixed(3)}m`,
      {
        bg: state.iterIdx === 0 ? "#fff7ed" : "#e6f5f2",
        border: state.iterIdx === 0 ? "#fdba74" : "#86efac",
        color: state.iterIdx === 0 ? "#9a3412" : "#115e59",
      }
    );

    drawCostConvergenceChart(ctx, botBox, ch5, snap.iter);
  }

  /* ---------- Chapter 6: Batch Windows (20s~100s) Loop-Closure Cliff ---------- */

  function drawWindowRmseChart(ctx, box, wins, activeKey) {
    const m = { left: 48, right: 20, top: 24, bottom: 26 };
    const plotX = box.x + m.left;
    const plotY = box.y + m.top;
    const plotW = box.w - m.left - m.right;
    const plotH = box.h - m.top - m.bottom;
    const yCeil = 3.6;

    ctx.save();
    ctx.fillStyle = C.inkSoft;
    ctx.font = `700 11px ${FONT}`;
    ctx.textAlign = "left";
    ctx.textBaseline = "bottom";
    ctx.fillText(
      "分段触发窗口全历史 RMSE 对照：注意 t=60s 首圈 360° 闭合时 RMSE 断崖跌至 0.031m!",
      plotX,
      plotY - 6
    );

    ctx.fillStyle = "#fbfdff";
    ctx.fillRect(plotX, plotY, plotW, plotH);
    ctx.strokeStyle = "#cbd6e4";
    ctx.strokeRect(plotX, plotY, plotW, plotH);

    const slotW = plotW / wins.length;
    const barW = Math.min(24, slotW * 0.26);
    const toY = (v) => plotY + plotH - (Math.min(yCeil, v) / yCeil) * plotH;

    wins.forEach((w, idx) => {
      const cx = plotX + (idx + 0.5) * slotW;
      const isCur = w.key === activeKey;

      if (isCur) {
        ctx.fillStyle = "rgba(15, 118, 110, 0.08)";
        ctx.fillRect(plotX + idx * slotW + 2, plotY + 1, slotW - 4, plotH - 2);
      }

      // DR bar (orange)
      const yDr = toY(w.dr_rmse);
      ctx.fillStyle = "rgba(194, 65, 12, 0.80)";
      ctx.fillRect(cx - barW - 2, yDr, barW, plotY + plotH - yDr);

      // Opt bar (teal)
      const yOpt = toY(w.opt_rmse);
      ctx.fillStyle = w.key === "t_60" ? "#047857" : C.opt;
      ctx.fillRect(cx + 2, yOpt, barW, Math.max(3, plotY + plotH - yOpt));

      ctx.font = `700 9.5px ${MONO}`;
      ctx.textAlign = "center";
      ctx.textBaseline = "bottom";
      ctx.fillStyle = C.dr;
      ctx.fillText(`${w.dr_rmse.toFixed(2)}`, cx - barW / 2 - 2, yDr - 2);
      ctx.fillStyle = "#065f46";
      ctx.fillText(`${w.opt_rmse.toFixed(2)}`, cx + barW / 2 + 2, yOpt - 2);

      ctx.fillStyle = isCur ? C.ink : C.muted;
      ctx.font = isCur ? `750 10px ${MONO}` : `500 9.5px ${MONO}`;
      ctx.textBaseline = "top";
      ctx.fillText(`t=${w.time_s}s (${w.n_nodes}点)`, cx, plotY + plotH + 5);
    });

    ctx.fillStyle = C.muted;
    ctx.font = `500 9.5px ${MONO}`;
    ctx.textAlign = "right";
    ctx.textBaseline = "middle";
    [0, 1.8, 3.6].forEach((v) => {
      ctx.fillText(`${v}m`, plotX - 6, toY(v));
    });
    ctx.restore();
  }

  function drawChapter6(ctx, region, state) {
    const ch6 = DATA.chapter6_windows;
    const ch1 = DATA.chapter1_pose_graph;
    const wins = ch6.windows;
    const win = wins.find((w) => w.key === state.winKey) || wins[2];

    const topH = Math.round(region.h * 0.65);
    const worldBox = { x: region.x, y: region.y, w: region.w, h: topH };
    const botBox = { x: region.x, y: region.y + topH + 4, w: region.w, h: region.h - topH - 4 };

    const view = createWorldView(
      worldBox,
      { xMin: -12.8, xMax: 18.2, yMin: -5.4, yMax: 24.2 },
      { left: 42, right: 18, top: 14, bottom: 24 }
    );
    drawWorldGrid(ctx, view, 5, 5, 20.5);

    const trueSub = ch1.true_poses.slice(0, win.n_nodes);
    drawPolylineWorld(ctx, view, ch1.true_poses, {
      color: "#cbd5e1",
      width: 1.5,
      dash: [4, 4],
    });
    drawPolylineWorld(ctx, view, trueSub, { color: C.trueLine, width: 2.1, dash: [6, 4] });
    drawPolylineWorld(ctx, view, win.dr_trace, { color: C.dr, width: 2.2, alpha: 0.82 });
    drawPolylineWorld(ctx, view, win.opt_trace, { color: C.opt, width: 3.1, halo: true });
    drawPoseNodes(ctx, view, win.opt_trace, C.opt, 3.1, 1);
    drawAnchorPin(ctx, view, win.opt_trace[0], "V0 原点锚");

    if (win.time_s >= 60.0) {
      const loopSubset = ch1.sample_edges.filter(
        ([u, v, k]) => k === "loop" && u < win.n_nodes && v < win.n_nodes
      );
      drawLoopSprings(ctx, view, win.opt_trace, loopSubset, C.purple, [], 2.0);
    }

    DATA.meta.rfid.forEach(([lx, ly], idx) => {
      drawTrueRfid(ctx, view, lx, ly, `LM#${idx}`, true, RFID_OFFSETS[idx]);
    });

    const msg =
      win.key === "t_60"
        ? `★ t=60s 首圈闭合奇观：31 个历史节点一口气反向压平至 RMSE = ${win.opt_rmse.toFixed(3)}m (仅 3.1 厘米)!`
        : win.time_s < 60
          ? `t=${win.time_s}s (${win.n_nodes} 节点 · 尚未闭合回环)：初值 ${win.dr_rmse.toFixed(3)}m vs 局部图解 ${win.opt_rmse.toFixed(3)}m`
          : `t=${win.time_s}s (${win.n_nodes} 节点 · ${win.n_edges} 条边)：初值 ${win.dr_rmse.toFixed(3)}m → 全局图优化 ${win.opt_rmse.toFixed(3)}m`;

    drawPill(ctx, view.left + view.width / 2, view.top + 15, msg, {
      bg: win.key === "t_60" ? "#eaf8f1" : "#e6f5f2",
      border: "#86efac",
      color: "#115e59",
    });

    drawWindowRmseChart(ctx, botBox, wins, win.key);
  }

  window.GraphSlamDraw = {
    prepareCanvas,
    drawOverview,
    drawChapter1,
    drawChapter2,
    drawChapter3,
    drawChapter4,
    hitTestChapter4,
    drawChapter5,
    drawChapter6,
  };
})();
