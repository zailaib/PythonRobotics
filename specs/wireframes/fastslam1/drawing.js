/* Rao-Blackwellized block-diagonal vs dense O(N^2) diagrams, per-particle 2x2
 * private map cards, candidate particle hit-testing, map-carrying resampling
 * combs, and N_eff(t) loop-closure timelines for the FastSLAM 1.0 wireframe.
 */
(() => {
  "use strict";

  const DATA = window.FASTSLAM1_WIREFRAME;
  const FONT = '"Noto Sans SC", "PingFang SC", "Microsoft YaHei", "WenQuanYi Micro Hei", system-ui, sans-serif';
  const MONO = "ui-monospace, SFMono-Regular, Menlo, Consolas, monospace";

  const C = {
    ink: "#14213d",
    inkSoft: "#475569",
    muted: "#8792a2",
    grid: "#e6edf5",
    trueLine: "#1d4ed8",
    drLine: "#475569",
    slam: "#b42318",
    particle: "#dc2626",
    rfid: "#d97706",
    lmEst: "#047857",
    teal: "#0f766e",
    purple: "#6d28d9",
    orange: "#c2410c",
  };

  // Non-overlapping label offsets for the 8 repository RFID landmarks
  const RFID_OFFSETS = [
    { dx: 0, dy: 14 },    // #0 [10, -2]
    { dx: 24, dy: 2 },    // #1 [15, 10]
    { dx: 24, dy: 0 },    // #2 [15, 15]
    { dx: 0, dy: -13 },   // #3 [10, 20]
    { dx: 0, dy: -13 },   // #4 [3, 15]
    { dx: 0, dy: -13 },   // #5 [-5, 20]
    { dx: -26, dy: 0 },   // #6 [-5, 5]
    { dx: 0, dy: -13 },   // #7 [-10, 15]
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
    bounds = { xMin: -14.8, xMax: 19.8, yMin: -4.8, yMax: 25.4 },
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
    ctx.strokeStyle = options.color || C.slam;
    ctx.globalAlpha = options.alpha ?? 1.0;
    ctx.lineWidth = options.width || 2.6;
    ctx.stroke();
    ctx.restore();
  }

  function drawCovEllipse(ctx, view, centerPt, ell, options = {}) {
    if (!ell) return;
    const c = view.toPt(centerPt);
    const rx = Math.max(2.5, ell.a * view.scale);
    const ry = Math.max(2.5, ell.b * view.scale);
    const screenRot = -ell.angle_rad;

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
    ctx.lineWidth = options.width || 2.0;
    ctx.strokeStyle = options.stroke || C.teal;
    ctx.stroke();
    ctx.restore();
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

  function drawParticleCloud(ctx, view, pts, color = C.particle, alpha = 0.5, r = 2.6) {
    if (!pts || !pts.length) return;
    ctx.save();
    ctx.beginPath();
    ctx.rect(view.left, view.top, view.width, view.height);
    ctx.clip();
    ctx.fillStyle = color;
    ctx.globalAlpha = alpha;
    pts.forEach((pt) => {
      const p = view.toPt(pt);
      ctx.beginPath();
      ctx.arc(p.x, p.y, r, 0, Math.PI * 2);
      ctx.fill();
    });
    ctx.restore();
  }

  function drawRobotMarker(ctx, view, pt, yawDeg, color = C.slam, radius = 6.2) {
    const p = view.toPt(pt);
    ctx.save();
    ctx.beginPath();
    ctx.rect(view.left, view.top, view.width, view.height);
    ctx.clip();

    if (yawDeg !== null && yawDeg !== undefined) {
      const yawRad = (yawDeg * Math.PI) / 180;
      const tip = {
        x: p.x + Math.cos(yawRad) * radius * 2.5,
        y: p.y - Math.sin(yawRad) * radius * 2.5,
      };
      ctx.strokeStyle = color;
      ctx.lineWidth = 2.4;
      ctx.beginPath();
      ctx.moveTo(p.x, p.y);
      ctx.lineTo(tip.x, tip.y);
      ctx.stroke();
    }

    ctx.beginPath();
    ctx.arc(p.x, p.y, radius, 0, Math.PI * 2);
    ctx.fillStyle = color;
    ctx.fill();
    ctx.lineWidth = 2;
    ctx.strokeStyle = "#fff";
    ctx.stroke();
    ctx.restore();
  }

  function drawArrowScreen(ctx, ax, ay, bx, by, color, width = 2.1, dash = []) {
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

    const head = Math.min(8.2, len * 0.4);
    ctx.setLineDash([]);
    ctx.beginPath();
    ctx.moveTo(bx, by);
    ctx.lineTo(bx - head * Math.cos(angle - Math.PI / 7), by - head * Math.sin(angle - Math.PI / 7));
    ctx.lineTo(bx - head * Math.cos(angle + Math.PI / 7), by - head * Math.sin(angle + Math.PI / 7));
    ctx.closePath();
    ctx.fill();
    ctx.restore();
  }

  /* ---------- Overview ---------- */

  function drawOverview(ctx, region) {
    const ch1 = DATA.chapter1_factorization;
    const rfids = DATA.meta.rfid;
    const view = createWorldView(
      region,
      { xMin: -14.2, xMax: 19.6, yMin: -4.4, yMax: 24.8 },
      { left: 36, right: 14, top: 12, bottom: 22 }
    );
    drawWorldGrid(ctx, view, 5, 5, 20.5);

    drawPolylineWorld(ctx, view, ch1.dr_trace, { color: C.drLine, width: 2.0 });
    drawPolylineWorld(ctx, view, ch1.true_trace, { color: C.trueLine, width: 2.1, dash: [6, 4] });
    drawParticleCloud(ctx, view, ch1.final_particles, C.particle, 0.45, 2.5);
    drawPolylineWorld(ctx, view, ch1.slam_trace, { color: C.slam, width: 2.9, halo: true });

    rfids.forEach(([lx, ly], idx) => {
      drawTrueRfid(ctx, view, lx, ly, `L${idx}`, true, RFID_OFFSETS[idx]);
    });
    ch1.final_landmarks.forEach((lm) => {
      drawEstLandmarkCross(ctx, view, lm.xy[0], lm.xy[1], C.lmEst, 5.5);
    });

    const endPt = ch1.slam_trace[ch1.slam_trace.length - 1];
    drawRobotMarker(ctx, view, endPt, null, C.slam, 5.8);

    drawPill(
      ctx,
      view.left + view.width / 2,
      view.top + 15,
      `只看里程计误差 ${ch1.dr_rmse.toFixed(2)}m → FastSLAM ${ch1.slam_rmse.toFixed(3)}m (-${ch1.rmse_drop_pct}%)`,
      { bg: "rgba(230, 245, 242, 0.96)", border: "#86efac", color: "#115e59" }
    );
  }

  /* ---------- Chapter 1: Factorization & Matrix Structure ---------- */

  function drawMatrixComparisonPanel(ctx, box, scalePreset) {
    ctx.save();
    roundRectPath(ctx, box.x + 4, box.y + 8, box.w - 8, box.h - 16, 15);
    ctx.fillStyle = "#f8fafc";
    ctx.fill();
    ctx.strokeStyle = "#dde5ef";
    ctx.lineWidth = 1.2;
    ctx.stroke();

    const cx = box.x + box.w / 2;
    const innerH = box.h - 32;
    const halfH = innerH * 0.43;

    // Top: EKF-SLAM Dense 19x19 matrix
    const topTitleY = box.y + 26;
    ctx.fillStyle = "#832218";
    ctx.font = `750 11.5px ${FONT}`;
    ctx.textAlign = "center";
    ctx.textBaseline = "middle";
    ctx.fillText("第 10 课：车与路标全绑在一张大表", cx, topTitleY);

    const nDense = 19; // 3 + 2*8
    const cellD = Math.min((box.w - 52) / nDense, (halfH - 42) / nDense);
    const sizeD = cellD * nDense;
    const leftD = cx - sizeD / 2;
    const topD = topTitleY + 14;

    for (let r = 0; r < nDense; r++) {
      for (let c = 0; c < nDense; c++) {
        const isPose = r < 3 && c < 3;
        const isDiagLm =
          r >= 3 && c >= 3 && Math.floor((r - 3) / 2) === Math.floor((c - 3) / 2);
        if (isPose) ctx.fillStyle = "rgba(29, 78, 216, 0.72)";
        else if (isDiagLm) ctx.fillStyle = "rgba(4, 120, 87, 0.76)";
        else ctx.fillStyle = "rgba(109, 40, 217, 0.42)";
        ctx.fillRect(leftD + c * cellD, topD + r * cellD, cellD, cellD);
        ctx.strokeStyle = "rgba(255,255,255,0.45)";
        ctx.lineWidth = 0.5;
        ctx.strokeRect(leftD + c * cellD, topD + r * cellD, cellD, cellD);
      }
    }
    ctx.strokeStyle = "#475569";
    ctx.lineWidth = 1.2;
    ctx.strokeRect(leftD, topD, sizeD, sizeD);

    ctx.fillStyle = C.inkSoft;
    ctx.font = `600 10px ${MONO}`;
    ctx.fillText("紫色交叉格全满：看 1 颗也要改全表", cx, topD + sizeD + 12);

    // Bottom: FastSLAM 1.0 Block-Diagonal 8 x (2x2) inside each particle
    const midY = topD + sizeD + 34;
    ctx.fillStyle = "#115e59";
    ctx.font = `750 11.5px ${FONT}`;
    ctx.fillText("本课：单个分身手里的账本结构", cx, midY);

    // Pose deterministic pill
    drawPill(ctx, cx, midY + 21, "假定车位 (x, y, 朝向) + 分数 (无 3×3 矩阵)", {
      bg: "#eaf1ff",
      border: "#93c5fd",
      color: "#1e40af",
      font: `650 10px ${FONT}`,
      height: 19,
    });

    const nLmCells = 16; // 8 * 2
    const cellF = Math.min((box.w - 52) / nLmCells, (halfH - 58) / nLmCells);
    const sizeF = cellF * nLmCells;
    const leftF = cx - sizeF / 2;
    const topF = midY + 35;

    ctx.fillStyle = "#ffffff";
    ctx.fillRect(leftF, topF, sizeF, sizeF);
    for (let r = 0; r < nLmCells; r++) {
      for (let c = 0; c < nLmCells; c++) {
        const sameLm = Math.floor(r / 2) === Math.floor(c / 2);
        if (sameLm) {
          ctx.fillStyle = "rgba(4, 120, 87, 0.82)";
          ctx.fillRect(leftF + c * cellF, topF + r * cellF, cellF, cellF);
        }
        ctx.strokeStyle = "#e2e8f0";
        ctx.lineWidth = 0.6;
        ctx.strokeRect(leftF + c * cellF, topF + r * cellF, cellF, cellF);
      }
    }
    ctx.strokeStyle = "#0f766e";
    ctx.lineWidth = 1.3;
    ctx.strokeRect(leftF, topF, sizeF, sizeF);

    ctx.fillStyle = "#047857";
    ctx.font = `700 10px ${MONO}`;
    ctx.fillText("跨路标区全白 = 0！8 张独立 2×2 小卡", cx, topF + sizeF + 12);

    // Bottom scaling summary banner
    const footY = box.y + box.h - 28;
    drawPill(
      ctx,
      cx,
      footY,
      `${scalePreset.n_lm.toLocaleString()} 颗路标：单次看 1 颗改 ${scalePreset.ekf_obs_touch.toLocaleString()} → ${scalePreset.fastslam_obs_touch} 个数`,
      { bg: "#fff7e8", border: "#f1d7ac", color: "#92400e", font: `700 10px ${MONO}` }
    );
    ctx.restore();
  }

  function drawChapter1(ctx, region, state) {
    const ch1 = DATA.chapter1_factorization;
    const rfids = DATA.meta.rfid;
    const leftW = Math.round(region.w * 0.58);
    const worldBox = { x: region.x, y: region.y, w: leftW, h: region.h };
    const matBox = { x: region.x + leftW, y: region.y, w: region.w - leftW, h: region.h };

    const view = createWorldView(
      worldBox,
      { xMin: -14.8, xMax: 21.8, yMin: -4.8, yMax: 25.4 },
      { left: 38, right: 10, top: 16, bottom: 26 }
    );
    drawWorldGrid(ctx, view, 5, 5, 20.5);

    if (state.showDr) {
      drawPolylineWorld(ctx, view, ch1.dr_trace, { color: C.drLine, width: 2.2 });
    }
    drawPolylineWorld(ctx, view, ch1.true_trace, { color: C.trueLine, width: 2.2, dash: [6, 4] });

    if (state.showParticles) {
      drawParticleCloud(ctx, view, ch1.final_particles, C.particle, 0.55, 2.8);
    }
    drawPolylineWorld(ctx, view, ch1.slam_trace, { color: C.slam, width: 3.0, halo: true });

    rfids.forEach(([lx, ly], idx) => {
      drawTrueRfid(ctx, view, lx, ly, `LM#${idx}`, true, RFID_OFFSETS[idx]);
    });
    ch1.final_landmarks.forEach((lm) => {
      drawEstLandmarkCross(ctx, view, lm.xy[0], lm.xy[1], C.lmEst, 5.8);
    });

    const endPt = ch1.slam_trace[ch1.slam_trace.length - 1];
    drawRobotMarker(ctx, view, endPt, null, C.slam, 6.0);

    drawPill(
      ctx,
      view.left + view.width / 2,
      view.top + 16,
      `FastSLAM RMSE = ${ch1.slam_rmse.toFixed(3)}m · 8 路标均差 ${ch1.mean_lm_err.toFixed(2)}m`,
      { bg: "rgba(230, 245, 242, 0.95)", border: "#86efac", color: "#115e59" }
    );

    const preset =
      ch1.scaling_presets[state.scaleIdx] || ch1.scaling_presets[2];
    drawMatrixComparisonPanel(ctx, matBox, preset);
  }

  /* ---------- Chapter 2: Particle Anatomy & New Landmark Projection ---------- */

  function drawParticleNotebookCard(ctx, box, ex, zMeas) {
    ctx.save();
    roundRectPath(ctx, box.x + 6, box.y + 10, box.w - 12, box.h - 20, 15);
    ctx.fillStyle = "#f8fafc";
    ctx.fill();
    ctx.strokeStyle = "#cbd6e4";
    ctx.lineWidth = 1.2;
    ctx.stroke();

    const left = box.x + 18;
    const w = box.w - 36;
    let y = box.y + 30;

    const friendlyShort = ex.short.replace("粒子", "分身");
    ctx.fillStyle = ex.color;
    ctx.font = `800 12.5px ${FONT}`;
    ctx.textAlign = "left";
    ctx.textBaseline = "middle";
    ctx.fillText(`当前分身档案 · ${friendlyShort}`, left, y);

    y += 24;
    roundRectPath(ctx, left, y, w, 58, 10);
    ctx.fillStyle = "#ffffff";
    ctx.fill();
    ctx.strokeStyle = "#dde5ef";
    ctx.stroke();

    ctx.fillStyle = C.inkSoft;
    ctx.font = `650 10.5px ${MONO}`;
    ctx.fillText(`假定车位 (x, y) = (${ex.pose_xy[0].toFixed(2)}, ${ex.pose_xy[1].toFixed(2)}) m`, left + 10, y + 18);
    ctx.fillText(`假定朝向 = ${ex.yaw_deg.toFixed(1)}°   初始分数 = 0.010`, left + 10, y + 39);

    y += 74;
    ctx.fillStyle = C.ink;
    ctx.font = `750 11px ${FONT}`;
    ctx.fillText("私人地图册：8 张互不牵连的 2×2 小账本", left, y);

    y += 12;
    for (let lid = 0; lid < 8; lid++) {
      const rowH = 29;
      const ry = y + lid * (rowH + 3.5);
      const isTarget = lid === 2;
      roundRectPath(ctx, left, ry, w, rowH, 8);
      ctx.fillStyle = isTarget ? "rgba(15, 118, 110, 0.11)" : "#ffffff";
      ctx.fill();
      ctx.strokeStyle = isTarget ? "#0f766e" : "#e2e8f0";
      ctx.lineWidth = isTarget ? 1.5 : 1;
      ctx.stroke();

      ctx.font = `700 10px ${MONO}`;
      ctx.fillStyle = isTarget ? "#0f766e" : C.muted;
      ctx.fillText(`LM#${lid}`, left + 8, ry + rowH / 2);

      if (isTarget) {
        ctx.fillStyle = C.ink;
        ctx.fillText(
          `(${ex.lm_xy[0].toFixed(2)}, ${ex.lm_xy[1].toFixed(2)})`,
          left + 48,
          ry + rowH / 2
        );
        // Draw mini 2x2 block icon
        const bx = left + w - 38;
        const by = ry + 5;
        ctx.fillStyle = "#047857";
        ctx.fillRect(bx, by, 8, 8);
        ctx.fillRect(bx + 9, by, 8, 8);
        ctx.fillRect(bx, by + 9, 8, 8);
        ctx.fillRect(bx + 9, by + 9, 8, 8);
      } else {
        ctx.fillStyle = "#94a3b8";
        ctx.fillText("(0.00, 0.00) · 尚未观测", left + 48, ry + rowH / 2);
      }
    }

    const footY = box.y + box.h - 28;
    drawPill(
      ctx,
      box.x + box.w / 2,
      footY,
      `同收读数 (${zMeas.r.toFixed(2)}m, +${zMeas.b_deg.toFixed(1)}°) · 单卡椭圆半轴 3.00m`,
      { bg: "#eaf8f1", border: "#86efac", color: "#047857", font: `650 10px ${MONO}` }
    );
    ctx.restore();
  }

  function drawChapter2(ctx, region, state) {
    const ch2 = DATA.chapter2_anatomy;
    const leftW = Math.round(region.w * 0.60);
    const worldBox = { x: region.x, y: region.y, w: leftW, h: region.h };
    const cardBox = { x: region.x + leftW, y: region.y, w: region.w - leftW, h: region.h };

    const view = createWorldView(
      worldBox,
      { xMin: 1.5, xMax: 21.8, yMin: -0.8, yMax: 21.8 },
      { left: 38, right: 12, top: 16, bottom: 26 }
    );
    drawWorldGrid(ctx, view, 5, 5, 20.5);

    if (state.showCloud) {
      drawParticleCloud(
        ctx,
        view,
        ch2.cloud.map((c) => c.pose),
        C.particle,
        0.34,
        2.8
      );
      ch2.cloud.forEach((c) => {
        drawEstLandmarkCross(ctx, view, c.lm[0], c.lm[1], "rgba(15, 118, 110, 0.35)", 3.8);
      });
    }

    drawTrueRfid(ctx, view, ch2.true_lm_xy[0], ch2.true_lm_xy[1], "真实 LM#2 (15,15)", true, {
      dx: 0,
      dy: -48,
    });
    drawRobotMarker(ctx, view, ch2.true_pose_xy, ch2.true_yaw_deg, C.trueLine, 5.4);

    const keys = ["p_left", "p_mid", "p_right"];
    keys.forEach((k) => {
      const ex = ch2.exemplars[k];
      const isFocus = state.focusKey === k;
      const alpha = isFocus ? 1.0 : 0.36;

      const pPose = view.toPt(ex.pose_xy);
      const pLm = view.toPt(ex.lm_xy);

      ctx.save();
      ctx.globalAlpha = alpha;
      ctx.strokeStyle = ex.color;
      ctx.lineWidth = isFocus ? 2.2 : 1.3;
      ctx.setLineDash([5, 4]);
      ctx.beginPath();
      ctx.moveTo(pPose.x, pPose.y);
      ctx.lineTo(pLm.x, pLm.y);
      ctx.stroke();
      ctx.restore();

      if (isFocus) {
        drawCovEllipse(ctx, view, ex.lm_xy, ex.ell, {
          fill: "rgba(15, 118, 110, 0.12)",
          stroke: ex.color,
          width: 2.2,
        });
      }
      drawRobotMarker(ctx, view, ex.pose_xy, ex.yaw_deg, ex.color, isFocus ? 6.8 : 5.0);
      drawEstLandmarkCross(ctx, view, ex.lm_xy[0], ex.lm_xy[1], ex.color, isFocus ? 6.8 : 4.8);

      if (isFocus) {
        drawPill(
          ctx,
          pLm.x,
          pLm.y + (k === "p_left" ? -22 : 22),
          `${ex.short.replace("粒子", "分身")} 投射 LM#2 · 偏差 ${ex.lm_err.toFixed(2)}m`,
          { bg: "rgba(255,255,255,0.95)", border: ex.color, color: ex.color }
        );
      }
    });

    drawPill(
      ctx,
      view.left + view.width / 2,
      view.top + 16,
      state.showCloud
        ? "单张小卡椭圆只算传感器误差；车位不确定度由分身群散布承载！"
        : "3 个分身收到同一笔读数，从各自假定站位投出不同路标中心",
      {
        bg: "rgba(245, 243, 255, 0.96)",
        border: "#c4b5fd",
        color: "#5b21b6",
        minX: view.left + 6,
        maxX: view.left + view.width - 6,
      }
    );

    const focusEx = ch2.exemplars[state.focusKey] || ch2.exemplars.p_mid;
    drawParticleNotebookCard(ctx, cardBox, focusEx, ch2.z_meas);
  }

  /* ---------- Chapter 3: Predict Pose vs Local 2x2 Cholesky Update ---------- */

  function drawLocalBlocksPanel(ctx, box, ch3, stageKey) {
    const cur = ch3[stageKey];
    const bef = ch3.before;

    ctx.save();
    roundRectPath(ctx, box.x + 6, box.y + 10, box.w - 12, box.h - 20, 15);
    ctx.fillStyle = "#f8fafc";
    ctx.fill();
    ctx.strokeStyle = "#cbd6e4";
    ctx.lineWidth = 1.2;
    ctx.stroke();

    const left = box.x + 16;
    const w = box.w - 32;
    let y = box.y + 30;

    ctx.fillStyle = C.ink;
    ctx.font = `800 12px ${FONT}`;
    ctx.textAlign = "left";
    ctx.textBaseline = "middle";
    ctx.fillText("单分身账本核对 (这一拍只看到 LM#1)", left, y);

    // Pose card
    y += 20;
    const poseChanged = stageKey === "after_predict";
    roundRectPath(ctx, left, y, w, 52, 10);
    ctx.fillStyle = poseChanged ? "#eaf1ff" : "#ffffff";
    ctx.fill();
    ctx.strokeStyle = poseChanged ? "#3b82f6" : "#dde5ef";
    ctx.lineWidth = poseChanged ? 1.6 : 1;
    ctx.stroke();

    ctx.font = `700 10.5px ${MONO}`;
    ctx.fillStyle = poseChanged ? "#1d4ed8" : C.inkSoft;
    ctx.fillText(
      `假定车位 (${cur.pose_xy[0].toFixed(2)}, ${cur.pose_xy[1].toFixed(2)}, ${cur.yaw_deg.toFixed(1)}°)`,
      left + 10,
      y + 18
    );
    ctx.fillStyle = poseChanged ? "#1e40af" : C.muted;
    ctx.fillText(
      stageKey === "before"
        ? "出发前假定车位"
        : stageKey === "after_predict"
        ? "✓ 试走一步：只往前挪了车位！"
        : "看路标不挪动本分身自己的车位 (Δ=0)",
      left + 10,
      y + 37
    );

    y += 68;
    ctx.fillStyle = C.ink;
    ctx.font = `750 11px ${FONT}`;
    ctx.fillText("4 张独立的 2×2 路标小账本", left, y);

    y += 14;
    ch3.active_ids.forEach((lid, idx) => {
      const k = String(lid);
      const lmCur = cur.landmarks[k];
      const lmBef = bef.landmarks[k];
      const isUpdated = stageKey === "after_update" && lid === 1;
      const rowH = 74;
      const ry = y + idx * (rowH + 8);

      roundRectPath(ctx, left, ry, w, rowH, 10);
      ctx.fillStyle = isUpdated ? "#eaf8f1" : "#ffffff";
      ctx.fill();
      ctx.strokeStyle = isUpdated ? "#047857" : "#e2e8f0";
      ctx.lineWidth = isUpdated ? 1.8 : 1;
      ctx.stroke();

      ctx.font = `750 11px ${MONO}`;
      ctx.fillStyle = isUpdated ? "#047857" : C.ink;
      ctx.fillText(
        `LM#${lid} ${isUpdated ? "★ 局部 2×2 已收缩!" : "· 独立未触碰 (Δ=0)"}`,
        left + 10,
        ry + 18
      );

      ctx.font = `600 10px ${MONO}`;
      ctx.fillStyle = C.inkSoft;
      ctx.fillText(
        `均值 (${lmCur.xy[0].toFixed(2)}, ${lmCur.xy[1].toFixed(2)}) · 误差 ${lmCur.err.toFixed(3)}m`,
        left + 10,
        ry + 39
      );
      ctx.fillStyle = isUpdated ? "#047857" : C.muted;
      ctx.fillText(
        `椭圆方差 [${lmCur.pf[0][0].toFixed(2)}, ${lmCur.pf[1][1].toFixed(2)}] (原 [${lmBef.pf[0][0].toFixed(2)}, ${lmBef.pf[1][1].toFixed(2)}])`,
        left + 10,
        ry + 58
      );
    });
    ctx.restore();
  }

  function drawChapter3(ctx, region, state) {
    const ch3 = DATA.chapter3_microsteps;
    const stageKey = state.stage;
    const cur = ch3[stageKey];
    const bef = ch3.before;

    const leftW = Math.round(region.w * 0.59);
    const worldBox = { x: region.x, y: region.y, w: leftW, h: region.h };
    const cardBox = { x: region.x + leftW, y: region.y, w: region.w - leftW, h: region.h };

    const view = createWorldView(
      worldBox,
      { xMin: -7.8, xMax: 20.5, yMin: -4.2, yMax: 19.5 },
      { left: 38, right: 12, top: 16, bottom: 26 }
    );
    drawWorldGrid(ctx, view, 5, 5, 16.0);

    const ch3TrueOffsets = {
      0: { dx: 0, dy: 20 },
      1: { dx: -38, dy: 14 },
      2: { dx: -38, dy: 0 },
      6: { dx: 0, dy: -24 },
    };
    ch3.active_ids.forEach((lid) => {
      const k = String(lid);
      const lmCur = cur.landmarks[k];
      const lmBef = bef.landmarks[k];
      drawTrueRfid(
        ctx,
        view,
        lmCur.true_xy[0],
        lmCur.true_xy[1],
        `真 LM#${lid}`,
        true,
        ch3TrueOffsets[lid] || { dx: 0, dy: -14 }
      );

      if (stageKey === "after_update" && lid === 1) {
        drawCovEllipse(ctx, view, lmBef.xy, lmBef.ell, {
          stroke: "#94a3b8",
          dash: [5, 4],
          width: 1.6,
        });
        const pOld = view.toPt(lmBef.xy);
        const pNew = view.toPt(lmCur.xy);
        drawArrowScreen(ctx, pOld.x, pOld.y, pNew.x, pNew.y, C.lmEst, 2.3);
      }

      drawCovEllipse(ctx, view, lmCur.xy, lmCur.ell, {
        fill: lid === 1 ? "rgba(4, 120, 87, 0.14)" : "rgba(15, 118, 110, 0.07)",
        stroke: lid === 1 ? C.lmEst : "#64748b",
        width: lid === 1 ? 2.2 : 1.5,
      });
      drawEstLandmarkCross(
        ctx,
        view,
        lmCur.xy[0],
        lmCur.xy[1],
        lid === 1 ? C.lmEst : "#475569",
        lid === 1 ? 6.4 : 5.2
      );
    });

    if (stageKey === "after_update") {
      const pRob = view.toPt(cur.pose_xy);
      const pLm1 = view.toPt(cur.landmarks["1"].xy);
      ctx.save();
      ctx.strokeStyle = C.lmEst;
      ctx.lineWidth = 2.2;
      ctx.setLineDash([6, 4]);
      ctx.beginPath();
      ctx.moveTo(pRob.x, pRob.y);
      ctx.lineTo(pLm1.x, pLm1.y);
      ctx.stroke();
      ctx.restore();
    }

    if (stageKey !== "before") {
      drawRobotMarker(ctx, view, bef.pose_xy, bef.yaw_deg, "#94a3b8", 4.8);
    }
    drawRobotMarker(ctx, view, cur.pose_xy, cur.yaw_deg, C.slam, 6.5);

    const bannerText =
      stageKey === "before"
        ? "① 观测前：LM#1 偏差 1.56m，4 张小卡各自独立"
        : stageKey === "after_predict"
        ? "② 分身试走一步：只改车位，4 张小卡均不动"
        : "③ 看一眼 LM#1：仅收窄 LM#1 小卡 (1.56→0.88m)";
    drawPill(ctx, view.left + view.width / 2, view.top + 16, bannerText, {
      bg: "rgba(230, 245, 242, 0.96)",
      border: "#86efac",
      color: "#115e59",
      minX: view.left + 6,
      maxX: view.left + view.width - 6,
    });

    drawLocalBlocksPanel(ctx, cardBox, ch3, stageKey);
  }

  /* ---------- Chapter 4: Candidate Particle Weight Hit-Testing ---------- */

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
    const ch4 = DATA.chapter4_weights;
    const revealed = state.pickedId !== null;
    const view = createWorldView(
      region,
      { xMin: 1.5, xMax: 14.4, yMin: -3.6, yMax: 10.2 },
      { left: 42, right: 18, top: 18, bottom: 26 }
    );
    drawWorldGrid(ctx, view, 2, 2, 9.0);

    ch4HitTargets = [];

    // Optional equidistant circle around LM#0 at measured range r = 6.90m
    const pAnchor = view.toPt(ch4.lm0_true_xy);
    if (state.showRangeCircle !== false) {
      ctx.save();
      ctx.beginPath();
      ctx.rect(view.left, view.top, view.width, view.height);
      ctx.clip();
      ctx.beginPath();
      ctx.arc(pAnchor.x, pAnchor.y, ch4.z_obs.r * view.scale, 0, Math.PI * 2);
      ctx.strokeStyle = "rgba(180, 83, 9, 0.58)";
      ctx.lineWidth = 1.7;
      ctx.setLineDash([6, 4]);
      ctx.stroke();
      ctx.setLineDash([]);
      drawPill(
        ctx,
        view.toX(6.15),
        view.toY(1.05),
        `距 LM#0 ${ch4.z_obs.r.toFixed(2)}m 等距圆（P_B 和 P_C 都在圆上）`,
        {
          bg: "rgba(255, 247, 232, 0.94)",
          border: "#f1d7ac",
          color: "#92400e",
          font: `650 9.5px ${FONT}`,
          height: 18,
        }
      );
      ctx.restore();
    }

    // Anchor LM#0 [10.0, -2.0]
    drawTrueRfid(ctx, view, ch4.lm0_true_xy[0], ch4.lm0_true_xy[1], "已知老锚点 LM#0 (10, -2)", true, {
      dx: 24,
      dy: 16,
    });

    // True pose ghost reference
    drawRobotMarker(ctx, view, ch4.true_pose_xy, ch4.true_yaw_deg, "rgba(29, 78, 216, 0.38)", 5.2);
    const pTrue = view.toPt(ch4.true_pose_xy);
    ctx.save();
    ctx.strokeStyle = "rgba(29, 78, 216, 0.30)";
    ctx.setLineDash([4, 4]);
    ctx.lineWidth = 1.5;
    ctx.beginPath();
    ctx.moveTo(pTrue.x, pTrue.y);
    ctx.lineTo(pAnchor.x, pAnchor.y);
    ctx.stroke();
    ctx.restore();

    const labelOffsets = {
      P_A: { dx: 0, dy: -26 },
      P_B: { dx: -38, dy: 27 },
      P_C: { dx: 44, dy: -27 },
      P_D: { dx: 0, dy: -26 },
    };

    ch4.candidates.forEach((cand) => {
      const p = view.toPt(cand.xy);
      ch4HitTargets.push({ id: cand.id, x: p.x, y: p.y, r: 27 });

      const isBest = cand.id === ch4.best_id;
      const isPicked = cand.id === state.pickedId;

      let col = "#334155";
      let ringFill = "rgba(15, 118, 110, 0.08)";
      let ringStroke = "#94a3b8";
      if (revealed) {
        if (isBest) {
          col = "#047857";
          ringFill = "rgba(4, 120, 87, 0.16)";
          ringStroke = "#047857";
        } else if (isPicked) {
          col = "#b42318";
          ringFill = "rgba(180, 35, 24, 0.14)";
          ringStroke = "#b42318";
        } else {
          col = "#64748b";
        }
      }

      // Sightline to LM#0
      ctx.save();
      ctx.strokeStyle = revealed && isBest ? "rgba(4, 120, 87, 0.65)" : "rgba(148, 163, 184, 0.45)";
      ctx.lineWidth = revealed && isBest ? 2.2 : 1.3;
      ctx.setLineDash([5, 4]);
      ctx.beginPath();
      ctx.moveTo(p.x, p.y);
      ctx.lineTo(pAnchor.x, pAnchor.y);
      ctx.stroke();
      ctx.restore();

      // Clickable halo
      ctx.save();
      ctx.beginPath();
      ctx.arc(p.x, p.y, 19, 0, Math.PI * 2);
      ctx.fillStyle = ringFill;
      ctx.fill();
      ctx.strokeStyle = ringStroke;
      ctx.lineWidth = revealed && (isBest || isPicked) ? 2.2 : 1.3;
      ctx.stroke();
      ctx.restore();

      drawRobotMarker(ctx, view, cand.xy, cand.yaw_deg, col, 6.8);

      const off = labelOffsets[cand.id] || { dx: 0, dy: -24 };
      const tagText = revealed
        ? `${cand.id}: 得分 ${cand.w_norm_pct.toFixed(1)}% (方向差 ${cand.db_deg > 0 ? "+" : ""}${cand.db_deg.toFixed(1)}°)`
        : `${cand.id} (车头 ${cand.yaw_deg.toFixed(0)}°)`;
      drawPill(ctx, p.x + off.dx, p.y + off.dy, tagText, {
        bg: revealed && isBest ? "#eaf8f1" : revealed && isPicked ? "#fff1f0" : "rgba(255,255,255,0.95)",
        border: ringStroke,
        color: col,
      });
    });

    // Bottom-left inset bar chart after reveal
    const bestCand = ch4.candidates.find((c) => c.id === ch4.best_id);
    if (revealed) {
      const bx = view.left + 12;
      const by = view.top + view.height - 120;
      const bw = 212;
      const bh = 106;
      ctx.save();
      roundRectPath(ctx, bx, by, bw, bh, 12);
      ctx.fillStyle = "rgba(255, 255, 255, 0.94)";
      ctx.fill();
      ctx.strokeStyle = "#cbd6e4";
      ctx.stroke();

      ctx.fillStyle = C.ink;
      ctx.font = `750 10.5px ${FONT}`;
      ctx.textAlign = "left";
      ctx.textBaseline = "top";
      ctx.fillText("归一化分数占比（距离+方向双把关）", bx + 11, by + 9);

      ch4.candidates.forEach((cand, idx) => {
        const ry = by + 30 + idx * 18;
        ctx.font = `700 10px ${MONO}`;
        ctx.fillStyle = cand.id === ch4.best_id ? "#047857" : C.inkSoft;
        ctx.fillText(cand.id, bx + 11, ry);

        const barX = bx + 42;
        const maxBarW = 112;
        ctx.fillStyle = "#eef2f7";
        ctx.fillRect(barX, ry + 1, maxBarW, 10);
        ctx.fillStyle = cand.id === ch4.best_id ? "#047857" : cand.id === "P_B" ? "#d97706" : "#94a3b8";
        ctx.fillRect(barX, ry + 1, (cand.w_norm_pct / 100) * maxBarW, 10);

        ctx.fillStyle = C.ink;
        ctx.fillText(`${cand.w_norm_pct.toFixed(1)}%`, barX + maxBarW + 6, ry);
      });
      ctx.restore();
    }

    drawPill(
      ctx,
      view.left + view.width / 2,
      view.top + 16,
      revealed
        ? `实测 (${ch4.z_obs.r.toFixed(2)}m, ${ch4.z_obs.b_deg.toFixed(1)}°) · P_C 距离与车头方向都对上，拿到 ${bestCand.w_norm_pct.toFixed(1)}% 分数！`
        : `实测 LM#0：距离 ${ch4.z_obs.r.toFixed(2)}m，相对车头 ${ch4.z_obs.b_deg.toFixed(1)}°（右后方）· 点选最吻合的分身！`,
      { bg: "rgba(230, 245, 242, 0.96)", border: "#86efac", color: "#115e59" }
    );
  }

  /* ---------- Chapter 5: Map-Carrying Resampling Comb & Loop Closure ---------- */

  function drawMapResamplingComb(ctx, region, comb) {
    const left = region.x + 22;
    const width = region.w - 44;
    const topY = region.y + 52;
    const spineY = region.y + Math.round(region.h * 0.50);
    const botY = region.y + region.h - 115;

    ctx.save();
    drawPill(
      ctx,
      region.x + region.w / 2,
      region.y + 20,
      `8 分身缩小示意（有效分身数 ${comb.neff_before.toFixed(2)}）· 按分数换名额，连分身带整本小账本一起复制！`,
      { bg: "#fff7e8", border: "#f1d7ac", color: "#92400e" }
    );

    // 1. Top row: 8 parent particles + their private LM#7 map error badge
    const slotW = width / 8;
    ctx.fillStyle = C.ink;
    ctx.font = `750 11.5px ${FONT}`;
    ctx.textAlign = "left";
    ctx.fillText("① 复制前 8 个分身（各自拿着假定车位 + 私人 LM#7 小账本）", left, topY - 12);

    comb.weights.forEach((w, idx) => {
      const cx = left + (idx + 0.5) * slotW;
      const err = comb.lm7_errs_before[idx];
      const isGood = err < 0.6;
      const cardW = slotW - 7;
      const cardH = 110;

      roundRectPath(ctx, cx - cardW / 2, topY, cardW, cardH, 10);
      ctx.fillStyle = isGood ? "#eaf8f1" : "#fff1f0";
      ctx.fill();
      ctx.strokeStyle = isGood ? "#047857" : "#eca7a0";
      ctx.lineWidth = isGood ? 1.8 : 1.1;
      ctx.stroke();

      ctx.textAlign = "center";
      ctx.font = `750 11px ${MONO}`;
      ctx.fillStyle = isGood ? "#047857" : "#991b1b";
      ctx.fillText(`P#${idx}`, cx, topY + 18);

      ctx.font = `700 10px ${MONO}`;
      ctx.fillStyle = C.ink;
      ctx.fillText(`w=${w.toFixed(2)}`, cx, topY + 37);

      // Weight bar
      const bh = Math.max(4, Math.round(w * 52));
      ctx.fillStyle = isGood ? "#059669" : "#ef4444";
      ctx.fillRect(cx - 12, topY + 76 - bh, 24, bh);

      ctx.font = `650 9px ${MONO}`;
      ctx.fillStyle = isGood ? "#065f46" : "#b42318";
      ctx.fillText(`差 ${err.toFixed(2)}m`, cx, topY + 95);
    });

    // 2. Middle cumulative weight bar + 8 equidistant comb teeth
    ctx.fillStyle = C.ink;
    ctx.font = `750 11.5px ${FONT}`;
    ctx.textAlign = "left";
    ctx.fillText("② 累积分数条与等距梳齿（梳齿命中几次，就复制几份车位与整套小账本）", left, spineY - 36);

    let xCursor = left;
    comb.weights.forEach((w, idx) => {
      const segW = w * width;
      const isGood = comb.lm7_errs_before[idx] < 0.6;
      ctx.fillStyle = isGood
        ? idx === 2
          ? "rgba(4, 120, 87, 0.78)"
          : "rgba(15, 118, 110, 0.72)"
        : "rgba(148, 163, 184, 0.35)";
      ctx.fillRect(xCursor, spineY - 22, segW, 22);
      ctx.strokeStyle = "#ffffff";
      ctx.lineWidth = 1.2;
      ctx.strokeRect(xCursor, spineY - 22, segW, 22);
      if (segW > 38) {
        ctx.fillStyle = "#ffffff";
        ctx.font = `750 10px ${MONO}`;
        ctx.textAlign = "center";
        ctx.fillText(`P#${idx} (${Math.round(w * 100)}%)`, xCursor + segW / 2, spineY - 10);
      }
      xCursor += segW;
    });

    // Comb spine below bar so tooth labels never collide with arrows
    const combBarY = spineY + 20;
    ctx.strokeStyle = C.ink;
    ctx.lineWidth = 2.0;
    ctx.beginPath();
    ctx.moveTo(left, combBarY);
    ctx.lineTo(left + width, combBarY);
    ctx.stroke();

    comb.teeth.forEach((tVal) => {
      const tx = left + tVal * width;
      drawArrowScreen(ctx, tx, combBarY, tx, spineY + 2, C.teal, 1.8);
      ctx.fillStyle = C.inkSoft;
      ctx.font = `600 9.5px ${MONO}`;
      ctx.textAlign = "center";
      ctx.textBaseline = "top";
      ctx.fillText(tVal.toFixed(2), tx, combBarY + 5);
    });

    // 3. Bottom row: 8 cloned child particles with uniform weight 1/8 = 0.125
    ctx.fillStyle = C.ink;
    ctx.font = `750 11.5px ${FONT}`;
    ctx.textAlign = "left";
    ctx.textBaseline = "alphabetic";
    ctx.fillText(
      `③ 复制后 8 个新名额：重置均分 0.125 · 远端 LM#7 均差从 ${comb.mean_lm7_err_before.toFixed(2)}m 降到 ${comb.mean_lm7_err_after.toFixed(2)}m！`,
      left,
      botY - 10
    );

    comb.selected_indices.forEach((srcIdx, slotIdx) => {
      const cx = left + (slotIdx + 0.5) * slotW;
      const err = comb.lm7_errs_before[srcIdx];
      const isGood = err < 0.6;
      const cardW = slotW - 7;
      const cardH = 88;

      roundRectPath(ctx, cx - cardW / 2, botY, cardW, cardH, 10);
      ctx.fillStyle = isGood ? "#eaf8f1" : "#fff7ed";
      ctx.fill();
      ctx.strokeStyle = isGood ? "#047857" : "#d97706";
      ctx.lineWidth = 1.5;
      ctx.stroke();

      ctx.textAlign = "center";
      ctx.font = `750 10px ${MONO}`;
      ctx.fillStyle = isGood ? "#047857" : "#92400e";
      ctx.fillText(`#${slotIdx}←P#${srcIdx}`, cx, botY + 20);

      ctx.font = `650 9.5px ${FONT}`;
      ctx.fillStyle = C.ink;
      ctx.fillText("连车带账本", cx, botY + 43);

      ctx.font = `700 9px ${MONO}`;
      ctx.fillStyle = isGood ? "#065f46" : "#b45309";
      ctx.fillText(`差 ${err.toFixed(2)}m`, cx, botY + 65);
    });

    ctx.restore();
  }

  function drawNeffTimeline(ctx, box, neffSeries, nth, curTime) {
    const m = { left: 48, right: 20, top: 24, bottom: 26 };
    const plotX = box.x + m.left;
    const plotY = box.y + m.top;
    const plotW = box.w - m.left - m.right;
    const plotH = box.h - m.top - m.bottom;

    ctx.save();
    ctx.fillStyle = C.inkSoft;
    ctx.font = `700 11px ${FONT}`;
    ctx.textAlign = "left";
    ctx.textBaseline = "bottom";
    ctx.fillText("有效分身数曲线与复制门槛 66.7（橙点表示触发按分复制）", plotX, plotY - 6);

    ctx.fillStyle = "#fbfdff";
    ctx.fillRect(plotX, plotY, plotW, plotH);
    ctx.strokeStyle = "#cbd6e4";
    ctx.strokeRect(plotX, plotY, plotW, plotH);

    const maxT = 66.0;
    const toX = (t) => plotX + (t / maxT) * plotW;
    const toY = (v) => plotY + plotH - (Math.min(105, Math.max(0, v)) / 105) * plotH;

    // Blind corridor shaded band (43.0s ~ 64.7s)
    const bx1 = toX(43.0);
    const bx2 = toX(64.7);
    ctx.fillStyle = "rgba(217, 119, 6, 0.09)";
    ctx.fillRect(bx1, plotY + 1, bx2 - bx1, plotH - 2);
    ctx.fillStyle = "#92400e";
    ctx.font = `650 9.5px ${FONT}`;
    ctx.textAlign = "center";
    ctx.textBaseline = "bottom";
    ctx.fillText("西弧无锚点走廊 (粒子发散)", (bx1 + bx2) / 2, plotY + plotH - 6);

    // NTH threshold line
    const yNth = toY(nth);
    ctx.strokeStyle = "#d97706";
    ctx.lineWidth = 1.4;
    ctx.setLineDash([5, 4]);
    ctx.beginPath();
    ctx.moveTo(plotX, yNth);
    ctx.lineTo(plotX + plotW, yNth);
    ctx.stroke();
    ctx.setLineDash([]);

    ctx.fillStyle = "#b45309";
    ctx.font = `650 9.5px ${MONO}`;
    ctx.textAlign = "center";
    ctx.textBaseline = "top";
    ctx.fillText("复制门槛 66.7", (bx1 + bx2) / 2, yNth + 4);

    // N_eff curve
    ctx.strokeStyle = C.teal;
    ctx.lineWidth = 1.9;
    ctx.beginPath();
    neffSeries.forEach((pt, idx) => {
      const px = toX(pt[0]);
      const py = toY(pt[1]);
      if (idx === 0) ctx.moveTo(px, py);
      else ctx.lineTo(px, py);
    });
    ctx.stroke();

    // Resample dots
    ctx.fillStyle = C.orange;
    neffSeries.forEach((pt) => {
      if (pt[2]) {
        ctx.beginPath();
        ctx.arc(toX(pt[0]), toY(pt[1]), 2.6, 0, Math.PI * 2);
        ctx.fill();
      }
    });

    // Current time cursor
    const curX = toX(curTime);
    ctx.strokeStyle = C.slam;
    ctx.lineWidth = 2.0;
    ctx.beginPath();
    ctx.moveTo(curX, plotY);
    ctx.lineTo(curX, plotY + plotH);
    ctx.stroke();

    // Axes ticks
    ctx.fillStyle = C.muted;
    ctx.font = `500 9.5px ${MONO}`;
    ctx.textAlign = "right";
    ctx.textBaseline = "middle";
    [0, 50, 100].forEach((v) => {
      ctx.fillText(String(v), plotX - 6, toY(v));
    });
    ctx.textAlign = "center";
    ctx.textBaseline = "top";
    [0, 15, 30, 45, 60, 66].forEach((t) => {
      ctx.fillText(`${t}s`, toX(t), plotY + plotH + 5);
    });
    ctx.restore();
  }

  function drawChapter5(ctx, region, state) {
    const ch5 = DATA.chapter5_resampling;
    if (state.viewMode === "comb") {
      drawMapResamplingComb(ctx, region, ch5.comb_demo);
      return;
    }

    const lc = ch5.loop_closure;
    const kf = lc.keyframes[state.kfIndex] || lc.keyframes[4];
    const topH = Math.round(region.h * 0.67);
    const worldBox = { x: region.x, y: region.y, w: region.w, h: topH };
    const botBox = { x: region.x, y: region.y + topH + 4, w: region.w, h: region.h - topH - 4 };

    const view = createWorldView(
      worldBox,
      { xMin: -16.5, xMax: 19.8, yMin: -4.8, yMax: 25.4 },
      { left: 42, right: 18, top: 14, bottom: 24 }
    );
    drawWorldGrid(ctx, view, 5, 5, 20.5);

    drawPolylineWorld(ctx, view, lc.true_trace, { color: C.trueLine, width: 2.0, dash: [6, 4] });
    const sliceIdx = Math.max(2, Math.floor(kf.step / 2) + 1);
    drawPolylineWorld(ctx, view, lc.slam_trace.slice(0, sliceIdx), {
      color: C.slam,
      width: 2.8,
      halo: true,
    });

    // Landmarks
    DATA.meta.rfid.forEach(([lx, ly], idx) => {
      const visNow = kf.visible_rfids.includes(idx);
      drawTrueRfid(ctx, view, lx, ly, `LM#${idx}`, visNow || idx === 7, RFID_OFFSETS[idx]);
    });

    // Private LM#7 map cloud across all 100 particles (purple dots!)
    if (kf.post_lm7_cloud && kf.post_lm7_cloud.length) {
      drawParticleCloud(ctx, view, kf.post_lm7_cloud, C.purple, 0.55, 3.0);
      const pLm7 = view.toPt(DATA.meta.rfid[7]);
      drawPill(
        ctx,
        pLm7.x - 10,
        pLm7.y + 24,
        `私人 LM#7 散布 ${kf.lm7_spread.toFixed(2)}m`,
        { bg: "#f5f3ff", border: "#c4b5fd", color: "#5b21b6", font: `650 9.5px ${MONO}`, height: 18 }
      );
    }

    // Pose particle cloud
    drawParticleCloud(ctx, view, kf.post_particles, C.particle, 0.58, 2.9);

    // Observation rays
    const pRob = view.toPt(kf.est_xy);
    kf.visible_rfids.forEach((lid) => {
      const pL = view.toPt(DATA.meta.rfid[lid]);
      ctx.save();
      ctx.strokeStyle = C.lmEst;
      ctx.lineWidth = 2.0;
      ctx.setLineDash([5, 4]);
      ctx.beginPath();
      ctx.moveTo(pRob.x, pRob.y);
      ctx.lineTo(pL.x, pL.y);
      ctx.stroke();
      ctx.restore();
    });

    kf.landmarks.forEach((lm) => {
      drawEstLandmarkCross(ctx, view, lm.xy[0], lm.xy[1], C.lmEst, 5.4);
    });
    drawRobotMarker(ctx, view, kf.est_xy, kf.est_yaw_deg, C.slam, 6.2);

    const statusText =
      kf.step === 647
        ? `t=64.7s 回环前夕：粒子云膨胀至 ${kf.spread.toFixed(2)}m · 位置误差 ${kf.pos_err.toFixed(2)}m`
        : kf.step === 648
        ? `t=64.8s 重逢 LM#0 回环闭合！N_eff=12.1 < 66.7 触发连图克隆，散布骤降至 ${kf.spread.toFixed(2)}m！`
        : `t=${kf.t.toFixed(1)}s · 粒子散布 ${kf.spread.toFixed(2)}m · N_eff=${kf.n_eff.toFixed(1)}`;
    drawPill(ctx, view.left + view.width / 2, view.top + 15, statusText, {
      bg: kf.step === 647 ? "#fff7ed" : "#e6f5f2",
      border: kf.step === 647 ? "#fdba74" : "#86efac",
      color: kf.step === 647 ? "#9a3412" : "#115e59",
    });

    drawNeffTimeline(ctx, botBox, lc.neff_series, ch5.nth_default, kf.t);
  }

  /* ---------- Chapter 6: Controlled Experiments (NP & R_scale) ---------- */

  function drawErrorComparisonChart(ctx, box, runs, focusKey, familyTitle) {
    const m = { left: 48, right: 20, top: 24, bottom: 26 };
    const plotX = box.x + m.left;
    const plotY = box.y + m.top;
    const plotW = box.w - m.left - m.right;
    const plotH = box.h - m.top - m.bottom;

    const maxY = Math.max(
      2.5,
      ...runs.map((r) => Math.max(...r.err_series.map((p) => p[1])))
    );
    const yCeil = Math.ceil(maxY * 1.08 * 2) / 2;

    ctx.save();
    ctx.fillStyle = C.inkSoft;
    ctx.font = `700 11px ${FONT}`;
    ctx.textAlign = "left";
    ctx.textBaseline = "bottom";
    ctx.fillText(familyTitle, plotX, plotY - 6);

    ctx.fillStyle = "#fbfdff";
    ctx.fillRect(plotX, plotY, plotW, plotH);
    ctx.strokeStyle = "#cbd6e4";
    ctx.strokeRect(plotX, plotY, plotW, plotH);

    const toX = (t) => plotX + (t / 50.0) * plotW;
    const toY = (e) => plotY + plotH - (Math.min(yCeil, e) / yCeil) * plotH;

    const palette = ["#c2410c", "#0f766e", "#6d28d9"];
    runs.forEach((run, idx) => {
      const isFocus = run.key === focusKey;
      ctx.save();
      ctx.strokeStyle = run.is_default ? C.teal : palette[idx % palette.length];
      ctx.globalAlpha = isFocus ? 1.0 : 0.28;
      ctx.lineWidth = isFocus ? 2.6 : 1.5;
      ctx.beginPath();
      run.err_series.forEach((pt, i) => {
        const px = toX(pt[0]);
        const py = toY(pt[1]);
        if (i === 0) ctx.moveTo(px, py);
        else ctx.lineTo(px, py);
      });
      ctx.stroke();
      ctx.restore();
    });

    ctx.fillStyle = C.muted;
    ctx.font = `500 9.5px ${MONO}`;
    ctx.textAlign = "right";
    ctx.textBaseline = "middle";
    [0, +(yCeil / 2).toFixed(1), yCeil].forEach((v) => {
      ctx.fillText(`${v}m`, plotX - 6, toY(v));
    });
    ctx.textAlign = "center";
    ctx.textBaseline = "top";
    [0, 10, 20, 30, 40, 50].forEach((t) => {
      ctx.fillText(`${t}s`, toX(t), plotY + plotH + 5);
    });
    ctx.restore();
  }

  function drawChapter6(ctx, region, state) {
    const ch6 = DATA.chapter6_experiments;
    const revealed = state.prediction !== null;
    const runs = state.expGroup === "np" ? ch6.by_np : ch6.by_r;
    const curRun = revealed
      ? runs.find((r) => r.key === state.focusKey) || runs[0]
      : ch6.by_r[1];

    const topH = Math.round(region.h * 0.65);
    const worldBox = { x: region.x, y: region.y, w: region.w, h: topH };
    const botBox = { x: region.x, y: region.y + topH + 4, w: region.w, h: region.h - topH - 4 };

    const view = createWorldView(
      worldBox,
      { xMin: -15.5, xMax: 20.5, yMin: -4.8, yMax: 25.4 },
      { left: 42, right: 18, top: 14, bottom: 24 }
    );
    drawWorldGrid(ctx, view, 5, 5, 20.5);

    drawPolylineWorld(ctx, view, ch6.true_trace, { color: C.trueLine, width: 2.1, dash: [6, 4] });
    drawPolylineWorld(ctx, view, curRun.est_trace, {
      color: curRun.is_default ? C.teal : C.slam,
      width: 2.9,
      halo: true,
    });

    DATA.meta.rfid.forEach(([lx, ly], idx) => {
      drawTrueRfid(ctx, view, lx, ly, `LM#${idx}`, true, RFID_OFFSETS[idx]);
    });
    curRun.final_landmarks.forEach((xy) => {
      drawEstLandmarkCross(
        ctx,
        view,
        xy[0],
        xy[1],
        curRun.is_default ? C.lmEst : C.orange,
        5.8
      );
    });

    const endPt = curRun.est_trace[curRun.est_trace.length - 1];
    drawRobotMarker(ctx, view, endPt, null, curRun.is_default ? C.teal : C.slam, 6.0);

    drawPill(
      ctx,
      view.left + view.width / 2,
      view.top + 15,
      `${curRun.label} · 轨迹 RMSE = ${curRun.rmse.toFixed(3)}m · 最大路标误差 ${curRun.max_lm_err.toFixed(2)}m`,
      {
        bg: curRun.is_default ? "#e6f5f2" : "#fff7ed",
        border: curRun.is_default ? "#86efac" : "#fdba74",
        color: curRun.is_default ? "#115e59" : "#9a3412",
      }
    );

    drawErrorComparisonChart(
      ctx,
      botBox,
      runs,
      curRun.key,
      state.expGroup === "np"
        ? "分身数量单变量对照：50 秒实时位置误差"
        : "每步撒点宽度对照：过窄跟丢 (0.08×) vs 默认 (1.0×) vs 过宽涣散 (3.5×)"
    );
  }

  window.FastSlam1Draw = {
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
