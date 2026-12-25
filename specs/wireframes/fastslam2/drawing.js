/* Proposal mismatch annuli, Hv vs Hf dual-Jacobian diagrams, 3x3 precision
 * fusion ellipses, candidate pull hit-testing, 5-step co-update pipelines, and
 * FastSLAM 1.0 vs 2.0 head-to-head charts for the FastSLAM 2.0 wireframe.
 */
(() => {
  "use strict";

  const DATA = window.FASTSLAM2_WIREFRAME;
  const FONT = '"Noto Sans SC", "PingFang SC", "Microsoft YaHei", "WenQuanYi Micro Hei", system-ui, sans-serif';
  const MONO = "ui-monospace, SFMono-Regular, Menlo, Consolas, monospace";

  const C = {
    ink: "#14213d",
    inkSoft: "#475569",
    muted: "#8792a2",
    grid: "#e6edf5",
    trueLine: "#1d4ed8",
    fs1: "#c2410c",
    fs2: "#0f766e",
    slam: "#b42318",
    particle: "#dc2626",
    rfid: "#d97706",
    lmEst: "#047857",
    purple: "#6d28d9",
  };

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
    bounds = { xMin: -15.0, xMax: 21.2, yMin: -4.8, yMax: 25.4 },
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
    ctx.strokeStyle = options.color || C.fs2;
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
    ctx.strokeStyle = options.stroke || C.fs2;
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

  function drawRobotMarker(ctx, view, pt, yawDeg, color = C.fs2, radius = 6.2) {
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

    const head = Math.min(8.4, len * 0.42);
    ctx.setLineDash([]);
    ctx.beginPath();
    ctx.moveTo(bx, by);
    ctx.lineTo(bx - head * Math.cos(angle - Math.PI / 7), by - head * Math.sin(angle - Math.PI / 7));
    ctx.lineTo(bx - head * Math.cos(angle + Math.PI / 7), by - head * Math.sin(angle + Math.PI / 7));
    ctx.closePath();
    ctx.fill();
    ctx.restore();
  }

  function drawRangeAnnulus(ctx, view, anchorPt, rObs, halfBandM = 0.65) {
    const c = view.toPt(anchorPt);
    const rPx = rObs * view.scale;
    const bandPx = Math.max(8, halfBandM * 2 * view.scale);

    ctx.save();
    ctx.beginPath();
    ctx.rect(view.left, view.top, view.width, view.height);
    ctx.clip();

    ctx.beginPath();
    ctx.arc(c.x, c.y, rPx, 0, Math.PI * 2);
    ctx.strokeStyle = "rgba(4, 120, 87, 0.16)";
    ctx.lineWidth = bandPx;
    ctx.stroke();

    ctx.beginPath();
    ctx.arc(c.x, c.y, rPx, 0, Math.PI * 2);
    ctx.setLineDash([6, 4]);
    ctx.strokeStyle = "rgba(4, 120, 87, 0.68)";
    ctx.lineWidth = 1.6;
    ctx.stroke();
    ctx.restore();
  }

  /* ---------- Overview ---------- */

  function drawOverview(ctx, region) {
    const ov = DATA.overview_baseline;
    const view = createWorldView(
      region,
      { xMin: -14.8, xMax: 21.0, yMin: -4.6, yMax: 24.8 },
      { left: 36, right: 14, top: 12, bottom: 22 }
    );
    drawWorldGrid(ctx, view, 5, 5, 20.5);

    drawPolylineWorld(ctx, view, ov.true_trace, { color: C.trueLine, width: 2.1, dash: [6, 4] });
    drawPolylineWorld(ctx, view, ov.fs1_5_trace, { color: C.fs1, width: 2.2, alpha: 0.85 });
    drawPolylineWorld(ctx, view, ov.fs2_5_trace, { color: C.fs2, width: 3.1, halo: true });

    DATA.meta.rfid.forEach(([lx, ly], idx) => {
      drawTrueRfid(ctx, view, lx, ly, `L${idx}`, true, RFID_OFFSETS[idx]);
    });
    ov.final_landmarks.forEach((lm) => {
      drawEstLandmarkCross(ctx, view, lm.xy[0], lm.xy[1], C.lmEst, 5.4);
    });

    const endPt = ov.fs2_5_trace[ov.fs2_5_trace.length - 1];
    drawRobotMarker(ctx, view, endPt, null, C.fs2, 5.8);

    drawPill(
      ctx,
      view.left + view.width / 2,
      view.top + 15,
      `仅用 NP=5 颗粒子：1.0 误差 ${ov.fs1_5_rmse.toFixed(2)}m → 2.0 误差 ${ov.fs2_5_rmse.toFixed(2)}m (-60.4%)`,
      { bg: "rgba(230, 245, 242, 0.96)", border: "#86efac", color: "#115e59" }
    );
  }

  /* ---------- Chapter 1: Blind Proposal vs Observation-Pulled Proposal ---------- */

  function drawChapter1(ctx, region, state) {
    const ch1 = DATA.chapter1_proposal;
    const view = createWorldView(
      region,
      { xMin: 3.6, xMax: 12.2, yMin: -2.8, yMax: 8.6 },
      { left: 42, right: 18, top: 18, bottom: 26 }
    );
    drawWorldGrid(ctx, view, 2, 2, 8.0);

    // Wide grey odometry proposal cloud ellipse
    drawCovEllipse(
      ctx,
      view,
      [ch1.true_pose_xy[0] - 0.55, ch1.true_pose_xy[1] + 0.45],
      { a: 2.7, b: 2.5, angle_rad: 0 },
      {
        fill: "rgba(148, 163, 184, 0.10)",
        stroke: "#94a3b8",
        dash: [5, 4],
        width: 1.6,
      }
    );

    // Sharp green range band from anchor LM#0 [10, -2]
    drawRangeAnnulus(ctx, view, ch1.anchor_xy, ch1.r_obs, 0.62);
    drawTrueRfid(ctx, view, ch1.anchor_xy[0], ch1.anchor_xy[1], "已知锚点 LM#0 (10, -2)", true, {
      dx: -42,
      dy: -16,
    });

    // True pose star/marker
    drawRobotMarker(ctx, view, ch1.true_pose_xy, ch1.true_yaw_deg, C.trueLine, 6.4);

    if (state.mode === "fs1") {
      ch1.blind_particles.forEach(([px, py, pyaw, w]) => {
        const hit = w >= 0.05;
        const p = view.toPt([px, py]);
        ctx.save();
        ctx.beginPath();
        ctx.arc(p.x, p.y, hit ? 5.2 : 4.2, 0, Math.PI * 2);
        ctx.fillStyle = hit ? "#047857" : "rgba(180, 35, 24, 0.42)";
        ctx.fill();
        ctx.strokeStyle = "#fff";
        ctx.lineWidth = 1.4;
        ctx.stroke();
        ctx.restore();
      });
    } else {
      ch1.blind_particles.forEach((bp, idx) => {
        const pp = ch1.pulled_particles[idx];
        const pOld = view.toPt([bp[0], bp[1]]);
        const pNew = view.toPt([pp[0], pp[1]]);

        if (state.showPullArrows) {
          ctx.save();
          ctx.beginPath();
          ctx.arc(pOld.x, pOld.y, 3.2, 0, Math.PI * 2);
          ctx.fillStyle = "rgba(148, 163, 184, 0.48)";
          ctx.fill();
          ctx.restore();
          drawArrowScreen(ctx, pOld.x, pOld.y, pNew.x, pNew.y, "rgba(15, 118, 110, 0.55)", 1.5);
        }

        ctx.save();
        ctx.beginPath();
        ctx.arc(pNew.x, pNew.y, 5.0, 0, Math.PI * 2);
        ctx.fillStyle = "#047857";
        ctx.fill();
        ctx.strokeStyle = "#fff";
        ctx.lineWidth = 1.4;
        ctx.stroke();
        ctx.restore();
      });
    }

    const pT = view.toPt(ch1.true_pose_xy);
    drawPill(ctx, pT.x + 68, pT.y - 24, "真实位姿峰值", {
      bg: "#eaf1ff",
      border: "#93c5fd",
      color: "#1e40af",
    });

    drawPill(
      ctx,
      view.left + view.width / 2,
      view.top + 16,
      state.mode === "fs1"
        ? `FastSLAM 1.0 盲撒：仅 ${ch1.hits_fs1}/${ch1.total_demo} 颗撞入绿色高似然带，其余 25 颗全浪费！`
        : `FastSLAM 2.0 观测引导：proposal_sampling 将 ${ch1.hits_fs2}/${ch1.total_demo} 颗全数拉入高似然带！`,
      {
        bg: state.mode === "fs1" ? "#fff7ed" : "#e6f5f2",
        border: state.mode === "fs1" ? "#fdba74" : "#86efac",
        color: state.mode === "fs1" ? "#9a3412" : "#115e59",
      }
    );
  }

  /* ---------- Chapter 2: Dual Jacobians Hv vs Hf ---------- */

  function drawJacobianCard(ctx, box, ch2, modeIdx) {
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

    ctx.fillStyle = C.fs2;
    ctx.font = `800 12px ${FONT}`;
    ctx.textAlign = "left";
    ctx.textBaseline = "middle";
    ctx.fillText("FastSLAM 2.0 新增武器对照", left, y);

    // 1. Particle.P badge
    y += 20;
    roundRectPath(ctx, left, y, w, 52, 10);
    ctx.fillStyle = "#eaf1ff";
    ctx.fill();
    ctx.strokeStyle = "#93c5fd";
    ctx.stroke();
    ctx.font = `750 10.5px ${MONO}`;
    ctx.fillStyle = "#1e40af";
    ctx.fillText("新增 self.P = np.eye(3) (3×3 位姿协方差)", left + 10, y + 18);
    ctx.font = `600 10px ${FONT}`;
    ctx.fillStyle = C.inkSoft;
    ctx.fillText("记录单粒子当前位姿先验弹性，用于精度融合", left + 10, y + 37);

    // 2. Hv (2x3) matrix with highlighted column
    y += 72;
    ctx.fillStyle = "#047857";
    ctx.font = `750 11.5px ${FONT}`;
    ctx.fillText("★ 苏醒的车体雅可比 Hv = ∂z/∂x (2×3)", left, y);

    const colLabels = ["∂/∂x", "∂/∂y", "∂/∂θ"];
    const rowLabels = ["距离 r", "夹角 b"];
    const cellW = (w - 48) / 3;
    const cellH = 36;
    const mLeft = left + 46;
    const mTop = y + 28;

    colLabels.forEach((cl, c) => {
      ctx.font = `700 10px ${MONO}`;
      ctx.fillStyle = c === modeIdx ? "#047857" : C.muted;
      ctx.textAlign = "center";
      ctx.fillText(cl, mLeft + (c + 0.5) * cellW, mTop - 10);
    });

    for (let r = 0; r < 2; r++) {
      ctx.font = `650 10px ${FONT}`;
      ctx.fillStyle = C.inkSoft;
      ctx.textAlign = "right";
      ctx.fillText(rowLabels[r], mLeft - 6, mTop + (r + 0.5) * cellH);

      for (let c = 0; c < 3; c++) {
        const active = c === modeIdx;
        ctx.fillStyle = active ? "rgba(4, 120, 87, 0.16)" : "#ffffff";
        ctx.fillRect(mLeft + c * cellW, mTop + r * cellH, cellW, cellH);
        ctx.strokeStyle = active ? "#047857" : "#cbd6e4";
        ctx.lineWidth = active ? 1.8 : 1;
        ctx.strokeRect(mLeft + c * cellW, mTop + r * cellH, cellW, cellH);

        ctx.font = `750 11px ${MONO}`;
        ctx.fillStyle = active ? "#065f46" : C.ink;
        ctx.textAlign = "center";
        ctx.fillText(
          ch2.hv[r][c].toFixed(2),
          mLeft + (c + 0.5) * cellW,
          mTop + (r + 0.5) * cellH
        );
      }
    }

    // 3. Hf (2x2) landmark Jacobian comparison
    y = mTop + 2 * cellH + 30;
    ctx.textAlign = "left";
    ctx.fillStyle = C.purple;
    ctx.font = `750 11.5px ${FONT}`;
    ctx.fillText("对比路标雅可比 Hf = ∂z/∂m (2×2)", left, y);

    const fTop = y + 18;
    const fCellW = (w - 48) / 2;
    for (let r = 0; r < 2; r++) {
      ctx.font = `650 10px ${FONT}`;
      ctx.fillStyle = C.inkSoft;
      ctx.textAlign = "right";
      ctx.fillText(rowLabels[r], mLeft - 6, fTop + (r + 0.5) * cellH);

      for (let c = 0; c < 2; c++) {
        ctx.fillStyle = "#ffffff";
        ctx.fillRect(mLeft + c * fCellW, fTop + r * cellH, fCellW, cellH);
        ctx.strokeStyle = "#cbd6e4";
        ctx.lineWidth = 1;
        ctx.strokeRect(mLeft + c * fCellW, fTop + r * cellH, fCellW, cellH);

        ctx.font = `700 11px ${MONO}`;
        ctx.fillStyle = C.purple;
        ctx.textAlign = "center";
        ctx.fillText(
          (ch2.hf[r][c] >= 0 ? "+" : "") + ch2.hf[r][c].toFixed(2),
          mLeft + (c + 0.5) * fCellW,
          fTop + (r + 0.5) * cellH
        );
      }
    }

    drawPill(
      ctx,
      box.x + box.w / 2,
      box.y + box.h - 28,
      "精确对称：Hv[:, 0:2] = -Hf ，且 Hv[1, 2] = -1.0",
      { bg: "#f5f3ff", border: "#c4b5fd", color: "#5b21b6", font: `700 10px ${MONO}` }
    );
    ctx.restore();
  }

  function drawChapter2(ctx, region, state) {
    const ch2 = DATA.chapter2_jacobians;
    const mode = ch2.perturb_modes[state.modeIdx] || ch2.perturb_modes[0];

    const leftW = Math.round(region.w * 0.57);
    const worldBox = { x: region.x, y: region.y, w: leftW, h: region.h };
    const cardBox = { x: region.x + leftW, y: region.y, w: region.w - leftW, h: region.h };

    const view = createWorldView(
      worldBox,
      { xMin: 3.5, xMax: 16.5, yMin: 0.8, yMax: 11.8 },
      { left: 38, right: 12, top: 16, bottom: 26 }
    );
    drawWorldGrid(ctx, view, 2, 2, 10.5);

    const pRob = view.toPt(ch2.pose_xy);
    const pLm = view.toPt(ch2.lm_xy);

    // 8-6-10 right triangle legs
    const pCorner = view.toPt([ch2.lm_xy[0], ch2.pose_xy[1]]);
    ctx.save();
    ctx.strokeStyle = "#cbd5e1";
    ctx.setLineDash([4, 4]);
    ctx.lineWidth = 1.4;
    ctx.beginPath();
    ctx.moveTo(pRob.x, pRob.y);
    ctx.lineTo(pCorner.x, pCorner.y);
    ctx.lineTo(pLm.x, pLm.y);
    ctx.stroke();

    ctx.fillStyle = C.muted;
    ctx.font = `650 10px ${MONO}`;
    ctx.textAlign = "center";
    ctx.fillText("dx = 8.0m", (pRob.x + pCorner.x) / 2, pRob.y + 15);
    ctx.textAlign = "left";
    ctx.fillText("dy = 6.0m", pCorner.x + 6, (pCorner.y + pLm.y) / 2);
    ctx.restore();

    // Baseline sightline d = 10.0m
    ctx.save();
    ctx.strokeStyle = "#94a3b8";
    ctx.lineWidth = 1.8;
    ctx.setLineDash([6, 4]);
    ctx.beginPath();
    ctx.moveTo(pRob.x, pRob.y);
    ctx.lineTo(pLm.x, pLm.y);
    ctx.stroke();
    ctx.restore();

    drawTrueRfid(ctx, view, ch2.lm_xy[0], ch2.lm_xy[1], "路标 (14, 9)", true, { dx: 0, dy: -16 });
    drawRobotMarker(ctx, view, ch2.pose_xy, ch2.yaw_deg, "#64748b", 5.8);

    // Perturbed robot pose
    const newPose = [
      ch2.pose_xy[0] + mode.delta_pose[0],
      ch2.pose_xy[1] + mode.delta_pose[1],
    ];
    const newYaw = ch2.yaw_deg + (mode.delta_pose[2] * 180) / Math.PI;
    const pNew = view.toPt(newPose);

    if (mode.key !== "dyaw_pos") {
      drawArrowScreen(ctx, pRob.x, pRob.y, pNew.x, pNew.y, C.lmEst, 2.6);
    }
    ctx.save();
    ctx.strokeStyle = C.lmEst;
    ctx.lineWidth = 2.2;
    ctx.beginPath();
    ctx.moveTo(pNew.x, pNew.y);
    ctx.lineTo(pLm.x, pLm.y);
    ctx.stroke();
    ctx.restore();

    drawRobotMarker(ctx, view, newPose, newYaw, C.lmEst, 6.8);

    drawPill(
      ctx,
      view.left + view.width / 2,
      view.top + 16,
      `${mode.title} → Δr=${mode.dr >= 0 ? "+" : ""}${mode.dr.toFixed(2)}m, Δb=${mode.db_deg >= 0 ? "+" : ""}${mode.db_deg.toFixed(2)}°`,
      {
        bg: "#eaf8f1",
        border: "#86efac",
        color: "#065f46",
        minX: view.left + 6,
        maxX: view.left + view.width - 6,
      }
    );

    drawJacobianCard(ctx, cardBox, ch2, state.modeIdx);
  }

  /* ---------- Chapter 3: Single-Particle Precision Matrix Fusion ---------- */

  function drawChapter3(ctx, region, state) {
    const ch3 = DATA.chapter3_fusion;
    const view = createWorldView(
      region,
      { xMin: 3.4, xMax: 12.2, yMin: -3.0, yMax: 8.4 },
      { left: 42, right: 18, top: 18, bottom: 26 }
    );
    drawWorldGrid(ctx, view, 2, 2, 7.5);

    // 1. Sensor constraint annulus around LM#0 [10, -2]
    if (state.showSensor) {
      drawRangeAnnulus(ctx, view, ch3.anchor_xy, ch3.z_obs.r, 0.55);
    }
    drawTrueRfid(ctx, view, ch3.anchor_xy[0], ch3.anchor_xy[1], "老锚点 LM#0 (10, -2)", true, {
      dx: 10,
      dy: -18,
    });

    // True pose star reference
    drawRobotMarker(ctx, view, ch3.true_pose_xy, ch3.true_yaw_deg, C.trueLine, 5.8);
    const pTrue = view.toPt(ch3.true_pose_xy);
    drawPill(ctx, pTrue.x + 56, pTrue.y + 20, "真实位姿 (7.8, 4.2, 58°)", {
      bg: "#eaf1ff",
      border: "#93c5fd",
      color: "#1e40af",
      font: `650 10px ${MONO}`,
    });

    // 2. Odometry drifted prior (x_pred, P)
    drawCovEllipse(ctx, view, ch3.prior_xy, ch3.prior_ell, {
      fill: "rgba(148, 163, 184, 0.12)",
      stroke: "#64748b",
      dash: [6, 4],
      width: 1.9,
    });
    drawRobotMarker(ctx, view, ch3.prior_xy, ch3.prior_yaw_deg, "#64748b", 6.2);
    const pPrior = view.toPt(ch3.prior_xy);
    drawPill(
      ctx,
      pPrior.x - 16,
      pPrior.y - 32,
      `先验 x_pred (误差 ${ch3.prior_err.toFixed(2)}m, 偏 ${ch3.prior_yaw_err_deg}°)`,
      { bg: "rgba(255,255,255,0.95)", border: "#94a3b8", color: C.inkSoft }
    );

    // 3. Fused posterior proposal (x_new, P_new)
    if (state.showFused) {
      drawCovEllipse(ctx, view, ch3.post_xy, ch3.post_ell, {
        fill: "rgba(4, 120, 87, 0.16)",
        stroke: C.lmEst,
        width: 2.3,
      });
      const pPost = view.toPt(ch3.post_xy);
      drawArrowScreen(ctx, pPrior.x, pPrior.y, pPost.x, pPost.y, C.lmEst, 2.8);
      drawRobotMarker(ctx, view, ch3.post_xy, ch3.post_yaw_deg, C.lmEst, 7.0);

      drawPill(
        ctx,
        pPost.x + 74,
        pPost.y - 26,
        `融合后 x_new (误差降至 ${ch3.post_err.toFixed(2)}m, 航向 +1.5°!)`,
        { bg: "#eaf8f1", border: "#047857", color: "#065f46" }
      );
    }

    // Bottom-left equation inset card (narrow width 218px so wide gap before x=10m!)
    const bx = view.left + 10;
    const by = view.top + view.height - 86;
    ctx.save();
    roundRectPath(ctx, bx, by, 218, 74, 11);
    ctx.fillStyle = "rgba(255, 255, 255, 0.95)";
    ctx.fill();
    ctx.strokeStyle = "#cbd6e4";
    ctx.stroke();

    ctx.fillStyle = C.fs2;
    ctx.font = `750 9.5px ${FONT}`;
    ctx.textAlign = "left";
    ctx.textBaseline = "top";
    ctx.fillText("proposal_sampling 精度融合：", bx + 9, by + 9);

    ctx.font = `700 9px ${MONO}`;
    ctx.fillStyle = C.ink;
    ctx.fillText("① P' = (HvᵀSf⁻¹Hv + P⁻¹)⁻¹", bx + 9, by + 30);
    ctx.fillText("② x' = x + P'HvᵀSf⁻¹dz", bx + 9, by + 50);
    ctx.restore();

    drawPill(
      ctx,
      view.left + view.width / 2,
      view.top + 16,
      state.showFused
        ? `精度相加一拍牵引 ${ch3.pull_dist.toFixed(2)}m、掰正车头 +${ch3.pull_dyaw_deg.toFixed(1)}°！`
        : "开启“精度融合牵引结果”，观察粒子如何滑入绿色观测窄带！",
      { bg: "rgba(230, 245, 242, 0.96)", border: "#86efac", color: "#115e59" }
    );
  }

  /* ---------- Chapter 4: Direct Canvas Hit-Testing on Pull Magnitude ---------- */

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
      { xMin: 1.4, xMax: 17.2, yMin: -0.8, yMax: 10.2 },
      { left: 42, right: 18, top: 18, bottom: 26 }
    );
    drawWorldGrid(ctx, view, 2, 2, 9.5);

    ch4HitTargets = [];
    const pAnchor = view.toPt(ch4.anchor_xy);
    drawTrueRfid(ctx, view, ch4.anchor_xy[0], ch4.anchor_xy[1], "被观测路标 (10, 4)", true, {
      dx: 0,
      dy: -18,
    });

    const tagDirs = {
      P_A: { dx: 0, dy: -32 },
      P_B: { dx: 0, dy: 34 },
      P_C: { dx: 0, dy: -32 },
      P_D: { dx: 0, dy: 34 },
    };

    ch4.candidates.forEach((cand) => {
      const p0 = view.toPt(cand.prior_xy);
      const p1 = view.toPt(cand.post_xy);
      ch4HitTargets.push({ id: cand.id, x: p0.x, y: p0.y, r: 30 });

      const isBest = cand.id === ch4.best_id;
      const isPicked = cand.id === state.pickedId;

      let col = "#334155";
      let stroke = "#94a3b8";
      let bg = "rgba(255,255,255,0.95)";
      if (revealed) {
        if (isBest) {
          col = "#047857";
          stroke = "#047857";
          bg = "#eaf8f1";
        } else if (isPicked) {
          col = "#b42318";
          stroke = "#b42318";
          bg = "#fff1f0";
        }
      }

      // Sightline to central landmark
      ctx.save();
      ctx.strokeStyle = cand.id === "P_B" ? "rgba(217, 119, 6, 0.45)" : "rgba(148, 163, 184, 0.4)";
      ctx.lineWidth = 1.4;
      ctx.setLineDash(cand.id === "P_B" ? [3, 4] : [6, 4]);
      ctx.beginPath();
      ctx.moveTo(p0.x, p0.y);
      ctx.lineTo(pAnchor.x, pAnchor.y);
      ctx.stroke();
      ctx.restore();

      // Prior P circle
      drawCovEllipse(ctx, view, cand.prior_xy, cand.prior_ell, {
        fill: revealed && isBest ? "rgba(4, 120, 87, 0.11)" : "rgba(15, 118, 110, 0.07)",
        stroke,
        width: 1.6,
      });

      if (revealed) {
        drawRobotMarker(ctx, view, cand.prior_xy, cand.prior_yaw_deg, "#94a3b8", 5.0);
        drawArrowScreen(ctx, p0.x, p0.y, p1.x, p1.y, isBest ? "#047857" : C.fs1, 2.8);
        drawRobotMarker(ctx, view, cand.post_xy, cand.post_yaw_deg, col, 6.8);
      } else {
        drawRobotMarker(ctx, view, cand.prior_xy, cand.prior_yaw_deg, col, 6.6);
      }

      const off = tagDirs[cand.id];
      const txt = revealed
        ? `${cand.id}: 拉动 ||Δx|| = ${cand.pull_m.toFixed(2)}m`
        : `${cand.id} (P=${cand.p_pos_var}, Pf=${cand.pf_lm_var}, dz=${cand.dz_r}m)`;
      drawPill(ctx, p0.x + off.dx, p0.y + off.dy, txt, {
        bg,
        border: stroke,
        color: col,
        font: `650 10px ${MONO}`,
      });
    });

    drawPill(
      ctx,
      view.left + view.width / 2,
      view.top + 16,
      revealed
        ? "揭晓：唯有“先验 P 宽愿听劝 + 老锚点 Pf 准证据硬”的 P_C 被猛拉 1.12m！"
        : "直接点击四角候选粒子 P_A ~ P_D，预测谁会被 proposal_sampling 拉出最远一步！",
      { bg: "rgba(230, 245, 242, 0.96)", border: "#86efac", color: "#115e59" }
    );
  }

  /* ---------- Chapter 5: 5-Step Single-Frame Pipeline ---------- */

  function drawChapter5(ctx, region, state) {
    const ch5 = DATA.chapter5_pipeline;
    const st = ch5.stages[state.stageKey] || ch5.stages.proposal;

    const view = createWorldView(
      region,
      { xMin: 5.8, xMax: 16.8, yMin: 4.0, yMax: 11.8 },
      { left: 42, right: 18, top: 18, bottom: 26 }
    );
    drawWorldGrid(ctx, view, 2, 2, 11.0);

    drawTrueRfid(ctx, view, ch5.anchor_xy[0], ch5.anchor_xy[1], "真实 LM#1 (15, 10)", true, {
      dx: -68,
      dy: 14,
    });
    drawRobotMarker(ctx, view, ch5.true_pose_xy, 72.0, C.trueLine, 6.4);
    const pTrue = view.toPt(ch5.true_pose_xy);
    drawPill(ctx, pTrue.x + 56, pTrue.y - 20, "真实车位 (9.25, 6.10)", {
      bg: "#eaf1ff",
      border: "#93c5fd",
      color: "#1e40af",
      font: `650 10px ${MONO}`,
    });

    // Private LM#1 cloud
    st.lms.forEach(([lx, ly]) => {
      drawEstLandmarkCross(ctx, view, lx, ly, "rgba(4, 120, 87, 0.55)", 4.4);
    });

    // Optional FastSLAM 1.0 frozen poses ghost comparison on stage 4 & 5
    if (state.showFs1Ghost && st.fs1_poses) {
      st.fs1_poses.forEach((fp, idx) => {
        const pOld = view.toPt(fp);
        const curPt = st.poses[idx];
        const pNew = view.toPt(curPt);
        ctx.save();
        ctx.beginPath();
        ctx.arc(pOld.x, pOld.y, 4.0, 0, Math.PI * 2);
        ctx.fillStyle = "rgba(148, 163, 184, 0.55)";
        ctx.fill();
        ctx.restore();
        if (state.stageKey === "proposal") {
          drawArrowScreen(ctx, pOld.x, pOld.y, pNew.x, pNew.y, "rgba(15, 118, 110, 0.50)", 1.5);
        }
      });
    }

    // Current particle poses (sized by weight on stages 2..4)
    st.poses.forEach((pt) => {
      const p = view.toPt(pt);
      const w = pt[2] ?? 1 / 18;
      const r = state.stageKey === "predict" || state.stageKey === "resample"
        ? 4.8
        : Math.max(3.2, Math.min(8.5, 3.0 + w * 26));
      ctx.save();
      ctx.beginPath();
      ctx.arc(p.x, p.y, r, 0, Math.PI * 2);
      ctx.fillStyle =
        state.stageKey === "proposal" || state.stageKey === "resample"
          ? "#0f766e"
          : C.particle;
      ctx.globalAlpha = 0.82;
      ctx.fill();
      ctx.strokeStyle = "#fff";
      ctx.lineWidth = 1.3;
      ctx.stroke();
      ctx.restore();
    });

    const titles = {
      predict: `① predict_particles：里程计盲撒推偏 (群均差 ${st.pose_err.toFixed(2)}m, 散布 ${st.spread.toFixed(2)}m)`,
      weight: `② compute_weight：按观测残差赋权 (N_eff = ${st.n_eff.toFixed(1)}，圆点大小代表权重)`,
      lm_update: `③ update_landmark：收缩 2×2 路标，但粒子位姿仍冻结在 ${st.pose_err.toFixed(2)}m`,
      proposal: `④ proposal_sampling (2.0 独有！)：重采样前全群位姿主动收拢 (散布 0.76m→${st.spread.toFixed(2)}m)！`,
      resample: `⑤ resampling：优胜劣汰连人带图克隆，均差压至 ${st.pose_err.toFixed(2)}m · 路标差 ${st.lm_err.toFixed(2)}m`,
    };
    drawPill(ctx, view.left + view.width / 2, view.top + 16, titles[state.stageKey], {
      bg: state.stageKey === "proposal" ? "#e6f5f2" : "#fff7ed",
      border: state.stageKey === "proposal" ? "#86efac" : "#fdba74",
      color: state.stageKey === "proposal" ? "#115e59" : "#9a3412",
    });
  }

  /* ---------- Chapter 6: Head-to-Head FastSLAM 1.0 vs 2.0 ---------- */

  function drawDualErrorChart(ctx, box, pair) {
    const m = { left: 48, right: 20, top: 24, bottom: 26 };
    const plotX = box.x + m.left;
    const plotY = box.y + m.top;
    const plotW = box.w - m.left - m.right;
    const plotH = box.h - m.top - m.bottom;

    const maxE = Math.max(
      1.5,
      ...pair.fs1_err_series.map((p) => p[1]),
      ...pair.fs2_err_series.map((p) => p[1])
    );
    const yCeil = Math.ceil(maxE * 1.1 * 2) / 2;

    ctx.save();
    ctx.fillStyle = C.inkSoft;
    ctx.font = `700 11px ${FONT}`;
    ctx.textAlign = "left";
    ctx.textBaseline = "bottom";
    ctx.fillText(
      `${pair.title} 实时定位误差对比：橙线 FastSLAM 1.0 (${pair.fs1_rmse.toFixed(3)}m) vs 青线 FastSLAM 2.0 (${pair.fs2_rmse.toFixed(3)}m)`,
      plotX,
      plotY - 6
    );

    ctx.fillStyle = "#fbfdff";
    ctx.fillRect(plotX, plotY, plotW, plotH);
    ctx.strokeStyle = "#cbd6e4";
    ctx.strokeRect(plotX, plotY, plotW, plotH);

    const toX = (t) => plotX + (t / 50.0) * plotW;
    const toY = (v) => plotY + plotH - (Math.min(yCeil, v) / yCeil) * plotH;

    // FS 1.0 orange curve
    ctx.strokeStyle = C.fs1;
    ctx.lineWidth = 1.9;
    ctx.globalAlpha = 0.85;
    ctx.beginPath();
    pair.fs1_err_series.forEach((pt, i) => {
      if (i === 0) ctx.moveTo(toX(pt[0]), toY(pt[1]));
      else ctx.lineTo(toX(pt[0]), toY(pt[1]));
    });
    ctx.stroke();

    // FS 2.0 bold teal curve
    ctx.strokeStyle = C.fs2;
    ctx.lineWidth = 2.6;
    ctx.globalAlpha = 1.0;
    ctx.beginPath();
    pair.fs2_err_series.forEach((pt, i) => {
      if (i === 0) ctx.moveTo(toX(pt[0]), toY(pt[1]));
      else ctx.lineTo(toX(pt[0]), toY(pt[1]));
    });
    ctx.stroke();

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
    const ch6 = DATA.chapter6_head_to_head;
    const pair = ch6.pairs.find((p) => p.key === state.pairKey) || ch6.pairs[0];

    const topH = Math.round(region.h * 0.65);
    const worldBox = { x: region.x, y: region.y, w: region.w, h: topH };
    const botBox = { x: region.x, y: region.y + topH + 4, w: region.w, h: region.h - topH - 4 };

    const view = createWorldView(
      worldBox,
      { xMin: -15.2, xMax: 21.2, yMin: -4.8, yMax: 25.4 },
      { left: 42, right: 18, top: 14, bottom: 24 }
    );
    drawWorldGrid(ctx, view, 5, 5, 20.5);

    drawPolylineWorld(ctx, view, ch6.true_trace, { color: C.trueLine, width: 2.0, dash: [6, 4] });
    drawPolylineWorld(ctx, view, pair.fs1_trace, { color: C.fs1, width: 2.2, alpha: 0.82 });
    drawPolylineWorld(ctx, view, pair.fs2_trace, { color: C.fs2, width: 3.0, halo: true });

    DATA.meta.rfid.forEach(([lx, ly], idx) => {
      drawTrueRfid(ctx, view, lx, ly, `LM#${idx}`, true, RFID_OFFSETS[idx]);
    });
    pair.fs2_landmarks.forEach((xy) => {
      drawEstLandmarkCross(ctx, view, xy[0], xy[1], C.lmEst, 5.6);
    });

    const endPt = pair.fs2_trace[pair.fs2_trace.length - 1];
    drawRobotMarker(ctx, view, endPt, null, C.fs2, 6.0);

    const badgeTxt =
      pair.gain_pct > 10
        ? `${pair.title}：FastSLAM 1.0 (${pair.fs1_rmse.toFixed(3)}m) → FastSLAM 2.0 (${pair.fs2_rmse.toFixed(3)}m，误差直降 ${pair.gain_pct}%)！`
        : `${pair.title}：1.0 (${pair.fs1_rmse.toFixed(3)}m) vs 2.0 (${pair.fs2_rmse.toFixed(3)}m) 样本充裕时双双稳健收敛`;
    drawPill(ctx, view.left + view.width / 2, view.top + 15, badgeTxt, {
      bg: "#e6f5f2",
      border: "#86efac",
      color: "#115e59",
    });

    drawDualErrorChart(ctx, botBox, pair);
  }

  window.FastSlam2Draw = {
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
