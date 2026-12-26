/* 2D Gaussian covariance ellipses, nonlinear particle spread, Kalman gain geometry,
 * and synchronized position error series for the EKF Localization wireframe.
 */
(() => {
  "use strict";

  const DATA = window.EKF_WIREFRAME;
  const FONT = '"Noto Sans SC", "PingFang SC", "Microsoft YaHei", "WenQuanYi Micro Hei", system-ui, sans-serif';
  const MONO = "ui-monospace, SFMono-Regular, Menlo, Consolas, monospace";

  const C = {
    ink: "#14213d",
    inkSoft: "#475569",
    muted: "#8792a2",
    grid: "#e6edf5",
    trueLine: "#1d4ed8",
    drLine: "#475569",
    gps: "#16a34a",
    ekf: "#b42318",
    postEll: "#0f766e",
    predEll: "#d97706",
    particle: "#6d28d9",
  };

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
    bounds = { xMin: -2.0, xMax: 13.5, yMin: -1.5, yMax: 20.6 },
    margins = {}
  ) {
    const m = Object.assign({ left: 40, right: 20, top: 16, bottom: 26 }, margins);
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

  function drawWorldGrid(ctx, view, stepX = 3, stepY = 3, maxGridY = 18.5) {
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
      ctx.lineWidth = (options.width || 3) + 3.2;
      ctx.stroke();
    }

    ctx.beginPath();
    ctx.setLineDash(options.dash || []);
    pts.forEach((pt, idx) => {
      const p = view.toPt(pt);
      if (idx === 0) ctx.moveTo(p.x, p.y);
      else ctx.lineTo(p.x, p.y);
    });
    ctx.strokeStyle = options.color || C.ekf;
    ctx.lineWidth = options.width || 2.8;
    ctx.stroke();
    ctx.restore();
  }

  function drawCovEllipse(ctx, view, centerPt, ell, options = {}) {
    if (!ell) return;
    const c = view.toPt(centerPt);
    const rx = ell.a * view.scale;
    const ry = ell.b * view.scale;
    // Screen y is inverted relative to world y, so world angle +theta maps to -theta on screen!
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
    ctx.lineWidth = options.width || 2.1;
    ctx.strokeStyle = options.stroke || C.postEll;
    ctx.stroke();

    if (options.showAxes) {
      ctx.setLineDash([3, 3]);
      ctx.lineWidth = 1.3;
      ctx.beginPath();
      ctx.moveTo(c.x - rx * Math.cos(screenRot), c.y - rx * Math.sin(screenRot));
      ctx.lineTo(c.x + rx * Math.cos(screenRot), c.y + rx * Math.sin(screenRot));
      ctx.moveTo(c.x + ry * Math.sin(screenRot), c.y - ry * Math.cos(screenRot));
      ctx.lineTo(c.x - ry * Math.sin(screenRot), c.y + ry * Math.cos(screenRot));
      ctx.stroke();
    }
    ctx.restore();
  }

  function drawRobotMarker(ctx, view, pt, yawDeg, color = C.postEll, radius = 6.5) {
    const p = view.toPt(pt);
    const yawRad = (yawDeg * Math.PI) / 180;
    const tip = view.toPt([
      pt[0] + (radius * 2.5 * Math.cos(yawRad)) / view.scale,
      pt[1] + (radius * 2.5 * Math.sin(yawRad)) / view.scale,
    ]);

    ctx.save();
    ctx.beginPath();
    ctx.rect(view.left, view.top, view.width, view.height);
    ctx.clip();

    ctx.strokeStyle = color;
    ctx.lineWidth = 2.4;
    ctx.beginPath();
    ctx.moveTo(p.x, p.y);
    ctx.lineTo(tip.x, tip.y);
    ctx.stroke();

    ctx.beginPath();
    ctx.arc(p.x, p.y, radius, 0, Math.PI * 2);
    ctx.fillStyle = color;
    ctx.fill();
    ctx.lineWidth = 2;
    ctx.strokeStyle = "#fff";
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

  function drawGpsDots(ctx, view, pts, alpha = 0.55) {
    ctx.save();
    ctx.beginPath();
    ctx.rect(view.left, view.top, view.width, view.height);
    ctx.clip();
    ctx.fillStyle = C.gps;
    ctx.globalAlpha = alpha;
    pts.forEach((pt, idx) => {
      // Plot every step dot cleanly
      if (idx % 2 !== 0 && pts.length > 120) return;
      const p = view.toPt(pt);
      ctx.beginPath();
      ctx.arc(p.x, p.y, 2.7, 0, Math.PI * 2);
      ctx.fill();
    });
    ctx.restore();
  }

  /* ---------- Chapter Renderers ---------- */

  function drawOverview(ctx, region) {
    const ch1 = DATA.chapter1_fusion;
    const steps = DATA.chapter5_closed_loop.normal_steps;
    const view = createWorldView(region, { xMin: -1.8, xMax: 13.2, yMin: -1.2, yMax: 19.6 }, {
      left: 34,
      right: 16,
      top: 12,
      bottom: 24,
    });
    drawWorldGrid(ctx, view, 3, 3, 18.5);
    drawGpsDots(ctx, view, ch1.gps_points, 0.45);
    drawPolylineWorld(ctx, view, ch1.dr_trace, { color: C.drLine, width: 2.1 });
    drawPolylineWorld(ctx, view, ch1.true_trace, {
      color: C.trueLine,
      width: 2.3,
      dash: [6, 4],
    });
    drawPolylineWorld(ctx, view, ch1.ekf_trace, { color: C.ekf, width: 3.1, halo: true });

    // Sample covariance ellipses along trajectory
    [40, 100, 170, 240].forEach((idx) => {
      const s = steps[idx];
      drawCovEllipse(ctx, view, s.est_xy, s.post_ell, {
        stroke: "rgba(15, 118, 110, 0.65)",
        fill: "rgba(15, 118, 110, 0.1)",
        width: 1.6,
      });
    });
  }

  function drawChapter1(ctx, region, state) {
    const ch1 = DATA.chapter1_fusion;
    const view = createWorldView(region);
    drawWorldGrid(ctx, view, 3, 3, 18.5);

    if (state.showGps) {
      drawGpsDots(ctx, view, ch1.gps_points, 0.65);
    }

    drawPolylineWorld(ctx, view, ch1.true_trace, {
      color: C.trueLine,
      width: 2.5,
      dash: [6, 4],
    });

    if (state.showDr) {
      drawPolylineWorld(ctx, view, ch1.dr_trace, { color: C.drLine, width: 2.5 });
      const drEnd = view.toPt(ch1.dr_trace[ch1.dr_trace.length - 1]);
      drawPill(ctx, drEnd.x - 42, drEnd.y - 16, `只看里程计终点漂移 ${ch1.metrics.dr_final_err.toFixed(2)} m`, {
        color: C.drLine,
        bg: "#f8fafc",
      });
    }

    if (state.showEkf) {
      drawPolylineWorld(ctx, view, ch1.ekf_trace, { color: C.ekf, width: 3.3, halo: true });
    }

    const s0 = view.toPt([0, 0]);
    drawPill(ctx, s0.x + 36, s0.y + 18, "起点 (0, 0)", { color: C.inkSoft });

    drawPill(
      ctx,
      view.left + view.width / 2,
      view.top + 18,
      `25s 全程平均位置误差：只看里程计 ${ch1.metrics.dr_rmse.toFixed(2)}m · 只看 GPS ${ch1.metrics.gps_rmse.toFixed(2)}m → 融合 ${ch1.metrics.ekf_rmse.toFixed(2)}m`,
      { color: C.ekf, bg: "#fff1f0", border: "rgba(180,35,24,0.4)" }
    );
  }

  function drawChapter2(ctx, region, state) {
    const item =
      DATA.chapter2_ellipses.find((e) => e.key === state.ellKey) || DATA.chapter2_ellipses[2];
    const ell = item.ellipse;

    const view = createWorldView(region, { xMin: -2.0, xMax: 2.0, yMin: -1.8, yMax: 2.2 });
    drawWorldGrid(ctx, view, 1, 1, 2.0);

    drawCovEllipse(ctx, view, [0, 0], ell, {
      stroke: C.postEll,
      fill: "rgba(15, 118, 110, 0.13)",
      width: 2.8,
      showAxes: true,
    });

    const yawVis = state.ellKey === "tilted_corr" ? 41.4 : 0.0;
    drawRobotMarker(ctx, view, [0, 0], yawVis, C.postEll, 7.5);

    const c = view.toPt([0, 0]);
    const tipA = view.toPt([
      ell.a * Math.cos(ell.angle_rad),
      ell.a * Math.sin(ell.angle_rad),
    ]);
    drawPill(ctx, tipA.x + 48, tipA.y - 16, `长半轴 a = ${ell.a.toFixed(2)} m`, {
      color: C.postEll,
      bg: "#e6f5f2",
      border: "rgba(15,118,110,0.45)",
    });
    drawPill(ctx, c.x, c.y + ell.b * view.scale + 24, `短半轴 b = ${ell.b.toFixed(2)} m · 倾角 ${ell.angle_deg.toFixed(1)}°`, {
      color: C.ink,
    });

    drawPill(
      ctx,
      view.left + view.width / 2,
      view.top + 18,
      `${item.label}（圈出约 95% 的可能位置）`,
      { color: C.ink, bg: "rgba(255,255,255,0.95)" }
    );
  }

  function drawChapter3(ctx, region, state) {
    const ch3 = DATA.chapter3_jacobian;
    const view = createWorldView(region, { xMin: 2.1, xMax: 6.4, yMin: 0.7, yMax: 4.9 });
    drawWorldGrid(ctx, view, 1, 1, 4.5);

    // Initial prior ellipse & particles
    drawCovEllipse(ctx, view, ch3.start_xy, ch3.start_ell, {
      stroke: C.postEll,
      fill: "rgba(15, 118, 110, 0.12)",
      width: 2.2,
    });
    drawRobotMarker(ctx, view, ch3.start_xy, ch3.start_yaw_deg, C.postEll, 6.5);

    // Motion arrow
    drawArrowWorld(ctx, view, ch3.start_xy, ch3.pred_xy, C.inkSoft, 2.2, [5, 4]);

    // True nonlinear propagated particles (banana/crescent cloud!)
    if (state.showParticles) {
      ctx.save();
      ctx.beginPath();
      ctx.rect(view.left, view.top, view.width, view.height);
      ctx.clip();
      ctx.fillStyle = C.particle;
      ctx.globalAlpha = 0.58;
      ch3.particles_after.forEach((pt) => {
        const p = view.toPt(pt);
        ctx.beginPath();
        ctx.arc(p.x, p.y, 3.3, 0, Math.PI * 2);
        ctx.fill();
      });
      ctx.restore();
    }

    if (state.showNaive) {
      drawCovEllipse(ctx, view, ch3.pred_xy, ch3.naive_ell, {
        stroke: C.ekf,
        width: 2.1,
        dash: [4, 4],
      });
    }

    if (state.showJacobian) {
      drawCovEllipse(ctx, view, ch3.pred_xy, ch3.ekf_ell, {
        stroke: C.predEll,
        fill: "rgba(217, 119, 6, 0.11)",
        width: 2.8,
        showAxes: true,
      });
    }

    drawRobotMarker(ctx, view, ch3.pred_xy, ch3.start_yaw_deg + 11.0, C.predEll, 6.5);

    const sp = view.toPt(ch3.start_xy);
    const pp = view.toPt(ch3.pred_xy);
    drawPill(ctx, sp.x - 16, sp.y + 34, "上一拍的位置与范围", { color: C.postEll, bg: "#e6f5f2" });
    drawPill(
      ctx,
      pp.x + 22,
      pp.y - 68,
      "车头角只偏一点，前进后会向侧面散开",
      { color: C.particle, bg: "#f5f3ff", border: "rgba(109,40,217,0.45)" }
    );
    if (state.showJacobian) {
      drawPill(
        ctx,
        pp.x + 42,
        pp.y + 58,
        `按当前车头朝向放大的预测椭圆 (a=${ch3.ekf_ell.a.toFixed(2)}m)`,
        { color: "#92400e", bg: "#fffbeb", border: "rgba(217,119,6,0.45)" }
      );
    }
  }

  function drawChapter4(ctx, region, state) {
    const ch4 = DATA.chapter4_update;
    const revealed = state.prediction !== null;
    const curCase = revealed
      ? ch4.cases.find((c) => c.key === state.rKey) || ch4.cases[1]
      : ch4.cases[1];

    const view = createWorldView(region, { xMin: 2.6, xMax: 6.9, yMin: 0.4, yMax: 4.5 });
    drawWorldGrid(ctx, view, 1, 1, 4.0);

    // Prior predicted ellipse PPred
    drawCovEllipse(ctx, view, ch4.pred_xy, ch4.pred_ell, {
      stroke: C.predEll,
      fill: "rgba(217, 119, 6, 0.08)",
      width: 2.2,
      dash: [6, 4],
    });

    // GPS observation circle (radius proportional to r_sigma for visual intuition, capped cleanly)
    const rEll = {
      a: Math.min(1.6, Math.sqrt(3.0) * curCase.r_sigma * 0.55),
      b: Math.min(1.6, Math.sqrt(3.0) * curCase.r_sigma * 0.55),
      angle_rad: 0,
    };
    drawCovEllipse(ctx, view, ch4.z_xy, rEll, {
      stroke: "rgba(22, 163, 74, 0.6)",
      fill: "rgba(22, 163, 74, 0.07)",
      width: 1.7,
      dash: [4, 4],
    });

    // Innovation vector y = z - H*xPred
    drawArrowWorld(ctx, view, ch4.pred_xy, ch4.z_xy, "#64748b", 2.0, [4, 4]);

    // Posterior updated ellipse PEst & jump xPred -> xEst
    drawCovEllipse(ctx, view, curCase.est_xy, curCase.post_ell, {
      stroke: C.postEll,
      fill: "rgba(15, 118, 110, 0.16)",
      width: 2.8,
    });
    drawArrowWorld(ctx, view, ch4.pred_xy, curCase.est_xy, C.postEll, 3.2);

    // Markers
    drawRobotMarker(ctx, view, ch4.pred_xy, ch4.pred_yaw_deg, C.predEll, 6.0);
    drawRobotMarker(
      ctx,
      view,
      curCase.est_xy,
      ch4.pred_yaw_deg + curCase.delta_yaw_deg,
      C.postEll,
      7.0
    );

    const zp = view.toPt(ch4.z_xy);
    ctx.save();
    ctx.beginPath();
    ctx.arc(zp.x, zp.y, 6.5, 0, Math.PI * 2);
    ctx.fillStyle = C.gps;
    ctx.fill();
    ctx.lineWidth = 2;
    ctx.strokeStyle = "#fff";
    ctx.stroke();
    ctx.restore();

    const pp = view.toPt(ch4.pred_xy);
    const ep = view.toPt(curCase.est_xy);

    drawPill(ctx, pp.x - 56, pp.y + 30, `预测位置 (${ch4.pred_xy[0].toFixed(2)}, ${ch4.pred_xy[1].toFixed(2)})`, {
      color: "#92400e",
      bg: "#fffbeb",
    });
    drawPill(ctx, zp.x + 36, zp.y - 24, `GPS 报的位置 (${ch4.z_xy[0].toFixed(2)}, ${ch4.z_xy[1].toFixed(2)})`, {
      color: "#15803d",
      bg: "#f0fdf4",
      border: "rgba(22,163,74,0.45)",
    });
    drawPill(
      ctx,
      ep.x + 54,
      ep.y + 34,
      `更新后的位置 (${curCase.est_xy[0].toFixed(2)}, ${curCase.est_xy[1].toFixed(2)})`,
      { color: C.postEll, bg: "#e6f5f2", border: "rgba(15,118,110,0.5)" }
    );

    const summaryLabel = revealed
      ? `${curCase.label}：椭圆长半轴从 ${ch4.pred_ell.a.toFixed(2)}m 收窄至 ${curCase.post_ell.a.toFixed(2)}m（航向同步修正 +${curCase.delta_yaw_deg.toFixed(2)}°）`
      : "先看默认档：橙色是预测范围，绿色是 GPS 的范围；选一个预测后再揭示结果";
    drawPill(
      ctx,
      view.left + view.width / 2,
      view.top + 18,
      summaryLabel,
      { color: C.ink, bg: "rgba(255,255,255,0.95)" }
    );
  }

  function drawChapter5(ctx, region, state) {
    const ch5 = DATA.chapter5_closed_loop;
    const steps = state.tunnelOutage ? ch5.outage_steps : ch5.normal_steps;
    const idx = Math.max(0, Math.min(steps.length - 1, state.stepIndex));
    const cur = steps[idx];

    const center = state.phase === 1 ? cur.pred_xy : cur.est_xy;
    const bounds = state.fullView
      ? { xMin: -2.0, xMax: 13.5, yMin: -1.5, yMax: 20.6 }
      : {
          xMin: center[0] - 8.2,
          xMax: center[0] + 8.2,
          yMin: center[1] - 7.6,
          yMax: center[1] + 8.8,
        };

    const view = createWorldView(region, bounds);
    drawWorldGrid(ctx, view, state.fullView ? 3 : 2, state.fullView ? 3 : 2, bounds.yMax - 1.2);

    // True path & past EKF trace
    drawPolylineWorld(ctx, view, DATA.chapter1_fusion.true_trace, {
      color: C.trueLine,
      width: 2.2,
      dash: [6, 4],
    });
    const pastTrace = [[0, 0], ...steps.slice(0, idx).map((s) => s.est_xy)];
    if (state.phase === 2) pastTrace.push(cur.est_xy);
    drawPolylineWorld(ctx, view, pastTrace, { color: C.ekf, width: 3.0, halo: true });

    // Highlight tunnel segment on true curve if tunnelOutage enabled
    if (state.tunnelOutage) {
      const tunnelPts = DATA.chapter1_fusion.true_trace.slice(80, 94);
      drawPolylineWorld(ctx, view, tunnelPts, {
        color: "rgba(109, 40, 217, 0.28)",
        width: 12,
      });
    }

    if (state.phase === 1) {
      // Predict phase: show previous post_ell faintly + swollen pred_ell!
      drawCovEllipse(ctx, view, cur.before_xy, cur.before_ell, {
        stroke: "rgba(15, 118, 110, 0.4)",
        width: 1.5,
      });
      drawCovEllipse(ctx, view, cur.pred_xy, cur.pred_ell, {
        stroke: C.predEll,
        fill: "rgba(217, 119, 6, 0.12)",
        width: 2.6,
        dash: [6, 4],
      });
      drawRobotMarker(ctx, view, cur.pred_xy, cur.pred_yaw_deg, C.predEll, 6.5);
    } else {
      // Update phase: show pred_ell dashed + GPS point (unless in_outage) + shrunk post_ell!
      drawCovEllipse(ctx, view, cur.pred_xy, cur.pred_ell, {
        stroke: "rgba(217, 119, 6, 0.45)",
        width: 1.7,
        dash: [5, 4],
      });
      drawCovEllipse(ctx, view, cur.est_xy, cur.post_ell, {
        stroke: cur.in_outage ? C.predEll : C.postEll,
        fill: cur.in_outage ? "rgba(217, 119, 6, 0.12)" : "rgba(15, 118, 110, 0.16)",
        width: 2.7,
      });

      if (!cur.in_outage) {
        const zp = view.toPt(cur.z_xy);
        drawArrowWorld(ctx, view, cur.pred_xy, cur.z_xy, "rgba(22,163,74,0.55)", 1.8, [4, 3]);
        ctx.save();
        ctx.beginPath();
        ctx.arc(zp.x, zp.y, 5.5, 0, Math.PI * 2);
        ctx.fillStyle = C.gps;
        ctx.fill();
        ctx.lineWidth = 1.6;
        ctx.strokeStyle = "#fff";
        ctx.stroke();
        ctx.restore();
      }
      drawRobotMarker(ctx, view, cur.est_xy, cur.est_yaw_deg, cur.in_outage ? C.predEll : C.postEll, 6.8);
    }

    const activeEll = state.phase === 1 ? cur.pred_ell : cur.post_ell;
    const statusTxt = cur.in_outage
      ? `t = ${cur.t.toFixed(1)}s [隧道无 GPS！仅预测] · 椭圆长半轴膨胀至 a = ${activeEll.a.toFixed(2)} m`
      : state.phase === 1
        ? `t = ${cur.t.toFixed(1)}s [① 预测拍] · 椭圆膨胀 a: ${cur.before_ell.a.toFixed(2)} → ${cur.pred_ell.a.toFixed(2)} m`
        : `t = ${cur.t.toFixed(1)}s [② 更新拍] · 融合 GPS 后椭圆收紧 a: ${cur.pred_ell.a.toFixed(2)} → ${cur.post_ell.a.toFixed(2)} m`;

    drawPill(ctx, view.left + view.width / 2, view.top + 18, statusTxt, {
      color: cur.in_outage ? "#92400e" : C.ink,
      bg: cur.in_outage ? "#fffbeb" : "rgba(255,255,255,0.95)",
    });
  }

  function drawChapter6(ctx, region, state) {
    const exps = DATA.chapter6_experiments;
    const list = state.expGroup === "q" ? exps.by_q : exps.by_r;
    const revealed = state.prediction !== null || state.expGroup === "q";
    const curRun = revealed
      ? list.find((r) => r.key === state.focusKey) || list[1]
      : list[1];

    const topH = Math.round(region.h * 0.61);
    const botBox = {
      x: region.x + 44,
      y: region.y + topH + 24,
      w: region.w - 64,
      h: region.h - topH - 48,
    };

    const worldView = createWorldView(
      { x: region.x, y: region.y, w: region.w, h: topH },
      { xMin: -2.0, xMax: 13.5, yMin: -1.5, yMax: 20.6 },
      { left: 44, right: 20, top: 12, bottom: 20 }
    );
    drawWorldGrid(ctx, worldView, 3, 3, 18.5);
    drawGpsDots(ctx, worldView, DATA.chapter1_fusion.gps_points, 0.35);
    drawPolylineWorld(ctx, worldView, DATA.chapter1_fusion.true_trace, {
      color: C.trueLine,
      width: 2.3,
      dash: [6, 4],
    });
    drawPolylineWorld(ctx, worldView, curRun.est_trace, {
      color: C.ekf,
      width: 3.1,
      halo: true,
    });

    drawPill(
      ctx,
      worldView.left + worldView.width / 2,
      worldView.top + 16,
      `${curRun.label}：全程 RMSE = ${curRun.rmse.toFixed(3)} m · 最大瞬时误差 = ${curRun.max_err.toFixed(3)} m`,
      { color: C.ink, bg: "rgba(255,255,255,0.95)" }
    );

    // Bottom pane: real-time position error ||p_est(t) - p_true(t)|| [m]
    const yMax = 0.95;
    const toX = (t) => botBox.x + (t / 25.0) * botBox.w;
    const toY = (e) => botBox.y + ((yMax - e) / yMax) * botBox.h;
    const colors = ["#c2410c", "#047857", "#6d28d9"];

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
    ctx.fillText("实时位置定位误差曲线 ||p_est(t) - p_true(t)|| [m]", botBox.x + 2, botBox.y - 6);

    ctx.fillStyle = C.muted;
    ctx.font = `500 9.8px ${MONO}`;
    ctx.textAlign = "right";
    ctx.textBaseline = "middle";
    for (const ev of [0.8, 0.4, 0.0]) {
      ctx.fillText(`${ev.toFixed(1)}m`, botBox.x - 6, toY(ev));
    }
    ctx.textAlign = "center";
    ctx.textBaseline = "top";
    for (const tv of [0, 5, 10, 15, 20, 25]) {
      ctx.fillText(`${tv}s`, toX(tv), botBox.y + botBox.h + 4);
    }

    ctx.beginPath();
    ctx.rect(botBox.x, botBox.y, botBox.w, botBox.h);
    ctx.clip();

    list.forEach((run, idx) => {
      if (!revealed && !run.is_default) return;
      const focused = curRun.key === run.key;
      ctx.beginPath();
      run.err_series.forEach(([tVal, eVal], i) => {
        const px = toX(tVal);
        const py = toY(eVal);
        if (i === 0) ctx.moveTo(px, py);
        else ctx.lineTo(px, py);
      });
      ctx.strokeStyle = colors[idx];
      ctx.globalAlpha = focused ? 1.0 : 0.4;
      ctx.lineWidth = focused ? 2.4 : 1.4;
      ctx.stroke();
    });
    ctx.restore();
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

  window.EKFDraw = {
    C,
    prepareCanvas,
    drawOverview,
    drawChapter1,
    drawChapter2,
    drawChapter3,
    drawChapter4,
    drawChapter5,
    drawChapter6,
  };
})();
