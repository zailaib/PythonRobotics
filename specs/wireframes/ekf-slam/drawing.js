/* Joint state covariance heatmaps, Mahalanobis ellipse hit-testing,
 * off-diagonal cross-covariance spring networks, and loop-closure timelines
 * for the EKF-SLAM Simultaneous Localization and Mapping wireframe.
 */
(() => {
  "use strict";

  const DATA = window.EKF_SLAM_WIREFRAME;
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
    rfid: "#d97706",
    lmEst: "#047857",
    teal: "#0f766e",
    amber: "#d97706",
    purple: "#6d28d9",
  };

  let ch3HitTargets = [];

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
    bounds = { xMin: -14.0, xMax: 19.5, yMin: -4.5, yMax: 24.8 },
    margins = {}
  ) {
    const m = Object.assign({ left: 42, right: 18, top: 18, bottom: 26 }, margins);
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
      ctx.lineWidth = (options.width || 3) + 3.0;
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
    ctx.lineWidth = options.width || 2.8;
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

  function drawTrueRfid(ctx, view, lx, ly, label, active = true, labelOffset = { dx: 0, dy: -11 }) {
    const p = view.toPt([lx, ly]);
    ctx.save();
    ctx.translate(p.x, p.y);
    ctx.rotate(Math.PI / 4);
    const s = 6.8;
    ctx.fillStyle = active ? C.rfid : "#cbd5e1";
    ctx.fillRect(-s, -s, s * 2, s * 2);
    ctx.lineWidth = 1.8;
    ctx.strokeStyle = "#fff";
    ctx.strokeRect(-s, -s, s * 2, s * 2);
    ctx.restore();

    if (label) {
      ctx.save();
      ctx.font = `700 10px ${MONO}`;
      ctx.fillStyle = active ? "#92400e" : C.muted;
      ctx.textAlign = "center";
      ctx.textBaseline = "middle";
      ctx.fillText(label, p.x + labelOffset.dx, p.y + labelOffset.dy);
      ctx.restore();
    }
  }

  function drawEstLandmarkCross(ctx, view, lx, ly, color = C.lmEst, size = 6.2) {
    const p = view.toPt([lx, ly]);
    ctx.save();
    ctx.beginPath();
    ctx.rect(view.left, view.top, view.width, view.height);
    ctx.clip();

    ctx.strokeStyle = "#ffffff";
    ctx.lineWidth = 4.4;
    ctx.beginPath();
    ctx.moveTo(p.x - size, p.y - size);
    ctx.lineTo(p.x + size, p.y + size);
    ctx.moveTo(p.x - size, p.y + size);
    ctx.lineTo(p.x + size, p.y - size);
    ctx.stroke();

    ctx.strokeStyle = color;
    ctx.lineWidth = 2.5;
    ctx.beginPath();
    ctx.moveTo(p.x - size, p.y - size);
    ctx.lineTo(p.x + size, p.y + size);
    ctx.moveTo(p.x - size, p.y + size);
    ctx.lineTo(p.x + size, p.y - size);
    ctx.stroke();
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
      const tip = view.toPt([
        pt[0] + (radius * 2.4 * Math.cos(yawRad)) / view.scale,
        pt[1] + (radius * 2.4 * Math.sin(yawRad)) / view.scale,
      ]);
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

    const head = Math.min(8.5, len * 0.4);
    ctx.setLineDash([]);
    ctx.beginPath();
    ctx.moveTo(bx, by);
    ctx.lineTo(bx - head * Math.cos(angle - Math.PI / 7), by - head * Math.sin(angle - Math.PI / 7));
    ctx.lineTo(bx - head * Math.cos(angle + Math.PI / 7), by - head * Math.sin(angle + Math.PI / 7));
    ctx.closePath();
    ctx.fill();
    ctx.restore();
  }

  function drawSpringWave(ctx, ax, ay, bx, by, color = C.purple) {
    const dx = bx - ax;
    const dy = by - ay;
    const dist = Math.hypot(dx, dy);
    if (dist < 10) return;
    const ux = dx / dist;
    const uy = dy / dist;
    const nx = -uy;
    const ny = ux;
    const coils = 12;
    const amp = 5.5;

    ctx.save();
    ctx.strokeStyle = color;
    ctx.lineWidth = 2.1;
    ctx.beginPath();
    ctx.moveTo(ax, ay);
    for (let k = 1; k < coils; k++) {
      const t = k / coils;
      const side = k % 2 === 0 ? 1 : -1;
      ctx.lineTo(ax + dx * t + nx * amp * side, ay + dy * t + ny * amp * side);
    }
    ctx.lineTo(bx, by);
    ctx.stroke();
    ctx.restore();
  }

  function drawMatrixHeatmap(ctx, box, corrSub, labels, titleText) {
    const n = corrSub.length;
    const m = { left: 32, right: 12, top: 34, bottom: 26 };
    const availW = box.w - m.left - m.right;
    const availH = box.h - m.top - m.bottom;
    const cell = Math.min(availW / n, availH / n);
    const size = cell * n;
    const left = box.x + m.left + (availW - size) / 2;
    const top = box.y + m.top + (availH - size) / 2;

    ctx.save();
    ctx.fillStyle = C.inkSoft;
    ctx.font = `700 11.5px ${FONT}`;
    ctx.textAlign = "center";
    ctx.textBaseline = "bottom";
    ctx.fillText(titleText, left + size / 2, top - 8);

    for (let r = 0; r < n; r++) {
      for (let c = 0; c < n; c++) {
        const val = Math.abs(corrSub[r][c]);
        const isPose = r < 3 && c < 3;
        const isMapDiag = r >= 3 && c >= 3 && Math.floor((r - 3) / 2) === Math.floor((c - 3) / 2);
        let fill = "#ffffff";
        if (val > 0.01) {
          if (isPose) {
            fill = `rgba(29, 78, 216, ${Math.min(0.88, 0.14 + val * 0.74)})`;
          } else if (isMapDiag) {
            fill = `rgba(4, 120, 87, ${Math.min(0.88, 0.16 + val * 0.72)})`;
          } else {
            fill = `rgba(109, 40, 217, ${Math.min(0.88, 0.14 + val * 0.78)})`;
          }
        }
        ctx.fillStyle = fill;
        ctx.fillRect(left + c * cell, top + r * cell, cell, cell);
        ctx.strokeStyle = "#dde5ef";
        ctx.lineWidth = 0.8;
        ctx.strokeRect(left + c * cell, top + r * cell, cell, cell);

        if (cell >= 28 && val >= 0.08) {
          ctx.fillStyle = val > 0.55 ? "#ffffff" : C.ink;
          ctx.font = `650 9.5px ${MONO}`;
          ctx.textAlign = "center";
          ctx.textBaseline = "middle";
          ctx.fillText(corrSub[r][c].toFixed(2), left + (c + 0.5) * cell, top + (r + 0.5) * cell);
        }
      }
    }

    // Highlight 3x3 Pose block vs 2k x 2k Landmark block divider
    if (n > 3) {
      ctx.strokeStyle = C.ink;
      ctx.lineWidth = 1.8;
      ctx.beginPath();
      ctx.moveTo(left + 3 * cell, top);
      ctx.lineTo(left + 3 * cell, top + size);
      ctx.moveTo(left, top + 3 * cell);
      ctx.lineTo(left + size, top + 3 * cell);
      ctx.stroke();
    }
    ctx.strokeStyle = "#94a3b8";
    ctx.lineWidth = 1.4;
    ctx.strokeRect(left, top, size, size);

    ctx.fillStyle = C.muted;
    ctx.font = `600 9.5px ${MONO}`;
    labels.forEach((lb, idx) => {
      ctx.textAlign = "right";
      ctx.textBaseline = "middle";
      ctx.fillText(lb, left - 5, top + (idx + 0.5) * cell);
    });

    // Bottom block legend
    ctx.font = `650 10px ${FONT}`;
    ctx.textAlign = "center";
    ctx.textBaseline = "top";
    ctx.fillStyle = C.inkSoft;
    ctx.fillText("蓝: 位姿块 Σ_xx · 绿: 路标块 Σ_mm · 紫: 互协方差 Σ_xm", left + size / 2, top + size + 7);
    ctx.restore();
  }

  /* ---------- Chapter Renderers ---------- */

  function drawOverview(ctx, region) {
    const ch1 = DATA.chapter1_deadlock;
    const view = createWorldView(
      region,
      { xMin: -13.5, xMax: 19.5, yMin: -4.2, yMax: 24.5 },
      { left: 36, right: 16, top: 12, bottom: 24 }
    );
    drawWorldGrid(ctx, view, 5, 5, 20.5);

    drawPolylineWorld(ctx, view, ch1.dr_trace, { color: C.drLine, width: 2.0 });
    drawPolylineWorld(ctx, view, ch1.true_trace, { color: C.trueLine, width: 2.2, dash: [6, 4] });
    drawPolylineWorld(ctx, view, ch1.slam_trace, { color: C.slam, width: 3.0, halo: true });

    const endRob = ch1.slam_trace[ch1.slam_trace.length - 1];
    const pRob = view.toPt(endRob);

    // Subtle spring correlation rays to all 4 mapped landmarks
    ctx.save();
    ctx.strokeStyle = "rgba(109, 40, 217, 0.28)";
    ctx.setLineDash([4, 4]);
    ctx.lineWidth = 1.4;
    ch1.slam_final_landmarks.forEach((lm) => {
      const pL = view.toPt(lm);
      ctx.beginPath();
      ctx.moveTo(pRob.x, pRob.y);
      ctx.lineTo(pL.x, pL.y);
      ctx.stroke();
    });
    ctx.restore();

    DATA.true_landmarks.forEach((rf) => {
      drawTrueRfid(ctx, view, rf.x, rf.y, `RF#${rf.id}`, true);
    });
    ch1.slam_final_landmarks.forEach(([lx, ly]) => {
      drawEstLandmarkCross(ctx, view, lx, ly, C.lmEst, 6.2);
    });
    drawRobotMarker(ctx, view, endRob, -73.0, C.slam, 5.8);
  }

  function drawChapter1(ctx, region, state) {
    ch3HitTargets = [];
    const ch1 = DATA.chapter1_deadlock;
    const view = createWorldView(region, { xMin: -15.5, xMax: 20.5, yMin: -5.0, yMax: 25.5 });
    drawWorldGrid(ctx, view, 5, 5, 20.5);

    if (state.showNaive) {
      drawPolylineWorld(ctx, view, ch1.dr_trace, { color: C.drLine, width: 2.3 });
      ctx.save();
      ctx.beginPath();
      ctx.rect(view.left, view.top, view.width, view.height);
      ctx.clip();
      ctx.fillStyle = "rgba(194, 65, 12, 0.42)";
      ch1.naive_lm_cloud.forEach(([nx, ny]) => {
        const p = view.toPt([nx, ny]);
        ctx.beginPath();
        ctx.arc(p.x, p.y, 3.0, 0, Math.PI * 2);
        ctx.fill();
      });
      ctx.restore();
    }

    drawPolylineWorld(ctx, view, ch1.true_trace, { color: C.trueLine, width: 2.3, dash: [6, 4] });

    if (state.showSlam) {
      drawPolylineWorld(ctx, view, ch1.slam_trace, { color: C.slam, width: 3.1, halo: true });
    }

    DATA.true_landmarks.forEach((rf) => {
      drawTrueRfid(ctx, view, rf.x, rf.y, `未知真路标 #${rf.id}`, true);
    });

    if (state.showSlam) {
      ch1.slam_final_landmarks.forEach(([lx, ly]) => {
        drawEstLandmarkCross(ctx, view, lx, ly, C.lmEst, 6.8);
      });
    }

    drawPill(
      ctx,
      view.left + view.width / 2,
      view.top + 18,
      `50s 无先验建图对比：纯航迹推算 RMSE = ${ch1.dr_rmse.toFixed(2)}m (路标散成橙色重影) → EKF-SLAM = ${ch1.slam_rmse.toFixed(2)}m`,
      { color: C.ink, bg: "rgba(255,255,255,0.96)" }
    );
  }

  function drawChapter2(ctx, region, state) {
    ch3HitTargets = [];
    const ch2 = DATA.chapter2_augmentation;
    const snap = ch2.snapshots[state.snapKey] || ch2.snapshots.step_116;

    const leftW = Math.round(region.w * 0.55);
    const view = createWorldView(
      { x: region.x, y: region.y + 24, w: leftW, h: region.h - 28 },
      { xMin: -8.5, xMax: 18.5, yMin: -4.5, yMax: 24.5 },
      { left: 38, right: 12, top: 14, bottom: 24 }
    );
    drawWorldGrid(ctx, view, 5, 5, 20.5);

    // 20m MAX_RANGE sensor horizon circle
    const pRob = view.toPt(snap.est_xy);
    ctx.save();
    ctx.beginPath();
    ctx.rect(view.left, view.top, view.width, view.height);
    ctx.clip();
    ctx.beginPath();
    ctx.setLineDash([6, 4]);
    ctx.strokeStyle = "rgba(15, 118, 110, 0.45)";
    ctx.fillStyle = "rgba(15, 118, 110, 0.04)";
    ctx.lineWidth = 1.6;
    ctx.arc(pRob.x, pRob.y, DATA.params.max_range * view.scale, 0, Math.PI * 2);
    ctx.fill();
    ctx.stroke();
    ctx.setLineDash([]);

    // Range-bearing rays to discovered landmarks
    snap.landmarks.forEach((lm) => {
      const pL = view.toPt(lm.xy);
      ctx.strokeStyle = "rgba(4, 120, 87, 0.45)";
      ctx.lineWidth = 1.6;
      ctx.beginPath();
      ctx.moveTo(pRob.x, pRob.y);
      ctx.lineTo(pL.x, pL.y);
      ctx.stroke();
    });
    ctx.restore();

    DATA.true_landmarks.forEach((rf, idx) => {
      const discovered = idx < snap.n_lm;
      drawTrueRfid(
        ctx,
        view,
        rf.x,
        rf.y,
        discovered ? `已入库 LM#${idx}` : `未进量程 ?`,
        discovered
      );
    });

    snap.landmarks.forEach((lm) => {
      drawCovEllipse(ctx, view, lm.xy, lm.ell, {
        stroke: C.lmEst,
        fill: "rgba(4, 120, 87, 0.14)",
        width: 1.8,
      });
      drawEstLandmarkCross(ctx, view, lm.xy[0], lm.xy[1], C.lmEst, 5.8);
    });
    drawRobotMarker(ctx, view, snap.est_xy, snap.est_yaw_deg, C.slam, 6.2);

    // Right 45%: Dynamic PEst matrix heatmap sliced to snap.state_dim!
    const dim = snap.state_dim;
    const allLabels = ["x", "y", "θ", "m0x", "m0y", "m1x", "m1y", "m2x", "m2y", "m3x", "m3y"];
    const subCorr = ch2.corr_11x11.slice(0, dim).map((row) => row.slice(0, dim));
    drawMatrixHeatmap(
      ctx,
      { x: region.x + leftW + 4, y: region.y + 30, w: region.w - leftW - 12, h: region.h - 40 },
      subCorr,
      allLabels.slice(0, dim),
      `联合协方差 PEst (${dim}×${dim} = ${dim * dim} 项)`
    );

    drawPill(
      ctx,
      region.x + region.w / 2,
      region.y + 16,
      `t = ${snap.t.toFixed(1)}s（第 ${snap.step} 拍）：已登记 nLM = ${snap.n_lm} 颗路标 → 状态向量动态扩至 ${dim}×1`,
      { color: C.ink, bg: "rgba(255,255,255,0.96)" }
    );
  }

  function ch3SeededRandom(seed) {
    let a = seed >>> 0;
    return function random() {
      a = (a + 0x6d2b79f5) | 0;
      let t = Math.imul(a ^ (a >>> 15), 1 | a);
      t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
      return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
    };
  }

  function ch3GaussianPair(random) {
    const u = Math.max(random(), 1e-9);
    const v = random();
    const r = Math.sqrt(-2 * Math.log(u));
    return [r * Math.cos(2 * Math.PI * v), r * Math.sin(2 * Math.PI * v)];
  }

  function drawCh3CandidateCloud(ctx, view, cand, color, seed) {
    const random = ch3SeededRandom(seed);
    const angle = cand.ell.angle_rad;
    const cos = Math.cos(angle);
    const sin = Math.sin(angle);
    const sigmaMajor = cand.ell.a / 2.2;
    const sigmaMinor = cand.ell.b / 2.2;

    ctx.save();
    ctx.beginPath();
    ctx.rect(view.left, view.top, view.width, view.height);
    ctx.clip();
    ctx.fillStyle = color;
    ctx.globalAlpha = 0.24;
    for (let i = 0; i < 110; i += 1) {
      const [u, v] = ch3GaussianPair(random);
      const major = u * sigmaMajor;
      const minor = v * sigmaMinor;
      const x = cand.xy[0] + major * cos - minor * sin;
      const y = cand.xy[1] + major * sin + minor * cos;
      const p = view.toPt([x, y]);
      ctx.beginPath();
      ctx.arc(p.x, p.y, 1.7, 0, Math.PI * 2);
      ctx.fill();
    }
    ctx.restore();
  }

  function drawCh3EuclidCircle(ctx, view, cand, color) {
    const c = view.toPt(cand.xy);
    const radius = cand.euclid_dist * view.scale;
    ctx.save();
    ctx.beginPath();
    ctx.rect(view.left, view.top, view.width, view.height);
    ctx.clip();
    ctx.setLineDash([5, 4]);
    ctx.globalAlpha = 0.58;
    ctx.strokeStyle = color;
    ctx.lineWidth = 1.6;
    ctx.beginPath();
    ctx.arc(c.x, c.y, radius, 0, Math.PI * 2);
    ctx.stroke();
    ctx.restore();
  }

  function drawChapter3(ctx, region, state) {
    const ch3 = DATA.chapter3_association;
    const revealed = state.pickedId !== null;
    const view = createWorldView(region, { xMin: 5.2, xMax: 15.2, yMin: 2.0, yMax: 8.7 });
    drawWorldGrid(ctx, view, 2, 2, 8.0);

    const pRob = view.toPt(ch3.robot_xy);
    const pZ = view.toPt(ch3.z_proj_xy);

    // Observation ray from robot to incoming z_proj
    drawArrowScreen(ctx, pRob.x, pRob.y, pZ.x, pZ.y, C.slam, 2.3, [5, 4]);
    drawRobotMarker(ctx, view, ch3.robot_xy, ch3.robot_yaw_deg, C.ink, 6.5);
    drawPill(ctx, pRob.x + 28, pRob.y + 24, "机器人当前估计位姿", { color: C.inkSoft });

    if (state.showCloud !== false || state.showEuclid !== false) {
      ch3.candidates.forEach((cand, idx) => {
        const color = cand.id === ch3.correct_id ? C.teal : C.amber;
        if (state.showCloud !== false) {
          drawCh3CandidateCloud(ctx, view, cand, color, 13 + idx * 17);
        }
        if (state.showEuclid !== false) {
          drawCh3EuclidCircle(ctx, view, cand, color);
        }
      });
    }

    ch3HitTargets = [];
    const candStyles = [
      { pillDx: -42, pillDy: 32 },  // LM_A below-left
      { pillDx: 32, pillDy: -34 },  // LM_B above-right
    ];

    ch3.candidates.forEach((cand, idx) => {
      const cp = view.toPt(cand.xy);
      const isCorrect = cand.id === ch3.correct_id;
      const isPicked = state.pickedId === cand.id;

      drawCovEllipse(ctx, view, cand.xy, cand.ell, {
        stroke: isCorrect ? C.teal : C.amber,
        fill: isCorrect ? "rgba(15, 118, 110, 0.13)" : "rgba(217, 119, 6, 0.10)",
        width: 2.3,
        dash: isCorrect ? [] : [5, 3],
      });

      // Dashed ruler line to z_proj
      ctx.save();
      ctx.strokeStyle = isCorrect && revealed ? C.teal : "#94a3b8";
      ctx.setLineDash([3, 3]);
      ctx.lineWidth = 1.5;
      ctx.beginPath();
      ctx.moveTo(cp.x, cp.y);
      ctx.lineTo(pZ.x, pZ.y);
      ctx.stroke();
      ctx.restore();

      drawEstLandmarkCross(ctx, view, cand.xy[0], cand.xy[1], isCorrect ? C.teal : C.amber, 6.8);
      ch3HitTargets.push({ id: cand.id, x: cp.x, y: cp.y, r: 30 });

      const st = candStyles[idx];
      const lbl = `${cand.label.split("（")[0]}: 欧氏 ${cand.euclid_dist.toFixed(2)}m | 马氏 d_M²=${cand.mahal_sq.toFixed(2)}`;
      drawPill(ctx, cp.x + st.pillDx, cp.y + st.pillDy, lbl, {
        color: revealed && isCorrect ? C.teal : isPicked && !isCorrect ? C.slam : C.ink,
        bg: revealed && isCorrect ? "#e6f5f2" : isPicked && !isCorrect ? "#fff1f0" : "rgba(255,255,255,0.96)",
        border: revealed && isCorrect ? "rgba(15,118,110,0.55)" : "rgba(148,163,184,0.55)",
      });
    });

    // Incoming observation star/dot
    ctx.save();
    ctx.beginPath();
    ctx.arc(pZ.x, pZ.y, 7.2, 0, Math.PI * 2);
    ctx.fillStyle = C.slam;
    ctx.fill();
    ctx.lineWidth = 2.2;
    ctx.strokeStyle = "#fff";
    ctx.stroke();
    ctx.restore();
    drawPill(ctx, pZ.x - 84, pZ.y - 24, "观测反投影点 z", {
      color: C.slam,
      bg: "#fff1f0",
      border: "rgba(180,35,24,0.45)",
    });

    // Third clickable target on canvas: "New LM (M_DIST_TH = 2.0)" button in lower-right!
    const newBtnX = view.left + view.width - 145;
    const newBtnY = view.top + view.height - 32;
    ch3HitTargets.push({ id: "new_lm", x: newBtnX, y: newBtnY, r: 42 });
    drawPill(
      ctx,
      newBtnX,
      newBtnY,
      revealed
        ? `新建地标守门员 M_DIST_TH = ${ch3.m_dist_th.toFixed(1)}`
        : "➕ 点击此处：判定为全新地标 New LM",
      {
        color: state.pickedId === "new_lm" ? C.slam : C.purple,
        bg: state.pickedId === "new_lm" ? "#fff1f0" : "#f5f3ff",
        border: "rgba(109,40,217,0.45)",
      }
    );

    drawPill(
      ctx,
      view.left + view.width / 2,
      view.top + 18,
      revealed
        ? "马氏距离以置信椭圆为尺：LM_B 虽欧氏更远 (1.16m)，但落在倾斜长轴内 d_M² = 0.77 < 2.0 胜出！"
        : "点击画布核对：这一拍的马氏读数，会把观测 z 关联给欧氏更近的小圆 LM_A，还是倾斜大椭圆 LM_B？",
      { color: C.ink, bg: "rgba(255,255,255,0.96)" }
    );
  }

  function drawChapter4(ctx, region, state) {
    ch3HitTargets = [];
    const ch4 = DATA.chapter4_spring;
    const leftW = Math.round(region.w * 0.56);

    const view = createWorldView(
      { x: region.x, y: region.y + 24, w: leftW, h: region.h - 28 },
      { xMin: 1.8, xMax: 14.5, yMin: -2.4, yMax: 8.8 },
      { left: 38, right: 12, top: 14, bottom: 24 }
    );
    drawWorldGrid(ctx, view, 2, 2, 8.0);

    // True reference markers
    drawTrueRfid(ctx, view, ch4.true_lm0[0], ch4.true_lm0[1], "LM#0 真值", true, { dx: 36, dy: 4 });
    drawTrueRfid(ctx, view, ch4.true_lm1[0], ch4.true_lm1[1], "LM#1 真值", true, { dx: -36, dy: 14 });
    drawRobotMarker(ctx, view, ch4.true_rob, 15.0, C.trueLine, 5.0);

    const bef = ch4.before;
    const pRobBef = view.toPt(bef.rob_xy);
    const pLm1Bef = view.toPt(bef.lm1_xy);

    if (state.stage === "before") {
      drawSpringWave(ctx, pRobBef.x, pRobBef.y, pLm1Bef.x, pLm1Bef.y, C.purple);
      drawCovEllipse(ctx, view, bef.rob_xy, bef.rob_ell, {
        stroke: C.rfid,
        fill: "rgba(217, 119, 6, 0.10)",
        dash: [5, 3],
      });
      drawCovEllipse(ctx, view, bef.lm1_xy, bef.lm1_ell, {
        stroke: C.purple,
        fill: "rgba(109, 40, 217, 0.10)",
        dash: [5, 3],
      });
      drawRobotMarker(ctx, view, bef.rob_xy, 17.0, C.slam, 6.2);
      drawEstLandmarkCross(ctx, view, bef.lm1_xy[0], bef.lm1_xy[1], C.purple, 6.5);
      drawPill(ctx, pLm1Bef.x - 16, pLm1Bef.y - 26, `漂移态 LM#1 (误差 ${bef.lm1_err.toFixed(2)}m)`, {
        color: C.purple,
        bg: "#f5f3ff",
      });
    } else if (state.stage === "coupled") {
      const aft = ch4.after_coupled;
      const pRobAft = view.toPt(aft.rob_xy);
      const pLm0 = view.toPt(aft.lm0_xy);
      const pLm1Aft = view.toPt(aft.lm1_xy);

      // Faint prior ghosts
      drawCovEllipse(ctx, view, bef.lm1_xy, bef.lm1_ell, {
        stroke: "rgba(148, 163, 184, 0.45)",
        dash: [4, 4],
      });

      // Active green measurement ONLY to LM#0!
      drawArrowScreen(ctx, pRobAft.x, pRobAft.y, pLm0.x, pLm0.y, C.lmEst, 2.5);
      drawPill(ctx, (pRobAft.x + pLm0.x) / 2 - 58, (pRobAft.y + pLm0.y) / 2 + 12, "本拍仅观测 LM#0!", {
        color: C.lmEst,
        bg: "#eaf8f1",
      });

      // Spring wave + remote jump arrow on LM#1!
      drawSpringWave(ctx, pRobAft.x, pRobAft.y, pLm1Aft.x, pLm1Aft.y, C.purple);
      drawArrowScreen(ctx, pLm1Bef.x, pLm1Bef.y, pLm1Aft.x, pLm1Aft.y, C.teal, 2.8);

      drawCovEllipse(ctx, view, aft.rob_xy, aft.rob_ell, {
        stroke: C.teal,
        fill: "rgba(15, 118, 110, 0.14)",
      });
      drawCovEllipse(ctx, view, aft.lm1_xy, aft.lm1_ell, {
        stroke: C.teal,
        fill: "rgba(15, 118, 110, 0.14)",
      });
      drawRobotMarker(ctx, view, aft.rob_xy, 16.0, C.slam, 6.4);
      drawEstLandmarkCross(ctx, view, aft.lm1_xy[0], aft.lm1_xy[1], C.lmEst, 6.8);

      drawPill(
        ctx,
        pLm1Aft.x - 22,
        pLm1Aft.y - 28,
        `隔空拉回！未见 LM#1 误差 ${bef.lm1_err.toFixed(2)}→${aft.lm1_err.toFixed(2)}m`,
        { color: C.teal, bg: "#e6f5f2", border: "rgba(15,118,110,0.5)" }
      );
    } else {
      // Decoupled (broken spring)
      const dec = ch4.after_decoupled;
      const pRobDec = view.toPt(dec.rob_xy);
      const pLm0 = view.toPt(bef.lm0_xy);
      drawArrowScreen(ctx, pRobDec.x, pRobDec.y, pLm0.x, pLm0.y, C.lmEst, 2.4);

      ctx.save();
      ctx.strokeStyle = "#cbd5e1";
      ctx.setLineDash([4, 5]);
      ctx.lineWidth = 1.6;
      ctx.beginPath();
      ctx.moveTo(pRobDec.x, pRobDec.y);
      ctx.lineTo(pLm1Bef.x, pLm1Bef.y);
      ctx.stroke();
      ctx.restore();

      drawRobotMarker(ctx, view, dec.rob_xy, 16.0, C.slam, 6.4);
      drawEstLandmarkCross(ctx, view, dec.lm1_xy[0], dec.lm1_xy[1], C.slam, 6.8);
      drawPill(ctx, pLm1Bef.x - 22, pLm1Bef.y - 26, `弹簧剪断：LM#1 原地不动 (误差仍 ${dec.lm1_err.toFixed(2)}m)`, {
        color: C.slam,
        bg: "#fff1f0",
      });
    }

    // Right 44%: 7x7 Correlation Matrix (zeroing off-diagonals if stage === "decoupled")
    const matToShow =
      state.stage === "decoupled"
        ? ch4.corr_matrix.map((row, r) =>
            row.map((v, c) => {
              const bR = r < 3 ? 0 : r < 5 ? 1 : 2;
              const bC = c < 3 ? 0 : c < 5 ? 1 : 2;
              return bR === bC ? v : 0.0;
            })
          )
        : ch4.corr_matrix;

    drawMatrixHeatmap(
      ctx,
      { x: region.x + leftW + 4, y: region.y + 30, w: region.w - leftW - 12, h: region.h - 40 },
      matToShow,
      ch4.state_labels,
      state.stage === "decoupled"
        ? "抹零非对角块（切断互协方差联系）"
        : "7×7 相关系数矩阵（紫块 ρ≈+0.93 强耦合）"
    );

    drawPill(
      ctx,
      region.x + region.w / 2,
      region.y + 16,
      "互协方差弹簧网：非对角块 Σ_xm 记住了“当初车偏多少，新路标也跟着偏了多少”",
      { color: C.ink, bg: "rgba(255,255,255,0.96)" }
    );
  }

  function drawChapter5(ctx, region, state) {
    ch3HitTargets = [];
    const ch5 = DATA.chapter5_loop_closure;
    const kf = ch5.keyframes[state.kfIndex] || ch5.keyframes[5];
    const topH = Math.round(region.h * 0.60);

    const worldView = createWorldView(
      { x: region.x, y: region.y, w: region.w, h: topH },
      { xMin: -14.0, xMax: 19.5, yMin: -4.2, yMax: 25.5 },
      { left: 46, right: 20, top: 14, bottom: 20 }
    );
    drawWorldGrid(ctx, worldView, 5, 5, 20.5);

    drawPolylineWorld(ctx, worldView, ch5.true_trace, { color: C.trueLine, width: 2.1, dash: [6, 4] });
    const traceSliceLen = Math.max(2, Math.floor(kf.step / 2) + 1);
    drawPolylineWorld(ctx, worldView, ch5.est_trace.slice(0, traceSliceLen), {
      color: C.slam,
      width: 2.9,
      halo: true,
    });

    // 14m sensor circle & visible landmark rays
    const pRob = worldView.toPt(kf.est_xy);
    ctx.save();
    ctx.beginPath();
    ctx.rect(worldView.left, worldView.top, worldView.width, worldView.height);
    ctx.clip();

    ctx.beginPath();
    ctx.setLineDash([5, 4]);
    ctx.strokeStyle = "rgba(15, 118, 110, 0.38)";
    ctx.lineWidth = 1.4;
    ctx.arc(pRob.x, pRob.y, ch5.max_range * worldView.scale, 0, Math.PI * 2);
    ctx.stroke();
    ctx.setLineDash([]);

    kf.visible_rfids.forEach((rfId) => {
      const rf = DATA.true_landmarks[rfId];
      const pL = worldView.toPt([rf.x, rf.y]);
      ctx.strokeStyle = C.lmEst;
      ctx.lineWidth = 2.3;
      ctx.beginPath();
      ctx.moveTo(pRob.x, pRob.y);
      ctx.lineTo(pL.x, pL.y);
      ctx.stroke();
    });
    ctx.restore();

    // Robot uncertainty ellipse (swollen orange before closure, tight teal at closure!)
    const isBlindPeak = kf.step === 590;
    const isClosureSnap = kf.step === 591;
    drawCovEllipse(ctx, worldView, kf.est_xy, kf.rob_ell, {
      stroke: isBlindPeak ? C.rfid : C.teal,
      fill: isBlindPeak ? "rgba(217, 119, 6, 0.14)" : "rgba(15, 118, 110, 0.16)",
      width: 2.5,
    });

    DATA.true_landmarks.forEach((rf) => drawTrueRfid(ctx, worldView, rf.x, rf.y, `LM#${rf.id}`, true));
    kf.landmarks.forEach((lm) => drawEstLandmarkCross(ctx, worldView, lm.xy[0], lm.xy[1], C.lmEst, 6.0));
    drawRobotMarker(ctx, worldView, kf.est_xy, kf.est_yaw_deg, C.slam, 6.2);

    const statusBanner = isBlindPeak
      ? `t = 59.0s [回环前夕盲区末端] · 连续无路标巡航，位置不确定度膨胀至峰值 σ = ${kf.pos_std.toFixed(2)} m！`
      : isClosureSnap
        ? `t = 59.1s [回环闭合瞬间！] · 重逢起点老锚点 LM#0，仅 0.1s 不确定度断崖坍缩至 ${kf.pos_std.toFixed(2)} m！`
        : `t = ${kf.t.toFixed(1)}s（第 ${kf.step} 拍）· 当前视野路标 [${kf.visible_rfids.map((i) => `#${i}`).join(", ") || "无"}] · σ = ${kf.pos_std.toFixed(2)} m`;

    drawPill(ctx, worldView.left + worldView.width / 2, worldView.top + 16, statusBanner, {
      color: isClosureSnap ? C.teal : isBlindPeak ? "#92400e" : C.ink,
      bg: isClosureSnap ? "#e6f5f2" : isBlindPeak ? "#fffbeb" : "rgba(255,255,255,0.96)",
    });

    // Bottom pane: Robot Position Uncertainty sigma_pos(t) [0, 63s]
    const botBox = {
      x: region.x + 48,
      y: region.y + topH + 26,
      w: region.w - 68,
      h: region.h - topH - 48,
    };
    const yMax = 7.5;
    const toX = (t) => botBox.x + (t / ch5.sim_time) * botBox.w;
    const toY = (s) => botBox.y + ((yMax - s) / yMax) * botBox.h;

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
    ctx.fillText("机器人位置不确定度曲线 σ_pos(t) = √(P_xx + P_yy) [m]（盲区爬坡膨胀 → 59.1s 回环断崖坍缩）", botBox.x + 2, botBox.y - 6);

    ctx.fillStyle = C.muted;
    ctx.font = `500 9.8px ${MONO}`;
    ctx.textAlign = "right";
    ctx.textBaseline = "middle";
    [7.0, 3.5, 0.0].forEach((sv) => ctx.fillText(`${sv.toFixed(1)}m`, botBox.x - 6, toY(sv)));
    ctx.textAlign = "center";
    ctx.textBaseline = "top";
    [0, 15, 30, 45, 59.1, 63].forEach((tv) => ctx.fillText(`${tv}s`, toX(tv), botBox.y + botBox.h + 4));

    ctx.beginPath();
    ctx.rect(botBox.x, botBox.y, botBox.w, botBox.h);
    ctx.clip();

    ctx.beginPath();
    ch5.std_series.forEach(([tVal, sVal], i) => {
      if (i === 0) ctx.moveTo(toX(tVal), toY(sVal));
      else ctx.lineTo(toX(tVal), toY(sVal));
    });
    ctx.strokeStyle = C.teal;
    ctx.lineWidth = 2.2;
    ctx.stroke();

    const cx = toX(kf.t);
    const cy = toY(kf.pos_std);
    ctx.strokeStyle = C.slam;
    ctx.lineWidth = 1.6;
    ctx.beginPath();
    ctx.moveTo(cx, botBox.y);
    ctx.lineTo(cx, botBox.y + botBox.h);
    ctx.stroke();

    ctx.beginPath();
    ctx.arc(cx, cy, 5.2, 0, Math.PI * 2);
    ctx.fillStyle = C.slam;
    ctx.fill();
    ctx.lineWidth = 1.8;
    ctx.strokeStyle = "#fff";
    ctx.stroke();
    ctx.restore();
  }

  function drawChapter6(ctx, region, state) {
    ch3HitTargets = [];
    const list = DATA.chapter6_experiments.by_mdist;
    const revealed = state.prediction !== null;
    const curRun = revealed
      ? list.find((r) => r.key === state.focusKey) || list[2]
      : list[1];

    const topH = Math.round(region.h * 0.60);
    const worldView = createWorldView(
      { x: region.x, y: region.y, w: region.w, h: topH },
      { xMin: -15.5, xMax: 21.5, yMin: -5.5, yMax: 25.5 },
      { left: 46, right: 20, top: 14, bottom: 20 }
    );
    drawWorldGrid(ctx, worldView, 5, 5, 20.5);

    drawPolylineWorld(ctx, worldView, DATA.chapter1_deadlock.true_trace, {
      color: C.trueLine,
      width: 2.2,
      dash: [6, 4],
    });
    drawPolylineWorld(ctx, worldView, curRun.est_trace, {
      color: C.slam,
      width: 3.0,
      halo: true,
    });

    DATA.true_landmarks.forEach((rf) => drawTrueRfid(ctx, worldView, rf.x, rf.y, `RF#${rf.id}`, true));
    curRun.final_landmarks.forEach(([lx, ly]) => {
      drawEstLandmarkCross(ctx, worldView, lx, ly, C.lmEst, 5.6);
    });

    drawPill(
      ctx,
      worldView.left + worldView.width / 2,
      worldView.top + 16,
      `${curRun.label}：建出路标 ${curRun.n_lm} 颗（矩阵 ${curRun.state_dim}×${curRun.state_dim}）· 轨迹 RMSE = ${curRun.rmse.toFixed(3)} m`,
      { color: C.ink, bg: "rgba(255,255,255,0.96)" }
    );

    // Bottom pane: Position Error Curve
    const botBox = {
      x: region.x + 48,
      y: region.y + topH + 26,
      w: region.w - 68,
      h: region.h - topH - 48,
    };
    const isHuge = revealed && curRun.key === "th_2500";
    const yMax = isHuge ? 12.5 : 1.0;
    const yTicks = isHuge ? [12.0, 6.0, 0.0] : [0.8, 0.4, 0.0];
    const toX = (t) => botBox.x + (t / 50.0) * botBox.w;
    const toY = (e) => botBox.y + ((yMax - Math.min(yMax, e)) / yMax) * botBox.h;
    const colors = ["#d97706", "#047857", "#b42318"];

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
    yTicks.forEach((ev) => ctx.fillText(`${ev.toFixed(1)}m`, botBox.x - 6, toY(ev)));
    ctx.textAlign = "center";
    ctx.textBaseline = "top";
    [0, 10, 20, 30, 40, 50].forEach((tv) => ctx.fillText(`${tv}s`, toX(tv), botBox.y + botBox.h + 4));

    ctx.beginPath();
    ctx.rect(botBox.x, botBox.y, botBox.w, botBox.h);
    ctx.clip();

    list.forEach((run, idx) => {
      if (!revealed && !run.is_default) return;
      if (!isHuge && run.key === "th_2500") return;
      const focused = curRun.key === run.key;
      ctx.beginPath();
      run.err_series.forEach(([tVal, eVal], i) => {
        if (i === 0) ctx.moveTo(toX(tVal), toY(eVal));
        else ctx.lineTo(toX(tVal), toY(eVal));
      });
      ctx.strokeStyle = colors[idx];
      ctx.globalAlpha = focused ? 1.0 : 0.45;
      ctx.lineWidth = focused ? 2.5 : 1.4;
      ctx.stroke();
    });
    ctx.restore();
  }

  function hitTestChapter3(clientX, clientY, canvas) {
    const rect = canvas.getBoundingClientRect();
    const x = clientX - rect.left;
    const y = clientY - rect.top;
    let best = null;
    let bestDist = Infinity;
    for (const item of ch3HitTargets) {
      const d = Math.hypot(x - item.x, y - item.y);
      if (d <= item.r && d < bestDist) {
        best = item.id;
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

  window.EKFSlamDraw = {
    C,
    prepareCanvas,
    drawOverview,
    drawChapter1,
    drawChapter2,
    drawChapter3,
    drawChapter4,
    drawChapter5,
    drawChapter6,
    hitTestChapter3,
  };
})();
