/* Multimodal range rings, nonlinear particle clouds, likelihood hit-testing,
 * low-variance systematic resampling comb, and N_eff / error timelines
 * for the Particle Filter Localization wireframe.
 */
(() => {
  "use strict";

  const DATA = window.PF_WIREFRAME;
  const FONT = '"Noto Sans SC", "PingFang SC", "Microsoft YaHei", "WenQuanYi Micro Hei", system-ui, sans-serif';
  const MONO = "ui-monospace, SFMono-Regular, Menlo, Consolas, monospace";

  const C = {
    ink: "#14213d",
    inkSoft: "#475569",
    muted: "#8792a2",
    grid: "#e6edf5",
    trueLine: "#1d4ed8",
    drLine: "#475569",
    range: "#16a34a",
    beacon: "#d97706",
    pf: "#b42318",
    teal: "#0f766e",
    amber: "#d97706",
    purple: "#6d28d9",
  };

  // Interactive hit targets populated whenever Chapter 3 draws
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
    bounds = { xMin: -6.2, xMax: 16.5, yMin: -1.8, yMax: 21.8 },
    margins = {}
  ) {
    const m = Object.assign({ left: 42, right: 20, top: 16, bottom: 26 }, margins);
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
    ctx.strokeStyle = options.color || C.pf;
    ctx.globalAlpha = options.alpha ?? 1.0;
    ctx.lineWidth = options.width || 2.8;
    ctx.stroke();
    ctx.restore();
  }

  function drawCovEllipse(ctx, view, centerPt, ell, options = {}) {
    if (!ell) return;
    const c = view.toPt(centerPt);
    const mul = options.scaleMul || 1.0;
    const rx = Math.max(2, ell.a * mul * view.scale);
    const ry = Math.max(2, ell.b * mul * view.scale);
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
    ctx.strokeStyle = options.stroke || C.teal;
    ctx.stroke();
    ctx.restore();
  }

  function drawBeacon(ctx, view, bx, by, label, active = true, labelOffset = { dx: 0, dy: -16 }) {
    const p = view.toPt([bx, by]);
    if (
      p.x < view.left - 12 ||
      p.x > view.left + view.width + 12 ||
      p.y < view.top - 12 ||
      p.y > view.top + view.height + 12
    ) {
      return;
    }

    ctx.save();
    const s = active ? 7.5 : 5.5;
    ctx.translate(p.x, p.y);
    ctx.rotate(Math.PI / 4);
    ctx.fillStyle = active ? C.beacon : "#cbd5e1";
    ctx.fillRect(-s, -s, s * 2, s * 2);
    ctx.lineWidth = 2;
    ctx.strokeStyle = "#fff";
    ctx.strokeRect(-s, -s, s * 2, s * 2);
    ctx.restore();

    if (label) {
      ctx.save();
      ctx.font = `700 10.5px ${MONO}`;
      ctx.fillStyle = active ? "#92400e" : C.muted;
      ctx.textAlign = "center";
      ctx.textBaseline = "middle";
      ctx.fillText(label, p.x + labelOffset.dx, p.y + labelOffset.dy);
      ctx.restore();
    }
  }

  function drawRobotMarker(ctx, view, pt, yawDeg, color = C.teal, radius = 6.5) {
    const p = view.toPt(pt);
    ctx.save();
    ctx.beginPath();
    ctx.rect(view.left, view.top, view.width, view.height);
    ctx.clip();

    if (yawDeg !== null && yawDeg !== undefined) {
      const yawRad = (yawDeg * Math.PI) / 180;
      const tip = view.toPt([
        pt[0] + (radius * 2.5 * Math.cos(yawRad)) / view.scale,
        pt[1] + (radius * 2.5 * Math.sin(yawRad)) / view.scale,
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

  function drawCrossMarker(ctx, view, pt, color = C.amber, size = 7) {
    const p = view.toPt(pt);
    ctx.save();
    ctx.beginPath();
    ctx.rect(view.left, view.top, view.width, view.height);
    ctx.clip();
    ctx.strokeStyle = color;
    ctx.lineWidth = 2.8;
    ctx.beginPath();
    ctx.moveTo(p.x - size, p.y - size);
    ctx.lineTo(p.x + size, p.y + size);
    ctx.moveTo(p.x - size, p.y + size);
    ctx.lineTo(p.x + size, p.y - size);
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

  /* ---------- Chapter Renderers ---------- */

  function drawOverview(ctx, region) {
    const tr = DATA.trajectories;
    const stepSample = DATA.chapter5_closed_loop.steps[139]; // t = 14.0 s
    const view = createWorldView(
      region,
      { xMin: -6.2, xMax: 16.5, yMin: -1.8, yMax: 21.8 },
      { left: 36, right: 16, top: 12, bottom: 24 }
    );
    drawWorldGrid(ctx, view, 5, 5, 20.5);

    // Range rays at sample step
    ctx.save();
    ctx.beginPath();
    ctx.rect(view.left, view.top, view.width, view.height);
    ctx.clip();
    ctx.strokeStyle = "rgba(22, 163, 74, 0.32)";
    ctx.setLineDash([4, 4]);
    ctx.lineWidth = 1.4;
    const pRob = view.toPt(stepSample.true_xy);
    stepSample.z.forEach(([, lx, ly]) => {
      const pL = view.toPt([lx, ly]);
      ctx.beginPath();
      ctx.moveTo(pRob.x, pRob.y);
      ctx.lineTo(pL.x, pL.y);
      ctx.stroke();
    });
    ctx.restore();

    drawPolylineWorld(ctx, view, tr.dr_trace, { color: C.drLine, width: 2.0 });
    drawPolylineWorld(ctx, view, tr.true_trace, { color: C.trueLine, width: 2.3, dash: [6, 4] });
    drawPolylineWorld(ctx, view, tr.pf_trace, { color: C.pf, width: 3.0, halo: true });

    // Particles around sample step
    ctx.save();
    ctx.beginPath();
    ctx.rect(view.left, view.top, view.width, view.height);
    ctx.clip();
    ctx.fillStyle = C.purple;
    ctx.globalAlpha = 0.65;
    stepSample.pred_particles.forEach(([px, py]) => {
      const sp = view.toPt([px, py]);
      ctx.beginPath();
      ctx.arc(sp.x, sp.y, 2.8, 0, Math.PI * 2);
      ctx.fill();
    });
    ctx.restore();

    DATA.landmarks.forEach((lm) => {
      drawBeacon(ctx, view, lm.x, lm.y, lm.id, true, { dx: 0, dy: -13 });
    });
    drawRobotMarker(ctx, view, stepSample.est_xy, stepSample.est_yaw_deg, C.teal, 5.8);
  }

  function drawChapter1(ctx, region, state) {
    const ch1 = DATA.chapter1_multimodal;
    const modeObj = ch1.modes[state.beaconMode] || ch1.modes.two;
    const activeSet = new Set(modeObj.active_beacons);

    const view = createWorldView(region, { xMin: -2.6, xMax: 19.6, yMin: -8.8, yMax: 17.8 });
    drawWorldGrid(ctx, view, 5, 5, 15.5);

    // Draw range rings for active beacons
    ctx.save();
    ctx.beginPath();
    ctx.rect(view.left, view.top, view.width, view.height);
    ctx.clip();
    ch1.beacons.forEach((b, idx) => {
      if (!activeSet.has(idx)) return;
      const bc = view.toPt([b.x, b.y]);
      const radPx = b.d * view.scale;

      ctx.beginPath();
      ctx.arc(bc.x, bc.y, radPx, 0, Math.PI * 2);
      ctx.strokeStyle = "rgba(22, 163, 74, 0.14)";
      ctx.lineWidth = Math.max(8, 0.7 * view.scale);
      ctx.stroke();

      ctx.beginPath();
      ctx.setLineDash([6, 4]);
      ctx.arc(bc.x, bc.y, radPx, 0, Math.PI * 2);
      ctx.strokeStyle = "rgba(22, 163, 74, 0.78)";
      ctx.lineWidth = 1.9;
      ctx.stroke();
      ctx.setLineDash([]);
    });

    // Particle cloud
    ctx.fillStyle = C.purple;
    ctx.globalAlpha = 0.68;
    modeObj.particles.forEach((pt) => {
      const p = view.toPt(pt);
      ctx.beginPath();
      ctx.arc(p.x, p.y, 3.6, 0, Math.PI * 2);
      ctx.fill();
    });
    ctx.restore();

    // Optional single-Gaussian EKF wrong approximation
    if (state.showWrongEkf) {
      const isConverged = state.beaconMode === "three";
      drawCovEllipse(ctx, view, modeObj.wrong_ekf_center, modeObj.wrong_ekf_ell, {
        stroke: isConverged ? C.teal : C.amber,
        fill: isConverged ? "rgba(15, 118, 110, 0.10)" : "rgba(217, 119, 6, 0.08)",
        width: 2.3,
        dash: [6, 4],
      });
      drawCrossMarker(ctx, view, modeObj.wrong_ekf_center, isConverged ? C.teal : C.amber, 7);
      const wc = view.toPt(modeObj.wrong_ekf_center);
      if (!isConverged) {
        drawPill(
          ctx,
          wc.x,
          wc.y + 30,
          `单椭圆均值 (${modeObj.wrong_ekf_center[0].toFixed(0)}, ${modeObj.wrong_ekf_center[1].toFixed(0)}) 落在空心处！`,
          { color: "#92400e", bg: "#fffbeb", border: "rgba(217,119,6,0.5)" }
        );
      }
    }

    // Beacons
    const offsets = [
      { dx: 42, dy: 0 },
      { dx: 42, dy: -4 },
      { dx: 52, dy: 2 },
    ];
    ch1.beacons.forEach((b, idx) => {
      const act = activeSet.has(idx);
      drawBeacon(
        ctx,
        view,
        b.x,
        b.y,
        act ? `${b.id} (d=${b.d.toFixed(2)}m)` : `${b.id} (未启用)`,
        act,
        offsets[idx]
      );
    });

    // True position marker
    drawRobotMarker(ctx, view, ch1.true_pos, null, C.trueLine, 6.8);
    const tp = view.toPt(ch1.true_pos);
    drawPill(ctx, tp.x - 54, tp.y - 28, "真实位置 (4.0, 5.0)", {
      color: C.trueLine,
      bg: "#eff6ff",
      border: "rgba(29,78,216,0.4)",
    });

    if (state.beaconMode === "two") {
      const mp = view.toPt(ch1.mirror_pos);
      drawPill(ctx, mp.x + 12, mp.y - 28, "对称镜像峰 (16.0, 5.0)", {
        color: C.purple,
        bg: "#f5f3ff",
        border: "rgba(109,40,217,0.4)",
      });
    }

    const bannerMap = {
      one: "1 颗测距信标 L0：可能位置围成半径 7.81m 的整圈，不是一团",
      two: "2 颗对称信标 L0+L1：两圆相交，形成左右两团候选",
      three: "3 颗信标 L0+L1+L2：第 3 道测距弧打破对称，分身群锁定 (4.0, 5.0)",
    };
    drawPill(ctx, view.left + view.width / 2, view.top + 18, bannerMap[state.beaconMode], {
      color: C.ink,
      bg: "rgba(255,255,255,0.95)",
    });
  }

  function drawChapter2(ctx, region, state) {
    const ch2 = DATA.chapter2_predict_step;
    const snap = ch2.snapshots[state.tickKey] || ch2.snapshots.tick_12;

    const view = createWorldView(region, { xMin: 2.3, xMax: 5.2, yMin: 0.8, yMax: 3.45 });
    drawWorldGrid(ctx, view, 1, 1, 3.1);

    // Initial tight particle cluster
    ctx.save();
    ctx.beginPath();
    ctx.rect(view.left, view.top, view.width, view.height);
    ctx.clip();

    ctx.fillStyle = "rgba(15, 118, 110, 0.35)";
    ch2.init_particles.forEach(([ix, iy]) => {
      const p = view.toPt([ix, iy]);
      ctx.beginPath();
      ctx.arc(p.x, p.y, 2.5, 0, Math.PI * 2);
      ctx.fill();
    });

    // Optional sample particle stochastic tracks
    if (state.showTracks) {
      ctx.strokeStyle = "rgba(109, 40, 217, 0.28)";
      ctx.lineWidth = 1.3;
      snap.sample_tracks.forEach((tr) => {
        ctx.beginPath();
        tr.forEach((pt, idx) => {
          const p = view.toPt(pt);
          if (idx === 0) ctx.moveTo(p.x, p.y);
          else ctx.lineTo(p.x, p.y);
        });
        ctx.stroke();
      });
    }

    // Propagated 100 particles with heading ticks
    snap.particles.forEach(([px, py, yawDeg]) => {
      const p = view.toPt([px, py]);
      const rad = (yawDeg * Math.PI) / 180;
      ctx.strokeStyle = "rgba(109, 40, 217, 0.55)";
      ctx.lineWidth = 1.3;
      ctx.beginPath();
      ctx.moveTo(p.x, p.y);
      ctx.lineTo(p.x + 6.5 * Math.cos(rad), p.y - 6.5 * Math.sin(rad));
      ctx.stroke();

      ctx.fillStyle = C.purple;
      ctx.globalAlpha = 0.72;
      ctx.beginPath();
      ctx.arc(p.x, p.y, 3.4, 0, Math.PI * 2);
      ctx.fill();
      ctx.globalAlpha = 1.0;
    });
    ctx.restore();

    // Nominal noiseless trace up to snap.ticks
    drawPolylineWorld(ctx, view, ch2.nom_trace.slice(0, snap.ticks + 1), {
      color: C.trueLine,
      width: 2.4,
      dash: [5, 4],
    });

    if (state.showEllipse) {
      drawCovEllipse(ctx, view, snap.mean_xy, snap.ell_1sigma, {
        scaleMul: 1.732, // chi2 = 3.0 (~95%) for visual comparison with EKF
        stroke: C.amber,
        fill: "rgba(217, 119, 6, 0.08)",
        width: 2.1,
        dash: [6, 4],
      });
    }

    drawRobotMarker(ctx, view, ch2.start_xy, ch2.start_yaw_deg, C.teal, 6.2);
    drawRobotMarker(ctx, view, snap.nom_xy, snap.nom_yaw_deg, C.trueLine, 6.2);

    const s0 = view.toPt(ch2.start_xy);
    const pn = view.toPt(snap.nom_xy);
    drawPill(ctx, s0.x - 10, s0.y + 30, "教学示例初始团 (3.0, 1.5)", {
      color: C.teal,
      bg: "#e6f5f2",
    });
    drawPill(
      ctx,
      pn.x + 28,
      pn.y - 68,
      `盲走 ${snap.ticks} 拍 (${snap.dt_sec.toFixed(1)}s)：100 个分身各自走一步，铺成弯月牙`,
      { color: C.purple, bg: "#f5f3ff", border: "rgba(109,40,217,0.45)" }
    );
    drawPill(
      ctx,
      view.left + view.width / 2,
      view.top + 18,
      `不用求偏导：每个分身各自带速度/转角扰动 (±${ch2.r_std_v.toFixed(1)}m/s, ±${ch2.r_std_yaw_deg.toFixed(0)}°/s)`,
      { color: C.ink, bg: "rgba(255,255,255,0.95)" }
    );
  }

  function drawChapter3(ctx, region, state) {
    const ch3 = DATA.chapter3_weighting;
    const revealed = state.selectedId !== null;
    const view = createWorldView(region, { xMin: 0.7, xMax: 4.3, yMin: 0.9, yMax: 3.55 });
    drawWorldGrid(ctx, view, 1, 1, 3.2);

    const bPt = view.toPt([ch3.beacon.x, ch3.beacon.y]);
    const trueY = 2.0;
    const trueX = ch3.beacon.x - Math.sqrt(ch3.beacon.measured_d ** 2 - trueY ** 2);
    const truePt = [trueX, trueY];
    const truePrevPt = [trueX - 0.28, trueY - 0.08];
    const pTruePrev = view.toPt(truePrevPt);
    const pTrue = view.toPt(truePt);
    const rObsPx = ch3.beacon.measured_d * view.scale;
    const sigmaPx = DATA.params.q_range_sigma * view.scale;

    ctx.save();
    ctx.beginPath();
    ctx.rect(view.left, view.top, view.width, view.height);
    ctx.clip();

    // +-1 sigma likelihood band around range arc d_obs = 8.20 m
    ctx.beginPath();
    ctx.arc(bPt.x, bPt.y, rObsPx, 0, Math.PI * 2);
    ctx.strokeStyle = "rgba(22, 163, 74, 0.16)";
    ctx.lineWidth = sigmaPx * 2;
    ctx.stroke();

    ctx.beginPath();
    ctx.setLineDash([7, 4]);
    ctx.arc(bPt.x, bPt.y, rObsPx, 0, Math.PI * 2);
    ctx.strokeStyle = C.range;
    ctx.lineWidth = 2.4;
    ctx.stroke();
    ctx.setLineDash([]);

    // Faint range rays from each candidate toward beacon L0(10, 0)
    ch3.candidates.forEach((cand) => {
      const cp = view.toPt([cand.x, cand.y]);
      ctx.beginPath();
      ctx.setLineDash([3, 4]);
      ctx.strokeStyle =
        revealed && cand.id === ch3.best_id
          ? "rgba(22, 163, 74, 0.65)"
          : "rgba(148, 163, 184, 0.45)";
      ctx.lineWidth = revealed && cand.id === ch3.best_id ? 1.8 : 1.2;
      ctx.moveTo(cp.x, cp.y);
      ctx.lineTo(bPt.x, bPt.y);
      ctx.stroke();
    });
    ctx.restore();

    // Populate hit targets and render 4 candidate particles
    ch3HitTargets = [];
    const pillOffsets = [
      { dx: -52, dy: -32 }, // P_A above-left
      { dx: -12, dy: 27 },  // P_B below
      { dx: 0, dy: -26 },   // P_C above
      { dx: 34, dy: 27 },   // P_D below-right
    ];

    ch3.candidates.forEach((cand, idx) => {
      const cp = view.toPt([cand.x, cand.y]);
      const isSelected = state.selectedId === cand.id;
      const isBest = cand.id === ch3.best_id;

      const radius = revealed
        ? Math.max(4.5, 5.0 + 21.0 * Math.sqrt(cand.norm_w))
        : 12.5;
      ch3HitTargets.push({ id: cand.id, x: cp.x, y: cp.y, r: Math.max(22, radius + 8) });

      ctx.save();
      if (!revealed) {
        ctx.beginPath();
        ctx.arc(cp.x, cp.y, radius + 4, 0, Math.PI * 2);
        ctx.strokeStyle = "rgba(109, 40, 217, 0.25)";
        ctx.lineWidth = 2;
        ctx.stroke();
      } else if (isBest) {
        ctx.beginPath();
        ctx.arc(cp.x, cp.y, radius + 5, 0, Math.PI * 2);
        ctx.fillStyle = "rgba(15, 118, 110, 0.16)";
        ctx.fill();
      }

      ctx.beginPath();
      ctx.arc(cp.x, cp.y, radius, 0, Math.PI * 2);
      ctx.fillStyle = !revealed
        ? C.purple
        : isBest
          ? C.teal
          : isSelected
            ? C.pf
            : "rgba(109, 40, 217, 0.48)";
      ctx.fill();
      ctx.lineWidth = 2.2;
      ctx.strokeStyle = "#fff";
      ctx.stroke();
      ctx.restore();

      const off = pillOffsets[idx];
      const lbl = revealed
        ? `${cand.label}: 离读数差 ${cand.dz >= 0 ? "+" : ""}${cand.dz.toFixed(2)}m → 得分 ${(cand.norm_w * 100).toFixed(1)}%`
        : `${cand.label} (${cand.x.toFixed(2)}, ${cand.y.toFixed(2)}) [点我]`;
      drawPill(ctx, cp.x + off.dx, cp.y + off.dy, lbl, {
        color: revealed && isBest ? C.teal : isSelected && !isBest ? C.pf : C.ink,
        bg: revealed && isBest ? "#e6f5f2" : isSelected && !isBest ? "#fff1f0" : "rgba(255,255,255,0.95)",
        border:
          revealed && isBest
            ? "rgba(15,118,110,0.55)"
            : isSelected && !isBest
              ? "rgba(180,35,24,0.45)"
              : "rgba(148,163,184,0.55)",
      });
    });

    // 真身先走一步，信标读数来自这个新位置；上一拍真身用虚影表示。
    ctx.save();
    ctx.beginPath();
    ctx.rect(view.left, view.top, view.width, view.height);
    ctx.clip();
    ctx.globalAlpha = 0.5;
    ctx.fillStyle = C.trueLine;
    ctx.beginPath();
    ctx.arc(pTruePrev.x, pTruePrev.y, 5.0, 0, Math.PI * 2);
    ctx.fill();
    ctx.globalAlpha = 1.0;
    drawArrowScreen(ctx, pTruePrev.x, pTruePrev.y, pTrue.x, pTrue.y, C.trueLine, 2.4, [5, 3]);
    ctx.beginPath();
    ctx.arc(pTrue.x, pTrue.y, 15, 0, Math.PI * 2);
    ctx.strokeStyle = "rgba(29, 78, 216, 0.5)";
    ctx.lineWidth = 2;
    ctx.stroke();
    ctx.restore();
    drawRobotMarker(ctx, view, truePt, 0, C.trueLine, 9.5);
    drawPill(ctx, pTrue.x - 96, pTrue.y + 44, "真身：先走一步", {
      color: "#ffffff",
      bg: "#1d4ed8",
      border: "rgba(29,78,216,0.9)",
    });

    if (revealed) {
      // Show Weighted Estimate vs Unweighted Simple Mean!
      if (state.showUnweighted) {
        drawCrossMarker(ctx, view, ch3.unweighted_mean, C.inkSoft, 6.5);
        const pUnw = view.toPt(ch3.unweighted_mean);
        drawPill(
          ctx,
          pUnw.x + 104,
          pUnw.y - 16,
          `简单算术平均 (${ch3.unweighted_mean[0].toFixed(2)}, ${ch3.unweighted_mean[1].toFixed(2)})`,
          { color: C.inkSoft, bg: "#f8fafc" }
        );
      }

      drawRobotMarker(ctx, view, ch3.weighted_mean, null, C.pf, 7.0);
      const pW = view.toPt(ch3.weighted_mean);
      drawPill(
        ctx,
        pW.x - 112,
        pW.y + 12,
        `按吻合度合成的估计 (${ch3.weighted_mean[0].toFixed(2)}, ${ch3.weighted_mean[1].toFixed(2)})`,
        { color: C.pf, bg: "#fff1f0", border: "rgba(180,35,24,0.45)" }
      );
    }

    // Direction indicator toward beacon L0(10.0, 0.0)
    const cornerX = view.left + view.width - 135;
    const cornerY = view.top + view.height - 32;
    drawArrowScreen(ctx, cornerX - 28, cornerY - 8, cornerX + 26, cornerY + 8, C.beacon, 2.3);
    drawPill(ctx, cornerX - 38, cornerY - 22, "指向信标 L0(10.0, 0.0) · 读数 8.20m（±0.20m）", {
      color: "#15803d",
      bg: "#f0fdf4",
      border: "rgba(22,163,74,0.45)",
    });

    drawPill(
      ctx,
      view.left + view.width / 2,
      view.top + 18,
      revealed
        ? "气泡越大，越吻合读数：P_A 离读数只差 -0.013m，占了 91.8% 的得分！"
        : "真身先走一步，信标才测得 8.20m；再点候选分身看谁最吻合",
      { color: C.ink, bg: "rgba(255,255,255,0.96)" }
    );
  }

  function drawChapter4Comb(ctx, region) {
    const comb = DATA.chapter4_resampling.comb;
    const segColors = [
      "#94a3b8",
      "#64748b",
      "#0f766e",
      "#2563eb",
      "#6d28d9",
      "#94a3b8",
      "#d97706",
      "#94a3b8",
    ];

    const left = region.x + 48;
    const width = region.w - 96;

    ctx.save();
    ctx.fillStyle = "#fbfdff";
    roundRectPath(ctx, region.x + 14, region.y + 10, region.w - 28, region.h - 20, 16);
    ctx.fill();
    ctx.strokeStyle = "#dde5ef";
    ctx.lineWidth = 1.2;
    ctx.stroke();

    drawPill(
      ctx,
      region.x + region.w / 2,
      region.y + 34,
      `8 粒子低方差等距重采样拆解（起点 u₀ = ${comb.u0.toFixed(3)}，固定齿距 1/8 = ${comb.step.toFixed(3)}）`,
      { color: C.ink, bg: "#ffffff" }
    );

    // 1. Top row: Cumulative weight bar w_cum in [0, 1.0]
    const barY = region.y + 92;
    const barH = 54;
    ctx.fillStyle = C.inkSoft;
    ctx.font = `700 12px ${FONT}`;
    ctx.textAlign = "left";
    ctx.textBaseline = "bottom";
    ctx.fillText(
      `① 累积权重彩条 w_cum = cumsum(pw)（重采样前有效粒子数 N_eff = ${comb.n_eff_before.toFixed(2)} / 8）`,
      left,
      barY - 10
    );

    comb.segments.forEach((seg, idx) => {
      const sx = left + seg.start * width;
      const sw = Math.max(2, (seg.end - seg.start) * width);
      ctx.fillStyle = segColors[idx];
      ctx.globalAlpha = seg.clones > 0 ? 0.9 : 0.35;
      ctx.fillRect(sx, barY, sw, barH);
      ctx.globalAlpha = 1.0;
      ctx.strokeStyle = "#ffffff";
      ctx.lineWidth = 1.5;
      ctx.strokeRect(sx, barY, sw, barH);

      if (sw >= 34) {
        ctx.fillStyle = "#ffffff";
        ctx.font = `750 12px ${MONO}`;
        ctx.textAlign = "center";
        ctx.textBaseline = "middle";
        ctx.fillText(`${seg.label}`, sx + sw / 2, barY + barH / 2 - 8);
        ctx.font = `600 10.5px ${MONO}`;
        ctx.fillText(`w=${seg.w.toFixed(2)}`, sx + sw / 2, barY + barH / 2 + 9);
      } else {
        ctx.fillStyle = C.muted;
        ctx.font = `600 9.5px ${MONO}`;
        ctx.textAlign = "center";
        ctx.textBaseline = "bottom";
        ctx.fillText(seg.label, sx + sw / 2, barY + barH + 14 + (idx % 2) * 11);
      }
    });

    // Scale ticks 0.0 .. 1.0
    ctx.fillStyle = C.muted;
    ctx.font = `500 10px ${MONO}`;
    ctx.textAlign = "center";
    ctx.textBaseline = "top";
    [0.0, 0.25, 0.5, 0.75, 1.0].forEach((v) => {
      ctx.fillText(v.toFixed(2), left + v * width, barY - 24 < region.y + 52 ? barY + barH + 28 : barY + barH + 28);
    });

    // 2. Middle row: Equidistant comb spine & 8 upward pointers
    const spineY = region.y + 256;
    ctx.fillStyle = C.inkSoft;
    ctx.font = `700 12px ${FONT}`;
    ctx.textAlign = "left";
    ctx.textBaseline = "top";
    ctx.fillText(
      "② 等距梳子：只需抽 1 个随机起点 u₀ ∈ [0, 1/NP)，其余 7 齿严格间隔 0.125 向上刺入彩条",
      left,
      spineY + 26
    );

    ctx.strokeStyle = C.pf;
    ctx.lineWidth = 4;
    ctx.beginPath();
    ctx.moveTo(left + comb.teeth[0].pos * width, spineY);
    ctx.lineTo(left + comb.teeth[comb.teeth.length - 1].pos * width, spineY);
    ctx.stroke();

    comb.teeth.forEach((t) => {
      const tx = left + t.pos * width;
      drawArrowScreen(ctx, tx, spineY, tx, barY + barH + 3, C.pf, 1.9, [4, 3]);
      ctx.beginPath();
      ctx.arc(tx, spineY, 4.5, 0, Math.PI * 2);
      ctx.fillStyle = C.pf;
      ctx.fill();

      ctx.fillStyle = C.pf;
      ctx.font = `650 10px ${MONO}`;
      ctx.textAlign = "center";
      ctx.textBaseline = "top";
      ctx.fillText(`${t.pos.toFixed(3)}`, tx, spineY + 8);
    });

    // 3. Bottom row: 8 cloned output particles with reset equal weight 1/8
    const outY = region.y + 368;
    ctx.fillStyle = C.inkSoft;
    ctx.font = `700 12px ${FONT}`;
    ctx.textAlign = "left";
    ctx.textBaseline = "bottom";
    ctx.fillText(
      "③ 复制输出新粒子库：P3 与 P5 各克隆 3 份，4 个低分位置没有副本，全员权重重置为 1/8 = 0.125",
      left,
      outY - 14
    );

    const slotGap = width / comb.n;
    comb.teeth.forEach((t, k) => {
      const cx = left + (k + 0.5) * slotGap;
      const cy = outY + 34;
      const col = segColors[t.picked_id];

      roundRectPath(ctx, cx - slotGap * 0.41, cy - 26, slotGap * 0.82, 54, 11);
      ctx.fillStyle = "#ffffff";
      ctx.fill();
      ctx.strokeStyle = col;
      ctx.lineWidth = 2;
      ctx.stroke();

      ctx.beginPath();
      ctx.arc(cx, cy - 7, 10, 0, Math.PI * 2);
      ctx.fillStyle = col;
      ctx.fill();

      ctx.fillStyle = "#ffffff";
      ctx.font = `750 9.5px ${MONO}`;
      ctx.textAlign = "center";
      ctx.textBaseline = "middle";
      ctx.fillText(t.picked_label, cx, cy - 6.5);

      ctx.fillStyle = C.inkSoft;
      ctx.font = `600 10px ${MONO}`;
      ctx.fillText("w'=0.125", cx, cy + 15);
    });

    drawPill(
      ctx,
      region.x + region.w / 2,
      region.y + region.h - 32,
      `重采样后有效粒子数 N_eff: ${comb.n_eff_before.toFixed(2)} → ${comb.n_eff_after.toFixed(2)}（算力 100% 重新聚焦在高似然区域！）`,
      { color: C.teal, bg: "#e6f5f2", border: "rgba(15,118,110,0.45)" }
    );
    ctx.restore();
  }

  function drawChapter5Copy(ctx, region, state) {
    const comb = DATA.chapter4_resampling.comb;
    const copied = Boolean(state.copied);
    const n = comb.n;
    const padX = Math.max(22, region.w * 0.04);
    const left = region.x + padX;
    const width = region.w - padX * 2;
    const slot = width / n;
    const topCy = region.y + region.h * 0.29;
    const bottomCy = region.y + region.h * 0.77;
    const maxWeight = Math.max(...comb.segments.map((seg) => seg.w));
    const maxR = Math.min(32, slot * 0.3);
    const minR = Math.max(8, maxR * 0.38);
    const small = region.w < 620;
    const titleSize = small ? 11 : 12;
    const scoreSize = small ? 8.5 : 9.5;
    const segmentsByLabel = new Map(comb.segments.map((seg) => [seg.label, seg]));
    const copies = comb.teeth.map((tooth) => tooth.picked_label);
    const colorFor = (seg) => (seg.clones >= 3 ? C.teal : seg.clones === 1 ? C.amber : "#94a3b8");

    ctx.save();
    roundRectPath(ctx, region.x + 14, region.y + 10, region.w - 28, region.h - 20, 16);
    ctx.fillStyle = "#fbfdff";
    ctx.fill();
    ctx.strokeStyle = "#dde5ef";
    ctx.lineWidth = 1.2;
    ctx.stroke();

    ctx.fillStyle = C.ink;
    ctx.font = `750 ${titleSize}px ${FONT}`;
    ctx.textAlign = "left";
    ctx.textBaseline = "top";
    ctx.fillText("复制前：8 个原始分身，各有分数", left, region.y + 28);

    ctx.fillStyle = C.inkSoft;
    ctx.font = `600 ${titleSize - 1}px ${FONT}`;
    ctx.fillText(
      copied ? "复制后：8 个新分身，分数全部一样" : "复制后：8 个新名额，等待分配",
      left,
      region.y + region.h * 0.56
    );

    // Original particles: bubble area and printed score both encode weight.
    comb.segments.forEach((seg, idx) => {
      const cx = left + (idx + 0.5) * slot;
      const radius = minR + Math.sqrt(seg.w / maxWeight) * (maxR - minR);
      const color = colorFor(seg);

      ctx.beginPath();
      ctx.arc(cx, topCy, radius, 0, Math.PI * 2);
      ctx.fillStyle = color;
      ctx.globalAlpha = seg.clones > 0 ? 0.18 : 0.1;
      ctx.fill();
      ctx.globalAlpha = 1;
      ctx.strokeStyle = color;
      ctx.lineWidth = 1.8;
      ctx.stroke();

      ctx.fillStyle = C.ink;
      ctx.font = `750 ${small ? 9 : 10}px ${FONT}`;
      ctx.textAlign = "center";
      ctx.textBaseline = "middle";
      ctx.fillText(seg.label, cx, topCy + 0.5);

      ctx.fillStyle = C.inkSoft;
      ctx.font = `600 ${scoreSize}px ${MONO}`;
      ctx.textBaseline = "top";
      ctx.fillText(`${Math.round(seg.w * 100)}%`, cx, topCy + maxR + (small ? 10 : 13));
    });

    // Score-to-slots arrow.
    const midY1 = region.y + region.h * 0.435;
    const midY2 = region.y + region.h * 0.515;
    drawArrowScreen(
      ctx,
      region.x + region.w / 2,
      midY1,
      region.x + region.w / 2,
      midY2,
      C.inkSoft,
      2
    );
    drawPill(
      ctx,
      region.x + region.w / 2,
      (midY1 + midY2) / 2,
      copied ? "按分数分配 8 个新名额" : "点按钮：按分数分配 8 个新名额",
      {
        color: C.ink,
        font: `650 ${small ? 9.5 : 10.5}px ${FONT}`,
        bg: "rgba(255,255,255,0.97)",
      }
    );

    if (copied) {
      copies.forEach((label, idx) => {
        const seg = segmentsByLabel.get(label);
        const color = colorFor(seg);
        const cx = left + (idx + 0.5) * slot;
        const radius = Math.min(maxR, 22);

        ctx.beginPath();
        ctx.arc(cx, bottomCy, radius, 0, Math.PI * 2);
        ctx.fillStyle = color;
        ctx.globalAlpha = 0.18;
        ctx.fill();
        ctx.globalAlpha = 1;
        ctx.strokeStyle = color;
        ctx.lineWidth = 1.8;
        ctx.stroke();

        ctx.fillStyle = C.ink;
        ctx.font = `750 ${small ? 9 : 10}px ${FONT}`;
        ctx.textAlign = "center";
        ctx.textBaseline = "middle";
        ctx.fillText(label, cx, bottomCy + 0.5);

        ctx.fillStyle = C.inkSoft;
        ctx.font = `600 ${scoreSize}px ${MONO}`;
        ctx.textBaseline = "top";
        ctx.fillText("1/8", cx, bottomCy + radius + (small ? 10 : 13));
      });
    } else {
      const radius = Math.min(maxR, 20);
      ctx.save();
      ctx.setLineDash([5, 4]);
      ctx.strokeStyle = "#cbd5e1";
      ctx.lineWidth = 1.4;
      for (let idx = 0; idx < n; idx += 1) {
        const cx = left + (idx + 0.5) * slot;
        ctx.beginPath();
        ctx.arc(cx, bottomCy, radius, 0, Math.PI * 2);
        ctx.stroke();
      }
      ctx.restore();
      ctx.fillStyle = C.muted;
      ctx.font = `600 ${small ? 9 : 10}px ${FONT}`;
      ctx.textAlign = "center";
      ctx.textBaseline = "middle";
      ctx.fillText("点按钮，把分数换成份数", region.x + region.w / 2, bottomCy);
    }
    ctx.restore();
  }

  function drawChapter4(ctx, region, state) {
    ch3HitTargets = [];
    if (state.viewMode === "comb") {
      drawChapter4Comb(ctx, region);
      return;
    }

    const ch4 = DATA.chapter4_resampling;
    const tr = DATA.trajectories;
    const showResample = state.showResample !== false;
    const topH = Math.round(region.h * 0.56);
    const botBox = {
      x: region.x + 48,
      y: region.y + topH + 26,
      w: region.w - 68,
      h: region.h - topH - 50,
    };

    const worldView = createWorldView(
      { x: region.x, y: region.y, w: region.w, h: topH },
      { xMin: -6.2, xMax: 16.5, yMin: -1.8, yMax: 24.6 },
      { left: 48, right: 20, top: 12, bottom: 20 }
    );
    drawWorldGrid(ctx, worldView, 5, 5, 20.5);
    drawPolylineWorld(ctx, worldView, tr.true_trace, { color: C.trueLine, width: 2.2, dash: [6, 4] });
    drawPolylineWorld(ctx, worldView, ch4.no_resample_trace, {
      color: C.amber,
      width: 2.4,
      dash: [5, 3],
    });
    if (showResample) {
      drawPolylineWorld(ctx, worldView, tr.pf_trace, { color: C.pf, width: 3.0, halo: true });
    }
    DATA.landmarks.forEach((lm) => drawBeacon(ctx, worldView, lm.x, lm.y, lm.id, true));

    drawPill(
      ctx,
      worldView.left + worldView.width / 2,
      worldView.top + 16,
      showResample
        ? `按需复制：平均误差 ${ch4.rmse_with_resample.toFixed(3)}m；只打分、不复制：${ch4.rmse_no_resample.toFixed(3)}m（误差暴涨 15.7 倍！）`
        : `只打分、不复制：平均位置误差 ${ch4.rmse_no_resample.toFixed(3)}m（蓝色虚线为真实圆弧）`,
      { color: C.ink, bg: "rgba(255,255,255,0.95)" }
    );

    // Bottom pane: N_eff(t) comparison [0, 100]
    const yMax = 105;
    const toX = (t) => botBox.x + (t / 25.0) * botBox.w;
    const toY = (n) => botBox.y + ((yMax - n) / yMax) * botBox.h;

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
    ctx.fillText(
      showResample
        ? "真正还在出力的分身数（越高越健康；只打分时跌到 1）"
        : "只打分、不复制：真正还在出力的分身数一路跌到 1",
      botBox.x + 2,
      botBox.y - 6
    );

    ctx.fillStyle = C.muted;
    ctx.font = `500 9.8px ${MONO}`;
    ctx.textAlign = "right";
    ctx.textBaseline = "middle";
    [100, 50, 1].forEach((nv) => {
      ctx.fillText(`${nv}`, botBox.x - 6, toY(nv));
    });
    ctx.textAlign = "center";
    ctx.textBaseline = "top";
    [0, 5, 10, 15, 20, 25].forEach((tv) => {
      ctx.fillText(`${tv}s`, toX(tv), botBox.y + botBox.h + 4);
    });

    ctx.beginPath();
    ctx.rect(botBox.x, botBox.y, botBox.w, botBox.h);
    ctx.clip();

    if (showResample) {
      // NTh = 50 threshold dashed line
      ctx.beginPath();
      ctx.setLineDash([5, 4]);
      ctx.strokeStyle = C.beacon;
      ctx.lineWidth = 1.5;
      ctx.moveTo(botBox.x, toY(50));
      ctx.lineTo(botBox.x + botBox.w, toY(50));
      ctx.stroke();
      ctx.setLineDash([]);

      // With resampling (teal)
      ctx.beginPath();
      ch4.neff_with_resample.forEach(([tVal, nVal], i) => {
        const px = toX(tVal);
        const py = toY(nVal);
        if (i === 0) ctx.moveTo(px, py);
        else ctx.lineTo(px, py);
      });
      ctx.strokeStyle = C.teal;
      ctx.lineWidth = 1.9;
      ctx.stroke();
    }

    // Without resampling (crimson/orange collapse to 1.0!)
    ctx.beginPath();
    ch4.neff_no_resample.forEach(([tVal, nVal], i) => {
      const px = toX(tVal);
      const py = toY(nVal);
      if (i === 0) ctx.moveTo(px, py);
      else ctx.lineTo(px, py);
    });
    ctx.strokeStyle = C.pf;
    ctx.lineWidth = 2.5;
    ctx.stroke();
    ctx.restore();

    drawPill(ctx, toX(13.5), toY(14), "只打分、不复制：约 2s 后只剩 1 个有效分身", {
      color: C.pf,
      bg: "#fff1f0",
      border: "rgba(180,35,24,0.4)",
    });
  }

  function drawChapter5(ctx, region, state) {
    ch3HitTargets = [];
    const ch5 = DATA.chapter5_closed_loop;
    const steps = ch5.steps;
    const idx = Math.max(0, Math.min(steps.length - 1, state.stepIndex));
    const cur = steps[idx];

    const topH = Math.round(region.h * 0.60);
    const botBox = {
      x: region.x + 48,
      y: region.y + topH + 26,
      w: region.w - 68,
      h: region.h - topH - 48,
    };

    const center = cur.true_xy;
    const bounds = state.fullView
      ? { xMin: -6.2, xMax: 16.5, yMin: -1.8, yMax: 24.6 }
      : {
          xMin: center[0] - 2.3,
          xMax: center[0] + 2.3,
          yMin: center[1] - 1.4,
          yMax: center[1] + 1.9,
        };

    const worldView = createWorldView(
      { x: region.x, y: region.y, w: region.w, h: topH },
      bounds,
      { left: 48, right: 20, top: 12, bottom: 20 }
    );
    drawWorldGrid(
      ctx,
      worldView,
      state.fullView ? 5 : 1,
      state.fullView ? 5 : 1,
      state.fullView ? 20.5 : bounds.yMax - 0.35
    );

    // Range rays to observed RFID beacons
    ctx.save();
    ctx.beginPath();
    ctx.rect(worldView.left, worldView.top, worldView.width, worldView.height);
    ctx.clip();
    ctx.strokeStyle = "rgba(22, 163, 74, 0.35)";
    ctx.setLineDash([4, 4]);
    ctx.lineWidth = 1.4;
    const pEst = worldView.toPt(cur.est_xy);
    cur.z.forEach(([, lx, ly]) => {
      const pL = worldView.toPt([lx, ly]);
      ctx.beginPath();
      ctx.moveTo(pEst.x, pEst.y);
      ctx.lineTo(pL.x, pL.y);
      ctx.stroke();
    });
    ctx.setLineDash([]);

    // Particles according to semantic phase (1: scattered equal, 2: weighted bubbles, 3: resampled or kept)
    if (state.phase === 1) {
      ctx.fillStyle = C.purple;
      ctx.globalAlpha = 0.62;
      cur.pred_particles.forEach(([px, py]) => {
        const sp = worldView.toPt([px, py]);
        ctx.beginPath();
        ctx.arc(sp.x, sp.y, 3.3, 0, Math.PI * 2);
        ctx.fill();
      });
    } else if (state.phase === 2) {
      cur.pred_particles.forEach(([px, py, w]) => {
        const sp = worldView.toPt([px, py]);
        const r = Math.min(11, Math.max(2.2, 2.0 + 26 * Math.sqrt(w)));
        ctx.fillStyle = w > 0.02 ? C.purple : "#94a3b8";
        ctx.globalAlpha = Math.min(0.88, Math.max(0.25, 0.25 + w * 12));
        ctx.beginPath();
        ctx.arc(sp.x, sp.y, r, 0, Math.PI * 2);
        ctx.fill();
      });
    } else {
      if (cur.did_resample) {
        ctx.fillStyle = C.teal;
        ctx.globalAlpha = 0.72;
        cur.post_particles.forEach(([px, py]) => {
          const sp = worldView.toPt([px, py]);
          ctx.beginPath();
          ctx.arc(sp.x, sp.y, 3.5, 0, Math.PI * 2);
          ctx.fill();
        });
      } else {
        cur.pred_particles.forEach(([px, py, w]) => {
          const sp = worldView.toPt([px, py]);
          const r = Math.min(10, Math.max(2.3, 2.0 + 24 * Math.sqrt(w)));
          ctx.fillStyle = C.purple;
          ctx.globalAlpha = 0.68;
          ctx.beginPath();
          ctx.arc(sp.x, sp.y, r, 0, Math.PI * 2);
          ctx.fill();
        });
      }
    }
    ctx.restore();

    drawPolylineWorld(ctx, worldView, DATA.trajectories.true_trace, {
      color: C.trueLine,
      width: 2.1,
      dash: [6, 4],
    });
    drawPolylineWorld(ctx, worldView, DATA.trajectories.pf_trace.slice(0, idx + 2), {
      color: C.pf,
      width: 2.9,
      halo: true,
    });

    if (state.phase >= 2) {
      drawCovEllipse(ctx, worldView, cur.est_xy, cur.ell, {
        scaleMul: 2.0,
        stroke: C.teal,
        fill: "rgba(15, 118, 110, 0.12)",
        width: 2.0,
      });
      drawRobotMarker(ctx, worldView, cur.est_xy, cur.est_yaw_deg, C.pf, 6.2);
    }
    drawRobotMarker(ctx, worldView, cur.true_xy, null, C.trueLine, 5.2);
    DATA.landmarks.forEach((lm) => drawBeacon(ctx, worldView, lm.x, lm.y, lm.id, true));

    const phaseBanner =
      state.phase === 1
        ? `t=${cur.t.toFixed(1)}s [① 带噪预测撒点] · 各粒子独立叠加控制扰动 R 外推`
        : state.phase === 2
          ? `t=${cur.t.toFixed(1)}s [② 测距似然打分] · 融合 ${cur.z.length} 颗信标，算得 N_eff = ${cur.n_eff.toFixed(2)}`
          : cur.did_resample
            ? `t=${cur.t.toFixed(1)}s [③ 触发重采样！] · N_eff=${cur.n_eff.toFixed(2)} < 50 → 优胜克隆并重置均权 0.01`
            : `t=${cur.t.toFixed(1)}s [③ 跳过重采样] · N_eff=${cur.n_eff.toFixed(2)} ≥ 50 → 保留当前粒子与非均匀权重`;

    drawPill(ctx, worldView.left + worldView.width / 2, worldView.top + 16, phaseBanner, {
      color: state.phase === 3 && cur.did_resample ? C.teal : C.ink,
      bg: state.phase === 3 && cur.did_resample ? "#e6f5f2" : "rgba(255,255,255,0.95)",
    });

    // Bottom pane: N_eff(t) with live cursor
    const yMax = 105;
    const toX = (t) => botBox.x + (t / 25.0) * botBox.w;
    const toY = (n) => botBox.y + ((yMax - n) / yMax) * botBox.h;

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
    ctx.fillText("实时有效粒子数 N_eff(t) 与按需重采样阈值线 NTh = 50.0", botBox.x + 2, botBox.y - 6);

    ctx.fillStyle = C.muted;
    ctx.font = `500 9.8px ${MONO}`;
    ctx.textAlign = "right";
    ctx.textBaseline = "middle";
    [100, 50, 0].forEach((nv) => ctx.fillText(`${nv}`, botBox.x - 6, toY(nv)));
    ctx.textAlign = "center";
    ctx.textBaseline = "top";
    [0, 5, 10, 15, 20, 25].forEach((tv) => ctx.fillText(`${tv}s`, toX(tv), botBox.y + botBox.h + 4));

    ctx.beginPath();
    ctx.rect(botBox.x, botBox.y, botBox.w, botBox.h);
    ctx.clip();

    ctx.beginPath();
    ctx.setLineDash([5, 4]);
    ctx.strokeStyle = C.beacon;
    ctx.lineWidth = 1.5;
    ctx.moveTo(botBox.x, toY(50));
    ctx.lineTo(botBox.x + botBox.w, toY(50));
    ctx.stroke();
    ctx.setLineDash([]);

    ctx.beginPath();
    ch5.neff_series.forEach(([tVal, nVal], i) => {
      const px = toX(tVal);
      const py = toY(nVal);
      if (i === 0) ctx.moveTo(px, py);
      else ctx.lineTo(px, py);
    });
    ctx.strokeStyle = C.teal;
    ctx.lineWidth = 1.8;
    ctx.stroke();

    // Playhead at cur.t
    const cx = toX(cur.t);
    const cy = toY(cur.n_eff);
    ctx.strokeStyle = C.pf;
    ctx.lineWidth = 1.6;
    ctx.beginPath();
    ctx.moveTo(cx, botBox.y);
    ctx.lineTo(cx, botBox.y + botBox.h);
    ctx.stroke();

    ctx.beginPath();
    ctx.arc(cx, cy, 5, 0, Math.PI * 2);
    ctx.fillStyle = cur.did_resample ? C.pf : C.teal;
    ctx.fill();
    ctx.lineWidth = 1.8;
    ctx.strokeStyle = "#fff";
    ctx.stroke();
    ctx.restore();
  }

  function drawChapter6(ctx, region, state) {
    ch3HitTargets = [];
    const exps = DATA.chapter6_experiments;
    const list = state.expGroup === "np" ? exps.by_np : exps.by_r;
    const revealed = state.prediction !== null || state.expGroup === "np";
    const curRun = revealed
      ? list.find((r) => r.key === state.focusKey) || list[1]
      : list[1];

    const topH = Math.round(region.h * 0.59);
    const botBox = {
      x: region.x + 48,
      y: region.y + topH + 26,
      w: region.w - 68,
      h: region.h - topH - 48,
    };

    const worldView = createWorldView(
      { x: region.x, y: region.y, w: region.w, h: topH },
      { xMin: -6.2, xMax: 16.5, yMin: -1.8, yMax: 24.6 },
      { left: 48, right: 20, top: 12, bottom: 20 }
    );
    drawWorldGrid(ctx, worldView, 5, 5, 20.5);
    drawPolylineWorld(ctx, worldView, DATA.trajectories.true_trace, {
      color: C.trueLine,
      width: 2.3,
      dash: [6, 4],
    });
    if (!curRun.is_default) {
      drawPolylineWorld(ctx, worldView, DATA.trajectories.pf_trace, {
        color: C.teal,
        width: 1.8,
        alpha: 0.45,
      });
    }
    drawPolylineWorld(ctx, worldView, curRun.est_trace, {
      color: C.pf,
      width: 3.1,
      halo: true,
    });
    DATA.landmarks.forEach((lm) => drawBeacon(ctx, worldView, lm.x, lm.y, lm.id, true));

    drawPill(
      ctx,
      worldView.left + worldView.width / 2,
      worldView.top + 16,
      `${curRun.label}：全程 RMSE = ${curRun.rmse.toFixed(3)} m · 最大误差 = ${curRun.max_err.toFixed(3)} m`,
      { color: C.ink, bg: "rgba(255,255,255,0.95)" }
    );

    // Bottom pane: real-time position error ||p_est - p_true|| [m]
    const yMax = state.expGroup === "np" || !revealed ? 1.25 : 9.0;
    const yTicks = state.expGroup === "np" || !revealed ? [1.0, 0.5, 0.0] : [8.0, 4.0, 0.0];
    const toX = (t) => botBox.x + (t / 25.0) * botBox.w;
    const toY = (e) => botBox.y + ((yMax - Math.min(yMax, e)) / yMax) * botBox.h;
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
    yTicks.forEach((ev) => ctx.fillText(`${ev.toFixed(1)}m`, botBox.x - 6, toY(ev)));
    ctx.textAlign = "center";
    ctx.textBaseline = "top";
    [0, 5, 10, 15, 20, 25].forEach((tv) => ctx.fillText(`${tv}s`, toX(tv), botBox.y + botBox.h + 4));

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
      ctx.globalAlpha = focused ? 1.0 : 0.42;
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

  window.PFDraw = {
    C,
    prepareCanvas,
    drawOverview,
    drawChapter1,
    drawChapter2,
    drawChapter3,
    drawChapter4,
    drawChapter5Copy,
    drawChapter5,
    drawChapter6,
    hitTestChapter3,
  };
})();
