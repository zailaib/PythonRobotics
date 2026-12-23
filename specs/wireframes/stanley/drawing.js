/* Continuous 2D geometry, front-axle error vectors, and 3-pane charts for Stanley wireframe. */
(() => {
  "use strict";

  const DATA = window.STANLEY_WIREFRAME;
  const P = DATA.params;
  const FONT = '"Noto Sans SC", "PingFang SC", "Microsoft YaHei", "WenQuanYi Micro Hei", system-ui, sans-serif';
  const MONO = "ui-monospace, SFMono-Regular, Menlo, Consolas, monospace";

  const C = {
    ink: "#14213d",
    inkSoft: "#475569",
    muted: "#8792a2",
    grid: "#e5edf6",
    gridZero: "#cbd5e1",
    refPath: "#64748b",
    traj: "#0f766e",
    front: "#0f766e",
    rear: "#64748b",
    heading: "#1d4ed8",
    crosstrack: "#d97706",
    steer: "#6d28d9",
    danger: "#b42318",
    warn: "#c2410c",
    bodyFill: "rgba(15, 118, 110, 0.11)",
    bodyStroke: "#0f766e",
    wheelRear: "#475569",
    wheelFront: "#0f172a",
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

  function createWorldView(region, bounds, margins) {
    const m = Object.assign({ left: 42, right: 20, top: 18, bottom: 30 }, margins);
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

  function drawWorldGrid(ctx, view, stepX = 5, stepY = 2) {
    const { bounds, left, top, width, height } = view;
    ctx.save();
    ctx.beginPath();
    ctx.rect(left, top, width, height);
    ctx.clip();

    const startX = Math.ceil(bounds.xMin / stepX) * stepX;
    for (let gx = startX; gx <= bounds.xMax + 1e-6; gx += stepX) {
      const px = view.toX(gx);
      ctx.strokeStyle = Math.abs(gx) < 1e-6 ? C.gridZero : C.grid;
      ctx.lineWidth = Math.abs(gx) < 1e-6 ? 1.3 : 1;
      ctx.beginPath();
      ctx.moveTo(px, top);
      ctx.lineTo(px, top + height);
      ctx.stroke();
    }

    const startY = Math.ceil(bounds.yMin / stepY) * stepY;
    for (let gy = startY; gy <= bounds.yMax + 1e-6; gy += stepY) {
      const py = view.toY(gy);
      ctx.strokeStyle = Math.abs(gy) < 1e-6 ? C.gridZero : C.grid;
      ctx.lineWidth = Math.abs(gy) < 1e-6 ? 1.3 : 1;
      ctx.beginPath();
      ctx.moveTo(left, py);
      ctx.lineTo(left + width, py);
      ctx.stroke();
    }
    ctx.restore();

    ctx.save();
    ctx.strokeStyle = "#d8e2ee";
    ctx.lineWidth = 1;
    ctx.strokeRect(left + 0.5, top + 0.5, width - 1, height - 1);

    ctx.fillStyle = C.muted;
    ctx.font = `500 10.5px ${MONO}`;
    ctx.textAlign = "center";
    ctx.textBaseline = "top";
    for (let gx = startX; gx <= bounds.xMax + 1e-6; gx += stepX) {
      ctx.fillText(`${gx}m`, view.toX(gx), top + height + 6);
    }
    ctx.textAlign = "right";
    ctx.textBaseline = "middle";
    for (let gy = startY; gy <= bounds.yMax + 1e-6; gy += stepY) {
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

  function drawArrowScreen(ctx, a, b, color, width = 2.6, dash = []) {
    const angle = Math.atan2(b.y - a.y, b.x - a.x);
    const len = Math.hypot(b.x - a.x, b.y - a.y);
    if (len < 3) return;
    ctx.save();
    ctx.strokeStyle = color;
    ctx.fillStyle = color;
    ctx.lineWidth = width;
    ctx.lineCap = "round";
    ctx.setLineDash(dash);
    ctx.beginPath();
    ctx.moveTo(a.x, a.y);
    ctx.lineTo(b.x, b.y);
    ctx.stroke();

    const head = Math.min(9, len * 0.4);
    ctx.setLineDash([]);
    ctx.beginPath();
    ctx.moveTo(b.x, b.y);
    ctx.lineTo(b.x - head * Math.cos(angle - Math.PI / 7), b.y - head * Math.sin(angle - Math.PI / 7));
    ctx.lineTo(b.x - head * Math.cos(angle + Math.PI / 7), b.y - head * Math.sin(angle + Math.PI / 7));
    ctx.closePath();
    ctx.fill();
    ctx.restore();
  }

  function drawPolylineWorld(ctx, view, pts, options = {}) {
    if (!pts || pts.length < 2) return;
    ctx.save();
    ctx.beginPath();
    ctx.rect(view.left, view.top, view.width, view.height);
    ctx.clip();

    ctx.globalAlpha = options.alpha ?? 1;
    ctx.lineJoin = "round";
    ctx.lineCap = "round";

    if (options.halo) {
      ctx.beginPath();
      pts.forEach((pt, idx) => {
        const p = view.toPt(pt);
        if (idx === 0) ctx.moveTo(p.x, p.y);
        else ctx.lineTo(p.x, p.y);
      });
      ctx.strokeStyle = "rgba(255, 255, 255, 0.9)";
      ctx.lineWidth = (options.width || 3) + 3.5;
      ctx.stroke();
    }

    ctx.beginPath();
    ctx.setLineDash(options.dash || []);
    pts.forEach((pt, idx) => {
      const p = view.toPt(pt);
      if (idx === 0) ctx.moveTo(p.x, p.y);
      else ctx.lineTo(p.x, p.y);
    });
    ctx.strokeStyle = options.color || C.traj;
    ctx.lineWidth = options.width || 3;
    ctx.stroke();
    ctx.restore();
  }

  function drawReferencePath(ctx, view) {
    drawPolylineWorld(ctx, view, DATA.reference_path, {
      color: "rgba(148, 163, 184, 0.2)",
      width: Math.max(8, view.scale * 0.65),
    });
    drawPolylineWorld(ctx, view, DATA.reference_path, {
      color: C.refPath,
      width: 2.2,
      dash: [7, 5],
    });
  }

  function drawMarker(ctx, view, pt, color, radius = 6.5, label = "") {
    const p = view.toPt(pt);
    ctx.save();
    ctx.beginPath();
    ctx.arc(p.x, p.y, radius + 2.5, 0, Math.PI * 2);
    ctx.fillStyle = "rgba(255, 255, 255, 0.92)";
    ctx.fill();

    ctx.beginPath();
    ctx.arc(p.x, p.y, radius, 0, Math.PI * 2);
    ctx.fillStyle = color;
    ctx.fill();

    if (label) {
      ctx.fillStyle = "#fff";
      ctx.font = `750 ${Math.max(8.5, radius * 1.15)}px ${FONT}`;
      ctx.textAlign = "center";
      ctx.textBaseline = "middle";
      ctx.fillText(label, p.x, p.y + 0.5);
    }
    ctx.restore();
  }

  /**
   * Draw Stanley vehicle where state.(x, y) is REAR axle and state.(fx, fy) is FRONT axle.
   */
  function drawStanleyVehicle(ctx, view, state, steerRad = 0.0, options = {}) {
    const ghost = Boolean(options.ghost);
    const c = Math.cos(state.yaw);
    const s = Math.sin(state.yaw);
    // Body center is midpoint between rear axle (0,0 local) and front axle (L,0 local) -> (L/2, 0)
    const cxBody = state.x + (P.L / 2) * c;
    const cyBody = state.y + (P.L / 2) * s;

    const toScreenFromRear = (lx, ly) => {
      const wx = state.x + lx * c - ly * s;
      const wy = state.y + lx * s + ly * c;
      return view.toPt([wx, wy]);
    };

    ctx.save();
    ctx.globalAlpha = ghost ? 0.28 : 1.0;

    const rearOverhang = 0.5;
    const frontOverhang = 0.5;
    const hw = P.WIDTH / 2;
    const corners = [
      toScreenFromRear(-rearOverhang, hw),
      toScreenFromRear(P.L + frontOverhang, hw),
      toScreenFromRear(P.L + frontOverhang, -hw),
      toScreenFromRear(-rearOverhang, -hw),
    ];
    ctx.beginPath();
    corners.forEach((pt, idx) => {
      if (idx === 0) ctx.moveTo(pt.x, pt.y);
      else ctx.lineTo(pt.x, pt.y);
    });
    ctx.closePath();
    ctx.fillStyle = C.bodyFill;
    ctx.fill();
    ctx.strokeStyle = C.bodyStroke;
    ctx.lineWidth = ghost ? 1.3 : 2;
    ctx.stroke();

    // Spine R -> F
    const rearP = view.toPt([state.x, state.y]);
    const frontP = view.toPt([state.fx, state.fy]);
    ctx.strokeStyle = "rgba(15, 118, 110, 0.65)";
    ctx.lineWidth = 2.2;
    ctx.beginPath();
    ctx.moveTo(rearP.x, rearP.y);
    ctx.lineTo(frontP.x, frontP.y);
    ctx.stroke();

    // Four wheels
    const drawWheel = (lx, ly, wAng, fill) => {
      const wc = Math.cos(state.yaw + wAng);
      const ws = Math.sin(state.yaw + wAng);
      const wCenter = [state.x + lx * c - ly * s, state.y + lx * s + ly * c];
      const wCorners = [
        [-P.WHEEL_LEN / 2, P.WHEEL_WIDTH / 2],
        [P.WHEEL_LEN / 2, P.WHEEL_WIDTH / 2],
        [P.WHEEL_LEN / 2, -P.WHEEL_WIDTH / 2],
        [-P.WHEEL_LEN / 2, -P.WHEEL_WIDTH / 2],
      ].map(([wx, wy]) => view.toPt([wCenter[0] + wx * wc - wy * ws, wCenter[1] + wx * ws + wy * wc]));
      ctx.beginPath();
      wCorners.forEach((pt, idx) => {
        if (idx === 0) ctx.moveTo(pt.x, pt.y);
        else ctx.lineTo(pt.x, pt.y);
      });
      ctx.closePath();
      ctx.fillStyle = fill;
      ctx.fill();
    };

    const track = P.WIDTH * 0.42;
    drawWheel(0, track, 0, C.wheelRear);
    drawWheel(0, -track, 0, C.wheelRear);
    drawWheel(P.L, track, steerRad, C.wheelFront);
    drawWheel(P.L, -track, steerRad, C.wheelFront);

    ctx.restore();

    if (!ghost) {
      const showLabels = view.scale > 30;
      if (options.showRearMarker !== false) {
        drawMarker(ctx, view, [state.x, state.y], C.rear, showLabels ? 6.5 : 4, showLabels ? "R" : "");
      }
      drawMarker(ctx, view, [state.fx, state.fy], C.front, showLabels ? 7.5 : 4.8, showLabels ? "F" : "");
    }
    return { cxBody, cyBody };
  }

  /* ---------- Scene Renderers ---------- */

  function drawOverview(ctx, region) {
    const defRun = DATA.chapter6_experiments.by_k[1];
    const view = createWorldView(region, { xMin: -2.0, xMax: 57.0, yMin: -3.8, yMax: 6.2 }, {
      left: 34,
      right: 16,
      top: 14,
      bottom: 26,
    });
    drawWorldGrid(ctx, view, 10, 2);
    drawReferencePath(ctx, view);
    drawPolylineWorld(ctx, view, defRun.front_trace, { color: C.traj, width: 3, halo: true });

    const sample = DATA.chapter5_closed_loop.steps[10];
    drawStanleyVehicle(ctx, view, sample.before, sample.delta, { showRearMarker: false });
  }

  function drawChapter1(ctx, region, state) {
    const poseItem = DATA.chapter1_poses.find((p) => p.key === state.poseKey) || DATA.chapter1_poses[0];
    const st = poseItem.state;
    const cxCenter = (st.x + st.fx) / 2;
    const cyCenter = (st.y + st.fy) / 2;

    const view = createWorldView(region, {
      xMin: cxCenter - 4.8,
      xMax: cxCenter + 5.8,
      yMin: Math.min(-2.8, cyCenter - 3.0),
      yMax: Math.max(2.6, cyCenter + 3.2),
    });
    drawWorldGrid(ctx, view, 2, 1);
    drawReferencePath(ctx, view);

    // Rear projection P_r (muted dashed)
    const rScreen = view.toPt([st.x, st.y]);
    const prScreen = view.toPt(poseItem.rear_proj);
    ctx.save();
    ctx.strokeStyle = "rgba(100, 116, 139, 0.55)";
    ctx.lineWidth = 1.8;
    ctx.setLineDash([4, 4]);
    ctx.beginPath();
    ctx.moveTo(rScreen.x, rScreen.y);
    ctx.lineTo(prScreen.x, prScreen.y);
    ctx.stroke();
    ctx.restore();
    drawMarker(ctx, view, poseItem.rear_proj, C.rear, 6, "");

    // Front projection P_f + path tangent arrow cyaw
    const fScreen = view.toPt([st.fx, st.fy]);
    const pfScreen = view.toPt(poseItem.front_proj);
    ctx.save();
    ctx.strokeStyle = C.crosstrack;
    ctx.lineWidth = 2.4;
    ctx.setLineDash([5, 4]);
    ctx.beginPath();
    ctx.moveTo(pfScreen.x, pfScreen.y);
    ctx.lineTo(fScreen.x, fScreen.y);
    ctx.stroke();
    ctx.restore();

    const cyawRad = (poseItem.front_cyaw_deg * Math.PI) / 180;
    const tanEnd = view.toPt([
      poseItem.front_proj[0] + 2.2 * Math.cos(cyawRad),
      poseItem.front_proj[1] + 2.2 * Math.sin(cyawRad),
    ]);
    drawArrowScreen(ctx, pfScreen, tanEnd, C.heading, 2.8);
    drawMarker(ctx, view, poseItem.front_proj, C.heading, 6.5, "");

    // Front wheel velocity ray (yaw + delta)
    const steerWorld = st.yaw + poseItem.delta;
    const velEnd = view.toPt([st.fx + 2.3 * Math.cos(steerWorld), st.fy + 2.3 * Math.sin(steerWorld)]);
    drawArrowScreen(ctx, fScreen, velEnd, C.steer, 2.8, [6, 4]);

    drawStanleyVehicle(ctx, view, st, poseItem.delta);

    drawPill(ctx, prScreen.x - 24, prScreen.y - 22, `后轴投影 (${poseItem.rear_proj[0].toFixed(1)}, ${poseItem.rear_proj[1].toFixed(1)})`, {
      color: C.inkSoft,
    });
    drawPill(ctx, pfScreen.x + 28, pfScreen.y - 24, `前轴最近点切线 ${poseItem.front_cyaw_deg.toFixed(1)}°`, {
      color: C.heading,
      border: "rgba(29,78,216,0.4)",
      bg: "#eff6ff",
    });
    drawPill(ctx, velEnd.x - 10, velEnd.y + 24, "前轴速度方向 yaw + δ", {
      color: C.steer,
      border: "rgba(109,40,217,0.4)",
      bg: "#f5f3ff",
    });
  }

  function drawChapter2(ctx, region, state) {
    const item = DATA.chapter2_poses.find((p) => p.key === state.poseKey) || DATA.chapter2_poses[3];
    const st = item.state;
    const view = createWorldView(region, { xMin: -0.5, xMax: 8.5, yMin: -3.2, yMax: 2.2 });
    drawWorldGrid(ctx, view, 1, 1);
    drawReferencePath(ctx, view);

    const fScreen = view.toPt([st.fx, st.fy]);
    const pfScreen = view.toPt(item.proj);

    // Cross-track error vector Pf -> F
    if (Math.abs(item.e) > 0.02) {
      drawArrowScreen(ctx, pfScreen, fScreen, C.crosstrack, 2.8);
    }

    // Path tangent ray at front axle for visual angle comparison
    const tanRefEnd = view.toPt([st.fx + 2.6, st.fy]);
    drawArrowScreen(ctx, fScreen, tanRefEnd, C.heading, 2.4, [5, 4]);

    // Vehicle heading ray at front axle
    const yawEnd = view.toPt([st.fx + 2.6 * Math.cos(st.yaw), st.fy + 2.6 * Math.sin(st.yaw)]);
    drawArrowScreen(ctx, fScreen, yawEnd, C.front, 2.6);

    drawMarker(ctx, view, item.proj, C.heading, 6);
    drawStanleyVehicle(ctx, view, st, item.delta);

    if (Math.abs(item.e) > 0.02) {
      drawPill(
        ctx,
        pfScreen.x - 92,
        (pfScreen.y + fScreen.y) / 2 - 4,
        `e = ${item.e >= 0 ? "+" : ""}${item.e.toFixed(2)} m`,
        { color: "#92400e", border: "rgba(217,119,6,0.45)", bg: "#fffbeb" }
      );
    }

    drawPill(
      ctx,
      tanRefEnd.x + 28,
      tanRefEnd.y - 16,
      `θ_e = ${item.theta_e_deg >= 0 ? "+" : ""}${item.theta_e_deg.toFixed(1)}°`,
      { color: C.heading, border: "rgba(29,78,216,0.4)", bg: "#eff6ff" }
    );
  }

  function drawChapter3(ctx, region, state) {
    const ch3 = DATA.chapter3_heading;

    if (state.viewMode === "decompose") {
      const sp = ch3.static_pose;
      const st = sp.state;
      const view = createWorldView(region, { xMin: 21.0, xMax: 30.5, yMin: -0.6, yMax: 5.4 });
      drawWorldGrid(ctx, view, 2, 1);
      drawReferencePath(ctx, view);

      const pfScreen = view.toPt(sp.proj);
      const fScreen = view.toPt([st.fx, st.fy]);
      const tanEnd = view.toPt([sp.proj[0] + 2.5 * Math.cos(sp.cyaw), sp.proj[1] + 2.5 * Math.sin(sp.cyaw)]);
      drawArrowScreen(ctx, pfScreen, tanEnd, C.heading, 2.8);

      // Parallel wheel direction at F when delta = theta_e
      const wheelEnd = view.toPt([st.fx + 2.5 * Math.cos(sp.cyaw), st.fy + 2.5 * Math.sin(sp.cyaw)]);
      drawArrowScreen(ctx, fScreen, wheelEnd, C.heading, 2.8, [6, 4]);

      drawStanleyVehicle(ctx, view, st, sp.theta_e);
      drawPill(ctx, tanEnd.x - 10, tanEnd.y - 20, `路径切线 cyaw = +${sp.cyaw_deg.toFixed(1)}°`, {
        color: C.heading,
        bg: "#eff6ff",
      });
      drawPill(
        ctx,
        wheelEnd.x + 20,
        wheelEnd.y + 18,
        `δ = θ_e = +${sp.theta_e_deg.toFixed(1)}° → 前轮平行于切线`,
        { color: C.heading, border: "rgba(29,78,216,0.45)", bg: "#eff6ff" }
      );
      return;
    }

    // Ablation trajectory comparison
    const view = createWorldView(region, { xMin: -1.0, xMax: 42.0, yMin: -3.6, yMax: 5.8 });
    drawWorldGrid(ctx, view, 5, 2);
    drawReferencePath(ctx, view);

    drawPolylineWorld(ctx, view, ch3.ablations.heading_only, {
      color: C.heading,
      width: 2.6,
      dash: [6, 5],
    });
    drawPolylineWorld(ctx, view, ch3.ablations.crosstrack_only, {
      color: C.danger,
      width: 2.6,
    });
    drawPolylineWorld(ctx, view, ch3.ablations.full, {
      color: C.traj,
      width: 3.4,
      halo: true,
    });

    const pH = view.toPt(ch3.ablations.heading_only[42]);
    drawPill(ctx, pH.x + 24, pH.y + 18, "只用 θ_e：平行偏在路旁回不去", {
      color: C.heading,
      bg: "#eff6ff",
    });
    const pC = view.toPt(ch3.ablations.crosstrack_only[35]);
    drawPill(ctx, pC.x + 10, pC.y - 20, "只用 θ_d：冲穿路径持续振荡", {
      color: C.danger,
      bg: "#fff1f0",
    });
  }

  function drawChapter4(ctx, region, state) {
    const ch4 = DATA.chapter4_crosstrack;
    const rec =
      ch4.records.find((r) => Math.abs(r.k - state.k) < 1e-6 && Math.abs(r.v - state.v) < 1e-3) ||
      ch4.records[5];

    const view = createWorldView(region, { xMin: 0.2, xMax: 10.6, yMin: -2.8, yMax: 1.8 });
    drawWorldGrid(ctx, view, 2, 1);
    drawReferencePath(ctx, view);

    const st = ch4.base_state;
    const fScreen = view.toPt([st.fx, st.fy]);
    const pfScreen = view.toPt(ch4.proj);

    // Normal segment Pf -> F (e = +1.50 m)
    drawArrowScreen(ctx, pfScreen, fScreen, C.crosstrack, 2.5);

    // Right triangle visualization: base proportional to v, height proportional to k*e
    const triScale = 0.55;
    const baseLen = Math.max(0.15, rec.v * triScale);
    const heightLen = rec.ke * triScale;
    const cornerX = st.fx + baseLen;
    const cornerY = st.fy;
    const tipX = cornerX;
    const tipY = st.fy + heightLen;

    const cScreen = view.toPt([cornerX, cornerY]);
    const tScreen = view.toPt([tipX, tipY]);

    ctx.save();
    ctx.fillStyle = "rgba(109, 40, 217, 0.08)";
    ctx.beginPath();
    ctx.moveTo(fScreen.x, fScreen.y);
    ctx.lineTo(cScreen.x, cScreen.y);
    ctx.lineTo(tScreen.x, tScreen.y);
    ctx.closePath();
    ctx.fill();

    ctx.strokeStyle = C.inkSoft;
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.moveTo(fScreen.x, fScreen.y);
    ctx.lineTo(cScreen.x, cScreen.y);
    ctx.stroke();

    ctx.strokeStyle = C.crosstrack;
    ctx.beginPath();
    ctx.moveTo(cScreen.x, cScreen.y);
    ctx.lineTo(tScreen.x, tScreen.y);
    ctx.stroke();
    ctx.restore();

    const rayEnd = view.toPt([
      st.fx + 3.0 * Math.cos(rec.theta_d),
      st.fy + 3.0 * Math.sin(rec.theta_d),
    ]);
    drawArrowScreen(ctx, fScreen, rayEnd, C.steer, 2.8);

    const clipRad = (rec.clipped_deg * Math.PI) / 180;
    drawStanleyVehicle(ctx, view, st, clipRad);

    drawPill(ctx, pfScreen.x - 86, (pfScreen.y + fScreen.y) / 2, "e = +1.50 m", {
      color: "#92400e",
      border: "rgba(217,119,6,0.45)",
      bg: "#fffbeb",
    });
    drawPill(
      ctx,
      Math.max(fScreen.x + 82, (fScreen.x + cScreen.x) / 2 + 14),
      fScreen.y + 22,
      `纵向 v = ${rec.v.toFixed(2)} m/s`,
      { color: C.ink }
    );
    drawPill(ctx, cScreen.x + 56, (cScreen.y + tScreen.y) / 2, `k·e = ${rec.ke.toFixed(2)}`, {
      color: "#92400e",
      bg: "#fffbeb",
    });
    drawPill(
      ctx,
      rayEnd.x + 18,
      rayEnd.y - 16,
      `θ_d = +${rec.theta_d_deg.toFixed(2)}°${rec.clipped ? "（限幅 30°）" : ""}`,
      { color: C.steer, border: "rgba(109,40,217,0.45)", bg: "#f5f3ff" }
    );
  }

  function drawChapter5(ctx, region, state) {
    const steps = DATA.chapter5_closed_loop.steps;
    const idx = Math.min(state.stepIndex, steps.length - 1);
    const cur = steps[idx];
    const carPose = state.microPhase === 4 ? cur.after : cur.before;

    const bounds = state.fullOverview
      ? { xMin: -2.0, xMax: 57.0, yMin: -3.8, yMax: 6.2 }
      : {
          xMin: Math.max(-1.8, carPose.fx - 5.2),
          xMax: Math.max(10.0, carPose.fx + 6.8),
          yMin: Math.min(-3.4, carPose.fy - 2.6),
          yMax: Math.max(2.6, carPose.fy + 3.0),
        };

    const view = createWorldView(region, bounds);
    drawWorldGrid(ctx, view, state.fullOverview ? 10 : 2, state.fullOverview ? 2 : 1);
    drawReferencePath(ctx, view);

    const past = steps.slice(0, idx + 1).map((s) => [s.before.fx, s.before.fy]);
    if (state.microPhase === 4) past.push([cur.after.fx, cur.after.fy]);
    drawPolylineWorld(ctx, view, past, { color: C.traj, width: 3.2, halo: true });

    const fScreen = view.toPt([cur.before.fx, cur.before.fy]);
    const pfScreen = view.toPt(cur.target_point);

    if (state.microPhase >= 1) {
      drawMarker(ctx, view, cur.target_point, C.heading, state.fullOverview ? 4.5 : 6.5);
      if (!state.fullOverview) {
        drawArrowScreen(ctx, pfScreen, fScreen, C.crosstrack, 2.2, [4, 3]);
      }
    }

    if (!state.fullOverview && state.microPhase >= 2) {
      const tanEnd = view.toPt([
        cur.target_point[0] + 2.2 * Math.cos(cur.cyaw),
        cur.target_point[1] + 2.2 * Math.sin(cur.cyaw),
      ]);
      drawArrowScreen(ctx, pfScreen, tanEnd, C.heading, 2.6);
    }

    if (!state.fullOverview && state.microPhase >= 4) {
      const steerDir = cur.before.yaw + cur.delta;
      const steerEnd = view.toPt([
        cur.before.fx + 2.3 * Math.cos(steerDir),
        cur.before.fy + 2.3 * Math.sin(steerDir),
      ]);
      drawArrowScreen(ctx, fScreen, steerEnd, C.steer, 2.8);
    }

    if (state.microPhase === 4) {
      drawStanleyVehicle(ctx, view, cur.before, cur.delta, { ghost: true });
    }
    const wheelSteer =
      state.microPhase === 2
        ? cur.theta_e
        : state.microPhase === 3
          ? cur.theta_d
          : state.microPhase === 4
            ? cur.delta
            : 0.0;
    drawStanleyVehicle(ctx, view, carPose, wheelSteer);

    drawPill(
      ctx,
      view.left + view.width / 2,
      view.top + 18,
      `t = ${cur.t.toFixed(1)} s · θ_e = ${cur.theta_e_deg >= 0 ? "+" : ""}${cur.theta_e_deg.toFixed(1)}° · θ_d = ${cur.theta_d_deg >= 0 ? "+" : ""}${cur.theta_d_deg.toFixed(1)}° → δ = ${cur.delta_deg >= 0 ? "+" : ""}${cur.delta_deg.toFixed(1)}°${cur.clipped ? "（限幅）" : ""}`,
      { color: C.ink, bg: "rgba(255,255,255,0.95)" }
    );
  }

  function drawMiniSeriesPane(ctx, box, runs, field, yRange, title, revealed, focusKey, colors, limitLine) {
    const xMin = -1.0;
    const xMax = 56.5;
    const toX = (wx) => box.x + ((wx - xMin) / (xMax - xMin)) * box.w;
    const toY = (val) => box.y + ((yRange - val) / (2 * yRange)) * box.h;

    ctx.save();
    ctx.fillStyle = "#fbfdff";
    ctx.fillRect(box.x, box.y, box.w, box.h);
    ctx.strokeStyle = "#d8e2ee";
    ctx.lineWidth = 1;
    ctx.strokeRect(box.x + 0.5, box.y + 0.5, box.w - 1, box.h - 1);

    const zeroY = toY(0);
    ctx.strokeStyle = "#cbd5e1";
    ctx.setLineDash([4, 4]);
    ctx.beginPath();
    ctx.moveTo(box.x, zeroY);
    ctx.lineTo(box.x + box.w, zeroY);
    ctx.stroke();

    if (limitLine) {
      ctx.strokeStyle = "rgba(180, 35, 24, 0.28)";
      for (const lv of [limitLine, -limitLine]) {
        const ly = toY(lv);
        ctx.beginPath();
        ctx.moveTo(box.x, ly);
        ctx.lineTo(box.x + box.w, ly);
        ctx.stroke();
      }
    }
    ctx.setLineDash([]);

    ctx.fillStyle = C.inkSoft;
    ctx.font = `600 10.5px ${FONT}`;
    ctx.textAlign = "left";
    ctx.textBaseline = "bottom";
    ctx.fillText(title, box.x + 2, box.y - 5);

    ctx.fillStyle = C.muted;
    ctx.font = `500 9.5px ${MONO}`;
    ctx.textAlign = "right";
    ctx.textBaseline = "alphabetic";
    for (const tick of [yRange, 0, -yRange]) {
      ctx.fillText(`${tick > 0 ? "+" : ""}${tick}`, box.x - 6, toY(tick) + 3);
    }

    ctx.beginPath();
    ctx.rect(box.x, box.y, box.w, box.h);
    ctx.clip();

    runs.forEach((run, idx) => {
      if (!revealed && !run.is_default) return;
      const focused = focusKey === run.key;
      const pts = run[field];
      ctx.beginPath();
      pts.forEach((pt, i) => {
        const px = toX(pt[0]);
        const py = toY(pt[1]);
        if (i === 0) ctx.moveTo(px, py);
        else ctx.lineTo(px, py);
      });
      ctx.strokeStyle = colors[idx];
      ctx.globalAlpha = focused ? 1.0 : 0.55;
      ctx.lineWidth = focused ? 2.4 : 1.5;
      ctx.stroke();
    });
    ctx.restore();
  }

  function drawChapter6(ctx, region, state) {
    const isSpeed = state.expGroup === "speed";
    const runs = isSpeed ? DATA.chapter6_experiments.by_speed : DATA.chapter6_experiments.by_k;
    const revealed = isSpeed || state.prediction !== null;
    const colors = [C.warn, C.traj, C.danger];

    const topH = Math.round(region.h * 0.45);
    const remH = region.h - topH;
    const chartH = Math.floor((remH - 56) / 2);

    const worldView = createWorldView(
      { x: region.x, y: region.y, w: region.w, h: topH },
      { xMin: -1.0, xMax: 56.5, yMin: -3.6, yMax: 5.8 },
      { left: 42, right: 18, top: 12, bottom: 22 }
    );
    drawWorldGrid(ctx, worldView, 10, 2);
    drawReferencePath(ctx, worldView);

    runs.forEach((run, idx) => {
      if (!revealed && !run.is_default) return;
      const focused = state.focusKey === run.key;
      drawPolylineWorld(ctx, worldView, run.front_trace, {
        color: colors[idx],
        width: focused ? 3.4 : 2.1,
        alpha: focused ? 1.0 : 0.6,
        halo: focused,
      });
    });

    if (!revealed) {
      drawPill(
        ctx,
        worldView.left + worldView.width * 0.5,
        worldView.top + 20,
        "当前显示仓库默认 k = 0.50；完成右侧预测后揭晓 k = 0.15 与 k = 10.0 对照",
        { color: "#92400e", border: "rgba(217,119,6,0.45)", bg: "#fffbeb" }
      );
    }

    const midBox = {
      x: worldView.left,
      y: region.y + topH + 22,
      w: worldView.width,
      h: chartH,
    };
    const botBox = {
      x: worldView.left,
      y: midBox.y + chartH + 26,
      w: worldView.width,
      h: chartH,
    };

    drawMiniSeriesPane(
      ctx,
      midBox,
      runs,
      "e_profile",
      3.0,
      "前轴横向误差 e(x) [m]",
      revealed,
      state.focusKey,
      colors,
      null
    );
    drawMiniSeriesPane(
      ctx,
      botBox,
      runs,
      "delta_deg_profile",
      35,
      "前轮转向角 δ(x) [°]（红虚线为 ±30° 限幅）",
      revealed,
      state.focusKey,
      colors,
      30
    );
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

  window.StanleyDraw = {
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
