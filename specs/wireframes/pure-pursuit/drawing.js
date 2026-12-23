/* Continuous 2D world, vehicle geometry, and chart helpers for Pure Pursuit wireframe. */
(() => {
  "use strict";

  const DATA = window.PURE_PURSUIT_WIREFRAME;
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
    shortRun: "#b42318",
    longRun: "#c2410c",
    arc: "#6d28d9",
    oldArc: "#94a3b8",
    rear: "#1d4ed8",
    nearest: "#d97706",
    target: "#047857",
    bodyFill: "rgba(37, 99, 235, 0.13)",
    bodyStroke: "#1d4ed8",
    wheelRear: "#334155",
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
    const m = Object.assign({ left: 42, right: 20, top: 20, bottom: 32 }, margins);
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
      ctx.fillText(`${gx}m`, view.toX(gx), top + height + 7);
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
    roundRectPath(ctx, x - width / 2, y - height / 2, width, height, height / 2);
    ctx.fillStyle = options.bg || "rgba(255, 255, 255, 0.95)";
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

  function drawReferencePath(ctx, view, showWaypoints = false) {
    // Soft road ribbon
    drawPolylineWorld(ctx, view, DATA.reference_path, {
      color: "rgba(148, 163, 184, 0.22)",
      width: Math.max(8, view.scale * 0.7),
    });
    drawPolylineWorld(ctx, view, DATA.reference_path, {
      color: C.refPath,
      width: 2.2,
      dash: [7, 5],
    });

    if (showWaypoints) {
      ctx.save();
      ctx.beginPath();
      ctx.rect(view.left, view.top, view.width, view.height);
      ctx.clip();
      ctx.fillStyle = "rgba(100, 116, 139, 0.55)";
      for (const pt of DATA.reference_path) {
        if (pt[0] < view.bounds.xMin - 0.5 || pt[0] > view.bounds.xMax + 0.5) continue;
        const p = view.toPt(pt);
        ctx.beginPath();
        ctx.arc(p.x, p.y, 2.4, 0, Math.PI * 2);
        ctx.fill();
      }
      ctx.restore();
    }
  }

  function drawPointMarker(ctx, view, pt, color, radius = 5.5, label = "") {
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
      ctx.fillStyle = "#ffffff";
      ctx.font = `750 ${Math.max(8, radius * 1.15)}px ${FONT}`;
      ctx.textAlign = "center";
      ctx.textBaseline = "middle";
      ctx.fillText(label, p.x, p.y + 0.5);
    }
    ctx.restore();
  }

  function drawVehicle(ctx, view, state, steerRad = 0.0, options = {}) {
    const ghost = Boolean(options.ghost);
    const showWB = Boolean(options.showWB);
    const alpha = ghost ? 0.3 : 1.0;
    const c = Math.cos(state.yaw);
    const s = Math.sin(state.yaw);

    const toScreen = (lx, ly) => {
      const wx = state.x + lx * c - ly * s;
      const wy = state.y + lx * s + ly * c;
      return view.toPt([wx, wy]);
    };

    ctx.save();
    ctx.globalAlpha = alpha;

    // Chassis rectangle
    const hl = P.LENGTH / 2;
    const hw = P.WIDTH / 2;
    const corners = [
      toScreen(-hl, hw),
      toScreen(hl, hw),
      toScreen(hl, -hw),
      toScreen(-hl, -hw),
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
    ctx.lineWidth = ghost ? 1.4 : 2;
    ctx.stroke();

    // Bicycle spine from rear axle (-WB/2, 0) to front axle (+WB/2, 0)
    const rearPt = toScreen(-P.WB / 2, 0);
    const frontPt = toScreen(P.WB / 2, 0);
    ctx.strokeStyle = showWB ? "#0f766e" : "rgba(29, 78, 216, 0.55)";
    ctx.lineWidth = showWB ? 2.8 : 1.8;
    ctx.beginPath();
    ctx.moveTo(rearPt.x, rearPt.y);
    ctx.lineTo(frontPt.x, frontPt.y);
    ctx.stroke();

    // Four wheels
    const drawWheel = (ax, ay, wheelAngle, fill) => {
      const wc = Math.cos(state.yaw + wheelAngle);
      const ws = Math.sin(state.yaw + wheelAngle);
      const centerW = [state.x + ax * c - ay * s, state.y + ax * s + ay * c];
      const wCorners = [
        [-P.WHEEL_LEN / 2, P.WHEEL_WIDTH / 2],
        [P.WHEEL_LEN / 2, P.WHEEL_WIDTH / 2],
        [P.WHEEL_LEN / 2, -P.WHEEL_WIDTH / 2],
        [-P.WHEEL_LEN / 2, -P.WHEEL_WIDTH / 2],
      ].map(([wx, wy]) => view.toPt([centerW[0] + wx * wc - wy * ws, centerW[1] + wx * ws + wy * wc]));

      ctx.beginPath();
      wCorners.forEach((pt, idx) => {
        if (idx === 0) ctx.moveTo(pt.x, pt.y);
        else ctx.lineTo(pt.x, pt.y);
      });
      ctx.closePath();
      ctx.fillStyle = fill;
      ctx.fill();
    };

    const wheelTrack = P.WIDTH * 0.42;
    drawWheel(-P.WB / 2, wheelTrack, 0, C.wheelRear);
    drawWheel(-P.WB / 2, -wheelTrack, 0, C.wheelRear);
    drawWheel(P.WB / 2, wheelTrack, steerRad, C.wheelFront);
    drawWheel(P.WB / 2, -wheelTrack, steerRad, C.wheelFront);

    // Heading arrow at front axle
    const headTip = toScreen(P.WB / 2 + 0.75, 0);
    ctx.strokeStyle = C.bodyStroke;
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.moveTo(frontPt.x, frontPt.y);
    ctx.lineTo(headTip.x, headTip.y);
    ctx.stroke();

    ctx.restore();

    if (!ghost) {
      drawPointMarker(ctx, view, [state.rear_x, state.rear_y], C.rear, Math.min(7.5, Math.max(4.5, view.scale * 0.12)), view.scale > 35 ? "R" : "");
    }
  }

  function drawAngleArc(ctx, centerScreen, rPx, screenAngleA, screenAngleB, color, label) {
    ctx.save();
    ctx.strokeStyle = color;
    ctx.fillStyle = color;
    ctx.lineWidth = 2;
    ctx.beginPath();
    // In screen coordinates y points down, so positive math angle is counterclockwise (anticlockwise=true)
    const anti = screenAngleB < screenAngleA;
    ctx.arc(centerScreen.x, centerScreen.y, rPx, screenAngleA, screenAngleB, anti);
    ctx.stroke();

    const mid = (screenAngleA + screenAngleB) / 2;
    if (label) {
      drawPill(
        ctx,
        centerScreen.x + Math.cos(mid) * (rPx + 20),
        centerScreen.y + Math.sin(mid) * (rPx + 14),
        label,
        { color, border: "rgba(109, 40, 217, 0.35)", bg: "rgba(255,255,255,0.95)" }
      );
    }
    ctx.restore();
  }

  /* ---------- Scene Renderers ---------- */

  function drawOverview(ctx, region) {
    const view = createWorldView(region, { xMin: -2.0, xMax: 41.0, yMin: -3.5, yMax: 5.5 }, {
      left: 34,
      right: 16,
      top: 14,
      bottom: 26,
    });
    drawWorldGrid(ctx, view, 10, 2);
    drawReferencePath(ctx, view, false);
    drawPolylineWorld(ctx, view, DATA.chapter1.closed_loop_rear, { color: C.traj, width: 3, halo: true });

    const sampleStep = DATA.chapter5_closed_loop.steps[16];
    drawPolylineWorld(ctx, view, sampleStep.arc.points, { color: C.arc, width: 2.2, dash: [5, 4] });
    drawPointMarker(ctx, view, sampleStep.target_point, C.target, 5.5);
    drawVehicle(ctx, view, sampleStep.before, sampleStep.delta);
  }

  function drawChapter1(ctx, region, state) {
    const ch1 = DATA.chapter1;
    const view = createWorldView(region, { xMin: -2.5, xMax: 41.0, yMin: -3.8, yMax: 6.2 });
    drawWorldGrid(ctx, view, 5, 2);
    drawReferencePath(ctx, view, false);

    if (state.activeMode === "open") {
      drawPolylineWorld(ctx, view, ch1.open_loop.zero, {
        color: C.oldArc,
        width: 2.6,
        dash: [6, 5],
      });
      drawPolylineWorld(ctx, view, ch1.open_loop.fixed_left, {
        color: C.shortRun,
        width: 2.6,
        dash: [6, 5],
      });
      const zPt = view.toPt([13.0, -1.2]);
      drawPill(ctx, zPt.x, zPt.y + 18, "固定 δ = 0°：一直偏在路旁", { color: C.inkSoft });
      const lPt = view.toPt(ch1.open_loop.fixed_left[34]);
      drawPill(ctx, lPt.x + 26, lPt.y - 14, "固定 δ = +8°：冲出路外", {
        color: C.shortRun,
        border: "rgba(180,35,24,0.4)",
      });
    } else if (state.activeMode === "closed") {
      drawPolylineWorld(ctx, view, ch1.closed_loop_rear, {
        color: C.traj,
        width: 3.4,
        halo: true,
      });
      const midStep = DATA.chapter5_closed_loop.steps[72];
      drawVehicle(ctx, view, midStep.before, midStep.delta, { ghost: true });
    }

    // Initial offset dimension at rear_x = 0
    const rScreen = view.toPt([0.0, -1.2]);
    const refScreen = view.toPt([0.0, 0.0]);
    ctx.save();
    ctx.strokeStyle = C.nearest;
    ctx.lineWidth = 1.8;
    ctx.setLineDash([4, 3]);
    ctx.beginPath();
    ctx.moveTo(rScreen.x, rScreen.y);
    ctx.lineTo(refScreen.x, refScreen.y);
    ctx.stroke();
    ctx.restore();

    drawVehicle(ctx, view, ch1.initial, state.activeMode === "closed" ? ch1.first_step.delta : 0.0);
    drawPill(ctx, rScreen.x + 48, (rScreen.y + refScreen.y) / 2 + 18, "初始偏差 -1.20 m", {
      color: "#92400e",
      border: "rgba(217,119,6,0.45)",
      bg: "#fffbeb",
    });
  }

  function drawChapter2(ctx, region, state) {
    const opt = DATA.chapter2_kinematics.find((o) => o.key === state.steerKey) || DATA.chapter2_kinematics[0];
    const frame = opt.frames[state.stepCount];
    const initState = opt.frames[0].state;

    const view = createWorldView(region, { xMin: -0.8, xMax: 5.3, yMin: -2.5, yMax: 0.9 });
    drawWorldGrid(ctx, view, 1, 1);
    drawReferencePath(ctx, view, true);

    if (state.stepCount > 0) {
      drawVehicle(ctx, view, initState, opt.steer_rad, { ghost: true });
      const centerPts = opt.frames.slice(0, state.stepCount + 1).map((f) => [f.state.x, f.state.y]);
      drawPolylineWorld(ctx, view, centerPts, { color: C.traj, width: 3, halo: true });
    }

    drawVehicle(ctx, view, frame.state, opt.steer_rad, { showWB: true });

    // Annotate WB = 2.9 m and current yaw
    const rearP = view.toPt([frame.state.rear_x, frame.state.rear_y]);
    const frontX = frame.state.x + (P.WB / 2) * Math.cos(frame.state.yaw);
    const frontY = frame.state.y + (P.WB / 2) * Math.sin(frame.state.yaw);
    const frontP = view.toPt([frontX, frontY]);
    drawPill(ctx, (rearP.x + frontP.x) / 2, (rearP.y + frontP.y) / 2 + 28, `轴距 WB = ${P.WB.toFixed(1)} m`, {
      color: "#0f766e",
      border: "rgba(15,118,110,0.4)",
    });

    const centerP = view.toPt([frame.state.x, frame.state.y]);
    drawPill(
      ctx,
      centerP.x,
      centerP.y - Math.max(38, view.scale * 0.62),
      `t = ${frame.t.toFixed(1)} s · yaw = ${frame.state.yaw_deg >= 0 ? "+" : ""}${frame.state.yaw_deg.toFixed(2)}° · Δy = ${frame.dy_center >= 0 ? "+" : ""}${frame.dy_center.toFixed(3)} m`,
      { color: C.ink, border: "rgba(29,78,216,0.4)", bg: "#eff6ff" }
    );
  }

  function drawChapter3(ctx, region, state) {
    const geo = DATA.chapter3_4_geometry;
    const pose = geo.pose;
    const view = createWorldView(region, { xMin: 0.0, xMax: 8.4, yMin: -2.5, yMax: 2.2 });
    drawWorldGrid(ctx, view, 1, 1);
    drawReferencePath(ctx, view, true);

    const rearScreen = view.toPt([pose.rear_x, pose.rear_y]);
    const nearScreen = view.toPt(geo.nearest.point);

    // Always mark Nearest Point N(2.0, 0.0)
    ctx.save();
    ctx.strokeStyle = "rgba(217, 119, 6, 0.65)";
    ctx.lineWidth = 2;
    ctx.setLineDash([5, 4]);
    ctx.beginPath();
    ctx.moveTo(rearScreen.x, rearScreen.y);
    ctx.lineTo(nearScreen.x, nearScreen.y);
    ctx.stroke();
    ctx.restore();
    drawPointMarker(ctx, view, geo.nearest.point, C.nearest, 7.5, "N");

    if (state.lookMode === "nearest") {
      drawVehicle(ctx, view, pose, P.MAX_STEER_RAD);
      drawAngleArc(ctx, rearScreen, 36, 0, -Math.PI / 2, C.shortRun, "α = +90.0°");
      drawPill(ctx, nearScreen.x, nearScreen.y - 22, "最近点 (2.0, 0.0)：正侧方猛打满舵！", {
        color: C.shortRun,
        border: "rgba(180,35,24,0.45)",
        bg: "#fff1f0",
      });
      return;
    }

    const preset = geo.presets.find((p) => p.key === state.lookMode) || geo.presets[1];
    const ldPx = preset.Ld * view.scale;

    // Look-ahead circle centered at rear axle
    ctx.save();
    ctx.beginPath();
    ctx.rect(view.left, view.top, view.width, view.height);
    ctx.clip();
    ctx.beginPath();
    ctx.arc(rearScreen.x, rearScreen.y, ldPx, 0, Math.PI * 2);
    ctx.strokeStyle = "rgba(15, 118, 110, 0.45)";
    ctx.fillStyle = "rgba(15, 118, 110, 0.04)";
    ctx.lineWidth = 1.8;
    ctx.setLineDash([6, 4]);
    ctx.fill();
    ctx.stroke();
    ctx.restore();

    // Sightline R -> T
    const tgtScreen = view.toPt(preset.target_point);
    ctx.save();
    ctx.strokeStyle = C.target;
    ctx.lineWidth = 2.8;
    ctx.beginPath();
    ctx.moveTo(rearScreen.x, rearScreen.y);
    ctx.lineTo(tgtScreen.x, tgtScreen.y);
    ctx.stroke();
    ctx.restore();

    // Heading ray
    const rayEnd = view.toPt([pose.rear_x + 4.8, pose.rear_y]);
    ctx.save();
    ctx.strokeStyle = "rgba(29, 78, 216, 0.5)";
    ctx.lineWidth = 1.8;
    ctx.setLineDash([4, 4]);
    ctx.beginPath();
    ctx.moveTo(rearScreen.x, rearScreen.y);
    ctx.lineTo(rayEnd.x, rayEnd.y);
    ctx.stroke();
    ctx.restore();

    drawAngleArc(ctx, rearScreen, 44, 0, -preset.alpha_rad, C.arc, `α = +${preset.alpha_deg.toFixed(1)}°`);
    drawVehicle(ctx, view, pose, preset.delta_rad);
    drawPointMarker(ctx, view, preset.target_point, C.target, 8, "T");

    drawPill(
      ctx,
      tgtScreen.x,
      tgtScreen.y - 22,
      `前视点 (${preset.target_point[0].toFixed(1)}, 0.0) · Ld = ${preset.Ld.toFixed(2)} m`,
      { color: "#047857", border: "rgba(4,120,87,0.45)", bg: "#ecfdf5" }
    );

    if (state.speedChoice !== null) {
      const sq = geo.speed_question;
      const fastScreen = view.toPt(sq.target_fast);
      drawPointMarker(ctx, view, sq.target_fast, C.arc, 7, "T'");
      drawPill(ctx, fastScreen.x + 28, fastScreen.y + 22, `v=8m/s → Ld=${sq.Ld_fast.toFixed(2)}m`, {
        color: C.arc,
        border: "rgba(109,40,217,0.45)",
        bg: "#f5f3ff",
      });
    }
  }

  function drawChapter4(ctx, region, state) {
    const geo = DATA.chapter3_4_geometry;
    const pose = geo.pose;
    const preset = geo.presets.find((p) => p.key === state.arcPreset) || geo.presets[1];

    const view = createWorldView(region, { xMin: 0.0, xMax: 8.4, yMin: -2.4, yMax: 2.5 });
    drawWorldGrid(ctx, view, 1, 1);
    drawReferencePath(ctx, view, true);

    const rearScreen = view.toPt([pose.rear_x, pose.rear_y]);
    const tgtScreen = view.toPt(preset.target_point);

    // Exact circular steering arc passing through R and T
    drawPolylineWorld(ctx, view, preset.arc.points, {
      color: C.arc,
      width: 3.4,
      dash: [7, 5],
      halo: true,
    });

    // Chord R -> T
    ctx.save();
    ctx.strokeStyle = C.target;
    ctx.lineWidth = 2.4;
    ctx.beginPath();
    ctx.moveTo(rearScreen.x, rearScreen.y);
    ctx.lineTo(tgtScreen.x, tgtScreen.y);
    ctx.stroke();

    // Tangent heading ray
    const rayEnd = view.toPt([pose.rear_x + 5.2, pose.rear_y]);
    ctx.strokeStyle = "rgba(29, 78, 216, 0.55)";
    ctx.lineWidth = 2;
    ctx.setLineDash([4, 4]);
    ctx.beginPath();
    ctx.moveTo(rearScreen.x, rearScreen.y);
    ctx.lineTo(rayEnd.x, rayEnd.y);
    ctx.stroke();
    ctx.restore();

    drawAngleArc(ctx, rearScreen, 46, 0, -preset.alpha_rad, C.arc, `α = +${preset.alpha_deg.toFixed(1)}°`);
    drawVehicle(ctx, view, pose, preset.delta_rad, { showWB: true });
    drawPointMarker(ctx, view, preset.target_point, C.target, 8, "T");

    const midArcPt = preset.arc.points[Math.floor(preset.arc.points.length * 0.72)];
    const midArcScreen = view.toPt(midArcPt);
    drawPill(
      ctx,
      midArcScreen.x + 34,
      midArcScreen.y + 28,
      `相切圆弧 R ≈ ${preset.arc.radius.toFixed(2)} m`,
      { color: C.arc, border: "rgba(109,40,217,0.45)", bg: "#f5f3ff" }
    );

    drawPill(
      ctx,
      tgtScreen.x,
      tgtScreen.y - 22,
      `Ld = ${preset.Ld.toFixed(2)} m → δ = +${preset.delta_deg.toFixed(1)}°${preset.clipped ? "（限幅）" : ""}`,
      { color: "#047857", border: "rgba(4,120,87,0.45)", bg: "#ecfdf5" }
    );
  }

  function drawChapter5(ctx, region, state) {
    const allSteps = DATA.chapter5_closed_loop.steps;
    const stepIdx = Math.min(state.stepIndex, allSteps.length - 1);
    const cur = allSteps[stepIdx];
    const prev = stepIdx > 0 ? allSteps[stepIdx - 1] : null;

    const fullView = state.fullOverview;
    const centerX = cur.before.rear_x;
    const bounds = fullView
      ? { xMin: -2.0, xMax: 41.0, yMin: -3.5, yMax: 5.5 }
      : {
          xMin: Math.max(-1.5, centerX - 3.2),
          xMax: Math.max(12.5, centerX + 9.2),
          yMin: -2.6,
          yMax: 4.8,
        };

    const view = createWorldView(region, bounds);
    drawWorldGrid(ctx, view, fullView ? 5 : 2, fullView ? 2 : 1);
    drawReferencePath(ctx, view, !fullView);

    // Past rear trajectory up to current pose
    const pastPts = allSteps.slice(0, stepIdx + 1).map((s) => [s.before.rear_x, s.before.rear_y]);
    if (state.microPhase === 3) {
      pastPts.push([cur.after.rear_x, cur.after.rear_y]);
    }
    drawPolylineWorld(ctx, view, pastPts, { color: C.traj, width: 3.2, halo: true });

    // Previous step's abandoned arc (faded slate dashed)
    if (prev) {
      drawPolylineWorld(ctx, view, prev.arc.points, {
        color: C.oldArc,
        width: 2.1,
        dash: [5, 5],
        alpha: 0.7,
      });
    }

    // Current step phase overlays
    const carPose = state.microPhase === 3 ? cur.after : cur.before;
    const carSteer = state.microPhase >= 2 ? cur.delta : prev ? prev.delta : 0.0;

    if (state.microPhase >= 1) {
      drawPointMarker(ctx, view, cur.nearest_point, C.nearest, 5.5, fullView ? "" : "N");
      drawPointMarker(ctx, view, cur.target_point, C.target, 7.5, fullView ? "" : "T");
      if (!fullView && state.microPhase === 1) {
        const rs = view.toPt([cur.before.rear_x, cur.before.rear_y]);
        ctx.save();
        ctx.beginPath();
        ctx.rect(view.left, view.top, view.width, view.height);
        ctx.clip();
        ctx.beginPath();
        ctx.arc(rs.x, rs.y, cur.Ld * view.scale, 0, Math.PI * 2);
        ctx.strokeStyle = "rgba(15, 118, 110, 0.4)";
        ctx.lineWidth = 1.6;
        ctx.setLineDash([5, 4]);
        ctx.stroke();
        ctx.restore();
      }
    }

    if (state.microPhase >= 2) {
      drawPolylineWorld(ctx, view, cur.arc.points, {
        color: C.arc,
        width: 3.0,
        dash: [6, 4],
        alpha: state.microPhase === 3 ? 0.55 : 1.0,
      });
    }

    if (state.microPhase === 3) {
      drawVehicle(ctx, view, cur.before, cur.delta, { ghost: true });
    }
    drawVehicle(ctx, view, carPose, carSteer);

    drawPill(
      ctx,
      view.left + view.width / 2,
      view.top + 18,
      `t = ${(state.microPhase === 3 ? cur.t + P.dt : cur.t).toFixed(1)} s · v = ${carPose.v.toFixed(2)} m/s · 横向误差 e = ${cur.cte >= 0 ? "+" : ""}${cur.cte.toFixed(2)} m`,
      { color: C.ink, bg: "rgba(255,255,255,0.94)" }
    );
  }

  function drawChapter6(ctx, region, state) {
    const runs =
      state.expGroup === "speed" ? DATA.chapter6_experiments.by_speed : DATA.chapter6_experiments.by_lfc;
    const revealed = state.expGroup === "speed" || state.prediction !== null;
    const colors = [C.shortRun, C.traj, C.longRun];

    const topH = Math.round(region.h * 0.6);
    const botH = region.h - topH;

    // Top pane: 2D trajectory comparison
    const worldView = createWorldView(
      { x: region.x, y: region.y, w: region.w, h: topH },
      { xMin: -1.5, xMax: 40.5, yMin: -4.8, yMax: 5.2 },
      { left: 42, right: 18, top: 14, bottom: 24 }
    );
    drawWorldGrid(ctx, worldView, 5, 2);
    drawReferencePath(ctx, worldView, false);

    runs.forEach((run, idx) => {
      if (!revealed && !run.is_default) return;
      const focused = state.focusKey === run.key;
      drawPolylineWorld(ctx, worldView, run.rear_trace, {
        color: colors[idx],
        width: focused ? 3.6 : 2.3,
        alpha: focused ? 1.0 : 0.65,
        halo: focused,
      });
    });

    if (revealed && state.expGroup === "lfc") {
      const oscPt = worldView.toPt([5.5, 2.7]);
      drawPill(ctx, oscPt.x, oscPt.y - 12, "0.8 m：直道过冲振荡", {
        color: C.shortRun,
        border: "rgba(180,35,24,0.4)",
        bg: "#fff1f0",
      });
      const cutPt = worldView.toPt([22.0, 2.7]);
      drawPill(ctx, cutPt.x, cutPt.y + 18, "6.5 m：弯顶向内切角", {
        color: C.longRun,
        border: "rgba(194,65,12,0.4)",
        bg: "#fff7ed",
      });
    } else if (!revealed) {
      drawPill(
        ctx,
        worldView.left + worldView.width * 0.52,
        worldView.top + 22,
        "当前仅显示默认 Lfc = 2.0 m；完成右侧预测后揭晓 0.8 m 与 6.5 m 对照轨迹",
        { color: "#92400e", border: "rgba(217,119,6,0.45)", bg: "#fffbeb" }
      );
    }

    // Bottom pane: Cross-track error e(x) chart aligned in x
    const chartLeft = worldView.left;
    const chartW = worldView.width;
    const chartTop = region.y + topH + 14;
    const chartH = Math.max(60, botH - 38);
    const eMax = 4.8;
    const toChartX = (wx) => chartLeft + ((wx - -1.5) / (40.5 - -1.5)) * chartW;
    const toChartY = (err) => chartTop + ((eMax - err) / (2 * eMax)) * chartH;

    ctx.save();
    ctx.fillStyle = "#fbfdff";
    ctx.fillRect(chartLeft, chartTop, chartW, chartH);
    ctx.strokeStyle = "#d8e2ee";
    ctx.lineWidth = 1;
    ctx.strokeRect(chartLeft + 0.5, chartTop + 0.5, chartW - 1, chartH - 1);

    // Zero-error horizontal reference line
    const zeroY = toChartY(0);
    ctx.strokeStyle = "#94a3b8";
    ctx.setLineDash([5, 4]);
    ctx.beginPath();
    ctx.moveTo(chartLeft, zeroY);
    ctx.lineTo(chartLeft + chartW, zeroY);
    ctx.stroke();
    ctx.setLineDash([]);

    ctx.fillStyle = C.muted;
    ctx.font = `600 10.5px ${FONT}`;
    ctx.textAlign = "left";
    ctx.fillText("横向偏差 e(x) [m]（0 为贴合参考线）", chartLeft + 8, chartTop + 13);

    ctx.font = `500 10px ${MONO}`;
    ctx.textAlign = "right";
    for (const val of [4, 0, -4]) {
      ctx.fillText(`${val > 0 ? "+" : ""}${val}`, chartLeft - 7, toChartY(val) + 3);
    }

    ctx.beginPath();
    ctx.rect(chartLeft, chartTop, chartW, chartH);
    ctx.clip();

    runs.forEach((run, idx) => {
      if (!revealed && !run.is_default) return;
      const focused = state.focusKey === run.key;
      ctx.beginPath();
      run.cte_profile.forEach((pt, i) => {
        const px = toChartX(pt[0]);
        const py = toChartY(pt[1]);
        if (i === 0) ctx.moveTo(px, py);
        else ctx.lineTo(px, py);
      });
      ctx.strokeStyle = colors[idx];
      ctx.globalAlpha = focused ? 1.0 : 0.62;
      ctx.lineWidth = focused ? 2.8 : 1.8;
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

  window.PurePursuitDraw = {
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
