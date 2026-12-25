/* Custom Canvas 2D visualizations for LQR Steering Control (`lqr_steer_basics`):
 * - Hero: 42.5m 7-waypoint CubicSpline2D closed-loop tracking + unit-circle inset
 * - Ch1: 4D Frenet error geometry [e, e_dot, th_e, th_e_dot] + A(v)/B(v) & -Kx bars
 * - Ch2: Interactive 4-candidate trajectory hit-test + quadratic cost stacked bars
 * - Ch3: solve_DARE 4x4 X_n heatmap & gain convergence + complex unit-circle poles
 * - Ch4: Feedforward (ff) + Feedback (fb) ablation + Ackermann curvature inset
 * - Ch5: 5-keyframe closed-loop spline run + synchronized ff(t)/fb(t)/delta(t) & e(t)
 * - Ch6: Q/R tuning & 25km/h actuator-saturation boundary (-> MPC preview)
 */
(() => {
  "use strict";

  const DATA = window.LQR_STEER_WIREFRAME;
  const FONT =
    '"Noto Sans SC", "PingFang SC", "Microsoft YaHei", "WenQuanYi Micro Hei", system-ui, sans-serif';
  const MONO = "ui-monospace, SFMono-Regular, Menlo, Consolas, monospace";

  const C = {
    ink: "#14213d",
    inkSoft: "#475569",
    muted: "#8692a4",
    grid: "#e7eef6",
    ref: "#dc2626",
    best: "#0f766e",
    tealSoft: "#e6f5f2",
    ff: "#d97706",
    fb: "#1d4ed8",
    warn: "#c2410c",
    purple: "#6d28d9",
    green: "#047857",
    red: "#b42318",
  };

  let ch2HitTargets = [];

  function prepareCanvas(canvas) {
    const dpr = window.devicePixelRatio || 1;
    const rect = canvas.getBoundingClientRect();
    const width = Math.max(320, Math.round(rect.width || 680));
    const height = Math.max(240, Math.round(rect.height || 480));
    if (
      canvas.width !== Math.round(width * dpr) ||
      canvas.height !== Math.round(height * dpr)
    ) {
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

  function createWorldView(region, bounds, margins = {}) {
    const m = Object.assign(
      { left: 38, right: 16, top: 16, bottom: 24 },
      margins
    );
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

  function createStretchView(region, bounds, margins = {}) {
    const m = Object.assign(
      { left: 42, right: 16, top: 16, bottom: 24 },
      margins
    );
    const left = region.x + m.left;
    const top = region.y + m.top;
    const width = Math.max(20, region.w - m.left - m.right);
    const height = Math.max(20, region.h - m.top - m.bottom);
    const scaleX = width / (bounds.xMax - bounds.xMin);
    const scaleY = height / (bounds.yMax - bounds.yMin);
    return {
      left,
      top,
      width,
      height,
      scaleX,
      scaleY,
      bounds,
      toX: (wx) => left + (wx - bounds.xMin) * scaleX,
      toY: (wy) => top + (bounds.yMax - wy) * scaleY,
      toPt: (pt) => ({
        x: left + (pt[0] - bounds.xMin) * scaleX,
        y: top + (bounds.yMax - pt[1]) * scaleY,
      }),
    };
  }

  function drawWorldGrid(ctx, view, stepX = 2, stepY = 2) {
    const { bounds, left, top, width, height } = view;
    ctx.save();
    ctx.fillStyle = "#fbfdff";
    ctx.fillRect(left, top, width, height);

    ctx.beginPath();
    ctx.rect(left, top, width, height);
    ctx.clip();

    for (
      let gx = Math.ceil(bounds.xMin / stepX) * stepX;
      gx <= bounds.xMax + 1e-6;
      gx += stepX
    ) {
      const px = view.toX(gx);
      ctx.strokeStyle = Math.abs(gx) < 1e-6 ? "#cbd5e1" : C.grid;
      ctx.lineWidth = Math.abs(gx) < 1e-6 ? 1.3 : 1;
      ctx.beginPath();
      ctx.moveTo(px, top);
      ctx.lineTo(px, top + height);
      ctx.stroke();
    }

    for (
      let gy = Math.ceil(bounds.yMin / stepY) * stepY;
      gy <= bounds.yMax + 1e-6;
      gy += stepY
    ) {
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
    for (
      let gx = Math.ceil(bounds.xMin / stepX) * stepX;
      gx <= bounds.xMax + 1e-6;
      gx += stepX
    ) {
      ctx.fillText(`${gx}m`, view.toX(gx), top + height + 5);
    }
    ctx.textAlign = "right";
    ctx.textBaseline = "middle";
    for (
      let gy = Math.ceil(bounds.yMin / stepY) * stepY;
      gy <= bounds.yMax + 1e-6;
      gy += stepY
    ) {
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
    const minX = options.minX ?? 8;
    const maxX = options.maxX ?? ctx.canvas.width / dpr - 8;
    const minY = options.minY ?? 8;
    const maxY = options.maxY ?? ctx.canvas.height / dpr - 8;
    const cx = Math.min(maxX - width / 2, Math.max(minX + width / 2, x));
    const cy = Math.min(maxY - height / 2, Math.max(minY + height / 2, y));

    roundRectPath(ctx, cx - width / 2, cy - height / 2, width, height, height / 2);
    ctx.fillStyle = options.bg || "rgba(255, 255, 255, 0.95)";
    ctx.fill();
    ctx.strokeStyle = options.border || "rgba(148, 163, 184, 0.55)";
    ctx.lineWidth = options.borderWidth || 1.1;
    ctx.stroke();
    ctx.fillStyle = options.color || C.ink;
    ctx.textAlign = "center";
    ctx.textBaseline = "middle";
    ctx.fillText(text, cx, cy + 0.5);
    ctx.restore();
    return { cx, cy, width, height };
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
      ctx.lineWidth = (options.width || 2.8) + 2.6;
      ctx.stroke();
    }

    ctx.beginPath();
    ctx.setLineDash(options.dash || []);
    pts.forEach((pt, idx) => {
      const p = view.toPt(pt);
      if (idx === 0) ctx.moveTo(p.x, p.y);
      else ctx.lineTo(p.x, p.y);
    });
    ctx.strokeStyle = options.color || C.best;
    ctx.globalAlpha = options.alpha ?? 1.0;
    ctx.lineWidth = options.width || 2.6;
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

    const head = Math.min(8.4, len * 0.44);
    ctx.setLineDash([]);
    ctx.beginPath();
    ctx.moveTo(bx, by);
    ctx.lineTo(
      bx - head * Math.cos(angle - Math.PI / 7),
      by - head * Math.sin(angle - Math.PI / 7)
    );
    ctx.lineTo(
      bx - head * Math.cos(angle + Math.PI / 7),
      by - head * Math.sin(angle + Math.PI / 7)
    );
    ctx.closePath();
    ctx.fill();
    ctx.restore();
  }

  function drawWaypoints(ctx, view, wps) {
    ctx.save();
    wps.forEach(([wx, wy], idx) => {
      const p = view.toPt([wx, wy]);
      const r = 4.2;
      ctx.strokeStyle = "#1d4ed8";
      ctx.lineWidth = 1.8;
      ctx.beginPath();
      ctx.moveTo(p.x - r, p.y - r);
      ctx.lineTo(p.x + r, p.y + r);
      ctx.moveTo(p.x - r, p.y + r);
      ctx.lineTo(p.x + r, p.y - r);
      ctx.stroke();

      if (idx === 0 || idx === wps.length - 1 || idx === 3) {
        const tag =
          idx === 0 ? "起点(0,0)" : idx === wps.length - 1 ? "终点(-1,-2)" : "W3";
        const dy = idx === 3 ? -12 : idx === 0 ? -12 : 13;
        ctx.fillStyle = "#1e3a8a";
        ctx.font = `650 10px ${FONT}`;
        ctx.textAlign = "center";
        ctx.textBaseline = "middle";
        ctx.fillText(tag, p.x, p.y + dy);
      }
    });
    ctx.restore();
  }

  function drawAckermannVehicle(ctx, px, py, yawRad, steerRad, wheelbasePx, opts = {}) {
    ctx.save();
    ctx.translate(px, py);
    ctx.rotate(-yawRad); // screen Y points down

    const bodyLen = wheelbasePx * 1.45;
    const bodyW = wheelbasePx * 0.72;
    const rearOverhang = wheelbasePx * 0.22;

    // Chassis shadow + body (rear axle at origin [0, 0])
    roundRectPath(ctx, -rearOverhang, -bodyW / 2, bodyLen, bodyW, 5);
    ctx.fillStyle = opts.fill || "rgba(15, 118, 110, 0.18)";
    ctx.fill();
    ctx.strokeStyle = opts.stroke || C.best;
    ctx.lineWidth = 1.9;
    ctx.stroke();

    // Rear wheels
    const wLen = Math.max(7, wheelbasePx * 0.34);
    const wThick = Math.max(3, wheelbasePx * 0.14);
    ctx.fillStyle = "#1e293b";
    ctx.fillRect(-wLen / 2, -bodyW / 2 - wThick * 0.6, wLen, wThick);
    ctx.fillRect(-wLen / 2, bodyW / 2 - wThick * 0.4, wLen, wThick);

    // Axle spine
    ctx.strokeStyle = "#334155";
    ctx.lineWidth = 1.4;
    ctx.beginPath();
    ctx.moveTo(0, 0);
    ctx.lineTo(wheelbasePx, 0);
    ctx.stroke();

    //Rear axle dot
    ctx.beginPath();
    ctx.arc(0, 0, 3.2, 0, Math.PI * 2);
    ctx.fillStyle = opts.stroke || C.best;
    ctx.fill();

    // Steered front wheels at x = wheelbasePx
    [-bodyW / 2, bodyW / 2].forEach((wy) => {
      ctx.save();
      ctx.translate(wheelbasePx, wy);
      ctx.rotate(-steerRad);
      ctx.fillStyle = opts.wheelColor || "#0f172a";
      ctx.fillRect(-wLen / 2, -wThick / 2, wLen, wThick);
      ctx.restore();
    });

    // Steered front axle direction ray
    if (opts.showSteerRay) {
      ctx.save();
      ctx.translate(wheelbasePx, 0);
      ctx.rotate(-steerRad);
      drawArrowScreen(
        ctx,
        0,
        0,
        wheelbasePx * 1.15,
        0,
        opts.rayColor || C.fb,
        2.1
      );
      ctx.restore();
    }

    ctx.restore();
  }

  /* ---------- Hero Canvas ---------- */

  function drawHero(ctx, region) {
    const view = createWorldView(
      region,
      { xMin: -2.2, xMax: 13.8, yMin: -6.2, yMax: 8.2 },
      { left: 34, right: 14, top: 14, bottom: 22 }
    );
    drawWorldGrid(ctx, view, 4, 4);

    // Reference CubicSpline2D & LQR tracked trajectory
    drawPolylineWorld(ctx, view, DATA.meta.course, {
      color: C.ref,
      width: 2.1,
      dash: [6, 4],
    });
    drawPolylineWorld(ctx, view, DATA.chapter5_closed_loop.full_trace, {
      color: C.best,
      width: 3.1,
      halo: true,
    });
    drawWaypoints(ctx, view, DATA.meta.waypoints);

    // Highlight vehicle at hairpin snapshot (index 2)
    const snap = DATA.chapter5_closed_loop.snapshots[2];
    const pCar = view.toPt([snap.pose[0], snap.pose[1]]);
    drawAckermannVehicle(
      ctx,
      pCar.x,
      pCar.y,
      snap.pose[2],
      (snap.delta_deg * Math.PI) / 180,
      Math.max(18, 0.95 * view.scale),
      { showSteerRay: true, rayColor: C.ff }
    );

    drawPill(
      ctx,
      pCar.x - 62,
      pCar.y - 24,
      `急弯 ff=+40.1° | fb=-1.5°`,
      {
        bg: "rgba(255, 251, 235, 0.96)",
        border: "#f59e0b",
        color: "#92400e",
        font: `650 10.5px ${MONO}`,
        minX: view.left + 6,
        maxX: view.left + view.width - 6,
      }
    );

    // Compact Unit-Circle Eigenvalue Inset in upper-left empty corner
    const boxX = view.left + 10;
    const boxY = view.top + 10;
    const boxW = 132;
    const boxH = 104;
    ctx.save();
    roundRectPath(ctx, boxX, boxY, boxW, boxH, 12);
    ctx.fillStyle = "rgba(255, 255, 255, 0.94)";
    ctx.fill();
    ctx.strokeStyle = "#cbd6e4";
    ctx.lineWidth = 1.1;
    ctx.stroke();

    ctx.fillStyle = C.ink;
    ctx.font = `700 10.5px ${FONT}`;
    ctx.textAlign = "center";
    ctx.textBaseline = "top";
    ctx.fillText("闭环极点 |λ(A-BK)|<1", boxX + boxW / 2, boxY + 7);

    const cx = boxX + boxW / 2;
    const cy = boxY + 62;
    const r = 31;
    ctx.beginPath();
    ctx.arc(cx, cy, r, 0, Math.PI * 2);
    ctx.fillStyle = "rgba(15, 118, 110, 0.09)";
    ctx.fill();
    ctx.setLineDash([3, 3]);
    ctx.strokeStyle = C.best;
    ctx.lineWidth = 1.3;
    ctx.stroke();
    ctx.setLineDash([]);

    ctx.strokeStyle = "#cbd5e1";
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.moveTo(cx - r - 8, cy);
    ctx.lineTo(cx + r + 8, cy);
    ctx.moveTo(cx, cy - r - 5);
    ctx.lineTo(cx, cy + r + 5);
    ctx.stroke();

    // Open-loop (1, 0) cross
    const olX = cx + r;
    ctx.strokeStyle = C.ref;
    ctx.lineWidth = 1.8;
    ctx.beginPath();
    ctx.moveTo(olX - 4, cy - 4);
    ctx.lineTo(olX + 4, cy + 4);
    ctx.moveTo(olX - 4, cy + 4);
    ctx.lineTo(olX + 4, cy - 4);
    ctx.stroke();

    // Closed-loop poles inside unit circle
    DATA.chapter3_dare.closed_loop_eigs.forEach((eg) => {
      const px = cx + eg.re * r;
      const py = cy - eg.im * r;
      ctx.beginPath();
      ctx.arc(px, py, 3.6, 0, Math.PI * 2);
      ctx.fillStyle = C.best;
      ctx.fill();
    });
    ctx.restore();
  }

  /* ---------- Chapter 1: 4D Frenet Error State & Linearization ---------- */

  function drawChapter1(ctx, region, state) {
    const ch1 = DATA.chapter1_state;
    const cur = ch1.cases[state.caseIdx] || ch1.cases[0];

    const leftW = Math.round(region.w * 0.53);
    const rightX = region.x + leftW + 8;
    const rightW = region.w - leftW - 14;

    // Left: Frenet Straight-Road Geometric Inspector
    const view = createWorldView(
      { x: region.x, y: region.y + 6, w: leftW, h: region.h - 12 },
      { xMin: 0.0, xMax: 5.4, yMin: -1.15, yMax: 1.95 },
      { left: 36, right: 12, top: 28, bottom: 26 }
    );
    drawWorldGrid(ctx, view, 1, 1);

    drawPill(
      ctx,
      view.left + view.width / 2,
      region.y + 16,
      "右手 Frenet 误差系：偏左 e > 0 · 左转 θ_e > 0",
      {
        bg: "#f0fdfa",
        border: "#99f6e4",
        color: "#115e59",
        font: `700 11px ${FONT}`,
        minX: view.left,
        maxX: view.left + view.width,
      }
    );

    // Reference path along y = 0 pointing +x
    const pStart = view.toPt([0.2, 0.0]);
    const pEnd = view.toPt([5.15, 0.0]);
    drawArrowScreen(ctx, pStart.x, pStart.y, pEnd.x, pEnd.y, C.ref, 2.5, [7, 4]);
    ctx.save();
    ctx.fillStyle = C.ref;
    ctx.font = `700 11px ${FONT}`;
    ctx.textAlign = "right";
    ctx.textBaseline = "top";
    ctx.fillText("参考路径切线 cyaw = 0°", pEnd.x - 4, pEnd.y + 7);
    ctx.restore();

    const carX = 1.85;
    const carY = cur.e;
    const thRad = (cur.th_e_deg * Math.PI) / 180;
    const fbRad = (cur.fb_clipped_deg * Math.PI) / 180;
    const pFoot = view.toPt([carX, 0.0]);
    const pCar = view.toPt([carX, carY]);

    // Nearest-point projection & lateral error arrow e
    ctx.save();
    ctx.beginPath();
    ctx.arc(pFoot.x, pFoot.y, 4.5, 0, Math.PI * 2);
    ctx.fillStyle = C.ref;
    ctx.fill();
    ctx.restore();

    if (Math.abs(carY) > 0.02) {
      drawArrowScreen(ctx, pFoot.x, pFoot.y, pCar.x, pCar.y, C.green, 2.5);
      drawPill(
        ctx,
        pCar.x - 54,
        (pFoot.y + pCar.y) / 2,
        `e = +${cur.e.toFixed(2)}m`,
        {
          bg: "#ecfdf5",
          border: "#6ee7b7",
          color: "#065f46",
          font: `700 10.5px ${MONO}`,
          minX: view.left + 4,
          maxX: view.left + view.width - 4,
        }
      );
    } else {
      drawPill(ctx, pCar.x - 52, pCar.y - 24, "e = 0.00m (压线!)", {
        bg: "#ecfdf5",
        border: "#6ee7b7",
        color: "#065f46",
        font: `700 10.5px ${MONO}`,
        minX: view.left + 4,
        maxX: view.left + view.width - 4,
      });
    }

    // Horizontal tangent reference at rear axle + heading angle arc th_e
    ctx.save();
    ctx.setLineDash([4, 3]);
    ctx.strokeStyle = "#64748b";
    ctx.lineWidth = 1.3;
    ctx.beginPath();
    ctx.moveTo(pCar.x, pCar.y);
    ctx.lineTo(pCar.x + 1.45 * view.scale, pCar.y);
    ctx.stroke();
    ctx.setLineDash([]);

    if (Math.abs(thRad) > 0.02) {
      const arcR = 38;
      ctx.beginPath();
      ctx.arc(pCar.x, pCar.y, arcR, 0, -thRad, thRad > 0);
      ctx.strokeStyle = C.purple;
      ctx.lineWidth = 2.2;
      ctx.stroke();
      drawPill(
        ctx,
        pCar.x + 48,
        thRad > 0 ? pCar.y + 18 : pCar.y - 18,
        `θ_e=${cur.th_e_deg > 0 ? "+" : ""}${cur.th_e_deg}°`,
        {
          bg: "#f5f3ff",
          border: "#c4b5fd",
          color: C.purple,
          font: `700 10px ${MONO}`,
          padX: 9,
          height: 18,
          minX: view.left + 4,
          maxX: view.left + view.width - 4,
        }
      );
    }
    ctx.restore();

    // Velocity vector v & lateral rate e_dot
    const vScale = 0.46;
    const pVel = view.toPt([
      carX + ch1.v_ref * Math.cos(thRad) * vScale,
      carY + ch1.v_ref * Math.sin(thRad) * vScale,
    ]);
    drawArrowScreen(ctx, pCar.x, pCar.y, pVel.x, pVel.y, "#0284c7", 2.4);

    // Lateral rate component arrow at x = carX + v*cos*vScale
    const pVelProj = view.toPt([
      carX + ch1.v_ref * Math.cos(thRad) * vScale,
      carY,
    ]);
    if (Math.abs(cur.e_dot) > 0.05) {
      drawArrowScreen(
        ctx,
        pVelProj.x,
        pVelProj.y,
        pVel.x,
        pVel.y,
        cur.e_dot > 0 ? C.warn : C.fb,
        2.1,
        [3, 2]
      );
      drawPill(
        ctx,
        pVel.x + 48,
        cur.e_dot > 0 ? pVel.y + 22 : pVel.y + 14,
        `ė=${cur.e_dot > 0 ? "+" : ""}${cur.e_dot.toFixed(2)}m/s`,
        {
          bg: cur.e_dot > 0 ? "#fff7ed" : "#eff6ff",
          border: cur.e_dot > 0 ? "#fdba74" : "#93c5fd",
          color: cur.e_dot > 0 ? C.warn : "#1e40af",
          font: `700 10px ${MONO}`,
          padX: 9,
          height: 18,
          minX: view.left + 4,
          maxX: view.left + view.width - 4,
        }
      );
    }

    // If Case 4 (large angle), also draw linearized v*th_e arrow to show overshoot!
    if (cur.id === "large_angle") {
      const pLin = view.toPt([
        carX + ch1.v_ref * Math.cos(thRad) * vScale,
        carY + cur.edot_lin * vScale,
      ]);
      drawArrowScreen(ctx, pVelProj.x + 10, pVelProj.y, pLin.x + 10, pLin.y, C.red, 2.0);
      drawPill(
        ctx,
        pLin.x,
        pLin.y - 16,
        `线性近似 v·θ_e=${cur.edot_lin}m/s (+9.5%)`,
        {
          bg: "#fef2f2",
          border: "#fca5a5",
          color: C.red,
          font: `650 10px ${MONO}`,
          minX: view.left + 4,
          maxX: view.left + view.width - 4,
        }
      );
    }

    // Vehicle with exaggerated wheelbase (0.95 m visual) for clarity
    drawAckermannVehicle(
      ctx,
      pCar.x,
      pCar.y,
      thRad,
      fbRad,
      0.95 * view.scale,
      {
        showSteerRay: true,
        rayColor: cur.fb_deg >= 0 ? C.green : C.fb,
      }
    );

    drawPill(
      ctx,
      view.left + view.width / 2,
      view.top + view.height - 18,
      `合成最优反馈转角 fb = -K·x = ${cur.fb_deg > 0 ? "+" : ""}${cur.fb_deg.toFixed(2)}° (${cur.fb_deg < 0 ? "向右打舵" : "向左收舵防超调!"})`,
      {
        bg: cur.fb_deg < 0 ? "#eff6ff" : "#ecfdf5",
        border: cur.fb_deg < 0 ? "#93c5fd" : "#6ee7b7",
        color: cur.fb_deg < 0 ? "#1e40af" : "#065f46",
        font: `700 10.5px ${FONT}`,
        minX: view.left + 4,
        maxX: view.left + view.width - 4,
      }
    );

    // Right Top Card: 4x4 A(v) and 4x1 B(v) Matrices
    const card1Y = region.y + 10;
    const card1H = Math.round((region.h - 30) * 0.48);
    ctx.save();
    roundRectPath(ctx, rightX, card1Y, rightW, card1H, 14);
    ctx.fillStyle = "#ffffff";
    ctx.fill();
    ctx.strokeStyle = "#dde5ef";
    ctx.lineWidth = 1.2;
    ctx.stroke();

    ctx.fillStyle = C.ink;
    ctx.font = `750 11.5px ${FONT}`;
    ctx.textAlign = "left";
    ctx.textBaseline = "top";
    ctx.fillText(
      `线性预测 x_{t+1} = A(v)x_t + B(v)δ_t  (v=${ch1.v_ref.toFixed(2)}m/s)`,
      rightX + 12,
      card1Y + 10
    );

    const rowNames = ["e", "ė", "θ_e", "θ̇_e"];
    const cellW = Math.min(54, Math.floor((rightW - 128) / 4));
    const cellH = Math.min(34, Math.floor((card1H - 54) / 4));
    const matX = rightX + 42;
    const matY = card1Y + 38;

    for (let r = 0; r < 4; r++) {
      ctx.fillStyle = C.inkSoft;
      ctx.font = `700 11px ${MONO}`;
      ctx.textAlign = "right";
      ctx.textBaseline = "middle";
      ctx.fillText(rowNames[r], matX - 8, matY + r * (cellH + 3) + cellH / 2);

      for (let c = 0; c < 4; c++) {
        const val = ch1.A[r][c];
        const cx = matX + c * (cellW + 3);
        const cy = matY + r * (cellH + 3);
        const nz = Math.abs(val) > 1e-9;
        roundRectPath(ctx, cx, cy, cellW, cellH, 6);
        ctx.fillStyle = nz ? "#e6f5f2" : "#f8fafc";
        ctx.fill();
        ctx.strokeStyle = nz ? "#99f6e4" : "#e2e8f0";
        ctx.lineWidth = 1;
        ctx.stroke();

        ctx.fillStyle = nz ? "#0f766e" : "#94a3b8";
        ctx.font = `${nz ? 750 : 500} 11px ${MONO}`;
        ctx.textAlign = "center";
        ctx.textBaseline = "middle";
        ctx.fillText(
          val === 0 ? "0" : val === 1 ? "1" : val.toFixed(2),
          cx + cellW / 2,
          cy + cellH / 2
        );
      }

      // B(v) column
      const bx = matX + 4 * (cellW + 3) + 18;
      const by = matY + r * (cellH + 3);
      const bVal = ch1.B[r];
      const bNz = Math.abs(bVal) > 1e-9;
      roundRectPath(ctx, bx, by, cellW + 6, cellH, 6);
      ctx.fillStyle = bNz ? "#fff7ed" : "#f8fafc";
      ctx.fill();
      ctx.strokeStyle = bNz ? "#fdba74" : "#e2e8f0";
      ctx.stroke();
      ctx.fillStyle = bNz ? "#c2410c" : "#94a3b8";
      ctx.font = `${bNz ? 750 : 500} 11px ${MONO}`;
      ctx.textAlign = "center";
      ctx.textBaseline = "middle";
      ctx.fillText(
        bVal === 0 ? "0" : bVal.toFixed(2),
        bx + (cellW + 6) / 2,
        by + cellH / 2
      );
    }

    ctx.fillStyle = C.muted;
    ctx.font = `650 10.5px ${MONO}`;
    ctx.textAlign = "center";
    ctx.fillText("矩阵 A (4×4)", matX + 2 * (cellW + 3), matY + 4 * (cellH + 3) + 10);
    ctx.fillText(
      "B (v/L)",
      matX + 4 * (cellW + 3) + 18 + (cellW + 6) / 2,
      matY + 4 * (cellH + 3) + 10
    );
    ctx.restore();

    // Right Bottom Card: 4-Term Signed Feedback Contribution Bars
    const card2Y = card1Y + card1H + 10;
    const card2H = region.h - (card2Y - region.y) - 8;
    ctx.save();
    roundRectPath(ctx, rightX, card2Y, rightW, card2H, 14);
    ctx.fillStyle = "#ffffff";
    ctx.fill();
    ctx.strokeStyle = "#dde5ef";
    ctx.lineWidth = 1.2;
    ctx.stroke();

    ctx.fillStyle = C.ink;
    ctx.font = `750 12px ${FONT}`;
    ctx.textAlign = "left";
    ctx.textBaseline = "top";
    ctx.fillText(
      "四项反馈力矩拆解 fb = -(k₁e + k₂ė + k₃θ_e + k₄θ̇_e)",
      rightX + 12,
      card2Y + 10
    );

    const termLabels = [
      `-k₁·e (${ch1.K[0].toFixed(2)})`,
      `-k₂·ė (${ch1.K[1].toFixed(2)})`,
      `-k₃·θ_e (${ch1.K[2].toFixed(2)})`,
      `-k₄·θ̇_e (${ch1.K[3].toFixed(2)})`,
    ];
    const labelColRight = rightX + 108;
    const zeroX = rightX + Math.round(rightW * 0.66);
    const maxDeg = 28.0;
    const maxNegW = Math.max(36, zeroX - labelColRight - 46);
    const maxPosW = Math.max(32, rightX + rightW - zeroX - 48);
    const barScale = Math.min(maxNegW, maxPosW * 1.6);
    const rowStart = card2Y + 38;
    const rowStep = Math.floor((card2H - 52) / 4);

    ctx.strokeStyle = "#cbd5e1";
    ctx.lineWidth = 1.2;
    ctx.beginPath();
    ctx.moveTo(zeroX, rowStart - 4);
    ctx.lineTo(zeroX, rowStart + 4 * rowStep - 4);
    ctx.stroke();

    cur.term_deg.forEach((deg, idx) => {
      const ry = rowStart + idx * rowStep;
      ctx.fillStyle = C.inkSoft;
      ctx.font = `650 10.5px ${MONO}`;
      ctx.textAlign = "left";
      ctx.textBaseline = "middle";
      ctx.fillText(termLabels[idx], rightX + 12, ry + 10);

      const capW = deg >= 0 ? maxPosW : maxNegW;
      const w = Math.min(capW, (Math.min(maxDeg, Math.abs(deg)) / maxDeg) * barScale);
      const bx = deg >= 0 ? zeroX : zeroX - w;
      roundRectPath(ctx, bx, ry + 2, Math.max(2, w), 16, 4);
      ctx.fillStyle = deg < -0.01 ? C.fb : deg > 0.01 ? C.green : "#cbd5e1";
      ctx.fill();

      ctx.fillStyle = deg < -0.01 ? "#1e40af" : deg > 0.01 ? "#065f46" : C.muted;
      ctx.font = `700 10px ${MONO}`;
      ctx.textAlign = deg >= 0 ? "left" : "right";
      ctx.fillText(
        `${deg > 0 ? "+" : ""}${deg.toFixed(2)}°`,
        deg >= 0 ? zeroX + w + 4 : zeroX - w - 4,
        ry + 10
      );
    });

    ctx.fillStyle = C.muted;
    ctx.font = `600 10px ${FONT}`;
    ctx.textAlign = "center";
    ctx.fillText("← 负号向右打舵  |  0°  |  正号向左阻尼 →", zeroX - 8, card2Y + card2H - 12);
    ctx.restore();
  }

  /* ---------- Chapter 2: Candidate Trajectory Hit-Test & Quadratic Cost ---------- */

  function drawChapter2(ctx, region, state) {
    const ch2 = DATA.chapter2_hit_test;
    const revealed = Boolean(state.pickedId);
    ch2HitTargets = [];

    const topH = Math.round(region.h * 0.57);
    const botY = region.y + topH + 6;
    const botH = region.h - topH - 10;

    // Top: 22m Straight Road Candidate Trajectories
    const view = createStretchView(
      { x: region.x, y: region.y, w: region.w, h: topH },
      { xMin: -0.4, xMax: 21.8, yMin: -0.95, yMax: 1.48 },
      { left: 46, right: 18, top: 16, bottom: 24 }
    );
    drawWorldGrid(ctx, view, 4, 0.5);

    // Reference centerline y = 0
    drawPolylineWorld(
      ctx,
      view,
      [
        [0, 0],
        [21.6, 0],
      ],
      { color: C.ref, width: 2.0, dash: [7, 5] }
    );

    const styles = {
      Cand_A: { color: "#d97706", dash: [6, 4], tag: "A · 佛系缓打", dy: -16 },
      Cand_B: { color: "#0f766e", dash: [], tag: "B · 均衡收敛", dy: -15 },
      Cand_C: { color: "#6d28d9", dash: [3, 3], tag: "C · 猛打急扑", dy: 16 },
      Cand_D: { color: "#dc2626", dash: [8, 3], tag: "D · 缺阻尼画龙", dy: 15 },
    };

    ch2.candidates.forEach((cand) => {
      const st = styles[cand.id];
      const isPicked = state.pickedId === cand.id;
      const isBest = cand.id === ch2.best_id;
      const width = isPicked || (revealed && isBest) ? 3.6 : 2.3;
      const alpha =
        revealed && !isPicked && !isBest ? 0.52 : 0.96;

      drawPolylineWorld(ctx, view, cand.trace, {
        color: st.color,
        dash: st.dash,
        width,
        alpha,
        halo: isPicked || (revealed && isBest),
      });

      const tipScreen = view.toPt(cand.tip);
      const by = tipScreen.y + st.dy;
      const badgeLabel = revealed
        ? `${cand.id.slice(-1)}: J=${cand.j_total.toFixed(1)}${isBest ? " ★" : ""}`
        : `点选 ${st.tag}`;

      const box = drawPill(ctx, tipScreen.x, by, badgeLabel, {
        bg: isPicked
          ? st.color
          : revealed && isBest
          ? "#ecfdf5"
          : "rgba(255,255,255,0.96)",
        border: st.color,
        borderWidth: isPicked || (revealed && isBest) ? 2.0 : 1.3,
        color: isPicked ? "#ffffff" : st.color,
        font: `700 11px ${FONT}`,
        minX: view.left + 8,
        maxX: view.left + view.width - 8,
        minY: view.top + 8,
        maxY: view.top + view.height - 8,
      });

      ch2HitTargets.push({
        id: cand.id,
        x: box.cx,
        y: box.cy,
        w: box.width,
        h: box.height,
        tipX: tipScreen.x,
        tipY: tipScreen.y,
      });
    });

    // Initial vehicle icon at (0.3, 1.15)
    const pInit = view.toPt([ch2.init_pose[0], ch2.init_pose[1]]);
    ctx.save();
    ctx.beginPath();
    ctx.arc(pInit.x, pInit.y, 5.5, 0, Math.PI * 2);
    ctx.fillStyle = C.ink;
    ctx.fill();
    ctx.fillStyle = C.ink;
    ctx.font = `700 10.5px ${FONT}`;
    ctx.textAlign = "left";
    ctx.textBaseline = "bottom";
    ctx.fillText("起点 e₀=+1.15m", pInit.x + 8, pInit.y - 3);
    ctx.restore();

    // Bottom: Stacked Quadratic Cost Breakdown J = J_e + J_rates + J_the + J_u
    ctx.save();
    roundRectPath(ctx, region.x + 12, botY, region.w - 24, botH, 14);
    ctx.fillStyle = "#ffffff";
    ctx.fill();
    ctx.strokeStyle = "#dde5ef";
    ctx.lineWidth = 1.2;
    ctx.stroke();

    ctx.fillStyle = C.ink;
    ctx.font = `750 12px ${FONT}`;
    ctx.textAlign = "left";
    ctx.textBaseline = "top";
    ctx.fillText(
      "二次型累计账单 J = Σ(xᵀQx + uᵀRu)  [Q=I₄, R=1]",
      region.x + 26,
      botY + 10
    );

    // Mini Legend for stacked segments (right-aligned cleanly)
    const segs = [
      { key: "j_e", label: "位置 Σe²", color: "#0284c7" },
      { key: "j_rates", label: "变化率 Σ(ė²+θ̇_e²)", color: "#7c3aed" },
      { key: "j_the", label: "航向 Σθ_e²", color: "#f59e0b" },
      { key: "j_u", label: "打舵 Σδ²", color: "#dc2626" },
    ];
    let lx = region.x + region.w - 344;
    segs.forEach((sg) => {
      ctx.fillStyle = sg.color;
      ctx.fillRect(lx, botY + 12, 10, 10);
      ctx.fillStyle = C.inkSoft;
      ctx.font = `600 10.5px ${FONT}`;
      ctx.textAlign = "left";
      ctx.textBaseline = "top";
      ctx.fillText(sg.label, lx + 14, botY + 10);
      lx += ctx.measureText(sg.label).width + 24;
    });

    const labelW = 166;
    const barLeft = region.x + 26 + labelW;
    const barMaxW = region.w - 52 - labelW - 108;
    const maxJ = 82.0;
    const rowTop = botY + 38;
    const rowH = Math.floor((botH - 48) / 4);

    ch2.candidates.forEach((cand, idx) => {
      const ry = rowTop + idx * rowH;
      const isBest = cand.id === ch2.best_id;
      const isPicked = state.pickedId === cand.id;

      ctx.fillStyle = isPicked || (revealed && isBest) ? C.ink : C.inkSoft;
      ctx.font = `${isPicked || (revealed && isBest) ? 750 : 600} 11.5px ${FONT}`;
      ctx.textAlign = "left";
      ctx.textBaseline = "middle";
      ctx.fillText(cand.label, region.x + 26, ry + rowH / 2);

      if (!revealed) {
        roundRectPath(ctx, barLeft, ry + 4, barMaxW * 0.48, rowH - 9, 6);
        ctx.fillStyle = "#f1f5f9";
        ctx.fill();
        ctx.strokeStyle = "#cbd5e1";
        ctx.setLineDash([4, 3]);
        ctx.stroke();
        ctx.setLineDash([]);
        ctx.fillStyle = C.muted;
        ctx.font = `600 11px ${FONT}`;
        ctx.textAlign = "left";
        ctx.fillText(
          "点击上方画布候选轨迹揭晓真实平方代价账单",
          barLeft + 12,
          ry + rowH / 2
        );
      } else {
        let curX = barLeft;
        segs.forEach((sg) => {
          const val = cand[sg.key];
          const w = (val / maxJ) * barMaxW;
          if (w > 0.6) {
            ctx.fillStyle = sg.color;
            ctx.fillRect(curX, ry + 5, w, rowH - 10);
            curX += w;
          }
        });
        ctx.strokeStyle = isBest ? C.best : "#cbd5e1";
        ctx.lineWidth = isBest ? 1.8 : 1;
        ctx.strokeRect(barLeft, ry + 5, curX - barLeft, rowH - 10);

        ctx.fillStyle = isBest ? C.best : C.ink;
        ctx.font = `750 11.5px ${MONO}`;
        ctx.textAlign = "left";
        ctx.fillText(
          `J = ${cand.j_total.toFixed(2)}${isBest ? " ★最低" : ""}`,
          curX + 8,
          ry + rowH / 2
        );
      }
    });
    ctx.restore();
  }

  function hitTestChapter2(mx, my) {
    for (const t of ch2HitTargets) {
      if (
        mx >= t.x - t.w / 2 - 6 &&
        mx <= t.x + t.w / 2 + 6 &&
        my >= t.y - t.h / 2 - 6 &&
        my <= t.y + t.h / 2 + 6
      ) {
        return t.id;
      }
      if (Math.hypot(mx - t.tipX, my - t.tipY) <= 22) {
        return t.id;
      }
    }
    return null;
  }

  /* ---------- Chapter 3: solve_DARE Convergence & Complex Unit Circle ---------- */

  function drawChapter3(ctx, region, state) {
    const ch3 = DATA.chapter3_dare;
    const hist = ch3.dare_history;
    const iterSnap = hist[Math.min(hist.length - 1, state.iterIdx)] || hist[hist.length - 1];
    const sp = ch3.speed_presets[state.speedIdx] || ch3.speed_presets[2];
    const useSpeedMode = state.subView === "speed";

    const leftW = Math.round(region.w * 0.52);
    const rightX = region.x + leftW + 10;
    const rightW = region.w - leftW - 20;

    // Left Top: 4x4 Cost-to-Go Matrix X Heatmap
    const card1X = region.x + 10;
    const card1Y = region.y + 10;
    const card1W = leftW - 10;
    const card1H = Math.round((region.h - 30) * 0.53);

    const activeX = useSpeedMode ? sp.X : iterSnap.X;
    const activeK = useSpeedMode ? sp.K : iterSnap.K;

    ctx.save();
    roundRectPath(ctx, card1X, card1Y, card1W, card1H, 14);
    ctx.fillStyle = "#ffffff";
    ctx.fill();
    ctx.strokeStyle = "#dde5ef";
    ctx.lineWidth = 1.2;
    ctx.stroke();

    ctx.fillStyle = C.ink;
    ctx.font = `750 12px ${FONT}`;
    ctx.textAlign = "left";
    ctx.textBaseline = "top";
    ctx.fillText(
      useSpeedMode
        ? `稳态黎卡提矩阵 X*  (${sp.label})`
        : `第 ${iterSnap.iter} 轮价值矩阵 X_${iterSnap.iter}  ${
            iterSnap.max_diff !== null ? `(max|ΔX| = ${iterSnap.max_diff.toFixed(4)})` : "(初值 X₀ = Q)"
          }`,
      card1X + 12,
      card1Y + 10
    );

    const names = ["e", "ė", "θ_e", "θ̇_e"];
    const cw = Math.min(68, Math.floor((card1W - 64) / 4));
    const ch = Math.min(35, Math.floor((card1H - 84) / 4));
    const mx0 = card1X + Math.round((card1W - 4 * (cw + 4)) / 2) + 10;
    const my0 = card1Y + 38;

    const maxVal = Math.max(
      1.0,
      ...activeX.flat().map((v) => Math.abs(v))
    );

    for (let r = 0; r < 4; r++) {
      ctx.fillStyle = C.inkSoft;
      ctx.font = `700 10.5px ${MONO}`;
      ctx.textAlign = "right";
      ctx.textBaseline = "middle";
      ctx.fillText(names[r], mx0 - 8, my0 + r * (ch + 3) + ch / 2);

      for (let c = 0; c < 4; c++) {
        const v = activeX[r][c];
        const ratio = Math.min(1, Math.abs(v) / maxVal);
        const cx = mx0 + c * (cw + 4);
        const cy = my0 + r * (ch + 3);
        roundRectPath(ctx, cx, cy, cw, ch, 6);
        ctx.fillStyle = `rgba(15, 118, 110, ${(0.06 + 0.34 * ratio).toFixed(3)})`;
        ctx.fill();
        ctx.strokeStyle = "rgba(15, 118, 110, 0.28)";
        ctx.lineWidth = 1;
        ctx.stroke();

        ctx.fillStyle = C.ink;
        ctx.font = `700 10.5px ${MONO}`;
        ctx.textAlign = "center";
        ctx.textBaseline = "middle";
        ctx.fillText(v.toFixed(2), cx + cw / 2, cy + ch / 2);
      }
    }

    // Resulting K row vector strip at bottom of Card 1
    drawPill(
      ctx,
      card1X + card1W / 2,
      card1Y + card1H - 20,
      `K = [${activeK.map((v) => v.toFixed(4)).join(", ")}]`,
      {
        bg: "#f0fdfa",
        border: "#5eead4",
        color: "#115e59",
        font: `750 10.8px ${MONO}`,
        minX: card1X + 8,
        maxX: card1X + card1W - 8,
      }
    );
    ctx.restore();

    // Left Bottom: DARE Gain Convergence Curves k_1(iter) & k_3(iter)
    const card2Y = card1Y + card1H + 10;
    const card2H = region.h - (card2Y - region.y) - 10;
    ctx.save();
    roundRectPath(ctx, card1X, card2Y, card1W, card2H, 14);
    ctx.fillStyle = "#ffffff";
    ctx.fill();
    ctx.strokeStyle = "#dde5ef";
    ctx.lineWidth = 1.2;
    ctx.stroke();

    ctx.fillStyle = C.ink;
    ctx.font = `750 11.5px ${FONT}`;
    ctx.textAlign = "left";
    ctx.textBaseline = "top";
    ctx.fillText("solve_DARE 增益收敛 (0→41)", card1X + 12, card2Y + 10);

    // Header legend on right of Card 2 so curves have 100% clean breathing room
    ctx.font = `700 10.5px ${FONT}`;
    ctx.textAlign = "right";
    ctx.fillStyle = C.purple;
    ctx.fillText("— k₃(航向)", card1X + card1W - 88, card2Y + 10);
    ctx.fillStyle = C.best;
    ctx.fillText("— k₁(位置)", card1X + card1W - 14, card2Y + 10);

    const pLeft = card1X + 42;
    const pRight = card1X + card1W - 16;
    const pTop = card2Y + 34;
    const pBot = card2Y + card2H - 24;
    const pw = pRight - pLeft;
    const ph = pBot - pTop;

    ctx.fillStyle = "#fbfdff";
    ctx.fillRect(pLeft, pTop, pw, ph);
    ctx.strokeStyle = "#cbd6e4";
    ctx.strokeRect(pLeft, pTop, pw, ph);

    const maxIter = hist.length - 1;
    const toIX = (it) => pLeft + (it / maxIter) * pw;
    const toKY = (kv) => pBot - (kv / 0.76) * ph;

    // Plot k_3 (heading gain) & k_1 (lateral gain)
    [
      { idx: 2, color: C.purple },
      { idx: 0, color: C.best },
    ].forEach((serie) => {
      ctx.beginPath();
      hist.forEach((h, i) => {
        const px = toIX(i);
        const py = toKY(h.K[serie.idx]);
        if (i === 0) ctx.moveTo(px, py);
        else ctx.lineTo(px, py);
      });
      ctx.strokeStyle = serie.color;
      ctx.lineWidth = 2.3;
      ctx.stroke();
    });

    if (!useSpeedMode) {
      const curPX = toIX(iterSnap.iter);
      ctx.strokeStyle = C.ff;
      ctx.setLineDash([4, 3]);
      ctx.lineWidth = 1.6;
      ctx.beginPath();
      ctx.moveTo(curPX, pTop);
      ctx.lineTo(curPX, pBot);
      ctx.stroke();
      ctx.setLineDash([]);
    }

    ctx.fillStyle = C.muted;
    ctx.font = `500 10px ${MONO}`;
    ctx.textAlign = "center";
    [0, 3, 10, 20, 30, 41].forEach((it) => {
      ctx.fillText(`${it}`, toIX(it), pBot + 6);
    });
    ctx.restore();

    // Right Panel: Discrete-Time Complex Unit Circle |z| = 1
    ctx.save();
    roundRectPath(ctx, rightX, region.y + 10, rightW, region.h - 20, 14);
    ctx.fillStyle = "#ffffff";
    ctx.fill();
    ctx.strokeStyle = "#dde5ef";
    ctx.lineWidth = 1.2;
    ctx.stroke();

    ctx.fillStyle = C.ink;
    ctx.font = `750 12.5px ${FONT}`;
    ctx.textAlign = "left";
    ctx.textBaseline = "top";
    ctx.fillText("复平面离散稳定判据：单位圆 |z| < 1", rightX + 14, region.y + 20);
    ctx.fillStyle = C.inkSoft;
    ctx.font = `500 11px ${FONT}`;
    ctx.fillText(
      "开环极点 eig(A) 压在圆周 1.0 → 闭环 eig(A-BK) 收进圆内",
      rightX + 14,
      region.y + 39
    );

    const cx = rightX + rightW / 2;
    const cy = region.y + Math.round(region.h * 0.54);
    const radius = Math.min(rightW * 0.36, (region.h - 140) * 0.43);

    // Outer unstable wash + unit disk stable fill
    ctx.beginPath();
    ctx.arc(cx, cy, radius * 1.22, 0, Math.PI * 2);
    ctx.fillStyle = "rgba(254, 242, 242, 0.55)";
    ctx.fill();

    ctx.beginPath();
    ctx.arc(cx, cy, radius, 0, Math.PI * 2);
    ctx.fillStyle = "rgba(230, 245, 242, 0.72)";
    ctx.fill();
    ctx.setLineDash([6, 4]);
    ctx.strokeStyle = C.best;
    ctx.lineWidth = 2.0;
    ctx.stroke();
    ctx.setLineDash([]);

    // Re / Im axes
    ctx.strokeStyle = "#94a3b8";
    ctx.lineWidth = 1.2;
    ctx.beginPath();
    ctx.moveTo(cx - radius * 1.25, cy);
    ctx.lineTo(cx + radius * 1.25, cy);
    ctx.moveTo(cx, cy - radius * 1.22);
    ctx.lineTo(cx, cy + radius * 1.22);
    ctx.stroke();

    ctx.fillStyle = C.muted;
    ctx.font = `600 10px ${MONO}`;
    ctx.textAlign = "center";
    ctx.fillText("-1", cx - radius, cy + 14);
    ctx.fillText("0", cx - 8, cy + 14);
    ctx.fillText("+1", cx + radius, cy + 16);
    ctx.fillText("Im(z)", cx + 22, cy - radius * 1.15);
    ctx.fillText("Re(z)", cx + radius * 1.14, cy - 10);

    ctx.fillStyle = "#065f46";
    ctx.font = `700 11px ${FONT}`;
    ctx.fillText("渐近稳定区 |λ| < 1", cx - radius * 0.36, cy - radius * 0.55);

    // Open-loop eigenvalues eig(A) = {1, 1, 0, 0} as red X
    [
      [1.0, 0.0],
      [0.0, 0.0],
    ].forEach(([re, im]) => {
      const px = cx + re * radius;
      const py = cy - im * radius;
      ctx.strokeStyle = C.ref;
      ctx.lineWidth = 2.4;
      ctx.beginPath();
      ctx.moveTo(px - 6, py - 6);
      ctx.lineTo(px + 6, py + 6);
      ctx.moveTo(px - 6, py + 6);
      ctx.lineTo(px + 6, py - 6);
      ctx.stroke();
    });

    drawPill(
      ctx,
      cx + radius - 18,
      cy - 28,
      "开环 z=1.0 (×2 临界漂移)",
      {
        bg: "#fef2f2",
        border: "#fca5a5",
        color: C.red,
        font: `650 10px ${FONT}`,
        minX: rightX + 8,
        maxX: rightX + rightW - 8,
      }
    );

    // Closed-loop eigenvalues for active speed
    const eigs = useSpeedMode ? sp.cl_eigs : ch3.closed_loop_eigs;
    eigs.forEach((eg) => {
      const px = cx + eg.re * radius;
      const py = cy - eg.im * radius;
      ctx.beginPath();
      ctx.arc(px, py, 5.5, 0, Math.PI * 2);
      ctx.fillStyle = eg.mag < 0.999 ? C.best : C.ff;
      ctx.fill();
      ctx.strokeStyle = "#ffffff";
      ctx.lineWidth = 1.6;
      ctx.stroke();
    });

    const maxMag = Math.max(...eigs.map((e) => e.mag));
    drawPill(
      ctx,
      cx,
      region.y + region.h - 28,
      maxMag < 0.999
        ? `当前闭环最大极点模长 max|λ| = ${maxMag.toFixed(3)} < 1 (稳定收敛!)`
        : `v=0 静止态 K=0 → max|λ| = 1.000 (起步加速后即收进圆内)`,
      {
        bg: maxMag < 0.999 ? "#ecfdf5" : "#fffbeb",
        border: maxMag < 0.999 ? "#6ee7b7" : "#fcd34d",
        color: maxMag < 0.999 ? "#065f46" : "#92400e",
        font: `700 10.5px ${FONT}`,
        minX: rightX + 8,
        maxX: rightX + rightW - 8,
      }
    );
    ctx.restore();
  }

  /* ---------- Chapter 4: Feedforward ff + Feedback fb ---------- */

  function drawChapter4(ctx, region, state) {
    const ch4 = DATA.chapter4_ff_fb;
    const revealed = state.prediction !== null;
    const curMode = ch4.modes.find((m) => m.key === state.modeKey) || ch4.modes[0];

    const leftW = Math.round(region.w * 0.6);
    const rightX = region.x + leftW + 8;
    const rightW = region.w - leftW - 16;

    // Left: 42.5m Spline Track Comparing ff+fb vs fb_only vs ff_only
    const view = createWorldView(
      { x: region.x, y: region.y, w: leftW, h: region.h },
      { xMin: -2.4, xMax: 14.8, yMin: -6.8, yMax: 9.2 },
      { left: 36, right: 12, top: 18, bottom: 24 }
    );
    drawWorldGrid(ctx, view, 4, 4);

    drawPolylineWorld(ctx, view, DATA.meta.course, {
      color: C.ref,
      width: 2.0,
      dash: [6, 4],
    });
    drawWaypoints(ctx, view, DATA.meta.waypoints);

    const modeColors = {
      both: C.best,
      fb_only: C.warn,
      ff_only: C.purple,
    };

    if (revealed) {
      ch4.modes.forEach((m) => {
        if (m.key === curMode.key) return;
        drawPolylineWorld(ctx, view, m.trace, {
          color: modeColors[m.key],
          width: 1.8,
          alpha: 0.26,
          dash: m.key === "ff_only" ? [4, 4] : [],
        });
      });

      drawPolylineWorld(ctx, view, curMode.trace, {
        color: modeColors[curMode.key],
        width: 3.3,
        halo: true,
      });
    }

    // Highlight Peak Hairpin Curvature Zone
    const pPeak = view.toPt(ch4.peak_curv.pos);
    ctx.save();
    ctx.beginPath();
    ctx.arc(pPeak.x, pPeak.y, 18, 0, Math.PI * 2);
    ctx.fillStyle = "rgba(217, 119, 6, 0.14)";
    ctx.fill();
    ctx.setLineDash([4, 3]);
    ctx.strokeStyle = C.ff;
    ctx.lineWidth = 1.6;
    ctx.stroke();
    ctx.setLineDash([]);
    ctx.restore();

    drawPill(
      ctx,
      pPeak.x - 26,
      pPeak.y - 26,
      `发卡急弯 R=${ch4.peak_curv.radius}m · 需 ff=+${ch4.peak_curv.ff_deg.toFixed(1)}°`,
      {
        bg: "#fffbeb",
        border: "#f59e0b",
        color: "#92400e",
        font: `700 10.5px ${FONT}`,
        minX: view.left + 6,
        maxX: view.left + view.width - 6,
      }
    );

    if (revealed && curMode.key === "fb_only") {
      drawPill(
        ctx,
        pPeak.x - 10,
        pPeak.y + 32,
        "无前馈预打角！外甩 2.62m 脱轨漏弯",
        {
          bg: "#fff7ed",
          border: "#fb923c",
          color: C.warn,
          font: `700 10.5px ${FONT}`,
          minX: view.left + 6,
          maxX: view.left + view.width - 6,
        }
      );
    }

    // Right Top Card: Ackermann Wheelbase Triangle Geometry
    const card1Y = region.y + 10;
    const card1H = Math.round((region.h - 30) * 0.48);
    ctx.save();
    roundRectPath(ctx, rightX, card1Y, rightW, card1H, 14);
    ctx.fillStyle = "#ffffff";
    ctx.fill();
    ctx.strokeStyle = "#dde5ef";
    ctx.lineWidth = 1.2;
    ctx.stroke();

    ctx.fillStyle = C.ink;
    ctx.font = `750 12px ${FONT}`;
    ctx.textAlign = "left";
    ctx.textBaseline = "top";
    ctx.fillText("阿克曼几何过弯前馈：ff = atan2(L·κ, 1)", rightX + 12, card1Y + 10);

    // Draw right triangle: Center O, Rear Axle R_ax (distance R), Front Axle F_ax (height L)
    const ox = rightX + 46;
    const oy = card1Y + 64;
    const rx = rightX + rightW - 58;
    const ry = card1Y + card1H - 36;
    const fx = rx;
    const fy = oy;

    // Turning circle arc through Rear Axle
    ctx.strokeStyle = "rgba(220, 38, 38, 0.35)";
    ctx.setLineDash([4, 3]);
    ctx.lineWidth = 1.5;
    ctx.beginPath();
    ctx.moveTo(rx - 22, ry + 18);
    ctx.quadraticCurveTo(rx + 6, (ry + fy) / 2, fx - 26, fy - 18);
    ctx.stroke();
    ctx.setLineDash([]);

    // Triangle O - Rear - Front
    ctx.fillStyle = "rgba(217, 119, 6, 0.08)";
    ctx.beginPath();
    ctx.moveTo(ox, ry);
    ctx.lineTo(rx, ry);
    ctx.lineTo(fx, fy);
    ctx.closePath();
    ctx.fill();
    ctx.strokeStyle = "#64748b";
    ctx.lineWidth = 1.5;
    ctx.stroke();

    // Right angle symbol at Rear Axle
    ctx.strokeRect(rx - 10, ry - 10, 10, 10);

    // Chassis spine from Rear to Front
    ctx.strokeStyle = C.best;
    ctx.lineWidth = 3.2;
    ctx.beginPath();
    ctx.moveTo(rx, ry);
    ctx.lineTo(fx, fy);
    ctx.stroke();

    // Steered front wheel perpendicular to OF
    const hypAngle = Math.atan2(ry - fy, rx - ox);
    ctx.save();
    ctx.translate(fx, fy);
    ctx.rotate(-hypAngle);
    ctx.fillStyle = C.ff;
    ctx.fillRect(-4, -12, 8, 24);
    ctx.restore();

    ctx.fillStyle = C.ink;
    ctx.font = `700 10.5px ${MONO}`;
    ctx.textAlign = "center";
    ctx.fillText("圆心 O", ox, ry + 15);
    ctx.fillText("半径 R = 1/κ", (ox + rx) / 2 + 8, ry + 15);
    ctx.textAlign = "left";
    ctx.fillText("轴距 L", rx + 7, (ry + fy) / 2);
    ctx.fillStyle = C.ff;
    ctx.fillText("tan(ff) = L/R = L·κ", rightX + 14, fy - 4);
    ctx.restore();

    // Right Bottom Card: Lateral Error |e(t)| Comparison
    const card2Y = card1Y + card1H + 10;
    const card2H = region.h - (card2Y - region.y) - 10;
    ctx.save();
    roundRectPath(ctx, rightX, card2Y, rightW, card2H, 14);
    ctx.fillStyle = "#ffffff";
    ctx.fill();
    ctx.strokeStyle = "#dde5ef";
    ctx.lineWidth = 1.2;
    ctx.stroke();

    ctx.fillStyle = C.ink;
    ctx.font = `750 12px ${FONT}`;
    ctx.textAlign = "left";
    ctx.textBaseline = "top";
    ctx.fillText("横向偏差 |e(t)| 对比：前馈消除稳态滞后", rightX + 12, card2Y + 10);

    const pL = rightX + 38;
    const pR = rightX + rightW - 14;
    const pT = card2Y + 34;
    const pB = card2Y + card2H - 22;
    const pw = pR - pL;
    const ph = pB - pT;

    ctx.fillStyle = "#fbfdff";
    ctx.fillRect(pL, pT, pw, ph);
    ctx.strokeStyle = "#cbd6e4";
    ctx.strokeRect(pL, pT, pw, ph);

    const toTX = (t) => pL + (Math.min(18, t) / 18.0) * pw;
    const toEY = (ev) => pB - (Math.min(2.8, Math.abs(ev)) / 2.8) * ph;

    if (revealed) {
      [ch4.modes[1], ch4.modes[0]].forEach((m) => {
        ctx.beginPath();
        m.e_series.forEach(([t, ev], i) => {
          if (t > 18.0) return;
          const px = toTX(t);
          const py = toEY(ev);
          if (i === 0) ctx.moveTo(px, py);
          else ctx.lineTo(px, py);
        });
        ctx.strokeStyle = m.key === "both" ? C.best : C.warn;
        ctx.lineWidth = m.key === curMode.key ? 2.6 : 1.7;
        ctx.stroke();
      });

      ctx.font = `700 10px ${FONT}`;
      ctx.textAlign = "left";
      ctx.fillStyle = C.warn;
      ctx.fillText("— 仅反馈 -Kx (峰值 2.62m)", pL + 8, pT + 14);
      ctx.fillStyle = C.best;
      ctx.fillText("— ff + fb 双剑 (峰值 0.25m)", pL + 8, pT + 29);
    } else {
      ctx.fillStyle = C.muted;
      ctx.font = `600 11px ${FONT}`;
      ctx.textAlign = "center";
      ctx.textBaseline = "middle";
      ctx.fillText("先完成右侧预测，揭晓急弯误差对比曲线", pL + pw / 2, pT + ph / 2);
    }

    ctx.fillStyle = C.muted;
    ctx.font = `500 9.5px ${MONO}`;
    ctx.textAlign = "right";
    ctx.fillText("2.8m", pL - 4, pT + 4);
    ctx.fillText("0m", pL - 4, pB);
    ctx.textAlign = "center";
    ctx.fillText("0s", pL, pB + 12);
    ctx.fillText("10.7s(急弯)", toTX(10.7), pB + 12);
    ctx.fillText("18s", pR, pB + 12);
    ctx.restore();
  }

  /* ---------- Chapter 5: Closed-Loop 5-Step Pipeline ---------- */

  function drawChapter5(ctx, region, state) {
    const ch5 = DATA.chapter5_closed_loop;
    const snap = ch5.snapshots[state.snapIdx] || ch5.snapshots[2];

    const topH = Math.round(region.h * 0.58);
    const botY = region.y + topH + 6;
    const botH = region.h - topH - 10;

    const view = createWorldView(
      { x: region.x, y: region.y, w: region.w, h: topH },
      { xMin: -2.2, xMax: 14.0, yMin: -5.9, yMax: 8.2 },
      { left: 40, right: 16, top: 14, bottom: 22 }
    );
    drawWorldGrid(ctx, view, 4, 4);

    // Reference course + full faint trace + past active trace
    drawPolylineWorld(ctx, view, DATA.meta.course, {
      color: C.ref,
      width: 1.9,
      dash: [6, 4],
    });
    drawPolylineWorld(ctx, view, ch5.full_trace, {
      color: C.best,
      width: 2.0,
      alpha: 0.24,
    });
    drawPolylineWorld(ctx, view, ch5.full_trace.slice(0, snap.step + 1), {
      color: C.best,
      width: 3.3,
      halo: true,
    });
    drawWaypoints(ctx, view, DATA.meta.waypoints);

    // Nearest point marker + car
    const pTarget = view.toPt(snap.target_pt);
    const pCar = view.toPt([snap.pose[0], snap.pose[1]]);

    ctx.save();
    ctx.strokeStyle = C.green;
    ctx.lineWidth = 1.6;
    ctx.beginPath();
    ctx.moveTo(pCar.x, pCar.y);
    ctx.lineTo(pTarget.x, pTarget.y);
    ctx.stroke();
    ctx.beginPath();
    ctx.arc(pTarget.x, pTarget.y, 4.5, 0, Math.PI * 2);
    ctx.fillStyle = C.green;
    ctx.fill();
    ctx.restore();

    drawAckermannVehicle(
      ctx,
      pCar.x,
      pCar.y,
      snap.pose[2],
      (snap.delta_deg * Math.PI) / 180,
      Math.max(18, 0.9 * view.scale),
      { showSteerRay: true, rayColor: C.ff }
    );

    drawPill(
      ctx,
      view.left + view.width / 2,
      view.top + 14,
      `${snap.label} (t=${snap.t.toFixed(1)}s) · ff=${snap.ff_deg > 0 ? "+" : ""}${snap.ff_deg.toFixed(1)}° + fb=${snap.fb_deg > 0 ? "+" : ""}${snap.fb_deg.toFixed(1)}° → δ=${snap.delta_deg > 0 ? "+" : ""}${snap.delta_deg.toFixed(1)}°`,
      {
        bg: "rgba(255, 255, 255, 0.95)",
        border: "#99f6e4",
        color: C.ink,
        font: `700 10.8px ${MONO}`,
        minX: view.left + 8,
        maxX: view.left + view.width - 8,
      }
    );

    // Bottom: Synchronized Steering Decomposition ff(t), fb(t), delta(t) & Error e(t)
    ctx.save();
    roundRectPath(ctx, region.x + 12, botY, region.w - 24, botH, 14);
    ctx.fillStyle = "#ffffff";
    ctx.fill();
    ctx.strokeStyle = "#dde5ef";
    ctx.lineWidth = 1.2;
    ctx.stroke();

    ctx.fillStyle = C.ink;
    ctx.font = `750 11.5px ${FONT}`;
    ctx.textAlign = "left";
    ctx.textBaseline = "top";
    ctx.fillText(
      "时序分解：琥珀线 ff(t) 曲率前馈扛下弯道主轮廓 · 蓝线 fb(t) 反馈微调残差",
      region.x + 26,
      botY + 9
    );

    const pL = region.x + 52;
    const pR = region.x + region.w - 28;
    const pT = botY + 32;
    const pB = botY + botH - 22;
    const pw = pR - pL;
    const ph = pB - pT;

    ctx.fillStyle = "#fbfdff";
    ctx.fillRect(pL, pT, pw, ph);
    ctx.strokeStyle = "#cbd6e4";
    ctx.strokeRect(pL, pT, pw, ph);

    const maxT = ch5.sim_time;
    const toTX = (t) => pL + (t / maxT) * pw;
    const toDY = (deg) => pT + ph / 2 - (Math.max(-46, Math.min(46, deg)) / 48) * (ph / 2);

    // Zero line
    ctx.strokeStyle = "#cbd5e1";
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.moveTo(pL, toDY(0));
    ctx.lineTo(pR, toDY(0));
    ctx.stroke();

    // Plot ff (amber), fb (blue), delta (teal dashed)
    [
      { col: 2, color: C.ff, width: 2.3, dash: [] },
      { col: 3, color: C.fb, width: 2.0, dash: [] },
      { col: 4, color: C.best, width: 1.6, dash: [4, 3] },
    ].forEach((s) => {
      ctx.beginPath();
      ctx.setLineDash(s.dash);
      ch5.time_series.forEach((row, i) => {
        const px = toTX(row[0]);
        const py = toDY(row[s.col]);
        if (i === 0) ctx.moveTo(px, py);
        else ctx.lineTo(px, py);
      });
      ctx.strokeStyle = s.color;
      ctx.lineWidth = s.width;
      ctx.stroke();
      ctx.setLineDash([]);
    });

    // Playhead at snap.t
    const playX = toTX(snap.t);
    ctx.strokeStyle = C.ink;
    ctx.setLineDash([4, 3]);
    ctx.lineWidth = 1.6;
    ctx.beginPath();
    ctx.moveTo(playX, pT);
    ctx.lineTo(playX, pB);
    ctx.stroke();
    ctx.setLineDash([]);

    ctx.fillStyle = C.muted;
    ctx.font = `500 10px ${MONO}`;
    ctx.textAlign = "right";
    ctx.fillText("+45°", pL - 5, pT + 6);
    ctx.fillText("0°", pL - 5, toDY(0) + 3);
    ctx.fillText("-45°", pL - 5, pB - 2);
    ctx.textAlign = "center";
    [0, 5, 10.7, 15, 17.7].forEach((tv) => {
      ctx.fillText(`${tv}s`, toTX(tv), pB + 12);
    });
    ctx.restore();
  }

  /* ---------- Chapter 6: Q/R Tuning & Saturation Boundary (-> MPC) ---------- */

  function drawChapter6(ctx, region, state) {
    const ch6 = DATA.chapter6_experiments;
    const revealed = state.prediction !== null;
    const baseCase = ch6.cases[0];
    const cur = ch6.cases.find((c) => c.key === state.caseKey) || ch6.cases[3];

    const topH = Math.round(region.h * 0.58);
    const botY = region.y + topH + 6;
    const botH = region.h - topH - 10;

    const view = createWorldView(
      { x: region.x, y: region.y, w: region.w, h: topH },
      { xMin: -2.4, xMax: 16.5, yMin: -6.5, yMax: 9.8 },
      { left: 40, right: 16, top: 14, bottom: 22 }
    );
    drawWorldGrid(ctx, view, 4, 4);

    drawPolylineWorld(ctx, view, DATA.meta.course, {
      color: C.ref,
      width: 2.0,
      dash: [6, 4],
    });
    drawWaypoints(ctx, view, DATA.meta.waypoints);

    // Baseline ghost trace for comparison
    if (cur.key !== "balanced") {
      drawPolylineWorld(ctx, view, baseCase.trace, {
        color: C.best,
        width: 1.9,
        alpha: 0.28,
      });
    }

    const activeColor = !cur.reached
      ? C.warn
      : cur.key === "high_q"
      ? C.purple
      : cur.key === "high_r"
      ? C.fb
      : C.best;

    if (revealed) {
      drawPolylineWorld(ctx, view, cur.trace, {
        color: activeColor,
        width: 3.3,
        halo: true,
      });

      if (cur.key === "high_speed") {
        // Annotate saturation excursion & MPC multi-step preview contrast
        const pApex = view.toPt([10.4, 6.7]);
        const pBlowout = view.toPt([13.2, 8.2]);
        drawPill(
          ctx,
          pBlowout.x,
          pBlowout.y - 10,
          "25km/h 顶死 ±45° 限幅 32 拍 · 甩出 6.76m!",
          {
            bg: "#fff7ed",
            border: "#fb923c",
            color: C.warn,
            font: `700 10.5px ${FONT}`,
            minX: view.left + 8,
            maxX: view.left + view.width - 8,
          }
        );

        drawPill(
          ctx,
          pApex.x - 105,
          pApex.y - 16,
          "MPC 升级：提前 N 步预瞄急弯 + 显式纳入 |δ|≤45° 减速入弯",
          {
            bg: "#eff6ff",
            border: "#60a5fa",
            color: "#1d4ed8",
            font: `700 10.5px ${FONT}`,
            minX: view.left + 8,
            maxX: view.left + view.width - 8,
          }
        );
      }
    } else {
      drawPill(
        ctx,
        view.left + view.width / 2,
        view.top + view.height / 2,
        "先在右侧预测 25km/h 高速冲入发卡急弯时标准 LQR 的命运",
        {
          bg: "rgba(255,255,255,0.96)",
          border: "#99f6e4",
          color: C.ink,
          font: `700 11.5px ${FONT}`,
          minX: view.left + 8,
          maxX: view.left + view.width - 8,
        }
      );
    }

    // Bottom: Steering Angle delta(t) with ±45° Saturation Band
    ctx.save();
    roundRectPath(ctx, region.x + 12, botY, region.w - 24, botH, 14);
    ctx.fillStyle = "#ffffff";
    ctx.fill();
    ctx.strokeStyle = "#dde5ef";
    ctx.lineWidth = 1.2;
    ctx.stroke();

    ctx.fillStyle = C.ink;
    ctx.font = `750 11.5px ${FONT}`;
    ctx.textAlign = "left";
    ctx.textBaseline = "top";
    ctx.fillText(
      `前轮转角 δ(t) 与 ±45° 机械限幅红线对比 (${revealed ? cur.title : "等待揭晓"})`,
      region.x + 26,
      botY + 9
    );

    const pL = region.x + 52;
    const pR = region.x + region.w - 28;
    const pT = botY + 32;
    const pB = botY + botH - 22;
    const pw = pR - pL;
    const ph = pB - pT;

    ctx.fillStyle = "#fbfdff";
    ctx.fillRect(pL, pT, pw, ph);

    // ±45° saturation lines
    const toTX = (t) => pL + (Math.min(18.1, t) / 18.1) * pw;
    const toDY = (deg) => pT + ph / 2 - (Math.max(-48, Math.min(48, deg)) / 50) * (ph / 2);

    ctx.strokeStyle = "rgba(220, 38, 38, 0.48)";
    ctx.setLineDash([5, 3]);
    ctx.lineWidth = 1.3;
    [45, -45].forEach((lim) => {
      ctx.beginPath();
      ctx.moveTo(pL, toDY(lim));
      ctx.lineTo(pR, toDY(lim));
      ctx.stroke();
    });
    ctx.setLineDash([]);

    ctx.strokeStyle = "#cbd6e4";
    ctx.strokeRect(pL, pT, pw, ph);

    if (revealed) {
      if (cur.key !== "balanced") {
        ctx.beginPath();
        baseCase.series.forEach(([t, , dl], i) => {
          const px = toTX(t);
          const py = toDY(dl);
          if (i === 0) ctx.moveTo(px, py);
          else ctx.lineTo(px, py);
        });
        ctx.strokeStyle = "rgba(15, 118, 110, 0.3)";
        ctx.lineWidth = 1.6;
        ctx.stroke();
      }

      ctx.beginPath();
      cur.series.forEach(([t, , dl], i) => {
        const px = toTX(t);
        const py = toDY(dl);
        if (i === 0) ctx.moveTo(px, py);
        else ctx.lineTo(px, py);
      });
      ctx.strokeStyle = activeColor;
      ctx.lineWidth = 2.4;
      ctx.stroke();
    }

    ctx.fillStyle = C.red;
    ctx.font = `650 9.5px ${MONO}`;
    ctx.textAlign = "right";
    ctx.fillText("+45°限幅", pL - 4, toDY(45) + 3);
    ctx.fillText("-45°限幅", pL - 4, toDY(-45) + 3);
    ctx.fillStyle = C.muted;
    ctx.fillText("0°", pL - 4, toDY(0) + 3);
    ctx.textAlign = "center";
    [0, 3, 8, 13, 18].forEach((tv) => {
      ctx.fillText(`${tv}s`, toTX(tv), pB + 12);
    });
    ctx.restore();
  }

  window.LQR_DRAW = {
    prepareCanvas,
    drawHero,
    drawChapter1,
    drawChapter2,
    hitTestChapter2,
    drawChapter3,
    drawChapter4,
    drawChapter5,
    drawChapter6,
  };
})();
