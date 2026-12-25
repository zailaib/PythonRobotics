/* Dual-domain (v, omega) <-> (x, y) circular arc mapping, Vs ∩ Vd dynamic
 * window loupe diagrams, candidate arc cost hit-testing, circle vs rectangle
 * narrow-gate collision footprints, receding-horizon closed-loop rollouts, and
 * U-shaped cul-de-sac trap views for the DWA wireframe.
 */
(() => {
  "use strict";

  const DATA = window.DWA_WIREFRAME;
  const FONT = '"Noto Sans SC", "PingFang SC", "Microsoft YaHei", "WenQuanYi Micro Hei", system-ui, sans-serif';
  const MONO = "ui-monospace, SFMono-Regular, Menlo, Consolas, monospace";

  const C = {
    ink: "#14213d",
    inkSoft: "#475569",
    muted: "#8792a2",
    grid: "#e6edf5",
    best: "#0f766e",
    fan: "#10b981",
    collide: "#dc2626",
    warn: "#c2410c",
    goal: "#1d4ed8",
    ob: "#1e293b",
    purple: "#6d28d9",
  };

  let ch3HitTargets = [];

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
    bounds = { xMin: -2.2, xMax: 16.2, yMin: -2.0, yMax: 17.2 },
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

  function drawWorldGrid(ctx, view, stepX = 2, stepY = 2, maxGridY = 15.5) {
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

  function drawObstacles(ctx, view, obs, inflateRadius = 0.0) {
    ctx.save();
    ctx.beginPath();
    ctx.rect(view.left, view.top, view.width, view.height);
    ctx.clip();

    obs.forEach(([ox, oy]) => {
      const p = view.toPt([ox, oy]);
      if (inflateRadius > 0) {
        ctx.beginPath();
        ctx.arc(p.x, p.y, inflateRadius * view.scale, 0, Math.PI * 2);
        ctx.fillStyle = "rgba(220, 38, 38, 0.08)";
        ctx.fill();
        ctx.setLineDash([4, 3]);
        ctx.strokeStyle = "rgba(220, 38, 38, 0.42)";
        ctx.lineWidth = 1.2;
        ctx.stroke();
        ctx.setLineDash([]);
      }
      ctx.beginPath();
      ctx.arc(p.x, p.y, 4.8, 0, Math.PI * 2);
      ctx.fillStyle = C.ob;
      ctx.fill();
      ctx.lineWidth = 1.4;
      ctx.strokeStyle = "#fff";
      ctx.stroke();
    });
    ctx.restore();
  }

  function drawGoalTarget(ctx, view, goal, radiusM = 1.0, label = "目标 (10, 10)") {
    const p = view.toPt(goal);
    ctx.save();
    ctx.beginPath();
    ctx.rect(view.left, view.top, view.width, view.height);
    ctx.clip();

    ctx.beginPath();
    ctx.arc(p.x, p.y, radiusM * view.scale, 0, Math.PI * 2);
    ctx.fillStyle = "rgba(29, 78, 216, 0.09)";
    ctx.fill();
    ctx.setLineDash([5, 3]);
    ctx.strokeStyle = "rgba(29, 78, 216, 0.55)";
    ctx.lineWidth = 1.4;
    ctx.stroke();
    ctx.setLineDash([]);

    ctx.translate(p.x, p.y);
    ctx.rotate(Math.PI / 4);
    ctx.fillStyle = C.goal;
    ctx.fillRect(-6, -6, 12, 12);
    ctx.strokeStyle = "#fff";
    ctx.lineWidth = 1.8;
    ctx.strokeRect(-6, -6, 12, 12);
    ctx.restore();

    if (label) {
      drawPill(ctx, p.x - 12, p.y - 22, label, {
        bg: "#eaf1ff",
        border: "#93c5fd",
        color: "#1e40af",
        font: `700 9.5px ${MONO}`,
        minX: view.left + 6,
        maxX: view.left + view.width - 6,
      });
    }
  }

  function drawRobotBody(ctx, view, pose, options = {}) {
    const [x, y, yawDeg] = pose;
    const p = view.toPt([x, y]);
    const yawRad = (yawDeg * Math.PI) / 180;
    const shape = options.shape || "rectangle";
    const color = options.color || C.best;

    ctx.save();
    ctx.beginPath();
    ctx.rect(view.left, view.top, view.width, view.height);
    ctx.clip();
    ctx.globalAlpha = options.alpha ?? 1.0;

    if (shape === "circle") {
      const rPx = (options.radiusM || 1.0) * view.scale;
      ctx.beginPath();
      ctx.arc(p.x, p.y, rPx, 0, Math.PI * 2);
      ctx.fillStyle = options.fill || "rgba(29, 78, 216, 0.14)";
      ctx.fill();
      ctx.lineWidth = 2.0;
      ctx.strokeStyle = color;
      ctx.stroke();

      drawArrowScreen(
        ctx,
        p.x,
        p.y,
        p.x + Math.cos(yawRad) * rPx,
        p.y - Math.sin(yawRad) * rPx,
        color,
        2.2
      );
    } else {
      const lenPx = Math.max(14, (options.lengthM || 1.2) * view.scale);
      const widPx = Math.max(8, (options.widthM || 0.5) * view.scale);
      ctx.save();
      ctx.translate(p.x, p.y);
      ctx.rotate(-yawRad);
      ctx.fillStyle = options.fill || "rgba(15, 118, 110, 0.22)";
      ctx.fillRect(-lenPx / 2, -widPx / 2, lenPx, widPx);
      ctx.lineWidth = 2.0;
      ctx.strokeStyle = color;
      ctx.strokeRect(-lenPx / 2, -widPx / 2, lenPx, widPx);
      ctx.restore();

      drawArrowScreen(
        ctx,
        p.x,
        p.y,
        p.x + Math.cos(yawRad) * (lenPx * 0.72),
        p.y - Math.sin(yawRad) * (lenPx * 0.72),
        color,
        2.0
      );
    }
    ctx.restore();
  }

  /* ---------- Overview ---------- */

  function drawOverview(ctx, region) {
    const ch5 = DATA.chapter5_closed_loop;
    const snap = ch5.snapshots[2]; // t = 11.6s mid-field weaving
    const view = createWorldView(
      region,
      { xMin: -2.2, xMax: 16.2, yMin: -2.0, yMax: 17.5 },
      { left: 36, right: 14, top: 12, bottom: 22 }
    );
    drawWorldGrid(ctx, view, 5, 5, 15.5);

    drawObstacles(ctx, view, DATA.meta.obstacles, 0.0);
    drawGoalTarget(ctx, view, DATA.meta.goal, 1.0, "目标 (10,10)");

    drawPolylineWorld(ctx, view, ch5.full_trace, { color: C.best, width: 3.0, halo: true });

    snap.fan_arcs.forEach((arc) => {
      drawPolylineWorld(ctx, view, arc.pts, {
        color: arc.collides ? C.collide : C.fan,
        width: 1.5,
        dash: arc.collides ? [3, 3] : [],
        alpha: 0.7,
      });
    });
    drawPolylineWorld(ctx, view, snap.best_arc, { color: "#047857", width: 3.0 });

    const yawDeg = (snap.state[2] * 180) / Math.PI;
    drawRobotBody(ctx, view, [snap.state[0], snap.state[1], yawDeg], {
      shape: "rectangle",
      color: "#047857",
    });

    drawPill(
      ctx,
      view.left + view.width / 2,
      view.top + 15,
      `每 0.1s 裁剪约 320 条圆弧滚动择优 → ${ch5.sim_time}s 平顺穿过 15 桩障碍场！`,
      { bg: "rgba(230, 245, 242, 0.96)", border: "#86efac", color: "#115e59" }
    );
  }

  /* ---------- Chapter 1: (v, omega) <-> (x, y) Circular Arc Mapping ---------- */

  function drawVelocityPanelCh1(ctx, box, ch1, activeIdx) {
    ctx.save();
    roundRectPath(ctx, box.x + 6, box.y + 8, box.w - 12, box.h - 16, 15);
    ctx.fillStyle = "#f8fafc";
    ctx.fill();
    ctx.strokeStyle = "#cbd6e4";
    ctx.lineWidth = 1.2;
    ctx.stroke();

    ctx.fillStyle = C.ink;
    ctx.font = `800 12px ${FONT}`;
    ctx.textAlign = "center";
    ctx.fillText("速度控制空间 (v, ω) 面板", box.x + box.w / 2, box.y + 28);

    const m = { left: 48, right: 20, top: 52, bottom: 44 };
    const px = box.x + m.left;
    const py = box.y + m.top;
    const pw = box.w - m.left - m.right;
    const ph = box.h - m.top - m.bottom;

    const vMin = -0.6;
    const vMax = 1.1;
    const wMin = -46.0;
    const wMax = 46.0;
    const toX = (v) => px + ((v - vMin) / (vMax - vMin)) * pw;
    const toY = (w) => py + ph - ((w - wMin) / (wMax - wMin)) * ph;

    ctx.fillStyle = "#ffffff";
    ctx.fillRect(px, py, pw, ph);
    ctx.strokeStyle = "#dbe3ee";
    ctx.strokeRect(px, py, pw, ph);

    // Vs [-0.5, 1.0] x [-40, +40] envelope
    const vsX0 = toX(-0.5);
    const vsX1 = toX(1.0);
    const vsY0 = toY(40.0);
    const vsY1 = toY(-40.0);
    ctx.fillStyle = "rgba(15, 118, 110, 0.06)";
    ctx.fillRect(vsX0, vsY0, vsX1 - vsX0, vsY1 - vsY0);
    ctx.strokeStyle = "#64748b";
    ctx.setLineDash([5, 4]);
    ctx.lineWidth = 1.5;
    ctx.strokeRect(vsX0, vsY0, vsX1 - vsX0, vsY1 - vsY0);
    ctx.setLineDash([]);

    // Zero axes v = 0 and omega = 0
    ctx.strokeStyle = "#cbd5e1";
    ctx.lineWidth = 1.4;
    ctx.beginPath();
    ctx.moveTo(toX(0), py);
    ctx.lineTo(toX(0), py + ph);
    ctx.moveTo(px, toY(0));
    ctx.lineTo(px + pw, toY(0));
    ctx.stroke();

    ctx.font = `600 9.5px ${FONT}`;
    ctx.fillStyle = C.muted;
    ctx.textAlign = "left";
    ctx.fillText("v=0 原地旋转轴", toX(0) + 4, py + 12);
    ctx.fillText("ω=0 直线轴", px + 6, toY(0) - 7);

    // 5 sample points
    ch1.samples.forEach((s, idx) => {
      const sx = toX(s.v);
      const sy = toY(s.omega_deg);
      const isCur = idx === activeIdx;

      if (isCur) {
        ctx.beginPath();
        ctx.arc(sx, sy, 14, 0, Math.PI * 2);
        ctx.fillStyle = "rgba(15, 118, 110, 0.18)";
        ctx.fill();
      }
      ctx.beginPath();
      ctx.arc(sx, sy, isCur ? 8.5 : 6.8, 0, Math.PI * 2);
      ctx.fillStyle = isCur ? C.best : "#64748b";
      ctx.fill();
      ctx.lineWidth = 2;
      ctx.strokeStyle = "#fff";
      ctx.stroke();

      ctx.font = `750 9.5px ${MONO}`;
      ctx.fillStyle = "#fff";
      ctx.textAlign = "center";
      ctx.textBaseline = "middle";
      ctx.fillText(`${idx + 1}`, sx, sy + 0.5);
    });

    ctx.font = `500 9.5px ${MONO}`;
    ctx.fillStyle = C.muted;
    ctx.textAlign = "center";
    ctx.textBaseline = "top";
    [-0.5, 0.0, 0.5, 1.0].forEach((v) => ctx.fillText(`${v}m/s`, toX(v), py + ph + 6));
    ctx.textAlign = "right";
    ctx.textBaseline = "middle";
    [-40, -20, 0, 20, 40].forEach((w) => ctx.fillText(`${w}°`, px - 5, toY(w)));

    ctx.font = `700 10px ${FONT}`;
    ctx.fillStyle = C.inkSoft;
    ctx.textAlign = "center";
    ctx.fillText("线速度 v [m/s] (负值=倒车)", px + pw / 2, box.y + box.h - 14);
    ctx.restore();
  }

  function drawChapter1(ctx, region, state) {
    const ch1 = DATA.chapter1_mapping;
    const cur = ch1.samples[state.sampleIdx] || ch1.samples[1];

    const leftW = Math.round(region.w * 0.54);
    const worldBox = { x: region.x, y: region.y, w: leftW, h: region.h };
    const velBox = { x: region.x + leftW, y: region.y, w: region.w - leftW, h: region.h };

    const view = createWorldView(
      worldBox,
      { xMin: -2.0, xMax: 3.5, yMin: -1.6, yMax: 3.4 },
      { left: 38, right: 12, top: 18, bottom: 26 }
    );
    drawWorldGrid(ctx, view, 1, 1, 2.8);

    // Inactive arcs in light dashed grey
    ch1.samples.forEach((s, idx) => {
      if (idx === state.sampleIdx) return;
      drawPolylineWorld(ctx, view, s.arc_pts, {
        color: "#cbd5e1",
        width: 1.7,
        dash: [4, 4],
      });
    });

    // Start robot at (0, 0, 22.5 deg)
    drawRobotBody(ctx, view, ch1.x0, {
      shape: "rectangle",
      lengthM: 0.7,
      widthM: 0.34,
      color: "#64748b",
      fill: "rgba(100, 116, 139, 0.18)",
    });

    // Active 3.0s trajectory
    if (cur.key === "spin_in_place") {
      const p0 = view.toPt([0, 0]);
      ctx.save();
      ctx.strokeStyle = C.best;
      ctx.lineWidth = 2.8;
      ctx.beginPath();
      ctx.arc(p0.x, p0.y, 28, (-22.5 * Math.PI) / 180, (-136.5 * Math.PI) / 180, true);
      ctx.stroke();
      ctx.restore();
    } else {
      drawPolylineWorld(ctx, view, cur.arc_pts, { color: C.best, width: 3.4, halo: true });
    }

    drawRobotBody(ctx, view, cur.end_pose, {
      shape: "rectangle",
      lengthM: 0.7,
      widthM: 0.34,
      color: C.best,
    });

    const rTxt =
      cur.turn_radius_m === null
        ? "R = ∞ (笔直射线)"
        : cur.turn_radius_m === 0
          ? "R = 0m (原地左转 +114°)"
          : `曲率半径 R = |v/ω| = ${cur.turn_radius_m.toFixed(2)}m`;

    const shortName = cur.label.split(" (")[0];
    drawPill(ctx, view.left + view.width / 2, view.top + 16, `${shortName} · ${rTxt}`, {
      bg: "#eaf8f1",
      border: "#86efac",
      color: "#065f46",
      minX: view.left + 6,
      maxX: view.left + view.width - 6,
    });

    drawVelocityPanelCh1(ctx, velBox, ch1, state.sampleIdx);
  }

  /* ---------- Chapter 2: Dynamic Window Vs ∩ Vd = dw ---------- */

  function drawChapter2(ctx, region, state) {
    const ch2 = DATA.chapter2_window;
    const preset = ch2.presets[state.presetIdx] || ch2.presets[1];

    const m = { left: 56, right: 26, top: 44, bottom: 38 };
    const px = region.x + m.left;
    const py = region.y + m.top;
    const pw = region.w - m.left - m.right;
    const ph = region.h - m.top - m.bottom;

    const vMin = -0.62;
    const vMax = 1.15;
    const wMin = -46.0;
    const wMax = 46.0;
    const toX = (v) => px + ((v - vMin) / (vMax - vMin)) * pw;
    const toY = (w) => py + ph - ((w - wMin) / (wMax - wMin)) * ph;

    ctx.save();
    ctx.fillStyle = "#fbfdff";
    ctx.fillRect(px, py, pw, ph);
    ctx.strokeStyle = "#cbd6e4";
    ctx.lineWidth = 1.2;
    ctx.strokeRect(px, py, pw, ph);

    // Background grid
    for (let gv = -0.5; gv <= 1.01; gv += 0.25) {
      const gx = toX(gv);
      ctx.strokeStyle = Math.abs(gv) < 1e-6 ? "#cbd5e1" : C.grid;
      ctx.beginPath();
      ctx.moveTo(gx, py);
      ctx.lineTo(gx, py + ph);
      ctx.stroke();
    }
    for (let gw = -40; gw <= 40; gw += 20) {
      const gy = toY(gw);
      ctx.strokeStyle = Math.abs(gw) < 1e-6 ? "#cbd5e1" : C.grid;
      ctx.beginPath();
      ctx.moveTo(px, gy);
      ctx.lineTo(px + pw, gy);
      ctx.stroke();
    }

    // 1. Static hardware spec window Vs [-0.5, 1.0] x [-40, 40]
    const vsL = toX(ch2.vs[0]);
    const vsR = toX(ch2.vs[1]);
    const vsT = toY(ch2.vs[3]);
    const vsB = toY(ch2.vs[2]);
    ctx.fillStyle = "rgba(148, 163, 184, 0.10)";
    ctx.fillRect(vsL, vsT, vsR - vsL, vsB - vsT);
    ctx.strokeStyle = "#64748b";
    ctx.setLineDash([6, 4]);
    ctx.lineWidth = 2.0;
    ctx.strokeRect(vsL, vsT, vsR - vsL, vsB - vsT);
    ctx.setLineDash([]);

    ctx.font = `750 11px ${FONT}`;
    ctx.fillStyle = "#475569";
    ctx.textAlign = "left";
    ctx.fillText("硬件总极值窗 Vs = [-0.5, 1.0] m/s × [-40°, +40°]/s (共 120,000 个离散格点)", vsL + 10, vsT + 18);

    // 2. Dynamic motor reachability window Vd (may exceed Vs at boundary!)
    const vdL = toX(preset.vd[0]);
    const vdR = toX(preset.vd[1]);
    const vdT = toY(preset.vd[3]);
    const vdB = toY(preset.vd[2]);
    ctx.fillStyle = "rgba(29, 78, 216, 0.12)";
    ctx.fillRect(vdL, vdT, Math.max(8, vdR - vdL), Math.max(8, vdB - vdT));
    ctx.strokeStyle = C.goal;
    ctx.setLineDash([3, 2]);
    ctx.lineWidth = 2.0;
    ctx.strokeRect(vdL, vdT, Math.max(8, vdR - vdL), Math.max(8, vdB - vdT));
    ctx.setLineDash([]);

    // 3. Intersection dw = Vs ∩ Vd
    const dwL = toX(preset.dw[0]);
    const dwR = toX(preset.dw[1]);
    const dwT = toY(preset.dw[3]);
    const dwB = toY(preset.dw[2]);
    ctx.fillStyle = "rgba(4, 120, 87, 0.34)";
    ctx.fillRect(dwL, dwT, Math.max(6, dwR - dwL), Math.max(6, dwB - dwT));
    ctx.strokeStyle = "#047857";
    ctx.lineWidth = 2.4;
    ctx.strokeRect(dwL, dwT, Math.max(6, dwR - dwL), Math.max(6, dwB - dwT));

    // Magnifier loupe card in bottom-left empty quadrant [-0.55..-0.05, -38..-6]
    const loupeX = px + 22;
    const loupeY = py + ph - 178;
    const loupeW = 248;
    const loupeH = 156;

    // Leader line from dw box to loupe card
    ctx.strokeStyle = "rgba(4, 120, 87, 0.45)";
    ctx.setLineDash([4, 3]);
    ctx.lineWidth = 1.5;
    ctx.beginPath();
    ctx.moveTo((dwL + dwR) / 2, dwB);
    ctx.lineTo(loupeX + loupeW - 24, loupeY + 20);
    ctx.stroke();
    ctx.setLineDash([]);

    roundRectPath(ctx, loupeX, loupeY, loupeW, loupeH, 12);
    ctx.fillStyle = "rgba(255, 255, 255, 0.97)";
    ctx.fill();
    ctx.strokeStyle = "#047857";
    ctx.lineWidth = 1.6;
    ctx.stroke();

    ctx.fillStyle = "#065f46";
    ctx.font = `750 10.5px ${FONT}`;
    ctx.textAlign = "left";
    ctx.fillText(`🔍 放大镜：当前动态窗口 dw = Vs ∩ Vd`, loupeX + 12, loupeY + 20);

    // Draw zoomed discrete grid inside loupe
    const gx0 = loupeX + 18;
    const gy0 = loupeY + 36;
    const gw = loupeW - 36;
    const gh = 72;
    ctx.fillStyle = "#eaf8f1";
    ctx.fillRect(gx0, gy0, gw, gh);
    ctx.strokeStyle = "#047857";
    ctx.strokeRect(gx0, gy0, gw, gh);

    const colsShow = preset.key === "near_limit" ? 3 : 4;
    const rowsShow = preset.key === "near_limit" ? 6 : 8;
    for (let r = 0; r < rowsShow; r++) {
      for (let c = 0; c < colsShow; c++) {
        const dx = gx0 + ((c + 0.5) / colsShow) * gw;
        const dy = gy0 + ((r + 0.5) / rowsShow) * gh;
        ctx.beginPath();
        ctx.arc(dx, dy, 2.4, 0, Math.PI * 2);
        ctx.fillStyle = "#047857";
        ctx.fill();
      }
    }

    ctx.font = `650 9.5px ${MONO}`;
    ctx.fillStyle = C.ink;
    ctx.fillText(`v ∈ [${preset.dw[0].toFixed(2)}, ${preset.dw[1].toFixed(2)}] m/s`, loupeX + 12, loupeY + 124);
    ctx.fillText(
      `ω ∈ [${preset.dw[2].toFixed(1)}°, ${preset.dw[3].toFixed(1)}°]/s (${preset.n_candidates} 格)`,
      loupeX + 12,
      loupeY + 142
    );

    // Callout pill right next to active dw box
    const pillOffY = preset.key === "near_limit" ? 34 : -24;
    drawPill(
      ctx,
      (dwL + dwR) / 2,
      (preset.key === "near_limit" ? dwB : dwT) + pillOffY,
      preset.key === "near_limit"
        ? `极速边界截断! Vd 越界部分被 Vs 削平 → 仅剩 ${preset.n_candidates} 格`
        : `当前可达小窗 dw: 仅需评估 ${preset.n_candidates} 条轨迹!`,
      {
        bg: "#eaf8f1",
        border: "#047857",
        color: "#065f46",
        font: `700 10px ${MONO}`,
        minX: px + 8,
        maxX: px + pw - 8,
      }
    );

    // Axis ticks
    ctx.font = `500 10px ${MONO}`;
    ctx.fillStyle = C.muted;
    ctx.textAlign = "center";
    ctx.textBaseline = "top";
    [-0.5, -0.25, 0.0, 0.25, 0.5, 0.75, 1.0].forEach((v) =>
      ctx.fillText(`${v}m/s`, toX(v), py + ph + 6)
    );
    ctx.textAlign = "right";
    ctx.textBaseline = "middle";
    [-40, -20, 0, 20, 40].forEach((w) => ctx.fillText(`${w}°/s`, px - 6, toY(w)));
    ctx.restore();

    drawPill(
      ctx,
      region.x + region.w / 2,
      region.y + 18,
      `动态窗口裁剪：120,000 格全局速度盘 → 本拍仅 ${preset.n_candidates} 个物理可达候选（提速 ${Math.round(120000 / preset.n_candidates)} 倍！）`,
      { bg: "#e6f5f2", border: "#86efac", color: "#115e59" }
    );
  }

  /* ---------- Chapter 3: Direct Canvas Hit-Testing on 4 Candidate Arcs ---------- */

  function hitTestChapter3(px, py) {
    let bestId = null;
    let bestDist = Infinity;
    for (const t of ch3HitTargets) {
      const d = Math.hypot(px - t.x, py - t.y);
      if (d <= t.r && d < bestDist) {
        bestDist = d;
        bestId = t.id;
      }
    }
    return bestId;
  }

  function drawChapter3(ctx, region, state) {
    const ch3 = DATA.chapter3_hit_test;
    const revealed = state.pickedId !== null;
    const view = createWorldView(
      region,
      { xMin: -0.6, xMax: 6.8, yMin: 0.3, yMax: 6.5 },
      { left: 42, right: 18, top: 18, bottom: 26 }
    );
    drawWorldGrid(ctx, view, 1, 1, 5.8);

    ch3HitTargets = [];

    // Goal direction guide ray toward (10, 10)
    const pRob = view.toPt([ch3.robot_pose[0], ch3.robot_pose[1]]);
    const pGoalRay = view.toPt([6.4, 6.1]);
    ctx.save();
    ctx.beginPath();
    ctx.rect(view.left, view.top, view.width, view.height);
    ctx.clip();
    drawArrowScreen(ctx, pRob.x, pRob.y, pGoalRay.x, pGoalRay.y, "rgba(29, 78, 216, 0.35)", 1.8, [6, 4]);
    ctx.restore();
    drawPill(ctx, pGoalRay.x - 66, pGoalRay.y + 18, "↗ 指向目标 (10, 10)", {
      bg: "#eaf1ff",
      border: "#93c5fd",
      color: "#1e40af",
      font: `650 9.5px ${MONO}`,
    });

    // Obstacles with r=1.0m red inflation rings
    drawObstacles(ctx, view, ch3.obstacles, ch3.robot_radius);

    // Robot circle footprint at (2.1, 1.8, 32 deg)
    drawRobotBody(ctx, view, ch3.robot_pose, {
      shape: "circle",
      radiusM: ch3.robot_radius,
      color: C.ink,
      fill: "rgba(20, 33, 61, 0.08)",
    });

    const labelOffsets = {
      Arc_A: { dx: -16, dy: -26 },
      Arc_B: { dx: 74, dy: -8 },
      Arc_C: { dx: 72, dy: 14 },
      Arc_D: { dx: -74, dy: -16 },
    };

    ch3.candidates.forEach((cand) => {
      const pTip = view.toPt(cand.tip_xy);
      ch3HitTargets.push({ id: cand.id, x: pTip.x, y: pTip.y, r: 26 });

      const isBest = cand.id === ch3.best_id;
      const isPicked = cand.id === state.pickedId;

      let col = "#334155";
      let dash = [];
      let lw = 2.6;
      let bg = "rgba(255,255,255,0.96)";
      let border = "#64748b";

      if (revealed) {
        if (cand.collides) {
          col = C.collide;
          dash = [5, 3];
          bg = "#fff1f0";
          border = "#f2c1bc";
        } else if (isBest) {
          col = "#047857";
          lw = 3.6;
          bg = "#eaf8f1";
          border = "#047857";
        } else if (isPicked) {
          col = C.warn;
          bg = "#fff7ed";
          border = "#fdba74";
        } else {
          col = "#64748b";
        }
      }

      drawPolylineWorld(ctx, view, cand.arc_pts, {
        color: col,
        width: lw,
        dash,
        halo: revealed && isBest,
      });

      // Clickable tip target ring
      ctx.save();
      ctx.beginPath();
      ctx.arc(pTip.x, pTip.y, 12.5, 0, Math.PI * 2);
      ctx.fillStyle = revealed && isBest ? "rgba(4, 120, 87, 0.18)" : "rgba(15, 118, 110, 0.09)";
      ctx.fill();
      ctx.strokeStyle = border;
      ctx.lineWidth = 1.5;
      ctx.stroke();

      ctx.beginPath();
      ctx.arc(pTip.x, pTip.y, 6.2, 0, Math.PI * 2);
      ctx.fillStyle = col;
      ctx.fill();
      ctx.lineWidth = 2;
      ctx.strokeStyle = "#fff";
      ctx.stroke();
      ctx.restore();

      const off = labelOffsets[cand.id];
      const shortName = cand.id.replace("Arc_", "弧 ");
      const txt = revealed
        ? cand.collides
          ? `${shortName}: J = ∞ (碰障否决!)`
          : `${shortName}: J = ${cand.final_cost.toFixed(3)}`
        : `点击 ${shortName} (v=${cand.v}, ω=${cand.omega_deg >= 0 ? "+" : ""}${cand.omega_deg}°)`;
      drawPill(ctx, pTip.x + off.dx, pTip.y + off.dy, txt, {
        bg,
        border,
        color: col,
        font: `650 9.5px ${MONO}`,
        minX: view.left + 6,
        maxX: view.left + view.width - 6,
      });
    });

    drawPill(
      ctx,
      view.left + view.width / 2,
      view.top + 16,
      revealed
        ? "揭晓：弧 C 闯入红圈触发 ∞ 否决，弧 B 擦边被 1/min_r 罚高分，弧 A 综合 1.126 胜出！"
        : "直接点击画布上的四条 3 秒候选圆弧末端（弧 A ~ 弧 D），预测谁的总代价 J 最低！",
      { bg: "rgba(230, 245, 242, 0.96)", border: "#86efac", color: "#115e59" }
    );
  }

  /* ---------- Chapter 4: Circle (d=2.0m) vs Rectangle (1.2x0.5m) Narrow Gate ---------- */

  function drawChapter4(ctx, region, state) {
    const ch4 = DATA.chapter4_footprints;
    const view = createWorldView(
      region,
      { xMin: -1.6, xMax: 11.8, yMin: -1.2, yMax: 12.2 },
      { left: 42, right: 18, top: 18, bottom: 26 }
    );
    drawWorldGrid(ctx, view, 2, 2, 10.5);

    const isCircle = state.robotType === "circle";
    drawObstacles(ctx, view, ch4.obstacles, isCircle ? 1.0 : 0.0);
    drawGoalTarget(ctx, view, ch4.goal, 1.0, "目标 (10, 10)");

    // Gate width dimension annotation between (3.8, 5.2) and (5.0, 4.0)
    const pG1 = view.toPt([3.8, 5.2]);
    const pG2 = view.toPt([5.0, 4.0]);
    ctx.save();
    ctx.strokeStyle = "#b45309";
    ctx.setLineDash([3, 3]);
    ctx.lineWidth = 1.6;
    ctx.beginPath();
    ctx.moveTo(pG1.x, pG1.y);
    ctx.lineTo(pG2.x, pG2.y);
    ctx.stroke();
    ctx.restore();
    drawPill(ctx, (pG1.x + pG2.x) / 2 + 68, (pG1.y + pG2.y) / 2 - 14, `双柱窄门宽 ${ch4.gate_width_m.toFixed(2)}m`, {
      bg: "#fff7e8",
      border: "#f1d7ac",
      color: "#b45309",
      font: `700 9.5px ${MONO}`,
    });

    if (isCircle) {
      drawPolylineWorld(ctx, view, ch4.circle.trace, { color: C.warn, width: 2.8, halo: true });
      const endPt = ch4.circle.trace[ch4.circle.trace.length - 1];
      drawRobotBody(ctx, view, [endPt[0], endPt[1], 45.0], {
        shape: "circle",
        radiusM: 1.0,
        color: C.collide,
        fill: "rgba(220, 38, 38, 0.14)",
      });
      const pJam = view.toPt(endPt);
      drawPill(ctx, pJam.x - 42, pJam.y + 34, "直径 2.0m > 门宽 1.70m · 被彻底挡在门外!", {
        bg: "#fff1f0",
        border: "#f2c1bc",
        color: "#b42318",
      });
    } else {
      drawPolylineWorld(ctx, view, ch4.circle.trace, {
        color: "#94a3b8",
        width: 1.8,
        dash: [4, 4],
        alpha: 0.55,
      });
      drawPolylineWorld(ctx, view, ch4.rectangle.trace, { color: C.best, width: 3.2, halo: true });
      // Show sleek 1.2m x 0.5m rectangular body passing cleanly right through gate center (4.4, 4.6, 45 deg)!
      drawRobotBody(ctx, view, [4.4, 4.6, 45.0], {
        shape: "rectangle",
        lengthM: 1.2,
        widthM: 0.5,
        color: "#047857",
        fill: "rgba(4, 120, 87, 0.25)",
      });
      const pPass = view.toPt([4.4, 4.6]);
      drawPill(ctx, pPass.x - 76, pPass.y - 24, "车宽仅 0.5m · 局部系判碰丝滑穿门!", {
        bg: "#eaf8f1",
        border: "#86efac",
        color: "#065f46",
      });
    }

    drawPill(
      ctx,
      view.left + view.width / 2,
      view.top + 16,
      isCircle
        ? "圆形包络 RobotType.circle (直径 2.0m)：外接圆过于保守，把原本可过的 1.70m 门洞判成死路！"
        : `矩形包络 RobotType.rectangle (1.2m×0.5m)：精确变换 local_ob，${ch4.rectangle.sim_time}s 直穿门洞抵达终点！`,
      {
        bg: isCircle ? "#fff1f0" : "#eaf8f1",
        border: isCircle ? "#f2c1bc" : "#86efac",
        color: isCircle ? "#b42318" : "#065f46",
      }
    );
  }

  /* ---------- Chapter 5: Receding Horizon Closed-Loop + v(t)/omega(t) Chart ---------- */

  function drawVelocitySeriesChart(ctx, box, series, activeTimeS, totalSimTime) {
    const m = { left: 48, right: 46, top: 24, bottom: 26 };
    const plotX = box.x + m.left;
    const plotY = box.y + m.top;
    const plotW = box.w - m.left - m.right;
    const plotH = box.h - m.top - m.bottom;

    ctx.save();
    ctx.fillStyle = C.inkSoft;
    ctx.font = `700 11px ${FONT}`;
    ctx.textAlign = "left";
    ctx.textBaseline = "bottom";
    ctx.fillText(
      "滚动闭环控制曲线：青线线速度 v(t) [0→1.0 m/s 斜坡加速] · 紫线角速度 ω(t) [°/s]",
      plotX,
      plotY - 6
    );

    ctx.fillStyle = "#fbfdff";
    ctx.fillRect(plotX, plotY, plotW, plotH);
    ctx.strokeStyle = "#cbd6e4";
    ctx.strokeRect(plotX, plotY, plotW, plotH);

    const toX = (t) => plotX + (t / totalSimTime) * plotW;
    const toYV = (v) => plotY + plotH - ((v - -0.2) / 1.35) * plotH;
    const toYW = (w) => plotY + plotH - ((w - -42.0) / 84.0) * plotH;

    // v(t) curve
    ctx.strokeStyle = C.best;
    ctx.lineWidth = 2.5;
    ctx.beginPath();
    series.forEach(([t, v], i) => {
      if (i === 0) ctx.moveTo(toX(t), toYV(v));
      else ctx.lineTo(toX(t), toYV(v));
    });
    ctx.stroke();

    // omega(t) curve
    ctx.strokeStyle = C.purple;
    ctx.lineWidth = 1.7;
    ctx.globalAlpha = 0.78;
    ctx.beginPath();
    series.forEach(([t, , w], i) => {
      if (i === 0) ctx.moveTo(toX(t), toYW(w));
      else ctx.lineTo(toX(t), toYW(w));
    });
    ctx.stroke();
    ctx.globalAlpha = 1.0;

    // Active time cursor
    const curX = toX(activeTimeS);
    ctx.strokeStyle = "#dc2626";
    ctx.setLineDash([4, 3]);
    ctx.lineWidth = 1.6;
    ctx.beginPath();
    ctx.moveTo(curX, plotY);
    ctx.lineTo(curX, plotY + plotH);
    ctx.stroke();
    ctx.setLineDash([]);

    ctx.font = `500 9.5px ${MONO}`;
    ctx.fillStyle = C.best;
    ctx.textAlign = "right";
    ctx.textBaseline = "middle";
    [0.0, 0.5, 1.0].forEach((v) => ctx.fillText(`${v.toFixed(1)}m/s`, plotX - 5, toYV(v)));

    ctx.fillStyle = C.purple;
    ctx.textAlign = "left";
    [-30, 0, 30].forEach((w) => ctx.fillText(`${w}°/s`, plotX + plotW + 5, toYW(w)));

    ctx.fillStyle = C.muted;
    ctx.textAlign = "center";
    ctx.textBaseline = "top";
    [0, 5, 10, 15, 20, totalSimTime].forEach((t) =>
      ctx.fillText(`${t}s`, toX(t), plotY + plotH + 5)
    );
    ctx.restore();
  }

  function drawChapter5(ctx, region, state) {
    const ch5 = DATA.chapter5_closed_loop;
    const snap = ch5.snapshots[state.snapIdx] || ch5.snapshots[2];

    const topH = Math.round(region.h * 0.64);
    const worldBox = { x: region.x, y: region.y, w: region.w, h: topH };
    const botBox = { x: region.x, y: region.y + topH + 4, w: region.w, h: region.h - topH - 4 };

    const view = createWorldView(
      worldBox,
      { xMin: -2.2, xMax: 16.2, yMin: -2.0, yMax: 17.5 },
      { left: 42, right: 18, top: 14, bottom: 24 }
    );
    drawWorldGrid(ctx, view, 5, 5, 15.5);

    drawObstacles(ctx, view, DATA.meta.obstacles, 0.0);
    drawGoalTarget(ctx, view, DATA.meta.goal, 1.0, "目标 (10,10)");

    // Full future reference faint + executed past trajectory bold
    drawPolylineWorld(ctx, view, ch5.full_trace, {
      color: "#cbd5e1",
      width: 1.8,
      dash: [4, 4],
    });
    const pastPts = ch5.full_trace.slice(0, snap.step + 1);
    drawPolylineWorld(ctx, view, pastPts, { color: C.best, width: 3.0, halo: true });

    // Candidate 3.0s dynamic window fan + chosen arc
    snap.fan_arcs.forEach((arc) => {
      drawPolylineWorld(ctx, view, arc.pts, {
        color: arc.collides ? C.collide : C.fan,
        width: 1.5,
        dash: arc.collides ? [3, 3] : [],
        alpha: 0.72,
      });
    });
    drawPolylineWorld(ctx, view, snap.best_arc, { color: "#047857", width: 3.2 });

    const yawDeg = (snap.state[2] * 180) / Math.PI;
    drawRobotBody(ctx, view, [snap.state[0], snap.state[1], yawDeg], {
      shape: "rectangle",
      color: "#047857",
    });

    drawPill(
      ctx,
      view.left + view.width / 2,
      view.top + 15,
      `t = ${snap.time_s.toFixed(1)}s (第 ${snap.step} 拍)：前瞻 3.0s 选出 u=[${snap.u_deg[0].toFixed(2)}m/s, ${snap.u_deg[1] >= 0 ? "+" : ""}${snap.u_deg[1].toFixed(1)}°/s] · 仅执行 0.1s!`,
      { bg: "#eaf8f1", border: "#86efac", color: "#065f46" }
    );

    drawVelocitySeriesChart(ctx, botBox, ch5.vel_series, snap.time_s, ch5.sim_time);
  }

  /* ---------- Chapter 6: Weight Tradeoffs & U-Shaped Local Minimum Trap ---------- */

  function drawChapter6(ctx, region, state) {
    const ch6 = DATA.chapter6_experiments;
    const baseCase = ch6.cases[0];
    const cur = ch6.cases.find((c) => c.key === state.caseKey) || ch6.cases[3];

    const view = createWorldView(
      region,
      { xMin: -2.2, xMax: 16.2, yMin: -2.0, yMax: 17.5 },
      { left: 42, right: 18, top: 18, bottom: 26 }
    );
    drawWorldGrid(ctx, view, 5, 5, 15.5);

    drawObstacles(ctx, view, cur.obstacles, 0.0);
    drawGoalTarget(ctx, view, ch6.goal, 1.0, "目标 (10, 10)");

    if (cur.key !== "balanced" && cur.key !== "u_trap") {
      drawPolylineWorld(ctx, view, baseCase.trace, {
        color: "#94a3b8",
        width: 1.9,
        dash: [5, 4],
        alpha: 0.6,
      });
    }

    if (cur.key === "u_trap") {
      // Connect U-wall pillars visually so the concave pocket shape is unmistakable
      const uLoop = [
        [4.3, 6.6],
        [5.0, 7.0],
        [5.8, 7.1],
        [6.5, 6.9],
        [6.9, 6.3],
        [6.9, 5.5],
        [6.6, 4.8],
        [6.2, 4.2],
        [5.5, 3.8],
        [4.7, 3.6],
      ];
      drawPolylineWorld(ctx, view, uLoop, {
        color: "rgba(220, 38, 38, 0.45)",
        width: 5.0,
      });

      // Global A* bypass guide hint arrow around outside of U-wall!
      const bypass = [
        [0.0, 0.0],
        [2.2, 6.8],
        [4.8, 8.8],
        [8.2, 9.6],
        [10.0, 10.0],
      ];
      drawPolylineWorld(ctx, view, bypass, {
        color: C.goal,
        width: 2.2,
        dash: [6, 4],
        alpha: 0.75,
      });
      const pHint = view.toPt([2.2, 10.6]);
      drawPill(ctx, pHint.x, pHint.y, "全局规划 (A*/RRT*) 外侧绕墙引导", {
        bg: "#eaf1ff",
        border: "#93c5fd",
        color: "#1e40af",
        font: `650 9.5px ${FONT}`,
      });
    }

    drawPolylineWorld(ctx, view, cur.trace, {
      color: cur.reached ? C.best : C.warn,
      width: 3.2,
      halo: true,
    });

    const endPt = cur.trace[cur.trace.length - 1];
    drawRobotBody(ctx, view, [endPt[0], endPt[1], 45.0], {
      shape: "rectangle",
      color: cur.reached ? "#047857" : C.collide,
    });

    if (cur.key === "u_trap") {
      const pPocket = view.toPt([5.7, 5.5]);
      const pLabel = view.toPt([10.6, 4.8]);
      drawArrowScreen(ctx, pLabel.x - 68, pLabel.y, pPocket.x + 12, pPocket.y, "#b42318", 1.6, [3, 3]);
      drawPill(ctx, pLabel.x, pLabel.y, "U 型凹兜局部极小值受困区!", {
        bg: "#fff1f0",
        border: "#f2c1bc",
        color: "#b42318",
      });
    }

    const banners = {
      balanced: `① 默认均衡权重 (gain_ob=1.0, T=3.0s)：外围稳健绕行 · ${cur.sim_time}s 安全抵达`,
      aggressive: `② 低避障权重 (gain_ob=0.18)：大胆穿插内缝抄近道 (${cur.sim_time}s)，但贴墙仅剩 15cm 余量！`,
      short_horizon: `③ 短预测时域 (predict_time=1.0s)：视野仅 1 米，临近障碍才急打方向拐弯`,
      u_trap: "④ U 型凹墙局部极小值陷阱：纯局部 DWA 贪图直线对准目标钻入死胡同受困！",
    };
    drawPill(ctx, view.left + view.width / 2, view.top + 16, banners[cur.key], {
      bg: cur.reached ? "#eaf8f1" : "#fff1f0",
      border: cur.reached ? "#86efac" : "#f2c1bc",
      color: cur.reached ? "#065f46" : "#b42318",
    });
  }

  window.DwaDraw = {
    prepareCanvas,
    drawOverview,
    drawChapter1,
    drawChapter2,
    drawChapter3,
    hitTestChapter3,
    drawChapter4,
    drawChapter5,
    drawChapter6,
  };
})();
