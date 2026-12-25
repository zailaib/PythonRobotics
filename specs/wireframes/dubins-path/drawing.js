/* Custom Canvas 2D visualizations for Dubins Path Planning (`dubins_path_basics`):
 * - Hero: 4 minimum-radius tangent circles (C_SL, C_SR, C_GL, C_GR) + 3-color LSL winner (9.48m)
 * - Ch1: Broken Euclidean straight line (5.66m, 180°/90° kinks) vs 4 tangent circles + LSL
 * - Ch2: 3-stage frame normalization: Global -> Start Local (0,0,0°) -> Unit Circle Polar (d, θ, α, β)
 * - Ch3: CSC outer vs inner cross tangents & overlapping-circle deadzone (D = 1.87m < 2R -> p² < 0!)
 * - Ch4: CCC three-circle kiss (`RLR` 6.81m vs `LSL` 9.12m), 2R-2R-D triangle & >180° reflex arc
 * - Ch5: 6-word tournament with direct canvas hit-testing (`LSL, RSL, RSR, LSR` + `RLR/LRL` >4R)
 * - Ch6: Curvature κ scaling (`R = 0.67 / 1.00 / 2.38m`) & "Back 1m -> 7.28m loop" bridge to Reeds-Shepp
 */
(() => {
  "use strict";

  const DATA = window.DUBINS_PATH_WIREFRAME;
  const FONT =
    '"Noto Sans SC", "PingFang SC", "Microsoft YaHei", "WenQuanYi Micro Hei", system-ui, sans-serif';
  const MONO = "ui-monospace, SFMono-Regular, Menlo, Consolas, monospace";

  const C = {
    ink: "#14213d",
    inkSoft: "#475569",
    muted: "#8692a4",
    grid: "#e7eef6",
    segL: "#0f766e",
    segS: "#d97706",
    segR: "#1d4ed8",
    circleL: "#0f766e",
    circleR: "#1d4ed8",
    warn: "#dc2626",
    purple: "#6d28d9",
    green: "#047857",
    red: "#b42318",
  };

  let ch5HitTargets = [];

  function modeColor(mode) {
    if (mode === "L") return C.segL;
    if (mode === "S") return C.segS;
    return C.segR;
  }

  function f2(v) {
    return (Math.round((Number(v) + 1e-9) * 100) / 100).toFixed(2);
  }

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
      { left: 36, right: 14, top: 14, bottom: 24 },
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

  function drawWorldGrid(ctx, view, stepX = 1, stepY = 1, unitSuffix = "m") {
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
      ctx.lineWidth = Math.abs(gx) < 1e-6 ? 1.4 : 1;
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
      ctx.lineWidth = Math.abs(gy) < 1e-6 ? 1.4 : 1;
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
    const labelEveryX = width / ((bounds.xMax - bounds.xMin) / stepX) < 34 ? stepX * 2 : stepX;
    for (
      let gx = Math.ceil(bounds.xMin / labelEveryX) * labelEveryX;
      gx <= bounds.xMax + 1e-6;
      gx += labelEveryX
    ) {
      const val = Math.abs(gx) < 1e-6 ? "0" : `${Number(gx.toFixed(1))}`;
      ctx.fillText(`${val}${unitSuffix}`, view.toX(gx), top + height + 5);
    }
    ctx.textAlign = "right";
    ctx.textBaseline = "middle";
    const labelEveryY = height / ((bounds.yMax - bounds.yMin) / stepY) < 26 ? stepY * 2 : stepY;
    for (
      let gy = Math.ceil(bounds.yMin / labelEveryY) * labelEveryY;
      gy <= bounds.yMax + 1e-6;
      gy += labelEveryY
    ) {
      const val = Math.abs(gy) < 1e-6 ? "0" : `${Number(gy.toFixed(1))}`;
      ctx.fillText(val, left - 6, view.toY(gy));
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

    ctx.setLineDash([]);
    const head = Math.min(8.5, len * 0.45);
    ctx.beginPath();
    ctx.moveTo(bx, by);
    ctx.lineTo(
      bx - head * Math.cos(angle - 0.44),
      by - head * Math.sin(angle - 0.44)
    );
    ctx.lineTo(
      bx - head * Math.cos(angle + 0.44),
      by - head * Math.sin(angle + 0.44)
    );
    ctx.closePath();
    ctx.fill();
    ctx.restore();
  }

  function drawTangentCircle(ctx, view, center, radius, side, options = {}) {
    const c = view.toPt(center);
    const rPx = radius * view.scale;
    const col = options.color || (side === "L" ? C.circleL : C.circleR);
    const alpha = options.alpha ?? 0.55;

    ctx.save();
    ctx.beginPath();
    ctx.rect(view.left, view.top, view.width, view.height);
    ctx.clip();

    if (options.fill) {
      ctx.beginPath();
      ctx.arc(c.x, c.y, rPx, 0, Math.PI * 2);
      ctx.fillStyle = options.fill;
      ctx.fill();
    }

    ctx.beginPath();
    ctx.setLineDash(options.dash || [5, 4]);
    ctx.arc(c.x, c.y, rPx, 0, Math.PI * 2);
    ctx.strokeStyle = col;
    ctx.globalAlpha = alpha;
    ctx.lineWidth = options.lineWidth || 1.45;
    ctx.stroke();
    ctx.setLineDash([]);

    // Small center cross/dot
    ctx.beginPath();
    ctx.arc(c.x, c.y, 2.5, 0, Math.PI * 2);
    ctx.fillStyle = col;
    ctx.fill();

    // Rim rotation sense arrow (L = CCW in world -> CW in screen? Wait: world +Y is up, screen +Y is down!
    // In world, CCW increases world angle phi: (cos phi, sin phi) -> screen (cx + r cos phi, cy - r sin phi).
    // At world angle phi, tangent of +d(phi) in screen is (-sin phi, -cos phi)).
    if (options.showSense !== false && rPx >= 18) {
      const phi = options.senseAngleRad ?? (side === "L" ? Math.PI * 0.65 : -Math.PI * 0.35);
      const rx = c.x + rPx * Math.cos(phi);
      const ry = c.y - rPx * Math.sin(phi);
      const sgn = side === "L" ? 1 : -1;
      const tx = -Math.sin(phi) * sgn;
      const ty = -Math.cos(phi) * sgn;
      drawArrowScreen(
        ctx,
        rx - tx * 5,
        ry - ty * 5,
        rx + tx * 5,
        ry + ty * 5,
        col,
        1.5
      );
    }

    if (options.label) {
      ctx.globalAlpha = Math.min(1, alpha + 0.3);
      ctx.font = `700 10.5px ${MONO}`;
      ctx.fillStyle = col;
      ctx.textAlign = "center";
      ctx.textBaseline = "middle";
      const offX = options.labelDx ?? 0;
      const offY = options.labelDy ?? 0;
      ctx.fillText(options.label, c.x + offX, c.y + offY);
    }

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
      ctx.strokeStyle = "rgba(255, 255, 255, 0.92)";
      ctx.lineWidth = (options.width || 3.0) + 2.8;
      ctx.lineCap = "round";
      ctx.lineJoin = "round";
      ctx.stroke();
    }

    ctx.beginPath();
    ctx.setLineDash(options.dash || []);
    pts.forEach((pt, idx) => {
      const p = view.toPt(pt);
      if (idx === 0) ctx.moveTo(p.x, p.y);
      else ctx.lineTo(p.x, p.y);
    });
    ctx.strokeStyle = options.color || C.segL;
    ctx.globalAlpha = options.alpha ?? 1.0;
    ctx.lineWidth = options.width || 2.8;
    ctx.lineCap = "round";
    ctx.lineJoin = "round";
    ctx.stroke();
    ctx.restore();
  }

  function drawSegmentedPath(ctx, view, segs, options = {}) {
    if (!segs || !segs.length) return;
    const width = options.width || 3.4;
    const alpha = options.alpha ?? 1.0;
    const monoColor = options.monoColor || null;

    segs.forEach((seg) => {
      if (!seg.pts || seg.pts.length < 2) return;
      drawPolylineWorld(ctx, view, seg.pts, {
        color: monoColor || modeColor(seg.mode),
        width,
        alpha,
        dash: options.dash || [],
        halo: options.halo ?? true,
      });
    });

    if (options.showJunctions !== false) {
      ctx.save();
      ctx.beginPath();
      ctx.rect(view.left, view.top, view.width, view.height);
      ctx.clip();
      for (let i = 0; i < segs.length - 1; i++) {
        const pts = segs[i].pts;
        if (!pts || !pts.length) continue;
        const p = view.toPt(pts[pts.length - 1]);
        ctx.beginPath();
        ctx.arc(p.x, p.y, 4.0, 0, Math.PI * 2);
        ctx.fillStyle = "#ffffff";
        ctx.fill();
        ctx.lineWidth = 2.0;
        ctx.strokeStyle = monoColor || modeColor(segs[i].mode);
        ctx.globalAlpha = alpha;
        ctx.stroke();
      }
      ctx.restore();
    }

    if (options.showChevrons) {
      segs.forEach((seg) => {
        if (!seg.pts || seg.pts.length < 6) return;
        const mid = Math.floor(seg.pts.length / 2);
        const p0 = view.toPt(seg.pts[mid - 1]);
        const p1 = view.toPt(seg.pts[mid + 1]);
        if (Math.hypot(p1.x - p0.x, p1.y - p0.y) >= 4) {
          drawArrowScreen(
            ctx,
            p0.x,
            p0.y,
            p1.x,
            p1.y,
            monoColor || modeColor(seg.mode),
            2.1
          );
        }
      });
    }
  }

  function drawPoseMarker(ctx, view, pose, options = {}) {
    const [wx, wy, yawDeg] = pose;
    const p = view.toPt([wx, wy]);
    const yawRad = (yawDeg * Math.PI) / 180;
    const color = options.color || C.ink;
    const carLen = options.carLenPx ?? 22;
    const carWid = options.carWidPx ?? 12;

    ctx.save();
    ctx.translate(p.x, p.y);
    // Screen Y is inverted vs World Y, so screen rotation angle is -yawRad
    ctx.rotate(-yawRad);

    roundRectPath(ctx, -carLen * 0.45, -carWid / 2, carLen, carWid, 3.5);
    ctx.fillStyle = options.fill || "rgba(255, 255, 255, 0.96)";
    ctx.fill();
    ctx.lineWidth = 1.8;
    ctx.strokeStyle = color;
    ctx.stroke();

    // Windshield / front nose tint
    roundRectPath(ctx, carLen * 0.08, -carWid * 0.34, carLen * 0.32, carWid * 0.68, 2);
    ctx.fillStyle = color;
    ctx.globalAlpha = 0.25;
    ctx.fill();
    ctx.globalAlpha = 1;
    ctx.restore();

    // Heading vector arrow
    const arrowLen = options.arrowLenPx ?? 24;
    const ax = p.x + Math.cos(yawRad) * arrowLen;
    const ay = p.y - Math.sin(yawRad) * arrowLen;
    drawArrowScreen(ctx, p.x, p.y, ax, ay, color, 2.3);

    ctx.save();
    ctx.beginPath();
    ctx.arc(p.x, p.y, 3.2, 0, Math.PI * 2);
    ctx.fillStyle = color;
    ctx.fill();
    ctx.restore();

    if (options.label) {
      drawPill(
        ctx,
        p.x + (options.labelDx ?? 0),
        p.y + (options.labelDy ?? -24),
        options.label,
        {
          bg: options.pillBg || "rgba(255,255,255,0.95)",
          border: options.pillBorder || color,
          color: options.pillColor || color,
          font: `700 10.5px ${FONT}`,
          height: 19,
          padX: 10,
          minX: view.left + 4,
          maxX: view.left + view.width - 4,
          minY: view.top + 4,
          maxY: view.top + view.height - 4,
        }
      );
    }
  }

  /* ---------- Hero Canvas ---------- */

  function drawHero(ctx, region) {
    const ch1 = DATA.chapter1_circles;
    const ch5 = DATA.chapter5_hit_test;
    const view = createWorldView(
      region,
      { xMin: -5.3, xMax: 3.3, yMin: -5.1, yMax: 3.2 },
      { left: 32, right: 12, top: 10, bottom: 20 }
    );
    drawWorldGrid(ctx, view, 1, 1, "m");

    // Draw 4 companion minimum-radius circles
    drawTangentCircle(ctx, view, ch1.start_circles.L, 1.0, "L", {
      alpha: 0.65,
      fill: "rgba(15, 118, 110, 0.06)",
      label: "C_SL",
      labelDy: -2,
    });
    drawTangentCircle(ctx, view, ch1.start_circles.R, 1.0, "R", {
      alpha: 0.34,
      label: "C_SR",
    });
    drawTangentCircle(ctx, view, ch1.goal_circles.L, 1.0, "L", {
      alpha: 0.65,
      fill: "rgba(15, 118, 110, 0.06)",
      label: "C_GL",
    });
    drawTangentCircle(ctx, view, ch1.goal_circles.R, 1.0, "R", {
      alpha: 0.34,
      label: "C_GR",
    });

    // Faint alternative CSC candidates (RSL, RSR, LSR)
    ch5.candidates.forEach((cand) => {
      if (!cand.feasible || cand.id === ch5.best_id) return;
      drawPolylineWorld(ctx, view, cand.trace, {
        color: "#94a3b8",
        width: 1.5,
        dash: [4, 4],
        alpha: 0.55,
      });
    });

    // Bold 3-color LSL winner
    drawSegmentedPath(ctx, view, ch1.winner_segs, {
      width: 3.8,
      showChevrons: true,
    });

    // Pose markers
    drawPoseMarker(ctx, view, ch1.start, {
      color: C.ink,
      label: "起点 (1, 1, +45°)",
      labelDx: 32,
      labelDy: 24,
    });
    drawPoseMarker(ctx, view, ch1.goal, {
      color: C.green,
      label: "终点 (-3, -3, -45°)",
      labelDx: 44,
      labelDy: 24,
    });

    // Segment callout pill along straight tangent S
    const midS = view.toPt([-1.25, 0.25]);
    drawPill(ctx, midS.x - 16, midS.y - 18, "L(3.35) + S(4.76) + L(1.36) = 9.48m ★", {
      bg: "#f0fdfa",
      border: "#0f766e",
      color: "#115e59",
      font: `700 10.5px ${MONO}`,
    });
  }

  /* ---------- Chapter 1: Minimum Turning Radius & 4 Companion Circles ---------- */

  function drawChapter1(ctx, region, state) {
    const ch1 = DATA.chapter1_circles;
    const splitX = Math.round(region.w * 0.56);
    const leftReg = { x: region.x, y: region.y, w: splitX, h: region.h };
    const rightReg = {
      x: region.x + splitX + 6,
      y: region.y + 12,
      w: region.w - splitX - 18,
      h: region.h - 24,
    };

    const view = createWorldView(
      leftReg,
      { xMin: -5.2, xMax: 3.3, yMin: -5.1, yMax: 3.3 },
      { left: 36, right: 10, top: 14, bottom: 26 }
    );
    drawWorldGrid(ctx, view, 1, 1, "m");

    const showCircles = state.viewMode !== "line_only";
    const showLine = state.viewMode !== "dubins_only";

    if (showCircles) {
      drawTangentCircle(ctx, view, ch1.start_circles.L, ch1.radius, "L", {
        alpha: 0.78,
        fill: "rgba(15, 118, 110, 0.08)",
        label: "C_SL (L)",
      });
      drawTangentCircle(ctx, view, ch1.start_circles.R, ch1.radius, "R", {
        alpha: 0.45,
        fill: "rgba(29, 78, 216, 0.03)",
        label: "C_SR (R)",
      });
      drawTangentCircle(ctx, view, ch1.goal_circles.L, ch1.radius, "L", {
        alpha: 0.78,
        fill: "rgba(15, 118, 110, 0.08)",
        label: "C_GL (L)",
      });
      drawTangentCircle(ctx, view, ch1.goal_circles.R, ch1.radius, "R", {
        alpha: 0.45,
        fill: "rgba(29, 78, 216, 0.03)",
        label: "C_GR (R)",
      });

      const pS = view.toPt([1.0, 1.0]);
      const pCSL = view.toPt(ch1.start_circles.L);
      ctx.save();
      ctx.strokeStyle = C.segL;
      ctx.lineWidth = 1.4;
      ctx.setLineDash([2, 2]);
      ctx.beginPath();
      ctx.moveTo(pS.x, pS.y);
      ctx.lineTo(pCSL.x, pCSL.y);
      ctx.stroke();
      ctx.restore();
    }

    if (showLine) {
      drawPolylineWorld(
        ctx,
        view,
        [
          [ch1.start[0], ch1.start[1]],
          [ch1.goal[0], ch1.goal[1]],
        ],
        {
          color: C.warn,
          width: 2.3,
          dash: [7, 5],
          alpha: 0.9,
          halo: true,
        }
      );
      const midLine = view.toPt([-0.85, -0.85]);
      drawPill(
        ctx,
        midLine.x + 30,
        midLine.y + 18,
        `✗ 欧氏直线 ${f2(ch1.euclid_dist)}m (首尾硬折!)`,
        {
          bg: "#fff1f0",
          border: "#f2c1bc",
          color: C.red,
          font: `700 10.5px ${FONT}`,
          minX: view.left + 6,
          maxX: view.left + view.width - 6,
        }
      );
    }

    if (showCircles) {
      drawSegmentedPath(ctx, view, ch1.winner_segs, {
        width: 3.8,
        showChevrons: true,
      });
      const pMidS = view.toPt([-1.25, 0.45]);
      drawPill(
        ctx,
        pMidS.x - 18,
        pMidS.y - 20,
        `✓ 最优 LSL = ${f2(ch1.winner_len)}m`,
        {
          bg: "#eaf8f1",
          border: "#83c9a7",
          color: "#145c43",
          font: `700 11px ${FONT}`,
          minX: view.left + 6,
          maxX: view.left + view.width - 6,
        }
      );
    }

    drawPoseMarker(ctx, view, ch1.start, {
      color: C.ink,
      label: "起点 (1, 1, +45°)",
      labelDx: 30,
      labelDy: 26,
    });
    drawPoseMarker(ctx, view, ch1.goal, {
      color: C.green,
      label: "终点 (-3, -3, -45°)",
      labelDx: 42,
      labelDy: 25,
    });

    // Right inspector panel
    ctx.save();
    roundRectPath(ctx, rightReg.x, rightReg.y, rightReg.w, rightReg.h, 14);
    ctx.fillStyle = "#f8fafc";
    ctx.fill();
    ctx.strokeStyle = "#dde5ef";
    ctx.lineWidth = 1.1;
    ctx.stroke();
    ctx.clip();

    const rx = rightReg.x + 14;
    let ry = rightReg.y + 22;

    ctx.fillStyle = "#115e59";
    ctx.font = `750 11.5px ${FONT}`;
    ctx.fillText("阿克曼最小转弯几何约束", rx, ry);

    ry += 22;
    ctx.fillStyle = C.ink;
    ctx.font = `700 12.5px ${MONO}`;
    ctx.fillText("κ_max = tan(δ_max) / WB", rx, ry);
    ry += 19;
    ctx.fillStyle = C.inkSoft;
    ctx.font = `600 11.5px ${MONO}`;
    ctx.fillText(`R_min = 1 / κ = ${f2(ch1.radius)} m`, rx, ry);

    ry += 14;
    const boxH = 104;
    roundRectPath(ctx, rx, ry, rightReg.w - 28, boxH, 10);
    ctx.fillStyle = "#ffffff";
    ctx.fill();
    ctx.strokeStyle = "#e2e8f0";
    ctx.stroke();

    const cxCar = rx + (rightReg.w - 28) * 0.5;
    const cyCar = ry + 62;
    ctx.setLineDash([4, 3]);
    ctx.strokeStyle = C.circleL;
    ctx.lineWidth = 1.4;
    ctx.beginPath();
    ctx.arc(cxCar - 32, cyCar, 30, 0, Math.PI * 2);
    ctx.stroke();
    ctx.strokeStyle = C.circleR;
    ctx.beginPath();
    ctx.arc(cxCar + 32, cyCar, 30, 0, Math.PI * 2);
    ctx.stroke();
    ctx.setLineDash([]);

    ctx.fillStyle = C.circleL;
    ctx.font = `700 10.5px ${MONO}`;
    ctx.textAlign = "center";
    ctx.fillText("左打死 L", cxCar - 32, cyCar - 2);
    ctx.fillText("(逆时针)", cxCar - 32, cyCar + 11);
    ctx.fillStyle = C.circleR;
    ctx.fillText("右打死 R", cxCar + 32, cyCar - 2);
    ctx.fillText("(顺时针)", cxCar + 32, cyCar + 11);

    drawArrowScreen(ctx, cxCar, cyCar + 14, cxCar, cyCar - 24, C.ink, 2.2);
    ctx.textAlign = "left";
    ctx.fillStyle = C.inkSoft;
    ctx.font = `600 10.5px ${FONT}`;
    ctx.fillText("车姿左右法线 ±90° 各悬一颗伴生圆", rx + 10, ry + 16);

    ry += boxH + 22;
    ctx.fillStyle = "#115e59";
    ctx.font = `750 11.5px ${FONT}`;
    ctx.fillText(`最优词组 ${ch1.winner_word} 三段弧长拆解`, rx, ry);

    const segMeta = [
      {
        title: "① 首段 L · 起点左圆",
        len: ch1.winner_segs[0].len,
        extra: `${((ch1.winner_segs[0].len / ch1.radius) * (180 / Math.PI)).toFixed(1)}°`,
        col: C.segL,
      },
      {
        title: "② 中段 S · 外公切线",
        len: ch1.winner_segs[1].len,
        extra: "κ = 0",
        col: C.segS,
      },
      {
        title: "③ 末段 L · 终点左圆",
        len: ch1.winner_segs[2].len,
        extra: `${((ch1.winner_segs[2].len / ch1.radius) * (180 / Math.PI)).toFixed(1)}°`,
        col: C.segL,
      },
    ];

    ry += 6;
    const barMaxW = rightReg.w - 28;
    segMeta.forEach((s) => {
      ry += 18;
      ctx.fillStyle = C.ink;
      ctx.font = `650 11px ${FONT}`;
      ctx.textAlign = "left";
      ctx.fillText(s.title, rx, ry);

      ctx.fillStyle = C.inkSoft;
      ctx.font = `700 10.5px ${MONO}`;
      ctx.textAlign = "right";
      ctx.fillText(`${s.len.toFixed(3)}m (${s.extra})`, rx + barMaxW, ry);
      ctx.textAlign = "left";

      ry += 6;
      roundRectPath(ctx, rx, ry, barMaxW, 12, 6);
      ctx.fillStyle = "#e2e8f0";
      ctx.fill();
      const wFill = Math.max(8, (s.len / 5.5) * barMaxW);
      roundRectPath(ctx, rx, ry, Math.min(barMaxW, wFill), 12, 6);
      ctx.fillStyle = s.col;
      ctx.fill();
      ry += 14;
    });

    ry += 12;
    roundRectPath(ctx, rx, ry, barMaxW, 62, 10);
    ctx.fillStyle = "#fffbeb";
    ctx.fill();
    ctx.strokeStyle = "#f1d7ac";
    ctx.stroke();
    ctx.fillStyle = "#92400e";
    ctx.font = `700 11px ${FONT}`;
    ctx.fillText("为什么不能走 5.66m 直线？", rx + 10, ry + 18);
    ctx.fillStyle = C.inkSoft;
    ctx.font = `500 10.5px ${FONT}`;
    ctx.fillText("起点 +45° 与连线 -135° 反向 180°，", rx + 10, ry + 36);
    ctx.fillText("终点还需原地硬折 90° (要求 κ → ∞)！", rx + 10, ry + 52);
    ctx.restore();
  }

  /* ---------- Chapter 2: 3-Stage Local & Unit Circle Normalization ---------- */

  function drawChapter2(ctx, region, state) {
    const ch2 = DATA.chapter2_frames;
    const step = state.frameStep ?? 2;
    const splitX = Math.round(region.w * 0.52);
    const leftReg = { x: region.x, y: region.y, w: splitX, h: region.h };
    const rightReg = {
      x: region.x + splitX + 6,
      y: region.y + 12,
      w: region.w - splitX - 18,
      h: region.h - 24,
    };

    if (step === 0) {
      const view = createWorldView(
        leftReg,
        { xMin: -5.6, xMax: 3.5, yMin: -5.5, yMax: 3.6 },
        { left: 36, right: 12, top: 16, bottom: 26 }
      );
      drawWorldGrid(ctx, view, 1, 1, "m");
      const R = ch2.radius;
      const sYaw = (ch2.global_start[2] * Math.PI) / 180;
      const gYaw = (ch2.global_goal[2] * Math.PI) / 180;
      drawTangentCircle(
        ctx,
        view,
        [1 - R * Math.sin(sYaw), 1 + R * Math.cos(sYaw)],
        R,
        "L",
        { alpha: 0.72, fill: "rgba(15,118,110,0.07)", label: "R=1.25m" }
      );
      drawTangentCircle(
        ctx,
        view,
        [-3 - R * Math.sin(gYaw), -3 + R * Math.cos(gYaw)],
        R,
        "L",
        { alpha: 0.72, fill: "rgba(15,118,110,0.07)", label: "R=1.25m" }
      );
      drawPolylineWorld(ctx, view, ch2.global_pts, {
        color: C.segL,
        width: 3.6,
        halo: true,
      });
      drawPoseMarker(ctx, view, ch2.global_start, {
        color: C.ink,
        label: "世界起点 (1, 1, +45°)",
        labelDx: 32,
        labelDy: 26,
      });
      drawPoseMarker(ctx, view, ch2.global_goal, {
        color: C.green,
        label: "世界终点 (-3, -3, -45°)",
        labelDx: 42,
        labelDy: 25,
      });
      drawPill(
        ctx,
        view.left + view.width * 0.5,
        view.top + 20,
        "① 全局世界坐标系 (任意位姿 · R=1.25m)",
        { bg: "#ffffff", border: "#0f766e", color: "#115e59", font: `700 10.5px ${FONT}` }
      );
    } else if (step === 1) {
      const view = createWorldView(
        leftReg,
        { xMin: -7.4, xMax: 2.2, yMin: -3.6, yMax: 4.2 },
        { left: 36, right: 12, top: 16, bottom: 26 }
      );
      drawWorldGrid(ctx, view, 1, 1, "m");
      const R = ch2.radius;
      drawTangentCircle(ctx, view, [0, R], R, "L", {
        alpha: 0.72,
        fill: "rgba(15,118,110,0.07)",
        label: "C_SL (0, +1.25)",
        labelDy: -10,
      });
      drawTangentCircle(ctx, view, [0, -R], R, "R", {
        alpha: 0.35,
        label: "C_SR (0, -1.25)",
      });
      drawTangentCircle(ctx, view, [ch2.local_goal[0] + R, 0], R, "L", {
        alpha: 0.72,
        fill: "rgba(15,118,110,0.07)",
        label: "C_GL",
      });
      drawPolylineWorld(ctx, view, ch2.local_pts, {
        color: C.segL,
        width: 3.6,
        halo: true,
      });
      drawPoseMarker(ctx, view, [0, 0, 0], {
        color: C.ink,
        label: "局部起点 (0, 0, 0°)",
        labelDx: 18,
        labelDy: 26,
      });
      drawPoseMarker(ctx, view, ch2.local_goal, {
        color: C.green,
        label: "局部终点 (-5.66, 0, -90°)",
        labelDx: -4,
        labelDy: -30,
      });
      drawPill(
        ctx,
        view.left + view.width * 0.5,
        view.top + 20,
        "② 起点车体系：平移减 (s_x, s_y) 再乘 rot_mat_2d(45°)",
        { bg: "#ffffff", border: "#0f766e", color: "#115e59", font: `700 10.5px ${FONT}` }
      );
    } else {
      const view = createWorldView(
        leftReg,
        { xMin: -6.1, xMax: 2.0, yMin: -2.9, yMax: 3.5 },
        { left: 36, right: 12, top: 16, bottom: 26 }
      );
      drawWorldGrid(ctx, view, 1, 1, "");
      drawTangentCircle(ctx, view, [0, 1], 1.0, "L", {
        alpha: 0.82,
        fill: "rgba(15,118,110,0.09)",
        label: "单位圆 R=1",
        labelDy: -16,
      });
      drawTangentCircle(ctx, view, [0, -1], 1.0, "R", {
        alpha: 0.35,
        label: "R=1",
      });
      drawTangentCircle(ctx, view, [ch2.unit_goal[0] + 1.0, 0], 1.0, "L", {
        alpha: 0.82,
        fill: "rgba(15,118,110,0.09)",
        label: "R=1",
      });

      const pO = view.toPt([0, 0]);
      const pG = view.toPt([ch2.unit_goal[0], 0]);
      drawArrowScreen(ctx, pO.x, pO.y, pG.x, pG.y, C.segS, 2.2, [5, 4]);
      drawPill(
        ctx,
        (pO.x + pG.x) / 2,
        pO.y + 34,
        `d = dist·κ = ${ch2.polar.d.toFixed(3)}`,
        {
          bg: "#fff7e8",
          border: "#f1d7ac",
          color: "#92400e",
          font: `700 10.5px ${MONO}`,
        }
      );

      drawPolylineWorld(ctx, view, ch2.unit_pts, {
        color: C.segL,
        width: 3.6,
        halo: true,
      });
      drawPoseMarker(ctx, view, [0, 0, 0], {
        color: C.ink,
        label: "原点 (0, 0, α=180°)",
        labelDx: 18,
        labelDy: -24,
      });
      drawPoseMarker(ctx, view, ch2.unit_goal, {
        color: C.green,
        label: `单位终点 (-4.53, 0, β=90°)`,
        labelDx: -4,
        labelDy: -30,
      });
      drawPill(
        ctx,
        view.left + view.width * 0.5,
        view.top + 20,
        "③ 单位圆标准题：坐标乘 κ=0.8，转弯圆缩为 R=1！",
        { bg: "#f0fdfa", border: "#0f766e", color: "#115e59", font: `700 10.5px ${FONT}` }
      );
    }

    // Right 3-stage pipeline card
    ctx.save();
    roundRectPath(ctx, rightReg.x, rightReg.y, rightReg.w, rightReg.h, 14);
    ctx.fillStyle = "#f8fafc";
    ctx.fill();
    ctx.strokeStyle = "#dde5ef";
    ctx.lineWidth = 1.1;
    ctx.stroke();
    ctx.clip();

    const rx = rightReg.x + 14;
    const cw = rightReg.w - 28;
    let ry = rightReg.y + 22;

    ctx.fillStyle = "#115e59";
    ctx.font = `750 11.5px ${FONT}`;
    ctx.fillText("plan_dubins_path 三级坐标化归流水线", rx, ry);

    const stages = [
      {
        idx: 0,
        title: "阶段 ① 全局世界系输入",
        line1: "起点 s = (1.0, 1.0, +45°)",
        line2: "终点 g = (-3.0, -3.0, -45°), R=1.25m",
      },
      {
        idx: 1,
        title: "阶段 ② 旋移至起点车体局部系",
        line1: "le_xy = Δxy @ rot_mat_2d(s_yaw)",
        line2: `s'=(0, 0, 0°) | g'=(${f2(ch2.local_goal[0])}, 0, -90°)`,
      },
      {
        idx: 2,
        title: "阶段 ③ 乘曲率 κ 缩为单位圆极角",
        line1: `d = hypot·κ = ${ch2.polar.d.toFixed(3)}, θ = ${ch2.polar.theta_deg.toFixed(0)}°`,
        line2: `α = ${ch2.polar.alpha_deg.toFixed(0)}°, β = ${ch2.polar.beta_deg.toFixed(0)}° (规整至 [0, 2π))`,
      },
    ];

    ry += 12;
    stages.forEach((st) => {
      const active = step === st.idx;
      const hBox = 78;
      roundRectPath(ctx, rx, ry, cw, hBox, 10);
      ctx.fillStyle = active ? "#e6f5f2" : "#ffffff";
      ctx.fill();
      ctx.strokeStyle = active ? "#0f766e" : "#dde5ef";
      ctx.lineWidth = active ? 1.8 : 1.1;
      ctx.stroke();

      ctx.fillStyle = active ? "#115e59" : C.ink;
      ctx.font = `750 11.5px ${FONT}`;
      ctx.fillText(st.title, rx + 11, ry + 20);

      ctx.fillStyle = C.inkSoft;
      ctx.font = `600 10.5px ${MONO}`;
      ctx.fillText(st.line1, rx + 11, ry + 42);
      ctx.fillText(st.line2, rx + 11, ry + 61);
      ry += hBox + 12;
    });

    const restH = rightReg.y + rightReg.h - ry - 14;
    roundRectPath(ctx, rx, ry, cw, Math.max(115, restH), 10);
    ctx.fillStyle = "#ffffff";
    ctx.fill();
    ctx.strokeStyle = "#cbd6e4";
    ctx.lineWidth = 1.1;
    ctx.stroke();

    ctx.fillStyle = "#115e59";
    ctx.font = `750 11.5px ${FONT}`;
    ctx.fillText("还原公式：物理长度 = 单位圆长度 ÷ κ", rx + 11, ry + 21);

    ctx.fillStyle = C.ink;
    ctx.font = `650 10.5px ${MONO}`;
    ctx.fillText(
      `单位圆: [${ch2.norm_lengths.map((v) => f2(v)).join(", ")}] (总 8.38)`,
      rx + 11,
      ry + 46
    );
    ctx.fillStyle = C.segS;
    ctx.fillText(`÷ κ (${ch2.curvature})  ↓↓↓  等比放大 R=1.25 倍`, rx + 11, ry + 68);
    ctx.fillStyle = C.green;
    ctx.font = `750 11px ${MONO}`;
    ctx.fillText(
      `真实米: [${ch2.phys_lengths.map((v) => f2(v)).join(", ")}]m (10.47m)`,
      rx + 11,
      ry + 91
    );
    ctx.fillStyle = C.inkSoft;
    ctx.font = `500 10.5px ${FONT}`;
    ctx.fillText("圆弧 s = R·Δφ = Δφ/κ，最优词字母保持不变！", rx + 11, ry + 113);
    ctx.restore();
  }

  /* ---------- Chapter 3: CSC Outer vs Inner Tangents & p² < 0 Overlap ---------- */

  function drawChapter3(ctx, region, state) {
    const ch3 = DATA.chapter3_csc;
    const curCase = ch3.cases[state.caseIdx] || ch3.cases[1];
    const selWord = state.wordKey || "RSL";

    const splitX = Math.round(region.w * 0.54);
    const leftReg = { x: region.x, y: region.y, w: splitX, h: region.h };
    const rightReg = {
      x: region.x + splitX + 6,
      y: region.y + 12,
      w: region.w - splitX - 18,
      h: region.h - 24,
    };

    const bounds =
      curCase.key === "far_all4"
        ? { xMin: -1.8, xMax: 6.5, yMin: -2.4, yMax: 3.1 }
        : { xMin: -1.8, xMax: 2.9, yMin: -2.5, yMax: 2.5 };

    const view = createWorldView(leftReg, bounds, {
      left: 36,
      right: 12,
      top: 16,
      bottom: 26,
    });
    drawWorldGrid(ctx, view, 1, 1, "m");

    const sc = curCase.start_circles;
    const gc = curCase.goal_circles;
    const startSide = selWord[0];
    const goalSide = selWord[2];

    const isOverlapPair =
      curCase.dist_rsl_centers < 2.0 && (selWord === "RSL" || curCase.key === "close_overlap");

    if (isOverlapPair) {
      const pCSR = view.toPt(sc.R);
      const pCGL = view.toPt(gc.L);
      const rPx = ch3.radius * view.scale;
      ctx.save();
      ctx.beginPath();
      ctx.rect(view.left, view.top, view.width, view.height);
      ctx.clip();
      ctx.beginPath();
      ctx.arc(pCSR.x, pCSR.y, rPx, 0, Math.PI * 2);
      ctx.clip();
      ctx.beginPath();
      ctx.arc(pCGL.x, pCGL.y, rPx, 0, Math.PI * 2);
      ctx.fillStyle = "rgba(220, 38, 38, 0.24)";
      ctx.fill();
      ctx.restore();
    }

    const closeMode = curCase.key === "close_overlap";
    drawTangentCircle(ctx, view, sc.L, ch3.radius, "L", {
      alpha: startSide === "L" ? 0.85 : 0.3,
      fill: startSide === "L" ? "rgba(15,118,110,0.08)" : null,
      lineWidth: startSide === "L" ? 2.0 : 1.2,
      label: "C_SL",
    });
    drawTangentCircle(ctx, view, sc.R, ch3.radius, "R", {
      alpha: startSide === "R" ? 0.85 : 0.3,
      fill:
        startSide === "R"
          ? isOverlapPair && selWord === "RSL"
            ? "rgba(220,38,38,0.06)"
            : "rgba(29,78,216,0.07)"
          : null,
      lineWidth: startSide === "R" ? 2.0 : 1.2,
      label: "C_SR",
      labelDx: closeMode ? -24 : 0,
      labelDy: closeMode ? 6 : 0,
    });
    drawTangentCircle(ctx, view, gc.L, ch3.radius, "L", {
      alpha: goalSide === "L" ? 0.85 : 0.3,
      fill:
        goalSide === "L"
          ? isOverlapPair && selWord === "RSL"
            ? "rgba(220,38,38,0.06)"
            : "rgba(15,118,110,0.08)"
          : null,
      lineWidth: goalSide === "L" ? 2.0 : 1.2,
      label: "C_GL",
      labelDx: closeMode ? 12 : 0,
      labelDy: closeMode ? -8 : 0,
    });
    drawTangentCircle(ctx, view, gc.R, ch3.radius, "R", {
      alpha: goalSide === "R" ? 0.85 : 0.3,
      fill: goalSide === "R" ? "rgba(29,78,216,0.07)" : null,
      lineWidth: goalSide === "R" ? 2.0 : 1.2,
      label: "C_GR",
      labelDx: closeMode ? 24 : 0,
      labelDy: closeMode ? 20 : 0,
    });

    ["LSL", "RSR", "LSR", "RSL"].forEach((wKey) => {
      const wObj = curCase.words[wKey];
      if (!wObj.feasible || wKey === selWord) return;
      const allPts = wObj.segs.flatMap((s) => s.pts);
      drawPolylineWorld(ctx, view, allPts, {
        color: "#94a3b8",
        width: 1.5,
        dash: [4, 4],
        alpha: 0.55,
      });
    });

    const selObj = curCase.words[selWord];
    const cStart = sc[startSide];
    const cGoal = gc[goalSide];
    const pCS = view.toPt(cStart);
    const pCG = view.toPt(cGoal);

    if (selObj.feasible) {
      drawSegmentedPath(ctx, view, selObj.segs, {
        width: 3.8,
        showChevrons: true,
      });
      drawPill(
        ctx,
        view.left + view.width * 0.5,
        view.top + 20,
        `✓ ${selWord} 存在可行公切线 · 总长 ${f2(selObj.total_len)}m`,
        { bg: "#eaf8f1", border: "#83c9a7", color: "#145c43", font: `700 10.5px ${FONT}` }
      );
    } else {
      ctx.save();
      ctx.strokeStyle = C.warn;
      ctx.lineWidth = 2.4;
      ctx.setLineDash([5, 4]);
      ctx.beginPath();
      ctx.moveTo(pCS.x, pCS.y);
      ctx.lineTo(pCG.x, pCG.y);
      ctx.stroke();
      ctx.restore();

      drawPill(
        ctx,
        (pCS.x + pCG.x) / 2 - 44,
        (pCS.y + pCG.y) / 2 + 16,
        `D=${curCase.dist_rsl_centers.toFixed(2)}m < 2R!`,
        { bg: "#fff1f0", border: "#dc2626", color: C.red, font: `700 10px ${MONO}` }
      );
      drawPill(
        ctx,
        view.left + view.width * 0.5,
        view.top + 20,
        `✗ ${selWord} 无内公切线! p² = D² - 4R² = -0.51 < 0`,
        { bg: "#fff1f0", border: "#dc2626", color: C.red, font: `700 10.5px ${FONT}` }
      );
    }

    drawPoseMarker(ctx, view, curCase.start, {
      color: C.ink,
      label: `起点 (0, 0, +20°)`,
      labelDx: -32,
      labelDy: -26,
    });
    drawPoseMarker(ctx, view, curCase.goal, {
      color: C.green,
      label: `终点 (${curCase.goal[0]}, ${curCase.goal[1]}, ${curCase.goal[2]}°)`,
      labelDx: 38,
      labelDy: 28,
    });

    // Right panel
    ctx.save();
    roundRectPath(ctx, rightReg.x, rightReg.y, rightReg.w, rightReg.h, 14);
    ctx.fillStyle = "#f8fafc";
    ctx.fill();
    ctx.strokeStyle = "#dde5ef";
    ctx.lineWidth = 1.1;
    ctx.stroke();
    ctx.clip();

    const rx = rightReg.x + 14;
    const cw = rightReg.w - 28;
    let ry = rightReg.y + 22;

    ctx.fillStyle = "#115e59";
    ctx.font = `750 11.5px ${FONT}`;
    ctx.fillText("同向外公切 vs 异向交叉内公切勾股几何", rx, ry);

    ry += 12;
    roundRectPath(ctx, rx, ry, cw, 118, 10);
    ctx.fillStyle = "#ffffff";
    ctx.fill();
    ctx.strokeStyle = "#e2e8f0";
    ctx.stroke();

    ctx.fillStyle = C.segL;
    ctx.font = `700 11px ${FONT}`;
    ctx.fillText("• 外公切 (LSL / RSR · 同侧圆 R-R = 0)：", rx + 10, ry + 20);
    ctx.fillStyle = C.inkSoft;
    ctx.font = `600 10.5px ${MONO}`;
    ctx.fillText("  p² = D² ≥ 0  (无论多近永远有解!)", rx + 10, ry + 39);

    ctx.fillStyle = C.warn;
    ctx.font = `700 11px ${FONT}`;
    ctx.fillText("• 内公切 (LSR / RSL · 异侧圆 R+R = 2R)：", rx + 10, ry + 66);
    ctx.fillStyle = C.inkSoft;
    ctx.font = `600 10.5px ${MONO}`;
    ctx.fillText("  p² = D² - (2R)² = D² - 4R²", rx + 10, ry + 85);
    ctx.fillStyle = C.red;
    ctx.font = `700 10.5px ${FONT}`;
    ctx.fillText("  当 D < 2R 两圆相交 ⇒ p² < 0 返回 None!", rx + 10, ry + 105);

    ry += 136;
    ctx.fillStyle = "#115e59";
    ctx.font = `750 11.5px ${FONT}`;
    ctx.fillText(`当前场景 (${curCase.key === "far_all4" ? "x_g=4.6m" : "x_g=0.8m"}) CSC 四词状态`, rx, ry);
    ry += 10;

    const cscOrder = [
      { id: "LSL", desc: "左圆→外切→左圆" },
      { id: "RSR", desc: "右圆→外切→右圆" },
      { id: "LSR", desc: `左→内切→右 (D=${f2(curCase.dist_lsr_centers)}m)` },
      { id: "RSL", desc: `右→内切→左 (D=${f2(curCase.dist_rsl_centers)}m)` },
    ];

    let minLen = Infinity;
    cscOrder.forEach((it) => {
      const w = curCase.words[it.id];
      if (w.feasible && w.total_len < minLen) minLen = w.total_len;
    });

    cscOrder.forEach((it) => {
      const w = curCase.words[it.id];
      const active = selWord === it.id;
      const rowH = 54;
      roundRectPath(ctx, rx, ry, cw, rowH, 9);
      ctx.fillStyle = !w.feasible
        ? "#fff1f0"
        : active
        ? "#e6f5f2"
        : "#ffffff";
      ctx.fill();
      ctx.strokeStyle = !w.feasible
        ? "#eca7a0"
        : active
        ? "#0f766e"
        : "#dde5ef";
      ctx.lineWidth = active ? 1.8 : 1.1;
      ctx.stroke();

      ctx.fillStyle = !w.feasible ? C.red : C.ink;
      ctx.font = `750 12px ${MONO}`;
      ctx.fillText(it.id, rx + 10, ry + 20);

      ctx.fillStyle = C.inkSoft;
      ctx.font = `500 10.5px ${FONT}`;
      ctx.fillText(it.desc, rx + 46, ry + 20);

      if (w.feasible) {
        const segTxt = w.segs.map((s) => f2(s.len)).join(" + ");
        const isBest = Math.abs(w.total_len - minLen) < 1e-3;
        ctx.fillStyle = isBest ? C.green : C.ink;
        ctx.font = `700 11px ${MONO}`;
        ctx.fillText(
          `[${segTxt}] = ${f2(w.total_len)}m${isBest ? " ★" : ""}`,
          rx + 10,
          ry + 40
        );
      } else {
        ctx.fillStyle = C.red;
        ctx.font = `700 10.5px ${MONO}`;
        ctx.fillText("✗ p² = -0.514 < 0  ⇒  return None!", rx + 10, ry + 40);
      }
      ry += rowH + 8;
    });
    ctx.restore();
  }

  /* ---------- Chapter 4: CCC Three-Circle Kiss & >180° Reflex Arc ---------- */

  function drawChapter4(ctx, region, state) {
    const ch4 = DATA.chapter4_ccc;
    const focusWord = state.wordKey || "RLR";

    const splitX = Math.round(region.w * 0.55);
    const leftReg = { x: region.x, y: region.y, w: splitX, h: region.h };
    const rightReg = {
      x: region.x + splitX + 6,
      y: region.y + 12,
      w: region.w - splitX - 18,
      h: region.h - 24,
    };

    const view = createWorldView(
      leftReg,
      { xMin: -2.25, xMax: 3.5, yMin: -3.05, yMax: 2.35 },
      { left: 36, right: 12, top: 16, bottom: 26 }
    );
    drawWorldGrid(ctx, view, 1, 1, "m");

    drawTangentCircle(ctx, view, ch4.c1_right, ch4.radius, "R", {
      alpha: 0.78,
      fill: "rgba(29, 78, 216, 0.06)",
      label: "C₁(起点R)",
      labelDx: -20,
      labelDy: 16,
    });
    drawTangentCircle(ctx, view, ch4.c3_right, ch4.radius, "R", {
      alpha: 0.78,
      fill: "rgba(29, 78, 216, 0.06)",
      label: "C₃(终点R)",
      labelDx: 20,
      labelDy: 16,
    });
    drawTangentCircle(ctx, view, ch4.c2_mid_left, ch4.radius, "L", {
      alpha: focusWord === "RLR" ? 0.92 : 0.45,
      fill: "rgba(15, 118, 110, 0.11)",
      lineWidth: 2.0,
      label: "C₂(相吻中圆L)",
      labelDy: 16,
    });

    const pC1 = view.toPt(ch4.c1_right);
    const pC2 = view.toPt(ch4.c2_mid_left);
    const pC3 = view.toPt(ch4.c3_right);

    ctx.save();
    ctx.strokeStyle = C.purple;
    ctx.lineWidth = 1.8;
    ctx.setLineDash([4, 3]);
    ctx.beginPath();
    ctx.moveTo(pC1.x, pC1.y);
    ctx.lineTo(pC2.x, pC2.y);
    ctx.lineTo(pC3.x, pC3.y);
    ctx.closePath();
    ctx.stroke();
    ctx.setLineDash([]);

    [
      [(pC1.x + pC2.x) / 2, (pC1.y + pC2.y) / 2],
      [(pC2.x + pC3.x) / 2, (pC2.y + pC3.y) / 2],
    ].forEach(([kx, ky]) => {
      ctx.beginPath();
      ctx.arc(kx, ky, 4.5, 0, Math.PI * 2);
      ctx.fillStyle = "#f59e0b";
      ctx.fill();
      ctx.strokeStyle = "#ffffff";
      ctx.lineWidth = 1.5;
      ctx.stroke();
    });
    ctx.restore();

    drawPill(
      ctx,
      (pC1.x + pC3.x) / 2,
      view.toY(0.82),
      `圆心距 D = ${f2(ch4.center_dist)}m ≤ 4R (4.0m)`,
      { bg: "#f5f3ff", border: "#c4b5fd", color: C.purple, font: `700 10px ${MONO}`, height: 18 }
    );
    drawPill(
      ctx,
      (pC1.x + pC2.x) / 2 - 36,
      (pC1.y + pC2.y) / 2 + 16,
      "2R=2.0m",
      { bg: "#ffffff", border: "#cbd5e1", color: C.purple, font: `700 10px ${MONO}`, height: 17 }
    );
    drawPill(
      ctx,
      (pC2.x + pC3.x) / 2 + 36,
      (pC2.y + pC3.y) / 2 + 16,
      "2R=2.0m",
      { bg: "#ffffff", border: "#cbd5e1", color: C.purple, font: `700 10px ${MONO}`, height: 17 }
    );

    const lslObj = ch4.words.find((w) => w.word === "LSL");
    const rlrObj = ch4.words.find((w) => w.word === "RLR");
    const activeObj = ch4.words.find((w) => w.word === focusWord) || rlrObj;

    if (focusWord !== "LSL" && lslObj && lslObj.feasible) {
      drawPolylineWorld(
        ctx,
        view,
        lslObj.segs.flatMap((s) => s.pts),
        { color: "#94a3b8", width: 1.8, dash: [5, 4], alpha: 0.7 }
      );
      const pTopLSL = view.toPt([0.62, 1.9]);
      drawPill(ctx, pTopLSL.x, pTopLSL.y, "对比最短 CSC: LSL = 9.12m (绕远!)", {
        bg: "rgba(255,255,255,0.92)",
        border: "#cbd5e1",
        color: C.inkSoft,
        font: `650 10px ${FONT}`,
      });
    }

    if (activeObj && activeObj.feasible) {
      drawSegmentedPath(ctx, view, activeObj.segs, {
        width: 3.9,
        showChevrons: true,
      });
    }

    if (focusWord === "RLR") {
      const pBottomArc = view.toPt([0.625, -2.71]);
      drawPill(
        ctx,
        pBottomArc.x,
        pBottomArc.y - 4,
        `中段优弧 d₂ = ${ch4.mid_arc_deg.toFixed(1)}° (> 180°!)`,
        {
          bg: "#eaf8f1",
          border: "#0f766e",
          color: "#115e59",
          font: `700 10.5px ${FONT}`,
          minY: view.top + 8,
          maxY: view.top + view.height - 8,
        }
      );
    }

    drawPoseMarker(ctx, view, ch4.start, {
      color: C.ink,
      label: "起点 (0, 0, -65°)",
      labelDx: -38,
      labelDy: -26,
    });
    drawPoseMarker(ctx, view, ch4.goal, {
      color: C.green,
      label: "终点 (1.25, 0, +65°)",
      labelDx: 42,
      labelDy: -26,
    });

    // Right panel
    ctx.save();
    roundRectPath(ctx, rightReg.x, rightReg.y, rightReg.w, rightReg.h, 14);
    ctx.fillStyle = "#f8fafc";
    ctx.fill();
    ctx.strokeStyle = "#dde5ef";
    ctx.lineWidth = 1.1;
    ctx.stroke();
    ctx.clip();

    const rx = rightReg.x + 14;
    const cw = rightReg.w - 28;
    let ry = rightReg.y + 22;

    ctx.fillStyle = "#115e59";
    ctx.font = `750 11.5px ${FONT}`;
    ctx.fillText("三圆外切余弦定理 (_RLR / _LRL)", rx, ry);

    ry += 10;
    roundRectPath(ctx, rx, ry, cw, 98, 10);
    ctx.fillStyle = "#ffffff";
    ctx.fill();
    ctx.strokeStyle = "#ddd6fe";
    ctx.stroke();

    ctx.fillStyle = C.purple;
    ctx.font = `700 10.5px ${MONO}`;
    ctx.fillText("tmp = (8R² - D²) / 8R² = cos(2π - d₂)", rx + 10, ry + 21);
    ctx.fillStyle = C.inkSoft;
    ctx.font = `500 10.5px ${FONT}`;
    ctx.fillText("• 存在边界: |tmp| ≤ 1 ⇔ 圆心距 D ≤ 4R", rx + 10, ry + 43);
    ctx.fillText("• 优弧铁律: d₂ = 2π - acos(tmp) > 180°", rx + 10, ry + 63);
    ctx.fillStyle = "#115e59";
    ctx.font = `700 10.5px ${FONT}`;
    ctx.fillText(`  本例 d₂ = 260.1° (4.54m)，6.81m 夺冠！`, rx + 10, ry + 83);

    ry += 116;
    ctx.fillStyle = "#115e59";
    ctx.font = `750 11.5px ${FONT}`;
    ctx.fillText("近距急调头六词全量成绩单", rx, ry);
    ry += 10;

    ch4.words.forEach((w) => {
      const isAct = w.word === focusWord;
      const isWin = w.word === ch4.winner;
      const rowH = 44;
      roundRectPath(ctx, rx, ry, cw, rowH, 8);
      ctx.fillStyle = !w.feasible ? "#fff1f0" : isAct ? "#e6f5f2" : "#ffffff";
      ctx.fill();
      ctx.strokeStyle = !w.feasible ? "#f2c1bc" : isAct ? "#0f766e" : "#dde5ef";
      ctx.lineWidth = isAct ? 1.7 : 1.0;
      ctx.stroke();

      ctx.fillStyle = !w.feasible ? C.red : C.ink;
      ctx.font = `750 11.5px ${MONO}`;
      ctx.fillText(w.word, rx + 10, ry + 17);

      if (w.feasible) {
        const barX = rx + 52;
        const barW = cw - 126;
        let curX = barX;
        w.segs.forEach((s) => {
          const sw = Math.max(3, (s.len / 14.0) * barW);
          ctx.fillStyle = modeColor(s.mode);
          ctx.fillRect(curX, ry + 9, sw, 11);
          curX += sw + 1;
        });

        ctx.fillStyle = isWin ? C.green : C.ink;
        ctx.font = `700 11px ${MONO}`;
        ctx.textAlign = "right";
        ctx.fillText(`${f2(w.total_len)}m${isWin ? " ★" : ""}`, rx + cw - 8, ry + 18);
        ctx.textAlign = "left";

        ctx.fillStyle = C.inkSoft;
        ctx.font = `500 10px ${MONO}`;
        ctx.fillText(
          `[${w.segs.map((s) => f2(s.len)).join(" + ")}]`,
          rx + 52,
          ry + 35
        );
      } else {
        ctx.fillStyle = C.red;
        ctx.font = `650 10.5px ${FONT}`;
        ctx.fillText("✗ 异侧圆重叠 < 2R (无内公切线)", rx + 52, ry + 26);
      }
      ry += rowH + 6;
    });
    ctx.restore();
  }

  /* ---------- Chapter 5: 6-Word Tournament & Direct Canvas Hit-Testing ---------- */

  function drawChapter5(ctx, region, state) {
    const ch5 = DATA.chapter5_hit_test;
    const pickedId = state.pickedId;
    const revealed = Boolean(pickedId);
    ch5HitTargets = [];

    const splitX = Math.round(region.w * 0.57);
    const leftReg = { x: region.x, y: region.y, w: splitX, h: region.h };
    const rightReg = {
      x: region.x + splitX + 6,
      y: region.y + 12,
      w: region.w - splitX - 18,
      h: region.h - 24,
    };

    const view = createWorldView(
      leftReg,
      { xMin: -5.4, xMax: 3.4, yMin: -5.3, yMax: 3.4 },
      { left: 36, right: 12, top: 18, bottom: 26 }
    );
    drawWorldGrid(ctx, view, 1, 1, "m");

    // 4 tangent circles
    drawTangentCircle(ctx, view, ch5.start_circles.L, 1.0, "L", {
      alpha: 0.55,
      label: "C_SL",
    });
    drawTangentCircle(ctx, view, ch5.start_circles.R, 1.0, "R", {
      alpha: 0.45,
      label: "C_SR",
    });
    drawTangentCircle(ctx, view, ch5.goal_circles.L, 1.0, "L", {
      alpha: 0.55,
      label: "C_GL",
    });
    drawTangentCircle(ctx, view, ch5.goal_circles.R, 1.0, "R", {
      alpha: 0.45,
      label: "C_GR",
    });

    const candPalette = {
      LSL: "#0f766e",
      RSL: "#7c3aed",
      RSR: "#1d4ed8",
      LSR: "#c2410c",
    };

    const pillOffsets = {
      LSL: { dx: -16, dy: -18 },
      RSL: { dx: 26, dy: 4 },
      RSR: { dx: 36, dy: 18 },
      LSR: { dx: -26, dy: -32 },
    };

    // Draw unselected feasible curves first, then selected/winner on top
    const ordered = ch5.candidates
      .filter((c) => c.feasible)
      .sort((a, b) => (a.id === pickedId ? 1 : b.id === pickedId ? -1 : 0));

    ordered.forEach((cand) => {
      const isPicked = cand.id === pickedId;
      const isWinner = cand.id === ch5.best_id;
      const col = candPalette[cand.id] || C.ink;

      if (isPicked) {
        drawSegmentedPath(ctx, view, cand.segs, {
          width: 4.1,
          showChevrons: true,
        });
      } else {
        drawPolylineWorld(ctx, view, cand.trace, {
          color: col,
          width: revealed && isWinner ? 3.2 : 2.3,
          dash: cand.id === "LSL" || cand.id === "RSR" ? [] : [6, 4],
          alpha: revealed ? (isWinner ? 0.95 : 0.48) : 0.82,
          halo: true,
        });
      }

      const screenPts = cand.trace.map((pt) => view.toPt(pt));
      const tipPt = view.toPt(cand.tip);
      const off = pillOffsets[cand.id] || { dx: 0, dy: 0 };
      const labelText = revealed
        ? `${cand.id} · ${f2(cand.total_len)}m${isWinner ? " ★" : ""}`
        : `点击选择 ${cand.id}`;

      const badge = drawPill(ctx, tipPt.x + off.dx, tipPt.y + off.dy, labelText, {
        bg: isPicked
          ? isWinner
            ? "#eaf8f1"
            : "#fff1f0"
          : "rgba(255, 255, 255, 0.96)",
        border: isPicked ? (isWinner ? "#047857" : "#dc2626") : col,
        borderWidth: isPicked ? 2.0 : 1.4,
        color: isPicked ? (isWinner ? "#145c43" : "#832218") : col,
        font: `750 11px ${MONO}`,
        height: 22,
        padX: 12,
        minX: view.left + 6,
        maxX: view.left + view.width - 6,
        minY: view.top + 6,
        maxY: view.top + view.height - 6,
      });

      ch5HitTargets.push({
        id: cand.id,
        badge,
        screenPts,
      });
    });

    drawPoseMarker(ctx, view, ch5.start, {
      color: C.ink,
      label: "起点 (1, 1, +45°)",
      labelDx: 30,
      labelDy: 26,
    });
    drawPoseMarker(ctx, view, ch5.goal, {
      color: C.green,
      label: "终点 (-3, -3, -45°)",
      labelDx: 58,
      labelDy: 35,
    });

    if (!revealed) {
      drawPill(
        ctx,
        view.left + view.width * 0.5,
        view.top + 18,
        "直接点击画布上的 4 条可行候选曲线，预测谁是全局最短路径！",
        { bg: "#fffbeb", border: "#f59e0b", color: "#92400e", font: `700 10.5px ${FONT}` }
      );
    }

    // Right panel: 6-word _PATH_TYPE_MAP evaluation table
    ctx.save();
    roundRectPath(ctx, rightReg.x, rightReg.y, rightReg.w, rightReg.h, 14);
    ctx.fillStyle = "#f8fafc";
    ctx.fill();
    ctx.strokeStyle = "#dde5ef";
    ctx.lineWidth = 1.1;
    ctx.stroke();
    ctx.clip();

    const rx = rightReg.x + 14;
    const cw = rightReg.w - 28;
    let ry = rightReg.y + 24;

    ctx.fillStyle = "#115e59";
    ctx.font = `750 12px ${FONT}`;
    ctx.fillText("六词闭合式并行枚举榜 (_PATH_TYPE_MAP)", rx, ry);
    ry += 18;
    ctx.fillStyle = C.inkSoft;
    ctx.font = `500 11px ${FONT}`;
    ctx.fillText(
      revealed
        ? "已揭晓全部候选三段弧长 [d₁, d₂, d₃] 与总长排序："
        : "点选左侧任一候选曲线后，揭晓精确三段弧长账单：",
      rx,
      ry
    );
    ry += 14;

    ch5.candidates.forEach((cand) => {
      const isPicked = cand.id === pickedId;
      const isWinner = cand.id === ch5.best_id;
      const rowH = 72;
      roundRectPath(ctx, rx, ry, cw, rowH, 10);
      ctx.fillStyle = !cand.feasible
        ? "#f1f5f9"
        : isPicked
        ? isWinner
          ? "#eaf8f1"
          : "#fff1f0"
        : "#ffffff";
      ctx.fill();
      ctx.strokeStyle = !cand.feasible
        ? "#cbd5e1"
        : isPicked
        ? isWinner
          ? "#047857"
          : "#dc2626"
        : "#dde5ef";
      ctx.lineWidth = isPicked ? 1.9 : 1.1;
      ctx.stroke();

      const badgeCol = candPalette[cand.id] || C.muted;
      ctx.fillStyle = !cand.feasible ? C.muted : badgeCol;
      ctx.font = `800 13px ${MONO}`;
      ctx.fillText(cand.id, rx + 11, ry + 21);

      const famTxt =
        cand.id === "LSL" || cand.id === "RSR"
          ? "CSC 外公切"
          : cand.id === "LSR" || cand.id === "RSL"
          ? "CSC 交叉内切"
          : "CCC 三圆相吻";
      ctx.fillStyle = C.inkSoft;
      ctx.font = `600 10.5px ${FONT}`;
      ctx.fillText(famTxt, rx + 50, ry + 21);

      if (!cand.feasible) {
        ctx.fillStyle = C.muted;
        ctx.font = `650 10.5px ${FONT}`;
        ctx.fillText("✗ 起止距 5.66m > 4R (4.0m) · 无相切解", rx + 11, ry + 48);
      } else if (!revealed) {
        roundRectPath(ctx, rx + 11, ry + 34, cw - 22, 14, 6);
        ctx.fillStyle = "#e2e8f0";
        ctx.fill();
        ctx.fillStyle = C.inkSoft;
        ctx.font = `600 10.5px ${MONO}`;
        ctx.fillText(
          `分段模式 [${cand.mode.join(" → ")}] · 点击画布揭晓长度`,
          rx + 11,
          ry + 62
        );
      } else {
        const barW = cw - 22;
        let bx = rx + 11;
        cand.segs.forEach((s) => {
          const sw = Math.max(4, (s.len / 16.0) * barW);
          ctx.fillStyle = modeColor(s.mode);
          ctx.fillRect(bx, ry + 32, sw, 12);
          bx += sw + 1.5;
        });

        ctx.fillStyle = isWinner ? C.green : C.ink;
        ctx.font = `750 11.5px ${MONO}`;
        ctx.textAlign = "right";
        ctx.fillText(
          `总长 ${f2(cand.total_len)}m${isWinner ? " ★ 最短" : ""}`,
          rx + cw - 10,
          ry + 21
        );
        ctx.textAlign = "left";

        ctx.fillStyle = C.inkSoft;
        ctx.font = `600 10.5px ${MONO}`;
        ctx.fillText(
          `${cand.mode[0]}(${f2(cand.lengths[0])}) + ${cand.mode[1]}(${f2(cand.lengths[1])}) + ${cand.mode[2]}(${f2(cand.lengths[2])}) m`,
          rx + 11,
          ry + 60
        );
      }
      ry += rowH + 8;
    });
    ctx.restore();
  }

  function distToSegment(px, py, ax, ay, bx, by) {
    const dx = bx - ax;
    const dy = by - ay;
    const lenSq = dx * dx + dy * dy;
    if (lenSq < 1e-6) return Math.hypot(px - ax, py - ay);
    const t = Math.max(0, Math.min(1, ((px - ax) * dx + (py - ay) * dy) / lenSq));
    return Math.hypot(px - (ax + t * dx), py - (ay + t * dy));
  }

  function hitTestChapter5(mx, my) {
    // 1. Check pill badges first (topmost priority)
    for (let i = ch5HitTargets.length - 1; i >= 0; i--) {
      const t = ch5HitTargets[i];
      const b = t.badge;
      if (
        Math.abs(mx - b.cx) <= b.width / 2 + 5 &&
        Math.abs(my - b.cy) <= b.height / 2 + 5
      ) {
        return t.id;
      }
    }
    // 2. Check proximity to curve polylines
    let bestId = null;
    let bestDist = 14;
    for (const t of ch5HitTargets) {
      const pts = t.screenPts;
      for (let j = 0; j < pts.length - 1; j++) {
        const d = distToSegment(
          mx,
          my,
          pts[j].x,
          pts[j].y,
          pts[j + 1].x,
          pts[j + 1].y
        );
        if (d < bestDist) {
          bestDist = d;
          bestId = t.id;
        }
      }
    }
    return bestId;
  }

  function getChapter5BadgeCenters() {
    const out = {};
    ch5HitTargets.forEach((t) => {
      out[t.id] = { x: Math.round(t.badge.cx), y: Math.round(t.badge.cy) };
    });
    return out;
  }

  /* ---------- Chapter 6: Curvature Scaling & "Back 1m -> 7.28m Loop" ---------- */

  function drawChapter6(ctx, region, state) {
    const ch6 = DATA.chapter6_experiments;
    const cur =
      ch6.cases.find((c) => c.key === state.caseKey) || ch6.cases[3];

    const splitX = Math.round(region.w * 0.54);
    const leftReg = { x: region.x, y: region.y, w: splitX, h: region.h };
    const rightReg = {
      x: region.x + splitX + 6,
      y: region.y + 12,
      w: region.w - splitX - 18,
      h: region.h - 24,
    };

    if (cur.scene === "back_1m") {
      const view = createWorldView(
        leftReg,
        { xMin: -2.75, xMax: 1.85, yMin: -1.15, yMax: 2.75 },
        { left: 36, right: 12, top: 18, bottom: 26 }
      );
      drawWorldGrid(ctx, view, 1, 1, "m");

      const pWallL = view.toPt([-2.65, 1.42]);
      const pWallR = view.toPt([1.75, 1.42]);
      ctx.save();
      ctx.fillStyle = "rgba(220, 38, 38, 0.08)";
      ctx.fillRect(pWallL.x, view.top, pWallR.x - pWallL.x, pWallL.y - view.top);
      ctx.strokeStyle = "#ef4444";
      ctx.lineWidth = 1.8;
      ctx.setLineDash([6, 4]);
      ctx.beginPath();
      ctx.moveTo(pWallL.x, pWallL.y);
      ctx.lineTo(pWallR.x, pWallR.y);
      ctx.stroke();
      ctx.restore();

      drawTangentCircle(ctx, view, [0, 1.0], 1.0, "L", {
        alpha: 0.65,
        fill: "rgba(15,118,110,0.06)",
        label: "C_SL (0,1)",
        labelDx: 26,
      });
      drawTangentCircle(ctx, view, [-1.0, 1.0], 1.0, "L", {
        alpha: 0.65,
        fill: "rgba(15,118,110,0.06)",
        label: "C_GL (-1,1)",
        labelDx: -26,
      });

      drawSegmentedPath(ctx, view, cur.segs, {
        width: 3.8,
        showChevrons: true,
      });

      drawPill(
        ctx,
        view.left + 84,
        pWallL.y - 13,
        "假想侧墙 y=1.4m (撞墙!)",
        {
          bg: "#fff1f0",
          border: "#f2c1bc",
          color: C.red,
          font: `700 10px ${FONT}`,
          height: 18,
          minX: view.left + 6,
        }
      );

      const pS = view.toPt([0, 0]);
      const pG = view.toPt([-1, 0]);
      drawArrowScreen(ctx, pS.x - 10, pS.y + 18, pG.x + 10, pG.y + 18, C.purple, 2.8, [5, 3]);
      drawPill(
        ctx,
        (pS.x + pG.x) / 2,
        pS.y + 46,
        "下一课 Reeds-Shepp 挂倒挡直退：仅 1.00m！",
        { bg: "#f5f3ff", border: "#8b5cf6", color: C.purple, font: `750 10.5px ${FONT}` }
      );

      drawPill(
        ctx,
        view.left + view.width * 0.5,
        view.top + 18,
        "纯前向 Dubins LSL: 3.14 + 1.00 + 3.14 = 7.28m!",
        {
          bg: "#fff7e8",
          border: "#d97706",
          color: "#92400e",
          font: `750 10.5px ${MONO}`,
        }
      );

      drawPoseMarker(ctx, view, [0, 0, 0], {
        color: C.ink,
        label: "起点 (0, 0, 0°)",
        labelDx: 56,
        labelDy: -24,
      });
      drawPoseMarker(ctx, view, [-1, 0, 0], {
        color: C.green,
        label: "后 1m 终点 (-1, 0, 0°)",
        labelDx: -64,
        labelDy: -24,
      });
    } else {
      const view = createWorldView(
        leftReg,
        { xMin: -5.4, xMax: 4.2, yMin: -5.2, yMax: 5.7 },
        { left: 36, right: 12, top: 18, bottom: 26 }
      );
      drawWorldGrid(ctx, view, 2, 2, "m");

      const defCase = ch6.cases[1];
      if (cur.key !== "default_r100") {
        drawPolylineWorld(
          ctx,
          view,
          defCase.segs.flatMap((s) => s.pts),
          { color: "#94a3b8", width: 2.0, dash: [5, 4], alpha: 0.7 }
        );
      }

      const R = cur.radius;
      const sYaw = Math.PI / 4;
      const gYaw = -Math.PI / 4;
      drawTangentCircle(
        ctx,
        view,
        [1 - R * Math.sin(sYaw), 1 + R * Math.cos(sYaw)],
        R,
        "L",
        {
          alpha: 0.75,
          fill: "rgba(15,118,110,0.08)",
          label: `R=${f2(R)}m`,
        }
      );
      drawTangentCircle(
        ctx,
        view,
        [-3 - R * Math.sin(gYaw), -3 + R * Math.cos(gYaw)],
        R,
        "L",
        {
          alpha: 0.75,
          fill: "rgba(15,118,110,0.08)",
          label: `R=${f2(R)}m`,
        }
      );

      drawSegmentedPath(ctx, view, cur.segs, {
        width: 3.8,
        showChevrons: true,
      });

      drawPoseMarker(ctx, view, cur.start, {
        color: C.ink,
        label: "起点 (1, 1, +45°)",
        labelDx: 34,
        labelDy: 25,
      });
      drawPoseMarker(ctx, view, cur.goal, {
        color: C.green,
        label: "终点 (-3, -3, -45°)",
        labelDx: 42,
        labelDy: 24,
      });

      drawPill(
        ctx,
        view.left + view.width * 0.5,
        view.top + 18,
        `κ=${cur.curvature} (R=${f2(cur.radius)}m) ⇒ ${cur.word} 总长 ${f2(cur.total_len)}m`,
        { bg: "#f0fdfa", border: "#0f766e", color: "#115e59", font: `700 10.5px ${FONT}` }
      );
    }

    // Right panel
    ctx.save();
    roundRectPath(ctx, rightReg.x, rightReg.y, rightReg.w, rightReg.h, 14);
    ctx.fillStyle = "#f8fafc";
    ctx.fill();
    ctx.strokeStyle = "#dde5ef";
    ctx.lineWidth = 1.1;
    ctx.stroke();
    ctx.clip();

    const rx = rightReg.x + 14;
    const cw = rightReg.w - 28;
    let ry = rightReg.y + 24;

    ctx.fillStyle = "#115e59";
    ctx.font = `750 12px ${FONT}`;
    ctx.fillText("四组受控实验路径长度对比", rx, ry);
    ry += 14;

    ch6.cases.forEach((c) => {
      const active = c.key === cur.key;
      const rowH = 62;
      roundRectPath(ctx, rx, ry, cw, rowH, 9);
      ctx.fillStyle = active
        ? c.key === "no_reverse_penalty"
          ? "#fff7ed"
          : "#e6f5f2"
        : "#ffffff";
      ctx.fill();
      ctx.strokeStyle = active
        ? c.key === "no_reverse_penalty"
          ? "#ea580c"
          : "#0f766e"
        : "#dde5ef";
      ctx.lineWidth = active ? 1.8 : 1.0;
      ctx.stroke();

      ctx.fillStyle = C.ink;
      ctx.font = `700 11px ${FONT}`;
      ctx.fillText(c.title, rx + 10, ry + 18);

      const barW = cw - 86;
      let bx = rx + 10;
      c.segs.forEach((s) => {
        const sw = Math.max(4, (s.len / 16.0) * barW);
        ctx.fillStyle = modeColor(s.mode);
        ctx.fillRect(bx, ry + 28, sw, 11);
        bx += sw + 1.5;
      });

      ctx.fillStyle = c.key === "no_reverse_penalty" ? "#c2410c" : C.ink;
      ctx.font = `750 11px ${MONO}`;
      ctx.textAlign = "right";
      ctx.fillText(`${f2(c.total_len)}m`, rx + cw - 10, ry + 38);
      ctx.textAlign = "left";

      ctx.fillStyle = C.inkSoft;
      ctx.font = `500 10px ${MONO}`;
      ctx.fillText(
        `R=${f2(c.radius)}m · [${c.lengths.map((v) => f2(v)).join(" + ")}]`,
        rx + 10,
        ry + 53
      );
      ry += rowH + 8;
    });

    const remH = Math.max(120, rightReg.y + rightReg.h - ry - 14);
    roundRectPath(ctx, rx, ry, cw, remH, 10);
    ctx.fillStyle = "#f5f3ff";
    ctx.fill();
    ctx.strokeStyle = "#ddd6fe";
    ctx.stroke();

    ctx.fillStyle = C.purple;
    ctx.font = `750 11.5px ${FONT}`;
    ctx.fillText("非完整运动学规划三部曲演进路线", rx + 10, ry + 21);

    const steps = [
      "18. Dubins (本课)：纯前进 + 最小半径 R，6 词 O(1)",
      "19. Reeds-Shepp：解锁倒挡换向，7.28m 缩回 1.00m!",
      "20. Hybrid A*：车姿栅格搜索 + 避障 + RS 入库!",
    ];
    let sy = ry + 44;
    steps.forEach((line, i) => {
      ctx.fillStyle = i === 0 ? "#115e59" : C.ink;
      ctx.font = `${i === 0 ? "700" : "550"} 10.5px ${FONT}`;
      ctx.fillText(line, rx + 10, sy);
      sy += 24;
    });
    ctx.restore();
  }

  window.DUBINS_DRAW = {
    prepareCanvas,
    drawHero,
    drawChapter1,
    drawChapter2,
    drawChapter3,
    drawChapter4,
    drawChapter5,
    hitTestChapter5,
    getChapter5BadgeCenters,
    drawChapter6,
  };
})();
