/* Custom Canvas 2D visualizations for Reeds-Shepp Path Planning (`reeds_shepp_basics`):
 * - Hero: Repo `main()` (-1,-4,-20°)->(5,5,+25°), RS `R⁻|L⁺R⁺` (19.65m) vs Dubins (71.51m)
 * - Ch1: Signed lengths `±d`, orange diamond cusp `◆` (continuous yaw, v=0) & `[-π, π]` vs `[0, 2π)`
 * - Ch2: Klein 4-group symmetry (`12 × 4 = 48`): `Identity / timeflip / reflect / both` on 1 solver
 * - Ch3: Tight-space maneuvers: In-place 180° K-turn `L⁺|R⁻|L⁺ = π` & Parallel Park `R⁺|L⁻R⁻|L⁺`
 * - Ch4: Exact `90° (π/2)` right-angle sectors & 5-segment `CCSCC` upper-bound theorem
 * - Ch5: 5-candidate `calc_paths` tournament with direct canvas hit-testing
 * - Ch6: Gear-shift / reverse cost rank flip (`BACK_COST / SB_COST`) & parked-car collision -> Hybrid A*
 */
(() => {
  "use strict";

  const DATA = window.REEDS_SHEPP_WIREFRAME;
  const FONT =
    '"Noto Sans SC", "PingFang SC", "Microsoft YaHei", "WenQuanYi Micro Hei", system-ui, sans-serif';
  const MONO = "ui-monospace, SFMono-Regular, Menlo, Consolas, monospace";

  const C = {
    ink: "#14213d",
    inkSoft: "#475569",
    muted: "#8692a4",
    grid: "#e7eef6",
    fwdL: "#0f766e",
    fwdS: "#d97706",
    fwdR: "#1d4ed8",
    rev: "#7c3aed",
    cusp: "#ea580c",
    dubins: "#94a3b8",
    green: "#047857",
    red: "#b42318",
    warn: "#dc2626",
  };

  let ch5HitTargets = [];

  function f2(v) {
    return (Math.round((Number(v) + 1e-9) * 100) / 100).toFixed(2);
  }

  function segStrokeColor(mode, gear, monoColor) {
    if (monoColor) return monoColor;
    if (gear < 0) return C.rev;
    if (mode === "L") return C.fwdL;
    if (mode === "S") return C.fwdS;
    return C.fwdR;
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
    const spanX = Math.max(1e-3, bounds.xMax - bounds.xMin);
    const spanY = Math.max(1e-3, bounds.yMax - bounds.yMin);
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

  function autoBounds(pointGroups, padFrac = 0.14, minSpan = 2.0) {
    let xMin = Infinity;
    let xMax = -Infinity;
    let yMin = Infinity;
    let yMax = -Infinity;
    pointGroups.forEach((grp) => {
      if (!grp) return;
      grp.forEach((pt) => {
        if (!pt) return;
        if (pt[0] < xMin) xMin = pt[0];
        if (pt[0] > xMax) xMax = pt[0];
        if (pt[1] < yMin) yMin = pt[1];
        if (pt[1] > yMax) yMax = pt[1];
      });
    });
    const sx = Math.max(minSpan, xMax - xMin);
    const sy = Math.max(minSpan, yMax - yMin);
    const cx = (xMin + xMax) / 2;
    const cy = (yMin + yMax) / 2;
    return {
      xMin: cx - (sx / 2) * (1 + padFrac * 2),
      xMax: cx + (sx / 2) * (1 + padFrac * 2),
      yMin: cy - (sy / 2) * (1 + padFrac * 2),
      yMax: cy + (sy / 2) * (1 + padFrac * 2),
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
    const labelEveryX =
      width / ((bounds.xMax - bounds.xMin) / stepX) < 36 ? stepX * 2 : stepX;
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
    const labelEveryY =
      height / ((bounds.yMax - bounds.yMin) / stepY) < 26 ? stepY * 2 : stepY;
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
    const col = options.color || (side === "L" ? C.fwdL : C.fwdR);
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
    ctx.lineWidth = options.lineWidth || 1.4;
    ctx.stroke();
    ctx.setLineDash([]);

    ctx.beginPath();
    ctx.arc(c.x, c.y, 2.5, 0, Math.PI * 2);
    ctx.fillStyle = col;
    ctx.fill();

    if (options.label) {
      ctx.globalAlpha = Math.min(1, alpha + 0.35);
      ctx.font = `700 10px ${FONT}`;
      ctx.fillStyle = col;
      ctx.textAlign = "center";
      ctx.textBaseline = "middle";
      ctx.fillText(
        options.label,
        c.x + (options.labelDx ?? 0),
        c.y + (options.labelDy ?? 0)
      );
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
    ctx.strokeStyle = options.color || C.fwdL;
    ctx.globalAlpha = options.alpha ?? 1.0;
    ctx.lineWidth = options.width || 2.8;
    ctx.lineCap = "round";
    ctx.lineJoin = "round";
    ctx.stroke();
    ctx.restore();
  }

  function drawDiamondMarker(ctx, x, y, size = 6.2, fill = C.cusp) {
    ctx.save();
    ctx.translate(x, y);
    ctx.rotate(Math.PI / 4);
    ctx.fillStyle = fill;
    ctx.strokeStyle = "#ffffff";
    ctx.lineWidth = 2.0;
    ctx.fillRect(-size, -size, size * 2, size * 2);
    ctx.strokeRect(-size, -size, size * 2, size * 2);
    ctx.restore();
  }

  function drawRSPath(ctx, view, rsObj, options = {}) {
    if (!rsObj || !rsObj.segs) return;
    const width = options.width || 3.6;
    const alpha = options.alpha ?? 1.0;
    const monoColor = options.monoColor || null;

    rsObj.segs.forEach((seg) => {
      if (!seg.pts || seg.pts.length < 2) return;
      const isRev = seg.gear < 0;
      const col = segStrokeColor(seg.mode, seg.gear, monoColor);
      drawPolylineWorld(ctx, view, seg.pts, {
        color: col,
        width,
        alpha,
        dash: isRev ? [8, 5] : [],
        halo: options.halo ?? true,
      });

      if (options.showChevrons && seg.pts.length >= 6) {
        const mid = Math.floor(seg.pts.length / 2);
        const p0 = view.toPt(seg.pts[mid - 1]);
        const p1 = view.toPt(seg.pts[mid + 1]);
        if (Math.hypot(p1.x - p0.x, p1.y - p0.y) >= 4) {
          drawArrowScreen(ctx, p0.x, p0.y, p1.x, p1.y, col, 2.0);
        }
      }
    });

    // Junction dots (non-cusp)
    if (options.showJunctions !== false) {
      ctx.save();
      ctx.beginPath();
      ctx.rect(view.left, view.top, view.width, view.height);
      ctx.clip();
      for (let i = 0; i < rsObj.segs.length - 1; i++) {
        const s0 = rsObj.segs[i];
        const s1 = rsObj.segs[i + 1];
        if (s0.gear * s1.gear < 0) continue; // drawn as diamond cusp below!
        const pts = s0.pts;
        const p = view.toPt(pts[pts.length - 1]);
        ctx.beginPath();
        ctx.arc(p.x, p.y, 3.6, 0, Math.PI * 2);
        ctx.fillStyle = "#ffffff";
        ctx.fill();
        ctx.lineWidth = 1.8;
        ctx.strokeStyle = segStrokeColor(s0.mode, s0.gear, monoColor);
        ctx.globalAlpha = alpha;
        ctx.stroke();
      }
      ctx.restore();
    }

    // Gear-shift diamond cusps!
    if (rsObj.cusps && rsObj.cusps.length && options.showCusps !== false) {
      ctx.save();
      ctx.beginPath();
      ctx.rect(view.left, view.top, view.width, view.height);
      ctx.clip();
      ctx.globalAlpha = alpha;
      rsObj.cusps.forEach((cp) => {
        const p = view.toPt([cp[0], cp[1]]);
        if (options.showCuspHeading) {
          const rad = (cp[2] * Math.PI) / 180;
          drawArrowScreen(
            ctx,
            p.x,
            p.y,
            p.x + Math.cos(rad) * 20,
            p.y - Math.sin(rad) * 20,
            C.cusp,
            1.8
          );
        }
        drawDiamondMarker(ctx, p.x, p.y, options.cuspSize || 5.5, C.cusp);
      });
      ctx.restore();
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
    ctx.rotate(-yawRad);

    roundRectPath(ctx, -carLen * 0.45, -carWid / 2, carLen, carWid, 3.5);
    ctx.fillStyle = options.fill || "rgba(255, 255, 255, 0.96)";
    ctx.fill();
    ctx.lineWidth = 1.8;
    ctx.strokeStyle = color;
    ctx.stroke();

    roundRectPath(ctx, carLen * 0.08, -carWid * 0.34, carLen * 0.32, carWid * 0.68, 2);
    ctx.fillStyle = color;
    ctx.globalAlpha = 0.26;
    ctx.fill();
    ctx.globalAlpha = 1;
    ctx.restore();

    const arrowLen = options.arrowLenPx ?? 23;
    drawArrowScreen(
      ctx,
      p.x,
      p.y,
      p.x + Math.cos(yawRad) * arrowLen,
      p.y - Math.sin(yawRad) * arrowLen,
      color,
      2.2
    );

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
    const sc = DATA.chapter1_cusps.scenes[0]; // repo_main
    const rsPts = sc.rs.segs.flatMap((s) => s.pts);
    const bounds = autoBounds([rsPts, sc.dubins.pts], 0.1, 10.0);
    const view = createWorldView(region, bounds, {
      left: 34,
      right: 12,
      top: 10,
      bottom: 20,
    });
    drawWorldGrid(ctx, view, 5, 5, "m");

    // Giant forward-only Dubins loop (71.51m)
    drawPolylineWorld(ctx, view, sc.dubins.pts, {
      color: C.dubins,
      width: 2.0,
      dash: [6, 5],
      alpha: 0.85,
    });

    // Bold Reeds-Shepp winner R- | L+ R+ (19.65m)
    drawRSPath(ctx, view, sc.rs, {
      width: 3.9,
      showChevrons: true,
      showCuspHeading: true,
    });

    drawPoseMarker(ctx, view, sc.start, {
      color: C.ink,
      label: "起点 (-1,-4,-20°)",
      labelDx: 46,
      labelDy: 24,
    });
    drawPoseMarker(ctx, view, sc.goal, {
      color: C.green,
      label: "终点 (5,5,+25°)",
      labelDx: 36,
      labelDy: 24,
    });

    const pCusp = view.toPt([sc.rs.cusps[0][0], sc.rs.cusps[0][1]]);
    drawPill(ctx, pCusp.x - 10, pCusp.y - 22, "换向尖点 ◆ v=0", {
      bg: "#fff7ed",
      border: C.cusp,
      color: "#9a3412",
      font: `700 10px ${FONT}`,
      minX: view.left + 6,
    });

    // Label on giant Dubins outer loop
    const dubFar = sc.dubins.pts[Math.floor(sc.dubins.pts.length * 0.46)];
    const pDub = view.toPt(dubFar);
    drawPill(ctx, pDub.x, pDub.y + 18, "纯前向 Dubins RSR = 71.51m (绕巨圈!)", {
      bg: "rgba(255,255,255,0.92)",
      border: "#cbd5e1",
      color: C.inkSoft,
      font: `650 10px ${FONT}`,
      minX: view.left + 6,
      maxX: view.left + view.width - 6,
      maxY: view.top + view.height - 6,
    });

    drawPill(
      ctx,
      view.left + view.width * 0.5,
      view.top + 18,
      `Reeds-Shepp ${sc.rs.word} = ${f2(sc.rs.total_len)}m ★ (省 72.5%!)`,
      { bg: "#eaf8f1", border: "#0f766e", color: "#115e59", font: `750 10.5px ${FONT}` }
    );
  }

  /* ---------- Chapter 1: Signed Lengths & Gear-Shift Cusps ---------- */

  function drawChapter1(ctx, region, state) {
    const ch1 = DATA.chapter1_cusps;
    const sc = ch1.scenes[state.sceneIdx] || ch1.scenes[0];

    const splitX = Math.round(region.w * 0.55);
    const leftReg = { x: region.x, y: region.y, w: splitX, h: region.h };
    const rightReg = {
      x: region.x + splitX + 6,
      y: region.y + 12,
      w: region.w - splitX - 18,
      h: region.h - 24,
    };

    const rsPts = sc.rs.segs.flatMap((s) => s.pts);
    const includeDub = state.zoomMode !== "cusp_zoom";
    const ptsForBounds = includeDub ? [rsPts, sc.dubins.pts] : [rsPts];
    const bounds =
      sc.key === "back_1m"
        ? { xMin: -2.4, xMax: 1.5, yMin: -0.9, yMax: 2.55 }
        : autoBounds(ptsForBounds, 0.14, 10.0);

    const view = createWorldView(leftReg, bounds, {
      left: 36,
      right: 12,
      top: 16,
      bottom: 26,
    });
    drawWorldGrid(ctx, view, sc.key === "back_1m" ? 1 : 5, sc.key === "back_1m" ? 1 : 5, "m");

    // Draw companion circle on cusp zoom or back_1m
    if (sc.key === "back_1m") {
      drawTangentCircle(ctx, view, [0, 1], 1.0, "L", {
        alpha: 0.45,
        label: "Dubins 左圆 R=1m",
      });
    } else if (!includeDub) {
      drawTangentCircle(ctx, view, sc.start_circles.R, sc.radius, "R", {
        alpha: 0.45,
        label: "起点右圆 R=10m",
      });
    }

    // Dubins baseline
    drawPolylineWorld(ctx, view, sc.dubins.pts, {
      color: C.dubins,
      width: 2.1,
      dash: [6, 5],
      alpha: 0.85,
    });

    // Reeds-Shepp path
    drawRSPath(ctx, view, sc.rs, {
      width: 4.0,
      showChevrons: true,
      showCuspHeading: true,
      cuspSize: 6.0,
    });

    if (sc.key === "repo_main") {
      drawPoseMarker(ctx, view, sc.start, {
        color: C.ink,
        label: "起点 (-1,-4,-20°)",
        labelDx: 48,
        labelDy: 24,
      });
      drawPoseMarker(ctx, view, sc.goal, {
        color: C.green,
        label: "终点 (5,5,+25°)",
        labelDx: 36,
        labelDy: 24,
      });
      const cp = sc.rs.cusps[0];
      const pC = view.toPt([cp[0], cp[1]]);
      drawPill(
        ctx,
        pC.x + (includeDub ? 18 : 68),
        pC.y - 24,
        `尖点 (${cp[0].toFixed(1)}, ${cp[1].toFixed(1)}, 朝向 ${cp[2].toFixed(1)}°)`,
        {
          bg: "#fff7ed",
          border: C.cusp,
          color: "#9a3412",
          font: `700 10px ${FONT}`,
          minX: view.left + 6,
          maxX: view.left + view.width - 6,
        }
      );
    } else {
      drawPoseMarker(ctx, view, sc.start, {
        color: C.ink,
        label: "起点 (0,0,0°)",
        labelDx: 48,
        labelDy: -24,
      });
      drawPoseMarker(ctx, view, sc.goal, {
        color: C.green,
        label: "后 1m 终点 (-1,0,0°)",
        labelDx: -56,
        labelDy: -24,
      });
      const pMid = view.toPt([-0.5, 0]);
      drawPill(ctx, pMid.x, pMid.y + 30, "Reeds-Shepp S⁻ = -1.00m 直退秒达！", {
        bg: "#f5f3ff",
        border: C.rev,
        color: C.rev,
        font: `750 10.5px ${FONT}`,
      });
    }

    drawPill(
      ctx,
      view.left + view.width * 0.5,
      view.top + 18,
      `RS ${sc.rs.word} = ${f2(sc.rs.total_len)}m  vs  Dubins ${sc.dubins.word} = ${f2(sc.dubins.total_len)}m`,
      { bg: "#eaf8f1", border: "#0f766e", color: "#115e59", font: `750 10.5px ${FONT}` }
    );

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
    const cw = rightReg.w - 28;
    let ry = rightReg.y + 22;

    ctx.fillStyle = "#115e59";
    ctx.font = `750 11.5px ${FONT}`;
    ctx.fillText("零速换挡尖点 (◆) 与 ±180° 短弧法则", rx, ry);

    ry += 12;
    roundRectPath(ctx, rx, ry, cw, 114, 10);
    ctx.fillStyle = "#ffffff";
    ctx.fill();
    ctx.strokeStyle = "#fed7aa";
    ctx.stroke();

    ctx.fillStyle = "#9a3412";
    ctx.font = `750 11px ${FONT}`;
    ctx.fillText("◆ 换挡尖点为何真车能开？（对比折线尖角）", rx + 10, ry + 20);
    ctx.fillStyle = C.inkSoft;
    ctx.font = `500 10.5px ${FONT}`;
    ctx.fillText("• 零速换挡：先刹停到车速=0，再挂挡反打舵起步", rx + 10, ry + 42);
    ctx.fillText("• 朝向连续：前后两段圆弧在尖点共享同一车头角！", rx + 10, ry + 62);
    ctx.fillStyle = C.rev;
    ctx.font = `700 10.5px ${FONT}`;
    ctx.fillText("• 对称短弧 [-180°, +180°]：告别超半圈傻绕弯！", rx + 10, ry + 84);
    ctx.fillStyle = C.inkSoft;
    ctx.font = `500 10px ${FONT}`;
    ctx.fillText("  (往前正绕 +270° 不如挂倒挡退 -90°，立省 3 倍!)", rx + 10, ry + 103);

    ry += 132;
    ctx.fillStyle = "#115e59";
    ctx.font = `750 11.5px ${FONT}`;
    ctx.fillText(`当前路径 ${sc.rs.word} 有符号分段账单`, rx, ry);
    ry += 10;

    sc.rs.segs.forEach((s, idx) => {
      const rowH = 48;
      roundRectPath(ctx, rx, ry, cw, rowH, 8);
      ctx.fillStyle = s.gear < 0 ? "#f5f3ff" : "#f0fdfa";
      ctx.fill();
      ctx.strokeStyle = s.gear < 0 ? "#ddd6fe" : "#b8dfd9";
      ctx.stroke();

      const tag = `${s.mode}${s.gear > 0 ? "⁺ (前进 D)" : "⁻ (倒车 R)"}`;
      ctx.fillStyle = s.gear < 0 ? C.rev : C.fwdL;
      ctx.font = `750 11px ${FONT}`;
      ctx.fillText(`第 ${idx + 1} 段：${tag}`, rx + 10, ry + 18);

      ctx.fillStyle = C.ink;
      ctx.font = `700 11px ${MONO}`;
      ctx.textAlign = "right";
      ctx.fillText(`${s.len >= 0 ? "+" : ""}${f2(s.len)} m`, rx + cw - 10, ry + 18);
      ctx.textAlign = "left";

      const barW = cw - 20;
      const wFill = Math.max(8, (s.abs_len / Math.max(1.2, sc.rs.total_len)) * barW);
      roundRectPath(ctx, rx + 10, ry + 28, barW, 10, 5);
      ctx.fillStyle = "#e2e8f0";
      ctx.fill();
      roundRectPath(ctx, rx + 10, ry + 28, wFill, 10, 5);
      ctx.fillStyle = segStrokeColor(s.mode, s.gear);
      ctx.fill();

      ry += rowH + 8;
    });

    // Total savings summary box
    const remH = Math.max(66, rightReg.y + rightReg.h - ry - 14);
    roundRectPath(ctx, rx, ry, cw, remH, 10);
    ctx.fillStyle = "#eaf8f1";
    ctx.fill();
    ctx.strokeStyle = "#83c9a7";
    ctx.stroke();
    ctx.fillStyle = "#145c43";
    ctx.font = `750 11.5px ${FONT}`;
    ctx.fillText(
      `总轮距 Σ|d_i| = ${f2(sc.rs.total_len)} m (省下 ${sc.saved_pct.toFixed(1)}%!)`,
      rx + 10,
      ry + 24
    );
    ctx.fillStyle = C.inkSoft;
    ctx.font = `500 10.5px ${FONT}`;
    ctx.fillText(
      `对比纯前向 Dubins (${sc.dubins.word})：${f2(sc.dubins.total_len)} m`,
      rx + 10,
      ry + 46
    );
    ctx.restore();
  }

  /* ---------- Chapter 2: 12 × 4 = 48 Klein Four-Group Symmetry ---------- */

  function drawChapter2(ctx, region, state) {
    const ch2 = DATA.chapter2_symmetries;
    const curVar = ch2.variants[state.symIdx] || ch2.variants[0];

    const splitX = Math.round(region.w * 0.53);
    const leftReg = { x: region.x, y: region.y, w: splitX, h: region.h };
    const rightReg = {
      x: region.x + splitX + 6,
      y: region.y + 12,
      w: region.w - splitX - 18,
      h: region.h - 24,
    };

    const allPts = ch2.variants.map((v) => v.segs.flatMap((s) => s.pts));
    const bounds = autoBounds(allPts, 0.2, 2.5);
    const view = createWorldView(leftReg, bounds, {
      left: 36,
      right: 12,
      top: 18,
      bottom: 26,
    });
    drawWorldGrid(ctx, view, 0.5, 0.5, "m");

    // Faint ghost of the other 3 symmetry variants
    ch2.variants.forEach((v, idx) => {
      if (idx === state.symIdx) return;
      drawPolylineWorld(
        ctx,
        view,
        v.segs.flatMap((s) => s.pts),
        { color: "#cbd5e1", width: 1.8, dash: [4, 4], alpha: 0.75 }
      );
    });

    // Active symmetry variant
    drawRSPath(ctx, view, curVar, {
      width: 4.0,
      showChevrons: true,
      cuspSize: 5.8,
    });

    drawPoseMarker(ctx, view, ch2.start, {
      color: C.ink,
      label: "同一起点 (0, 0, 0°)",
      labelDx: -36,
      labelDy: 26,
    });
    drawPoseMarker(ctx, view, ch2.goal, {
      color: C.green,
      label: "同一终点 (0.6, 0.35, +135°)",
      labelDx: 12,
      labelDy: -28,
    });

    const symLabels = [
      "① 原样直算",
      "② 倒放录像 (正↔退)",
      "③ 左右照镜 (L↔R)",
      "④ 双镜同开 ★",
    ];

    drawPill(
      ctx,
      view.left + view.width * 0.5,
      view.top + 18,
      `${symLabels[state.symIdx] || symLabels[0]} ⇒ ${curVar.word} (总长 ${f2(curVar.total_len)}m)`,
      { bg: "#f0fdfa", border: "#0f766e", color: "#115e59", font: `750 10.5px ${FONT}` }
    );

    // Right panel: 4-symmetry matrix + 6-family inventory (12 × 4 = 48)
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
    ctx.fillText("单套公式 × 双魔镜（倒放 + 照镜）= 一变四", rx, ry);
    ry += 10;

    ch2.variants.forEach((v, idx) => {
      const act = idx === state.symIdx;
      const rowH = 52;
      roundRectPath(ctx, rx, ry, cw, rowH, 9);
      ctx.fillStyle = act ? "#e6f5f2" : "#ffffff";
      ctx.fill();
      ctx.strokeStyle = act ? "#0f766e" : "#dde5ef";
      ctx.lineWidth = act ? 1.8 : 1.0;
      ctx.stroke();

      ctx.fillStyle = act ? "#115e59" : C.ink;
      ctx.font = `750 11px ${FONT}`;
      ctx.fillText(symLabels[idx] || v.title, rx + 10, ry + 18);

      ctx.fillStyle = C.rev;
      ctx.font = `750 11.5px ${MONO}`;
      ctx.textAlign = "right";
      ctx.fillText(`${v.word} (${f2(v.total_len)}m)`, rx + cw - 10, ry + 18);
      ctx.textAlign = "left";

      ctx.fillStyle = C.inkSoft;
      ctx.font = `500 10px ${MONO}`;
      ctx.fillText(
        `${v.formula_desc.split(" → ")[0]} → [${v.lengths.map((d) => (d >= 0 ? `+${f2(d)}` : f2(d))).join(", ")}]`,
        rx + 10,
        ry + 38
      );
      ry += rowH + 6;
    });

    // 6-Family table (12 * 4 = 48)
    ry += 8;
    ctx.fillStyle = "#115e59";
    ctx.font = `750 11.5px ${FONT}`;
    ctx.fillText("六大几何家族：12 套基础式 × 4 对称 = 48 槽位", rx, ry);
    ry += 10;

    const tblH = rightReg.y + rightReg.h - ry - 12;
    roundRectPath(ctx, rx, ry, cw, Math.max(150, tblH), 10);
    ctx.fillStyle = "#ffffff";
    ctx.fill();
    ctx.strokeStyle = "#dde5ef";
    ctx.stroke();

    let ty = ry + 20;
    ch2.families.forEach((f) => {
      ctx.fillStyle = C.ink;
      ctx.font = `750 10.5px ${MONO}`;
      ctx.fillText(f.family, rx + 10, ty);

      ctx.fillStyle = "#0f766e";
      ctx.font = `700 10px ${MONO}`;
      ctx.fillText(`${f.base_count}×4=${f.total_slots}`, rx + 62, ty);

      const compactNote = f.note
        .replace("首尖点接 90° 直段", "首尖点 90°")
        .replace("直段接 90° 末尖点", "末尖点 90°")
        .replace("双 90° 五段封顶", "双 90° 封顶");
      ctx.fillStyle = C.inkSoft;
      ctx.font = `500 9.6px ${FONT}`;
      ctx.fillText(`${f.pattern} (${compactNote})`, rx + 108, ty);
      ty += 23;
    });
    ctx.restore();
  }

  /* ---------- Chapter 3: K-Turn (L|R|L) & Parallel Parking (LR|LR) ---------- */

  function drawChapter3(ctx, region, state) {
    const ch3 = DATA.chapter3_maneuvers;
    const cur = ch3.cases[state.caseIdx] || ch3.cases[0];

    const splitX = Math.round(region.w * 0.55);
    const leftReg = { x: region.x, y: region.y, w: splitX, h: region.h };
    const rightReg = {
      x: region.x + splitX + 6,
      y: region.y + 12,
      w: region.w - splitX - 18,
      h: region.h - 24,
    };

    const rsPts = cur.rs.segs.flatMap((s) => s.pts);
    const includeDub = state.showDubins !== false;
    const bounds = autoBounds(
      includeDub ? [rsPts, cur.dubins.pts] : [rsPts],
      0.18,
      3.0
    );

    const view = createWorldView(leftReg, bounds, {
      left: 36,
      right: 12,
      top: 18,
      bottom: 26,
    });
    drawWorldGrid(ctx, view, 1, 1, "m");

    // Companion circles
    cur.circles.forEach((cc) => {
      drawTangentCircle(ctx, view, cc.center, cur.radius, cc.side, {
        alpha: 0.45,
        fill:
          cc.side === "L"
            ? "rgba(15, 118, 110, 0.05)"
            : "rgba(124, 58, 237, 0.05)",
        label: cc.label,
      });
    });

    if (includeDub) {
      drawPolylineWorld(ctx, view, cur.dubins.pts, {
        color: C.dubins,
        width: 2.0,
        dash: [6, 5],
        alpha: 0.8,
      });
    }

    drawRSPath(ctx, view, cur.rs, {
      width: 4.0,
      showChevrons: true,
      showCuspHeading: true,
      cuspSize: 6.0,
    });

    if (cur.key === "k_turn_180") {
      // Start and Goal are both at (0,0), facing 0° and 180°!
      drawPoseMarker(ctx, view, cur.start, {
        color: C.ink,
        label: "起点 (0,0, 0° 朝东)",
        labelDx: -52,
        labelDy: -26,
      });
      drawPoseMarker(ctx, view, cur.goal, {
        color: C.green,
        label: "终点 (0,0, 180° 朝西!)",
        labelDx: -52,
        labelDy: 26,
      });
      const c0 = view.toPt([cur.rs.cusps[0][0], cur.rs.cusps[0][1]]);
      const c1 = view.toPt([cur.rs.cusps[1][0], cur.rs.cusps[1][1]]);
      drawPill(ctx, c0.x + 48, c0.y - 16, "尖点① (+60°)", {
        bg: "#fff7ed",
        border: C.cusp,
        color: "#9a3412",
        font: `700 10px ${FONT}`,
      });
      drawPill(ctx, c1.x + 48, c1.y + 18, "尖点② (+120°)", {
        bg: "#fff7ed",
        border: C.cusp,
        color: "#9a3412",
        font: `700 10px ${FONT}`,
      });
    } else {
      drawPoseMarker(ctx, view, cur.start, {
        color: C.ink,
        label: "通道起点 (0, 0, 0°)",
        labelDx: -38,
        labelDy: 26,
      });
      drawPoseMarker(ctx, view, cur.goal, {
        color: C.green,
        label: "侧方车位 (0, 1.5, 0°)",
        labelDx: 38,
        labelDy: -26,
      });
    }

    drawPill(
      ctx,
      view.left + view.width * 0.5,
      view.top + 18,
      `RS ${cur.rs.word} = ${f2(cur.rs.total_len)}m ★  vs  Dubins ${cur.dubins.word} = ${f2(cur.dubins.total_len)}m`,
      { bg: "#eaf8f1", border: "#0f766e", color: "#115e59", font: `750 10.5px ${FONT}` }
    );

    // Right panel: Step-by-step driver maneuver ledger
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
    ctx.fillText(cur.title, rx, ry);
    ry += 12;

    let runningYaw = cur.start[2];
    cur.rs.segs.forEach((s, idx) => {
      const dYawDeg =
        s.mode === "S"
          ? 0
          : ((s.mode === "L" ? s.len : -s.len) / cur.radius) * (180 / Math.PI);
      const nextYaw = runningYaw + dYawDeg;
      const rowH = 56;
      roundRectPath(ctx, rx, ry, cw, rowH, 9);
      ctx.fillStyle = s.gear < 0 ? "#f5f3ff" : "#ffffff";
      ctx.fill();
      ctx.strokeStyle = s.gear < 0 ? "#c4b5fd" : "#cbd6e4";
      ctx.stroke();

      const actName =
        s.gear > 0
          ? `第 ${idx + 1} 把：挂 D 挡 · ${s.mode === "L" ? "左满舵前进" : "右满舵前进"}`
          : `第 ${idx + 1} 把：挂 R 挡 · ${s.mode === "L" ? "左满舵倒车" : "右满舵倒车"}`;
      ctx.fillStyle = s.gear < 0 ? C.rev : C.fwdL;
      ctx.font = `750 11px ${FONT}`;
      ctx.fillText(actName, rx + 10, ry + 19);

      ctx.fillStyle = C.ink;
      ctx.font = `700 10.5px ${MONO}`;
      ctx.textAlign = "right";
      ctx.fillText(`${s.len >= 0 ? "+" : ""}${f2(s.len)}m`, rx + cw - 10, ry + 19);
      ctx.textAlign = "left";

      ctx.fillStyle = C.inkSoft;
      ctx.font = `550 10px ${MONO}`;
      ctx.fillText(
        `车头航向: ${runningYaw.toFixed(0)}° → ${nextYaw.toFixed(0)}° (Δyaw = ${dYawDeg >= 0 ? "+" : ""}${dYawDeg.toFixed(0)}°)`,
        rx + 10,
        ry + 40
      );
      runningYaw = nextYaw;
      ry += rowH + 8;
    });

    const boxH = Math.max(106, rightReg.y + rightReg.h - ry - 14);
    roundRectPath(ctx, rx, ry, cw, boxH, 10);
    ctx.fillStyle = "#fffbeb";
    ctx.fill();
    ctx.strokeStyle = "#f1d7ac";
    ctx.stroke();
    ctx.fillStyle = "#92400e";
    ctx.font = `750 11px ${FONT}`;
    ctx.fillText("核心几何顿悟", rx + 10, ry + 20);

    const noteLines =
      cur.key === "k_turn_180"
        ? [
            "右满舵倒车 R⁻(-60°) 时，车尾向右下退，",
            "车头继续逆时针左转 +60°！三次 +60° 同向",
            "累加，仅滚过 π=3.14m 就原地掉头 180°！",
          ]
        : [
            "四圆弧侧移要求中间两段倒车弧严格等长：",
            "L⁻(-1.07m) 与 R⁻(-1.07m) 组成对称 S 弯，",
            "巧妙化解车轮不能横着平移的转向几何限制！",
          ];
    let ny = ry + 42;
    ctx.fillStyle = C.inkSoft;
    ctx.font = `500 10.5px ${FONT}`;
    noteLines.forEach((ln) => {
      ctx.fillText(ln, rx + 10, ny);
      ny += 20;
    });
    ctx.restore();
  }

  /* ---------- Chapter 4: Exact 90° (π/2) Arcs & 5-Segment CCSCC ---------- */

  function drawParkingBay(ctx, view, cx, cy, label) {
    const x0 = cx - 0.85;
    const x1 = cx + 0.85;
    const yBottom = cy - 1.15;
    const yTop = cy + 0.85;
    const pBL = view.toPt([x0, yBottom]);
    const pTL = view.toPt([x0, yTop]);
    const pBR = view.toPt([x1, yBottom]);
    const pTR = view.toPt([x1, yTop]);

    ctx.save();
    ctx.fillStyle = "rgba(15, 118, 110, 0.04)";
    ctx.fillRect(pTL.x, pTL.y, pTR.x - pTL.x, pBL.y - pTL.y);
    ctx.strokeStyle = "#94a3b8";
    ctx.lineWidth = 2.0;
    ctx.beginPath();
    ctx.moveTo(pTL.x, pTL.y);
    ctx.lineTo(pBL.x, pBL.y);
    ctx.lineTo(pBR.x, pBR.y);
    ctx.lineTo(pTR.x, pTR.y);
    ctx.stroke();

    ctx.fillStyle = C.inkSoft;
    ctx.font = `700 10px ${FONT}`;
    ctx.textAlign = "center";
    ctx.fillText(label, (pBL.x + pBR.x) / 2, pBL.y + 13);
    ctx.restore();
  }

  function drawNinetySector(ctx, view, centerWorld, arcPts) {
    if (!arcPts || arcPts.length < 2) return;
    const c = view.toPt(centerWorld);
    ctx.save();
    ctx.beginPath();
    ctx.rect(view.left, view.top, view.width, view.height);
    ctx.clip();

    ctx.beginPath();
    ctx.moveTo(c.x, c.y);
    arcPts.forEach((pt) => {
      const p = view.toPt(pt);
      ctx.lineTo(p.x, p.y);
    });
    ctx.closePath();
    ctx.fillStyle = "rgba(124, 58, 237, 0.16)";
    ctx.fill();
    ctx.strokeStyle = "rgba(124, 58, 237, 0.65)";
    ctx.lineWidth = 1.3;
    ctx.setLineDash([3, 3]);
    ctx.stroke();
    ctx.setLineDash([]);

    const midPt = view.toPt(arcPts[Math.floor(arcPts.length / 2)]);
    ctx.fillStyle = C.rev;
    ctx.font = `800 10px ${MONO}`;
    ctx.textAlign = "center";
    ctx.textBaseline = "middle";
    ctx.fillText("90°(π/2)", (c.x + midPt.x) * 0.5, (c.y + midPt.y) * 0.5);
    ctx.restore();
  }

  function drawChapter4(ctx, region, state) {
    const ch4 = DATA.chapter4_ninety_deg;
    const curItem =
      ch4.candidates.find((c) => c.key === state.candKey) || ch4.candidates[0];
    const curData = curItem.data;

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
      { xMin: -1.6, xMax: 6.1, yMin: -1.7, yMax: 3.4 },
      { left: 36, right: 12, top: 18, bottom: 26 }
    );
    drawWorldGrid(ctx, view, 1, 1, "m");

    drawParkingBay(ctx, view, 0.0, 0.0, "1号垂直车位");
    drawParkingBay(ctx, view, 4.5, 0.0, "2号目标车位");

    // Ghost alternatives
    ch4.candidates.forEach((c) => {
      if (c.key === curItem.key) return;
      drawPolylineWorld(
        ctx,
        view,
        c.data.segs.flatMap((s) => s.pts),
        { color: "#cbd5e1", width: 1.7, dash: [4, 4], alpha: 0.7 }
      );
    });

    // Highlight exact 90-deg quarter-circle sectors on CCSCC!
    if (curItem.key === "ccscc_5") {
      drawNinetySector(ctx, view, ch4.r90_center, curData.segs[1].pts);
      drawNinetySector(ctx, view, ch4.l90_center, curData.segs[3].pts);
    }

    drawRSPath(ctx, view, curData, {
      width: 4.0,
      showChevrons: true,
      cuspSize: 6.0,
    });

    drawPoseMarker(ctx, view, ch4.start, {
      color: C.ink,
      label: "1号位 (0,0,+90°)",
      labelDx: -12,
      labelDy: 34,
    });
    drawPoseMarker(ctx, view, ch4.goal, {
      color: C.green,
      label: "2号位 (4.5,0,+90°)",
      labelDx: 10,
      labelDy: 34,
    });

    drawPill(
      ctx,
      view.left + view.width * 0.5,
      view.top + 18,
      `${curItem.label}：${curData.word} = ${f2(curData.total_len)}m`,
      { bg: "#f0fdfa", border: "#0f766e", color: "#115e59", font: `750 10.5px ${FONT}` }
    );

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
    ctx.fillText("90° (π/2) 直角过渡弧与五段封顶定理", rx, ry);

    ry += 10;
    roundRectPath(ctx, rx, ry, cw, 114, 10);
    ctx.fillStyle = "#ffffff";
    ctx.fill();
    ctx.strokeStyle = "#ddd6fe";
    ctx.stroke();

    ctx.fillStyle = C.rev;
    ctx.font = `750 11px ${FONT}`;
    ctx.fillText("为什么尖点与直线 S 之间必夹 90° 圆弧？", rx + 10, ry + 20);
    ctx.fillStyle = C.inkSoft;
    ctx.font = `500 10.5px ${FONT}`;
    ctx.fillText("• 若过渡圆弧 ≠ 90°，微移尖点即可用斜切直线", rx + 10, ry + 41);
    ctx.fillText("  抄近道缩短总长！唯独转满 π/2=1.57m 最优。", rx + 10, ry + 60);
    ctx.fillStyle = "#115e59";
    ctx.font = `700 10.5px ${FONT}`;
    ctx.fillText("• 五段封顶：CCSCC (L|R₉₀SL₉₀|R) 是全局最长", rx + 10, ry + 83);
    ctx.fillText("  段数结构，>5 段皆可化简为 ≤5 段更短曲线！", rx + 10, ry + 101);

    ry += 132;
    ctx.fillStyle = "#115e59";
    ctx.font = `750 11.5px ${FONT}`;
    ctx.fillText("平行车位换库三代词组段长对比", rx, ry);
    ry += 12;

    ch4.candidates.forEach((c) => {
      const act = c.key === curItem.key;
      const d = c.data;
      const rowH = 74;
      roundRectPath(ctx, rx, ry, cw, rowH, 9);
      ctx.fillStyle = act ? "#e6f5f2" : "#ffffff";
      ctx.fill();
      ctx.strokeStyle = act ? "#0f766e" : "#dde5ef";
      ctx.lineWidth = act ? 1.8 : 1.0;
      ctx.stroke();

      ctx.fillStyle = C.ink;
      ctx.font = `750 11px ${FONT}`;
      ctx.fillText(c.label, rx + 10, ry + 19);

      ctx.fillStyle = c.key === "ccscc_5" ? C.green : C.ink;
      ctx.font = `750 11.5px ${MONO}`;
      ctx.textAlign = "right";
      ctx.fillText(`${f2(d.total_len)}m`, rx + cw - 10, ry + 19);
      ctx.textAlign = "left";

      let bx = rx + 10;
      const barW = cw - 20;
      d.segs.forEach((s) => {
        const sw = Math.max(4, (s.abs_len / 7.0) * barW);
        ctx.fillStyle = segStrokeColor(s.mode, s.gear);
        ctx.fillRect(bx, ry + 30, sw, 11);
        bx += sw + 1.5;
      });

      ctx.fillStyle = C.inkSoft;
      ctx.font = `550 10px ${MONO}`;
      ctx.fillText(
        `分段 [${d.lengths.map((v) => (v >= 0 ? `+${f2(v)}` : f2(v))).join(",")}] m`,
        rx + 10,
        ry + 58
      );
      ry += rowH + 10;
    });
    ctx.restore();
  }

  /* ---------- Chapter 5: 5-Candidate Tournament & Canvas Hit-Testing ---------- */

  function drawChapter5(ctx, region, state) {
    const ch5 = DATA.chapter5_hit_test;
    const pickedId = state.pickedId;
    const revealed = Boolean(pickedId);
    ch5HitTargets = [];

    const splitX = Math.round(region.w * 0.55);
    const leftReg = { x: region.x, y: region.y, w: splitX, h: region.h };
    const rightReg = {
      x: region.x + splitX + 6,
      y: region.y + 12,
      w: region.w - splitX - 18,
      h: region.h - 24,
    };

    const allTraces = ch5.candidates.map((c) => c.trace);
    const bounds = autoBounds(allTraces, 0.12, 14.0);
    const view = createWorldView(leftReg, bounds, {
      left: 36,
      right: 12,
      top: 22,
      bottom: 26,
    });
    drawWorldGrid(ctx, view, 5, 5, "m");

    const palette = {
      "R-L+R+": "#0f766e",
      "R+L-R-L+": "#7c3aed",
      "L-R-L+": "#1d4ed8",
      "L+R+L-R-": "#d97706",
      "R+L-R+": "#c2410c",
    };

    const pillOffsets = {
      "R-L+R+": { dx: -44, dy: 4 },
      "R+L-R-L+": { dx: -26, dy: -6 },
      "L-R-L+": { dx: 12, dy: -22 },
      "L+R+L-R-": { dx: 18, dy: 24 },
      "R+L-R+": { dx: -10, dy: 14 },
    };

    const ordered = [...ch5.candidates].sort((a, b) =>
      a.id === pickedId ? 1 : b.id === pickedId ? -1 : 0
    );

    ordered.forEach((cand) => {
      const isPicked = cand.id === pickedId;
      const isWinner = cand.id === ch5.best_id;
      const col = palette[cand.id] || C.ink;

      if (isPicked) {
        drawRSPath(ctx, view, cand, {
          width: 4.1,
          showChevrons: true,
          cuspSize: 6.0,
        });
      } else {
        cand.segs.forEach((seg) => {
          drawPolylineWorld(ctx, view, seg.pts, {
            color: col,
            width: revealed && isWinner ? 3.2 : 2.2,
            dash: seg.gear < 0 ? [6, 4] : [],
            alpha: revealed ? (isWinner ? 0.92 : 0.45) : 0.8,
            halo: true,
          });
        });
        cand.cusps.forEach((cp) => {
          const p = view.toPt([cp[0], cp[1]]);
          drawDiamondMarker(ctx, p.x, p.y, 4.3, col);
        });
      }

      const screenPts = cand.trace.map((pt) => view.toPt(pt));
      const tipPt = view.toPt(cand.tip);
      const off = pillOffsets[cand.id] || { dx: 0, dy: 0 };
      const labelText = revealed
        ? `${cand.word} · ${f2(cand.total_len)}m${isWinner ? " ★" : ""}`
        : `点击选择 ${cand.word}`;

      const badge = drawPill(ctx, tipPt.x + off.dx, tipPt.y + off.dy, labelText, {
        bg: isPicked
          ? isWinner
            ? "#eaf8f1"
            : "#fff1f0"
          : "rgba(255, 255, 255, 0.96)",
        border: isPicked ? (isWinner ? "#047857" : "#dc2626") : col,
        borderWidth: isPicked ? 2.0 : 1.4,
        color: isPicked ? (isWinner ? "#145c43" : "#832218") : col,
        font: `750 10.5px ${MONO}`,
        height: 21,
        padX: 11,
        minX: view.left + 6,
        maxX: view.left + view.width - 6,
        minY: view.top + 28,
        maxY: view.top + view.height - 6,
      });

      ch5HitTargets.push({ id: cand.id, badge, screenPts });
    });

    drawPoseMarker(ctx, view, ch5.start, {
      color: C.ink,
      label: "起点 (-1,-4,-20°)",
      labelDx: -38,
      labelDy: 24,
    });
    drawPoseMarker(ctx, view, ch5.goal, {
      color: C.green,
      label: "终点 (5,5,+25°)",
      labelDx: 34,
      labelDy: -24,
    });

    if (!revealed) {
      drawPill(
        ctx,
        view.left + view.width * 0.5,
        view.top + 14,
        "直接点击画布上的 5 条候选曲线，预测谁是全局最短冠军！",
        { bg: "#fffbeb", border: "#f59e0b", color: "#92400e", font: `700 10px ${FONT}` }
      );
    }

    // Right panel: 5-candidate leaderboard + Dubins reference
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
    ctx.fillText("五条正倒候选比短榜 (实线前进 / 虚线倒车)", rx, ry);
    ry += 17;
    ctx.fillStyle = C.inkSoft;
    ctx.font = `500 10.5px ${FONT}`;
    ctx.fillText(
      `同场景纯前向 Dubins 最优 = ${f2(ch5.dubins_len)} m`,
      rx,
      ry
    );
    ry += 12;

    ch5.candidates.forEach((cand) => {
      const isPicked = cand.id === pickedId;
      const isWinner = cand.id === ch5.best_id;
      const rowH = 82;
      roundRectPath(ctx, rx, ry, cw, rowH, 10);
      ctx.fillStyle = isPicked
        ? isWinner
          ? "#eaf8f1"
          : "#fff1f0"
        : "#ffffff";
      ctx.fill();
      ctx.strokeStyle = isPicked
        ? isWinner
          ? "#047857"
          : "#dc2626"
        : "#dde5ef";
      ctx.lineWidth = isPicked ? 1.9 : 1.0;
      ctx.stroke();

      const col = palette[cand.id] || C.ink;
      ctx.fillStyle = col;
      ctx.font = `800 12px ${MONO}`;
      ctx.fillText(cand.word, rx + 10, ry + 20);

      ctx.fillStyle = C.inkSoft;
      ctx.font = `600 10px ${FONT}`;
      ctx.fillText(`${cand.family} · ${cand.cusp_count} 次尖点`, rx + 106, ry + 20);

      if (!revealed) {
        roundRectPath(ctx, rx + 10, ry + 34, cw - 20, 13, 6);
        ctx.fillStyle = "#e2e8f0";
        ctx.fill();
        ctx.fillStyle = C.inkSoft;
        ctx.font = `600 10px ${MONO}`;
        ctx.fillText("点击左侧画布曲线揭晓正/倒里程明细", rx + 10, ry + 63);
      } else {
        ctx.fillStyle = isWinner ? C.green : C.ink;
        ctx.font = `750 11.5px ${MONO}`;
        ctx.textAlign = "right";
        ctx.fillText(
          `${f2(cand.total_len)}m${isWinner ? " ★" : ""}`,
          rx + cw - 10,
          ry + 20
        );
        ctx.textAlign = "left";

        const barW = cw - 20;
        let bx = rx + 10;
        cand.segs.forEach((s) => {
          const sw = Math.max(4, (s.abs_len / 56.0) * barW);
          ctx.fillStyle = segStrokeColor(s.mode, s.gear);
          ctx.fillRect(bx, ry + 32, sw, 11);
          bx += sw + 1.5;
        });

        ctx.fillStyle = C.inkSoft;
        ctx.font = `550 10px ${MONO}`;
        ctx.fillText(
          `前进 ${f2(cand.fwd_len)}m + 倒车 ${f2(cand.rev_len)}m`,
          rx + 10,
          ry + 57
        );
        ctx.fillText(
          `[${cand.lengths.map((v) => (v >= 0 ? `+${v.toFixed(1)}` : v.toFixed(1))).join(", ")}]`,
          rx + 10,
          ry + 72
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

  /* ---------- Chapter 6: Gear-Shift Penalty & Obstacle Crash -> Hybrid A* ---------- */

  function drawChapter6(ctx, region, state) {
    const ch6 = DATA.chapter6_experiments;
    const curCase =
      ch6.cases.find((c) => c.key === state.caseKey) || ch6.cases[3];

    const splitX = Math.round(region.w * 0.54);
    const leftReg = { x: region.x, y: region.y, w: splitX, h: region.h };
    const rightReg = {
      x: region.x + splitX + 6,
      y: region.y + 12,
      w: region.w - splitX - 18,
      h: region.h - 24,
    };

    const view = createWorldView(
      leftReg,
      { xMin: -1.6, xMax: 6.1, yMin: -1.75, yMax: 3.7 },
      { left: 36, right: 12, top: 18, bottom: 26 }
    );
    drawWorldGrid(ctx, view, 1, 1, "m");

    drawParkingBay(ctx, view, 0.0, 0.0, "1号起始车位");
    drawParkingBay(ctx, view, 4.5, 0.0, "2号目标车位");

    if (curCase.has_obstacle) {
      // Draw parked neighbor car obstacle box [1.45, -1.20, 3.05, 0.95]
      const [ox0, oy0, ox1, oy1] = ch6.obstacle_box;
      const pTL = view.toPt([ox0, oy1]);
      const pBR = view.toPt([ox1, oy0]);
      ctx.save();
      roundRectPath(ctx, pTL.x, pTL.y, pBR.x - pTL.x, pBR.y - pTL.y, 7);
      ctx.fillStyle = "rgba(220, 38, 38, 0.20)";
      ctx.fill();
      ctx.strokeStyle = C.warn;
      ctx.lineWidth = 2.2;
      ctx.stroke();

      ctx.fillStyle = C.red;
      ctx.font = `800 11px ${FONT}`;
      ctx.textAlign = "center";
      ctx.fillText("停放邻车障碍", (pTL.x + pBR.x) / 2, (pTL.y + pBR.y) / 2 - 6);
      ctx.font = `650 9.5px ${FONT}`;
      ctx.fillText("(RS 全员横穿撞车!)", (pTL.x + pBR.x) / 2, (pTL.y + pBR.y) / 2 + 10);
      ctx.restore();

      // Draw all RS curves in red dashed collision state
      ch6.paths_pool.forEach((pk) => {
        drawPolylineWorld(
          ctx,
          view,
          pk.segs.flatMap((s) => s.pts),
          { color: "#ef4444", width: 2.0, dash: [5, 4], alpha: 0.72 }
        );
      });

      // Sketch safe Hybrid A* aisle detour concept in green above obstacle!
      const detourPts = [
        [0.0, 0.0],
        [0.2, 1.35],
        [1.1, 2.25],
        [2.6, 2.55],
        [4.1, 2.15],
        [4.5, 1.15],
        [4.5, 0.0],
      ];
      drawPolylineWorld(ctx, view, detourPts, {
        color: C.green,
        width: 3.0,
        dash: [8, 4],
        halo: true,
      });
      const pAisle = view.toPt([2.35, 2.95]);
      drawPill(
        ctx,
        pAisle.x,
        pAisle.y,
        "下一课 Hybrid A*：先驶入上方过道绕开邻车，再挂倒挡 RS 入库！",
        {
          bg: "#eaf8f1",
          border: "#047857",
          color: "#145c43",
          font: `750 10px ${FONT}`,
          minX: view.left + 6,
          maxX: view.left + view.width - 6,
        }
      );
    } else {
      // Cost-weighted mode: draw non-winners faint, winner bold!
      const winObj = ch6.paths_pool.find((p) => p.id === curCase.winner_id);
      ch6.paths_pool.forEach((pk) => {
        if (pk.id === curCase.winner_id) return;
        drawPolylineWorld(
          ctx,
          view,
          pk.segs.flatMap((s) => s.pts),
          { color: "#cbd5e1", width: 1.7, dash: [4, 4], alpha: 0.7 }
        );
      });
      if (winObj) {
        drawRSPath(ctx, view, winObj, {
          width: 4.0,
          showChevrons: true,
          cuspSize: 6.0,
        });
        drawPill(
          ctx,
          view.left + view.width * 0.5,
          view.top + 18,
          `胜出曲线 ${winObj.word} (${winObj.cusp_count} 次换挡 · 滚距 ${f2(winObj.total_len)}m)`,
          { bg: "#eaf8f1", border: "#0f766e", color: "#115e59", font: `750 10.5px ${FONT}` }
        );
      }
    }

    drawPoseMarker(ctx, view, ch6.start, {
      color: C.ink,
      label: "1号位 (0,0,+90°)",
      labelDx: -12,
      labelDy: 34,
    });
    drawPoseMarker(ctx, view, ch6.goal, {
      color: C.green,
      label: "2号位 (4.5,0,+90°)",
      labelDx: 10,
      labelDy: 34,
    });

    // Right panel: Weighted cost scoreboard + Hybrid A* finale preview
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
    ctx.fillText("综合泊车账单 = 前进米 + 倒车权重 + 换挡罚分", rx, ry);
    ry += 16;
    ctx.fillStyle = C.inkSoft;
    ctx.font = `600 10.5px ${FONT}`;
    ctx.fillText(
      `当前权重: 倒车×${curCase.back_weight}, 每次换挡+${curCase.cusp_penalty}m`,
      rx,
      ry
    );
    ry += 10;

    curCase.scores.forEach((sc) => {
      const isWin = sc.id === curCase.winner_id;
      const rowH = 54;
      roundRectPath(ctx, rx, ry, cw, rowH, 9);
      ctx.fillStyle = !sc.feasible
        ? "#fff1f0"
        : isWin
        ? "#eaf8f1"
        : "#ffffff";
      ctx.fill();
      ctx.strokeStyle = !sc.feasible
        ? "#f2c1bc"
        : isWin
        ? "#047857"
        : "#dde5ef";
      ctx.lineWidth = isWin ? 1.8 : 1.0;
      ctx.stroke();

      ctx.fillStyle = !sc.feasible ? C.red : C.ink;
      ctx.font = `750 11px ${MONO}`;
      ctx.fillText(sc.word, rx + 10, ry + 19);

      ctx.textAlign = "right";
      if (!sc.feasible) {
        ctx.fillStyle = C.red;
        ctx.font = `750 10.5px ${FONT}`;
        ctx.fillText("✗ 撞穿中间邻车!", rx + cw - 10, ry + 19);
      } else {
        ctx.fillStyle = isWin ? C.green : C.ink;
        ctx.font = `750 11.5px ${MONO}`;
        ctx.fillText(
          `J = ${f2(sc.weighted_cost)}${isWin ? " ★" : ""}`,
          rx + cw - 10,
          ry + 19
        );
      }
      ctx.textAlign = "left";

      ctx.fillStyle = C.inkSoft;
      ctx.font = `500 10px ${MONO}`;
      ctx.fillText(
        `滚距 ${f2(sc.total_len)}m (D:${f2(sc.fwd_len)} / R:${f2(sc.rev_len)}) · ${sc.cusp_count}次换挡`,
        rx + 10,
        ry + 39
      );
      ry += rowH + 7;
    });

    const remH = Math.max(96, rightReg.y + rightReg.h - ry - 12);
    roundRectPath(ctx, rx, ry, cw, remH, 10);
    ctx.fillStyle = "#f5f3ff";
    ctx.fill();
    ctx.strokeStyle = "#ddd6fe";
    ctx.stroke();
    ctx.fillStyle = C.rev;
    ctx.font = `750 11px ${FONT}`;
    ctx.fillText("下一课终章预告：第 20 课 Hybrid A* 自动泊车", rx + 10, ry + 20);
    ctx.fillStyle = C.inkSoft;
    ctx.font = `500 10px ${FONT}`;
    ctx.fillText("• 三维 (x, y, 朝向) 网格搜索绕过邻车与立柱", rx + 10, ry + 42);
    ctx.fillText("• 内置倒车与换挡罚分，告别原地来回搓方向盘", rx + 10, ry + 62);
    ctx.fillText("• 近库调用本课正倒曲线一击精准入位！", rx + 10, ry + 82);
    ctx.restore();
  }

  window.REEDS_SHEPP_DRAW = {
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
