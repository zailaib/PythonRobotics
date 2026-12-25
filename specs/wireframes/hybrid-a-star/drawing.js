/* ============================================================================
 * Hybrid A* Path Planning Interactive Wireframe — Canvas 2D Visuals
 * Renders:
 *   Hero / Ch1: Two-Bay Parking Garage (Hybrid A* vs 2D Grid vs Blind RS)
 *               + 3D Voxel Continuous-in-Discrete Inspector
 *   Ch2:        42 Motion Primitives (21/10/11) + Two-Stage Collision Check
 *               (BUBBLE_R = 2.372m coarse circle + Local [-1.0,3.3]x[-1,1] rect)
 *   Ch3:        60x60m S-Baffle Warehouse 2D Backward Dijkstra Heatmap (h_dp)
 *               32 nodes vs 3,736 Euclidean nodes (116.8x speedup!)
 *   Ch4:        Direct Canvas Hit-Testing on 4 Child Pose Candidates (f = g + H*h_dp)
 *   Ch5:        4-Stage Analytic Expansion (Reeds-Shepp terminal shot)
 *   Ch6:        H_COST = 1 / 5 / 15 Controlled Runs + 60x60m Benchmark + 20-Lesson Stack
 * ============================================================================ */

(function () {
  "use strict";

  const DATA = window.HYBRID_ASTAR_WIREFRAME;
  const META = DATA.meta;

  const COLORS = {
    ink: "#14213d",
    ink2: "#39465e",
    ink3: "#66748a",
    muted: "#94a3b8",
    grid: "#e8eff7",
    voxelLine: "#cbd5e1",
    fwd: "#0f766e",
    rev: "#7c3aed",
    tree: "#38bdf8",
    cusp: "#ea580c",
    amber: "#d97706",
    green: "#059669",
    red: "#dc2626",
    blue: "#2563eb",
    wallFill: "#334155",
    wallDot: "#1e293b",
  };

  const FONT = '"Noto Sans SC", "PingFang SC", "Microsoft YaHei", sans-serif';
  const MONO = "ui-monospace, SFMono-Regular, Menlo, Consolas, monospace";

  function f2(v) {
    return (Math.round((Number(v) + 1e-9) * 100) / 100).toFixed(2);
  }

  function f1(v) {
    return (Math.round((Number(v) + 1e-9) * 10) / 10).toFixed(1);
  }

  let ch4HitTargets = [];

  function prepareCanvas(canvas) {
    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    const rect = canvas.getBoundingClientRect();
    const width = Math.max(300, Math.round(rect.width));
    const height = Math.max(220, Math.round(rect.height));
    const targetW = Math.round(width * dpr);
    const targetH = Math.round(height * dpr);
    if (canvas.width !== targetW || canvas.height !== targetH) {
      canvas.width = targetW;
      canvas.height = targetH;
    }
    const ctx = canvas.getContext("2d");
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.clearRect(0, 0, width, height);
    return { ctx, width, height };
  }

  function makeTransform(bounds, region, pad = 22) {
    const rx = region.x + pad;
    const ry = region.y + pad;
    const rw = Math.max(40, region.w - pad * 2);
    const rh = Math.max(40, region.h - pad * 2);
    const spanX = Math.max(1e-6, bounds.xmax - bounds.xmin);
    const spanY = Math.max(1e-6, bounds.ymax - bounds.ymin);
    const scale = Math.min(rw / spanX, rh / spanY);
    const usedW = spanX * scale;
    const usedH = spanY * scale;
    const ox = rx + (rw - usedW) * 0.5;
    const oy = ry + (rh - usedH) * 0.5;
    return {
      s: scale,
      x: (wx) => ox + (wx - bounds.xmin) * scale,
      y: (wy) => oy + (bounds.ymax - wy) * scale,
    };
  }

  function roundRectPath(ctx, x, y, w, h, r) {
    const rr = Math.min(r, w * 0.5, h * 0.5);
    ctx.beginPath();
    ctx.moveTo(x + rr, y);
    ctx.arcTo(x + w, y, x + w, y + h, rr);
    ctx.arcTo(x + w, y + h, x, y + h, rr);
    ctx.arcTo(x, y + h, x, y, rr);
    ctx.arcTo(x, y, x + w, y, rr);
    ctx.closePath();
  }

  function drawPill(ctx, text, cx, cy, opts = {}) {
    ctx.save();
    ctx.font = opts.font || `700 11px ${FONT}`;
    const padX = opts.padX || 8;
    const h = opts.h || 21;
    const tw = ctx.measureText(text).width;
    const w = tw + padX * 2;
    const x = cx - w * 0.5;
    const y = cy - h * 0.5;
    roundRectPath(ctx, x, y, w, h, opts.r || 7);
    ctx.fillStyle = opts.bg || "rgba(255,255,255,0.95)";
    ctx.fill();
    if (opts.border) {
      ctx.strokeStyle = opts.border;
      ctx.lineWidth = opts.borderWidth || 1.2;
      ctx.stroke();
    }
    ctx.fillStyle = opts.color || COLORS.ink;
    ctx.textAlign = "center";
    ctx.textBaseline = "middle";
    ctx.fillText(text, cx, cy + 0.5);
    ctx.restore();
    return { x, y, w, h };
  }

  function beginClippedCard(ctx, x, y, w, h, bg = "#ffffff", border = "#dde5ef") {
    ctx.save();
    roundRectPath(ctx, x, y, w, h, 14);
    ctx.fillStyle = bg;
    ctx.fill();
    ctx.strokeStyle = border;
    ctx.lineWidth = 1;
    ctx.stroke();
    roundRectPath(ctx, x + 2, y + 2, w - 4, h - 4, 12);
    ctx.clip();
  }

  function beginLeftViewport(ctx, reg) {
    ctx.save();
    ctx.beginPath();
    ctx.rect(reg.x, reg.y, reg.w, reg.h);
    ctx.clip();
  }

  function drawVoxelGrid(ctx, proj, bounds, step = 2.0, alpha = 0.7) {
    ctx.save();
    ctx.strokeStyle = COLORS.grid;
    ctx.globalAlpha = alpha;
    ctx.lineWidth = 1;
    const x0 = Math.ceil(bounds.xmin / step) * step;
    const y0 = Math.ceil(bounds.ymin / step) * step;
    for (let gx = x0; gx <= bounds.xmax + 1e-6; gx += step) {
      const px = proj.x(gx);
      ctx.beginPath();
      ctx.moveTo(px, proj.y(bounds.ymin));
      ctx.lineTo(px, proj.y(bounds.ymax));
      ctx.stroke();
    }
    for (let gy = y0; gy <= bounds.ymax + 1e-6; gy += step) {
      const py = proj.y(gy);
      ctx.beginPath();
      ctx.moveTo(proj.x(bounds.xmin), py);
      ctx.lineTo(proj.x(bounds.xmax), py);
      ctx.stroke();
    }
    ctx.restore();
  }

  function drawPolyline(ctx, proj, pts, opts = {}) {
    if (!pts || pts.length < 2) return;
    ctx.save();
    ctx.beginPath();
    ctx.moveTo(proj.x(pts[0][0]), proj.y(pts[0][1]));
    for (let i = 1; i < pts.length; i++) {
      ctx.lineTo(proj.x(pts[i][0]), proj.y(pts[i][1]));
    }
    ctx.strokeStyle = opts.color || COLORS.fwd;
    ctx.lineWidth = opts.width || 2.8;
    if (opts.dash) ctx.setLineDash(opts.dash);
    ctx.lineCap = "round";
    ctx.lineJoin = "round";
    if (opts.alpha !== undefined) ctx.globalAlpha = opts.alpha;
    ctx.stroke();
    ctx.restore();
  }

  function drawDirectionRuns(ctx, proj, runs, opts = {}) {
    if (!runs) return;
    const w = opts.width || 3.2;
    const alpha = opts.alpha !== undefined ? opts.alpha : 1;
    runs.forEach((r) => {
      drawPolyline(ctx, proj, r.pts, {
        color: r.forward ? opts.fwdColor || COLORS.fwd : opts.revColor || COLORS.rev,
        width: w,
        dash: r.forward ? null : opts.revDash || [7, 5],
        alpha,
      });
    });
  }

  function drawCuspDiamond(ctx, proj, pose, r = 5.5) {
    const px = proj.x(pose[0]);
    const py = proj.y(pose[1]);
    ctx.save();
    ctx.translate(px, py);
    ctx.rotate(Math.PI * 0.25);
    ctx.fillStyle = COLORS.cusp;
    ctx.strokeStyle = "#ffffff";
    ctx.lineWidth = 1.6;
    ctx.fillRect(-r, -r, r * 2, r * 2);
    ctx.strokeRect(-r, -r, r * 2, r * 2);
    ctx.restore();
  }

  function drawStar(ctx, cx, cy, outerR = 7, color = "#d97706") {
    ctx.save();
    ctx.beginPath();
    for (let i = 0; i < 10; i++) {
      const a = -Math.PI * 0.5 + (i * Math.PI) / 5;
      const rad = i % 2 === 0 ? outerR : outerR * 0.45;
      const x = cx + Math.cos(a) * rad;
      const y = cy + Math.sin(a) * rad;
      if (i === 0) ctx.moveTo(x, y);
      else ctx.lineTo(x, y);
    }
    ctx.closePath();
    ctx.fillStyle = color;
    ctx.strokeStyle = "#ffffff";
    ctx.lineWidth = 1.4;
    ctx.fill();
    ctx.stroke();
    ctx.restore();
  }

  /**
   * Draw realistic car footprint in world scale (`LF=3.3m, LB=1.0m, W=2.0m`)
   * with rear-axle reference dot and directional windshield/arrow.
   */
  function drawRealCar(ctx, proj, wx, wy, yawDeg, opts = {}) {
    const lf = (opts.scale || 1.0) * META.lf;
    const lb = (opts.scale || 1.0) * META.lb;
    const hw = (opts.scale || 1.0) * META.width * 0.5;
    const px = proj.x(wx);
    const py = proj.y(wy);
    const rad = (-yawDeg * Math.PI) / 180;

    ctx.save();
    ctx.translate(px, py);
    ctx.rotate(rad);
    if (opts.alpha !== undefined) ctx.globalAlpha = opts.alpha;

    const xRear = -lb * proj.s;
    const xFront = lf * proj.s;
    const yHalf = hw * proj.s;
    const wLen = xFront - xRear;

    roundRectPath(ctx, xRear, -yHalf, wLen, yHalf * 2, Math.max(3, yHalf * 0.3));
    ctx.fillStyle = opts.fill || "rgba(15, 118, 110, 0.17)";
    ctx.fill();
    if (opts.dash) ctx.setLineDash(opts.dash);
    ctx.strokeStyle = opts.stroke || COLORS.fwd;
    ctx.lineWidth = opts.lineWidth || 2.0;
    ctx.stroke();
    ctx.setLineDash([]);

    // Windshield near front half
    const wsX1 = xFront - wLen * 0.34;
    const wsX2 = xFront - wLen * 0.14;
    ctx.fillStyle = opts.stroke || COLORS.fwd;
    ctx.globalAlpha = (opts.alpha !== undefined ? opts.alpha : 1) * 0.25;
    ctx.beginPath();
    ctx.moveTo(wsX1, -yHalf * 0.72);
    ctx.lineTo(wsX2, -yHalf * 0.58);
    ctx.lineTo(wsX2, yHalf * 0.58);
    ctx.lineTo(wsX1, yHalf * 0.72);
    ctx.closePath();
    ctx.fill();

    // Heading arrow from rear axle toward front
    ctx.globalAlpha = opts.alpha !== undefined ? opts.alpha : 1;
    ctx.strokeStyle = opts.stroke || COLORS.fwd;
    ctx.lineWidth = 1.7;
    ctx.beginPath();
    ctx.moveTo(0, 0);
    ctx.lineTo(xFront * 0.78, 0);
    ctx.stroke();

    // Rear axle origin dot
    ctx.beginPath();
    ctx.arc(0, 0, Math.max(2.6, Math.min(4.2, yHalf * 0.28)), 0, Math.PI * 2);
    ctx.fillStyle = opts.stroke || COLORS.fwd;
    ctx.fill();
    ctx.strokeStyle = "#ffffff";
    ctx.lineWidth = 1.1;
    ctx.stroke();

    ctx.restore();
  }

  function drawGarageEnvironment(ctx, proj, ch1, opts = {}) {
    // Bay #1 highlight
    const b1 = ch1.bay1_box;
    ctx.save();
    ctx.fillStyle = "rgba(15, 118, 110, 0.055)";
    ctx.fillRect(
      proj.x(b1[0]),
      proj.y(b1[3]),
      (b1[2] - b1[0]) * proj.s,
      (b1[3] - b1[1]) * proj.s
    );

    // Bay #2 highlight
    const b2 = ch1.bay2_box;
    ctx.fillStyle = "rgba(124, 58, 237, 0.06)";
    ctx.fillRect(
      proj.x(b2[0]),
      proj.y(b2[3]),
      (b2[2] - b2[0]) * proj.s,
      (b2[3] - b2[1]) * proj.s
    );

    // Middle parked-car obstacle island `[9, 0, 21, 9]`
    const mid = ch1.middle_island_box;
    ctx.fillStyle = "rgba(51, 65, 85, 0.13)";
    ctx.fillRect(
      proj.x(mid[0]),
      proj.y(mid[3]),
      (mid[2] - mid[0]) * proj.s,
      (mid[3] - mid[1]) * proj.s
    );

    // Left `[0,0,3,9]` & Right `[27,0,30,9]` solid shoulders
    ctx.fillStyle = "rgba(51, 65, 85, 0.1)";
    ctx.fillRect(proj.x(0), proj.y(9), 3 * proj.s, 9 * proj.s);
    ctx.fillRect(proj.x(27), proj.y(9), 3 * proj.s, 9 * proj.s);

    // Draw two parked neighbor cars inside middle island `[9, 21]` for visual intuition!
    if (!opts.hideNeighborCars) {
      drawRealCar(ctx, proj, 12.5, 4.0, 90, {
        stroke: "#64748b",
        fill: "rgba(100, 116, 139, 0.18)",
        lineWidth: 1.4,
      });
      drawRealCar(ctx, proj, 17.5, 4.0, 90, {
        stroke: "#64748b",
        fill: "rgba(100, 116, 139, 0.18)",
        lineWidth: 1.4,
      });
      if (!opts.compactLabels) {
        ctx.font = `700 11px ${FONT}`;
        ctx.fillStyle = "#475569";
        ctx.textAlign = "center";
        ctx.fillText("中间邻车停放隔墙 [9,21]×[0,9]", proj.x(15.0), proj.y(1.2));
      }
    }

    // Bay floor labels
    if (!opts.hideBayLabels) {
      ctx.font = `700 11px ${FONT}`;
      ctx.textAlign = "center";
      ctx.fillStyle = "#0f766e";
      ctx.fillText("1号库 (起点)", proj.x(6.0), proj.y(1.2));
      ctx.fillStyle = "#6d28d9";
      ctx.fillText("2号库 (目标)", proj.x(24.0), proj.y(1.2));
    }

    // Obstacle wall points
    ctx.fillStyle = COLORS.wallDot;
    const rDot = Math.max(1.6, Math.min(2.6, proj.s * 0.13));
    ch1.garage_walls.forEach((p) => {
      ctx.beginPath();
      ctx.arc(proj.x(p[0]), proj.y(p[1]), rDot, 0, Math.PI * 2);
      ctx.fill();
    });
    ctx.restore();
  }

  function dpHeatColor(valM, maxM, alpha = 0.42) {
    const t = Math.max(0, Math.min(1, valM / Math.max(1, maxM)));
    // Smooth ramp: near goal (0) = bright emerald/teal -> mid = sky/indigo -> far (1) = warm amber/coral
    const r = Math.round(16 + 225 * Math.pow(t, 0.9));
    const g = Math.round(185 - 65 * Math.pow(t, 1.2));
    const b = Math.round(145 + 65 * Math.sin(t * Math.PI) - 105 * t);
    return `rgba(${r}, ${g}, ${b}, ${alpha})`;
  }

  /* =========================================================================
   * HERO CANVAS (Overview)
   * ========================================================================= */
  function drawHero(ctx, region) {
    const ch1 = DATA.chapter1_hybrid_state;
    const bounds = { xmin: -1.2, xmax: 31.2, ymin: -1.8, ymax: 25.2 };
    const proj = makeTransform(bounds, region, 14);

    drawVoxelGrid(ctx, proj, { xmin: 0, xmax: 30, ymin: 0, ymax: 22 }, 2.0, 0.65);
    drawGarageEnvironment(ctx, proj, ch1, { compactLabels: true });

    // 3D search tree arcs
    ch1.hybrid.tree_arcs.forEach((arc) => {
      drawPolyline(ctx, proj, arc.pts, {
        color: COLORS.tree,
        width: 1.5,
        alpha: 0.42,
      });
    });

    // Blind RS crash line (faint red dashed)
    drawPolyline(ctx, proj, ch1.blind_rs_pts, {
      color: COLORS.red,
      width: 1.8,
      dash: [5, 5],
      alpha: 0.55,
    });

    // Winning Hybrid A* path
    drawDirectionRuns(ctx, proj, ch1.hybrid.runs, { width: 3.4 });
    ch1.hybrid.cusps.forEach((c) => drawCuspDiamond(ctx, proj, c, 5.2));
    drawStar(
      ctx,
      proj.x(ch1.hybrid.analytic_pose[0]),
      proj.y(ch1.hybrid.analytic_pose[1]),
      6.5,
      "#d97706"
    );

    drawRealCar(ctx, proj, 6.0, 4.0, 90, {
      stroke: COLORS.fwd,
      fill: "rgba(15, 118, 110, 0.22)",
    });
    drawRealCar(ctx, proj, 24.0, 4.0, 90, {
      stroke: COLORS.rev,
      fill: "rgba(124, 58, 237, 0.20)",
    });

    drawPill(
      ctx,
      `纯 RS 24.46m 撞穿隔墙 ✕`,
      proj.x(15.0),
      proj.y(5.8),
      { color: "#b42318", border: "#f2c1bc", bg: "rgba(255,241,240,0.94)" }
    );
    drawPill(
      ctx,
      `Hybrid A*：前进 29.10m + 解析倒库 8.44m = 37.54m ★`,
      proj.x(15.0),
      proj.y(23.7),
      { color: "#115e59", border: "#b8dfd9", bg: "rgba(242,251,249,0.96)" }
    );
  }

  /* =========================================================================
   * CHAPTER 1: 3D Voxel Continuous-in-Discrete vs 2D Grid vs Blind RS
   * ========================================================================= */
  function drawChapter1(ctx, region, state) {
    const ch1 = DATA.chapter1_hybrid_state;

    if (!state.voxelZoom) {
      const bounds = { xmin: -1.4, xmax: 31.4, ymin: -2.2, ymax: 25.8 };
      const proj = makeTransform(bounds, region, 18);

      drawVoxelGrid(ctx, proj, { xmin: 0, xmax: 30, ymin: 0, ymax: 22 }, 2.0, 0.85);
      drawGarageEnvironment(ctx, proj, ch1);

      const mode = state.planMode || "hybrid";

      if (mode === "hybrid") {
        ch1.hybrid.tree_arcs.forEach((arc) => {
          drawPolyline(ctx, proj, arc.pts, {
            color: COLORS.tree,
            width: 1.7,
            alpha: 0.48,
          });
        });
        drawPolyline(ctx, proj, ch1.grid_2d_pts, {
          color: "#94a3b8",
          width: 1.6,
          dash: [4, 4],
          alpha: 0.45,
        });
        drawDirectionRuns(ctx, proj, ch1.hybrid.runs, { width: 3.8 });
        ch1.hybrid.cusps.forEach((c) => drawCuspDiamond(ctx, proj, c, 6));
        drawStar(
          ctx,
          proj.x(ch1.hybrid.analytic_pose[0]),
          proj.y(ch1.hybrid.analytic_pose[1]),
          7.5,
          "#d97706"
        );
        drawRealCar(ctx, proj, 6.0, 4.0, 90, {
          stroke: COLORS.fwd,
          fill: "rgba(15, 118, 110, 0.22)",
        });
        drawRealCar(ctx, proj, 24.0, 4.0, 90, {
          stroke: COLORS.rev,
          fill: "rgba(124, 58, 237, 0.22)",
        });

        drawPill(
          ctx,
          "★ 第15步触发 RS 解析冲刺 (23.65, 10.95)",
          proj.x(15.2),
          proj.y(19.2),
          { color: "#92400e", border: "#f1d7ac", bg: "rgba(255,250,235,0.95)" }
        );
        drawPill(
          ctx,
          "换向尖点 ◆ (25.68, 11.42, +26.8°)",
          proj.x(23.5),
          proj.y(14.1),
          { color: "#9a3412", border: "#fed7aa", bg: "rgba(255,247,237,0.95)" }
        );
        drawPill(
          ctx,
          "① Hybrid A*：15 节点绕过中岛 + 末端倒车 8.44m 车头朝北 (+90°) 精准入库！",
          proj.x(15.0),
          proj.y(24.1),
          { color: "#115e59", border: "#b8dfd9", bg: "rgba(242,251,249,0.97)" }
        );
      } else if (mode === "grid2d") {
        drawDirectionRuns(ctx, proj, ch1.hybrid.runs, { width: 2.0, alpha: 0.22 });
        drawPolyline(ctx, proj, ch1.grid_2d_pts, {
          color: COLORS.amber,
          width: 3.6,
        });
        ch1.grid_2d_pts.forEach((pt) => {
          ctx.beginPath();
          ctx.arc(proj.x(pt[0]), proj.y(pt[1]), 3.8, 0, Math.PI * 2);
          ctx.fillStyle = "#ffffff";
          ctx.fill();
          ctx.strokeStyle = COLORS.amber;
          ctx.lineWidth = 2;
          ctx.stroke();
        });
        drawRealCar(ctx, proj, 6.0, 4.0, 90, {
          stroke: COLORS.fwd,
          fill: "rgba(15, 118, 110, 0.2)",
        });
        // Show 2D grid arriving UPSIDE DOWN (-90 deg nose-in!)
        drawRealCar(ctx, proj, 24.0, 4.0, -90, {
          stroke: COLORS.red,
          fill: "rgba(220, 38, 38, 0.16)",
          dash: [5, 3],
        });
        drawPill(
          ctx,
          "45°/90° 硬折角：违反最小转弯半径 R=4.39m!",
          proj.x(10.5),
          proj.y(14.0),
          { color: "#92400e", border: "#f1d7ac", bg: "rgba(255,250,235,0.96)" }
        );
        drawPill(
          ctx,
          "车头朝南 -90° 扎入 ✕ (要求 +90° 朝北!)",
          proj.x(22.5),
          proj.y(14.0),
          { color: "#b42318", border: "#f2c1bc", bg: "rgba(255,241,240,0.96)" }
        );
        drawPill(
          ctx,
          "② 传统 2D 栅格 A*：格点中心硬折线无法拐弯，且完全丢失终端航向维度！",
          proj.x(15.0),
          proj.y(24.1),
          { color: "#92400e", border: "#f1d7ac", bg: "rgba(255,247,232,0.97)" }
        );
      } else {
        drawDirectionRuns(ctx, proj, ch1.hybrid.runs, { width: 2.0, alpha: 0.22 });
        drawPolyline(ctx, proj, ch1.blind_rs_pts, {
          color: COLORS.red,
          width: 3.6,
          dash: [8, 5],
        });
        drawRealCar(ctx, proj, 6.0, 4.0, 90, {
          stroke: COLORS.fwd,
          fill: "rgba(15, 118, 110, 0.2)",
        });
        drawRealCar(ctx, proj, 15.0, 3.6, 8, {
          stroke: COLORS.red,
          fill: "rgba(220, 38, 38, 0.22)",
        });
        drawRealCar(ctx, proj, 24.0, 4.0, 90, {
          stroke: COLORS.rev,
          fill: "rgba(124, 58, 237, 0.18)",
        });
        drawPill(
          ctx,
          "横向切穿 [9, 21] 隔墙与邻车 ✕ 当场撞毁!",
          proj.x(15.0),
          proj.y(7.4),
          { color: "#b42318", border: "#f2c1bc", bg: "rgba(255,241,240,0.97)" }
        );
        drawPill(
          ctx,
          "③ 纯解析 Reeds-Shepp (24.46m)：虽满足运动学与朝向，却完全看不见障碍墙！",
          proj.x(15.0),
          proj.y(24.1),
          { color: "#b42318", border: "#f2c1bc", bg: "rgba(255,241,240,0.97)" }
        );
      }
      return;
    }

    // Voxel Zoom Inspector Mode (`state.voxelZoom === true`)
    const splitX = Math.round(region.w * 0.50);
    const leftReg = { x: region.x, y: region.y, w: splitX, h: region.h };
    const bounds = { xmin: 4.3, xmax: 9.7, ymin: 8.4, ymax: 13.9 };
    const proj = makeTransform(bounds, leftReg, 16);

    beginLeftViewport(ctx, leftReg);
    drawVoxelGrid(ctx, proj, { xmin: 4.0, xmax: 10.0, ymin: 8.0, ymax: 14.0 }, 2.0, 1.0);

    // Highlight active voxel `[6.0, 8.0] x [10.0, 12.0]` (`ix=3, iy=5, iyaw=5`)
    const vx = proj.x(6.0);
    const vy = proj.y(12.0);
    const vw = 2.0 * proj.s;
    const vh = 2.0 * proj.s;
    ctx.save();
    ctx.fillStyle = "rgba(15, 118, 110, 0.09)";
    ctx.fillRect(vx, vy, vw, vh);
    ctx.strokeStyle = COLORS.fwd;
    ctx.lineWidth = 2.4;
    ctx.setLineDash([7, 4]);
    ctx.strokeRect(vx, vy, vw, vh);
    ctx.restore();

    // Show ordinary 2D grid center `(7.0, 11.0)` with crossed gray dot
    const gcx = proj.x(7.0);
    const gcy = proj.y(11.0);
    ctx.save();
    ctx.strokeStyle = "#94a3b8";
    ctx.lineWidth = 1.8;
    ctx.beginPath();
    ctx.arc(gcx, gcy, 5, 0, Math.PI * 2);
    ctx.stroke();
    ctx.beginPath();
    ctx.moveTo(gcx - 6, gcy - 6);
    ctx.lineTo(gcx + 6, gcy + 6);
    ctx.stroke();
    ctx.restore();
    drawPill(ctx, "格心 (7,11) 不吸附", proj.x(8.35), proj.y(10.95), {
      color: "#64748b",
      border: "#cbd5e1",
    });

    // Loser pose `(6.48, 10.62, 71.2°, g=11.85)` — pruned!
    const vd = ch1.voxel_demo;
    drawPolyline(
      ctx,
      proj,
      [
        [5.75, 8.85],
        [6.12, 9.72],
        [6.48, 10.62],
      ],
      { color: COLORS.red, width: 2.2, dash: [5, 4], alpha: 0.75 }
    );
    drawRealCar(ctx, proj, vd.loser_pose[0], vd.loser_pose[1], vd.loser_pose[2], {
      scale: 0.34,
      stroke: COLORS.red,
      fill: "rgba(220, 38, 38, 0.14)",
      dash: [4, 3],
    });
    drawPill(
      ctx,
      `后到淘汰 (6.48, 10.62, 71.2°) · g=11.85 ✕`,
      proj.x(7.0),
      proj.y(9.12),
      { color: "#b42318", border: "#f2c1bc", bg: "rgba(255,241,240,0.96)" }
    );

    // Winner pose `(7.12, 11.38, 76.4°, g=9.42)` — kept & continues smoothly!
    drawPolyline(
      ctx,
      proj,
      [
        [6.35, 9.1],
        [6.76, 10.24],
        [7.12, 11.38],
      ],
      { color: COLORS.fwd, width: 3.2 }
    );
    drawPolyline(
      ctx,
      proj,
      [
        [7.12, 11.38],
        [7.52, 12.55],
        [8.08, 13.52],
      ],
      { color: "#0284c7", width: 2.6, dash: [6, 4] }
    );
    drawRealCar(ctx, proj, vd.winner_pose[0], vd.winner_pose[1], vd.winner_pose[2], {
      scale: 0.34,
      stroke: COLORS.fwd,
      fill: "rgba(15, 118, 110, 0.24)",
    });
    drawPill(
      ctx,
      `优胜保留 ★ (7.12, 11.38, 76.4°) · g=9.42`,
      proj.x(7.0),
      proj.y(12.42),
      { color: "#115e59", border: "#83c9a7", bg: "rgba(234,248,241,0.97)" }
    );

    drawPill(
      ctx,
      "三维体素抽屉：(ix=3, iy=5, iyaw=5 ∈ [67.5°, 82.5°])",
      proj.x(7.0),
      proj.y(13.48),
      { color: "#14213d", border: "#cbd6e4" }
    );
    ctx.restore();

    // Right Inspector Card
    const cardX = splitX + 8;
    const cardY = region.y + 16;
    const cardW = region.w - splitX - 20;
    const cardH = region.h - 32;
    beginClippedCard(ctx, cardX, cardY, cardW, cardH, "#fbfdff", "#dde5ef");

    let cy = cardY + 26;
    const lx = cardX + 16;
    ctx.fillStyle = COLORS.fwd;
    ctx.font = `750 12px ${FONT}`;
    ctx.fillText("HYBRID A* 核心数据结构解剖", lx, cy);

    cy += 24;
    ctx.fillStyle = COLORS.ink;
    ctx.font = `800 16px ${FONT}`;
    ctx.fillText("离散三维抽屉 + 连续浮点车姿", lx, cy);

    cy += 26;
    const rows = [
      ["空间分辨率", "XY_GRID = 2.0 m × 2.0 m"],
      ["航向桶宽度", "YAW_GRID = 15.0° (共 24 桶)"],
      ["抽屉线性键", "(iyaw)·Xw·Yw + (iy)·Xw + ix"],
      ["优胜代表元", "(7.12m, 11.38m, 76.4°) g=9.42"],
      ["同桶剪枝元", "(6.48m, 10.62m, 71.2°) g=11.85"],
    ];
    rows.forEach(([k, v], i) => {
      const boxY = cy + i * 44;
      roundRectPath(ctx, lx, boxY, cardW - 32, 37, 8);
      ctx.fillStyle = i === 3 ? "#eaf8f1" : i === 4 ? "#fff1f0" : "#f4f7fb";
      ctx.fill();
      ctx.fillStyle = COLORS.ink3;
      ctx.font = `650 11px ${FONT}`;
      ctx.fillText(k, lx + 10, boxY + 14);
      ctx.fillStyle = i === 3 ? "#047857" : i === 4 ? "#b42318" : COLORS.ink;
      ctx.font = `700 11.5px ${MONO}`;
      ctx.fillText(v, lx + 10, boxY + 29);
    });

    cy += rows.length * 44 + 18;
    roundRectPath(ctx, lx, cy, cardW - 32, 118, 10);
    ctx.fillStyle = "#eff6ff";
    ctx.fill();
    ctx.strokeStyle = "#bfdbfe";
    ctx.stroke();
    ctx.fillStyle = "#1e3a8a";
    ctx.font = `750 12px ${FONT}`;
    ctx.fillText("为什么既不断成折线，又不状态爆炸？", lx + 12, cy + 22);
    ctx.fillStyle = COLORS.ink2;
    ctx.font = `500 12px ${FONT}`;
    const bullets = [
      "1. 子圆弧严格从 (7.12, 11.38, 76.4°)",
      "   连续积分出发，绝不拉回 (7.0, 11.0)；",
      "2. 每个 2m×2m×15° 桶至多留 1 个最优车姿，",
      "   把无限实数空间锁进有限哈希表！",
    ];
    bullets.forEach((line, k) => {
      ctx.fillText(line, lx + 12, cy + 44 + k * 18);
    });

    ctx.restore();
  }

  /* =========================================================================
   * CHAPTER 2: 42 Motion Primitives + Two-Stage Collision Check
   * ========================================================================= */
  function drawChapter2(ctx, region, state) {
    const ch1 = DATA.chapter1_hybrid_state;
    const ch2 = DATA.chapter2_primitives;
    const splitX = Math.round(region.w * 0.50);
    const leftReg = { x: region.x, y: region.y, w: splitX, h: region.h };

    beginLeftViewport(ctx, leftReg);
    if (state.subMode === "fan42") {
      const bounds = { xmin: 1.5, xmax: 14.0, ymin: 5.5, ymax: 17.8 };
      const proj = makeTransform(bounds, leftReg, 16);

      drawVoxelGrid(ctx, proj, { xmin: 2.0, xmax: 14.0, ymin: 6.0, ymax: 18.0 }, 2.0, 0.9);
      drawGarageEnvironment(ctx, proj, ch1, { hideBayLabels: true, hideNeighborCars: true });

      // Draw all 42 primitives color-coded by two-stage collision status
      ch2.primitives.forEach((p) => {
        const col =
          p.status === "collision"
            ? COLORS.red
            : p.status === "rescued_by_rect"
            ? COLORS.amber
            : COLORS.green;
        drawPolyline(ctx, proj, p.pts, {
          color: col,
          width: p.status === "collision" ? 1.8 : 2.2,
          dash: p.forward ? null : [5, 4],
          alpha: p.status === "collision" ? 0.72 : 0.88,
        });
      });

      drawRealCar(ctx, proj, ch2.anchor_pose[0], ch2.anchor_pose[1], ch2.anchor_pose[2], {
        scale: 0.65,
        stroke: COLORS.ink,
        fill: "rgba(20, 33, 61, 0.16)",
      });

      drawPill(
        ctx,
        "锚点 (6.6, 10.6, +38°) · 42 条 3.0m 圆弧簇",
        proj.x(7.8),
        proj.y(16.8),
        { color: COLORS.ink, border: "#cbd6e4" }
      );
      drawPill(
        ctx,
        "隔墙角 (9.0, 9.0) 碰撞区",
        proj.x(11.3),
        proj.y(7.4),
        { color: "#b42318", border: "#f2c1bc", bg: "rgba(255,241,240,0.95)" }
      );
    } else {
      // Interactive Two-Stage Collision Check (`bubble_pass`, `rect_rescue`, `rect_hit`)
      const cp = ch2.collision_poses[state.poseIdx] || ch2.collision_poses[1];
      const bounds = { xmin: 2.2, xmax: 14.5, ymin: 5.5, ymax: 19.2 };
      const proj = makeTransform(bounds, leftReg, 16);

      drawVoxelGrid(ctx, proj, { xmin: 2.0, xmax: 14.0, ymin: 6.0, ymax: 18.0 }, 2.0, 0.85);
      drawGarageEnvironment(ctx, proj, ch1, { hideBayLabels: true, hideNeighborCars: true });

      const bcx = proj.x(cp.bubble_center[0]);
      const bcy = proj.y(cp.bubble_center[1]);
      const brPx = cp.bubble_r * proj.s;

      // Stage-1 Bubble Circle (`BUBBLE_R = 2.372m`)
      ctx.save();
      ctx.beginPath();
      ctx.arc(bcx, bcy, brPx, 0, Math.PI * 2);
      const bubbleTriggered = cp.nearby_obs_count > 0;
      ctx.fillStyle = !bubbleTriggered
        ? "rgba(5, 150, 105, 0.10)"
        : cp.rect_safe
        ? "rgba(217, 119, 6, 0.12)"
        : "rgba(220, 38, 38, 0.14)";
      ctx.fill();
      ctx.setLineDash([6, 4]);
      ctx.strokeStyle = !bubbleTriggered
        ? COLORS.green
        : cp.rect_safe
        ? COLORS.amber
        : COLORS.red;
      ctx.lineWidth = 2.2;
      ctx.stroke();
      ctx.restore();

      // Highlight obstacle points caught inside Stage-1 Bubble
      cp.nearby_obs.forEach((op) => {
        ctx.beginPath();
        ctx.arc(proj.x(op[0]), proj.y(op[1]), 5.2, 0, Math.PI * 2);
        ctx.fillStyle = cp.rect_safe ? COLORS.amber : COLORS.red;
        ctx.fill();
        ctx.strokeStyle = "#ffffff";
        ctx.lineWidth = 1.4;
        ctx.stroke();
      });

      // Exact full-scale car rectangle (`LF=3.3, LB=1.0, W=2.0`)
      drawRealCar(ctx, proj, cp.pose[0], cp.pose[1], cp.pose[2], {
        scale: 1.0,
        stroke: cp.rect_safe ? COLORS.green : COLORS.red,
        fill: cp.rect_safe ? "rgba(5, 150, 105, 0.20)" : "rgba(220, 38, 38, 0.24)",
        lineWidth: 2.5,
      });

      // Bubble center dot (`+1.15m` ahead of rear axle)
      ctx.beginPath();
      ctx.arc(bcx, bcy, 3.8, 0, Math.PI * 2);
      ctx.fillStyle = "#1d4ed8";
      ctx.fill();

      const statusText = !bubbleTriggered
        ? "Stage 1 气泡内 0 障碍 → O(1) 秒放行 ✓"
        : cp.rect_safe
        ? `Stage 1 圈入 ${cp.nearby_obs_count} 点 → Stage 2 矩形框外安全挽救 ✓`
        : `Stage 1 圈入 ${cp.nearby_obs_count} 点 → Stage 2 矩形框内实锤碰撞 ✕`;
      drawPill(ctx, statusText, proj.x(8.35), proj.y(18.25), {
        color: cp.rect_safe ? "#047857" : "#b42318",
        border: cp.rect_safe ? "#83c9a7" : "#f2c1bc",
        bg: cp.rect_safe ? "rgba(234,248,241,0.97)" : "rgba(255,241,240,0.97)",
      });
    }
    ctx.restore();

    // Right Inspector Panel
    const cardX = splitX + 8;
    const cardY = region.y + 16;
    const cardW = region.w - splitX - 20;
    const cardH = region.h - 32;
    beginClippedCard(ctx, cardX, cardY, cardW, cardH, "#fbfdff", "#dde5ef");

    const lx = cardX + 15;
    let cy = cardY + 25;
    ctx.fillStyle = COLORS.fwd;
    ctx.font = `750 11.5px ${FONT}`;
    ctx.fillText("42 运动基元 & CAR.PY 两级碰撞流水线", lx, cy);

    cy += 22;
    ctx.fillStyle = COLORS.ink;
    ctx.font = `800 15px ${FONT}`;
    ctx.fillText("定长 3.0m 跨格弧 + 气泡粗筛/矩形精筛", lx, cy);

    // 3 tally bars for the 42 primitives
    cy += 16;
    const barItems = [
      ["气泡圆 0 点秒过 (21条)", ch2.counts.bubble_clear, "#059669", "#eaf8f1"],
      ["气泡报警·矩形挽救 (10条)", ch2.counts.rescued_by_rect, "#d97706", "#fff7e8"],
      ["局部矩形框撞墙淘汰 (11条)", ch2.counts.collision, "#dc2626", "#fff1f0"],
    ];
    barItems.forEach(([label, count, col, bg], idx) => {
      const by = cy + idx * 42;
      roundRectPath(ctx, lx, by, cardW - 30, 35, 8);
      ctx.fillStyle = bg;
      ctx.fill();
      ctx.fillStyle = col;
      ctx.font = `750 11.5px ${FONT}`;
      ctx.fillText(label, lx + 10, by + 15);
      const trackX = lx + 10;
      const trackW = cardW - 50;
      roundRectPath(ctx, trackX, by + 23, trackW, 6, 3);
      ctx.fillStyle = "rgba(148,163,184,0.22)";
      ctx.fill();
      roundRectPath(ctx, trackX, by + 23, (trackW * count) / 42, 6, 3);
      ctx.fillStyle = col;
      ctx.fill();
    });

    cy += 140;
    const cp = ch2.collision_poses[state.poseIdx] || ch2.collision_poses[1];
    roundRectPath(ctx, lx, cy, cardW - 30, 148, 10);
    ctx.fillStyle = "#f4f7fb";
    ctx.fill();
    ctx.strokeStyle = "#dde5ef";
    ctx.stroke();

    ctx.fillStyle = COLORS.ink;
    ctx.font = `750 12px ${FONT}`;
    ctx.fillText(`当前检验车姿：(${cp.pose[0]}, ${cp.pose[1]}, +${cp.pose[2]}°)`, lx + 11, cy + 21);

    const specLines = [
      `• 整车包络：LF=3.3m, LB=1.0m, W=2.0m`,
      `• Stage 1 气泡圆心：(${f2(cp.bubble_center[0])}, ${f2(cp.bubble_center[1])}) R=2.372m`,
      `• KDTree 圈内障碍点：${cp.nearby_obs_count} 个 ${
        cp.nearby_obs_count === 0 ? "(跳过矩阵旋转!)" : "(进入 Stage 2)"
      }`,
      `• Stage 2 局部框 [-1.0, 3.3]×[-1.0, 1.0]：`,
      `  判定结果 → ${cp.rect_safe ? "安全无碰撞 PASS ✓" : "命中车身 COLLISION ✕"}`,
    ];
    ctx.font = `600 11.5px ${FONT}`;
    specLines.forEach((s, k) => {
      ctx.fillStyle =
        k === 4 ? (cp.rect_safe ? "#047857" : "#b42318") : COLORS.ink2;
      ctx.fillText(s, lx + 11, cy + 44 + k * 21);
    });

    cy += 162;
    ctx.fillStyle = COLORS.ink3;
    ctx.font = `600 11px ${FONT}`;
    ctx.fillText("跨格铁律：arc_l = 1.5×2 = 3.0m > 2√2 (2.83m)", lx, cy + 12);
    ctx.fillText("任何朝向走一步必离开原 2m 网格，杜绝自锁！", lx, cy + 30);

    ctx.restore();
  }

  /* =========================================================================
   * CHAPTER 3: 2D Backward Dijkstra Heuristic (`h_dp`) vs Naive Euclidean
   * ========================================================================= */
  function drawChapter3(ctx, region, state) {
    const ch3 = DATA.chapter3_dp_heuristic;
    const splitX = Math.round(region.w * 0.50);
    const leftReg = { x: region.x, y: region.y, w: splitX, h: region.h };
    const bounds = { xmin: -3.0, xmax: 63.0, ymin: -4.5, ymax: 66.5 };
    const proj = makeTransform(bounds, leftReg, 12);

    beginLeftViewport(ctx, leftReg);

    // Optional 2D DP Heatmap (`30x30` 2m cells)
    if (state.showHeatmap) {
      const cellPx = 2.0 * proj.s;
      ch3.dp_cells.forEach(([wx, wy, valM]) => {
        ctx.fillStyle = dpHeatColor(valM, ch3.max_dp_m, 0.42);
        ctx.fillRect(
          proj.x(wx - 1.0),
          proj.y(wy + 1.0),
          cellPx + 0.5,
          cellPx + 0.5
        );
      });
    } else {
      drawVoxelGrid(ctx, proj, { xmin: 0, xmax: 60, ymin: 0, ymax: 60 }, 4.0, 0.8);
    }

    // S-baffle walls (`60x60`)
    ctx.save();
    ctx.fillStyle = COLORS.wallDot;
    ch3.walls.forEach((p) => {
      ctx.beginPath();
      ctx.arc(proj.x(p[0]), proj.y(p[1]), 2.2, 0, Math.PI * 2);
      ctx.fill();
    });
    ctx.restore();

    const isDp = state.heurMode !== "euclid";
    const run = isDp ? ch3.dp_run : ch3.euclid_run;

    // Expanded 3D node cloud
    ctx.save();
    ctx.fillStyle = isDp ? "#0284c7" : "rgba(234, 88, 12, 0.48)";
    const dotR = isDp ? 3.5 : 2.3;
    run.expanded_pts.forEach((pt) => {
      ctx.beginPath();
      ctx.arc(proj.x(pt[0]), proj.y(pt[1]), dotR, 0, Math.PI * 2);
      ctx.fill();
    });
    ctx.restore();

    // Final trajectory
    drawDirectionRuns(ctx, proj, run.runs, { width: 3.3 });
    run.cusps.forEach((c) => drawCuspDiamond(ctx, proj, c, 5.2));

    drawRealCar(ctx, proj, 10.0, 10.0, 90.0, {
      scale: 0.9,
      stroke: COLORS.fwd,
      fill: "rgba(15, 118, 110, 0.24)",
    });
    drawRealCar(ctx, proj, 50.0, 50.0, -90.0, {
      scale: 0.9,
      stroke: COLORS.rev,
      fill: "rgba(124, 58, 237, 0.24)",
    });

    drawPill(ctx, "起点 (10,10,+90°)", proj.x(10.0), proj.y(3.0), {
      color: "#115e59",
      border: "#b8dfd9",
    });
    drawPill(ctx, "终点 (50,50,-90°)", proj.x(50.0), proj.y(57.2), {
      color: "#6d28d9",
      border: "#ddd6fe",
    });

    const topBanner = isDp
      ? `2D Dijkstra (h_dp)：顺流仅展开 ${ch3.dp_run.expanded_count} 节点 ★`
      : `欧氏启发式：困在 x=20 墙后撞墙 ${ch3.euclid_run.expanded_count} 节点！`;
    drawPill(ctx, topBanner, proj.x(30.0), proj.y(63.8), {
      color: isDp ? "#115e59" : "#9a3412",
      border: isDp ? "#83c9a7" : "#fdba74",
      bg: isDp ? "rgba(234,248,241,0.97)" : "rgba(255,247,237,0.97)",
    });
    ctx.restore();

    // Right Comparison Card
    const cardX = splitX + 8;
    const cardY = region.y + 16;
    const cardW = region.w - splitX - 20;
    const cardH = region.h - 32;
    beginClippedCard(ctx, cardX, cardY, cardW, cardH, "#fbfdff", "#dde5ef");

    const lx = cardX + 15;
    let cy = cardY + 25;
    ctx.fillStyle = COLORS.fwd;
    ctx.font = `750 11.5px ${FONT}`;
    ctx.fillText("60×60M 双挡板仓库 · 启发式同场实测", lx, cy);

    cy += 23;
    ctx.fillStyle = COLORS.ink;
    ctx.font = `800 14.5px ${FONT}`;
    ctx.fillText("32 节点 vs 3,736 节点 (快 116.8 倍!)", lx, cy);

    // Bar comparison
    cy += 20;
    const bars = [
      [
        `① 2D Dijkstra 势场 h_dp`,
        `${ch3.dp_run.expanded_count} 节点 · 路径 ${f2(ch3.dp_run.total_len)}m`,
        0.06,
        "#0f766e",
        "#eaf8f1",
      ],
      [
        `② 朴素欧氏距离 hypot`,
        `${ch3.euclid_run.expanded_count} 节点 · 死胡同打转!`,
        1.0,
        "#ea580c",
        "#fff3ed",
      ],
    ];
    bars.forEach(([title, sub, ratio, col, bg], i) => {
      const by = cy + i * 68;
      roundRectPath(ctx, lx, by, cardW - 30, 58, 10);
      ctx.fillStyle = bg;
      ctx.fill();
      ctx.fillStyle = col;
      ctx.font = `750 12px ${FONT}`;
      ctx.fillText(title, lx + 11, by + 18);
      ctx.fillStyle = COLORS.ink2;
      ctx.font = `700 11.5px ${MONO}`;
      ctx.fillText(sub, lx + 11, by + 35);
      const tw = cardW - 52;
      roundRectPath(ctx, lx + 11, by + 44, tw, 7, 3.5);
      ctx.fillStyle = "rgba(148,163,184,0.25)";
      ctx.fill();
      roundRectPath(ctx, lx + 11, by + 44, Math.max(8, tw * ratio), 7, 3.5);
      ctx.fillStyle = col;
      ctx.fill();
    });

    // Heatmap color ramp legend
    cy += 154;
    ctx.fillStyle = COLORS.ink;
    ctx.font = `750 12px ${FONT}`;
    ctx.fillText("h_dp 二维绕障距离场色标 (单位: 米)", lx, cy);
    const gradW = cardW - 30;
    const gradY = cy + 10;
    for (let i = 0; i < 40; i++) {
      const t = i / 39;
      ctx.fillStyle = dpHeatColor(t * ch3.max_dp_m, ch3.max_dp_m, 0.72);
      ctx.fillRect(lx + (gradW * i) / 40, gradY, gradW / 40 + 1, 12);
    }
    ctx.fillStyle = COLORS.ink3;
    ctx.font = `650 11px ${MONO}`;
    ctx.fillText("0m (终点)", lx, gradY + 26);
    ctx.textAlign = "right";
    ctx.fillText(`${f1(ch3.max_dp_m)}m (最远绕障)`, lx + gradW, gradY + 26);
    ctx.textAlign = "left";

    // Code rule card
    cy = gradY + 44;
    roundRectPath(ctx, lx, cy, cardW - 30, 124, 10);
    ctx.fillStyle = "#f4f7fb";
    ctx.fill();
    ctx.strokeStyle = "#dde5ef";
    ctx.stroke();
    ctx.fillStyle = COLORS.ink;
    ctx.font = `750 11.5px ${FONT}`;
    ctx.fillText("源码 dynamic_programming_heuristic.py", lx + 11, cy + 21);
    ctx.fillStyle = COLORS.ink2;
    ctx.font = `500 11px ${FONT}`;
    const notes = [
      "• 先按 BUBBLE_R=2.37m 膨胀二维障碍图；",
      "• 终点反向跑 1 次八邻域 Dijkstra (<1ms)；",
      "• 三维评分：f = g + H_COST(5)·h_dp[ind]；",
      "• 若落入膨胀禁区 (not in h_dp)：罚 +10⁹！",
    ];
    notes.forEach((line, k) => {
      ctx.fillText(line, lx + 11, cy + 43 + k * 19);
    });

    ctx.restore();
  }

  /* =========================================================================
   * CHAPTER 4: Direct Canvas Hit-Testing on 4 Child Candidates (`f = g + H*h_dp`)
   * ========================================================================= */
  function drawChapter4(ctx, region, state) {
    const ch1 = DATA.chapter1_hybrid_state;
    const ch4 = DATA.chapter4_queue_hit_test;
    const splitX = Math.round(region.w * 0.50);
    const leftReg = { x: region.x, y: region.y, w: splitX, h: region.h };
    const bounds = { xmin: 3.3, xmax: 14.4, ymin: 8.2, ymax: 18.7 };
    const proj = makeTransform(bounds, leftReg, 14);

    ch4HitTargets = [];
    beginLeftViewport(ctx, leftReg);

    // Draw subtle 2m DP cells with numeric `h_dp` grid values!
    const cellPx = 2.0 * proj.s;
    ch4.dp_cells.forEach(([wx, wy, valM]) => {
      if (wx < 4 || wx > 14 || wy < 10 || wy > 18) return;
      ctx.fillStyle = dpHeatColor(valM, 36.0, 0.16);
      ctx.fillRect(proj.x(wx - 1.0), proj.y(wy + 1.0), cellPx, cellPx);
      ctx.fillStyle = "rgba(100,116,139,0.58)";
      ctx.font = `600 10px ${MONO}`;
      ctx.textAlign = "right";
      ctx.fillText(`h=${f1(valM * 0.5)}`, proj.x(wx + 0.88), proj.y(wy - 0.72));
    });
    ctx.textAlign = "left";

    drawVoxelGrid(ctx, proj, { xmin: 4.0, xmax: 14.0, ymin: 8.0, ymax: 18.0 }, 2.0, 0.9);
    drawGarageEnvironment(ctx, proj, ch1, { hideBayLabels: true, hideNeighborCars: true });

    // Parent car at `(8.0, 14.2, +32.0°)`
    drawRealCar(ctx, proj, ch4.parent_pose[0], ch4.parent_pose[1], ch4.parent_pose[2], {
      scale: 0.42,
      stroke: COLORS.ink,
      fill: "rgba(20, 33, 61, 0.20)",
    });
    drawPill(
      ctx,
      "父节点 (8.0, 14.2, +32°) · g=10.2",
      proj.x(6.25),
      proj.y(15.45),
      { color: COLORS.ink, border: "#cbd6e4" }
    );

    const palette = {
      Cand_A: "#0f766e",
      Cand_B: "#2563eb",
      Cand_C: "#7c3aed",
      Cand_D: "#d97706",
    };

    const pillOffsets = {
      Cand_A: [36, -15],
      Cand_B: [-6, -22],
      Cand_C: [-6, 22],
      Cand_D: [34, 21],
    };

    const revealed = state.pickedId !== null;

    ch4.candidates.forEach((cand) => {
      const isPicked = state.pickedId === cand.id;
      const isBest = cand.id === ch4.best_id;
      let col = palette[cand.id] || COLORS.blue;
      if (revealed) {
        if (isBest) col = COLORS.green;
        else if (isPicked && !isBest) col = COLORS.red;
      }

      drawPolyline(ctx, proj, cand.pts, {
        color: col,
        width: isPicked || (revealed && isBest) ? 4.0 : 2.8,
        dash: cand.forward ? null : [6, 4],
      });

      drawRealCar(
        ctx,
        proj,
        cand.end_pose[0],
        cand.end_pose[1],
        cand.end_pose[2],
        {
          scale: 0.34,
          stroke: col,
          fill: revealed && isBest ? "rgba(5,150,105,0.24)" : "rgba(255,255,255,0.7)",
        }
      );

      const ex = proj.x(cand.end_pose[0]);
      const ey = proj.y(cand.end_pose[1]);
      const [ox, oy] = pillOffsets[cand.id] || [0, -18];
      const shortTag = cand.id.replace("Cand_", "候选 ");
      const pillTxt = revealed
        ? `${shortTag} · f=${f2(cand.f_total)}${isBest ? " ★" : ""}`
        : `${shortTag} (${cand.forward ? "D" : "R"} ${f1(cand.steer_deg)}°)`;

      const box = drawPill(ctx, pillTxt, ex + ox, ey + oy, {
        color: revealed && isBest ? "#047857" : isPicked ? "#b42318" : col,
        border: col,
        bg:
          revealed && isBest
            ? "rgba(234,248,241,0.97)"
            : isPicked
            ? "rgba(255,241,240,0.97)"
            : "rgba(255,255,255,0.95)",
      });

      const screenPts = cand.pts.map((p) => [proj.x(p[0]), proj.y(p[1])]);
      ch4HitTargets.push({ id: cand.id, screenPts, endPt: [ex, ey], pillBox: box });
    });

    drawPill(
      ctx,
      "直接点击画布候选圆弧预测最小 f！",
      proj.x(8.85),
      proj.y(18.0),
      { color: "#115e59", border: "#b8dfd9", bg: "rgba(242,251,249,0.95)" }
    );
    ctx.restore();

    // Right Cost Ledger Card
    const cardX = splitX + 8;
    const cardY = region.y + 16;
    const cardW = region.w - splitX - 20;
    const cardH = region.h - 32;
    beginClippedCard(ctx, cardX, cardY, cardW, cardH, "#fbfdff", "#dde5ef");

    const lx = cardX + 15;
    let cy = cardY + 25;
    ctx.fillStyle = COLORS.fwd;
    ctx.font = `750 11.5px ${FONT}`;
    ctx.fillText("优先队列综合代价账本 · CALC_COST", lx, cy);

    cy += 22;
    ctx.fillStyle = COLORS.ink;
    ctx.font = `800 15px ${FONT}`;
    ctx.fillText("f(n) = g(n) + H_COST(5) · h_dp(ix, iy)", lx, cy);

    if (!revealed) {
      cy += 22;
      roundRectPath(ctx, lx, cy, cardW - 30, 145, 10);
      ctx.fillStyle = "#f4f7fb";
      ctx.fill();
      ctx.fillStyle = COLORS.ink;
      ctx.font = `750 12px ${FONT}`;
      ctx.fillText("单步增量 Δg 的四项工程物理构成：", lx + 12, cy + 22);
      ctx.fillStyle = COLORS.ink2;
      ctx.font = `600 11.5px ${FONT}`;
      const rules = [
        "1. 基础行驶弧长：arc_l = +3.00 m",
        "2. 换挡重罚：方向反转时 +SB_COST (100.0!)",
        "3. 打舵幅值：+STEER_COST(1.0) · |steer|",
        "4. 猛打方向盘：+STEER_CHANGE(5.0) · |Δsteer|",
      ];
      rules.forEach((r, k) => ctx.fillText(r, lx + 12, cy + 46 + k * 22));

      cy += 164;
      roundRectPath(ctx, lx, cy, cardW - 30, 96, 10);
      ctx.fillStyle = "#fffbeb";
      ctx.fill();
      ctx.strokeStyle = "#fde68a";
      ctx.stroke();
      ctx.fillStyle = "#92400e";
      ctx.font = `700 12px ${FONT}`;
      ctx.fillText("思考悬念：", lx + 12, cy + 24);
      ctx.font = `500 11.5px ${FONT}`;
      ctx.fillText("• 候选 C 突然挂倒挡会被罚多少分？", lx + 12, cy + 46);
      ctx.fillText("• 候选 D 虽然离目标格更近 (h_dp=10.8)，", lx + 12, cy + 66);
      ctx.fillText("  猛向右打死方向盘能让它击败平顺的候选 A 吗？", lx + 12, cy + 84);
    } else {
      cy += 16;
      const sorted = [...ch4.candidates].sort((a, b) => a.f_total - b.f_total);
      sorted.forEach((c, idx) => {
        const by = cy + idx * 62;
        const isBest = c.id === ch4.best_id;
        const isSel = c.id === state.pickedId;
        roundRectPath(ctx, lx, by, cardW - 30, 55, 9);
        ctx.fillStyle = isBest ? "#eaf8f1" : isSel ? "#fff1f0" : "#f4f7fb";
        ctx.fill();
        ctx.strokeStyle = isBest ? "#83c9a7" : isSel ? "#f2c1bc" : "#e2e8f0";
        ctx.stroke();

        ctx.fillStyle = isBest ? "#047857" : COLORS.ink;
        ctx.font = `750 12px ${FONT}`;
        ctx.fillText(
          `#${idx + 1} ${c.label}${isBest ? " ★ 弹出!" : ""}`,
          lx + 10,
          by + 17
        );
        ctx.fillStyle = COLORS.ink2;
        ctx.font = `650 11px ${MONO}`;
        ctx.fillText(
          `g=${f2(c.g_total)} (SB:${f1(c.sb_pen)} 舵:${f2(c.steer_pen + c.steer_chg_pen)})`,
          lx + 10,
          by + 34
        );
        ctx.fillStyle = isBest ? "#047857" : COLORS.ink;
        ctx.fillText(
          `+ 5×${f2(c.h_dp_grid)}(${f2(c.h_weighted)}) ⇒ f = ${f2(c.f_total)}`,
          lx + 10,
          by + 48
        );
      });

      cy += 258;
      ctx.fillStyle = COLORS.ink2;
      ctx.font = `600 11px ${FONT}`;
      ctx.fillText("洞察：D 启发项虽低 2.07，但猛打右满舵多罚", lx, cy + 12);
      ctx.fillText("2.52 分，最终 f=71.19 > 70.74 惜败于 A！", lx, cy + 30);
    }

    ctx.restore();
  }

  function distToSegment(px, py, x1, y1, x2, y2) {
    const dx = x2 - x1;
    const dy = y2 - y1;
    const l2 = dx * dx + dy * dy;
    if (l2 < 1e-6) return Math.hypot(px - x1, py - y1);
    const t = Math.max(0, Math.min(1, ((px - x1) * dx + (py - y1) * dy) / l2));
    return Math.hypot(px - (x1 + t * dx), py - (y1 + t * dy));
  }

  function hitTestChapter4(px, py) {
    for (const item of ch4HitTargets) {
      const b = item.pillBox;
      if (b && px >= b.x - 4 && px <= b.x + b.w + 4 && py >= b.y - 4 && py <= b.y + b.h + 4) {
        return item.id;
      }
      if (Math.hypot(px - item.endPt[0], py - item.endPt[1]) <= 18) {
        return item.id;
      }
    }
    let bestId = null;
    let bestD = 15;
    for (const item of ch4HitTargets) {
      const pts = item.screenPts;
      for (let i = 1; i < pts.length; i++) {
        const d = distToSegment(px, py, pts[i - 1][0], pts[i - 1][1], pts[i][0], pts[i][1]);
        if (d < bestD) {
          bestD = d;
          bestId = item.id;
        }
      }
    }
    return bestId;
  }

  /* =========================================================================
   * CHAPTER 5: 4-Stage Analytic Expansion (`update_node_with_analytic_expansion`)
   * ========================================================================= */
  function drawChapter5(ctx, region, state) {
    const ch1 = DATA.chapter1_hybrid_state;
    const ch5 = DATA.chapter5_analytic_shot;
    const splitX = Math.round(region.w * 0.50);
    const leftReg = { x: region.x, y: region.y, w: splitX, h: region.h };

    beginLeftViewport(ctx, leftReg);
    if (state.sceneMode === "warehouse") {
      const ch3 = DATA.chapter3_dp_heuristic;
      const wh = ch5.warehouse_60x60;
      const bounds = { xmin: -3.0, xmax: 63.0, ymin: -4.5, ymax: 66.0 };
      const proj = makeTransform(bounds, leftReg, 14);

      drawVoxelGrid(ctx, proj, { xmin: 0, xmax: 60, ymin: 0, ymax: 60 }, 4.0, 0.75);
      ctx.fillStyle = COLORS.wallDot;
      ch3.walls.forEach((p) => {
        ctx.beginPath();
        ctx.arc(proj.x(p[0]), proj.y(p[1]), 2.1, 0, Math.PI * 2);
        ctx.fill();
      });

      wh.tree_arcs.forEach((a) => {
        drawPolyline(ctx, proj, a.pts, { color: COLORS.tree, width: 1.5, alpha: 0.45 });
      });
      drawDirectionRuns(ctx, proj, wh.runs, { width: 3.4 });
      wh.cusps.forEach((c) => drawCuspDiamond(ctx, proj, c, 5.4));
      drawStar(ctx, proj.x(wh.analytic_pose[0]), proj.y(wh.analytic_pose[1]), 7.5, "#d97706");

      drawRealCar(ctx, proj, 10, 10, 90, { scale: 0.9, stroke: COLORS.fwd });
      drawRealCar(ctx, proj, 50, 50, -90, { scale: 0.9, stroke: COLORS.rev });
      drawPill(
        ctx,
        `60×60m 迷宫：第 ${wh.expanded_count} 步触发 RS 解析倒车 6.27m 对齐 -90° ★`,
        proj.x(30.0),
        proj.y(63.4),
        { color: "#115e59", border: "#83c9a7", bg: "rgba(234,248,241,0.97)" }
      );
    } else {
      const bounds = { xmin: -1.4, xmax: 31.4, ymin: -2.2, ymax: 25.5 };
      const proj = makeTransform(bounds, leftReg, 14);
      drawVoxelGrid(ctx, proj, { xmin: 0, xmax: 30, ymin: 0, ymax: 22 }, 2.0, 0.75);
      drawGarageEnvironment(ctx, proj, ch1, { compactLabels: true });

      const stg = state.stageIdx || 0;

      if (stg === 0) {
        // Stage 0: Step 1 RS attempt blocked by middle wall
        const f0 = ch5.failed_rs[0];
        if (f0) {
          drawPolyline(ctx, proj, f0.pts, {
            color: COLORS.red,
            width: 3.0,
            dash: [6, 5],
          });
        }
        drawRealCar(ctx, proj, 6.0, 4.0, 90, { stroke: COLORS.fwd });
        drawRealCar(ctx, proj, 24.0, 4.0, 90, { stroke: COLORS.rev, alpha: 0.55 });
        drawPill(
          ctx,
          "Step 1 解析试探：RS 捷径撞上中间隔墙 → 拦截，继续树搜索！",
          proj.x(15.0),
          proj.y(23.8),
          { color: "#b42318", border: "#f2c1bc", bg: "rgba(255,241,240,0.97)" }
        );
      } else if (stg === 1) {
        // Stage 1: Partial tree + mid-way blocked RS attempts
        ch5.tree_stage_half.forEach((a) => {
          drawPolyline(ctx, proj, a.pts, { color: COLORS.tree, width: 2.0, alpha: 0.72 });
        });
        ch5.failed_rs.slice(1).forEach((fr) => {
          drawPolyline(ctx, proj, fr.pts, {
            color: COLORS.red,
            width: 2.0,
            dash: [5, 5],
            alpha: 0.68,
          });
        });
        drawRealCar(ctx, proj, 6.0, 4.0, 90, { stroke: COLORS.fwd });
        drawRealCar(ctx, proj, 15.47, 13.84, -36.6, {
          stroke: COLORS.amber,
          fill: "rgba(217,119,6,0.18)",
        });
        drawRealCar(ctx, proj, 24.0, 4.0, 90, { stroke: COLORS.rev, alpha: 0.55 });
        drawPill(
          ctx,
          "Step 5 & 11 解析试探：仍擦碰 2 号库左墙角 (21,9) → 拦截！",
          proj.x(15.0),
          proj.y(23.8),
          { color: "#92400e", border: "#f1d7ac", bg: "rgba(255,247,232,0.97)" }
        );
      } else if (stg === 2) {
        // Stage 2: Step 15 Analytic Shot HIT!
        ch5.tree_stage_full.forEach((a) => {
          drawPolyline(ctx, proj, a.pts, { color: COLORS.tree, width: 1.6, alpha: 0.45 });
        });
        drawDirectionRuns(ctx, proj, ch5.prefix_runs, {
          fwdColor: "#0284c7",
          width: 3.0,
        });
        drawDirectionRuns(ctx, proj, ch5.rs_suffix.runs, {
          fwdColor: COLORS.green,
          revColor: COLORS.rev,
          width: 3.8,
        });
        ch5.rs_suffix.cusps.forEach((c) => drawCuspDiamond(ctx, proj, c, 6));
        drawStar(
          ctx,
          proj.x(ch5.analytic_pose[0]),
          proj.y(ch5.analytic_pose[1]),
          8,
          "#d97706"
        );
        drawRealCar(
          ctx,
          proj,
          ch5.analytic_pose[0],
          ch5.analytic_pose[1],
          ch5.analytic_pose[2],
          { stroke: "#d97706", fill: "rgba(217,119,6,0.18)" }
        );
        drawRealCar(ctx, proj, 24.0, 4.0, 90, { stroke: COLORS.rev });
        drawPill(
          ctx,
          "Step 15 ★：RS 曲线全线无碰撞一击入库！",
          proj.x(15.0),
          proj.y(23.8),
          { color: "#047857", border: "#83c9a7", bg: "rgba(234,248,241,0.97)" }
        );
      } else {
        // Stage 3: Full stitched trajectory with motion ghosts
        drawDirectionRuns(ctx, proj, ch5.prefix_runs, {
          fwdColor: COLORS.fwd,
          width: 3.6,
        });
        drawDirectionRuns(ctx, proj, ch5.rs_suffix.runs, {
          fwdColor: "#059669",
          revColor: COLORS.rev,
          width: 3.8,
        });
        ch5.full_garage.cusps.forEach((c) => drawCuspDiamond(ctx, proj, c, 6));
        drawStar(
          ctx,
          proj.x(ch5.analytic_pose[0]),
          proj.y(ch5.analytic_pose[1]),
          7.5,
          "#d97706"
        );
        drawRealCar(ctx, proj, 6.0, 4.0, 90, { stroke: COLORS.fwd });
        drawRealCar(ctx, proj, 25.68, 11.42, 26.8, {
          stroke: COLORS.cusp,
          fill: "rgba(234,88,12,0.13)",
          alpha: 0.78,
        });
        drawRealCar(ctx, proj, 24.0, 4.0, 90, { stroke: COLORS.rev });
        drawPill(
          ctx,
          "前段 27.1m 树搜索 + 末段 10.4m RS 倒库 = 37.54m ★",
          proj.x(15.0),
          proj.y(23.8),
          { color: "#115e59", border: "#b8dfd9", bg: "rgba(242,251,249,0.97)" }
        );
      }
    }
    ctx.restore();

    // Right Analytic Expansion Inspector Card
    const cardX = splitX + 8;
    const cardY = region.y + 16;
    const cardW = region.w - splitX - 20;
    const cardH = region.h - 32;
    beginClippedCard(ctx, cardX, cardY, cardW, cardH, "#fbfdff", "#dde5ef");

    const lx = cardX + 15;
    let cy = cardY + 25;
    ctx.fillStyle = COLORS.fwd;
    ctx.font = `750 11.5px ${FONT}`;
    ctx.fillText("ANALYTIC EXPANSION · 临门一脚解析冲刺", lx, cy);

    cy += 22;
    ctx.fillStyle = COLORS.ink;
    ctx.font = `800 14px ${FONT}`;
    ctx.fillText("三维搜索绕障 + Reeds-Shepp 零误差收官", lx, cy);

    cy += 18;
    const stages = [
      ["第 1 幕 · Step 1 试探", "起点直连撞穿隔墙 [9,21]，碰撞检测拒收"],
      ["第 2 幕 · Step 5~11", "过道推进多次试探仍擦碰右库角 (21, 9)"],
      ["第 3 幕 · Step 15 命中 ★", "抵达 (23.65, 10.95) 视野打通，无碰撞通过!"],
      ["第 4 幕 · 无缝拼接返回", "27.10m 搜索骨干 + 10.44m 解析倒库，零误差!"],
    ];
    stages.forEach(([t, d], idx) => {
      const by = cy + idx * 54;
      const active = state.sceneMode !== "warehouse" && (state.stageIdx || 0) === idx;
      roundRectPath(ctx, lx, by, cardW - 30, 47, 8);
      ctx.fillStyle = active ? "#eaf8f1" : "#f4f7fb";
      ctx.fill();
      if (active) {
        ctx.strokeStyle = "#83c9a7";
        ctx.stroke();
      }
      ctx.fillStyle = active ? "#047857" : COLORS.ink;
      ctx.font = `750 11.5px ${FONT}`;
      ctx.fillText(t, lx + 10, by + 17);
      ctx.fillStyle = COLORS.ink2;
      ctx.font = `500 11px ${FONT}`;
      ctx.fillText(d, lx + 10, by + 35);
    });

    cy += 230;
    roundRectPath(ctx, lx, cy, cardW - 30, 128, 10);
    ctx.fillStyle = "#f5f3ff";
    ctx.fill();
    ctx.strokeStyle = "#ddd6fe";
    ctx.stroke();
    ctx.fillStyle = "#5b21b6";
    ctx.font = `750 11.5px ${FONT}`;
    ctx.fillText("源码 calc_rs_path_cost 排序择优规则：", lx + 11, cy + 21);
    ctx.fillStyle = COLORS.ink2;
    ctx.font = `500 11px ${FONT}`;
    const rsRules = [
      "• 前进段：+1×弧长；倒车段：+BACK(5)×|弧长|",
      "• 每次正倒换向尖点：+SB_COST (100.0)",
      "• 左右转弧段附加 STEER 与 STEER_CHANGE",
      "• 按工程代价升序验碰，取第 1 条安全曲线！",
    ];
    rsRules.forEach((r, k) => ctx.fillText(r, lx + 11, cy + 43 + k * 20));

    ctx.restore();
  }

  /* =========================================================================
   * CHAPTER 6: Controlled H_COST Experiments + 20-Lesson Full-Stack Synthesis
   * ========================================================================= */
  function drawChapter6(ctx, region, state) {
    const ch1 = DATA.chapter1_hybrid_state;
    const ch3 = DATA.chapter3_dp_heuristic;
    const ch6 = DATA.chapter6_experiments;
    const splitX = Math.round(region.w * 0.49);
    const leftReg = { x: region.x, y: region.y, w: splitX, h: region.h };

    const revealed = state.prediction !== null;
    const curCase =
      ch6.cases.find((c) => c.key === state.caseKey) || ch6.cases[0];

    beginLeftViewport(ctx, leftReg);

    if (revealed && curCase.scene === "warehouse_60x60") {
      const bounds = { xmin: -3.0, xmax: 63.0, ymin: -4.5, ymax: 66.0 };
      const proj = makeTransform(bounds, leftReg, 14);

      ch3.dp_cells.forEach(([wx, wy, valM]) => {
        ctx.fillStyle = dpHeatColor(valM, ch3.max_dp_m, 0.3);
        ctx.fillRect(proj.x(wx - 1), proj.y(wy + 1), 2 * proj.s + 0.5, 2 * proj.s + 0.5);
      });
      ctx.fillStyle = COLORS.wallDot;
      ch3.walls.forEach((p) => {
        ctx.beginPath();
        ctx.arc(proj.x(p[0]), proj.y(p[1]), 2.1, 0, Math.PI * 2);
        ctx.fill();
      });

      curCase.tree_arcs.forEach((a) => {
        drawPolyline(ctx, proj, a.pts, { color: COLORS.tree, width: 1.5, alpha: 0.5 });
      });
      drawDirectionRuns(ctx, proj, curCase.runs, { width: 3.4 });
      curCase.cusps.forEach((c) => drawCuspDiamond(ctx, proj, c, 5.5));
      drawRealCar(ctx, proj, 10, 10, 90, { scale: 0.9, stroke: COLORS.fwd });
      drawRealCar(ctx, proj, 50, 50, -90, { scale: 0.9, stroke: COLORS.rev });
      drawPill(
        ctx,
        "④ 仓库 60×60m 迷宫基准：32 节点 · 123.00m 完美通关 ★",
        proj.x(30.0),
        proj.y(63.4),
        { color: "#115e59", border: "#83c9a7", bg: "rgba(234,248,241,0.97)" }
      );
    } else {
      const bounds = { xmin: -1.4, xmax: 31.4, ymin: -2.2, ymax: 25.5 };
      const proj = makeTransform(bounds, leftReg, 14);
      drawVoxelGrid(ctx, proj, { xmin: 0, xmax: 30, ymin: 0, ymax: 22 }, 2.0, 0.75);
      drawGarageEnvironment(ctx, proj, ch1, { compactLabels: true });

      const active = revealed ? curCase : ch6.cases[0];

      active.tree_arcs.forEach((a) => {
        drawPolyline(ctx, proj, a.pts, {
          color: COLORS.tree,
          width: 1.5,
          alpha: active.key === "low_h_exact" ? 0.55 : 0.42,
        });
      });

      // Overlay faint baseline H=5 reference when viewing H=1 or H=15
      if (revealed && active.key !== "default_std") {
        drawDirectionRuns(ctx, proj, ch6.cases[0].runs, {
          fwdColor: "#94a3b8",
          revColor: "#94a3b8",
          width: 2.0,
          alpha: 0.45,
        });
      }

      drawDirectionRuns(ctx, proj, active.runs, {
        fwdColor: active.key === "greedy_h_overshoot" ? COLORS.amber : COLORS.fwd,
        revColor: COLORS.rev,
        width: 3.6,
      });
      active.cusps.forEach((c) => drawCuspDiamond(ctx, proj, c, 5.8));

      drawRealCar(ctx, proj, 6.0, 4.0, 90, { stroke: COLORS.fwd });
      drawRealCar(ctx, proj, 24.0, 4.0, 90, { stroke: COLORS.rev });

      const banner = !revealed
        ? "先预测：H_COST 调到 1 或 15 会怎样？"
        : `${active.title.split(" (")[0]}：${active.expanded_count} 节点 · ${f2(active.total_len)}m`;
      drawPill(ctx, banner, proj.x(15.0), proj.y(23.8), {
        color: active.key === "greedy_h_overshoot" && revealed ? "#92400e" : "#115e59",
        border: active.key === "greedy_h_overshoot" && revealed ? "#f1d7ac" : "#b8dfd9",
        bg: "rgba(255,255,255,0.96)",
      });
    }
    ctx.restore();

    // Right Telemetry & Full-Stack Synthesis Card
    const cardX = splitX + 8;
    const cardY = region.y + 16;
    const cardW = region.w - splitX - 20;
    const cardH = region.h - 32;
    beginClippedCard(ctx, cardX, cardY, cardW, cardH, "#fbfdff", "#dde5ef");

    const lx = cardX + 15;
    let cy = cardY + 25;
    ctx.fillStyle = COLORS.fwd;
    ctx.font = `750 11.5px ${FONT}`;
    ctx.fillText("受控参数实验 & 20 课自主机器人全栈收官", lx, cy);

    cy += 22;
    ctx.fillStyle = COLORS.ink;
    ctx.font = `800 14.5px ${FONT}`;
    ctx.fillText("启发式权重 H_COST 与全局架构总复盘", lx, cy);

    const shortTitles = {
      default_std: "① 标准平衡参数 (H=5 · BACK=5 · SB=100)",
      low_h_exact: "② 低启发权重精搜 (H=1 · BACK=5 · SB=100)",
      greedy_h_overshoot: "③ 强贪心过冲失真 (H=15 · BACK=5 · SB=100)",
      warehouse_main: "④ 60×60m 双挡板迷宫通关 (main 基准)",
    };

    cy += 18;
    ch6.cases.forEach((cs, idx) => {
      const by = cy + idx * 66;
      const isAct = revealed && cs.key === curCase.key;
      roundRectPath(ctx, lx, by, cardW - 30, 58, 9);
      ctx.fillStyle = isAct ? "#eaf8f1" : "#f4f7fb";
      ctx.fill();
      if (isAct) {
        ctx.strokeStyle = "#83c9a7";
        ctx.stroke();
      }
      ctx.fillStyle = isAct ? "#047857" : COLORS.ink;
      ctx.font = `750 11.2px ${FONT}`;
      ctx.fillText(shortTitles[cs.key] || cs.title, lx + 10, by + 18);
      ctx.fillStyle = COLORS.ink2;
      ctx.font = `650 11px ${MONO}`;
      ctx.fillText(
        `展开:${String(cs.expanded_count).padStart(3, " ")} 节点 | 正:${f2(cs.fwd_len)}m 倒:${f2(cs.rev_len)}m`,
        lx + 10,
        by + 35
      );
      ctx.fillStyle = COLORS.ink3;
      ctx.fillText(
        `总长: ${f2(cs.total_len)}m | 综合代价 cost = ${f2(cs.cost)}`,
        lx + 10,
        by + 50
      );
    });

    // 4-Layer Autonomous Robotics Full-Stack Pipeline Box
    cy += 278;
    roundRectPath(ctx, lx, cy, cardW - 30, 195, 11);
    ctx.fillStyle = "#f0fdfa";
    ctx.fill();
    ctx.strokeStyle = "#99f6e4";
    ctx.stroke();

    ctx.fillStyle = "#115e59";
    ctx.font = `800 12.5px ${FONT}`;
    ctx.fillText("PythonRobotics 20 课全栈闭环流向图：", lx + 11, cy + 22);

    const stackLayers = [
      ["① 建图与定位", "7.EKF · 8.PF · 9.栅格图 · 10~14.SLAM"],
      ["② 图搜索与采样", "1.Dijkstra (h_dp) · 2.A* · 5.RRT · 6.RRT*"],
      ["③ 非完整泊车规划", "18.Dubins → 19.RS → 20.Hybrid A* ★"],
      ["④ 局部避障与控制", "15.DWA · 3.PP → 4.Stanley → 16.LQR → 17.MPC"],
    ];
    stackLayers.forEach(([stage, desc], k) => {
      const sy = cy + 36 + k * 38;
      roundRectPath(ctx, lx + 10, sy, cardW - 50, 32, 7);
      ctx.fillStyle = k === 2 ? "#ccfbf1" : "#ffffff";
      ctx.fill();
      ctx.fillStyle = "#0f766e";
      ctx.font = `750 11px ${FONT}`;
      ctx.fillText(stage, lx + 18, sy + 13);
      ctx.fillStyle = COLORS.ink2;
      ctx.font = `600 10.5px ${FONT}`;
      ctx.fillText(desc, lx + 18, sy + 26);
    });

    ctx.restore();
  }

  function getChapter4BadgeCenters() {
    const out = {};
    ch4HitTargets.forEach((item) => {
      out[item.id] = {
        x: item.pillBox.x + item.pillBox.w * 0.5,
        y: item.pillBox.y + item.pillBox.h * 0.5,
      };
    });
    return out;
  }

  window.HYBRID_ASTAR_DRAW = {
    prepareCanvas,
    drawHero,
    drawChapter1,
    drawChapter2,
    drawChapter3,
    drawChapter4,
    hitTestChapter4,
    getChapter4BadgeCenters,
    drawChapter5,
    drawChapter6,
  };
})();
