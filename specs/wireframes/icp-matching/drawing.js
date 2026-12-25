/* 2D/3D LiDAR point-cloud alignment, nearest-neighbor correspondence hit-testing,
 * centroid decoupling geometry, 2x2 SVD closed-form rotation bowls, homogeneous
 * matrix H accumulation, and local-minimum / outlier / 3D registration views for
 * the ICP Matching wireframe.
 */
(() => {
  "use strict";

  const DATA = window.ICP_MATCHING_WIREFRAME;
  const FONT = '"Noto Sans SC", "PingFang SC", "Microsoft YaHei", "WenQuanYi Micro Hei", system-ui, sans-serif';
  const MONO = "ui-monospace, SFMono-Regular, Menlo, Consolas, monospace";

  const C = {
    ink: "#14213d",
    inkSoft: "#475569",
    muted: "#8792a2",
    grid: "#e6edf5",
    ref: "#b42318",
    curr: "#1d4ed8",
    aligned: "#0f766e",
    okPair: "#047857",
    wrongPair: "#c2410c",
    centroid: "#d97706",
    purple: "#6d28d9",
  };

  let ch2HitTargets = [];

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
    bounds = { xMin: -10.5, xMax: 14.5, yMin: -6.8, yMax: 13.8 },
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

  function drawWorldGrid(ctx, view, stepX = 5, stepY = 5, maxGridY = 11.5) {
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

  function drawPointCloud(ctx, view, pts, options = {}) {
    if (!pts || !pts.length) return;
    const r = options.radius ?? 3.6;
    const color = options.color || C.ref;
    const ring = Boolean(options.ring);
    const outliers = new Set(options.outlierIndices || []);

    ctx.save();
    ctx.beginPath();
    ctx.rect(view.left, view.top, view.width, view.height);
    ctx.clip();
    ctx.globalAlpha = options.alpha ?? 1.0;

    // Optional faint contour connecting sequential corridor wall points (first 52 pts)
    if (options.wallGuide && pts.length >= 52) {
      ctx.strokeStyle = options.guideColor || "rgba(180, 35, 24, 0.22)";
      ctx.lineWidth = 1.4;
      ctx.beginPath();
      for (let i = 0; i < 52; i++) {
        const p = view.toPt(pts[i]);
        if (i === 0) ctx.moveTo(p.x, p.y);
        else ctx.lineTo(p.x, p.y);
      }
      ctx.stroke();
    }

    pts.forEach((pt, idx) => {
      const p = view.toPt(pt);
      const isOut = outliers.has(idx);
      const ptColor = isOut ? C.purple : color;
      ctx.beginPath();
      ctx.arc(p.x, p.y, isOut ? r + 1.2 : r, 0, Math.PI * 2);
      if (ring && !isOut) {
        ctx.fillStyle = "rgba(15, 118, 110, 0.20)";
        ctx.fill();
        ctx.lineWidth = 2.0;
        ctx.strokeStyle = ptColor;
        ctx.stroke();
      } else {
        ctx.fillStyle = ptColor;
        ctx.fill();
        ctx.lineWidth = 1.1;
        ctx.strokeStyle = "#ffffff";
        ctx.stroke();
      }
    });
    ctx.restore();
  }

  function drawPairLines(ctx, view, prevPts, currPts, indexes, step = 1, highlightTrue = true) {
    ctx.save();
    ctx.beginPath();
    ctx.rect(view.left, view.top, view.width, view.height);
    ctx.clip();

    for (let i = 0; i < currPts.length; i += step) {
      const j = indexes[i];
      if (j === undefined || !prevPts[j]) continue;
      const pC = view.toPt(currPts[i]);
      const pP = view.toPt(prevPts[j]);
      const isExact = i === j;

      ctx.beginPath();
      ctx.moveTo(pC.x, pC.y);
      ctx.lineTo(pP.x, pP.y);
      if (highlightTrue) {
        ctx.strokeStyle = isExact ? "rgba(4, 120, 87, 0.58)" : "rgba(194, 65, 12, 0.48)";
        ctx.setLineDash(isExact ? [] : [4, 3]);
        ctx.lineWidth = isExact ? 1.5 : 1.3;
      } else {
        ctx.strokeStyle = "rgba(100, 116, 139, 0.35)";
        ctx.setLineDash([4, 3]);
        ctx.lineWidth = 1.2;
      }
      ctx.stroke();
    }
    ctx.restore();
  }

  function drawCentroidDiamond(ctx, view, pt, color, label, offset = { dx: 0, dy: -16 }) {
    const p = view.toPt(pt);
    ctx.save();
    ctx.beginPath();
    ctx.rect(view.left, view.top, view.width, view.height);
    ctx.clip();
    ctx.translate(p.x, p.y);
    ctx.rotate(Math.PI / 4);
    ctx.fillStyle = color;
    ctx.fillRect(-6.5, -6.5, 13, 13);
    ctx.lineWidth = 2;
    ctx.strokeStyle = "#fff";
    ctx.strokeRect(-6.5, -6.5, 13, 13);
    ctx.restore();

    if (label) {
      drawPill(ctx, p.x + offset.dx, p.y + offset.dy, label, {
        bg: "rgba(255,255,255,0.95)",
        border: color,
        color,
        font: `700 9.5px ${MONO}`,
        minX: view.left + 6,
        maxX: view.left + view.width - 6,
      });
    }
  }

  /* ---------- Overview ---------- */

  function drawOverview(ctx, region) {
    const ch1 = DATA.chapter1_overview;
    const view = createWorldView(
      region,
      { xMin: -10.2, xMax: 14.5, yMin: -6.4, yMax: 13.8 },
      { left: 36, right: 14, top: 12, bottom: 22 }
    );
    drawWorldGrid(ctx, view, 5, 5, 11.5);

    drawPairLines(ctx, view, ch1.prev_pts, ch1.init_pts, ch1.init_indexes, 2, false);
    drawPointCloud(ctx, view, ch1.init_pts, {
      color: C.curr,
      radius: 3.1,
      alpha: 0.45,
      wallGuide: true,
      guideColor: "rgba(29, 78, 216, 0.18)",
    });
    drawPointCloud(ctx, view, ch1.prev_pts, {
      color: C.ref,
      radius: 3.4,
      wallGuide: true,
      guideColor: "rgba(180, 35, 24, 0.25)",
    });
    drawPointCloud(ctx, view, ch1.final_pts, {
      color: C.aligned,
      radius: 4.8,
      ring: true,
    });

    drawPill(
      ctx,
      view.left + view.width / 2,
      view.top + 15,
      `60 点无标签扫描：首轮仅 ${ch1.init_match_pct}% 配准 → ${ch1.iterations} 轮迭代 100% 归零贴合！`,
      { bg: "rgba(230, 245, 242, 0.96)", border: "#86efac", color: "#115e59" }
    );
  }

  /* ---------- Chapter 1: Alternating Dance + Residual/Match Chart ---------- */

  function drawDualConvergenceChart(ctx, box, series, activeIter) {
    const m = { left: 48, right: 44, top: 24, bottom: 26 };
    const plotX = box.x + m.left;
    const plotY = box.y + m.top;
    const plotW = box.w - m.left - m.right;
    const plotH = box.h - m.top - m.bottom;
    const maxErr = 180.0;

    ctx.save();
    ctx.fillStyle = C.inkSoft;
    ctx.font = `700 11px ${FONT}`;
    ctx.textAlign = "left";
    ctx.textBaseline = "bottom";
    ctx.fillText(
      "交替迭代双曲线：橙线总残差 error (162m → 0m) · 青线真实配对正确率 (33.3% → 100%!)",
      plotX,
      plotY - 6
    );

    ctx.fillStyle = "#fbfdff";
    ctx.fillRect(plotX, plotY, plotW, plotH);
    ctx.strokeStyle = "#cbd6e4";
    ctx.strokeRect(plotX, plotY, plotW, plotH);

    const toX = (it) => plotX + ((it - 1) / (series.length - 1)) * plotW;
    const toYErr = (e) => plotY + plotH - (Math.min(maxErr, e) / maxErr) * plotH;
    const toYPct = (pct) => plotY + plotH - (pct / 100.0) * plotH;

    // Residual error curve (orange)
    ctx.strokeStyle = C.wrongPair;
    ctx.lineWidth = 2.3;
    ctx.beginPath();
    series.forEach(([it, err], i) => {
      if (i === 0) ctx.moveTo(toX(it), toYErr(err));
      else ctx.lineTo(toX(it), toYErr(err));
    });
    ctx.stroke();

    // Match accuracy curve (teal)
    ctx.strokeStyle = C.aligned;
    ctx.lineWidth = 2.4;
    ctx.beginPath();
    series.forEach(([it, , , pct], i) => {
      if (i === 0) ctx.moveTo(toX(it), toYPct(pct));
      else ctx.lineTo(toX(it), toYPct(pct));
    });
    ctx.stroke();

    series.forEach(([it, err, , pct]) => {
      const isCur = it === activeIter;
      const x = toX(it);
      ctx.beginPath();
      ctx.arc(x, toYPct(pct), isCur ? 5.6 : 3.5, 0, Math.PI * 2);
      ctx.fillStyle = isCur ? "#047857" : C.aligned;
      ctx.fill();
      ctx.strokeStyle = "#fff";
      ctx.lineWidth = 1.4;
      ctx.stroke();

      if (isCur) {
        ctx.beginPath();
        ctx.arc(x, toYErr(err), 5.4, 0, Math.PI * 2);
        ctx.fillStyle = C.wrongPair;
        ctx.fill();
        ctx.stroke();
      }
    });

    ctx.font = `500 9.5px ${MONO}`;
    ctx.fillStyle = C.wrongPair;
    ctx.textAlign = "right";
    ctx.textBaseline = "middle";
    [0, 90, 180].forEach((v) => ctx.fillText(`${v}m`, plotX - 6, toYErr(v)));

    ctx.fillStyle = C.aligned;
    ctx.textAlign = "left";
    [0, 50, 100].forEach((v) => ctx.fillText(`${v}%`, plotX + plotW + 6, toYPct(v)));

    ctx.fillStyle = C.muted;
    ctx.textAlign = "center";
    ctx.textBaseline = "top";
    series.forEach(([it]) => ctx.fillText(`第${it}轮`, toX(it), plotY + plotH + 5));
    ctx.restore();
  }

  function drawChapter1(ctx, region, state) {
    const ch1 = DATA.chapter1_overview;
    const ch5 = DATA.chapter5_iterations;
    const topH = Math.round(region.h * 0.64);
    const worldBox = { x: region.x, y: region.y, w: region.w, h: topH };
    const botBox = { x: region.x, y: region.y + topH + 4, w: region.w, h: region.h - topH - 4 };

    const view = createWorldView(
      worldBox,
      { xMin: -10.5, xMax: 14.5, yMin: -6.6, yMax: 13.8 },
      { left: 42, right: 18, top: 14, bottom: 24 }
    );
    drawWorldGrid(ctx, view, 5, 5, 11.5);

    const stageMap = {
      init: { snap: ch5.snapshots[0], useAfter: false, iterMark: 1 },
      iter4: { snap: ch5.snapshots[3], useAfter: false, iterMark: 4 },
      final: { snap: ch5.snapshots[8], useAfter: true, iterMark: 9 },
    };
    const sel = stageMap[state.stageKey] || stageMap.final;
    const activePts = sel.useAfter ? sel.snap.pts_after : sel.snap.pts_before;

    if (state.stageKey !== "init") {
      drawPointCloud(ctx, view, ch1.init_pts, {
        color: "#94a3b8",
        radius: 2.6,
        alpha: 0.4,
        wallGuide: true,
        guideColor: "rgba(148, 163, 184, 0.16)",
      });
    }

    if (state.showLines) {
      drawPairLines(ctx, view, ch1.prev_pts, activePts, sel.snap.indexes, 1, true);
    }

    drawPointCloud(ctx, view, ch1.prev_pts, {
      color: C.ref,
      radius: 3.6,
      wallGuide: true,
    });
    drawPointCloud(ctx, view, activePts, {
      color: state.stageKey === "final" ? C.aligned : C.curr,
      radius: state.stageKey === "final" ? 5.0 : 3.8,
      ring: state.stageKey === "final",
      wallGuide: state.stageKey !== "final",
      guideColor: "rgba(29, 78, 216, 0.25)",
    });

    const banners = {
      init: `初始错位 (第 1 轮关联)：66.7% 连线找错邻居（橙虚线）· 正确配对仅 ${sel.snap.match_rate_pct}%`,
      iter4: `第 4 轮拉近中途：走廊边移边换舞伴 · 正确配对升至 ${sel.snap.match_rate_pct}% · 残差降至 ${sel.snap.error.toFixed(1)}m`,
      final: `第 9 轮收敛终态：100.0% 精确点对点咬合 · 残差 0.000m (恢复 Δθ = +${ch1.recovered_yaw_deg.toFixed(1)}°)!`,
    };
    drawPill(ctx, view.left + view.width / 2, view.top + 15, banners[state.stageKey], {
      bg: state.stageKey === "init" ? "#fff7ed" : "#e6f5f2",
      border: state.stageKey === "init" ? "#fdba74" : "#86efac",
      color: state.stageKey === "init" ? "#9a3412" : "#115e59",
    });

    drawDualConvergenceChart(ctx, botBox, ch1.error_series, sel.iterMark);
  }

  /* ---------- Chapter 2: Direct Canvas Hit-Testing on Nearest Neighbor ---------- */

  function hitTestChapter2(px, py) {
    let bestId = null;
    let bestDist = Infinity;
    for (const t of ch2HitTargets) {
      const d = Math.hypot(px - t.x, py - t.y);
      if (d <= t.r && d < bestDist) {
        bestDist = d;
        bestId = t.id;
      }
    }
    return bestId;
  }

  function drawChapter2(ctx, region, state) {
    const ch2 = DATA.chapter2_nn_hit_test;
    const revealed = state.pickedId !== null;
    const showAfter = revealed && state.showReassoc;

    const view = createWorldView(
      region,
      { xMin: -6.8, xMax: 4.8, yMin: -3.6, yMax: 6.2 },
      { left: 42, right: 18, top: 18, bottom: 26 }
    );
    drawWorldGrid(ctx, view, 2, 2, 5.0);

    ch2HitTargets = [];

    const activeCurr = showAfter ? ch2.curr_reassoc_pts : ch2.curr_pts;
    const activeIndexes = showAfter ? ch2.nn_indexes_reassoc : ch2.nn_indexes_iter1;

    // Faint L-wall guide on prev_pts and activeCurr
    ctx.save();
    ctx.beginPath();
    ctx.rect(view.left, view.top, view.width, view.height);
    ctx.clip();

    ctx.strokeStyle = "rgba(180, 35, 24, 0.25)";
    ctx.lineWidth = 2.0;
    ctx.beginPath();
    ch2.prev_pts.forEach((pt, idx) => {
      const p = view.toPt(pt);
      if (idx === 0) ctx.moveTo(p.x, p.y);
      else ctx.lineTo(p.x, p.y);
    });
    ctx.stroke();

    ctx.strokeStyle = "rgba(29, 78, 216, 0.25)";
    ctx.setLineDash([5, 4]);
    ctx.beginPath();
    activeCurr.forEach((pt, idx) => {
      const p = view.toPt(pt);
      if (idx === 0) ctx.moveTo(p.x, p.y);
      else ctx.lineTo(p.x, p.y);
    });
    ctx.stroke();
    ctx.restore();

    if (revealed) {
      drawPairLines(ctx, view, ch2.prev_pts, activeCurr, activeIndexes, 1, true);
    }

    // Draw all 8 red reference points P0..P7
    const candMap = new Map(ch2.candidates.map((c) => [c.pt_idx, c]));
    const candOffsets = {
      P1: { dx: -14, dy: 26 },
      P2: { dx: -22, dy: 26 },
      P3: { dx: 38, dy: 26 },
      P5: { dx: 64, dy: 0 },
    };

    ch2.prev_pts.forEach((pt, idx) => {
      const p = view.toPt(pt);
      const cand = candMap.get(idx);
      if (cand) {
        ch2HitTargets.push({ id: cand.id, x: p.x, y: p.y, r: 28 });
        const isBest = cand.id === ch2.best_id;
        const isPicked = cand.id === state.pickedId;

        let col = C.ref;
        let border = "#94a3b8";
        let bg = "rgba(255,255,255,0.95)";
        if (revealed) {
          if (showAfter && cand.is_true_twin) {
            col = C.okPair;
            border = C.okPair;
            bg = "#eaf8f1";
          } else if (!showAfter && isBest) {
            col = C.okPair;
            border = C.okPair;
            bg = "#eaf8f1";
          } else if (isPicked && !isBest) {
            col = C.wrongPair;
            border = C.wrongPair;
            bg = "#fff1f0";
          }
        }

        ctx.save();
        ctx.beginPath();
        ctx.arc(p.x, p.y, 13.5, 0, Math.PI * 2);
        ctx.fillStyle = "rgba(180, 35, 24, 0.08)";
        ctx.fill();
        ctx.strokeStyle = border;
        ctx.lineWidth = 1.5;
        ctx.stroke();

        ctx.beginPath();
        ctx.arc(p.x, p.y, 6.6, 0, Math.PI * 2);
        ctx.fillStyle = col;
        ctx.fill();
        ctx.lineWidth = 2;
        ctx.strokeStyle = "#fff";
        ctx.stroke();
        ctx.restore();

        const off = candOffsets[cand.id];
        const lbl = revealed
          ? `${cand.id}: d=${cand.dist_m.toFixed(2)}m`
          : `点击 ${cand.id}`;
        drawPill(ctx, p.x + off.dx, p.y + off.dy, lbl, {
          bg,
          border,
          color: col,
          font: `650 9.5px ${MONO}`,
        });
      } else {
        ctx.save();
        ctx.beginPath();
        ctx.arc(p.x, p.y, 4.8, 0, Math.PI * 2);
        ctx.fillStyle = "rgba(180, 35, 24, 0.68)";
        ctx.fill();
        ctx.strokeStyle = "#fff";
        ctx.lineWidth = 1.4;
        ctx.stroke();
        ctx.restore();
      }
    });

    // Draw all 8 blue current points C0..C7, highlighting C3!
    activeCurr.forEach((pt, idx) => {
      const p = view.toPt(pt);
      const isQ = idx === ch2.query_idx;
      ctx.save();
      if (isQ) {
        ctx.beginPath();
        ctx.arc(p.x, p.y, 12.0, 0, Math.PI * 2);
        ctx.fillStyle = "rgba(29, 78, 216, 0.16)";
        ctx.fill();
      }
      ctx.beginPath();
      ctx.arc(p.x, p.y, isQ ? 7.2 : 4.8, 0, Math.PI * 2);
      ctx.fillStyle = C.curr;
      ctx.fill();
      ctx.lineWidth = 2;
      ctx.strokeStyle = "#fff";
      ctx.stroke();
      ctx.restore();

      if (isQ) {
        drawPill(
          ctx,
          p.x - 12,
          p.y - 26,
          showAfter ? "第 3 轮 C3 → 改牵真拐角 P3!" : "待配对蓝拐角 C3 (0.74, -1.90)",
          {
            bg: "#eaf1ff",
            border: "#93c5fd",
            color: "#1e40af",
            font: `700 9.5px ${MONO}`,
          }
        );
      }
    });

    drawPill(
      ctx,
      view.left + view.width / 2,
      view.top + 16,
      !revealed
        ? "直接点击画布候选红点 P1 / P2 / P3 / P5：首轮 argmin 会把蓝拐角 C3 配给谁？"
        : showAfter
          ? "第 3 轮重关联揭晓：东墙合力把蓝云右拉后，C3 自动抛弃 P2 改牵真拐角 P3 (8/8 全对)！"
          : "首轮真相：argmin 不懂“拐角形状”，只挑欧氏最近的 P2 (0.75m < P3 的 1.27m)！",
      { bg: "rgba(230, 245, 242, 0.96)", border: "#86efac", color: "#115e59" }
    );
  }

  /* ---------- Chapter 3: Centroid Subtraction & Decoupling ---------- */

  function drawChapter3(ctx, region, state) {
    const ch3 = DATA.chapter3_centroid;
    const view = createWorldView(
      region,
      { xMin: -12.2, xMax: 12.6, yMin: -6.6, yMax: 14.2 },
      { left: 42, right: 18, top: 18, bottom: 26 }
    );
    drawWorldGrid(ctx, view, 5, 5, 12.0);

    // Highlight world origin (0, 0)
    const pOrig = view.toPt([0, 0]);
    ctx.save();
    ctx.strokeStyle = "#64748b";
    ctx.lineWidth = 1.6;
    ctx.beginPath();
    ctx.moveTo(pOrig.x - 8, pOrig.y);
    ctx.lineTo(pOrig.x + 8, pOrig.y);
    ctx.moveTo(pOrig.x, pOrig.y - 8);
    ctx.lineTo(pOrig.x, pOrig.y + 8);
    ctx.stroke();
    ctx.restore();

    if (state.mode === "raw") {
      drawPointCloud(ctx, view, ch3.prev_pts, { color: C.ref, radius: 4.5 });
      drawPointCloud(ctx, view, ch3.curr_pts, { color: C.curr, radius: 4.5 });
      drawCentroidDiamond(ctx, view, ch3.pm, C.ref, `参考质心 pm (${ch3.pm[0].toFixed(2)}, ${ch3.pm[1].toFixed(2)})`, {
        dx: -16,
        dy: 24,
      });
      drawCentroidDiamond(ctx, view, ch3.cm, C.curr, `当前质心 cm (${ch3.cm[0].toFixed(2)}, ${ch3.cm[1].toFixed(2)})`, {
        dx: 24,
        dy: -24,
      });
    } else if (state.mode === "centered") {
      drawPointCloud(ctx, view, ch3.p_shift, { color: C.ref, radius: 4.5 });
      drawPointCloud(ctx, view, ch3.c_shift, { color: C.curr, radius: 4.5 });
      drawCentroidDiamond(ctx, view, [0, 0], C.centroid, "双云质心重合于 (0, 0) · 只剩纯旋转 -24°!", {
        dx: 0,
        dy: 26,
      });
    } else if (state.mode === "aligned") {
      drawPointCloud(ctx, view, ch3.curr_pts, { color: "#94a3b8", radius: 3.4, alpha: 0.45 });
      drawPointCloud(ctx, view, ch3.prev_pts, { color: C.ref, radius: 4.2 });
      drawPointCloud(ctx, view, ch3.aligned_pts, { color: C.aligned, radius: 5.8, ring: true });
      drawCentroidDiamond(ctx, view, ch3.pm, C.aligned, `t = pm - R·cm = (${ch3.t_opt[0].toFixed(2)}, ${ch3.t_opt[1].toFixed(2)})`, {
        dx: 0,
        dy: 26,
      });
    } else {
      // wrong_origin: rotate around (0, 0) without subtracting centroids!
      drawPointCloud(ctx, view, ch3.prev_pts, { color: C.ref, radius: 4.2 });
      drawPointCloud(ctx, view, ch3.curr_pts, { color: "#94a3b8", radius: 3.4, alpha: 0.5 });
      drawPointCloud(ctx, view, ch3.origin_rot_pts, { color: C.wrongPair, radius: 4.8 });

      const pCmOld = view.toPt(ch3.cm);
      const rad = (ch3.theta_opt_deg * Math.PI) / 180;
      const cmRot = [
        ch3.cm[0] * Math.cos(rad) - ch3.cm[1] * Math.sin(rad),
        ch3.cm[0] * Math.sin(rad) + ch3.cm[1] * Math.cos(rad),
      ];
      const pCmRot = view.toPt(cmRot);
      ctx.save();
      ctx.strokeStyle = C.wrongPair;
      ctx.setLineDash([4, 3]);
      ctx.lineWidth = 1.6;
      ctx.beginPath();
      ctx.moveTo(pOrig.x, pOrig.y);
      ctx.lineTo(pCmOld.x, pCmOld.y);
      ctx.moveTo(pOrig.x, pOrig.y);
      ctx.lineTo(pCmRot.x, pCmRot.y);
      ctx.stroke();
      ctx.restore();
      drawArrowScreen(ctx, pCmOld.x, pCmOld.y, pCmRot.x, pCmRot.y, C.wrongPair, 2.4);
      drawPill(ctx, pCmRot.x - 16, pCmRot.y - 24, `绕原点硬转甩偏 ${ch3.origin_rot_mean_err.toFixed(2)}m!`, {
        bg: "#fff1f0",
        border: "#f2c1bc",
        color: "#b42318",
      });
    }

    const titles = {
      raw: "① 原始配对点云：平移与旋转混在一起，双云质心 pm 与 cm 相距 2.40m",
      centered: "② 减去各自质心 (p_shift, c_shift)：平移干扰清零，只剩绕 (0,0) 的纯旋转！",
      aligned: "③ 绕质心旋转 +24.0° 后补回 t = pm - R·cm：16 对点一步归零重合！",
      wrong_origin: `⚠️ 反例：不减质心直接绕世界原点 (0,0) 旋转 → 长力臂把整面墙甩偏 ${ch3.origin_rot_mean_err.toFixed(2)}m！`,
    };
    drawPill(ctx, view.left + view.width / 2, view.top + 16, titles[state.mode], {
      bg: state.mode === "wrong_origin" ? "#fff1f0" : "#e6f5f2",
      border: state.mode === "wrong_origin" ? "#f2c1bc" : "#86efac",
      color: state.mode === "wrong_origin" ? "#b42318" : "#115e59",
    });
  }

  /* ---------- Chapter 4: 2x2 W & SVD Closed-Form Rotation ---------- */

  function drawSvdMatrixCard(ctx, box, ch4, curPreset) {
    ctx.save();
    roundRectPath(ctx, box.x + 6, box.y + 8, box.w - 12, box.h - 16, 15);
    ctx.fillStyle = "#f8fafc";
    ctx.fill();
    ctx.strokeStyle = "#cbd6e4";
    ctx.lineWidth = 1.2;
    ctx.stroke();

    const left = box.x + 18;
    const w = box.w - 36;
    let y = box.y + 28;

    ctx.fillStyle = C.aligned;
    ctx.font = `800 12px ${FONT}`;
    ctx.textAlign = "left";
    ctx.textBaseline = "middle";
    ctx.fillText("svd_motion_estimation 2×2 实算分解", left, y);

    const drawMat2x2 = (title, col, mData, topY, fmtDigits = 3) => {
      ctx.fillStyle = col;
      ctx.font = `750 11px ${FONT}`;
      ctx.textAlign = "left";
      ctx.fillText(title, left, topY);

      const cw = Math.floor(w / 2);
      const ch = 32;
      const my = topY + 12;
      for (let r = 0; r < 2; r++) {
        for (let c = 0; c < 2; c++) {
          ctx.fillStyle = "#ffffff";
          ctx.fillRect(left + c * cw, my + r * ch, cw, ch);
          ctx.strokeStyle = "#cbd6e4";
          ctx.lineWidth = 1;
          ctx.strokeRect(left + c * cw, my + r * ch, cw, ch);

          const v = mData[r][c];
          ctx.font = `700 11px ${MONO}`;
          ctx.fillStyle = C.ink;
          ctx.textAlign = "center";
          ctx.fillText(
            (v >= 0 ? "+" : "") + v.toFixed(fmtDigits),
            left + (c + 0.5) * cw,
            my + (r + 0.5) * ch
          );
        }
      }
      return my + 2 * ch;
    };

    y = drawMat2x2("① 互协方差 W = c_shift @ p_shiftᵀ", C.inkSoft, ch4.W, y + 24, 2);

    y += 18;
    roundRectPath(ctx, left, y, w, 52, 10);
    ctx.fillStyle = "#f5f3ff";
    ctx.fill();
    ctx.strokeStyle = "#c4b5fd";
    ctx.stroke();
    ctx.font = `750 10.5px ${MONO}`;
    ctx.fillStyle = "#5b21b6";
    ctx.textAlign = "left";
    ctx.fillText("② u, s, vh = np.linalg.svd(W)", left + 10, y + 17);
    ctx.font = `650 10px ${MONO}`;
    ctx.fillStyle = C.inkSoft;
    ctx.fillText(`奇异值 Σ = diag(${ch4.S[0].toFixed(1)}, ${ch4.S[1].toFixed(1)})`, left + 10, y + 36);

    y = drawMat2x2(
      `③ 最优旋转 R = (u @ vh)ᵀ (+${ch4.theta_opt_deg.toFixed(1)}°)`,
      "#047857",
      ch4.R_opt,
      y + 72,
      4
    );

    y += 20;
    roundRectPath(ctx, left, y, w, 52, 10);
    ctx.fillStyle = curPreset.key === "svd_opt" ? "#eaf8f1" : "#fff7ed";
    ctx.fill();
    ctx.strokeStyle = curPreset.key === "svd_opt" ? "#86efac" : "#fdba74";
    ctx.stroke();
    ctx.font = `700 10px ${MONO}`;
    ctx.fillStyle = C.ink;
    ctx.textAlign = "left";
    ctx.fillText(`当前试探 θ = ${curPreset.deg >= 0 ? "+" : ""}${curPreset.deg.toFixed(1)}°`, left + 10, y + 17);
    ctx.fillText(
      `平方误差=${curPreset.sq_cost.toFixed(2)} · tr(RW)=${curPreset.tr_rw.toFixed(1)}`,
      left + 10,
      y + 36
    );

    drawPill(
      ctx,
      box.x + box.w / 2,
      box.y + box.h - 26,
      `det(R) = +${ch4.det_R.toFixed(4)} (纯正交旋转 · 无镜像翻转)`,
      {
        bg: "#eaf8f1",
        border: "#86efac",
        color: "#065f46",
        font: `700 10px ${MONO}`,
        minX: box.x + 8,
        maxX: box.x + box.w - 8,
      }
    );
    ctx.restore();
  }

  function drawAngleBowlChart(ctx, box, ch4, curPreset) {
    const m = { left: 46, right: 14, top: 22, bottom: 24 };
    const plotX = box.x + m.left;
    const plotY = box.y + m.top;
    const plotW = box.w - m.left - m.right;
    const plotH = box.h - m.top - m.bottom;
    const yCeil = 420.0;

    ctx.save();
    ctx.fillStyle = C.inkSoft;
    ctx.font = `700 10.5px ${FONT}`;
    ctx.textAlign = "left";
    ctx.textBaseline = "bottom";
    ctx.fillText("旋转平方误差 Σ||p' - R(θ)c'||² 能量谷底曲线", plotX, plotY - 5);

    ctx.fillStyle = "#fbfdff";
    ctx.fillRect(plotX, plotY, plotW, plotH);
    ctx.strokeStyle = "#cbd6e4";
    ctx.strokeRect(plotX, plotY, plotW, plotH);

    const toX = (deg) => plotX + ((deg - -30.0) / 84.0) * plotW;
    const toY = (c) => plotY + plotH - (Math.min(yCeil, c) / yCeil) * plotH;

    ctx.strokeStyle = C.aligned;
    ctx.lineWidth = 2.3;
    ctx.beginPath();
    ch4.cost_curve.forEach(([deg, cost], i) => {
      if (i === 0) ctx.moveTo(toX(deg), toY(cost));
      else ctx.lineTo(toX(deg), toY(cost));
    });
    ctx.stroke();

    // Mark SVD global minimum (+24 deg, 0.0)
    const xOpt = toX(ch4.theta_opt_deg);
    const yOpt = toY(0.0);
    ctx.beginPath();
    ctx.arc(xOpt, yOpt, 5.2, 0, Math.PI * 2);
    ctx.fillStyle = "#047857";
    ctx.fill();
    ctx.strokeStyle = "#fff";
    ctx.lineWidth = 1.5;
    ctx.stroke();

    // Active trial marker
    const xCur = toX(curPreset.deg);
    const yCur = toY(curPreset.sq_cost);
    ctx.beginPath();
    ctx.arc(xCur, yCur, 6.4, 0, Math.PI * 2);
    ctx.fillStyle = curPreset.key === "svd_opt" ? "#047857" : C.wrongPair;
    ctx.fill();
    ctx.strokeStyle = "#fff";
    ctx.lineWidth = 1.8;
    ctx.stroke();

    ctx.fillStyle = C.muted;
    ctx.font = `500 9.5px ${MONO}`;
    ctx.textAlign = "right";
    ctx.textBaseline = "middle";
    [0, 200, 400].forEach((v) => ctx.fillText(`${v}`, plotX - 5, toY(v)));
    ctx.textAlign = "center";
    ctx.textBaseline = "top";
    [-30, 0, 24, 50].forEach((d) =>
      ctx.fillText(`${d >= 0 ? "+" : ""}${d}°`, toX(d), plotY + plotH + 4)
    );
    ctx.restore();
  }

  function drawChapter4(ctx, region, state) {
    const ch4 = DATA.chapter4_svd;
    const preset = ch4.trial_presets[state.presetIdx] || ch4.trial_presets[3];

    const leftW = Math.round(region.w * 0.56);
    const topH = Math.round(region.h * 0.65);
    const worldBox = { x: region.x, y: region.y, w: leftW, h: topH };
    const bowlBox = { x: region.x, y: region.y + topH + 2, w: leftW, h: region.h - topH - 2 };
    const cardBox = { x: region.x + leftW, y: region.y, w: region.w - leftW, h: region.h };

    const view = createWorldView(
      worldBox,
      { xMin: -12.0, xMax: 8.0, yMin: -4.8, yMax: 10.6 },
      { left: 38, right: 10, top: 14, bottom: 22 }
    );
    drawWorldGrid(ctx, view, 4, 4, 8.5);

    // Pair lines on centered clouds
    const seqIdx = ch4.p_shift.map((_, i) => i);
    drawPairLines(ctx, view, ch4.p_shift, preset.rot_pts, seqIdx, 1, preset.key === "svd_opt");
    drawPointCloud(ctx, view, ch4.p_shift, { color: C.ref, radius: 4.2 });
    drawPointCloud(ctx, view, preset.rot_pts, {
      color: preset.key === "svd_opt" ? C.aligned : C.curr,
      radius: preset.key === "svd_opt" ? 5.6 : 4.2,
      ring: preset.key === "svd_opt",
    });
    drawCentroidDiamond(ctx, view, [0, 0], C.centroid, "", { dx: 0, dy: 0 });

    drawPill(
      ctx,
      view.left + view.width / 2,
      view.top + 14,
      preset.key === "svd_opt"
        ? `SVD 一步直达谷底 (+${ch4.theta_opt_deg.toFixed(0)}°)：平方误差 = 0.000!`
        : `${preset.title} · 平方误差 = ${preset.sq_cost.toFixed(1)}`,
      {
        bg: preset.key === "svd_opt" ? "#eaf8f1" : "#fff7ed",
        border: preset.key === "svd_opt" ? "#86efac" : "#fdba74",
        color: preset.key === "svd_opt" ? "#065f46" : "#9a3412",
        minX: view.left + 6,
        maxX: view.left + view.width - 6,
      }
    );

    drawAngleBowlChart(ctx, bowlBox, ch4, preset);
    drawSvdMatrixCard(ctx, cardBox, ch4, preset);
  }

  /* ---------- Chapter 5: Multi-Step Homogeneous Matrix H Accumulation ---------- */

  function drawHomogeneousCard(ctx, box, snap) {
    ctx.save();
    roundRectPath(ctx, box.x + 4, box.y + 8, box.w - 8, box.h - 18, 14);
    ctx.fillStyle = "#f8fafc";
    ctx.fill();
    ctx.strokeStyle = "#cbd6e4";
    ctx.lineWidth = 1.2;
    ctx.stroke();

    const left = box.x + 14;
    const w = box.w - 28;
    let y = box.y + 26;

    ctx.fillStyle = C.ink;
    ctx.font = `800 11.5px ${FONT}`;
    ctx.textAlign = "left";
    ctx.textBaseline = "middle";
    ctx.fillText(`第 ${snap.iter} 轮 3×3 齐次矩阵 H`, left, y);

    const cw = Math.floor(w / 3);
    const ch = 34;
    const my = y + 18;
    for (let r = 0; r < 3; r++) {
      for (let c = 0; c < 3; c++) {
        const isRot = r < 2 && c < 2;
        const isTrans = r < 2 && c === 2;
        ctx.fillStyle = isRot
          ? "rgba(15, 118, 110, 0.14)"
          : isTrans
            ? "rgba(29, 78, 216, 0.13)"
            : "#ffffff";
        ctx.fillRect(left + c * cw, my + r * ch, cw, ch);
        ctx.strokeStyle = "#cbd6e4";
        ctx.lineWidth = 1;
        ctx.strokeRect(left + c * cw, my + r * ch, cw, ch);

        const v = snap.H[r][c];
        ctx.font = `700 10px ${MONO}`;
        ctx.fillStyle = isRot ? "#115e59" : isTrans ? "#1e40af" : C.muted;
        ctx.textAlign = "center";
        ctx.fillText(v.toFixed(3), left + (c + 0.5) * cw, my + (r + 0.5) * ch);
      }
    }

    y = my + 3 * ch + 22;
    ctx.textAlign = "left";
    ctx.font = `750 10.5px ${FONT}`;
    ctx.fillStyle = C.inkSoft;
    ctx.fillText(`当轮真实同源配对率: ${snap.match_rate_pct}%`, left, y);

    // Progress bar for match_rate_pct
    y += 12;
    roundRectPath(ctx, left, y, w, 12, 6);
    ctx.fillStyle = "#e2e8f0";
    ctx.fill();
    roundRectPath(ctx, left, y, Math.max(8, (w * snap.match_rate_pct) / 100), 12, 6);
    ctx.fillStyle = snap.match_rate_pct >= 98 ? "#047857" : C.aligned;
    ctx.fill();

    y += 28;
    ctx.font = `650 10px ${MONO}`;
    ctx.fillStyle = C.ink;
    ctx.fillText(`error  = ${snap.error.toFixed(4)} m`, left, y);
    const dStr = snap.d_error === null ? "∞ (首轮)" : `${snap.d_error.toFixed(4)} m`;
    ctx.fillText(`dError = ${dStr}`, left, y + 18);
    ctx.fillStyle = snap.d_error !== null && snap.d_error <= DATA.meta.eps ? "#047857" : C.muted;
    ctx.fillText(
      snap.d_error !== null && snap.d_error <= DATA.meta.eps
        ? "✓ dError <= 0.0001 收敛停机!"
        : `目标阈值: dError <= ${DATA.meta.eps}`,
      left,
      y + 36
    );
    ctx.restore();
  }

  function drawChapter5(ctx, region, state) {
    const ch5 = DATA.chapter5_iterations;
    const ch1 = DATA.chapter1_overview;
    const snap = ch5.snapshots[state.snapIdx] || ch5.snapshots[ch5.snapshots.length - 1];

    const topH = Math.round(region.h * 0.64);
    const leftW = Math.round(region.w * 0.62);
    const worldBox = { x: region.x, y: region.y, w: leftW, h: topH };
    const hBox = { x: region.x + leftW, y: region.y, w: region.w - leftW, h: topH };
    const botBox = { x: region.x, y: region.y + topH + 4, w: region.w, h: region.h - topH - 4 };

    const view = createWorldView(
      worldBox,
      { xMin: -10.5, xMax: 14.5, yMin: -6.6, yMax: 13.8 },
      { left: 38, right: 10, top: 14, bottom: 24 }
    );
    drawWorldGrid(ctx, view, 5, 5, 11.5);

    const ptsShow = state.snapIdx === ch5.snapshots.length - 1 ? snap.pts_after : snap.pts_before;
    drawPairLines(ctx, view, ch5.prev_pts, ptsShow, snap.indexes, 1, true);
    drawPointCloud(ctx, view, ch5.prev_pts, { color: C.ref, radius: 3.4, wallGuide: true });
    drawPointCloud(ctx, view, ptsShow, {
      color: snap.match_rate_pct >= 99.9 ? C.aligned : C.curr,
      radius: snap.match_rate_pct >= 99.9 ? 4.8 : 3.6,
      ring: snap.match_rate_pct >= 99.9,
    });

    drawPill(
      ctx,
      view.left + view.width / 2,
      view.top + 14,
      `第 ${snap.iter} / ${ch5.iterations} 轮：绿线正确配对 ${snap.match_rate_pct}% · 残差 ${snap.error.toFixed(2)}m`,
      {
        bg: snap.match_rate_pct >= 98 ? "#eaf8f1" : "#fff7ed",
        border: snap.match_rate_pct >= 98 ? "#86efac" : "#fdba74",
        color: snap.match_rate_pct >= 98 ? "#065f46" : "#9a3412",
        minX: view.left + 6,
        maxX: view.left + view.width - 6,
      }
    );

    drawHomogeneousCard(ctx, hBox, snap);
    drawDualConvergenceChart(ctx, botBox, ch1.error_series, snap.iter);
  }

  /* ---------- Chapter 6: Local Minimum Trap, Outliers & Isometric 3D ICP ---------- */

  function drawIsometric3D(ctx, region, c3d) {
    const cx = region.x + Math.round(region.w * 0.44);
    const cy = region.y + Math.round(region.h * 0.56);
    const scale = Math.min(region.w, region.h) * 0.032;

    const proj = ([x, y, z]) => ({
      x: cx + (x - y * 0.72) * scale,
      y: cy - (z * 0.92 + (x + y) * 0.28) * scale,
    });

    ctx.save();
    ctx.fillStyle = "#fbfdff";
    roundRectPath(ctx, region.x + 12, region.y + 10, region.w - 24, region.h - 20, 16);
    ctx.fill();
    ctx.strokeStyle = "#cbd6e4";
    ctx.stroke();

    // 3D wireframe floor grid
    ctx.strokeStyle = "#e6edf5";
    ctx.lineWidth = 1;
    for (let g = -6; g <= 6; g += 3) {
      const a1 = proj([g, -6, -3.5]);
      const a2 = proj([g, 6, -3.5]);
      ctx.beginPath();
      ctx.moveTo(a1.x, a1.y);
      ctx.lineTo(a2.x, a2.y);
      ctx.stroke();

      const b1 = proj([-6, g, -3.5]);
      const b2 = proj([6, g, -3.5]);
      ctx.beginPath();
      ctx.moveTo(b1.x, b1.y);
      ctx.lineTo(b2.x, b2.y);
      ctx.stroke();
    }

    // Coordinate axes at (-6, -6, -3.5)
    const o = proj([-6, -6, -3.5]);
    const axX = proj([0, -6, -3.5]);
    const axY = proj([-6, 0, -3.5]);
    const axZ = proj([-6, -6, 2.5]);
    drawArrowScreen(ctx, o.x, o.y, axX.x, axX.y, "#dc2626", 1.8);
    drawArrowScreen(ctx, o.x, o.y, axY.x, axY.y, "#047857", 1.8);
    drawArrowScreen(ctx, o.x, o.y, axZ.x, axZ.y, "#1d4ed8", 1.8);
    ctx.font = `750 10px ${MONO}`;
    ctx.fillStyle = "#dc2626";
    ctx.fillText("X", axX.x + 8, axX.y);
    ctx.fillStyle = "#047857";
    ctx.fillText("Y", axY.x - 10, axY.y - 4);
    ctx.fillStyle = "#1d4ed8";
    ctx.fillText("Z", axZ.x, axZ.y - 8);

    // Faint lines from initial 3D points to final aligned 3D points
    c3d.init_3d.forEach((pt0, i) => {
      const p0 = proj(pt0);
      const p1 = proj(c3d.final_3d[i]);
      ctx.strokeStyle = "rgba(29, 78, 216, 0.20)";
      ctx.setLineDash([3, 3]);
      ctx.lineWidth = 1.1;
      ctx.beginPath();
      ctx.moveTo(p0.x, p0.y);
      ctx.lineTo(p1.x, p1.y);
      ctx.stroke();

      ctx.setLineDash([]);
      ctx.beginPath();
      ctx.arc(p0.x, p0.y, 3.3, 0, Math.PI * 2);
      ctx.fillStyle = "rgba(29, 78, 216, 0.48)";
      ctx.fill();
    });

    // Red reference 3D points + Teal ring aligned 3D points
    c3d.prev_3d.forEach((ptRef, i) => {
      const pR = proj(ptRef);
      const pF = proj(c3d.final_3d[i]);

      ctx.beginPath();
      ctx.arc(pR.x, pR.y, 3.8, 0, Math.PI * 2);
      ctx.fillStyle = C.ref;
      ctx.fill();

      ctx.beginPath();
      ctx.arc(pF.x, pF.y, 5.4, 0, Math.PI * 2);
      ctx.strokeStyle = C.aligned;
      ctx.lineWidth = 2.0;
      ctx.stroke();
    });

    // 4x4 Homogeneous matrix card on bottom-right
    const cardW = 248;
    const cardH = 136;
    const bx = region.x + region.w - cardW - 26;
    const by = region.y + region.h - cardH - 24;
    roundRectPath(ctx, bx, by, cardW, cardH, 12);
    ctx.fillStyle = "rgba(255, 255, 255, 0.96)";
    ctx.fill();
    ctx.strokeStyle = "#cbd6e4";
    ctx.stroke();

    ctx.fillStyle = C.aligned;
    ctx.font = `750 10.5px ${FONT}`;
    ctx.textAlign = "left";
    ctx.textBaseline = "top";
    ctx.fillText("同一份代码输出 4×4 齐次矩阵 H：", bx + 10, by + 9);

    const cw = 56;
    const ch = 23;
    for (let r = 0; r < 4; r++) {
      for (let c = 0; c < 4; c++) {
        const x = bx + 12 + c * cw;
        const y = by + 31 + r * ch;
        ctx.fillStyle = r < 3 && c < 3 ? "rgba(15,118,110,0.11)" : r < 3 && c === 3 ? "rgba(29,78,216,0.11)" : "#fff";
        ctx.fillRect(x, y, cw, ch);
        ctx.strokeStyle = "#dbe3ee";
        ctx.strokeRect(x, y, cw, ch);
        ctx.font = `650 9px ${MONO}`;
        ctx.fillStyle = C.ink;
        ctx.textAlign = "center";
        ctx.textBaseline = "middle";
        ctx.fillText(c3d.H_4x4[r][c].toFixed(2), x + cw / 2, y + ch / 2);
      }
    }
    ctx.restore();

    drawPill(
      ctx,
      region.x + region.w / 2,
      region.y + 28,
      `3D 点云无缝配准 (45 点 · roll=-10°, dz=-5m)：${c3d.iters} 轮迭代误差 ${c3d.err_before.toFixed(2)}m → 0.000m!`,
      { bg: "#eaf8f1", border: "#86efac", color: "#065f46" }
    );
  }

  function drawChapter6(ctx, region, state) {
    const ch6 = DATA.chapter6_boundaries;
    const ch1 = DATA.chapter1_overview;

    if (state.caseKey === "scan_3d") {
      drawIsometric3D(ctx, region, ch6.case_3d);
      return;
    }

    const c2d = ch6.cases_2d.find((c) => c.key === state.caseKey) || ch6.cases_2d[1];
    const view = createWorldView(
      region,
      { xMin: -12.6, xMax: 14.8, yMin: -10.8, yMax: 14.2 },
      { left: 42, right: 18, top: 18, bottom: 26 }
    );
    drawWorldGrid(ctx, view, 5, 5, 12.0);

    // Faint initial cloud
    drawPointCloud(ctx, view, c2d.init_pts, {
      color: "#94a3b8",
      radius: 2.8,
      alpha: 0.42,
      outlierIndices: c2d.outlier_indices,
    });

    // Reference red corridor
    drawPointCloud(ctx, view, ch1.prev_pts, {
      color: C.ref,
      radius: 3.8,
      wallGuide: true,
    });

    // Final ICP result
    const ok = c2d.key === "good_init";
    drawPointCloud(ctx, view, c2d.final_pts, {
      color: ok ? C.aligned : C.wrongPair,
      radius: ok ? 5.2 : 4.2,
      ring: ok,
      wallGuide: !ok && c2d.outlier_indices.length === 0,
      guideColor: "rgba(194, 65, 12, 0.35)",
      outlierIndices: c2d.outlier_indices,
    });

    if (c2d.key === "outlier_bias") {
      // Draw pull arrows from outlier points to nearest wall points
      c2d.outlier_indices.forEach((idx) => {
        const ptOut = c2d.final_pts[idx];
        let bestP = ch1.prev_pts[0];
        let bestD = Infinity;
        ch1.prev_pts.forEach((rp) => {
          const d = Math.hypot(ptOut[0] - rp[0], ptOut[1] - rp[1]);
          if (d < bestD) {
            bestD = d;
            bestP = rp;
          }
        });
        const pA = view.toPt(ptOut);
        const pB = view.toPt(bestP);
        drawArrowScreen(ctx, pA.x, pA.y, pB.x, pB.y, "rgba(109, 40, 217, 0.50)", 1.5, [4, 3]);
      });
      const pCluster = view.toPt([-7.6, 0.4]);
      drawPill(ctx, pCluster.x + 28, pCluster.y, "9 颗杂波外点强拽最近墙面!", {
        bg: "#f5f3ff",
        border: "#c4b5fd",
        color: "#5b21b6",
        font: `650 9.5px ${FONT}`,
        minX: view.left + 8,
        maxX: view.left + view.width - 8,
      });
    }

    const banners = {
      good_init: `① 合理初值 (-18° 在收敛盆地内)：9 轮精准归零 · 墙面误差 0.000m`,
      large_rot_trap: `② 过大初偏 (+135° 超出收敛盆地)：南北墙十字错咬陷入局部极小 · 墙面误差 ${c2d.wall_rmse.toFixed(2)}m!`,
      outlier_bias: `③ 15% 杂波外点干扰：无门限 argmin 强行拉扯质心，整面好墙被拽偏 ${c2d.wall_rmse.toFixed(2)}m!`,
    };
    drawPill(ctx, view.left + view.width / 2, view.top + 16, banners[c2d.key], {
      bg: ok ? "#eaf8f1" : "#fff1f0",
      border: ok ? "#86efac" : "#f2c1bc",
      color: ok ? "#065f46" : "#b42318",
    });
  }

  window.IcpMatchingDraw = {
    prepareCanvas,
    drawOverview,
    drawChapter1,
    drawChapter2,
    hitTestChapter2,
    drawChapter3,
    drawChapter4,
    drawChapter5,
    drawChapter6,
  };
})();
