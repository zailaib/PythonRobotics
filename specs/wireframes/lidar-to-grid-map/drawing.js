/* Polar LiDAR fan plots, 3-state occupancy grid rasterization, Bresenham
 * integer line canvas hit-testing, Flood-Fill vs Ray-Casting comparison,
 * and 0.01m 1-cell crack leak magnifier for the LIDAR to Grid Map wireframe.
 */
(() => {
  "use strict";

  const DATA = window.GRID_MAP_WIREFRAME;
  const FONT = '"Noto Sans SC", "PingFang SC", "Microsoft YaHei", "WenQuanYi Micro Hei", system-ui, sans-serif';
  const MONO = "ui-monospace, SFMono-Regular, Menlo, Consolas, monospace";

  const C = {
    ink: "#14213d",
    inkSoft: "#475569",
    muted: "#8792a2",
    gridLine: "#e2e8f0",
    sensor: "#1d4ed8",
    ray: "#dc2626",
    freeFill: "#bbf7d0",
    freeStroke: "#16a34a",
    unkFill: "#f4f1de",
    occFill: "#b42318",
    teal: "#0f766e",
    amber: "#d97706",
    purple: "#6d28d9",
  };

  let ch3HitCells = [];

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

  function drawArrowScreen(ctx, ax, ay, bx, by, color, width = 2.1, dash = []) {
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

  /**
   * Fit a slice [rStart..rEnd) x [cStart..cEnd) of an encoded occupancy grid
   * inside `box` while preserving square cell aspect ratio!
   */
  function layoutGridBox(box, rowCount, colCount, margins = {}) {
    const m = Object.assign({ left: 28, right: 12, top: 24, bottom: 20 }, margins);
    const availW = Math.max(20, box.w - m.left - m.right);
    const availH = Math.max(20, box.h - m.top - m.bottom);
    const cell = Math.min(availW / colCount, availH / rowCount);
    const width = colCount * cell;
    const height = rowCount * cell;
    const left = box.x + m.left + (availW - width) / 2;
    const top = box.y + m.top + (availH - height) / 2;
    return {
      left,
      top,
      width,
      height,
      cell,
      rowCount,
      colCount,
      cellCenter: (rLocal, cLocal) => ({
        x: left + (cLocal + 0.5) * cell,
        y: top + (rLocal + 0.5) * cell,
      }),
    };
  }

  function renderEncodedGrid(ctx, encodedRows, box, opts = {}) {
    const rStart = opts.rStart ?? 0;
    const rEnd = opts.rEnd ?? encodedRows.length;
    const cStart = opts.cStart ?? 0;
    const cEnd = opts.cEnd ?? encodedRows[0].length;
    const view = layoutGridBox(box, rEnd - rStart, cEnd - cStart, opts.margins);

    const freeColor = opts.freeColor || C.freeFill;
    const unkColor = opts.binaryMistake ? C.freeFill : opts.unkColor || C.unkFill;
    const occColor = opts.occColor || C.occFill;

    ctx.save();
    // Fill background with unkColor first so we only fill non-unknown cells (super fast even at 300x200!)
    ctx.fillStyle = unkColor;
    ctx.fillRect(view.left, view.top, view.width, view.height);

    const cs = view.cell;
    for (let r = rStart; r < rEnd; r++) {
      const rowStr = encodedRows[r];
      const py = view.top + (r - rStart) * cs;
      let c = cStart;
      while (c < cEnd) {
        const ch = rowStr.charCodeAt(c);
        if (ch === 49) {
          // '1' -> unknown 0.5 already painted
          c++;
          continue;
        }
        // Group horizontal runs of identical state for crisp, seam-free fast rendering
        let cRun = c + 1;
        while (cRun < cEnd && rowStr.charCodeAt(cRun) === ch) cRun++;
        ctx.fillStyle = ch === 48 ? freeColor : occColor;
        ctx.fillRect(
          view.left + (c - cStart) * cs,
          py,
          (cRun - c) * cs + 0.15,
          cs + 0.15
        );
        c = cRun;
      }
    }

    if (opts.showCellLines && cs >= 4.2) {
      ctx.strokeStyle = "rgba(255, 255, 255, 0.42)";
      ctx.lineWidth = 0.6;
      ctx.beginPath();
      for (let r = 0; r <= rEnd - rStart; r++) {
        const y = view.top + r * cs;
        ctx.moveTo(view.left, y);
        ctx.lineTo(view.left + view.width, y);
      }
      for (let c = 0; c <= cEnd - cStart; c++) {
        const x = view.left + c * cs;
        ctx.moveTo(x, view.top);
        ctx.lineTo(x, view.top + view.height);
      }
      ctx.stroke();
    }

    ctx.strokeStyle = "#cbd6e4";
    ctx.lineWidth = 1.2;
    ctx.strokeRect(view.left + 0.5, view.top + 0.5, view.width - 1, view.height - 1);

    if (opts.title) {
      ctx.fillStyle = C.inkSoft;
      ctx.font = `700 11.5px ${FONT}`;
      ctx.textAlign = "center";
      ctx.textBaseline = "bottom";
      ctx.fillText(opts.title, view.left + view.width / 2, view.top - 6);
    }
    ctx.restore();
    return view;
  }

  function drawSensorMarker(ctx, x, y, r = 5.5) {
    ctx.save();
    ctx.beginPath();
    ctx.arc(x, y, r + 3, 0, Math.PI * 2);
    ctx.fillStyle = "rgba(29, 78, 216, 0.18)";
    ctx.fill();
    ctx.beginPath();
    ctx.arc(x, y, r, 0, Math.PI * 2);
    ctx.fillStyle = C.sensor;
    ctx.fill();
    ctx.lineWidth = 1.8;
    ctx.strokeStyle = "#fff";
    ctx.stroke();
    ctx.restore();
  }

  function drawPolarMeasurementBox(ctx, box, beamLimit = 154, title = "") {
    // Match repo orientation: horizontal oy in [-0.85, +0.75], vertical downward ox in [-1.10, +1.15]
    const oyMin = -0.85;
    const oyMax = 0.85;
    const oxMin = -1.12;
    const oxMax = 1.16;
    const m = { left: 32, right: 12, top: 24, bottom: 20 };
    const availW = box.w - m.left - m.right;
    const availH = box.h - m.top - m.bottom;
    const scale = Math.min(availW / (oyMax - oyMin), availH / (oxMax - oxMin));
    const w = (oyMax - oyMin) * scale;
    const h = (oxMax - oxMin) * scale;
    const left = box.x + m.left + (availW - w) / 2;
    const top = box.y + m.top + (availH - h) / 2;
    const toX = (oy) => left + (oy - oyMin) * scale;
    const toY = (ox) => top + (ox - oxMin) * scale;

    ctx.save();
    ctx.fillStyle = "#fbfdff";
    ctx.fillRect(left, top, w, h);

    // Metric grid every 0.5m
    ctx.strokeStyle = "#e6edf5";
    ctx.lineWidth = 1;
    [-0.5, 0.0, 0.5].forEach((vy) => {
      const px = toX(vy);
      ctx.beginPath();
      ctx.moveTo(px, top);
      ctx.lineTo(px, top + h);
      ctx.stroke();
    });
    [-1.0, -0.5, 0.0, 0.5, 1.0].forEach((vx) => {
      const py = toY(vx);
      ctx.beginPath();
      ctx.moveTo(left, py);
      ctx.lineTo(left + w, py);
      ctx.stroke();
    });

    ctx.strokeStyle = "#cbd6e4";
    ctx.lineWidth = 1.2;
    ctx.strokeRect(left + 0.5, top + 0.5, w - 1, h - 1);

    if (title) {
      ctx.fillStyle = C.inkSoft;
      ctx.font = `700 11.5px ${FONT}`;
      ctx.textAlign = "center";
      ctx.textBaseline = "bottom";
      ctx.fillText(title, left + w / 2, top - 6);
    }

    const cx = toX(0.0);
    const cy = toY(0.0);
    const beams = DATA.beams.slice(0, beamLimit);

    ctx.strokeStyle = "rgba(180, 35, 24, 0.42)";
    ctx.lineWidth = 1.1;
    beams.forEach((b) => {
      ctx.beginPath();
      ctx.moveTo(cx, cy);
      ctx.lineTo(toX(b.oy), toY(b.ox));
      ctx.stroke();
    });

    ctx.fillStyle = C.occFill;
    beams.forEach((b) => {
      ctx.beginPath();
      ctx.arc(toX(b.oy), toY(b.ox), 2.3, 0, Math.PI * 2);
      ctx.fill();
    });

    drawSensorMarker(ctx, cx, cy, 5.2);

    ctx.fillStyle = C.muted;
    ctx.font = `500 9.5px ${MONO}`;
    ctx.textAlign = "center";
    ctx.textBaseline = "top";
    [-0.5, 0.0, 0.5].forEach((vy) => ctx.fillText(`${vy.toFixed(1)}m`, toX(vy), top + h + 4));
    ctx.textAlign = "right";
    ctx.textBaseline = "middle";
    [-1.0, -0.5, 0.0, 0.5, 1.0].forEach((vx) => ctx.fillText(`${vx.toFixed(1)}`, left - 5, toY(vx)));
    ctx.restore();
  }

  /* ---------- Chapter Renderers ---------- */

  function drawOverview(ctx, region) {
    const halfW = region.w / 2;
    drawPolarMeasurementBox(
      ctx,
      { x: region.x + 4, y: region.y + 6, w: halfW - 6, h: region.h - 12 },
      154,
      "输入：154 束实测激光射线"
    );

    const gridView = renderEncodedGrid(
      ctx,
      DATA.default_maps.flood_fill.encoded_grid,
      { x: region.x + halfW + 2, y: region.y + 6, w: halfW - 8, h: region.h - 12 },
      {
        rStart: 0,
        rEnd: 112,
        cStart: 10,
        cEnd: 90,
        title: "输出：三态占据栅格地图",
        margins: { left: 14, right: 14, top: 24, bottom: 20 },
      }
    );
    const sPt = gridView.cellCenter(50, 50 - 10);
    drawSensorMarker(ctx, sPt.x, sPt.y, 4.8);
  }

  function drawChapter1(ctx, region, state) {
    ch3HitTargetsClear();
    const halfW = Math.round(region.w * 0.46);
    drawPolarMeasurementBox(
      ctx,
      { x: region.x + 6, y: region.y + 28, w: halfW - 8, h: region.h - 38 },
      154,
      "原始极坐标测量 (angle, dist)"
    );

    const gridBox = {
      x: region.x + halfW + 4,
      y: region.y + 28,
      w: region.w - halfW - 12,
      h: region.h - 38,
    };
    const gridView = renderEncodedGrid(
      ctx,
      DATA.default_maps.flood_fill.encoded_grid,
      gridBox,
      {
        rStart: 0,
        rEnd: 112,
        cStart: 8,
        cEnd: 92,
        binaryMistake: state.binaryMistake,
        showCellLines: true,
        title: state.binaryMistake
          ? "危险二值图：把未知盲区误当空闲 0.0！"
          : "三态占据栅格：0.0 空闲 / 0.5 未知 / 1.0 占据",
        margins: { left: 16, right: 16, top: 24, bottom: 20 },
      }
    );

    const cPt = gridView.cellCenter(50, 50 - 8);
    if (state.showRaysOnGrid) {
      ctx.save();
      ctx.beginPath();
      ctx.rect(gridView.left, gridView.top, gridView.width, gridView.height);
      ctx.clip();
      ctx.strokeStyle = "rgba(15, 118, 110, 0.22)";
      ctx.lineWidth = 1;
      DATA.beams.forEach((b, idx) => {
        if (idx % 2 !== 0) return;
        const hp = gridView.cellCenter(b.ix, b.iy - 8);
        ctx.beginPath();
        ctx.moveTo(cPt.x, cPt.y);
        ctx.lineTo(hp.x, hp.y);
        ctx.stroke();
      });
      ctx.restore();
    }

    // If binaryMistake is active, draw a dangerous path crashing straight behind the cup!
    if (state.binaryMistake) {
      const p1 = gridView.cellCenter(50, 50 - 8);
      const p2 = gridView.cellCenter(74, 56 - 8);
      const p3 = gridView.cellCenter(68, 72 - 8);
      drawArrowScreen(ctx, p1.x, p1.y, p2.x, p2.y, C.occFill, 2.6, [5, 3]);
      drawArrowScreen(ctx, p2.x, p2.y, p3.x, p3.y, C.occFill, 2.6, [5, 3]);
      drawPill(ctx, p3.x - 6, p3.y + 24, "危险！误把圆杯后盲区当空地穿入", {
        color: C.occFill,
        bg: "#fff1f0",
        border: "rgba(180,35,24,0.5)",
      });
    } else {
      const shadowPt = gridView.cellCenter(68, 75 - 8);
      drawPill(ctx, shadowPt.x - 14, shadowPt.y + 26, "圆杯背后遮挡盲区 = 0.5 (未知)", {
        color: "#854d0e",
        bg: "#fefce8",
        border: "rgba(202,138,4,0.45)",
      });
    }

    drawSensorMarker(ctx, cPt.x, cPt.y, 5.2);

    drawPill(
      ctx,
      region.x + region.w / 2,
      region.y + 16,
      state.binaryMistake
        ? "反例警示：若把未测阴影归为 0.0，规划器无法区分“确认安全”与“视线被挡”！"
        : "三态分工：穿过=0.0 空闲（绿） · 击中=1.0 占据（红） · 遮挡/墙外=0.5 未知（米黄）",
      { color: C.ink, bg: "rgba(255,255,255,0.96)" }
    );
  }

  function drawChapter2(ctx, region, state) {
    ch3HitTargetsClear();
    const beamIdx = DATA.chapter2_beams[state.beamSlot] ?? DATA.chapter2_beams[0];
    const b = DATA.beams[beamIdx];

    const leftW = Math.round(region.w * 0.56);
    const gridView = renderEncodedGrid(
      ctx,
      DATA.default_maps.ray.encoded_grid,
      { x: region.x + 12, y: region.y + 34, w: leftW - 14, h: region.h - 48 },
      {
        rStart: 0,
        rEnd: 150,
        cStart: 0,
        cEnd: 100,
        title: "完整 150 × 100 栅格矩阵 (分辨率 0.02m)",
        margins: { left: 74, right: 14, top: 24, bottom: 24 },
      }
    );

    // Axis ticks on full 150 x 100 grid
    ctx.save();
    ctx.fillStyle = C.muted;
    ctx.font = `500 9.5px ${MONO}`;
    ctx.textAlign = "right";
    ctx.textBaseline = "middle";
    [
      [0, "第 0 行 (-1m)"],
      [50, "50 (0m)"],
      [100, "100 (+1m)"],
      [149, "149 (+2m)"],
    ].forEach(([ri, txt]) => {
      ctx.fillText(txt, gridView.left - 5, gridView.top + (ri + 0.5) * gridView.cell);
    });
    ctx.textAlign = "center";
    ctx.textBaseline = "top";
    [
      [0, "第 0 列 (-1m)"],
      [50, "50(0m)"],
      [99, "99(+1m)"],
    ].forEach(([ci, txt]) => {
      ctx.fillText(txt, gridView.left + (ci + 0.5) * gridView.cell, gridView.top + gridView.height + 5);
    });
    ctx.restore();

    // Highlight selected laser ray & hit cell
    const cPt = gridView.cellCenter(50, 50);
    const hPt = gridView.cellCenter(b.ix, b.iy);
    drawArrowScreen(ctx, cPt.x, cPt.y, hPt.x, hPt.y, C.sensor, 2.5);
    drawSensorMarker(ctx, cPt.x, cPt.y, 5.2);

    ctx.save();
    ctx.strokeStyle = C.purple;
    ctx.lineWidth = 2.2;
    ctx.strokeRect(hPt.x - 6, hPt.y - 6, 12, 12);
    ctx.restore();

    // Right side: Step-by-step coordinate conversion card inside canvas
    const rx = region.x + leftW + 10;
    const rw = region.w - leftW - 24;
    const cards = [
      {
        step: "① 激光读数：方向和距离",
        formula: `第 #${b.index + 1} 束：方向 ${b.angle_deg.toFixed(1)}°`,
        val: `距离 ${b.dist.toFixed(4)} m`,
        col: C.sensor,
        bg: "#eff6ff",
      },
      {
        step: "② 沿方向走 d 米 → 横向和纵向米数",
        formula: "横向 = d · sin(θ),  纵向 = d · cos(θ)",
        val: `横向 ${b.ox >= 0 ? "+" : ""}${b.ox.toFixed(3)} m,  纵向 ${b.oy >= 0 ? "+" : ""}${b.oy.toFixed(3)} m`,
        col: C.teal,
        bg: "#e6f5f2",
      },
      {
        step: "③ 从地图左下角量起，再除以格子大小",
        formula: "先减去左下角 (-1m)，再除以 2cm",
        val: `落点：第 ${b.ix} 行，第 ${b.iy} 列`,
        col: C.purple,
        bg: "#f5f3ff",
      },
    ];

    cards.forEach((cd, idx) => {
      const cy = region.y + 68 + idx * 136;
      ctx.save();
      roundRectPath(ctx, rx, cy, rw, 108, 14);
      ctx.fillStyle = cd.bg;
      ctx.fill();
      ctx.strokeStyle = cd.col;
      ctx.lineWidth = 1.5;
      ctx.stroke();

      ctx.fillStyle = cd.col;
      ctx.font = `750 12px ${FONT}`;
      ctx.textAlign = "left";
      ctx.textBaseline = "top";
      ctx.fillText(cd.step, rx + 14, cy + 14);

      ctx.fillStyle = C.inkSoft;
      ctx.font = `500 11.5px ${MONO}`;
      ctx.fillText(cd.formula, rx + 14, cy + 42);

      ctx.fillStyle = C.ink;
      ctx.font = `750 13px ${MONO}`;
      ctx.fillText(cd.val, rx + 14, cy + 72);
      ctx.restore();

      if (idx < cards.length - 1) {
        drawArrowScreen(ctx, rx + rw / 2, cy + 112, rx + rw / 2, cy + 132, C.muted, 2.0);
      }
    });

    drawPill(
      ctx,
      region.x + region.w / 2,
      region.y + 16,
      "机器人位于 (0,0)，落在 150 × 100 地图的正中心 (50,50) 格",
      { color: C.ink, bg: "rgba(255,255,255,0.96)" }
    );
  }

  function drawChapter3(ctx, region, state) {
    const caseObj = DATA.chapter3_bresenham[state.caseKey] || DATA.chapter3_bresenham.steep;
    const tr = caseObj.trace;
    const revealed = state.pickedId !== null;
    const shownCount = revealed ? state.stepShown : caseObj.predict_after_step + 1;

    // 13 x 13 integer lattice: x horizontal [0..12], y vertical upward [0..12] for intuitive math axes!
    const N = 13;
    const m = { left: 46, right: 24, top: 44, bottom: 34 };
    const availW = region.w - m.left - m.right;
    const availH = region.h - m.top - m.bottom;
    const cell = Math.min(availW / N, availH / N);
    const plotW = N * cell;
    const plotH = N * cell;
    const left = region.x + m.left + (availW - plotW) / 2;
    const top = region.y + m.top + (availH - plotH) / 2;

    const cellBox = (gx, gy) => ({
      x: left + gx * cell,
      y: top + (N - 1 - gy) * cell,
      cx: left + (gx + 0.5) * cell,
      cy: top + (N - 1 - gy + 0.5) * cell,
    });

    ctx.save();
    // Base unknown 0.5 cream cells
    ctx.fillStyle = C.unkFill;
    ctx.fillRect(left, top, plotW, plotH);

    // Highlight already-traversed Bresenham free cells (0.0)
    for (let i = 0; i < Math.min(shownCount, tr.steps.length); i++) {
      const [gx, gy] = tr.steps[i].cell;
      const cb = cellBox(gx, gy);
      ctx.fillStyle = C.freeFill;
      ctx.fillRect(cb.x + 1, cb.y + 1, cell - 2, cell - 2);

      // Show integer error badge inside each revealed cell
      ctx.fillStyle = "#14532d";
      ctx.font = `700 9.5px ${MONO}`;
      ctx.textAlign = "center";
      ctx.textBaseline = "middle";
      ctx.fillText(`e=${tr.steps[i].err_after_sub}`, cb.cx, i === 0 ? cb.cy + 9 : cb.cy);
    }

    // If revealed & at final step & showInflation is on, paint the 2x2 occupied block!
    if (revealed && shownCount >= tr.steps.length) {
      const [ex, ey] = tr.end;
      const infCells = state.showInflation
        ? [
            [ex, ey],
            [ex + 1, ey],
            [ex, ey + 1],
            [ex + 1, ey + 1],
          ]
        : [[ex, ey]];
      infCells.forEach(([ox, oy], idx) => {
        if (ox >= N || oy >= N) return;
        const cb = cellBox(ox, oy);
        ctx.fillStyle = idx === 0 ? C.occFill : "rgba(180, 35, 24, 0.72)";
        ctx.fillRect(cb.x + 1, cb.y + 1, cell - 2, cell - 2);
        ctx.fillStyle = "#ffffff";
        ctx.font = `750 10px ${MONO}`;
        ctx.textAlign = "center";
        ctx.textBaseline = "middle";
        ctx.fillText(idx === 0 ? "1.0" : "+膨胀", cb.cx, cb.cy);
      });
    }

    // Grid lines & integer labels
    ctx.strokeStyle = "#cbd5e1";
    ctx.lineWidth = 1;
    for (let k = 0; k <= N; k++) {
      ctx.beginPath();
      ctx.moveTo(left + k * cell, top);
      ctx.lineTo(left + k * cell, top + plotH);
      ctx.stroke();

      ctx.beginPath();
      ctx.moveTo(left, top + k * cell);
      ctx.lineTo(left + plotW, top + k * cell);
      ctx.stroke();
    }

    ctx.fillStyle = C.muted;
    ctx.font = `600 10.5px ${MONO}`;
    for (let k = 0; k < N; k++) {
      ctx.textAlign = "center";
      ctx.textBaseline = "top";
      ctx.fillText(`${k}`, left + (k + 0.5) * cell, top + plotH + 6);
      ctx.textAlign = "right";
      ctx.textBaseline = "middle";
      ctx.fillText(`${k}`, left - 7, top + (N - 1 - k + 0.5) * cell);
    }

    // Ideal continuous geometric laser line from start center to end center
    const sBox = cellBox(tr.start[0], tr.start[1]);
    const eBox = cellBox(tr.end[0], tr.end[1]);
    ctx.strokeStyle = C.sensor;
    ctx.lineWidth = 2.2;
    ctx.setLineDash([6, 4]);
    ctx.beginPath();
    ctx.moveTo(sBox.cx, sBox.cy);
    ctx.lineTo(eBox.cx, eBox.cy);
    ctx.stroke();
    ctx.setLineDash([]);

    drawSensorMarker(ctx, sBox.cx, sBox.cy - (cell > 30 ? 6 : 0), 5.0);

    // Interactive clickable candidate cells when not yet revealed!
    ch3HitCells = [];
    if (!revealed) {
      caseObj.candidates.forEach((cand) => {
        const cb = cellBox(cand.cell[0], cand.cell[1]);
        ch3HitCells.push({ id: cand.id, x: cb.x, y: cb.y, w: cell, h: cell });

        ctx.fillStyle = "rgba(109, 40, 217, 0.16)";
        ctx.fillRect(cb.x + 2, cb.y + 2, cell - 4, cell - 4);
        ctx.strokeStyle = C.purple;
        ctx.lineWidth = 2.4;
        ctx.strokeRect(cb.x + 2, cb.y + 2, cell - 4, cell - 4);

        ctx.fillStyle = C.purple;
        ctx.font = `750 10.5px ${MONO}`;
        ctx.textAlign = "center";
        ctx.textBaseline = "middle";
        ctx.fillText(`(${cand.cell[0]},${cand.cell[1]})`, cb.cx, cb.cy - 5);
        ctx.font = `650 9.5px ${FONT}`;
        ctx.fillText("点我", cb.cx, cb.cy + 8);
      });
    }
    ctx.restore();

    const banner = !revealed
      ? `点击紫色候选格预测：走完 (${tr.steps[1].cell[0]}, ${tr.steps[1].cell[1]}) 误差跌至 ${tr.steps[1].err_after_sub} < 0 后，下一步点亮哪格？`
      : `Bresenham 第 ${shownCount} / ${tr.steps.length} 步：纯整数加减追踪斜线${state.showInflation && shownCount >= tr.steps.length ? " + 终点 2×2 占据膨胀" : ""}`;
    drawPill(ctx, region.x + region.w / 2, region.y + 18, banner, {
      color: C.ink,
      bg: "rgba(255,255,255,0.96)",
    });
  }

  function drawChapter4(ctx, region, state) {
    ch3HitTargetsClear();
    const dm = DATA.default_maps;
    const halfW = region.w / 2;

    const leftView = renderEncodedGrid(
      ctx,
      dm.ray.encoded_grid,
      { x: region.x + 6, y: region.y + 30, w: halfW - 10, h: region.h - 40 },
      {
        rStart: 0,
        rEnd: 112,
        cStart: 8,
        cEnd: 92,
        showCellLines: true,
        title: `① 一束一束画（空闲 ${dm.ray.meta.free_cells} 格 · 留细缝）`,
        margins: { left: 14, right: 10, top: 24, bottom: 18 },
      }
    );

    const rightView = renderEncodedGrid(
      ctx,
      dm.flood_fill.encoded_grid,
      { x: region.x + halfW + 4, y: region.y + 30, w: halfW - 10, h: region.h - 40 },
      {
        rStart: 0,
        rEnd: 112,
        cStart: 8,
        cEnd: 92,
        showCellLines: true,
        title: `② 先围一圈再填里面（空闲 ${dm.flood_fill.meta.free_cells} 格 · 无细缝）`,
        margins: { left: 10, right: 14, top: 24, bottom: 18 },
      }
    );

    if (state.showDiffHighlight) {
      ctx.save();
      ctx.fillStyle = "rgba(109, 40, 217, 0.72)";
      dm.sliver_holes.forEach(([r, c]) => {
        if (r < 0 || r >= 112 || c < 8 || c >= 92) return;
        ctx.fillRect(
          leftView.left + (c - 8) * leftView.cell,
          leftView.top + r * leftView.cell,
          leftView.cell,
          leftView.cell
        );
      });
      ctx.restore();
    }

    const sL = leftView.cellCenter(50, 50 - 8);
    const sR = rightView.cellCenter(50, 50 - 8);
    drawSensorMarker(ctx, sL.x, sL.y, 4.8);
    drawSensorMarker(ctx, sR.x, sR.y, 4.8);

    drawPill(
      ctx,
      region.x + region.w / 2,
      region.y + 16,
      state.showDiffHighlight
        ? `紫色标出全部 ${dm.sliver_hole_count} 个远端轮辐条纹空洞（r·Δθ > 2cm 格宽导致射线分叉漏格）`
        : `同为 0.02m 分辨率：轮廓泛洪一口气补齐了远端散开的 ${dm.sliver_hole_count} 个未知细条！`,
      { color: state.showDiffHighlight ? C.purple : C.ink, bg: "rgba(255,255,255,0.96)" }
    );
  }

  function drawChapter5(ctx, region, state) {
    ch3HitTargetsClear();
    const prog = DATA.chapter5_progressive;
    const snap = prog.snapshots[String(state.beamCount)] || prog.snapshots["154"];
    const topH = Math.round(region.h * 0.62);

    // Top-left: progressive 150x100 room view
    const leftW = Math.round(region.w * 0.52);
    const mainView = renderEncodedGrid(
      ctx,
      snap.encoded_grid,
      { x: region.x + 8, y: region.y + 34, w: leftW - 10, h: topH - 36 },
      {
        rStart: 0,
        rEnd: 112,
        cStart: 8,
        cEnd: 92,
        title: `前 ${snap.beam_count} / 154 束实时地图`,
        margins: { left: 16, right: 10, top: 22, bottom: 10 },
      }
    );
    const cMain = mainView.cellCenter(50, 50 - 8);
    const lastBeam = DATA.beams[snap.beam_count - 1];
    const hMain = mainView.cellCenter(lastBeam.ix, lastBeam.iy - 8);
    drawArrowScreen(ctx, cMain.x, cMain.y, hMain.x, hMain.y, C.sensor, 2.0);
    drawSensorMarker(ctx, cMain.x, cMain.y, 4.6);

    // Top-right: Magnifier on Dice + Cup + Slit (rows 46..84, cols 48..84)
    const zoomView = renderEncodedGrid(
      ctx,
      snap.encoded_grid,
      { x: region.x + leftW + 4, y: region.y + 34, w: region.w - leftW - 14, h: topH - 36 },
      {
        rStart: 46,
        rEnd: 84,
        cStart: 48,
        cEnd: 84,
        showCellLines: true,
        title: "局部放大：小骰子、圆杯窄缝与 2×2 膨胀",
        margins: { left: 10, right: 14, top: 22, bottom: 10 },
      }
    );
    const cZoom = zoomView.cellCenter(50 - 46, 50 - 48);
    if (snap.beam_count >= 18) {
      const b18 = DATA.beams[17]; // index 17 is 18th beam!
      const h18 = zoomView.cellCenter(b18.ix - 46, b18.iy - 48);
      drawArrowScreen(ctx, cZoom.x, cZoom.y, h18.x, h18.y, C.teal, 1.9, [4, 3]);
    }
    drawSensorMarker(ctx, cZoom.x, cZoom.y, 5.0);

    drawPill(
      ctx,
      region.x + region.w / 2,
      region.y + 15,
      `扫描进度 ${snap.beam_count}/154 束：已探明空闲 ${snap.free_cells} 格 · 占据 ${snap.occupied_cells} 格 · 剩余未知 ${snap.unknown_cells} 格`,
      { color: C.ink, bg: "rgba(255,255,255,0.96)" }
    );

    // Bottom pane: Cumulative Free & Occupied Cell Growth Chart
    const botBox = {
      x: region.x + 48,
      y: region.y + topH + 22,
      w: region.w - 68,
      h: region.h - topH - 44,
    };
    const yMax = 3100;
    const toX = (cnt) => botBox.x + ((cnt - 1) / 153) * botBox.w;
    const toY = (v) => botBox.y + ((yMax - v) / yMax) * botBox.h;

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
    ctx.fillText("随激光束累加探明的空闲格数 (绿) 与占据格数 (红)", botBox.x + 2, botBox.y - 6);

    ctx.fillStyle = C.muted;
    ctx.font = `500 9.8px ${MONO}`;
    ctx.textAlign = "right";
    ctx.textBaseline = "middle";
    [3000, 1500, 0].forEach((vv) => ctx.fillText(`${vv}`, botBox.x - 6, toY(vv)));
    ctx.textAlign = "center";
    ctx.textBaseline = "top";
    [1, 35, 75, 115, 154].forEach((bc) => ctx.fillText(`第${bc}束`, toX(bc), botBox.y + botBox.h + 4));

    ctx.beginPath();
    ctx.rect(botBox.x, botBox.y, botBox.w, botBox.h);
    ctx.clip();

    // Free curve
    ctx.beginPath();
    prog.growth_series.forEach(([bc, fc], i) => {
      if ( i === 0 ) ctx.moveTo(toX(bc), toY(fc));
      else ctx.lineTo(toX(bc), toY(fc));
    });
    ctx.strokeStyle = C.freeStroke;
    ctx.lineWidth = 2.3;
    ctx.stroke();

    // Occupied curve
    ctx.beginPath();
    prog.growth_series.forEach(([bc, , oc], i) => {
      if ( i === 0 ) ctx.moveTo(toX(bc), toY(oc));
      else ctx.lineTo(toX(bc), toY(oc));
    });
    ctx.strokeStyle = C.occFill;
    ctx.lineWidth = 2.1;
    ctx.stroke();

    // Playhead
    const px = toX(snap.beam_count);
    ctx.strokeStyle = C.sensor;
    ctx.lineWidth = 1.6;
    ctx.beginPath();
    ctx.moveTo(px, botBox.y);
    ctx.lineTo(px, botBox.y + botBox.h);
    ctx.stroke();
    ctx.restore();
  }

  function drawChapter55(ctx, region, state) {
    ch3HitTargetsClear();
    const byReso = DATA.chapter6_experiments.by_reso;
    const selected =
      byReso.find((item) => item.key === state.resoKey55) ||
      byReso.find((item) => item.key === "res_002") ||
      byReso[0];
    const summary = selected.meta;
    const left = {
      x: region.x + region.w * 0.04,
      y: region.y + 46,
      w: region.w * 0.41,
      h: region.h - 78,
    };
    const right = {
      x: region.x + region.w * 0.49,
      y: region.y + 46,
      w: region.w * 0.47,
      h: region.h - 78,
    };
    const cellCm = Math.round(summary.reso * 100);

    ctx.save();
    ctx.fillStyle = C.ink;
    ctx.font = `750 14px ${FONT}`;
    ctx.textAlign = "left";
    ctx.textBaseline = "top";
    ctx.fillText("分辨率：一格多宽", left.x, region.y + 17);
    ctx.fillStyle = C.muted;
    ctx.font = `500 11px ${FONT}`;
    ctx.fillText("不是网格数量；网格数量 = 横向格数 × 纵向格数", left.x, region.y + 37);

    const view = layoutGridBox(
      { x: left.x, y: left.y + 18, w: left.w, h: left.h - 28 },
      summary.xw,
      summary.yw,
      { left: 8, right: 8, top: 8, bottom: 30 }
    );
    ctx.fillStyle = "#fffdf4";
    ctx.fillRect(view.left, view.top, view.width, view.height);
    ctx.strokeStyle = summary.reso <= 0.01 ? "rgba(22, 163, 74, 0.34)" : "rgba(31, 141, 130, 0.28)";
    ctx.lineWidth = summary.reso <= 0.01 ? 0.55 : 0.7;
    for (let r = 0; r <= summary.xw; r += 1) {
      const y = view.top + r * view.cell;
      ctx.beginPath();
      ctx.moveTo(view.left, y);
      ctx.lineTo(view.left + view.width, y);
      ctx.stroke();
    }
    for (let c = 0; c <= summary.yw; c += 1) {
      const x = view.left + c * view.cell;
      ctx.beginPath();
      ctx.moveTo(x, view.top);
      ctx.lineTo(x, view.top + view.height);
      ctx.stroke();
    }
    ctx.strokeStyle = C.freeStroke;
    ctx.lineWidth = 1.6;
    ctx.strokeRect(view.left, view.top, view.width, view.height);
    ctx.fillStyle = C.inkSoft;
    ctx.font = `600 11px ${MONO}`;
    ctx.textAlign = "center";
    ctx.textBaseline = "top";
    ctx.fillText(
      `3m × 2m · 每格 ${cellCm}cm · ${summary.xw}×${summary.yw} = ${summary.total_cells.toLocaleString()} 格`,
      left.x + left.w / 2,
      left.y + left.h - 10
    );

    ctx.fillStyle = C.ink;
    ctx.font = `750 14px ${FONT}`;
    ctx.textAlign = "left";
    ctx.textBaseline = "top";
    ctx.fillText("角密度：相邻两束的夹角", right.x, region.y + 17);
    ctx.fillStyle = C.muted;
    ctx.font = `500 11px ${FONT}`;
    ctx.fillText("每束光有自己的方向角；角密度看 θ 与下一束 θ 的差", right.x, region.y + 37);

    const cx = right.x + right.w / 2;
    const cy = right.y + right.h / 2 + 2;
    const scale = Math.min(right.w, right.h) * 0.4 / 1.15;
    const beams = DATA.beams;
    const pairA = beams[31];
    const pairB = beams[32];
    const rad = (deg) => (deg * Math.PI) / 180;

    ctx.strokeStyle = "rgba(220, 38, 38, 0.16)";
    ctx.lineWidth = 0.8;
    beams.forEach((beam) => {
      const angle = rad(beam.angle_deg);
      ctx.beginPath();
      ctx.moveTo(cx, cy);
      ctx.lineTo(cx + Math.cos(angle) * beam.dist * scale, cy + Math.sin(angle) * beam.dist * scale);
      ctx.stroke();
    });
    ctx.strokeStyle = "rgba(100, 116, 139, 0.55)";
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.moveTo(cx - 28, cy);
    ctx.lineTo(cx + 28, cy);
    ctx.moveTo(cx, cy - 28);
    ctx.lineTo(cx, cy + 28);
    ctx.stroke();

    [pairA, pairB].forEach((beam, index) => {
      const angle = rad(beam.angle_deg);
      const x = cx + Math.cos(angle) * beam.dist * scale;
      const y = cy + Math.sin(angle) * beam.dist * scale;
      ctx.strokeStyle = C.purple;
      ctx.lineWidth = 2.6;
      ctx.beginPath();
      ctx.moveTo(cx, cy);
      ctx.lineTo(x, y);
      ctx.stroke();
      ctx.fillStyle = C.purple;
      ctx.beginPath();
      ctx.arc(x, y, 4, 0, Math.PI * 2);
      ctx.fill();
    });

    [0.2, 1.0].forEach((range, index) => {
      const radius = range * scale;
      ctx.strokeStyle = C.amber;
      ctx.lineWidth = 1.8;
      ctx.beginPath();
      ctx.arc(cx, cy, radius, rad(pairA.angle_deg), rad(pairB.angle_deg));
      ctx.stroke();
      const mid = rad((pairA.angle_deg + pairB.angle_deg) / 2);
      ctx.fillStyle = C.amber;
      ctx.font = `650 10px ${MONO}`;
      ctx.textAlign = "left";
      ctx.textBaseline = "middle";
      ctx.fillText(
        index === 0 ? "0.2m → 约0.8cm" : "1m → 约4cm",
        cx + Math.cos(mid) * radius + 7,
        cy + Math.sin(mid) * radius
      );
    });
    ctx.fillStyle = C.sensor;
    ctx.beginPath();
    ctx.arc(cx, cy, 5, 0, Math.PI * 2);
    ctx.fill();
    ctx.fillStyle = C.inkSoft;
    ctx.font = `600 10.5px ${FONT}`;
    ctx.textAlign = "left";
    ctx.textBaseline = "top";
    ctx.fillText("154 束平均相邻夹角 ≈ 2.34°", right.x + 2, right.y + right.h - 13);
    ctx.restore();
  }

  function drawChapter6(ctx, region, state) {
    ch3HitTargetsClear();
    const exps = DATA.chapter6_experiments;

    if (state.expGroup === "leak" && state.prediction !== null) {
      // Side-by-side: Left = selected FF map (full 300x200 or 150x100), Right = 15x15 Crack Magnifier around (99, 153)!
      const item =
        exps.by_ff_leak.find((x) => x.key === state.leakKey) || exps.by_ff_leak[1];
      const halfW = Math.round(region.w * 0.51);

      renderEncodedGrid(
        ctx,
        item.encoded_grid,
        { x: region.x + 8, y: region.y + 30, w: halfW - 12, h: region.h - 42 },
        {
          title: item.label,
          margins: { left: 16, right: 12, top: 24, bottom: 18 },
        }
      );

      // Right side: 13x13 Magnifier around row 99, col 153 of the 0.01m Flood-Fill grid!
      const leakItem = exps.by_ff_leak[1];
      const magView = renderEncodedGrid(
        ctx,
        leakItem.encoded_grid,
        { x: region.x + halfW + 4, y: region.y + 30, w: region.w - halfW - 14, h: region.h - 42 },
        {
          rStart: 93,
          rEnd: 106,
          cStart: 147,
          cEnd: 160,
          showCellLines: true,
          title: "0.01m 决堤口像素放大镜：行 [93..105], 列 [147..159]",
          margins: { left: 14, right: 16, top: 24, bottom: 18 },
        }
      );

      // Highlight Beam #154 (98,153), Crack (99,153), and Beam #1 (100,153)!
      const pLast = magView.cellCenter(98 - 93, 153 - 147);
      const pCrack = magView.cellCenter(99 - 93, 153 - 147);
      const pFirst = magView.cellCenter(100 - 93, 153 - 147);

      ctx.save();
      ctx.strokeStyle = C.purple;
      ctx.lineWidth = 2.8;
      ctx.strokeRect(
        pCrack.x - magView.cell / 2,
        pCrack.y - magView.cell / 2,
        magView.cell,
        magView.cell
      );
      ctx.restore();

      drawArrowScreen(
        ctx,
        pCrack.x - magView.cell * 2.3,
        pCrack.y,
        pCrack.x + magView.cell * 2.5,
        pCrack.y,
        C.sensor,
        2.6
      );
      drawPill(ctx, pLast.x - 62, pLast.y - 22, "末束 #154 (98,153)", { color: C.occFill });
      drawPill(ctx, pFirst.x - 58, pFirst.y + 24, "首束 #1 (100,153)", { color: C.occFill });
      drawPill(ctx, pCrack.x + 68, pCrack.y - 26, "1cm 未闭合裂缝 (99,153)！", {
        color: C.purple,
        bg: "#f5f3ff",
        border: "rgba(109,40,217,0.55)",
      });

      drawPill(
        ctx,
        region.x + region.w / 2,
        region.y + 16,
        "0.01m 决堤真相：首尾两束没有接上，填充从一格宽的缺口漏出，淹没整张图！",
        { color: C.occFill, bg: "#fff1f0", border: "rgba(180,35,24,0.45)" }
      );
      return;
    }

    // Resolution experiment view: Top 62% shows selected resolution grid, Bottom 38% compares quadratic cell count!
    const revealed = state.prediction !== null;
    const curItem = revealed
      ? exps.by_reso.find((x) => x.key === state.resoKey) || exps.by_reso[3]
      : exps.by_reso[2];

    const topH = Math.round(region.h * 0.62);
    const meta = curItem.meta;
    const rCropEnd = Math.round(meta.xw * (112 / 150));
    const cCropStart = Math.round(meta.yw * (8 / 100));
    const cCropEnd = Math.round(meta.yw * (92 / 100));

    const gView = renderEncodedGrid(
      ctx,
      curItem.encoded_grid,
      { x: region.x + 16, y: region.y + 34, w: region.w - 32, h: topH - 36 },
      {
        rStart: 0,
        rEnd: rCropEnd,
        cStart: cCropStart,
        cEnd: cCropEnd,
        showCellLines: meta.reso >= 0.02,
        title: `${curItem.label} · 矩阵规模 ${meta.xw} × ${meta.yw} = ${meta.total_cells.toLocaleString()} 格`,
        margins: { left: 20, right: 20, top: 22, bottom: 10 },
      }
    );
    const sPt = gView.cellCenter(meta.center[0], meta.center[1] - cCropStart);
    drawSensorMarker(ctx, sPt.x, sPt.y, 4.8);

    drawPill(
      ctx,
      region.x + region.w / 2,
      region.y + 15,
      `${curItem.label}：${curItem.sub}`,
      { color: C.ink, bg: "rgba(255,255,255,0.96)" }
    );

    // Bottom bar chart: Quadratic cell explosion (600 -> 2,400 -> 15,000 -> 60,000)
    const botBox = {
      x: region.x + 56,
      y: region.y + topH + 22,
      w: region.w - 84,
      h: region.h - topH - 42,
    };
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
    ctx.fillText("二维栅格总单元数对比（分辨率每缩细一半，内存与遍历开销翻 4 倍！）", botBox.x + 2, botBox.y - 6);

    const maxCells = 65000;
    const slotW = botBox.w / exps.by_reso.length;
    exps.by_reso.forEach((item, idx) => {
      const isCur = item.key === curItem.key;
      const bh = Math.max(6, (item.meta.total_cells / maxCells) * (botBox.h - 28));
      const bx = botBox.x + idx * slotW + slotW * 0.22;
      const bw = slotW * 0.56;
      const by = botBox.y + botBox.h - bh - 2;

      ctx.fillStyle = isCur ? C.teal : "#cbd5e1";
      roundRectPath(ctx, bx, by, bw, bh, 5);
      ctx.fill();

      ctx.fillStyle = isCur ? C.teal : C.inkSoft;
      ctx.font = `700 10.5px ${MONO}`;
      ctx.textAlign = "center";
      ctx.textBaseline = "bottom";
      ctx.fillText(`${item.meta.total_cells.toLocaleString()}格`, bx + bw / 2, by - 3);

      ctx.fillStyle = C.muted;
      ctx.font = `600 10px ${MONO}`;
      ctx.textBaseline = "top";
      ctx.fillText(`${item.meta.reso.toFixed(2)}m`, bx + bw / 2, botBox.y + botBox.h + 5);
    });
    ctx.restore();
  }

  function ch3HitTargetsClear() {
    ch3HitCells = [];
  }

  function hitTestChapter3(clientX, clientY, canvas) {
    const rect = canvas.getBoundingClientRect();
    const x = clientX - rect.left;
    const y = clientY - rect.top;
    for (const c of ch3HitCells) {
      if (x >= c.x && x <= c.x + c.w && y >= c.y && y <= c.y + c.h) {
        return c.id;
      }
    }
    return null;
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

  window.GridMapDraw = {
    C,
    prepareCanvas,
    drawOverview,
    drawChapter1,
    drawChapter2,
    drawChapter3,
    drawChapter4,
    drawChapter5,
    drawChapter55,
    drawChapter6,
    hitTestChapter3,
  };
})();
