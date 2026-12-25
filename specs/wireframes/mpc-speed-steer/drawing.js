/* Custom Canvas 2D visualizations for MPC Speed & Steering Control (`mpc_speed_steer_basics`):
 * - Hero: Full forward + switchback reverse course (`get_switch_back_course`) + 4.5m×2.0m car
 * - Ch1: T=5 horizon reference beads `xref` + `smooth_yaw` vs `raw cyaw` (-356.4° cliff!)
 * - Ch2: Affine Taylor `Az + Bu + C` vs missing `+C` (7.86m drift!) + MAX_ITER=3 SQP convergence
 * - Ch3: Direct canvas hit-test on 4 candidate 5-step plans (hard constraint veto vs QP optimum)
 * - Ch4: Coupled [a, delta] switchback braking & automatic reverse steering sign flip B[3,1]
 * - Ch5: 69.2s closed-loop receding-horizon run + synchronized v(t) & delta(t) strip
 * - Ch6: T / Rd experiments & Lesson 16 25km/h Hairpin Duel (LQR 6.76m blowout vs MPC 22.1cm!)
 */
(() => {
  "use strict";

  const DATA = window.MPC_SPEED_STEER_WIREFRAME;
  const FONT =
    '"Noto Sans SC", "PingFang SC", "Microsoft YaHei", "WenQuanYi Micro Hei", system-ui, sans-serif';
  const MONO = "ui-monospace, SFMono-Regular, Menlo, Consolas, monospace";

  const C = {
    ink: "#14213d",
    inkSoft: "#475569",
    muted: "#8692a4",
    grid: "#e7eef6",
    fwd: "#dc2626",
    rev: "#7c3aed",
    best: "#0f766e",
    xref: "#10b981",
    pred: "#0284c7",
    amber: "#d97706",
    warn: "#c2410c",
    red: "#b42318",
    green: "#047857",
  };

  let ch3HitTargets = [];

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

  function drawWorldGrid(ctx, view, stepX = 10, stepY = 10) {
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

  function drawArrowScreen(ctx, ax, ay, bx, by, color, width = 2.2) {
    const angle = Math.atan2(by - ay, bx - ax);
    const len = Math.hypot(bx - ax, by - ay);
    if (len < 3) return;
    ctx.save();
    ctx.strokeStyle = color;
    ctx.fillStyle = color;
    ctx.lineWidth = width;
    ctx.beginPath();
    ctx.moveTo(ax, ay);
    ctx.lineTo(bx, by);
    ctx.stroke();

    const head = Math.min(8.4, len * 0.44);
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

  function drawPassengerCar(ctx, view, pose, steerRad, scaleBoost = 1.0, opts = {}) {
    const p = view.toPt([pose[0], pose[1]]);
    const s = view.scale * scaleBoost;
    const wbPx = Math.max(15, 2.5 * s);
    const backPx = Math.max(6, 1.0 * s);
    const lenPx = Math.max(27, 4.5 * s);
    const widPx = Math.max(12, 2.0 * s);

    ctx.save();
    ctx.translate(p.x, p.y);
    ctx.rotate(-pose[2]);

    roundRectPath(ctx, -backPx, -widPx / 2, lenPx, widPx, 5);
    ctx.fillStyle = opts.fill || "rgba(15, 118, 110, 0.18)";
    ctx.fill();
    ctx.strokeStyle = opts.stroke || C.best;
    ctx.lineWidth = 1.9;
    ctx.stroke();

    // Windshield cue near front
    ctx.fillStyle = "rgba(15, 118, 110, 0.25)";
    ctx.fillRect(wbPx * 0.55, -widPx * 0.34, wbPx * 0.32, widPx * 0.68);

    const wLen = Math.max(6.5, wbPx * 0.3);
    const wWid = Math.max(2.8, widPx * 0.18);
    ctx.fillStyle = "#1e293b";
    ctx.fillRect(-wLen / 2, -widPx / 2 - wWid * 0.45, wLen, wWid);
    ctx.fillRect(-wLen / 2, widPx / 2 - wWid * 0.55, wLen, wWid);

    [-widPx / 2, widPx / 2].forEach((wy) => {
      ctx.save();
      ctx.translate(wbPx, wy);
      ctx.rotate(-steerRad);
      ctx.fillStyle = "#0f172a";
      ctx.fillRect(-wLen / 2, -wWid / 2, wLen, wWid);
      ctx.restore();
    });

    ctx.beginPath();
    ctx.arc(0, 0, 3.0, 0, Math.PI * 2);
    ctx.fillStyle = opts.stroke || C.best;
    ctx.fill();

    ctx.restore();
  }

  function drawHorizonBeads(ctx, view, pts, color, radius = 4.2, showIndex = false) {
    ctx.save();
    ctx.beginPath();
    ctx.rect(view.left, view.top, view.width, view.height);
    ctx.clip();

    pts.forEach((pt, i) => {
      const p = view.toPt(pt);
      ctx.beginPath();
      ctx.arc(p.x, p.y, radius, 0, Math.PI * 2);
      ctx.fillStyle = color;
      ctx.fill();
      ctx.strokeStyle = "#ffffff";
      ctx.lineWidth = 1.4;
      ctx.stroke();

      if (showIndex) {
        ctx.fillStyle = color;
        ctx.font = `750 10px ${MONO}`;
        ctx.textAlign = "center";
        ctx.textBaseline = "bottom";
        ctx.fillText(`t=${i}`, p.x, p.y - radius - 3);
      }
    });
    ctx.restore();
  }

  /* ---------- Hero Canvas ---------- */

  function drawHero(ctx, region) {
    const view = createWorldView(
      region,
      { xMin: -4.0, xMax: 41.0, yMin: -4.0, yMax: 38.5 },
      { left: 36, right: 14, top: 14, bottom: 22 }
    );
    drawWorldGrid(ctx, view, 10, 10);

    drawPolylineWorld(ctx, view, DATA.meta.course_fwd, {
      color: C.fwd,
      width: 2.0,
      dash: [6, 4],
    });
    drawPolylineWorld(ctx, view, DATA.meta.course_rev, {
      color: C.rev,
      width: 2.0,
      dash: [5, 4],
    });
    drawPolylineWorld(ctx, view, DATA.chapter5_closed_loop.full_trace, {
      color: C.best,
      width: 3.1,
      halo: true,
    });

    // Cusp marker at (35, 20) & Origin Goal (0, 0)
    const pCusp = view.toPt([35.0, 20.0]);
    const pOrigin = view.toPt([0.0, 0.0]);
    ctx.save();
    ctx.beginPath();
    ctx.arc(pCusp.x, pCusp.y, 6, 0, Math.PI * 2);
    ctx.fillStyle = C.amber;
    ctx.fill();
    ctx.strokeStyle = "#fff";
    ctx.lineWidth = 1.8;
    ctx.stroke();

    ctx.beginPath();
    ctx.arc(pOrigin.x, pOrigin.y, 6, 0, Math.PI * 2);
    ctx.fillStyle = C.best;
    ctx.fill();
    ctx.stroke();
    ctx.restore();

    drawPill(ctx, pCusp.x - 42, pCusp.y + 20, "折返尖点 (35,20)：满刹换倒挡!", {
      bg: "#fffbeb",
      border: "#f59e0b",
      color: "#92400e",
      font: `700 10px ${FONT}`,
      minX: view.left + 6,
      maxX: view.left + view.width - 6,
    });

    drawPill(ctx, pOrigin.x + 56, pOrigin.y + 16, "起点 & 倒车驻车点 (0,0)", {
      bg: "#ecfdf5",
      border: "#6ee7b7",
      color: "#065f46",
      font: `700 10px ${FONT}`,
      minX: view.left + 6,
      maxX: view.left + view.width - 6,
    });

    // Car at S-bend snapshot (index 1) + horizon beads
    const snap = DATA.chapter5_closed_loop.snapshots[1];
    drawPolylineWorld(ctx, view, snap.pred_xy, {
      color: C.pred,
      width: 2.6,
    });
    drawHorizonBeads(ctx, view, snap.xref_xy, C.xref, 3.8);
    drawPassengerCar(
      ctx,
      view,
      snap.pose,
      (snap.delta_deg * Math.PI) / 180,
      1.15
    );
  }

  /* ---------- Chapter 1: Horizon Reference Beads & smooth_yaw ---------- */

  function drawChapter1(ctx, region, state) {
    const ch1 = DATA.chapter1_horizon;
    const cur = ch1.presets[state.presetIdx] || ch1.presets[0];

    const leftW = Math.round(region.w * 0.51);
    const rightX = region.x + leftW + 8;
    const rightW = region.w - leftW - 16;

    // Auto-zoom around car & xref_pts
    const allPts = [
      [cur.car_pose[0], cur.car_pose[1]],
      ...cur.xref_pts,
    ];
    const xs = allPts.map((p) => p[0]);
    const ys = allPts.map((p) => p[1]);
    const cxMid = (Math.min(...xs) + Math.max(...xs)) / 2;
    const cyMid = (Math.min(...ys) + Math.max(...ys)) / 2;
    const halfSpan = Math.max(
      7.5,
      (Math.max(...xs) - Math.min(...xs)) * 0.8,
      (Math.max(...ys) - Math.min(...ys)) * 0.8
    );

    const view = createWorldView(
      { x: region.x, y: region.y + 4, w: leftW, h: region.h - 10 },
      {
        xMin: cxMid - halfSpan,
        xMax: cxMid + halfSpan,
        yMin: cyMid - halfSpan,
        yMax: cyMid + halfSpan,
      },
      { left: 38, right: 12, top: 28, bottom: 26 }
    );
    drawWorldGrid(ctx, view, 5, 5);

    drawPolylineWorld(ctx, view, DATA.meta.course_fwd, {
      color: C.fwd,
      width: 2.0,
      dash: [6, 4],
    });
    drawPolylineWorld(ctx, view, DATA.meta.course_rev, {
      color: C.rev,
      width: 2.0,
      dash: [5, 4],
    });

    drawPassengerCar(ctx, view, cur.car_pose, 0.0, 1.0);

    // Draw each xref[:, k] bead colored by sign of xref_v[k]!
    cur.xref_pts.forEach((pt, k) => {
      const p = view.toPt(pt);
      const isRev = cur.xref_v[k] < 0;
      ctx.save();
      ctx.beginPath();
      ctx.arc(p.x, p.y, 5.5, 0, Math.PI * 2);
      ctx.fillStyle = isRev ? C.rev : C.xref;
      ctx.fill();
      ctx.strokeStyle = "#fff";
      ctx.lineWidth = 1.5;
      ctx.stroke();

      if (k === 0 || k === 5) {
        drawPill(
          ctx,
          p.x + (k === 0 ? 28 : -28),
          p.y + (k === 0 ? 22 : -22),
          `k=${k} (${cur.xref_v[k] > 0 ? "+2.8" : "-2.8"}m/s)`,
          {
            bg: isRev ? "#f5f3ff" : "#ecfdf5",
            border: isRev ? "#c4b5fd" : "#6ee7b7",
            color: isRev ? C.rev : "#065f46",
            font: `700 9.8px ${MONO}`,
            padX: 8,
            height: 18,
            minX: view.left + 4,
            maxX: view.left + view.width - 4,
          }
        );
      }
      ctx.restore();
    });

    drawPill(
      ctx,
      view.left + view.width / 2,
      region.y + 16,
      cur.badge,
      {
        bg: "#f0fdfa",
        border: "#99f6e4",
        color: "#115e59",
        font: `700 11px ${FONT}`,
        minX: view.left,
        maxX: view.left + view.width,
      }
    );

    // Right Top Card: 4x6 xref Matrix Inspector
    const card1Y = region.y + 10;
    const card1H = Math.round((region.h - 30) * 0.49);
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
    ctx.fillText("前瞻参考矩阵 xref (4×6 · t = 0..5)", rightX + 12, card1Y + 10);

    const cols = 6;
    const labelW = 46;
    const cw = Math.floor((rightW - labelW - 22) / cols);
    const ch = Math.min(31, Math.floor((card1H - 64) / 4));
    const mx0 = rightX + labelW + 6;
    const my0 = card1Y + 46;

    for (let c = 0; c < cols; c++) {
      ctx.fillStyle = C.muted;
      ctx.font = `700 10px ${MONO}`;
      ctx.textAlign = "center";
      ctx.fillText(`k=${c}`, mx0 + c * cw + cw / 2, my0 - 10);
    }

    const rowDefs = [
      { name: "x_ref", vals: cur.xref_pts.map((p) => p[0].toFixed(1)) },
      { name: "y_ref", vals: cur.xref_pts.map((p) => p[1].toFixed(1)) },
      {
        name: "v_ref",
        vals: cur.xref_v.map((v) => `${v > 0 ? "+" : ""}${v.toFixed(1)}`),
        highlightNeg: true,
      },
      {
        name: "φ_ref",
        vals: cur.xref_yaw_smooth_deg.map((d) => `${d.toFixed(0)}°`),
      },
    ];

    rowDefs.forEach((rd, r) => {
      const ry = my0 + r * (ch + 3);
      ctx.fillStyle = C.inkSoft;
      ctx.font = `700 10px ${MONO}`;
      ctx.textAlign = "right";
      ctx.textBaseline = "middle";
      ctx.fillText(rd.name, mx0 - 6, ry + ch / 2);

      rd.vals.forEach((txt, c) => {
        const cx = mx0 + c * cw + 1;
        const isNegV = rd.highlightNeg && cur.xref_v[c] < 0;
        roundRectPath(ctx, cx, ry, cw - 3, ch, 5);
        ctx.fillStyle = isNegV ? "#f5f3ff" : r === 2 ? "#ecfdf5" : "#f8fafc";
        ctx.fill();
        ctx.strokeStyle = isNegV ? "#c4b5fd" : "#e2e8f0";
        ctx.stroke();

        ctx.fillStyle = isNegV ? C.rev : r === 2 ? C.green : C.ink;
        ctx.font = `700 9.8px ${MONO}`;
        ctx.textAlign = "center";
        ctx.fillText(txt, cx + (cw - 3) / 2, ry + ch / 2);
      });
    });
    ctx.restore();

    // Right Bottom Card: smooth_yaw vs raw_yaw Comparison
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
    ctx.font = `750 11.5px ${FONT}`;
    ctx.textAlign = "left";
    ctx.textBaseline = "top";
    ctx.fillText("smooth_yaw 航向解卷绕对比", rightX + 12, card2Y + 10);

    ctx.font = `700 10px ${FONT}`;
    ctx.textAlign = "right";
    ctx.fillStyle = C.best;
    ctx.fillText("— 解卷绕后", rightX + rightW - 86, card2Y + 11);
    ctx.fillStyle = C.fwd;
    ctx.fillText("-- 原始 cyaw", rightX + rightW - 12, card2Y + 11);

    const pL = rightX + 44;
    const pR = rightX + rightW - 16;
    const pT = card2Y + 34;
    const pB = card2Y + card2H - 22;
    const pw = pR - pL;
    const ph = pB - pT;

    ctx.fillStyle = "#fbfdff";
    ctx.fillRect(pL, pT, pw, ph);
    ctx.strokeStyle = "#cbd6e4";
    ctx.strokeRect(pL, pT, pw, ph);

    const allYaws = [...cur.xref_yaw_smooth_deg, ...cur.xref_yaw_raw_deg];
    const yMin = Math.min(...allYaws) - 15;
    const yMax = Math.max(...allYaws) + 15;
    const toKX = (k) => pL + (k / 5) * pw;
    const toYY = (deg) => pB - ((deg - yMin) / Math.max(10, yMax - yMin)) * ph;

    // Raw yaw dashed red
    ctx.beginPath();
    ctx.setLineDash([5, 3]);
    cur.xref_yaw_raw_deg.forEach((deg, k) => {
      const px = toKX(k);
      const py = toYY(deg);
      if (k === 0) ctx.moveTo(px, py);
      else ctx.lineTo(px, py);
    });
    ctx.strokeStyle = C.fwd;
    ctx.lineWidth = 2.1;
    ctx.stroke();
    ctx.setLineDash([]);

    // Smooth yaw solid teal
    ctx.beginPath();
    cur.xref_yaw_smooth_deg.forEach((deg, k) => {
      const px = toKX(k);
      const py = toYY(deg);
      if (k === 0) ctx.moveTo(px, py);
      else ctx.lineTo(px, py);
    });
    ctx.strokeStyle = C.best;
    ctx.lineWidth = 2.5;
    ctx.stroke();

    if (cur.key === "yaw_unwrap") {
      drawPill(
        ctx,
        pL + pw * 0.52,
        pB - 20,
        "原始航向骤降 -356.4° (假断崖!)",
        {
          bg: "#fef2f2",
          border: "#fca5a5",
          color: C.red,
          font: `700 10px ${FONT}`,
          minX: pL + 4,
          maxX: pR - 4,
        }
      );
    }

    ctx.fillStyle = C.muted;
    ctx.font = `500 9.5px ${MONO}`;
    ctx.textAlign = "right";
    ctx.fillText(`${Math.round(yMax)}°`, pL - 4, pT + 4);
    ctx.fillText(`${Math.round(yMin)}°`, pL - 4, pB - 2);
    ctx.textAlign = "center";
    [0, 1, 2, 3, 4, 5].forEach((k) => {
      ctx.fillText(`k=${k}`, toKX(k), pB + 12);
    });
    ctx.restore();
  }

  /* ---------- Chapter 2: Affine Taylor +C & MAX_ITER=3 SQP ---------- */

  function drawChapter2(ctx, region, state) {
    const ch2 = DATA.chapter2_linearization;
    const leftW = Math.round(region.w * 0.53);
    const rightX = region.x + leftW + 8;
    const rightW = region.w - leftW - 16;

    const view = createWorldView(
      { x: region.x, y: region.y + 4, w: leftW, h: region.h - 10 },
      { xMin: 21.5, xMax: 32.2, yMin: -1.8, yMax: 9.2 },
      { left: 38, right: 12, top: 28, bottom: 26 }
    );
    drawWorldGrid(ctx, view, 2, 2);

    drawHorizonBeads(ctx, view, ch2.xref_xy, C.xref, 4.0);

    if (state.subMode === "affine") {
      // Compare true nonlinear vs Az+Bu+C vs broken Az+Bu (no +C)
      drawPolylineWorld(ctx, view, ch2.no_c_pts, {
        color: C.fwd,
        width: 2.5,
        dash: [6, 4],
      });
      drawPolylineWorld(ctx, view, ch2.true_pts, {
        color: C.best,
        width: 3.4,
        halo: true,
      });
      drawHorizonBeads(ctx, view, ch2.affine_pts, C.pred, 3.6);

      const pNoC = view.toPt(ch2.no_c_pts[ch2.no_c_pts.length - 1]);
      const pAff = view.toPt(ch2.affine_pts[ch2.affine_pts.length - 1]);
      drawPill(
        ctx,
        pNoC.x,
        pNoC.y - 16,
        `漏掉 +C：1秒飞偏 ${ch2.no_c_end_err.toFixed(2)}m!`,
        {
          bg: "#fef2f2",
          border: "#fca5a5",
          color: C.red,
          font: `700 10px ${FONT}`,
          minX: view.left + 4,
          maxX: view.left + view.width - 4,
        }
      );
      drawPill(
        ctx,
        pAff.x - 12,
        pAff.y - 46,
        `Az+Bu+C：与真实非线性仅差 1mm!`,
        {
          bg: "#ecfdf5",
          border: "#6ee7b7",
          color: "#065f46",
          font: `700 10px ${FONT}`,
          minX: view.left + 4,
          maxX: view.left + view.width - 4,
        }
      );
    } else {
      // SQP iter 1, 2, 3 paths
      const colors = [C.amber, C.pred, C.best];
      ch2.iter_logs.forEach((lg, i) => {
        const active = i === state.iterIdx;
        drawPolylineWorld(ctx, view, lg.opt_xy, {
          color: colors[i],
          width: active ? 3.4 : 1.9,
          alpha: active ? 1.0 : 0.35,
          dash: i === 0 ? [5, 3] : [],
          halo: active,
        });
      });
      const curLg = ch2.iter_logs[state.iterIdx] || ch2.iter_logs[2];
      drawPill(
        ctx,
        view.left + view.width / 2,
        region.y + 16,
        `第 ${curLg.iter} 轮重线性化：控制变化量 du = ${curLg.du.toFixed(3)} ${
          curLg.du <= 0.1 ? "≤ 0.10 (收敛!)" : "> 0.10"
        }`,
        {
          bg: "#eff6ff",
          border: "#93c5fd",
          color: "#1e40af",
          font: `700 10.5px ${FONT}`,
          minX: view.left + 4,
          maxX: view.left + view.width - 4,
        }
      );
    }

    drawPassengerCar(
      ctx,
      view,
      [ch2.x0[0], ch2.x0[1], ch2.x0[3]],
      (ch2.delta_bar_deg * Math.PI) / 180,
      0.85
    );

    // Right Top Card: A (4x4), B (4x2), C (4x1)
    const card1Y = region.y + 10;
    const card1H = Math.round((region.h - 30) * 0.52);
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
      `泰勒展开矩阵 z_{t+1} = A·z_t + B·u_t + C  (φ̄=${ch2.phi_bar_deg.toFixed(0)}°)`,
      rightX + 12,
      card1Y + 10
    );

    const names = ["x", "y", "v", "φ"];
    const cw = Math.floor((rightW - 64) / 7);
    const ch = Math.min(34, Math.floor((card1H - 64) / 4));
    const mx0 = rightX + 26;
    const my0 = card1Y + 38;

    for (let r = 0; r < 4; r++) {
      const ry = my0 + r * (ch + 3);
      ctx.fillStyle = C.inkSoft;
      ctx.font = `700 10px ${MONO}`;
      ctx.textAlign = "right";
      ctx.textBaseline = "middle";
      ctx.fillText(names[r], mx0 - 6, ry + ch / 2);

      // 4 cols of A
      for (let c = 0; c < 4; c++) {
        const v = ch2.A[r][c];
        const cx = mx0 + c * (cw + 2);
        const nz = Math.abs(v) > 1e-6 && !(r === c && Math.abs(v - 1) < 1e-6);
        roundRectPath(ctx, cx, ry, cw, ch, 5);
        ctx.fillStyle = nz ? "#e6f5f2" : "#f8fafc";
        ctx.fill();
        ctx.strokeStyle = "#e2e8f0";
        ctx.stroke();
        ctx.fillStyle = nz ? C.best : "#64748b";
        ctx.font = `650 9.8px ${MONO}`;
        ctx.textAlign = "center";
        ctx.fillText(v === 0 ? "0" : v === 1 ? "1" : v.toFixed(2), cx + cw / 2, ry + ch / 2);
      }

      // 2 cols of B
      for (let c = 0; c < 2; c++) {
        const v = ch2.B[r][c];
        const cx = mx0 + (4 + c) * (cw + 2) + 6;
        const nz = Math.abs(v) > 1e-6;
        roundRectPath(ctx, cx, ry, cw, ch, 5);
        ctx.fillStyle = nz ? "#eff6ff" : "#f8fafc";
        ctx.fill();
        ctx.strokeStyle = "#e2e8f0";
        ctx.stroke();
        ctx.fillStyle = nz ? C.pred : "#94a3b8";
        ctx.font = `650 9.8px ${MONO}`;
        ctx.textAlign = "center";
        ctx.fillText(v === 0 ? "0" : v.toFixed(2), cx + cw / 2, ry + ch / 2);
      }

      // 1 col of C (highlighted amber!)
      const cv = ch2.C[r];
      const cxC = mx0 + 6 * (cw + 2) + 12;
      const cNz = Math.abs(cv) > 1e-6;
      roundRectPath(ctx, cxC, ry, cw + 4, ch, 5);
      ctx.fillStyle = cNz ? "#fffbeb" : "#f8fafc";
      ctx.fill();
      ctx.strokeStyle = cNz ? "#f59e0b" : "#e2e8f0";
      ctx.stroke();
      ctx.fillStyle = cNz ? "#b45309" : "#94a3b8";
      ctx.font = `750 9.8px ${MONO}`;
      ctx.textAlign = "center";
      ctx.fillText(cv === 0 ? "0" : cv.toFixed(2), cxC + (cw + 4) / 2, ry + ch / 2);
    }

    ctx.fillStyle = C.muted;
    ctx.font = `650 10px ${MONO}`;
    ctx.textAlign = "center";
    ctx.fillText("A (4×4)", mx0 + 2 * (cw + 2), my0 + 4 * (ch + 3) + 10);
    ctx.fillText("B (4×2)", mx0 + 5 * (cw + 2) + 6, my0 + 4 * (ch + 3) + 10);
    ctx.fillStyle = "#b45309";
    ctx.fillText("+C 截距", mx0 + 6.5 * (cw + 2) + 12, my0 + 4 * (ch + 3) + 10);
    ctx.restore();

    // Right Bottom Card: MAX_ITER=3 du Convergence Bars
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
    ctx.font = `750 11.5px ${FONT}`;
    ctx.textAlign = "left";
    ctx.textBaseline = "top";
    ctx.fillText("iterative_linear_mpc 单拍 3 轮收敛 (阈值 DU_TH=0.10)", rightX + 12, card2Y + 10);

    const bLeft = rightX + 78;
    const bMaxW = rightW - 156;
    const rTop = card2Y + 42;
    const rStep = Math.floor((card2H - 54) / 3);

    ch2.iter_logs.forEach((lg, idx) => {
      const ry = rTop + idx * rStep;
      ctx.fillStyle = C.inkSoft;
      ctx.font = `700 11px ${MONO}`;
      ctx.textAlign = "left";
      ctx.textBaseline = "middle";
      ctx.fillText(`第 ${lg.iter} 轮`, rightX + 14, ry + 12);

      const w = Math.max(4, (Math.min(4.5, lg.du) / 4.5) * bMaxW);
      roundRectPath(ctx, bLeft, ry + 3, w, 18, 5);
      ctx.fillStyle = lg.du <= 0.1 ? C.green : idx === 0 ? C.amber : C.pred;
      ctx.fill();

      ctx.fillStyle = lg.du <= 0.1 ? "#065f46" : C.ink;
      ctx.font = `750 10.5px ${MONO}`;
      ctx.fillText(
        `du = ${lg.du.toFixed(3)}${lg.du <= 0.1 ? " ✓停机" : ""}`,
        bLeft + w + 8,
        ry + 12
      );
    });
    ctx.restore();
  }

  /* ---------- Chapter 3: Constrained QP Hit-Test ---------- */

  function drawChapter3(ctx, region, state) {
    const ch3 = DATA.chapter3_qp_hit_test;
    const revealed = Boolean(state.pickedId);
    ch3HitTargets = [];

    const topH = Math.round(region.h * 0.56);
    const botY = region.y + topH + 6;
    const botH = region.h - topH - 10;

    const view = createWorldView(
      { x: region.x, y: region.y, w: region.w, h: topH },
      { xMin: 2.3, xMax: 8.6, yMin: -0.95, yMax: 2.05 },
      { left: 42, right: 16, top: 14, bottom: 22 }
    );
    drawWorldGrid(ctx, view, 1, 1);

    drawPolylineWorld(ctx, view, ch3.course_seg, {
      color: C.fwd,
      width: 1.9,
      dash: [6, 4],
    });
    drawHorizonBeads(ctx, view, ch3.xref_xy, C.xref, 4.4);

    const styles = {
      Cand_A: { color: "#dc2626", dash: [5, 3], tag: "A · 超限强拐", dy: -16 },
      Cand_B: { color: "#0f766e", dash: [], tag: "B · 减速渐转", dy: -16 },
      Cand_C: { color: "#d97706", dash: [6, 4], tag: "C · 加速外漂", dy: 16 },
      Cand_D: { color: "#7c3aed", dash: [3, 3], tag: "D · 锯齿拧舵", dy: 16 },
    };

    ch3.candidates.forEach((cand) => {
      const st = styles[cand.id];
      const isPicked = state.pickedId === cand.id;
      const isBest = cand.id === ch3.best_id;

      drawPolylineWorld(ctx, view, cand.trace, {
        color: st.color,
        dash: st.dash,
        width: isPicked || (revealed && isBest) ? 3.6 : 2.3,
        alpha: revealed && !isPicked && !isBest ? 0.5 : 0.96,
        halo: isPicked || (revealed && isBest),
      });

      const tipScreen = view.toPt(cand.tip);
      const badgeLabel = revealed
        ? cand.feasible
          ? `${cand.id.slice(-1)}: J=${cand.j_total.toFixed(2)}${isBest ? " ★" : ""}`
          : `${cand.id.slice(-1)}: ✗越界淘汰`
        : `点选 ${st.tag}`;

      const box = drawPill(ctx, tipScreen.x, tipScreen.y + st.dy, badgeLabel, {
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

      ch3HitTargets.push({
        id: cand.id,
        x: box.cx,
        y: box.cy,
        w: box.width,
        h: box.height,
        tipX: tipScreen.x,
        tipY: tipScreen.y,
      });
    });

    drawPassengerCar(ctx, view, ch3.start_pose, 0.0, 0.42);

    // Bottom: Feasibility Gate + 4-Term Stacked Cost Bars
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
    ctx.fillText("硬约束审查 + 四项二次型代价 J", region.x + 24, botY + 10);

    const segs = [
      { key: "j_track", label: "跟踪 Q+Qf", color: "#0284c7" },
      { key: "j_r", label: "能耗 R", color: "#f59e0b" },
      { key: "j_rd", label: "平滑 Rd(Δu²)", color: "#7c3aed" },
    ];
    let lx = region.x + region.w - 290;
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

    const labelW = 178;
    const barLeft = region.x + 24 + labelW;
    const barMaxW = region.w - 48 - labelW - 148;
    const maxJ = 20.0;
    const rowTop = botY + 38;
    const rowH = Math.floor((botH - 46) / 4);

    ch3.candidates.forEach((cand, idx) => {
      const ry = rowTop + idx * rowH;
      const isBest = cand.id === ch3.best_id;
      const isPicked = state.pickedId === cand.id;

      ctx.fillStyle = isPicked || (revealed && isBest) ? C.ink : C.inkSoft;
      ctx.font = `${isPicked || (revealed && isBest) ? 750 : 600} 11.2px ${FONT}`;
      ctx.textAlign = "left";
      ctx.textBaseline = "middle";
      ctx.fillText(cand.label, region.x + 24, ry + rowH / 2);

      if (!revealed) {
        roundRectPath(ctx, barLeft, ry + 4, barMaxW * 0.5, rowH - 9, 6);
        ctx.fillStyle = "#f1f5f9";
        ctx.fill();
        ctx.strokeStyle = "#cbd5e1";
        ctx.setLineDash([4, 3]);
        ctx.stroke();
        ctx.setLineDash([]);
        ctx.fillStyle = C.muted;
        ctx.font = `600 11px ${FONT}`;
        ctx.fillText("点击上方候选轨迹审查硬约束与总代价", barLeft + 12, ry + rowH / 2);
      } else if (!cand.feasible) {
        roundRectPath(ctx, barLeft, ry + 4, barMaxW * 0.72, rowH - 9, 6);
        ctx.fillStyle = "#fef2f2";
        ctx.fill();
        ctx.strokeStyle = "#fca5a5";
        ctx.stroke();
        ctx.fillStyle = C.red;
        ctx.font = `750 10.5px ${FONT}`;
        ctx.fillText(`✗ 违反硬约束淘汰：${cand.violated_reason}`, barLeft + 10, ry + rowH / 2);
      } else {
        let curX = barLeft;
        segs.forEach((sg) => {
          const w = (cand[sg.key] / maxJ) * barMaxW;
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
        ctx.font = `750 11px ${MONO}`;
        ctx.fillText(
          `✓合法 J=${cand.j_total.toFixed(2)}${isBest ? " ★最优" : ""}`,
          curX + 8,
          ry + rowH / 2
        );
      }
    });
    ctx.restore();
  }

  function hitTestChapter3(mx, my) {
    for (const t of ch3HitTargets) {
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

  /* ---------- Chapter 4: Coupled [a, delta] Switchback Cusp ---------- */

  function drawChapter4(ctx, region, state) {
    const ch4 = DATA.chapter4_switchback;
    const mapByKey = {
      pre: ch4.pre_cusp,
      cusp: ch4.at_cusp,
      back: ch4.backing_cruise,
    };
    const snap = mapByKey[state.stageKey] || ch4.pre_cusp;

    const leftW = Math.round(region.w * 0.56);
    const rightX = region.x + leftW + 8;
    const rightW = region.w - leftW - 16;

    const view = createWorldView(
      { x: region.x, y: region.y, w: leftW, h: region.h },
      { xMin: 21.0, xMax: 39.5, yMin: 15.0, yMax: 32.5 },
      { left: 38, right: 12, top: 20, bottom: 24 }
    );
    drawWorldGrid(ctx, view, 5, 5);

    drawPolylineWorld(ctx, view, DATA.meta.course_fwd, {
      color: C.fwd,
      width: 2.1,
      dash: [6, 4],
    });
    drawPolylineWorld(ctx, view, DATA.meta.course_rev, {
      color: C.rev,
      width: 2.1,
      dash: [5, 4],
    });
    drawPolylineWorld(ctx, view, DATA.chapter5_closed_loop.full_trace, {
      color: C.best,
      width: 2.0,
      alpha: 0.25,
    });

    // Cusp marker (35, 20)
    const pCusp = view.toPt(ch4.cusp_pos);
    ctx.save();
    ctx.beginPath();
    ctx.arc(pCusp.x, pCusp.y, 6, 0, Math.PI * 2);
    ctx.fillStyle = C.amber;
    ctx.fill();
    ctx.strokeStyle = "#fff";
    ctx.lineWidth = 1.6;
    ctx.stroke();
    ctx.restore();

    drawPill(ctx, pCusp.x - 16, pCusp.y + 20, "尖点 (35,20) 换挡处", {
      bg: "#fffbeb",
      border: "#f59e0b",
      color: "#92400e",
      font: `700 10px ${FONT}`,
      minX: view.left + 6,
      maxX: view.left + view.width - 6,
    });

    drawPolylineWorld(ctx, view, snap.pred_xy, { color: C.pred, width: 2.8 });
    drawHorizonBeads(ctx, view, snap.xref_xy, C.rev, 4.0);
    drawPassengerCar(
      ctx,
      view,
      snap.pose,
      (snap.delta_deg * Math.PI) / 180,
      1.0,
      {
        stroke: snap.v < 0 ? C.rev : C.best,
        fill:
          snap.v < 0
            ? "rgba(124, 58, 237, 0.16)"
            : "rgba(15, 118, 110, 0.18)",
      }
    );

    drawPill(
      ctx,
      view.left + view.width / 2,
      view.top + 14,
      `t=${snap.t.toFixed(1)}s · v=${snap.v >= 0 ? "+" : ""}${snap.v.toFixed(2)}m/s (${
        snap.v >= 0 ? "前进挡" : "倒车挡!"
      }) · a=${snap.a.toFixed(2)}m/s²`,
      {
        bg: snap.v < 0 ? "#f5f3ff" : "#ecfdf5",
        border: snap.v < 0 ? "#c4b5fd" : "#6ee7b7",
        color: snap.v < 0 ? C.rev : "#065f46",
        font: `700 10.5px ${MONO}`,
        minX: view.left + 6,
        maxX: view.left + view.width - 6,
      }
    );

    // Right Top Card: 5-step Coupled Control Sequence [oa, od_deg]
    const card1Y = region.y + 10;
    const card1H = Math.round((region.h - 30) * 0.52);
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
    ctx.fillText("5 步联合控制解 [a₀..₄, δ₀..₄]", rightX + 12, card1Y + 10);

    const rowTop = card1Y + 38;
    const rowStep = Math.floor((card1H - 48) / 5);
    const midX = rightX + Math.round(rightW * 0.52);

    for (let k = 0; k < 5; k++) {
      const ry = rowTop + k * rowStep;
      const ak = snap.oa[k];
      const dk = snap.od_deg[k];

      ctx.fillStyle = C.inkSoft;
      ctx.font = `700 10px ${MONO}`;
      ctx.textAlign = "left";
      ctx.textBaseline = "middle";
      ctx.fillText(`u_${k}`, rightX + 12, ry + 10);

      // Accel pill
      drawPill(
        ctx,
        rightX + 94,
        ry + 10,
        `a=${ak >= 0 ? "+" : ""}${ak.toFixed(2)}`,
        {
          bg: ak < -0.5 ? "#fef2f2" : "#f0fdfa",
          border: ak < -0.5 ? "#fca5a5" : "#99f6e4",
          color: ak < -0.5 ? C.red : "#115e59",
          font: `700 9.8px ${MONO}`,
          padX: 10,
          height: 18,
          minX: rightX + 36,
          maxX: midX + 10,
        }
      );

      // Steer pill
      drawPill(
        ctx,
        rightX + rightW - 64,
        ry + 10,
        `δ=${dk >= 0 ? "+" : ""}${dk.toFixed(1)}°`,
        {
          bg: "#eff6ff",
          border: "#93c5fd",
          color: "#1e40af",
          font: `700 9.8px ${MONO}`,
          padX: 10,
          height: 18,
          minX: midX,
          maxX: rightX + rightW - 8,
        }
      );
    }
    ctx.restore();

    // Right Bottom Card: Automatic Reverse Polarity Flip via B[3, 1]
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
    ctx.font = `750 11.5px ${FONT}`;
    ctx.textAlign = "left";
    ctx.textBaseline = "top";
    ctx.fillText("倒车无需写 if-else 的秘密：雅可比 B[3,1]", rightX + 12, card2Y + 10);

    const b31 = (0.2 * snap.v) / 2.5;
    drawPill(
      ctx,
      rightX + rightW / 2,
      card2Y + 52,
      `B[3,1] = DT·v̄ / (WB·cos²δ̄) ≈ ${b31 >= 0 ? "+" : ""}${b31.toFixed(3)}`,
      {
        bg: b31 < 0 ? "#f5f3ff" : "#ecfdf5",
        border: b31 < 0 ? "#c4b5fd" : "#6ee7b7",
        color: b31 < 0 ? C.rev : "#065f46",
        font: `750 10.8px ${MONO}`,
        minX: rightX + 10,
        maxX: rightX + rightW - 10,
      }
    );

    ctx.fillStyle = C.inkSoft;
    ctx.font = `550 11px ${FONT}`;
    ctx.textAlign = "left";
    const lines = [
      "• 前进 v̄ > 0 时：B[3,1] > 0，左打正角 δ → 车头逆时针左转 (+Δφ)",
      "• 倒车 v̄ < 0 时：B[3,1] < 0，左打正角 δ → 车尾左摆、车头顺时针右转 (-Δφ)",
      "• 物理运动学雅可比自动变号，QP 原生通吃前进与倒车!",
    ];
    lines.forEach((ln, i) => {
      ctx.fillText(ln, rightX + 12, card2Y + 84 + i * 24, rightW - 24);
    });
    ctx.restore();
  }

  /* ---------- Chapter 5: Full 69.2s Switchback Closed Loop ---------- */

  function drawChapter5(ctx, region, state) {
    const ch5 = DATA.chapter5_closed_loop;
    const snap = ch5.snapshots[state.snapIdx] || ch5.snapshots[2];

    const topH = Math.round(region.h * 0.58);
    const botY = region.y + topH + 6;
    const botH = region.h - topH - 10;

    const view = createWorldView(
      { x: region.x, y: region.y, w: region.w, h: topH },
      { xMin: -4.0, xMax: 41.0, yMin: -4.0, yMax: 38.5 },
      { left: 40, right: 16, top: 14, bottom: 22 }
    );
    drawWorldGrid(ctx, view, 10, 10);

    drawPolylineWorld(ctx, view, DATA.meta.course_fwd, {
      color: C.fwd,
      width: 1.8,
      dash: [6, 4],
    });
    drawPolylineWorld(ctx, view, DATA.meta.course_rev, {
      color: C.rev,
      width: 1.8,
      dash: [5, 4],
    });
    drawPolylineWorld(ctx, view, ch5.full_trace, {
      color: C.best,
      width: 1.9,
      alpha: 0.24,
    });
    drawPolylineWorld(ctx, view, ch5.full_trace.slice(0, snap.step_idx + 1), {
      color: C.best,
      width: 3.2,
      halo: true,
    });

    drawPolylineWorld(ctx, view, snap.pred_xy, { color: C.pred, width: 2.6 });
    drawHorizonBeads(ctx, view, snap.xref_xy, C.xref, 3.6);
    drawPassengerCar(
      ctx,
      view,
      snap.pose,
      (snap.delta_deg * Math.PI) / 180,
      1.15
    );

    drawPill(
      ctx,
      view.left + view.width / 2,
      view.top + 14,
      `${snap.label} (t=${snap.t.toFixed(1)}s) · v=${snap.v >= 0 ? "+" : ""}${snap.v.toFixed(2)}m/s · a₀=${snap.a >= 0 ? "+" : ""}${snap.a.toFixed(2)} · δ₀=${snap.delta_deg.toFixed(1)}°`,
      {
        bg: "rgba(255,255,255,0.95)",
        border: "#99f6e4",
        color: C.ink,
        font: `700 10.5px ${MONO}`,
        minX: view.left + 8,
        maxX: view.left + view.width - 8,
      }
    );

    // Bottom: Speed v(t) (+2.78 -> 0 -> -2.78 -> 0) & Steer delta(t)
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
    ctx.fillText("全程速度曲线 v(t)：前进 +2.8m/s → 尖点换倒挡 -2.8m/s → 终点驻车 0m/s", region.x + 24, botY + 9);

    const pL = region.x + 52;
    const pR = region.x + region.w - 26;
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
    const toVY = (v) => pT + ph / 2 - (Math.max(-4.2, Math.min(4.2, v)) / 4.4) * (ph / 2);

    ctx.strokeStyle = "#cbd5e1";
    ctx.lineWidth = 1.1;
    ctx.beginPath();
    ctx.moveTo(pL, toVY(0));
    ctx.lineTo(pR, toVY(0));
    ctx.stroke();

    // Target speed profile dashed reference
    ctx.beginPath();
    ctx.setLineDash([4, 3]);
    ch5.time_series.forEach((row, i) => {
      const px = toTX(row[0]);
      const py = toVY(row[4]);
      if (i === 0) ctx.moveTo(px, py);
      else ctx.lineTo(px, py);
    });
    ctx.strokeStyle = C.amber;
    ctx.lineWidth = 1.5;
    ctx.stroke();
    ctx.setLineDash([]);

    // Actual v(t) solid teal
    ctx.beginPath();
    ch5.time_series.forEach((row, i) => {
      const px = toTX(row[0]);
      const py = toVY(row[1]);
      if (i === 0) ctx.moveTo(px, py);
      else ctx.lineTo(px, py);
    });
    ctx.strokeStyle = C.best;
    ctx.lineWidth = 2.4;
    ctx.stroke();

    // Playhead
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
    ctx.font = `500 9.5px ${MONO}`;
    ctx.textAlign = "right";
    ctx.fillText("+4m/s", pL - 4, pT + 6);
    ctx.fillText("0", pL - 4, toVY(0) + 3);
    ctx.fillText("-4m/s", pL - 4, pB - 2);
    ctx.textAlign = "center";
    [0, 20, 40.8, 55, 69.2].forEach((tv) => {
      ctx.fillText(`${tv}s`, toTX(tv), pB + 12);
    });
    ctx.restore();
  }

  /* ---------- Chapter 6: T / Rd Tuning & 25km/h Hairpin LQR vs MPC Duel ---------- */

  function drawChapter6(ctx, region, state) {
    const ch6 = DATA.chapter6_experiments;
    const revealed = state.prediction !== null;
    const cur = ch6.cases.find((c) => c.key === state.caseKey) || ch6.cases[3];
    const baseSw = ch6.cases[1];

    const topH = Math.round(region.h * 0.58);
    const botY = region.y + topH + 6;
    const botH = region.h - topH - 10;

    if (cur.mode === "duel") {
      // Exact Lesson 16 42.5m Hairpin Course: LQR 6.76m blowout vs MPC 22.1cm clean pass!
      const view = createWorldView(
        { x: region.x, y: region.y, w: region.w, h: topH },
        { xMin: -2.4, xMax: 16.5, yMin: -6.5, yMax: 9.8 },
        { left: 40, right: 16, top: 14, bottom: 22 }
      );
      drawWorldGrid(ctx, view, 4, 4);

      drawPolylineWorld(ctx, view, cur.duel_course, {
        color: C.fwd,
        width: 2.0,
        dash: [6, 4],
      });

      if (revealed) {
        drawPolylineWorld(ctx, view, cur.lqr_trace, {
          color: C.warn,
          width: 2.6,
          dash: [6, 4],
        });
        drawPolylineWorld(ctx, view, cur.trace, {
          color: C.best,
          width: 3.4,
          halo: true,
        });

        const pBlow = view.toPt([13.2, 8.3]);
        const pApex = view.toPt([9.2, 6.9]);
        drawPill(
          ctx,
          pBlow.x,
          pBlow.y - 8,
          `第16课单点 LQR：饱和 ${cur.lqr_sat} 拍 · 外甩 ${cur.lqr_max_e}m 脱轨!`,
          {
            bg: "#fff7ed",
            border: "#fb923c",
            color: C.warn,
            font: `700 10px ${FONT}`,
            minX: view.left + 6,
            maxX: view.left + view.width - 6,
          }
        );
        drawPill(
          ctx,
          pApex.x - 90,
          pApex.y - 12,
          `本课 MPC：提前预瞄减速 · 弯差仅 ${(cur.max_e * 100).toFixed(1)}cm 完赛!`,
          {
            bg: "#ecfdf5",
            border: "#6ee7b7",
            color: "#065f46",
            font: `700 10px ${FONT}`,
            minX: view.left + 6,
            maxX: view.left + view.width - 6,
          }
        );
      } else {
        drawPill(
          ctx,
          view.left + view.width / 2,
          view.top + view.height / 2,
          "先在右侧预测：25km/h 同一条发卡急弯上 MPC 能否战胜脱轨的 LQR？",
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
    } else {
      // Switchback course T / Rd comparison
      const view = createWorldView(
        { x: region.x, y: region.y, w: region.w, h: topH },
        { xMin: -4.0, xMax: 41.0, yMin: -4.0, yMax: 38.5 },
        { left: 40, right: 16, top: 14, bottom: 22 }
      );
      drawWorldGrid(ctx, view, 10, 10);

      drawPolylineWorld(ctx, view, DATA.meta.course_fwd, {
        color: C.fwd,
        width: 1.8,
        dash: [6, 4],
      });
      drawPolylineWorld(ctx, view, DATA.meta.course_rev, {
        color: C.rev,
        width: 1.8,
        dash: [5, 4],
      });
      if (cur.key !== "default_t5") {
        drawPolylineWorld(ctx, view, baseSw.trace, {
          color: C.best,
          width: 1.9,
          alpha: 0.28,
        });
      }
      drawPolylineWorld(ctx, view, cur.trace, {
        color: cur.key === "short_t2" ? C.amber : cur.key === "low_rd" ? C.rev : C.best,
        width: 3.1,
        halo: true,
      });
    }

    // Bottom: Steering Waveform delta(t) Comparison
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
      cur.mode === "duel"
        ? "25km/h 急弯前轮转角 δ(t) 对比：橙虚线 LQR 顶死限幅 vs 绿线 MPC 平顺控舵"
        : `折返全程转角波形 δ(t) 对比 (${cur.title})`,
      region.x + 24,
      botY + 9
    );

    const pL = region.x + 52;
    const pR = region.x + region.w - 26;
    const pT = botY + 32;
    const pB = botY + botH - 22;
    const pw = pR - pL;
    const ph = pB - pT;

    ctx.fillStyle = "#fbfdff";
    ctx.fillRect(pL, pT, pw, ph);

    const maxT = cur.mode === "duel" ? 18.1 : 78.0;
    const toTX = (t) => pL + (Math.min(maxT, t) / maxT) * pw;
    const toDY = (deg) => pT + ph / 2 - (Math.max(-48, Math.min(48, deg)) / 50) * (ph / 2);

    ctx.strokeStyle = "rgba(220, 38, 38, 0.45)";
    ctx.setLineDash([5, 3]);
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
      if (cur.mode === "duel") {
        ctx.beginPath();
        ctx.setLineDash([5, 3]);
        cur.lqr_d_series.forEach(([t, dl], i) => {
          const px = toTX(t);
          const py = toDY(dl);
          if (i === 0) ctx.moveTo(px, py);
          else ctx.lineTo(px, py);
        });
        ctx.strokeStyle = C.warn;
        ctx.lineWidth = 2.0;
        ctx.stroke();
        ctx.setLineDash([]);
      } else if (cur.key !== "default_t5") {
        ctx.beginPath();
        baseSw.d_series.forEach(([t, dl], i) => {
          const px = toTX(t);
          const py = toDY(dl);
          if (i === 0) ctx.moveTo(px, py);
          else ctx.lineTo(px, py);
        });
        ctx.strokeStyle = "rgba(15, 118, 110, 0.28)";
        ctx.lineWidth = 1.6;
        ctx.stroke();
      }

      ctx.beginPath();
      cur.d_series.forEach(([t, dl], i) => {
        const px = toTX(t);
        const py = toDY(dl);
        if (i === 0) ctx.moveTo(px, py);
        else ctx.lineTo(px, py);
      });
      ctx.strokeStyle =
        cur.key === "low_rd" ? C.rev : cur.key === "short_t2" ? C.amber : C.best;
      ctx.lineWidth = 2.3;
      ctx.stroke();
    }

    ctx.fillStyle = C.red;
    ctx.font = `650 9.5px ${MONO}`;
    ctx.textAlign = "right";
    ctx.fillText("+45°", pL - 4, toDY(45) + 3);
    ctx.fillText("-45°", pL - 4, toDY(-45) + 3);
    ctx.fillStyle = C.muted;
    ctx.fillText("0°", pL - 4, toDY(0) + 3);
    ctx.textAlign = "center";
    const ticks = cur.mode === "duel" ? [0, 5, 10, 15, 18] : [0, 20, 40, 60, 78];
    ticks.forEach((tv) => {
      ctx.fillText(`${tv}s`, toTX(tv), pB + 12);
    });
    ctx.restore();
  }

  window.MPC_DRAW = {
    prepareCanvas,
    drawHero,
    drawChapter1,
    drawChapter2,
    drawChapter3,
    hitTestChapter3,
    drawChapter4,
    drawChapter5,
    drawChapter6,
  };
})();
