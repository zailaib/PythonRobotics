/* 15.5 Damping Brake, Quadratic Bill Rollup & Curvature Pre-Steer bridge.
 * Deterministic teaching illustrations only; no learning progress is stored
 * and no backend is called.
 */
(() => {
  "use strict";

  const $ = (id) => document.getElementById(id);

  const C = {
    ink: "#14213d",
    inkSoft: "#39465e",
    muted: "#66748a",
    teal: "#0f766e",
    amber: "#b45309",
    orange: "#c2410c",
    purple: "#6d28d9",
    blue: "#1d4ed8",
    green: "#047857",
    red: "#b42318",
  };

  function svgText(x, y, value, options = {}) {
    const {
      cls = "axis-label",
      anchor = "middle",
      fill = "",
      size = "",
      weight = "",
      extra = "",
    } = options;
    const attrs = [
      fill ? `fill="${fill}"` : "",
      size ? `font-size="${size}"` : "",
      weight ? `font-weight="${weight}"` : "",
      extra,
    ]
      .filter(Boolean)
      .join(" ");
    return `<text x="${x}" y="${y}" class="${cls}" text-anchor="${anchor}" ${attrs}>${value}</text>`;
  }

  function line(x1, y1, x2, y2, cls = "axis-line", extra = "") {
    return `<line x1="${x1}" y1="${y1}" x2="${x2}" y2="${y2}" class="${cls}" ${extra} />`;
  }

  function arrowSvg(x1, y1, x2, y2, color, width = 2) {
    const ang = Math.atan2(y2 - y1, x2 - x1);
    const h = 7.5;
    const p1x = x2 - h * Math.cos(ang - Math.PI / 7);
    const p1y = y2 - h * Math.sin(ang - Math.PI / 7);
    const p2x = x2 - h * Math.cos(ang + Math.PI / 7);
    const p2y = y2 - h * Math.sin(ang + Math.PI / 7);
    return (
      `<line x1="${x1.toFixed(1)}" y1="${y1.toFixed(1)}" x2="${x2.toFixed(1)}" y2="${y2.toFixed(1)}" stroke="${color}" stroke-width="${width}" />` +
      `<polygon points="${x2.toFixed(1)},${y2.toFixed(1)} ${p1x.toFixed(1)},${p1y.toFixed(1)} ${p2x.toFixed(1)},${p2y.toFixed(1)}" fill="${color}" />`
    );
  }

  function cartSvg(x, y, yawDeg, steerDeg, color, w = 28, h = 14) {
    return (
      `<g transform="translate(${x.toFixed(1)} ${y.toFixed(1)}) rotate(${(-yawDeg).toFixed(1)})">` +
      `<rect x="${(-w / 2).toFixed(1)}" y="${(-h / 2).toFixed(1)}" width="${w}" height="${h}" rx="3.2" fill="rgba(15,118,110,0.16)" stroke="${color}" stroke-width="1.8" />` +
      `<g transform="translate(${(w * 0.34).toFixed(1)} 0) rotate(${(-steerDeg).toFixed(1)})">` +
      `<line x1="-4.5" y1="0" x2="5.5" y2="0" stroke="${C.ink}" stroke-width="2.6" stroke-linecap="round" />` +
      `</g>` +
      `</g>`
    );
  }

  function polyPath(pts) {
    return pts
      .map((p, i) => `${i === 0 ? "M" : "L"} ${p.x.toFixed(1)} ${p.y.toFixed(1)}`)
      .join(" ");
  }

  /* ---------- Step 1: Three Scenes (Why Velocity Damping Stops Snaking) ---------- */

  function renderStep1Scenes() {
    // Scene 1: Position-only steering overshoots centerline and snakes
    const snakeEl = $("scene-snake-svg");
    if (snakeEl) {
      const pts = [];
      for (let i = 0; i <= 48; i += 1) {
        const t = i / 48;
        const x = 36 + t * 290;
        const y = 140 - 66 * Math.cos(t * Math.PI * 2.55) * Math.exp(-0.22 * t);
        pts.push({ x, y });
      }
      snakeEl.innerHTML = [
        `<rect x="14" y="14" width="332" height="222" rx="12" fill="#fbfdff" />`,
        line(30, 140, 332, 140, "measure-line", `stroke="${C.red}"`),
        svgText(328, 132, "目标中心线", { cls: "chart-soft", anchor: "end", fill: C.red }),
        `<path d="${polyPath(pts)}" fill="none" stroke="${C.orange}" stroke-width="2.8" />`,
        cartSvg(102, 140, -34, 0, C.orange),
        arrowSvg(102, 140, 134, 162, C.red, 2),
        svgText(180, 34, "只看偏多远：压线时车头仍斜向，反复穿线摆动", {
          cls: "chart-note",
          fill: C.red,
        }),
        svgText(146, 178, "压线时仍在向另一侧移动", {
          cls: "chart-soft",
          anchor: "start",
          fill: C.red,
        }),
        svgText(180, 224, "没有“速度阻尼”提前收回转向，弹簧就会来回摆动", {
          cls: "chart-soft",
          fill: C.inkSoft,
        }),
      ].join("");
    }

    // Scene 2: Twin cars at exact same left offset (+1.0m), opposite lateral velocity!
    const twinEl = $("scene-twin-svg");
    if (twinEl) {
      twinEl.innerHTML = [
        `<rect x="14" y="14" width="332" height="222" rx="12" fill="#fbfdff" />`,
        // Upper mini lane: fleeing outward
        `<rect x="26" y="48" width="308" height="80" rx="9" fill="#fff8f6" stroke="#f3d2cc" />`,
        line(38, 114, 322, 114, "measure-line", `stroke="${C.red}"`),
        cartSvg(114, 88, 16, -24, C.blue),
        arrowSvg(114, 88, 156, 74, C.orange, 2),
        svgText(40, 64, "车 A：偏左 1m 且正向外偏", {
          cls: "point-label",
          anchor: "start",
          fill: C.orange,
          size: "9.8",
        }),
        svgText(316, 92, "动作：用力向右转向", {
          cls: "point-label",
          anchor: "end",
          fill: C.blue,
          size: "9.8",
        }),

        // Lower mini lane: diving rapidly back toward line
        `<rect x="26" y="136" width="308" height="82" rx="9" fill="#f2fbf8" stroke="#bce3d8" />`,
        line(38, 198, 322, 198, "measure-line", `stroke="${C.red}"`),
        cartSvg(124, 166, -20, 14, C.green),
        arrowSvg(124, 166, 168, 183, C.teal, 2),
        svgText(42, 152, "车 B：同样偏左 1m，但正快速回到线内", {
          cls: "point-label",
          anchor: "start",
          fill: C.teal,
          size: "9.8",
        }),
        svgText(316, 172, "动作：提前向左收回转向，起到制动作用", {
          cls: "point-label",
          anchor: "end",
          fill: C.green,
          size: "9.8",
        }),

        svgText(180, 34, "同样偏左 1 米：一个向外偏、一个回到线内，转向方向相反", {
          cls: "chart-note",
          fill: C.teal,
        }),
      ].join("");
    }

    // Scene 3: 4 rulers together -> smooth damped settle
    const fourEl = $("scene-four-svg");
    if (fourEl) {
      const pts = [];
      for (let i = 0; i <= 48; i += 1) {
        const t = i / 48;
        const x = 36 + t * 290;
        const y = 158 - 78 * (1 + 2.4 * t) * Math.exp(-3.6 * t);
        pts.push({ x, y });
      }
      fourEl.innerHTML = [
        `<rect x="14" y="14" width="332" height="222" rx="12" fill="#fbfdff" />`,
        line(30, 158, 332, 158, "measure-line", `stroke="${C.red}"`),
        `<path d="${polyPath(pts)}" fill="none" stroke="${C.green}" stroke-width="3.2" />`,
        cartSvg(116, 126, -12, 8, C.green),
        `<rect x="164" y="54" width="164" height="68" rx="9" fill="#f5fbfa" stroke="#cbe5e0" />`,
        svgText(174, 71, "四个量一起使用：", {
          cls: "point-label",
          anchor: "start",
          fill: C.teal,
          size: "9.8",
        }),
        svgText(174, 88, "• 偏多远 + 车头歪多少 (负责拉回)", {
          cls: "chart-soft",
          anchor: "start",
          fill: C.inkSoft,
        }),
        svgText(174, 105, "• 横移快慢 + 转头快慢 (负责抑制摆动)", {
          cls: "chart-soft",
          anchor: "start",
          fill: C.green,
        }),
        svgText(180, 34, "有拉有刹：到中心线前提前回正，没有过冲", {
          cls: "chart-note",
          fill: C.green,
        }),
        svgText(180, 224, "变化快慢只需拿“这拍读数 − 上拍读数”就能算出来", {
          cls: "chart-soft",
          fill: C.inkSoft,
        }),
      ].join("");
    }
  }

  /* ---------- Step 2: Quadratic Bill Trade-off & Radius-1 Shrink Circle ---------- */

  const BILL_CASES = {
    balanced: {
      title: "均衡账本（在乎压线 = 心疼转向）：柔和切回，每拍乘 0.80，逐步趋于 0",
      decay: 0.8,
      poles: [
        { re: 0.8, im: 0.0 },
        { re: 0.62, im: 0.16 },
        { re: 0.62, im: -0.16 },
      ],
      curveFn: (t) => (1 + 2.6 * t) * Math.exp(-3.8 * t),
      steerLabel: "适中平顺（峰值约 10°）",
      settleLabel: "快而稳（零摆动过冲）",
      factorLabel: "最大缩放倍数 0.80 < 1（在圈内）",
      billNote: "倒推几十步后，账本给出的比例趋于稳定：既不会长期偏离路线，也不会大幅快速转动方向盘。",
    },
    heavy_err: {
      title: "重罚偏离（40 倍在乎压线）：转向动作大、快速回到中心线，缩放倍数为 0.56",
      decay: 0.56,
      poles: [
        { re: 0.52, im: 0.21 },
        { re: 0.52, im: -0.21 },
        { re: 0.35, im: 0.0 },
      ],
      curveFn: (t) => (1 + 3.2 * t) * Math.exp(-6.8 * t),
      steerLabel: "转向幅度大（方向盘大幅快速转动）",
      settleLabel: "快速回到中心线",
      factorLabel: "最大缩放倍数 0.56 < 1（在圈内）",
      billNote: "当账本把偏离看得很重、把转向看得很轻时，倒推得到的转向比例就会偏大。",
    },
    heavy_steer: {
      title: "心疼方向盘（500 倍心疼转向）：转向幅度很小，但缓慢贴回中心线",
      decay: 0.93,
      poles: [
        { re: 0.93, im: 0.0 },
        { re: 0.84, im: 0.06 },
        { re: 0.84, im: -0.06 },
      ],
      curveFn: (t) => Math.exp(-1.45 * t),
      steerLabel: "转向幅度很小（峰值不足 2°）",
      settleLabel: "缓慢漂回（长距离留偏）",
      factorLabel: "最大缩放倍数 0.93 < 1（贴近圈内边缘）",
      billNote: "当转向权重很大时，缩放倍数接近 0.93。它仍小于 1，最终会趋于 0，但每拍缩小得很少。",
    },
    unstable: {
      title: "反例：把比例设错后每拍放大 1.12 倍（落在半径 1 绿圈外），摆动越来越大",
      decay: 1.12,
      poles: [
        { re: 0.98, im: 0.54 },
        { re: 0.98, im: -0.54 },
      ],
      curveFn: (t) => Math.cos(t * Math.PI * 3.2) * Math.exp(0.85 * t) * 0.48,
      steerLabel: "左右摆动，转向幅度越来越大",
      settleLabel: "发散并冲出路面",
      factorLabel: "缩放倍数 1.12 > 1（落在圈外）",
      billNote: "每拍倍数大于 1（点落在半径 1 的圆圈外）时，1.12 连乘 20 拍会放大近 10 倍，车辆会偏离路线。",
    },
  };

  let curBillKey = "balanced";

  function renderBillDemo() {
    const svgEl = $("bill-svg");
    const readoutEl = $("bill-readout");
    const captionEl = $("bill-caption");
    if (!svgEl || !readoutEl || !captionEl) return;

    const c = BILL_CASES[curBillKey];
    const isBad = curBillKey === "unstable";

    let out = `<rect x="14" y="14" width="592" height="287" rx="14" fill="#ffffff" stroke="#e2ecf5" />`;
    out += svgText(310, 35, c.title, {
      cls: "chart-note",
      fill: isBad ? C.red : C.teal,
    });

    // Left panel: Recovery trajectory on straight road
    const lx = 34;
    const ly = 54;
    const lw = 318;
    const lh = 224;
    const midY = ly + 132;
    out += `<rect x="${lx}" y="${ly}" width="${lw}" height="${lh}" rx="11" fill="#fbfdff" stroke="#dde7f2" />`;
    out += svgText(lx + lw / 2, ly + 18, "地面纠偏轨迹（起点偏左 +1.0m）", {
      cls: "chart-soft",
      fill: C.inkSoft,
    });
    out += line(lx + 16, midY, lx + lw - 14, midY, "measure-line", `stroke="${C.red}"`);
    out += svgText(lx + lw - 18, midY + 15, "道路中心线 (偏差 = 0)", {
      cls: "chart-soft",
      anchor: "end",
      fill: C.red,
    });

    const pts = [];
    for (let i = 0; i <= 50; i += 1) {
      const t = i / 50;
      const x = lx + 20 + t * (lw - 38);
      const rawVal = c.curveFn(t);
      const clamped = Math.max(-1.05, Math.min(1.18, rawVal));
      const y = midY - clamped * 68;
      pts.push({ x, y });
    }
    out += `<path d="${polyPath(pts)}" fill="none" stroke="${
      isBad ? C.red : C.teal
    }" stroke-width="3.2" />`;
    out += `<circle cx="${pts[0].x.toFixed(1)}" cy="${pts[0].y.toFixed(1)}" r="4.8" fill="${C.ink}" />`;
    out += svgText(pts[0].x + 8, pts[0].y - 6, "起步偏左", {
      cls: "chart-soft",
      anchor: "start",
      fill: C.ink,
    });

    // Right panel: Radius = 1 Shrinkage Circle
    const rx = 368;
    const ry = 54;
    const rw = 220;
    const rh = 224;
    const cx = rx + rw / 2;
    const cy = ry + 124;
    const rUnit = 66;

    out += `<rect x="${rx}" y="${ry}" width="${rw}" height="${rh}" rx="11" fill="#fbfdff" stroke="#dde7f2" />`;
    out += svgText(cx, ry + 18, "半径 = 1 安全收缩圈", {
      cls: "chart-soft",
      fill: C.inkSoft,
    });

    // Outer pink danger halo + green radius-1 circle
    out += `<circle cx="${cx}" cy="${cy}" r="${(rUnit * 1.24).toFixed(1)}" fill="rgba(254,242,242,0.65)" />`;
    out += `<circle cx="${cx}" cy="${cy}" r="${rUnit}" fill="rgba(230,245,242,0.82)" stroke="${C.teal}" stroke-width="1.9" stroke-dasharray="5 3" />`;
    out += line(cx - rUnit - 16, cy, cx + rUnit + 16, cy, "axis-line");
    out += line(cx, cy - rUnit - 14, cx, cy + rUnit + 14, "axis-line");

    out += svgText(cx - rUnit, cy + 13, "-1", { cls: "chart-soft", fill: C.muted });
    out += svgText(cx + rUnit, cy + 13, "+1", { cls: "chart-soft", fill: C.muted });
    out += svgText(cx - 18, cy - rUnit + 20, "圈内 < 1", {
      cls: "point-label",
      fill: C.green,
      size: "9.5",
    });

    // Open-loop rim marker at (+1, 0)
    out += `<circle cx="${cx + rUnit}" cy="${cy}" r="3.8" fill="#fff" stroke="${C.amber}" stroke-width="1.8" />`;

    // Active poles
    c.poles.forEach((p) => {
      const px = cx + p.re * rUnit;
      const py = cy - p.im * rUnit;
      out += `<circle cx="${px.toFixed(1)}" cy="${py.toFixed(1)}" r="5.4" fill="${
        isBad ? C.red : C.teal
      }" stroke="#ffffff" stroke-width="1.6" />`;
    });

    out += svgText(
      cx,
      ry + rh - 12,
      isBad ? "跑出圆外 (>1)：每拍越乘越大" : `位于圆内 (${c.decay.toFixed(2)})：连乘趋于 0`,
      { cls: "point-label", fill: isBad ? C.red : C.green, size: "9.5" }
    );

    svgEl.innerHTML = out;

    readoutEl.innerHTML = `
      <div class="readout-item"><span>方向盘劳累程度</span><strong>${c.steerLabel}</strong></div>
      <div class="readout-item"><span>回线收敛表现</span><strong>${c.settleLabel}</strong></div>
      <div class="readout-item"><span>每拍误差缩放倍数</span><strong>${c.factorLabel}</strong></div>
      <div class="readout-item"><span>倒推账本需要手凑吗</span><strong>${isBad ? "人工设定错误比例导致失稳" : "不需要手工试凑，倒推自动收敛"}</strong></div>`;

    captionEl.textContent = c.billNote;

    document.querySelectorAll("[data-bill]").forEach((btn) => {
      btn.classList.toggle("is-active", btn.dataset.bill === curBillKey);
    });
  }

  /* ---------- Step 3: Sharp Curve — Why Pure Feedback Lags & Pre-Steer Carries 90% ---------- */

  let curCurveMode = "both";

  function renderCurveDemo() {
    const svgEl = $("curve-svg");
    const readoutEl = $("curve-readout");
    const captionEl = $("curve-caption");
    if (!svgEl || !readoutEl || !captionEl) return;

    let out = `<rect x="14" y="14" width="592" height="282" rx="14" fill="#ffffff" stroke="#e2ecf5" />`;

    // Reference sharp left bend: straight entry -> 130 deg tight left arc
    const refPts = [];
    for (let i = 0; i <= 16; i += 1) {
      refPts.push({ x: 64 + i * 11, y: 236 });
    }
    const cx = 240;
    const cy = 126;
    const R = 110;
    for (let i = 1; i <= 32; i += 1) {
      const ang = -Math.PI / 2 + (i / 32) * ((132 * Math.PI) / 180);
      refPts.push({
        x: cx + R * Math.cos(ang),
        y: cy - R * Math.sin(ang),
      });
    }

    // 1. Pure feedback trace: stays straight entering bend because error=0 -> swings wide outside!
    const fbOnlyPts = [];
    for (let i = 0; i <= 16; i += 1) {
      fbOnlyPts.push({ x: 64 + i * 11, y: 236 });
    }
    for (let i = 1; i <= 32; i += 1) {
      const frac = i / 32;
      const ang = -Math.PI / 2 + frac * ((126 * Math.PI) / 180);
      const rLag = R + 44 * Math.sin(Math.min(1, frac * 1.35) * Math.PI * 0.72);
      fbOnlyPts.push({
        x: cx + rLag * Math.cos(ang) + 14 * frac,
        y: cy - rLag * Math.sin(ang) + 8 * frac,
      });
    }

    // 2. Pure pre-steer (open-loop) with tiny 6 deg initial tilt -> drifts steadily off
    const ffOnlyPts = refPts.map((p, idx) => ({
      x: p.x + idx * 0.9,
      y: p.y + 16 + idx * 0.75,
    }));

    // 3. Pre-steer + Feedback: hugs reference bend tightly!
    const bothPts = refPts.map((p, idx) => ({
      x: p.x + (idx < 10 ? (10 - idx) * 0.3 : 0),
      y: p.y + (idx < 12 ? (12 - idx) * 1.1 : Math.sin(idx * 0.15) * 1.4),
    }));

    // Draw reference bend
    out += `<path d="${polyPath(refPts)}" fill="none" stroke="${C.red}" stroke-width="2.1" stroke-dasharray="6 4" />`;
    out += svgText(132, 268, "红色虚线 = 地图已知急左弯", {
      cls: "chart-soft",
      fill: C.red,
    });

    if (curCurveMode === "fb_only") {
      out += `<path d="${polyPath(bothPts)}" fill="none" stroke="rgba(15,118,110,0.22)" stroke-width="2" />`;
      out += `<path d="${polyPath(fbOnlyPts)}" fill="none" stroke="${C.orange}" stroke-width="3.4" />`;
      out += cartSvg(240, 236, 0, 0, C.orange);
      out += svgText(
        402,
        244,
        "入弯时偏差=0 → 纯反馈给出 0°，车辆向外偏",
        { cls: "point-label", anchor: "start", fill: C.orange, size: "9.5" }
      );
      out += svgText(
        310,
        35,
        "只靠偏差反馈：必须先向外偏出并积累较大偏差，才能得到转弯所需的转向角",
        { cls: "chart-note", fill: C.orange }
      );

      readoutEl.innerHTML = `
        <div class="readout-item"><span>刚压在弯心时转向角</span><strong>0°（没有偏差就不会转向）</strong></div>
        <div class="readout-item"><span>怎么才能转过弯</span><strong>靠车辆向外偏出、积累较大偏差</strong></div>
        <div class="readout-item"><span>过弯轨迹后果</span><strong>明显向外偏且滞后，急弯容易冲出弯道</strong></div>
        <div class="readout-item"><span>缺失的那一块</span><strong>按已知弯道半径提前给“预打角”</strong></div>`;
      captionEl.textContent =
        "纯反馈只在出现偏差后才动作：零误差时输出恒为零，面对持续弯曲的弯道会滞后。";
    } else if (curCurveMode === "ff_only") {
      out += `<path d="${polyPath(bothPts)}" fill="none" stroke="rgba(15,118,110,0.22)" stroke-width="2" />`;
      out += `<path d="${polyPath(ffOnlyPts)}" fill="none" stroke="${C.purple}" stroke-width="3.2" stroke-dasharray="5 3" />`;
      out += cartSvg(96, 250, -5, 0, C.purple);
      out += svgText(
        366,
        228,
        "起步稍偏一点没有人拉回 → 偏差一路累积",
        { cls: "point-label", anchor: "start", fill: C.purple, size: "9.8" }
      );
      out += svgText(
        310,
        35,
        "只靠弯道预打角（开环）：能算出弯道所需的转向角，但无法修正初始偏差与打滑",
        { cls: "chart-note", fill: C.purple }
      );

      readoutEl.innerHTML = `
        <div class="readout-item"><span>弯道主转角准确吗</span><strong>准（按轮距÷弯道半径算出）</strong></div>
        <div class="readout-item"><span>遇到起步微偏或侧风</span><strong>无法修正，偏差一路累积放大</strong></div>
        <div class="readout-item"><span>过弯轨迹后果</span><strong>整条轨迹偏离路线</strong></div>
        <div class="readout-item"><span>缺失的那一块</span><strong>需要四个量的最优偏差反馈</strong></div>`;
      captionEl.textContent =
        "只有预打角就像开环执行：按预先算好的角度转向，出现初始偏差或扰动后无法把它拉回。";
    } else {
      out += `<path d="${polyPath(fbOnlyPts)}" fill="none" stroke="rgba(194,65,12,0.25)" stroke-width="1.9" stroke-dasharray="4 3" />`;
      out += `<path d="${polyPath(bothPts)}" fill="none" stroke="${C.green}" stroke-width="3.5" />`;
      out += cartSvg(334, 174, 48, 22, C.green);

      // Mini geometric inset card on upper right
      out += `<rect x="394" y="58" width="194" height="86" rx="10" fill="#fffbeb" stroke="#f5d08a" />`;
      out += svgText(406, 76, "分工关系：", {
        cls: "point-label",
        anchor: "start",
        fill: C.amber,
        size: "9.8",
      });
      out += svgText(406, 95, "总转角 = 弯道预打角 + 偏差微调", {
        cls: "chart-soft",
        anchor: "start",
        fill: C.ink,
      });
      out += svgText(406, 113, "• 预打角 ≈ 前后轮距 ÷ 弯道半径", {
        cls: "chart-soft",
        anchor: "start",
        fill: C.amber,
      });
      out += svgText(406, 130, "• 反馈只修正几厘米的小残差", {
        cls: "chart-soft",
        anchor: "start",
        fill: C.green,
      });

      out += svgText(
        310,
        35,
        "预打角承担九成过弯转向 + 最优反馈修正小偏差 = 全程接近弯道中心",
        { cls: "chart-note", fill: C.green }
      );

      readoutEl.innerHTML = `
        <div class="readout-item"><span>弯道预打角（前馈）</span><strong>承担 90%+ 的已知弯道转向角</strong></div>
        <div class="readout-item"><span>最优偏差反馈</span><strong>只做 1°~2° 的微调</strong></div>
        <div class="readout-item"><span>零偏差时能转弯吗</span><strong>能。预打角给出过弯所需的转向角</strong></div>
        <div class="readout-item"><span>最终跟踪效果</span><strong>减少急弯时的外偏，贴合红色虚线</strong></div>`;
      captionEl.textContent =
        "把“已知的道路弯曲”交给几何预打角，把“未知的实时偏差”交给平方账本反馈，这就是跟踪控制中前馈与反馈的分工。";
    }

    svgEl.innerHTML = out;

    document.querySelectorAll("[data-curve]").forEach((btn) => {
      btn.classList.toggle("is-active", btn.dataset.curve === curCurveMode);
    });
  }

  /* ---------- Step 4: Speed Auto-Scheduling & Saturation / Myopia Boundary ---------- */

  function renderStep4Cards() {
    const speedEl = $("cost-speed-svg");
    if (speedEl) {
      const bars = [
        { lbl: "停车 0 m/s", val: 0, tag: "自动归 0", col: "#94a3b8" },
        { lbl: "慢速 1.5 m/s", val: 108, tag: "较大比例纠偏", col: C.teal },
        { lbl: "巡航 3 m/s", val: 58, tag: "适中稳健", col: C.green },
        { lbl: "高速 7 m/s", val: 26, tag: "自动减小比例防摆动", col: C.blue },
      ];
      const baseY = 176;
      const barHtml = bars
        .map((b, i) => {
          const bx = 34 + i * 64;
          const bh = Math.max(4, b.val);
          return (
            `<rect x="${bx}" y="${baseY - bh}" width="38" height="${bh}" rx="6" fill="${b.col}" opacity="0.86" />` +
            svgText(bx + 19, baseY - bh - 7, b.tag, {
              cls: "chart-soft",
              fill: b.col === "#94a3b8" ? C.inkSoft : b.col,
            }) +
            svgText(bx + 19, baseY + 15, b.lbl, { cls: "chart-soft", fill: C.inkSoft })
          );
        })
        .join("");

      speedEl.innerHTML = [
        `<rect x="10" y="10" width="280" height="200" rx="10" fill="#fbfdff" />`,
        svgText(150, 29, "每拍代入实时车速：车速越快，转向比例越小", {
          cls: "chart-note",
          fill: C.teal,
        }),
        line(24, baseY, 278, baseY, "axis-line"),
        barHtml,
        svgText(150, 204, "停车时比例为零，避免除零；高速时降低比例", {
          cls: "chart-soft",
          fill: C.muted,
        }),
      ].join("");
    }

    const limEl = $("cost-limit-svg");
    if (limEl) {
      limEl.innerHTML = [
        `<rect x="10" y="10" width="280" height="200" rx="10" fill="#fbfdff" />`,
        svgText(150, 29, "高速冲急弯：只看当前 + 转角到上限仍冲出弯道", {
          cls: "chart-note",
          fill: C.red,
        }),
        // Sharp hairpin reference
        `<path d="M 32 168 L 138 168 Q 204 168 204 106 Q 204 52 132 54" fill="none" stroke="${C.red}" stroke-width="2" stroke-dasharray="5 3" />`,
        // High-speed blowout trajectory
        `<path d="M 32 168 L 142 168 Q 228 166 258 96" fill="none" stroke="${C.orange}" stroke-width="3" />`,
        // Blue preview trajectory (next lesson MPC teaser)
        `<path d="M 32 168 Q 108 166 154 142 Q 194 114 184 78 Q 174 54 132 54" fill="none" stroke="${C.blue}" stroke-width="2.1" stroke-dasharray="4 3" />`,
        cartSvg(124, 168, 0, 0, C.orange, 24, 12),
        svgText(86, 185, "当前位置仍是直路，未提前减速", {
          cls: "chart-soft",
          fill: C.orange,
        }),
        svgText(264, 86, "转到上限仍冲出弯道", {
          cls: "point-label",
          anchor: "end",
          fill: C.red,
          size: "9.2",
        }),
        svgText(104, 78, "蓝虚线：提前看几步减速入弯", {
          cls: "chart-soft",
          fill: C.blue,
        }),
        svgText(150, 204, "补上“未来视野 + 转角硬上限”即为下一课预测控制", {
          cls: "chart-soft",
          fill: C.muted,
        }),
      ].join("");
    }
  }

  /* ---------- Events & Quiz ---------- */

  function bindEvents() {
    document.addEventListener("click", (ev) => {
      const billBtn = ev.target.closest("[data-bill]");
      if (billBtn) {
        curBillKey = billBtn.dataset.bill;
        renderBillDemo();
        return;
      }

      const curveBtn = ev.target.closest("[data-curve]");
      if (curveBtn) {
        curCurveMode = curveBtn.dataset.curve;
        renderCurveDemo();
        return;
      }

      const quizBtn = ev.target.closest("[data-quiz]");
      if (quizBtn) {
        const right = quizBtn.dataset.quiz === "right";
        document.querySelectorAll("[data-quiz]").forEach((b) => {
          b.classList.remove("is-correct", "is-wrong");
        });
        quizBtn.classList.add(right ? "is-correct" : "is-wrong");
        const fb = $("bill-quiz-feedback");
        if (fb) {
          fb.hidden = false;
          fb.className = `bridge-feedback ${right ? "is-correct" : "is-wrong"}`;
          fb.innerHTML = right
            ? "<strong>正确。</strong>平方有三个作用：① 左右偏离都变成正数，不会抵消；② 偏 3 米罚 9 分，偏 0.1 米罚 0.01 分；③ 平方代价求最小值对应一个线性方程，不需要网格穷举就能求出转向比例。"
            : "<strong>再想一下正负号：</strong>如果不平方直接相加，车在路左边偏 +3 米走十秒、再到路右边偏 -3 米走十秒，和等于 0 分。所以必须用平方消除正负抵消，并对大偏差给出更大的代价。";
        }
      }
    });
  }

  renderStep1Scenes();
  renderBillDemo();
  renderCurveDemo();
  renderStep4Cards();
  bindEvents();
})();
