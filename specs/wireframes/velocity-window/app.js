/* 14.5 Velocity-Space Arcs, Inertia Window & Receding-Step Scoring bridge.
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

  function cartSvg(x, y, yawDeg, color, w = 26, h = 14) {
    return (
      `<g transform="translate(${x.toFixed(1)} ${y.toFixed(1)}) rotate(${(-yawDeg).toFixed(1)})">` +
      `<rect x="${(-w / 2).toFixed(1)}" y="${(-h / 2).toFixed(1)}" width="${w}" height="${h}" rx="3" fill="rgba(15,118,110,0.18)" stroke="${color}" stroke-width="1.8" />` +
      `<line x1="0" y1="0" x2="${(w * 0.68).toFixed(1)}" y2="0" stroke="${color}" stroke-width="2" />` +
      `</g>`
    );
  }

  function rolloutArc(x0, y0, yawDeg0, vPxPerSec, wDegPerSec, durationSec = 2.6, steps = 26) {
    const pts = [{ x: x0, y: y0 }];
    let x = x0;
    let y = y0;
    let yaw = (yawDeg0 * Math.PI) / 180;
    const wRad = (wDegPerSec * Math.PI) / 180;
    const dt = durationSec / steps;
    for (let i = 0; i < steps; i += 1) {
      yaw += wRad * dt;
      x += vPxPerSec * Math.cos(yaw) * dt;
      y -= vPxPerSec * Math.sin(yaw) * dt;
      pts.push({ x, y });
    }
    return pts;
  }

  function polyPath(pts) {
    return pts
      .map((p, idx) => `${idx === 0 ? "M" : "L"} ${p.x.toFixed(1)} ${p.y.toFixed(1)}`)
      .join(" ");
  }

  /* ---------- Step 1: Kinked Polyline vs Control Pad vs Smooth Arcs ---------- */

  function drawStep1Scenes() {
    // Scene 1: 90-deg kinked polyline overshot by moving cart
    const kinkEl = $("scene-kink-svg");
    if (kinkEl) {
      kinkEl.innerHTML = [
        `<rect x="14" y="14" width="332" height="222" rx="12" fill="#fbfdff" />`,
        // Obstacle block on the right
        `<rect x="218" y="128" width="54" height="54" rx="8" fill="rgba(180,35,24,0.14)" stroke="${C.red}" stroke-width="1.6" />`,
        svgText(245, 159, "障碍箱", { cls: "point-label", fill: C.red, size: "10" }),
        // Planned sharp 90-degree blue polyline
        `<path d="M 52 162 L 184 162 L 184 62 L 296 62" fill="none" stroke="${C.blue}" stroke-width="2.1" stroke-dasharray="5 4" />`,
        // Actual inertia overshoot red curve crashing into box!
        `<path d="M 52 162 L 172 162 Q 214 162 232 142" fill="none" stroke="${C.red}" stroke-width="2.6" />`,
        cartSvg(86, 162, 0, C.inkSoft),
        `<circle cx="232" cy="142" r="5.5" fill="${C.red}" stroke="#fff" stroke-width="1.6" />`,
        svgText(180, 34, "地上画 90° 尖角：带速小车惯性冲出弯道撞箱！", {
          cls: "chart-note",
          fill: C.red,
        }),
        svgText(124, 92, "蓝虚线 = 理想直角折线", { cls: "chart-soft", fill: C.blue }),
        svgText(180, 224, "车轮无法零秒横移，尖角指令违背物理惯性", {
          cls: "chart-soft",
          fill: C.inkSoft,
        }),
      ].join("");
    }

    // Scene 2: 2D (forward speed, turn rate) control pad
    const padEl = $("scene-pad-svg");
    if (padEl) {
      const px = 64;
      const py = 54;
      const pw = 248;
      const ph = 144;
      const xZero = px + pw * 0.34;
      const yZero = py + ph * 0.5;
      const pts = [
        { x: px + pw * 0.88, y: yZero, col: C.teal, lbl: "直行" },
        { x: px + pw * 0.78, y: py + 28, col: C.green, lbl: "左弯" },
        { x: px + pw * 0.68, y: py + ph - 26, col: C.purple, lbl: "右弯" },
        { x: xZero, y: py + 24, col: C.amber, lbl: "原地左转" },
        { x: px + 28, y: py + ph - 32, col: C.orange, lbl: "倒车弧" },
      ];
      const dots = pts
        .map(
          (p) =>
            `<circle cx="${p.x.toFixed(1)}" cy="${p.y.toFixed(1)}" r="6" fill="${p.col}" stroke="#fff" stroke-width="1.6" />` +
            svgText(p.x, p.y - 10, p.lbl, { cls: "point-label", fill: p.col, size: "9.5" })
        )
        .join("");

      padEl.innerHTML = [
        `<rect x="14" y="14" width="332" height="222" rx="12" fill="#fbfdff" />`,
        `<rect x="${px}" y="${py}" width="${pw}" height="${ph}" rx="8" fill="#ffffff" stroke="#cbd6e4" stroke-width="1.4" stroke-dasharray="5 4" />`,
        line(xZero, py, xZero, py + ph, "axis-line"),
        line(px, yZero, px + pw, yZero, "axis-line"),
        dots,
        svgText(180, 34, "二维控制盘：每点都是电机能听懂的“油门+转向”", {
          cls: "chart-note",
          fill: C.teal,
        }),
        svgText(px + pw / 2, py + ph + 22, "横轴：倒车 ← 0 → 前进速度", {
          cls: "chart-soft",
          fill: C.inkSoft,
        }),
        svgText(32, yZero, "转向", { cls: "chart-soft", fill: C.inkSoft }),
      ].join("");
    }

    // Scene 3: Corresponding smooth circular arc fan on the ground
    const arcsEl = $("scene-arcs-svg");
    if (arcsEl) {
      const x0 = 112;
      const y0 = 152;
      const aStraight = rolloutArc(x0, y0, 12, 62, 0);
      const aLeft = rolloutArc(x0, y0, 12, 56, 26);
      const aRight = rolloutArc(x0, y0, 12, 50, -28);
      const aRev = rolloutArc(x0, y0, 12, -26, -20);

      arcsEl.innerHTML = [
        `<rect x="14" y="14" width="332" height="222" rx="12" fill="#fbfdff" />`,
        `<path d="${polyPath(aStraight)}" fill="none" stroke="${C.teal}" stroke-width="2.4" />`,
        `<path d="${polyPath(aLeft)}" fill="none" stroke="${C.green}" stroke-width="2.6" />`,
        `<path d="${polyPath(aRight)}" fill="none" stroke="${C.purple}" stroke-width="2.4" />`,
        `<path d="${polyPath(aRev)}" fill="none" stroke="${C.orange}" stroke-width="2.2" stroke-dasharray="4 3" />`,
        `<path d="M ${x0 + 18} ${y0 - 4} A 19 19 0 0 0 ${x0 + 2} ${y0 - 19}" fill="none" stroke="${C.amber}" stroke-width="2.2" />`,
        cartSvg(x0, y0, 12, C.ink),
        svgText(180, 34, "盘上 5 个点 → 地面 5 条与车头平顺相切的圆弧！", {
          cls: "chart-note",
          fill: C.green,
        }),
        svgText(172, 56, "左弯圆弧", { cls: "point-label", fill: C.green, size: "9.5" }),
        svgText(284, 118, "直行", { cls: "point-label", fill: C.teal, size: "9.5" }),
        svgText(246, 198, "右弯圆弧", { cls: "point-label", fill: C.purple, size: "9.5" }),
        svgText(56, 192, "倒车弧", { cls: "chart-soft", fill: C.orange }),
        svgText(180, 226, "转弯半径 = 前进速度 ÷ 转向快慢（天然平顺可执行）", {
          cls: "chart-soft",
          fill: C.inkSoft,
        }),
      ].join("");
    }
  }

  /* ---------- Step 2: Hardware Box vs Moving Inertia Box ---------- */

  // Illustrative clean bounds (distinct from Lesson 15 exact numbers):
  // Hardware max: forward [-0.4, +1.2], turn [-50, +50] deg/s;
  // Single-tick inertia reach: dv = +-0.15, dw = +-12 deg/s.
  const HW = { vMin: -0.4, vMax: 1.2, wMin: -50, wMax: 50 };
  const STEP_REACH = { dv: 0.15, dw: 12 };

  const WIN_CASES = {
    rest: {
      vCur: 0.0,
      wCur: 0,
      note: "刚起步时车速为 0：惯性小框套在原点周围 [-0.15, +0.15] × [-12°, +12°]，完全落在硬件大框内部，下一拍只能温和起步或原地微转。",
    },
    cruise: {
      vCur: 0.65,
      wCur: 20,
      note: "半速左转巡航时：小绿窗跟着当前速度搬到了 (0.65, +20°) 周围！下一拍绝不可能突然跳去左侧倒车区，只评估身边这一小块即可。",
    },
    corner_clip: {
      vCur: 1.14,
      wCur: 45,
      note: "贴近右上角极速时：惯性蓝框往右上方伸出了硬件天花板（1.29 > 1.20，57° > 50°），求交集自动把越界部分齐刷刷削平，既守惯性又不超速！",
    },
  };

  let curWinKey = "cruise";

  function renderWindowDemo() {
    const svgEl = $("win-svg");
    const readoutEl = $("win-readout");
    const captionEl = $("win-caption");
    if (!svgEl || !readoutEl || !captionEl) return;

    const c = WIN_CASES[curWinKey] || WIN_CASES.cruise;
    const vd = {
      v0: c.vCur - STEP_REACH.dv,
      v1: c.vCur + STEP_REACH.dv,
      w0: c.wCur - STEP_REACH.dw,
      w1: c.wCur + STEP_REACH.dw,
    };
    const dw = {
      v0: Math.max(HW.vMin, vd.v0),
      v1: Math.min(HW.vMax, vd.v1),
      w0: Math.max(HW.wMin, vd.w0),
      w1: Math.min(HW.wMax, vd.w1),
    };

    const left = 68;
    const top = 54;
    const pw = 516;
    const ph = 216;
    const toX = (v) => left + ((v - -0.6) / 2.05) * pw;
    const toY = (w) => top + ph - ((w - -65) / 130) * ph;

    let out = `<rect x="14" y="14" width="592" height="287" rx="14" fill="#ffffff" stroke="#e2ecf5" />`;

    [-0.4, 0.0, 0.4, 0.8, 1.2].forEach((gv) => {
      out += line(toX(gv), top, toX(gv), top + ph, "grid-line");
      out += svgText(toX(gv), top + ph + 16, `${gv.toFixed(1)}`, { cls: "axis-label" });
    });
    [-50, -25, 0, 25, 50].forEach((gw) => {
      out += line(left, toY(gw), left + pw, toY(gw), "grid-line");
      out += svgText(left - 8, toY(gw) + 3, `${gw}°`, { cls: "axis-label", anchor: "end" });
    });

    // Outer hardware box
    const hx0 = toX(HW.vMin);
    const hx1 = toX(HW.vMax);
    const hy0 = toY(HW.wMax);
    const hy1 = toY(HW.wMin);
    out += `<rect x="${hx0.toFixed(1)}" y="${hy0.toFixed(1)}" width="${(hx1 - hx0).toFixed(
      1
    )}" height="${(hy1 - hy0).toFixed(1)}" fill="rgba(148,163,184,0.10)" stroke="#64748b" stroke-width="1.8" stroke-dasharray="6 4" />`;
    out += svgText(hx0 + 10, hy0 + 18, "硬件极限大框（全盘固定天花板）", {
      cls: "point-label",
      fill: "#475569",
      anchor: "start",
      size: "10",
    });

    // Moving inertia box Vd (blue dashed)
    const vx0 = toX(vd.v0);
    const vx1 = toX(vd.v1);
    const vy0 = toY(vd.w1);
    const vy1 = toY(vd.w0);
    out += `<rect x="${vx0.toFixed(1)}" y="${vy0.toFixed(1)}" width="${(vx1 - vx0).toFixed(
      1
    )}" height="${(vy1 - vy0).toFixed(1)}" fill="rgba(29,78,216,0.11)" stroke="${C.blue}" stroke-width="1.8" stroke-dasharray="4 3" />`;

    // Clipped overlap green window
    const dx0 = toX(dw.v0);
    const dx1 = toX(dw.v1);
    const dy0 = toY(dw.w1);
    const dy1 = toY(dw.w0);
    out += `<rect x="${dx0.toFixed(1)}" y="${dy0.toFixed(1)}" width="${(dx1 - dx0).toFixed(
      1
    )}" height="${(dy1 - dy0).toFixed(1)}" fill="rgba(4,120,87,0.32)" stroke="${C.green}" stroke-width="2.4" />`;
    out += `<circle cx="${toX(c.vCur).toFixed(1)}" cy="${toY(c.wCur).toFixed(1)}" r="4.8" fill="${C.ink}" stroke="#fff" stroke-width="1.6" />`;

    const labelY = curWinKey === "corner_clip" ? dy1 + 18 : dy0 - 10;
    out += svgText(
      (dx0 + dx1) / 2,
      labelY,
      curWinKey === "corner_clip" ? "越界部分被大框齐平削掉！" : "当前重叠可达绿窗",
      { cls: "point-label", fill: C.green, size: "10" }
    );

    out += svgText(
      310,
      35,
      curWinKey === "corner_clip"
        ? "贴近极速边界：蓝框右上角冲出天花板，取重叠后自动削平越界区！"
        : "双框求重叠：小绿窗跟着当前黑点实时游走，窗外做不到的动作一概不看！",
      { cls: "chart-note", fill: C.teal }
    );

    svgEl.innerHTML = out;

    const areaPct = (
      (((dw.v1 - dw.v0) * (dw.w1 - dw.w0)) / ((HW.vMax - HW.vMin) * (HW.wMax - HW.wMin))) *
      100
    ).toFixed(1);

    readoutEl.innerHTML = `
      <div class="readout-item"><span>当前实时速度中心</span><strong>前进 ${c.vCur.toFixed(2)} · 转向 +${c.wCur}°/s</strong></div>
      <div class="readout-item"><span>单拍惯性小框（蓝）</span><strong>[${vd.v0.toFixed(2)}, ${vd.v1.toFixed(2)}] × [${vd.w0}°, ${vd.w1}°]</strong></div>
      <div class="readout-item"><span>重叠有效窗口（绿）</span><strong>[${dw.v0.toFixed(2)}, ${dw.v1.toFixed(2)}] × [${dw.w0}°, ${dw.w1}°]</strong></div>
      <div class="readout-item"><span>面积占全盘比例</span><strong>仅占全盘 ${areaPct}%（百倍提速！）</strong></div>`;

    captionEl.textContent = c.note;

    document.querySelectorAll("[data-win]").forEach((btn) => {
      btn.classList.toggle("is-active", btn.dataset.win === curWinKey);
    });
  }

  /* ---------- Step 3: Soft Cushion 1/r & Receding-Step S-Curve ---------- */

  let curScoreMode = "soft_cushion";

  function renderScoreDemo() {
    const svgEl = $("score-svg");
    const readoutEl = $("score-readout");
    const captionEl = $("score-caption");
    if (!svgEl || !readoutEl || !captionEl) return;

    let out = `<rect x="14" y="14" width="592" height="282" rx="14" fill="#ffffff" stroke="#e2ecf5" />`;

    if (curScoreMode !== "receding_s") {
      const isSoft = curScoreMode === "soft_cushion";
      const x0 = 104;
      const y0 = 224;
      const obX = 296;
      const obY = 166;
      const goalX = 528;
      const goalY = 74;

      // Candidate arcs:
      // 1. Colliding right arc
      const arcHit = rolloutArc(x0, y0, 22, 86, -3, 2.35);
      // 2. Razor-close grazing arc (passes 2px outside red ring!)
      const arcGraze = rolloutArc(x0, y0, 22, 88, 9.5, 2.35);
      // 3. Buffered smooth left-curving arc
      const arcSafe = rolloutArc(x0, y0, 22, 82, 22, 2.35);

      // Goal ray
      out += line(x0, y0, goalX, goalY, "measure-line", `stroke="rgba(29,78,216,0.28)"`);
      out += `<rect x="${goalX - 6}" y="${goalY - 6}" width="12" height="12" transform="rotate(45 ${goalX} ${goalY})" fill="${C.blue}" stroke="#fff" stroke-width="1.6" />`;
      out += svgText(goalX - 10, goalY - 14, "目标方向", { cls: "point-label", fill: C.blue, size: "10" });

      // Obstacle + hard collision ring + soft cushion halo
      if (isSoft) {
        out += `<circle cx="${obX}" cy="${obY}" r="74" fill="rgba(245,158,11,0.09)" stroke="rgba(180,83,9,0.28)" stroke-width="1.2" stroke-dasharray="4 4" />`;
      }
      out += `<circle cx="${obX}" cy="${obY}" r="42" fill="rgba(180,35,24,0.10)" stroke="${C.red}" stroke-width="1.6" stroke-dasharray="5 3" />`;
      out += `<circle cx="${obX}" cy="${obY}" r="6.5" fill="${C.ink}" stroke="#fff" stroke-width="1.6" />`;
      out += svgText(obX + 48, obY + 42, "碰撞红线 (撞入=出局)", {
        cls: "chart-soft",
        anchor: "start",
        fill: C.red,
      });

      // Draw 3 arcs
      out += `<path d="${polyPath(arcHit)}" fill="none" stroke="${C.red}" stroke-width="2" stroke-dasharray="4 3" />`;
      out += `<path d="${polyPath(arcGraze)}" fill="none" stroke="${
        isSoft ? C.orange : C.green
      }" stroke-width="${isSoft ? 2.1 : 3.4}" />`;
      out += `<path d="${polyPath(arcSafe)}" fill="none" stroke="${
        isSoft ? C.green : "#94a3b8"
      }" stroke-width="${isSoft ? 3.4 : 1.9}" ${isSoft ? "" : 'stroke-dasharray="4 3"'} />`;

      out += cartSvg(x0, y0, 22, C.ink);

      const tipGraze = arcGraze[arcGraze.length - 1];
      const tipSafe = arcSafe[arcSafe.length - 1];
      out += svgText(
        tipGraze.x + 10,
        tipGraze.y + 8,
        isSoft ? "擦边弧（倒数罚分高，落选）" : "擦边弧（差毫厘没撞 → 危险当选！）",
        { cls: "point-label", anchor: "start", fill: isSoft ? C.orange : C.red, size: "9.5" }
      );
      out += svgText(
        tipSafe.x - 10,
        tipSafe.y - 2,
        isSoft ? "留余量圆弧（最低分胜出 ★）" : "留余量圆弧（因略绕远落选）",
        { cls: "point-label", anchor: "end", fill: isSoft ? C.green : C.muted, size: "9.5" }
      );

      out += svgText(
        310,
        35,
        isSoft
          ? "硬出局 + 距离倒数软气垫：自动推开擦边险路，挑出既顺畅又留足余量的绿弧！"
          : "反例：如果没撞上一律记 0 分，贪对准目标的小车就会紧贴红圈头皮擦边狂奔！",
        { cls: "chart-note", fill: isSoft ? C.teal : C.red }
      );

      readoutEl.innerHTML = isSoft
        ? `
        <div class="readout-item"><span>碰红线圆弧</span><strong>直接判 ∞ 一票否决</strong></div>
        <div class="readout-item"><span>擦边弧最近余量</span><strong>仅剩 2 厘米 → 倒数罚分极重</strong></div>
        <div class="readout-item"><span>稳健绿弧最近余量</span><strong>留足 45 厘米 → 罚分温和胜出</strong></div>
        <div class="readout-item"><span>最终驾驶风格</span><strong>既快又稳，自觉绕开缓冲带</strong></div>`
        : `
        <div class="readout-item"><span>碰红线圆弧</span><strong>判 ∞ 淘汰</strong></div>
        <div class="readout-item"><span>擦边弧障碍罚分</span><strong>0 分（差 2 厘米没撞也算满分！）</strong></div>
        <div class="readout-item"><span>地面打滑一点点时</span><strong>当场刮蹭翻车！</strong></div>
        <div class="readout-item"><span>缺失的关键机制</span><strong>缺少“1 ÷ 最近距离”软气垫</strong></div>`;

      captionEl.textContent = isSoft
        ? "“硬红线保命、软气垫留余量”：哪怕两三条圆弧都没撞上，1 ÷ 最近距离也会温和地把车推向更宽敞的一侧。"
        : "没有软气垫时，算法眼里“离墙 1 毫米”和“离墙 3 米”同样都是 0 扣分，贪近道就会一路贴着障碍物头皮走！";
    } else {
      // Receding-horizon stitching: 4 consecutive short steps each projecting long fan arcs -> forms S-curve!
      const obs1 = { x: 235, y: 186 };
      const obs2 = { x: 392, y: 112 };
      const sWaypoints = [
        { x: 78, y: 214, yaw: 14, wLong: 24 },
        { x: 176, y: 170, yaw: 34, wLong: 4 },
        { x: 282, y: 122, yaw: 6, wLong: -24 },
        { x: 394, y: 162, yaw: -12, wLong: 22 },
        { x: 526, y: 118, yaw: 24, wLong: 0 },
      ];

      out += `<circle cx="${obs1.x}" cy="${obs1.y}" r="28" fill="rgba(180,35,24,0.10)" stroke="${C.red}" stroke-width="1.5" stroke-dasharray="4 3" />`;
      out += `<circle cx="${obs1.x}" cy="${obs1.y}" r="6" fill="${C.ink}" />`;
      out += `<circle cx="${obs2.x}" cy="${obs2.y}" r="28" fill="rgba(180,35,24,0.10)" stroke="${C.red}" stroke-width="1.5" stroke-dasharray="4 3" />`;
      out += `<circle cx="${obs2.x}" cy="${obs2.y}" r="6" fill="${C.ink}" />`;

      // Faint long lookahead arcs discarded after stepping 1 beat
      for (let i = 0; i < 4; i += 1) {
        const wp = sWaypoints[i];
        const longArc = rolloutArc(wp.x, wp.y, wp.yaw, 72, wp.wLong, 2.0);
        out += `<path d="${polyPath(longArc)}" fill="none" stroke="rgba(16,185,129,0.42)" stroke-width="1.7" stroke-dasharray="5 3" />`;
      }

      // Smooth S-curve executed path through sWaypoints
      out += `<path d="M 78 214 Q 130 198 176 170 Q 228 132 282 122 Q 338 142 394 162 Q 462 158 526 118" fill="none" stroke="${C.teal}" stroke-width="3.4" />`;
      sWaypoints.forEach((wp, idx) => {
        out += `<circle cx="${wp.x}" cy="${wp.y}" r="4.8" fill="${
          idx === 4 ? C.green : C.teal
        }" stroke="#fff" stroke-width="1.5" />`;
      });
      out += cartSvg(282, 122, 6, C.green);

      out += svgText(
        310,
        35,
        "每拍用单段绿虚弧往前探路，却只走实线一小步就重算 → 单圆弧自然拼成灵巧 S 弯！",
        { cls: "chart-note", fill: C.teal }
      );
      out += svgText(218, 86, "绿虚线 = 探路长圆弧（走完首拍即重算）", {
        cls: "chart-soft",
        fill: C.green,
      });
      out += svgText(432, 236, "青粗线 = 逐拍拼接出的真实 S 形绕桩路线", {
        cls: "point-label",
        fill: C.teal,
        size: "9.5",
      });

      readoutEl.innerHTML = `
        <div class="readout-item"><span>单次探路曲线形状</span><strong>固定曲率圆弧（算起来极快）</strong></div>
        <div class="readout-item"><span>每次实际采纳时长</span><strong>只迈开头一小拍，立刻重新感知</strong></div>
        <div class="readout-item"><span>多拍连起来的轨迹</span><strong>左绕右闪的任意光滑 S 弯！</strong></div>
        <div class="readout-item"><span>遇到突然冒出的行人</span><strong>下一拍当场换弧避让，绝不死板</strong></div>`;

      captionEl.textContent =
        "探路要看远（留够转弯和刹车的提前量），迈步要够短（每拍根据新位置重挑曲率），简单圆弧就活了！";
    }

    svgEl.innerHTML = out;
    document.querySelectorAll("[data-score]").forEach((btn) => {
      btn.classList.toggle("is-active", btn.dataset.score === curScoreMode);
    });
  }

  /* ---------- Step 4: Driver-Seat Box Check & U-Pocket Trap ---------- */

  function drawBoundaryCards() {
    const boxEl = $("cost-box-svg");
    if (boxEl) {
      boxEl.innerHTML = [
        `<rect x="10" y="10" width="280" height="200" rx="10" fill="#fbfdff" />`,
        // Two gate pillars
        `<circle cx="112" cy="84" r="7" fill="${C.ink}" stroke="#fff" stroke-width="1.6" />`,
        `<circle cx="184" cy="144" r="7" fill="${C.ink}" stroke="#fff" stroke-width="1.6" />`,
        // Oversized bounding circle (red dashed) hitting both pillars!
        `<circle cx="148" cy="114" r="48" fill="rgba(180,35,24,0.06)" stroke="${C.red}" stroke-width="1.5" stroke-dasharray="4 3" />`,
        // Tilted sleek rectangular car slipping right through!
        cartSvg(148, 114, 40, C.green, 56, 24),
        svgText(150, 34, "红虚圆卡住门柱 vs 绿窄车换算前后左右丝滑过门！", {
          cls: "chart-note",
          fill: C.green,
          size: "9.5",
        }),
        svgText(72, 166, "虚胖外接圆误判撞门", { cls: "chart-soft", fill: C.red }),
        svgText(150, 198, "坐进驾驶座比长宽，不冤枉任何一条好通道", {
          cls: "chart-soft",
          fill: C.inkSoft,
        }),
      ].join("");
    }

    const uEl = $("cost-utrap-svg");
    if (uEl) {
      uEl.innerHTML = [
        `<rect x="10" y="10" width="280" height="200" rx="10" fill="#fbfdff" />`,
        // Goal at top-right (242, 52)
        `<rect x="236" y="46" width="12" height="12" transform="rotate(45 242 52)" fill="${C.blue}" stroke="#fff" stroke-width="1.5" />`,
        svgText(242, 36, "终点", { cls: "point-label", fill: C.blue, size: "9.5" }),
        // U-shaped concave wall blocking middle
        `<path d="M 118 76 L 178 76 L 178 142 L 118 142" fill="none" stroke="${C.red}" stroke-width="5" stroke-linecap="round" stroke-linejoin="round" opacity="0.65" />`,
        // Orange local-only path lured into pocket
        `<path d="M 44 166 Q 98 136 154 110 Q 162 98 146 104" fill="none" stroke="${C.orange}" stroke-width="2.4" />`,
        `<circle cx="148" cy="104" r="5" fill="${C.red}" stroke="#fff" stroke-width="1.4" />`,
        // Blue global planner bypass path
        `<path d="M 44 166 Q 68 54 156 50 Q 204 48 234 52" fill="none" stroke="${C.blue}" stroke-width="2" stroke-dasharray="5 3" />`,
        svgText(118, 34, "蓝虚线：全局规划绕墙指路", { cls: "chart-soft", fill: C.blue }),
        svgText(146, 162, "橙线：纯局部钻进口袋受困", { cls: "point-label", fill: C.orange, size: "9.5" }),
        svgText(150, 198, "全局指大路 + 局部挑圆弧 = 现代导航标准搭档", {
          cls: "chart-soft",
          fill: C.inkSoft,
        }),
      ].join("");
    }
  }

  /* ---------- Events ---------- */

  document.addEventListener("click", (ev) => {
    const wBtn = ev.target.closest("[data-win]");
    if (wBtn) {
      curWinKey = wBtn.dataset.win;
      renderWindowDemo();
      return;
    }

    const sBtn = ev.target.closest("[data-score]");
    if (sBtn) {
      curScoreMode = sBtn.dataset.score;
      renderScoreDemo();
      return;
    }

    const quizBtn = ev.target.closest("[data-quiz]");
    if (quizBtn) {
      const choice = quizBtn.dataset.quiz;
      const fb = $("win-quiz-feedback");
      document.querySelectorAll("[data-quiz]").forEach((btn) => {
        btn.classList.remove("is-correct", "is-wrong");
      });
      if (choice === "right") {
        quizBtn.classList.add("is-correct");
        fb.hidden = false;
        fb.className = "bridge-feedback is-good";
        fb.innerHTML =
          "<strong>答到根子上了！</strong>惯性小框首先是<strong>物理真实性护栏</strong>——不让算法挑出电机这一拍根本做不到的幻觉动作，顺带还白赚了几百倍的提速！";
      } else {
        quizBtn.classList.add("is-wrong");
        fb.hidden = false;
        fb.className = "bridge-feedback is-bad";
        fb.innerHTML =
          "<strong>再想一步：</strong>如果小车正往前猛跑，你却命令电机零秒变成倒车，电机根本刹不住，车子在现实里会直接冲出去撞墙！";
      }
    }
  });

  drawStep1Scenes();
  renderWindowDemo();
  renderScoreDemo();
  drawBoundaryCards();
})();
