/* 11.5 Precision Addition & Observation-Driven Proposal bridge.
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
    purple: "#6d28d9",
    blue: "#1d4ed8",
    green: "#047857",
    red: "#b42318",
  };

  function mulberry32(seed) {
    let a = seed >>> 0;
    return function random() {
      a = (a + 0x6d2b79f5) | 0;
      let t = Math.imul(a ^ (a >>> 15), 1 | a);
      t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
      return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
    };
  }

  function normalPair(random) {
    const u = Math.max(random(), 1e-9);
    const v = random();
    const r = Math.sqrt(-2 * Math.log(u));
    return [r * Math.cos(2 * Math.PI * v), r * Math.sin(2 * Math.PI * v)];
  }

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

  /* ---------- Step 1: Three Proposal Mismatch Scenes ---------- */

  const DART_PTS = (() => {
    const rand = mulberry32(77);
    const pts = [];
    for (let i = 0; i < 18; i += 1) {
      const [ux, uy] = normalPair(rand);
      pts.push({ x: 165 + ux * 46, y: 122 + uy * 38 });
    }
    return pts;
  })();

  function drawProposalScenes() {
    // Anchor at (290, 212), target arc radius = 148px passing near (182, 110)
    const ax = 290;
    const ay = 212;
    const rTarget = 148;

    const wideEl = $("scene-wide-svg");
    if (wideEl) {
      let hits = 0;
      let dots = "";
      DART_PTS.forEach((p) => {
        const d = Math.hypot(p.x - ax, p.y - ay);
        const ok = Math.abs(d - rTarget) <= 34;
        if (ok) hits += 1;
        dots += `<circle cx="${p.x.toFixed(1)}" cy="${p.y.toFixed(1)}" r="4.2" fill="${
          ok ? C.green : "rgba(180,35,24,0.45)"
        }" stroke="#fff" stroke-width="1.2" />`;
      });
      wideEl.innerHTML = [
        `<rect x="14" y="14" width="332" height="222" rx="12" fill="#fbfdff" />`,
        `<clipPath id="clip-s1"><rect x="14" y="14" width="332" height="222" rx="12" /></clipPath>`,
        `<g clip-path="url(#clip-s1)">`,
        `<circle cx="${ax}" cy="${ay}" r="${rTarget}" fill="none" stroke="rgba(4,120,87,0.16)" stroke-width="68" />`,
        `<circle cx="${ax}" cy="${ay}" r="${rTarget}" fill="none" stroke="${C.green}" stroke-width="1.5" stroke-dasharray="5 4" />`,
        `<ellipse cx="165" cy="122" rx="76" ry="62" fill="none" stroke="#94a3b8" stroke-width="1.4" stroke-dasharray="4 4" />`,
        dots,
        `<rect x="${ax - 6}" y="${ay - 6}" width="12" height="12" transform="rotate(45 ${ax} ${ay})" fill="${C.amber}" stroke="#fff" stroke-width="1.5" />`,
        `</g>`,
        svgText(180, 34, `宽容靶带：${hits} / ${DART_PTS.length} 个盲撒分身命中`, {
          cls: "chart-note",
          fill: C.green,
        }),
        svgText(278, 228, "老路标", { cls: "chart-soft", fill: C.amber, anchor: "end" }),
      ].join("");
    }

    const peakedEl = $("scene-peaked-svg");
    if (peakedEl) {
      let hits = 0;
      let dots = "";
      DART_PTS.forEach((p) => {
        const d = Math.hypot(p.x - ax, p.y - ay);
        const ok = Math.abs(d - rTarget) <= 7.5;
        if (ok) hits += 1;
        dots += `<circle cx="${p.x.toFixed(1)}" cy="${p.y.toFixed(1)}" r="4.2" fill="${
          ok ? C.green : "rgba(180,35,24,0.52)"
        }" stroke="#fff" stroke-width="1.2" />`;
      });
      peakedEl.innerHTML = [
        `<rect x="14" y="14" width="332" height="222" rx="12" fill="#fbfdff" />`,
        `<clipPath id="clip-s2"><rect x="14" y="14" width="332" height="222" rx="12" /></clipPath>`,
        `<g clip-path="url(#clip-s2)">`,
        `<circle cx="${ax}" cy="${ay}" r="${rTarget}" fill="none" stroke="rgba(4,120,87,0.22)" stroke-width="15" />`,
        `<circle cx="${ax}" cy="${ay}" r="${rTarget}" fill="none" stroke="${C.green}" stroke-width="1.6" stroke-dasharray="5 4" />`,
        `<ellipse cx="165" cy="122" rx="76" ry="62" fill="none" stroke="#94a3b8" stroke-width="1.4" stroke-dasharray="4 4" />`,
        dots,
        `<rect x="${ax - 6}" y="${ay - 6}" width="12" height="12" transform="rotate(45 ${ax} ${ay})" fill="${C.amber}" stroke="#fff" stroke-width="1.5" />`,
        `</g>`,
        svgText(180, 34, `极窄激光带：仅 ${hits} / ${DART_PTS.length} 个侥幸踩线，其余全废！`, {
          cls: "chart-note",
          fill: C.red,
        }),
        svgText(278, 228, "老路标", { cls: "chart-soft", fill: C.amber, anchor: "end" }),
      ].join("");
    }

    const pulledEl = $("scene-pulled-svg");
    if (pulledEl) {
      let content = "";
      DART_PTS.slice(0, 10).forEach((p) => {
        const dx = p.x - ax;
        const dy = p.y - ay;
        const d = Math.hypot(dx, dy) || 1;
        // Pull 88% of the radial error onto the narrow arc
        const dNew = d + 0.88 * (rTarget - d);
        const nx = ax + (dx / d) * dNew;
        const ny = ay + (dy / d) * dNew;
        content += `<circle cx="${p.x.toFixed(1)}" cy="${p.y.toFixed(1)}" r="2.8" fill="#94a3b8" opacity="0.55" />`;
        content += arrowSvg(p.x, p.y, nx, ny, "rgba(15,118,110,0.62)", 1.5);
        content += `<circle cx="${nx.toFixed(1)}" cy="${ny.toFixed(1)}" r="4.5" fill="${C.green}" stroke="#fff" stroke-width="1.3" />`;
      });
      pulledEl.innerHTML = [
        `<rect x="14" y="14" width="332" height="222" rx="12" fill="#fbfdff" />`,
        `<clipPath id="clip-s3"><rect x="14" y="14" width="332" height="222" rx="12" /></clipPath>`,
        `<g clip-path="url(#clip-s3)">`,
        `<circle cx="${ax}" cy="${ay}" r="${rTarget}" fill="none" stroke="rgba(4,120,87,0.22)" stroke-width="15" />`,
        `<circle cx="${ax}" cy="${ay}" r="${rTarget}" fill="none" stroke="${C.green}" stroke-width="1.6" stroke-dasharray="5 4" />`,
        content,
        `<rect x="${ax - 6}" y="${ay - 6}" width="12" height="12" transform="rotate(45 ${ax} ${ay})" fill="${C.amber}" stroke="#fff" stroke-width="1.5" />`,
        `</g>`,
        svgText(180, 34, "先看读数拉一把：10 / 10 全员落进窄靶带！", {
          cls: "chart-note",
          fill: C.teal,
        }),
        svgText(278, 228, "老路标", { cls: "chart-soft", fill: C.amber, anchor: "end" }),
      ].join("");
    }
  }

  /* ---------- Step 2: Interactive Precision Addition Tug-of-War ---------- */

  const CASES = {
    pull_strong: {
      priorMean: 4.0,
      priorVar: 1.6,
      obsMean: 6.0,
      obsVar: 0.25,
      note: "自己原本范围较宽（方差 1.60 → 把握度 0.63），而定准的老锚点读数很硬（方差 0.25 → 把握度 4.00）。合并总把握度 = 4.63，新位置被大步拉走 1.73 米，落到 5.73 米！",
    },
    stubborn: {
      priorMean: 4.0,
      priorVar: 0.05,
      obsMean: 6.0,
      obsVar: 0.80,
      note: "自己原来的范围已经缩得极小（方差 0.05 → 把握度高达 20.0！），而本次读数把握度只有 1.25。拔河结果几乎听原位置的，只微移 0.12 米！",
    },
    fuzzy_lm: {
      priorMean: 4.0,
      priorVar: 1.2,
      obsMean: 6.0,
      obsVar: 12.0,
      note: "虽然自己不算很准（把握度 0.83），但看到的那颗路标刚记下不久、自己还晃得厉害（综合方差 12.0 → 读数把握度仅 0.08）！连自己在哪都没定准的路标，只拉动了 0.18 米。",
    },
  };

  let curCaseKey = "pull_strong";

  function gaussCurvePath(viewX, baseY, peakScale, mean, variance) {
    const sd = Math.sqrt(variance);
    let d = "";
    for (let i = 0; i <= 120; i += 1) {
      const xVal = 1.5 + (i / 120) * 6.5;
      const z = (xVal - mean) / sd;
      const density = (1 / (sd * Math.sqrt(2 * Math.PI))) * Math.exp(-0.5 * z * z);
      const px = viewX(xVal);
      const py = baseY - Math.min(155, density * peakScale);
      d += `${i === 0 ? "M" : "L"} ${px.toFixed(1)} ${py.toFixed(1)} `;
    }
    return d;
  }

  function renderPrecisionDemo() {
    const svgEl = $("precision-svg");
    const readoutEl = $("precision-readout");
    const captionEl = $("precision-caption");
    if (!svgEl || !readoutEl || !captionEl) return;

    const c = CASES[curCaseKey] || CASES.pull_strong;
    const precPrior = 1 / c.priorVar;
    const precObs = 1 / c.obsVar;
    const precTotal = precPrior + precObs;
    const newVar = 1 / precTotal;
    const pullRatio = precObs / precTotal;
    const shift = pullRatio * (c.obsMean - c.priorMean);
    const newMean = c.priorMean + shift;

    const left = 54;
    const right = 584;
    const baseY = 212;
    const toX = (v) => left + ((v - 1.5) / 6.5) * (right - left);

    let out = `<rect x="14" y="14" width="592" height="292" rx="14" fill="#ffffff" stroke="#e2ecf5" />`;
    out += line(left, baseY, right, baseY, "axis-line");
    [2, 3, 4, 5, 6, 7, 8].forEach((tk) => {
      const tx = toX(tk);
      out += line(tx, 44, tx, baseY, "grid-line");
      out += svgText(tx, baseY + 16, `${tk}.0m`, { cls: "axis-label" });
    });

    const pPath = gaussCurvePath(toX, baseY, 105, c.priorMean, c.priorVar);
    const oPath = gaussCurvePath(toX, baseY, 105, c.obsMean, c.obsVar);
    const fPath = gaussCurvePath(toX, baseY, 105, newMean, newVar);

    out += `<path d="${pPath}" fill="none" stroke="#64748b" stroke-width="2" stroke-dasharray="5 4" />`;
    out += `<path d="${oPath}" fill="none" stroke="${C.amber}" stroke-width="2" stroke-dasharray="4 3" />`;
    out += `<path d="${fPath}" fill="none" stroke="${C.green}" stroke-width="2.8" />`;

    // Bottom tug-of-war bar at y = 262
    const barY = 264;
    const xPrior = toX(c.priorMean);
    const xObs = toX(c.obsMean);
    const xNew = toX(newMean);

    out += line(xPrior, barY, xObs, barY, "measure-line", `stroke="#cbd5e1"`);
    if (Math.abs(xNew - xPrior) > 6) {
      out += arrowSvg(xPrior, barY, xNew, barY, C.green, 2.6);
    }
    out += `<circle cx="${xPrior.toFixed(1)}" cy="${barY}" r="5.5" fill="#64748b" stroke="#fff" stroke-width="1.8" />`;
    out += `<circle cx="${xObs.toFixed(1)}" cy="${barY}" r="5.5" fill="${C.amber}" stroke="#fff" stroke-width="1.8" />`;
    out += `<circle cx="${xNew.toFixed(1)}" cy="${barY}" r="6.8" fill="${C.green}" stroke="#fff" stroke-width="2" />`;

    out += svgText(xPrior, barY + 21, `原位置 ${c.priorMean.toFixed(1)}m`, {
      cls: "chart-soft",
      fill: "#475569",
    });
    out += svgText(xObs, barY + 21, `读数指向 ${c.obsMean.toFixed(1)}m`, {
      cls: "chart-soft",
      fill: C.amber,
    });
    out += svgText(xNew, barY - 13, `合成 ${newMean.toFixed(2)}m (拉动 +${shift.toFixed(2)}m)`, {
      cls: "point-label",
      fill: C.green,
    });

    out += svgText(
      310,
      36,
      `原把握度 ${precPrior.toFixed(2)} + 读数把握度 ${precObs.toFixed(2)} = 总把握度 ${precTotal.toFixed(2)}（读数占 ${(pullRatio * 100).toFixed(0)}% 话语权）`,
      { cls: "chart-note", fill: C.teal }
    );

    svgEl.innerHTML = out;

    readoutEl.innerHTML = `
      <div class="readout-item"><span>原位置方差 → 原把握度</span><strong>${c.priorVar.toFixed(2)} → ${precPrior.toFixed(2)}</strong></div>
      <div class="readout-item"><span>读数总方差 → 读数把握度</span><strong>${c.obsVar.toFixed(2)} → ${precObs.toFixed(2)}</strong></div>
      <div class="readout-item"><span>相加后总把握度 → 新方差</span><strong>${precTotal.toFixed(2)} → ${newVar.toFixed(3)}（更窄！）</strong></div>
      <div class="readout-item"><span>主动拉动距离</span><strong>+${shift.toFixed(2)} m（落至 ${newMean.toFixed(2)} m）</strong></div>`;

    captionEl.textContent = c.note;

    document.querySelectorAll("[data-case]").forEach((btn) => {
      btn.classList.toggle("is-active", btn.dataset.case === curCaseKey);
    });
  }

  /* ---------- Step 3: Geometric Lever (Range & Bearing -> Pose & Heading) ---------- */

  let curLever = "both";

  function drawCarSvg(x, y, yawDeg, color, alpha = 1) {
    const rad = (yawDeg * Math.PI) / 180;
    const tx = x + Math.cos(rad) * 24;
    const ty = y - Math.sin(rad) * 24;
    return (
      `<g opacity="${alpha}">` +
      arrowSvg(x, y, tx, ty, color, 2.4) +
      `<circle cx="${x.toFixed(1)}" cy="${y.toFixed(1)}" r="7" fill="${color}" stroke="#fff" stroke-width="2" />` +
      `</g>`
    );
  }

  function renderLeverDemo() {
    const svgEl = $("lever-svg");
    const captionEl = $("lever-caption");
    if (!svgEl || !captionEl) return;

    // Landmark at (468, 92); Drifted prior car at (170, 232)
    const lx = 468;
    const ly = 92;
    const ox = 170;
    const oy = 232;
    const trueSightDeg = (Math.atan2(oy - ly, lx - ox) * 180) / Math.PI; // ~25.1 deg

    let nx = ox;
    let ny = oy;
    let oldYaw = trueSightDeg;
    let newYaw = trueSightDeg;
    let title = "";
    let cap = "";

    if (curLever === "range") {
      nx = ox + (lx - ox) * 0.28;
      ny = oy + (ly - oy) * 0.28;
      oldYaw = trueSightDeg;
      newYaw = trueSightDeg;
      title = "实测距离比预期短 → 顺着视线把车往老路标拉近，车头角不变";
      cap = "车迎着路标靠近 1 米，距离就缩短 1 米；所以当激光说“实际离路标更近”时，变化率杠杆直接顺着视线把车拉过去。";
    } else if (curLever === "bearing") {
      nx = ox;
      ny = oy;
      oldYaw = trueSightDeg - 26;
      newYaw = trueSightDeg;
      title = "距离已对准、但实测目标更靠车头正前 → 原地逆时针转正车头 +26°！";
      cap = "原地左转不改变圆心距离（距离变化率 = 0），只 1:1 改变相对车头夹角（角度变化率 = -1），所以角度差能精准扶正车头而不弄乱距离。";
    } else {
      nx = ox + (lx - ox) * 0.26;
      ny = oy + (ly - oy) * 0.26;
      oldYaw = trueSightDeg - 24;
      newYaw = trueSightDeg;
      title = "距离嫌远 + 车头偏右 → 一拍同时沿视线拉近位置并逆时针掰正车头！";
      cap = "把距离和相对夹角两项偏差合在一起，既能把漂远的分身拉回等距弧上，又能当场把歪掉的车头掰正——这就是第 12 课单拍牵引的几何全貌。";
    }

    const rNew = Math.hypot(lx - nx, ly - ny);

    let out = `<rect x="14" y="14" width="592" height="292" rx="14" fill="#ffffff" stroke="#e2ecf5" />`;
    out += `<clipPath id="clip-lever"><rect x="14" y="14" width="592" height="292" rx="14" /></clipPath>`;
    out += `<g clip-path="url(#clip-lever)">`;
    out += `<circle cx="${lx}" cy="${ly}" r="${rNew.toFixed(1)}" fill="none" stroke="rgba(4,120,87,0.14)" stroke-width="18" />`;
    out += `<circle cx="${lx}" cy="${ly}" r="${rNew.toFixed(1)}" fill="none" stroke="${C.green}" stroke-width="1.5" stroke-dasharray="5 4" />`;
    out += line(ox, oy, lx, ly, "measure-line", `stroke="#94a3b8"`);
    if (curLever !== "bearing") {
      out += line(nx, ny, lx, ly, "measure-line", `stroke="${C.green}"`);
      out += arrowSvg(ox, oy, nx - 8, ny + 4, C.teal, 2.6);
    } else {
      // Rotation arc indicator
      out += `<path d="M ${ox + 34} ${oy + 4} A 34 34 0 0 0 ${ox + 30} ${oy - 16}" fill="none" stroke="${C.purple}" stroke-width="2.2" />`;
      out += svgText(ox + 78, oy - 4, "原地转正 +26°", { cls: "point-label", fill: C.purple });
    }
    out += drawCarSvg(ox, oy, oldYaw, "#64748b", 0.55);
    out += drawCarSvg(nx, ny, newYaw, C.green, 1.0);
    out += `<rect x="${lx - 7}" y="${ly - 7}" width="14" height="14" transform="rotate(45 ${lx} ${ly})" fill="${C.amber}" stroke="#fff" stroke-width="1.8" />`;
    out += `</g>`;

    out += svgText(310, 38, title, { cls: "chart-note", fill: C.teal });
    out += svgText(lx, ly - 18, "已知老锚点", { cls: "point-label", fill: C.amber });
    out += svgText(ox - 12, oy + 24, "试走原位", { cls: "chart-soft", fill: "#475569" });
    if (curLever !== "bearing") {
      out += svgText(nx + 16, ny + 26, "牵引后新位姿", { cls: "point-label", fill: C.green });
    }

    svgEl.innerHTML = out;
    captionEl.textContent = cap;

    document.querySelectorAll("[data-lever]").forEach((btn) => {
      btn.classList.toggle("is-active", btn.dataset.lever === curLever);
    });
  }

  /* ---------- Step 4: Two Boundary Counterexamples ---------- */

  function drawBoundaryCards() {
    const newLmEl = $("cost-newlm-svg");
    if (newLmEl) {
      newLmEl.innerHTML = [
        `<rect x="10" y="10" width="280" height="200" rx="10" fill="#fbfdff" />`,
        arrowSvg(86, 158, 206, 68, C.amber, 2),
        `<circle cx="86" cy="158" r="7" fill="${C.blue}" stroke="#fff" stroke-width="2" />`,
        `<circle cx="212" cy="64" r="18" fill="rgba(180,83,9,0.10)" stroke="${C.amber}" stroke-width="1.5" stroke-dasharray="4 3" />`,
        `<text x="212" y="68" class="point-label" text-anchor="middle" fill="${C.amber}">?</text>`,
        svgText(86, 182, "当前分身车位", { cls: "chart-soft", fill: C.blue }),
        svgText(212, 36, "首次见到的陌生目标", { cls: "point-label", fill: C.amber, size: "9.5" }),
        svgText(150, 128, "初值由车位现算 → 读数差 = 0", { cls: "chart-note", fill: C.red, size: "9.5" }),
        svgText(150, 198, "无旧坐标可对照，只能建账、不能拉车", { cls: "chart-soft", fill: C.inkSoft }),
      ].join("");
    }

    const histEl = $("cost-history-svg");
    if (histEl) {
      histEl.innerHTML = [
        `<rect x="10" y="10" width="280" height="200" rx="10" fill="#fbfdff" />`,
        // True smooth arc vs early frozen kinked ancestor path
        `<path d="M 38 172 Q 120 58 248 84" fill="none" stroke="${C.blue}" stroke-width="1.8" stroke-dasharray="5 4" />`,
        `<path d="M 38 172 Q 112 128 176 112" fill="none" stroke="${C.red}" stroke-width="2.3" />`,
        `<path d="M 176 112 L 238 88" fill="none" stroke="${C.green}" stroke-width="2.4" />`,
        `<circle cx="242" cy="86" r="6" fill="${C.green}" stroke="#fff" stroke-width="1.6" />`,
        svgText(104, 150, "早期弯路已同源固化", { cls: "chart-note", fill: C.red, size: "9.5" }),
        svgText(224, 62, "当拍落点已拉准", { cls: "chart-note", fill: C.green, size: "9.5" }),
        svgText(150, 198, "想把整条旧轨迹重新绷直 → 第 13 课图优化", { cls: "chart-soft", fill: C.inkSoft }),
      ].join("");
    }
  }

  /* ---------- Events ---------- */

  document.addEventListener("click", (ev) => {
    const caseBtn = ev.target.closest("[data-case]");
    if (caseBtn) {
      curCaseKey = caseBtn.dataset.case;
      renderPrecisionDemo();
      return;
    }

    const leverBtn = ev.target.closest("[data-lever]");
    if (leverBtn) {
      curLever = leverBtn.dataset.lever;
      renderLeverDemo();
      return;
    }

    const quizBtn = ev.target.closest("[data-quiz]");
    if (quizBtn) {
      const choice = quizBtn.dataset.quiz;
      const fb = $("prec-quiz-feedback");
      document.querySelectorAll("[data-quiz]").forEach((btn) => {
        btn.classList.remove("is-correct", "is-wrong");
      });
      if (choice === "right") {
        quizBtn.classList.add("is-correct");
        fb.hidden = false;
        fb.className = "bridge-feedback is-good";
        fb.innerHTML =
          "<strong>对！</strong>拉动比例等于 <code>读数把握度 / (原把握度 + 读数把握度)</code>：只有自己还愿意听劝、且那颗老路标已经定得很准时，才会产生强劲牵引。";
      } else {
        quizBtn.classList.add("is-wrong");
        fb.hidden = false;
        fb.className = "bridge-feedback is-bad";
        fb.innerHTML =
          "<strong>再想一步：</strong>如果路标自己还很模糊（方差巨大），它的读数把握度接近 0，贸然跟着它跑反而会把好端端的车拽偏！点右边“所看路标很模糊”试试。";
      }
    }
  });

  drawProposalScenes();
  renderPrecisionDemo();
  renderLeverDemo();
  drawBoundaryCards();
})();
