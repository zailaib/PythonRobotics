/* 13.5 Unlabeled Pairing, Centroid Decoupling & One-Step Rotation bridge.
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

  function polyPath(pts) {
    return pts
      .map((p, idx) => `${idx === 0 ? "M" : "L"} ${p.x.toFixed(1)} ${p.y.toFixed(1)}`)
      .join(" ");
  }

  function transform2D(pts, deg, dx, dy, pivot = { x: 0, y: 0 }) {
    const rad = (deg * Math.PI) / 180;
    const c = Math.cos(rad);
    const s = Math.sin(rad);
    return pts.map((p) => {
      const rx = p.x - pivot.x;
      const ry = p.y - pivot.y;
      return {
        x: pivot.x + rx * c - ry * s + dx,
        y: pivot.y + rx * s + ry * c + dy,
      };
    });
  }

  function meanPt(pts) {
    const sx = pts.reduce((acc, p) => acc + p.x, 0);
    const sy = pts.reduce((acc, p) => acc + p.y, 0);
    return { x: sx / pts.length, y: sy / pts.length };
  }

  /* ---------- Step 1: Three Alternating Pairing Scenes ---------- */

  function drawStep1Scenes() {
    // 5-point L-flag in screen coords (red target)
    const redPts = [
      { x: 112, y: 184 },
      { x: 162, y: 184 },
      { x: 212, y: 184 },
      { x: 212, y: 134 },
      { x: 212, y: 84 },
    ];
    // Shifted & slightly tilted blue scan so blue[2] (corner) sits closer to red[1] than red[2]!
    const blueInit = transform2D(redPts, -14, -42, -16, { x: 180, y: 150 });

    // Scene 1: With ID tags #1..#5
    const labEl = $("scene-labeled-svg");
    if (labEl) {
      let links = "";
      let dots = "";
      for (let i = 0; i < 5; i += 1) {
        links += line(
          blueInit[i].x,
          blueInit[i].y,
          redPts[i].x,
          redPts[i].y,
          "measure-line",
          `stroke="rgba(4,120,87,0.55)"`
        );
        dots += `<circle cx="${redPts[i].x.toFixed(1)}" cy="${redPts[i].y.toFixed(1)}" r="6" fill="${C.red}" stroke="#fff" stroke-width="1.6" />`;
        dots += svgText(redPts[i].x + 12, redPts[i].y + 13, `#${i + 1}`, {
          cls: "chart-soft",
          fill: C.red,
        });
        dots += `<circle cx="${blueInit[i].x.toFixed(1)}" cy="${blueInit[i].y.toFixed(1)}" r="6" fill="${C.blue}" stroke="#fff" stroke-width="1.6" />`;
        dots += svgText(blueInit[i].x - 13, blueInit[i].y - 8, `#${i + 1}`, {
          cls: "chart-soft",
          fill: C.blue,
        });
      }
      labEl.innerHTML = [
        `<rect x="14" y="14" width="332" height="222" rx="12" fill="#fbfdff" />`,
        `<path d="${polyPath(redPts)}" fill="none" stroke="rgba(180,35,24,0.22)" stroke-width="2" />`,
        `<path d="${polyPath(blueInit)}" fill="none" stroke="rgba(29,78,216,0.22)" stroke-width="2" stroke-dasharray="4 3" />`,
        links,
        dots,
        svgText(180, 34, "有门牌号：5 对真搭档一目了然，算一次就贴合", {
          cls: "chart-note",
          fill: C.green,
        }),
      ].join("");
    }

    // Scene 2: Unlabeled — greedy nearest neighbor on blueInit
    const greedyEl = $("scene-greedy-svg");
    if (greedyEl) {
      let links = "";
      let okCount = 0;
      blueInit.forEach((bp, i) => {
        let bestJ = 0;
        let bestD = Infinity;
        redPts.forEach((rp, j) => {
          const d = Math.hypot(bp.x - rp.x, bp.y - rp.y);
          if (d < bestD) {
            bestD = d;
            bestJ = j;
          }
        });
        const ok = bestJ === i;
        if (ok) okCount += 1;
        links += `<line x1="${bp.x.toFixed(1)}" y1="${bp.y.toFixed(1)}" x2="${redPts[bestJ].x.toFixed(
          1
        )}" y2="${redPts[bestJ].y.toFixed(1)}" stroke="${
          ok ? "rgba(4,120,87,0.62)" : "rgba(194,65,12,0.75)"
        }" stroke-width="1.8" ${ok ? "" : 'stroke-dasharray="4 3"'} />`;
      });

      const cBlue = meanPt(blueInit);
      const cRed = meanPt(redPts);
      const dots =
        redPts
          .map(
            (p) =>
              `<circle cx="${p.x.toFixed(1)}" cy="${p.y.toFixed(1)}" r="5.8" fill="${C.red}" stroke="#fff" stroke-width="1.6" />`
          )
          .join("") +
        blueInit
          .map(
            (p) =>
              `<circle cx="${p.x.toFixed(1)}" cy="${p.y.toFixed(1)}" r="5.8" fill="${C.blue}" stroke="#fff" stroke-width="1.6" />`
          )
          .join("");

      greedyEl.innerHTML = [
        `<rect x="14" y="14" width="332" height="222" rx="12" fill="#fbfdff" />`,
        `<path d="${polyPath(redPts)}" fill="none" stroke="rgba(180,35,24,0.22)" stroke-width="2" />`,
        `<path d="${polyPath(blueInit)}" fill="none" stroke="rgba(29,78,216,0.22)" stroke-width="2" stroke-dasharray="4 3" />`,
        links,
        dots,
        arrowSvg(cBlue.x, cBlue.y - 16, cRed.x - 10, cRed.y - 14, C.teal, 2.5),
        svgText(180, 34, `首轮盲抓最近点：仅 ${okCount}/5 抓对，但合力仍往右拉！`, {
          cls: "chart-note",
          fill: C.orange,
        }),
        svgText(146, 224, "橙虚线 = 暂态抓错隔壁点 · 绿线 = 已抓对", {
          cls: "chart-soft",
          fill: C.inkSoft,
          anchor: "middle",
        }),
      ].join("");
    }

    // Scene 3: Moved closer -> re-grab nearest -> 5/5 exact!
    const refEl = $("scene-refined-svg");
    if (refEl) {
      const blueMid = transform2D(redPts, -4, -11, -5, { x: 180, y: 150 });
      let links = "";
      blueMid.forEach((bp, i) => {
        links += `<line x1="${bp.x.toFixed(1)}" y1="${bp.y.toFixed(1)}" x2="${redPts[i].x.toFixed(
          1
        )}" y2="${redPts[i].y.toFixed(1)}" stroke="${C.green}" stroke-width="1.9" />`;
      });
      const dots =
        redPts
          .map(
            (p) =>
              `<circle cx="${p.x.toFixed(1)}" cy="${p.y.toFixed(1)}" r="5.8" fill="${C.red}" stroke="#fff" stroke-width="1.6" />`
          )
          .join("") +
        blueMid
          .map(
            (p) =>
              `<circle cx="${p.x.toFixed(1)}" cy="${p.y.toFixed(1)}" r="5.8" fill="${C.teal}" stroke="#fff" stroke-width="1.6" />`
          )
          .join("");

      refEl.innerHTML = [
        `<rect x="14" y="14" width="332" height="222" rx="12" fill="#fbfdff" />`,
        `<path d="${polyPath(blueInit)}" fill="none" stroke="#cbd5e1" stroke-width="1.5" stroke-dasharray="4 4" />`,
        `<path d="${polyPath(redPts)}" fill="none" stroke="rgba(180,35,24,0.25)" stroke-width="2" />`,
        `<path d="${polyPath(blueMid)}" fill="none" stroke="rgba(15,118,110,0.30)" stroke-width="2" />`,
        links,
        dots,
        svgText(180, 34, "挪近后松手重抓：5/5 全员牵对真搭档，下一步即归零！", {
          cls: "chart-note",
          fill: C.teal,
        }),
        svgText(180, 224, "灰虚线 = 首轮原位 · 青点 = 挪近重抓态", {
          cls: "chart-soft",
          fill: C.inkSoft,
        }),
      ].join("");
    }
  }

  /* ---------- Step 2: Centroid Subtraction & Decoupling ---------- */

  // World math in meters: x in [-4, 10], y in [-2, 7.5]
  const P_CLOUD = [
    { x: 2.2, y: 1.0 },
    { x: 4.0, y: 1.0 },
    { x: 5.8, y: 1.0 },
    { x: 5.8, y: 2.8 },
    { x: 5.8, y: 4.6 },
  ];
  // Current cloud C is shifted (+1.8m, +1.5m) and rotated -28 deg around its centroid -> needs +28 deg!
  const PM = meanPt(P_CLOUD);
  const C_CLOUD = transform2D(P_CLOUD, -28, 1.8, 1.5, PM);
  const CM = meanPt(C_CLOUD);

  let curCenterMode = "centered_spin";

  function diamondSvg(x, y, color) {
    return `<rect x="${(x - 6).toFixed(1)}" y="${(y - 6).toFixed(1)}" width="12" height="12" transform="rotate(45 ${x.toFixed(
      1
    )} ${y.toFixed(1)})" fill="${color}" stroke="#fff" stroke-width="1.8" />`;
  }

  function renderCentroidDemo() {
    const svgEl = $("centroid-svg");
    const readoutEl = $("centroid-readout");
    const captionEl = $("centroid-caption");
    if (!svgEl || !readoutEl || !captionEl) return;

    // Viewport mapping: x in [-3.5, 9.5], y in [-1.6, 7.2]
    const left = 54;
    const top = 48;
    const plotW = 532;
    const plotH = 236;
    const toX = (wx) => left + ((wx - -3.5) / 13.0) * plotW;
    const toY = (wy) => top + plotH - ((wy - -1.6) / 8.8) * plotH;
    const toScr = (pt) => ({ x: toX(pt.x), y: toY(pt.y) });

    let out = `<rect x="14" y="14" width="592" height="292" rx="14" fill="#ffffff" stroke="#e2ecf5" />`;
    [-2, 0, 2, 4, 6, 8].forEach((gx) => {
      out += line(toX(gx), top, toX(gx), top + plotH, "grid-line");
      out += svgText(toX(gx), top + plotH + 15, `${gx}m`, { cls: "axis-label" });
    });
    [0, 2, 4, 6].forEach((gy) => {
      out += line(left, toY(gy), left + plotW, toY(gy), "grid-line");
      out += svgText(left - 8, toY(gy) + 3, `${gy}m`, { cls: "axis-label", anchor: "end" });
    });

    // World origin crosshair at (0, 0)
    const oScr = toScr({ x: 0, y: 0 });
    out += line(oScr.x - 8, oScr.y, oScr.x + 8, oScr.y, "axis-line", `stroke="#475569"`);
    out += line(oScr.x, oScr.y - 8, oScr.x, oScr.y + 8, "axis-line", `stroke="#475569"`);
    out += svgText(oScr.x, oScr.y + 19, "桌面原点(0,0)", { cls: "chart-soft", fill: "#475569" });

    //Rotated CM around origin by +28 deg
    const rad28 = (28 * Math.PI) / 180;
    const cmRotOrigin = {
      x: CM.x * Math.cos(rad28) - CM.y * Math.sin(rad28),
      y: CM.x * Math.sin(rad28) + CM.y * Math.cos(rad28),
    };
    const tExact = { x: PM.x - cmRotOrigin.x, y: PM.y - cmRotOrigin.y };

    if (curCenterMode === "wrong_origin") {
      // Spin C_CLOUD +28 deg around (0, 0) WITHOUT subtracting centroids!
      const flungPts = transform2D(C_CLOUD, 28, 0, 0, { x: 0, y: 0 });
      const errMean =
        flungPts.reduce((acc, fp, i) => acc + Math.hypot(fp.x - P_CLOUD[i].x, fp.y - P_CLOUD[i].y), 0) /
        flungPts.length;

      out += `<path d="${polyPath(P_CLOUD.map(toScr))}" fill="none" stroke="rgba(180,35,24,0.28)" stroke-width="2" />`;
      out += `<path d="${polyPath(C_CLOUD.map(toScr))}" fill="none" stroke="#cbd5e1" stroke-width="1.6" stroke-dasharray="4 3" />`;
      out += `<path d="${polyPath(flungPts.map(toScr))}" fill="none" stroke="rgba(194,65,12,0.45)" stroke-width="2.2" />`;

      // Lever-arm radii from (0,0) to CM and cmRotOrigin
      const cmScr = toScr(CM);
      const cmFlungScr = toScr(cmRotOrigin);
      out += line(oScr.x, oScr.y, cmScr.x, cmScr.y, "measure-line", `stroke="${C.orange}"`);
      out += line(oScr.x, oScr.y, cmFlungScr.x, cmFlungScr.y, "measure-line", `stroke="${C.orange}"`);
      out += arrowSvg(cmScr.x, cmScr.y, cmFlungScr.x, cmFlungScr.y, C.red, 2.4);

      P_CLOUD.forEach((p) => {
        const s = toScr(p);
        out += `<circle cx="${s.x.toFixed(1)}" cy="${s.y.toFixed(1)}" r="5" fill="${C.red}" stroke="#fff" stroke-width="1.5" />`;
      });
      C_CLOUD.forEach((p) => {
        const s = toScr(p);
        out += `<circle cx="${s.x.toFixed(1)}" cy="${s.y.toFixed(1)}" r="4.2" fill="#94a3b8" opacity="0.65" />`;
      });
      flungPts.forEach((p) => {
        const s = toScr(p);
        out += `<circle cx="${s.x.toFixed(1)}" cy="${s.y.toFixed(1)}" r="5.4" fill="${C.orange}" stroke="#fff" stroke-width="1.5" />`;
      });

      out += svgText(cmFlungScr.x - 16, cmFlungScr.y - 12, `长力臂甩飞！均差 ${errMean.toFixed(2)}m`, {
        cls: "point-label",
        fill: C.red,
      });
      out += svgText(310, 34, "不减重心直接绕左下原点 (0,0) 转 +28°：朝向虽正了，整团点被长力臂甩到了北边！", {
        cls: "chart-note",
        fill: C.red,
      });

      readoutEl.innerHTML = `
        <div class="readout-item"><span>红团重心 / 蓝团原重心</span><strong>(${PM.x.toFixed(2)}, ${PM.y.toFixed(2)}) / (${CM.x.toFixed(2)}, ${CM.y.toFixed(2)})</strong></div>
        <div class="readout-item"><span>旋转支点</span><strong>桌面原点 (0.00, 0.00)（离点团超过 7 米！）</strong></div>
        <div class="readout-item"><span>蓝团重心被甩到的位置</span><strong>(${cmRotOrigin.x.toFixed(2)}, ${cmRotOrigin.y.toFixed(2)})</strong></div>
        <div class="readout-item"><span>结果平均偏差</span><strong>${errMean.toFixed(2)} m（严重跑偏！）</strong></div>`;
      captionEl.textContent =
        "支点选在远离点团的 (0, 0)，就像抡起一根 7 米长的钓鱼竿——角度才转了 28°，竿头整团点已经横着飞出去好几米！";
    } else if (curCenterMode === "centered_spin") {
      // Show centered clouds at (0, 0) + aligned cloud on P_CLOUD
      const pZero = P_CLOUD.map((p) => ({ x: p.x - PM.x, y: p.y - PM.y }));
      const cZero = C_CLOUD.map((p) => ({ x: p.x - CM.x, y: p.y - CM.y }));

      out += `<path d="${polyPath(pZero.map(toScr))}" fill="none" stroke="rgba(180,35,24,0.35)" stroke-width="2" />`;
      out += `<path d="${polyPath(cZero.map(toScr))}" fill="none" stroke="rgba(29,78,216,0.35)" stroke-width="2" stroke-dasharray="4 3" />`;
      pZero.forEach((p) => {
        const s = toScr(p);
        out += `<circle cx="${s.x.toFixed(1)}" cy="${s.y.toFixed(1)}" r="5" fill="${C.red}" stroke="#fff" stroke-width="1.5" />`;
      });
      cZero.forEach((p) => {
        const s = toScr(p);
        out += `<circle cx="${s.x.toFixed(1)}" cy="${s.y.toFixed(1)}" r="5" fill="${C.blue}" stroke="#fff" stroke-width="1.5" />`;
      });
      out += diamondSvg(oScr.x, oScr.y, C.amber);

      // Right side: final restored on P_CLOUD
      out += `<path d="${polyPath(P_CLOUD.map(toScr))}" fill="none" stroke="rgba(15,118,110,0.38)" stroke-width="2.2" />`;
      P_CLOUD.forEach((p) => {
        const s = toScr(p);
        out += `<circle cx="${s.x.toFixed(1)}" cy="${s.y.toFixed(1)}" r="6" fill="rgba(15,118,110,0.20)" stroke="${C.teal}" stroke-width="2" />`;
        out += `<circle cx="${s.x.toFixed(1)}" cy="${s.y.toFixed(1)}" r="3.2" fill="${C.red}" />`;
      });
      const pmScr = toScr(PM);
      out += arrowSvg(oScr.x + 28, oScr.y - 12, pmScr.x - 24, pmScr.y + 6, C.teal, 2.2);
      out += svgText(toX(-0.2), toY(3.4), "① 双重心叠在(0,0)纯转 +28°", {
        cls: "point-label",
        fill: C.amber,
        size: "9.5",
      });
      out += svgText(toX(5.2), toY(5.45), "② 整体搬回红团重心：误差 0.00m!", {
        cls: "point-label",
        fill: C.teal,
        size: "9.5",
      });
      out += svgText(310, 34, "各自减去自家重心：平移彻底清零，原地转正 +28° 后直接搬回目标重心！", {
        cls: "chart-note",
        fill: C.teal,
      });

      readoutEl.innerHTML = `
        <div class="readout-item"><span>去重心后两团的新中心</span><strong>全在 (0.00, 0.00)（完全重合！）</strong></div>
        <div class="readout-item"><span>纯旋转需转角度</span><strong>+28.0°（无任何平移干扰）</strong></div>
        <div class="readout-item"><span>等价总平移量</span><strong>(${tExact.x.toFixed(2)}, ${tExact.y.toFixed(2)}) m</strong></div>
        <div class="readout-item"><span>最终贴合误差</span><strong>0.00 m（5 点严丝合缝！）</strong></div>`;
      captionEl.textContent =
        "把两团点都搬到自家重心为 (0,0) 后，平移项在数学公式里直接消失了！原地转正再搬回红团重心，既直观又零误差。";
    } else {
      // two_stage: show C_CLOUD -> rotated around origin -> shifted by t = PM - R*CM onto P_CLOUD
      const flungPts = transform2D(C_CLOUD, 28, 0, 0, { x: 0, y: 0 });
      const cmScr = toScr(CM);
      const cmFlungScr = toScr(cmRotOrigin);
      const pmScr = toScr(PM);

      out += `<path d="${polyPath(C_CLOUD.map(toScr))}" fill="none" stroke="#94a3b8" stroke-width="1.6" stroke-dasharray="4 3" />`;
      out += `<path d="${polyPath(flungPts.map(toScr))}" fill="none" stroke="rgba(109,40,217,0.35)" stroke-width="1.8" stroke-dasharray="4 3" />`;
      out += `<path d="${polyPath(P_CLOUD.map(toScr))}" fill="none" stroke="${C.teal}" stroke-width="2.4" />`;

      C_CLOUD.forEach((p) => {
        const s = toScr(p);
        out += `<circle cx="${s.x.toFixed(1)}" cy="${s.y.toFixed(1)}" r="4" fill="#94a3b8" />`;
      });
      flungPts.forEach((p) => {
        const s = toScr(p);
        out += `<circle cx="${s.x.toFixed(1)}" cy="${s.y.toFixed(1)}" r="4.4" fill="${C.purple}" opacity="0.65" />`;
      });
      P_CLOUD.forEach((p) => {
        const s = toScr(p);
        out += `<circle cx="${s.x.toFixed(1)}" cy="${s.y.toFixed(1)}" r="5.5" fill="${C.green}" stroke="#fff" stroke-width="1.6" />`;
      });

      out += diamondSvg(cmScr.x, cmScr.y, "#64748b");
      out += diamondSvg(cmFlungScr.x, cmFlungScr.y, C.purple);
      out += diamondSvg(pmScr.x, pmScr.y, C.green);
      out += arrowSvg(cmScr.x, cmScr.y, cmFlungScr.x, cmFlungScr.y, C.purple, 2.0);
      out += arrowSvg(cmFlungScr.x, cmFlungScr.y, pmScr.x, pmScr.y, C.green, 2.4);

      out += svgText(cmFlungScr.x - 10, cmFlungScr.y - 12, "转后蓝重心", {
        cls: "point-label",
        fill: C.purple,
        size: "9.5",
      });
      out += svgText(cmFlungScr.x - 14, (cmFlungScr.y + pmScr.y) / 2 + 4, "补平移 = 红重心 − 转后蓝重心", {
        cls: "point-label",
        fill: C.green,
        size: "9.5",
        anchor: "end",
      });
      out += svgText(310, 34, "看清公式顺序：先绕原点转会把蓝重心甩去紫菱形，再补绿箭头平移就精准落回红重心！", {
        cls: "chart-note",
        fill: C.teal,
      });

      readoutEl.innerHTML = `
        <div class="readout-item"><span>若误用“红重心 − 蓝原重心”</span><strong>(${(PM.x - CM.x).toFixed(2)}, ${(PM.y - CM.y).toFixed(2)}) m（差了近两米！）</strong></div>
        <div class="readout-item"><span>转后的蓝重心位置</span><strong>(${cmRotOrigin.x.toFixed(2)}, ${cmRotOrigin.y.toFixed(2)}) m</strong></div>
        <div class="readout-item"><span>正确平移（红重心 − 转后蓝重心）</span><strong>(${tExact.x.toFixed(2)}, ${tExact.y.toFixed(2)}) m</strong></div>
        <div class="readout-item"><span>两步合成最终误差</span><strong>0.00 m（与叠重心转完全等价！）</strong></div>`;
      captionEl.textContent =
        "这就彻底看懂了为什么代码里的平移公式不能漏掉那次旋转：先转改变了原重心的落点，拿目标重心减去“转后的原重心”才能严丝合缝接上！";
    }

    svgEl.innerHTML = out;
    document.querySelectorAll("[data-center]").forEach((btn) => {
      btn.classList.toggle("is-active", btn.dataset.center === curCenterMode);
    });
  }

  /* ---------- Step 3: Centered Spokes & One-Step Optimal Rotation Bowl ---------- */

  const SPOKES_TARGET = [
    { x: 64, y: 12 },
    { x: 18, y: 58 },
    { x: -52, y: 34 },
    { x: -44, y: -46 },
    { x: 14, y: -38 },
  ]; // Centered at (0, 0)
  // Blue spokes start at -35 deg from target => optimal rotation is +35 deg!
  const SPOKES_SRC = transform2D(SPOKES_TARGET, -35, 0, 0, { x: 0, y: 0 });

  let curTrialDeg = 35;

  function squaredSpokeCost(deg) {
    const rotated = transform2D(SPOKES_SRC, deg, 0, 0, { x: 0, y: 0 });
    let s = 0;
    for (let i = 0; i < SPOKES_TARGET.length; i += 1) {
      const dx = rotated[i].x - SPOKES_TARGET[i].x;
      const dy = rotated[i].y - SPOKES_TARGET[i].y;
      s += (dx * dx + dy * dy) / 1000;
    }
    return s;
  }

  function renderRotationDemo() {
    const svgEl = $("rot-svg");
    const readoutEl = $("rot-readout");
    const captionEl = $("rot-caption");
    if (!svgEl || !readoutEl || !captionEl) return;

    const rotated = transform2D(SPOKES_SRC, curTrialDeg, 0, 0, { x: 0, y: 0 });
    const curCost = squaredSpokeCost(curTrialDeg);
    const isOpt = curTrialDeg === 35;

    let out = `<rect x="14" y="14" width="592" height="282" rx="14" fill="#ffffff" stroke="#e2ecf5" />`;
    out += line(282, 48, 282, 278, "grid-line");

    // Left: centered spoke wheel at (148, 168)
    const cx = 148;
    const cy = 168;
    out += `<circle cx="${cx}" cy="${cy}" r="74" fill="none" stroke="#eef3f9" stroke-width="1.2" />`;
    SPOKES_TARGET.forEach((tp, idx) => {
      const rp = rotated[idx];
      out += line(cx, cy, cx + tp.x, cy - tp.y, "axis-line", `stroke="rgba(180,35,24,0.28)"`);
      out += line(cx, cy, cx + rp.x, cy - rp.y, "axis-line", `stroke="rgba(29,78,216,0.28)"`);
      out += `<line x1="${(cx + rp.x).toFixed(1)}" y1="${(cy - rp.y).toFixed(1)}" x2="${(
        cx + tp.x
      ).toFixed(1)}" y2="${(cy - tp.y).toFixed(1)}" stroke="${
        isOpt ? C.green : C.orange
      }" stroke-width="1.7" ${isOpt ? "" : 'stroke-dasharray="4 3"'} />`;
      out += `<circle cx="${(cx + tp.x).toFixed(1)}" cy="${(cy - tp.y).toFixed(1)}" r="5" fill="${C.red}" stroke="#fff" stroke-width="1.5" />`;
      out += `<circle cx="${(cx + rp.x).toFixed(1)}" cy="${(cy - rp.y).toFixed(1)}" r="${
        isOpt ? 6.2 : 4.8
      }" fill="${isOpt ? "rgba(15,118,110,0.22)" : C.blue}" stroke="${
        isOpt ? C.teal : "#fff"
      }" stroke-width="1.8" />`;
    });
    out += diamondSvg(cx, cy, C.amber);
    out += svgText(cx, 278, "左：共心轮辐（转盘不改轮辐长度）", { cls: "chart-soft", fill: C.inkSoft });

    // Right: smooth cosine/quadratic bowl from -40 deg to +90 deg
    const bLeft = 330;
    const bTop = 66;
    const bW = 248;
    const bH = 182;
    const maxC = 18.0;
    const xDeg = (d) => bLeft + ((d - -40) / 130) * bW;
    const yCost = (c) => bTop + bH - (Math.min(maxC, c) / maxC) * bH;

    out += `<rect x="${bLeft}" y="${bTop}" width="${bW}" height="${bH}" fill="#fbfdff" stroke="#cbd6e4" />`;
    let curve = "";
    for (let d = -40; d <= 90; d += 2) {
      curve += `${d === -40 ? "M" : "L"} ${xDeg(d).toFixed(1)} ${yCost(squaredSpokeCost(d)).toFixed(1)} `;
    }
    out += `<path d="${curve}" fill="none" stroke="${C.teal}" stroke-width="2.4" />`;

    [-25, 0, 35, 75].forEach((d) => {
      out += svgText(xDeg(d), bTop + bH + 15, `${d > 0 ? "+" : ""}${d}°`, { cls: "axis-label" });
    });
    out += `<circle cx="${xDeg(35).toFixed(1)}" cy="${yCost(0).toFixed(1)}" r="5" fill="${C.green}" stroke="#fff" stroke-width="1.5" />`;
    out += `<circle cx="${xDeg(curTrialDeg).toFixed(1)}" cy="${yCost(curCost).toFixed(1)}" r="6.6" fill="${
      isOpt ? C.green : C.orange
    }" stroke="#fff" stroke-width="1.8" />`;
    out += svgText(bLeft + bW / 2, 278, "右：配对距离平方和能量碗（+35° 唯一谷底）", {
      cls: "chart-soft",
      fill: C.inkSoft,
    });

    out += svgText(
      310,
      35,
      isOpt
        ? "一步解析最优 (+35°)：2×2 相关表拆掉拉伸，无需任何迭代直接钉在谷底 0.00！"
        : `试探旋转 ${curTrialDeg > 0 ? "+" : ""}${curTrialDeg}°：轮辐仍有夹角扭力，平方误差 = ${curCost.toFixed(2)}`,
      { cls: "chart-note", fill: isOpt ? C.teal : C.orange }
    );

    svgEl.innerHTML = out;

    readoutEl.innerHTML = `
      <div class="readout-item"><span>当前试探旋转角</span><strong>${curTrialDeg > 0 ? "+" : ""}${curTrialDeg}°</strong></div>
      <div class="readout-item"><span>轮辐端点平方误差</span><strong>${curCost.toFixed(3)}</strong></div>
      <div class="readout-item"><span>浓缩出的方向相关表尺寸</span><strong>平面恒为 2×2 · 立体恒为 3×3</strong></div>
      <div class="readout-item"><span>即使点团涨到 100,000 个点</span><strong>分解这张小表仍不到 1 微秒！</strong></div>`;

    captionEl.textContent = isOpt
      ? "注意区分：配对一旦定死，求最佳旋转是一步到位的精确解；真正需要多跳几轮的，是让外层的“就近牵手”一轮轮换上真搭档！"
      : "点右边“一步解析最优 +35° ★”：不用求切线一步步试，分解那张 2×2 方向相关小表就能直接跳进谷底。";

    document.querySelectorAll("[data-angle]").forEach((btn) => {
      btn.classList.toggle("is-active", Number(btn.dataset.angle) === curTrialDeg);
    });
  }

  /* ---------- Step 4: Two Practical Boundary Cards ---------- */

  function drawBoundaryCards() {
    const locEl = $("cost-localmin-svg");
    if (locEl) {
      // Red L-wall vs Blue L-wall rotated +135 deg cross-locked
      const rWall = [
        { x: 76, y: 156 },
        { x: 118, y: 156 },
        { x: 160, y: 156 },
        { x: 202, y: 156 },
        { x: 202, y: 116 },
        { x: 202, y: 76 },
      ];
      const bWall = [
        { x: 214, y: 136 },
        { x: 176, y: 122 },
        { x: 138, y: 108 },
        { x: 100, y: 94 },
        { x: 118, y: 132 },
        { x: 136, y: 170 },
      ];
      let lines = "";
      bWall.forEach((bp) => {
        let best = rWall[0];
        let bd = Infinity;
        rWall.forEach((rp) => {
          const d = Math.hypot(bp.x - rp.x, bp.y - rp.y);
          if (d < bd) {
            bd = d;
            best = rp;
          }
        });
        lines += line(bp.x, bp.y, best.x, best.y, "measure-line", `stroke="rgba(194,65,12,0.65)"`);
      });

      locEl.innerHTML = [
        `<rect x="10" y="10" width="280" height="200" rx="10" fill="#fbfdff" />`,
        `<path d="${polyPath(rWall)}" fill="none" stroke="${C.red}" stroke-width="2.4" />`,
        `<path d="${polyPath(bWall)}" fill="none" stroke="${C.orange}" stroke-width="2.4" stroke-dasharray="5 3" />`,
        lines,
        svgText(150, 34, "红墙 vs 倒转 135° 的橙墙：十字错咬互相锁死！", {
          cls: "chart-note",
          fill: C.red,
          size: "9.5",
        }),
        svgText(150, 198, "对策：先用轮子里程计提供大致初值角度", {
          cls: "chart-soft",
          fill: C.inkSoft,
        }),
      ].join("");
    }

    const clutEl = $("cost-clutter-svg");
    if (clutEl) {
      const rWall = [
        { x: 124, y: 152 },
        { x: 162, y: 152 },
        { x: 200, y: 152 },
        { x: 238, y: 152 },
        { x: 238, y: 108 },
        { x: 238, y: 64 },
      ];
      // Pulled left by 22px due to 3 purple clutter dots on the left!
      const pulledWall = rWall.map((p) => ({ x: p.x - 24, y: p.y - 6 }));
      const clutter = [
        { x: 52, y: 84 },
        { x: 60, y: 112 },
        { x: 48, y: 138 },
      ];
      const pullArrows = clutter
        .map((cp) => arrowSvg(cp.x, cp.y, 120, 148, "rgba(109,40,217,0.55)", 1.6))
        .join("");
      const cDots = clutter
        .map(
          (cp) =>
            `<circle cx="${cp.x}" cy="${cp.y}" r="5" fill="${C.purple}" stroke="#fff" stroke-width="1.5" />`
        )
        .join("");

      clutEl.innerHTML = [
        `<rect x="10" y="10" width="280" height="200" rx="10" fill="#fbfdff" />`,
        `<path d="${polyPath(rWall)}" fill="none" stroke="${C.red}" stroke-width="2.4" />`,
        `<path d="${polyPath(pulledWall)}" fill="none" stroke="${C.orange}" stroke-width="2.4" />`,
        pullArrows,
        cDots,
        svgText(62, 64, "行人杂点", { cls: "point-label", fill: C.purple, size: "9.5" }),
        svgText(150, 34, "无主杂点硬牵手 → 把整面好墙往左拽偏！", {
          cls: "chart-note",
          fill: C.orange,
          size: "9.5",
        }),
        svgText(150, 198, "对策：超过最大距离门槛的点对直接拒牵", {
          cls: "chart-soft",
          fill: C.inkSoft,
        }),
      ].join("");
    }
  }

  /* ---------- Events ---------- */

  document.addEventListener("click", (ev) => {
    const cBtn = ev.target.closest("[data-center]");
    if (cBtn) {
      curCenterMode = cBtn.dataset.center;
      renderCentroidDemo();
      return;
    }

    const aBtn = ev.target.closest("[data-angle]");
    if (aBtn) {
      curTrialDeg = Number(aBtn.dataset.angle);
      renderRotationDemo();
      return;
    }

    const quizBtn = ev.target.closest("[data-quiz]");
    if (quizBtn) {
      const choice = quizBtn.dataset.quiz;
      const fb = $("centroid-quiz-feedback");
      document.querySelectorAll("[data-quiz]").forEach((btn) => {
        btn.classList.remove("is-correct", "is-wrong");
      });
      if (choice === "right") {
        quizBtn.classList.add("is-correct");
        fb.hidden = false;
        fb.className = "bridge-feedback is-good";
        fb.innerHTML =
          "<strong>一针见血！</strong>先旋转那一步把原重心也顺带转走了，所以必须拿目标重心减去<strong>转后的原重心</strong>才能精准接回！点右边“③ 看先转再补平移轨迹”看得最清楚。";
      } else {
        quizBtn.classList.add("is-wrong");
        fb.hidden = false;
        fb.className = "bridge-feedback is-bad";
        fb.innerHTML =
          "<strong>再想一步：</strong>绕原点旋转时，蓝团重心本身也会沿着圆弧挪窝！点右边“③ 看先转再补平移轨迹”看看紫菱形被转到哪儿去了。";
      }
    }
  });

  drawStep1Scenes();
  renderCentroidDemo();
  renderRotationDemo();
  drawBoundaryCards();
})();
