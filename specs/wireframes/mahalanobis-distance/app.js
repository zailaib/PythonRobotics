/* 9.5 Mahalanobis distance concept bridge.
 * All geometry is a deterministic teaching illustration; no learning progress
 * is stored and no backend is called.
 */
(() => {
  "use strict";

  const $ = (id) => document.getElementById(id);

  const C = {
    ink: "#14213d",
    inkSoft: "#39465e",
    muted: "#66748a",
    grid: "#e8eff7",
    axis: "#cbd6e4",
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

  function gaussianCloud(n, majorSd, minorSd, angleDeg, seed, centerX = 0, centerY = 0) {
    const random = mulberry32(seed);
    const angle = (angleDeg * Math.PI) / 180;
    const cos = Math.cos(angle);
    const sin = Math.sin(angle);
    const points = [];
    for (let i = 0; i < n; i += 1) {
      const [u, v] = normalPair(random);
      const major = u * majorSd;
      const minor = v * minorSd;
      points.push({
        u,
        v,
        x: centerX + major * cos - minor * sin,
        y: centerY + major * sin + minor * cos,
      });
    }
    return points;
  }

  function makeView({ left, top, width, height, xMin, xMax, yMin, yMax }) {
    const sx = width / (xMax - xMin);
    const sy = height / (yMax - yMin);
    return {
      left,
      top,
      width,
      height,
      right: left + width,
      bottom: top + height,
      xMin,
      xMax,
      yMin,
      yMax,
      sx,
      sy,
      X: (x) => left + (x - xMin) * sx,
      Y: (y) => top + (yMax - y) * sy,
    };
  }

  function line(x1, y1, x2, y2, cls = "axis-line", extra = "") {
    return `<line x1="${x1}" y1="${y1}" x2="${x2}" y2="${y2}" class="${cls}" ${extra} />`;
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
    const style = [
      fill ? `fill="${fill}"` : "",
      size ? `font-size="${size}"` : "",
      weight ? `font-weight="${weight}"` : "",
    ]
      .filter(Boolean)
      .join(" ");
    return `<text x="${x}" y="${y}" class="${cls}" text-anchor="${anchor}" ${style} ${extra}>${value}</text>`;
  }

  function axes(view, config = {}) {
    const { xTicks = [], yTicks = [], xLabel = "", yLabel = "" } = config;
    let svg = "";
    xTicks.forEach((tick) => {
      const x = view.X(tick);
      svg += line(x, view.top, x, view.bottom, "grid-line");
      svg += svgText(x, view.bottom + 14, String(tick), { cls: "axis-label" });
    });
    yTicks.forEach((tick) => {
      const y = view.Y(tick);
      svg += line(view.left, y, view.right, y, "grid-line");
      svg += svgText(view.left - 7, y + 3, String(tick), { cls: "axis-label", anchor: "end" });
    });
    svg += line(view.left, view.bottom, view.right, view.bottom, "axis-line");
    svg += line(view.left, view.top, view.left, view.bottom, "axis-line");
    if (xLabel) {
      svg += svgText((view.left + view.right) / 2, view.bottom + 29, xLabel, {
        cls: "axis-label",
      });
    }
    if (yLabel) {
      const y = (view.top + view.bottom) / 2;
      svg += `<text x="${view.left - 31}" y="${y}" class="axis-label" text-anchor="middle" transform="rotate(-90 ${view.left - 31} ${y})">${yLabel}</text>`;
    }
    return svg;
  }

  function scatter(view, points, { fill = C.blue, opacity = 0.3, radius = 2.1 } = {}) {
    return points
      .map(
        (p) =>
          `<circle cx="${view.X(p.x)}" cy="${view.Y(p.y)}" r="${radius}" fill="${fill}" opacity="${opacity}" />`
      )
      .join("");
  }

  function ellipseSvg(view, cx, cy, major, minor, angleDeg, attributes = "") {
    const x = view.X(cx);
    const y = view.Y(cy);
    const rx = major * view.sx;
    const ry = minor * view.sy;
    return `<ellipse cx="${x}" cy="${y}" rx="${rx}" ry="${ry}" transform="rotate(${-angleDeg} ${x} ${y})" ${attributes} />`;
  }

  function circleSvg(view, cx, cy, radius, attributes = "") {
    return `<circle cx="${view.X(cx)}" cy="${view.Y(cy)}" r="${radius * view.sx}" ${attributes} />`;
  }

  function pointSvg(view, cx, cy, radius, fill, stroke = "#fff") {
    return `<circle cx="${view.X(cx)}" cy="${view.Y(cy)}" r="${radius}" fill="${fill}" stroke="${stroke}" stroke-width="2" />`;
  }

  /* ---------- 1. Three failure modes ---------- */

  function drawScaleScene() {
    const svgEl = $("scene-scale-svg");
    if (!svgEl) return;
    const view = makeView({
      left: 66,
      top: 22,
      width: 252,
      height: 188,
      xMin: 150,
      xMax: 190,
      yMin: 50,
      yMax: 80,
    });
    const P = { x: 170, y: 65 };
    const A = { x: 180, y: 65 };
    const B = { x: 170, y: 70 };
    const px = view.X(P.x);
    const py = view.Y(P.y);
    const ax = view.X(A.x);
    const ay = view.Y(A.y);
    const bx = view.X(B.x);
    const by = view.Y(B.y);

    const svg = [
      axes(view, {
        xTicks: [160, 180],
        yTicks: [60, 70],
        xLabel: "身高 / cm",
        yLabel: "体重 / kg",
      }),
      line(px, py, ax, ay, "measure-line", 'stroke="#b45309"'),
      line(px, py, bx, by, "measure-line", 'stroke="#6d28d9"'),
      pointSvg(view, P.x, P.y, 5, C.blue),
      pointSvg(view, A.x, A.y, 5, C.amber),
      pointSvg(view, B.x, B.y, 5, C.purple),
      svgText(px - 12, py + 18, "P", { cls: "point-label", fill: C.blue, anchor: "end" }),
      svgText(ax + 9, ay + 18, "A", { cls: "point-label", fill: C.amber, anchor: "start" }),
      svgText(bx + 8, by - 8, "B", { cls: "point-label", fill: C.purple, anchor: "start" }),
      svgText((px + ax) / 2, py - 10, "Δ 10", {
        cls: "chart-note",
        fill: C.amber,
        size: "10",
        weight: "650",
      }),
      svgText(bx + 10, (py + by) / 2, "Δ 5", {
        cls: "chart-note",
        fill: C.purple,
        anchor: "start",
        size: "10",
        weight: "650",
      }),
    ].join("");
    svgEl.innerHTML = svg;
  }

  function drawCorrelationScene() {
    const svgEl = $("scene-correlation-svg");
    if (!svgEl) return;
    const view = makeView({
      left: 85,
      top: 20,
      width: 190,
      height: 190,
      xMin: 150,
      xMax: 190,
      yMin: 150,
      yMax: 190,
    });
    const cloud = gaussianCloud(72, 8, 2.5, 45, 17, 170, 170);
    const A = { x: 180, y: 180 };
    const B = { x: 180, y: 160 };

    const svg = [
      axes(view, {
        xTicks: [160, 180],
        yTicks: [160, 180],
        xLabel: "身高 / cm",
        yLabel: "臂展 / cm",
      }),
      scatter(view, cloud, { fill: C.blue, opacity: 0.28, radius: 1.8 }),
      ellipseSvg(
        view,
        170,
        170,
        16,
        5,
        45,
        `fill="rgba(15, 118, 110, 0.10)" stroke="${C.teal}" stroke-width="2"`
      ),
      circleSvg(
        view,
        170,
        170,
        Math.sqrt(200),
        `fill="none" stroke="${C.amber}" stroke-width="1.7" stroke-dasharray="5 4"`
      ),
      pointSvg(view, A.x, A.y, 5, C.green),
      pointSvg(view, B.x, B.y, 5, C.red),
      svgText(view.X(A.x) + 8, view.Y(A.y) - 8, "A", {
        cls: "point-label",
        fill: C.green,
        anchor: "start",
      }),
      svgText(view.X(B.x) + 8, view.Y(B.y) + 17, "B", {
        cls: "point-label",
        fill: C.red,
        anchor: "start",
      }),
    ].join("");
    svgEl.innerHTML = svg;
  }

  function drawEllipseScene() {
    const svgEl = $("scene-ellipse-svg");
    if (!svgEl) return;
    const view = makeView({
      left: 85,
      top: 20,
      width: 190,
      height: 190,
      xMin: -4,
      xMax: 4,
      yMin: -4,
      yMax: 4,
    });
    const cloud = gaussianCloud(92, 1, 0.35, 20, 29, 0, 0);
    const major = (20 * Math.PI) / 180;
    const minor = (110 * Math.PI) / 180;
    const A = { x: 1.6 * Math.cos(major), y: 1.6 * Math.sin(major) };
    const B = { x: 1.0 * Math.cos(minor), y: 1.0 * Math.sin(minor) };

    const svg = [
      axes(view, {
        xTicks: [-2, 0, 2],
        yTicks: [-2, 0, 2],
        xLabel: "特征 1",
        yLabel: "特征 2",
      }),
      scatter(view, cloud, { fill: C.blue, opacity: 0.28, radius: 1.7 }),
      ellipseSvg(
        view,
        0,
        0,
        2,
        0.7,
        20,
        `fill="rgba(15, 118, 110, 0.10)" stroke="${C.teal}" stroke-width="2"`
      ),
      circleSvg(
        view,
        0,
        0,
        1.5,
        `fill="none" stroke="${C.amber}" stroke-width="1.7" stroke-dasharray="5 4"`
      ),
      pointSvg(view, A.x, A.y, 5, C.green),
      pointSvg(view, B.x, B.y, 5, C.red),
      svgText(view.X(A.x) + 8, view.Y(A.y) - 8, "A", {
        cls: "point-label",
        fill: C.green,
        anchor: "start",
      }),
      svgText(view.X(B.x) + 8, view.Y(B.y) + 17, "B", {
        cls: "point-label",
        fill: C.red,
        anchor: "start",
      }),
    ].join("");
    svgEl.innerHTML = svg;
  }

  /* ---------- 2. Whitening and Mahalanobis distance ---------- */

  const MAHA = {
    majorSd: 1.5,
    minorSd: 0.5,
    angleDeg: 35,
    rawRadius: 1.4,
  };
  const MAHA_VALUES = {
    p1EuclidRaw: MAHA.rawRadius,
    p2EuclidRaw: MAHA.rawRadius,
    p1Mahalanobis: MAHA.rawRadius / MAHA.majorSd,
    p2Mahalanobis: MAHA.rawRadius / MAHA.minorSd,
  };
  let spaceMode = "raw";

  function drawWhitenScene() {
    const svgEl = $("whiten-svg");
    if (!svgEl) return;
    const view = makeView({
      left: 150,
      top: 20,
      width: 300,
      height: 300,
      xMin: -5.5,
      xMax: 5.5,
      yMin: -5.5,
      yMax: 5.5,
    });
    const cloud = gaussianCloud(130, MAHA.majorSd, MAHA.minorSd, MAHA.angleDeg, 43, 0, 0);
    const rawAngle = (MAHA.angleDeg * Math.PI) / 180;
    const P1 = {
      x: MAHA.rawRadius * Math.cos(rawAngle),
      y: MAHA.rawRadius * Math.sin(rawAngle),
    };
    const P2 = {
      x: -MAHA.rawRadius * Math.sin(rawAngle),
      y: MAHA.rawRadius * Math.cos(rawAngle),
    };

    let svg = axes(view, {
      xTicks: [-4, 0, 4],
      yTicks: [-4, 0, 4],
      xLabel: "特征 1",
      yLabel: "特征 2",
    });

    if (spaceMode === "raw") {
      svg += scatter(view, cloud, { fill: C.blue, opacity: 0.28, radius: 1.8 });
      svg += ellipseSvg(
        view,
        0,
        0,
        MAHA.majorSd,
        MAHA.minorSd,
        MAHA.angleDeg,
        `fill="rgba(15, 118, 110, 0.10)" stroke="${C.teal}" stroke-width="2"`
      );
      svg += circleSvg(
        view,
        0,
        0,
        MAHA.rawRadius,
        `fill="none" stroke="${C.amber}" stroke-width="1.8" stroke-dasharray="5 4"`
      );
      svg += pointSvg(view, P1.x, P1.y, 5.2, C.green);
      svg += pointSvg(view, P2.x, P2.y, 5.2, C.red);
      svg += svgText(view.X(P1.x) + 9, view.Y(P1.y) - 9, "P1", {
        cls: "point-label",
        fill: C.green,
        anchor: "start",
      });
      svg += svgText(view.X(P2.x) + 9, view.Y(P2.y) - 9, "P2", {
        cls: "point-label",
        fill: C.red,
        anchor: "start",
      });
    } else {
      svg += scatter(
        view,
        cloud.map((p) => ({ x: p.u, y: p.v })),
        { fill: C.blue, opacity: 0.3, radius: 1.8 }
      );
      svg += circleSvg(
        view,
        0,
        0,
        1,
        `fill="rgba(15, 118, 110, 0.08)" stroke="${C.teal}" stroke-width="2"`
      );
      svg += pointSvg(view, MAHA_VALUES.p1Mahalanobis, 0, 5.2, C.green);
      svg += pointSvg(view, 0, MAHA_VALUES.p2Mahalanobis, 5.2, C.red);
      svg += svgText(view.X(MAHA_VALUES.p1Mahalanobis) + 9, view.Y(0) - 9, "P1", {
        cls: "point-label",
        fill: C.green,
        anchor: "start",
      });
      svg += svgText(view.X(0) + 9, view.Y(MAHA_VALUES.p2Mahalanobis) - 9, "P2", {
        cls: "point-label",
        fill: C.red,
        anchor: "start",
      });
    }
    svgEl.innerHTML = svg;
  }

  function updateWhitenReadout() {
    const readout = $("whiten-readout");
    const caption = $("whiten-caption");
    if (!readout || !caption) return;
    const raw = spaceMode === "raw";
    const p1Euclid = raw ? MAHA_VALUES.p1EuclidRaw : MAHA_VALUES.p1Mahalanobis;
    const p2Euclid = raw ? MAHA_VALUES.p2EuclidRaw : MAHA_VALUES.p2Mahalanobis;
    readout.innerHTML = `
      <div class="readout-item"><span>P1 沿长轴</span><strong>欧氏 ${p1Euclid.toFixed(2)} · 马氏 ${MAHA_VALUES.p1Mahalanobis.toFixed(2)}</strong></div>
      <div class="readout-item"><span>P2 沿短轴</span><strong>欧氏 ${p2Euclid.toFixed(2)} · 马氏 ${MAHA_VALUES.p2Mahalanobis.toFixed(2)}</strong></div>
      <div class="readout-item"><span>${raw ? "两个点的几何距离" : "白化后看欧氏"}</span><strong>${raw ? "都在同一个圆上" : "正好等于各自马氏距离"}</strong></div>
      <div class="readout-item"><span>两种尺子</span><strong>${raw ? "欧氏相同，马氏不同" : "现在一致"}</strong></div>
    `;
    caption.textContent = raw
      ? "P1 和 P2 到中心的欧氏距离都是 1.40；但 P1 沿长轴、P2 沿短轴，马氏距离分别是 0.93 和 2.80。"
      : "白化后，原来的协方差椭圆变成单位圆；P1 到中心的欧氏距离是 0.93，P2 是 2.80——这正是它们原来的马氏距离。";
  }

  function setSpaceMode(mode) {
    spaceMode = mode;
    document.querySelectorAll("[data-space]").forEach((btn) => {
      btn.classList.toggle("is-active", btn.dataset.space === mode);
    });
    drawWhitenScene();
    updateWhitenReadout();
  }

  /* ---------- 3. Statistical ellipses ---------- */

  function drawChiScene() {
    const svgEl = $("chi-svg");
    if (!svgEl) return;
    const view = makeView({
      left: 150,
      top: 20,
      width: 300,
      height: 300,
      xMin: -4,
      xMax: 4,
      yMin: -4,
      yMax: 4,
    });
    const cloud = gaussianCloud(100, 1, 0.35, 30, 37, 0, 0);
    const major = (30 * Math.PI) / 180;

    let svg = axes(view, {
      xTicks: [-2, 0, 2],
      yTicks: [-2, 0, 2],
      xLabel: "特征 1",
      yLabel: "特征 2",
    });
    svg += scatter(view, cloud, { fill: C.blue, opacity: 0.28, radius: 1.8 });
    [1, 2, 3].forEach((d) => {
      svg += ellipseSvg(
        view,
        0,
        0,
        d,
        0.35 * d,
        30,
        `fill="${d === 1 ? "rgba(15, 118, 110, 0.08)" : "none"}" stroke="${d === 3 ? C.amber : C.teal}" stroke-width="${d === 3 ? 1.8 : 1.5}" ${d === 3 ? 'stroke-dasharray="5 4"' : ""}`
      );
    });
    [1, 2, 3].forEach((d) => {
      const x = d * Math.cos(major);
      const y = d * Math.sin(major);
      svg += svgText(view.X(x) + 8, view.Y(y) - 8, `d_M=${d}`, {
        cls: "chart-note",
        fill: d === 3 ? C.amber : C.teal,
        anchor: "start",
        size: "10",
        weight: "650",
      });
    });
    svgEl.innerHTML = svg;
  }

  /* ---------- 4. Failure modes of the estimator ---------- */

  function drawCostDiagrams() {
    const smallEl = $("cost-small-svg");
    if (smallEl) {
      const view = makeView({
        left: 24,
        top: 20,
        width: 252,
        height: 180,
        xMin: -3,
        xMax: 3,
        yMin: -2.5,
        yMax: 2.5,
      });
      const sample = gaussianCloud(8, 0.9, 0.35, 25, 5, 0, 0);
      let svg = scatter(view, sample, { fill: C.blue, opacity: 0.65, radius: 2.5 });
      svg += ellipseSvg(
        view,
        0,
        0,
        1.2,
        0.4,
        25,
        `fill="none" stroke="${C.teal}" stroke-width="1.8" stroke-dasharray="5 4"`
      );
      svg += ellipseSvg(
        view,
        0.1,
        -0.1,
        1.4,
        0.9,
        -20,
        `fill="rgba(180, 83, 9, 0.08)" stroke="${C.amber}" stroke-width="2"`
      );
      svg += svgText(view.left + 3, 15, "真实", {
        cls: "chart-soft",
        fill: C.teal,
        anchor: "start",
        size: "10",
        weight: "650",
      });
      svg += svgText(view.right - 4, 15, "估出的 Σ", {
        cls: "chart-soft",
        fill: C.amber,
        anchor: "end",
        size: "10",
        weight: "650",
      });
      smallEl.innerHTML = svg;
    }

    const multiEl = $("cost-multimodal-svg");
    if (multiEl) {
      const view = makeView({
        left: 24,
        top: 20,
        width: 252,
        height: 180,
        xMin: -3,
        xMax: 3,
        yMin: -2.5,
        yMax: 2.5,
      });
      const clusterA = gaussianCloud(36, 0.42, 0.24, 0, 51, -1.1, 0.55);
      const clusterB = gaussianCloud(36, 0.42, 0.24, 0, 52, 1.1, -0.55);
      let svg = scatter(view, clusterA, { fill: C.blue, opacity: 0.55, radius: 2.2 });
      svg += scatter(view, clusterB, { fill: C.purple, opacity: 0.55, radius: 2.2 });
      svg += ellipseSvg(
        view,
        0,
        0,
        1.8,
        0.85,
        -20,
        `fill="rgba(15, 118, 110, 0.06)" stroke="${C.teal}" stroke-width="1.8" stroke-dasharray="5 4"`
      );
      svg += svgText(view.X(-1.1), view.Y(1.1), "一团", {
        cls: "chart-soft",
        fill: C.blue,
        size: "10",
        weight: "650",
      });
      svg += svgText(view.X(1.1), view.Y(-1.1), "另一团", {
        cls: "chart-soft",
        fill: C.purple,
        size: "10",
        weight: "650",
      });
      multiEl.innerHTML = svg;
    }
  }

  /* ---------- Boot ---------- */

  drawScaleScene();
  drawCorrelationScene();
  drawEllipseScene();
  drawWhitenScene();
  updateWhitenReadout();
  drawChiScene();
  drawCostDiagrams();

  document.querySelectorAll("[data-space]").forEach((btn) => {
    btn.addEventListener("click", () => setSpaceMode(btn.dataset.space));
  });
})();
