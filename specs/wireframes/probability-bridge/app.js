(function () {
  "use strict";

  /* ---------- 先验 / 似然 / 后验曲线 ---------- */

  const curveSvg = document.getElementById("bridge-curves");
  const shiftInput = document.getElementById("obs-shift");
  const shiftOutput = document.getElementById("obs-shift-out");

  const prior = { mean: 0, sigma: 1 };
  const likelihoodSigma = 0.6;
  const xMin = -4;
  const xMax = 4;
  const samples = 181;
  const chart = { width: 620, height: 330, left: 34, right: 18, top: 26, bottom: 40 };
  const plotW = chart.width - chart.left - chart.right;
  const plotH = chart.height - chart.top - chart.bottom;

  function gaussian(x, mean, sigma) {
    return Math.exp(-0.5 * ((x - mean) / sigma) ** 2) / (sigma * Math.sqrt(2 * Math.PI));
  }

  function drawCurveChart() {
    const reading = Number(shiftInput.value);
    const likelihood = { mean: reading, sigma: likelihoodSigma };
    const precision = 1 / prior.sigma ** 2 + 1 / likelihood.sigma ** 2;
    const posteriorMean =
      (prior.mean / prior.sigma ** 2 + likelihood.mean / likelihood.sigma ** 2) / precision;
    const posteriorSigma = 1 / Math.sqrt(precision);

    const xValues = Array.from(
      { length: samples },
      (_, index) => xMin + ((xMax - xMin) * index) / (samples - 1)
    );
    const priorValues = xValues.map((x) => gaussian(x, prior.mean, prior.sigma));
    const likelihoodValues = xValues.map((x) => gaussian(x, likelihood.mean, likelihood.sigma));
    const posteriorValues = xValues.map((x) => gaussian(x, posteriorMean, posteriorSigma));
    const peak = Math.max(...priorValues, ...likelihoodValues, ...posteriorValues);
    const yMax = peak * 1.16;
    const yBase = chart.top + plotH;

    const xToPx = (x) => chart.left + ((x - xMin) / (xMax - xMin)) * plotW;
    const yToPx = (value) => chart.top + plotH - (value / yMax) * plotH;

    function curvePath(values) {
      return values
        .map((value, index) => {
          const x = xToPx(xValues[index]);
          const y = yToPx(value);
          return `${index === 0 ? "M" : "L"}${x.toFixed(1)},${y.toFixed(1)}`;
        })
        .join(" ");
    }

    function areaPath(values) {
      return `${curvePath(values)} L${xToPx(xMax).toFixed(1)},${yBase.toFixed(1)} L${xToPx(
        xMin
      ).toFixed(1)},${yBase.toFixed(1)} Z`;
    }

    const zeroLine = xToPx(0);
    const readingLine = xToPx(reading);
    const gridLines = [-4, -2, 0, 2, 4]
      .map((tick) => {
        const x = xToPx(tick);
        return `<line x1="${x}" y1="${chart.top}" x2="${x}" y2="${yBase}" stroke="#edf3fa" stroke-width="1" />`;
      })
      .join("");
    const xLabels = [-4, -2, 0, 2, 4]
      .map((tick) => {
        const x = xToPx(tick);
        return `<text x="${x}" y="${yBase + 21}" text-anchor="middle" fill="#94a3b8" font-size="10" font-family="ui-monospace, SFMono-Regular, Menlo, Consolas, monospace">${
          tick > 0 ? `+${tick}` : tick
        }</text>`;
      })
      .join("");

    curveSvg.innerHTML = `
      <style>
        .bridge-prior { fill: rgba(100, 116, 139, 0.10); stroke: #64748b; stroke-width: 2.2; }
        .bridge-likelihood { fill: rgba(180, 83, 9, 0.08); stroke: #b45309; stroke-width: 2.2; }
        .bridge-posterior { fill: rgba(15, 118, 110, 0.20); stroke: #0f766e; stroke-width: 3; }
        .bridge-ink { fill: #39465e; font-family: "Noto Sans SC", "PingFang SC", "Microsoft YaHei", sans-serif; }
      </style>
      <rect x="0" y="0" width="${chart.width}" height="${chart.height}" fill="#fbfdff" />
      ${gridLines}
      <line x1="${chart.left}" y1="${yBase}" x2="${chart.width - chart.right}" y2="${yBase}" stroke="#b9c9dc" stroke-width="1.3" />
      <line x1="${zeroLine}" y1="${chart.top}" x2="${zeroLine}" y2="${yBase}" stroke="#cbd5e1" stroke-width="1.2" stroke-dasharray="3 5" />
      <line x1="${readingLine}" y1="${chart.top}" x2="${readingLine}" y2="${yBase}" stroke="#b45309" stroke-width="1.4" stroke-dasharray="5 4" />
      <path d="${areaPath(priorValues)}" class="bridge-prior" />
      <path d="${areaPath(likelihoodValues)}" class="bridge-likelihood" />
      <path d="${areaPath(posteriorValues)}" class="bridge-posterior" />
      <path d="${curvePath(priorValues)}" class="bridge-prior" fill="none" />
      <path d="${curvePath(likelihoodValues)}" class="bridge-likelihood" fill="none" />
      <path d="${curvePath(posteriorValues)}" class="bridge-posterior" fill="none" />
      <text x="${readingLine + 6}" y="${chart.top + 13}" class="bridge-ink" font-size="10.5" font-weight="700" fill="#b45309">这次读数</text>
      ${xLabels}
      <text x="${chart.width - chart.right}" y="${chart.height - 6}" text-anchor="end" fill="#8692a4" font-size="10" font-family="Noto Sans SC, PingFang SC, sans-serif">位置（示意）</text>
    `;

    const sign = reading > 0 ? "+" : "";
    shiftOutput.textContent = `${sign}${reading.toFixed(1)}`;
  }

  shiftInput.addEventListener("input", drawCurveChart);
  drawCurveChart();

  /* ---------- 单椭圆近似开关 ---------- */

  const fitToggle = document.getElementById("fit-toggle");
  const shapeGallery = document.getElementById("shape-gallery");

  fitToggle.addEventListener("change", () => {
    shapeGallery.classList.toggle("hide-fit", !fitToggle.checked);
  });

  /* ---------- 协方差矩阵 / 边缘分布 ---------- */

  const covarianceDemo = document.getElementById("cov-demo");
  const covarianceToggle = document.getElementById("cov-toggle");
  const covarianceHint = document.getElementById("cov-hint");
  const covarianceCaption = document.getElementById("cov-caption");
  let positionOnly = false;

  covarianceToggle.addEventListener("click", () => {
    positionOnly = !positionOnly;
    covarianceDemo.classList.toggle("is-position-only", positionOnly);
    covarianceToggle.textContent = positionOnly ? "显示全部 4×4" : "只看 x、y";
    covarianceToggle.setAttribute("aria-pressed", String(positionOnly));
    covarianceHint.textContent = positionOnly
      ? "当前：只看位置块，yaw / v 已淡化"
      : "当前：完整 4×4 表，位置块高亮";
    covarianceCaption.textContent = positionOnly
      ? "把 yaw、v 的行列淡化后，留下的是位置的边缘分布；二维椭圆只描述 x、y。"
      : "左上角 2×2 子块，就是第 7 课画二维位置椭圆时使用的信息。";
  });
})();
