/* Four-station estimation warm-up for the EKF lesson.
 * The numbers are deliberately simple 1-D teaching examples, not repo output.
 * No persistence: reloading always resets the examples.
 */
(() => {
  "use strict";

  const DOMAIN = { min: 8, max: 13 };
  const $ = (id) => document.getElementById(id);

  function formatNumber(value, decimals = 2) {
    return Number(value.toFixed(decimals)).toString();
  }

  function placeBand(element, mean, sigma) {
    const left = ((mean - sigma - DOMAIN.min) / (DOMAIN.max - DOMAIN.min)) * 100;
    const width = ((2 * sigma) / (DOMAIN.max - DOMAIN.min)) * 100;
    element.style.left = `${left}%`;
    element.style.width = `${width}%`;
  }

  function placeMarker(element, mean) {
    const left = ((mean - DOMAIN.min) / (DOMAIN.max - DOMAIN.min)) * 100;
    element.style.left = `${left}%`;
  }

  function combine(meanA, sigmaA, meanB, sigmaB) {
    const weightA = 1 / (sigmaA * sigmaA);
    const weightB = 1 / (sigmaB * sigmaB);
    return {
      mean: (weightA * meanA + weightB * meanB) / (weightA + weightB),
      sigma: 1 / Math.sqrt(weightA + weightB),
      weightA: weightA / (weightA + weightB),
      weightB: weightB / (weightA + weightB),
    };
  }

  function initStep1() {
    const slider = $("s1-sigma");
    const output = $("s1-output");
    const value = $("s1-value");
    const band = $("s1-band");
    const marker = $("s1-marker");

    const render = () => {
      const sigma = Number(slider.value);
      placeBand(band, 10, sigma);
      placeMarker(marker, 10);
      output.textContent = `±${formatNumber(sigma)} m`;
      value.textContent = `10.0 ± ${formatNumber(sigma)} m`;
    };

    slider.addEventListener("input", render);
    render();
  }

  function initStep2() {
    const sliderA = $("s2-a-sigma");
    const sliderB = $("s2-b-sigma");
    const outA = $("s2-a-out");
    const outB = $("s2-b-out");
    const outWeights = $("s2-weights");
    const valueA = $("s2-a-value");
    const valueB = $("s2-b-value");
    const valueResult = $("s2-r-value");
    const bandA = $("s2-a-band");
    const bandB = $("s2-b-band");
    const bandResult = $("s2-r-band");
    const markerA = $("s2-a-marker");
    const markerB = $("s2-b-marker");
    const markerResult = $("s2-r-marker");
    const meanA = 10;
    const meanB = 10.6;

    const render = () => {
      const sigmaA = Number(sliderA.value);
      const sigmaB = Number(sliderB.value);
      const result = combine(meanA, sigmaA, meanB, sigmaB);

      placeBand(bandA, meanA, sigmaA);
      placeBand(bandB, meanB, sigmaB);
      placeBand(bandResult, result.mean, result.sigma);
      placeMarker(markerA, meanA);
      placeMarker(markerB, meanB);
      placeMarker(markerResult, result.mean);

      outA.textContent = `±${formatNumber(sigmaA)} m`;
      outB.textContent = `±${formatNumber(sigmaB)} m`;
      valueA.textContent = `10.0 ± ${formatNumber(sigmaA)} m`;
      valueB.textContent = `10.6 ± ${formatNumber(sigmaB)} m`;
      valueResult.textContent = `${result.mean.toFixed(2)} ± ${result.sigma.toFixed(2)} m`;

      const weightA = Math.round(result.weightA * 100);
      const weightB = Math.round(result.weightB * 100);
      const closer = weightA > weightB ? "A" : weightB > weightA ? "B" : "两者";
      outWeights.textContent =
        `A 的权重约 ${weightA}% · B 的权重约 ${weightB}%；` +
        `${closer} 的范围更窄，合成结果更靠近 ${closer}。`;
    };

    sliderA.addEventListener("input", render);
    sliderB.addEventListener("input", render);
    render();
  }

  function initStep3() {
    const predictButton = $("s3-predict");
    const updateButton = $("s3-update");
    const resetButton = $("s3-reset");
    const predRow = $("s3-pred-row");
    const gpsRow = $("s3-gps-row");
    const mergedRow = $("s3-merged-row");
    const status = $("s3-status");
    const mergedValue = $("s3-merged-value");

    const prior = { mean: 10, sigma: 0.3 };
    const predicted = { mean: 11, sigma: 0.5 };
    const gps = { mean: 11.2, sigma: 0.3 };
    const merged = combine(predicted.mean, predicted.sigma, gps.mean, gps.sigma);

    placeBand($("s3-prior-band"), prior.mean, prior.sigma);
    placeMarker($("s3-prior-marker"), prior.mean);
    placeBand($("s3-pred-band"), predicted.mean, predicted.sigma);
    placeMarker($("s3-pred-marker"), predicted.mean);
    placeBand($("s3-gps-band"), gps.mean, gps.sigma);
    placeMarker($("s3-gps-marker"), gps.mean);
    placeBand($("s3-merged-band"), merged.mean, merged.sigma);
    placeMarker($("s3-merged-marker"), merged.mean);
    mergedValue.textContent = `${merged.mean.toFixed(2)} ± ${merged.sigma.toFixed(2)} m`;

    let stage = 0;

    const render = () => {
      predRow.hidden = stage < 1;
      gpsRow.hidden = stage < 2;
      mergedRow.hidden = stage < 2;
      updateButton.hidden = stage !== 1;
      predictButton.hidden = stage !== 0;
      resetButton.hidden = stage !== 2;

      if (stage === 0) {
        status.textContent = "先按运动往前走一步。";
      } else if (stage === 1) {
        status.textContent = "走一步后范围从 ±0.30 变为 ±0.50 米；还没有 GPS。";
      } else {
        status.textContent = `GPS 来了：预测和观测按把握合成，范围收窄到 ±${merged.sigma.toFixed(2)} 米。`;
      }
    };

    predictButton.addEventListener("click", () => {
      stage = 1;
      render();
    });

    updateButton.addEventListener("click", () => {
      stage = 2;
      render();
    });

    resetButton.addEventListener("click", () => {
      stage = 0;
      render();
    });

    render();
  }

  function initStep4() {
    const slider = $("s4-rho");
    const output = $("s4-output");
    const status = $("s4-status");
    const ellipse = $("s4-ellipse");
    const group = $("s4-ellipse-group");

    const sigmaX = 1;
    const sigmaY = 0.6;
    const varianceX = sigmaX * sigmaX;
    const varianceY = sigmaY * sigmaY;
    const scale = 58;

    const render = () => {
      const rho = Number(slider.value);
      const covariance = rho * sigmaX * sigmaY;
      const halfDiff = (varianceX - varianceY) / 2;
      const spread = Math.sqrt(halfDiff * halfDiff + covariance * covariance);
      const lambdaMajor = (varianceX + varianceY) / 2 + spread;
      const lambdaMinor = (varianceX + varianceY) / 2 - spread;
      const radiusX = 2 * Math.sqrt(Math.max(lambdaMajor, 0)) * scale;
      const radiusY = 2 * Math.sqrt(Math.max(lambdaMinor, 0)) * scale;
      const angle = (0.5 * Math.atan2(2 * covariance, varianceX - varianceY) * 180) / Math.PI;

      ellipse.setAttribute("rx", radiusX.toFixed(1));
      ellipse.setAttribute("ry", radiusY.toFixed(1));
      /* The SVG y-axis points down, while the station labels y upward. */
      group.setAttribute("transform", `rotate(${(-angle).toFixed(2)} 210 160)`);

      let word = "基本独立";
      let sentence = "x 和 y 的误差基本各走各的；椭圆几乎不倾斜。";
      let direction = 0;

      if (rho > 0.12) {
        word = "一起偏";
        sentence = "x 偏大时，y 也容易偏大；椭圆向同一方向倾斜。";
        direction = 1;
      } else if (rho < -0.12) {
        word = "反向偏";
        sentence = "x 偏大时，y 反而容易偏小；椭圆向反方向倾斜。";
        direction = -1;
      }

      output.textContent = word;
      status.textContent = sentence;
      group.dataset.correlation = direction ? String(direction) : "none";
    };

    slider.addEventListener("input", render);
    render();
  }

  initStep1();
  initStep2();
  initStep3();
  initStep4();
})();
