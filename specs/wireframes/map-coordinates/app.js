/* Eight-and-a-half bridge: direction+distance to grid row/column.
 * All drawings are small teaching examples, not repo output.
 * Zero persistence: reload always returns to the initial sliders.
 */
(() => {
  "use strict";

  const $ = (id) => document.getElementById(id);
  const fmt = (value, decimals = 2) => Number(value.toFixed(decimals)).toFixed(decimals);

  /* ---------- 1. Polar-looking point from direction + distance ---------- */

  function initPolar() {
    const svg = $("polar-svg");
    const angleInput = $("polar-angle");
    const distanceInput = $("polar-distance");
    const angleOut = $("polar-angle-out");
    const distanceOut = $("polar-distance-out");
    const rightOut = $("polar-right");
    const downOut = $("polar-down");
    const caption = $("polar-caption");

    const W = 620;
    const H = 380;
    const cx = W / 2;
    const cy = 174;
    const scale = 122;

    const render = () => {
      const angleDeg = Number(angleInput.value);
      const distance = Number(distanceInput.value);
      const theta = (angleDeg * Math.PI) / 180;
      const right = distance * Math.cos(theta);
      const down = distance * Math.sin(theta);
      const ex = cx + right * scale;
      const ey = cy + down * scale;
      const arcR = 25;
      const arcEndX = cx + arcR * Math.cos(theta);
      const arcEndY = cy + arcR * Math.sin(theta);
      const largeArc = angleDeg > 180 ? 1 : 0;
      const rings = [0.5, 1.0]
        .map((radius) => {
          const r = radius * scale;
          return `
            <circle cx="${cx}" cy="${cy}" r="${r}" fill="none" stroke="#e3edf6" stroke-width="1" stroke-dasharray="4 5" />
            <text x="${cx + r + 5}" y="${cy + 17}" fill="#9aa8ba" font-size="10">${radius.toFixed(1)}m</text>`;
        })
        .join("");

      svg.innerHTML = `
        <rect x="0" y="0" width="${W}" height="${H}" fill="#fbfdff" />
        ${rings}
        <line x1="46" y1="${cy}" x2="${W - 45}" y2="${cy}" stroke="#cbd8e6" stroke-width="1.4" />
        <line x1="${cx}" y1="30" x2="${cx}" y2="${H - 30}" stroke="#cbd8e6" stroke-width="1.4" />
        <text x="${W - 38}" y="${cy - 9}" fill="#66748a" font-size="12">右</text>
        <text x="${cx + 9}" y="${H - 38}" fill="#66748a" font-size="12">下</text>
        <text x="48" y="${cy - 10}" fill="#8692a4" font-size="11">机器人自身坐标系</text>
        <line x1="${cx}" y1="${cy}" x2="${ex}" y2="${ey}" stroke="#0f766e" stroke-width="3" stroke-linecap="round" />
        <circle cx="${cx}" cy="${cy}" r="7" fill="#1d4ed8" stroke="#fff" stroke-width="2.5" />
        <circle cx="${ex}" cy="${ey}" r="6" fill="#b45309" stroke="#fff" stroke-width="2.5" />
        <text x="${ex + 10}" y="${ey - 10}" fill="#8a3e0a" font-size="11" font-weight="700">这个点</text>
        <text x="${cx - 38}" y="${cy + 25}" fill="#66748a" font-size="10.5">机器人</text>
        <path d="M ${cx + arcR} ${cy} A ${arcR} ${arcR} 0 ${largeArc} 1 ${arcEndX} ${arcEndY}" fill="none" stroke="#b45309" stroke-width="1.4" stroke-dasharray="3 4" />
        <text x="${cx + 29}" y="${cy - 13}" fill="#b45309" font-size="10">0° 从右边起算</text>
      `;

      angleOut.textContent = `${angleDeg}°`;
      distanceOut.textContent = `${fmt(distance, 2)} m`;
      rightOut.textContent = `${right >= 0 ? "+" : "−"}${Math.abs(right).toFixed(3)} m`;
      downOut.textContent = `${down >= 0 ? "+" : "−"}${Math.abs(down).toFixed(3)} m`;
      caption.textContent =
        `在这组数据里，方向 ${angleDeg}°、距离 ${distance.toFixed(2)}m 的射线，` +
        `终点大约在机器人向右 ${right.toFixed(2)}m、向下 ${down.toFixed(2)}m 的位置。`;
    };

    angleInput.addEventListener("input", render);
    distanceInput.addEventListener("input", render);
    render();
  }

  /* ---------- 2. The map frame and negative coordinates ---------- */

  function initNegativeFrame() {
    const svg = $("s2-svg");
    const downInput = $("s2-down");
    const rightInput = $("s2-right");
    const downOut = $("s2-down-out");
    const rightOut = $("s2-right-out");
    const relative = $("s2-relative");
    const caption = $("s2-caption");

    const W = 620;
    const H = 420;
    const left = 150;
    const top = 40;
    const scale = 107;
    const minRight = -1;
    const maxRight = 1;
    const minDown = -1;
    const maxDown = 2;

    const render = () => {
      const down = Number(downInput.value);
      const right = Number(rightInput.value);
      const mapRight = (value) => left + (value - minRight) * scale;
      const mapDown = (value) => top + (value - minDown) * scale;
      const robotX = mapRight(0);
      const robotY = mapDown(0);
      const px = mapRight(right);
      const py = mapDown(down);

      const verticalTicks = [-1, 0, 1, 2]
        .map((v) => `<line x1="${left}" y1="${mapDown(v)}" x2="${left + 2 * scale}" y2="${mapDown(v)}" stroke="#e6eef7" stroke-width="1" />`)
        .join("");
      const horizontalTicks = [-1, 0, 1]
        .map((v) => `<line x1="${mapRight(v)}" y1="${top}" x2="${mapRight(v)}" y2="${top + 3 * scale}" stroke="#e6eef7" stroke-width="1" />`)
        .join("");
      const downLabels = [-1, 0, 1, 2]
        .map((v) => `<text x="${left - 12}" y="${mapDown(v) + 4}" text-anchor="end" fill="#8692a4" font-size="10.5">${v > 0 ? `+${v}` : v}</text>`)
        .join("");
      const rightLabels = [-1, 0, 1]
        .map((v) => `<text x="${mapRight(v)}" y="${top + 3 * scale + 20}" text-anchor="middle" fill="#8692a4" font-size="10.5">${v > 0 ? `+${v}` : v}</text>`)
        .join("");

      svg.innerHTML = `
        <rect x="0" y="0" width="${W}" height="${H}" fill="#fbfdff" />
        <text x="${left}" y="${top - 13}" fill="#39465e" font-size="12" font-weight="700">地图框（向下 -1 ~ +2m，向右 -1 ~ +1m）</text>
        <rect x="${left}" y="${top}" width="${2 * scale}" height="${3 * scale}" fill="#fffdf4" stroke="#cbd8e6" stroke-width="1.5" rx="3" />
        ${verticalTicks}${horizontalTicks}
        <text x="${left - 12}" y="${top - 13}" text-anchor="end" fill="#8692a4" font-size="10">向下</text>
        <text x="${left + 2 * scale + 12}" y="${top + 3 * scale}" fill="#8692a4" font-size="10">向右</text>
        ${downLabels}${rightLabels}
        <line x1="${robotX}" y1="${robotY}" x2="${px}" y2="${py}" stroke="#c4a46b" stroke-width="2" stroke-dasharray="5 4" />
        <circle cx="${robotX}" cy="${robotY}" r="7" fill="#1d4ed8" stroke="#fff" stroke-width="2.5" />
        <text x="${robotX + 10}" y="${robotY - 9}" fill="#1d4ed8" font-size="10.5" font-weight="700">机器人 (0,0)</text>
        <circle cx="${px}" cy="${py}" r="6" fill="${down < 0 || right < 0 ? "#b45309" : "#0f766e"}" stroke="#fff" stroke-width="2.5" />
        <text x="${px + 10}" y="${py - 10}" fill="${down < 0 || right < 0 ? "#8a3e0a" : "#0f766e"}" font-size="10.5" font-weight="700">扫描点</text>
      `;

      downOut.textContent = `${fmt(down, 2)} m`;
      rightOut.textContent = `${fmt(right, 2)} m`;
      relative.textContent = `向下 ${down >= 0 ? "+" : "−"}${Math.abs(down).toFixed(2)}m，向右 ${right >= 0 ? "+" : "−"}${Math.abs(right).toFixed(2)}m`;
      const negative = down < 0 || right < 0;
      relative.parentElement.classList.toggle("is-negative", negative);
      caption.textContent = negative
        ? "点在机器人上方/左边时，以机器人为原点的米数就是负的；地图框没有变，负号只是两套零点还没对齐。"
        : "现在点在机器人右下方，两个数都是正的；换个方向扫到左上方时，它们又会变成负的。";
    };

    downInput.addEventListener("input", render);
    rightInput.addEventListener("input", render);
    render();
  }

  /* ---------- 3. Shift the map frame; do not take absolute values ---------- */

  function initShiftVsAbs() {
    const svg = $("s3-svg");
    const xInput = $("s3-x");
    const xOut = $("s3-x-out");
    const shiftOut = $("s3-shift");
    const absOut = $("s3-abs");
    const caption = $("s3-caption");

    const W = 620;
    const H = 340;
    const left = 42;
    const cell = 26.8;
    const cells = 20;
    const cellH = 28;

    const row = (y, label, mode, x) => {
      const value = mode === "abs" ? Math.abs(x) : x;
      const index = Math.max(0, Math.min(cells - 1, Math.round((value + 1) / 0.1)));
      const markerX = left + ((value + 1) / 2) * cells * cell;
      const fill = y > 200 ? "#fff3f0" : "#f7fbfa";
      const stroke = y > 200 ? "#e9c7c1" : "#c7e2dd";
      const active = y > 200 ? "#f0b4ab" : "#a9ded7";
      const titleColor = y > 200 ? "#9f3025" : "#0f766e";
      let cellHtml = "";
      for (let i = 0; i < cells; i += 1) {
        cellHtml += `<rect x="${left + i * cell}" y="${y}" width="${cell}" height="${cellH}" fill="${i === index ? active : fill}" stroke="${stroke}" stroke-width="1" />`;
      }
      return `
        <text x="${left}" y="${y - 15}" fill="${titleColor}" font-size="12" font-weight="700">${label}</text>
        ${cellHtml}
        <line x1="${markerX}" y1="${y - 4}" x2="${markerX}" y2="${y + cellH + 4}" stroke="${titleColor}" stroke-width="2.2" />
        <circle cx="${markerX}" cy="${y + cellH / 2}" r="5" fill="${titleColor}" stroke="#fff" stroke-width="2" />
        <text x="${left + cells * cell + 8}" y="${y + cellH / 2 + 4}" fill="${titleColor}" font-size="10.5">第 ${index} 格</text>
      `;
    };

    const render = () => {
      const x = Number(xInput.value);
      const shiftIndex = Math.max(0, Math.min(cells - 1, Math.round((x + 1) / 0.1)));
      const absValue = Math.abs(x);
      const absIndex = Math.max(0, Math.min(cells - 1, Math.round((absValue + 1) / 0.1)));
      const zeroX = left + ((0 + 1) / 2) * cells * cell;
      const labels = [0, 5, 10, 15, 19]
        .map((i) => `<text x="${left + (i + 0.5) * cell}" y="322" text-anchor="middle" fill="#8692a4" font-size="10">${i}</text>`)
        .join("");

      svg.innerHTML = `
        <rect x="0" y="0" width="${W}" height="${H}" fill="#fbfdff" />
        ${row(68, "正确：整张地图一起平移", "shift", x)}
        ${row(214, "错误：先把负数取绝对值", "abs", x)}
        <line x1="${zeroX}" y1="52" x2="${zeroX}" y2="176" stroke="#1d4ed8" stroke-width="1.3" stroke-dasharray="4 5" />
        <line x1="${zeroX}" y1="198" x2="${zeroX}" y2="286" stroke="#1d4ed8" stroke-width="1.3" stroke-dasharray="4 5" />
        <text x="${left + 24}" y="302" fill="#8692a4" font-size="10">地图框：-1m</text>
        <text x="${zeroX}" y="302" text-anchor="middle" fill="#1d4ed8" font-size="10">机器人 0</text>
        <text x="${left + cells * cell - 6}" y="302" text-anchor="end" fill="#8692a4" font-size="10">+1m</text>
        ${labels}
      `;

      xOut.textContent = `${fmt(x, 2)} m`;
      shiftOut.textContent = `(${x.toFixed(2)} − (-1)) / 0.10 = ${shiftIndex} → 第 ${shiftIndex} 格`;
      absOut.textContent = `|${x.toFixed(2)}| = ${absValue.toFixed(2)} → 第 ${absIndex} 格`;
      if (x > 0.001) {
        caption.textContent =
          "点在机器人右边时，两种做法碰巧得到同一个结果；一旦把点移到左边，取绝对值会把它镜像到右边，而平移会留在左边。";
      } else if (x < -0.001) {
        caption.textContent =
          "取绝对值并没有把地图搬过来，它把点从左边镜像到了右边。正确做法是整张地图平移，点的相对位置不变。";
      } else {
        caption.textContent =
          "现在点正好在机器人原点，两种做法暂时重合；一旦出现负坐标，取绝对值就会把左边镜像到右边。";
      }
    };

    xInput.addEventListener("input", render);
    render();
  }

  /* ---------- 4. Continuous metres to row and column ---------- */

  function initMetresToCell() {
    const svg = $("s4-svg");
    const downInput = $("s4-down");
    const rightInput = $("s4-right");
    const downOut = $("s4-down-out");
    const rightOut = $("s4-right-out");
    const cellOut = $("s4-cell");
    const caption = $("s4-caption");

    const W = 620;
    const H = 420;
    const left = 195;
    const top = 48;
    const cellSize = 21;
    const rows = 15;
    const cols = 10;
    const resolution = 0.2;

    const render = () => {
      const down = Number(downInput.value);
      const right = Number(rightInput.value);
      const row = Math.max(0, Math.min(rows - 1, Math.round((down + 1) / resolution)));
      const col = Math.max(0, Math.min(cols - 1, Math.round((right + 1) / resolution)));
      const px = left + ((right + 1) / resolution) * cellSize;
      const py = top + ((down + 1) / resolution) * cellSize;
      const robotPx = left + (1 / resolution) * cellSize;
      const robotPy = top + (1 / resolution) * cellSize;

      let cells = "";
      for (let r = 0; r < rows; r += 1) {
        for (let c = 0; c < cols; c += 1) {
          const isSelected = r === row && c === col;
          cells += `<rect x="${left + c * cellSize}" y="${top + r * cellSize}" width="${cellSize}" height="${cellSize}" fill="${isSelected ? "#bfe8e2" : r % 2 === c % 2 ? "#fbfdff" : "#f5f9fd"}" stroke="#dce8f3" stroke-width="0.85" />`;
        }
      }

      const rowLabels = [0, 5, 10, 14]
        .map((r) => `<text x="${left - 11}" y="${top + r * cellSize + 15}" text-anchor="end" fill="#8692a4" font-size="10">第${r}行</text>`)
        .join("");
      const colLabels = [0, 5, 9]
        .map((c) => `<text x="${left + c * cellSize + cellSize / 2}" y="${top + rows * cellSize + 17}" text-anchor="middle" fill="#8692a4" font-size="10">第${c}列</text>`)
        .join("");

      svg.innerHTML = `
        <rect x="0" y="0" width="${W}" height="${H}" fill="#fbfdff" />
        <text x="${left}" y="${top - 15}" fill="#39465e" font-size="12" font-weight="700">地图：15 行 × 10 列；每格 0.2m（放大演示）</text>
        ${cells}${rowLabels}${colLabels}
        <rect x="${left + col * cellSize}" y="${top + row * cellSize}" width="${cellSize}" height="${cellSize}" fill="none" stroke="#0f766e" stroke-width="2.3" />
        <circle cx="${robotPx}" cy="${robotPy}" r="6" fill="#1d4ed8" stroke="#fff" stroke-width="2.2" />
        <text x="${robotPx + 9}" y="${robotPy - 9}" fill="#1d4ed8" font-size="10.5" font-weight="700">机器人</text>
        <circle cx="${px}" cy="${py}" r="5.5" fill="#b45309" stroke="#fff" stroke-width="2.2" />
        <line x1="${left + cols * cellSize + 10}" y1="${top}" x2="${left + cols * cellSize + 10}" y2="${top + rows * cellSize}" stroke="#cbd8e6" stroke-width="1.3" />
        <text x="${left + cols * cellSize + 16}" y="${top + 6}" fill="#8692a4" font-size="10">向下</text>
        <line x1="${left}" y1="${top + rows * cellSize + 32}" x2="${left + cols * cellSize}" y2="${top + rows * cellSize + 32}" stroke="#cbd8e6" stroke-width="1.3" />
        <text x="${left + cols * cellSize + 16}" y="${top + rows * cellSize + 36}" fill="#8692a4" font-size="10">向右</text>
      `;

      downOut.textContent = `${fmt(down, 2)} m`;
      rightOut.textContent = `${fmt(right, 2)} m`;
      cellOut.textContent = `第 ${row} 行，第 ${col} 列`;
      caption.textContent =
        `向下 ${fmt(down, 2)}m、向右 ${fmt(right, 2)}m，减去最小角点 (-1, -1) 再除以 0.2m，` +
        `取最近的格子：第 ${row} 行，第 ${col} 列。第 9 课把格子换成 0.02m 时，原点就落在 (50,50)。`;
    };

    downInput.addEventListener("input", render);
    rightInput.addEventListener("input", render);
    render();
  }

  /* ---------- 5. One-answer check with the real sixth beam ---------- */

  function initBeamQuiz() {
    const options = document.querySelectorAll("[data-answer]");
    const feedback = $("s5-feedback");
    const correct = "50-75";

    options.forEach((option) => {
      option.addEventListener("click", () => {
        const value = option.dataset.answer;
        options.forEach((item) => {
          item.classList.remove("is-correct", "is-wrong");
          item.setAttribute("aria-pressed", "false");
        });
        option.classList.add("is-correct");
        option.setAttribute("aria-pressed", "true");
        if (value === correct) {
          feedback.className = "bridge-feedback is-good";
          feedback.textContent =
            "对：方向 0° 时向右 0.5m、向下 0，再分别平移 1m 并除以 0.02m，得到第 50 行、第 75 列。";
        } else {
          option.classList.add("is-wrong");
          document.querySelector('[data-answer="50-75"]').classList.add("is-correct");
          feedback.className = "bridge-feedback is-bad";
          feedback.textContent =
            "再看一遍顺序：① 方向乘距离得到向右/向下；② 减去地图最小角点 (-1) 把米数搬到从 0 开始；③ 除以 0.02m 取整。";
        }
      });
    });
  }

  initPolar();
  initNegativeFrame();
  initShiftVsAbs();
  initMetresToCell();
  initBeamQuiz();
})();
