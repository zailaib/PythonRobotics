/* Eight-and-a-six bridge: flood fill, a queue, a fence, and one gap.
 * The grid is a deliberately tiny teaching map, not the real lidar map.
 * Zero persistence: reload always stops at the initial seed.
 */
(() => {
  "use strict";

  const $ = (id) => document.getElementById(id);

  /* ---------- 1. A small room, a seed, and a four-neighbour fill ---------- */

  function drawAndAnimateFlood() {
    const svg = $("flood-svg");
    const startBtn = $("flood-start");
    const resetBtn = $("flood-reset");
    const gapToggle = $("flood-gap");
    const queueOut = $("flood-queue");
    const doneOut = $("flood-done");
    const statusOut = $("flood-status");
    const caption = $("flood-caption");

    const W = 620;
    const H = 380;
    const rows = 13;
    const cols = 19;
    const cell = 18;
    const left = (W - cols * cell) / 2;
    const top = 70;
    const seed = { r: 6, c: 9 };
    const gap = { r: 3, c: 9 };

    let queue = [];
    let queued = new Set();
    let processed = new Set();
    let timer = null;
    let running = false;

    const idOf = (r, c) => r * cols + c;
    const cellOf = (id) => ({ r: Math.floor(id / cols), c: id % cols });

    function isWall(r, c) {
      if (r < 0 || r >= rows || c < 0 || c >= cols) return true;
      const onRoomWall =
        (r === 3 || r === 9) && c >= 4 && c <= 14 ||
        (c === 4 || c === 14) && r >= 3 && r <= 9;
      if (!onRoomWall) return false;
      return !(gapToggle.checked && r === gap.r && c === gap.c);
    }

    function reset() {
      if (timer) {
        clearInterval(timer);
        timer = null;
      }
      running = false;
      queue = [idOf(seed.r, seed.c)];
      queued = new Set(queue);
      processed = new Set();
      render();
      statusOut.textContent = gapToggle.checked ? "有缺口" : "围栏闭合";
      startBtn.disabled = false;
      startBtn.textContent = "开始处理";
    }

    function neighbours(r, c) {
      return [
        [r - 1, c],
        [r + 1, c],
        [r, c - 1],
        [r, c + 1],
      ].filter(([nr, nc]) => nr >= 0 && nr < rows && nc >= 0 && nc < cols && !isWall(nr, nc));
    }

    function stepOnce() {
      const id = queue.shift();
      if (id === undefined) return false;
      queued.delete(id);
      processed.add(id);
      const { r, c } = cellOf(id);
      for (const [nr, nc] of neighbours(r, c)) {
        const neighbourId = idOf(nr, nc);
        if (processed.has(neighbourId) || queued.has(neighbourId)) continue;
        queued.add(neighbourId);
        queue.push(neighbourId);
      }
      return true;
    }

    function render() {
      let squares = "";
      for (let r = 0; r < rows; r += 1) {
        for (let c = 0; c < cols; c += 1) {
          const id = idOf(r, c);
          const wall = isWall(r, c);
          let fill = "#f8fafc";
          if (wall) fill = "#39465e";
          else if (processed.has(id)) fill = "#99e3da";
          else if (queued.has(id)) fill = "#f8d99a";
          const x = left + c * cell;
          const y = top + r * cell;
          const isSeed = r === seed.r && c === seed.c;
          const isGap = gapToggle.checked && r === gap.r && c === gap.c;
          squares += `
            <rect x="${x}" y="${y}" width="${cell}" height="${cell}" fill="${fill}" stroke="${wall ? "#39465e" : "#dfeaf3"}" stroke-width="${wall ? 0.7 : 0.8}" />
            ${isSeed && !wall ? `<circle cx="${x + cell / 2}" cy="${y + cell / 2}" r="3.2" fill="#6d28d9" stroke="#fff" stroke-width="1.2" />` : ""}
            ${isGap ? `<circle cx="${x + cell / 2}" cy="${y + cell / 2}" r="3.2" fill="#b45309" />` : ""}`;
        }
      }

      svg.innerHTML = `
        <rect x="0" y="0" width="${W}" height="${H}" fill="#fbfdff" />
        <text x="${left}" y="${top - 20}" fill="#39465e" font-size="12" font-weight="700">一间由墙围成的房间；紫点是起点格</text>
        ${squares}
        <text x="${left + 4 * cell}" y="${top + 9.2 * cell + 19}" fill="#66748a" font-size="10.5">房间里面</text>
        <text x="${left + 15.5 * cell}" y="${top + 9.2 * cell + 19}" fill="#66748a" font-size="10.5">外面</text>
        ${gapToggle.checked ? `<text x="${left + gap.c * cell + 24}" y="${top + gap.r * cell - 8}" fill="#b45309" font-size="10.5" font-weight="700">缺口</text>` : ""}
      `;

      queueOut.textContent = String(queue.length);
      doneOut.textContent = String(processed.size);
      if (!running && queue.length > 0 && processed.size === 0) {
        statusOut.textContent = gapToggle.checked ? "有缺口" : "准备";
      } else if (running) {
        statusOut.textContent = "处理中";
      } else if (queue.length === 0 && processed.size > 0) {
        statusOut.textContent = gapToggle.checked ? "漏到外面" : "停在房间内";
      }
      caption.textContent = gapToggle.checked
        ? "缺口开着：待办队列会越过墙上的这个缺口，继续到外面；围栏不再完整。"
        : "围栏闭合：处理从起点格开始，一格一格到达房间边缘，然后停住；外面的空格不会被碰到。";
    }

    function stop() {
      if (timer) {
        clearInterval(timer);
        timer = null;
      }
      running = false;
      startBtn.disabled = queue.length === 0;
      startBtn.textContent = "开始处理";
      render();
    }

    startBtn.addEventListener("click", () => {
      if (running || queue.length === 0) return;
      running = true;
      startBtn.disabled = true;
      startBtn.textContent = "处理中…";
      statusOut.textContent = "处理中";
      render();
      timer = setInterval(() => {
        const moved = stepOnce();
        render();
        if (!moved || queue.length === 0) {
          setTimeout(stop, 90);
        }
      }, 36);
    });

    resetBtn.addEventListener("click", reset);
    gapToggle.addEventListener("change", reset);
    reset();
  }

  drawAndAnimateFlood();

  /* ---------- 3. A 0.0 contour between laser endpoints is the fence ---------- */

  function drawFenceSource() {
    const svg = $("fence-source-svg");
    if (!svg) return;
    const W = 520;
    const H = 292;
    const rows = 7;
    const cols = 9;
    const cell = 28;
    const left = 134;
    const top = 58;
    const center = { r: 3, c: 4 };
    const endpoints = [
      { r: 1, c: 2 },
      { r: 1, c: 6 },
      { r: 5, c: 6 },
      { r: 5, c: 2 },
    ];
    const isRing = (r, c) =>
      (r === 1 || r === 5) && c >= 2 && c <= 6 ||
      (c === 2 || c === 6) && r >= 1 && r <= 5;
    let cells = "";
    for (let r = 0; r < rows; r += 1) {
      for (let c = 0; c < cols; c += 1) {
        const x = left + c * cell;
        const y = top + r * cell;
        const fill = isRing(r, c) ? "#bfe8e2" : "#fffdf4";
        cells += `<rect x="${x}" y="${y}" width="${cell}" height="${cell}" fill="${fill}" stroke="#dde9f2" stroke-width="0.9" />`;
      }
    }
    const centerX = left + (center.c + 0.5) * cell;
    const centerY = top + (center.r + 0.5) * cell;
    const rays = endpoints
      .map((ep) => {
        const x = left + (ep.c + 0.5) * cell;
        const y = top + (ep.r + 0.5) * cell;
        return `<line x1="${centerX}" y1="${centerY}" x2="${x}" y2="${y}" stroke="#c77a24" stroke-width="2" />`;
      })
      .join("");
    const endpointDots = endpoints
      .map((ep) => {
        const x = left + (ep.c + 0.5) * cell;
        const y = top + (ep.r + 0.5) * cell;
        return `<circle cx="${x}" cy="${y}" r="4" fill="#c77a24" stroke="#fff" stroke-width="1.5" />`;
      })
      .join("");

    svg.innerHTML = `
      <rect x="0" y="0" width="${W}" height="${H}" fill="#fbfdff" />
      <text x="${left}" y="27" fill="#39465e" font-size="14" font-weight="700">激光射线与终点（示意）</text>
      ${cells}
      ${rays}
      ${endpointDots}
      <circle cx="${centerX}" cy="${centerY}" r="5" fill="#1d4ed8" stroke="#fff" stroke-width="2" />
      <text x="${left}" y="${H - 14}" fill="#66748a" font-size="12">绿色：0.0 空闲格围栏（不是墙） · 橙线/橙点：激光射线与终点</text>
    `;
  }

  drawFenceSource();
})();
