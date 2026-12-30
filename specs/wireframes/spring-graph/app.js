/* 12.5 Spring-Network Equilibrium, Origin Pinning & Local Sparsity bridge.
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

  function springZigzagSvg(x1, y1, x2, y2, color, width = 2, coils = 7, amp = 4.5) {
    const dx = x2 - x1;
    const dy = y2 - y1;
    const len = Math.hypot(dx, dy) || 1;
    const ux = dx / len;
    const uy = dy / len;
    const nx = -uy;
    const ny = ux;
    const pad = Math.min(12, len * 0.16);
    const bodyLen = Math.max(4, len - 2 * pad);

    let d = `M ${x1.toFixed(1)} ${y1.toFixed(1)} L ${(x1 + ux * pad).toFixed(1)} ${(y1 + uy * pad).toFixed(1)} `;
    const steps = coils * 2;
    for (let i = 1; i < steps; i += 1) {
      const t = i / steps;
      const sign = i % 2 === 1 ? 1 : -1;
      const px = x1 + ux * (pad + bodyLen * t) + nx * amp * sign;
      const py = y1 + uy * (pad + bodyLen * t) + ny * amp * sign;
      d += `L ${px.toFixed(1)} ${py.toFixed(1)} `;
    }
    d += `L ${(x2 - ux * pad).toFixed(1)} ${(y2 - uy * pad).toFixed(1)} L ${x2.toFixed(1)} ${y2.toFixed(1)}`;
    return `<path d="${d}" fill="none" stroke="${color}" stroke-width="${width}" stroke-linejoin="round" />`;
  }

  /* ---------- Step 1: Three Worldview Scenes ---------- */

  function makeLoopArcPoints(cx, cy, r, driftScale) {
    // 7 footprints around an almost-closed loop from -95 deg to +225 deg
    const pts = [];
    const n = 7;
    for (let i = 0; i < n; i += 1) {
      const frac = i / (n - 1);
      const deg = -90 + frac * 318;
      const rad = (deg * Math.PI) / 180;
      const rCur = r + driftScale * Math.pow(frac, 1.35) * 44;
      const shiftX = driftScale * Math.pow(frac, 1.4) * 26;
      const shiftY = driftScale * Math.pow(frac, 1.4) * 18;
      pts.push({
        x: cx + Math.cos(rad) * rCur + shiftX,
        y: cy + Math.sin(rad) * rCur + shiftY,
      });
    }
    return pts;
  }

  function polyPath(pts) {
    return pts
      .map((p, idx) => `${idx === 0 ? "M" : "L"} ${p.x.toFixed(1)} ${p.y.toFixed(1)}`)
      .join(" ");
  }

  function drawWorldviewScenes() {
    const cx = 166;
    const cy = 136;
    const r = 68;
    const truePts = makeLoopArcPoints(cx, cy, r, 0);
    const driftPts = makeLoopArcPoints(cx, cy, r, 1);

    // Scene 1: Online filter forgets past footprints — only last footprint snaps back
    const forgetEl = $("scene-forget-svg");
    if (forgetEl) {
      const snappedPts = driftPts.map((p, idx) =>
        idx === driftPts.length - 1 ? { x: truePts[idx].x + 3, y: truePts[idx].y + 2 } : p
      );
      const blocks = driftPts
        .slice(0, -1)
        .map(
          (p, idx) =>
            `<rect x="${(p.x - 5).toFixed(1)}" y="${(p.y - 5).toFixed(1)}" width="10" height="10" rx="2" fill="${
              idx === 0 ? C.blue : "#94a3b8"
            }" stroke="#fff" stroke-width="1.3" />`
        )
        .join("");
      const lastDr = driftPts[driftPts.length - 1];
      const lastOk = snappedPts[snappedPts.length - 1];

      forgetEl.innerHTML = [
        `<rect x="14" y="14" width="332" height="222" rx="12" fill="#fbfdff" />`,
        `<path d="${polyPath(truePts)}" fill="none" stroke="${C.blue}" stroke-width="1.7" stroke-dasharray="5 4" opacity="0.55" />`,
        `<path d="${polyPath(snappedPts)}" fill="none" stroke="${C.red}" stroke-width="2.4" />`,
        blocks,
        arrowSvg(lastDr.x, lastDr.y, lastOk.x + 5, lastOk.y + 4, C.green, 1.9),
        `<circle cx="${lastOk.x.toFixed(1)}" cy="${lastOk.y.toFixed(1)}" r="6" fill="${C.green}" stroke="#fff" stroke-width="1.8" />`,
        svgText(180, 34, "旧脚印已封存：只拽回当前步，早期弯路照旧歪", {
          cls: "chart-note",
          fill: C.red,
        }),
        svgText(26, 229, "蓝虚线 = 真实圆弧", { cls: "chart-soft", fill: C.blue, anchor: "start" }),
        svgText(334, 229, "灰色旧步改不动", { cls: "chart-soft", fill: "#64748b", anchor: "end" }),
      ].join("");
    }

    // Scene 2: Adjacent chain only — smooth cantilever drift
    const chainEl = $("scene-chain-svg");
    if (chainEl) {
      let springs = "";
      for (let i = 0; i < driftPts.length - 1; i += 1) {
        springs += springZigzagSvg(
          driftPts[i].x,
          driftPts[i].y,
          driftPts[i + 1].x,
          driftPts[i + 1].y,
          C.orange,
          1.8,
          5,
          3.4
        );
      }
      const pins = driftPts
        .map(
          (p, idx) =>
            `<circle cx="${p.x.toFixed(1)}" cy="${p.y.toFixed(1)}" r="${idx === 0 ? 6.2 : 4.8}" fill="${
              idx === 0 ? C.blue : C.orange
            }" stroke="#fff" stroke-width="1.5" />`
        )
        .join("");
      const lastDr = driftPts[driftPts.length - 1];
      const lastTr = truePts[truePts.length - 1];

      chainEl.innerHTML = [
        `<rect x="14" y="14" width="332" height="222" rx="12" fill="#fbfdff" />`,
        `<path d="${polyPath(truePts)}" fill="none" stroke="${C.blue}" stroke-width="1.7" stroke-dasharray="5 4" opacity="0.55" />`,
        springs,
        pins,
        line(lastTr.x, lastTr.y, lastDr.x, lastDr.y, "measure-line", `stroke="${C.red}"`),
        svgText(180, 34, "只挂相邻橡皮筋：局部平滑，末端悬空越飘越远", {
          cls: "chart-note",
          fill: C.orange,
        }),
        svgText(lastDr.x + 8, lastDr.y - 12, "首尾裂口", { cls: "point-label", fill: C.red, size: "9.5" }),
      ].join("");
    }

    // Scene 3: Loop spring added — whole historical chain relaxes onto truth
    const loopEl = $("scene-loop-svg");
    if (loopEl) {
      const relaxedPts = truePts.map((t, idx) => ({
        x: t.x + (driftPts[idx].x - t.x) * 0.06,
        y: t.y + (driftPts[idx].y - t.y) * 0.06,
      }));
      let springs = "";
      for (let i = 0; i < relaxedPts.length - 1; i += 1) {
        springs += springZigzagSvg(
          relaxedPts[i].x,
          relaxedPts[i].y,
          relaxedPts[i + 1].x,
          relaxedPts[i + 1].y,
          C.teal,
          1.9,
          5,
          3.2
        );
      }
      // Loop spring between pin 0 and pin 6
      const p0 = relaxedPts[0];
      const pLast = relaxedPts[relaxedPts.length - 1];
      springs += springZigzagSvg(p0.x, p0.y, pLast.x, pLast.y, C.purple, 2.4, 5, 4.2);

      // Pull-back arrows from drifted ghost to relaxed pins
      let pullArrows = "";
      for (let i = 2; i < relaxedPts.length; i += 2) {
        pullArrows += arrowSvg(
          driftPts[i].x,
          driftPts[i].y,
          relaxedPts[i].x + 4,
          relaxedPts[i].y + 2,
          "rgba(15,118,110,0.48)",
          1.5
        );
      }

      const pins = relaxedPts
        .map(
          (p, idx) =>
            `<circle cx="${p.x.toFixed(1)}" cy="${p.y.toFixed(1)}" r="${idx === 0 ? 6.5 : 5.0}" fill="${
              idx === 0 ? C.blue : C.teal
            }" stroke="#fff" stroke-width="1.6" />`
        )
        .join("");

      loopEl.innerHTML = [
        `<rect x="14" y="14" width="332" height="222" rx="12" fill="#fbfdff" />`,
        `<path d="${polyPath(driftPts)}" fill="none" stroke="#cbd5e1" stroke-width="1.6" stroke-dasharray="4 4" />`,
        `<path d="${polyPath(truePts)}" fill="none" stroke="${C.blue}" stroke-width="1.7" stroke-dasharray="5 4" opacity="0.55" />`,
        pullArrows,
        springs,
        pins,
        svgText(180, 34, "首尾挂上回环橡皮筋：全串旧脚印同步弹回正轨！", {
          cls: "chart-note",
          fill: C.teal,
        }),
        svgText((p0.x + pLast.x) / 2 - 42, (p0.y + pLast.y) / 2 - 16, "回环簧锁死首尾", {
          cls: "point-label",
          fill: C.purple,
          size: "9.5",
        }),
      ].join("");
    }
  }

  /* ---------- Step 2: 4-Pin 1D Spring Equilibrium & Origin Pinning ---------- */

  // Exact physics:
  // 4 pins x0, x1, x2, x3.
  // 3 adjacent odometer springs: target delta = +2.0m each, stiffness k_adj = 1.0
  //   => unclosed initial chain sits at [0.0, 2.0, 4.0, 6.0]m.
  // 1 loop-closure spring between x0 and x3: target span L_loop = +4.8m (1.2m drift), stiffness k_loop.
  // Minimum of E = sum_{i=0..2} k_adj*(x_{i+1}-x_i - 2)^2 + k_loop*(x3 - x0 - 4.8)^2:
  // By symmetry, each adjacent spring carries identical tension T = k_adj * (step - 2),
  // balanced by loop tension k_loop * (4.8 - 3*step) = -T =>
  // step = 2.0 - 1.2 * k_loop / (k_adj + 3 * k_loop) !
  function solveChainPositions(kAdj, kLoop, x0Val) {
    const step = 2.0 - (1.2 * kLoop) / (kAdj + 3 * kLoop);
    const xs = [x0Val, x0Val + step, x0Val + 2 * step, x0Val + 3 * step];
    const eAdj = step - 2.0;
    const eLoop = xs[3] - xs[0] - 4.8;
    const energy = 3 * kAdj * eAdj * eAdj + kLoop * eLoop * eLoop;
    return { xs, step, eAdj, eLoop, energy };
  }

  let curSpringMode = "anchored_stiff";

  function renderSpringDemo() {
    const svgEl = $("spring-svg");
    const readoutEl = $("spring-readout");
    const captionEl = $("spring-caption");
    if (!svgEl || !readoutEl || !captionEl) return;

    const left = 56;
    const right = 576;
    const toX = (m) => left + ((m - -1.2) / 8.2) * (right - left);

    let out = `<rect x="14" y="14" width="592" height="297" rx="14" fill="#ffffff" stroke="#e2ecf5" />`;
    [-1, 0, 1, 2, 3, 4, 5, 6, 7].forEach((tk) => {
      const tx = toX(tk);
      out += line(tx, 52, tx, 268, "grid-line");
      out += svgText(tx, 286, `${tk}m`, { cls: "axis-label" });
    });
    out += line(left, 268, right, 268, "axis-line");

    // Top row (always shown faint): initial unclosed odometer chain [0, 2, 4, 6]
    const initXs = [0, 2, 4, 6];
    const yInit = 86;
    for (let i = 0; i < 3; i += 1) {
      out += line(toX(initXs[i]), yInit, toX(initXs[i + 1]), yInit, "measure-line", `stroke="#cbd5e1"`);
    }
    initXs.forEach((v, idx) => {
      out += `<circle cx="${toX(v).toFixed(1)}" cy="${yInit}" r="5" fill="#94a3b8" stroke="#fff" stroke-width="1.4" />`;
      out += svgText(toX(v), yInit - 11, `初值 P${idx}=${v.toFixed(1)}`, { cls: "chart-soft", fill: "#64748b" });
    });

    if (curSpringMode === "floating") {
      const solA = solveChainPositions(1.0, 10.0, 0.0);
      const solB = solveChainPositions(1.0, 10.0, 1.4);
      const solC = solveChainPositions(1.0, 10.0, -0.9);
      const rows = [
        { sol: solA, y: 146, col: C.purple, lbl: "副本 A（起点在 0.0m）" },
        { sol: solB, y: 198, col: C.amber, lbl: "副本 B（整串右移 +1.4m）" },
        { sol: solC, y: 248, col: C.teal, lbl: "副本 C（整串左移 -0.9m）" },
      ];
      rows.forEach((r) => {
        for (let i = 0; i < 3; i += 1) {
          out += springZigzagSvg(toX(r.sol.xs[i]), r.y, toX(r.sol.xs[i + 1]), r.y, r.col, 1.8, 5, 3.2);
        }
        r.sol.xs.forEach((v) => {
          out += `<circle cx="${toX(v).toFixed(1)}" cy="${r.y}" r="5.6" fill="${r.col}" stroke="#fff" stroke-width="1.6" />`;
        });
        const midPx = (toX(r.sol.xs[0]) + toX(r.sol.xs[3])) / 2;
        out += svgText(midPx, r.y - 11, `${r.lbl} · 总能量 = ${r.sol.energy.toFixed(3)}`, {
          cls: "chart-soft",
          fill: r.col,
        });
      });

      out += svgText(310, 36, "未钉死起点：整串左右随便滑，每根橡皮筋长度不变，无穷多组解能量全相等！", {
        cls: "chart-note",
        fill: C.red,
      });

      readoutEl.innerHTML = `
        <div class="readout-item"><span>起点状态</span><strong>未固定（自由滑动）</strong></div>
        <div class="readout-item"><span>相邻簧硬度 / 回环簧硬度</span><strong>1.0 / 10.0</strong></div>
        <div class="readout-item"><span>三组平移副本的总能量</span><strong>全等于 ${solA.energy.toFixed(3)}（并列最低）</strong></div>
        <div class="readout-item"><span>直接解总刚度方程</span><strong>无唯一解（电脑报错卡壳！）</strong></div>`;

      captionEl.textContent =
        "所有橡皮筋只规定“两颗图钉相隔几米”。不钉死一颗参考图钉，整串链条平移到哪儿都同样平衡，这就是为什么解方程前必须先锁住起点。";
    } else {
      const isStiff = curSpringMode === "anchored_stiff";
      const kLoop = isStiff ? 10.0 : 0.2;
      const sol = solveChainPositions(1.0, kLoop, 0.0);
      const yMain = 192;

      // Vertical pull arrows from initial P1, P2, P3 to relaxed positions
      for (let i = 1; i <= 3; i += 1) {
        out += arrowSvg(toX(initXs[i]), yInit + 8, toX(sol.xs[i]), yMain - 12, "rgba(15,118,110,0.45)", 1.6);
      }

      // Overarching loop spring arc from P0 to P3
      const x0Px = toX(sol.xs[0]);
      const x3Px = toX(sol.xs[3]);
      out += `<path d="M ${x0Px.toFixed(1)} ${yMain + 6} Q ${((x0Px + x3Px) / 2).toFixed(1)} ${
        yMain + 68
      } ${x3Px.toFixed(1)} ${yMain + 6}" fill="none" stroke="${C.purple}" stroke-width="${
        isStiff ? 2.8 : 1.5
      }" stroke-dasharray="${isStiff ? "" : "5 4"}" />`;
      out += svgText(
        (x0Px + x3Px) / 2,
        yMain + 52,
        isStiff ? "硬回环橡皮筋（硬度 10.0 · 实测首尾 4.8m）" : "模糊软回环橡皮筋（硬度 0.2 · 话语权很轻）",
        { cls: "point-label", fill: C.purple, size: "10" }
      );

      for (let i = 0; i < 3; i += 1) {
        out += springZigzagSvg(toX(sol.xs[i]), yMain, toX(sol.xs[i + 1]), yMain, C.teal, 2.1, 6, 3.8);
      }

      // Pin 0 thumbtack marker + pins 1..3
      sol.xs.forEach((v, idx) => {
        const px = toX(v);
        if (idx === 0) {
          out += `<rect x="${(px - 8).toFixed(1)}" y="${yMain - 8}" width="16" height="16" rx="4" fill="${C.blue}" stroke="#fff" stroke-width="2" />`;
          out += svgText(px, yMain - 16, "钉死 P0=0.00", { cls: "point-label", fill: C.blue, size: "9.5" });
        } else {
          out += `<circle cx="${px.toFixed(1)}" cy="${yMain}" r="6.8" fill="${C.green}" stroke="#fff" stroke-width="2" />`;
          const delta = v - initXs[idx];
          out += svgText(px, yMain - 16, `P${idx}=${v.toFixed(2)}(${delta.toFixed(2)})`, {
            cls: "point-label",
            fill: C.green,
            size: "9.5",
          });
        }
      });

      out += svgText(
        310,
        36,
        isStiff
          ? "钉死起点 P0 + 硬回环簧：唯一平衡解！-1.2m 累积误差按 1/3、2/3、3/3 均匀分摊回全链"
          : "钉死起点 P0 + 软回环簧：回环太模糊拉不动硬相邻链，末端只微调 -0.45m",
        { cls: "chart-note", fill: C.teal }
      );

      readoutEl.innerHTML = `
        <div class="readout-item"><span>起点锚定状态</span><strong>P0 = 0.00 m（已钉死！）</strong></div>
        <div class="readout-item"><span>相邻簧硬度 / 回环簧硬度</span><strong>1.0 / ${kLoop.toFixed(1)}</strong></div>
        <div class="readout-item"><span>早期 P1 / 中段 P2 修正量</span><strong>${(sol.xs[1] - 2).toFixed(2)} m / ${(sol.xs[2] - 4).toFixed(2)} m</strong></div>
        <div class="readout-item"><span>终点 P3 位置（总能量）</span><strong>${sol.xs[3].toFixed(2)} m（能量 ${sol.energy.toFixed(3)}）</strong></div>`;

      captionEl.textContent = isStiff
        ? "注意看早期脚印 P1 和 P2：明明回环橡皮筋只拴在 P0 和 P3 上，但松手平衡后，P1 自动往回缩了 0.39m、P2 缩了 0.77m、P3 缩了 1.16m——整条历史被平顺修直！"
        : "把回环橡皮筋换成硬度只有 0.2 的软筋后，它抢不过硬度 1.0 的相邻里程计链，只把 P3 拉回 0.45m。谁硬听谁的，全自动完成！";
    }

    svgEl.innerHTML = out;

    document.querySelectorAll("[data-spring]").forEach((btn) => {
      btn.classList.toggle("is-active", btn.dataset.spring === curSpringMode);
    });
  }

  /* ---------- Step 3: 7-Pin Graph to 7x7 Stiffness Table Sparsity ---------- */

  let curSparseMode = "loop";

  function renderSparseDemo() {
    const svgEl = $("sparse-svg");
    const readoutEl = $("sparse-readout");
    const captionEl = $("sparse-caption");
    if (!svgEl || !readoutEl || !captionEl) return;

    const n = 7;
    let activeEdges = [];
    if (curSparseMode === "single") {
      activeEdges = [[1, 2, "local"]];
    } else if (curSparseMode === "chain") {
      activeEdges = [
        [0, 1, "local"],
        [1, 2, "local"],
        [2, 3, "local"],
        [3, 4, "local"],
        [4, 5, "local"],
        [5, 6, "local"],
      ];
    } else {
      activeEdges = [
        [0, 1, "local"],
        [1, 2, "local"],
        [2, 3, "local"],
        [3, 4, "local"],
        [4, 5, "local"],
        [5, 6, "local"],
        [0, 6, "loop"],
      ];
    }

    const allEdges = [
      [0, 1, "local"],
      [1, 2, "local"],
      [2, 3, "local"],
      [3, 4, "local"],
      [4, 5, "local"],
      [5, 6, "local"],
      [0, 6, "loop"],
    ];

    // Ring node coordinates on left half (cx=148, cy=172, r=86)
    const gCx = 148;
    const gCy = 172;
    const gR = 84;
    const nodePts = [];
    for (let i = 0; i < n; i += 1) {
      const ang = ((-95 + i * (325 / (n - 1))) * Math.PI) / 180;
      nodePts.push({
        x: gCx + Math.cos(ang) * gR,
        y: gCy + Math.sin(ang) * gR,
      });
    }

    // Track 7x7 grid cell state
    const grid = Array.from({ length: n }, () => Array(n).fill("zero"));
    activeEdges.forEach(([u, v, kind]) => {
      if (kind === "loop") {
        grid[u][u] = "loop";
        grid[v][v] = "loop";
        grid[u][v] = "loop";
        grid[v][u] = "loop";
      } else {
        if (grid[u][u] === "zero") grid[u][u] = "local_diag";
        if (grid[v][v] === "zero") grid[v][v] = "local_diag";
        grid[u][v] = "local_off";
        grid[v][u] = "local_off";
      }
    });

    let nonZero = 0;
    for (let r = 0; r < n; r += 1) {
      for (let c = 0; c < n; c += 1) {
        if (grid[r][c] !== "zero") nonZero += 1;
      }
    }
    const zeroCount = n * n - nonZero;

    let out = `<rect x="14" y="14" width="592" height="287" rx="14" fill="#ffffff" stroke="#e2ecf5" />`;
    out += line(292, 46, 292, 284, "grid-line");

    // Left: 7-node ring
    allEdges.forEach(([u, v, kind]) => {
      const isOn = activeEdges.some(([au, av]) => au === u && av === v);
      const pU = nodePts[u];
      const pV = nodePts[v];
      if (!isOn) {
        out += line(pU.x, pU.y, pV.x, pV.y, "measure-line", `stroke="#dce5f0"`);
      } else if (kind === "loop") {
        out += springZigzagSvg(pU.x, pU.y, pV.x, pV.y, C.purple, 2.5, 5, 4.0);
      } else {
        out += springZigzagSvg(pU.x, pU.y, pV.x, pV.y, C.teal, 2.2, 5, 3.4);
      }
    });

    nodePts.forEach((p, idx) => {
      const touched = grid[idx][idx] !== "zero";
      const fill = grid[idx][idx] === "loop" ? C.purple : touched ? C.teal : "#94a3b8";
      out += `<circle cx="${p.x.toFixed(1)}" cy="${p.y.toFixed(1)}" r="12.5" fill="${fill}" stroke="#fff" stroke-width="2" />`;
      out += svgText(p.x, p.y + 3.5, `${idx}`, {
        cls: "point-label",
        fill: "#ffffff",
        size: "10.5",
      });
    });
    out += svgText(148, 284, "左：脚印连接图（圆圈数字 = 脚印编号）", { cls: "chart-soft", fill: C.inkSoft });

    // Right: 7x7 stiffness table
    const mLeft = 352;
    const mTop = 66;
    const cell = 28;

    for (let i = 0; i < n; i += 1) {
      out += svgText(mLeft + (i + 0.5) * cell, mTop - 8, `${i}`, { cls: "axis-label" });
      out += svgText(mLeft - 10, mTop + (i + 0.5) * cell + 3.5, `${i}`, { cls: "axis-label" });
    }

    for (let r = 0; r < n; r += 1) {
      for (let c = 0; c < n; c += 1) {
        const st = grid[r][c];
        const x = mLeft + c * cell;
        const y = mTop + r * cell;
        let fill = "#ffffff";
        let stroke = "#e2e8f0";
        let txtCol = "#cbd5e1";
        let txt = "0";
        if (st === "local_diag") {
          fill = "rgba(15, 118, 110, 0.22)";
          stroke = C.teal;
          txtCol = C.teal;
          txt = "自";
        } else if (st === "local_off") {
          fill = "rgba(15, 118, 110, 0.12)";
          stroke = C.teal;
          txtCol = C.teal;
          txt = "邻";
        } else if (st === "loop") {
          fill = "rgba(109, 40, 217, 0.22)";
          stroke = C.purple;
          txtCol = C.purple;
          txt = r === c ? "自" : "环";
        }
        out += `<rect x="${x}" y="${y}" width="${cell}" height="${cell}" fill="${fill}" stroke="${stroke}" stroke-width="1.1" />`;
        out += svgText(x + cell / 2, y + cell / 2 + 3.5, txt, {
          cls: "point-label",
          fill: txtCol,
          size: "9.5",
        });
      }
    }
    out += svgText(mLeft + (n * cell) / 2, 284, "右：7×7 总刚度表（白格严格等于 0）", {
      cls: "chart-soft",
      fill: C.inkSoft,
    });

    const titleMap = {
      single: "只挂 (1↔2) 一根橡皮筋 → 严格只点亮 4 个格子，其余 45 格全是纯白 0！",
      chain: "挂上 6 根相邻链 → 只亮对角线细窄三格带，相隔两步以上的格子全为 0！",
      loop: "再挂首尾回环簧 (0↔6) → 右上角 (0,6) 与左下角 (6,0) 钉上紫色铆钉，内部依然大片空白！",
    };
    out += svgText(310, 35, titleMap[curSparseMode], { cls: "chart-note", fill: C.teal });

    svgEl.innerHTML = out;

    readoutEl.innerHTML = `
      <div class="readout-item"><span>当前挂上的橡皮筋数</span><strong>${activeEdges.length} 根</strong></div>
      <div class="readout-item"><span>点亮的非零格子数</span><strong>${nonZero} / 49 格</strong></div>
      <div class="readout-item"><span>严格为 0 的空白格</span><strong>${zeroCount} / 49 格（占 ${Math.round((zeroCount / 49) * 100)}%）</strong></div>
      <div class="readout-item"><span>若扩展到 1,000 个局部脚印</span><strong>约 99.6% 格子全为 0！</strong></div>`;

    captionEl.textContent =
      curSparseMode === "single"
        ? "看清这四个格子：(1,1) 和 (2,2) 记录两个端点自己被拉住，(1,2) 和 (2,1) 记录两人互相拽。其他所有脚印跟这根橡皮筋毫无瓜葛！"
        : curSparseMode === "chain"
          ? "整条相邻脚印链只沿着左上到右下的对角线排成一条窄窄的绿带，绝不会像滤波边缘化那样把所有格子的非对角线全部抹黑。"
          : "首尾重逢只额外点亮右上角 (0,6) 和左下角 (6,0) 两格！保留了稀疏空白，又把头尾死死扣在了一起。";

    document.querySelectorAll("[data-sparse]").forEach((btn) => {
      btn.classList.toggle("is-active", btn.dataset.sparse === curSparseMode);
    });
  }

  /* ---------- Step 4: Two Practical Boundary Cards ---------- */

  function drawBoundaryCards() {
    const iterEl = $("cost-iter-svg");
    if (iterEl) {
      // Bowl curve y = 174 - 0.0085 * (x - 220)^2 from x = 55 to 265
      let bowl = "";
      const fY = (x) => 172 - 0.0072 * (x - 216) * (x - 216);
      for (let i = 0; i <= 60; i += 1) {
        const x = 58 + (i / 60) * 198;
        const y = Math.max(36, Math.min(182, 316 - fY(x))); // convex bowl opening upward!
        bowl += `${i === 0 ? "M" : "L"} ${x.toFixed(1)} ${y.toFixed(1)} `;
      }
      const cY = (x) => 42 + 0.0072 * (x - 216) * (x - 216);
      bowl = "";
      for (let i = 0; i <= 60; i += 1) {
        const x = 56 + (i / 60) * 204;
        const y = 172 - (172 - (44 + 0.0052 * (x - 216) * (x - 216)));
        bowl += `${i === 0 ? "M" : "L"} ${x.toFixed(1)} ${y.toFixed(1)} `;
      }
      // Wait: convex valley has minimum at x = 216, y = 166; high on left x = 66 => y = 44 + ...
      const valY = (x) => 166 - 0.0052 * (x - 216) * (x - 216); // that's concave! Let's write valley = 166 at x=216, rising to 49 at x=66:
      const valleyY = (x) => 166 - 0.0052 * (x - 216) * (x - 216);
      void valleyY;
      const bowlY = (x) => 166 - 0 + -0.0052 * -1 * (x - 216) * (x - 216); // WAIT: at x=216, y=166 (low on screen); at x=66, dx=-150, dx^2=22500, we want y SMALLER (higher on screen)!
      // In SVG, smaller y = higher! So y(x) = 166 - 0.0052*(x-216)^2 IS higher on screen at x=66 (166 - 117 = 49) and lowest on screen at x=216 (y=166)!
      let valleyPath = "";
      for (let i = 0; i <= 60; i += 1) {
        const x = 58 + (i / 60) * 202;
        const y = 166 - 0.005 * (x - 214) * (x - 214);
        valleyPath += `${i === 0 ? "M" : "L"} ${x.toFixed(1)} ${y.toFixed(1)} `;
      }
      const x0 = 72;
      const y0 = 166 - 0.005 * (x0 - 214) * (x0 - 214);
      const x1 = 178;
      const y1 = 166 - 0.005 * (x1 - 214) * (x1 - 214);
      const x2 = 214;
      const y2 = 166;
      void bowlY;

      iterEl.innerHTML = [
        `<rect x="10" y="10" width="280" height="200" rx="10" fill="#fbfdff" />`,
        `<path d="${valleyPath}" fill="none" stroke="#94a3b8" stroke-width="2" />`,
        arrowSvg(x0, y0, x1 - 5, y1 - 3, C.amber, 2.2),
        arrowSvg(x1, y1, x2 - 5, y2 - 1, C.green, 2.2),
        `<circle cx="${x0}" cy="${y0.toFixed(1)}" r="5.5" fill="${C.red}" stroke="#fff" stroke-width="1.6" />`,
        `<circle cx="${x1}" cy="${y1.toFixed(1)}" r="5.5" fill="${C.amber}" stroke="#fff" stroke-width="1.6" />`,
        `<circle cx="${x2}" cy="${y2}" r="6.2" fill="${C.green}" stroke="#fff" stroke-width="1.8" />`,
        svgText(x0 + 18, y0 - 10, "初值", { cls: "point-label", fill: C.red, size: "9.5" }),
        svgText(x1 - 14, y1 - 12, "第 1 轮切线步", { cls: "point-label", fill: C.amber, size: "9.5" }),
        svgText(x2, y2 + 17, "重瞄收敛谷底!", { cls: "point-label", fill: C.green, size: "9.5" }),
        svgText(150, 199, "角度是弯的：每走一步重算切线，3~6 轮探底", {
          cls: "chart-soft",
          fill: C.inkSoft,
        }),
      ].join("");
    }

    const outEl = $("cost-outlier-svg");
    if (outEl) {
      outEl.innerHTML = [
        `<rect x="10" y="10" width="280" height="200" rx="10" fill="#fbfdff" />`,
        // True rectangular corridor (blue dashed)
        `<rect x="52" y="42" width="196" height="122" rx="10" fill="none" stroke="${C.blue}" stroke-width="1.6" stroke-dasharray="5 4" opacity="0.55" />`,
        // Warped hourglass loop pulled inward by a false loop spring across top-left & bottom-right
        `<path d="M 56 48 Q 132 96 238 48 Q 178 104 238 158 Q 142 112 56 158 Q 112 104 56 48" fill="none" stroke="${C.orange}" stroke-width="2.3" />`,
        springZigzagSvg(98, 76, 198, 130, C.red, 2.4, 6, 4.2),
        svgText(150, 32, "蓝虚线 = 真实方走廊 · 橙线 = 被勒歪的地图", {
          cls: "chart-soft",
          fill: C.inkSoft,
        }),
        svgText(152, 95, "1 根假回环橡皮筋!", { cls: "point-label", fill: C.red, size: "9.5" }),
        svgText(150, 199, "平方能量放大异常拉力，前端必须防错认", {
          cls: "chart-soft",
          fill: C.inkSoft,
        }),
      ].join("");
    }
  }

  /* ---------- Events ---------- */

  document.addEventListener("click", (ev) => {
    const spBtn = ev.target.closest("[data-spring]");
    if (spBtn) {
      curSpringMode = spBtn.dataset.spring;
      renderSpringDemo();
      return;
    }

    const matBtn = ev.target.closest("[data-sparse]");
    if (matBtn) {
      curSparseMode = matBtn.dataset.sparse;
      renderSparseDemo();
      return;
    }

    const quizBtn = ev.target.closest("[data-quiz]");
    if (quizBtn) {
      const choice = quizBtn.dataset.quiz;
      const fb = $("spring-quiz-feedback");
      document.querySelectorAll("[data-quiz]").forEach((btn) => {
        btn.classList.remove("is-correct", "is-wrong");
      });
      if (choice === "right") {
        quizBtn.classList.add("is-correct");
        fb.hidden = false;
        fb.className = "bridge-feedback is-good";
        fb.innerHTML =
          "<strong>完全正确！</strong>相对橡皮筋只能锁住内部形状，锁不住整张网在桌面上的绝对落点；往 <code>0</code> 号脚印钉下一颗图钉，方程立刻就有唯一解了。";
      } else {
        quizBtn.classList.add("is-wrong");
        fb.hidden = false;
        fb.className = "bridge-feedback is-bad";
        fb.innerHTML =
          "<strong>再想一步：</strong>哪怕绑上一万根相对距离橡皮筋，把所有图钉同时往东挪 3 米，每根橡皮筋一毫米都没多拉！点右边“① 未钉起点”看看三串能量一模一样的副本。";
      }
    }
  });

  drawWorldviewScenes();
  renderSpringDemo();
  renderSparseDemo();
  drawBoundaryCards();
})();
