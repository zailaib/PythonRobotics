/* 10.5 Conditional Independence & Factorization bridge.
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
    grid: "#e8eff7",
    axis: "#cbd6e4",
    teal: "#0f766e",
    tealSoft: "rgba(15, 118, 110, 0.13)",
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

  /* ---------- Precomputed teaching samples for Step 2 ---------- */
  const SAMPLES = (() => {
    const rand = mulberry32(202612);
    const list = [];
    for (let i = 0; i < 64; i += 1) {
      const [px, py] = normalPair(rand);
      const [ax, ay] = normalPair(rand);
      const [bx, by] = normalPair(rand);
      // Shared observer drift (sd = 0.85m in x, 0.45m in y) vs local sensor jitter (sd = 0.30m)
      const dxPose = px * 0.85;
      const dyPose = py * 0.45;
      const noiseAx = ax * 0.30;
      const noiseAy = ay * 0.30;
      const noiseBx = bx * 0.30;
      const noiseBy = by * 0.30;
      list.push({
        dxPose,
        dyPose,
        noiseAx,
        noiseAy,
        noiseBx,
        noiseBy,
      });
    }
    return list;
  })();

  /* ---------- Step 1: Three small-multiple scenes ---------- */

  function drawFixedFootScene() {
    const el = $("scene-fixed-svg");
    if (!el) return;
    const rand = mulberry32(11);
    let dots = "";
    for (let i = 0; i < 26; i += 1) {
      const [ux, uy] = normalPair(rand);
      const [vx, vy] = normalPair(rand);
      dots += `<circle cx="${92 + ux * 9}" cy="${74 + uy * 9}" r="2.2" fill="${C.green}" opacity="0.38" />`;
      dots += `<circle cx="${268 + vx * 9}" cy="${74 + vy * 9}" r="2.2" fill="${C.amber}" opacity="0.38" />`;
    }

    el.innerHTML = [
      `<rect x="18" y="16" width="324" height="218" rx="12" fill="#fbfdff" />`,
      line(180, 186, 92, 74, "measure-line", `stroke="${C.green}"`),
      line(180, 186, 268, 74, "measure-line", `stroke="${C.amber}"`),
      dots,
      `<circle cx="92" cy="74" r="19" fill="rgba(4,120,87,0.09)" stroke="${C.green}" stroke-width="1.6" />`,
      `<circle cx="268" cy="74" r="19" fill="rgba(180,83,9,0.09)" stroke="${C.amber}" stroke-width="1.6" />`,
      `<circle cx="92" cy="74" r="5" fill="${C.green}" stroke="#fff" stroke-width="1.8" />`,
      `<circle cx="268" cy="74" r="5" fill="${C.amber}" stroke="#fff" stroke-width="1.8" />`,
      `<rect x="166" y="174" width="28" height="24" rx="7" fill="${C.blue}" stroke="#fff" stroke-width="2" />`,
      svgText(180, 190, "O", { cls: "point-label", fill: "#fff" }),
      svgText(92, 43, "树 A（手抖 ±0.3m）", { cls: "point-label", fill: C.green }),
      svgText(268, 43, "邮筒 B（手抖 ±0.3m）", { cls: "point-label", fill: C.amber }),
      svgText(180, 122, "无连线：改 A 不影响 B", { cls: "chart-note", fill: C.teal }),
      svgText(180, 217, "观测点 O 已知（误差 = 0）", { cls: "chart-note", fill: C.blue }),
    ].join("");
  }

  function drawDriftedFootScene() {
    const el = $("scene-drift-svg");
    if (!el) return;
    // True observer at x=152, drifted belief at x=206 (+54px east!)
    el.innerHTML = [
      `<rect x="18" y="16" width="324" height="218" rx="12" fill="#fbfdff" />`,
      // True ghost
      line(152, 184, 74, 76, "measure-line", `stroke="#cbd5e1"`),
      line(152, 184, 232, 76, "measure-line", `stroke="#cbd5e1"`),
      `<circle cx="74" cy="76" r="4.5" fill="#94a3b8" />`,
      `<circle cx="232" cy="76" r="4.5" fill="#94a3b8" />`,
      `<circle cx="152" cy="184" r="6" fill="none" stroke="#94a3b8" stroke-width="1.6" stroke-dasharray="3 3" />`,
      svgText(134, 204, "真实位置", { cls: "chart-soft", anchor: "end" }),

      // Drifted observer & co-drifted landmarks (+54px shift)
      `<path d="M 158 184 L 198 184" stroke="${C.red}" stroke-width="2.2" />`,
      `<polygon points="203,184 195,179 195,189" fill="${C.red}" />`,
      svgText(180, 173, "位置偏了 +1m", { cls: "chart-note", fill: C.red, size: "9.5" }),

      line(206, 184, 128, 76, "measure-line", `stroke="${C.green}"`),
      line(206, 184, 286, 76, "measure-line", `stroke="${C.amber}"`),

      // Shift arrows on A and B
      `<path d="M 80 76 L 120 76" stroke="${C.purple}" stroke-width="2" />`,
      `<polygon points="125,76 117,72 117,80" fill="${C.purple}" />`,
      `<path d="M 238 76 L 278 76" stroke="${C.purple}" stroke-width="2" />`,
      `<polygon points="283,76 275,72 275,80" fill="${C.purple}" />`,

      // Coupling arch between A and B
      `<path d="M 128 64 Q 207 26 286 64" fill="none" stroke="${C.purple}" stroke-width="2" stroke-dasharray="5 4" />`,
      svgText(207, 36, "共同偏 +1m → A 与 B 被绑成一串！", { cls: "chart-note", fill: C.purple }),

      `<circle cx="128" cy="76" r="5.5" fill="${C.green}" stroke="#fff" stroke-width="1.8" />`,
      `<circle cx="286" cy="76" r="5.5" fill="${C.amber}" stroke="#fff" stroke-width="1.8" />`,
      `<circle cx="206" cy="184" r="7" fill="${C.blue}" stroke="#fff" stroke-width="2" />`,
      svgText(128, 96, "画出的 A", { cls: "point-label", fill: C.green }),
      svgText(286, 96, "画出的 B", { cls: "point-label", fill: C.amber }),
      svgText(224, 204, "以为站在这", { cls: "chart-note", fill: C.blue, anchor: "start" }),
    ].join("");
  }

  function drawCurseScene() {
    const el = $("scene-curse-svg");
    if (!el) return;
    const bars = [
      { label: "猜 1 个量", sub: "1 个未知数", pct: 33.33, frac: "1 / 3", col: C.teal },
      { label: "猜 2 个量", sub: "车的位置（2 个数）", pct: 11.11, frac: "1 / 9", col: C.blue },
      { label: "猜 4 个量", sub: "车 + 1 个路标", pct: 1.23, frac: "1 / 81", col: C.amber },
      { label: "猜 8 个量", sub: "车 + 3 个路标", pct: 0.015, frac: "1 / 6561", col: C.red },
    ];
    let out = `<rect x="18" y="16" width="324" height="218" rx="12" fill="#fbfdff" />`;
    out += svgText(180, 38, "只猜 1 个数时，猜进靠谱范围的机会 = 1/3", {
      cls: "chart-note",
      fill: C.inkSoft,
    });

    bars.forEach((b, idx) => {
      const y = 62 + idx * 41;
      const trackX = 112;
      const trackW = 148;
      const fillW = Math.max(2.5, (b.pct / 33.33) * trackW);
      out += svgText(104, y + 11, b.label, {
        cls: "point-label",
        anchor: "end",
        fill: C.ink,
        size: "10.5",
      });
      out += svgText(104, y + 24, b.sub, {
        cls: "chart-soft",
        anchor: "end",
      });
      out += `<rect x="${trackX}" y="${y + 4}" width="${trackW}" height="16" rx="8" fill="#edf2f8" />`;
      out += `<rect x="${trackX}" y="${y + 4}" width="${fillW.toFixed(1)}" height="16" rx="8" fill="${b.col}" />`;
      out += svgText(trackX + trackW + 8, y + 16, b.frac, {
        cls: "point-label",
        anchor: "start",
        fill: b.col,
        size: "10",
      });
    });

    el.innerHTML = out;
  }

  /* ---------- Step 2: Interactive Conditioning Switch ---------- */

  let condMode = "unknown";

  function renderConditioning() {
    const svgEl = $("cond-svg");
    const readoutEl = $("cond-readout");
    const captionEl = $("cond-caption");
    if (!svgEl || !readoutEl || !captionEl) return;

    const isGiven = condMode === "given";

    // Left panel: spatial view (x: 16..300, y: 18..318)
    // Right panel: joint error plot (ΔA_x vs ΔB_x) (x: 356..596, y: 38..278)
    let out = "";
    out += `<rect x="14" y="14" width="292" height="312" rx="14" fill="#ffffff" stroke="#e2ecf5" />`;
    out += `<rect x="318" y="14" width="288" height="312" rx="14" fill="#ffffff" stroke="#e2ecf5" />`;

    out += svgText(160, 36, isGiven ? "空间视图：按住立足点 x = x₀" : "空间视图：立足点 x 左右漂移未知", {
      cls: "chart-note",
      fill: isGiven ? C.teal : C.purple,
    });
    out += svgText(462, 36, "联合误差图：横轴 ΔA_x · 纵轴 ΔB_x", {
      cls: "chart-note",
      fill: C.ink,
    });

    // Left spatial coordinates: observer center (160, 248), A center (92, 108), B center (228, 108), scale = 24 px/m
    const sSpatial = 24;
    const ox = 160;
    const oy = 248;
    const ax0 = 92;
    const ay0 = 108;
    const bx0 = 228;
    const by0 = 108;

    if (!isGiven) {
      // Coupling spring arch
      out += `<path d="M ${ax0} ${ay0 - 24} Q 160 44 ${bx0} ${by0 - 24}" fill="none" stroke="${C.purple}" stroke-width="2.2" stroke-dasharray="6 4" />`;
      out += svgText(160, 62, "共同继承 x 的漂移（强耦合）", {
        cls: "chart-note",
        fill: C.purple,
        size: "10",
      });
    } else {
      out += svgText(160, 62, "耦合纽带已切断！各剩独立测量误差", {
        cls: "chart-note",
        fill: C.teal,
        size: "10",
      });
    }

    out += line(ox, oy, ax0, ay0, "measure-line", `stroke="${C.green}"`);
    out += line(ox, oy, bx0, by0, "measure-line", `stroke="${C.amber}"`);

    SAMPLES.forEach((s) => {
      const dPx = isGiven ? 0 : s.dxPose;
      const dPy = isGiven ? 0 : s.dyPose;
      const dAx = dPx + s.noiseAx;
      const dAy = dPy + s.noiseAy;
      const dBx = dPx + s.noiseBx;
      const dBy = dPy + s.noiseBy;

      if (!isGiven) {
        out += `<circle cx="${(ox + dPx * sSpatial).toFixed(1)}" cy="${(oy - dPy * sSpatial).toFixed(1)}" r="2.1" fill="${C.blue}" opacity="0.28" />`;
      }
      out += `<circle cx="${(ax0 + dAx * sSpatial).toFixed(1)}" cy="${(ay0 - dAy * sSpatial).toFixed(1)}" r="2.2" fill="${C.green}" opacity="0.38" />`;
      out += `<circle cx="${(bx0 + dBx * sSpatial).toFixed(1)}" cy="${(by0 - dBy * sSpatial).toFixed(1)}" r="2.2" fill="${C.amber}" opacity="0.38" />`;
    });

    if (isGiven) {
      out += `<circle cx="${ax0}" cy="${ay0}" r="14" fill="none" stroke="${C.green}" stroke-width="1.6" />`;
      out += `<circle cx="${bx0}" cy="${by0}" r="14" fill="none" stroke="${C.amber}" stroke-width="1.6" />`;
      out += `<rect x="${ox - 11}" y="${oy - 11}" width="22" height="22" rx="6" fill="${C.blue}" stroke="#fff" stroke-width="2" />`;
      out += svgText(ox, oy + 4, "x₀", { cls: "point-label", fill: "#fff", size: "9.5" });
      out += svgText(ox, oy + 28, "立足点已固定（方差 = 0）", { cls: "chart-note", fill: C.blue });
    } else {
      out += `<ellipse cx="${ox}" cy="${oy}" rx="34" ry="18" fill="rgba(29,78,216,0.09)" stroke="${C.blue}" stroke-width="1.6" stroke-dasharray="4 3" />`;
      out += `<circle cx="${ox}" cy="${oy}" r="5.5" fill="${C.blue}" stroke="#fff" stroke-width="1.8" />`;
      out += svgText(ox, oy + 32, "立足点未知（左右散开）", { cls: "chart-note", fill: C.blue });
    }

    out += svgText(ax0, ay0 + 34, "目标 A", { cls: "point-label", fill: C.green });
    out += svgText(bx0, by0 + 34, "目标 B", { cls: "point-label", fill: C.amber });

    // Right panel: joint error plot centered at (468, 174), range [-2.4m, +2.4m] -> width 200px (scale 41.6 px/m)
    const jCx = 468;
    const jCy = 174;
    const jR = 96;
    const jScale = jR / 2.2;

    out += `<rect x="${jCx - jR}" y="${jCy - jR}" width="${jR * 2}" height="${jR * 2}" fill="#fbfdff" stroke="#dde7f2" />`;
    out += line(jCx - jR, jCy, jCx + jR, jCy, "axis-line");
    out += line(jCx, jCy - jR, jCx, jCy + jR, "axis-line");
    out += svgText(jCx, jCy + jR + 18, "目标 A 横向误差 ΔA_x (m)", { cls: "axis-label" });
    out += `<text x="${jCx - jR - 14}" y="${jCy}" class="axis-label" text-anchor="middle" transform="rotate(-90 ${jCx - jR - 14} ${jCy})">目标 B 横向误差 ΔB_x (m)</text>`;

    if (!isGiven) {
      out += `<ellipse cx="${jCx}" cy="${jCy}" rx="${(2.15 * jScale).toFixed(1)}" ry="${(0.62 * jScale).toFixed(1)}" transform="rotate(-45 ${jCx} ${jCy})" fill="rgba(109,40,217,0.11)" stroke="${C.purple}" stroke-width="2" />`;
    } else {
      out += `<circle cx="${jCx}" cy="${jCy}" r="${(0.58 * jScale).toFixed(1)}" fill="rgba(15,118,110,0.12)" stroke="${C.teal}" stroke-width="2" />`;
    }

    SAMPLES.forEach((s) => {
      const dPx = isGiven ? 0 : s.dxPose;
      const dAx = dPx + s.noiseAx;
      const dBx = dPx + s.noiseBx;
      const px = Math.max(jCx - jR + 4, Math.min(jCx + jR - 4, jCx + dAx * jScale));
      const py = Math.max(jCy - jR + 4, Math.min(jCy + jR - 4, jCy - dBx * jScale));
      out += `<circle cx="${px.toFixed(1)}" cy="${py.toFixed(1)}" r="2.5" fill="${isGiven ? C.teal : C.purple}" opacity="0.52" />`;
    });

    out += svgText(
      jCx,
      jCy + jR + 34,
      isGiven ? "相关系数 ρ = 0.00（正圆，互不牵连）" : "相关系数 ρ ≈ +0.84（斜椭圆，A 偏则 B 必偏）",
      { cls: "chart-note", fill: isGiven ? C.teal : C.purple }
    );

    svgEl.innerHTML = out;

    readoutEl.innerHTML = isGiven
      ? `
        <div class="readout-item"><span>当前前提</span><strong>立足点固定在 x = x₀</strong></div>
        <div class="readout-item"><span>A 与 B 互协方差</span><strong>0（严格条件独立）</strong></div>
        <div class="readout-item"><span>重看 A 修正 1 米时</span><strong>只改 A，B 完全不用动</strong></div>
        <div class="readout-item"><span>所需账本形状</span><strong>两张独立的 2×2 小卡</strong></div>`
      : `
        <div class="readout-item"><span>当前前提</span><strong>立足点 x 带有 ±0.85m 漂移</strong></div>
        <div class="readout-item is-negative"><span>A 与 B 相关系数</span><strong>ρ ≈ +0.84（强正相关）</strong></div>
        <div class="readout-item"><span>重看 A 修正 1 米时</span><strong>必须顺带把 B 一起拉回</strong></div>
        <div class="readout-item"><span>所需账本形状</span><strong>绑在一起的联合大表</strong></div>`;

    captionEl.textContent = isGiven
      ? "按住立足点后，原本把 A 和 B 绑成 45° 斜椭圆的共同漂移彻底消失，右边只剩各自独立的测量手抖圆团。"
      : "未按住立足点时，观测者往哪偏，A 和 B 就一起往哪偏；右边斜椭圆说明两者的误差紧紧绑在一起。";

    document.querySelectorAll("[data-cond]").forEach((btn) => {
      btn.classList.toggle("is-active", btn.dataset.cond === condMode);
    });
  }

  /* ---------- Step 3: Dense vs Factored Ledger Scale Comparison ---------- */

  const SCALES = [
    { n: 5, particles: 100, note: "小房间只有 5 颗目标时，两种记法都很轻松。" },
    { n: 100, particles: 100, note: "100 颗目标时，全耦合大表单次更新已要算 4 万多项；拆账后每个分身仍只改被看见的那 1 张 2×2 小卡（全场共改 400 个数）。" },
    { n: 2000, particles: 100, note: "2,000 颗目标时，全耦合大表飙升到 1,600 多万项，每看一眼路牌都要重刷千万格；拆账后依然只改 100 张 2×2 小卡（400 个数），快出四万倍！" },
  ];

  let scaleIdx = 1;

  function renderLedgerComparison() {
    const svgEl = $("ledger-svg");
    const readoutEl = $("ledger-readout");
    const captionEl = $("ledger-caption");
    if (!svgEl || !readoutEl || !captionEl) return;

    const item = SCALES[scaleIdx] || SCALES[1];
    const denseDim = 3 + 2 * item.n;
    const denseEntries = denseDim * denseDim;
    const factoredCardsPerParticle = item.n;
    const factoredTouch = item.particles * 4; // 100 particles * (2x2)

    let out = "";
    out += `<rect x="14" y="14" width="286" height="312" rx="14" fill="#ffffff" stroke="#e2ecf5" />`;
    out += `<rect x="312" y="14" width="294" height="312" rx="14" fill="#ffffff" stroke="#e2ecf5" />`;

    out += svgText(157, 37, "做法一：一张全耦合大表", { cls: "chart-note", fill: C.purple });
    out += svgText(157, 54, "车与全部目标两两挂钩", { cls: "chart-soft" });

    // Draw 11x11 miniature dense grid on left
    const gN = 11;
    const cell = 16;
    const gLeft = 157 - (gN * cell) / 2;
    const gTop = 70;
    for (let r = 0; r < gN; r += 1) {
      for (let c = 0; c < gN; c += 1) {
        const isPose = r < 2 && c < 2;
        const isDiag = r >= 2 && c >= 2 && Math.floor((r - 2) / 2) === Math.floor((c - 2) / 2);
        const fill = isPose
          ? "rgba(29,78,216,0.72)"
          : isDiag
          ? "rgba(4,120,87,0.78)"
          : "rgba(109,40,217,0.40)";
        out += `<rect x="${gLeft + c * cell}" y="${gTop + r * cell}" width="${cell - 1}" height="${cell - 1}" fill="${fill}" />`;
      }
    }
    out += `<rect x="${gLeft - 2}" y="${gTop - 2}" width="${gN * cell + 3}" height="${gN * cell + 3}" fill="none" stroke="${C.red}" stroke-width="1.8" stroke-dasharray="4 3" />`;
    out += svgText(157, gTop + gN * cell + 22, "只看 1 颗目标 → 整张表全要重算！", {
      cls: "chart-note",
      fill: C.red,
    });
    out += svgText(157, gTop + gN * cell + 41, `当前需改 ${denseEntries.toLocaleString()} 个数`, {
      cls: "point-label",
      fill: C.purple,
    });

    // Right side: M particles, each holding N independent 2x2 cards
    out += svgText(459, 37, "做法二：分身猜路线 + 独立 2×2 小卡", { cls: "chart-note", fill: C.teal });
    out += svgText(459, 54, `${item.particles} 个分身，每人路线视为给定`, { cls: "chart-soft" });

    const rows = [
      { name: "分身 #1（假定路线 A）", y: 74 },
      { name: "分身 #2（假定路线 B）", y: 146 },
      { name: `… 分身 #${item.particles}（假定路线 M）`, y: 218 },
    ];
    rows.forEach((row) => {
      out += `<rect x="330" y="${row.y}" width="258" height="56" rx="10" fill="#f8fbfd" stroke="#dce7f3" />`;
      out += svgText(340, row.y + 16, row.name, {
        cls: "chart-soft",
        anchor: "start",
        fill: C.inkSoft,
      });
      for (let k = 0; k < 5; k += 1) {
        const cx = 342 + k * 44;
        const cy = row.y + 24;
        const active = k === 1;
        out += `<rect x="${cx}" y="${cy}" width="34" height="24" rx="5" fill="${
          active ? "rgba(4,120,87,0.16)" : "#ffffff"
        }" stroke="${active ? C.green : "#cbd6e4"}" stroke-width="${active ? "1.8" : "1"}" />`;
        // 2x2 mini dots
        const dotCol = active ? C.green : "#94a3b8";
        out += `<rect x="${cx + 9}" y="${cy + 5}" width="6" height="6" fill="${dotCol}" />`;
        out += `<rect x="${cx + 18}" y="${cy + 5}" width="6" height="6" fill="${dotCol}" />`;
        out += `<rect x="${cx + 9}" y="${cy + 13}" width="6" height="6" fill="${dotCol}" />`;
        out += `<rect x="${cx + 18}" y="${cy + 13}" width="6" height="6" fill="${dotCol}" />`;
      }
      out += svgText(568, row.y + 40, "…", { cls: "point-label", fill: C.muted });
    });

    out += svgText(459, 294, "只看 2 号目标 → 每人只改绿色那 1 张小卡！", {
      cls: "chart-note",
      fill: C.green,
    });
    out += svgText(459, 313, `固定只改 ${factoredTouch} 个数（其余 ${factoredCardsPerParticle - 1} 张不动）`, {
      cls: "point-label",
      fill: C.teal,
    });

    svgEl.innerHTML = out;

    readoutEl.innerHTML = `
      <div class="readout-item"><span>当前目标总数 N</span><strong>${item.n.toLocaleString()} 颗</strong></div>
      <div class="readout-item is-negative"><span>全耦合大表单次更新</span><strong>${denseEntries.toLocaleString()} 个数（随 N² 暴涨）</strong></div>
      <div class="readout-item"><span>拆账后单分身卡片结构</span><strong>${item.n.toLocaleString()} 张互不相连的 2×2 小卡</strong></div>
      <div class="readout-item"><span>拆账后看 1 颗目标共更新</span><strong>${factoredTouch} 个数（与总目标数 N 无关！）</strong></div>`;

    captionEl.textContent = item.note;

    document.querySelectorAll("[data-scale]").forEach((btn) => {
      btn.classList.toggle("is-active", Number(btn.dataset.scale) === scaleIdx);
    });
  }

  /* ---------- Step 4: Boundary & Failure Counterexamples ---------- */

  function drawBoundaryScenes() {
    const coupledEl = $("cost-coupled-svg");
    const deprivedEl = $("cost-deprived-svg");

    if (coupledEl) {
      coupledEl.innerHTML = [
        `<rect x="10" y="10" width="280" height="200" rx="10" fill="#fbfdff" />`,
        // Moving cart holding both A and B
        `<rect x="74" y="48" width="152" height="44" rx="10" fill="rgba(180,35,24,0.08)" stroke="${C.red}" stroke-width="1.6" stroke-dasharray="5 3" />`,
        svgText(150, 40, "未知移动推车（新的共同原因！）", { cls: "chart-note", fill: C.red, size: "9.5" }),
        `<circle cx="106" cy="70" r="6" fill="${C.green}" stroke="#fff" stroke-width="1.6" />`,
        `<circle cx="194" cy="70" r="6" fill="${C.amber}" stroke="#fff" stroke-width="1.6" />`,
        `<path d="M 114 70 L 186 70" stroke="${C.red}" stroke-width="2" />`,
        svgText(150, 84, "刚性连杆：一动全动", { cls: "chart-soft", fill: C.red }),
        line(150, 174, 106, 70, "measure-line", `stroke="${C.green}"`),
        line(150, 174, 194, 70, "measure-line", `stroke="${C.amber}"`),
        `<rect x="138" y="162" width="24" height="22" rx="6" fill="${C.blue}" />`,
        svgText(150, 177, "x₀", { cls: "point-label", fill: "#fff", size: "9" }),
        svgText(150, 198, "就算固定 x₀，A 与 B 依然拆不开", { cls: "chart-note", fill: C.inkSoft, size: "9.5" }),
      ].join("");
    }

    if (deprivedEl) {
      deprivedEl.innerHTML = [
        `<rect x="10" y="10" width="280" height="200" rx="10" fill="#fbfdff" />`,
        // True pose & true landmark on the left
        line(78, 168, 78, 64, "measure-line", `stroke="${C.blue}"`),
        `<circle cx="78" cy="168" r="6.5" fill="${C.blue}" stroke="#fff" stroke-width="1.8" />`,
        `<circle cx="78" cy="64" r="6" fill="${C.green}" stroke="#fff" stroke-width="1.8" />`,
        svgText(78, 190, "真路线", { cls: "point-label", fill: C.blue, size: "9.5" }),
        svgText(78, 45, "真目标", { cls: "point-label", fill: C.green, size: "9.5" }),

        // Tight drifted particle cluster on the right
        `<ellipse cx="212" cy="168" rx="22" ry="12" fill="rgba(180,35,24,0.10)" stroke="${C.red}" stroke-width="1.5" />`,
        `<circle cx="204" cy="166" r="3" fill="${C.red}" />`,
        `<circle cx="213" cy="171" r="3" fill="${C.red}" />`,
        `<circle cx="219" cy="165" r="3" fill="${C.red}" />`,
        `<circle cx="209" cy="163" r="3" fill="${C.red}" />`,
        line(212, 168, 212, 64, "measure-line", `stroke="${C.red}"`),
        `<circle cx="204" cy="62" r="3" fill="${C.amber}" />`,
        `<circle cx="214" cy="67" r="3" fill="${C.amber}" />`,
        `<circle cx="220" cy="61" r="3" fill="${C.amber}" />`,
        svgText(212, 190, "分身撒太窄全偏右", { cls: "chart-note", fill: C.red, size: "9.5" }),
        svgText(212, 45, "小卡片整本偏右", { cls: "chart-note", fill: C.amber, size: "9.5" }),
        `<path d="M 94 168 L 182 168" stroke="${C.red}" stroke-width="1.6" stroke-dasharray="4 3" />`,
        svgText(138, 158, "无人覆盖真值！", { cls: "chart-soft", fill: C.red }),
      ].join("");
    }
  }

  /* ---------- Events ---------- */

  document.addEventListener("click", (ev) => {
    const condBtn = ev.target.closest("[data-cond]");
    if (condBtn) {
      condMode = condBtn.dataset.cond;
      renderConditioning();
      return;
    }

    const scaleBtn = ev.target.closest("[data-scale]");
    if (scaleBtn) {
      scaleIdx = Number(scaleBtn.dataset.scale) || 0;
      renderLedgerComparison();
      return;
    }

    const quizBtn = ev.target.closest("[data-quiz]");
    if (quizBtn) {
      const choice = quizBtn.dataset.quiz;
      const fb = $("cond-quiz-feedback");
      document.querySelectorAll("[data-quiz]").forEach((btn) => {
        btn.classList.remove("is-correct", "is-wrong");
      });
      if (choice === "exact") {
        quizBtn.classList.add("is-correct");
        fb.hidden = false;
        fb.className = "bridge-feedback is-good";
        fb.innerHTML =
          "<strong>对！</strong>在给定立足点 <code>x</code> 的条件下，跨目标协方差严格等于 0——不是省算力的近似，而是因为原本唯一的共同误差源已经被固定住了。";
      } else {
        quizBtn.classList.add("is-wrong");
        fb.hidden = false;
        fb.className = "bridge-feedback is-bad";
        fb.innerHTML =
          "<strong>再想一步：</strong>如果直接对未知立足点硬删连线才是近似；但一旦在单个分身内部先假定“立足点就在 x₀”，剩下的两次测量手抖本来就互不相干，拆开是精确成立的。";
      }
    }
  });

  drawFixedFootScene();
  drawDriftedFootScene();
  drawCurseScene();
  renderConditioning();
  renderLedgerComparison();
  drawBoundaryScenes();
})();
