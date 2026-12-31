/* 18.5 Reverse Gear Cusps, Fourfold Mirror Symmetry & Tight-Space Maneuvers bridge.
 * Deterministic teaching illustrations only; no browser storage writes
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
    amber: "#d97706",
    orange: "#ea580c",
    purple: "#7c3aed",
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

  function arrowSvg(x1, y1, x2, y2, color, width = 2.1, dash = "") {
    const ang = Math.atan2(y2 - y1, x2 - x1);
    const h = 7.5;
    const p1x = x2 - h * Math.cos(ang - Math.PI / 7);
    const p1y = y2 - h * Math.sin(ang - Math.PI / 7);
    const p2x = x2 - h * Math.cos(ang + Math.PI / 7);
    const p2y = y2 - h * Math.sin(ang + Math.PI / 7);
    const dashAttr = dash ? `stroke-dasharray="${dash}"` : "";
    return (
      `<line x1="${x1.toFixed(1)}" y1="${y1.toFixed(1)}" x2="${x2.toFixed(1)}" y2="${y2.toFixed(1)}" stroke="${color}" stroke-width="${width}" ${dashAttr} />` +
      `<polygon points="${x2.toFixed(1)},${y2.toFixed(1)} ${p1x.toFixed(1)},${p1y.toFixed(1)} ${p2x.toFixed(1)},${p2y.toFixed(1)}" fill="${color}" />`
    );
  }

  function diamondSvg(x, y, size = 5.4, fill = C.orange) {
    return `<g transform="translate(${x.toFixed(1)} ${y.toFixed(1)}) rotate(45)"><rect x="${-size}" y="${-size}" width="${size * 2}" height="${size * 2}" fill="${fill}" stroke="#ffffff" stroke-width="1.8" /></g>`;
  }

  function carPoseSvg(x, y, yawDeg, color, w = 22, h = 12) {
    const rad = (yawDeg * Math.PI) / 180;
    const ax = x + Math.cos(rad) * 21;
    const ay = y - Math.sin(rad) * 21;
    return (
      `<g transform="translate(${x.toFixed(1)} ${y.toFixed(1)}) rotate(${(-yawDeg).toFixed(1)})">` +
      `<rect x="${(-w * 0.45).toFixed(1)}" y="${(-h / 2).toFixed(1)}" width="${w}" height="${h}" rx="3" fill="#ffffff" stroke="${color}" stroke-width="1.8" />` +
      `<rect x="${(w * 0.08).toFixed(1)}" y="${(-h * 0.32).toFixed(1)}" width="${(w * 0.3).toFixed(1)}" height="${(h * 0.64).toFixed(1)}" rx="1.5" fill="${color}" fill-opacity="0.25" />` +
      `</g>` +
      arrowSvg(x, y, ax, ay, color, 2.0)
    );
  }

  function arcPathWorldDeg(cx, cy, r, a0Deg, a1Deg, ccw = true, steps = 32) {
    const a0 = (a0Deg * Math.PI) / 180;
    let a1 = (a1Deg * Math.PI) / 180;
    if (ccw) {
      while (a1 < a0) a1 += Math.PI * 2;
    } else {
      while (a1 > a0) a1 -= Math.PI * 2;
    }
    const pts = [];
    for (let i = 0; i <= steps; i += 1) {
      const a = a0 + ((a1 - a0) * i) / steps;
      pts.push({
        x: cx + r * Math.cos(a),
        y: cy - r * Math.sin(a),
      });
    }
    return pts
      .map((p, idx) => `${idx === 0 ? "M" : "L"} ${p.x.toFixed(1)} ${p.y.toFixed(1)}`)
      .join(" ");
  }

  /* ---------- Step 1: Kink vs Cusp, <=180° Short Arc & Absolute Odometer ---------- */

  function renderStep1Scenes() {
    // Scene 1: Polyline Kink (heading jumps) vs Gear-Shift Cusp (v=0, heading identical!)
    const cuspEl = $("scene-cusp-svg");
    if (cuspEl) {
      cuspEl.innerHTML = [
        `<rect x="14" y="14" width="332" height="222" rx="12" fill="#fbfdff" />`,
        // Left sub-box: broken polyline kink
        `<rect x="24" y="48" width="148" height="150" rx="9" fill="#fff8f7" stroke="#f3c6c0" />`,
        svgText(98, 66, "✗ 折线尖角（不可开）", {
          cls: "point-label",
          fill: C.red,
          size: "9.8",
        }),
        `<path d="M 46 164 L 92 104 L 152 154" fill="none" stroke="${C.red}" stroke-width="2.6" stroke-dasharray="5 3" />`,
        `<circle cx="92" cy="104" r="4.5" fill="${C.red}" />`,
        svgText(98, 184, "车头需零秒突变 85°！", {
          cls: "chart-soft",
          fill: C.red,
        }),

        // Right sub-box: Reeds-Shepp gear-shift cusp
        `<rect x="186" y="48" width="150" height="150" rx="9" fill="#f2fbf8" stroke="#bce3d8" />`,
        svgText(261, 66, "✓ 换挡尖点 ◆（丝滑可开）", {
          cls: "point-label",
          fill: C.teal,
          size: "9.8",
        }),
        // Reverse arc arriving at cusp (216, 136) with heading 0 deg (pointing right!), then forward arc leaving (216, 136) with heading 0 deg!
        // Specifically: R- from (284, 158) backing left-up to (212, 136) tangent horizontal, then L+ forward right-up to (316, 94)!
        `<path d="M 294 168 Q 254 136 214 136" fill="none" stroke="${C.purple}" stroke-width="2.8" stroke-dasharray="6 4" />`,
        `<path d="M 214 136 Q 266 136 314 92" fill="none" stroke="${C.teal}" stroke-width="3.2" />`,
        arrowSvg(214, 136, 248, 136, C.orange, 2.0),
        diamondSvg(214, 136, 5.2, C.orange),
        svgText(261, 184, "停稳换挡，车头朝向 100% 连续！", {
          cls: "chart-soft",
          fill: C.teal,
        }),

        svgText(180, 34, "关键区别：尖点处先刹停 (车速=0)，前后车头切线严丝合缝", {
          cls: "chart-note",
          fill: C.teal,
        }),
        svgText(180, 224, "紫虚线倒车到位 → 原地换前进挡反打舵 → 青实线平顺发车", {
          cls: "chart-soft",
          fill: C.inkSoft,
        }),
      ].join("");
    }

    // Scene 2: +270 deg forward long arc vs -90 deg reverse short arc on the same circle!
    const shortEl = $("scene-shortarc-svg");
    if (shortEl) {
      const cx = 180;
      const cy = 128;
      const r = 56;
      // Start at bottom (270 deg, facing right 0 deg on L circle).
      // Target at right (180 deg? Wait: bottom is 270 deg; +270 deg CCW goes 270 -> 360 -> 90 -> 180 deg on left! While -90 deg CW goes 270 -> 180 deg directly!)
      const longFwd = arcPathWorldDeg(cx, cy, r, 270, 540, true, 36);
      const shortRev = arcPathWorldDeg(cx, cy, r, 270, 180, false, 16);
      shortEl.innerHTML = [
        `<rect x="14" y="14" width="332" height="222" rx="12" fill="#fbfdff" />`,
        `<path d="${longFwd}" fill="none" stroke="#94a3b8" stroke-width="2.4" stroke-dasharray="5 4" />`,
        `<path d="${shortRev}" fill="none" stroke="${C.purple}" stroke-width="3.8" stroke-dasharray="7 4" />`,
        carPoseSvg(cx, cy + r, 0, C.ink, 21, 11),
        carPoseSvg(cx - r, cy, -90, C.green, 21, 11),
        svgText(cx + 62, cy - 36, "旧做法：正转 +270°", {
          cls: "chart-soft",
          anchor: "start",
          fill: C.muted,
        }),
        svgText(cx + 62, cy - 22, "(硬兜大半圈！)", {
          cls: "chart-soft",
          anchor: "start",
          fill: C.muted,
        }),
        svgText(cx - 56, cy + 44, "挂倒挡直退 -90° ★", {
          cls: "point-label",
          anchor: "end",
          fill: C.purple,
          size: "9.8",
        }),
        svgText(180, 34, "解锁倒挡后：超过 180° 的圆弧统统改成反向短弧！", {
          cls: "chart-note",
          fill: C.purple,
        }),
        svgText(180, 224, "角度规整收窄到 [-180°, +180°]，路程立省三分之二", {
          cls: "chart-soft",
          fill: C.inkSoft,
        }),
      ].join("");
    }

    // Scene 3: Total wheel roll = |+4| + |-3| = 7m (NOT +4 - 3 = 1m!)
    const odoEl = $("scene-odometer-svg");
    if (odoEl) {
      odoEl.innerHTML = [
        `<rect x="14" y="14" width="332" height="222" rx="12" fill="#fbfdff" />`,
        // Forward +4m bar
        `<rect x="44" y="64" width="184" height="22" rx="6" fill="rgba(15,118,110,0.14)" stroke="${C.teal}" />`,
        svgText(136, 79, "第 1 段：前进 +4.0 米", {
          cls: "point-label",
          fill: C.teal,
          size: "9.8",
        }),
        // Reverse -3m bar
        `<rect x="90" y="98" width="138" height="22" rx="6" fill="rgba(124,58,237,0.14)" stroke="${C.purple}" stroke-dasharray="5 3" />`,
        svgText(159, 113, "第 2 段：倒车 -3.0 米", {
          cls: "point-label",
          fill: C.purple,
          size: "9.8",
        }),
        // Wrong sum box
        `<rect x="34" y="134" width="292" height="32" rx="8" fill="#fff1f0" stroke="#f3c6c0" />`,
        svgText(180, 154, "✗ 错误：(+4.0) + (-3.0) = 1.0 米（倒车不退里程表！）", {
          cls: "point-label",
          fill: C.red,
          size: "9.5",
        }),
        // Correct L1 sum box
        `<rect x="34" y="174" width="292" height="34" rx="8" fill="#eaf8f1" stroke="#83c9a7" />`,
        svgText(180, 195, "✓ 正确：|+4.0| + |-3.0| = 7.0 米（真实滚过总路程 ★）", {
          cls: "point-label",
          fill: C.green,
          size: "9.8",
        }),
        svgText(180, 34, "正负号只标挡位方向，比长短一律取每段绝对值之和", {
          cls: "chart-note",
          fill: C.teal,
        }),
        svgText(180, 226, "谁让轮胎在地上滚过的总米数最少，谁就是最短冠军", {
          cls: "chart-soft",
          fill: C.inkSoft,
        }),
      ].join("");
    }
  }

  /* ---------- Step 2: Two Physical Magic Mirrors (1 Formula -> 4 Curves) ---------- */

  let curMirror = "orig";

  function renderMirrorDemo() {
    const svgEl = $("mirror-svg");
    const readoutEl = $("mirror-readout");
    const captionEl = $("mirror-caption");
    if (!svgEl || !readoutEl || !captionEl) return;

    let out = `<rect x="14" y="14" width="592" height="282" rx="14" fill="#ffffff" stroke="#e2ecf5" />`;
    const px = 34;
    const py = 50;
    const pw = 552;
    const ph = 226;
    out += `<rect x="${px}" y="${py}" width="${pw}" height="${ph}" rx="11" fill="#fbfdff" stroke="#dde7f2" />`;

    // Coordinate origin at (260, 178), target at (348, 122, +125 deg)
    const ox = 250;
    const oy = 180;
    const gx = 338;
    const gy = 118;

    out += line(px + 24, oy, px + pw - 24, oy, "grid-line");
    out += line(ox, py + 18, ox, py + ph - 18, "grid-line");

    const curves = {
      orig: {
        title: "① 原样直算：左进(+2.2m) | 右退(-1.4m) | 左进(+1.0m) = 4.6m",
        segs: [
          { d: "M 250 180 Q 332 178 368 112", rev: false, col: C.teal },
          { d: "M 368 112 Q 352 150 362 188", rev: true, col: C.purple },
          { d: "M 362 188 Q 358 148 338 118", rev: false, col: C.teal },
        ],
        cusps: [
          { x: 368, y: 112 },
          { x: 362, y: 188 },
        ],
        query: "直接代入目标 (前, 左, 朝向)",
        flipOp: "原样保留输出（不改号、不换左右）",
        word: "左进 | 右退 | 左进",
        total: "4.6 米（与 ④ 并列最短 ★）",
        cap: "基础算式原本只会算“先左进、再右退、最后左进”这一种套路。",
      },
      flip_time: {
        title: "② 倒放录像魔镜：左退(-2.6m) | 右进(+1.4m) | 左退(-3.6m) = 7.6m",
        segs: [
          { d: "M 250 180 Q 168 178 134 108", rev: true, col: C.purple },
          { d: "M 134 108 Q 146 148 130 186", rev: false, col: C.blue },
          { d: "M 130 186 Q 238 92 338 118", rev: true, col: C.purple },
        ],
        cusps: [
          { x: 134, y: 108 },
          { x: 130, y: 186 },
        ],
        query: "镜像查询 (-前, 左, -朝向)",
        flipOp: "把算出的三段长度全部加负号（正↔退互换）",
        word: "左退 | 右进 | 左退",
        total: "7.6 米（精准命中同一终点！）",
        cap: "就像把行车记录仪倒着放：原本往前开的动作全变成倒车，分毫不差停进同一个终点！",
      },
      flip_lr: {
        title: "③ 左右照镜魔镜：右进(+2.9m) | 左退(-2.5m) | 右进(+2.2m) = 7.6m",
        segs: [
          { d: "M 250 180 Q 344 184 374 246", rev: false, col: C.blue },
          { d: "M 374 246 Q 388 196 444 166", rev: true, col: C.purple },
          { d: "M 444 166 Q 382 158 338 118", rev: false, col: C.blue },
        ],
        cusps: [
          { x: 374, y: 246 },
          { x: 444, y: 166 },
        ],
        query: "镜像查询 (前, -左, -朝向)",
        flipOp: "把方向盘字母全部“左 ↔ 右”互换",
        word: "右进 | 左退 | 右进",
        total: "7.6 米（精准命中同一终点！）",
        cap: "沿起点车头方向放一面镜子左右对折，不用重写一行三角函数，右起手方案自动到手！",
      },
      flip_both: {
        title: "④ 双镜同开：右退(-0.7m) | 左进(+2.5m) | 右退(-1.4m) = 4.6m ★",
        segs: [
          { d: "M 250 180 Q 222 182 204 192", rev: true, col: C.purple },
          { d: "M 204 192 Q 272 162 292 78", rev: false, col: C.teal },
          { d: "M 292 78 Q 306 102 338 118", rev: true, col: C.purple },
        ],
        cusps: [
          { x: 204, y: 192 },
          { x: 292, y: 78 },
        ],
        query: "双重镜像查询 (-前, -左, 朝向)",
        flipOp: "段长全翻正负号 + 方向盘左↔右互换",
        word: "右退 | 左进 | 右退",
        total: "4.6 米（与 ① 并列最短 ★）",
        cap: "两面魔镜同时打开，既有倒车起手又有右打舵镜像——1 套公式稳稳变出 4 条候选曲线！",
      },
    };

    // Draw faint ghosts of the other 3 curves
    Object.keys(curves).forEach((k) => {
      if (k === curMirror) return;
      curves[k].segs.forEach((sg) => {
        out += `<path d="${sg.d}" fill="none" stroke="#cbd5e1" stroke-width="1.6" stroke-dasharray="4 4" />`;
      });
    });

    const cur = curves[curMirror];
    cur.segs.forEach((sg) => {
      out += `<path d="${sg.d}" fill="none" stroke="${sg.col}" stroke-width="3.6" ${
        sg.rev ? 'stroke-dasharray="7 4"' : ""
      } />`;
    });
    cur.cusps.forEach((cp) => {
      out += diamondSvg(cp.x, cp.y, 5.2, C.orange);
    });

    out += carPoseSvg(ox, oy, 0, C.ink, 22, 12);
    out += carPoseSvg(gx, gy, 125, C.green, 22, 12);
    out += svgText(ox - 12, oy + 26, "同一起点 (0, 0, 0°)", {
      cls: "point-label",
      anchor: "end",
      fill: C.ink,
      size: "9.5",
    });
    out += svgText(gx + 34, gy - 14, "同一终点", {
      cls: "point-label",
      anchor: "start",
      fill: C.green,
      size: "9.5",
    });
    out += svgText(310, 34, cur.title, {
      cls: "chart-note",
      fill: C.teal,
    });

    svgEl.innerHTML = out;
    readoutEl.innerHTML = `
      <div class="readout-item"><span>第 1 步：怎样喂坐标</span><strong>${cur.query}</strong></div>
      <div class="readout-item"><span>第 2 步：怎样翻结果</span><strong>${cur.flipOp}</strong></div>
      <div class="readout-item"><span>生成的正倒走法</span><strong>${cur.word}</strong></div>
      <div class="readout-item"><span>轮胎总滚动路程</span><strong>${cur.total}</strong></div>`;
    captionEl.textContent = cur.cap;

    document.querySelectorAll("[data-mirror]").forEach((btn) => {
      btn.classList.toggle("is-active", btn.dataset.mirror === curMirror);
    });
  }

  /* ---------- Step 3: Three Tight-Space Maneuvers (K-Turn, Symmetric S-Shift, 90° Sector) ---------- */

  let curSkill = "k_turn";

  function renderSkillDemo() {
    const svgEl = $("skill-svg");
    const readoutEl = $("skill-readout");
    const captionEl = $("skill-caption");
    if (!svgEl || !readoutEl || !captionEl) return;

    let out = `<rect x="14" y="14" width="592" height="287" rx="14" fill="#ffffff" stroke="#e2ecf5" />`;
    const px = 34;
    const py = 50;
    const pw = 552;
    const ph = 231;
    out += `<rect x="${px}" y="${py}" width="${pw}" height="${ph}" rx="11" fill="#fbfdff" stroke="#dde7f2" />`;

    if (curSkill === "k_turn") {
      // K-turn at center (246, 166), R = 74 px
      // Start (246, 166, 0 deg):
      // 1) L+ (+60 deg) around (246, 92): from 270 deg CCW to 330 deg -> cusp1 at (246 + 64.1, 92 + 37) = (310.1, 129)
      // 2) R- (-60 deg) around (374.2, 166): from 150 deg? Wait:
      // In world coords with R = 74:
      // Origin (246, 166):
      // C1_L = (246, 166 - 74) = (246, 92). Arc 270 -> 330 deg: ends at (246 + 74*cos(-30), 92 - 74*sin(-30)) = (310.1, 129.0)! Heading = +60 deg!
      // C2_R = (246 + 74*sqrt(3), 166) = (374.2, 166). Check dist to cusp1: dx = -64.1, dy_world = +(166 - 129) = +37 => angle 150 deg, r = 74!
      // R- (-60 deg) on C2_R goes from 150 deg CCW in screen? Wait: heading at cusp1 is +60 deg; backing up on right circle moves from 150 deg to 210 deg: (374.2 - 64.1, 166 + 37) = (310.1, 203.0)! Heading becomes +120 deg!
      // C3_L = (246, 166 + 74) = (246, 240). From (310.1, 203.0) (angle 30 deg) CCW to 90 deg -> (246, 166), heading = +180 deg!
      const R = 74;
      const seg1 = arcPathWorldDeg(246, 92, R, 270, 330, true, 20);
      const seg2 = arcPathWorldDeg(374.2, 166, R, 150, 210, true, 20);
      const seg3 = arcPathWorldDeg(246, 240, R, 30, 90, true, 20);

      out += `<circle cx="246" cy="92" r="${R}" fill="none" stroke="rgba(15,118,110,0.22)" stroke-dasharray="4 3" />`;
      out += `<circle cx="374.2" cy="166" r="${R}" fill="none" stroke="rgba(124,58,237,0.22)" stroke-dasharray="4 3" />`;
      out += `<circle cx="246" cy="240" r="${R}" fill="none" stroke="rgba(15,118,110,0.22)" stroke-dasharray="4 3" />`;

      out += `<path d="${seg1}" fill="none" stroke="${C.teal}" stroke-width="3.8" />`;
      out += `<path d="${seg2}" fill="none" stroke="${C.purple}" stroke-width="3.8" stroke-dasharray="7 4" />`;
      out += `<path d="${seg3}" fill="none" stroke="${C.teal}" stroke-width="3.8" />`;

      out += diamondSvg(310.1, 129.0, 5.5, C.orange);
      out += diamondSvg(310.1, 203.0, 5.5, C.orange);
      out += carPoseSvg(246, 166, 0, C.ink, 22, 12);
      out += carPoseSvg(246, 166, 180, C.green, 22, 12);

      out += svgText(214, 150, "起点 0° (朝右)", {
        cls: "point-label",
        anchor: "end",
        fill: C.ink,
        size: "9.5",
      });
      out += svgText(214, 188, "终点 180° (原地朝左 ★)", {
        cls: "point-label",
        anchor: "end",
        fill: C.green,
        size: "9.5",
      });
      out += svgText(324, 122, "尖点① 朝向 +60°", {
        cls: "point-label",
        anchor: "start",
        fill: C.orange,
        size: "9.5",
      });
      out += svgText(324, 214, "尖点② 朝向 +120°", {
        cls: "point-label",
        anchor: "start",
        fill: C.orange,
        size: "9.5",
      });
      out += svgText(470, 162, "第 2 把右打满倒车：", {
        cls: "point-label",
        anchor: "middle",
        fill: C.purple,
        size: "9.8",
      });
      out += svgText(470, 180, "车尾右下退 → 车头继续左转 +60°！", {
        cls: "chart-soft",
        anchor: "middle",
        fill: C.purple,
      });
      out += svgText(
        310,
        34,
        "三把满舵原地掉头（左进 60° | 右退 60° | 左进 60°）：三次同向叠角，车位分毫不移！",
        { cls: "chart-note", fill: C.teal }
      );

      readoutEl.innerHTML = `
        <div class="readout-item"><span>第 1 把（左满舵前进）</span><strong>车头 0° → +60°（探向右上尖点）</strong></div>
        <div class="readout-item"><span>第 2 把（右满舵倒车）</span><strong>车头 +60° → +120°（负负得正同向叠角！）</strong></div>
        <div class="readout-item"><span>第 3 把（左满舵前进）</span><strong>车头 +120° → +180°（精准停回原地）</strong></div>
        <div class="readout-item"><span>对比无倒挡绕大圈</span><strong>省去一半以上路程，窄胡同救命绝招</strong></div>`;
      captionEl.textContent =
        "学车背过的口诀“左进、右退、左进”，在数学上就是正负速度乘左右曲率让三次偏航角同向相加！";
    } else if (curSkill === "s_shift") {
      // Parallel parking S-shift: start at (250, 214, 0 deg), goal at (250, 108, 0 deg)
      // 1) Forward right tilt to (346, 228)
      // 2) Reverse left arc from (346, 228) to inflection (250, 161)
      // 3) Reverse right arc (EXACT equal length!) from (250, 161) to cusp2 (154, 94)
      // 4) Forward left straighten from (154, 94) to (250, 108)!
      out += `<rect x="196" y="84" width="112" height="48" rx="6" fill="rgba(4,120,87,0.06)" stroke="#83c9a7" stroke-dasharray="4 3" />`;
      out += svgText(322, 96, "侧方目标车位（纯横向平移）", {
        cls: "chart-soft",
        anchor: "start",
        fill: C.green,
      });

      out += `<path d="M 250 214 Q 302 214 346 232" fill="none" stroke="${C.blue}" stroke-width="3.5" />`;
      out += `<path d="M 346 232 Q 294 208 250 161" fill="none" stroke="${C.purple}" stroke-width="3.8" stroke-dasharray="7 4" />`;
      out += `<path d="M 250 161 Q 206 114 154 90" fill="none" stroke="${C.purple}" stroke-width="3.8" stroke-dasharray="7 4" />`;
      out += `<path d="M 154 90 Q 202 108 250 108" fill="none" stroke="${C.teal}" stroke-width="3.5" />`;

      out += `<circle cx="250" cy="161" r="4.5" fill="#ffffff" stroke="${C.purple}" stroke-width="2.2" />`;
      out += diamondSvg(346, 232, 5.2, C.orange);
      out += diamondSvg(154, 90, 5.2, C.orange);

      out += carPoseSvg(250, 214, 0, C.ink, 22, 12);
      out += carPoseSvg(250, 108, 0, C.green, 22, 12);

      out += svgText(362, 236, "尖点①：前探腾出切入角", {
        cls: "point-label",
        anchor: "start",
        fill: C.orange,
        size: "9.5",
      });
      out += svgText(330, 165, "中间两段倒车圆弧严格等长（对称 S 弯 ★）", {
        cls: "point-label",
        anchor: "start",
        fill: C.purple,
        size: "9.5",
      });
      out += svgText(142, 82, "尖点②：前拉回正", {
        cls: "point-label",
        anchor: "end",
        fill: C.orange,
        size: "9.5",
      });
      out += svgText(
        310,
        34,
        "四段对称揉库（右进 | 左退 + 右退 | 左进）：中间两把等长倒车弧完美化解侧移难题！",
        { cls: "chart-note", fill: C.purple }
      );

      readoutEl.innerHTML = `
        <div class="readout-item"><span>首尾两小段（前进）</span><strong>一头借角度、一尾回正车头（对称相等）</strong></div>
        <div class="readout-item"><span>中间两大段（倒车）</span><strong>左退弧长 = 右退弧长（严格对称 S 弯 ★）</strong></div>
        <div class="readout-item"><span>解决什么痛点</span><strong>轮子不能横着走时的近距平行侧方停车</strong></div>
        <div class="readout-item"><span>换挡尖点次数</span><strong>共 2 次停稳换挡（进→退→进）</strong></div>`;
      captionEl.textContent =
        "侧方停车教练喊的“倒到一半整把反打方向盘”，背后就是四圆弧家族里“中间两段倒车弧严格等长”的几何对称定理！";
    } else {
      // 90-degree transition sectors in 5-segment bay-to-bay shift: L+ | R-90 S- L-90 | R+
      // Bay 1 at (146, 214, +90 deg), Bay 2 at (474, 214, +90 deg)
      out += `<rect x="118" y="182" width="56" height="72" rx="5" fill="rgba(15,118,110,0.05)" stroke="#94a3b8" stroke-width="1.8" />`;
      out += `<rect x="446" y="182" width="56" height="72" rx="5" fill="rgba(15,118,110,0.05)" stroke="#94a3b8" stroke-width="1.8" />`;
      out += svgText(146, 268, "1号垂直车位", { cls: "chart-soft", fill: C.inkSoft });
      out += svgText(474, 268, "2号目标车位", { cls: "chart-soft", fill: C.inkSoft });

      // Highlight two 90-degree purple quarter-circle sectors!
      // Left 90-deg sector centered at (204, 146), radius 62, from 180 deg to 270 deg: (142, 146) -> (204, 208)? Let's make straight horizontal reverse segment at y = 166 from x = 206 to x = 414!
      // Wait: if Bay 1 is at (146, 214) facing up (+90 deg):
      // 1) L+ forward tiny arc to cusp1 at (142, 176)
      // 2) R-90 quarter circle around center (204, 176) with radius 62: from (142, 176) (180 deg) to (204, 114) (90 deg)! Sector is clear quarter-pie!
      // 3) S- straight reverse from (204, 114) to (416, 114)
      // 4) L-90 quarter circle around center (416, 176) with radius 62: from (416, 114) (90 deg) to (478, 176) (0 deg)!
      // 5) R+ forward tiny arc from (478, 176) into (474, 214)!
      const sec1Arc = arcPathWorldDeg(204, 176, 62, 90, 180, true, 18);
      const sec2Arc = arcPathWorldDeg(416, 176, 62, 0, 90, true, 18);

      out += `<path d="M 204 176 ${sec1Arc.replace(/^M/, "L")} Z" fill="rgba(124,58,237,0.16)" stroke="${C.purple}" stroke-width="1.3" stroke-dasharray="3 3" />`;
      out += `<path d="M 416 176 ${sec2Arc.replace(/^M/, "L")} Z" fill="rgba(124,58,237,0.16)" stroke="${C.purple}" stroke-width="1.3" stroke-dasharray="3 3" />`;

      out += `<line x1="146" y1="214" x2="142" y2="176" stroke="${C.teal}" stroke-width="3.5" />`;
      out += `<path d="${arcPathWorldDeg(204, 176, 62, 180, 90, false, 20)}" fill="none" stroke="${C.purple}" stroke-width="3.8" stroke-dasharray="7 4" />`;
      out += `<line x1="204" y1="114" x2="416" y2="114" stroke="${C.purple}" stroke-width="3.8" stroke-dasharray="7 4" />`;
      out += `<path d="${arcPathWorldDeg(416, 176, 62, 90, 0, false, 20)}" fill="none" stroke="${C.purple}" stroke-width="3.8" stroke-dasharray="7 4" />`;
      out += `<line x1="478" y1="176" x2="474" y2="214" stroke="${C.blue}" stroke-width="3.5" />`;

      out += diamondSvg(142, 176, 5.2, C.orange);
      out += diamondSvg(478, 176, 5.2, C.orange);
      out += carPoseSvg(146, 214, 90, C.ink, 20, 11);
      out += carPoseSvg(474, 214, 90, C.green, 20, 11);

      out += svgText(184, 152, "90°", { cls: "point-label", fill: C.purple, size: "10.5" });
      out += svgText(436, 152, "90°", { cls: "point-label", fill: C.purple, size: "10.5" });
      out += svgText(310, 98, "直道段与两边圆心连线严格垂直 ⇒ 无任何斜切抄近道余量 ★", {
        cls: "point-label",
        fill: C.purple,
        size: "9.6",
      });
      out += svgText(310, 294, "五段封顶：进 | 90°退弧 + 直退 + 90°退弧 | 进（超过 5 段必可化简！）", {
        cls: "point-label",
        fill: C.teal,
        size: "9.6",
      });
      out += svgText(
        310,
        34,
        "直角过渡铁律：夹在换向尖点与直道之间的圆弧，不多不少必定精确转满 90°！",
        { cls: "chart-note", fill: C.purple }
      );

      readoutEl.innerHTML = `
        <div class="readout-item"><span>为什么恰是 90°？</span><strong>转角不为 90° 时总能挪尖点拉斜线抄近道</strong></div>
        <div class="readout-item"><span>带来什么计算红利</span><strong>未知圆弧角直接变常数 90°，勾股定理一步解</strong></div>
        <div class="readout-item"><span>全局最多需要几段</span><strong>最多 5 段封顶（再多段数都能压回 ≤5 段）</strong></div>
        <div class="readout-item"><span>典型应用场景</span><strong>相邻垂直车位换库、窄过道长距离倒车入位</strong></div>`;
      captionEl.textContent =
        "第 19 课后半部分的公式里之所以出现固定的四分之一圆周长，全靠这条漂亮的“90° 垂直极值铁律”！";
    }

    svgEl.innerHTML = out;
    document.querySelectorAll("[data-skill]").forEach((btn) => {
      btn.classList.toggle("is-active", btn.dataset.skill === curSkill);
    });
  }

  /* ---------- Step 4: Gear-Shift Penalty & Neighbor Car Crash ---------- */

  function renderStep4Cards() {
    const shiftEl = $("cost-shift-svg");
    if (shiftEl) {
      shiftEl.innerHTML = [
        `<rect x="10" y="10" width="280" height="200" rx="10" fill="#fbfdff" />`,
        svgText(150, 28, "加一笔换挡顿挫罚分，告别来回搓车", {
          cls: "chart-note",
          fill: C.teal,
        }),
        // Row A: 2 shifts, slightly shorter roll, penalized higher total
        `<rect x="24" y="48" width="252" height="64" rx="8" fill="#fff7ed" stroke="#fed7aa" />`,
        svgText(34, 66, "方案甲：来回换 2 次挡（纯滚距略短 0.2m）", {
          cls: "point-label",
          anchor: "start",
          fill: C.orange,
          size: "9.3",
        }),
        `<rect x="34" y="76" width="142" height="12" rx="4" fill="${C.purple}" fill-opacity="0.75" />`,
        `<rect x="179" y="76" width="66" height="12" rx="4" fill="${C.orange}" />`,
        svgText(34, 102, "滚距分 + 2笔换挡罚分 ⇒ 综合总账偏高", {
          cls: "chart-soft",
          anchor: "start",
          fill: C.inkSoft,
        }),

        // Row B: 1 shift, smooth mostly forward, wins!
        `<rect x="24" y="122" width="252" height="64" rx="8" fill="#eaf8f1" stroke="#83c9a7" />`,
        svgText(34, 140, "方案乙：只换 1 次挡顺势入库 ★", {
          cls: "point-label",
          anchor: "start",
          fill: C.green,
          size: "9.5",
        }),
        `<rect x="34" y="150" width="150" height="12" rx="4" fill="${C.teal}" />`,
        `<rect x="187" y="150" width="32" height="12" rx="4" fill="${C.orange}" />`,
        svgText(34, 176, "少停一次车挂挡 ⇒ 综合总账反超夺冠！", {
          cls: "chart-soft",
          anchor: "start",
          fill: C.green,
        }),
        svgText(150, 202, "第 20 课正是靠换挡与倒车权重挑出老司机路线", {
          cls: "chart-soft",
          fill: C.muted,
        }),
      ].join("");
    }

    const crashEl = $("cost-crash-svg");
    if (crashEl) {
      crashEl.innerHTML = [
        `<rect x="10" y="10" width="280" height="200" rx="10" fill="#fbfdff" />`,
        svgText(150, 28, "中间停着邻车时：无障碍公式全员撞车！", {
          cls: "chart-note",
          fill: C.red,
        }),
        // Bay 1, Neighbor Car Obstacle, Bay 2
        `<rect x="38" y="124" width="44" height="58" rx="4" fill="none" stroke="#94a3b8" stroke-width="1.6" />`,
        `<rect x="122" y="118" width="56" height="64" rx="6" fill="rgba(220,38,38,0.18)" stroke="${C.red}" stroke-width="2" />`,
        `<rect x="218" y="124" width="44" height="58" rx="4" fill="none" stroke="#94a3b8" stroke-width="1.6" />`,
        svgText(150, 148, "停放邻车", { cls: "point-label", fill: C.red, size: "9.5" }),
        svgText(150, 163, "(障碍物)", { cls: "chart-soft", fill: C.red }),

        // Red dashed blind RS shortcut crashing right through neighbor car!
        `<path d="M 60 152 Q 150 146 240 152" fill="none" stroke="${C.red}" stroke-width="2.6" stroke-dasharray="5 3" />`,
        // Green safe detour up into aisle + reverse into Bay 2 (Lesson 20 Hybrid A*)!
        `<path d="M 60 152 Q 66 72 152 68 Q 234 68 240 152" fill="none" stroke="${C.green}" stroke-width="3" stroke-dasharray="7 4" />`,
        carPoseSvg(60, 156, 90, C.ink, 18, 10),
        carPoseSvg(240, 156, 90, C.green, 18, 10),
        svgText(150, 56, "第 20 课：先搜过道绕开邻车，再调本课曲线入库 ★", {
          cls: "point-label",
          fill: C.green,
          size: "9.0",
        }),
        svgText(150, 200, "搞懂本课，自动泊车最后一块拼图就齐了", {
          cls: "chart-soft",
          fill: C.muted,
        }),
      ].join("");
    }
  }

  /* ---------- Events ---------- */

  function bindEvents() {
    document.addEventListener("click", (ev) => {
      const mirrorBtn = ev.target.closest("[data-mirror]");
      if (mirrorBtn) {
        curMirror = mirrorBtn.dataset.mirror;
        renderMirrorDemo();
        return;
      }

      const skillBtn = ev.target.closest("[data-skill]");
      if (skillBtn) {
        curSkill = skillBtn.dataset.skill;
        renderSkillDemo();
        return;
      }

      const quizBtn = ev.target.closest("[data-quiz]");
      if (quizBtn) {
        const right = quizBtn.dataset.quiz === "right";
        document.querySelectorAll("[data-quiz]").forEach((b) => {
          b.classList.remove("is-correct", "is-wrong");
        });
        quizBtn.classList.add(right ? "is-correct" : "is-wrong");
        const fb = $("mirror-quiz-feedback");
        if (fb) {
          fb.hidden = false;
          fb.className = `bridge-feedback ${right ? "is-correct" : "is-wrong"}`;
          fb.innerHTML = right
            ? "<strong>完全正确！</strong>倒放录像负责翻转全部前进/倒车正负号，左右翻折负责把左满舵与右满舵对调——两面魔镜一叠加，连全程倒车的交叉切线都不用单独写公式！"
            : "<strong>再看一遍两面魔镜的分工：</strong>倒放魔镜把“进”全变成“退”，左右魔镜把“左、直、右”翻成“右、直、左”，输出会变成全程倒车的“右退—直退—左退”！";
        }
      }
    });
  }

  renderStep1Scenes();
  renderMirrorDemo();
  renderSkillDemo();
  renderStep4Cards();
  bindEvents();
})();
