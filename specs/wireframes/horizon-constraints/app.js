/* 16.5 Lookahead Beads, Tangent Intercept & Hard-Fence Co-Optimization bridge.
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

  function cartSvg(x, y, yawDeg, steerDeg, color, w = 28, h = 14) {
    return (
      `<g transform="translate(${x.toFixed(1)} ${y.toFixed(1)}) rotate(${(-yawDeg).toFixed(1)})">` +
      `<rect x="${(-w / 2).toFixed(1)}" y="${(-h / 2).toFixed(1)}" width="${w}" height="${h}" rx="3.2" fill="rgba(15,118,110,0.16)" stroke="${color}" stroke-width="1.8" />` +
      `<g transform="translate(${(w * 0.34).toFixed(1)} 0) rotate(${(-steerDeg).toFixed(1)})">` +
      `<line x1="-4.5" y1="0" x2="5.5" y2="0" stroke="${C.ink}" stroke-width="2.6" stroke-linecap="round" />` +
      `</g>` +
      `</g>`
    );
  }

  function polyPath(pts) {
    return pts
      .map((p, i) => `${i === 0 ? "M" : "L"} ${p.x.toFixed(1)} ${p.y.toFixed(1)}`)
      .join(" ");
  }

  /* ---------- Step 1: Lookahead Beads & 360-Degree Angle Seam Unwrapping ---------- */

  function renderStep1Scenes() {
    // Scene 1: Lesson 16 single-point blindspot -> overshoots hairpin
    const blindEl = $("scene-blind-svg");
    if (blindEl) {
      blindEl.innerHTML = [
        `<rect x="14" y="14" width="332" height="222" rx="12" fill="#fbfdff" />`,
        `<path d="M 40 182 L 174 182 Q 248 182 248 112 Q 248 56 164 56" fill="none" stroke="${C.red}" stroke-width="2.1" stroke-dasharray="5 3" />`,
        `<path d="M 40 182 L 178 182 Q 268 180 310 104" fill="none" stroke="${C.orange}" stroke-width="3" />`,
        cartSvg(146, 182, 0, 0, C.orange),
        `<circle cx="146" cy="182" r="5" fill="${C.red}" />`,
        svgText(146, 204, "只看当前 1 点（以为全是直路）", {
          cls: "chart-soft",
          fill: C.orange,
        }),
        svgText(316, 94, "进弯后转到最大转角仍冲出弯道", {
          cls: "point-label",
          anchor: "end",
          fill: C.red,
          size: "9.5",
        }),
        svgText(180, 34, "只看单点 + 保持恒速：到急弯才转向已经来不及", {
          cls: "chart-note",
          fill: C.red,
        }),
        svgText(180, 226, "油门不提前配合刹车减速，再好的转角比例也转不过来", {
          cls: "chart-soft",
          fill: C.inkSoft,
        }),
      ].join("");
    }

    // Scene 2: 5-step lookahead beads seeing bend & reverse cusp ahead
    const beadsEl = $("scene-beads-svg");
    if (beadsEl) {
      const beads = [
        { x: 102, y: 184, rev: false },
        { x: 146, y: 184, rev: false },
        { x: 192, y: 178, rev: false },
        { x: 230, y: 154, rev: false },
        { x: 250, y: 112, rev: true },
        { x: 222, y: 78, rev: true },
      ];
      const beadSvg = beads
        .map(
          (b, i) =>
            `<circle cx="${b.x}" cy="${b.y}" r="5.2" fill="${
              b.rev ? C.purple : C.green
            }" stroke="#fff" stroke-width="1.5" />` +
            (i === 3
              ? svgText(b.x + 12, b.y + 4, "探入急弯", {
                  cls: "chart-soft",
                  anchor: "start",
                  fill: C.green,
                })
              : "") +
            (i === 5
              ? svgText(b.x - 10, b.y - 8, "提前看见换挡点", {
                  cls: "point-label",
                  anchor: "end",
                  fill: C.purple,
                  size: "9.5",
                })
              : "")
        )
        .join("");

      beadsEl.innerHTML = [
        `<rect x="14" y="14" width="332" height="222" rx="12" fill="#fbfdff" />`,
        `<path d="M 40 184 L 180 184 Q 252 184 250 112" fill="none" stroke="${C.red}" stroke-width="2" stroke-dasharray="5 3" />`,
        `<path d="M 250 112 Q 214 70 132 64" fill="none" stroke="${C.purple}" stroke-width="2" stroke-dasharray="4 3" />`,
        beadSvg,
        cartSvg(102, 184, 0, 8, C.teal),
        svgText(180, 34, "向前取出一串参考珠：急弯和折返点提前进入视野", {
          cls: "chart-note",
          fill: C.teal,
        }),
        svgText(104, 206, "车身在直道，就已经开始收油预减速", {
          cls: "chart-soft",
          anchor: "start",
          fill: C.teal,
        }),
        svgText(180, 226, "车开得越快珠子伸得越远，时间间隔保持一致", {
          cls: "chart-soft",
          fill: C.inkSoft,
        }),
      ].join("");
    }

    // Scene 3: Angle seam unwrapping (-2 deg -> -357 deg cliff vs +3 deg smooth)
    const unwrapEl = $("scene-unwrap-svg");
    if (unwrapEl) {
      const px = 48;
      const py = 54;
      const pw = 278;
      const ph = 142;
      const rawPts = [
        { x: px + 14, y: py + 44 },
        { x: px + 68, y: py + 41 },
        { x: px + 122, y: py + 38 },
        { x: px + 176, y: py + 128 },
        { x: px + 230, y: py + 125 },
        { x: px + 266, y: py + 122 },
      ];
      const smoothPts = [
        { x: px + 14, y: py + 44 },
        { x: px + 68, y: py + 41 },
        { x: px + 122, y: py + 38 },
        { x: px + 176, y: py + 34 },
        { x: px + 230, y: py + 31 },
        { x: px + 266, y: py + 28 },
      ];

      unwrapEl.innerHTML = [
        `<rect x="14" y="14" width="332" height="222" rx="12" fill="#fbfdff" />`,
        `<rect x="${px}" y="${py}" width="${pw}" height="${ph}" rx="8" fill="#fff" stroke="#dbe5f0" />`,
        `<path d="${polyPath(rawPts)}" fill="none" stroke="${C.red}" stroke-width="2.2" stroke-dasharray="5 3" />`,
        `<path d="${polyPath(smoothPts)}" fill="none" stroke="${C.teal}" stroke-width="3" />`,
        svgText(px + 200, py + 22, "熨平后：-2° → +3° 平滑过渡 ★", {
          cls: "point-label",
          fill: C.teal,
          size: "9.5",
        }),
        svgText(px + 188, py + 112, "原始读数跳到 -357°", {
          cls: "point-label",
          fill: C.red,
          size: "9.5",
        }),
        svgText(px - 6, py + 40, "0°", { cls: "chart-soft", anchor: "end", fill: C.muted }),
        svgText(px - 6, py + 128, "-360°", { cls: "chart-soft", anchor: "end", fill: C.red }),
        svgText(180, 34, "处理 ±180° 周期跳变后，平方账本不会把它当成大偏差", {
          cls: "chart-note",
          fill: C.teal,
        }),
        svgText(180, 222, "相邻两颗珠子角度差超过半圈就加减 360°，使角度连续", {
          cls: "chart-soft",
          fill: C.inkSoft,
        }),
      ].join("");
    }
  }

  /* ---------- Step 2: Non-Zero Tangent Intercept (+Intercept) & 3-Pass Refinement ---------- */

  let curTanMode = "with_c";

  function renderTangentDemo() {
    const svgEl = $("tan-svg");
    const readoutEl = $("tan-readout");
    const captionEl = $("tan-caption");
    if (!svgEl || !readoutEl || !captionEl) return;

    let out = `<rect x="14" y="14" width="592" height="282" rx="14" fill="#ffffff" stroke="#e2ecf5" />`;

    const px = 64;
    const py = 54;
    const pw = 508;
    const ph = 198;
    out += `<rect x="${px}" y="${py}" width="${pw}" height="${ph}" rx="11" fill="#fbfdff" stroke="#dde7f2" />`;

    if (curTanMode !== "iter_3") {
      const keepC = curTanMode === "with_c";
      // True curved nonlinear motion curve y(x)
      const curvePts = [];
      for (let i = 0; i <= 44; i += 1) {
        const u = i / 44;
        const x = px + 36 + u * 420;
        const y = py + 162 - (42 + 108 * Math.sin(u * 1.35));
        curvePts.push({ x, y });
      }
      // Operating point at u0 = 0.42
      const u0 = 0.42;
      const x0 = px + 36 + u0 * 420;
      const y0 = py + 162 - (42 + 108 * Math.sin(u0 * 1.35));
      // dy/dx on screen at u0
      const slope = (-108 * 1.35 * Math.cos(u0 * 1.35)) / 420;

      // True affine tangent passing through (x0, y0)
      const tanA = { x: x0 - 115, y: y0 - 115 * slope };
      const tanB = { x: x0 + 165, y: y0 + 165 * slope };

      // Broken homogeneous line missing intercept (shifted way down as if passing origin!)
      const dropOffset = 78;
      const badA = { x: x0 - 95, y: y0 - 95 * slope + dropOffset };
      const badB = { x: x0 + 165, y: y0 + 165 * slope + dropOffset };

      out += `<path d="${polyPath(curvePts)}" fill="none" stroke="${C.inkSoft}" stroke-width="2.4" stroke-dasharray="5 4" />`;
      out += svgText(curvePts[5].x, curvePts[5].y - 26, "真实弯曲运动曲线", {
        cls: "chart-soft",
        anchor: "start",
        fill: C.inkSoft,
      });

      if (keepC) {
        out += `<line x1="${tanA.x.toFixed(1)}" y1="${tanA.y.toFixed(1)}" x2="${tanB.x.toFixed(1)}" y2="${tanB.y.toFixed(1)}" stroke="${C.green}" stroke-width="3.4" />`;
        out += `<circle cx="${x0.toFixed(1)}" cy="${y0.toFixed(1)}" r="6" fill="${C.green}" stroke="#fff" stroke-width="1.8" />`;
        // Vertical intercept brace on left
        out += line(x0, py + 176, x0, y0 + 7, "measure-line", `stroke="${C.amber}"`);
        out += svgText(x0 + 12, (py + 176 + y0) / 2 + 12, "带上切点处的截距：切线经过车身点", {
          cls: "point-label",
          anchor: "start",
          fill: C.amber,
          size: "9.8",
        });
        out += svgText(tanB.x - 42, tanB.y - 14, "带截距切线（近处几乎零误差 ★）", {
          cls: "point-label",
          anchor: "end",
          fill: C.green,
          size: "9.8",
        });
        out += svgText(
          310,
          35,
          "保留切点处的截距：在任意斜向转弯点画切线，局部直线能贴合真实弯路。",
          { cls: "chart-note", fill: C.teal }
        );

        readoutEl.innerHTML = `
          <div class="readout-item"><span>切线过当前车身点吗</span><strong>经过</strong></div>
          <div class="readout-item"><span>短时 5 步预测偏差</span><strong>较小（紧贴真实曲线）</strong></div>
          <div class="readout-item"><span>为什么第 16 课不用加</span><strong>第 16 课固定在零点展开，截距恰好为 0</strong></div>
          <div class="readout-item"><span>算账器能直接解吗</span><strong>能。只含加减和乘法的线性等式，可以直接求解</strong></div>`;
        captionEl.textContent =
          "只要保留这个常数截距，即使车辆朝向 130°、方向盘转角接近 30°，直线预测仍然能贴合真实运动。";
      } else {
        out += `<line x1="${tanA.x.toFixed(1)}" y1="${tanA.y.toFixed(1)}" x2="${tanB.x.toFixed(1)}" y2="${tanB.y.toFixed(1)}" stroke="rgba(4,120,87,0.22)" stroke-width="2" />`;
        out += `<line x1="${badA.x.toFixed(1)}" y1="${badA.y.toFixed(1)}" x2="${badB.x.toFixed(1)}" y2="${badB.y.toFixed(1)}" stroke="${C.red}" stroke-width="3.3" stroke-dasharray="6 4" />`;
        out += `<circle cx="${x0.toFixed(1)}" cy="${y0.toFixed(1)}" r="6" fill="${C.ink}" stroke="#fff" stroke-width="1.8" />`;
        out += arrowSvg(x0, y0 + 6, x0, y0 + dropOffset - 4, C.red, 2.2);
        out += svgText(x0 - 14, y0 + 28, "漏掉截距：切线偏移", {
          cls: "point-label",
          anchor: "end",
          fill: C.red,
          size: "9.8",
        });
        out += svgText(badB.x, py + 186, "漏截距的直线（预测偏离数米）", {
          cls: "point-label",
          anchor: "end",
          fill: C.red,
          size: "9.8",
        });
        out += svgText(
          310,
          35,
          "反例：漏掉切点处的截距，直线连当前车辆位置都对不上，优化器的预测会明显偏离。",
          { cls: "chart-note", fill: C.red }
        );

        readoutEl.innerHTML = `
          <div class="readout-item"><span>切线过当前车身点吗</span><strong>不过，整条直线不经过车身点</strong></div>
          <div class="readout-item"><span>短时 5 步预测偏差</span><strong>偏离数米（误差很大）</strong></div>
          <div class="readout-item"><span>错误根源</span><strong>把 y = kx + b 错写成了 y = kx</strong></div>
          <div class="readout-item"><span>后果</span><strong>基于错误预测算出的控制量不可用</strong></div>`;
        captionEl.textContent =
          "非零点画切线不能丢掉截距 b。第 17 课第 2 章会看到，漏掉这一项仅 1 秒就会偏离近 8 米。";
      }
    } else {
      // 3-round iterative re-linearization within a single tick
      const targetPts = [];
      const iter1Pts = [];
      const iter2Pts = [];
      const iter3Pts = [];
      for (let i = 0; i <= 36; i += 1) {
        const u = i / 36;
        const x = px + 44 + u * 416;
        targetPts.push({ x, y: py + 166 - 106 * Math.sin(u * 1.42) });
        iter1Pts.push({ x, y: py + 166 - 58 * u * 1.3 });
        iter2Pts.push({ x, y: py + 166 - 96 * Math.sin(u * 1.34) });
        iter3Pts.push({ x, y: py + 166 - 105 * Math.sin(u * 1.41) });
      }
      out += `<path d="${polyPath(iter1Pts)}" fill="none" stroke="${C.amber}" stroke-width="2.2" stroke-dasharray="5 4" />`;
      out += `<path d="${polyPath(iter2Pts)}" fill="none" stroke="${C.blue}" stroke-width="2.4" />`;
      out += `<path d="${polyPath(iter3Pts)}" fill="none" stroke="${C.green}" stroke-width="3.5" />`;
      out += cartSvg(px + 44, py + 166, 18, 16, C.teal);

      out += svgText(px + pw - 22, py + 152, "第 1 轮：用初猜位置画切线", {
        cls: "point-label",
        anchor: "end",
        fill: C.amber,
        size: "9.5",
      });
      out += svgText(px + pw - 22, py + 174, "第 2 轮：用新位置重描，明显接近", {
        cls: "point-label",
        anchor: "end",
        fill: C.blue,
        size: "9.5",
      });
      out += svgText(iter3Pts[22].x - 16, iter3Pts[22].y - 14, "第 3 轮：变化很小，接近真实解", {
        cls: "point-label",
        anchor: "end",
        fill: C.green,
        size: "9.8",
      });
      out += svgText(
        310,
        35,
        "单拍内重描 3 轮切线：用刚解出的动作得到新位置再画切线，减小大转弯时的近似偏差。",
        { cls: "chart-note", fill: C.teal }
      );

      readoutEl.innerHTML = `
        <div class="readout-item"><span>第 1 轮（围绕初猜展开）</span><strong>拿到大致转弯方向，但有切线近似差</strong></div>
        <div class="readout-item"><span>第 2 轮（围绕新轨重描）</span><strong>切点贴近真实弯路，偏差下降约八成</strong></div>
        <div class="readout-item"><span>第 3 轮（微调确认停机）</span><strong>前后两次答案接近，可以停止迭代</strong></div>
        <div class="readout-item"><span>单拍总耗时</span><strong>只解 2~3 次规模较小的直线问题，耗时较短</strong></div>`;
      captionEl.textContent =
        "不需要直接求解纯非线性问题：每次画切线解一个线性问题，重复两三轮，既保留直线计算的简便，也近似弯道模型。";
    }

    svgEl.innerHTML = out;

    document.querySelectorAll("[data-tan]").forEach((btn) => {
      btn.classList.toggle("is-active", btn.dataset.tan === curTanMode);
    });
  }

  /* ---------- Step 3: Hard Fence Co-Optimization vs Post-Hoc Clipping & Rate Smoothing ---------- */

  let curFenceMode = "full_mpc";

  function renderFenceDemo() {
    const svgEl = $("fence-svg");
    const readoutEl = $("fence-readout");
    const captionEl = $("fence-caption");
    if (!svgEl || !readoutEl || !captionEl) return;

    let out = `<rect x="14" y="14" width="592" height="287" rx="14" fill="#ffffff" stroke="#e2ecf5" />`;

    // Left panel: Hairpin bend trajectory
    const lx = 32;
    const ly = 54;
    const lw = 278;
    const lh = 224;
    out += `<rect x="${lx}" y="${ly}" width="${lw}" height="${lh}" rx="11" fill="#fbfdff" stroke="#dde7f2" />`;
    out += svgText(lx + lw / 2, ly + 18, "地面急发卡弯过弯轨迹", {
      cls: "chart-soft",
      fill: C.inkSoft,
    });
    // Reference hairpin
    out += `<path d="M 52 240 L 166 240 Q 238 240 238 168 Q 238 98 148 98" fill="none" stroke="${C.red}" stroke-width="2" stroke-dasharray="5 3" />`;

    // Right panel: Steering angle waveform inside +-45 fence
    const rx = 326;
    const ry = 54;
    const rw = 266;
    const rh = 224;
    out += `<rect x="${rx}" y="${ry}" width="${rw}" height="${rh}" rx="11" fill="#fbfdff" stroke="#dde7f2" />`;
    out += svgText(rx + rw / 2, ry + 18, "方向盘打角波形与机械硬围栏", {
      cls: "chart-soft",
      fill: C.inkSoft,
    });

    const limTop = ry + 56;
    const midSteer = ry + 144;
    const limBot = ry + 232;
    // Upper hard fence line (+max steer)
    out += line(rx + 28, limTop, rx + rw - 16, limTop, "measure-line", `stroke="${C.red}"`);
    out += line(rx + 28, midSteer, rx + rw - 16, midSteer, "axis-line");
    out += svgText(rx + rw - 18, limTop - 6, "机械转角硬围栏 (+40°)", {
      cls: "chart-soft",
      anchor: "end",
      fill: C.red,
    });
    out += svgText(rx + 22, midSteer + 3, "0°", {
      cls: "chart-soft",
      anchor: "end",
      fill: C.muted,
    });

    if (curFenceMode === "clip_after") {
      // Trajectory blows wide outside
      out += `<path d="M 52 240 L 172 240 Q 266 236 296 142" fill="none" stroke="${C.orange}" stroke-width="3.3" />`;
      out += svgText(294, 130, "转弯半径不够，冲出弯道", {
        cls: "point-label",
        anchor: "end",
        fill: C.red,
        size: "9.5",
      });

      // Desired 62 deg dashed above fence, clipped flat on red line
      out += `<path d="M 356 144 L 418 144 L 444 36 L 520 36" fill="none" stroke="rgba(180,35,24,0.35)" stroke-width="1.8" stroke-dasharray="4 3" />`;
      out += `<path d="M 356 144 L 418 144 L 434 ${limTop} L 568 ${limTop}" fill="none" stroke="${C.orange}" stroke-width="3.2" />`;
      out += svgText(486, limTop + 18, "持续顶在上限，无法继续增大", {
        cls: "point-label",
        fill: C.orange,
        size: "9.5",
      });
      out += svgText(
        310,
        35,
        "旧做法（算完再裁剪）：计算时按 55° 不减速求解，实际受 40° 限制后冲出弯道。",
        { cls: "chart-note", fill: C.red }
      );

      readoutEl.innerHTML = `
        <div class="readout-item"><span>入弯前油门配合</span><strong>没有减速（不知道前方会超出转角上限）</strong></div>
        <div class="readout-item"><span>方向盘状态</span><strong>长时间停在上限，车辆冲出弯道</strong></div>
        <div class="readout-item"><span>单拍转角速度上限</span><strong>没有满足（需要在极短时间内大幅跳变）</strong></div>
        <div class="readout-item"><span>过弯结局</span><strong>冲出弯道（上一课末尾的问题）</strong></div>`;
      captionEl.textContent =
        "在围栏外算出的最低点，一旦被物理转角上限直接裁剪，结果就会明显偏离。";
    } else if (curFenceMode === "no_smooth") {
      // Stays on road, slight wiggle
      out += `<path d="M 52 240 Q 134 238 188 214 Q 236 184 228 138 Q 218 98 148 98" fill="none" stroke="${C.purple}" stroke-width="3" />`;
      // Sawtooth steering waveform inside fence
      const saw = [
        { x: 356, y: 144 },
        { x: 382, y: 112 },
        { x: 404, y: 74 },
        { x: 426, y: 102 },
        { x: 448, y: 66 },
        { x: 470, y: 98 },
        { x: 492, y: 64 },
        { x: 514, y: 96 },
        { x: 538, y: 72 },
        { x: 568, y: 120 },
      ];
      out += `<path d="${polyPath(saw)}" fill="none" stroke="${C.purple}" stroke-width="2.6" />`;
      out += svgText(466, 168, "在围栏内出现高频锯齿变化", {
        cls: "point-label",
        fill: C.purple,
        size: "9.5",
      });
      out += svgText(
        310,
        35,
        "满足硬围栏但缺少“动作差柔顺费”：车虽没出界，方向盘却左右快速变化，增加机械磨损。",
        { cls: "chart-note", fill: C.purple }
      );

      readoutEl.innerHTML = `
        <div class="readout-item"><span>越过机械硬围栏吗</span><strong>没有越界（满足角度与转速上限）</strong></div>
        <div class="readout-item"><span>方向盘手感</span><strong>高频锯齿抖动，乘坐感受差</strong></div>
        <div class="readout-item"><span>缺失的那笔账</span><strong>相邻两拍“动作变化差”平方费</strong></div>
        <div class="readout-item"><span>过弯结局</span><strong>能过弯，但机械磨损较大</strong></div>`;
      captionEl.textContent =
        "硬围栏只负责排除越界动作，不限制动作变化；还需要加入惩罚相邻两拍动作差别的柔顺费。";
    } else {
      // Smooth early deceleration + clean apex tracking
      out += `<path d="M 52 240 Q 130 240 184 216 Q 234 186 228 138 Q 220 98 148 98" fill="none" stroke="${C.green}" stroke-width="3.5" />`;
      out += cartSvg(184, 216, 32, 20, C.green, 24, 12);
      out += svgText(124, 258, "提前收油降速 + 渐进切弯 ★", {
        cls: "point-label",
        fill: C.green,
        size: "9.5",
      });

      const smoothSteer = [
        { x: 356, y: 144 },
        { x: 386, y: 126 },
        { x: 416, y: 98 },
        { x: 446, y: 74 },
        { x: 476, y: 66 },
        { x: 506, y: 72 },
        { x: 536, y: 94 },
        { x: 568, y: 126 },
      ];
      out += `<path d="${polyPath(smoothSteer)}" fill="none" stroke="${C.green}" stroke-width="3.3" />`;
      out += svgText(466, 168, "围栏内留有余量，变化平缓 ★", {
        cls: "point-label",
        fill: C.green,
        size: "9.5",
      });
      out += svgText(
        310,
        35,
        "硬围栏 + 刹车与方向盘联动 + 动作差柔顺费：提前减速并逐步转向，在围栏内贴着路线过弯。",
        { cls: "chart-note", fill: C.teal }
      );

      readoutEl.innerHTML = `
        <div class="readout-item"><span>入弯前油门配合</span><strong>提前主动踩刹降速留余量</strong></div>
        <div class="readout-item"><span>硬围栏检查</span><strong>转角、转角速度和加减速都在范围内</strong></div>
        <div class="readout-item"><span>方向盘手感</span><strong>方向盘变化平缓，没有锯齿抖动</strong></div>
        <div class="readout-item"><span>过弯结局</span><strong>紧贴发卡弯，误差为厘米级 ★</strong></div>`;
      captionEl.textContent =
        "在方向盘 40° 上限和刹车踏板的共同约束下，优化器会选择“弯前降速 + 逐步转向”的解法。";
    }

    svgEl.innerHTML = out;

    document.querySelectorAll("[data-fence]").forEach((btn) => {
      btn.classList.toggle("is-active", btn.dataset.fence === curFenceMode);
    });
  }

  /* ---------- Step 4: Reverse Auto Sign-Flip & Receding Warm-Start ---------- */

  function renderStep4Cards() {
    const revEl = $("cost-reverse-svg");
    if (revEl) {
      revEl.innerHTML = [
        `<rect x="10" y="10" width="280" height="200" rx="10" fill="#fbfdff" />`,
        svgText(150, 28, "车头转角变化 ∝ 车速 × 前轮转角（自动变号）", {
          cls: "chart-note",
          fill: C.teal,
        }),
        // Upper box: forward v > 0
        `<rect x="22" y="42" width="256" height="68" rx="8" fill="#f2fbf8" stroke="#bce3d8" />`,
        cartSvg(78, 78, 8, 22, C.teal, 26, 13),
        arrowSvg(96, 76, 134, 62, C.green, 2),
        svgText(146, 68, "前进 (车速 > 0) + 左打方向", {
          cls: "point-label",
          anchor: "start",
          fill: C.green,
          size: "9.5",
        }),
        svgText(146, 88, "→ 乘积为正：车头朝左转 (+)", {
          cls: "chart-soft",
          anchor: "start",
          fill: C.inkSoft,
        }),
        // Lower box: reverse v < 0
        `<rect x="22" y="118" width="256" height="68" rx="8" fill="#f6f3ff" stroke="#d8ccf8" />`,
        cartSvg(106, 152, -8, 22, C.purple, 26, 13),
        arrowSvg(88, 154, 52, 140, C.purple, 2),
        svgText(146, 144, "倒车 (车速 < 0) + 左打方向", {
          cls: "point-label",
          anchor: "start",
          fill: C.purple,
          size: "9.5",
        }),
        svgText(144, 164, "→ 乘积变负：车尾左摆·车头右转", {
          cls: "chart-soft",
          anchor: "start",
          fill: C.inkSoft,
        }),
        svgText(150, 202, "不需要写正倒挡分支，前进和倒车共用同一套计算", {
          cls: "chart-soft",
          fill: C.muted,
        }),
      ].join("");
    }

    const warmEl = $("cost-warm-svg");
    if (warmEl) {
      const prevPlan = [
        { x: 42, y: 158 },
        { x: 88, y: 146 },
        { x: 134, y: 124 },
        { x: 178, y: 96 },
        { x: 222, y: 74 },
        { x: 262, y: 64 },
      ];
      const nextPlan = [
        { x: 88, y: 146 },
        { x: 135, y: 121 },
        { x: 180, y: 92 },
        { x: 224, y: 70 },
        { x: 264, y: 60 },
      ];
      warmEl.innerHTML = [
        `<rect x="10" y="10" width="280" height="200" rx="10" fill="#fbfdff" />`,
        svgText(150, 28, "算 5 步只执行第 1 步，余下留给下一拍作初值", {
          cls: "chart-note",
          fill: C.blue,
        }),
        // Executed step 1 solid teal
        `<line x1="42" y1="158" x2="88" y2="146" stroke="${C.teal}" stroke-width="3.6" />`,
        // Remaining 4 steps dashed amber (warm start seed!)
        `<path d="${polyPath(prevPlan.slice(1))}" fill="none" stroke="${C.amber}" stroke-width="2.2" stroke-dasharray="5 3" />`,
        // Next tick refined plan blue
        `<path d="${polyPath(nextPlan)}" fill="none" stroke="${C.blue}" stroke-width="2.4" />`,
        cartSvg(88, 146, 22, 12, C.teal, 24, 12),
        svgText(36, 178, "实际执行第 1 步", { cls: "point-label", anchor: "start", fill: C.teal, size: "9.5" }),
        svgText(146, 148, "上一拍剩余的解 → 作为下一拍初值", {
          cls: "chart-soft",
          anchor: "start",
          fill: C.amber,
        }),
        svgText(168, 56, "下一拍微调 1~2 轮即可收敛 ★", {
          cls: "point-label",
          fill: C.blue,
          size: "9.5",
        }),
        svgText(150, 202, "热启动减少重复计算，高速闭环更稳定", {
          cls: "chart-soft",
          fill: C.muted,
        }),
      ].join("");
    }
  }

  /* ---------- Events ---------- */

  function bindEvents() {
    document.addEventListener("click", (ev) => {
      const tanBtn = ev.target.closest("[data-tan]");
      if (tanBtn) {
        curTanMode = tanBtn.dataset.tan;
        renderTangentDemo();
        return;
      }

      const fenceBtn = ev.target.closest("[data-fence]");
      if (fenceBtn) {
        curFenceMode = fenceBtn.dataset.fence;
        renderFenceDemo();
        return;
      }

      const quizBtn = ev.target.closest("[data-quiz]");
      if (quizBtn) {
        const right = quizBtn.dataset.quiz === "right";
        document.querySelectorAll("[data-quiz]").forEach((b) => {
          b.classList.remove("is-correct", "is-wrong");
        });
        quizBtn.classList.add(right ? "is-correct" : "is-wrong");
        const fb = $("tangent-quiz-feedback");
        if (fb) {
          fb.hidden = false;
          fb.className = `bridge-feedback ${right ? "is-correct" : "is-wrong"}`;
          fb.innerHTML = right
            ? "<strong>正确。</strong>在非零斜走状态 (x₀, u₀) 处画切线，y = f(x₀) + 斜率·(x - x₀) = 斜率·x + [f(x₀) - 斜率·x₀]；方括号里这块常数截距保证了切线经过真实工作点。"
            : "<strong>再看右图“② 漏掉截距”：</strong>它不是随机噪声，而是切线公式 y = kx + b 里的截距 b。非零点处把 b 删掉，切线就不再经过车身点。";
        }
      }
    });
  }

  renderStep1Scenes();
  renderTangentDemo();
  renderFenceDemo();
  renderStep4Cards();
  bindEvents();
})();
