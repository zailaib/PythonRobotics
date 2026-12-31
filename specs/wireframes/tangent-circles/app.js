/* 17.5 Companion Turning Circles, Belt Bitangents & Three-Circle Kissing bridge.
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

  function carPoseSvg(x, y, yawDeg, color, w = 24, h = 13) {
    const rad = (yawDeg * Math.PI) / 180;
    const ax = x + Math.cos(rad) * 23;
    const ay = y - Math.sin(rad) * 23;
    return (
      `<g transform="translate(${x.toFixed(1)} ${y.toFixed(1)}) rotate(${(-yawDeg).toFixed(1)})">` +
      `<rect x="${(-w * 0.45).toFixed(1)}" y="${(-h / 2).toFixed(1)}" width="${w}" height="${h}" rx="3.2" fill="#ffffff" stroke="${color}" stroke-width="1.8" />` +
      `<rect x="${(w * 0.08).toFixed(1)}" y="${(-h * 0.32).toFixed(1)}" width="${(w * 0.3).toFixed(1)}" height="${(h * 0.64).toFixed(1)}" rx="1.6" fill="${color}" fill-opacity="0.25" />` +
      `</g>` +
      arrowSvg(x, y, ax, ay, color, 2.1)
    );
  }

  // World-like screen arc helper: a0Deg -> a1Deg in standard math angle (CCW positive, screen Y inverted)
  function arcPathWorldDeg(cx, cy, r, a0Deg, a1Deg, ccw = true, steps = 36) {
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

  function circleWithSense(cx, cy, r, side, label, subLabel = "", alpha = 0.85) {
    const col = side === "L" ? C.teal : C.blue;
    const fill = side === "L" ? "rgba(15,118,110,0.07)" : "rgba(29,78,216,0.06)";
    // Put sense arrow on top or bottom of rim
    const phi = side === "L" ? 125 : 55;
    const rad = (phi * Math.PI) / 180;
    const rx = cx + r * Math.cos(rad);
    const ry = cy - r * Math.sin(rad);
    const sgn = side === "L" ? 1 : -1;
    const tx = -Math.sin(rad) * sgn;
    const ty = -Math.cos(rad) * sgn;
    return [
      `<circle cx="${cx.toFixed(1)}" cy="${cy.toFixed(1)}" r="${r.toFixed(1)}" fill="${fill}" stroke="${col}" stroke-opacity="${alpha}" stroke-width="1.6" stroke-dasharray="5 4" />`,
      `<circle cx="${cx.toFixed(1)}" cy="${cy.toFixed(1)}" r="2.6" fill="${col}" />`,
      arrowSvg(rx - tx * 5, ry - ty * 5, rx + tx * 5, ry + ty * 5, col, 1.6),
      label
        ? svgText(cx, cy - (subLabel ? 3 : -4), label, {
            cls: "point-label",
            fill: col,
            size: "9.8",
          })
        : "",
      subLabel
        ? svgText(cx, cy + 11, subLabel, {
            cls: "chart-soft",
            fill: col,
          })
        : "",
    ].join("");
  }

  /* ---------- Step 1: Broken Polyline Kink, Twin Companion Circles & Innermost Track ---------- */

  function renderStep1Scenes() {
    // Scene 1: Polyline straight segment requires impossible instant heading snap
    const kinkEl = $("scene-kink-svg");
    if (kinkEl) {
      kinkEl.innerHTML = [
        `<rect x="14" y="14" width="332" height="222" rx="12" fill="#fbfdff" />`,
        // Red dashed straight segment between (74, 174) and (276, 134)
        `<line x1="74" y1="174" x2="276" y2="134" stroke="${C.red}" stroke-width="2.5" stroke-dasharray="6 4" />`,
        // Smooth green curve for contrast (faint)
        `<path d="M 74 174 Q 134 86 206 102 Q 248 112 276 134" fill="none" stroke="rgba(4,120,87,0.3)" stroke-width="2.4" />`,
        carPoseSvg(74, 174, 62, C.ink),
        carPoseSvg(276, 134, -48, C.green),
        `<circle cx="74" cy="174" r="5" fill="${C.red}" />`,
        `<circle cx="276" cy="134" r="5" fill="${C.red}" />`,
        svgText(78, 204, "起点硬折角（车轮拧不过去！）", {
          cls: "point-label",
          anchor: "start",
          fill: C.red,
          size: "9.5",
        }),
        svgText(298, 178, "终点车头也对不上！", {
          cls: "point-label",
          anchor: "end",
          fill: C.red,
          size: "9.5",
        }),
        svgText(180, 34, "折线只管连坐标，完全不管车头朝向怎么过渡", {
          cls: "chart-note",
          fill: C.red,
        }),
        svgText(180, 226, "前轮转向小车不能原地自转，必须沿光滑曲线切入切出", {
          cls: "chart-soft",
          fill: C.inkSoft,
        }),
      ].join("");
    }

    // Scene 2: Left & Right minimum turning companion circles around any pose
    const twinEl = $("scene-twin-svg");
    if (twinEl) {
      const cxCar = 180;
      const cyCar = 144;
      const rPx = 54;
      twinEl.innerHTML = [
        `<rect x="14" y="14" width="332" height="222" rx="12" fill="#fbfdff" />`,
        // Normal radius lines left & right
        line(cxCar - rPx, cyCar, cxCar + rPx, cyCar, "measure-line", `stroke="${C.muted}"`),
        circleWithSense(cxCar - rPx, cyCar, rPx, "L", "左贴身圆", "左打满·逆时针"),
        circleWithSense(cxCar + rPx, cyCar, rPx, "R", "右贴身圆", "右打满·顺时针"),
        carPoseSvg(cxCar, cyCar, 90, C.ink, 24, 13),
        svgText(cxCar - rPx / 2, cyCar - 20, "半径 R", {
          cls: "point-label",
          fill: C.teal,
          size: "9.2",
        }),
        svgText(cxCar + rPx / 2, cyCar - 20, "半径 R", {
          cls: "point-label",
          fill: C.blue,
          size: "9.2",
        }),
        svgText(180, 34, "车头左右垂直 90° 各量半径 R，悬着两颗极限圆", {
          cls: "chart-note",
          fill: C.teal,
        }),
        svgText(180, 224, "方向盘打到死区时，车身就紧贴这两颗圆周前进", {
          cls: "chart-soft",
          fill: C.inkSoft,
        }),
      ].join("");
    }

    // Scene 3: Tight minimum circle + straight vs wide gentle arc
    const trackEl = $("scene-track-svg");
    if (trackEl) {
      const tightArc = arcPathWorldDeg(126, 160, 48, 180, 90, false, 28);
      const wideArc = `M 78 160 Q 88 58 292 112`;
      trackEl.innerHTML = [
        `<rect x="14" y="14" width="332" height="222" rx="12" fill="#fbfdff" />`,
        `<circle cx="126" cy="160" r="48" fill="rgba(15,118,110,0.06)" stroke="${C.teal}" stroke-width="1.3" stroke-dasharray="4 3" />`,
        `<path d="${wideArc}" fill="none" stroke="${C.orange}" stroke-width="2.3" stroke-dasharray="5 4" />`,
        `<path d="${tightArc}" fill="none" stroke="${C.blue}" stroke-width="3.5" />`,
        `<line x1="126" y1="112" x2="292" y2="112" stroke="${C.amber}" stroke-width="3.5" />`,
        carPoseSvg(78, 160, 90, C.ink, 22, 12),
        carPoseSvg(292, 112, 0, C.green, 22, 12),
        svgText(196, 68, "半打方向盘绕缓圆：白白多绕弯！", {
          cls: "point-label",
          fill: C.orange,
          size: "9.5",
        }),
        svgText(214, 132, "打满最内圈 + 立刻回正走直线 ★", {
          cls: "point-label",
          fill: C.teal,
          size: "9.5",
        }),
        svgText(180, 34, "田径场最内道铁律：转同样角度，最小半径最省弧长", {
          cls: "chart-note",
          fill: C.teal,
        }),
        svgText(180, 226, "最短路只需三种积木：左满舵圆弧、直行直线、右满舵圆弧", {
          cls: "chart-soft",
          fill: C.inkSoft,
        }),
      ].join("");
    }
  }

  /* ---------- Step 2: Belt Bitangents (Outer Always Exists vs Inner Disappears When D < 2R) ---------- */

  let curBeltMode = "far_4";

  function renderBeltDemo() {
    const svgEl = $("belt-svg");
    const readoutEl = $("belt-readout");
    const captionEl = $("belt-caption");
    if (!svgEl || !readoutEl || !captionEl) return;

    let out = `<rect x="14" y="14" width="592" height="282" rx="14" fill="#ffffff" stroke="#e2ecf5" />`;
    const px = 34;
    const py = 50;
    const pw = 552;
    const ph = 226;
    out += `<rect x="${px}" y="${py}" width="${pw}" height="${ph}" rx="11" fill="#fbfdff" stroke="#dde7f2" />`;

    const r = 64; // represents teaching R = 2.0 m (32 px per meter)

    if (curBeltMode === "far_4") {
      // Center distance D = 7.0 m => 224 px; c1 = (198, 166), c2 = (422, 166)
      const c1 = { x: 198, y: 166 };
      const c2 = { x: 422, y: 166 };
      const D = c2.x - c1.x; // 224 px (7.0 m > 4.0 m)
      // Cross inner tangent from right-sense c1 (CW, top going right) to left-sense c2 (CCW, bottom going right)
      // Wait: if c1 is CW (R), at angle alpha from +X, tangent of CW is (sin alpha, cos alpha) in world.
      // Let's compute exact internal tangent from c1 (R: CW) to c2 (L: CCW):
      // Normal angle gamma from c1 to c2: cos(gamma) = 2r / D!
      const gamma = Math.acos((2 * r) / D); // in radians, ~ 0.962 rad
      // Top-right of c1 at screen (c1.x + r cos gamma, c1.y - r sin gamma), tangent goes down-right to bottom-left of c2 (c2.x - r cos gamma, c2.y + r sin gamma)!
      const t1 = {
        x: c1.x + r * Math.cos(gamma),
        y: c1.y - r * Math.sin(gamma),
      };
      const t2 = {
        x: c2.x - r * Math.cos(gamma),
        y: c2.y + r * Math.sin(gamma),
      };

      out += circleWithSense(c1.x, c1.y, r, "R", "起点右圆 (顺时针)", "半径 R = 2m");
      out += circleWithSense(c2.x, c2.y, r, "L", "终点左圆 (逆时针)", "半径 R = 2m");

      // Faint outer parallel reference belt on top (showing outer tangent location)
      out += `<line x1="${c1.x}" y1="${c1.y - r}" x2="${c2.x}" y2="${c2.y - r}" stroke="rgba(15,118,110,0.35)" stroke-width="2" stroke-dasharray="5 4" />`;
      out += svgText((c1.x + c2.x) / 2, c1.y - r - 10, "同侧外公切线位置（平行拉直）", {
        cls: "chart-soft",
        fill: C.teal,
      });

      // Bold cross internal tangent belt (R -> S -> L)
      out += `<path d="${arcPathWorldDeg(c1.x, c1.y, r, 145, (gamma * 180) / Math.PI, false, 20)}" fill="none" stroke="${C.blue}" stroke-width="3.6" />`;
      out += arrowSvg(t1.x, t1.y, t2.x, t2.y, C.amber, 3.4);
      out += `<path d="${arcPathWorldDeg(c2.x, c2.y, r, 180 + (gamma * 180) / Math.PI, 325, true, 20)}" fill="none" stroke="${C.teal}" stroke-width="3.6" />`;

      out += `<circle cx="${t1.x.toFixed(1)}" cy="${t1.y.toFixed(1)}" r="4.2" fill="#fff" stroke="${C.blue}" stroke-width="2" />`;
      out += `<circle cx="${t2.x.toFixed(1)}" cy="${t2.y.toFixed(1)}" r="4.2" fill="#fff" stroke="${C.teal}" stroke-width="2" />`;

      out += line(c1.x, c1.y + r + 22, c2.x, c2.y + r + 22, "measure-line", `stroke="${C.inkSoft}"`);
      out += svgText((c1.x + c2.x) / 2, c1.y + r + 38, "圆心距 7.0m ≥ 两倍半径 4.0m（夹缝宽敞，交叉皮带顺畅穿过！）", {
        cls: "point-label",
        fill: C.green,
        size: "9.8",
      });
      out += svgText(
        310,
        34,
        "远距宽敞现场：两圆互不重叠，外侧平行切线与穿缝交叉内切线全部畅通！",
        { cls: "chart-note", fill: C.teal }
      );

      readoutEl.innerHTML = `
        <div class="readout-item"><span>单圆最小半径 R</span><strong>2.0 米（两倍半径 = 4.0 米）</strong></div>
        <div class="readout-item"><span>当前两圆中心距</span><strong>7.0 米（大于 4.0 米，互不相交）</strong></div>
        <div class="readout-item"><span>穿缝交叉内切线</span><strong>畅通有解（斜穿夹缝顺滑交接）</strong></div>
        <div class="readout-item"><span>外侧平行外切线</span><strong>畅通有解（4 种切线桥全部可选）</strong></div>`;
      captionEl.textContent =
        "当起点圆和终点圆隔开超过两倍半径时，就像两只隔开很远的滑轮，不管平行拉外带还是交叉穿内带都顺畅无阻。";
    } else if (curBeltMode === "close_overlap") {
      // Center distance D = 3.0 m < 4.0 m => 96 px! Circles overlap!
      const c1 = { x: 262, y: 164 };
      const c2 = { x: 358, y: 164 };
      // Highlight lens overlap using clipPath
      out += `
        <defs>
          <clipPath id="overlap-clip">
            <circle cx="${c1.x}" cy="${c1.y}" r="${r}" />
          </clipPath>
        </defs>
        <circle cx="${c2.x}" cy="${c2.y}" r="${r}" clip-path="url(#overlap-clip)" fill="rgba(220,38,38,0.22)" />`;

      out += circleWithSense(c1.x, c1.y, r, "R", "", "", 0.9);
      out += circleWithSense(c2.x, c2.y, r, "L", "", "", 0.9);

      out += svgText(c1.x - 52, c1.y - 4, "起点右圆", {
        cls: "point-label",
        anchor: "end",
        fill: C.blue,
        size: "9.8",
      });
      out += svgText(c1.x - 52, c1.y + 12, "(顺时针)", {
        cls: "chart-soft",
        anchor: "end",
        fill: C.blue,
      });
      out += svgText(c2.x + 52, c2.y - 4, "终点左圆", {
        cls: "point-label",
        anchor: "start",
        fill: C.teal,
        size: "9.8",
      });
      out += svgText(c2.x + 52, c2.y + 12, "(逆时针)", {
        cls: "chart-soft",
        anchor: "start",
        fill: C.teal,
      });

      // Red X in the overlapping lens
      const midX = (c1.x + c2.x) / 2;
      out += `<line x1="${midX - 9}" y1="${c1.y - 9}" x2="${midX + 9}" y2="${c1.y + 9}" stroke="${C.red}" stroke-width="3" stroke-linecap="round" />`;
      out += `<line x1="${midX + 9}" y1="${c1.y - 9}" x2="${midX - 9}" y2="${c1.y + 9}" stroke="${C.red}" stroke-width="3" stroke-linecap="round" />`;

      out += svgText(midX, c1.y - r - 14, "两圆肚子叠在一起，中间夹缝彻底消失！", {
        cls: "point-label",
        fill: C.red,
        size: "10",
      });
      out += line(c1.x, c1.y + r + 22, c2.x, c2.y + r + 22, "measure-line", `stroke="${C.red}"`);
      out += svgText(midX, c1.y + r + 40, "圆心距 3.0m < 两倍半径 4.0m ⇒ 勾股平方变负数，交叉内切线无解！", {
        cls: "point-label",
        fill: C.red,
        size: "9.8",
      });
      out += svgText(
        310,
        34,
        "近距叠肚子死区：异侧两圆相交重叠时，绝不可能画出同时顺向相切的交叉内切线！",
        { cls: "chart-note", fill: C.red }
      );

      readoutEl.innerHTML = `
        <div class="readout-item"><span>单圆最小半径 R</span><strong>2.0 米（两倍半径 = 4.0 米）</strong></div>
        <div class="readout-item"><span>当前异侧圆心距</span><strong>3.0 米（小于 4.0 米，相交重叠！）</strong></div>
        <div class="readout-item"><span>穿缝交叉内切线</span><strong>彻底消失（无实数切线，直接淘汰！）</strong></div>
        <div class="readout-item"><span>怎么办？</span><strong>点右侧按钮 ③ 看同侧外公切线！</strong></div>`;
      captionEl.textContent =
        "这就是第 18 课第 3 章里交叉内切走法突然报错轮空的全部物理真相——两只滑轮叠在一起，交叉皮带根本穿不过去！";
    } else {
      // Same close distance D = 3.0 m (96 px), but SAME rotation sense (L -> S -> L), outer parallel tangent on bottom/top works effortlessly!
      const c1 = { x: 262, y: 164 };
      const c2 = { x: 358, y: 164 };
      out += circleWithSense(c1.x, c1.y, r, "L", "", "", 0.88);
      out += circleWithSense(c2.x, c2.y, r, "L", "", "", 0.88);

      out += svgText(c1.x - 52, c1.y - 4, "起点左圆", {
        cls: "point-label",
        anchor: "end",
        fill: C.teal,
        size: "9.8",
      });
      out += svgText(c1.x - 52, c1.y + 12, "(逆时针)", {
        cls: "chart-soft",
        anchor: "end",
        fill: C.teal,
      });
      out += svgText(c2.x + 52, c2.y - 4, "终点左圆", {
        cls: "point-label",
        anchor: "start",
        fill: C.teal,
        size: "9.8",
      });
      out += svgText(c2.x + 52, c2.y + 12, "(逆时针)", {
        cls: "chart-soft",
        anchor: "start",
        fill: C.teal,
      });

      // CCW in world: bottom of circle (angle 270 deg) moves RIGHT (+X)!
      // Start at left of c1 (165 deg), go CCW to bottom (270 deg), straight right to bottom of c2 (270 deg), go CCW to right of c2 (25 deg)!
      out += `<path d="${arcPathWorldDeg(c1.x, c1.y, r, 155, 270, true, 22)}" fill="none" stroke="${C.teal}" stroke-width="3.6" />`;
      out += arrowSvg(c1.x, c1.y + r, c2.x, c2.y + r, C.amber, 3.6);
      out += `<path d="${arcPathWorldDeg(c2.x, c2.y, r, 270, 385, true, 22)}" fill="none" stroke="${C.teal}" stroke-width="3.6" />`;

      out += `<circle cx="${c1.x}" cy="${c1.y + r}" r="4.2" fill="#fff" stroke="${C.teal}" stroke-width="2" />`;
      out += `<circle cx="${c2.x}" cy="${c2.y + r}" r="4.2" fill="#fff" stroke="${C.teal}" stroke-width="2" />`;

      out += svgText((c1.x + c2.x) / 2, c1.y - r - 14, "同向旋转两圆半径相抵：哪怕叠在一起，外侧平行带永远拉得通！", {
        cls: "point-label",
        fill: C.green,
        size: "9.8",
      });
      out += svgText((c1.x + c2.x) / 2, c1.y + r + 32, "左圆弧 → 外公切直线 (3.0m) → 左圆弧 ★ 永远保底有解！", {
        cls: "point-label",
        fill: C.teal,
        size: "9.8",
      });
      out += svgText(
        310,
        34,
        "同侧外公切保底定理：左接左、右接右走外缘平行切线，任意距离都百分之百存在！",
        { cls: "chart-note", fill: C.teal }
      );

      readoutEl.innerHTML = `
        <div class="readout-item"><span>当前同侧圆心距</span><strong>同样仅 3.0 米（两圆相交重叠）</strong></div>
        <div class="readout-item"><span>外公切直线长度</span><strong>恰好等于圆心距 3.0 米（永不为负！）</strong></div>
        <div class="readout-item"><span>为什么不怕重叠</span><strong>同侧切线绕在外缘，不穿中间夹缝</strong></div>
        <div class="readout-item"><span>全局保底意义</span><strong>保证任意起止车姿至少有 2 条可行路！</strong></div>`;
      captionEl.textContent =
        "正因为“左—直—左”和“右—直—右”永远有解，这套几何规划器面对任何起止位置和朝向都绝不会空手而归！";
    }

    svgEl.innerHTML = out;
    document.querySelectorAll("[data-belt]").forEach((btn) => {
      btn.classList.toggle("is-active", btn.dataset.belt === curBeltMode);
    });
  }

  /* ---------- Step 3: Three-Circle Kissing (Reflex Arc > 180 deg & D <= 4R Span) ---------- */

  let curKissMode = "kiss_opt";

  function renderKissDemo() {
    const svgEl = $("kiss-svg");
    const readoutEl = $("kiss-readout");
    const captionEl = $("kiss-caption");
    if (!svgEl || !readoutEl || !captionEl) return;

    let out = `<rect x="14" y="14" width="592" height="287" rx="14" fill="#ffffff" stroke="#e2ecf5" />`;
    const px = 34;
    const py = 50;
    const pw = 552;
    const ph = 231;
    out += `<rect x="${px}" y="${py}" width="${pw}" height="${ph}" rx="11" fill="#fbfdff" stroke="#dde7f2" />`;

    if (curKissMode === "kiss_opt") {
      // Three circles of radius r = 46 px (teaching R = 2.0m => 23 px/m)
      // Start right circle C1 at (222, 126), Goal right circle C3 at (398, 126) => D = 176 px (~ 3.83r <= 4r = 184 px? Let's use D = 138 px = 3.0r = 6.0m <= 8.0m!)
      // With r = 46, D = 138 (3r): c1 = (241, 118), c3 = (379, 118).
      // Middle kissing circle C2 below: distance to C1 and C3 is 2r = 92!
      // dx = 69, dy = sqrt(92^2 - 69^2) = sqrt(8464 - 4761) = sqrt(3703) = 60.85!
      // c2 = (310, 118 + 60.85) = (310, 178.9)! Bottom of c2 is 178.9 + 46 = 224.9 (well inside py+ph = 281!).
      const r = 46;
      const c1 = { x: 241, y: 116 };
      const c3 = { x: 379, y: 116 };
      const c2 = { x: 310, y: 176.9 };
      // Angle from c2 to c1 in world coords (screen Y inverted):
      // dx1 = -69, dyWorld1 = +(176.9 - 116) = +60.85 => a21 = atan2(60.85, -69) * 180/pi = 138.6 deg
      // Angle from c2 to c3 in world coords: dx3 = +69, dyWorld3 = +60.85 => a23 = 41.4 deg
      // Reflex CCW arc on C2 goes from 138.6 deg -> 360+41.4 = 401.4 deg! Arc span = 262.8 deg (> 180 deg)!
      // Kissing points:
      const k1 = { x: (c1.x + c2.x) / 2, y: (c1.y + c2.y) / 2 };
      const k2 = { x: (c2.x + c3.x) / 2, y: (c2.y + c3.y) / 2 };

      out += circleWithSense(c1.x, c1.y, r, "R", "", "", 0.8);
      out += circleWithSense(c3.x, c3.y, r, "R", "", "", 0.8);
      out += circleWithSense(c2.x, c2.y, r, "L", "", "", 0.92);

      out += svgText(c1.x - 54, c1.y + 4, "起点右圆", {
        cls: "point-label",
        anchor: "end",
        fill: C.blue,
        size: "9.8",
      });
      out += svgText(c3.x + 54, c3.y + 4, "终点右圆", {
        cls: "point-label",
        anchor: "start",
        fill: C.blue,
        size: "9.8",
      });
      out += svgText(c2.x, c2.y + 22, "相吻中间左圆", {
        cls: "point-label",
        fill: C.teal,
        size: "9.6",
      });

      // 2R - 2R - D isosceles triangle
      out += `<polygon points="${c1.x},${c1.y} ${c2.x},${c2.y.toFixed(1)} ${c3.x},${c3.y}" fill="none" stroke="${C.purple}" stroke-width="1.6" stroke-dasharray="4 3" />`;
      out += svgText(310, c1.y - r - 8, "首尾圆心距 6.0m ≤ 4倍半径 (8.0m)", {
        cls: "chart-soft",
        fill: C.purple,
      });
      out += svgText((c1.x + c2.x) / 2 - 28, (c1.y + c2.y) / 2 + 8, "2R=4m", {
        cls: "chart-soft",
        fill: C.purple,
      });
      out += svgText((c2.x + c3.x) / 2 + 28, (c2.y + c3.y) / 2 + 8, "2R=4m", {
        cls: "chart-soft",
        fill: C.purple,
      });

      // R -> L (reflex > 180 deg!) -> R bold trajectory
      // On C1 (CW): from top-right (25 deg) CW down to kissing angle (-41.4 deg)
      out += `<path d="${arcPathWorldDeg(c1.x, c1.y, r, 25, -41.4, false, 18)}" fill="none" stroke="${C.blue}" stroke-width="3.8" />`;
      // On C2 (CCW): from 138.6 deg CCW around bottom to 401.4 deg (263 deg > 180 deg!)
      out += `<path d="${arcPathWorldDeg(c2.x, c2.y, r, 138.6, 401.4, true, 36)}" fill="none" stroke="${C.teal}" stroke-width="4.0" />`;
      // On C3 (CW): from 221.4 deg CW up-left to 155 deg
      out += `<path d="${arcPathWorldDeg(c3.x, c3.y, r, 221.4, 155, false, 18)}" fill="none" stroke="${C.blue}" stroke-width="3.8" />`;

      out += `<circle cx="${k1.x.toFixed(1)}" cy="${k1.y.toFixed(1)}" r="4.6" fill="${C.amber}" stroke="#fff" stroke-width="1.5" />`;
      out += `<circle cx="${k2.x.toFixed(1)}" cy="${k2.y.toFixed(1)}" r="4.6" fill="${C.amber}" stroke="#fff" stroke-width="1.5" />`;

      out += svgText(310, 244, "中间圆兜过半圈以上大优弧 (>180°)，两端无缝相切调头 ★", {
        cls: "point-label",
        fill: C.teal,
        size: "9.8",
      });
      out += svgText(
        310,
        34,
        "近距三圆相吻（右—左—右）：借中间反向圆同时外切两边，比绕外侧大圈省下一大截！",
        { cls: "chart-note", fill: C.teal }
      );

      readoutEl.innerHTML = `
        <div class="readout-item"><span>三圆半径 R</span><strong>均为 2.0 米（两边连心臂各 4.0 米）</strong></div>
        <div class="readout-item"><span>首尾圆心跨度</span><strong>6.0 米（不超过 8.0 米，稳稳搭上桥）</strong></div>
        <div class="readout-item"><span>中间圆贴合弧角</span><strong>约 263°（严格大于 180° 半圈铁律 ★）</strong></div>
        <div class="readout-item"><span>方向盘动作</span><strong>右打满 → 切点瞬间左打满 → 右打满</strong></div>`;
      captionEl.textContent =
        "在狭窄距离内急调头时，这招“三圆外切相吻”完全不走直线，靠三次满舵圆弧丝滑衔接击败所有拉直线方案！";
    } else if (curKissMode === "minor_trap") {
      // Show why a <180 deg minor arc is NEVER optimal: stretching a straight tangent S across cuts off the concave dip!
      const r = 46;
      const c1 = { x: 186, y: 150 };
      const c3 = { x: 434, y: 150 };
      const c2 = { x: 310, y: 204 }; // hypothetical shallow concave arc on top of c2 (< 180 deg)

      out += circleWithSense(c1.x, c1.y, r, "L", "起点圆", "", 0.78);
      out += circleWithSense(c3.x, c3.y, r, "L", "终点圆", "", 0.78);
      out += `<circle cx="${c2.x}" cy="${c2.y}" r="${r}" fill="rgba(220,38,38,0.05)" stroke="${C.red}" stroke-width="1.4" stroke-dasharray="4 3" />`;

      // Red dashed concave minor arc (< 180 deg) dipping up then down
      out += `<path d="M 186 196 Q 248 194 274 170 Q 310 144 346 170 Q 372 194 434 196" fill="none" stroke="${C.red}" stroke-width="2.6" stroke-dasharray="6 4" />`;
      // Bold green/amber straight outer tangent cutting straight across at y = 196!
      out += arrowSvg(186, 196, 434, 196, C.green, 3.8);

      out += svgText(310, 134, "✗ 不足 180° 的小凹弧：白白往里弯一截（甚至出现逆向尖点）！", {
        cls: "point-label",
        fill: C.red,
        size: "9.8",
      });
      out += svgText(310, 222, "✓ 直接拉紧外公切直线抄近道，一定严格更短！", {
        cls: "point-label",
        fill: C.green,
        size: "10",
      });
      out += svgText(
        310,
        34,
        "橡皮筋拉紧直觉：任何不足半圈 (<180°) 的中间过渡圆弧，都会被直切线直接淘汰！",
        { cls: "chart-note", fill: C.teal }
      );

      readoutEl.innerHTML = `
        <div class="readout-item"><span>假设中间弧 &lt; 180°</span><strong>轨迹向内凹陷绕弯，长度必定吃亏</strong></div>
        <div class="readout-item"><span>更短替代方案</span><strong>直接拉一条外公切直线段（圆—直—圆）</strong></div>
        <div class="readout-item"><span>几何结论</span><strong>最优三圆相吻的中间弧必在 180°~360° 之间</strong></div>
        <div class="readout-item"><span>计算红利</span><strong>不用纠结大小弧，只算大于 180° 那一段！</strong></div>`;
      captionEl.textContent =
        "把一根橡皮筋绷在圆外侧一拉就明白：小于半圈的凹弧根本挂不住橡皮筋，一松手就会弹直成公切直线！";
    } else {
      // Too far: center distance D = 9.5m > 4R (8.0m) => middle circle of radius R cannot touch both!
      const r = 40; // R = 2.0m => 20 px/m; 4R = 160 px (8.0m). Set c1 = 148, c3 = 472 => D = 324 px? Let's make r = 42 (21 px/m, 4R = 168 px), c1 = 176, c3 = 444 => D = 268 px (> 168 px, ~ 12.8m > 8m)
      const c1 = { x: 168, y: 156 };
      const c3 = { x: 452, y: 156 };
      const c2 = { x: 310, y: 156 };

      out += circleWithSense(c1.x, c1.y, r, "R", "起点圆 (R=2m)", "", 0.82);
      out += circleWithSense(c3.x, c3.y, r, "R", "终点圆 (R=2m)", "", 0.82);
      out += `<circle cx="${c2.x}" cy="${c2.y}" r="${r}" fill="rgba(220,38,38,0.06)" stroke="${C.red}" stroke-width="1.8" stroke-dasharray="5 4" />`;
      out += svgText(c2.x, c2.y + 4, "中间圆 (R=2m)", {
        cls: "point-label",
        fill: C.red,
        size: "9.5",
      });

      // Gap arrows on left and right of middle circle
      out += line(c1.x + r + 4, 156, c2.x - r - 4, 156, "measure-line", `stroke="${C.red}"`);
      out += line(c2.x + r + 4, 156, c3.x - r - 4, 156, "measure-line", `stroke="${C.red}"`);
      out += svgText((c1.x + r + c2.x - r) / 2, 142, "悬空够不着！", {
        cls: "point-label",
        fill: C.red,
        size: "9.2",
      });
      out += svgText((c2.x + r + c3.x - r) / 2, 142, "悬空够不着！", {
        cls: "point-label",
        fill: C.red,
        size: "9.2",
      });

      out += line(c1.x, 224, c3.x, 224, "measure-line", `stroke="${C.purple}"`);
      out += svgText(310, 244, "首尾圆心距 10.0m > 4倍半径极限 (8.0m) ⇒ 三圆相吻自动淘汰，交棒给切线桥！", {
        cls: "point-label",
        fill: C.purple,
        size: "9.6",
      });
      out += svgText(
        310,
        34,
        "4 倍半径跨度上限：隔得稍远时中间圆两头悬空，最短路百分百落在“圆—直—圆”里！",
        { cls: "chart-note", fill: C.red }
      );

      readoutEl.innerHTML = `
        <div class="readout-item"><span>两边折尺最大总长</span><strong>2R + 2R = 4 倍半径（8.0 米）</strong></div>
        <div class="readout-item"><span>当前首尾圆心距</span><strong>10.0 米（超出 8.0 米上限！）</strong></div>
        <div class="readout-item"><span>三圆相吻状态</span><strong>无几何交点（两头悬空，自动轮空）</strong></div>
        <div class="readout-item"><span>谁来接管</span><strong>4 种“圆弧—直线—圆弧”稳稳接管远途！</strong></div>`;
      captionEl.textContent =
        "所以在第 18 课远距离考题里，你会看到最后两项三圆相吻自动显示“超出 4 倍半径无相切解”，只剩 4 条切线桥同台竞技！";
    }

    svgEl.innerHTML = out;
    document.querySelectorAll("[data-kiss]").forEach((btn) => {
      btn.classList.toggle("is-active", btn.dataset.kiss === curKissMode);
    });
  }

  /* ---------- Step 4: Forward-Only Positive Angle & No-Reverse Racetrack Loop ---------- */

  function renderStep4Cards() {
    const fwdEl = $("cost-forward-svg");
    if (fwdEl) {
      const cx = 148;
      const cy = 118;
      const r = 56;
      // Car at bottom (270 deg) facing right (0 deg -> CCW L circle).
      // Target exit point is at 245 deg (just 25 deg behind!).
      // Backing up 25 deg is forbidden; must go forward CCW 335 deg!
      const posArc = arcPathWorldDeg(cx, cy, r, 270, 270 + 330, true, 40);
      const negArc = arcPathWorldDeg(cx, cy, r, 270, 242, false, 10);
      const pExit = {
        x: cx + r * Math.cos((242 * Math.PI) / 180),
        y: cy - r * Math.sin((242 * Math.PI) / 180),
      };
      fwdEl.innerHTML = [
        `<rect x="10" y="10" width="280" height="200" rx="10" fill="#fbfdff" />`,
        svgText(150, 28, "禁止倒车 = 圆周上只准顺着箭头正转", {
          cls: "chart-note",
          fill: C.teal,
        }),
        `<path d="${posArc}" fill="none" stroke="${C.teal}" stroke-width="3.4" />`,
        `<path d="${negArc}" fill="none" stroke="${C.red}" stroke-width="2.6" stroke-dasharray="4 3" />`,
        `<circle cx="${pExit.x.toFixed(1)}" cy="${pExit.y.toFixed(1)}" r="4.8" fill="${C.amber}" stroke="#fff" stroke-width="1.5" />`,
        carPoseSvg(cx, cy + r, 0, C.ink, 22, 12),
        svgText(cx - 64, cy + 40, "✗ 禁倒退 28°", {
          cls: "point-label",
          anchor: "end",
          fill: C.red,
          size: "9.2",
        }),
        svgText(cx + 58, cy - 34, "✓ 只能正转 332° ★", {
          cls: "point-label",
          anchor: "start",
          fill: C.teal,
          size: "9.2",
        }),
        svgText(150, 200, "把角度规整到 0°~360°，就是锁死单向前进", {
          cls: "chart-soft",
          fill: C.muted,
        }),
      ].join("");
    }

    const nudgeEl = $("cost-nudge-svg");
    if (nudgeEl) {
      // Start at (186, 158) facing right (0 deg), Goal at (130, 158) facing right (0 deg) -- just 2m behind!
      // R = 36 px (2m): left circles at (186, 122) and (130, 122).
      // LSL loop: semi-circle right from (186, 158) around (186, 122) to (186, 86), straight left to (130, 86), semi-circle left around (130, 122) to (130, 158)!
      const semi1 = arcPathWorldDeg(186, 122, 36, 270, 450, true, 24);
      const semi2 = arcPathWorldDeg(130, 122, 36, 90, 270, true, 24);
      nudgeEl.innerHTML = [
        `<rect x="10" y="10" width="280" height="200" rx="10" fill="#fbfdff" />`,
        svgText(150, 28, "目标就在正后方 2 米：无倒挡被迫兜大圈！", {
          cls: "chart-note",
          fill: C.orange,
        }),
        // Garage wall at y = 100
        `<rect x="24" y="42" width="252" height="56" fill="rgba(220,38,38,0.08)" />`,
        `<line x1="24" y1="98" x2="276" y2="98" stroke="${C.red}" stroke-width="1.6" stroke-dasharray="5 4" />`,
        svgText(32, 58, "窄巷侧墙（前向绕圈直接撞墙！）", {
          cls: "point-label",
          anchor: "start",
          fill: C.red,
          size: "9.2",
        }),
        `<path d="${semi1}" fill="none" stroke="${C.teal}" stroke-width="3.2" />`,
        `<line x1="186" y1="86" x2="130" y2="86" stroke="${C.amber}" stroke-width="3.2" />`,
        `<path d="${semi2}" fill="none" stroke="${C.teal}" stroke-width="3.2" />`,
        // Purple reverse arrow straight back 2m!
        arrowSvg(178, 174, 136, 174, C.purple, 2.6, "4 3"),
        carPoseSvg(186, 158, 0, C.ink, 20, 11),
        carPoseSvg(130, 158, 0, C.green, 20, 11),
        svgText(150, 196, "第 19 课解锁倒挡：直退 2 米即达！", {
          cls: "point-label",
          fill: C.purple,
          size: "9.5",
        }),
      ].join("");
    }
  }

  /* ---------- Events ---------- */

  function bindEvents() {
    document.addEventListener("click", (ev) => {
      const beltBtn = ev.target.closest("[data-belt]");
      if (beltBtn) {
        curBeltMode = beltBtn.dataset.belt;
        renderBeltDemo();
        return;
      }

      const kissBtn = ev.target.closest("[data-kiss]");
      if (kissBtn) {
        curKissMode = kissBtn.dataset.kiss;
        renderKissDemo();
        return;
      }

      const quizBtn = ev.target.closest("[data-quiz]");
      if (quizBtn) {
        const right = quizBtn.dataset.quiz === "right";
        document.querySelectorAll("[data-quiz]").forEach((b) => {
          b.classList.remove("is-correct", "is-wrong");
        });
        quizBtn.classList.add(right ? "is-correct" : "is-wrong");
        const fb = $("belt-quiz-feedback");
        if (fb) {
          fb.hidden = false;
          fb.className = `bridge-feedback ${right ? "is-correct" : "is-wrong"}`;
          fb.innerHTML = right
            ? "<strong>完全正确！</strong>交叉内切线必须穿过两圆夹缝，所以一旦异侧圆心距小于两倍半径（叠肚子）就会消失；而同侧旋转的外公切线走外缘平行线，无论靠得多近都稳稳存在！"
            : "<strong>点一下右图“③ 近距同侧外切”对比看看：</strong>同侧两圆半径一减刚好抵消，哪怕两圆叠在一起，外缘照样能拉出平行切线，只有穿夹缝的交叉内切线才会消失！";
        }
      }
    });
  }

  renderStep1Scenes();
  renderBeltDemo();
  renderKissDemo();
  renderStep4Cards();
  bindEvents();
})();
