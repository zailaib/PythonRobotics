/* Stanley lesson wireframe controller. All numeric facts & traces come from data.js. */
(() => {
  "use strict";

  const DATA = window.STANLEY_WIREFRAME;
  const DRAW = window.StanleyDraw;

  const CHAPTERS = [
    {
      short: "为什么看前轴",
      title: "为什么看前轴",
      question: "Pure Pursuit 用后轴量距离，为什么 Stanley 要改用前轴作为参考点？",
      hint: "注意转向轮装在前轴上：前轮转过 δ 角后，前轴中心下一瞬间的移动方向指向哪里？",
    },
    {
      short: "两个有符号误差",
      title: "两个误差，不是一种误差",
      question: "只看“前轴离路径多远”够吗？航向误差 θ_e 和横向误差 e 的正负号怎样判断？",
      hint: "按仓库约定，左打方向为正（+）、右打为负（−）。看姿态 D：前轴在路径右侧需要左拉，但车头已经朝左上偏过了切线。",
    },
    {
      short: "朝向项：先把车摆正",
      title: "朝向项：先把车摆正",
      question: "朝向项 θ_e = cyaw - yaw 把前轮指向了哪里？如果只用它或完全去掉它会怎样？",
      hint: "切到“缺项后果对照仿真”看红线：当车斜着冲到路径上 e = 0 时，如果没有 θ_e 把车头扳平，车会往哪走？",
    },
    {
      short: "横向项：拉回路径",
      title: "横向项：把前轴拉回路径",
      question: "横向项 θ_d = atan2(k · e, v) 为什么要把车速 v 放在分母里？提速时它变大还是变小？",
      hint: "看画布上的直角三角形：底边是前进速度 v，对边是期望横向靠近速度 k·e。底边变长时，夹角 θ_d 会怎样？",
    },
    {
      short: "两项叠加并闭环",
      title: "两项叠加并闭环",
      question: "θ_e 与 θ_d 叠加后怎样配合 ±30° 限幅在闭环中一步步把车引上弯道？",
      hint: "点击第二个书签“汇入中段（异号回正）”，对比蓝色 θ_e 与琥珀色 θ_d 的正负号。",
    },
    {
      short: "增益、速度与稳定性",
      title: "增益、速度与稳定性",
      question: "增益 k 越大就一定越好吗？提高增益或改变目标车速会触发什么边界现象？",
      hint: "同时看最下方的转向角 δ(x) 曲线：在 0.1 s 离散步长下，过大的 k/v 会让前轮每一步发生什么？",
    },
  ];

  const CHECKS = [
    {
      prompt: "在仓库 stanley_control.py 的 calc_target_index 中，搜索最近参考路径点使用的是哪个位置？",
      options: [
        "后轴坐标 (x, y)",
        "前轴坐标 (x + L·cos(yaw), y + L·sin(yaw))",
        "沿路径向前固定距离的前视点",
      ],
      answer: 1,
      explanation:
        "Stanley 围绕转向轮所在的前轴 (fx, fy) 搜索最近路径点并定义切线与横向误差，使前轮转角直接控制受控点的运动方向。",
      optionFeedback: {
        0: "State 中的 (x, y) 是后轴，源码先加 L·(cos yaw, sin yaw) 推算出前轴再找最近点。",
        2: "沿路径找前视点是 Pure Pursuit 的做法，Stanley 直接取前轴最近路径点。",
      },
    },
    {
      prompt: "按本仓库符号约定，车辆沿 +x 直道（cyaw = 0°）行驶，前轴位于路径上方左侧 1.2 m、车头水平朝右（yaw = 0°），此时 θ_e 和 e 分别是多少？",
      options: [
        "θ_e = 0°，e = +1.2 m",
        "θ_e = 0°，e = -1.2 m（前轴偏在左侧，需要右转负角回到路径）",
        "θ_e = -1.2°，e = 0 m",
      ],
      answer: 1,
      explanation:
        "车头与直道平行故 θ_e = 0°；前轴偏在车身左侧（路径在车右侧），与右侧法向量点积得到 e = -1.2 m，代入 atan2 得到负角（右转回路径）。",
      optionFeedback: {
        0: "在本仓库中 e > 0 表示前轴偏在车身右侧（需左转），偏在左侧时 e 为负。",
        2: "1.2 m 是横向位置偏差而非航向角偏差。",
      },
    },
    {
      prompt: "在某弯道最近点处，路径切线角为 cyaw = +22°，车辆当前航向角为 yaw = +10°。此时朝向项 θ_e 的贡献是多少？",
      options: [
        "+12°（向左补转 12°，让前轮先对齐 +22° 的弯道切线）",
        "-12°（向右转 12°）",
        "+32°（两角直接相加）",
      ],
      answer: 0,
      explanation:
        "θ_e = normalize_angle(cyaw - yaw) = 22° - 10° = +12°。当仅取 δ = +12° 时，前轮世界指向角恰好是 yaw + δ = 10° + 12° = +22° = cyaw。",
      optionFeedback: {
        1: "弯道切线比当前车头更偏左（22° > 10°），需要向左补正角而不是右转。",
        2: "朝向误差是目标切线角减去当前航向角，不是相加。",
      },
    },
    {
      prompt: "仓库 stanley_control.py 在 t = 0 静止起步（v = 0.0 m/s）且前轴存在偏差 e = +1.5 m 时，np.arctan2(k * e, state.v) 会怎样？",
      options: [
        "抛出除零异常导致程序崩溃",
        "安全返回 +90°（+π/2），随后在状态更新中被裁剪为最大转角 +30°",
        "返回 0°，直到车速大于 1 m/s 才工作",
      ],
      answer: 1,
      explanation:
        "atan2(y, 0.0) 对 y > 0 定义良好并返回 +π/2，避免了手动除法 (k·e)/v 的除零错误，再由 ±30° 机械限幅保证输出合法。",
      optionFeedback: {
        0: "使用二元 atan2(y, x) 而非 atan(y / x)，正是为了在 x = 0 时不触发除零。",
        2: "y > 0、x = 0 时 atan2 返回 +90° 而非 0°。",
      },
    },
    {
      prompt: "某一步测得朝向项 θ_e = +18.0°、横向项 θ_d = +21.0°，最大前轮转角 max_steer = 30.0°。实际执行的前轮转角 δ 是多少？",
      options: [
        "+39.0°",
        "+30.0°（两项相加为 +39.0°，受车辆物理转角上限裁剪为 +30.0°）",
        "+19.5°",
      ],
      answer: 1,
      explanation:
        "Stanley 将两项直接相加得到 +39.0°，随后在 State.update 中通过 clip 限制在 [-30°, +30°] 范围内，输出 +30.0°。",
      optionFeedback: {
        0: "未裁剪的 +39.0° 超出了车辆最大转向角限制。",
        2: "两项是叠加关系而非求平均。",
      },
    },
    {
      prompt: "为什么在实际离散周期控制中，不能把 Stanley 的横向增益 k 无限制调大？",
      options: [
        "k 变大后横向项 atan2(k·e, v) 会恒等于 0",
        "过大的 k（尤其低速 k/v 很大时）对微小偏差反应过激，在离散步长和限幅下会引发过冲与方向盘高频抖振",
        "k 变大会导致弯道严重向内切角",
      ],
      answer: 1,
      explanation:
        "当 k/v 过大时，极小的横向误差就会打出接近满舵的转角，一个 dt 步长跨过中心线后下一拍又反向猛打舵，形成剧烈抖振。",
      optionFeedback: {
        0: "k 越大（e ≠ 0 时），|atan2(k·e, v)| 越接近 90°，不会变成 0。",
        2: "弯道切角主要是过长前视距离的 Pure Pursuit 现象，不是高增益 Stanley 的特征。",
      },
    },
  ];

  const RULE_STEP_LABELS = [
    "算前轴 F 并找最近路径点",
    "算朝向项 θ_e = cyaw - yaw",
    "算横向项 θ_d = atan2(k·e, v)",
    "叠加限幅 δ 并更新车辆状态",
  ];

  const chapterStates = new Map();
  let currentChapter = null;
  let mode = "overview";

  const el = (id) => document.getElementById(id);
  const dom = {
    overviewView: el("overview-view"),
    lessonView: el("lesson-view"),
    modeTabs: Array.from(document.querySelectorAll(".mode-tab")),
    overviewOutline: el("overview-outline"),
    chapterList: el("chapter-list"),
    heroCanvas: el("hero-canvas"),
    sceneCanvas: el("scene-canvas"),
    lessonTitle: el("lesson-title"),
    chapterPosition: el("chapter-position"),
    ruleRail: el("rule-rail"),
    canvasKicker: el("canvas-kicker"),
    canvasTitle: el("canvas-title"),
    canvasCaption: el("canvas-caption"),
    legend: el("legend"),
    coachContent: el("coach-content"),
  };

  function newCheck() {
    return { choice: null, revealed: false };
  }

  function initialState(index) {
    const base = { hintOpen: false, check: newCheck() };
    switch (index) {
      case 0:
        return Object.assign(base, {
          poseKey: "curve_entry",
          answer: null,
          helpUsed: false,
        });
      case 1:
        return Object.assign(base, {
          poseKey: "opp_sign",
          answer: null,
          helpUsed: false,
        });
      case 2:
        return Object.assign(base, {
          viewMode: "decompose",
          answer: null,
          helpUsed: false,
        });
      case 3:
        return Object.assign(base, {
          k: 0.5,
          v: 2.0,
          prediction: null,
          helpUsed: false,
        });
      case 4:
        return Object.assign(base, {
          stepIndex: DATA.chapter5_closed_loop.bookmarks.damping,
          microPhase: 4,
          fullOverview: false,
          answer: null,
          helpUsed: false,
        });
      case 5:
        return Object.assign(base, {
          expGroup: "k",
          prediction: null,
          focusKey: "k_def",
          helpUsed: false,
        });
      default:
        return base;
    }
  }

  function getState(index) {
    if (!chapterStates.has(index)) {
      chapterStates.set(index, initialState(index));
    }
    return chapterStates.get(index);
  }

  function activeRuleIndex(chapterIndex, state) {
    if (chapterIndex === 0) return 0;
    if (chapterIndex === 2) return 1;
    if (chapterIndex === 3) return 2;
    if (chapterIndex === 4) return state.microPhase - 1;
    return null;
  }

  function signedDeg(val) {
    return `${val >= 0 ? "+" : ""}${val.toFixed(2)}°`;
  }

  function decompCardHtml(thetaE, thetaD, rawDelta, clippedDelta) {
    const isClipped = Math.abs(rawDelta - clippedDelta) > 0.05;
    return `
      <div class="decomp-card" aria-label="当前帧转向角分量分解">
        <div class="decomp-head">
          <p class="decomp-title">当前帧转向角分解</p>
          <span class="decomp-tag">对同一时刻 δ 的拆解，非另跑控制器</span>
        </div>
        <div class="decomp-equation">
          <div class="decomp-pill heading">
            <small>朝向项 θ_e</small>
            ${signedDeg(thetaE)}
          </div>
          <div class="decomp-pill crosstrack">
            <small>横向项 θ_d</small>
            ${signedDeg(thetaD)}
          </div>
          <div class="decomp-pill total">
            <small>${isClipped ? `合成 ${signedDeg(rawDelta)} → 限幅` : "合成输出 δ"}</small>
            ${signedDeg(clippedDelta)}
          </div>
        </div>
      </div>`;
  }

  /* ---------- Shared UI helpers ---------- */

  function buildNavigation() {
    dom.overviewOutline.innerHTML = CHAPTERS.map(
      (chapter, index) => `
        <li>
          <button class="roadmap-link" type="button" data-action="open-chapter" data-chapter="${index}">
            <span class="roadmap-number">${String(index + 1).padStart(2, "0")}</span>
            <span class="roadmap-text">
              <span class="roadmap-title">${chapter.title}</span>
              <span class="roadmap-question">${chapter.question}</span>
            </span>
          </button>
        </li>`
    ).join("");

    dom.chapterList.innerHTML = CHAPTERS.map(
      (chapter, index) => `
        <li>
          <button class="chapter-link" type="button" data-action="open-chapter" data-chapter="${index}">
            <span class="chapter-index">${String(index + 1).padStart(2, "0")}</span>
            <span>${chapter.short}</span>
          </button>
        </li>`
    ).join("");
  }

  function questionHtml(index) {
    return `
      <div class="panel-question">
        <p class="panel-kicker">本章问题</p>
        <h2>${CHAPTERS[index].question}</h2>
      </div>`;
  }

  function purposeBlock(text) {
    return `
      <section class="panel-block purpose-block">
        <p class="panel-label">本步目的</p>
        <p>${text}</p>
      </section>`;
  }

  function callout(kind, inner) {
    return `<div class="callout ${kind}" role="status">${inner}</div>`;
  }

  function whyBlock(inner) {
    return `
      <section class="why-block">
        <p class="why-label">为什么</p>
        <div class="why-body">${inner}</div>
      </section>`;
  }

  function deepDiveHtml(title, inner) {
    return `
      <details class="deep-dive">
        <summary>${title}</summary>
        <p>${inner}</p>
      </details>`;
  }

  function hintHtml(index, state) {
    const buttonText = state.hintOpen ? "收起提示" : "给一点提示";
    return `
      <div class="hint-row">
        <button class="text-button" type="button" data-action="toggle-hint" aria-expanded="${state.hintOpen}">${buttonText}</button>
      </div>
      ${
        state.hintOpen
          ? `<div class="hint-block"><strong>提示：</strong>${CHAPTERS[index].hint}</div>`
          : ""
      }`;
  }

  function checkHtml(index, state) {
    const check = CHECKS[index];
    const selected = state.check.choice;
    const revealed = state.check.revealed;
    const answer = check.answer;

    const options = check.options
      .map((label, optionIndex) => {
        let classes = "check-option";
        if (selected === optionIndex) {
          classes += optionIndex === answer ? " is-correct" : " is-wrong";
        } else if ((selected !== null || revealed) && optionIndex === answer) {
          classes += " is-correct";
        }
        return `<button class="${classes}" type="button" data-action="check-answer" data-choice="${optionIndex}" aria-pressed="${selected === optionIndex}">${label}</button>`;
      })
      .join("");

    let feedback = "";
    if (selected !== null) {
      if (selected === answer) {
        feedback = callout("correct", `<strong>对。</strong>${check.explanation}`);
      } else {
        feedback = callout("wrong", `<strong>再想想。</strong>${check.optionFeedback[selected]}`);
        if (revealed) {
          feedback += `<div class="check-feedback">${callout("neutral", check.explanation)}</div>`;
        }
      }
    } else if (revealed) {
      feedback = callout("neutral", check.explanation);
    }

    const canReveal = !revealed && selected !== answer;
    return `
      <section class="check-block">
        <div class="check-heading">
          <p class="panel-label">理解检查</p>
          <span class="check-status">不扣分，可重试</span>
        </div>
        <p class="check-prompt">${check.prompt}</p>
        <div class="check-options">${options}</div>
        <div class="check-feedback">${feedback}</div>
        ${
          canReveal
            ? `<div class="check-actions"><button class="button quiet small" type="button" data-action="check-reveal">先看解释</button></div>`
            : ""
        }
      </section>`;
  }

  function footerHtml(index) {
    const prevDisabled = index === 0;
    const nextDisabled = index === CHAPTERS.length - 1;
    return `
      <div class="chapter-footer">
        <button class="button ghost small" type="button" data-action="prev-chapter" ${prevDisabled ? "disabled" : ""}>← 上一章</button>
        <span class="spacer"></span>
        ${
          nextDisabled
            ? '<button class="button ghost small" type="button" disabled>已是最后一章</button>'
            : '<button class="button ghost small" type="button" data-action="next-chapter">下一章 →</button>'
        }
      </div>`;
  }

  function legendHtml(items) {
    return items
      .map((item) => `<span class="legend-item"><i class="legend-swatch ${item.swatch}"></i>${item.label}</span>`)
      .join("");
  }

  function setScene(meta) {
    dom.canvasKicker.textContent = meta.kicker;
    dom.canvasTitle.textContent = meta.title;
    dom.canvasCaption.textContent = meta.caption;
    dom.legend.innerHTML = legendHtml(meta.legend);
  }

  function ruleRailHtml(index, state) {
    const active = activeRuleIndex(index, state);
    const steps = RULE_STEP_LABELS.map((label, stepIndex) => {
      const isActive = active === stepIndex;
      return `
        <span class="rule-step ${isActive ? "is-active" : ""}" ${isActive ? 'aria-current="step"' : ""}>
          <span class="rule-step-number">${stepIndex + 1}</span>${label}
        </span>`;
    }).join("");
    return `<span class="rule-rail-title">控制主循环</span>${steps}`;
  }

  /* ---------- Chapter 1: Why the Front Axle ---------- */

  function renderChapter1(index, state) {
    const { ctx, width, height } = DRAW.prepareCanvas(dom.sceneCanvas);
    DRAW.drawChapter1(ctx, { x: 0, y: 0, w: width, h: height }, state);

    const poseItem = DATA.chapter1_poses.find((p) => p.key === state.poseKey) || DATA.chapter1_poses[1];
    setScene({
      kicker: "参考点选择 · L = 2.9 m",
      title: "前轴投影点与后轴投影点的差别",
      caption: "青色点 F 为前轴（转向轮中心），灰色点 R 为后轴；对比两者的最近路径点与切线。",
      legend: [
        { swatch: "swatch-front", label: "前轴 F" },
        { swatch: "swatch-rear", label: "后轴 R" },
        { swatch: "swatch-heading", label: "前轴最近点切线 cyaw" },
        { swatch: "swatch-steer", label: "前轴速度方向 yaw+δ" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock("切换三种典型位置，对比前轴与后轴在参考路径上的最近投影点及切线角，理解为什么要围绕前轴设计控制律。");
    html += `<p class="prompt">点击切换车辆所处路段，观察前轴投影点与后轴投影点的差异：</p>`;
    html += `
      <div class="preset-tabs three">
        ${DATA.chapter1_poses
          .map(
            (p) => `
            <button class="preset-tab ${state.poseKey === p.key ? "is-active" : ""}" type="button" data-action="ch1-pose" data-pose="${p.key}">
              <span class="preset-tab-title">${p.label}</span>
              <span class="preset-tab-sub">切线 ${p.front_cyaw_deg.toFixed(1)}°</span>
            </button>`
          )
          .join("")}
      </div>
      <div class="inspect-card">
        <p class="inspect-title">当前姿态：${poseItem.label}</p>
        <dl class="inspect-grid">
          <div><dt>后轴 R → 后轴投影切线</dt><dd>(${poseItem.state.x.toFixed(1)}, ${poseItem.state.y.toFixed(1)}) → ${poseItem.rear_cyaw_deg.toFixed(1)}°</dd></div>
          <div><dt>前轴 F → 前轴投影切线</dt><dd>(${poseItem.state.fx.toFixed(1)}, ${poseItem.state.fy.toFixed(1)}) → ${poseItem.front_cyaw_deg.toFixed(1)}°</dd></div>
          <div><dt>前轴横向误差 e</dt><dd>${poseItem.e >= 0 ? "+" : ""}${poseItem.e.toFixed(2)} m</dd></div>
          <div><dt>Stanley 输出转角 δ</dt><dd>${signedDeg(poseItem.delta_deg)}</dd></div>
        </dl>
      </div>`;

    const answered = state.answer !== null;
    html += `
      <section class="panel-block">
        <p class="panel-label">几何判断</p>
        <p class="prompt">当前轮打过转角 <code>δ</code> 时，前轴中心 <code>F</code> 的瞬时运动方向指向哪里？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.answer === "rear_dir" ? "is-wrong" : ""}" type="button" data-action="ch1-answer" data-value="rear_dir">只能沿着车身当前朝向 yaw 前进，和后轴一样</button>
          <button class="choice ${answered ? "is-correct" : ""}" type="button" data-action="ch1-answer" data-value="wheel_dir">直接沿着前轮指向的方向 yaw + δ 移动，没有后轴的滞后</button>
        </div>
      </section>`;

    if (!answered) {
      html += `<div class="hint-row"><button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button></div>`;
    } else {
      if (state.answer === "wheel_dir") {
        const msg =
          "前轮不侧滑意味着前轴中心只能顺着前轮滚动方向 <code>yaw + δ</code> 运动！因此改变 <code>δ</code> 就能<strong>立刻</strong>改变前轴靠近路径的速度方向，而且入弯时前轴比后轴早 <code>2.9 m</code> 感知弯道切线。";
        html += state.helpUsed
          ? callout("neutral", `<strong>前轴直联前轮方向。</strong>${msg}`)
          : callout("correct", `<strong>对。</strong>${msg}`);
      } else {
        html += callout("wrong", "<strong>那是后轴！</strong>后轮不能转向，所以后轴只能沿 <code>yaw</code> 走；而前轮转了 <code>δ</code>，前轴瞬时速度就指向 <code>yaw + δ</code>。");
      }
      html += whyBlock(
        "<p>Pure Pursuit 以后轴为基准，因为后轴不能直接变向，才不得不往前看 <code>Ld</code> 找前视点留提前量；Stanley 直接把测量基准挪到转向轮所在的<strong>前轴</strong>，方向盘转多少度，前轴运动方向就同步转多少度，因此只需盯紧前轴脚下的最近路径点即可。</p>"
      );
      html += deepDiveHtml(
        "再深入一点：两行求导验证前轴速度方向",
        "对 <code>fx = x + L·cos(yaw), fy = y + L·sin(yaw)</code> 求导并代入 <code>d(yaw)/dt = (v/L)·tan(δ)</code>，可得 <code>dfx/dt = v·cos(yaw) - v·sin(yaw)·tan(δ) = (v/cos δ)·cos(yaw + δ)</code>，同理 <code>dfy/dt = (v/cos δ)·sin(yaw + δ)</code>——前轴速度严格指向 <code>yaw + δ</code>。"
      );
      html += checkHtml(index, state);
    }

    html += hintHtml(index, state);
    html += footerHtml(index);
    dom.coachContent.innerHTML = html;
  }

  /* ---------- Chapter 2: Two Signed Errors ---------- */

  function renderChapter2(index, state) {
    const { ctx, width, height } = DRAW.prepareCanvas(dom.sceneCanvas);
    DRAW.drawChapter2(ctx, { x: 0, y: 0, w: width, h: height }, state);

    const item = DATA.chapter2_poses.find((p) => p.key === state.poseKey) || DATA.chapter2_poses[3];
    setScene({
      kicker: "双误差与符号约定",
      title: "航向误差 θ_e 与前轴横向误差 e",
      caption: "蓝色虚线箭头为路径切线 cyaw，青色箭头为车头 yaw，橙色有向线段为横向误差 e。",
      legend: [
        { swatch: "swatch-heading", label: "切线方向 / 航向误差 θ_e" },
        { swatch: "swatch-crosstrack", label: "有向横向误差 e" },
        { swatch: "swatch-front", label: "前轴 F 与车头朝向" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock("切换四种典型车姿，辨认航向误差 θ_e 与横向误差 e 的符号，理解两转向分量何时同号叠加、何时异号相抵。");
    html += callout(
      "neutral",
      "<strong>仓库正负号约定（统一以左打方向为正 +）：</strong><br>• <code>θ_e = cyaw - yaw &gt; 0</code>：路径切线在车头左侧，需左转摆正；<br>• <code>e &gt; 0</code>：前轴偏在车身右侧（路径在车左侧），需左转拉近。"
    );

    html += `
      <div class="preset-tabs">
        ${DATA.chapter2_poses
          .map(
            (p) => `
            <button class="preset-tab ${state.poseKey === p.key ? "is-active" : ""}" type="button" data-action="ch2-pose" data-pose="${p.key}">
              <span class="preset-tab-title">${p.label}</span>
              <span class="preset-tab-sub">e=${p.e >= 0 ? "+" : ""}${p.e.toFixed(1)}m · θ_e=${signedDeg(p.theta_e_deg)}</span>
            </button>`
          )
          .join("")}
      </div>`;

    html += decompCardHtml(item.theta_e_deg, item.theta_d_deg, item.raw_delta_deg, item.delta_deg);

    const poseD = DATA.chapter2_poses.find((p) => p.key === "opp_sign") || DATA.chapter2_poses[3];
    const answered = state.answer !== null;
    html += `
      <section class="panel-block">
        <p class="panel-label">符号判断</p>
        <p class="prompt">看<strong>姿态 D（偏右但已斜切入路）</strong>：前轴仍在直道下方右侧（<code>fy = ${poseD.state.fy.toFixed(2)} m</code>，法向投影误差 <code>e = +${poseD.e.toFixed(2)} m</code>），但车头已朝左上抬起 <code>+${poseD.state.yaw_deg.toFixed(0)}°</code>。此时两个转向分量的符号关系怎样？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.answer === "same" ? "is-wrong" : ""}" type="button" data-action="ch2-answer" data-value="same">两项同为正（+），一起猛往左打加速冲过路径</button>
          <button class="choice ${answered ? "is-correct" : ""}" type="button" data-action="ch2-answer" data-value="opposite">符号相反：横向项 θ_d &gt; 0 往左拉近，朝向项 θ_e &lt; 0 往右收，提前防止冲穿路径</button>
        </div>
      </section>`;

    if (!answered) {
      html += `<div class="hint-row"><button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button></div>`;
    } else {
      if (state.answer === "opposite") {
        const msg =
          `姿态 D 中 <code>θ_d = ${signedDeg(poseD.theta_d_deg)}</code>（还没到线，继续往左拉），而 <code>θ_e = ${signedDeg(poseD.theta_e_deg)}</code>（车头斜得太猛了，往右扳平），合成 <code>δ = ${signedDeg(poseD.delta_deg)}</code> 柔和收住车头！`;
        html += state.helpUsed
          ? callout("neutral", `<strong>一正一负自动阻尼。</strong>${msg}`)
          : callout("correct", `<strong>对！</strong>${msg}`);
      } else {
        html += callout("wrong", "<strong>看上方分解卡片（切到姿态 D）：</strong>车头 <code>+20°</code> 超过了水平切线 <code>0°</code>，因此 <code>θ_e = 0° - 20° = -20°</code> 为负，与正的 <code>θ_d</code> 符号相反。");
      }
      html += whyBlock(
        "<p>车辆状态有“位置”和“朝向”两个自由度：姿态 A 位置偏但方向正，姿态 B 位置正但方向歪——单靠任何一种误差都无法区分全部情况。把两个带符号误差拆开测量，才能做到远处同号猛拉、近处异号稳收。</p>"
      );
      html += checkHtml(index, state);
    }

    html += hintHtml(index, state);
    html += footerHtml(index);
    dom.coachContent.innerHTML = html;
  }

  /* ---------- Chapter 3: Heading Term ---------- */

  function renderChapter3(index, state) {
    const { ctx, width, height } = DRAW.prepareCanvas(dom.sceneCanvas);
    DRAW.drawChapter3(ctx, { x: 0, y: 0, w: width, h: height }, state);

    const isDecomp = state.viewMode === "decompose";
    setScene({
      kicker: isDecomp ? "当前帧转向角分量分解" : "独立受控仿真对照",
      title: isDecomp ? "朝向项 θ_e = cyaw - yaw：让前轮平行于切线" : "缺项后果对照：只用 θ_e vs 只用 θ_d vs 完整两项",
      caption: isDecomp
        ? "此处单独高亮当前帧 θ_e 分量的几何指向，并非另跑控制器。"
        : "同一初始偏离状态（y0=-2.0m, yaw0=-15°）下分别运行三种控制律的真实轨迹。",
      legend: isDecomp
        ? [
            { swatch: "swatch-heading", label: "路径切线 cyaw 与前轮平行方向" },
            { swatch: "swatch-front", label: "前轴 F" },
          ]
        : [
            { swatch: "swatch-heading", label: "只用朝向项 (δ = θ_e)" },
            { swatch: "swatch-danger", label: "只用横向项 (δ = θ_d)" },
            { swatch: "swatch-traj", label: "完整 Stanley (θ_e + θ_d)" },
          ],
    });

    let html = questionHtml(index);
    html += purposeBlock("先看单帧几何分解中 θ_e 如何把前轮摆平到切线方向，再切换到对照仿真观察缺掉任一项时的失效行为。");
    html += `
      <div class="preset-tabs">
        <button class="preset-tab ${isDecomp ? "is-active" : ""}" type="button" data-action="ch3-mode" data-mode="decompose">
          <span class="preset-tab-title">视角一：瞬时分量分解</span>
          <span class="preset-tab-sub">前轮指向 yaw + θ_e = cyaw</span>
        </button>
        <button class="preset-tab is-warn ${!isDecomp ? "is-active" : ""}" type="button" data-action="ch3-mode" data-mode="ablation">
          <span class="preset-tab-title">视角二：缺项仿真对照</span>
          <span class="preset-tab-sub">对比只用单项的真实轨迹</span>
        </button>
      </div>`;

    if (isDecomp) {
      const sp = DATA.chapter3_heading.static_pose;
      html += callout(
        "neutral",
        `<strong>瞬时几何恒等式：</strong>当前车身朝向 <code>yaw = +${sp.state.yaw_deg.toFixed(1)}°</code>，最近点弯道切线为 <code>cyaw = +${sp.cyaw_deg.toFixed(1)}°</code>。取朝向分量 <code>θ_e = +${sp.theta_e_deg.toFixed(1)}°</code> 时，前轮世界指向角恰好等于 <code>yaw + θ_e = +${sp.cyaw_deg.toFixed(1)}°</code>——<strong>直接平行于路径切线</strong>！（请再切到“视角二”看缺项轨迹。）`
      );
    } else {
      html += callout(
        "neutral",
        "<strong>三条真实仿真轨迹对比：</strong>蓝色虚线只用 <code>θ_e</code>，车很快走平但一直偏在下方回不到路上；红线只用 <code>θ_d</code>，冲上路径后来回大幅振荡；青色实线两项合用，平稳收敛紧贴弯道。"
      );
    }

    const answered = state.answer !== null;
    html += `
      <section class="panel-block">
        <p class="panel-label">原因判断</p>
        <p class="prompt">在“视角二”中，为什么只修正横向位置（红线 <code>δ = θ_d</code>，去掉 <code>θ_e</code>）会导致车辆反复穿过路径振荡？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.answer === "zero_v" ? "is-wrong" : ""}" type="button" data-action="ch3-answer" data-value="zero_v">因为没有 θ_e 时车速会变成 0</button>
          <button class="choice ${answered ? "is-correct" : ""}" type="button" data-action="ch3-answer" data-value="no_damping">前轴到达路径 e = 0 的瞬间 θ_d = 0，但车身朝向仍是斜的，没有 θ_e 提前把车头扳平就会直接冲穿到另一侧</button>
        </div>
      </section>`;

    if (!answered) {
      html += `<div class="hint-row"><button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button></div>`;
    } else {
      if (state.answer === "no_damping") {
        const msg =
          "只看横向距离就像弹簧没有阻尼器：压线瞬间虽然距离误差归零，但车身还带着斜交角速度冲向对面；加上朝向项 <code>θ_e</code> 才能在接近路径时提前把前轮扳回切线方向。";
        html += state.helpUsed
          ? callout("neutral", `<strong>朝向项提供关键阻尼与切线前馈。</strong>${msg}`)
          : callout("correct", `<strong>对！</strong>${msg}`);
      } else {
        html += callout("wrong", "<strong>车速由独立比例控制器维持。</strong>振荡的原因是压线瞬间 <code>e = 0</code> 时车头还是歪的，惯性继续斜穿路径。");
      }
      html += whyBlock(
        "<p>两项各司其职：只靠 <code>θ_e</code> 只能保证“走得平行”，消除不了已有横向距离；只靠 <code>θ_d</code> 只顾“往线上冲”，管不住冲上去时的歪斜车头。只有两项联手，才能既拉回路径又不超调。</p>"
      );
      html += checkHtml(index, state);
    }

    html += hintHtml(index, state);
    html += footerHtml(index);
    dom.coachContent.innerHTML = html;
  }

  /* ---------- Chapter 4: Cross-Track Term ---------- */

  function renderChapter4(index, state) {
    const { ctx, width, height } = DRAW.prepareCanvas(dom.sceneCanvas);
    DRAW.drawChapter4(ctx, { x: 0, y: 0, w: width, h: height }, state);

    const ch4 = DATA.chapter4_crosstrack;
    const rec =
      ch4.records.find((r) => Math.abs(r.k - state.k) < 1e-6 && Math.abs(r.v - state.v) < 1e-3) ||
      ch4.records[5];

    setScene({
      kicker: "横向纠正几何 · θ_e = 0°",
      title: "直角三角形看懂 θ_d = atan2(k·e, v)",
      caption: "车头已平行直道（θ_e = 0°），前轴固定偏右 e = +1.50 m；对比直角边 v 与 k·e。",
      legend: [
        { swatch: "swatch-crosstrack", label: "横向误差 e 与期望横向速度 k·e" },
        { swatch: "swatch-steer", label: "横向纠正偏角 θ_d" },
        { swatch: "swatch-front", label: "前轴 F" },
      ],
    });

    const answered = state.prediction !== null;
    let html = questionHtml(index);
    html += purposeBlock("固定横向误差 e = +1.50 m 与车头平行状态，先预测车速升高后 θ_d 的变化，再检验增益 k 与零速边界。");

    html += `
      <div class="formula-box">
        θ_d = atan2(k · e, v) = atan2(${state.k.toFixed(1)} × 1.50, ${rec.v.toFixed(2)}) = +${rec.theta_d_deg.toFixed(2)}°${rec.clipped ? " → 限幅 +30.00°" : ""}
      </div>`;

    html += `
      <section class="panel-block">
        <p class="panel-label">先预测再揭示</p>
        <p class="prompt">保持 <code>e = +1.50 m</code> 和默认 <code>k = 0.5</code> 不变：低速 <code>v = 2.0 m/s</code> 时 <code>θ_d = +20.56°</code>。若车速升高到仓库默认 <code>v = 8.33 m/s（30 km/h）</code>，<code>θ_d</code> 会怎样变化？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.prediction === "larger" ? "is-wrong" : ""}" type="button" data-action="ch4-predict" data-value="larger">变得更大，因为车速越快越需要打大方向盘</button>
          <button class="choice ${answered ? "is-correct" : ""}" type="button" data-action="ch4-predict" data-value="smaller">明显变小（降为 +5.14°），因为高速下小转角即可产生同样的横向靠近速度</button>
          <button class="choice ${state.prediction === "same" ? "is-wrong" : ""}" type="button" data-action="ch4-predict" data-value="same">保持 +20.56° 不变，同一误差总对应同一转角</button>
        </div>
      </section>`;

    if (!answered) {
      html += `<div class="hint-row"><button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button></div>`;
    } else {
      if (state.prediction === "smaller") {
        const msg =
          "<code>v</code> 从 <code>2.0 m/s</code> 升至 <code>8.33 m/s</code> 时，三角形底边拉长了 4 倍多，斜边夹角 <code>θ_d</code> 从 <code>+20.56°</code> 自动降到了温和的 <code>+5.14°</code>！";
        html += state.helpUsed
          ? callout("neutral", `<strong>随车速升高自动收小偏角。</strong>${msg}`)
          : callout("correct", `<strong>对！</strong>${msg}`);
      } else {
        html += callout(
          "wrong",
          "<strong>注意 v 在分母位置！</strong><code>atan2(0.75, 8.33) = +5.14° &lt; +20.56°</code>。同一横向误差在不同车速下对应的转向贡献并不相同。"
        );
      }

      html += `<p class="prompt">自由切换车速 <code>v</code> 或增益 <code>k</code>，观察画布直角三角形与前轮偏角：</p>`;
      html += `
        <div class="preset-tabs four">
          ${[0.0, 2.0, 5.0, 8.3333]
            .map(
              (vVal) => `
              <button class="preset-tab ${Math.abs(state.v - vVal) < 0.01 ? "is-active" : ""}" type="button" data-action="ch4-v" data-v="${vVal}">
                <span class="preset-tab-title">v=${vVal.toFixed(1)}</span>
                <span class="preset-tab-sub">${Math.round(vVal * 3.6)} km/h</span>
              </button>`
            )
            .join("")}
        </div>
        <div class="preset-tabs three">
          ${[0.2, 0.5, 1.5]
            .map(
              (kVal) => `
              <button class="preset-tab ${Math.abs(state.k - kVal) < 0.01 ? "is-active" : ""}" type="button" data-action="ch4-k" data-k="${kVal}">
                <span class="preset-tab-title">k = ${kVal.toFixed(1)}</span>
                <span class="preset-tab-sub">${kVal === 0.5 ? "仓库默认" : kVal < 0.5 ? "弱增益" : "强增益"}</span>
              </button>`
            )
            .join("")}
        </div>`;

      html += whyBlock(
        "<p>前轴向路径靠拢的横向速度分量与 <code>v · sin(θ_d)</code> 成正比。为了不管快慢都让横向误差按稳定的比例速率消减，高速时必须减小偏角 <code>θ_d</code>，否则高速猛打大角会立刻冲过路径失稳。</p>"
      );
      html += deepDiveHtml(
        "再深入一点：v = 0 静止起步与低速数值细节",
        "点上方 <code>v=0.0</code> 试试：仓库使用 <code>np.arctan2(k * e, state.v)</code> 而非除法 <code>atan((k*e)/v)</code>，因此 <code>v = 0</code> 时安全返回 <code>+90°</code> 并被裁剪到 <code>+30°</code>，不会报除零错误。工程实车在极低速蠕行时为避免微小误差让方向盘满舵乱晃，常在分母加软化常数写成 <code>atan2(k·e, v + k_soft)</code>（本仓库保持原式未加）。"
      );
      html += checkHtml(index, state);
    }

    html += hintHtml(index, state);
    html += footerHtml(index);
    dom.coachContent.innerHTML = html;
  }

  /* ---------- Chapter 5: Combined Closed-Loop ---------- */

  function renderChapter5(index, state) {
    const steps = DATA.chapter5_closed_loop.steps;
    const bm = DATA.chapter5_closed_loop.bookmarks;
    const idx = Math.min(state.stepIndex, steps.length - 1);
    const cur = steps[idx];

    const { ctx, width, height } = DRAW.prepareCanvas(dom.sceneCanvas);
    DRAW.drawChapter5(ctx, { x: 0, y: 0, w: width, h: height }, state);

    setScene({
      kicker: `闭环合成 · 第 ${idx + 1} 拍（t = ${cur.t.toFixed(1)} s）`,
      title: state.fullOverview ? "56 m 全程前轴跟踪总览" : "四步微操作拆解两项合成与限幅",
      caption: "观察起步同正限幅、汇入中段一正一负抵消、以及弯道切线自动引导。",
      legend: [
        { swatch: "swatch-traj", label: "前轴已走轨迹" },
        { swatch: "swatch-heading", label: "最近点切线 cyaw" },
        { swatch: "swatch-crosstrack", label: "横向误差 e" },
        { swatch: "swatch-steer", label: "合成前轮指向 yaw+δ" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock("按四阶段微操作推进闭环，并在三个典型时刻书签间切换，看清两项叠加与 ±30° 限幅如何协同工作。");

    html += `
      <div class="preset-tabs three">
        <button class="preset-tab ${idx === bm.saturated ? "is-active" : ""}" type="button" data-action="ch5-bookmark" data-step="${bm.saturated}">
          <span class="preset-tab-title">起步 t=${steps[bm.saturated].t.toFixed(1)}s</span>
          <span class="preset-tab-sub">同正触发 +30° 限幅</span>
        </button>
        <button class="preset-tab ${idx === bm.damping ? "is-active" : ""}" type="button" data-action="ch5-bookmark" data-step="${bm.damping}">
          <span class="preset-tab-title">汇入 t=${steps[bm.damping].t.toFixed(1)}s</span>
          <span class="preset-tab-sub">异号相抵防超调</span>
        </button>
        <button class="preset-tab ${idx === bm.curve ? "is-active" : ""}" type="button" data-action="ch5-bookmark" data-step="${bm.curve}">
          <span class="preset-tab-title">过弯 t=${steps[bm.curve].t.toFixed(1)}s</span>
          <span class="preset-tab-sub">切线主导不切角</span>
        </button>
      </div>`;

    html += `
      <div class="micro-bar" role="group" aria-label="单步四微操作">
        <button class="micro-btn ${state.microPhase === 1 ? "is-active" : "is-done"}" type="button" data-action="ch5-phase" data-phase="1">① 找最近点</button>
        <button class="micro-btn ${state.microPhase === 2 ? "is-active" : state.microPhase > 2 ? "is-done" : ""}" type="button" data-action="ch5-phase" data-phase="2">② 算 θ_e</button>
        <button class="micro-btn ${state.microPhase === 3 ? "is-active" : state.microPhase > 3 ? "is-done" : ""}" type="button" data-action="ch5-phase" data-phase="3">③ 算 θ_d</button>
        <button class="micro-btn ${state.microPhase === 4 ? "is-active" : ""}" type="button" data-action="ch5-phase" data-phase="4">④ 合成推进</button>
      </div>
      <div class="action-row">
        <button class="button primary small" type="button" data-action="ch5-next">下一步微动作 →</button>
        <button class="button ghost small" type="button" data-action="ch5-jump10">快进 +1.0 s（10 拍）</button>
        <button class="button quiet small" type="button" data-action="ch5-toggle-view">${state.fullOverview ? "切回局部放大" : "看全程 56 m 视图"}</button>
      </div>`;

    html += decompCardHtml(cur.theta_e_deg, cur.theta_d_deg, cur.raw_delta_deg, cur.delta_deg);

    const dampStep = steps[bm.damping];
    const answered = state.answer !== null;
    html += `
      <section class="panel-block">
        <p class="panel-label">闭环协同判断</p>
        <p class="prompt">点第二个书签“汇入 t=${dampStep.t.toFixed(1)}s”：前轴还在路径下方（<code>e = +${dampStep.e.toFixed(2)} m</code>），但车头已朝左上抬起，此时两项叠加起什么作用？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.answer === "overshoot" ? "is-wrong" : ""}" type="button" data-action="ch5-answer" data-value="overshoot">两项继续往同一侧猛打满舵，把车甩过中心线</button>
          <button class="choice ${answered ? "is-correct" : ""}" type="button" data-action="ch5-answer" data-value="balance">θ_d(${signedDeg(dampStep.theta_d_deg)}) 继续拉近位置，θ_e(${signedDeg(dampStep.theta_e_deg)}) 反向收小转角，让车贴线时刚好回平</button>
        </div>
      </section>`;

    if (!answered) {
      html += `<div class="hint-row"><button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button></div>`;
    } else {
      if (state.answer === "balance") {
        const msg =
          `横向项 <code>${signedDeg(dampStep.theta_d_deg)}</code> 与朝向项 <code>${signedDeg(dampStep.theta_e_deg)}</code> 正负相抵，合成转角变成温和的 <code>${signedDeg(dampStep.delta_deg)}</code>；而到第三个书签过弯时，<code>e ≈ 0</code>，<code>θ_e</code> 又自动跟着弯道切线拐弯，不会像长前视 Pure Pursuit 那样切角！`;
        html += state.helpUsed
          ? callout("neutral", `<strong>两项动态互补。</strong>${msg}`)
          : callout("correct", `<strong>对！</strong>${msg}`);
      } else {
        html += callout("wrong", "<strong>看分解卡片的正负号：</strong>此时 <code>θ_e</code> 已经是负数，正在抵消正的 <code>θ_d</code>，防止冲过头。");
      }
      html += whyBlock(
        "<p>闭环中每一拍都重新定位前轴最近点并合成两项：大偏差起步时靠 <code>±30°</code> 限幅保护机械转向机构；接近路径时靠两项异号相抵实现无超调收敛；进入弯道时靠切线角 <code>cyaw</code> 直接引导转弯。</p>"
      );
      html += checkHtml(index, state);
    }

    html += hintHtml(index, state);
    html += footerHtml(index);
    dom.coachContent.innerHTML = html;
  }

  /* ---------- Chapter 6: Gain, Speed & Stability ---------- */

  function summaryHtml() {
    return `
      <section class="summary-card" aria-labelledby="summary-title">
        <p class="eyebrow">规则卡</p>
        <h2 id="summary-title">Stanley 控制的三句话</h2>
        <ol class="summary-list">
          <li><strong>前轴量双差：</strong>围绕转向轮所在的前轴找最近路径点，同时测量切线航向误差 <code>θ_e = cyaw - yaw</code> 与有向横向误差 <code>e</code>。</li>
          <li><strong>两项合限幅：</strong><code>δ = clip(θ_e + atan2(k·e, v), -30°, +30°)</code>——朝向项摆正车头防超调，横向项随误差和车速把前轴拉回路径。</li>
          <li><strong>不切角但防抖振：</strong>直接对齐局部切线使弯道不易切角；但需平衡增益 <code>k</code> 与车速 <code>v</code>，避免过弱迟缓或高 <code>k/v</code> 离散打舵抖振。</li>
        </ol>
        <p class="next-lesson">
          <strong>下一步：</strong>认知顺序第 5 课将进入连续空间随机采样规划——<a class="inline-link" href="../rrt/index.html" data-external="true">RRT</a>；也可点击对比上一课
          <a class="inline-link" href="../pure-pursuit/index.html" data-external="true">Pure Pursuit</a>，或回看路径规划课
          <a class="inline-link" href="../dijkstra/index.html" data-external="true">Dijkstra</a>、
          <a class="inline-link" href="../a-star/index.html" data-external="true">A*</a>。
        </p>
        <div class="action-row" style="margin-top: 12px;">
          <button class="button ghost small" type="button" data-action="go-overview">回到概览</button>
        </div>
      </section>`;
  }

  function renderChapter6(index, state) {
    const { ctx, width, height } = DRAW.prepareCanvas(dom.sceneCanvas);
    DRAW.drawChapter6(ctx, { x: 0, y: 0, w: width, h: height }, state);

    const isSpeed = state.expGroup === "speed";
    const runs = isSpeed ? DATA.chapter6_experiments.by_speed : DATA.chapter6_experiments.by_k;
    const answered = state.prediction !== null;

    setScene({
      kicker: isSpeed ? "受控实验二 · 只改目标车速" : "受控实验一 · 只改增益 k",
      title: isSpeed
        ? "固定仓库默认 k = 0.50，对比 12 / 30（默认）/ 45 km/h"
        : "固定车速 12 km/h，对比 k = 0.15 / 0.50（默认）/ 10.0",
      caption: "三联同步视图：上为前轴轨迹，中为横向误差 e(x)，下为前轮转向角 δ(x)。",
      legend: isSpeed
        ? [
            { swatch: "swatch-crosstrack", label: "12 km/h（低速）" },
            { swatch: "swatch-traj", label: "30 km/h（仓库默认）" },
            { swatch: "swatch-danger", label: "45 km/h（高速）" },
          ]
        : [
            { swatch: "swatch-crosstrack", label: "k = 0.15（过弱）" },
            { swatch: "swatch-traj", label: "k = 0.50（仓库默认）" },
            { swatch: "swatch-danger", label: "k = 10.0（过高抖振）" },
          ],
    });

    let html = questionHtml(index);
    html += purposeBlock("每次只改一个变量（增益 k 或目标车速），同时对照轨迹精度与最下方的前轮转向角平滑度。");

    if (!answered) {
      html += `<p class="prompt">先做预测：在同一初始偏离状态与 <code>dt = 0.1 s</code> 离散控制下，把增益从默认 <code>k = 0.50</code> 猛增到 <code>k = 10.0</code>，会发生什么？</p>`;
      html += `
        <div class="choice-row stacked">
          <button class="choice ${state.prediction === "perfect" ? "is-wrong" : ""}" type="button" data-action="ch6-predict" data-value="perfect">收敛更快且方向盘更加丝滑平顺，没有任何代价</button>
          <button class="choice" type="button" data-action="ch6-predict" data-value="chatter">位置虽然贴得紧，但在离散采样和 ±30° 限幅下引发过冲与前轮高频正负锯齿抖振</button>
          <button class="choice ${state.prediction === "slow" ? "is-wrong" : ""}" type="button" data-action="ch6-predict" data-value="slow">横向纠正力变弱，完全无法回到路径上</button>
        </div>
        <div class="hint-row"><button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button></div>`;
      html += hintHtml(index, state);
      html += footerHtml(index);
      dom.coachContent.innerHTML = html;
      return;
    }

    if (state.prediction === "chatter") {
      const msg =
        "看左侧最下方红线 <code>δ(x)</code>：<code>k = 10.0</code> 让前轮正负来回反转 <strong>103 次</strong>（累计摆动 <code>12.25 rad</code>，是默认 <code>2.21 rad</code> 的 5.5 倍以上）！而过弱的 <code>k = 0.15</code> 直到直道末端仍残留 <code>1.26 m</code> 误差。";
      html += state.helpUsed
        ? callout("neutral", `<strong>高增益触发离散打舵抖振。</strong>${msg}`)
        : callout("correct", `<strong>对！</strong>${msg}`);
    } else {
      html += callout(
        "wrong",
        "<strong>请看左侧最下方的红色转向角曲线 δ(x)！</strong><code>k = 10.0</code> 在正负角度间高频锯齿震荡了 103 次，实车转向机构根本承受不了这样的剧烈打齿。"
      );
    }

    html += `
      <div class="preset-tabs">
        <button class="preset-tab ${!isSpeed ? "is-active" : ""}" type="button" data-action="ch6-group" data-group="k">
          <span class="preset-tab-title">实验一：只改增益 k</span>
          <span class="preset-tab-sub">固定车速 12 km/h</span>
        </button>
        <button class="preset-tab ${isSpeed ? "is-active" : ""}" type="button" data-action="ch6-group" data-group="speed">
          <span class="preset-tab-title">实验二：只改目标车速</span>
          <span class="preset-tab-sub">固定默认 k = 0.50</span>
        </button>
      </div>`;

    const activeRun = runs.find((r) => r.key === state.focusKey) || runs[1];
    html += `
      <div class="preset-tabs three">
        ${runs
          .map((r, idx) => {
            const tone = idx === 0 ? "is-warn" : idx === 2 ? "is-danger" : "";
            return `
              <button class="preset-tab ${tone} ${activeRun.key === r.key ? "is-active" : ""}" type="button" data-action="ch6-focus" data-focus="${r.key}">
                <span class="preset-tab-title">${r.title}</span>
                <span class="preset-tab-sub">弯道 |e| ≤ ${r.curve_max_abs_e.toFixed(2)}m</span>
              </button>`;
          })
          .join("")}
      </div>
      <div class="inspect-card">
        <p class="inspect-title">${activeRun.title}（${activeRun.badge}）</p>
        <dl class="inspect-grid">
          <div><dt>直道 x=18m 残余 |e|</dt><dd>${activeRun.err_at_18m.toFixed(3)} m</dd></div>
          <div><dt>弯道最大误差 |e|</dt><dd>${activeRun.curve_max_abs_e.toFixed(3)} m</dd></div>
          <div><dt>方向盘累计摆动量</dt><dd>${activeRun.steer_tv.toFixed(2)} rad</dd></div>
          <div><dt>转角方向反转次数</dt><dd>${activeRun.flips} 次</dd></div>
        </dl>
      </div>`;

    html += whyBlock(
      isSpeed
        ? "<p>固定默认 <code>k = 0.50</code> 提速时：一方面分母 <code>v</code> 增大使单步横向纠正角 <code>atan2(k·e, v)</code> 变小，另一方面同样 18 米路程经历的控制时间 <code>t = x/v</code> 大幅缩短，因此空间收敛距离拉长、弯道峰值误差从 <code>0.16 m</code> 增至 <code>0.97 m</code>——高速工况需要适当匹配更大的 <code>k</code>。</p>"
        : "<p>连续时间近似下横向误差按 <code>e(t) ≈ e(0)·e^(-kt)</code> 衰减；但在真实离散周期（<code>dt = 0.1 s</code>）和转角限幅（<code>±30°</code>）下，过大的 <code>k/v</code> 让车辆一步就跨过路径中心线，下一拍立刻反向猛打舵，形成锯齿抖振。更强的纠正不等于更稳定。</p>"
    );

    html += hintHtml(index, state);
    html += checkHtml(index, state);
    if (state.check.choice !== null || state.check.revealed) {
      html += summaryHtml();
    }
    html += footerHtml(index);
    dom.coachContent.innerHTML = html;
  }

  /* ---------- Dispatch & Events ---------- */

  function renderChapter(index, state) {
    dom.sceneCanvas.parentElement.classList.toggle("is-tall", index === 5);
    dom.ruleRail.innerHTML = ruleRailHtml(index, state);
    const renderers = [
      renderChapter1,
      renderChapter2,
      renderChapter3,
      renderChapter4,
      renderChapter5,
      renderChapter6,
    ];
    renderers[index](index, state);
  }

  function renderLesson() {
    if (currentChapter === null) currentChapter = 0;
    const index = currentChapter;
    const state = getState(index);

    dom.chapterList.querySelectorAll("[data-action='open-chapter']").forEach((button) => {
      const active = Number(button.dataset.chapter) === index;
      button.classList.toggle("is-active", active);
      if (active) button.setAttribute("aria-current", "step");
      else button.removeAttribute("aria-current");
    });

    dom.lessonTitle.textContent = CHAPTERS[index].title;
    dom.chapterPosition.textContent = `第 ${index + 1} 章 / 共 ${CHAPTERS.length} 章`;
    renderChapter(index, state);
  }

  function drawHero() {
    if (dom.overviewView.classList.contains("is-hidden")) return;
    const { ctx, width, height } = DRAW.prepareCanvas(dom.heroCanvas);
    DRAW.drawOverview(ctx, { x: 0, y: 0, w: width, h: height });
  }

  function render(options = {}) {
    const lesson = mode === "lesson";
    dom.overviewView.classList.toggle("is-hidden", lesson);
    dom.lessonView.classList.toggle("is-hidden", !lesson);
    dom.modeTabs.forEach((tab) => {
      const active = tab.dataset.action === (lesson ? "mode-lesson" : "mode-overview");
      tab.classList.toggle("is-active", active);
      tab.setAttribute("aria-pressed", String(active));
    });

    if (lesson) {
      if (currentChapter === null) currentChapter = 0;
      renderLesson();
    } else {
      drawHero();
    }

    if (options.scroll) {
      window.scrollTo({ top: 0, behavior: "auto" });
    }
  }

  function openChapter(index) {
    if (index < 0 || index >= CHAPTERS.length) return;
    currentChapter = index;
    getState(index);
    mode = "lesson";
    render({ scroll: true });
  }

  function refreshChapter() {
    if (currentChapter === null) return;
    renderChapter(currentChapter, getState(currentChapter));
  }

  function handleAction(action, source) {
    if (action === "go-overview" || action === "mode-overview") {
      mode = "overview";
      render({ scroll: true });
      return;
    }
    if (action === "mode-lesson") {
      if (currentChapter === null) currentChapter = 0;
      mode = "lesson";
      render({ scroll: true });
      return;
    }
    if (action === "start-lesson") {
      openChapter(0);
      return;
    }
    if (action === "open-chapter") {
      openChapter(Number(source.dataset.chapter));
      return;
    }
    if (action === "prev-chapter" && currentChapter !== null) {
      openChapter(currentChapter - 1);
      return;
    }
    if (action === "next-chapter" && currentChapter !== null) {
      openChapter(currentChapter + 1);
      return;
    }
    if (currentChapter === null) return;

    const index = currentChapter;
    const state = getState(index);

    if (action === "reset-chapter") {
      chapterStates.set(index, initialState(index));
      refreshChapter();
      return;
    }
    if (action === "toggle-hint") {
      state.hintOpen = !state.hintOpen;
      refreshChapter();
      return;
    }
    if (action === "check-answer") {
      state.check.choice = Number(source.dataset.choice);
      refreshChapter();
      return;
    }
    if (action === "check-reveal") {
      state.check.revealed = true;
      refreshChapter();
      return;
    }

    if (index === 0) {
      if (action === "ch1-pose") {
        state.poseKey = source.dataset.pose;
        refreshChapter();
      } else if (action === "ch1-answer") {
        state.answer = source.dataset.value;
        state.helpUsed = false;
        refreshChapter();
      } else if (action === "show-answer") {
        state.answer = "wheel_dir";
        state.helpUsed = true;
        refreshChapter();
      }
      return;
    }

    if (index === 1) {
      if (action === "ch2-pose") {
        state.poseKey = source.dataset.pose;
        refreshChapter();
      } else if (action === "ch2-answer") {
        state.poseKey = "opp_sign";
        state.answer = source.dataset.value;
        state.helpUsed = false;
        refreshChapter();
      } else if (action === "show-answer") {
        state.poseKey = "opp_sign";
        state.answer = "opposite";
        state.helpUsed = true;
        refreshChapter();
      }
      return;
    }

    if (index === 2) {
      if (action === "ch3-mode") {
        state.viewMode = source.dataset.mode;
        refreshChapter();
      } else if (action === "ch3-answer") {
        state.viewMode = "ablation";
        state.answer = source.dataset.value;
        state.helpUsed = false;
        refreshChapter();
      } else if (action === "show-answer") {
        state.viewMode = "ablation";
        state.answer = "no_damping";
        state.helpUsed = true;
        refreshChapter();
      }
      return;
    }

    if (index === 3) {
      if (action === "ch4-predict") {
        state.prediction = source.dataset.value;
        state.k = 0.5;
        state.v = 8.3333;
        state.helpUsed = false;
        refreshChapter();
      } else if (action === "show-answer") {
        state.prediction = "smaller";
        state.k = 0.5;
        state.v = 8.3333;
        state.helpUsed = true;
        refreshChapter();
      } else if (action === "ch4-v") {
        state.v = Number(source.dataset.v);
        refreshChapter();
      } else if (action === "ch4-k") {
        state.k = Number(source.dataset.k);
        refreshChapter();
      }
      return;
    }

    if (index === 4) {
      const maxIdx = DATA.chapter5_closed_loop.steps.length - 1;
      if (action === "ch5-bookmark") {
        state.stepIndex = Number(source.dataset.step);
        state.microPhase = 4;
        state.fullOverview = false;
        refreshChapter();
      } else if (action === "ch5-phase") {
        state.microPhase = Number(source.dataset.phase);
        refreshChapter();
      } else if (action === "ch5-next") {
        if (state.microPhase < 4) {
          state.microPhase += 1;
        } else {
          state.stepIndex = Math.min(maxIdx, state.stepIndex + 1);
          state.microPhase = 1;
        }
        refreshChapter();
      } else if (action === "ch5-jump10") {
        state.stepIndex = Math.min(maxIdx, state.stepIndex + 10);
        state.microPhase = 4;
        refreshChapter();
      } else if (action === "ch5-toggle-view") {
        state.fullOverview = !state.fullOverview;
        refreshChapter();
      } else if (action === "ch5-answer") {
        state.stepIndex = DATA.chapter5_closed_loop.bookmarks.damping;
        state.microPhase = 4;
        state.answer = source.dataset.value;
        state.helpUsed = false;
        refreshChapter();
      } else if (action === "show-answer") {
        state.stepIndex = DATA.chapter5_closed_loop.bookmarks.damping;
        state.microPhase = 4;
        state.answer = "balance";
        state.helpUsed = true;
        refreshChapter();
      }
      return;
    }

    if (index === 5) {
      if (action === "ch6-predict") {
        state.prediction = source.dataset.value;
        state.focusKey = "k_high";
        state.helpUsed = false;
        refreshChapter();
      } else if (action === "show-answer") {
        state.prediction = "chatter";
        state.focusKey = "k_high";
        state.helpUsed = true;
        refreshChapter();
      } else if (action === "ch6-group") {
        state.expGroup = source.dataset.group;
        state.focusKey = state.expGroup === "speed" ? "v_30" : "k_def";
        refreshChapter();
      } else if (action === "ch6-focus") {
        state.focusKey = source.dataset.focus;
        refreshChapter();
      }
    }
  }

  function onClick(event) {
    const target = event.target.closest("[data-action]");
    if (!target) return;
    if (target.tagName === "A" && !target.dataset.external) {
      event.preventDefault();
    }
    handleAction(target.dataset.action, target);
  }

  let resizeFrame = null;
  function onResize() {
    if (resizeFrame !== null) return;
    resizeFrame = requestAnimationFrame(() => {
      resizeFrame = null;
      if (mode === "lesson" && currentChapter !== null) {
        renderChapter(currentChapter, getState(currentChapter));
      } else {
        drawHero();
      }
    });
  }

  function init() {
    buildNavigation();
    document.addEventListener("click", onClick);
    window.addEventListener("resize", onResize);
    render({ scroll: false });
  }

  init();
})();
