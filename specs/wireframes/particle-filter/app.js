/* Interactive state & seven-chapter guided flow for the Particle Filter wireframe.
 * Zero persistence: no localStorage/sessionStorage writes; reload returns to Overview.
 */
(() => {
  "use strict";

  const DATA = window.PF_WIREFRAME;
  const DRAW = window.PFDraw;

  const RULE_STEPS = [
    "撒出一群带分数的分身",
    "每个分身各自带点运动噪声，往前走一步",
    "按和距离读数的吻合程度打分",
    "分身太单一时，按分数重新分配名额",
  ];

  const CHAPTERS = [
    {
      id: "beyond_single_ellipse",
      shortTitle: "当分布不再是一个椭圆",
      title: "当不确定性不再是一个椭圆",
      question: "信标只返回“离我多远”，不返回方向角。此时机器人的可能位置长什么样？如果硬套上一课的单椭圆，会发生什么？",
      hint: "切到“2 颗对称信标”，打开橙色“显示强行拟合的单椭圆”：看两团真实候选正中间的 (10, 5) 到底有没有粒子。",
      check: {
        prompt: "和上一课用单个椭圆表示分布相比，粒子滤波用一群离散样本的核心好处是什么？",
        options: [
          "永远只需要 1 个样本点就能达到零误差",
          "能自然表达圆环、弯月牙、两团对称候选等不同形状，不会把分离的多个猜想错误平均到中间空地",
          "完全不需要外部传感器观测就能消除里程计长期漂移",
        ],
        answer: 1,
        explanation:
          "单个椭圆只有一个中心；一群分身可以同时待在圆环或两处对称交点上，等新观测来再自然消歧。",
      },
    },
    {
      id: "predict_without_jacobian",
      shortTitle: "预测步：各自带噪试走",
      title: "预测步：让每个分身各自带噪走一步",
      question: "上一课为了处理转弯，每一步都要用雅可比做局部近似。粒子滤波一行偏导都不写，怎么让“可能的位置”跟着弯过去？",
      hint: "切到“连续盲走 12 拍”，打开“对比单椭圆近似”，观察紫色分身队伍如何贴着真实圆弧自然弯成月牙。",
      check: {
        prompt: "一个紧凑的分身团各自带噪试走几步后，为什么会铺成一条弯曲的月牙，而不是保持一个圆点？",
        options: [
          "每个分身的运动方向和距离稍有不同，越走差异越拉开",
          "所有分身都照着同一条无噪声轨迹走",
          "代码把没走对的分身当场删掉了",
        ],
        answer: 0,
        explanation:
          "每个粒子各自采样运动噪声，再直接代入原始非线性 motion_model 走一步，不需要求偏导。它们散开后，自然铺出弯曲的可能范围。",
      },
    },
    {
      id: "importance_weight",
      shortTitle: "谁更吻合，谁的话语权更大",
      title: "真身先走一步，再看谁猜的距离更准",
      question: "真身先走一步后，信标 L0 说“离我 8.20 米”。几个候选分身各自猜了不同位置，怎样判断谁离这个读数最近，再把位置合起来？",
      hint: "绿色虚线弧标出离 L0 恰好 8.20 米的位置——点击画布上最贴近它的候选分身。",
      check: {
        prompt: "同一拍同时看到多颗信标的距离时，为什么一个分身必须同时接近所有信标的距离，而不能只看其中一颗？",
        options: [
          "只有同时吻合所有距离的候选才更可能在真值附近；只要对某颗信标对不上，就不该留下",
          "为了放大分数，避免分数太小",
          "相加还是相乘，最后归一化后的分数完全一样",
        ],
        answer: 0,
        explanation:
          "多颗信标的距离同时成立，才是真值附近的位置；所以要把各信标的吻合程度相乘，任一项对不上就会被压得很低。这种按观测吻合度算出的相对得分，就是重要性权重。",
      },
    },
    {
      id: "copy_after_scoring",
      shortTitle: "打分之后：为什么复制",
      title: "打分之后：为什么还要复制？",
      question: "按分数已经能算出位置，为什么下一拍还要重新分配名额？如果只打分、不复制，会怎样？",
      hint: "先看第 1 个标签：只打分、不复制会怎样；再切到第 2 个标签，按按钮看复制是什么。",
      check: {
        prompt: "复制后为什么要把所有新分身的分数重置成一样？",
        options: [
          "原来的高分已经换成了“复制了几份”；不重置等于把同一轮历史观测重复算两遍",
          "保留原来的高分更准，重置只是为了省内存",
          "重置是为了让所有分身自动散开",
        ],
        answer: 0,
        explanation:
          "复制把分数兑换成份数：高分位置留下更多副本，低分位置消失。每个新副本都代表一个新的独立样本；若还带着旧高分，同一轮观测就会被重复加权。重置为均分后，下一拍再按新读数重新打分。这个把分数换成份数、再给新分身重新均分的动作，也叫重采样。",
      },
    },
    {
      id: "resampling_comb",
      shortTitle: "怎么复制更稳",
      title: "怎么复制更稳：一把等距梳子",
      question: "按分数复制时，怎样决定谁复制几份，才能既按比例又不靠运气误删？",
      hint: "看累计分数条和梳齿：分数越高，占的条带越宽，被梳齿命中的次数越多。",
      check: {
        prompt: "如果每个分身都按分数比例独立抽签，决定复制几份、不复制几份，为什么还要用“一把固定间距的梳子”来抽？",
        options: [
          "固定间距只抽一个随机起点，采样更稳定；分数相同时每个分身都会被保留，不会因运气被误删",
          "每用一次都会让分身总数自动翻倍",
          "不需要累计分数",
        ],
        answer: 0,
        explanation:
          "这把固定间距的梳子（低方差重采样）一次扫过累积分数条，既按比例复制高分者，又减少靠运气误删好分身的抖动。",
      },
    },
    {
      id: "closed_loop_neff",
      shortTitle: "闭环：什么时候复制",
      title: "闭环：撒点、打分、什么时候复制",
      question: "把“分身试走 → 打分 → 看要不要复制”串成闭环时，为什么有的拍复制、有的拍跳过？",
      hint: "分别点“第 40 拍”与“第 43 拍”，对比有没有复制分身、下方曲线怎么变。",
      check: {
        prompt: "默认 100 个分身、复制门槛设在 50 时，如果某一拍分数还比较均匀，大约 64 个分身仍在有效出力，应该怎样做？",
        options: [
          "立即按分数复制，并把所有分数重置为一样",
          "不复制，保留当前 100 个分身的位置和分数，进入下一拍",
          "直接丢掉分数较低的一半",
        ],
        answer: 1,
        explanation:
          "有效分身数约 64，超过门槛 50，说明还有一半以上分身有效分担可能性；这时跳过复制，避免过快地让分身变得一模一样。",
      },
    },
    {
      id: "np_r_and_selection_guide",
      shortTitle: "分身数量与算法选型",
      title: "分身数量、运动扰动与算法选型",
      question: "分身越多越划算吗？如果把预测时的运动扰动调得极小（让分身紧抱成团），为什么反而会彻底跟丢机器人？",
      hint: "揭示预测后，在实验二对比“运动扰动缩到 8%”与“默认扰动”时，哪条轨迹跟丢、哪条能贴合真值。",
      check: {
        prompt: "综合第 7 课 EKF 与第 8 课粒子滤波，下列工程选型原则哪项最准确？",
        options: [
          "要同时估计的状态变量很多（例如 30 维机械臂全身状态）时，粒子滤波会比 EKF 更省算力",
          "状态变量不多、又出现多个可能位置或纯测距圆环时优先选粒子滤波；状态变量很多且误差近似单峰时，优先选更省算力的 EKF 一类方法",
          "粒子滤波中把预测时的运动扰动设为 0，可以获得最高定位精度",
        ],
        answer: 1,
        explanation:
          "粒子滤波用分身数量换表达自由：平面定位用一百个分身就能处理多峰和非椭圆形状；状态变量越多，需要的分身数增长越快，高维时单椭圆方法更省算力。",
      },
    },
  ];

  function createInitialChapterStates() {
    return [
      {
        beaconMode: "two",
        showWrongEkf: true,
        answer: null,
        helpUsed: false,
        hintOpen: false,
        checkChoice: null,
        checkRevealed: false,
      },
      {
        tickKey: "tick_12",
        showTracks: true,
        showEllipse: true,
        answer: null,
        helpUsed: false,
        hintOpen: false,
        checkChoice: null,
        checkRevealed: false,
      },
      {
        selectedId: null,
        showUnweighted: true,
        helpUsed: false,
        hintOpen: false,
        checkChoice: null,
        checkRevealed: false,
      },
      {
        viewMode: "why",
        copied: false,
        checkChoice: null,
        checkRevealed: false,
        hintOpen: false,
      },
      {
        viewMode: "comb",
        checkChoice: null,
        checkRevealed: false,
        hintOpen: false,
      },
      {
        stepIndex: 39, // Step 40 (t = 4.0s, N_eff = 35.52 < 50 triggers resampling!)
        phase: 2,
        fullView: false,
        answer: null,
        helpUsed: false,
        hintOpen: false,
        checkChoice: null,
        checkRevealed: false,
      },
      {
        expGroup: "r",
        focusKey: "r_tiny",
        prediction: null,
        helpUsed: false,
        hintOpen: false,
        checkChoice: null,
        checkRevealed: false,
      },
    ];
  }

  const appState = {
    mode: "overview",
    chapterIndex: 0,
    chapters: createInitialChapterStates(),
  };

  const dom = {
    overviewView: document.getElementById("overview-view"),
    lessonView: document.getElementById("lesson-view"),
    heroCanvas: document.getElementById("hero-canvas"),
    canvasWrap: document.getElementById("canvas-wrap"),
    sceneCanvas: document.getElementById("scene-canvas"),
    overviewOutline: document.getElementById("overview-outline"),
    chapterList: document.getElementById("chapter-list"),
    lessonTitle: document.getElementById("lesson-title"),
    chapterPosition: document.getElementById("chapter-position"),
    ruleRail: document.getElementById("rule-rail"),
    canvasKicker: document.getElementById("canvas-kicker"),
    canvasTitle: document.getElementById("canvas-title"),
    canvasCaption: document.getElementById("canvas-caption"),
    legend: document.getElementById("legend"),
    coachContent: document.getElementById("coach-content"),
    modeButtons: document.querySelectorAll("[data-action^='mode-']"),
  };

  /* ---------- Shared UI Builders ---------- */

  function callout(kind, html) {
    return `<div class="callout ${kind}">${html}</div>`;
  }

  function purposeBlock(text) {
    return `
      <section class="panel-block purpose-block">
        <p class="panel-label">本步目的</p>
        <p>${text}</p>
      </section>`;
  }

  function questionHtml(index) {
    return `
      <div class="panel-question">
        <p class="panel-kicker">本章问题</p>
        <h2>${CHAPTERS[index].question}</h2>
      </div>`;
  }

  function whyBlock(innerHtml) {
    return `
      <section class="why-block" aria-label="为什么">
        <p class="why-label">为什么</p>
        <div class="why-body">${innerHtml}</div>
      </section>`;
  }

  function deepDiveHtml(summary, bodyHtml) {
    return `
      <details class="deep-dive">
        <summary>${summary}</summary>
        <p>${bodyHtml}</p>
      </details>`;
  }

  function hintHtml(index, state) {
    let out = `
      <div class="hint-row">
        <button class="text-button" type="button" data-action="toggle-hint">
          ${state.hintOpen ? "收起提示" : "给一点提示"}
        </button>
      </div>`;
    if (state.hintOpen) {
      out += `<div class="hint-block">${CHAPTERS[index].hint}</div>`;
    }
    return out;
  }

  function checkHtml(index, state) {
    const check = CHAPTERS[index].check;
    const isCorrect = state.checkChoice === check.answer;
    const done = isCorrect || state.checkRevealed;

    const opts = check.options
      .map((opt, optIdx) => {
        let cls = "check-option";
        if (state.checkChoice === optIdx) {
          cls += optIdx === check.answer ? " is-correct" : " is-wrong";
        } else if (state.checkRevealed && optIdx === check.answer) {
          cls += " is-correct";
        }
        return `<button class="${cls}" type="button" data-action="check-answer" data-choice="${optIdx}">${opt}</button>`;
      })
      .join("");

    let feedback = "";
    if (state.checkChoice !== null) {
      if (isCorrect) {
        feedback = `<div class="check-feedback">${callout("correct", `<strong>对。</strong>${check.explanation}`)}</div>`;
      } else {
        feedback = `<div class="check-feedback">${callout("wrong", "<strong>再想一想：</strong>结合左侧粒子分布或有效粒子数曲线对照，可重选或点击“先看解释”。")}</div>`;
      }
    } else if (state.checkRevealed) {
      feedback = `<div class="check-feedback">${callout("neutral", `<strong>核心解释：</strong>${check.explanation}`)}</div>`;
    }

    return `
      <section class="check-block" aria-label="理解检查">
        <div class="check-heading">
          <p class="panel-label">理解检查</p>
          <span class="check-status">不扣分，可重试</span>
        </div>
        <p class="check-prompt">${check.prompt}</p>
        <div class="check-options">${opts}</div>
        ${
          !done
            ? `<div class="check-actions"><button class="text-button" type="button" data-action="reveal-check">先看解释</button></div>`
            : ""
        }
        ${feedback}
      </section>`;
  }

  function footerHtml(index) {
    const prevDisabled = index === 0 ? "disabled" : "";
    const nextBtn =
      index < CHAPTERS.length - 1
        ? `<button class="button ghost small" type="button" data-action="next-chapter">下一章 →</button>`
        : `<button class="button ghost small" type="button" disabled>已是最后一章</button>`;
    return `
      <div class="chapter-footer">
        <button class="button ghost small" type="button" data-action="prev-chapter" ${prevDisabled}>← 上一章</button>
        <span class="spacer"></span>
        ${nextBtn}
      </div>`;
  }

  function setScene(meta) {
    dom.canvasKicker.textContent = meta.kicker;
    dom.canvasTitle.textContent = meta.title;
    dom.canvasCaption.textContent = meta.caption;
    dom.legend.innerHTML = meta.legend
      .map(
        (item) =>
          `<span class="legend-item"><span class="legend-swatch ${item.swatch}"></span>${item.label}</span>`
      )
      .join("");
  }

  function activeRuleStep(index, state) {
    if (index === 0) return 0;
    if (index === 1) return 1;
    if (index === 2) return 2;
    if (index === 5) {
      if (state.phase === 1) return 1;
      if (state.phase === 2) return 2;
      return 3;
    }
    return 3;
  }

  function renderRuleRail(stepIdx) {
    dom.ruleRail.innerHTML =
      `<span class="rule-rail-title">粒子滤波主循环</span>` +
      RULE_STEPS.map(
        (lbl, idx) => `
        <span class="rule-step ${idx === stepIdx ? "is-active" : ""}">
          <span class="rule-step-number">${idx + 1}</span>
          <span>${lbl}</span>
        </span>`
      ).join("");
  }

  function renderStaticLists() {
    dom.overviewOutline.innerHTML = CHAPTERS.map(
      (ch, idx) => `
      <li>
        <button class="roadmap-link" type="button" data-action="open-chapter" data-chapter="${idx}">
          <span class="roadmap-number">0${idx + 1}</span>
          <span class="roadmap-text">
            <span class="roadmap-title">${ch.title}</span>
            <span class="roadmap-question">${ch.question}</span>
          </span>
        </button>
      </li>`
    ).join("");

    dom.chapterList.innerHTML = CHAPTERS.map(
      (ch, idx) => `
      <li>
        <button class="chapter-link" type="button" data-action="open-chapter" data-chapter="${idx}">
          <span class="chapter-index">0${idx + 1}</span>
          <span>${ch.shortTitle}</span>
        </button>
      </li>`
    ).join("");
  }

  function renderOverview() {
    const { ctx, width, height } = DRAW.prepareCanvas(dom.heroCanvas);
    DRAW.drawOverview(ctx, { x: 0, y: 0, w: width, h: height });
  }

  /* ---------- Chapter 1 ---------- */

  function renderChapter1(index, state) {
    dom.canvasWrap.classList.remove("is-tall");
    dom.sceneCanvas.style.cursor = "default";
    const { ctx, width, height } = DRAW.prepareCanvas(dom.sceneCanvas);
    DRAW.drawChapter1(ctx, { x: 0, y: 0, w: width, h: height }, state);

    const ch1 = DATA.chapter1_multimodal;
    const modeObj = ch1.modes[state.beaconMode] || ch1.modes.two;

    setScene({
      kicker: "只用距离 · 信标不给方向（无方位角）",
      title: "1 信标圆环 → 2 信标对称双峰 → 3 信标唯一单峰",
      caption: "对比紫色分身群与橙色虚线单椭圆近似。",
      legend: [
        { swatch: "swatch-beacon", label: "测距信标" },
        { swatch: "swatch-range", label: "离信标同一距离的位置" },
        { swatch: "swatch-particle", label: "一群分身" },
        { swatch: "swatch-wrong-ell", label: "单椭圆近似" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock("切换启用 1 / 2 / 3 颗测距信标，观察分身群如何自然表达圆环与双峰，对比单椭圆为何错位。");

    html += `
      <div class="preset-tabs three">
        <button class="preset-tab ${state.beaconMode === "one" ? "is-active" : ""}" type="button" data-action="ch1-mode" data-mode="one">
          <span class="preset-tab-title">1 颗信标 L0</span>
          <span class="preset-tab-sub">360° 圆环分布</span>
        </button>
        <button class="preset-tab ${state.beaconMode === "two" ? "is-active" : ""}" type="button" data-action="ch1-mode" data-mode="two">
          <span class="preset-tab-title">2 颗信标 L0+L1</span>
          <span class="preset-tab-sub">左右对称双峰</span>
        </button>
        <button class="preset-tab ${state.beaconMode === "three" ? "is-active" : ""}" type="button" data-action="ch1-mode" data-mode="three">
          <span class="preset-tab-title">3 颗信标全开</span>
          <span class="preset-tab-sub">消歧收敛单峰</span>
        </button>
      </div>

      <div class="toggle-row">
        <button class="toggle-pill ${state.showWrongEkf ? "is-active" : ""}" type="button" data-action="ch1-toggle-ekf">
          ${state.showWrongEkf ? "✓ 显示强行拟合的单椭圆" : "显示强行拟合的单椭圆"}
        </button>
      </div>

      <div class="inspect-card">
        <p class="inspect-title">当前测距约束账本（真实坐标 (4.0, 5.0)）</p>
        <dl class="inspect-grid">
          <div><dt>已激活信标数</dt><dd>${modeObj.active_beacons.length} 颗</dd></div>
          <div><dt>真实概率几何形态</dt><dd>${state.beaconMode === "one" ? "半径 7.81m 圆环" : state.beaconMode === "two" ? "对称双峰 (4,5) & (16,5)" : "单峰唯一交点 (4,5)"}</dd></div>
          <div><dt>单椭圆中心落点</dt><dd>(${modeObj.wrong_ekf_center[0].toFixed(1)}, ${modeObj.wrong_ekf_center[1].toFixed(1)}) m</dd></div>
          <div><dt>单椭圆是否合乎观测</dt><dd>${state.beaconMode === "three" ? "收敛后吻合" : "严重违背测距（空心处）"}</dd></div>
        </dl>
      </div>`;

    const answered = state.answer !== null;
    html += `
      <section class="panel-block">
        <p class="panel-label">双峰消歧判断</p>
        <p class="prompt">在只测到 <code>L0(10,0)</code> 和 <code>L1(10,10)</code> 两颗信标的对称时刻，为什么必须同时保留 <code>(4, 5)</code> 与 <code>(16, 5)</code> 两团粒子，而不能直接取平均坐标 <code>(10, 5)</code>？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.answer === "avg_ok" ? "is-wrong" : ""}" type="button" data-action="ch1-answer" data-value="avg_ok">取平均 (10, 5) 最稳妥，因为离两边一样近</button>
          <button class="choice ${answered ? "is-correct" : ""}" type="button" data-action="ch1-answer" data-value="keep_both">此时 (4, 5) 和 (16, 5) 距两信标都是 7.81 m，物理上真假难辨；中间点 (10, 5) 距两信标只有 5.00 m，完全违背传感器读数</button>
        </div>
      </section>`;

    if (!answered) {
      html += `<div class="hint-row"><button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button></div>`;
    } else {
      const msg =
        "在证据不足以区分左右镜像时，诚实的概率表达就是<strong>同时押注两头</strong>！一旦下一拍驶入 <code>L2(0, 15)</code> 量程，右侧幻影团因距离不符（<code>18.87 m ≠ 10.77 m</code>）瞬间失去分数，左团真身无缝胜出。";
      if (state.answer === "keep_both") {
        html += state.helpUsed
          ? callout("neutral", `<strong>保留多峰假设直至消歧。</strong>${msg}`)
          : callout("correct", `<strong>一针见血！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>平均点 (10, 5) 的似然概率几乎为 0！</strong>${msg}`);
      }
      html += whyBlock(
        "<p>这就是从第 7 课 EKF 迈向粒子滤波的根本动机：当观测高度非线性（如纯测距 <code>hypot(dx, dy)</code>）或环境对称（如相似走廊、全局重定位）时，一群自由散布的粒子比单个椭圆诚实得多。</p>"
      );
      html += checkHtml(index, state);
    }

    html += hintHtml(index, state);
    html += footerHtml(index);
    dom.coachContent.innerHTML = html;
  }

  /* ---------- Chapter 2 ---------- */

  function renderChapter2(index, state) {
    dom.canvasWrap.classList.remove("is-tall");
    dom.sceneCanvas.style.cursor = "default";
    const { ctx, width, height } = DRAW.prepareCanvas(dom.sceneCanvas);
    DRAW.drawChapter2(ctx, { x: 0, y: 0, w: width, h: height }, state);

    const ch2 = DATA.chapter2_predict_step;
    const snap = ch2.snapshots[state.tickKey] || ch2.snapshots.tick_12;

    setScene({
      kicker: "预测步 Predict · 每个分身各自走一步",
      title: "100 个分身各自带点噪声走一步，队伍自然弯成月牙",
      caption: "不用求偏导，队伍也能跟着弯道散开。",
      legend: [
        { swatch: "swatch-post-ell", label: "教学示例初始团" },
        { swatch: "swatch-particle", label: "带噪试走后的分身与朝向" },
        { swatch: "swatch-true", label: "无噪声的名义圆弧" },
        { swatch: "swatch-wrong-ell", label: "对比单椭圆近似" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock("切换连续盲走 1 / 5 / 12 拍，观察每个分身各自加一点运动误差、直接走一步后，如何自然铺成弯曲的可能区域。");
    html += callout(
      "neutral",
      "<strong>先交代初始 100 个分身。</strong>仓库主程序把它们全部初始化成同一个状态 (0,0,0,0)，权重都是 1/100；它们不是随机撒出来的。第一拍预测时，每个分身各自抽速度/转向噪声，队伍才散开。下面画布为了看清弯月牙，使用的是教学示例起点 (3.0,1.5,30°) 并加了很小的初始抖动；它不是仓库主程序的初始化。<br><br><strong>噪声是随机的吗？</strong>是：每一步、每个分身都独立抽高斯噪声；仓库本身不固定种子，线框为了复现实验固定了种子。100 个是仓库默认的工程取舍，第 7 章用 12 / 100 / 400 单变量实验说明。"
    );

    html += `
      <div class="preset-tabs three">
        <button class="preset-tab ${state.tickKey === "tick_1" ? "is-active" : ""}" type="button" data-action="ch2-tick" data-tick="tick_1">
          <span class="preset-tab-title">推算 1 拍</span>
          <span class="preset-tab-sub">t = +0.1 s</span>
        </button>
        <button class="preset-tab ${state.tickKey === "tick_5" ? "is-active" : ""}" type="button" data-action="ch2-tick" data-tick="tick_5">
          <span class="preset-tab-title">盲走 5 拍</span>
          <span class="preset-tab-sub">t = +0.5 s</span>
        </button>
        <button class="preset-tab ${state.tickKey === "tick_12" ? "is-active" : ""}" type="button" data-action="ch2-tick" data-tick="tick_12">
          <span class="preset-tab-title">盲走 12 拍</span>
          <span class="preset-tab-sub">t = +1.2 s (月牙明显)</span>
        </button>
      </div>

      <div class="toggle-row">
        <button class="toggle-pill ${state.showTracks ? "is-active" : ""}" type="button" data-action="ch2-toggle" data-key="showTracks">
          ${state.showTracks ? "✓ 显示 8 条分身随机轨迹" : "显示 8 条分身随机轨迹"}
        </button>
        <button class="toggle-pill ${state.showEllipse ? "is-active" : ""}" type="button" data-action="ch2-toggle" data-key="showEllipse">
          ${state.showEllipse ? "✓ 对比单椭圆近似" : "对比单椭圆近似"}
        </button>
      </div>

      <div class="inspect-card">
        <p class="inspect-title">每个分身独立抽到的运动误差（累计 ${snap.dt_sec.toFixed(1)} s）</p>
        <dl class="inspect-grid">
          <div><dt>速度扰动</dt><dd>±${ch2.r_std_v.toFixed(1)} m/s 随机误差</dd></div>
          <div><dt>角速度扰动</dt><dd>±${ch2.r_std_yaw_deg.toFixed(0)}°/s 随机误差</dd></div>
          <div><dt>分身群中心</dt><dd>(${snap.mean_xy[0].toFixed(2)}, ${snap.mean_xy[1].toFixed(2)}) m</dd></div>
          <div><dt>分布主轴 (a / b)</dt><dd>${snap.ell_1sigma.a.toFixed(2)} m / ${snap.ell_1sigma.b.toFixed(2)} m</dd></div>
        </dl>
      </div>`;

    const answered = state.answer !== null;
    html += `
      <section class="panel-block">
        <p class="panel-label">噪声注入机制判断</p>
        <p class="prompt">为什么每个分身要各自抽一份运动误差，而不是让所有分身都照同一份里程计读数走？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.answer === "same_u" ? "is-wrong" : ""}" type="button" data-action="ch2-answer" data-value="same_u">给一样的读数更好，所有分身整齐划一不会散开</button>
          <button class="choice ${answered ? "is-correct" : ""}" type="button" data-action="ch2-answer" data-value="indep_noise">独立抽误差，才能让暂时重合的分身重新散开，去覆盖真实打滑和转向误差可能落到的区域</button>
        </div>
      </section>`;

    if (!answered) {
      html += `<div class="hint-row"><button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button></div>`;
    } else {
      const msg =
        "同一位置上的分身如果都用完全相同的输入，就会永远叠在同一个点上，无法展开去探索可能落到的区域。让每个分身各自抽一份运动误差，它们才能分开，去覆盖真实打滑和转向误差的可能范围。";
      if (state.answer === "indep_noise") {
        html += state.helpUsed
          ? callout("neutral", `<strong>各自带噪，队伍才散得开。</strong>${msg}`)
          : callout("correct", `<strong>非常准确！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>整齐划一就退化成 1 条轨迹了！</strong>${msg}`);
      }
      html += deepDiveHtml(
        "再深入一点：为什么仓库里滤波器的 R 比真实仿真噪声 R_sim 设得更大？",
        "打开源码可见：真实环境噪声 <code>R_sim = diag([1.0, 30°])²</code>，而滤波器采样噪声设为 <code>R = diag([2.0, 40°])²</code>。适度放宽采样分布（Proposal Distribution）能确保即便遇到意外大扰动，粒子团边缘仍有分身覆盖在真值附近，避免全军覆没。"
      );
      html += checkHtml(index, state);
    }

    html += hintHtml(index, state);
    html += footerHtml(index);
    dom.coachContent.innerHTML = html;
  }

  /* ---------- Chapter 3 ---------- */

  function renderChapter3(index, state) {
    dom.canvasWrap.classList.remove("is-tall");
    const { ctx, width, height } = DRAW.prepareCanvas(dom.sceneCanvas);
    DRAW.drawChapter3(ctx, { x: 0, y: 0, w: width, h: height }, state);

    const ch3 = DATA.chapter3_weighting;
    const revealed = state.selectedId !== null;
    const picked = revealed ? ch3.candidates.find((c) => c.id === state.selectedId) : null;
    const best = ch3.candidates[ch3.best_id];

    setScene({
      kicker: "更新步 · 按距离吻合度打分",
      title: "真身先走一步，信标才说离它 8.20 米：哪个分身最可能？",
      caption: "绿色虚线弧及柔光带标出离 L0 恰好 8.20±0.20 米的范围；蓝色真身先走一步，信标才从它的新位置读到这个距离。",
      legend: [
        { swatch: "swatch-range", label: "离 L0 8.20m 的可能位置" },
        { swatch: "swatch-particle", label: "候选分身（点击画布选择）" },
        { swatch: "swatch-pf", label: "按吻合度合成的估计" },
        { swatch: "swatch-true", label: "真身（这一拍先走了一步）" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock("真身先走一步，信标才从它的新位置给出 8.20m 读数；每个分身也各自带噪走了一步，然后按自己的预测距离与这个读数比。再点击候选分身，看谁的权重最高。");
    html += callout(
      "neutral",
      "<strong>顺序别反：</strong>这一拍不是真身站着不动。先让真身按真实运动走一步、各分身按带噪运动走一步，再由信标从真身的新位置测距；最后才用这个读数给分身打分。"
    );

    html += `
      <div class="choice-row">
        ${ch3.candidates
          .map((c) => {
            let cls = "choice";
            if (revealed) {
              if (c.id === ch3.best_id) cls += " is-correct";
              else if (c.id === state.selectedId) cls += " is-wrong";
            }
            return `<button class="${cls}" type="button" data-action="ch3-pick" data-id="${c.id}">
              <strong>${c.label}</strong> (${c.x.toFixed(2)}, ${c.y.toFixed(2)})${
                revealed ? ` · w=${(c.norm_w * 100).toFixed(1)}%` : ""
              }
            </button>`;
          })
          .join("")}
      </div>`;

    if (!revealed) {
      html += `<div class="hint-row"><button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button></div>`;
    } else {
      const explain =
        `<code>P_A(2.10, 2.15)</code> 到 <code>L0(10, 0)</code> 的预测距离为 <code>8.187 m</code>，与实测 <code>8.200 m</code> 仅差 <strong>-0.013 m</strong>，高斯似然高达 <code>1.9907</code>，归一化后独占 <strong>91.8%</strong> 权重！`;
      if (state.selectedId === ch3.best_id) {
        html += state.helpUsed
          ? callout("neutral", `<strong>高斯钟形曲线指数级奖优罚劣。</strong>${explain}`)
          : callout("correct", `<strong>点选精准！</strong>${explain}`);
      } else {
        html += callout(
          "wrong",
          `<strong>你选的 ${picked.label} 预测距离为 ${picked.pred_d.toFixed(3)} m（残差 ${picked.dz >= 0 ? "+" : ""}${picked.dz.toFixed(3)} m），权重仅 ${(picked.norm_w * 100).toFixed(1)}%！</strong><br>${explain}`
        );
      }

      html += `
        <div class="toggle-row">
          <button class="toggle-pill ${state.showUnweighted ? "is-active" : ""}" type="button" data-action="ch3-toggle-unw">
            ${state.showUnweighted ? "✓ 对比无权重简单平均" : "对比无权重简单平均"}
          </button>
        </div>

        <div class="inspect-card">
          <p class="inspect-title">候选分身的得分榜</p>
          <dl class="inspect-grid">
            <div><dt>P_A 离读数的差 / 得分占比</dt><dd>${best.dz.toFixed(3)} m → ${(best.norm_w * 100).toFixed(2)}%</dd></div>
            <div><dt>P_B 与 P_D（各约 ±0.50m）</dt><dd>各占 4.12% 与 4.09%</dd></div>
            <div><dt>P_C 离读数差（约 -0.884m）</dt><dd>得分 0.00%（几乎没声音）</dd></div>
            <div><dt>按得分合成 vs 简单平均</dt><dd>(${ch3.weighted_mean[0].toFixed(2)}, ${ch3.weighted_mean[1].toFixed(2)}) vs (${ch3.unweighted_mean[0].toFixed(2)}, ${ch3.unweighted_mean[1].toFixed(2)})</dd></div>
          </dl>
        </div>`;

      html += whyBlock(
        "<p>高斯似然含指数项 <code>exp(-dz² / 2σ²)</code>：偏离 <code>4.4σ</code> 的离谱粒子 <code>P_C</code> 似然直接衰减近两万倍归零！因此执行矩阵乘法 <code>x_est = px.dot(pw.T)</code> 时，<code>P_C</code> 根本拉不动估计结果，<code>xEst</code> 稳稳落在最准的 <code>P_A</code> 身旁。</p>"
      );
      html += callout(
        "neutral",
        "<strong>带权分身群才是完整的后验。</strong>加权平均只是从它读出的一个位置；下一拍要用的，还是这群带分数的分身。"
      );
      html += deepDiveHtml(
        "再深入一点：仓库 calc_covariance 里的 1 / (1 - pw @ pw.T) 是什么？",
        "当样本权重不均匀时，直接算 <code>Σ w_i (x_i - x_est)(x_i - x_est)^T</code> 会低估总体方差（极端情况只剩 1 个粒子权重为 1 时分子变成 0）。乘上可靠性权重无偏修正系数 <code>1 / (1 - Σ w_i²)</code> 恰好与日常样本方差除以 <code>N - 1</code> 同源。"
      );
      html += checkHtml(index, state);
    }

    html += hintHtml(index, state);
    html += footerHtml(index);
    dom.coachContent.innerHTML = html;
  }

  /* ---------- Chapter 4: scoring → copying ---------- */

  function renderChapter4(index, state) {
    const view = state.viewMode === "copy" ? "copy" : "why";
    dom.canvasWrap.classList.add("is-tall");
    dom.sceneCanvas.style.cursor = "default";
    const { ctx, width, height } = DRAW.prepareCanvas(dom.sceneCanvas);

    if (view === "copy") {
      DRAW.drawChapter5Copy(ctx, { x: 0, y: 0, w: width, h: height }, state);
      setScene({
        kicker: "从分数到名额 · 复制是什么",
        title: state.copied
          ? "缩略例（N=8）：复制后，8 个新分身分数相同"
          : "缩略例（N=8）：复制前，8 个原始分身各有分数",
        caption: state.copied
          ? "复制的是位置的名额，不是把机器人变成几个；真实算法始终保持 100 个分身，这里缩成 8 个只是为了让副本看得清。"
          : "真实算法始终保持 100 个分身；这里缩成 8 个只是为了把复制过程画清楚。",
        legend: [
          { swatch: "swatch-particle", label: "原始分身与分数" },
          { swatch: "swatch-post-ell", label: "复制出的同位置副本" },
        ],
      });
    } else {
      DRAW.drawChapter4(ctx, { x: 0, y: 0, w: width, h: height }, { ...state, showResample: false });
      setScene({
        kicker: "先问：只打分、不复制会怎样",
        title: "只打分、不复制：2 秒后几乎只剩 1 个还在出力的分身",
        caption: "这里的“不复制”只是为了看清问题；问题看完后，第 2 个标签讲正常的复制动作。",
        legend: [
          { swatch: "swatch-true", label: "真实圆弧" },
          { swatch: "swatch-wrong-ell", label: "只打分、不复制的轨迹" },
        ],
      });
    }

    const ch4 = DATA.chapter4_resampling;
    const comb = ch4.comb;
    let html = questionHtml(index);
    html += `
      <div class="preset-tabs">
        <button class="preset-tab ${view === "why" ? "is-active" : ""}" type="button" data-action="ch4-view" data-view="why">
          <span class="preset-tab-title">① 先问：只打分、不复制会怎样</span>
          <span class="preset-tab-sub">看清为什么需要复制</span>
        </button>
        <button class="preset-tab ${view === "copy" ? "is-active" : ""}" type="button" data-action="ch4-view" data-view="copy">
          <span class="preset-tab-title">② 复制是什么：分数换份数</span>
          <span class="preset-tab-sub">N=8 缩略例 · 按按钮看名额</span>
        </button>
      </div>`;

    if (view === "copy") {
      html += purposeBlock("用一个 8 分身的缩略例子（真实算法仍保持 100 个）把分数复制成 8 份：看哪些位置多出副本、哪些位置没有副本、每个新分身的分数为什么重新变成一样。");
      html += callout(
        "neutral",
        "<strong>复制规则：</strong>分数高的区域自然多几个副本；分数低的区域少几个或没有副本。"
      );
      html += `
        <div class="action-row">
          <button class="button primary small" type="button" data-action="copy-toggle">
            ${state.copied ? "重看复制前" : "按分数复制成 8 份"}
          </button>
          <span class="demo-hint">复制的是“名额”，不是机器人本身</span>
        </div>`;
      html += callout(
        "neutral",
        "<strong>带权分身群才是完整的后验。</strong>加权平均只是从它读出的一个位置。为什么不围绕这个点重新撒 100 个？双峰时，均值可能落在两团中间的空心；如果选最高峰，又会丢掉另一团。按权重从整个分身群复制，才能保留圆环、双峰和月牙；下一拍的运动噪声再让队伍重新散开。"
      );
      if (state.copied) {
        html += `
          <div class="inspect-card">
            <p class="inspect-title">这次复制的账本（N=8 缩略例）</p>
            <dl class="inspect-grid">
              <div><dt>复制前真正出力的分身数</dt><dd>${comb.n_eff_before.toFixed(2)} / 8</dd></div>
              <div><dt>留下的位置</dt><dd>P3×3 · P5×3 · P4×1 · P7×1</dd></div>
              <div><dt>这一轮没有名额的位置</dt><dd>P1 · P2 · P6 · P8</dd></div>
              <div><dt>复制后每个新分身的分数</dt><dd>1/8 = 12.5%</dd></div>
            </dl>
          </div>`;
        html += whyBlock(
          "<p>复制不是把机器人复制成几个，而是给同一个候选位置多放几份“名额”：P5 原先有 41% 的话语权，就在新的 8 个名额里留下 3 份副本；P3 留下 3 份。原来的分数已经兑换成了份数，所以每个新分身都要重新拿回相同的 1/8 分。这个把分数换成份数、再重新均分的动作，也叫重采样。</p>"
        );
        html += checkHtml(index, state);
      }
    } else {
      html += purposeBlock("先看只打分、不复制时会发生什么：真正还在出力的分身数从 100 一路跌到 1。这是一个反例，不是算法的正常步骤。");
      html += `
        <div class="inspect-card">
          <p class="inspect-title">250 拍只打分、不复制的实测账本</p>
          <dl class="inspect-grid">
            <div><dt>全程平均位置误差</dt><dd>${ch4.rmse_no_resample.toFixed(3)} m</dd></div>
            <div><dt>t = 2.0 s 时真正出力的分身数</dt><dd>1.14 → 随后彻底跌至 1.00</dd></div>
            <div><dt>25 s 末尾真正出力的分身数</dt><dd>1.00</dd></div>
            <div><dt>这段实验里做了什么</dt><dd>每拍正常打分；没有重新分配份数</dd></div>
          </dl>
        </div>`;
      html += whyBlock(
        "<p>每一轮更新不是把分数清零重来，而是旧分数继续乘上新读数对这个位置的吻合度。连续几拍后，稍微差一点的分身会被反复乘小，分数越来越集中到少数分身上；于是加权平均也许还能给出一个位置，但真正能代表可能的队伍已经越来越单薄。</p>"
      );
      html += `
        <div class="action-row">
          <button class="button primary small" type="button" data-action="ch4-view" data-view="copy">那怎么办？看看复制 →</button>
        </div>`;
    }

    html += hintHtml(index, state);
    html += footerHtml(index);
    dom.coachContent.innerHTML = html;
  }

  /* ---------- Chapter 5: how to copy more stably ---------- */

  function renderChapter5(index, state) {
    dom.canvasWrap.classList.add("is-tall");
    dom.sceneCanvas.style.cursor = "default";
    const { ctx, width, height } = DRAW.prepareCanvas(dom.sceneCanvas);
    DRAW.drawChapter4(ctx, { x: 0, y: 0, w: width, h: height }, { ...state, viewMode: "comb" });

    const comb = DATA.chapter4_resampling.comb;
    setScene({
      kicker: "复制更稳 · 等距梳子",
      title: "缩略例（N=8）：谁复制几份的等距梳子",
      caption: "真实算法始终保持 100 个分身；这里用 8 个把累计分数条和梳齿画清楚。分数越高，条带越宽，被命中越多。",
      legend: [
        { swatch: "swatch-post-ell", label: "高分分身段 P3 / P5" },
        { swatch: "swatch-pf", label: "等距梳齿指针" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock("看一个 8 分身的缩略例子（真实算法仍为 N=100）里的累计分数条和等距梳齿：一次只抽一个随机起点，就能按分数比例复制，同时减少独立抽签的运气抖动。");
    html += `
      <div class="inspect-card">
        <p class="inspect-title">8 个分身的等距梳子账本（N=8 缩略例）</p>
        <dl class="inspect-grid">
          <div><dt>复制前真正出力的分身数</dt><dd>${comb.n_eff_before.toFixed(2)} / 8</dd></div>
          <div><dt>随机起点 u₀ / 固定齿距</dt><dd>${comb.u0.toFixed(3)} / ${comb.step.toFixed(3)}</dd></div>
          <div><dt>留下副本的位置</dt><dd>P3×3 · P5×3 · P4×1 · P7×1</dd></div>
          <div><dt>复制后真正出力的分身数</dt><dd>${comb.n_eff_after.toFixed(1)} / 8（全员分数相同）</dd></div>
        </dl>
      </div>`;
    html += whyBlock(
      "<p>如果每个名额都独立抽签，手气差时可能漏掉好位置。等距梳子只随机选一个起点，之后用固定间距扫过累计分数条：高分段自然被命中更多次，分数相同时每个位置也不会因为运气被误删。</p>"
    );
    html += checkHtml(index, state);
    html += hintHtml(index, state);
    html += footerHtml(index);
    dom.coachContent.innerHTML = html;
  }

  /* ---------- Chapter 6: closed loop ---------- */

  function renderChapter6(index, state) {
    dom.canvasWrap.classList.add("is-tall");
    dom.sceneCanvas.style.cursor = "default";
    const { ctx, width, height } = DRAW.prepareCanvas(dom.sceneCanvas);
    DRAW.drawChapter5(ctx, { x: 0, y: 0, w: width, h: height }, state);

    const ch5 = DATA.chapter5_closed_loop;
    const steps = ch5.steps;
    const cur = steps[state.stepIndex];

    setScene({
      kicker: `三拍闭环递推 · 第 ${cur.step} / ${steps.length} 拍 (t = ${cur.t.toFixed(1)} s)`,
      title: cur.did_resample
        ? "这拍分身太单一：按分数复制一批"
        : "这拍分数还均匀：先跳过复制",
      caption: "下方橙色虚线是“什么时候该复制”的门槛。",
      legend: [
        { swatch: "swatch-particle", label: "预测、打分后的分身" },
        { swatch: "swatch-post-ell", label: "复制后的分身与范围" },
        { swatch: "swatch-pf", label: "粒子滤波轨迹" },
        { swatch: "swatch-beacon", label: "距离信标" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock("按“撒点 → 打分 → 按需重采样”三拍微步推进，对比跌破 NTh=50 触发帧与高于 50 的跳过帧。");

    html += `
      <section class="panel-block">
        <p class="panel-label">当拍三微步拆解</p>
        <div class="micro-bar three">
        <button class="micro-btn ${state.phase === 1 ? "is-active" : "is-done"}" type="button" data-action="ch5-phase" data-phase="1">① 带噪撒点</button>
        <button class="micro-btn ${state.phase === 2 ? "is-active" : state.phase > 2 ? "is-done" : ""}" type="button" data-action="ch5-phase" data-phase="2">② 按距离打分</button>
        <button class="micro-btn ${state.phase === 3 ? "is-active" : ""}" type="button" data-action="ch5-phase" data-phase="3">③ 按需复制</button>
        </div>
      </section>

      <div class="action-row">
        <button class="button ghost small" type="button" data-action="ch5-step" data-delta="-1" ${state.stepIndex <= 0 ? "disabled" : ""}>← 上一拍</button>
        <button class="button primary small" type="button" data-action="ch5-next-micro">下一微步 →</button>
        <button class="button ghost small" type="button" data-action="ch5-step" data-delta="10" ${state.stepIndex >= steps.length - 1 ? "disabled" : ""}>快进 +1.0s</button>
      </div>

      <div class="toggle-row">
        <button class="toggle-pill ${cur.step === 40 ? "is-active" : ""}" type="button" data-action="ch5-jump" data-step="39">
          跳到第 40 拍（35.5 &lt; 50 重采样）
        </button>
        <button class="toggle-pill ${cur.step === 43 ? "is-active" : ""}" type="button" data-action="ch5-jump" data-step="42">
          跳到第 43 拍（61.8 ≥ 50 跳过）
        </button>
        <button class="toggle-pill ${state.fullView ? "is-active" : ""}" type="button" data-action="ch5-toggle-view">
          ${state.fullView ? "✓ 全局 25s 视野" : "切换全局 25s 视野"}
        </button>
      </div>

      <div class="inspect-card">
        <p class="inspect-title">t = ${cur.t.toFixed(1)} s 闭环事实账本（全程触发 ${ch5.resample_count} / 250 次）</p>
        <dl class="inspect-grid">
          <div><dt>当前视野内 RFID 信标</dt><dd>${cur.z.length} 颗（量程 ≤ 20m）</dd></div>
          <div><dt>当拍有效粒子数 N_eff</dt><dd>${cur.n_eff.toFixed(2)}（阈值 NTh = 50.0）</dd></div>
          <div><dt>重采样动作</dt><dd>${cur.did_resample ? "✓ 触发克隆并重置 0.01" : "— 跳过（保留原粒子与权重）"}</dd></div>
          <div><dt>瞬时定位误差</dt><dd>${cur.pos_err.toFixed(3)} m</dd></div>
        </dl>
      </div>`;

    const answered = state.answer !== null;
    html += `
      <section class="panel-block">
        <p class="panel-label">按需重采样设计判断</p>
        <p class="prompt">既然复制能让低分位置没有副本，为什么不在<strong>每一拍都复制</strong>，而要等到分身太单一时才做？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.answer === "cpu_only" ? "is-wrong" : ""}" type="button" data-action="ch5-answer" data-value="cpu_only">因为每拍复制太慢，算力开销太大</button>
          <button class="choice ${answered ? "is-correct" : ""}" type="button" data-action="ch5-answer" data-value="diversity">当各分身分数还均衡时，每拍都复制会过早丢掉暂时略偏的潜力分身，加速多样性枯竭</button>
        </div>
      </section>`;

    if (!answered) {
      html += `<div class="hint-row"><button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button></div>`;
    } else {
      const msg =
        "复制是一把双刃剑：分数集中时，它会把高分位置复制成多份、低分位置没有副本，原本不同的位置先被压成重复副本。下一拍，只有每个副本各自抽到足够的运动噪声，它们才会重新<strong>分化出新的偏差</strong>；如果噪声太窄，副本仍挤在同一小团里，分化不足，就会锁死在错误区域。设一道门槛，就是给“运动噪声重新分化”留时间：分数还均衡时先不复制，真正只剩少数分身出力时再复制。它防的是退化，保的是多样性。";
      if (state.answer === "diversity") {
        html += state.helpUsed
          ? callout("neutral", `<strong>兼顾防退化与保多样性。</strong>${msg}`)
          : callout("correct", `<strong>回答到位！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>复制不需要求矩阵逆，真正怕的是分身多样性丢失！</strong>${msg}`);
      }
      html += checkHtml(index, state);
    }

    html += hintHtml(index, state);
    html += footerHtml(index);
    dom.coachContent.innerHTML = html;
  }

  /* ---------- Chapter 7: tuning and selection ---------- */

  function summaryCardHtml() {
    return `
      <section class="summary-card" aria-labelledby="summary-title">
        <p class="eyebrow">规则卡</p>
        <h2 id="summary-title">粒子滤波定位的四句话</h2>
        <ol class="summary-list">
          <li><strong>群点破单峰：</strong>用 <code>NP</code> 个带权状态样本代替单个椭圆，原生表达纯测距圆环、弯月牙与对称多峰分布。</li>
          <li><strong>直推免偏导：</strong>预测步给每个粒子独立叠加控制扰动 <code>R</code> 并直接跑非线性运动方程，无需推导雅可比矩阵。</li>
          <li><strong>似然定话语：</strong>更新步对多信标观测残差累乘高斯似然并归一化，加权均值 <code>px · pw^T</code> 让高吻合粒子主导估计。</li>
          <li><strong>复制防退化，撒宽防贫化：</strong>只打分不复制会让分数集中；复制把高分位置换成多份、所有新分身重置均分，再用 <code>N_eff &lt; NTh</code> 决定何时复制；预测噪声 <code>R</code> 切忌过窄，谨防粒子贫化跟丢。</li>
        </ol>
        <p class="next-lesson">
          <strong>已上线课程串联回看：</strong><br>
          • 路径规划：<a class="inline-link" href="../dijkstra/index.html" data-external="true">1. Dijkstra</a> → <a class="inline-link" href="../a-star/index.html" data-external="true">2. A*</a> · <a class="inline-link" href="../rrt/index.html" data-external="true">5. RRT</a> → <a class="inline-link" href="../rrt-star/index.html" data-external="true">6. RRT*</a><br>
          • 路径跟踪：<a class="inline-link" href="../pure-pursuit/index.html" data-external="true">3. Pure Pursuit</a> → <a class="inline-link" href="../stanley/index.html" data-external="true">4. Stanley</a><br>
          • 概率定位与建图：<a class="inline-link" href="../ekf/index.html" data-external="true">7. EKF 扩展卡尔曼滤波</a> → <strong>8. 粒子滤波定位（本课）</strong> → <a class="inline-link" href="../lidar-to-grid-map/index.html" data-external="true">9. 激光雷达占据栅格建图</a>
        </p>
        <div class="action-row" style="margin-top: 12px;">
          <button class="button ghost small" type="button" data-action="go-overview">回到概览</button>
        </div>
      </section>`;
  }

  function renderChapter7(index, state) {
    dom.canvasWrap.classList.add("is-tall");
    dom.sceneCanvas.style.cursor = "default";
    const { ctx, width, height } = DRAW.prepareCanvas(dom.sceneCanvas);
    DRAW.drawChapter6(ctx, { x: 0, y: 0, w: width, h: height }, state);

    const exps = DATA.chapter6_experiments;
    const list = state.expGroup === "np" ? exps.by_np : exps.by_r;
    const revealed = state.prediction !== null;
    const curRun = revealed
      ? list.find((r) => r.key === state.focusKey) || list[1]
      : list[1];

    setScene({
      kicker: "单变量受控调参 · 固定同一组距离观测与里程计序列",
      title:
        state.expGroup === "np"
          ? "实验一 · 只改分身数量（对比 12 稀疏抖动 vs 100 默认 vs 400 边际递减）"
          : "实验二 · 只改运动扰动大小（对比缩到 8% 跟丢 vs 默认）",
      caption: "下方同步看实时位置误差。",
      legend: [
        { swatch: "swatch-true", label: "真实圆弧" },
        { swatch: "swatch-pf", label: "当前实验参数轨迹" },
        { swatch: "swatch-post-ell", label: "默认基线对照" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock("先预测把运动扰动缩到极小的后果，再切换分身数量与运动扰动两组单变量实验，收束选型原则。");

    if (!revealed) {
      html += `
        <section class="panel-block">
          <p class="panel-label">先预测再揭示</p>
          <p class="prompt">真实里程计存在明显打滑。如果工程师把预测时的运动扰动缩到极小（让 100 个分身每拍紧抱成米粒大小的一小团），25 秒跟踪会发生什么？</p>
          <div class="choice-row stacked">
            <button class="choice" type="button" data-action="ch6-predict" data-value="super_accurate">分身更集中，定位误差会比默认参数还要小一半</button>
            <button class="choice" type="button" data-action="ch6-predict" data-value="deprivation">发生“跟丢”：窄团漏掉了机器人真实拐弯位置，复制来复制去只在错误的小团里打转，最后彻底跟丢目标</button>
          </div>
        </section>
        <div class="hint-row">
          <button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button>
        </div>`;
    } else {
      const msg =
        "看左侧红线：扰动缩到 8% 时，分身团张不开；一旦真车因打滑拐得急了一点，<strong>没有任何分身落在真车附近</strong>！复制来复制去也只能在错误的窄团里打转，误差飙升至 <strong>8.319 m（平均误差 5.040 m）</strong>；默认扰动的全程平均误差仅 <strong>0.153 m</strong>！";
      if (state.prediction === "deprivation") {
        html += state.helpUsed
          ? callout("neutral", `<strong>警惕粒子贫化（Particle Deprivation）。</strong>${msg}`)
          : callout("correct", `<strong>判断太准了！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>恰恰相反，红线彻底飞出圆弧跟丢了！</strong>${msg}`);
      }

      html += `
        <div class="preset-tabs">
          <button class="preset-tab ${state.expGroup === "r" ? "is-active" : ""}" type="button" data-action="ch6-group" data-group="r">
            <span class="preset-tab-title">实验二：只改运动噪声 R</span>
            <span class="preset-tab-sub">固定仓库默认 NP = 100</span>
          </button>
          <button class="preset-tab ${state.expGroup === "np" ? "is-active" : ""}" type="button" data-action="ch6-group" data-group="np">
            <span class="preset-tab-title">实验一：只改粒子数 NP</span>
            <span class="preset-tab-sub">固定仓库默认 1.0 × R</span>
          </button>
        </div>

        <div class="preset-tabs three">
          ${list
            .map(
              (r) => `
            <button class="preset-tab ${!r.is_default ? "is-warn" : ""} ${state.focusKey === r.key ? "is-active" : ""}" type="button" data-action="ch6-focus" data-focus="${r.key}">
              <span class="preset-tab-title">${r.label.split("（")[0]}</span>
              <span class="preset-tab-sub">RMSE ${r.rmse.toFixed(3)}m</span>
            </button>`
            )
            .join("")}
        </div>

        <div class="inspect-card">
          <p class="inspect-title">${curRun.label}（${curRun.sub}）</p>
          <dl class="inspect-grid">
            <div><dt>全程均方根误差 RMSE</dt><dd>${curRun.rmse.toFixed(3)} m</dd></div>
            <div><dt>全场最大瞬时误差</dt><dd>${curRun.max_err.toFixed(3)} m</dd></div>
            <div><dt>25s 末尾瞬时误差</dt><dd>${curRun.final_err.toFixed(3)} m</dd></div>
            <div><dt>重采样触发次数 / 算力比</dt><dd>${curRun.resample_count} 次 / ${(curRun.np / 100).toFixed(2)}× 默认算力</dd></div>
          </dl>
        </div>`;

      html += whyBlock(
        "<p><strong>算力与维度权衡：</strong>切到“只改粒子数 NP”可见，从 <code>NP=12</code> 升到 <code>100</code> 让 RMSE 从 <code>0.434 m</code> 大幅降到 <code>0.153 m</code>；但再花 4 倍算力升到 <code>NP=400</code>，RMSE 仅微降 <code>0.008 m</code>（蒙特卡洛收敛率 <code>O(1/√NP)</code> 边际递减）。</p>"
      );
      html += checkHtml(index, state);

      const checkDone =
        state.checkChoice === CHAPTERS[index].check.answer || state.checkRevealed;
      if (checkDone) {
        html += summaryCardHtml();
      }
    }

    html += hintHtml(index, state);
    html += footerHtml(index);
    dom.coachContent.innerHTML = html;
  }

  /* ---------- Main Dispatch ---------- */

  function renderLesson() {
    const idx = appState.chapterIndex;
    const ch = CHAPTERS[idx];
    const state = appState.chapters[idx];

    dom.lessonTitle.textContent = ch.title;
    dom.chapterPosition.textContent = `第 ${idx + 1} 章 / 共 ${CHAPTERS.length} 章`;

    dom.chapterList.querySelectorAll(".chapter-link").forEach((btn, bIdx) => {
      btn.classList.toggle("is-active", bIdx === idx);
    });

    renderRuleRail(activeRuleStep(idx, state));

    if (idx === 0) renderChapter1(idx, state);
    else if (idx === 1) renderChapter2(idx, state);
    else if (idx === 2) renderChapter3(idx, state);
    else if (idx === 3) renderChapter4(idx, state);
    else if (idx === 4) renderChapter5(idx, state);
    else if (idx === 5) renderChapter6(idx, state);
    else renderChapter7(idx, state);
  }

  function syncModeUI() {
    const isOverview = appState.mode === "overview";
    dom.overviewView.classList.toggle("is-hidden", !isOverview);
    dom.lessonView.classList.toggle("is-hidden", isOverview);
    dom.modeButtons.forEach((btn) => {
      const target = btn.dataset.action === "mode-overview" ? "overview" : "lesson";
      btn.classList.toggle("is-active", target === appState.mode);
    });
    if (isOverview) renderOverview();
    else renderLesson();
  }

  function openDeepLinkedChapter() {
    const match = window.location.hash.match(/^#chapter-(\d+)$/);
    if (!match) return;
    const index = Number(match[1]) - 1;
    if (!Number.isInteger(index) || index < 0 || index >= CHAPTERS.length) return;
    appState.mode = "lesson";
    appState.chapterIndex = index;
    syncModeUI();
    window.scrollTo({ top: 0, behavior: "auto" });
  }

  /* ---------- Canvas Direct Hit-Testing (Chapter 3) ---------- */

  dom.sceneCanvas.addEventListener("mousemove", (ev) => {
    if (appState.mode !== "lesson" || appState.chapterIndex !== 2) {
      dom.sceneCanvas.style.cursor = "default";
      return;
    }
    const hit = DRAW.hitTestChapter3(ev.clientX, ev.clientY, dom.sceneCanvas);
    dom.sceneCanvas.style.cursor = hit !== null ? "pointer" : "default";
  });

  dom.sceneCanvas.addEventListener("click", (ev) => {
    if (appState.mode !== "lesson" || appState.chapterIndex !== 2) return;
    const hit = DRAW.hitTestChapter3(ev.clientX, ev.clientY, dom.sceneCanvas);
    if (hit !== null) {
      const st = appState.chapters[2];
      st.helpUsed = false;
      st.selectedId = hit;
      renderLesson();
    }
  });

  /* ---------- Delegated Click Events ---------- */

  document.addEventListener("click", (ev) => {
    const target = ev.target.closest("[data-action]");
    if (!target) return;
    const action = target.dataset.action;

    if (action === "go-overview" || action === "mode-overview") {
      ev.preventDefault();
      appState.mode = "overview";
      syncModeUI();
      window.scrollTo({ top: 0, behavior: "smooth" });
      return;
    }

    if (action === "mode-lesson" || action === "start-lesson") {
      ev.preventDefault();
      if (action === "start-lesson") appState.chapterIndex = 0;
      appState.mode = "lesson";
      syncModeUI();
      window.scrollTo({ top: 0, behavior: "smooth" });
      return;
    }

    if (action === "open-chapter") {
      appState.chapterIndex = Number(target.dataset.chapter) || 0;
      appState.mode = "lesson";
      syncModeUI();
      window.scrollTo({ top: 0, behavior: "smooth" });
      return;
    }

    const idx = appState.chapterIndex;
    const state = appState.chapters[idx];

    if (action === "reset-chapter") {
      appState.chapters[idx] = createInitialChapterStates()[idx];
      renderLesson();
      return;
    }

    if (action === "prev-chapter" && idx > 0) {
      appState.chapterIndex = idx - 1;
      renderLesson();
      window.scrollTo({ top: 0, behavior: "smooth" });
      return;
    }

    if (action === "next-chapter" && idx < CHAPTERS.length - 1) {
      appState.chapterIndex = idx + 1;
      renderLesson();
      window.scrollTo({ top: 0, behavior: "smooth" });
      return;
    }

    if (action === "toggle-hint") {
      state.hintOpen = !state.hintOpen;
      renderLesson();
      return;
    }

    if (action === "check-answer") {
      state.checkChoice = Number(target.dataset.choice);
      renderLesson();
      return;
    }

    if (action === "reveal-check") {
      state.checkRevealed = true;
      renderLesson();
      return;
    }

    if (action === "show-answer") {
      state.helpUsed = true;
      if (idx === 0) state.answer = "keep_both";
      else if (idx === 1) state.answer = "indep_noise";
      else if (idx === 2) state.selectedId = DATA.chapter3_weighting.best_id;
      else if (idx === 5) state.answer = "diversity";
      else if (idx === 6) {
        state.prediction = "deprivation";
        state.expGroup = "r";
        state.focusKey = "r_tiny";
      }
      renderLesson();
      return;
    }

    if (action === "ch1-mode") {
      state.beaconMode = target.dataset.mode;
      renderLesson();
      return;
    }
    if (action === "ch1-toggle-ekf") {
      state.showWrongEkf = !state.showWrongEkf;
      renderLesson();
      return;
    }
    if (action === "ch1-answer") {
      state.helpUsed = false;
      state.answer = target.dataset.value;
      renderLesson();
      return;
    }

    if (action === "ch2-tick") {
      state.tickKey = target.dataset.tick;
      renderLesson();
      return;
    }
    if (action === "ch2-toggle") {
      const k = target.dataset.key;
      state[k] = !state[k];
      renderLesson();
      return;
    }
    if (action === "ch2-answer") {
      state.helpUsed = false;
      state.answer = target.dataset.value;
      renderLesson();
      return;
    }

    if (action === "ch3-pick") {
      state.helpUsed = false;
      state.selectedId = Number(target.dataset.id);
      renderLesson();
      return;
    }
    if (action === "ch3-toggle-unw") {
      state.showUnweighted = !state.showUnweighted;
      renderLesson();
      return;
    }

    if (action === "copy-toggle") {
      if (idx === 3) {
        state.copied = !state.copied;
        renderLesson();
      }
      return;
    }

    if (action === "ch4-view") {
      state.viewMode = target.dataset.view === "copy" ? "copy" : "why";
      renderLesson();
      return;
    }

    if (action === "ch5-phase") {
      state.phase = Number(target.dataset.phase);
      renderLesson();
      return;
    }
    if (action === "ch5-next-micro") {
      if (state.phase < 3) {
        state.phase += 1;
      } else if (state.stepIndex < DATA.chapter5_closed_loop.steps.length - 1) {
        state.stepIndex += 1;
        state.phase = 1;
      }
      renderLesson();
      return;
    }
    if (action === "ch5-step") {
      const maxIdx = DATA.chapter5_closed_loop.steps.length - 1;
      state.stepIndex = Math.max(0, Math.min(maxIdx, state.stepIndex + Number(target.dataset.delta)));
      state.phase = 3;
      renderLesson();
      return;
    }
    if (action === "ch5-jump") {
      state.stepIndex = Number(target.dataset.step);
      state.phase = 3;
      renderLesson();
      return;
    }
    if (action === "ch5-toggle-view") {
      state.fullView = !state.fullView;
      renderLesson();
      return;
    }
    if (action === "ch5-answer") {
      state.helpUsed = false;
      state.answer = target.dataset.value;
      renderLesson();
      return;
    }

    if (action === "ch6-predict") {
      state.helpUsed = false;
      state.prediction = target.dataset.value;
      state.expGroup = "r";
      state.focusKey = "r_tiny";
      renderLesson();
      return;
    }
    if (action === "ch6-group") {
      state.expGroup = target.dataset.group;
      state.focusKey = state.expGroup === "np" ? "np_12" : "r_tiny";
      renderLesson();
      return;
    }
    if (action === "ch6-focus") {
      state.focusKey = target.dataset.focus;
      renderLesson();
      return;
    }
  });

  window.addEventListener("resize", () => {
    if (appState.mode === "overview") renderOverview();
    else renderLesson();
  });
  window.addEventListener("hashchange", openDeepLinkedChapter);

  renderStaticLists();
  syncModeUI();
  openDeepLinkedChapter();
})();
