/* Interactive state & six-chapter guided flow for the Particle Filter wireframe.
 * Zero persistence: no localStorage/sessionStorage writes; reload returns to Overview.
 */
(() => {
  "use strict";

  const DATA = window.PF_WIREFRAME;
  const DRAW = window.PFDraw;

  const RULE_STEPS = [
    "初始化 NP 个均权粒子 (w = 1/NP)",
    "预测步：独立抽样控制扰动跑非线性方程",
    "更新步：测距高斯似然连乘并求加权均值",
    "按需重采样：若 N_eff < NTh 则等距克隆重置均权",
  ];

  const CHAPTERS = [
    {
      id: "beyond_single_ellipse",
      shortTitle: "当分布不再是一个椭圆",
      title: "当不确定性不再是一个椭圆",
      question: "RFID 信标只返回距离 d、不返回方向角。此时机器人的可能位置长什么样？硬套单椭圆 EKF 会发生什么？",
      hint: "切到“2 颗对称信标”，打开橙色“显示强行拟合的单椭圆”：看两团真实候选正中间的 (10, 5) 到底有没有粒子。",
      check: {
        prompt: "相比 EKF 用“均值向量 + 协方差矩阵”表示分布，粒子滤波用一簇离散带权样本表示概率分布的核心优势是什么？",
        options: [
          "永远只需要 1 个样本点就能达到零误差",
          "天然能表达圆环、弯曲月牙、对称双峰/多峰等任意非高斯分布，不会把分离的多个猜想错误平均到空心处",
          "完全不需要外部传感器观测就能消除里程计长期漂移",
        ],
        answer: 1,
        explanation:
          "参数化的单个高斯椭圆只有一个中心峰值；而非参数化的粒子群可以把分身同时驻留在圆环或两处对称交点上，等新观测到来后再自然消歧。",
      },
    },
    {
      id: "predict_without_jacobian",
      shortTitle: "预测步：带噪试走免偏导",
      title: "预测步：不用雅可比，让粒子各自带噪试走",
      question: "上一课 EKF 为了过 cos(yaw)/sin(yaw) 弯道专门求了雅可比矩阵 J_f。粒子滤波一行偏导都不写，怎么传递不确定性？",
      hint: "切到“连续盲走 12 拍 (1.2s)”，打开“对比单椭圆近似”，观察紫色粒子群如何贴着真实圆弧自然弯成月牙。",
      check: {
        prompt: "在仓库 pf_localization 的预测步中，非线性运动方程 motion_model 是怎样被调用的？",
        options: [
          "必须在当前加权均值处求一阶偏导雅可比矩阵",
          "无需任何线性化，给每个粒子独立抽样带噪控制量 ud 后，直接代入原始非线性 motion_model 逐个往前算一步",
          "把所有三角函数近似成线性常数",
        ],
        answer: 1,
        explanation:
          "蒙特卡洛方法的魅力正在于“样本直推”：再复杂的非线性动力学，只要能对单个确定状态正向仿真一步，100 个带噪样本走完就自动拼出了非线性后验云！",
      },
    },
    {
      id: "importance_weight",
      shortTitle: "重要性权重：测距似然打分",
      title: "重要性权重：谁猜的距离更准，谁的嗓门就更大",
      question: "信标 L0(10, 0) 传来实测距离 d_obs = 8.20 m 时，怎样给远近不同的粒子打分并算出融合位置 xEst？",
      hint: "绿色虚线弧代表距 L0 恰好 8.20 m 的等距线——直接点击画布上最贴近绿色虚线弧的那颗候选粒子！",
      check: {
        prompt: "同一拍同时观测到多颗独立 RFID 信标时，仓库代码 w = w * gauss_likelihood(dz, sigma) 为什么把各信标的似然相乘而非相加？",
        options: [
          "只有同时吻合所有信标距离约束（交集）的粒子才在真值附近；只要对任一信标残差很大，近零似然一乘就会将其一票否决",
          "纯粹为了放大数字避免浮点数变小",
          "相加和相乘归一化后的权重完全相同",
        ],
        answer: 0,
        explanation:
          "条件独立观测的联合似然等于各信标似然之积（逻辑“与”）：相乘能让多道测距圆环的交点脱颖而出，而仅吻合单道圆环的幻影点迅速被压零。",
      },
    },
    {
      id: "degeneracy_and_resampling",
      shortTitle: "粒子退化与低方差重采样",
      title: "粒子退化与低方差重采样",
      question: "既然加权平均已经能算出准位置，为什么还要“重采样”？如果永远只改权重、不淘汰粒子会发生什么灾难？",
      hint: "先看“退化灾难对照”底部红线 N_eff 跌到 1.0 的后果，再切到“8 粒子等距梳子放大镜”看高分粒子怎样被克隆。",
      check: {
        prompt: "相比“独立转 NP 次轮盘赌”的朴素随机抽样，仓库采用的等距梳子低方差重采样（Low-Variance Resampling）有何优势？",
        options: [
          "只需生成 1 个随机起点 u₀，复杂度 O(NP)，采样方差最小；尤其当所有粒子等权重时每齿必中一格，绝不无故误删粒子",
          "每执行一次都会让粒子总数自动翻倍",
          "不需要计算累积权重和 cumsum",
        ],
        answer: 0,
        explanation:
          "一把固定间距 1/NP 的梳子扫过累积权重条，既严格保证期望拷贝数正比于权重 w_i，又消除了独立轮盘赌因手气波动意外丢掉好粒子的抖动。",
      },
    },
    {
      id: "closed_loop_neff",
      shortTitle: "闭环呼吸与 N_eff 阈值",
      title: "闭环呼吸：撒点—打分—按需重采样",
      question: "把“带噪试走 → 似然打分 → 检查 N_eff < 50 按需重采样”串成闭环时，为什么有的拍重采样、有的拍跳过？",
      hint: "分别点“跳到第 40 拍 (N_eff=35.5)”与“跳到第 43 拍 (N_eff=61.8)”，在微步 ② / ③ 对比粒子云与底部 N_eff 曲线。",
      check: {
        prompt: "在默认参数 NP = 100, NTh = 50.0 下，若某拍归一化后算得有效粒子数 N_eff = 64.2，pf_localization 会怎样处理？",
        options: [
          "立即重采样并把权重全部重置为 0.01",
          "不触发重采样，直接保留当前 100 个粒子的位置 px 和非均匀权重 pw 进入下一拍继续累乘",
          "丢弃权重较小的 50 个粒子",
        ],
        answer: 1,
        explanation:
          "N_eff = 64.2 ≥ NTh(50) 说明仍有超过六成粒子在有效分担概率质量；此时跳过重采样能避免过度克隆带来的样本同质化（多样性枯竭）。",
      },
    },
    {
      id: "np_r_and_selection_guide",
      shortTitle: "NP/R 调参与算法选型",
      title: "粒子数 NP、运动噪声 R 与 EKF vs PF 选择指南",
      question: "粒子越多越划算吗？如果把预测采样噪声 R 调得极小（让粒子紧抱成团），为什么反而会彻底跟丢机器人？",
      hint: "揭示预测后，在实验二对比 0.08×R（粒子贫化跟丢 8.3m）与 1.0×R（仓库默认 0.15m）的轨迹分离过程。",
      check: {
        prompt: "综合第 7 课 EKF 与第 8 课粒子滤波（PF），下列工程选型原则哪项最准确？",
        options: [
          "状态维度越高（例如 30 维机械臂全身状态），粒子滤波越比 EKF 节省算力",
          "低维定位（如平面 3~4 维）遇到多峰模糊、纯测距圆环或全局绑架恢复时优先选粒子滤波；状态维度较高且误差近似单峰高斯时优先选高效率的 EKF/UKF",
          "粒子滤波中把预测运动噪声 R 设为 0 可以获得最高定位精度",
        ],
        answer: 1,
        explanation:
          "粒子滤波以算力换表达自由度：在二维平面百余粒子即可轻松搞定多峰非高斯，但维数升高时填满空间所需粒子数呈指数爆炸，此时参数化高斯滤波（EKF/UKF）更具效率优势。",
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
        viewMode: "degeneracy",
        answer: null,
        helpUsed: false,
        hintOpen: false,
        checkChoice: null,
        checkRevealed: false,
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
    if (index === 3) return 3;
    if (index === 4) {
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
      kicker: "非高斯后验几何 · RFID 纯距离观测 (无方位角)",
      title: "1 信标圆环 → 2 信标对称双峰 → 3 信标唯一单峰",
      caption: "对比紫色离散粒子云与橙色虚线单椭圆高斯近似。",
      legend: [
        { swatch: "swatch-beacon", label: "RFID 测距信标" },
        { swatch: "swatch-range", label: "等距测距圆环 d" },
        { swatch: "swatch-particle", label: "高似然粒子群" },
        { swatch: "swatch-wrong-ell", label: "单椭圆高斯近似" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock("切换启用 1 / 2 / 3 颗 RFID 测距信标，观察粒子云如何自然表达圆环与双峰，对比单椭圆为何错位。");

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
        "在证据不足以区分左右镜像时，诚实的概率表达就是<strong>同时押注两头</strong>！一旦下一拍驶入 <code>L2(0, 15)</code> 量程，右侧幻影团因距离不符（<code>18.87 m ≠ 10.77 m</code>）瞬间被淘汰，左团真身无缝胜出。";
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
      kicker: "预测步 Predict · 蒙特卡洛正向传播",
      title: "100 个粒子各自掷骰子走非线性 motion_model，自然弯成月牙",
      caption: "无需推导任何偏导数矩阵 J_f。",
      legend: [
        { swatch: "swatch-post-ell", label: "初始粒子团" },
        { swatch: "swatch-particle", label: "带噪试走后的粒子与朝向" },
        { swatch: "swatch-true", label: "无噪名义圆弧" },
        { swatch: "swatch-wrong-ell", label: "对比单椭圆近似" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock("切换连续盲走 1 / 5 / 12 拍，观察每个粒子抽样控制噪声 R 后直接通过精确运动方程形成的弯曲月牙云。");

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
          ${state.showTracks ? "✓ 显示 8 条单粒子随机轨迹" : "显示 8 条单粒子随机轨迹"}
        </button>
        <button class="toggle-pill ${state.showEllipse ? "is-active" : ""}" type="button" data-action="ch2-toggle" data-key="showEllipse">
          ${state.showEllipse ? "✓ 对比单椭圆近似" : "对比单椭圆近似"}
        </button>
      </div>

      <div class="inspect-card">
        <p class="inspect-title">仓库 pf_localization 随机输入采样（累计 ${snap.dt_sec.toFixed(1)} s）</p>
        <dl class="inspect-grid">
          <div><dt>速度抽样扰动 √R[0,0]</dt><dd>±${ch2.r_std_v.toFixed(1)} m/s 高斯白噪</dd></div>
          <div><dt>角速度抽样扰动 √R[1,1]</dt><dd>±${ch2.r_std_yaw_deg.toFixed(0)}°/s 高斯白噪</dd></div>
          <div><dt>粒子云均值坐标</dt><dd>(${snap.mean_xy[0].toFixed(2)}, ${snap.mean_xy[1].toFixed(2)}) m</dd></div>
          <div><dt>1σ 散布主轴 (a / b)</dt><dd>${snap.ell_1sigma.a.toFixed(2)} m / ${snap.ell_1sigma.b.toFixed(2)} m</dd></div>
        </dl>
      </div>`;

    const answered = state.answer !== null;
    html += `
      <section class="panel-block">
        <p class="panel-label">噪声注入机制判断</p>
        <p class="prompt">为什么 <code>pf_localization</code> 在预测步必须给每个粒子加上<strong>各自独立抽取</strong>的随机扰动 <code>randn()</code>，而不能把同一个控制读数 <code>u_d</code> 原封不动赋给所有 100 个粒子？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.answer === "same_u" ? "is-wrong" : ""}" type="button" data-action="ch2-answer" data-value="same_u">给一样的 u_d 更好，所有粒子整齐划一不会散开</button>
          <button class="choice ${answered ? "is-correct" : ""}" type="button" data-action="ch2-answer" data-value="indep_noise">若所有粒子用完全相同的输入，原本重合的克隆粒子会永远叠在同一个点上，无法探索真实车轮打滑与转向误差覆盖的可能区域</button>
        </div>
      </section>`;

    if (!answered) {
      html += `<div class="hint-row"><button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button></div>`;
    } else {
      const msg =
        "尤其在重采样之后，许多粒子是复制自同一母体的“双胞胎”（初始坐标一模一样）！只有让每个分身在预测步各自掷骰子尝试略微不同的车速和转角，粒子群才能重新散开去捕捉真实机器人的落点。";
      if (state.answer === "indep_noise") {
        html += state.helpUsed
          ? callout("neutral", `<strong>独立扰动赋予样本探索力。</strong>${msg}`)
          : callout("correct", `<strong>非常准确！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>整齐划一就退化成 1 个航迹推算点了！</strong>${msg}`);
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
      kicker: "更新步 Weight · 高斯似然打分与加权估计",
      title: "画布点选预测：实测距离 d_obs = 8.20m 时谁拿最高权重？",
      caption: "绿色虚线弧及柔光带标出距 L0(10.0, 0.0) 8.20±0.20m 区域。",
      legend: [
        { swatch: "swatch-range", label: "测距等距弧 d_obs = 8.20m" },
        { swatch: "swatch-particle", label: "候选粒子（点击画布选择）" },
        { swatch: "swatch-pf", label: "加权输出 xEst = px·pw^T" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock("直接点击左侧画布中的候选粒子 P_A ~ P_D（或下方按钮），预测谁的测距残差最小、归一化似然权重最高。");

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
          <p class="inspect-title">gauss_likelihood(dz, σ=0.20m) 完整计分榜</p>
          <dl class="inspect-grid">
            <div><dt>P_A 残差 / 归一化权重</dt><dd>${best.dz.toFixed(3)} m → ${(best.norm_w * 100).toFixed(2)}%</dd></div>
            <div><dt>P_B 与 P_D (±0.50m ≈ 2.5σ)</dt><dd>各占 4.12% 与 4.09%</dd></div>
            <div><dt>P_C 残差 (-0.884m ≈ 4.4σ)</dt><dd>权重 0.00%（几乎静音）</dd></div>
            <div><dt>加权 xEst vs 简单平均</dt><dd>(${ch3.weighted_mean[0].toFixed(2)}, ${ch3.weighted_mean[1].toFixed(2)}) vs (${ch3.unweighted_mean[0].toFixed(2)}, ${ch3.unweighted_mean[1].toFixed(2)})</dd></div>
          </dl>
        </div>`;

      html += whyBlock(
        "<p>高斯似然含指数项 <code>exp(-dz² / 2σ²)</code>：偏离 <code>4.4σ</code> 的离谱粒子 <code>P_C</code> 似然直接衰减近两万倍归零！因此执行矩阵乘法 <code>x_est = px.dot(pw.T)</code> 时，<code>P_C</code> 根本拉不动估计结果，<code>xEst</code> 稳稳落在最准的 <code>P_A</code> 身旁。</p>"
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

  /* ---------- Chapter 4 ---------- */

  function renderChapter4(index, state) {
    dom.canvasWrap.classList.add("is-tall");
    dom.sceneCanvas.style.cursor = "default";
    const { ctx, width, height } = DRAW.prepareCanvas(dom.sceneCanvas);
    DRAW.drawChapter4(ctx, { x: 0, y: 0, w: width, h: height }, state);

    const ch4 = DATA.chapter4_resampling;
    const comb = ch4.comb;

    setScene(
      state.viewMode === "comb"
        ? {
            kicker: "低方差等距重采样 re_sampling · O(NP) 确定性比例克隆",
            title: "一把齿距 1/NP 的等距梳子：克隆高权粒子、淘汰僵尸、重置均权",
            caption: "高权段宽度大必中多齿；微权窄缝自然漏过归零。",
            legend: [
              { swatch: "swatch-post-ell", label: "高权重粒子段 P3 / P5" },
              { swatch: "swatch-pf", label: "等距抽样梳齿指针" },
            ],
          }
        : {
            kicker: "粒子退化灾难对照 · 开启 vs 关闭 re_sampling",
            title: "不重采样 2 秒内 99 个粒子权重归零，定位误差暴涨 15.7 倍",
            caption: "下方同步对比有效粒子数 N_eff(t) = 1 / Σw_i²。",
            legend: [
              { swatch: "swatch-true", label: "真实圆弧" },
              { swatch: "swatch-pf", label: "开启重采样 (RMSE 0.153m)" },
              { swatch: "swatch-wrong-ell", label: "关闭重采样退化轨迹 (RMSE 2.409m)" },
            ],
          }
    );

    let html = questionHtml(index);
    html += purposeBlock("先在退化对照图看清“99% 僵尸粒子”灾难，再切到 8 粒子等距梳子放大镜看清优胜劣汰与权重重置。");

    html += `
      <div class="preset-tabs">
        <button class="preset-tab ${state.viewMode === "degeneracy" ? "is-active" : ""}" type="button" data-action="ch4-view" data-view="degeneracy">
          <span class="preset-tab-title">① 25s 退化灾难对照</span>
          <span class="preset-tab-sub">对比关闭 vs 开启重采样</span>
        </button>
        <button class="preset-tab ${state.viewMode === "comb" ? "is-active" : ""}" type="button" data-action="ch4-view" data-view="comb">
          <span class="preset-tab-title">② 等距梳子放大镜</span>
          <span class="preset-tab-sub">8 粒子克隆淘汰全拆解</span>
        </button>
      </div>

      <div class="inspect-card">
        <p class="inspect-title">${state.viewMode === "comb" ? "8 粒子等距梳子抽样账本" : "250 拍开启 vs 关闭重采样实测账本"}</p>
        <dl class="inspect-grid">
          ${
            state.viewMode === "comb"
              ? `
            <div><dt>重采样前有效粒子数 N_eff</dt><dd>${comb.n_eff_before.toFixed(2)} / 8</dd></div>
            <div><dt>随机起点 u₀ / 固定齿距</dt><dd>${comb.u0.toFixed(3)} / ${comb.step.toFixed(3)}</dd></div>
            <div><dt>优胜克隆份数</dt><dd>P3×3, P5×3, P4×1, P7×1</dd></div>
            <div><dt>重置权重后 N_eff</dt><dd>${comb.n_eff_after.toFixed(1)} / 8（全员 w'=0.125）</dd></div>`
              : `
            <div><dt>开启重采样位置 RMSE</dt><dd>${ch4.rmse_with_resample.toFixed(3)} m（稳健锁住真值）</dd></div>
            <div><dt>关闭重采样位置 RMSE</dt><dd>${ch4.rmse_no_resample.toFixed(3)} m（恶化 15.7 倍）</dd></div>
            <div><dt>关闭重采样 t=2.0s 时 N_eff</dt><dd>1.14 → 随后彻底跌至 1.00</dd></div>
            <div><dt>开启重采样全程 N_eff 范围</dt><dd>始终保持在 50 ~ 100 健康带</dd></div>`
          }
        </dl>
      </div>`;

    const answered = state.answer !== null;
    html += `
      <section class="panel-block">
        <p class="panel-label">不重复记账判断</p>
        <p class="prompt">等距梳子把高权粒子 <code>P5(w=0.41)</code> 复制成 3 份新分身后，为什么源码最后一行必须写 <code>pw = np.zeros((1, NP)) + 1.0 / NP</code> 把所有新粒子权重重置为相等的 <code>1 / NP</code>？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.answer === "keep_old" ? "is-wrong" : ""}" type="button" data-action="ch4-answer" data-value="keep_old">其实保留旧权重 0.41 更准，重置只是为了省内存</button>
          <button class="choice ${answered ? "is-correct" : ""}" type="button" data-action="ch4-answer" data-value="reset_equal">因为原来的高权重已经兑换成了“3 倍的克隆人数占比 (3/8 ≈ 0.375)”；若不重置回均权，就等于把同一份历史观测重复乘了两遍</button>
        </div>
      </section>`;

    if (!answered) {
      html += `<div class="hint-row"><button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button></div>`;
    } else {
      const msg =
        "重采样本质上是把“<strong>少数几个大权重粒子</strong>”等价改写成“<strong>同一位置处好几个等权重粒子</strong>”：概率分布没变，但原本浪费在远方 99 个零权重僵尸身上的算力，下一拍全部调回真值附近干活了！";
      if (state.answer === "reset_equal") {
        html += state.helpUsed
          ? callout("neutral", `<strong>权重兑换为样本密度。</strong>${msg}`)
          : callout("correct", `<strong>透彻！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>保留旧权重会导致概率严重失真！</strong>${msg}`);
      }
      html += checkHtml(index, state);
    }

    html += hintHtml(index, state);
    html += footerHtml(index);
    dom.coachContent.innerHTML = html;
  }

  /* ---------- Chapter 5 ---------- */

  function renderChapter5(index, state) {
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
        ? `本拍 N_eff = ${cur.n_eff.toFixed(2)} < 50：触发低方差重采样聚拢粒子`
        : `本拍 N_eff = ${cur.n_eff.toFixed(2)} ≥ 50：跳过重采样以保留粒子多样性`,
      caption: "下方橙色虚线为按需重采样门槛 NTh = NP / 2 = 50。",
      legend: [
        { swatch: "swatch-particle", label: "预测/加权粒子云" },
        { swatch: "swatch-post-ell", label: "重采样后粒子与 2σ 椭圆" },
        { swatch: "swatch-pf", label: "粒子滤波轨迹 xEst" },
        { swatch: "swatch-beacon", label: "RFID 测距信标" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock("按“撒点 → 打分 → 按需重采样”三拍微步推进，对比跌破 NTh=50 触发帧与高于 50 的跳过帧。");

    html += `
      <section class="panel-block">
        <p class="panel-label">当拍三微步拆解</p>
        <div class="micro-bar three">
          <button class="micro-btn ${state.phase === 1 ? "is-active" : "is-done"}" type="button" data-action="ch5-phase" data-phase="1">① 带噪撒点</button>
          <button class="micro-btn ${state.phase === 2 ? "is-active" : state.phase > 2 ? "is-done" : ""}" type="button" data-action="ch5-phase" data-phase="2">② 似然打分</button>
          <button class="micro-btn ${state.phase === 3 ? "is-active" : ""}" type="button" data-action="ch5-phase" data-phase="3">③ 按需重采样</button>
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
        <p class="prompt">既然重采样能消灭僵尸粒子，为什么仓库代码不干脆<strong>每一拍都无条件执行重采样</strong>，而要加一道 <code>if N_eff &lt; NTh:</code> 门槛？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.answer === "cpu_only" ? "is-wrong" : ""}" type="button" data-action="ch5-answer" data-value="cpu_only">纯粹因为重采样需要算矩阵求逆，电脑算不动</button>
          <button class="choice ${answered ? "is-correct" : ""}" type="button" data-action="ch5-answer" data-value="diversity">当各粒子权重还很均衡时（N_eff ≥ 50），每拍强行重采样会过早淘汰暂时略偏的潜力粒子，加速“样本枯竭（丧失多样性）”</button>
        </div>
      </section>`;

    if (!answered) {
      html += `<div class="hint-row"><button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button></div>`;
    } else {
      const msg =
        "重采样是一把双刃剑：它在<strong>未来</strong>会通过预测噪声增加新多样性，但在<strong>当下那一瞬</strong>一定会减少不同粒子的种类数！设 <code>NTh = NP / 2</code> 正是经典的工程平衡点：只在退化真正抬头时才出手干预。";
      if (state.answer === "diversity") {
        html += state.helpUsed
          ? callout("neutral", `<strong>兼顾防退化与保多样性。</strong>${msg}`)
          : callout("correct", `<strong>回答到位！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>重采样没有矩阵求逆（仅 O(NP)），真正怕的是损失粒子多样性！</strong>${msg}`);
      }
      html += checkHtml(index, state);
    }

    html += hintHtml(index, state);
    html += footerHtml(index);
    dom.coachContent.innerHTML = html;
  }

  /* ---------- Chapter 6 ---------- */

  function summaryCardHtml() {
    return `
      <section class="summary-card" aria-labelledby="summary-title">
        <p class="eyebrow">规则卡</p>
        <h2 id="summary-title">粒子滤波定位的四句话</h2>
        <ol class="summary-list">
          <li><strong>群点破单峰：</strong>用 <code>NP</code> 个带权状态样本代替单个椭圆，原生表达纯测距圆环、弯月牙与对称多峰分布。</li>
          <li><strong>直推免偏导：</strong>预测步给每个粒子独立叠加控制扰动 <code>R</code> 并直接跑非线性运动方程，无需推导雅可比矩阵。</li>
          <li><strong>似然定话语：</strong>更新步对多信标观测残差累乘高斯似然并归一化，加权均值 <code>px · pw^T</code> 让高吻合粒子主导估计。</li>
          <li><strong>梳子防退化，撒宽防贫化：</strong>靠 <code>N_eff &lt; NTh</code> 等距重采样淘汰僵尸粒子；预测噪声 <code>R</code> 切忌过窄，谨防粒子贫化跟丢。</li>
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

  function renderChapter6(index, state) {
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
      kicker: "单变量受控调参 · 固定同一 RFID 观测与里程计序列",
      title:
        state.expGroup === "np"
          ? "实验一 · 只改粒子数 NP（对比 12 稀疏抖动 vs 100 默认 vs 400 边际递减）"
          : "实验二 · 只改预测噪声倍率 R（对比 0.08×R 粒子贫化跟丢 vs 1.0×R 默认）",
      caption: "上方看全局轨迹跟踪，下方同步对比实时欧氏位置误差。",
      legend: [
        { swatch: "swatch-true", label: "真实圆弧" },
        { swatch: "swatch-pf", label: "当前实验参数轨迹" },
        { swatch: "swatch-post-ell", label: "默认基线对照 (NP=100, 1.0×R)" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock("先预测把运动抽样噪声 R 缩得极窄的后果，再切换 NP 与 R 两组单变量实验收束选型原则。");

    if (!revealed) {
      html += `
        <section class="panel-block">
          <p class="panel-label">先预测再揭示</p>
          <p class="prompt">真实里程计存在明显打滑噪声。如果工程师把滤波器预测抽样标准差缩到极小的 <code>0.08 × R</code>（让 100 个粒子每拍紧抱成米粒大小的一小团），25 秒跟踪会发生什么？</p>
          <div class="choice-row stacked">
            <button class="choice" type="button" data-action="ch6-predict" data-value="super_accurate">粒子更集中，定位误差会比默认参数还要小一半</button>
            <button class="choice" type="button" data-action="ch6-predict" data-value="deprivation">发生“粒子贫化”：窄团漏掉了机器人真实拐弯位置，重采样在错误窄团内反复近亲繁殖，最终彻底跟丢目标</button>
          </div>
        </section>
        <div class="hint-row">
          <button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button>
        </div>`;
    } else {
      const msg =
        "看左侧红线：<code>0.08 × R</code> 时粒子云张不开，一旦真车因打滑拐得急了一点，<strong>没有任何一颗粒子落在真车附近</strong>！重采样只能在错误的窄团里死循环复制，误差飙升至 <strong>8.319 m（RMSE 5.040 m）</strong>；而适度宽敞的默认 <code>1.0 × R</code> 全程 RMSE 仅 <strong>0.153 m</strong>！";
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
    else renderChapter6(idx, state);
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
      else if (idx === 3) state.answer = "reset_equal";
      else if (idx === 4) state.answer = "diversity";
      else if (idx === 5) {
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

    if (action === "ch4-view") {
      state.viewMode = target.dataset.view;
      renderLesson();
      return;
    }
    if (action === "ch4-answer") {
      state.helpUsed = false;
      state.answer = target.dataset.value;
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

  renderStaticLists();
  syncModeUI();
})();
