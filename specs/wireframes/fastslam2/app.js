/* Interactive state & six-chapter guided flow for the FastSLAM 2.0 wireframe.
 * Zero persistence: no localStorage/sessionStorage writes; reload returns to Overview.
 */
(() => {
  "use strict";

  const DATA = window.FASTSLAM2_WIREFRAME;
  const DRAW = window.FastSlam2Draw;

  const RULE_STEPS = [
    "预测步：注入运动扰动推进先验位姿",
    "打分与修图：算权重 w 并收缩 2×2 路标",
    "观测牵引 (2.0 核心)：唤醒 Hv 融合精度拉回位姿",
    "按需重采样：N_eff < NTH 连人带图克隆",
  ];

  const CHAPTERS = [
    {
      id: "blind_proposal_bottleneck",
      shortTitle: "盲撒脱靶 vs 观测引导提议",
      title: "FastSLAM 1.0 的软肋：“蒙眼瞎跳再听哨”为什么浪费粒子？",
      question: "当轮子里程计很糙（灰圈很宽）、而激光传感器很准（绿弧极窄）时，FastSLAM 1.0 在预测步蒙眼乱撒会发生什么惨剧？",
      hint: "来回切换“FastSLAM 1.0 纯里程计盲撒”与“FastSLAM 2.0 观测引导牵引”，数一数落在绿色高似然窄带里的绿点数量变化！",
      check: {
        prompt: "从条件概率视角看，FastSLAM 2.0 的位姿提议分布相比 FastSLAM 1.0 最核心的改进是什么？",
        options: [
          "1.0 只根据控制输入盲撒 P(x_t | x_{t-1}, u_t)；2.0 把当拍最新传感器观测 z_t 也融入提议分布 P(x_t | x_{1:t-1}, u_{1:t}, z_{1:t}) 主动引导粒子落点",
          "2.0 取消了粒子滤波，改回使用单张 19×19 联合协方差矩阵",
          "2.0 在预测步直接把里程计噪声设为 0",
        ],
        answer: 0,
        explanation:
          "提前让提议分布“偷看一眼”当前观测 z_t，使每一颗采样粒子都精准投放在后验高概率峰区，彻底扭转了少粒子与准传感器下的脱靶浪费！",
      },
    },
    {
      id: "particle_p_and_hv_jacobian",
      shortTitle: "新武器：self.P 与雅可比 Hv",
      title: "多出来的两件新武器：self.P 位姿协方差与沉睡苏醒的 Hv",
      question: "在 fast_slam1.py 里算出来却白白闲置的 2×3 矩阵 Hv，在 fast_slam2.py 里是怎样把路标残差翻译成车体修正方向的？",
      hint: "依次点击“车向东 +1m”“车向北 +1m”“车原地左转 +15°”，观察右侧 Hv 高亮列与 -Hf 的精确反号对称关系！",
      check: {
        prompt: "车体雅可比矩阵第 3 列为 Hv[:, 2] = [∂r/∂θ, ∂b/∂θ]^T = [0.0, -1.0]^T。这意味着当某颗粒子距离完全测准（Δr=0）、仅夹角偏了 Δb 时，proposal_sampling 主要修正什么？",
        options: [
          "把粒子沿视线推远 5 米",
          "主要原地旋转修正该粒子的车头朝向 yaw，而几乎不破坏已经准确的中心位置",
          "只修改路标编号而不改任何状态",
        ],
        answer: 1,
        explanation:
          "Hv[0, 2] = 0 表明原地转头不改距离，Hv[1, 2] = -1 表明车头每左转 1° 相对夹角就减小 1°——因此角度残差能精准逆向掰正粒子航向！",
      },
    },
    {
      id: "precision_fusion_pull",
      shortTitle: "信息矩阵精度相加与位姿牵引",
      title: "信息矩阵精度融合：proposal_sampling 怎样把粒子拽向真值？",
      question: "源码里两行核心式 P = inv(Hv.T @ Sfi @ Hv + Pi) 与 x += P @ Hv.T @ Sfi @ dz 背后的物理直觉是什么？",
      hint: "切换开关叠加“传感器窄弧约束”与“精度融合结果”，看灰色漂移大椭圆如何缩窄并滑入绿色窄弧中心！",
      check: {
        prompt: "根据矩阵求逆引理（Woodbury 恒等式），proposal_sampling 中的信息矩阵更新在数学上等价于什么操作？",
        options: [
          "等价于把先验位姿和路标坐标简单求算术平均",
          "完全等价于以粒子先验 (x_pred, P) 为预测、以路标观测残差 dz（协方差 Sf、雅可比 Hv）为测量的一次 3×3 扩展卡尔曼滤波（EKF）位姿更新",
          "等价于丢弃里程计，直接把车瞬移到路标中心上",
        ],
        answer: 1,
        explanation:
          "信息形式（Precision Form）与标准卡尔曼增益形式严格等价，且面对多颗可见路标时只需把各路标的信息矩阵 Hv_i^T Sf_i⁻¹ Hv_i 累加即可！",
      },
    },
    {
      id: "canvas_pull_prediction",
      shortTitle: "画布点选：预测谁被拉得最猛",
      title: "画布点选预测：四颗处境不同的粒子，谁会被拉得最猛？",
      question: "同样面对中心路标，画布四角 P_A ~ P_D 拥有不同的先验方差 P、路标方差 Pf 或残差 dz——直接点击画布预测谁移动步长最大！",
      hint: "想一想拔河比赛：什么时候粒子“自己最愿意听劝（P 宽）”而且“对面路标证据最硬（Pf 小、残差大）”？",
      check: {
        prompt: "为什么当被观测路标刚建不久、自身协方差 Pf 很大时（如左下角 P_B），proposal_sampling 几乎不会用它来大幅拉动机器人位姿？",
        options: [
          "因为 Sf = Hf · Pf · Hf^T + Q 随 Pf 增大而显著变大，求逆后观测精度 Sf⁻¹ 趋近于 0——一颗连自己在哪都没定准的路标无权乱拽车体",
          "因为代码规定左下角象限禁止更新",
          "因为 Pf 越大机器人质量越重",
        ],
        answer: 0,
        explanation:
          "Sf 同时囊括了路标自身不确定度与传感器误差，自动实现了“老锚点强力纠偏、模糊新标温柔观望”的自洽贝叶斯加权！",
      },
    },
    {
      id: "five_step_pipeline",
      shortTitle: "五步“车图双修”单拍流水线",
      title: "单拍五步“车图双修”流水线与源码实现约定",
      question: "对比 FastSLAM 1.0“只修路标不挪车”，FastSLAM 2.0 在重采样之前插入第 ④ 步 proposal_sampling 给粒子团带来了什么改变？",
      hint: "点到“④ proposal_sampling”并勾选“叠加 1.0 冻结灰点对照”，直观看到 18 颗粒子如何在重采样前主动向蓝星聚拢！",
      check: {
        prompt: "在仓库 fast_slam2.py 中，proposal_sampling 只执行确定性均值修正 x += P @ Hv.T @ Sfi @ dz 而未额外叠加高斯随机项，为什么 100 颗粒子依然保持不同位置而不会缩成同一个点？",
        options: [
          "因为第 ① 步 predict_particles 已经为每颗粒子独立抽样注入了运动控制噪声 randn @ R^0.5，各粒子带着不同先验进入牵引步，更新后仍保持合理散布",
          "因为每颗粒子看到的传感器读数 z 不同",
          "其实所有粒子在第 2 拍就已经完全重合了",
        ],
        answer: 0,
        explanation:
          "预测步的独立控制扰动提供了先验样本散布，而 proposal_sampling 将整片散布团向观测高似然流形平移压缩，兼顾了命中率与样本多样性。",
      },
    },
    {
      id: "head_to_head_experiments",
      shortTitle: "少粒子与高精传感正面对决",
      title: "少粒子极限 NP=5 与高精传感器 0.25×Q：1.0 vs 2.0 终极同台",
      question: "同一组 500 拍传感器数据：当算力只够开 5 颗粒子或换装高精度传感器时，FastSLAM 2.0 能赢 1.0 多少？滤波 SLAM 的下一站去哪？",
      hint: "揭示预测后，依次切换 NP=5（-60.4%）、NP=20（-49.0%）、0.25×Q（-65.3%）与 NP=100 四组双算法同台曲线！",
      check: {
        prompt: "尽管 FastSLAM 2.0 极大改善了单拍提议效率，但作为在线粒子滤波方法，为什么现代超大规模激光/视觉 SLAM 进一步演进到了图优化（Graph-Based SLAM）？",
        options: [
          "粒子滤波随时步推进不断重采样，早期位姿早已固化失去多样性（历史祖先退化），难以像图优化那样保留整条历史轨迹通过稀疏非线性最小二乘做全局弯曲平差",
          "因为 FastSLAM 2.0 无法处理超过 4 颗路标",
          "因为图优化完全不需要里程计或传感器",
        ],
        answer: 0,
        explanation:
          "从 EKF-SLAM（稠密高斯滤波）→ FastSLAM 1.0/2.0（粒子分解滤波）→ Graph-SLAM（全轨迹稀疏图优化），构成了现代 SLAM 演进的黄金主脉络！",
      },
    },
  ];

  function createInitialChapterStates() {
    return [
      {
        mode: "fs2",
        showPullArrows: true,
        answer: null,
        helpUsed: false,
        hintOpen: false,
        checkChoice: null,
        checkRevealed: false,
      },
      {
        modeIdx: 2, // Default highlight dyaw_pos (+15 deg -> -15 deg)
        answer: null,
        helpUsed: false,
        hintOpen: false,
        checkChoice: null,
        checkRevealed: false,
      },
      {
        showSensor: true,
        showFused: true,
        answer: null,
        helpUsed: false,
        hintOpen: false,
        checkChoice: null,
        checkRevealed: false,
      },
      {
        pickedId: null,
        helpUsed: false,
        hintOpen: false,
        checkChoice: null,
        checkRevealed: false,
      },
      {
        stageKey: "proposal",
        showFs1Ghost: true,
        answer: null,
        helpUsed: false,
        hintOpen: false,
        checkChoice: null,
        checkRevealed: false,
      },
      {
        pairKey: "np_5",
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
        feedback = `<div class="check-feedback">${callout("wrong", "<strong>再想一想：</strong>对照左侧观测窄带、Hv 矩阵与精度融合箭头，可重选或点“先看解释”。")}</div>`;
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

  function activeRuleStep(index) {
    if (index === 0) return 0;
    if (index === 1 || index === 2 || index === 3) return 2;
    if (index === 4) return 2;
    return 3;
  }

  function renderRuleRail(stepIdx) {
    dom.ruleRail.innerHTML =
      `<span class="rule-rail-title">FastSLAM 2.0 主循环</span>` +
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

    const ch1 = DATA.chapter1_proposal;
    setScene({
      kicker: "提议分布失配 Proposal Mismatch · 32 颗粒子单拍命运对照",
      title: "盲撒只有 7/32 命中似然窄带 vs 观测引导 32/32 全员拉入高似然区！",
      caption: "绿色圆弧带为高精度传感器允许的高似然区，灰虚线椭圆为里程计撒点范围。",
      legend: [
        { swatch: "swatch-true", label: "真实位姿峰值" },
        { swatch: "swatch-ell", label: "传感器高似然窄弧带" },
        { swatch: "swatch-lm-est", label: "命中有效粒子" },
        { swatch: "swatch-particle", label: "盲撒脱靶废票粒子" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock("切换 FastSLAM 1.0 盲撒与 FastSLAM 2.0 观测牵引，观察高精度传感器下粒子有效命中率的悬殊差距。");

    html += `
      <div class="preset-tabs">
        <button class="preset-tab is-warn ${state.mode === "fs1" ? "is-active" : ""}" type="button" data-action="ch1-mode" data-mode="fs1">
          <span class="preset-tab-title">FastSLAM 1.0 (盲撒)</span>
          <span class="preset-tab-sub">仅 ${ch1.hits_fs1}/${ch1.total_demo} 命中 · 78% 浪费</span>
        </button>
        <button class="preset-tab ${state.mode === "fs2" ? "is-active" : ""}" type="button" data-action="ch1-mode" data-mode="fs2">
          <span class="preset-tab-title">FastSLAM 2.0 (观测牵引)</span>
          <span class="preset-tab-sub">${ch1.hits_fs2}/${ch1.total_demo} 全员命中甜蜜区!</span>
        </button>
      </div>`;

    if (state.mode === "fs2") {
      html += `
        <div class="toggle-row">
          <button class="toggle-pill ${state.showPullArrows ? "is-active" : ""}" type="button" data-action="ch1-arrows">
            ${state.showPullArrows ? "✓ 显示盲撒原位与牵引箭头" : "显示盲撒原位与牵引箭头"}
          </button>
        </div>`;
    }

    html += `
      <div class="inspect-card">
        <p class="inspect-title">单拍 32 粒子样本效率实算对比（σ_r=0.45m, σ_b=2.5°）</p>
        <dl class="inspect-grid">
          <div><dt>1.0 落入高似然带粒子数</dt><dd>${ch1.hits_fs1} / ${ch1.total_demo} 颗 (21.9%)</dd></div>
          <div><dt>2.0 经牵引后命中粒子数</dt><dd>${ch1.hits_fs2} / ${ch1.total_demo} 颗 (100.0%!)</dd></div>
          <div><dt>1.0 脱靶沦为废票比例</dt><dd>78.1%（重采样瞬间枯竭）</dd></div>
          <div><dt>2.0 核心新增函数</dt><dd>proposal_sampling(p, z, Q)</dd></div>
        </dl>
      </div>`;

    const answered = state.answer !== null;
    html += `
      <section class="panel-block">
        <p class="panel-label">失配场景判断</p>
        <p class="prompt">在什么硬件组合下，FastSLAM 1.0“只靠里程计盲撒”的缺陷会暴露得最严重，最迫切需要升级到 FastSLAM 2.0？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.answer === "perfect_odo" ? "is-wrong" : ""}" type="button" data-action="ch1-answer" data-value="perfect_odo">里程计精度极高丝毫不差，而传感器满是噪声根本看不清的时候</button>
          <button class="choice ${answered ? "is-correct" : ""}" type="button" data-action="ch1-answer" data-value="peaked_sensor">轮式里程计打滑漂移较大（先验云很宽），而激光/视觉传感器精度很高（似然峰极窄），或嵌入式算力只够开极少粒子时</button>
        </div>
      </section>`;

    if (!answered) {
      html += `<div class="hint-row"><button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button></div>`;
    } else {
      const msg =
        "现实中的移动机器人恰恰就是“糙轮子（地面打滑、偏航零偏）+ 准激光（厘米级测距）”！FastSLAM 2.0 让观测主动把粒子拉进窄似然带，使几颗粒子就能干成以前上百颗粒子的活！";
      if (state.answer === "peaked_sensor") {
        html += state.helpUsed
          ? callout("neutral", `<strong>宽先验遇上窄似然峰正是 2.0 的主战场。</strong>${msg}`)
          : callout("correct", `<strong>判断精准！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>反啦！如果里程计本身极准，盲撒就能命中；恰恰是“轮子糙、激光准”时盲撒才会大面积脱靶！</strong>${msg}`);
      }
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

    const ch2 = DATA.chapter2_jacobians;
    const mode = ch2.perturb_modes[state.modeIdx] || ch2.perturb_modes[2];

    setScene({
      kicker: "源码增量解剖 · compute_jacobians 中的双雅可比矩阵",
      title: "8-6-10 标准几何：看 2×3 车体雅可比 Hv 如何把位姿微扰映射为观测变化",
      caption: "右侧高亮列对应当前选中的车体自由度微扰 (∂/∂x, ∂/∂y, ∂/∂θ)。",
      legend: [
        { swatch: "swatch-grey", label: "原车位 (6, 3, 35°)" },
        { swatch: "swatch-lm-est", label: "微扰后车位与新视线" },
        { swatch: "swatch-rfid", label: "路标 (14, 9) · d=10m" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock("切换机器人东移、北移、左转三种动作，对照右侧 Hv 矩阵三列数值与 Hf 的对称关系。");

    const btnLabels = [
      { idx: 0, t: "① 东移 Δx=+1m", s: "第 1 列 [-0.80, +0.06]" },
      { idx: 1, t: "② 北移 Δy=+1m", s: "第 2 列 [-0.60, -0.08]" },
      { idx: 2, t: "③ 左转 Δθ=+15°", s: "第 3 列 [0.00, -1.00]" },
    ];
    html += `
      <div class="preset-tabs three">
        ${btnLabels
          .map(
            (b) => `
          <button class="preset-tab ${state.modeIdx === b.idx ? "is-active" : ""}" type="button" data-action="ch2-mode" data-idx="${b.idx}">
            <span class="preset-tab-title">${b.t}</span>
            <span class="preset-tab-sub">${b.s}</span>
          </button>`
          )
          .join("")}
      </div>

      <div class="inspect-card">
        <p class="inspect-title">${mode.title} 线性化响应说明</p>
        <p style="margin:0 0 8px;font-size:12.5px;color:var(--ink-2);">${mode.desc}</p>
        <dl class="inspect-grid">
          <div><dt>基准距离 d / 相对夹角 b</dt><dd>${ch2.dist_d.toFixed(1)} m / ${ch2.bearing_deg.toFixed(2)}°</dd></div>
          <div><dt>Hv 预测变化 [Δr, Δb]</dt><dd>[${mode.dr >= 0 ? "+" : ""}${mode.dr.toFixed(2)} m, ${mode.db_deg >= 0 ? "+" : ""}${mode.db_deg.toFixed(2)}°]</dd></div>
        </dl>
      </div>`;

    const answered = state.answer !== null;
    html += `
      <section class="panel-block">
        <p class="panel-label">几何对称性洞察</p>
        <p class="prompt">看右侧上下两个矩阵：为什么车体雅可比前两列 <code>Hv[:, 0:2] = [[-0.8, -0.6], [+0.06, -0.08]]</code> 刚好等于路标雅可比 <code>Hf</code> 的相反数？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.answer === "coincidence" ? "is-wrong" : ""}" type="button" data-action="ch2-answer" data-value="coincidence">只是 (6, 3) 这个特殊坐标点的数字巧合，换个位置就不相等了</button>
          <button class="choice ${answered ? "is-correct" : ""}" type="button" data-action="ch2-answer" data-value="rel_symmetry">相对位移精确反对称！因为 dx = m_x - x，路标不动而车往东走 1 米，与车不动而路标往西退 1 米，在相对传感器看来完全等价！</button>
        </div>
      </section>`;

    if (!answered) {
      html += `<div class="hint-row"><button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button></div>`;
    } else {
      const msg =
        "在 <code>fast_slam1.py</code> 里，作者写 <code>compute_jacobians</code> 时其实已经算出了 <code>Hv</code>，只是 1.0 不改车位姿所以没用上；到了 <code>fast_slam2.py</code>，这把沉睡的钥匙瞬间打通了“用路标残差反推修正机器人位姿”的通道！";
      if (state.answer === "rel_symmetry") {
        html += state.helpUsed
          ? callout("neutral", `<strong>相对几何决定了 ∂z/∂x = -∂z/∂m。</strong>${msg}`)
          : callout("correct", `<strong>通透！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>对任意坐标恒成立！因为距离只取决于差值 (m - x)！</strong>${msg}`);
      }
      html += checkHtml(index, state);
    }

    html += hintHtml(index, state);
    html += footerHtml(index);
    dom.coachContent.innerHTML = html;
  }

  /* ---------- Chapter 3 ---------- */

  function renderChapter3(index, state) {
    dom.canvasWrap.classList.remove("is-tall");
    dom.sceneCanvas.style.cursor = "default";
    const { ctx, width, height } = DRAW.prepareCanvas(dom.sceneCanvas);
    DRAW.drawChapter3(ctx, { x: 0, y: 0, w: width, h: height }, state);

    const ch3 = DATA.chapter3_fusion;
    setScene({
      kicker: "单粒子高斯乘积 · proposal_sampling 逐项实算",
      title: "里程计漂移先验 (误差 2.06m) + 老锚点观测 → 一拍拉回至 0.78m 并掰正车头！",
      caption: "左下角展示源码第 210-211 行的信息矩阵加法公式。",
      legend: [
        { swatch: "swatch-grey", label: "漂移先验 (x_pred, P)" },
        { swatch: "swatch-ell", label: "锚点观测高似然弧" },
        { swatch: "swatch-lm-est", label: "精度融合后 (x_new, P_new)" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock("开关叠加“传感器观测弧带”与“精度融合结果”，看清两份不确定证据如何折中合成新位姿。");

    html += `
      <div class="toggle-row">
        <button class="toggle-pill ${state.showSensor ? "is-active" : ""}" type="button" data-action="ch3-toggle" data-key="showSensor">
          ${state.showSensor ? "✓ 锚点观测约束弧带" : "锚点观测约束弧带"}
        </button>
        <button class="toggle-pill ${state.showFused ? "is-active" : ""}" type="button" data-action="ch3-toggle" data-key="showFused">
          ${state.showFused ? "✓ 精度融合后 (x_new, P_new)" : "精度融合后 (x_new, P_new)"}
        </button>
      </div>

      <div class="inspect-card">
        <p class="inspect-title">单粒子 proposal_sampling 前后实算账本</p>
        <dl class="inspect-grid">
          <div><dt>先验位姿误差 / 航向误差</dt><dd>${ch3.prior_err.toFixed(3)} m / ${ch3.prior_yaw_err_deg.toFixed(1)}°</dd></div>
          <div><dt>融合后位姿误差 / 航向误差</dt><dd>${ch3.post_err.toFixed(3)} m (-62%) / +${ch3.post_yaw_err_deg.toFixed(1)}°</dd></div>
          <div><dt>主动牵引位移 / 转角</dt><dd>${ch3.pull_dist.toFixed(3)} m / +${ch3.pull_dyaw_deg.toFixed(1)}°</dd></div>
          <div><dt>椭圆短半轴收缩 (1.5σ)</dt><dd>${ch3.prior_ell.b.toFixed(2)} m → ${ch3.post_ell.b.toFixed(2)} m</dd></div>
        </dl>
      </div>`;

    const answered = state.answer !== null;
    html += `
      <section class="panel-block">
        <p class="panel-label">精度相加物理直觉</p>
        <p class="prompt">把协方差求逆变成精度矩阵 <code>Pi = P⁻¹</code>，再与观测信息矩阵 <code>Hv^T · Sf⁻¹ · Hv</code> 直接相加求逆，体现了什么融合法则？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.answer === "wider" ? "is-wrong" : ""}" type="button" data-action="ch3-answer" data-value="wider">融合的信息越多，不确定椭圆反而越变越大</button>
          <button class="choice ${answered ? "is-correct" : ""}" type="button" data-action="ch3-answer" data-value="precision_add">独立证据合并时“总确定度 = 先验确定度 + 观测确定度”：合并后的椭圆一定比原先更紧，且新均值自动偏向确定度更高（方差更小）的一方！</button>
        </div>
      </section>`;

    if (!answered) {
      html += `<div class="hint-row"><button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button></div>`;
    } else {
      const msg =
        "注意看左侧绿色椭圆形状：沿视线测距方向（径向）收缩得最紧（<code>1.66m → 1.02m</code>），而垂直视线的切向相对宽一些——完全忠实反映了单路标极坐标观测的几何信息结构！";
      if (state.answer === "precision_add") {
        html += state.helpUsed
          ? callout("neutral", `<strong>精度相加等价于高斯乘积收缩。</strong>${msg}`)
          : callout("correct", `<strong>理解到位！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>正定精度矩阵相加后求逆，方差只会收缩变紧！</strong>${msg}`);
      }
      html += checkHtml(index, state);
    }

    html += hintHtml(index, state);
    html += footerHtml(index);
    dom.coachContent.innerHTML = html;
  }

  /* ---------- Chapter 4 ---------- */

  function renderChapter4(index, state) {
    dom.canvasWrap.classList.remove("is-tall");
    const { ctx, width, height } = DRAW.prepareCanvas(dom.sceneCanvas);
    DRAW.drawChapter4(ctx, { x: 0, y: 0, w: width, h: height }, state);

    const ch4 = DATA.chapter4_hit_test;
    const revealed = state.pickedId !== null;
    const cA = ch4.candidates[0];
    const cB = ch4.candidates[1];
    const cC = ch4.candidates[2];
    const cD = ch4.candidates[3];

    setScene({
      kicker: "牵引强度决策机制 · 画布直接点击预测",
      title: "点击四角候选粒子 P_A ~ P_D：谁会被中心路标拉出最远一步？",
      caption: "外圈代表各粒子自身先验 P 大小；P_B 虚线表示所测路标 Pf=14 极模糊。",
      legend: [
        { swatch: "swatch-rfid", label: "中心被测路标 (10, 4)" },
        { swatch: "swatch-ell", label: "粒子先验协方差圆 P" },
        { swatch: "swatch-lm-est", label: "proposal_sampling 牵引向量" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock("直接点击画布上的 P_A、P_B、P_C 或 P_D（或下方按钮），检验 P、Pf 与 dz 如何共同决定位姿牵引力。");

    html += `
      <div class="choice-row">
        ${ch4.candidates
          .map((c) => {
            let cls = "choice";
            if (revealed) {
              if (c.id === ch4.best_id) cls += " is-correct";
              else if (c.id === state.pickedId) cls += " is-wrong";
            }
            return `<button class="${cls}" type="button" data-action="ch4-pick" data-id="${c.id}">${c.label}</button>`;
          })
          .join("")}
      </div>`;

    if (!revealed) {
      html += `<div class="hint-row"><button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button></div>`;
    } else {
      const msg =
        `<code>P_C</code> 先验宽容（<code>P=1.5</code>）且所看老锚点极准（<code>Pf=0.15</code>），一拍被猛拽 <strong>${cC.pull_m.toFixed(2)} m</strong>！反观 <code>P_A</code> 先验极窄（<code>P=0.04</code> 固执僵化）只动了 <code>${cA.pull_m.toFixed(2)} m</code>；<code>P_B</code> 看的是自身模糊的新路标（<code>Pf=14.0</code> 证据不足）只动了 <code>${cB.pull_m.toFixed(2)} m</code>；<code>P_D</code> 残差接近零只需微调 <code>${cD.pull_m.toFixed(2)} m</code>！`;

      if (state.pickedId === ch4.best_id) {
        html += state.helpUsed
          ? callout("neutral", `<strong>宽先验 + 硬锚点 + 显著残差 = 最强牵引。</strong>${msg}`)
          : callout("correct", `<strong>一击即中！</strong>${msg}`);
      } else if (state.pickedId === "P_A") {
        html += callout("wrong", `<strong>P_A 的先验圆极小 (P=0.04, P⁻¹=25)，过度自信拒不听劝！</strong><br>${msg}`);
      } else if (state.pickedId === "P_B") {
        html += callout("wrong", `<strong>P_B 观测的路标自身 Pf=14 还没定准，模糊路标拉不动车体！</strong><br>${msg}`);
      } else {
        html += callout("wrong", `<strong>P_D 预测已经和实测重合 (dz=-0.05m)，根本不需要大幅移动！</strong><br>${msg}`);
      }

      html += `
        <div class="inspect-card">
          <p class="inspect-title">四角候选粒子牵引步长 ||Δx|| 实算表</p>
          <dl class="inspect-grid">
            ${ch4.candidates
              .map(
                (c) => `
              <div>
                <dt>${c.id} (P=${c.p_pos_var}, Pf=${c.pf_lm_var})</dt>
                <dd>dz=${c.dz_r.toFixed(2)}m → 拉动 <strong>${c.pull_m.toFixed(3)} m</strong></dd>
              </div>`
              )
              .join("")}
          </dl>
        </div>`;

      html += checkHtml(index, state);
    }

    html += hintHtml(index, state);
    html += footerHtml(index);
    dom.coachContent.innerHTML = html;
  }

  /* ---------- Chapter 5 ---------- */

  function renderChapter5(index, state) {
    dom.canvasWrap.classList.remove("is-tall");
    dom.sceneCanvas.style.cursor = "default";
    const { ctx, width, height } = DRAW.prepareCanvas(dom.sceneCanvas);
    DRAW.drawChapter5(ctx, { x: 0, y: 0, w: width, h: height }, state);

    const ch5 = DATA.chapter5_pipeline;
    const st = ch5.stages[state.stageKey] || ch5.stages.proposal;

    setScene({
      kicker: "update_with_observation 完整接力 · 18 颗粒子单帧追踪",
      title: "对比 1.0 冻结灰点与 2.0 主动收拢青点：重采样前已完成“车图双修”！",
      caption: "绿十字代表 18 本私人账本中的 LM#1 坐标估计。",
      legend: [
        { swatch: "swatch-true", label: "真实车位 (9.25, 6.10)" },
        { swatch: "swatch-grey", label: "FastSLAM 1.0 未牵引原位" },
        { swatch: "swatch-fs2", label: "FastSLAM 2.0 牵引后粒子" },
        { swatch: "swatch-lm-est", label: "各粒子 LM#1 估计 ×" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock("按源码顺序推进单帧五步，重点观察第 ④ 步 proposal_sampling 如何在重采样前收紧粒子团。");

    const steps = [
      { key: "predict", t: "① 预测盲撒", s: "散布 0.76m" },
      { key: "weight", t: "② 权重打分", s: "N_eff = 8.9" },
      { key: "lm_update", t: "③ 修 2×2 路标", s: "车位姿未动" },
      { key: "proposal", t: "④ 位姿牵引 ★", s: "散布缩至 0.52m!" },
      { key: "resample", t: "⑤ 连图重采样", s: "散布锁至 0.41m" },
    ];

    html += `
      <div class="preset-tabs five">
        ${steps
          .map(
            (s) => `
          <button class="preset-tab ${state.stageKey === s.key ? "is-active" : ""}" type="button" data-action="ch5-stage" data-stage="${s.key}">
            <span class="preset-tab-title">${s.t}</span>
            <span class="preset-tab-sub">${s.s}</span>
          </button>`
          )
          .join("")}
      </div>`;

    if (state.stageKey === "proposal" || state.stageKey === "resample") {
      html += `
        <div class="toggle-row">
          <button class="toggle-pill ${state.showFs1Ghost ? "is-active" : ""}" type="button" data-action="ch5-ghost">
            ${state.showFs1Ghost ? "✓ 叠加 FastSLAM 1.0 未牵引灰点对照" : "叠加 FastSLAM 1.0 未牵引灰点对照"}
          </button>
        </div>`;
    }

    html += `
      <div class="inspect-card">
        <p class="inspect-title">当前微步（${state.stageKey}）18 粒子群体指标</p>
        <dl class="inspect-grid">
          <div><dt>粒子群中心位置误差</dt><dd>${st.pose_err.toFixed(3)} m</dd></div>
          <div><dt>粒子群空间散布半径</dt><dd>${st.spread.toFixed(3)} m</dd></div>
          <div><dt>LM#1 私人地图平均误差</dt><dd>${st.lm_err.toFixed(3)} m</dd></div>
          <div><dt>有效粒子数 N_eff</dt><dd>${st.n_eff ? st.n_eff.toFixed(2) : "18.00"} / 18</dd></div>
        </dl>
      </div>`;

    const answered = state.answer !== null;
    html += `
      <section class="panel-block">
        <p class="panel-label">源码分支判断</p>
        <p class="prompt">查看仓库 <code>update_with_observation</code>：首次看到全新路标时只调用 <code>add_new_lm</code>，<strong>唯独在看到已知老路标（<code>else</code> 分支）时才调用 <code>proposal_sampling</code></strong>。为什么新路标不能用来拉回粒子位姿？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.answer === "too_slow" ? "is-wrong" : ""}" type="button" data-action="ch5-answer" data-value="too_slow">只是为了省一点 CPU 时间，其实新路标也能把车位姿拉回真值</button>
          <button class="choice ${answered ? "is-correct" : ""}" type="button" data-action="ch5-answer" data-value="zero_innov">因为首次见到陌生路标时，地图里还没有它的先验坐标！它的初值就是拿当前粒子位姿反推出来的，新息残差 dz 恒等于 0，没有任何外部约束能纠正车体！</button>
        </div>
      </section>`;

    if (!answered) {
      html += `<div class="hint-row"><button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button></div>`;
    } else {
      const msg =
        "“自己揪着自己的头发没法离开地球”！只有重逢账本里已有先验记录的老路标，预测与实测的差值 <code>dz</code> 才携带定位纠偏信息！";
      if (state.answer === "zero_innov") {
        html += state.helpUsed
          ? callout("neutral", `<strong>唯有已知路标才产生非零纠偏残差 dz。</strong>${msg}`)
          : callout("correct", `<strong>逻辑严密！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>新路标初值完全依赖当前位姿反算，dz ≡ 0 根本拉不动！</strong>${msg}`);
      }

      html += deepDiveHtml(
        "再深入一点：仓库 fast_slam2.py 与 Montemerlo 原论文的两处实现约定差异",
        "① 仓库先跑 <code>update_landmark</code> 再跑 <code>proposal_sampling</code>（用刚收紧的路标牵引位姿）；② 仓库中 <code>self.P</code> 从 <code>I_3</code> 起步跨拍持续累加精度，使前中期粒子获得强力牵引、后期 <code>P</code> 趋小回归运动步；原论文标准形式则在每拍预测步将先验重置为单步运动噪声协方差 <code>P_0</code> 并按目标/提议比值计算重要性权重 <code>L_z</code>。"
      );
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
        <p class="eyebrow">规则卡 · FastSLAM 1.0 → 2.0 进阶收束</p>
        <h2 id="summary-title">FastSLAM 2.0 的四句话</h2>
        <ol class="summary-list">
          <li><strong>破盲撒脱靶：</strong>针对“糙里程计 + 准传感器”失配，把最新观测 <code>z_t</code> 纳入位姿提议分布，杜绝粒子大面积陪跑浪费。</li>
          <li><strong>唤醒 Hv 与 P：</strong>新增单粒子 <code>3×3</code> 位姿协方差 <code>self.P</code>，激活 <code>2×3</code> 车体雅可比 <code>Hv = ∂z/∂x</code> 反推位姿修正量。</li>
          <li><strong>精度相加车图双修：</strong><code>P_new = (Hv^T Sf⁻¹ Hv + P⁻¹)⁻¹</code> 按双方确定度折中，重采样前即同步修好 <code>2×2</code> 路标与 <code>3×1</code> 位姿。</li>
          <li><strong>少粒子利器与下一站：</strong><code>NP=5</code> 与高精传感器下误差骤降 60%+；若要彻底消除滤波器的历史退化做全局轨迹平差，下一站迈向稀疏图优化 <strong>Graph-Based SLAM</strong>。</li>
        </ol>
        <p class="next-lesson">
          <strong>平台已上线 13 门交互课全地图：</strong><br>
          • 路径规划：<a class="inline-link" href="../dijkstra/index.html" data-external="true">1. Dijkstra</a> → <a class="inline-link" href="../a-star/index.html" data-external="true">2. A*</a> · <a class="inline-link" href="../rrt/index.html" data-external="true">5. RRT</a> → <a class="inline-link" href="../rrt-star/index.html" data-external="true">6. RRT*</a><br>
          • 路径跟踪：<a class="inline-link" href="../pure-pursuit/index.html" data-external="true">3. Pure Pursuit</a> → <a class="inline-link" href="../stanley/index.html" data-external="true">4. Stanley</a><br>
          • 定位与建图：<a class="inline-link" href="../ekf/index.html" data-external="true">7. EKF 定位</a> → <a class="inline-link" href="../particle-filter/index.html" data-external="true">8. 粒子滤波</a> → <a class="inline-link" href="../lidar-to-grid-map/index.html" data-external="true">9. 激光雷达栅格建图</a><br>
          • 同时定位与建图：<a class="inline-link" href="../ekf-slam/index.html" data-external="true">10. EKF-SLAM</a> → <a class="inline-link" href="../fastslam1/index.html" data-external="true">11. FastSLAM 1.0</a> → <strong>12. FastSLAM 2.0（本课）</strong> → <a class="inline-link" href="../graph-slam/index.html" data-external="true">13. 图优化 SLAM</a>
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

    const pairs = DATA.chapter6_head_to_head.pairs;
    const revealed = state.prediction !== null;
    const curPair = pairs.find((p) => p.key === state.pairKey) || pairs[0];

    setScene({
      kicker: "苹果对苹果正面对决 · 同一传感器观测流 FastSLAM 1.0 vs 2.0",
      title: "少粒子 NP=5 误差直降 60.4% · 高精传感器 0.25×Q 误差直降 65.3%！",
      caption: "橙线为 FastSLAM 1.0，青绿粗线为 FastSLAM 2.0，蓝虚线为真值。",
      legend: [
        { swatch: "swatch-true", label: "真实圆弧" },
        { swatch: "swatch-fs1", label: "FastSLAM 1.0 轨迹/误差" },
        { swatch: "swatch-fs2", label: "FastSLAM 2.0 轨迹/误差" },
        { swatch: "swatch-lm-est", label: "2.0 收敛路标 ×" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock("先预测极少粒子预算 NP=5 下的对决结果，再切换四组受控实验核对 2.0 的适用甜区。");

    if (!revealed) {
      html += `
        <section class="panel-block">
          <p class="panel-label">先预测再揭示</p>
          <p class="prompt">在同一组 50 秒偏置里程计数据上，如果把粒子数从 100 颗极限压缩到只剩 <code>NP = 5</code> 颗，FastSLAM 1.0 与 2.0 的表现会如何分化？</p>
          <div class="choice-row stacked">
            <button class="choice" type="button" data-action="ch6-predict" data-value="both_fail">5 颗粒子实在太少，1.0 和 2.0 都会偏离超过 5 米完全失效</button>
            <button class="choice" type="button" data-action="ch6-predict" data-value="fs2_wins">1.0 因稀疏盲撒严重走样（RMSE 1.55m），而 2.0 依靠观测主动牵引每颗粒子，仅凭 5 颗粒子就能将误差压低 60% 稳咬真实圆弧！</button>
          </div>
        </section>
        <div class="hint-row">
          <button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button>
        </div>`;
    } else {
      const msg =
        "实测揭晓：<code>NP = 5</code> 时 FastSLAM 2.0 将位置 RMSE 从 <code>1.551 m</code> 压低 <strong>60.4%</strong> 至 <strong>0.614 m</strong>；在 <code>0.25 × Q</code> 高精尖锐传感器下更从 <code>0.580 m</code> 压低 <strong>65.3%</strong> 至 <strong>0.201 m</strong>！而当粒子充裕（<code>NP = 100</code>）且观测噪声宽缓时，两者双双收敛在 <code>~0.36 m</code>。";
      if (state.prediction === "fs2_wins") {
        html += state.helpUsed
          ? callout("neutral", `<strong>观测引导提议让少量粒子发挥出十倍战力。</strong>${msg}`)
          : callout("correct", `<strong>精准预判！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>见证奇迹：FastSLAM 2.0 仅靠 5 颗粒子就稳稳锁住了整圈圆弧（RMSE 0.614m）！</strong>${msg}`);
      }

      html += `
        <div class="preset-tabs">
          ${pairs
            .map(
              (p) => `
            <button class="preset-tab ${state.pairKey === p.key ? "is-active" : ""}" type="button" data-action="ch6-pair" data-key="${p.key}">
              <span class="preset-tab-title">${p.title}</span>
              <span class="preset-tab-sub">${p.sub}</span>
            </button>`
            )
            .join("")}
        </div>

        <div class="inspect-card">
          <p class="inspect-title">${curPair.title} 同台实测成绩单</p>
          <dl class="inspect-grid">
            <div><dt>FastSLAM 1.0 轨迹 RMSE</dt><dd>${curPair.fs1_rmse.toFixed(3)} m</dd></div>
            <div><dt>FastSLAM 2.0 轨迹 RMSE</dt><dd>${curPair.fs2_rmse.toFixed(3)} m (${curPair.gain_pct > 0 ? `-${curPair.gain_pct}%` : "持平"})</dd></div>
            <div><dt>1.0 最大路标定位误差</dt><dd>${curPair.fs1_max_lm_err.toFixed(3)} m</dd></div>
            <div><dt>2.0 最大路标定位误差</dt><dd>${curPair.fs2_max_lm_err.toFixed(3)} m</dd></div>
          </dl>
        </div>`;

      html += checkHtml(index, state);
      const chkDone =
        state.checkChoice === CHAPTERS[index].check.answer || state.checkRevealed;
      if (chkDone) {
        html += summaryCardHtml();
      }
    }

    html += hintHtml(index, state);
    html += footerHtml(index);
    dom.coachContent.innerHTML = html;
  }

  /* ---------- Master Render & Events ---------- */

  function renderLesson() {
    const idx = appState.chapterIndex;
    const ch = CHAPTERS[idx];
    const state = appState.chapters[idx];

    dom.lessonTitle.textContent = ch.title;
    dom.chapterPosition.textContent = `第 ${idx + 1} / ${CHAPTERS.length} 章`;
    renderRuleRail(activeRuleStep(idx));

    dom.chapterList.querySelectorAll(".chapter-link").forEach((btn, i) => {
      btn.classList.toggle("is-active", i === idx);
      if (i === idx) btn.setAttribute("aria-current", "step");
      else btn.removeAttribute("aria-current");
    });

    const renderers = [
      renderChapter1,
      renderChapter2,
      renderChapter3,
      renderChapter4,
      renderChapter5,
      renderChapter6,
    ];
    renderers[idx](idx, state);
  }

  function render() {
    const inOverview = appState.mode === "overview";
    dom.overviewView.classList.toggle("is-hidden", !inOverview);
    dom.lessonView.classList.toggle("is-hidden", inOverview);
    dom.modeButtons.forEach((btn) => {
      const target = btn.dataset.action === "mode-overview" ? "overview" : "lesson";
      btn.classList.toggle("is-active", target === appState.mode);
    });

    if (inOverview) {
      renderOverview();
    } else {
      renderLesson();
    }
  }

  function openChapter(idx) {
    appState.mode = "lesson";
    appState.chapterIndex = Math.max(0, Math.min(CHAPTERS.length - 1, idx));
    render();
    window.scrollTo({ top: 0, behavior: "instant" });
  }

  document.addEventListener("click", (ev) => {
    const el = ev.target.closest("[data-action]");
    if (!el) return;
    const action = el.dataset.action;
    const idx = appState.chapterIndex;
    const state = appState.chapters[idx];

    switch (action) {
      case "go-overview":
      case "mode-overview":
        ev.preventDefault();
        appState.mode = "overview";
        render();
        window.scrollTo({ top: 0, behavior: "instant" });
        break;
      case "mode-lesson":
      case "start-lesson":
        ev.preventDefault();
        openChapter(action === "start-lesson" ? 0 : appState.chapterIndex);
        break;
      case "open-chapter":
        openChapter(Number(el.dataset.chapter) || 0);
        break;
      case "prev-chapter":
        if (idx > 0) openChapter(idx - 1);
        break;
      case "next-chapter":
        if (idx < CHAPTERS.length - 1) openChapter(idx + 1);
        break;
      case "reset-chapter":
        appState.chapters[idx] = createInitialChapterStates()[idx];
        renderLesson();
        break;
      case "toggle-hint":
        state.hintOpen = !state.hintOpen;
        renderLesson();
        break;
      case "show-answer":
        state.helpUsed = true;
        if (idx === 0) state.answer = "peaked_sensor";
        else if (idx === 1) state.answer = "rel_symmetry";
        else if (idx === 2) state.answer = "precision_add";
        else if (idx === 3) state.pickedId = DATA.chapter4_hit_test.best_id;
        else if (idx === 4) state.answer = "zero_innov";
        else if (idx === 5) state.prediction = "fs2_wins";
        renderLesson();
        break;
      case "check-answer":
        state.checkChoice = Number(el.dataset.choice);
        renderLesson();
        break;
      case "reveal-check":
        state.checkRevealed = true;
        state.checkChoice = null;
        renderLesson();
        break;

      // Chapter 1
      case "ch1-mode":
        state.mode = el.dataset.mode;
        renderLesson();
        break;
      case "ch1-arrows":
        state.showPullArrows = !state.showPullArrows;
        renderLesson();
        break;
      case "ch1-answer":
        state.helpUsed = false;
        state.answer = el.dataset.value;
        renderLesson();
        break;

      // Chapter 2
      case "ch2-mode":
        state.modeIdx = Number(el.dataset.idx);
        renderLesson();
        break;
      case "ch2-answer":
        state.helpUsed = false;
        state.answer = el.dataset.value;
        renderLesson();
        break;

      // Chapter 3
      case "ch3-toggle": {
        const k = el.dataset.key;
        state[k] = !state[k];
        renderLesson();
        break;
      }
      case "ch3-answer":
        state.helpUsed = false;
        state.answer = el.dataset.value;
        renderLesson();
        break;

      // Chapter 4
      case "ch4-pick":
        state.helpUsed = false;
        state.pickedId = el.dataset.id;
        renderLesson();
        break;

      // Chapter 5
      case "ch5-stage":
        state.stageKey = el.dataset.stage;
        renderLesson();
        break;
      case "ch5-ghost":
        state.showFs1Ghost = !state.showFs1Ghost;
        renderLesson();
        break;
      case "ch5-answer":
        state.helpUsed = false;
        state.answer = el.dataset.value;
        renderLesson();
        break;

      // Chapter 6
      case "ch6-predict":
        state.helpUsed = false;
        state.prediction = el.dataset.value;
        renderLesson();
        break;
      case "ch6-pair":
        state.pairKey = el.dataset.key;
        renderLesson();
        break;
      default:
        break;
    }
  });

  // Direct canvas hit-testing in Chapter 4
  dom.sceneCanvas.addEventListener("mousemove", (ev) => {
    if (appState.mode !== "lesson" || appState.chapterIndex !== 3) {
      dom.sceneCanvas.style.cursor = "default";
      return;
    }
    const rect = dom.sceneCanvas.getBoundingClientRect();
    const hit = DRAW.hitTestChapter4(ev.clientX - rect.left, ev.clientY - rect.top);
    dom.sceneCanvas.style.cursor = hit ? "pointer" : "default";
  });

  dom.sceneCanvas.addEventListener("click", (ev) => {
    if (appState.mode !== "lesson" || appState.chapterIndex !== 3) return;
    const rect = dom.sceneCanvas.getBoundingClientRect();
    const hit = DRAW.hitTestChapter4(ev.clientX - rect.left, ev.clientY - rect.top);
    if (hit) {
      const st = appState.chapters[3];
      st.helpUsed = false;
      st.pickedId = hit;
      renderLesson();
    }
  });

  window.addEventListener("resize", () => render());

  renderStaticLists();
  render();
})();
