/* Interactive state & six-chapter guided flow for the FastSLAM 1.0 wireframe.
 * Zero persistence: no localStorage/sessionStorage writes; reload returns to Overview.
 */
(() => {
  "use strict";

  const DATA = window.FASTSLAM1_WIREFRAME;
  const DRAW = window.FastSlam1Draw;

  const RULE_STEPS = [
    "预测步：每颗粒子独立抽样 R 推进 3 维位姿",
    "初始化/打分：新路标建 2×2 块，老路标算似然权重 w",
    "局部更新：仅对被测路标做 2×2 Cholesky 收缩",
    "连图重采样：N_eff < NTH 时连位姿带私人地图克隆",
  ];

  const CHAPTERS = [
    {
      id: "rao_blackwell_factorization",
      shortTitle: "条件独立拆解 O(N²) 大网",
      title: "为什么要拆掉 EKF-SLAM 的大矩阵？——Rao-Blackwell 条件独立分解",
      question: "第 10 课里所有路标误差在 O(N²) 大矩阵里死死纠缠；如果假设机器人的历史轨迹已经完全确定，路标 #1 和路标 #5 的误差还有关系吗？",
      hint: "看右侧上下两个矩阵图对比：为什么下方的 FastSLAM 路标矩阵除了对角线上的 8 个 2×2 绿块外，其余跨路标区域全白为零？",
      check: {
        prompt: "为什么 FastSLAM 不直接用普通粒子滤波在 (3 + 2N) 维空间里同时撒粒子猜“位姿 + 所有路标坐标”，而是非要结合 2×2 EKF？",
        options: [
          "因为普通粒子滤波不支持二维坐标",
          "维数灾难：所需粒子数随状态维数指数级暴涨，几十颗路标就会让高维粒子全部退化归零；Rao-Blackwell 分解把粒子采样严格限制在 3 维位姿空间，才让粒子 SLAM 成为现实",
          "因为路标坐标每拍都在随机游走",
        ],
        answer: 1,
        explanation:
          "这正是 Rao-Blackwell 化的精髓：能解析求高斯的（条件独立的 2 维静止路标）绝不浪费粒子，只把宝贵的粒子算力花在非线性的 3 维轨迹上！",
      },
    },
    {
      id: "particle_anatomy_and_init",
      shortTitle: "剖开粒子：一人一本私人地图",
      title: "剖开一颗 FastSLAM 粒子：“一人揣一本私人地图册”",
      question: "取消全局大协方差矩阵后，class Particle 里装了什么？当 3 颗站位不同的粒子同时首见新路标 LM#2 时，各自画出的地图有何异同？",
      hint: "来回切换粒子 #A、#B、#C，再勾选“叠加 36 粒子群散布”，观察单粒子 2×2 椭圆与跨粒子中心散布的分工！",
      check: {
        prompt: "在仓库 fast_slam1.py 默认配置中（N_PARTICLE = 100 颗粒子，环境共 8 颗路标），整个程序在内存里一共维护了多少个独立的 2×2 路标卡尔曼滤波器？",
        options: [
          "全场只有 1 个共享的 2×2 滤波器",
          "全场只有 8 个，所有粒子读写同一份地图",
          "100 × 8 = 800 个独立的袖珍 2×2 滤波器（每颗粒子各自维护专属于它那条轨迹假说的 8 颗路标均值 lm 与协方差 lmP）",
        ],
        answer: 2,
        explanation:
          "每颗粒子都是一个自给自足的“平行宇宙观察者”：拥有自己坚信的位姿轨迹，以及基于该轨迹推算出的整套独立路标账本。",
      },
    },
    {
      id: "predict_and_2x2_cholesky",
      shortTitle: "动车不动图与 2×2 局部更新",
      title: "预测与袖珍 2×2 更新：动车不动图，各改各的小账本",
      question: "新的一拍里程计与单颗老路标 LM#1 观测到来时，predict_particles 和 update_landmark 分别改动了粒子的哪些数据？",
      hint: "依次点选 ① 更新前 → ② 预测步 → ③ 局部更新，盯住右侧卡片里位姿与 4 颗路标的 Pf 对角元哪几行变绿、哪几行保持 Δ=0。",
      check: {
        prompt: "源码 update_kf_with_cholesky 在更新 2×2 路标协方差时，为什么先算 S = (S + S.T)*0.5 并用 Cholesky 上三角分解来更新 P = Pf - W1·W1^T？",
        options: [
          "为了增强数值对称正定稳定性：连续数百拍矩阵减法中浮点舍入误差可能破坏 2×2 协方差正定性，平方根对称形式更稳健",
          "为了把 2×2 矩阵扩充成 11×11 矩阵",
          "为了让路标协方差每拍自动变大",
        ],
        answer: 0,
        explanation:
          "800 个袖珍滤波器在 500 拍里要执行数万次协方差减法更新，对称化加 Cholesky 平方根形式有效杜绝了非正定崩溃。",
      },
    },
    {
      id: "weight_scoring_hit_test",
      shortTitle: "权重打分：残差判轨迹生死",
      title: "重要性权重打分：用路标残差给“轨迹假说”判生死",
      question: "既然 FastSLAM 1.0 更新路标时不挪动粒子的 (x, y, θ)，那猜歪的粒子怎么被淘汰？直接点击画布预测谁拿到最高似然权重 w！",
      hint: "注意传感器同时测了距离 r 和相对车头夹角 b！仔细看 P_B 的车头朝向箭头是不是歪了？",
      check: {
        prompt: "在 compute_weight 计算似然高斯协方差 Sf = Hf · Pf · Hf^T + Q 时，为什么要把该路标当前的 2×2 协方差 Pf 也投影加进 Sf 里？",
        options: [
          "体现对路标自身成熟度的公平宽容：刚建不久还很模糊的路标（Pf 大）会自动放大 Sf 放宽打分容忍度；早已定准的老锚点（Pf 小）则严格考核残差",
          "纯粹是为了凑矩阵维度，换成单位阵结果一样",
          "为了让距离越远的粒子权重越高",
        ],
        answer: 0,
        explanation:
          "Sf 融合了“路标地图本身还没定准的误差 Hf·Pf·Hf^T”与“本次传感器测量误差 Q”，是贝叶斯边缘化路标不确定度后的精确预测似然协方差。",
      },
    },
    {
      id: "map_resampling_loop_closure",
      shortTitle: "连人带图克隆与群体回环",
      title: "连人带图一起克隆：没有互协方差矩阵，靠什么实现回环闭合？",
      question: "FastSLAM 删掉了所有跨路标协方差！那第 64.8s 绕回起点认出老锚点 LM#0 时，靠什么机制把 25 米外未见的 LM#7 一起修好？",
      hint: "先对比“64.7s 回环前夕”与“64.8s 重逢回环瞬间”左上角紫色 LM#7 云的收缩，再切换到“8 粒子连车带图克隆梳子”看清淘汰与继承！",
      check: {
        prompt: "多轮重采样虽然能靠优胜劣汰完成回环闭合，但也会给早期已离开视野的老路标带来什么固有局限（粒子历史退化 Ancestry Depletion）？",
        options: [
          "早期老路标的数组长度会不断变长",
          "经过数十次重采样后，存活的 100 颗粒子往往源自同一个早期祖先，使早期老路标失去跨粒子的位姿假设多样性",
          "会导致机器人的线速度越来越慢",
        ],
        answer: 1,
        explanation:
          "当所有子代都继承了同一本早期祖先账本，远古路标且不再被观测时就无法再靠重采样改善——这也是现代大图场景进一步引入图优化后端的原因。",
      },
    },
    {
      id: "controlled_experiments_scaling",
      shortTitle: "粒子贫化、NP 与 SLAM 选型",
      title: "粒子数 N_PARTICLE、提议噪声 R 与 SLAM 选型全景",
      question: "在里程计带偏航零偏 (+0.01 rad/s) 时，把运动提议噪声缩窄到 0.08×R 会更稳还是会引发“粒子贫化”？何时选 EKF-SLAM 或 FastSLAM？",
      hint: "先完成预测解锁实验面板，再切换“提议噪声 R 倍率”与“粒子数 N_PARTICLE”两组真实重跑曲线对照！",
      check: {
        prompt: "对比第 10 课 EKF-SLAM 与本课 FastSLAM 1.0，面对“数千颗路标 + 偶发模糊数据关联”的场景，为什么 FastSLAM 架构明显占优？",
        options: [
          "条件独立分解将单粒子地图拆成孤立 2×2 块（存储线性 O(M·N)，单次观测更新与总路标数 N 无关），且不同粒子可并行保留不同数据关联假说",
          "因为 FastSLAM 不需要里程计也能预测运动",
          "因为 EKF-SLAM 无法使用角度传感器",
        ],
        answer: 0,
        explanation:
          "既用独立 2×2 小块打破了 O(N²) 算力枷锁，又用多粒子群体化解了单高斯“一次错认全图崩盘”的脆弱性！",
      },
    },
  ];

  function createInitialChapterStates() {
    return [
      {
        showDr: true,
        showParticles: true,
        scaleIdx: 2, // Default highlight N = 10,000 scaling contrast
        answer: null,
        helpUsed: false,
        hintOpen: false,
        checkChoice: null,
        checkRevealed: false,
      },
      {
        focusKey: "p_mid",
        showCloud: true,
        answer: null,
        helpUsed: false,
        hintOpen: false,
        checkChoice: null,
        checkRevealed: false,
      },
      {
        stage: "after_update",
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
        viewMode: "loop",
        kfIndex: 4, // step 648 (t = 64.8s Loop Closure!)
        answer: null,
        helpUsed: false,
        hintOpen: false,
        checkChoice: null,
        checkRevealed: false,
      },
      {
        expGroup: "r",
        focusKey: "r_008",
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
        feedback = `<div class="check-feedback">${callout("wrong", "<strong>再想一想：</strong>结合左侧粒子私人地图结构与权重克隆过程，可重选或点“先看解释”。")}</div>`;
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
    if (index === 0 || index === 1) return 1;
    if (index === 2) return 2;
    if (index === 3) return 1;
    if (index === 4) return 3;
    return 0;
  }

  function renderRuleRail(stepIdx) {
    dom.ruleRail.innerHTML =
      `<span class="rule-rail-title">FastSLAM 1.0 主循环</span>` +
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

    const ch1 = DATA.chapter1_factorization;
    const sp = ch1.scaling_presets[state.scaleIdx] || ch1.scaling_presets[2];

    setScene({
      kicker: "Rao-Blackwell 条件独立分解 · 50.0s (8 路标 · 100 粒子) 基线",
      title: "左：偏置里程计锁死收敛 · 右：稠密 O(N²) 大网拆成孤立 2×2 对角小块",
      caption: "前 3.0s 原地预热初始化起始路标，随后带 +0.01 rad/s 偏航零偏行驶。",
      legend: [
        { swatch: "swatch-true", label: "真实圆弧" },
        { swatch: "swatch-dr", label: "偏置航迹推算" },
        { swatch: "swatch-particle", label: "100 颗位姿粒子" },
        { swatch: "swatch-lm-est", label: "加权路标估计 ×" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock("切换路标规模 N = 8 / 500 / 10,000，直观对比 EKF-SLAM 稠密大矩阵与 FastSLAM 独立 2×2 小块的算力差距。");

    html += `
      <div class="toggle-row">
        <button class="toggle-pill ${state.showDr ? "is-active" : ""}" type="button" data-action="ch1-toggle" data-key="showDr">
          ${state.showDr ? "✓ 纯航迹推算 (RMSE 3.72m)" : "纯航迹推算"}
        </button>
        <button class="toggle-pill ${state.showParticles ? "is-active" : ""}" type="button" data-action="ch1-toggle" data-key="showParticles">
          ${state.showParticles ? "✓ 100 颗位姿粒子云" : "100 颗位姿粒子云"}
        </button>
      </div>

      <div class="preset-tabs three">
        ${ch1.scaling_presets
          .map(
            (p, idx) => `
          <button class="preset-tab ${state.scaleIdx === idx ? "is-active" : ""}" type="button" data-action="ch1-scale" data-idx="${idx}">
            <span class="preset-tab-title">N = ${p.n_lm.toLocaleString()}</span>
            <span class="preset-tab-sub">${p.label.split(" ")[0]}</span>
          </button>`
          )
          .join("")}
      </div>

      <div class="inspect-card">
        <p class="inspect-title">${sp.label}：EKF-SLAM vs FastSLAM (M=100) 账本</p>
        <dl class="inspect-grid">
          <div><dt>EKF-SLAM 协方差总项数</dt><dd>${sp.ekf_cov_entries.toLocaleString()} 项</dd></div>
          <div><dt>FastSLAM 100 粒子总协方差项</dt><dd>${sp.fastslam_cov_entries.toLocaleString()} 项</dd></div>
          <div><dt>单次路标观测需更新浮点数</dt><dd>EKF ${sp.ekf_obs_touch.toLocaleString()} vs FS ${sp.fastslam_obs_touch}</dd></div>
          <div><dt>本课 500 拍轨迹误差削减</dt><dd>${ch1.dr_rmse.toFixed(2)}m → ${ch1.slam_rmse.toFixed(3)}m (-${ch1.rmse_drop_pct}%)</dd></div>
        </dl>
      </div>`;

    const answered = state.answer !== null;
    html += `
      <section class="panel-block">
        <p class="panel-label">条件独立核心判断</p>
        <p class="prompt">为什么一旦在某颗粒子内部把机器人的历史轨迹 <code>x_{1:t}</code> 当作确定已知值，它账本里第 <code>i</code> 颗与第 <code>j</code> 颗路标的互协方差就严格等于 <code>0</code>？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.answer === "approx_ignore" ? "is-wrong" : ""}" type="button" data-action="ch1-answer" data-value="approx_ignore">只是为了省内存强行丢掉的近似，其实即使轨迹完全已知两颗路标误差也强相关</button>
          <button class="choice ${answered ? "is-correct" : ""}" type="button" data-action="ch1-answer" data-value="exact_cond_indep">这是精确概率性质！各次传感器测量噪声本身相互独立；原本让不同路标产生误差耦合的唯一共同源头是“不知车在哪”，车迹一旦给定，耦合桥梁便彻底消失</button>
        </div>
      </section>`;

    if (!answered) {
      html += `<div class="hint-row"><button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button></div>`;
    } else {
      const msg =
        "Rao-Blackwell 因式分解 <code>P(x_{1:t}, m | z, u) = P(x_{1:t} | z, u) ∏ P(m_i | x_{1:t}, z)</code> 并非粗糙近似，而是贝叶斯乘法法则下的<strong>精确恒等式</strong>！当 <code>N = 10,000</code> 时，单次路标观测更新从触碰 4 亿个元素骤降为只算 <code>100 × (2×2) = 400</code> 个数，快出整整一百万倍！";
      if (state.answer === "exact_cond_indep") {
        html += state.helpUsed
          ? callout("neutral", `<strong>给定轨迹即斩断路标耦合桥梁。</strong>${msg}`)
          : callout("correct", `<strong>一语道破天机！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>这不是强行丢项，而是精确的条件独立性！</strong>${msg}`);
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

    const ch2 = DATA.chapter2_anatomy;
    const ex = ch2.exemplars[state.focusKey] || ch2.exemplars.p_mid;

    setScene({
      kicker: "class Particle 解剖 · 首次观测新路标 add_new_landmark",
      title: `收到同一笔 (r=${ch2.z_meas.r.toFixed(2)}m, b=+${ch2.z_meas.b_deg.toFixed(1)}°)，每颗粒子从自己的站位投射私人地图`,
      caption: "右卡展示当前选中粒子的内部属性与 8 个独立 2×2 槽位。",
      legend: [
        { swatch: "swatch-true", label: "真实车位 (5.2, 1.5)" },
        { swatch: "swatch-rfid", label: "真实新路标 LM#2" },
        { swatch: "swatch-ell", label: "单粒子 2×2 传感器椭圆" },
        { swatch: "swatch-particle", label: "36 粒子位姿与路标散布" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock("切换 3 颗不同站位的粒子并开关 36 粒子云，看清车体不确定度与传感器噪声是如何分工存储的。");

    const tabs = [
      { key: "p_left", title: "粒子 #A (偏左)", sub: `投射误差 ${ch2.exemplars.p_left.lm_err.toFixed(2)}m` },
      { key: "p_mid", title: "粒子 #B (贴真值)", sub: `投射误差 ${ch2.exemplars.p_mid.lm_err.toFixed(2)}m` },
      { key: "p_right", title: "粒子 #C (偏右)", sub: `投射误差 ${ch2.exemplars.p_right.lm_err.toFixed(2)}m` },
    ];

    html += `
      <div class="preset-tabs three">
        ${tabs
          .map(
            (tb) => `
          <button class="preset-tab ${state.focusKey === tb.key ? "is-active" : ""}" type="button" data-action="ch2-focus" data-key="${tb.key}">
            <span class="preset-tab-title">${tb.title}</span>
            <span class="preset-tab-sub">${tb.sub}</span>
          </button>`
          )
          .join("")}
      </div>

      <div class="toggle-row">
        <button class="toggle-pill ${state.showCloud ? "is-active" : ""}" type="button" data-action="ch2-cloud">
          ${state.showCloud ? "✓ 叠加 36 粒子群投射散布" : "叠加 36 粒子群投射散布"}
        </button>
      </div>

      <div class="inspect-card">
        <p class="inspect-title">${ex.label} · LM#2 初始化账本</p>
        <dl class="inspect-grid">
          <div><dt>粒子假想位姿 (x, y, θ)</dt><dd>(${ex.pose_xy[0].toFixed(2)}, ${ex.pose_xy[1].toFixed(2)}, ${ex.yaw_deg.toFixed(1)}°)</dd></div>
          <div><dt>私人 LM#2 初值坐标</dt><dd>(${ex.lm_xy[0].toFixed(2)}, ${ex.lm_xy[1].toFixed(2)})</dd></div>
          <div><dt>单粒子 2×2 椭圆半轴 (1σ)</dt><dd>a=${ex.ell.a.toFixed(2)}m, b=${ex.ell.b.toFixed(2)}m</dd></div>
          <div><dt>距真实 LM#2 中心偏差</dt><dd>${ex.lm_err.toFixed(3)} m</dd></div>
        </dl>
      </div>`;

    const answered = state.answer !== null;
    html += `
      <section class="panel-block">
        <p class="panel-label">不确定度分工判断</p>
        <p class="prompt">看源码 <code>add_new_landmark</code>：<code>lmP = inv(Gz) @ Q @ inv(Gz.T)</code>。为什么单颗粒子的初始 <code>2×2</code> 椭圆里只算了传感器噪声 <code>Q</code>，完全没加机器人的位姿方差？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.answer === "forgot_pose" ? "is-wrong" : ""}" type="button" data-action="ch2-answer" data-value="forgot_pose">是作者漏写了机器人位姿协方差，导致 FastSLAM 完全丢失了车体不确定度</button>
          <button class="choice ${answered ? "is-correct" : ""}" type="button" data-action="ch2-answer" data-value="carried_by_swarm">因为在单颗粒子内部，车位姿是一组确定的采样点（条件给定无方差）；而机器人位姿的不确定度已经由 100 颗粒子把 LM#2 投射成一片扇形点云自然承载了！</button>
        </div>
      </section>`;

    if (!answered) {
      html += `<div class="hint-row"><button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button></div>`;
    } else {
      const msg =
        "精妙绝伦的分工：<strong>粒子间的离散散布</strong>负责表达“车在哪不确定”，<strong>粒子内的 2×2 高斯椭圆</strong>只负责表达“假如车就在这儿，传感器量得有多准”——两者合起来正好重构完整的联合不确定度！";
      if (state.answer === "carried_by_swarm") {
        html += state.helpUsed
          ? callout("neutral", `<strong>粒子间散布 + 粒子内 2×2 椭圆各司其职。</strong>${msg}`)
          : callout("correct", `<strong>透彻！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>一点都没丢！打开画布上的 36 粒子云看看那片扇形散布！</strong>${msg}`);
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

    const ch3 = DATA.chapter3_microsteps;
    const bef1 = ch3.before.landmarks["1"];
    const upd1 = ch3.after_update.landmarks["1"];

    setScene({
      kicker: "单拍局部更新拆解 · predict_particles → update_landmark",
      title: "预测步动车不动图 · 观测 LM#1 只算一个 2×2 Cholesky 更新",
      caption: "观察右侧账本：未观测的 LM#0, #2, #6 连一个比特都不用碰。",
      legend: [
        { swatch: "swatch-slam", label: "当前粒子位姿" },
        { swatch: "swatch-lm-est", label: "本拍被测路标 LM#1 (2×2 收缩)" },
        { swatch: "swatch-ell", label: "其余未测路标 (100% 零变化)" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock("逐步切换“更新前 → 预测步 → 局部 2×2 更新”，核对单拍计算复杂度为什么是 O(1)/粒子。");

    html += `
      <div class="preset-tabs three">
        <button class="preset-tab ${state.stage === "before" ? "is-active" : ""}" type="button" data-action="ch3-stage" data-stage="before">
          <span class="preset-tab-title">① 更新前先验</span>
          <span class="preset-tab-sub">LM#1 差 ${bef1.err.toFixed(2)}m</span>
        </button>
        <button class="preset-tab ${state.stage === "after_predict" ? "is-active" : ""}" type="button" data-action="ch3-stage" data-stage="after_predict">
          <span class="preset-tab-title">② 预测步</span>
          <span class="preset-tab-sub">动车 · 路标全不动</span>
        </button>
        <button class="preset-tab ${state.stage === "after_update" ? "is-active" : ""}" type="button" data-action="ch3-stage" data-stage="after_update">
          <span class="preset-tab-title">③ 2×2 局部更新</span>
          <span class="preset-tab-sub">仅 LM#1 降至 ${upd1.err.toFixed(2)}m</span>
        </button>
      </div>

      <div class="inspect-card">
        <p class="inspect-title">观测 LM#1 局部 2×2 更新实测账本</p>
        <dl class="inspect-grid">
          <div><dt>实测 z vs 粒子预测 zp</dt><dd>(${ch3.z_obs.r.toFixed(2)}m, ${ch3.z_obs.b_deg.toFixed(1)}°) vs (${ch3.zp_pred.r.toFixed(2)}m, ${ch3.zp_pred.b_deg.toFixed(1)}°)</dd></div>
          <div><dt>新息残差 dz = [Δr, Δb]</dt><dd>[${ch3.dz_innov.dr.toFixed(3)} m, +${ch3.dz_innov.db_deg.toFixed(2)}°]</dd></div>
          <div><dt>LM#1 误差 / 椭圆半轴变化</dt><dd>${bef1.err.toFixed(2)}m→${upd1.err.toFixed(2)}m / ${bef1.ell.a.toFixed(2)}→${upd1.ell.a.toFixed(2)}m</dd></div>
          <div><dt>其余路标与粒子位姿改动量</dt><dd>严格为 0（O(1) 局部更新）</dd></div>
        </dl>
      </div>`;

    const answered = state.answer !== null;
    html += `
      <section class="panel-block">
        <p class="panel-label">关键机制追问</p>
        <p class="prompt">等等！仔细看右上角位姿栏：<code>update_landmark</code> 把 <code>LM#1</code> 修准了，却<strong>完全没有修改这颗粒子自己的机器人位姿 <code>(x, y, θ)</code></strong>！那 FastSLAM 1.0 到底靠什么修正机器人的位置漂移？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.answer === "never_fix" ? "is-wrong" : ""}" type="button" data-action="ch3-answer" data-value="never_fix">FastSLAM 1.0 根本无法修正机器人位姿，机器人位置纯靠里程计硬扛</button>
          <button class="choice ${answered ? "is-correct" : ""}" type="button" data-action="ch3-answer" data-value="weight_and_resample">靠群体层面的“重要性权重打分 + 重采样”！单颗粒子在 FastSLAM 1.0 里不改自身位姿，但位姿猜歪的粒子算出的残差 dz 大、权重 w 低，会在重采样中被猜准位姿的粒子取代！</button>
        </div>
      </section>`;

    if (!answered) {
      html += `<div class="hint-row"><button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button></div>`;
    } else {
      const msg =
        "一针见血！在 FastSLAM 1.0 中，单颗粒子是一条“固执己见”的采样轨迹，它自己不回头改位姿，而是交给下一章的裁判函数 <code>compute_weight</code> 给全群 100 条轨迹打分判胜负！（注：进阶版 FastSLAM 2.0 则在此基础上把当前观测也拉进来微调粒子采样位姿）。";
      if (state.answer === "weight_and_resample") {
        html += state.helpUsed
          ? callout("neutral", `<strong>个体固守假说，群体优胜劣汰。</strong>${msg}`)
          : callout("correct", `<strong>豁然开朗！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>如果纯靠里程计早就飘出 6.5 米啦！秘诀在粒子群的权重筛选！</strong>${msg}`);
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

    const ch4 = DATA.chapter4_weights;
    const revealed = state.pickedId !== null;
    const cB = ch4.candidates.find((c) => c.id === "P_B");
    const cC = ch4.candidates.find((c) => c.id === "P_C");

    setScene({
      kicker: "重要性权重裁判 compute_weight · 画布直接点选交互",
      title: `点击候选粒子预测：为什么测距几乎零误差的 P_B 权重反而惨跌至 ${cB.w_norm_pct.toFixed(1)}%？`,
      caption: "短棒方向表示各粒子的假想车头朝向 yaw。",
      legend: [
        { swatch: "swatch-rfid", label: "已知老锚点 LM#0 (10,-2)" },
        { swatch: "swatch-true", label: "真实车位参考 (虚影)" },
        { swatch: "swatch-lm-est", label: "高似然优胜粒子" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock("直接在画布上点击 P_A ~ P_D（或下方按钮），预测重看 LM#0 时哪颗粒子斩获最高权重 w。");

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
        `<code>P_C</code> 距离与相对方位角双双吻合（<code>Δr=+0.12m, Δb=-2.7°</code>，马氏平方仅 <code>${cC.maha_sq.toFixed(3)}</code>），独揽 <strong>${cC.w_norm_pct.toFixed(1)}%</strong> 权重！反观同在 <code>6.9m</code> 等距圆弧上的 <code>P_B</code>：虽然测距残差极小（<code>Δr=${cB.dr.toFixed(2)}m</code>），但站位与朝向偏差导致相对夹角残差高达 <strong>${cB.db_deg.toFixed(1)}°</strong>，马氏平方飙至 <code>${cB.maha_sq.toFixed(2)}</code>，权重跌剩 <strong>${cB.w_norm_pct.toFixed(1)}%</strong>！`;

      if (state.pickedId === ch4.best_id) {
        html += state.helpUsed
          ? callout("neutral", `<strong>距离与方位角双把关筛出正确位姿与航向。</strong>${msg}`)
          : callout("correct", `<strong>眼力毒辣！</strong>${msg}`);
      } else if (state.pickedId === "P_B") {
        html += callout("wrong", `<strong>踩中“只对得上距离 r、却忽略相对方位角 b”的陷阱啦！</strong><br>${msg}`);
      } else {
        html += callout("wrong", `<strong>这颗粒子离真实位姿太远，测距残差过大！</strong><br>${msg}`);
      }

      html += `
        <div class="inspect-card">
          <p class="inspect-title">4 候选粒子 compute_weight 实算评分表</p>
          <dl class="inspect-grid">
            ${ch4.candidates
              .map(
                (c) => `
              <div>
                <dt>${c.id} (差 ${c.pos_err.toFixed(2)}m)</dt>
                <dd>Δr=${c.dr > 0 ? "+" : ""}${c.dr.toFixed(2)}m, Δb=${c.db_deg > 0 ? "+" : ""}${c.db_deg.toFixed(1)}° → <strong>${c.w_norm_pct.toFixed(1)}%</strong></dd>
              </div>`
              )
              .join("")}
          </dl>
        </div>`;

      html += deepDiveHtml(
        "再深入一点：对比第 8 课纯测距粒子滤波，测距+测角 z = [r, b] 多出了什么威力？",
        "第 8 课只有纯距离 <code>r</code>，单颗信标只能把粒子限制在一圈圆环上，且直接无法约束车头角 <code>yaw</code>；本课同时观测相对方位角 <code>b = atan2(dy, dx) - yaw</code>，哪怕只看一颗老锚点 <code>LM#0</code>，就能当场揪出像 <code>P_B</code> 这样车头歪斜的粒子！"
      );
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

    const ch5 = DATA.chapter5_resampling;
    const lc = ch5.loop_closure;
    const kfs = lc.keyframes;
    const kf = kfs[state.kfIndex] || kfs[4];

    setScene({
      kicker:
        state.viewMode === "comb"
          ? "8 粒子低方差重采样原理图 · 连车带图整本克隆"
          : `66.0s 整圆回环实验 · 第 ${kf.step} 拍 (t = ${kf.t.toFixed(1)}s)`,
      title:
        state.viewMode === "comb"
          ? "淘汰低分粒子的同时撕毁其歪地图，把优胜者的精准私人地图克隆给全场！"
          : "64.7s 盲区发散 (散布 5.47m) → 64.8s 重逢 LM#0 触发重采样一拍坍缩 (1.72m)！",
      caption: "左上角紫点云代表 100 颗粒子各自私藏的 LM#7 坐标分布。",
      legend: [
        { swatch: "swatch-particle", label: "100 粒子位姿云" },
        { swatch: "swatch-purple", label: "100 本私人地图中的 LM#7 云" },
        { swatch: "swatch-lm-est", label: "重逢锚点视线与加权路标" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock("切换“整圆回环轨迹”与“8 粒子连车带图克隆梳子”，看清没有互协方差矩阵时如何隔空修好远端路标。");

    html += `
      <div class="toggle-row">
        <button class="toggle-pill ${state.viewMode === "loop" ? "is-active" : ""}" type="button" data-action="ch5-mode" data-mode="loop">
          ${state.viewMode === "loop" ? "✓ 66s 整圆回环坍缩视图" : "66s 整圆回环坍缩视图"}
        </button>
        <button class="toggle-pill ${state.viewMode === "comb" ? "is-active" : ""}" type="button" data-action="ch5-mode" data-mode="comb">
          ${state.viewMode === "comb" ? "✓ 8 粒子连车带图克隆梳子" : "8 粒子连车带图克隆梳子"}
        </button>
      </div>`;

    if (state.viewMode === "loop") {
      const kfBtns = [
        { idx: 0, title: "3.0s 预热毕", sub: "定准起始 LM#0" },
        { idx: 2, title: "51.0s 西弧", sub: "漂移中记下 LM#7" },
        { idx: 3, title: "64.7s 回环前夕", sub: "散布涨至 5.47m!" },
        { idx: 4, title: "64.8s 回环闭合!", sub: "N_eff=12.1 重采样" },
        { idx: 5, title: "65.5s 持续收紧", sub: "LM#7 散布 0.31m" },
      ];
      html += `
        <div class="preset-tabs three">
          ${kfBtns
            .map(
              (b) => `
            <button class="preset-tab ${b.idx === 3 ? "is-warn" : ""} ${state.kfIndex === b.idx ? "is-active" : ""}" type="button" data-action="ch5-kf" data-idx="${b.idx}">
              <span class="preset-tab-title">${b.title}</span>
              <span class="preset-tab-sub">${b.sub}</span>
            </button>`
            )
            .join("")}
        </div>
        <div class="inspect-card">
          <p class="inspect-title">t = ${kf.t.toFixed(1)} s 群体回环账本（无重采样对照 RMSE=${lc.rmse_no_resample.toFixed(2)}m）</p>
          <dl class="inspect-grid">
            <div><dt>有效粒子数 N_eff / 触发重采样</dt><dd>${kf.n_eff.toFixed(2)} / ${kf.did_resample ? "是 (<66.7!)" : "否"}</dd></div>
            <div><dt>车位姿云散布 / 定位误差</dt><dd>${kf.spread.toFixed(3)} m / ${kf.pos_err.toFixed(3)} m</dd></div>
            <div><dt>远端未见 LM#7 私人地图散布</dt><dd>${kf.lm7_spread !== null ? `${kf.lm7_spread.toFixed(3)} m` : "尚未首见"}</dd></div>
            <div><dt>开启 vs 关闭重采样全程 RMSE</dt><dd>${lc.rmse_with_resample.toFixed(3)} m vs ${lc.rmse_no_resample.toFixed(3)} m</dd></div>
          </dl>
        </div>`;
    } else {
      const cb = ch5.comb_demo;
      const dropPct = ((1.0 - cb.mean_lm7_err_after / cb.mean_lm7_err_before) * 100).toFixed(1);
      html += `
        <div class="inspect-card">
          <p class="inspect-title">8 粒子连车带图克隆账本</p>
          <dl class="inspect-grid">
            <div><dt>优胜粒子 P#2 / P#4 克隆次数</dt><dd>P#2 克隆 ${cb.clone_counts[2]} 份 · P#4 克隆 ${cb.clone_counts[4]} 份</dd></div>
            <div><dt>被直接淘汰的错位账本数</dt><dd>${cb.clone_counts.filter((c) => c === 0).length} 本画歪地图彻底销毁</dd></div>
            <div><dt>重采样前远端 LM#7 均差</dt><dd>${cb.mean_lm7_err_before.toFixed(3)} m</dd></div>
            <div><dt>连图克隆后远端 LM#7 均差</dt><dd>${cb.mean_lm7_err_after.toFixed(3)} m（直降 ${dropPct}%！）</dd></div>
          </dl>
        </div>`;
    }

    const answered = state.answer !== null;
    html += `
      <section class="panel-block">
        <p class="panel-label">工程深拷贝陷阱判断</p>
        <p class="prompt">在重采样克隆优胜粒子时，如果程序员图省事写了浅引用赋值 <code>particles[i].lm = winner.lm</code>（没有拷贝独立数组副本），接下来运行会发生什么？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.answer === "faster_same" ? "is-wrong" : ""}" type="button" data-action="ch5-answer" data-value="faster_same">运行更快且结果完全等价，因为反正大家继承的是同一张地图</button>
          <button class="choice ${answered ? "is-correct" : ""}" type="button" data-action="ch5-answer" data-value="shared_aliasing">严重内存别名污染！所有子代粒子会共用同一块 lm/lmP 内存——下一拍粒子 #0 修改地图会篡改其他粒子的账本，且同一帧对同一块协方差连缩 100 次导致假性锁死</button>
        </div>
      </section>`;

    if (!answered) {
      html += `<div class="hint-row"><button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button></div>`;
    } else {
      const msg =
        "克隆后子代粒子必须各自走向不同的未来轨迹！因此在 Python / NumPy 生产代码中务必对被克隆粒子做独立数组深拷贝（<code>.copy()</code> / <code>deepcopy</code>），切忌让多颗粒子共享可变切片视图。";
      if (state.answer === "shared_aliasing") {
        html += state.helpUsed
          ? callout("neutral", `<strong>连图克隆必须保证子代账本内存独立。</strong>${msg}`)
          : callout("correct", `<strong>满分工程嗅觉！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>子代粒子下一拍就会分道扬镳，绝不能共用同一块可变数组！</strong>${msg}`);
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
        <p class="eyebrow">规则卡 · M4 粒子分解 SLAM 收束</p>
        <h2 id="summary-title">FastSLAM 1.0 的四句话</h2>
        <ol class="summary-list">
          <li><strong>轨迹定则路标独：</strong>给定机器人历史轨迹 <code>x_{1:t}</code> 后，各路标观测误差条件独立——一举拆掉 <code>O(N²)</code> 大矩阵。</li>
          <li><strong>粒子管车、小块管图：</strong><code>M</code> 颗粒子采样 3 维位姿承载车体散布，每颗粒子内嵌 <code>N</code> 个独立 <code>2×2</code> EKF 线性维护路标。</li>
          <li><strong>残差打分判优劣：</strong>更新步局部收缩 <code>2×2</code> 路标椭圆，同时用距离与夹角二维高斯似然 <code>compute_weight</code> 给轨迹假说打分。</li>
          <li><strong>连人带图共进退：</strong><code>N_eff &lt; NTH</code> 重采样时独立深拷贝优胜粒子的位姿与整套私人地图，无需互协方差照样完成全局回环闭合。</li>
        </ol>
        <p class="next-lesson">
          <strong>平台已上线 12 门交互课全地图：</strong><br>
          • 路径规划：<a class="inline-link" href="../dijkstra/index.html" data-external="true">1. Dijkstra</a> → <a class="inline-link" href="../a-star/index.html" data-external="true">2. A*</a> · <a class="inline-link" href="../rrt/index.html" data-external="true">5. RRT</a> → <a class="inline-link" href="../rrt-star/index.html" data-external="true">6. RRT*</a><br>
          • 路径跟踪：<a class="inline-link" href="../pure-pursuit/index.html" data-external="true">3. Pure Pursuit</a> → <a class="inline-link" href="../stanley/index.html" data-external="true">4. Stanley</a><br>
          • 定位与建图：<a class="inline-link" href="../ekf/index.html" data-external="true">7. EKF 定位</a> → <a class="inline-link" href="../particle-filter/index.html" data-external="true">8. 粒子滤波</a> → <a class="inline-link" href="../lidar-to-grid-map/index.html" data-external="true">9. 激光雷达栅格建图</a><br>
          • 同时定位与建图：<a class="inline-link" href="../ekf-slam/index.html" data-external="true">10. EKF-SLAM</a> → <strong>11. FastSLAM 1.0（本课）</strong> → <a class="inline-link" href="../fastslam2/index.html" data-external="true">12. FastSLAM 2.0</a>（后续可拓展 Graph-Based SLAM）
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

    const ch6 = DATA.chapter6_experiments;
    const revealed = state.prediction !== null;
    const runs = state.expGroup === "np" ? ch6.by_np : ch6.by_r;
    const curRun = revealed
      ? runs.find((r) => r.key === state.focusKey) || runs[0]
      : ch6.by_r[1];

    setScene({
      kicker: "单变量受控实验 · 粒子数 N_PARTICLE 与提议噪声 R 倍率",
      title: "过窄 0.08×R 粒子贫化跟丢 vs 默认 100 粒子精准锁死 vs 稀疏/过宽退化",
      caption: "下方曲线同步对比同一观测流下三档参数的实时位置误差。",
      legend: [
        { swatch: "swatch-true", label: "真实圆弧" },
        { swatch: "swatch-slam", label: "当前实验估计轨迹" },
        { swatch: "swatch-rfid", label: "8 颗真实路标" },
        { swatch: "swatch-lm-est", label: "最终建出的路标 ×" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock("先预测提议分布噪声 R 设得过窄的后果，再切换 N_PARTICLE 与 R 两组单变量实验理解 FastSLAM 1.0 的边界。");

    if (!revealed) {
      html += `
        <section class="panel-block">
          <p class="panel-label">先预测再揭示</p>
          <p class="prompt">本场景真实里程计带有 <code>+0.01 rad/s</code> 偏航零偏；如果把粒子预测步的采样噪声缩得很窄（<code>0.08 × R</code>，过度相信里程计），50 秒运行会怎样？</p>
          <div class="choice-row stacked">
            <button class="choice" type="button" data-action="ch6-predict" data-value="smoother">粒子抱团更紧，轨迹比默认参数更平滑更精准</button>
            <button class="choice" type="button" data-action="ch6-predict" data-value="deprivation">触发“粒子贫化（Particle Deprivation）”：盲撒的粒子团太窄，漏掉了真实轨迹所在区域，重采样只能在错位粒子里矮子拔将军，误差恶化数倍</button>
          </div>
        </section>
        <div class="hint-row">
          <button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button></div>`;
    } else {
      const msg =
        "FastSLAM 1.0 直接拿里程计做提议分布：<code>0.08 × R</code> 撒出的粒子团太窄，覆盖不到偏置之外的真实圆弧，<strong>RMSE 暴涨近 5 倍至 1.741 m</strong>！反过来盲目放大到 <code>3.5 × R</code> 又会让绝大部分粒子乱撒浪费（RMSE <code>3.948 m</code>）——这直接催生了融合当拍传感器观测 <code>z_t</code> 引导采样位姿的 <strong>FastSLAM 2.0</strong>！";
      if (state.prediction === "deprivation") {
        html += state.helpUsed
          ? callout("neutral", `<strong>纯里程计提议分布最怕 R 与真实误差失配。</strong>${msg}`)
          : callout("correct", `<strong>直击 FastSLAM 1.0 命门！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>恰恰相反，粒子团太窄把正确轨迹彻底漏在外面啦！</strong>${msg}`);
      }

      html += `
        <div class="toggle-row">
          <button class="toggle-pill ${state.expGroup === "r" ? "is-active" : ""}" type="button" data-action="ch6-group" data-group="r">
            ${state.expGroup === "r" ? "✓ 实验组 A：提议噪声 R 倍率" : "实验组 A：提议噪声 R 倍率"}
          </button>
          <button class="toggle-pill ${state.expGroup === "np" ? "is-active" : ""}" type="button" data-action="ch6-group" data-group="np">
            ${state.expGroup === "np" ? "✓ 实验组 B：粒子数 N_PARTICLE" : "实验组 B：粒子数 N_PARTICLE"}
          </button>
        </div>

        <div class="preset-tabs three">
          ${runs
            .map((r) => {
              const shortT =
                state.expGroup === "np"
                  ? `NP = ${r.n_particle}`
                  : `${r.r_scale} × R`;
              return `
              <button class="preset-tab ${!r.is_default ? "is-warn" : ""} ${state.focusKey === r.key ? "is-active" : ""}" type="button" data-action="ch6-focus" data-focus="${r.key}">
                <span class="preset-tab-title">${shortT}</span>
                <span class="preset-tab-sub">RMSE ${r.rmse.toFixed(2)}m</span>
              </button>`;
            })
            .join("")}
        </div>

        <div class="inspect-card">
          <p class="inspect-title">${curRun.label}</p>
          <dl class="inspect-grid">
            <div><dt>全程位置 RMSE</dt><dd>${curRun.rmse.toFixed(3)} m</dd></div>
            <div><dt>全场最大瞬时位置误差</dt><dd>${curRun.max_err.toFixed(3)} m</dd></div>
            <div><dt>8 路标最大定位误差</dt><dd>${curRun.max_lm_err.toFixed(3)} m</dd></div>
            <div><dt>500 拍触发重采样次数</dt><dd>${curRun.resample_count} 次</dd></div>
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
        if (idx === 0) state.answer = "exact_cond_indep";
        else if (idx === 1) state.answer = "carried_by_swarm";
        else if (idx === 2) state.answer = "weight_and_resample";
        else if (idx === 3) state.pickedId = DATA.chapter4_weights.best_id;
        else if (idx === 4) state.answer = "shared_aliasing";
        else if (idx === 5) state.prediction = "deprivation";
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
      case "ch1-toggle": {
        const k = el.dataset.key;
        state[k] = !state[k];
        renderLesson();
        break;
      }
      case "ch1-scale":
        state.scaleIdx = Number(el.dataset.idx);
        renderLesson();
        break;
      case "ch1-answer":
        state.helpUsed = false;
        state.answer = el.dataset.value;
        renderLesson();
        break;

      // Chapter 2
      case "ch2-focus":
        state.focusKey = el.dataset.key;
        renderLesson();
        break;
      case "ch2-cloud":
        state.showCloud = !state.showCloud;
        renderLesson();
        break;
      case "ch2-answer":
        state.helpUsed = false;
        state.answer = el.dataset.value;
        renderLesson();
        break;

      // Chapter 3
      case "ch3-stage":
        state.stage = el.dataset.stage;
        renderLesson();
        break;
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
      case "ch5-mode":
        state.viewMode = el.dataset.mode;
        renderLesson();
        break;
      case "ch5-kf":
        state.kfIndex = Number(el.dataset.idx);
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
      case "ch6-group":
        state.expGroup = el.dataset.group;
        state.focusKey = state.expGroup === "np" ? "np_5" : "r_008";
        renderLesson();
        break;
      case "ch6-focus":
        state.focusKey = el.dataset.focus;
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
