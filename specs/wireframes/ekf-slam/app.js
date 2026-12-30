/* Interactive state & six-chapter guided flow for the EKF-SLAM wireframe.
 * Zero persistence: no localStorage/sessionStorage writes; reload returns to Overview.
 */
(() => {
  "use strict";

  const DATA = window.EKF_SLAM_WIREFRAME;
  const DRAW = window.EKFSlamDraw;

  const RULE_STEPS = [
    "先预测：车按里程计往前挪，位置误差会变大",
    "认路标：眼前这颗是老的还是新的？",
    "新路标：先按当前视角写进同一张估计",
    "看到老路标：车和地图一起修正",
  ];

  const CHAPTERS = [
    {
      id: "chicken_and_egg_deadlock",
      shortTitle: "鸡生蛋死锁与联合破局",
      title: "“鸡生蛋”死锁：既无地图也无 GPS 时会发生什么？",
      question: "没有第 7 课的已知信标表，也没有第 9 课的精准位姿——直接用里程计把沿途看到的路标画在纸上，50 秒后地图长什么样？",
      hint: "对比橙色散乱重影点云（用纯航迹推算直接画路标）与绿色十字（EKF-SLAM 联合收敛后的 4 颗路标）。",
      check: {
        prompt: "对比第 7 课 EKF 定位与本课 EKF-SLAM，两者最本质的区别是什么？",
        options: [
          "EKF-SLAM 的状态向量更短，只保留机器人的线速度",
          "EKF 定位只估计机器人自身位姿（路标坐标作为已知常量输入）；EKF-SLAM 把机器人位姿与所有已发现的路标坐标拼进同一个联合向量同步估计",
          "两者状态向量完全相同，只是传感器测程不同",
        ],
        answer: 1,
        explanation:
          "把未知路标升格为待估状态变量，正是 SLAM 同时解开“我在哪”和“路标在哪”互锁方程的关键一步。",
      },
    },
    {
      id: "state_augmentation",
      shortTitle: "状态为什么会越画越大",
      title: "会“长大”的状态向量：发现新地标时的状态扩维",
      question: "出发第 0 秒，估计里只有车的位置和朝向 3 个数；走到第 11.6 秒突然扫到西北角新路标时，为什么要多出 2 个数，矩阵也跟着变大？",
      hint: "依次点选第 0 → 1 → 115 → 116 拍，观察右侧协方差矩阵如何从 3×3 扩充为 9×9 再扩至 11×11。",
      check: {
        prompt: "在二维点特征 EKF-SLAM 中，机器人位姿占 3 维，目前已累计登记了 10 颗路标（每颗占 2 维 [m_x, m_y]），此时联合协方差矩阵的维度是多少？",
        options: [
          "10 × 10",
          "23 × 23（状态向量长 3 + 2×10 = 23，协方差矩阵含 529 个元素）",
          "始终保持 3 × 3 不变",
        ],
        answer: 1,
        explanation:
          "每颗新路标为状态向量增加 2 行，协方差矩阵随之扩充 2 行 2 列，总规模为 (3 + 2n) × (3 + 2n)。",
      },
    },
    {
      id: "mahalanobis_association",
      shortTitle: "老路标还是新路标",
      title: "数据关联：眼前的观测是“老朋友重逢”还是“新地标登场”？",
      question: "传感器只报回距离和夹角，没有贴路标编号！为什么不能只按直线距离找最近的那颗，而要看它自己的“不确定椭圆”？",
      hint: "看两颗候选路标的置信椭圆：谁的椭圆自然罩住了红色新测点 z？直接点击画布上的那颗路标！",
      check: {
        prompt: "给所有已知路标算完“置信度加权距离”后，算法在列表末尾再放一个门槛值 2.0，然后取最小。这个末尾门槛什么时候会被选中？",
        options: [
          "充当“新路标守门员”：只有当全部已知路标的置信度加权距离都大于 2.0 时，最小值才会落在该门槛上，触发新建路标",
          "纯粹为了避免对空列表求最小值报错，填任何正数效果一样",
          "把每颗路标的测量距离都强行增加 2 米",
        ],
        answer: 0,
        explanation:
          "这个门槛把“0 颗路标初始建图”“匹配最佳已知路标”与“超出所有老路标置信椭圆、新建路标”三种分支统一在一起。",
      },
    },
    {
      id: "cross_covariance_spring",
      shortTitle: "互协方差“弹簧网”纠偏",
      title: "看不见的“弹簧网”：为什么看一眼老地标，能隔空修好远处的盲区地标？",
      question: "机器人在漂移时画歪了远处的 LM#1；下一拍它只观测起点旁的 LM#0（完全没看 LM#1），为什么 10 米外的 LM#1 也会自动跳回真值？",
      hint: "来回切换“完整 EKF-SLAM 更新”与“反例：抹零非对角块”，对比右侧 7×7 矩阵里的紫色互协方差块与左图 LM#1 跳变。",
      check: {
        prompt: "只观测一颗路标时，为什么车的位置修正会顺带改变远处根本未观测到的路标？",
        options: [
          "代码用循环把本次位置修正量硬性平摊给了每颗路标",
          "因为这些路标和车曾经一起漂移，联合协方差记录了这种误差相关性；修正车时，相关路标会按相关性一起被带动",
          "未被看到的路标自己有独立定位芯片",
        ],
        answer: 1,
        explanation:
          "互协方差 Σ_{m_i, x} 忠实记录了“当初建这座路标时车偏了多少”；车一旦被老锚点拉正，所有曾与车共患难的路标按相关比例同步归位！",
      },
    },
    {
      id: "loop_closure_collapse",
      shortTitle: "回环闭合：一拍坍缩",
      title: "回环闭合（Loop Closure）：阔别重逢时的一拍坍缩",
      question: "机器人顶着 14m 有限视野绕大圆一整圈：在西侧盲区越走越没底，直到第 59.1s 重新认出起点旁的 LM#0 时会发生什么？",
      hint: "先点“59.0s 回环前夕峰值”看橙色大圆，再点“59.1s 重逢回环瞬间”看青色小圆与底部断崖下跌曲线！",
      check: {
        prompt: "为什么回环闭合（重新关联上出发早期定准的 LM#0）比沿途新建一颗新路标，能带来剧烈得多的不确定度下降？",
        options: [
          "早期老路标在里程计尚未累积漂移时就已入库，世界坐标方差极小，相当于全局高精度锚点；而漂移区新建的路标自身就背负着巨大的车体漂移方差",
          "因为 0 号路标反射的信号强度比其他路标大 10 倍",
          "回环闭合会触发代码把协方差矩阵强制清零",
        ],
        answer: 0,
        explanation:
          "新路标只能提供“相对未来的局部增量约束”，唯有与低方差历史锚点重逢（Loop Closure）才能闭合整条误差链！",
      },
    },
    {
      id: "mdist_threshold_and_on2",
      shortTitle: "关联门槛与算力边界",
      title: "认错一次会怎样？路标越多为什么越算不动？",
      question: "认领门槛设得太严（0.45）或太宽（25.0）会引发什么灾难？路标上万颗时为什么 EKF-SLAM 算不动了？",
      hint: "揭示预测后，依次对比 0.45（分裂 17 颗重影）、2.0（默认 4 颗精准）与 25.0（错认合并全图飞散）的绿十字和误差曲线。",
      check: {
        prompt: "当环境路标数量增长到 N 颗（例如 N = 10,000）时，标准 EKF-SLAM 每步更新联合协方差矩阵的代价怎样增长？",
        options: [
          "几乎不变，耗时与路标数无关",
          "按路标数的平方增长（稠密矩阵含大量互协方差项，每次观测都要读写全图），这正是促生粒子分解 FastSLAM 与稀疏图优化 Graph-SLAM 的原因",
          "路标越多，协方差矩阵反而越小",
        ],
        answer: 1,
        explanation:
          "成也稠密互协方差，困也稠密互协方差：平方级的存储与更新开销，加上单高斯无法撤回错误数据关联，构成了经典 EKF-SLAM 的两大历史边界。",
      },
    },
  ];

  function createInitialChapterStates() {
    return [
      {
        showNaive: true,
        showSlam: true,
        answer: null,
        helpUsed: false,
        hintOpen: false,
        checkChoice: null,
        checkRevealed: false,
      },
      {
        snapKey: "step_116",
        answer: null,
        helpUsed: false,
        hintOpen: false,
        checkChoice: null,
        checkRevealed: false,
      },
      {
        pickedId: null,
        showCloud: true,
        showEuclid: true,
        helpUsed: false,
        hintOpen: false,
        checkChoice: null,
        checkRevealed: false,
      },
      {
        stage: "coupled",
        answer: null,
        helpUsed: false,
        hintOpen: false,
        checkChoice: null,
        checkRevealed: false,
      },
      {
        kfIndex: 5, // step 591 (t = 59.1s Loop Closure snap!)
        answer: null,
        helpUsed: false,
        hintOpen: false,
        checkChoice: null,
        checkRevealed: false,
      },
      {
        focusKey: "th_2500",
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
        feedback = `<div class="check-feedback">${callout("wrong", "<strong>再想一想：</strong>结合左侧协方差矩阵与路标关联变化对照，可重选或点击“先看解释”。")}</div>`;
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
    if (index === 1) return 2;
    if (index === 2) return 1;
    if (index === 3 || index === 4) return 3;
    return 1;
  }

  function renderRuleRail(stepIdx) {
    dom.ruleRail.innerHTML =
      `<span class="rule-rail-title">EKF-SLAM 主循环</span>` +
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

    const ch1 = DATA.chapter1_deadlock;
    setScene({
      kicker: "无先验地图 · 无全局 GPS · 50.0s (500 拍) 未知环境探索",
      title: "解耦直投的重影废图 vs EKF-SLAM 轨迹与路标双双收敛",
      caption: "琥珀菱形为事先未知的真实路标，绿十字为算法在线建出的路标。",
      legend: [
        { swatch: "swatch-true", label: "真实圆弧" },
        { swatch: "swatch-dr", label: "纯航迹推算与重影点云" },
        { swatch: "swatch-slam", label: "EKF-SLAM 估计轨迹" },
        { swatch: "swatch-lm-est", label: "SLAM 收敛路标 ×" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock("开关对比“用航迹推算直接画路标”与“EKF-SLAM 联合估计”，观察无 GPS 下如何锁死漂移。");

    html += `
      <div class="toggle-row">
        <button class="toggle-pill ${state.showNaive ? "is-active" : ""}" type="button" data-action="ch1-toggle" data-key="showNaive">
          ${state.showNaive ? "✓ 纯航迹推算 + 直接投点重影" : "纯航迹推算 + 直接投点重影"}
        </button>
        <button class="toggle-pill ${state.showSlam ? "is-active" : ""}" type="button" data-action="ch1-toggle" data-key="showSlam">
          ${state.showSlam ? "✓ EKF-SLAM 联合定位建图" : "EKF-SLAM 联合定位建图"}
        </button>
      </div>

      <div class="inspect-card">
        <p class="inspect-title">500 拍无先验探索实测账本（固定种子 3）</p>
        <dl class="inspect-grid">
          <div><dt>纯航迹推算 RMSE / 末尾漂移</dt><dd>${ch1.dr_rmse.toFixed(3)} m / ${ch1.dr_final_err.toFixed(2)} m</dd></div>
          <div><dt>EKF-SLAM 轨迹 RMSE / 末尾误差</dt><dd>${ch1.slam_rmse.toFixed(3)} m / ${ch1.slam_final_err.toFixed(2)} m</dd></div>
          <div><dt>在线发现并收敛路标数</dt><dd>4 颗（误差均 &lt; 0.26 m）</dd></div>
          <div><dt>相对纯里程计漂移降幅</dt><dd>-94.9%（全程零 GPS 输入）</dd></div>
        </dl>
      </div>`;

    const answered = state.answer !== null;
    html += `
      <section class="panel-block">
        <p class="panel-label">自洽锚点判断</p>
        <p class="prompt">既没有外部 GPS 也没有现成地图，EKF-SLAM 凭什么能把里程计高达 <code>3.98 m</code> 的漂移压回到 <code>0.20 m</code>？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.answer === "magic_u" ? "is-wrong" : ""}" type="button" data-action="ch1-answer" data-value="magic_u">因为程序偷偷读取了无噪声的真实速度</button>
          <button class="choice ${answered ? "is-correct" : ""}" type="button" data-action="ch1-answer" data-value="static_landmarks">因为环境路标静止不动！只要机器人在不同时刻反复观测同一批静止路标，相对距离与夹角的几何一致性就反过来锁住了车体漂移</button>
        </div>
      </section>`;

    if (!answered) {
      html += `<div class="hint-row"><button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button></div>`;
    } else {
      const msg =
        "就像蒙眼在陌生屋里摸着同一张桌子走：虽然一开始不知道桌子绝对坐标，但只要手一直搭在静止桌角上，你就绝不会越走越偏到门外去！";
      if (state.answer === "static_landmarks") {
        html += state.helpUsed
          ? callout("neutral", `<strong>静止路标提供自洽几何锚定。</strong>${msg}`)
          : callout("correct", `<strong>太精准了！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>算法拿到的只有带大噪声的 ud！</strong>${msg}`);
      }
      html += whyBlock(
        "<p>注意一个重要物理事实：因为出发在 <code>(0, 0, 0)</code> 没有任何外部绝对参考系，整张 SLAM 地图的原点与朝向完全锚定在<strong>出发那一刻的初始坐标系</strong>上。</p>"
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

    const snap =
      DATA.chapter2_augmentation.snapshots[state.snapKey] ||
      DATA.chapter2_augmentation.snapshots.step_116;

    setScene({
      kicker: "动态状态扩维 · 边走边长大的矩阵",
      title: "左：极坐标反投影新路标 · 右：联合协方差矩阵实时扩容",
      caption: "青色虚线大圆表示传感器的最大探测半径 20m。",
      legend: [
        { swatch: "swatch-slam", label: "机器人位姿 [x, y, θ]" },
        { swatch: "swatch-lm-est", label: "已登记入库路标" },
        { swatch: "swatch-spring", label: "矩阵紫区：车—路标互协方差" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock("切换探索过程中的 4 个扩维时刻，观察状态向量如何从 3 维长到 11 维，以及协方差矩阵的分块结构。");
    html += whyBlock(
      `<p><strong>“反投影”是什么：</strong>传感器给的是相对车头的距离和方位；用发现路标那一刻的车体位姿，把它换算成世界坐标 <code>m_x = x + d·cos(θ + φ)</code>、<code>m_y = y + d·sin(θ + φ)</code>。这不是再扫一次，而是把同一次观测从“车头坐标”换到“地图坐标”；所以新路标会继承当时车体的位置误差。</p>`
    );

    const tabs = [
      { key: "step_0", title: "第 0 拍 (0.0s)", sub: "0 路标 · 3×3 矩阵" },
      { key: "step_1", title: "第 1 拍 (0.1s)", sub: "首见 3 颗 · 扩至 9×9" },
      { key: "step_115", title: "第 115 拍 (11.5s)", sub: "逼近西北角 · 仍 9×9" },
      { key: "step_116", title: "第 116 拍 (11.6s)", sub: "首见 LM#3 · 扩至 11×11!" },
    ];

    html += `
      <div class="preset-tabs four">
        ${tabs
          .map(
            (tb) => `
          <button class="preset-tab ${state.snapKey === tb.key ? "is-active" : ""}" type="button" data-action="ch2-snap" data-snap="${tb.key}">
            <span class="preset-tab-title">${tb.title}</span>
            <span class="preset-tab-sub">${tb.sub}</span>
          </button>`
          )
          .join("")}
      </div>

      <div class="inspect-card">
        <p class="inspect-title">t = ${snap.t.toFixed(1)} s 联合状态结构账本</p>
        <dl class="inspect-grid">
          <div><dt>已入库路标数</dt><dd>${snap.n_lm} 颗</dd></div>
          <div><dt>状态向量 X 维度</dt><dd>(3 + 2×${snap.n_lm}) × 1 = ${snap.state_dim} × 1</dd></div>
          <div><dt>联合协方差矩阵规模</dt><dd>${snap.state_dim} × ${snap.state_dim} = ${snap.state_dim * snap.state_dim} 个元素</dd></div>
          <div><dt>新路标反投影公式</dt><dd>x + d·[cos(θ+φ), sin(θ+φ)]</dd></div>
        </dl>
      </div>`;

    const answered = state.answer !== null;
    html += `
      <section class="panel-block">
        <p class="panel-label">新路标不确定度来源判断</p>
        <p class="prompt">在第 116 拍刚把西北角新路标 <code>LM#3</code> 反投影加入地图时，它在世界坐标系下的初始不确定度由什么决定？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.answer === "sensor_only" ? "is-wrong" : ""}" type="button" data-action="ch2-answer" data-value="sensor_only">只取决于测距测角传感器本身的测量误差，与机器人当时漂没漂移无关</button>
          <button class="choice ${answered ? "is-correct" : ""}" type="button" data-action="ch2-answer" data-value="robot_plus_sensor">既取决于传感器测距测角误差，更直接继承了发现它那一刻机器人自身的位姿与朝向不确定度（并在矩阵紫区种下互协方差）</button>
        </div>
      </section>`;

    if (!answered) {
      html += `<div class="hint-row"><button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button></div>`;
    } else {
      const msg =
        "看反投影公式 <code>m_x = x + d·cos(θ + φ)</code>：机器人自己的位置和朝向就在等号右边！新路标不是独立测量出来的，它刚加入时就继承了车当时的位置误差；这个相关性会被写进联合协方差，成为紫色非对角块。";
      if (state.answer === "robot_plus_sensor") {
        html += state.helpUsed
          ? callout("neutral", `<strong>反投影天然继承车体不确定度。</strong>${msg}`)
          : callout("correct", `<strong>一语中的！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>如果车自己偏了 1 米，反算出的路标必然也跟着偏 1 米！</strong>${msg}`);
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
    const { ctx, width, height } = DRAW.prepareCanvas(dom.sceneCanvas);
    DRAW.drawChapter3(ctx, { x: 0, y: 0, w: width, h: height }, state);

    const ch3 = DATA.chapter3_association;
    const cA = ch3.candidates[0];
    const cB = ch3.candidates[1];
    const revealed = state.pickedId !== null;

    setScene({
      kicker: "未知数据关联 · 眼前这颗是老的还是新的",
      title: "对照这一拍读数：为什么欧氏更远的 LM_B 反而在马氏距离下胜出？",
      caption: "椭圆代表约 2.2σ 置信范围；关联门槛为 2.0。",
      legend: [
        { swatch: "swatch-slam", label: "观测反投影点 z" },
        { swatch: "swatch-rfid", label: "高精度老锚点 LM_A" },
        { swatch: "swatch-ell", label: "倾斜大椭圆路标 LM_B" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock("先把这一拍的马氏读数摆出来，再点击候选路标核对：图中撒点是候选椭圆里的概率样本，虚线圈是以候选为圆心、经过观测的欧氏等距圈。");

    html += `
      <div class="toggle-row" aria-label="第 3 章图层">
        <button class="toggle-pill ${state.showCloud ? "is-active" : ""}" type="button" data-action="ch3-layer" data-layer="showCloud">${state.showCloud ? "✓ " : ""}概率撒点</button>
        <button class="toggle-pill ${state.showEuclid ? "is-active" : ""}" type="button" data-action="ch3-layer" data-layer="showEuclid">${state.showEuclid ? "✓ " : ""}欧氏等距圈</button>
      </div>`;

    const bearingDeg = (ch3.z_obs[1] * 180 / Math.PI).toFixed(2);
    const dMa = Math.sqrt(cA.mahal_sq);
    const dMb = Math.sqrt(cB.mahal_sq);
    html += `
      <div class="inspect-card">
        <p class="inspect-title">这一刻的马氏读数</p>
        <dl class="inspect-grid">
          <div><dt>机器人位姿</dt><dd>(${ch3.robot_xy[0].toFixed(1)}, ${ch3.robot_xy[1].toFixed(1)}) · 航向 ${ch3.robot_yaw_deg}°</dd></div>
          <div><dt>观测</dt><dd>距离 ${ch3.z_obs[0].toFixed(2)}m · 相对机头 ${bearingDeg}°</dd></div>
          <div><dt>反投影点</dt><dd>(${ch3.z_proj_xy[0].toFixed(2)}, ${ch3.z_proj_xy[1].toFixed(2)})</dd></div>
          <div><dt>LM_A：欧氏 / d_M² / d_M</dt><dd>${cA.euclid_dist.toFixed(3)}m / ${cA.mahal_sq.toFixed(3)} / ${dMa.toFixed(3)}</dd></div>
          <div><dt>LM_B：欧氏 / d_M² / d_M</dt><dd>${cB.euclid_dist.toFixed(3)}m / ${cB.mahal_sq.toFixed(3)} / ${dMb.toFixed(3)}</dd></div>
          <div><dt>关联门槛</dt><dd>2.0（和 d_M² 比较）</dd></div>
        </dl>
      </div>`;
    html += callout(
      "neutral",
      "<strong>马氏距离是什么：</strong>它先用候选路标自己的不确定椭圆量这颗观测的偏差，再平方；所以同一颗观测对每颗候选各有一个 d_M²。关联门槛 2.0 比较的是平方值；开平方后才是通常说的马氏距离。"
    );
    html += whyBlock(
      `<p><strong>直接回答：不能只按直线距离找最近的候选。</strong>因为每个候选路标不是一个精确点，而是带着自己的不确定椭圆。LM_A 的不确定圆很小，观测离它 0.891m 已经落在圆外；LM_B 的椭圆又长又斜，1.159m 的观测仍在它的可接受范围里。直线更近，不一定解释得通。</p>
       <p><strong>为什么用马氏距离：</strong>它拿每颗候选自己的不确定椭圆当尺子，把观测偏差换算成“这颗观测对这颗候选来说有多离谱”的 <code>d_M²</code>；相关性也一起算进去了。对所有已知路标取最小：若最小值低于门槛 2.0，就归给这颗老路标；若所有候选都高于门槛，才判定为谁都不像的新路标。</p>`
    );

    const options = [
      { id: "lm_0", label: `归给 LM_A (欧氏较近 ${cA.euclid_dist.toFixed(2)}m)` },
      { id: "lm_1", label: `归给 LM_B (欧氏较远 ${cB.euclid_dist.toFixed(2)}m)` },
      { id: "new_lm", label: "谁都不像：扩维新建第 3 颗路标" },
    ];

    html += `
      <div class="choice-row stacked">
        ${options
          .map((opt) => {
            let cls = "choice";
            if (revealed) {
              if (opt.id === ch3.correct_id) cls += " is-correct";
              else if (opt.id === state.pickedId) cls += " is-wrong";
            }
            return `<button class="${cls}" type="button" data-action="ch3-pick" data-id="${opt.id}">${opt.label}</button>`;
          })
          .join("")}
      </div>`;

    if (!revealed) {
      html += `<div class="hint-row"><button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button></div>`;
    } else {
      const msg =
        `虽然尺子量 <code>LM_A</code> 更近（<code>${cA.euclid_dist.toFixed(2)}m &lt; ${cB.euclid_dist.toFixed(2)}m</code>），但 <code>LM_A</code> 早已定得很死（小圆），偏出 <code>0.89m</code> 折合马氏平方高达 <strong>${cA.mahal_sq.toFixed(2)} &gt; 2.0</strong>！相反 <code>LM_B</code> 沿倾斜长轴不确定度大，新测点稳稳落在椭圆内，马氏平方仅 <strong>${cB.mahal_sq.toFixed(2)} &lt; 2.0</strong>，最小胜出！`;

      if (state.pickedId === ch3.correct_id) {
        html += state.helpUsed
          ? callout("neutral", `<strong>马氏距离用不确定椭圆当尺子。</strong>${msg}`)
          : callout("correct", `<strong>点选精准！</strong>${msg}`);
      } else if (state.pickedId === "lm_0") {
        html += callout("wrong", `<strong>掉进欧氏距离陷阱啦！LM_A 的小置信圆根本容不下这么大偏差。</strong><br>${msg}`);
      } else {
        html += callout("wrong", `<strong>不用新建！LM_B 的马氏距离平方 0.77 小于门槛 2.0，已经认出是老熟人 LM_B 了。</strong><br>${msg}`);
      }

      html += `
        <div class="inspect-card">
          <p class="inspect-title">候选匹配实算对比（取最小值索引）</p>
          <dl class="inspect-grid">
            <div><dt>候选 0 (LM_A) 欧氏 / 马氏 d_M²</dt><dd>${cA.euclid_dist.toFixed(3)} m / ${cA.mahal_sq.toFixed(3)} (&gt;2.0 淘汰)</dd></div>
            <div><dt>候选 1 (LM_B) 欧氏 / 马氏 d_M²</dt><dd>${cB.euclid_dist.toFixed(3)} m / ${cB.mahal_sq.toFixed(3)} (最小命中!)</dd></div>
            <div><dt>候选 2 (末尾新路标门槛)</dt><dd>门槛值 = ${ch3.m_dist_th.toFixed(3)}</dd></div>
            <div><dt>最终返回 min_id</dt><dd>1（更新已知路标 LM_B）</dd></div>
          </dl>
        </div>`;

      html += deepDiveHtml(
        "再深入一点：新息协方差 S = H · PEst · H^T + Cx[0:2, 0:2] 包含了哪三份不确定度？",
        "展开分块乘法可见，<code>H · PEst · H^T</code> 同时把 ① 机器人当前位姿协方差 <code>Σ_xx</code>、② 候选路标自身协方差 <code>Σ_mm</code>、以及 ③ 车与该路标之间的互协方差 <code>Σ_xm</code> 一并投影到极坐标观测空间，再加上传感器噪声 <code>Cx</code>——哪怕车很飘，只要车和路标一起同向飘，相对距离照样很准！"
      );
      html += checkHtml(index, state);
    }

    html += hintHtml(index, state);
    html += footerHtml(index);
    dom.coachContent.innerHTML = html;
  }

  /* ---------- Chapter 4 ---------- */

  function renderChapter4(index, state) {
    dom.canvasWrap.classList.remove("is-tall");
    dom.sceneCanvas.style.cursor = "default";
    const { ctx, width, height } = DRAW.prepareCanvas(dom.sceneCanvas);
    DRAW.drawChapter4(ctx, { x: 0, y: 0, w: width, h: height }, state);

    const ch4 = DATA.chapter4_spring;
    setScene({
      kicker: "联合协方差的核心魔力 · 跨路标隔空联动修正",
      title: "只看一眼近处老锚点 LM#0，10 米外未观测的 LM#1 自动跟着跳回真值！",
      caption: "左图紫色波浪线代表车与 LM#1 高达 +0.93 的误差正相关弹簧。",
      legend: [
        { swatch: "swatch-rfid", label: "真实路标位置" },
        { swatch: "swatch-lm-est", label: "本拍唯一观测射线 (仅看 LM#0)" },
        { swatch: "swatch-spring", label: "互协方差耦合弹簧 (ρ≈+0.93)" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock("切换对比“更新前漂移态”“完整 EKF-SLAM 更新”与“抹零非对角块反例”，看清紫色互协方差块如何隔空修图。");

    html += `
      <div class="preset-tabs three">
        <button class="preset-tab ${state.stage === "before" ? "is-active" : ""}" type="button" data-action="ch4-stage" data-stage="before">
          <span class="preset-tab-title">① 更新前</span>
          <span class="preset-tab-sub">车与 LM#1 同向偏右上</span>
        </button>
        <button class="preset-tab ${state.stage === "coupled" ? "is-active" : ""}" type="button" data-action="ch4-stage" data-stage="coupled">
          <span class="preset-tab-title">② 完整联动更新</span>
          <span class="preset-tab-sub">LM#1 隔空回正!</span>
        </button>
        <button class="preset-tab is-warn ${state.stage === "decoupled" ? "is-active" : ""}" type="button" data-action="ch4-stage" data-stage="decoupled">
          <span class="preset-tab-title">③ 抹零非对角反例</span>
          <span class="preset-tab-sub">弹簧剪断 · 地图错位</span>
        </button>
      </div>

      <div class="inspect-card">
        <p class="inspect-title">本拍仅观测 LM#0 后，远端未见路标 LM#1 的状态对比</p>
        <dl class="inspect-grid">
          <div><dt>更新前 LM#1 坐标 / 误差</dt><dd>(${ch4.before.lm1_xy[0].toFixed(2)}, ${ch4.before.lm1_xy[1].toFixed(2)}) · ${ch4.before.lm1_err.toFixed(3)} m</dd></div>
          <div><dt>完整 SLAM 更新后 LM#1 误差</dt><dd>${ch4.after_coupled.lm1_err.toFixed(3)} m（未观测自动降 48%！）</dd></div>
          <div><dt>抹零互协方差后 LM#1 误差</dt><dd>${ch4.after_decoupled.lm1_err.toFixed(3)} m（完全失联不动）</dd></div>
          <div><dt>LM#1 椭圆长半轴收缩</dt><dd>${ch4.before.lm1_ell.a.toFixed(2)} m → ${ch4.after_coupled.lm1_ell.a.toFixed(2)} m</dd></div>
        </dl>
      </div>`;

    const answered = state.answer !== null;
    html += `
      <section class="panel-block">
        <p class="panel-label">物理因果判断</p>
        <p class="prompt">看右侧 <code>7×7</code> 热力图里的深紫色区块：为什么机器人位姿 <code>(x, y)</code> 与远端路标 <code>(m1x, m1y)</code> 之间会形成高达 <code>+0.93</code> 的强正相关？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.answer === "random_fill" ? "is-wrong" : ""}" type="button" data-action="ch4-answer" data-value="random_fill">只是随机数巧合，正相关和负相关没有任何几何含义</button>
          <button class="choice ${answered ? "is-correct" : ""}" type="button" data-action="ch4-answer" data-value="shared_drift">因为 LM#1 是在机器人已经往右上漂移时反投影建出来的：车当时往右上偏了多少，LM#1 就分毫不差跟着往右上偏了多少（同源共生误差）</button>
        </div>
      </section>`;

    if (!answered) {
      html += `<div class="hint-row"><button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button></div>`;
    } else {
      const msg =
        "一旦机器人回头看准了老锚点 <code>LM#0</code> 发现：“哎呀，我刚才其实往右上多算了 0.8 米！”，协方差矩阵里的 <code>+0.93</code> 弹簧立刻告诉滤波器：“那刚才在路上画的 <code>LM#1</code> 肯定也往右上多画了 0.8 米，快一起往左下撤回！”";
      if (state.answer === "shared_drift") {
        html += state.helpUsed
          ? callout("neutral", `<strong>同源漂移铸就互协方差弹簧。</strong>${msg}`)
          : callout("correct", `<strong>醍醐灌顶！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>+0.93 精确刻画了车与路标的同源漂移几何！</strong>${msg}`);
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

    const ch5 = DATA.chapter5_loop_closure;
    const kfs = ch5.keyframes;
    const kf = kfs[state.kfIndex] || kfs[5];

    setScene({
      kicker: `受控完整绕圈回环实验（视野半径 14.0m，63.0s 走满 360°）· 第 ${kf.step} 拍`,
      title: "盲区连续膨胀 (σ=6.78m) → 59.1s 重逢起点 LM#0 一拍断崖坍缩 (2.79m)！",
      caption: "下方曲线实时跟踪机器人位置不确定度 σ_pos(t)。",
      legend: [
        { swatch: "swatch-slam", label: "EKF-SLAM 轨迹" },
        { swatch: "swatch-ell", label: "机器人 2σ 位置置信圆" },
        { swatch: "swatch-lm-est", label: "当前视野关联射线与路标" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock("切换绕圈关键帧，重点对比 59.0s 回环前夕峰值与 59.1s 重新认出 LM#0 瞬间的协方差悬崖坍缩。");

    const kfButtons = [
      { idx: 0, title: "0.1s 起步", sub: "首见 LM#0" },
      { idx: 2, title: "21.8s 北弧", sub: "收齐 4 路标" },
      { idx: 3, title: "48.0s 西弧", sub: "进入盲区前" },
      { idx: 4, title: "59.0s 回环前夕", sub: "峰值 σ=6.78m!" },
      { idx: 5, title: "59.1s 回环闭合!", sub: "骤降至 2.79m" },
      { idx: 6, title: "60.0s 持续收紧", sub: "稳守 1.70m" },
    ];

    html += `
      <div class="preset-tabs three">
        ${kfButtons
          .map(
            (b) => `
          <button class="preset-tab ${b.idx === 4 ? "is-warn" : ""} ${state.kfIndex === b.idx ? "is-active" : ""}" type="button" data-action="ch5-kf" data-idx="${b.idx}">
            <span class="preset-tab-title">${b.title}</span>
            <span class="preset-tab-sub">${b.sub}</span>
          </button>`
          )
          .join("")}
      </div>

      <div class="action-row">
        <button class="button ghost small" type="button" data-action="ch5-step" data-delta="-1" ${state.kfIndex <= 0 ? "disabled" : ""}>← 上一关键帧</button>
        <button class="button primary small" type="button" data-action="ch5-step" data-delta="1" ${state.kfIndex >= kfs.length - 1 ? "disabled" : ""}>下一关键帧 →</button>
      </div>

      <div class="inspect-card">
        <p class="inspect-title">t = ${kf.t.toFixed(1)} s 绕圈状态账本</p>
        <dl class="inspect-grid">
          <div><dt>视野内关联路标</dt><dd>${kf.visible_rfids.length ? kf.visible_rfids.map((i) => `LM#${i}`).join(", ") : "无（纯里程计盲走）"}</dd></div>
          <div><dt>位置不确定度 σ_pos</dt><dd>${kf.pos_std.toFixed(3)} m</dd></div>
          <div><dt>2σ 置信椭圆半长轴</dt><dd>${kf.rob_ell.a.toFixed(3)} m</dd></div>
          <div><dt>距真实坐标瞬时误差</dt><dd>${kf.pos_err.toFixed(3)} m</dd></div>
        </dl>
      </div>`;

    const answered = state.answer !== null;
    html += `
      <section class="panel-block">
        <p class="panel-label">回环失效推演</p>
        <p class="prompt">如果在 <code>t = 59.1 s</code> 重逢 <code>LM#0</code> 那一刻，数据关联不幸失手，把 <code>LM#0</code> 误判成了“从未见过的第 5 颗新路标 <code>LM#4</code>”，底部不确定度曲线会怎样走？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.answer === "still_drop" ? "is-wrong" : ""}" type="button" data-action="ch5-answer" data-value="still_drop">一样会断崖下降到 2.79m，因为只要看到任何东西都能消除漂移</button>
          <button class="choice ${answered ? "is-correct" : ""}" type="button" data-action="ch5-answer" data-value="missed_loop">彻底错失回环闭合！σ_pos 根本不会坍缩，反而继续往 7m+ 爬升，同时在起点同一个地方多造出一颗偏离数米的假重影路标</button>
        </div>
      </section>`;

    if (!answered) {
      html += `<div class="hint-row"><button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button></div>`;
    } else {
      const msg =
        "建新路标只是“拿自己当前漂移的尺子量新点”，对消除自身累积误差毫无帮助；唯有<strong>认出阔别已久的老锚点</strong>，才能形成首尾咬合的闭环（Loop Closure）！";
      if (state.answer === "missed_loop") {
        html += state.helpUsed
          ? callout("neutral", `<strong>认出老熟人才能闭合误差环。</strong>${msg}`)
          : callout("correct", `<strong>完全正确！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>新建路标无法消除历史累积漂移！</strong>${msg}`);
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
        <p class="eyebrow">规则卡 · M4 SLAM 首课收束</p>
        <h2 id="summary-title">EKF-SLAM 的四句话</h2>
        <ol class="summary-list">
          <li><strong>同舟破死锁：</strong>把车的位置和朝向、未知路标的位置合装进同一个不断扩大的估计，靠重复观测静止路标锁死漂移。</li>
          <li><strong>椭圆当尺认亲：</strong>用马氏距离结合不确定椭圆的大小与倾角认出老路标，超出关联门槛则扩维建新标。</li>
          <li><strong>弹簧网牵全图：</strong>非对角互协方差块记住车与路标的同源漂移，回环闭合认出老锚点即可一拍坍缩拉正全图。</li>
          <li><strong>敬畏关联与复杂度：</strong>阈值过严生重影、过宽错认致崩溃，且稠密矩阵受限于平方级复杂度——大规模 SLAM 将由粒子分解与稀疏图优化接力。</li>
        </ol>
        <p class="next-lesson">
          <strong>平台已上线 11 门交互课全地图：</strong><br>
          • 路径规划：<a class="inline-link" href="../dijkstra/index.html" data-external="true">1. Dijkstra</a> → <a class="inline-link" href="../a-star/index.html" data-external="true">2. A*</a> · <a class="inline-link" href="../rrt/index.html" data-external="true">5. RRT</a> → <a class="inline-link" href="../rrt-star/index.html" data-external="true">6. RRT*</a><br>
          • 路径跟踪：<a class="inline-link" href="../pure-pursuit/index.html" data-external="true">3. Pure Pursuit</a> → <a class="inline-link" href="../stanley/index.html" data-external="true">4. Stanley</a><br>
          • 定位与建图：<a class="inline-link" href="../ekf/index.html" data-external="true">7. EKF 定位</a> → <a class="inline-link" href="../particle-filter/index.html" data-external="true">8. 粒子滤波</a> → <a class="inline-link" href="../lidar-to-grid-map/index.html" data-external="true">9. 激光雷达栅格建图</a><br>
          • 同时定位与建图：<strong>10. EKF-SLAM（本课）</strong> → <a class="inline-link" href="../fastslam1/index.html" data-external="true">11. FastSLAM 1.0</a>（后续可扩展 Graph-Based SLAM）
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

    const list = DATA.chapter6_experiments.by_mdist;
    const revealed = state.prediction !== null;
    const curRun = revealed
      ? list.find((r) => r.key === state.focusKey) || list[2]
      : list[1];

    setScene({
      kicker: "单变量受控实验 · 固定同一传感器噪声流只改关联门槛",
      title: "过严克隆 17 颗重影 vs 默认 2.0 精准建图 vs 过宽张冠李戴全图崩溃",
      caption: "下方同步对比定位误差曲线（切换 0.45 / 2.0 自动放大纵轴刻度）。",
      legend: [
        { swatch: "swatch-true", label: "真实圆弧" },
        { swatch: "swatch-slam", label: "当前阈值下的估计轨迹" },
        { swatch: "swatch-rfid", label: "真实路标 (4 颗)" },
        { swatch: "swatch-lm-est", label: "最终建出的路标 ×" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock("先预测把关联门槛粗暴放宽到 25.0 的后果，再切换三档门槛值对比路标数、矩阵规模与崩溃机制。");

    if (!revealed) {
      html += `
        <section class="panel-block">
          <p class="panel-label">先预测再揭示</p>
          <p class="prompt">如果为了“绝不多建重影路标”，把数据关联门槛从默认 <code>2.0</code> 大幅放宽到 <code>25.0</code>，50 秒运行会发生什么？</p>
          <div class="choice-row stacked">
            <button class="choice" type="button" data-action="ch6-predict" data-value="cleaner">路标数量更干净，定位精度比默认参数还要稳</button>
            <button class="choice" type="button" data-action="ch6-predict" data-value="false_merge">发生致命的“错误数据关联（指鹿为马）”：把相隔十多米的不同路标强行当成同一颗更新，整张地图与轨迹撕裂崩溃</button>
          </div>
        </section>
        <div class="hint-row">
          <button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button>
        </div>`;
    } else {
      const msg =
        "看左侧惊心动魄的红线：把关联门槛放宽到 <code>25.0</code> 后，不同方位的异地标被强行合并成同一颗，高达十多米的错误残差顺着互协方差弹簧网传遍全图，<strong>RMSE 暴涨 40 倍至 7.998 m（最大误差 11.88 m）</strong>！反之过严的 <code>0.45</code> 则把 4 颗真路标分裂成 <strong>17 颗重影</strong>（协方差矩阵膨胀 <strong>11.3 倍</strong>至 <code>1,369</code> 项）！";
      if (state.prediction === "false_merge") {
        html += state.helpUsed
          ? callout("neutral", `<strong>错误数据关联是单高斯 SLAM 的头号杀手。</strong>${msg}`)
          : callout("correct", `<strong>判断一针见血！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>恰恰相反，一次张冠李戴就直接把滤波器拽崩溃了！</strong>${msg}`);
      }

      html += `
        <div class="preset-tabs three">
          ${list
            .map(
              (r) => `
            <button class="preset-tab ${!r.is_default ? "is-warn" : ""} ${state.focusKey === r.key ? "is-active" : ""}" type="button" data-action="ch6-focus" data-focus="${r.key}">
              <span class="preset-tab-title">阈值 ${r.m_dist_th}</span>
              <span class="preset-tab-sub">${r.n_lm} 路标 · RMSE ${r.rmse.toFixed(2)}m</span>
            </button>`
            )
            .join("")}
        </div>

        <div class="inspect-card">
          <p class="inspect-title">${curRun.label}</p>
          <dl class="inspect-grid">
            <div><dt>建出路标数 / 真实路标数</dt><dd>${curRun.n_lm} 颗 / 4 颗</dd></div>
            <div><dt>状态维数 / 协方差元素数</dt><dd>${curRun.state_dim} 维 / ${curRun.cov_entries.toLocaleString()} 项</dd></div>
            <div><dt>全程轨迹 RMSE</dt><dd>${curRun.rmse.toFixed(3)} m</dd></div>
            <div><dt>全场最大瞬时误差</dt><dd>${curRun.max_err.toFixed(3)} m</dd></div>
          </dl>
        </div>`;

      html += whyBlock(
        "<p><strong>通往现代 SLAM 的桥梁：</strong>为了解决“一次错认终身无法反悔”，<strong>FastSLAM</strong> 用多粒子并行保留多种关联假设；为了打破稠密协方差的平方级算力墙，<strong>Graph-SLAM（图优化）</strong> 改用天然稀疏的信息矩阵/因子图并支持回环重线性化，支撑起今天城市级自动驾驶建图。</p>"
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

    renderRuleRail(activeRuleStep(idx));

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
      st.pickedId = hit;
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
      if (idx === 0) state.answer = "static_landmarks";
      else if (idx === 1) state.answer = "robot_plus_sensor";
      else if (idx === 2) state.pickedId = DATA.chapter3_association.correct_id;
      else if (idx === 3) state.answer = "shared_drift";
      else if (idx === 4) state.answer = "missed_loop";
      else if (idx === 5) {
        state.prediction = "false_merge";
        state.focusKey = "th_2500";
      }
      renderLesson();
      return;
    }

    if (action === "ch1-toggle") {
      const k = target.dataset.key;
      state[k] = !state[k];
      renderLesson();
      return;
    }
    if (action === "ch1-answer") {
      state.helpUsed = false;
      state.answer = target.dataset.value;
      renderLesson();
      return;
    }

    if (action === "ch2-snap") {
      state.snapKey = target.dataset.snap;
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
      state.pickedId = target.dataset.id;
      renderLesson();
      return;
    }

    if (action === "ch3-layer") {
      const layer = target.dataset.layer;
      if (layer === "showCloud" || layer === "showEuclid") {
        state[layer] = !state[layer];
      }
      renderLesson();
      return;
    }

    if (action === "ch4-stage") {
      state.stage = target.dataset.stage;
      renderLesson();
      return;
    }
    if (action === "ch4-answer") {
      state.helpUsed = false;
      state.answer = target.dataset.value;
      renderLesson();
      return;
    }

    if (action === "ch5-kf") {
      state.kfIndex = Number(target.dataset.idx);
      renderLesson();
      return;
    }
    if (action === "ch5-step") {
      const maxIdx = DATA.chapter5_loop_closure.keyframes.length - 1;
      state.kfIndex = Math.max(0, Math.min(maxIdx, state.kfIndex + Number(target.dataset.delta)));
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
      state.focusKey = "th_2500";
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
