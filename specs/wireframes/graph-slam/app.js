/* Interactive state & six-chapter guided flow for the Graph-Based SLAM wireframe.
 * Zero persistence: no localStorage/sessionStorage writes; reload returns to Overview.
 */
(() => {
  "use strict";

  const DATA = window.GRAPH_SLAM_WIREFRAME;
  const DRAW = window.GraphSlamDraw;

  const RULE_STEPS = [
    "全史节点留存：关键帧位姿 x_{0:T} 入图",
    "前端边构建：calc_edge 共视反投残差与 Ω",
    "稀疏矩阵拼装：fill_H_and_b 四宫格 + 原点落锁",
    "迭代全局平差：Gauss-Newton 求解 dx = -H⁻¹b",
  ];

  const CHAPTERS = [
    {
      id: "pose_graph_worldview",
      shortTitle: "从边走边忘到全局平差",
      title: "从“边走边忘”到“全局平差”：位姿图（Pose Graph）世界观",
      question: "把 100 秒走过的 51 个历史脚印全留成图节点，用共视路标织成弹性弹簧网再松手平差，连几十秒前走歪的早期旧位姿也能被修好吗？",
      hint: "切换上方“① 优化前初值 hxDR”与“② Graph-SLAM 全局平差解”，重点盯住下方折线图中第 20~40 秒那段早已走过的历史误差变化！",
      check: {
        prompt: "对比 EKF-SLAM / FastSLAM（在线滤波 SLAM）与 Graph-Based SLAM（全轨迹图优化 SLAM），两者对待“过去时刻机器人位姿 x_{0 : t-1}”的方式有什么根本不同？",
        options: [
          "滤波 SLAM 保存了更多历史位姿，图优化只保留最后一个位姿",
          "在线滤波每步边缘化消去旧位姿（只维护当前时刻 x_t）；图优化完整保留所有关键帧历史位姿作为待优化图节点，支持利用后续回环反复重线性化修正整条历史轨迹",
          "两者数学方程一模一样，只是画图颜色不同",
        ],
        answer: 1,
        explanation:
          "保留全部历史节点（Full SLAM）让“未来的重逢观测回头修正过去的弯路”成为现实，彻底打破了在线滤波线性化误差不可逆的宿命！",
      },
    },
    {
      id: "virtual_measurement_edge",
      shortTitle: "虚拟测量边 calc_edge",
      title: "虚拟测量边（calc_edge）：状态不存路标，两个历史时刻怎么连边？",
      question: "翻遍 graph_based_slam.py 的状态向量 x_opt，里面压根没存那 5 颗路标的坐标！程序是怎么在 t₁=4s 和 t₂=66s 之间算出 5.13m 撕裂残差的？",
      hint: "来回切换“① 优化前撕裂态”与“② 优化后合拢态”：同一颗静止路标 LM#0，从两个时刻分别伸出视线反推它的坐标，理应落在哪里？",
      check: {
        prompt: "查看源码 calc_edge 与 calc_jacobian：edge.e[2, 0] 恒设为 0，但雅可比矩阵 A 和 B 的第 3 列分别为 [d₁·sin, -d₁·cos, 0]ᵀ 与 [-d₂·sin, d₂·cos, 0]ᵀ（非零！）。各节点的偏航角 yaw 会被优化吗？",
        options: [
          "绝对不会，所有节点的 yaw 永远等于里程计初值",
          "会被精准优化！因为车头偏转 Δyaw 会通过长度为 d 的视线力臂大幅摆动反投点 m̂ 的 (x, y) 位置，非零的第 3 列雅可比会把二维位置残差转化为修正车头朝向的力矩",
          "会导致矩阵维度报错",
        ],
        answer: 1,
        explanation:
          "哪怕残差只有二维位置差 (Δx, Δy)，距离 d 越远，车头偏 1° 造成的反投横向位移 d·Δθ 就越显著——AᵀΩe 与 BᵀΩe 正是借此力臂精准掰正全图航向！",
      },
    },
    {
      id: "sparse_hessian_assembly",
      shortTitle: "H 矩阵四宫格稀疏拼装",
      title: "信息矩阵 H 的积木拼装（fill_H_and_b）：一条边只填四个 3×3 格子！",
      question: "如果机器人跑了 10,000 个关键帧，为什么现代位姿图优化不会像第 10 课 EKF-SLAM 那样被 O(N²) 稠密大矩阵压垮？",
      hint: "依次点击“单条边 (V1,V2)”“5 条相邻链”与“+ 跨圈回环边 (V0,V5)”，数一数右侧 6×6 分块矩阵里有多少格子始终保持纯白 0！",
      check: {
        prompt: "在真实大尺度城市激光/视觉 SLAM 中，传感器只能看到身边局部环境，此时位姿图拼出的全局信息矩阵 H 长什么样？",
        options: [
          "依然是 100% 填满的稠密矩阵",
          "绝大多数元素严格为 0 的高度稀疏矩阵：非零块仅集中在主对角线两侧（局部连续帧）以及少数重访老地方的回环交叉处，配合稀疏 Cholesky 分解可在毫秒级求解上万节点",
          "只有左上角一个元素非零，其余全为 0",
        ],
        answer: 1,
        explanation:
          "稀疏性（Sparsity）是现代图优化 SLAM 真正的效率秘诀：没有直接共视边的两个时刻在 H 中的交叉块严格为 0，永远不会像滤波边缘化那样把所有历史状态稠密耦合！",
      },
    },
    {
      id: "loop_closure_hit_test",
      shortTitle: "画布点选：预测最强回环边",
      title: "画布点选预测：站在漂移终点 V31，连哪颗历史节点才能拽回整圈漂移？",
      question: "第 62 秒机器人绕回起点区（V31，已漂移 4.14m）重逢 LM#0——直接点击画布上的历史节点 V1 / V10 / V18 / V30，预测谁能产生上千量级的纠偏张力！",
      hint: "先看橙色 14.5m 测程圈谁能同时看到 LM#0；再想一想：刚走过的前一拍邻居 V30 自己漂没漂？出发早期的 V1 呢？",
      check: {
        prompt: "为什么在位姿图 SLAM 中，既需要连接相邻时刻 t 与 t+1 的“局部连续边”，又迫切需要连接 t=2s 与 t=62s 的“远距回环边”？",
        options: [
          "局部连续边像脊椎骨一样保证相邻位姿平滑过渡不散架，但无法阻止长程累积漂移；远距回环边首尾咬合锁死全局累积误差，并通过局部边把修正量均匀分摊到整条轨迹",
          "只要有最后一条回环边就够了，中间 30 个节点没连任何边也能自动排成圆弧",
          "回环边的作用是把轨迹误差放大",
        ],
        answer: 0,
        explanation:
          "局部边管“相对平滑”，回环边管“全局归零”——两者联立在同一个 H·Δx = -b 中，回环的强拉力就会顺着局部边链条优雅分摊到整圈每一个历史节点！",
      },
    },
    {
      id: "gauge_freedom_and_gauss_newton",
      shortTitle: "原点锚定与高斯—牛顿迭代",
      title: "为什么 det(H) = 0？原点锚定（+I₃）与 Gauss-Newton 逐轮收敛",
      question: "源码第 178 行写着 H[0:3, 0:3] += np.identity(3)（# to fix origin）：拼了 6,375 条边之后为什么 H 依然奇异不可逆？为什么要迭代 6 轮？",
      hint: "勾选“叠加未锚定刚体漂移副本”直观体会规范自由度，再逐轮点击 itr = 0 → 1 → 2 → 6 对比单步线性近似与重线性化收敛！",
      check: {
        prompt: "为什么二维/三维平面带朝向角 θ 的位姿图优化（SE(2) / SE(3)）不能只解一次 dx = -H⁻¹b 就结束，而需要放在循环里迭代多轮？",
        options: [
          "因为计算机一次算不完矩阵乘法",
          "因为残差公式中含有 cos(θ+φ) 和 sin(θ+φ) 非线性三角函数，雅可比矩阵 A, B 只是当前猜测点处的一阶切线近似；每更新一次位姿 x_opt += dx，切线方向都会改变，需在新位置重新线性化直至 dx → 0",
          "迭代次数越多，随机噪声越大",
        ],
        answer: 1,
        explanation:
          "本课实算数据完美印证：仅跑 1 轮线性求解（itr=1）时 χ² 还剩 5,557.6（RMSE 0.164m）；经第 2~6 轮在新航向上重算雅可比后，χ² 探底至 599.4（RMSE 0.106m）！",
      },
    },
    {
      id: "batch_windows_and_slam_finale",
      shortTitle: "分段回环跃变与 SLAM 总收束",
      title: "分段回环溯源平差（20s ~ 100s）与四大 SLAM 流派全景收官",
      question: "每隔 20 秒触发一次全局图平差：从半圆未闭合的 t=40s 跨入首圈刚闭合的 t=60s 那一刹那，全历史误差会发生什么奇迹？",
      hint: "先做出回环跃变预测，再依次点击 t=20s → 40s → 60s → 80s → 100s 五个时间窗口见证 3.1 厘米全史归零时刻！",
      check: {
        prompt: "回顾平台 M4 里程碑四门 SLAM 课程（EKF-SLAM、FastSLAM 1.0、FastSLAM 2.0、Graph-Based SLAM），下列哪项准确概括了从“滤波”到“图优化”的演进逻辑？",
        options: [
          "EKF-SLAM 用单高斯稠密互协方差破开死锁但受困于 O(N²)；FastSLAM 1.0/2.0 用条件独立粒子分解与观测引导提议实现 O(M·N) 在线建图；Graph-Based SLAM 保留全历史位姿节点构建稀疏因子图，通过迭代最小二乘实现大规模全局一致回环平差",
          "四种算法完全相同，只是作者起了四个不同名字",
          "越晚提出的算法精度越差",
        ],
        answer: 0,
        explanation:
          "恭喜完成 M4 全部四门 SLAM 核心课！你已完整贯通从经典贝叶斯滤波到现代稀疏非线性图优化的演进全景！",
      },
    },
  ];

  function createInitialChapterStates() {
    return [
      {
        viewStage: "after",
        showLoopEdges: true,
        answer: null,
        helpUsed: false,
        hintOpen: false,
        checkChoice: null,
        checkRevealed: false,
      },
      {
        stage: "before",
        showCov: true,
        answer: null,
        helpUsed: false,
        hintOpen: false,
        checkChoice: null,
        checkRevealed: false,
      },
      {
        preset: "loop_all",
        activeKeys: ["e_01", "e_12", "e_23", "e_34", "e_45", "e_05"],
        anchorOrigin: true,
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
        iterIdx: 6,
        showGaugeGhost: false,
        answer: null,
        helpUsed: false,
        hintOpen: false,
        checkChoice: null,
        checkRevealed: false,
      },
      {
        winKey: "t_60",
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
        feedback = `<div class="check-feedback">${callout("wrong", "<strong>再想一想：</strong>对照左侧位姿节点、虚拟边残差与 H 分块结构，可重选或点“先看解释”。")}</div>`;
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
    if (index === 1 || index === 3) return 1;
    if (index === 2) return 2;
    return 3;
  }

  function renderRuleRail(stepIdx) {
    dom.ruleRail.innerHTML =
      `<span class="rule-rail-title">Graph-SLAM 流程</span>` +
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
    dom.canvasWrap.classList.add("is-tall");
    dom.sceneCanvas.style.cursor = "default";
    const { ctx, width, height } = DRAW.prepareCanvas(dom.sceneCanvas);
    DRAW.drawChapter1(ctx, { x: 0, y: 0, w: width, h: height }, state);

    const ch1 = DATA.chapter1_pose_graph;
    setScene({
      kicker: "Full SLAM 全局位姿图 · 51 个历史节点 × 6,375 条共视弹簧边",
      title: "保留全部历史脚印一次性平差：连 20~40s 的陈年旧漂移也被反向抹平！",
      caption: "上图为二维位姿图与跨圈回环边，下图为 t=0~100s 每个历史节点的定位误差。",
      legend: [
        { swatch: "swatch-true", label: "真实轨迹" },
        { swatch: "swatch-dr", label: "航迹推算初值 hxDR" },
        { swatch: "swatch-opt", label: "图优化全局解 x_opt" },
        { swatch: "swatch-loop", label: "跨圈回环约束边" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock("切换优化前初值与图优化全局解，观察总势能 χ² 与全时序 51 个历史节点误差的同步坍缩。");

    html += `
      <div class="preset-tabs">
        <button class="preset-tab is-warn ${state.viewStage === "before" ? "is-active" : ""}" type="button" data-action="ch1-stage" data-stage="before">
          <span class="preset-tab-title">① 优化前初值 (hxDR)</span>
          <span class="preset-tab-sub">χ² = 2.98×10⁶ · RMSE ${ch1.dr_rmse.toFixed(2)}m</span>
        </button>
        <button class="preset-tab ${state.viewStage === "after" ? "is-active" : ""}" type="button" data-action="ch1-stage" data-stage="after">
          <span class="preset-tab-title">② 图优化全局解 (x_opt)</span>
          <span class="preset-tab-sub">χ² = ${ch1.final_cost.toFixed(1)} · RMSE ${ch1.opt_rmse.toFixed(3)}m!</span>
        </button>
      </div>

      <div class="toggle-row">
        <button class="toggle-pill ${state.showLoopEdges ? "is-active" : ""}" type="button" data-action="ch1-loops">
          ${state.showLoopEdges ? "✓ 显示代表性跨圈回环橡皮筋" : "显示代表性跨圈回环橡皮筋"}
        </button>
      </div>

      <div class="inspect-card">
        <p class="inspect-title">100s 双圈位姿图平差前后实算账本（DT=2.0s）</p>
        <dl class="inspect-grid">
          <div><dt>位姿顶点 / 共视边总数</dt><dd>${ch1.n_nodes} 个 (153维) / ${ch1.n_edges.toLocaleString()} 条</dd></div>
          <div><dt>Gauss-Newton 收敛轮数</dt><dd>${ch1.iters_used} 轮 (||dx||² &lt; 10⁻⁵)</dd></div>
          <div><dt>全历史轨迹位置 RMSE</dt><dd>${ch1.dr_rmse.toFixed(3)}m → <strong>${ch1.opt_rmse.toFixed(3)}m</strong> (-${ch1.rmse_drop_pct}%)</dd></div>
          <div><dt>全图弹簧总势能 χ²</dt><dd>2,976,505 → <strong>${ch1.final_cost.toFixed(1)}</strong> (-99.98%)</dd></div>
        </dl>
      </div>`;

    const answered = state.answer !== null;
    html += `
      <section class="panel-block">
        <p class="panel-label">回溯修正洞察</p>
        <p class="prompt">看下方底部误差折线浅绿高亮区：为什么连第 <code>20s ~ 40s</code> 那些早就走过去的早期历史位姿，误差也从 <code>2.4 m</code> 降到了 <code>0.14 m</code>？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.answer === "time_machine" ? "is-wrong" : ""}" type="button" data-action="ch1-answer" data-value="time_machine">机器人真的倒车退回了第 20 秒的位置重新测量了一遍</button>
          <button class="choice ${answered ? "is-correct" : ""}" type="button" data-action="ch1-answer" data-value="joint_solve">因为图优化没有丢弃任何历史位姿变量！全部 51 个时刻的位姿放在同一个正规方程 H·Δx = -b 里联立求解，第 60~100s 的重逢回环边会顺着整张弹簧网把早期节点的累积偏差一并反向拉平！</button>
        </div>
      </section>`;

    if (!answered) {
      html += `<div class="hint-row"><button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button></div>`;
    } else {
      const msg =
        "这就是 Full SLAM（全轨迹平滑）相比 Online Filtering（在线滤波）最震撼的降维打击：在滤波器里过去已经盖棺定论，而在图优化里<strong>每一次未来的重逢都在重写并提纯整部历史</strong>！";
      if (state.answer === "joint_solve") {
        html += state.helpUsed
          ? callout("neutral", `<strong>保留全史联立平差即可反向修正早期轨迹。</strong>${msg}`)
          : callout("correct", `<strong>一眼看穿本质！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>无需物理倒车！靠的是把全部历史位姿留在状态向量里做代数联立求解！</strong>${msg}`);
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

    const ch2 = DATA.chapter2_virtual_edge;
    const snap = state.stage === "before" ? ch2.before : ch2.after;

    setScene({
      kicker: "源码 calc_edge 几何解剖 · 早期帧 V2 (t=4s) 与重逢帧 V33 (t=66s)",
      title: "不存路标照样连边：同一颗静止 LM#0 的两次反投影 m̂₁ 与 m̂₂ 必须重合！",
      caption: "红箭头为虚拟边残差向量 e = m̂₂ - m̂₁，圆圈为旋转后的 3σ 观测不确定度。",
      legend: [
        { swatch: "swatch-opt", label: "V2 早期视线与反投 m̂₁" },
        { swatch: "swatch-dr", label: "V33 漂移视线与反投 m̂₂" },
        { swatch: "swatch-tension", label: "虚拟残差向量 e" },
        { swatch: "swatch-rfid", label: "真实 LM#0 (10, -2)" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock("切换优化前撕裂态与优化后合拢态，看懂消去路标坐标后的帧间虚拟测量边。");

    html += `
      <div class="preset-tabs">
        <button class="preset-tab is-warn ${state.stage === "before" ? "is-active" : ""}" type="button" data-action="ch2-stage" data-stage="before">
          <span class="preset-tab-title">① 优化前撕裂态</span>
          <span class="preset-tab-sub">||e|| = ${ch2.before.e_norm.toFixed(3)}m · 势能 ${ch2.before.cost.toFixed(1)}</span>
        </button>
        <button class="preset-tab ${state.stage === "after" ? "is-active" : ""}" type="button" data-action="ch2-stage" data-stage="after">
          <span class="preset-tab-title">② 优化后合拢态</span>
          <span class="preset-tab-sub">||e|| = ${ch2.after.e_norm.toFixed(3)}m · 势能 ${ch2.after.cost.toFixed(3)}</span>
        </button>
      </div>

      <div class="toggle-row">
        <button class="toggle-pill ${state.showCov ? "is-active" : ""}" type="button" data-action="ch2-cov">
          ${state.showCov ? "✓ 显示单帧反投影 3σ 协方差圆" : "显示单帧反投影 3σ 协方差圆"}
        </button>
      </div>

      <div class="inspect-card">
        <p class="inspect-title">跨圈虚拟边 (V2 ↔ V33 共视 LM#0) 实算拆解</p>
        <dl class="inspect-grid">
          <div><dt>V2 反投路标坐标 m̂₁</dt><dd>(${snap.proj1_xy[0].toFixed(3)}, ${snap.proj1_xy[1].toFixed(3)})</dd></div>
          <div><dt>V33 反投路标坐标 m̂₂</dt><dd>(${snap.proj2_xy[0].toFixed(3)}, ${snap.proj2_xy[1].toFixed(3)})</dd></div>
          <div><dt>残差范数 ||e|| = ||m̂₂ - m̂₁||</dt><dd><strong>${snap.e_norm.toFixed(3)} m</strong></dd></div>
          <div><dt>边信息刚度 Ω_xx / 单边势能</dt><dd>${ch2.omega_xx.toFixed(1)} / <strong>${snap.cost.toFixed(3)}</strong></dd></div>
        </dl>
      </div>`;

    const answered = state.answer !== null;
    html += `
      <section class="panel-block">
        <p class="panel-label">合成刚度判断</p>
        <p class="prompt">源码计算边信息矩阵时写的是 <code>omega = inv(Rt1 @ sig @ Rt1.T + Rt2 @ sig @ Rt2.T)</code>。为什么要把两帧旋转后的观测协方差<strong>加起来</strong>再求逆？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.answer === "sub_cov" ? "is-wrong" : ""}" type="button" data-action="ch2-answer" data-value="sub_cov">因为残差是两帧相减，其实方差也应该相减，代码写错了</button>
          <button class="choice ${answered ? "is-correct" : ""}" type="button" data-action="ch2-answer" data-value="sum_cov">因为虚拟残差 e = m̂₂ - m̂₁ 同时叠加了 t₁ 和 t₂ 两次独立传感器测量的随机误差！两个独立高斯随机变量相减，合成方差等于各自方差之和 Var(A - B) = Var(A) + Var(B)，求逆即得这条橡皮筋的真实刚度！</button>
        </div>
      </section>`;

    if (!answered) {
      html += `<div class="hint-row"><button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button></div>`;
    } else {
      const msg =
        "无论两帧误差是相加还是相减，不确定度永远累加（<code>Σ_total = R₁ΣR₁ᵀ + R₂ΣR₂ᵀ</code>）！如果其中任意一帧距离极远导致角度切向方差变大，<code>Ω₁₂</code> 就会在切向自动变软，绝不盲目硬拉！";
      if (state.answer === "sum_cov") {
        html += state.helpUsed
          ? callout("neutral", `<strong>独立测量差的总方差等于两帧方差之和。</strong>${msg}`)
          : callout("correct", `<strong>概率基本功扎实！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>牢记概率铁律：独立噪声相减时，方差是相加而不是抵消！</strong>${msg}`);
      }

      html += deepDiveHtml(
        "再深入一点：消去路标建纯位姿图 vs 保留路标做舒尔补（Schur Complement）",
        "仓库 <code>graph_based_slam.py</code> 直接用两两共视配对消去了路标，使状态只剩位姿；在 g2o / Ceres / GTSAM 工业后端中，也可以把位姿和路标一起放进二分因子图（Bundle Adjustment），求解线性方程时利用路标对角块互不相连的箭头形稀疏结构做一次 <strong>Schur 补消元</strong>，同样化成纯位姿稀疏系统求解！"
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
    dom.sceneCanvas.style.cursor = "default";
    const { ctx, width, height } = DRAW.prepareCanvas(dom.sceneCanvas);
    DRAW.drawChapter3(ctx, { x: 0, y: 0, w: width, h: height }, state);

    const ch3 = DATA.chapter3_assembly;
    setScene({
      kicker: "fill_H_and_b 分块写入沙盘 · 6 个位姿节点 (18×18 矩阵)",
      title: "每条边 (i, j) 只点亮 H 里四个 3×3 方格：带状局部链 + 拐角紫色回环块！",
      caption: "点击右侧预设或单独开关任意一条边，实时观察右侧 6×6 分块矩阵变化。",
      legend: [
        { swatch: "swatch-teal-box", label: "局部相邻边写入块" },
        { swatch: "swatch-purple-box", label: "跨圈回环边 (V0,V5) 块" },
        { swatch: "swatch-true", label: "V0 原点锚定 (+I₃)" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock("亲手开关局部边与跨圈回环边，验证二元因子向全局信息矩阵 H 的四宫格稀疏累加规律。");

    html += `
      <div class="preset-tabs three">
        <button class="preset-tab ${state.preset === "one_edge" ? "is-active" : ""}" type="button" data-action="ch3-preset" data-preset="one_edge">
          <span class="preset-tab-title">① 单条边 (V1,V2)</span>
          <span class="preset-tab-sub">仅亮 4 格 · 32 格全 0</span>
        </button>
        <button class="preset-tab ${state.preset === "chain_only" ? "is-active" : ""}" type="button" data-action="ch3-preset" data-preset="chain_only">
          <span class="preset-tab-title">② 5 条相邻链</span>
          <span class="preset-tab-sub">三对角带状稀疏</span>
        </button>
        <button class="preset-tab is-purple ${state.preset === "loop_all" ? "is-active" : ""}" type="button" data-action="ch3-preset" data-preset="loop_all">
          <span class="preset-tab-title">③ + 回环 (V0,V5) ★</span>
          <span class="preset-tab-sub">右上/左下拐角锁死!</span>
        </button>
      </div>

      <div class="toggle-row">
        ${ch3.edges
          .map((ed) => {
            const on = state.activeKeys.includes(ed.key);
            const pCls = ed.kind === "loop" ? "is-purple" : "";
            return `<button class="toggle-pill ${pCls} ${on ? "is-active" : ""}" type="button" data-action="ch3-edge" data-key="${ed.key}">
              ${on ? "✓ " : ""}${ed.label}
            </button>`;
          })
          .join("")}
        <button class="toggle-pill ${state.anchorOrigin ? "is-active" : ""}" type="button" data-action="ch3-anchor">
          ${state.anchorOrigin ? "✓ 叠加 H[0:3,0:3] += I₃ 原点锚" : "叠加 H[0:3,0:3] += I₃ 原点锚"}
        </button>
      </div>`;

    const answered = state.answer !== null;
    html += `
      <section class="panel-block">
        <p class="panel-label">四宫格稀疏原理</p>
        <p class="prompt">只点选“① 单条边 (V1, V2)”时，为什么连接 <code>V1</code> 与 <code>V2</code> 的这条边<strong>绝不会</strong>改动 <code>H</code> 矩阵里 <code>V0, V3, V4, V5</code> 的任何行列？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.answer === "if_filter" ? "is-wrong" : ""}" type="button" data-action="ch3-answer" data-value="if_filter">代码为了省内存强行把别的格子清零截断了（有损近似）</button>
          <button class="choice ${answered ? "is-correct" : ""}" type="button" data-action="ch3-answer" data-value="zero_partial">零近似精确性质！因为残差 e₁₂(x₁, x₂) 只含 V1 和 V2 的坐标，对其他所有节点 x_k 的偏导数恒等于 0，故 J₁₂ᵀ Ω J₁₂ 展开后严格只在 (1,1)、(1,2)、(2,1)、(2,2) 四个 3×3 分块非零！</button>
        </div>
      </section>`;

    if (!answered) {
      html += `<div class="hint-row"><button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button></div>`;
    } else {
      const msg =
        "再看点亮 <code>跨圈回环边 (V0, V5)</code> 时的壮观画面：原本隔了整整一圈毫无交集的头尾节点，瞬间在矩阵右上角 <code>(0, 5)</code> 与左下角 <code>(5, 0)</code> 钉上了两颗紫色耦合铆钉！";
      if (state.answer === "zero_partial") {
        html += state.helpUsed
          ? callout("neutral", `<strong>二元约束雅可比只在两端点列非零。</strong>${msg}`)
          : callout("correct", `<strong>透彻！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>没有任何截断近似！偏导数为 0 决定了外积天然只有四个非零块！</strong>${msg}`);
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
    const cV1 = ch4.candidates[0];
    const cV30 = ch4.candidates[3];

    setScene({
      kicker: "回环边选型实战 · 第 62 秒绕回起点区重逢 LM#0",
      title: "直接点击画布候选节点 V1 / V10 / V18 / V30：谁能拉回 V31 的 4.14m 累积漂移？",
      caption: "橙色虚线大圆为 LM#0 局部可见测程 (14.5m)，红点 V31 为当前漂移位姿。",
      legend: [
        { swatch: "swatch-true", label: "真实第一圈圆弧" },
        { swatch: "swatch-dr", label: "0~62s 航迹推算漂移弧" },
        { swatch: "swatch-rfid", label: "重逢锚点 LM#0 (10, -2)" },
        { swatch: "swatch-lm-est", label: "候选历史节点" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock("直接点击画布上的历史节点（或下方按钮），识破“相邻共漂移弱边”陷阱，找出真正的跨圈大回环边。");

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
        `跨越 60 秒时域连接出发锚点 <code>V1 (t=2s)</code> 的回环边爆发了 <strong>eᵀΩe = ${cV1.tension_cost.toFixed(1)}</strong> 的巨量纠偏张力（残差 <code>${cV1.e_norm.toFixed(2)} m</code>）！而紧挨着的前一帧 <code>V30 (t=60s)</code> 虽然也共视 <code>LM#0</code>，但它和 <code>V31</code> 一起背着近 4 米同向漂移（“难兄难弟一起歪”），相对残差仅 <code>${cV30.e_norm.toFixed(2)} m</code>，张力仅 <code>${cV30.tension_cost.toFixed(1)}</code>（弱了 <strong>72 倍</strong>）；远端 <code>V10 / V18</code> 则未共视该路标无法建边！`;

      if (state.pickedId === ch4.best_id) {
        html += state.helpUsed
          ? callout("neutral", `<strong>跨时域连接早期低漂移节点才能锁死整圈误差。</strong>${msg}`)
          : callout("correct", `<strong>精准锁定大回环锚点！</strong>${msg}`);
      } else if (state.pickedId === "V30") {
        html += callout("wrong", `<strong>掉进“相邻共漂移”经典陷阱啦！V30 自己也漂了 3.70m，它和 V31 相对几乎没矛盾（张力仅 23.7），拉不回全局漂移！</strong><br>${msg}`);
      } else {
        html += callout("wrong", `<strong>${state.pickedId} 远在北侧/西北弧顶，超出 LM#0 局部测程未产生共视，无法直接建立虚拟测量边！</strong><br>${msg}`);
      }

      html += `
        <div class="inspect-card">
          <p class="inspect-title">V31 与四颗历史候选节点配对实算账本</p>
          <dl class="inspect-grid">
            ${ch4.candidates
              .map(
                (c) => `
              <div>
                <dt>${c.id} (自身漂移 ${c.drift_m.toFixed(2)}m)</dt>
                <dd>${c.co_visible ? `||e||=${c.e_norm.toFixed(2)}m → 张力 <strong>${c.tension_cost.toFixed(1)}</strong>` : "无共视 · 张力 0.0"}</dd>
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
    dom.canvasWrap.classList.add("is-tall");
    dom.sceneCanvas.style.cursor = "default";
    const { ctx, width, height } = DRAW.prepareCanvas(dom.sceneCanvas);
    DRAW.drawChapter5(ctx, { x: 0, y: 0, w: width, h: height }, state);

    const ch5 = DATA.chapter5_gauss_newton;
    const snap = ch5.iters[state.iterIdx] || ch5.iters[6];

    setScene({
      kicker: "正规方程求解 dx = -H⁻¹b · 规范自由度锚定与重线性化",
      title: "钉死 V0 消除刚体漂浮奇异性 · 6 轮 Gauss-Newton 将 χ² 从 298 万压至 599！",
      caption: "上图展示当前迭代轮次的 51 节点轨迹，下图为总势能对数收敛曲线。",
      legend: [
        { swatch: "swatch-true", label: "真实圆弧" },
        { swatch: "swatch-grey", label: "itr=0 初值虚线" },
        { swatch: "swatch-opt", label: "当前迭代轨迹" },
        { swatch: "swatch-loop", label: "刚体漂浮等价副本" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock("体验刚体平移旋转不变性（规范自由度），并逐轮推进 Gauss-Newton 观察非线性收敛。");

    const iterBtns = [
      { idx: 0, t: "itr = 0 (初值)", s: "χ²=2,976,505 · 3.28m" },
      { idx: 1, t: "itr = 1 (单步)", s: "χ²=5,558 · 0.164m" },
      { idx: 2, t: "itr = 2 (重线性化)", s: "χ²=599.45 · 0.106m" },
      { idx: 6, t: "itr = 6 (收敛停机)", s: "||dx||²=5.4e-7 < 1e-5" },
    ];

    html += `
      <div class="preset-tabs">
        ${iterBtns
          .map(
            (b) => `
          <button class="preset-tab ${state.iterIdx === b.idx ? "is-active" : ""}" type="button" data-action="ch5-iter" data-idx="${b.idx}">
            <span class="preset-tab-title">${b.t}</span>
            <span class="preset-tab-sub">${b.s}</span>
          </button>`
          )
          .join("")}
      </div>

      <div class="toggle-row">
        <button class="toggle-pill is-purple ${state.showGaugeGhost ? "is-active" : ""}" type="button" data-action="ch5-gauge">
          ${state.showGaugeGhost ? "✓ 叠加未锚定刚体平移旋转副本 (χ² 完全相等!)" : "叠加未锚定刚体平移旋转副本 (看为什么 det(H)=0)"}
        </button>
      </div>

      <div class="inspect-card">
        <p class="inspect-title">当前迭代（itr = ${snap.iter}）数值状态</p>
        <dl class="inspect-grid">
          <div><dt>当前总弹簧势能 χ²</dt><dd>${snap.cost >= 10000 ? Math.round(snap.cost).toLocaleString() : snap.cost.toFixed(3)}</dd></div>
          <div><dt>单步线性解 vs 完整迭代</dt><dd>${ch5.one_itr_rmse.toFixed(3)} m → <strong>${ch5.full_itr_rmse.toFixed(3)} m</strong></dd></div>
          <div><dt>原点锚定代码 (第178行)</dt><dd>H[0:3, 0:3] += I₃</dd></div>
          <div><dt>停机判据 ||dx||²</dt><dd>${snap.iter === 6 ? "5.4×10⁻⁷ (已收敛!)" : "&gt; 10⁻⁵ (继续迭代)"}</dd></div>
        </dl>
      </div>`;

    const answered = state.answer !== null;
    html += `
      <section class="panel-block">
        <p class="panel-label">奇异矩阵根源判断</p>
        <p class="prompt">为什么哪怕拼装了 6,375 条相对测量边，在执行 <code>H[0:3, 0:3] += np.identity(3)</code> 之前，<code>153×153</code> 矩阵 <code>H</code> 的行列式依然严格等于 <code>0</code>（无法求逆）？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.answer === "too_few" ? "is-wrong" : ""}" type="button" data-action="ch5-answer" data-value="too_few">因为 6,375 条边数量还不够多，再多加几百条相对边就能求逆了</button>
          <button class="choice ${answered ? "is-correct" : ""}" type="button" data-action="ch5-answer" data-value="gauge_freedom">规范自由度（Gauge Freedom）！所有边测的都是帧间相对几何关系——把整张 51 节点轨迹图作为刚体整体东移 4 米、旋转 14°（点开上方紫色副本），每根橡皮筋长度分毫不差，无穷多组等价解导致 H 必有 3 个零特征值！</button>
        </div>
      </section>`;

    if (!answered) {
      html += `<div class="hint-row"><button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button></div>`;
    } else {
      const msg =
        "在木工桌上拼好一个刚性木框，如果不往桌面钉上一颗钉子，整个木框就能在桌面上随便滑动打转！<code>H[0:3, 0:3] += I₃</code> 正是在起点 <code>V0(x₀, y₀, θ₀)</code> 上钉下的那颗三维定位销！";
      if (state.answer === "gauge_freedom") {
        html += state.helpUsed
          ? callout("neutral", `<strong>相对约束图存在 3 维刚体漂浮零空间。</strong>${msg}`)
          : callout("correct", `<strong>几何直觉满分！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>哪怕加一百万条相对边，整图刚体平移旋转照样不改变相对边长，必须锚定一个参考坐标系原点！</strong>${msg}`);
      }

      html += deepDiveHtml(
        "再深入一点：二阶泰勒展开导出 H · Δx = -b 与 Levenberg-Marquardt 阻尼",
        "将每条残差在当前轨迹处一阶展开 <code>e_ij(x + Δx) ≈ e_ij + J_ij Δx</code>，代入总能量 <code>Σ (e + JΔx)ᵀ Ω (e + JΔx)</code> 并对 <code>Δx</code> 求导令其为 0，即得正规方程 <code>(Σ JᵀΩJ) Δx = -Σ JᵀΩe</code>，即 <code>H Δx = -b</code>！若初值极差导致单步跨度过大，工程中常改用 <code>(H + λI) Δx = -b</code>（Levenberg-Marquardt 法）自适应控制信任域步长。"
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
        <p class="eyebrow">M4 里程碑圆满收官 · 图优化 SLAM 规则卡与四大流派总表</p>
        <h2 id="summary-title">图优化 SLAM 的四句话</h2>
        <ol class="summary-list">
          <li><strong>留住全史做平差：</strong>不边缘化丢弃过去位姿，将全轨迹化为顶点、共视约束化为弹性边，未来回环可反向修直全部早期弯路。</li>
          <li><strong>虚拟边消路标：</strong>利用同一静止路标两次反投影重合 <code>e_ij = m̂_j - m̂_i</code>，无需显式存路标即可建立带旋转刚度 <code>Ω_ij</code> 的二元边。</li>
          <li><strong>四宫格铸稀疏：</strong>每条边只填 <code>H</code> 的四个 <code>3×3</code> 分块；通过 <code>H[0:3,0:3] += I₃</code> 钉死起点即可消除 <code>SE(2)</code> 规范自由度。</li>
          <li><strong>重线性化收全局：</strong>多轮 Gauss-Newton 迭代消除三角函数非线性余差，配合鲁棒核防御假回环，即构成当今工业级 SLAM 标准后端。</li>
        </ol>

        <table class="slam-matrix-table" aria-label="M4 四大 SLAM 算法全景对照">
          <thead>
            <tr>
              <th>算法流派</th>
              <th>状态表达</th>
              <th>复杂度</th>
              <th>回环与历史修正</th>
            </tr>
          </thead>
          <tbody>
            <tr>
              <td>10. EKF-SLAM</td>
              <td>单高斯联合向量 + 稠密 P</td>
              <td>O(N²)</td>
              <td>协方差瞬间传遍全图，旧位姿已消去</td>
            </tr>
            <tr>
              <td>11. FastSLAM 1.0</td>
              <td>M 粒子轨迹 × N 独立 2×2 EKF</td>
              <td>O(M·N)</td>
              <td>盲撒提议，重采样受祖先退化制约</td>
            </tr>
            <tr>
              <td>12. FastSLAM 2.0</td>
              <td>粒子 + 3×3 P + Hv 观测牵引</td>
              <td>O(M·N)</td>
              <td>少粒子/准传感利器，仍属在线滤波</td>
            </tr>
            <tr class="is-current">
              <td>13. Graph-SLAM</td>
              <td>全历史位姿图 + 稀疏矩阵 H</td>
              <td>稀疏近 O(T)</td>
              <td>反复重线性化，全局反向抚平全史!</td>
            </tr>
          </tbody>
        </table>

        <p class="next-lesson">
          <strong>下一步推荐：</strong>前往 <a class="inline-link" href="../icp-matching/index.html" data-external="true">14. ICP 点云配准</a> 解锁无标签激光点云前端扫描匹配！<br>
          <strong>平台已上线 14 门交互课全地图：</strong><br>
          • 路径规划：<a class="inline-link" href="../dijkstra/index.html" data-external="true">1. Dijkstra</a> → <a class="inline-link" href="../a-star/index.html" data-external="true">2. A*</a> · <a class="inline-link" href="../rrt/index.html" data-external="true">5. RRT</a> → <a class="inline-link" href="../rrt-star/index.html" data-external="true">6. RRT*</a><br>
          • 路径跟踪：<a class="inline-link" href="../pure-pursuit/index.html" data-external="true">3. Pure Pursuit</a> → <a class="inline-link" href="../stanley/index.html" data-external="true">4. Stanley</a><br>
          • 定位与建图：<a class="inline-link" href="../ekf/index.html" data-external="true">7. EKF 定位</a> → <a class="inline-link" href="../particle-filter/index.html" data-external="true">8. 粒子滤波</a> → <a class="inline-link" href="../lidar-to-grid-map/index.html" data-external="true">9. 激光雷达栅格建图</a><br>
          • 同时定位与建图：<a class="inline-link" href="../ekf-slam/index.html" data-external="true">10. EKF-SLAM</a> → <a class="inline-link" href="../fastslam1/index.html" data-external="true">11. FastSLAM 1.0</a> → <a class="inline-link" href="../fastslam2/index.html" data-external="true">12. FastSLAM 2.0</a> → <strong>13. 图优化 SLAM（本课）</strong> → <a class="inline-link" href="../icp-matching/index.html" data-external="true">14. ICP 点云配准</a>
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

    const wins = DATA.chapter6_windows.windows;
    const revealed = state.prediction !== null;
    const curWin = wins.find((w) => w.key === state.winKey) || wins[2];

    setScene({
      kicker: "show_graph_d_time = 20s 分段触发平差 · 回环闭合跃变奇观",
      title: "第 40s 半圆未闭合 (1.05m) → 第 60s 首圈闭合全历史骤降至 0.031m (3.1 厘米)！",
      caption: "上图为截止该时刻的全轨迹平差快照，下图为五个时间窗口的 RMSE 柱状对照。",
      legend: [
        { swatch: "swatch-true", label: "真实圆弧" },
        { swatch: "swatch-dr", label: "航迹推算 hxDR" },
        { swatch: "swatch-opt", label: "分段图优化 x_opt" },
        { swatch: "swatch-loop", label: "跨圈闭合边" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock("先预测首圈回环闭合瞬间的全史误差变化，再切换 20s ~ 100s 五个窗口并完成 SLAM 全景收束。");

    if (!revealed) {
      html += `
        <section class="panel-block">
          <p class="panel-label">先预测再揭示</p>
          <p class="prompt">在 <code>t = 40 s</code> 时机器人只走了大半个圆（尚未回到起点区），图优化 RMSE 为 <code>1.046 m</code>；当走到 <code>t = 60 s</code> 刚好绕满 <code>360°</code> 回到起点附近触发回环时，全历史轨迹误差会怎样变化？</p>
          <div class="choice-row stacked">
            <button class="choice" type="button" data-action="ch6-predict" data-value="keep_growing">走的路越长累积噪声越多，t=60s 的全历史 RMSE 一定会比 1.046m 更大</button>
            <button class="choice" type="button" data-action="ch6-predict" data-value="loop_collapse">首尾跨圈回环边瞬间咬合锁死全局旋转漂移，把包括 0~40s 在内的全部 31 个历史节点一口气反向压平到厘米级！</button>
          </div>
        </section>
        <div class="hint-row">
          <button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button>
        </div>`;
    } else {
      const msg =
        "实测揭晓：在 <code>t = 40 s</code> 半圆悬臂态下全图还有些许整体偏转（<code>1.046 m</code>）；一旦跨入 <code>t = 60 s</code> 首尾合龙，跨圈回环边瞬间锁死全局自由度，<strong>全部 31 个历史节点的 RMSE 断崖坍缩 97% 至惊人的 0.031 m（仅 3.1 厘米）</strong>，并在后续 <code>80s / 100s</code> 持续稳守 <code>~0.10 m</code>！注意工程边界：若前端误把两处相似走廊错判为真回环（假回环 Outlier），平方代价会把好图拉歪，因此实际部署需加 Huber/Cauchy 鲁棒核。";
      if (state.prediction === "loop_collapse") {
        html += state.helpUsed
          ? callout("neutral", `<strong>首尾回环闭合能一次性消除整圈悬臂漂移。</strong>${msg}`)
          : callout("correct", `<strong>神准预判！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>见证图优化最神奇的一幕：走满整圆闭合回环后，误差不但没涨，反而从 1.05m 暴跌至 0.031m！</strong>${msg}`);
      }

      html += `
        <div class="preset-tabs five">
          ${wins
            .map(
              (w) => `
            <button class="preset-tab ${state.winKey === w.key ? "is-active" : ""}" type="button" data-action="ch6-win" data-key="${w.key}">
              <span class="preset-tab-title">t = ${w.time_s}s (${w.n_nodes}点)</span>
              <span class="preset-tab-sub">DR ${w.dr_rmse.toFixed(2)}m → ${w.opt_rmse.toFixed(3)}m</span>
            </button>`
            )
            .join("")}
        </div>

        <div class="inspect-card">
          <p class="inspect-title">t = ${curWin.time_s} s 批次图优化窗口实算成绩单</p>
          <dl class="inspect-grid">
            <div><dt>矩阵维度 H / 共视边数</dt><dd>${curWin.h_dim}×${curWin.h_dim} / ${curWin.n_edges.toLocaleString()} 条</dd></div>
            <div><dt>Gauss-Newton 迭代轮数</dt><dd>${curWin.iters} 轮收敛</dd></div>
            <div><dt>同期航迹推算 RMSE</dt><dd>${curWin.dr_rmse.toFixed(3)} m</dd></div>
            <div><dt>Graph-SLAM 全史 RMSE</dt><dd><strong>${curWin.opt_rmse.toFixed(3)} m</strong></dd></div>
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
        if (idx === 0) state.answer = "joint_solve";
        else if (idx === 1) state.answer = "sum_cov";
        else if (idx === 2) state.answer = "zero_partial";
        else if (idx === 3) state.pickedId = DATA.chapter4_hit_test.best_id;
        else if (idx === 4) state.answer = "gauge_freedom";
        else if (idx === 5) state.prediction = "loop_collapse";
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
      case "ch1-stage":
        state.viewStage = el.dataset.stage;
        renderLesson();
        break;
      case "ch1-loops":
        state.showLoopEdges = !state.showLoopEdges;
        renderLesson();
        break;
      case "ch1-answer":
        state.helpUsed = false;
        state.answer = el.dataset.value;
        renderLesson();
        break;

      // Chapter 2
      case "ch2-stage":
        state.stage = el.dataset.stage;
        renderLesson();
        break;
      case "ch2-cov":
        state.showCov = !state.showCov;
        renderLesson();
        break;
      case "ch2-answer":
        state.helpUsed = false;
        state.answer = el.dataset.value;
        renderLesson();
        break;

      // Chapter 3
      case "ch3-preset": {
        const p = el.dataset.preset;
        state.preset = p;
        if (p === "one_edge") {
          state.activeKeys = ["e_12"];
        } else if (p === "chain_only") {
          state.activeKeys = ["e_01", "e_12", "e_23", "e_34", "e_45"];
        } else {
          state.activeKeys = ["e_01", "e_12", "e_23", "e_34", "e_45", "e_05"];
        }
        renderLesson();
        break;
      }
      case "ch3-edge": {
        const key = el.dataset.key;
        if (state.activeKeys.includes(key)) {
          state.activeKeys = state.activeKeys.filter((k) => k !== key);
        } else {
          state.activeKeys = [...state.activeKeys, key];
        }
        state.preset = "custom";
        renderLesson();
        break;
      }
      case "ch3-anchor":
        state.anchorOrigin = !state.anchorOrigin;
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
      case "ch5-iter":
        state.iterIdx = Number(el.dataset.idx);
        renderLesson();
        break;
      case "ch5-gauge":
        state.showGaugeGhost = !state.showGaugeGhost;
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
      case "ch6-win":
        state.winKey = el.dataset.key;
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
