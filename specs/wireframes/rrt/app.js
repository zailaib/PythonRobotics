/* Interactive state & six-chapter guided flow for the RRT wireframe.
 * Zero persistence: no localStorage/sessionStorage writes; reload returns to Overview.
 */
(() => {
  "use strict";

  const DATA = window.RRT_WIREFRAME;
  const DRAW = window.RRTDraw;

  const RULE_STEPS = [
    "随机抽一个点（偶尔直接抽终点）",
    "找树上离它最近的节点",
    "朝它迈出有限一步并检查碰撞",
    "不碰障碍就接进树，靠近终点时尝试直连",
  ];

  const CHAPTERS = [
    {
      id: "sampling_motivation",
      shortTitle: "为什么用采样代替铺满",
      title: "为什么用采样代替铺满空间",
      question: "在连续空间里找路，为什么不直接把地图切成细格子跑 A*，而要靠随机撒点长一棵树？",
      hint: "切到“粗栅格”看通道是否被堵死，再切到“细栅格”看维度升高后的总格数变化。",
      check: {
        prompt: "下面关于基础 RRT 与栅格 A* 的对比，哪一项是正确的？",
        options: [
          "RRT 第一次连上终点时就保证得到全局最短路径",
          "RRT 直接在连续空间抽样建树并做边碰撞检查，首要目标是快速找到可行路径而非最短路径",
          "RRT 必须先把连续地图转换成 8 邻域栅格后才能寻找最近节点",
        ],
        answer: 1,
        explanation:
          "基础 RRT 不预先离散化整个空间，也不维护最优代价账本；它用随机采样加局部碰撞检测换取在连续或高维空间快速打通可行通路。",
      },
    },
    {
      id: "single_growth",
      shortTitle: "单步：最近、迈步、检查",
      title: "一次生长：采样、最近、迈步、检查",
      question: "给定一个已经抽出的采样点 x_rand，树下一步从哪个节点长、长多远、撞上障碍怎么办？",
      hint: "注意区分“谁离终点 G 最近（N2）”与“谁离紫色采样点 x_rand 最近（N3）”。",
      check: {
        prompt:
          "在默认步长 expand_dis = 3.0 m 下，若最近树节点 x_near 到采样点 x_rand 的距离为 8.86 m 且沿途无碰撞，新节点 x_new 落在哪里？",
        options: [
          "直接跳到采样点 x_rand 上（前进 8.86 m）",
          "从 x_near 朝 x_rand 方向前进 3.00 m 处（受有限步长截断）",
          "落在 x_near 与终点 G 连线的中点处",
        ],
        answer: 1,
        explanation:
          "当样本距离 d > expand_dis 时，steer 只沿样本方向迈出 expand_dis = 3.00 m，避免单步跨度过大直接穿障。",
      },
    },
    {
      id: "tree_and_randomness",
      shortTitle: "树的形状与可复现随机",
      title: "树的形状和随机性",
      question: "既然每次采样都是随机的，为什么树会自动朝开阔区域铺开？固定同一组抽样再跑一遍，又为什么会得到同一棵树？",
      hint: "来回切换三组抽样再切回原组，观察第 k 拍的坐标是否改变；再看大片空白区周围谁最容易成为最近节点。",
      check: {
        prompt:
          "固定同一张地图、同一组参数和同一个随机种子 seed = 1188，重新运行第二遍 RRT，结果会怎样？",
        options: [
          "每次长出的树和路径都会完全不同，因为算法叫随机树",
          "每一轮采样坐标、最近节点、碰撞弃枝和最终路径都与第一遍分毫不差",
          "只有最终路径相同，中间被拒绝的碰撞树枝会随机改变",
        ],
        answer: 1,
        explanation:
          "随机的只是伪随机数发生器抽出的采样坐标；固定种子后采样序列完全一致，而找最近节点、迈步和碰撞检查本身都是 100% 确定性计算。",
      },
    },
    {
      id: "goal_connection",
      shortTitle: "靠近终点：偏置与两步连接",
      title: "怎样靠近终点",
      question: "连续平面随机撒点恰好命中终点坐标的概率为 0；树靠什么真正连上终点？目标偏置越大越好吗？",
      hint: "先对比“时刻 A（N15 踏入连接圆但被 C7 挡住）”与“时刻 B（N29 直连成功）”，再看偏置调高到 80 后树头撞向哪里。",
      check: {
        prompt: "在仓库 rrt.py 中，当最新入树节点到终点的距离 ≤ expand_dis 时，算法下一步怎样处理？",
        options: [
          "不做碰撞检查，直接宣布到达终点并结束",
          "从该节点向终点生成直连线段并检查碰撞；无碰撞才真正连上返回，若撞障则继续后续采样",
          "把目标偏置自动归零重新建树",
        ],
        answer: 1,
        explanation:
          "“进入连接半径”只是第一步触发条件；源码随后调用 steer(last_node, end, expand_dis) 并执行 check_collision，防止穿过守门障碍连线。",
      },
    },
    {
      id: "why_not_short",
      shortTitle: "找到的路径为什么不短",
      title: "找到的路径为什么不短",
      question: "树连上终点后怎样取出路径？为什么基础 RRT 返回的这条路往往弯弯曲曲、绕了远路？",
      hint: "点完 8 段父指针回溯后打开“几何最短参考折线”和“种子 136 路径”，重点看北侧 N15 → N19 → N29 的绕弯。",
      check: {
        prompt: "为什么从终点沿着树节点的 parent 指针回溯，一定能唯一回到起点 S 且不会死循环？",
        options: [
          "因为每次采样都会按离起点的远近重新排序",
          "因为整棵树以起点 S 为唯一根，每个新节点入树时只指向一个已有父节点，构成无环树结构",
          "因为回溯阶段会自动运行一次 A* 最短路",
        ],
        answer: 1,
        explanation:
          "RRT 每次只把新节点挂在一个已有节点下且永不制造环路，因此任意树节点沿 parent 链向上必然唯一收敛到根节点 S。",
      },
    },
    {
      id: "params_tradeoff",
      shortTitle: "步长、迭代与目标偏置",
      title: "步长、迭代次数和目标偏置",
      question: "步长 expand_dis、迭代上限 max_iter 和目标偏置 goal_sample_rate 是越大越好吗？",
      hint: "分别切到三组单变量实验，对比碰撞弃枝次数，并特别留意 max_iter = 60 与 500 在同一固定种子下的关系。",
      check: {
        prompt:
          "在基础 RRT 中，固定地图、参数和种子 seed = 1188（已知第 42 次迭代连上终点），把 max_iter 从 60 改大到 500 重跑，结果会怎样？",
        options: [
          "继续把剩下 458 次迭代跑完，让路径越改越短",
          "同样在第 42 次迭代一连上终点就立即返回，树节点数和路径长度（23.17 m）完全不变",
          "因为 max_iter 变了，前 42 步的随机采样点也会改变",
        ],
        answer: 1,
        explanation:
          "基础 RRT 在首次连上终点时立即 return 路径，不会继续采样优化；“找到首解后继续搜索改进代价”是下一课 RRT* 的能力。",
      },
    },
  ];

  function createInitialChapterStates() {
    return [
      {
        spaceMode: "coarse",
        answer: null,
        helpUsed: false,
        hintOpen: false,
        checkChoice: null,
        checkRevealed: false,
      },
      {
        caseKey: "accepted",
        selectedNodeId: null,
        hoveredNodeId: null,
        microPhase: 4,
        helpUsed: false,
        hintOpen: false,
        checkChoice: null,
        checkRevealed: false,
      },
      {
        seedKey: "seed_1188",
        iterCount: 15,
        showRejected: true,
        answer: null,
        helpUsed: false,
        hintOpen: false,
        checkChoice: null,
        checkRevealed: false,
      },
      {
        subView: "two_step",
        moment: "blocked",
        biasKey: "bias_5",
        prediction: null,
        helpUsed: false,
        hintOpen: false,
        checkChoice: null,
        checkRevealed: false,
      },
      {
        hopCount: 8,
        showAltSeed: false,
        showShortestRef: false,
        answer: null,
        helpUsed: false,
        hintOpen: false,
        checkChoice: null,
        checkRevealed: false,
      },
      {
        expGroup: "expand_dis",
        focusKey: "step_3",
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

  /* ---------- Shared HTML Builders ---------- */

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
    const ch = CHAPTERS[index];
    return `
      <div class="panel-question">
        <p class="panel-kicker">本章问题</p>
        <h2>${ch.question}</h2>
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
    const ch = CHAPTERS[index];
    let out = `
      <div class="hint-row">
        <button class="text-button" type="button" data-action="toggle-hint">
          ${state.hintOpen ? "收起提示" : "给一点提示"}
        </button>
      </div>`;
    if (state.hintOpen) {
      out += `<div class="hint-block">${ch.hint}</div>`;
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
        feedback = `<div class="check-feedback">${callout("wrong", "<strong>再想一想：</strong>对照画布上的真实节点与采样过程，可以换一个选项重选，或点“先看解释”。")}</div>`;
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

  function activeRuleStepForChapter(index, state) {
    if (index === 0) return 0;
    if (index === 1) {
      if (state.caseKey === "accepted" && state.selectedNodeId === null) return 1;
      if (state.microPhase <= 1) return 1;
      if (state.microPhase <= 3) return 2;
      return 3;
    }
    if (index === 2) return 0;
    if (index === 3) return 3;
    if (index === 4) return 3;
    return 2;
  }

  function renderRuleRail(activeStep) {
    dom.ruleRail.innerHTML =
      `<span class="rule-rail-title">生长主循环</span>` +
      RULE_STEPS.map(
        (label, idx) => `
        <span class="rule-step ${idx === activeStep ? "is-active" : ""}">
          <span class="rule-step-number">${idx + 1}</span>
          <span>${label}</span>
        </span>`
      ).join("");
  }

  /* ---------- Overview & Navigation ---------- */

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

  /* ---------- Chapter 1: Sampling Motivation ---------- */

  function renderChapter1(index, state) {
    const { ctx, width, height } = DRAW.prepareCanvas(dom.sceneCanvas);
    DRAW.drawChapter1(ctx, { x: 0, y: 0, w: width, h: height }, state);

    const ch1 = DATA.chapter1_motivation;
    const baseRun = DATA.chapter3_seeds[0].run;

    setScene({
      kicker: "空间表达对照 · 15 m × 15 m 连续障碍世界",
      title:
        state.spaceMode === "coarse"
          ? "粗栅格 (2.5 m)：窄通道被整格封死"
          : state.spaceMode === "fine"
            ? "细栅格 (0.25 m)：打通通道但格数暴涨 100 倍"
            : "连续空间采样树 (RRT)：42 次抽样直接探路",
      caption: "同一张连续圆形障碍场景下，对比预先切分网格与按需随机采样探路。",
      legend: [
        { swatch: "swatch-obstacle", label: "圆形障碍物" },
        { swatch: "swatch-tree", label: "RRT 采样树" },
        { swatch: "swatch-path", label: "可行路径" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock("在同一连续障碍世界上切换粗栅格、细栅格与 RRT 采样树，观察网格分辨率两难以及采样规划的目标转变。");

    html += `
      <div class="preset-tabs three">
        <button class="preset-tab is-danger ${state.spaceMode === "coarse" ? "is-active" : ""}" type="button" data-action="ch1-mode" data-mode="coarse">
          <span class="preset-tab-title">粗栅格 2.5m</span>
          <span class="preset-tab-sub">${ch1.coarse_grid.total_cells} 格 · 通道封死</span>
        </button>
        <button class="preset-tab ${state.spaceMode === "fine" ? "is-active" : ""}" type="button" data-action="ch1-mode" data-mode="fine">
          <span class="preset-tab-title">细栅格 0.25m</span>
          <span class="preset-tab-sub">${ch1.fine_grid.total_cells} 格 · 高维爆炸</span>
        </button>
        <button class="preset-tab ${state.spaceMode === "rrt" ? "is-active" : ""}" type="button" data-action="ch1-mode" data-mode="rrt">
          <span class="preset-tab-title">连续采样 RRT</span>
          <span class="preset-tab-sub">${baseRun.iters_used} 次采样打通</span>
        </button>
      </div>`;

    if (state.spaceMode === "fine") {
      html += `
        <div class="inspect-card">
          <p class="inspect-title">每维切 60 格时，状态总数随自由度指数爆炸</p>
          <table class="dim-table">
            <thead><tr><th>规划问题</th><th>维度</th><th>栅格总数</th></tr></thead>
            <tbody>
              ${ch1.dimension_scaling
                .map((row) => `<tr><td>${row.label}</td><td>${row.dim}D</td><td>${row.cells}</td></tr>`)
                .join("")}
            </tbody>
          </table>
        </div>`;
    } else {
      html += `
        <div class="inspect-card">
          <p class="inspect-title">当前视图事实对比</p>
          <dl class="inspect-grid">
            <div><dt>粗栅格 (2.5 m)</dt><dd>${ch1.coarse_grid.occupied_count}/${ch1.coarse_grid.total_cells} 格占用 · 无解</dd></div>
            <div><dt>细栅格 (0.25 m)</dt><dd>${ch1.fine_grid.total_cells} 格（6D 达 466.6 亿）</dd></div>
            <div><dt>RRT 采样次数</dt><dd>${baseRun.iters_used} 次</dd></div>
            <div><dt>RRT 树节点数</dt><dd>${baseRun.node_count} 个（弃枝 ${baseRun.rejected_count} 条）</dd></div>
          </dl>
        </div>`;
    }

    const answered = state.answer !== null;
    html += `
      <section class="panel-block">
        <p class="panel-label">目标转变判断</p>
        <p class="prompt">从离散栅格 A* 切换到连续空间基础 RRT 时，我们对规划目标做出了什么关键取舍？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.answer === "still_opt" ? "is-wrong" : ""}" type="button" data-action="ch1-answer" data-value="still_opt">仍然保证第一次找到的就是全局最短路径，只是换了画图方式</button>
          <button class="choice ${answered ? "is-correct" : ""}" type="button" data-action="ch1-answer" data-value="feasible">放弃“保证最短”，换取不预先铺满网格也能在连续/高维空间快速找到可行路径</button>
        </div>
      </section>`;

    if (!answered) {
      html += `<div class="hint-row"><button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button></div>`;
    } else {
      const msg =
        "当空间连续或自由度很高时，预先把整个世界切成细网格代价太昂贵；基础 RRT 改用<strong>随机抽样 + 边碰撞检测</strong>按需探路，首要目标从“最优”转为“快速可行”。";
      if (state.answer === "feasible") {
        html += state.helpUsed
          ? callout("neutral", `<strong>从最优转向可行。</strong>${msg}`)
          : callout("correct", `<strong>对！</strong>${msg}`);
      } else {
        html += callout("wrong", "<strong>基础 RRT 不保证最短！</strong>对比画布上 RRT 折线与细栅格参考线可见，RRT 为了快速探通可行路，放弃了全局最短保证。");
      }
      html += whyBlock(
        "<p>栅格规划必须先把自由空间整体离散化：切粗了会堵死本来能过的窄缝，切细了又会遭遇高维状态爆炸。RRT 只在已有树与随机样本之间连线段并用碰撞检测器筛查，完全绕开了全局建网格这一步。</p>"
      );
      html += deepDiveHtml(
        "再深入一点：完备性 vs 概率完备性",
        "在有限离散图上，A* 若无解会在开放集耗尽时确切证明“无解”（完备性）。而在连续空间里，RRT 具有<strong>概率完备性</strong>：若存在具有一定通道宽度的可行解，随着迭代次数趋于无穷，找到解的概率趋近于 1；但在有限次 <code>max_iter</code> 内未找到，只代表“当前预算未探通”，不能断定空间绝对无路。"
      );
      html += checkHtml(index, state);
    }

    html += hintHtml(index, state);
    html += footerHtml(index);
    dom.coachContent.innerHTML = html;
  }

  /* ---------- Chapter 2: Single Step Growth ---------- */

  function renderChapter2(index, state) {
    const { ctx, width, height } = DRAW.prepareCanvas(dom.sceneCanvas);
    DRAW.drawChapter2(ctx, { x: 0, y: 0, w: width, h: height }, state);

    const caseData =
      state.caseKey === "rejected"
        ? DATA.chapter2_single_step.rejected
        : DATA.chapter2_single_step.accepted;
    const revealed = state.caseKey === "rejected" || state.selectedNodeId !== null;

    setScene({
      kicker:
        state.caseKey === "accepted"
          ? "单步确定性生长 · 第 7 拍"
          : "碰撞弃枝对照 · 紧接第 8 拍",
      title:
        state.caseKey === "accepted"
          ? "预测最近树节点 x_near，分四拍看清有限步长生长"
          : "当候选新枝擦碰障碍圆：标出碰撞点并整枝丢弃",
      caption: "可直接点击画布上的树节点圆圈，或点击右侧节点卡片。",
      legend: [
        { swatch: "swatch-sample", label: "当前采样点 x_rand" },
        { swatch: "swatch-tree", label: "树节点与安全新枝" },
        { swatch: "swatch-reject", label: "碰撞点与被拒候选枝" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock("针对已经抽出的样本点 x_rand，先点击预测树上的最近节点，再分四拍拆解有限步长迈步与离散点碰撞检查。");

    if (!revealed && state.caseKey === "accepted") {
      html += `
        <section class="panel-block">
          <p class="panel-label">先点选画布节点预测最近邻</p>
          <p class="prompt">本轮样本 <code>x_rand = (${caseData.sample[0].toFixed(2)}, ${caseData.sample[1].toFixed(2)})</code> 已标在上方。请直接点击<strong>画布上的树节点</strong>（或下方按钮），预测这一拍从谁开始生长：</p>
          <div class="node-chip-grid">
            ${caseData.tree_nodes
              .map(
                (nd) => `
              <button class="node-chip" type="button" data-action="ch2-pick-node" data-node="${nd.id}">
                <span class="node-chip-name">${nd.label}</span>
                <span class="node-chip-coord">(${nd.x.toFixed(2)}, ${nd.y.toFixed(2)})</span>
              </button>`
              )
              .join("")}
          </div>
        </section>
        <div class="hint-row">
          <button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button>
        </div>`;
    } else {
      if (state.caseKey === "accepted") {
        const picked = caseData.tree_nodes.find((n) => n.id === state.selectedNodeId);
        const trueNear = caseData.tree_nodes.find((n) => n.id === caseData.nearest_id);
        if (state.helpUsed) {
          html += callout(
            "neutral",
            `<strong>最近树节点是 ${trueNear.label}：</strong>它距样本 <code>x_rand</code> 为 <code>${trueNear.dist_to_sample.toFixed(2)} m</code>，小于离终点最近的 <code>N2</code>（距样本 <code>10.87 m</code>）。`
          );
        } else if (picked && picked.id === caseData.nearest_id) {
          html += callout(
            "correct",
            `<strong>选对了！</strong><code>${trueNear.label}</code> 到样本 <code>x_rand</code> 的欧氏距离为 <code>${trueNear.dist_to_sample.toFixed(2)} m</code>，是当前 6 个树节点中最小的（注意离终点最近的 <code>N2</code> 距样本有 <code>10.87 m</code>）。`
          );
        } else if (picked) {
          const extra =
            picked.id === caseData.closest_to_goal_id
              ? "（<code>N2</code> 虽然离右上角终点 G 最近，但 RRT 比较的是到<strong>当前样本 x_rand</strong> 的距离！）"
              : "";
          html += callout(
            "wrong",
            `<strong>不是 ${picked.label}：</strong><code>${picked.label}</code> 距样本 <code>${picked.dist_to_sample.toFixed(2)} m</code>，而 <code>${trueNear.label}</code> 距样本仅 <code>${trueNear.dist_to_sample.toFixed(2)} m</code> ${extra}。画布已标出两者对比，也可重点其他节点观察。`
          );
        }
      } else {
        html += callout(
          "neutral",
          `<strong>碰撞拒绝案例（紧接第 8 拍 iter=7）：</strong>从刚入树的 <code>N6</code> 朝新样本迈出 <code>3.00 m</code> 时，第 5 个离散检查点 <code>(3.65, 9.39)</code> 落入圆障 <code>C3</code> 内，整条候选新枝作废丢弃！`
        );
      }

      html += `
        <div class="preset-tabs">
          <button class="preset-tab ${state.caseKey === "accepted" ? "is-active" : ""}" type="button" data-action="ch2-case" data-case="accepted">
            <span class="preset-tab-title">案例 A：第 7 拍安全入树</span>
            <span class="preset-tab-sub">N3 → N6（迈满 3.00 m）</span>
          </button>
          <button class="preset-tab is-danger ${state.caseKey === "rejected" ? "is-active" : ""}" type="button" data-action="ch2-case" data-case="rejected">
            <span class="preset-tab-title">案例 B：第 8 拍碰撞被拒</span>
            <span class="preset-tab-sub">检查点 #5 撞入障碍 C3</span>
          </button>
        </div>

        <section class="panel-block">
          <p class="panel-label">单步四拍分解（点击切换观察）</p>
          <div class="micro-bar">
            ${["① 找最近点", "② 迈 3.0m", "③ 逐点查碰", "④ 入树/丢弃"]
              .map(
                (lbl, idx) => `
              <button class="micro-btn ${state.microPhase === idx + 1 ? "is-active" : state.microPhase > idx + 1 ? "is-done" : ""}" type="button" data-action="ch2-phase" data-phase="${idx + 1}">
                ${lbl}
              </button>`
              )
              .join("")}
          </div>
        </section>

        <div class="inspect-card">
          <p class="inspect-title">当前拍真实计算事实</p>
          <dl class="inspect-grid">
            <div><dt>最近节点 → 样本距离</dt><dd>N${caseData.nearest_id} → ${caseData.raw_dist.toFixed(2)} m</dd></div>
            <div><dt>实际迈步长度 / 方向</dt><dd>${caseData.step_len.toFixed(2)} m / ${caseData.theta_deg.toFixed(1)}°</dd></div>
            <div><dt>0.5m 离散检查点数</dt><dd>${caseData.check_points.length} 个点</dd></div>
            <div><dt>碰撞检查结论</dt><dd>${caseData.safe ? `安全 (净空 ${caseData.min_clearance.toFixed(2)}m)` : "碰撞！丢弃该新枝"}</dd></div>
          </dl>
        </div>`;

      html += whyBlock(
        "<p>一旦采样点 <code>x_rand</code> 抽出，后续三步完全确定：<strong>找最近树节点</strong>让树从已有枝干向未知处延伸；<strong>限制步长 expand_dis = 3.0 m</strong> 防止一次跨太远直接穿墙；<strong>0.5 m 离散碰撞检查</strong>把违规树枝挡在树外，保证树中每条边都合法可行。</p>"
      );
      html += deepDiveHtml(
        "再深入一点：仓库 steer 函数的尾段吸附细节",
        "仓库 <code>PathPlanning/RRT/rrt.py</code> 的 <code>steer</code> 先按 <code>floor(min(expand_dis, d) / 0.5)</code> 前进整数个 <code>0.5 m</code>，随后判断当前末端离目标点是否 <code>≤ 0.5 m</code>——若是则直接吸附到目标点。本例中原始距离 <code>8.86 m</code> 远大于 <code>3.5 m</code>，因此严格迈出 <code>6 × 0.5 = 3.00 m</code>。"
      );
      html += checkHtml(index, state);
    }

    html += hintHtml(index, state);
    html += footerHtml(index);
    dom.coachContent.innerHTML = html;
  }

  /* ---------- Chapter 3: Tree Shape & Randomness ---------- */

  function renderChapter3(index, state) {
    const { ctx, width, height } = DRAW.prepareCanvas(dom.sceneCanvas);
    DRAW.drawChapter3(ctx, { x: 0, y: 0, w: width, h: height }, state);

    const seedEntry =
      DATA.chapter3_seeds.find((s) => s.key === state.seedKey) || DATA.chapter3_seeds[0];
    const run = seedEntry.run;
    const total = run.iterations.length;
    const count = Math.max(1, Math.min(state.iterCount, total));
    const shown = run.iterations.slice(0, count);
    const acceptedSoFar = shown.filter((s) => s.safe).length;
    const rejectedSoFar = count - acceptedSoFar;

    setScene({
      kicker: `随机树演化 · 固定抽样序列 ${seedEntry.seed}`,
      title: "树向开阔区迅速铺开，碰撞枝被筛除",
      caption: "切换抽样可对比不同探索走向；切回同一组，结果分毫不差。",
      legend: [
        { swatch: "swatch-tree", label: "入树边与节点" },
        { swatch: "swatch-reject", label: "碰撞弃枝与碰撞点" },
        { swatch: "swatch-sample", label: "本拍采样点 x_rand" },
        { swatch: "swatch-path", label: "连通后的可行路径" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock("按采样批次推进，观察随机树如何向空白区域扩张；再切换几组固定抽样，看看换一组和切回原组分别发生什么。");
    html += `<p class="muted-note">按钮上的“种子”是这轮随机抽点的编号：编号相同，就会按同一顺序抽出同一串点；换编号，抽点顺序就变了。先换一个再切回来，看看树是否完全一样。</p>`;

    html += `
      <div class="preset-tabs three">
        ${DATA.chapter3_seeds
          .map(
            (s) => `
          <button class="preset-tab ${state.seedKey === s.key ? "is-active" : ""}" type="button" data-action="ch3-seed" data-seed="${s.key}">
            <span class="preset-tab-title">种子 ${s.seed}</span>
            <span class="preset-tab-sub">${s.run.iters_used} 拍 · ${s.run.path_length.toFixed(1)}m</span>
          </button>`
          )
          .join("")}
      </div>

      <div class="action-row">
        <button class="button ghost small" type="button" data-action="ch3-step" data-delta="-1" ${count <= 1 ? "disabled" : ""}>← 回退 1 拍</button>
        <button class="button primary small" type="button" data-action="ch3-step" data-delta="1" ${count >= total ? "disabled" : ""}>生长 +1 拍</button>
        <button class="button ghost small" type="button" data-action="ch3-step" data-delta="5" ${count >= total ? "disabled" : ""}>连续 +5 拍</button>
        <button class="button quiet small" type="button" data-action="ch3-finish" ${count >= total ? "disabled" : ""}>跳到首解 (${total} 拍)</button>
      </div>

      <div class="toggle-row">
        <button class="toggle-pill ${state.showRejected ? "is-active" : ""}" type="button" data-action="ch3-toggle-reject">
          ${state.showRejected ? "✓ 显示被拒绝碰撞树枝" : "显示被拒绝碰撞树枝"}
        </button>
      </div>

      <div class="inspect-card">
        <p class="inspect-title">当前进度（第 ${count} / ${total} 次采样）</p>
        <dl class="inspect-grid">
          <div><dt>当前树总节点数</dt><dd>${1 + acceptedSoFar} 个（含起点 S）</dd></div>
          <div><dt>累计碰撞弃枝数</dt><dd>${rejectedSoFar} 条</dd></div>
          <div><dt>本拍样本坐标</dt><dd>(${shown[count - 1].sample[0].toFixed(2)}, ${shown[count - 1].sample[1].toFixed(2)})</dd></div>
          <div><dt>终点连通状态</dt><dd>${count === total ? `已连通 (${run.path_length.toFixed(2)} m)` : "探索中…"}</dd></div>
        </dl>
      </div>`;

    const answered = state.answer !== null;
    html += `
      <section class="panel-block">
        <p class="panel-label">探索机制判断</p>
        <p class="prompt">为什么均匀随机采样时，树不会只缩在起点周围打转，而是自动朝大片开阔区域伸出长枝？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.answer === "repel" ? "is-wrong" : ""}" type="button" data-action="ch3-answer" data-value="repel">因为算法给起点加了排斥力公式</button>
          <button class="choice ${answered ? "is-correct" : ""}" type="button" data-action="ch3-answer" data-value="voronoi">开阔区域面积大、落入样本多，靠近空地边缘的外围节点最常被选为最近邻向外拉（Voronoi 偏置）</button>
        </div>
      </section>`;

    if (!answered) {
      html += `<div class="hint-row"><button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button></div>`;
    } else {
      const msg =
        "未探索的开阔地带面积越大，随机样本掉进去的概率就越高，而离这片空地最近的恰好是树的最外围节点——于是树梢不断被“拉”向未知空地，这就是 <strong>Rapidly-Exploring（快速探索）</strong> 名字的由来！";
      if (state.answer === "voronoi") {
        html += state.helpUsed
          ? callout("neutral", `<strong>Voronoi 偏置直觉。</strong>${msg}`)
          : callout("correct", `<strong>对！</strong>${msg}`);
      } else {
        html += callout("wrong", "<strong>代码里没有任何排斥力项：</strong>纯粹是因为大块空白区域更容易落入随机样本，自然选中外围树梢向外生长。");
      }
      html += whyBlock(
        "<p>把“采样抽取的随机性”和“给定样本后的确定性建树”拆开看：换一个种子会改变探索路线；但只要固定种子，每一次抽样、最近邻和碰撞筛选都 100% 确定可复现，绝不是无法解释的乱撞。</p>"
      );
      html += checkHtml(index, state);
    }

    html += hintHtml(index, state);
    html += footerHtml(index);
    dom.coachContent.innerHTML = html;
  }

  /* ---------- Chapter 4: Goal Bias & Two-Step Connection ---------- */

  function renderChapter4(index, state) {
    const { ctx, width, height } = DRAW.prepareCanvas(dom.sceneCanvas);
    DRAW.drawChapter4(ctx, { x: 0, y: 0, w: width, h: height }, state);

    const ch4 = DATA.chapter4_goal;
    setScene({
      kicker:
        state.subView === "two_step"
          ? "终点邻域两步连接检查 · 半径 expand_dis = 3.0 m"
          : "目标偏置受控对照 · 同一地图与种子 1188",
      title:
        state.subView === "two_step"
          ? "踏入连接圆 ≠ 真正连上：直连线段仍须通过碰撞检查"
          : "对比 goal_sample_rate = 0 / 5（默认）/ 80（过强）",
      caption: "蓝色虚线圆为触发尝试直连终点的范围（半径等于 expand_dis）。",
      legend: [
        { swatch: "swatch-goal-ring", label: "终点连接圆 (r = 3.0m)" },
        { swatch: "swatch-tree", label: "搜索树" },
        { swatch: "swatch-reject", label: "碰撞阻断 / 弃枝" },
        { swatch: "swatch-path", label: "最终可行路径" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock("先对比进入终点连接圆后的两次真实直连尝试，再预测把目标偏置调得过高会带来什么副作用。");

    html += `
      <div class="preset-tabs">
        <button class="preset-tab ${state.subView === "two_step" ? "is-active" : ""}" type="button" data-action="ch4-subview" data-view="two_step">
          <span class="preset-tab-title">视角一：两步连接检查</span>
          <span class="preset-tab-sub">进入范围 vs 无碰撞连上</span>
        </button>
        <button class="preset-tab ${state.subView === "bias" ? "is-active" : ""}" type="button" data-action="ch4-subview" data-view="bias">
          <span class="preset-tab-title">视角二：目标偏置对照</span>
          <span class="preset-tab-sub">0 vs 5（默认）vs 80</span>
        </button>
      </div>`;

    if (state.subView === "two_step") {
      html += `
        <div class="preset-tabs">
          <button class="preset-tab is-danger ${state.moment === "blocked" ? "is-active" : ""}" type="button" data-action="ch4-moment" data-moment="blocked">
            <span class="preset-tab-title">时刻 A：第 23 拍被挡</span>
            <span class="preset-tab-sub">N15 进圈 (2.67m) 但撞上 C7</span>
          </button>
          <button class="preset-tab ${state.moment === "connected" ? "is-active" : ""}" type="button" data-action="ch4-moment" data-moment="connected">
            <span class="preset-tab-title">时刻 B：第 42 拍连上</span>
            <span class="preset-tab-sub">N29 进圈 (2.38m) 安全直连</span>
          </button>
        </div>`;
      html += callout(
        "neutral",
        state.moment === "blocked"
          ? "<strong>进入连接圆只是第一步！</strong>第 23 拍 <code>N15(10.43, 11.76)</code> 距终点仅 <code>2.67 m ≤ 3.00 m</code>，但 <code>N15 → G</code> 直连线段在 <code>(10.91, 11.90)</code> 撞上守门圆障 <code>C7</code>，因此不能连上，必须继续采样绕障。"
          : "<strong>第二步直连碰撞通过才算成功！</strong>第 42 拍树从北侧绕过 <code>C7</code> 长出 <code>N29(12.80, 14.87)</code>（距终点 <code>2.38 m</code>），直连 <code>G</code> 全程 6 个检查点安全，立即连上并返回路径！"
      );
    }

    const predicted = state.prediction !== null;
    html += `
      <section class="panel-block">
        <p class="panel-label">先预测再揭示：过强目标偏置</p>
        <p class="prompt">默认 <code>goal_sample_rate = 5</code> 用 <code>42</code> 次迭代成功。若在当前斜墙挡路场景把偏置猛增到 <code>80</code>（约 80% 样本直接取终点 G），会发生什么？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.prediction === "faster" ? "is-wrong" : ""}" type="button" data-action="ch4-predict" data-value="faster">不到 10 次迭代就直线冲到终点，偏置越高越快</button>
          <button class="choice ${predicted ? "is-correct" : ""}" type="button" data-action="ch4-predict" data-value="trapped">树头被死死拉向正前方的中央斜墙反复撞障作废，绕障探索大减，反而慢得多</button>
        </div>
      </section>`;

    if (!predicted) {
      html += `<div class="hint-row"><button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button></div>`;
    } else {
      const msg =
        "切到上方“视角二”看真实数据：<code>goal_sample_rate = 80</code> 整整耗费 <strong>360 次迭代</strong>，其中高达 <strong>327 次（90.8%）</strong>都在同一堵中央斜墙前撞障作废！而默认 <code>5</code> 只用 <strong>42 次</strong>，无偏置 <code>0</code> 用 <strong>109 次</strong>。";
      if (state.prediction === "trapped") {
        html += state.helpUsed
          ? callout("neutral", `<strong>贪心过头反被墙困。</strong>${msg}`)
          : callout("correct", `<strong>预测准确！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>恰恰相反，被斜墙卡住了！</strong>${msg}`);
      }

      html += `
        <div class="preset-tabs three">
          ${ch4.bias_runs
            .map(
              (r) => `
            <button class="preset-tab ${r.key === "bias_80" ? "is-danger" : ""} ${state.subView === "bias" && state.biasKey === r.key ? "is-active" : ""}" type="button" data-action="ch4-bias" data-bias="${r.key}">
              <span class="preset-tab-title">${r.label}</span>
              <span class="preset-tab-sub">${r.iters_used} 拍 · 撞障 ${r.rejected_count}</span>
            </button>`
            )
            .join("")}
        </div>`;

      html += whyBlock(
        "<p>连续空间单点命中概率为 0，所以 RRT 用“小比例目标偏置（~5%）+ 终点邻域直连检查”组合收尾：既给树温和的终点方向感，又保留 90% 以上的均匀随机采样去绕开挡路障碍。</p>"
      );
      html += deepDiveHtml(
        "再深入一点：源码 randint(0, 100) 的小细节",
        "仓库 <code>get_random_node</code> 写的是 <code>if random.randint(0, 100) &gt; self.goal_sample_rate</code>。由于 Python <code>randint(0, 100)</code> 含头含尾共 101 个整数，默认 <code>5</code> 对应 <code>6/101 ≈ 5.94%</code> 抽中终点；即使设为 <code>0</code>，抽到整数 <code>0</code> 时仍有约 <code>0.99%</code> 的机会采样终点。"
      );
      html += checkHtml(index, state);
    }

    html += hintHtml(index, state);
    html += footerHtml(index);
    dom.coachContent.innerHTML = html;
  }

  /* ---------- Chapter 5: Path Extraction & Suboptimality ---------- */

  function renderChapter5(index, state) {
    const { ctx, width, height } = DRAW.prepareCanvas(dom.sceneCanvas);
    DRAW.drawChapter5(ctx, { x: 0, y: 0, w: width, h: height }, state);

    const ch5 = DATA.chapter5_path;
    const totalHops = ch5.backtrack_hops.length;
    const baseLen = DATA.chapter3_seeds[0].run.path_length;
    const altLen = DATA.chapter3_seeds[1].run.path_length;
    const shortLen = ch5.shortest_reference.length;

    setScene({
      kicker: "沿父指针回溯路径 · generate_final_course",
      title: "可行路径不等于最短路径：锯齿折角与绕远",
      caption: "橙色箭头沿 parent 从 G 回溯至 S；可叠加对比种子 136 与几何最短折线。",
      legend: [
        { swatch: "swatch-path", label: `种子 1188 路径 (${baseLen.toFixed(2)}m)` },
        { swatch: "swatch-alt-path", label: `种子 136 路径 (${altLen.toFixed(2)}m)` },
        { swatch: "swatch-ref-short", label: `几何最短参考 (${shortLen.toFixed(2)}m)` },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock("从终点一步步顺着父指针回溯提取路径，并叠加另一随机种子路径与几何最短参考线直观比较长度差距。");

    html += `
      <div class="action-row">
        <button class="button ghost small" type="button" data-action="ch5-reset-hops">从终点重头回溯</button>
        <button class="button primary small" type="button" data-action="ch5-next-hop" ${state.hopCount >= totalHops ? "disabled" : ""}>回溯下一段父指针 (${state.hopCount}/${totalHops})</button>
        <button class="button ghost small" type="button" data-action="ch5-all-hops" ${state.hopCount >= totalHops ? "disabled" : ""}>全部回溯</button>
      </div>

      <div class="toggle-row">
        <button class="toggle-pill ${state.showAltSeed ? "is-active" : ""}" type="button" data-action="ch5-toggle-alt">
          ${state.showAltSeed ? "✓ 叠加种子 136 路径 (18.72 m)" : "叠加种子 136 路径 (18.72 m)"}
        </button>
        <button class="toggle-pill ${state.showShortestRef ? "is-active" : ""}" type="button" data-action="ch5-toggle-ref">
          ${state.showShortestRef ? "✓ 叠加几何最短参考线 (17.10 m)" : "叠加几何最短参考线 (17.10 m)"}
        </button>
      </div>

      <div class="inspect-card">
        <p class="inspect-title">同场景路径长度对照</p>
        <dl class="inspect-grid">
          <div><dt>基线种子 1188 路径</dt><dd>${baseLen.toFixed(2)} m（比最短多 +${(baseLen - shortLen).toFixed(2)} m）</dd></div>
          <div><dt>对照种子 136 路径</dt><dd>${altLen.toFixed(2)} m（左上穿行）</dd></div>
          <div><dt>几何最短无碰撞折线</dt><dd>${shortLen.toFixed(2)} m（理论下界参考）</dd></div>
          <div><dt>回溯方向</dt><dd>G → N29 → N19 → N15 … → S</dd></div>
        </dl>
      </div>`;

    const answered = state.answer !== null;
    html += `
      <section class="panel-block">
        <p class="panel-label">原因判断</p>
        <p class="prompt">看画布右上角 <code>N15 → N19 → N29 → G</code> 向北兜出的大弯：为什么基础 RRT 没有走出更直、更短的路线？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.answer === "bug" ? "is-wrong" : ""}" type="button" data-action="ch5-answer" data-value="bug">因为碰撞检查算错了距离，把近路判成了障碍</button>
          <button class="choice ${answered ? "is-correct" : ""}" type="button" data-action="ch5-answer" data-value="no_cost">RRT 只管连通可行：既不累计比较路径代价 g，也不回头改写老父指针，且一连上终点就立即停止</button>
        </div>
      </section>`;

    if (!answered) {
      html += `<div class="hint-row"><button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button></div>`;
    } else {
      const msg =
        "第 23 拍 <code>N15</code> 直连被守门障挡住后，后续随机样本恰好先在北边抽出了 <code>N19 → N29</code> 绕过障碍；基础 RRT 从不算“从起点走过来的累计路程”，一旦连上 <code>G</code> 就立刻收工返回，所以保留了整段大绕弯！";
      if (state.answer === "no_cost") {
        html += state.helpUsed
          ? callout("neutral", `<strong>只求可行、不求最短。</strong>${msg}`)
          : callout("correct", `<strong>一语中的！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>碰撞检查完全正常：</strong>${msg}`);
      }
      html += whyBlock(
        "<p>如果既想要采样树的高维探路能力，又想让路径越改越短怎么办？给每个节点记上累计代价 <code>cost</code>，新节点在邻域里<strong>挑总代价最小的父节点</strong>，并让周围老节点<strong>改道重连（Rewire）</strong>、找到首解后继续采样——这就是下一课 <strong>RRT*</strong> 的全部核心！</p>"
      );
      html += checkHtml(index, state);
    }

    html += hintHtml(index, state);
    html += footerHtml(index);
    dom.coachContent.innerHTML = html;
  }

  /* ---------- Chapter 6: Controlled Experiments & Summary ---------- */

  function summaryCardHtml() {
    return `
      <section class="summary-card" aria-labelledby="summary-title">
        <p class="eyebrow">规则卡</p>
        <h2 id="summary-title">RRT 的四句话</h2>
        <ol class="summary-list">
          <li><strong>采样代铺格，可行作目标：</strong>在连续或高维空间不预先切满网格，用随机采样加边碰撞检查快速寻找可行通路，不保证最短。</li>
          <li><strong>抽样是随机，生长是确定：</strong>只有样本 <code>x_rand</code> 随机；给定样本后找最近节点、迈 <code>expand_dis</code> 步长、按 <code>0.5 m</code> 查碰撞全部确定且同种子可复现。</li>
          <li><strong>轻偏置引路，两步连终点：</strong>小比例 <code>goal_sample_rate</code> 提供温和牵引；踏入终点 <code>expand_dis</code> 圆后还须直连碰撞检查通过才算连上。</li>
          <li><strong>首解即返回，优化靠 RRT*：</strong>基础 RRT 连上第一条路立即停止且不改老树枝；追求渐近变短需进入下一课 <strong>RRT*</strong>。</li>
        </ol>
        <p class="next-lesson">
          <strong>下一步：</strong>认知顺序第 6 课（v1 收官课）将进入 <a class="inline-link" href="../rrt-star/index.html" data-external="true">RRT*</a>（邻域选父 + 老节点重连）；也可回看前序课程
          <a class="inline-link" href="../dijkstra/index.html" data-external="true">Dijkstra</a>、
          <a class="inline-link" href="../a-star/index.html" data-external="true">A*</a>、
          <a class="inline-link" href="../pure-pursuit/index.html" data-external="true">Pure Pursuit</a>、
          <a class="inline-link" href="../stanley/index.html" data-external="true">Stanley</a>。
        </p>
        <div class="action-row" style="margin-top: 12px;">
          <button class="button ghost small" type="button" data-action="go-overview">回到概览</button>
        </div>
      </section>`;
  }

  function renderChapter6(index, state) {
    const { ctx, width, height } = DRAW.prepareCanvas(dom.sceneCanvas);
    DRAW.drawChapter6(ctx, { x: 0, y: 0, w: width, h: height }, state);

    const exps = DATA.chapter6_experiments;
    const list =
      state.expGroup === "max_iter"
        ? exps.by_max_iter
        : state.expGroup === "goal_rate"
          ? exps.by_goal_rate
          : exps.by_expand_dis;
    const revealed = state.prediction !== null;
    const curRun = list.find((r) => r.key === state.focusKey) || list[1];

    const groupTitles = {
      expand_dis: "受控实验一 · 只改步长 expand_dis（同步改变终点连接圆半径）",
      max_iter: "受控实验二 · 只改迭代上限 max_iter（验证预算耗尽与首解即停）",
      goal_rate: "受控实验三 · 只改目标偏置 goal_sample_rate（探索与牵引折中）",
    };

    setScene({
      kicker: `单变量受控对照 · 固定地图与种子 ${DATA.meta.baseline_seed}`,
      title: groupTitles[state.expGroup],
      caption: "每次严格只改一个参数，其余保持仓库默认值。",
      legend: [
        { swatch: "swatch-tree", label: "生长树节点与边" },
        { swatch: "swatch-reject", label: "碰撞拒绝候选枝" },
        { swatch: "swatch-goal-ring", label: `终点连接圆 (r=${curRun.params.expand_dis}m)` },
        { swatch: "swatch-path", label: "输出可行路径" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock("先预测步长过大的连锁影响，再切换三组单变量实验观察迭代次数、碰撞弃枝率与“首解即停”现象。");

    if (!revealed) {
      html += `
        <section class="panel-block">
          <p class="panel-label">先预测再揭示</p>
          <p class="prompt">仓库中 <code>expand_dis</code> 同时决定“单次迈步长度”和“终点连接圆半径”。若从默认 <code>3.0 m</code> 猛增到 <code>7.0 m</code>，在这张多障碍走廊图上会怎样？</p>
          <div class="choice-row stacked">
            <button class="choice" type="button" data-action="ch6-predict" data-value="great">一步跨 7 米又快又直，碰撞更少、路径也更短</button>
            <button class="choice" type="button" data-action="ch6-predict" data-value="overshoot">虽然连接圆变大，但 7 米长枝在走廊里频繁撞障被拒，迭代反而变多、折线也更粗糙绕远</button>
          </div>
        </section>
        <div class="hint-row">
          <button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button>
        </div>`;
    } else {
      const msg =
        "<code>expand_dis = 7.0 m</code> 时碰撞弃枝飙升到 <strong>56 次</strong>（耗费 <strong>114 次迭代</strong>，远多于默认的 42 次），最终路径更是粗糙绕到 <strong>28.54 m</strong>；而过小的 <code>1.0 m</code> 因步子太碎且终点连接圆缩成 1 米，足足跑了 <strong>239 次迭代</strong>！";
      if (state.prediction === "overshoot") {
        html += state.helpUsed
          ? callout("neutral", `<strong>步长过大易穿障卡壳。</strong>${msg}`)
          : callout("correct", `<strong>完全正确！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>步子太大在狭窄走廊里反而寸步难行！</strong>${msg}`);
      }

      html += `
        <div class="preset-tabs three">
          <button class="preset-tab ${state.expGroup === "expand_dis" ? "is-active" : ""}" type="button" data-action="ch6-group" data-group="expand_dis">
            <span class="preset-tab-title">只改步长</span>
            <span class="preset-tab-sub">expand_dis</span>
          </button>
          <button class="preset-tab ${state.expGroup === "max_iter" ? "is-active" : ""}" type="button" data-action="ch6-group" data-group="max_iter">
            <span class="preset-tab-title">只改迭代上限</span>
            <span class="preset-tab-sub">max_iter</span>
          </button>
          <button class="preset-tab ${state.expGroup === "goal_rate" ? "is-active" : ""}" type="button" data-action="ch6-group" data-group="goal_rate">
            <span class="preset-tab-title">只改目标偏置</span>
            <span class="preset-tab-sub">goal_sample_rate</span>
          </button>
        </div>

        <div class="preset-tabs three">
          ${list
            .map((r) => {
              const tone = !r.found || r.key === "rate_80" || r.key === "step_7" ? "is-danger" : "";
              return `
                <button class="preset-tab ${tone} ${state.focusKey === r.key ? "is-active" : ""}" type="button" data-action="ch6-focus" data-focus="${r.key}">
                  <span class="preset-tab-title">${r.label.replace(/^(expand_dis|max_iter|goal_sample_rate)\s*=\s*/, "")}</span>
                  <span class="preset-tab-sub">${r.sub}</span>
                </button>`;
            })
            .join("")}
        </div>

        <div class="inspect-card">
          <p class="inspect-title">${curRun.label}（${curRun.sub}）</p>
          <dl class="inspect-grid">
            <div><dt>运行终态</dt><dd>${curRun.found ? "成功找到可行路径" : "未找到 (返回 None)"}</dd></div>
            <div><dt>实际消耗迭代数</dt><dd>${curRun.iters_used} 次（上限 ${curRun.params.max_iter}）</dd></div>
            <div><dt>入树节点 / 碰撞弃枝</dt><dd>${curRun.node_count} 节点 / ${curRun.rejected_count} 弃枝</dd></div>
            <div><dt>最终路径长度</dt><dd>${curRun.found ? `${curRun.path_length.toFixed(2)} m` : "—"}</dd></div>
          </dl>
        </div>`;

      html += whyBlock(
        "<p>三个参数各司其职但都不是越大越好：<code>expand_dis</code> 要与通道宽度匹配（它还同步决定终点连接圆大小）；<code>goal_sample_rate</code> 保持 5%~10% 即可避免贪心撞墙；而调大 <code>max_iter</code> 只会提高“还没找到时的探索机会”，一旦找到首解，基础 RRT 就会立刻停下。</p>"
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

  /* ---------- Main Render Dispatch ---------- */

  function renderLesson() {
    const idx = appState.chapterIndex;
    const ch = CHAPTERS[idx];
    const state = appState.chapters[idx];

    dom.lessonTitle.textContent = ch.title;
    dom.chapterPosition.textContent = `第 ${idx + 1} 章 / 共 ${CHAPTERS.length} 章`;

    dom.chapterList.querySelectorAll(".chapter-link").forEach((btn, bIdx) => {
      btn.classList.toggle("is-active", bIdx === idx);
    });

    renderRuleRail(activeRuleStepForChapter(idx, state));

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

  /* ---------- Event Delegation ---------- */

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
      if (idx === 0) state.answer = "feasible";
      else if (idx === 1) {
        state.selectedNodeId = DATA.chapter2_single_step.accepted.nearest_id;
        state.microPhase = 4;
      } else if (idx === 2) state.answer = "voronoi";
      else if (idx === 3) {
        state.prediction = "trapped";
        state.subView = "bias";
        state.biasKey = "bias_80";
      } else if (idx === 4) {
        state.answer = "no_cost";
        state.showShortestRef = true;
      } else if (idx === 5) {
        state.prediction = "overshoot";
        state.expGroup = "expand_dis";
        state.focusKey = "step_7";
      }
      renderLesson();
      return;
    }

    // Chapter 1 actions
    if (action === "ch1-mode") {
      state.spaceMode = target.dataset.mode;
      renderLesson();
      return;
    }
    if (action === "ch1-answer") {
      state.helpUsed = false;
      state.answer = target.dataset.value;
      renderLesson();
      return;
    }

    // Chapter 2 actions
    if (action === "ch2-pick-node") {
      state.helpUsed = false;
      state.selectedNodeId = Number(target.dataset.node);
      state.microPhase = 4;
      renderLesson();
      return;
    }
    if (action === "ch2-case") {
      state.caseKey = target.dataset.case;
      state.microPhase = 4;
      renderLesson();
      return;
    }
    if (action === "ch2-phase") {
      state.microPhase = Number(target.dataset.phase);
      renderLesson();
      return;
    }

    // Chapter 3 actions
    if (action === "ch3-seed") {
      state.seedKey = target.dataset.seed;
      const entry = DATA.chapter3_seeds.find((s) => s.key === state.seedKey);
      state.iterCount = entry ? entry.run.iterations.length : 15;
      renderLesson();
      return;
    }
    if (action === "ch3-step") {
      const entry = DATA.chapter3_seeds.find((s) => s.key === state.seedKey);
      const maxIt = entry ? entry.run.iterations.length : 42;
      state.iterCount = Math.max(1, Math.min(maxIt, state.iterCount + Number(target.dataset.delta)));
      renderLesson();
      return;
    }
    if (action === "ch3-finish") {
      const entry = DATA.chapter3_seeds.find((s) => s.key === state.seedKey);
      state.iterCount = entry ? entry.run.iterations.length : 42;
      renderLesson();
      return;
    }
    if (action === "ch3-toggle-reject") {
      state.showRejected = !state.showRejected;
      renderLesson();
      return;
    }
    if (action === "ch3-answer") {
      state.helpUsed = false;
      state.answer = target.dataset.value;
      renderLesson();
      return;
    }

    // Chapter 4 actions
    if (action === "ch4-subview") {
      state.subView = target.dataset.view;
      renderLesson();
      return;
    }
    if (action === "ch4-moment") {
      state.moment = target.dataset.moment;
      renderLesson();
      return;
    }
    if (action === "ch4-predict") {
      state.helpUsed = false;
      state.prediction = target.dataset.value;
      state.subView = "bias";
      state.biasKey = "bias_80";
      renderLesson();
      return;
    }
    if (action === "ch4-bias") {
      state.subView = "bias";
      state.biasKey = target.dataset.bias;
      renderLesson();
      return;
    }

    // Chapter 5 actions
    if (action === "ch5-reset-hops") {
      state.hopCount = 1;
      renderLesson();
      return;
    }
    if (action === "ch5-next-hop") {
      state.hopCount = Math.min(DATA.chapter5_path.backtrack_hops.length, state.hopCount + 1);
      renderLesson();
      return;
    }
    if (action === "ch5-all-hops") {
      state.hopCount = DATA.chapter5_path.backtrack_hops.length;
      renderLesson();
      return;
    }
    if (action === "ch5-toggle-alt") {
      state.showAltSeed = !state.showAltSeed;
      renderLesson();
      return;
    }
    if (action === "ch5-toggle-ref") {
      state.showShortestRef = !state.showShortestRef;
      renderLesson();
      return;
    }
    if (action === "ch5-answer") {
      state.helpUsed = false;
      state.answer = target.dataset.value;
      state.showShortestRef = true;
      renderLesson();
      return;
    }

    // Chapter 6 actions
    if (action === "ch6-predict") {
      state.helpUsed = false;
      state.prediction = target.dataset.value;
      state.expGroup = "expand_dis";
      state.focusKey = "step_7";
      renderLesson();
      return;
    }
    if (action === "ch6-group") {
      state.expGroup = target.dataset.group;
      state.focusKey =
        state.expGroup === "max_iter"
          ? "iter_25"
          : state.expGroup === "goal_rate"
            ? "rate_80"
            : "step_3";
      renderLesson();
      return;
    }
    if (action === "ch6-focus") {
      state.focusKey = target.dataset.focus;
      renderLesson();
      return;
    }
  });

  // Direct Canvas Node Click & Hover for Chapter 2 nearest-node prediction
  dom.sceneCanvas.addEventListener("mousemove", (ev) => {
    if (appState.mode !== "lesson" || appState.chapterIndex !== 1) {
      dom.sceneCanvas.style.cursor = "default";
      return;
    }
    const state = appState.chapters[1];
    if (state.caseKey !== "accepted") {
      dom.sceneCanvas.style.cursor = "default";
      return;
    }
    const hitId = DRAW.findHitNodeId(dom.sceneCanvas, ev.clientX, ev.clientY);
    dom.sceneCanvas.style.cursor = hitId !== null ? "pointer" : "default";
    if (state.hoveredNodeId !== hitId) {
      state.hoveredNodeId = hitId;
      const { ctx, width, height } = DRAW.prepareCanvas(dom.sceneCanvas);
      DRAW.drawChapter2(ctx, { x: 0, y: 0, w: width, h: height }, state);
    }
  });

  dom.sceneCanvas.addEventListener("click", (ev) => {
    if (appState.mode !== "lesson" || appState.chapterIndex !== 1) return;
    const state = appState.chapters[1];
    if (state.caseKey !== "accepted") return;
    const hitId = DRAW.findHitNodeId(dom.sceneCanvas, ev.clientX, ev.clientY);
    if (hitId !== null) {
      state.helpUsed = false;
      state.selectedNodeId = hitId;
      state.microPhase = 4;
      renderLesson();
    }
  });

  window.addEventListener("resize", () => {
    if (appState.mode === "overview") renderOverview();
    else renderLesson();
  });

  renderStaticLists();
  syncModeUI();
})();
