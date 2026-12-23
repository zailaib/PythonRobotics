/* Interactive state & six-chapter guided flow for the RRT* wireframe.
 * Zero persistence: no localStorage/sessionStorage writes; reload returns to Overview.
 */
(() => {
  "use strict";

  const DATA = window.RRT_STAR_WIREFRAME;
  const DRAW = window.RRTStarDraw;

  const RULE_STEPS = [
    "随机采样并按最近邻迈步初筛",
    "邻域选最省父节点 choose_parent",
    "邻域老节点改道重连 rewire",
    "更新最佳终点路径并继续搜索",
  ];

  const CHAPTERS = [
    {
      id: "first_vs_continue",
      shortTitle: "有了路为什么还不满足",
      title: "有了一条路，为什么还不满足",
      question: "第 42 拍已经找到了一条可行路；为什么我们还不满足？为什么默认设置下可能看不到路径变短？",
      hint: "切换“首解即停”与“继续搜索至 300 拍”，重点看右上角绕过守门障碍的那段大弯怎样被拉直。",
      check: {
        prompt: "对比基础 RRT 与开启 search_until_max_iter = True 的 RRT*，找到首条可行路径后的行为有何不同？",
        options: [
          "基础 RRT 会继续采样改短路径，RRT* 会立即停止",
          "基础 RRT 立即停止返回首条路径；RRT* 保留当前可行解并继续采样改进树中的路径代价",
          "两者都会把已有搜索树清空从头重跑",
        ],
        answer: 1,
        explanation:
          "可行性不等于路径质量。开启继续搜索后，RRT* 不断利用后续样本在已有树上选父和重连，把首解 23.17 m 逐步压低到 18.11 m。",
      },
    },
    {
      id: "choose_parent",
      shortTitle: "选父节点：最近未必最省",
      title: "选父节点：最近不等于最便宜",
      question: "新节点产生后，为什么不能像基础 RRT 那样直接认离它最近的树节点当父节点？",
      hint: "把每个候选父节点的“已有累计代价 parent_cost”与“到 N14 的新边长 edge_cost”加起来比总和。",
      check: {
        prompt:
          "新节点 X 邻域内有两个无碰撞候选：节点 A 累计代价 4.0 m、距 X 为 2.5 m；最近邻节点 B 累计代价 6.2 m、距 X 仅 1.0 m。choose_parent 会选谁？",
        options: [
          "选 B，因为新边 1.0 m < 2.5 m 最近，总代价 7.2 m",
          "选 A，因为从起点经 A 到 X 的总代价 4.0 + 2.5 = 6.5 m 小于经 B 的 7.2 m",
          "选 A，但 X 的累计代价只记录最后一跳 2.5 m",
        ],
        answer: 1,
        explanation:
          "choose_parent 比较的是从根节点 S 到新节点的总路程 cost(parent) + dist(parent, new_node)，而非只看最后一跳远近。",
      },
    },
    {
      id: "rewire_subtree",
      shortTitle: "重连：让老节点也改道",
      title: "重连：让树上的老节点也改道",
      question: "新节点自己挑完最便宜的父节点后，怎样反过来帮周围已经长好的老节点和子树抄近道？",
      hint: "点到第 ③ 拍，同时对比 N53 自己的代价变化，以及它身后两个子节点 N10、N50 的代价变化。",
      check: {
        prompt:
          "老节点 P 原累计代价 10.0 m，其子节点 C 与 P 相距 2.0 m（原代价 12.0 m）。若新节点 N 将 P 无碰撞重连后使 P 代价降为 8.5 m，P 与 C 怎样变化？",
        options: [
          "P 的父节点改为 N、代价变为 8.5 m；C 的父节点仍为 P，累计代价自动传播更新为 10.5 m",
          "只有 P 的代价变为 8.5 m，子节点 C 的代价停在 12.0 m 不变",
          "C 的父节点也必须直接改成 N",
        ],
        answer: 0,
        explanation:
          "重连只替换被改道节点 P 的父指针，随后 propagate_cost_to_leaves 会把省下的 1.5 m 递归向下同步给整棵后代子树。",
      },
    },
    {
      id: "why_plateaus",
      shortTitle: "为什么不是每拍都变短",
      title: "为什么不是每次迭代都变短",
      question: "既然 RRT* 一直在采样和重连，为什么最佳路径代价曲线呈阶梯状，中间夹着长段的水平平台？",
      hint: "点选“平台期 B (第 82 拍)”，看左下角紫色圆圈里发生了重连，而右上角通往终点的绿色最佳路径变没变。",
      check: {
        prompt:
          "判断正误：“对已有可行解的 RRT* 再继续采样 20 次，终点最佳路径代价一定比 20 次之前严格更小。”",
        options: [
          "正确，每一次迭代都会把最佳路径缩短一点",
          "不正确；新样本可能碰撞、开荒新区域或只重连了非主干支路，最佳代价单调不增但不保证每步必降",
          "不正确，继续采样可能把原本短的最佳路径改得更长",
        ],
        answer: 1,
        explanation:
          "Anytime 保证已有最佳路径不会变差且随时间阶梯式变好，但单次或有限几次采样未必恰好切中当前最优走廊。",
      },
    },
    {
      id: "radius_and_compute",
      shortTitle: "邻域半径与碰撞计算量",
      title: "邻域半径、计算量与参数",
      question: "邻域圆半径 r 越大重连机会越多，为什么不把邻域设成覆盖全图？仓库为什么让半径随节点数 n 收缩？",
      hint: "切换 connect_circle_dist = 4.0 / 10.0 / 50.0，同时对比“总碰撞检查次数”和“最终路径代价”两栏。",
      check: {
        prompt:
          "为什么仓库 find_near_nodes 使用 r = min(connect_circle_dist · √(ln n / n), expand_dis) 让半径随节点数 n 增加而收缩？",
        options: [
          "为了让后期的节点完全停止选父和重连",
          "树变密集后适当收窄半径，可在保留渐近优化连接机会的同时防止候选边与碰撞检查次数失控暴涨",
          "因为圆形障碍物会随着迭代变小",
        ],
        answer: 1,
        explanation:
          "每检查一条候选选父边或重连边都要做一次离散碰撞检测；按 √(ln n / n) 收缩半径能把期望邻居数控制在 O(log n) 量级。",
      },
    },
    {
      id: "rrt_vs_rrt_star",
      shortTitle: "收束：RRT 与 RRT* 的关系",
      title: "收束：RRT 和 RRT* 的关系",
      question: "RRT* 在基础 RRT 上究竟加了哪两把手术刀？走完首期六门课后怎样按场景选算法？",
      hint: "切换“基础 RRT 树”与“RRT* 优化树”，观察树枝是从各处乱拐还是从起点 S 呈扇形向外辐射。",
      check: {
        prompt: "归纳基础 RRT 升级为 RRT* 的核心机制变化，哪一项最准确？",
        options: [
          "把随机采样改成了均匀栅格遍历",
          "保留随机采样与有限步迈步，新增“累计代价账本 + 邻域选最省父节点 + 邻域老节点重连”，配合继续搜索渐近改善路径",
          "取消碰撞检查以直接连接起点和终点",
        ],
        answer: 1,
        explanation:
          "RRT* 没有发明新的随机撒点法，而是把图搜索的“代价比较与松弛改道”嫁接到了连续随机采样树上。",
      },
    },
  ];

  function createInitialChapterStates() {
    return [
      {
        modeKey: "continue",
        answer: null,
        helpUsed: false,
        hintOpen: false,
        checkChoice: null,
        checkRevealed: false,
      },
      {
        caseKey: "primary",
        selectedCandId: null,
        helpUsed: false,
        hintOpen: false,
        checkChoice: null,
        checkRevealed: false,
      },
      {
        caseKey: "compact",
        microPhase: 3,
        answer: null,
        helpUsed: false,
        hintOpen: false,
        checkChoice: null,
        checkRevealed: false,
      },
      {
        milestoneIter: 81,
        answer: null,
        helpUsed: false,
        hintOpen: false,
        checkChoice: null,
        checkRevealed: false,
      },
      {
        focusKey: "ccd_50",
        prediction: null,
        helpUsed: false,
        hintOpen: false,
        checkChoice: null,
        checkRevealed: false,
      },
      {
        seedKey: "seed_1188",
        treeMode: "both",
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

  /* ---------- Shared HTML Helpers ---------- */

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
        feedback = `<div class="check-feedback">${callout("wrong", "<strong>再核对一下：</strong>对照左侧画布上的代价计算或曲线变化，可以重选或点“先看解释”。")}</div>`;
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

  function activeRuleStepForChapter(index) {
    if (index === 0) return 3;
    if (index === 1) return 1;
    if (index === 2) return 2;
    if (index === 3) return 3;
    if (index === 4) return 1;
    return 2;
  }

  function renderRuleRail(activeStep) {
    dom.ruleRail.innerHTML =
      `<span class="rule-rail-title">RRT* 主循环</span>` +
      RULE_STEPS.map(
        (label, idx) => `
        <span class="rule-step ${idx === activeStep ? "is-active" : ""}">
          <span class="rule-step-number">${idx + 1}</span>
          <span>${label}</span>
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

  /* ---------- Chapter 1: First Solution vs Continue Search ---------- */

  function renderChapter1(index, state) {
    dom.canvasWrap.classList.remove("is-tall");
    const { ctx, width, height } = DRAW.prepareCanvas(dom.sceneCanvas);
    DRAW.drawChapter1(ctx, { x: 0, y: 0, w: width, h: height }, state);

    const ch1 = DATA.chapter1_modes;
    setScene({
      kicker: "承接第 5 课同一场景 · 种子 1188",
      title: "首解即停 (23.17 m) vs 继续搜索精修 (18.11 m)",
      caption: "仓库默认 search_until_max_iter=False；开启 True 才能看到持续拉直。",
      legend: [
        { swatch: "swatch-first-path", label: "第 42 拍首解 (23.17m)" },
        { swatch: "swatch-opt-path", label: "继续搜索最佳路径" },
        { swatch: "swatch-ref", label: "几何最短下界参考 (17.10m)" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock("在与第 5 课相同的地图和种子上，对比“找到首条路就停”与“继续采样至 114 拍 / 300 拍”的路径与树形态差异。");

    html += `
      <div class="preset-tabs three">
        <button class="preset-tab is-warn ${state.modeKey === "first" ? "is-active" : ""}" type="button" data-action="ch1-mode" data-mode="first">
          <span class="preset-tab-title">首解即停 (42拍)</span>
          <span class="preset-tab-sub">23.17 m · 仓库默认</span>
        </button>
        <button class="preset-tab ${state.modeKey === "mid" ? "is-active" : ""}" type="button" data-action="ch1-mode" data-mode="mid">
          <span class="preset-tab-title">继续至 114 拍</span>
          <span class="preset-tab-sub">18.52 m · 切掉北弯</span>
        </button>
        <button class="preset-tab ${state.modeKey === "continue" ? "is-active" : ""}" type="button" data-action="ch1-mode" data-mode="continue">
          <span class="preset-tab-title">继续至 300 拍</span>
          <span class="preset-tab-sub">18.11 m · 省 5.06 m</span>
        </button>
      </div>

      <div class="inspect-card">
        <p class="inspect-title">两种运行模式真实指标对比（seed = 1188）</p>
        <dl class="inspect-grid">
          <div><dt>首解即停 (False)</dt><dd>${ch1.first_stop.iters_used} 拍 · ${ch1.first_stop.final_cost.toFixed(2)} m</dd></div>
          <div><dt>继续搜索 (True)</dt><dd>${ch1.continue_300.iters_used} 拍 · ${ch1.continue_300.final_cost.toFixed(2)} m</dd></div>
          <div><dt>300 拍累计重连次数</dt><dd>${ch1.continue_300.rewire_count} 次</dd></div>
          <div><dt>距几何最短下界差距</dt><dd>从 +6.07 m 缩至 +1.01 m</dd></div>
        </dl>
      </div>`;

    const answered = state.answer !== null;
    html += `
      <section class="panel-block">
        <p class="panel-label">实现约定判断</p>
        <p class="prompt">调用仓库 <code>RRTStar</code> 时，如果保持默认参数 <code>search_until_max_iter = False</code>，会出现什么现象？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.answer === "still_short" ? "is-wrong" : ""}" type="button" data-action="ch1-answer" data-value="still_short">第 42 拍找到的第一条路就已经自动是全局最短路径 17.10 m</button>
          <button class="choice ${answered ? "is-correct" : ""}" type="button" data-action="ch1-answer" data-value="early_stop">第 42 拍一连上首条 23.17 m 的路就立即 return 结束，看不到后续继续采样拉直路径的过程</button>
        </div>
      </section>`;

    if (!answered) {
      html += `<div class="hint-row"><button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button></div>`;
    } else {
      const msg =
        "在样本还很稀疏的第 42 拍，树上根本还没抽到右上角守门障上方的近道点！只有开启 <code>search_until_max_iter = True</code> 让树继续吸收新样本，RRT* 才能把绕远的首解一步步修直。";
      if (state.answer === "early_stop") {
        html += state.helpUsed
          ? callout("neutral", `<strong>继续采样才有优化空间。</strong>${msg}`)
          : callout("correct", `<strong>对！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>首解依然受稀疏采样限制！</strong>${msg}`);
      }
      html += whyBlock(
        "<p>这正是 RRT* 的<strong>随时可用（Anytime）</strong>工作方式：赶时间时可以先拿首解出发；只要计算预算还够，继续撒点就能通过接下来两章要学的“选父”和“重连”不断削掉弯路。</p>"
      );
      html += checkHtml(index, state);
    }

    html += hintHtml(index, state);
    html += footerHtml(index);
    dom.coachContent.innerHTML = html;
  }

  /* ---------- Chapter 2: Choose Parent ---------- */

  function renderChapter2(index, state) {
    dom.canvasWrap.classList.remove("is-tall");
    const { ctx, width, height } = DRAW.prepareCanvas(dom.sceneCanvas);
    DRAW.drawChapter2(ctx, { x: 0, y: 0, w: width, h: height }, state);

    const isPrimary = state.caseKey === "primary";
    const data = isPrimary
      ? DATA.chapter2_choose_parent.primary
      : DATA.chapter2_choose_parent.secondary;
    const revealed = !isPrimary || state.selectedCandId !== null;

    setScene({
      kicker: isPrimary
        ? "第一处改造 · choose_parent（第 22 拍 N14 放大视图）"
        : "碰撞一票否决对照 · 第 44 拍 N31 放大视图",
      title: isPrimary
        ? "比较“父节点累计代价 + 新边长”，而非只看最近邻"
        : "候选连线若撞上障碍物，代价记为 ∞ 取消资格",
      caption: "紫色虚线圆为邻域半径 r = 3.00 m；可直接点击画布上的候选节点。",
      legend: [
        { swatch: "swatch-ball", label: "邻域圆与新节点" },
        { swatch: "swatch-opt-path", label: "选中的最省父边" },
        { swatch: "swatch-old-edge", label: "更贵或撞障候选边" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock("对同一个新节点，核对邻域内各候选父节点的“已有代价 + 新边长”，点击预测谁会被选为父节点。");

    if (isPrimary && !revealed) {
      html += `
        <section class="panel-block">
          <p class="panel-label">点击画布节点或下方卡片预测父节点</p>
          <p class="prompt">新节点 <code>N14(0.62, 3.96)</code> 邻域圆内有 4 个无碰撞候选。基础 RRT 会选离它最近的 <code>N3</code>（仅 <code>0.76 m</code>）；<strong>RRT* 会选谁？</strong></p>
          <div class="cand-grid">
            ${data.candidates
              .map(
                (c) => `
              <button class="cand-card" type="button" data-action="ch2-pick" data-cand="${c.id}">
                <div class="cand-head">
                  <span>${c.label}</span>
                  ${c.is_nearest ? '<span class="cand-tag nearest">离新点最近</span>' : '<span class="cand-tag">邻域候选</span>'}
                </div>
                <div class="cand-math">父代价 ${c.parent_cost.toFixed(2)} + 新边 ${c.edge_cost.toFixed(2)} m</div>
              </button>`
              )
              .join("")}
          </div>
        </section>
        <div class="hint-row">
          <button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button>
        </div>`;
    } else {
      if (isPrimary) {
        const picked = data.candidates.find((c) => c.id === state.selectedCandId);
        const best = data.candidates.find((c) => c.is_chosen);
        if (state.helpUsed) {
          html += callout(
            "neutral",
            `<strong>选中 ${best.label}：</strong>总代价 <code>0.00 + 2.61 = 2.61 m</code>，比最近邻 <code>N3</code> 的 <code>3.00 + 0.76 = 3.76 m</code> 省下 <code>1.15 m</code>！`
          );
        } else if (picked && picked.is_chosen) {
          html += callout(
            "correct",
            `<strong>算得真准！</strong>虽然 <code>${best.label}</code> 新边长 <code>2.61 m</code> 比 <code>N3</code> 的 <code>0.76 m</code> 长，但从起点出发的总路程只需 <code>2.61 m</code>，比跟在绕了弯的 <code>N3</code> 后面（<code>3.76 m</code>）整整省下 <code>1.15 m</code>！`
          );
        } else if (picked) {
          html += callout(
            "wrong",
            `<strong>不是 ${picked.label}：</strong>经由 <code>${picked.label}</code> 的总代价为 <code>${picked.parent_cost.toFixed(2)} + ${picked.edge_cost.toFixed(2)} = ${picked.total_cost.toFixed(2)} m</code>，大于直接连回 <code>${best.label}</code> 的 <code>2.61 m</code>！`
          );
        }
      } else {
        html += callout(
          "neutral",
          "<strong>碰撞排除规则（第 44 拍 N31）：</strong>邻域内 <code>N11</code> 连向 <code>N31</code> 时撞入圆障 <code>C3</code>，源码直接将其候选代价记为 <code>inf</code> 淘汰；剩余安全候选中 <code>N23(9.97 m)</code> 击败最近邻 <code>N18(10.06 m)</code>。"
        );
      }

      html += `
        <div class="preset-tabs">
          <button class="preset-tab ${isPrimary ? "is-active" : ""}" type="button" data-action="ch2-case" data-case="primary">
            <span class="preset-tab-title">案例 A：4 候选算总账</span>
            <span class="preset-tab-sub">S(2.61m) 胜过最近邻 N3(3.76m)</span>
          </button>
          <button class="preset-tab ${!isPrimary ? "is-active" : ""}" type="button" data-action="ch2-case" data-case="secondary">
            <span class="preset-tab-title">案例 B：撞障候选出局</span>
            <span class="preset-tab-sub">N11 碰撞记 ∞ · N23 胜出</span>
          </button>
        </div>

        <div class="cand-grid">
          ${data.candidates
            .map((c) => {
              const cls = c.is_chosen
                ? "is-correct"
                : isPrimary && state.selectedCandId === c.id
                  ? "is-wrong"
                  : "";
              const tag = !c.safe
                ? '<span class="cand-tag">碰撞 ∞</span>'
                : c.is_chosen
                  ? '<span class="cand-tag best">✓ 最便宜父节点</span>'
                  : c.is_nearest
                    ? '<span class="cand-tag nearest">最近邻</span>'
                    : '<span class="cand-tag">安全候选</span>';
              const mathTxt = !c.safe
                ? `${c.parent_cost.toFixed(2)} + ${c.edge_cost.toFixed(2)} → 撞障淘汰`
                : `${c.parent_cost.toFixed(2)} + ${c.edge_cost.toFixed(2)} = ${c.total_cost.toFixed(2)} m`;
              return `
                <button class="cand-card ${cls}" type="button" data-action="${isPrimary ? "ch2-pick" : "noop"}" data-cand="${c.id}">
                  <div class="cand-head"><span>${c.label}</span>${tag}</div>
                  <div class="cand-math">${mathTxt}</div>
                </button>`;
            })
            .join("")}
        </div>`;

      html += whyBlock(
        "<p>基础 RRT 只贪图“离新节点最近”，结果一节绕弯、节节跟着绕弯；RRT* 的 <code>choose_parent</code> 在邻域里比较<strong>累计总路程</strong>，让新节点直接挂在最顺直的前辈节点上。</p>"
      );
      html += checkHtml(index, state);
    }

    html += hintHtml(index, state);
    html += footerHtml(index);
    dom.coachContent.innerHTML = html;
  }

  /* ---------- Chapter 3: Rewire & Subtree Cost Propagation ---------- */

  function renderChapter3(index, state) {
    dom.canvasWrap.classList.remove("is-tall");
    const { ctx, width, height } = DRAW.prepareCanvas(dom.sceneCanvas);
    DRAW.drawChapter3(ctx, { x: 0, y: 0, w: width, h: height }, state);

    const isCompact = state.caseKey === "compact";
    const data = isCompact ? DATA.chapter3_rewire.compact : DATA.chapter3_rewire.corridor;
    const rw = data.rewires[0];

    setScene({
      kicker: isCompact
        ? "第二处改造 · rewire 与子树传播（第 82 拍左下局部放大）"
        : "主干捷径重连 · 第 75 拍北侧走廊放大",
      title: "断开绕远的旧父边（红虚线），接上新父边并向下传播子树代价",
      caption: "旧父边保留为红色虚线供前后对照；橙色边为累计代价同步下降的后代子树。",
      legend: [
        { swatch: "swatch-old-edge", label: "被替换的旧父边" },
        { swatch: "swatch-opt-path", label: "重连后的新父边" },
        { swatch: "swatch-subtree", label: "代价同步下调的后代子树" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock("分三拍观察新节点入树后如何让附近老节点改道，并把省下的路程连锁更新给整棵后代子树。");

    html += `
      <div class="preset-tabs">
        <button class="preset-tab ${isCompact ? "is-active" : ""}" type="button" data-action="ch3-case" data-case="compact">
          <span class="preset-tab-title">案例 A：三节点清晰子树</span>
          <span class="preset-tab-sub">N60 重连 N53 + 后代 N10, N50</span>
        </button>
        <button class="preset-tab ${!isCompact ? "is-active" : ""}" type="button" data-action="ch3-case" data-case="corridor">
          <span class="preset-tab-title">案例 B：北侧主干大削弯</span>
          <span class="preset-tab-sub">N54 重连 N29 + 5 个终点侧后代</span>
        </button>
      </div>

      <section class="panel-block">
        <p class="panel-label">三拍拆解重连过程</p>
        <div class="micro-bar">
          ${["① 重连前旧账", "② 测反向新边", "③ 换父并传子树"]
            .map(
              (lbl, idx) => `
            <button class="micro-btn ${state.microPhase === idx + 1 ? "is-active" : state.microPhase > idx + 1 ? "is-done" : ""}" type="button" data-action="ch3-phase" data-phase="${idx + 1}">
              ${lbl}
            </button>`
            )
            .join("")}
        </div>
      </section>

      <div class="inspect-card">
        <p class="inspect-title">当前重连账本（新节点 N${data.new_node.id} → 老节点 N${rw.target_id}）</p>
        <dl class="inspect-grid">
          <div><dt>被重连节点父指针</dt><dd>N${rw.old_parent_id} ⇢ 改为 N${rw.new_parent_id}</dd></div>
          <div><dt>N${rw.target_id} 累计代价变化</dt><dd>${rw.old_cost.toFixed(2)} → ${rw.new_cost.toFixed(2)} m (${rw.delta_cost.toFixed(2)}m)</dd></div>
          <div><dt>受影响后代子树节点</dt><dd>${rw.subtree_ids.map((i) => `N${i}`).join(", ")}</dd></div>
          <div><dt>子树每个后代同步减幅</dt><dd>${rw.delta_cost.toFixed(2)} m（递归传播）</dd></div>
        </dl>
      </div>`;

    const answered = state.answer !== null;
    html += `
      <section class="panel-block">
        <p class="panel-label">结构作用判断</p>
        <p class="prompt">为什么重连 <code>N53</code>（或 <code>N29</code>）之后，源码还必须递归调用 <code>propagate_cost_to_leaves</code> 更新它下面所有子孙的 <code>cost</code>？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.answer === "cosmetic" ? "is-wrong" : ""}" type="button" data-action="ch3-answer" data-value="cosmetic">只是为了画图美观，子孙节点的 cost 不影响后续任何决策</button>
          <button class="choice ${answered ? "is-correct" : ""}" type="button" data-action="ch3-answer" data-value="cascade">因为通往整棵子树的入口变短了！只有同步调低子孙的真实 cost，后续新样本靠近子孙及提取终点最佳路径时才能算准总代价</button>
        </div>
      </section>`;

    if (!answered) {
      html += `<div class="hint-row"><button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button></div>`;
    } else {
      const msg =
        "切到“案例 B（第 75 拍）”看得最直观：被重连的是上游节点 <code>N29</code>，而真正连向终点的是它的后代 <code>N32</code>！正因为 <code>-0.76 m</code> 一路传到了子树末端，终点最佳路径才当场从 <code>23.07 m</code> 降到了 <code>20.90 m</code>！";
      if (state.answer === "cascade") {
        html += state.helpUsed
          ? callout("neutral", `<strong>牵一发而惠及整棵子树。</strong>${msg}`)
          : callout("correct", `<strong>非常透彻！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>子孙的 cost 直接决定后续选父与终点路径！</strong>${msg}`);
      }
      html += whyBlock(
        "<p><code>choose_parent</code> 只管新节点自己不绕远；而早期树节点稀少时留下的历史弯路，全靠后续抽到好位置的新节点通过 <code>rewire</code> 回头替老树干“截弯取直”。</p>"
      );
      html += checkHtml(index, state);
    }

    html += hintHtml(index, state);
    html += footerHtml(index);
    dom.coachContent.innerHTML = html;
  }

  /* ---------- Chapter 4: Anytime Cost Curve & Plateaus ---------- */

  function renderChapter4(index, state) {
    dom.canvasWrap.classList.add("is-tall");
    const { ctx, width, height } = DRAW.prepareCanvas(dom.sceneCanvas);
    DRAW.drawChapter4(ctx, { x: 0, y: 0, w: width, h: height }, state);

    const ch4 = DATA.chapter4_anytime;
    const msIdx = Math.max(
      0,
      ch4.milestones.findIndex((m) => m.iter === state.milestoneIter)
    );
    const ms = ch4.milestones[msIdx];

    setScene({
      kicker: "随时可用 Anytime · 阶梯式代价演化",
      title: "上方看当前树与最佳路径，下方看 best_cost(iter) 阶梯曲线",
      caption: "点击下方曲线上的圆点或右侧阶段按钮，对比平坦平台期与阶跃下降拍。",
      legend: [
        { swatch: "swatch-opt-path", label: "当前终点最佳路径" },
        { swatch: "swatch-ball", label: "当前选中阶段 / 本拍局部重连" },
        { swatch: "swatch-ref", label: "几何最短下界 (17.10m)" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock("在同步联动的代价曲线上定位“平坦平台期”与“阶跃下降拍”，理解为什么局部重连不一定立刻降低终点最佳代价。");

    html += `
      <div class="action-row">
        <button class="button ghost small" type="button" data-action="ch4-step-ms" data-delta="-1" ${msIdx <= 0 ? "disabled" : ""}>← 上一关键阶段</button>
        <button class="button primary small" type="button" data-action="ch4-step-ms" data-delta="1" ${msIdx >= ch4.milestones.length - 1 ? "disabled" : ""}>下一关键阶段 →</button>
      </div>

      <div class="milestone-pills">
        ${ch4.milestones
          .map(
            (m) => `
          <button class="milestone-pill ${m.iter === ms.iter ? "is-active" : ""}" type="button" data-action="ch4-ms" data-iter="${m.iter}">
            ${m.title}
          </button>`
          )
          .join("")}
      </div>

      <div class="inspect-card">
        <p class="inspect-title">${ms.title}（${ms.sub}）</p>
        <dl class="inspect-grid">
          <div><dt>当前迭代拍数</dt><dd>第 ${ms.iter + 1} / 300 拍</dd></div>
          <div><dt>终点最佳路径代价</dt><dd>${ms.best_cost !== null ? `${ms.best_cost.toFixed(2)} m` : "∞（尚未连通）"}</dd></div>
          <div><dt>当前树总节点数</dt><dd>${ms.nodes.length} 个</dd></div>
          <div><dt>本拍发生重连数</dt><dd>${ms.rewired_here.length} 次</dd></div>
        </dl>
      </div>`;

    const answered = state.answer !== null;
    html += `
      <section class="panel-block">
        <p class="panel-label">平台期原因预测</p>
        <p class="prompt">看当前选中的<strong>平台期 B（第 82 拍）</strong>：左下角明明刚发生了 <code>N60 → N53</code> 的重连，为什么下方最佳路径曲线却纹丝不动停在 <code>20.90 m</code>？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.answer === "broken" ? "is-wrong" : ""}" type="button" data-action="ch4-answer" data-value="broken">因为 search_best_goal_node 忘了重新计算路径长度</button>
          <button class="choice ${answered ? "is-correct" : ""}" type="button" data-action="ch4-answer" data-value="off_trunk">因为 N53 位于左下角另一条探索支路上，不在当前通往终点的最佳父链上；只有切中最佳通路或催生更短新通道时曲线才阶跃下降</button>
        </div>
      </section>`;

    if (!answered) {
      html += `<div class="hint-row"><button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button></div>`;
    } else {
      const msg =
        "树中每条边的代价和“通往终点的当前最佳路径代价”是两件事：很多采样在碰撞弃枝、探索未知角落或改善旁支树干（为未来某次主干切换打基础），只有真正压低了终点连接节点的累计代价时，曲线才会向下一跳！";
      if (state.answer === "off_trunk") {
        html += state.helpUsed
          ? callout("neutral", `<strong>旁支改善与全局最佳路径的区别。</strong>${msg}`)
          : callout("correct", `<strong>抓住了关键区别！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>每拍都真实重算了最佳终点路径：</strong>${msg}`);
      }
      html += whyBlock(
        "<p>正确理解 <strong>Anytime</strong>：它承诺“首次打通后随时可读出合法解，且最佳代价<strong>单调不增</strong>（绝不越改越差）”，而不是承诺“每多跑一拍必然严格变短”。</p>"
      );
      html += checkHtml(index, state);
    }

    html += hintHtml(index, state);
    html += footerHtml(index);
    dom.coachContent.innerHTML = html;
  }

  /* ---------- Chapter 5: Dynamic Radius & Compute Trade-off ---------- */

  function renderChapter5(index, state) {
    dom.canvasWrap.classList.add("is-tall");
    const { ctx, width, height } = DRAW.prepareCanvas(dom.sceneCanvas);
    DRAW.drawChapter5(ctx, { x: 0, y: 0, w: width, h: height }, state);

    const runs = DATA.chapter5_radius.runs;
    const revealed = state.prediction !== null;
    const curRun = revealed
      ? runs.find((r) => r.key === state.focusKey) || runs[2]
      : runs[2];

    setScene({
      kicker: "单变量受控对照 · 邻域半径系数 connect_circle_dist",
      title: "上方看树与邻域圆大小，下方看动态收缩半径曲线 r(n)",
      caption: "固定种子 1188 与 300 次采样，只改变 connect_circle_dist。",
      legend: [
        { swatch: "swatch-ball", label: "第 140 个节点处的邻域圆示意" },
        { swatch: "swatch-opt-path", label: "300 拍最终路径" },
        { swatch: "swatch-tree", label: "搜索树" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock("先预测扩大邻域半径带来的计算开销，再对比三组参数下的动态半径曲线、碰撞检查总次数与最终路径代价。");

    if (!revealed) {
      html += `
        <section class="panel-block">
          <p class="panel-label">先预测再揭示</p>
          <p class="prompt">把 <code>connect_circle_dist</code> 从过窄的 <code>4.0</code> 增大到仓库默认的 <code>50.0</code>，路径从 <code>21.95 m</code> 优化到 <code>18.11 m</code>。为此算法付出了什么代价？</p>
          <div class="choice-row stacked">
            <button class="choice" type="button" data-action="ch5-predict" data-value="free">几乎不增加计算量，碰撞检查次数和基础 RRT 一样只有几十次</button>
            <button class="choice" type="button" data-action="ch5-predict" data-value="checks">每个新节点的邻域候选数量大增，选父与重连触发的离散边碰撞检查次数成倍飙升</button>
          </div>
        </section>
        <div class="hint-row">
          <button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button>
        </div>`;
    } else {
      const msg =
        "<code>ccd = 50.0</code> 在 300 拍内共执行了 <strong>5,820 次</strong>边碰撞检查（是 <code>ccd = 4.0</code> 1,080 次的 <strong>5.4 倍</strong>，更是第 5 课基础 RRT 首解 44 次的 <strong>132 倍</strong>！）；而动态收缩的 <code>ccd = 10.0</code> 只花一半检查量（<strong>2,996 次</strong>）就拿到了 <strong>18.55 m</strong>！";
      if (state.prediction === "checks") {
        html += state.helpUsed
          ? callout("neutral", `<strong>质量是用额外碰撞检查换来的。</strong>${msg}`)
          : callout("correct", `<strong>完全正确！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>碰撞检查次数暴涨了上百倍！</strong>${msg}`);
      }

      html += `
        <div class="preset-tabs three">
          ${runs
            .map(
              (r) => `
            <button class="preset-tab ${r.key === "ccd_4" ? "is-warn" : ""} ${state.focusKey === r.key ? "is-active" : ""}" type="button" data-action="ch5-focus" data-focus="${r.key}">
              <span class="preset-tab-title">ccd = ${r.params.connect_circle_dist.toFixed(0)}</span>
              <span class="preset-tab-sub">${r.final_cost.toFixed(2)}m · 查碰 ${r.collision_checks}</span>
            </button>`
            )
            .join("")}
        </div>

        <div class="inspect-card">
          <p class="inspect-title">${curRun.label}（${curRun.sub}）</p>
          <dl class="inspect-grid">
            <div><dt>累计线段碰撞检查</dt><dd>${curRun.collision_checks} 次</dd></div>
            <div><dt>邻域候选边评估数</dt><dd>${curRun.candidate_edges_checked} 条</dd></div>
            <div><dt>选父改优 / 老点重连</dt><dd>${curRun.parent_upgrades} 次 / ${curRun.rewire_count} 次</dd></div>
            <div><dt>300 拍最终路径代价</dt><dd>${curRun.final_cost.toFixed(2)} m</dd></div>
          </dl>
        </div>`;

      html += whyBlock(
        "<p>树刚开始只有寥寥几个点时，邻域大一点才能找着邻居；等树长到几百上千个点时，如果不按 <code>√(ln n / n)</code> 收窄半径，每进一个新节点都要和满图老节点逐条查碰撞，单步耗时就会从对数级退化成线性级。</p>"
      );
      html += deepDiveHtml(
        "再深入一点：为什么缩放因子恰好是 √(ln n / n)？",
        "在二维空间中，半径为 <code>r(n) = γ · √(ln n / n)</code> 的圆面积正比于 <code>(ln n) / n</code>。当 <code>n</code> 个节点近似均匀分布时，圆内期望落入的邻居个数恰好正比于 <code>n × (ln n / n) = ln n</code>——这正是 Karaman &amp; Frazzoli 证明二维 RRT* 保持渐近最优所需的临界缩放阶（在 d 维空间则为 <code>(ln n / n)^(1/d)</code>）。"
      );
      html += checkHtml(index, state);
    }

    html += hintHtml(index, state);
    html += footerHtml(index);
    dom.coachContent.innerHTML = html;
  }

  /* ---------- Chapter 6: RRT vs RRT* Synthesis & Full v1 Finale ---------- */

  function summaryCardHtml() {
    return `
      <section class="summary-card" aria-labelledby="summary-title">
        <p class="eyebrow">收官规则卡 · v1 全序列贯通</p>
        <h2 id="summary-title">RRT* 的四句话与六课全景</h2>
        <ol class="summary-list">
          <li><strong>首解不停，持续精修：</strong>开启 <code>search_until_max_iter = True</code> 后，先像 RRT 快速打通首解，再靠后续采样阶梯式压低路径代价（Anytime）。</li>
          <li><strong>选父算总账：</strong><code>choose_parent</code> 在邻域圆内比较 <code>cost(父) + 新边长</code> 并剔除碰撞边，拒绝盲从最近邻。</li>
          <li><strong>重连改老枝：</strong><code>rewire</code> 让周围老节点借道新节点截弯取直，并递归向整棵后代子树传播省下的代价。</li>
          <li><strong>半径控算力：</strong>动态半径 <code>√(ln n / n)</code> 平衡重连机会与碰撞检查开销；渐近最优是随采样持续逼近，而非有限步绝对最短。</li>
        </ol>
        <p class="next-lesson">
          <strong>v1 六门导学课程已全部贯通，可随时跨课对照回看：</strong><br>
          • 离散图最短路：<a class="inline-link" href="../dijkstra/index.html" data-external="true">1. Dijkstra</a> → <a class="inline-link" href="../a-star/index.html" data-external="true">2. A*</a><br>
          • 已知路径闭环跟踪：<a class="inline-link" href="../pure-pursuit/index.html" data-external="true">3. Pure Pursuit</a> → <a class="inline-link" href="../stanley/index.html" data-external="true">4. Stanley</a><br>
          • 连续空间采样规划：<a class="inline-link" href="../rrt/index.html" data-external="true">5. RRT</a> → <strong>6. RRT*（本课）</strong><br>
          • 进阶概率状态估计（M3 首课）：<a class="inline-link" href="../ekf/index.html" data-external="true">7. EKF 扩展卡尔曼滤波定位</a>
        </p>
        <div class="action-row" style="margin-top: 12px;">
          <button class="button ghost small" type="button" data-action="go-overview">回到概览</button>
        </div>
      </section>`;
  }

  function renderChapter6(index, state) {
    dom.canvasWrap.classList.remove("is-tall");
    const { ctx, width, height } = DRAW.prepareCanvas(dom.sceneCanvas);
    DRAW.drawChapter6(ctx, { x: 0, y: 0, w: width, h: height }, state);

    const groups = DATA.chapter6_comparison.seed_groups;
    const curGroup = groups.find((g) => g.key === state.seedKey) || groups[0];

    setScene({
      kicker: `RRT vs RRT* 结构总对照 · 种子 ${curGroup.seed}`,
      title:
        state.treeMode === "rrt"
          ? "基础 RRT 树：蜿蜒散射，历史绕弯永久保留"
          : state.treeMode === "rrt_star"
            ? "RRT* 优化树：从起点 S 向四周呈扇形顺直辐射"
            : "同种子双路径叠加：从蜿蜒首解收紧至近最优走廊",
      caption: "切换三个不同随机种子，验证选父与重连对大绕弯的普遍修正能力。",
      legend: [
        { swatch: "swatch-first-path", label: `基础 RRT 首解 (${curGroup.rrt.final_cost.toFixed(2)}m)` },
        { swatch: "swatch-opt-path", label: `RRT* 300拍 (${curGroup.rrts_cont.final_cost.toFixed(2)}m)` },
        { swatch: "swatch-ref", label: "几何最短下界 (17.10m)" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock("在三个不同随机种子下切换对比基础 RRT 树与 RRT* 优化树的几何形态，收束两处核心改造。");

    html += `
      <div class="preset-tabs three">
        ${groups
          .map(
            (g) => `
          <button class="preset-tab ${state.seedKey === g.key ? "is-active" : ""}" type="button" data-action="ch6-seed" data-seed="${g.key}">
            <span class="preset-tab-title">种子 ${g.seed}</span>
            <span class="preset-tab-sub">${g.rrt.final_cost.toFixed(1)}m → ${g.rrts_cont.final_cost.toFixed(1)}m</span>
          </button>`
          )
          .join("")}
      </div>

      <div class="preset-tabs three">
        <button class="preset-tab ${state.treeMode === "both" ? "is-active" : ""}" type="button" data-action="ch6-tree" data-mode="both">
          <span class="preset-tab-title">双路径叠加</span>
          <span class="preset-tab-sub">直观对比缩短量</span>
        </button>
        <button class="preset-tab is-warn ${state.treeMode === "rrt" ? "is-active" : ""}" type="button" data-action="ch6-tree" data-mode="rrt">
          <span class="preset-tab-title">只看 RRT 树</span>
          <span class="preset-tab-sub">${curGroup.rrt.iters_used} 拍散射树</span>
        </button>
        <button class="preset-tab ${state.treeMode === "rrt_star" ? "is-active" : ""}" type="button" data-action="ch6-tree" data-mode="rrt_star">
          <span class="preset-tab-title">只看 RRT* 树</span>
          <span class="preset-tab-sub">300 拍扇形辐射树</span>
        </button>
      </div>

      <div class="inspect-card">
        <p class="inspect-title">${curGroup.label} 同场对比</p>
        <dl class="inspect-grid">
          <div><dt>基础 RRT 路径 / 查碰</dt><dd>${curGroup.rrt.final_cost.toFixed(2)} m / ${curGroup.rrt.collision_checks} 次</dd></div>
          <div><dt>RRT* (300拍) 路径 / 查碰</dt><dd>${curGroup.rrts_cont.final_cost.toFixed(2)} m / ${curGroup.rrts_cont.collision_checks} 次</dd></div>
          <div><dt>路径缩短量</dt><dd>-${(curGroup.rrt.final_cost - curGroup.rrts_cont.final_cost).toFixed(2)} m</dd></div>
          <div><dt>RRT* 重连总次数</dt><dd>${curGroup.rrts_cont.rewire_count} 次</dd></div>
        </dl>
      </div>`;

    html += whyBlock(
      "<p>RRT* 不是一种新的“随机走法”，而是把第 1~2 课 Dijkstra/A* 的<strong>累计代价账本与松弛更新</strong>带进了第 5 课的连续随机采样树：需要极低算力快速探路时用 RRT，愿意多花碰撞检查预算换取顺直高质量路径时用 RRT*（继续搜索）。</p>"
    );

    html += checkHtml(index, state);

    const checkDone =
      state.checkChoice === CHAPTERS[index].check.answer || state.checkRevealed;
    if (checkDone) {
      html += summaryCardHtml();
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

    renderRuleRail(activeRuleStepForChapter(idx));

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

  /* ---------- Events ---------- */

  document.addEventListener("click", (ev) => {
    const target = ev.target.closest("[data-action]");
    if (!target) return;
    const action = target.dataset.action;
    if (action === "noop") return;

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
      if (idx === 0) state.answer = "early_stop";
      else if (idx === 1) {
        state.selectedCandId = DATA.chapter2_choose_parent.primary.chosen_parent_id;
      } else if (idx === 2) {
        state.answer = "cascade";
        state.microPhase = 3;
      } else if (idx === 3) state.answer = "off_trunk";
      else if (idx === 4) {
        state.prediction = "checks";
        state.focusKey = "ccd_50";
      }
      renderLesson();
      return;
    }

    if (action === "ch1-mode") {
      state.modeKey = target.dataset.mode;
      renderLesson();
      return;
    }
    if (action === "ch1-answer") {
      state.helpUsed = false;
      state.answer = target.dataset.value;
      renderLesson();
      return;
    }

    if (action === "ch2-pick") {
      state.helpUsed = false;
      state.selectedCandId = Number(target.dataset.cand);
      renderLesson();
      return;
    }
    if (action === "ch2-case") {
      state.caseKey = target.dataset.case;
      renderLesson();
      return;
    }

    if (action === "ch3-case") {
      state.caseKey = target.dataset.case;
      state.microPhase = 3;
      renderLesson();
      return;
    }
    if (action === "ch3-phase") {
      state.microPhase = Number(target.dataset.phase);
      renderLesson();
      return;
    }
    if (action === "ch3-answer") {
      state.helpUsed = false;
      state.answer = target.dataset.value;
      state.microPhase = 3;
      renderLesson();
      return;
    }

    if (action === "ch4-ms") {
      state.milestoneIter = Number(target.dataset.iter);
      renderLesson();
      return;
    }
    if (action === "ch4-step-ms") {
      const list = DATA.chapter4_anytime.milestones;
      const cur = Math.max(0, list.findIndex((m) => m.iter === state.milestoneIter));
      const next = Math.max(0, Math.min(list.length - 1, cur + Number(target.dataset.delta)));
      state.milestoneIter = list[next].iter;
      renderLesson();
      return;
    }
    if (action === "ch4-answer") {
      state.helpUsed = false;
      state.answer = target.dataset.value;
      renderLesson();
      return;
    }

    if (action === "ch5-predict") {
      state.helpUsed = false;
      state.prediction = target.dataset.value;
      state.focusKey = "ccd_10";
      renderLesson();
      return;
    }
    if (action === "ch5-focus") {
      state.focusKey = target.dataset.focus;
      renderLesson();
      return;
    }

    if (action === "ch6-seed") {
      state.seedKey = target.dataset.seed;
      renderLesson();
      return;
    }
    if (action === "ch6-tree") {
      state.treeMode = target.dataset.mode;
      renderLesson();
      return;
    }
  });

  // Canvas hit-testing for Chapter 2 candidate parent nodes & Chapter 4 milestone dots
  dom.sceneCanvas.addEventListener("mousemove", (ev) => {
    if (appState.mode !== "lesson") {
      dom.sceneCanvas.style.cursor = "default";
      return;
    }
    const hit = DRAW.findHitTarget(dom.sceneCanvas, ev.clientX, ev.clientY);
    dom.sceneCanvas.style.cursor = hit ? "pointer" : "default";
  });

  dom.sceneCanvas.addEventListener("click", (ev) => {
    if (appState.mode !== "lesson") return;
    const hit = DRAW.findHitTarget(dom.sceneCanvas, ev.clientX, ev.clientY);
    if (!hit) return;
    if (hit.kind === "ch2-cand" && appState.chapterIndex === 1) {
      const state = appState.chapters[1];
      state.helpUsed = false;
      state.selectedCandId = hit.id;
      renderLesson();
    } else if (hit.kind === "ch4-ms" && appState.chapterIndex === 3) {
      const state = appState.chapters[3];
      state.milestoneIter = hit.iter;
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
