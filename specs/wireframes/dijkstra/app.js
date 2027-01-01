/* Dijkstra lesson wireframe. All data is precomputed in data.js. */
(() => {
  "use strict";

  const DATA = window.DIJKSTRA_WIREFRAME;
  const DRAW = window.DijkstraDraw;
  const C = DRAW.C;
  const B = DATA.base;
  const SQRT2 = DATA.cost_model.diagonal;

  const CHAPTERS = [
    {
      short: "代价不是步数",
      title: "路径的代价不是步数",
      question: "如果一条路线步数更少，它一定更便宜吗？",
      hint: "把 A、B 两条路线的步数和总代价分别算出来，再比较。",
    },
    {
      short: "暂定距离",
      title: "暂定距离：目前已知的最便宜走法",
      question: "一个节点刚被发现时，它的距离就是最终最短距离吗？",
      hint: "先看节点的父节点和边的代价，再理解为什么这个值还叫‘暂定’。",
    },
    {
      short: "确定最小节点",
      title: "为什么能先确定最小的暂定距离",
      question: "为什么每次挑暂定距离最小的未确定节点，就能把它确定下来？",
      hint: "比较所有开放节点的 g，而不是比较它们在画布上的位置。并列时，大家都有资格。",
    },
    {
      short: "松弛",
      title: "松弛：一条更便宜的路线可能后来才出现",
      question: "开放集里一个节点的暂定距离，什么时候会被改写？",
      hint: "候选 g = 当前节点 g + 边权。候选更小，才会让已有暂定距离变小。",
    },
    {
      short: "目标何时确定",
      title: "目标进入开放集，不等于已经确定",
      question: "目标已经被发现了，什么时候才可以停止？",
      hint: "目标还只是开放集的一员；把它和其他节点的 g 放在一起比较。",
    },
    {
      short: "没有方向感",
      title: "没有方向感：搜索范围由什么决定",
      question: "只改变目标位置，Dijkstra 的搜索范围会怎样变化？",
      hint: "数一数两张图里的蓝色格子。它们来自同一张地图，只是目标不同。",
    },
  ];

  const CHECKS = [
    {
      prompt: "Dijkstra 最小化的是什么？",
      options: ["经过的节点数量", "路径上所有边的代价之和", "转弯次数"],
      answer: 1,
      explanation:
        "Dijkstra 维护从起点出发的累计代价，每一步比较候选的暂定距离；它不按步数、节点数或转弯次数选路。",
      optionFeedback: {
        0: "步数或节点数不是目标。Dijkstra 的‘最短’指的是路径上所有边权之和最小。",
        2: "本课的边权只描述移动的代价，不包含转弯次数。",
      },
    },
    {
      prompt: "节点已经进入开放集，它的暂定距离还会改变吗？",
      options: [
        "不会；进入开放集就代表最终最短距离",
        "会；在它被确定之前，更便宜的路线可以让它变小",
        "会；但只有起点能改变它",
      ],
      answer: 1,
      explanation:
        "暂定距离表示当前已知最便宜的到达方式。只要节点还没有被确定，一条更便宜的路线出现时，它就会被更新；起点已经确定，不再改变。",
      optionFeedback: {
        0: "进入开放集不等于最终确定。开放集里的值以后可能被更便宜的路线改小。",
        2: "起点已经确定，不能改变；能改变的是尚未确定的节点。",
      },
    },
    {
      prompt: "三个未确定节点并列具有最小暂定距离，应该怎么办？",
      options: [
        "必须同时确定三个",
        "任选其中一个都满足 Dijkstra 的选择条件",
        "只能选编号最小的那个，否则结果会错",
      ],
      answer: 1,
      explanation:
        "最小值条件并不要求最小值唯一。并列时，任选一个最小节点都不会破坏正确性；先取哪个由实现约定（稳定顺序）决定。",
      optionFeedback: {
        0: "确定仍然是一次一个节点。并列只表示它们都满足条件。",
        2: "坐标或编号没有数学优先级；任一并列最小节点都可以。",
      },
    },
    {
      prompt: "节点已有暂定距离 3，经过当前节点的新候选路线代价是 4。应该怎样？",
      options: ["用 4 覆盖 3", "保留较小的 3", "把节点从开放集删除"],
      answer: 1,
      explanation:
        "松弛只在候选代价更小时会让暂定距离变小。4 比 3 大，说明新路线没有带来更便宜的到达方式，保留 3。",
      optionFeedback: {
        0: "覆盖成 4 会丢掉当前已知更便宜的路线。",
        2: "删除开放集中的节点会让它以后无法被处理；松弛只是比较并决定是否更新。",
      },
    },
    {
      prompt: "什么时候可以确定目标的暂定距离就是最终最短距离？",
      options: [
        "目标第一次进入开放集时",
        "目标成为开放集中最小的暂定距离并被选择时",
        "所有节点都处理完之后",
      ],
      answer: 1,
      explanation:
        "目标进入开放集只是有了一条候选路线；当它成为最小的暂定距离节点时，才能使用第 3 章的论证确定它。确定为最短后就可以立即停止，不必处理所有节点。",
      optionFeedback: {
        0: "目标第一次被发现时只是进入开放集；本课中它当时还有更小的未确定节点。",
        2: "不需要等所有节点处理完。目标成为最小暂定距离时就可以停止；否则会浪费计算。",
      },
    },
    {
      prompt: "Dijkstra 选择下一个确定节点时，主要依据是什么？",
      options: ["到目标的直线距离", "从起点出发的暂定距离 g", "目标在当前画布的哪一侧"],
      answer: 1,
      explanation:
        "Dijkstra 不使用启发式；它只按暂定距离从小到大选择。到目标的距离不会影响下一步选择。",
      optionFeedback: {
        0: "使用到目标的估计距离是 A* 的 h 会做的事，不是 Dijkstra。",
        2: "画布上的位置不参与计算。",
      },
    },
  ];

  const RULE_STEP_LABELS = [
    "选出 g 最小的未确定节点",
    "确定它，并松弛邻居",
    "目标被确定时停止",
  ];
  const RULE_ACTIVE = [null, null, 0, 1, 2, null];

  const baseObstacles = B.obstacles;
  const actualNext = B.min_cells_after_start[0];
  const targetAtDiscovery = B.after_4_2.open.find((item) => sameCell(item.cell, B.goal));
  const targetAtSelection = B.target_selection;
  const lowerThanTarget = B.after_4_2.open
    .filter((item) => item.g < targetAtDiscovery.g - 1e-9)
    .sort((a, b) => a.g - b.g || a.cell[0] - b.cell[0] || a.cell[1] - b.cell[1]);

  const chapterStates = new Map();
  let currentChapter = null;
  let mode = "overview";
  let hitLayout = null;

  function el(id) {
    return document.getElementById(id);
  }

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

  function fmt(value) {
    return Number(value).toFixed(3);
  }

  function cellKey(cell) {
    return `${cell[0]},${cell[1]}`;
  }

  function cellText(cell) {
    return `(${cell[0]}, ${cell[1]})`;
  }

  function sameCell(a, b) {
    return Boolean(a && b && a[0] === b[0] && a[1] === b[1]);
  }

  function includesCell(list, cell) {
    return (list || []).some((item) => sameCell(item, cell));
  }

  function parseCell(text) {
    return text.split(",").map(Number);
  }

  function sortOpen(items) {
    return items
      .slice()
      .sort((a, b) => a.g - b.g || a.cell[0] - b.cell[0] || a.cell[1] - b.cell[1]);
  }

  function pathText(path) {
    return path.map(cellText).join(" → ");
  }

  function newCheck() {
    return { choice: null, revealed: false };
  }

  function initialState(index) {
    const base = { hintOpen: false, check: newCheck() };
    switch (index) {
      case 0:
        return Object.assign(base, {
          seenA: false,
          seenB: false,
          activeRoute: null,
          compareChoice: null,
          helpUsed: false,
        });
      case 1:
        return Object.assign(base, {
          started: false,
          inspected: null,
          canvasMessage: "",
        });
      case 2:
        return Object.assign(base, {
          chosen: null,
          valid: false,
          canvasMessage: "",
          helpUsed: false,
        });
      case 3:
        return Object.assign(base, {
          scene: "base",
          checked: { "0,2": false, "1,3": false },
          bChoice: null,
          canvasMessage: "",
          helpUsed: false,
        });
      case 4:
        return Object.assign(base, {
          stopChoice: null,
          advanced: false,
          pathShown: false,
          helpUsed: false,
        });
      case 5:
        return Object.assign(base, { prediction: null, helpUsed: false });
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

  /* ---------- navigation and common HTML ---------- */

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

  function messageHtml(text) {
    return text ? callout("neutral", text) : "";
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
        feedback = callout(
          "wrong",
          `<strong>再想想。</strong>${check.optionFeedback[selected]}`
        );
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
      .map(
        (item) =>
          `<span class="legend-item"><i class="legend-swatch ${item.swatch}"></i>${item.label}</span>`
      )
      .join("");
  }

  function setScene(meta) {
    dom.canvasKicker.textContent = meta.kicker;
    dom.canvasTitle.textContent = meta.title;
    dom.canvasCaption.textContent = meta.caption;
    dom.legend.innerHTML = legendHtml(meta.legend);
  }

  function ruleRailHtml(index) {
    const active = RULE_ACTIVE[index];
    const steps = RULE_STEP_LABELS.map((label, stepIndex) => {
      const isActive = active === stepIndex;
      return `
        <span class="rule-step ${isActive ? "is-active" : ""}" ${isActive ? 'aria-current="step"' : ""}>
          <span class="rule-step-number">${stepIndex + 1}</span>${label}
        </span>`;
    }).join("");
    return `<span class="rule-rail-title">算法主循环</span>${steps}`;
  }

  /* ---------- chapter 1: cost is not step count ---------- */

  function routeCard(route) {
    const isA = route === "A";
    return `
      <div class="route-card route-${route.toLowerCase()}">
        <p class="route-card-title">路线 ${route}</p>
        <p class="route-card-formula">${
          isA ? "3 步；3 × √2 ≈ 4.243" : "4 步；4 × 1.000 = 4.000"
        }</p>
      </div>`;
  }

  function renderCost(index, state) {
    const { ctx, width, height } = DRAW.prepareCanvas(dom.sceneCanvas);
    DRAW.drawRouteExample(ctx, { x: 0, y: 0, w: width, h: height }, state.activeRoute);
    hitLayout = null;

    setScene({
      kicker: "小例子",
      title: "两条候选路线",
      caption: "同一个起点与目标，只比较路线 A、B。直边代价 1，对角代价 √2。",
      legend: [
        { swatch: "swatch-route-a", label: "路线 A" },
        { swatch: "swatch-route-b", label: "路线 B" },
        { swatch: "swatch-start", label: "S 起点" },
        { swatch: "swatch-goal", label: "G 目标" },
      ],
    });

    const bothSeen = state.seenA && state.seenB;
    let html = questionHtml(index);
    html += purposeBlock(
      "比较两条候选路线的步数与总代价，检查“步数更少”是否一定等于“代价更小”。"
    );
    html += `<p class="prompt">点击路线 A 或 B，查看它的步数和总代价。这里只比较这两条候选路线。</p>`;
    html += `
      <div class="route-buttons">
        <button class="route-choice route-a ${state.activeRoute === "A" ? "is-active" : ""} ${state.seenA ? "is-seen" : ""}" type="button" data-action="route" data-route="A" aria-pressed="${state.activeRoute === "A"}">路线 A</button>
        <button class="route-choice route-b ${state.activeRoute === "B" ? "is-active" : ""} ${state.seenB ? "is-seen" : ""}" type="button" data-action="route" data-route="B" aria-pressed="${state.activeRoute === "B"}">路线 B</button>
      </div>`;
    if (state.seenA) html += `<div class="route-detail">${routeCard("A")}</div>`;
    if (state.seenB) html += `<div class="route-detail">${routeCard("B")}</div>`;

    if (!bothSeen) {
      html += `<p class="muted-note">两条路线都看过以后，再来判断。</p>`;
    } else {
      const aClass =
        state.compareChoice === "A" || state.compareChoice === "B" ? "is-correct" : "";
      const bClass = state.compareChoice === "B" ? "is-wrong" : "";
      html += `
        <section class="panel-block">
          <p class="panel-label">比较</p>
          <p class="prompt">哪条路线步数更少，但总代价更大？</p>
          <div class="choice-row">
            <button class="choice ${aClass}" type="button" data-action="compare-route" data-route="A">路线 A</button>
            <button class="choice ${bClass}" type="button" data-action="compare-route" data-route="B">路线 B</button>
          </div>
        </section>`;
      if (state.compareChoice === null) {
        html += `<div class="hint-row"><button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button></div>`;
      }

      if (state.compareChoice === "A") {
        html += state.helpUsed
          ? callout(
              "neutral",
              "<strong>符合条件的是 A。</strong>A 有 3 步，比 B 的 4 步少，但 A 每步都是对角线：3 × √2 ≈ 4.243；B 每步都是直边：4 × 1.000 = 4.000。步数更少，代价反而更大。"
            )
          : callout(
              "correct",
              "<strong>对。</strong>A 有 3 步，比 B 的 4 步少，但 A 每步都是对角线：3 × √2 ≈ 4.243；B 每步都是直边：4 × 1.000 = 4.000。步数更少，代价反而更大。"
            );
      } else if (state.compareChoice === "B") {
        html += callout(
          "wrong",
          "<strong>再比较一次。</strong>题目问的是“步数更少、代价更大”。A 有 3 步、代价 4.243；B 有 4 步、代价 4.000，所以符合条件的是 A。"
        );
      }

      if (state.compareChoice !== null) {
        html += whyBlock(
          "<p>Dijkstra 比较的是路径上所有边权的总和，不是经过的节点数。所以先确定每一步的代价，再讨论哪条路最短。</p>"
        );
      }
    }

    html += hintHtml(index, state);
    if (state.compareChoice !== null) html += checkHtml(index, state);
    html += footerHtml(index);
    dom.coachContent.innerHTML = html;
  }

  /* ---------- chapter 2: tentative distances ---------- */

  function renderTentative(index, state) {
    const snapshot = B.after_start;
    const open = sortOpen(snapshot.open);
    let layout;
    const { ctx, width, height } = DRAW.prepareCanvas(dom.sceneCanvas);

    if (!state.started) {
      layout = DRAW.drawBaseMap(ctx, { x: 0, y: 0, w: width, h: height }, {
        cols: B.cols,
        rows: B.rows,
        start: B.start,
        goal: B.goal,
        obstacles: baseObstacles,
      });
      setScene({
        kicker: "基础地图",
        title: "起点和它的邻居",
        caption: "7 × 5 栅格，8 邻域；深色格子是墙。",
        legend: [
          { swatch: "swatch-start", label: "S 起点" },
          { swatch: "swatch-goal", label: "G 目标" },
          { swatch: "swatch-obstacle", label: "障碍" },
        ],
      });
    } else {
      const rings = state.inspected
        ? [{ cell: state.inspected, color: "#2563eb", dash: [6, 4], width: 2.6 }]
        : [];
      layout = DRAW.drawBaseMap(ctx, { x: 0, y: 0, w: width, h: height }, {
        cols: B.cols,
        rows: B.rows,
        start: B.start,
        goal: B.goal,
        obstacles: baseObstacles,
        settled: snapshot.settled,
        open: snapshot.open,
        rings,
        showSettledG: true,
        showOpenG: true,
      });
      setScene({
        kicker: "基础地图",
        title: "第一批暂定距离",
        caption: "起点已确定（g=0）。邻居的 g = 0 + 这条边的代价。",
        legend: [
          { swatch: "swatch-settled", label: "已确定" },
          { swatch: "swatch-open", label: "开放集：暂定 g" },
          { swatch: "swatch-obstacle", label: "障碍" },
          { swatch: "swatch-start", label: "S 起点" },
          { swatch: "swatch-goal", label: "G 目标" },
        ],
      });
    }
    hitLayout = layout;

    let html = questionHtml(index);
    html += purposeBlock(
      "把起点确定下来，看算法怎样给邻居记账，并理解这些数字为什么叫“暂定距离”。"
    );

    if (!state.started) {
      html += `<p class="prompt">先点击按钮，确定起点 (1, 1)，让它把可走邻居加入开放集。</p>`;
      html += `<div class="action-row"><button class="button primary" type="button" data-action="settle-start">确定起点（g = 0）</button></div>`;
      html += messageHtml(state.canvasMessage);
    } else {
      html += callout(
        "neutral",
        "起点 (1, 1) 已被确定，<code>g = 0.000</code>。它的 6 个可走邻居进入开放集，暂定距离只有 <code>1.000</code> 和 <code>1.414</code> 两种。"
      );
      html += `<p class="prompt">点击任意一个开放节点，查看它的暂定距离、父节点和来源。</p>`;
      html += `<div class="node-chip-grid">${open
        .map(
          (item) => `
          <button class="node-chip ${sameCell(state.inspected, item.cell) ? "is-active" : ""}" type="button" data-action="inspect" data-cell="${cellKey(item.cell)}">
            <span class="chip-cell">${cellText(item.cell)}</span>
            <span class="chip-value">${fmt(item.g)}</span>
          </button>`
        )
        .join("")}</div>`;

      if (state.inspected) {
        const item = snapshot.open.find((entry) => sameCell(entry.cell, state.inspected));
        if (item) {
          const isDiagonal = Math.abs(item.g - SQRT2) < 1e-6;
          const formula = isDiagonal
            ? "g = 0 + √2 ≈ 1.414"
            : "g = 0 + 1.000 = 1.000";
          html += `
            <div class="inspect-card">
              <p class="inspect-title">查看节点 ${cellText(item.cell)}</p>
              <dl class="inspect-grid">
                <div><dt>暂定距离 g</dt><dd>${fmt(item.g)}</dd></div>
                <div><dt>父节点</dt><dd>${cellText(item.parent)}</dd></div>
                <div><dt>怎么来的</dt><dd>${formula}</dd></div>
                <div><dt>状态</dt><dd>开放集（未确定）</dd></div>
              </dl>
            </div>`;
          html += whyBlock(
            "<p>这些邻居都已经进入开放集，但还没有被确定。它们的 <code>g</code> 是当前记录的某条真实路线的代价，不是猜测；如果稍后发现更便宜的路线，<code>g</code> 会被改小。</p><p>起点则已经确定：<code>g = 0</code>，之后不会再变。</p>"
          );
        }
      }

      html += messageHtml(state.canvasMessage);
    }

    html += hintHtml(index, state);
    if (state.started && state.inspected) html += checkHtml(index, state);
    html += footerHtml(index);
    dom.coachContent.innerHTML = html;
  }

  /* ---------- chapter 3: choose the minimum ---------- */

  function renderPickMin(index, state) {
    const snapshot = B.after_start;
    const open = sortOpen(snapshot.open);
    const minCells = B.min_cells_after_start;
    const { ctx, width, height } = DRAW.prepareCanvas(dom.sceneCanvas);

    let rings = [];
    if (state.valid) {
      rings = minCells.map((cell) => ({
        cell,
        color: "#0f766e",
        dash: [5, 4],
        width: 2.2,
      }));
    } else if (state.chosen) {
      rings = [{ cell: state.chosen, color: C.invalid, width: 3 }];
    }

    hitLayout = DRAW.drawBaseMap(ctx, { x: 0, y: 0, w: width, h: height }, {
      cols: B.cols,
      rows: B.rows,
      start: B.start,
      goal: B.goal,
      obstacles: baseObstacles,
      settled: snapshot.settled,
      open: snapshot.open,
      rings,
      current: state.valid ? actualNext : null,
      showSettledG: true,
      showOpenG: true,
    });

    setScene({
      kicker: "开放集",
      title: "哪一个可以被确定？",
      caption: "比较开放集里所有节点的暂定距离。最小值可能并列。",
      legend: [
        { swatch: "swatch-settled", label: "已确定" },
        { swatch: "swatch-open", label: "开放集：暂定 g" },
        { swatch: "swatch-current", label: "当前节点" },
        { swatch: "swatch-valid", label: "并列最小" },
        { swatch: "swatch-goal", label: "G 目标" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock(
      "先从开放集里找出有资格被确定的节点，再理解为什么这个选择是安全的。"
    );
    html += `<p class="prompt">点击一个满足规则、当前可以被确定的节点。</p>`;

    if (!state.valid) {
      html += `<div class="node-chip-grid">${open
        .map(
          (item) => `
          <button class="node-chip ${sameCell(state.chosen, item.cell) ? "is-active" : ""}" type="button" data-action="pick-cell" data-cell="${cellKey(item.cell)}">
            <span class="chip-cell">${cellText(item.cell)}</span>
            <span class="chip-value">${fmt(item.g)}</span>
          </button>`
        )
        .join("")}</div>`;
      html += `<div class="hint-row"><button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button></div>`;
    }

    if (state.chosen && !state.valid) {
      const chosenItem = snapshot.open.find((item) => sameCell(item.cell, state.chosen));
      html += callout(
        "wrong",
        `<strong>还不是最小。</strong>节点 ${cellText(state.chosen)} 的暂定距离是 <code>${fmt(chosenItem.g)}</code>。当前开放集中还有 <code>g = 1.000</code> 的节点，先比较它们。`
      );
    }

    if (state.valid) {
      const chosenText = cellText(state.chosen);
      const tieText = minCells.map(cellText).join("、");
      html += state.helpUsed
        ? callout(
            "neutral",
            `<strong>并列最小的是 ${tieText}。</strong>它们的 <code>g</code> 都是 1.000，都满足 Dijkstra 的选择条件。本实现按固定顺序先取 ${cellText(actualNext)}。`
          )
        : callout(
            "correct",
            `<strong>对。</strong>${chosenText} 的 <code>g = 1.000</code>，是当前最小值。${tieText} 三个节点并列最小，都满足 Dijkstra 的选择条件。<br>本实现按固定顺序先取 ${cellText(actualNext)}；你选的节点同样合法。`
          );
      html += whyBlock(
        "<p>如果最小节点 <code>v</code> 还能更短，那条更短的路线不可能全部由已确定节点组成，它一定先碰到一个尚未确定的节点：要么这个节点在 <code>v</code> 之前，暂定距离比 <code>v</code> 小；要么它就是 <code>v</code>，那么 <code>v</code> 的前驱早该把它改小。两种情况都矛盾。</p>"
      );
      html += deepDiveHtml(
        "再深入一点：把矛盾写清楚",
        "设 <code>v</code> 是暂定距离最小的未确定节点，<code>d(v)</code> 是它的暂定距离。假设存在另一条从起点到 <code>v</code> 的路线，总代价小于 <code>d(v)</code>。沿这条路线取第一个尚未确定的节点 <code>u</code>：如果 <code>u = v</code>，那么它的前驱已经确定并松弛过，早就应把 <code>d(v)</code> 改小，矛盾；如果 <code>u</code> 在 <code>v</code> 之前，由于边权非负，<code>d(u)</code> 不超过到 <code>u</code> 的路径代价，也不超过整条路线代价，因此 <code>d(u) &lt; d(v)</code>，与 <code>v</code> 的最小性矛盾。若存在负权边，‘前缀代价不超过整条路线代价’不再成立，这个论证就会失效。"
      );
    }

    html += messageHtml(state.canvasMessage);
    html += hintHtml(index, state);
    if (state.valid) html += checkHtml(index, state);
    html += footerHtml(index);
    dom.coachContent.innerHTML = html;
  }

  /* ---------- chapter 4: relaxation ---------- */

  function relaxFact(key) {
    return B.relax_after_1_2.neighbors.find((item) => cellKey(item.cell) === key);
  }

  function renderRelax(index, state) {
    let html = questionHtml(index);

    if (state.scene === "base") {
      const snapshot = B.after_1_2;
      const facts = B.relax_after_1_2.neighbors;
      const checkedCount = facts.filter((item) => state.checked[cellKey(item.cell)]).length;
      const bothChecked = checkedCount === facts.length;
      const rings = facts.map((fact) => ({
        cell: fact.cell,
        color: state.checked[cellKey(fact.cell)] ? C.good : C.candidate,
        dash: [6, 4],
        width: 2.4,
      }));
      const { ctx, width, height } = DRAW.prepareCanvas(dom.sceneCanvas);

      hitLayout = DRAW.drawBaseMap(ctx, { x: 0, y: 0, w: width, h: height }, {
        cols: B.cols,
        rows: B.rows,
        start: B.start,
        goal: B.goal,
        obstacles: baseObstacles,
        settled: snapshot.settled,
        open: snapshot.open,
        rings,
        current: B.relax_after_1_2.current,
        showSettledG: true,
        showOpenG: true,
      });

      setScene({
        kicker: "基础地图",
        title: "处理 (1, 2)：松弛两个邻居",
        caption: "当前节点 (1, 2) 已确定，g=1.000。比较候选 g 与已有 g。",
        legend: [
          { swatch: "swatch-settled", label: "已确定" },
          { swatch: "swatch-open", label: "开放集：暂定 g" },
          { swatch: "swatch-current", label: "当前节点" },
          { swatch: "swatch-candidate", label: "待比较/已比较" },
          { swatch: "swatch-goal", label: "G 目标" },
        ],
      });

      html += purposeBlock(
        "把当前节点 (1, 2) 的 g 分别加到两个邻居的候选 g 上，比较候选与已有值。"
      );
      html += `<p class="prompt">点击 (0, 2) 或 (1, 3)，查看候选 g 与已有暂定距离的比较。</p>`;
      html += `<div class="neighbor-buttons">${facts
        .map((fact) => {
          const checked = state.checked[cellKey(fact.cell)];
          return `
            <button class="neighbor-button ${checked ? "is-checked" : ""}" type="button" data-action="check-neighbor" data-neighbor="${cellKey(fact.cell)}">
              <span class="neighbor-cell">${cellText(fact.cell)}</span>
              <span class="neighbor-status">${checked ? "已检查" : "查看比较"}</span>
            </button>`;
        })
        .join("")}</div>`;

      if (facts.some((fact) => state.checked[cellKey(fact.cell)])) {
        html += `<div class="route-detail">${facts
          .filter((fact) => state.checked[cellKey(fact.cell)])
          .map((fact) => {
            const keep = fact.action === "keep";
            const detail = keep
              ? `候选 2.000；已有 <code>${fmt(fact.existing)}</code>（从起点斜走而来）。<br>2.000 &gt; ${fmt(fact.existing)} → <strong>保留 ${fmt(fact.existing)}</strong>。`
              : `候选 2.000；它原来没有记录 → <strong>加入开放集</strong>，暂定距离 2.000，父节点 ${cellText(B.relax_after_1_2.current)}。`;
            return `
              <div class="route-card ${keep ? "" : "route-a"}">
                <p class="route-card-title">节点 ${cellText(fact.cell)}</p>
                <p class="route-card-formula">候选 g = 当前 g(1.000) + 边权(1.000) = 2.000</p>
                <p class="muted-note">${detail}</p>
              </div>`;
          })
          .join("")}</div>`;
      }

      if (bothChecked) {
        html += callout(
          "neutral",
          "<strong>松弛规则：</strong>没有记录，就加入；已有记录时，候选更小才替换，候选更大就保留。"
        );
        html += whyBlock(
          "<p>松弛就是一直维护“<code>g</code> 表示目前已知最便宜的到达方式”这件事。开放集里的节点还没有被确定，所以它的记录应该随着更好的路线出现而变好。</p>"
        );
        html += `<div class="action-row"><button class="button primary" type="button" data-action="to-mini">再看一个会改小已有记录的更新 →</button></div>`;
      }

      html += messageHtml(state.canvasMessage);
      html += hintHtml(index, state);
      html += footerHtml(index);
      dom.coachContent.innerHTML = html;
      return;
    }

    const answered = state.bChoice !== null;
    const { ctx, width, height } = DRAW.prepareCanvas(dom.sceneCanvas);
    DRAW.drawMiniGraph(ctx, { x: 0, y: 0, w: width, h: height }, { answered });
    hitLayout = null;

    setScene({
      kicker: "先预测再揭示",
      title: "另一张小图：B 会更新吗？",
      caption: "S 已确定，A 的 g=1.000；经过 A 到 B 的候选代价是 1.000 + 2.000 = 3.000。",
      legend: [
        { swatch: "swatch-settled", label: "已确定" },
        { swatch: "swatch-open", label: "开放集" },
        { swatch: "swatch-current", label: "当前节点" },
        { swatch: "swatch-candidate-edge", label: "候选边" },
        { swatch: "swatch-parent-edge", label: "新父边" },
      ],
    });

    html += purposeBlock(
      "看一次已有记录被改小：一个已经在开放集里的节点，被更便宜的路线追上时会发生什么。"
    );
    html += callout(
      "neutral",
      "S 已确定。<code>g(A)=1.000</code>，<code>g(B)=4.000</code>（当前父节点是 S）。现在处理 A：经过 A 到 B 的候选代价是 <code>1.000 + 2.000 = 3.000</code>。"
    );
    html += `<p class="prompt">已有暂定距离是 4.000，候选新路线代价是 3.000。B 应该怎样？</p>`;
    html += `
      <div class="choice-row">
        <button class="choice ${state.bChoice === "keep" ? "is-wrong" : ""}" type="button" data-action="mini-choice" data-value="keep">保留 B = 4.000</button>
        <button class="choice ${answered ? "is-correct" : ""}" type="button" data-action="mini-choice" data-value="update">把 B 更新为 3.000</button>
      </div>`;
    if (!answered) {
      html += `<div class="hint-row"><button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button></div>`;
    }

    if (answered) {
      if (state.bChoice === "update") {
        html += state.helpUsed
          ? callout(
              "neutral",
              "<strong>B 会更新为 3.000。</strong><code>3.000 &lt; 4.000</code>，所以 B 的暂定距离下降，父节点从 S 改为 A。"
            )
          : callout(
              "correct",
              "<strong>对。</strong><code>3.000 &lt; 4.000</code>，所以 B 的暂定距离更新为 3.000，父节点从 S 改为 A。"
            );
      } else {
        html += callout(
          "wrong",
          "<strong>再比较一下。</strong><code>3.000 &lt; 4.000</code>。保留 4.000 会忽略更便宜的 A→B 路线；B 应该更新为 3.000，父节点改为 A。"
        );
      }
      html += whyBlock(
        "<p>开放集里的节点还没有被确定。新路线 <code>S → A → B</code> 的总代价更小，所以它的暂定距离可以下降，父节点也要随之更新。</p>"
      );
      html += `<div class="action-row"><button class="button ghost small" type="button" data-action="back-to-base">← 回看基础地图</button></div>`;
      html += checkHtml(index, state);
    }

    html += hintHtml(index, state);
    html += footerHtml(index);
    dom.coachContent.innerHTML = html;
  }

  /* ---------- chapter 5: target discovered vs settled ---------- */

  function renderGoal(index, state) {
    const { ctx, width, height } = DRAW.prepareCanvas(dom.sceneCanvas);
    let meta;

    if (!state.advanced) {
      const snapshot = B.after_4_2;
      const rings = state.stopChoice
        ? lowerThanTarget.map((item) => ({
            cell: item.cell,
            color: C.candidate,
            dash: [6, 4],
            width: 2.2,
          }))
        : [];
      hitLayout = null;
      DRAW.drawBaseMap(ctx, { x: 0, y: 0, w: width, h: height }, {
        cols: B.cols,
        rows: B.rows,
        start: B.start,
        goal: B.goal,
        obstacles: baseObstacles,
        settled: snapshot.settled,
        open: snapshot.open,
        rings,
        showOpenG: true,
      });
      meta = {
        kicker: "关键状态",
        title: "目标进入开放集",
        caption: "已有 18 个节点被确定；目标刚刚被发现，暂定距离为 5.657。",
        legend: [
          { swatch: "swatch-settled", label: "已确定" },
          { swatch: "swatch-open", label: "开放集：暂定 g" },
          { swatch: "swatch-goal", label: "G 目标" },
          { swatch: "swatch-obstacle", label: "障碍" },
        ],
      };
    } else if (!state.pathShown) {
      const settled = targetAtSelection.settled_before.map((cell) => ({ cell }));
      settled.push({ cell: B.goal });
      const openAfterSettling = targetAtSelection.open.filter(
        (item) => !sameCell(item.cell, B.goal)
      );
      hitLayout = null;
      DRAW.drawBaseMap(ctx, { x: 0, y: 0, w: width, h: height }, {
        cols: B.cols,
        rows: B.rows,
        start: B.start,
        goal: B.goal,
        obstacles: baseObstacles,
        settled,
        open: openAfterSettling,
        current: B.goal,
        labels: [{ cell: B.goal, text: "5.657", color: C.settledText }],
        showOpenG: true,
      });
      meta = {
        kicker: "关键状态",
        title: "目标成为最小的暂定距离",
        caption: "第 27 次选择：取出目标并确定；其余开放节点的 g 都不小于 5.657。",
        legend: [
          { swatch: "swatch-settled", label: "已确定" },
          { swatch: "swatch-open", label: "开放集：暂定 g" },
          { swatch: "swatch-current", label: "当前节点" },
          { swatch: "swatch-goal", label: "G 目标" },
        ],
      };
    } else {
      const settled = targetAtSelection.settled_before.map((cell) => ({ cell }));
      settled.push({ cell: B.goal });
      hitLayout = null;
      DRAW.drawBaseMap(ctx, { x: 0, y: 0, w: width, h: height }, {
        cols: B.cols,
        rows: B.rows,
        start: B.start,
        goal: B.goal,
        obstacles: baseObstacles,
        settled,
        path: B.path,
      });
      meta = {
        kicker: "完成",
        title: "沿父节点还原最短路径",
        caption: "从目标回溯，再反向读出路径。总代价为 4√2 ≈ 5.657。",
        legend: [
          { swatch: "swatch-settled", label: "已确定" },
          { swatch: "swatch-path", label: "最短路径" },
          { swatch: "swatch-goal", label: "G 目标" },
          { swatch: "swatch-obstacle", label: "障碍" },
        ],
      };
    }
    setScene(meta);

    let html = questionHtml(index);
    html += purposeBlock(
      "判断“目标进入开放集”是否已经足够停止；理解目标什么时候才算被确定，并还原路径。"
    );

    if (state.stopChoice === null) {
      html += `<p class="prompt">目标已经在开放集中，暂定距离是 5.657。看画布上的开放集，现在可以停止吗？</p>`;
      html += `
        <div class="choice-row three">
          <button class="choice" type="button" data-action="stop-choice" data-value="stop">可以停止，目标已经有一条候选路径</button>
          <button class="choice" type="button" data-action="stop-choice" data-value="continue">不可以，还有暂定距离更小的未确定节点</button>
        </div>`;
      html += `<div class="hint-row"><button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button></div>`;
      html += hintHtml(index, state);
      html += footerHtml(index);
      dom.coachContent.innerHTML = html;
      return;
    }

    if (!state.advanced) {
      if (state.stopChoice === "continue") {
        html += state.helpUsed
          ? callout(
              "neutral",
              "<strong>不能停。</strong>目标还只是“被发现”。此时开放集中有 6 个节点的 g 小于 5.657；它们必须先被处理，目标才可能成为最小。"
            )
          : callout(
              "correct",
              "<strong>对。</strong>目标还只是“被发现”。此时开放集中有 6 个节点的 g 小于 5.657；它们必须先被处理，目标才可能成为最小。"
            );
      } else {
        html += callout(
          "wrong",
          "<strong>还不能停。</strong>目标进入开放集只说明它有一条候选路线。此刻仍有暂定距离更小的未确定节点；如果现在停，就不能保证 5.657 是最短距离。"
        );
      }
      html += `<p class="muted-note">比目标更小的开放节点：${lowerThanTarget
        .map((item) => `${cellText(item.cell)} ${fmt(item.g)}`)
        .join("、")}。</p>`;
      html += whyBlock(
        "<p>目标被加入开放集，只表示它进入了一个候选集合。只有当它成为所有未确定节点里暂定距离最小的那个，才能使用第 3 章的论证：没有更便宜的路线还能改写它。</p>"
      );
      html += `<div class="action-row"><button class="button primary" type="button" data-action="advance-target">继续到目标被确定 →</button></div>`;
    } else if (!state.pathShown) {
      html += callout(
        "correct",
        "<strong>目标被确定了。</strong>第 27 次选择取出目标，此时它的 <code>g = 5.657</code> 是开放集中的最小值，所以这就是最终最短距离。"
      );
      html += whyBlock(
        "<p>第 3 章说：最小的未确定节点可以确定。现在这条规则落在目标身上：开放集中其他节点的 <code>g</code> 都不小于 5.657，因此没有更便宜的路径还能改写目标。</p>"
      );
      html += `<div class="action-row"><button class="button primary" type="button" data-action="show-path">沿父节点回溯路径</button></div>`;
    } else {
      html += callout(
        "neutral",
        `<strong>路径：</strong>${pathText(B.path)}<br>从目标回溯的父节点链：${B.path
          .slice()
          .reverse()
          .map(cellText)
          .join(" ← ")}。<br>总代价 = 4√2 ≈ 5.657。`
      );
      html += whyBlock(
        "<p>父节点记录当前这条已知最便宜路线的前驱。当暂定距离被更便宜的路线更新时，父节点也会一起更新；所以最终沿父节点回溯，就得到产生最短距离的路径。</p>"
      );
      html += checkHtml(index, state);
    }

    html += hintHtml(index, state);
    html += footerHtml(index);
    dom.coachContent.innerHTML = html;
  }

  /* ---------- chapter 6: search shape and summary ---------- */

  function summaryHtml() {
    return `
      <section class="summary-card" aria-labelledby="summary-title">
        <p class="eyebrow">规则卡</p>
        <h2 id="summary-title">Dijkstra 的三句话</h2>
        <ol class="summary-list">
          <li>起点距离为 0；每次从开放集取出暂定距离最小的节点并确定它。</li>
          <li>用确定节点去松弛邻居：候选更小才更新 <code>g</code>，父节点随之改变。</li>
          <li>目标被取出时就是最终最短；沿父节点回溯得到路径。前提是边权非负。</li>
        </ol>
        <div class="next-lesson">
          <strong>下一步：A*。</strong>A* 会在 <code>g</code> 之外加入 <code>h</code>（到目标的估计代价），让搜索倾向于目标方向。
        </div>
        <div class="action-row" style="margin-top: 12px;">
          <button class="button ghost small" type="button" data-action="go-overview">回到概览</button>
        </div>
      </section>`;
  }

  function renderShape(index, state) {
    const answered = state.prediction !== null;
    const { ctx, width, height } = DRAW.prepareCanvas(dom.sceneCanvas);
    DRAW.drawComparison(ctx, { x: 0, y: 0, w: width, h: height }, { showCounts: answered });
    hitLayout = null;

    setScene({
      kicker: "对照",
      title: "只改变目标位置",
      caption: "同一张地图、同一个起点和障碍，只把目标从 (2, 0) 换到 (5, 3)。",
      legend: [
        { swatch: "swatch-settled", label: "已确定（搜索足迹）" },
        { swatch: "swatch-path", label: "最短路径" },
        { swatch: "swatch-obstacle", label: "障碍" },
        { swatch: "swatch-start", label: "S 起点" },
        { swatch: "swatch-goal", label: "G 目标" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock(
      "只改变目标位置，观察搜索足迹；判断 Dijkstra 有没有使用“目标在哪个方向”这种信息。"
    );
    html += `<p class="prompt">两个图的起点、障碍和边权完全相同，只改了目标。哪个目标会让算法确定更多节点？</p>`;
    html += `
      <div class="choice-row three">
        <button class="choice ${state.prediction === "near" ? "is-wrong" : ""}" type="button" data-action="predict-target" data-value="near">目标在 (2, 0) 时更多</button>
        <button class="choice ${answered ? "is-correct" : ""}" type="button" data-action="predict-target" data-value="far">目标在 (5, 3) 时更多</button>
        <button class="choice ${state.prediction === "same" ? "is-wrong" : ""}" type="button" data-action="predict-target" data-value="same">一样多</button>
      </div>`;
    if (!answered) {
      html += `<div class="hint-row"><button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button></div>`;
    }

    if (state.prediction !== null) {
      if (state.prediction === "far") {
        html += state.helpUsed
          ? callout(
              "neutral",
              "<strong>目标在 (5, 3) 时更多。</strong>目标在 (2, 0) 时共确定 7 个节点；目标在 (5, 3) 时共确定 27 个节点。起点和障碍没有变。"
            )
          : callout(
              "correct",
              "<strong>对。</strong>目标在 (2, 0) 时共确定 7 个节点；目标在 (5, 3) 时共确定 27 个节点。起点和障碍没有变。"
            );
      } else if (state.prediction === "near") {
        html += callout(
          "wrong",
          "<strong>再看蓝色区域。</strong>目标在 (2, 0) 时只确定了 7 个节点；移到 (5, 3) 后确定了 27 个节点。"
        );
      } else {
        html += callout(
          "wrong",
          "<strong>不是一样多。</strong>目标在 (2, 0) 时确定了 7 个节点；目标在 (5, 3) 时确定了 27 个节点。"
        );
      }
      html += whyBlock(
        "<p>Dijkstra 没有“离目标还有多远”的估计。它总是先处理从起点出发、暂定距离 <code>g</code> 最小的节点。在本次对照中，目标的最终代价从 1.414 增加到 5.657；凡是从起点出发暂定距离更小的节点（分布在起点周围各个方向），都必须在目标之前被处理。</p><p>所以搜索范围不是朝目标的一条走廊，而是从起点向外扩大的代价层级。下一课 A* 会增加一个朝目标的估计 <code>h</code> 来改变这一点。</p>"
      );
      html += hintHtml(index, state);
      html += checkHtml(index, state);
      if (state.check.choice !== null || state.check.revealed) {
        html += summaryHtml();
      }
    } else {
      html += hintHtml(index, state);
    }
    html += footerHtml(index);
    dom.coachContent.innerHTML = html;
  }

  /* ---------- rendering and events ---------- */

  function renderChapter(index, state) {
    hitLayout = null;
    dom.sceneCanvas.parentElement.classList.toggle("is-compact", index === 5);
    const renderers = [renderCost, renderTentative, renderPickMin, renderRelax, renderGoal, renderShape];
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
    dom.ruleRail.innerHTML = ruleRailHtml(index);
    renderChapter(index, state);
  }

  function drawHero() {
    if (dom.overviewView.classList.contains("is-hidden")) return;
    const { ctx, width, height } = DRAW.prepareCanvas(dom.heroCanvas);
    DRAW.drawOverviewMap(ctx, { x: 0, y: 0, w: width, h: height });
  }

  function renderOverview() {
    drawHero();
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
      getState(currentChapter);
      renderLesson();
    } else {
      renderOverview();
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

  function selectNeighbor(cell) {
    if (currentChapter !== 1) return;
    const state = getState(1);
    if (!state.started) {
      state.canvasMessage = "先点击“确定起点”，开放集才会出现。";
      refreshPanel();
      return;
    }
    const openItem = B.after_start.open.find((item) => sameCell(item.cell, cell));
    if (openItem) {
      state.inspected = cell;
      state.canvasMessage = "";
      refreshChapter();
      return;
    }
    if (sameCell(cell, B.start)) {
      state.canvasMessage = "起点已经确定（g = 0.000），不需要在开放集里再次选择它。";
    } else if (sameCell(cell, B.goal)) {
      state.canvasMessage = "目标还没有进入开放集，暂时不在候选列表中。";
    } else if (baseObstacles.some((item) => sameCell(item, cell))) {
      state.canvasMessage = "这里是障碍，不是可处理的节点。";
    } else {
      state.canvasMessage = "这个格子还没有进入开放集。";
    }
    refreshPanel();
  }

  function chooseNext(cell) {
    if (currentChapter !== 2) return;
    const state = getState(2);
    if (state.valid) return;
    const openItem = B.after_start.open.find((item) => sameCell(item.cell, cell));
    if (openItem) {
      state.chosen = cell;
      state.valid = includesCell(B.min_cells_after_start, cell);
      state.helpUsed = false;
      state.canvasMessage = "";
      if (!state.valid) state.canvasMessage = "";
      refreshChapter();
      return;
    }
    if (sameCell(cell, B.start)) {
      state.canvasMessage = "起点已经确定，不再参与开放集的选择。";
    } else if (sameCell(cell, B.goal)) {
      state.canvasMessage = "目标还没有进入开放集，不是当前候选。";
    } else if (baseObstacles.some((item) => sameCell(item, cell))) {
      state.canvasMessage = "障碍物不是可比较的节点。";
    } else {
      state.canvasMessage = "这个节点当前不在开放集中。";
    }
    refreshPanel();
  }

  function checkRelaxNeighbor(cell) {
    if (currentChapter !== 3) return;
    const state = getState(3);
    if (state.scene !== "base") return;
    const key = cellKey(cell);
    if (key !== "0,2" && key !== "1,3") {
      state.canvasMessage = "这一屏只检查 (0, 2) 和 (1, 3)。其他可走邻居也按同样的松弛规则处理。";
      refreshChapter();
      return;
    }
    state.checked[key] = true;
    state.canvasMessage = "";
    refreshChapter();
  }

  function refreshPanel() {
    if (currentChapter === null) return;
    const state = getState(currentChapter);
    const renderers = [renderCost, renderTentative, renderPickMin, renderRelax, renderGoal, renderShape];
    renderers[currentChapter](currentChapter, state);
  }

  function onSceneClick(event) {
    if (mode !== "lesson" || currentChapter === null || !hitLayout) return;
    const index = currentChapter;
    if (![1, 2, 3].includes(index)) return;
    const rect = dom.sceneCanvas.getBoundingClientRect();
    const cell = DRAW.cellAtPoint(
      hitLayout,
      event.clientX - rect.left,
      event.clientY - rect.top
    );
    if (!cell) return;

    if (index === 1) {
      selectNeighbor(cell);
    } else if (index === 2) {
      chooseNext(cell);
    } else if (index === 3) {
      checkRelaxNeighbor(cell);
    }
  }

  function handleAction(action, source) {
    if (action === "go-overview" || action === "mode-overview") {
      mode = "overview";
      render({ scroll: true });
      return;
    }
    if (action === "mode-lesson") {
      if (currentChapter === null) currentChapter = 0;
      getState(currentChapter);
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
      if (action === "route") {
        const route = source.dataset.route;
        state.activeRoute = route;
        if (route === "A") state.seenA = true;
        if (route === "B") state.seenB = true;
        refreshChapter();
      } else if (action === "compare-route") {
        state.compareChoice = source.dataset.route;
        state.activeRoute = source.dataset.route;
        state.helpUsed = false;
        refreshChapter();
      } else if (action === "show-answer") {
        state.compareChoice = "A";
        state.activeRoute = "A";
        state.helpUsed = true;
        refreshChapter();
      }
      return;
    }

    if (index === 1) {
      if (action === "settle-start") {
        state.started = true;
        state.inspected = null;
        state.canvasMessage = "";
        refreshChapter();
      } else if (action === "inspect") {
        selectNeighbor(parseCell(source.dataset.cell));
      }
      return;
    }

    if (index === 2) {
      if (action === "pick-cell") {
        chooseNext(parseCell(source.dataset.cell));
      } else if (action === "show-answer") {
        state.chosen = actualNext;
        state.valid = true;
        state.helpUsed = true;
        state.canvasMessage = "";
        refreshChapter();
      }
      return;
    }

    if (index === 3) {
      if (action === "check-neighbor") {
        checkRelaxNeighbor(parseCell(source.dataset.neighbor));
      } else if (action === "to-mini") {
        state.scene = "mini";
        refreshChapter();
      } else if (action === "back-to-base") {
        state.scene = "base";
        state.canvasMessage = "";
        refreshChapter();
      } else if (action === "mini-choice") {
        state.bChoice = source.dataset.value;
        state.helpUsed = false;
        refreshChapter();
      } else if (action === "show-answer") {
        state.bChoice = "update";
        state.helpUsed = true;
        refreshChapter();
      }
      return;
    }

    if (index === 4) {
      if (action === "stop-choice") {
        state.stopChoice = source.dataset.value;
        state.helpUsed = false;
        refreshChapter();
      } else if (action === "show-answer") {
        state.stopChoice = "continue";
        state.helpUsed = true;
        refreshChapter();
      } else if (action === "advance-target") {
        state.advanced = true;
        refreshChapter();
      } else if (action === "show-path") {
        state.pathShown = true;
        refreshChapter();
      }
      return;
    }

    if (index === 5) {
      if (action === "predict-target") {
        state.prediction = source.dataset.value;
        state.helpUsed = false;
        refreshChapter();
      } else if (action === "show-answer") {
        state.prediction = "far";
        state.helpUsed = true;
        refreshChapter();
      }
    }
  }

  function onClick(event) {
    const target = event.target.closest("[data-action]");
    if (!target) return;
    if (target.tagName === "A") event.preventDefault();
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
    dom.sceneCanvas.addEventListener("click", onSceneClick);
    window.addEventListener("resize", onResize);
    render({ scroll: false });
  }

  init();
})();
