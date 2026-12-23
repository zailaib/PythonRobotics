/* A* lesson wireframe controller. All numeric facts come from data.js. */
(() => {
  "use strict";

  const DATA = window.ASTAR_WIREFRAME;
  const DRAW = window.AStarDraw;
  const C = DRAW.C;
  const B = DATA.base;

  const CHAPTERS = [
    {
      short: "地图与代价",
      title: "地图怎样变成可搜索的问题",
      question: "在栅格地图上找路，什么才算“合法的一步”和“更便宜的一条路”？",
      hint: "点看起点周围的直边（代价 1）与对角边（代价 √2 ≈ 1.414），再把整条候选路线的边权相加。",
    },
    {
      short: "g 和 h 两本账",
      title: "g 和 h：两本账",
      question: "节点上的 g 和 h 分别记的是什么账？h 是真实剩余距离吗？",
      hint: "分别点击 (2, 1) 和 (0, 1)：它们的 g 都是 1.000，看看穿墙虚线 h 如何区分朝向终点的程度。",
    },
    {
      short: "f = g + h 先看谁",
      title: "f = g + h：先看谁",
      question: "开放集里既有离起点近的节点，也有离终点直线更近的节点，下一步先展开谁？",
      hint: "不要单找最小的 g 或最小的 h，在表格最后一列比较两者相加得到的 f = g + h。",
    },
    {
      short: "展开与松弛",
      title: "展开与松弛：一条路变便宜了",
      question: "展开当前节点时，邻居的 g、h、f 和父节点在什么情况下会被改写？",
      hint: "松弛比较的是候选 g 与旧 g；同时留意节点坐标和终点都没变时，h 会不会变。",
    },
    {
      short: "终点生成还是弹出",
      title: "终点被生成，还是被弹出？",
      question: "终点 G 刚刚作为邻居进入开放集时，能立刻停止搜索吗？",
      hint: "看看开放集里是否还有 f 比终点更小的节点；终点处 h(G) = 0，因此 f(G) = g(G)。",
    },
    {
      short: "启发式双刃剑",
      title: "启发式是一把双刃剑",
      question: "把启发式权重调成 0 或调成 2.5（高估剩余代价），搜索范围和路径代价会怎样变化？",
      hint: "回想上一章：保证弹出终点即最优的前提是 h 不高估真实剩余代价。当 2.5h 高估时会破坏什么？",
    },
  ];

  const CHECKS = [
    {
      prompt: "在本课的 8 邻域栅格地图中，默认 A* 要寻找的“最优路径”指的是什么？",
      options: [
        "经过格子数量最少的路径",
        "不穿过障碍、且所有移动边代价之和最小的路径",
        "只允许横平竖直移动的路径",
      ],
      answer: 1,
      explanation:
        "栅格路径由一系列允许且无碰撞的相邻移动组成，A* 最小化的是整条路径上各步边权（1 或 √2）的总和，而不是格子步数。",
      optionFeedback: {
        0: "步数少不代表总代价小，例如 3 步对角线（4.243）比 4 步直边（4.000）更贵。",
        2: "8 邻域运动模型允许斜向对角移动（代价 √2），并不禁止走对角线。",
      },
    },
    {
      prompt: "关于节点上的 g 和 h，下面哪句话是正确的？",
      options: [
        "g 和 h 都是忽略障碍算出来的直线估计",
        "g 是当前已知到达路线的真实代价，h 是到终点剩余代价的估计",
        "h 已经提前算好了绕开前方竖墙所需的真实路程",
      ],
      answer: 1,
      explanation:
        "g 记录从起点沿某条真实可行路径走过来的累计代价；h 则是对剩余路程的启发式估计（默认欧氏直线距离无视障碍，但不会高估真实剩余代价）。",
      optionFeedback: {
        0: "g 不是直线估计，它是从起点一步步绕开障碍实际累加出来的已知路径代价。",
        2: "如果已经知道绕墙的真实最短剩余路程，那就等于已经解完了搜索问题；默认的欧氏距离 h 直接拉直线，不计算绕障。",
      },
    },
    {
      prompt: "开放集里有三个候选节点：甲（g = 3.0, h = 1.2）、乙（g = 2.0, h = 1.8）、丙（g = 1.0, h = 3.5）。默认 A* 下一步会展开谁？",
      options: [
        "甲，因为 h = 1.2 最小，离终点最近",
        "乙，因为 f = 2.0 + 1.8 = 3.8 最小",
        "丙，因为 g = 1.0 最小，离起点最近",
      ],
      answer: 1,
      explanation:
        "甲的 f = 4.2，乙的 f = 3.8，丙的 f = 4.5。A* 按综合评分 f = g + h 选最小值，因此先展开乙。",
      optionFeedback: {
        0: "只看 h 是纯贪心策略；甲虽然离终点近，但前面已经花了 g = 3.0，总和 f = 4.2 比乙的 3.8 大。",
        2: "只看 g 是 Dijkstra 的选择方式；丙离终点太远（h = 3.5），总和 f = 4.5 最大。",
      },
    },
    {
      prompt: "当一条更便宜的新路线更新了开放集中某个节点的记录时，下面哪个量保持不变？",
      options: [
        "从起点到该节点的已知代价 g",
        "从该节点到终点的启发式估计 h",
        "该节点的综合评分 f 与父节点",
      ],
      answer: 1,
      explanation:
        "h 只取决于该节点自身坐标与终点坐标（以及固定的启发式函数），与从哪条路走过来无关；松弛改小 g 时，f = g + h 和父节点随之更新，而 h 不变。",
      optionFeedback: {
        0: "松弛触发更新正是因为新路线的候选 g 比旧 g 更小，所以 g 一定会变小。",
        2: "g 变小后 f = g + h 也会同步变小，同时父节点要改成新路线的前驱。",
      },
    },
    {
      prompt: "在启发式 h 不高估真实剩余代价的前提下，A* 什么时候停止才能保证得到最优路径？",
      options: [
        "终点第一次作为邻居进入开放集时",
        "终点成为开放集中 f 最小的节点并被弹出时",
        "地图上所有可走格子都进入关闭集之后",
      ],
      answer: 1,
      explanation:
        "终点刚进开放集时可能还有 f 更小的候选节点尚未展开；当终点自身以最小 f 被弹出时，结合 h 不高估的性质，其他任何候选路线都不可能更便宜，即可安全停止。",
      optionFeedback: {
        0: "正如四节点小图所示，终点刚被发现时的路线可能经过了昂贵边，队列里 f 更小的节点稍后可能把它改小。",
        2: "不必处理完所有格子；终点作为最小 f 被弹出时就已确定最优，提前停止正是 A* 高效的原因。",
      },
    },
    {
      prompt: "如果启发式高估了到终点的真实剩余代价（例如加权 A* 取 w = 2.5），会发生什么？",
      options: [
        "算法无法运行，找不到任何可行路径",
        "展开更少节点，并且仍然保证路径总代价最小",
        "通常能减少展开的节点数，但不再保证找到的路径是最优的",
      ],
      answer: 2,
      explanation:
        "放大启发式权重会让搜索更激进地朝终点推进，往往减少节点展开数，但因为高估了部分候选的剩余代价，可能在更优路线尚未展开前就过早弹出终点，失去最优性保证。",
      optionFeedback: {
        0: "只要图连通，加权 A* 依然能找到可行路径（本课实验中 8 次选择即到达终点），问题在于路径可能变贵。",
        1: "高估剩余代价破坏了可采纳条件；本课实验中 w = 2.5 的路径代价涨到了 8.243，不再是最优的 7.657。",
      },
    },
  ];

  const RULE_STEP_LABELS = [
    "选出 f = g + h 最小的开放节点",
    "弹出展开，并松弛可走邻居",
    "终点被弹出时停止并回溯",
  ];
  const RULE_ACTIVE = [null, null, 0, 1, 2, null];

  const chapterStates = new Map();
  let currentChapter = null;
  let mode = "overview";
  let hitLayout = null;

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

  const fmt = (value) => Number(value).toFixed(3);
  const cellKey = (cell) => `${cell[0]},${cell[1]}`;
  const cellText = (cell) => `(${cell[0]}, ${cell[1]})`;
  const sameCell = (a, b) => Boolean(a && b && a[0] === b[0] && a[1] === b[1]);
  const parseCell = (text) => text.split(",").map(Number);
  const pathText = (path) => path.map(cellText).join(" → ");

  function newCheck() {
    return { choice: null, revealed: false };
  }

  function initialState(index) {
    const base = { hintOpen: false, check: newCheck() };
    switch (index) {
      case 0:
        return Object.assign(base, {
          inspectedCell: null,
          seenA: false,
          seenB: false,
          activeRoute: null,
          compareChoice: null,
          helpUsed: false,
          canvasMessage: "",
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
          correct: false,
          helpUsed: false,
          canvasMessage: "",
        });
      case 3:
        return Object.assign(base, {
          activeNeighbor: null,
          checked: { "0,4": false, "0,3": false, "1,4": false },
          updateChoice: null,
          helpUsed: false,
          canvasMessage: "",
        });
      case 4:
        return Object.assign(base, {
          scene: "mini",
          miniStopChoice: null,
          miniPopped: false,
          basePopped: false,
          pathShown: false,
          helpUsed: false,
        });
      case 5:
        return Object.assign(base, {
          prediction: null,
          activeWeight: "w1",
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

  /* ---------- Common UI blocks ---------- */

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

  /* ---------- Chapter 1: Grid & Cost Model ---------- */

  function renderChapter1(index, state) {
    const grid = DATA.chapter1_grid;
    const { ctx, width, height } = DRAW.prepareCanvas(dom.sceneCanvas);
    hitLayout = DRAW.drawChapter1(ctx, { x: 0, y: 0, w: width, h: height }, state);

    setScene({
      kicker: "问题建模",
      title: "5 × 4 栅格与候选路线",
      caption: "点击 S(1, 1) 周围格子看单步移动代价；切换路线 A / B 比较总代价。",
      legend: [
        { swatch: "swatch-route-a", label: "路线 A（3 步对角）" },
        { swatch: "swatch-route-b", label: "路线 B（4 步直边）" },
        { swatch: "swatch-obstacle", label: "障碍 (2, 2)" },
        { swatch: "swatch-start", label: "S 起点" },
        { swatch: "swatch-goal", label: "G 终点" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock(
      "先在画布上点看起点 S(1, 1) 周围 8 邻域的可走方向与单步代价，再对比两条绕障候选路线的总代价。"
    );

    if (state.inspectedCell) {
      const nb = grid.neighbors.find((item) => sameCell(item.cell, state.inspectedCell));
      if (nb) {
        if (!nb.passable) {
          html += callout(
            "wrong",
            `<strong>邻居 ${cellText(nb.cell)}：障碍格，不可通行。</strong>路径中的任何一步都不能落入障碍物。`
          );
        } else {
          const moveDesc = nb.kind === "diagonal" ? "对角斜走一步，边权 = √2 ≈ 1.414" : "上下左右直走一步，边权 = 1.000";
          html += callout("neutral", `<strong>邻居 ${cellText(nb.cell)}：</strong>从起点 ${cellText(grid.start)} ${moveDesc}。`);
        }
      }
    } else {
      html += `<p class="muted-note">小试一下：可以直接点击画布中 S(1, 1) 周围的相邻格子（含障碍 (2, 2)），查看单步规则。</p>`;
    }

    html += `<p class="prompt">分别点击路线 A 和路线 B，查看它们绕开障碍 (2, 2) 到达终点的步数与总代价：</p>`;
    html += `
      <div class="route-buttons">
        <button class="route-choice route-a ${state.activeRoute === "A" ? "is-active" : ""}" type="button" data-action="route" data-route="A" aria-pressed="${state.activeRoute === "A"}">路线 A</button>
        <button class="route-choice route-b ${state.activeRoute === "B" ? "is-active" : ""}" type="button" data-action="route" data-route="B" aria-pressed="${state.activeRoute === "B"}">路线 B</button>
      </div>`;

    if (state.seenA) {
      html += `
        <div class="route-card route-a">
          <p class="route-card-title">路线 A：${pathText(grid.route_a.points)}</p>
          <p class="route-card-formula">${grid.route_a.formula}</p>
        </div>`;
    }
    if (state.seenB) {
      html += `
        <div class="route-card route-b">
          <p class="route-card-title">路线 B：${pathText(grid.route_b.points)}</p>
          <p class="route-card-formula">${grid.route_b.formula}</p>
        </div>`;
    }

    const bothSeen = state.seenA && state.seenB;
    if (!bothSeen) {
      html += `<p class="muted-note">两条候选路线都点开看过后，再来判断哪条更便宜。</p>`;
    } else {
      const answered = state.compareChoice !== null;
      html += `
        <section class="panel-block">
          <p class="panel-label">比较判断</p>
          <p class="prompt">这两条候选路线都能避开障碍到达终点，哪一条总移动代价更小？</p>
          <div class="choice-row">
            <button class="choice ${state.compareChoice === "A" ? "is-wrong" : ""}" type="button" data-action="compare-route" data-route="A">路线 A（3 步）</button>
            <button class="choice ${answered ? "is-correct" : ""}" type="button" data-action="compare-route" data-route="B">路线 B（4 步）</button>
          </div>
        </section>`;

      if (!answered) {
        html += `<div class="hint-row"><button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button></div>`;
      } else if (state.compareChoice === "B") {
        const msg =
          "路线 B 虽然走了 4 步，但每一步都是直边（<code>4 × 1.000 = 4.000</code>），比全走对角线的 3 步路线 A（<code>3√2 ≈ 4.243</code>）更便宜。若把直走与斜走结合成 <code>(1,1) → (2,1) → (3,1) → (4,2)</code>，代价还能降到 <code>2 + √2 ≈ 3.414</code>——接下来就由 A* 自动找出最优路线。";
        html += state.helpUsed
          ? callout("neutral", `<strong>更便宜的是路线 B。</strong>${msg}`)
          : callout("correct", `<strong>对。</strong>${msg}`);
      } else {
        html += callout(
          "wrong",
          "<strong>不能只数步数。</strong>路线 A 虽然只有 3 步，但每步对角代价是 <code>√2 ≈ 1.414</code>，总代价 <code>4.243</code> 大于路线 B 的 <code>4.000</code>。"
        );
      }

      if (answered) {
        html += whyBlock(
          "<p>栅格规划把地图变成一张图：可通行格子是节点，运动模型允许的单步移动是有权边。因为对角移动比直走距离更长（<code>√2 &gt; 1</code>），路径优劣必须按各条边的代价总和比较，而不能只数经过了几格。</p>"
        );
      }
    }

    html += messageHtml(state.canvasMessage);
    html += hintHtml(index, state);
    if (state.compareChoice !== null) html += checkHtml(index, state);
    html += footerHtml(index);
    dom.coachContent.innerHTML = html;
  }

  /* ---------- Chapter 2: g and h Two Accounts ---------- */

  function renderChapter2(index, state) {
    const snapshot = B.after_start;
    const { ctx, width, height } = DRAW.prepareCanvas(dom.sceneCanvas);

    if (!state.started) {
      hitLayout = DRAW.drawBaseMap(ctx, { x: 0, y: 0, w: width, h: height }, {
        valueMode: "none",
      });
      setScene({
        kicker: "基础地图",
        title: "8 × 6 栅格：起点、竖墙与终点",
        caption: "起点 S(1, 1) 与终点 G(6, 4) 之间隔着一堵 4 格竖墙。",
        legend: [
          { swatch: "swatch-start", label: "S 起点 (1, 1)" },
          { swatch: "swatch-goal", label: "G 终点 (6, 4)" },
          { swatch: "swatch-obstacle", label: "障碍墙" },
        ],
      });
    } else {
      const inspectedItem = state.inspected
        ? snapshot.open.find((entry) => sameCell(entry.cell, state.inspected))
        : null;
      const rings = inspectedItem
        ? [{ cell: inspectedItem.cell, color: C.current, width: 2.8 }]
        : [];
      hitLayout = DRAW.drawBaseMap(ctx, { x: 0, y: 0, w: width, h: height }, {
        settled: snapshot.settled,
        open: snapshot.open,
        rings,
        valueMode: "gh",
      });
      if (inspectedItem) {
        DRAW.drawGHOverlay(ctx, hitLayout, B.start, B.goal, inspectedItem);
      }
      setScene({
        kicker: "两本账对照",
        title: "已走真实代价 g 与直线估计 h",
        caption: "点选任一黄色开放节点，查看青色实线 g 与穿墙橙色虚线 h。",
        legend: [
          { swatch: "swatch-settled", label: "已展开" },
          { swatch: "swatch-open", label: "开放集（显示 g / h）" },
          { swatch: "swatch-g-line", label: "已知代价 g" },
          { swatch: "swatch-h-line", label: "欧氏估计 h" },
          { swatch: "swatch-obstacle", label: "障碍墙" },
        ],
      });
    }

    let html = questionHtml(index);
    html += purposeBlock(
      "展开起点后，检查不同方向邻居的 g 与 h，看清“已走真实代价”与“无视障碍的直线估计”的区别。"
    );

    if (!state.started) {
      html += `<p class="prompt">先点击按钮展开起点 (1, 1)，观察它周围 8 个可走邻居怎样记账：</p>`;
      html += `<div class="action-row"><button class="button primary" type="button" data-action="expand-start">展开起点 (1, 1)</button></div>`;
      html += messageHtml(state.canvasMessage);
    } else {
      const ordered = snapshot.open.slice().sort((a, b) => a.f - b.f);
      html += `<p class="prompt">点击画布或下方节点卡片（推荐先点 <code>(2, 1)</code> 和 <code>(0, 1)</code> 对比）：</p>`;
      html += `<div class="node-chip-grid">${ordered
        .map(
          (item) => `
          <button class="node-chip ${sameCell(state.inspected, item.cell) ? "is-active" : ""}" type="button" data-action="inspect-gh" data-cell="${cellKey(item.cell)}">
            <span class="chip-cell">${cellText(item.cell)}</span>
            <span class="chip-value">${fmt(item.g)} / ${fmt(item.h)}</span>
          </button>`
        )
        .join("")}</div>`;

      if (state.inspected) {
        const item = snapshot.open.find((entry) => sameCell(entry.cell, state.inspected));
        if (item) {
          const wallNote = item.crosses_wall
            ? `直线穿过竖墙（真实绕墙剩余代价为 ${fmt(item.true_remaining)} &gt; h）`
            : `直线未穿墙（真实剩余代价 ${fmt(item.true_remaining)} ≥ h）`;
          html += `
            <div class="inspect-card">
              <p class="inspect-title">节点 ${cellText(item.cell)} 的两本账</p>
              <dl class="inspect-grid">
                <div><dt>已知代价 g（过去账）</dt><dd>${fmt(item.g)}（来自 ${cellText(item.parent)}）</dd></div>
                <div><dt>启发式 h（未来估计）</dt><dd>√(${item.dx}² + ${item.dy}²) = ${fmt(item.h)}</dd></div>
                <div><dt>综合评分 f = g + h</dt><dd>${fmt(item.g)} + ${fmt(item.h)} = ${fmt(item.f)}</dd></div>
                <div><dt>与真实剩余代价比较</dt><dd>${wallNote}</dd></div>
              </dl>
            </div>`;
          html += whyBlock(
            "<p><code>g</code> 是从起点实际走过来的<strong>真实累计代价</strong>（不是猜测，但在节点被弹出前仍可能被更便宜的路线改小）。</p><p><code>h</code> 是到终点的<strong>乐观估计</strong>：仓库默认直接拉一条欧氏直线 <code>hypot(Δx, Δy)</code>，无视中间的竖墙。因为两点之间直线最短，任何绕墙路径都不可能比直线更短，所以 <code>h</code> 永远<strong>不会高估</strong>真实剩余代价；同时它立即区分了朝向终点的 <code>(2, 1)</code>（<code>h = 5.000</code>）与背离终点的 <code>(0, 1)</code>（<code>h = 6.708</code>）。</p>"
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

  /* ---------- Chapter 3: f = g + h Order ---------- */

  function renderChapter3(index, state) {
    const snap = B.before_step_7;
    const winner = snap.winner;
    const { ctx, width, height } = DRAW.prepareCanvas(dom.sceneCanvas);

    const rings = [];
    if (state.correct) {
      rings.push({ cell: winner, color: C.good, width: 3 });
    } else if (state.chosen) {
      rings.push({ cell: state.chosen, color: C.invalid, width: 3 });
    }

    hitLayout = DRAW.drawBaseMap(ctx, { x: 0, y: 0, w: width, h: height }, {
      settled: snap.settled,
      open: snap.open,
      rings,
      current: state.correct ? winner : null,
      valueMode: "f_and_gh",
    });

    setScene({
      kicker: "第 7 次选择前",
      title: "开放集里的 9 个候选，先展开谁？",
      caption: "黄色格内上方为 f，下方为 g+h。直接点击画布中的开放格或右侧账单行。",
      legend: [
        { swatch: "swatch-settled", label: "已展开（6 个）" },
        { swatch: "swatch-open", label: "开放集（f 与 g+h）" },
        { swatch: "swatch-current", label: "本步展开节点" },
        { swatch: "swatch-obstacle", label: "障碍墙" },
      ],
    });

    const rowsSorted = snap.open
      .slice()
      .sort((a, b) => a.cell[0] - b.cell[0] || a.cell[1] - b.cell[1]);

    let html = questionHtml(index);
    html += purposeBlock(
      "通过预测第 7 次被展开的节点，检查你是在比较综合评分 f = g + h，而不是只按 h 贪心或只按 g 铺开。"
    );
    html += `<p class="prompt">点击画布或下表，选出<strong>下一个会被 A* 弹出展开</strong>的节点：</p>`;

    html += `
      <div class="ledger" role="region" aria-label="开放集候选账单">
        <div class="ledger-head">
          <span>候选节点</span>
          <span>已知 g</span>
          <span>估计 h</span>
          <span>f = g + h</span>
        </div>
        <div class="ledger-body">
          ${rowsSorted
            .map((item) => {
              const isSelected = sameCell(state.chosen, item.cell);
              const isWinner = sameCell(winner, item.cell);
              let cls = "ledger-row";
              if (state.correct && isWinner) cls += " is-correct";
              else if (isSelected && !isWinner) cls += " is-wrong";
              else if (isSelected) cls += " is-active";
              return `
                <button class="${cls}" type="button" data-action="pick-f-node" data-cell="${cellKey(item.cell)}">
                  <span>${cellText(item.cell)}</span>
                  <span class="col-g">${fmt(item.g)}</span>
                  <span class="col-h">${fmt(item.h)}</span>
                  <span class="col-f">${fmt(item.f)}</span>
                </button>`;
            })
            .join("")}
        </div>
      </div>`;

    if (!state.correct) {
      html += `<div class="hint-row"><button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button></div>`;
    }

    if (state.chosen && !state.correct) {
      const picked = snap.open.find((item) => sameCell(item.cell, state.chosen));
      const isMinH = snap.min_h_cells.some((c) => sameCell(c, state.chosen));
      const isMinG = snap.min_g_cells.some((c) => sameCell(c, state.chosen));
      if (isMinH) {
        html += callout(
          "wrong",
          `<strong>这是“只看 h”容易选错的节点。</strong>${cellText(picked.cell)} 离终点直线最近（<code>h = ${fmt(picked.h)}</code> 全场最小），但它贴墙爬上来已经花了 <code>g = ${fmt(picked.g)}</code>，合起来 <code>f = ${fmt(picked.f)}</code>，大于 <code>(1, 3)</code> 的 <code>f = 7.099</code>。请再试一次。`
        );
      } else if (isMinG) {
        html += callout(
          "wrong",
          `<strong>这是“只看 g”（Dijkstra 式）的选择。</strong>${cellText(picked.cell)} 离起点最近（<code>g = ${fmt(picked.g)}</code> 全场最小），但它偏离终点方向，<code>h = ${fmt(picked.h)}</code> 很大，导致 <code>f = ${fmt(picked.f)} &gt; 7.099</code>。请再试一次。`
        );
      } else {
        html += callout(
          "wrong",
          `<strong>还不是最小 f。</strong>${cellText(picked.cell)} 的 <code>f = ${fmt(picked.g)} + ${fmt(picked.h)} = ${fmt(picked.f)}</code>；开放集中还有综合评分更小的节点。`
        );
      }
    }

    if (state.correct) {
      const winItem = snap.open.find((item) => sameCell(item.cell, winner));
      const tieInfo = snap.tie_example_step_9;
      const bodyText = `${cellText(winner)} 的 <code>g = ${fmt(winItem.g)}</code>、<code>h = ${fmt(winItem.h)}</code>，加起来 <code>f = ${fmt(winItem.f)}</code> 是当前 9 个候选中的唯一最小值——既不像 <code>(2, 4)</code> 只顾 <code>h = 4.000</code> 最小却背着 <code>g = 3.414</code>（<code>f = 7.414</code>），也不像 <code>(0, 1)</code> / <code>(1, 0)</code> 只顾 <code>g = 1.000</code> 最小却远离终点（<code>f ≥ 7.403</code>）。`;
      html += state.helpUsed
        ? callout("neutral", `<strong>本步展开的是 ${cellText(winner)}。</strong>${bodyText}`)
        : callout("correct", `<strong>对。</strong>${bodyText}`);

      html += whyBlock(
        "<p>只按 <code>g</code> 排序会向四周盲目铺开；只按 <code>h</code> 排序会像贪心搜索一样被拉向局部墙角，忽略前面已经付出的高昂路费。<code>f = g + h</code> 把“已花代价”和“剩余估计”放在同一把尺子上比较，估计经由该节点走完全程的总代价。</p>"
      );
      html += deepDiveHtml(
        "再深入一点：如果两个候选节点的 f 并列最小怎么办？",
        `就在两步之后的第 ${tieInfo.selection_number} 次选择时，<code>(3, 0)</code>（<code>g = 1+√2 ≈ 2.414, h = 5.000</code>）与 <code>(2, 4)</code>（<code>g = 2+√2 ≈ 3.414, h = 4.000</code>）的 <code>f</code> 精确相等，都等于 <code>6 + √2 ≈ ${fmt(tieInfo.f)}</code>。概念上两者都满足 A* 的选择条件；本仓库 <code>a_star.py</code> 用 <code>min(open_set, ...)</code> 扫描字典，按插入先后先取 <code>${cellText(tieInfo.first_picked)}</code>，这属于实现约定。`
      );
    }

    html += messageHtml(state.canvasMessage);
    html += hintHtml(index, state);
    if (state.correct) html += checkHtml(index, state);
    html += footerHtml(index);
    dom.coachContent.innerHTML = html;
  }

  /* ---------- Chapter 4: Expansion & Relaxation ---------- */

  function renderChapter4(index, state) {
    const relax = B.step_7_relax;
    const neighbors = relax.neighbors;
    const updateDone = state.updateChoice !== null;
    const openToDraw = updateDone ? relax.open_after_relax : relax.open_before_relax;

    const rings = neighbors.map((nb) => {
      const key = cellKey(nb.cell);
      const isDone = key === "1,4" ? updateDone : state.checked[key];
      const isActive = state.activeNeighbor === key;
      return {
        cell: nb.cell,
        color: isDone ? C.good : isActive ? C.current : C.candidate,
        dash: isDone ? undefined : [6, 4],
        width: isActive ? 2.9 : 2.3,
      };
    });

    const extraRoutes = [];
    const nb14 = neighbors.find((n) => cellKey(n.cell) === "1,4");
    if (state.activeNeighbor === "1,4" || updateDone) {
      extraRoutes.push({
        points: nb14.old_route,
        color: "#94a3b8",
        dash: [6, 5],
        alpha: updateDone ? 0.45 : 0.85,
        width: 2.6,
        halo: false,
        dots: false,
      });
      extraRoutes.push({
        points: nb14.new_route,
        color: updateDone ? C.path : C.candidate,
        dash: updateDone ? [] : [6, 4],
        alpha: 0.95,
        width: 3.4,
        halo: true,
        dots: true,
      });
    }

    const { ctx, width, height } = DRAW.prepareCanvas(dom.sceneCanvas);
    hitLayout = DRAW.drawBaseMap(ctx, { x: 0, y: 0, w: width, h: height }, {
      settled: relax.settled,
      open: openToDraw,
      current: relax.current.cell,
      rings,
      extraRoutes,
      valueMode: "f_and_gh",
    });

    setScene({
      kicker: "承接第 7 步：展开 (1, 3)",
      title: "检查三个代表性邻居的松弛结果",
      caption: "当前展开 (1, 3)，g = 2.000。点击虚线框出的 (0, 4)、(0, 3)、(1, 4) 逐个比较。",
      legend: [
        { swatch: "swatch-current", label: "当前展开 (1, 3)" },
        { swatch: "swatch-candidate", label: "待检查邻居" },
        { swatch: "swatch-open", label: "开放集（f 与 g+h）" },
        { swatch: "swatch-path", label: "更便宜的新父链" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock(
      "紧接上一章选出的 (1, 3)，逐个检查它的三个邻居，观察“新加入”“保留旧值”和“更便宜路线改小已有记录”。"
    );
    html += `<p class="prompt">点击画布或下方三个邻居按钮，查看经由 <code>(1, 3)</code>（<code>g = 2.000</code>）到达它们的候选账单：</p>`;

    html += `<div class="neighbor-buttons">${neighbors
      .map((nb) => {
        const key = cellKey(nb.cell);
        const done = key === "1,4" ? updateDone : state.checked[key];
        const active = state.activeNeighbor === key;
        const statusText =
          key === "1,4"
            ? updateDone
              ? "已更新记录"
              : "点击判断更新"
            : done
              ? "已检查"
              : "点击查看";
        return `
          <button class="neighbor-button ${done ? "is-checked" : ""} ${active ? "is-active" : ""}" type="button" data-action="inspect-relax" data-neighbor="${key}">
            <span class="neighbor-cell">${cellText(nb.cell)}</span>
            <span class="neighbor-status">${statusText}</span>
          </button>`;
      })
      .join("")}</div>`;

    if (state.checked["0,4"]) {
      const nb = neighbors[0];
      html += `
        <div class="route-card route-b">
          <p class="route-card-title">邻居 (0, 4) —— 原来不在开放集中（新加入）</p>
          <p class="route-card-formula">候选 g = 2.000 + √2 ≈ ${fmt(nb.candidate_g)}，h = ${fmt(nb.h)}，f = ${fmt(nb.candidate_f)}</p>
          <p class="muted-note">之前没有记录 → <strong>直接加入开放集</strong>，父节点记为 (1, 3)。</p>
        </div>`;
    }

    if (state.checked["0,3"]) {
      const nb = neighbors[1];
      html += `
        <div class="route-card">
          <p class="route-card-title">邻居 (0, 3) —— 新候选更贵（保留旧记录）</p>
          <p class="route-card-formula">候选 g = 2.000 + 1.000 = ${fmt(nb.candidate_g)} &gt; 已有 g = ${fmt(nb.existing_g)}（从 (1, 2) 斜走而来）</p>
          <p class="muted-note">经 (1, 3) 绕过来更远 → <strong>保留 g = ${fmt(nb.existing_g)}、f = ${fmt(nb.existing_f)}</strong>，父节点仍是 (1, 2)。</p>
        </div>`;
    }

    if (state.checked["1,4"] || state.activeNeighbor === "1,4") {
      html += `
        <div class="route-card route-update">
          <p class="route-card-title">邻居 (1, 4) —— 两条到达路线正面交锋</p>
          <p class="route-card-formula">旧记录（经 (2,3) 斜绕）：old_g = ${fmt(nb14.existing_g)}，h = ${fmt(nb14.h)}，old_f = ${fmt(nb14.existing_f)}<br>新候选（经 (1,3) 直走）：cand_g = 2.000 + 1.000 = ${fmt(nb14.candidate_g)}，h = ${fmt(nb14.h)}</p>
        </div>`;

      html += `
        <section class="panel-block">
          <p class="panel-label">判断 (1, 4) 的处理方式</p>
          <p class="prompt">候选 <code>cand_g = 3.000</code>，旧记录 <code>old_g = 3.828</code>，(1, 4) 应该怎样更新？</p>
          <div class="choice-row stacked">
            <button class="choice ${state.updateChoice === "keep" ? "is-wrong" : ""}" type="button" data-action="relax-choice" data-value="keep">保留旧记录 g = 3.828，因为 (1, 4) 已经在开放集里了</button>
            <button class="choice ${updateDone ? "is-correct" : ""}" type="button" data-action="relax-choice" data-value="update">改小：g 降为 3.000，h = 5.000 不变，f 降为 8.000，父节点改为 (1, 3)</button>
          </div>
        </section>`;

      if (!updateDone) {
        html += `<div class="hint-row"><button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button></div>`;
      } else if (state.updateChoice === "update") {
        const msg =
          "沿左侧直走三步上来只需 <code>g = 3.000</code>，比先前从 <code>(2, 2) → (2, 3)</code> 斜绕过来的 <code>3.828</code> 省了 <code>0.828</code>。因为格子仍是 <code>(1, 4)</code>，<code>h = 5.000</code> 不变，<code>f</code> 同步从 <code>8.828</code> 降为 <code>8.000</code>，父节点改为 <code>(1, 3)</code>。";
        html += state.helpUsed
          ? callout("neutral", `<strong>(1, 4) 会被改小更新。</strong>${msg}`)
          : callout("correct", `<strong>对。</strong>${msg}`);
      } else {
        html += callout(
          "wrong",
          "<strong>开放集里的记录还没最终确定。</strong><code>3.000 &lt; 3.828</code>，如果保留旧值就会忽略更便宜的直走路线；应更新为 <code>g = 3.000, f = 8.000</code>，父节点改为 <code>(1, 3)</code>。"
        );
      }
    }

    const allThreeSeen = state.checked["0,4"] && state.checked["0,3"] && updateDone;
    if (allThreeSeen) {
      html += whyBlock(
        "<p>松弛规则只有一条主线：比较到达同一邻居的<strong>候选 g 与已有 g</strong>——无记录则加入，候选更小则替换并改写父节点，否则保留。</p><p>节点位置与终点位置都没变，所以松弛<strong>绝不会改变 h</strong>；<code>f = g + h</code> 的下降完全来自更便宜的新路线拉低了 <code>g</code>。</p>"
      );
      html += deepDiveHtml(
        "再深入一点：已经进入关闭集的邻居为什么直接跳过？",
        "本仓库 <code>a_star.py</code> 对已在 <code>closed_set</code> 中的邻居直接跳过。因为默认欧氏距离满足三角不等式 <code>h(u) ≤ c(u, v) + h(v)</code>（称为一致性 / 单调性），节点第一次以最小 <code>f</code> 被弹出时，它的 <code>g</code> 就已经不可能是次优值，无需重新打开。"
      );
      html += checkHtml(index, state);
    }

    html += messageHtml(state.canvasMessage);
    html += hintHtml(index, state);
    html += footerHtml(index);
    dom.coachContent.innerHTML = html;
  }

  /* ---------- Chapter 5: Goal Discovered vs Popped ---------- */

  function renderChapter5(index, state) {
    const { ctx, width, height } = DRAW.prepareCanvas(dom.sceneCanvas);
    hitLayout = null;
    let html = questionHtml(index);

    if (state.scene === "mini") {
      DRAW.drawGoalMiniGraph(ctx, { x: 0, y: 0, w: width, h: height }, { popped: state.miniPopped });
      setScene({
        kicker: "先看一张四节点小图",
        title: state.miniPopped ? "弹出 B 后：终点 G 被改小并正式弹出" : "终点 G 刚进入开放集，现在能停吗？",
        caption: "所有节点的 h 都不高估真实剩余代价（h(A)=1≤4，h(B)=1≤1，h(G)=0）。",
        legend: [
          { swatch: "swatch-settled", label: "已展开" },
          { swatch: "swatch-open", label: "开放集候选" },
          { swatch: "swatch-current", label: "当前弹出节点" },
          { swatch: "swatch-path", label: "最终最优路径" },
        ],
      });

      html += purposeBlock(
        "先在四节点小图上看清“终点刚进开放集为什么还可能被改小”，再切回 8 × 6 基础地图完成终点弹出与路径回溯。"
      );
      html += callout(
        "neutral",
        "已展开 <code>S</code> 与 <code>A(f=2.0)</code>。刚通过慢路 <code>A → G</code>（边权 4）发现了终点 <code>G</code>，记入开放集：<code>g(G) = 5.0, h(G) = 0.0, f(G) = 5.0</code>；同时开放集中还有节点 <code>B(g=2.0, h=1.0, f=3.0)</code>。"
      );

      if (state.miniStopChoice === null) {
        html += `<p class="prompt">终点 G 已经在开放集里了（<code>f = 5.0</code>）。此时能立刻停止并返回 <code>S → A → G</code> 吗？</p>`;
        html += `
          <div class="choice-row stacked">
            <button class="choice" type="button" data-action="mini-stop" data-value="stop">可以立刻停止，因为已经连上终点 G 了</button>
            <button class="choice" type="button" data-action="mini-stop" data-value="wait">不能停，开放集里还有 f = 3.0 更小的节点 B 尚未展开</button>
          </div>
          <div class="hint-row"><button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button></div>`;
      } else if (!state.miniPopped) {
        if (state.miniStopChoice === "wait") {
          const msg =
            "虽然 <code>G</code> 已被发现，但它的 <code>f(G) = 5.0</code> 还不是开放集最小；<code>B</code> 的 <code>f(B) = 3.0 &lt; 5.0</code>，说明经由 <code>B</code> 全程预计只需 <code>3.0</code>，必须先展开 <code>B</code>。";
          html += state.helpUsed
            ? callout("neutral", `<strong>不能立刻停。</strong>${msg}`)
            : callout("correct", `<strong>对，不能停。</strong>${msg}`);
        } else {
          html += callout(
            "wrong",
            "<strong>现在停会拿到次优解！</strong><code>S → A → G</code> 代价高达 <code>5.0</code>，而开放集中 <code>B</code> 的 <code>f = 3.0 &lt; 5.0</code>，说明还可能有更便宜的路线没走完。"
          );
        }
        html += `<div class="action-row"><button class="button primary" type="button" data-action="advance-mini">继续展开最小 f 节点 B →</button></div>`;
      } else {
        html += callout(
          "correct",
          "<strong>看到了吗？</strong>弹出 <code>B(f = 3.0)</code> 后，快路 <code>B → G</code>（边权 1）算出候选代价 <code>2.0 + 1.0 = 3.0 &lt; 5.0</code>，把 <code>G</code> 更新为 <code>f = 3.0</code>（父节点改为 <code>B</code>）。下一步 <code>G</code> 作为开放集最小 <code>f</code> 被弹出，才拿到真正最优路径 <code>S → B → G（代价 3.0）</code>！"
        );
        html += `<div class="action-row"><button class="button primary" type="button" data-action="to-base-goal">切到 8 × 6 基础地图：弹出终点并回溯路径 →</button></div>`;
      }

      html += hintHtml(index, state);
      html += footerHtml(index);
      dom.coachContent.innerHTML = html;
      return;
    }

    // Scene === "base": 8x6 grid goal discovery -> pop -> path reconstruction
    const disc = B.goal_discovery;
    const popped = B.goal_popped;

    if (!state.basePopped) {
      DRAW.drawBaseMap(ctx, { x: 0, y: 0, w: width, h: height }, {
        settled: disc.settled,
        open: disc.open,
        current: disc.discovered_from,
        rings: [{ cell: B.goal, color: C.candidate, dash: [5, 4], width: 2.6 }],
        valueMode: "f",
      });
      setScene({
        kicker: "基础地图 · 第 14 次展开后",
        title: "终点 G(6, 4) 刚进入开放集",
        caption: "展开 (5, 3) 时发现了终点 G(f = 7.657)，但 G 还在开放集队列中等待被选中弹出。",
        legend: [
          { swatch: "swatch-settled", label: "已展开（14 个）" },
          { swatch: "swatch-open", label: "开放集（含终点 G）" },
          { swatch: "swatch-current", label: "刚展开的 (5, 3)" },
        ],
      });
    } else if (!state.pathShown) {
      DRAW.drawBaseMap(ctx, { x: 0, y: 0, w: width, h: height }, {
        settled: popped.settled_with_goal,
        open: popped.open_remaining,
        current: B.goal,
        labels: [{ cell: B.goal, text: "7.657", color: C.settledText }],
        valueMode: "f",
      });
      setScene({
        kicker: "基础地图 · 第 16 次选择",
        title: "终点 G(6, 4) 作为最小 f 被弹出！",
        caption: "其余 20 个未展开开放节点的 f 全部 ≥ 7.708，搜索安全终止。",
        legend: [
          { swatch: "swatch-settled", label: "已展开（共 16 个）" },
          { swatch: "swatch-open", label: "剩余开放集（f ≥ 7.708）" },
          { swatch: "swatch-current", label: "弹出终点 G" },
        ],
      });
    } else {
      DRAW.drawBaseMap(ctx, { x: 0, y: 0, w: width, h: height }, {
        settled: popped.settled_with_goal,
        open: [],
        path: B.path,
        valueMode: "none",
      });
      setScene({
        kicker: "路径还原",
        title: "沿父节点链回溯最短路径",
        caption: "总代价 = 2 + 4√2 ≈ 7.657，共选择 16 个节点（同图无启发式需 41 个）。",
        legend: [
          { swatch: "swatch-settled", label: "已展开（16 个）" },
          { swatch: "swatch-path", label: "最短路径（代价 7.657）" },
          { swatch: "swatch-obstacle", label: "障碍墙" },
        ],
      });
    }

    html += purposeBlock("回到 8 × 6 基础地图，完成终点从“进入开放集”到“作为最小 f 弹出”并沿父节点回溯路径。");

    if (!state.basePopped) {
      html += callout(
        "neutral",
        "第 14 次展开 <code>(5, 3)</code> 时，终点 <code>(6, 4)</code> 首次进入开放集（<code>g = 7.657, h = 0.000, f = 7.657</code>）。仓库 <code>a_star.py</code> 不会在邻居循环里提前退出，而是继续按规则取最小 <code>f</code>（先检查更早入队且并列 <code>f = 7.657</code> 的 <code>(6, 3)</code>）。"
      );
      html += `<div class="action-row">
        <button class="button primary" type="button" data-action="pop-base-goal">推进到终点被弹出 →</button>
        <button class="button ghost small" type="button" data-action="back-mini">← 回看四节点小图</button>
      </div>`;
    } else if (!state.pathShown) {
      html += callout(
        "correct",
        "<strong>终点被弹出了（第 16 次选择）。</strong>此时 <code>f(G) = g(G) = 7.657</code> 是开放集中的最小值（其余 20 个开放节点最小也是 <code>(0, 1)</code> 的 <code>7.708</code>），结合欧氏距离 <code>h</code> 不高估剩余代价，<code>7.657</code> 确定为全局最短距离。"
      );
      html += `<div class="action-row">
        <button class="button primary" type="button" data-action="trace-base-path">沿父节点回溯最短路径</button>
        <button class="button ghost small" type="button" data-action="back-mini">← 回看四节点小图</button>
      </div>`;
    } else {
      html += callout(
        "neutral",
        `<strong>最终路径：</strong>${pathText(B.path)}<br>父节点回溯链：${B.path
          .slice()
          .reverse()
          .map(cellText)
          .join(" ← ")}<br>总移动代价 = <code>2 × 1 + 4 × √2 ≈ ${fmt(B.path_cost)}</code>。`
      );
      html += whyBlock(
        "<p>终点处 <code>h(G) = 0</code>，所以 <code>f(G) = g(G)</code>。只要 <code>h</code> 对所有节点都<strong>不高估</strong>真实剩余代价，任何尚未走完的更优路径在开放集里的代表节点 <code>u</code> 必然满足 <code>f(u) ≤ 最优总代价 &lt; g(G) = f(G)</code>——那就一定会先弹出 <code>u</code>，轮不到 <code>G</code> 弹出。反过来，一旦轮到 <code>G</code> 以最小 <code>f</code> 弹出，就证明不存在更便宜的路径了。</p>"
      );
      html += deepDiveHtml(
        "再深入一点：为什么基础栅格图上 G 刚入队就已经是 7.657？",
        "在等权 8 邻域栅格配合默认欧氏距离（<code>w = 1.0</code>）时，终点相邻一步的真实边权（<code>1</code> 或 <code>√2</code>）恰好等于该邻居的欧氏距离 <code>h</code>，所以 <code>G</code> 首次入队时 <code>f(G)</code> 恰好等于父节点的 <code>f</code>。但只要换成非均匀地形代价（如泥地、上坡）或一般边权图，就会出现前半段四节点图里“刚入队是 5.0、弹出前被改成 3.0”的情形——因此 A* 必须统一在<strong>弹出终点</strong>时停止。"
      );
      html += `<div class="action-row"><button class="button ghost small" type="button" data-action="back-mini">← 回看四节点小图</button></div>`;
      html += checkHtml(index, state);
    }

    html += hintHtml(index, state);
    html += footerHtml(index);
    dom.coachContent.innerHTML = html;
  }

  /* ---------- Chapter 6: Heuristic Weight Double-Edged Sword ---------- */

  function summaryHtml() {
    return `
      <section class="summary-card" aria-labelledby="summary-title">
        <p class="eyebrow">规则卡</p>
        <h2 id="summary-title">A* 的三句话</h2>
        <ol class="summary-list">
          <li>每个候选节点同时算已知代价 <code>g</code> 与剩余估计 <code>h</code>，每次从开放集弹出 <code>f = g + h</code> 最小的节点展开。</li>
          <li>松弛邻居只比较到达代价 <code>g</code>：新路线更便宜时更新 <code>g</code>、<code>f</code> 与父节点，节点自身的 <code>h</code> 不变。</li>
          <li>当 <code>h</code> 不高估真实剩余代价时，终点被弹出即保证路径最优；放大 <code>h</code> 往往减少扩展，但可能牺牲最优性。</li>
        </ol>
        <div class="next-lesson">
          <strong>下一步：</strong>按认知顺序，下一课进入路径跟踪——<a class="inline-link" href="../pure-pursuit/index.html" data-external="true">第 3 课：Pure Pursuit</a>（已知参考路径后怎样控制车辆转向）；也可回看先修课 <a class="inline-link" href="../dijkstra/index.html" data-external="true">Dijkstra</a> 对比两者的搜索骨架。
        </div>
        <div class="action-row" style="margin-top: 12px;">
          <button class="button ghost small" type="button" data-action="go-overview">回到概览</button>
        </div>
      </section>`;
  }

  function renderChapter6(index, state) {
    const answered = state.prediction !== null;
    const runs = DATA.weight_experiments;
    const { ctx, width, height } = DRAW.prepareCanvas(dom.sceneCanvas);
    DRAW.drawWeightComparison(ctx, { x: 0, y: 0, w: width, h: height }, {
      revealed: answered,
      activeKey: state.activeWeight,
    });
    hitLayout = null;

    setScene({
      kicker: "受控对照实验 · f = g + w · h",
      title: "只改变启发式权重 w（0.0 vs 1.0 默认 vs 2.5 变体）",
      caption: "同一张 8 × 6 地图、同一起终点与竖墙；w ≠ 1.0 明确标为教学变体。",
      legend: [
        { swatch: "swatch-settled", label: "被选中节点（搜索范围）" },
        { swatch: "swatch-path", label: "最优路径（7.657）" },
        { swatch: "swatch-subopt-path", label: "次优路径（8.243）" },
        { swatch: "swatch-candidate", label: "被高估压住的 (2, 1)" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock(
      "在同一地图上固定起点、终点与障碍，只改变启发式权重 w，同时观察“展开节点数”和“最终路径代价”两个指标。"
    );
    html += `<p class="muted-note">已展示左、中两组：<code>w = 0.0</code>（退化为 Dijkstra）选中 41 格、代价 7.657；<code>w = 1.0</code>（仓库默认 A*）只选中 16 格，仍拿到同样的最优代价 7.657。</p>`;
    html += `<p class="prompt">现在把权重调大到 <code>w = 2.5</code>（教学变体，<code>2.5h</code> 会高估剩余代价）。与默认 <code>w = 1.0</code> 相比会发生什么？</p>`;

    html += `
      <div class="choice-row stacked">
        <button class="choice ${state.prediction === "fast_opt" ? "is-wrong" : ""}" type="button" data-action="predict-weight" data-value="fast_opt">展开节点更少，而且一定还能保证找到 7.657 的最优路径</button>
        <button class="choice ${answered ? "is-correct" : ""}" type="button" data-action="predict-weight" data-value="fast_subopt">展开节点更少，但可能错过下方更便宜的绕法，走出代价更大的次优路径</button>
        <button class="choice ${state.prediction === "slow" ? "is-wrong" : ""}" type="button" data-action="predict-weight" data-value="slow">展开节点更多，搜索重新向起点四周铺开</button>
      </div>`;

    if (!answered) {
      html += `<div class="hint-row"><button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button></div>`;
    } else {
      if (state.prediction === "fast_subopt") {
        const msg =
          "<code>w = 2.5</code> 只选中了 <strong>8 个节点</strong>（比默认 A* 的 16 个再少一半！），但路径改从竖墙上方 <code>(3, 5)</code> 绕行，总代价涨到了 <strong>8.243</strong>（比最优路径 <code>7.657</code> 贵了 <code>0.586</code>）。";
        html += state.helpUsed
          ? callout("neutral", `<strong>展开更少，但丢了最优性。</strong>${msg}`)
          : callout("correct", `<strong>对！</strong>${msg}`);
      } else if (state.prediction === "fast_opt") {
        html += callout(
          "wrong",
          "<strong>看右图揭晓的橙色路线！</strong>选中节点确实从 16 个降到了 8 个，但因为 <code>2.5h</code> 高估了剩余代价，算法从墙上方绕出了一条 <code>8.243</code> 的次优路径，丢掉了 <code>7.657</code> 的最优解。"
        );
      } else {
        html += callout(
          "wrong",
          "<strong>方向刚好相反。</strong>增大 <code>w</code> 会让搜索更强烈地朝终点直线冲刺，选中节点数从 16 进一步降到 8（而不是变多），代价是路线总成本升到了 <code>8.243</code>。"
        );
      }

      const activeRun = runs.find((r) => r.key === state.activeWeight) || runs[1];
      html += `
        <div class="weight-tabs" role="tablist" aria-label="查看各权重详情">
          ${runs
            .map(
              (r) => `
              <button class="weight-tab ${r.optimal ? "" : "is-subopt"} ${state.activeWeight === r.key ? "is-active" : ""}" type="button" data-action="select-weight" data-weight="${r.key}">
                <span class="weight-tab-head">${r.title}</span>
                <span class="weight-tab-sub">${r.selected_count} 格 · ${fmt(r.path_cost)}</span>
              </button>`
            )
            .join("")}
        </div>`;

      const fork = runs[2].blocked_optimal_entry;
      const detailNote =
        activeRun.key === "w0"
          ? "权重为 0 时 h ≡ 0，f = g，完全退化为第 1 课的 Dijkstra：向所有方向按代价层级铺开，选中 41 格才碰到终点，保证最优。"
          : activeRun.key === "w1"
            ? "仓库默认实现（w = 1.0）：欧氏距离 h 不高估真实剩余代价，选中格数从 41 降到 16，同时完整保住 7.657 的最优路径。"
            : `教学变体（w = 2.5）：最优路径第一步 (2, 1) 的 f 被放大到 1.000 + 2.5 × 5.000 = ${fmt(fork.f)}，比右上斜冲的 (2, 2)（f = 12.594）更高；直到终点以 f = 8.243 弹出时，(2, 1)（虚线框）仍被压在开放集里未曾展开！`;

      html += `
        <div class="inspect-card">
          <p class="inspect-title">${activeRun.title}（${activeRun.badge}）</p>
          <p class="muted-note" style="color: var(--ink-2); margin-bottom: 6px;">路径：<code>${pathText(activeRun.path)}</code></p>
          <p class="muted-note" style="color: var(--ink-2);">${detailNote}</p>
        </div>`;

      html += whyBlock(
        "<p>启发式是一把双刃剑：太弱（<code>w → 0</code>）像盲搜，扩展太多无关节点；恰当且不高估（<code>w = 1.0</code>）既省去大半无用搜索，又严格保证最优；过强（<code>w &gt; 1</code>，加权 A*）往往搜得更快，却可能把通往真正最短路的入口压在队列后面——<strong>“更快找到路”不等于“找到更好的路”</strong>。</p>"
      );
      html += hintHtml(index, state);
      html += checkHtml(index, state);
      if (state.check.choice !== null || state.check.revealed) {
        html += summaryHtml();
      }
      html += footerHtml(index);
      dom.coachContent.innerHTML = html;
      return;
    }

    html += hintHtml(index, state);
    html += footerHtml(index);
    dom.coachContent.innerHTML = html;
  }

  /* ---------- Dispatch, Canvas Hit-Testing, Actions ---------- */

  function renderChapter(index, state) {
    hitLayout = null;
    dom.sceneCanvas.parentElement.classList.toggle("is-compact", index === 5);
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
    dom.ruleRail.innerHTML = ruleRailHtml(index);
    renderChapter(index, state);
  }

  function drawHero() {
    if (dom.overviewView.classList.contains("is-hidden")) return;
    const { ctx, width, height } = DRAW.prepareCanvas(dom.heroCanvas);
    DRAW.drawOverviewMap(ctx, { x: 0, y: 0, w: width, h: height });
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

  function handleCanvasCell(cell) {
    const index = currentChapter;
    const state = getState(index);

    if (index === 0) {
      const grid = DATA.chapter1_grid;
      if (sameCell(cell, grid.start)) {
        state.canvasMessage = "这是起点 S(1, 1)，点击它周围一圈的相邻格子可查看单步移动代价。";
        state.inspectedCell = null;
      } else {
        const nb = grid.neighbors.find((item) => sameCell(item.cell, cell));
        if (nb) {
          state.inspectedCell = cell;
          state.canvasMessage = "";
        } else {
          state.inspectedCell = null;
          state.canvasMessage = `格子 ${cellText(cell)} 与起点 (1, 1) 不相邻，不能一步直达，需要多步累加。`;
        }
      }
      refreshChapter();
      return;
    }

    if (index === 1) {
      if (!state.started) {
        state.canvasMessage = "请先点击右侧“展开起点 (1, 1)”，让邻居进入开放集。";
        refreshChapter();
        return;
      }
      const openItem = B.after_start.open.find((item) => sameCell(item.cell, cell));
      if (openItem) {
        state.inspected = cell;
        state.canvasMessage = "";
      } else if (sameCell(cell, B.start)) {
        state.canvasMessage = "起点 (1, 1) 已展开：g = 0.000，h = 5.831。请点击周围黄色开放节点。";
      } else if (B.obstacles.some((ob) => sameCell(ob, cell))) {
        state.canvasMessage = "这里是障碍墙，不能作为路径节点进入开放集。";
      } else {
        state.canvasMessage = `格子 ${cellText(cell)} 尚未被发现进入开放集，请点击黄色开放节点。`;
      }
      refreshChapter();
      return;
    }

    if (index === 2) {
      if (state.correct) return;
      const snap = B.before_step_7;
      const openItem = snap.open.find((item) => sameCell(item.cell, cell));
      if (openItem) {
        state.chosen = cell;
        state.correct = sameCell(cell, snap.winner);
        state.helpUsed = false;
        state.canvasMessage = "";
      } else if (snap.settled.some((item) => sameCell(item.cell, cell))) {
        state.canvasMessage = `节点 ${cellText(cell)} 已经在关闭集中（浅蓝色），不会再次被弹出展开。`;
      } else if (B.obstacles.some((ob) => sameCell(ob, cell))) {
        state.canvasMessage = "障碍格不参与开放集比较。";
      } else {
        state.canvasMessage = `节点 ${cellText(cell)} 还没有进入开放集，当前只能从 9 个黄色候选格中选择。`;
      }
      refreshChapter();
      return;
    }

    if (index === 3) {
      const key = cellKey(cell);
      if (key === "0,4" || key === "0,3" || key === "1,4") {
        state.activeNeighbor = key;
        state.checked[key] = true;
        state.canvasMessage = "";
      } else if (sameCell(cell, [1, 3])) {
        state.canvasMessage = "(1, 3) 是当前正在展开的节点（g = 2.000），请点击虚线框出的三个邻居。";
      } else {
        state.canvasMessage = "这一屏重点检查 (0, 4)、(0, 3) 和 (1, 4) 三个代表性邻居，它们覆盖了全部三种松弛结果。";
      }
      refreshChapter();
    }
  }

  function onSceneClick(event) {
    if (mode !== "lesson" || currentChapter === null || !hitLayout) return;
    if (![0, 1, 2, 3].includes(currentChapter)) return;
    const rect = dom.sceneCanvas.getBoundingClientRect();
    const cell = DRAW.cellAtPoint(hitLayout, event.clientX - rect.left, event.clientY - rect.top);
    if (!cell) return;
    handleCanvasCell(cell);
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
      if (action === "route") {
        const route = source.dataset.route;
        state.activeRoute = route;
        if (route === "A") state.seenA = true;
        if (route === "B") state.seenB = true;
        state.canvasMessage = "";
        refreshChapter();
      } else if (action === "compare-route") {
        state.compareChoice = source.dataset.route;
        state.activeRoute = source.dataset.route;
        state.helpUsed = false;
        refreshChapter();
      } else if (action === "show-answer") {
        state.compareChoice = "B";
        state.activeRoute = "B";
        state.helpUsed = true;
        refreshChapter();
      }
      return;
    }

    if (index === 1) {
      if (action === "expand-start") {
        state.started = true;
        state.inspected = [2, 1];
        state.canvasMessage = "";
        refreshChapter();
      } else if (action === "inspect-gh") {
        state.inspected = parseCell(source.dataset.cell);
        state.canvasMessage = "";
        refreshChapter();
      }
      return;
    }

    if (index === 2) {
      if (action === "pick-f-node") {
        handleCanvasCell(parseCell(source.dataset.cell));
      } else if (action === "show-answer") {
        state.chosen = B.before_step_7.winner;
        state.correct = true;
        state.helpUsed = true;
        state.canvasMessage = "";
        refreshChapter();
      }
      return;
    }

    if (index === 3) {
      if (action === "inspect-relax") {
        const key = source.dataset.neighbor;
        state.activeNeighbor = key;
        state.checked[key] = true;
        state.canvasMessage = "";
        refreshChapter();
      } else if (action === "relax-choice") {
        state.checked["1,4"] = true;
        state.activeNeighbor = "1,4";
        state.updateChoice = source.dataset.value;
        state.helpUsed = false;
        refreshChapter();
      } else if (action === "show-answer") {
        state.checked["1,4"] = true;
        state.activeNeighbor = "1,4";
        state.updateChoice = "update";
        state.helpUsed = true;
        refreshChapter();
      }
      return;
    }

    if (index === 4) {
      if (action === "mini-stop") {
        state.miniStopChoice = source.dataset.value;
        state.helpUsed = false;
        refreshChapter();
      } else if (action === "show-answer") {
        state.miniStopChoice = "wait";
        state.helpUsed = true;
        refreshChapter();
      } else if (action === "advance-mini") {
        state.miniPopped = true;
        refreshChapter();
      } else if (action === "to-base-goal") {
        state.scene = "base";
        refreshChapter();
      } else if (action === "back-mini") {
        state.scene = "mini";
        refreshChapter();
      } else if (action === "pop-base-goal") {
        state.basePopped = true;
        refreshChapter();
      } else if (action === "trace-base-path") {
        state.pathShown = true;
        refreshChapter();
      }
      return;
    }

    if (index === 5) {
      if (action === "predict-weight") {
        state.prediction = source.dataset.value;
        state.activeWeight = "w25";
        state.helpUsed = false;
        refreshChapter();
      } else if (action === "show-answer") {
        state.prediction = "fast_subopt";
        state.activeWeight = "w25";
        state.helpUsed = true;
        refreshChapter();
      } else if (action === "select-weight") {
        state.activeWeight = source.dataset.weight;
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
    dom.sceneCanvas.addEventListener("click", onSceneClick);
    window.addEventListener("resize", onResize);
    render({ scroll: false });
  }

  init();
})();
