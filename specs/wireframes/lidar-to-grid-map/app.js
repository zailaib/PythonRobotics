/* Interactive state & seven-chapter guided flow for the LIDAR to Grid Map wireframe.
 * Zero persistence: no localStorage/sessionStorage writes; reload returns to Overview.
 */
(() => {
  "use strict";

  const DATA = window.GRID_MAP_WIREFRAME;
  const DRAW = window.GridMapDraw;

  const RULE_STEPS = [
    "先假设已知位置，读一圈激光",
    "每条射线：沿途标空闲，尽头标障碍",
    "被挡住的背后继续留未知",
    "远处漏掉的细缝再补起来",
  ];

  const CHAPTER_NUMBERS = ["1", "2", "3", "4", "5", "5.5", "6"];
  const chapterNumber = (index) => CHAPTER_NUMBERS[index] || String(index + 1);
  const chapterBadge = (index) => {
    const number = chapterNumber(index);
    return number.includes(".") ? number : `0${number}`;
  };

  const CHAPTERS = [
    {
      id: "three_state_semantics",
      shortTitle: "为什么需要未知",
      title: "为什么地图不能只有“有障碍 / 无障碍”两种状态？",
      question: "在 Dijkstra 和 A* 里地图非白即黑。当激光雷达扫出一圈光时，右侧骰子和圆杯背后的阴影区应该标什么？",
      hint: "点一下“反例：把未知误当空闲”，看红色箭头路线会撞进哪片原本没被激光照到的阴影区。",
      check: {
        prompt: "在自主机器人导航中，把前景障碍物背后的遮挡阴影保留为“未知”，而不是默认当成“空闲”，核心价值是什么？",
        options: [
          "只是为了让地图多一种颜色好看",
          "防止规划器把视线盲区当成安全空地；同时标出已知空地与未知区的交界，告诉探索算法哪里值得换视角补看",
          "把栅格数组的存储体积缩小一半",
        ],
        answer: 1,
        explanation:
          "“没看到障碍”绝不等于“确认没有障碍”！把已知安全区、未知区和障碍分开，规划器才只会走确认安全的格子，探索算法也才知道该去哪里补看。",
      },
    },
    {
      id: "polar_to_grid_index",
      shortTitle: "激光怎么落到格子里",
      title: "激光的角度和距离，怎样落到地图格子？",
      question: "激光给的是方向和距离；地图只认格子。中间要经过哪几步换算？",
      hint: "依次点选 4 束不同方向的激光，看它们怎样从机器人中心落到地图格子；特别注意负坐标怎么被搬进地图。",
      check: {
        prompt: "地图左下角在 -1m，每格 2cm。机器人位于 (0,0)，它会落在 150×100 网格的哪个格子？",
        options: [
          "(0, 0) 左上角",
          "(50, 50)：从 -1m 到 0m 横向、纵向各偏移 1m，正好是 50 格",
          "(150, 100) 右下角",
        ],
        answer: 1,
        explanation:
          "地图下标 (0, 0) 对应最小物理角点 (-1m, -1m)；从 -1m 到 0m 平移了 1m，等于 50 格。这个步骤就是把负坐标搬进非负数组，也能避免负索引绕到数组末尾。",
      },
    },
    {
      id: "bresenham_ray_line",
      shortTitle: "一束激光经过哪些格子",
      title: "一束激光沿途经过哪些格子？",
      question: "从 (4, 4) 到 (6, 10) 连一条斜线，怎样判断它穿过哪些格子？每一步要在两个候选方向里选。",
      hint: "看蓝色虚线穿过 (4, 5) 后已经偏向第 5 列——直接点击画布上的右上对角候选格 (5, 6)！",
      check: {
        prompt: "一束激光从机器人中心射到终点。为什么沿途经过的格子要标成空闲，而不是只标终点？",
        options: [
          "只标终点就够了，沿途格子会被规划器自动忽略",
          "沿途被激光穿过，说明这些格子确认没有障碍；标成空闲，规划器才敢走这一段通道",
          "沿途格子都应该标成障碍",
        ],
        answer: 1,
        explanation:
          "一条射线不仅说明终点有表面，也说明从机器人到终点之间是空的。只标终点会留下中间未知，通道仍不能通行。",
      },
    },
    {
      id: "ray_spokes_vs_flood_fill",
      shortTitle: "远处的未知细缝",
      title: "远处的未知细缝从哪来？怎样补齐？",
      question: "一圈射线都画完后，远处两束之间为什么还会漏出未知细条？怎样把细缝补起来？",
      hint: "打开“紫色高亮 796 处差异格”，观察紫色条纹是不是全都分布在离中心 (50, 50) 超过 0.5m 的外圈区域。",
      check: {
        prompt: "为什么放射状“轮辐未知条纹”只在离激光雷达较远的区域出现，而在中心 (50, 50) 附近从不出现？",
        options: [
          "因为激光飞到远处能量衰减变慢了",
          "激光按固定角间距呈扇形发散：近处弧长小于格子宽度、彼此重叠，远处弧长超过格子宽度、两束之间漏过整列格子",
          "程序画到一定距离后会自动停止",
        ],
        answer: 1,
        explanation:
          "154 束激光按固定角间距散开：在离机器人近的地方，相邻两束之间的距离还不到一格；到了远处，这个距离超过一格，就会漏出未命中的未知细条。",
      },
    },
    {
      id: "progressive_scan_and_shadow",
      shortTitle: "扫一圈如何长成地图",
      title: "扫一圈，地图怎样一点点长出来？",
      question: "当激光从第 1 束转到第 154 束扫完一圈时，前景障碍遮挡、窄缝穿透和墙体膨胀是怎样一步步互相作用的？",
      hint: "点“第 18 束（窄缝穿透！）”，看右侧放大镜里青色虚线怎样恰好从骰子和圆杯之间钻过去照亮后墙。",
      check: {
        prompt: "扫完一圈激光后，圆杯后方仍留有一片未知扇形盲区。在实际移动机器人系统中应如何安全消除这片盲区？",
        options: [
          "写一行代码把全图所有未知格强行替换成空闲格",
          "驱动机器人安全移动到圆杯侧后方的新视点再采集激光帧，通过多视角观测融合消除单视角遮挡",
          "把格子改细 10 倍就能透视圆杯背后",
        ],
        answer: 1,
        explanation:
          "光学视线遮挡是物理几何限制，靠加密网格无法透视障碍背后；唯有结合定位移动视点（主动建图 / SLAM）才能真正看清盲区。",
      },
    },
    {
      id: "resolution_and_angle_density",
      shortTitle: "分辨率 vs 角密度",
      title: "分辨率是一格多宽，角密度是相邻两束的夹角",
      question: "“分辨率”和“雷达角密度”分别指什么？格子大小、空间范围和相邻两束光的夹角，怎样一起决定会不会漏格？",
      hint: "看左边：同一块 3m×2m 区域，格子变小后网格数量怎么变；看右边：只比较相邻两束，不把某一束自己的方向角当成角密度。",
      check: {
        prompt: "同一块 3m×2m 地图，把格子边长从 0.02m 改成 0.01m，激光仍是 154 束。下面哪一项最准确？",
        options: [
          "分辨率就是网格数量；网格数量翻 4 倍，角密度也一起翻 4 倍",
          "分辨率是每格边长；网格从 150×100 变成 300×200；相邻两束的夹角仍约平均 2.34°（角密度关系没变）；远处相邻光束的弧距约 4cm，大于 1cm 格宽，所以更容易漏格",
          "角密度等于一束光自己的方向角；把格子改小会让 154 束光变少",
        ],
        answer: 1,
        explanation:
          "同一物理区域中，边长减半会让行列各翻倍，总格数 ×4；但 154 束光、平均 2.34° 的角间隔没有变。角间隔在远处张开的弧距更大，细格子反而更容易露出射线之间的空隙。",
      },
    },
    {
      id: "resolution_and_flood_leak",
      shortTitle: "格子越细越好吗",
      title: "格子越细越好吗？0.01m 为什么会决堤？",
      question: "把格子切得越细（如 0.01 m）地图就越好用吗？为什么先围后填在更细的格子上会突然“决堤”？",
      hint: "揭示预测后，切到“实验二：0.01m 决堤诊断”，观察右侧像素放大镜里的一条单格裂缝！",
      check: {
        prompt: "在工程中设定二维占据栅格的格子大小时，下列哪项原则最准确？",
        options: [
          "分辨率越小永远越好，哪怕细到 0.1 毫米也没有任何代价",
          "格子大小要匹配激光角密度、通道宽度与算力预算：过粗会粘连窄通道，过细会让内存和搜索量成倍增长，并撕裂射线空隙",
          "格子数值越大（格子越粗），占用的内存反而越多",
        ],
        answer: 1,
        explanation:
          "二维网格边长缩半意味着总格数 ×4（平方律），且格宽一旦小于激光弧长间距就会引发射线漏缝甚至轮廓开裂决堤。",
      },
    },
  ];

  function createInitialChapterStates() {
    return [
      {
        showRaysOnGrid: false,
        binaryMistake: false,
        answer: null,
        helpUsed: false,
        hintOpen: false,
        checkChoice: null,
        checkRevealed: false,
      },
      {
        beamSlot: 0,
        answer: null,
        helpUsed: false,
        hintOpen: false,
        checkChoice: null,
        checkRevealed: false,
      },
      {
        caseKey: "steep",
        pickedId: null,
        stepShown: 7,
        showInflation: true,
        helpUsed: false,
        hintOpen: false,
        checkChoice: null,
        checkRevealed: false,
      },
      {
        showDiffHighlight: true,
        answer: null,
        helpUsed: false,
        hintOpen: false,
        checkChoice: null,
        checkRevealed: false,
      },
      {
        beamCount: 25,
        answer: null,
        helpUsed: false,
        hintOpen: false,
        checkChoice: null,
        checkRevealed: false,
      },
      {
        resoKey55: "res_002",
        hintOpen: false,
        checkChoice: null,
        checkRevealed: false,
      },
      {
        expGroup: "reso",
        resoKey: "res_001",
        leakKey: "ff_001_leak",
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

  function inferenceFigureHtml() {
    const rows = 7;
    const cols = 9;
    const cell = 24;
    const panelTop = 48;
    const panelLeft = 38;
    const panelRight = 338;
    const seed = { r: 3, c: 4 };
    const isRing = (r, c) =>
      (r === 1 || r === 5) && c >= 2 && c <= 6 ||
      (c === 2 || c === 6) && r >= 1 && r <= 5;
    const isInterior = (r, c) => r >= 2 && r <= 4 && c >= 3 && c <= 5;

    const panel = (x, filled, label) => {
      let cells = "";
      for (let r = 0; r < rows; r += 1) {
        for (let c = 0; c < cols; c += 1) {
          let fill = "#fffdf4";
          if (isRing(r, c)) fill = "#bfe8e2";
          else if (isInterior(r, c) && filled) fill = "#99e3da";
          const cx = x + c * cell;
          const cy = panelTop + r * cell;
          cells += `<rect x="${cx}" y="${cy}" width="${cell}" height="${cell}" fill="${fill}" stroke="#dde9f2" stroke-width="0.9" />`;
          if (r === seed.r && c === seed.c) {
            cells += `<circle cx="${cx + cell / 2}" cy="${cy + cell / 2}" r="4" fill="#6d28d9" stroke="#fff" stroke-width="1.5" />`;
          }
        }
      }
      return `
        <text x="${x}" y="29" fill="#39465e" font-size="16" font-weight="700">${label}</text>
        ${cells}
      `;
    };

    return `
      <figure class="inference-card">
        <figcaption>执行规则：从种子能连到的内部 0.5 会被改判</figcaption>
        <svg viewBox="0 0 620 232" role="img" aria-label="左边填之前，围栏内是未知格；右边填之后，从种子能连通到的内部未知格改判为空闲，围栏外仍保持未知">
          <rect x="0" y="0" width="620" height="232" fill="#fbfdff" />
          ${panel(panelLeft, false, "填之前")}
          ${panel(panelRight, true, "填之后")}
          <path d="M 288 128 L 326 128" stroke="#0f766e" stroke-width="2" />
          <path d="M 326 128 L 318 121 L 318 135 Z" fill="#0f766e" />
        </svg>
        <p>绿色是 0.0 空闲格围栏（不是 1.0 障碍墙），米色是 0.5 未知，紫点是种子。这张图只说明算法怎样改判，不说明它凭什么知道这些格是空闲：0.5 并没有被直接测到为空旷。“先围后填”模式预设了“围栏闭合、内部为空闲”，再把这个假设当作结果写进地图。若内部有未扫到的障碍，它也会被错判成空旷；围栏缺一格则会漏到外面。</p>
      </figure>`;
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
        feedback = `<div class="check-feedback">${callout("wrong", "<strong>再想一想：</strong>结合左侧栅格色彩与遮挡几何对照，可重选或点击“先看解释”。")}</div>`;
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
    if (index === 0) return 2;
    if (index === 1) return 0;
    if (index === 2) return 1;
    if (index === 3) return 3;
    if (index === 4) return 2;
    return 3;
  }

  function renderRuleRail(stepIdx) {
    dom.ruleRail.innerHTML =
      `<span class="rule-rail-title">栅格建图流水线</span>` +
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
          <span class="roadmap-number">${chapterBadge(idx)}</span>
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
          <span class="chapter-index">${chapterBadge(idx)}</span>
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

    const m = DATA.default_maps.flood_fill.meta;
    setScene({
      kicker: "实测桌面激光数据 lidar01.csv · 154 束极坐标扫描",
      title: "从激光测距扇面到“空闲 0.0 / 未知 0.5 / 占据 1.0”三态地图",
      caption: "注意右侧近处小骰子与圆杯背后投下的两道未知阴影。",
      legend: [
        { swatch: "swatch-sensor", label: "激光雷达原点 (0,0)" },
        { swatch: "swatch-free", label: "空闲可通行 0.0" },
        { swatch: "swatch-unk", label: "未知遮挡区 0.5" },
        { swatch: "swatch-occ", label: "占据障碍物 1.0" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock("对照原始激光扇面与三态栅格图，切换对比“保留 0.5 未知阴影”与“误把未知当空闲 0.0”的后果。");

    html += `
      <div class="toggle-row">
        <button class="toggle-pill ${!state.binaryMistake ? "is-active" : ""}" type="button" data-action="ch1-mode" data-mistake="0">
          ✓ 正确三态地图 (0.0 / 0.5 / 1.0)
        </button>
        <button class="toggle-pill ${state.binaryMistake ? "is-active" : ""}" type="button" data-action="ch1-mode" data-mistake="1">
          反例：把未知误当空闲 0.0
        </button>
        <button class="toggle-pill ${state.showRaysOnGrid ? "is-active" : ""}" type="button" data-action="ch1-rays">
          ${state.showRaysOnGrid ? "✓ 叠加激光视线" : "叠加激光视线"}
        </button>
      </div>

      <div class="inspect-card">
        <p class="inspect-title">150 × 100 占据栅格三态统计（分辨率 0.02 m）</p>
        <dl class="inspect-grid">
          <div><dt>总栅格数 (3.0m × 2.0m)</dt><dd>${m.total_cells.toLocaleString()} 格</dd></div>
          <div><dt>已确认空闲格 (0.0)</dt><dd>${m.free_cells.toLocaleString()} 格 (24.5%)</dd></div>
          <div><dt>障碍占据格 (1.0)</dt><dd>${m.occupied_cells.toLocaleString()} 格 (3.2%)</dd></div>
          <div><dt>未探测/遮挡盲区 (0.5)</dt><dd>${m.unknown_cells.toLocaleString()} 格 (72.3%)</dd></div>
        </dl>
      </div>`;

    const answered = state.answer !== null;
    html += `
      <section class="panel-block">
        <p class="panel-label">单束激光物理事实判断</p>
        <p class="prompt">一束激光从雷达中心 <code>(0, 0)</code> 射出，在 <code>0.33 m</code> 处打中圆杯表面反射回来。这束光一共提供了哪三段空间信息？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.answer === "all_free" ? "is-wrong" : ""}" type="button" data-action="ch1-answer" data-value="all_free">只说明 0.33 m 有障碍，0.33 m 后面既然没回波就肯定全是安全空地</button>
          <button class="choice ${answered ? "is-correct" : ""}" type="button" data-action="ch1-answer" data-value="three_zones">0 ~ 0.33 m 沿途无遮挡（空闲 0.0）；0.33 m 终点有表面（占据 1.0）；0.33 m 后方被圆杯挡住视线，保持未知（0.5）</button>
        </div>
      </section>`;

    if (!answered) {
      html += `<div class="hint-row"><button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button></div>`;
    } else {
      const msg =
        "建图的第一铁律就是<strong>诚实区分“看见是空的 (0.0)”与“根本没看见 (0.5)”</strong>！全图在建图前统一初始化为 <code>0.5</code>，只有真正被光束穿过的格子才有资格降为 <code>0.0</code>。";
      if (state.answer === "three_zones") {
        html += state.helpUsed
          ? callout("neutral", `<strong>一条射线切出三种状态。</strong>${msg}`)
          : callout("correct", `<strong>非常清晰！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>圆杯背后完全可能藏着另一只杯子或桌沿悬崖！</strong>${msg}`);
      }
      html += whyBlock(
        "<p>衔接前两课：把本课生成的三态栅格交给 <strong>Dijkstra / A*</strong> 时，保守导航会把已知障碍和未知区都禁止通行；而自主探索机器人则会专门以已知空地与未知区的交界作为下一个前往观察的目标点。</p>"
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

    const beamLabels = [
      { title: "第 6 束 (近处骰子)", sub: "方向 14.8°, 距离 0.265m" },
      { title: "第 18 束 (穿过窄缝)", sub: "方向 44.5°, 距离 0.746m" },
      { title: "第 35 束 (下方远墙)", sub: "方向 88.9°, 距离 1.001m" },
      { title: "第 99 束 (左上负向)", sub: "方向 233.9°, 距离 1.021m" },
    ];

    setScene({
      kicker: "把激光读数落到地图上",
      title: "激光的方向和距离，怎样变成地图上的行和列？",
      caption: "先把地图左下角对齐到 0，再看横向、纵向各走多少格。",
      legend: [
        { swatch: "swatch-sensor", label: "机器人位置 ↔ 地图中心" },
        { swatch: "swatch-diff", label: "当前选中激光的落点格" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock("切换 4 束不同方向的实测激光，看一个方向加距离怎样落到地图格子；特别注意坐标变成负数时怎么搬进地图。没看清平移，可以先走 <a class=\"inline-link\" href=\"../map-coordinates/index.html\">8.5 地图坐标桥</a>。");

    html += `
      <div class="preset-tabs four">
        ${beamLabels
          .map(
            (bl, i) => `
          <button class="preset-tab ${state.beamSlot === i ? "is-active" : ""}" type="button" data-action="ch2-beam" data-slot="${i}">
            <span class="preset-tab-title">${bl.title}</span>
            <span class="preset-tab-sub">${bl.sub}</span>
          </button>`
          )
          .join("")}
      </div>

      <div class="inspect-card">
        <p class="inspect-title">这张地图的范围和格子大小</p>
        <dl class="inspect-grid">
          <div><dt>上下方向范围</dt><dd>-1.0m 到 +2.0m → 150 行</dd></div>
          <div><dt>左右方向范围</dt><dd>-1.0m 到 +1.0m → 100 列</dd></div>
          <div><dt>机器人所在的格子</dt><dd>(0,0) 落在 (50, 50) 格</dd></div>
          <div><dt>每格大小</dt><dd>2cm × 2cm</dd></div>
        </dl>
      </div>`;

    const answered = state.answer !== null;
    html += `
      <section class="panel-block">
        <p class="panel-label">负坐标平移判断</p>
        <p class="prompt">切到“第 99 束（左上方向）”时，激光落点在机器人左上方，横向和纵向的米数都是负的。为什么不能把负数直接当地图下标？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.answer === "python_neg" ? "is-wrong" : ""}" type="button" data-action="ch2-answer" data-value="python_neg">直接用负下标更好，程序会自动把它放在地图正中间</button>
          <button class="choice ${answered ? "is-correct" : ""}" type="button" data-action="ch2-answer" data-value="shift_origin">激光向四周扫描一定会有负坐标；先把地图最小角点搬到 0，才能得到合法的非负行列号，否则负下标会绕到数组末尾，把左上墙画到右下角</button>
        </div>
      </section>`;

    if (!answered) {
      html += `<div class="hint-row"><button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button></div>`;
    } else {
      const msg =
        "如果直接让负数当下标，程序不会报错，而会把它当成从数组末尾倒着数，结果地图折返错乱。把地图最小边界先搬到 0 才安全；另外外扩一圈边界，也保证终点往右下多标一格时不会越界。";
      if (state.answer === "shift_origin") {
        html += state.helpUsed
          ? callout("neutral", `<strong>坐标平移防环绕越界。</strong>${msg}`)
          : callout("correct", `<strong>完全正确！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>Python 负下标会静默绕回数组尾部把地图撕裂！</strong>${msg}`);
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

    const caseObj = DATA.chapter3_bresenham[state.caseKey] || DATA.chapter3_bresenham.steep;
    const tr = caseObj.trace;
    const revealed = state.pickedId !== null;
    const shownIdx = Math.min(tr.steps.length - 1, (revealed ? state.stepShown : 2) - 1);
    const curStep = tr.steps[shownIdx];

    setScene({
      kicker: "一束斜线经过哪些格子",
      title: "直接点击候选格：预测这条斜线下一步跨向哪格",
      caption: "已经走过的格子里会显示当前整数误差；误差越过半格，斜线就往次轴跨一格。",
      legend: [
        { swatch: "swatch-sensor", label: "激光起点与理想几何斜线" },
        { swatch: "swatch-free", label: "沿途经过的空闲格" },
        { swatch: "swatch-occ", label: "终点与 2×2 膨胀占据块" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock("先在 13×13 网格画布上点击预测第 3 步点亮的格子，再单步看整数误差怎样决定跨格；终点 2×2 膨胀放在再深入里。");

    html += `
      <div class="preset-tabs">
        <button class="preset-tab ${state.caseKey === "steep" ? "is-active" : ""}" type="button" data-action="ch3-case" data-case="steep">
          <span class="preset-tab-title">案例 A：陡斜束 (4,4)→(6,10)</span>
          <span class="preset-tab-sub">射线算例 · 纵向主步进</span>
        </button>
        <button class="preset-tab ${state.caseKey === "gentle" ? "is-active" : ""}" type="button" data-action="ch3-case" data-case="gentle">
          <span class="preset-tab-title">案例 B：缓斜束 (2,3)→(10,6)</span>
          <span class="preset-tab-sub">横向主步进 · 共 9 格</span>
        </button>
      </div>`;

    html += `
      <section class="panel-block">
        <p class="panel-label">点击画布紫色格子或下方按钮预测第 3 格</p>
        <div class="choice-row">
          ${caseObj.candidates
            .map((c) => {
              let cls = "choice";
              if (revealed) {
                if (c.id === caseObj.correct_id) cls += " is-correct";
                else if (c.id === state.pickedId) cls += " is-wrong";
              }
              return `<button class="${cls}" type="button" data-action="ch3-pick" data-id="${c.id}">${c.label}</button>`;
            })
            .join("")}
        </div>
      </section>`;

    if (!revealed) {
      html += `<div class="hint-row"><button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button></div>`;
    } else {
      const targetCell = caseObj.candidates.find((c) => c.id === caseObj.correct_id).cell;
      const s1 = tr.steps[1];
      const msg =
        `在第 2 格 <code>(${s1.cell[0]}, ${s1.cell[1]})</code> 处，整数误差 <code>error = ${s1.err_before} - ${tr.minor_span} = ${s1.err_after_sub} &lt; 0</code>！一旦跌破 0 说明理想射线偏离已超过半格宽，因此次轴立即跨一步到达对角格 <strong>(${targetCell[0]}, ${targetCell[1]})</strong>，同时 <code>error += ${tr.major_span}</code> 恢复为 <code>${s1.err_next}</code>！`;

      if (state.pickedId === caseObj.correct_id) {
        html += state.helpUsed
          ? callout("neutral", `<strong>误差跌破零即跨列。</strong>${msg}`)
          : callout("correct", `<strong>点击命中！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>差一点！理想蓝虚线已经越过格子中线了。</strong>${msg}`);
      }

      html += `
        <div class="action-row">
          <button class="button ghost small" type="button" data-action="ch3-step" data-delta="-1" ${state.stepShown <= 1 ? "disabled" : ""}>← 上一格</button>
          <button class="button primary small" type="button" data-action="ch3-step" data-delta="1" ${state.stepShown >= tr.steps.length ? "disabled" : ""}>下一格 →</button>
          <button class="button quiet small" type="button" data-action="ch3-all">显示全束 (${tr.steps.length} 格)</button>
        </div>

        <div class="toggle-row">
          <button class="toggle-pill ${state.showInflation ? "is-active" : ""}" type="button" data-action="ch3-inflate">
            ${state.showInflation ? "✓ 显示终点 2×2 占据块膨胀" : "显示终点 2×2 占据块膨胀"}
          </button>
        </div>

        <div class="inspect-card">
          <p class="inspect-title">第 ${shownIdx + 1} / ${tr.steps.length} 格整数账本 · 坐标 (${curStep.cell[0]}, ${curStep.cell[1]})</p>
          <dl class="inspect-grid">
            <div><dt>主轴跨度 / 次轴跨度</dt><dd>dx = ${tr.major_span}, |dy| = ${tr.minor_span} (${tr.is_steep ? "陡斜交换轴" : "缓斜原轴"})</dd></div>
            <div><dt>本步减前误差 err</dt><dd>${curStep.err_before}</dd></div>
            <div><dt>减去 |dy| 后误差</dt><dd>${curStep.err_after_sub} ${curStep.jumped ? "(< 0 触发次轴跨格!)" : "(≥ 0 保持同列)"}</dd></div>
            <div><dt>补偿后带入下一步 err</dt><dd>${curStep.err_next}</dd></div>
          </dl>
        </div>`;

      html += deepDiveHtml(
        "再深入一点：为什么 Bresenham 连一个小数点都不用算？",
        "把浮点斜率累加 <code>m = |dy| / dx</code>（每次加 <code>m</code>，超过 <code>0.5</code> 就进位减 <code>1</code>）两边同乘以 <code>dx</code>，再把原点平移 <code>int(dx / 2)</code>，所有判断就等价变成了纯整数减法 <code>error -= |dy|</code> 与 <code>error &lt; 0</code>！一帧 154 束激光擦除数千格只需微秒级时间。"
      );
      html += deepDiveHtml(
        "再深入一点：终点为什么还要向右下多标一个 2×2 块？",
        "相邻两束激光的落点可能只隔一个斜对角；如果只把单颗终点标成障碍，8 邻域寻路就可能从墙缝的对角空隙钻过去。源码把终点、右邻、下邻和右下邻都标成占据，形成更稳妥的闭合墙体。"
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

    const dm = DATA.default_maps;
    setScene({
      kicker: "两种画法同屏对照",
      title: "左：一束一束画 / 右：先围一圈，再填里面",
      caption: "可开关紫色图层，定位全部 796 个放射状条纹空洞。",
      legend: [
        { swatch: "swatch-free", label: "空闲" },
        { swatch: "swatch-unk", label: "未知" },
        { swatch: "swatch-occ", label: "占据" },
        { swatch: "swatch-diff", label: "796 处远端轮辐条纹空洞" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock("在 0.02m 分辨率下对比一束一束画和先围后填两种画法，开关紫色差异层，查明 796 个细缝空洞的成因。先围后填还不熟的话，先走 <a class=\"inline-link\" href=\"../flood-fill-bridge/index.html\">8.6 围栏与区域填充</a>。");
    html += callout(
      "neutral",
      "<strong>先分清测量、假设和执行：</strong>远处的细缝是上一轮激光采样没有命中的格子，所以在初始地图里仍是未知。先围后填不会再发射激光，邻域扩散只是执行方式；这个模式真正的依据是一个前提——0.0 围栏闭合，且围栏内部为空闲。这里的围栏不是 1.0 障碍墙，而是相邻激光终点之间的 0.0 空闲格连成的临时轮廓；真正的 1.0 障碍最后才画。若内部有未扫到的障碍，或围栏有缺口，这个前提就会出错。"
    );
    html += inferenceFigureHtml();

    html += `
      <div class="toggle-row">
        <button class="toggle-pill ${state.showDiffHighlight ? "is-active" : ""}" type="button" data-action="ch4-diff">
          ${state.showDiffHighlight ? "✓ 紫色高亮 796 处条纹差异格" : "紫色高亮 796 处条纹差异格"}
        </button>
      </div>

      <div class="inspect-card">
        <p class="inspect-title">0.02 m 默认分辨率下两模式逐格比对（共 15,000 格）</p>
        <dl class="inspect-grid">
          <div><dt>一束一束画</dt><dd>空闲 ${dm.ray.meta.free_cells} · 占据 ${dm.ray.meta.occupied_cells}</dd></div>
          <div><dt>先围后填</dt><dd>空闲 ${dm.flood_fill.meta.free_cells} · 占据 ${dm.flood_fill.meta.occupied_cells}</dd></div>
          <div><dt>先围后填补齐的细缝</dt><dd>+${dm.sliver_hole_count} 格（全在 r &gt; 0.5m 外圈）</dd></div>
          <div><dt>有没有漏到围栏外</dt><dd>没有（围栏完整闭合）</dd></div>
        </dl>
      </div>`;

    const answered = state.answer !== null;
    html += `
      <section class="panel-block">
        <p class="panel-label">先围后填的判断</p>
        <p class="prompt">先把相邻激光终点用空闲格围一圈，再从里面把未知格填成空闲。为什么填充不会冲出这圈边界？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.answer === "max_dist" ? "is-wrong" : ""}" type="button" data-action="ch4-answer" data-value="max_dist">因为程序最多只允许往外扩散 30 步</button>
          <button class="choice ${answered ? "is-correct" : ""}" type="button" data-action="ch4-answer" data-value="zero_fence">先围的那圈格子已经是空闲格；填充只进入仍然未知的格子，碰到空闲或障碍就停下，所以不会越界</button>
        </div>
      </section>`;

    if (!answered) {
      html += `<div class="hint-row"><button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button></div>`;
    } else {
      const msg =
        "填充时全图先设为未知，接着把相邻落点连成一圈空闲格；然后只从‘仍然未知’的格子往外填，已经标成空闲或障碍的格子会挡住扩散。也正因如此，一旦那圈围栏出现 1 格缺口，就会引发第 6 章的决堤事故。";
      if (state.answer === "zero_fence") {
        html += state.helpUsed
          ? callout("neutral", `<strong>已访问态 0.0 兼作边界。</strong>${msg}`)
          : callout("correct", `<strong>洞察入微！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>没有任何步数限制，靠的是 0.0 轮廓围栏！</strong>${msg}`);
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

    const counts = DATA.chapter5_progressive.snapshot_counts;
    const curIdx = counts.indexOf(state.beamCount);
    const snap = DATA.chapter5_progressive.snapshots[String(state.beamCount)];

    setScene({
      kicker: `360° 渐进扫描建图 · 当前累计前 ${state.beamCount} / 154 束`,
      title: "左：全局地图生长过程 · 右：小骰子与圆杯窄缝局部放大镜",
      caption: "下方曲线展示空闲格与占据格随扫描束数的累积增长。",
      legend: [
        { swatch: "swatch-sensor", label: "雷达中心与当前束方向" },
        { swatch: "swatch-free", label: "累积空闲格曲线" },
        { swatch: "swatch-occ", label: "累积占据格与 2×2 膨胀块" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock("分阶段推进 154 束扫描，在右侧放大镜中观察第 18 束窄缝穿透、前景遮挡成型和地图怎样一点点扩大。");

    const stageSubs = {
      8: "扫过近处骰子",
      18: "窄缝穿透后墙!",
      25: "圆杯遮挡成型",
      60: "右下围墙展开",
      110: "左侧围墙延伸",
      154: "全图完整合拢",
    };

    html += `
      <div class="preset-tabs three">
        ${counts
          .map(
            (cnt) => `
          <button class="preset-tab ${state.beamCount === cnt ? "is-active" : ""}" type="button" data-action="ch5-snap" data-cnt="${cnt}">
            <span class="preset-tab-title">前 ${cnt} 束</span>
            <span class="preset-tab-sub">${stageSubs[cnt]}</span>
          </button>`
          )
          .join("")}
      </div>

      <div class="action-row">
        <button class="button ghost small" type="button" data-action="ch5-step" data-delta="-1" ${curIdx <= 0 ? "disabled" : ""}>← 上一阶段</button>
        <button class="button primary small" type="button" data-action="ch5-step" data-delta="1" ${curIdx >= counts.length - 1 ? "disabled" : ""}>下一阶段 →</button>
      </div>

      <div class="inspect-card">
        <p class="inspect-title">前 ${snap.beam_count} 束扫描快照统计</p>
        <dl class="inspect-grid">
          <div><dt>当前最新激光束角度 / 测距</dt><dd>${DATA.beams[snap.beam_count - 1].angle_deg.toFixed(1)}° / ${DATA.beams[snap.beam_count - 1].dist.toFixed(3)} m</dd></div>
          <div><dt>已确认空闲格</dt><dd>${snap.free_cells.toLocaleString()} 格</dd></div>
          <div><dt>已标记占据格</dt><dd>${snap.occupied_cells.toLocaleString()} 格</dd></div>
          <div><dt>未探测盲区格</dt><dd>${snap.unknown_cells.toLocaleString()} 格</dd></div>
        </dl>
      </div>`;

    html += deepDiveHtml(
      "再深入一点：为什么逐束画会比先围后填少 9 个红格？",
      "回看上一章统计：先围后填的最终占据格是 478，逐束画只有 469，少了 9 格。原因不是少读数据，而是逐束模式每画一束就立刻膨胀右下 2×2 红格；当下一束紧擦前景边缘射向远墙时，它的空闲射线把前一束膨胀出来的边角红格又擦回了空闲。"
    );
    html += deepDiveHtml(
      "再深入一点：多帧移动建图怎样用对数几率 Log-Odds 融合噪声？",
      "当机器人边走边扫时，单束偶发噪点若直接硬写 <code>1.0</code> 或 <code>0.0</code> 会把地图弄花。标准 Moravec-Elfes 概率栅格为每格存对数几率 <code>L = ln(p / (1 - p))</code>（未知 <code>p=0.5 ↔ L=0</code>）：每次激光穿过就 <code>L -= l_free</code>，每次击中就 <code>L += l_occ</code>，多次观测自然投票滤除偶发飞点！"
    );
    html += checkHtml(index, state);

    html += hintHtml(index, state);
    html += footerHtml(index);
    dom.coachContent.innerHTML = html;
  }

  /* ---------- Chapter 6 ---------- */

  function summaryCardHtml() {
    return `
      <section class="summary-card" aria-labelledby="summary-title">
        <p class="eyebrow">规则卡 · M1–M3 全栈收束</p>
        <h2 id="summary-title">激光雷达栅格建图的四句话</h2>
        <ol class="summary-list">
          <li><strong>三态守安全：</strong>穿过标空闲 <code>0.0</code>、击中标占据 <code>1.0</code>、遮挡与墙外留未知 <code>0.5</code>，绝不把视线盲区当安全空地。</li>
          <li><strong>平移再量化：</strong>极坐标转米制后先减 <code>(min_x, min_y)</code> 平移至非负区间再除以分辨率，杜绝负下标折返错位。</li>
          <li><strong>整数追光束，泛洪补条纹：</strong>Bresenham 纯整数加减高速擦亮射线；轮廓泛洪能填平远端发散细纹，但必须确保首尾轮廓严密闭合。</li>
          <li><strong>分辨率配角密度：</strong>网格缩半使内存翻 4 倍；格宽小于远端光束间距会撕裂空地，多帧移动建图需进一步用 Log-Odds 概率融合。</li>
        </ol>
        <p class="next-lesson">
          <strong>自主移动机器人全栈 9 门交互课大串联：</strong><br>
          • 状态估计定位：<a class="inline-link" href="../ekf/index.html" data-external="true">7. EKF 扩展卡尔曼滤波</a> → <a class="inline-link" href="../particle-filter/index.html" data-external="true">8. 粒子滤波定位</a><br>
          • 环境感知与 SLAM：<strong>9. 激光雷达占据栅格建图（本课）</strong> → <a class="inline-link" href="../ekf-slam/index.html" data-external="true">10. EKF-SLAM 同时定位与建图</a><br>
          • 全局与局部规划：<a class="inline-link" href="../dijkstra/index.html" data-external="true">1. Dijkstra</a> → <a class="inline-link" href="../a-star/index.html" data-external="true">2. A*</a> · <a class="inline-link" href="../rrt/index.html" data-external="true">5. RRT</a> → <a class="inline-link" href="../rrt-star/index.html" data-external="true">6. RRT*</a><br>
          • 闭环轨迹跟踪：<a class="inline-link" href="../pure-pursuit/index.html" data-external="true">3. Pure Pursuit</a> → <a class="inline-link" href="../stanley/index.html" data-external="true">4. Stanley</a>
        </p>
        <div class="action-row" style="margin-top: 12px;">
          <button class="button ghost small" type="button" data-action="go-overview">回到概览</button>
        </div>
      </section>`;
  }

  function renderChapter55(index, state) {
    dom.canvasWrap.classList.remove("is-tall");
    dom.sceneCanvas.style.cursor = "default";
    const { ctx, width, height } = DRAW.prepareCanvas(dom.sceneCanvas);
    DRAW.drawChapter55(ctx, { x: 0, y: 0, w: width, h: height }, state);

    const exps = DATA.chapter6_experiments.by_reso;
    const selected = exps.find((item) => item.key === state.resoKey55) || exps.find((item) => item.key === "res_002") || exps[0];
    const meta = selected.meta;
    const cellCm = Math.round(meta.reso * 100);
    const avgGap = 360 / DATA.beams.length;

    setScene({
      kicker: "5.5 · 先分清两个名词",
      title: "格子大小是一回事，光束之间的夹角是另一回事",
      caption: "左边只看同一个 3m×2m 区域的格子；右边只看相邻两束光之间的夹角。",
      legend: [
        { swatch: "swatch-free", label: "格子边长 = 分辨率" },
        { swatch: "swatch-sensor", label: "每束光自己的方向角" },
        { swatch: "swatch-diff", label: "相邻两束的夹角 Δθ" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock("先把两个词分清：分辨率是每格多宽；角密度看相邻两束光的方向差。再观察同一块空间里，格子大小、空间范围和角间距怎样一起影响会不会漏格。");

    html += `
      <div class="preset-tabs four">
        ${exps
          .map(
            (item) => `
          <button class="preset-tab ${state.resoKey55 === item.key ? "is-active" : ""}" type="button" data-action="ch55-reso" data-key="${item.key}">
            <span class="preset-tab-title">${item.label.split("（")[0]}</span>
            <span class="preset-tab-sub">${item.meta.xw}×${item.meta.yw} = ${item.meta.total_cells.toLocaleString()} 格</span>
          </button>`
          )
          .join("")}
      </div>

      <div class="inspect-card">
        <p class="inspect-title">当前这一组数字</p>
        <dl class="inspect-grid">
          <div><dt>分辨率（每格边长）</dt><dd>${cellCm}cm</dd></div>
          <div><dt>地图物理范围</dt><dd>向下 3m × 向右 2m</dd></div>
          <div><dt>网格数量 = 横向格数 × 纵向格数</dt><dd>${meta.xw}×${meta.yw} = ${meta.total_cells.toLocaleString()} 格</dd></div>
          <div><dt>相邻光束平均夹角</dt><dd>${DATA.beams.length} 束绕一圈 ≈ ${avgGap.toFixed(2)}°</dd></div>
        </dl>
      </div>`;

    html += whyBlock(
      `<p><strong>分辨率不是“网格数量”。</strong>分辨率说的是每格多宽（本课把格子更小称为分辨率更高）；网格数量是横向长度、纵向长度分别除以格子大小，再相乘得到的。</p>
       <p>同一块 3m×2m 区域：0.02m 时是 150×100 = 15,000 格；0.01m 时是 300×200 = 60,000 格。若空间更小，比如只有 1m×1m，0.02m 就只有 50×50 = 2,500 格。只看“格子细不细”不能知道网格多少，还要看空间有多大；横向长度 ÷ 格宽、纵向长度 ÷ 格宽，再相乘才是网格数量。</p>`
    );
    html += whyBlock(
      `<p><strong>角密度不是“一束光自己的方向角”。</strong>每束光有自己的方向角；这里说的角密度，具体看相邻两束的方向差 Δθ。154 束绕一圈，平均 Δθ ≈ 2.34°。</p>
       <p>在距离 r 处，相邻两束张开的弧距约 r × Δθ：0.2m 处约 0.8cm，1m 处约 4.1cm。距离越远，同样角间距对应的弧距越大，越容易漏格；空间/最远距离越小，越容易覆盖。</p>
       <p>所以要让细格在远处也不漏，需要更高的角密度（光束更密、Δθ 更小）；如果只是把相邻夹角变大，反而会漏得更多。</p>`
    );
    html += callout(
      "neutral",
      "<strong>一句话：</strong>格子细不细看分辨率；网格多不多还要看空间大小；光束密不密看相邻夹角，而不是某一束自己的方向角。"
    );

    html += checkHtml(index, state);
    html += hintHtml(index, state);
    html += footerHtml(index);
    dom.coachContent.innerHTML = html;
  }

  function renderChapter6(index, state) {
    dom.canvasWrap.classList.add("is-tall");
    dom.sceneCanvas.style.cursor = "default";
    const { ctx, width, height } = DRAW.prepareCanvas(dom.sceneCanvas);
    DRAW.drawChapter6(ctx, { x: 0, y: 0, w: width, h: height }, state);

    const exps = DATA.chapter6_experiments;
    const revealed = state.prediction !== null;
    const curReso = exps.by_reso.find((x) => x.key === state.resoKey) || exps.by_reso[3];
    const curLeak = exps.by_ff_leak.find((x) => x.key === state.leakKey) || exps.by_ff_leak[1];

    setScene(
      state.expGroup === "leak" && revealed
        ? {
            kicker: "0.01m 时的一场事故",
            title: "围栏只裂开一格，整张图被淹成空地！",
            caption: "右侧放大镜只定位到一格宽的裂缝。",
            legend: [
              { swatch: "swatch-free", label: "决堤泄漏的空闲绿区 (59,393 格!)" },
              { swatch: "swatch-occ", label: "首尾激光占据终点" },
              { swatch: "swatch-diff", label: "未闭合裂缝格 (99, 153)" },
            ],
          }
        : {
            kicker: "只改格子大小 · 同一圈激光",
            title: "格子越细越好吗？0.10m 的粘连 vs 0.01m 的撕裂",
            caption: "下方柱状图对比四档分辨率的总栅格规模。",
            legend: [
              { swatch: "swatch-free", label: "空闲 0.0" },
              { swatch: "swatch-unk", label: "未知 0.5" },
              { swatch: "swatch-occ", label: "占据 1.0" },
            ],
          }
    );

    let html = questionHtml(index);
    html += purposeBlock("先预测格子从 2cm 加密到 1cm 时的规模和空地形态，再对照四档格子大小与决堤事故。");

    if (!revealed) {
      html += `
        <section class="panel-block">
          <p class="panel-label">先预测再揭示</p>
          <p class="prompt">保持这 154 束激光不变，把分辨率边长从默认 <code>0.02 m (2cm)</code> 减半加密到 <code>0.01 m (1cm)</code>，栅格总单元数会变成几倍？纯射线投射的室内空地会发生什么？</p>
          <div class="choice-row stacked">
            <button class="choice" type="button" data-action="ch6-predict" data-value="linear_smooth">总格数只翻 2 倍，室内空地变得更连贯完整</button>
            <button class="choice" type="button" data-action="ch6-predict" data-value="quad_spokes">总格数按平方暴涨 4 倍（达 60,000 格），且因 1cm 远细于激光束间距，空地被撕裂成孤立的放射状“车轮辐条”</button>
          </div>
        </section>
        <div class="hint-row">
          <button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button>
        </div>`;
    } else {
      const msg =
        "二维平面行列同时翻倍，总格数从 <code>15,000</code> 暴涨 <strong>4 倍</strong>至 <code>60,000</code> 格！更糟的是：若改用先围后填试图补洞，切到<strong>“实验二：0.01m 决堤诊断”</strong>看看发生了什么！";
      if (state.prediction === "quad_spokes") {
        html += state.helpUsed
          ? callout("neutral", `<strong>平方律代价与射线稀疏撕裂。</strong>${msg}`)
          : callout("correct", `<strong>完全命中！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>二维面积遵循平方律（2×2=4 倍），且空地碎成了辐条！</strong>${msg}`);
      }

      html += `
        <div class="preset-tabs">
          <button class="preset-tab ${state.expGroup === "reso" ? "is-active" : ""}" type="button" data-action="ch6-group" data-group="reso">
            <span class="preset-tab-title">实验一：四档分辨率梯度</span>
            <span class="preset-tab-sub">一束一束画</span>
          </button>
          <button class="preset-tab is-warn ${state.expGroup === "leak" ? "is-active" : ""}" type="button" data-action="ch6-group" data-group="leak">
            <span class="preset-tab-title">实验二：0.01m 决堤诊断</span>
            <span class="preset-tab-sub">真实数据 1cm 裂缝泄漏！</span>
          </button>
        </div>`;

      if (state.expGroup === "reso") {
        html += `
          <div class="preset-tabs four">
            ${exps.by_reso
              .map(
                (r) => `
              <button class="preset-tab ${!r.is_default ? "is-warn" : ""} ${state.resoKey === r.key ? "is-active" : ""}" type="button" data-action="ch6-reso" data-key="${r.key}">
                <span class="preset-tab-title">${r.label.split("（")[0]}</span>
                <span class="preset-tab-sub">${r.meta.xw}×${r.meta.yw} (${r.meta.total_cells.toLocaleString()}格)</span>
              </button>`
              )
              .join("")}
          </div>

          <div class="inspect-card">
            <p class="inspect-title">${curReso.label}</p>
            <dl class="inspect-grid">
              <div><dt>网格维度 / 总单元数</dt><dd>${curReso.meta.xw} × ${curReso.meta.yw} (${curReso.meta.total_cells.toLocaleString()})</dd></div>
              <div><dt>空闲 0.0 / 占据 1.0</dt><dd>${curReso.meta.free_cells.toLocaleString()} / ${curReso.meta.occupied_cells.toLocaleString()}</dd></div>
              <div><dt>未知格 0.5 占比</dt><dd>${((curReso.meta.unknown_cells / curReso.meta.total_cells) * 100).toFixed(1)}%</dd></div>
              <div><dt>下游寻路适用性</dt><dd>${curReso.meta.reso >= 0.1 ? "过粗粘连窄道" : curReso.meta.reso <= 0.01 ? "射线撕裂难连通" : "连通且轮廓清晰"}</dd></div>
            </dl>
          </div>`;
      } else {
        html += `
          <div class="preset-tabs">
            ${exps.by_ff_leak
              .map(
                (it) => `
              <button class="preset-tab ${!it.is_default ? "is-warn" : ""} ${state.leakKey === it.key ? "is-active" : ""}" type="button" data-action="ch6-leak" data-key="${it.key}">
                <span class="preset-tab-title">${it.label.split("（")[0]}</span>
                <span class="preset-tab-sub">${it.is_default ? "围栏闭合 0 泄漏" : "决堤淹没 99.0%！"}</span>
              </button>`
              )
              .join("")}
          </div>

          <div class="inspect-card">
            <p class="inspect-title">${curLeak.label}</p>
            <dl class="inspect-grid">
              <div><dt>首尾激光终点坐标</dt><dd>${curLeak.is_default ? "(49,77) 与 (50,77) 相邻" : "(98,153) 与 (100,153) 隔1格"}</dd></div>
              <div><dt>围栏缺口位置</dt><dd>${curLeak.is_default ? "无缺口" : "单格裂缝 (99, 153)"}</dd></div>
              <div><dt>先围后填后的空闲格数量</dt><dd>${curLeak.meta.free_cells.toLocaleString()} / ${curLeak.meta.total_cells.toLocaleString()} 格</dd></div>
              <div><dt>工程修复方案</dt><dd>补连末束→首束闭合边</dd></div>
            </dl>
          </div>`;
      }

      html += whyBlock(
        "<p><strong>真实数据带来的工程启示：</strong>先围后填在默认 2cm 下能正常工作，是因为首尾两个终点还挨着、围栏是闭合的；格子缩到 1cm 后，它们之间出现了一个 1 格宽的缝，填充从缝里漏出去，淹没了整张图。有没有真正闭合，比死背参数重要。</p>"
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
    dom.chapterPosition.textContent = `第 ${chapterNumber(idx)} 章 / 共 ${CHAPTERS.length} 章`;

    dom.chapterList.querySelectorAll(".chapter-link").forEach((btn, bIdx) => {
      btn.classList.toggle("is-active", bIdx === idx);
    });

    renderRuleRail(activeRuleStep(idx));

    if (idx === 0) renderChapter1(idx, state);
    else if (idx === 1) renderChapter2(idx, state);
    else if (idx === 2) renderChapter3(idx, state);
    else if (idx === 3) renderChapter4(idx, state);
    else if (idx === 4) renderChapter5(idx, state);
    else if (idx === 5) renderChapter55(idx, state);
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
      const total = DATA.chapter3_bresenham[st.caseKey].trace.steps.length;
      st.helpUsed = false;
      st.pickedId = hit;
      st.stepShown = total;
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
      if (idx === 0) state.answer = "three_zones";
      else if (idx === 1) state.answer = "shift_origin";
      else if (idx === 2) {
        const cObj = DATA.chapter3_bresenham[state.caseKey];
        state.pickedId = cObj.correct_id;
        state.stepShown = cObj.trace.steps.length;
      } else if (idx === 3) state.answer = "zero_fence";
      else if (idx === 4) state.answer = "grazed_overwrite";
      else if (idx === 6) {
        state.prediction = "quad_spokes";
        state.expGroup = "reso";
        state.resoKey = "res_001";
      }
      renderLesson();
      return;
    }

    if (action === "ch1-mode") {
      state.binaryMistake = target.dataset.mistake === "1";
      renderLesson();
      return;
    }
    if (action === "ch1-rays") {
      state.showRaysOnGrid = !state.showRaysOnGrid;
      renderLesson();
      return;
    }
    if (action === "ch1-answer") {
      state.helpUsed = false;
      state.answer = target.dataset.value;
      renderLesson();
      return;
    }

    if (action === "ch2-beam") {
      state.beamSlot = Number(target.dataset.slot);
      renderLesson();
      return;
    }
    if (action === "ch2-answer") {
      state.helpUsed = false;
      state.answer = target.dataset.value;
      renderLesson();
      return;
    }

    if (action === "ch3-case") {
      state.caseKey = target.dataset.case;
      state.pickedId = null;
      state.helpUsed = false;
      renderLesson();
      return;
    }
    if (action === "ch3-pick") {
      const total = DATA.chapter3_bresenham[state.caseKey].trace.steps.length;
      state.helpUsed = false;
      state.pickedId = target.dataset.id;
      state.stepShown = total;
      renderLesson();
      return;
    }
    if (action === "ch3-step") {
      const total = DATA.chapter3_bresenham[state.caseKey].trace.steps.length;
      state.stepShown = Math.max(1, Math.min(total, state.stepShown + Number(target.dataset.delta)));
      renderLesson();
      return;
    }
    if (action === "ch3-all") {
      state.stepShown = DATA.chapter3_bresenham[state.caseKey].trace.steps.length;
      renderLesson();
      return;
    }
    if (action === "ch3-inflate") {
      state.showInflation = !state.showInflation;
      renderLesson();
      return;
    }

    if (action === "ch4-diff") {
      state.showDiffHighlight = !state.showDiffHighlight;
      renderLesson();
      return;
    }
    if (action === "ch4-answer") {
      state.helpUsed = false;
      state.answer = target.dataset.value;
      renderLesson();
      return;
    }

    if (action === "ch5-snap") {
      state.beamCount = Number(target.dataset.cnt);
      renderLesson();
      return;
    }
    if (action === "ch5-step") {
      const counts = DATA.chapter5_progressive.snapshot_counts;
      const curIdx = counts.indexOf(state.beamCount);
      const nextIdx = Math.max(0, Math.min(counts.length - 1, curIdx + Number(target.dataset.delta)));
      state.beamCount = counts[nextIdx];
      renderLesson();
      return;
    }
    if (action === "ch5-answer") {
      state.helpUsed = false;
      state.answer = target.dataset.value;
      renderLesson();
      return;
    }

    if (action === "ch55-reso") {
      state.resoKey55 = target.dataset.key;
      renderLesson();
      return;
    }

    if (action === "ch6-predict") {
      state.helpUsed = false;
      state.prediction = target.dataset.value;
      state.expGroup = "reso";
      state.resoKey = "res_001";
      renderLesson();
      return;
    }
    if (action === "ch6-group") {
      state.expGroup = target.dataset.group;
      renderLesson();
      return;
    }
    if (action === "ch6-reso") {
      state.resoKey = target.dataset.key;
      renderLesson();
      return;
    }
    if (action === "ch6-leak") {
      state.leakKey = target.dataset.key;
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
