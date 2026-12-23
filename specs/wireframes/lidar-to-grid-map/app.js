/* Interactive state & six-chapter guided flow for the LIDAR to Grid Map wireframe.
 * Zero persistence: no localStorage/sessionStorage writes; reload returns to Overview.
 */
(() => {
  "use strict";

  const DATA = window.GRID_MAP_WIREFRAME;
  const DRAW = window.GridMapDraw;

  const RULE_STEPS = [
    "读取激光束 (angle, dist)",
    "极坐标平移量化为网格 (ix, iy)",
    "Bresenham 追线或轮廓泛洪标空闲 0.0",
    "击中终点膨胀标占据 1.0（余留未知 0.5）",
  ];

  const CHAPTERS = [
    {
      id: "three_state_semantics",
      shortTitle: "为什么需要未知态 0.5",
      title: "为什么栅格地图不能只有“有障碍 / 无障碍”两种状态？",
      question: "在 Dijkstra 和 A* 课里地图非白即黑。当激光雷达扫出一圈 154 束光时，右侧骰子和圆杯背后的阴影区应该标什么？",
      hint: "点一下“反例：把未知误当空闲 0.0”，看红色箭头路线会撞进哪片原本没被激光照到的阴影区。",
      check: {
        prompt: "在自主机器人导航中，把前景障碍物背后的遮挡阴影保留为 0.5（未知），而非默认标为 0.0（空闲），核心价值是什么？",
        options: [
          "只是为了让地图多一种米黄色好看",
          "防止规划器把视线盲区当成安全空地盲目闯入，同时标出已知空地与盲区的交界（Frontier）引导机器人换视角补扫",
          "把栅格数组的存储体积缩小一半",
        ],
        answer: 1,
        explanation:
          "“没看到障碍”绝不等于“确认没有障碍”！三态语义让规划器严格只在 0.0 已知安全区通行，并让探索算法知道去哪里消除 0.5 盲区。",
      },
    },
    {
      id: "polar_to_grid_index",
      shortTitle: "从极坐标到网格下标",
      title: "从极坐标 (θ, d) 到离散栅格索引 (ix, iy)",
      question: "激光雷达硬件输出的是角度和米数 (angle, dist)，而二维数组只认非负整数下标——中间经历了哪三步换算？",
      hint: "依次点选 4 束不同方向的激光，核对右侧蓝/绿/紫三张算式卡如何把负米数平移成正下标。",
      check: {
        prompt: "已知地图边界 min_x = -1.0 m, min_y = -1.0 m，分辨率 xy_resolution = 0.02 m。位于物理原点 (0.0, 0.0) 的激光雷达落在数组的哪个格子？",
        options: [
          "(0, 0)",
          "(50, 50)，因为 round((0.0 - (-1.0)) / 0.02) = 50",
          "(150, 100)",
        ],
        answer: 1,
        explanation:
          "数组下标 (0, 0) 对应左下/左上最小物理角点 (-1.0m, -1.0m)；传感器原点向正方向偏移了 1.0m，除以 0.02m 恰好是第 (50, 50) 格。",
      },
    },
    {
      id: "bresenham_ray_line",
      shortTitle: "Bresenham 整数画线",
      title: "Bresenham 整数画线：一束激光怎样“擦亮”沿途空闲格？",
      question: "从 (4, 4) 到 (6, 10) 连一条斜线，不用缓慢的浮点除法和取整，算法怎样挑出射线穿过的每一个整数格子？",
      hint: "看蓝色虚线穿过 (4, 5) 后已经偏向第 5 列——直接点击画布上的右上对角候选格 (5, 6)！",
      check: {
        prompt: "仓库代码把终点标为 1.0 后，紧接着把右、下、右下三个邻格 [ix+1][iy]、[ix][iy+1]、[ix+1][iy+1] 也标为 1.0（2×2 膨胀），目的是什么？",
        options: [
          "弥补离散激光束打在墙面上的单格间隙，防止薄墙出现针孔被下游寻路算法斜向穿模",
          "因为真实激光束光斑直径有 2 米宽",
          "为了把空闲格全部覆盖掉",
        ],
        answer: 0,
        explanation:
          "相邻两束激光落点可能相隔 1 格对角缝；若只标单格 1.0，8 邻域 A* 搜索就可能从墙缝钻过去，2×2 加粗提供了稳健的闭合墙体。",
      },
    },
    {
      id: "ray_spokes_vs_flood_fill",
      shortTitle: "轮辐条纹与轮廓泛洪",
      title: "射线投射的“轮辐条纹” vs 轮廓泛洪填充（Flood-Fill）",
      question: "为什么逐束做完 Bresenham 射线投射后远端空地会残留 796 个未知细条？源码的 flood_fill 是怎样补齐它们的？",
      hint: "打开“紫色高亮 796 处差异格”，观察紫色条纹是不是全都分布在离中心 (50, 50) 超过 0.5m 的外圈区域。",
      check: {
        prompt: "为什么放射状“轮辐未知条纹”只在离激光雷达较远的区域出现，而在中心 (50, 50) 附近从不出现？",
        options: [
          "因为激光飞到远处能量衰减变慢了",
          "激光按固定角间距 Δθ 呈扇形发散：近处弧长 r·Δθ 小于格宽彼此重叠，远处弧长超过格宽 xy_resolution 导致两束之间漏过整列格子",
          "Bresenham 算法超过 20 格后会自动停止画线",
        ],
        answer: 1,
        explanation:
          "154 束平均角间距 Δθ ≈ 0.041 rad：在 r = 0.2m 处间距仅 0.8cm (< 2cm)，而在 r = 1.0m 处间距达 4.1cm (> 2cm)，必然漏出未命中的 0.5 细条。",
      },
    },
    {
      id: "progressive_scan_and_shadow",
      shortTitle: "逐束扫描与遮挡细节",
      title: "逐束扫描闭环与“窄缝穿透 + 绘制顺序”细节",
      question: "当激光从第 1 束转到第 154 束扫完一圈时，前景障碍遮挡、窄缝穿透和墙体膨胀是怎样一步步互相作用的？",
      hint: "点“第 18 束（窄缝穿透！）”，看右侧放大镜里青色虚线怎样恰好从骰子和圆杯之间钻过去照亮后墙。",
      check: {
        prompt: "扫完一圈 154 束后，圆杯后方仍留有一片 0.5 扇形盲区。在实际移动机器人系统中应如何安全消除这片盲区？",
        options: [
          "写一行代码把全图所有 0.5 强行替换成 0.0",
          "驱动机器人安全移动到圆杯侧后方的新视点再采集激光帧，通过多视角观测融合消除单视角遮挡",
          "把网格分辨率改细 10 倍就能透视圆杯背后",
        ],
        answer: 1,
        explanation:
          "光学视线遮挡是物理几何限制，靠加密网格无法透视障碍背后；唯有结合定位移动视点（主动建图 / SLAM）才能真正看清盲区。",
      },
    },
    {
      id: "resolution_and_flood_leak",
      shortTitle: "分辨率权衡与泛洪决堤",
      title: "栅格分辨率 xy_resolution 的代价与 0.01m 泛洪决堤陷阱",
      question: "把格子切得越细（如 0.01 m）地图就越好用吗？为什么在 0.01 m 下轮廓泛洪会突然“决堤”把整张图淹成空地？",
      hint: "揭示预测后，切到“实验二：0.01m 泛洪决堤诊断”，观察右侧像素放大镜里的 (99, 153) 单格裂缝！",
      check: {
        prompt: "在工程中设定二维占据栅格分辨率 xy_resolution 时，下列哪项原则最准确？",
        options: [
          "分辨率越小永远越好，哪怕细到 0.1 毫米也没有任何代价",
          "分辨率需匹配传感器角密度、通道宽度与算力预算：过粗会粘连狭窄障碍，过细会使内存与搜索量平方级暴涨并撕裂射线空隙",
          "分辨率数值越大（格子越粗），占用的内存反而越多",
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
    if (index === 0) return 0;
    if (index === 1) return 1;
    if (index === 2 || index === 3) return 2;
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
        "<p>衔接前两课：把本课生成的三态栅格交给 <strong>Dijkstra / A*</strong> 时，保守导航会把 <code>1.0</code> 和 <code>0.5</code> 都禁止通行；而自主探索机器人则会专门以 <code>0.0</code> 与 <code>0.5</code> 的交界线（Frontier）作为下一个前往观察的目标点。</p>"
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
      { title: "第 6 束 (近处骰子)", sub: "θ=14.8°, d=0.265m" },
      { title: "第 18 束 (穿过窄缝)", sub: "θ=44.5°, d=0.746m" },
      { title: "第 35 束 (下方远墙)", sub: "θ=88.9°, d=1.001m" },
      { title: "第 99 束 (左上负向)", sub: "θ=233.9°, d=1.021m" },
    ];

    setScene({
      kicker: "坐标离散化流水线 · calc_grid_map_config",
      title: "极坐标 (θ, d) → 米制 (ox, oy) → 非负矩阵索引 (ix, iy)",
      caption: "源码约定 ox 对应行号 ix（向下），oy 对应列号 iy（向右）。",
      legend: [
        { swatch: "swatch-sensor", label: "原点 (0,0) ↔ center(50,50)" },
        { swatch: "swatch-diff", label: "当前选中激光终点格 (ix, iy)" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock("切换 4 束不同方位的实测激光，逐步核对负米制坐标如何通过减去 min_x/min_y 安全映射为非负矩阵索引。");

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
        <p class="inspect-title">全局网格边界配置（EXTEND_AREA = 1.0 m, 分辨率 0.02 m）</p>
        <dl class="inspect-grid">
          <div><dt>行方向物理范围 [min_x, max_x]</dt><dd>[-1.0, +2.0] m → xw = 150 行</dd></div>
          <div><dt>列方向物理范围 [min_y, max_y]</dt><dd>[-1.0, +1.0] m → yw = 100 列</dd></div>
          <div><dt>雷达中心格 (center_x, center_y)</dt><dd>round(1.0 / 0.02) = (50, 50)</dd></div>
          <div><dt>单格物理面积</dt><dd>2 cm × 2 cm (0.0004 m²)</dd></div>
        </dl>
      </div>`;

    const answered = state.answer !== null;
    html += `
      <section class="panel-block">
        <p class="panel-label">负坐标平移判断</p>
        <p class="prompt">切到“第 99 束（左上负向）”可见 <code>ox = -0.825 m, oy = -0.602 m</code>。为什么源码必须写 <code>int(round((x - min_x) / xy_resolution))</code> 减去 <code>min_x = -1.0</code>，而不能直接用 <code>round(x / 0.02)</code>？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.answer === "python_neg" ? "is-wrong" : ""}" type="button" data-action="ch2-answer" data-value="python_neg">直接用负下标更好，Python 负下标会自动拼在地图正中间</button>
          <button class="choice ${answered ? "is-correct" : ""}" type="button" data-action="ch2-answer" data-value="shift_origin">激光向四周扫描必有负坐标；减去全局下界 min_x 把最小角点对齐到 0，避免 Python 负索引绕回数组末尾把左上墙画到右下角</button>
        </div>
      </section>`;

    if (!answered) {
      html += `<div class="hint-row"><button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button></div>`;
    } else {
      const msg =
        "在 Python 里负索引 <code>grid[-41]</code> 不会报错，而是静默跳到数组倒数第 41 行，造成极难排查的地图折返错乱！此外外扩 <code>EXTEND_AREA = 1.0 m</code> 还保证了终点执行 <code>ix + 1</code> 膨胀时绝不会触发 <code>IndexError</code>。";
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
      kicker: "Bresenham 整数光栅化 · 零浮点除法追线",
      title: "直接点击画布候选格：预测整数误差跌破 0 后光线跨向哪格",
      caption: "格内 e 显示当步减去次轴跨度后的整数误差值。",
      legend: [
        { swatch: "swatch-sensor", label: "激光起点与理想几何斜线" },
        { swatch: "swatch-free", label: "Bresenham 擦亮的空闲格 0.0" },
        { swatch: "swatch-occ", label: "终点与 2×2 膨胀占据块 1.0" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock("先在 13×13 网格画布上点击预测第 3 步点亮的格子，再单步检视整数误差累加器与终点 2×2 膨胀。");

    html += `
      <div class="preset-tabs">
        <button class="preset-tab ${state.caseKey === "steep" ? "is-active" : ""}" type="button" data-action="ch3-case" data-case="steep">
          <span class="preset-tab-title">案例 A：陡斜束 (4,4)→(6,10)</span>
          <span class="preset-tab-sub">源码注释算例 · 纵向主步进</span>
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
      kicker: "两种内置建图模式同屏对照 · generate_ray_casting_grid_map",
      title: "左：逐束射线投射 (breshen=True) vs 右：轮廓泛洪填充 (breshen=False)",
      caption: "可开关紫色图层定位全部 796 个放射状条纹空洞。",
      legend: [
        { swatch: "swatch-free", label: "空闲 0.0" },
        { swatch: "swatch-unk", label: "未知 0.5" },
        { swatch: "swatch-occ", label: "占据 1.0" },
        { swatch: "swatch-diff", label: "796 处远端轮辐条纹空洞" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock("在默认 0.02m 分辨率下同屏对比源码两种建图模式，开关紫色差异层查明 796 个条纹空洞的成因与泛洪围栏机制。");

    html += `
      <div class="toggle-row">
        <button class="toggle-pill ${state.showDiffHighlight ? "is-active" : ""}" type="button" data-action="ch4-diff">
          ${state.showDiffHighlight ? "✓ 紫色高亮 796 处条纹差异格" : "紫色高亮 796 处条纹差异格"}
        </button>
      </div>

      <div class="inspect-card">
        <p class="inspect-title">0.02 m 默认分辨率下两模式逐格比对（共 15,000 格）</p>
        <dl class="inspect-grid">
          <div><dt>射线投射 (breshen=True)</dt><dd>空闲 ${dm.ray.meta.free_cells} · 占据 ${dm.ray.meta.occupied_cells}</dd></div>
          <div><dt>轮廓泛洪 (breshen=False)</dt><dd>空闲 ${dm.flood_fill.meta.free_cells} · 占据 ${dm.flood_fill.meta.occupied_cells}</dd></div>
          <div><dt>泛洪补齐的条纹未知格</dt><dd>+${dm.sliver_hole_count} 格（全在 r &gt; 0.5m 外圈）</dd></div>
          <div><dt>墙外边界泄漏格数</dt><dd>0 格（轮廓完整闭合）</dd></div>
        </dl>
      </div>`;

    const answered = state.answer !== null;
    html += `
      <section class="panel-block">
        <p class="panel-label">泛洪堤坝机制判断</p>
        <p class="prompt">看源码 <code>flood_fill</code>：队列搜索四邻域时只判断 <code>if occupancy_map[nx, ny] == 0.5:</code> 才改写为 <code>0.0</code> 并继续扩展（此时障碍物 <code>1.0</code> 甚至还没画上去！）。为什么洪水不会冲出房间边界？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.answer === "max_dist" ? "is-wrong" : ""}" type="button" data-action="ch4-answer" data-value="max_dist">因为代码硬编码了最多只往外扩散 30 步</button>
          <button class="choice ${answered ? "is-correct" : ""}" type="button" data-action="ch4-answer" data-value="zero_fence">因为前一步 init_flood_fill 已经把相邻激光终点用 0.0 连成了一圈封闭围栏；队列遇到已经是 0.0 的格子（不等于 0.5）就会停步，绝不越过围栏</button>
        </div>
      </section>`;

    if (!answered) {
      html += `<div class="hint-row"><button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button></div>`;
    } else {
      const msg =
        "这是一个极其精巧的技巧：全图初始为 <code>0.5</code>，先用 <code>0.0</code> 画一道闭合轮廓圈，再从圆心对 <code>== 0.5</code> 灌水——<code>0.0</code> 自己就成了挡住 <code>0.5</code> 队列扩散的防水堤坝！但也正因如此，一旦轮廓出现 1 格缺口就会引发第 6 章的决堤奇观。";
      if (state.answer === "zero_fence") {
        html += state.helpUsed
          ? callout("neutral", `<strong>已访问态 0.0 兼作防水围栏。</strong>${msg}`)
          : callout("correct", `<strong>洞察入微！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>源码没有任何步数限制，靠的是 0.0 轮廓围栏！</strong>${msg}`);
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
    html += purposeBlock("分阶段推进 154 束扫描，在右侧放大镜中观察第 18 束窄缝穿透、前景遮挡成型与绘制顺序细节。");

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
          <div><dt>已探明空闲格 (0.0)</dt><dd>${snap.free_cells.toLocaleString()} 格</dd></div>
          <div><dt>已标记占据格 (1.0)</dt><dd>${snap.occupied_cells.toLocaleString()} 格</dd></div>
          <div><dt>未探测盲区格 (0.5)</dt><dd>${snap.unknown_cells.toLocaleString()} 格</dd></div>
        </dl>
      </div>`;

    const answered = state.answer !== null;
    html += `
      <section class="panel-block">
        <p class="panel-label">源码绘制顺序细节判断</p>
        <p class="prompt">回看上一章统计表：泛洪模式的最终占据格是 <code>478</code> 格，而逐束射线投射模式只有 <code>469</code> 格（少了 <code>9</code> 格）。同一批激光终点，为什么逐束模式少了 9 个红格？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.answer === "lost_beam" ? "is-wrong" : ""}" type="button" data-action="ch5-answer" data-value="lost_beam">因为逐束模式少读了最后 9 行 CSV 数据</button>
          <button class="choice ${answered ? "is-correct" : ""}" type="button" data-action="ch5-answer" data-value="grazed_overwrite">逐束模式每画一束就立刻膨胀右下 2×2 红格；当下一束紧擦前景边缘射向远墙（如第 18 束）时，它的 0.0 空闲射线把前一束膨胀出来的边角红格又擦回了 0.0</button>
        </div>
      </section>`;

    if (!answered) {
      html += `<div class="hint-row"><button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button></div>`;
    } else {
      const msg =
        "在确定性覆盖写地图时，<strong>先画全部空闲、最后统一画全部障碍</strong>（如泛洪模式第 196 行）与<strong>每束交替画空闲和障碍</strong>会在障碍物切向边缘产生这 9 格微差；而在工业级多帧建图中，则会改用<strong>对数几率（Log-Odds）加减累加</strong>彻底消除先后顺序依赖。";
      if (state.answer === "grazed_overwrite") {
        html += state.helpUsed
          ? callout("neutral", `<strong>交替覆盖写引发擦边改写。</strong>${msg}`)
          : callout("correct", `<strong>观察力满分！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>154 束全部参与了计算，根源在于交替覆盖顺序！</strong>${msg}`);
      }
      html += deepDiveHtml(
        "再深入一点：多帧移动建图怎样用对数几率 Log-Odds 融合噪声？",
        "当机器人边走边扫时，单束偶发噪点若直接硬写 <code>1.0</code> 或 <code>0.0</code> 会把地图弄花。标准 Moravec-Elfes 概率栅格为每格存对数几率 <code>L = ln(p / (1 - p))</code>（未知 <code>p=0.5 ↔ L=0</code>）：每次激光穿过就 <code>L -= l_free</code>，每次击中就 <code>L += l_occ</code>，多次观测自然投票滤除偶发飞点！"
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
            kicker: "真实源码边界故障诊断 · 0.01m 轮廓泛洪决堤实验",
            title: "首尾激光终点裂开 1cm 单格缝隙 (99,153)，洪水涌出墙外淹没 99% 地图！",
            caption: "右侧放大镜精准定位未闭合的 1 格裂缝。",
            legend: [
              { swatch: "swatch-free", label: "决堤泄漏的空闲绿区 (59,393 格!)" },
              { swatch: "swatch-occ", label: "首尾激光占据终点" },
              { swatch: "swatch-diff", label: "未闭合裂缝格 (99, 153)" },
            ],
          }
        : {
            kicker: "单变量受控实验 · 固定 154 束激光改变 xy_resolution",
            title: "从 0.10m 方块粘连到 0.01m 平方级内存暴涨与射线轮辐碎裂",
            caption: "下方柱状图对比四档分辨率的总栅格规模。",
            legend: [
              { swatch: "swatch-free", label: "空闲 0.0" },
              { swatch: "swatch-unk", label: "未知 0.5" },
              { swatch: "swatch-occ", label: "占据 1.0" },
            ],
          }
    );

    let html = questionHtml(index);
    html += purposeBlock("先预测分辨率从 0.02m 加密到 0.01m 时的网格规模与空地形态，再对照四档分辨率与泛洪决堤奇观。");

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
        "二维平面行列同时翻倍，总格数从 <code>15,000</code> 暴涨 <strong>4 倍</strong>至 <code>60,000</code> 格！更糟的是：若改开泛洪模式试图补洞，切到<strong>“实验二：0.01m 泛洪决堤诊断”</strong>看看发生了什么惊人一幕！";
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
            <span class="preset-tab-sub">射线投射 breshen=True</span>
          </button>
          <button class="preset-tab is-warn ${state.expGroup === "leak" ? "is-active" : ""}" type="button" data-action="ch6-group" data-group="leak">
            <span class="preset-tab-title">实验二：0.01m 泛洪决堤诊断</span>
            <span class="preset-tab-sub">真实源码 1cm 裂缝泄漏！</span>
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
              <div><dt>泛洪后空闲格 0.0 数量</dt><dd>${curLeak.meta.free_cells.toLocaleString()} / ${curLeak.meta.total_cells.toLocaleString()} 格</dd></div>
              <div><dt>工程修复方案</dt><dd>补连末束→首束闭合边</dd></div>
            </dl>
          </div>`;
      }

      html += whyBlock(
        "<p><strong>真实源码带来的工程启示：</strong><code>init_flood_fill</code> 在默认 <code>0.02 m</code> 下碰巧因为首尾相距 <code>2.0 cm</code> 挨成了邻格而正常工作；一旦调细到 <code>0.01 m</code>，未显式闭合多边形首尾的隐患立刻暴露为灾难性全图决堤！理解算法前提比死背参数重要百倍。</p>"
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
      else if (idx === 5) {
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
