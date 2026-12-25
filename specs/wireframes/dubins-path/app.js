/* Interactive 6-chapter guided lesson state machine for Dubins Path Planning.
 * Strictly stateless across reloads (zero localStorage / sessionStorage writes).
 */
(() => {
  "use strict";

  const DATA = window.DUBINS_PATH_WIREFRAME;
  const DRAW = window.DUBINS_DRAW;
  const f2 = (v) => (Math.round((Number(v) + 1e-9) * 100) / 100).toFixed(2);

  const RULE_STEPS = [
    "旋移至起点局部单位圆 (d, α, β)",
    "解 CSC 四公切词与 CCC 双相吻词",
    "选 |d₁|+|d₂|+|d₃| 最短可行词",
    "除 κ 还原并按 step_size 插值全局点",
  ];

  const CHAPTERS = [
    {
      title: "最小转弯半径 R=1/κ 与四颗伴生相切圆",
      short: "为什么汽车开不上折线？位姿身边的两颗满舵圆是什么？",
      question:
        "从 (1, 1, +45°) 到 (-3, -3, -45°) 直线距离只有 5.66 m，为什么最小转弯半径 R = 1.0 m 的小车非要绕出一条 9.48 m 的 LSL 曲线？",
      hint: "看起点 (1, 1) 车头朝向右上 (+45°)，而红虚线朝向左下 (-135°)——如果转弯用比 R_min 更大的缓圆，掉转同样 180° 角度所花的弧长 s = R·Δθ 会变短还是变长？",
      check: {
        prompt:
          "已知一辆无人小车轴距 WB = 2.0 m、前轮最大允许转角 δ_max = 45°（tan 45° = 1）。调用 plan_dubins_path(..., curvature) 时，最大曲率 curvature 与最小转弯半径 R 分别是多少？",
        options: [
          "curvature = 2.0 m⁻¹，R = 2.0 m",
          "curvature = tan(45°) / 2.0 = 0.5 m⁻¹，最小转弯半径 R = 1 / curvature = 2.0 m",
          "curvature = 0.0 m⁻¹，R = ∞",
        ],
        answer: 1,
        explanation:
          "自行车运动学给出曲率 κ = tan(δ) / WB；前轮打死 45° 时 κ_max = 1 / 2.0 = 0.5 m⁻¹，对应最小转弯圆半径正好是 R = 2.0 m！",
      },
    },
    {
      title: "坐标归一化魔法：化归原点单位圆",
      short: "全平面千变万化的起止位姿，怎样用 3 步统一成同一道标准题？",
      question:
        "起点可能在任意坐标、朝向任意角度，转弯半径 R 也各不相同——plan_dubins_path 前 20 行施了什么魔法，只用一套极简三角公式就通吃全平面？",
      hint: "切换上方“① 全局系 → ② 起点车体系 → ③ 单位圆极角系”，观察起点坐标和转弯圆半径如何一步步变成 (0, 0, 0°) 和 R = 1！",
      check: {
        prompt:
          "源码 _dubins_path_planning_from_origin 用单位圆算出无量纲段长 [b_d1, b_d2, b_d3] 后，第 230 行 lengths = [length / curvature for length in lengths] 为什么要除以 curvature？",
        options: [
          "因为单位圆上的圆弧长等于圆心角弧度 Δφ，真实物理弧长为 s = R · Δφ = Δφ / curvature；直线段同样放大 R = 1 / curvature 倍还原为米制长度",
          "为了把米转换成千米",
          "除以 curvature 会改变最优词组的字母类型",
        ],
        answer: 0,
        explanation:
          "曲率 κ 是半径 R 的倒数（R = 1/κ）：所有候选段同步乘以 R 只做等比例几何放缩，既不改变谁最短，又能一键还原真实物理米数！",
      },
    },
    {
      title: "CSC 四兄弟与内公切线重叠死区 p² < 0",
      short: "为什么外公切线永远存在，而交叉内公切线 LSR/RSL 会突然凭空消失？",
      question:
        "从起点左/右圆连向终点左/右圆正好凑出 LSL, RSR, LSR, RSL 四条“圆—直—圆”路线。为什么源码里 _LSR 和 _RSL 必须先检查 if p_squared < 0: return None？",
      hint: "切到“② 近距重叠死区 (x_g = 0.8m)”并选中 RSL：看画布中央被标红的两颗异向圆 C_SR 与 C_GL，当两圆肚子相交叠在一起时，还能在它们中间画出交叉公切线吗？",
      check: {
        prompt:
          "在异向内公切路径 _LSR 与 _RSL 中，满足什么几何条件时会出现 p_squared < 0 导致该路径不存在（返回 None）？",
        options: [
          "只要起点和终点距离大于 100 米就会无解",
          "当起点选定圆与终点反向选定圆的圆心距离 D 小于 2R（两圆相交重叠）时，直角三角形斜边小于直角边 2R，勾股定理给出 p² = D² - (2R)² < 0",
          "LSL 和 RSR 也会因为两圆太近而出现 p_squared < 0",
        ],
        answer: 1,
        explanation:
          "同向外公切线（LSL/RSR）斜边配直角边 R - R = 0，p² = D² ≥ 0 永远有实根；而异向交叉内公切线直角边为 R + R = 2R，一旦圆心距 D < 2R 必然无实数切线！",
      },
    },
    {
      title: "CCC 双子星：三圆相吻与 >180° 优弧铁律",
      short: "近距急调头时 RLR 如何击败所有直线方案？中间弧为何必超 180°？",
      question:
        "既然走直线最干脆，什么情况下全程不走直线的 RLR / LRL 反而比所有 CSC 都短？为什么源码第 174 行非要写 d2 = 2π - acos(tmp) 让中间弧超过 180°？",
      hint: "想象把一根橡皮筋绷在三颗相吻圆外侧：如果中间圆 C₂ 上贴合的弧角还不到 180°，橡皮筋会老老实实贴着内侧凹弧走，还是直接拉直绷成外公切线 CSC？",
      check: {
        prompt:
          "查看源码 _RLR 第 171–173 行：tmp = (6.0 - d² + ...) / 8.0; if abs(tmp) > 1.0: return None。为什么当起止距离较远（如第 1 章 d = 5.66 > 4R）时，RLR 和 LRL 必然返回 None？",
        options: [
          "因为起止两颗半径 R 的圆要靠第三颗半径 R 的中间圆同时外切搭桥，圆心构成边长 2R, 2R, D 的等腰三角形；一旦圆心距 D > 4R，中间圆够不着同时相切两边，余弦值 |tmp| > 1 无解！",
          "因为距离远时 Python 算不出三角函数",
          "因为 RLR 只能在直线跑道上使用",
        ],
        answer: 0,
        explanation:
          "两段桥臂各长 2R，最大跨度只有 2R + 2R = 4R！因此 CCC 是纯粹的“近距离急调头特技演员”，远距离场景自动轮空交棒给 CSC。",
      },
    },
    {
      title: "六词同台比武：画布直接点选最短冠军",
      short: "回到仓库默认考题，直接在画布上点击曲线找出全局最短胜出者！",
      question:
        "仓库默认考题 (1, 1, +45°) → (-3, -3, -45°), R = 1.0 m：画布已绘出全部可行候选路线——直接点击画布上的曲线或徽章，预测哪一个词组夺得全局最短冠军？",
      hint: "观察起点车头朝右上 (+45°)、终点朝右下 (-45°)：顺着哪两个圆转弯既不用在起点多绕一整圈，也不用绕到终点左下方的大远弧？",
      check: {
        prompt:
          "默认调用 plan_dubins_path(..., selected_types=None) 完整评估全部 6 类 Dubins 词组求最短解时，核心决策阶段的时间复杂度是多少？",
        options: [
          "随起止距离呈指数级 O(2^N) 爆炸",
          "严格 O(1) 常数时间！仅需计算固定的 6 个闭合三角公式并取最小值（微秒级完成），因此 RRT* 与 Hybrid A* 能在成千上万次循环中高频调用它",
          "需要梯度下降迭代几千次",
        ],
        answer: 1,
        explanation:
          "用解析几何定理把无穷维曲线空间精准坍缩为 6 个常数级公式比大小——这正是 Dubins 1957 论文历经近七十年仍是自动驾驶工业基石的原因！",
      },
    },
    {
      title: "曲率 κ 权衡与无倒挡痛点：迈向 Reeds-Shepp",
      short: "目标就在车屁股正后方 1 米，没有倒挡的 Dubins 竟要开 7.28 米？",
      question:
        "把最小转弯半径放大到 2.38 m 会怎样？更扎心的一幕：如果目标车位就在正后方短短 1.0 m 处 (0,0,0°) → (-1,0,0°)，禁止倒车的 Dubins 会走出什么路线？",
      hint: "小车在 (0,0) 车头朝东，想停到 (-1,0) 同样车头朝东且只能往前开：先打死方向盘掉头 180°（半圆周长 πR）、向西开 1m、再掉头 180°（πR）回正朝东，一共多少米？",
      check: {
        prompt:
          "对比本课 Dubins 曲线、下一课 Reeds-Shepp 曲线与第 20 课 Hybrid A*，三者在工程实践中如何分工配合？",
        options: [
          "三者完全一样没有任何区别",
          "Dubins 适合不能倒车的固定翼无人机、潜航器及高速前向连边；Reeds-Shepp 引入前进/倒车换向尖点解决窄空间揉库；Hybrid A* 将最小转弯半径搜索、栅格避障与 RS 解析冲刺结合攻克有障碍自动泊车！",
          "固定翼飞机在空中可以随时停下挂倒挡走 Reeds-Shepp 曲线",
        ],
        answer: 1,
        explanation:
          "看清每代算法的物理边界：不能倒车用 Dubins → 允许倒车无障碍用 Reeds-Shepp → 允许倒车还要躲车位柱子与邻车就上 Hybrid A*！",
      },
    },
  ];

  function createInitialChapterStates() {
    return [
      { viewMode: "both", answer: null, helpUsed: false, hintOpen: false, checkChoice: null, checkRevealed: false },
      { frameStep: 2, answer: null, helpUsed: false, hintOpen: false, checkChoice: null, checkRevealed: false },
      { caseIdx: 1, wordKey: "RSL", answer: null, helpUsed: false, hintOpen: false, checkChoice: null, checkRevealed: false },
      { wordKey: "RLR", answer: null, helpUsed: false, hintOpen: false, checkChoice: null, checkRevealed: false },
      { pickedId: null, helpUsed: false, hintOpen: false, checkChoice: null, checkRevealed: false },
      { prediction: null, caseKey: "no_reverse_penalty", helpUsed: false, hintOpen: false, checkChoice: null, checkRevealed: false },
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
    modeButtons: document.querySelectorAll(".mode-tab"),
    heroCanvas: document.getElementById("hero-canvas"),
    overviewOutline: document.getElementById("overview-outline"),
    chapterList: document.getElementById("chapter-list"),
    lessonTitle: document.getElementById("lesson-title"),
    chapterPosition: document.getElementById("chapter-position"),
    ruleRail: document.getElementById("rule-rail"),
    canvasKicker: document.getElementById("canvas-kicker"),
    canvasTitle: document.getElementById("canvas-title"),
    canvasCaption: document.getElementById("canvas-caption"),
    canvasWrap: document.getElementById("canvas-wrap"),
    sceneCanvas: document.getElementById("scene-canvas"),
    legend: document.getElementById("legend"),
    coachContent: document.getElementById("coach-content"),
  };

  function renderStaticLists() {
    dom.overviewOutline.innerHTML = CHAPTERS.map(
      (ch, idx) => `
      <li>
        <button class="roadmap-link" type="button" data-action="open-chapter" data-chapter="${idx}">
          <span class="roadmap-number">${idx + 1}</span>
          <span class="roadmap-text">
            <span class="roadmap-title">${ch.title}</span>
            <span class="roadmap-question">${ch.short}</span>
          </span>
        </button>
      </li>`
    ).join("");

    dom.chapterList.innerHTML = CHAPTERS.map(
      (ch, idx) => `
      <li>
        <button class="chapter-link" type="button" data-action="open-chapter" data-chapter="${idx}">
          <span class="chapter-index">${idx + 1}</span>
          <span>${ch.title}</span>
        </button>
      </li>`
    ).join("");
  }

  function renderOverview() {
    const { ctx, width, height } = DRAW.prepareCanvas(dom.heroCanvas);
    DRAW.drawHero(ctx, { x: 0, y: 0, w: width, h: height });
  }

  function activeRuleStep(chapterIdx) {
    return [0, 0, 1, 1, 2, 3][chapterIdx] ?? 0;
  }

  function renderRuleRail(activeIdx) {
    dom.ruleRail.innerHTML =
      `<span class="rule-rail-title">主流程</span>` +
      RULE_STEPS.map(
        (label, idx) => `
        <span class="rule-step ${idx === activeIdx ? "is-active" : ""}">
          <span class="rule-step-number">${idx + 1}</span>
          <span>${label}</span>
        </span>`
      ).join("");
  }

  function setScene({ kicker, title, caption, legend }) {
    dom.canvasKicker.textContent = kicker;
    dom.canvasTitle.textContent = title;
    dom.canvasCaption.textContent = caption;
    dom.legend.innerHTML = legend
      .map(
        (item) => `
      <span class="legend-item">
        <span class="legend-swatch ${item.swatch}"></span>
        <span>${item.label}</span>
      </span>`
      )
      .join("");
  }

  function callout(kind, html) {
    return `<div class="callout ${kind}">${html}</div>`;
  }

  function questionHtml(index) {
    return `
      <section class="panel-question">
        <p class="panel-kicker">第 ${index + 1} 章问题</p>
        <h2>${CHAPTERS[index].question}</h2>
      </section>`;
  }

  function purposeBlock(text) {
    return `
      <section class="panel-block purpose-block">
        <p class="panel-label">本步目的</p>
        <p>${text}</p>
      </section>`;
  }

  function deepDiveHtml(summary, bodyHtml) {
    return `
      <details class="deep-dive">
        <summary>${summary}</summary>
        <p>${bodyHtml}</p>
      </details>`;
  }

  function checkHtml(index, state) {
    const check = CHAPTERS[index].check;
    const answered = state.checkChoice !== null;
    const isCorrect = state.checkChoice === check.answer;

    let feedback = "";
    if (state.checkRevealed) {
      feedback = callout("neutral", `<strong>参考解析：</strong>${check.explanation}`);
    } else if (answered) {
      feedback = isCorrect
        ? callout("correct", `<strong>回答正确！</strong>${check.explanation}`)
        : callout(
            "wrong",
            "<strong>再想一想：</strong>结合左侧相切圆与弧长公式提示重试一次，也可直接查看解析。"
          );
    }

    return `
      <section class="check-block">
        <div class="check-heading">
          <p class="panel-label">理解检查</p>
          <span class="check-status">不计分 · 可随时重试</span>
        </div>
        <p class="check-prompt">${check.prompt}</p>
        <div class="check-options">
          ${check.options
            .map((opt, i) => {
              let cls = "";
              if (state.checkRevealed && i === check.answer) cls = "is-correct";
              else if (answered && i === state.checkChoice) {
                cls = isCorrect ? "is-correct" : "is-wrong";
              }
              return `<button class="check-option ${cls}" type="button" data-action="check-answer" data-choice="${i}">${opt}</button>`;
            })
            .join("")}
        </div>
        <div class="check-actions">
          <button class="text-button" type="button" data-action="reveal-check">先看解析</button>
        </div>
        ${feedback ? `<div class="check-feedback">${feedback}</div>` : ""}
      </section>`;
  }

  function hintHtml(index, state) {
    if (!state.hintOpen) return "";
    return `<div class="hint-block"><strong>提示：</strong>${CHAPTERS[index].hint}</div>`;
  }

  function footerHtml(index) {
    const prevBtn =
      index > 0
        ? `<button class="button ghost" type="button" data-action="prev-chapter">← 上一章</button>`
        : `<button class="button ghost" type="button" data-action="go-overview">← 返回概览</button>`;
    const nextBtn =
      index < CHAPTERS.length - 1
        ? `<button class="button primary" type="button" data-action="next-chapter">下一章：${CHAPTERS[index + 1].title} →</button>`
        : `<button class="button ghost" type="button" data-action="go-overview">返回概览</button>`;

    return `
      <footer class="chapter-footer">
        ${prevBtn}
        <button class="text-button" type="button" data-action="toggle-hint">提示</button>
        <span class="spacer"></span>
        ${nextBtn}
      </footer>`;
  }

  /* ---------- Chapter 1 ---------- */

  function renderChapter1(index, state) {
    dom.canvasWrap.classList.remove("is-tall");
    dom.sceneCanvas.style.cursor = "default";
    const { ctx, width, height } = DRAW.prepareCanvas(dom.sceneCanvas);
    DRAW.drawChapter1(ctx, { x: 0, y: 0, w: width, h: height }, state);

    setScene({
      kicker: "非完整运动学约束 · 最小转弯半径 R = 1/κ 与左右伴生相切圆 (C_L, C_R)",
      title: "欧氏折线 5.66m (违背车头朝向!) vs 伴生圆公切 LSL = 9.48m",
      caption: "青绿 L 为左满舵逆时针圆弧，琥珀 S 为公切直线，宝蓝 R 为右满舵圆弧。",
      legend: [
        { swatch: "swatch-l", label: "左满舵圆弧 L" },
        { swatch: "swatch-s", label: "公切直线 S" },
        { swatch: "swatch-circle", label: "最小转弯伴生圆" },
        { swatch: "swatch-warn", label: "不可行驶欧氏折线" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock(
      "切换对比欧氏直线与四颗最小转弯伴生圆，理解为什么最短可行驶路径的转弯段必然紧贴满舵极限圆。"
    );

    html += `
      <div class="toggle-row">
        <button class="toggle-pill ${state.viewMode === "both" ? "is-active" : ""}" type="button" data-action="ch1-view" data-mode="both">① 同屏对比折线与 LSL</button>
        <button class="toggle-pill ${state.viewMode === "line_only" ? "is-active" : ""}" type="button" data-action="ch1-view" data-mode="line_only">② 仅看欧氏硬折线</button>
        <button class="toggle-pill ${state.viewMode === "dubins_only" ? "is-active" : ""}" type="button" data-action="ch1-view" data-mode="dubins_only">③ 仅看四圆与 LSL</button>
      </div>

      <section class="panel-block">
        <p class="panel-label">物理极值直觉判断</p>
        <p class="prompt">Dubins 1957 定理指出：前向最短路径上的所有转弯段，必定全部把方向盘打死在<strong>最小转弯半径 <code>R_min = 1/κ_max</code></strong>，绝不会半打方向盘走大缓圆。为什么？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.answer === "bang_bang" ? "is-correct" : ""}" type="button" data-action="ch1-answer" data-value="bang_bang">就像田径场最内道永远比外道短！转过同样航向角 Δφ 时弧长 s = R·Δφ 与半径成正比，用最小允许半径打满舵掉头最省路，对准切线后立刻回正走直线最划算！</button>
          <button class="choice ${state.answer === "gentle_short" ? "is-wrong" : ""}" type="button" data-action="ch1-answer" data-value="gentle_short">因为半径 R 越大，转过 180° 的半圆弧长 πR 反而越短</button>
        </div>
      </section>`;

    if (state.answer === null) {
      html += `
        <div class="hint-row">
          <button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button>
        </div>`;
    } else {
      const msg =
        "在最优控制理论中这叫<strong>开关极值控制（Bang-Bang / Bang-Singular Control）</strong>：曲率只取 <code>{+κ_max, 0, -κ_max}</code> 三个离散档位（即 <code>L, S, R</code>），从而把无穷维曲线搜索神奇地化归为有限个圆弧与公切线拼接！";
      if (state.answer === "bang_bang") {
        html += state.helpUsed
          ? callout("neutral", `<strong>最短路径必由满舵极限圆弧 L/R 与零曲率直线 S 构成。</strong>${msg}`)
          : callout("correct", `<strong>直击本质！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>半圆周长是 πR，半径越大绕得越远！只有紧贴最小内圈 R_min 才最省弧长！</strong>${msg}`);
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

    const stepTitles = [
      "阶段 ① 全局世界系：(1, 1, +45°) → (-3, -3, -45°), R = 1.25m",
      "阶段 ② 起点车体系：平移旋转后起点钉在 (0, 0, 0°)，终点 (-5.66, 0, -90°)",
      "阶段 ③ 单位圆极角系：乘 κ=0.8 缩为单位圆 R=1，d=4.525, α=180°, β=90°",
    ];

    setScene({
      kicker: "三级刚体与尺度归一化 · rot_mat_2d(s_yaw) 与无量纲极坐标 (d, θ, α, β)",
      title: stepTitles[state.frameStep] || stepTitles[2],
      caption: "右侧高亮卡片同步展示当前坐标系下的精确代数变换。",
      legend: [
        { swatch: "swatch-l", label: "当前坐标系最优轨迹" },
        { swatch: "swatch-s", label: "无量纲圆心弦长 d" },
        { swatch: "swatch-circle", label: "归一化伴生圆" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock(
      "逐步切换三级坐标系，看清 plan_dubins_path 如何消除起点位置、朝向与转弯半径差异。"
    );

    html += `
      <div class="preset-tabs three">
        <button class="preset-tab ${state.frameStep === 0 ? "is-active" : ""}" type="button" data-action="ch2-step" data-step="0">
          <span class="preset-tab-title">① 全局世界系</span>
          <span class="preset-tab-sub">R = 1.25m</span>
        </button>
        <button class="preset-tab ${state.frameStep === 1 ? "is-active" : ""}" type="button" data-action="ch2-step" data-step="1">
          <span class="preset-tab-title">② 起点车体系</span>
          <span class="preset-tab-sub">起点=(0,0,0°)</span>
        </button>
        <button class="preset-tab ${state.frameStep === 2 ? "is-active" : ""}" type="button" data-action="ch2-step" data-step="2">
          <span class="preset-tab-title">③ 单位圆极角</span>
          <span class="preset-tab-sub">R=1 · d=4.53</span>
        </button>
      </div>

      <section class="panel-block">
        <p class="panel-label">读源码角度规整函数并判断</p>
        <p class="prompt">源码在全部 6 个求解器里反复调用 <code>_mod2pi(theta)</code> 将圆弧转角强制规整到<strong>非负区间 <code>[0, 2π)</code></strong>（而不是像跟踪误差那样规整到 <code>[-π, π)</code>）。这体现了什么关键物理限制？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.answer === "forward_only" ? "is-correct" : ""}" type="button" data-action="ch2-answer" data-value="forward_only">因为 Dubins 车辆严禁倒车！圆弧转角非负保证车辆严格顺着 L（逆时针前进）或 R（顺时针前进）单向行驶，哪怕目标就在身后 10° 也必须正转 350° 绕过去！</button>
          <button class="choice ${state.answer === "just_habit" ? "is-wrong" : ""}" type="button" data-action="ch2-answer" data-value="just_habit">纯粹是作者个人习惯，改成 [-π, π) 允许负弧长结果也一模一样</button>
        </div>
      </section>`;

    if (state.answer === null) {
      html += `
        <div class="hint-row">
          <button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button>
        </div>`;
    } else {
      const msg =
        "一针见血！如果允许负弧长（<code>[-π, π)</code>），负号在运动学插值里就变成了<strong>挂倒挡往回退</strong>——那正是下一课 <strong>Reeds-Shepp 曲线</strong>才解锁的能力；而在纯前向 Dubins 中，<code>_mod2pi ∈ [0, 2π)</code> 就是捍卫单向前进的代数门神！";
      if (state.answer === "forward_only") {
        html += state.helpUsed
          ? callout("neutral", `<strong>[0, 2π) 非负角度规整保证了每段圆弧严格单向前进。</strong>${msg}`)
          : callout("correct", `<strong>洞察入微！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>一旦出现负弧长，小车就会在圆周上倒车退行！_mod2pi 正是为了锁死单向前进！</strong>${msg}`);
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

    const ch3 = DATA.chapter3_csc;
    const curCase = ch3.cases[state.caseIdx] || ch3.cases[1];
    const selObj = curCase.words[state.wordKey];

    setScene({
      kicker: "CSC 公切家族 · 同侧外公切 (LSL/RSR) vs 异侧交叉内公切 (LSR/RSL)",
      title: selObj.feasible
        ? `${curCase.title.split(" (")[0]} · ${state.wordKey} 总长 ${selObj.total_len.toFixed(2)}m`
        : `${curCase.title.split(" (")[0]} · ${state.wordKey} 两圆重叠 < 2R 无实根!`,
      caption: "切换远距/近距与四种 CSC 词组，观察异侧圆重叠时内公切线消失。",
      legend: [
        { swatch: "swatch-l", label: "左圆弧 L" },
        { swatch: "swatch-s", label: "公切直线 S" },
        { swatch: "swatch-r", label: "右圆弧 R" },
        { swatch: "swatch-warn", label: "重叠死区 D < 2R" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock(
      "切换远距与近距两组现场并点按 LSL/RSR/LSR/RSL，直观验证内公切线 p² < 0 几何消失现象。"
    );

    html += `
      <div class="preset-tabs">
        ${ch3.cases
          .map(
            (c, i) => `
          <button class="preset-tab ${c.key === "close_overlap" ? "is-warn" : ""} ${state.caseIdx === i ? "is-active" : ""}" type="button" data-action="ch3-case" data-idx="${i}">
            <span class="preset-tab-title">${c.key === "far_all4" ? "① 远距宽敞 (x_g=4.6m)" : "② 近距重叠 (x_g=0.8m)"}</span>
            <span class="preset-tab-sub">${c.key === "far_all4" ? "圆心距 > 2R，四种 CSC 齐备" : "异侧圆 D=1.87m < 2R，RSL 消失!"}</span>
          </button>`
          )
          .join("")}
      </div>

      <div class="toggle-row">
        ${["LSL", "RSR", "LSR", "RSL"]
          .map((w) => {
            const feas = curCase.words[w].feasible;
            return `<button class="toggle-pill ${state.wordKey === w ? "is-active" : ""}" type="button" data-action="ch3-word" data-word="${w}">${w} ${feas ? `(${curCase.words[w].total_len.toFixed(1)}m)` : "(✗ 无解)"}</button>`;
          })
          .join("")}
      </div>

      <section class="panel-block">
        <p class="panel-label">对比四条公式并判断</p>
        <p class="prompt">为什么在 <code>x_g = 0.8 m</code> 近距现场，交叉内公切线 <code>RSL</code> 因圆心距 <code>1.867m &lt; 2R</code> 直接报错返回 <code>None</code>，而外公切线 <code>LSL</code> 和 <code>RSR</code> 却依然稳稳有解？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.answer === "outer_always" ? "is-correct" : ""}" type="button" data-action="ch3-answer" data-value="outer_always">两颗等半径圆无论靠得多近（哪怕完全重合 D=0），外侧永远能搭出平行外公切线（p² = D² ≥ 0）；而穿过两圆夹缝的交叉内公切线要求两圆互不相交（D ≥ 2R）！</button>
          <button class="choice ${state.answer === "bug" ? "is-wrong" : ""}" type="button" data-action="ch3-answer" data-value="bug">因为 _LSL 忘了写 if p_squared < 0 判断</button>
        </div>
      </section>`;

    if (state.answer === null) {
      html += `
        <div class="hint-row">
          <button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button>
        </div>`;
    } else {
      const msg =
        "源码细节拉满：<code>_LSL</code> 与 <code>_RSR</code> 同样写了 <code>if p_squared &lt; 0: return None</code> 防浮点舍入下溢（代数上 <code>p² = (d ± (sin α - sin β))² + (cos β - cos α)²</code> 恒为两个平方和 <code>≥ 0</code>）；而 <code>_LSR / _RSL</code> 的 <code>p² = D² - 4</code> 则在 <code>D &lt; 2</code>（单位圆）时真真正正小于零！";
      if (state.answer === "outer_always") {
        html += state.helpUsed
          ? callout("neutral", `<strong>等半径两圆外公切线恒存，交叉内公切线要求圆心距 D ≥ 2R。</strong>${msg}`)
          : callout("correct", `<strong>几何直觉满分！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>源码 _LSL 第 116 行也写了判断，但两个实数平方和永远非负，绝不是漏写！</strong>${msg}`);
      }

      html += deepDiveHtml(
        "再深入一点：源码 _LSR / _RSL 返回值局部变量顺序小彩蛋",
        "翻开仓库 <code>dubins_path_planner.py</code> 第 140–165 行你会注意到一个有趣细节：作者在 <code>_LSR</code> 和 <code>_RSL</code> 内部把中间直线段长赋给了局部变量 <code>d1 = sqrt(p_squared)</code>、把第一段圆弧赋给了 <code>d2</code>，但在最后一行写了 <code>return d2, d1, d3, mode</code>，依然严格按照“<strong>首弧、中直、末弧</strong>”的正确顺序返回！"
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

    const ch4 = DATA.chapter4_ccc;
    const curW = ch4.words.find((w) => w.word === state.wordKey) || ch4.words[4];

    setScene({
      kicker: "CCC 相吻家族 (RLR / LRL) · 2R-2R-D 圆心等腰三角形与优弧铁律",
      title: `${curW.word} 总长 ${curW.total_len.toFixed(2)}m ${curW.word === "RLR" ? "★ (比最短 CSC LSL 9.12m 省 2.31m!)" : ""}`,
      caption: "琥珀圆点标出中间圆 C₂ 与起止右圆 C₁、C₃ 的两处外切相吻点。",
      legend: [
        { swatch: "swatch-r", label: "起止右圆弧 R" },
        { swatch: "swatch-l", label: "中间相吻优弧 L (260.1°)" },
        { swatch: "swatch-circle", label: "2R-2R-D 相切圆系" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock(
      "在近距调头场景切换对比 RLR、LRL 与 LSL，理解三圆外切几何与中间弧必须大于 180° 的原因。"
    );

    html += `
      <div class="toggle-row">
        ${["RLR", "LRL", "LSL", "RSR"]
          .map((wKey) => {
            const wObj = ch4.words.find((x) => x.word === wKey);
            return `<button class="toggle-pill ${state.wordKey === wKey ? "is-active" : ""}" type="button" data-action="ch4-word" data-word="${wKey}">${wKey} (${wObj.total_len.toFixed(2)}m${wKey === "RLR" ? " ★" : ""})</button>`;
          })
          .join("")}
      </div>

      <section class="panel-block">
        <p class="panel-label">最优控制几何铁律判断</p>
        <p class="prompt">源码第 174 行写着 <code>d2 = _mod2pi(2.0 * pi - acos(tmp))</code>，强制选了<strong>大于 <code>180° (π)</code> 的优弧</strong>（本例 <code>260.1°</code>）。如果一条三圆相切路径的中间圆弧<strong>小于 <code>180°</code></strong>，它还可能是全局最短路径吗？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.answer === "shortcut_s" ? "is-correct" : ""}" type="button" data-action="ch4-answer" data-value="shortcut_s">绝无可能！一旦中间圆弧不足 180°，直接把这段凹弧切掉、沿外侧拉一条公切直线段 S 抄近道（退化为 CSC），长度一定严格更短！</button>
          <button class="choice ${state.answer === "also_opt" ? "is-wrong" : ""}" type="button" data-action="ch4-answer" data-value="also_opt">小于 180° 的劣弧一定更短，源码写 2π - acos 只是笔误</button>
        </div>
      </section>`;

    if (state.answer === null) {
      html += `
        <div class="hint-row">
          <button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button>
        </div>`;
    } else {
      const msg =
        "这是 Dubins 1957 论文与庞特里亚金极大值原理最精彩的推论之一：<strong>任何最优 <code>CCC</code> 路径的中间段弧角 <code>d₂</code> 必然落在 <code>(π, 2π)</code> 区间</strong>！也正因如此，两颗同侧圆周围虽然对称存在上下两颗公切相吻圆，只需算优弧那一颗即可锁定最优候选！";
      if (state.answer === "shortcut_s") {
        html += state.helpUsed
          ? callout("neutral", `<strong>CCC 最优路径的中间过渡圆弧角必然严格大于 180° (π)。</strong>${msg}`)
          : callout("correct", `<strong>太漂亮了！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>若走 C₂ 上方不足 180° 的劣弧，两端的切向根本对不准反向圆周前进方向（会变成倒车尖点）！单向前进相切必须绕下半圈 260.1° 优弧！</strong>${msg}`);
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
    const { ctx, width, height } = DRAW.prepareCanvas(dom.sceneCanvas);
    DRAW.drawChapter5(ctx, { x: 0, y: 0, w: width, h: height }, state);

    const ch5 = DATA.chapter5_hit_test;
    const picked = ch5.candidates.find((c) => c.id === state.pickedId) || null;
    const best = ch5.candidates.find((c) => c.id === ch5.best_id);

    setScene({
      kicker: "六词同台比武 · plan_dubins_path 枚举择优 (仓库默认考题)",
      title: picked
        ? `已选 ${picked.id}：总长 ${f2(picked.total_len)}m ${picked.id === ch5.best_id ? "★ 全场最短胜出!" : `(比冠军 LSL 长 ${f2(picked.total_len - best.total_len)}m)`}`
        : "直接点击画布上的可行候选曲线 LSL / RSL / RSR / LSR，找出全局最短路径！",
      caption: "右侧同步展示全部 6 种词组可行性与三段弧长 [d₁, d₂, d₃] 账单。",
      legend: [
        { swatch: "swatch-l", label: "左满舵 L" },
        { swatch: "swatch-s", label: "公切直线 S" },
        { swatch: "swatch-r", label: "右满舵 R" },
        { swatch: "swatch-circle", label: "最小转弯伴生圆" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock(
      "直接在画布上点选候选曲线，核对全部 6 个词组的分段长度构成与胜出原因。"
    );

    const feasibleCands = ch5.candidates.filter((c) => c.feasible);
    html += `
      <section class="panel-block">
        <p class="panel-label">直接点击画布曲线或下方按钮选择</p>
        <div class="choice-row">
          ${feasibleCands
            .map((c) => {
              let cls = "";
              if (picked && c.id === state.pickedId) {
                cls = c.id === ch5.best_id ? "is-correct" : "is-wrong";
              }
              return `<button class="choice ${cls}" type="button" data-action="ch5-pick" data-id="${c.id}"><strong>${c.id}</strong> · ${picked ? `${f2(c.total_len)}m` : `[${c.mode.join("-")}]`}</button>`;
            })
            .join("")}
        </div>
      </section>`;

    if (!picked) {
      html += `
        <div class="hint-row">
          <button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button>
        </div>`;
    } else {
      const detail = `看右侧揭晓的六词成绩单：<strong><code>LSL</code> 以 <code>3.35 + 4.76 + 1.36 = 9.48 m</code> 夺冠</strong>！亚军 <code>RSL (10.33 m)</code> 虽然内切直线段略短（<code>4.32 m</code>），但起点右转与终点左转圆弧多绕了弯路，总长惜败 <code>0.85 m</code>；<code>RSR (14.59 m)</code> 与 <code>LSR (15.18 m)</code> 在终点右圆 <code>C_GR</code> 上被迫绕大半圈才对准 <code>-45°</code>；而 <code>RLR / LRL</code> 因距离 <code>5.66 m &gt; 4R</code> 直接轮空！`;

      if (picked.id === ch5.best_id) {
        html += state.helpUsed
          ? callout("neutral", `<strong>揭晓全局最短冠军：LSL（总长 9.48 m）。</strong>${detail}`)
          : callout("correct", `<strong>慧眼识珠！</strong>${detail}`);
      } else {
        html += callout(
          "wrong",
          `<strong>你选的 ${picked.id} 总长为 ${picked.total_len.toFixed(2)} m，比冠军 LSL（${best.total_len.toFixed(2)} m）多走了 ${(picked.total_len - best.total_len).toFixed(2)} m！</strong>${detail}`
        );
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
        <p class="eyebrow">非完整运动学规划首篇收官 · Dubins 规则卡</p>
        <h2 id="summary-title">Dubins 最短曲线的四句话</h2>
        <ol class="summary-list">
          <li><strong>满舵圆配直线：</strong>曲率受限（<code>|κ| ≤ κ_max</code>）的前向最短路，必由左满舵圆 <code>L</code>、直线 <code>S</code>、右满舵圆 <code>R</code> 三种积木拼成。</li>
          <li><strong>三级坐标化归：</strong>先旋移至起点 <code>(0,0,0°)</code> 再乘 <code>κ</code> 缩为单位圆极角 <code>(d, α, β)</code>，用 <code>_mod2pi ∈ [0, 2π)</code> 锁死单向前进。</li>
          <li><strong>六词包揽天下：</strong>远距靠 <code>CSC</code> 四公切线（内切 <code>D &lt; 2R</code> 消失），近距调头靠 <code>CCC</code> 三圆外切相吻（中弧必超 <code>180°</code>），<code>O(1)</code> 取最短。</li>
          <li><strong>看清无倒挡边界：</strong>禁倒车使后退 <code>1m</code> 被迫绕行 <code>2π + 1 = 7.28m</code> 且不感知障碍——解锁倒挡即入 <strong>Reeds-Shepp</strong>，融合搜索即成 <strong>Hybrid A*</strong>！</li>
        </ol>

        <table class="compare-table" aria-label="非完整运动学规划三部曲对比">
          <thead>
            <tr><th>课程</th><th>运动学档位</th><th>核心求解机制</th><th>典型应用</th></tr>
          </thead>
          <tbody>
            <tr><td><strong>18. Dubins (本课)</strong></td><td>仅前进 <code>v &gt; 0</code></td><td>6 词闭合几何 <code>O(1)</code></td><td><strong>固定翼无人机、潜航器、前向 RRT* 连边</strong></td></tr>
            <tr><td><a class="inline-link" href="../reeds-shepp/index.html" data-external="true">19. Reeds-Shepp (下课)</a></td><td>前进 + 倒车换向</td><td>48/9 族带尖点闭合曲线</td><td>窄巷原地揉库、泊车解析末端冲刺</td></tr>
            <tr><td>20. Hybrid A*</td><td>前进 + 倒车 + 避障</td><td>3D 连续车姿栅格搜索 + RS</td><td>地库垂直/侧方有障碍全自动泊车</td></tr>
          </tbody>
        </table>

        <p class="next-lesson">
          <strong>下一步：</strong>进入非完整曲线三部曲第 2 篇——<a class="inline-link" href="../reeds-shepp/index.html" data-external="true">第 19 课 Reeds-Shepp 前进+倒车最短路径规划 →</a>（解锁倒车尖点换向，把 <code>7.28 m</code> 大绕圈一刀缩回 <code>1.00 m</code>！）。<br>
          <strong>平台已上线 19 门课程总览：</strong><br>
          • 路径与运动学曲线规划：<a class="inline-link" href="../dijkstra/index.html" data-external="true">1. Dijkstra</a> → <a class="inline-link" href="../a-star/index.html" data-external="true">2. A*</a> · <a class="inline-link" href="../rrt/index.html" data-external="true">5. RRT</a> → <a class="inline-link" href="../rrt-star/index.html" data-external="true">6. RRT*</a> · <a class="inline-link" href="../dwa/index.html" data-external="true">15. DWA</a> · <strong>18. Dubins（本课）</strong> → <a class="inline-link" href="../reeds-shepp/index.html" data-external="true">19. Reeds-Shepp</a><br>
          • 路径跟踪与最优控制：<a class="inline-link" href="../pure-pursuit/index.html" data-external="true">3. Pure Pursuit</a> → <a class="inline-link" href="../stanley/index.html" data-external="true">4. Stanley</a> → <a class="inline-link" href="../lqr-steer/index.html" data-external="true">16. LQR</a> → <a class="inline-link" href="../mpc-speed-steer/index.html" data-external="true">17. MPC</a><br>
          • 概率定位与栅格建图：<a class="inline-link" href="../ekf/index.html" data-external="true">7. EKF</a> → <a class="inline-link" href="../particle-filter/index.html" data-external="true">8. 粒子滤波</a> → <a class="inline-link" href="../lidar-to-grid-map/index.html" data-external="true">9. 激光雷达栅格建图</a><br>
          • SLAM 全家桶：<a class="inline-link" href="../ekf-slam/index.html" data-external="true">10. EKF-SLAM</a> → <a class="inline-link" href="../fastslam1/index.html" data-external="true">11. FastSLAM 1.0</a> → <a class="inline-link" href="../fastslam2/index.html" data-external="true">12. 2.0</a> → <a class="inline-link" href="../graph-slam/index.html" data-external="true">13. 图优化 SLAM</a> → <a class="inline-link" href="../icp-matching/index.html" data-external="true">14. ICP 配准</a>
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
    const cur =
      ch6.cases.find((c) => c.key === state.caseKey) || ch6.cases[3];

    setScene({
      kicker: "曲率尺度实验与无倒挡代价 · R = 0.67~2.38m 与“退后 1 米”泊车盲区",
      title: revealed
        ? `${cur.title} → 最优 ${cur.word} 总长 ${cur.total_len.toFixed(2)}m`
        : "目标就在车正后方 1.0 米 (0,0,0°) → (-1,0,0°)：纯前进 Dubins 得绕多远？",
      caption: "切换 ①~③ 观察转弯半径膨胀，切到 ④ 直观感受引入倒挡 Reeds-Shepp 的必要性。",
      legend: [
        { swatch: "swatch-l", label: "左满舵半圆弧 L" },
        { swatch: "swatch-s", label: "公切直线 S" },
        { swatch: "swatch-warn", label: "窄巷侧墙碰撞区" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock(
      "先预测“正后方退 1 米”时纯前向 Dubins 的绕圈代价，再切换 4 组曲率与泊车对照实验。"
    );

    html += `
      <section class="panel-block">
        <p class="panel-label">先预测再验证</p>
        <p class="prompt">车辆停在 <code>(0, 0, 0°)</code> 车头朝东，想挪到正后方仅 <code>1.0 m</code> 的 <code>(-1, 0, 0°)</code>（同样车头朝东），最小转弯半径 <code>R = 1.0 m</code>。严禁挂倒挡的 Dubins 最短要开多少米？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.prediction === "just_1m" ? "is-wrong" : ""}" type="button" data-action="ch6-predict" data-value="just_1m">只需要 1.00 米，直接往后退一步就到了</button>
          <button class="choice ${state.prediction === "loop_728" ? "is-correct" : ""}" type="button" data-action="ch6-predict" data-value="loop_728">足足 2π + 1 ≈ 7.28 米！因为它没有倒挡，只能打死方向盘绕 180° 半圆 (3.14m) 掉头朝西、直开 1m、再绕 180° 半圆 (3.14m) 转回朝东，画出一个大跑道圈！</button>
        </div>
      </section>`;

    if (!revealed) {
      html += `
        <div class="hint-row">
          <button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button>
        </div>`;
    } else {
      const msg =
        "看左图第 ④ 组实算轨迹：明明倒车只需 <strong><code>1.00 m</code></strong>，纯前向 Dubins 却被迫横向甩出 <code>2.0 m</code> 宽、总长 <strong><code>7.28 m</code></strong> 的操场跑道圈——旁边只要有一堵 <code>y = 1.4 m</code> 的车库墙就会直接撞穿！再切换 ①②③ 还能看到：当轿车最小转弯半径从 <code>0.67 m</code> 增大到 <code>2.38 m</code> 时，基准路径从 <code>8.18 m</code> 暴涨至 <strong><code>15.27 m</code></strong>！";
      if (state.prediction === "loop_728") {
        html += state.helpUsed
          ? callout("neutral", `<strong>无倒挡约束使近距后退被迫付出 2πR 掉头绕圈代价。</strong>${msg}`)
          : callout("correct", `<strong>完全算准！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>Dubins 没有倒车挡！想退 1 米也只能老老实实往前绕出 7.28 米大跑道圈！</strong>${msg}`);
      }

      html += `
        <div class="preset-tabs">
          ${ch6.cases
            .map(
              (c) => `
            <button class="preset-tab ${c.key === "no_reverse_penalty" ? "is-warn" : ""} ${state.caseKey === c.key ? "is-active" : ""}" type="button" data-action="ch6-case" data-key="${c.key}">
              <span class="preset-tab-title">${c.title.split(" (")[0]}</span>
              <span class="preset-tab-sub">R=${f2(c.radius)}m · 总长 ${f2(c.total_len)}m</span>
            </button>`
            )
            .join("")}
        </div>

        <div class="inspect-card">
          <p class="inspect-title">${cur.title} 实算账单</p>
          <dl class="inspect-grid">
            <div><dt>最大曲率 κ / 最小半径 R</dt><dd>${cur.curvature} m⁻¹ / ${cur.radius.toFixed(2)} m</dd></div>
            <div><dt>胜出词组 / 路径总长</dt><dd><strong>${cur.word}</strong> / ${cur.total_len.toFixed(2)} m</dd></div>
            <div><dt>三段分项弧长 [d₁, d₂, d₃]</dt><dd>[${cur.lengths.map((v) => v.toFixed(2)).join(", ")}] m</dd></div>
            <div><dt>${cur.scene === "back_1m" ? "对比挂倒挡直线后退" : "相比 R=1.0m 默认基准"}</dt><dd>${
              cur.scene === "back_1m"
                ? "1.00 m (省 6.28m!)"
                : `${cur.total_len - 9.475 >= 0 ? "+" : ""}${(cur.total_len - 9.475).toFixed(2)} m`
            }</dd></div>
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
      const target =
        btn.dataset.action === "mode-overview" ? "overview" : "lesson";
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
        if (idx === 0) state.answer = "bang_bang";
        else if (idx === 1) state.answer = "forward_only";
        else if (idx === 2) state.answer = "outer_always";
        else if (idx === 3) state.answer = "shortcut_s";
        else if (idx === 4) state.pickedId = DATA.chapter5_hit_test.best_id;
        else if (idx === 5) state.prediction = "loop_728";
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
      case "ch1-view":
        state.viewMode = el.dataset.mode;
        renderLesson();
        break;
      case "ch1-answer":
        state.helpUsed = false;
        state.answer = el.dataset.value;
        renderLesson();
        break;

      // Chapter 2
      case "ch2-step":
        state.frameStep = Number(el.dataset.step);
        renderLesson();
        break;
      case "ch2-answer":
        state.helpUsed = false;
        state.answer = el.dataset.value;
        renderLesson();
        break;

      // Chapter 3
      case "ch3-case":
        state.caseIdx = Number(el.dataset.idx);
        renderLesson();
        break;
      case "ch3-word":
        state.wordKey = el.dataset.word;
        renderLesson();
        break;
      case "ch3-answer":
        state.helpUsed = false;
        state.answer = el.dataset.value;
        renderLesson();
        break;

      // Chapter 4
      case "ch4-word":
        state.wordKey = el.dataset.word;
        renderLesson();
        break;
      case "ch4-answer":
        state.helpUsed = false;
        state.answer = el.dataset.value;
        renderLesson();
        break;

      // Chapter 5
      case "ch5-pick":
        state.helpUsed = false;
        state.pickedId = el.dataset.id;
        renderLesson();
        break;

      // Chapter 6
      case "ch6-predict":
        state.helpUsed = false;
        state.prediction = el.dataset.value;
        renderLesson();
        break;
      case "ch6-case":
        state.caseKey = el.dataset.key;
        renderLesson();
        break;
      default:
        break;
    }
  });

  // Direct canvas hit-testing in Chapter 5
  dom.sceneCanvas.addEventListener("mousemove", (ev) => {
    if (appState.mode !== "lesson" || appState.chapterIndex !== 4) {
      dom.sceneCanvas.style.cursor = "default";
      return;
    }
    const rect = dom.sceneCanvas.getBoundingClientRect();
    const hit = DRAW.hitTestChapter5(
      ev.clientX - rect.left,
      ev.clientY - rect.top
    );
    dom.sceneCanvas.style.cursor = hit ? "pointer" : "default";
  });

  dom.sceneCanvas.addEventListener("click", (ev) => {
    if (appState.mode !== "lesson" || appState.chapterIndex !== 4) return;
    const rect = dom.sceneCanvas.getBoundingClientRect();
    const hit = DRAW.hitTestChapter5(
      ev.clientX - rect.left,
      ev.clientY - rect.top
    );
    if (hit) {
      const st = appState.chapters[4];
      st.helpUsed = false;
      st.pickedId = hit;
      renderLesson();
    }
  });

  window.addEventListener("resize", () => render());

  renderStaticLists();
  render();
})();
