/* Interactive 6-chapter first-principles guided lesson for Dubins Path Planning.
 * Strictly stateless across reloads (no browser storage writes).
 */
(() => {
  "use strict";

  const DATA = window.DUBINS_PATH_WIREFRAME;
  const DRAW = window.DUBINS_DRAW;
  const f2 = (v) => (Math.round((Number(v) + 1e-9) * 100) / 100).toFixed(2);

  const RULE_STEPS = [
    "搬回起点并缩成半径 1 标准圆",
    "算 4 条皮带公切线与 2 种三圆相吻",
    "在可行走法里挑三段总长最短",
    "乘回真实半径并按步长采样轨迹点",
  ];

  const CHAPTERS = [
    {
      title: "贴身最小转弯圆与“田径场最内道”",
      short: "为什么真车开不上尖角折线？身边那两颗打满方向盘的圆怎么定？",
      question:
        "从 (1, 1, +45°) 到 (-3, -3, -45°) 直线距离只有 5.66 m，为什么最小转弯半径 R = 1.0 m 的小车开不上这条直线，反而要沿着贴身圆走出 9.48 m 的 LSL 路线？",
      hint: "看起点 (1, 1) 车头朝右上 (+45°)，红虚线却朝左下 (-135°)——车轮不能原地零半径拧过 180°！若想尽快掉过这 180°，走半径 R=1m 的最小圆和走半径 R=2m 的缓圆，哪条弧长更短？",
      check: {
        prompt:
          "一辆无人小车轴距为 2.0 m，前轮向左或向右打到机械尽头时最大转角为 45°（tan 45° = 1）。它的最大弯曲度（曲率）和贴身最小转弯圆半径 R 各是多少？",
        options: [
          "最大弯曲度 = 2.0 m⁻¹，最小转弯半径 R = 2.0 m",
          "最大弯曲度 = tan(45°) / 2.0 = 0.5 m⁻¹，最小转弯半径 R = 1 / 0.5 = 2.0 m",
          "最大弯曲度 = 0，最小转弯半径无限大",
        ],
        answer: 1,
        explanation:
          "前轮转向几何给出弯曲度 = tan(前轮转角) / 轴距 = 1 / 2.0 = 0.5 m⁻¹；弯曲度的倒数就是最小转弯圆半径 R = 2.0 m！",
      },
    },
    {
      title: "三级变形：把任意考题缩成“半径 1 标准圆”",
      short: "车停在任意角落、转弯半径各不相同，怎样用 3 步变成同一张标准图纸？",
      question:
        "起点可能在地图任意坐标、朝向任意角度，不同车型的最小转弯半径 R 也大小不一——怎样不用为每种车型重写几何公式，只靠一套标准算式通吃所有情况？",
      hint: "依次点按上方“① 真实地面系 → ② 起点车头系 → ③ 半径 1 标准圆”，观察起点怎样归零到 (0, 0, 0°)、半径 R=1.25m 的圆怎样缩成单位圆 R=1！",
      check: {
        prompt:
          "在“半径 = 1”的标准圆图纸上算出三段无量纲长度 [3.42, 3.67, 1.29]（合计 8.38）后，如果真实车辆的最小转弯半径是 R = 1.25 m（最大弯曲度 κ = 0.8 m⁻¹），怎样还原出真实地面米数？",
        options: [
          "把每段标准长度统一乘以 R = 1.25（等价于除以 κ = 0.8），得到 [4.27, 4.58, 1.62] m（总长 10.47 m），且最短走法的字母组合保持不变",
          "直接加上 1.25 m",
          "乘回半径后，原本最短的 LSL 会变成最长的路线",
        ],
        answer: 0,
        explanation:
          "就像把地图按比例尺放大 1.25 倍：所有圆弧与公切直线同步放大同样倍数，谁最短的排名毫不动摇，乘以 R（或除以 κ）即可一键还原真实米数！",
      },
    },
    {
      title: "四条皮带公切线与“叠肚子断桥”",
      short: "为什么同侧外公切线永远拉得通，而异侧交叉内切线靠太近会凭空消失？",
      question:
        "起点左/右圆连向终点左/右圆，刚好搭出 LSL、RSR、LSR、RSL 四条“圆—直—圆”皮带桥。为什么当终点拉近到 x_g = 0.8 m 时，RSL 突然断桥无解，LSL 和 RSR 却稳稳健在？",
      hint: "切到“② 近距叠肚子 (x_g = 0.8m)”并点选 RSL：看画布中间被涂红重叠区的起点右圆 C_SR 与终点左圆 C_GL——两只滑轮肚子叠在一起时，中间还有缝隙穿交叉皮带吗？",
      check: {
        prompt:
          "对于异侧旋转的交叉内切走法（LSR 或 RSL），满足什么几何条件时这条交叉公切直线会彻底消失无解？",
        options: [
          "只要起点和终点相隔超过 50 米就会消失",
          "当起点选定圆与终点异侧圆的圆心距离 D 小于 2R（两圆相交重叠）时，勾股定理中切线长平方 D² - (2R)² 变成负数，无法画出实数交叉切线",
          "同侧旋转的 LSL 和 RSR 在 D < 2R 时也会一起消失",
        ],
        answer: 1,
        explanation:
          "同侧外切（LSL/RSR）走两圆外缘平行线，半径差 R - R = 0，哪怕两圆完全重合也有解；异侧内切（LSR/RSL）要斜跨两份半径 R + R = 2R，一旦圆心距 D < 2R 必然断桥！",
      },
    },
    {
      title: "近距三圆外切相吻与“过半圈铁律”",
      short: "窄距离急调头时 RLR 怎样反超所有拉直线走法？中间圆弧为何必超 180°？",
      question:
        "既然两点之间直线最短，什么情况下全程不走直线的“三圆外切相吻”（RLR / LRL）反而比所有拉切线方案都省路？中间那颗圆上的贴合弧为什么必须超过半圈（180°）？",
      hint: "看左图紫色虚线连成的 (2R, 2R, D) 等腰三角形：起止距离只有 1.25 m 却要大角度调头，借下方中间左圆 C₂ 外切兜过 260.1° 直接顺向接通；若只蹭不到 180° 的小凹弧，绷紧橡皮筋会发生什么？",
      check: {
        prompt:
          "为什么在远距离场景（例如第 1 章起止相距 5.66 m、最小半径 R = 1.0 m）里，“三圆相吻”走法 RLR 和 LRL 一定会双双轮空无解？",
        options: [
          "因为中间过渡圆半径也是 R，它与起止两圆外切时两边圆心距各为 2R，最大跨度只有 2R + 2R = 4R（4.0 m）；一旦首尾圆心隔超 4R，中间圆两头悬空根本够不着！",
          "因为距离超过 4 米后方向盘就打不动了",
          "因为 RLR 只能在原地打转，不能移动位置",
        ],
        answer: 0,
        explanation:
          "两节各长 2R 的折尺拉到最直也就 4R！所以 CCC 是专治 4R 以内近距急调头的特技选手，远途舞台则完全交给 4 条 CSC 皮带切线。",
      },
    },
    {
      title: "六种走法同台比短：画布点选最短冠军",
      short: "回到基准考题，观察起止贴身圆几何线索，直接在画布上点出全局最短路线！",
      question:
        "回到仓库默认考题 (1, 1, +45°) → (-3, -3, -45°)，最小半径 R = 1.0 m：画布已画出全部可行的候选路线——先看下方几何线索，再直接点击画布曲线选出全场最短冠军！",
      hint: "看终点 (-3, -3, -45°)：左贴身圆 C_GL 在 (-2.29, -2.29)，从左上方切入只需顺转一小段就能对准 -45°；而右贴身圆 C_GR 在 (-3.71, -3.71)，切过去后得绕大半圈才能转回 -45°！再比起点左转和右转谁更顺路？",
      check: {
        prompt:
          "面对任意给定的起止车姿，这套算法完整跑完 6 种走法挑出全局最短光滑曲线，它的核心计算耗时随起止距离增长吗？",
        options: [
          "距离越远，搜索网格呈指数级爆炸，耗时几秒钟",
          "完全不随距离增长（恒定常数级耗时）！无论相隔 3 米还是 300 米，永远只算固定的 6 套三角几何公式取最小值，几微秒就能算完",
          "需要跑几千轮随机试探才能碰运气找到",
        ],
        answer: 1,
        explanation:
          "把无穷多种弯曲线精确归结为 6 个常数级公式比大小——正因为它微秒级就能算完，第 6 课 RRT* 和第 20 课 Hybrid A* 才能在成千上万次循环里放心高频调用它！",
      },
    },
    {
      title: "转弯半径缩放与“无倒挡绕大圈”：迈向第 19 课",
      short: "目标车位就在正后方短短 1 米，不准挂倒挡的小车竟要绕出 7.28 米跑道圈？",
      question:
        "如果换一辆最小转弯半径 2.38 m 的大车，路线会膨胀多少？更扎心的是：目标就在车屁股正后方 1.0 m 处 (0,0,0°) → (-1,0,0°)，严禁倒车的 Dubins 得兜多大一个圈？",
      hint: "小车停在 (0,0) 朝正右，想停到正后方 (-1,0) 同样朝正右且不准倒车：先打满左舵转 180° 半圆（弧长 πR = 3.14m）掉头朝左、直开 1m、再转 180° 半圆（3.14m）掉回朝右，加起来多少米？",
      check: {
        prompt:
          "把本课（第 18 课 Dubins）、下一课（第 19 课 Reeds-Shepp）和收官课（第 20 课 Hybrid A*）串成一条线，它们各自补上了哪块拼图？",
        options: [
          "三门课算出的路线在任何场景下都一模一样",
          "第 18 课解决“只准前进 + 无障碍”最短光滑曲线（适合固定翼飞机与前向连边）；第 19 课加上“倒车挡换向”解决窄空间揉库调头；第 20 课再融进“三维车姿避障搜索”，彻底拿捏有墙有邻车的地库自动泊车！",
          "固定翼无人机在空中遇到窄弯也可以随时刹停挂倒挡走 Reeds-Shepp 曲线",
        ],
        answer: 1,
        explanation:
          "递进脉络一清二楚：先立住最小转弯圆几何（18. Dubins）→ 解锁倒车挡消除大绕圈（19. Reeds-Shepp）→ 接上障碍物地图搜索完成自动泊车（20. Hybrid A*）！",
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
            "<strong>再想一想：</strong>结合左侧贴身相切圆与弧长几何提示再试一次，也可点“先看解析”。"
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

  function footerHtml(index, state) {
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
        <button class="text-button" type="button" data-action="toggle-hint">${state && state.hintOpen ? "收起提示" : "提示"}</button>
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
      kicker: "第一性几何起点 · 方向盘机械极限与左右贴身最小转弯圆 (C_L, C_R)",
      title: "尖角直线 5.66m (车头掰不过去!) vs 贴身圆公切 LSL = 9.48m",
      caption: "青绿 L 为左打满逆时针圆弧，琥珀 S 为公切直线，宝蓝 R 为右打满顺时针圆弧。",
      legend: [
        { swatch: "swatch-l", label: "左满舵圆弧 L" },
        { swatch: "swatch-s", label: "公切直线 S" },
        { swatch: "swatch-circle", label: "最小转弯贴身圆" },
        { swatch: "swatch-warn", label: "不可行驶尖角直线" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock(
      "切换对比尖角直线与四颗最小转弯贴身圆，理解为什么最短前向光滑曲线的转弯段必定把方向盘打满到最小转弯半径。"
    );

    html += `
      <div class="toggle-row">
        <button class="toggle-pill ${state.viewMode === "both" ? "is-active" : ""}" type="button" data-action="ch1-view" data-mode="both">① 同屏对比折线与光滑线</button>
        <button class="toggle-pill ${state.viewMode === "line_only" ? "is-active" : ""}" type="button" data-action="ch1-view" data-mode="line_only">② 只看尖角直线</button>
        <button class="toggle-pill ${state.viewMode === "dubins_only" ? "is-active" : ""}" type="button" data-action="ch1-view" data-mode="dubins_only">③ 只看四颗贴身圆与 LSL</button>
      </div>

      <section class="panel-block">
        <p class="panel-label">用田径场直觉判断</p>
        <p class="prompt">为什么在只准往前开的最短光滑路径里，所有转弯段都必定<strong>把方向盘打满紧贴最小转弯圆 <code>R = 1.0 m</code></strong>，而绝不会半打方向盘慢吞吞绕一个半径 <code>2.0 m</code> 的大缓圆？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.answer === "bang_bang" ? "is-correct" : ""}" type="button" data-action="ch1-answer" data-value="bang_bang">就像田径跑道最内圈永远最短！转过同样车头角度 Δφ 时，圆弧长 s = R·Δφ 跟半径成正比——用最小允许半径最快把车头掰正，对准后立刻回正方向盘走直线，总路程一定最省！</button>
          <button class="choice ${state.answer === "gentle_short" ? "is-wrong" : ""}" type="button" data-action="ch1-answer" data-value="gentle_short">因为转弯圆半径 R 越大，转过 180° 的半圆弧长 πR 反而越短</button>
        </div>
      </section>`;

    if (state.answer === null) {
      html += `
        <div class="hint-row">
          <button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button>
        </div>`;
    } else {
      const msg =
        "一句话就把无穷多种曲线收服了：既然要拐就打满最内圈（<code>L</code> 或 <code>R</code>）、不拐就走直线（<code>S</code>），那么我们根本不用在茫茫平面上乱搜，只要把起点左右两颗贴身圆和终点左右两颗贴身圆画出来，在它们之间找相切搭桥即可！";
      if (state.answer === "bang_bang") {
        html += state.helpUsed
          ? callout("neutral", `<strong>最短前向路径只由左满舵圆弧 L、公切直线 S、右满舵圆弧 R 三种积木拼成。</strong>${msg}`)
          : callout("correct", `<strong>直击第一性原理！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>半圆周长等于 πR，半径翻倍弧长也翻倍！只有紧贴最小内圈 R 才最省路！</strong>${msg}`);
      }

      html += deepDiveHtml(
        "第二遍对照源码与理论：Dubins 1957 完备定理与开关控制",
        "数学家 Lester Dubins 在 1957 年严格证明（后也可由庞特里亚金极大值原理导出）：曲率受限 <code>|κ| ≤ κ_max</code> 的单向前进最短曲线属于<strong>开关极值控制（Bang-Singular Control）</strong>，曲率只取 <code>{+κ_max, 0, -κ_max}</code> 三档，且最多只需三段（<code>CSC</code> 或 <code>CCC</code> 共 6 种字母组合）即可覆盖全局最优解。仓库 <code>dubins_path_planner.py</code> 输入参数 <code>curvature</code> 正是 <code>κ_max = 1 / R_min</code>。"
      );

      html += checkHtml(index, state);
    }

    html += hintHtml(index, state);
    html += footerHtml(index, state);
    dom.coachContent.innerHTML = html;
  }

  /* ---------- Chapter 2 ---------- */

  function renderChapter2(index, state) {
    dom.canvasWrap.classList.remove("is-tall");
    dom.sceneCanvas.style.cursor = "default";
    const { ctx, width, height } = DRAW.prepareCanvas(dom.sceneCanvas);
    DRAW.drawChapter2(ctx, { x: 0, y: 0, w: width, h: height }, state);

    const stepTitles = [
      "阶段 ① 真实地面系：(1, 1, +45°) → (-3, -3, -45°), 转弯半径 R = 1.25m",
      "阶段 ② 搬回起点车头系：起点归零到 (0, 0, 0°)，终点变为 (-5.66, 0, -90°)",
      "阶段 ③ 缩成半径 1 标准圆：距离除以 R=1.25 得 d=4.525，转弯圆全变成 R=1！",
    ];

    setScene({
      kicker: "化繁为简三步折算 · 平移旋转归零 + 按转弯半径缩成单位圆",
      title: stepTitles[state.frameStep] || stepTitles[2],
      caption: "右侧卡片同步展示三级坐标变形与乘回半径 R 还原米数的过程。",
      legend: [
        { swatch: "swatch-l", label: "当前参考系下最短路线" },
        { swatch: "swatch-s", label: "折算后无量纲距离 d" },
        { swatch: "swatch-circle", label: "等比缩放后的贴身圆" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock(
      "依次切换三级参考系，看清如何把任意起点位置、任意朝向与任意转弯半径折算成“起点在原点、圆半径等于 1”的同一道标准题。"
    );

    html += `
      <div class="preset-tabs three">
        <button class="preset-tab ${state.frameStep === 0 ? "is-active" : ""}" type="button" data-action="ch2-step" data-step="0">
          <span class="preset-tab-title">① 真实地面系</span>
          <span class="preset-tab-sub">R = 1.25m</span>
        </button>
        <button class="preset-tab ${state.frameStep === 1 ? "is-active" : ""}" type="button" data-action="ch2-step" data-step="1">
          <span class="preset-tab-title">② 起点车头系</span>
          <span class="preset-tab-sub">起点=(0,0,0°)</span>
        </button>
        <button class="preset-tab ${state.frameStep === 2 ? "is-active" : ""}" type="button" data-action="ch2-step" data-step="2">
          <span class="preset-tab-title">③ 半径 1 标准圆</span>
          <span class="preset-tab-sub">R=1 · d=4.53</span>
        </button>
      </div>

      <section class="panel-block">
        <p class="panel-label">思考“只准前进”在角度上怎么体现</p>
        <p class="prompt">在标准圆上计算每段圆弧转过的角度时，算法把所有圆弧角都强制规整到<strong>非负区间 <code>0° ~ 360°</code>（<code>[0, 2π)</code>）</strong>，而绝不允许像跟踪误差那样取 <code>-180° ~ +180°</code> 的负角度。这守住了哪条物理底线？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.answer === "forward_only" ? "is-correct" : ""}" type="button" data-action="ch2-answer" data-value="forward_only">守住了“严禁挂倒挡、只准单向前进”！角度非负意味着车轮只能顺着左圆（逆时针）或右圆（顺时针）单向往前滚——哪怕切点就在身后 10°，也必须往前正转 350° 绕过去！</button>
          <button class="choice ${state.answer === "just_habit" ? "is-wrong" : ""}" type="button" data-action="ch2-answer" data-value="just_habit">纯粹是习惯写法，改成允许负角度（比如 -20°）车也不会倒退</button>
        </div>
      </section>`;

    if (state.answer === null) {
      html += `
        <div class="hint-row">
          <button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button>
        </div>`;
    } else {
      const msg =
        "太透彻了！一旦允许负弧长（<code>-20°</code>），车轮在圆周上往回退就是<strong>挂倒车挡</strong>——那恰恰是下一课 <strong>Reeds-Shepp 曲线</strong>把角度改规整到 <code>[-180°, +180°]</code> 才解锁的新本领！在本课纯前向规则下，非负角规整就是守住单向前进的阀门。";
      if (state.answer === "forward_only") {
        html += state.helpUsed
          ? callout("neutral", `<strong>非负角度规整 [0, 2π) 从几何上锁死了每段圆弧严格单向前进。</strong>${msg}`)
          : callout("correct", `<strong>一眼看穿关键！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>弧长带负号在插值里就是顺着圆弧倒车后退！锁死 0°~360° 非负正角正是为了禁止倒车！</strong>${msg}`);
      }

      html += deepDiveHtml(
        "第二遍对照源码：plan_dubins_path、rot_mat_2d 与 _mod2pi",
        "对应仓库 <code>dubins_path_planner.py</code> 第 48–62 行与第 207–238 行：先算终点减起点的位移向量乘 <code>rot_mat_2d(s_yaw)</code> 变到起点局部系，再在 <code>_dubins_path_planning_from_origin</code> 中令 <code>d = hypot(dx, dy) * curvature</code>，通过 <code>theta = _mod2pi(atan2(dy, dx))</code> 将起点与终点朝向变成极角差 <code>alpha = _mod2pi(-theta)</code>、<code>beta = _mod2pi(e_yaw - theta)</code>；算完最优无量纲段长后，第 230 行用 <code>lengths = [length / curvature for length in lengths]</code> 乘回真实半径还原米数。"
      );

      html += checkHtml(index, state);
    }

    html += hintHtml(index, state);
    html += footerHtml(index, state);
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
      kicker: "圆—直—圆皮带公切家族 (CSC) · 同侧平行外切 vs 异侧穿缝交叉内切",
      title: selObj.feasible
        ? `${curCase.key === "far_all4" ? "① 远距宽敞现场" : "② 近距叠肚子现场"} · ${state.wordKey} 总长 ${selObj.total_len.toFixed(2)}m`
        : `② 近距叠肚子现场 · ${state.wordKey} 异侧两圆重叠 (1.87m < 2R)，交叉切线消失！`,
      caption: "切换远距/近距两现场与四种皮带桥，观察两圆相交重叠时交叉内切线如何断桥。",
      legend: [
        { swatch: "swatch-l", label: "左圆弧 L" },
        { swatch: "swatch-s", label: "公切直线 S" },
        { swatch: "swatch-r", label: "右圆弧 R" },
        { swatch: "swatch-warn", label: "两圆重叠区 D < 2R" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock(
      "切换远距宽敞与近距叠肚子两组现场并点按 LSL / RSR / LSR / RSL，直观验证“外切恒通、内切防叠”的滑轮皮带规律。"
    );

    html += `
      <div class="preset-tabs">
        ${ch3.cases
          .map(
            (c, i) => `
          <button class="preset-tab ${c.key === "close_overlap" ? "is-warn" : ""} ${state.caseIdx === i ? "is-active" : ""}" type="button" data-action="ch3-case" data-idx="${i}">
            <span class="preset-tab-title">${c.key === "far_all4" ? "① 远距宽敞 (x_g=4.6m)" : "② 近距叠肚子 (x_g=0.8m)"}</span>
            <span class="preset-tab-sub">${c.key === "far_all4" ? "圆心距 > 2R，四条切线桥齐备" : "异侧圆 D=1.87m < 2R，RSL 消失!"}</span>
          </button>`
          )
          .join("")}
      </div>

      <div class="toggle-row">
        ${["LSL", "RSR", "LSR", "RSL"]
          .map((w) => {
            const feas = curCase.words[w].feasible;
            return `<button class="toggle-pill ${state.wordKey === w ? "is-active" : ""}" type="button" data-action="ch3-word" data-word="${w}">${w} ${feas ? `(${curCase.words[w].total_len.toFixed(1)}m)` : "(✗ 叠肚子无解)"}</button>`;
          })
          .join("")}
      </div>

      <section class="panel-block">
        <p class="panel-label">对比滑轮皮带位置并判断</p>
        <p class="prompt">在 <code>x_g = 0.8 m</code> 近距现场，穿缝交叉内切线 <code>RSL</code> 因为起点右圆与终点左圆中心距只有 <code>1.87 m &lt; 2.00 m</code> 相交重叠而彻底消失；为什么同侧旋转的 <code>LSL</code> 和 <code>RSR</code> 却一点不受影响、照样有解？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.answer === "outer_always" ? "is-correct" : ""}" type="button" data-action="ch3-answer" data-value="outer_always">因为两颗半径相等的同向圆在外缘拉平行公切线（半径差 R - R = 0），哪怕两圆叠在一起甚至完全重合，外侧永远拉得出切线；只有斜穿夹缝的交叉内切线才要求两圆互不相交（D ≥ 2R）！</button>
          <button class="choice ${state.answer === "bug" ? "is-wrong" : ""}" type="button" data-action="ch3-answer" data-value="bug">只是巧合，再靠近到 0.5 米时 LSL 和 RSR 也会一起无解消失</button>
        </div>
      </section>`;

    if (state.answer === null) {
      html += `
        <div class="hint-row">
          <button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button>
        </div>`;
    } else {
      const msg =
        "这就是本课<strong>“百分百有解保底定理”</strong>的来源：因为 <code>LSL</code> 和 <code>RSR</code> 走外缘平行切线永远不断桥，所以面对平面上任意一对起止车姿，6 种候选走法里至少有 2 条一定存在可行解！";
      if (state.answer === "outer_always") {
        html += state.helpUsed
          ? callout("neutral", `<strong>等半径两圆外公切线恒存，穿缝交叉内公切线要求圆心距 D ≥ 2R。</strong>${msg}`)
          : callout("correct", `<strong>几何直觉满分！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>两颗一样大的滑轮不管叠得多近，外圈顶边和底边永远能拉出平行切线，绝不会无解！</strong>${msg}`);
      }

      html += deepDiveHtml(
        "第二遍对照源码：_LSL / _RSR / _LSR / _RSL 里的 p_squared 与变量顺序",
        "翻开 <code>dubins_path_planner.py</code> 第 111–165 行：在单位圆（<code>R=1</code>）下，<code>_LSL</code> 与 <code>_RSR</code> 的切线长平方 <code>p_squared = 2 + d² - 2cos(α-β) ± 2d(sin α - sin β)</code> 恒等于两个实数的平方和 <code>≥ 0</code>；而 <code>_LSR</code> 与 <code>_RSL</code> 中 <code>p_squared = -2 + d² + 2cos(α-β) ± 2d(sin α + sin β) = D² - 4</code>，当异侧圆心距 <code>D &lt; 2</code> 时触发 <code>if p_squared &lt; 0: return None</code>！另外留心一个小彩蛋：作者在 <code>_LSR / _RSL</code> 内部把直线长暂存进局部变量 <code>d1</code>、首段圆弧存进 <code>d2</code>，末尾写 <code>return d2, d1, d3, mode</code>，依然严格按“首弧、中直、末弧”顺序返回。"
      );

      html += checkHtml(index, state);
    }

    html += hintHtml(index, state);
    html += footerHtml(index, state);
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
      kicker: "三圆外切相吻家族 (CCC: RLR / LRL) · 近距急调头捷径与过半圈铁律",
      title: `${curW.word} 总长 ${curW.total_len.toFixed(2)}m ${curW.word === "RLR" ? "★ (比最短拉直线 LSL 9.12m 省下 2.31m!)" : ""}`,
      caption: "琥珀圆点标出下方中间左圆 C₂ 与起止右圆 C₁、C₃ 的两处外切相吻接力点。",
      legend: [
        { swatch: "swatch-r", label: "起止右圆弧 R" },
        { swatch: "swatch-l", label: "中间相吻大弧 L (260.1°)" },
        { swatch: "swatch-circle", label: "2R-2R-D 外切三圆系" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock(
      "在近距急调头现场切换对比 RLR、LRL 与 LSL，看懂为什么借第三颗圆外切相吻能省 2.31 米，以及中间圆弧为何必超 180°。"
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
        <p class="panel-label">橡皮筋拉紧直觉判断</p>
        <p class="prompt">本例中 <code>RLR</code> 在中间左圆 <code>C₂</code> 上足足兜了 <strong><code>260.1°</code>（超过半圈 <code>180°</code>）</strong>。假如有一条三圆外切路线的中间过渡圆弧<strong>还不到 <code>180°</code></strong>，它有资格成为全局最短路线吗？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.answer === "shortcut_s" ? "is-correct" : ""}" type="button" data-action="ch4-answer" data-value="shortcut_s">绝无可能！就像第 17.5 课看到的橡皮筋原理：一旦中间圆弧不足半圈（< 180°），直接剪掉这段向内凹的弧线、沿外侧拉一条公切直线段 S 抄近道，一定严格更短！</button>
          <button class="choice ${state.answer === "also_opt" ? "is-wrong" : ""}" type="button" data-action="ch4-answer" data-value="also_opt">不足 180° 的小弧反而更短，选 260.1° 只是随便挑的</button>
        </div>
      </section>`;

    if (state.answer === null) {
      html += `
        <div class="hint-row">
          <button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button>
        </div>`;
    } else {
      const msg =
        "非常漂亮！正因为<strong>任何最优 <code>CCC</code> 路线的中间圆弧角都必然落在 <code>180° ~ 360°</code> 之间</strong>，起止同侧两圆周围虽然对称存在上下两颗外切圆，我们根本不用犹豫，直接算能兜出大于 <code>180°</code> 顺向优弧的那一颗就够了！";
      if (state.answer === "shortcut_s") {
        html += state.helpUsed
          ? callout("neutral", `<strong>最优三圆相吻路径的中间段圆弧角必定严格大于 180°。</strong>${msg}`)
          : callout("correct", `<strong>一击即中！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>如果走上方不足 180° 的短弧，切向跟单向前进方向完全顶牛（除非挂倒挡）；单向前进顺滑接力必须绕下半圈 260.1° 大弧！</strong>${msg}`);
      }

      html += deepDiveHtml(
        "第二遍对照源码：_RLR 与 _LRL 的余弦定理公式",
        "看仓库 <code>dubins_path_planner.py</code> 第 168–194 行：三颗单位圆（<code>R=1</code>）圆心构成边长 <code>(2, 2, D)</code> 的等腰三角形，由余弦定理得顶角余弦 <code>tmp = (8 - D²) / 8 = (6 - d² + 2cos(α-β) + 2d(sin α - sin β)) / 8</code>；若 <code>abs(tmp) &gt; 1.0</code>（即 <code>D &gt; 4</code>）直接返回 <code>None</code>，否则用 <code>d2 = _mod2pi(2.0 * pi - acos(tmp))</code> 精准取出大于 <code>π</code> 的优弧长！"
      );

      html += checkHtml(index, state);
    }

    html += hintHtml(index, state);
    html += footerHtml(index, state);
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
      kicker: "六种走法同台比短 · 仓库默认考题零剧透画布点选",
      title: picked
        ? `已选 ${picked.id}：总长 ${f2(picked.total_len)}m ${picked.id === ch5.best_id ? "★ 全场最短冠军!" : `(比冠军 LSL 多绕 ${f2(picked.total_len - best.total_len)}m)`}`
        : "对照贴身圆位置与朝向线索，直接点击画布上的可行曲线选出全局最短路径！",
      caption: "点选前不剧透任何长度；点击曲线或徽章后揭晓三段分项账单。",
      legend: [
        { swatch: "swatch-l", label: "左满舵 L" },
        { swatch: "swatch-s", label: "公切直线 S" },
        { swatch: "swatch-r", label: "右满舵 R" },
        { swatch: "swatch-circle", label: "最小转弯贴身圆" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock(
      "先阅读公开的贴身圆坐标与朝向几何线索排除绕远圈方案，再直接在画布上点选候选曲线揭晓全部 6 种走法的精确长度。"
    );

    html += `
      <div class="inspect-card">
        <p class="inspect-title">点选前公开几何线索（无长度剧透）</p>
        <dl class="inspect-grid">
          <div><dt>起点 (1, 1, +45°) 双贴身圆</dt><dd>C_SL=(0.29,1.71) | C_SR=(1.71,0.29)</dd></div>
          <div><dt>终点 (-3, -3, -45°) 双贴身圆</dt><dd>C_GL=(-2.29,-2.29) | C_GR=(-3.71,-3.71)</dd></div>
          <div><dt>起止跨度 vs 三圆相吻上限</dt><dd>5.66 m &gt; 4R (4.00 m) ⇒ RLR/LRL 轮空</dd></div>
          <div><dt>终点入弯观察重点</dt><dd>看切入 C_GL 与 C_GR 谁不用绕大半圈！</dd></div>
        </dl>
      </div>`;

    const feasibleCands = ch5.candidates.filter((c) => c.feasible);
    html += `
      <section class="panel-block">
        <p class="panel-label">直接点击画布曲线或下方候选按钮</p>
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
      const detail = `核对右侧揭晓的六式成绩单：<strong><code>LSL</code> 以 <code>3.35 + 4.76 + 1.36 = 9.48 m</code> 稳夺全场最短冠军</strong>！亚军 <code>RSL（10.33 m）</code>虽然斜穿直线段略短（<code>4.32 m</code>），但起点右转与终点左转两头多绕了圆弧，总长多出 <code>0.85 m</code>；而收尾走终点右圆的 <code>RSR（14.59 m）</code>与 <code>LSR（15.18 m）</code>为了在 <code>C_GR</code> 上对准 <code>-45°</code> 被迫多兜大半圈（末段弧长超 <code>4.5 m</code>）！`;

      if (picked.id === ch5.best_id) {
        html += state.helpUsed
          ? callout("neutral", `<strong>揭晓全局最短冠军：LSL（总长 9.48 m）。</strong>${detail}`)
          : callout("correct", `<strong>眼力精准！一眼看穿哪两颗贴身圆顺向最省弧长！</strong>${detail}`);
      } else {
        html += callout(
          "wrong",
          `<strong>你点的 ${picked.id} 总长为 ${picked.total_len.toFixed(2)} m，比冠军 LSL（${best.total_len.toFixed(2)} m）多走了 ${(picked.total_len - best.total_len).toFixed(2)} m！</strong>${detail}`
        );
      }

      html += deepDiveHtml(
        "第二遍对照源码：_PATH_TYPE_MAP 遍历择优与 generate_local_course 步长采样",
        "仓库 <code>dubins_path_planner.py</code> 第 216–228 行遍历 <code>_PATH_TYPE_MAP</code> 中的 6 个函数，以 <code>cost = abs(d1) + abs(d2) + abs(d3)</code> 选出最小总代价 <code>b_cost</code>；随后 <code>generate_local_course</code> 按步长 <code>step_size = 0.1 m</code> 在每段上推进（<code>S</code> 段沿朝向直走，<code>L/R</code> 段用弦切圆弧公式精确更新 <code>x, y, yaw</code>），最后乘反向旋转矩阵加回起点坐标，完美输出世界系轨迹点列。"
      );

      html += checkHtml(index, state);
    }

    html += hintHtml(index, state);
    html += footerHtml(index, state);
    dom.coachContent.innerHTML = html;
  }

  /* ---------- Chapter 6 ---------- */

  function summaryCardHtml() {
    return `
      <section class="summary-card" aria-labelledby="summary-title">
        <p class="eyebrow">光滑运动学曲线首篇收官 · Dubins 规则卡</p>
        <h2 id="summary-title">Dubins 最短前向曲线的四句话</h2>
        <ol class="summary-list">
          <li><strong>贴身圆配直尺：</strong>有最小转弯半径且只准前进的最短路，必由左打满圆弧 <code>L</code>、公切直线 <code>S</code>、右打满圆弧 <code>R</code> 三种积木拼成。</li>
          <li><strong>三步缩回单位圆：</strong>平移旋转让起点站回 <code>(0,0,0°)</code>，再除以半径 <code>R</code> 统一成标准单位圆，非负圆心角 <code>0°~360°</code> 锁死单向前进。</li>
          <li><strong>4+2 六式包圆：</strong>4 条皮带公切线管常规与远途（异侧圆重叠 <code>&lt; 2R</code> 时内切线消失），2 种三圆外切相吻管 <code>4R</code> 内急调头（中弧必超 <code>180°</code>）。</li>
          <li><strong>认清无倒挡痛点：</strong>禁止倒车让“正后方退 1 米”被迫兜出 <code>7.28 m</code> 大跑道圈且不识障碍——加装倒挡即入下一课 <strong>Reeds-Shepp</strong>！</li>
        </ol>

        <table class="compare-table" aria-label="光滑运动学与自动泊车规划三部曲对比">
          <thead>
            <tr><th>课程</th><th>允许挡位与环境</th><th>核心机制</th><th>最擅长的工程舞台</th></tr>
          </thead>
          <tbody>
            <tr><td><strong>18. Dubins（本课）</strong></td><td>只准前进 · 空旷无障</td><td>4 公切 + 2 相吻共 6 式直算</td><td><strong>固定翼无人机、潜航器、前向采样树连边</strong></td></tr>
            <tr><td><a class="inline-link" href="../reeds-shepp/index.html" data-external="true">19. Reeds-Shepp（下课）</a></td><td>前进 + 倒车 · 空旷无障</td><td>对称群展开带换向尖点曲线</td><td>窄巷三点掉头、侧方揉库、末端解析冲刺</td></tr>
            <tr><td><a class="inline-link" href="../hybrid-a-star/index.html" data-external="true">20. Hybrid A*</a></td><td>前进 + 倒车 + 障碍地图</td><td>三维连续车姿避障搜索 + RS</td><td>地库垂直/侧方有墙有邻车全自动泊车</td></tr>
          </tbody>
        </table>

        <p class="next-lesson">
          <strong>丝滑递进 · 下一站去哪：</strong><br>
          • <strong>带着痛点去升级：</strong>刚才亲眼看到“没倒车挡退 1 米竟要绕 7.28 米撞墙大圈”——先用 3 分钟过一遍 <a class="inline-link" href="../reverse-cusp/index.html">第 18.5 课：倒车尖点、双魔镜对称与三把揉库</a>，再进入 <a class="inline-link" href="../reeds-shepp/index.html" data-external="true">第 19 课：Reeds-Shepp 前进+倒车最短路径规划 →</a><br>
          • 回看前置桥与上下游关联：<a class="inline-link" href="../tangent-circles/index.html">第 17.5 课：贴身转弯圆、皮带公切线与三圆相吻</a> · <a class="inline-link" href="../mpc-speed-steer/index.html" data-external="true">第 17 课：MPC 预测跟踪</a> · <a class="inline-link" href="../rrt-star/index.html" data-external="true">第 6 课：RRT*</a> · <a class="inline-link" href="../index.html">20 门算法学习地图</a>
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
      kicker: "转弯半径缩放与无倒挡边界 · R = 0.67~2.38m 与“退后 1 米”泊车痛点",
      title: revealed
        ? `${cur.title} → 最短 ${cur.word} 总长 ${cur.total_len.toFixed(2)}m`
        : "目标就在车屁股正后方 1.0 米 (0,0,0°) → (-1,0,0°)：禁止倒车的 Dubins 得绕多远？",
      caption: "先预测再切换 ①~④ 四组对照实验，亲眼见证为什么自动泊车必须升级到下一课 Reeds-Shepp。",
      legend: [
        { swatch: "swatch-l", label: "左满舵圆弧 L" },
        { swatch: "swatch-s", label: "公切直线 S" },
        { swatch: "swatch-warn", label: "窄车库侧墙碰撞区" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock(
      "先用半圆周长心算“正后方挪 1 米”的无倒挡绕圈代价，再切换 4 组实验对比转弯半径膨胀与下一课倒车直退反差。"
    );

    html += `
      <section class="panel-block">
        <p class="panel-label">先预测再验证</p>
        <p class="prompt">小车停在 <code>(0, 0, 0°)</code> 车头朝东，想挪到正后方仅 <code>1.0 m</code> 的 <code>(-1, 0, 0°)</code>（同样车头朝东），最小转弯半径 <code>R = 1.0 m</code>。严禁挂倒车挡的 Dubins 最短要开多少米？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.prediction === "just_1m" ? "is-wrong" : ""}" type="button" data-action="ch6-predict" data-value="just_1m">只需要 1.00 米，直接往后退一步就到了</button>
          <button class="choice ${state.prediction === "loop_728" ? "is-correct" : ""}" type="button" data-action="ch6-predict" data-value="loop_728">足足 2π + 1 ≈ 7.28 米！因为它没有倒车挡，只能打满左舵绕 180° 半圆 (3.14m) 掉头朝西、直走 1m、再绕 180° 半圆 (3.14m) 掉回朝东，兜出一个大跑道圈！</button>
        </div>
      </section>`;

    if (!revealed) {
      html += `
        <div class="hint-row">
          <button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button>
        </div>`;
    } else {
      const msg =
        "看左图第 ④ 组实算路线：明明挂倒挡直退只需 <strong><code>1.00 m</code></strong>，纯前向 Dubins 却被迫往侧方甩出 <code>2.0 m</code> 宽、总长 <strong><code>7.28 m</code></strong> 的操场跑道圈——旁边只要有一堵 <code>y = 1.4 m</code> 的车库墙就会当场撞穿！再切 ①②③ 还能直观看到：当轿车最小转弯半径从 <code>0.67 m</code> 增大到 <code>2.38 m</code> 时，同一道题的最短路线从 <code>8.18 m</code> 暴涨至 <strong><code>15.27 m</code></strong>！";
      if (state.prediction === "loop_728") {
        html += state.helpUsed
          ? callout("neutral", `<strong>无倒挡硬前提使近距后退被迫付出整圈 2πR 掉头代价。</strong>${msg}`)
          : callout("correct", `<strong>心算完全命中！下一课升级的动机就在眼前！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>Dubins 严禁挂倒车挡！想往后退 1 米也只能老老实实往前兜出 7.28 米大跑道圈！</strong>${msg}`);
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
            <div><dt>最大弯曲度 κ / 最小半径 R</dt><dd>${cur.curvature} m⁻¹ / ${cur.radius.toFixed(2)} m</dd></div>
            <div><dt>胜出走法 / 路线总长</dt><dd><strong>${cur.word}</strong> / ${cur.total_len.toFixed(2)} m</dd></div>
            <div><dt>三段分项长度 [首, 中, 末]</dt><dd>[${cur.lengths.map((v) => v.toFixed(2)).join(", ")}] m</dd></div>
            <div><dt>${cur.scene === "back_1m" ? "对比第 19 课挂倒挡直退" : "相比 R=1.0m 默认基准"}</dt><dd>${
              cur.scene === "back_1m"
                ? "1.00 m (立省 6.28m!)"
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
    html += footerHtml(index, state);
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
