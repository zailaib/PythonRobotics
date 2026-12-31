/* Interactive 6-chapter first-principles guided lesson for Reeds-Shepp Path Planning.
 * Strictly stateless across reloads (no browser storage writes).
 */
(() => {
  "use strict";

  const DATA = window.REEDS_SHEPP_WIREFRAME;
  const DRAW = window.REEDS_SHEPP_DRAW;
  const f2 = (v) => (Math.round((Number(v) + 1e-9) * 100) / 100).toFixed(2);

  const RULE_STEPS = [
    "搬回起点并缩成半径 1 标准圆",
    "12 套基础式 × 双魔镜展开 48 槽位",
    "近似同解去重并算绝对值总轮距",
    "挑最短路线按正负步长采样轨迹",
  ];

  const CHAPTERS = [
    {
      title: "零速换挡尖点 (◆) 与告别超半圈大弧",
      short: "给上一课装上倒车挡立省 72.5% 路程！轨迹上的折返尖角为什么真车能开？",
      question:
        "仓库默认考题 (-1,-4,-20°) → (5,5,+25°)，转弯半径 R = 10 m：纯前向 Dubins 足足要绕 71.51 m 巨圈，装上倒车挡后只走 19.65 m 的 R⁻|L⁺R⁺ 就到了！左下角那个折返“尖点”真车怎么开过去？",
      hint: "点按“放大观察换挡尖点 ◆”：看 (-6.1, -3.5) 处倒车结束时的车头箭头方向，与换前进挡发车时的车头箭头方向差了几度？",
      check: {
        prompt:
          "上一课纯前向把圆弧角规整到 0°~360°，而本课把圆弧角规整到对称区间 -180°~+180°（[-π, π]）。为什么解锁倒车挡后，最短路径里的任何单段圆弧绝对值都绝不会超过 180°？",
        options: [
          "因为方向盘机械结构转不过 180°",
          "因为在同一颗最小转弯圆上，与其顺着前进方向绕超过半圈的大弧（如 +270°），不如直接挂倒挡往回退互补的小短弧（-90°）到达同一点且车头朝向完全一致，路程立省三分之二！",
          "因为角度超过 180° 时轮胎会打滑",
        ],
        answer: 1,
        explanation:
          "正倒双挡让圆周上任意两点都能走不超过半圆的短弧——仅这一条就彻底拔掉了上一课里所有被迫兜整圈 2πR 的冤枉路！",
      },
    },
    {
      title: "双魔镜对称：12 套基础式 × 4 = 48 槽位",
      short: "正倒、左右组合出 48 种走法，为什么只写 12 套公式就能一个不漏全算出来？",
      question:
        "允许每段自由选前进或倒车、选左满舵或右满舵后，最短路候选暴增到 48 个槽位！为什么不用写 48 套几何公式，只写 12 套再配两面“对称魔镜”就全齐了？",
      hint: "依次点按上方 ① 原样、② 倒放录像、③ 左右照镜、④ 双镜同开：看同一套公式输出的字母 L/R 和正负号 +/- 怎样整齐翻转并全部命中同一个终点！",
      check: {
        prompt:
          "有一套基础公式原本只求纯前进的“左进—直进—右进”（L⁺S⁺R⁺）。当同时打开“倒放录像魔镜（段长全加负号）”和“左右照镜魔镜（L 与 R 互换）”后，它自动算出了哪一种路线？",
        options: [
          "依然是 L⁺S⁺R⁺",
          "R⁻S⁻L⁻（倒放魔镜把三段前进 + 全翻成倒车 -，左右魔镜把 L、S、R 翻成 R、S、L，自动拿到全程倒车的右退—直退—左退公切路线！）",
          "S⁺S⁺S⁺",
        ],
        answer: 1,
        explanation:
          "倒放录像（前后时间反演）与左右照镜（空间轴对称）两两组合正好一变四，让代码量直接缩减四分之三且零人工推导失误！",
      },
    },
    {
      title: "窄路三把掉头 L|R|L 与等弧侧方揉库",
      short: "驾校最经典的“窄巷三把原地掉头 180°”和“S 形侧方移库”藏着什么几何规律？",
      question:
        "老司机在窄胡同里“三把满舵原地掉头 180°”和路边“S 形平行侧方停车”，在本课里分别对应哪两类走法？为什么只滚 3.1 米就能搞定？",
      hint: "在“① 原地 180° 三点掉头”中看右侧逐把航向账单：第 2 把挂倒挡向右打满 R⁻(-60°) 时，车屁股往右下退，车头朝向角是变大还是变小？",
      check: {
        prompt:
          "观察“② 侧方横移 1.5m 揉库”里的四段圆弧路线 R⁺ | L⁻ R⁻ | L⁺（分长 [+0.52, -1.07, -1.07, +0.52] m）：中间连续两段倒车圆弧有什么刚性几何特征？",
        options: [
          "中间两段全是笔直倒车 S",
          "中间第二段左退圆弧与第三段右退圆弧的长度严格相等（同为 1.07 m，组成完美对称的 S 形等弧横移）！",
          "第一段长度必须超过 20 米",
        ],
        answer: 1,
        explanation:
          "驾校教练常说的“倒到一半整把反打方向盘”，对应到最短曲线几何里就是四圆弧家族中间两段反向弧长严格相等的对称铁律！",
      },
    },
    {
      title: "90° 直角过渡弧与“最多五段封顶”",
      short: "为什么垂直车位换库时，夹在尖点与直道之间的圆弧不多不少必转 90°？",
      question:
        "从 1 号垂直车位 (0,0,+90°) 挪进隔壁 2 号垂直车位 (4.5,0,+90°)，五段路线 L⁺|R⁻₉₀S⁻L⁻₉₀|R⁺ 以 5.95 m 夺冠！为什么中间那两块紫色扇形圆弧必定精确等于 90°（四分之一圆）？",
      hint: "看左图两块紫色 90° 扇形：如果尖点后只倒转 60° 就急着接直道 S⁻，或者倒转 120° 再接直道，能不能微移尖点拉出一条斜切近道？",
      check: {
        prompt:
          "无论平面上起点与终点的位置、朝向多么刁钻，在空旷无障碍场地上总滚动路程最短的正倒挡光滑路径，最多只需要几段基本动作（L / S / R）？",
        options: [
          "距离越远需要的换挡段数越多，可能几十段",
          "最多 5 段封顶（即本例展示的双 90° 直角弧五段家族 L|R₉₀SL₉₀|R）！任何超过 5 段的走法都能化简成不超过 5 段的更短或等长路线",
          "最多只能走 2 段",
        ],
        answer: 1,
        explanation:
          "把无穷多种前进倒车搓方向盘的花样，严格收束到“最多 5 段、12×4=48 个算式”——这就是本课能做到微秒级一步求解的底气！",
      },
    },
    {
      title: "五强同台比短：画布点选最短正倒冠军",
      short: "回到仓库默认考题，对照正倒分段与尖点线索，直接在画布上点出全局最短冠军！",
      question:
        "回到仓库默认考题 (-1,-4,-20°) → (5,5,+25°)，转弯半径 R = 10 m：去重后画布上留下了 5 条形态各异的正倒候选路线——先看下方几何线索，再点击画布曲线选出最短冠军！",
      hint: "实线代表前进 (+)，紫色虚线代表倒车 (-)，橙色菱形 ◆ 代表停车换挡尖点：找哪条路线只在起点附近顺势短退一步借好角度，随后就一路顺畅前冲直达终点！",
      check: {
        prompt:
          "当一条候选路线同时包含正数前进段（如 +8.52m, +5.90m）和负数倒车段（如 -5.23m）时，算法按什么规则计算它的总路程来比大小？",
        options: [
          "直接带正负号相加 (-5.23 + 8.52 + 5.90 = 9.19m)，让倒车抵消前进里程",
          "对每一段长度先取绝对值再累加 |-5.23| + |+8.52| + |+5.90| = 19.65m（无论前进还是后退，轮胎在地面真实滚过的每一米都算数），挑总滚距最小者！",
          "只看换挡尖点个数，不看米数",
        ],
        answer: 1,
        explanation:
          "倒车可不会让轮胎磨损倒流！取绝对值之和 Σ|d_i| 才是真实的地面滚动弧长。",
      },
    },
    {
      title: "换挡罚分与邻车碰撞死穴：直通终章第 20 课",
      short: "加上换挡顿挫罚分谁会逆袭？两车位中间停着邻车时无障碍捷径会撞向哪？",
      question:
        "纯滚距冠军要来回换 2 次挡；如果实车给每次停车挂挡加一笔顿挫罚分会怎样？更关键的是：如果 1 号位和 2 号位中间停着一辆邻车，本课算出的捷径能自己躲开吗？",
      hint: "回想一下概览里的全流程架构图：输入端只传了起点、终点和最大弯曲度，有没有把旁边邻车的坐标传进去？",
      check: {
        prompt:
          "即将进入的收官第 20 课（Hybrid A* 有障碍自动泊车）会把本课当作核心子模块频繁调用。本课在真实地库自动泊车里究竟扮演什么角色？",
        options: [
          "第 20 课完全不做避障搜索，只调一次本课公式就盲开入库",
          "双重王牌引擎：① 提供考虑最小转弯半径与倒车的距离下界启发；② 充当近库“临门一脚解析冲刺”——前端靠三维网格搜索绕开邻车开进过道，一旦某节点调本课曲线经防撞检验无遮挡，立即一步精准贴入车位！",
          "只用来测量车位宽度",
        ],
        answer: 1,
        explanation:
          "前端网格搜索负责绕开墙壁与邻车，末端 Reeds-Shepp 曲线负责消除网格粗糙误差丝滑入位——两者合体就是现代量产自动泊车的标准答案 Hybrid A*！",
      },
    },
  ];

  function createInitialChapterStates() {
    return [
      { sceneIdx: 0, zoomMode: "full", answer: null, helpUsed: false, hintOpen: false, checkChoice: null, checkRevealed: false },
      { symIdx: 0, answer: null, helpUsed: false, hintOpen: false, checkChoice: null, checkRevealed: false },
      { caseIdx: 0, showDubins: true, answer: null, helpUsed: false, hintOpen: false, checkChoice: null, checkRevealed: false },
      { candKey: "ccscc_5", answer: null, helpUsed: false, hintOpen: false, checkChoice: null, checkRevealed: false },
      { pickedId: null, helpUsed: false, hintOpen: false, checkChoice: null, checkRevealed: false },
      { prediction: null, caseKey: "obstacle_crash", helpUsed: false, hintOpen: false, checkChoice: null, checkRevealed: false },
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
    return [0, 1, 1, 1, 2, 3][chapterIdx] ?? 0;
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
            "<strong>再想一想：</strong>结合左侧正倒分段、换挡尖点与圆弧对称提示再试一次，也可点“先看解析”。"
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

    const sc = DATA.chapter1_cusps.scenes[state.sceneIdx] || DATA.chapter1_cusps.scenes[0];

    setScene({
      kicker: "解锁倒车挡 · 有符号段长 ±d、零速换挡尖点 ◆ 与 ±180° 短弧规整",
      title: `${sc.title.split(" (")[0]}：正倒 ${f2(sc.rs.total_len)}m vs 纯前向 ${f2(sc.dubins.total_len)}m`,
      caption: "实线代表前进挡 D (+)，紫色虚线代表倒车挡 R (-)，橙色菱形 ◆ 为零速换挡尖点。",
      legend: [
        { swatch: "swatch-fwd", label: "前进段 D (+)" },
        { swatch: "swatch-rev", label: "倒车段 R (-)" },
        { swatch: "swatch-cusp", label: "换挡尖点 ◆ (零速)" },
        { swatch: "swatch-dubins", label: "纯前向 Dubins" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock(
      "切换仓库默认考题与上一课留下的“正后方退 1 米”悬念，看懂为什么换挡尖点处车头朝向丝滑连续、绝非硬折角。"
    );

    html += `
      <div class="preset-tabs">
        ${DATA.chapter1_cusps.scenes
          .map(
            (s, i) => `
          <button class="preset-tab ${state.sceneIdx === i ? "is-active" : ""}" type="button" data-action="ch1-scene" data-idx="${i}">
            <span class="preset-tab-title">${i === 0 ? "① 仓库默认考题 (R=10m)" : "② 破解上课悬念：退 1 米"}</span>
            <span class="preset-tab-sub">${s.badge}</span>
          </button>`
          )
          .join("")}
      </div>`;

    if (state.sceneIdx === 0) {
      html += `
        <div class="toggle-row">
          <button class="toggle-pill ${state.zoomMode === "full" ? "is-active" : ""}" type="button" data-action="ch1-zoom" data-zoom="full">全局视野 (对比 71.5m 纯前向巨圈)</button>
          <button class="toggle-pill ${state.zoomMode === "cusp_zoom" ? "is-active" : ""}" type="button" data-action="ch1-zoom" data-zoom="cusp_zoom">放大观察换挡尖点 ◆</button>
        </div>`;
    }

    html += `
      <section class="panel-block">
        <p class="panel-label">物理可行性判断</p>
        <p class="prompt">上一课刚讲过前轮转向小车开不上尖角折线（因为车头朝向不能零秒突变）；为什么本课路线里的橙色<strong>换挡尖点 <code>◆</code></strong> 看着也有个尖角，真车却能稳稳开过去？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.answer === "cusp_smooth" ? "is-correct" : ""}" type="button" data-action="ch1-answer" data-value="cusp_smooth">因为在尖点处车辆先刹停到零速 (v = 0)，且倒车圆弧结束与前进圆弧出发共享一模一样的车头朝向 (+10.0°)！只需停稳把挡位从 R 切到 D、反打方向盘即可平顺起步（正呼应第 17 课 MPC 第 4 章！）</button>
          <button class="choice ${state.answer === "instant_turn" ? "is-wrong" : ""}" type="button" data-action="ch1-answer" data-value="instant_turn">因为本课悄悄把小车改成了能原地零半径自转 180° 的圆盘机器人</button>
        </div>
      </section>`;

    if (state.answer === null) {
      html += `
        <div class="hint-row">
          <button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button>
        </div>`;
    } else {
      const msg =
        "点一下“放大观察换挡尖点 ◆”看得一清二楚：<code>R⁻</code> 倒车退到尖点 <code>(-6.15, -3.55)</code> 时车头指向 <code>+10.0°</code>，紧接着 <code>L⁺</code> 前进发车时车头<strong>依然精确指向 <code>+10.0°</code></strong>——地面轨迹之所以折返成尖点，仅仅因为车速从负过零变正，车身姿态全程光滑连续！再切到“② 破解上课悬念”，上一课的 <code>7.28 m</code> 跑道圈直接被 <code>S⁻ = -1.00 m</code> 一把直退秒杀！";
      if (state.answer === "cusp_smooth") {
        html += state.helpUsed
          ? callout("neutral", `<strong>换挡尖点处车速归零、前后两段圆弧车头切线朝向完全连续。</strong>${msg}`)
          : callout("correct", `<strong>透彻无比！第 17、18、19 三课在这里彻底贯通了！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>小车底盘最小转弯半径一点没变！尖点处车头朝向分毫未跳，只是停稳从倒车挡换成了前进挡！</strong>${msg}`);
      }

      html += deepDiveHtml(
        "第二遍对照源码：Path 容器、mod2pi 与 interpolate 有向插值",
        "仓库 <code>reeds_shepp_path_planning.py</code> 第 25–36 行定义 <code>Path</code>：<code>lengths</code> 用正负号编码前进与倒车，<code>directions</code> 逐点标记 <code>+1 / -1</code>；第 52–60 行 <code>mod2pi(x)</code> 与 C++ <code>fmod</code> 对齐将角度折回 <code>[-π, π]</code>；第 380–401 行 <code>interpolate</code> 在 <code>dist &lt; 0</code> 时按负弧长后退采样，自动生成与真实前轮转向倒车严格一致的坐标与偏航角。"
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

    const ch2 = DATA.chapter2_symmetries;
    const curVar = ch2.variants[state.symIdx] || ch2.variants[0];
    const symLabels = [
      "① 原样直算",
      "② 倒放录像 (正↔退)",
      "③ 左右照镜 (L↔R)",
      "④ 双镜同开 (正↔退 + L↔R)",
    ];
    const curLabel = symLabels[state.symIdx] || symLabels[0];

    setScene({
      kicker: "双魔镜对称展开 · 12 套基础几何式 × 4 重变换 = 48 个候选槽位",
      title: `${curLabel} → 输出 ${curVar.word} (分毫不差命中同一终点!)`,
      caption: "单套三圆换向公式经原样、倒放录像、左右照镜与双镜同开变出 4 条同终点路线。",
      legend: [
        { swatch: "swatch-fwd", label: "前进圆弧 (+)" },
        { swatch: "swatch-rev", label: "倒车圆弧 (-)" },
        { swatch: "swatch-cusp", label: "换挡尖点 ◆" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock(
      "依次切换四种魔镜调用，亲眼验证同一套基础几何公式如何自动衍生出正退互换、左右镜像的 4 条精准路线。"
    );

    html += `
      <div class="preset-tabs">
        ${ch2.variants
          .map(
            (v, i) => `
          <button class="preset-tab ${state.symIdx === i ? "is-active" : ""}" type="button" data-action="ch2-sym" data-idx="${i}">
            <span class="preset-tab-title">${i === 0 ? "① 原样直算" : i === 1 ? "② 倒放录像 (正↔退)" : i === 2 ? "③ 左右照镜 (L↔R)" : "④ 双镜同开 ★"}</span>
            <span class="preset-tab-sub">${v.word} · 总长 ${f2(v.total_len)}m</span>
          </button>`
          )
          .join("")}
      </div>

      <section class="panel-block">
        <p class="panel-label">倒放录像魔镜直觉判断</p>
        <p class="prompt">为什么“② 倒放录像”分支先拿<strong>前后对称坐标 <code>(-x, y, -φ)</code></strong> 喂给原公式，再把返回的三段长度全部添上负号 <code>[-d]</code>，车就能严丝合缝停进真正的目标 <code>(+x, y, +φ)</code>？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.answer === "time_rev" ? "is-correct" : ""}" type="button" data-action="ch2-answer" data-value="time_rev">因为把同一套方向盘动作“倒着放录像”（进变退、退变进），车身在前后 X 方向的位移和车头转角变化恰好双双反号，而左右 Y 偏移不变！先求 (-x, y, -φ) 的正放解再取负倒放，自然精准落在 (+x, y, +φ)！</button>
          <button class="choice ${state.answer === "coincidence" ? "is-wrong" : ""}" type="button" data-action="ch2-answer" data-value="coincidence">只是在 (0.6, 0.35) 这个特殊点凑巧蒙对，换个终点坐标就会偏掉</button>
        </div>
      </section>`;

    if (state.answer === null) {
      html += `
        <div class="hint-row">
          <button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button>
        </div>`;
      } else {
      const msg =
        "物理对称性就是最强的省代码神器：<strong>倒放录像管前后正退互换，左右照镜管左右方向盘互换</strong>——两面魔镜一组合，原本要写 48 个极易写错正负号的反三角函数，现在只写 12 个清爽基础式就滴水不漏！";
      if (state.answer === "time_rev") {
        html += state.helpUsed
          ? callout("neutral", `<strong>时间反演对称将 (-x, y, -φ) 的前向解精确映射为 (+x, y, +φ) 的倒放解。</strong>${msg}`)
          : callout("correct", `<strong>拍案叫绝！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>这是全平面处处成立的严格几何对称恒等式，对任意目标位姿都零误差命中！</strong>${msg}`);
      }

      html += deepDiveHtml(
        "第二遍对照源码：generate_path 四分支与克莱因四元群 (12 × 4 = 48)",
        "对照仓库 <code>reeds_shepp_path_planning.py</code> 第 272–340 行：<code>generate_path</code> 对 <code>path_functions</code> 列表里的 12 个基础函数循环调用四次——<code>path_func(x, y, dth)</code>、<code>timeflip(path_func(-x, y, -dth))</code>、<code>reflect(path_func(x, -y, -dth))</code> 与 <code>timeflip + reflect(path_func(-x, -y, dth))</code>，在群论中对应克莱因四元群 <code>Z₂ × Z₂</code>，完整覆盖 Reeds &amp; Shepp 1990 论文的全部 48 个带符号词！"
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

    const cur = DATA.chapter3_maneuvers.cases[state.caseIdx] || DATA.chapter3_maneuvers.cases[0];

    setScene({
      kicker: "窄空间揉库双绝技 · 三把原地掉头 (L|R|L) 与对称等弧侧移 (LR|LR)",
      title: `${cur.title} → 总长 ${f2(cur.rs.total_len)}m (纯前向需绕 ${f2(cur.dubins.total_len)}m!)`,
      caption: "右侧逐把列出挡位 D/R、方向盘 L/R 与车头偏航角的累加账单。",
      legend: [
        { swatch: "swatch-fwd", label: "前进圆弧 (+)" },
        { swatch: "swatch-rev", label: "倒车圆弧 (-)" },
        { swatch: "swatch-cusp", label: "换挡尖点 ◆" },
        { swatch: "swatch-dubins", label: "纯前向大绕圈对比" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock(
      "切换原地 180° 三点掉头与侧方 1.5m 平行揉库，看懂正倒交替怎样用短短 3.1 米化解“车轮不能横移”的限制。"
    );

    html += `
      <div class="preset-tabs">
        ${DATA.chapter3_maneuvers.cases
          .map(
            (c, i) => `
          <button class="preset-tab ${state.caseIdx === i ? "is-active" : ""}" type="button" data-action="ch3-case" data-idx="${i}">
            <span class="preset-tab-title">${i === 0 ? "① 原地 180° 三把掉头" : "② 侧方横移 1.5m 揉库"}</span>
            <span class="preset-tab-sub">${c.rs.word} = ${f2(c.rs.total_len)}m</span>
          </button>`
          )
          .join("")}
      </div>

      <div class="toggle-row">
        <button class="toggle-pill ${state.showDubins ? "is-active" : ""}" type="button" data-action="ch3-dubins">叠加对比上一课纯前向大绕圈 (${f2(cur.dubins.total_len)}m)</button>
      </div>

      <section class="panel-block">
        <p class="panel-label">核对右侧三把方向账单并判断</p>
        <p class="prompt">在 <code>① 原地 180° 三把掉头 L⁺(+60°) | R⁻(-60°) | L⁺(+60°)</code> 里，第二把明明<strong>把方向盘往右打满了（<code>R</code>）</strong>，为什么退完这一把后，车头朝向不但没往右减，反而从 <code>+60°</code> 继续逆时针涨到了 <code>+120°</code>？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.answer === "rev_right_ccw" ? "is-correct" : ""}" type="button" data-action="ch3-answer" data-value="rev_right_ccw">因为第二把挂的是倒车挡 (弧长 -60° < 0)！往右打满后退时，车屁股往右下方摆，车头自然继续往左上方（逆时针）翘起：60° - (-60°) = +120°，和前后两把左前进完美同向接力！</button>
          <button class="choice ${state.answer === "wrong_sign" ? "is-wrong" : ""}" type="button" data-action="ch3-answer" data-value="wrong_sign">公式算错了符号，右打满倒车应该把车头退回 0° 才对</button>
        </div>
      </section>`;

    if (state.answer === null) {
      html += `
        <div class="hint-row">
          <button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button>
        </div>`;
    } else {
      const msg =
        "老司机肌肉记忆背后的第一性原理彻底通透了：<strong>“左打满前进 → 右打满倒退 → 左打满前进”</strong>三把方向之所以能原地掉头，全靠“车速变负 × 转角变反 = <strong>负负得正</strong>”——三把偏航角 <code>+60° + 60° + 60° = +180°</code> 全程同向累加，而前后位置刚好相互抵消归零！";
      if (state.answer === "rev_right_ccw") {
        html += state.helpUsed
          ? callout("neutral", `<strong>右满舵倒车与左满舵前进产生相同方向的逆时针车头转角增量。</strong>${msg}`)
          : callout("correct", `<strong>豁然开朗！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>如果挂倒挡还保持左打满 (L⁻)，那才会原路退回 0°！反打成右满舵倒车 (R⁻) 才能让车头继续逆时针转到 +120°！</strong>${msg}`);
      }

      html += deepDiveHtml(
        "第二遍对照源码：left_x_right_x_left 与 left_right_x_left_right",
        "对应仓库 <code>reeds_shepp_path_planning.py</code> 第 114–126 行（<code>CCC</code> 三圆掉头，条件 <code>u1 &le; 4.0</code>）与第 159–191 行（<code>CCCC</code> 四圆揉库 <code>left_right_x_left_right / left_x_right_left_x_right</code>，返回 <code>[t, u, -u, -v]</code> 或 <code>[t, -u, -u, v]</code>）：注意第 164 行注释指出在 <code>u1 &le; 2</code> 内等中间弧公式才可能是全局最优。"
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

    const ch4 = DATA.chapter4_ninety_deg;
    const curItem =
      ch4.candidates.find((c) => c.key === state.candKey) || ch4.candidates[0];

    setScene({
      kicker: "直角过渡家族 CCSC / CSCC / CCSCC · 固定 90° 四分之一圆弧与五段封顶",
      title: `${curItem.label}：${curItem.data.word} = ${f2(curItem.data.total_len)}m`,
      caption: "紫色阴影扇形标出精确转满 90.0° (-π/2 = -1.57m) 的两段直角过渡圆弧。",
      legend: [
        { swatch: "swatch-fwd", label: "前进微调弧 (+)" },
        { swatch: "swatch-rev", label: "倒车直角弧与直道 (-)" },
        { swatch: "swatch-cusp", label: "换挡尖点 ◆" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock(
      "在相邻垂直车位换库现场切换对比五段 CCSCC、四段 CCSC 与三段纯前向 CSC，看懂 90° 直角过渡弧的几何极值成因。"
    );

    html += `
      <div class="preset-tabs three">
        ${ch4.candidates
          .map(
            (c) => `
          <button class="preset-tab ${state.candKey === c.key ? "is-active" : ""}" type="button" data-action="ch4-cand" data-key="${c.key}">
            <span class="preset-tab-title">${c.data.word}</span>
            <span class="preset-tab-sub">${f2(c.data.total_len)}m${c.key === "ccscc_5" ? " ★" : ""}</span>
          </button>`
          )
          .join("")}
      </div>

      <section class="panel-block">
        <p class="panel-label">极值几何直觉判断</p>
        <p class="prompt">看左图冠军 <code>L⁺ | R⁻₉₀ S⁻ L⁻₉₀ | R⁺</code> 的两块紫色直角扇形：为什么夹在<strong>换挡尖点 ◆</strong> 与<strong>直退段 <code>S⁻</code></strong> 之间的圆弧，最优转角必然分毫不差锁死在 <strong><code>90°（π/2 = 1.571 m）</code></strong>？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.answer === "rect_tangent" ? "is-correct" : ""}" type="button" data-action="ch4-answer" data-value="rect_tangent">因为若尖点后转角不足 90° 或超过 90° 就接直道 S，总能微挪尖点位置拉出一条斜切直线抄近道缩短总长；唯独转满整整 90°（直道与两相切圆连心线垂直）时斜切余量为零，达到严格最短极值！</button>
          <button class="choice ${state.answer === "easy_code" ? "is-wrong" : ""}" type="button" data-action="ch4-answer" data-value="easy_code">只是写代码时图省事随便填了个整数 90°，真实最优角其实是 73.5°</button>
        </div>
      </section>`;

    if (state.answer === null) {
      html += `
        <div class="hint-row">
          <button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button>
        </div>`;
    } else {
      const msg =
        "丝毫不差！<code>90° (π/2)</code> 绝不是工程近似，而是严格证明的<strong>精确极值直角</strong>——正因为这一段圆弧被锁死成常数 <code>π/2</code>，原本含有 4~5 个未知数的复杂超越方程组瞬间降维，靠初中勾股定理 <code>sqrt(u₁² - 4)</code> 就能一步算出解析解！";
      if (state.answer === "rect_tangent") {
        html += state.helpUsed
          ? callout("neutral", `<strong>换向尖点圆接公切直线的一阶极值条件严格锁定过渡圆弧角为 90° (π/2)。</strong>${msg}`)
          : callout("correct", `<strong>一击必中！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>90° (π/2) 是百分之百精确的数学极值结论！正因为锁死了 90°，五段式才拥有简洁的根式解析解！</strong>${msg}`);
      }

      html += deepDiveHtml(
        "第二遍对照源码：后 5 个 *90* 基础函数与五段封顶",
        "翻开仓库 <code>reeds_shepp_path_planning.py</code> 第 194–269 行：<code>left_x_right90_straight_left</code>、<code>left_x_right90_straight_right</code>（<code>CCSC</code>）、<code>left_straight_right90_x_left</code>、<code>left_straight_left90_x_right</code>（<code>CSCC</code>）以及唯一五段函数 <code>left_x_right90_straight_left90_x_right</code>（<code>CCSCC</code>，要求 <code>u1 &ge; 4.0</code>）全部硬编码返回 <code>&plusmn;math.pi/2</code>，与本图紫色扇形一一对应。"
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
      kicker: "五强同台比短 · 仓库默认考题零剧透画布点选",
      title: picked
        ? `已选 ${picked.word}：总轮距 ${f2(picked.total_len)}m ${picked.id === ch5.best_id ? "★ 全场最短冠军!" : `(比冠军多滚 ${f2(picked.total_len - best.total_len)}m)`}`
        : "对照正倒线型与尖点位置线索，直接点击画布上的 5 条候选曲线选出最短冠军！",
      caption: "点选前不剧透任何候选里程；点击曲线或徽章后揭晓正/倒分项账单。",
      legend: [
        { swatch: "swatch-fwd", label: "前进段 D (+)" },
        { swatch: "swatch-rev", label: "倒车段 R (-)" },
        { swatch: "swatch-cusp", label: "换挡尖点 ◆" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock(
      "先看公开的起止位姿、转弯半径与线型线索排除大绕弧路线，再直接在画布上点选候选曲线核对真实总滚距排行榜。"
    );

    html += `
      <div class="inspect-card">
        <p class="inspect-title">点选前公开几何线索（无候选长度剧透）</p>
        <dl class="inspect-grid">
          <div><dt>起止车姿与最小半径</dt><dd>(-1,-4,-20°) → (5,5,+25°), R=10m</dd></div>
          <div><dt>上一课纯前向基准</dt><dd>Dubins RSR 需绕 71.51 m 大圈</dd></div>
          <div><dt>画布线型与符号约定</dt><dd>实线=前进(+) | 虚线=倒车(-) | ◆=换挡</dd></div>
          <div><dt>肉眼排雷观察重点</dt><dd>谁短退调角即直冲，谁在大圆上绕远？</dd></div>
        </dl>
      </div>`;

    html += `
      <section class="panel-block">
        <p class="panel-label">直接点击画布曲线或下方候选按钮</p>
        <div class="choice-row">
          ${ch5.candidates
            .map((c) => {
              let cls = "";
              if (picked && c.id === state.pickedId) {
                cls = c.id === ch5.best_id ? "is-correct" : "is-wrong";
              }
              return `<button class="choice ${cls}" type="button" data-action="ch5-pick" data-id="${c.id}"><strong>${c.word}</strong> · ${picked ? `${f2(c.total_len)}m` : `${c.cusp_count}次换挡`}</button>`;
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
      const detail = `核对右侧揭晓的五强成绩单：<strong>冠军 <code>R⁻|L⁺R⁺</code> 仅用 <code>5.23m</code> 倒车 + <code>14.42m</code> 前进 = <code>19.65 m</code> 一举夺魁</strong>（比纯前向 Dubins <code>71.51 m</code> 立省 <code>51.86 m</code>）！亚军四段式 <code>R⁺|L⁻R⁻|L⁺（28.34 m）</code>来回换了 2 次挡；而其余三条候选都在半径 <code>10 m</code> 的大贴身圆上往外多兜了十几到三十几米远弧！`;

      if (picked.id === ch5.best_id) {
        html += state.helpUsed
          ? callout("neutral", `<strong>揭晓全局最短冠军：R⁻|L⁺R⁺（总轮距 19.65 m）。</strong>${detail}`)
          : callout("correct", `<strong>一锤定音！一眼识破“短退一步借角度、顺势前冲”的最短走法！</strong>${detail}`);
      } else {
        html += callout(
          "wrong",
          `<strong>你点的 ${picked.word} 总轮距为 ${f2(picked.total_len)} m，比冠军 R⁻|L⁺R⁺（${f2(best.total_len)} m）多滚了 ${f2(picked.total_len - best.total_len)} m！</strong>${detail}`
        );
      }

      html += deepDiveHtml(
        "第二遍对照源码：set_path 近似去重、步长守卫与 calc_paths",
        "正如概览页 Archify 流水线图所示：<code>generate_path</code> 遍历 48 槽位时，先检查短弧步长守卫（若 <code>0.1 * 总长 &lt; |d| &lt; step_size</code> 则告警返回 <code>[]</code>），再交由 <code>set_path</code> 过滤同 <code>ctypes</code> 且长度差 <code>&le; step_size</code> 的重复解（本考题从 48 槽精简留下这 5 条独立候选），最后在 <code>reeds_shepp_path_planning</code> 第 433 行以 <code>min(paths, key=lambda p: abs(p.L))</code> 锁定最短解。"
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
        <p class="eyebrow">光滑运动学三部曲中篇收官 · Reeds-Shepp 规则卡</p>
        <h2 id="summary-title">Reeds-Shepp 正倒挡曲线的四句话</h2>
        <ol class="summary-list">
          <li><strong>零速尖点破绕圈：</strong>负段长解锁倒车挡，尖点处车速归零、车头朝向连续，<code>-180°~+180°</code> 对称短弧彻底终结超半圈傻绕弯。</li>
          <li><strong>双面魔镜一变四：</strong>6 大几何家族共 12 套基础式，乘上“倒放录像（正退互换）+ 左右照镜（左右互换）”微秒级扫遍 48 槽位。</li>
          <li><strong>掉头揉库五段封顶：</strong>三把原地掉头靠 <code>L|R|L</code> 负负得正同向叠角，侧方平移靠 <code>CCCC</code> 等长倒车 S 弯，垂直换库靠 <code>90°</code> 直角过渡弧。</li>
          <li><strong>换挡避障迎终章：</strong>计入倒车与换挡罚分可告别频繁搓车，嵌入三维车姿绕障搜索即直达自动泊车终章 <strong>Hybrid A*</strong>！</li>
        </ol>

        <table class="compare-table" aria-label="光滑运动学与自动泊车规划三部曲演进">
          <thead>
            <tr><th>三部曲</th><th>允许挡位与环境</th><th>核心机制</th><th>最擅长的工程舞台</th></tr>
          </thead>
          <tbody>
            <tr><td><a class="inline-link" href="../dubins-path/index.html" data-external="true">18. Dubins</a></td><td>只准前进 · 空旷无障</td><td>4 公切 + 2 相吻共 6 式直算</td><td>固定翼航线、潜航器、前向连边</td></tr>
            <tr><td><strong>19. Reeds-Shepp</strong></td><td><strong>前进+倒车 · 空旷无障</strong></td><td><strong>12×4=48 带尖点对称直算</strong></td><td><strong>窄巷掉头、揉库、近库解析冲刺</strong></td></tr>
            <tr><td><a class="inline-link" href="../hybrid-a-star/index.html" data-external="true">20. Hybrid A*</a></td><td>前进+倒车 · <strong>有障碍车库</strong></td><td>三维车姿避障搜索 + RS 入位</td><td>地库垂直/侧方有墙有邻车自动泊车</td></tr>
          </tbody>
        </table>

        <p class="next-lesson">
          <strong>丝滑递进 · 冲击 20 课大满贯终章：</strong><br>
          • <strong>最后一块拼图：</strong>刚才亲眼看到“中间停辆邻车，5 条无障碍捷径全员穿墙撞车”——怎样让小车先聪慧地开进过道绕过邻车与立柱，再在车位前调用本课曲线一把倒车入位？进入终章 <a class="inline-link" href="../hybrid-a-star/index.html" data-external="true"><strong>第 20 课：Hybrid A* 有障碍自动泊车路径规划 →</strong></a><br>
          • 回看概念桥与上下游闭环：<a class="inline-link" href="../reverse-cusp/index.html">第 18.5 课：倒车尖点、双魔镜对称与三把揉库</a> · <a class="inline-link" href="../dubins-path/index.html" data-external="true">第 18 课：Dubins 纯前向曲线</a> · <a class="inline-link" href="../mpc-speed-steer/index.html" data-external="true">第 17 课：MPC 尖点闭环跟踪</a> · <a class="inline-link" href="../index.html">20 门算法学习地图</a>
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
    const curCase =
      ch6.cases.find((c) => c.key === state.caseKey) || ch6.cases[3];

    setScene({
      kicker: "换挡顿挫权衡与邻车碰撞边界 · 倒车/换挡罚分实验与通往第 20 课",
      title: revealed
        ? curCase.title
        : "1号位与2号位正中间停着一辆邻车：纯解析 Reeds-Shepp 还能安全移库吗？",
      caption: "先预测再切换 ①~④ 四组实验，看换挡罚分如何改变冠军、邻车障碍如何吹响第 20 课号角。",
      legend: [
        { swatch: "swatch-fwd", label: "前进轨迹 / 过道绕障示意" },
        { swatch: "swatch-rev", label: "倒车轨迹 (-)" },
        { swatch: "swatch-warn", label: "停放邻车与穿墙碰撞" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock(
      "先预测两车位中间停有邻车时的碰撞结果，再切换四组代价权重与邻车遮挡实验，直通终章第 20 课 Hybrid A*。"
    );

    html += `
      <section class="panel-block">
        <p class="panel-label">先预测再验证</p>
        <p class="prompt">从 1 号车位 <code>(0,0,+90°)</code> 换到隔壁 2 号车位 <code>(4.5,0,+90°)</code> 时，如果两车位正中间停着一辆邻车，直接调用本课无障碍公式会发生什么？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.prediction === "auto_avoid" ? "is-wrong" : ""}" type="button" data-action="ch6-predict" data-value="auto_avoid">会自动向上开进宽过道绕过邻车再倒车入库</button>
          <button class="choice ${state.prediction === "all_crash" ? "is-correct" : ""}" type="button" data-action="ch6-predict" data-value="all_crash">全部撞穿邻车！因为本课只是空旷平面的两点解析连边尺，根本不知道中间有车；必须靠下一课 Hybrid A* 先在过道搜索避障车姿，近库时再调本课曲线一把入位！</button>
        </div>
      </section>`;

    if (!revealed) {
      html += `
        <div class="hint-row">
          <button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button>
        </div>`;
    } else {
      const msg =
        "看左图第 ④ 组一目了然：5 条无障碍捷径无一幸免横穿中间红色邻车！只有像上方绿色虚线那样先驶出车位进入过道绕开邻车（靠<strong>下一课三维车姿避障搜索</strong>），对准角度后再调本课曲线倒车入库才能破局！再切 ① → ② → ③ 还能看到：随着换挡罚分与倒车权重调高，胜出路线依次从 <strong>2 次换挡（<code>L⁺|R⁻S⁻L⁻|R⁺</code>）→ 1 次换挡（<code>R⁺S⁺L⁺|R⁻</code>）→ 0 次换挡（<code>R⁺S⁺L⁺</code>）</strong>顺滑过渡！";
      if (state.prediction === "all_crash") {
        html += state.helpUsed
          ? callout("neutral", `<strong>本课不含障碍物检测，需嵌入第 20 课 Hybrid A* 搜索框架实现有障碍自动泊车。</strong>${msg}`)
          : callout("correct", `<strong>人间清醒！终章 Hybrid A* 登场的理由已经呼之欲出了！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>输入参数里连障碍物坐标都没有，它怎么知道中间停了车？看左图红虚线全员穿墙撞车！</strong>${msg}`);
      }

      html += `
        <div class="preset-tabs">
          ${ch6.cases
            .map(
              (c) => `
            <button class="preset-tab ${c.key === "obstacle_crash" ? "is-warn" : ""} ${state.caseKey === c.key ? "is-active" : ""}" type="button" data-action="ch6-case" data-key="${c.key}">
              <span class="preset-tab-title">${c.title.split(" (")[0]}</span>
              <span class="preset-tab-sub">${
                c.winner_id
                  ? `胜出: ${c.scores.find((s) => s.id === c.winner_id).word}`
                  : "5 条捷径全员撞车!"
              }</span>
            </button>`
            )
            .join("")}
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
        if (idx === 0) state.answer = "cusp_smooth";
        else if (idx === 1) state.answer = "time_rev";
        else if (idx === 2) state.answer = "rev_right_ccw";
        else if (idx === 3) state.answer = "rect_tangent";
        else if (idx === 4) state.pickedId = DATA.chapter5_hit_test.best_id;
        else if (idx === 5) state.prediction = "all_crash";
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
      case "ch1-scene":
        state.sceneIdx = Number(el.dataset.idx);
        renderLesson();
        break;
      case "ch1-zoom":
        state.zoomMode = el.dataset.zoom;
        renderLesson();
        break;
      case "ch1-answer":
        state.helpUsed = false;
        state.answer = el.dataset.value;
        renderLesson();
        break;

      // Chapter 2
      case "ch2-sym":
        state.symIdx = Number(el.dataset.idx);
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
      case "ch3-dubins":
        state.showDubins = !state.showDubins;
        renderLesson();
        break;
      case "ch3-answer":
        state.helpUsed = false;
        state.answer = el.dataset.value;
        renderLesson();
        break;

      // Chapter 4
      case "ch4-cand":
        state.candKey = el.dataset.key;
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
