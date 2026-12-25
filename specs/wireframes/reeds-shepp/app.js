/* Interactive 6-chapter guided lesson state machine for Reeds-Shepp Path Planning.
 * Strictly stateless across reloads (zero localStorage / sessionStorage writes).
 */
(() => {
  "use strict";

  const DATA = window.REEDS_SHEPP_WIREFRAME;
  const DRAW = window.REEDS_SHEPP_DRAW;
  const f2 = (v) => (Math.round((Number(v) + 1e-9) * 100) / 100).toFixed(2);

  const RULE_STEPS = [
    "旋移缩至起点单位圆 (x, y, φ)",
    "12 基函数 × 4 群对称遍历 48 槽位",
    "set_path 去重并算 Σ|d_i| 总轮距",
    "选最短词按 ±step 插值正倒轨迹",
  ];

  const CHAPTERS = [
    {
      title: "有符号弧长 ±d 与换向尖点 (Cusp)",
      short: "给 Dubins 装上倒车挡省下 72.5% 路程！尖角为什么能丝滑开过去？",
      question:
        "仓库默认考题 (-1,-4,-20°) → (5,5,+25°), R=10m：纯前向 Dubins 足足要绕 71.51m 大圈，Reeds-Shepp 只用 19.65m 的 R⁻|L⁺R⁺ 就到了！左下角那个折返“尖点”真车开得过去吗？",
      hint: "对比不可行驶折线（不停稳硬拧车头 90°）与橙色菱形尖点 ◆：在尖点 (-6.1, -3.5) 处，R⁻ 结束时的车头朝向与 L⁺ 起步时的车头朝向分别是多少度？",
      check: {
        prompt:
          "对比上一课 Dubins 将角度规整到 [0, 2π)，本课 reeds_shepp_path_planning.py 的 mod2pi(x) 将角度规整到 [-π, π]。为什么解锁倒车挡后，最优路径中的单段圆弧转角绝对值绝不会超过 180° (π)？",
        options: [
          "因为方向盘机械结构转不过 180°",
          "因为在同一个伴生圆上，往前绕超过 180° 的优弧（如 +270°），不如直接挂倒挡反向退行互补劣弧（-90°）到达同一点且朝向完全相同，路程从 1.5πR 骤降至 0.5πR！",
          "因为源码漏写了大于 180° 的情况",
        ],
        answer: 1,
        explanation:
          "正负双挡让圆周上任意两点都能走不超过半圆的劣弧——仅这一条性质就砍掉了纯前向曲线里大量昂贵的 2πR 掉头大圈！",
      },
    },
    {
      title: "12×4 = 48 对称群魔法：timeflip 与 reflect",
      short: "为什么源码只写 12 个基础函数，套 4 行对称调用就能横扫 48 种正倒曲线？",
      question:
        "允许每段正/退、左/右自由组合后，最短路径候选暴增到 48 个槽位！为什么 generate_path 只写了 12 个基础函数，就能一个不漏全算出来？",
      hint: "点击切换 ① 原式、② timeflip、③ reflect、④ 时空双反：观察同一个函数 left_x_right_x_left 输出的字母 L/R 和正负号 +/- 发生了怎样整齐的镜像翻转！",
      check: {
        prompt:
          "基础函数 left_straight_right(x, y, φ) 原本只求纯前进“左—直—右”（L⁺S⁺R⁺）。在 generate_path 第 4 分支同时施加 timeflip（段长取负）与 reflect（L↔R 互换）后，它求出了哪一种路径词？",
        options: [
          "依然是 L⁺S⁺R⁺",
          "R⁻S⁻L⁻（timeflip 将三段全部翻为倒车负值 -，reflect 将 ['L','S','R'] 左右互换为 ['R','S','L']，即全程倒车的右—直—左公切曲线！）",
          "S⁺S⁺S⁺",
        ],
        answer: 1,
        explanation:
          "时间反演（前进 ↔ 倒车）与空间反射（左舵 ↔ 右舵）构成优美的克莱因四元群 Z₂×Z₂，让代码量直接缩减为原来的 1/4！",
      },
    },
    {
      title: "窄路三点掉头 L|R|L 与侧方揉库 LR|LR",
      short: "老司机的“三把方向原地掉头 180°”和“S 形侧方停车”如何精确成式？",
      question:
        "驾校最经典的“窄巷三把满舵原地掉头 180°”和“侧方平行横移 1.5m 倒库”，在 Reeds-Shepp 方程里对应哪两大家族？为什么只花 3.1 米就能搞定？",
      hint: "在“① 原地 180° 三点掉头”中查看右侧航向账单：第 2 把挂倒挡向右打死 R⁻(-60°) 时，车屁股往右下退，车头朝向是变大还是变小？",
      check: {
        prompt:
          "观察源码 left_right_x_left_right 与 left_x_right_left_x_right（用于侧方近距移位的 CCCC 四圆弧家族）：它们返回的四段长度 [t, u, -u, -v] 或 [t, -u, -u, v] 有什么共同铁律？",
        options: [
          "四段全是直线 S",
          "中间第二段与第三段圆弧的长度绝对值严格相等（同为 u，构成对称 S 形过渡）！这是庞特里亚金极值原理对四段最优曲线导出的刚性几何条件",
          "第一段长度必须大于 50 米",
        ],
        answer: 1,
        explanation:
          "驾校教练口中的“倒车入库回打时机对称”，在微分几何里一字不差就对应着 CCCC 家族的等中间弧 [-u, -u] 定理！",
      },
    },
    {
      title: "神秘 90° (π/2) 直角弧与五段 CCSCC 封顶",
      short: "为什么源码最后 5 个函数全都硬编码了 ±π/2？最长为什么只到 5 段？",
      question:
        "翻开源码第 189–266 行，为什么最后 5 个基础函数名字里全写死了 right90 / left90（弧长固定 ±π/2 = 90°），而且最多只到 5 段 CCSCC 就不再增加段数了？",
      hint: "看左图 1 号车位换到 2 号车位的两块紫色扇形：如果在换向尖点后只倒转 60° 就过早接直线 S，或者倒转 120° 再接直线，总长度会发生什么？",
      check: {
        prompt:
          "依据 Reeds & Shepp (1990) 完备性定理及仓库全部 12 个基础函数，无障碍平面内连接任意起止位姿的全局最短正倒挡路径，最多包含几段基本运动（L / S / R）？",
        options: [
          "无限多段，距离越远换挡段数越多",
          "最多 5 段（即唯一五段基函数 left_x_right90_straight_left90_x_right 生成的 C|C₉₀SC₉₀|C 家族）！任何超过 5 段的路径都能被 ≤5 段更短或等长路径替代",
          "最多 2 段",
        ],
        answer: 1,
        explanation:
          "从无穷维正倒挡控制空间，严格收敛到“最多 5 段、12×4=48 个闭合公式”——这就是解析运动学规划最震撼的数学美感！",
      },
    },
    {
      title: "五雄逐鹿：画布直接点选最短正倒冠军",
      short: "回到仓库默认考题，直接点击画布上的 5 条候选轨迹找出全局最短解！",
      question:
        "仓库 main() 实测考题 (-1,-4,-20°) → (5,5,+25°), R=10m：calc_paths 去重后留下 5 条正倒挡候选轨迹——直接点击画布曲线或徽章，预测谁夺得全局最短总轮距冠军？",
      hint: "实线代表前进段 (+)，紫色虚线代表倒车段 (-)，橙色菱形 ◆ 代表停车换挡尖点：找一找哪条轨迹顺势短退一步调准角度后，直接顺畅前冲抵达终点！",
      check: {
        prompt:
          "查看源码 set_path（第 64 行）与 reeds_shepp_path_planning（第 433 行）：当一条路径同时包含正数前进段与负数倒车段时，总代价 path.L 是怎样计算的？",
        options: [
          "直接代数相加 sum(lengths)，让倒车负长度抵消前进正长度",
          "对每段长度取绝对值累加 path.L = sum(np.abs(lengths))（无论前进还是后退，车轮真实滚过的每一米都计入总里程），再选 path.L 最小者！",
          "只计算最后一段的长度",
        ],
        answer: 1,
        explanation:
          "如果直接代数相加，一进一退岂不变成 0 米永动机了！取绝对值之和 Σ|d_i| 才是真实的轮胎滚动弧长（L₁ 范数）。",
      },
    },
    {
      title: "换挡代价与邻车碰撞死穴：迈向 Hybrid A*",
      short: "计入换挡顿挫会让谁逆袭？车位中间停着邻车时纯解析曲线撞向何方？",
      question:
        "纯弧长冠军要来回换 2 次挡；如果实车惩罚频繁停车挂挡会怎样？更关键的是：如果 1 号位和 2 号位中间停着一辆邻车，纯解析 Reeds-Shepp 能躲开吗？",
      hint: "回想 reeds_shepp_path_planning(sx, sy, syaw, gx, gy, gyaw, maxc) 的 7 个输入参数里，有没有传入障碍物坐标 ox, oy？",
      check: {
        prompt:
          "在下一课仓库源码 PathPlanning/HybridAStar/hybrid_a_star.py 中，程序专门导入了 reeds_shepp_path_planning as rs。Reeds-Shepp 在 Hybrid A* 自动泊车系统中承担什么核心职责？",
        options: [
          "Hybrid A* 完全不用网格搜索，只调一次 Reeds-Shepp 就结束",
          "承担“非完整启发式下界”与“末端解析冲刺（Analytic Expansion）”：前端靠三维车姿搜索绕开邻车障碍，一旦某节点调 rs.calc_paths 经碰撞检测无遮挡，立即精准一击丝滑入库！",
          "只用来画车辆轮胎图标",
        ],
        answer: 1,
        explanation:
          "前端离散搜索负责全局绕障，末端 Reeds-Shepp 解析曲线负责消除离散网格误差精准贴入车位——双剑合璧成就现代量产自动泊车王牌算法 Hybrid A*！",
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
            "<strong>再想一想：</strong>结合左侧正倒分段与尖点几何提示重试一次，也可直接查看解析。"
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

    const sc = DATA.chapter1_cusps.scenes[state.sceneIdx] || DATA.chapter1_cusps.scenes[0];

    setScene({
      kicker: "解锁倒车挡 · 有符号段长 ±d、换向尖点 ◆ 与 mod2pi ∈ [-π, π]",
      title: `${sc.title.split(" (")[0]}：RS ${f2(sc.rs.total_len)}m vs Dubins ${f2(sc.dubins.total_len)}m`,
      caption: "实线代表前进挡 D (+)，紫色虚线代表倒车挡 R (-)，橙色菱形 ◆ 为换向尖点。",
      legend: [
        { swatch: "swatch-fwd", label: "前进段 D (+)" },
        { swatch: "swatch-rev", label: "倒车段 R (-)" },
        { swatch: "swatch-cusp", label: "换向尖点 ◆ (v=0)" },
        { swatch: "swatch-dubins", label: "纯前向 Dubins" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock(
      "切换仓库基准考题与上节课“退后 1 米”悬念，理解换向尖点处航向连续的物理可行性。"
    );

    html += `
      <div class="preset-tabs">
        ${DATA.chapter1_cusps.scenes
          .map(
            (s, i) => `
          <button class="preset-tab ${state.sceneIdx === i ? "is-active" : ""}" type="button" data-action="ch1-scene" data-idx="${i}">
            <span class="preset-tab-title">${i === 0 ? "① 仓库默认基准 (R=10m)" : "② 正后方退 1 米 (R=1m)"}</span>
            <span class="preset-tab-sub">${s.badge}</span>
          </button>`
          )
          .join("")}
      </div>`;

    if (state.sceneIdx === 0) {
      html += `
        <div class="toggle-row">
          <button class="toggle-pill ${state.zoomMode === "full" ? "is-active" : ""}" type="button" data-action="ch1-zoom" data-zoom="full">全局视野 (含 71.5m Dubins 巨环)</button>
          <button class="toggle-pill ${state.zoomMode === "cusp_zoom" ? "is-active" : ""}" type="button" data-action="ch1-zoom" data-zoom="cusp_zoom">放大观察换向尖点 ◆</button>
        </div>`;
    }

    html += `
      <section class="panel-block">
        <p class="panel-label">物理可行性判断</p>
        <p class="prompt">上一课我们刚讲过阿克曼汽车开不上折线拐角（因为车头不能瞬时硬拧 90°）；为什么本课轨迹里的橙色<strong>换向尖点 <code>|</code></strong> 同样呈锐角折返，实车却能丝滑跟踪？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.answer === "cusp_smooth" ? "is-correct" : ""}" type="button" data-action="ch1-answer" data-value="cusp_smooth">因为尖点处车辆先减速停稳 (v = 0)，且前后两段圆弧在尖点共享完全一致的车头切线朝向 (+10.0°)！只需原地把挡位从 R 切到 D、方向盘反打即可平顺起步（正如第 17 课 MPC 第 4 章！）</button>
          <button class="choice ${state.answer === "instant_turn" ? "is-wrong" : ""}" type="button" data-action="ch1-answer" data-value="instant_turn">因为 Reeds-Shepp 假设汽车在尖点处可以原地零半径自转 180°</button>
        </div>
      </section>`;

    if (state.answer === null) {
      html += `
        <div class="hint-row">
          <button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button>
        </div>`;
    } else {
      const msg =
        "切到“放大观察换向尖点 ◆”看得更清楚：<code>R⁻</code> 倒退抵达尖点 <code>(-6.15, -3.55)</code> 时车头朝向 <code>+10.0°</code>，紧接着 <code>L⁺</code> 前进出发时车头<strong>依然精确朝向 <code>+10.0°</code></strong>——地面轨迹之所以有尖角，仅仅是因为速度 <code>v</code> 从负过零变正，车身姿态全程光滑连续！";
      if (state.answer === "cusp_smooth") {
        html += state.helpUsed
          ? callout("neutral", `<strong>换向尖点处车速归零、车头切线角完全连续。</strong>${msg}`)
          : callout("correct", `<strong>透彻无比！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>阿克曼汽车绝不能原地自转！尖点处车头朝向一分一度都没突变，只是停车从倒挡换成了前进挡！</strong>${msg}`);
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

    const ch2 = DATA.chapter2_symmetries;
    const curVar = ch2.variants[state.symIdx] || ch2.variants[0];

    setScene({
      kicker: "克莱因四元群对称展开 · 12 个基础函数 × 4 重变换 = 48 个对称槽位",
      title: `${curVar.title} → 输出 ${curVar.word} (精准命中同一终点!)`,
      caption: "单函数 left_x_right_x_left 经四次对称调用生成 4 条同起止点曲线。",
      legend: [
        { swatch: "swatch-fwd", label: "前进圆弧 (+)" },
        { swatch: "swatch-rev", label: "倒车圆弧 (-)" },
        { swatch: "swatch-cusp", label: "换向尖点 ◆" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock(
      "点按四组对称变换按钮，见证同一个基础公式如何自动衍生出正倒相反、左右镜像的 4 条路径。"
    );

    html += `
      <div class="preset-tabs">
        ${ch2.variants
          .map(
            (v, i) => `
          <button class="preset-tab ${state.symIdx === i ? "is-active" : ""}" type="button" data-action="ch2-sym" data-idx="${i}">
            <span class="preset-tab-title">${v.title}</span>
            <span class="preset-tab-sub">${v.word} · 总长 ${f2(v.total_len)}m</span>
          </button>`
          )
          .join("")}
      </div>

      <section class="panel-block">
        <p class="panel-label">群对称机制判断</p>
        <p class="prompt">看源码第 309 行：<code>timeflip</code> 分支为什么先查询<strong>镜像目标 <code>path_func(-x, y, -dth)</code></strong>，再把算出来的全部段长加上负号 <code>[-d for d in lengths]</code>，就能精准开到原目标 <code>(+x, y, +dth)</code>？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.answer === "time_rev" ? "is-correct" : ""}" type="button" data-action="ch2-answer" data-value="time_rev">因为把方向盘动作原封不动改为“倒放录像”（正变退、退变正），车辆在 X 方向位移和偏航角变化恰好双双反号！所以先对 (-x, y, -φ) 求正放解，再把段长取负倒放，就严丝合缝落在 (+x, y, +φ)！</button>
          <button class="choice ${state.answer === "coincidence" ? "is-wrong" : ""}" type="button" data-action="ch2-answer" data-value="coincidence">只是在 (0.6, 0.35) 这个特殊点碰巧成立，换个坐标就会偏离终点</button>
        </div>
      </section>`;

    if (state.answer === null) {
      html += `
        <div class="hint-row">
          <button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button>
        </div>`;
    } else {
      const msg =
        "这就是微分运动学李群对称性的威力：<code>timeflip</code> 管前后时间反演，<code>reflect</code> 管左右空间镜像，二者正交组合让开发者少写 36 个易错的反三角几何函数！";
      if (state.answer === "time_rev") {
        html += state.helpUsed
          ? callout("neutral", `<strong>时间反演对称性将 (-x, y, -φ) 的前向解映射为 (+x, y, +φ) 的反向解。</strong>${msg}`)
          : callout("correct", `<strong>拍案叫绝！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>这是全平面严格成立的几何恒等式！对任意 (x, y, φ) 都分毫不差！</strong>${msg}`);
      }

      html += deepDiveHtml(
        "再深入一点：为什么论文常说“48 种词”与“9 大家族”？",
        "Reeds &amp; Shepp 1990 原始论文证明完备集可归纳为 48 个三至五字母带符号词（归属 <code>CSC, CCC, CCCC, CCSC, CSCC, CCSCC</code> 等拓扑类，合并首尾互逆对称后常称 9 大类）；仓库代码用 <code>12 个基础函数 × 4 重对称 = 48 次调用</code> 完整覆盖了所有最优拓扑！"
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

    const cur = DATA.chapter3_maneuvers.cases[state.caseIdx] || DATA.chapter3_maneuvers.cases[0];

    setScene({
      kicker: "窄空间泊车双绝技 · CCC 三点掉头 (L|R|L) 与 CCCC 侧方横移 (LR|LR)",
      title: `${cur.title} → 总长 ${f2(cur.rs.total_len)}m (Dubins 需 ${f2(cur.dubins.total_len)}m!)`,
      caption: "右侧逐把列出挡位 D/R、方向盘 L/R 与车头偏航角累加过程。",
      legend: [
        { swatch: "swatch-fwd", label: "前进圆弧 (+)" },
        { swatch: "swatch-rev", label: "倒车圆弧 (-)" },
        { swatch: "swatch-cusp", label: "换挡尖点 ◆" },
        { swatch: "swatch-dubins", label: "纯前向 Dubins 对比" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock(
      "切换原地 180° 三点掉头与侧方 1.5m 平行泊车，看懂正倒交替如何突破车轮侧向非完整锁死。"
    );

    html += `
      <div class="preset-tabs">
        ${DATA.chapter3_maneuvers.cases
          .map(
            (c, i) => `
          <button class="preset-tab ${state.caseIdx === i ? "is-active" : ""}" type="button" data-action="ch3-case" data-idx="${i}">
            <span class="preset-tab-title">${i === 0 ? "① 原地 180° 三点掉头" : "② 侧方横移 1.5m 揉库"}</span>
            <span class="preset-tab-sub">${c.rs.word} = ${f2(c.rs.total_len)}m</span>
          </button>`
          )
          .join("")}
      </div>

      <div class="toggle-row">
        <button class="toggle-pill ${state.showDubins ? "is-active" : ""}" type="button" data-action="ch3-dubins">叠加显示纯前向 Dubins 大绕圈 (${f2(cur.dubins.total_len)}m)</button>
      </div>

      <section class="panel-block">
        <p class="panel-label">核对右侧三把方向账单并判断</p>
        <p class="prompt">在 <code>① 原地 180° 三点掉头 L⁺(+60°) | R⁻(-60°) | L⁺(+60°)</code> 中，第二把明明是<strong>向右打死方向盘（<code>R</code>）</strong>，为什么退完这一把后，车头朝向角反而从 <code>+60°</code> 继续逆时针增加到了 <code>+120°</code>？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.answer === "rev_right_ccw" ? "is-correct" : ""}" type="button" data-action="ch3-answer" data-value="rev_right_ccw">因为第二把挂的是倒车挡 (dist = -60° < 0)！向右打死往后退时，车屁股往右下摆，车头自然继续往左上（逆时针）翘起：yaw = 60° - (-60°) = +120°，与前后两把左前进完美同向接力！</button>
          <button class="choice ${state.answer === "wrong_sign" ? "is-wrong" : ""}" type="button" data-action="ch3-answer" data-value="wrong_sign">源码算错了正负号，右转倒车应该把车头转回 0° 才对</button>
        </div>
      </section>`;

    if (state.answer === null) {
      html += `
        <div class="hint-row">
          <button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button>
        </div>`;
    } else {
      const msg =
        "老司机肌肉记忆的数学真相大白：<strong>“左打死前进 → 右打死倒退 → 左打死前进”</strong>三把方向之所以能原地掉头，正是因为纵向速度变号 + 横向转角变号 = <strong>负负得正</strong>，三段偏航角变化 <code>+60° + 60° + 60° = +180°</code> 全程同向累加，而纵向位移前后抵消归零！";
      if (state.answer === "rev_right_ccw") {
        html += state.helpUsed
          ? callout("neutral", `<strong>倒车右满舵与前进左满舵产生相同极性的逆时针车头偏航变化。</strong>${msg}`)
          : callout("correct", `<strong>豁然开朗！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>如果挂倒挡还左打死 (L⁻) 才会原路退回 0°！反打成右满舵倒车 (R⁻) 才能让车头继续逆时针转到 +120°！</strong>${msg}`);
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
    dom.sceneCanvas.style.cursor = "default";
    const { ctx, width, height } = DRAW.prepareCanvas(dom.sceneCanvas);
    DRAW.drawChapter4(ctx, { x: 0, y: 0, w: width, h: height }, state);

    const ch4 = DATA.chapter4_ninety_deg;
    const curItem =
      ch4.candidates.find((c) => c.key === state.candKey) || ch4.candidates[0];

    setScene({
      kicker: "直角过渡家族 CCSC / CSCC / CCSCC · 固定 ±π/2 (90°) 圆弧与五段封顶",
      title: `${curItem.label}：${curItem.data.word} = ${f2(curItem.data.total_len)}m`,
      caption: "紫色阴影扇形标出源码硬编码的 -π/2 (-90.0°) 四分之一圆弧段。",
      legend: [
        { swatch: "swatch-fwd", label: "前进微调弧 (+)" },
        { swatch: "swatch-rev", label: "倒车直角弧与直道 (-)" },
        { swatch: "swatch-cusp", label: "换向尖点 ◆" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock(
      "在平行车位换库场景切换对比五段 CCSCC、四段 CCSC 与三段 CSC，揭示 90° 直角圆弧的极值成因。"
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
        <p class="panel-label">极值几何判断</p>
        <p class="prompt">看左图冠军 <code>L⁺ | R⁻₉₀ S⁻ L⁻₉₀ | R⁺</code> 的两块紫色直角扇形：为什么夹在<strong>换向尖点 ◆</strong> 与<strong>直线段 <code>S⁻</code></strong> 之间的圆弧，最优转角必然精确锁死在 <strong><code>90° (π/2 = 1.571m)</code></strong>？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.answer === "rect_tangent" ? "is-correct" : ""}" type="button" data-action="ch4-answer" data-value="rect_tangent">由变分极值条件决定：若尖点后转角不足 90° 或超过 90° 才接直线 S，总能微调尖点位置拉出一条斜切直线抄近道缩短总弧长；唯独转满整整 90°（公切线与两相切圆连心线垂直）时斜切余量为零，达到严格局部最短！</button>
          <button class="choice ${state.answer === "easy_code" ? "is-wrong" : ""}" type="button" data-action="ch4-answer" data-value="easy_code">只是为了省事近似取了个整数 90°，真实理论最优角其实是 73.5°</button>
        </div>
      </section>`;

    if (state.answer === null) {
      html += `
        <div class="hint-row">
          <button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button>
        </div>`;
    } else {
      const msg =
        "丝毫不差！<code>±π/2</code> 绝不是工程近似，而是 Reeds &amp; Shepp 严格证明的<strong>解析精确极值角</strong>——正因这个角被锁死为常数 <code>π/2</code>，原本含 4~5 个未知数的超越方程组瞬间降维成初中勾股定理 <code>sqrt(u₁² - 4)</code> 就能一步解出！";
      if (state.answer === "rect_tangent") {
        html += state.helpUsed
          ? callout("neutral", `<strong>尖点圆向公切直线过渡的一阶极值条件严格锁定过渡弧角为 π/2 (90°)。</strong>${msg}`)
          : callout("correct", `<strong>一击必中！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>π/2 是百分之百精确的数学定理结论，可不是偷懒近似！正因锁死 90° 才能写出闭合根式解！</strong>${msg}`);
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
      kicker: "五雄逐鹿 · reeds_shepp_path_planning 候选集枚举择优 (仓库默认考题)",
      title: picked
        ? `已选 ${picked.word}：总轮距 ${f2(picked.total_len)}m ${picked.id === ch5.best_id ? "★ 全场最短胜出!" : `(比冠军多走 ${f2(picked.total_len - best.total_len)}m)`}`
        : "直接点击画布上的 5 条候选曲线，预测哪一条夺得全局最短冠军！",
      caption: "右侧同步展示各候选前进/倒车里程构成与尖点次数。",
      legend: [
        { swatch: "swatch-fwd", label: "前进段 D (+)" },
        { swatch: "swatch-rev", label: "倒车段 R (-)" },
        { swatch: "swatch-cusp", label: "换向尖点 ◆" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock(
      "直接在画布上点选候选轨迹，核对 5 条可行正倒曲线的分段里程账单。"
    );

    html += `
      <section class="panel-block">
        <p class="panel-label">直接点击画布曲线或下方按钮选择</p>
        <div class="choice-row">
          ${ch5.candidates
            .map((c) => {
              let cls = "";
              if (picked && c.id === state.pickedId) {
                cls = c.id === ch5.best_id ? "is-correct" : "is-wrong";
              }
              return `<button class="choice ${cls}" type="button" data-action="ch5-pick" data-id="${c.id}"><strong>${c.word}</strong> · ${picked ? `${f2(c.total_len)}m` : `${c.cusp_count}次尖点`}</button>`;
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
      const detail = `看右侧揭晓的五强成绩单：<strong>冠军 <code>R⁻|L⁺R⁺</code> 仅用 <code>5.23m</code> 倒车 + <code>14.42m</code> 前进 = <code>19.65 m</code> 一举夺魁</strong>（比纯前向 Dubins <code>71.51 m</code> 省下 <code>51.86 m</code>）！亚军四段式 <code>R⁺|L⁻R⁻|L⁺ (28.34 m)</code> 来回换了 2 次挡；而 <code>L⁻R⁻|L⁺ (32.98 m)</code>、<code>L⁺R⁺|L⁻R⁻ (34.17 m)</code> 与 <code>R⁺|L⁻|R⁺ (54.98 m)</code> 都在大半径伴生圆（<code>R=10m</code>）上绕了远弧！`;

      if (picked.id === ch5.best_id) {
        html += state.helpUsed
          ? callout("neutral", `<strong>揭晓全局最短冠军：R⁻|L⁺R⁺（总轮距 19.65 m）。</strong>${detail}`)
          : callout("correct", `<strong>一锤定音！</strong>${detail}`);
      } else {
        html += callout(
          "wrong",
          `<strong>你选的 ${picked.word} 总轮距为 ${f2(picked.total_len)} m，比冠军 R⁻|L⁺R⁺（${f2(best.total_len)} m）多滚了 ${f2(picked.total_len - best.total_len)} m！</strong>${detail}`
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
        <p class="eyebrow">非完整曲线三部曲中篇收官 · Reeds-Shepp 规则卡</p>
        <h2 id="summary-title">Reeds-Shepp 正倒挡曲线的四句话</h2>
        <ol class="summary-list">
          <li><strong>有向尖点破绕圈：</strong>负弧长解锁倒车挡，尖点处 <code>v=0</code> 刹停换挡、车头朝向连续，<code>mod2pi ∈ [-π, π]</code> 彻底终结 <code>&gt;180°</code> 傻绕圈。</li>
          <li><strong>四元对称省四分之三：</strong>仅靠 12 个基础闭合式乘以 <code>timeflip</code>（正倒互换）与 <code>reflect</code>（左右镜像），<code>O(1)</code> 扫遍全部 48 个候选槽位。</li>
          <li><strong>揉库掉头皆成式：</strong>原地 <code>180°</code> 三点掉头靠 <code>L|R|L</code> 同向叠角，侧移靠 <code>CCCC</code> 等弧 S 弯，平行换库靠 <code>90°</code> 直角过渡弧（至多 5 段封顶）。</li>
          <li><strong>换挡加权迎终章：</strong>工程上引入倒车与换挡惩罚（<code>BACK_COST / SB_COST</code>）抑制频繁顿挫，并嵌入三维避障搜索成就终章 <strong>Hybrid A*</strong>！</li>
        </ol>

        <table class="compare-table" aria-label="非完整运动学与自动泊车三部曲演进">
          <thead>
            <tr><th>三部曲</th><th>运动学与环境</th><th>核心机制</th><th>仓库模块</th></tr>
          </thead>
          <tbody>
            <tr><td><a class="inline-link" href="../dubins-path/index.html" data-external="true">18. Dubins</a></td><td>纯前进 · 无障碍</td><td>6 词公切/相吻闭合式</td><td><code>DubinsPath</code></td></tr>
            <tr><td><strong>19. Reeds-Shepp</strong></td><td><strong>前进+倒车 · 无障碍</strong></td><td><strong>12×4=48 带尖点闭合式</strong></td><td><code>ReedsSheppPath</code></td></tr>
            <tr><td><a class="inline-link" href="../hybrid-a-star/index.html" data-external="true">20. Hybrid A*</a></td><td>前进+倒车 · <strong>有障碍车位</strong></td><td>3D 车姿避障搜索 + RS 冲刺</td><td><code>HybridAStar</code></td></tr>
          </tbody>
        </table>

        <p class="next-lesson">
          <strong>下一课直达：</strong>非完整曲线与自动泊车三部曲终章——<a class="inline-link" href="../hybrid-a-star/index.html" data-external="true"><strong>第 20 课 Hybrid A* 有障碍自动泊车路径规划</strong></a>（融合三维连续车姿网格避障、二维 DP 栅格启发式与 Reeds-Shepp 解析一击入库！）。<br>
          <strong>平台已上线 20 门课程总览：</strong><br>
          • 路径与运动学曲线规划：<a class="inline-link" href="../dijkstra/index.html" data-external="true">1. Dijkstra</a> → <a class="inline-link" href="../a-star/index.html" data-external="true">2. A*</a> · <a class="inline-link" href="../rrt/index.html" data-external="true">5. RRT</a> → <a class="inline-link" href="../rrt-star/index.html" data-external="true">6. RRT*</a> · <a class="inline-link" href="../dwa/index.html" data-external="true">15. DWA</a> · <a class="inline-link" href="../dubins-path/index.html" data-external="true">18. Dubins</a> → <strong>19. Reeds-Shepp（本课）</strong> → <a class="inline-link" href="../hybrid-a-star/index.html" data-external="true">20. Hybrid A*</a><br>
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
    const curCase =
      ch6.cases.find((c) => c.key === state.caseKey) || ch6.cases[3];

    setScene({
      kicker: "换挡代价权衡与环境避障死穴 · BACK_COST / SB_COST 与邻车碰撞实验",
      title: revealed
        ? curCase.title
        : "1号位与2号位中间停放着一辆邻车：纯解析 Reeds-Shepp 还能安全移库吗？",
      caption: "切换 ①~③ 观察换挡惩罚引发的冠军更替，切到 ④ 见证迈向 Hybrid A* 的必由之路。",
      legend: [
        { swatch: "swatch-fwd", label: "前进轨迹 / 过道绕障示意" },
        { swatch: "swatch-rev", label: "倒车轨迹 (-)" },
        { swatch: "swatch-warn", label: "邻车障碍与碰撞曲线" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock(
      "先预测中间停有邻车时纯解析 Reeds-Shepp 的表现，再切换四组代价权重与碰撞对照实验。"
    );

    html += `
      <section class="panel-block">
        <p class="panel-label">先预测再验证</p>
        <p class="prompt">在 1 号车位 <code>(0,0,+90°)</code> 换到 2 号车位 <code>(4.5,0,+90°)</code> 时，如果两车位中间停有一辆邻车，直接调用 <code>reeds_shepp_path_planning</code> 会发生什么？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.prediction === "auto_avoid" ? "is-wrong" : ""}" type="button" data-action="ch6-predict" data-value="auto_avoid">会自动向上开进过道绕开邻车再倒车入库</button>
          <button class="choice ${state.prediction === "all_crash" ? "is-correct" : ""}" type="button" data-action="ch6-predict" data-value="all_crash">全部撞穿邻车！因为 Reeds-Shepp 只是空旷平面的纯解析两点连边器，根本不接收障碍物输入；必须由下一课 Hybrid A* 先在过道搜索避障车姿，再调用 RS 解析入库！</button>
        </div>
      </section>`;

    if (!revealed) {
      html += `
        <div class="hint-row">
          <button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button>
        </div>`;
    } else {
      const msg =
        "看左图第 ④ 组一目了然：5 条无障碍解析捷径全部横穿中间红色邻车！只有像绿色虚线那样先向北驶出车位进入宽敞过道（靠<strong>三维避障搜索</strong>），对准角度后再调 Reeds-Shepp 倒车入库才能安全泊入！再切换 ① → ② → ③ 还能看到：随着换挡顿挫惩罚 <code>w_cusp</code> 与倒车权重 <code>w_back</code> 增大，最优解依次从 <strong>2 次换挡（<code>L⁺|R⁻S⁻L⁻|R⁺</code>）→ 1 次换挡（<code>R⁺S⁺L⁺|R⁻</code>）→ 0 次换挡（<code>R⁺S⁺L⁺</code>）</strong>平滑演进！";
      if (state.prediction === "all_crash") {
        html += state.helpUsed
          ? callout("neutral", `<strong>Reeds-Shepp 不含障碍物检测，需嵌入 Hybrid A* 搜索框架实现有障碍自动泊车。</strong>${msg}`)
          : callout("correct", `<strong>人间清醒！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>函数签名里连障碍物参数都没有，它怎么可能知道中间停了车？看左图红线全员穿墙撞车！</strong>${msg}`);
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
                  ? `冠军: ${c.scores.find((s) => s.id === c.winner_id).word}`
                  : "5 条解析曲线全员碰撞!"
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
