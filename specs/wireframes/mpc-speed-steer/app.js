/* Interactive 6-chapter guided lesson state machine for MPC Speed & Steering Control.
 * Strictly stateless across reloads (no browser storage writes; reload returns to Overview).
 */
(() => {
  "use strict";

  const DATA = window.MPC_SPEED_STEER_WIREFRAME;
  const DRAW = window.MPC_DRAW;

  const RULE_STEPS = [
    "取出 5 步前瞻珠串（先熨平角度接缝）",
    "沿预测轨画带截距切线（保留常数截距）",
    "硬围栏内解油门+转向（单拍叠修 3 轮）",
    "只走首拍并留剩余序列给下拍热启动",
  ];

  const CH3_NEUTRAL_META = {
    Cand_A: { name: "方案 A", style: "急刹急转" },
    Cand_B: { name: "方案 B", style: "渐刹顺转" },
    Cand_C: { name: "方案 C", style: "轻转快冲" },
    Cand_D: { name: "方案 D", style: "交替摆舵" },
  };

  const CHAPTERS = [
    {
      title: "五步前瞻珠串与角度接缝熨平",
      short: "怎样补上上一课“只看脚下一点”的短板？为什么要先熨平 360° 假跳变？",
      question:
        "上一课 LQR 只看车轮正下方那一点，进急弯前没有提前减速或转向的准备；MPC 是怎样沿赛道向前取出未来 5 颗参考珠子的？为什么进平方账单前必须先把角度跳变熨平？",
      hint: "切到“③ 航向接缝熨平”观察右下角红虚线：当角度从 -1.1° 跨过周期分界跳成 -356.4° 时，只会做减法平方的账本会算出多大的假误差？",
      check: {
        prompt:
          "向前取出未来第 1 ~ 5 颗参考珠子时，程序按什么步幅在参考赛道点列上向后取点？",
        options: [
          "不管车速多快，固定每隔 10 个点取一个参考点",
          "按当前车速绝对值累加每拍预计走过的路程 |车速| × 0.2s，再换算成路点步数（车开得越快看得越远，适用于前进和倒车）",
          "随机抽取 5 个路点",
        ],
        answer: 1,
        explanation:
          "用 |车速| × 单拍时间估算每拍走多远，同时适用于正车速前进和负车速倒车，并让 5 颗参考珠子对应未来 0.2s ~ 1.0s 每一拍该到的位置。",
      },
    },
    {
      title: "非零姿态画切线：过切点截距与三轮精化",
      short: "上一课没有常数项，为什么这一课漏掉“过切点截距”1 秒就偏差 7.86 米？",
      question:
        "带硬围栏的求解器要求等式为线性形式，不能直接包含正弦、余弦项。当车正斜着朝 132° 开、前轮打着 28.6° 大角时，怎样画切线近似弯道运动？等式中的常数截距能省掉吗？",
      hint: "在原点 (0,0) 画切线 y = k·x 过原点；但在非零点 x₀ 画切线 y = f(x₀) + k·(x - x₀) = k·x + [f(x₀) - k·x₀]，方括号里的截距是 0 吗？",
      check: {
        prompt:
          "为什么在 0.2 秒的一拍之内，控制器还要最多循环 3 轮“用刚算出的动作推演真实运动 → 换新切点重画切线再算一次”？",
        options: [
          "只是为了增加计算量",
          "因为第 1 轮切线只是粗略近似，用新算出的动作更新预测轨再重描切线，能减小大转弯的直线近似误差（动作改变量从 4.31 降到 0.046 ≤ 0.10 后停止迭代）",
          "因为每次求解的结果都不稳定",
        ],
        answer: 1,
        explanation:
          "这就是“迭代线性预测”的做法：不直接求解非线性问题，而是连解 2~3 次线性切线问题，在毫秒内得到接近真实弯道运动的预测。",
      },
    },
    {
      title: "画布点选：硬围栏排除 + 柔顺账单",
      short: "面对急弯、±45° 转角上限与 ±6°/拍 拧舵限速，哪套 5 步方案总扣分最低？",
      question:
        "急左弯就在眼前。控制器同时掌握“油门刹车 + 方向盘”，并受 |转角| ≤ 45° 与“相邻两拍最多拧 6.0°”等 38 条硬围栏约束——对照下方线索卡点击画布方案 A ~ D，预测哪套是合法且最低分的方案。",
      hint: "先用“转角不超 45°、单拍拧舵不超 6.0°”排除越界方案；再在合法方案里对比哪套既跟住绿珠串，又没有来回急打方向盘。",
      check: {
        prompt:
          "已知方向盘最大转角为 45°、转向电机最快转速为 30°/s，单拍步长为 0.2 s：如果第 0 拍转角打在 +10.0°，那么第 1 拍转角最多允许拧到多少度？",
        options: [
          "+45.0°（只要不超过方向盘最大转角即可）",
          "+16.0°（受单拍拧舵限速 30°/s × 0.2s = 6.0° 约束，0.2 秒内最多只能多拧 6.0°）",
          "+40.0°",
        ],
        answer: 1,
        explanation:
          "方向盘电机有转速极限，转角不能瞬时改变。把“单拍最多拧 6.0°”写进硬围栏，正是上一课 LQR 没有而本课 MPC 具备的约束。",
      },
    },
    {
      title: "油门与转向联合优化：(35,20) 尖点刹停挂倒挡",
      short: "一行正倒挡判断都没写，MPC 怎样在折返尖点自动刹停并反打方向盘倒车？",
      question:
        "前几课（Pure Pursuit、Stanley、LQR）都只能沿一条路向前开；为什么本课同一套代码在 (35, 20) 尖点处能提前刹车、在车速过零后挂入倒挡，并反打方向盘倒车巡航？",
      hint: "看画布右下角的转向传递项：转角对车头朝向的变化率乘着“当前车速”。当车速从正数变成负数时，这个乘积的正负号发生了什么变化？",
      check: {
        prompt:
          "在出发前生成赛道期望速度表时，程序根据什么几何线索自动判断“后半程该挂倒车挡（负车速）”？",
        options: [
          "比较相邻路点前进方向与设定车头朝向的夹角：当夹角超过 45°（路线指向车尾方向）时自动标为负车速倒车段，并把终点车速设为 0 停车",
          "固定从第 50 个路点开始强制倒车",
          "需要人工在半路按空格键切倒挡",
        ],
        answer: 0,
        explanation:
          "路线向西而设定车头朝东（夹角 180°），对应车尾领航的倒车段；预测表里“车速 × 转角”的正负号会自动变化，同一套方程即可处理前进、换挡与倒车驻车。",
      },
    },
    {
      title: "69.2s 前进+倒车闭环与留草稿热启动",
      short: "每拍远算 5 步只迈第 1 步，剩余 4 步留给下一拍作为初值有什么作用？",
      question:
        "在全长约 149 米的前进 + 倒车折返赛道上，每 0.2 秒解一次带硬围栏的优化问题、只执行开头第 1 拍，并把刚算出的 5 步答案传给下一拍作为初值——全程是怎样完成 69.2 秒并停稳的？",
      hint: "想一想第 15 课的“看远走近”加第 2 章的“画切线”：相邻 0.2 秒的路况几乎一样，拿上一拍算好的序列作为初值，与从全零初值开始相比快多少？",
      check: {
        prompt:
          "程序在判定“抵达原点 (0, 0) 并停止”时，除了要求车身进入终点 1.5 米圈内且走完倒车路点外，还必须同时满足什么条件？",
        options: [
          "车速必须保持在 10 km/h 以上冲线",
          "车速绝对值必须降到接近静止（≤ 0.5 km/h ≈ 0.14 m/s）——末端目标车速设为 0，纵向油门刹车通道会自动完成刹停驻车。",
          "前轮必须拧死在 +45°",
        ],
        answer: 1,
        explanation:
          "既到位又停稳（到点 + 停稳），才是完整的自动泊车闭环——这是把油门刹车纳入统一预测控制带来的变化。",
      },
    },
    {
      title: "视野松紧与 25km/h 急弯 LQR 对照",
      short: "回到上一课 LQR 冲出赛道 6.76m 的同一道发卡急弯，MPC 能通过吗？",
      question:
        "把前瞻视野缩成 2 步或减小防抖柔顺费会怎样？如果回到第 16 课末尾那条让 25 km/h 单点 LQR 达到限幅、冲出赛道 6.76 米的发卡急弯，MPC 能通过吗？",
      hint: "上一课 LQR 的问题在于入弯前没有急弯预瞄，并且恒速行驶直到达到 ±45° 限幅；现在 MPC 提前看到急弯，同时联合使用刹车与转向，并受硬围栏约束。",
      check: {
        prompt:
          "串联第 3、4、16、17 四门路径跟踪课：为什么现代量产自动驾驶在城区加减速、急弯和自动泊车场景中普遍把 MPC 作为核心控制器？",
        options: [
          "因为 MPC 完全不需要知道汽车怎么运动",
          "因为 MPC 把“多步前瞻视野（提前预判弯道与换挡）”、“油门与转向联合（弯前自动降速与倒车）”与“物理硬围栏（转角、拧舵转速与加减速限制）”统一进了滚动优化框架",
          "因为 MPC 比第 3 课 Pure Pursuit 计算量还小",
        ],
        answer: 1,
        explanation:
          "四代演进：Pure Pursuit 瞄准前方点走圆弧 → Stanley 用前轴误差避免切弯 → LQR 加入变化率阻尼和平方总账 → MPC 加入多步视野、联合刹车与转向，并显式处理物理硬围栏。",
      },
    },
  ];

  function createInitialChapterStates() {
    return [
      { presetIdx: 2, answer: null, helpUsed: false, hintOpen: false, checkChoice: null, checkRevealed: false },
      { subMode: "affine", iterIdx: 2, answer: null, helpUsed: false, hintOpen: false, checkChoice: null, checkRevealed: false },
      { pickedId: null, helpUsed: false, hintOpen: false, checkChoice: null, checkRevealed: false },
      { stageKey: "pre", answer: null, helpUsed: false, hintOpen: false, checkChoice: null, checkRevealed: false },
      { snapIdx: 2, answer: null, helpUsed: false, hintOpen: false, checkChoice: null, checkRevealed: false },
      { prediction: null, caseKey: "duel_25kmh", helpUsed: false, hintOpen: false, checkChoice: null, checkRevealed: false },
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
          <span class="roadmap-number">0${idx + 1}</span>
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
          <span class="chapter-index">0${idx + 1}</span>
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
    return [0, 1, 2, 2, 3, 3][chapterIdx] ?? 0;
  }

  function renderRuleRail(activeIdx) {
    dom.ruleRail.innerHTML =
      `<span class="rule-rail-title">MPC 四步节拍</span>` +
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
        <p class="panel-kicker">本章问题</p>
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
      feedback = callout("neutral", `<strong>核心解释：</strong>${check.explanation}`);
    } else if (answered) {
      feedback = isCorrect
        ? callout("correct", `<strong>回答正确。</strong>${check.explanation}`)
        : callout(
            "wrong",
            "<strong>再想一想：</strong>结合左侧画布数值与轨迹线索重试一次，也可点“先看解释”。"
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
          <button class="text-button" type="button" data-action="reveal-check">先看解释</button>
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
        <button class="text-button" type="button" data-action="toggle-hint">${state.hintOpen ? "收起提示" : "给一点提示"}</button>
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

    const ch1 = DATA.chapter1_horizon;
    const cur = ch1.presets[state.presetIdx] || ch1.presets[2];
    const presetLabels = ["① 入急弯前预瞄", "② 折返尖点预瞄", "③ 航向接缝熨平"];

    setScene({
      kicker: "五步前瞻 · 参考珠串 (4×6 表格) 与 360° 角度接缝处理",
      title: `${presetLabels[state.presetIdx] || cur.title.split(" (")[0]} → ${cur.badge}`,
      caption: "绿珠代表前进期望点 (+2.8m/s)，紫珠代表倒车期望点 (-2.8m/s)。",
      legend: [
        { swatch: "swatch-xref", label: "前进参考珠 (+2.8m/s)" },
        { swatch: "swatch-rev", label: "倒车参考珠 (-2.8m/s)" },
        { swatch: "swatch-fwd", label: "未熨平原始角度" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock(
      "切换赛道上的三处位置查看 4×6 前瞻参考表，理解为什么提前看到弯道和换挡点，以及进平方账本前处理 ±180° 跳变的必要性。"
    );

    html += `
      <div class="preset-tabs">
        ${ch1.presets
          .map(
            (p, i) => `
          <button class="preset-tab ${p.key === "yaw_unwrap" ? "is-warn" : ""} ${state.presetIdx === i ? "is-active" : ""}" type="button" data-action="ch1-preset" data-idx="${i}">
            <span class="preset-tab-title">${presetLabels[i]}</span>
            <span class="preset-tab-sub">${p.badge}</span>
          </button>`
          )
          .join("")}
      </div>

      <section class="panel-block">
        <p class="panel-label">读右下角接缝对比图并判断</p>
        <p class="prompt">在 <code>③ 航向接缝熨平</code> 处，罗盘原始角度从 <code>-1.1°</code> 突然跳成 <strong><code>-356.4°</code></strong>（其实车头只偏了 <code>+4.7°</code>）。如果不先处理就直接放入平方账单 <code>(期望朝向 − 预测朝向)²</code>，会出现什么问题？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.answer === "spin_360" ? "is-correct" : ""}" type="button" data-action="ch1-answer" data-value="spin_360">平方账单只会做实数减法，不考虑 360° 圆周周期；它会误以为车头偏了 355.3°，让方向盘大幅转动，车辆在原地转一整圈。</button>
          <button class="choice ${state.answer === "auto_mod" ? "is-wrong" : ""}" type="button" data-action="ch1-answer" data-value="auto_mod">没有任何影响，平方运算自己知道 -356.4° 和 +3.6° 是同一个方向</button>
        </div>
      </section>`;

    if (state.answer === null) {
      html += `
        <div class="hint-row">
          <button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button>
        </div>`;
    } else {
      const msg =
        "承接上一课对比：在单步反馈（Stanley / LQR）里，每拍只需对当前那一个角度差取一次模；但在本课多步联合求解器内部，未来 5 步的车头朝向都是待求线性未知数，<strong>等式和平方项里不能直接使用分段跳变的取模函数</strong>。所以必须提前把整条赛道的参考朝向处理为连续曲线。";
      if (state.answer === "spin_360") {
        html += state.helpUsed
          ? callout("neutral", `<strong>多步平方优化要求参考朝向连续无 360° 跳变。</strong>${msg}`)
          : callout("correct", `<strong>对。</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>实数平方 (-356.4° - (-1.1°))² 会算出超过十二万平方度的错误罚分。</strong>${msg}`);
      }

      html += deepDiveHtml(
        "再深入一点：源码 calc_ref_trajectory 与 smooth_yaw 对照",
        "对应仓库第 303–337 行与第 445–457 行：<code>smooth_yaw</code> 在主循环开始前遍历 <code>cyaw</code>，一旦相邻两点角度差超过 <code>&plusmn;&pi;/2</code> 就加减 <code>2&pi;</code> 拉平；随后每拍 <code>calc_ref_trajectory</code> 按 <code>travel += abs(state.v) * DT</code> 填充 <code>4&times;6</code> 矩阵 <code>xref</code>。"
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

    const ch2 = DATA.chapter2_linearization;

    setScene({
      kicker: "非零姿态画切线 · 过切点截距 (+C) 与单拍 3 轮重描精化",
      title:
        state.subMode === "affine"
          ? `保留过切点截距 (5步仅差 1mm) vs 漏掉截距 (1秒偏差 ${ch2.no_c_end_err.toFixed(2)}m)`
          : `单拍内第 ${state.iterIdx + 1} 轮重描切线：动作微调量降至 ${ch2.iter_logs[state.iterIdx].du.toFixed(3)}`,
      caption: "右上琥珀色列为保证切平面穿过当前工作点的常数截距列。",
      legend: [
        { swatch: "swatch-best", label: "真实弯道物理运动" },
        { swatch: "swatch-pred", label: "带截距切线预测" },
        { swatch: "swatch-fwd", label: "漏掉截距错误预测" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock(
      "先对比有无“过切点截距”的 5 步预测准度，再切换查看单拍内重描 3 轮切线如何消除大转弯近似偏差。"
    );

    html += `
      <div class="toggle-row">
        <button class="toggle-pill ${state.subMode === "affine" ? "is-active" : ""}" type="button" data-action="ch2-mode" data-mode="affine">① 检验过切点截距 (+C) 的作用</button>
        <button class="toggle-pill ${state.subMode === "sqp" ? "is-active" : ""}" type="button" data-action="ch2-mode" data-mode="sqp">② 观察单拍 3 轮重描切线</button>
      </div>`;

    if (state.subMode === "sqp") {
      html += `
        <div class="toggle-row">
          ${ch2.iter_logs
            .map(
              (lg, i) => `
            <button class="toggle-pill ${state.iterIdx === i ? "is-active" : ""}" type="button" data-action="ch2-iter" data-idx="${i}">
              第 ${lg.iter} 轮 (改变量 ${lg.du.toFixed(2)})
            </button>`
            )
            .join("")}
        </div>`;
    }

    html += `
      <section class="panel-block">
        <p class="panel-label">跨课衔接直觉判断</p>
        <p class="prompt">为什么上一课 LQR 的预测等式没有常数项，而本课围绕斜走弯道（朝向 <code>132°</code>、转角 <code>28.6°</code>）画切线时，等式里必须补上非零截距列 <strong><code>[+0.91, +0.81, 0, -0.14]ᵀ</code></strong>？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.answer === "tangent_offset" ? "is-correct" : ""}" type="button" data-action="ch2-answer" data-value="tangent_offset">上一课固定在“零偏差原点 (0,0)”画切线，故截距为 0；本课围绕非零斜走预测轨画切线 y = 斜率·x + 截距，必须补上常数截距，切线才会经过当前工作点。</button>
          <button class="choice ${state.answer === "wind" ? "is-wrong" : ""}" type="button" data-action="ch2-answer" data-value="wind">这四个数只是用来模拟路面侧风的噪声</button>
        </div>
      </section>`;

    if (state.answer === null) {
      html += `
        <div class="hint-row">
          <button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button>
        </div>`;
    } else {
      const msg =
        "看左图红色虚线：一旦漏写这块过切点截距，即使代入当前相同的油门和转角，<code>1.0 秒（5 拍）</code> 后的直线预测也会偏出 <strong><code>7.86 m</code></strong>。补上截距后，5 步末端偏差为 <strong><code>0.001 m（1 毫米）</code></strong>。";
      if (state.answer === "tangent_offset") {
        html += state.helpUsed
          ? callout("neutral", `<strong>非零工作点画一阶切线必带过切点常数截距。</strong>${msg}`)
          : callout("correct", `<strong>对。</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>这四个数是切线公式中的截距，不是随机噪声。漏掉它，切线就不再经过当前工作点。</strong>${msg}`);
      }

      html += deepDiveHtml(
        "再深入一点：源码 get_linear_model_matrix (A, B, C) 公式对照",
        "对应仓库第 70–93 行：围绕工作点 <code>(v̄, &phi;̄, &delta;̄)</code> 做一阶泰勒展开得到 <code>x_{t+1} = A x_t + B u_t + C</code>，其中 <code>C = [DT·v̄·sin(&phi;̄)·&phi;̄, -DT·v̄·cos(&phi;̄)·&phi;̄, 0, -DT·v̄·&delta;̄ / (WB·cos&sup2;&delta;̄)]ᵀ</code>（注：仓库将转角展开点取在 <code>dref = 0</code> 时第 4 项简化为 0，在一般非零 <code>&delta;̄</code> 下则完整保留）。"
      );
      html += checkHtml(index, state);
    }

    html += hintHtml(index, state);
    html += footerHtml(index, state);
    dom.coachContent.innerHTML = html;
  }

  /* ---------- Chapter 3 ---------- */

  function renderChapter3(index, state) {
    dom.canvasWrap.classList.add("is-tall");
    const { ctx, width, height } = DRAW.prepareCanvas(dom.sceneCanvas);
    DRAW.drawChapter3(ctx, { x: 0, y: 0, w: width, h: height }, state);

    const ch3 = DATA.chapter3_qp_hit_test;
    const picked = ch3.candidates.find((c) => c.id === state.pickedId) || null;
    const best = ch3.candidates.find((c) => c.id === ch3.best_id);

    setScene({
      kicker: "硬围栏排除 + 柔顺平方账单 · 急弯入口 5 步方案比较",
      title: picked
        ? `已揭晓 ${CH3_NEUTRAL_META[picked.id].name}：${
            picked.feasible ? `合法通过 · 总账单 ${picked.j_total.toFixed(2)}（最低的是方案 B：${best.j_total.toFixed(2)} ★）` : "越过物理硬围栏，被排除"
          }`
        : "对照右侧硬围栏红线，直接点击画布上的方案 A ~ D，找出合法且最低分的方案。",
      caption: "硬围栏：|加减速|≤1.0m/s²、|转角|≤45°、相邻拍拧舵 |Δ转角|≤6.0°/拍。",
      legend: [
        { swatch: "swatch-fwd", label: "方案 A 急刹急转" },
        { swatch: "swatch-best", label: "方案 B 渐刹顺转" },
        { swatch: "swatch-warn", label: "方案 C 轻转快冲" },
        { swatch: "swatch-rev", label: "方案 D 交替摆舵" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock(
      "先用“最大转角 45°”和“单拍拧舵 6.0°”两个约束对照下方线索卡，再点击画布选出既合法又最低分的方案。"
    );

    html += `
      <div class="inspect-card">
        <p class="inspect-title">点选前已知线索（硬围栏：|转角| ≤ 45.0°，单拍拧舵 ≤ 6.0°/拍）</p>
        <dl class="inspect-grid">
          ${ch3.candidates
            .map((c) => {
              const meta = CH3_NEUTRAL_META[c.id];
              return `
                <div>
                  <dt>${meta.name}（${meta.style}）</dt>
                  <dd>首拍转角 <strong>${c.od_deg[0].toFixed(1)}°</strong> · 最大单拍拧 <strong>${c.max_rate_deg.toFixed(1)}°</strong></dd>
                </div>`;
            })
            .join("")}
        </dl>
      </div>

      <section class="panel-block">
        <p class="panel-label">直接点击画布轨迹或下方按钮选择</p>
        <div class="choice-row">
          ${ch3.candidates
            .map((c) => {
              const meta = CH3_NEUTRAL_META[c.id];
              let cls = "choice";
              if (picked) {
                if (c.id === ch3.best_id) cls += " is-correct";
                else if (c.id === state.pickedId) cls += " is-wrong";
              }
              const btnText = picked
                ? `<strong>${c.label.split(" · ")[0]}</strong> · ${c.label.split(" · ")[1]}`
                : `<strong>${meta.name}</strong> · ${meta.style}（首拍 ${c.od_deg[0].toFixed(0)}°）`;
              return `<button class="${cls}" type="button" data-action="ch3-pick" data-id="${c.id}">${btnText}</button>`;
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
      const detail = `核对下方审查表：<strong>方案 B（联合减速渐转）</strong>满足全部 38 条不等式围栏，边减速边以每拍 <code>&le;2.4°</code> 平顺回舵，得到最低合法总分 <strong><code>${best.j_total.toFixed(2)}</code></strong>。方案 A 首拍转角 <code>56.0° &gt; 45°</code> 且单拍变化 <code>18.0° &gt; 6.0°</code>，被排除；方案 C 只打 <code>6°</code> 还继续加速外漂，跟踪罚分为 <code>${ch3.candidates[2].j_track}</code>；方案 D 虽在 <code>&plusmn;5.8°/拍</code> 附近、未越界，但来回锯齿拧舵被“动作差柔顺费”罚到接近 10 倍（<code>${ch3.candidates[3].j_rd}</code> vs <code>${best.j_rd}</code>）。`;

      if (picked.id === ch3.best_id) {
        html += state.helpUsed
          ? callout("neutral", `<strong>揭晓围栏内唯一最优解：方案 B（总分 5.02）。</strong>${detail}`)
          : callout("correct", `<strong>对。</strong>${detail}`);
      } else {
        html += callout(
          "wrong",
          `<strong>${
            !picked.feasible
              ? `你选的 ${CH3_NEUTRAL_META[picked.id].name} 越过了物理硬围栏 (${picked.violated_reason})，被排除。`
              : `你选的 ${CH3_NEUTRAL_META[picked.id].name} 总账单为 ${picked.j_total.toFixed(2)}，高于方案 B 的 ${best.j_total.toFixed(2)}。`
          }</strong>${detail}`
        );
      }

      html += deepDiveHtml(
        "再深入一点：凝聚消元法（10 变量凸 QP）与源码跨拍限速细节",
        "① 把线性预测等式逐拍代入消去中间位置变量后，整道题浓缩成仅含 <strong><code>2&times;5 = 10</code> 个控制未知数</strong>（5 拍加减速 + 5 拍转角）的凸二次规划，最优解唯一且毫秒级可解；② 细读源码第 63 行与第 280 行可见，仓库基础版只对预测窗内部 <code>t=0..3</code> 约束了 <code>|u_{t+1}-u_t| &le; 6°</code>，实车工程只需再补一行 <code>|u_0 - state.predelta| &le; 6°</code> 即可把跨帧首拍跳变也约束住。"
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

    setScene({
      kicker: "油门刹车与方向盘联合 · (35, 20) 折返尖点自动刹停换倒挡",
      title:
        state.stageKey === "pre"
          ? "① 抵达尖点前 (t=39.8s)：前方参考珠变为负速，提前施加 -1.0m/s² 刹车"
          : state.stageKey === "cusp"
          ? "② 尖点换挡时 (t=40.8s)：车速平顺穿过 0 挂入倒挡 (v = -0.04m/s)"
          : "③ 倒车稳态巡航 (t=44.4s)：负车速自动翻转转向极性，倒车偏差仅 3.8cm",
      caption: "红虚线为前进参考段 (+10km/h)，紫虚线为倒车参考段 (-10km/h)。",
      legend: [
        { swatch: "swatch-fwd", label: "前进参考线 (+2.8m/s)" },
        { swatch: "swatch-rev", label: "倒车参考线 (-2.8m/s)" },
        { swatch: "swatch-pred", label: "未来 5 步预测轨" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock(
      "切换 (35, 20) 尖点折返前后的三个时刻，观察油门刹车与方向盘在前进转倒车时如何配合。"
    );

    html += `
      <div class="preset-tabs three">
        <button class="preset-tab ${state.stageKey === "pre" ? "is-active" : ""}" type="button" data-action="ch4-stage" data-key="pre">
          <span class="preset-tab-title">① 尖点前满刹</span>
          <span class="preset-tab-sub">t=39.8s · 刹 -1.0</span>
        </button>
        <button class="preset-tab ${state.stageKey === "cusp" ? "is-active" : ""}" type="button" data-action="ch4-stage" data-key="cusp">
          <span class="preset-tab-title">② 过零挂倒挡</span>
          <span class="preset-tab-sub">t=40.8s · 速 -0.04</span>
        </button>
        <button class="preset-tab ${state.stageKey === "back" ? "is-active" : ""}" type="button" data-action="ch4-stage" data-key="back">
          <span class="preset-tab-title">③ 倒车稳巡航</span>
          <span class="preset-tab-sub">t=44.4s · 偏 3.8cm</span>
        </button>
      </div>

      <section class="panel-block">
        <p class="panel-label">读右下角转向传递项并判断</p>
        <p class="prompt">倒车时向左打方向盘，车尾向左摆、车头向右偏。为什么程序里<strong>一行“如果倒车就反打舵”的分支代码都没写</strong>，倒车却仍然正确？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.answer === "jacobian_sign" ? "is-correct" : ""}" type="button" data-action="ch4-answer" data-value="jacobian_sign">因为预测表里“转角改变车头朝向的系数”直接乘着当前车速。车速从正变负时，这个系数自动变负，求解器会按负车速自动处理倒车转向。</button>
          <button class="choice ${state.answer === "pure_luck" ? "is-wrong" : ""}" type="button" data-action="ch4-answer" data-value="pure_luck">只是碰巧倒车那一段全是笔直的路，根本不用打方向盘</button>
        </div>
      </section>`;

    if (state.answer === null) {
      html += `
        <div class="hint-row">
          <button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button>
        </div>`;
    } else {
      const msg =
        "这就是<strong>从物理模型出发</strong>的效果：不用加入额外分支规则，只要运动学公式中保留“转向角速度与车速、转角的关系”，提前刹车、停稳换倒挡、反打方向盘都能由同一个优化问题得到。";
      if (state.answer === "jacobian_sign") {
        html += state.helpUsed
          ? callout("neutral", `<strong>控制传递项随车速正负号自动翻转倒车转向效果。</strong>${msg}`)
          : callout("correct", `<strong>对。</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>左图紫色倒车段是大 S 弯；转向传递系数随负车速自动变号，使倒车偏差保持在 3.8 厘米。</strong>${msg}`);
      }

      html += deepDiveHtml(
        "再深入一点：源码 B[3, 1] = DT · v / (WB · cos²δ) 符号翻转",
        "对应 <code>get_linear_model_matrix</code> 第 87 行：控制矩阵第 4 行第 2 列 <code>B[3, 1]</code> 正比于工作点车速 <code>v</code>。前进 <code>v = +2.78 m/s</code> 时 <code>B[3, 1] &approx; +0.22</code>，倒车 <code>v = -3.29 m/s</code> 时自动变为 <code>-0.26</code>。"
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
    dom.sceneCanvas.style.cursor = "default";
    const { ctx, width, height } = DRAW.prepareCanvas(dom.sceneCanvas);
    DRAW.drawChapter5(ctx, { x: 0, y: 0, w: width, h: height }, state);

    const ch5 = DATA.chapter5_closed_loop;
    const snap = ch5.snapshots[state.snapIdx] || ch5.snapshots[2];

    setScene({
      kicker: "看远 5 步、只走首拍 + 留草稿热启动 · 69.2s 前进与倒车驻车全记录",
      title: `${snap.label}：车速 ${snap.v >= 0 ? "+" : ""}${snap.v.toFixed(2)}m/s · 路线偏差 ${(snap.e_abs * 100).toFixed(1)}cm`,
      caption: "下方青绿实线为实际车速，琥珀虚线为期望车速（+2.8 → -2.8 → 0 m/s）。",
      legend: [
        { swatch: "swatch-best", label: "MPC 实走轨迹" },
        { swatch: "swatch-xref", label: "前方 5 步参考珠" },
        { swatch: "swatch-pred", label: "当前 5 步预测轨" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock(
      "推进全程 5 个关键时刻，观察“每拍算 5 步、只迈第 1 步、其余留作下一拍初值”的闭环过程。"
    );

    html += `
      <div class="preset-tabs five">
        ${ch5.snapshots
          .map(
            (s, i) => `
          <button class="preset-tab ${state.snapIdx === i ? "is-active" : ""}" type="button" data-action="ch5-snap" data-idx="${i}">
            <span class="preset-tab-title">${s.label}</span>
            <span class="preset-tab-sub">t=${s.t.toFixed(1)}s · 速 ${s.v.toFixed(1)}</span>
          </button>`
          )
          .join("")}
      </div>

      <div class="inspect-card">
        <p class="inspect-title">${snap.label} (第 ${snap.step_idx} 拍 / 共 ${ch5.total_steps} 拍)</p>
        <dl class="inspect-grid">
          <div><dt>实时车速 / 首拍加减速</dt><dd>${snap.v >= 0 ? "+" : ""}${snap.v.toFixed(2)} m/s / ${snap.a >= 0 ? "+" : ""}${snap.a.toFixed(2)} m/s²</dd></div>
          <div><dt>首拍转角 / 切线重描轮数</dt><dd>${snap.delta_deg >= 0 ? "+" : ""}${snap.delta_deg.toFixed(1)}° / ${snap.iters} 轮</dd></div>
          <div><dt>当前横向偏差</dt><dd>${(snap.e_abs * 100).toFixed(1)} cm</dd></div>
          <div><dt>前瞻窗末梢期望车速</dt><dd>${snap.xref_v[5] >= 0 ? "+" : ""}${snap.xref_v[5].toFixed(2)} m/s</dd></div>
        </dl>
      </div>

      <section class="panel-block">
        <p class="panel-label">滚动热启动机制判断</p>
        <p class="prompt">每拍解完未来 5 步的最佳油门和转角序列后，程序只执行第 1 步，却把<strong>整串 5 步答案留给下一拍作为初始序列（热启动）</strong>。这样做有什么好处？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.answer === "warm_start" ? "is-correct" : ""}" type="button" data-action="ch5-answer" data-value="warm_start">相邻 0.2 秒的最优动作通常接近。用上一拍的答案推演首轮切线，第 1 次展开就接近真实最优轨迹，往往 1~2 轮就停止迭代。</button>
          <button class="choice ${state.answer === "no_solve" ? "is-wrong" : ""}" type="button" data-action="ch5-answer" data-value="no_solve">存下来之后，下一拍就完全不用再看路重算了</button>
        </div>
      </section>`;

    if (state.answer === null) {
      html += `
        <div class="hint-row">
          <button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button>
        </div>`;
    } else {
      const msg =
        "切换上方 ②、④ 巡航快照看面板里的“切线重描轮数”：有上一拍答案作为初值时，经常只需 <strong><code>1~2 轮</code></strong> 改变量就小于 <code>0.1</code> 并停止——把第 15 课的滚动视野和第 2 章的切线迭代连成了一个闭环。";
      if (state.answer === "warm_start") {
        html += state.helpUsed
          ? callout("neutral", `<strong>热启动（Warm Start）利用相邻拍连续性大幅减少重描轮数。</strong>${msg}`)
          : callout("correct", `<strong>对。</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>每拍仍会结合最新位置至少重算 1 次以吸收新扰动，只是初值更接近。</strong>${msg}`);
      }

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
        <p class="eyebrow">路径跟踪四课总结 · MPC 规则卡</p>
        <h2 id="summary-title">MPC 模型预测控制的四个要点</h2>
        <ol class="summary-list">
          <li><strong>五步参考珠串：</strong>按车速向前取出连续无 <code>360°</code> 跳变的参考珠串，提前看到前方急弯、换挡与驻车点。</li>
          <li><strong>带截距切线叠三轮：</strong>围绕非零预测轨画切线，保留过切点截距，单拍内最多重描 3 轮以贴近真实弯道运动。</li>
          <li><strong>硬围栏内联合求解：</strong>油门刹车与方向盘一起优化，38 条不等式约束转角、拧舵转速与加减速，柔顺费抑制打舵变化。</li>
          <li><strong>看远走近与热启动：</strong>每拍计算 5 步、只执行第 1 步，并把答案留给下一拍作为初值；在 <code>25 km/h</code> 急弯的对照中通过。</li>
        </ol>

        <table class="compare-table" aria-label="路径跟踪四代算法全景收束">
          <thead>
            <tr><th>世代</th><th>代表算法</th><th>核心机制</th><th>最适合什么场景</th></tr>
          </thead>
          <tbody>
            <tr><td>1</td><td><a class="inline-link" href="../pure-pursuit/index.html" data-external="true">Pure Pursuit</a></td><td>后轴瞄前方靶点走圆弧</td><td>低速园区车、极简单片机</td></tr>
            <tr><td>2</td><td><a class="inline-link" href="../stanley/index.html" data-external="true">Stanley</a></td><td>前轴偏离 + 车头歪角对齐</td><td>中低速常规弯道防切弯角</td></tr>
            <tr><td>3</td><td><a class="inline-link" href="../lqr-steer/index.html" data-external="true">LQR 最优转向</a></td><td>四尺阻尼反馈 + 弯道预打角</td><td>平顺巡航、低算力毫秒级平台</td></tr>
            <tr><td><strong>4</strong></td><td><strong>MPC（本课）</strong></td><td>五步前瞻 + 硬围栏油门转向同解</td><td><strong>高速急弯配速、折返泊车、量产智驾</strong></td></tr>
          </tbody>
        </table>

        <p class="next-lesson">
          <strong>后续学习 · 下一站：</strong><br>
          • <strong>源头追问：</strong>本课和上一课都默认“地上已经有了一条尊重车辆转弯物理的光滑参考线”——如果只给你起点和终点的车位与朝向，<strong>这条不拐死角的最短光滑曲线本身该怎么画出来？</strong><br>
          • 推荐先过概念桥：<a class="inline-link" href="../tangent-circles/index.html">第 17.5 课：贴身转弯圆、皮带公切线与三圆相吻 →</a>，再进入 <a class="inline-link" href="../dubins-path/index.html" data-external="true">第 18 课：Dubins 最小转弯半径路径规划 →</a>（进入 <code>Dubins → Reeds-Shepp → Hybrid A*</code> 自动泊车曲线规划）<br>
          • 回看本课概念桥与前课：<a class="inline-link" href="../horizon-constraints/index.html">第 16.5 课：前瞻珠串、切线截距与硬围栏</a> · <a class="inline-link" href="../lqr-steer/index.html" data-external="true">第 16 课：LQR 最优转向</a> · <a class="inline-link" href="../dwa/index.html" data-external="true">第 15 课：DWA 动态窗口</a> · <a class="inline-link" href="../index.html">20 门算法学习地图</a>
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
    const cur = ch6.cases.find((c) => c.key === state.caseKey) || ch6.cases[3];

    setScene({
      kicker: "视野松紧实验与跨课对比 · 重返第 16 课 25km/h 发卡急弯",
      title: revealed
        ? `${cur.title.split(" (")[0]} → ${cur.sub.split(" · ")[0]}`
        : "重返上一课 25km/h 发卡急弯赛道：加入多步前瞻和硬围栏的 MPC 能通过吗？",
      caption: "可自由切换折返赛道参数实验与第 ④ 组“第 16 课单点 LQR vs 本课 MPC”同场对决。",
      legend: [
        { swatch: "swatch-best", label: "本课 MPC 轨迹" },
        { swatch: "swatch-warn", label: "第 16 课单点 LQR (冲出赛道)" },
        { swatch: "swatch-fwd", label: "参考平滑赛道" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock(
      "先预测 25 km/h 发卡急弯上 MPC 与上一课单点 LQR 的同场对决结果，再对比前瞻步数与防抖柔顺费的作用。"
    );

    html += `
      <section class="panel-block">
        <p class="panel-label">先预测再揭示</p>
        <p class="prompt">回到上一课同一条 <code>42.5m</code> 赛道（最高巡航 <code>25 km/h</code>，发卡急弯半径仅 <code>0.57m</code>）：单点 LQR 连续 <code>32 拍</code> 达到 <code>±45°</code> 限幅，冲出 <code>6.76m</code>。换成带“前方参考珠串 + 刹车转向硬围栏”的 MPC 后，结果会如何？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.prediction === "also_crash" ? "is-wrong" : ""}" type="button" data-action="ch6-predict" data-value="also_crash">照样冲出赛道，因为 25 km/h 无论谁开都不可能拐过半径半米的急弯</button>
          <button class="choice ${state.prediction === "mpc_wins" ? "is-correct" : ""}" type="button" data-action="ch6-predict" data-value="mpc_wins">能够通过。MPC 提前数米从参考珠串中发现急弯，提前刹车降速，并在转角与拧舵速度约束内平顺过弯、完成赛道。</button>
        </div>
      </section>`;

    if (!revealed) {
      html += `
        <div class="hint-row">
          <button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button>
        </div>`;
    } else {
      const msg =
        "看左图第 ④ 组同屏实跑：橙色虚线 LQR 冲出 <strong><code>6.76 m</code></strong>，而青绿色实线 MPC 提前收油刹车配合转向，把急弯最大偏差保持在 <strong><code>22.1 cm</code></strong>，<code>15.6 s</code> 到达终点并停稳。再切 ①②③ 对照折返赛道：把视野缩到 <code>2 步（0.4s）</code> 会慢 <code>8.4s</code>、偏差增大到 <code>95cm</code>；减小防抖柔顺费（<code>0.005</code>）则会让方向盘在 <code>±6°/拍</code> 限幅附近频繁抖动 <code>156</code> 次（总摆幅增大到 <code>38.8 rad</code>）。";
      if (state.prediction === "mpc_wins") {
        html += state.helpUsed
          ? callout("neutral", `<strong>多步前瞻配速 + 硬围栏联合优化解决了高速急弯限幅失稳。</strong>${msg}`)
          : callout("correct", `<strong>对。</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>有经验的驾驶员过发卡弯会在入弯前提前刹车降速；MPC 也能联合刹车与转向做到——看左图绿线。</strong>${msg}`);
      }

      html += `
        <div class="preset-tabs">
          ${ch6.cases
            .map(
              (c) => `
            <button class="preset-tab ${c.key === "low_rd" ? "is-warn" : ""} ${state.caseKey === c.key ? "is-active" : ""}" type="button" data-action="ch6-case" data-key="${c.key}">
              <span class="preset-tab-title">${c.title.split(" (")[0]}</span>
              <span class="preset-tab-sub">${c.sub}</span>
            </button>`
            )
            .join("")}
        </div>

        <div class="inspect-card">
          <p class="inspect-title">${cur.title} 实跑成绩单</p>
          <dl class="inspect-grid">
            <div><dt>完赛驻车 / 仿真用时</dt><dd><strong>${cur.reached ? "✓ 完赛驻车" : "✗ 未完成"}</strong> / ${cur.sim_time} s</dd></div>
            <div><dt>全程平均偏差 / 弯道极值</dt><dd>${(cur.rmse * 100).toFixed(1)} cm / ${cur.max_e.toFixed(2)} m</dd></div>
            <div><dt>方向盘累计总摆幅</dt><dd>${cur.steer_tv.toFixed(1)} rad</dd></div>
            <div><dt>${cur.mode === "duel" ? "对比上一课 LQR 冲出量" : "达到拧舵限速次数"}</dt><dd>${cur.mode === "duel" ? `${cur.lqr_max_e} m (${cur.lqr_sat}拍达到限幅)` : `${cur.rate_hit_count} 次`}</dd></div>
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
        if (idx === 0) state.answer = "spin_360";
        else if (idx === 1) state.answer = "tangent_offset";
        else if (idx === 2) state.pickedId = DATA.chapter3_qp_hit_test.best_id;
        else if (idx === 3) state.answer = "jacobian_sign";
        else if (idx === 4) state.answer = "warm_start";
        else if (idx === 5) state.prediction = "mpc_wins";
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
      case "ch1-preset":
        state.presetIdx = Number(el.dataset.idx);
        renderLesson();
        break;
      case "ch1-answer":
        state.helpUsed = false;
        state.answer = el.dataset.value;
        renderLesson();
        break;

      // Chapter 2
      case "ch2-mode":
        state.subMode = el.dataset.mode;
        renderLesson();
        break;
      case "ch2-iter":
        state.iterIdx = Number(el.dataset.idx);
        renderLesson();
        break;
      case "ch2-answer":
        state.helpUsed = false;
        state.answer = el.dataset.value;
        renderLesson();
        break;

      // Chapter 3
      case "ch3-pick":
        state.helpUsed = false;
        state.pickedId = el.dataset.id;
        renderLesson();
        break;

      // Chapter 4
      case "ch4-stage":
        state.stageKey = el.dataset.key;
        renderLesson();
        break;
      case "ch4-answer":
        state.helpUsed = false;
        state.answer = el.dataset.value;
        renderLesson();
        break;

      // Chapter 5
      case "ch5-snap":
        state.snapIdx = Number(el.dataset.idx);
        renderLesson();
        break;
      case "ch5-answer":
        state.helpUsed = false;
        state.answer = el.dataset.value;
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

  // Direct canvas hit-testing in Chapter 3
  dom.sceneCanvas.addEventListener("mousemove", (ev) => {
    if (appState.mode !== "lesson" || appState.chapterIndex !== 2) {
      dom.sceneCanvas.style.cursor = "default";
      return;
    }
    const rect = dom.sceneCanvas.getBoundingClientRect();
    const hit = DRAW.hitTestChapter3(
      ev.clientX - rect.left,
      ev.clientY - rect.top
    );
    dom.sceneCanvas.style.cursor = hit ? "pointer" : "default";
  });

  dom.sceneCanvas.addEventListener("click", (ev) => {
    if (appState.mode !== "lesson" || appState.chapterIndex !== 2) return;
    const rect = dom.sceneCanvas.getBoundingClientRect();
    const hit = DRAW.hitTestChapter3(
      ev.clientX - rect.left,
      ev.clientY - rect.top
    );
    if (hit) {
      const st = appState.chapters[2];
      st.helpUsed = false;
      st.pickedId = hit;
      renderLesson();
    }
  });

  window.addEventListener("resize", () => render());

  renderStaticLists();
  render();
})();
