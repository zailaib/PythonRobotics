/* Interactive 6-chapter guided lesson state machine for MPC Speed & Steering Control.
 * Strictly stateless across reloads (no browser storage writes; reload returns to Overview).
 */
(() => {
  "use strict";

  const DATA = window.MPC_SPEED_STEER_WIREFRAME;
  const DRAW = window.MPC_DRAW;

  const RULE_STEPS = [
    "摸出 5 步前瞻珠串（先熨平角度接缝）",
    "沿预测轨画带截距切线（防悬空飞偏）",
    "硬围栏内解油门+转向（单拍叠修 3 轮）",
    "只走首拍并留剩余序列给下拍热启动",
  ];

  const CH3_NEUTRAL_META = {
    Cand_A: { name: "方案 A", style: "急刹猛拐" },
    Cand_B: { name: "方案 B", style: "渐刹顺转" },
    Cand_C: { name: "方案 C", style: "轻转快冲" },
    Cand_D: { name: "方案 D", style: "交替摆舵" },
  };

  const CHAPTERS = [
    {
      title: "五步前瞻珠串与角度接缝熨平",
      short: "怎样补上上一课“只看脚下一点”的短板？为什么要先熨平 360° 假跳变？",
      question:
        "上一课 LQR 只低头看车轮正下方那一点，进急弯前毫无准备；MPC 是怎样顺着赛道往前摸出未来 5 颗参考珠子的？为什么进平方账单前必须先把角度跳变熨平？",
      hint: "切到“③ 航向接缝熨平”观察右下角红虚线：当角度从 -1.1° 跨过周期分界跳成 -356.4° 时，只会做减法平方的账本会算出多大的假误差？",
      check: {
        prompt:
          "往前摸取未来第 1 ~ 5 颗参考珠子时，程序是按什么步幅在参考赛道点列上往后挑点的？",
        options: [
          "不管车速多快，永远死板地每隔 10 个点挑一颗",
          "按当前车速绝对值累加每拍预计走过的路程 |车速| × 0.2s，再换算成路点步数（车开得越快看得越远，前进倒车都能用）",
          "随机抽取 5 个路点",
        ],
        answer: 1,
        explanation:
          "用 |车速| × 单拍时间估算每拍走多远，既通吃正车速前进和负车速倒车，又让 5 颗参考珠子恰好对应未来 0.2s ~ 1.0s 每一拍该到的位置！",
      },
    },
    {
      title: "非零姿态画切线：过切点截距与三轮精化",
      short: "上一课没有常数尾巴，为什么这一课漏掉“过切点截距”1 秒就飞偏 7.86 米？",
      question:
        "带硬围栏的极速求解器严禁等式里出现正弦、余弦曲线！当车正斜着朝 132° 开、前轮打着 28.6° 大角时，怎样画切线近似弯道运动？尾巴上的常数截距能省掉吗？",
      hint: "在原点 (0,0) 画切线 y = k·x 天生过原点；但在半山腰非零点 x₀ 画切线 y = f(x₀) + k·(x - x₀) = k·x + [f(x₀) - k·x₀]，方括号里的截距是 0 吗？",
      check: {
        prompt:
          "为什么在短短 0.2 秒的一拍之内，控制器还要循环最多 3 轮“拿刚算出的动作走一遍真实弯路 → 换新切点重画切线再算一次”？",
        options: [
          "只是为了故意消耗电脑算力",
          "因为第 1 轮切线底座只是粗猜，用新算出的动作更新弯路底座再重描切线，能迅速抹平大转弯的直线近似误差（动作改变量从 4.31 降到 0.046 ≤ 0.10 提前收工）",
          "因为每次算出来的答案都是随机乱跳的",
        ],
        answer: 1,
        explanation:
          "这就是“迭代线性预测”的巧劲：不用硬解慢吞吞的纯非线性大难题，连解 2~3 次轻量切线题就能在毫秒内贴紧真实弯道物理！",
      },
    },
    {
      title: "画布点选：硬围栏红牌否决 + 柔顺账单",
      short: "面对急弯、±45° 转角上限与 ±6°/拍 拧舵限速，哪套 5 步方案能夺冠？",
      question:
        "急左弯就在眼前！控制器同时手握“油门刹车 + 方向盘”，头顶悬着 |转角| ≤ 45° 与“相邻两拍最多拧 6.0°”等 38 条硬围栏——对照下方线索卡点击画布方案 A ~ D，预测谁是最终胜出的合法最低分方案？",
      hint: "先拿“转角不超 45°、单拍拧舵不超 6.0°”筛掉犯规出局者；再在合法方案里对比谁既跟住了绿珠串、又没有来回急拧方向盘！",
      check: {
        prompt:
          "已知方向盘最大转角为 45°、转向电机最快转速为 30°/s，单拍步长为 0.2 s：如果第 0 拍转角打在 +10.0°，那么第 1 拍转角最多允许拧到多少度？",
        options: [
          "+45.0°（只要不超过最大机械死区就行）",
          "+16.0°（受单拍拧舵限速 30°/s × 0.2s = 6.0° 刚性锁死，0.2 秒内最多只能多拧 6.0°）",
          "+40.0°",
        ],
        answer: 1,
        explanation:
          "方向盘电机有转速极限，不可能零秒瞬移！把“单拍最多拧 6.0°”直接写进算账硬围栏，正是上一课 LQR 做不到而本课 MPC 最拿手的本领。",
      },
    },
    {
      title: "油门转向同桌：(35,20) 尖点刹停挂倒挡",
      short: "一行正倒挡判断都没写，MPC 怎样在折返尖点自动刹停并反打方向盘倒车？",
      question:
        "前几课（Pure Pursuit、Stanley、LQR）全都只能顺着一条路往前开；为什么本课同一套代码在 (35, 20) 尖点处能自己提前踩满刹车、过零挂入倒挡、还精准反打方向盘倒车巡航？",
      hint: "看画布右下角的转向传递项：转角对车头朝向的变化率乘着“当前车速”。当车速从正数变成负数时，这个乘积的正负号发生了什么变化？",
      check: {
        prompt:
          "在出发前生成赛道期望速度表时，程序是根据什么几何线索自动认出“后半程该挂倒车挡（负车速）”的？",
        options: [
          "比较相邻路点前进方向与设定车头朝向的夹角：当夹角超过 45°（路线往车屁股方向退）时自动标为负车速倒车段，并把终点车速设为 0 停车",
          "固定从第 50 个路点开始强制倒车",
          "需要人工在半路按空格键切倒挡",
        ],
        answer: 0,
        explanation:
          "路线往西退而设定车头朝东（夹角 180°），自然就是车尾领航的倒车段；配合预测表里“车速 × 转角”自动翻号，一套方程无缝统管前进、换挡与倒车驻车！",
      },
    },
    {
      title: "69.2s 前进+倒车闭环与留草稿热启动",
      short: "每拍远算 5 步只迈第 1 步，剩余 4 步留给下一拍垫底有什么妙用？",
      question:
        "在全长约 149 米的前进 + 倒车折返赛道上，每 0.2 秒解一次带围栏账单、只执行开头第 1 拍，并把刚算出的 5 步好答案原封不动传给下一拍当底座——全程是怎么丝滑跑完 69.2 秒停稳的？",
      hint: "想一想第 15 课的“看远走近”加第 2 章的“画切线底座”：相邻 0.2 秒的路况几乎一样，拿上一拍算好的序列当切线初猜，比从全零瞎猜快多少？",
      check: {
        prompt:
          "程序在判定“圆满抵达原点 (0, 0) 结束任务”时，除了要求车身进入终点 1.5 米圈内且走完倒车路点外，还必须同时满足什么条件？",
        options: [
          "车速必须保持在 10 km/h 以上冲线",
          "车速绝对值必须降到接近静止（≤ 0.5 km/h ≈ 0.14 m/s）——靠末端目标车速设为 0，让纵向油门刹车通道自动完成精准刹停驻车！",
          "前轮必须拧死在 +45°",
        ],
        answer: 1,
        explanation:
          "既到位又稳稳刹停（到点 + 停稳），才是完整的自动泊车闭环——这正是把油门刹车纳入统一预测控制带来的质变！",
      },
    },
    {
      title: "视野松紧与 25km/h 急弯 LQR 翻身对决",
      short: "重返上一课让 LQR 狂甩出界 6.76m 的同一道发卡急弯，MPC 能打赢翻身仗吗？",
      question:
        "把前瞻视野缩成 2 步或关小防抖柔顺费会怎样？如果回到第 16 课末尾那条让 25 km/h 单点 LQR 顶死限幅甩飞 6.76 米的发卡急弯赛道，MPC 能稳稳通关吗？",
      hint: "回想上一课 LQR 输在“入弯前看不见急弯 + 恒速硬冲顶死 ±45°”；现在 MPC 提前看见急弯且手里握着刹车踏板和硬围栏！",
      check: {
        prompt:
          "串联第 3、4、16、17 四门路径跟踪课：为什么现代量产自动驾驶在城区加减速、急弯和自动泊车场景中普遍把 MPC 作为核心控制器？",
        options: [
          "因为 MPC 完全不需要知道汽车怎么运动",
          "因为 MPC 把“多步前瞻视野（提前预判弯道与换挡）”、“油门转向双旋钮联动（弯前自动降速与倒车）”与“物理硬围栏（死守转角、拧舵转速与加减速安全界）”统一进了滚动优化框架",
          "因为 MPC 比第 3 课 Pure Pursuit 计算量还小",
        ],
        answer: 1,
        explanation:
          "四代演进环环相扣：Pure Pursuit 瞄点走弧 → Stanley 前轴消切角 → LQR 装阻尼算平方总账 → MPC 装上远光灯、联动刹车并锁死物理硬围栏！",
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
        ? callout("correct", `<strong>回答正确！</strong>${check.explanation}`)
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
      kicker: "装上五步远光灯 · 前瞻参考珠串 (4×6 表格) 与 360° 角度接缝熨平",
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
      "切换赛道上三处现场查看 4×6 前瞻参考表，理解提前看见弯道/换挡点，以及进平方账本前熨平 ±180° 跳变的必要性。"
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
        <p class="prompt">在 <code>③ 航向接缝熨平</code> 处，罗盘原始角度从 <code>-1.1°</code> 突然跳成 <strong><code>-356.4°</code></strong>（其实车头只偏了 <code>+4.7°</code>！）。如果不先熨平就直接塞进平方账单 <code>(期望朝向 − 预测朝向)²</code>，会闯什么祸？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.answer === "spin_360" ? "is-correct" : ""}" type="button" data-action="ch1-answer" data-value="spin_360">平方账单只会做实数减法，不认 360° 圆周周期！它会误以为车头瞬间歪了 355.3°，猛拧方向盘逼车在马路上原地转一整圈（360° 画甜甜圈）！</button>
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
        "承接上一课对比：在单步反馈（Stanley / LQR）里，每拍只需对当前那一个角度差取一次模就行；但在本课多步联合求解器内部，未来 5 步的车头朝向都是待求线性未知数，<strong>等式和平方项里不能塞进分段跳变的取模函数</strong>！所以必须提前把整条赛道的参考朝向熨平为连续曲线。";
      if (state.answer === "spin_360") {
        html += state.helpUsed
          ? callout("neutral", `<strong>多步平方优化要求参考朝向连续无 360° 断崖。</strong>${msg}`)
          : callout("correct", `<strong>一语中的！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>实数平方 (-356.4° - (-1.1°))² 会算出超过十二万平方度的天价假罚分！</strong>${msg}`);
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
          ? `保留过切点截距 (5步仅差 1mm) vs 漏掉截距 (1秒横飞 ${ch2.no_c_end_err.toFixed(2)}m!)`
          : `单拍内第 ${state.iterIdx + 1} 轮重描切线：动作微调量降至 ${ch2.iter_logs[state.iterIdx].du.toFixed(3)}`,
      caption: "右上琥珀色列即为保证切平面稳稳穿过当前工作点的常数截距列。",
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
        <p class="prompt">为什么上一课 LQR 的预测等式没有常数尾巴，而本课围绕斜走弯道（朝向 <code>132°</code>、转角 <code>28.6°</code>）画切线时，尾巴上必须补上非零截距列 <strong><code>[+0.91, +0.81, 0, -0.14]ᵀ</code></strong>？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.answer === "tangent_offset" ? "is-correct" : ""}" type="button" data-action="ch2-answer" data-value="tangent_offset">上一课固定在“零偏差原点 (0,0)”画切线故截距天生为 0；本课围绕非零斜走预测轨画切线 y = 斜率·x + 截距，必须垫上这块截距切线才能穿过车身当前轨迹！</button>
          <button class="choice ${state.answer === "wind" ? "is-wrong" : ""}" type="button" data-action="ch2-answer" data-value="wind">这四个数只是随便填进去模拟路面侧风的噪声</button>
        </div>
      </section>`;

    if (state.answer === null) {
      html += `
        <div class="hint-row">
          <button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button>
        </div>`;
    } else {
      const msg =
        "看左图红色虚线的惨状：一旦漏写这块过切点截距，哪怕代入当前一模一样的油门和转角，短短 <code>1.0 秒（5 拍）</code> 直线预测就横飞偏出 <strong><code>7.86 m</code></strong>！垫上截距后 5 步末端偏差瞬间缩到 <strong><code>0.001 m（1 毫米！）</code></strong>。";
      if (state.answer === "tangent_offset") {
        html += state.helpUsed
          ? callout("neutral", `<strong>非零工作点画一阶切线必带过切点常数截距。</strong>${msg}`)
          : callout("correct", `<strong>前后两课彻底打通！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>它可不是随机噪声，而是微积分切线公式里的精确截距！漏掉它切线直接悬空脱离车身！</strong>${msg}`);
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
      kicker: "硬围栏一票否决 + 柔顺平方账单 · 急弯入口 5 步方案博弈",
      title: picked
        ? `已揭晓 ${CH3_NEUTRAL_META[picked.id].name}：${
            picked.feasible ? `合法通过 · 总账单 ${picked.j_total.toFixed(2)}（冠军为方案 B：${best.j_total.toFixed(2)} ★）` : "越过物理硬围栏红牌出局！"
          }`
        : "对照右侧硬围栏红线，直接点击画布上的方案 A ~ D 找出合法最低分冠军！",
      caption: "硬围栏：|加减速|≤1.0m/s²、|转角|≤45°、相邻拍拧舵 |Δ转角|≤6.0°/拍。",
      legend: [
        { swatch: "swatch-fwd", label: "方案 A 急刹猛拐" },
        { swatch: "swatch-best", label: "方案 B 渐刹顺转" },
        { swatch: "swatch-warn", label: "方案 C 轻转快冲" },
        { swatch: "swatch-rev", label: "方案 D 交替摆舵" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock(
      "先用“最大转角 45°”和“单拍拧舵 6.0°”两把硬尺子对照下方线索卡，再点击画布选出既合法又最省分的方案。"
    );

    html += `
      <div class="inspect-card">
        <p class="inspect-title">点选前已知线索（硬红线：|转角| ≤ 45.0°，单拍拧舵 ≤ 6.0°/拍）</p>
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
      const detail = `核对下方审查表：<strong>方案 B（联合减速渐转）</strong>严守全部 38 条不等式围栏，边收油减速边以每拍 <code>&le;2.4°</code> 平顺回舵，拿下最低合法总分 <strong><code>${best.j_total.toFixed(2)}</code></strong>！方案 A 首拍硬掰 <code>56.0° &gt; 45°</code> 且单拍猛退 <code>18.0° &gt; 6.0°</code>，直接红牌罚下；方案 C 只打 <code>6°</code> 还继续加速外漂，跟踪罚分高达 <code>${ch3.candidates[2].j_track}</code>；方案 D 虽卡在 <code>&plusmn;5.8°/拍</code> 红线边缘没犯规，但来回锯齿拧舵被“动作差柔顺费”重罚出近 10 倍抖动账单（<code>${ch3.candidates[3].j_rd}</code> vs <code>${best.j_rd}</code>）！`;

      if (picked.id === ch3.best_id) {
        html += state.helpUsed
          ? callout("neutral", `<strong>揭晓围栏内唯一最优解：方案 B（总分 5.02）。</strong>${detail}`)
          : callout("correct", `<strong>火眼金睛！</strong>${detail}`);
      } else {
        html += callout(
          "wrong",
          `<strong>${
            !picked.feasible
              ? `你选的 ${CH3_NEUTRAL_META[picked.id].name} 越过了物理硬围栏 (${picked.violated_reason})，直接出局！`
              : `你选的 ${CH3_NEUTRAL_META[picked.id].name} 总账单为 ${picked.j_total.toFixed(2)}，高于方案 B 的 ${best.j_total.toFixed(2)}！`
          }</strong>${detail}`
        );
      }

      html += deepDiveHtml(
        "再深入一点：凝聚消元法（10 变量凸 QP）与源码跨拍限速细节",
        "① 把线性预测等式逐拍代入消去中间位置变量后，整道题浓缩成仅含 <strong><code>2&times;5 = 10</code> 个控制未知数</strong>（5 拍加减速 + 5 拍转角）的凸二次规划，碗底唯一且毫秒可解；② 细读源码第 63 行与第 280 行可见，仓库基础版只对预测窗内部 <code>t=0..3</code> 锁了 <code>|u_{t+1}-u_t| &le; 6°</code>，实车工程只需再补一行 <code>|u_0 - state.predelta| &le; 6°</code> 即可把跨帧首拍跳变也彻底锁住。"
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
      kicker: "油门刹车 + 方向盘同桌协同 · (35, 20) 折返尖点自动刹停换倒挡",
      title:
        state.stageKey === "pre"
          ? "① 抵达尖点前 (t=39.8s)：前方参考珠变负速，提前踩满 -1.0m/s² 刹车！"
          : state.stageKey === "cusp"
          ? "② 尖点换挡瞬间 (t=40.8s)：车速平顺穿过 0 挂入倒挡 (v = -0.04m/s)"
          : "③ 倒车稳态巡航 (t=44.4s)：负车速自动翻转转向极性，倒车偏差仅 3.8cm！",
      caption: "红虚线为前进参考段 (+10km/h)，紫虚线为倒车参考段 (-10km/h)。",
      legend: [
        { swatch: "swatch-fwd", label: "前进参考线 (+2.8m/s)" },
        { swatch: "swatch-rev", label: "倒车参考线 (-2.8m/s)" },
        { swatch: "swatch-pred", label: "未来 5 步预测轨" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock(
      "切换 (35, 20) 尖点折返前后的三个时刻，观察油门刹车与方向盘如何在前进转倒车时天衣无缝配合。"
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
        <p class="prompt">学车都知道：倒车时往左打方向盘，车尾往左摆、车头反而向右偏！为什么程序里<strong>一行“如果倒车就反打舵”的分支代码都没写</strong>，倒车却丝毫不乱？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.answer === "jacobian_sign" ? "is-correct" : ""}" type="button" data-action="ch4-answer" data-value="jacobian_sign">因为预测表里“转角改变车头朝向的系数”直接乘着当前车速！车速从正变负时，这个系数自动变负，求解器天生知道倒车打正角会让车头朝向反过来减小！</button>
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
        "这就是<strong>第一性物理建模</strong>的力量：不用写满屏补丁规则，只要运动学公式如实写下“转头快慢正比于车速乘转角正切”，提前踩刹、停稳换倒挡、反打方向盘全从同一个算账盒子里自然生长出来！";
      if (state.answer === "jacobian_sign") {
        html += state.helpUsed
          ? callout("neutral", `<strong>控制传递项随车速正负号自动翻转倒车转向效果。</strong>${msg}`)
          : callout("correct", `<strong>拍案叫绝！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>看左图紫色倒车段可是大 S 弯！全靠转向传递系数随负车速自动变号，才贴出了 3.8 厘米的高精度！</strong>${msg}`);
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
      "推进全程 5 个关键时刻，观察“每拍算 5 步、脚下只迈第 1 步、余下留给下拍当切线底座”的闭环接力。"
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
        <p class="prompt">每拍解完未来 5 步的最佳油门和转角序列后，程序只执行第 1 步，却把<strong>整串 5 步答案留存下来传进下一拍当初始底座（热启动）</strong>。这样做有什么核心好处？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.answer === "warm_start" ? "is-correct" : ""}" type="button" data-action="ch5-answer" data-value="warm_start">相邻 0.2 秒的最优动作几乎一脉相承！拿上拍好答案推演出首轮切线底座，第 1 次展开就已经紧贴真实最优弯路，往往 1~2 轮就达标停机，又快又稳！</button>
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
        "切换上方 ②、④ 巡航快照看面板里的“切线重描轮数”：有上一拍草稿垫底时，经常只需 <strong><code>1~2 轮</code></strong> 改变量就小于 <code>0.1</code> 提前收工——把第 15 课的滚动视野和第 2 章的切线迭代无缝扣成了一个闭环！";
      if (state.answer === "warm_start") {
        html += state.helpUsed
          ? callout("neutral", `<strong>热启动（Warm Start）利用相邻拍连续性大幅减少重描轮数。</strong>${msg}`)
          : callout("correct", `<strong>非常内行！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>每拍仍会结合最新位置至少重算 1 次吸收新扰动，只是起点底座准得多！</strong>${msg}`);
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
        <p class="eyebrow">路径跟踪四课圆满合龙 · MPC 规则卡</p>
        <h2 id="summary-title">MPC 模型预测控制的四句话</h2>
        <ol class="summary-list">
          <li><strong>五步珠串装远光：</strong>按车速向前摸出连续无 <code>360°</code> 断崖的参考珠串，提前看清前方急弯、换挡与驻车点。</li>
          <li><strong>带截距切线叠三轮：</strong>围绕非零预测轨画切线绝不漏掉过切点截距，单拍内重描最多 3 轮贴紧真实弯道物理。</li>
          <li><strong>硬围栏里同桌解：</strong>油门刹车与方向盘联手，38 条不等式守住转角、拧舵转速与加减速红线，柔顺费抚平锯齿拉锯。</li>
          <li><strong>看远走近热启动：</strong>每拍远算 5 步、脚下只走第 1 步并把好答案留给下拍垫底，正面赢下 <code>25 km/h</code> 急弯翻身仗！</li>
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
          <strong>丝滑递进 · 下一站去哪：</strong><br>
          • <strong>源头追问：</strong>本课和上一课都默认“地上已经有了一条尊重车辆转弯物理的光滑参考线”——如果只给你起点和终点的车位与朝向，<strong>这条不拐死角的最短光滑曲线本身该怎么画出来？</strong><br>
          • 推荐先过概念桥：<a class="inline-link" href="../tangent-circles/index.html">第 17.5 课：贴身转弯圆、皮带公切线与三圆相吻 →</a>，再进入 <a class="inline-link" href="../dubins-path/index.html" data-external="true">第 18 课：Dubins 最小转弯半径路径规划 →</a>（开启 <code>Dubins → Reeds-Shepp → Hybrid A*</code> 自动泊车曲线规划三部曲！）<br>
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
      kicker: "视野松紧实验与跨课终极对决 · 重返第 16 课 25km/h 发卡急弯现场",
      title: revealed
        ? `${cur.title.split(" (")[0]} → ${cur.sub.split(" · ")[0]}`
        : "重返上一课 25km/h 发卡急弯赛道：装上远光灯和硬围栏的 MPC 能救回脱轨的 LQR 吗？",
      caption: "可自由切换折返赛道参数实验与第 ④ 组“第 16 课单点 LQR vs 本课 MPC”同场对决。",
      legend: [
        { swatch: "swatch-best", label: "本课 MPC 轨迹" },
        { swatch: "swatch-warn", label: "第 16 课单点 LQR (甩飞)" },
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
        <p class="prompt">回到上一课同一条 <code>42.5m</code> 赛道（最高巡航 <code>25 km/h</code>，发卡急弯半径仅 <code>0.57m</code>）：单点 LQR 连续 <code>32 拍</code> 顶死 <code>±45°</code> 甩出 <code>6.76m</code>。换成手握“前方参考珠串 + 刹车转向硬围栏联动”的 MPC 后，结局会如何？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.prediction === "also_crash" ? "is-wrong" : ""}" type="button" data-action="ch6-predict" data-value="also_crash">照样冲出赛道，因为 25 km/h 无论谁开都不可能拐过半径半米的急弯</button>
          <button class="choice ${state.prediction === "mpc_wins" ? "is-correct" : ""}" type="button" data-action="ch6-predict" data-value="mpc_wins">漂亮救回！MPC 提前数米在参考珠串里看穿急弯，主动提前踩刹车降速并在合法转角与拧舵速度围栏内平顺切弯，稳稳贴线完赛！</button>
        </div>
      </section>`;

    if (!revealed) {
      html += `
        <div class="hint-row">
          <button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button>
        </div>`;
    } else {
      const msg =
        "翻身仗大获全胜！看左图第 ④ 组同屏实跑：橙色虚线 LQR 外甩 <strong><code>6.76 m</code></strong> 脱轨，而青绿色实线 MPC 提前收油踩刹配舵，把急弯最大偏差死死按在 <strong><code>22.1 cm</code></strong>，<code>15.6 s</code> 稳稳冲线刹停！再切 ①②③ 对照折返赛道：把视野砍短到 <code>2 步（0.4s）</code> 会慢 <code>8.4s</code>、偏差涨到 <code>95cm</code>；关小防抖柔顺费（<code>0.005</code>）则会让方向盘贴着 <code>±6°/拍</code> 红线狂抖 <code>156</code> 次（总摆幅飙至 <code>38.8 rad</code>）！";
      if (state.prediction === "mpc_wins") {
        html += state.helpUsed
          ? callout("neutral", `<strong>多步前瞻配速 + 硬围栏联合优化彻底攻克了高速急弯限幅失稳。</strong>${msg}`)
          : callout("correct", `<strong>完美收官！上一课留下的悬念彻底解开！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>老司机过发卡弯靠的就是“入弯前提前重刹降速”！手握刹车踏板与远光灯的 MPC 当然也懂——看左图绿线稳稳过弯！</strong>${msg}`);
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
            <div><dt>${cur.mode === "duel" ? "对比上一课 LQR 外甩" : "顶满拧舵限速次数"}</dt><dd>${cur.mode === "duel" ? `${cur.lqr_max_e} m (${cur.lqr_sat}拍打满)` : `${cur.rate_hit_count} 次`}</dd></div>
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
