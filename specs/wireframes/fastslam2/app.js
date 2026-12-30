/* Interactive state & six-chapter first-principles guided flow for the FastSLAM 2.0 wireframe.
 * Zero persistence: no localStorage/sessionStorage writes; reload returns to Overview.
 */
(() => {
  "use strict";

  const DATA = window.FASTSLAM2_WIREFRAME;
  const DRAW = window.FastSlam2Draw;

  const RULE_STEPS = [
    "试走一步：每个分身带点运动扰动往前挪",
    "先打分修图：看到老路标先算吻合分，并收窄该路标的 2×2 小卡",
    "主动拉车位 (本课新增)：按双方把握度，把分身的位置和车头拉向读数",
    "按分复制：分身分化太大时，把高分分身连同整套账本一起复制",
  ];

  const CHAPTERS = [
    {
      id: "blind_proposal_bottleneck",
      shortTitle: "盲撒为什么大面积脱靶",
      title: "上一课的软肋：轮子糙、激光准时，“蒙眼瞎跳再打分”为什么浪费分身？",
      question: "如果轮子里程计打滑较宽（灰虚线大圈），而激光测距仪很准（绿色窄弧带）：上一课让分身蒙着眼按里程计乱撒，会发生什么？",
      hint: "来回切换“1.0 盲目试走”与“2.0 先看读数拉一把”，数一数落在绿色窄弧带里的绿点从几个变成了几个！",
      check: {
        prompt: "和上一课 FastSLAM 1.0 相比，本课在决定每个分身这一拍停在哪里时，最核心的改变是什么？",
        options: [
          "1.0 只听里程计盲目试走，对当拍传感器读数视而不见；2.0 把当拍看到的老路标读数也用起来，主动把每个分身拉进读数吻合区",
          "2.0 取消了分身，改回使用一张全耦合大矩阵",
          "2.0 在试走时把里程计误差直接设成了 0",
        ],
        answer: 0,
        explanation:
          "让每个分身在被复制筛选之前先参考当拍读数挪一步，使寥寥几个分身也能个个落在刀刃上，彻底扭转了准传感器与少分身下的脱靶浪费。",
      },
    },
    {
      id: "particle_p_and_hv_jacobian",
      shortTitle: "车动一寸，读数变多少",
      title: "从读数差反推车怎么动：东移、北移、左转各自怎样改变距离与方向？",
      question: "传感器只报回“距离差了多少、相对方向偏了多少”，可我们要改的是分身的“东西位置、南北位置、车头朝向”——怎样把读数差翻译成车的修正动作？",
      hint: "依次点击“① 车向东 +1m”“② 车向北 +1m”“③ 车原地左转 +15°”，观察右侧绿色高亮列，并对比它与下方紫色路标变化率表的正负号关系！",
      check: {
        prompt: "看右侧变化率表的第 3 列（左转 θ）：原地左转时距离变化率为 0，相对夹角变化率为 -1.0。如果某个分身离路标的距离已经完全对上、只是相对夹角偏了，牵引步主要会做什么？",
        options: [
          "把分身顺着视线往远处推开 5 米",
          "主要在原地旋转调整该分身的车头朝向，几乎不改动已经对准的中心距离",
          "什么都不改，直接跳过",
        ],
        answer: 1,
        explanation:
          "原地转头不改圆心距离（0），而车头每左转 1°，目标相对车头就右偏 1°（-1）——因此夹角偏差能精准反向掰正车头朝向！",
      },
    },
    {
      id: "precision_fusion_pull",
      shortTitle: "按把握度拉近位置并转正",
      title: "两份线索按把握度合成：一拍拉近 1.29 米、掰正车头 +17.5°",
      question: "一边是里程计带偏的原车位（偏了 2.06 米、车头歪 -16°），一边是老锚点发来的距离与方向读数——怎样折中合成出既准又稳的新位姿？",
      hint: "开关“锚点观测约束弧带”与“按把握度拉回结果”，留意绿色新椭圆在哪个方向缩得最扁！",
      check: {
        prompt: "观察画布上拉回后的绿色新椭圆：为什么它顺着老锚点视线方向缩得特别紧（1.66m → 1.02m），而垂直视线的横向相对宽一些？",
        options: [
          "因为程序画图时不小心把纵横轴画反了",
          "因为老锚点的距离读数直接卡严了“离锚点有多远”（沿视线方向把握度最高），忠实反映了单颗路标测量的几何约束形状",
          "因为合并线索后所有方向的范围都会变大",
        ],
        answer: 1,
        explanation:
          "把各方把握度（精度矩阵）相加后，哪个方向的测量证据越硬，那个方向的不确定范围就收缩得越紧！",
      },
    },
    {
      id: "canvas_pull_prediction",
      shortTitle: "预测：四个分身谁被拉最远",
      title: "画布点选预测：四个处境不同的分身，谁会被中心路标拉得最远？",
      question: "并不是一看到路标就使劲猛拽！画布四角 P_A ~ P_D 的自身范围、所看路标清晰度与读数差各不相同——直接点击画布预测谁移动得最远！",
      hint: "回想拔河法则：什么时候分身“自己还不笃定（外圈大、愿听劝）”，而且“对面路标早就定得很准、读数反差又明显”？",
      check: {
        prompt: "为什么当看到的那颗路标刚登记不久、连它自己在哪都很模糊时（如左下角 P_B），算法几乎不会拿它去大幅拉动分身的车位？",
        options: [
          "因为路标自己越模糊，这笔读数的综合把握度就越接近 0——一颗连自己都没站稳的路标，没有资格乱拽车体",
          "因为左下角区域禁止修正车位",
          "因为路标越模糊，车的重量越大",
        ],
        answer: 0,
        explanation:
          "读数的综合误差同时包含“路标自己晃多少”和“传感器手抖多少”：老锚点证据硬就大力拉回，新模糊路标证据软就温和观望，天然自洽！",
      },
    },
    {
      id: "five_step_pipeline",
      shortTitle: "一拍五步“车图双修”接力",
      title: "一拍五步接力：按分复制发生之前，分身团已经主动聚拢",
      question: "把一整拍拆成五步看：相比上一课“只改路标不挪车”，本课在第 ④ 步主动拉车位给 18 个分身带来了什么肉眼可见的变化？",
      hint: "点到“④ 主动拉车位 ★”并打开“叠加 1.0 未牵引灰点对照”，观察 18 个分身怎样在复制筛选之前就集体向蓝星靠拢！",
      check: {
        prompt: "在第 ④ 步里，每个分身都按公式被拉向读数吻合区（没有再额外掷骰子加随机噪声），为什么 18 个分身拉完后依然保持一小团散布，而没有全部缩成同一个点？",
        options: [
          "因为第 ① 步试走时每个分身已经抽了不同的运动扰动，且各自账本里的路标微差不同；从不同起点按比例往回拉，拉完仍保有合理散布",
          "因为每个分身收到的传感器读数不一样",
          "其实拉完之后 18 个分身的坐标完全一模一样",
        ],
        answer: 0,
        explanation:
          "第 ① 步的独立试走提供了先验多样性，第 ④ 步把整片候选团拉进高分窄带，既保住了命中率，又留住了分身差异。",
      },
    },
    {
      id: "head_to_head_experiments",
      shortTitle: "少分身与准传感器同台对决",
      title: "只给 5 个分身或换上准激光：FastSLAM 1.0 vs 2.0 同台对决",
      question: "跑完同一组 500 拍数据：当算力只够开 5 个分身，或换上 4 倍精度的传感器时，2.0 能赢 1.0 多少？在线分身滤波的下一站又去哪？",
      hint: "先做出预测揭示结果，再切换 5 个分身（-60.4%）、20 个分身（-49.0%）、高精传感器（-65.3%）与 100 个分身四组实测曲线！",
      check: {
        prompt: "尽管 FastSLAM 2.0 让少量分身发挥出极高命中率，但作为边走边筛的在线滤波方法，为什么现代大规模 SLAM 进一步走向了第 13 课的“图优化 SLAM”？",
        options: [
          "分身滤波每走一步只改当下状态，多轮复制后几十步前的早期脚印早已同源定型，难以把整条漫长历史轨迹像橡皮筋一样重新弯曲拉直；图优化保留全部历史节点，可全局平差",
          "因为 FastSLAM 2.0 最多只能处理 4 颗路标",
          "因为图优化不需要任何传感器读数",
        ],
        answer: 0,
        explanation:
          "从第 10 课（一张联合大表）→ 第 11/12 课（分身拆账滤波）→ 第 13 课（保留全历史脚印的稀疏图优化），正好走通现代 SLAM 演进的主脉络！",
      },
    },
  ];

  function createInitialChapterStates() {
    return [
      {
        mode: "fs2",
        showPullArrows: true,
        answer: null,
        helpUsed: false,
        hintOpen: false,
        checkChoice: null,
        checkRevealed: false,
      },
      {
        modeIdx: 2,
        answer: null,
        helpUsed: false,
        hintOpen: false,
        checkChoice: null,
        checkRevealed: false,
      },
      {
        showSensor: true,
        showFused: true,
        answer: null,
        helpUsed: false,
        hintOpen: false,
        checkChoice: null,
        checkRevealed: false,
      },
      {
        pickedId: null,
        helpUsed: false,
        hintOpen: false,
        checkChoice: null,
        checkRevealed: false,
      },
      {
        stageKey: "proposal",
        showFs1Ghost: true,
        answer: null,
        helpUsed: false,
        hintOpen: false,
        checkChoice: null,
        checkRevealed: false,
      },
      {
        pairKey: "np_5",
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
        feedback = `<div class="check-feedback">${callout("wrong", "<strong>再想一想：</strong>对照左侧绿色窄弧带、变化率表与牵引箭头，可重选或点“先看解释”。")}</div>`;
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
    if (index === 1 || index === 2 || index === 3 || index === 4) return 2;
    return 3;
  }

  function renderRuleRail(stepIdx) {
    dom.ruleRail.innerHTML =
      `<span class="rule-rail-title">FastSLAM 2.0 主循环</span>` +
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

    const ch1 = DATA.chapter1_proposal;
    setScene({
      kicker: "宽撒点遇上窄靶带 · 32 个分身单拍落点对照",
      title: "1.0 盲目试走只有 7/32 踩中窄弧 vs 2.0 先看读数拉一把 32/32 全员命中！",
      caption: "绿色细圆弧是高精度传感器允许的吻合带，灰虚线椭圆是里程计试走散开的范围。",
      legend: [
        { swatch: "swatch-true", label: "真实车位中心" },
        { swatch: "swatch-ell", label: "传感器允许的窄弧带" },
        { swatch: "swatch-lm-est", label: "踩中窄带的有效分身" },
        { swatch: "swatch-particle", label: "盲撒脱靶的废票分身" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock("切换上一课“盲目试走”与本课“先看读数拉一把”，直观对比高精度传感器下分身的有效命中率。");

    html += `
      <div class="preset-tabs">
        <button class="preset-tab is-warn ${state.mode === "fs1" ? "is-active" : ""}" type="button" data-action="ch1-mode" data-mode="fs1">
          <span class="preset-tab-title">1.0 盲目试走</span>
          <span class="preset-tab-sub">仅 ${ch1.hits_fs1}/${ch1.total_demo} 踩中 · 78% 浪费</span>
        </button>
        <button class="preset-tab ${state.mode === "fs2" ? "is-active" : ""}" type="button" data-action="ch1-mode" data-mode="fs2">
          <span class="preset-tab-title">2.0 读数主动拉回</span>
          <span class="preset-tab-sub">${ch1.hits_fs2}/${ch1.total_demo} 全员滑入窄带!</span>
        </button>
      </div>`;

    if (state.mode === "fs2") {
      html += `
        <div class="toggle-row">
          <button class="toggle-pill ${state.showPullArrows ? "is-active" : ""}" type="button" data-action="ch1-arrows">
            ${state.showPullArrows ? "✓ 显示盲撒原位与拉回箭头" : "显示盲撒原位与拉回箭头"}
          </button>
        </div>`;
    }

    html += `
      <div class="inspect-card">
        <p class="inspect-title">单拍 32 个分身有效率对比（测距误差 0.45m, 测角误差 2.5°）</p>
        <dl class="inspect-grid">
          <div><dt>1.0 踩进窄弧带的分身</dt><dd>${ch1.hits_fs1} / ${ch1.total_demo} 个 (21.9%)</dd></div>
          <div><dt>2.0 主动拉回后命中的分身</dt><dd>${ch1.hits_fs2} / ${ch1.total_demo} 个 (100.0%!)</dd></div>
          <div><dt>1.0 白跑一趟的废票比例</dt><dd>78.1%（复制后迅速单一化）</dd></div>
          <div><dt>2.0 关键改进</dt><dd>让当拍老路标读数参与修正车位</dd></div>
        </dl>
      </div>`;

    const answered = state.answer !== null;
    html += `
      <section class="panel-block">
        <p class="panel-label">第一性原理判断</p>
        <p class="prompt">在什么样的真实硬件或算力条件下，上一课“只听里程计盲目试走”的毛病最突出，最需要升级到 FastSLAM 2.0？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.answer === "perfect_odo" ? "is-wrong" : ""}" type="button" data-action="ch1-answer" data-value="perfect_odo">轮子里程计准得一毫米不差，而激光传感器模糊不清的时候</button>
          <button class="choice ${answered ? "is-correct" : ""}" type="button" data-action="ch1-answer" data-value="peaked_sensor">轮式里程计容易打滑偏航（试走圈很宽），而激光/视觉传感器很准（合格带极窄），或设备算力只够开很少几个分身时</button>
        </div>
      </section>`;

    if (!answered) {
      html += `<div class="hint-row"><button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button></div>`;
    } else {
      const msg =
        "现实里的扫地机、仓库小车恰恰就是“糙轮子（地面打滑偏转）+ 准激光（厘米级测距）”！先看一眼读数把分身拉进窄带，让 5 个分身就能干成以前上百个分身的活！";
      if (state.answer === "peaked_sensor") {
        html += state.helpUsed
          ? callout("neutral", `<strong>宽试走遇上窄靶带正是 2.0 的主战场。</strong>${msg}`)
          : callout("correct", `<strong>一语中的！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>反啦！如果轮子本身极准，蒙眼走也在靶心里；恰恰是“轮子糙、激光准”时盲撒才会大面积踩空！</strong>${msg}`);
      }
      html += deepDiveHtml(
        "再深入一点：用概率符号怎么写“提议分布”的升级？",
        "文献把生成候选分身位置的分布叫<strong>提议分布（Proposal Distribution）</strong>。FastSLAM 1.0 只用里程计 <code>P(x_t | x_{t-1}, u_t)</code>；FastSLAM 2.0 改成 <code>P(x_t | x_{1:t-1}, u_{1:t}, z_{1:t})</code>，把当拍读数 <code>z_t</code> 也放进条件里（对应源码新增的 <code>proposal_sampling</code> 函数）。"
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

    const ch2 = DATA.chapter2_jacobians;
    const mode = ch2.perturb_modes[state.modeIdx] || ch2.perturb_modes[2];

    setScene({
      kicker: "几何换算杠杆 · 8-6-10 标准直角三角形",
      title: "车往东、往北、原地左转时，离路标的距离与相对夹角各自怎么变？",
      caption: "右侧绿色高亮列对应当前选中的车体动作。",
      legend: [
        { swatch: "swatch-grey", label: "原车位 (6, 3, 35°)" },
        { swatch: "swatch-lm-est", label: "微动后车位与新视线" },
        { swatch: "swatch-rfid", label: "路标 (14, 9) · 相距 10m" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock("依次点开“① 东移 +1m”“② 北移 +1m”“③ 左转 +15°”，核对车动一寸时读数的变化率，以及它和“路标动一寸”为什么刚好反号。");

    const btnLabels = [
      { idx: 0, t: "① 车向东 +1m", s: "第 1 列 [-0.80, +0.06]" },
      { idx: 1, t: "② 车向北 +1m", s: "第 2 列 [-0.60, -0.08]" },
      { idx: 2, t: "③ 原地左转 +15°", s: "第 3 列 [0.00, -1.00]" },
    ];
    html += `
      <div class="preset-tabs three">
        ${btnLabels
          .map(
            (b) => `
          <button class="preset-tab ${state.modeIdx === b.idx ? "is-active" : ""}" type="button" data-action="ch2-mode" data-idx="${b.idx}">
            <span class="preset-tab-title">${b.t}</span>
            <span class="preset-tab-sub">${b.s}</span>
          </button>`
          )
          .join("")}
      </div>

      <div class="inspect-card">
        <p class="inspect-title">${mode.title} · 读数变化核对</p>
        <p style="margin:0 0 8px;font-size:12.5px;color:var(--ink-2);">${mode.desc.replace(" (Hv[0,2]=0)", "").replace(" (Hv[1,2]=-1)", "")}</p>
        <dl class="inspect-grid">
          <div><dt>初始距离 / 相对车头夹角</dt><dd>${ch2.dist_d.toFixed(1)} m / ${ch2.bearing_deg.toFixed(2)}°</dd></div>
          <div><dt>线性预测变化 [距离差, 方向差]</dt><dd>[${mode.dr >= 0 ? "+" : ""}${mode.dr.toFixed(2)} m, ${mode.db_deg >= 0 ? "+" : ""}${mode.db_deg.toFixed(2)}°]</dd></div>
        </dl>
      </div>`;

    const answered = state.answer !== null;
    html += `
      <section class="panel-block">
        <p class="panel-label">相对运动对称判断</p>
        <p class="prompt">看右侧上下两张变化率表：为什么“车动一寸”的前两列 <code>[[-0.80, -0.60], [+0.06, -0.08]]</code> 刚好等于“路标动一寸” <code>[[+0.80, +0.60], [-0.06, +0.08]]</code> 的相反数？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.answer === "coincidence" ? "is-wrong" : ""}" type="button" data-action="ch2-answer" data-value="coincidence">只是 (6, 3) 这个特殊坐标的数字巧合，换个地方就不反号了</button>
          <button class="choice ${answered ? "is-correct" : ""}" type="button" data-action="ch2-answer" data-value="rel_symmetry">因为传感器测的是相对位移 (路标坐标 − 车坐标)：路标不动而车往东走 1 米，与车不动而路标往西退 1 米，看到的距离和角度变化完全一模一样！</button>
        </div>
      </section>`;

    if (!answered) {
      html += `<div class="hint-row"><button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button></div>`;
    } else {
      const msg =
        "有趣的是，上一课源码的 <code>compute_jacobians</code> 其实早就顺手把这张 <code>2×3</code> 车位变化率表 <code>Hv</code> 算出来了，只是 1.0 不改车位一直没用；本课正好唤醒它，把读数偏差反向翻译成车位与车头的修正动作！";
      if (state.answer === "rel_symmetry") {
        html += state.helpUsed
          ? callout("neutral", `<strong>相对几何决定了车位变化率与路标变化率严格反号。</strong>${msg}`)
          : callout("correct", `<strong>一目了然！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>在任何位置都恒成立！因为相对向量只取决于 (路标 − 车)！</strong>${msg}`);
      }
      html += deepDiveHtml(
        "再深入一点：对应源码中的 Hv 与 Hf 偏导公式",
        "设 <code>dx = m_x - x, dy = m_y - y, d = √(dx²+dy²)</code>，则路标雅可比 <code>Hf = [[dx/d, dy/d], [-dy/d², dx/d²]]</code>，车位雅可比 <code>Hv = [[-dx/d, -dy/d, 0], [dy/d², -dx/d², -1]]</code>。在 <code>8-6-10</code> 三角形里 <code>dx=8, dy=6, d=10</code>，连三角函数都不用查就能口算出全部 10 个数字！"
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

    const ch3 = DATA.chapter3_fusion;
    setScene({
      kicker: "单个分身车位合成 · 把握度拔河实算",
      title: "里程计试走原位 (差 2.06m) + 老锚点读数 → 一拍拉回至 0.78m 并掰正车头！",
      caption: "灰虚线椭圆是分身试走后的原范围，绿实线椭圆是合并老锚点读数后的新范围。",
      legend: [
        { swatch: "swatch-grey", label: "试走原位与原范围" },
        { swatch: "swatch-ell", label: "老锚点读数允许弧带" },
        { swatch: "swatch-lm-est", label: "拉回后新位姿与新范围" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock("开关“锚点观测约束弧带”与“按把握度拉回结果”，看清两份带误差的线索怎样折中合成更准的新车位。");

    html += `
      <div class="toggle-row">
        <button class="toggle-pill ${state.showSensor ? "is-active" : ""}" type="button" data-action="ch3-toggle" data-key="showSensor">
          ${state.showSensor ? "✓ 锚点观测约束弧带" : "锚点观测约束弧带"}
        </button>
        <button class="toggle-pill ${state.showFused ? "is-active" : ""}" type="button" data-action="ch3-toggle" data-key="showFused">
          ${state.showFused ? "✓ 按把握度拉回结果" : "按把握度拉回结果"}
        </button>
      </div>

      <div class="inspect-card">
        <p class="inspect-title">单个分身拉回前后实算对比</p>
        <dl class="inspect-grid">
          <div><dt>试走原位误差 / 车头偏差</dt><dd>${ch3.prior_err.toFixed(3)} m / ${ch3.prior_yaw_err_deg.toFixed(1)}°</dd></div>
          <div><dt>拉回后误差 / 车头偏差</dt><dd>${ch3.post_err.toFixed(3)} m (-62%) / +${ch3.post_yaw_err_deg.toFixed(1)}°</dd></div>
          <div><dt>主动拉近距离 / 转正角度</dt><dd>${ch3.pull_dist.toFixed(3)} m / +${ch3.pull_dyaw_deg.toFixed(1)}°</dd></div>
          <div><dt>沿视线方向半轴收窄</dt><dd>${ch3.prior_ell.b.toFixed(2)} m → ${ch3.post_ell.b.toFixed(2)} m</dd></div>
        </dl>
      </div>`;

    const answered = state.answer !== null;
    html += `
      <section class="panel-block">
        <p class="panel-label">把握度合成直觉</p>
        <p class="prompt">把“原车位的把握度”和“老锚点读数的把握度”直接相加后，新位置和新范围遵循什么规律？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.answer === "wider" ? "is-wrong" : ""}" type="button" data-action="ch3-answer" data-value="wider">多看一条线索反而更糊涂，不确定椭圆越变越大</button>
          <button class="choice ${answered ? "is-correct" : ""}" type="button" data-action="ch3-answer" data-value="precision_add">两份独立证据合并时“总把握度 = 原把握度 + 读数把握度”：新椭圆一定比原先更紧，且新中心自动偏向把握度更大（范围更窄）的那一方！</button>
        </div>
      </section>`;

    if (!answered) {
      html += `<div class="hint-row"><button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button></div>`;
    } else {
      const msg =
        "不需要等重采样淘汰，仅仅看了一眼老锚点 <code>LM#0</code>，这一个漂远的分身自己就把位置误差砍掉了 <strong>62%</strong>，还顺手把歪掉 <code>-16°</code> 的车头扶正到了只差 <code>+1.5°</code>！";
      if (state.answer === "precision_add") {
        html += state.helpUsed
          ? callout("neutral", `<strong>把握度相加让范围收紧、中心滑向更准的一方。</strong>${msg}`)
          : callout("correct", `<strong>清清楚楚！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>正数的把握度越加越大，倒回来后的误差范围只会收缩变紧！</strong>${msg}`);
      }
      html += deepDiveHtml(
        "再深入一点：对应源码 proposal_sampling 的两行矩阵式",
        "源码第 210–211 行写作：<code>P_new = inv(Hv.T @ inv(Sf) @ Hv + inv(P))</code> 与 <code>x_new = x + P_new @ Hv.T @ inv(Sf) @ dz</code>。其中 <code>inv(P)</code> 是原车位把握度矩阵，<code>Hv.T @ inv(Sf) @ Hv</code> 是通过变化率杠杆折算到车位上的观测把握度矩阵；由矩阵求逆引理（Woodbury 恒等式），它与一次标准的 <code>3×3</code> 扩展卡尔曼更新严格等价。"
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
    const { ctx, width, height } = DRAW.prepareCanvas(dom.sceneCanvas);
    DRAW.drawChapter4(ctx, { x: 0, y: 0, w: width, h: height }, state);

    const ch4 = DATA.chapter4_hit_test;
    const revealed = state.pickedId !== null;
    const cA = ch4.candidates[0];
    const cB = ch4.candidates[1];
    const cC = ch4.candidates[2];
    const cD = ch4.candidates[3];

    setScene({
      kicker: "谁拉得动、谁拉不动 · 画布直接点选",
      title: "点击四角候选分身 P_A ~ P_D：谁会被中心路标拉出最远一步？",
      caption: "圆圈大小代表分身自己的不确定范围；P_B 的橙色虚线表示所看路标自己还很模糊。",
      legend: [
        { swatch: "swatch-rfid", label: "中心被看路标 (10, 4)" },
        { swatch: "swatch-ell", label: "分身自身不确定范围" },
        { swatch: "swatch-lm-est", label: "拉回移动箭头" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock("先对照下方 4 个分身各自的处境，再直接在画布上点击 P_A、P_B、P_C 或 P_D 预测谁被拉得最远。");

    const condDesc = {
      P_A: "自己极固执(范围0.04) · 老路标很准(0.15) · 差 -1.65m",
      P_B: "自己愿听劝(范围1.50) · 路标极模糊(14.0) · 差 -1.65m",
      P_C: "自己愿听劝(范围1.50) · 老路标很准(0.15) · 差 -1.65m",
      P_D: "自己愿听劝(范围1.50) · 老路标很准(0.15) · 差 -0.05m",
    };

    html += `
      <div class="inspect-card">
        <p class="inspect-title">四角候选分身当前处境公开表</p>
        <dl class="inspect-grid">
          ${ch4.candidates
            .map(
              (c) => `
            <div>
              <dt>${c.id}</dt>
              <dd>${condDesc[c.id]}${revealed ? ` → <strong>拉动 ${c.pull_m.toFixed(2)}m</strong>` : ""}</dd>
            </div>`
            )
            .join("")}
        </dl>
      </div>

      <div class="choice-row">
        ${ch4.candidates
          .map((c) => {
            let cls = "choice";
            if (revealed) {
              if (c.id === ch4.best_id) cls += " is-correct";
              else if (c.id === state.pickedId) cls += " is-wrong";
            }
            return `<button class="${cls}" type="button" data-action="ch4-pick" data-id="${c.id}">选 ${c.id}</button>`;
          })
          .join("")}
      </div>`;

    if (!revealed) {
      html += `<div class="hint-row"><button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button></div>`;
    } else {
      const msg =
        `<code>P_C</code> 自己范围宽（愿听劝）且看的是定得很准的老锚点，一拍被大步拉动 <strong>${cC.pull_m.toFixed(2)} m</strong>！反观 <code>P_A</code> 自己范围已极窄（过度笃定）只动了 <code>${cA.pull_m.toFixed(2)} m</code>；<code>P_B</code> 看的是刚记下还很模糊的路标（证据太软）只动了 <code>${cB.pull_m.toFixed(2)} m</code>；<code>P_D</code> 读数本来就对得上，只需微调 <code>${cD.pull_m.toFixed(2)} m</code>！`;

      if (state.pickedId === ch4.best_id) {
        html += state.helpUsed
          ? callout("neutral", `<strong>自己愿听劝 + 老锚点极准 + 偏差明显 = 最强牵引。</strong>${msg}`)
          : callout("correct", `<strong>判断精准！</strong>${msg}`);
      } else if (state.pickedId === "P_A") {
        html += callout("wrong", `<strong>看 P_A 外面的灰圈极小：它对自己原来的位置太笃定，拉不动！</strong><br>${msg}`);
      } else if (state.pickedId === "P_B") {
        html += callout("wrong", `<strong>P_B 看的那颗路标自己还晃得厉害（方差 14.0），模糊路标没资格猛拽车体！</strong><br>${msg}`);
      } else {
        html += callout("wrong", `<strong>P_D 预期读数与实测只差 5 厘米，已经站对了，不用大步挪！</strong><br>${msg}`);
      }

      html += checkHtml(index, state);
    }

    html += hintHtml(index, state);
    html += footerHtml(index);
    dom.coachContent.innerHTML = html;
  }

  /* ---------- Chapter 5 ---------- */

  function renderChapter5(index, state) {
    dom.canvasWrap.classList.remove("is-tall");
    dom.sceneCanvas.style.cursor = "default";
    const { ctx, width, height } = DRAW.prepareCanvas(dom.sceneCanvas);
    DRAW.drawChapter5(ctx, { x: 0, y: 0, w: width, h: height }, state);

    const ch5 = DATA.chapter5_pipeline;
    const st = ch5.stages[state.stageKey] || ch5.stages.proposal;

    setScene({
      kicker: "单拍五步完整接力 · 18 个分身同步追踪",
      title: "对比 1.0 原地灰点与 2.0 主动收拢青点：按分复制前已完成“车图双修”！",
      caption: "绿色小十字是 18 本私人小账本里记下的 LM#1 位置。",
      legend: [
        { swatch: "swatch-true", label: "真实车位 (9.25, 6.10)" },
        { swatch: "swatch-grey", label: "1.0 未拉回的原位灰点" },
        { swatch: "swatch-fs2", label: "2.0 主动拉回后的分身" },
        { swatch: "swatch-lm-est", label: "各分身的 LM#1 账本 ×" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock("按顺序点开一拍内的五个步骤，重点观察第 ④ 步怎样在按分复制之前就把整团分身拉向真实车位。");

    const steps = [
      { key: "predict", t: "① 分身试走", s: "散布 0.76m" },
      { key: "weight", t: "② 读数打分", s: "有效数 8.9" },
      { key: "lm_update", t: "③ 修 2×2 路标", s: "车位仍未动" },
      { key: "proposal", t: "④ 主动拉车位 ★", s: "散布缩至 0.52m!" },
      { key: "resample", t: "⑤ 按分复制", s: "散布锁至 0.41m" },
    ];

    const stageNames = {
      predict: "① 分身试走",
      weight: "② 读数打分",
      lm_update: "③ 修 2×2 路标",
      proposal: "④ 主动拉车位",
      resample: "⑤ 按分复制",
    };

    html += `
      <div class="preset-tabs five">
        ${steps
          .map(
            (s) => `
          <button class="preset-tab ${state.stageKey === s.key ? "is-active" : ""}" type="button" data-action="ch5-stage" data-stage="${s.key}">
            <span class="preset-tab-title">${s.t}</span>
            <span class="preset-tab-sub">${s.s}</span>
          </button>`
          )
          .join("")}
      </div>`;

    if (state.stageKey === "proposal" || state.stageKey === "resample") {
      html += `
        <div class="toggle-row">
          <button class="toggle-pill ${state.showFs1Ghost ? "is-active" : ""}" type="button" data-action="ch5-ghost">
            ${state.showFs1Ghost ? "✓ 叠加 1.0 未拉回的灰点对照" : "叠加 1.0 未拉回的灰点对照"}
          </button>
        </div>`;
    }

    html += `
      <div class="inspect-card">
        <p class="inspect-title">当前步骤（${stageNames[state.stageKey]}）18 分身群体指标</p>
        <dl class="inspect-grid">
          <div><dt>分身群中心位置误差</dt><dd>${st.pose_err.toFixed(3)} m</dd></div>
          <div><dt>分身群空间散布半径</dt><dd>${st.spread.toFixed(3)} m</dd></div>
          <div><dt>LM#1 小账本平均误差</dt><dd>${st.lm_err.toFixed(3)} m</dd></div>
          <div><dt>有效分身数</dt><dd>${st.n_eff ? st.n_eff.toFixed(2) : "18.00"} / 18</dd></div>
        </dl>
      </div>`;

    const answered = state.answer !== null;
    html += `
      <section class="panel-block">
        <p class="panel-label">新老路标边界判断</p>
        <p class="prompt">第一次见到一颗从未见过的陌生新路标时，只能把它登记进 <code>2×2</code> 小账本，<strong>只有再次见到已知老路标时才能执行第 ④ 步拉回分身车位</strong>。为什么新路标不能用来拉车？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.answer === "too_slow" ? "is-wrong" : ""}" type="button" data-action="ch5-answer" data-value="too_slow">只是为了省一点算力，其实新路标也能把车拉回真值</button>
          <button class="choice ${answered ? "is-correct" : ""}" type="button" data-action="ch5-answer" data-value="zero_innov">因为首次见到陌生路标时，账本里还没有它的旧坐标！它的初始位置就是拿当前分身车位现算出来的，预期与实测偏差恒等于 0，没有任何外部锚点能拉动车！</button>
        </div>
      </section>`;

    if (!answered) {
      html += `<div class="hint-row"><button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button></div>`;
    } else {
      const msg =
        "“自己揪着自己的头发没法离开地面”！只有重逢账本里已经有旧记录的老路标，预期与实测的反差才携带真正的纠偏拉力。";
      if (state.answer === "zero_innov") {
        html += state.helpUsed
          ? callout("neutral", `<strong>只有已知老路标才产生非零读数反差。</strong>${msg}`)
          : callout("correct", `<strong>一针见血！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>新路标初值完全由当前车位反推，偏差恒为 0，根本没法拉！</strong>${msg}`);
      }

      html += deepDiveHtml(
        "再深入一点：仓库 fast_slam2.py 与 Montemerlo 原论文的两处实现约定对照",
        "① 仓库在 <code>update_with_observation</code> 中依次执行 <code>compute_weight → update_landmark → proposal_sampling</code>（先用原位打分并收紧路标，再用刚收紧的路标牵引分身车位）；② 仓库中 <code>self.P</code> 从单位阵 <code>I_3</code> 起步跨拍累加观测精度，使前中期分身获得强劲牵引、后期 <code>P</code> 变小回归运动步；原论文标准形式则在每拍预测步把先验重置为单步运动噪声协方差，并按目标/提议比值计算权重。"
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
        <p class="eyebrow">规则卡 · FastSLAM 1.0 → 2.0 进阶收束</p>
        <h2 id="summary-title">FastSLAM 2.0 的四句话</h2>
        <ol class="summary-list">
          <li><strong>先看读数再落脚：</strong>面对“轮子糙 + 传感器准”或少分身预算，不再让分身蒙眼傻站等淘汰，而是用当拍老路标读数主动拉回分身。</li>
          <li><strong>距离拉近、角度转头：</strong>利用“车动一寸、读数变多少”的几何杠杆，距离差沿视线拉远近，相对方向差原地掰正车头。</li>
          <li><strong>按把握度比例折中：</strong>把分身原把握度与老路标读数把握度直接相加——只有自己愿听劝且老锚点够准时才大步拉回，陌生新路标不拉车。</li>
          <li><strong>少分身利器与下一站：</strong>只用 <code>5</code> 个分身即可将误差砍掉 60.4%；若要回溯修直整条长程历史弯路，下一站进入稀疏全轨迹优化 <strong>Graph-SLAM</strong>。</li>
        </ol>
        <p class="next-lesson">
          <strong>衔接与下一步：</strong><br>
          • 回看概念桥：<a class="inline-link" href="../precision-proposal/index.html">第 11.5 课：把握度相加与观测牵引</a> · 姊妹前课：<a class="inline-link" href="../fastslam1/index.html" data-external="true">第 11 课：FastSLAM 1.0</a><br>
          • 直接下一步：先走 <a class="inline-link" href="../spring-graph/index.html">第 12.5 课：橡皮筋网络、钉死起点与局部稀疏</a>，再进 <a class="inline-link" href="../graph-slam/index.html" data-external="true">第 13 课：图优化 SLAM (Graph-Based SLAM)</a>（保留全部历史脚印，让重逢观测把整条旧轨迹一次性绷直）<br>
          • 全局总览：返回 <a class="inline-link" href="../index.html">20 门算法学习地图</a>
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

    const pairs = DATA.chapter6_head_to_head.pairs;
    const revealed = state.prediction !== null;
    const curPair = pairs.find((p) => p.key === state.pairKey) || pairs[0];

    setScene({
      kicker: "苹果对苹果正面对决 · 同一组 50 秒读数 FastSLAM 1.0 vs 2.0",
      title: "只开 5 个分身误差直降 60.4% · 换上高精传感器误差直降 65.3%！",
      caption: "橙线为 FastSLAM 1.0，青绿粗线为 FastSLAM 2.0，蓝虚线为真实圆弧。",
      legend: [
        { swatch: "swatch-true", label: "真实圆弧" },
        { swatch: "swatch-fs1", label: "FastSLAM 1.0 轨迹/误差" },
        { swatch: "swatch-fs2", label: "FastSLAM 2.0 轨迹/误差" },
        { swatch: "swatch-lm-est", label: "2.0 估计路标 ×" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock("先预测只给 5 个分身时 1.0 与 2.0 的表现差异，再切换四组同台实验看清 2.0 最擅长的战场。");

    if (!revealed) {
      html += `
        <section class="panel-block">
          <p class="panel-label">先预测再揭示</p>
          <p class="prompt">在同一组 50 秒持续偏航的里程计数据上，如果把分身数从 100 个极限砍到只剩 <code>5</code> 个，FastSLAM 1.0 与 2.0 会跑出什么结果？</p>
          <div class="choice-row stacked">
            <button class="choice" type="button" data-action="ch6-predict" data-value="both_fail">5 个分身实在太少，1.0 和 2.0 都会偏出 5 米开外彻底跟丢</button>
            <button class="choice" type="button" data-action="ch6-predict" data-value="fs2_wins">1.0 因稀疏盲撒严重走样（误差 1.55m），而 2.0 靠当拍读数主动拉回每个宝贵分身，仅凭 5 个分身就能把误差压低 60% 咬住真实圆弧！</button>
          </div>
        </section>
        <div class="hint-row">
          <button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button>
        </div>`;
    } else {
      const msg =
        "实测揭晓：只开 <code>5</code> 个分身时，FastSLAM 2.0 把全程误差从 <code>1.551 m</code> 压低 <strong>60.4%</strong> 至 <strong>0.614 m</strong>；换上高精度传感器（<code>0.25×Q</code>）时更从 <code>0.580 m</code> 压低 <strong>65.3%</strong> 至 <strong>0.201 m</strong>！而当分身充足（<code>100</code> 个）且传感器容忍带很宽时，两者双双稳健收敛在 <code>~0.36 m</code>。";
      if (state.prediction === "fs2_wins") {
        html += state.helpUsed
          ? callout("neutral", `<strong>观测主动牵引让极少分身发挥出十倍效率。</strong>${msg}`)
          : callout("correct", `<strong>预判完全命中！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>看看画布上的青绿粗线：FastSLAM 2.0 仅靠 5 个分身就稳稳锁住了整圈圆弧（误差 0.614m）！</strong>${msg}`);
      }

      html += `
        <div class="preset-tabs">
          ${pairs
            .map(
              (p) => `
            <button class="preset-tab ${state.pairKey === p.key ? "is-active" : ""}" type="button" data-action="ch6-pair" data-key="${p.key}">
              <span class="preset-tab-title">${p.title.replace("颗粒子", "个分身").replace("粒子", "分身")}</span>
              <span class="preset-tab-sub">${p.sub}</span>
            </button>`
            )
            .join("")}
        </div>

        <div class="inspect-card">
          <p class="inspect-title">${curPair.title.replace("颗粒子", "个分身").replace("粒子", "分身")} · 同台成绩单</p>
          <dl class="inspect-grid">
            <div><dt>FastSLAM 1.0 全程误差</dt><dd>${curPair.fs1_rmse.toFixed(3)} m</dd></div>
            <div><dt>FastSLAM 2.0 全程误差</dt><dd>${curPair.fs2_rmse.toFixed(3)} m (${curPair.gain_pct > 0 ? `-${curPair.gain_pct}%` : "持平"})</dd></div>
            <div><dt>1.0 最大路标偏差</dt><dd>${curPair.fs1_max_lm_err.toFixed(3)} m</dd></div>
            <div><dt>2.0 最大路标偏差</dt><dd>${curPair.fs2_max_lm_err.toFixed(3)} m</dd></div>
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
      const target = btn.dataset.action === "mode-overview" ? "overview" : "lesson";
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
        if (idx === 0) state.answer = "peaked_sensor";
        else if (idx === 1) state.answer = "rel_symmetry";
        else if (idx === 2) state.answer = "precision_add";
        else if (idx === 3) state.pickedId = DATA.chapter4_hit_test.best_id;
        else if (idx === 4) state.answer = "zero_innov";
        else if (idx === 5) state.prediction = "fs2_wins";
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
      case "ch1-mode":
        state.mode = el.dataset.mode;
        renderLesson();
        break;
      case "ch1-arrows":
        state.showPullArrows = !state.showPullArrows;
        renderLesson();
        break;
      case "ch1-answer":
        state.helpUsed = false;
        state.answer = el.dataset.value;
        renderLesson();
        break;

      // Chapter 2
      case "ch2-mode":
        state.modeIdx = Number(el.dataset.idx);
        renderLesson();
        break;
      case "ch2-answer":
        state.helpUsed = false;
        state.answer = el.dataset.value;
        renderLesson();
        break;

      // Chapter 3
      case "ch3-toggle": {
        const k = el.dataset.key;
        state[k] = !state[k];
        renderLesson();
        break;
      }
      case "ch3-answer":
        state.helpUsed = false;
        state.answer = el.dataset.value;
        renderLesson();
        break;

      // Chapter 4
      case "ch4-pick":
        state.helpUsed = false;
        state.pickedId = el.dataset.id;
        renderLesson();
        break;

      // Chapter 5
      case "ch5-stage":
        state.stageKey = el.dataset.stage;
        renderLesson();
        break;
      case "ch5-ghost":
        state.showFs1Ghost = !state.showFs1Ghost;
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
      case "ch6-pair":
        state.pairKey = el.dataset.key;
        renderLesson();
        break;
      default:
        break;
    }
  });

  // Direct canvas hit-testing in Chapter 4
  dom.sceneCanvas.addEventListener("mousemove", (ev) => {
    if (appState.mode !== "lesson" || appState.chapterIndex !== 3) {
      dom.sceneCanvas.style.cursor = "default";
      return;
    }
    const rect = dom.sceneCanvas.getBoundingClientRect();
    const hit = DRAW.hitTestChapter4(ev.clientX - rect.left, ev.clientY - rect.top);
    dom.sceneCanvas.style.cursor = hit ? "pointer" : "default";
  });

  dom.sceneCanvas.addEventListener("click", (ev) => {
    if (appState.mode !== "lesson" || appState.chapterIndex !== 3) return;
    const rect = dom.sceneCanvas.getBoundingClientRect();
    const hit = DRAW.hitTestChapter4(ev.clientX - rect.left, ev.clientY - rect.top);
    if (hit) {
      const st = appState.chapters[3];
      st.helpUsed = false;
      st.pickedId = hit;
      renderLesson();
    }
  });

  window.addEventListener("resize", () => render());

  renderStaticLists();
  render();
})();
