/* Interactive 6-chapter guided lesson state machine for LQR Steering Control.
 * Strictly stateless across reloads (no browser storage writes; reload returns to Overview).
 */
(() => {
  "use strict";

  const DATA = window.LQR_STEER_WIREFRAME;
  const DRAW = window.LQR_DRAW;

  const RULE_STEPS = [
    "找最近点：量出偏多远、车头歪多少",
    "前后相减：补齐横移快慢与转头快慢阻尼",
    "倒推账本：按实时车速算出四把打舵比例",
    "双剑合璧：弯道预打角 + 偏差微调（再限幅）",
  ];

  const CH2_NEUTRAL_META = {
    Cand_A: { name: "路线 A", style: "微幅慢转" },
    Cand_B: { name: "路线 B", style: "平顺切回" },
    Cand_C: { name: "路线 C", style: "大幅急扑" },
    Cand_D: { name: "路线 D", style: "穿线摆动" },
  };

  const CHAPTERS = [
    {
      title: "加装速度阻尼：四把尺子防画龙",
      short: "为什么光看偏了多远不够，还要把横移快慢和转头快慢装进来？",
      question:
        "前几课只看“离中心线偏多远”和“车头歪多少”两个量；为什么本课要扩成四把尺子，把“横移快慢”和“转头快慢”也一起算进来？",
      hint: "对比姿态 ①（偏左且继续往路外飞）与姿态 ②（偏左但正高速扑回中心线）：两车离中心线都是 +0.75 m，方向盘该往同一边打吗？",
      check: {
        prompt:
          "观察画布右上方的单拍预测表：为什么方向盘转角只直接填在最后一行（第 4 行：转头快慢），而前 3 行全是 0？",
        options: [
          "因为前 3 行漏填了数字",
          "因为拧方向盘在当拍首先改变“车头旋转快慢”（第 4 行），随后像多米诺骨牌一样，隔拍依次传给车头角度（第 3 行）、横移快慢（第 2 行）与横向位置（第 1 行）",
          "因为拧方向盘永远改变不了车辆的横向位置",
        ],
        answer: 1,
        explanation:
          "这就是汽车转向的三步传递链：方向盘先让车头转起来（第 4 行），转出夹角后才产生侧向滑移速度（第 2 行），侧向速度再一步步积累成横向位置改变（第 1 行）！",
      },
    },
    {
      title: "画布点选：平方总账单选哪条路",
      short: "既不想赖在路外、又不想猛拧方向盘，怎样用平方总账单挑冠军？",
      question:
        "小车起步偏在直道左侧 +1.15 m 处，画布给出了路线 A ~ D 四种回线走法——对照下方线索卡并直接点击画布轨迹，预测哪条路线的“偏离平方 + 变化率平方 + 打舵平方”总账单最低？",
      hint: "一直赖在路外会让“位置平方和”居高不下；猛拧俯冲或穿线摆动又会让“变化快慢平方和”暴涨——找那条峰值打角适中、平顺回线且末拍贴零的轨迹！",
      check: {
        prompt:
          "制定总账单时，为什么要把每一拍的偏离量和打舵角都先“平方”再加起来，而不是直接把带正负号的偏差加在一起？",
        options: [
          "平方后偏左（+1m）与偏右（-1m）全变正数绝不抵消作弊，且对大偏离成倍重罚、对微小残差温和宽容，求谷底时刚好能一步解出按比例打舵的简洁公式",
          "因为平方之后总扣分能变成负数",
          "只是为了让算式看起来更复杂",
        ],
        answer: 0,
        explanation:
          "平方记账一举三得：① 杜绝左右摇摆正负相消；② 偏 3 米罚 9 分、偏 0.1 米只罚 0.01 分，优先消灭大出界；③ 碗形二次曲线求最低点正好变成简单的线性方程！",
      },
    },
    {
      title: "倒推未来账本与半径 1 收缩圈",
      short: "不用撒几百个点试跑，怎样从终点倒推 41 轮算出稳态比例并确认不发散？",
      question:
        "不用像上一课 DWA 那样撒几百条线试跑，控制器是怎样从最后一步往前倒推，仅用 41 轮就锁死四把打舵比例的？为什么右图圆点收进“半径 1 绿圈”就保证绝不失控？",
      hint: "每过一拍，剩余偏差都会乘一次缩放倍数；想一想每拍乘 0.90、乘 1.00 和乘 1.20，连乘几十拍后分别会怎样。",
      check: {
        prompt:
          "切到“② 切换实时车速”看第一项：当车辆在起点刚通电、车速为 0.00 m/s（原地静止）时，这套倒推算法算出的打舵比例是多少？",
        options: [
          "触发除以零报错崩溃",
          "因为账本分母里垫着正数打舵劳累费 R = 1.0，车速为 0 时安全算出 K = [0, 0, 0, 0]（静止时绝不原地乱拧方向盘，起步加速后自动平顺唤醒）",
          "直接把方向盘打死到最大 45°",
        ],
        answer: 1,
        explanation:
          "手工写“除以车速”公式最怕停车除零崩溃；而平方总账单里因为有打舵代价 R 托底，0 速时求逆完全正常，自动输出 0° 静默待命！",
      },
    },
    {
      title: "弯道预打角挑大梁 + 偏差微调",
      short: "既然自动算出的反馈比例已经是最优了，为什么急弯上删掉预打角会甩出赛道？",
      question:
        "既然四把尺子的反馈比例已经是精算出来的最优解了，为什么过弯时还要额外加上一项“按道路弯曲度算出的预打角”？如果删掉它会闯什么祸？",
      hint: "假设小车此刻分毫不差压在半径仅 0.57m 的发卡急左弯中心线上（四个偏差全等于 0），只认偏差的纯反馈会打出多少度方向盘？",
      check: {
        prompt:
          "已知车身前后轴距为 0.5 m，脚下弯道弯曲度为 +0.20 m⁻¹（即左弯半径 5.0 m），且此刻小车零偏差贴在弯心（四个偏差全为 0）。此时预打角、偏差反馈与总转角各是多少？",
        options: [
          "预打角 0°，偏差反馈 0°，总转角 0°",
          "预打角约 +5.71°，偏差反馈 0°，总转角约 +5.71°（零偏差时全靠弯道预打角稳稳扶住过弯方向！）",
          "预打角 -5.71°，偏差反馈 +5.71°，总转角 0°",
        ],
        answer: 1,
        explanation:
          "这就是双搭档分工的精妙之处：弯道预打角根据已知道路弯曲程度提前打好 +5.71°，小车根本不需要靠“先甩出弯外攒冤枉偏差”来换取转弯角！",
      },
    },
    {
      title: "42.5m 多弯赛道五幕闭环实跑",
      short: "在 7 路点平滑多弯赛道上，弯道预打角与偏差反馈怎样一唱一和跑完全程？",
      question:
        "在完整的 42.5m 多弯平滑赛道上，每隔 0.1 秒的一拍里，“找最近点 → 前后相减算快慢 → 按车速倒推比例 → 预打角加反馈”是如何默契配合的？",
      hint: "点选“③ 发卡急弯峰值 (t=10.7s)”并对照底部波形图：琥珀色预打角担了多少度，蓝色反馈又只补了多少度？",
      check: {
        prompt:
          "在每 0.1 秒循环一次的主程序里，为什么要专门把“上一拍的横向偏差和车头歪角”存下来带进下一拍？",
        options: [
          "只是为了顺便打印日志",
          "因为投影到最近路点只能直接量出当拍“偏多远”和“歪多少”，必须减去上一拍旧值再除以 0.1 秒，才能算出“横移快慢”和“转头快慢”两把阻尼尺子",
          "为了修改平滑赛道的弯曲形状",
        ],
        answer: 1,
        explanation:
          "不需要昂贵的侧向测速仪！只要拿“这一拍误差 − 上一拍误差”除以步长 0.1 秒，就能零成本补齐防画龙最关键的两项速度阻尼。",
      },
    },
    {
      title: "罚分天平调性格与高速打满死区",
      short: "调大偏离罚分或打舵罚分怎样改变车脾气？为什么 25km/h 冲急弯会脱轨？",
      question:
        "把“在乎压线”权重调大 40 倍，或把“心疼方向盘”调大 500 倍各会练出什么驾驶脾气？如果把车速从 10 km/h 猛提到 25 km/h 冲向发卡急弯，为什么连 LQR 也会甩出赛道？",
      hint: "想一想：LQR 看的是脚下正下方那一个点，还是前方五米外的急弯？它算账时知不知道方向盘打到 ±45° 就拧不动了？",
      check: {
        prompt:
          "对比本课 LQR 与下一课登场的工业主力控制器 MPC（模型预测控制），标准 LQR 缺少哪两样关键本领，才会在第 ④ 组高速急弯实验中冲出赛道？",
        options: [
          "LQR 算不了四个变量的加减法",
          "标准 LQR ① 只盯脚下当前点、没有往前看几步的急弯预瞄（不会提前入弯或联动减速），且 ② 算账时不知道方向盘有 ±45° 硬上限（事后一刀切限幅破坏了最优平衡）",
          "LQR 在直路上也没法把车拉回中心线",
        ],
        answer: 1,
        explanation:
          "把本课的“平方总账单”搬进“往前看 N 步的滚动预测窗”，再把“转角上限、打舵快慢上限、油门刹车联动”一起写进硬规矩里求解——就是下一课的 MPC！",
      },
    },
  ];

  function createInitialChapterStates() {
    return [
      { caseIdx: 0, answer: null, helpUsed: false, hintOpen: false, checkChoice: null, checkRevealed: false },
      { pickedId: null, helpUsed: false, hintOpen: false, checkChoice: null, checkRevealed: false },
      { subView: "iter", iterIdx: 41, speedIdx: 2, answer: null, helpUsed: false, hintOpen: false, checkChoice: null, checkRevealed: false },
      { prediction: null, modeKey: "both", helpUsed: false, hintOpen: false, checkChoice: null, checkRevealed: false },
      { snapIdx: 2, answer: null, helpUsed: false, hintOpen: false, checkChoice: null, checkRevealed: false },
      { prediction: null, caseKey: "high_speed", helpUsed: false, hintOpen: false, checkChoice: null, checkRevealed: false },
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
    return [1, 2, 2, 3, 3, 3][chapterIdx] ?? 0;
  }

  function renderRuleRail(activeIdx) {
    dom.ruleRail.innerHTML =
      `<span class="rule-rail-title">LQR 四步节拍</span>` +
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
      feedback = callout(
        "neutral",
        `<strong>核心解释：</strong>${check.explanation}`
      );
    } else if (answered) {
      feedback = isCorrect
        ? callout("correct", `<strong>回答正确！</strong>${check.explanation}`)
        : callout(
            "wrong",
            "<strong>再想一想：</strong>对照左侧画布中的小表结构或实验曲线重试一次，也可点“先看解释”。"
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

    const ch1 = DATA.chapter1_state;
    const cur = ch1.cases[state.caseIdx] || ch1.cases[0];
    const cleanTitle = cur.title.split(" (")[0];

    setScene({
      kicker: "弹簧拉力 + 液压速度阻尼 · 四把尺子协同纠偏",
      title: `${cleanTitle} → 合成反馈打角 ${cur.fb_deg > 0 ? "+" : ""}${cur.fb_deg.toFixed(2)}°（${cur.fb_deg < 0 ? "向右救车" : "提前向左收舵防画龙！"}）`,
      caption: "约定：车偏在路线左侧记正，车头逆时针朝左偏记正；负转角代表向右拧方向盘。",
      legend: [
        { swatch: "swatch-ref", label: "参考中心线" },
        { swatch: "swatch-best", label: "横向偏离与车身" },
        { swatch: "swatch-fb", label: "向右纠偏力矩 (-)" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock(
      "切换四种典型车姿，对比右下角四把尺子的打舵力矩方向，看清“变化快慢”如何充当防过冲的阻尼刹车。"
    );

    html += `
      <div class="preset-tabs">
        ${ch1.cases
          .map(
            (c, i) => `
          <button class="preset-tab ${c.id === "large_angle" ? "is-warn" : ""} ${state.caseIdx === i ? "is-active" : ""}" type="button" data-action="ch1-case" data-idx="${i}">
            <span class="preset-tab-title">${c.title.split(" (")[0]}</span>
            <span class="preset-tab-sub">${c.badge} · 打角 ${c.fb_deg > 0 ? "+" : ""}${c.fb_deg.toFixed(1)}°</span>
          </button>`
          )
          .join("")}
      </div>

      <div class="inspect-card">
        <p class="inspect-title">${cleanTitle} 四把尺子读数</p>
        <dl class="inspect-grid">
          <div><dt>偏多远 / 横移快慢</dt><dd>${cur.e >= 0 ? "+" : ""}${cur.e.toFixed(2)} m / ${cur.e_dot >= 0 ? "+" : ""}${cur.e_dot.toFixed(2)} m/s</dd></div>
          <div><dt>车头歪角 / 转头快慢</dt><dd>${cur.th_e_deg >= 0 ? "+" : ""}${cur.th_e_deg}° / ${cur.th_e_dot_deg >= 0 ? "+" : ""}${cur.th_e_dot_deg}°/s</dd></div>
          <div><dt>直线近似 vs 真实横移率</dt><dd>${cur.edot_lin.toFixed(3)} vs ${cur.edot_true.toFixed(3)} m/s</dd></div>
          <div><dt>合成反馈打角</dt><dd><strong>${cur.fb_deg > 0 ? "+" : ""}${cur.fb_deg.toFixed(2)}°</strong></dd></div>
        </dl>
      </div>`;

    html += `
      <section class="panel-block">
        <p class="panel-label">对比姿态 ① 与姿态 ② 判断</p>
        <p class="prompt">两辆车离中心线的横向距离一模一样（都在左侧 <code>+0.75 m</code>），为什么姿态 ① 重手向右拧 <code>-16.59°</code>，而姿态 ② 反倒<strong>向左收方向盘 <code>+3.61°</code></strong>？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.answer === "damping" ? "is-correct" : ""}" type="button" data-action="ch1-answer" data-value="damping">因为姿态 ② 车头已经朝右扎（-13.5°）且正以 -0.65 m/s 快速扑向中心线；“快慢尺”和“歪角尺”提前反向踩阻尼刹车，防止冲穿中心线画龙！</button>
          <button class="choice ${state.answer === "bug" ? "is-wrong" : ""}" type="button" data-action="ch1-answer" data-value="bug">因为程序正负号写反了，偏在左边就应该一律往右猛拧到底</button>
        </div>
      </section>`;

    if (state.answer === null) {
      html += `
        <div class="hint-row">
          <button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button>
        </div>`;
    } else {
      const msg =
        "就像带液压闭门器的大门：偏离距离像弹簧往回拉，而横移快慢、车头角与转头快慢像液压阻尼器——当车身已经在高速扑向中心线时，必须提前反向收平车头，才能丝滑贴在线上而不冲过头！";
      if (state.answer === "damping") {
        html += state.helpUsed
          ? callout("neutral", `<strong>速度与角度项提供了防止冲过中心线的超前阻尼。</strong>${msg}`)
          : callout("correct", `<strong>非常敏锐！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>如果姿态 ② 还继续往右猛拧，半秒后就会以更大角度一头扎穿到马路右边去！</strong>${msg}`);
      }

      html += deepDiveHtml(
        "再深入一点：源码线性化矩阵 A(v), B(v) 与第 4 课 Stanley 正负号对照",
        "对应 <code>lqr_steer_control.py</code> 第 108–126 行：在偏角不大时用 <code>sin(&theta;_e) &approx; &theta;_e</code>、<code>tan(&delta;) &approx; &delta;</code> 写成 <code>x_{t+1} = A(v)x_t + B(v)&delta;_t</code>（姿态 ④ 展示了 <code>42&deg;</code> 大偏角下近似偏高 <code>9.5%</code> 的适用边界）。另请注意：第 4 课 Stanley 把偏右记为正，而本课采用标准右手系（偏左 <code>e &gt; 0</code>、逆时针偏左 <code>th_e = yaw - cyaw &gt; 0</code>），配合负反馈 <code>fb = -K·x</code> 后物理打舵左右完全一致。"
      );
      html += checkHtml(index, state);
    }

    html += hintHtml(index, state);
    html += footerHtml(index, state);
    dom.coachContent.innerHTML = html;
  }

  /* ---------- Chapter 2 ---------- */

  function renderChapter2(index, state) {
    dom.canvasWrap.classList.add("is-tall");
    const { ctx, width, height } = DRAW.prepareCanvas(dom.sceneCanvas);
    DRAW.drawChapter2(ctx, { x: 0, y: 0, w: width, h: height }, state);

    const ch2 = DATA.chapter2_hit_test;
    const picked = ch2.candidates.find((c) => c.id === state.pickedId) || null;
    const best = ch2.candidates.find((c) => c.id === ch2.best_id);

    setScene({
      kicker: "平方总账单实战 · 偏离平方 + 变化快慢平方 + 歪角平方 + 打舵平方",
      title: picked
        ? `已揭晓：${CH2_NEUTRAL_META[picked.id].name} 总账单 ${picked.j_total.toFixed(2)}（最低冠军为路线 B：${best.j_total.toFixed(2)} ★）`
        : "直接点击画布上的路线 A ~ 路线 D，预测谁的 78 拍累计平方总账单最低！",
      caption: "四条路线均从偏左 +1.15m 出发走完 78 拍（7.8 秒），按统一的默认权重天平结账。",
      legend: [
        { swatch: "swatch-ff", label: "路线 A 微幅慢转" },
        { swatch: "swatch-best", label: "路线 B 平顺切回" },
        { swatch: "swatch-fb", label: "路线 C 大幅急扑" },
        { swatch: "swatch-ref", label: "路线 D 穿线摆动" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock(
      "先核对四条路线的峰值打角与半程偏差/过冲线索，再在画布或按钮上选出平方总扣分最少的一条。"
    );

    html += `
      <div class="inspect-card">
        <p class="inspect-title">点选前已知线索（均从偏左 +1.15m 起步实跑 78 拍）</p>
        <dl class="inspect-grid">
          ${ch2.candidates
            .map((c) => {
              const meta = CH2_NEUTRAL_META[c.id];
              const midE = c.trace[Math.floor(c.trace.length / 2)][1];
              const minY = Math.min(...c.trace.map((p) => p[1]));
              const trailClue =
                minY < -0.1
                  ? `过冲至 ${minY.toFixed(2)}m`
                  : `半程偏 +${Math.abs(midE).toFixed(2)}m`;
              return `
                <div>
                  <dt>${meta.name}（${meta.style}）</dt>
                  <dd>峰值打角 <strong>${c.max_steer_deg.toFixed(1)}°</strong> · ${trailClue}</dd>
                </div>`;
            })
            .join("")}
        </dl>
      </div>

      <section class="panel-block">
        <p class="panel-label">直接点击画布轨迹或下方按钮选择</p>
        <div class="choice-row">
          ${ch2.candidates
            .map((c) => {
              const meta = CH2_NEUTRAL_META[c.id];
              let cls = "choice";
              if (picked) {
                if (c.id === ch2.best_id) cls += " is-correct";
                else if (c.id === state.pickedId) cls += " is-wrong";
              }
              const btnText = picked
                ? `<strong>${c.label.split(" · ")[0]}</strong> · ${c.label.split(" · ")[1]}`
                : `<strong>${meta.name}</strong> · ${meta.style}（峰值 ${c.max_steer_deg.toFixed(1)}°）`;
              return `<button class="${cls}" type="button" data-action="ch2-pick" data-id="${c.id}">${btnText}</button>`;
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
      const detail = `对照下方彩色堆叠账单：<strong>路线 B（LQR 算出的均衡解）</strong>以适中峰值打角 <code>9.7°</code> 拿到全场最低总账单 <strong><code>${best.j_total.toFixed(2)}</code></strong>！路线 A 虽然几乎不费方向盘（打舵费仅 <code>${ch2.candidates[0].j_u}</code>），但前半程迟迟悬在路外（半程仍偏 <code>+0.30m</code>，位置平方费高达 <code>${ch2.candidates[0].j_e}</code> → 总分 <code>${ch2.candidates[0].j_total}</code>）；路线 C 猛拧 <code>26.0°</code> 急扑让变化快慢罚分飙至 <code>${ch2.candidates[2].j_rates}</code>（总分 <code>${ch2.candidates[2].j_total}</code>）；路线 D 缺少阻尼冲穿中心线至 <code>-0.70m</code> 反复画龙，高达 <code>${ch2.candidates[3].j_total}</code>！`;

      if (picked.id === ch2.best_id) {
        html += state.helpUsed
          ? callout("neutral", `<strong>揭晓最低账单：路线 B 总扣分最低（22.48）。</strong>${detail}`)
          : callout("correct", `<strong>一击命中！</strong>${detail}`);
      } else {
        html += callout(
          "wrong",
          `<strong>你选的 ${CH2_NEUTRAL_META[picked.id].name} 总扣分为 ${picked.j_total.toFixed(2)}，高于路线 B 的 ${best.j_total.toFixed(2)}！</strong>${detail}`
        );
      }

      html += `
        <div class="inspect-card">
          <p class="inspect-title">${picked.label} 四笔平方分项账单</p>
          <dl class="inspect-grid">
            <div><dt>位置偏离平方和</dt><dd>${picked.j_e.toFixed(3)}</dd></div>
            <div><dt>变化快慢阻尼平方和</dt><dd>${picked.j_rates.toFixed(3)}</dd></div>
            <div><dt>车头歪角 + 打舵平方和</dt><dd>${picked.j_the.toFixed(3)} + ${picked.j_u.toFixed(3)}</dd></div>
            <div><dt>总账单 / 峰值打角</dt><dd><strong>${picked.j_total.toFixed(3)}</strong> (${picked.max_steer_deg.toFixed(1)}°)</dd></div>
          </dl>
        </div>`;

      html += deepDiveHtml(
        "再深入一点：源码二次型目标函数 J = Σ(x_tᵀ Q x_t + u_tᵀ R u_t)",
        "在仓库默认设置 <code>Q = np.eye(4)</code>、<code>R = np.eye(1)</code> 下，单拍扣分展开就是四把尺子的平方加前轮转角（弧度）的平方：<code>e² + ė² + &theta;_e² + &theta;&#775;_e² + &delta;²</code>。调大 <code>Q</code> 的某一项就更严惩对应误差，调大 <code>R</code> 就更心疼拧方向盘。"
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

    const ch3 = DATA.chapter3_dare;
    const iterChoices = [0, 1, 2, 3, 10, 41];

    setScene({
      kicker: "从终点往前倒推总账本 · 41 轮锁定打舵比例 + 半径 1 安全收缩圈",
      title:
        state.subView === "speed"
          ? `${ch3.speed_presets[state.speedIdx].label} → 随车速自动换挡调整打舵比例`
          : `往前倒推第 ${state.iterIdx} 轮 → 每拍误差缩放倍数全部收进半径 1 绿圈内`,
      caption: "不管方向盘时两个红叉卡在圈边 1.0 原地飘移；装上最优反馈后圆点全部收进绿圈。",
      legend: [
        { swatch: "swatch-pole-open", label: "不管方向盘 (卡在圈边 1.0)" },
        { swatch: "swatch-pole-closed", label: "装上反馈后 (收进圈内 <1)" },
        { swatch: "swatch-best", label: "半径 = 1 安全收缩圈" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock(
      "先点选倒推轮次（第 0 → 41 轮）看位置打舵比例怎样在第 3 轮苏醒并稳定，再切换车速查看自动换挡与右侧收缩圈。"
    );

    html += `
      <div class="toggle-row">
        <button class="toggle-pill ${state.subView === "iter" ? "is-active" : ""}" type="button" data-action="ch3-view" data-view="iter">① 观察倒推账本收敛 (0→41 轮)</button>
        <button class="toggle-pill ${state.subView === "speed" ? "is-active" : ""}" type="button" data-action="ch3-view" data-view="speed">② 切换实时车速看自动换挡</button>
      </div>`;

    if (state.subView === "iter") {
      html += `
        <div class="toggle-row">
          ${iterChoices
            .map(
              (it) => `
            <button class="toggle-pill ${state.iterIdx === it ? "is-active" : ""}" type="button" data-action="ch3-iter" data-iter="${it}">
              倒推 ${it} 轮${it === 3 ? " (位置比例苏醒!)" : it === 41 ? " (稳态定格)" : ""}
            </button>`
            )
            .join("")}
        </div>`;
    } else {
      html += `
        <div class="preset-tabs">
          ${ch3.speed_presets
            .map(
              (sp, i) => `
            <button class="preset-tab ${state.speedIdx === i ? "is-active" : ""}" type="button" data-action="ch3-speed" data-idx="${i}">
              <span class="preset-tab-title">${sp.label.split(" (")[0]}</span>
              <span class="preset-tab-sub">位置比例 ${sp.K[0].toFixed(3)} · 车头比例 ${sp.K[2].toFixed(3)}</span>
            </button>`
            )
            .join("")}
        </div>`;
    }

    html += `
      <section class="panel-block">
        <p class="panel-label">观察右图“半径 = 1 收缩圈”并判断</p>
        <p class="prompt">每走一拍，剩余误差都会乘一次系统的“特征缩放倍数”。为什么右侧圆点<strong>全部落在半径为 1 的绿色圆圈内部（大小严格小于 1）</strong>时，就能打包票误差一定会归零？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.answer === "unit_disk" ? "is-correct" : ""}" type="button" data-action="ch3-answer" data-value="unit_disk">因为连乘 k 拍之后误差变成“倍数^k”：只有倍数大小严格小于 1（如 0.905），连乘几十次才会像打九折再打九折一样指数级缩到 0；大于 1 就会越滚越大失控！</button>
          <button class="choice ${state.answer === "outside" ? "is-wrong" : ""}" type="button" data-action="ch3-answer" data-value="outside">倍数越大代表纠偏越有力，应该落在半径 1 圆圈外面才好</button>
        </div>
      </section>`;

    if (state.answer === null) {
      html += `
        <div class="hint-row">
          <button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button>
        </div>`;
    } else {
      const msg =
        "在默认巡航车速 <code>2.78 m/s</code> 下，不管方向盘时有两个倍数卡在 <code>1.0</code>（偏了永远不会自己回来）；经 41 轮倒推算出四把比例 <code>[0.1468, 0.0147, 0.6406, 0.0600]</code> 后，最大缩放倍数降为 <code>0.905 &lt; 1</code>，稳稳收进绿圈！点选上方“倒推 1, 2, 3 轮”还能印证第一章的多米诺骨牌链：因为拧方向盘要隔 3 拍才传到横向位置，所以位置比例直到第 3 轮才从 0 苏醒！";
      if (state.answer === "unit_disk") {
        html += state.helpUsed
          ? callout("neutral", `<strong>每拍缩放倍数严格小于 1 是离散控制渐近稳定的铁律。</strong>${msg}`)
          : callout("correct", `<strong>完全正确！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>如果每拍放大 1.2 倍，仅走 20 拍（2 秒）偏差就会暴涨 1.2²⁰ ≈ 38 倍冲下路基！必须严格小于 1！</strong>${msg}`);
      }

      html += deepDiveHtml(
        "再深入一点：源码 solve_DARE / dlqr 与高速自动降比例",
        "对应仓库第 59–89 行：倒推稳态账本在控制理论中叫<strong>离散代数黎卡提方程（DARE）</strong> <code>X = AᵀXA - AᵀXB(R+BᵀXB)⁻¹BᵀXA + Q</code>，收敛后一步算出最优增益矩阵 <code>K = (BᵀXB + R)⁻¹(BᵀXA)</code>，右侧绿圈里的圆点则是闭环矩阵 <code>A - B·K</code> 的复特征值。切到“② 切换实时车速”还能看到：当车速从 <code>1.2 m/s</code> 升到 <code>6.0 m/s</code> 时，<code>dlqr</code> 自动把位置比例从 <code>0.346</code> 调轻到 <code>0.059</code>，无需人工写分段调参表！"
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

    const ch4 = DATA.chapter4_ff_fb;
    const revealed = state.prediction !== null;
    const curMode = ch4.modes.find((m) => m.key === state.modeKey) || ch4.modes[0];

    setScene({
      kicker: "过弯黄金双搭档 · 弯道几何预打角 + 最优偏差反馈",
      title: revealed
        ? `${curMode.title.split(" (")[0]} → 全程最大横向偏离 ${curMode.max_abs_e.toFixed(2)} m`
        : "42.5m 赛道发卡急左弯（转弯半径仅 0.57m）：删掉弯道预打角，只靠偏差反馈能贴住弯心吗？",
      caption: "右上卡片展示前后轮距与弯道半径的几何三角形，右下对比全程横向偏离曲线。",
      legend: [
        { swatch: "swatch-ref", label: "平滑参考赛道" },
        { swatch: "swatch-best", label: "预打角 + 反馈双搭档" },
        { swatch: "swatch-warn", label: "仅靠偏差反馈 (无预打角)" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock(
      "先预测纯偏差反馈在急发卡弯上的表现，再切换对比“双搭档”“仅反馈”与“仅预打角”三条实跑轨迹。"
    );

    html += `
      <section class="panel-block">
        <p class="panel-label">先预测再揭示</p>
        <p class="prompt">右上角发卡急弯半径仅 <code>0.566 m</code>，几何上前轮必须左转 <strong><code>+41.4°</code></strong> 才能沿着圆弧拐弯。如果删掉弯道预打角、只保留“有偏差才打舵”的反馈，会发生什么？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.prediction === "zero_err" ? "is-wrong" : ""}" type="button" data-action="ch4-predict" data-value="zero_err">照样能保持 0 偏差分毫不差贴着弯心拐过去</button>
          <button class="choice ${state.prediction === "curve_lag" ? "is-correct" : ""}" type="button" data-action="ch4-predict" data-value="curve_lag">必然大幅甩出弯外！因为偏差为 0 时纯反馈只输出 0° 直冲，车子必须先甩出弯道攒出老大一截冤枉偏差，才能向反馈“讨来”转弯角！</button>
        </div>
      </section>`;

    if (!revealed) {
      html += `
        <div class="hint-row">
          <button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button>
        </div>`;
    } else {
      const msg =
        "实跑揭晓：删掉预打角后（切换看 ② 仅反馈），小车在发卡弯因缺少 <code>+41.4°</code> 提前转角直接往外甩出 <strong><code>2.62 m</code></strong> 脱轨漏弯！反过来如果删掉反馈只留闭眼预打角（③ 仅开环前馈），起步夹角与每拍微小误差无人修补，一路歪出 <code>20.98 m</code>——<strong>预打角扛下已知弯道大头，反馈抹平未知偏差微差，缺谁都不行！</strong>";
      if (state.prediction === "curve_lag") {
        html += state.helpUsed
          ? callout("neutral", `<strong>纯偏差反馈在弯道上天生存在“不偏不打舵”的稳态滞后。</strong>${msg}`)
          : callout("correct", `<strong>一针见血！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>想一想：如果四个偏差全等于 0，那按比例乘出来也是 0°，方向盘纹丝不动怎么拐过半径半米的急弯呢？</strong>${msg}`);
      }

      html += `
        <div class="preset-tabs">
          ${ch4.modes
            .map(
              (m) => `
            <button class="preset-tab ${m.reached ? "" : "is-warn"} ${state.modeKey === m.key ? "is-active" : ""}" type="button" data-action="ch4-mode" data-key="${m.key}">
              <span class="preset-tab-title">${m.title.split(" (")[0]}</span>
              <span class="preset-tab-sub">${m.sub}</span>
            </button>`
            )
            .join("")}
        </div>`;

      html += deepDiveHtml(
        "再深入一点：阿克曼几何过弯公式 ff = atan2(L · k, 1)",
        "看右上角几何直角三角形：后轮轴心到弯道圆心的距离为转弯半径 <code>R = 1 / k</code>（<code>k</code> 为样条曲率），前后轮轴距为 <code>L = 0.5 m</code>，故前轮稳态转角满足 <code>tan(ff) = L / R = L · k</code>，源码第 127 行直接写为 <code>ff = math.atan2(L * k, 1)</code>，最后第 130 行合成 <code>delta = ff + fb</code>。"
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
      kicker: "五幕闭环全流程实跑 · 42.5m 七路点平滑赛道 (17.7s 完赛)",
      title: `${snap.label}：车速 ${snap.v.toFixed(2)}m/s · 横向偏差 ${(snap.x_vec[0] * 100).toFixed(1)}cm`,
      caption: "下方同步绘制弯道预打角（琥珀线）、偏差反馈（蓝线）与合成总转角（青虚线）波形。",
      legend: [
        { swatch: "swatch-ff", label: "弯道预打角 (前馈)" },
        { swatch: "swatch-fb", label: "最优阻尼反馈" },
        { swatch: "swatch-best", label: "LQR 闭环实走轨迹" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock(
      "推进 5 个关键赛段快照，对照上方车身姿态与下方双分量曲线，看清直道、缓弯与急发卡弯里的主次接力。"
    );

    html += `
      <div class="preset-tabs five">
        ${ch5.snapshots
          .map(
            (s, i) => `
          <button class="preset-tab ${state.snapIdx === i ? "is-active" : ""}" type="button" data-action="ch5-snap" data-idx="${i}">
            <span class="preset-tab-title">${s.label}</span>
            <span class="preset-tab-sub">t=${s.t.toFixed(1)}s · 总打角 ${s.delta_deg > 0 ? "+" : ""}${s.delta_deg.toFixed(1)}°</span>
          </button>`
          )
          .join("")}
      </div>

      <div class="inspect-card">
        <p class="inspect-title">${snap.label} (第 ${snap.step} 拍 / 共 ${ch5.total_steps} 拍)</p>
        <dl class="inspect-grid">
          <div><dt>脚下弯曲度 / 实时车速</dt><dd>${snap.curv >= 0 ? "+" : ""}${snap.curv.toFixed(3)} m⁻¹ / ${snap.v.toFixed(2)} m/s</dd></div>
          <div><dt>预打角 + 偏差反馈</dt><dd>${snap.ff_deg >= 0 ? "+" : ""}${snap.ff_deg.toFixed(1)}° + (${snap.fb_deg >= 0 ? "+" : ""}${snap.fb_deg.toFixed(1)}°)</dd></div>
          <div><dt>偏多远 / 横移快慢</dt><dd>${snap.x_vec[0].toFixed(3)}m / ${snap.x_vec[1].toFixed(2)}m/s</dd></div>
          <div><dt>车头歪角 / 转头快慢</dt><dd>${snap.x_vec[2].toFixed(1)}° / ${snap.x_vec[3].toFixed(1)}°/s</dd></div>
        </dl>
      </div>`;

    html += `
      <section class="panel-block">
        <p class="panel-label">读图判断</p>
        <p class="prompt">点击 <code>③ 发卡急弯峰值 (t=10.7s)</code> 看底部波形：在正常巡航过弯段（<code>4s ~ 17s</code>），为什么琥珀色<strong>弯道预打角</strong>一路挑起了高达 <code>+40.1°</code> 的大梁，而蓝色<strong>偏差反馈</strong>只需轻轻补 <code>-1.5°</code>？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.answer === "division_of_labor" ? "is-correct" : ""}" type="button" data-action="ch5-answer" data-value="division_of_labor">因为平滑样条赛道提前备好了每一处的精准弯曲度，预打角主动抵消了 96% 的过弯几何需求；反馈只需修补小角度近似和每拍步长带来的厘米级微差，自然轻松自如！</button>
          <button class="choice ${state.answer === "fb_broken" ? "is-wrong" : ""}" type="button" data-action="ch5-answer" data-value="fb_broken">因为进弯之后反馈模块罢工关机了，打舵比例变成了 0</button>
        </div>
      </section>`;

    if (state.answer === null) {
      html += `
        <div class="hint-row">
          <button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button>
        </div>`;
    } else {
      const msg =
        "再切回 <code>① 起步对准入弯 (t=0.2s)</code> 看一眼：刚出发时车头朝东（<code>0°</code>）而赛道切线朝右下（<code>-28.6°</code>），此时反馈挺身而出猛打 <code>-25.5°</code> 迅速把车头掰上正轨；一旦汇入赛道，预打角接管弯道大轮廓、反馈守住厘米级精度，42.5 米全程平均偏差仅 <strong><code>11.1 cm</code></strong>！";
      if (state.answer === "division_of_labor") {
        html += state.helpUsed
          ? callout("neutral", `<strong>已知道路弯曲交给预打角，未知实时偏差交给最优反馈。</strong>${msg}`)
          : callout("correct", `<strong>透彻！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>反馈比例一直在线站岗！蓝线之所以接近 0°，恰恰证明车身已经被牢牢按在赛道中心几厘米以内啦！</strong>${msg}`);
      }

      html += deepDiveHtml(
        "再深入一点：源码 closed_loop_prediction + CubicSpline2D 协作流水线",
        "仓库主程序先用 <code>cubic_spline_planner.calc_spline_course</code> 把 7 个离散路点拟合成位置、切线角、曲率处处连续的三次样条曲线；随后每 <code>0.1 s</code> 调 <code>calc_nearest_index</code> 找后轴最近点，跑 <code>lqr_steering_control</code> 给出前轮转角，并用简单比例速度控制 <code>Kp * (target - v)</code> 保持 <code>10 km/h</code> 巡航直至进入终点 <code>0.3 m</code> 圈内。"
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
        <p class="eyebrow">路径跟踪控制演进 · 本课收束规则卡</p>
        <h2 id="summary-title">LQR 最优转向控制的四句话</h2>
        <ol class="summary-list">
          <li><strong>四尺合体装阻尼：</strong>同时盯住偏多远、横移快慢、车头歪角、转头快慢，快到中心线前提前反向收舵，根治左右画龙。</li>
          <li><strong>平方总账倒推解：</strong>用偏离罚分与打舵劳累分列平方总账单，从终点倒推几十轮自动锁定最佳比例，每拍误差乘小于 1 的倍数稳稳归零。</li>
          <li><strong>预打扛弯·反馈修偏：</strong>按车长与弯道弯曲度提前给预打角消除外甩滞后，让最优反馈专心抹平厘米级扰动。</li>
          <li><strong>看清短视与死区边界：</strong>标准 LQR 看不见前方急弯、算账时也不认 <code>±45°</code> 机械死区——补上“未来多步视野 + 显式硬上限”，就升级为下一课 <strong>MPC</strong>！</li>
        </ol>

        <table class="compare-table" aria-label="路径跟踪四代算法对比">
          <thead>
            <tr><th>控制器</th><th>看什么线索</th><th>怎么定参数</th><th>能力天花板</th></tr>
          </thead>
          <tbody>
            <tr><td><strong>Pure Pursuit</strong></td><td>后轴瞄前方圆弧靶点</td><td>手工试凑前视距离</td><td>看太远切弯角，看太近画龙</td></tr>
            <tr><td><strong>Stanley</strong></td><td>前轴偏离 + 车头歪角</td><td>手工试凑单个增益</td><td>缺变化快慢阻尼，增益大易抖振</td></tr>
            <tr><td><strong>LQR（本课）</strong></td><td>四把阻尼尺 + 脚下弯曲度</td><td>平方总账倒推自动求出</td><td>无前方急弯预瞄，无显式转角硬上限</td></tr>
            <tr><td><strong><a class="inline-link" href="../mpc-speed-steer/index.html" data-external="true">MPC（第 17 课）</a></strong></td><td>未来多步参考路线珠串</td><td>带硬上限滚动在线求解</td><td>提前减速预转弯，计算量高于 LQR</td></tr>
          </tbody>
        </table>

        <p class="next-lesson">
          <strong>衔接与下一步：</strong><br>
          • 回看概念桥：<a class="inline-link" href="../optimal-feedback/index.html">第 15.5 课：阻尼刹车、平方总账与前馈扛弯</a> · 局部避障对照：<a class="inline-link" href="../dwa/index.html" data-external="true">第 15 课：DWA 动态窗口法</a><br>
          • 下一站先走概念桥：<a class="inline-link" href="../horizon-constraints/index.html">第 16.5 课：前瞻珠串、切线截距与硬围栏</a> → 再进 <a class="inline-link" href="../mpc-speed-steer/index.html" data-external="true">第 17 课：MPC 模型预测速度与转向控制 →</a>（看带未来 5 步远光灯与硬围栏的控制器，怎样在同一道 25km/h 发卡弯把 6.76m 脱轨压回 22.1cm 稳稳完赛！）<br>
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

    const ch6 = DATA.chapter6_experiments;
    const revealed = state.prediction !== null;
    const cur = ch6.cases.find((c) => c.key === state.caseKey) || ch6.cases[3];

    setScene({
      kicker: "罚分天平性格整定与高速能力边界 · 通向第 17 课 MPC",
      title: revealed
        ? `${cur.title.split(" (")[0]} → ${cur.reached ? `平均偏差 ${(cur.rmse_e * 100).toFixed(1)}cm` : `顶死 ±45° 限幅 ${cur.sat_count} 拍冲出赛道！`}`
        : "带入弯偏离 (-1.25m, -18°) 实测：罚分天平怎样改变车脾气？高速冲急弯为何脱轨？",
      caption: "下方波形展示前轮实际转角与 ±45° 机械打满红虚线的触碰情况。",
      legend: [
        { swatch: "swatch-best", label: "默认均衡基线" },
        { swatch: "swatch-fb", label: "当前实验轨迹" },
        { swatch: "swatch-warn", label: "25km/h 打满脱轨轨迹" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock(
      "先预测 25 km/h 高速冲入发卡急弯时标准 LQR 的命运，再切换四组受控实验，打通迈向第 17 课 MPC 的逻辑。"
    );

    html += `
      <section class="panel-block">
        <p class="panel-label">先预测再揭示</p>
        <p class="prompt">发卡急弯处光靠弯道预打角就要占去 <code>+41.4°</code>（紧贴 <code>±45°</code> 机械死区！）。如果把巡航车速从 <code>10 km/h</code> 猛提到 <code>25 km/h</code>，而标准 LQR 仍只看车轮正下方那一点、算账时也不考虑方向盘死区，会发生什么？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.prediction === "auto_brake" ? "is-wrong" : ""}" type="button" data-action="ch6-predict" data-value="auto_brake">LQR 会提前 5 米预见到前方有急弯，主动把车速降下来并留出转角余量</button>
          <button class="choice ${state.prediction === "saturate_blowout" ? "is-correct" : ""}" type="button" data-action="ch6-predict" data-value="saturate_blowout">入弯前看脚下还是缓路，毫无减速或预转准备；一头扎进急弯后方向盘连续顶死 ±45° 机械死区，因转弯半径不够被惯性甩出赛道！</button>
        </div>
      </section>`;

    if (!revealed) {
      html += `
        <div class="hint-row">
          <button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button>
        </div>`;
    } else {
      const msg =
        "实跑揭晓：在 <code>25 km/h</code> 高速下（④ 高速过急弯边界），前轮连续 <strong><code>32 拍</code></strong> 死死顶在 <code>+45°</code> 机械上限上拧不动了，直接甩出赛道 <strong><code>6.76 m</code></strong>！再切换 ①②③ 看罚分天平的威力：重罚偏离（<code>Q_e=40, R=0.05</code>）把汇入时间从 <code>3.0 s</code> 砍半到 <strong><code>1.4 s</code></strong>，代价是方向盘累计来回摆动暴增 7 倍；而心疼方向盘（<code>R=500</code>）全程零打满、手感如丝般柔顺，只是回线更慢、平均偏差升至 <code>35.4 cm</code>。";
      if (state.prediction === "saturate_blowout") {
        html += state.helpUsed
          ? callout("neutral", `<strong>只看脚下一点且无视机械死区，在高速急弯下必然触发限幅失稳。</strong>${msg}`)
          : callout("correct", `<strong>判断神准！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>标准 LQR 只读正下方最近点，根本没开远光灯往前看！冲进急弯顶死 ±45° 死区后当场甩飞 6.76m！</strong>${msg}`);
      }

      html += `
        <div class="preset-tabs">
          ${ch6.cases
            .map(
              (c) => `
            <button class="preset-tab ${c.reached ? "" : "is-warn"} ${state.caseKey === c.key ? "is-active" : ""}" type="button" data-action="ch6-case" data-key="${c.key}">
              <span class="preset-tab-title">${c.title.split(" (")[0]}</span>
              <span class="preset-tab-sub">${c.sub}</span>
            </button>`
            )
            .join("")}
        </div>

        <div class="inspect-card">
          <p class="inspect-title">${cur.title} 实跑成绩单</p>
          <dl class="inspect-grid">
            <div><dt>完赛状态 / 汇入用时</dt><dd><strong>${cur.reached ? "✓ 顺利完赛" : "✗ 急弯甩出赛道"}</strong> / ${cur.settle_t !== null ? `${cur.settle_t}s` : "—"}</dd></div>
            <div><dt>全程平均偏差 / 最大偏离</dt><dd>${(cur.rmse_e * 100).toFixed(1)} cm / ${cur.max_abs_e.toFixed(2)} m</dd></div>
            <div><dt>打舵耗能 / 累计摆幅</dt><dd>${cur.steer_energy.toFixed(3)} / ${cur.steer_tv.toFixed(1)} rad</dd></div>
            <div><dt>顶死 ±45° 死区拍数</dt><dd>${cur.sat_count} 拍</dd></div>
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
        if (idx === 0) state.answer = "damping";
        else if (idx === 1) state.pickedId = DATA.chapter2_hit_test.best_id;
        else if (idx === 2) state.answer = "unit_disk";
        else if (idx === 3) state.prediction = "curve_lag";
        else if (idx === 4) state.answer = "division_of_labor";
        else if (idx === 5) state.prediction = "saturate_blowout";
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
      case "ch1-case":
        state.caseIdx = Number(el.dataset.idx);
        renderLesson();
        break;
      case "ch1-answer":
        state.helpUsed = false;
        state.answer = el.dataset.value;
        renderLesson();
        break;

      // Chapter 2
      case "ch2-pick":
        state.helpUsed = false;
        state.pickedId = el.dataset.id;
        renderLesson();
        break;

      // Chapter 3
      case "ch3-view":
        state.subView = el.dataset.view;
        renderLesson();
        break;
      case "ch3-iter":
        state.iterIdx = Number(el.dataset.iter);
        renderLesson();
        break;
      case "ch3-speed":
        state.speedIdx = Number(el.dataset.idx);
        renderLesson();
        break;
      case "ch3-answer":
        state.helpUsed = false;
        state.answer = el.dataset.value;
        renderLesson();
        break;

      // Chapter 4
      case "ch4-predict":
        state.helpUsed = false;
        state.prediction = el.dataset.value;
        renderLesson();
        break;
      case "ch4-mode":
        state.modeKey = el.dataset.key;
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

  // Direct canvas hit-testing in Chapter 2
  dom.sceneCanvas.addEventListener("mousemove", (ev) => {
    if (appState.mode !== "lesson" || appState.chapterIndex !== 1) {
      dom.sceneCanvas.style.cursor = "default";
      return;
    }
    const rect = dom.sceneCanvas.getBoundingClientRect();
    const hit = DRAW.hitTestChapter2(
      ev.clientX - rect.left,
      ev.clientY - rect.top
    );
    dom.sceneCanvas.style.cursor = hit ? "pointer" : "default";
  });

  dom.sceneCanvas.addEventListener("click", (ev) => {
    if (appState.mode !== "lesson" || appState.chapterIndex !== 1) return;
    const rect = dom.sceneCanvas.getBoundingClientRect();
    const hit = DRAW.hitTestChapter2(
      ev.clientX - rect.left,
      ev.clientY - rect.top
    );
    if (hit) {
      const st = appState.chapters[1];
      st.helpUsed = false;
      st.pickedId = hit;
      renderLesson();
    }
  });

  window.addEventListener("resize", () => render());

  renderStaticLists();
  render();
})();
