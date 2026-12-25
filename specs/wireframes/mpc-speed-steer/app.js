/* Interactive 6-chapter guided lesson state machine for MPC Speed & Steering Control.
 * Strictly stateless across reloads (zero localStorage / sessionStorage writes).
 */
(() => {
  "use strict";

  const DATA = window.MPC_SPEED_STEER_WIREFRAME;
  const DRAW = window.MPC_DRAW;

  const RULE_STEPS = [
    "提取 T=5 前瞻窗 xref",
    "前滚 xbar 做仿射展开 (+C)",
    "解硬约束凸 QP (叠 3 轮)",
    "仅执行首拍 [a₀, δ₀] 滚动热启",
  ];

  const CHAPTERS = [
    {
      title: "未来 T=5 参考珠串与航向解卷绕",
      short: "怎样给控制器装上未来望远镜？为什么要先做 smooth_yaw？",
      question:
        "LQR 只看脚下那一个最近点；MPC 的 calc_ref_trajectory 是怎样向前摸出未来 T = 5 颗参考珠子的？为什么进凸优化前必须先跑一遍 smooth_yaw？",
      hint: "切到“③ smooth_yaw 解卷绕”观察右下角红虚线：当角度从 -1.1° 跨过周期边界跳成 -356.4° 时，平方代价 (φ_ref - φ)² 会算成多少？",
      check: {
        prompt:
          "在源码 calc_ref_trajectory 中，MPC 是按什么步幅在参考样条 cx, cy 上提取未来第 i 步参考点 xref[:, i] 的？",
        options: [
          "不管车速快慢，永远固定每隔 10 个点取一个",
          "按当前车速绝对值累加预计行驶弧长 travel += |state.v| · DT，再换算为索引偏移 dind = round(travel / dl)（车越快看得越远）",
          "随机挑选 5 个点",
        ],
        answer: 1,
        explanation:
          "用 |state.v| · DT 估计每拍走过的路程，既兼容前进（v > 0）和倒车（v < 0），又让预测点与真实时间节拍严格对齐！",
      },
    },
    {
      title: "仿射泰勒展开 (+C) 与 3 轮迭代精化",
      short: "漏掉尾巴上的常数项 +C 会飞偏 7.86 米？为什么要迭代 3 轮？",
      question:
        "凸 QP 求解器严禁等式里出现 sin/cos/tan！在任意航向 132°、大转角 28.6° 下怎样建立高精度线性模型 z_{t+1} = Az_t + Bu_t + C？尾巴上的 +C 能省吗？",
      hint: "在直线上 x=0 处做切线截距为 0，但在弯曲函数的非零点 x₀ 处画切线 y = f(x₀) + f'(x₀)(x - x₀) = f'(x₀)x + [f(x₀) - f'(x₀)x₀]，方括号里的截距是 0 吗？",
      check: {
        prompt:
          "为什么 iterative_linear_mpc_control 在单拍（0.2s）内要循环最多 MAX_ITER = 3 次“非线性前滚更新 xbar → 重解线性 QP”？",
        options: [
          "为了故意拖慢运行速度",
          "因为第 1 轮工作轨 xbar 只是粗略初猜，用新解出的控制序列重新前滚非线性模型修正线性化切点，能迅速消除大转角泰勒近似偏差（du 从 4.31 降至 0.046 ≤ 0.1）",
          "因为每次求解结果是随机的",
        ],
        answer: 1,
        explanation:
          "这就是序列二次规划（SQP / 迭代线性 MPC）的精髓：用 2~3 次轻量凸 QP 迭代，就能在毫秒内逼近昂贵的完整非线性优化解！",
      },
    },
    {
      title: "四账六锁：画布点选合法最优序列",
      short: "面对急弯和 ±6°/拍 转向转速红线，凸 QP 优化器会挑哪条？",
      question:
        "急左弯近在咫尺！QP 同时手握 [a, δ] 并受 |δ| ≤ 45°、|Δδ| ≤ 6.0°/拍 等 38 条不等式刚性制约——直接点击画布候选轨迹 A ~ D，预测谁是最终胜出的合法最优解？",
      hint: "先排查哪条轨迹越过了物理硬红线被直接罚下场，再在合法轨迹中比较“跟踪误差 Q+Qf”与“锯齿拧舵惩罚 Rd”的总和！",
      check: {
        prompt:
          "按仓库参数 MAX_STEER = 45°、MAX_DSTEER = 30°/s 与 DT = 0.2 s：若预测窗内第 0 拍转角 u[1, 0] = +10.0°，则第 1 拍 u[1, 1] 最大允许打到多少度？",
        options: [
          "+45.0°（只要不超过最大转角即可）",
          "+16.0°（受转向角速度硬约束 |u[1, 1] - u[1, 0]| ≤ 30°/s × 0.2s = 6.0° 刚性限制，单拍最多增加 6.0°）",
          "+40.0°",
        ],
        answer: 1,
        explanation:
          "方向盘有转动惯量与电机转速上限！显式把 |Δδ| ≤ 6.0°/拍 写进 QP 不等式，正是标准 LQR 做不到而 MPC 最拿手的绝活。",
      },
    },
    {
      title: "纵横耦合与 (35,20) 尖点自动倒车",
      short: "一行 if v < 0 都没写，MPC 怎样自动完成尖点刹停与倒车反打舵？",
      question:
        "前面的几何控制与 LQR 都只能往前开；为什么同一份 MPC 代码在 (35, 20) 折返尖点处能自动提前满刹、过零挂倒挡、并精准反打方向盘倒车巡航？",
      hint: "查看右下角雅可比元素 B[3, 1] = DT · v̄ / (WB · cos²δ̄)：当工作点车速 v̄ 从正数变成负数时，这个系数发生了什么变化？",
      check: {
        prompt:
          "在源码 calc_speed_profile 中，程序是根据什么几何条件自动把第二段折返赛道的参考车速设为负值（-TARGET_SPEED 倒车挡）的？",
        options: [
          "比较相邻路点移动方向 atan2(dy, dx) 与设定车头航向 cyaw[i] 的夹角：夹角绝对值 ≥ 45° (π/4) 即判定为车尾领航倒车段，并将终点设为 0.0 停车",
          "固定从第 50 个点开始倒车",
          "要求用户手动按键盘切换倒挡",
        ],
        answer: 0,
        explanation:
          "路点往西走而设定车头朝东（夹角 180° ≥ 45°），自然代表倒车行驶；配合 B[3,1] 随 v̄ 自动变号，一套代码无缝统管前进、换挡与倒车！",
      },
    },
    {
      title: "69.2s 滚动闭环实跑与热启动",
      short: "每拍算 5 步只走第 1 步，前进+倒车驻车全程如何丝滑衔接？",
      question:
        "在双段折返全赛道上，MPC 每 0.2s 解一次凸 QP、仅执行首拍 [a₀, δ₀] 并把完整解传给下一拍热启动——全程速度与转向是如何跑完 69.2 秒驻车的？",
      hint: "对比“每拍从全零 [0]*5 重新冷启动”与“拿上一拍刚算好的最优序列 oa, odelta 作初值推演 xbar”，哪一个离下一拍的真实最优轨更近？",
      check: {
        prompt:
          "源码 check_goal 在判定到达终点并结束仿真时，除了要求位置进入 GOAL_DIS = 1.5 m 圈内且接近末尾路点外，还必须满足什么条件？",
        options: [
          "车速必须大于 10 km/h",
          "车辆必须基本停稳 |state.v| ≤ STOP_SPEED (0.5 km/h ≈ 0.14 m/s)——依靠 sp[-1] = 0.0 让纵向通道自动完成终点精准刹停驻车！",
          "方向盘必须打死在 +45°",
        ],
        answer: 1,
        explanation:
          "既到点又停稳（Position + Stop）才是真正的自动泊车/驻车闭环——这正是纵横向 [a, δ] 联合预测控制带来的完整能力！",
      },
    },
    {
      title: "T/Rd 调参与 25km/h 急弯终极对决",
      short: "重返上一课让 LQR 外甩 6.76m 的发卡急弯，MPC 能一雪前耻吗？",
      question:
        "缩短时域 T=2 或关小平滑权重 Rd 会怎样？回到第 16 课同一条 25 km/h 发卡急弯赛道，带前瞻与硬约束的 MPC 能战胜脱轨的标准 LQR 吗？",
      hint: "回想第 16 课 LQR 输在“入弯前看不见急弯 + 恒速硬冲顶死 ±45°”；现在 MPC 提前 7 步看见急弯且能主动踩刹车降速配舵！",
      check: {
        prompt:
          "总结路径跟踪四门课（Pure Pursuit → Stanley → LQR → MPC）：为什么现代量产自动驾驶普遍将 MPC 作为横纵向控制核心？",
        options: [
          "因为 MPC 不需要任何数学公式",
          "因为 MPC 将“未来多步轨迹预瞄（克服滞后）”“纵横向双通道协同（弯前自动配速与泊车换挡）”与“物理执行器硬不等式约束（转角/转速/加减速安全包络）”统一进滚动凸优化框架",
          "因为 MPC 比 Pure Pursuit 计算量更小",
        ],
        answer: 1,
        explanation:
          "四课演进水到渠成：Pure Pursuit 给直觉 → Stanley 消切角 → LQR 引入状态空间最优阻尼 → MPC 补齐前瞻视野、多输入耦合与物理硬约束！",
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
    return [0, 1, 2, 2, 3, 3][chapterIdx] ?? 0;
  }

  function renderRuleRail(activeIdx) {
    dom.ruleRail.innerHTML =
      `<span class="rule-rail-title">主循环</span>` +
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
            "<strong>再想一想：</strong>结合左侧画布矩阵与轨迹提示重试一次，也可直接查看解析。"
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

    const ch1 = DATA.chapter1_horizon;
    const cur = ch1.presets[state.presetIdx] || ch1.presets[2];

    setScene({
      kicker: "前瞻参考视窗 · calc_ref_trajectory (4×6 矩阵 xref) 与 smooth_yaw",
      title: `${cur.title.split(" (")[0]} → ${cur.badge}`,
      caption: "绿珠代表前进期望点 (v_ref > 0)，紫珠代表倒车期望点 (v_ref < 0)。",
      legend: [
        { swatch: "swatch-xref", label: "前进参考珠 (+2.8m/s)" },
        { swatch: "swatch-rev", label: "倒车参考珠 (-2.8m/s)" },
        { swatch: "swatch-fwd", label: "未解卷绕原始 cyaw" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock(
      "切换三处典型赛段观察 xref 矩阵内容，理解未来预瞄视野与进 QP 前消除 ±180° 航向跳变的必要性。"
    );

    html += `
      <div class="preset-tabs">
        ${ch1.presets
          .map(
            (p, i) => `
          <button class="preset-tab ${p.key === "yaw_unwrap" ? "is-warn" : ""} ${state.presetIdx === i ? "is-active" : ""}" type="button" data-action="ch1-preset" data-idx="${i}">
            <span class="preset-tab-title">${p.title.split(" (")[0]}</span>
            <span class="preset-tab-sub">${p.badge}</span>
          </button>`
          )
          .join("")}
      </div>

      <section class="panel-block">
        <p class="panel-label">读右下角解卷绕图并判断</p>
        <p class="prompt">在 <code>③ smooth_yaw 解卷绕</code> 处，原始航向从 <code>-1.1°</code> 突跳至 <strong><code>-356.4°</code></strong>（实际只偏了 <code>+4.7°</code>）。如果漏调 <code>smooth_yaw</code> 直接送入凸 QP 的平方项 <code>(xref[3,t] - x[3,t])²</code>，会发生什么？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.answer === "spin_360" ? "is-correct" : ""}" type="button" data-action="ch1-answer" data-value="spin_360">凸优化器不认识 2π 角度周期，会误判车头暴歪了 355.3°，猛打满舵逼车辆原地逆转一整圈（360° 画圈灾难）！</button>
          <button class="choice ${state.answer === "auto_mod" ? "is-wrong" : ""}" type="button" data-action="ch1-answer" data-value="auto_mod">没有任何影响，二次型矩阵乘法会自动对角度取模</button>
        </div>
      </section>`;

    if (state.answer === null) {
      html += `
        <div class="hint-row">
          <button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button>
        </div>`;
    } else {
      const msg =
        "在单步反馈（如 Stanley / LQR）里，我们可以对当拍误差调一次 <code>angle_mod</code>；但在凸二次规划（QP）内部，未来状态变量 <code>x[3, t]</code> 是待求线性未知数，<strong>不能套非凸取模函数</strong>！因此源码第 400 行必须在进循环前调用 <code>smooth_yaw(cyaw)</code> 把整条参考航向熨平为连续曲线。";
      if (state.answer === "spin_360") {
        html += state.helpUsed
          ? callout("neutral", `<strong>凸二次规划要求参考航向连续无 2π 断崖。</strong>${msg}`)
          : callout("correct", `<strong>一语中的！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>二次型 (a - b)² 只认实数差值！(-356.4° - (-1.1°))² 会算出天文数字惩罚！</strong>${msg}`);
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

    const ch2 = DATA.chapter2_linearization;

    setScene({
      kicker: "任意工作点仿射泰勒展开 · z_{t+1} = A·z_t + B·u_t + C 与迭代精化",
      title:
        state.subMode === "affine"
          ? `保留截距 +C (误差 1mm) vs 漏掉 +C (1秒横飞 ${ch2.no_c_end_err.toFixed(2)}m!)`
          : `iterative_linear_mpc 单拍第 ${state.iterIdx + 1} 轮精化`,
      caption: "右上琥珀色列即为保证切平面穿过工作点本身的泰勒常数余项 C。",
      legend: [
        { swatch: "swatch-best", label: "精确非线性运动" },
        { swatch: "swatch-pred", label: "完整 Az+Bu+C" },
        { swatch: "swatch-fwd", label: "漏掉 +C 错误轨迹" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock(
      "先对比有无常数项 +C 的 5 步预测精度，再切换查看单拍 3 轮重线性化如何收敛到非线性最优轨。"
    );

    html += `
      <div class="toggle-row">
        <button class="toggle-pill ${state.subMode === "affine" ? "is-active" : ""}" type="button" data-action="ch2-mode" data-mode="affine">① 检验泰勒常数项 +C 的作用</button>
        <button class="toggle-pill ${state.subMode === "sqp" ? "is-active" : ""}" type="button" data-action="ch2-mode" data-mode="sqp">② 观察单拍 3 轮迭代收敛</button>
      </div>`;

    if (state.subMode === "sqp") {
      html += `
        <div class="toggle-row">
          ${ch2.iter_logs
            .map(
              (lg, i) => `
            <button class="toggle-pill ${state.iterIdx === i ? "is-active" : ""}" type="button" data-action="ch2-iter" data-idx="${i}">
              第 ${lg.iter} 轮 (du=${lg.du.toFixed(2)})
            </button>`
            )
            .join("")}
        </div>`;
    }

    html += `
      <section class="panel-block">
        <p class="panel-label">几何直觉判断</p>
        <p class="prompt">为什么上一课 LQR 写的是纯齐次 <code>x_{t+1} = Ax_t + Bu_t</code>（没有 <code>+C</code>），而本课世界系 MPC 线性化必须加上非零向量 <strong><code>C = [0.91, 0.81, 0, -0.14]ᵀ</code></strong>？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.answer === "tangent_offset" ? "is-correct" : ""}" type="button" data-action="ch2-answer" data-value="tangent_offset">LQR 固定在零误差原点 (0,0) 展开故截距为 0；本课围绕非零航向 φ̄=132°、非零转角 δ̄=28.6° 展开，f(z̄,ū) ≠ A'z̄ + B'ū，必须补上截距 +C 切线才过切点！</button>
          <button class="choice ${state.answer === "wind" ? "is-wrong" : ""}" type="button" data-action="ch2-answer" data-value="wind">C 只是随机加进去的路面风阻噪声</button>
        </div>
      </section>`;

    if (state.answer === null) {
      html += `
        <div class="hint-row">
          <button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button>
        </div>`;
    } else {
      const msg =
        "看左图红色虚线：一旦漏写 <code>+C</code>，哪怕代入工作点自身控制量，仅 <code>1.0 秒（5 拍）</code> 线性预测就横飞偏出 <strong><code>7.86 m</code></strong>！补上 <code>C = dt·(f(z̄,ū) - A'z̄ - B'ū)</code> 后误差骤降至 <strong><code>0.001 m</code></strong>！";
      if (state.answer === "tangent_offset") {
        html += state.helpUsed
          ? callout("neutral", `<strong>非零工作点一阶泰勒展开必含仿射截距项 C。</strong>${msg}`)
          : callout("correct", `<strong>完全通透！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>C 是精确微积分泰勒展开余项，可不是随机噪声！漏掉它切线直接脱离车身！</strong>${msg}`);
      }

      html += checkHtml(index, state);
    }

    html += hintHtml(index, state);
    html += footerHtml(index);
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
      kicker: "凸二次规划 (Convex QP) · 四项代价 (Q+Qf+R+Rd) 与 38 条线性不等式围栏",
      title: picked
        ? `已选 ${picked.label}：${
            picked.feasible ? `合法 · 总代价 J=${picked.j_total.toFixed(2)}` : `违反硬约束被淘汰!`
          }`
        : "直接点击画布上的候选 5 步预测序列 A / B / C / D，找出合法最低代价解！",
      caption: "全部候选均接受 |a|≤1m/s²、|δ|≤45°、|Δδ|≤6°/拍 硬约束与四项代价双重检验。",
      legend: [
        { swatch: "swatch-fwd", label: "A 超限淘汰" },
        { swatch: "swatch-best", label: "B 减速渐转(QP)" },
        { swatch: "swatch-warn", label: "C 加速外漂" },
        { swatch: "swatch-rev", label: "D 锯齿拧舵" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock(
      "在画布上直接点击候选序列，看清“硬约束一票否决”与“软代价精细择优”如何在凸 QP 中协同生效。"
    );

    html += `
      <section class="panel-block">
        <p class="panel-label">直接点击画布轨迹或下方按钮选择</p>
        <div class="choice-row">
          ${ch3.candidates
            .map((c) => {
              let cls = "";
              if (picked && c.id === state.pickedId) {
                cls = c.id === ch3.best_id ? "is-correct" : "is-wrong";
              }
              return `<button class="choice ${cls}" type="button" data-action="ch3-pick" data-id="${c.id}"><strong>${c.label.split(" · ")[0]}</strong> · ${c.label.split(" · ")[1]}</button>`;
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
      const detail = `核查下方审查表：<strong>候选 B（QP 最优解）</strong>严守全部 38 条不等式，边减速边柔顺回舵取得最低合法总分 <strong><code>${best.j_total.toFixed(2)}</code></strong>！候选 A 虽想强切内弯，但首拍猛打 <code>56° &gt; 45°</code> 被硬约束直接红牌罚下；候选 C 不减速外漂导致跟踪罚分高达 <code>${ch3.candidates[2].j_track}</code>；候选 D 虽卡在 <code>±5.8°/拍</code> 合法边缘来回拉锯，却被差分矩阵 <code>Rd</code> 罚出近 10 倍平滑代价（<code>J_rd=${ch3.candidates[3].j_rd}</code>）！`;

      if (picked.id === ch3.best_id) {
        html += state.helpUsed
          ? callout("neutral", `<strong>揭晓 QP 唯一最优解：候选 B（J = 5.02）。</strong>${detail}`)
          : callout("correct", `<strong>精准命中！</strong>${detail}`);
      } else {
        html += callout(
          "wrong",
          `<strong>${
            !picked.feasible
              ? `你选的 ${picked.label} 违反了物理硬约束 (${picked.violated_reason})，在可行域之外！`
              : `你选的 ${picked.label} 总代价为 ${picked.j_total.toFixed(2)}，高于候选 B 的 ${best.j_total.toFixed(2)}！`
          }</strong>${detail}`
        );
      }

      html += deepDiveHtml(
        "再深入一点：凝聚消元法（Condensing）与源码 State.predelta 细节",
        "① 利用等式 <code>x_{t+1} = A_t x_t + B_t u_t + C_t</code> 逐拍代入消去状态变量后，整个问题浓缩为仅含 <strong><code>2×5 = 10</code> 个控制未知数</strong>的严格凸二次规划，毫秒级即可求得全局唯一最优解；② 细读源码第 63 行与第 280 行可见，仓库仅对时域内部 <code>t=0..3</code> 施加了 <code>|u_{t+1}-u_t| ≤ 6°</code>，实车部署时只需再补一行 <code>|u_0 - state.predelta| ≤ 6°</code> 即可锁死跨帧跳变。"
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

    setScene({
      kicker: "纵横向双输入耦合 · u = [a, δ]ᵀ 与 (35, 20) 尖点自动换向倒车",
      title:
        state.stageKey === "pre"
          ? "① 抵达尖点前 (t=39.8s)：预见负车速，提前拉满 a = -1.0m/s² 刹车!"
          : state.stageKey === "cusp"
          ? "② 尖点换挡瞬间 (t=40.8s)：车速平滑过零挂入倒挡 (v = -0.04m/s)"
          : "③ 倒车稳态巡航 (t=44.4s)：B[3,1] 自动变负，倒车跟踪误差仅 3.8cm!",
      caption: "红虚线为前进参考段 (+10km/h)，紫虚线为倒车参考段 (-10km/h)。",
      legend: [
        { swatch: "swatch-fwd", label: "前进样条 (+2.8m/s)" },
        { swatch: "swatch-rev", label: "倒车样条 (-2.8m/s)" },
        { swatch: "swatch-pred", label: "5 步预测轨 (ox,oy)" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock(
      "切换 (35, 20) 尖点折返前后的三个时刻，观察油门刹车通道与转向通道如何在正倒挡切换时无感协同。"
    );

    html += `
      <div class="preset-tabs three">
        <button class="preset-tab ${state.stageKey === "pre" ? "is-active" : ""}" type="button" data-action="ch4-stage" data-key="pre">
          <span class="preset-tab-title">① 尖点前预刹</span>
          <span class="preset-tab-sub">t=39.8s · a=-1.0</span>
        </button>
        <button class="preset-tab ${state.stageKey === "cusp" ? "is-active" : ""}" type="button" data-action="ch4-stage" data-key="cusp">
          <span class="preset-tab-title">② 过零挂倒挡</span>
          <span class="preset-tab-sub">t=40.8s · v=-0.04</span>
        </button>
        <button class="preset-tab ${state.stageKey === "back" ? "is-active" : ""}" type="button" data-action="ch4-stage" data-key="back">
          <span class="preset-tab-title">③ 倒车稳巡航</span>
          <span class="preset-tab-sub">t=44.4s · e=3.8cm</span>
        </button>
      </div>

      <section class="panel-block">
        <p class="panel-label">观察右下角雅可比并判断</p>
        <p class="prompt">倒车时打左舵车头反而向右偏！为什么 <code>linear_mpc_control</code> 里<strong>一行 <code>if v &lt; 0:</code> 判断都没写</strong>，倒车转向却丝毫不乱？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.answer === "jacobian_sign" ? "is-correct" : ""}" type="button" data-action="ch4-answer" data-value="jacobian_sign">因为控制矩阵元素 B[3,1] = DT·v̄ / (WB·cos²δ̄) 直接含工作点车速 v̄！当 v̄ &lt; 0 时 B[3,1] 自动变负，QP 优化器天然知道正转角会使车头航向反向减小！</button>
          <button class="choice ${state.answer === "pure_luck" ? "is-wrong" : ""}" type="button" data-action="ch4-answer" data-value="pure_luck">只是碰巧倒车路线是直线，不需要打方向盘</button>
        </div>
      </section>`;

    if (state.answer === null) {
      html += `
        <div class="hint-row">
          <button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button>
        </div>`;
    } else {
      const msg =
        "这就是<strong>基于第一性物理模型优化（Model-Based Optimization）</strong>的魅力：不用堆砌繁琐的人工规则分支，只要运动学方程写对，前刹停、挂倒挡、反打方向盘全从同一个凸二次规划里自然涌现！";
      if (state.answer === "jacobian_sign") {
        html += state.helpUsed
          ? callout("neutral", `<strong>运动学雅可比矩阵 B[3,1] 随车速符号自动翻转转向极性。</strong>${msg}`)
          : callout("correct", `<strong>拍案叫绝！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>倒车段可是大曲率 S 弯！全靠 B[3,1] 随负车速自动变号才精准贴在紫线上！</strong>${msg}`);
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

    const ch5 = DATA.chapter5_closed_loop;
    const snap = ch5.snapshots[state.snapIdx] || ch5.snapshots[2];

    setScene({
      kicker: "滚动时域闭环实跑 · 69.2s 前进 + 尖点折返 + 倒车原点驻车",
      title: `${snap.label}：v=${snap.v >= 0 ? "+" : ""}${snap.v.toFixed(2)}m/s · 跟踪偏差 ${(snap.e_abs * 100).toFixed(1)}cm`,
      caption: "下方绿线为实际车速 v(t)，琥珀虚线为参考速度剖面 (+2.8 → -2.8 → 0 m/s)。",
      legend: [
        { swatch: "swatch-best", label: "MPC 闭环实走轨迹" },
        { swatch: "swatch-xref", label: "T=5 参考珠串 xref" },
        { swatch: "swatch-pred", label: "T=5 预测视界 (ox,oy)" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock(
      "推进全程 5 个关键快照，观察“每拍算 5 步、只走第 1 步、余下热启动下一拍”的滚动闭环运作。"
    );

    html += `
      <div class="preset-tabs five">
        ${ch5.snapshots
          .map(
            (s, i) => `
          <button class="preset-tab ${state.snapIdx === i ? "is-active" : ""}" type="button" data-action="ch5-snap" data-idx="${i}">
            <span class="preset-tab-title">${s.label}</span>
            <span class="preset-tab-sub">t=${s.t.toFixed(1)}s · v=${s.v.toFixed(1)}</span>
          </button>`
          )
          .join("")}
      </div>

      <div class="inspect-card">
        <p class="inspect-title">${snap.label} (第 ${snap.step_idx} 拍 / 共 ${ch5.total_steps} 拍)</p>
        <dl class="inspect-grid">
          <div><dt>实时车速 v / 首拍加速度 a₀</dt><dd>${snap.v >= 0 ? "+" : ""}${snap.v.toFixed(2)} m/s / ${snap.a >= 0 ? "+" : ""}${snap.a.toFixed(2)} m/s²</dd></div>
          <div><dt>首拍转角 δ₀ / SQP 轮数</dt><dd>${snap.delta_deg >= 0 ? "+" : ""}${snap.delta_deg.toFixed(1)}° / ${snap.iters} 轮</dd></div>
          <div><dt>当前路径横向偏差</dt><dd>${(snap.e_abs * 100).toFixed(1)} cm</dd></div>
          <div><dt>前瞻窗末端参考车速</dt><dd>${snap.xref_v[5] >= 0 ? "+" : ""}${snap.xref_v[5].toFixed(2)} m/s</dd></div>
        </dl>
      </div>

      <section class="panel-block">
        <p class="panel-label">工程机制判断</p>
        <p class="prompt">源码第 404 行每拍调用 <code>iterative_linear_mpc_control(xref, x0, dref, oa, odelta)</code> 时，把<strong>上一拍解出的 5 步序列 <code>oa, odelta</code></strong> 原封不动传进去作初值（Warm Start）。这样做有什么核心收益？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.answer === "warm_start" ? "is-correct" : ""}" type="button" data-action="ch5-answer" data-value="warm_start">相邻 0.2s 的最优控制序列高度相近！用上拍解推演出首轮工作轨 xbar，第 1 次泰勒展开就紧贴真实最优轨，大幅减少所需迭代轮数并提升高速稳定性！</button>
          <button class="choice ${state.answer === "no_solve" ? "is-wrong" : ""}" type="button" data-action="ch5-answer" data-value="no_solve">传入后下一拍就不用再解 QP 优化器了</button>
        </div>
      </section>`;

    if (state.answer === null) {
      html += `
        <div class="hint-row">
          <button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button>
        </div>`;
    } else {
      const msg =
        "在正常巡航段你会发现 <code>SQP 轮数</code> 经常只需 <code>1~2 轮</code> 就已满足 <code>du ≤ 0.1</code> 提前停机——热启动为实时车载计算省下了宝贵的算力预算！";
      if (state.answer === "warm_start") {
        html += state.helpUsed
          ? callout("neutral", `<strong>热启动（Warm Start）利用时间连续性加速迭代线性化收敛。</strong>${msg}`)
          : callout("correct", `<strong>非常内行！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>每拍至少还会解 1 次凸 QP 融入最新反馈，但初猜准得多，1~2 轮即可收敛！</strong>${msg}`);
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
        <p class="eyebrow">路径跟踪皇冠四课圆满合龙 · MPC 规则卡</p>
        <h2 id="summary-title">MPC 模型预测控制的四句话</h2>
        <ol class="summary-list">
          <li><strong>五步珠串看未来：</strong>按车速提取 <code>xref[:, 0..T]</code> 并经 <code>smooth_yaw</code> 解卷绕，提前洞察急弯、换挡与驻车点。</li>
          <li><strong>仿射展开叠三轮：</strong>围绕预测轨展开 <code>z_{t+1} = Az_t + Bu_t + C</code>（牢记截距 <code>+C</code>！），单拍 3 轮精化逼近非线性真解。</li>
          <li><strong>四账六锁联合解：</strong>双通道 <code>[a, δ]</code> 同炉寻优，<code>Q/Qf/R/Rd</code> 权衡准与稳，38 条不等式锁死转角、转速与加减速物理红线。</li>
          <li><strong>滚动执行掌全局：</strong>每拍远算 5 步、脚下只走第 1 步并热启动下拍，正面攻克单点 LQR 高速急弯失稳难题！</li>
        </ol>

        <table class="compare-table" aria-label="路径跟踪四代算法全景收束">
          <thead>
            <tr><th>世代</th><th>代表算法</th><th>核心机制</th><th>适用场景</th></tr>
          </thead>
          <tbody>
            <tr><td>1</td><td><a class="inline-link" href="../pure-pursuit/index.html" data-external="true">Pure Pursuit</a></td><td>后轴瞄前视点走圆弧</td><td>低速园区车、极简嵌入式</td></tr>
            <tr><td>2</td><td><a class="inline-link" href="../stanley/index.html" data-external="true">Stanley</a></td><td>前轴航向 + 横向双误差</td><td>中低速常规弯道防切角</td></tr>
            <tr><td>3</td><td><a class="inline-link" href="../lqr-steer/index.html" data-external="true">LQR 最优转向</a></td><td>四维阻尼反馈 -Kx + 曲率前馈</td><td>中高平顺巡航、算力受限平台</td></tr>
            <tr><td><strong>4</strong></td><td><strong>MPC (本课)</strong></td><td>多步预瞄 + 纵横耦合硬约束凸 QP</td><td><strong>高速急弯配速、自动泊车折返、量产智驾</strong></td></tr>
          </tbody>
        </table>

        <p class="next-lesson">
          <strong>下一步：</strong>进入第 18 课 <a class="inline-link" href="../dubins-path/index.html" data-external="true">Dubins 最小转弯半径路径规划 →</a>，开启 <code>Dubins → Reeds-Shepp → Hybrid A*</code> 自动泊车曲线规划三部曲！<br>
          <strong>平台已上线课程总览：</strong><br>
          • 运动学曲线与路径规划：<a class="inline-link" href="../dijkstra/index.html" data-external="true">1. Dijkstra</a> → <a class="inline-link" href="../a-star/index.html" data-external="true">2. A*</a> · <a class="inline-link" href="../rrt/index.html" data-external="true">5. RRT</a> → <a class="inline-link" href="../rrt-star/index.html" data-external="true">6. RRT*</a> · <a class="inline-link" href="../dwa/index.html" data-external="true">15. DWA</a> · <a class="inline-link" href="../dubins-path/index.html" data-external="true">18. Dubins 曲线</a><br>
          • 路径跟踪与最优控制：<a class="inline-link" href="../pure-pursuit/index.html" data-external="true">3. Pure Pursuit</a> → <a class="inline-link" href="../stanley/index.html" data-external="true">4. Stanley</a> → <a class="inline-link" href="../lqr-steer/index.html" data-external="true">16. LQR</a> → <strong>17. MPC（本课）</strong><br>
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
    const cur = ch6.cases.find((c) => c.key === state.caseKey) || ch6.cases[3];

    setScene({
      kicker: "单变量实验与跨课终极对决 · 时域 T、平滑矩阵 Rd 与 25km/h 发卡急弯复仇战",
      title: revealed
        ? `${cur.title} → ${cur.sub.split(" · ")[0]}`
        : "重返第 16 课 25km/h 发卡急弯赛道：前瞻硬约束 MPC 能否救回外甩 6.76m 的 LQR？",
      caption: "可自由切换折返赛道 T / Rd 参数实验与第 ④ 组 LQR vs MPC 同场对决。",
      legend: [
        { swatch: "swatch-best", label: "MPC 闭环轨迹" },
        { swatch: "swatch-warn", label: "第16课单点 LQR (脱轨)" },
        { swatch: "swatch-fwd", label: "参考样条赛道" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock(
      "先预测 25 km/h 发卡急弯上 MPC 与单点 LQR 的正面对决结果，再对比预测步长 T 与差分权重 Rd 的影响。"
    );

    html += `
      <section class="panel-block">
        <p class="panel-label">先预测再揭示</p>
        <p class="prompt">回到上一课同一条 <code>42.5m</code> 赛道（最高巡航 <code>25 km/h</code>，右上急弯半径仅 <code>0.57m</code>）：单点 LQR 连续 <code>32 拍</code> 顶死 <code>±45°</code> 甩出 <code>6.76m</code>。换成具备前瞻窗口与 <code>[a, δ]</code> 硬约束联合寻优的 MPC 后会发生什么？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.prediction === "also_crash" ? "is-wrong" : ""}" type="button" data-action="ch6-predict" data-value="also_crash">一样会冲出赛道，因为任何控制器都过不了 25 km/h 的发卡弯</button>
          <button class="choice ${state.prediction === "mpc_wins" ? "is-correct" : ""}" type="button" data-action="ch6-predict" data-value="mpc_wins">漂亮救回！MPC 提前数步在 xref 中预见急弯与限速需求，主动提前踩刹车降速并在合法转角/转速包络内平顺切弯，把误差压至厘米级完赛！</button>
        </div>
      </section>`;

    if (!revealed) {
      html += `
        <div class="hint-row">
          <button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button>
        </div>`;
    } else {
      const msg =
        "正面复仇成功！看左图第 ④ 组同屏实测：橙色虚线 LQR 外甩 <strong><code>6.76 m</code></strong> 脱轨，而青绿色实线 MPC 提前预瞄降速，将急弯最大偏差死死摁在 <strong><code>22.1 cm</code></strong>，<code>15.6 s</code> 稳稳冲线驻车！再切换 ①②③ 还能验证：<code>T=2</code> 短视会让耗时慢 <code>8.4s</code>、误差涨至 <code>95cm</code>；关小 <code>Rd_δ=0.005</code> 则会让方向盘锯齿抖动飙升至 <code>38.8 rad</code>（打满斜率上限 <code>156</code> 次）！";
      if (state.prediction === "mpc_wins") {
        html += state.helpUsed
          ? callout("neutral", `<strong>前瞻配速 + 硬约束凸优化彻底解决了高速急弯饱和失稳。</strong>${msg}`)
          : callout("correct", `<strong>完美收官！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>人类赛车手过发卡弯靠“入弯前重刹降速”，同时握有油门刹车和前瞻视野的 MPC 当然也懂！看左图绿线稳稳过弯！</strong>${msg}`);
      }

      html += `
        <div class="preset-tabs">
          ${ch6.cases
            .map(
              (c) => `
            <button class="preset-tab ${c.key === "low_rd" ? "is-warn" : ""} ${state.caseKey === c.key ? "is-active" : ""}" type="button" data-action="ch6-case" data-key="${c.key}">
              <span class="preset-tab-title">${c.title}</span>
              <span class="preset-tab-sub">${c.sub}</span>
            </button>`
            )
            .join("")}
        </div>

        <div class="inspect-card">
          <p class="inspect-title">${cur.title} 实跑成绩单</p>
          <dl class="inspect-grid">
            <div><dt>完赛驻车 / 仿真耗时</dt><dd><strong>${cur.reached ? "✓ 完赛驻车" : "✗ 未完成"}</strong> / ${cur.sim_time} s</dd></div>
            <div><dt>全程 RMSE / 弯道极值</dt><dd>${(cur.rmse * 100).toFixed(1)} cm / ${cur.max_e.toFixed(2)} m</dd></div>
            <div><dt>方向盘累计总变差</dt><dd>${cur.steer_tv.toFixed(1)} rad</dd></div>
            <div><dt>${cur.mode === "duel" ? "对比 LQR 急弯外甩" : "触碰斜率上限次数"}</dt><dd>${cur.mode === "duel" ? `${cur.lqr_max_e} m (${cur.lqr_sat}拍饱和)` : `${cur.rate_hit_count} 次`}</dd></div>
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
