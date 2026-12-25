/* Interactive 6-chapter guided lesson state machine for LQR Steering Control.
 * Strictly stateless across reloads (zero localStorage / sessionStorage writes).
 */
(() => {
  "use strict";

  const DATA = window.LQR_STEER_WIREFRAME;
  const DRAW = window.LQR_DRAW;

  const RULE_STEPS = [
    "投影最近点量 e, θ_e",
    "差分补齐 [e, ė, θ_e, θ̇_e]ᵀ",
    "按车速 v 迭代 DARE 求 K",
    "合成 δ = ff(κ) - K·x 限幅更新",
  ];

  const CHAPTERS = [
    {
      title: "四维误差状态与局部线性化",
      short: "为什么光看位置偏差不够，还要加上变化率 ė 与 θ̇_e？",
      question:
        "Stanley 只看当下的横向误差 e 和航向误差 θ_e；为什么 LQR 要把误差扩成四个维度 x = [e, ė, θ_e, θ̇_e]ᵀ？含三角函数的运动又是怎样变成矩阵乘法的？",
      hint: "对比姿态 ①（偏左且往外飞）与姿态 ②（偏左但正快速切回中心线）：两者的位置误差 e 都是 +0.75 m，方向盘该打一样的角度吗？",
      check: {
        prompt:
          "查看源码 lqr_steering_control 第 108–116 行的矩阵 A 与 B：为什么控制输入 u = δ 只出现在 B 矩阵的最后一行 B[3, 0] = v / L？",
        options: [
          "因为前三行代码漏写了",
          "因为前轮转角 δ 首先直接产生航向角速度 θ̇_e ≈ (v/L)·δ（第 4 维），随后经时间积分依次传递给航向角 θ_e、横向速度 ė ≈ v·θ_e 与横向位移 e",
          "因为方向盘转角不会改变车辆的横向位置",
        ],
        answer: 1,
        explanation:
          "这就是车辆运动学的三阶积分链结构：δ 先改变车头旋转快慢（第 4 维），转过角度后产生侧向速度（第 2 维），侧向速度再累积成横向位置变化（第 1 维）！",
      },
    },
    {
      title: "二次型代价天平：画布点选最优轨",
      short: "既不想赖在路外、又不想猛打舵，怎样用平方账单算总账？",
      question:
        "车辆偏在直道左侧 +1.15 m 处，画布给出了 4 条纠偏轨迹 A ~ D——直接点击画布上的轨迹预测：按仓库默认二次型账单 Q = I₄, R = [1.0] 结算，哪条总代价最低？",
      hint: "赖在路外会让 Σe² 居高不下；猛打急扑或反复画龙又会让变化率惩罚 Σ(ė² + θ̇_e²) 暴涨——找那条柔和右切并提前回正的曲线！",
      check: {
        prompt:
          "为什么 LQR 的目标函数要把状态和打角写成二次型平方和 xᵀQx + uᵀRu（例如 e²、δ²），而不是直接把带正负号的 e + δ 加起来？",
        options: [
          "平方项保证偏左（+1m）与偏右（-1m）不会正负抵消，对大偏差施加加速重罚，且凸二次函数求导后恰好得到简洁的线性反馈律 u = -K·x",
          "因为平方运算能让总代价变成负数",
          "只是为了增加计算复杂度",
        ],
        answer: 0,
        explanation:
          "二次型一箭三雕：① 非负性杜绝左右偏差抵消作弊；② 大误差平方重罚、小残差平方温和；③ 对状态和输入求偏导仍是线性方程，从而存在唯一闭式矩阵解！",
      },
    },
    {
      title: "离散黎卡提迭代与单位圆特征值",
      short: "不用网格暴力试探，DARE 怎样迭代出稳定最优增益 K？",
      question:
        "不用像 DWA 那样撒几百个点试跑，dlqr(A, B, Q, R) 是怎样通过反向迭代矩阵 X 直接解出 K 的？怎样从复平面一眼确认闭环绝对稳定？",
      hint: "在离散时间系统 x_{k+1} = M·x_k 中，每走一步误差都会乘一次特征值 λ；想想 |λ| > 1、|λ| = 1 和 |λ| < 1 分别意味着什么。",
      check: {
        prompt:
          "当车辆在起点刚启动、当前车速 state.v = 0.0 m/s 时，仓库 lqr_steering_control 调用 dlqr(A, B, Q, R) 会发生什么？",
        options: [
          "触发 ZeroDivisionError 除零崩溃",
          "此时控制矩阵 B = [0, 0, 0, 0]ᵀ，(R + BᵀXB)⁻¹ = R⁻¹ 完全可逆，安全算出 K = [0, 0, 0, 0]（静止时不乱打无效反馈舵，加速后平滑唤醒）",
          "输出无穷大转角",
        ],
        answer: 1,
        explanation:
          "因为正定矩阵 R = [1.0] 垫在求逆项 (R + BᵀXB) 里！v = 0 时 B = 0，求逆化为 1⁻¹ = 1，K 自然平滑归零，没有任何除零奇异点。",
      },
    },
    {
      title: "前馈 ff + 反馈 fb 双剑合璧",
      short: "既然 -K·x 已经是最优反馈，弯道上为什么还要加曲率前馈？",
      question:
        "源码第 127–130 行算完最优反馈 fb = -K·x 后，为什么还要专门加上曲率前馈 ff = atan2(L·k, 1) 合成 δ = ff + fb？如果删掉 ff 会怎样？",
      hint: "假设车辆此刻完美压在半径 0.57m 的急左弯中心线上（四维误差 x 全为 0），纯反馈 -K·0 会输出多少度转角？",
      check: {
        prompt:
          "已知轴距 L = 0.5 m，最近路径点曲率 κ = +0.20 m⁻¹（左弯半径 5.0 m），且此刻车辆恰好零误差贴在路径上（x = [0, 0, 0, 0]ᵀ）。此时 ff、fb 与总转角 δ 分别是多少？",
        options: [
          "ff = 0°, fb = 0°, δ = 0°",
          "ff = atan2(0.5 × 0.20, 1) ≈ +5.71°，fb = 0°，总转角 δ ≈ +5.71°（零误差时由曲率前馈独自提供精准稳态过弯角）",
          "ff = -5.71°, fb = +5.71°, δ = 0°",
        ],
        answer: 1,
        explanation:
          "这正是二自由度控制的精髓：前馈 ff 利用已知样条几何提前打好稳态过弯角，无需牺牲跟踪精度去“攒误差换转角”；反馈 fb 只管扑灭未知扰动！",
      },
    },
    {
      title: "五步闭环实跑与实时增益调度",
      short: "42.5m 七路点样条赛道上，ff(t) 与 fb(t) 怎样默契配合？",
      question:
        "在仓库 main() 完整的 42.5m 三次样条多弯赛道上，每 0.1s 一拍的主循环是如何协同前馈、实时黎卡提反馈与速度 PID 跑完全程的？",
      hint: "观察底部时序图中琥珀色曲线 ff(t) 与蓝色曲线 fb(t) 在第 10.7 秒急发卡弯处的幅值占比。",
      check: {
        prompt:
          "在 closed_loop_prediction 主循环中，为什么要把上一拍的横向误差 e 和航向误差 e_th 保存下来传给下一拍的 lqr_steering_control(..., pe, pth_e)？",
        options: [
          "只是为了打印日志",
          "因为最近点投影只直接给出当拍位置误差 e 与角度误差 th_e，必须用上一拍历史值做一阶后向差分 (e - pe)/dt 与 (th_e - pth_e)/dt 才能构造完整的四维状态向量",
          "为了改变样条赛道的形状",
        ],
        answer: 1,
        explanation:
          "没有直接测量侧向速度的传感器时，利用前后两拍误差差分即可低成本重构出关键的变化率阻尼项 ė 与 θ̇_e！",
      },
    },
    {
      title: "Q/R 调参、高速饱和边界与 MPC",
      short: "调大 Q 或 R 怎样改变性格？为什么 25km/h 过急弯要升级 MPC？",
      question:
        "把状态权重 Q_e 调大 40 倍或把打舵权重 R 调大 500 倍会怎样？把车速提到 25 km/h 冲向发卡急弯时，号称“最优”的 LQR 为什么也会冲出赛道？",
      hint: "标准 dlqr 求解时知不知道方向盘最多只能打 ±45°？它看的是脚下那一个点，还是前方 3 秒的弯道？",
      check: {
        prompt:
          "对比标准 LQR 与下一代工业主力控制器 MPC（模型预测控制），标准 dlqr(A, B, Q, R) 缺少哪两项关键能力，导致高速发卡弯脱轨？",
        options: [
          "LQR 不能处理四个状态变量",
          "标准 LQR ① 只看当前单点而无未来多步曲率预瞄（无法提前入弯或联动降速），且 ② 无法在优化内部显式纳入 |δ| ≤ 45°、|Δδ| ≤ Δδ_max 等硬不等式约束",
          "LQR 在直道上无法收敛",
        ],
        answer: 1,
        explanation:
          "把 LQR 的“二次型代价 xᵀQx + uᵀRu”搬进“未来 N 步滚动预测窗口”并加上“转角/转速/障碍物硬不等式约束”在线求解 QP——这就是模型预测控制（MPC）！",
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
    return [1, 2, 2, 3, 3, 3][chapterIdx] ?? 0;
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
      feedback = callout(
        "neutral",
        `<strong>参考解析：</strong>${check.explanation}`
      );
    } else if (answered) {
      feedback = isCorrect
        ? callout("correct", `<strong>回答正确！</strong>${check.explanation}`)
        : callout(
            "wrong",
            "<strong>再想一想：</strong>对照左侧画布中的矩阵结构或实验曲线重试一次，也可直接查看解析。"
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

    const ch1 = DATA.chapter1_state;
    const cur = ch1.cases[state.caseIdx] || ch1.cases[0];

    setScene({
      kicker: "四维误差状态空间 · x = [e, ė, θ_e, θ̇_e]ᵀ 与局部线性化",
      title: `${cur.title} → 反馈 fb = ${cur.fb_deg > 0 ? "+" : ""}${cur.fb_deg.toFixed(2)}°`,
      caption: "本仓库采用右手系：车辆偏在路径左侧 e > 0，车头逆时针偏左 θ_e = yaw - cyaw > 0。",
      legend: [
        { swatch: "swatch-ref", label: "参考切线 cyaw" },
        { swatch: "swatch-best", label: "横向误差 e 与车身" },
        { swatch: "swatch-fb", label: "向右纠偏力矩 (-)" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock(
      "切换四种典型车姿，对比四项反馈分量 -k_i·x_i 的方向，理解误差变化率（导数项）为何能充当“超前刹车阻尼”。"
    );

    html += `
      <div class="preset-tabs">
        ${ch1.cases
          .map(
            (c, i) => `
          <button class="preset-tab ${c.id === "large_angle" ? "is-warn" : ""} ${state.caseIdx === i ? "is-active" : ""}" type="button" data-action="ch1-case" data-idx="${i}">
            <span class="preset-tab-title">${c.title.split(" (")[0]}</span>
            <span class="preset-tab-sub">${c.badge} · fb=${c.fb_deg > 0 ? "+" : ""}${c.fb_deg.toFixed(1)}°</span>
          </button>`
          )
          .join("")}
      </div>

      <div class="inspect-card">
        <p class="inspect-title">${cur.title}</p>
        <dl class="inspect-grid">
          <div><dt>位置与速度 (e, ė)</dt><dd>${cur.e >= 0 ? "+" : ""}${cur.e.toFixed(2)} m, ${cur.e_dot >= 0 ? "+" : ""}${cur.e_dot.toFixed(2)} m/s</dd></div>
          <div><dt>航向与角速度 (θ_e, θ̇_e)</dt><dd>${cur.th_e_deg >= 0 ? "+" : ""}${cur.th_e_deg}°, ${cur.th_e_dot_deg >= 0 ? "+" : ""}${cur.th_e_dot_deg}°/s</dd></div>
          <div><dt>线性 vs 真实横向率</dt><dd>${cur.edot_lin.toFixed(3)} vs ${cur.edot_true.toFixed(3)} m/s</dd></div>
          <div><dt>合成反馈转角 -K·x</dt><dd><strong>${cur.fb_deg > 0 ? "+" : ""}${cur.fb_deg.toFixed(2)}°</strong></dd></div>
        </dl>
      </div>`;

    html += `
      <section class="panel-block">
        <p class="panel-label">观察并判断</p>
        <p class="prompt">切换对比姿态 ① 和姿态 ②：两辆车都在路径左侧同样的距离（<code>e = +0.75 m</code>），为什么姿态 ① 输出 <code>-16.59°</code> 重手右打舵，而姿态 ② 反倒输出 <strong><code>+3.61°</code> 向左收舵</strong>？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.answer === "damping" ? "is-correct" : ""}" type="button" data-action="ch1-answer" data-value="damping">因为姿态 ② 的车头已朝右切（θ_e = -13.5°）且正快速扑向中心线（ė = -0.65 m/s）；导数与航向项提前给出反向阻尼“踩刹车”，防止冲过中心线画龙超调！</button>
          <button class="choice ${state.answer === "bug" ? "is-wrong" : ""}" type="button" data-action="ch1-answer" data-value="bug">因为矩阵乘法算反了正负号，应该继续向右猛打舵</button>
        </div>
      </section>`;

    if (state.answer === null) {
      html += `
        <div class="hint-row">
          <button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button>
        </div>`;
    } else {
      const msg =
        "物理直觉与 PD 控制一脉相承：位置误差 <code>e</code> 像弹簧往回拉，而变化率 <code>ė, θ̇_e</code> 和航向 <code>θ_e</code> 像液压阻尼器——当车辆已经高速朝中心线回扑时，必须提前反向收舵回平车头，才能稳稳贴在中心线上而不冲过头！";
      if (state.answer === "damping") {
        html += state.helpUsed
          ? callout("neutral", `<strong>导数与航向项提供了防止过冲的超前阻尼。</strong>${msg}`)
          : callout("correct", `<strong>非常敏锐！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>如果姿态 ② 还继续向右猛打舵，0.5 秒后就会以更大角度一头扎穿到道路右侧！</strong>${msg}`);
      }

      html += deepDiveHtml(
        "再深入一点：注意与第 4 课 Stanley 的正负号约定差异",
        "在第 4 课 <code>stanley_control.py</code> 中，前轴偏在右侧记为 <code>e &gt; 0</code> 且定义 <code>θ_e = cyaw - yaw</code>；而在本课 <code>lqr_steer_control.py</code> 中采用标准右手 Frenet 坐标系（偏左 <code>e &gt; 0</code>，<code>θ_e = yaw - cyaw &gt; 0</code>），配合负号反馈 <code>fb = -K·x</code> 后，两者打方向盘的物理左右方向完全一致！"
      );
      html += checkHtml(index, state);
    }

    html += hintHtml(index, state);
    html += footerHtml(index);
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
      kicker: "二次型代价天平 · J = Σ (x_tᵀ Q x_t + u_tᵀ R u_t)",
      title: picked
        ? `已选 ${picked.label}：总账单 J = ${picked.j_total.toFixed(2)}（最优为 B：${best.j_total.toFixed(2)}）`
        : "直接点击画布上的候选轨迹 A / B / C / D，预测谁的二次型总代价最低！",
      caption: "所有轨迹均从偏左 +1.15m 处出发实跑 78 拍，统一按仓库默认 Q = I₄, R = [1.0] 计分。",
      legend: [
        { swatch: "swatch-ff", label: "A 佛系缓打" },
        { swatch: "swatch-best", label: "B 均衡收敛" },
        { swatch: "swatch-fb", label: "C 猛打急扑" },
        { swatch: "swatch-ref", label: "D 缺阻尼画龙" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock(
      "直接在画布上点击候选轨迹预测最低总代价，看清“赖在路外”“猛打俯冲”与“缺阻尼画龙”各自输在哪笔平方账上。"
    );

    html += `
      <section class="panel-block">
        <p class="panel-label">直接点击画布轨迹或下方按钮选择</p>
        <div class="choice-row">
          ${ch2.candidates
            .map((c) => {
              let cls = "";
              if (picked && c.id === state.pickedId) {
                cls = c.id === ch2.best_id ? "is-correct" : "is-wrong";
              }
              return `<button class="choice ${cls}" type="button" data-action="ch2-pick" data-id="${c.id}"><strong>${c.label.split(" · ")[0]}</strong> · ${c.label.split(" · ")[1]}</button>`;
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
      const detail = `对照下方堆叠账单：<strong>候选 B（LQR 最优解）</strong>以最大打角 <code>9.7°</code> 取得最低总分 <strong><code>${best.j_total.toFixed(2)}</code></strong>！候选 A 虽省舵（<code>J_u=${ch2.candidates[0].j_u}</code>）却长期滞留路外（<code>J_e=${ch2.candidates[0].j_e}</code> → 总分 <code>${ch2.candidates[0].j_total}</code>）；候选 C 猛打俯冲让变化率惩罚飙至 <code>${ch2.candidates[2].j_rates}</code>（总分 <code>${ch2.candidates[2].j_total}</code>）；候选 D 缺阻尼穿线画龙高达 <code>${ch2.candidates[3].j_total}</code>！`;

      if (picked.id === ch2.best_id) {
        html += state.helpUsed
          ? callout("neutral", `<strong>揭晓最优轨迹：候选 B 总代价最低（22.48）。</strong>${detail}`)
          : callout("correct", `<strong>一击命中！</strong>${detail}`);
      } else {
        html += callout(
          "wrong",
          `<strong>你选的 ${picked.label} 总代价为 ${picked.j_total.toFixed(2)}，高于候选 B 的 ${best.j_total.toFixed(2)}！</strong>${detail}`
        );
      }

      html += `
        <div class="inspect-card">
          <p class="inspect-title">${picked.label} 分项账单明细</p>
          <dl class="inspect-grid">
            <div><dt>横向位置代价 Σe²</dt><dd>${picked.j_e.toFixed(3)}</dd></div>
            <div><dt>速率阻尼代价 Σ(ė²+θ̇_e²)</dt><dd>${picked.j_rates.toFixed(3)}</dd></div>
            <div><dt>航向与打舵 (Σθ_e² + Σδ²)</dt><dd>${picked.j_the.toFixed(3)} + ${picked.j_u.toFixed(3)}</dd></div>
            <div><dt>总代价 J / 峰值打角</dt><dd><strong>${picked.j_total.toFixed(3)}</strong> (${picked.max_steer_deg.toFixed(1)}°)</dd></div>
          </dl>
        </div>`;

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

    const ch3 = DATA.chapter3_dare;
    const iterChoices = [0, 1, 2, 3, 10, 41];

    setScene({
      kicker: "离散代数黎卡提方程 (DARE) · 反向价值迭代与极点稳定圆",
      title:
        state.subView === "speed"
          ? `${ch3.speed_presets[state.speedIdx].label} → 实时增益调度 K`
          : `solve_DARE 迭代至第 ${state.iterIdx} 轮 → 闭环特征值全部收进单位圆 |z| < 1`,
      caption: "开环 A 有两个极点卡在 (1, 0) 临界漂移；反馈 -Kx 把极点拉入绿色单位圆内部。",
      legend: [
        { swatch: "swatch-pole-open", label: "开环极点 eig(A)" },
        { swatch: "swatch-pole-closed", label: "闭环极点 eig(A-BK)" },
        { swatch: "swatch-best", label: "稳定单位圆 |z|=1" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock(
      "先切换 DARE 迭代轮次观察 K 如何从 0 苏醒收敛，再切换不同车速查看自动增益调度与右侧单位圆极点位置。"
    );

    html += `
      <div class="toggle-row">
        <button class="toggle-pill ${state.subView === "iter" ? "is-active" : ""}" type="button" data-action="ch3-view" data-view="iter">① 观察 DARE 迭代收敛 (0→41 轮)</button>
        <button class="toggle-pill ${state.subView === "speed" ? "is-active" : ""}" type="button" data-action="ch3-view" data-view="speed">② 切换车速增益调度 v</button>
      </div>`;

    if (state.subView === "iter") {
      html += `
        <div class="toggle-row">
          ${iterChoices
            .map(
              (it) => `
            <button class="toggle-pill ${state.iterIdx === it ? "is-active" : ""}" type="button" data-action="ch3-iter" data-iter="${it}">
              iter = ${it}${it === 3 ? " (k₁苏醒!)" : it === 41 ? " (收敛)" : ""}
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
              <span class="preset-tab-sub">k₁=${sp.K[0].toFixed(3)} · k₃=${sp.K[2].toFixed(3)}</span>
            </button>`
            )
            .join("")}
        </div>`;
    }

    html += `
      <section class="panel-block">
        <p class="panel-label">观察右图单位圆并判断</p>
        <p class="prompt">离散系统无外扰时按 <code>x_{k+1} = (A - B·K) x_k</code> 演化。为什么右侧复平面上闭环特征值 <code>λ_i</code> 必须满足 <strong><code>|λ_i| &lt; 1</code>（落在单位圆内部）</strong> 才能保证误差归零？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.answer === "unit_disk" ? "is-correct" : ""}" type="button" data-action="ch3-answer" data-value="unit_disk">因为经过 k 拍后误差按 λ_i^k 演化：只有模长 |λ_i| &lt; 1 时，连乘 k 次才会像 0.9^k → 0 那样指数衰减；若 |λ_i| &gt; 1 则越乘越大发散！</button>
          <button class="choice ${state.answer === "outside" ? "is-wrong" : ""}" type="button" data-action="ch3-answer" data-value="outside">特征值模长越大代表收敛越快，应该落在单位圆外部</button>
        </div>
      </section>`;

    if (state.answer === null) {
      html += `
        <div class="hint-row">
          <button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button>
        </div>`;
    } else {
      const msg =
        "在巡航车速 <code>2.78 m/s</code> 下，开环矩阵 <code>A</code> 在 <code>z = 1.0</code> 处有一对重根（误差放任自流不会衰减）；经 41 轮 DARE 收敛求出 <code>K = [0.1468, 0.0147, 0.6406, 0.0600]</code> 后，闭环极点变为 <code>{0.905, 0.762, 0, 0}</code>，全部稳稳收进单位圆内部！点选上方 <code>iter = 1, 2, 3</code> 还能发现：因为转向要先传给航向再传给横向位移，位置增益 <code>k₁</code> 直到第 3 轮才从 0 苏醒！";
      if (state.answer === "unit_disk") {
        html += state.helpUsed
          ? callout("neutral", `<strong>离散时间渐近稳定的充要条件是谱半径 ρ(A-BK) &lt; 1。</strong>${msg}`)
          : callout("correct", `<strong>完全正确！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>若 |λ| = 1.2，仅 20 拍（2 秒）误差就会放大 1.2²⁰ ≈ 38 倍当场失控！必须严格满足 |λ| &lt; 1！</strong>${msg}`);
      }

      html += deepDiveHtml(
        "再深入一点：贝尔曼反向动态规划与车速自适应降增益",
        "切到“② 切换车速增益调度”观察：当车速从 <code>1.2 m/s</code> 升至 <code>6.0 m/s</code> 时，无需手工写 <code>1/v</code> 经验公式，<code>dlqr</code> 会因 <code>A[1,2]=v, B[3,0]=v/L</code> 变大（小转角即可产生大侧向移动）自动把位置增益 <code>k₁</code> 从 <code>0.346</code> 下调到 <code>0.059</code>，天然避免高速画龙！"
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

    const ch4 = DATA.chapter4_ff_fb;
    const revealed = state.prediction !== null;
    const curMode = ch4.modes.find((m) => m.key === state.modeKey) || ch4.modes[0];

    setScene({
      kicker: "二自由度转向控制律 · δ = atan2(L·κ, 1) + (-K·x)",
      title: revealed
        ? `${curMode.title} → 最大横向偏差 ${curMode.max_abs_e.toFixed(2)} m`
        : "42.5m 样条赛道急发卡弯（R = 0.57 m）：删掉前馈 ff 只靠 -K·x 能贴住弯心吗？",
      caption: "右上展示阿克曼几何过弯三角形 tan(ff) = L/R = L·κ，右下对比横向误差曲线。",
      legend: [
        { swatch: "swatch-ref", label: "三次样条参考线" },
        { swatch: "swatch-best", label: "ff + fb 完整双剑" },
        { swatch: "swatch-warn", label: "仅反馈 -Kx (无前馈)" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock(
      "先预测纯反馈控制在急弯上的稳态表现，再切换对比“前馈+反馈”“仅反馈”与“仅前馈”三条实跑轨迹。"
    );

    html += `
      <section class="panel-block">
        <p class="panel-label">先预测再揭示</p>
        <p class="prompt">右上角发卡急弯半径仅 <code>R = 0.566 m</code>（曲率 <code>κ = +1.765 m⁻¹</code>），几何上要求前轮左打 <strong><code>+41.4°</code></strong> 才能沿弧转弯。如果删掉前馈 <code>ff</code>，只保留最优反馈 <code>δ = -K·x</code>，会发生什么？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.prediction === "zero_err" ? "is-wrong" : ""}" type="button" data-action="ch4-predict" data-value="zero_err">依然能保持误差 x = 0 完美贴着弯心转过去</button>
          <button class="choice ${state.prediction === "curve_lag" ? "is-correct" : ""}" type="button" data-action="ch4-predict" data-value="curve_lag">必然大幅外甩！因为 x = 0 时 -K·0 = 0°（前轮直冲），车必须先甩出弯外攒出巨大误差 e，才能向 -K·x“讨来”转弯角！</button>
        </div>
      </section>`;

    if (!revealed) {
      html += `
        <div class="hint-row">
          <button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button>
        </div>`;
    } else {
      const msg =
        "实跑铁证：删掉 <code>ff</code> 后（切换查看 ② 仅反馈），车辆在急发卡弯处因缺少 <code>+41.4°</code> 预打角直接向外甩出 <strong><code>2.62 m</code></strong> 脱轨漏弯！反过来若删掉 <code>fb</code> 只留开环 <code>ff</code>（③ 仅前馈），起步角度差与离散积分微差无人修正，一路漂出 <code>20.98 m</code>——<strong>前馈管已知弯道几何，反馈管未知偏差扰动，双剑合璧缺一不可！</strong>";
      if (state.prediction === "curve_lag") {
        html += state.helpUsed
          ? callout("neutral", `<strong>纯误差反馈在非零曲率弯道上必然存在稳态跟踪滞后。</strong>${msg}`)
          : callout("correct", `<strong>一针见血！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>代入公式算一算：若 x = [0,0,0,0]ᵀ，那么 -K·x = 0°，方向盘一动不动怎么拐过半径 0.57m 的急弯呢？</strong>${msg}`);
      }

      html += `
        <div class="preset-tabs">
          ${ch4.modes
            .map(
              (m) => `
            <button class="preset-tab ${m.reached ? "" : "is-warn"} ${state.modeKey === m.key ? "is-active" : ""}" type="button" data-action="ch4-mode" data-key="${m.key}">
              <span class="preset-tab-title">${m.title}</span>
              <span class="preset-tab-sub">${m.sub}</span>
            </button>`
            )
            .join("")}
        </div>`;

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
      kicker: "五步闭环全流程实跑 · 42.5m 七路点三次样条赛道 (17.7s 完赛)",
      title: `${snap.label}：v=${snap.v.toFixed(2)}m/s · 误差 e=${(snap.x_vec[0] * 100).toFixed(1)}cm`,
      caption: "下方同步绘制曲率前馈 ff(t)、状态反馈 fb(t) 与合成转角 δ(t) 全程波形。",
      legend: [
        { swatch: "swatch-ff", label: "曲率前馈 ff(t)" },
        { swatch: "swatch-fb", label: "黎卡提反馈 fb(t)" },
        { swatch: "swatch-best", label: "LQR 闭环实走轨迹" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock(
      "推进 5 个关键赛段快照，对照上方车辆姿态与下方 ff(t) / fb(t) 波形，看清闭环中的主次协作。"
    );

    html += `
      <div class="preset-tabs five">
        ${ch5.snapshots
          .map(
            (s, i) => `
          <button class="preset-tab ${state.snapIdx === i ? "is-active" : ""}" type="button" data-action="ch5-snap" data-idx="${i}">
            <span class="preset-tab-title">${s.label}</span>
            <span class="preset-tab-sub">t=${s.t.toFixed(1)}s · δ=${s.delta_deg > 0 ? "+" : ""}${s.delta_deg.toFixed(1)}°</span>
          </button>`
          )
          .join("")}
      </div>

      <div class="inspect-card">
        <p class="inspect-title">${snap.label} (第 ${snap.step} 拍 / 共 ${ch5.total_steps} 拍)</p>
        <dl class="inspect-grid">
          <div><dt>样条曲率 κ / 车速 v</dt><dd>${snap.curv >= 0 ? "+" : ""}${snap.curv.toFixed(3)} m⁻¹ / ${snap.v.toFixed(2)} m/s</dd></div>
          <div><dt>前馈 ff + 反馈 fb</dt><dd>${snap.ff_deg >= 0 ? "+" : ""}${snap.ff_deg.toFixed(1)}° + (${snap.fb_deg >= 0 ? "+" : ""}${snap.fb_deg.toFixed(1)}°)</dd></div>
          <div><dt>横向误差 (e, ė)</dt><dd>${snap.x_vec[0].toFixed(3)}m, ${snap.x_vec[1].toFixed(2)}m/s</dd></div>
          <div><dt>航向误差 (θ_e, θ̇_e)</dt><dd>${snap.x_vec[2].toFixed(1)}°, ${snap.x_vec[3].toFixed(1)}°/s</dd></div>
        </dl>
      </div>`;

    html += `
      <section class="panel-block">
        <p class="panel-label">读图判断</p>
        <p class="prompt">点击 <code>③ 发卡急弯峰值 (t=10.7s)</code> 并观察底部波形：在正常巡航过弯阶段（<code>4s ~ 17s</code>），为什么琥珀色前馈 <code>ff(t)</code> 承担了高达 <code>+40.1°</code> 的主转角，而蓝色反馈 <code>fb(t)</code> 仅需微调 <code>-1.5°</code>？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.answer === "division_of_labor" ? "is-correct" : ""}" type="button" data-action="ch5-answer" data-value="division_of_labor">因为 CubicSpline2D 已知解析曲率 κ(s)，ff 提前精准抵消了道路弯曲所需的稳态打角；fb 只需修补小角度近似与离散步长带来的厘米级残差，负担极轻！</button>
          <button class="choice ${state.answer === "fb_broken" ? "is-wrong" : ""}" type="button" data-action="ch5-answer" data-value="fb_broken">因为进入弯道后 dlqr 停止工作了，增益 K 变成了 0</button>
        </div>
      </section>`;

    if (state.answer === null) {
      html += `
        <div class="hint-row">
          <button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button>
        </div>`;
    } else {
      const msg =
        "在 <code>t = 0.2 s</code> 起步瞬间，因初始车头（<code>0°</code>）与赛道起点切线（<code>-28.6°</code>）不对齐，反馈 <code>fb = -25.5°</code> 挺身而出迅速掰正车头；一旦汇入样条轨道，<code>ff</code> 接管弯道大轮廓、<code>fb</code> 守住厘米级精度，全程 42.5 米均方根误差仅 <strong><code>11.1 cm</code></strong>！";
      if (state.answer === "division_of_labor") {
        html += state.helpUsed
          ? callout("neutral", `<strong>已知几何交给前馈，未知扰动交给反馈。</strong>${msg}`)
          : callout("correct", `<strong>透彻！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>看面板里的 K 依然是 [0.147, 0.015, 0.641, 0.060]！fb 之所以很小，恰恰是因为误差已经被压制在厘米级啦！</strong>${msg}`);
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
        <p class="eyebrow">路径跟踪控制演进 · LQR 规则卡</p>
        <h2 id="summary-title">LQR 最优转向控制的四句话</h2>
        <ol class="summary-list">
          <li><strong>四维状态加阻尼：</strong><code>x = [e, ė, θ_e, θ̇_e]ᵀ</code> 同时捕获偏差与变化率，兼具弹簧拉力与防超调阻尼。</li>
          <li><strong>Q / R 天平解黎卡提：</strong>用 <code>Q</code> 严控误差、用 <code>R</code> 珍惜舵量，经 DARE 反向迭代解析求出把极点收进单位圆的唯一最优增益 <code>K</code>。</li>
          <li><strong>前馈扛弯·反馈修偏：</strong><code>δ = atan2(L·κ, 1) - K·x</code>，前馈消除弯道稳态滞后，反馈肃清残余偏差。</li>
          <li><strong>洞悉边界迈向 MPC：</strong>标准 LQR 无未来弯道多步预瞄且在优化外硬裁剪 <code>±45°</code> 限幅；融入预测时域与显式不等式约束即为现代 <strong>MPC</strong>！</li>
        </ol>

        <table class="compare-table" aria-label="路径跟踪四代算法对比">
          <thead>
            <tr><th>控制器</th><th>核心输入</th><th>参数机制</th><th>核心边界</th></tr>
          </thead>
          <tbody>
            <tr><td><strong>Pure Pursuit</strong></td><td>后轴 → 前视弦点</td><td>经验前视距 Ld</td><td>长前视急弯易切角</td></tr>
            <tr><td><strong>Stanley</strong></td><td>前轴 e + θ_e</td><td>手工单增益 k</td><td>无误差速率阻尼，高 k 易抖振</td></tr>
            <tr><td><strong>LQR (本课)</strong></td><td>四维 x + 曲率 κ</td><td>Q/R 黎卡提最优 K</td><td>无多步预瞄，无显式限幅/避障约束</td></tr>
            <tr><td><strong><a class="inline-link" href="../mpc-speed-steer/index.html" data-external="true">MPC (第17课)</a></strong></td><td>未来 N 步参考轨</td><td>滚动 QP 在线优化</td><td>显式纳入限幅与配速，算力要求更高</td></tr>
          </tbody>
        </table>

        <p class="next-lesson">
          <strong>下一步：</strong>进入第 17 课 <a class="inline-link" href="../mpc-speed-steer/index.html" data-external="true">MPC 模型预测速度与转向控制 →</a>，亲眼见证带前瞻与硬约束的凸 QP 如何在同一条 25km/h 发卡急弯上把 6.76m 脱轨压回 22.1cm 稳稳完赛！<br>
          <strong>关联课程回顾：</strong><br>
          • 路径跟踪四重奏：<a class="inline-link" href="../pure-pursuit/index.html" data-external="true">3. Pure Pursuit</a> → <a class="inline-link" href="../stanley/index.html" data-external="true">4. Stanley</a> → <strong>16. LQR 最优转向控制（本课）</strong> → <a class="inline-link" href="../mpc-speed-steer/index.html" data-external="true">17. MPC 速度与转向控制</a><br>
          • 滚动时域与局部避障：<a class="inline-link" href="../dwa/index.html" data-external="true">15. DWA 动态窗口法</a> · 全局规划：<a class="inline-link" href="../dijkstra/index.html" data-external="true">1. Dijkstra</a> · <a class="inline-link" href="../a-star/index.html" data-external="true">2. A*</a> · <a class="inline-link" href="../rrt-star/index.html" data-external="true">6. RRT*</a><br>
          • 状态估计与 SLAM：<a class="inline-link" href="../ekf/index.html" data-external="true">7. EKF</a> · <a class="inline-link" href="../particle-filter/index.html" data-external="true">8. 粒子滤波</a> · <a class="inline-link" href="../lidar-to-grid-map/index.html" data-external="true">9. 栅格建图</a> · <a class="inline-link" href="../ekf-slam/index.html" data-external="true">10~14. SLAM 全系五课</a>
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
      kicker: "单变量受控实验与能力边界 · Q/R 权重天平与高速执行器饱和",
      title: revealed
        ? `${cur.title} → ${cur.reached ? `RMSE ${(cur.rmse_e * 100).toFixed(1)}cm` : `饱和 ${cur.sat_count} 拍脱轨!`}`
        : "从入弯偏移 (-1.25m, -18°) 出发：Q/R 怎样塑造控制性格？高速急弯为何触发边界？",
      caption: "下方显示实际前轮转角 δ(t) 与 ±45° 机械硬限幅红虚线的触碰情况。",
      legend: [
        { swatch: "swatch-best", label: "均衡基线 (Q=I₄, R=1)" },
        { swatch: "swatch-fb", label: "实验对照轨迹" },
        { swatch: "swatch-warn", label: "25km/h 饱和脱轨轨迹" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock(
      "先预测 25 km/h 高速冲入发卡急弯时标准 LQR 的表现，再切换四组受控实验，打通迈向 MPC 的设计逻辑。"
    );

    html += `
      <section class="panel-block">
        <p class="panel-label">先预测再揭示</p>
        <p class="prompt">已知发卡弯处仅几何前馈就需 <code>+41.4°</code>（紧贴 <code>±45°</code> 物理死区）。若把目标车速从 <code>10 km/h</code> 猛提至 <code>25 km/h</code>，而标准 LQR 仍只看车轮正下方当前点、不在优化内考虑限幅，会发生什么？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.prediction === "auto_brake" ? "is-wrong" : ""}" type="button" data-action="ch6-predict" data-value="auto_brake">LQR 会自动提前 5 米预见到急弯并主动把方向盘控制在限幅以内</button>
          <button class="choice ${state.prediction === "saturate_blowout" ? "is-correct" : ""}" type="button" data-action="ch6-predict" data-value="saturate_blowout">入弯前毫无预警预打舵，扎进急弯后连续顶死 ±45° 机械限幅（线性最优假设失效），因物理转弯半径不足被惯性甩出赛道！</button>
        </div>
      </section>`;

    if (!revealed) {
      html += `
        <div class="hint-row">
          <button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button>
        </div>`;
    } else {
      const msg =
        "实测揭晓：在 <code>25 km/h</code> 下（④ 高速边界），前轮连续 <strong><code>32 拍</code></strong> 死死顶在 <code>+45°</code> 机械上限上，外甩达 <strong><code>6.76 m</code></strong> 脱轨！切换 ①②③ 还能清晰看到 <code>Q / R</code> 天平的威力：重罚误差 <code>Q_e=40, R=0.05</code> 将汇入时间从 <code>3.0 s</code> 砍半至 <strong><code>1.4 s</code></strong>（<code>RMSE 21.1 cm</code>），代价是方向盘累计摆动激增至 <code>50.8 rad</code>；而重罚打舵 <code>R=500</code> 全程零饱和、极其柔顺，但汇入变慢、误差升至 <code>35.4 cm</code>。";
      if (state.prediction === "saturate_blowout") {
        html += state.helpUsed
          ? callout("neutral", `<strong>无前瞻单点反馈叠加执行器饱和会破坏线性最优性。</strong>${msg}`)
          : callout("correct", `<strong>判断精准！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>标准 LQR 只读当前最近点 ck[ind]，根本没往前看！撞进急弯顶死 ±45° 限幅后当场甩出 6.76m！</strong>${msg}`);
      }

      html += `
        <div class="preset-tabs">
          ${ch6.cases
            .map(
              (c) => `
            <button class="preset-tab ${c.reached ? "" : "is-warn"} ${state.caseKey === c.key ? "is-active" : ""}" type="button" data-action="ch6-case" data-key="${c.key}">
              <span class="preset-tab-title">${c.title}</span>
              <span class="preset-tab-sub">${c.sub}</span>
            </button>`
            )
            .join("")}
        </div>

        <div class="inspect-card">
          <p class="inspect-title">${cur.title} 实跑指标</p>
          <dl class="inspect-grid">
            <div><dt>完赛状态 / 汇入时间</dt><dd><strong>${cur.reached ? "✓ 完赛" : "✗ 急弯脱轨"}</strong> / ${cur.settle_t !== null ? `${cur.settle_t}s` : "—"}</dd></div>
            <div><dt>全程横向 RMSE / 极值</dt><dd>${(cur.rmse_e * 100).toFixed(1)} cm / ${cur.max_abs_e.toFixed(2)} m</dd></div>
            <div><dt>打舵能量 ∫δ²dt / 总摆动</dt><dd>${cur.steer_energy.toFixed(3)} / ${cur.steer_tv.toFixed(1)} rad</dd></div>
            <div><dt>触发 ±45° 饱和拍数</dt><dd>${cur.sat_count} 拍</dd></div>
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
