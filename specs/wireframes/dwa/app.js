/* Interactive state & six-chapter guided flow for the DWA wireframe.
 * Zero persistence: no localStorage/sessionStorage writes; reload returns to Overview.
 */
(() => {
  "use strict";

  const DATA = window.DWA_WIREFRAME;
  const DRAW = window.DwaDraw;

  const RULE_STEPS = [
    "动态窗口裁剪：dw = Vs ∩ Vd 锁定可达速度",
    "前向圆弧推演：predict_trajectory 模拟 3.0s",
    "三项代价择优：min (J_goal + J_speed + J_obs)",
    "滚动闭环执行：仅走 dt=0.1s 立即重算",
  ];

  const CHAPTERS = [
    {
      id: "velocity_space_arc_mapping",
      shortTitle: "速度空间 (v, ω) 与圆弧簇",
      title: "换个空间想问题：从位置折线 (x, y) 到速度控制空间 (v, ω) 圆弧簇",
      question: "A* 找格子、RRT 连折线，为什么 DWA 不在地面上连线，而是去二维速度面板 (v, ω) 里挑一个点？",
      hint: "依次点击右侧速度盘上的 ①~⑤ 号控制点（特别是 ④ 原地旋转与 ⑤ 倒车弧），看每个 (v, ω) 点在左图地面上长出什么形状！",
      check: {
        prompt: "对比全局规划器产出的几何折线与 DWA 在 (v, ω) 空间直接采样的圆弧簇，DWA 的候选轨迹有什么天然执行优势？",
        options: [
          "轨迹由直角折线组成，需要底盘车轮横向平移",
          "每一条候选轨迹都是严格通过运动学模型 motion(x, u, dt) 推演出的光滑圆弧，且指令直接就是电机可执行的 (v, ω) 速度对",
          "完全不需要传感器检测障碍物",
        ],
        answer: 1,
        explanation:
          "把搜索空间直接设在控制输入空间 (v, ω) 上，意味着选出来的最优解天生就是底盘电机这一拍就能直接响应的速度指令！",
      },
    },
    {
      id: "dynamic_window_clipping",
      shortTitle: "动态窗口 dw = Vs ∩ Vd 裁剪",
      title: "为什么叫“动态窗口”（calc_dynamic_window）？硬件极值 Vs 与电机惯性 Vd 的交集",
      question: "整张硬件速度盘 Vs 有 120,000 个采样格点！但电机在短短 dt = 0.1s 内真能从静止瞬间跳到 1.0 m/s 吗？",
      hint: "依次切换“① 起步静止”“② 巡航左转”与“③ 贴近极速边界”，观察左下角放大镜里绿色交集小窗 dw 的位置与格点数变化！",
      check: {
        prompt: "如果机器人的最大线加速度 max_accel 从 0.2 m/s² 升级为更强劲的 0.8 m/s²（其他参数不变），单拍动态窗口 dw 的横向速度跨度会怎样变化？",
        options: [
          "缩小为原来的四分之一",
          "横向跨度 2 · max_accel · dt 扩大为原来的 4 倍（从 ±0.02 m/s 拓宽至 ±0.08 m/s），机器人单拍加减速更敏捷，需评估的候选圆弧数也同步增加",
          "没有任何变化",
        ],
        answer: 1,
        explanation:
          "Vd = [v - a_max·dt, v + a_max·dt] 直接把电机的推重比与转动惯量化为了速度空间窗口的尺寸！",
      },
    },
    {
      id: "three_term_cost_hit_test",
      shortTitle: "画布点选：三项代价选最优弧",
      title: "画布点选预测：四条命运各异的 3 秒预测圆弧，三把标尺 J 会选谁？",
      question: "机器人逼近前方障碍桩，伸出弧 A ~ 弧 D 四条 3 秒候选圆弧——直接点击画布上的圆弧末端，预测谁的总代价 final_cost 最低！",
      hint: "先看红色 1.0m 安全膨胀圈排除碰障弧，再比较擦边弧的 1/min_r 倒数斥力与绕远慢速弧的朝向/速度代价！",
      check: {
        prompt: "查看源码 calc_obstacle_cost：除了对 r <= robot_radius 返回 float('Inf') 一票否决外，为什么对未碰撞的安全轨迹还要返回 1.0 / min_r 而不是 0？",
        options: [
          "如果安全轨迹一律返回 0，机器人就会紧贴着障碍物 1.001m 极限擦边行驶，稍有打滑就会撞上；1 / min_r 软排斥项能主动把轨迹推离障碍留出安全余量",
          "为了让机器人尽量紧贴障碍物摩擦前进",
          "因为 Python 不支持返回浮点数 0.0",
        ],
        answer: 0,
        explanation:
          "硬约束 ∞ 划定生死红线，软势场 1 / min_r 塑造优雅安全缓冲带——看本例中弧 B 正是因为贴得太近（1.11m）被 1/min_r 罚分而输给了更稳健的弧 A！",
      },
    },
    {
      id: "footprint_and_anti_stuck",
      shortTitle: "圆形 vs 矩形包络与防抱死",
      title: "车体几何包络（circle vs rectangle 穿窄门）与零速对称防抱死机制",
      question: "真实小车明明只有 0.5m 宽、1.2m 长，如果偷懒拿直径 2.0m 的外接大圆代表它，面对 1.70m 宽的双柱门洞会冤死吗？",
      hint: "切换“① 圆形包络 (直径 2.0m)”与“② 矩形车身 (1.2m × 0.5m)”，对比门前受阻与局部系判碰丝滑穿门！",
      check: {
        prompt: "在 calc_obstacle_cost 的矩形判碰代码中，为什么要先算 local_ob = (ob - pos) @ R(yaw) 把障碍物坐标变换到车体局部坐标系？",
        options: [
          "因为在车体自身坐标系下，斜置旋转的车身变回了正放的轴对齐矩形，只需检查 -L/2 <= lx <= L/2 且 -W/2 <= ly <= W/2 四条不等式即可极速精确判碰",
          "为了把障碍物永久移动到地图外面",
          "矩形碰撞检测与车头朝向角 yaw 无关",
        ],
        answer: 0,
        explanation:
          "把旋转的车身变成静止参考系、反过来旋转障碍点，是移动机器人与自动驾驶碰撞检测中最经典的坐标变换技巧！",
      },
    },
    {
      id: "receding_horizon_closed_loop",
      shortTitle: "滚动时域闭环：看 3s 走 0.1s",
      title: "滚动时域闭环（Receding Horizon）：每拍看远 3.0 秒，脚下只走 0.1 秒！",
      question: "每拍既然已经算出了长达 3.0 秒（31 步）的最佳绿弧线，为什么只执行头 0.1 秒就立刻推翻重算？",
      hint: "依次点击 0.0s → 5.8s → 11.6s → 17.4s → 23.2s 五个时刻快照，对照上方绿弧扇面摆动与下方 v(t), ω(t) 曲线！",
      check: {
        prompt: "观察下方青色线速度曲线 v(t)：机器人从 t=0s 的静止 0.0 m/s 爬升到满速 1.0 m/s 整整用了 5.0 秒（斜率恒定）。这直接受哪个参数限制？",
        options: [
          "受 to_goal_cost_gain = 0.15 限制",
          "受 max_accel = 0.2 m/s² 限制：每拍 dt=0.1s 动态窗口最多允许提速 0.02 m/s，累计 50 拍（5.0s）平顺加速至 1.0 m/s，绝无速度阶跃跳变",
          "受 robot_radius = 1.0 m 限制",
        ],
        answer: 1,
        explanation:
          "这正是 DWA 相比纯几何规划器的标志性品质：产出的速度曲线天然连续可导、严守电机最大加速度斜率！",
      },
    },
    {
      id: "weights_and_u_trap_boundary",
      shortTitle: "权重天平与 U 型死胡同边界",
      title: "代价权重天平、短视风险与 U 型死胡同陷阱——15 课全栈导航大合流！",
      question: "如果前往终点 (10, 10) 的直线半路上横着一堵开口朝下的 U 型凹墙，只有 3 秒视野的纯局部 DWA 能自己绕出去吗？",
      hint: "先做出预测，再自由切换“均衡默认”“激进贴障”“短视急拐”与“U 型死胡同陷阱（含蓝色全局规划引导线）”！",
      check: {
        prompt: "在工业级移动机器人（如 ROS Navigation / Nav2 导航栈）中，怎样彻底解决第 ④ 组实验暴露的“纯局部 DWA 困死在 U 型凹障碍”问题？",
        options: [
          "把车速调高十倍直接撞穿墙壁",
          "采用“全局规划器 + 局部控制器”双层架构：由 A* / Dijkstra / RRT* 基于全局地图规划绕开 U 型墙的路径，截取前方局部路径点作为 DWA 的滚动子目标",
          "把障碍物代价权重设为 0",
        ],
        answer: 1,
        explanation:
          "全局规划管“不迷路、破拓扑死胡同”，局部 DWA 管“守动力学、避突发障碍”——全平台 15 门核心课在此完美合龙为一套完整的自主机器人大脑！",
      },
    },
  ];

  function createInitialChapterStates() {
    return [
      {
        sampleIdx: 1, // Fast left arc
        answer: null,
        helpUsed: false,
        hintOpen: false,
        checkChoice: null,
        checkRevealed: false,
      },
      {
        presetIdx: 1, // Cruise turn (320 candidates)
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
        robotType: "rectangle",
        answer: null,
        helpUsed: false,
        hintOpen: false,
        checkChoice: null,
        checkRevealed: false,
      },
      {
        snapIdx: 2, // Mid-run t = 11.6s
        answer: null,
        helpUsed: false,
        hintOpen: false,
        checkChoice: null,
        checkRevealed: false,
      },
      {
        caseKey: "u_trap",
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
        feedback = `<div class="check-feedback">${callout("wrong", "<strong>再想一想：</strong>对照左侧动态窗口尺寸、安全圆弧代价与车体包络，可重选或点“先看解释”。")}</div>`;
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
    if (index === 0) return 1;
    if (index === 1) return 0;
    if (index === 2 || index === 3) return 2;
    return 3;
  }

  function renderRuleRail(stepIdx) {
    dom.ruleRail.innerHTML =
      `<span class="rule-rail-title">DWA 主循环</span>` +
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

    const ch1 = DATA.chapter1_mapping;
    const cur = ch1.samples[state.sampleIdx] || ch1.samples[1];

    setScene({
      kicker: "predict_trajectory 双域映射 · 左图物理空间 (x, y) ↔ 右图控制空间 (v, ω)",
      title: "速度盘上的每一个点 (v, ω)，都对应地面上一条曲率半径 R = |v / ω| 的 3 秒圆弧！",
      caption: "右图虚线框为机器人硬件总速度范围 Vs。",
      legend: [
        { swatch: "swatch-best", label: "当前选中 3.0s 预测圆弧" },
        { swatch: "swatch-vs", label: "硬件速度范围 Vs" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock("切换 5 组典型速度指令 (v, ω)，观察线速度与角速度如何共同决定地面轨迹的弯急、长短与进退。");

    const circledNums = ["①", "②", "③", "④", "⑤"];
    html += `
      <div class="preset-tabs">
        ${ch1.samples
          .map(
            (s, i) => `
          <button class="preset-tab ${state.sampleIdx === i ? "is-active" : ""}" type="button" data-action="ch1-sample" data-idx="${i}">
            <span class="preset-tab-title">${circledNums[i]} v=${s.v.toFixed(2)}, ω=${s.omega_deg >= 0 ? "+" : ""}${s.omega_deg}°/s</span>
            <span class="preset-tab-sub">${s.label.split(" (")[0]}</span>
          </button>`
          )
          .join("")}
      </div>

      <div class="inspect-card">
        <p class="inspect-title">当前采样点（${cur.label}）3.0s 推演结果</p>
        <dl class="inspect-grid">
          <div><dt>线速度 v / 角速度 ω</dt><dd>${cur.v.toFixed(2)} m/s / ${cur.omega_deg >= 0 ? "+" : ""}${cur.omega_deg.toFixed(1)}°/s</dd></div>
          <div><dt>理论转弯半径 R = |v/ω|</dt><dd>${cur.turn_radius_m === null ? "∞ (直线)" : `${cur.turn_radius_m.toFixed(3)} m`}</dd></div>
          <div><dt>3.0s 末端坐标 (x, y)</dt><dd>(${cur.end_pose[0].toFixed(2)}, ${cur.end_pose[1].toFixed(2)})</dd></div>
          <div><dt>3.0s 末端航向角 yaw</dt><dd>${cur.end_pose[2].toFixed(1)}° (初值 22.5°)</dd></div>
        </dl>
      </div>`;

    const answered = state.answer !== null;
    html += `
      <section class="panel-block">
        <p class="panel-label">曲率几何判断</p>
        <p class="prompt">保持前进线速度 <code>v = 0.60 m/s</code> 不变，如果把角速度 <code>|ω|</code> 增大为原来的 <strong>2 倍</strong>，地面上这条 3 秒预测圆弧会发生什么变化？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.answer === "wider" ? "is-wrong" : ""}" type="button" data-action="ch1-answer" data-value="wider">转弯半径扩大为 2 倍，圆弧变得更平缓</button>
          <button class="choice ${answered ? "is-correct" : ""}" type="button" data-action="ch1-answer" data-value="tighter">转弯半径 R = |v / ω| 缩小一半，圆弧弯得更急（3 秒内转过的圆心角翻倍）！</button>
        </div>
      </section>`;

    if (!answered) {
      html += `<div class="hint-row"><button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button></div>`;
    } else {
      const msg =
        "注意④号点（<code>v = 0, ω = +38°/s</code>）：当线速度降为 0 时，转弯半径缩为 <code>0</code>，差速底盘可以在狭窄死角原地转向寻找出路——这是阿克曼汽车底盘做不到的灵活优势！";
      if (state.answer === "tighter") {
        html += state.helpUsed
          ? callout("neutral", `<strong>曲率 κ = ω / v 与角速度成正比。</strong>${msg}`)
          : callout("correct", `<strong>直觉精准！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>ω 在分母上！转得越快（|ω| 越大），转弯半径 R = |v / ω| 越小、弯越急！</strong>${msg}`);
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

    const ch2 = DATA.chapter2_window;
    const preset = ch2.presets[state.presetIdx] || ch2.presets[1];

    setScene({
      kicker: "calc_dynamic_window 核心机制 · 120,000 格全局盘 → 320 格可达小窗",
      title: "硬件极值框 Vs 与单拍电机能力框 Vd 求交集：既守住物理惯性，又提速 375 倍！",
      caption: "左下角放大镜展示当前绿色小窗 dw 内部的离散采样格点。",
      legend: [
        { swatch: "swatch-vs", label: "硬件规格窗 Vs" },
        { swatch: "swatch-vd", label: "单拍电机可达窗 Vd" },
        { swatch: "swatch-dw", label: "交集动态窗口 dw" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock("切换三种实时车速状态，观察动态窗口如何随当前速度移动并在触碰硬件极值时自动削平。");

    html += `
      <div class="preset-tabs three">
        ${ch2.presets
          .map(
            (p, i) => `
          <button class="preset-tab ${state.presetIdx === i ? "is-active" : ""}" type="button" data-action="ch2-preset" data-idx="${i}">
            <span class="preset-tab-title">${p.title.split(" (")[0]}</span>
            <span class="preset-tab-sub">仅 ${p.n_candidates} 个候选格</span>
          </button>`
          )
          .join("")}
      </div>

      <div class="inspect-card">
        <p class="inspect-title">${preset.title} 窗口裁剪账本（dt = 0.1s）</p>
        <dl class="inspect-grid">
          <div><dt>电机可达 Vd 范围</dt><dd>[${preset.vd[0].toFixed(2)}, ${preset.vd[1].toFixed(2)}] × [${preset.vd[2].toFixed(0)}°, ${preset.vd[3].toFixed(0)}°]</dd></div>
          <div><dt>交集动态窗口 dw</dt><dd>[${preset.dw[0].toFixed(2)}, ${preset.dw[1].toFixed(2)}] × [${preset.dw[2].toFixed(0)}°, ${preset.dw[3].toFixed(0)}°]</dd></div>
          <div><dt>全盘 Vs 离散总格数</dt><dd>${ch2.total_vs_grid.toLocaleString()} 个 (不可实时算)</dd></div>
          <div><dt>裁剪后本拍评估格数</dt><dd><strong>${preset.n_candidates} 个</strong> (压缩 ${Math.round(ch2.total_vs_grid / preset.n_candidates)}×!)</dd></div>
        </dl>
      </div>`;

    const answered = state.answer !== null;
    html += `
      <section class="panel-block">
        <p class="panel-label">物理与算力双赢判断</p>
        <p class="prompt">如果不做 <code>Vd</code> 裁剪，直接在整个 <code>Vs = [-0.5, 1.0] × [-40°, +40°]</code> 里挑最优速度下发给机器人，除了慢 375 倍以外还会发生什么严重后果？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.answer === "nothing_bad" ? "is-wrong" : ""}" type="button" data-action="ch2-answer" data-value="nothing_bad">没有任何后果，机器人会完美走出预测的那条圆弧</button>
          <button class="choice ${answered ? "is-correct" : ""}" type="button" data-action="ch2-answer" data-value="physics_lie">预测与现实严重脱节！例如车当前正以 1.0 m/s 狂奔，算法却假想下一拍能瞬移到 -0.5 m/s 倒车避障——电机受最大减速度限制根本刹不住，现实中直接撞上障碍物！</button>
        </div>
      </section>`;

    if (!answered) {
      html += `<div class="hint-row"><button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button></div>`;
    } else {
      const msg =
        "“绝不制定电机在 0.1 秒内做不到的白日梦计划！”——这就是动态窗口 <code>dw = Vs ∩ Vd</code> 既快又安全的灵魂所在！";
      if (state.answer === "physics_lie") {
        html += state.helpUsed
          ? callout("neutral", `<strong>Vd 保证了每条被评估轨迹都符合真实电机加减速能力。</strong>${msg}`)
          : callout("correct", `<strong>切中要害！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>有质量有惯性的车不可能在 0.1s 内从满速正转瞬移到倒车！忽视惯性会导致预测轨迹变成假象！</strong>${msg}`);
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
    const { ctx, width, height } = DRAW.prepareCanvas(dom.sceneCanvas);
    DRAW.drawChapter3(ctx, { x: 0, y: 0, w: width, h: height }, state);

    const ch3 = DATA.chapter3_hit_test;
    const revealed = state.pickedId !== null;
    const cA = ch3.candidates[0];
    const cB = ch3.candidates[1];

    setScene({
      kicker: "calc_control_and_trajectory 三项代价博弈 · 画布直接点选",
      title: "直接点击画布圆弧末端（弧 A ~ 弧 D）：综合朝向、车速与避障，谁会胜出？",
      caption: "红虚线圆为障碍物按车体半径 r=1.0m 膨胀出的碰撞禁区。",
      legend: [
        { swatch: "swatch-best", label: "最优胜出圆弧" },
        { swatch: "swatch-collide", label: "闯入安全圈 (J=∞)" },
        { swatch: "swatch-ob", label: "障碍桩与 1.0m 膨胀禁区" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock("直接点击画布上的弧 A、弧 B、弧 C 或弧 D，拆解三项代价 J = J_goal + J_speed + J_obs 的评分权衡。");

    html += `
      <div class="choice-row">
        ${ch3.candidates
          .map((c) => {
            let cls = "choice";
            if (revealed) {
              if (c.id === ch3.best_id) cls += " is-correct";
              else if (c.id === state.pickedId) cls += " is-wrong";
            }
            return `<button class="${cls}" type="button" data-action="ch3-pick" data-id="${c.id}">${c.label}</button>`;
          })
          .join("")}
      </div>`;

    if (!revealed) {
      html += `<div class="hint-row"><button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button></div>`;
    } else {
      const msg =
        `<strong>弧 A</strong> 以总代价 <strong>${cA.final_cost.toFixed(3)}</strong> 夺冠！对比四条弧的命运：<strong>弧 C</strong> 闯入 <code>(4, 2)</code> 的 <code>1.0m</code> 禁区（最近距 <code>0.61m</code>），触发 <code>ob_cost = ∞</code> 一票否决；<strong>弧 B</strong> 虽然方向最直（<code>J_goal = 0.038</code>），但离障碍仅 <code>1.11m</code> 擦边掠过，被 <code>1/min_r = 0.900</code> 推高至 <code>${cB.final_cost.toFixed(3)}</code>；<strong>弧 D</strong> 急转绕太远且车速慢，总分 <code>1.357</code> 垫底！`;

      if (state.pickedId === ch3.best_id) {
        html += state.helpUsed
          ? callout("neutral", `<strong>最优圆弧在安全余量、目标对准与前进速度间取得最佳平衡。</strong>${msg}`)
          : callout("correct", `<strong>判断神准！</strong>${msg}`);
      } else if (state.pickedId === "Arc_C") {
        html += callout("wrong", `<strong>弧 C 撞进红色 1.0m 安全膨胀圈啦（min_r = 0.61m <= 1.0m），代价为无穷大 ∞ 直接淘汰！</strong><br>${msg}`);
      } else if (state.pickedId === "Arc_B") {
        html += callout("wrong", `<strong>差一点点！弧 B 方向虽直，但紧贴禁区边缘（1.11m），障碍斥力项 1/min_r = 0.900 让它以 1.168 惜败给弧 A (1.126)！</strong><br>${msg}`);
      } else {
        html += callout("wrong", `<strong>弧 D 转得太猛偏离了目标方向，而且车速降到了 0.55 m/s，综合代价高达 1.357！</strong><br>${msg}`);
      }

      html += `
        <div class="inspect-card">
          <p class="inspect-title">四条候选圆弧三项加权代价明细表</p>
          <dl class="inspect-grid">
            ${ch3.candidates
              .map(
                (c) => `
              <div>
                <dt>${c.id.replace("Arc_", "弧 ")} (min_r=${c.min_dist_m.toFixed(2)}m)</dt>
                <dd>${
                  c.collides
                    ? `${c.to_goal_cost}+${c.speed_cost}+<strong>∞ = ∞</strong>`
                    : `${c.to_goal_cost}+${c.speed_cost}+${c.ob_cost} = <strong>${c.final_cost.toFixed(3)}</strong>`
                }</dd>
              </div>`
              )
              .join("")}
          </dl>
        </div>`;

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

    const ch4 = DATA.chapter4_footprints;
    setScene({
      kicker: "RobotType.circle vs RobotType.rectangle · 双柱窄门 1.70m 通行实测",
      title: "外接大圆 (直径 2.0m) 被卡在门外 vs 局部系矩形车身 (宽 0.5m) 17.0s 丝滑穿门！",
      caption: "切换两种车体模型观察几何包络对窄通道可行性的决定性影响。",
      legend: [
        { swatch: "swatch-best", label: "矩形车身穿门轨迹" },
        { swatch: "swatch-collide", label: "圆形包络受阻边界" },
        { swatch: "swatch-ob", label: "1.70m 双柱窄门障碍" },
        { swatch: "swatch-goal", label: "目标点 (10, 10)" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock("切换圆形包络与矩形车身包络，对比窄门通过性并理解源码中的零速防抱死规则。");

    html += `
      <div class="preset-tabs">
        <button class="preset-tab is-warn ${state.robotType === "circle" ? "is-active" : ""}" type="button" data-action="ch4-type" data-type="circle">
          <span class="preset-tab-title">① RobotType.circle</span>
          <span class="preset-tab-sub">直径 2.0m &gt; 1.70m · 门前卡死!</span>
        </button>
        <button class="preset-tab ${state.robotType === "rectangle" ? "is-active" : ""}" type="button" data-action="ch4-type" data-type="rectangle">
          <span class="preset-tab-title">② RobotType.rectangle ★</span>
          <span class="preset-tab-sub">车宽 0.5m · ${ch4.rectangle.sim_time}s 直穿窄门!</span>
        </button>
      </div>

      <div class="inspect-card">
        <p class="inspect-title">1.70m 窄门双构型实跑对比（gain_ob = 0.35）</p>
        <dl class="inspect-grid">
          <div><dt>双柱门洞净间距</dt><dd>${ch4.gate_width_m.toFixed(3)} m</dd></div>
          <div><dt>圆形包络 (r=1.0m) 结果</dt><dd>受阻未达 (35.0s 挡于门外)</dd></div>
          <div><dt>矩形包络 (1.2×0.5m) 结果</dt><dd><strong>${ch4.rectangle.sim_time} s 顺利抵达!</strong></dd></div>
          <div><dt>矩形穿门路径总长</dt><dd>${ch4.rectangle.path_len.toFixed(2)} m (两侧各留 0.6m)</dd></div>
        </dl>
      </div>`;

    const answered = state.answer !== null;
    html += `
      <section class="panel-block">
        <p class="panel-label">源码防抱死补丁判断</p>
        <p class="prompt">看源码第 154–160 行：当选出的 <code>|best_u[0]| &lt; 0.001</code> 且当前车速 <code>|x[3]| &lt; 0.001</code> 时，程序强行令 <code>best_u[1] = -config.max_delta_yaw_rate</code>（原地右转）。这行代码防止什么极端情况？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.answer === "save_power" ? "is-wrong" : ""}" type="button" data-action="ch4-answer" data-value="save_power">为了在到达终点后原地跳舞庆祝</button>
          <button class="choice ${answered ? "is-correct" : ""}" type="button" data-action="ch4-answer" data-value="break_symmetry">打破“三点一线对称死锁”！当车正对一颗障碍物停住、且目标恰好在障碍物正后方（航向差 = 0°）时，前进撞障、转头反而增大航向角代价，(v=0, ω=0) 会成为局部最优让车永远发呆；强行注入右转角速度即可偏开车头破局绕过！</button>
        </div>
      </section>`;

    if (!answered) {
      html += `<div class="hint-row"><button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button></div>`;
    } else {
      const msg =
        "仓库测试文件 <code>tests/test_dynamic_window_approach.py</code> 里专门有一条 <code>test_stuck_main()</code> 单元测试，验证的正是这行防抱死脱困代码！";
      if (state.answer === "break_symmetry") {
        html += state.helpUsed
          ? callout("neutral", `<strong>对称零速死点需主动注入角速度破缺。</strong>${msg}`)
          : callout("correct", `<strong>洞察入微！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>这是局部避障器最容易踩的“正对障碍零速发呆”坑！强转车头才能打破左右对称死锁！</strong>${msg}`);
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
      kicker: "main() 滚动时域闭环全记录 · 233 拍 (23.3s) 连续穿梭",
      title: "每拍向前推演 3.0 秒圆弧探路，脚下只走 0.1 秒便重新感知重算！",
      caption: "上图展示当拍 9 条圆弧扇面与实走轨迹，下图为全程线速度与角速度曲线。",
      legend: [
        { swatch: "swatch-best", label: "已执行轨迹与当拍最优弧" },
        { swatch: "swatch-fan", label: "动态窗口安全候选扇面" },
        { swatch: "swatch-collide", label: "碰障淘汰候选弧" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock("切换 5 个闭环时刻快照，观察单段等曲率圆弧如何通过 0.1s 滚动拼接走出复杂 S 弯。");

    html += `
      <div class="preset-tabs five">
        ${ch5.snapshots
          .map(
            (s, i) => `
          <button class="preset-tab ${state.snapIdx === i ? "is-active" : ""}" type="button" data-action="ch5-snap" data-idx="${i}">
            <span class="preset-tab-title">t = ${s.time_s.toFixed(1)}s</span>
            <span class="preset-tab-sub">v=${s.u_deg[0].toFixed(2)} · ω=${s.u_deg[1] >= 0 ? "+" : ""}${s.u_deg[1].toFixed(0)}°</span>
          </button>`
          )
          .join("")}
      </div>

      <div class="inspect-card">
        <p class="inspect-title">当前闭环时刻（t = ${snap.time_s.toFixed(1)} s）控制快照</p>
        <dl class="inspect-grid">
          <div><dt>当前位姿 (x, y, yaw)</dt><dd>(${snap.state[0].toFixed(2)}, ${snap.state[1].toFixed(2)}, ${((snap.state[2] * 180) / Math.PI).toFixed(1)}°)</dd></div>
          <div><dt>当拍下发指令 u = [v, ω]</dt><dd>[${snap.u_deg[0].toFixed(2)} m/s, ${snap.u_deg[1] >= 0 ? "+" : ""}${snap.u_deg[1].toFixed(1)}°/s]</dd></div>
          <div><dt>当拍动态窗口 v 范围</dt><dd>[${snap.dw[0].toFixed(2)}, ${snap.dw[1].toFixed(2)}] m/s</dd></div>
          <div><dt>当拍动态窗口 ω 范围</dt><dd>[${snap.dw[2].toFixed(1)}°, ${snap.dw[3].toFixed(1)}°]/s</dd></div>
        </dl>
      </div>`;

    const answered = state.answer !== null;
    html += `
      <section class="panel-block">
        <p class="panel-label">滚动时域核心思想判断</p>
        <p class="prompt">既然单次 <code>predict_trajectory</code> 假设 3 秒内 <code>(v, ω)</code> 恒定（只能画出单段圆弧，画不出 S 弯），为什么机器人最终走出的青色实线却能灵活扭出多段 S 型绕桩轨迹？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.answer === "post_spline" ? "is-wrong" : ""}" type="button" data-action="ch5-answer" data-value="post_spline">走完之后用三次样条曲线在画布上P图修圆了</button>
          <button class="choice ${answered ? "is-correct" : ""}" type="button" data-action="ch5-answer" data-value="receding_horizon">滚动时域（Receding Horizon）之妙！虽然每条预测弧假设未来 3s 速度不变以简化计算，但机器人只取头 0.1s 执行，下一拍立即根据新位姿改选另一段曲率的圆弧——233 段微小圆弧无缝衔接即成灵巧连续的 S 弯，且随时能避让突发移动障碍！</button>
        </div>
      </section>`;

    if (!answered) {
      html += `<div class="hint-row"><button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button></div>`;
    } else {
      const msg =
        "“用极简的常速圆弧做 3 秒远眺评估，靠高频 10Hz 滚动重算获得无限自由度的闭环机动性”——这正是 DWA 乃至现代模型预测控制（MPC）的核心哲学！";
      if (state.answer === "receding_horizon") {
        html += state.helpUsed
          ? callout("neutral", `<strong>高频滚动重算将简单局部基元拼接成复杂闭环机动。</strong>${msg}`)
          : callout("correct", `<strong>透彻！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>绝无任何事后修图！靠的是每 0.1 秒实时换选新曲率圆弧的自然闭环包络！</strong>${msg}`);
      }

      html += deepDiveHtml(
        "再深入一点：Fox 1997 原论文中的“可刹停安全速度窗 Va”",
        "在 Dieter Fox 等人 1997 年原始论文中，除了 <code>Vs</code> 与 <code>Vd</code> 外还定义了第三个集合 <code>Va = {(v, ω) | v <= sqrt(2 · dist(v,ω) · a_break)}</code>，确保沿该圆弧离障碍最近前一定来得及以最大减速度完全刹停。仓库简化版通过设置足够长的 <code>predict_time = 3.0 s</code>（大于满速刹停时间 <code>1.0 / 0.2 = 5.0 s</code> 的主体预判段）起到了近似前瞻保护作用。"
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
        <p class="eyebrow">自主移动机器人全栈合龙 · DWA 规则卡</p>
        <h2 id="summary-title">DWA 动态窗口避障的四句话</h2>
        <ol class="summary-list">
          <li><strong>速度空间选圆弧：</strong>把搜索从地面折线搬进控制空间 <code>(v, ω)</code>，每条候选轨迹天生是光滑可执行的圆弧。</li>
          <li><strong>双框交集铸小窗：</strong><code>dw = Vs &cap; Vd</code> 严守硬件极值与单拍加减速惯性，将十万级搜索浓缩为三百格实时推演。</li>
          <li><strong>三把标尺滚动走：</strong><code>∞</code> 碰撞否决守底线，<code>to_goal + speed + 1/min_r</code> 权衡快与稳；每拍远眺 <code>3.0 s</code>、脚下只走 <code>0.1 s</code>。</li>
          <li><strong>全局局部双层配：</strong>局部 DWA 怕 U 型死胡同，需由全局规划（A* / RRT*）指路提供滚动子目标，实现全栈无死角自主导航！</li>
        </ol>
        <p class="next-lesson">
          <strong>下一步：</strong>进入第 16 课 <a class="inline-link" href="../lqr-steer/index.html" data-external="true">LQR 最优转向控制 →</a>，从经验几何调参升级到四维状态空间 <code>Q / R</code> 二次型最优反馈与阿克曼曲率前馈。<br>
          <strong>平台已上线课程地图：</strong><br>
          • 全局规划与局部避障：<a class="inline-link" href="../dijkstra/index.html" data-external="true">1. Dijkstra</a> → <a class="inline-link" href="../a-star/index.html" data-external="true">2. A*</a> · <a class="inline-link" href="../rrt/index.html" data-external="true">5. RRT</a> → <a class="inline-link" href="../rrt-star/index.html" data-external="true">6. RRT*</a> · <strong>15. DWA 动态窗口（本课）</strong><br>
          • 路径跟踪与最优控制：<a class="inline-link" href="../pure-pursuit/index.html" data-external="true">3. Pure Pursuit</a> → <a class="inline-link" href="../stanley/index.html" data-external="true">4. Stanley</a> → <a class="inline-link" href="../lqr-steer/index.html" data-external="true">16. LQR 最优转向控制</a><br>
          • 概率定位与建图：<a class="inline-link" href="../ekf/index.html" data-external="true">7. EKF 定位</a> → <a class="inline-link" href="../particle-filter/index.html" data-external="true">8. 粒子滤波</a> → <a class="inline-link" href="../lidar-to-grid-map/index.html" data-external="true">9. 激光雷达栅格建图</a><br>
          • SLAM 全栈：<a class="inline-link" href="../ekf-slam/index.html" data-external="true">10. EKF-SLAM</a> → <a class="inline-link" href="../fastslam1/index.html" data-external="true">11. FastSLAM 1.0</a> → <a class="inline-link" href="../fastslam2/index.html" data-external="true">12. FastSLAM 2.0</a> → <a class="inline-link" href="../graph-slam/index.html" data-external="true">13. 图优化 SLAM</a> → <a class="inline-link" href="../icp-matching/index.html" data-external="true">14. ICP 点云配准</a>
        </p>
        <div class="action-row" style="margin-top: 12px;">
          <button class="button ghost small" type="button" data-action="go-overview">回到概览</button>
        </div>
      </section>`;
  }

  function renderChapter6(index, state) {
    dom.canvasWrap.classList.remove("is-tall");
    dom.sceneCanvas.style.cursor = "default";
    const { ctx, width, height } = DRAW.prepareCanvas(dom.sceneCanvas);
    DRAW.drawChapter6(ctx, { x: 0, y: 0, w: width, h: height }, state);

    const ch6 = DATA.chapter6_experiments;
    const revealed = state.prediction !== null;
    const cur = ch6.cases.find((c) => c.key === state.caseKey) || ch6.cases[3];

    setScene({
      kicker: "单变量受控实验与能力边界 · 权重天平、时域长短与 U 型死胡同",
      title: "低避障权重贴墙穿内缝 (17.5s) vs U 型凹墙局部极小值受困（需全局 A* 引路）！",
      caption: "蓝虚线示意全局规划器如何引导局部 DWA 绕开 U 型死胡同。",
      legend: [
        { swatch: "swatch-best", label: "成功抵达轨迹" },
        { swatch: "swatch-collide", label: "U 型凹墙与受困轨迹" },
        { swatch: "swatch-goal", label: "目标 (10,10) 与全局引导线" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock("先预测 U 型凹墙对纯局部 DWA 的影响，再对比四组受控实验，打通全局规划与局部避障的分工边界。");

    if (!revealed) {
      html += `
        <section class="panel-block">
          <p class="panel-label">先预测再揭示</p>
          <p class="prompt">如果在起点 <code>(0, 0)</code> 与目标 <code>(10, 10)</code> 连线正中间摆上一道开口朝向起点的 <strong>U 型半包围凹墙</strong>，不接全局规划器的纯局部 DWA 会怎样走？</p>
          <div class="choice-row stacked">
            <button class="choice" type="button" data-action="ch6-predict" data-value="auto_bypass">自动退回起点，从几米外大圈绕过整座 U 型墙直达终点</button>
            <button class="choice" type="button" data-action="ch6-predict" data-value="trapped_in_u">被 to_goal_cost 诱入 U 型口袋深处！等 3 秒视野撞见底墙时三面受敌，往外退又违背目标朝向，最终困死在口袋局部极小值里！</button>
          </div>
        </section>
        <div class="hint-row">
          <button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button>
        </div>`;
    } else {
      const msg =
        "实测揭晓：没有全局地图拓扑指引时，DWA 只看未来 3 秒末端谁更朝向 <code>(10, 10)</code>，一头扎进 U 型口袋后彻底困死（<code>reached = False</code>）！切换上方按钮还能看到：调低 <code>obstacle_cost_gain = 0.18</code> 会让车大胆钻内缝将耗时压至 <strong>17.5 s</strong>（但离障碍中心仅 <code>0.405 m</code>，贴墙仅剩 <code>15 cm</code> 余量）；缩短 <code>predict_time = 1.0 s</code> 则导致临近障碍才急打方向！";
      if (state.prediction === "trapped_in_u") {
        html += state.helpUsed
          ? callout("neutral", `<strong>局部滚动规划无法看穿超出预测时域的非凸死胡同。</strong>${msg}`)
          : callout("correct", `<strong>一针见血！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>看左侧橙色轨迹！DWA 没有全局搜路记忆，谁肯往反方向退好几米绕墙呢？当场困在口袋里啦！</strong>${msg}`);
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
          <p class="inspect-title">${cur.title} 实跑成绩单</p>
          <dl class="inspect-grid">
            <div><dt>是否成功抵达目标</dt><dd><strong>${cur.reached ? "✓ 成功抵达" : "✗ 局部极小受困"}</strong></dd></div>
            <div><dt>仿真耗时 / 行驶总长</dt><dd>${cur.sim_time} s / ${cur.path_len.toFixed(2)} m</dd></div>
            <div><dt>全程最小障碍中心距</dt><dd>${cur.min_center_dist.toFixed(3)} m</dd></div>
            <div><dt>距车身侧边净余量</dt><dd>${Math.max(0, cur.min_center_dist - 0.25).toFixed(2)} m</dd></div>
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
        if (idx === 0) state.answer = "tighter";
        else if (idx === 1) state.answer = "physics_lie";
        else if (idx === 2) state.pickedId = DATA.chapter3_hit_test.best_id;
        else if (idx === 3) state.answer = "break_symmetry";
        else if (idx === 4) state.answer = "receding_horizon";
        else if (idx === 5) state.prediction = "trapped_in_u";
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
      case "ch1-sample":
        state.sampleIdx = Number(el.dataset.idx);
        renderLesson();
        break;
      case "ch1-answer":
        state.helpUsed = false;
        state.answer = el.dataset.value;
        renderLesson();
        break;

      // Chapter 2
      case "ch2-preset":
        state.presetIdx = Number(el.dataset.idx);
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
      case "ch4-type":
        state.robotType = el.dataset.type;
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
    const hit = DRAW.hitTestChapter3(ev.clientX - rect.left, ev.clientY - rect.top);
    dom.sceneCanvas.style.cursor = hit ? "pointer" : "default";
  });

  dom.sceneCanvas.addEventListener("click", (ev) => {
    if (appState.mode !== "lesson" || appState.chapterIndex !== 2) return;
    const rect = dom.sceneCanvas.getBoundingClientRect();
    const hit = DRAW.hitTestChapter3(ev.clientX - rect.left, ev.clientY - rect.top);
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
