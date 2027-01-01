/* Pure Pursuit lesson wireframe controller. All math & trajectories come from data.js. */
(() => {
  "use strict";

  const DATA = window.PURE_PURSUIT_WIREFRAME;
  const DRAW = window.PurePursuitDraw;
  const P = DATA.params;

  const CHAPTERS = [
    {
      short: "跟踪器控制什么",
      title: "跟踪器在控制什么",
      question: "参考路径已经画好了，车辆却偏在路旁——路径跟踪器每一步接收什么、输出什么？",
      hint: "对比一下：规划器负责找路线；而车辆偏离路线或遇到前方转弯时，每 0.1 s 需要什么控制量来改变运动？",
    },
    {
      short: "方向盘响应规律",
      title: "车怎样响应方向盘",
      question: "把方向盘往左打，车辆会立刻向左侧平移上路吗？",
      hint: "点“左打 +20°”后先推进 1 步（0.1 s），对比航向角 yaw 和车体纵坐标 Δy 谁先发生了变化。",
    },
    {
      short: "看向哪里：前视点",
      title: "看向哪里：前视点",
      question: "为什么不直接朝路径上“离车最近的点”开，而是要沿路径向前找距离为 Ld 的前视点？",
      hint: "切换查看“直接瞄准最近点”与“Lfc = 2.0 m”，比较目标方位角 α 是 90° 还是较小的斜前方角度。",
    },
    {
      short: "圆弧决定转向角",
      title: "前视点怎样决定转向",
      question: "选定前视点后，转向角公式 δ = atan2(2·WB·sin(α), Ld) 是怎样由圆弧几何决定的？",
      hint: "前视点越远，连接后轴与前视点的相切圆弧越平缓（半径 R 越大），所需的方向盘转角自然越小。",
    },
    {
      short: "闭环每步重算",
      title: "闭环：每一步都重算",
      question: "算出一段转向圆弧后，车辆是沿着这同一段圆弧一直开到前视点吗？",
      hint: "按 ① → ② → ③ 走完一拍后再点下一拍，观察浅灰色旧圆弧和紫色新圆弧的关系。",
    },
    {
      short: "前视、速度与稳定性",
      title: "前视距离、速度和稳定性",
      question: "把前视距离设得太短、太长，或者提高目标车速，跟踪轨迹会出现什么典型问题？",
      hint: "回想前两章：看得太近打角很大，受转向滞后影响会冲过头；看得太远则会把弯道拉直提前拐弯。",
    },
  ];

  const CHECKS = [
    {
      prompt: "下面哪项任务属于 Pure Pursuit 路径跟踪器的职责，而不是 A* 路径规划器的职责？",
      options: [
        "在栅格地图上搜索绕开障碍物的最短路径",
        "根据已知参考路径和车辆当前位姿，每个控制周期计算前轮转向角 δ",
        "判断起点和终点之间是否存在无碰撞通道",
      ],
      answer: 1,
      explanation:
        "规划器负责生成无碰撞参考路径；Pure Pursuit 假定参考路径已知，在闭环中根据实时位姿连续输出转向控制量。",
      optionFeedback: {
        0: "绕障搜索路径属于 Dijkstra / A* 等路径规划器的任务。",
        2: "连通性与可行路径判断属于规划阶段，Pure Pursuit 不处理障碍物。",
      },
    },
    {
      prompt: "在自行车运动学 Δyaw = (v / WB) · tan(δ) · dt 中，若车速 v 与前轮转角 δ 相同，轴距 WB 更长的车会怎样？",
      options: [
        "单步航向角变化更小，转弯半径更大、更平缓",
        "单步航向角变化更大，转弯更急",
        "航向角变化与轴距 WB 无关",
      ],
      answer: 0,
      explanation:
        "轴距 WB 在分母上：同样的车速和前轮转角下，长轴距车辆的角速度更小、转弯更缓（这也解释了为什么转向公式分子里要乘上 WB 来补偿）。",
      optionFeedback: {
        1: "WB 在分母，轴距越长，(v / WB) 越小，转弯不会更急。",
        2: "前后轮距离直接决定同样前轮偏角产生的车身旋转快慢。",
      },
    },
    {
      prompt: "关于参考路径上的“最近路径点”和“前视点”，下面哪项说法正确？",
      options: [
        "前视点就是参考路径上离后轴最近的那一个点",
        "先用最近路径点定位车辆在路径上的进度，再沿路径向前找到距离不少于 Ld 的点作为前视点",
        "搜索前视点时允许沿参考路径往起点方向倒退",
      ],
      answer: 1,
      explanation:
        "仓库实现先单调更新离后轴最近的路径点索引，再从该索引沿路径向前推进，直到与后轴距离达到 Ld = k·v + Lfc。",
      optionFeedback: {
        0: "最近点就在车正侧方或脚下，直接追它会造成明显摆动；前视点在它前方 Ld 处。",
        2: "源码通过单调索引约束禁止前视点倒退，防止车辆掉头往回跑。",
      },
    },
    {
      prompt: "根据 δ = atan2(2·WB·sin(α), Ld)，当前视点位于车头朝向右侧（α < 0）时，输出的前轮转角 δ 是什么方向？",
      options: [
        "δ > 0，向左打方向盘",
        "δ < 0，向右打方向盘，使相切圆弧弯向右侧前视点",
        "δ = 0，保持直行",
      ],
      answer: 1,
      explanation:
        "当 α ∈ (-π, 0) 时 sin(α) < 0，因此 δ < 0（右转），前轮朝右侧前视点偏转。",
      optionFeedback: {
        0: "δ > 0 对应 α > 0（前视点在车头左侧）的情形。",
        2: "只有 α = 0（前视点正对车头方向）时 δ 才为 0。",
      },
    },
    {
      prompt: "在仓库的 Pure Pursuit 实现中，纵向车速 v 是如何跟随目标车速 v_target 的？",
      options: [
        "车速直接跳到目标值，没有加速过程",
        "每个时间步由比例控制 a = Kp · (v_target - v) 计算加速度，并在状态更新中累加 v += a · dt",
        "车速完全由前轮转向角 δ 的大小自动决定",
      ],
      answer: 1,
      explanation:
        "仓库在每个 dt 周期同时运行比例速度控制器求加速度 a 和 Pure Pursuit 求前轮转角 δ，共同驱动车辆状态更新。",
      optionFeedback: {
        0: "车辆从 v = 0 起步，通过 a · dt 逐步平滑加速到目标车速。",
        2: "转向角控制航向，纵向速度由独立的比例加速度控制器调节。",
      },
    },
    {
      prompt: "如果把前视距离 Ld 设得过大（如 Lfc = 6.5 m），车辆通过弯道时最典型的现象是什么？",
      options: [
        "在直道上出现高频左右摆动",
        "还没到弯心就提前朝远处前视点转向，向弯道内侧“切角 / 切弯”",
        "方向盘一直卡在 ±45° 满舵位置",
      ],
      answer: 1,
      explanation:
        "过长的前视距离跨过了弯道弧顶，把弯曲路径当成远方弦线提前转向，导致车辆向弯心内侧切角，弯道跟踪误差反而变大。",
      optionFeedback: {
        0: "高频过冲振荡是前视距离过短（如 Lfc = 0.8 m）时的典型现象。",
        2: "前视距离越大，分母越大、方位角越小，计算出的转向角反而非常平缓。",
      },
    },
  ];

  const RULE_STEP_LABELS = [
    "按 Ld = k·v + Lfc 找前视点",
    "由方位角 α 与圆弧算转向角 δ",
    "推进 dt 更新车辆状态并重复",
  ];

  const chapterStates = new Map();
  let currentChapter = null;
  let mode = "overview";

  const el = (id) => document.getElementById(id);
  const dom = {
    overviewView: el("overview-view"),
    lessonView: el("lesson-view"),
    modeTabs: Array.from(document.querySelectorAll(".mode-tab")),
    overviewOutline: el("overview-outline"),
    chapterList: el("chapter-list"),
    heroCanvas: el("hero-canvas"),
    sceneCanvas: el("scene-canvas"),
    lessonTitle: el("lesson-title"),
    chapterPosition: el("chapter-position"),
    ruleRail: el("rule-rail"),
    canvasKicker: el("canvas-kicker"),
    canvasTitle: el("canvas-title"),
    canvasCaption: el("canvas-caption"),
    legend: el("legend"),
    coachContent: el("coach-content"),
  };

  function newCheck() {
    return { choice: null, revealed: false };
  }

  function initialState(index) {
    const base = { hintOpen: false, check: newCheck() };
    switch (index) {
      case 0:
        return Object.assign(base, {
          seenOpen: false,
          seenClosed: false,
          activeMode: "closed",
          answer: null,
          helpUsed: false,
        });
      case 1:
        return Object.assign(base, {
          steerKey: "left",
          stepCount: 0,
          steppedOnce: false,
          answer: null,
          helpUsed: false,
        });
      case 2:
        return Object.assign(base, {
          lookMode: "lfc_2_0",
          seenNearest: false,
          speedChoice: null,
          helpUsed: false,
        });
      case 3:
        return Object.assign(base, {
          arcPreset: "lfc_2_0",
          prediction: null,
          helpUsed: false,
        });
      case 4:
        return Object.assign(base, {
          stepIndex: DATA.chapter5_closed_loop.initial_step_index,
          microPhase: 1,
          completedCycles: 0,
          fullOverview: false,
          loopChoice: null,
          helpUsed: false,
        });
      case 5:
        return Object.assign(base, {
          expGroup: "lfc",
          prediction: null,
          focusKey: "lfc_default",
          helpUsed: false,
        });
      default:
        return base;
    }
  }

  function getState(index) {
    if (!chapterStates.has(index)) {
      chapterStates.set(index, initialState(index));
    }
    return chapterStates.get(index);
  }

  function activeRuleIndex(chapterIndex, state) {
    if (chapterIndex === 1) return 2;
    if (chapterIndex === 2) return 0;
    if (chapterIndex === 3) return 1;
    if (chapterIndex === 4) return state.microPhase - 1;
    return null;
  }

  /* ---------- Shared UI helpers ---------- */

  function buildNavigation() {
    dom.overviewOutline.innerHTML = CHAPTERS.map(
      (chapter, index) => `
        <li>
          <button class="roadmap-link" type="button" data-action="open-chapter" data-chapter="${index}">
            <span class="roadmap-number">${String(index + 1).padStart(2, "0")}</span>
            <span class="roadmap-text">
              <span class="roadmap-title">${chapter.title}</span>
              <span class="roadmap-question">${chapter.question}</span>
            </span>
          </button>
        </li>`
    ).join("");

    dom.chapterList.innerHTML = CHAPTERS.map(
      (chapter, index) => `
        <li>
          <button class="chapter-link" type="button" data-action="open-chapter" data-chapter="${index}">
            <span class="chapter-index">${String(index + 1).padStart(2, "0")}</span>
            <span>${chapter.short}</span>
          </button>
        </li>`
    ).join("");
  }

  function questionHtml(index) {
    return `
      <div class="panel-question">
        <p class="panel-kicker">本章问题</p>
        <h2>${CHAPTERS[index].question}</h2>
      </div>`;
  }

  function purposeBlock(text) {
    return `
      <section class="panel-block purpose-block">
        <p class="panel-label">本步目的</p>
        <p>${text}</p>
      </section>`;
  }

  function callout(kind, inner) {
    return `<div class="callout ${kind}" role="status">${inner}</div>`;
  }

  function whyBlock(inner) {
    return `
      <section class="why-block">
        <p class="why-label">为什么</p>
        <div class="why-body">${inner}</div>
      </section>`;
  }

  function deepDiveHtml(title, inner) {
    return `
      <details class="deep-dive">
        <summary>${title}</summary>
        <p>${inner}</p>
      </details>`;
  }

  function hintHtml(index, state) {
    const buttonText = state.hintOpen ? "收起提示" : "给一点提示";
    return `
      <div class="hint-row">
        <button class="text-button" type="button" data-action="toggle-hint" aria-expanded="${state.hintOpen}">${buttonText}</button>
      </div>
      ${
        state.hintOpen
          ? `<div class="hint-block"><strong>提示：</strong>${CHAPTERS[index].hint}</div>`
          : ""
      }`;
  }

  function checkHtml(index, state) {
    const check = CHECKS[index];
    const selected = state.check.choice;
    const revealed = state.check.revealed;
    const answer = check.answer;

    const options = check.options
      .map((label, optionIndex) => {
        let classes = "check-option";
        if (selected === optionIndex) {
          classes += optionIndex === answer ? " is-correct" : " is-wrong";
        } else if ((selected !== null || revealed) && optionIndex === answer) {
          classes += " is-correct";
        }
        return `<button class="${classes}" type="button" data-action="check-answer" data-choice="${optionIndex}" aria-pressed="${selected === optionIndex}">${label}</button>`;
      })
      .join("");

    let feedback = "";
    if (selected !== null) {
      if (selected === answer) {
        feedback = callout("correct", `<strong>对。</strong>${check.explanation}`);
      } else {
        feedback = callout("wrong", `<strong>再想想。</strong>${check.optionFeedback[selected]}`);
        if (revealed) {
          feedback += `<div class="check-feedback">${callout("neutral", check.explanation)}</div>`;
        }
      }
    } else if (revealed) {
      feedback = callout("neutral", check.explanation);
    }

    const canReveal = !revealed && selected !== answer;
    return `
      <section class="check-block">
        <div class="check-heading">
          <p class="panel-label">理解检查</p>
          <span class="check-status">不扣分，可重试</span>
        </div>
        <p class="check-prompt">${check.prompt}</p>
        <div class="check-options">${options}</div>
        <div class="check-feedback">${feedback}</div>
        ${
          canReveal
            ? `<div class="check-actions"><button class="button quiet small" type="button" data-action="check-reveal">先看解释</button></div>`
            : ""
        }
      </section>`;
  }

  function footerHtml(index) {
    const prevDisabled = index === 0;
    const nextDisabled = index === CHAPTERS.length - 1;
    return `
      <div class="chapter-footer">
        <button class="button ghost small" type="button" data-action="prev-chapter" ${prevDisabled ? "disabled" : ""}>← 上一章</button>
        <span class="spacer"></span>
        ${
          nextDisabled
            ? '<button class="button ghost small" type="button" disabled>已是最后一章</button>'
            : '<button class="button ghost small" type="button" data-action="next-chapter">下一章 →</button>'
        }
      </div>`;
  }

  function legendHtml(items) {
    return items
      .map((item) => `<span class="legend-item"><i class="legend-swatch ${item.swatch}"></i>${item.label}</span>`)
      .join("");
  }

  function setScene(meta) {
    dom.canvasKicker.textContent = meta.kicker;
    dom.canvasTitle.textContent = meta.title;
    dom.canvasCaption.textContent = meta.caption;
    dom.legend.innerHTML = legendHtml(meta.legend);
  }

  function ruleRailHtml(index, state) {
    const active = activeRuleIndex(index, state);
    const steps = RULE_STEP_LABELS.map((label, stepIndex) => {
      const isActive = active === stepIndex;
      return `
        <span class="rule-step ${isActive ? "is-active" : ""}" ${isActive ? 'aria-current="step"' : ""}>
          <span class="rule-step-number">${stepIndex + 1}</span>${label}
        </span>`;
    }).join("");
    return `<span class="rule-rail-title">控制主循环</span>${steps}`;
  }

  /* ---------- Chapter 1: What the Tracker Controls ---------- */

  function renderChapter1(index, state) {
    const { ctx, width, height } = DRAW.prepareCanvas(dom.sceneCanvas);
    DRAW.drawChapter1(ctx, { x: 0, y: 0, w: width, h: height }, state);

    setScene({
      kicker: "分工与闭环",
      title: "40 m 参考路径与初始偏离车辆",
      caption: "车辆初始后轴在 (0.00, -1.20) m，偏在直道下方 1.20 m；前方 10 m 后进入 S 弯。",
      legend: [
        { swatch: "swatch-ref", label: "已知参考路径" },
        { swatch: "swatch-traj", label: "闭环跟踪轨迹" },
        { swatch: "swatch-short", label: "固定打角开环示意" },
        { swatch: "swatch-rear", label: "后轴基准点" },
      ],
    });

    const first = DATA.chapter1.first_step;
    let html = questionHtml(index);
    html += purposeBlock("对比“固定方向盘开环行驶”和“闭环实时控制”，认清跟踪器每个时间步的输入与输出。");
    html += `<p class="prompt">点击切换下面两种控制方式，观察偏在路旁的车能否跟上整条参考路径：</p>`;
    html += `
      <div class="preset-tabs">
        <button class="preset-tab is-danger ${state.activeMode === "open" ? "is-active" : ""}" type="button" data-action="ch1-mode" data-mode="open">
          <span class="preset-tab-title">开环：固定方向盘</span>
          <span class="preset-tab-sub">不随位置变化重算</span>
        </button>
        <button class="preset-tab ${state.activeMode === "closed" ? "is-active" : ""}" type="button" data-action="ch1-mode" data-mode="closed">
          <span class="preset-tab-title">闭环：Pure Pursuit</span>
          <span class="preset-tab-sub">每 0.1 s 读状态重算</span>
        </button>
      </div>`;

    if (state.activeMode === "open") {
      html += callout(
        "wrong",
        "<strong>开环无法跟踪：</strong>如果固定 <code>δ = 0°</code>，车辆永远平行偏在下方 <code>-1.20 m</code>；如果固定左打 <code>δ = +8°</code>，穿过直道后会驶出参考路径，更无法应对前方 S 弯。"
      );
    } else {
      html += `
        <div class="inspect-card">
          <p class="inspect-title">t = 0.0 s 首步闭环输入 → 输出</p>
          <dl class="inspect-grid">
            <div><dt>当前后轴与航向</dt><dd>(0.00, -1.20) m, yaw = 0.0°</dd></div>
            <div><dt>当前车速 → 目标车速</dt><dd>0.00 → ${P.target_speed_mps.toFixed(2)} m/s</dd></div>
            <div><dt>转向器输出 δ</dt><dd>+${first.delta_deg.toFixed(1)}°（左打汇入）</dd></div>
            <div><dt>速度比例输出 a</dt><dd>+${first.a.toFixed(2)} m/s²</dd></div>
          </dl>
        </div>`;
    }

    const answered = state.answer !== null;
    html += `
      <section class="panel-block">
        <p class="panel-label">判断输出</p>
        <p class="prompt">为了让车辆汇入并跟随整条路径，Pure Pursuit 控制器在每个时间步 <code>dt = 0.1 s</code> 直接输出什么？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.answer === "plan" ? "is-wrong" : ""}" type="button" data-action="ch1-answer" data-value="plan">重新规划一条避障折线路径</button>
          <button class="choice ${answered ? "is-correct" : ""}" type="button" data-action="ch1-answer" data-value="steer">当前步的前轮转向角 δ（配合加速度 a），并在下一步用新状态重算</button>
          <button class="choice ${state.answer === "fixed" ? "is-wrong" : ""}" type="button" data-action="ch1-answer" data-value="fixed">一次性算好全程固定不变的方向盘角度</button>
        </div>
      </section>`;

    if (!answered) {
      html += `<div class="hint-row"><button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button></div>`;
    } else {
      if (state.answer === "steer") {
        const msg =
          "规划器已经把路画好；跟踪器每 <code>0.1 s</code> 读取车辆新位姿，实时输出前轮转向角 <code>δ</code>（及纵向加速度 <code>a</code>），在运动中持续纠偏。";
        html += state.helpUsed
          ? callout("neutral", `<strong>闭环实时输出 δ 与 a。</strong>${msg}`)
          : callout("correct", `<strong>对。</strong>${msg}`);
      } else if (state.answer === "plan") {
        html += callout("wrong", "<strong>职责混了。</strong>生成路径是 Dijkstra / A* 等规划器的工作；跟踪器接收这条路径并控制方向盘。");
      } else {
        html += callout("wrong", "<strong>固定角度走不完弯道。</strong>如画布开环虚线所示，不根据实时偏差调整方向盘，车辆很快就会偏离路径。");
      }
      html += whyBlock(
        "<p>自动行驶分成上下游两步：<strong>路径规划</strong>解决“走哪条线”，<strong>路径跟踪</strong>解决“每一步方向盘打多少度、油门给多少”。因为车辆位置、朝向与前方曲率每时每刻都在变化，跟踪必须是闭环反馈过程。</p>"
      );
      html += checkHtml(index, state);
    }

    html += hintHtml(index, state);
    html += footerHtml(index);
    dom.coachContent.innerHTML = html;
  }

  /* ---------- Chapter 2: Vehicle Kinematics ---------- */

  function renderChapter2(index, state) {
    const { ctx, width, height } = DRAW.prepareCanvas(dom.sceneCanvas);
    DRAW.drawChapter2(ctx, { x: 0, y: 0, w: width, h: height }, state);

    const opt = DATA.chapter2_kinematics.find((o) => o.key === state.steerKey) || DATA.chapter2_kinematics[0];
    const frame = opt.frames[state.stepCount];

    setScene({
      kicker: "自行车运动学模型",
      title: "前轮偏角怎样改变车辆位姿",
      caption: `固定巡航车速 v = 2.78 m/s（10 km/h），轴距 WB = 2.9 m，单步 dt = 0.1 s。`,
      legend: [
        { swatch: "swatch-rear", label: "后轴 R" },
        { swatch: "swatch-traj", label: "车体中心轨迹" },
        { swatch: "swatch-ref", label: "上方参考路径 (y = 0)" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock("手动选择前轮转向角 δ，分别推进 1 步（0.1 s）与 5 步（0.5 s），观察航向角 yaw 与横向位置 y 的先后变化。");
    html += `<p class="prompt">先选一个前轮转角，再点击推进时间步：</p>`;
    html += `
      <div class="preset-tabs three">
        ${DATA.chapter2_kinematics
          .map(
            (item) => `
            <button class="preset-tab ${state.steerKey === item.key ? "is-active" : ""}" type="button" data-action="ch2-steer" data-steer="${item.key}">
              <span class="preset-tab-title">${item.label}</span>
              <span class="preset-tab-sub">${item.steer_deg > 0 ? "向左偏转" : item.steer_deg < 0 ? "向右偏转" : "前轮直行"}</span>
            </button>`
          )
          .join("")}
      </div>
      <div class="action-row">
        <button class="button primary small" type="button" data-action="ch2-step1">推进 1 步（t = 0.1 s）</button>
        <button class="button ghost small" type="button" data-action="ch2-step5">连续推进 5 步（t = 0.5 s）</button>
        <button class="button quiet small" type="button" data-action="ch2-reset-pose">回到 t = 0.0 s</button>
      </div>`;

    html += `
      <div class="inspect-card">
        <p class="inspect-title">当前时刻 t = ${frame.t.toFixed(1)} s（第 ${frame.step} 步，${opt.label}）</p>
        <dl class="inspect-grid">
          <div><dt>车体中心 (x, y)</dt><dd>(${frame.state.x.toFixed(3)}, ${frame.state.y.toFixed(3)}) m</dd></div>
          <div><dt>横向位移 Δy</dt><dd>${frame.dy_center >= 0 ? "+" : ""}${frame.dy_center.toFixed(3)} m</dd></div>
          <div><dt>航向角 yaw</dt><dd>${frame.state.yaw_deg >= 0 ? "+" : ""}${frame.state.yaw_deg.toFixed(2)}°</dd></div>
          <div><dt>状态更新公式</dt><dd>Δyaw = (v/WB)·tan(δ)·dt</dd></div>
        </dl>
      </div>`;

    const f1 = DATA.chapter2_kinematics[0].frames[1];
    const f5 = DATA.chapter2_kinematics[0].frames[5];
    const answered = state.answer !== null;
    html += `
      <section class="panel-block">
        <p class="panel-label">观察判断</p>
        <p class="prompt">初始水平朝右（<code>yaw = 0°</code>）时把前轮左打 <code>+20°</code>，车辆是怎样向路径靠近的？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.answer === "crab" ? "is-wrong" : ""}" type="button" data-action="ch2-answer" data-value="crab">第 1 步就直接横向平移上路，车头朝向保持 0° 不变</button>
          <button class="choice ${answered ? "is-correct" : ""}" type="button" data-action="ch2-answer" data-value="yaw_first">第 1 步 Δy = 0，先抬高航向角 yaw（+${f1.state.yaw_deg.toFixed(2)}°），后续几步才靠朝向改变横向位置</button>
        </div>
      </section>`;

    if (!answered) {
      html += `<div class="hint-row"><button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button></div>`;
    } else {
      if (state.answer === "yaw_first") {
        const msg =
          `第 1 步开始时 <code>sin(0°) = 0</code>，车体中心纵坐标丝毫未变（<code>Δy = 0.000 m</code>），但航向角升到了 <code>+${f1.state.yaw_deg.toFixed(2)}°</code>；到 <code>0.5 s</code> 时航向积累到 <code>+${f5.state.yaw_deg.toFixed(2)}°</code>，横向位置才抬升了 <code>+${f5.dy_center.toFixed(3)} m</code>。`;
        html += state.helpUsed
          ? callout("neutral", `<strong>先转车头，后改位置。</strong>${msg}`)
          : callout("correct", `<strong>对。</strong>${msg}`);
      } else {
        html += callout(
          "wrong",
          `<strong>汽车不能像螃蟹一样横移。</strong>点一下“推进 1 步（t = 0.1 s）”看数据：第 1 步横向位移 <code>Δy = 0.000 m</code>，只有 <code>yaw</code> 变成了 <code>+${f1.state.yaw_deg.toFixed(2)}°</code>。`
        );
      }
      html += whyBlock(
        "<p>这就是车辆运动学的核心因果链：<strong>前轮转角 δ 决定角速度 → 角速度积累出航向角 yaw → 航向角才通过 v·sin(yaw) 慢慢改变横向位置</strong>。正因为横向纠偏天然慢半拍，控制器绝不能等到了脚下才打方向，而必须提前往前看。</p>"
      );
      html += deepDiveHtml(
        "再深入一点：仓库 State 里的中心点 (x, y) 与后轴 (rear_x, rear_y)",
        "在 <code>pure_pursuit.py</code> 中，<code>State</code> 对车体中心 <code>(x, y)</code> 按 <code>v·cos(yaw)</code>、<code>v·sin(yaw)</code> 做欧拉积分，再由 <code>rear = center - (WB/2)·(cos yaw, sin yaw)</code> 算出后轴坐标；而后续测量路径距离和计算转向角全部以后轴 <code>(rear_x, rear_y)</code> 为基准。"
      );
      html += checkHtml(index, state);
    }

    html += hintHtml(index, state);
    html += footerHtml(index);
    dom.coachContent.innerHTML = html;
  }

  /* ---------- Chapter 3: Look-Ahead Point ---------- */

  function renderChapter3(index, state) {
    const geo = DATA.chapter3_4_geometry;
    const { ctx, width, height } = DRAW.prepareCanvas(dom.sceneCanvas);
    DRAW.drawChapter3(ctx, { x: 0, y: 0, w: width, h: height }, state);

    setScene({
      kicker: "视线落点 · Ld = k·v + Lfc",
      title: "最近路径点 N 与前视点 T",
      caption: "当前后轴 R(2.0, -1.2) m，航向 yaw = 0°，车速 v = 2.0 m/s（k = 0.1）。",
      legend: [
        { swatch: "swatch-rear", label: "后轴 R(2.0, -1.2)" },
        { swatch: "swatch-nearest", label: "最近路径点 N" },
        { swatch: "swatch-target", label: "前视点 T" },
        { swatch: "swatch-arc", label: "方位偏差角 α" },
      ],
    });

    const curPreset = geo.presets.find((p) => p.key === state.lookMode);
    let html = questionHtml(index);
    html += purposeBlock("对比“直接盯最近路径点”与“沿路径向前看 Ld”，并验证车速变化如何通过 Ld = k·v + Lfc 改变前视点。");
    html += `<p class="prompt">点击切换下面四档视线目标，观察目标方位角 <code>α</code> 的变化：</p>`;
    html += `
      <div class="preset-tabs">
        <button class="preset-tab is-danger ${state.lookMode === "nearest" ? "is-active" : ""}" type="button" data-action="ch3-mode" data-mode="nearest">
          <span class="preset-tab-title">反例：盯最近点 N</span>
          <span class="preset-tab-sub">(2.0, 0.0) · α = +90.0°</span>
        </button>
        <button class="preset-tab ${state.lookMode === "lfc_1_5" ? "is-active" : ""}" type="button" data-action="ch3-mode" data-mode="lfc_1_5">
          <span class="preset-tab-title">短前视 Lfc = 1.5 m</span>
          <span class="preset-tab-sub">Ld = 1.70 m · α = +38.7°</span>
        </button>
        <button class="preset-tab ${state.lookMode === "lfc_2_0" ? "is-active" : ""}" type="button" data-action="ch3-mode" data-mode="lfc_2_0">
          <span class="preset-tab-title">默认 Lfc = 2.0 m</span>
          <span class="preset-tab-sub">Ld = 2.20 m · α = +31.0°</span>
        </button>
        <button class="preset-tab ${state.lookMode === "lfc_4_5" ? "is-active" : ""}" type="button" data-action="ch3-mode" data-mode="lfc_4_5">
          <span class="preset-tab-title">长前视 Lfc = 4.5 m</span>
          <span class="preset-tab-sub">Ld = 4.70 m · α = +13.5°</span>
        </button>
      </div>`;

    if (state.lookMode === "nearest") {
      html += callout(
        "wrong",
        "<strong>为什么不能只追最近点？</strong>最近点 <code>N(2.0, 0.0)</code> 就在后轴正左方（<code>α = +90°</code>），会让前轮直接打死 <code>+45°</code> 满舵斜冲上路；等冲到线上时车头几乎竖直朝上，必然大幅冲过头。而且一旦压线，最近点就在后轴脚下，微小误差都会让目标方向明显跳变。"
      );
    } else if (curPreset) {
      html += `
        <div class="formula-box">
          Ld = k · v + Lfc = 0.1 × 2.0 + ${curPreset.Lfc.toFixed(1)} = ${curPreset.Ld.toFixed(2)} m<br>
          从最近点 (2.0, 0.0) 沿路径前移 → 前视点 T(${curPreset.target_point[0].toFixed(1)}, 0.0)，α = +${curPreset.alpha_deg.toFixed(1)}°
        </div>`;
    }

    const sq = geo.speed_question;
    const answered = state.speedChoice !== null;
    html += `
      <section class="panel-block">
        <p class="panel-label">先预测再揭示</p>
        <p class="prompt">保持当前位置与默认 <code>Lfc = 2.0 m</code> 不变，若车速从 <code>v = 2.0 m/s</code> 加快到 <code>8.0 m/s</code>（<code>k = 0.1</code>），前视点会怎样变化？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.speedChoice === "stay" ? "is-wrong" : ""}" type="button" data-action="ch3-speed" data-value="stay">停在 (4.0, 0.0) 不动，因为 Lfc 没有改</button>
          <button class="choice ${answered ? "is-correct" : ""}" type="button" data-action="ch3-speed" data-value="forward">Ld 从 2.20 m 增至 2.80 m，前视点沿路径向更前方移到 (${sq.target_fast[0].toFixed(1)}, 0.0)</button>
          <button class="choice ${state.speedChoice === "back" ? "is-wrong" : ""}" type="button" data-action="ch3-speed" data-value="back">退回到最近路径点 (2.0, 0.0)</button>
        </div>
      </section>`;

    if (!answered) {
      html += `<div class="hint-row"><button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button></div>`;
    } else {
      if (state.speedChoice === "forward") {
        const msg = `代入 <code>Ld = 0.1 × 8.0 + 2.0 = 2.80 m</code>，画布上紫色新前视点 <code>T'(${sq.target_fast[0].toFixed(1)}, 0.0)</code> 自动移到了更前方。`;
        html += state.helpUsed
          ? callout("neutral", `<strong>随车速自动看远。</strong>${msg}`)
          : callout("correct", `<strong>对。</strong>${msg}`);
      } else {
        html += callout(
          "wrong",
          `<strong>注意还有速度项 k·v。</strong><code>Ld = 0.1 × 8.0 + 2.0 = 2.80 m &gt; 2.20 m</code>，所以前视点会沿参考路径推向更前方的 <code>(${sq.target_fast[0].toFixed(1)}, 0.0)</code>。`
        );
      }
      html += whyBlock(
        "<p>最近路径点只用来确定“车现在走到路径哪儿了”；真正引导方向盘的是前方的<strong>前视点</strong>。向前看一段 <code>Ld</code>，把较大的侧向偏差转成较小的斜前方引导角，并且车速越快（<code>k·v</code> 越大）看得越远，避免高速下频繁打方向、左右摆动。</p>"
      );
      html += checkHtml(index, state);
    }

    html += hintHtml(index, state);
    html += footerHtml(index);
    dom.coachContent.innerHTML = html;
  }

  /* ---------- Chapter 4: How Look-Ahead Determines Steering ---------- */

  function renderChapter4(index, state) {
    const geo = DATA.chapter3_4_geometry;
    const { ctx, width, height } = DRAW.prepareCanvas(dom.sceneCanvas);
    DRAW.drawChapter4(ctx, { x: 0, y: 0, w: width, h: height }, state);

    const preset = geo.presets.find((p) => p.key === state.arcPreset) || geo.presets[1];
    setScene({
      kicker: "圆弧几何分解",
      title: "穿过后轴与前视点的相切转向圆弧",
      caption: "紫色虚线弧在后轴处与车头方向相切，并精确穿过绿色前视点 T。",
      legend: [
        { swatch: "swatch-rear", label: "后轴 R" },
        { swatch: "swatch-target", label: "前视点 T（弦长 Ld）" },
        { swatch: "swatch-arc", label: "相切转向圆弧（半径 R）" },
      ],
    });

    const answered = state.prediction !== null;
    let html = questionHtml(index);
    html += purposeBlock("先从几何图形预测增大 Ld 后圆弧曲率与转向角 δ 的变化，再把圆弧几何对应到转向公式。");

    html += `
      <div class="formula-box">
        相切圆弧曲率：κ = 1 / R = 2 · sin(α) / Ld<br>
        前轮转向角：δ = atan2(2 · WB · sin(α), Ld)（限幅 ±45°）
      </div>`;

    if (!answered) {
      html += callout(
        "neutral",
        "当前显示默认 <code>Lfc = 2.0 m</code>（<code>Ld = 2.20 m</code>，<code>α = +31.0°</code>）：相切圆弧半径较急（<code>R ≈ 2.27 m</code>），未限幅转角 <code>+53.6°</code>，裁剪到上限 <code>δ = +45.0°</code>。"
      );
    }

    html += `
      <section class="panel-block">
        <p class="panel-label">先预测再揭示</p>
        <p class="prompt">保持车姿不变，把基础前视增大到 <code>Lfc = 4.5 m</code>（<code>Ld = 4.70 m</code>，前视点前移到 <code>(7.0, 0.0)</code>），相切圆弧和前轮转角 <code>δ</code> 会怎样变？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.prediction === "sharper" ? "is-wrong" : ""}" type="button" data-action="ch4-predict" data-value="sharper">圆弧更急（半径 R 变小），所需前轮转角 δ 变大</button>
          <button class="choice ${answered ? "is-correct" : ""}" type="button" data-action="ch4-predict" data-value="gentler">圆弧更平缓（半径 R 变大），方位角 α 和前轮转角 δ 都明显变小</button>
          <button class="choice ${state.prediction === "same" ? "is-wrong" : ""}" type="button" data-action="ch4-predict" data-value="same">圆弧半径变大，但前轮转角 δ 保持不变</button>
        </div>
      </section>`;

    if (!answered) {
      html += `<div class="hint-row"><button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button></div>`;
    } else {
      if (state.prediction === "gentler") {
        const msg =
          "前视点移到 <code>(7.0, 0.0)</code> 后，<code>α</code> 降到 <code>+13.5°</code>，相切圆弧半径扩大到 <code>R ≈ 11.02 m</code>，前轮转角从 <code>+45.0°</code> 减小为 <code>+16.1°</code>。";
        html += state.helpUsed
          ? callout("neutral", `<strong>圆弧变缓，转角变小。</strong>${msg}`)
          : callout("correct", `<strong>对。</strong>${msg}`);
      } else {
        html += callout(
          "wrong",
          "<strong>看画布更新后的紫色圆弧。</strong>目标拉远后，<code>α</code> 变小而分母 <code>Ld</code> 变大，圆弧半径从 <code>2.27 m</code> 扩大到 <code>11.02 m</code>，所需前轮转角降到了 <code>+16.1°</code>。"
        );
      }

      const demoPresets = geo.presets.filter((p) => ["lfc_2_0", "lfc_3_2", "lfc_4_5"].includes(p.key));
      html += `<p class="prompt">点击切换三档前视距离，对照画布上的圆弧、前轮偏角与数值：</p>`;
      html += `
        <div class="preset-tabs three">
          ${demoPresets
            .map(
              (p) => `
              <button class="preset-tab ${state.arcPreset === p.key ? "is-active" : ""}" type="button" data-action="ch4-preset" data-preset="${p.key}">
                <span class="preset-tab-title">Lfc = ${p.Lfc.toFixed(1)} m</span>
                <span class="preset-tab-sub">δ = +${p.delta_deg.toFixed(1)}°</span>
              </button>`
            )
            .join("")}
        </div>
        <div class="inspect-card">
          <p class="inspect-title">当前几何参数（Lfc = ${preset.Lfc.toFixed(1)} m，Ld = ${preset.Ld.toFixed(2)} m）</p>
          <dl class="inspect-grid">
            <div><dt>前视点与方位角 α</dt><dd>(${preset.target_point[0].toFixed(1)}, 0.0) m, +${preset.alpha_deg.toFixed(2)}°</dd></div>
            <div><dt>相切圆弧半径 R</dt><dd>${preset.arc.radius.toFixed(2)} m</dd></div>
            <div><dt>公式未限幅转角</dt><dd>+${preset.raw_delta_deg.toFixed(2)}°</dd></div>
            <div><dt>实际输出转角 δ</dt><dd>+${preset.delta_deg.toFixed(2)}°${preset.clipped ? "（触发 45° 限幅）" : ""}</dd></div>
          </dl>
        </div>`;

      html += whyBlock(
        "<p>转向公式可以从几何关系得到：在等腰三角形几何中，弦长与圆弧半径满足 <code>Ld = 2·R·sin(α)</code>，即圆弧曲率 <code>κ = 2·sin(α)/Ld</code>；再代入自行车模型曲率关系 <code>tan(δ) = WB·κ</code>，就唯一确定了 <code>δ = atan2(2·WB·sin(α), Ld)</code>。</p><p>分子里的 <code>sin(α)</code> 衡量“目标偏得有多斜”，分母里的 <code>Ld</code> 衡量“允许在多远距离内修过去”。</p>"
      );
      html += deepDiveHtml(
        "再深入一点：离散路径点的实际弦长与源码分母 Lf",
        `本仓库 <code>pure_pursuit.py</code> 在间距 <code>0.5 m</code> 的路径点上找第一个距离 <code>≥ Lf</code> 的点，因此后轴到前视点的实际欧氏弦长（如当前 <code>${preset.arc.chord.toFixed(3)} m</code>）略大于等于 <code>Lf = ${preset.Ld.toFixed(2)} m</code>，而源码第 130 行直接把 <code>Lf</code> 代入公式分母；当参考路径点密集时两者非常接近。`
      );
      html += checkHtml(index, state);
    }

    html += hintHtml(index, state);
    html += footerHtml(index);
    dom.coachContent.innerHTML = html;
  }

  /* ---------- Chapter 5: Closed-Loop Recomputing Every Step ---------- */

  function renderChapter5(index, state) {
    const allSteps = DATA.chapter5_closed_loop.steps;
    const stepIdx = Math.min(state.stepIndex, allSteps.length - 1);
    const cur = allSteps[stepIdx];

    const { ctx, width, height } = DRAW.prepareCanvas(dom.sceneCanvas);
    DRAW.drawChapter5(ctx, { x: 0, y: 0, w: width, h: height }, state);

    setScene({
      kicker: `闭环微步骤 · 第 ${stepIdx + 1} 拍（t = ${cur.t.toFixed(1)} s）`,
      title: state.fullOverview ? "全程闭环轨迹总览" : "把一个控制周期拆成三步看清楚",
      caption: "对比紫色当前引导圆弧与浅灰色上一拍旧圆弧——车辆每走 0.1 s 都换一条新圆弧。",
      legend: [
        { swatch: "swatch-traj", label: "已走后轴轨迹" },
        { swatch: "swatch-arc", label: "当前拍引导圆弧" },
        { swatch: "swatch-old-arc", label: "上一拍旧圆弧" },
        { swatch: "swatch-target", label: "前视点 T" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock("按“① 找前视点 → ② 算转向与控速 → ③ 更新状态”分步推进，看清为什么车辆不会把同一段圆弧走到底。");

    html += `<p class="prompt">点击下方微步骤按钮拆解当前 <code>0.1 s</code> 控制周期（或直接推进下一拍）：</p>`;
    html += `
      <div class="micro-bar" role="group" aria-label="单周期三微步">
        <button class="micro-btn ${state.microPhase === 1 ? "is-active" : "is-done"}" type="button" data-action="ch5-phase" data-phase="1">① 找前视点</button>
        <button class="micro-btn ${state.microPhase === 2 ? "is-active" : state.microPhase > 2 ? "is-done" : ""}" type="button" data-action="ch5-phase" data-phase="2">② 算转向 δ</button>
        <button class="micro-btn ${state.microPhase === 3 ? "is-active" : ""}" type="button" data-action="ch5-phase" data-phase="3">③ 更新状态</button>
      </div>
      <div class="action-row">
        <button class="button primary small" type="button" data-action="ch5-next-micro">下一步微动作 →</button>
        <button class="button ghost small" type="button" data-action="ch5-jump10">快进 +1.0 s（10 拍）</button>
        <button class="button quiet small" type="button" data-action="ch5-toggle-view">${state.fullOverview ? "切回局部放大" : "看全程 40 m 视图"}</button>
      </div>`;

    let phaseDetail = "";
    if (state.microPhase === 1) {
      phaseDetail = `<strong>阶段 ① 找前视点：</strong>由当前车速 <code>v = ${cur.before.v.toFixed(2)} m/s</code> 算出 <code>Ld = ${cur.Ld.toFixed(2)} m</code>，从最近点 <code>(${cur.nearest_point[0].toFixed(1)}, ${cur.nearest_point[1].toFixed(2)})</code> 向前定位前视点 <code>T(${cur.target_point[0].toFixed(1)}, ${cur.target_point[1].toFixed(2)})</code>。`;
    } else if (state.microPhase === 2) {
      phaseDetail = `<strong>阶段 ② 算控制量：</strong>由方位差 <code>α = ${cur.alpha_deg >= 0 ? "+" : ""}${cur.alpha_deg.toFixed(1)}°</code> 算出前轮转角 <code>δ = ${cur.delta_deg >= 0 ? "+" : ""}${cur.delta_deg.toFixed(1)}°</code>，同时比例控速算出加速度 <code>a = +${cur.a.toFixed(2)} m/s²</code>。`;
    } else {
      phaseDetail = `<strong>阶段 ③ 更新状态：</strong>只沿当前方向推进 <code>dt = 0.1 s</code>，后轴移至 <code>(${cur.after.rear_x.toFixed(2)}, ${cur.after.rear_y.toFixed(2)}) m</code>，航向变为 <code>${cur.after.yaw_deg.toFixed(1)}°</code>。下一拍将丢弃这条圆弧并重新找点。`;
    }
    html += callout("neutral", phaseDetail);

    const answered = state.loopChoice !== null;
    html += `
      <section class="panel-block">
        <p class="panel-label">机制判断</p>
        <p class="prompt">观察画布上的浅灰色旧圆弧与紫色新圆弧，Pure Pursuit 实际上怎样使用圆弧？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.loopChoice === "open_arc" ? "is-wrong" : ""}" type="button" data-action="ch5-answer" data-value="open_arc">算一次圆弧后锁住方向盘走到底，直到车真正撞上前视点才重算</button>
          <button class="choice ${answered ? "is-correct" : ""}" type="button" data-action="ch5-answer" data-value="recompute">圆弧只用来求当前 0.1 s 的转向角 δ；车每走一步，前视点和圆弧都用新状态重算</button>
        </div>
      </section>`;

    if (!answered) {
      html += `<div class="hint-row"><button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button></div>`;
    } else {
      if (state.loopChoice === "recompute") {
        const msg =
          "每一拍车辆只走了圆弧开头约 <code>0.2~0.3 m</code> 的极小一段；随着车往前动，前视点也沿路径往前滑移，新圆弧不断修正航向，使车辆平滑贴上参考线并顺着弯道拐弯。";
        html += state.helpUsed
          ? callout("neutral", `<strong>每步重算才是闭环。</strong>${msg}`)
          : callout("correct", `<strong>对。</strong>${msg}`);
      } else {
        html += callout(
          "wrong",
          "<strong>不会走到底。</strong>如果锁死方向盘把一段定曲率圆弧走到底，遇到前方 S 弯变向时根本来不及反应；实际每 <code>0.1 s</code> 都会重新找前视点并换新圆弧。"
        );
      }
      html += whyBlock(
        "<p>如果把一段圆弧走到底，那只是分段的开环控制；Pure Pursuit 的关键在于<strong>“借整段圆弧算瞬时转角，只执行一小步就重来”</strong>。不断前移的前视点就像始终挂在车前 <code>Ld</code> 处的引路标，让误差在运动中被连续测量和消除。</p>"
      );
      html += checkHtml(index, state);
    }

    html += hintHtml(index, state);
    html += footerHtml(index);
    dom.coachContent.innerHTML = html;
  }

  /* ---------- Chapter 6: Look-Ahead Distance, Speed & Stability ---------- */

  function summaryHtml() {
    return `
      <section class="summary-card" aria-labelledby="summary-title">
        <p class="eyebrow">规则卡</p>
        <h2 id="summary-title">Pure Pursuit 的三个要点</h2>
        <ol class="summary-list">
          <li><strong>向前看找点：</strong>以后轴定位最近路径点，再沿参考路径向前找距离 <code>Ld = k·v + Lfc</code> 的前视点，为“先转头后移位”留出提前量。</li>
          <li><strong>圆弧定转角：</strong>由前视点方位角 <code>α</code> 和 <code>Ld</code> 定出相切圆弧曲率，算出前轮转角 <code>δ = atan2(2·WB·sin(α), Ld)</code> 并限幅。</li>
          <li><strong>闭环做折中：</strong>每 <code>dt</code> 重新找点、重算控制并更新位姿；<code>Ld</code> 太短易过冲振荡，太长会反应迟缓并在弯道切角。</li>
        </ol>
        <p class="next-lesson">
          <strong>下一步：</strong>认知顺序第 4 课为 <a class="inline-link" href="../stanley/index.html" data-external="true">第 4 课：Stanley 控制</a>（以前轴同时消除航向误差与横向误差，克服纯前视切弯）；也可回看先修课
          <a class="inline-link" href="../dijkstra/index.html" data-external="true">Dijkstra</a> 与
          <a class="inline-link" href="../a-star/index.html" data-external="true">A*</a>。
        </p>
        <div class="action-row" style="margin-top: 12px;">
          <button class="button ghost small" type="button" data-action="go-overview">回到概览</button>
        </div>
      </section>`;
  }

  function renderChapter6(index, state) {
    const { ctx, width, height } = DRAW.prepareCanvas(dom.sceneCanvas);
    DRAW.drawChapter6(ctx, { x: 0, y: 0, w: width, h: height }, state);

    const isSpeed = state.expGroup === "speed";
    const runs = isSpeed ? DATA.chapter6_experiments.by_speed : DATA.chapter6_experiments.by_lfc;
    const answered = state.prediction !== null;

    setScene({
      kicker: isSpeed ? "受控实验二 · 只改目标车速" : "受控实验一 · 只改基础前视 Lfc",
      title: isSpeed
        ? "固定默认 Lfc = 2.0 m，对比 10 / 25 / 40 km/h"
        : "固定目标车速 10 km/h，对比 Lfc = 0.8 / 2.0 / 6.5 m",
      caption: "上图为 2D 后轴轨迹，下图为同步对齐的横向跟踪误差 e(x) 曲线。",
      legend: isSpeed
        ? [
            { swatch: "swatch-short", label: "10 km/h（默认）" },
            { swatch: "swatch-traj", label: "25 km/h（中速）" },
            { swatch: "swatch-long", label: "40 km/h（高速）" },
            { swatch: "swatch-ref", label: "参考路径" },
          ]
        : [
            { swatch: "swatch-short", label: "Lfc = 0.8 m（过短）" },
            { swatch: "swatch-traj", label: "Lfc = 2.0 m（默认）" },
            { swatch: "swatch-long", label: "Lfc = 6.5 m（过长）" },
            { swatch: "swatch-ref", label: "参考路径" },
          ],
    });

    let html = questionHtml(index);
    html += purposeBlock("每次只改变一个参数（Lfc 或目标车速），同时对比 2D 轨迹、横向误差峰值与方向盘累计摆动量。");

    if (!answered) {
      html += `<p class="prompt">先做预测：在同一初始偏差（<code>-1.20 m</code>）和同一 S 弯路径上，与默认 <code>Lfc = 2.0 m</code> 相比，过短（<code>0.8 m</code>）与过长（<code>6.5 m</code>）分别会怎样？</p>`;
      html += `
        <div class="choice-row stacked">
          <button class="choice ${state.prediction === "short_good" ? "is-wrong" : ""}" type="button" data-action="ch6-predict" data-value="short_good">Lfc 越短越平稳，Lfc 越长过弯越紧贴路径</button>
          <button class="choice" type="button" data-action="ch6-predict" data-value="tradeoff">过短（0.8 m）会明显过冲振荡；过长（6.5 m）虽平缓但汇入慢，且在弯道提前转向“切角”</button>
          <button class="choice ${state.prediction === "identical" ? "is-wrong" : ""}" type="button" data-action="ch6-predict" data-value="identical">只要闭环重算，三条轨迹最终完全一样</button>
        </div>
        <div class="hint-row"><button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button></div>`;
      html += hintHtml(index, state);
      html += footerHtml(index);
      dom.coachContent.innerHTML = html;
      return;
    }

    if (state.prediction === "tradeoff") {
      const msg =
        "<code>Lfc = 0.8 m</code> 直道过冲 <code>+2.71 m</code>、全程左右摆动（弯中误差 <code>4.46 m</code>）；<code>Lfc = 6.5 m</code> 方向极缓，但在弯顶明显向内切角（最大误差 <code>1.05 m</code>）；默认 <code>2.0 m</code> 兼顾收敛速度与弯道精度（最大误差 <code>0.67 m</code>）。";
      html += state.helpUsed
        ? callout("neutral", `<strong>前视距离是响应速度与平顺性的折中。</strong>${msg}`)
        : callout("correct", `<strong>对。</strong>${msg}`);
    } else {
      html += callout(
        "wrong",
        "<strong>对照左侧揭晓的轨迹与误差图：</strong>红色 <code>0.8 m</code> 来回大幅过冲振荡（误差超 <code>4 m</code>）；橙色 <code>6.5 m</code> 在 S 弯顶峰提前抄近道“切角”（误差升至 <code>1.05 m</code>）；青色默认 <code>2.0 m</code> 最均衡。"
      );
    }

    html += `
      <div class="preset-tabs">
        <button class="preset-tab ${!isSpeed ? "is-active" : ""}" type="button" data-action="ch6-group" data-group="lfc">
          <span class="preset-tab-title">实验一：只改 Lfc</span>
          <span class="preset-tab-sub">固定车速 10 km/h</span>
        </button>
        <button class="preset-tab ${isSpeed ? "is-active" : ""}" type="button" data-action="ch6-group" data-group="speed">
          <span class="preset-tab-title">实验二：只改目标车速</span>
          <span class="preset-tab-sub">固定默认 Lfc = 2.0 m</span>
        </button>
      </div>`;

    const activeRun = runs.find((r) => r.key === state.focusKey) || runs[1];
    html += `
      <div class="preset-tabs three">
        ${runs
          .map((r, idx) => {
            const tone = idx === 0 && !isSpeed ? "is-danger" : idx === 2 ? "is-warn" : "";
            return `
              <button class="preset-tab ${tone} ${activeRun.key === r.key ? "is-active" : ""}" type="button" data-action="ch6-focus" data-focus="${r.key}">
                <span class="preset-tab-title">${r.title}</span>
                <span class="preset-tab-sub">弯道 |e| ≤ ${r.curve_max_abs_cte.toFixed(2)} m</span>
              </button>`;
          })
          .join("")}
      </div>
      <div class="inspect-card">
        <p class="inspect-title">${activeRun.title}（${activeRun.badge}）</p>
        <dl class="inspect-grid">
          <div><dt>巡航前视距离 Ld</dt><dd>${activeRun.steady_Ld.toFixed(2)} m</dd></div>
          <div><dt>直道最大过冲</dt><dd>${activeRun.straight_overshoot >= 0 ? "+" : ""}${activeRun.straight_overshoot.toFixed(3)} m</dd></div>
          <div><dt>弯道最大误差 |e|</dt><dd>${activeRun.curve_max_abs_cte.toFixed(3)} m</dd></div>
          <div><dt>方向盘累计摆动量</dt><dd>${activeRun.steer_tv.toFixed(2)} rad</dd></div>
        </dl>
      </div>`;

    html += whyBlock(
      isSpeed
        ? "<p>车速同时通过两条通道影响闭环：一方面 <code>Ld = k·v + Lfc</code> 把巡航前视从 <code>2.28 m</code> 自动拉长到 <code>3.11 m</code> 抑制高频摆动；另一方面 <code>40 km/h</code> 下每 <code>0.1 s</code> 前进超过 <code>1.1 m</code>，叠加最大转角限制，弯道误差仍从 <code>0.67 m</code> 升至 <code>1.13 m</code>。因此前视参数必须与目标车速协同整定。</p>"
        : "<p>前视距离过短时，微小横向偏差就会算出极大的方位角 <code>α</code>，加上车辆“先转头后移位”的运动学滞后，必然冲过中线来回摆动；前视过长时，视线跨过弯顶把弧线当弦线，还没入弯就提前拐向内侧，造成切角失真。</p>"
    );

    html += hintHtml(index, state);
    html += checkHtml(index, state);
    if (state.check.choice !== null || state.check.revealed) {
      html += summaryHtml();
    }
    html += footerHtml(index);
    dom.coachContent.innerHTML = html;
  }

  /* ---------- Dispatch & Events ---------- */

  function renderChapter(index, state) {
    dom.sceneCanvas.parentElement.classList.toggle("is-tall", index === 5);
    dom.ruleRail.innerHTML = ruleRailHtml(index, state);
    const renderers = [
      renderChapter1,
      renderChapter2,
      renderChapter3,
      renderChapter4,
      renderChapter5,
      renderChapter6,
    ];
    renderers[index](index, state);
  }

  function renderLesson() {
    if (currentChapter === null) currentChapter = 0;
    const index = currentChapter;
    const state = getState(index);

    dom.chapterList.querySelectorAll("[data-action='open-chapter']").forEach((button) => {
      const active = Number(button.dataset.chapter) === index;
      button.classList.toggle("is-active", active);
      if (active) button.setAttribute("aria-current", "step");
      else button.removeAttribute("aria-current");
    });

    dom.lessonTitle.textContent = CHAPTERS[index].title;
    dom.chapterPosition.textContent = `第 ${index + 1} 章 / 共 ${CHAPTERS.length} 章`;
    renderChapter(index, state);
  }

  function drawHero() {
    if (dom.overviewView.classList.contains("is-hidden")) return;
    const { ctx, width, height } = DRAW.prepareCanvas(dom.heroCanvas);
    DRAW.drawOverview(ctx, { x: 0, y: 0, w: width, h: height });
  }

  function render(options = {}) {
    const lesson = mode === "lesson";
    dom.overviewView.classList.toggle("is-hidden", lesson);
    dom.lessonView.classList.toggle("is-hidden", !lesson);
    dom.modeTabs.forEach((tab) => {
      const active = tab.dataset.action === (lesson ? "mode-lesson" : "mode-overview");
      tab.classList.toggle("is-active", active);
      tab.setAttribute("aria-pressed", String(active));
    });

    if (lesson) {
      if (currentChapter === null) currentChapter = 0;
      renderLesson();
    } else {
      drawHero();
    }

    if (options.scroll) {
      window.scrollTo({ top: 0, behavior: "auto" });
    }
  }

  function openChapter(index) {
    if (index < 0 || index >= CHAPTERS.length) return;
    currentChapter = index;
    getState(index);
    mode = "lesson";
    render({ scroll: true });
  }

  function refreshChapter() {
    if (currentChapter === null) return;
    renderChapter(currentChapter, getState(currentChapter));
  }

  function handleAction(action, source) {
    if (action === "go-overview" || action === "mode-overview") {
      mode = "overview";
      render({ scroll: true });
      return;
    }
    if (action === "mode-lesson") {
      if (currentChapter === null) currentChapter = 0;
      mode = "lesson";
      render({ scroll: true });
      return;
    }
    if (action === "start-lesson") {
      openChapter(0);
      return;
    }
    if (action === "open-chapter") {
      openChapter(Number(source.dataset.chapter));
      return;
    }
    if (action === "prev-chapter" && currentChapter !== null) {
      openChapter(currentChapter - 1);
      return;
    }
    if (action === "next-chapter" && currentChapter !== null) {
      openChapter(currentChapter + 1);
      return;
    }
    if (currentChapter === null) return;

    const index = currentChapter;
    const state = getState(index);

    if (action === "reset-chapter") {
      chapterStates.set(index, initialState(index));
      refreshChapter();
      return;
    }
    if (action === "toggle-hint") {
      state.hintOpen = !state.hintOpen;
      refreshChapter();
      return;
    }
    if (action === "check-answer") {
      state.check.choice = Number(source.dataset.choice);
      refreshChapter();
      return;
    }
    if (action === "check-reveal") {
      state.check.revealed = true;
      refreshChapter();
      return;
    }

    if (index === 0) {
      if (action === "ch1-mode") {
        state.activeMode = source.dataset.mode;
        refreshChapter();
      } else if (action === "ch1-answer") {
        state.answer = source.dataset.value;
        state.helpUsed = false;
        refreshChapter();
      } else if (action === "show-answer") {
        state.answer = "steer";
        state.helpUsed = true;
        refreshChapter();
      }
      return;
    }

    if (index === 1) {
      if (action === "ch2-steer") {
        state.steerKey = source.dataset.steer;
        refreshChapter();
      } else if (action === "ch2-step1") {
        state.stepCount = 1;
        state.steppedOnce = true;
        refreshChapter();
      } else if (action === "ch2-step5") {
        state.stepCount = 5;
        state.steppedOnce = true;
        refreshChapter();
      } else if (action === "ch2-reset-pose") {
        state.stepCount = 0;
        refreshChapter();
      } else if (action === "ch2-answer") {
        state.answer = source.dataset.value;
        state.helpUsed = false;
        refreshChapter();
      } else if (action === "show-answer") {
        state.steerKey = "left";
        state.stepCount = 1;
        state.answer = "yaw_first";
        state.helpUsed = true;
        refreshChapter();
      }
      return;
    }

    if (index === 2) {
      if (action === "ch3-mode") {
        state.lookMode = source.dataset.mode;
        refreshChapter();
      } else if (action === "ch3-speed") {
        state.speedChoice = source.dataset.value;
        if (state.lookMode === "nearest") state.lookMode = "lfc_2_0";
        state.helpUsed = false;
        refreshChapter();
      } else if (action === "show-answer") {
        state.lookMode = "lfc_2_0";
        state.speedChoice = "forward";
        state.helpUsed = true;
        refreshChapter();
      }
      return;
    }

    if (index === 3) {
      if (action === "ch4-predict") {
        state.prediction = source.dataset.value;
        state.arcPreset = "lfc_4_5";
        state.helpUsed = false;
        refreshChapter();
      } else if (action === "show-answer") {
        state.prediction = "gentler";
        state.arcPreset = "lfc_4_5";
        state.helpUsed = true;
        refreshChapter();
      } else if (action === "ch4-preset") {
        state.arcPreset = source.dataset.preset;
        refreshChapter();
      }
      return;
    }

    if (index === 4) {
      const maxIdx = DATA.chapter5_closed_loop.steps.length - 1;
      if (action === "ch5-phase") {
        state.microPhase = Number(source.dataset.phase);
        refreshChapter();
      } else if (action === "ch5-next-micro") {
        if (state.microPhase < 3) {
          state.microPhase += 1;
        } else {
          state.stepIndex = Math.min(maxIdx, state.stepIndex + 1);
          state.microPhase = 1;
          state.completedCycles += 1;
        }
        refreshChapter();
      } else if (action === "ch5-jump10") {
        state.stepIndex = Math.min(maxIdx, state.stepIndex + 10);
        state.microPhase = 2;
        state.completedCycles += 1;
        refreshChapter();
      } else if (action === "ch5-toggle-view") {
        state.fullOverview = !state.fullOverview;
        refreshChapter();
      } else if (action === "ch5-answer") {
        state.loopChoice = source.dataset.value;
        state.helpUsed = false;
        refreshChapter();
      } else if (action === "show-answer") {
        state.loopChoice = "recompute";
        state.helpUsed = true;
        refreshChapter();
      }
      return;
    }

    if (index === 5) {
      if (action === "ch6-predict") {
        state.prediction = source.dataset.value;
        state.focusKey = "lfc_short";
        state.helpUsed = false;
        refreshChapter();
      } else if (action === "show-answer") {
        state.prediction = "tradeoff";
        state.focusKey = "lfc_default";
        state.helpUsed = true;
        refreshChapter();
      } else if (action === "ch6-group") {
        state.expGroup = source.dataset.group;
        state.focusKey = state.expGroup === "speed" ? "spd_40" : "lfc_default";
        refreshChapter();
      } else if (action === "ch6-focus") {
        state.focusKey = source.dataset.focus;
        refreshChapter();
      }
    }
  }

  function onClick(event) {
    const target = event.target.closest("[data-action]");
    if (!target) return;
    if (target.tagName === "A" && !target.dataset.external) {
      event.preventDefault();
    }
    handleAction(target.dataset.action, target);
  }

  let resizeFrame = null;
  function onResize() {
    if (resizeFrame !== null) return;
    resizeFrame = requestAnimationFrame(() => {
      resizeFrame = null;
      if (mode === "lesson" && currentChapter !== null) {
        renderChapter(currentChapter, getState(currentChapter));
      } else {
        drawHero();
      }
    });
  }

  function init() {
    buildNavigation();
    document.addEventListener("click", onClick);
    window.addEventListener("resize", onResize);
    render({ scroll: false });
  }

  init();
})();
