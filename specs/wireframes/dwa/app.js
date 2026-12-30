/* Interactive state & six-chapter guided flow for the DWA wireframe.
 * Zero persistence: no localStorage/sessionStorage writes; reload returns to Overview.
 */
(() => {
  "use strict";

  const DATA = window.DWA_WIREFRAME;
  const DRAW = window.DwaDraw;

  const RULE_STEPS = [
    "双框裁剪：大框套惯性小框锁住可达速度",
    "圆弧探路：稳住速度向前推演 3.0 秒圆弧",
    "三尺打分：一票否决碰障，比拼朝向快慢余量",
    "看远走近：只迈开头 0.1 秒，下一拍立刻重算",
  ];

  const CHAPTERS = [
    {
      id: "velocity_space_arc_mapping",
      shortTitle: "速度盘一点 = 地上一圆弧",
      title: "换个舞台想问题：为什么速度盘上的一个点，落到地上就是一条光滑圆弧？",
      question: "A* 找格子、RRT 连折线，为什么 DWA 不在地上连线，反而去“前进速度 × 转向快慢”控制盘上挑一个点？",
      hint: "依次点击右侧速度盘上的 ①~⑤ 号控制点（特别是 ④ 原地旋转与 ⑤ 倒车弧），看每个速度点在左图地面上长出什么形状！",
      check: {
        prompt: "对比静态搜路画出的直角折线与 DWA 在速度控制盘上直接挑出的圆弧簇，后者在真车执行时有什么天生优势？",
        options: [
          "路线全是尖锐直角，需要车轮横着螃蟹步平移",
          "每条候选路线都是按真实运动规律推演出的光滑圆弧（与当前车头平顺相切），而且挑中哪个点，它本身就是这一拍直接发给电机的前进与转向速度口令",
          "完全不需要激光雷达检测障碍物",
        ],
        answer: 1,
        explanation:
          "把搜索舞台直接搬到电机控制面板上，意味着挑出来的最优答案天生就是底盘电机这一拍听得懂、走得顺的速度口令！",
      },
    },
    {
      id: "dynamic_window_clipping",
      shortTitle: "大框套惯性小框切出动态窗",
      title: "为什么叫“动态窗口”？硬件极限大框与 0.1 秒电机惯性小框的重叠",
      question: "整张硬件速度盘足足有 120,000 个采样格点！但电机在短短 0.1 秒内真能从静止瞬间飙到 1.0 m/s 吗？",
      hint: "依次切换“① 起步静止”“② 巡航左转”与“③ 贴近极速边界”，观察左下角放大镜里绿色重叠小窗的位置与格点数变化！",
      check: {
        prompt: "如果给小车换上推力猛了 4 倍的新电机（最大前进加速度从 0.2 m/s² 升级到 0.8 m/s²，其余不变），单拍可达绿色小窗的左右宽度会怎样变？",
        options: [
          "缩窄为原来的四分之一",
          "左右速度跨度扩大为原来的 4 倍（从 ±0.02 m/s 拓宽到 ±0.08 m/s）：单拍加减速更敏捷、可选余地更大，同时每拍需打分的圆弧条数也跟着变多",
          "一丁点都不会变",
        ],
        answer: 1,
        explanation:
          "单拍惯性框的宽度等于“2 × 最大加速度 × 单拍时长”，直接把电机的加速本领翻译成了速度盘上窗口的宽窄！",
      },
    },
    {
      id: "three_term_cost_hit_test",
      shortTitle: "画布点选：三把尺子选哪条弧",
      title: "画布点选预测：四条命运各异的 3 秒探路圆弧，三把标尺加总选谁？",
      question: "小车逼近前方障碍桩，伸出弧 A ~ 弧 D 四条 3 秒探路圆弧——对照下方线索卡并直接点击画布上的圆弧末端，预测谁的总扣分最低胜出！",
      hint: "先看红色 1.0m 车身安全圈淘汰撞障弧，再比较擦边弧的“距离倒数”重罚与绕远慢速弧的朝向/慢速扣分！",
      check: {
        prompt: "评判障碍物风险时，既然擦进车身安全圈的圆弧已经判了“无穷大一票否决”，为什么对所有没撞上的安全圆弧还要加上“1 ÷ 最近障碍距离”扣分，而不是一律记 0 分？",
        options: [
          "如果没撞上一律记 0 分，贪快的小车就会紧贴着障碍物 1.001m 头皮擦边狂奔，地面稍一打滑就撞上；加上“距离倒数”软气垫能主动把路线推离障碍物留出缓冲余量",
          "为了让小车尽量紧贴着障碍物摩擦前进",
          "因为电脑算不出数字 0",
        ],
        answer: 0,
        explanation:
          "硬否决划定生死红线，距离倒数铺开无形软气垫——看本例中弧 B 正是因为贴红圈太近（仅剩 11cm 余量）被软气垫罚分，才把冠军让给了更稳健的弧 A！",
      },
    },
    {
      id: "footprint_and_anti_stuck",
      shortTitle: "驾驶座判窄门与防对称发呆",
      title: "虚胖大圆球 vs 坐进驾驶座判长方形车身（穿 1.70m 窄门）与防发呆机制",
      question: "真实小车明明只有 0.5m 宽、1.2m 长，如果偷懒拿直径 2.0m 的大圆球包住它，遇到 1.70m 宽的双柱门洞会吃什么冤枉亏？",
      hint: "切换“① 虚胖圆形包络 (直径 2.0m)”与“② 精准矩形车身 (1.2m × 0.5m) ★”，对比门前卡死与司机视角判碰丝滑穿门！",
      check: {
        prompt: "检查斜着走的长方形小车有没有撞上障碍点时，为什么要先把障碍物坐标换算到“司机视角（在车头前后几米、左右几米）”？",
        options: [
          "因为坐进司机视角后，原本歪斜旋转的车身瞬间变回了正正方方的盒子！只需比一下障碍点有没有同时落在“前后半车长 ±0.6m”和“左右半车宽 ±0.25m”之内就能极速精准判碰",
          "为了把障碍物从地图上变魔术消掉",
          "长方形小车过窄门跟车头朝向角一点关系都没有",
        ],
        answer: 0,
        explanation:
          "与其在地图上费劲旋转斜长方形，不如坐进驾驶座反过来转障碍点——这是移动机器人与自动驾驶几何判碰最经典的巧招！",
      },
    },
    {
      id: "receding_horizon_closed_loop",
      shortTitle: "看远 3 秒只迈 0.1 秒拼 S 弯",
      title: "看远 3.0 秒、脚下只走 0.1 秒：固定曲率圆弧怎样拼出灵巧 S 弯？",
      question: "每一拍明明已经辛辛苦苦算出了未来整整 3.0 秒（31 步）的最佳绿圆弧，为什么只肯按它走 0.1 秒就扔掉重算？",
      hint: "依次点击 0.0s → 5.8s → 11.6s → 17.4s → 23.2s 五个时刻快照，对照上方绿弧扇面摆动与下方前进/转向速度曲线！",
      check: {
        prompt: "观察下方青色前进速度曲线：小车从 0.0s 静止起步爬升到满速 1.0 m/s 整整花了 5.0 秒（呈一条笔直斜坡）。这直接受哪条物理规矩约束？",
        options: [
          "受目标朝向打分比例 0.15 约束",
          "受电机最大前进加速度 0.2 m/s² 约束：每 0.1 秒一拍的小窗最多只准提速 0.02 m/s，攒够 50 拍（5.0 秒）平顺爬上满速，绝无生硬的速度跳变",
          "受终点判定半径 1.0 m 约束",
        ],
        answer: 1,
        explanation:
          "这就是动态窗口相比静态折线规划最迷人的品质：产出的速度曲线天生连续平顺、严守电机加减速斜率！",
      },
    },
    {
      id: "weights_and_u_trap_boundary",
      shortTitle: "权重松紧与 U 型死胡同边界",
      title: "避障松紧、短视急拐与 U 型死胡同陷阱——15 课自主导航大合流！",
      question: "如果通往终点 (10, 10) 的半路上横着一道开口朝下的 U 型凹墙，只看眼前 3 秒的纯局部 DWA 能自己绕出去吗？",
      hint: "先做出预测，再自由切换“均衡默认”“激进贴障”“短视急拐”与“U 型死胡同陷阱（含蓝色全局规划绕墙引导线）”！",
      check: {
        prompt: "在真实仓储机器人、扫地机与自动驾驶导航系统中，怎样彻底解决第 ④ 组实验暴露的“纯局部 DWA 困死在 U 型凹墙口袋”问题？",
        options: [
          "把最高车速调大十倍直接撞穿墙壁",
          "采用“全局规划指大路 + 局部 DWA 避近障”双层搭档：先由 A* / Dijkstra / RRT* 在全局地图上算出绕开 U 型墙的大路线，截取前方几米的路点作为 DWA 的滚动小目标",
          "把障碍物距离扣分改成 0",
        ],
        answer: 1,
        explanation:
          "全局规划管“认大路、不钻死胡同”，局部 DWA 管“守电机惯性、躲突发近障”——感知、定位、建图、全局搜路与局部控制在此完美合龙！",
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
        feedback = `<div class="check-feedback">${callout("wrong", "<strong>再想一想：</strong>对照左侧可达小窗、探路圆弧余量与车身长宽，可重选或点“先看解释”。")}</div>`;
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
      `<span class="rule-rail-title">DWA 四步节拍</span>` +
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
      kicker: "双画布一一对应 · 左：地面轨迹 (x, y) ↔ 右：前进—转向控制盘",
      title: "控制盘上的每一个点，落回地面都是半径 = |前进速度 ÷ 转向快慢| 的 3 秒圆弧！",
      caption: "右图虚线大框为机器人说明书允许的速度总范围。",
      legend: [
        { swatch: "swatch-best", label: "当前选中 3.0s 探路圆弧" },
        { swatch: "swatch-vs", label: "硬件允许总速度框" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock("切换 5 组典型“前进 + 转向”口令，看清它们怎样决定地面圆弧的弯急、长短与原地转身。");

    const circledNums = ["①", "②", "③", "④", "⑤"];
    html += `
      <div class="preset-tabs">
        ${ch1.samples
          .map(
            (s, i) => `
          <button class="preset-tab ${state.sampleIdx === i ? "is-active" : ""}" type="button" data-action="ch1-sample" data-idx="${i}">
            <span class="preset-tab-title">${circledNums[i]} 前进 ${s.v.toFixed(2)}, 转向 ${s.omega_deg >= 0 ? "+" : ""}${s.omega_deg}°/s</span>
            <span class="preset-tab-sub">${s.label.split(" (")[0]}</span>
          </button>`
          )
          .join("")}
      </div>

      <div class="inspect-card">
        <p class="inspect-title">当前选中点（${cur.label.split(" (")[0]}）3.0 秒探路结果</p>
        <dl class="inspect-grid">
          <div><dt>前进速度 / 转向快慢</dt><dd>${cur.v.toFixed(2)} m/s / ${cur.omega_deg >= 0 ? "+" : ""}${cur.omega_deg.toFixed(1)}°/s</dd></div>
          <div><dt>转弯半径 |前进 ÷ 转向|</dt><dd>${cur.turn_radius_m === null ? "∞ (笔直射线)" : `${cur.turn_radius_m.toFixed(3)} m`}</dd></div>
          <div><dt>3.0 秒末端落点坐标</dt><dd>(${cur.end_pose[0].toFixed(2)}, ${cur.end_pose[1].toFixed(2)})</dd></div>
          <div><dt>3.0 秒末端车头朝向</dt><dd>${cur.end_pose[2].toFixed(1)}° (起步朝 22.5°)</dd></div>
        </dl>
      </div>`;

    const answered = state.answer !== null;
    html += `
      <section class="panel-block">
        <p class="panel-label">转弯半径直觉判断</p>
        <p class="prompt">保持前进速度 <code>0.60 m/s</code> 不变，如果把左右转向快慢放大为原来的 <strong>2 倍</strong>，地面上这条 3 秒圆弧会怎样变？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.answer === "wider" ? "is-wrong" : ""}" type="button" data-action="ch1-answer" data-value="wider">转弯半径放大为 2 倍，弯道变得更平缓</button>
          <button class="choice ${answered ? "is-correct" : ""}" type="button" data-action="ch1-answer" data-value="tighter">转弯半径（前进速度 ÷ 转向快慢）缩小一半，圆弧弯得更急，3 秒内转过的角度翻倍！</button>
        </div>
      </section>`;

    if (!answered) {
      html += `<div class="hint-row"><button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button></div>`;
    } else {
      const msg =
        "再看 ④ 号点（前进 <code>0.00</code>、转向 <code>+38°/s</code>）：当前进速度降为 0 时，转弯半径缩成 <code>0</code>，差速轮底盘可以站在原地转头找路——这是普通四轮汽车做不到的绝活！";
      if (state.answer === "tighter") {
        html += state.helpUsed
          ? callout("neutral", `<strong>转向快慢在分母上，转头越急半径越小。</strong>${msg}`)
          : callout("correct", `<strong>几何直觉精准！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>车速不变时方向打得越快，兜出来的圈子当然越小、弯越急！</strong>${msg}`);
      }

      html += deepDiveHtml(
        "再深入一点：源码 motion(x, u, dt) 与 predict_trajectory 的角度先行积分",
        "仓库 <code>motion</code> 维护五维状态 <code>[x, y, yaw, v, ω]</code>，每拍 <code>dt = 0.1s</code> 先算新朝向 <code>x[2] += ω·dt</code>，再用新朝向更新坐标 <code>x[0] += v·cos(yaw)·dt, x[1] += v·sin(yaw)·dt</code>；<code>predict_trajectory</code> 循环推演 <code>predict_time = 3.0s</code> 生成 32 个圆弧采样点。"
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

    const ch2 = DATA.chapter2_window;
    const preset = ch2.presets[state.presetIdx] || ch2.presets[1];

    setScene({
      kicker: "双框重叠裁剪 · 120,000 格全盘 → 约 320 格实时可达小窗",
      title: "硬件总框与 0.1 秒电机惯性框取重叠：既杜绝空头支票，又提速 375 倍！",
      caption: "左下角放大镜展示当前绿色可达小窗内部的离散候选格点。",
      legend: [
        { swatch: "swatch-vs", label: "硬件极限大框" },
        { swatch: "swatch-vd", label: "0.1s 电机惯性框" },
        { swatch: "swatch-dw", label: "重叠可达动态窗" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock("切换三种实时车速状态，观察绿色小窗怎样跟着当前速度搬家，并在撞到硬件极速时自动削顶。");

    html += `
      <div class="preset-tabs three">
        ${ch2.presets
          .map(
            (p, i) => `
          <button class="preset-tab ${state.presetIdx === i ? "is-active" : ""}" type="button" data-action="ch2-preset" data-idx="${i}">
            <span class="preset-tab-title">${p.title.split(" (")[0]}</span>
            <span class="preset-tab-sub">仅评 ${p.n_candidates} 个候选格</span>
          </button>`
          )
          .join("")}
      </div>

      <div class="inspect-card">
        <p class="inspect-title">${preset.title} 窗口裁剪账本（单拍 0.1s）</p>
        <dl class="inspect-grid">
          <div><dt>0.1s 电机惯性蓝框</dt><dd>[${preset.vd[0].toFixed(2)}, ${preset.vd[1].toFixed(2)}] × [${preset.vd[2].toFixed(0)}°, ${preset.vd[3].toFixed(0)}°]</dd></div>
          <div><dt>重叠可达绿窗</dt><dd>[${preset.dw[0].toFixed(2)}, ${preset.dw[1].toFixed(2)}] × [${preset.dw[2].toFixed(0)}°, ${preset.dw[3].toFixed(0)}°]</dd></div>
          <div><dt>全盘离散总格数</dt><dd>${ch2.total_vs_grid.toLocaleString()} 个 (算不过来)</dd></div>
          <div><dt>裁剪后本拍评估格数</dt><dd><strong>${preset.n_candidates} 个</strong> (缩小 ${Math.round(ch2.total_vs_grid / preset.n_candidates)} 倍!)</dd></div>
        </dl>
      </div>`;

    const answered = state.answer !== null;
    html += `
      <section class="panel-block">
        <p class="panel-label">物理与算力双赢判断</p>
        <p class="prompt">如果不套这只“0.1 秒电机惯性小框”，直接在整张硬件大盘 <code>[-0.5, 1.0] m/s</code> 里挑分最高的速度发给小车，除了算得慢 375 倍之外，还会闹出什么大祸？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.answer === "nothing_bad" ? "is-wrong" : ""}" type="button" data-action="ch2-answer" data-value="nothing_bad">不会有任何问题，小车会乖乖走出挑中的那条圆弧</button>
          <button class="choice ${answered ? "is-correct" : ""}" type="button" data-action="ch2-answer" data-value="physics_lie">探路与现实彻底脱节！比如车正以 1.0 m/s 往前猛冲，程序却挑了条“-0.5 m/s 倒车圆弧”以为能躲开——现实中电机在 0.1 秒内根本刹不住，直接一头撞上障碍物！</button>
        </div>
      </section>`;

    if (!answered) {
      html += `<div class="hint-row"><button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button></div>`;
    } else {
      const msg =
        "“绝不替电机许下 0.1 秒内做不到的白日梦！”——这就是双框求重叠既快又安全的灵魂！";
      if (state.answer === "physics_lie") {
        html += state.helpUsed
          ? callout("neutral", `<strong>惯性小框保证了每条参评圆弧都符合电机真实加减速极限。</strong>${msg}`)
          : callout("correct", `<strong>切中要害！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>有质量的车不可能在 0.1 秒内从满速往前瞬移成倒车！无视惯性算出来的安全弧全是幻觉！</strong>${msg}`);
      }

      html += deepDiveHtml(
        "再深入一点：源码 calc_dynamic_window 的四行取交集公式",
        "对应仓库第 102–121 行：硬件框 <code>Vs = [min_speed, max_speed, -max_yaw_rate, max_yaw_rate]</code>，单拍惯性框 <code>Vd = [v - max_accel·dt, v + max_accel·dt, ω - max_delta_yaw_rate·dt, ω + max_delta_yaw_rate·dt]</code>，交集 <code>dw = [max(Vs[0], Vd[0]), min(Vs[1], Vd[1]), max(Vs[2], Vd[2]), min(Vs[3], Vd[3])]</code>。"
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
    const { ctx, width, height } = DRAW.prepareCanvas(dom.sceneCanvas);
    DRAW.drawChapter3(ctx, { x: 0, y: 0, w: width, h: height }, state);

    const ch3 = DATA.chapter3_hit_test;
    const revealed = state.pickedId !== null;
    const cA = ch3.candidates[0];
    const cB = ch3.candidates[1];

    setScene({
      kicker: "三把标尺打分实战 · 碰撞一票否决 + 朝向 + 快慢 + 距离倒数",
      title: "直接点击画布圆弧末端（弧 A ~ 弧 D）：综合安全余量、朝向与车速，谁会胜出？",
      caption: "红虚线圆为障碍桩按车身半径 1.00m 划出的禁入碰撞圈。",
      legend: [
        { swatch: "swatch-best", label: "胜出最优圆弧" },
        { swatch: "swatch-collide", label: "闯入红圈 (∞ 出局)" },
        { swatch: "swatch-ob", label: "障碍桩与 1.0m 禁入圈" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock("先核对四条候选圆弧的速度、转向与离最近障碍中心的距离，再点击画布选出综合扣分最少的一条。");

    html += `
      <div class="inspect-card">
        <p class="inspect-title">点选前已知线索（圆形车身安全半径 1.00m，小于等于 1.00m 即撞上！）</p>
        <dl class="inspect-grid">
          ${ch3.candidates
            .map(
              (c) => `
            <div>
              <dt>${c.id.replace("Arc_", "候选弧 ")} (${c.v}m/s, ${c.omega_deg >= 0 ? "+" : ""}${c.omega_deg}°/s)</dt>
              <dd>离最近障碍中心 <strong>${c.min_dist_m.toFixed(2)} m</strong></dd>
            </div>`
            )
            .join("")}
        </dl>
      </div>

      <div class="choice-row">
        ${ch3.candidates
          .map((c) => {
            const neutralText = `${c.id.replace("Arc_", "候选弧 ")}（${c.v}m/s, ${c.omega_deg >= 0 ? "+" : ""}${c.omega_deg}°/s）`;
            let cls = "choice";
            if (revealed) {
              if (c.id === ch3.best_id) cls += " is-correct";
              else if (c.id === state.pickedId) cls += " is-wrong";
            }
            const btnText = revealed ? c.label : neutralText;
            return `<button class="${cls}" type="button" data-action="ch3-pick" data-id="${c.id}">${btnText}</button>`;
          })
          .join("")}
      </div>`;

    if (!revealed) {
      html += `<div class="hint-row"><button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button></div>`;
    } else {
      const msg =
        `<strong>弧 A</strong> 以最低总扣分 <strong>${cA.final_cost.toFixed(3)}</strong> 胜出！逐条拆解：<strong>弧 C</strong> 最近距仅 <code>0.61m &le; 1.00m</code> 撞进红圈，直接判 <code>∞</code> 出局；<strong>弧 B</strong> 虽然朝向更正（朝向扣分仅 <code>0.038</code>），但贴着红圈头皮掠过（<code>1.11m</code>），被“距离倒数”软气垫重罚 <code>0.900</code>，总分 <code>${cB.final_cost.toFixed(3)}</code> 惜败给留足余量的弧 A；<strong>弧 D</strong> 猛拐弯偏航且降速磨蹭，总分 <code>1.357</code> 垫底！`;

      if (state.pickedId === ch3.best_id) {
        html += state.helpUsed
          ? callout("neutral", `<strong>胜出圆弧在缓冲余量、对准目标与保持车速之间拿到最佳平衡。</strong>${msg}`)
          : callout("correct", `<strong>判断神准！</strong>${msg}`);
      } else if (state.pickedId === "Arc_C") {
        html += callout("wrong", `<strong>弧 C 离障碍中心只有 0.61m，已经撞进 1.00m 红色安全圈里啦，一票否决出局！</strong><br>${msg}`);
      } else if (state.pickedId === "Arc_B") {
        html += callout("wrong", `<strong>差一点点！弧 B 虽然方向最直，但离红圈仅剩 11 厘米擦边而过，距离倒数罚分 0.900 让它以 1.168 惜败给弧 A (1.126)！</strong><br>${msg}`);
      } else {
        html += callout("wrong", `<strong>弧 D 左转太猛偏离了目标方向，而且车速降到了 0.55 m/s，综合扣分高达 1.357！</strong><br>${msg}`);
      }

      html += `
        <div class="inspect-card">
          <p class="inspect-title">揭晓账本：四条圆弧“朝向 + 慢速 + 障碍”三项扣分明细</p>
          <dl class="inspect-grid">
            ${ch3.candidates
              .map(
                (c) => `
              <div>
                <dt>${c.id.replace("Arc_", "弧 ")} (最近距 ${c.min_dist_m.toFixed(2)}m)</dt>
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

      html += deepDiveHtml(
        "再深入一点：源码三项代价公式与默认权重配置",
        "仓库 <code>calc_control_and_trajectory</code> 令 <code>final_cost = 0.15 · calc_to_goal_cost + 1.0 · (max_speed - v_end) + 1.0 · calc_obstacle_cost</code>：其中朝向项计算 3 秒末端车头与目标连线的夹角绝对值（弧度），速度项鼓励贴近最高速 <code>1.0 m/s</code>，障碍项在未碰撞时返回 <code>1.0 / min_r</code>。"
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

    const ch4 = DATA.chapter4_footprints;
    setScene({
      kicker: "车身轮廓判碰实战 · 双柱窄门 1.70m 通行对比",
      title: "虚胖外接圆 (直径 2.0m) 被卡门外 vs 司机视角矩形车身 (宽 0.5m) 17.0s 丝滑穿门！",
      caption: "切换两种车身轮廓观察几何形状对窄通道可行性的决定性影响。",
      legend: [
        { swatch: "swatch-best", label: "矩形窄车身穿门轨迹" },
        { swatch: "swatch-collide", label: "虚胖外接圆受阻处" },
        { swatch: "swatch-ob", label: "1.70m 双柱窄门" },
        { swatch: "swatch-goal", label: "目标点 (10, 10)" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock("切换虚胖外接圆与真实长方形车身，对比窄门通过性并理解正对障碍停死时的自动脱困设计。");

    html += `
      <div class="preset-tabs">
        <button class="preset-tab is-warn ${state.robotType === "circle" ? "is-active" : ""}" type="button" data-action="ch4-type" data-type="circle">
          <span class="preset-tab-title">① 虚胖圆形包络</span>
          <span class="preset-tab-sub">直径 2.0m &gt; 1.70m · 门前卡死!</span>
        </button>
        <button class="preset-tab ${state.robotType === "rectangle" ? "is-active" : ""}" type="button" data-action="ch4-type" data-type="rectangle">
          <span class="preset-tab-title">② 精准矩形车身 ★</span>
          <span class="preset-tab-sub">车宽 0.5m · ${ch4.rectangle.sim_time}s 直穿窄门!</span>
        </button>
      </div>

      <div class="inspect-card">
        <p class="inspect-title">1.70m 双柱窄门双轮廓实跑对比</p>
        <dl class="inspect-grid">
          <div><dt>两根门柱净间距</dt><dd>${ch4.gate_width_m.toFixed(3)} m</dd></div>
          <div><dt>外接圆 (半径 1.0m) 结果</dt><dd>受阻未达 (直径比门还宽 0.3m)</dd></div>
          <div><dt>长方形 (1.2×0.5m) 结果</dt><dd><strong>${ch4.rectangle.sim_time} s 顺利穿门抵达!</strong></dd></div>
          <div><dt>穿门路径总长</dt><dd>${ch4.rectangle.path_len.toFixed(2)} m (左右各留 0.6m 空隙)</dd></div>
        </dl>
      </div>`;

    const answered = state.answer !== null;
    html += `
      <section class="panel-block">
        <p class="panel-label">正对障碍防发呆机制判断</p>
        <p class="prompt">程序里专门加了一条保护：如果当前车已经停稳（车速接近 <code>0</code>），而算出来的最佳前进速度也接近 <code>0</code>，就强行命令小车<strong>原地右转</strong>一下。这在防什么怪事？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.answer === "save_power" ? "is-wrong" : ""}" type="button" data-action="ch4-answer" data-value="save_power">为了在抵达终点之后原地转圈跳舞庆祝</button>
          <button class="choice ${answered ? "is-correct" : ""}" type="button" data-action="ch4-answer" data-value="break_symmetry">防“三点一线对称发呆”！当小车正对着一颗障碍柱停住、而目标点偏偏就在障碍柱正后方（朝向偏差恰好 0°）时，往前走撞柱子、往左右转又让朝向扣分变多，原地不动反而成了扣分最低点；强行右转一下就能拧开车头破局绕过去！</button>
        </div>
      </section>`;

    if (!answered) {
      html += `<div class="hint-row"><button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button></div>`;
    } else {
      const msg =
        "所有基于局部打分的避障器都会遇到这种“左右对称不知道往哪偏”的平衡死点——轻轻推偏一下车头打破对称，僵局瞬间化解！";
      if (state.answer === "break_symmetry") {
        html += state.helpUsed
          ? callout("neutral", `<strong>三点一线对称死点需主动给角速度打破僵局。</strong>${msg}`)
          : callout("correct", `<strong>洞察入微！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>这是局部避障最经典的“驴子在两捆草中间饿死”对称陷阱！拧一下车头就能破局！</strong>${msg}`);
      }

      html += deepDiveHtml(
        "再深入一点：源码 local_ob 旋转矩阵与 robot_stuck_flag_cons 单元测试",
        "仓库 <code>calc_obstacle_cost</code> 用旋转矩阵把障碍相对坐标转入车身系后执行四条轴向比较 <code>|lx| &le; robot_length/2</code> 与 <code>|ly| &le; robot_width/2</code>；第 154–160 行当 <code>|best_u[0]| &lt; 0.001</code> 且 <code>|x[3]| &lt; 0.001</code> 时令 <code>best_u[1] = -max_delta_yaw_rate</code>，对应仓库 <code>tests/test_dynamic_window_approach.py</code> 中的 <code>test_stuck_main()</code> 用例。"
      );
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
      kicker: "233 拍 (23.3s) 滚动闭环全记录 · 看远 3.0 秒，只走 0.1 秒",
      title: "每拍用 3.0 秒圆弧扇像车大灯一样探路，脚下只迈 0.1 秒就重新看路重算！",
      caption: "上图展示当拍 9 条探路圆弧扇面与实走轨迹，下图为全程前进速度与转向曲线。",
      legend: [
        { swatch: "swatch-best", label: "已走轨迹与当拍选中弧" },
        { swatch: "swatch-fan", label: "可达小窗安全探路扇面" },
        { swatch: "swatch-collide", label: "碰障淘汰候选弧" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock("切换 5 个闭环时刻快照，观察固定曲率的单段圆弧怎样靠每 0.1 秒重选拼接出灵巧 S 弯。");

    html += `
      <div class="preset-tabs five">
        ${ch5.snapshots
          .map(
            (s, i) => `
          <button class="preset-tab ${state.snapIdx === i ? "is-active" : ""}" type="button" data-action="ch5-snap" data-idx="${i}">
            <span class="preset-tab-title">t = ${s.time_s.toFixed(1)}s</span>
            <span class="preset-tab-sub">速 ${s.u_deg[0].toFixed(2)} · 转 ${s.u_deg[1] >= 0 ? "+" : ""}${s.u_deg[1].toFixed(0)}°</span>
          </button>`
          )
          .join("")}
      </div>

      <div class="inspect-card">
        <p class="inspect-title">当前闭环时刻（t = ${snap.time_s.toFixed(1)} s）控制快照</p>
        <dl class="inspect-grid">
          <div><dt>当前车位与朝向</dt><dd>(${snap.state[0].toFixed(2)}, ${snap.state[1].toFixed(2)}, ${((snap.state[2] * 180) / Math.PI).toFixed(1)}°)</dd></div>
          <div><dt>当拍下发口令 [速, 转]</dt><dd>[${snap.u_deg[0].toFixed(2)} m/s, ${snap.u_deg[1] >= 0 ? "+" : ""}${snap.u_deg[1].toFixed(1)}°/s]</dd></div>
          <div><dt>当拍可达前进速度窗</dt><dd>[${snap.dw[0].toFixed(2)}, ${snap.dw[1].toFixed(2)}] m/s</dd></div>
          <div><dt>当拍可达转向速度窗</dt><dd>[${snap.dw[2].toFixed(1)}°, ${snap.dw[3].toFixed(1)}°]/s</dd></div>
        </dl>
      </div>`;

    const answered = state.answer !== null;
    html += `
      <section class="panel-block">
        <p class="panel-label">看远走近核心直觉判断</p>
        <p class="prompt">单次探路假设未来 3 秒内速度不变，所以只能画出<strong>单向弯曲的圆弧</strong>（画不出 S 弯）；那为什么小车最终走出来的青色实线却能左绕右闪扭出丝滑的 S 形路线？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.answer === "post_spline" ? "is-wrong" : ""}" type="button" data-action="ch5-answer" data-value="post_spline">跑完之后拿修图软件把路线描圆润了</button>
          <button class="choice ${answered ? "is-correct" : ""}" type="button" data-action="ch5-answer" data-value="receding_horizon">靠“看远 3 秒、只迈 0.1 秒”的滚动重算！虽然探路时用常速圆弧简化计算，但小车只走开头 0.1 秒，下一拍立刻根据新位置改挑另一段弯度甚至反方向弯的圆弧——233 小段圆弧首尾相切就流淌成了任意灵巧的 S 弯！</button>
        </div>
      </section>`;

    if (!answered) {
      html += `<div class="hint-row"><button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button></div>`;
    } else {
      const msg =
        "“用极简的圆弧往前看 3 秒保安全，靠每秒 10 次高频重挑获得无限灵活的走位，连突然窜出来的行人也能当场换弧避开”——这就是<strong>滚动时域（Receding Horizon）</strong>的精髓，也是第 17 课模型预测控制 MPC 的共同灵魂！";
      if (state.answer === "receding_horizon") {
        html += state.helpUsed
          ? callout("neutral", `<strong>高频滚动重算把简单圆弧基元拼接成复杂灵巧轨迹。</strong>${msg}`)
          : callout("correct", `<strong>透彻！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>没有任何事后修图！全靠每 0.1 秒实时换选新圆弧首尾相切而成！</strong>${msg}`);
      }

      html += deepDiveHtml(
        "再深入一点：Fox 1997 原论文里的第三个窗口“可刹停安全窗 Va”",
        "在 Dieter Fox 等人 1997 年提出 DWA 的原始论文中，除了硬件框 <code>Vs</code> 和单拍惯性框 <code>Vd</code>，还定义了第三个安全刹停集合 <code>Va = {(v, ω) | v &le; sqrt(2 · dist(v,ω) · a_break)}</code>，严格保证车在撞上该圆弧前方障碍物前一定来得及刹停。本仓库教学版通过设置长达 <code>3.0 s</code> 的探路时域起到了近似的前瞻保护作用。"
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
          <li><strong>速度盘里挑圆弧：</strong>把搜索舞台从地面折线搬进“前进 × 转向”控制盘，每条候选轨迹天生是车轮走得顺的光滑圆弧。</li>
          <li><strong>双框重叠锁惯性：</strong>拿硬件极速大框套住 <code>0.1 秒</code> 电机惯性小框，杜绝违背惯性的空头支票，并把十万格搜索缩成三百格。</li>
          <li><strong>硬线软垫看远走：</strong>碰障一票否决守红线，“距离倒数”软气垫防贴墙擦边；每拍探路 <code>3.0 秒</code>、脚下只迈 <code>0.1 秒</code> 拼出灵巧 S 弯。</li>
          <li><strong>全局局部双剑合璧：</strong>局部 3 秒视野怕 U 型死胡同口袋，实战由全局规划（A* / RRT*）绕墙指大路、局部 DWA 沿途灵巧避近障！</li>
        </ol>
        <p class="next-lesson">
          <strong>衔接与下一步：</strong><br>
          • 回看概念桥：<a class="inline-link" href="../velocity-window/index.html">第 14.5 课：速度盘圆弧、惯性小窗与看远走近</a> · 感知前课：<a class="inline-link" href="../icp-matching/index.html" data-external="true">第 14 课：ICP 点云配准</a><br>
          • 下一站先走概念桥：<a class="inline-link" href="../optimal-feedback/index.html">第 15.5 课：阻尼刹车、平方总账与前馈扛弯</a> → 再进 <a class="inline-link" href="../lqr-steer/index.html" data-external="true">第 16 课：LQR 最优转向控制</a>（从手工试凑参数升级到自动权衡“压线准 vs 打舵柔”的最优控制主线！）<br>
          • 全局总览：返回 <a class="inline-link" href="../index.html">20 门算法学习地图</a>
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
      kicker: "单变量受控实验与能力边界 · 软气垫轻重、探路远近与 U 型死胡同",
      title: "调轻软气垫大胆钻内缝 (17.5s) vs U 型凹墙死胡同受困（需全局 A* 绕墙引路）！",
      caption: "蓝虚线示意全局规划器怎样从外侧引导局部 DWA 绕开 U 型口袋。",
      legend: [
        { swatch: "swatch-best", label: "成功抵达轨迹" },
        { swatch: "swatch-collide", label: "U 型凹墙与受困轨迹" },
        { swatch: "swatch-goal", label: "目标 (10,10) 与全局引导线" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock("先预测 U 型凹墙对纯局部 DWA 的影响，再对比四组受控实验，打通全局规划与局部避障的双层分工。");

    if (!revealed) {
      html += `
        <section class="panel-block">
          <p class="panel-label">先预测再揭示</p>
          <p class="prompt">如果在起点 <code>(0, 0)</code> 与右上目标 <code>(10, 10)</code> 连线正中间横着一道开口朝向起点的 <strong>U 型半包围凹墙</strong>，不接全局地图搜路、只靠眼前 3 秒视野的纯局部 DWA 会怎样走？</p>
          <div class="choice-row stacked">
            <button class="choice" type="button" data-action="ch6-predict" data-value="auto_bypass">自动倒车退回起点，从几米外大圈绕过整座 U 型凹墙直奔终点</button>
            <button class="choice" type="button" data-action="ch6-predict" data-value="trapped_in_u">被“对准右上终点”的打分一路诱进 U 型口袋深处！等 3 秒探路弧撞见底墙时已三面环墙，往外退又违背目标方向扣大分，最终困死在口袋里！</button>
          </div>
        </section>
        <div class="hint-row">
          <button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button></div>`;
    } else {
      const msg =
        "实跑揭晓：没有全局搜路指引时，DWA 只看未来 3 秒谁更朝向右上角 <code>(10, 10)</code>，一头钻进 U 型口袋后进退两难彻底受困！再切换另外三组按钮看调参规律：把障碍软气垫比重调低（<code>0.18</code>）会让小车大胆穿插内侧窄缝，<code>17.5 s</code> 闪电抵达但离柱心仅 <code>0.405 m</code>（车身侧边余量仅剩 <code>15 cm</code>）；把探路时间缩到 <code>1.0 s</code> 则视野只剩眼前 1 米，快撞上才急打方向！";
      if (state.prediction === "trapped_in_u") {
        html += state.helpUsed
          ? callout("neutral", `<strong>纯局部 3 秒视野看不穿大尺度 U 型死胡同。</strong>${msg}`)
          : callout("correct", `<strong>一针见血！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>看左侧橙色路线！没有全局地图记忆的小车怎么肯往反方向退好几米绕墙呢？当场钻进口袋卡死啦！</strong>${msg}`);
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
            <div><dt>是否顺利到达终点</dt><dd><strong>${cur.reached ? "✓ 安全抵达" : "✗ 困在死胡同"}</strong></dd></div>
            <div><dt>行驶耗时 / 路径总长</dt><dd>${cur.sim_time} s / ${cur.path_len.toFixed(2)} m</dd></div>
            <div><dt>全程最近障碍中心距</dt><dd>${cur.min_center_dist.toFixed(3)} m</dd></div>
            <div><dt>车身侧边净剩空隙</dt><dd>${Math.max(0, cur.min_center_dist - 0.25).toFixed(2)} m</dd></div>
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
