/* Interactive state & six-chapter guided flow for the EKF Localization wireframe.
 * Zero persistence: no localStorage/sessionStorage writes; reload returns to Overview.
 */
(() => {
  "use strict";

  const DATA = window.EKF_WIREFRAME;
  const DRAW = window.EKFDraw;

  const RULE_STEPS = [
    "读取这一拍的运动",
    "按运动往前推一步，允许范围变大",
    "观测来了，比较预测与观测",
    "按把握大小折中，更新并收窄范围",
  ];

  const CHAPTERS = [
    {
      id: "why_sensor_fusion",
      shortTitle: "为什么单源传感器不够",
      title: "为什么单靠里程计或单靠 GPS 都不够",
      question: "机器人既有高频里程计（速度+陀螺仪），又有全局 GPS 坐标，为什么不干脆只挑其中一个用？",
      hint: "开关对比黑色“只看里程计”的轨迹在 25 秒末尾偏出多远，以及绿色“原始 GPS”散点有没有朝向、跳动多大。",
      check: {
        prompt: "只靠里程计积分和只看 GPS，误差特点有什么不同？",
        options: [
          "只靠里程计短期乱跳但长期不漂移；GPS 短期平滑但长期无限漂移",
          "只靠里程计短期相对连续但误差随时间累积；GPS 单帧噪声大但误差有界不随时间累积",
          "只要提高采样率，只靠里程计积分也永远不会漂",
        ],
        answer: 1,
        explanation:
          "积分会把每一次微小的速度与角速度误差永久累加下去；而每次 GPS 观测误差独立有界，两者正好优劣互补。",
      },
    },
    {
      id: "covariance_ellipse",
      shortTitle: "用椭圆画不确定度",
      title: "用椭圆画“我有多不确定”",
      question: "只记一个坐标 (x, y) 分不清“十拿九稳”还是“心里没底”——EKF 用什么表达不确定度的大小与方向？",
      hint: "切到“状态 C”，看当 x 与 y 的误差会一起偏时，椭圆的主轴发生了什么变化。",
      check: {
        prompt: "如果 x 方向的误差和 y 方向的误差会一起偏，位置椭圆会有什么特征？",
        options: [
          "椭圆缩成一个点",
          "椭圆主轴倾斜，不再和坐标轴平行",
          "椭圆中心瞬间跳回原点",
        ],
        answer: 1,
        explanation:
          "x 与 y 的误差会一起偏，说明两个方向相关；画出来就是椭圆主轴倾斜。协方差矩阵里的非对角项 P_xy 就是记录这种关联的数字。",
      },
    },
    {
      id: "predict_and_jacobian",
      shortTitle: "预测步：椭圆为什么被拉歪",
      title: "预测步：闭眼走一步，椭圆为什么会被拉歪？",
      question: "只凭里程计往前推算一步时，为什么“可能的位置”会变大，还会被车头方向带歪？能不能一直用同一套固定的放大比例？",
      hint: "打开紫色散开样本，对比那个忽略车头朝向的小圆：看车头角只偏了一点，为什么一步之后的落点会向侧面散开。",
      check: {
        prompt: "机器人只执行了一次预测步、还没看 GPS，位置的可能范围通常会怎样？",
        options: [
          "缩成一个点",
          "向外变大，并随运动方向拉长或转斜",
          "无论怎么开都保持原来的圆",
        ],
        answer: 1,
        explanation:
          "闭眼推算没有新的外部观测，旧的位置与车头朝向误差会沿着运动传下去，再加上这一步新增的运动误差，可能范围必然变大并变形。",
      },
    },
    {
      id: "update_kalman_gain",
      shortTitle: "更新步：该信谁",
      title: "更新步：GPS 来了，该更信预测还是观测？",
      question: "预测点说车在 A，GPS 说车在 B——更新后的落点更靠哪头？为什么只测位置，也能顺带修正车头朝向？",
      hint: "切换“GPS 很准”和“GPS 很吵”，对比结果更靠近预测还是 GPS；再看右下角车头朝向有没有一起被改过来。",
      check: {
        prompt: "完成一次 GPS 观测更新后，位置的可能范围通常会怎样变化？",
        options: [
          "收缩变小（融入了新的位置信息）",
          "比原来的范围更大",
          "只有当观测与预测完全重合时才缩小",
        ],
        answer: 0,
        explanation:
          "独立观测额外提供了一条位置约束；预测与观测两份信息合在一起，不确定范围会收窄。",
      },
    },
    {
      id: "closed_loop_tunnel",
      shortTitle: "闭环呼吸与隧道遮挡",
      title: "两拍合体闭环：膨胀—收缩的呼吸循环",
      question: "把“预测膨胀”与“更新收缩”交替串成闭环会怎样？如果途中穿过一段丢失 GPS 的隧道呢？",
      hint: "开启“模拟隧道丢失 GPS (8.0s~9.2s)”，点“跳到隧道出口 (t=9.2s)”，然后再点一次下一步看 t=9.3s 重获 GPS 的瞬间！",
      check: {
        prompt: "机器人在隧道内丢失 GPS 期间，只按 0.1 s 周期连续执行预测步，状态估计与协方差椭圆怎样演化？",
        options: [
          "退化为航迹推算（位置逐渐漂移），同时置信椭圆随每步叠加噪声像吹气球一样持续膨胀",
          "估计位置停在隧道口不动，椭圆保持不变",
          "椭圆会自动越缩越小",
        ],
        answer: 0,
        explanation:
          "无观测更新时只剩预测外推，PPred 持续膨胀如实反映“越来越没把握”；正因如此，一出隧道拿到首个 GPS 时增益 K 自动接近 1 迅速纠偏。",
      },
    },
    {
      id: "qr_tuning_boundary",
      shortTitle: "Q/R 信任天平与算法边界",
      title: "调参 Q 与 R 的信任天平",
      question: "滤波器里的过程协方差 Q 和观测协方差 R 设偏了会出现什么病症？标准 EKF 在什么场景下会失效？",
      hint: "在实验一里对比 R = 0.15²（迷信 GPS 锯齿乱跳）与 R = 4.5²（怀疑 GPS 转弯滞后）的红线形态与下方误差曲线。",
      check: {
        prompt: "EKF 依赖“单峰高斯椭圆 + 一阶雅可比线性化”。在下列哪种场景下标准 EKF 最容易失效、需换用粒子滤波？",
        options: [
          "开阔场地温和转弯，GPS 具有零均值高斯白噪声",
          "机器人在对称长走廊初始不知道自己在第 2 间还是第 5 间房门口（真实位置概率呈相隔很远的多峰分布）",
          "机器人低速直线行驶且里程计与定位信号均正常",
        ],
        answer: 1,
        explanation:
          "单个高斯椭圆只有一个中心峰值，无法同时表达“既可能在 2 号门、又可能在 5 号门”的多峰分布；强行用一个椭圆罩住两头反而会把均值放在中间错位处。",
      },
    },
  ];

  function createInitialChapterStates() {
    return [
      {
        showDr: true,
        showGps: true,
        showEkf: true,
        answer: null,
        helpUsed: false,
        hintOpen: false,
        checkChoice: null,
        checkRevealed: false,
      },
      {
        ellKey: "tilted_corr",
        answer: null,
        helpUsed: false,
        hintOpen: false,
        checkChoice: null,
        checkRevealed: false,
      },
      {
        showParticles: true,
        showNaive: true,
        showJacobian: true,
        answer: null,
        helpUsed: false,
        hintOpen: false,
        checkChoice: null,
        checkRevealed: false,
      },
      {
        rKey: "r_default",
        prediction: null,
        helpUsed: false,
        hintOpen: false,
        checkChoice: null,
        checkRevealed: false,
      },
      {
        stepIndex: 91,
        phase: 2,
        tunnelOutage: true,
        fullView: false,
        answer: null,
        helpUsed: false,
        hintOpen: false,
        checkChoice: null,
        checkRevealed: false,
      },
      {
        expGroup: "r",
        focusKey: "r_low",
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

  /* ---------- Shared Builders ---------- */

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

  function whyBlock(innerHtml) {
    return `
      <section class="why-block" aria-label="为什么">
        <p class="why-label">为什么</p>
        <div class="why-body">${innerHtml}</div>
      </section>`;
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
        feedback = `<div class="check-feedback">${callout("wrong", "<strong>再想一想：</strong>结合左侧椭圆变化或误差曲线对照，可重选或点击“先看解释”。")}</div>`;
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

  function activeRuleStep(index, state) {
    if (index === 0) return 0;
    if (index === 1) return 1;
    if (index === 2) return 1;
    if (index === 3) return 2;
    if (index === 4) return state.phase === 1 ? 1 : 3;
    return 3;
  }

  function renderRuleRail(stepIdx) {
    dom.ruleRail.innerHTML =
      `<span class="rule-rail-title">滤波递推环</span>` +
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
    const { ctx, width, height } = DRAW.prepareCanvas(dom.sceneCanvas);
    DRAW.drawChapter1(ctx, { x: 0, y: 0, w: width, h: height }, state);

    const m = DATA.chapter1_fusion.metrics;
    setScene({
      kicker: "多源误差特点对照 · 25.0 s 圆弧行驶 (250 拍)",
      title: "只看里程计的漂移 + 乱跳的 GPS → 更稳的 EKF 轨迹",
      caption: "蓝色虚线为评测用真实轨迹（机器人自己并不知道）。",
      legend: [
        { swatch: "swatch-true", label: "真实圆弧" },
        { swatch: "swatch-dr", label: "只看里程计（漂移）" },
        { swatch: "swatch-gps", label: "原始 GPS 散点" },
        { swatch: "swatch-ekf", label: "EKF 融合估计" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock("开关对比只看里程计、只看原始 GPS 与 EKF 融合轨迹，观察为什么融合后的位置误差比任一传感器单用都小。");

    html += `
      <div class="toggle-row">
        <button class="toggle-pill ${state.showDr ? "is-active" : ""}" type="button" data-action="ch1-toggle" data-key="showDr">
          ${state.showDr ? "✓ 只看里程计" : "只看里程计"}
        </button>
        <button class="toggle-pill ${state.showGps ? "is-active" : ""}" type="button" data-action="ch1-toggle" data-key="showGps">
          ${state.showGps ? "✓ 只看原始 GPS" : "只看原始 GPS"}
        </button>
        <button class="toggle-pill ${state.showEkf ? "is-active" : ""}" type="button" data-action="ch1-toggle" data-key="showEkf">
          ${state.showEkf ? "✓ EKF 融合估计" : "EKF 融合估计"}
        </button>
      </div>

      <div class="inspect-card">
        <p class="inspect-title">250 拍定位精度实测对比（数值为平均位置误差 RMSE，越小越好）</p>
        <dl class="inspect-grid">
          <div><dt>只看里程计的平均位置误差 / 终点偏离</dt><dd>${m.dr_rmse.toFixed(3)} m / ${m.dr_final_err.toFixed(2)} m</dd></div>
          <div><dt>只看原始 GPS 的平均位置误差</dt><dd>${m.gps_rmse.toFixed(3)} m（无朝向）</dd></div>
          <div><dt>EKF 融合的平均位置误差</dt><dd>${m.ekf_rmse.toFixed(3)} m（全场最低）</dd></div>
          <div><dt>相对单看 GPS 误差降幅</dt><dd>-43.1%（并恢复朝向与速度）</dd></div>
        </dl>
      </div>`;

    const answered = state.answer !== null;
    html += `
      <section class="panel-block">
        <p class="panel-label">融合增益判断</p>
        <p class="prompt">为什么 EKF 融合后的位置误差（<code>0.207 m</code>）甚至比单看没有累积漂移的原始 GPS（<code>0.364 m</code>）还要显著更低？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.answer === "cheat" ? "is-wrong" : ""}" type="button" data-action="ch1-answer" data-value="cheat">因为 EKF 偷偷读取了蓝色真实轨迹</button>
          <button class="choice ${answered ? "is-correct" : ""}" type="button" data-action="ch1-answer" data-value="smooth">运动模型把前后多帧 GPS 观测在时间上串联起来，用短时连续的物理运动规律滤掉了单帧乱跳噪声</button>
        </div>
      </section>`;

    if (!answered) {
      html += `<div class="hint-row"><button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button></div>`;
    } else {
      const msg =
        "机器人不可能在 <code>0.1 s</code> 内瞬间瞬移半米！里程计提供短时连续性过滤 GPS 的单点毛刺，而 GPS 提供绝对锚点拉住里程计的长期漂移——两份独立带噪信息结合后，信息量大于任一单源。";
      if (state.answer === "smooth") {
        html += state.helpUsed
          ? callout("neutral", `<strong>时空互补降噪。</strong>${msg}`)
          : callout("correct", `<strong>对！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>EKF 的输入里完全没有真实轨迹！</strong>${msg}`);
      }
      html += whyBlock(
        "<p>这就是概率状态估计与前六门规划/控制课的分工：规划与跟踪负责“假设知道在哪之后怎么走”，而 EKF 负责从充满噪声的真实传感器流里实时算出“我现在究竟在哪、朝哪”。</p>"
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
    const { ctx, width, height } = DRAW.prepareCanvas(dom.sceneCanvas);
    DRAW.drawChapter2(ctx, { x: 0, y: 0, w: width, h: height }, state);

    const item =
      DATA.chapter2_ellipses.find((e) => e.key === state.ellKey) || DATA.chapter2_ellipses[2];
    const ell = item.ellipse;

    setScene({
      kicker: "位置不确定度椭圆 · 二维几何",
      title: "椭圆的大小、胖瘦与倾斜角分别代表什么",
      caption: "图中椭圆圈出约 95% 的可能位置范围（与仓库绘图参数一致）。",
      legend: [
        { swatch: "swatch-post-ell", label: "95% 可能位置范围与主轴" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock("切换三种典型的不确定度形状，先看椭圆的长短和倾斜，再把它记成协方差矩阵 P。");

    html += `
      <div class="preset-tabs three">
        ${DATA.chapter2_ellipses
          .map(
            (e) => `
          <button class="preset-tab ${state.ellKey === e.key ? "is-active" : ""}" type="button" data-action="ch2-ell" data-key="${e.key}">
            <span class="preset-tab-title">${e.label.split("：")[0]}</span>
            <span class="preset-tab-sub">${e.label.split("：")[1]}</span>
          </button>`
          )
          .join("")}
      </div>

      <div class="inspect-card">
        <p class="inspect-title">${item.label}</p>
        <dl class="inspect-grid">
          <div><dt>方差 P_xx / P_yy</dt><dd>${ell.pxx.toFixed(2)} / ${ell.pyy.toFixed(2)} m²</dd></div>
          <div><dt>协方差 P_xy</dt><dd>${ell.pxy >= 0 ? "+" : ""}${ell.pxy.toFixed(2)} m²</dd></div>
          <div><dt>椭圆长半轴 a / 短半轴 b</dt><dd>${ell.a.toFixed(2)} m / ${ell.b.toFixed(2)} m</dd></div>
          <div><dt>主轴旋转倾角</dt><dd>${ell.angle_deg.toFixed(1)}°</dd></div>
        </dl>
      </div>`;

    const answered = state.answer !== null;
    html += `
      <section class="panel-block">
        <p class="panel-label">物理含义判断</p>
        <p class="prompt">如果机器人在行驶中位置置信椭圆变得越来越大，这给滤波器传递了什么信号？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.answer === "confident" ? "is-wrong" : ""}" type="button" data-action="ch2-answer" data-value="confident">说明机器人对自己的估计位置越来越有把握，不再需要看 GPS</button>
          <button class="choice ${answered ? "is-correct" : ""}" type="button" data-action="ch2-answer" data-value="uncertain">说明当前位置估计的不确定性变大（把握下降），下一拍收到观测时应该给观测更高的修正权重</button>
        </div>
      </section>`;

    if (!answered) {
      html += `<div class="hint-row"><button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button></div>`;
    } else {
      const msg =
        "协方差矩阵 <code>P</code> 就是滤波器的“自知之明账本”：椭圆小代表心里有底、不怕偶发噪点干扰；椭圆大代表心里没底、急需外部观测拉一把！";
      if (state.answer === "uncertain") {
        html += state.helpUsed
          ? callout("neutral", `<strong>椭圆大小就是不确定度账本。</strong>${msg}`)
          : callout("correct", `<strong>对！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>恰恰相反，椭圆越大越没把握！</strong>${msg}`);
      }
      html += whyBlock(
        "<p>仓库状态有 4 维 <code>[x, y, yaw, v]^T</code>，因此完整的 <code>PEst</code> 是 <code>4×4</code> 矩阵：左上角 <code>2×2</code> 画出位置椭圆，而右上角的跨维协方差则记录着“位置偏差与航向/速度偏差的关联”。</p>"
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

    const jf = DATA.chapter3_jacobian.single_step_jf;
    setScene({
      kicker: "预测步 Predict · 闭眼走一步，范围会怎样变",
      title: "真实散开样本 vs 按当前车头朝向放大的预测椭圆",
      caption: "红虚线小圆完全不考虑车头朝向的影响；看看它会漏掉多少侧向散开。",
      legend: [
        { swatch: "swatch-particle", label: "90 个真实散开样本" },
        { swatch: "swatch-pred-ell", label: "按车头朝向放大的椭圆" },
        { swatch: "swatch-ekf", label: "忽略车头朝向的小圆" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock("开关对比真实散开样本、忽略车头朝向的小圆，以及按当前车头朝向放大的预测椭圆，看看车头角只偏一点会怎样变成侧向位置偏差。");

    html += `
      <div class="toggle-row">
        <button class="toggle-pill ${state.showParticles ? "is-active" : ""}" type="button" data-action="ch3-toggle" data-key="showParticles">
          ${state.showParticles ? "✓ 真实散开样本" : "真实散开样本"}
        </button>
        <button class="toggle-pill ${state.showJacobian ? "is-active" : ""}" type="button" data-action="ch3-toggle" data-key="showJacobian">
          ${state.showJacobian ? "✓ 按车头朝向放大的椭圆" : "按车头朝向放大的椭圆"}
        </button>
        <button class="toggle-pill ${state.showNaive ? "is-active" : ""}" type="button" data-action="ch3-toggle" data-key="showNaive">
          ${state.showNaive ? "✓ 忽略车头朝向的小圆" : "忽略车头朝向的小圆"}
        </button>
      </div>

      <div class="inspect-card">
        <p class="inspect-title">当前 yaw = 35° 时，车头角偏一点会怎样影响下一步位置（dt = 0.1 s）</p>
        <dl class="inspect-grid">
          <div><dt>∂x'/∂yaw = -dt·v·sin(yaw)</dt><dd>${jf.dx_dyaw.toFixed(4)} m/rad</dd></div>
          <div><dt>∂y'/∂yaw = +dt·v·cos(yaw)</dt><dd>+${jf.dy_dyaw.toFixed(4)} m/rad</dd></div>
          <div><dt>∂x'/∂v = dt·cos(yaw)</dt><dd>+${jf.dx_dv.toFixed(4)} s</dd></div>
          <div><dt>∂y'/∂v = dt·sin(yaw)</dt><dd>+${jf.dy_dv.toFixed(4)} s</dd></div>
        </dl>
      </div>`;

    const answered = state.answer !== null;
    html += `
      <section class="panel-block">
        <p class="panel-label">核心机制判断</p>
        <p class="prompt">换个车头朝向，预测椭圆还能沿用同一个固定形状吗？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.answer === "linear" ? "is-wrong" : ""}" type="button" data-action="ch3-answer" data-value="linear">能，因为时间步长每一拍都固定</button>
          <button class="choice ${answered ? "is-correct" : ""}" type="button" data-action="ch3-answer" data-value="nonlinear">不能，因为车头朝向变了，同样的角度误差会朝不同方向变成位置偏差</button>
        </div>
      </section>`;

    if (!answered) {
      html += `<div class="hint-row"><button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button></div>`;
    } else {
      const msg =
        "车头朝向是一个范围时，一步之后的落点会从椭圆变成微弯的“月牙”；EKF 在当前朝向处取一组局部斜率，把这片月牙近似成一个椭圆。这组“车头偏一点，下一步会横向偏多少”的斜率，就是<strong>雅可比矩阵 J_f</strong>。";
      if (state.answer === "nonlinear") {
        html += state.helpUsed
          ? callout("neutral", `<strong>用当前车头朝向取局部斜率。</strong>${msg}`)
          : callout("correct", `<strong>太准了！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>时间步长固定，但车头朝向会改变误差传递的方向！</strong>${msg}`);
      }
      html += whyBlock(
        "<p>看画布上的红虚线小圆：如果不用 <code>J_f</code> 把航向角不确定度投影过来，滤波器就会严重低估横向跑偏风险！<code>J_f</code> 不但撑大了侧向宽度，还在 <code>PPred</code> 里种下了“位置偏左 ↔ 航向角偏左”的非零相关性，为下一章埋下伏笔。</p>"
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

    const ch4 = DATA.chapter4_update;
    const revealed = state.prediction !== null;
    const curCase = revealed
      ? ch4.cases.find((c) => c.key === state.rKey) || ch4.cases[1]
      : ch4.cases[1];

    setScene({
      kicker: "更新步 Update · GPS 来了，该更信谁",
      title: "预测说一个位置，GPS 说另一个位置：最后落在哪，范围怎么变",
      caption: "橙色虚线是预测时的范围，青色实线是看过 GPS 后收窄的范围。",
      legend: [
        { swatch: "swatch-pred-ell", label: "预测位置与范围" },
        { swatch: "swatch-gps", label: "GPS 测点与噪声圈" },
        { swatch: "swatch-post-ell", label: "更新后的位置与范围" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock("先猜 GPS 变得更吵以后，估计会更靠预测还是更靠观测；再切换三档噪声，看位置和车头朝向怎么变。");

    if (!revealed) {
      html += `
        <section class="panel-block">
          <p class="panel-label">先预测再揭示</p>
          <p class="prompt">当前预测在 <code>(4.20, 1.80)</code>，GPS 报在 <code>(5.15, 2.55)</code>。如果驶入高楼区后，GPS 从“比较准”变成“非常吵”，更新后的估计点会更靠近哪边？</p>
          <div class="choice-row stacked">
            <button class="choice" type="button" data-action="ch4-predict" data-value="toward_gps">更靠近 GPS，甚至直接跳到 (5.15, 2.55)</button>
            <button class="choice" type="button" data-action="ch4-predict" data-value="stay_pred">几乎留在预测点附近，不被大噪声 GPS 带跑</button>
          </div>
        </section>
        <div class="hint-row">
          <button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button></div>`;
    } else {
      const msg =
        "这个在预测和观测之间决定“信谁多一点”的权重，叫<strong>卡尔曼增益 <code>K</code></strong>。在 <code>K = PPred·H^T·(H·PPred·H^T + R)^(-1)</code> 中，<code>R</code> 在分母位置：<code>R = 2.5²</code> 时 <code>K ≈ 0.06</code>（约 94% 信预测）；换成高精 <code>R = 0.3²</code> 时 <code>K ≈ 0.81</code>（约 81% 信 GPS）！";
      if (state.prediction === "stay_pred") {
        html += state.helpUsed
          ? callout("neutral", `<strong>谁不确定度小就听谁的。</strong>${msg}`)
          : callout("correct", `<strong>预测准确！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>观测越吵越不能盲信！</strong>${msg}`);
      }

      html += `
        <div class="preset-tabs three">
          ${ch4.cases
            .map(
              (c) => `
            <button class="preset-tab ${state.rKey === c.key ? "is-active" : ""}" type="button" data-action="ch4-r" data-key="${c.key}">
              <span class="preset-tab-title">R = ${c.r_sigma}²</span>
              <span class="preset-tab-sub">K ≈ ${c.k_xx.toFixed(2)}</span>
            </button>`
            )
            .join("")}
        </div>

        <div class="inspect-card">
          <p class="inspect-title">${curCase.label}</p>
          <dl class="inspect-grid">
            <div><dt>位置增益 K_xx / K_yy</dt><dd>${curCase.k_xx.toFixed(3)} / ${curCase.k_yy.toFixed(3)}</dd></div>
            <div><dt>更新后位置 xEst</dt><dd>(${curCase.est_xy[0].toFixed(2)}, ${curCase.est_xy[1].toFixed(2)}) m</dd></div>
            <div><dt>椭圆长半轴收缩</dt><dd>${ch4.pred_ell.a.toFixed(2)} → ${curCase.post_ell.a.toFixed(2)} m</dd></div>
            <div><dt>顺带修正隐藏航向 Δyaw</dt><dd>+${curCase.delta_yaw_deg.toFixed(2)}°（速度 ${curCase.delta_v >= 0 ? "+" : ""}${curCase.delta_v.toFixed(2)}）</dd></div>
          </dl>
        </div>`;

      html += whyBlock(
        "<p><strong>惊喜发现：GPS 根本没有指南针，为什么航向角 yaw 也被自动修正了？</strong><br>因为上一章 <code>J_f</code> 让预测协方差 <code>PPred</code> 记住了“位置偏左上 ↔ 航向角偏大”的跨维相关性，所以 <code>4×2</code> 增益矩阵 <code>K</code> 的第 3 行非零，位置残差 <code>y</code> 直接帮隐藏的航向角完成了纠偏！</p>"
      );
      html += checkHtml(index, state);
    }

    html += hintHtml(index, state);
    html += footerHtml(index);
    dom.coachContent.innerHTML = html;
  }

  /* ---------- Chapter 5 ---------- */

  function renderChapter5(index, state) {
    dom.canvasWrap.classList.remove("is-tall");
    const { ctx, width, height } = DRAW.prepareCanvas(dom.sceneCanvas);
    DRAW.drawChapter5(ctx, { x: 0, y: 0, w: width, h: height }, state);

    const ch5 = DATA.chapter5_closed_loop;
    const steps = state.tunnelOutage ? ch5.outage_steps : ch5.normal_steps;
    const cur = steps[state.stepIndex];

    setScene({
      kicker: `预测—更新闭环呼吸 · 第 ${cur.step} / ${steps.length} 拍 (t = ${cur.t.toFixed(1)} s)`,
      title: state.tunnelOutage
        ? "含隧道 GPS 遮挡 (8.0s~9.2s)：无观测膨胀与出隧道瞬时收紧"
        : "正常闭环：每 0.1s 经历一次“预测微胀 → 更新收紧”",
      caption: "紫色粗带标出 8.0s~9.2s 模拟隧道无 GPS 区间。",
      legend: [
        { swatch: "swatch-pred-ell", label: "预测椭圆 PPred" },
        { swatch: "swatch-post-ell", label: "更新后椭圆 PEst" },
        { swatch: "swatch-gps", label: "当拍 GPS 观测 z" },
        { swatch: "swatch-ekf", label: "EKF 历史轨迹" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock("按“预测 → 更新”双微步推进闭环，并体验隧道遮挡期间椭圆持续膨胀与重获信号瞬间的自动大增益拉回。");

    html += `
      <section class="panel-block">
        <p class="panel-label">当拍两阶段切换</p>
        <div class="micro-bar">
          <button class="micro-btn ${state.phase === 1 ? "is-active" : "is-done"}" type="button" data-action="ch5-phase" data-phase="1">① 预测拍（外推膨胀）</button>
          <button class="micro-btn ${state.phase === 2 ? "is-active" : ""}" type="button" data-action="ch5-phase" data-phase="2">② 更新拍（融合收紧）</button>
        </div>
      </section>

      <div class="action-row">
        <button class="button ghost small" type="button" data-action="ch5-step" data-delta="-1" ${state.stepIndex <= 0 ? "disabled" : ""}>← 上一拍</button>
        <button class="button primary small" type="button" data-action="ch5-next-half">下一半拍 →</button>
        <button class="button ghost small" type="button" data-action="ch5-step" data-delta="10" ${state.stepIndex >= steps.length - 1 ? "disabled" : ""}>快进 +1.0s</button>
        <button class="button quiet small" type="button" data-action="ch5-jump-tunnel">跳到隧道末 (9.2s)</button>
      </div>

      <div class="toggle-row">
        <button class="toggle-pill ${state.tunnelOutage ? "is-active" : ""}" type="button" data-action="ch5-toggle-tunnel">
          ${state.tunnelOutage ? "✓ 模拟隧道丢失 GPS (8.0~9.2s)" : "模拟隧道丢失 GPS (8.0~9.2s)"}
        </button>
        <button class="toggle-pill ${state.fullView ? "is-active" : ""}" type="button" data-action="ch5-toggle-view">
          ${state.fullView ? "✓ 全局 25s 视野" : "切换全局 25s 视野"}
        </button>
      </div>

      <div class="inspect-card">
        <p class="inspect-title">t = ${cur.t.toFixed(1)} s 实时状态账本${cur.in_outage ? "（隧道内无 GPS）" : ""}</p>
        <dl class="inspect-grid">
          <div><dt>预测椭圆 → 后验椭圆长半轴</dt><dd>${cur.pred_ell.a.toFixed(2)} m → ${cur.post_ell.a.toFixed(2)} m</dd></div>
          <div><dt>当拍位置卡尔曼增益 K</dt><dd>${cur.in_outage ? "0（跳过更新）" : cur.k_gain.toFixed(3)}</dd></div>
          <div><dt>当前 EKF 估计位置</dt><dd>(${cur.est_xy[0].toFixed(2)}, ${cur.est_xy[1].toFixed(2)}) m</dd></div>
          <div><dt>距真实坐标瞬时误差</dt><dd>${cur.pos_err.toFixed(3)} m</dd></div>
        </dl>
      </div>`;

    const answered = state.answer !== null;
    html += `
      <section class="panel-block">
        <p class="panel-label">自适应恢复判断</p>
        <p class="prompt">在 <code>t = 9.2 s</code> 隧道末端椭圆长半轴胀到了 <code>7.12 m</code>；点一下“下一半拍”到 <code>t = 9.3 s</code> 出隧道首拍，为什么不需要写任何特殊代码，椭圆一拍就缩回 <code>1.69 m</code>？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.answer === "reset" ? "is-wrong" : ""}" type="button" data-action="ch5-answer" data-value="reset">因为代码检测到隧道结束把协方差手动清零了</button>
          <button class="choice ${answered ? "is-correct" : ""}" type="button" data-action="ch5-answer" data-value="auto_k">因为隧道内累积的巨大 PPred 代入增益公式后自动使 K 接近 1，天然高度采信重获的首颗 GPS 并大幅压缩不确定度</button>
        </div>
      </section>`;

    if (!answered) {
      html += `<div class="hint-row"><button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button></div>`;
    } else {
      const msg =
        "这就是维护协方差矩阵 <code>P</code> 最美妙的回报：传感器断流多久、不确定度涨了多少全记在 <code>P</code> 里，信号一恢复，<code>K</code> 的权重自动拉满完成自愈！";
      if (state.answer === "auto_k") {
        html += state.helpUsed
          ? callout("neutral", `<strong>协方差驱动自动增益调节。</strong>${msg}`)
          : callout("correct", `<strong>完全正确！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>完全没有手动重置！</strong>${msg}`);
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
        <p class="eyebrow">规则卡</p>
        <h2 id="summary-title">EKF 定位的四句话</h2>
        <ol class="summary-list">
          <li><strong>互补胜单源：</strong>里程计短时连续但长期漂移，GPS 误差有界但单帧乱跳且无航向；融合后误差低于任一单传感器。</li>
          <li><strong>椭圆记把握：</strong>均值 <code>x</code> 猜位姿，协方差 <code>P</code> 记不确定度大小、方向与跨维相关性（使位置观测也能修正隐藏航向）。</li>
          <li><strong>预测胀、更新缩：</strong>预测步外推状态并用雅可比 <code>J_f</code> 线性化放大椭圆；更新步按不确定度比例算增益 <code>K</code> 折中拉回并收窄椭圆。</li>
          <li><strong>单峰有边界：</strong><code>Q / R</code> 调节对模型与观测的信任天平；遇到多峰对称环境或强非线性时需转向<strong>粒子滤波</strong>或 UKF。</li>
        </ol>
        <p class="next-lesson">
          <strong>课程串联回看：</strong><br>
          • 路径规划：<a class="inline-link" href="../dijkstra/index.html" data-external="true">1. Dijkstra</a> → <a class="inline-link" href="../a-star/index.html" data-external="true">2. A*</a> · <a class="inline-link" href="../rrt/index.html" data-external="true">5. RRT</a> → <a class="inline-link" href="../rrt-star/index.html" data-external="true">6. RRT*</a><br>
          • 路径跟踪：<a class="inline-link" href="../pure-pursuit/index.html" data-external="true">3. Pure Pursuit</a> → <a class="inline-link" href="../stanley/index.html" data-external="true">4. Stanley</a><br>
          • 概率定位：<strong>7. EKF 定位（本课）</strong> → <a class="inline-link" href="../particle-filter/index.html" data-external="true">8. 粒子滤波定位</a>（后续可扩展栅格建图，本平台暂未提供）
        </p>
        <div class="action-row" style="margin-top: 12px;">
          <button class="button ghost small" type="button" data-action="go-overview">回到概览</button>
        </div>
      </section>`;
  }

  function renderChapter6(index, state) {
    dom.canvasWrap.classList.add("is-tall");
    const { ctx, width, height } = DRAW.prepareCanvas(dom.sceneCanvas);
    DRAW.drawChapter6(ctx, { x: 0, y: 0, w: width, h: height }, state);

    const exps = DATA.chapter6_experiments;
    const list = state.expGroup === "q" ? exps.by_q : exps.by_r;
    const revealed = state.prediction !== null;
    const curRun = revealed
      ? list.find((r) => r.key === state.focusKey) || list[1]
      : list[1];

    setScene({
      kicker: "单变量受控调参 · 固定同一传感器噪声序列",
      title:
        state.expGroup === "r"
          ? "实验一 · 只改观测协方差 R（对比迷信 GPS 抖动 vs 怀疑 GPS 滞后）"
          : "实验二 · 只改过程协方差倍率 Q（对比迷信运动模型 vs 怀疑运动模型）",
      caption: "上方看融合轨迹平滑度，下方同步对比每拍真实定位误差。",
      legend: [
        { swatch: "swatch-true", label: "真实圆弧" },
        { swatch: "swatch-gps", label: "原始 GPS 散点" },
        { swatch: "swatch-ekf", label: "当前参数下的 EKF 轨迹" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock("先预测把 R 设得过小的后果，再切换 R 与 Q 两组单变量实验对照轨迹形态和实时误差曲线。");

    if (!revealed) {
      html += `
        <section class="panel-block">
          <p class="panel-label">先预测再揭示</p>
          <p class="prompt">如果工程师过度迷信普通 GPS，把滤波器参数设成极小的 <code>R = 0.15²</code>（告诉滤波器“GPS 几乎没误差”），融合出的红线 <code>xEst</code> 会变成什么样？</p>
          <div class="choice-row stacked">
            <button class="choice" type="button" data-action="ch6-predict" data-value="smooth">变得比默认参数还要光滑平直</button>
            <button class="choice" type="button" data-action="ch6-predict" data-value="jitter">卡尔曼增益 K 过大，红线几乎每拍跟着绿色 GPS 噪点来回锯齿乱跳，平滑度恶化</button>
          </div>
        </section>
        <div class="hint-row">
          <button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button>
        </div>`;
    } else {
      const msg =
        "<code>R = 0.15²</code> 时轨迹呈明显锯齿状（最大误差升至 <strong>0.683 m</strong>，RMSE <code>0.249 m</code>）；反过来设成过大的 <code>R = 4.5²</code> 又过于排斥 GPS，转弯严重滞后外飘（RMSE <code>0.395 m</code>）；只有匹配的默认 <code>R = 1.0²</code> 取得最优 <strong>0.207 m</strong>！";
      if (state.prediction === "jitter") {
        html += state.helpUsed
          ? callout("neutral", `<strong>过信噪点必生锯齿。</strong>${msg}`)
          : callout("correct", `<strong>判断精准！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>恰恰相反，轨迹剧烈锯齿抖动！</strong>${msg}`);
      }

      html += `
        <div class="preset-tabs">
          <button class="preset-tab ${state.expGroup === "r" ? "is-active" : ""}" type="button" data-action="ch6-group" data-group="r">
            <span class="preset-tab-title">实验一：只改观测 R</span>
            <span class="preset-tab-sub">固定仓库默认 Q</span>
          </button>
          <button class="preset-tab ${state.expGroup === "q" ? "is-active" : ""}" type="button" data-action="ch6-group" data-group="q">
            <span class="preset-tab-title">实验二：只改过程 Q</span>
            <span class="preset-tab-sub">固定仓库默认 R</span>
          </button>
        </div>

        <div class="preset-tabs three">
          ${list
            .map(
              (r) => `
            <button class="preset-tab ${!r.is_default ? "is-warn" : ""} ${state.focusKey === r.key ? "is-active" : ""}" type="button" data-action="ch6-focus" data-focus="${r.key}">
              <span class="preset-tab-title">${r.label.split("（")[0]}</span>
              <span class="preset-tab-sub">RMSE ${r.rmse.toFixed(3)}m</span>
            </button>`
            )
            .join("")}
        </div>

        <div class="inspect-card">
          <p class="inspect-title">${curRun.label}（${curRun.sub}）</p>
          <dl class="inspect-grid">
            <div><dt>全程均方根误差 RMSE</dt><dd>${curRun.rmse.toFixed(3)} m</dd></div>
            <div><dt>全场最大瞬时误差</dt><dd>${curRun.max_err.toFixed(3)} m</dd></div>
            <div><dt>25s 末尾瞬时误差</dt><dd>${curRun.final_err.toFixed(3)} m</dd></div>
            <div><dt>参数角色</dt><dd>${curRun.is_default ? "仓库默认均衡配置" : "单变量失配对照"}</dd></div>
          </dl>
        </div>`;

      html += whyBlock(
        "<p>调参看的是<strong>相对比值 Q / R</strong>：<code>Q</code> 大或 <code>R</code> 小代表“更信观测”（响应快但易抖动）；<code>Q</code> 小或 <code>R</code> 大代表“更信模型”（曲线光滑但转弯滞后）。同时谨记 EKF 的结构边界——它只能维护<strong>单个椭圆</strong>，无法表达多峰猜想。</p>"
      );
      html += checkHtml(index, state);

      const checkDone =
        state.checkChoice === CHAPTERS[index].check.answer || state.checkRevealed;
      if (checkDone) {
        html += summaryCardHtml();
      }
    }

    html += hintHtml(index, state);
    html += footerHtml(index);
    dom.coachContent.innerHTML = html;
  }

  /* ---------- Main Dispatch ---------- */

  function renderLesson() {
    const idx = appState.chapterIndex;
    const ch = CHAPTERS[idx];
    const state = appState.chapters[idx];

    dom.lessonTitle.textContent = ch.title;
    dom.chapterPosition.textContent = `第 ${idx + 1} 章 / 共 ${CHAPTERS.length} 章`;

    dom.chapterList.querySelectorAll(".chapter-link").forEach((btn, bIdx) => {
      btn.classList.toggle("is-active", bIdx === idx);
    });

    renderRuleRail(activeRuleStep(idx, state));

    if (idx === 0) renderChapter1(idx, state);
    else if (idx === 1) renderChapter2(idx, state);
    else if (idx === 2) renderChapter3(idx, state);
    else if (idx === 3) renderChapter4(idx, state);
    else if (idx === 4) renderChapter5(idx, state);
    else renderChapter6(idx, state);
  }

  function syncModeUI() {
    const isOverview = appState.mode === "overview";
    dom.overviewView.classList.toggle("is-hidden", !isOverview);
    dom.lessonView.classList.toggle("is-hidden", isOverview);
    dom.modeButtons.forEach((btn) => {
      const target = btn.dataset.action === "mode-overview" ? "overview" : "lesson";
      btn.classList.toggle("is-active", target === appState.mode);
    });
    if (isOverview) renderOverview();
    else renderLesson();
  }

  /* ---------- Events ---------- */

  document.addEventListener("click", (ev) => {
    const target = ev.target.closest("[data-action]");
    if (!target) return;
    const action = target.dataset.action;

    if (action === "go-overview" || action === "mode-overview") {
      ev.preventDefault();
      appState.mode = "overview";
      syncModeUI();
      window.scrollTo({ top: 0, behavior: "smooth" });
      return;
    }

    if (action === "mode-lesson" || action === "start-lesson") {
      ev.preventDefault();
      if (action === "start-lesson") appState.chapterIndex = 0;
      appState.mode = "lesson";
      syncModeUI();
      window.scrollTo({ top: 0, behavior: "smooth" });
      return;
    }

    if (action === "open-chapter") {
      appState.chapterIndex = Number(target.dataset.chapter) || 0;
      appState.mode = "lesson";
      syncModeUI();
      window.scrollTo({ top: 0, behavior: "smooth" });
      return;
    }

    const idx = appState.chapterIndex;
    const state = appState.chapters[idx];

    if (action === "reset-chapter") {
      appState.chapters[idx] = createInitialChapterStates()[idx];
      renderLesson();
      return;
    }

    if (action === "prev-chapter" && idx > 0) {
      appState.chapterIndex = idx - 1;
      renderLesson();
      window.scrollTo({ top: 0, behavior: "smooth" });
      return;
    }

    if (action === "next-chapter" && idx < CHAPTERS.length - 1) {
      appState.chapterIndex = idx + 1;
      renderLesson();
      window.scrollTo({ top: 0, behavior: "smooth" });
      return;
    }

    if (action === "toggle-hint") {
      state.hintOpen = !state.hintOpen;
      renderLesson();
      return;
    }

    if (action === "check-answer") {
      state.checkChoice = Number(target.dataset.choice);
      renderLesson();
      return;
    }

    if (action === "reveal-check") {
      state.checkRevealed = true;
      renderLesson();
      return;
    }

    if (action === "show-answer") {
      state.helpUsed = true;
      if (idx === 0) state.answer = "smooth";
      else if (idx === 1) state.answer = "uncertain";
      else if (idx === 2) state.answer = "nonlinear";
      else if (idx === 3) {
        state.prediction = "stay_pred";
        state.rKey = "r_large";
      } else if (idx === 4) {
        state.answer = "auto_k";
        state.stepIndex = 92;
        state.phase = 2;
      } else if (idx === 5) {
        state.prediction = "jitter";
        state.expGroup = "r";
        state.focusKey = "r_low";
      }
      renderLesson();
      return;
    }

    if (action === "ch1-toggle") {
      const k = target.dataset.key;
      state[k] = !state[k];
      renderLesson();
      return;
    }
    if (action === "ch1-answer") {
      state.helpUsed = false;
      state.answer = target.dataset.value;
      renderLesson();
      return;
    }

    if (action === "ch2-ell") {
      state.ellKey = target.dataset.key;
      renderLesson();
      return;
    }
    if (action === "ch2-answer") {
      state.helpUsed = false;
      state.answer = target.dataset.value;
      renderLesson();
      return;
    }

    if (action === "ch3-toggle") {
      const k = target.dataset.key;
      state[k] = !state[k];
      renderLesson();
      return;
    }
    if (action === "ch3-answer") {
      state.helpUsed = false;
      state.answer = target.dataset.value;
      renderLesson();
      return;
    }

    if (action === "ch4-predict") {
      state.helpUsed = false;
      state.prediction = target.dataset.value;
      state.rKey = "r_large";
      renderLesson();
      return;
    }
    if (action === "ch4-r") {
      state.rKey = target.dataset.key;
      renderLesson();
      return;
    }

    if (action === "ch5-phase") {
      state.phase = Number(target.dataset.phase);
      renderLesson();
      return;
    }
    if (action === "ch5-next-half") {
      if (state.phase === 1) {
        state.phase = 2;
      } else if (state.stepIndex < DATA.chapter5_closed_loop.normal_steps.length - 1) {
        state.stepIndex += 1;
        state.phase = 1;
      }
      renderLesson();
      return;
    }
    if (action === "ch5-step") {
      const maxIdx = DATA.chapter5_closed_loop.normal_steps.length - 1;
      state.stepIndex = Math.max(0, Math.min(maxIdx, state.stepIndex + Number(target.dataset.delta)));
      state.phase = 2;
      renderLesson();
      return;
    }
    if (action === "ch5-jump-tunnel") {
      state.tunnelOutage = true;
      state.stepIndex = 91;
      state.phase = 2;
      renderLesson();
      return;
    }
    if (action === "ch5-toggle-tunnel") {
      state.tunnelOutage = !state.tunnelOutage;
      renderLesson();
      return;
    }
    if (action === "ch5-toggle-view") {
      state.fullView = !state.fullView;
      renderLesson();
      return;
    }
    if (action === "ch5-answer") {
      state.helpUsed = false;
      state.answer = target.dataset.value;
      state.stepIndex = 92;
      state.phase = 2;
      renderLesson();
      return;
    }

    if (action === "ch6-predict") {
      state.helpUsed = false;
      state.prediction = target.dataset.value;
      state.expGroup = "r";
      state.focusKey = "r_low";
      renderLesson();
      return;
    }
    if (action === "ch6-group") {
      state.expGroup = target.dataset.group;
      state.focusKey = state.expGroup === "q" ? "q_low" : "r_low";
      renderLesson();
      return;
    }
    if (action === "ch6-focus") {
      state.focusKey = target.dataset.focus;
      renderLesson();
      return;
    }
  });

  window.addEventListener("resize", () => {
    if (appState.mode === "overview") renderOverview();
    else renderLesson();
  });

  renderStaticLists();
  syncModeUI();
})();
