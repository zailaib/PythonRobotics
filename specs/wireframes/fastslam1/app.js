/* Interactive state & six-chapter first-principles guided flow for the FastSLAM 1.0 wireframe.
 * Zero persistence: no localStorage/sessionStorage writes; reload returns to Overview.
 */
(() => {
  "use strict";

  const DATA = window.FASTSLAM1_WIREFRAME;
  const DRAW = window.FastSlam1Draw;

  const RULE_STEPS = [
    "试走一步：每个分身带点运动扰动往前挪，手里的地图不动",
    "见新路标：每个分身从自己的假定站位，单独记一张 2×2 小卡",
    "见老路标：按读数吻合度给分身打分，并只改这一颗路标的小卡",
    "按分复制：分身分化太大时，把高分分身连同整套小卡一起复制",
  ];

  const CHAPTERS = [
    {
      id: "rao_blackwell_factorization",
      shortTitle: "为什么大表能拆成小账本",
      title: "为什么要拆掉那张大表？假定车路已知，路标就互不牵连",
      question: "第 10 课里所有路标的误差绑在同一张大表里；如果在某个分身的世界里“车每一步走在哪”已经假定清楚了，路标 #1 和路标 #5 的误差还会互相牵连吗？",
      hint: "看右侧上下两张图：为什么第 10 课紫色交叉格全满，而本课单个分身手里的路标表除了对角线上的 8 张 2×2 绿卡外，其余区域全白为零？",
      check: {
        prompt: "既然分身这么好用，为什么不干脆连 2×2 小椭圆也省掉，直接让每个分身靠随机撒点同时硬猜“车的位置 + 所有路标的坐标”？",
        options: [
          "因为分身不能表示平面坐标",
          "未知量一多就会撞上高维盲猜困境：同时猜准几十上百个坐标的概率几乎为零；只让分身猜 3 个数的车位姿，把条件独立的路标交给各自 2×2 小账本精算，才算得动也猜得中",
          "因为路标每拍都在自己乱跑",
        ],
        answer: 1,
        explanation:
          "这正是混合拆账（文献称 Rao-Blackwell 化）的第一性原理：难算但只有 3 个数的“车在哪”交给分身群保留多假设；一旦车路给定就能算清的“路标在哪”，交给互不打扰的 2×2 小账本！",
      },
    },
    {
      id: "particle_anatomy_and_init",
      shortTitle: "一人一本私人地图册",
      title: "剖开一个分身：一人揣一本私人地图册",
      question: "不再维护全局大表后，单个分身手里记了什么？当 3 个站位不同的分身收到同一笔“距离 + 方向”读数时，为什么画出的新路标中心不同、各自的 2×2 椭圆却一样大？",
      hint: "来回切换分身 #A、#B、#C，再打开“叠加 36 个分身的投射散布”，对比单个 2×2 椭圆与整片扇形点云各表达了哪一部分不确定度。",
      check: {
        prompt: "默认派出 100 个分身、环境里共有 8 颗路标时，全场在内存里一共维护了多少张独立的 2×2 路标小账本？",
        options: [
          "全场一共只有 1 张共享的 2×2 小账本",
          "全场只有 8 张，100 个分身共用同一套路标坐标",
          "100 × 8 = 800 张独立的 2×2 小账本（每个分身各自保管专属于它那条假定车路的 8 颗路标位置与椭圆）",
        ],
        answer: 2,
        explanation:
          "每个分身都是一名自给自足的“平行世界记录员”：坚信自己走过的那条车路，并按这条车路独立推算一整本私人地图册。",
      },
    },
    {
      id: "predict_and_2x2_cholesky",
      shortTitle: "走一步只改一张小账本",
      title: "走一步、看一眼：每次只改被看到的那张 2×2 小账本",
      question: "车往前试走一步，随后只看到老路标 LM#1 时，这个分身手里的“车位”和“4 张路标小账本”分别哪一项变了、哪几项完全没动？",
      hint: "依次点 ① 观测前 → ② 分身试走一步 → ③ 只看一眼 LM#1，盯住右侧卡片里车位与 4 颗路标哪几行变色、哪几行保持 Δ=0。",
      check: {
        prompt: "如果某个分身的地图册里已经记下了 5,000 颗路标，这一拍传感器只看到了其中第 1 号老路标，这个分身需要更新几张 2×2 路标小账本？",
        options: [
          "只更新第 1 号这一张（4 个方差数 + 2 个坐标），其余 4,999 张与它条件独立，完全不用碰",
          "必须把全部 5,000 张小账本重算一遍",
          "连第 1 号也不用改，等走完全程再改",
        ],
        answer: 0,
        explanation:
          "因为在该分身内部车路已经给定，各路标之间没有交叉项；看到哪颗就只翻出哪一张 2×2 小卡片更新，单次观测更新耗时不再随地图总大小暴涨。",
      },
    },
    {
      id: "weight_scoring_hit_test",
      shortTitle: "距离与方向双把关打分",
      title: "给分身打分：距离和相对方向都要对得上",
      question: "既然单个分身看路标时不改自己的车位，走偏的分身怎么被筛掉？看画布上的 4 个候选分身——为什么离 LM#0 距离几乎分毫不差的 P_B 得分反而只有 0.1%？",
      hint: "橙色虚线圆标出了距 LM#0 恰好 6.90m 的位置：P_B 和 P_C 都在圆上！再看它们各自的车头箭头，想想 LM#0 在谁的“车头右后方 -137.4°”。",
      check: {
        prompt: "给分身打分时，除了算上传感器本身的测量误差，还要把“这颗老路标自己当前的 2×2 椭圆有多大”一起算进去。这样做有什么道理？",
        options: [
          "兼顾老路标自己定得准不准：早已定准的老锚点（椭圆小）稍微对不上就严格扣分；刚记下不久还很模糊的路标（椭圆大）就放宽容忍度，避免错怪好分身",
          "纯粹为了凑够运算步骤，换成固定常数完全一样",
          "为了让离路标越远的分身得分越高",
        ],
        answer: 0,
        explanation:
          "分身预测的读数准不准，既取决于传感器手抖，也取决于账本里那颗路标当时有没有定准；把两份不确定范围合在一起衡量偏差，打分才公平。",
      },
    },
    {
      id: "map_resampling_loop_closure",
      shortTitle: "连分身带地图一起复制",
      title: "连分身带地图一起复制：没有大表，怎样隔空修好远处的路标？",
      question: "本课删掉了所有跨路标的交叉格！那第 64.8s 绕回起点只看到老锚点 LM#0 时，靠什么把 25 米外根本没看到的 LM#7 一起修好？",
      hint: "先点“51.0s 西弧”看漂移时各分身怎样记下 LM#7，再对比“64.7s 回环前夕”与“64.8s 重逢回环”左上角紫色 LM#7 点云的收缩，最后切到“8 分身缩小示意”看复制过程！",
      check: {
        prompt: "多轮按分数复制虽然能及时把名额集中到准路线分身上，但对很久以前记下、后来再也没路过的早期老路标会带来什么局限？",
        options: [
          "早期老路标的坐标数字会自动变大",
          "经过几十次复制筛选后，场上 100 个分身很可能全都源自同一个早期祖先，使早期老路标失去跨分身的位置假设多样性",
          "会让传感器最大探测距离变短",
        ],
        answer: 1,
        explanation:
          "当全场分身都继承了同一本早期祖先账本，远古路标若不再被重新看到，就没法再靠分身筛选改善——这种“历史祖先同源退化”正是后续引入全轨迹图优化的原因之一。",
      },
    },
    {
      id: "controlled_experiments_scaling",
      shortTitle: "分身数量、撒点宽度与边界",
      title: "分身撒太窄为什么反而跟丢？分身数量、撒点宽度与方法边界",
      question: "本场景真实里程计带有持续向内偏转的误差；如果过度相信里程计，把每步试走的随机撒点宽度缩得很窄（0.08 倍默认宽度），50 秒下来会更准还是会跟丢？",
      hint: "先做出预测揭示结果，再切换“每步撒点宽度”和“分身数量”两组真实重跑曲线对比。",
      check: {
        prompt: "综合第 10 课 EKF-SLAM 与本课 FastSLAM 1.0，面对“几千颗路标 + 偶尔难以一眼认准老路标”的场景，为什么分身拆账架构更有优势？",
        options: [
          "把单分身地图拆成互不相连的 2×2 小账本（看单颗路标耗时与总路标数无关），而且不同分身可以各自保留不同的认路标假设，不会因一次认错全盘皆输",
          "因为它不需要里程计，也不需要传感器",
          "因为 EKF-SLAM 不能用于少于 100 颗路标的房间",
        ],
        answer: 0,
        explanation:
          "独立 2×2 小账本拆开了平方级算力墙，多分身并行又化解了单椭圆“认错一次再也改不回来”的脆弱性。",
      },
    },
  ];

  function createInitialChapterStates() {
    return [
      {
        showDr: true,
        showParticles: true,
        scaleIdx: 2,
        answer: null,
        helpUsed: false,
        hintOpen: false,
        checkChoice: null,
        checkRevealed: false,
      },
      {
        focusKey: "p_mid",
        showCloud: true,
        answer: null,
        helpUsed: false,
        hintOpen: false,
        checkChoice: null,
        checkRevealed: false,
      },
      {
        stage: "after_update",
        answer: null,
        helpUsed: false,
        hintOpen: false,
        checkChoice: null,
        checkRevealed: false,
      },
      {
        pickedId: null,
        showRangeCircle: true,
        helpUsed: false,
        hintOpen: false,
        checkChoice: null,
        checkRevealed: false,
      },
      {
        viewMode: "loop",
        kfIndex: 4,
        answer: null,
        helpUsed: false,
        hintOpen: false,
        checkChoice: null,
        checkRevealed: false,
      },
      {
        expGroup: "r",
        focusKey: "r_008",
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
        feedback = `<div class="check-feedback">${callout("wrong", "<strong>再想一想：</strong>结合左侧分身的私人地图册与按分复制过程，可重选或点“先看解释”。")}</div>`;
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
    if (index === 0 || index === 1) return 1;
    if (index === 2) return 2;
    if (index === 3) return 2;
    if (index === 4) return 3;
    return 0;
  }

  function renderRuleRail(stepIdx) {
    dom.ruleRail.innerHTML =
      `<span class="rule-rail-title">FastSLAM 1.0 主循环</span>` +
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

    const ch1 = DATA.chapter1_factorization;
    const sp = ch1.scaling_presets[state.scaleIdx] || ch1.scaling_presets[2];

    setScene({
      kicker: "按住车路拆开大表 · 50.0s (8 颗路标 · 100 个分身) 基线",
      title: "左：持续偏航下锁住轨迹与路标 · 右：全耦合大表拆成 8 张独立 2×2 小卡",
      caption: "前 3.0s 原地观察定准起点路标，随后带着持续向内偏转的里程计沿圆弧行驶。",
      legend: [
        { swatch: "swatch-true", label: "真实圆弧" },
        { swatch: "swatch-dr", label: "只看里程计" },
        { swatch: "swatch-particle", label: "100 个位置分身" },
        { swatch: "swatch-lm-est", label: "估计路标 ×" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock("切换路标规模（8 / 500 / 10,000 颗），观察把“车路”交给分身假定后，单次看路标需要改动的数字差了多少倍。");

    html += `
      <div class="toggle-row">
        <button class="toggle-pill ${state.showDr ? "is-active" : ""}" type="button" data-action="ch1-toggle" data-key="showDr">
          ${state.showDr ? "✓ 只看里程计 (误差 3.72m)" : "只看里程计"}
        </button>
        <button class="toggle-pill ${state.showParticles ? "is-active" : ""}" type="button" data-action="ch1-toggle" data-key="showParticles">
          ${state.showParticles ? "✓ 100 个位置分身" : "100 个位置分身"}
        </button>
      </div>

      <div class="preset-tabs three">
        ${ch1.scaling_presets
          .map(
            (p, idx) => `
          <button class="preset-tab ${state.scaleIdx === idx ? "is-active" : ""}" type="button" data-action="ch1-scale" data-idx="${idx}">
            <span class="preset-tab-title">${p.n_lm.toLocaleString()} 颗路标</span>
            <span class="preset-tab-sub">${p.label.split(" ")[0]}</span>
          </button>`
          )
          .join("")}
      </div>

      <div class="inspect-card">
        <p class="inspect-title">${sp.label}：一张大表 vs 100 个分身各拿独立小卡</p>
        <dl class="inspect-grid">
          <div><dt>第 10 课大表总格数</dt><dd>${sp.ekf_cov_entries.toLocaleString()} 个数</dd></div>
          <div><dt>本课 100 分身小卡总数</dt><dd>${sp.fastslam_cov_entries.toLocaleString()} 个数</dd></div>
          <div><dt>只看 1 颗路标需改多少个数</dt><dd>大表 ${sp.ekf_obs_touch.toLocaleString()} vs 本课 ${sp.fastslam_obs_touch}</dd></div>
          <div><dt>50 秒基线轨迹误差</dt><dd>${ch1.dr_rmse.toFixed(2)}m → ${ch1.slam_rmse.toFixed(3)}m (-${ch1.rmse_drop_pct}%)</dd></div>
        </dl>
      </div>`;

    const answered = state.answer !== null;
    html += `
      <section class="panel-block">
        <p class="panel-label">第一性原理判断</p>
        <p class="prompt">为什么一旦在某个分身内部把“车走过的每一步位置”当作已知假设，它账本里不同路标之间的交叉关系就严格等于 <code>0</code>？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.answer === "approx_ignore" ? "is-wrong" : ""}" type="button" data-action="ch1-answer" data-value="approx_ignore">只是为了省算力硬删掉的近似，其实就算知道车的精确轨迹，两颗路标误差也绑在一起</button>
          <button class="choice ${answered ? "is-correct" : ""}" type="button" data-action="ch1-answer" data-value="exact_cond_indep">不是近似！每次传感器测量手抖本来彼此独立；原本把两颗路标绑在一起的唯一共同原因是“不知车在哪”，车路一旦假定给定，这条纽带就彻底断开了</button>
        </div>
      </section>`;

    if (!answered) {
      html += `<div class="hint-row"><button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button></div>`;
    } else {
      const msg =
        "当路标有 <code>10,000</code> 颗时，第 10 课看一眼路牌要重算 <strong>4 亿</strong>个数；而拆开后，100 个分身每人只改自己手里被看到的那 1 张 <code>2×2</code> 小卡（共 <code>100 × 4 = 400</code> 个数），快出整整一百万倍！";
      if (state.answer === "exact_cond_indep") {
        html += state.helpUsed
          ? callout("neutral", `<strong>按住共同原因，两头立刻恢复独立。</strong>${msg}`)
          : callout("correct", `<strong>抓住了最核心的钥匙！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>这不是硬删近似，而是精确成立的条件独立！</strong>${msg}`);
      }
      html += deepDiveHtml(
        "再深入一点：文献里的 Rao-Blackwell 因式分解公式在写什么？",
        "把联合概率写成 <code>P(x_{1:t}, m_1…m_N | z, u) = P(x_{1:t} | z, u) · ∏ P(m_i | x_{1:t}, z)</code>：左边第一项 <code>P(x_{1:t} | z, u)</code> 用 <code>M</code> 个分身采样车走过的路线；右边连乘号表示在给定路线 <code>x_{1:t}</code> 后，<code>N</code> 颗路标互不相关，各自用一个独立的 <code>2×2</code> 卡尔曼滤波精确维护。"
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

    const ch2 = DATA.chapter2_anatomy;
    const ex = ch2.exemplars[state.focusKey] || ch2.exemplars.p_mid;

    setScene({
      kicker: "剖开单个分身 · 首次登记新路标",
      title: `同收读数 (距离 ${ch2.z_meas.r.toFixed(2)}m, 偏左 ${ch2.z_meas.b_deg.toFixed(1)}°)，每个分身从各自假定站位画出新路标`,
      caption: "右侧展示当前选中分身手里的假定车位与 8 张独立 2×2 小账本。",
      legend: [
        { swatch: "swatch-true", label: "真实车位 (5.2, 1.5)" },
        { swatch: "swatch-rfid", label: "真实新路标 LM#2" },
        { swatch: "swatch-ell", label: "单分身 2×2 传感器椭圆" },
        { swatch: "swatch-particle", label: "36 个分身与投射散布" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock("切换偏左、居中、偏右 3 个代表分身并开关 36 分身散布云，看清“车在哪不确定”和“传感器手抖”是怎样分开存放的。");

    const tabs = [
      { key: "p_left", title: "分身 #A (偏左)", sub: `路标偏差 ${ch2.exemplars.p_left.lm_err.toFixed(2)}m` },
      { key: "p_mid", title: "分身 #B (贴真值)", sub: `路标偏差 ${ch2.exemplars.p_mid.lm_err.toFixed(2)}m` },
      { key: "p_right", title: "分身 #C (偏右)", sub: `路标偏差 ${ch2.exemplars.p_right.lm_err.toFixed(2)}m` },
    ];

    html += `
      <div class="preset-tabs three">
        ${tabs
          .map(
            (tb) => `
          <button class="preset-tab ${state.focusKey === tb.key ? "is-active" : ""}" type="button" data-action="ch2-focus" data-key="${tb.key}">
            <span class="preset-tab-title">${tb.title}</span>
            <span class="preset-tab-sub">${tb.sub}</span>
          </button>`
          )
          .join("")}
      </div>

      <div class="toggle-row">
        <button class="toggle-pill ${state.showCloud ? "is-active" : ""}" type="button" data-action="ch2-cloud">
          ${state.showCloud ? "✓ 叠加 36 个分身的投射散布" : "叠加 36 个分身的投射散布"}
        </button>
      </div>

      <div class="inspect-card">
        <p class="inspect-title">${ex.label.replace("粒子", "分身")} · 新路标 LM#2 登记卡</p>
        <dl class="inspect-grid">
          <div><dt>分身假定车位 (x, y, 朝向)</dt><dd>(${ex.pose_xy[0].toFixed(2)}, ${ex.pose_xy[1].toFixed(2)}, ${ex.yaw_deg.toFixed(1)}°)</dd></div>
          <div><dt>推算出的 LM#2 初值</dt><dd>(${ex.lm_xy[0].toFixed(2)}, ${ex.lm_xy[1].toFixed(2)})</dd></div>
          <div><dt>单卡 2×2 椭圆半轴 (1σ)</dt><dd>长 ${ex.ell.a.toFixed(2)}m · 短 ${ex.ell.b.toFixed(2)}m</dd></div>
          <div><dt>距真实 LM#2 偏差</dt><dd>${ex.lm_err.toFixed(3)} m</dd></div>
        </dl>
      </div>`;

    const answered = state.answer !== null;
    html += `
      <section class="panel-block">
        <p class="panel-label">不确定度分工判断</p>
        <p class="prompt">第 10 课登记新路标时，椭圆必须把“车自己的位置误差”也加进去；为什么这里单个分身给新路标画的 <code>2×2</code> 椭圆只算了传感器误差（半轴都是 <code>3.00m × 2.93m</code>），没加车位误差？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.answer === "forgot_pose" ? "is-wrong" : ""}" type="button" data-action="ch2-answer" data-value="forgot_pose">是算法漏掉了车位误差，导致车的不确定度彻底丢失了</button>
          <button class="choice ${answered ? "is-correct" : ""}" type="button" data-action="ch2-answer" data-value="carried_by_swarm">因为在单个分身自己的世界里，车位是已经敲定的假设点（无误差）；而“车在哪不确定”已经由几十上百个分身把 LM#2 投成一片扇形点云自然表达出来了！</button>
        </div>
      </section>`;

    if (!answered) {
      html += `<div class="hint-row"><button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button></div>`;
    } else {
      const msg =
        "两层不确定度各司其职：<strong>分身之间的中心散布</strong>表达“车可能站在不同地方”，<strong>单个分身内的 2×2 小椭圆</strong>只表达“假如车就站在这儿，传感器测距测角有多准”——合在一起一点都没丢！";
      if (state.answer === "carried_by_swarm") {
        html += state.helpUsed
          ? callout("neutral", `<strong>分身间散布管车位，分身内小椭圆管传感器。</strong>${msg}`)
          : callout("correct", `<strong>非常透彻！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>一点都没丢！打开画布上的 36 分身散布看看那片扇形点云！</strong>${msg}`);
      }
      html += deepDiveHtml(
        "再深入一点：对应源码 class Particle 与 add_new_landmark",
        "仓库 <code>fast_slam1.py</code> 的 <code>Particle</code> 保存标量 <code>x, y, yaw, w</code>、<code>8×2</code> 路标坐标表 <code>lm</code> 以及竖着叠放的 8 个 <code>2×2</code> 矩阵 <code>lmP</code>。首见新路标时，<code>add_new_landmark</code> 用极坐标反算初值，并通过雅可比逆变换 <code>Gz⁻¹ · Q · Gz⁻ᵀ</code> 把传感器的距离/角度方差 <code>Q</code> 转成平面上的 <code>2×2</code> 椭圆。"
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

    const ch3 = DATA.chapter3_microsteps;
    const bef1 = ch3.before.landmarks["1"];
    const upd1 = ch3.after_update.landmarks["1"];

    setScene({
      kicker: "单分身一拍拆解 · 先试走一步 → 再局部改卡",
      title: "试走步只动车不动图 · 看一眼 LM#1 只收窄 LM#1 那一张 2×2 小卡",
      caption: "盯住右侧账本：没看到的 LM#0、#2、#6 连一个数字都不用碰。",
      legend: [
        { swatch: "swatch-slam", label: "当前分身车位" },
        { swatch: "swatch-lm-est", label: "本拍看到的 LM#1 (椭圆收窄)" },
        { swatch: "swatch-ell", label: "未看到的老路标 (完全不动)" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock("依次点开“① 观测前 → ② 分身试走一步 → ③ 只看一眼 LM#1”，核对每一步到底改了哪几个数字。");

    html += `
      <div class="preset-tabs three">
        <button class="preset-tab ${state.stage === "before" ? "is-active" : ""}" type="button" data-action="ch3-stage" data-stage="before">
          <span class="preset-tab-title">① 观测前</span>
          <span class="preset-tab-sub">LM#1 差 ${bef1.err.toFixed(2)}m</span>
        </button>
        <button class="preset-tab ${state.stage === "after_predict" ? "is-active" : ""}" type="button" data-action="ch3-stage" data-stage="after_predict">
          <span class="preset-tab-title">② 分身试走一步</span>
          <span class="preset-tab-sub">动车 · 路标全不动</span>
        </button>
        <button class="preset-tab ${state.stage === "after_update" ? "is-active" : ""}" type="button" data-action="ch3-stage" data-stage="after_update">
          <span class="preset-tab-title">③ 只看一眼 LM#1</span>
          <span class="preset-tab-sub">仅 LM#1 缩至 ${upd1.err.toFixed(2)}m</span>
        </button>
      </div>

      <div class="inspect-card">
        <p class="inspect-title">本拍只看到 LM#1 · 单分身账本变化</p>
        <dl class="inspect-grid">
          <div><dt>实测读数 vs 本分身预期读数</dt><dd>(${ch3.z_obs.r.toFixed(2)}m, ${ch3.z_obs.b_deg.toFixed(1)}°) vs (${ch3.zp_pred.r.toFixed(2)}m, ${ch3.zp_pred.b_deg.toFixed(1)}°)</dd></div>
          <div><dt>读数差值 (距离差, 方向差)</dt><dd>[${ch3.dz_innov.dr.toFixed(3)} m, +${ch3.dz_innov.db_deg.toFixed(2)}°]</dd></div>
          <div><dt>LM#1 位置误差 / 椭圆长轴</dt><dd>${bef1.err.toFixed(2)}m→${upd1.err.toFixed(2)}m / ${bef1.ell.a.toFixed(2)}→${upd1.ell.a.toFixed(2)}m</dd></div>
          <div><dt>其余路标与本分身车位改动量</dt><dd>严格为 0（互不牵连）</dd></div>
        </dl>
      </div>`;

    const answered = state.answer !== null;
    html += `
      <section class="panel-block">
        <p class="panel-label">关键机制追问</p>
        <p class="prompt">仔细看右上角第一栏：第 ③ 步把 <code>LM#1</code> 的位置修准了，却<strong>完全没有挪动这个分身自己的车位 <code>(x, y, 朝向)</code></strong>！如果这个分身刚才其实走偏了，FastSLAM 1.0 靠什么纠正车的位置？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.answer === "never_fix" ? "is-wrong" : ""}" type="button" data-action="ch3-answer" data-value="never_fix">FastSLAM 1.0 无法纠正车的位置，车位只能任由里程计一路漂下去</button>
          <button class="choice ${answered ? "is-correct" : ""}" type="button" data-action="ch3-answer" data-value="weight_and_resample">靠分身群层面的“打分 + 按分复制”！单个分身固守自己的假定路线不回头改车位，但走偏的分身预期读数与实测对不上、得分很低，会在按分复制时把名额让给走准的分身！</button>
        </div>
      </section>`;

    if (!answered) {
      html += `<div class="hint-row"><button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button></div>`;
    } else {
      const msg =
        "这正是 FastSLAM 1.0 最鲜明的性格：<strong>单个分身只管往前试走、改自己的小账本，绝不改自己的车位；车位的纠偏交给全群 100 个分身比拼得分、重新分配名额！</strong>（下一课 FastSLAM 2.0 才会进一步让每个分身在落脚时顺便参考一眼当拍读数。）";
      if (state.answer === "weight_and_resample") {
        html += state.helpUsed
          ? callout("neutral", `<strong>个体固守路线，群体打分换名额。</strong>${msg}`)
          : callout("correct", `<strong>豁然开朗！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>如果任由里程计漂早就偏出 6.5 米啦！秘诀在下一章的群体打分筛选！</strong>${msg}`);
      }
      html += deepDiveHtml(
        "再深入一点：源码 update_kf_with_cholesky 为什么用平方根分解更新 2×2 矩阵？",
        "100 个分身 × 8 颗路标在 500 拍里要做数万次 <code>2×2</code> 协方差减法更新。源码先算 <code>S = (S + S.T) * 0.5</code> 保证对称，再用 Cholesky 三角分解将更新写成 <code>P = Pf - W1 · W1^T</code>，避免微小浮点误差让椭圆矩阵失去对称正定性。"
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

    const ch4 = DATA.chapter4_weights;
    const revealed = state.pickedId !== null;
    const cB = ch4.candidates.find((c) => c.id === "P_B");
    const cC = ch4.candidates.find((c) => c.id === "P_C");

    setScene({
      kicker: "按读数吻合度给分身打分 · 画布直接点选",
      title: `点击候选分身预测：谁和老锚点 LM#0 的“距离 + 车头相对方向”最对得上？`,
      caption: "圆点短棒指向每个分身假定的车头朝向；橙色虚线圆上所有点距 LM#0 都是 6.90m。",
      legend: [
        { swatch: "swatch-rfid", label: "已知老锚点 LM#0 (10,-2)" },
        { swatch: "swatch-true", label: "真实车位参考 (虚影)" },
        { swatch: "swatch-lm-est", label: "最高分胜出分身" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock("先核对当前传感器读数与 4 个分身各自的预期读数，再直接在画布上点击 P_A ~ P_D 预测谁拿到最高分。");

    html += `
      <div class="toggle-row">
        <button class="toggle-pill ${state.showRangeCircle !== false ? "is-active" : ""}" type="button" data-action="ch4-ring">
          ${state.showRangeCircle !== false ? "✓ 显示 6.90m 等距圆环" : "显示 6.90m 等距圆环"}
        </button>
      </div>

      <div class="inspect-card">
        <p class="inspect-title">当前传感器读数：距 LM#0 为 ${ch4.z_obs.r.toFixed(2)} m，在车头 ${ch4.z_obs.b_deg.toFixed(1)}°（右后方）</p>
        <dl class="inspect-grid">
          ${ch4.candidates
            .map(
              (c) => `
            <div>
              <dt>${c.id}（车头朝 ${c.yaw_deg.toFixed(0)}°）</dt>
              <dd>预期距离 ${c.pred_r.toFixed(2)}m · 预期方向 ${c.pred_b_deg.toFixed(1)}°${
                revealed ? ` → <strong>${c.w_norm_pct.toFixed(1)}%</strong>` : ""
              }</dd>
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
        `<code>P_C</code> 的预期距离（<code>${cC.pred_r.toFixed(2)}m</code>）和预期相对方向（<code>${cC.pred_b_deg.toFixed(1)}°</code>）与实测几乎严丝合缝，独揽 <strong>${cC.w_norm_pct.toFixed(1)}%</strong> 的分数！再看同样站在 <code>6.90m</code> 等距圆上的 <code>P_B</code>：虽然距离只差 <code>${cB.dr.toFixed(2)}m</code>，但因为它站偏且车头朝向 <code>42°</code>，从它车头看过去 <code>LM#0</code> 变成 <code>${cB.pred_b_deg.toFixed(1)}°</code>（偏了整整 <strong>${cB.db_deg.toFixed(1)}°</strong>），分数直接掉到 <strong>${cB.w_norm_pct.toFixed(1)}%</strong>！`;

      if (state.pickedId === ch4.best_id) {
        html += state.helpUsed
          ? callout("neutral", `<strong>距离和相对方向两把尺子一起把关。</strong>${msg}`)
          : callout("correct", `<strong>一击即中！</strong>${msg}`);
      } else if (state.pickedId === "P_B") {
        html += callout("wrong", `<strong>正好踩中“只看距离圆环、忽略车头方向”的经典陷阱！</strong><br>${msg}`);
      } else {
        html += callout("wrong", `<strong>这个分身连 6.90m 等距圆都没靠上，距离偏差太大啦！</strong><br>${msg}`);
      }

      html += deepDiveHtml(
        "再深入一点：对比第 8 课纯距离信标，多测一个“相对方向”带来了什么？以及源码 compute_weight 怎么算？",
        "第 8 课只有距离读数，单颗信标只能把分身限制在一整圈圆环上，无法直接检查车头歪没歪；本课同时测量相对车头夹角 <code>b = atan2(dy, dx) - yaw</code>，哪怕只看一颗老锚点，也能立刻筛掉车头歪斜的分身。源码 <code>compute_weight</code> 用二维马氏距离平方 <code>dz^T · Sf⁻¹ · dz</code>（其中 <code>Sf = Hf · Pf · Hf^T + Q</code>）代入高斯密度算出似然得分并连乘到 <code>particle.w</code>。"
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

    const ch5 = DATA.chapter5_resampling;
    const lc = ch5.loop_closure;
    const kfs = lc.keyframes;
    const kf = kfs[state.kfIndex] || kfs[4];

    setScene({
      kicker:
        state.viewMode === "comb"
          ? "8 个分身的缩小示意 · 按分数换名额并整本复制地图"
          : `66.0s 整圆回环实验 · 第 ${kf.step} 拍 (t = ${kf.t.toFixed(1)}s)`,
      title:
        state.viewMode === "comb"
          ? "高分分身连同准地图多拿名额，低分错位账本不再留副本，复制后重置均分"
          : "64.7s 盲区散开 (5.47m) → 64.8s 重逢 LM#0 按分复制，车与远端 LM#7 同步收紧！",
      caption:
        state.viewMode === "comb"
          ? "缩小到 8 个分身示意（实际程序对 100 个分身做同样的等距梳子复制）。"
          : "左上角紫点云是 100 个分身各自小账本里的 LM#7 位置分布。",
      legend: [
        { swatch: "swatch-particle", label: "100 个车位分身" },
        { swatch: "swatch-purple", label: "100 本私人账本里的 LM#7" },
        { swatch: "swatch-lm-est", label: "重逢视线与估计路标" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock("切换“66s 整圆回环”与“8 分身缩小复制示意”，看清没有跨路标大表时，重逢起点怎样顺带修好远在西北角的 LM#7。");

    html += `
      <div class="toggle-row">
        <button class="toggle-pill ${state.viewMode === "loop" ? "is-active" : ""}" type="button" data-action="ch5-mode" data-mode="loop">
          ${state.viewMode === "loop" ? "✓ 66s 整圆回环视图" : "66s 整圆回环视图"}
        </button>
        <button class="toggle-pill ${state.viewMode === "comb" ? "is-active" : ""}" type="button" data-action="ch5-mode" data-mode="comb">
          ${state.viewMode === "comb" ? "✓ 8 分身缩小复制示意" : "8 分身缩小复制示意"}
        </button>
      </div>`;

    if (state.viewMode === "loop") {
      const kfBtns = [
        { idx: 0, title: "3.0s 预热毕", sub: "定准起点 LM#0" },
        { idx: 2, title: "51.0s 西弧", sub: "漂移中记下 LM#7" },
        { idx: 3, title: "64.7s 回环前夕", sub: "分身散至 5.47m" },
        { idx: 4, title: "64.8s 重逢回环!", sub: "有效数 12.1 触发复制" },
        { idx: 5, title: "65.5s 持续收紧", sub: "LM#7 散布 0.31m" },
      ];
      html += `
        <div class="preset-tabs three">
          ${kfBtns
            .map(
              (b) => `
            <button class="preset-tab ${b.idx === 3 ? "is-warn" : ""} ${state.kfIndex === b.idx ? "is-active" : ""}" type="button" data-action="ch5-kf" data-idx="${b.idx}">
              <span class="preset-tab-title">${b.title}</span>
              <span class="preset-tab-sub">${b.sub}</span>
            </button>`
            )
            .join("")}
        </div>
        <div class="inspect-card">
          <p class="inspect-title">t = ${kf.t.toFixed(1)} s 回环账本（若从不复制，全程误差恶化至 ${lc.rmse_no_resample.toFixed(2)}m）</p>
          <dl class="inspect-grid">
            <div><dt>有效分身数 / 本拍按分复制</dt><dd>${kf.n_eff.toFixed(2)} / ${kf.did_resample ? "触发 (< 66.7)" : "跳过"}</dd></div>
            <div><dt>车位分身散布 / 位置误差</dt><dd>${kf.spread.toFixed(3)} m / ${kf.pos_err.toFixed(3)} m</dd></div>
            <div><dt>远端未见 LM#7 账本散布</dt><dd>${kf.lm7_spread !== null ? `${kf.lm7_spread.toFixed(3)} m` : "尚未首次看见"}</dd></div>
            <div><dt>开启复制 vs 关闭复制全程误差</dt><dd>${lc.rmse_with_resample.toFixed(3)} m vs ${lc.rmse_no_resample.toFixed(3)} m</dd></div>
          </dl>
        </div>`;
    } else {
      const cb = ch5.comb_demo;
      const dropPct = ((1.0 - cb.mean_lm7_err_after / cb.mean_lm7_err_before) * 100).toFixed(1);
      html += `
        <div class="inspect-card">
          <p class="inspect-title">8 个分身的缩小示意（真实程序对 100 个分身做同样的等距梳子复制）</p>
          <dl class="inspect-grid">
            <div><dt>高分分身 P#2 / P#4 获得名额</dt><dd>P#2 复制 ${cb.clone_counts[2]} 份 · P#4 复制 ${cb.clone_counts[4]} 份</dd></div>
            <div><dt>未分到名额的低分位置</dt><dd>${cb.clone_counts.filter((c) => c === 0).length} 本画偏的小账本自然退场</dd></div>
            <div><dt>复制前远端 LM#7 平均误差</dt><dd>${cb.mean_lm7_err_before.toFixed(3)} m</dd></div>
            <div><dt>连账本复制后 LM#7 平均误差</dt><dd>${cb.mean_lm7_err_after.toFixed(3)} m（直降 ${dropPct}%）</dd></div>
          </dl>
        </div>`;
    }

    const answered = state.answer !== null;
    html += `
      <section class="panel-block">
        <p class="panel-label">回环机制核心判断</p>
        <p class="prompt">第 10 课靠大表里的交叉格隔空拉回老路标；本课已经把跨路标交叉格全删光了，为什么第 <code>64.8s</code> 在起点只看到 <code>LM#0</code>，25 米外根本没看到的 <code>LM#7</code> 散布也会一拍从 <code>0.95m</code> 收紧到 <code>0.31m</code>？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.answer === "secret_ray" ? "is-wrong" : ""}" type="button" data-action="ch5-answer" data-value="secret_ray">因为传感器在 64.8s 偷偷穿墙测到了 25 米外的 LM#7</button>
          <button class="choice ${answered ? "is-correct" : ""}" type="button" data-action="ch5-answer" data-value="bound_to_particle">因为“车走偏和 LM#7 画偏”的关系保存在“哪个分身拿哪本账”里！51s 时走准的分身本来就把 LM#7 记准了；64.8s 看到 LM#0 让这些好分身拿高分，连人带整本小账本一起复制后，全场自然换成了准的 LM#7！</button>
        </div>
      </section>`;

    if (!answered) {
      html += `<div class="hint-row"><button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button></div>`;
    } else {
      const msg =
        "大表把相关性写在“矩阵交叉格”里；FastSLAM 则把相关性隐式存在“分身与私人账本的绑定”里——谁的历史路线经受住了起点老路标的检验，谁沿途记下的整套地图就赢得下一拍的名额！";
      if (state.answer === "bound_to_particle") {
        html += state.helpUsed
          ? callout("neutral", `<strong>相关性藏在“哪个分身配哪套账本”里。</strong>${msg}`)
          : callout("correct", `<strong>彻底想通了！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>64.8s 时 LM#7 远在探测半径之外，一眼都没看到！</strong>${msg}`);
      }
      html += deepDiveHtml(
        "再深入一点：写代码复制分身时，为什么必须“深拷贝”独立的小账本数组？",
        "复制后，几个新副本在下一拍会抽到不同的运动扰动、走向不同的未来路线。如果图省事只复制了数组引用（<code>particles[i].lm = winner.lm</code>），多个分身就会共用同一块地图内存——第 0 号分身改地图会把别人的账本一起篡改，甚至在同一拍对同一块椭圆连缩几十次造成假性锁死！工程实现务必使用 <code>.copy()</code> 或独立拷贝副本。"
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
        <p class="eyebrow">规则卡 · 分身拆账 SLAM 收束</p>
        <h2 id="summary-title">FastSLAM 1.0 的四句话</h2>
        <ol class="summary-list">
          <li><strong>按住车路就拆账：</strong>两颗静止路标只因“不知车在哪”才互相牵连；在单个分身的假定车路下，各路标误差彼此独立，省掉平方级大表。</li>
          <li><strong>分身管车、小卡管图：</strong>分身群在 3 维车位空间试走以承载路线散布；每个分身手里用互不相连的 <code>2×2</code> 小椭圆维护各颗路标。</li>
          <li><strong>距离方向双把关：</strong>单个分身看老路标只改对应那 1 张小卡、不改自身车位；靠距离与相对方向的吻合度给分身打分。</li>
          <li><strong>连车带账本复制：</strong>有效分身数过低时，按分数比例把高分分身连同整本私人小账本独立复制成新名额，重置均分后实现全局回环纠偏。</li>
        </ol>
        <p class="next-lesson">
          <strong>衔接与下一步：</strong><br>
          • 回看概念桥：<a class="inline-link" href="../conditional-independence/index.html">第 10.5 课：条件独立与拆账</a> · 前一课：<a class="inline-link" href="../ekf-slam/index.html" data-external="true">第 10 课：EKF-SLAM</a><br>
          • 直接下一步：先过 <a class="inline-link" href="../precision-proposal/index.html">第 11.5 课：把握度相加与观测牵引</a>，再进 <a class="inline-link" href="../fastslam2/index.html" data-external="true">第 12 课：FastSLAM 2.0</a>（解决盲撒脱靶：让每个分身先看一眼当拍读数再落脚）<br>
          • 全轨迹后端：<a class="inline-link" href="../graph-slam/index.html" data-external="true">第 13 课：图优化 SLAM</a> · 返回 <a class="inline-link" href="../index.html">20 门算法学习地图</a>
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
    const runs = state.expGroup === "np" ? ch6.by_np : ch6.by_r;
    const curRun = revealed
      ? runs.find((r) => r.key === state.focusKey) || runs[0]
      : ch6.by_r[1];

    setScene({
      kicker: "单变量受控实验 · 每步撒点宽度与分身数量",
      title: "撒太窄 (0.08×) 漏掉真路线跟丢 vs 默认 100 分身锁死圆弧 vs 撒太宽 (3.5×) 涣散",
      caption: "下方曲线同步对比同一组传感器读数下三档参数的实时位置误差。",
      legend: [
        { swatch: "swatch-true", label: "真实圆弧" },
        { swatch: "swatch-slam", label: "当前参数估计轨迹" },
        { swatch: "swatch-rfid", label: "8 颗真实路标" },
        { swatch: "swatch-lm-est", label: "最终估计路标 ×" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock("先预测“把每步试走的随机撒点缩得很窄”会发生什么，再切换撒点宽度与分身数量两组受控实验看清 FastSLAM 1.0 的边界。");

    if (!revealed) {
      html += `
        <section class="panel-block">
          <p class="panel-label">先预测再揭示</p>
          <p class="prompt">本场景真实里程计带有持续向内偏转的误差（<code>+0.01 rad/s</code>）；如果过度相信里程计，把分身每步试走的随机撒点宽度缩窄到 <code>0.08 倍</code>，50 秒跑下来会怎样？</p>
          <div class="choice-row stacked">
            <button class="choice" type="button" data-action="ch6-predict" data-value="smoother">分身抱团更紧，画出的轨迹比默认参数更稳更准</button>
            <button class="choice" type="button" data-action="ch6-predict" data-value="deprivation">发生“分身贫化”跟丢：盲撒的小团太窄，连真实轨迹的边都没摸到；打分和复制只能在错位分身里矮子拔将军，误差暴涨数倍</button>
          </div>
        </section>
        <div class="hint-row">
          <button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button>
        </div>`;
    } else {
      const msg =
        "打分和复制只能从“已经撒出去的分身”里挑，不能凭空变出新位置！FastSLAM 1.0 只按里程计盲撒分身：缩窄到 <code>0.08 倍</code>时，100 个分身全挤在偏航的小圈里，<strong>全程误差暴涨近 5 倍至 1.741 m</strong>；反过来盲目放宽到 <code>3.5 倍</code>又会让绝大多数分身乱撒浪费（误差 <code>3.948 m</code>）——这直接引出了下一课<strong>先看一眼当拍传感器读数再投放分身</strong>的 <strong>FastSLAM 2.0</strong>！";
      if (state.prediction === "deprivation") {
        html += state.helpUsed
          ? callout("neutral", `<strong>盲撒宽度必须盖住真实的里程计偏差。</strong>${msg}`)
          : callout("correct", `<strong>一眼看穿 FastSLAM 1.0 的软肋！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>恰恰相反，分身团抱得太紧，把真实路线彻底漏在外面啦！</strong>${msg}`);
      }

      html += `
        <div class="toggle-row">
          <button class="toggle-pill ${state.expGroup === "r" ? "is-active" : ""}" type="button" data-action="ch6-group" data-group="r">
            ${state.expGroup === "r" ? "✓ 实验组 A：每步撒点宽度" : "实验组 A：每步撒点宽度"}
          </button>
          <button class="toggle-pill ${state.expGroup === "np" ? "is-active" : ""}" type="button" data-action="ch6-group" data-group="np">
            ${state.expGroup === "np" ? "✓ 实验组 B：分身数量" : "实验组 B：分身数量"}
          </button>
        </div>

        <div class="preset-tabs three">
          ${runs
            .map((r) => {
              const shortT =
                state.expGroup === "np"
                  ? `${r.n_particle} 个分身`
                  : `${r.r_scale}× 宽度`;
              return `
              <button class="preset-tab ${!r.is_default ? "is-warn" : ""} ${state.focusKey === r.key ? "is-active" : ""}" type="button" data-action="ch6-focus" data-focus="${r.key}">
                <span class="preset-tab-title">${shortT}</span>
                <span class="preset-tab-sub">误差 ${r.rmse.toFixed(2)}m</span>
              </button>`;
            })
            .join("")}
        </div>

        <div class="inspect-card">
          <p class="inspect-title">${curRun.label}</p>
          <dl class="inspect-grid">
            <div><dt>全程位置均方根误差</dt><dd>${curRun.rmse.toFixed(3)} m</dd></div>
            <div><dt>最大瞬时位置误差</dt><dd>${curRun.max_err.toFixed(3)} m</dd></div>
            <div><dt>8 颗路标最大偏差</dt><dd>${curRun.max_lm_err.toFixed(3)} m</dd></div>
            <div><dt>500 拍触发按分复制次数</dt><dd>${curRun.resample_count} 次</dd></div>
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
        if (idx === 0) state.answer = "exact_cond_indep";
        else if (idx === 1) state.answer = "carried_by_swarm";
        else if (idx === 2) state.answer = "weight_and_resample";
        else if (idx === 3) state.pickedId = DATA.chapter4_weights.best_id;
        else if (idx === 4) state.answer = "bound_to_particle";
        else if (idx === 5) state.prediction = "deprivation";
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
      case "ch1-toggle": {
        const k = el.dataset.key;
        state[k] = !state[k];
        renderLesson();
        break;
      }
      case "ch1-scale":
        state.scaleIdx = Number(el.dataset.idx);
        renderLesson();
        break;
      case "ch1-answer":
        state.helpUsed = false;
        state.answer = el.dataset.value;
        renderLesson();
        break;

      // Chapter 2
      case "ch2-focus":
        state.focusKey = el.dataset.key;
        renderLesson();
        break;
      case "ch2-cloud":
        state.showCloud = !state.showCloud;
        renderLesson();
        break;
      case "ch2-answer":
        state.helpUsed = false;
        state.answer = el.dataset.value;
        renderLesson();
        break;

      // Chapter 3
      case "ch3-stage":
        state.stage = el.dataset.stage;
        renderLesson();
        break;
      case "ch3-answer":
        state.helpUsed = false;
        state.answer = el.dataset.value;
        renderLesson();
        break;

      // Chapter 4
      case "ch4-ring":
        state.showRangeCircle = state.showRangeCircle === false;
        renderLesson();
        break;
      case "ch4-pick":
        state.helpUsed = false;
        state.pickedId = el.dataset.id;
        renderLesson();
        break;

      // Chapter 5
      case "ch5-mode":
        state.viewMode = el.dataset.mode;
        renderLesson();
        break;
      case "ch5-kf":
        state.kfIndex = Number(el.dataset.idx);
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
      case "ch6-group":
        state.expGroup = el.dataset.group;
        state.focusKey = state.expGroup === "np" ? "np_5" : "r_008";
        renderLesson();
        break;
      case "ch6-focus":
        state.focusKey = el.dataset.focus;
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
