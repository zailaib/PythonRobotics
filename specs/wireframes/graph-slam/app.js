/* Interactive state & six-chapter guided flow for the Graph-Based SLAM wireframe.
 * Zero persistence: no localStorage/sessionStorage writes; reload returns to Overview.
 */
(() => {
  "use strict";

  const DATA = window.GRAPH_SLAM_WIREFRAME;
  const DRAW = window.GraphSlamDraw;

  const RULE_STEPS = [
    "留住全部历史脚印入图",
    "共视同一路标连成橡皮筋",
    "一筋填四格并钉死起点",
    "多轮微调至全网受力平衡",
  ];

  const CHAPTERS = [
    {
      id: "pose_graph_worldview",
      shortTitle: "留住全史脚印算总账",
      title: "从“边走边忘”到“全局算总账”：为什么未来的重逢能修好早期的弯路？",
      question: "把 100 秒走过的 51 个历史脚印全留成活图钉，用共视路标织成橡皮筋网再松手平衡，连第 20~40 秒早就走歪的旧脚印也能被拉直吗？",
      hint: "切换上方“① 优化前（只靠轮子推算）”与“② 图优化后（全网松弛平衡）”，重点盯住下方折线图中第 20~40 秒那段早期历史误差的变化！",
      check: {
        prompt: "对比前几课的在线滤波 SLAM（EKF-SLAM、FastSLAM）与本课的图优化 SLAM，两者对待“已经走过去的早期脚印”有什么根本不同？",
        options: [
          "在线滤波保留了更多旧脚印，图优化只保留最后一步脚印",
          "在线滤波每走一步就把旧位置消去或复制定型（只专注当前这一步在哪）；图优化把所有历史关键帧脚印都留作可调图节点，让后来的重逢回环能顺着整张网回头修直整条历史轨迹",
          "两者算出来的结果完全一样，只是画图颜色不同",
        ],
        answer: 1,
        explanation:
          "留住全部历史节点一起松手平衡，让“未来的重逢回头修正过去的弯路”真正落地，彻底打破了在线滤波改不了陈年旧账的宿命！",
      },
    },
    {
      id: "virtual_measurement_edge",
      shortTitle: "不存路标怎样连橡皮筋",
      title: "不存路标也能连边：同一颗静止路标，两次指出的位置必须重合！",
      question: "状态表里只记了机器人的 51 个脚印，压根没存那 5 颗路标的坐标！那第 4 秒（V2）和第 66 秒（V33）是怎么隔空连上一根橡皮筋、算出 5.13 米裂口的？",
      hint: "来回切换“① 优化前撕裂态”与“② 优化后合拢态”：同一颗钉在地上不动的路标 LM#0，从两个时刻各自伸出视线指过去，两个落点理应在哪？",
      check: {
        prompt: "两束视线算出的裂口只有“东西差几米、南北差几米”两项位置差，并没有直接拿两个时刻的车头角度相减——那图优化还能把歪掉的车头朝向掰正吗？",
        options: [
          "完全不能，所有脚印的车头朝向永远停在轮子初值",
          "能精准掰正！因为车头哪怕偏转 1°，顺着几米长的视线指出去，反推的路标落点就会横向甩偏一大截（视线越长力臂越长）；合拢位置裂口的过程会自动产生扭正车头的力矩",
          "会让程序因为缺少角度项直接报错",
        ],
        answer: 1,
        explanation:
          "哪怕裂口只比对二维坐标，视线距离 d 就是一根天然旋转力臂——车头歪一点，远端落点就偏一大截，因此拉拢落点就会顺带把全图航向精准扶正！",
      },
    },
    {
      id: "sparse_hessian_assembly",
      shortTitle: "一根橡皮筋只填四格",
      title: "总刚度大表的积木拼装：为什么一根橡皮筋只点亮四个格子？",
      question: "如果机器人跑了 10,000 个历史脚印，为什么现代图优化不会像第 10 课 EKF-SLAM 那样被全填满的稠密大表压垮？",
      hint: "依次点击“① 单根橡皮筋 (V1,V2)”“② 5 根相邻链”与“③ + 首尾回环簧 (V0,V5)”，数一数右侧 6×6 节点刚度表里有多少格子始终保持纯白 0！",
      check: {
        prompt: "在真实城市激光或视觉 SLAM 中，传感器每拍只能看到身边局部几米到十几米的环境，此时成千上万个脚印拼出的总刚度表长什么样？",
        options: [
          "依然是 100% 塞满非零数字的稠密大表",
          "绝大部分格子严格为 0 的高度稀疏表：非零格只集中在主对角线窄带（相邻脚印）和少数重返老地方的回环交叉处，配合稀疏求解器可在眨眼间解出上万节点",
          "只有左上角一个格子非零，其余全为 0",
        ],
        answer: 1,
        explanation:
          "“一根橡皮筋只管它拴住的两个脚印”造就了天然稀疏性：没直接连边的两个时刻在刚度表里的交叉格严格为 0，永远不会像滤波消元那样把所有历史状态糊成一锅粥！",
      },
    },
    {
      id: "loop_closure_hit_test",
      shortTitle: "画布点选：谁能拽回整圈漂移",
      title: "画布点选预测：站在漂移终点 V31，连哪颗历史脚印才能拽回整圈漂移？",
      question: "第 62 秒机器人绕回起点区（V31，已漂移 4.14m）重逢 LM#0——对照下方线索卡并直接点击画布上的历史脚印 V1 / V10 / V18 / V30，预测谁能爆发上千量级的纠偏拉力！",
      hint: "先看橙色 14.5m 视野圈里谁能同时看到 LM#0；再比一比：刚走过的前一拍邻居 V30 自己漂没漂？刚出发时的 V1 呢？",
      check: {
        prompt: "为什么在位姿图里，既需要连接前后相邻脚印的“局部连续橡皮筋”，又迫切需要连接第 2 秒与第 62 秒的“跨圈回环橡皮筋”？",
        options: [
          "局部相邻橡皮筋像脊椎骨一样保证前后脚印平滑不断裂，但挡不住整根链条慢慢弯出去；跨圈回环橡皮筋首尾咬合锁死整圈累积漂移，再顺着相邻链把修正量均匀分摊给每一个旧脚印",
          "只要留最后一根回环橡皮筋就够了，中间 30 个脚印一根筋不连也能自动排成圆弧",
          "回环橡皮筋只会把轨迹误差越拉越大",
        ],
        answer: 0,
        explanation:
          "相邻筋管“前后顺滑”，回环筋管“首尾合拢”——两者装进同一张刚度表联立平衡，首尾的强拉力就会顺着一节节相邻筋优雅传遍整圈历史！",
      },
    },
    {
      id: "gauge_freedom_and_gauss_newton",
      shortTitle: "钉死起点与多轮微调",
      title: "为什么要先钉死起点、还要连调 6 轮？防整网乱飘与弯臂重瞄",
      question: "哪怕挂上了 6,375 根相对橡皮筋，为什么不先把起点 V0 钉死在桌面上，方程就会当场卡壳？既然能解方程，为什么还要连调 6 轮？",
      hint: "先点开“叠加未钉起点的平移旋转副本”看为什么解不唯一，再逐轮点击第 0 → 1 → 2 → 6 轮观察单步直线切线近似与重瞄收敛的差距！",
      check: {
        prompt: "为什么平面上带车头朝向角的轨迹图优化，不能只解一次线性方程就收工，而要“解一次、挪一步、重算切线”循环好几轮？",
        options: [
          "因为电脑算力太慢，一次算不完加法",
          "因为车头转角带着弯弯的三角函数（视线转头走圆弧），单次线性方程只是沿着当前朝向的切线迈直线步；每挪动一次脚印和车头，切线方向都会变，需在新位置重新瞄准切线直到微调量趋近于 0",
          "循环轮数越多，加进去的随机噪声就越大",
        ],
        answer: 1,
        explanation:
          "本课实算数据一眼印证：只走第 1 轮切线步时总能量还剩 5,557.6（误差 0.164m）；在新航向上重瞄切线再微调到第 6 轮，总能量稳稳落底至 599.4（误差 0.106m）！",
      },
    },
    {
      id: "batch_windows_and_slam_finale",
      shortTitle: "首圈合龙跃变与 SLAM 收官",
      title: "第 60 秒首圈合龙奇观（误差骤降至 3.1 厘米）与四大 SLAM 流派收官",
      question: "每隔 20 秒算一次全局平差：从半圆还没封口的第 40 秒，跨入刚刚绕满一圈回到起点的第 60 秒那一刻，整条历史轨迹会发生什么奇迹？",
      hint: "先做出首圈合龙预测，再依次点击 20s → 40s → 60s → 80s → 100s 五个时间窗口，亲眼见证 31 个旧脚印一口气缩到 3.1 厘米的瞬间！",
      check: {
        prompt: "回顾本模块四门 SLAM 课（EKF-SLAM、FastSLAM 1.0、FastSLAM 2.0、Graph-Based SLAM），下列哪句话最准确地道出了从“滤波”走向“图优化”的演进脉络？",
        options: [
          "EKF-SLAM 靠一张全员互牵连的大表破开死锁但路标多时算不动；FastSLAM 1.0/2.0 靠分身假定车路拆成独立 2×2 小账本并用当拍读数牵引落点；Graph-Based SLAM 留住全部历史脚印连成稀疏橡皮筋网，靠多轮全局平衡把整条历史轨迹一次性拉直",
          "四种算法骨子里一模一样，只是换了四个英文缩写",
          "越往后的算法越没法修正回环误差",
        ],
        answer: 0,
        explanation:
          "恭喜通关 M4 全部四门 SLAM 核心课！从单椭圆大表、分身拆账、把握度牵引，到今天的全历史稀疏橡皮筋平差，你已经把现代 SLAM 的主干脉络彻底打通了！",
      },
    },
  ];

  function createInitialChapterStates() {
    return [
      {
        viewStage: "after",
        showLoopEdges: true,
        answer: null,
        helpUsed: false,
        hintOpen: false,
        checkChoice: null,
        checkRevealed: false,
      },
      {
        stage: "before",
        showCov: true,
        answer: null,
        helpUsed: false,
        hintOpen: false,
        checkChoice: null,
        checkRevealed: false,
      },
      {
        preset: "loop_all",
        activeKeys: ["e_01", "e_12", "e_23", "e_34", "e_45", "e_05"],
        anchorOrigin: true,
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
        iterIdx: 6,
        showGaugeGhost: false,
        answer: null,
        helpUsed: false,
        hintOpen: false,
        checkChoice: null,
        checkRevealed: false,
      },
      {
        winKey: "t_60",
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
        feedback = `<div class="check-feedback">${callout("wrong", "<strong>再想一想：</strong>对照左侧脚印节点、橡皮筋裂口与刚度方格表，可重选或点“先看解释”。")}</div>`;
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
    if (index === 1 || index === 3) return 1;
    if (index === 2) return 2;
    return 3;
  }

  function renderRuleRail(stepIdx) {
    dom.ruleRail.innerHTML =
      `<span class="rule-rail-title">图平差四步</span>` +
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
    dom.canvasWrap.classList.add("is-tall");
    dom.sceneCanvas.style.cursor = "default";
    const { ctx, width, height } = DRAW.prepareCanvas(dom.sceneCanvas);
    DRAW.drawChapter1(ctx, { x: 0, y: 0, w: width, h: height }, state);

    const ch1 = DATA.chapter1_pose_graph;
    setScene({
      kicker: "全轨迹橡皮筋网 · 51 个历史脚印 × 6,375 根共视橡皮筋",
      title: "留住全部旧脚印一起松手：连第 20~40 秒的陈年旧弯路也被反向拉平！",
      caption: "上图为二维脚印轨迹与跨圈回环橡皮筋，下图为 0~100s 每个历史脚印的位置误差。",
      legend: [
        { swatch: "swatch-true", label: "真实轨迹" },
        { swatch: "swatch-dr", label: "只靠轮子推算初值" },
        { swatch: "swatch-opt", label: "图优化平衡解" },
        { swatch: "swatch-loop", label: "跨圈回环橡皮筋" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock("切换优化前初值与图优化平衡解，观察弹簧网总能量与全部 51 个历史脚印误差的同步坍缩。");

    html += `
      <div class="preset-tabs">
        <button class="preset-tab is-warn ${state.viewStage === "before" ? "is-active" : ""}" type="button" data-action="ch1-stage" data-stage="before">
          <span class="preset-tab-title">① 优化前（只靠轮子初值）</span>
          <span class="preset-tab-sub">总能量 298 万 · 平均偏 ${ch1.dr_rmse.toFixed(2)}m</span>
        </button>
        <button class="preset-tab ${state.viewStage === "after" ? "is-active" : ""}" type="button" data-action="ch1-stage" data-stage="after">
          <span class="preset-tab-title">② 图优化后（全网平衡解）</span>
          <span class="preset-tab-sub">总能量 ${ch1.final_cost.toFixed(1)} · 平均偏 ${ch1.opt_rmse.toFixed(3)}m!</span>
        </button>
      </div>

      <div class="toggle-row">
        <button class="toggle-pill ${state.showLoopEdges ? "is-active" : ""}" type="button" data-action="ch1-loops">
          ${state.showLoopEdges ? "✓ 显示代表性跨圈回环橡皮筋" : "显示代表性跨圈回环橡皮筋"}
        </button>
      </div>

      <div class="inspect-card">
        <p class="inspect-title">100 秒双圈全局平差前后实算账本（每 2.0 秒记一枚脚印）</p>
        <dl class="inspect-grid">
          <div><dt>历史脚印数 / 橡皮筋总数</dt><dd>${ch1.n_nodes} 个 / ${ch1.n_edges.toLocaleString()} 根</dd></div>
          <div><dt>微调收敛轮数</dt><dd>${ch1.iters_used} 轮即达平衡</dd></div>
          <div><dt>全历史脚印平均误差</dt><dd>${ch1.dr_rmse.toFixed(3)}m → <strong>${ch1.opt_rmse.toFixed(3)}m</strong> (-${ch1.rmse_drop_pct}%)</dd></div>
          <div><dt>弹簧网总拉伸能量</dt><dd>2,976,505 → <strong>${ch1.final_cost.toFixed(1)}</strong> (-99.98%)</dd></div>
        </dl>
      </div>`;

    const answered = state.answer !== null;
    html += `
      <section class="panel-block">
        <p class="panel-label">回溯修正洞察</p>
        <p class="prompt">看下方底部误差折线浅绿高亮区：为什么连第 <code>20s ~ 40s</code> 那些早就走过去的早期历史脚印，误差也从 <code>2.4 m</code> 降到了 <code>0.14 m</code>？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.answer === "time_machine" ? "is-wrong" : ""}" type="button" data-action="ch1-answer" data-value="time_machine">机器人真的倒车退回了第 20 秒的位置重新测量了一遍</button>
          <button class="choice ${answered ? "is-correct" : ""}" type="button" data-action="ch1-answer" data-value="joint_solve">因为没有扔掉任何一个旧脚印！全部 51 个时刻的位置留在同一张橡皮筋网里联立求受力平衡，第 60~100 秒的首尾重逢拉力会顺着整条链条把早期脚印的累积偏差一并拉平！</button>
        </div>
      </section>`;

    if (!answered) {
      html += `<div class="hint-row"><button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button></div>`;
    } else {
      const msg =
        "这就是“全轨迹图优化”相比“在线滤波”最震撼的跨越：在滤波器里过去已经盖棺定论，而在图优化里<strong>每一次未来的重逢都在顺着橡皮筋重新提纯整部历史</strong>！";
      if (state.answer === "joint_solve") {
        html += state.helpUsed
          ? callout("neutral", `<strong>留住全部旧脚印一起求平衡就能反向修直早期弯路。</strong>${msg}`)
          : callout("correct", `<strong>一眼看穿本质！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>不用物理倒车！靠的是把全部旧脚印留在待优化列表里一起算受力平衡！</strong>${msg}`);
      }

      html += deepDiveHtml(
        "再深入一点：概率语言里的 Full SLAM vs Online SLAM（及源码变量对照）",
        "在线滤波（EKF-SLAM / FastSLAM）每步积分消去旧位姿，只求瞬时后验 <code>P(x_t, m | z_{1:t}, u_{1:t})</code>；本课 <code>graph_based_slam.py</code> 求解的是包含整条轨迹的 Full SLAM 最大后验估计，将航迹推算初值 <code>hxDR</code>（51×3）送入 <code>graph_based_slam(x_init, hz)</code>，最小化加权平方和 <code>χ² = Σ eᵀΩe</code> 输出全局最优轨迹 <code>x_opt</code>。"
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

    const ch2 = DATA.chapter2_virtual_edge;
    const snap = state.stage === "before" ? ch2.before : ch2.after;

    setScene({
      kicker: "同路标双视线合一 · 早期脚印 V2 (4s) 与次圈重逢脚印 V33 (66s)",
      title: "不存路标照样连边：同一颗静止 LM#0，两次指出的落点必须合二为一！",
      caption: "红箭头为两次反推路标落点之间的裂口，虚线圆圈为单拍测量的 3σ 误差范围。",
      legend: [
        { swatch: "swatch-opt", label: "V2 早期视线与反推点" },
        { swatch: "swatch-dr", label: "V33 漂移视线与反推点" },
        { swatch: "swatch-tension", label: "两落点撕裂缺口" },
        { swatch: "swatch-rfid", label: "真实 LM#0 (10, -2)" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock("切换优化前撕裂态与优化后合拢态，看懂不存路标坐标时怎样直接在两个脚印之间拉起橡皮筋。");

    html += `
      <div class="preset-tabs">
        <button class="preset-tab is-warn ${state.stage === "before" ? "is-active" : ""}" type="button" data-action="ch2-stage" data-stage="before">
          <span class="preset-tab-title">① 优化前撕裂态</span>
          <span class="preset-tab-sub">裂口 ${ch2.before.e_norm.toFixed(3)}m · 能量 ${ch2.before.cost.toFixed(1)}</span>
        </button>
        <button class="preset-tab ${state.stage === "after" ? "is-active" : ""}" type="button" data-action="ch2-stage" data-stage="after">
          <span class="preset-tab-title">② 优化后合拢态</span>
          <span class="preset-tab-sub">裂口 ${ch2.after.e_norm.toFixed(3)}m · 能量 ${ch2.after.cost.toFixed(3)}</span>
        </button>
      </div>

      <div class="toggle-row">
        <button class="toggle-pill ${state.showCov ? "is-active" : ""}" type="button" data-action="ch2-cov">
          ${state.showCov ? "✓ 显示单次测量的 3σ 误差圈" : "显示单次测量的 3σ 误差圈"}
        </button>
      </div>

      <div class="inspect-card">
        <p class="inspect-title">跨圈共视橡皮筋 (V2 ↔ V33 同看 LM#0) 实算拆解</p>
        <dl class="inspect-grid">
          <div><dt>V2 指出的路标位置</dt><dd>(${snap.proj1_xy[0].toFixed(3)}, ${snap.proj1_xy[1].toFixed(3)})</dd></div>
          <div><dt>V33 指出的路标位置</dt><dd>(${snap.proj2_xy[0].toFixed(3)}, ${snap.proj2_xy[1].toFixed(3)})</dd></div>
          <div><dt>两落点裂口距离</dt><dd><strong>${snap.e_norm.toFixed(3)} m</strong></dd></div>
          <div><dt>橡皮筋硬度 / 单根能量</dt><dd>${ch2.omega_xx.toFixed(1)} / <strong>${snap.cost.toFixed(3)}</strong></dd></div>
        </dl>
      </div>`;

    const answered = state.answer !== null;
    html += `
      <section class="panel-block">
        <p class="panel-label">橡皮筋硬度判断</p>
        <p class="prompt">计算这根连接 <code>V2</code> 与 <code>V33</code> 的橡皮筋有多硬时，程序先把两次测量的误差方差<strong>加在一起</strong>，再取倒数当硬度。既然裂口是两次落点<strong>相减</strong>，为什么方差反而要<strong>相加</strong>？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.answer === "sub_cov" ? "is-wrong" : ""}" type="button" data-action="ch2-answer" data-value="sub_cov">既然坐标相减，两次测量的误差也应该互相抵消相减，代码写反了</button>
          <button class="choice ${answered ? "is-correct" : ""}" type="button" data-action="ch2-answer" data-value="sum_cov">因为裂口同时混进了第 4 秒和第 66 秒两次独立测量的手抖误差！两份独立随机误差做减法时可能一正一负凑成更大偏差，总方差等于两次方差之和，取倒数才是这根合成橡皮筋的真实把握度（硬度）！</button>
        </div>
      </section>`;

    if (!answered) {
      html += `<div class="hint-row"><button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button></div>`;
    } else {
      const msg =
        "不管两个独立带噪读数是相加还是相减，不确定范围永远累加！如果其中任意一拍离路标很远导致横向晃动范围变大，求逆算出的橡皮筋硬度就会在横向自动变软，绝不盲目硬拽！";
      if (state.answer === "sum_cov") {
        html += state.helpUsed
          ? callout("neutral", `<strong>两次独立测量之差的总方差等于两拍方差之和。</strong>${msg}`)
          : callout("correct", `<strong>第一性原理抓得极稳！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>独立手抖不会互相抵消！一正一负相减只会让不确定范围相加变宽！</strong>${msg}`);
      }

      html += deepDiveHtml(
        "再深入一点：源码 calc_edge / calc_jacobian 公式与舒尔补（Schur Complement）",
        "仓库 <code>calc_edge</code> 计算残差 <code>edge.e = [x₂ + d₂cos(θ₂+φ₂) - x₁ - d₁cos(θ₁+φ₁), y₂ + d₂sin(θ₂+φ₂) - y₁ - d₁sin(θ₁+φ₁), 0]ᵀ</code>，刚度矩阵为 <code>edge.omega = inv(Rt1 @ sig @ Rt1.T + Rt2 @ sig @ Rt2.T)</code>；<code>calc_jacobian</code> 中 <code>A, B</code> 第 3 列为 <code>[±d·sin(θ+φ), ∓d·cos(θ+φ), 0]ᵀ</code>，借视线力臂同步优化车头角。在 g2o / Ceres 工业框架中，若同时保留路标与位姿顶点，求解线性方程时做一次<strong>舒尔补消元</strong>，同样会化归为纯位姿稀疏系统！"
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

    const ch3 = DATA.chapter3_assembly;
    setScene({
      kicker: "总刚度方格表拼装沙盘 · 6 个历史脚印 (6×6 个 3×3 节点格)",
      title: "每根橡皮筋 (i, j) 只点亮四个节点方格：对角细带 + 拐角紫色回环铆钉！",
      caption: "点击右侧预设或单独开关任意一根橡皮筋，实时观察右侧 6×6 刚度方格表变化。",
      legend: [
        { swatch: "swatch-teal-box", label: "相邻橡皮筋点亮格" },
        { swatch: "swatch-purple-box", label: "跨圈回环簧 (V0,V5) 格" },
        { swatch: "swatch-true", label: "V0 起点锚钉" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock("亲手开关相邻橡皮筋与跨圈回环橡皮筋，验证“一根橡皮筋只改四个节点方格”的天然稀疏规律。");

    html += `
      <div class="preset-tabs three">
        <button class="preset-tab ${state.preset === "one_edge" ? "is-active" : ""}" type="button" data-action="ch3-preset" data-preset="one_edge">
          <span class="preset-tab-title">① 单根筋 (V1,V2)</span>
          <span class="preset-tab-sub">仅亮 4 格 · 32 格全 0</span>
        </button>
        <button class="preset-tab ${state.preset === "chain_only" ? "is-active" : ""}" type="button" data-action="ch3-preset" data-preset="chain_only">
          <span class="preset-tab-title">② 5 根相邻链</span>
          <span class="preset-tab-sub">对角窄带稀疏</span>
        </button>
        <button class="preset-tab is-purple ${state.preset === "loop_all" ? "is-active" : ""}" type="button" data-action="ch3-preset" data-preset="loop_all">
          <span class="preset-tab-title">③ + 回环 (V0,V5) ★</span>
          <span class="preset-tab-sub">右上/左下拐角锁死!</span>
        </button>
      </div>

      <div class="toggle-row">
        ${ch3.edges
          .map((ed) => {
            const on = state.activeKeys.includes(ed.key);
            const pCls = ed.kind === "loop" ? "is-purple" : "";
            return `<button class="toggle-pill ${pCls} ${on ? "is-active" : ""}" type="button" data-action="ch3-edge" data-key="${ed.key}">
              ${on ? "✓ " : ""}${ed.label}
            </button>`;
          })
          .join("")}
        <button class="toggle-pill ${state.anchorOrigin ? "is-active" : ""}" type="button" data-action="ch3-anchor">
          ${state.anchorOrigin ? "✓ 钉死 V0 起点锚" : "钉死 V0 起点锚"}
        </button>
      </div>`;

    const answered = state.answer !== null;
    html += `
      <section class="panel-block">
        <p class="panel-label">四宫格稀疏根源</p>
        <p class="prompt">只点选“① 单根筋 (V1, V2)”时，为什么拴在 <code>V1</code> 与 <code>V2</code> 之间的这根橡皮筋，<strong>绝不会</strong>改动右边总刚度表里 <code>V0, V3, V4, V5</code> 的任何一格？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.answer === "if_filter" ? "is-wrong" : ""}" type="button" data-action="ch3-answer" data-value="if_filter">程序为了省内存，人为把别的格子四舍五入清零了（有损近似）</button>
          <button class="choice ${answered ? "is-correct" : ""}" type="button" data-action="ch3-answer" data-value="zero_partial">零近似的精确事实！因为这根橡皮筋只拴在 V1 和 V2 两个脚印上，动 V0、V3、V4、V5 分毫都不会拉伸它，直接作用力严格为 0，所以只写 (1,1)、(1,2)、(2,1)、(2,2) 四个方格！</button>
        </div>
      </section>`;

    if (!answered) {
      html += `<div class="hint-row"><button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button></div>`;
    } else {
      const msg =
        "再看点亮 <code>跨圈回环边 (V0, V5)</code> 时的画面：原本隔了整整一圈的头尾两个脚印，只在表格右上角 <code>(0, 5)</code> 与左下角 <code>(5, 0)</code> 钉上了两颗紫色铆钉，其余空白格依然清清爽爽全为 0！";
      if (state.answer === "zero_partial") {
        html += state.helpUsed
          ? callout("neutral", `<strong>一根双端橡皮筋只牵动它连接的两个节点。</strong>${msg}`)
          : callout("correct", `<strong>透彻！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>没有任何人为截断！不沾边的节点对这根橡皮筋的变化率天然等于 0！</strong>${msg}`);
      }

      html += deepDiveHtml(
        "再深入一点：源码 fill_H_and_b 的四个 3×3 子块与测程对稀疏度的影响",
        "在 <code>fill_H_and_b</code> 中，每条边算出一对 <code>3×3</code> 雅可比 <code>A, B</code>，向全局信息矩阵 <code>H</code> 的 <code>(i,i), (i,j), (j,i), (j,j)</code> 累加 <code>AᵀΩA, AᵀΩB, BᵀΩA, BᵀΩB</code>，并向力向量 <code>b</code> 的 <code>i, j</code> 段累加 <code>AᵀΩe, BᵀΩe</code>。注：仓库默认 <code>MAX_RANGE = 30m</code> 覆盖了整片 25m 场地，使任意两拍都能共视建边（6,375 条）；真实激光/视觉传感器只看局部视野，<code>H</code> 的非零率往往低于 <code>0.5%</code>。"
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
    const cV1 = ch4.candidates[0];
    const cV30 = ch4.candidates[3];

    setScene({
      kicker: "回环配对选型实战 · 第 62 秒绕回起点区重逢 LM#0",
      title: "直接点击画布候选脚印 V1 / V10 / V18 / V30：连谁才能拉回 V31 的 4.14m 漂移？",
      caption: "橙色虚线大圆为 LM#0 局部可见范围 (14.5m)，红点 V31 为当前漂移脚印。",
      legend: [
        { swatch: "swatch-true", label: "真实第一圈圆弧" },
        { swatch: "swatch-dr", label: "0~62s 轮子推算漂移弧" },
        { swatch: "swatch-rfid", label: "重逢路标 LM#0 (10, -2)" },
        { swatch: "swatch-lm-est", label: "候选历史脚印" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock("先核对四颗候选脚印的共视范围与自身累计漂移，再点击画布（或按钮）找出真正的强回环锚点。");

    html += `
      <div class="inspect-card">
        <p class="inspect-title">点选前已知线索（当前 V31 在 t=62s 已漂移 ${ch4.cur_node.drift_m.toFixed(2)}m，同看 LM#0）</p>
        <dl class="inspect-grid">
          <div><dt>V1 (t=2s 刚出发)</dt><dd>在 14.5m 圈<strong>内</strong> · 自身仅漂 0.02m</dd></div>
          <div><dt>V10 (t=20s 北弧顶)</dt><dd>在 14.5m 圈<strong>外</strong> · 没看见 LM#0</dd></div>
          <div><dt>V18 (t=36s 西北端)</dt><dd>在 14.5m 圈<strong>外</strong> · 没看见 LM#0</dd></div>
          <div><dt>V30 (t=60s 前一拍)</dt><dd>在 14.5m 圈<strong>内</strong> · 已同向漂 3.70m</dd></div>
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
            return `<button class="${cls}" type="button" data-action="ch4-pick" data-id="${c.id}">${c.label}</button>`;
          })
          .join("")}
      </div>`;

    if (!revealed) {
      html += `<div class="hint-row"><button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button></div>`;
    } else {
      const msg =
        `跨越整整 60 秒连回出发早期脚印 <code>V1 (t=2s)</code> 的橡皮筋，揪出了 <code>${cV1.e_norm.toFixed(2)} m</code> 的真裂口，爆发 <strong>${cV1.tension_cost.toFixed(1)}</strong> 的强劲纠偏张力！而紧挨着的前一拍邻居 <code>V30 (t=60s)</code> 虽然也看见了 <code>LM#0</code>，但它和 <code>V31</code> 属于“难兄难弟一起歪”（各自都漂了约 4 米），两人互相一对账只差 <code>${cV30.e_norm.toFixed(2)} m</code>，张力仅 <code>${cV30.tension_cost.toFixed(1)}</code>（弱了 <strong>72 倍</strong>）；远处的 <code>V10 / V18</code> 没看见同一颗路标，连不上橡皮筋！`;

      if (state.pickedId === ch4.best_id) {
        html += state.helpUsed
          ? callout("neutral", `<strong>跨时域连回早期低漂移脚印才能锁死整圈累积误差。</strong>${msg}`)
          : callout("correct", `<strong>一击命中大回环锚点！</strong>${msg}`);
      } else if (state.pickedId === "V30") {
        html += callout("wrong", `<strong>踩中“相邻难兄难弟一起歪”经典陷阱啦！V30 自己也漂了 3.70m，它和 V31 相对几乎没分歧（张力仅 23.7），拉不回整圈漂移！</strong><br>${msg}`);
      } else {
        html += callout("wrong", `<strong>${state.pickedId} 远在橙色 14.5m 视野圈外，当时根本没看见 LM#0，没法直接连上共视橡皮筋！</strong><br>${msg}`);
      }

      html += `
        <div class="inspect-card">
          <p class="inspect-title">揭晓账本：V31 与四颗历史候选脚印的裂口与橡皮筋张力</p>
          <dl class="inspect-grid">
            ${ch4.candidates
              .map(
                (c) => `
              <div>
                <dt>${c.id} (自身漂移 ${c.drift_m.toFixed(2)}m)</dt>
                <dd>${c.co_visible ? `裂口 ${c.e_norm.toFixed(2)}m → 张力 <strong>${c.tension_cost.toFixed(1)}</strong>` : "未共视 · 张力 0.0"}</dd>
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

  /* ---------- Chapter 5 ---------- */

  function renderChapter5(index, state) {
    dom.canvasWrap.classList.add("is-tall");
    dom.sceneCanvas.style.cursor = "default";
    const { ctx, width, height } = DRAW.prepareCanvas(dom.sceneCanvas);
    DRAW.drawChapter5(ctx, { x: 0, y: 0, w: width, h: height }, state);

    const ch5 = DATA.chapter5_gauss_newton;
    const snap = ch5.iters[state.iterIdx] || ch5.iters[6];

    setScene({
      kicker: "钉死起点与逐轮切线微调 · 从 298 万紧绷能量落底至 599.4",
      title: "先往 V0 钉下一颗图钉防整网乱飘 · 再经 6 轮重瞄把整条双圈轨迹拉回真值！",
      caption: "上图展示当前微调轮次的 51 脚印轨迹，下图为弹簧网总能量对数下降曲线。",
      legend: [
        { swatch: "swatch-true", label: "真实圆弧" },
        { swatch: "swatch-grey", label: "第 0 轮初值虚线" },
        { swatch: "swatch-opt", label: "当前轮次轨迹" },
        { swatch: "swatch-loop", label: "未钉起点平移旋转副本" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock("直观检验“整张网平移旋转不改橡皮筋长度”，并逐轮推进微调观察为什么需要重瞄切线。");

    const iterBtns = [
      { idx: 0, t: "第 0 轮（初值）", s: "能量 2,976,505 · 3.28m" },
      { idx: 1, t: "第 1 轮（单步切线）", s: "能量 5,558 · 0.164m" },
      { idx: 2, t: "第 2 轮（重瞄切线）", s: "能量 599.45 · 0.106m" },
      { idx: 6, t: "第 6 轮（平衡停机）", s: "微调量平方 5.4e-7" },
    ];

    html += `
      <div class="preset-tabs">
        ${iterBtns
          .map(
            (b) => `
          <button class="preset-tab ${state.iterIdx === b.idx ? "is-active" : ""}" type="button" data-action="ch5-iter" data-idx="${b.idx}">
            <span class="preset-tab-title">${b.t}</span>
            <span class="preset-tab-sub">${b.s}</span>
          </button>`
          )
          .join("")}
      </div>

      <div class="toggle-row">
        <button class="toggle-pill is-purple ${state.showGaugeGhost ? "is-active" : ""}" type="button" data-action="ch5-gauge">
          ${state.showGaugeGhost ? "✓ 叠加未钉起点的平移旋转副本（能量一模一样！）" : "叠加未钉起点的平移旋转副本（看为什么不钉起点解不唯一）"}
        </button>
      </div>

      <div class="inspect-card">
        <p class="inspect-title">当前进度（第 ${snap.iter} 轮微调）全网平衡指标</p>
        <dl class="inspect-grid">
          <div><dt>当前弹簧网总能量</dt><dd>${snap.cost >= 10000 ? Math.round(snap.cost).toLocaleString() : snap.cost.toFixed(3)}</dd></div>
          <div><dt>只调 1 轮 vs 调满 6 轮</dt><dd>${ch5.one_itr_rmse.toFixed(3)} m → <strong>${ch5.full_itr_rmse.toFixed(3)} m</strong></dd></div>
          <div><dt>起点锁定状态</dt><dd>V0 坐标与朝向已钉牢</dd></div>
          <div><dt>本轮步长停机检查</dt><dd>${snap.iter === 6 ? "步长平方 &lt; 10⁻⁵ (已停机!)" : "仍有余差，继续下一轮"}</dd></div>
        </dl>
      </div>`;

    const answered = state.answer !== null;
    html += `
      <section class="panel-block">
        <p class="panel-label">为什么非钉起点不可</p>
        <p class="prompt">哪怕全图已经绑上了 <code>6,375</code> 根相对观测橡皮筋，如果不先把起点 <code>V0</code> 钉死在原点，电脑求解总刚度方程时为什么还是会当场报错“没有唯一解”？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.answer === "too_few" ? "is-wrong" : ""}" type="button" data-action="ch5-answer" data-value="too_few">因为 6,375 根橡皮筋还嫌少，凑够一万根就能算出唯一位置了</button>
          <button class="choice ${answered ? "is-correct" : ""}" type="button" data-action="ch5-answer" data-value="gauge_freedom">因为所有橡皮筋测的都是脚印之间的相对位置！把整张 51 脚印网当成刚性木框整体东移 4.2 米、再转 14°（点开上方紫色副本），每根橡皮筋一毫米都没多拉，无穷多组解能量全相等！</button>
        </div>
      </section>`;

    if (!answered) {
      html += `<div class="hint-row"><button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button></div>`;
    } else {
      const msg =
        "就像木工桌上拼得再紧的相框，不往桌面钉下一颗定位钉，整个相框就能在桌面上随便平移和打转！钉死起点 <code>V0(x₀, y₀, θ₀)</code> 正是消除这 3 个整体漂浮自由度的定海神针！";
      if (state.answer === "gauge_freedom") {
        html += state.helpUsed
          ? callout("neutral", `<strong>纯相对橡皮筋网存在整体平移与旋转的自由滑动空间。</strong>${msg}`)
          : callout("correct", `<strong>物理直觉满分！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>哪怕加一百万根相对橡皮筋，整张网一起平移旋转照样不改变任何橡皮筋长度，必须先钉死一颗参考起点！</strong>${msg}`);
      }

      html += deepDiveHtml(
        "再深入一点：源码 H[0:3, 0:3] += I₃、正规方程 HΔx = -b 与阻尼步长",
        "① <code>graph_based_slam.py</code> 第 178 行写着 <code>H[0:3, 0:3] += np.identity(3)</code>（<code># to fix origin</code>），等价于给起点 <code>V0</code> 加上硬弹簧先验消除 <code>det(H) = 0</code>（规范自由度 Gauge Freedom）；② 将残差一阶展开 <code>e(x + Δx) ≈ e + JΔx</code> 代入总能量求极小，即得高斯—牛顿正规方程 <code>H Δx = -b</code>（其中 <code>H = Σ JᵀΩJ, b = Σ JᵀΩe</code>）；③ 若初值偏差极大，工程中常改解 <code>(H + λI) Δx = -b</code>（Levenberg-Marquardt 法）稳健控制每轮步长。"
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
        <p class="eyebrow">M4 里程碑圆满收官 · 图优化 SLAM 规则卡与四大流派总表</p>
        <h2 id="summary-title">图优化 SLAM 的四句话</h2>
        <ol class="summary-list">
          <li><strong>留住脚印算总账：</strong>不撕掉过去的历史脚印，把整条轨迹留作图节点、共视关系连成橡皮筋，未来的回环重逢就能回头修直全部早期弯路。</li>
          <li><strong>双视线合一消路标：</strong>同一颗静止路标两次反推的落点必须重合——无需存路标坐标，直接用两拍方差之和的倒数作硬度拉起帧间橡皮筋。</li>
          <li><strong>一筋四格钉起点：</strong>每根橡皮筋只点亮总刚度表的四个 <code>3×3</code> 方格（局部视野下极度稀疏）；钉牢 <code>V0</code> 起点即可消除整网平移旋转乱飘。</li>
          <li><strong>重瞄切线防假环：</strong>分几轮重算切线消除弯力臂余差；但平方能量最怕指鹿为马的假回环，实战必须搭配几何校验或抗异常封顶核。</li>
        </ol>

        <table class="slam-matrix-table" aria-label="M4 四大 SLAM 算法全景对照">
          <thead>
            <tr>
              <th>算法流派</th>
              <th>记账方式</th>
              <th>规模开销</th>
              <th>回环与历史修正能力</th>
            </tr>
          </thead>
          <tbody>
            <tr>
              <td>10. EKF-SLAM</td>
              <td>单椭圆装车与全部路标大表</td>
              <td>随路标数平方暴涨</td>
              <td>靠相关格隔空拉路标，但旧车位已抹去</td>
            </tr>
            <tr>
              <td>11. FastSLAM 1.0</td>
              <td>一群分身 × 各自独立 2×2 小卡</td>
              <td>随分身×路标线性增长</td>
              <td>盲撒试走按分复制，撒窄或激光准易脱靶</td>
            </tr>
            <tr>
              <td>12. FastSLAM 2.0</td>
              <td>分身 + 3×3 车位把握度牵引</td>
              <td>随分身×路标线性增长</td>
              <td>5 个分身即可稳跑，但远古旧脚印已同源固化</td>
            </tr>
            <tr class="is-current">
              <td>13. Graph-SLAM</td>
              <td>留全历史脚印 + 稀疏刚度表</td>
              <td>局部视野下高度稀疏</td>
              <td>多轮重瞄全局平衡，一口气拉直整部历史!</td>
            </tr>
          </tbody>
        </table>

        <p class="next-lesson">
          <strong>衔接与下一步：</strong><br>
          • 回看概念桥：<a class="inline-link" href="../spring-graph/index.html">第 12.5 课：橡皮筋网络、钉死起点与局部稀疏</a> · 前序滤波课：<a class="inline-link" href="../fastslam2/index.html" data-external="true">第 12 课：FastSLAM 2.0</a><br>
          • 直接下一步：先走 <a class="inline-link" href="../rigid-alignment/index.html">第 13.5 课：无名点配对、去重心解耦与一步旋转</a>，再进 <a class="inline-link" href="../icp-matching/index.html" data-external="true">第 14 课：ICP 点云配准</a>（没有人工路标编号时，怎样直接对齐前后两帧无名激光点云生成帧间橡皮筋）<br>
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

    const wins = DATA.chapter6_windows.windows;
    const revealed = state.prediction !== null;
    const curWin = wins.find((w) => w.key === state.winKey) || wins[2];

    setScene({
      kicker: "每 20 秒触发一次全局平差 · 首圈合龙跳水奇观",
      title: "第 40s 半圆未封口 (1.05m) → 第 60s 首圈合龙全历史骤降至 0.031m (3.1 厘米)！",
      caption: "上图为截止该时刻的全轨迹平差快照，下图为五个时间窗口的全历史误差柱状对照。",
      legend: [
        { swatch: "swatch-true", label: "真实圆弧" },
        { swatch: "swatch-dr", label: "只靠轮子推算" },
        { swatch: "swatch-opt", label: "分段图优化解" },
        { swatch: "swatch-loop", label: "跨圈闭合橡皮筋" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock("先预测首圈合龙瞬间的全历史误差变化，再切换 20s ~ 100s 五个窗口并完成四大 SLAM 收束。");

    if (!revealed) {
      html += `
        <section class="panel-block">
          <p class="panel-label">先预测再揭示</p>
          <p class="prompt">在 <code>t = 40 s</code> 时机器人只走了大半个圆（还没回到起点附近），图优化平均误差为 <code>1.046 m</code>；当走到 <code>t = 60 s</code> 刚好绕满一圈回到起点区重逢早期路标时，整条历史轨迹的平均误差会怎样变化？</p>
          <div class="choice-row stacked">
            <button class="choice" type="button" data-action="ch6-predict" data-value="keep_growing">走的路越长攒下的噪声越多，t=60s 的全历史平均误差一定会比 1.046m 更大</button>
            <button class="choice" type="button" data-action="ch6-predict" data-value="loop_collapse">首尾跨圈橡皮筋瞬间挂通锁死整圈悬臂漂移，把包括 0~40s 在内的全部 31 个旧脚印一口气反向压平到厘米级！</button>
          </div>
        </section>
        <div class="hint-row">
          <button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button>
        </div>`;
    } else {
      const msg =
        "实算揭晓：在 <code>t = 40 s</code> 半圆未封口时，整根链条像钓鱼竿一样还有些许整体外偏（<code>1.046 m</code>）；一旦跨入 <code>t = 60 s</code> 首尾合龙，跨圈橡皮筋瞬间锁死全局自由度，<strong>全部 31 个历史脚印的平均误差断崖暴跌 97% 至惊人的 0.031 m（仅 3.1 厘米）</strong>，并在后续 <code>80s / 100s</code> 稳守 <code>~0.10 m</code>！同时也别忘了边界：万一前端把两处相似走廊误认成真回环，平方能量会把好图拽歪，工程部署务必加异常边剔除或鲁棒核。";
      if (state.prediction === "loop_collapse") {
        html += state.helpUsed
          ? callout("neutral", `<strong>首尾回环合龙能一次性消除整圈悬臂漂移。</strong>${msg}`)
          : callout("correct", `<strong>神准预判！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>见证图优化最神奇的一幕：走满整圆首尾合龙后，全历史误差不但没涨，反而从 1.05m 跳水到 0.031m！</strong>${msg}`);
      }

      html += `
        <div class="preset-tabs five">
          ${wins
            .map(
              (w) => `
            <button class="preset-tab ${state.winKey === w.key ? "is-active" : ""}" type="button" data-action="ch6-win" data-key="${w.key}">
              <span class="preset-tab-title">t = ${w.time_s}s (${w.n_nodes}点)</span>
              <span class="preset-tab-sub">轮子 ${w.dr_rmse.toFixed(2)}m → ${w.opt_rmse.toFixed(3)}m</span>
            </button>`
            )
            .join("")}
        </div>

        <div class="inspect-card">
          <p class="inspect-title">t = ${curWin.time_s} s 分段图平差窗口实算成绩单</p>
          <dl class="inspect-grid">
            <div><dt>刚度表大小 / 橡皮筋数</dt><dd>${curWin.h_dim}×${curWin.h_dim} / ${curWin.n_edges.toLocaleString()} 根</dd></div>
            <div><dt>微调收敛轮数</dt><dd>${curWin.iters} 轮达平衡</dd></div>
            <div><dt>同期只靠轮子平均误差</dt><dd>${curWin.dr_rmse.toFixed(3)} m</dd></div>
            <div><dt>图优化全历史平均误差</dt><dd><strong>${curWin.opt_rmse.toFixed(3)} m</strong></dd></div>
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
        if (idx === 0) state.answer = "joint_solve";
        else if (idx === 1) state.answer = "sum_cov";
        else if (idx === 2) state.answer = "zero_partial";
        else if (idx === 3) state.pickedId = DATA.chapter4_hit_test.best_id;
        else if (idx === 4) state.answer = "gauge_freedom";
        else if (idx === 5) state.prediction = "loop_collapse";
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
      case "ch1-stage":
        state.viewStage = el.dataset.stage;
        renderLesson();
        break;
      case "ch1-loops":
        state.showLoopEdges = !state.showLoopEdges;
        renderLesson();
        break;
      case "ch1-answer":
        state.helpUsed = false;
        state.answer = el.dataset.value;
        renderLesson();
        break;

      // Chapter 2
      case "ch2-stage":
        state.stage = el.dataset.stage;
        renderLesson();
        break;
      case "ch2-cov":
        state.showCov = !state.showCov;
        renderLesson();
        break;
      case "ch2-answer":
        state.helpUsed = false;
        state.answer = el.dataset.value;
        renderLesson();
        break;

      // Chapter 3
      case "ch3-preset": {
        const p = el.dataset.preset;
        state.preset = p;
        if (p === "one_edge") {
          state.activeKeys = ["e_12"];
        } else if (p === "chain_only") {
          state.activeKeys = ["e_01", "e_12", "e_23", "e_34", "e_45"];
        } else {
          state.activeKeys = ["e_01", "e_12", "e_23", "e_34", "e_45", "e_05"];
        }
        renderLesson();
        break;
      }
      case "ch3-edge": {
        const key = el.dataset.key;
        if (state.activeKeys.includes(key)) {
          state.activeKeys = state.activeKeys.filter((k) => k !== key);
        } else {
          state.activeKeys = [...state.activeKeys, key];
        }
        state.preset = "custom";
        renderLesson();
        break;
      }
      case "ch3-anchor":
        state.anchorOrigin = !state.anchorOrigin;
        renderLesson();
        break;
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
      case "ch5-iter":
        state.iterIdx = Number(el.dataset.idx);
        renderLesson();
        break;
      case "ch5-gauge":
        state.showGaugeGhost = !state.showGaugeGhost;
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
      case "ch6-win":
        state.winKey = el.dataset.key;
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
