/* Interactive state & six-chapter guided flow for the ICP Matching wireframe.
 * Zero persistence: no localStorage/sessionStorage writes; reload returns to Overview.
 */
(() => {
  "use strict";

  const DATA = window.ICP_MATCHING_WIREFRAME;
  const DRAW = window.IcpMatchingDraw;

  const RULE_STEPS = [
    "就近牵手：每个蓝点抓最近红点当临时舞伴",
    "叠合重心：各自减去平均中心剥离平移干扰",
    "一步转正：浓缩 2×2 相关表算出最佳旋转与平移",
    "挪近重配：合并多轮运动，不再改善时停机",
  ];

  const CHAPTERS = [
    {
      id: "alternating_dance_worldview",
      shortTitle: "无名点云死锁与交替双人舞",
      title: "无名点云的“鸡生蛋”死锁：就近抓临时舞伴 + 整体搬近交替双人舞",
      question: "走廊墙壁扫回来的 60 个激光反射点没有任何门牌号。不知道谁配谁就没法算旋转平移，没搬正又不知道谁配谁——怎样破开死锁？",
      hint: "依次点击“① 初始错位 (33.3%)”“② 第 4 轮拉近 (53.3%)”“③ 第 9 轮终态 (100%)”，观察橙色暂态错配虚线怎样一轮轮变成绿色真配对实线。",
      check: {
        prompt: "结合上一课的图优化 SLAM，本课的 ICP 点云配准在真实激光雷达机器人里扮演什么角色？",
        options: [
          "代替路径规划器去绕开地上的障碍物",
          "充当感知前端（扫描匹配）：直接把相邻两拍或重返老地方时的无编号激光点云叠合，算出两拍之间的相对旋转与平移，给后端位姿图造出里程计橡皮筋与回环橡皮筋",
          "只有在墙上贴满人工射频号码牌时才能工作",
        ],
        answer: 1,
        explanation:
          "前端 ICP 负责“从无名激光点云里算出两帧相对运动”，后端图优化负责“把全历史橡皮筋联立求平衡、修正累积漂移”，两课合起来就是常见的现代激光 SLAM 前端加后端结构。",
      },
    },
    {
      id: "nearest_neighbor_hit_test",
      shortTitle: "画布点选：首轮抓错邻居真相",
      title: "第一步“就近牵手”：还没对齐时，蓝拐角点 C3 会抓哪颗红点的手？",
      question: "把镜头放大到走廊右下角 8 个扫描点：蓝拐角点 C3(0.74, -1.90) 还没对齐——对照下方坐标线索并直接点击画布，预测第 1 轮它会牵哪颗红点？",
      hint: "不要只凭人眼判断“谁也是墙角”，算一算 C3(0.74, -1.90) 到 P2(0.0, -2.0) 和到真拐角 P3(2.0, -2.0) 谁的直线距离更短？",
      check: {
        prompt: "如果参考红点有 M 颗、当前蓝点有 N 颗，“每个蓝点各自独立抓离自己最近的那颗红点”会得出多少条连线？允许两颗蓝点抓同一颗红点吗？",
        options: [
          "不允许，程序会强制一一配对",
          "一共得出 N 条连线；因为每颗蓝点各找各的最近红点，完全允许“多对一”同时抓同一颗红点（例如第 1 轮 C2 和 C3 都抓了 P2），等搬近后再分开并匹配到正确的点",
          "一旦撞车抓同一颗红点，程序就会报错停机",
        ],
        answer: 1,
        explanation:
          "每个蓝点各找最近的红点，计算简单，也能容忍局部采样疏密不均；随着整片点云往东拉近，连到 P2 的点会回到各自真正的搭档。",
      },
    },
    {
      id: "centroid_decoupling",
      shortTitle: "先减重心：剥离平移长力臂",
      title: "第二步上半场：为什么要先把两团点的重心叠到 (0, 0)？",
      question: "在算旋转角之前，为什么要先把红点团和蓝点团各自减去自家的平均重心？如果直接绕世界原点 (0, 0) 旋转会怎样？",
      hint: "先切换“① 原始点云与双重心”→“② 各自减去重心”，再点“⚠️ 反例：绕原点硬转”看几米长的力臂会把整面蓝墙偏到哪。",
      check: {
        prompt: "对一组已经牵好手的点对，先把两团点各自减去自家平均重心（使双重心都落在 0,0），最大的好处是什么？",
        options: [
          "把点云数量砍掉一半以节省内存",
          "把原本混在一起的“平移多少米 + 旋转多少度”分开：平移偏差先清零，先在 (0,0) 专心算出最佳纯旋转，最后用“红重心 − 转后蓝重心”一行减法补回平移",
          "让旋转计算不再需要任何乘法",
        ],
        answer: 1,
        explanation:
          "双重心叠到原点后，平移和旋转在距离平方和中互不影响，原本的联合求解就分成了两步。",
      },
    },
    {
      id: "svd_closed_form_rotation",
      shortTitle: "2×2 小表一步命中旋转谷底",
      title: "第二步下半场：为什么不用一轮轮试探，一张 2×2 小表就能一步算出最佳旋转？",
      question: "上一课遇到旋转角还要分好几轮重瞄切线；为什么搭档定死且重心叠好后，把坐标浓缩进一张 2×2 方向相关表就能一步直达谷底？",
      hint: "依次点击“-15°”“0°”“+12°”与“一步解析最优 +24° ★”，对照左下角能量碗底与右侧拆掉拉伸前后的 2×2 数字。",
      check: {
        prompt: "把相关性小表拆成“旋转—拉伸—旋转”再去掉拉伸时，万一在极端噪声下算出的正交矩阵行列式等于 -1（代表照镜子翻转，而不是真实世界里的刚体转弯），标准工程做法怎么防？",
        options: [
          "把所有激光点坐标乘以 0",
          "检查行列式符号：一旦发现等于 -1（镜像翻转），就把最小主轴对应的符号翻成 -1 再合起来，确保算出的永远是真实物理世界能做到的纯旋转（行列式严格为 +1）",
          "禁止机器人向左转弯",
        ],
        answer: 1,
        explanation:
          "刚体变换的行列式为 +1，不能产生镜像翻转（行列式为 -1）；加上这一行符号检查（Umeyama 修正），在退化点集下也能得到合法旋转。",
      },
    },
    {
      id: "homogeneous_matrix_iterations",
      shortTitle: "3×3 变换表累乘与自动停机",
      title: "把 9 轮小步变换合成一张 3×3 累积表：跨过临界点后匹配率达到 100%，自动停机",
      question: "每一轮只把蓝点云往前挪了一小步，程序怎样把 9 轮的“小旋转 + 小平移”合成总结果？什么时候停止迭代？",
      hint: "逐个点击第 1 → 4 → 6 → 7 → 9 轮，重点看第 6~7 轮跨过临界点时正确配对比例达到 100%，以及右上角 3×3 累积表的变化。",
      check: {
        prompt: "除了“本轮改善量足够小（<= 0.0001）正常停机”和“跑满最大轮数上限”之外，程序在更新累积表之前还专门加了一条判断：如果发现本轮误差反而比上一轮变大了（改善量 < 0），就立刻跳出循环。这起什么保护作用？",
        options: [
          "为了让程序更早停下来",
          "当遇到局部错配振荡导致新一步反而退步变差时，在把坏的一步乘进累积表 H 之前退出，保留上一轮已经对齐的结果",
          "强迫程序每次都必须跑满 100 轮",
        ],
        answer: 1,
        explanation:
          "先检查有没有退步、确认变好后再写入累积表 H，这一判断能在噪声大或局部错配时保留已有结果。",
      },
    },
    {
      id: "boundaries_and_3d_extension",
      shortTitle: "错咬陷阱、杂点与 3D 升级",
      title: "ICP 的边界与 3D 扩展：+135° 十字错咬、杂点拉偏与立体墙角配准",
      question: "如果两帧之间车转了 135°，或走廊里出现一片无主杂点，ICP 会怎样失败？为什么同一份代码不用修改就能直接对齐 3D 立体点云？",
      hint: "完成预测后，依次切换“① 合理初值”“② +135° 错咬陷阱”“③ 15% 杂波外点”与“④ 3D 点云配准 (4×4 H)”。",
      check: {
        prompt: "在真实移动机器人和自动驾驶激光 SLAM 中，为了同时避开“大转角错咬卡死”与“行人/局部遮挡杂点拉偏”，工业界标准组合拳是什么？",
        options: [
          "要求车辆只走直线，且周围没有任何物体",
          "先用轮速计或陀螺仪提供初值，使点云落入正确的收敛区域；配对时加上最大距离门槛剔除无主外点（或改用点到墙面距离 + 抗异常核），再把算出的相对位移交给图优化全局平差",
          "把停机门槛改大，让第一轮就退出",
        ],
        answer: 1,
        explanation:
          "里程计提供初值防错配，距离门槛防杂点，后端图优化消除漂移。到这里，从原始激光点云到全局一致地图的五门 SLAM 课就讲完了。",
      },
    },
  ];

  function createInitialChapterStates() {
    return [
      {
        stageKey: "init",
        showLines: true,
        answer: null,
        helpUsed: false,
        hintOpen: false,
        checkChoice: null,
        checkRevealed: false,
      },
      {
        pickedId: null,
        showReassoc: false,
        helpUsed: false,
        hintOpen: false,
        checkChoice: null,
        checkRevealed: false,
      },
      {
        mode: "centered",
        answer: null,
        helpUsed: false,
        hintOpen: false,
        checkChoice: null,
        checkRevealed: false,
      },
      {
        presetIdx: 3, // Default highlight optimal +24 deg
        answer: null,
        helpUsed: false,
        hintOpen: false,
        checkChoice: null,
        checkRevealed: false,
      },
      {
        snapIdx: 8, // Iter 9 converged
        answer: null,
        helpUsed: false,
        hintOpen: false,
        checkChoice: null,
        checkRevealed: false,
      },
      {
        caseKey: "large_rot_trap",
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
        feedback = `<div class="check-feedback">${callout("wrong", "<strong>再想一想：</strong>对照左侧就近牵手连线、双重心坐标与右侧小表数字，可重选或点“先看解释”。")}</div>`;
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
    if (index === 0 || index === 1) return 0;
    if (index === 2) return 1;
    if (index === 3) return 2;
    return 3;
  }

  function renderRuleRail(stepIdx) {
    dom.ruleRail.innerHTML =
      `<span class="rule-rail-title">ICP 四步舞</span>` +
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

    const ch1 = DATA.chapter1_overview;
    setScene({
      kicker: "无名点云交替双人舞 · 60 点室内走廊 + 立柱激光扫描",
      title: "首轮 66.7% 的连线抓错邻居，经 9 轮交替迭代后达到 100% 正确匹配",
      caption: "绿实线表示已牵对真正的物理同位置点，橙虚线表示暂态就近抓错。",
      legend: [
        { swatch: "swatch-ref", label: "参考走廊红点" },
        { swatch: "swatch-curr", label: "待对齐走廊蓝点" },
        { swatch: "swatch-ok-pair", label: "已正确配对" },
        { swatch: "swatch-wrong-pair", label: "暂态抓错邻居" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock("切换初始错位、中途拉近与第 9 轮终态，观察“搬得越近 → 抓对越多 → 搬得更准”的正反馈闭环。");

    html += `
      <div class="preset-tabs three">
        <button class="preset-tab is-warn ${state.stageKey === "init" ? "is-active" : ""}" type="button" data-action="ch1-stage" data-stage="init">
          <span class="preset-tab-title">① 初始错位态</span>
          <span class="preset-tab-sub">抓对率 ${ch1.init_match_pct}% · 162.0m</span>
        </button>
        <button class="preset-tab ${state.stageKey === "iter4" ? "is-active" : ""}" type="button" data-action="ch1-stage" data-stage="iter4">
          <span class="preset-tab-title">② 第 4 轮拉近</span>
          <span class="preset-tab-sub">抓对率 53.3% · 85.3m</span>
        </button>
        <button class="preset-tab ${state.stageKey === "final" ? "is-active" : ""}" type="button" data-action="ch1-stage" data-stage="final">
          <span class="preset-tab-title">③ 第 9 轮终态</span>
          <span class="preset-tab-sub">正确配对率 100% · 0.000m</span>
        </button>
      </div>

      <div class="toggle-row">
        <button class="toggle-pill ${state.showLines ? "is-active" : ""}" type="button" data-action="ch1-lines">
          ${state.showLines ? "✓ 显示就近牵手连线 (绿=正确配对 / 橙=暂态抓错)" : "显示就近牵手连线"}
        </button>
      </div>

      <div class="inspect-card">
        <p class="inspect-title">60 点室内激光扫描配准实算账本（初偏 +1.8m, +2.4m, -18°）</p>
        <dl class="inspect-grid">
          <div><dt>初始距离总和 / 最近邻和</dt><dd>${ch1.init_error.toFixed(2)} m / ${ch1.init_nn_error.toFixed(2)} m</dd></div>
          <div><dt>首轮 → 终轮正确配对比例</dt><dd>${ch1.init_match_pct}% → <strong>${ch1.final_match_pct}%</strong></dd></div>
          <div><dt>交替收敛总轮数</dt><dd>${ch1.iterations} 轮 (终态误差 0.000m)</dd></div>
          <div><dt>算出的反向转正角</dt><dd>+${ch1.recovered_yaw_deg.toFixed(2)}° (抵消 -18°)</dd></div>
        </dl>
      </div>`;

    const answered = state.answer !== null;
    html += `
      <section class="panel-block">
        <p class="panel-label">为什么要跳好几轮</p>
        <p class="prompt">既然“给定配对点求最佳旋转平移”是一步算准的精确公式，为什么 ICP 不能只做一次“找最近红点 + 搬过去”就结束，为什么还要迭代 9 轮？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.answer === "svd_approx" ? "is-wrong" : ""}" type="button" data-action="ch1-answer" data-value="svd_approx">因为算旋转的公式每次最多只能转 2°，转不了大角度</button>
          <button class="choice ${answered ? "is-correct" : ""}" type="button" data-action="ch1-answer" data-value="wrong_pairs">因为两团点还没对齐时，“离我最近的红点”有三分之二都配错了。第 1 轮算出的只是这批临时配对下的折中拉近步；每挪近一步重新配对，正确对应的比例才会逐步升到 100%。</button>
        </div>
      </section>`;

    if (!answered) {
      html += `<div class="hint-row"><button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button></div>`;
    } else {
      const msg =
        "第一批配对有错时，整体运动仍能把两团点拉近；每轮重新配对后，正确的对应会逐渐增多。";
      if (state.answer === "wrong_pairs") {
        html += state.helpUsed
          ? callout("neutral", `<strong>点与点的配对关系靠每轮挪近后动态重抓来提纯。</strong>${msg}`)
          : callout("correct", `<strong>对。</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>单步旋转公式对任意角度都能一步算准，需要多轮更新的是点与点的对应关系。</strong>${msg}`);
      }

      html += deepDiveHtml(
        "再深入一点：源码 icp_matching(previous_points, current_points) 主循环对照",
        "仓库 <code>SLAM/ICPMatching/icp_matching.py</code> 在 <code>while dError &gt;= EPS</code> 循环中交替调用两行核心函数：① <code>indexes, error = nearest_neighbor_association(previous_points, current_points)</code> 找最近邻；② <code>Rt, Tt = svd_motion_estimation(previous_points[:, indexes], current_points)</code> 算单步刚体变换并更新 <code>current_points = (Rt @ current_points) + Tt[:, np.newaxis]</code>。"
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

    const ch2 = DATA.chapter2_nn_hit_test;
    const revealed = state.pickedId !== null;
    const cP2 = ch2.candidates[1];
    const cP3 = ch2.candidates[2];

    setScene({
      kicker: "就近牵手放大镜 · 走廊右下角 8 个激光反射点",
      title: "直接点击画布预测：蓝拐角点 C3 在第 1 轮会牵手 P2 还是真拐角 P3？",
      caption: "红实线为参考墙角 P0..P7，蓝虚线为偏左错位的当前扫描 C0..C7。",
      legend: [
        { swatch: "swatch-ref", label: "参考红点 P0..P7" },
        { swatch: "swatch-curr", label: "待配对蓝点 C0..C7" },
        { swatch: "swatch-ok-pair", label: "正确配对" },
        { swatch: "swatch-wrong-pair", label: "首轮就近抓错" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock("先核对蓝拐角 C3 与四颗候选红点的坐标位置，再点击画布体验“只量直线距离、不认墙角形状”的真实规则。");

    html += `
      <div class="inspect-card">
        <p class="inspect-title">点选前已知坐标（待配对蓝拐角 C3 位于 (${ch2.query_xy[0].toFixed(2)}, ${ch2.query_xy[1].toFixed(2)})）</p>
        <dl class="inspect-grid">
          <div><dt>P1 南墙西段点</dt><dd>坐标 (-2.2, -2.0)</dd></div>
          <div><dt>P2 南墙中段点</dt><dd>坐标 (0.0, -2.0) · 就在脚边</dd></div>
          <div><dt>P3 真实墙角顶点</dt><dd>坐标 (2.0, -2.0) · 物理孪生点</dd></div>
          <div><dt>P5 东墙中段点</dt><dd>坐标 (2.0, +1.2)</dd></div>
        </dl>
      </div>

      <div class="choice-row">
        ${ch2.candidates
          .map((c) => {
            const neutralLabels = {
              P1: "P1（南墙西段点）",
              P2: "P2（南墙中段点）",
              P3: "P3（真实墙角顶点）",
              P5: "P5（东墙中段点）",
            };
            let cls = "choice";
            if (revealed) {
              if (c.id === ch2.best_id) cls += " is-correct";
              else if (c.id === state.pickedId) cls += " is-wrong";
            }
            const btnText = revealed && c.id === ch2.best_id ? "P2（直线最近红点 ★）" : neutralLabels[c.id] || c.label;
            return `<button class="${cls}" type="button" data-action="ch2-pick" data-id="${c.id}">${btnText}</button>`;
          })
          .join("")}
      </div>`;

    if (!revealed) {
      html += `<div class="hint-row"><button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button></div>`;
    } else {
      const msg =
        `在还没对齐的第 1 轮，<code>C3(0.74, -1.90)</code> 离南墙中段点 <code>P2(0.0, -2.0)</code> 的直线距离只有 <strong>${cP2.dist_m.toFixed(3)} m</strong>，而离真正的孪生墙角 <code>P3(2.0, -2.0)</code> 有 <code>${cP3.dist_m.toFixed(3)} m</code>——所以就近规则会先配到 <strong>P2（暂时配错）</strong>。但点开下方预览按钮：东墙竖排 4 个点一起把蓝点团往东拉过中线，到第 3 轮重新配对时 <code>C3</code> 会离开 <code>P2</code>，配到真拐角 <code>P3</code>（<strong>8/8 全部匹配</strong>）。`;

      if (state.pickedId === ch2.best_id) {
        html += state.helpUsed
          ? callout("neutral", `<strong>就近牵手严格按当前直线距离指派临时搭档。</strong>${msg}`)
          : callout("correct", `<strong>对。</strong>${msg}`);
      } else if (state.pickedId === "P3") {
        html += callout("wrong", `<strong>人眼能认出 P3 也是墙角，但程序只按直线距离：P2 (0.745m) 比 P3 (1.265m) 近。</strong><br>${msg}`);
      } else {
        html += callout("wrong", `<strong>${state.pickedId} 离 C3 超过 2.9 米，远不如 P2 (0.745m) 近。</strong><br>${msg}`);
      }

      html += `
        <div class="toggle-row">
          <button class="toggle-pill ${state.showReassoc ? "is-active" : ""}" type="button" data-action="ch2-reassoc">
            ${state.showReassoc ? "✓ 正在显示第 3 轮重抓后：C3 已改为真拐角 P3 (8/8 全部匹配)" : "点击预览第 3 轮重抓：看 C3 怎样从 P2 改为 P3 →"}
          </button>
        </div>

        <div class="inspect-card">
          <p class="inspect-title">揭晓账本：C3 (0.739, -1.902) 到四颗候选红点的直线距离</p>
          <dl class="inspect-grid">
            ${ch2.candidates
              .map(
                (c) => `
              <div>
                <dt>${c.id} (${c.xy[0].toFixed(1)}, ${c.xy[1].toFixed(1)})${c.is_true_twin ? " [真墙角]" : ""}</dt>
                <dd>直线距离 = <strong>${c.dist_m.toFixed(3)} m</strong></dd>
              </div>`
              )
              .join("")}
          </dl>
        </div>`;

      html += deepDiveHtml(
        "再深入一点：源码 nearest_neighbor_association 的距离矩阵与残差监控约定",
        "仓库第 95–97 行通过 <code>np.repeat</code> 与 <code>np.tile</code> 构造两团点两两之间的欧氏距离矩阵，并用 <code>indexes = np.argmin(..., axis=1)</code> 选出最近红点下标（完全不依赖点的排列顺序）。注：源码第 90–92 行顺带用按列相减 <code>previous_points - current_points</code> 算 <code>error</code> 作停机监控（假设同点数测试集），生产工程中通用写法则是直接对刚找出的最近邻距离求平均。"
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

    const ch3 = DATA.chapter3_centroid;
    setScene({
      kicker: "去重心剥离平移 · 16 对已牵手走廊点",
      title: "先把两团点的重心叠到 (0, 0)，消除平移干扰；不要绕世界原点直接旋转。",
      caption: "十字准星标记世界原点 (0, 0)，菱形标记点团平均重心。",
      legend: [
        { swatch: "swatch-ref", label: "参考红点团" },
        { swatch: "swatch-curr", label: "当前蓝点团" },
        { swatch: "swatch-aligned", label: "转正补平移贴合态" },
        { swatch: "swatch-centroid", label: "点团平均重心" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock("切换四组视图，直观对比先叠重心再旋转，与不减重心绕世界原点直接旋转的差别。");

    const modes = [
      { key: "raw", t: "① 原始点云与双重心", s: "两颗重心相距 2.40m", warn: false },
      { key: "centered", t: "② 各自减去自家重心 ★", s: "叠于 (0,0) 只剩纯旋转", warn: false },
      { key: "aligned", t: "③ 绕重心转 + 补平移", s: "16 对点一步归零重合", warn: false },
      { key: "wrong_origin", t: "⚠️ 反例：绕原点硬转", s: `力臂导致的偏差 ${ch3.origin_rot_mean_err.toFixed(2)}m`, warn: true },
    ];

    html += `
      <div class="preset-tabs">
        ${modes
          .map(
            (m) => `
          <button class="preset-tab ${m.warn ? "is-warn" : ""} ${state.mode === m.key ? "is-active" : ""}" type="button" data-action="ch3-mode" data-mode="${m.key}">
            <span class="preset-tab-title">${m.t}</span>
            <span class="preset-tab-sub">${m.s}</span>
          </button>`
          )
          .join("")}
      </div>

      <div class="inspect-card">
        <p class="inspect-title">16 点走廊去重心解耦实算账本</p>
        <dl class="inspect-grid">
          <div><dt>参考红云重心</dt><dd>(${ch3.pm[0].toFixed(3)}, ${ch3.pm[1].toFixed(3)})</dd></div>
          <div><dt>当前蓝云原重心</dt><dd>(${ch3.cm[0].toFixed(3)}, ${ch3.cm[1].toFixed(3)})</dd></div>
          <div><dt>补回平移量</dt><dd>(${ch3.t_opt[0].toFixed(3)}, ${ch3.t_opt[1].toFixed(3)})</dd></div>
          <div><dt>绕原点旋转的平均偏差</dt><dd>${ch3.origin_rot_mean_err.toFixed(3)} m (严重跑偏)</dd></div>
        </dl>
      </div>`;

    const answered = state.answer !== null;
    html += `
      <section class="panel-block">
        <p class="panel-label">补回平移量判断</p>
        <p class="prompt">算出最佳旋转角（<code>+24°</code>）之后，如果程序按“<strong>先把原始蓝点绕世界原点转 +24°，再加上平移量 t</strong>”来搬移点云，为什么平移量 <code>t</code> 不能直接写“红重心 − 蓝原重心”，而必须写“<strong>红重心 − 转后的蓝重心</strong>”？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.answer === "typo" ? "is-wrong" : ""}" type="button" data-action="ch3-answer" data-value="typo">其实多此一举，直接拿红重心减蓝原重心算出来一模一样</button>
          <button class="choice ${answered ? "is-correct" : ""}" type="button" data-action="ch3-answer" data-value="rot_first">因为第一步绕世界原点旋转会把蓝云重心移到新位置（见④橙色箭头）；必须从这个转后的新重心出发，补上“红重心 − 转后蓝重心”，才能把整团点对齐到红重心。</button>
        </div>
      </section>`;

    if (!answered) {
      html += `<div class="hint-row"><button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button></div>`;
    } else {
      const msg =
        "把两步合在一起看：<code>转(蓝点) + (红重心 − 转(蓝重心)) = 红重心 + 转(蓝点 − 蓝重心)</code>——先把蓝点移到自身重心处旋转，再整团移到红重心。";
      if (state.answer === "rot_first") {
        html += state.helpUsed
          ? callout("neutral", `<strong>先绕原点旋转改变了蓝重心的落点，平移必须接在旋转之后。</strong>${msg}`)
          : callout("correct", `<strong>对。</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>直接相减是 (-1.56, -1.83)，而能贴合的平移是 (-0.93, -3.81)，相差约两米；因为旋转已经移动了蓝重心。</strong>${msg}`);
      }

      html += deepDiveHtml(
        "再深入一点：源码 svd_motion_estimation 的四行去质心与平移还原",
        "对应仓库第 103–114 行：<code>pm = np.mean(previous_points, axis=1)</code>、<code>cm = np.mean(current_points, axis=1)</code>，去质心 <code>p_shift = previous_points - pm[:, np.newaxis]</code>、<code>c_shift = current_points - cm[:, np.newaxis]</code>，求出 <code>R</code> 后由 <code>t = pm - (R @ cm)</code> 一行还原平移向量。"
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
      kicker: "浓缩方向相关表 · 去掉拉伸一步拿到纯旋转",
      title: "不猜角度、不迭代：16 对共心点浓缩成 2×2 小表，拆掉拉伸直接得到 +24°",
      caption: "左上拨动试探角看贴合过程，左下看旋转误差碗，右侧看 2×2 相关表三步拆解。",
      legend: [
        { swatch: "swatch-ref", label: "共心目标红点" },
        { swatch: "swatch-curr", label: "试探旋转蓝点" },
        { swatch: "swatch-aligned", label: "一步最优解 (+24°)" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock("切换四个试探转角对照左下角误差能量碗与右侧 2×2 小表，看懂为什么再多点云，也只需解一张 2×2 小表就能一步算出旋转。");

    const btns = [
      { idx: 0, t: "① 试探 -15°", s: "平方差 338.2 (反偏)" },
      { idx: 1, t: "② 试探 0°", s: "平方差 131.2 (原位)" },
      { idx: 2, t: "③ 试探 +12°", s: "平方差 33.2 (半途)" },
      { idx: 3, t: "④ 一步最优 +24° ★", s: "平方差 0.000 (谷底)" },
    ];

    html += `
      <div class="preset-tabs">
        ${btns
          .map(
            (b) => `
          <button class="preset-tab ${state.presetIdx === b.idx ? "is-active" : ""}" type="button" data-action="ch4-preset" data-idx="${b.idx}">
            <span class="preset-tab-title">${b.t}</span>
            <span class="preset-tab-sub">${b.s}</span>
          </button>`
          )
          .join("")}
      </div>`;

    const answered = state.answer !== null;
    html += `
      <section class="panel-block">
        <p class="panel-label">浓缩表的尺寸奇迹</p>
        <p class="prompt">假设车载高线束激光雷达一拍扫回了 <strong>100,000 个平面点</strong>（<code>2 行 × 100,000 列</code>），把所有配对点的横纵坐标相乘加总做出的<strong>方向相关表 W</strong> 有多大？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.answer === "huge_mat" ? "is-wrong" : ""}" type="button" data-action="ch4-answer" data-value="huge_mat">100,000 × 100,000 的大表，车载电脑难以承受</button>
          <button class="choice ${answered ? "is-correct" : ""}" type="button" data-action="ch4-answer" data-value="tiny_2x2">始终只是 2 × 2 共 4 个数字（三维立体点云也始终只是 3 × 3 共 9 个数字）。十万对点的方向信息在相乘求和中都集中到这张小表，对这张小表做一次分解就能得到旋转。</button>
        </div>
      </section>`;

    if (!answered) {
      html += `<div class="hint-row"><button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button></div>`;
    } else {
      const msg =
        "不管点云有 10 个点还是 100 万个点，方向相关表的大小<strong>只取决于空间是二维还是三维</strong>。ICP 每轮的主要耗时在第 1 步“逐点找最近红点”（工程中用 KD-Tree 空间树加速）。";
      if (state.answer === "tiny_2x2") {
        html += state.helpUsed
          ? callout("neutral", `<strong>方向相关表尺寸恒为 d×d，与点数多少无关。</strong>${msg}`)
          : callout("correct", `<strong>对。</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>看矩阵相乘的形状：(2 × 十万) 乘 (十万 × 2) = 2 × 2；十万个点在求和中集中为 4 个数。</strong>${msg}`);
      }

      html += deepDiveHtml(
        "再深入一点：源码 W = c_shift @ p_shift.T 与 R = (u @ vh).T 三行证明",
        "展开共心平方距离和：<code>Σ ||p'_i - R c'_i||² = Σ ||p'_i||² + Σ ||c'_i||² - 2 Σ p'_iᵀ R c'_i</code>。前两项是点到重心的半径平方和（旋转不改变半径），所以距离最小完全等价于<strong>同向对齐分 <code>tr(R W)</code> 最大</strong>（其中 <code>W = c_shift @ p_shift.T</code>）。将 <code>W = U Σ Vᵀ</code> 代入得 <code>tr(Σ · Vᵀ R U)</code>：把中间的拉伸 <code>Σ</code> 拿掉、令正交阵满足 <code>Vᵀ R U = I</code>，即得一步解析最优解 <code>R = V Uᵀ = (u @ vh).T</code>。"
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

    const ch5 = DATA.chapter5_iterations;
    const snap = ch5.snapshots[state.snapIdx] || ch5.snapshots[8];

    setScene({
      kicker: "九轮交替全回放 · 3×3 累积变换表与停机护栏",
      title: "逐轮推进第 1 → 9 轮：第 6~7 轮跨过临界点，正确匹配率达到 100%，自动停机",
      caption: "右上卡片实时展示把旋转和平移装在一起的 3×3 累积变换表 H 与每轮改善量。",
      legend: [
        { swatch: "swatch-ref", label: "参考走廊红点" },
        { swatch: "swatch-curr", label: "搬移中蓝点" },
        { swatch: "swatch-ok-pair", label: "已正确配对" },
        { swatch: "swatch-wrong-pair", label: "暂态错配连线" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock("按轮次逐步回放点云贴合与 3×3 累积变换表更新，看懂为什么多加一行 [0, 0, 1] 就能把多步搬移连乘合一。");

    const stepBtns = [
      { idx: 0, t: "第 1 轮", s: "抓对 33.3% · 162.0m" },
      { idx: 3, t: "第 4 轮", s: "抓对 53.3% · 85.3m" },
      { idx: 5, t: "第 6 轮", s: "抓对 98.3% · 11.8m" },
      { idx: 6, t: "第 7 轮", s: "抓对 100% · 0.21m" },
      { idx: 8, t: "第 9 轮 (停机)", s: "改善量=0 <= 10⁻⁴" },
    ];

    html += `
      <div class="preset-tabs five">
        ${stepBtns
          .map(
            (b) => `
          <button class="preset-tab ${state.snapIdx === b.idx ? "is-active" : ""}" type="button" data-action="ch5-snap" data-idx="${b.idx}">
            <span class="preset-tab-title">${b.t}</span>
            <span class="preset-tab-sub">${b.s}</span>
          </button>`
          )
          .join("")}
      </div>`;

    const answered = state.answer !== null;
    html += `
      <section class="panel-block">
        <p class="panel-label">为什么要拼成 3×3 表格</p>
        <p class="prompt">右上角把每轮的 <code>2×2</code> 旋转（绿格）和 <code>2×1</code> 平移（蓝格）塞进同一张 <code>3×3</code> 表格 <code>H</code>（三维时为 <code>4×4</code>），底下封上一行 <code>[0, 0, 1]</code>。多加这一行有什么妙用？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.answer === "padding" ? "is-wrong" : ""}" type="button" data-action="ch5-answer" data-value="padding">纯粹为了凑成方方正正的 3×3 表格好看，没有实际用处</button>
          <button class="choice ${answered ? "is-correct" : ""}" type="button" data-action="ch5-answer" data-value="chain_mul">把原本分开的“乘旋转 + 加平移”统一成单次矩阵乘法；给点坐标补上 [x, y, 1]ᵀ 后，连续 9 轮的小步变换可以通过矩阵相乘合成一张总变换表。</button>
        </div>
      </section>`;

    if (!answered) {
      html += `<div class="hint-row"><button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button></div>`;
    } else {
      const msg =
        `到第 ${ch5.iterations} 轮改善量归零自动停机时，从这张 <code>3×3</code> 表格左上角四格直接读出总旋转（恢复 <code>+18.00°</code>），右侧上两格即为累积平移（这就是机器人学里的<strong>齐次变换矩阵</strong>）。`;
      if (state.answer === "chain_mul") {
        html += state.helpUsed
          ? callout("neutral", `<strong>齐次坐标把“旋转乘 + 平移加”统一为矩阵连乘。</strong>${msg}`)
          : callout("correct", `<strong>对。</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>补一行 [0, 0, 1]，多步旋转和平移就可以统一为矩阵连乘。</strong>${msg}`);
      }

      html += deepDiveHtml(
        "再深入一点：源码 update_homogeneous_matrix 的左乘与右乘坐标系细节",
        "细读 <code>icp_matching.py</code> 第 50 行与第 84 行有个值得留意的约定：点云在世界系下按 <code>C_k = R_k C_{k-1} + T_k</code> 逐步更新，严格对应世界系左乘复合 <code>H_total = H_k @ ... @ H_1</code>；仓库第 84 行写为 <code>Hin @ H</code>（二维下总旋转角 <code>R_1 R_2 = R_2 R_1</code> 完全一致，平移列按局部系顺序累乘）。工程接入后端位姿图时，采用左乘复合或由初末重心 <code>pm_0 - R_total @ cm_0</code> 即可一步提取精确全局平移。"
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
        <p class="eyebrow">仓库 SLAM 五门课的规则卡</p>
        <h2 id="summary-title">ICP 点云配准的四句话</h2>
        <ol class="summary-list">
          <li><strong>交替解开循环：</strong>位置不动时每个点就近抓最近邻当临时舞伴，舞伴定死时整体搬近一步，松手重抓直至不再改善。</li>
          <li><strong>叠重心解耦：</strong>先减两团点的平均重心，消除平移干扰（避免绕远点产生长力臂），求旋转后再用“目标重心 − 转后原重心”补回平移。</li>
          <li><strong>小表同时适用于 2D/3D：</strong>不管有几万个点，方向相关表始终只有 <code>2×2</code> 或 <code>3×3</code>；拆掉中间拉伸一步得到纯旋转，同一份代码同时处理 2D 与 3D 点云。</li>
          <li><strong>初值门槛保护：</strong>大转角易陷入横竖墙错咬，无主杂点会拉偏匹配——实际使用时用里程计提供初始值、设最大牵手距离门槛，再把相对关系交给 <strong>图优化 SLAM</strong> 全局优化。</li>
        </ol>
        <p class="next-lesson">
          <strong>衔接与下一步：</strong><br>
          • 回看概念桥：<a class="inline-link" href="../rigid-alignment/index.html">第 13.5 课：无名点配对、去重心解耦与一步旋转</a> · 后端搭档课：<a class="inline-link" href="../graph-slam/index.html" data-external="true">第 13 课：图优化 SLAM</a><br>
          • 下一站先走概念桥：<a class="inline-link" href="../velocity-window/index.html">第 14.5 课：速度盘圆弧、惯性小窗与看远走近</a> → 再进 <a class="inline-link" href="../dwa/index.html" data-external="true">第 15 课：DWA 动态窗口局部避障</a>（感知建图五课到此结束，接下来进入兼顾电机加减速限制的实时局部避障。）<br>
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

    const ch6 = DATA.chapter6_boundaries;
    const revealed = state.prediction !== null;
    const is3d = state.caseKey === "scan_3d";
    const cur2d = ch6.cases_2d.find((c) => c.key === state.caseKey) || ch6.cases_2d[1];

    setScene({
      kicker: is3d
        ? "三维立体扫描实算 · 自动升维 3×3 相关表与 4×4 累积表"
        : "ICP 两大工程边界实验 · 初值收敛碗与抗杂点边界",
      title: is3d
        ? "同一份代码不用修改：45 点 3D 房间立体墙角 7 轮达到零误差贴合。"
        : "+135° 大初偏陷入十字错咬 (13.48m) · 15% 无主杂点使墙面偏 1.53m。",
      caption: is3d
        ? "三维点云形状为 3×45，自动运行 3×3 分解与 4×4 矩阵连乘。"
        : "灰点为初始错位点云，红点为参考墙面，橙/绿点为 ICP 停机结果。",
      legend: is3d
        ? [
            { swatch: "swatch-ref", label: "3D 参考点云 (3×45)" },
            { swatch: "swatch-curr", label: "3D 初始偏移点云" },
            { swatch: "swatch-aligned", label: "3D 配准贴合点云" },
          ]
        : [
            { swatch: "swatch-ref", label: "参考走廊红点" },
            { swatch: "swatch-aligned", label: "成功贴合点云" },
            { swatch: "swatch-wrong-pair", label: "错咬/拉偏终态" },
            { swatch: "swatch-outlier", label: "无主杂波外点" },
          ],
    });

    let html = questionHtml(index);
    html += purposeBlock("先预测大初始转角 (+135°) 下的配准结局，再自由切换错咬、杂波外点与 3D 立体点云实验。");

    if (!revealed) {
      html += `
        <section class="panel-block">
          <p class="panel-label">先预测再揭示</p>
          <p class="prompt">刚才初始转角为 <code>-18°</code> 时，9 轮就达到零误差；如果两帧之间车转了 <strong><code>+135°</code></strong>，又不给轮子里程计初值直接盲配，会发生什么？</p>
          <div class="choice-row stacked">
            <button class="choice" type="button" data-action="ch6-predict" data-value="global_always">单步求旋转是精确公式，不管初始转了 135° 还是 180°，多跳几轮照样 100% 归零</button>
            <button class="choice" type="button" data-action="ch6-predict" data-value="local_min_trap">陷入错咬：大角度下南墙就近匹配到东墙、东墙匹配到南墙，两面墙交叉错配，停在十几米偏差处无法收敛。</button>
          </div>
        </section>
        <div class="hint-row">
          <button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button>
        </div>`;
    } else {
      const msg =
        "实算结果：<code>+135°</code> 大初偏下，就近配对把横竖两面墙对应错，第 5 轮因改善量变负退出，墙面残余误差为 <strong>13.476 m</strong>。切到 <code>③ 15% 杂波外点</code>，9 颗无对应噪点使墙面偏 <strong>1.534 m</strong>；切到 <code>④ 3D 点云配准</code>，同一份代码自动使用 <code>3×3</code> 相关表与 <code>4×4</code> 累积表，7 轮就把三维误差从 <code>5.78 m</code> 降到 <strong>0.000 m</strong>。";
      if (state.prediction === "local_min_trap") {
        html += state.helpUsed
          ? callout("neutral", `<strong>就近牵手只保局部收敛，必须在合理初值碗内启动。</strong>${msg}`)
          : callout("correct", `<strong>对。</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>左侧橙色点云显示，横竖两面墙交叉错咬，停在 13.48m 偏差处；单步旋转再准，也无法修正全部错误的墙面配对。</strong>${msg}`);
      }

      const allTabs = [
        ...ch6.cases_2d.map((c) => ({
          key: c.key,
          t: c.title,
          s: c.sub,
          cls: c.key === "good_init" ? "" : "is-warn",
        })),
        {
          key: ch6.case_3d.key,
          t: ch6.case_3d.title,
          s: ch6.case_3d.sub,
          cls: "is-purple",
        },
      ];

      html += `
        <div class="preset-tabs">
          ${allTabs
            .map(
              (b) => `
            <button class="preset-tab ${b.cls} ${state.caseKey === b.key ? "is-active" : ""}" type="button" data-action="ch6-case" data-key="${b.key}">
              <span class="preset-tab-title">${b.t}</span>
              <span class="preset-tab-sub">${b.s}</span>
            </button>`
            )
            .join("")}
        </div>`;

      if (is3d) {
        html += `
          <div class="inspect-card">
            <p class="inspect-title">3D 立体墙角点云配准（main_3d_points 同款运动）实算成绩单</p>
            <dl class="inspect-grid">
              <div><dt>输入点云形状 / 小表尺寸</dt><dd>3 × ${ch6.case_3d.n_points} / 3×3 相关表 · 4×4 H</dd></div>
              <div><dt>预设三维偏移与横滚角</dt><dd>[+0.5, +2.0, -5.0m], roll=-10°</dd></div>
              <div><dt>配准前三维点均误差</dt><dd>${ch6.case_3d.err_before.toFixed(3)} m</dd></div>
              <div><dt>${ch6.case_3d.iters} 轮收敛后点均误差</dt><dd><strong>${ch6.case_3d.err_after.toFixed(3)} m</strong></dd></div>
            </dl>
          </div>`;
      } else {
        html += `
          <div class="inspect-card">
            <p class="inspect-title">${cur2d.title} 实算诊断指标</p>
            <dl class="inspect-grid">
              <div><dt>初始旋转角 / 杂波点数</dt><dd>${cur2d.init_yaw_deg >= 0 ? "+" : ""}${cur2d.init_yaw_deg}° / ${cur2d.outlier_indices.length} 个</dd></div>
              <div><dt>运行轮数 / 停机原因</dt><dd>${cur2d.iters} 轮 / ${cur2d.status === "converged" ? "正常收敛停机" : "改善量<0 止损退出"}</dd></div>
              <div><dt>真实墙面平均误差</dt><dd><strong>${cur2d.wall_rmse.toFixed(3)} m</strong></dd></div>
              <div><dt>最近邻表观平均距离</dt><dd>${cur2d.nn_mean_err.toFixed(3)} m</dd></div>
            </dl>
          </div>`;
      }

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
        if (idx === 0) state.answer = "wrong_pairs";
        else if (idx === 1) state.pickedId = DATA.chapter2_nn_hit_test.best_id;
        else if (idx === 2) state.answer = "rot_first";
        else if (idx === 3) state.answer = "tiny_2x2";
        else if (idx === 4) state.answer = "chain_mul";
        else if (idx === 5) state.prediction = "local_min_trap";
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
        state.stageKey = el.dataset.stage;
        renderLesson();
        break;
      case "ch1-lines":
        state.showLines = !state.showLines;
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
      case "ch2-reassoc":
        state.showReassoc = !state.showReassoc;
        renderLesson();
        break;

      // Chapter 3
      case "ch3-mode":
        state.mode = el.dataset.mode;
        renderLesson();
        break;
      case "ch3-answer":
        state.helpUsed = false;
        state.answer = el.dataset.value;
        renderLesson();
        break;

      // Chapter 4
      case "ch4-preset":
        state.presetIdx = Number(el.dataset.idx);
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

  // Direct canvas hit-testing in Chapter 2
  dom.sceneCanvas.addEventListener("mousemove", (ev) => {
    if (appState.mode !== "lesson" || appState.chapterIndex !== 1) {
      dom.sceneCanvas.style.cursor = "default";
      return;
    }
    const rect = dom.sceneCanvas.getBoundingClientRect();
    const hit = DRAW.hitTestChapter2(ev.clientX - rect.left, ev.clientY - rect.top);
    dom.sceneCanvas.style.cursor = hit ? "pointer" : "default";
  });

  dom.sceneCanvas.addEventListener("click", (ev) => {
    if (appState.mode !== "lesson" || appState.chapterIndex !== 1) return;
    const rect = dom.sceneCanvas.getBoundingClientRect();
    const hit = DRAW.hitTestChapter2(ev.clientX - rect.left, ev.clientY - rect.top);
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
