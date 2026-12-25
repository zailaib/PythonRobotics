/* Interactive state & six-chapter guided flow for the ICP Matching wireframe.
 * Zero persistence: no localStorage/sessionStorage writes; reload returns to Overview.
 */
(() => {
  "use strict";

  const DATA = window.ICP_MATCHING_WIREFRAME;
  const DRAW = window.IcpMatchingDraw;

  const RULE_STEPS = [
    "最近邻关联：argmin_j ||c_i - p_j|| 找临时搭档",
    "去质心解耦：减去 pm, cm 剥离平移偏差",
    "SVD 求刚体变换：R = (UVᵀ)ᵀ, t = pm - R·cm",
    "更新与判敛：更新点云与 H，检查 dError <= EPS",
  ];

  const CHAPTERS = [
    {
      id: "alternating_dance_worldview",
      shortTitle: "无名点云死锁与交替双人舞",
      title: "无名点云的“鸡生蛋”死锁：最近邻配对 + 刚体搬移交替双人舞",
      question: "走廊墙壁的 60 个激光反射点没有任何编号！不知道谁对应谁就没法算旋转平移，不知道旋转平移又没法找对应点——ICP 怎么破局？",
      hint: "依次点击“① 初始错位 (33.3%)”“② 第 4 轮中途 (53.3%)”“③ 第 9 轮收敛 (100%)”，观察橙色错配虚线如何一轮轮变成绿色真配对实线！",
      check: {
        prompt: "在第 13 课图优化 SLAM（Graph-Based SLAM）的真实激光雷达系统中，本课的 ICP 点云配准扮演什么核心角色？",
        options: [
          "用来代替路径规划器绕开动态障碍物",
          "充当感知前端（Scan Matching）：直接从相邻两帧或回环重逢帧的无标签激光点云中求出相对位姿变换 (R, T)，为后端位姿图生成里程计边与回环约束边",
          "只在贴满人工 RFID 射频标签的房间里才能运行",
        ],
        answer: 1,
        explanation:
          "前端 ICP 负责“从无名点云里提炼帧间相对边”，后端 Graph-SLAM 负责“把全历史边联立平差消除累积漂移”——二者合体正是现代激光 SLAM 的标准架构！",
      },
    },
    {
      id: "nearest_neighbor_hit_test",
      shortTitle: "画布点选：最近邻早期错配真相",
      title: "第一步（nearest_neighbor_association）：画布点选最近邻与“早期错配真相”",
      question: "放大走廊右下角 8 个点：当前蓝点云的拐角点 C3 尚未对齐——直接点击画布预测：第 1 轮 argmin 会把 C3 配给哪颗红点？",
      hint: "千万别用人类眼睛认“谁也是拐角”！拿尺子量一量 C3(0.74, -1.90) 离哪颗红点的欧氏直线距离最短？",
      check: {
        prompt: "查看源码 nearest_neighbor_association：若参考点云有 M 个点、当前点云有 N 个点，配对下标数组 indexes 长度是多少？允许多个蓝点同时连向同一颗红点吗？",
        options: [
          "不允许，代码内部用匈牙利算法强制一对一匹配",
          "indexes 长度为 N；每个蓝点各自独立执行 argmin 寻找离自己最近的红点，完全允许“多对一”关联（如首轮 C2 和 C3 同时连向 P2）",
          "一旦出现多对一程序就会抛出异常退出",
        ],
        answer: 1,
        explanation:
          "独立最近邻查找复杂度低且允许局部密度不均时的多对一牵引；随着点云整体靠近，重叠的多对一连线会自动散开对号入座！",
      },
    },
    {
      id: "centroid_decoupling",
      shortTitle: "去质心：平移与旋转完美解耦",
      title: "第二步上半场：为什么要先减质心（pm, cm）？平移与旋转的几何解耦",
      question: "svd_motion_estimation 开头四行先算双云质心 pm, cm 并各自减去——如果偷懒不减质心、直接绕世界原点 (0, 0) 旋转会闯什么祸？",
      hint: "先切换“① 原始双质心”→“② 减去各自质心”，再点一下“⚠️ 反例：不减质心绕原点硬转”看长力臂把蓝墙甩偏到哪去了！",
      check: {
        prompt: "对一组已配对点云 {p_i ↔ c_i} 最小化平方距离和 Σ ||p_i - (R·c_i + t)||²，先减去各自质心带来的核心数学好处是什么？",
        options: [
          "把点云点数砍掉一半以节省内存",
          "将原本耦合的“旋转 R + 平移 t”联合优化彻底解耦：先在零均值坐标下单独求出最优旋转 R，再由 t = pm - R·cm 一行减法直接还原最优平移",
          "让旋转计算不再需要正余弦或矩阵乘法",
        ],
        answer: 1,
        explanation:
          "展开平方和后交叉项因零均值 Σ p'_i = Σ c'_i = 0 自动消失，使原本三维/六维的耦合难题降维成纯旋转子问题！",
      },
    },
    {
      id: "svd_closed_form_rotation",
      shortTitle: "2×2 SVD 一步命中旋转谷底",
      title: "第二步下半场：互协方差 W 与 2×2 SVD 为什么能一步算出最优旋转 R？",
      question: "在第 13 课图优化里遇到旋转角 θ 得靠雅可比迭代多轮；为什么去质心且配对固定后，对 2×2 矩阵 W 做一次 SVD 就能一步直达全局最低点？",
      hint: "依次点击“-15°”“0°”“+12°”与“SVD 解析最优 +24° ★”，观察左下角能量曲线红点如何直接钉死谷底 0.000！",
      check: {
        prompt: "源码第 112 行写 R = (u @ vh).T。在极高噪声或退化共线点集下，正交阵 (u @ vh).T 的行列式可能等于 -1（变成镜像翻转而非真实物理旋转）。工程标准库（Umeyama 算法）如何防御？",
        options: [
          "把所有点坐标清零",
          "检查 d = det(V @ Uᵀ) 的符号：若 d = -1，则取 R = V · diag(1, ..., -1) · Uᵀ，保证输出矩阵严格属于特殊正交群 SO(2)/SO(3) 纯旋转",
          "禁止机器人向左转弯",
        ],
        answer: 1,
        explanation:
          "正交群 O(n) 包含旋转（det=+1）与反射（det=-1）两支；加上行列式符号修正即可在任意极端退化噪声下严守物理刚体旋转约束！",
      },
    },
    {
      id: "homogeneous_matrix_iterations",
      shortTitle: "多轮收敛与齐次矩阵 H 累乘",
      title: "多轮交替收敛轨迹与 3×3 齐次变换矩阵 H 累乘（update_homogeneous_matrix）",
      question: "每轮 SVD 只算出当前微步 (Rt, Tt)，程序怎样把 9 轮零碎小步攒成总变换矩阵 H？什么时候自动刹车停机？",
      hint: "逐个点击第 1 → 4 → 6 → 7 → 9 轮，观察第 6~7 轮越过临界点时配对率跳上 100% 以及右侧 3×3 矩阵 H 的变化！",
      check: {
        prompt: "查看仓库 icp_matching 第 54–56 行：除了 dError <= EPS 正常收敛与 MAX_ITER 上限外，代码专门在更新 H 之前写了 if dError < 0: break。这条分支起什么保护作用？",
        options: [
          "当误差下降太快时强行减速",
          "当本轮残差反而比上一轮变大（preError - error < 0）时立即终止跳出，防止错配振荡破坏已经累积在矩阵 H 中的变换结果",
          "强制算法至少跑满 100 轮",
        ],
        answer: 1,
        explanation:
          "源码注释明确写道 `# prevent matrix H changing, exit loop`：一旦检测到指标退步立即止损退出，保留上一轮有效 H。",
      },
    },
    {
      id: "boundaries_and_3d_extension",
      shortTitle: "局部极小值、外点与 3D 升级",
      title: "ICP 的能力边界与 3D 无缝升级：大转角局部极小值、杂波外点与立体点云",
      question: "如果两帧之间车突然掉头 135° 或闯入一群杂波噪点，ICP 会怎样翻车？为什么同一份代码一行不改就能直接配准 3D 激光点云？",
      hint: "完成预测后，依次切换“① 合理初值”“② +135° 局部极小陷阱”“③ 15% 杂波外点”与“④ 3D 点云无缝配准 (4×4 H)”！",
      check: {
        prompt: "在真实自动驾驶与移动机器人激光 SLAM 工程中，为了避开 ICP 的“大转角局部极小值”与“动态行人/局部遮挡外点拉偏”，标准工程组合拳是什么？",
        options: [
          "祈祷车辆永远只走直线且周围没有任何行人",
          "先用轮式里程计 / IMU 预积分提供靠谱初值把点云送入收敛盆地；配准时加入最大对应距离门限剔除外点、采用点到面距离（Point-to-Plane）或鲁棒核函数",
          "把收敛阈值 EPS 改大一万倍",
        ],
        answer: 1,
        explanation:
          "里程计给初值防局部极小 + 距离门限/鲁棒核防外点 + 后端 Graph-SLAM 全局回环平差，完美串起了从传感器点云到高精度全局地图的工业级全栈闭环！",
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
        presetIdx: 3, // Default highlight SVD optimal +24 deg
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
        feedback = `<div class="check-feedback">${callout("wrong", "<strong>再想一想：</strong>对照左侧最近邻连线、去质心坐标与 SVD 矩阵分解，可重选或点“先看解释”。")}</div>`;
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
      `<span class="rule-rail-title">ICP 主循环</span>` +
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
      kicker: "Scan Matching 核心范式 · 60 点室内走廊 + 立柱激光点云",
      title: "首轮 66.7% 连线找错人，照样在 9 轮交替迭代内实现 100% 精确贴合！",
      caption: "绿实线表示已连向物理同源点，橙虚线表示暂态就近错配。",
      legend: [
        { swatch: "swatch-ref", label: "参考帧点云 previous" },
        { swatch: "swatch-curr", label: "当前帧点云 current" },
        { swatch: "swatch-ok-pair", label: "同源正确配对" },
        { swatch: "swatch-wrong-pair", label: "首轮就近错配" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock("切换初始错位、中途拉近与收敛终态，观察配对正确率与总残差的良性正反馈闭环。");

    html += `
      <div class="preset-tabs three">
        <button class="preset-tab is-warn ${state.stageKey === "init" ? "is-active" : ""}" type="button" data-action="ch1-stage" data-stage="init">
          <span class="preset-tab-title">① 初始错位态</span>
          <span class="preset-tab-sub">正确率 ${ch1.init_match_pct}% · 162.0m</span>
        </button>
        <button class="preset-tab ${state.stageKey === "iter4" ? "is-active" : ""}" type="button" data-action="ch1-stage" data-stage="iter4">
          <span class="preset-tab-title">② 第 4 轮拉近</span>
          <span class="preset-tab-sub">正确率 53.3% · 85.3m</span>
        </button>
        <button class="preset-tab ${state.stageKey === "final" ? "is-active" : ""}" type="button" data-action="ch1-stage" data-stage="final">
          <span class="preset-tab-title">③ 第 9 轮终态</span>
          <span class="preset-tab-sub">正确率 100% · 0.000m!</span>
        </button>
      </div>

      <div class="toggle-row">
        <button class="toggle-pill ${state.showLines ? "is-active" : ""}" type="button" data-action="ch1-lines">
          ${state.showLines ? "✓ 显示最近邻配对连线 (绿=真搭档 / 橙=暂态错配)" : "显示最近邻配对连线"}
        </button>
      </div>

      <div class="inspect-card">
        <p class="inspect-title">60 点 2D 激光扫描配准实算账本（初偏 +1.8m, +2.4m, -18°）</p>
        <dl class="inspect-grid">
          <div><dt>初始总残差 / 最近邻距离和</dt><dd>${ch1.init_error.toFixed(2)} m / ${ch1.init_nn_error.toFixed(2)} m</dd></div>
          <div><dt>首轮 → 终轮真实配对率</dt><dd>${ch1.init_match_pct}% → <strong>${ch1.final_match_pct}%</strong></dd></div>
          <div><dt>收敛迭代轮数 (EPS=10⁻⁴)</dt><dd>${ch1.iterations} 轮 (终态误差 0.000m)</dd></div>
          <div><dt>恢复逆旋转角</dt><dd>+${ch1.recovered_yaw_deg.toFixed(2)}° (精确抵消 -18°!)</dd></div>
        </dl>
      </div>`;

    const answered = state.answer !== null;
    html += `
      <section class="panel-block">
        <p class="panel-label">交替迭代必要性判断</p>
        <p class="prompt">既然奇异值分解（SVD）是一步到位的精确数学公式，为什么 ICP 不能只做一次“找最近邻 + SVD 旋转平移”就收工？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.answer === "svd_approx" ? "is-wrong" : ""}" type="button" data-action="ch1-answer" data-value="svd_approx">因为 SVD 本身是近似算法，每次只能转 2°</button>
          <button class="choice ${answered ? "is-correct" : ""}" type="button" data-action="ch1-answer" data-value="wrong_pairs">因为点云还没对齐时，“欧氏最近的红点”大半找错了人（首轮 66.7% 错配）！第一轮 SVD 求出的只是这批“假想舞伴”下的最优解；每搬近一步重找最近邻，真搭档比例才会节节攀升直至 100%！</button>
        </div>
      </section>`;

    if (!answered) {
      html += `<div class="hint-row"><button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button></div>`;
    } else {
      const msg =
        "这就好比黑灯瞎火排队列：哪怕第一声口令大家就近抓错了旁边人的手，只要大伙整体往舞台中央挪一步，下一轮松手重抓时就能牵对真正的位置！";
      if (state.answer === "wrong_pairs") {
        html += state.helpUsed
          ? callout("neutral", `<strong>点对应关系随位姿更新而动态提纯。</strong>${msg}`)
          : callout("correct", `<strong>一语中的！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>SVD 本身对任意大角度都精确无误！真正需要迭代刷新的是“谁和谁配对”！</strong>${msg}`);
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
    const { ctx, width, height } = DRAW.prepareCanvas(dom.sceneCanvas);
    DRAW.drawChapter2(ctx, { x: 0, y: 0, w: width, h: height }, state);

    const ch2 = DATA.chapter2_nn_hit_test;
    const revealed = state.pickedId !== null;
    const cP2 = ch2.candidates[1];
    const cP3 = ch2.candidates[2];

    setScene({
      kicker: "nearest_neighbor_association 放大镜 · 8 点走廊拐角",
      title: "直接点击画布预测：蓝拐角点 C3 在第 1 轮会牵手 P2 还是真拐角 P3？",
      caption: "红实线为参考墙角 P0..P7，蓝虚线为偏左错位的当前扫描 C0..C7。",
      legend: [
        { swatch: "swatch-ref", label: "参考红点 P0..P7" },
        { swatch: "swatch-curr", label: "待关联蓝点 C0..C7" },
        { swatch: "swatch-ok-pair", label: "同源配对" },
        { swatch: "swatch-wrong-pair", label: "首轮就近错配" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock("直接点击画布上的候选红点 P1 / P2 / P3 / P5，体验纯欧氏最近邻“只看距离不看拐角形状”的真实行为。");

    html += `
      <div class="choice-row">
        ${ch2.candidates
          .map((c) => {
            let cls = "choice";
            if (revealed) {
              if (c.id === ch2.best_id) cls += " is-correct";
              else if (c.id === state.pickedId) cls += " is-wrong";
            }
            return `<button class="${cls}" type="button" data-action="ch2-pick" data-id="${c.id}">${c.label}</button>`;
          })
          .join("")}
      </div>`;

    if (!revealed) {
      html += `<div class="hint-row"><button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button></div>`;
    } else {
      const msg =
        `在尚未对齐的第 1 轮，<code>C3(0.74, -1.90)</code> 到南墙邻点 <code>P2(0.0, -2.0)</code> 的欧氏距离只有 <strong>${cP2.dist_m.toFixed(3)} m</strong>，而到它真正的物理孪生拐角 <code>P3(2.0, -2.0)</code> 有 <code>${cP3.dist_m.toFixed(3)} m</code>——因此 <code>np.argmin</code> 毫不犹豫选了 <strong>P2（暂时错配！）</strong>。但点开下方重关联开关：东墙 4 个竖点一致把蓝云往东拉过中线，第 3 轮 <code>C3</code> 就自动改牵真拐角 <code>P3</code>（<strong>8/8 全员归位</strong>）！`;

      if (state.pickedId === ch2.best_id) {
        html += state.helpUsed
          ? callout("neutral", `<strong>argmin 严格按当前欧氏距离就近指派。</strong>${msg}`)
          : callout("correct", `<strong>火眼金睛！没有被“拐角语义”迷惑！</strong>${msg}`);
      } else if (state.pickedId === "P3") {
        html += callout("wrong", `<strong>非常有代表性的直觉误区！人类认得出 P3 是真拐角，但 argmin 只拿尺子量距离：P2 (0.745m) 比 P3 (1.265m) 近得多！</strong><br>${msg}`);
      } else {
        html += callout("wrong", `<strong>${state.pickedId} 离 C3 超过 2.9 米，远不如脚边的 P2 (0.745m) 近！</strong><br>${msg}`);
      }

      html += `
        <div class="toggle-row">
          <button class="toggle-pill ${state.showReassoc ? "is-active" : ""}" type="button" data-action="ch2-reassoc">
            ${state.showReassoc ? "✓ 正在显示第 3 轮重关联：C3 已自动改牵真拐角 P3 (8/8 全绿!)" : "点击预览第 3 轮重关联：看 C3 如何自动抛弃 P2 改牵真拐角 P3 →"}
          </button>
        </div>

        <div class="inspect-card">
          <p class="inspect-title">查询点 C3 (0.739, -1.902) 到候选红点欧氏距离账本</p>
          <dl class="inspect-grid">
            ${ch2.candidates
              .map(
                (c) => `
              <div>
                <dt>${c.id} (${c.xy[0].toFixed(1)}, ${c.xy[1].toFixed(1)})${c.is_true_twin ? " [真拐角]" : ""}</dt>
                <dd>||C3 - ${c.id}|| = <strong>${c.dist_m.toFixed(3)} m</strong></dd>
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

  /* ---------- Chapter 3 ---------- */

  function renderChapter3(index, state) {
    dom.canvasWrap.classList.remove("is-tall");
    dom.sceneCanvas.style.cursor = "default";
    const { ctx, width, height } = DRAW.prepareCanvas(dom.sceneCanvas);
    DRAW.drawChapter3(ctx, { x: 0, y: 0, w: width, h: height }, state);

    const ch3 = DATA.chapter3_centroid;
    setScene({
      kicker: "svd_motion_estimation 上半场 · 质心平移与旋转解耦",
      title: "先把双云质心搬到 (0, 0) 重合消除平移，绝不能绕世界原点盲目硬转！",
      caption: "十字准星标记世界原点 (0, 0)，菱形标记点云质心。",
      legend: [
        { swatch: "swatch-ref", label: "参考点云 P / p_shift" },
        { swatch: "swatch-curr", label: "当前点云 C / c_shift" },
        { swatch: "swatch-aligned", label: "解耦恢复贴合点云" },
        { swatch: "swatch-centroid", label: "点云几何质心" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock("切换四组视图，直观对比“先减质心绕重心转”与“不减质心绕世界原点硬转”的天壤之别。");

    const modes = [
      { key: "raw", t: "① 原始点云与双质心", s: "pm 与 cm 相距 2.40m", warn: false },
      { key: "centered", t: "② 减去各自质心 ★", s: "共心 (0,0) 只剩纯旋转", warn: false },
      { key: "aligned", t: "③ 绕质心转 + 补平移 t", s: "t = pm - R·cm 完美重合", warn: false },
      { key: "wrong_origin", t: "⚠️ 反例：绕原点硬转", s: `长力臂甩偏 ${ch3.origin_rot_mean_err.toFixed(2)}m!`, warn: true },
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
        <p class="inspect-title">16 点走廊去质心解耦实算参数</p>
        <dl class="inspect-grid">
          <div><dt>参考质心 pm = mean(P)</dt><dd>(${ch3.pm[0].toFixed(3)}, ${ch3.pm[1].toFixed(3)})</dd></div>
          <div><dt>当前质心 cm = mean(C)</dt><dd>(${ch3.cm[0].toFixed(3)}, ${ch3.cm[1].toFixed(3)})</dd></div>
          <div><dt>最优平移 t = pm - R @ cm</dt><dd>(${ch3.t_opt[0].toFixed(3)}, ${ch3.t_opt[1].toFixed(3)})</dd></div>
          <div><dt>不减质心绕原点硬转误差</dt><dd>${ch3.origin_rot_mean_err.toFixed(3)} m (严重甩飞)</dd></div>
        </dl>
      </div>`;

    const answered = state.answer !== null;
    html += `
      <section class="panel-block">
        <p class="panel-label">平移恢复公式判断</p>
        <p class="prompt">算出最优旋转矩阵 <code>R</code> 之后，源码第 113 行写的是 <code>t = pm - (R @ cm)</code>，而不是直接拿两个质心相减 <code>pm - cm</code>。为什么要先给 <code>cm</code> 乘上 <code>R</code>？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.answer === "typo" ? "is-wrong" : ""}" type="button" data-action="ch3-answer" data-value="typo">多此一举，其实直接写 t = pm - cm 结果一模一样</button>
          <button class="choice ${answered ? "is-correct" : ""}" type="button" data-action="ch3-answer" data-value="rot_first">因为最终刚体变换式 c_new = R @ c + t 是先对原始点云绕世界原点旋转 R（这会把原质心 cm 一并转到新位置 R @ cm），然后再加平移向量 t 把 R @ cm 对齐到目标质心 pm！</button>
        </div>
      </section>`;

    if (!answered) {
      html += `<div class="hint-row"><button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button></div>`;
    } else {
      const msg =
        "把 <code>t = pm - R @ cm</code> 代回刚体变换式验证：<code>R @ c + (pm - R @ cm) = pm + R @ (c - cm)</code>——物理意义瞬间透明：<strong>先把点减质心归零、绕质心纯旋转 <code>R</code>，再搬去目标质心 <code>pm</code></strong>！";
      if (state.answer === "rot_first") {
        html += state.helpUsed
          ? callout("neutral", `<strong>先旋转后平移决定了 t = pm - R·cm。</strong>${msg}`)
          : callout("correct", `<strong>推导严丝合缝！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>看看本例数字：pm - cm = (-1.56, -1.83)，而真正的 t = (-0.93, -3.81)，差了整整两米！因为旋转 R 改变了 cm 的位置！</strong>${msg}`);
      }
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

    const ch4 = DATA.chapter4_svd;
    setScene({
      kicker: "svd_motion_estimation 下半场 · 正交普氏问题 (Orthogonal Procrustes)",
      title: "不求偏导不迭代：2×2 矩阵 W 经奇异值分解 R = (UVᵀ)ᵀ 一步锁定能量谷底！",
      caption: "左侧拨动试探角观察残差碗底，右侧展示源码第 109-112 行的实算矩阵。",
      legend: [
        { swatch: "swatch-ref", label: "零均值目标点 p_shift" },
        { swatch: "swatch-curr", label: "试探旋转点 R(θ)·c_shift" },
        { swatch: "swatch-aligned", label: "SVD 最优解 (+24°)" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock("切换四个试探旋转角对照左下角能量抛物碗与右侧 SVD 实算矩阵，理解闭式最优旋转解。");

    const btns = [
      { idx: 0, t: "① 试探 -15°", s: "误差 338.2 (反偏)" },
      { idx: 1, t: "② 试探 0°", s: "误差 131.2 (原位)" },
      { idx: 2, t: "③ 试探 +12°", s: "误差 33.2 (半程)" },
      { idx: 3, t: "④ SVD 解 +24° ★", s: "误差 0.000 (谷底!)" },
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
        <p class="panel-label">矩阵维度奇迹判断</p>
        <p class="prompt">假设一台高线束激光雷达一帧扫回了 <strong>100,000 个二维点</strong>（<code>c_shift</code> 形状为 <code>2 × 100000</code>），那么互协方差矩阵 <code>W = c_shift @ p_shift.T</code> 做 SVD 分解时的矩阵大小是多少？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.answer === "huge_mat" ? "is-wrong" : ""}" type="button" data-action="ch4-answer" data-value="huge_mat">100,000 × 100,000 的超巨型矩阵，根本算不动</button>
          <button class="choice ${answered ? "is-correct" : ""}" type="button" data-action="ch4-answer" data-value="tiny_2x2">永远只是 2 × 2（3D 点云也永远只是 3 × 3）！因为 (2 × N) 乘以 (N × 2) 把十万个点的信息全部浓缩进了 4 个数字里，SVD 分解耗时不到一微秒！</button>
        </div>
      </section>`;

    if (!answered) {
      html += `<div class="hint-row"><button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button></div>`;
    } else {
      const msg =
        "无论点云有 10 个点还是 100 万个点，<code>W</code> 的尺寸只取决于空间维数（<code>2×2</code> 或 <code>3×3</code>）！整个 ICP 每轮真正的算力大头其实在第 1 步找最近邻（工程中用 KD-Tree 将 <code>O(N²)</code> 加速到 <code>O(N log N)</code>）。";
      if (state.answer === "tiny_2x2") {
        html += state.helpUsed
          ? callout("neutral", `<strong>W 维度恒为 d×d，与点数 N 无关。</strong>${msg}`)
          : callout("correct", `<strong>维度算得太准了！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>注意乘法顺序：(2×N) @ (N×2) = 2×2！十万维在中间内积求和消掉啦！</strong>${msg}`);
      }

      html += deepDiveHtml(
        "再深入一点：三行推导为什么 min ||P' - R·C'||² 等价于 R = V Uᵀ",
        "展开平方范数：<code>Σ ||p'_i - R c'_i||² = Σ ||p'_i||² + Σ ||c'_i||² - 2 Σ p'_iᵀ R c'_i</code>。前两项是点集自身长度平方和（正交旋转不改变向量长度，与 <code>R</code> 无关！），故最小化残差完全等价于<strong>最大化相关性迹</strong> <code>tr(P'ᵀ R C') = tr(R · C' P'ᵀ) = tr(R W)</code>。代入 <code>W = U Σ Vᵀ</code> 得 <code>tr(R U Σ Vᵀ) = tr(Σ · Vᵀ R U)</code>；由于正交阵元素不超过 1，当且仅当 <code>Vᵀ R U = I</code> 即 <code>R = V Uᵀ = (U Vᵀ)ᵀ</code> 时达到全局最大值 <code>σ₁ + σ₂</code>！"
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
      kicker: "icp_matching 主循环全追踪 · update_homogeneous_matrix 齐次矩阵累乘",
      title: "逐轮推进 iter = 1 → 9：见证第 6~7 轮跨过临界点，配对率冲上 100% 锁定 H！",
      caption: "右上卡片实时展示当前累积的 3×3 齐次变换矩阵 H 与收敛判据 dError。",
      legend: [
        { swatch: "swatch-ref", label: "参考走廊点云" },
        { swatch: "swatch-curr", label: "迭代中点云" },
        { swatch: "swatch-ok-pair", label: "已配准真实搭档" },
        { swatch: "swatch-wrong-pair", label: "尚未配准临时连线" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock("按迭代轮次逐步回放点云贴合与 3×3 齐次矩阵 H 更新，理解齐次坐标封装与停机条件。");

    const stepBtns = [
      { idx: 0, t: "第 1 轮", s: "配准 33.3% · 162.0m" },
      { idx: 3, t: "第 4 轮", s: "配准 53.3% · 85.3m" },
      { idx: 5, t: "第 6 轮", s: "配准 98.3% · 11.8m" },
      { idx: 6, t: "第 7 轮", s: "配准 100% · 0.21m" },
      { idx: 8, t: "第 9 轮 (停机)", s: "dError=0 <= EPS" },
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
        <p class="panel-label">齐次变换矩阵作用判断</p>
        <p class="prompt">源码 <code>update_homogeneous_matrix</code> 把 <code>2×2</code> 旋转 <code>Rt</code> 和 <code>2×1</code> 平移 <code>Tt</code> 拼进一块 <code>3×3</code> 齐次矩阵 <code>H = [[Rt, Tt], [0, 0, 1]]</code>（3D 时为 <code>4×4</code>）。为什么要多加最后一行 <code>[0, 0, 1]</code>？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.answer === "padding" ? "is-wrong" : ""}" type="button" data-action="ch5-answer" data-value="padding">只是为了凑成 3 的倍数好看，没有任何代数作用</button>
          <button class="choice ${answered ? "is-correct" : ""}" type="button" data-action="ch5-answer" data-value="chain_mul">把“矩阵乘旋转 + 向量加平移”两种运算统一成单一的矩阵乘法！在齐次坐标 [x, y, 1]ᵀ 下，连续 9 轮的零碎刚体变换只需一路矩阵连乘就能合成总变换 (R, T)！</button>
        </div>
      </section>`;

    if (!answered) {
      html += `<div class="hint-row"><button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button></div>`;
    } else {
      const msg =
        `到第 ${ch5.iterations} 轮收敛停机时，从齐次阵左上角切片 <code>H[0:-1, 0:-1]</code> 即得总旋转 <code>R</code>（精确恢复 <code>+18.00°</code>），右上角列切片 <code>H[0:-1, -1]</code> 即得平移向量！`;
      if (state.answer === "chain_mul") {
        html += state.helpUsed
          ? callout("neutral", `<strong>齐次坐标让 SE(2)/SE(3) 刚体变换群闭合于矩阵乘法。</strong>${msg}`)
          : callout("correct", `<strong>机器人学基础功底扎实！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>这正是机器人运动学最经典的齐次坐标技巧——把仿射乘加变成纯矩阵连乘！</strong>${msg}`);
      }

      html += deepDiveHtml(
        "再深入一点：左乘 H_step @ Hin 与仓库右乘 Hin @ H 的坐标系约定细节",
        "细读源码第 50 行与第 84 行有个值得留意的工程细节：点云在世界系下按 <code>C_k = R_k C_{k-1} + T_k</code> 逐步更新，严格对应世界系左乘复合 <code>H_total = H_k @ ... @ H_1</code>（总平移 <code>R_2 T_1 + T_2</code>）；仓库第 84 行写为 <code>Hin @ H</code>（二维下旋转块 <code>R_1 R_2 = R_2 R_1</code> 完全相等，仅平移项按局部系顺序复合）。实际接入位姿图后端时，直接取左乘复合或由初末质心 <code>pm_0 - R_total @ cm_0</code> 即可无偏提取精确全局平移！"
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
        <p class="eyebrow">仓库 SLAM 全目录五课大满贯收束 · 规则卡</p>
        <h2 id="summary-title">ICP 点云配准的四句话</h2>
        <ol class="summary-list">
          <li><strong>交替破死锁：</strong>固定位姿用 <code>argmin</code> 找欧氏最近邻临时搭档，固定搭档用 SVD 解刚体运动，搬近重配直至 <code>dError &le; EPS</code>。</li>
          <li><strong>去质心解耦：</strong>先减双云质心 <code>pm, cm</code> 将平移与旋转彻底剥离，求出旋转 <code>R</code> 后由 <code>t = pm - R·cm</code> 一步还原平移。</li>
          <li><strong>SVD 通吃 2D/3D：</strong>互协方差 <code>W = c_shift @ p_shift.T</code> 恒为 <code>d×d</code> 小矩阵，<code>R = (UVᵀ)ᵀ</code> 无需迭代一步命中谷底，同一份代码原生支持 2D 与 3D 点云！</li>
          <li><strong>初值与鲁棒护航：</strong>大转角易陷错咬局部极小值，遮挡/杂波外点会拉偏质心——工程上由里程计给初值、配距离门限抗外点，再把相对边送入 <strong>Graph-Based SLAM</strong> 全局平差。</li>
        </ol>
        <p class="next-lesson">
          <strong>下一步推荐：</strong>前往 <a class="inline-link" href="../dwa/index.html" data-external="true">15. DWA 动态窗口局部避障</a> 解锁速度空间实时避障规划！<br>
          <strong>平台已上线 15 门交互课全地图：</strong><br>
          • 路径规划与避障：<a class="inline-link" href="../dijkstra/index.html" data-external="true">1. Dijkstra</a> → <a class="inline-link" href="../a-star/index.html" data-external="true">2. A*</a> · <a class="inline-link" href="../rrt/index.html" data-external="true">5. RRT</a> → <a class="inline-link" href="../rrt-star/index.html" data-external="true">6. RRT*</a> · <a class="inline-link" href="../dwa/index.html" data-external="true">15. DWA 动态窗口</a><br>
          • 路径跟踪：<a class="inline-link" href="../pure-pursuit/index.html" data-external="true">3. Pure Pursuit</a> → <a class="inline-link" href="../stanley/index.html" data-external="true">4. Stanley</a><br>
          • 定位与建图：<a class="inline-link" href="../ekf/index.html" data-external="true">7. EKF 定位</a> → <a class="inline-link" href="../particle-filter/index.html" data-external="true">8. 粒子滤波</a> → <a class="inline-link" href="../lidar-to-grid-map/index.html" data-external="true">9. 激光雷达栅格建图</a><br>
          • SLAM 全栈：<a class="inline-link" href="../ekf-slam/index.html" data-external="true">10. EKF-SLAM</a> → <a class="inline-link" href="../fastslam1/index.html" data-external="true">11. FastSLAM 1.0</a> → <a class="inline-link" href="../fastslam2/index.html" data-external="true">12. FastSLAM 2.0</a> → <a class="inline-link" href="../graph-slam/index.html" data-external="true">13. 图优化 SLAM</a> → <strong>14. ICP 点云配准（本课）</strong>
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
        ? "main_3d_points() 等轴测立体实算 · 3×3 SVD 与 4×4 齐次矩阵"
        : "ICP 真实工程边界实验 · 收敛盆地与外点鲁棒性",
      title: is3d
        ? "同一份 icp_matching 代码一行不改：45 点 3D 房间墙角 7 轮归零配准！"
        : "+135° 大初偏陷入十字错咬局部极小 (13.48m) · 15% 外点把好墙拽偏 1.53m！",
      caption: is3d
        ? "三维点云形状为 (3, 45)，自动触发 3×3 SVD 与 4×4 齐次矩阵累乘。"
        : "灰点为初始错位点云，红点为参考墙面，橙/绿点为 ICP 终止结果。",
      legend: is3d
        ? [
            { swatch: "swatch-ref", label: "3D 参考点云 (3×45)" },
            { swatch: "swatch-curr", label: "3D 初始偏移点云" },
            { swatch: "swatch-aligned", label: "3D 配准收敛点云" },
          ]
        : [
            { swatch: "swatch-ref", label: "参考走廊红点" },
            { swatch: "swatch-aligned", label: "成功贴合点云" },
            { swatch: "swatch-wrong-pair", label: "错锁/拉偏终态" },
            { swatch: "swatch-outlier", label: "无匹配杂波外点" },
          ],
    });

    let html = questionHtml(index);
    html += purposeBlock("先预测大初始偏航角 (+135°) 下的配准结局，再自由切换局部极小值、杂波外点与 3D 立体点云实验。");

    if (!revealed) {
      html += `
        <section class="panel-block">
          <p class="panel-label">先预测再揭示</p>
          <p class="prompt">刚才初始转角为 <code>-18°</code> 时 ICP 9 轮完美归零；如果两帧之间机器人猛转了 <strong><code>+135°</code></strong>（无里程计初值辅助直接盲配），ICP 会怎样？</p>
          <div class="choice-row stacked">
            <button class="choice" type="button" data-action="ch6-predict" data-value="global_always">SVD 是解析最优解，不管初始转了 135° 还是 180°，多迭代几轮照样 100% 归零</button>
            <button class="choice" type="button" data-action="ch6-predict" data-value="local_min_trap">掉进局部极小值陷阱！大角度倒置下南墙就近吸住东墙、东墙吸住南墙，两面墙“十字错咬”卡死在十几米偏差处无法自拔！</button>
          </div>
        </section>
        <div class="hint-row">
          <button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button>
        </div>`;
    } else {
      const msg =
        "实测揭晓：<code>+135°</code> 大初偏下，贪心最近邻把两面垂直墙壁张冠李戴交叉吸死，第 5 轮即因 <code>dError &lt; 0</code> 抱死退出，墙面残余误差高达 <strong>13.476 m</strong>！再切换到 <code>③ 15% 杂波外点</code> 可见 9 颗无对应噪点强把整面墙拽偏 <strong>1.534 m</strong>；而切到 <code>④ 3D 点云无缝配准</code>，同一份代码自动升维为 <code>3×3</code> SVD 与 <code>4×4</code> 齐次矩阵，7 轮即将三维误差从 <code>5.78 m</code> 压至 <strong>0.000 m</strong>！";
      if (state.prediction === "local_min_trap") {
        html += state.helpUsed
          ? callout("neutral", `<strong>ICP 属于非凸局部优化，必须在收敛盆地内启动。</strong>${msg}`)
          : callout("correct", `<strong>洞察敏锐！一眼看透局部非凸本质！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>看左侧橙色点云！两面墙十字错咬彻底卡死在 13.48m 误差处啦！SVD 只保单步配对最优，保不了错配全局最优！</strong>${msg}`);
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
            <p class="inspect-title">3D 立体点云配准（main_3d_points 同款运动）实算成绩单</p>
            <dl class="inspect-grid">
              <div><dt>输入点云形状 / 矩阵维数</dt><dd>3 × ${ch6.case_3d.n_points} / 3×3 SVD · 4×4 H</dd></div>
              <div><dt>预设刚体偏移</dt><dd>[+0.5, +2.0, -5.0m], roll=-10°</dd></div>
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
              <div><dt>运行轮数 / 退出状态</dt><dd>${cur2d.iters} 轮 / ${cur2d.status === "converged" ? "正常收敛" : "dError<0 止损退出"}</dd></div>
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
