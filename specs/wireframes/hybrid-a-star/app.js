/* ============================================================================
 * Hybrid A* Path Planning Interactive Lesson Wireframe — Controller & Pedagogy
 * Strict zero-persistence session state; Chinese-only UI; genuine repo data.
 * ============================================================================ */

(function () {
  "use strict";

  const DATA = window.HYBRID_ASTAR_WIREFRAME;
  const DRAW = window.HYBRID_ASTAR_DRAW;

  function f2(v) {
    return (Math.round((Number(v) + 1e-9) * 100) / 100).toFixed(2);
  }

  const RULE_STEPS = [
    "2D 反向 Dijkstra 预计算绕障场 h_dp",
    "弹出最小 f = g + H·h_dp 三维体素节点",
    "试探 Reeds-Shepp 无碰撞解析直连入库",
    "42 条 3.0m 圆弧扩展 + 气泡/矩形双级判碰",
  ];

  const CHAPTERS = [
    {
      title: "三维体素抽屉与连续真实车姿",
      question:
        "普通栅格 A* 强迫节点落在格点中心导致轨迹断成锯齿；如果不分格，连续车姿又无穷无尽——Hybrid A* 怎样鱼与熊掌兼得？",
      hint: "把 (2m × 2m × 15°) 三维网格只当作查重用的“抽屉编号”，抽屉里存放并向下传递的始终是精确浮点车姿 (x, y, φ)！",
      check: {
        prompt:
          "阅读源码 hybrid_a_star.py 的 calc_index(node, c)：算法是用哪几个维度合成 openList / closedList 的唯一体素哈希键的？",
        options: [
          "只用二维网格下标 (x_index, y_index)，不管车头朝向",
          "由 (yaw_index, y_index, x_index) 三维离散索引线性编码：(yaw_ind - min_yaw)·Xw·Yw + (y_ind - min_y)·Xw + (x_ind - min_x)——因此同一位置朝东和朝北的车分属不同体素，互不覆盖！",
          "把浮点坐标四舍五入到小数点后六位拼成字符串",
        ],
        answer: 1,
        explanation:
          "车头朝向决定了阿克曼汽车下一步能往哪拐！把航向角按 15° 切成 24 个桶并入三维体素键，既保留了不同入弯角度的探索能力，又将状态总数严格限制在 Xw × Yw × 24 以内。",
      },
    },
    {
      title: "42 条圆弧基元与双级车体判碰",
      question:
        "为什么每步运动基元的圆弧长度偏偏定为 1.5 × XY_GRID = 3.0 m？面对上千个障碍点，怎样避免每走 0.1 m 都做昂贵的旋转矩形碰撞检测？",
      hint: "边长 2.0m 正方形网格的对角线长 2√2 ≈ 2.83m；外接气泡圆半径 BUBBLE_R = 2.372m 可用 KDTree 在 O(1) 内筛除绝大部分宽敞区域。",
      check: {
        prompt:
          "在 car.py 的 check_car_collision 中，“气泡外接圆 + 局部车体矩形框”两级碰撞检测是如何分工协作的？",
        options: [
          "只要障碍点落入 BUBBLE_R 气泡圆就直接判为撞车，不需要矩形精检",
          "先以车体中心（后轴前 1.15m）查半径 2.372m 的 KDTree 气泡圆；若 0 个障碍点则 O(1) 秒放行，仅当圆内有点时才旋转到车体系检验 [-1.0, 3.3] × [-1.0, 1.0] 矩形——兼顾十倍提速与窄库毫米级精度！",
          "先做矩形精检，再做气泡圆粗检",
        ],
        answer: 1,
        explanation:
          "宽敞过道里超半数基元（21/42）在第一级就以 0 点秒过；而在贴近隔墙角时，第二级局部矩形精检又成功救回了 10 条擦边安全弧线，绝不因圆形保守膨胀而堵死窄车位！",
      },
    },
    {
      title: "二维反向 Dijkstra 绕障启发场 h_dp",
      question:
        "在 60×60 m 双挡板迷宫中，如果直接拿欧氏直线距离当启发式 h，三维搜索树会发生什么灾难？反向 2D Dijkstra 怎样一举提速上百倍？",
      hint: "对比左侧橙色欧氏盲搜点云（卡在 x=20 墙后打转 3,736 次）与彩色 h_dp 水流势场（顺势北上绕墙仅展开 32 次）！",
      check: {
        prompt:
          "dynamic_programming_heuristic.py 在跑反向 2D Dijkstra 前按什么半径膨胀障碍物？若某三维节点落入该膨胀区（ind not in h_dp），calc_cost 怎么处理？",
        options: [
          "完全不膨胀障碍物；遇到不在字典里的格子直接置 h = 0",
          "按整车气泡半径 rr = car.BUBBLE_R (2.372 m) 膨胀二维障碍网格；若 ind not in h_dp，calc_cost 返回 n.cost + 999999999 巨额惩罚将其压入队列最底端，防止往窄死角硬钻！",
          "抛出异常终止整个规划程序",
        ],
        answer: 1,
        explanation:
          "2D 网格分辨率为 2.0m 且无航向维，跑完整张 30×30 反向 Dijkstra 耗时不到 1 毫秒，却替昂贵的三维非完整搜索提前探明了全部墙体绕行拓扑！",
      },
    },
    {
      title: "画布点选预测：多维代价 f = g + H·h_dp",
      question:
        "实车泊车既怕绕远，更怕在过道里频繁挂倒挡搓车、原地猛甩方向盘！在分叉口 (8.0, 14.2, +32°) 的 4 个候选车姿中，优先队列会先弹出谁？",
      hint: "直接点击画布上的 4 条圆弧查看对账单：留意 SB_COST = 100 的换挡重罚，以及候选 D 虽然 h_dp 更小却因猛打右满舵吃下的变舵惩罚！",
      check: {
        prompt:
          "如果把源码中的换向惩罚 SB_COST = 100.0 与转角变化惩罚 STEER_CHANGE_COST = 5.0 全部改成 0.0，规划出的轨迹会出现什么典型工程毛病？",
        options: [
          "轨迹会变得更加平顺丝滑",
          "搜索树在过道推进时极易出现“前进 3m → 倒退 3m → 再前进”的高频换挡顿挫，以及相邻步方向盘从左打死瞬间甩到右打死的曲率锯齿，导致实车转向机与控制器无法跟踪！",
          "车速会自动翻倍",
        ],
        answer: 1,
        explanation:
          "这正是第 4 章候选 D（f=71.19）惜败于候选 A（f=70.74）、候选 C（f=176.72）因挂倒挡直接垫底的原因——工程代价函数把“老司机的平顺驾驶习惯”编码进了数学公式！",
      },
    },
    {
      title: "临门一脚：Reeds-Shepp 解析冲刺入库",
      question:
        "体素网格足足有 2.0 m × 15° 那么粗，每步圆弧又固定走 3.0 m——Hybrid A* 为什么最终能分毫不差地停进 (24.00, 4.00, +90.0°) 车位正中心？",
      hint: "依次点击第 1~4 幕：每弹出一个节点就调用第 19 课 rs.calc_paths 试探直连终点，一旦无碰撞立刻精确接管收官！",
      check: {
        prompt:
          "为什么 Hybrid A* 每从优先队列弹出一个节点就尝试 update_node_with_analytic_expansion，而不是等离散圆弧自己踩中目标格？",
        options: [
          "因为离散圆弧根本没有倒车功能",
          "一举两得：① 彻底消除 (2m, 15°) 栅格量化与 3m 定长步距造成的末端凑位误差，零误差命中连续目标位姿；② 一旦绕过障碍视野打通（第 15 步）立即提前终止搜索，指数级剪掉车位口密集揉库分支！",
          "只是为了在屏幕上多画几条虚线",
        ],
        answer: 1,
        explanation:
          "前端靠离散体素搜索解决 NP-hard 绕障拓扑，末端靠闭合解析曲线解决连续两点边值（BVP）精确入库——这就是 Hybrid A* 联姻图搜索与微分几何的最高妙处！",
      },
    },
    {
      title: "H_COST 权衡实验与 20 课全栈大合龙",
      question:
        "把启发式权重 H_COST 从默认的 5 改小到 1 或改大到 15，搜索开销与入库轨迹会怎样变化？学完本课后，20 门核心算法如何串成一台完整自动驾驶汽车？",
      hint: "回顾第 2 课加权 A*：H_COST 越小越接近精细全局最优但展开节点激增；H_COST 过大则贪心斜扑库口被迫绕大圈补救！",
      check: {
        prompt:
          "将一台自主泊车无人车从“上电感知”到“稳稳停入车位”拆成完整软件栈，本平台 20 门课程是如何上下游无缝咬合的？",
        options: [
          "20 个算法互不相干，随便挑一个就能独立完成建图、避障和底盘控制",
          "全栈闭环：① 建图与定位（7.EKF / 8.粒子滤波 / 9.激光栅格图 / 10~14.SLAM 全家桶）构建车库障碍图并实时输出车姿；② 势场与非完整规划（1.Dijkstra 提供 h_dp 势场，18.Dubins → 19.Reeds-Shepp → 20.Hybrid A* 规划带尖点正倒避障轨迹）；③ 闭环控制（15.DWA 动态避障，3.PP → 4.Stanley → 16.LQR → 17.MPC 在尖点自动刹停挂倒挡精准控车入库）！",
          "只需要栅格建图而不需要任何定位与控制器",
        ],
        answer: 1,
        explanation:
          "恭喜通关全部 20 门核心算法导学！从栅格最短路到概率滤波、SLAM 建图、局部避障、最优预测控制，再到非完整自动泊车，你已完整掌握现代自主移动机器人的核心算法骨架！",
      },
    },
  ];

  function createInitialChapterStates() {
    return [
      {
        planMode: "hybrid",
        voxelZoom: false,
        answer: null,
        helpUsed: false,
        hintOpen: false,
        checkChoice: null,
        checkRevealed: false,
      },
      {
        subMode: "fan42",
        poseIdx: 1,
        answer: null,
        helpUsed: false,
        hintOpen: false,
        checkChoice: null,
        checkRevealed: false,
      },
      {
        heurMode: "dp",
        showHeatmap: true,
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
        stageIdx: 2,
        sceneMode: "garage",
        answer: null,
        helpUsed: false,
        hintOpen: false,
        checkChoice: null,
        checkRevealed: false,
      },
      {
        prediction: null,
        caseKey: "default_std",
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
    modeButtons: Array.from(document.querySelectorAll(".mode-tab")),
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
            <span class="roadmap-question">${ch.question}</span>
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
    return [1, 3, 0, 1, 2, 1][chapterIdx] ?? 0;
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
            "<strong>再想一想：</strong>结合左侧三维体素、启发式热力场或解析冲刺提示重试一次，也可直接查看解析。"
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

    setScene({
      kicker: "混合状态空间 · 离散三维体素 (ix, iy, iyaw) 挂靠连续真实车姿 (x, y, φ)",
      title: state.voxelZoom
        ? "放大单个三维体素 [6,8]×[10,12]m × [67.5°,82.5°]：连续坐标不吸附，同抽屉择优剪枝"
        : "双车位隔墙泊车 (6,4,+90°) → (24,4,+90°)：三种规划器同场对比",
      caption: "切换规划器或打开三维体素放大镜，观察连续圆弧与离散网格如何共生。",
      legend: [
        { swatch: "swatch-fwd", label: "前进绕障轨迹 (+)" },
        { swatch: "swatch-rev", label: "倒车入库轨迹 (-)" },
        { swatch: "swatch-tree", label: "3D 搜索圆弧树" },
        { swatch: "swatch-warn", label: "碰撞 / 姿态错误对照" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock(
      "对比传统 2D 栅格折线、无避障 Reeds-Shepp 与 Hybrid A*，再放大单个体素看清“混合”二字的真谛。"
    );

    html += `
      <div class="preset-tabs three">
        <button class="preset-tab ${!state.voxelZoom && state.planMode === "hybrid" ? "is-active" : ""}" type="button" data-action="ch1-plan" data-mode="hybrid">
          <span class="preset-tab-title">① Hybrid A* ★</span>
          <span class="preset-tab-sub">15 节点 · 37.54m 完美入库</span>
        </button>
        <button class="preset-tab ${!state.voxelZoom && state.planMode === "grid2d" ? "is-active" : ""}" type="button" data-action="ch1-plan" data-mode="grid2d">
          <span class="preset-tab-title">② 2D 栅格最短路</span>
          <span class="preset-tab-sub">折角断崖 + 车头朝反!</span>
        </button>
        <button class="preset-tab is-warn ${!state.voxelZoom && state.planMode === "blind_rs" ? "is-active" : ""}" type="button" data-action="ch1-plan" data-mode="blind_rs">
          <span class="preset-tab-title">③ 纯 Reeds-Shepp</span>
          <span class="preset-tab-sub">24.46m · 横穿隔墙撞车!</span>
        </button>
      </div>

      <div class="toggle-row">
        <button class="toggle-pill ${!state.voxelZoom ? "is-active" : ""}" type="button" data-action="ch1-zoom" data-zoom="full">全局双车位车库对照</button>
        <button class="toggle-pill ${state.voxelZoom ? "is-active" : ""}" type="button" data-action="ch1-zoom" data-zoom="voxel">放大观察三维体素剪枝细节 🔍</button>
      </div>

      <section class="panel-block">
        <p class="panel-label">混合状态本质判断</p>
        <p class="prompt">在 <code>hybrid_a_star.py</code> 中，节点既计算离散索引 <code>x_index = round(x / 2.0)</code>，又保存浮点列表 <code>x_list, y_list, yaw_list</code>。当从父节点展开下一层子节点时，圆弧从哪里起步？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.answer === "continuous_keep" ? "is-correct" : ""}" type="button" data-action="ch1-answer" data-value="continuous_keep">严格从父节点的真实连续末端位姿 (x_list[-1], y_list[-1], yaw_list[-1]) 继续平滑积分！离散索引仅作“抽屉号”用于归并淘汰同一体素内代价更高的后来车姿！</button>
          <button class="choice ${state.answer === "snap_grid" ? "is-wrong" : ""}" type="button" data-action="ch1-answer" data-value="snap_grid">每走完一步都把车辆强行瞬移吸附回 (2·x_index, 2·y_index) 网格正中心</button>
        </div>
      </section>`;

    if (state.answer === null) {
      html += `
        <div class="hint-row">
          <button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button>
        </div>`;
    } else {
      const msg =
        "点开上方<strong>“放大观察三维体素剪枝细节”</strong>一目了然：<code>(7.12, 11.38, 76.4°)</code> 压根不在网格中心 <code>(7.0, 11.0)</code> 上，但它稳稳占住了 <code>(ix=3, iy=5, iyaw=5)</code> 这只三维抽屉并继续吐出光滑子圆弧；后到的 <code>(6.48, 10.62, 71.2°)</code> 落进同一抽屉且 <code>g = 11.85 &gt; 9.42</code>，当场剪枝——既保住了阿克曼曲线 C¹ 光滑性，又彻底封死了指数爆炸！";
      if (state.answer === "continuous_keep") {
        html += state.helpUsed
          ? callout("neutral", `<strong>离散体素只管查重剪枝，轨迹生长全程保持连续浮点位姿。</strong>${msg}`)
          : callout("correct", `<strong>一语道破“Hybrid”的灵魂！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>一旦硬拽回网格中心，整条路线就会出现横向瞬移断崖，汽车根本开不了！</strong>${msg}`);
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

    const ch2 = DATA.chapter2_primitives;

    setScene({
      kicker: "42 条阿克曼运动基元 & car.py 两级车体防撞流水线",
      title:
        state.subMode === "fan42"
          ? `锚点 (6.6, 10.6, +38°) 发出的 42 条 3.0m 圆弧：21 秒过 / 10 精检挽救 / 11 撞墙`
          : `两级判碰显微镜：${ch2.collision_poses[state.poseIdx].label}`,
      caption: "切换“42 基元扇面”与“两级判碰显微镜”，检验 BUBBLE_R 与局部矩形框。",
      legend: [
        { swatch: "swatch-fwd", label: "气泡 0 点秒过 (21)" },
        { swatch: "swatch-amber", label: "气泡报警·矩形挽救 (10)" },
        { swatch: "swatch-warn", label: "真实撞墙淘汰 (11)" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock(
      "理解弧长 3.0m > 2√2 的跨格设计，并亲手切换三种车姿观察 KDTree 气泡圆粗筛与局部矩形精筛。"
    );

    html += `
      <div class="toggle-row">
        <button class="toggle-pill ${state.subMode === "fan42" ? "is-active" : ""}" type="button" data-action="ch2-sub" data-mode="fan42">① 观察 42 条圆弧三色判碰簇</button>
        <button class="toggle-pill ${state.subMode === "two_stage" ? "is-active" : ""}" type="button" data-action="ch2-sub" data-mode="two_stage">② 切换三车姿检验两级判碰 🔍</button>
      </div>`;

    if (state.subMode === "two_stage") {
      html += `
        <div class="preset-tabs three">
          ${ch2.collision_poses
            .map(
              (cp, idx) => `
            <button class="preset-tab ${idx === 2 ? "is-warn" : ""} ${state.poseIdx === idx ? "is-active" : ""}" type="button" data-action="ch2-pose" data-idx="${idx}">
              <span class="preset-tab-title">${cp.label.split(" (")[0]}</span>
              <span class="preset-tab-sub">圈内 ${cp.nearby_obs_count} 点 · ${cp.rect_safe ? "安全 ✓" : "碰撞 ✕"}</span>
            </button>`
            )
            .join("")}
        </div>`;
    }

    html += `
      <section class="panel-block">
        <p class="panel-label">跨格步长几何判断</p>
        <p class="prompt">源码 <code>calc_next_node</code> 将单步积分弧长写为 <code>XY_GRID_RESOLUTION * 1.5 = 3.0 m</code>。如果有人把它改短成 <code>1.0 m</code>（小于栅格边长 <code>2.0 m</code>），会发生什么严重后果？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.answer === "self_prune" ? "is-correct" : ""}" type="button" data-action="ch2-answer" data-value="self_prune">走完 1.0m 的子节点极大概率仍困在父节点同一个 2m×2m×15° 体素内，查重时被当成“已访问且 g 更大”原地自我剪枝淘汰，导致搜索树寸步难行！取 3.0m &gt; 对角线 2√2 (2.83m) 才能保证一步必跨入新网格！</button>
          <button class="choice ${state.answer === "faster_search" ? "is-wrong" : ""}" type="button" data-action="ch2-answer" data-value="faster_search">步长越短搜索节点越少、运行越快</button>
        </div>
      </section>`;

    if (state.answer === null) {
      html += `
        <div class="hint-row">
          <button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button>
        </div>`;
    } else {
      const msg =
        "边长 <code>2.0 m</code> 网格的最大斜穿对角线是 <code>2√2 ≈ 2.828 m</code>！源码取 <code>1.5 × 2.0 = 3.0 m &gt; 2.828 m</code>，确保无论车头朝哪个斜角出发，走完一步必定踏进全新的体素抽屉，绝不和父节点抢同一个格子！";
      if (state.answer === "self_prune") {
        html += state.helpUsed
          ? callout("neutral", `<strong>基元弧长必须大于网格对角线 2√2 才能杜绝同格自锁。</strong>${msg}`)
          : callout("correct", `<strong>几何直觉满分！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>恰恰相反！步长短于栅格边长会让所有子节点和父节点挤在同一个抽屉里全军覆没！</strong>${msg}`);
      }

      html += deepDiveHtml(
        "再深入一点：为什么气泡圆心要从后轴向前偏移 BUBBLE_DIST = 1.15 m？",
        "阿克曼自行车模型以后轴中心为原点（前悬 <code>LF = 3.3 m</code> 远长于后悬 <code>LB = 1.0 m</code>）。若直接以后轴为圆心包住车头，外接圆半径高达 <code>hypot(3.3, 1.0) = 3.45 m</code>（圆面积大 <code>2.1 倍</code>！）；移至车身几何中心 <code>+1.15 m</code> 后，最小外接圆半径降至 <code>hypot(2.15, 1.0) = 2.372 m</code>，成倍减少误触发第二级精检的次数！"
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

    const ch3 = DATA.chapter3_dp_heuristic;

    setScene({
      kicker: "障碍感知启发式 · dynamic_programming_heuristic.py 二维反向 Dijkstra 势场",
      title:
        state.heurMode === "dp"
          ? `60×60m 双挡板迷宫：h_dp 顺流领航，仅展开 ${ch3.dp_run.expanded_count} 个三维节点 ★`
          : `朴素欧氏启发式对照：被直线吸进 x=20 墙后死胡同，盲目撞墙 ${ch3.euclid_run.expanded_count} 个节点！`,
      caption: "切换两种启发式并开关彩色热力图，见证 116.8 倍搜索效率鸿沟。",
      legend: [
        { swatch: "swatch-fwd", label: "前进绕障段 (+)" },
        { swatch: "swatch-rev", label: "末端倒车段 (-)" },
        { swatch: "swatch-tree", label: "2D DP 展开点 (32)" },
        { swatch: "swatch-cusp", label: "欧氏死胡同点云 (3736)" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock(
      "在仓库 main() 原装 60×60m 迷宫对比二维绕障势场 h_dp 与朴素欧氏距离的节点展开云。"
    );

    html += `
      <div class="preset-tabs">
        <button class="preset-tab ${state.heurMode === "dp" ? "is-active" : ""}" type="button" data-action="ch3-heur" data-mode="dp">
          <span class="preset-tab-title">① 仓库原装：2D Dijkstra h_dp</span>
          <span class="preset-tab-sub">仅展开 ${ch3.dp_run.expanded_count} 节点 · 提速 116.8× ★</span>
        </button>
        <button class="preset-tab is-warn ${state.heurMode === "euclid" ? "is-active" : ""}" type="button" data-action="ch3-heur" data-mode="euclid">
          <span class="preset-tab-title">② 对照：朴素欧氏直线距离</span>
          <span class="preset-tab-sub">展开 ${ch3.euclid_run.expanded_count} 节点 · 困死挡板后!</span>
        </button>
      </div>

      <div class="toggle-row">
        <button class="toggle-pill ${state.showHeatmap ? "is-active" : ""}" type="button" data-action="ch3-heat">
          ${state.showHeatmap ? "隐藏 h_dp 绕障距离热力场" : "显示 h_dp 绕障距离热力场"}
        </button>
      </div>

      <section class="panel-block">
        <p class="panel-label">计算代价权衡判断</p>
        <p class="prompt">有人担心：“规划前先在整张地图跑一遍 Dijkstra 求 <code>h_dp</code>，岂不是要花双倍时间？”为什么实际上反而快了上百倍？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.answer === "cheap_2d" ? "is-correct" : ""}" type="button" data-action="ch3-answer" data-value="cheap_2d">因为 h_dp 降维在极轻量的 2D 位置网格（30×30 = 900 格，无 24 个航向桶、无 42 条圆弧积分、无 Reeds-Shepp 试探）上跑一次八邻域最短路（&lt;1ms），却帮昂贵百倍的三维搜索彻底避开了 3,700 多次死胡同展开！</button>
          <button class="choice ${state.answer === "gpu_magic" ? "is-wrong" : ""}" type="button" data-action="ch3-answer" data-value="gpu_magic">因为 2D Dijkstra 只算起点周围 3 个格子就停了</button>
        </div>
      </section>`;

    if (state.answer === null) {
      html += `
        <div class="hint-row">
          <button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button>
        </div>`;
    } else {
      const msg =
        "切到第 ② 组看那团触目惊心的橙色点云：右上角终点 <code>(50, 50)</code> 隔着 <code>x = 20</code> 高墙产生致命直线引力，三维车姿在墙根来回揉库试遍 <strong>3,736 个节点</strong>才溢过墙顶；而花不到 1 毫秒算出的 2D <code>h_dp</code> 就像顺着通道流淌的溪水，牵引小车 <strong>32 步</strong>直捣黄龙！";
      if (state.answer === "cheap_2d") {
        html += state.helpUsed
          ? callout("neutral", `<strong>降维预计算 2D 绕障势场以毫厘代价换取三维搜索百倍提速。</strong>${msg}`)
          : callout("correct", `<strong>降维打击的精髓！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>h_dp 会算满全图可达格，但二维 900 格比三维带运动学碰撞的搜索轻巧太多了！</strong>${msg}`);
      }

      html += deepDiveHtml(
        "再深入一点：论文原版双启发式 max(h_dp, h_rs) 与仓库实现的区别",
        "Dolgov 2008 论文同时取两项下界的最大值：<code>h = max(h_dp, h_rs)</code>——<code>h_dp</code> 知晓墙壁却忽略最小转弯半径，无障碍 Reeds-Shepp 弧长 <code>h_rs</code> 知晓转弯半径与终态朝向却忽略墙壁，二者取 <code>max</code> 更紧致！PythonRobotics 仓库采用工程轻量化方案：队列排序只查 <code>H_COST · h_dp</code>，把昂贵的 <code>rs.calc_paths</code> 留给每步的解析冲刺算子。"
      );

      html += checkHtml(index, state);
    }

    html += hintHtml(index, state);
    html += footerHtml(index);
    dom.coachContent.innerHTML = html;
  }

  /* ---------- Chapter 4 (Direct Canvas Hit-Testing) ---------- */

  function renderChapter4(index, state) {
    dom.canvasWrap.classList.remove("is-tall");
    const { ctx, width, height } = DRAW.prepareCanvas(dom.sceneCanvas);
    DRAW.drawChapter4(ctx, { x: 0, y: 0, w: width, h: height }, state);

    const ch4 = DATA.chapter4_queue_hit_test;
    const picked = ch4.candidates.find((c) => c.id === state.pickedId) || null;

    setScene({
      kicker: "多维工程代价 · f = g + H_COST·h_dp（画布直接点选预测！）",
      title: picked
        ? `已选 ${picked.label}：f = ${f2(picked.f_total)} ${picked.id === ch4.best_id ? "(全场最小 ★!)" : `(最优为 候选 A: 70.74)`}`
        : "过道分叉口 (8.0, 14.2, +32°)：直接点击画布上的 4 条候选圆弧预测最小 f！",
      caption: "鼠标悬停并点击画布上的候选圆弧或终点标签，核对五项代价分项账单。",
      legend: [
        { swatch: "swatch-fwd", label: "候选 A 平缓右切" },
        { swatch: "swatch-tree", label: "候选 B 左满舵绕远" },
        { swatch: "swatch-rev", label: "候选 C 挂倒挡 (+100!)" },
        { swatch: "swatch-amber", label: "候选 D 右满舵猛拐" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock(
      "直接在左侧画布点击候选车姿弧线预测优先队列下一个弹出节点，看清换挡与猛打舵惩罚如何筛选平顺轨迹。"
    );

    html += `
      <section class="panel-block">
        <p class="panel-label">画布点选预测（也可点击下方快捷按钮）</p>
        <div class="choice-row">
          ${ch4.candidates
            .map((c) => {
              let cls = "";
              if (state.pickedId !== null) {
                if (c.id === ch4.best_id) cls = "is-correct";
                else if (c.id === state.pickedId) cls = "is-wrong";
              }
              return `<button class="choice ${cls}" type="button" data-action="ch4-pick" data-id="${c.id}">${c.label}</button>`;
            })
            .join("")}
        </div>
      </section>`;

    if (state.pickedId === null) {
      html += `
        <div class="hint-row">
          <button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button>
        </div>`;
    } else {
      const isRight = state.pickedId === ch4.best_id;
      const detail =
        "看右侧分项账单：<strong>候选 C</strong> 无故在过道中央挂倒挡，瞬间吃下 <code>SB_COST = +100.0</code> 巨额罚单（<code>f = 176.72</code>）；最精妙的是 <strong>候选 D vs 候选 A</strong>——D 猛打右满舵虽然踏进了启发值更小的格子（<code>5·h_dp = 54.14 &lt; 56.21</code>），但因方向盘大幅急甩吃下 <code>3.85</code> 转向惩罚，总账 <code>f = 71.19 &gt; 70.74</code> 反被平顺右切的 <strong>候选 A</strong> 击败！";
      if (isRight) {
        html += state.helpUsed
          ? callout("neutral", `<strong>候选 A 以最小综合代价 f = 70.74 胜出。</strong>${detail}`)
          : callout("correct", `<strong>眼力毒辣！候选 A (f = 70.74) 拔得头筹！</strong>${detail}`);
      } else {
        html += callout(
          "wrong",
          `<strong>你点选的 ${picked.label} 总代价 f = ${f2(picked.f_total)}，未能击败平顺右切的 候选 A (f = 70.74)！</strong>${detail}`
        );
      }

      html += checkHtml(index, state);
    }

    html += hintHtml(index, state);
    html += footerHtml(index);
    dom.coachContent.innerHTML = html;
  }

  /* ---------- Chapter 5 ---------- */

  function renderChapter5(index, state) {
    dom.canvasWrap.classList.remove("is-tall");
    dom.sceneCanvas.style.cursor = "default";
    const { ctx, width, height } = DRAW.prepareCanvas(dom.sceneCanvas);
    DRAW.drawChapter5(ctx, { x: 0, y: 0, w: width, h: height }, state);

    const stageTitles = [
      "第 1 幕 · Step 1：起点直连 RS 撞上中间隔墙被拦截",
      "第 2 幕 · Step 5~11：北上进入过道，RS 仍擦碰右库角被拒",
      "第 3 幕 · Step 15 命中 ★：(23.65, 10.95) 视野打通，RS 一击倒车入库！",
      "第 4 幕 · 终解拼接：27.10m 搜索树骨干 + 10.44m 解析倒库无缝合体",
    ];

    setScene({
      kicker: "离散搜索与解析曲线联姻 · update_node_with_analytic_expansion",
      title:
        state.sceneMode === "warehouse"
          ? "60×60m 双挡板迷宫：第 32 步触发 RS 解析倒车 6.27m 精准摆正 -90° ★"
          : stageTitles[state.stageIdx || 0],
      caption: "推进四幕解析试探回放，观察第 19 课 Reeds-Shepp 如何完成最后一击。",
      legend: [
        { swatch: "swatch-fwd", label: "3D 搜索树前进骨干" },
        { swatch: "swatch-rev", label: "RS 解析倒车入库段" },
        { swatch: "swatch-cusp", label: "换向尖点 ◆" },
        { swatch: "swatch-warn", label: "碰撞被拒的早期 RS" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock(
      "分四幕观察前三次 Reeds-Shepp 试探为何被墙角拦截、第 15 步如何一击命中车位中心。"
    );

    html += `
      <div class="preset-tabs">
        ${[
          ["第 1 幕 · 起点被拒", "横穿隔墙拦截"],
          ["第 2 幕 · 过道擦角", "Step 5 & 11 拦截"],
          ["第 3 幕 · 第15步命中 ★", "RS 全线无碰撞!"],
          ["第 4 幕 · 前后缝合", "37.54m 零误差终解"],
        ]
          .map(
            ([t, s], i) => `
          <button class="preset-tab ${state.sceneMode === "garage" && state.stageIdx === i ? "is-active" : ""}" type="button" data-action="ch5-stage" data-idx="${i}">
            <span class="preset-tab-title">${t}</span>
            <span class="preset-tab-sub">${s}</span>
          </button>`
          )
          .join("")}
      </div>

      <div class="toggle-row">
        <button class="toggle-pill ${state.sceneMode === "garage" ? "is-active" : ""}" type="button" data-action="ch5-scene" data-scene="garage">双车位车库解析冲刺 (Step 15)</button>
        <button class="toggle-pill ${state.sceneMode === "warehouse" ? "is-active" : ""}" type="button" data-action="ch5-scene" data-scene="warehouse">60×60m 迷宫解析冲刺 (Step 32)</button>
      </div>

      <section class="panel-block">
        <p class="panel-label">解析冲刺择优规则判断</p>
        <p class="prompt">当 <code>rs.calc_paths</code> 从当前车姿算出多条通往目标车位的 Reeds-Shepp 候选曲线时，<code>analytic_expansion</code> 是直接挑几何弧长 <code>path.L</code> 最短的那条吗？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.answer === "rs_cost_queue" ? "is-correct" : ""}" type="button" data-action="ch5-answer" data-value="rs_cost_queue">不是只看纯弧长！源码调用 calc_rs_path_cost 对倒车段乘上 BACK_COST(5.0)、每次换向加 SB_COST(100.0) 并计入打舵/变舵惩罚，放进优先队列按工程总代价从小到大逐条做 check_car_collision，返回第一条安全无碰撞的曲线！</button>
          <button class="choice ${state.answer === "ignore_obs" ? "is-wrong" : ""}" type="button" data-action="ch5-answer" data-value="ignore_obs">直接选最短曲线返回，根本不做碰撞检测</button>
        </div>
      </section>`;

    if (state.answer === null) {
      html += `
        <div class="hint-row">
          <button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button>
        </div>`;
    } else {
      const msg =
        "这正是上一课第 6 章悬念的完美工程落地！在 <code>analytic_expansion</code> 里，既有 <code>BACK_COST = 5 / SB_COST = 100</code> 淘汰频繁搓车的怪异曲线，又有两级 <code>check_car_collision</code> 守门拦截穿墙曲线（如第 1、2 幕红虚线），直到第 15 步挑出那条先微向前拉 <code>2.00 m</code> 摆角、再一把倒车 <code>8.44 m</code> 稳稳入库的黄金路线！";
      if (state.answer === "rs_cost_queue") {
        html += state.helpUsed
          ? callout("neutral", `<strong>解析扩展按工程加权代价排序并逐条执行车体碰撞筛查。</strong>${msg}`)
          : callout("correct", `<strong>前呼后应、融会贯通！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>如果不做碰撞检测，第 1 步就会像第 1 幕红线那样直接穿墙撞毁！</strong>${msg}`);
      }

      html += checkHtml(index, state);
    }

    html += hintHtml(index, state);
    html += footerHtml(index);
    dom.coachContent.innerHTML = html;
  }

  /* ---------- Chapter 6 + 20-Lesson Grand Finale Summary ---------- */

  function summaryCardHtml() {
    return `
      <section class="summary-card" aria-label="Hybrid A* 收尾规则卡与 20 课全栈总览">
        <p class="eyebrow">收官笔记 · 自动泊车三部曲终章 &amp; 20 课大合龙</p>
        <h2>Hybrid A* 自动泊车的四句心法</h2>
        <ol class="summary-list">
          <li><strong>离散抽屉装连续车姿：</strong>三维体素 <code>(ix, iy, iyaw)</code> 锁住状态爆炸，桶内传递浮点 <code>(x, y, &phi;)</code> 保光滑。</li>
          <li><strong>跨格圆弧配双级判碰：</strong><code>42</code> 条 <code>3.0m (&gt; 2&radic;2)</code> 圆弧防自锁，<code>BUBBLE_R</code> 粗筛 + 局部矩形框精筛快而准。</li>
          <li><strong>二维势场破局部死穴：</strong>反向 2D Dijkstra <code>h_dp</code> 将双挡板迷宫展开节点从 <code>3,736</code> 骤降至 <code>32</code>（快 <code>116.8 倍</code>）。</li>
          <li><strong>解析冲刺成全栈闭环：</strong><code>Reeds-Shepp</code> 临门一脚消灭网格误差，下游交棒 <code>MPC</code> 尖点正倒挡闭环控车入库！</li>
        </ol>

        <table class="compare-table" aria-label="非完整运动学曲线与自动泊车三部曲总表">
          <thead>
            <tr>
              <th>三部曲课程</th>
              <th>挡位与障碍能力</th>
              <th>核心求解机制</th>
              <th>仓库模块</th>
            </tr>
          </thead>
          <tbody>
            <tr><td><a class="inline-link" href="../dubins-path/index.html" data-external="true">18. Dubins</a></td><td>纯前进 · 无障碍</td><td>6 词相切圆 O(1) 解析式</td><td><code>DubinsPath</code></td></tr>
            <tr><td><a class="inline-link" href="../reeds-shepp/index.html" data-external="true">19. Reeds-Shepp</a></td><td>正倒双挡 · 无障碍</td><td>12×4=48 带尖点 O(1) 解析式</td><td><code>ReedsSheppPath</code></td></tr>
            <tr><td><strong>20. Hybrid A*</strong></td><td><strong>正倒双挡 · 多障碍车库</strong></td><td><strong>3D 混合搜索 + h_dp + RS 冲刺</strong></td><td><code>HybridAStar</code></td></tr>
          </tbody>
        </table>

        <p class="next-lesson">
          <strong>PythonRobotics 交互式导学全栈 20 门课程全景导航：</strong><br>
          • <strong>图搜索、采样与非完整泊车规划（7 门）：</strong><a class="inline-link" href="../dijkstra/index.html" data-external="true">1. Dijkstra</a> → <a class="inline-link" href="../a-star/index.html" data-external="true">2. A*</a> · <a class="inline-link" href="../rrt/index.html" data-external="true">5. RRT</a> → <a class="inline-link" href="../rrt-star/index.html" data-external="true">6. RRT*</a> · <a class="inline-link" href="../dubins-path/index.html" data-external="true">18. Dubins</a> → <a class="inline-link" href="../reeds-shepp/index.html" data-external="true">19. Reeds-Shepp</a> → <strong>20. Hybrid A*（本课）</strong><br>
          • <strong>实时避障、几何跟踪与最优预测控制（5 门）：</strong><a class="inline-link" href="../dwa/index.html" data-external="true">15. DWA</a> · <a class="inline-link" href="../pure-pursuit/index.html" data-external="true">3. Pure Pursuit</a> → <a class="inline-link" href="../stanley/index.html" data-external="true">4. Stanley</a> → <a class="inline-link" href="../lqr-steer/index.html" data-external="true">16. LQR</a> → <a class="inline-link" href="../mpc-speed-steer/index.html" data-external="true">17. MPC</a><br>
          • <strong>概率状态估计与栅格建图（3 门）：</strong><a class="inline-link" href="../ekf/index.html" data-external="true">7. EKF</a> → <a class="inline-link" href="../particle-filter/index.html" data-external="true">8. 粒子滤波</a> → <a class="inline-link" href="../lidar-to-grid-map/index.html" data-external="true">9. 激光雷达栅格建图</a><br>
          • <strong>同步定位与建图 SLAM 全家桶（5 门）：</strong><a class="inline-link" href="../ekf-slam/index.html" data-external="true">10. EKF-SLAM</a> → <a class="inline-link" href="../fastslam1/index.html" data-external="true">11. FastSLAM 1.0</a> → <a class="inline-link" href="../fastslam2/index.html" data-external="true">12. FastSLAM 2.0</a> → <a class="inline-link" href="../graph-slam/index.html" data-external="true">13. 图优化 SLAM</a> → <a class="inline-link" href="../icp-matching/index.html" data-external="true">14. ICP 点云配准</a>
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
    const curCase =
      ch6.cases.find((c) => c.key === state.caseKey) || ch6.cases[0];

    setScene({
      kicker: "启发式贪心度权衡实验 & 20 门自主机器人核心算法全栈合龙",
      title: revealed
        ? curCase.title
        : "受控预测：把 H_COST 从默认 5 分别调为 1 与 15，搜索速度与入库弯道会怎样权衡？",
      caption: "揭示后可自由切换 H=5 / H=1 / H=15 及仓库 60×60m 双挡板全图通关实验。",
      legend: [
        { swatch: "swatch-fwd", label: "当前实验前进段" },
        { swatch: "swatch-rev", label: "当前实验倒车段" },
        { swatch: "swatch-tree", label: "3D 搜索展开树" },
        { swatch: "swatch-cusp", label: "换向尖点 ◆" },
      ],
    });

    let html = questionHtml(index);
    html += purposeBlock(
      "先预测启发式权重 H_COST 对节点展开数和入库轨迹紧凑度的影响，再完成 20 课全栈总复盘。"
    );

    html += `
      <section class="panel-block">
        <p class="panel-label">先预测再验证</p>
        <p class="prompt">仓库默认取 <code>H_COST = 5.0</code>（展开 <code>15</code> 节点，长 <code>37.54 m</code>）。若分别调小到 <code>H_COST = 1.0</code> 与调大到 <code>H_COST = 15.0</code>，结果会如何变化？</p>
        <div class="choice-row stacked">
          <button class="choice ${state.prediction === "weighted_law" ? "is-correct" : ""}" type="button" data-action="ch6-predict" data-value="weighted_law">与第 2 课加权 A* 一脉相承：H_COST=1 展开节点激增 (15→100)，但抠出更短更贴弯的 35.43m 路线；H_COST=15 过于贪心扑向库口导致入弯角恶化，被迫向北兜大圈再长距倒车 (暴涨至 44.36m)！</button>
          <button class="choice ${state.prediction === "h_bigger_shorter" ? "is-wrong" : ""}" type="button" data-action="ch6-predict" data-value="h_bigger_shorter">H_COST 越大路径一定越短、代价一定越低</button>
        </div>
      </section>`;

    if (!revealed) {
      html += `
        <div class="hint-row">
          <button class="text-button" type="button" data-action="show-answer">我不知道，先看答案</button>
        </div>`;
    } else {
      const msg =
        "切换下方 ① → ② → ③ 对比虚线基准看：<strong>② <code>H_COST = 1</code></strong> 多花了 <code>6.7 倍</code>展开代价（<code>100</code> 节点）换来贴着中岛右上角切过的优美近道（<code>35.43 m</code>）；而 <strong>③ <code>H_COST = 15</code></strong> 被过强的二维势场硬拽向库口，车头没摆正就被迫北拉到 <code>y = 13.93 m</code> 大倒车，反而多绕了 <code>6.82 m</code>！仓库选 <code>H_COST = 5</code> 正是工程实时性与轨迹质量的甜点！";
      if (state.prediction === "weighted_law") {
        html += state.helpUsed
          ? callout("neutral", `<strong>H_COST 控制搜索贪心度与轨迹次优上界的权衡。</strong>${msg}`)
          : callout("correct", `<strong>与第 2 课 A* 首尾呼应，洞察透彻！</strong>${msg}`);
      } else {
        html += callout("wrong", `<strong>过度贪心会让汽车忽略提前摆角所需的空间，冲到库口才发现拐不进去！</strong>${msg}`);
      }

      html += `
        <div class="preset-tabs">
          ${ch6.cases
            .map(
              (c) => `
            <button class="preset-tab ${c.key === "greedy_h_overshoot" ? "is-warn" : ""} ${state.caseKey === c.key ? "is-active" : ""}" type="button" data-action="ch6-case" data-key="${c.key}">
              <span class="preset-tab-title">${c.title.split(" (")[0]}</span>
              <span class="preset-tab-sub">${c.expanded_count} 节点 · 总长 ${f2(c.total_len)}m</span>
            </button>`
            )
            .join("")}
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
        if (idx === 0) state.answer = "continuous_keep";
        else if (idx === 1) state.answer = "self_prune";
        else if (idx === 2) state.answer = "cheap_2d";
        else if (idx === 3) state.pickedId = DATA.chapter4_queue_hit_test.best_id;
        else if (idx === 4) state.answer = "rs_cost_queue";
        else if (idx === 5) state.prediction = "weighted_law";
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
      case "ch1-plan":
        state.voxelZoom = false;
        state.planMode = el.dataset.mode;
        renderLesson();
        break;
      case "ch1-zoom":
        state.voxelZoom = el.dataset.zoom === "voxel";
        renderLesson();
        break;
      case "ch1-answer":
        state.helpUsed = false;
        state.answer = el.dataset.value;
        renderLesson();
        break;

      // Chapter 2
      case "ch2-sub":
        state.subMode = el.dataset.mode;
        renderLesson();
        break;
      case "ch2-pose":
        state.poseIdx = Number(el.dataset.idx);
        renderLesson();
        break;
      case "ch2-answer":
        state.helpUsed = false;
        state.answer = el.dataset.value;
        renderLesson();
        break;

      // Chapter 3
      case "ch3-heur":
        state.heurMode = el.dataset.mode;
        renderLesson();
        break;
      case "ch3-heat":
        state.showHeatmap = !state.showHeatmap;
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
      case "ch5-stage":
        state.sceneMode = "garage";
        state.stageIdx = Number(el.dataset.idx);
        renderLesson();
        break;
      case "ch5-scene":
        state.sceneMode = el.dataset.scene;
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

  // Direct canvas hit-testing in Chapter 4
  dom.sceneCanvas.addEventListener("mousemove", (ev) => {
    if (appState.mode !== "lesson" || appState.chapterIndex !== 3) {
      dom.sceneCanvas.style.cursor = "default";
      return;
    }
    const rect = dom.sceneCanvas.getBoundingClientRect();
    const hit = DRAW.hitTestChapter4(
      ev.clientX - rect.left,
      ev.clientY - rect.top
    );
    dom.sceneCanvas.style.cursor = hit ? "pointer" : "default";
  });

  dom.sceneCanvas.addEventListener("click", (ev) => {
    if (appState.mode !== "lesson" || appState.chapterIndex !== 3) return;
    const rect = dom.sceneCanvas.getBoundingClientRect();
    const hit = DRAW.hitTestChapter4(
      ev.clientX - rect.left,
      ev.clientY - rect.top
    );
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
