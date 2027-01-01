/* Top-level learning map for the 20 interactive algorithm wireframes.
 * Static index only: click a node to inspect it, then open its lesson.
 * No learning progress is stored anywhere.
 */
(() => {
  "use strict";

  const CATEGORIES = {
    planning: {
      label: "路径规划",
      color: "#0f766e",
      soft: "#e7f5f1",
      area: { x: 20, y: 64, w: 500, h: 400 },
    },
    kinematic: {
      label: "运动学路径",
      color: "#c2410c",
      soft: "#fff3ea",
      area: { x: 532, y: 64, w: 338, h: 400 },
    },
    control: {
      label: "跟踪与控制",
      color: "#1d4ed8",
      soft: "#edf2ff",
      area: { x: 882, y: 64, w: 338, h: 400 },
    },
    loc: {
      label: "定位",
      color: "#b45309",
      soft: "#fff7e7",
      area: { x: 20, y: 492, w: 500, h: 228 },
    },
    slam: {
      label: "建图与 SLAM",
      color: "#6d28d9",
      soft: "#f5f1ff",
      area: { x: 532, y: 492, w: 688, h: 408 },
    },
  };

  const WEIGHT_INFO = {
    1: { label: "直接下一步", detail: "同一骨架，再加一个核心想法" },
    2: { label: "强前置 / 融合", detail: "需要前序概念作为基础" },
    3: { label: "跨模块联系", detail: "应用、对照或闭环" },
  };

  const NODES = [
    {
      id: "dijkstra",
      order: 1,
      name: "Dijkstra",
      fullName: "Dijkstra 最短路径",
      category: "planning",
      x: 155,
      y: 190,
      question: "在代价各不相同的路网里，怎样确定从起点到每个点的最短距离？",
    },
    {
      id: "a-star",
      order: 2,
      name: "A*",
      fullName: "A* 启发式最短路径",
      category: "planning",
      x: 365,
      y: 170,
      question: "在已知栅格地图里，怎样找到总代价最小的路径？",
    },
    {
      id: "pure-pursuit",
      order: 3,
      name: "Pure Pursuit",
      fullName: "Pure Pursuit 路径跟踪",
      category: "control",
      x: 980,
      y: 180,
      question: "已经有一条参考路径后，怎样让车沿着它行驶？",
    },
    {
      id: "stanley",
      order: 4,
      name: "Stanley",
      fullName: "Stanley 控制",
      category: "control",
      x: 1140,
      y: 185,
      question: "不靠远方前视圆弧，怎样直接让前轮既对准路径方向、又消除横向偏移？",
    },
    {
      id: "rrt",
      order: 5,
      name: "RRT",
      fullName: "RRT 快速扩展随机树",
      category: "planning",
      x: 300,
      y: 325,
      question: "在连续空间中，如何快速找到一条能走通的路？",
    },
    {
      id: "rrt-star",
      order: 6,
      name: "RRT*",
      fullName: "RRT* 渐近最优随机树",
      category: "planning",
      x: 445,
      y: 300,
      question: "RRT 能快速找到一条通路但往往又弯又绕；怎样利用继续采样让路径越改越短？",
    },
    {
      id: "ekf",
      order: 7,
      name: "EKF",
      fullName: "EKF 扩展卡尔曼滤波定位",
      category: "loc",
      x: 160,
      y: 600,
      question: "轮速计越走越飘、GPS 每秒乱跳——怎样把两份都有噪声的数据实时融合成既准又稳的位姿估计？",
      prep: {
        label: "先修热身 · 第 6.5 课",
        title: "估计热身：不确定度、加权与椭圆",
        href: "./estimation-warmup/index.html",
        note: "没接触过卡尔曼滤波或不确定椭圆，可以先走四站。",
      },
    },
    {
      id: "particle-filter",
      order: 8,
      name: "粒子滤波",
      fullName: "粒子滤波定位 (Particle Filter)",
      category: "loc",
      x: 370,
      y: 640,
      question: "只知道离信标有多远、可能位置围成圆环甚至分成两团——单个椭圆装不下时，机器人怎样靠一群“分身”锁定真身？",
      prep: {
        label: "概念桥 · 第 7.5 课",
        title: "先验、似然、后验与分布形状",
        href: "./probability-bridge/index.html",
        note: "三张图把第 7、8 课的概率词对上号，不推公式。",
      },
    },
    {
      id: "lidar-to-grid-map",
      order: 9,
      name: "激光栅格建图",
      fullName: "激光雷达占据栅格建图 (LiDAR to Grid Map)",
      category: "slam",
      x: 610,
      y: 590,
      question: "激光雷达扫回一圈 154 个“角度+距离”数字——怎样把它翻译成规划器能安全寻路的“空闲 / 占据 / 未知”二维栅格地图？",
      preps: [
        {
          label: "先修桥 · 第 8.5 课",
          title: "地图坐标与格子：从角度距离到第几行第几列",
          href: "./map-coordinates/index.html",
          note: "先补极坐标、负坐标平移、分辨率和行列方向。",
        },
        {
          label: "先修桥 · 第 8.6 课",
          title: "围栏与区域填充：队列、边界和缺口",
          href: "./flood-fill-bridge/index.html",
          note: "先看懂处理怎样被围栏挡住，再回第 9 课看先围后填。",
        },
      ],
    },
    {
      id: "ekf-slam",
      order: 10,
      name: "EKF-SLAM",
      fullName: "EKF-SLAM 同时定位与建图",
      category: "slam",
      x: 790,
      y: 560,
      question: "把机器人扔进完全陌生的房间——既没有现成地图，也没有 GPS 定位，怎样靠边走边看同时算出“我在哪”和“路标在哪”？",
      prep: {
        label: "概念桥 · 第 9.5 课",
        title: "马氏距离：同样远，为什么一个正常、一个异常？",
        href: "./mahalanobis-distance/index.html",
        note: "先用量纲、相关和椭圆三组图看懂欧氏距离的局限，再用白化把马氏距离看明白。",
      },
    },
    {
      id: "fastslam1",
      order: 11,
      name: "FastSLAM 1.0",
      fullName: "FastSLAM 1.0 分身拆账 SLAM",
      category: "slam",
      x: 780,
      y: 710,
      question: "当地图里的路标越来越多时，第 10 课那张“所有路标互相牵连”的大表越来越算不动了——能不能让一群分身各自假定一条车路，把大表拆成互不牵连的 2×2 小账本？",
      prep: {
        label: "概念桥 · 第 10.5 课",
        title: "条件独立与拆账：两颗无关的路标，为什么会绑在一起、又怎样拆开？",
        href: "./conditional-independence/index.html",
        note: "先看懂“量测时车位为什么不确定”与“给定整条车路后两颗路标为何能各算各的”，再进第 11 课。",
      },
    },
    {
      id: "fastslam2",
      order: 12,
      name: "FastSLAM 2.0",
      fullName: "FastSLAM 2.0 观测引导分身 SLAM",
      category: "slam",
      x: 960,
      y: 760,
      question: "当里程计误差较大、而激光传感器很准时，上一课只按里程计撒出的分身大多落在合格范围之外——能不能让每个分身先参考当拍读数，再挪到可靠位置？",
    },
    {
      id: "graph-slam",
      order: 13,
      name: "Graph-SLAM",
      fullName: "Graph-SLAM 图优化 SLAM",
      category: "slam",
      x: 1120,
      y: 640,
      question: "滤波 SLAM 走一步就忘掉一步的旧位置，早期留下的弯路再也改不回来了——如果我们把从出发到现在的每一个脚印全留成图节点，让重逢观测像橡皮筋一样把整条历史轨迹一次性绷直呢？",
      prep: {
        label: "概念桥 · 第 12.5 课",
        title: "橡皮筋网络、钉死起点与局部稀疏：为什么留住所有脚印就能把早期的弯路一起拉直？",
        href: "./spring-graph/index.html",
        note: "先看懂“弹簧受力平衡、为什么必须钉死起点、一根橡皮筋只点亮四个格子”，再进第 13 课。",
      },
    },
    {
      id: "icp-matching",
      order: 14,
      name: "ICP",
      fullName: "ICP 迭代最近点配准",
      category: "slam",
      x: 1050,
      y: 850,
      question: "真实激光雷达扫回来的走廊墙壁只有几十个一模一样的无名坐标点，既不知道哪颗点对应哪颗点，也不知道车转了多少度——怎样把前后两帧点云严丝合缝拼在一起算出相对运动？",
      prep: {
        label: "概念桥 · 第 13.5 课",
        title: "无名点配对、去重心解耦与一步旋转：没有门牌号的两团点，怎么对齐叠在一起？",
        href: "./rigid-alignment/index.html",
        note: "先看懂“就近配对并反复提纯、先对齐重心避免长力臂、去掉拉伸一步求旋转”，再进第 14 课。",
      },
    },
    {
      id: "dwa",
      order: 15,
      name: "DWA",
      fullName: "DWA 动态窗口局部避障",
      category: "control",
      x: 960,
      y: 350,
      question: "全局规划器画好了一条折线，可走廊里突然冒出几个障碍桶，而电机在 0.1 秒内根本来不及急刹或直角掉头——机器人怎样当场挑出下一拍既能由电机做到、又留足余量撞不上的前进和转向速度？",
      prep: {
        label: "概念桥 · 第 14.5 课",
        title: "速度盘圆弧、惯性小窗与看远走近：为什么不在地上画折线，要去“油门—转向”盘上挑小窗？",
        href: "./velocity-window/index.html",
        note: "先看懂“保持油门时方向自然走出圆弧、0.1 秒惯性小框套硬件大框、距离倒数软气垫与看远走近拼 S 弯”，再进第 15 课。",
      },
    },
    {
      id: "lqr-steer",
      order: 16,
      name: "LQR",
      fullName: "LQR 最优转向控制",
      category: "control",
      x: 1130,
      y: 390,
      question: "前几课跟线靠人工试凑一个固定倍数：调小了汇入慢，调大了会冲过中心线来回摆动——能不能直接定好“多在乎位置误差、多在乎打舵大小”，让数学自动算出转向比例？",
      prep: {
        label: "概念桥 · 第 15.5 课",
        title: "阻尼刹车、平方总账与前馈：为什么只看偏多远会左右摆动，怎样让未来总账单算出合适的转向？",
        href: "./optimal-feedback/index.html",
        note: "先看懂“同偏左 1 米为何反向打舵、平方总账倒推与半径 1 收缩圈、弯道预打角承担主要转向并配反馈微调”，再进第 16 课。",
      },
    },
    {
      id: "mpc-speed-steer",
      order: 17,
      name: "MPC",
      fullName: "MPC 模型预测速度与转向控制",
      category: "control",
      x: 1120,
      y: 285,
      question: "上一课 25 km/h 进入急弯时，只看当前位置且不考虑方向盘转角上限的 LQR 冲出赛道 6.76 米——怎样把第 15 课“往前看几步、只执行第一步”的多步前瞻用于第 16 课的平方代价，让刹车参与减速，并满足转角和打舵速度上限？",
      prep: {
        label: "概念桥 · 第 16.5 课",
        title: "前瞻珠串、切线截距与硬围栏：怎样给平方总账加入多步前瞻、刹车联动与方向盘限幅？",
        href: "./horizon-constraints/index.html",
        note: "先看懂“五步参考珠串与 360° 角度跳变处理、非零姿态切线为何带过切点截距、硬围栏内联合寻优与两课前提对照”，再进第 17 课。",
      },
    },
    {
      id: "dubins-path",
      order: 18,
      name: "Dubins",
      fullName: "Dubins 最小转弯半径路径规划",
      category: "kinematic",
      x: 640,
      y: 210,
      question: "第 16、17 课跟线再稳也得地上先有平滑路线，而 A* 与 RRT 连出的折线尖角真车根本掰不过去——如果小车方向盘有最小转弯半径、且只能往前开，连接任意起止车位和朝向的最短光滑路线怎么画？",
      prep: {
        label: "概念桥 · 第 17.5 课",
        title: "贴身转弯圆、皮带公切线与三圆相吻：方向盘有最大转角且只能往前开，怎样画出最短光滑路线？",
        href: "./tangent-circles/index.html",
        note: "先看懂“左右贴身圆与田径场最内道、滑轮皮带外切恒通与异侧叠肚子断桥、三圆相吻超半圈铁律及跨模块前提对照”，再进第 18 课。",
      },
    },
    {
      id: "reeds-shepp",
      order: 19,
      name: "Reeds-Shepp",
      fullName: "Reeds-Shepp 前进/倒车最短路径",
      category: "kinematic",
      x: 770,
      y: 325,
      question: "上一课没有倒车挡的 Dubins 在正后方退 1 米时也要绕出 7.28 米的大圈，窄巷掉头和侧方停车都很困难——一旦给小车装上前进与倒车双挡位、允许零速换向，最短可行驶光滑路线会变成什么样？",
      prep: {
        label: "概念桥 · 第 18.5 课",
        title: "倒车尖点、双魔镜对称与三把揉库：装上倒挡后，为什么 12 套公式就能覆盖全部 48 种正倒组合？",
        href: "./reverse-cusp/index.html",
        note: "先看懂“零速换挡尖点与车头朝向连续、正倒互换与左右镜像覆盖 48 种组合、三把掉头与 S 弯侧移”，再进第 19 课。",
      },
    },
    {
      id: "hybrid-a-star",
      order: 20,
      name: "Hybrid A*",
      fullName: "Hybrid A* 有障碍自动泊车路径规划",
      category: "kinematic",
      x: 620,
      y: 415,
      question: "2D 栅格 A* 能绕墙，但给出的是车辆无法转弯的直角折线；Reeds-Shepp 能完成倒车调头，却不考虑障碍。怎样让实车在狭窄多障车库里绕过隔墙，再倒入车位？",
    },
  ].map((node) => ({
    ...node,
    href: `./${node.id}/index.html`,
  }));

  const EDGES = [
    {
      from: "dijkstra",
      to: "a-star",
      weight: 1,
      note: "在 Dijkstra 的累计代价上再加一个朝终点的估计 h",
    },
    {
      from: "a-star",
      to: "rrt",
      weight: 2,
      note: "从离散图搜索跨到连续空间可行搜索",
    },
    {
      from: "rrt",
      to: "rrt-star",
      weight: 1,
      note: "在随机树上加邻域选父、重连与继续搜索",
    },
    {
      from: "pure-pursuit",
      to: "stanley",
      weight: 1,
      note: "从单前视圆弧到航向误差加横向误差",
    },
    {
      from: "pure-pursuit",
      to: "dwa",
      weight: 2,
      note: "把圆弧运动学带进速度空间的局部避障",
    },
    {
      from: "a-star",
      to: "dwa",
      weight: 2,
      note: "全局规划给出路径，局部避障负责突发障碍",
    },
    {
      from: "pure-pursuit",
      to: "lqr-steer",
      weight: 2,
      note: "从几何跟踪规则升级到最优控制",
    },
    {
      from: "lqr-steer",
      to: "mpc-speed-steer",
      weight: 1,
      note: "在 LQR 之上加入滚动预测与硬约束",
    },
    {
      from: "dwa",
      to: "mpc-speed-steer",
      weight: 3,
      note: "局部速度选择与滚动时域思想呼应",
    },
    {
      from: "ekf",
      to: "particle-filter",
      weight: 2,
      note: "从单高斯参数化近似走向多粒子非参数化",
    },
    {
      from: "ekf",
      to: "ekf-slam",
      weight: 2,
      note: "从位姿估计扩展到位姿与路标联合估计",
    },
    {
      from: "lidar-to-grid-map",
      to: "ekf-slam",
      weight: 2,
      note: "先有环境表示，才有同时定位与建图",
    },
    {
      from: "particle-filter",
      to: "fastslam1",
      weight: 2,
      note: "粒子分解让 SLAM 的路标账本不再纠缠",
    },
    {
      from: "ekf-slam",
      to: "fastslam1",
      weight: 2,
      note: "用粒子分解绕开路标协方差的 O(N²) 瓶颈",
    },
    {
      from: "fastslam1",
      to: "fastslam2",
      weight: 1,
      note: "用当拍观测引导粒子提议分布",
    },
    {
      from: "ekf-slam",
      to: "graph-slam",
      weight: 2,
      note: "从递推滤波走向全轨迹图优化",
    },
    {
      from: "fastslam2",
      to: "graph-slam",
      weight: 2,
      note: "从粒子 SLAM 走向稀疏非线性最小二乘",
    },
    {
      from: "lidar-to-grid-map",
      to: "icp-matching",
      weight: 2,
      note: "点云是两帧配准的输入",
    },
    {
      from: "graph-slam",
      to: "icp-matching",
      weight: 2,
      both: true,
      note: "ICP 给图优化提供前端约束，图优化定义 ICP 的服务对象",
    },
    {
      from: "lidar-to-grid-map",
      to: "a-star",
      weight: 3,
      note: "占据栅格成为规划器的地图来源",
    },
    {
      from: "rrt-star",
      to: "dubins-path",
      weight: 2,
      note: "连续折线之后，要满足最小转弯半径",
    },
    {
      from: "mpc-speed-steer",
      to: "dubins-path",
      weight: 2,
      note: "整车运动学与最小转弯半径进入曲线规划",
    },
    {
      from: "dubins-path",
      to: "reeds-shepp",
      weight: 1,
      note: "在最短曲线中加入倒车挡",
    },
    {
      from: "reeds-shepp",
      to: "hybrid-a-star",
      weight: 1,
      note: "把可行曲线接入有障碍的图搜索",
    },
    {
      from: "a-star",
      to: "hybrid-a-star",
      weight: 2,
      note: "栅格搜索给泊车规划提供图搜索骨架",
    },
    {
      from: "hybrid-a-star",
      to: "mpc-speed-steer",
      weight: 3,
      note: "规划出的泊车轨迹交给控制器跟踪",
    },
  ];

  const NODE_W = 148;
  const NODE_H = 46;
  const MAP_W = 1240;
  const MAP_H = 920;
  const nodeById = new Map(NODES.map((node) => [node.id, node]));
  const WEIGHT_COLORS = { 1: "#115e59", 2: "#475569", 3: "#94a3b8" };

  let selectedId = null;
  let hoverId = null;

  const mapSvg = document.getElementById("map-svg");
  const mapStage = document.getElementById("map-stage");
  const detailEl = document.getElementById("node-detail");
  const showAllWeightsEl = document.getElementById("show-all-weights");

  function pad2(value) {
    return String(value).padStart(2, "0");
  }

  function escapeXml(value) {
    return String(value).replace(/[<>&"']/g, (character) => {
      const entities = {
        "<": "&lt;",
        ">": "&gt;",
        "&": "&amp;",
        '"': "&quot;",
        "'": "&apos;",
      };
      return entities[character];
    });
  }

  function categoryOf(node) {
    return CATEGORIES[node.category];
  }

  function rectOfNode(node) {
    return {
      left: node.x - NODE_W / 2,
      right: node.x + NODE_W / 2,
      top: node.y - NODE_H / 2,
      bottom: node.y + NODE_H / 2,
    };
  }

  function insideNode(point, node, margin = 0) {
    const rect = rectOfNode(node);
    return (
      point.x > rect.left - margin &&
      point.x < rect.right + margin &&
      point.y > rect.top - margin &&
      point.y < rect.bottom + margin
    );
  }

  function trimBetween(fromNode, toNode) {
    const dx = toNode.x - fromNode.x;
    const dy = toNode.y - fromNode.y;
    const length = Math.hypot(dx, dy) || 1;
    const ux = dx / length;
    const uy = dy / length;
    const fromDistance = Math.min(
      Math.abs(ux) > 1e-9 ? NODE_W / 2 / Math.abs(ux) : Number.POSITIVE_INFINITY,
      Math.abs(uy) > 1e-9 ? NODE_H / 2 / Math.abs(uy) : Number.POSITIVE_INFINITY
    );
    const toDistance = Math.min(
      Math.abs(ux) > 1e-9 ? NODE_W / 2 / Math.abs(ux) : Number.POSITIVE_INFINITY,
      Math.abs(uy) > 1e-9 ? NODE_H / 2 / Math.abs(uy) : Number.POSITIVE_INFINITY
    );
    return {
      start: {
        x: fromNode.x + ux * fromDistance,
        y: fromNode.y + uy * fromDistance,
      },
      end: {
        x: toNode.x - ux * toDistance,
        y: toNode.y - uy * toDistance,
      },
    };
  }

  function quadraticPoint(start, control, end, t) {
    const one = 1 - t;
    return {
      x: one * one * start.x + 2 * one * t * control.x + t * t * end.x,
      y: one * one * start.y + 2 * one * t * control.y + t * t * end.y,
    };
  }

  function controlPoint(start, end, bend) {
    const dx = end.x - start.x;
    const dy = end.y - start.y;
    const length = Math.hypot(dx, dy) || 1;
    return {
      x: (start.x + end.x) / 2 + (-dy / length) * bend,
      y: (start.y + end.y) / 2 + (dx / length) * bend,
    };
  }

  function countNodeHits(start, control, end, fromId, toId) {
    let hits = 0;
    for (let step = 1; step < 30; step += 1) {
      const point = quadraticPoint(start, control, end, step / 30);
      for (const node of NODES) {
        if (node.id === fromId || node.id === toId) continue;
        if (insideNode(point, node, 8)) {
          hits += 1;
          break;
        }
      }
    }
    return hits;
  }

  function chooseLabelPoint(start, control, end) {
    const candidates = [0.5, 0.42, 0.58, 0.34, 0.66, 0.26, 0.74];
    for (const t of candidates) {
      const point = quadraticPoint(start, control, end, t);
      if (!NODES.some((node) => insideNode(point, node, 16))) {
        return point;
      }
    }
    return quadraticPoint(start, control, end, 0.5);
  }

  function routeEdge(edge) {
    const fromNode = nodeById.get(edge.from);
    const toNode = nodeById.get(edge.to);
    const { start, end } = trimBetween(fromNode, toNode);
    const bends = [0, 20, -20, 44, -44, 76, -76, 112, -112, 154, -154, 204, -204];
    let best = null;

    for (const bend of bends) {
      const control = controlPoint(start, end, bend);
      const hits = countNodeHits(start, control, end, edge.from, edge.to);
      const candidate = { start, end, control, bend, hits };
      if (
        !best ||
        hits < best.hits ||
        (hits === best.hits && Math.abs(bend) < Math.abs(best.bend))
      ) {
        best = candidate;
      }
      if (hits === 0) break;
    }

    const labelPoint = chooseLabelPoint(best.start, best.control, best.end);
    return {
      ...best,
      label: labelPoint,
      path: `M ${best.start.x.toFixed(1)} ${best.start.y.toFixed(1)} Q ${best.control.x.toFixed(1)} ${best.control.y.toFixed(1)} ${best.end.x.toFixed(1)} ${best.end.y.toFixed(1)}`,
    };
  }

  const ROUTED_EDGES = EDGES.map((edge) => ({ edge, geometry: routeEdge(edge) }));

  function markerMarkup(weight) {
    return `
      <marker id="arrow-w${weight}" viewBox="0 0 10 10" refX="8.5" refY="5"
        markerWidth="8" markerHeight="8" markerUnits="userSpaceOnUse" orient="auto-start-reverse">
        <path d="M 0 0 L 10 5 L 0 10 z" fill="${WEIGHT_COLORS[weight]}"></path>
      </marker>`;
  }

  function areaMarkup(key, category) {
    const count = NODES.filter((node) => node.category === key).length;
    const { x, y, w, h } = category.area;
    return `
      <g class="map-area" aria-hidden="true">
        <rect x="${x}" y="${y}" width="${w}" height="${h}" rx="26"
          fill="${category.soft}" stroke="${category.color}"></rect>
        <text class="area-label" x="${x + 18}" y="${y + 30}" fill="${category.color}">${escapeXml(category.label)}</text>
        <text class="area-count" x="${x + w - 18}" y="${y + 30}" text-anchor="end">${count} 门</text>
      </g>`;
  }

  function nodeMarkup(node) {
    const category = categoryOf(node);
    const left = node.x - NODE_W / 2;
    const top = node.y - NODE_H / 2;
    const badgeX = left + 24;
    const nameX = left + 45;
    return `
      <g class="algo-node" data-id="${node.id}" tabindex="0" role="button"
        aria-label="第 ${node.order} 课 ${escapeXml(node.name)}，${escapeXml(category.label)}。点击查看课程信息"
        aria-pressed="false"
        style="--cat:${category.color};--cat-soft:${category.soft}">
        <title>第 ${node.order} 课 · ${escapeXml(node.fullName)}</title>
        <rect class="node-box" x="${left}" y="${top}" width="${NODE_W}" height="${NODE_H}" rx="14"></rect>
        <circle class="node-order-bg" cx="${badgeX}" cy="${node.y}" r="13"></circle>
        <text class="node-order" x="${badgeX}" y="${node.y}">${pad2(node.order)}</text>
        <text class="node-name" x="${nameX}" y="${node.y}">${escapeXml(node.name)}</text>
      </g>`;
  }

  function edgeMarkup(routed) {
    const { edge, geometry } = routed;
    const markerStart = edge.both ? ` marker-start="url(#arrow-w${edge.weight})"` : "";
    return `
      <g class="edge-group w${edge.weight}" data-from="${edge.from}" data-to="${edge.to}" data-weight="${edge.weight}" aria-hidden="true">
        <path class="edge" d="${geometry.path}" marker-end="url(#arrow-w${edge.weight})"${markerStart}></path>
        <g class="weight-label" transform="translate(${geometry.label.x.toFixed(1)} ${geometry.label.y.toFixed(1)})">
          <circle r="10"></circle>
          <text>${edge.weight}</text>
        </g>
      </g>`;
  }

  function renderMap() {
    const sortedAreas = Object.entries(CATEGORIES)
      .map(([key, category]) => areaMarkup(key, category))
      .join("");
    const sortedEdges = ROUTED_EDGES
      .slice()
      .sort((a, b) => b.edge.weight - a.edge.weight)
      .map(edgeMarkup)
      .join("");
    const sortedNodes = NODES
      .slice()
      .sort((a, b) => a.order - b.order)
      .map(nodeMarkup)
      .join("");

    mapSvg.setAttribute("viewBox", `0 0 ${MAP_W} ${MAP_H}`);
    mapSvg.innerHTML = `
      <defs>
        ${Object.keys(WEIGHT_INFO).map((weight) => markerMarkup(Number(weight))).join("")}
      </defs>
      <g class="area-layer">${sortedAreas}</g>
      <g class="edge-layer">${sortedEdges}</g>
      <g class="node-layer">${sortedNodes}</g>`;
  }

  function setStats() {
    const set = (id, value) => {
      const element = document.getElementById(id);
      if (element) element.textContent = String(value);
    };
    set("stat-courses", NODES.length);
    set("stat-modules", Object.keys(CATEGORIES).length);
    set("stat-edges", EDGES.length);
  }

  function renderCourseIndex() {
    const list = document.getElementById("course-list");
    if (!list) return;
    list.innerHTML = NODES
      .slice()
      .sort((a, b) => a.order - b.order)
      .map((node) => {
        const category = categoryOf(node);
        return `
          <a class="course-card" href="${node.href}" style="--cat:${category.color}" title="${escapeXml(node.question)}">
            <span class="course-card-number">${pad2(node.order)}</span>
            <div>
              <div class="course-card-name">
                <strong>${escapeXml(node.name)}</strong>
                <span class="course-card-cat">${escapeXml(category.label)}</span>
              </div>
              <span class="course-card-question">${escapeXml(node.question)}</span>
            </div>
          </a>`;
      })
      .join("");
  }

  function relationRows(items, arrow) {
    return items
      .map(({ edge, other }) => {
        const weightInfo = WEIGHT_INFO[edge.weight];
        return `
          <button class="relation-row" type="button" data-select-node="${other.id}"
            aria-label="选择 ${escapeXml(other.name)}；边权 ${edge.weight}，${escapeXml(weightInfo.label)}">
            <span class="relation-weight w${edge.weight}" title="${escapeXml(weightInfo.label)}">${edge.weight}</span>
            <span>
              <span class="relation-title">${escapeXml(other.name)}</span>
              <span class="relation-note">${escapeXml(edge.note)}</span>
            </span>
            <span class="relation-arrow" aria-hidden="true">${arrow}</span>
          </button>`;
      })
      .join("");
  }

  function sortedRelations(edge) {
    return edge
      .slice()
      .sort((a, b) => a.weight - b.weight || a.other.order - b.other.order);
  }

  function renderDetail() {
    if (!selectedId) {
      renderDetailIntro();
      return;
    }

    const node = nodeById.get(selectedId);
    const category = categoryOf(node);
    const incoming = EDGES
      .filter((edge) => edge.to === node.id && !edge.both)
      .map((edge) => ({ edge, other: nodeById.get(edge.from) }));
    const outgoing = EDGES
      .filter((edge) => edge.from === node.id && !edge.both)
      .map((edge) => ({ edge, other: nodeById.get(edge.to) }));
    const mutual = EDGES
      .filter((edge) => edge.both && (edge.from === node.id || edge.to === node.id))
      .map((edge) => ({
        edge,
        other: nodeById.get(edge.from === node.id ? edge.to : edge.from),
      }));

    const groups = [
      { title: "从这里出发", items: sortedRelations(outgoing), arrow: "→" },
      { title: "指向这里", items: sortedRelations(incoming), arrow: "←" },
      { title: "双向关联", items: sortedRelations(mutual), arrow: "↔" },
    ].filter((group) => group.items.length > 0);
    const preps = node.preps || (node.prep ? [node.prep] : []);

    detailEl.innerHTML = `
      <p class="eyebrow">第 ${pad2(node.order)} 课 · ${escapeXml(category.label)}</p>
      <h2>${escapeXml(node.name)}</h2>
      <p class="detail-subtitle">${escapeXml(node.fullName)}</p>
      <p class="detail-question">${escapeXml(node.question)}</p>
      <a class="button primary detail-cta" href="${node.href}">进入第 ${node.order} 课 · 线框 →</a>
      ${
        preps
          .map(
            (prep) => `
        <a class="detail-prep" href="${prep.href}">
          <span class="detail-prep-copy">
            <span class="detail-prep-label">${escapeXml(prep.label)}</span>
            <strong>${escapeXml(prep.title)}</strong>
            <span class="detail-prep-note">${escapeXml(prep.note)}</span>
          </span>
          <span class="detail-prep-arrow" aria-hidden="true">→</span>
        </a>`
          )
          .join("")
      }
      <div class="detail-relations">
        ${groups
          .map(
            (group) => `
              <section class="relation-group">
                <div class="relation-group-head">
                  <span>${group.title}</span>
                  <span>${group.items.length} 条</span>
                </div>
                ${relationRows(group.items, group.arrow)}
              </section>`
          )
          .join("")}
      </div>
      <p class="detail-rule">边权 1 直接下一步 · 2 强前置或融合 · 3 跨模块联系。地图只保留主要学习衔接，不是完整依赖清单。</p>`;
    detailEl.scrollTop = 0;
  }

  function renderDetailIntro() {
    detailEl.innerHTML = `
      <div class="detail-intro">
        <p class="eyebrow">节点详情</p>
        <h2>先点一个节点</h2>
        <p>点开任意节点，这里会显示它的核心问题、前置和后续关系，以及进入导学的入口。悬停节点可以预览与它相连的边。</p>
        <a class="button ghost detail-cta" href="./dijkstra/index.html">从 01 · Dijkstra 开始</a>
      </div>`;
    detailEl.scrollTop = 0;
  }

  function updateFocus() {
    const activeId = hoverId || selectedId;
    mapSvg.querySelectorAll(".algo-node").forEach((nodeEl) => {
      const isSelected = nodeEl.dataset.id === selectedId;
      const isHover = nodeEl.dataset.id === hoverId;
      nodeEl.classList.toggle("is-selected", isSelected);
      nodeEl.classList.toggle("is-hover", isHover);
      nodeEl.setAttribute("aria-pressed", String(isSelected));
    });
    mapSvg.querySelectorAll(".edge-group").forEach((edgeEl) => {
      const incident =
        activeId &&
        (edgeEl.dataset.from === activeId || edgeEl.dataset.to === activeId);
      edgeEl.classList.toggle("is-focus", Boolean(incident));
      edgeEl.classList.toggle("is-dim", Boolean(activeId) && !incident);
    });
  }

  function selectNode(id) {
    if (!nodeById.has(id)) return;
    selectedId = selectedId === id ? null : id;
    updateFocus();
    renderDetail();
  }

  function setHover(id) {
    if (hoverId === id) return;
    hoverId = id;
    updateFocus();
  }

  function nodeFromTarget(target) {
    return target && target.closest ? target.closest(".algo-node") : null;
  }

  function bindMapEvents() {
    mapSvg.addEventListener("pointerover", (event) => {
      const nodeEl = nodeFromTarget(event.target);
      if (nodeEl) setHover(nodeEl.dataset.id);
    });

    mapSvg.addEventListener("pointerout", (event) => {
      const nodeEl = nodeFromTarget(event.target);
      if (!nodeEl) return;
      if (event.relatedTarget && nodeEl.contains(event.relatedTarget)) return;
      setHover(null);
    });

    mapSvg.addEventListener("focusin", (event) => {
      const nodeEl = nodeFromTarget(event.target);
      if (nodeEl) setHover(nodeEl.dataset.id);
    });

    mapSvg.addEventListener("focusout", (event) => {
      const nodeEl = nodeFromTarget(event.target);
      if (!nodeEl) return;
      if (event.relatedTarget && nodeEl.contains(event.relatedTarget)) return;
      setHover(null);
    });

    mapSvg.addEventListener("click", (event) => {
      const nodeEl = nodeFromTarget(event.target);
      if (nodeEl) {
        selectNode(nodeEl.dataset.id);
      } else {
        selectedId = null;
        updateFocus();
        renderDetail();
      }
    });

    mapSvg.addEventListener("keydown", (event) => {
      const nodeEl = nodeFromTarget(event.target);
      if (!nodeEl) return;
      if (event.key === "Enter" || event.key === " ") {
        event.preventDefault();
        selectNode(nodeEl.dataset.id);
      }
    });
  }

  function init() {
    setStats();
    renderMap();
    renderCourseIndex();
    renderDetailIntro();
    updateFocus();
    bindMapEvents();

    showAllWeightsEl.addEventListener("change", () => {
      mapStage.classList.toggle("show-all-weights", showAllWeightsEl.checked);
    });

    detailEl.addEventListener("click", (event) => {
      const target = event.target.closest("[data-select-node]");
      if (!target) return;
      selectedId = null;
      selectNode(target.dataset.selectNode);
    });
  }

  init();
})();
