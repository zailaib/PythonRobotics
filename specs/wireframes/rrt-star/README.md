# RRT* 导学课程 · 可点击交互线框

本目录是平台认知学习顺序第 6 课（首期 v1 收官课）**RRT*（渐近最优随机树）**（`path_planning.rrt_star` / `rrt_star_basics`）的自包含可点击交互线框，配套分镜规格见 [`specs/rrt-star-lesson.md`](../../rrt-star-lesson.md) 与总纲 [`specs/interactive-web-platform.md`](../../interactive-web-platform.md)。

## 文件说明

- `generate_data.py`：沿用第 5 课同一 `15 m × 15 m` 连续障碍场景与基线种子 `seed = 1188`（及对照种子 `7`、`88`），按仓库 [`PathPlanning/RRTStar/rrt_star.py`](../../../PathPlanning/RRTStar/rrt_star.py) 真实运行预生成六章教学事实，并直接导入仓库 `RRTStar` 类逐节点 `(x, y, cost, parent)` 与输出路径断言一致。
- `data.js`：预生成的确定性教学事实包（`window.RRT_STAR_WIREFRAME`）。
- `index.html` / `styles.css`：与前五课统一视觉语言的纯中文概览与六章导学外壳。
- `drawing.js`：连续空间辐射树、邻域选父放大视图、保留旧父边虚线的重连与子树传播视图、联动的 `best_cost(iter)` 阶梯曲线与 `r(n)` 动态半径曲线。
- `app.js`：六章交互逻辑、画布节点与曲线阶段点直接点击命中、单变量受控实验与零持久化会话状态。
- `screenshots/`：无头 Chromium 自动走查生成的桌面端审阅截图。

## 本地预览与重生成数据

```bash
# 重新生成教学数据并核对仓库 RRTStar 源码一致性
python3 specs/wireframes/rrt-star/generate_data.py

# 启动静态服务器（v1 全部六门课程已相互链通）
python3 -m http.server 8765 --directory specs/wireframes
# 浏览器打开 http://127.0.0.1:8765/rrt-star/index.html
```

## 约束核对

- 仅使用中文界面与讲解文案，无多语言切换。
- 不读写 `localStorage` 或 `sessionStorage`，刷新回到概览。
- 全部候选父节点代价、子树重连差额、代价阶梯曲线与碰撞检查次数均取自 `PathPlanning/RRTStar/rrt_star.py` 真实计算。

## 首读顺序

- 概览先用“新节点周围的一圈老节点”和“从起点出发的总路程”讲清两条改造，不提前使用 `cost`、`Choose Parent`、`Rewire` 等术语。
- “邻域”到第 2 章开始比较候选时才命名；第 2 章先描述“周围半径 `r` 内的一圈老节点”，再把它叫作“邻域”。
- 规则轨用日常语言描述；第 5 章标题先写作“比较半径、计算量与参数”，避免章节索引提前出现术语。
