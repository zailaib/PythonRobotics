# Stanley 控制导学交互线框

这是认知顺序第 4 门课（Stanley，`stanley_basics`）的完整交互线框评审稿，承接第 3 课 [Pure Pursuit](../pure-pursuit/index.html)，验证从“单规则远视圆弧”提升到“前轴双误差分量合成 + 增益/车速/限幅耦合”后的导学交互体验。

## 打开方式

直接用浏览器打开 `index.html` 即可（无构建步骤、无外部依赖或网络请求）。推荐在仓库根目录挂载 `specs/wireframes` 启动静态服务以支持跨课跳转：

```bash
python3 -m http.server 8765 --bind 127.0.0.1 --directory specs/wireframes
```

然后访问 <http://127.0.0.1:8765/stanley/>。

## 包含什么

- 中文概览：一句话问题、解决什么问题、算法目标、核心思想、前提与边界、先修（可点击进入 [Pure Pursuit](../pure-pursuit/index.html)、[A*](../a-star/index.html)、[Dijkstra](../dijkstra/index.html)）、可折叠术语表、学习成果与六章学习路线。
- 六章可点击导学：
  1. **为什么看前轴**：在直道斜切与入弯处对比前轴投影点 `P_f` 与后轴投影点 `P_r`，验证前轴瞬时速度方向直联前轮指向 `yaw + δ`。
  2. **两个误差，不是一种误差**：明确仓库 `θ_e` 与 `e` 正负号约定（统一左打为正），切换四种典型车姿并判断两分量同号叠加与异号阻尼。
  3. **朝向项：先把车摆正**：严格区分“当前帧转向角分量分解”与“缺项仿真对照（只用 `θ_e` / 只用 `θ_d` / 完整两项）”，直观展示缺项导致平行偏离或无阻尼穿过路径振荡。
  4. **横向项：把前轴拉回路径**：用 `v` 与 `k·e` 直角三角形可视化 `θ_d = atan2(k·e, v)`，先预测提速后 `θ_d` 的变化，再自由切换车速（含 `v = 0` 边界）与增益。
  5. **两项叠加并闭环**：按“① 找最近点 → ② 算 `θ_e` → ③ 算 `θ_d` → ④ 合成推进”四微步拆解闭环，配备起步同正限幅、汇入异号回正与过弯切线跟踪三个真实时刻书签。
  6. **增益、速度与稳定性**：纵向里程严格对齐的**三联视窗**（前轴轨迹 + 横向误差 `e(x)` + 前轮转角 `δ(x)`），提供单变量受控实验一（只改 `k = 0.15 / 0.50 / 10.0`，直观暴露高增益 103 次高频锯齿抖振）与实验二（只改目标车速 `12 / 30 / 45 km/h`），结尾给出规则卡。
- 每章包含本步目的、主动交互、错因反馈、提示、“我不知道，先看答案”与不扣分可重试的理解检查。

## 设计约束

- 全中文界面与文案，无多语言切换。
- 不记录学习进度、完成状态或上次位置，不使用 `localStorage` / `sessionStorage`；刷新回到概览。
- 严格区分“对当前转向角的分量分解”与“另跑一套控制器的受控实验对照”。

## 数据来源与边界

`data.js` 由纯标准库脚本 `generate_data.py` 生成并断言校验，且在生成阶段直接导入仓库 `PathTracking/stanley_control/stanley_control.py` 逐帧核对默认运行全部状态与控制输出。

当前线框**未包含** FastAPI 后端、子进程运行隔离与自由实验工作区；生产版本的所有轨迹与分解数值必须由后端核心实时提供。

## 文件

- `index.html`：概览与导学页面结构；
- `styles.css`：视觉样式、转向分量分解卡片与响应式布局；
- `drawing.js`：等比例世界坐标、前轴/后轴四轮车模、直角三角形几何与三联同步图表渲染；
- `app.js`：六章交互状态、四阶段微步骤、书签与受控实验切换；
- `data.js`：预计算仿真与分量分解数据（由脚本生成，请勿手改）；
- `generate_data.py`：纯 Python 标准库数据生成与仓库源码一致性校验脚本；
- `screenshots/`：关键页面评审截图。

完整课程脚本见 [Stanley 详细讲解脚本](../../stanley-lesson.md)，平台总规格见 [交互式算法学习平台规格](../../interactive-web-platform.md)。

## 评审截图

- [概览](screenshots/overview.png)
- [第 1 章：前轴与后轴投影对比](screenshots/chapter-1-front-axle.png)
- [第 2 章：双误差正负号与分量分解](screenshots/chapter-2-two-errors.png)
- [第 3 章：缺项仿真轨迹对照](screenshots/chapter-3-heading-ablation.png)
- [第 4 章：横向项直角三角形与速度影响](screenshots/chapter-4-crosstrack.png)
- [第 5 章：两项叠加闭环与异号阻尼](screenshots/chapter-5-closed-loop.png)
- [第 6 章：三联视窗展示高增益打舵抖振](screenshots/chapter-6-stability.png)
