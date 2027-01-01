# Reeds-Shepp 前进+倒车最短路径规划（Reeds-Shepp Path Planning）· 详细讲解脚本

| 项目 | 内容 |
| --- | --- |
| 课程 ID | `reeds_shepp_basics` |
| 版本 | 2（重写稿 · 含 Archify 流水线图解） |
| 适用算法 | `path_planning.reeds_shepp_path`（支持零速倒车换向的最小转弯半径最短光滑曲线规划），v1 |
| 素材来源 | `PathPlanning/ReedsSheppPath/reeds_shepp_path_planning.py`、`docs/modules/7_path_planning/reeds_shepp_path/` |
| 前置概念桥 | [`specs/reverse-cusp-bridge-lesson.md`](reverse-cusp-bridge-lesson.md)（[`specs/wireframes/reverse-cusp/index.html`](wireframes/reverse-cusp/index.html)） |
| 配套线框 | [`specs/wireframes/reeds-shepp/index.html`](wireframes/reeds-shepp/index.html) |
| 架构图解 | [`specs/wireframes/reeds-shepp/reeds-shepp-workflow.svg`](wireframes/reeds-shepp/reeds-shepp-workflow.svg)（`tt-a1i/archify` 仓库证据校验生成） |
| 配套数据 | [`specs/wireframes/reeds-shepp/data.js`](wireframes/reeds-shepp/data.js) |
| 状态 | 六章导学、零速换挡尖点与 `±180°` 短弧法则、双魔镜 `12×4=48` 对称展开、三把原地掉头与等弧侧移、`90°` 直角过渡弧与五段封顶、点选前只公开几何线索的画布及换挡罚分/邻车碰撞引出第 20 课，均已完成 |

## 1. 课程定位与递进主线

### 1.1 怎样从第 18 课“无倒挡绕大圈”升级到第 19 课，再引向终章第 20 课

在第 18 课（[Dubins 纯前向曲线](wireframes/dubins-path/index.html)）收尾时，学习者看到严禁倒车的小车为了往正后方退 `1.0 m`，要走 `7.28 m` 的掉头路线并撞上窄墙。经由 [第 18.5 课：倒车尖点、双魔镜对称与三把揉库](reverse-cusp-bridge-lesson.md) 搭桥，本课顺着驾驶常识自然推进：

1. **用“零速换挡、前后车头朝向连续”说明尖点为什么可行**：区别于不可行驶的硬折线拐角，换挡尖点 `◆` 处车辆先刹停到零速（`v = 0`），倒车结束与前进发车共享同一切线朝向（与 [第 17 课：MPC](wireframes/mpc-speed-steer/index.html) 第 4 章的尖点自动换挡闭环呼应）；同时把圆弧角度规整收窄至 `-180° ~ +180°`，避免超过半圈的大弧。
2. **用“倒放录像 + 左右照镜”两种镜像对称处理 48 种候选组合**：不必死记 48 个字母串——6 大几何家族只需编写 12 套基础几何式，经原样、倒放录像（正退互换）、左右照镜（左右互换）与双镜同开四次调用，覆盖全部 48 个候选槽位；并结合 **Archify 全流程架构图** 理解“48 槽展开 → `set_path` 近似去重与步长守卫 → 正负步长插值 → 绝对值总轮距择优 → 下游交棒”的流程。
3. **把抽象曲线族对应到驾校常见的三种操作**：`L⁺|R⁻|L⁺` 原地 `180°` 三把掉头（右满舵倒车让车头继续逆时针左转，负负得正三次叠角）、`R⁺|L⁻R⁻|L⁺` 对称等长倒车圆弧 S 弯侧移、以及相邻垂直车位换库中“换向圆接直道必转满 `90°` 四分之一圆（全局最多 5 段封顶）”。
4. **用“换挡顿挫罚分”与“中间邻车碰撞”引出终章第 20 课**：在第 6 章看到纯无障碍解析捷径会穿过邻车，由此进入三部曲终章 [第 20 课：Hybrid A* 有障碍自动泊车路径规划](wireframes/hybrid-a-star/index.html)。

### 1.2 全流程流水线与守卫分支图解（Archify 生成）

![Reeds-Shepp 正倒挡曲线求解流水线与泊车衔接](wireframes/reeds-shepp/reeds-shepp-workflow.svg)

### 1.3 首读简化与公开线索原则

- **首屏与画布不展示源码**：首屏与画布批注用零速换挡尖点、双魔镜对称、对称等弧 S 弯等直观语言呈现，把 `mod2pi`、`generate_path`、`timeflip / reflect`、`set_path` 及 12 个基础函数名统一收入概览与第 1~5 章折叠区。
- **概览第 4 卡显式拆分**：明确区分**硬前提与假设**（允许零速换挡尖点且前后朝向连续、转弯半径不小于极限 `R`、空旷无障碍平面不检测碰撞、原版不计挂挡停车耗时）与**性能与适用范围（不是硬前提）**（48 槽常数次直算，窄区省路 `50%~85%`；真实车库需结合第 20 课 Hybrid A* 三维避障搜索与换挡罚分）。
- **第 5 章画布点选前只公开线索**：点选前公开起止车姿、最小半径 `R = 10 m`、纯前向 `71.51 m` 基准及正倒线型观察线索，画布徽章、右侧列表与按钮均不提前显示候选米数或最优标记。

## 2. 基准场景与实算关键数值

全部数据由 [`specs/wireframes/reeds-shepp/generate_data.py`](wireframes/reeds-shepp/generate_data.py) 直接调用仓库 `reeds_shepp_path_planning.py` 实算核验（最大逐点误差 `0.000e+00`）：

- **第 1 & 5 章仓库 `main()` 默认考题 `(-1, -4, -20°) → (5, 5, +25°), R = 10.0 m`**：纯前向 Dubins `RSR = 71.511 m`；去重后 5 条正倒候选为 **`R⁻|L⁺R⁺ = [-5.229, +8.522, +5.897] → 总轮距 19.647 m`（最短，少 `72.5%`）**、`R⁺|L⁻R⁻|L⁺ = 28.344 m`、`L⁻R⁻|L⁺ = 32.981 m`、`L⁺R⁺|L⁻R⁻ = 34.165 m`、`R⁺|L⁻|R⁺ = 54.978 m`；正后方退 1 米题 `7.283 m` 缩回 **`S⁻ = 1.000 m`**。
- **第 2 章双魔镜四重对称 `(0,0,0°) → (0.6, 0.35, +135°), R = 1.0 m`**：单函数 `left_x_right_x_left` 产出 `L⁺|R⁻|L⁺ (2.356 m)`、`L⁻|R⁺|L⁻ (3.927 m)`、`R⁺|L⁻|R⁺ (3.927 m)`、`R⁻|L⁺|R⁻ (2.356 m)` 四条精确同终点路线。
- **第 3 章窄空间揉库的两种操作（`R = 1.0 m`）**：原地 `180°` 三把掉头 `L⁺|R⁻|L⁺ = [+1.047, -1.047, +1.047] = 3.142 m (π)`（对比纯前向 `7.330 m`）；侧方横移 `1.5 m` 揉库 `R⁺|L⁻R⁻|L⁺ = [+0.524, -1.065, -1.065, +0.524] = 3.177 m`（对比纯前向 `7.783 m`）。
- **第 4 & 6 章垂直车位换库 `(0,0,+90°) → (4.5,0,+90°), R = 1.0 m`**：最短滚距 `L⁺|R⁻₉₀S⁻L⁻₉₀|R⁺ = 5.952 m`（2 次换挡）；轻度换挡罚分下最短 `R⁺S⁺L⁺|R⁻`（滚距 `6.094 m`，仅 1 次换挡）；重罚倒车换挡下最短 `R⁺S⁺L⁺ = 6.496 m`（0 次换挡）；中间放入邻车障碍后 5 条无障碍捷径都穿过邻车，引出第 20 课 Hybrid A*。
