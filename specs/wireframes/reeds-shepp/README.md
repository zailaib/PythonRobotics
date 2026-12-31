# Reeds-Shepp 前进+倒车最短路径规划（Reeds-Shepp Path Planning）· 交互线框

本目录是平台 **第 19 课：Reeds-Shepp 前进/倒车最短路径规划** 的第一性原理重塑版纯前端交互导学线框，承接 [第 18 课 Dubins 纯前向曲线](../dubins-path/index.html)、[第 17 课 MPC 尖点闭环跟踪](../mpc-speed-steer/index.html) 与前置概念桥 [第 18.5 课：倒车尖点、双魔镜对称与三把揉库](../reverse-cusp/index.html)，并直通终章 [第 20 课 Hybrid A* 有障碍自动泊车规划](../hybrid-a-star/index.html)。

## 全流程流水线与守卫架构图（Archify 生成）

![Reeds-Shepp 正倒挡曲线求解流水线与泊车衔接](./reeds-shepp-workflow.svg)

## 文件清单

- `index.html`：概览（显式拆分**硬前提与假设** vs **性能与适用范围**、内嵌 `Archify` 全流程流水线矢量图、衔接第 18.5 课概念桥、收纳二遍源码速查折叠区）与六章导学双视图外壳（顶栏 `.brand` 直回 [20 课算法地图](../index.html)）。
- `reeds-shepp-workflow.svg`：基于 `tt-a1i/archify` 对照仓库源码行级证据校验导出的零脚本、零存储纯中文静态矢量流水线图。
- `styles.css` / `drawing.js` / `app.js`：纯中文、无状态（零 `localStorage` / `sessionStorage` 写入，刷新即回到概览）六章导学交互界面与正倒挡尖点几何 Canvas 渲染，含第 5 章公开几何线索卡与第 1~5 章源码精读折叠区。
- `generate_data.py` & `data.js`：直接导入仓库 [`PathPlanning/ReedsSheppPath/reeds_shepp_path_planning.py`](../../../PathPlanning/ReedsSheppPath/reeds_shepp_path_planning.py) 实算核验 12 组典型算例及候选全集（误差 `0.000e+00`，`data.js` 勿手工编辑）。

## 本地预览

```bash
python3 -m http.server 8090 --directory specs/wireframes
# 浏览器访问 http://127.0.0.1:8090/reeds-shepp/index.html
```
