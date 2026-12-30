# 图优化 SLAM (Graph-Based SLAM) · 可点击交互线框

本目录是第 13 课（M4 里程碑第 4 课 · 现代 SLAM 收官）**图优化 SLAM（Graph-Based SLAM / Pose-Graph Optimization）**的自包含前端交互线框，配套课程脚本见 [`../../graph-slam-lesson.md`](../../graph-slam-lesson.md)，前置概念桥见 [`../spring-graph/index.html`](../spring-graph/index.html)（第 12.5 课）。

## 文件说明

- `generate_data.py`：纯 Python 标准库预计算脚本，严格复刻并直接导入仓库 [`SLAM/GraphBasedSLAM/graph_based_slam.py`](../../../SLAM/GraphBasedSLAM/graph_based_slam.py) 调用 `graph_based_slam(x_init, hz)` 逐元素核对 51 个三维历史位姿节点全局优化解 `x_opt`（最大绝对误差 `2.04 × 10⁻¹¹ < 10⁻¹⁰`）。
- `data.js`：由 `generate_data.py` 自动生成的确定性教学数据包（禁止手改）。
- `index.html` / `styles.css` / `drawing.js` / `app.js`：零外部依赖的第一性原理中文交互界面，首屏与正文优先使用“留住全部历史脚印、同路标双视线合一连成橡皮筋、一筋只填四格、钉死起点多轮重瞄”等物理直觉语言，源码标识与矩阵推导收进折叠深入栏；包含概览页、六章导学、预公开线索的回环节点画布点选及四大 SLAM 流派收官总表。
- `screenshots/`：1440×900 桌面视口无头浏览器走查截图。

## 本地预览与重生成数据

```bash
# 重新生成教学数据并校验与仓库源码一致性
python3 specs/wireframes/graph-slam/generate_data.py

# 启动静态服务器预览全部课程与概念桥
python3 -m http.server 8124 --directory specs/wireframes
# 浏览器打开 http://127.0.0.1:8124/graph-slam/index.html
```

## 平台约束核对

- 纯中文界面与讲解（源码标识与正规方程推导收入折叠对照区）；
- 不读写 `localStorage` / `sessionStorage`，刷新页面回到概览页；
- 所有轨迹、共视边裂口、分块刚度表与逐轮收敛曲线均来自真实 Python 算法执行。
