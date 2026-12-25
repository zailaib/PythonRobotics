# 图优化 SLAM (Graph-Based SLAM) · 可点击交互线框

本目录是第 13 课（M4 里程碑第 4 课 · 现代 SLAM 收官）**图优化 SLAM（Graph-Based SLAM / Pose-Graph Optimization）**的自包含前端交互线框，配套课程脚本见 [`../../graph-slam-lesson.md`](../../graph-slam-lesson.md)。

## 文件说明

- `generate_data.py`：纯 Python 标准库预计算脚本，严格复刻并直接导入仓库 [`SLAM/GraphBasedSLAM/graph_based_slam.py`](../../../SLAM/GraphBasedSLAM/graph_based_slam.py) 调用 `graph_based_slam(x_init, hz)` 逐元素核对 51 个三维历史位姿节点全局优化解 `x_opt`（最大绝对误差 `2.04 × 10⁻¹¹ < 10⁻¹⁰`）。
- `data.js`：由 `generate_data.py` 自动生成的确定性教学数据包（禁止手改）。
- `index.html` / `styles.css` / `drawing.js` / `app.js`：零外部依赖的中文交互界面，包含概览页、六章导学、51 节点全历史位姿图平差对照、`calc_edge` 虚拟测量边反投影几何、`6×6`（`18×18`）全局信息矩阵 `H` 四宫格稀疏拼装沙盘、画布直接点选回环锚点预测、规范自由度与 Gauss-Newton 迭代曲线、分段回环溯源跃变及四大 SLAM 流派收官总表。
- `screenshots/`：1440×900 桌面视口无头浏览器走查截图。

## 本地预览与重生成数据

```bash
# 重新生成教学数据并校验与仓库源码一致性
python3 specs/wireframes/graph-slam/generate_data.py

# 启动静态服务器预览全部 13 门课
python3 -m http.server 8124 --directory specs/wireframes
# 浏览器打开 http://127.0.0.1:8124/graph-slam/index.html
```

## 平台约束核对

- 纯中文界面与讲解（算法符号与代码标识保留英文）；
- 不读写 `localStorage` / `sessionStorage`，刷新页面回到概览页；
- 所有轨迹、虚拟测量边残差、分块海森矩阵与 Gauss-Newton 收敛曲线均来自真实 Python 算法执行。
