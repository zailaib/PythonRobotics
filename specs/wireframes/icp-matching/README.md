# ICP 迭代最近点配准 (Iterative Closest Point) · 可点击交互线框

本目录是第 14 课（M4 里程碑第 5 课 · SLAM 感知前端收官）**ICP 迭代最近点配准（Iterative Closest Point Matching）**的自包含前端交互线框，配套课程脚本见 [`../../icp-matching-lesson.md`](../../icp-matching-lesson.md)。

## 文件说明

- `generate_data.py`：纯 Python 标准库预计算脚本，严格复刻并直接导入仓库 [`SLAM/ICPMatching/icp_matching.py`](../../../SLAM/ICPMatching/icp_matching.py) 同时核对 2D 与 3D 点云配准结果 `(R, T)`（2D 最大绝对误差 `0.0`，3D 最大绝对误差 `1.55 × 10⁻¹⁵`）。
- `data.js`：由 `generate_data.py` 自动生成的确定性教学数据包（禁止手改）。
- `index.html` / `styles.css` / `drawing.js` / `app.js`：零外部依赖的中文交互界面，包含概览页、六章导学、60 点走廊激光扫描交替收敛、8 点拐角画布直接点选最近邻错配与重关联纠错、去质心平移旋转解耦、`2×2` SVD 能量谷底曲线、`3×3` 齐次矩阵累乘，以及 `+135°` 局部极小值陷阱、`15%` 杂波外点与 45 点 **3D 立体点云（`4×4 H`）** 配准展示。
- `screenshots/`：1440×900 桌面视口无头浏览器走查截图。

## 本地预览与重生成数据

```bash
# 重新生成教学数据并校验与仓库源码一致性
python3 specs/wireframes/icp-matching/generate_data.py

# 启动静态服务器预览全部 14 门课
python3 -m http.server 8124 --directory specs/wireframes
# 浏览器打开 http://127.0.0.1:8124/icp-matching/index.html
```

## 平台约束核对

- 纯中文界面与讲解（算法符号与代码标识保留英文）；
- 不读写 `localStorage` / `sessionStorage`，刷新页面回到概览页；
- 所有点云配准轨迹、最近邻关联、SVD 矩阵分解与 3D 立体变换均来自真实 Python 算法执行。
