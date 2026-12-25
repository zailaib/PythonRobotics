# FastSLAM 2.0 观测引导提议同时定位与建图 · 可点击交互线框

本目录是第 12 课（M4 里程碑第 3 课）**FastSLAM 2.0 观测引导提议同时定位与建图**的自包含前端交互线框，配套课程脚本见 [`../../fastslam2-lesson.md`](../../fastslam2-lesson.md)。

## 文件说明

- `generate_data.py`：纯 Python 标准库预计算脚本，严格复刻并直接导入仓库 [`SLAM/FastSLAM2/fast_slam2.py`](../../../SLAM/FastSLAM2/fast_slam2.py) 逐帧核对 500 拍加权位姿 `x_est`、各粒子位姿/权重、`3×3` 局部位姿矩阵 `self.P` 及 `8×2` 路标滤波器（最大绝对误差 `2.84 × 10⁻¹⁴ < 10⁻¹¹`）。
- `data.js`：由 `generate_data.py` 自动生成的确定性教学数据包（禁止手改）。
- `index.html` / `styles.css` / `drawing.js` / `app.js`：零外部依赖的中文交互界面，包含概览页、六章导学、盲撒脱靶与观测牵引对照、`Hv` 与 `Hf` 双雅可比几何、信息矩阵精度融合、画布直接点选牵引力预测、五步“车图双修”流水线及 FastSLAM 1.0 vs 2.0 同台对决。
- `screenshots/`：1440×900 桌面视口无头浏览器走查截图。

## 本地预览与重生成数据

```bash
# 重新生成教学数据并校验与仓库源码一致性
python3 specs/wireframes/fastslam2/generate_data.py

# 启动静态服务器预览全部 12 门课
python3 -m http.server 8124 --directory specs/wireframes
# 浏览器打开 http://127.0.0.1:8124/fastslam2/index.html
```

## 平台约束核对

- 纯中文界面与讲解（算法符号与代码标识保留英文）；
- 不读写 `localStorage` / `sessionStorage`，刷新页面回到概览页；
- 所有轨迹、协方差椭圆、雅可比矩阵与双算法对照曲线均来自真实 Python 算法执行。
