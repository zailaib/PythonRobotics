# FastSLAM 2.0 观测引导分身同时定位与建图 · 可点击交互线框

本目录是第 12 课（M4 里程碑第 3 课）**FastSLAM 2.0 观测引导分身同时定位与建图**的自包含前端交互线框，配套课程脚本见 [`../../fastslam2-lesson.md`](../../fastslam2-lesson.md)，前置概念桥见 [`../precision-proposal/index.html`](../precision-proposal/index.html)。

## 文件说明

- `generate_data.py`：纯 Python 标准库预计算脚本，严格复刻并直接导入仓库 [`SLAM/FastSLAM2/fast_slam2.py`](../../../SLAM/FastSLAM2/fast_slam2.py) 逐帧核对 500 拍加权位姿 `x_est`、各分身位姿/分数、`3×3` 车位矩阵 `self.P` 及 `8×2` 路标小账本（最大绝对误差 `2.84 × 10⁻¹⁴ < 10⁻¹¹`）。
- `data.js`：由 `generate_data.py` 自动生成的确定性教学数据包（禁止手改）。
- `index.html` / `styles.css` / `drawing.js` / `app.js`：零外部依赖的中文交互界面，按第一性原理组织首读体验（先直觉现象、后矩阵符号与源码折叠），包含概览页、六章导学、32 分身盲撒 vs 读数拉回对照、`8-6-10` 变化率几何、把握度合成椭圆、处境预公开的四角分身牵引力点选、单拍五步接力及 FastSLAM 1.0 vs 2.0 同台对决。
- `screenshots/`：1440×900 桌面视口无头浏览器走查截图。

## 本地预览与重生成数据

```bash
# 重新生成教学数据并校验与仓库源码一致性
python3 specs/wireframes/fastslam2/generate_data.py

# 启动静态服务器预览全部课程与概念桥
python3 -m http.server 8765 --directory specs/wireframes
# 浏览器打开 http://127.0.0.1:8765/fastslam2/index.html
```

## 平台约束核对

- 纯中文首读界面与讲解（源码函数名、雅可比与信息矩阵推导收进可选折叠深入栏）；
- 不读写 `localStorage` / `sessionStorage`，刷新页面回到概览页；
- 所有轨迹、协方差椭圆、变化率表与双算法对照曲线均来自真实 Python 算法执行。
