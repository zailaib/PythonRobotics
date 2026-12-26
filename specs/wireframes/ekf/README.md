# EKF 扩展卡尔曼滤波定位 · 可点击交互线框

本目录是平台 **M3（概率、定位与建图）首课 / 第 7 课 EKF 扩展卡尔曼滤波定位**（`localization.ekf` / `ekf_basics`）的自包含可点击交互线框，配套分镜规格见 [`specs/ekf-lesson.md`](../../ekf-lesson.md) 与总纲 [`specs/interactive-web-platform.md`](../../interactive-web-platform.md)。

如果还没有“带误差的估计、按把握合成、二维范围”的直觉，先做 [第 6.5 课 · 估计热身](../estimation-warmup/index.html)。它不计入 20 门算法课程，也不要求先学过卡尔曼滤波。

学完本课后，如果想先给先验、似然、后验、单峰/双峰/环状、非高斯、协方差矩阵与边缘分布这些词对上图，先过 [第 7.5 课 · 概率概念桥](../probability-bridge/index.html)，再进入第 8 课。

## 文件说明

- `generate_data.py`：纯标准库矩阵实现仓库 [`Localization/extended_kalman_filter/extended_kalman_filter.py`](../../../Localization/extended_kalman_filter/extended_kalman_filter.py) 的四维运动模型、雅可比偏导、协方差传递与卡尔曼增益更新，并在生成阶段直接导入仓库模块逐拍校验全部 250 帧的 `xEst (4×1)` 与 `PEst (4×4)`（误差 `< 10⁻¹¹`）。
- `data.js`：预生成的确定性教学数据包（`window.EKF_WIREFRAME`）。
- `index.html` / `styles.css`：与前六课共享视觉语言的纯中文概览与六章导学外壳。
- `drawing.js`：二维置信椭圆（`χ² = 3.0`）、非线性粒子散点云、卡尔曼增益向量几何、隧道遮挡膨胀与实时误差曲线渲染。
- `app.js`：六章递进交互、预测—更新双微步闭环、单变量 `R / Q` 受控实验与零持久化会话状态。
- `screenshots/`：无头 Chromium 自动走查生成的桌面端审阅截图。

## 本地预览与重生成数据

```bash
# 重新生成教学数据并逐帧核对仓库 EKF 源码一致性
python3 specs/wireframes/ekf/generate_data.py

# 启动静态服务器（第 1–7 课已全部打通）
python3 -m http.server 8765 --directory specs/wireframes
# 浏览器打开 http://127.0.0.1:8765/ekf/index.html
```

## 约束核对

- 仅使用中文界面与讲解文案，无多语言切换。
- 不读写 `localStorage` 或 `sessionStorage`，刷新回到概览。
- 前端不自行伪造滤波结果，全部状态、协方差椭圆半轴与误差曲线均由 Python 真实执行生成。

## 首读顺序

- 概览首屏先说明“要估计机器人的位置、朝向和速度，但传感器输入有误差”，再对比轮速计/GPS 的误差特点，最后才讲“先往前推一步，再按把握大小拉回来”；不提前出现 `x`、`P`、`J_f`、`K`、`Q/R` 等符号。
- 正式数学摘要放到概览底部“第二遍”折叠区；术语速查和公式视角只作为查阅与回看层。
- 规则轨改用日常语言，不把变量名当成阅读前提。
- `协方差矩阵 P` 在第 2 章看完椭圆大小与倾斜后命名；`雅可比矩阵 J_f` 在第 3 章看完真实散开样本后命名；`卡尔曼增益 K` 在第 4 章看完预测与 GPS 的折中落点后命名。
- 第 3、4 章标题先写现象（椭圆为什么被拉歪 / 该更信预测还是观测），再在正文和解释中补正式名称。
