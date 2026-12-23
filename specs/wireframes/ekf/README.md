# EKF 扩展卡尔曼滤波定位 · 可点击交互线框

本目录是平台 **M3（概率、定位与建图）首课 / 第 7 课 EKF 扩展卡尔曼滤波定位**（`localization.ekf` / `ekf_basics`）的自包含可点击交互线框，配套分镜规格见 [`specs/ekf-lesson.md`](../../ekf-lesson.md) 与总纲 [`specs/interactive-web-platform.md`](../../interactive-web-platform.md)。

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
