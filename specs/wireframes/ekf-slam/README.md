# EKF-SLAM 同时定位与建图 · 可点击交互线框

本目录是平台 **M4 里程碑首课 / 第 10 课 EKF-SLAM 同时定位与建图**（`slam.ekf_slam` / `ekf_slam_basics`）的自包含可点击交互线框，配套分镜规格见 [`specs/ekf-slam-lesson.md`](../../ekf-slam-lesson.md) 与总纲 [`specs/interactive-web-platform.md`](../../interactive-web-platform.md)。

## 文件说明

- `generate_data.py`：纯标准库实现仓库 [`SLAM/EKFSLAM/ekf_slam.py`](../../../SLAM/EKFSLAM/ekf_slam.py) 的动态状态扩维、运动/观测雅可比、马氏距离未知数据关联与联合协方差更新，并在生成阶段直接导入仓库模块逐拍校验全部 500 帧的 `11×1` 状态向量 `xEst` 与 `11×11` 协方差矩阵 `PEst`（逐项误差 `< 10⁻¹¹`）。
- `data.js`：预生成的确定性教学数据包（`window.EKF_SLAM_WIREFRAME`）。
- `index.html` / `styles.css`：与前九课共享视觉语言的纯中文概览与六章导学外壳。
- `drawing.js`：无先验重影点云对比、`3×3 → 11×11` 动态协方差分块热力图、马氏椭圆画布点击命中检测、互协方差弹簧网隔空纠偏、回环闭合悬崖坍缩曲线与 `M_DIST_TH` 实验渲染。
- `app.js`：六章递进交互、回环关键帧步进、关联阈值单变量受控实验与零持久化会话状态。
- `screenshots/`：无头 Chromium 自动走查生成的桌面端审阅截图。

## 本地预览与重生成数据

```bash
# 重新生成教学数据并逐拍核对仓库 EKF-SLAM 源码一致性
python3 specs/wireframes/ekf-slam/generate_data.py

# 启动静态服务器（第 1–10 课已全部打通）
python3 -m http.server 8765 --directory specs/wireframes
# 浏览器打开 http://127.0.0.1:8765/ekf-slam/index.html
```

## 约束核对

- 仅使用中文界面与讲解文案，无多语言切换。
- 不读写 `localStorage` 或 `sessionStorage`，刷新回到概览。
- 前端不自行伪造滤波或关联结果，全部状态扩维、马氏距离、互协方差矩阵与误差曲线均由 Python 真实执行生成。
