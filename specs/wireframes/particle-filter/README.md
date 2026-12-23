# 粒子滤波定位（Particle Filter）· 可点击交互线框

本目录是平台 **M3（概率、定位与建图）第 2 课 / 第 8 课 粒子滤波定位**（`localization.particle_filter` / `pf_basics`）的自包含可点击交互线框，配套分镜规格见 [`specs/particle-filter-lesson.md`](../../particle-filter-lesson.md) 与总纲 [`specs/interactive-web-platform.md`](../../interactive-web-platform.md)。

## 文件说明

- `generate_data.py`：纯标准库实现仓库 [`Localization/particle_filter/particle_filter.py`](../../../Localization/particle_filter/particle_filter.py) 的随机输入非线性运动采样、RFID 测距高斯似然连乘、无偏加权协方差与低方差等距重采样，并在生成阶段直接导入仓库模块逐拍校验全部 250 帧的粒子矩阵 `px (4×100)` 与估计状态 `x_est`（终态粒子误差 `< 10⁻¹¹`）。
- `data.js`：预生成的确定性教学数据包（`window.PF_WIREFRAME`）。
- `index.html` / `styles.css`：与前七课共享视觉语言的纯中文概览与六章导学外壳。
- `drawing.js`：1/2/3 信标测距圆环与双峰粒子云、非线性月牙撒点、候选粒子画布点击命中检测、8 粒子等距重采样梳子图，以及 `N_eff(t)` / 实时位置误差折线图渲染。
- `app.js`：六章递进交互、撒点—打分—按需重采样三微步闭环、单变量 `NP / R` 受控实验与零持久化会话状态。
- `screenshots/`：无头 Chromium 自动走查生成的桌面端审阅截图。

## 本地预览与重生成数据

```bash
# 重新生成教学数据并逐拍核对仓库粒子滤波源码一致性
python3 specs/wireframes/particle-filter/generate_data.py

# 启动静态服务器（第 1–8 课已全部打通）
python3 -m http.server 8765 --directory specs/wireframes
# 浏览器打开 http://127.0.0.1:8765/particle-filter/index.html
```

## 约束核对

- 仅使用中文界面与讲解文案，无多语言切换。
- 不读写 `localStorage` 或 `sessionStorage`，刷新回到概览。
- 前端不自行伪造滤波结果，全部粒子坐标、似然权重、`N_eff` 曲线与受控实验误差均由 Python 真实执行生成。
