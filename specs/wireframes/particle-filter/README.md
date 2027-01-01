# 粒子滤波定位（Particle Filter）· 可点击交互线框

本目录是平台 **M3（概率、定位与建图）第 2 课 / 第 8 课 粒子滤波定位**（`localization.particle_filter` / `pf_basics`）的自包含可点击交互线框，配套分镜规格见 [`specs/particle-filter-lesson.md`](../../particle-filter-lesson.md) 与总纲 [`specs/interactive-web-platform.md`](../../interactive-web-platform.md)。

建议先过 [第 7.5 课 · 概率概念桥](../probability-bridge/index.html)，把先验、似然、后验、单峰/双峰/环状和协方差矩阵这些词与图对上号；如果还没有“不确定度、按把握合成、二维椭圆”的直觉，先做 [第 6.5 课 · 估计热身](../estimation-warmup/index.html)。两课都不计入 20 门算法课程。

## 文件说明

- `generate_data.py`：纯标准库实现仓库 [`Localization/particle_filter/particle_filter.py`](../../../Localization/particle_filter/particle_filter.py) 的随机输入非线性运动采样、RFID 测距高斯似然连乘、无偏加权协方差与低方差等距重采样，并在生成阶段直接导入仓库模块逐拍校验全部 250 帧的粒子矩阵 `px (4×100)` 与估计状态 `x_est`（终态粒子误差 `< 10⁻¹¹`）。
- `data.js`：预生成的确定性教学数据包（`window.PF_WIREFRAME`）。
- `index.html` / `styles.css`：与前七课共享视觉语言的纯中文概览与七章导学外壳。
- `drawing.js`：1/2/3 信标测距圆环与双峰粒子云、非线性月牙撒点、候选粒子画布点击命中检测、分数换份数示意、8 粒子等距重采样梳子图，以及 `N_eff(t)` / 实时位置误差折线图渲染。
- `app.js`：七章递进交互、撒点—打分—按需复制三微步闭环、单变量 `NP / R` 受控实验与零持久化会话状态。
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

## 首读顺序

- 概览首屏先说“要估计什么，这次只有距离、没有方向”，再讲一个信标与两个对称信标如何产生圆环和两团候选；不提前出现 `NP`、`N_eff`、`NTh`、`motion_model`、`gauss_likelihood` 等符号。
- 规则轨改用“分身、试走、打分、太少时重新分配名额”，把正式名称留到对应交互之后。
- 第 2 章先让分身各自带噪试走，再补“不用求偏导”；第 3 章先用真身新位置与上一拍虚影说明“真身先走一步，信标才给出这拍读数”，再点击比较谁离读数最近、命名重要性权重；第 4 章先以“只打分、不复制会怎样”发问，再在同一章解释复制是什么；第 5 章讨论等距梳子；第 6 章用 `N_eff` 与阈值决定什么时候复制；第 7 章收束调参与选型。
- 第 2 章说明仓库实际初始化（100 个全零且等权）与教学示例初始团的区别；第 4 章的 8 分身是缩略例，真实算法和第 5 章梳子仍是 `N=100`。第 4 章把“带权分身群才是完整的后验、不能围绕单点重撒”作为复制解释的核心。
- 公式摘要放在概览底部“第二遍”折叠区；术语速查继续作为查阅层。`inspect-card` 与“再深入”保留原始指标和源码名，供第二遍核对。
