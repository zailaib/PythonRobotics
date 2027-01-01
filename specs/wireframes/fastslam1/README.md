# FastSLAM 1.0 分身拆账同时定位与建图 · 可点击交互线框

本目录是第 11 课（M4 里程碑第 2 课）**FastSLAM 1.0 分身拆账同时定位与建图**的自包含前端交互线框，配套课程脚本见 [`../../fastslam1-lesson.md`](../../fastslam1-lesson.md)，前置概念桥见 [`../conditional-independence/index.html`](../conditional-independence/index.html)。

## 文件说明

- `generate_data.py`：纯 Python 标准库预计算脚本，严格复刻并直接导入仓库 [`SLAM/FastSLAM1/fast_slam1.py`](../../../SLAM/FastSLAM1/fast_slam1.py) 逐帧核对 500 拍加权位姿 `x_est`、100 个分身位姿/分数及 `100 × 8` 张独立 `2×2` 路标小账本（最大误差 `4.09 × 10⁻¹⁴ < 10⁻¹¹`）。
- `data.js`：由 `generate_data.py` 自动生成的确定性教学数据包（禁止手改）。
- `index.html` / `styles.css` / `drawing.js` / `app.js`：零外部依赖的中文交互界面，按先直觉后符号的方式组织首读体验（先看现象、后给名称与源码折叠），包含概览页、六章导学、全耦合大表 vs 独立 `2×2` 小卡对照、单分身私人地图册解剖、带等距圆环与读数预公开的候选分身点选打分、8 分身缩小复制示意与 `66s` 回环闭合曲线，以及撒点宽度 / 分身数量两组受控实验。
- `screenshots/`：1440×900 桌面视口无头浏览器走查截图。

## 本地预览与重生成数据

```bash
# 重新生成教学数据并校验与仓库源码一致性
python3 specs/wireframes/fastslam1/generate_data.py

# 启动静态服务器预览全部课程与概念桥
python3 -m http.server 8123 --directory specs/wireframes
# 浏览器打开 http://127.0.0.1:8123/fastslam1/index.html
```

## 平台约束核对

- 纯中文首读界面与讲解（源码函数名、矩阵符号与数值细节收进可选折叠深入区）；
- 不读写 `localStorage` / `sessionStorage`，刷新页面回到概览页；
- 所有轨迹、协方差椭圆、似然得分与受控实验曲线均来自真实 Python 算法执行。
