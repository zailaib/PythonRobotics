# DWA 动态窗口局部避障 (Dynamic Window Approach) · 可点击交互线框

本目录是第 15 课 **DWA 动态窗口局部避障（Dynamic Window Approach）**的自包含前端交互线框，配套课程脚本见 [`../../dwa-lesson.md`](../../dwa-lesson.md)，前置概念桥见 [`../velocity-window/index.html`](../velocity-window/index.html)（第 14.5 课）。

## 文件说明

- `generate_data.py`：纯 Python 标准库预计算脚本，严格复刻并直接导入仓库 [`PathPlanning/DynamicWindowApproach/dynamic_window_approach.py`](../../../PathPlanning/DynamicWindowApproach/dynamic_window_approach.py) 同时核对 `RobotType.circle` 与 `RobotType.rectangle` 两种构型的控制输出与预测轨迹（逐项绝对误差 `0.000e+00`）。
- `data.js`：由 `generate_data.py` 自动生成的确定性教学数据包（禁止手改）。
- `index.html` / `styles.css` / `drawing.js` / `app.js`：零外部依赖的第一性原理中文交互界面，首屏与正文优先采用“前进—转向速度盘长出圆弧、硬件大框套 0.1s 电机惯性小框、碰障一票否决配距离倒数软气垫、坐进驾驶座判长方形车身、看远 3 秒只迈 0.1 秒拼 S 弯”等物理直觉语言，源码标识与原论文推导收进折叠深入栏；包含线索预公开且不剧透的候选圆弧画布点选、`1.70 m` 窄门通行对比及 U 型死胡同边界实验。
- `screenshots/`：1440×900 桌面视口无头浏览器走查截图。

## 本地预览与重生成数据

```bash
# 重新生成教学数据并校验与仓库源码一致性
python3 specs/wireframes/dwa/generate_data.py

# 启动静态服务器预览全部课程与概念桥
python3 -m http.server 8124 --directory specs/wireframes
# 浏览器打开 http://127.0.0.1:8124/dwa/index.html
```

## 平台约束核对

- 纯中文界面与讲解（源码函数名与数学公式收入折叠对照区）；
- 不读写 `localStorage` / `sessionStorage`，刷新页面回到概览页；
- 所有动态窗口边界、探路圆弧、三项打分值与闭环轨迹均来自真实 Python 算法执行。
