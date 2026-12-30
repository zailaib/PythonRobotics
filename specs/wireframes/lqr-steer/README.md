# LQR 最优转向控制（`lqr_steer_basics`）交互式导学线框原型

本目录包含第 16 课 **LQR 最优转向控制（Linear–Quadratic Regulator Steering Control）** 的第一性原理重塑版交互式导学线框原型，前置概念桥见 [`specs/wireframes/optimal-feedback/index.html`](../optimal-feedback/index.html)，配套详细课程脚本见 [`specs/lqr-steer-lesson.md`](../../lqr-steer-lesson.md)。

## 文件清单

- `generate_data.py`：纯 Python 标准库确定性教学数据生成脚本，完整镜像并直接导入仓库 [`PathTracking/lqr_steer_control/lqr_steer_control.py`](../../../PathTracking/lqr_steer_control/lqr_steer_control.py) 与 [`PathPlanning/CubicSpline/cubic_spline_planner.py`](../../../PathPlanning/CubicSpline/cubic_spline_planner.py) 逐拍比对校验（样条与 177 步闭环轨迹最大偏差均为 `3.553e-15`）。
- `data.js`：由 `generate_data.py` 自动生成的预计算教学事实负载（禁止手工修改）。
- `index.html` / `styles.css` / `drawing.js` / `app.js`：零外部依赖纯前端中文导学界面（直白物理概览 + 硬前提与性能边界显式拆分 + 线索预公开且零剧透的第 2 章候选轨迹画布点选 + 41 轮倒推账本与半径 1 收缩圈 + 预打角配反馈拆解 + 第二遍折叠源码对照）。

## 本地预览与重新生成数据

```bash
# 重新生成并校验 data.js
/usr/bin/python3 specs/wireframes/lqr-steer/generate_data.py

# 启动静态服务器并在浏览器访问 http://127.0.0.1:8123/lqr-steer/index.html
/usr/bin/python3 -m http.server 8123 --directory specs/wireframes
```

## 约束核对

- 首读文案用直白物理几何语言建立直觉，源码标识符与矩阵推导收入概览与章节折叠区；
- 不写入 `localStorage` / `sessionStorage` / Cookie，刷新页面严格回到概览视图；
- 所有误差分量、倒推代价表、特征缩放倍数与闭环轨迹均来自真实 Python 算法执行。
