# LQR 最优转向控制（`lqr_steer_basics`）交互式导学线框原型

本目录包含第 16 课 **LQR 最优转向控制（Linear–Quadratic Regulator Steering Control）** 的独立可点击交互式线框原型，配套详细分镜脚本见 [`specs/lqr-steer-lesson.md`](../../lqr-steer-lesson.md)。

## 文件清单

- `generate_data.py`：纯 Python 标准库确定性教学数据生成脚本，完整镜像并直接导入仓库 [`PathTracking/lqr_steer_control/lqr_steer_control.py`](../../../PathTracking/lqr_steer_control/lqr_steer_control.py) 与 [`PathPlanning/CubicSpline/cubic_spline_planner.py`](../../../PathPlanning/CubicSpline/cubic_spline_planner.py) 逐拍比对校验（样条与 177 步闭环轨迹最大偏差均为 `3.553e-15`）。
- `data.js`：由 `generate_data.py` 自动生成的预计算教学事实负载（禁止手工修改）。
- `index.html` / `styles.css` / `drawing.js` / `app.js`：零外部依赖纯前端中文导学界面（概览 + 6 章渐进交互 + 画布点选二次型代价预测 + 离散黎卡提矩阵与复平面单位圆特征值视图 + `ff + fb` 拆解与 `Q / R` 受控实验）。
- `screenshots/`：1440×900 桌面端无头浏览器全章验收截图。

## 本地预览与重新生成数据

```bash
# 重新生成并校验 data.js
/usr/bin/python3 specs/wireframes/lqr-steer/generate_data.py

# 启动静态服务器并在浏览器访问 http://127.0.0.1:8123/lqr-steer/index.html
/usr/bin/python3 -m http.server 8123 --directory specs/wireframes
```

## 约束核对

- 仅使用中文界面，代码符号与算法标识保持英文一致；
- 不写入 `localStorage` / `sessionStorage` / Cookie，刷新页面严格回到概览视图；
- 所有误差分量、黎卡提矩阵 `X_n`、特征值极点与闭环轨迹均来自真实 Python 算法执行。
