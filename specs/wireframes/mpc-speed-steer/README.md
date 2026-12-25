# MPC 模型预测速度与转向控制（`mpc_speed_steer_basics`）交互式导学线框原型

本目录包含第 17 课 **MPC 模型预测速度与转向控制（Model Predictive Speed and Steer Control）** 的独立可点击交互式线框原型，配套详细分镜脚本见 [`specs/mpc-speed-steer-lesson.md`](../../mpc-speed-steer-lesson.md)。

## 文件清单

- `generate_data.py`：纯 Python 标准库确定性教学数据生成脚本，内置精确 Goldfarb–Idnani 对偶有效集凸二次规划（QP）求解器与符号 CVXPY 表达式树编译器，直接导入仓库 [`PathTracking/model_predictive_speed_and_steer_control/model_predictive_speed_and_steer_control.py`](../../../PathTracking/model_predictive_speed_and_steer_control/model_predictive_speed_and_steer_control.py) 逐拍核对（KKT 最优残差 `5.440e-15`，闭环轨迹最大偏差 `2.132e-14`）。
- `data.js`：由 `generate_data.py` 自动生成的预计算教学事实负载（禁止手工修改）。
- `index.html` / `styles.css` / `drawing.js` / `app.js`：零外部依赖纯前端中文导学界面（概览 + 6 章渐进交互 + `xref` 前瞻与 `smooth_yaw` 解卷绕 + `+C` 仿射展开与 3 轮 SQP 迭代 + 画布点选带硬约束 QP 序列 + `(35,20)` 折返倒车闭环 + `25 km/h` 发卡弯 LQR vs MPC 终极对决）。
- `screenshots/`：1440×900 桌面端无头浏览器全章验收截图。

## 本地预览与重新生成数据

```bash
# 重新生成并校验 data.js
/usr/bin/python3 specs/wireframes/mpc-speed-steer/generate_data.py

# 启动静态服务器并在浏览器访问 http://127.0.0.1:8123/mpc-speed-steer/index.html
/usr/bin/python3 -m http.server 8123 --directory specs/wireframes
```

## 约束核对

- 仅使用中文界面，代码符号与算法标识保持英文一致；
- 不写入 `localStorage` / `sessionStorage` / Cookie，刷新页面严格回到概览视图；
- 所有前瞻参考窗、泰勒矩阵 `A/B/C`、QP 最优序列与闭环轨迹均来自真实 Python 算法执行。
