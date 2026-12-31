# MPC 模型预测速度与转向控制（`mpc_speed_steer_basics`）交互式导学线框原型

本目录包含第 17 课 **MPC 模型预测速度与转向控制（Model Predictive Speed and Steer Control）** 的第一性原理重塑版交互式导学线框原型，前置概念桥见 [`specs/wireframes/horizon-constraints/index.html`](../horizon-constraints/index.html)，配套详细课程脚本见 [`specs/mpc-speed-steer-lesson.md`](../../mpc-speed-steer-lesson.md)。

## 文件清单

- `generate_data.py`：纯 Python 标准库确定性教学数据生成脚本，内置精确 Goldfarb–Idnani 对偶有效集凸二次规划（QP）求解器与符号 CVXPY 表达式树编译器，直接导入仓库 [`PathTracking/model_predictive_speed_and_steer_control/model_predictive_speed_and_steer_control.py`](../../../PathTracking/model_predictive_speed_and_steer_control/model_predictive_speed_and_steer_control.py) 逐拍核对（KKT 最优残差 `5.440e-15`，闭环轨迹最大偏差 `2.132e-14`）。
- `data.js`：由 `generate_data.py` 自动生成的预计算教学事实负载（禁止手工修改）。
- `index.html` / `styles.css` / `drawing.js` / `app.js`：零外部依赖纯前端中文导学界面（丝滑承接第 15、16 课的直白概览 + 硬前提与性能边界显式拆分 + 线索预公开且零剧透的第 3 章硬围栏画布点选 + 过切点截距与三轮精化 + `(35,20)` 折返倒车闭环 + `25 km/h` 发卡弯 LQR vs MPC 翻身对决并引渡第 18 课）。

## 本地预览与重新生成数据

```bash
# 重新生成并校验 data.js
/usr/bin/python3 specs/wireframes/mpc-speed-steer/generate_data.py

# 启动静态服务器并在浏览器访问 http://127.0.0.1:8123/mpc-speed-steer/index.html
/usr/bin/python3 -m http.server 8123 --directory specs/wireframes
```

## 约束核对

- 首读文案用直白物理几何语言建立直觉并扣紧第 15/16/18 课递进关系，源码标识符与凝聚消元推导收入概览与章节折叠区；
- 不写入 `localStorage` / `sessionStorage` / Cookie，刷新页面严格回到概览视图；
- 所有前瞻参考窗、切线矩阵、硬围栏最优序列与闭环轨迹均来自真实 Python 算法执行。
