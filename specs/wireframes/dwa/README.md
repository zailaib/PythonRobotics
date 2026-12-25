# DWA 动态窗口局部避障 (Dynamic Window Approach) · 可点击交互线框

本目录是第 15 课 **DWA 动态窗口局部避障（Dynamic Window Approach）**的自包含前端交互线框，配套课程脚本见 [`../../dwa-lesson.md`](../../dwa-lesson.md)。

## 文件说明

- `generate_data.py`：纯 Python 标准库预计算脚本，严格复刻并直接导入仓库 [`PathPlanning/DynamicWindowApproach/dynamic_window_approach.py`](../../../PathPlanning/DynamicWindowApproach/dynamic_window_approach.py) 同时核对 `RobotType.circle` 与 `RobotType.rectangle` 两种构型的控制输出与预测轨迹（逐项绝对误差 `0.000e+00`）。
- `data.js`：由 `generate_data.py` 自动生成的确定性教学数据包（禁止手改）。
- `index.html` / `styles.css` / `drawing.js` / `app.js`：零外部依赖的中文交互界面，包含概览页、六章导学、`(v, ω)` 速度空间与地面圆弧双画布联动、`Vs ∩ Vd` 动态窗口放大镜裁剪、画布直接点选候选圆弧代价拆解、`1.70 m` 窄门圆形/矩形包络对比、23.3 秒滚动时域闭环及权重/时域/U 型死胡同边界对照。
- `screenshots/`：1440×900 桌面视口无头浏览器走查截图。

## 本地预览与重生成数据

```bash
# 重新生成教学数据并校验与仓库源码一致性
python3 specs/wireframes/dwa/generate_data.py

# 启动静态服务器预览全部 15 门课
python3 -m http.server 8124 --directory specs/wireframes
# 浏览器打开 http://127.0.0.1:8124/dwa/index.html
```

## 平台约束核对

- 纯中文界面与讲解（算法符号与代码标识保留英文）；
- 不读写 `localStorage` / `sessionStorage`，刷新页面回到概览页；
- 所有动态窗口边界、预测圆弧、三项代价值与闭环轨迹均来自真实 Python 算法执行。
