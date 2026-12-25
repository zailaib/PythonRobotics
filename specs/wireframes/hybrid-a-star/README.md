# Hybrid A* 有障碍自动泊车路径规划（Hybrid A*）· 交互式导学线框

对应算法模块：`PathPlanning/HybridAStar/hybrid_a_star.py`、`car.py`、`dynamic_programming_heuristic.py`  
对应教学脚本：[`specs/hybrid-a-star-lesson.md`](../../hybrid-a-star-lesson.md)  
平台认知顺序：**第 20 课**（非完整运动学曲线与自动泊车三部曲终章 & 20 课全栈收官）

## 文件结构

- `generate_data.py`：纯 Python 标准库生成器，内置 `ExactSpatialBallTree` 与轻量模块桩直接导入仓库 `hybrid_a_star.py` 双场景逐点校验（`max_diff = 1.421e-14`），输出 `data.js`。
- `data.js`：预计算双车位自动泊车库、`42` 条圆弧基元三色判碰、`60×60m` 仓库 `h_dp`（`32` 节点）vs 欧氏启发式（`3,736` 节点）、分叉四候选代价明细、四幕解析冲刺与 `H_COST` 受控实验数据。
- `index.html` / `styles.css` / `drawing.js` / `app.js`：零外部依赖中文交互线框，严格无学习进度持久化。
- `screenshots/`：`1440px` 桌面端概览与全六章自动走查截图。

## 本地预览

```bash
python3 -m http.server 8132 --directory specs/wireframes
# 浏览器打开 http://127.0.0.1:8132/hybrid-a-star/index.html
```
