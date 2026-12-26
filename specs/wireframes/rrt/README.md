# RRT 导学课程 · 可点击交互线框

本目录是平台认知学习顺序第 5 课 **RRT（快速扩展随机树）**（`path_planning.rrt` / `rrt_basics`）的自包含可点击交互线框，配套分镜规格见 [`specs/rrt-lesson.md`](../../rrt-lesson.md) 与总纲 [`specs/interactive-web-platform.md`](../../interactive-web-platform.md)。

## 文件说明

- `generate_data.py`：按仓库 [`PathPlanning/RRT/rrt.py`](../../../PathPlanning/RRT/rrt.py) 真实运行固定种子（基线 `seed = 1188` 及对照 `136`、`42`）预生成六章教学事实，并在生成阶段直接导入仓库 `RRT` 类逐节点、逐父指针、逐路径点断言一致。
- `data.js`：预生成的确定性教学事实包（`window.RRT_WIREFRAME`）。
- `index.html` / `styles.css`：与前四课共享视觉语言的纯中文概览与六章导学外壳。
- `drawing.js`：连续二维障碍空间、栅格对照覆盖层、搜索树与被拒碰撞枝、终点连接圆以及画布树节点点击命中检测。
- `app.js`：六章交互逻辑、画布节点直接点选预测、语义微步、单变量受控实验与零持久化会话状态。
- `screenshots/`：无头 Chromium 自动走查生成的桌面端审阅截图。

## 本地预览与重生成数据

```bash
# 重新生成教学数据并核对仓库源码一致性
python3 specs/wireframes/rrt/generate_data.py

# 启动静态服务器（支持跨课程跳转回看第 1~4 课）
python3 -m http.server 8765 --directory specs/wireframes
# 浏览器打开 http://127.0.0.1:8765/rrt/index.html
```

## 约束核对

- 仅使用中文界面与讲解文案，无多语言切换。
- 不读写 `localStorage` 或 `sessionStorage`，刷新回到概览。
- 前端不自行伪造或模拟随机树生长，全部节点、碰撞点与受控实验结果均取自 `PathPlanning/RRT/rrt.py` 真实计算。

## 首读顺序

- 概览首屏先讲“随机取点、树朝它长一步”的画面，不提前出现 `x_rand`、`expand_dis`、`seed` 等代码术语；这些名字在对应章节第一次真正用到时介绍。
- 规则轨用日常语言描述主循环，不把变量名作为阅读前提。
- `seed` 到第 3 章切换抽样前才命名，并当场说明“它是这轮随机抽点的编号”。
