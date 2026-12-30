# 第 10.5 课 · 条件独立与拆账 · 可点击概念桥

本目录是 **第 10 课 EKF-SLAM 与第 11 课 FastSLAM 1.0 之间的概念桥**（`math.conditional_independence_bridge`），不计入 20 门算法。它从第一性原理补齐“为什么两颗无关路标的误差会绑在一起、为什么按住车的位置就能精确拆成独立小卡片、以及为什么分身只猜车路而不直接盲猜全部坐标”的直觉。

## 文件说明

- `index.html`：四组图页面外壳，包含耦合根源与高维盲猜对比、未知/给定共同原因相关性切换、全耦合大表 vs 分身独立小卡规模对比、两课前提对照与代价边界。
- `styles.css`：基于 `../map-bridges.css` 的页面补充样式。
- `app.js`：确定性教学示意数据、SVG 绘制、条件独立切换与规模对比；不联网、不写入任何存储。

## 本地预览

```bash
python3 -m http.server 8765 --directory specs/wireframes
# 浏览器打开 http://127.0.0.1:8765/conditional-independence/index.html
```

## 约束核对

- 仅使用中文界面与讲解文案，无源码函数名、变量名或第 11 课特定实验参数；
- 不读写 `localStorage` 或 `sessionStorage`，刷新回到顶部；
- 图解为确定性教学示意，不冒充实测录制；
- 跨课导航统一放在顶栏（`回第 10 课` / `进第 11 课 →`）。
- 明确区分 EKF-SLAM 与 FastSLAM 1.0 的前提；本桥只桥接条件独立与拆账，不把它们说成同一套前提。
