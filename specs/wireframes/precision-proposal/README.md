# 第 11.5 课 · 把握度相加与观测牵引 · 可点击概念桥

本目录是 **第 11 课 FastSLAM 1.0 与第 12 课 FastSLAM 2.0 之间的概念桥**（`math.precision_proposal_bridge`），不计入 20 门算法。它从第一性原理补齐“为什么传感器越准盲撒越浪费、为什么把误差范围倒过来变成把握度（精度）就能直接相加折中、距离与方向偏差怎样反推车位与车头修正，以及为什么陌生新目标拉不动车”的直觉。

## 文件说明

- `index.html`：四组图页面外壳，包含盲撒脱靶三场景、三种把握度拔河切换、距离/方向几何杠杆切换与两条边界反例。
- `styles.css`：基于 `../map-bridges.css` 的页面补充样式。
- `app.js`：确定性教学示意数据、SVG 绘制与交互切换；不联网、不写入任何存储。

## 本地预览

```bash
python3 -m http.server 8765 --directory specs/wireframes
# 浏览器打开 http://127.0.0.1:8765/precision-proposal/index.html
```

## 约束核对

- 仅使用中文界面与讲解文案，无源码函数名、变量名或第 12 课特定实验参数；
- 不读写 `localStorage` 或 `sessionStorage`，刷新回到顶部；
- 图解为确定性教学示意；跨课导航放在顶栏（`回第 11 课` / `进第 12 课 →`）。
