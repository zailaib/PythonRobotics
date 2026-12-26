# 第 6.5 课 · 估计热身

本目录是第 6 课 RRT* 与第 7 课 EKF 之间的 **先修热身**，不计入 20 门算法课程。课程脚本见 [`specs/estimation-warmup-lesson.md`](../../estimation-warmup-lesson.md)，后续正式算法课见 [`specs/ekf-lesson.md`](../../ekf-lesson.md) 与 [EKF 线框](../ekf/index.html)。

## 文件说明

- `index.html` / `styles.css`：四站单页热身外壳、一维范围、二维椭圆与最终入口。
- `app.js`：四站本地交互（范围滑杆、按把握合成、预测—更新按钮、相关椭圆滑杆）；不读写浏览器存储。
- 本目录没有 `generate_data.py`、`data.js` 或仓库仿真结果；页面里的数字是帮助建立直觉的简化例子，已在页尾注明。

## 本地预览

```bash
python3 -m http.server 8765 --directory specs/wireframes
# 浏览器打开 http://127.0.0.1:8765/estimation-warmup/index.html
```

## 首读顺序

- 先提出问题：机器人要估计位置、朝向和速度，但传感器输入有误差；再分别看轮速计和 GPS 的误差特点。
- 四站依次是：一个估计带范围 → 两条线索按把握合成 → 走一步再看一眼 → 二维范围是椭圆。
- 不要求先学卡尔曼滤波；`卡尔曼增益 K`、`协方差椭圆 P` 和“预测—更新”的名字在四站之后才出现。

## 约束核对

- 仅使用中文界面与讲解文字。
- 不读写 `localStorage` 或 `sessionStorage`，刷新后演示回到初始状态。
- 本页不包含算法实现与仓库数据，不替代第 7 课 EKF。
