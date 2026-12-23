# 激光雷达占据栅格建图（LIDAR to Grid Map）· 可点击交互线框

本目录是平台 **M3（概率、定位与建图）第 3 课 / 第 9 课 激光雷达占据栅格建图**（`mapping.lidar_to_grid_map` / `lidar_grid_map_basics`）的自包含可点击交互线框，配套分镜规格见 [`specs/lidar-to-grid-map-lesson.md`](../../lidar-to-grid-map-lesson.md) 与总纲 [`specs/interactive-web-platform.md`](../../interactive-web-platform.md)。

## 文件说明

- `generate_data.py`：纯标准库实现仓库 [`Mapping/lidar_to_grid_map/lidar_to_grid_map.py`](../../../Mapping/lidar_to_grid_map/lidar_to_grid_map.py) 的极坐标变换、Bresenham 整数追线、轮廓 + 双端队列广度优先泛洪与 `2×2` 占据膨胀，基于实测 [`lidar01.csv`](../../../Mapping/lidar_to_grid_map/lidar01.csv) 154 束激光直接导入仓库源码逐格校验全部 156,000 个栅格单元（差异 0 格）。
- `data.js`：预生成的确定性紧凑教学数据包（`window.GRID_MAP_WIREFRAME`）。
- `index.html` / `styles.css`：与前八课共享视觉语言的纯中文概览与六章导学外壳。
- `drawing.js`：极坐标激光扇面、三态占据栅格高速渲染、`13×13` Bresenham 网格画布点击命中检测、796 处条纹差异叠层、骰子/圆杯窄缝局部放大镜与 `0.01 m` 首尾单格裂缝决堤放大镜。
- `app.js`：六章递进交互、分阶段扫描推进、四档分辨率与泛洪决堤受控实验及零持久化会话状态。
- `screenshots/`：无头 Chromium 自动走查生成的桌面端审阅截图。

## 本地预览与重生成数据

```bash
# 重新生成教学数据并逐格核对仓库源码一致性
python3 specs/wireframes/lidar-to-grid-map/generate_data.py

# 启动静态服务器（第 1–9 课已全部打通）
python3 -m http.server 8765 --directory specs/wireframes
# 浏览器打开 http://127.0.0.1:8765/lidar-to-grid-map/index.html
```

## 约束核对

- 仅使用中文界面与讲解文案，无多语言切换。
- 不读写 `localStorage` 或 `sessionStorage`，刷新回到概览。
- 前端不自行伪造栅格更新结果，所有占据状态、Bresenham 整数误差账本与分辨率对照均由 Python 真实执行生成。
