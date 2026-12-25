# Dubins 最小转弯半径路径规划（`dubins_path_basics`）交互式导学线框原型

本目录包含第 18 课 **Dubins 最小转弯半径路径规划（Dubins Path Planning）** 的独立可点击交互式线框原型，配套详细分镜脚本见 [`specs/dubins-path-lesson.md`](../../dubins-path-lesson.md)。

## 文件清单

- `generate_data.py`：纯 Python 标准库确定性教学数据生成脚本，完整镜像并直接导入仓库 [`PathPlanning/DubinsPath/dubins_path_planner.py`](../../../PathPlanning/DubinsPath/dubins_path_planner.py) 核对全部 6 种 `CSC / CCC` 词组与分段插值（最大绝对误差 `0.000e+00`）。
- `data.js`：由 `generate_data.py` 自动生成的预计算教学事实负载（禁止手工修改）。
- `index.html` / `styles.css` / `drawing.js` / `app.js`：零外部依赖纯前端中文导学界面（概览 + 6 章渐进交互 + 四伴生相切圆几何 + 三级局部单位圆化归 + `CSC` 重叠死区 `p² < 0` + `CCC` 三圆相吻余弦三角形 + 画布点选六词比武 + 无倒挡绕圈代价对比）。
- `screenshots/`：1440×900 桌面端无头浏览器全章验收截图。

## 本地预览与重新生成数据

```bash
# 重新生成并校验 data.js
/usr/bin/python3 specs/wireframes/dubins-path/generate_data.py

# 启动静态服务器并在浏览器访问 http://127.0.0.1:8123/dubins-path/index.html
/usr/bin/python3 -m http.server 8123 --directory specs/wireframes
```

## 约束核对

- 仅使用中文界面，代码符号与算法标识保持英文一致；
- 不写入 `localStorage` / `sessionStorage` / Cookie，刷新页面严格回到概览视图；
- 所有伴生圆心、局部极角、分段弧长与词组可行性均来自真实 Python 算法执行。
