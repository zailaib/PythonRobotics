# Dubins 最小转弯半径路径规划（Dubins Path Planning）交互线框

本目录是平台 **第 18 课：Dubins 最小转弯半径路径规划** 的重写版纯前端交互导学线框，承接 [第 17 课 MPC 预测控制](../mpc-speed-steer/index.html)、[第 6 课 RRT*](../rrt-star/index.html) 与前置概念桥 [第 17.5 课：贴身转弯圆、皮带公切线与三圆相吻](../tangent-circles/index.html)，开启“18. Dubins → [19. Reeds-Shepp](../reeds-shepp/index.html) → [20. Hybrid A*](../hybrid-a-star/index.html)”光滑运动学与自动泊车规划三部曲。

## 文件组成

- `index.html`：概览（显式拆分**硬前提与假设** vs **性能与适用范围**、衔接第 17.5 课概念桥、收纳二遍源码速查折叠区）与六章导学双视图外壳（顶栏 `.brand` 直回 [20 课算法地图](../index.html)）。
- `styles.css`：统一高对比度青绿/琥珀/宝蓝三段积木视觉样式，支持多段前提卡片、点选前只显示几何线索的线索卡与源码折叠区。
- `drawing.js`：纯中文物理几何标注的 Canvas 2D 渲染器，覆盖四颗贴身最小转弯圆、三级标准圆坐标折算、滑轮皮带公切线与叠肚子断桥、三圆外切相吻等腰三角形、点选前只显示几何线索的画布点击命中检测及无倒挡绕圈对照。
- `app.js`：无状态六章导学交互控制器（零 `localStorage` / `sessionStorage` 写入，刷新即回到概览），含第 5 章公开几何线索卡与第 1~5 章源码精读折叠卡。
- `generate_data.py` & `data.js`：直接调用仓库 [`PathPlanning/DubinsPath/dubins_path_planner.py`](../../../PathPlanning/DubinsPath/dubins_path_planner.py) 生成全 6 类组合精确轨迹数据（逐点误差 `0.000e+00`，`data.js` 勿手工编辑）。

## 本地预览与数据重生成

```bash
python3 -m http.server 8000 --directory specs/wireframes
# 浏览器访问 http://127.0.0.1:8000/dubins-path/index.html

# 如上游算法变更需重新生成数据：
python3 specs/wireframes/dubins-path/generate_data.py
```
