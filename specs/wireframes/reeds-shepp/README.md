# Reeds-Shepp 前进+倒车最短路径规划（Reeds-Shepp Path Planning）· 可点击交互线框

本目录是平台认知学习顺序 **第 19 课（`reeds_shepp_basics` / `path_planning.reeds_shepp_path`）** 的自包含静态可点击线框原型，严格对应详细脚本 [`../../reeds-shepp-lesson.md`](../../reeds-shepp-lesson.md) 与平台总规格 [`../../interactive-web-platform.md`](../../interactive-web-platform.md)。

## 文件清单

- `generate_data.py`：纯 Python 标准库完整复现仓库 `PathPlanning/ReedsSheppPath/reeds_shepp_path_planning.py` 全部 12 个基础闭合式、四元群对称变换（`Identity / timeflip / reflect / both`）与插值逻辑，并在运行时直接导入仓库源码对 12 组典型算例及完整候选集核对零误差（`< 1e-12`，实测 `0.000e+00`）。
- `data.js`：由 `generate_data.py` 自动生成的确定性教学数据包（`window.REEDS_SHEPP_WIREFRAME`）。
- `index.html` / `styles.css` / `drawing.js` / `app.js`：纯中文、无状态（零 `localStorage` / `sessionStorage` 写入，刷新严格返回概览）六章导学交互界面与正倒挡尖点几何 Canvas 渲染。
- `screenshots/`：`1440px` 桌面端无头浏览器实测验证截图。

## 本地预览

在 `specs/wireframes/` 目录下启动任意静态文件服务器即可访问（确保跨课相对链接 `../dubins-path/index.html` 等正常跳转）：

```bash
python3 -m http.server 8090 --directory specs/wireframes
# 浏览器打开 http://127.0.0.1:8090/reeds-shepp/index.html
```
