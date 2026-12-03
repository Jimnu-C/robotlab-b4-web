# RobotLab 空间机械臂运动学实验室

RobotLab 以真实机械臂 CAD 模型为基础，提供标准 D-H 建模、正逆运动学、轨迹规划、工作空间分析和交互式三维仿真。几何来自同一装配的 15 份局部 PLY 网格。统一的坐标变换将底座安装面置于 z=0，关节运动沿从圆柱面核验的轴线传递到下游组件。

## 访问与操作

[打开 RobotLab](https://robotlab-b4.streamlit.app/) · [课堂投屏二维码](robotlab-qr.png) · [公网测试报告](TEST_REPORT.md)

访客无需登录或安装 Python。进入网站后，可点击首页的「开始演示」，自动观看零位、关节运动、TCP 与正解矩阵、轨迹、工作空间和回零。演示可暂停、继续、重置、退出。每个浏览器会话单独保存播放进度。

左侧可在三维仿真、正运动学、逆运动学、轨迹规划、工作空间、雅可比与奇异性、数学实验之间切换。窄屏可展开侧栏。选择「几何实验 · 三轴」或「几何实验 · 五轴」后可调角。演示模式和手动模式使用同一套参数。实验角域为教学假设，实机驱动和限位待核实。图表工具栏可导出图片，结果页提供 CSV 和 JSON。

## 本地运行

使用 Python 3.12，在仓库根目录创建虚拟环境。

```sh
python -m venv .venv
```

Windows PowerShell 中执行 `.\.venv\Scripts\Activate.ps1`。Linux 或 macOS 中执行 `source .venv/bin/activate`。

```sh
python -m pip install -r requirements.txt
python -m streamlit run app.py
```

如需测试，安装 `pytest==9.2.0` 后在根目录执行 `python -m pytest -q`。

## Streamlit Community Cloud

在 [部署工作台](https://share.streamlit.io/) 选择 **Create app → Deploy a public app from GitHub**，指定 GitHub 仓库 `Jimnu-C/robotlab-b4-web`、分支 `main` 和入口 `app.py`。Advanced settings 选择 Python 3.12。发布后从工作台复制平台分配的地址，检查 Share 设置允许公开访问，再用未登录会话验证。项目本身不需要密钥。

更新时，将经测试的代码或数据提交并推送到同一分支，查看 Community Cloud 部署日志并复核页面。云端直接读取已转换的网格。更新几何时，在离线工程先重建核验，再将匹配的 meshes 和 data 一起提交。

## 工程目录

- `app.py`　Streamlit 的七个实验页面。
- `classroom.py`　自动演示、播放状态及工作空间缓存。
- `core/`　NumPy/SciPy 实现的运动学、轨迹与采样。
- `visualization/scene.py`　Trimesh 读取预处理网格，Plotly 绘制三维场景。
- `assets/meshes/`、`data/`　网格、组件层级、零位变换、基坐标系、关节、D-H、TCP。
- `tests/`　数值计算、界面及演示回归。
- `.streamlit/config.toml`　简洁工具栏、主题色和错误显示设置。
- `TEST_REPORT.md`　发布前检查及公网验收状态。

15 个 PLY 文件合计 1,125,476 字节，最大文件 228,744 字节。核验后的原始 STEP 保存在离线工程。Cloud 运行时只加载网格，无需 CadQuery、OCP 或额外系统软件。网页依赖在 requirements.txt 中固定版本。
