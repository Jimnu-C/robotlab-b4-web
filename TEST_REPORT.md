# 部署测试记录

2026-12-02，发布目标为 Streamlit Community Cloud，Python 3.12，入口 app.py。以下实测针对本机发布版。云端构建、匿名公网访问和真机移动网络测试待发布后执行。

| 检查项 | 证据 |
|---|---|
| 基线与独立安装 | 课程工程 28 项测试通过。新建 Python 3.12 环境并仅安装 requirements.txt 即可启动七页应用，无 CAD 内核。另对 Linux x86-64 manylinux 2.28 完成二进制包依赖解析。 |
| 几何与姿态 | 15 份原始显示网格及 5 份配置来自已验证装配，逐文件 SHA-256 核对。原工程测试覆盖安装面高度、右手系、零位与仅下游随动。 |
| 交互与数值 | 发布仓库测试覆盖七页切换、滑块、正解、带界位置逆解、不可达目标、雅可比、轨迹、工作空间及实验记录。 |
| 自动演示 | 本地 Edge 浏览器完整播放七阶段，检查暂停、继续、重置、结束回零及退出。演示调用 FK 和真实 CAD 组件。 |
| 轨迹、刷新与窄屏 | 页面实际生成 24 个 Plotly 动画帧。390 × 844 触屏浏览器模拟窗口可加载并刷新模型，页面宽度为 390 CSS 像素。 |
| 资源加载 | 本地浏览器测试期间未收到 HTTP 4xx 或 5xx。|
| 公网状态 | 尚无已核验的 streamlit.app 地址。首页、网格与朝向、滑块、正逆解、轨迹、点云、手机访问、刷新、免登录访问及 HTTP 错误需在生产网址重新测试。|

平台文档注明免费实例的资源上限可能调整。运行时用 st.cache_resource 共享只读网格，JSON 配置和有界工作空间结果用 st.cache_data 缓存。每个会话的关节、实验记录和课堂播放状态由 Streamlit 分别维护。

[Community Cloud 资源说明](https://docs.streamlit.io/deploy/streamlit-community-cloud/manage-your-app) · [GitHub 文件大小限制](https://docs.github.com/en/repositories/working-with-files/managing-large-files/about-large-files-on-github)
