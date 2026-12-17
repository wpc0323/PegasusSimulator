# isaac45-slim — 主机/容器传输用精简分支

本分支只保留在课程主机容器（Isaac Sim 4.5.0-rc.36，Pegasus v4.5.1）跑
`examples/payload_navigation` 所需的最少文件，用于 GitHub 很慢时快速拉取：

- `extensions/pegasus.simulator/`：去掉 `assets/Worlds` 的 Pegasus v4.5.1（保留全部 Python 代码、config、Iris 资产）
- `examples/payload_navigation/`：本项目的完整模块 + SimReady 视觉资产
- `examples/payload_navigation/vendor/pymavlink-2.4.50-cp310-...-manylinux2014_x86_64.whl`：
  容器缺的 pymavlink 轮子（Isaac Sim 4.5 为 Python 3.10，离线安装用）

完整分支：`main`（Isaac Sim 5.1 / Pegasus v5.1.0）、`isaac45`（完整仓库 + 本项目，基于 v4.5.1）。
本分支没有 git 历史（单提交），拿到主机后解压/克隆后无需 git 操作。

容器内运行步骤见 `examples/payload_navigation/README.md`，简要：

```bash
# 宿主机：把目录拷进容器
tar -C ~ -cf - PegasusSimulator | docker exec -i isaac-lab-course tar -xf - -C /workspace

# 容器内：装依赖（pymavlink 轮子 + pegasus 可编辑安装，均离线）
docker exec -i isaac-lab-course bash -lc 'cd /workspace/PegasusSimulator && /isaac-sim/python.sh -m pip install --no-index examples/payload_navigation/vendor/pymavlink-2.4.50-cp310-cp310-manylinux2014_x86_64.manylinux_2_17_x86_64.manylinux_2_28_x86_64.whl && cd extensions && /isaac-sim/python.sh -m pip install --no-deps --editable pegasus.simulator'
```
