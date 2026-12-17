# Payload-Carrying Quadrotor Navigation (Pegasus Simulator / Isaac Sim 4.5, branch `isaac45`)

在 Pegasus Simulator v4.5.1（对应 Isaac Sim 4.5.0；本分支 `isaac45` 基于官方 tag `v4.5.1`）基础上新增的课程项目模块：

> `main` 分支保存的是 Pegasus v5.1.0 / Isaac Sim 5.1 版本；课程主机容器是 Isaac Sim 4.5.0-rc.36，因此请用 `isaac45` 分支。

> 四旋翼无人机挂载货箱（0 / 0.5 / 1.0 / 1.5 kg），在布置了柱子、隔墙和货架的场地中
> 从起点飞到终点并悬停。对比三种避障策略（直线硬飞基线 / 人工势场 APF / 全局 A* + 纯追踪），
> 并研究负载质量对推力占比与跟踪性能的影响。

所有新增内容都在本目录 `examples/payload_navigation/`，**没有修改 Pegasus 原有代码**；
仅在仓库根 `README.md` 末尾追加了一段指向本模块的说明。

## 目录结构

```
examples/payload_navigation/
├── config.py                  # 场地/负载/任务/控制器参数（单一配置源）
├── scenarios.py               # 3 个避障场景的障碍物布局
├── navigation/                # 纯 Python 导航栈（不依赖 Isaac Sim，可离线测试）
│   ├── world.py               # 2D 障碍物几何与带机身半径的净空（clearance）
│   ├── planners.py            # StraightPlanner / APFPlanner / AStarPlanner
│   ├── control.py             # 外环加速度控制律（mock 与 Pegasus 后端共用参数）
│   ├── mission.py             # 任务状态机：起飞→导航→成功/碰撞/越界/超时判定
│   ├── metrics.py             # 轨迹指标：用时、路径长、最小净空、RMSE、推力占比…
│   ├── mock_sim.py            # 离线 mock 动力学（点质量 + 推力滞后/饱和/倾角限制/阻力）
│   └── runner.py              # 离线单回合运行器
├── sim/                       # Isaac Sim / Pegasus 集成层（仅在 SimulationApp 之后 import）
│   ├── scene_builder.py       # 用 USD 原语生成障碍物与起终点标记 + SimReady 道具 + 机身下货箱可视化
│   ├── payload_vehicle.py     # PayloadMultirotor：在 /body 上施加货箱重力
│   └── pegasus_backend.py     # PayloadAwareController：外环 + 几何 SO(3) 姿态内环 + 转子分配
├── assets/simready/           # 下载的两个 SimReady 视觉道具（CC BY 4.0，见 ATTRIBUTION.md）
│   ├── safety_cone/           # 4 个起点/终点角落地锥（3.7 MB）
│   ├── container_box/         # 2 个地面货箱（9.6 MB）
│   └── ATTRIBUTION.md         # 来源、许可与用途说明
├── run_experiment.py          # 在 Isaac Sim 中跑单个回合，输出 results/episodes/sim_*.json
├── tools/
│   ├── run_offline_experiments.py   # 离线全矩阵实验 + 报告 + 轨迹 SVG
│   ├── run_in_sim_matrix.sh         # 主机上批量跑 36+3 个在线回合
│   ├── summarize_in_sim_results.py  # 汇总在线 JSON → CSV / Markdown
│   └── render_svg.py                # 无依赖 SVG 轨迹图
├── tests/                     # 27 个离线 unittest（纯标准库）
└── results/offline/           # 离线实验结果（已生成，可直接查看）
```

## 关键设定（均可在 `config.py` 修改）

| 项目 | 取值 | 依据 |
|---|---|---|
| 场地 | 12 m × 10 m，边界 `(-0.5, 10.5) × (-5, 5)`；起点 `(0.8, 0)`，终点 `(9.2, 0)`，巡航高度 1.2 m | 自定，保证 3 m 高的障碍物无法被飞越，避障只能发生在水平面 |
| 机身 | Pegasus 自带 Iris，`DRY_MASS = 1.5 kg` | 与 `examples/utils/nonlinear_controller.py` 中 `self.m = 1.50` 一致 |
| 最大总推力 | `41.375 N` | `QuadraticThrustCurve` 默认值：`4 × 8.54858e-6 × 1100²` |
| 货箱质量 | `0 / 0.5 / 1.0 / 1.5 kg`（另有 2.0 kg 超载压力测试） | 课程任务给定 |
| 任务判定 | 距终点 ≤ 0.3 m、水平速度 ≤ 0.5 m/s、高度误差 ≤ 0.35 m 连续 0.5 s → 成功；净空 < 0 → 碰撞；越界 → out_of_bounds；z < 0 → ground_contact；60 s → timeout | 见 `navigation/mission.py` |
| 控制器 | `kp=5.5`，`kd=4.2`，水平加速度限幅 4.5 m/s²，上升 3.0 / 下降 2.5 m/s² | 离线调参；外环同一组参数同时用于 mock 和 Pegasus 后端 |
| 负载补偿 | 推力换算使用 `control_mass = dry + payload`（`compensate_payload=True`）；消融实验关闭后仅用 1.5 kg | `ControllerParams` |

### 三个场景（`scenarios.py`）

| 场景 | 障碍物 | 设计意图 |
|---|---|---|
| `sparse_pillars` | 4 根圆柱（r = 0.55/0.40/0.40/0.50 m） | 直线被挡，但存在绕行通道；用于检验 APF 能否工作 |
| `cluttered_pillars` | 10 根圆柱，4 列交错（r = 0.35~0.45 m） | 密集柱林，存在对称/凹陷局部极小，用于暴露 APF 的局部极小死锁 |
| `wall_corridor` | 带 2.2 m 偏置门洞的隔墙 + 货架（长方体） | S 形绕行；APF 在墙前/货架前停滞，A* 可通行 |

障碍物全部由 USD 原语在 `sim/scene_builder.py` 中程序化生成（`UsdGeom.Cylinder` / `UsdGeom.Cube` +
`UsdPhysics.CollisionAPI`），不依赖下载任何外部场景资产；起终点标记仅用于可视化、无碰撞体。

### 负载的物理建模

- `PayloadMultirotor` 不修改 Iris 的 USD 质量，而是在每个物理步把货箱重力 `-m_p·g`
  由惯性系转到机体系后施加在 `/body` 上（货箱视为固定在质心的点质量；未建模惯量变化与货箱气动）。
- 控制器用总质量 `m_dry + m_p` 将期望加速度换算为推力向量，因此正确补偿时能稳定跟踪；
  `--no-compensate` 消融下控制器只按 1.5 kg 算推力，1 kg 货箱时总重力 24.5 N > 最大可用推力
  14.7 N（控制器以为的悬停推力），飞机下沉触地失败。

### 视觉外观（视觉与物理分离）

- **机身下货箱**：`scene_builder.add_payload_visual()` 在 `/World/quadrotor/body/payload_visual` 下挂一个
  `UsdGeom.Cube`（无任何碰撞/刚体 API，不影响物理）：尺寸由 `config.payload_visual_dims(m)` 随负载增大
  （1.5 kg 约 0.38 × 0.26 × 0.19 m），颜色由浅黄渐变为深橙。`--no-payload-visual` 可关闭。
- **地面道具**：`assets/simready/` 下两个从 HF 镜像下载的 NdotLight SimReady 资产（CC BY 4.0）：
  `safety_cone` 4 个放起终点角落、`container_box` 2 个放地面起点/终点侧（|y| ≥ 1.75 m），
  全部位于起终点航线之外，**不改变**障碍几何、规划路径与指标。加载时用包围盒自动定尺寸/落地，
  并尽力移除引用资产的物理 API。`--no-props` 可关闭。
- 资产缺失时自动跳过并只打警告，不影响飞行实验。

## 在主机上运行（容器 `isaac-lab-course`，Ubuntu 22.04 + Isaac Sim 4.5.0-rc.36 + Pegasus v4.5.1）

课程主机没有原生 Isaac Sim，使用已在运行的 Docker 容器 `isaac-lab-course`
（镜像 `10.14.1.100:10443/turinginno/isaac-sim:course-sztu`，容器内 `/isaac-sim/python.sh`）。
本目录只依赖 Pegasus 的 Python API（`PegasusInterface`、`Multirotor`）与容器自带 Python（numpy / scipy / pxr），
不需要 PX4、ROS 2 或额外资产。

```bash
# 0) 宿主机：取 `isaac45` 分支（首次）
git clone -b isaac45 https://github.com/wpc0323/PegasusSimulator.git ~/PegasusSimulator
#    已有 clone：cd ~/PegasusSimulator && git fetch origin && git checkout -B isaac45 origin/isaac45

# 1) 宿主机：拷进容器（/workspace 不是宿主机挂载）
tar --exclude='.git' -C ~ -cf - PegasusSimulator | docker exec -i isaac-lab-course tar -xf - -C /workspace

# 2) 容器内：安装 Pegasus 为可编辑包（一次）
docker exec -it isaac-lab-course bash -lc 'cd /workspace/PegasusSimulator/extensions && /isaac-sim/python.sh -m pip install --editable pegasus.simulator'

# 3) 容器内：离线自检（用系统 python3 即可，三十秒）
docker exec isaac-lab-course bash -lc 'cd /workspace/PegasusSimulator/examples/payload_navigation && python3 -m unittest discover -s tests -t .'

# 4) 容器内：在线单回合冒烟（headless，首次启动较慢）
docker exec -it isaac-lab-course bash -lc 'cd /workspace/PegasusSimulator/examples/payload_navigation && /isaac-sim/python.sh run_experiment.py --scenario sparse_pillars --planner astar --payload 1.0 --timeout 60'

# 5) 在线全矩阵（3 场景 × 3 规划器 × 4 负载 + 3 个无补偿消融，每回合一个进程）
docker exec -it isaac-lab-course bash -lc 'cd /workspace/PegasusSimulator/examples/payload_navigation && ISAAC_RUN=/isaac-sim/python.sh bash tools/run_in_sim_matrix.sh && python3 tools/summarize_in_sim_results.py'
```

说明：`--gui` 需要容器能访问宿主机显示（docker exec 默认没有 DISPLAY），先跑 headless；
`--no-props` / `--no-payload-visual` 可关闭视觉道具/货箱外观。

单回合输出：`results/episodes/sim_<scenario>_<planner>_p<mass>[_nocomp].json`，含任务状态、用时、路径长、最小净空、
RMSE、平均/最大推力占比、平均加速度指令、控制代价（effort）等，字段定义见 `navigation/metrics.py`。

> 注意：在线脚本是**按源码接口对齐编写、尚未在 Isaac Sim 中实跑验证**的；本分支按官方 tag v4.5.1 的
> `examples/4_python_single_vehicle.py`、`logic/vehicles/multirotor.py`、`logic/backends/backend.py` 核对过
> （MultirotorConfig、Backend 抽象方法、force_and_torques_to_velocities、ROBOTS["Iris"] 均一致），
> 首次运行如遇 API 细节问题按报错微调即可。

## 离线（mock）实验结果摘要

`tools/run_offline_experiments.py` 的输出（mock 为点质量模型，仅用于验证逻辑和预实验）：

| 场景 | 规划器 | 0 kg | 0.5 kg | 1.0 kg | 1.5 kg |
|---|---|---|---|---|---|
| sparse_pillars | straight | 碰撞 0.9 s | 碰撞 0.9 s | 碰撞 0.9 s | 碰撞 0.9 s |
| sparse_pillars | apf | 成功 15.1 s | 成功 15.0 s | 成功 14.9 s | 成功 14.9 s |
| sparse_pillars | astar | 成功 10.7 s | 成功 10.6 s | 成功 10.6 s | 成功 10.6 s |
| cluttered_pillars | straight | 碰撞 1.2 s | 碰撞 1.2 s | 碰撞 1.2 s | 碰撞 1.2 s |
| cluttered_pillars | apf | 超时 60 s | 超时 60 s | 超时 60 s | 超时 60 s |
| cluttered_pillars | astar | 成功 10.1 s | 成功 10.0 s | 成功 9.9 s | 成功 9.9 s |
| wall_corridor | straight | 碰撞 1.3 s | 碰撞 1.3 s | 碰撞 1.3 s | 碰撞 1.3 s |
| wall_corridor | apf | 超时 60 s | 超时 60 s | 超时 60 s | 超时 60 s |
| wall_corridor | astar | 成功 10.8 s | 成功 10.8 s | 成功 10.7 s | 成功 10.7 s |

- A* 12/12 成功，最小净空 0.28~0.29 m；直线基线 0/12（1 s 左右撞障碍）；
  APF 在稀疏场景 4/4 成功（路径 11.7 m、耗时约为 A* 的 1.4 倍、净空 0.69 m），但在密集柱林与隔墙场景因局部极小超时（0/8）。
- 平均推力占比随负载近似线性上升：0.357 → 0.476 → 0.595 → 0.713（与理论悬停占比 m·g/Tmax 一致），
  1.5 kg 时最大推力占比 0.94（逼近饱和）；2.0 kg 超载仍能完成但最大占比 1.000（触顶饱和）。
- 关闭负载补偿后 0.5/1.0/1.5 kg 全部在 0.3~0.9 s 内 ground_contact 失败。
- 在 mock 点质量模型里，只要补偿正确，负载对几何跟踪误差影响很小（RMSE 0.70 基本不变）——
  负载的主要代价体现在推力余量（最大推力占比 0.47 → 0.94）上；真实 Attitude 动力学下的差异以在线上机结果为准。

详见 `results/offline/offline_report.md`、`results/offline/offline_results.csv` 与 `results/offline/trajectories_*.svg`。

## 已知限制

1. `PayloadMultirotor` 只施加货箱重力，不改变转动惯量、质心位置与气动阻力；真机负载偏置会更早触发姿态控制饱和。
2. 避障感知使用场景中障碍物的解析几何（等价于已知地图），不是机载激光/视觉感知；课程要求为"避障导航"，如需感知环节可后续接 Isaac Sim 射线传感器。
3. 离线 mock 不能替代 ISAAC Sim 验证；报告数据以在线结果为准。
