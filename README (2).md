# rc-lio-graph 的算法设计与当前实现

**更新于 2026-12-28。** 本文按当前代码、默认配置与已完成的仿真整理实现状态。系统使用官方 FAST-LIO2、外置 M-G365 融合、并行 ESKF 与 Local Opt、BTC + SC++ 地点识别和全局 GTSAM iSAM2。没有先验地图时从空图在线建图，保存后可跨运行重定位。

项目展示名为 `rc-lio-graph`，当前 ROS 2 包名仍为 `rc_lixvo`，节点名为 `lixvo`。构建、launch、安装路径和话题需使用各自实际名称。快速上手见 [英文 README](README.md)、[中文 README](README.zh-CN.md)，完整四方向重定位与窗口实验见 [field45 报告](docs/field45.md)。

## 1. 当前实现状态

| 能力 | 状态与边界 |
|---|---|
| 空图启动与在线建图 | 已实现，首个有效子图建立本次地图，随后增量加入里程计、局部 ICP 和回环因子 |
| FAST-LIO2 前端 | 使用 MID-360 内置 IMU 做惯性传播、激光更新与帧内去畸变 |
| 外置 M-G365 与 ESKF | 已实现并默认开启，估计位置、速度、姿态及惯性零偏，处理延迟观测 |
| Local Opt | 已实现并默认作为全局图输入，2 s 固定时滞、Combined IMU 预积分与线性化 Schur 边缘化 |
| 全局图 | GTSAM iSAM2 Pose3 图，使用关键帧相对运动、局部几何与已验证回环 |
| BTC 与 SC++ | 官方 BTC 源码适配与 SC++ 期刊算法的 C++ 移植，包含自适应角点和独立粗配准 |
| 回环质量控制 | 候选竞争、双向 ICP、跨窗口确认、事件去重、自适应协方差及长基线方向保护 |
| 地图持久化与重定位 | 保存完整全局图快照，可加载图定位，支持粗略里程计原点先验与盲重定位 |
| 自动稳定地图 | 已实现启发式回访判定与另存接口，完整覆盖和长期复用可靠性仍需实测 |
| 三轮码盘 | 已有 ESKF 接口与仿真可选模式，当前默认关闭，本轮成绩没有使用码盘 |
| 前端健康度 | 已实现状态、时间戳、创新和窗口几何诊断，当前仅用于报告状态 |
| 实机性能 | 尚无本项目实机真值精度与目标平台时延结论 |

Local Opt 已经包含真正的 IMU 预积分与位姿、速度、零偏变量。全局图维持 Pose3 变量。两层求解器承担不同职责，当前也没有集成完整 GLIM 系统。

## 2. 数据流与输出

```mermaid
flowchart TD
    L["MID-360 点云与内置 IMU"] --> F["官方 FAST-LIO2"]
    F --> P["FAST-LIO2 位姿"]
    F --> C["去畸变机体系点云"]
    M["独立 M-G365 IMU"] --> E["15 状态 ESKF"]
    M --> O["Local Opt · 2 s 固定时滞"]
    P --> E
    P --> O
    E -->|"初始化与当前状态参考"| O
    W["三轮码盘 · 默认关闭"] --> E
    E --> H["高频状态传播与局部输出"]
    O -->|"局部位姿修正"| H
    O -->|"默认全局图输入"| K["运动补偿窗口与关键帧"]
    E -.->|"可选全局图输入"| K
    C --> K
    K --> I["局部 ICP · 里程计先验"]
    K --> D["BTC + SC++ 检索与独立粗配准"]
    D --> V["候选竞争、双向验证、跨窗口确认与去重"]
    K -->|"相邻关键帧运动"| G["全局 GTSAM iSAM2 Pose3"]
    I --> G
    V -->|"调整协方差后的回环"| G
    G --> T["map 到 odom 修正"]
    T --> H
    G --> A["地图点云、完整图与稳定快照"]
```

| 输出 | 当前含义 |
|---|---|
| `/lixvo/odom` | 默认模式下为外置 IMU 与 FAST-LIO2 融合的 ESKF 连续状态 |
| `/lixvo/local_opt` | 用 Local Opt 修正更新 ESKF 高频传播位姿，提供局部定位输出 |
| `/lixvo/global` | 将全局图修正与选定局部输出组合得到的全局位姿 |
| `odom → lixvo_body` | ESKF 对应的局部机体 TF |
| `map → odom` | 包含全局图和当前局部优化修正的变换 |
| `/lixvo/map_cloud` | 在线建图的优化子图拼合点云，供低频可视化 |
| `/lixvo/frontend_health` | FAST-LIO2 跟踪状态及窗口几何诊断 |
| `/lixvo/save` | 请求保存全局图快照的 Trigger 服务 |

Local Opt 在 FAST-LIO2 观测时刻更新优化状态。两次观测之间的高频位姿输出使用 ESKF 传播及最近的局部优化修正。消息中不单独发布 Local Opt 优化后的速度和零偏，控制接口若需要这些量，应进一步明确输出约定。

控制部可按目前选择使用 `/lixvo/local_opt` 位姿。全局坐标修正由全局图提供，回环时可能发生调整，不能只看全局平均误差就判断控制输出是否平滑。

## 3. 局部融合与预积分

ESKF 的状态包含位置、速度、旋转、陀螺零偏与加计零偏。M-G365 用于逐样本传播，FAST-LIO2 位姿作为观测，码盘可作为可选速度约束。滤波器维护约 2 s 历史，按观测时间进行更新并重放到当前时刻。实机需统一时间戳、单位、坐标轴和参考点，标定雷达至外置 IMU 的旋转与杆臂。

Local Opt 在约 2 s 窗口内联合估计每个状态的位姿、速度和 IMU 零偏。相邻 FAST-LIO2 时刻之间使用外置 IMU 原始样本构造 `PreintegratedCombinedMeasurements` 与 `CombinedImuFactor`，FAST-LIO2 位姿因子使用 Huber 鲁棒核。求解使用 GTSAM Levenberg–Marquardt，当前每次最多 5 次迭代。这是局部非线性优化，尚无全局凸性保证。

过期状态通过线性化图的 Schur 消元移出窗口，保留边界位姿、速度、零偏的联合信息及交叉项，再以 `LinearContainerFactor` 保存边缘先验。该处理在线性化点成立，后续仍受线性化误差影响。

ESKF 与 Local Opt 共用 FAST-LIO2 和外置 IMU，输出存在相关性。全局图选择其中一路的关键帧相对位姿，默认使用 `local_opt`，不会将两路作为相互独立的完整里程计重复加入。

实现见 [filter.cpp](src/filter.cpp)、[local_optimizer.cpp](src/local_optimizer.cpp)、[node.cpp](src/node.cpp)。

## 4. 点云积分与关键帧

距离处理已按 [improve.md](improve.md) 完成审查与实现，参数和完整回放对照见 [距离改进说明](docs/range_sampling.md)。小场地默认维持 13 m 和均匀采样，扩距方案通过 `config/range25.yaml` 独立开启。该配置按单帧距离分层采样，SC++ 为 25 m、径向 25 圈、笛卡尔 50 × 50 格。BTC 内部的 13 m 截断已移除。加载旧地图沿用原范围与描述图尺度。

当前采用共享扫描缓冲区，最大窗口宽度 0.9 s、输出步长 0.3 s。逻辑窗口按传感器时间定义为 `[t₀ + kH, t₀ + kH + W)`。正常 10 Hz 扫描时通常每窗约 9 帧，相邻窗口共享约 6 帧，子图输出频率约 3.33 Hz。

FAST-LIO2 完成帧内去畸变。跨帧积分将第 i 帧点按以下关系变换到窗口末端参考系，位姿在窗口末端时间插值。

$$
p^{S_k} = (T^O_{S_k})^{-1} T^O_{B_i} p^{B_i}
$$

节点还处理雷达安装旋转和外置 IMU 参考点转换。当前雷达前上倾 45°，配置的横滚、俯仰、偏航为 `[45.0, 0.0, 90.0]` 度。输入接入时需避免重复应用世界变换或重复去畸变。

| 参数 | 当前值 | 作用 |
|---|---:|---|
| `window_ms` / `hop_ms` | 900 / 300 | 最大积累时长与输出步长 |
| `max_gap_ms` | 180 | 扫描间断超过门限时清空窗口 |
| `max_path_m` | 3.0 | 窗口内累计平移上限，运动过大则缩短窗口 |
| `max_turn_rad` | 1.05 | 窗口内累计转角上限 |
| `voxel_m` | 0.07 | 子图基础体素，米 |
| `pointcloud_max_range_m` | 13.0 | 单帧距离上限，扩距配置为 25.0 米 |
| `range_adaptive_voxel` | false | 扩距配置开启分层采样及稀疏平面邻域支持 |
| `range_breakpoints_m` | [5.0, 12.0, 25.0] | 四层的距离分界，米 |
| `range_voxel_scale` | [1.0, 2.0, 4.0, 6.0] | 各层体素相对基础体素的倍数 |
| `key_distance_m` / `key_turn_rad` | 0.30 / 0.35 | 关键帧平移与转角门限 |

并非每个窗口都创建图节点。特征在所属子图局部坐标中保存，图优化整体调整节点位姿。当前不会因位姿图优化重新积分各子图内部原始扫描。实现见 [window.cpp](src/window.cpp) 与 [slam.cpp](src/slam.cpp)。

## 5. BTC、SC++ 与特征维护

SC++ 使用重力对齐点云生成极坐标和笛卡尔描述，分别检索与精排，再合并候选。在线建图已建立坐标关系时，里程计预测可参与候选范围筛选。盲重定位首次对齐前没有当前轨迹与旧地图之间的坐标先验。

BTC 调用适配后的官方 `BtcDescManager::GenerateBtcDescs`，生成平面投影角点、50 位占据描述和三角形。默认使用最多 5 个原生投影面、0.20 m 分辨率、0.35 m NMS 半径、80 个角点上限、每点 10 个近邻和 240 个三角形上限。

- 强角点至少有 6 个占据层。自适应模式下，强角点不足 `min(24, keys)` 时优先补水平投影角点，再补较弱的原生角点。候选可下调至 4 个占据层，保持补点最小间距。
- ROI 是本项目的角点预算分配扩展，优先选择 SC++ 网格中高度结构变化较大的区域。其收益仍需分场景验证。
- 候选内部比较三角形几何与顶点二值描述，聚合一致对应生成初值。二值描述使用 Dice，相似度门限默认为 0.60。
- 独立粗配准在常规候选验证失败后尝试，由重力对齐的 BTC 角点对估计平移和航向。重力方向来自里程计，仍保留几何、航向和运动一致性检查。
- ICP 收敛后重新计算距离小于 18 cm 的一对一角点匹配。双向均至少有 4 对、覆盖较小角点集的 12%，且两侧具有足够二维空间分布时，记为 `btc_distributed=1`。

最终角点对应依赖 ICP 解。`seed_inliers=0/0` 与 `btc_post>0` 可以同时出现，不能将后验匹配数解释为三角形独立求解成功。常规配准会比较三角形初值、先验引导角点初值和原始位姿初值，而非强制只用一种来源。

稳定三角形维护避开共享扫描的重复观测，在局部坐标中保存特征归属，按优化位姿进行空间去重与容量管理。`capacity=5000` 限制稳定三角形轨迹数，不限制全部节点、因子或点云内存。BoW 与固定词库接口已实现，但默认 `vocabulary: ''`，当前成绩没有要求加载训练词库。

实现见 [BTC 适配](src/btc_adapter.cpp)、[粗配准](src/btc_coarse.cpp)、[SC++](src/scan_context.cpp)。默认构建生成 `build/btc/btc_core.h`，使用方通过构建目录包含该头文件。

## 6. 全局因子图与回环可信度

全局图只优化关键帧 Pose3。相邻位姿使用所选局部里程计的相对运动连接。局部 ICP 选择近期、不共享扫描的非相邻子图，以局部里程计坐标作为初值，在严格创新门限内形成较弱几何约束。

历史检索后的多个候选和多个初值分别进行正反向点到平面 ICP，检查重叠、残差、几何条件、互逆一致性与歧义。当前双向闭合门限为 8 cm、0.75°。还需通过两个非重叠窗口的确认，以及基于时间和目标区域的回环事件去重。共享点云的连续回环不能当作完全独立证据重复加强。

采用相对测量 `Zᵢⱼ` 时，图因子的残差为

$$
r_{ij} = \operatorname{Log}(Z_{ij}^{-1}T_i^{-1}T_j)
$$

局部 ICP 和回环使用 Huber 鲁棒核。当前三个协方差处理开关独立生效。

| 开关 | 处理 |
|---|---|
| `local_icp_regularization` | 新局部 ICP 边的归一化协方差加单位阵，降低过强方向权重并保留耦合项 |
| `loop_adaptive_covariance` | 双向 BTC 分布不足时，增加新回环水平平移和偏航方差 |
| `loop_long_baseline_guard` | 水平基线超过 2 m 且偏航与横向位移相关系数绝对值超过 0.90 时，增加横向平移和偏航方差 |

后两项沿当前帧的重力方向计算，保留原协方差交叉项，不额外增加高度、横滚、俯仰的边际方差。图状态相互耦合，这些方向的最终误差仍可能改变。增量与具体公式见 [中文运行文档](README.zh-CN.md#回环权重与对照实验)。快照保存调整后的协方差，加载和图重建不会重复添加。

这些处理减轻了置信度高估，未消除同源点云约束之间的相关性。对称场地误配、退化方向和弱角点回环仍需持续检查。实现见 [registration.cpp](src/registration.cpp)、[graph.cpp](src/graph.cpp)、[slam.cpp](src/slam.cpp)。

## 7. 在线地图、保存与跨运行重定位

`load_map` 为空时可在线建图。地图点云按各节点当前全局位姿拼合发布，完整图保存每个节点的局部点云、扫描时间索引、特征、全局位姿、边及协方差、稳定轨迹、词库与配置。

稳定地图判定使用回访前创新、图优化后修正、累计行程、稳定特征和空间分离条件。当前要求两次空间分离的合格回访；`ready=1` 是启发式可复用状态，仍应人工复核场地覆盖、错误闭环和高台几何。一次回环或达到固定运行时长不会自动证明地图完成。

加载地图时可保持盲重定位，也可提供 `map_from_odom_xyyaw_deg` 的粗略原点变换，帮助排除对称区域。该变换用于候选与结果检查，实际成功仍需配准和跨窗口确认。键盘仿真默认按录图区域提供该先验，`--blind` 可关闭；`field45` 自动测试使用盲重定位。

保存请求先返回 `queued`，看到日志 `saved <路径>` 后才表示写盘完成。在线驾驶退出时保存完整图，稳定地图在通过判定后单独保存。快照不包含外层滤波器和局部平滑器的完整运行状态，也不替代原始 IMU 与点云录包。重启后需重新初始化局部融合。

## 8. 当前默认运行方式

安装与依赖按 [README.md](README.md) 完成。工作区是 zsh 时使用 `.zsh` 环境脚本，bash 使用 `.bash`。以下为 bash 示例。

```bash
source /opt/ros/jazzy/setup.bash
source build/frontend/install/setup.bash
source build/install/share/rc_lixvo/local_setup.bash

# 从空图起步，默认模拟 G365，运行 ESKF 和 Local Opt，码盘关闭
bash tools/drive.sh --map online

# 使用仓库提供的场地资源
bash tools/drive.sh --root "$PWD/handoff/assets" --map online

# 加载本轮重建的双向图，键盘仿真默认带粗略起点先验
bash tools/drive.sh --map "$PWD/build/field/refresh_20261226/both/ros_reference.map" --start east

# 在另一个终端请求当前驾驶会话保存快照
bash tools/drive.sh --save-snapshot
```

驾驶脚本默认 `--fusion eskf`，全局图使用 `local_opt`。七个算法开关在 [config/indoor.yaml](config/indoor.yaml) 中默认开启，launch 同步开启。需要对照时可显式传入 `--no-*`。

```bash
bash tools/drive.sh --map online --fusion eskf --global-odom local_opt \
  --local-icp-regularization --btc-coarse-registration \
  --btc-adaptive-corners --btc-post-icp-inliers --frontend-health \
  --loop-adaptive-covariance --loop-long-baseline-guard

# 测试保留原回环权重的版本
bash tools/drive.sh --map online \
  --no-loop-adaptive-covariance --no-loop-long-baseline-guard

# 不使用外置 IMU，仅运行 FAST-LIO2 前端输出
bash tools/drive.sh --map online --fusion lio
```

实机 launch 默认等待外置 IMU。未连接 M-G365 时，显式关闭并选择 ESKF 输出路径，此时该路径转发 FAST-LIO2 位姿。

```bash
ros2 launch rc_lixvo indoor.launch.py save_path:="$PWD/arena.map"
ros2 launch rc_lixvo indoor.launch.py external_imu:=false global_odom_source:=eskf
```

修改配置或 launch 后运行 `cmake --install build` 更新安装目录。`drive.sh` 直接读取工作区配置。直接启动节点但不加载参数文件时，C++ 内部默认值仍可能不同，应以实际启动日志为准。

### 不同距离配置的完整启动命令

以下命令在项目根目录执行，每次选一组启动。全部驾驶命令显式使用 `--map online` 从空图建图，默认运行 ESKF 和 Local Opt，全局图使用 Local Opt，码盘关闭。`bash tools/drive.sh` 会自行加载 ROS 环境。需要使用仓库内仿真资源时，在驾驶命令末尾添加 `--root "$PWD/handoff/assets"`。

**当前默认是不分层。** 裸命令 `bash tools/drive.sh` 的地图选项默认是 `ring`，会尝试加载已有地图。检查当前建图方法时请保留 `--map online`。

| 方案 | 对应配置 | 模拟雷达 / 后端距离 | 子图体素 | SC++ 范围与网格 |
|---|---|---|---|---|
| 当前小场地默认 | `indoor.yaml` | 13 / 13 m | 全距离 0.07 m | 12 m，PC 12×48，CC 24×24 |
| 原距离显式对照 | `indoor.yaml` + `range_legacy.yaml` | 13 / 13 m | 全距离 0.07 m | 12 m，PC 12×48，CC 24×24 |
| 25 m 分层 | `indoor.yaml` + `range25.yaml` | 25 / 25 m | 0.07 / 0.14 / 0.28 / 0.42 m | 25 m，PC 25×48，CC 50×50 |
| 25 m 均匀采样对照 | 同上，再显式关闭分层 | 25 / 25 m | 全距离 0.07 m | 25 m，PC 25×48，CC 50×50 |

#### 1. 当前默认启动，不使用分层

最简命令已经关闭分层。

```bash
bash tools/drive.sh --map online
```

希望在命令中明确锁定不分层时使用下面这一组。融合与全局图来源也显式写出。

```bash
bash tools/drive.sh --map online --fusion eskf --global-odom local_opt \
  --lidar-range 13 --no-range-adaptive-voxel
```

预期启动日志包含 `CLOUD_RANGE max_m=13.00 layered=0 sparse_planes=0` 和 `sc_range_m=12.00 sc_grid=12x48/24x24`。

#### 2. 原距离默认配置，显式加载对照文件

```bash
bash tools/drive.sh --map online --fusion eskf --global-odom local_opt \
  --lidar-range 13 --params-file config/range_legacy.yaml \
  --no-range-adaptive-voxel
```

这组与当前未修改的 `indoor.yaml` 使用相同距离和均匀采样策略。`range_legacy.yaml` 仅恢复距离、体素和 SC++ 相关设置，其他算法仍沿用当前主配置，历史版本的全部代码与参数不会因此回退。

#### 3. 启用 25 m 分层方案

```bash
bash tools/drive.sh --map online --fusion eskf --global-odom local_opt \
  --lidar-range 25 --params-file config/range25.yaml \
  --range-adaptive-voxel
```

距离分界为 5 / 12 / 25 m，体素依次为 0.07 / 0.14 / 0.28 / 0.42 m，上限为 25 m。同步启用稀疏 ICP 平面邻域支持。预期日志包含 `CLOUD_RANGE max_m=25.00 layered=1 sparse_planes=1` 和 `sc_range_m=25.00 sc_grid=25x48/50x50`。25 m 以上点默认被裁掉，回波质量筛选尚未实现。

#### 4. 保留 25 m 范围，单独关闭分层

```bash
bash tools/drive.sh --map online --fusion eskf --global-odom local_opt \
  --lidar-range 25 --params-file config/range25.yaml \
  --no-range-adaptive-voxel
```

此时子图全距离使用 0.07 m 体素，稀疏平面邻域支持也关闭，SC++ 保留 25 m 配置。预期日志包含 `max_m=25.00 layered=0 sparse_planes=0`。这组可能保留更多点，需要关注 `cloud_points`、`window_build` 和 `backend`。

#### 为什么小场地默认关闭分层

现有四方向回放使用同一批历史 13 m 原始输入。扩距分层方案同时改变采样密度、SC++ 尺度和稀疏平面支持，四条路线的全局 XY RMSE 分别由 **4.56 / 6.93 / 5.92 / 7.24 cm** 变为 **5.52 / 9.16 / 7.45 / 9.19 cm**，顺序为北、南、东、西。因此当前小场地保持原范围和均匀采样，将扩距方案留作独立配置。

这次比较没有新增体育馆外围回波，前端也在每次运行中独立初始化，无法将变化单独归因于分层。扩大范围在真实外围结构上的收益仍需验证。详细测试见 [距离改进说明](docs/range_sampling.md)。

#### ROS 2 实机启动

先按实际 shell 加载环境，完成构建安装后再运行 launch。以下分别为 bash 和 zsh，选用当前 shell 对应的一组。

```bash
# bash
source /opt/ros/jazzy/setup.bash
source build/frontend/install/setup.bash
source build/install/share/rc_lixvo/local_setup.bash
```

```zsh
# zsh
source /opt/ros/jazzy/setup.zsh
source build/frontend/install/setup.zsh
source build/install/share/rc_lixvo/local_setup.zsh
```

当前默认、原距离显式对照、25 m 分层的 launch 命令依次如下。实机需先接好 Livox 驱动与外置 IMU，核对坐标轴、安装外参及时间戳。launch 会启动 FAST-LIO2 和后端。

```bash
# 当前主配置，13 m 均匀采样
ros2 launch rc_lixvo indoor.launch.py save_path:="$PWD/arena.map"

# 原距离显式对照，13 m 均匀采样
ros2 launch rc_lixvo indoor.launch.py \
  range_profile:=range_legacy.yaml save_path:="$PWD/arena_legacy.map"

# 25 m 分层方案
ros2 launch rc_lixvo indoor.launch.py \
  range_profile:=range25.yaml save_path:="$PWD/arena_range25.map"
```

launch 当前没有单独暴露分层开关参数。需要实机测试 25 m 均匀采样时，保持已有 FAST-LIO2 运行，使用下面的后端命令替代 launch 中的后端，避免同时启动两个 `lixvo` 节点。

```bash
build/lixvo_node --ros-args --params-file config/indoor.yaml \
  --params-file config/range25.yaml -p range_adaptive_voxel:=false \
  -p save_on_exit:=true -p save_path:="$PWD/arena_range25_uniform.map"
```

没有连接 M-G365 时，launch 命令添加 `external_imu:=false global_odom_source:=eskf`。直接节点命令则添加 `-p use_external_imu:=false -p global_odom_source:=eskf`。此时保留的 `eskf` 输出路径转发 FAST-LIO2 位姿，Local Opt 不运行。

#### 参数覆盖和旧地图注意事项

- 驾驶脚本按 `indoor.yaml`、`--params-file`、命令行开关的顺序覆盖参数。`--lidar-range` 只控制模拟雷达，需要与后端范围一起设置。
- 加载 `.map` 时，距离、分层、平面支持与 SC++ 尺度由快照决定。命令行的 `--no-range-adaptive-voxel` 无法改写已加载地图的采样策略。测试这些配置应使用 `--map online` 重新建图。
- 配置分层并不会关闭现有七个算法模块。ESKF、Local Opt、局部 ICP 正则化、BTC 与回环保护仍按主配置运行。
- 修改配置或 launch 后执行 `cmake --install build` 更新安装目录。驾驶脚本直接读取工作区配置。


## 9. 日志与诊断

每条新加入的有效回环输出 `LOOP_SUCCESS`，包含两节点 ID、相对位姿、标称噪声、初值内点、ICP 后内点、分布标志、特征数、水平基线、方向相关系数和协方差增量。终端与 `session.log` 同时记录，MuJoCo 的计数只统计本轮新加入的有效回环。

- `seed_inliers`、`btc_post` 分别为正反向初值内点与最终对应数。未开启最终重算时 `btc_post=-1/-1`。
- `key_corners=-1 key_triangles=-1` 代表该窗口没有新增关键帧。`stable` 是稳定三角形轨迹数量。
- `BTC_COARSE confirmed=1` 表示两个确认窗口中至少一个用到了粗配准，不能据此断定最终初值只来自 BTC。
- `FRONTEND_HEALTH` 报告等待、退化和丢失状态，另列窗口几何。诊断不会自动切换里程计来源或修改图因子。
- `mapping ... revisits=2/2 ready=1` 为当前稳定地图判定结果，与 MuJoCo 回环计数含义不同。

驾驶输出在 `build/drive/<时间戳>/`，保留 CSV、三路轨迹与误差 SVG、运行日志、完整图和可能生成的稳定图。真值只用于显示与离线评分。

## 10. 最新已完成实验

### 10.1 长时间自由驾驶在线建图

2026-12-28 的基准为 `build/drive/20261228_200824_724558/run_01_east`。最终遥测时间 **673.295 s**，记录里程 **893.39 m**，完整图为 **1,657 个节点、2,654 个因子、159 条回环**，另有 838 条局部 ICP 边。42 条回环触发弱支持降权，4 条触发长基线保护，其中 2 条同时触发两项。后端窗口耗时中位数 / P95 / 最大值为 **9.07 / 66.23 / 136.96 ms**。

按各路全部有效样本计算，位置单位为厘米，航向为度。Local Opt 约 10 Hz 输出，ESKF 与 Global 记录的中位周期为 5 ms。

| 输出 | 样本数 | XY 平均 | XY 中位数 | XY RMSE | XY P95 | XY 最大 | 高度 RMSE | 航向 RMSE |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| ESKF | 134,020 | 5.14 | 5.10 | 5.64 | 8.85 | 14.73 | 1.73 | **0.161** |
| Local Opt | 6,694 | 5.05 | 5.01 | 5.53 | 8.63 | 14.56 | 1.72 | **0.160** |
| Global | 129,200 | **3.94** | **3.72** | **4.45** | **7.72** | 14.52 | **1.39** | 0.227 |

在 129,200 个 ESKF／Global 公共时间戳上，Global 将 XY RMSE 从 5.63 降至 4.45 cm，高度 RMSE 从 1.73 降至 1.39 cm，航向 RMSE 从 0.160 增至 0.227°。本次 Global 的 XY RMSE、P95 和航向 RMSE 数值低于 V1.5 计划的 5 cm、8 cm 和 0.3° 仿真参考门限。

运行中发生 5 次 IMU 间断，均重新初始化并恢复；控制端从 LOST 到局部／全局有效为 **1.89–7.58 / 2.85–8.47 s**。Global 最长输出间隔为 2.405 s。完整地图与稳定地图均已保存。逐次恢复、全部误差和复算命令见[长时间运行报告](docs/drive_20261228.md)与[评分 JSON](docs/drive_20261228.json)。这段约 11.2 分钟的仿真不替代 60 分钟连续测试和实车验收。

### 10.2 四方向盲重定位

2026-12-26 重新运行 4 次建图与 20 次查询。双向图有 151 个节点、251 个因子、4 条建图回环，导出 49,998 个点。0.9 s 双向地图在两组噪声下均完成 4/4 定位，单向地图只完成北、东两条路线。

| 起点 | 首组首次定位 | 首组 XY 中位数 | 首组 XY RMSE | 首组 XY 最大 | 复测 XY 中位数 |
|---|---:|---:|---:|---:|---:|
| 北 | 2.70 s | 4.05 cm | 4.56 cm | 9.44 cm | 4.93 cm |
| 南 | 2.70 s | 6.70 cm | 6.93 cm | 13.90 cm | 7.28 cm |
| 东 | 5.38 s | 4.97 cm | 5.92 cm | 12.31 cm | 5.17 cm |
| 西 | 2.30 s | 6.58 cm | 7.24 cm | 13.78 cm | 6.69 cm |

三种窗口均完成首组 4/4 定位。0.6、0.9、1.2 s 的四圈平均 XY RMSE 分别为 5.49、6.16、5.29 cm，首次定位中位数分别为 2.30、2.70、3.49 s。保留既有 0.9 s 默认值，下一轮应复测其他窗口在第二组噪声和不同路线下的表现。

这组路线只绕中央高台，不包含登台。完整参数、输入种子、三路 CSV、图像与复现命令见 [field45.md](docs/field45.md)。数据来自仿真，不能直接作为实机精度承诺。

## 11. 后续验证与代码入口

优先补充实机传感器时间同步、安装旋转与杆臂、M-G365 噪声和零偏标定，再对平地、坡道、高台、反向重访和动态遮挡分别统计误差。因子置信度应继续检查同源约束相关性、退化方向、图修正幅度和连续回环重复证据。

目标平台的 P50/P95/P99 时延、内存和队列积压仍需测量。稳定三角形容量不能代表全局图内存上限，固定时滞窗口也不会限制全局节点数量。GLIM 为设计参考，当前运行流程不依赖 GLIM。

| 入口 | 内容 |
|---|---|
| [config/indoor.yaml](config/indoor.yaml) | 中文参数注释与当前默认开关 |
| [src/node.cpp](src/node.cpp) | ROS 2 接入、局部输出传播、TF、日志与后台图处理 |
| [src/local_optimizer.cpp](src/local_optimizer.cpp) | Combined IMU 预积分、局部优化与边缘化 |
| [src/slam.cpp](src/slam.cpp) | 检索、确认、去重、局部 ICP 与回环协方差 |
| [src/registration.cpp](src/registration.cpp) | 候选初值、点到平面 ICP、几何条件与角点支持 |
| [src/graph.cpp](src/graph.cpp) | 全局 iSAM2 Pose3 因子图 |
| [src/storage.cpp](src/storage.cpp) | 图快照序列化、兼容与地图点云导出 |
| [tools/drive/drive.py](tools/drive/drive.py) | 键盘驾驶与仿真进程管理 |
| [tests/field_ros.py](tests/field_ros.py) | 原始消息回放与三路位姿评分 |
| [tests/field_report.py](tests/field_report.py) | 实验统计 CSV 与图表生成 |

```bash
ctest --test-dir build --output-on-failure
bash tools/drive.sh --check-contact
```

第三方代码的来源、固定版本和许可见 [THIRD_PARTY.md](THIRD_PARTY.md)。BTC、SC++ 与本项目适配代码需分别按各自许可处理。
