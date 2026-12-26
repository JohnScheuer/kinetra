![KINETRA — conceptual vector banner](assets/brand/kinetra-hero-vector.svg)

<p align="center">
  <img src="assets/badges/release.svg" alt="Release: v1.0.0" height="20">
  <img src="assets/badges/license.svg" alt="License: Apache 2.0" height="20">
  <img src="assets/badges/cpp.svg" alt="C++: 20" height="20">
  <img src="assets/badges/cmake.svg" alt="CMake: 3.22.1" height="20">
</p>

<p align="center">
  <img src="assets/badges/mujoco.svg" alt="MuJoCo: 4.2.0" height="20">
  <img src="assets/badges/eigen.svg" alt="Eigen: 3.4.0" height="20">
  <img src="assets/badges/threejs.svg" alt="Three.js: r160" height="20">
  <img src="assets/badges/doctest.svg" alt="doctest: 2.5.3" height="20">
</p>

<p align="center">
  <img src="assets/badges/ubuntu.svg" alt="Ubuntu: 22.04" height="20">
  <img src="assets/badges/environment.svg" alt="Environment: WSL2" height="20">
  <img src="assets/badges/gcc.svg" alt="GCC: 11.4" height="20">
  <img src="assets/badges/architecture.svg" alt="Architecture: x86-64" height="20">
</p>

CMake 及第三行徽章描述 R4 复现中观测到的环境（Ubuntu 22.04.5、GCC 11.4.0），不代表最低要求或兼容性矩阵。历史 Phase 5.2-C 基准测试具有独立的来源背景；详见 [REPRODUCING.md](REPRODUCING.md) 及下文运行时章节。

# KINETRA 金特拉

[English](README.md) · 简体中文

**机器人控制与研究平台** — 以控制实现精准

面向复杂接触操作的 C++20 机器人研究与仿真平台，集成七自由度机械臂建模、控制、规划、仿真与性能测量。所有实验结果均来自历史仿真或软件测量；不代表实体机器人验证或工业认证。

## KINETRA V3 项目演示

92 秒项目演示，展示 KINETRA 机器人研究平台的机械臂仿真、控制与可视化能力。

<p align="center">
  <a href="https://github.com/JohnScheuer/kinetra/releases/download/v1.0.0/KINETRA_Showcase_V3.mp4">
    <img src="assets/brand/kinetra-showcase-v3.jpg" alt="KINETRA V3 项目演示：仿真机械臂；点击播放视频" width="960">
  </a>
</p>

<p align="center">
  <a href="https://github.com/JohnScheuer/kinetra/releases/download/v1.0.0/KINETRA_Showcase_V3.mp4">观看 KINETRA V3 项目演示 — 92 秒 MP4</a>
</p>

## 项目概览

KINETRA 提供模块化软件环境，用于研究机械臂运动、接触交互和基于仿真的评估。项目将可复用的原生组件与实验、可视化工具结合；本文证据均为带有限定条件的历史记录。

## 工程要点

现有证据分别支持冗余七自由度机械臂建模、原生机器人运动学与机器人动力学、力位混合控制、自适应接触控制、运动规划、安全监督、固定步长运行时与遥测、回放可视化及实验评估。各项能力及其边界在下文说明。

## 系统架构

![系统架构](assets/brand/01-system-architecture.svg)

KINETRA 将任务参考量、控制决策、安全监督与仿真解耦。Episode 负责接触估计与遥测。`SafetySupervisor` 是 `SafeTorque` 的唯一创建者，在仿真步进之前对控制器请求的力矩进行安全处理。

`include/kinetra` 与 `src` 中的原生模块涵盖机器人建模、SE(3)、运动学、动力学、轨迹、规划、控制、接触估计、安全、任务、场景及遥测。MuJoCo 提供仿真对象；原生动力学与 MuJoCo 接触求解器相互独立。

```mermaid
flowchart LR
  Apps[演示、实验、基准测试、回放导出] --> Episode[Episode 编排]
  Episode --> Task[任务参考与状态机]
  Task --> Controller[控制器变体]
  Controller --> Safety[安全监督器 SafetySupervisor]
  Safety --> Sim[MuJoCo 仿真器]
  Sim --> Obs[观测与接触估计]
  Obs --> Task
  Episode --> Telemetry[TelemetryFrame / 有界 SPSC 环形缓冲区 / CSV]
  Telemetry --> Evidence[实验与基准测试记录]
  Evidence --> Web[本地控制中心：data.js / app.js / scene.js]
  Model[RobotSpec 与 SceneSpec] --> Episode
  Kinematics[机器人运动学] --> Controller
  Dynamics[机器人动力学] --> Controller
  Planner[CollisionChecker / RRT-Connect] --> Task
```


四张经核对的 Mermaid 架构图见 [`diagrams/`](diagrams/)，分别说明总体架构、控制环、运行时检测以及仿真与可视化。



### 控制环

```mermaid
flowchart TD
  Tick[固定步长 Episode 执行周期] --> Observe[仿真器观测]
  Observe --> Estimate[ContactEstimator 与任务侧接触估计]
  Estimate --> Ref[任务参考量 / 阶段 / 期望力与力矩]
  Ref --> Compute[已选控制器：PD+g / 计算力矩 / 阻抗 / 混合 / 自适应]
  Compute --> Request[请求力矩与控制器诊断信息]
  Request --> Guard[SafetySupervisor 校验并生成 SafeTorque]
  Guard --> Step[MuJoCo 仿真器步进]
  Step --> Frame[TelemetryFrame 与 Episode 状态]
  Frame --> Tick
```

### 运行时检测

```mermaid
flowchart LR
  Episode[Episode 执行周期] --> Stage[控制器与其他阶段计时]
  Stage --> Bench[kinetra_bench 工作负载与重复次数]
  Episode --> Frame[固定大小 TelemetryFrame]
  Frame --> Ring[有界 SPSC 环形缓冲区]
  Frame --> CSV[CSV 写入器 / 实验产物]
  Bench --> JSON[基准测试 JSON、元数据、资源清单、原始 CSV]
  Ring --> Consumer[检测数据使用方]
  CSV --> Consumer
  JSON --> PerformanceLab[Performance Lab 已选证据]
```

### 仿真与可视化

```mermaid
flowchart LR
  Scene[SceneSpec / 机器人与任务参数] --> Sim[MuJoCo 仿真器]
  App[kinetra_experiments / 演示程序] --> Episode[Episode 与任务] --> Sim
  Episode --> Export[回放导出器 / 录制 JSON]
  Export --> Data[web/js/data.js 加载器与目录]
  Data --> AppJS[web/js/app.js 控制中心]
  AppJS --> SceneJS[web/js/scene.js 渲染与交互控制]
  SceneJS --> Three[Three.js r160 + OrbitControls]
  R1AR[9 个恢复的 JSON 回放记录；同期恢复来源] --> Data
```

## 机器人引擎

![机器人引擎](assets/brand/02-robotics-engine.svg)

KR7 架构面向冗余七自由度机械臂。原生运动学提供正运动学与雅可比矩阵相关运算；刚体动力学包括质量矩阵、偏置项/重力项及逆动力学。设计规定采用自适应阻尼的阻尼最小二乘逆运动学，并区分关节限位、奇异位形及不可达目标。历史数值检查属于软件与仿真证据，而非实体测量。

## 自适应接触控制

![自适应接触控制](assets/brand/03-adaptive-control.svg)

控制器包括带重力补偿的 PD 控制、计算力矩控制、笛卡尔阻抗控制、力/位置混合控制及自适应接触控制。自适应控制器由接触状态触发，并受边界约束。任务接口中的接触估计与仿真真值分离。

在高摩擦表面接触条件下（μ = 0.7，种子 25–28），四个种子的力误差 RMS 均值分别为混合控制 3.96465 N、低带宽混合控制 2.64592 N、自适应控制 0.095878 N；相对混合控制降低约 97.58%。在另一项 4 N 扰动条件下，自适应控制为 0.335559 N，混合控制为 0.276811 N。性能改善取决于具体场景。

![adaptive-force-error](assets/charts/adaptive-force-error.svg)

## 运动规划

![运动规划](assets/brand/04-motion-planning.svg)

运动规划采用 RRT-Connect 与路径捷径优化，并使用离散碰撞检测。路径报告包含间隙、长度、平滑度/可操作度及关节裕量。离散检测不能证明连续路径无碰撞。安全机制包含力矩、力与任务限制、故障处理以及 LDLT 求解结果的有限性检查。

## 高性能运行时

![高性能运行时](assets/brand/05-runtime.svg)

固定步长 Episode 执行、有界遥测接口、CSV 输出及基准测试工具支持性能分析。Phase 5.2-C 报告将下表数值归于三次历史 Release 重复测量。三份归档基准记录注明 GCC 11.4.0、Release 以及 WSL2 上的单线程墙钟微基准测试，但对其各次中位数再取中位数并不能复现下表。报告数值与这些运行的精确关联、CPU 身份及完整构建参数仍未确定。这是现有证据的永久来源限制。R4 复现中观测到的环境与此分开，不能用来证明原始基准测试的环境。

| 操作 | 报告中的中位数 (µs) |
|---|---:|
| 质量矩阵 | 2.783 |
| 混合控制器 | 5.289 |
| 自适应控制器 | 5.197 |
| 物理仿真步 | 6.403 |
| 完整 Episode 步 | 12.780 |

独立调度基准测试采用 1 ms 周期，三次重复各采样 1,000 次，未观察到超期。这些结果依赖主机、构建与工作负载，不构成 WCET 或整体截止时间保证。1 kHz 仍是设想目标。

![runtime-latency](assets/charts/runtime-latency.svg)

## 仿真与控制中心

![仿真与控制中心](assets/brand/06-control-center.svg)

基于 MuJoCo 的任务涵盖自由空间轨迹跟踪、表面接触、轴孔装配（Peg-in-Hole）、避障及鲁棒性测试。本地 Web 控制中心使用 HTML/CSS/JavaScript、Three.js r160 与 OrbitControls，提供回放及轨迹、位姿、接触、力、延迟和安全状态视图。

恢复的九个 JSON 资源共包含 7,384 帧。已检查结构兼容性，但未确认其历史字节一致性或数值有效性。以下六张由所有者手动提供的截图作为编辑性展示材料纳入文档。它们不是自动采集凭证，也未通过密码学方式关联到精确回放帧。

两个界面均正常显示，但临时手动截图工作区中没有可用的汇总数据集：Controller Comparison 未加载 `experiment_summary.json`，Performance Lab 未加载预期的 `results/runs/` 证据。这些观察仅适用于该临时工作区，不能据此认定原始仓库存在缺陷或历史证据丢失。


| 机械臂与轨迹视图 | 表面上方的机械臂 |
|---|---|
| ![机械臂与轨迹视图](assets/replay/01-trajectory-tracking.PNG) | ![表面上方的机械臂](assets/replay/02-surface-contact.PNG) |
| 夹具上方的机械臂 | 矩形障碍物旁的机械臂 |
| ![夹具上方的机械臂](assets/replay/03-adaptive-high-friction.PNG) | ![矩形障碍物旁的机械臂](assets/replay/04-peg-in-hole.PNG) |
| 高摩擦自适应接触（可见标签） | 控制中心 |
| ![高摩擦自适应接触（可见标签）](assets/replay/05-obstacle-avoidance.PNG) | ![控制中心](assets/replay/06-control-center.webp) |

保存为 `05-obstacle-avoidance.PNG` 的截图明确标注场景 `surface high friction mu0p7 · adaptive`、时间 7.04 s、阶段 `Track`、法向力 10.82 N、接触状态 `YES`；原有避障图注缺乏支持。这些是界面展示的瞬时值，不是实验汇总指标。其他裁剪截图仅对可见几何作中性描述，因为精确场景关联尚未确定。原图字节及文件名均予保留；不主张与任何精确历史回放帧对应。

## 实验验证

![实验验证](assets/brand/07-validation.svg)

历史 Phase 5.2-C 结果：

| 验证项目 | 结果 |
|---|---:|
| Release 测试用例 | 46/46 |
| Debug ASan/UBSan 测试用例 | 46/46 |
| 每种配置的断言 | 89,184/89,184 |
| 多种子结果 | 64 PASS / 8 DEGRADED / 0 FAIL |
| 自适应控制子集 | 24/24 PASS |

多种子测试覆盖六种条件、三种控制器及四个种子。混合控制与低带宽混合控制各有 20 PASS 和 4 DEGRADED。独立的开环 FAIL 与预期中止结果不计入上述 72 项。

每次限定范围的历史比较覆盖 34 个 CSV 文件、482,472 行及 35,702,928 个非时间字段，差异为零；1,938 个 JSON 叶节点无意外差异，另排除 154 个 JSON 路径。时间与来源字段排除规则适用。这不构成普遍数值等价证明。尚未确认外部 MuJoCo 库的 sanitizer 插桩覆盖。

![engineering-validation](assets/charts/engineering-validation.svg)

![multiseed-outcomes](assets/charts/multiseed-outcomes.svg)

## 技术栈

![技术栈](assets/brand/08-technology-stack.svg)

| 层级 | 技术 |
|---|---|
| 原生引擎 | C++20 |
| 线性代数 | Eigen 3.4.0 |
| 仿真 | MuJoCo 4.2.0 |
| 构建 | CMake |
| 测试 | doctest 2.5.3 |
| 可视化 | Three.js r160、OrbitControls |

Release 与 Debug ASan/UBSan 复现命令、R4 和 R4-R1 的观测结果、依赖项及限制见 [REPRODUCING.md](REPRODUCING.md)。R5 未执行这些命令。

## 可复现性与证据

数值声明对应经过认证的 R3-A 指标清单及声明到证据映射，并与经过认证的 Phase 5.2-C 报告、实验摘要和三份归档基准记录进行了核对。运行时报告与记录之间的差异已在上文披露。时间和来源排除项仍属于既有对比范围的一部分。R3-D 未开展新的资格验证活动。

## 技术限制与证据

所有实验均来自仿真。没有证据证明实体机器人部署、仿真到现实验证、认证安全、工业认证、硬实时保证或 WCET 结果。72 项多种子结果中有八项为 DEGRADED。自适应控制并非始终优于基线：在报告的 4 N 扰动条件下，其力跟踪均方根误差高于混合控制。离散碰撞检测不能证明连续路径无碰撞。基于估计力的 3 N 任务中止阈值曾被超过，记录峰值为 3.66979 N；该阈值不是实体力上限。历史 MuJoCo 接触初始化警告以及时间和来源排除项仍是资格限制。

证据来源：`docs/MASTER_SPEC.md`、`docs/PHASE_5_2_REPORT.md`、`docs/CONTINUITY_CHECKPOINT.md` 及历史 `results/runs/phase52c-final-20261224-0351/`。实验数据已作为采纳的 v1.0.0 分发内容的独立附件纳入。发布载荷的校验值见 `KINETRA-Profile-B-RC-SHA256SUMS.txt`。

## 作者

**João Felipe de Souza** · KINETRA 机器人与控制工程研究项目。

## 许可

第一方材料采用 Apache-2.0（限作者有权许可的材料），版权所有 João Felipe de Souza，2026。第三方组件适用各自许可与声明。CosmosPro 及其他第三方权利资格事项仍未解决；本说明不构成法律认证。Showcase V3 经带限定的文件级文档审查后接受为采纳的分发内容中的单独附件，详见 [Showcase V3 权利与来源说明](SHOWCASE-V3-RIGHTS.zh-CN.md)。第一方许可不会自动适用于该视频。
