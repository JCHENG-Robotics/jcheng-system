# jcheng-system

**简体中文** | [English](README.md)

JCHENG Robotics 的特权运行时与系统集成点。

> 状态：**实验性** — v0.3.0 候选，主线契约固定为 `jcheng-interfaces` v0.9.0，
> 截至 2026-12-06。M4 只读实机、M5.2 核心运动、M6 离线回放/真实 MoveIt
> plan-only、teleop intake 与仅测试用域 43 仿真桥已在 mock/仿真上验证。固定单元
> PiPER X 路径已有离线域 41 运行时与 HTTP 网关；网关已在 Orin 上以只读方式启动，
> 并在受监督会话中通过系统层带动 follower。2026-12-01 一次受监督的单元次抓取/放置
> 端到端完成（抓取、搬运、坐入打印框、释放），动作均有总线复核；随后一次托盘重试
> 未坐入，记录为失败。之后测得放置槽目标 `(0.19908, 0.00044)` m、yaw
> `0.973°`、框沿高 4.8 mm；它比旧的触摸拟合默认值偏 +6.9 mm x / +14.1 mm y，
> 该夹具必须改用新目标。两者各只有一次试验，不构成重复性或精度声明。另有一轮 10 次
> 搬运悬停，10/10 完成，总线 FK ε p95 0.690 mm（含相机 η 重复性的合计 p95
> 0.72 mm）；一次运动中释放租约改为在实测位姿保持而非快速停止。R38 仅小范围部分
> 解决；PiPER 停止路径已离线修复，实机验证待做。skill-intent intake（v0.5.0
> `SkillIntent` 运行时）、域 42 状态中继与 Cartesian planner/transport MVE
> 客户端已实现并在 mock/本地 Jazzy 测试；均未部署到真实单元。PiPER
> `JOINT_STEP` 执行器已通过 mock 验证，且 2026-12-01 一次受监督的 3.0 s step
> 已在实机完成并总线复核。深度目标 MVE 路径与只读 ROKAE xCore AR5 后端属于
> 离线/只读增量。R3 流式执行器仍为离线/mock：核心、链级
> `SubmitStreamingPlan` 接入（R3e3c）、实测完成证据（R3e3d）与 R3f 新鲜度/RT
> 资格原语已实现，但生产运行时与 `MotionArbiter` 路径未变，也未跑过实机流。
> 2026-12-02 的 SERVO 路径新增有界笛卡尔步进与非阻塞 PiPER 伺服执行器；五次
> 受监督 10 Hz 会话（1 至 6 关节，最高 0.1 rad/s）与一次双视图融合运行完成
> 100/100 设定点，tick 中位 5.0 Hz，稳定在 0.84 mm / 0.16°。该融合运行仅一次，
> 不构成闭环或重复性声明，且生产者平均低于 5 Hz。2026-12-02 的安全加固把租约
> 绑定到安全代次并区分五类停止，安全链拒绝过期或部分冻结的反馈，停止先于运动
> 写入并封闭停止生命周期窗口。复位确认短语默认不再必需，超出 profile 包络的
> 机械臂目标改为夹紧而非拒绝（夹爪限位仍生效）。2026-12-03 对 SERVO 客户端做了
> 加固并重新做实机 10 Hz 运行：退出时释放租约，以有界重试把请求限速在网关
> 20 req/s 上限以下，并且每个设定点对**上一次命令目标**夹紧（默认 2.5°，低于
> 网关 0.05 rad 限值）。修复前一轮完成 61/62 个设定点后在 tick 62 触发
> `STEP_LIMIT`；随后两轮各完成 300/300 个设定点（操作员以 42-68 mm/s 手动移动
> 托盘），位置误差 p95 为 8.7 / 10.7 mm；关闭生产者的第 4 轮 tick p95 为
> 102.2 ms。10 Hz 顶部相机生产者同机运行时 tick p95 为 144-150 ms，即 110 ms
> 门限只在“客户端 + 网关”路径上满足，**同机生产者开启时不满足**。这几轮网关
> 证据写入器没有追加记录，客户端 JSONL 是主要证据。P5 的进程内 20 Hz 循环核心
> 与其可选网关宿主（`servo_stream_target`）已实现并通过 mock 测试（10 项宿主
> 生命周期用例），包含 ROS-free `ServoStream`、进程内设定点 sink 与 arm+lease
> 辅助脚本；尚无 20 Hz 实机运行，P5 验收待做。同日还加入：面向外部 JCR-MMR-002 语料的
> 离线历史经验回归工具（smoke/regression/full，仅 mock）、限速流帧返回终态
> `ABORTED`、抓取 MVE 的操作员夹爪中心偏移（`--target-offset-cell-y`，默认
> 0.0），以及带有 Wave C/D 生态锁的 0.3.0 候选；这些都不改变实机结论。
> 2026-12-04 把关节偏差中止门限从 0.5° 放宽到 0.8°：一次已到达目标的抓取预位
>（最大位置误差 0.01 mm）实测偏差恰为 0.50°，被判 `MOTION_OUTCOME_UNKNOWN`，
> 导致每次抓取在夹爪闭合前中止。0.8° 仍能捕获真实堵转；随后一次 Orin 受监督
> 会话完成 recover（8 s 步）、56.3 mm 闭合行程（门限 56.0-59.5 mm）与
> `COMPLETED` 抬升（仅一次，无独立证据包）。到位容差现为参数
> `settle_tolerance_deg`：`PiperStack` 与网关默认评审值 0.5°，执行器类默认
> 0.8°，受监督会话可用 `JCHENG_PIPER_SETTLE_TOLERANCE_DEG` 覆盖。抓取 MVE
> 新增接触感知的 `--soft-seat` 与 `--home-after-seat`（仅离线：把非 `COMPLETED`
> 的下降步视为接触，不是力矩控制；没有单元测试或实机运行）。2026-12-03/04 新增
> VMR 底盘桥：只读遥测（odom、地图位姿、电池、诊断、激光点）已在 Orin 实机验证，
> 带门控的 twist 执行器已构建但默认禁用，从未启用或下发。2026-12-04 负责人决定：
> 导航与 TF 由移动端（M10 + ICP/SLAM/Nav2）负责，VMR 底盘只作执行器。生态基线为
> Jazzy/Ubuntu 24.04/Python 3.12，`jcheng-mobile` 0.2.0 作为锁定模块接入
>（只发底盘意图；系统租约、deadman、限位与停止锁存仍然决定）。
> D19 执行身份、R5 观测掩码、
> R6 CAN 健康/非阻塞 TX 与 R8 refill 均为离线/mock 原语，未接入运行时。S7
> （状态过期注入）与 S9（运行时发布者检测）尚未在实机验证，停止延迟与物理停止
> 仍未验证，未作出 teleop 硬件或 PiPER X L3 声明。
> 本运行时不是安全认证系统。
> 本文为英文主文档的中文对照；如有歧义，以英文版为准。

## 主线进展（2026-12-07）

主线已在 [configs/contract.yaml](configs/contract.yaml) 中固定 `jcheng-interfaces` v0.9.0（`sha256:e2688e93…`，2026-12-07，[#162](https://github.com/JCHENG-Robotics/jcheng-system/pull/162)）。 RSH 第一代加固已合并，[验收证据](docs/RSH-20261206-G1-REPORT.md)仅覆盖离线验证。

## 主线进展（2026-12-10）

2026-12-06/07 窗口新增三项离线能力，均只经过 mock/单元测试，未运行 DDS、设备、CAN、串口、servo 或实机运动：

- **接触容差探测与分类 `BLOCKED`**（[#156](https://github.com/JCHENG-Robotics/jcheng-system/pull/156)，2026-12-06）：`MotionCommand.contact_tolerant` 与 `PiperTrajectoryExecutor` 的 `contact_max_deg` 窗口（0 表示禁用，经 `PiperStack.build` 与网关节点参数透传）把窗口内被阻挡的小幅探测动作判为 `BLOCKED` 并保持测得位姿，不锁存停止；窗口外或没有测得状态时仍锁存 `UNKNOWN`（fail-closed）。`grasp_mve._soft_seat` 现为插入循环（0.5 mm 步进、接触后回退 1 mm、±2..6 mm 螺旋、5 次接触后 `INSERT_BLOCKED` 且托盘仍夹持）。这是从偏差中止读取的接触感知顺从，不是力矩控制；无实机运行。
- **基于运动端口的 ROS 无关抓取放置作业**（[#156](https://github.com/JCHENG-Robotics/jcheng-system/pull/156)，2026-12-06）：`jcheng_system_core.jobs` 在核心层通过注入端口表达已验证的 `grasp_mve --stage run` 序列（预置、下降、闭合、闭合位移门、探测、抬升、放置悬停、预插入、接触感知插入、释放/回退）。网关提供 planner + arbiter，测试使用 fake；每条命令仍经 arbiter、租约、限幅与停止锁存，模块不新增运动权限，也不接触设备。
- **OCU-E1 故障注入与浸泡**（[#158](https://github.com/JCHENG-Robotics/jcheng-system/pull/158)，2026-12-06）：`jcheng_system_core.faults` 在进程内 `MockStack` 上运行 14 个故障用例（授权、过期状态、重复/乱序输入、延迟、断连、后端错误、非法状态转换、运动冲突、并发启动、取消、急停、重启、异常权限）以及带内存/fd/线程检查的 500 周期浸泡。14/14 用例通过，浸泡完成 520/520，fd 与线程数无增长。报告记录六个既有安全缺口，但未改变其语义。证据：`evidence/20261206_ocu_faults/`。

同窗口还包括 `docs/ocu/E1-FAULT-INJECTION.md`、AR5 文档/证据/URDF 来源注释与执行身份模块的 `JCR-MMR-002` 命名重命名（[#161](https://github.com/JCHENG-Robotics/jcheng-system/pull/161)，仅命名，无行为变化），以及 2026-12-07 说明中已列出的 RSH 第一代加固（[#159](https://github.com/JCHENG-Robotics/jcheng-system/pull/159)）。离线测试为 686 passed（2026-12-10 本地运行）。实机安全、物理停止延迟与所有运动结论仍未验证；RSH 报告本身仍写明其集成检查在合并前完成，且实机安全为**未验证**。

## 主线进展（2026-12-11）

ESS 收尾工作（[#166](https://github.com/JCHENG-Robotics/jcheng-system/pull/166)）
核对生态锁并强化接口豁免（waiver），仅离线执行：未运行 DDS、设备、CAN、串口、
servo 或实机运动。

- **核对陈旧消费者锁定**（`locks/ecosystem.lock.yaml`）：`jcheng-applications`、
  `jcheng-studio` 与 `jcheng-teleop` 现锁定在 0.9 范围的提交上，锁条目声明
  `interfaces >=0.9,<0.10` 并记录 v0.9.0 契约哈希（`sha256:e2688e93…`）。`jcheng-mobile` 保留其真实的
  `>=0.8,<0.9` 固定与 `sha256:bbaf1edc…` 哈希，并通过显式 `interfaces_waiver`
  说明原因、范围、证据、空（未指派）owner、复审条件与 `2027-06-30` 到期条件，
  不再虚标 0.9。
- **强制豁免完整性**（`tools/verify_lock.py`）：被豁免条目必须提供非空的
  reason/scope/evidence/review/expiry 字段、存在的 `owner`（可为 null）、具体的
  `sha256:` 契约哈希与合法版本范围；在强制转换前拒绝 null 字段，并要求模块检出
  的声明哈希/范围与条目一致。`--as-of YYYY-MM-DD` 检查豁免到期，非法日期视为
  错误而非静默跳过。
- **结果**：新增 10 项 lockfile 测试；完整离线套件 696 passed（2026-12-11 本地
  运行）；仓库门禁 OK；`tools/verify_lock.py --root .` 输出 `LOCK OK`。

ESS 特性成熟度矩阵仍为参考性，本次未提升任何特性。实机安全、物理停止延迟与所有
运动结论仍未验证。

## 主线进展（2026-12-16）

HTTP 网关 holder 修复（[#168](https://github.com/JCHENG-Robotics/jcheng-system/pull/168)）
在本地离线测试，该次测试运行未涉及 ROS/DDS、设备、CAN、串口、servo 或实机活动。

- **从租约 id 绑定缺失 holder。** 已发布的 v0.9 `MotionCommand` schema 没有
  `holder` 字段且禁止额外属性，而 `LeaseManager` 要求 holder。
  `POST /v1/motion/validate` 与 `POST /v1/motion/execute` 现会在校验前从
  `lease_id` 推导缺失的 `holder`，与 DDS 运行时节点的 `_bind_holder` 一致。
  显式提供且不匹配的 holder 仍以 `NOT_LEASE_HOLDER` 拒绝，`require_holder`
  保持启用。
- **来源与范围。** 该缺口由 jcheng-studio v0.13 针对已部署 v0.8.0 网关的受监督
  回放预检发现。本次 System 测试运行未涉及 ROS/DDS 或实机；单独的 Studio 集成
  证据见下。实机安全、物理停止延迟与所有运动结论仍未验证。
- **结果。** 回归测试位于 `tests/test_lease_holder.py` 与
  `tests/test_piper_gateway_stack.py`；完整离线套件 **699 passed**（2026-12-16
  本地运行），仓库门禁 OK，`tools/verify_lock.py --root .` 输出 `LOCK OK`。

[Studio #81](https://github.com/JCHENG-Robotics/jcheng-studio/pull/81) 另记录了 12 月 16 日以 System `9011a28` 和 v0.9.0 契约运行的一次 PiPER X 单从臂受监督回放及软件停止。实机证据限于该会话，物理急停、夹爪或负载、UNKNOWN 恢复和生产部署仍待验证。

## 主线进展（2026-12-17）

离线停止测量解析器（[#171](https://github.com/JCHENG-Robotics/jcheng-system/pull/171)），仅离线：
未访问 ROS/DDS、设备、CAN、串口、servo 或实机。新增 `scripts/stop_measurement.py`
作为 E10 草稿辅助工具，将四个事件层——`ui_trigger`、`gateway_accepted`、
`backend_confirmed` 与 `physical_stop`——分开记录，而不是合并成单个时长。每个事件
必须带时间戳与时钟 id；跨时钟时长需要声明的时钟对齐（`base_clock`、`offsets_ms`），
否则该次 trial 以 `clock_unsynchronized` 拒绝。缺少事件、缺少
`instrument_resolution_ms`、负时长、仪器分辨率不足以分辨声明上限、缺少
`post_stop_displacement` 或 `trial_id` 重复的 trial 都会被拒绝。聚合结果按可配置阈值
（默认 100 ms）给出各时长的 max/p95/mean，以及
`pass`/`exceeded`/`inconclusive`/`insufficient_samples` 结论；样本缺失或不足绝不
报告为通过。最终起止事件、样本数与统计量仍需在 E10 前与现场及独立 QA 冻结。测试：
`tests/test_stop_measurement.py`（10 通过），fixtures 位于
`tests/fixtures/stop_measurement/`；完整离线套件 **709 passed**（2026-12-17 本地
运行），仓库门禁 OK，`tools/verify_lock.py --root .` 输出 `LOCK OK`。

该解析器仅为离线工具，**不**主张任何实机或物理停止延迟结论。物理停止延迟、实机
安全与 E10 实机测量仍未验证；2026-12-16 单独授权的 Studio 受监督回放软件停止是
另一项范围受限的会话记录。

## 1. 当前交付

| 包 | 作用 |
|---|---|
| `jcheng_system_core` | 纯 Python Mock 核心：配置、安全状态机、租约、仲裁、Mock 硬件、网关、证据、场景 |
| `jcheng_safety` | 安全诊断 CLI |
| `jcheng_authority` | 租约诊断 CLI |
| `jcheng_motion` | 仲裁器诊断 CLI |
| `jcheng_hardware` | Mock 硬件状态 CLI + 只读总线桥（`readonly.py`） |
| `jcheng_gateway` | Mock HTTP 网关入口 |
| `jcheng_guard` | 发布者白名单诊断 |
| `jcheng_testkit` | S1–S17 场景运行器 |
| `jcheng_telemetry` | 只读遥测缓存、只读网关、预检、证据、短时探针、`jcheng_state_relay`（域 0/41 → 42 的 `RobotState` 原样复制） |
| `jcheng_runtime` | M5.1 ROS 传输：租约/安全/校验服务、`ExecuteMotion` action、停止锁存（Mock） |
| `jcheng_vendor` | M5.2 受监督 ArmPi 硬件运行时（单关节/夹爪、`/servo_controller`、总线复核）；PiPER X CAN 协议、follower 桥、轨迹执行器、HTTP/DDS 网关表面 |
| `jcheng_moveit` | M6 S17 plan-only goal 构建/校验；不执行 MoveIt |
| `jcheng_vmr_bridge` | VMR AMR 底盘：只读遥测 + 可选（`JCHENG_ENABLE_VMR`）门控 twist 执行器，默认禁用；纯 C++ 限幅/deadman 守卫在每次构建中测试 |
| `jcheng_bringup` | `mock_stack` + `readonly` + `motion_mock` + `motion_vendor` launch |

### 1.1 部署镜像与配置

ArmPi Ultra 运行时规格、flatten/publish 脚本与已发布的
`armpi-ultra:flatten-20261125` 镜像（7.1 GB，`linux/arm64`，digest
`sha256:d4e6f3901f1c43e08f4018ff7f7b55dec21b2955dba8b98404a440a1f89df15f`）
位于 [`deploy/armpi-ultra/`](deploy/armpi-ultra/README.md)。flatten 与重建验收见
[`docs/ACCEPTANCE-20261125.md`](deploy/armpi-ultra/docs/ACCEPTANCE-20261125.md)。

固定单元 PiPER X 部署位于 [`deploy/piper-cell/`](deploy/piper-cell/README.md)：
只读 CAN 配置（leader 永不接收命令帧）与独立的手动启动 HTTP 网关单元。网关
不会开机自启；任何运动都需要操作员使能、租约与 `Idempotency-Key`。

双臂 NERO 主机的 CAN 配置位于 [`deploy/nero-cell/`](deploy/nero-cell/README.md)：
按适配器序列号固定接口名，并自动以 1 Mbps 启动。它不发送任何 CAN 帧；本仓库没有
NERO 运动后端。

## 2. 架构

```text
HTTP client
  → jcheng_gateway (token/rate limit)
  → jcheng_system_core.MotionArbiter
      → LeaseManager
      → SafetySupervisor
      → HardwareBridge (mock 或 vendor)
      → EvidenceStore
```

- 只有硬件桥发布命令；运行时不检测外来发布者（S9）。
- 完成判定来自总线读数，不来自命令缓存；总线失败锁存 `UNKNOWN`。
- 契约哈希固定为 interfaces v0.9.0：
  `sha256:e2688e9370382127d5886f3d50bfae37caed244a1eb8ce24cf27e94be44cd74f`。

### 2.1 M4 只读链路

```text
厂商节点（域 0）
  ├─ /controller_manager/joint_states  → truth=commanded
  ├─ /ros_robot_controller/battery
  └─ /ros_robot_controller/bus_servo/get_state（GetBusServoState，只读位置）
        → jcheng_telemetry（域 0）
            → /jcheng/telemetry/state（RobotState）
            → /jcheng/telemetry/safety（SafetyState，只读视图）
            → 127.0.0.1 只读 HTTP 网关（GET only）
```

- 只发布 `RobotState`/`SafetyState`；没有命令发布者。
- 只调用 `GetBusServoState`，只设置 `get_position=1`，舵机 ID 1..6 严格递增。
- 不打开串口/设备；不重启厂商容器；不使能、不租约、不运动。
- M4 遥测运行在域 0；41/42 配置已准备；只读 telemetry 可用
  `jcheng_state_relay` 从 0/41 原样复制到能力域 42（`docs/STATE-RELAY.md`），
  运动域的 0→41 桥接尚未实现。

### 2.2 M5.1 ROS 传输（Mock）

```text
HTTP/CLI client
  → /jcheng/authority/*_lease        （LeaseManager）
  → /jcheng/safety/validate_motion   （SafetySupervisor，纯校验）
  → /jcheng/safety/{arm,disarm,reset,get_state}
  → /jcheng/motion/execute           （ExecuteMotion action）
      → MotionArbiter → MockHardwareBridge
  → /safety_stop (Bool, true)        → STOP_LATCHED
```

- 默认 `DISARMED`；使能需要检查清单与确认短语。
- 运动必须携带有效租约；无租约/过期/抢占/撤销都拒绝。
- `ValidateMotion` 只校验，不执行、不发布命令。
- `/safety_stop=true` 立即锁存并拒绝新命令。
- M5.1 只使用 `MockStack`：没有厂商命令发布者、没有写服务、没有设备访问。
- M5.2 增加 `/servo_controller` 硬件桥；单关节与夹爪已通过核心实机验收。
  夹爪使用定时完成 + 总线证据；手臂保持 ±8 pulse 容差。

### 2.3 固定单元 PiPER X 路径

```text
操作员（SSH 隧道）
  → 127.0.0.1:8768（token、enable_motion、启动即 DISARMED）
  → PiperStack → LeaseManager / SafetySupervisor
  → PiperCanBridge（仅 follower 通道）
  → PiperTrajectoryExecutor → SocketCAN（启动时指定的 can_interface）
```

- leader 通道只是只读示教输入，不向其发送任何命令帧。
- `/v1/motion/execute` 接受 `JOINT_TRAJECTORY` 与 `JOINT_STEP`；
  `/v1/motion/stop` 返回 `request_accepted` / `physical_stop=unverified`。
- `JOINT_STEP` 解析为以实测起点出发、在 `duration_s` 到达单一目标的移动，并
  经过同一个 `HardwareAuthority.validate_arm` 门（契约、租约、armed、实测状态
  新鲜、时长与 0.08 rad 起点窗口；关节包络自 2026-12-02 起只作 clamp 边界，
  不再否决）。`GRIPPER` 仍被拒绝，因为桥从不
  使能 motor 7。0.08 rad 窗口使单步实际受限，即使 profile 允许
  `max_step_rad: 0.35`。
- `jcheng_piper_runtime` 增加域 41 的 `ExecuteMotion` 与 authority/safety 服务
  表面，但仅离线：没有 launch、unit、部署或实机运行，DDS gate 默认拒绝。其
  goal 处理同样接受 `JOINT_TRAJECTORY` 与 `JOINT_STEP`。
- 网关进程位于域 41，不加入能力/厂商运动图；HTTP 仅监听回环。
  `piper_web`/`piper-capture` 是第二个 CAN 写入者，armed 会话前必须停止。

## 3. 依赖

- 运行基线：Ubuntu 24.04 上的 ROS 2 Jazzy（2026-12-02 起）。旧 ArmPi Ultra 的
  Humble 容器已冻结，不再是支持目标。
- Python ≥ 3.12、`pytest`、`PyYAML`。
- Mock 与只读离线路径不需要硬件；vendor 路径需要机器人与单独授权。

## 4. 快速开始

```bash
source /opt/ros/jazzy/setup.bash
colcon build --base-paths ros2_ws/src
source install/setup.bash

# 699 项离线测试（核心、场景、只读、vendor、PiPER mock、SERVO、streaming、jobs、OCU 故障、RSH、lockfile、gateway holder）
python3 -m pytest -q

# ROS 传输测试（需要已构建的 interfaces v0.9.0 与 ROS 环境）：
# 2026-11-30 本地 Jazzy：28 passed / 2 skipped（interfaces v0.5.0）
python3 -m pytest -q tests_ros

# M5.1 Mock 运行时（租约/安全/校验/action；不连接硬件）
ros2 launch jcheng_bringup motion_mock.launch.py root:="$PWD"

# S1–S17（14 pass / 3 skipped）
ros2 run jcheng_testkit jcheng_scenarios --root . \
  --out e2e/reports/m3-mock.json

# 短时只读探针（Mock；不连接机器人）
ros2 run jcheng_telemetry jcheng_readonly_probe \
  --root . --duration-s 3 --interval-s 0.2 \
  --out e2e/reports/m4-readonly.json \
  --evidence e2e/reports/m4-readonly.jsonl

# 把只读 RobotState 原样复制到能力域 42（M3 学习节点消费）
ros2 run jcheng_telemetry jcheng_state_relay --config configs/state_relay.yaml
```

Mock 网关需要 token：

```bash
ros2 run jcheng_gateway jcheng_gateway --port 8766 --token "<secret>"
# 或
ros2 launch jcheng_bringup mock_stack.launch.py token:="<secret>"
```

Mock 网关端点：`/v1/health`、`/v1/contract`、`/v1/state`、`/v1/safety`、
`/v1/leases`、`/v1/motion/validate`、`/v1/motion/execute`、
`/v1/motion/stop`、`/v1/capabilities`、`/v1/events`。
只读网关端点：`/v1/health`、`/v1/contract`、`/v1/state`、`/v1/safety`、
`/v1/battery`、`/v1/topics`、`/v1/cameras`、`/v1/tf`、`/v1/events`。
所有非 GET 方法返回 403；没有 motion/lease/arm/reset 路由。

两个网关还提供只读 WebSocket 流 `/v1/ws/state`（需要 Bearer token）。升级后
服务端先发一个 `hello` 信封，然后以约 10 Hz 发送 `state` 与 `safety` 信封，
格式遵循 `jcheng-interfaces/schemas/ws/jcheng-ws.v1.json`。客户端 ping 会收到
pong；客户端 close 结束流；其他客户端数据被忽略。该流没有租约、运动、事件或
写入路径。

## 5. 安全边界

- 默认 `DISARMED`；使能需要操作员、检查清单与确认短语。
- 状态过期、停止锁存、profile/契约哈希不匹配、无租约、未授权发布者、
  总线失败都会拒绝或锁存。
- 停止是“软件停止”，不是急停。
- PiPER 停止路径在测量位姿保持 0.5 s；厂商 `emergency_stop` 帧只作回退。
  2026-11-29 的急停路径进入 EMERGENCY_STOP/STANDBY，手臂在 j4/j5 下沉约 34°，
  因此非正常 `arm_status` 或意外 `ctrl_mode` 现在锁存 `SAFETY_FAULT`，不再显示
  `DISARMED`。
- 外部物理急停可发送 CAN `0x150=0x01`；host 将 `arm_status=0x01` 标记为
  “supplementary stop (non-certified, not a safety function)”并锁存，绝不自动发送
  `0x150=0x02` 或 `0x471`。手臂可能下沉，恢复为手动流程。
- 当前现场按钮是自己做的直接切 24V 断电（owner 陈述，未验证）：不是 CAN
  `0x150` 路径，没有已知额定值，也未认证。按下会断电，无抱闸的臂可能掉落。
- 厂商上位机“急停”按钮 / `arm_status=0x01` 状态、示教/模式切换、使能/失能
  都是软件/模式停止，不是安全急停；不切动力，也不构成 PL/SIL 声称。
- 平台没有急停/抱闸/独立编码器/自碰撞模型。
- M4 只读链路没有命令发布者、没有写服务、没有串口/设备访问。
- `/controller_manager/joint_states` 只标记 `commanded`，不能作为完成依据。
- 任何实机运动仍需单独、明确的现场授权。

## 6. 验证状态

| 结论 | 状态 | 证据 |
|---|---|---|
| Mock 场景 S1–S17（必选） | 已验证（L2–L3） | 14 pass、3 skipped；`e2e/reports/m3-mock.json` |
| 只读链路不写入 | 已验证（L5） | 30 分钟、1799/1799 `measured`、`writes=0` |
| Mock ROS 租约/安全/action/停止 | 已验证（L2–L3） | 5 项 `tests_ros`；CI `m5-mock` |
| 受监督单关节/夹爪运动 | 已验证，核心（L5） | 505 vs 512 pulse；夹爪 183→645 / 647→183 |
| S13 回放决策 | 已验证（L4） | 21/21；`e2e/` 报告 |
| S17 plan-only 构造 | 已验证（L1） | `test_moveit_plan_only.py` |
| 真实 MoveIt plan-only（S17） | 已验证（L5） | 2026-11-25：`SUCCESS`、8 点轨迹、0 个控制器服务端、无命令 topic |
| skill-intent intake 核心 + 运行时订阅者 | 已验证，mock/仿真（L2） | `tests/test_skill_intake.py`（17）、`tests_ros/test_teleop_runtime.py`（6）；`docs/SKILL-INTAKE.md`；无硬件 |
| 域 42 状态中继（0/41 → 42） | 已验证，本地 Jazzy（L1） | `tests/test_state_relay.py`（6）、`tests_ros/test_state_relay.py`（3）；部署未验证；`docs/STATE-RELAY.md` |
| Cartesian 规划器与单元 transport MVE 客户端 | 已验证，离线（L1–L2） | `tests/test_kinematics.py`（10）、`tests/test_transport.py`（9）；网关往返使用 fake bridge；无实机会话 |
| PiPER HTTP 网关启动（Orin） | 已验证，只读（L5） | 2026-11-29：unit `active`、`/v1/health` 200、`DISARMED`、`/v1/state` 新实测、tx 不变；`deploy/piper-cell/evidence/20261129_gateway_start/` |
| 首个系统层受监督 PiPER 轨迹 | 部分验证（L5） | 2026-11-29：joint2 0→+0.02→0 rad、`COMPLETED`、`bus_verified=true`；单臂单轨迹，无抓放、停止时延、夹爪或 DDS 运行时 |
| R38 小范围标定 | 部分验证（L5） | j2 ±2°、j3 ∓2°、j4 ±2° 1:1 跟随，稳定误差 0.003–0.084°；极限、速度/加速度与夹爪未测 |
| PiPER `JOINT_STEP` 执行器与域 41 goal | 已验证，mock（L1） | `tests/test_piper_executor.py`（14）、`tests_ros/test_piper_runtime.py`（6）；一次真实 3.0 s step 中途中断，实机恢复待完成 |
| PiPER SERVO（有界步进 + 非阻塞执行器） | 已验证，mock（L1）；五次受监督 L5 会话（2026-12-02） | `tests/test_servo.py`、`tests/test_piper_servo.py`；`deploy/piper-cell/evidence/20261202_servo_minimum/` |
| 双视图融合笛卡尔伺服 | 部分验证，一次 L5 运行（2026-12-02） | 100/100 设定点，tick 中位 5.0 Hz，稳定 0.84 mm / 0.16°；生产者 <5 Hz；`deploy/piper-cell/evidence/20261202_servo_fused/` |
| 10 Hz 实机 SERVO（命令夹紧） | 部分验证，一次 L5 会话（2026-12-03） | 两轮各 300/300 设定点，位置误差 p95 8.7 / 10.7 mm；tick p95 同机生产者为 144-150 ms，关闭后 102.2 ms；`deploy/piper-cell/evidence/20261203_servo_10hz/` |
| P5 进程内 20 Hz SERVO 流（核心 + 网关宿主） | 已验证，离线/mock（L1） | `tests/test_servo_stream.py`（9）、`tests/test_piper_servo_host.py`（10）；无 20 Hz 实机运行；`docs/SERVO-STREAMING.md` |
| 历史经验回归工具 | 已验证，离线/mock（L1） | `scripts/historical_regression.py`；`tests/test_historical_regression_fixture.py`；`evidence/20261203_historical_regression/`；不是生产门禁 |
| 抓取 MVE 操作员夹爪中心偏移 | 已验证，离线（L1） | `--target-offset-cell-y` 默认 0.0；`tests/test_grasp_mve.py` |
| VMR 只读遥测 | 已验证，只读（L5，2026-12-03） | Orin 上 topic 正常；两项持续底盘异常；`docs/VMR-BRIDGE.md`；无运动 |
| VMR 门控 twist 执行器与底盘桥 | 已构建，从未启用（L1–L2） | `vmr_twist_guard` x86 与 Orin 各 6/6；4 项 `tests_ros/test_base_bridge.py`；可选 accept-path 探针；无 SDK 运动 |
| 关节偏差中止 0.8° | 一次 Orin 受监督会话（L5，2026-12-04） | recover 8 s、闭合 56.3 mm（门限 56.0-59.5）、抬升 `COMPLETED`；提交 #152；无证据包 |
| 参数化到位容差 | 已验证，离线（L1） | `settle_tolerance_deg` 在 stack/网关；`JCHENG_PIPER_SETTLE_TOLERANCE_DEG` 覆盖；`tests/test_piper_gateway_stack.py`、`tests/test_piper_executor.py` |
| 接触感知软坐入 / 坐入后回位 | 已实现，仅离线；实机未验证 | `deploy/piper-cell/grasp_mve.py --soft-seat/--home-after-seat`；无单元测试或实机运行 |
| 限速流帧返回终态 | 已验证，离线/mock（L1） | `tests/test_stream_rate_limit_terminal.py` |
| PiPER 域 41 运行时与停止路径修复 | 仅离线 | `tests_ros/test_piper_runtime.py`、mock 保持/回退/故障测试；无干净的实机运行 |
| PiPER 补充外部停止（非认证） | 仅离线 | `tests/test_piper_supplementary_stop.py`、`tests/test_piper_gateway_stack.py`、`tests/test_piper_executor.py`；`docs/PIPER-EXECUTOR.md` §6.2；无实机、无认证 |
| S14 底盘、完整 G8 | 未验证 | 未执行 |
| S7 状态过期注入 | 未验证 | 未在实机执行 |
| S9 运行时发布者检测 | 未实现 | `PublisherGuard` 只检查常量，已于 2027-01-01 删除 |

完整报告：[ACCEPTANCE.md](ACCEPTANCE.md)。

## 7. 相关仓库

- [`jcheng-interfaces`](https://github.com/JCHENG-Robotics/jcheng-interfaces) — 契约与哈希。
- [`jcheng-manipulation`](https://github.com/JerichoCheng/jcheng-manipulation) — 冻结的 `v1.0.0` 基线与设计记录。
- [`jcheng-ops`](https://github.com/JCHENG-Robotics/jcheng-ops) — 健康巡检与恢复。
- [`.github`](https://github.com/JCHENG-Robotics/.github) — 生态路线图、变更日志与验收。

## 8. 许可

MIT，见 [LICENSE](LICENSE)。第三方依赖保留各自的许可证，清单见
[LICENSE-REVIEW.md](LICENSE-REVIEW.md)。
