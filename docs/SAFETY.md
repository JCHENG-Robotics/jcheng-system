# 安全不变量（M3/M4 实现）

> 这些不是建议，是后续实现与验收的门槛。M3 已在 Mock 核心中实现并由
> S1–S16 验证；M4 增加了只读真实接入，**仍不发送任何运动命令**。

## 1. 唯一入口

- 实机运动只通过 `ExecuteMotion`；M3 中对应 `MotionArbiter.execute`。
- 能力模块只提交意图，不发布厂商话题、不打开串口、不加入硬件域。
- MoveIt 只规划；M3 没有 MoveIt 传输。

## 2. 控制权

- 每次执行需要有效租约；作用域 `arm|gripper|base|full`。
- 租约 TTL、优先级、抢占、撤销可审计；S3/S4/S5 覆盖。
- 进程重启/配置变化/安全锁存/总线未知：租约立即失效。
- `UNKNOWN` 后不得自动重试运动；S12 覆盖。
- **Generation 绑定（R4）**：system 签发的每个租约绑定签发时的
  `SafetyState.safety_generation`（初始为 1）。latch、reset、disarm 都会递增
  generation；旧 generation 的租约立即失效，后续运动以
  `LEASE_GENERATION_STALE` 拒绝。reset 不会复活旧租约，必须重新 acquire。
- 兼容：`ControlLease.generation=0` 表示“未启用 generation”，仅用于一个
  minor 的旧生产者；system 自己签发的租约总是 `>=1`。混用旧租约与新
  generation 时 fail-closed。
- 停止后重新 acquire 同优先级租约不会被已失效的旧租约阻塞；stale 租约在
  acquire/check 时被清除并记录为 `lease_generation_stale` 事件。

## 3. 安全校验（M3 已实现）

- 状态新鲜度 0.5 s、关节齐全、有限。
- 轨迹时间递增、时长/点数、速度/加速度。
- 起点 0.08 rad；单步/pose 步长。
- 工作空间、桌面间隙（POSE）。
- 契约/profile 哈希；租约。
- 校验不能被调用方放宽；包络策略只能由 owner 决定。2026-12-02：profile
  关节包络不再是否决项（越界目标/路径不再报 `JOINT_LIMIT`），执行器把
  step/servo 目标和实测起点 clamp 到限位后下发；2027-01-01 起 PiPER 轨迹点同样 clamp。

## 4. 真值与完成

- Mock 总线读数是完成判定的唯一依据。
- `/joint_states`/缓存语义在真实系统中标 `commanded`；M3 使用 `truth=measured`。
- `COMPLETED` 必须有总线确认（底盘 `open_loop` 除外）。
- 读失败/超时：`UNKNOWN` 锁存。
- **到位容差（settle tolerance）是参数，不是常量。**
  `PiperStack.build()` 与网关用 `settle_tolerance_deg`（评审默认 **0.5°**，
  非正值直接拒绝）构建执行器；`PiperTrajectoryExecutor` 类默认 **0.8°**，
  受监督会话可用 `JCHENG_PIPER_SETTLE_TOLERANCE_DEG` 覆盖。它判定的是「关节
  是否到达指令」，不是碰撞检测。
  证据（2026-12-02/04，PiPER X）：0.5° 在 j5 慢速段误报 1.17°、扫描给 1.00°；
  会话本地 0.8° 仍在一次下降里以 **0.84°（TCP 仅差 0.28 mm）**判 `UNKNOWN`。
  因此现场放宽容差必须带自己的实测证据；网关默认值保持 0.5 不变。

## 5. 停止

### 5.1 五类停止术语

所有 API、文档与 UI 只使用下表术语。`SafetyState.stop_kind` 携带同一分类
（`NONE/HOLD/CANCEL/CONTROLLED/PROTECTIVE/EMERGENCY`，wire 值为 0..5）。

| 术语 | 含义 | 锁存 | 典型来源 | 恢复方式 |
|---|---|---|---|---|
| **HOLD** | 保持当前位置、可恢复的暂停 | 否 | 流式会话 hold、操作员暂停 | 重新下发的 plan（新 epoch） |
| **CANCEL** | 取消当前计划/意图，不锁存整机 | 否 | 应用取消、`action_cancel` | 新 plan |
| **CONTROLLED** | 受控停止：软件停止或租约丢失 | 是（软件停止路径） | `stop()`、租约 revoke/expiry/generation stale | reset + 重新 acquire + re-arm |
| **PROTECTIVE** | 保护性停止：安全条件不满足 | 是 | 状态过期、心跳丢失、限位/校验失败、总线故障、`UNKNOWN` | reset + 重新 acquire + re-arm |
| **EMERGENCY** | 急停：硬件急停输入 | 是 | 外部急停/安全回路（预留） | 物理复位 + reset + re-arm |

规则：

- `stop_latched` 与 `stop_kind` 独立：HOLD/CANCEL 不锁存，但会更新
  `stop_kind` 供观察；PROTECTIVE/EMERGENCY 必须锁存。
- 软件停止是 **CONTROLLED**，不是急停；UI/文档不得把软件停止写成“急停”。
- EMERGENCY 只能显式来源；系统不得从普通错误码推断急停。
- 停止中止在飞动作；底盘归零、机械臂保持。
- 停止需要操作员认证，但不需要租约。
- 流式会话：lease/generation 失效先发 HOLD，等 C++ `HoldApplied(epoch)` 确认
  后才写 ABORTED；未确认则按 `MOTION_OUTCOME_UNKNOWN` 锁存，不得当作已停。
- 停止/锁存期间拒绝新运动；reset 后必须重新 acquire 租约（generation 已递增）。
- reset 默认不要求确认短语（owner 2026-12-02）；设置
  `SafetyLimits.require_reset_confirm_phrase: true` 可恢复该门禁。arm 仍要求
  确认短语与检查清单。

## 6. 禁止的写路径

- 原始总线 `set_position`。
- `SetBusServoState`（ID/offset/限位/力矩/EEPROM）。
- 直接 `/arm_controller/follow_joint_trajectory`/`/move_action` 执行。
- `/grasp`、手柄、`/cmd_vel` 等厂商直发路径。
- 任何绕过 `jcheng_motion`/`jcheng_safety` 的调试端点。

## 7. 残余风险

- 无急停、抱闸、独立编码器、力矩传感、自碰撞模型。
- 厂商启动检查会移动机械臂；M4 不自动重启厂商容器。
- 底盘开环、无里程计；任何底盘运动使桌面标定失效（S14 标注）。
- 软件层不能替代断电/物理隔离。

## 8. M4 只读不变量

- 只发布 `/jcheng/telemetry/state` 与 `/jcheng/telemetry/safety`；没有命令发布者。
- 只调用 `GetBusServoState`，只设置 `get_position=1`；舵机 ID 1..6 严格递增；
  不读 offset/EEPROM/力矩，不写任何寄存器。
- 不打开 `/dev/tty*`、不导入 `serial`、不访问串口设备。
- `/controller_manager/joint_states` 只标记 `commanded`；只有新的总线样本标记
  `measured`，且 `verification=bus`。
- 只读网关只有 GET；非 GET 在任何路由前返回 403；没有 motion/lease/arm/reset 路由。
- 只读安全视图只会是 `DISARMED` 或 `STOP_LATCHED`，不是控制权威；不使能、不租约。
- M4 运行在域 0；域 41/42 配置已准备，但不能把运动节点放进域 0。

## 9. M5.1 ROS 传输不变量

- 唯一运动入口是 `/jcheng/motion/execute`（`ExecuteMotion` action）。
- `ValidateMotion` 只校验，不执行、不发布命令。
- 所有执行必须携带有效租约；无租约/过期/抢占/撤销拒绝。
- `/safety_stop=true` 立即 `STOP_LATCHED`，新校验/运动被拒。
- 使能需要检查清单与确认短语；默认 `DISARMED`。
- M5.1 只使用 `MockStack`：不导入厂商命令消息、不发布 `/servo_controller`、
  不打开设备。M5.2 才允许受审查的 `/servo_controller` 硬件桥。
- M5.1 的 action 成功必须来自 Mock 总线确认；不得把命令缓存当实测。

## 10. M3 验证

| 场景 | 结果 |
|---|---|
| S5 租约过期中止 | pass |
| S6 停止锁存/复位 | pass |
| S7 状态过期 | pass |
| S8 限位/工作空间/桌面 | pass |
| S9 未授权发布者 | skipped（未实现运行时检测） |
| S12 总线读失败/UNKNOWN | pass |
| S14 底盘脉冲/标定失效 | pass |
| S16 profile 哈希 | pass |

## 11. RSH Generation-1 加固（2026-12-06）

RSH-20261206-G1 在离线范围内收紧了以下不变量，证据见
[`RSH-20261206-G1-REPORT.md`](RSH-20261206-G1-REPORT.md)：

- **reset 失败关闭**：任何锁存复位都需要正向总线健康确认；`None`/未知/失败
  一律拒绝（RSH-INV-001）。
- **measured-state 信任边界**：客户端不能再通过
  `require_measured_state=false` 跳过实测校验；除底盘开环脉冲外一律要求
  `truth=measured`（RSH-INV-002）。
- **DDS 授权**：厂商 DDS 节点除环境门禁外，必须显式 `enable_motion:=true`
  （RSH-INV-013）。
- **shutdown**：网关关闭会停止在飞运动并撤销授权；停止失败报 `FAILED`，
  不得报为安全停止（RSH-INV-004/012）。
- **硬件安全反馈**：新增离线接口 `safety_feedback`，未知/过期/断开反馈禁止
  运动；真实安全链仍 **NOT VERIFIED**（RSH-INV-005）。
- **持久幂等**：`durable_ledger` 跨重启记录命令身份，不确定结果标记
  `OUTCOME_UNKNOWN` 并拒绝盲目重发（RSH-INV-006/014）。

新增回归入口：`tests/test_rsh0*.py`、`tests/test_rsh_safety_regression.py`、
`scripts/rsh_safety_regression.py`。以上均为离线证据，**不构成真机安全证明**。
