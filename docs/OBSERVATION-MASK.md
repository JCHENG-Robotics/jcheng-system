# 观察掩码（R5 mock）

> 状态：system 内部纯 Python 实现 + C3 提案。`jcheng-interfaces` 尚未增加字段；
> 本文描述的是 R7 双臂前置所需的 mock 语义。

## 1. 要解决的问题

“看到了”与“被允许对这些域动作”是两件事：

- 一条链可能有新鲜测量，但当前租约不允许对它动作；
- 另一条链可能在租约范围内，但没有有效测量；
- 任务可能只要求部分链完整，而整机观察并不完整。

把三者压成一个 `complete` 布尔会导致 UI 或策略层把“观察完整”误当“可以运动”。
R5 用四个字段把它们分开。

## 2. 字段与语义

`ObservationMask`：

| 字段 | 含义 |
|---|---|
| `available_chains` | 本快照中有有效测量的链 |
| `required_chains` | 本任务要求完整的链 |
| `authorized_action_chains` | 当前租约允许、且**同时有测量**的链 |
| `complete` | `required_chains ⊆ available_chains` |
| `missing_chains` | required 但不可用 |
| `unauthorized_chains` | 可用但租约不允许动作 |
| `blocked_action_chains` | 租约允许但当前没有测量 |

规则：

- `complete` 只表示“要求的观察都到了”，**不表示**授权。授权由租约
  scope/chain_id 决定，且 `authorized_action_chains` 必须是
  `available_chains` 的子集。
- 租约允许但未观察到的链进入 `blocked_action_chains`，不会出现在
  `authorized_action_chains`；调用方据此区分“不允许”和“没看到”。
- `gripper`/`base` scope 不产生 arm 链授权（它们是独立车道）。
- 未知链、重复链、未知 scope 一律抛错，不静默忽略。
- `available_chains` 缺省为 profile 的全部链，这是 **mock 假设**；真实适配器
  必须传入本帧实际有新鲜测量的链。

## 3. 与 profile 的关系

- v2 profile：链 id 来自 `chains[].id`（例如 AR5 的 `left`/`right`）。
- v1 profile：没有 `chains` 块，使用关节的 `chain` 字段（默认 `arm`）。
- `full` 租约授权 profile 的全部链；`arm` + `chain_id` 只授权该链；
  `arm` 无 chain_id 授权全部 arm 链。

## 4. 使用

```python
from jcheng_system_core.observation_mask import build_observation_mask

mask = build_observation_mask(
    profile,
    available_chains=("left",),          # 本帧实测有效的链
    required_chains=("left", "right"),   # 任务要求
    lease_scope="arm",
    lease_chain_id="left",
)
assert mask.complete is False            # 缺 right
assert mask.authorized_action_chains == ("left",)
```

轮式/底盘动作不走这个掩码；它只覆盖 arm 链。

## 5. C3 契约提案

未来若进入 `jcheng-interfaces`，建议在 `RobotState` 增量增加：

```text
string[] available_chains
string[] required_chains
string[] authorized_action_chains
bool complete
```

兼容规则：字段可选，旧消费者缺省视为“全部可用、complete=true、授权不变”；
`complete` 与 `authorized_action_chains` 的语义必须与本文一致。**触发条件**：
R7 双臂或第二个独立消费者；当前仅 system 内部 mock。

## 6. 明确不做

- 不把 `complete` 当运动授权。
- 不用 `available_chains` 推断租约或安全状态。
- 不在没有第二消费者时修改 L1 契约。
- 不把 gripper/base 车道塞进 arm 链掩码。
