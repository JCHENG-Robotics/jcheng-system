# Refill 身份与替换语义（R8a）

> 状态：system 内部纯 Python 实现 + mock。`jcheng-interfaces` 尚未增加 C5 字段；
> 本文定义的是 R8 的本地语义，先证明再提升契约。

## 1. 解决的问题

策略输出的 chunk 必须能回答：

- 它基于哪一次观察（`observation_id`）？
- 它是哪一次策略事件（`event_generation`）？
- 这个观察还有效多久（`horizon_ms`）？
- 新 chunk 是追加，还是替换尚未执行的未来段（`continuous_refill`）？

没有这些字段时，迟到/串代的 chunk 会被当成新命令执行；ACK 也只能复述请求，
无法对账“实际接受了多少步”。

## 2. RefillChunk

```text
observation_id     string   同一次观察的多个 chunk 共享
event_generation   uint64   新观察递增；旧代际拒绝
observation_stamp  float    robot/策略时间轴上的观察时间
horizon_ms         uint64   从 observation_stamp 起算的有效期
steps              uint32   本 chunk 的步数
step_interval_s    float    步间隔
continuous_refill  bool     true = 只替换未来段
```

规则：

- `observation_id` 为空、`steps` 不在 1..1000、`horizon_ms<=0`、非有限时间戳
  一律构造失败。
- 同一 generation 只能对应一个 observation_id；新 generation 必须对应新的
  observation_id，否则 `REFILL_OBSERVATION_MISMATCH`。
- `now > observation_stamp + horizon_ms` → `REFILL_HORIZON_EXPIRED`，不 clamp。
- 超过 `max_horizon_ms` / `max_steps_per_chunk` → 显式拒绝。

## 3. 接受/替换/拒绝

`RefillState.on_chunk()` 返回 `RefillDecision`：

| action | 条件 | accepted_steps | replaced_steps |
|---|---|---|---|
| `accept` | 没有活动 chunk，或旧 chunk 已消费完 | 新 chunk 的 steps | 0 |
| `replace_future` | 有活动 chunk 且 `continuous_refill=true` | 新 chunk 的 steps | 旧 chunk 尚未消费的步数 |
| `reject` | 旧代际、观察不匹配、horizon 过期、停止/终态、活动 chunk 且非连续 | 0 | 0 |

- `replace_future` 不打断当前已消费段；只替换尚未执行的部分。
- `note_consumed(steps)` 推进游标；消费完后，下一个非连续 chunk 可以作为新
  chunk 接受。
- `terminal`/`stopping` 必须由调用方显式传入，避免忘记停止语义。

## 4. ACK

`RefillDecision` 的 `accepted_steps` 是**系统实际接受的步数**，不是请求复述；
`replaced_steps` 是被丢弃的未来步数。完整执行对账（实际执行到第几步）仍由
streaming executor 的 `applied_segment`/terminal 报告提供，R8d 再合并。

## 5. 集成边界

- 本模块不执行步、不写终态、不持有租约、不接触 executor。
- 调用方仍是现有 `SkillIntake`/`StreamingSession`/arbiter 路径。
- 尚未接入运行时；R8a 先作为纯状态机冻结语义。
- C5 契约（`SkillIntent` 增量字段或新 `ActionChunkRequest`）要等 learning
  侧 mock（R8b）与 loopback（R8d）证明后再提。

## 6. 明确不做

- 不在 system 内跑策略推理。
- 不新增第二个运动起源。
- 不把 refill 当作绕过 HOLD/租约/终态的通道。
- 不在没有第二个消费者时修改 L1 契约。

## 7. R8d loopback

`tests/test_refill_loopback.py` drives this state machine with the dict shape
emitted by `jcheng_learning.refill.RefillEnvelope.to_dict()` and returns the
decision dict consumed by the learning `RefillAck`. It covers a first chunk, a
continuous replace of the unconsumed future, a blocked new observation, horizon
expiry, a stopping session, and a new chunk after the previous one is consumed.
No cross-repository import is used.
