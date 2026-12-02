# CAN 健康状态与 TX 策略（R6）

> 状态：system 内部实现 + 注入测试。未在真实 SocketCAN 上验证错误帧过滤或
> 时间戳；本文不声称硬件恢复能力。策略基于 `jcheng_vendor/piper_control.py`
> 当前使用的非阻塞 `CAN_RAW` 发送路径。

## 1. 为什么需要分类

PiPER 之前的发送路径只有“成功 / 抛异常”两种结果：`send()` 抛
`BlockingIOError`、短写、`ENODEV` 都被当作同一种失败。上层无法区分：

- TX 队列暂时满（可重试/可丢帧）；
- 控制器 bus-off（必须停止发送，等内核重启）；
- 设备消失（需要重新打开 socket）；
- 接收队列溢出（帧可能丢失，但发送仍可继续）。

R6 把这些情况显式分类，并给出一条非阻塞的 TX 策略。

## 2. 状态

| 状态 | 含义 | TX 允许 | 回到 READY 的条件 |
|---|---|---|---|
| `ready` | 正常 | 是 | — |
| `degraded` | 可恢复错误：RX 溢出、TX 队列满、短写 | 是 | 收到一帧有效反馈 |
| `bus_off` | 控制器 bus-off | 否 | 内核重启报告 `note_restarted()` |
| `failed` | 致命 errno（ENODEV/ENETDOWN/EBADF/EIO） | 否 | 退避后显式 `reopen()` |

规则：

- `bus_off` 不会自动恢复；只有 `note_restarted()` 才清除。
- 致命错误设置 `needs_reopen=True` 和 `reopen_at = now + 0.25 s`。退避只是
  必要条件；`tx_allowed()` 在 `reopen()` 之前始终为否。
- `degraded` 仍允许 TX，因为 RX 溢出/发送拥塞不等于总线失效；但状态和计数
  会出现在 `snapshot()` 里。
- `tx_allowed()` 不隐式重试、不隐式重开；调用方决定丢帧、退避还是重开。

## 3. 非阻塞 TX

`PiperControlBus.send_frame()`：

1. 先检查 `health.tx_allowed()`；`bus_off`/`failed` 直接拒绝，不触碰 socket。
2. `BlockingIOError`（`EAGAIN`/`EWOULDBLOCK`）→ `TX_WOULD_BLOCK`，立即抛错，
   帧未入队；不在热点路径重试。
3. 致命 errno → `FATAL`，把 socket 标记为需要重开。
4. 短写 → `SHORT_WRITE`，帧不完整。
5. 完整写入 → `TX_OK`，`frames_sent += 1`。

`read_frames()` 每收到一帧有效反馈调用 `note_rx_ok()`，因此 `degraded` 会被
真实反馈清除。

## 4. 恢复流程

```text
fatal errno
  → health.state = failed, needs_reopen = true, reopen_at = now + 0.25 s
  → caller stops sending
  → caller waits until reopen_ready(now)
  → bus.reopen()  (close + new CAN_RAW socket + bind + non-blocking)
  → health.note_reopened() → ready
```

bus-off 的流程不同：保留文件描述符，等内核重启控制器，调用
`health.note_restarted()`；不重新打开 socket。

## 5. 可观测性

`PiperCanBridge.can_health` 返回：

```text
state, tx_allowed, needs_reopen, reopen_backoff_s, last_error,
tx_frames, rx_frames, counts{tx_ok, rx_ok, bus_off, restarted,
rx_overflow, tx_would_block, short_write, fatal, reopened}
```

## 6. 明确不做

- 不自动重试或自动重开：恢复策略由上层决定。
- 不把 `degraded` 当 bus-off；TX 仍允许。
- 不在本轮设置 `CAN_RAW_ERR_FILTER` 或 `SO_TIMESTAMPNS`。当前接收时间仍是
  用户态时间；错误帧过滤与内核时间戳是后续硬件验证项。
- 不声称已在真实 PiPER 上注入过 BUSOFF/overflow；测试使用注入的 socket
  错误与状态事件。
