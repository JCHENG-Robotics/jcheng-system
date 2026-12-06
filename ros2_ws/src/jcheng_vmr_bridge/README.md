# jcheng_vmr_bridge

VMR AMR 底盘桥，属于系统/硬件层。包含两个节点：

| 节点 | 作用 | 运动 API |
|---|---|---|
| `vmr_telemetry` | 只读遥测：odom、map 位姿、电池、异常/定位诊断、激光点云、`map->odom->base_link` TF | **无** |
| `vmr_base_executor` | 消费系统已门禁的 `/jcheng/base/exec`（`TwistStamped`），调用 `VMR_setRobotTwist` | 有，**默认 `enabled=false`** |

## 边界与默认值

- `vmr_base_executor` 不校验租约；租约、deadman、限幅和停止锁存由
  `jcheng_base`/`HardwareAuthority` 负责。执行器只做最后一公里：
  - 非有限值、超限（`max_linear_mps`/`max_angular_rps`）、错误 `frame_id`
    一律拒绝并立即发零 + 关闭速度会话；
  - `deadman_ms`（默认 300 ms）内没有新命令 → 零速度 + 关闭速度会话；
  - 退出 → 零速度 + 关闭；
  - `enabled=false` 时只做 `VMR_init`，不改速度因子、不发 twist。
- 首次接受命令时才调用 `VMR_setSpeedFactor(0.2)` 与
  `VMR_enableSdkCtrlSpeed(true)`；停止时先发零再 `enableSdkCtrlSpeed(false)`。
- 纯 C++ 的 `vmr_twist_guard` 限幅/死区逻辑始终编译并有 gtest，CI 不需要
  厂商 SDK。

## 构建

CI / x86（只构建 guard 和测试）：

```bash
colcon build --packages-select jcheng_vmr_bridge
```

机器人（ARM + 厂商 SDK）：

```bash
colcon build --packages-select jcheng_vmr_bridge \
  --cmake-args -DJCHENG_ENABLE_VMR=ON \
               -DVMR_SDK_ROOT=$HOME/ckw/src/vendor/vmr_sdk
```

## 运行（ROS domain 42）

```bash
# 只读遥测
ros2 launch jcheng_vmr_bridge vmr_telemetry.launch.py

# 运动执行器：默认禁用；操作员显式启用才可能动
ros2 launch jcheng_vmr_bridge vmr_base.launch.py enabled:=true
```

话题：

- `/jcheng/chassis/odom`、`/jcheng/chassis/pose`、`/jcheng/chassis/battery`
- `/jcheng/chassis/diagnostics`（含 `vmr_clock` 的 SDK 时间戳偏移）
- `/jcheng/chassis/points`
- 输入：`/jcheng/base/exec`（`geometry_msgs/TwistStamped`）

## 已知限制（2026-12-03 现场）

- SDK 只提供 arm64 的 20.04/22.04 库，24.04 使用 22.04 库；
- 底盘 SDK 时间戳比主机慢约 39 s，遥测按接收时间打戳；
- 底盘激光回调是处理后的点云（30–230 点/帧），不是 360° `LaserScan`；
- 底盘仍有 `module=2 code=2`、`module=83 code=3` 两条持续异常；
- 任何实机运动都需要单独的操作员授权、急停在手和空旷场地。
