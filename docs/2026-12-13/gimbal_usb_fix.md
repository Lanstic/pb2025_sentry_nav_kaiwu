# 云台 USB 响应打通 + Fix1 验证（2026-12-13 深夜）

## 一、云台不转的根因（已解决 ✓）

**现象**：纯自主导航下云台完全不转，雷达视场固定 → 朝盲区方向规划 → 顶墙。

**排查过程**（逐层排除）：

| 检查 | 结果 |
|---|---|
| 固件 `gimbal_task.c` 的 USB 分支 | ✓ `usb_gimbal_active = usb_gimbal_valid && !remote_override`，遥控器失联时 `remote_override=false`，路径通 |
| 固件 `gimbal_remote_input_active()` | ✓ 遥控器失联时返回 0，不阻塞 |
| 驱动是否订阅 `/cmd_gimbal_joint` | ✓ 订阅了，回调 `cmdGimbalJointCallback` |
| 驱动 TX 调试行 | ✗ **`gy=0.000`**（我下 +34°，驱动却发 0） |
| 驱动回调字段名 | ⚠️ 只认 `gimbal_pitch_joint` / **`gimbal_yaw_joint`** |
| 谁在发 `/cmd_gimbal_joint` | ✗ `use_gimbal_manager:=True` 时，C++ **`gimbal_manager` 节点也在发，且发 0**，把光轴控制器的指令覆盖 |

**根因**：`use_gimbal_manager:=True` 时 `gimbal_manager` 与 `lidar_axis_controller` 同时在
`/cmd_gimbal_joint` 上发布，前者发 0（无目标），后者发目标角 → 驱动回调反复收到 0 →
`gy` 恒为 0 → 云台不动。

**修复**：`use_gimbal_manager:=False`（`start_nav.sh` 里**本来就是** False，是我手工排查时改成了 True 才复现）。

**验证**：
```
指令 +34.6°  →  实测 gimbal_yaw_joint +0.2° → +34.2°（变化 +34.0°）✓✓
驱动 TX: gy=0.603 ✓ 确认发出
```

## 二、固件 Fix1 验证 ✓

`robot_comm_is_control_active()` 改为「底盘指令新鲜 **或** 云台指令新鲜」后，车**静止**时：

```
+X 指令 0.2 m/s  →  位移方向相对底盘 +10.8°   （修复前 +145~163°）
```

即：静止工况下底盘也能稳定进 JETSON 模式，不再在 JETSON/RC 之间翻转。

## 三、闭环测试被场地状态阻塞 ✗

最后一次直行测试：

```
起点 cost = 99  ✗（车还卡在墙边）
无 /plan ✗，status=6 (ABORTED)
```

规划器拒绝是**正确**的——起点本身就是障碍格。需要把车从墙边移开后再测。

## 四、当前固件/上位机状态

| 项 | 状态 |
|---|---|
| 固件 `ad96f5a`（Fix1 + JETSON 放行） | 已烧录 ✓，`verified 85600 bytes` |
| 上位机 `427fbc6`（self-filter + 静态 TF 补链） | 已推送 ✓ |
| `start_nav.sh` | driver `use_gimbal_manager:=False` ✓、光轴 `enabled:=true target_mode:=goal` ✓、手工补 `base_footprint→gimbal_yaw` ✓ |

## 五、下次测试步骤

```bash
# 1) 把车从墙边移到场地中间（雷达视场内无墙更佳）
# 2) 起栈
bash ~/start_nav.sh
# 3) 先确认云台会指（云台应转向目标方向）
# 4) 方向自检
python3 ~/dir_probe.py x pos          # 期望 ≈0°
# 5) 直行贴线
python3 ~/straight_track.py 1.5       # 期望 status=4、绕行比 ≈1.0
# 6) C 模式
python3 ~/straight_track.py 1.5       # relay mode=spin 0.15
```
