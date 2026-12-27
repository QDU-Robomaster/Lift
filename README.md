# Lift

底盘抬升机构控制模块，管理一至两个前轴电机和一个后轴电机。模块通过 `CMD`、统一
`Motor` 接口、姿态 Topic 与 `EventBinder` 接入；不要求新增 CMD 命令或 Topic。

Chassis lift controller for one or two front motors and one rear motor. It uses the `CMD` and
`Motor` interfaces, chassis attitude Topics and `EventBinder`; no new CMD command or Topic
is required.

## MC02 双板接入 / MC02 integration

MC02 通过 `ControlBridgeReceiver` 调用 `TryRequest()`。同一槽位有未处理的请求时，
桥接模块在后续快照重试，放松请求优先。返回成功只表示入队，故障期间的事件仍会丢弃。
当前双板配置从 C 板接收模式和动作，两台前轴均需有效反馈。下文的单前轴拨杆示例
仅适用于 C 板独立测试配置。

MC02 receives modes and actions through `ControlBridgeReceiver`. `TryRequest()` lets the
bridge retry busy slots, with relax taking priority. Success confirms queue acceptance.
Fault handling can still discard queued events. Both front motors must report valid
feedback. The standalone C-board switch examples below apply only to the bench setup.

## MC02 上台阶试验 / MC02 step climb

双前爪版本在 `Lift::Param` 末尾增加 `climb`。使用 XRobot 显式配置时可填
`climb: '{.enabled = false}'`。双板协议使用 `EventId::LIFT_START_CLIMB` 经
`ControlBridgeReceiver` 调用 `lift.TryRequest(LiftEvent::START_CLIMB)`；C 板当前把
DR16 左下档绑定到该动作。先拨左中启用调平，再拨左下，拨回左中取消并恢复调平。仅允许在操作手模式、底盘独立或跟随、后腿调平模式、
反馈有效且纵向摇杆回中时启动。启动事件在其他抬升模式/预设请求尚未处理时会被
拒绝并由桥接重试，避免与模式切换同周期被丢弃。

两个本地 Topic 使用 `ChassisMotion.hpp` 定义的消息，无需跨模块回调。
麦轮发布 `chassis_feedback`，四轮电机力矩和角速度均以车头方向为正。
启用后 Lift 订阅这份反馈和原有的 `chassis_cmd`，周期发布 `chassis_auto_cmd`。
`active` 为真时 `vy` 表示沿车头的目标速度（m/s），退出后持续发布释放状态。
超过 30 ms 未更新时撤销自动推进。未安装底盘消息头的独立抬升工程禁用该功能。

- `DEPLOY` 沿车头前进，双前爪部署，后腿继续调平。
- `ADVANCE` 两爪到位后，分别计算后驱动力矩最近 10 帧均值（500 Hz 时约 20 ms）。两侧均值均为正且各自较
  100 ms 前的滚动均值上升至少 `torque_rise`，连续 30 ms 才收腿。任一前爪离开到位范围后重新采样。
  这是触阶估计，打滑可能漏判。与后抬升丝杆的受阻判据独立。
- `RETRACT` 只发一次前后收起，维持前进。丝杆受阻保持，等待接管。
- 全程接受操作手同向纵向输入。连续超出 `y_deadband` 100 ms 恢复手动底盘和后腿
  自动调平，保留当前前爪预设。时间取自 MC02 接收的 CMD，无法区分 C 板重复转发的
  同一遥控样本。超时或反馈失效取消自动推进，收腿中断时有有效反馈则保持丝杆位置。
  放松、失控和前爪故障保留原有优先级。

调试观察 `climb_.phase_`、`drive_`、`climb_.left_base_`、
`climb_.right_base_` 和 `back_blocked_`。关闭功能时直接采集底盘
`motor_feedback_[1].torque`、`-motor_feedback_[2].torque` 标定力矩增量。

The MC02 configuration enables the start event on DR16 left down after left middle. Lift reads `chassis_feedback`
and `chassis_cmd` and publishes `chassis_auto_cmd` with a 30 ms timeout. With valid feedback and
centered operator Y, the chassis drives straight during deployment, leveling and
retraction. A sustained rise on both rear drive motors triggers retraction. Holding
operator Y outside the deadband for 100 ms restores manual drive and leveling.
Calibrate speed and torque rise on the vehicle before enabling the feature.

## 已实现功能 / Implemented Behavior

- `RELAX` 清除动作并复位 PID。正常放松时，每周期对每台电机调用一次 `Relax()`。
- `FRONT_ONLY` 允许前轴展开和收回，后轴持续零电流，忽略后轴动作请求。
- `AUTOBALANCE` 在前轴控制基础上增加后轴 pitch 调平，保留 ±1° 线性死区。
  两个活动模式之间切换时保留前轴请求。后轴反馈无效或调平时姿态超过 50 ms
  未更新，退回 `FRONT_ONLY`，需要重新请求调平。
- 后轴 `REAR_DEPLOY` 使用带符号的 `back_deploy_omega`（输出轴 rad/s），`REAR_RETRACT`
  取相反数。自动调平使用其绝对值限速。代码不使用后轴
  绝对位置或机械零点判断端点是否到达。
- 后轴受阻检测要求速度、扭矩阈值均为正。同方向的请求速度幅值超过速度阈值、实测
  输出轴速度幅值低于该阈值、电机扭矩幅值超过扭矩阈值，连续 50 ms 后锁存方向和
  当前位置。换向或任一条件不满足时清空计时。受阻不能证明到达了机械端点。
- 调平受阻后继续计算姿态环。请求同向或幅值未超过速度阈值时保持位置。反向请求
  超过速度阈值时，当拍解除保持并恢复调平。手动伸腿和收腿受阻后等待新指令。
- 调试时对比 `requested_back_omega_`（原始运动请求）和 `target_back_omega_`（速度环
  实际目标）。`back_blocked_` 为真时，`back_direction_` 记录受阻方向。
- 再次请求 `AUTOBALANCE` 或后轴端点动作会清除受阻状态并重试；`CMD` 上线与失控事件
  都会请求 `RELAX`。

- `RELAX` clears actions and resets the PIDs. Normally each motor receives one relax command per tick.
- `FRONT_ONLY` allows front presets and keeps rear current at zero, ignoring rear requests.
- `AUTOBALANCE` adds rear leveling with a ±1° pitch deadband. Switching active modes
  preserves the front preset. Invalid rear feedback or pitch older than 50 ms during
  leveling returns the controller to `FRONT_ONLY`. Resume with a new leveling request.
- `REAR_DEPLOY` uses the signed output speed `back_deploy_omega` in rad/s. `REAR_RETRACT`
  uses the opposite sign. Leveling uses the magnitude as its speed limit. The controller
  does not use rear absolute position or a mechanical zero to
  determine whether an endpoint has been reached.
- Both thresholds must be positive. Hold the current position after 50 ms of continuous
  demand in one direction above the speed threshold, measured speed below it and motor
  torque above its threshold. Comparisons use magnitudes. Reversal or a break in any
  condition resets the timer. A blockage cannot confirm arrival at a mechanical stop.
- Leveling keeps computing pitch demand while holding. Only an opposite request above
  the speed threshold releases the hold automatically. Manual endpoints wait for a command.
- Compare `requested_back_omega_` with the speed loop target `target_back_omega_`.
  While `back_blocked_` is true, `back_direction_` identifies the blocked direction.
- A new `AUTOBALANCE` or rear endpoint request clears the blocked state and retries. Both
  `CMD` link-start and link-loss events request `RELAX`.

## 前轴故障恢复 / Front Motor Recovery

- 前轴反馈无效、故障码大于 1、运行中失能、使能等待达到 50 ms 或控制周期达到
  50 ms 时，前后轴一起进入 `RELAX`，取消原动作。`front_state_` 进入 `RECOVERING`。
- 对反馈有效且状态大于 1 的达妙电机自动清错，间隔至少 100 ms。清错帧替代当拍
  的失能帧；`0x04` 等传感器/编码器故障清错未必有效，仍需排查处理。所有在用前轴
  均反馈 `state == 0` 后回到
  `IDLE`。故障期间及确认恢复当拍的请求全部丢弃。
- 在 `hero_lift_test.yaml` 下，恢复后左拨杆从上拨到中位选择仅前轴，右拨杆从中位
  拨上展开、拨下收回。左下会启动后轴调平。前轴收到新动作后才请求使能
  （`ENABLING`），全部在用前轴均反馈 1 后才进入 `RUNNING` 并输出力矩。

- Invalid front feedback, a state above 1, unexpected disable, a 50 ms enable timeout,
  or a control gap of 50 ms cancels both axes and enters `RELAX` and `RECOVERING`.
- A valid DM fault state (above 1) permits a clear command in place of disable at most
  once per 100 ms. Clearing may not resolve sensor/encoder faults such as `0x04`; investigate
  those separately. All connected front motors must
  report disabled (0) to enter `IDLE`. Requests through that tick are discarded.
- With the bench configuration, move the left switch from top to middle for front
  only, then move the right switch from middle to top to deploy or bottom to retract.
  Left bottom starts rear leveling. A new front request starts enabling. Torque
  control starts only when all connected front motors report enabled (1).

## 已知未完成项 / Known Limitations

- PID 的 `out_limit` 为零表示不限幅。前轴位置环限制目标角速度，速度环限制力矩。
  后轴速度环输出为归一化电流。模块不限制输出变化率，需按机构设置并实测。
- DM4340 首帧前或连续 50 ms 未取到新帧时，驱动返回 `NO_RESPONSE`。此时
  `front_left_feedback_.state` 可能仍是上次的值，调试时同时看 `front_left_valid_`。
- 后轴没有绝对端点判据。受阻阈值任一为零会关闭检测，持续调平可能一直顶住限位。
- 订阅了 `gyro_topic_name`，当前控制律只使用姿态中的 pitch。

- A zero PID output limit disables clamping. Front loops limit speed and torque,
  respectively. Rear speed control outputs normalized current. There is no slew limiter.
- DM4340 reports `NO_RESPONSE` before the first frame or after 50 ms without a new frame.
  Check `front_left_valid_` alongside the cached `front_left_feedback_.state`.
- Rear motion has no absolute end-stop detection. Either zero threshold disables blockage
  detection. Leveling can keep driving into a stop.
- The gyro topic is subscribed but the controller uses only pitch from the attitude topic.

## 事件与线程 / Events and Thread

`GetEvent()` 提供以下事件，供 `EventBinder` 绑定遥控器或键盘输入：

`GetEvent()` exposes these events for controller or keyboard bindings through `EventBinder`:

| 事件 / Event | 行为 / Behavior |
| --- | --- |
| `SET_MODE_RELAX` | 放松全部电机 / Relax all motors |
| `SET_MODE_FRONT_ONLY` | 仅前轴，后轴零电流 / Front only, rear current off |
| `SET_MODE_AUTOBALANCE` | 启用或重试后轴调平 / Enable or retry rear leveling |
| `FRONT_DEPLOY` | 左右前轴分别到下拨预设 / Move each front axis to its deploy preset |
| `FRONT_RETRACT` | 左右前轴分别到收起预设 / Move each front axis to its retract preset |
| `REAR_DEPLOY` | 后轴向配置的下拨方向运动 / Move rear axis in deploy direction |
| `REAR_RETRACT` | 后轴向配置的收起方向运动 / Move rear axis in retract direction |

事件回调只缓存请求，控制线程每 2 ms 读取反馈、处理请求并执行控制。
同一轴保留最新请求；`RELAX` 优先；同周期后轴端点请求优先于调平请求。

Callbacks only cache requests. Every 2 ms, the control thread updates feedback, processes
requests and runs the controllers. The latest request is kept per
axis; `RELAX` has priority, and a rear endpoint request overrides leveling in the same
cycle.

```text
姿态 Topic + 电机反馈 / attitude Topic + motor feedback
       ↓
Update → ProcessEvents → Control
                           └─ ControlBack → Motion request → CheckBlocked → Hold or track
```

## 构造与参数 / Construction and Parameters

```cpp
Lift(CMD& cmd, Motor& front_left_motor, Motor& front_right_motor,
     Motor& back_motor, const Param& param);
```

单前轴测试时，给两个前轴参数传入同一个电机引用。模块只使用左轴配置，每周期只读写一次。
前轴角度单位为 rad，速度单位为 rad/s。设收起与展开预设中点为 `c`，相对角取
`c + wrapToPi(raw - zero - c)`。实际行程和两端余量都必须落在 `[c - π, c + π)` 内。
预设为 0.05 和 3.72 时，有效区间约为 [−1.257, 5.027)，因此 −0.01 和 3.72 能同时表示。
展开和收起只选择目标角度。位置环根据线性误差生成目标角速度，速度环输出力矩，
越过目标后可反向修正。软下限小于上限时会夹紧目标，并在限位处禁止向外的力矩。
上下限相等表示未启用软限位，顺序颠倒时该轴输出零力矩。

For a single front motor, pass the same reference twice. Only the left settings are used.
Front angles use rad and speeds use rad/s. The stroke and end margins must fit within
half a turn of the preset midpoint. Deploy and retract select only the angle target.
The linear position loop sets speed and the speed loop sets torque, allowing correction
after overshoot. Ordered limits clamp the target and block outward torque at the limits. Equal
limits disable the guards. Reversed limits result in zero torque.

创建顺序应为 `CMD`、电机、姿态 Topic 发布者、`Lift`，再创建 `EventBinder`。
在 EventBinder 的模块列表中加入 `{"lift", lift}` 后，绑定形式例如：

Construct `CMD`, the motors and attitude Topic publishers before `Lift`, then create
`EventBinder`. Add `{"lift", lift}` to its module list; a binding has this form:

```cpp
{"dr16", DR16::SwitchPos::DR16_SW_R_POS_TOP,
 "lift", LiftEvent::SET_MODE_RELAX}
```

此处仅展示绑定语法，未预设具体遥控器或键盘分配。模块依赖 `QDU-Robomaster/CMD`、
`QDU-Robomaster/Motor` 与 LibXR。目标机构为前轴两台 DM4340、后轴 RM3508 P19 + C620
及底盘 IMU。

This is binding syntax only; no controller or keyboard assignment is prescribed. The module
depends on `QDU-Robomaster/CMD`, `QDU-Robomaster/Motor` and LibXR. Intended hardware is two
front DM4340 motors, a rear RM3508 P19 with C620, and a chassis IMU.

## 反馈坐标 / Feedback Coordinates

- 前轴使用 DM 输出轴角减配置零点，围绕行程中点展开，不再除以 DM 内部减速比。
- 后轴用 RM 转子反馈的角度差累计相对位移，再除以 P19 减速比 `3591 / 187`。首次有效反馈建立本次跟踪起点，不代表机械最低位；重新初始化后累计值从零开始。
- 后轴跨圈累计假设相邻有效采样间转子位移小于半圈；该相对位置只供本次跟踪和受阻保持，不代表机械绝对位置，也不作为端点判据。

- Use the DM shaft angle relative to zero, wrapped about mid-stroke. Do not divide by the internal reduction again.
- Rear relative travel accumulates RM rotor-angle deltas and divides by the P19 ratio `3591 / 187`. The first valid feedback seeds the tracking origin; it does not indicate the mechanical lower stop, and reinitialization starts the count at zero.
- Rear unwrapping assumes less than half a rotor turn between valid samples. The relative angle is only for the current tracking session and blocked-position hold, not absolute mechanical position or an endpoint criterion.
