# three_link_arm_kinematics

平面三连杆机械臂的运动学、动力学、轨迹与控制实验功能包。完整环境、构建和分终端运行流程见[工作空间说明](../../README.md)。

## ROS 2 节点入口

以下入口由 [`setup.py`](setup.py) 注册，构建并加载环境后使用 `ros2 run three_link_arm_kinematics <入口>`。表格是索引，不表示应同时启动所有节点。

| 入口 | 用途与边界 |
| --- | --- |
| `kinematics_monitor` | 接收关节状态与期望笛卡尔速度，执行带约束的 QP；由速度消息触发求解 |
| `trajectory_generator` | 启动后发布一次关节轨迹；起点是源码中的示例值，不自动读取反馈 |
| `trajectory_monitor` | 对齐期望轨迹与关节反馈，打印位置误差 |
| `dynamics_monitor` | 动力学量观察 |
| `joint_space_control_monitor` | 关节空间控制计算与观察 |
| `computed_torque_control_monitor` | 发布关节力矩与 13 字段 `/computed_torque_tracking` |
| `joint_dynamics_simulator` | 独立软件动力学积分与关节状态发布；不是 Gazebo |
| `trajectory_tracking_analyzer` | 将 13 字段跟踪消息写入启动目录的 `tracking_data.csv`；会覆盖同名文件 |
| `operational_space_control_monitor` | 二维末端任务与零空间姿态控制、单次/周期往返轨迹、力矩限幅和 16 字段跟踪消息 |
| `osc_auto_activator` | 等待 `/osc_ready` 后激活 Gazebo 力矩控制器 |
| `osc_controller_state_watch` | 监视控制器状态及六项力矩数据，超时时请求暂停 Gazebo |
| `moveit_osc_effort_monitor` | 加载 MoveIt NPZ，计算严格 OSC 主任务与移动姿态零空间力矩 |
| `moveit_osc_action_server` | 接收在线三关节轨迹，发布执行反馈，处理路径容差、终点容差和取消请求 |

节点源文件位于 [`three_link_arm_kinematics/`](three_link_arm_kinematics/)。位置型 mock 控制器不会消费 `/joint_effort_command`；独立软件仿真和 Gazebo 是两条不同的力矩闭环路径，不能混用状态源。

## 在线轨迹动作服务

[`moveit_osc_action_server.py`](three_link_arm_kinematics/moveit_osc_action_server.py) 以 100 Hz 控制，向动作客户端最多每 0.1 s 回报一次期望状态、实测位置和速度及其误差。启动 Gazebo 入口及查看服务状态的方法见[工作空间 README](../../README.md#14-通过-ros-2-action-在线执行-osc-轨迹)。

**启动与反馈。** 空闲状态下，`/osc_ready` 要求已累计 20 条有效的关节反馈，相邻有效反馈的间隔不超过 200 ms。同时还会检查保持姿态、速度和力矩。首次接管前若反馈超时，服务暂缓接管，反馈稳定后重新检查就绪条件。`effort_controller` 曾进入 `active` 后，反馈超时或控制器意外退出 `active` 会锁定 `FAULT`，控制循环持续发布零力矩。故障日志中的 `state_age_ms` 是距上次有效反馈的时间，`loop_gap_ms` 是最近两次进入控制循环的间隔，均使用单调时钟。

**发送目标。** 服务端点为 `/osc_goal_probe/follow_joint_trajectory`。轨迹必须包含 `joint1`、`joint2`、`joint3`，至少两个轨迹点，每点给出三个位置、速度和加速度。轨迹头时间戳为零，首点时间为零，其后严格递增。首点与反馈的逐关节位置差须在 0.02 rad 内，速度差须在 0.1 rad/s 内。每个关节的末点速度绝对值须小于等于 `1e-8`，末点加速度可为有限的非零值。规划时间结束后，服务以零速度、零加速度保持终点。

| 执行阶段 | 默认逐关节位置容差 | 默认逐关节速度容差 | 处理方式 |
| --- | ---: | ---: | --- |
| 跟踪路径 | 0.05 rad | 0.2 rad/s | 超限时尝试进入平滑停止 |
| 保持终点 | 0.02 rad | 0.05 rad/s | 默认允许 1 s 达到容差，超时返回终点容差错误 |
| 平滑停止后 | 0.02 rad | 0.02 rad/s | 停止参考结束后额外允许 1 s 收敛 |

客户端可为具名关节指定路径和终点容差。位置、速度容差给零沿用默认值，给正值覆盖，给 `-1` 关闭该项检查。

**接收目标前的奇异性检查。** 服务对五次 Hermite 参考轨迹每 10 ms 采样一次，并补查所有原始路点和终点。在这些时刻批量计算三关节位置和平面平移雅可比矩阵。任一矩阵的最小奇异值低于 `0.005`，服务就拒绝目标，日志给出首次检出的轨迹时间和全部采样中的最小值。这个检查覆盖离散采样点，采样点之间仍可能接近奇异姿态。

**执行中的预测制动。** 启用 `experimental_adaptive_stop:=true` 后，服务根据约 0.1 s 窗口内实测最小奇异值的下降趋势估算到达保护线的时间。预计在 0.52 s 内到达时触发主动制动。进入 `STOPPING` 后，服务按当前关节速度外推未来 30 ms，每 1 ms 检查一次。若预测最小奇异值降到 `0.005` 或更低，当周期即转入关节空间应急制动。

**运行中替换目标。** 服务最多保留一个待执行目标，后到的合格目标替换之前等待的目标。当前轨迹尚在准备时可直接替换。若正在跟踪或保持终点，服务先平滑停止，再用实测关节状态检查待执行轨迹的起点。任一关节位置差超过 0.02 rad 或速度差超过 0.1 rad/s，待执行目标以 `INVALID_GOAL` 结束。待执行目标可以单独取消，已经开始的停止过程会继续完成。

**默认停止方式。** 当前轨迹因取消、目标替换或路径超限而需要停止时，服务默认用当前参考位置、速度和加速度生成 0.5 s 的[停止参考轨迹](three_link_arm_kinematics/stop_trajectory_sampler.py)。服务用控制点检查位置和速度限位，并对每个关节的二次加速度曲线求峰值，检查两个端点和区间内的极值点。默认加速度上限为 1 rad/s²。超限日志给出从 0 开始的关节索引 `joint_index`、实际峰值 `max_abs` 和上限 `limit`。只有实测位置和速度也进入停止容差，客户端才会收到取消完成或路径超限的最终结果。停止参考限位检查失败或收敛超时会进入 `FAULT`，控制循环持续发布零力矩。查看 `/osc_torque_debug` 可对照前三个限幅前力矩和后三个发布力矩。

### 自适应停止与应急状态

动作服务的启动参数 `experimental_adaptive_stop` 默认为 `false`。启用后，[停止时长搜索](three_link_arm_kinematics/stop_trajectory_search.py)以实测关节位置、实测速度和零初始加速度为起点，按 5 ms 步长从 0.5 s 到 3 s 搜索。候选轨迹须满足关节位置、速度和加速度限位，终点重力补偿须在逐关节 ±5.3 N·m 内。完整检查按 1 ms 采样，要求雅可比最小奇异值至少为 `0.005`，且模型估算的关节力矩在限幅内。

| 搜索结果 | 服务行为 |
| --- | --- |
| `FEASIBLE` | 使用第一个通过检查的候选，记录停止时长、最小奇异值和各关节峰值力矩。进入 `STOPPING` 的当周期即采用停止轨迹的起点参考。若已有上一周期的指令，日志会给出切换前后力矩及其差值。 |
| `NO_FEASIBLE_DURATION` | 初始状态超限或没有候选通过检查，转入 `EMERGENCY_BRAKING`。 |
| `SEARCH_TIMEOUT` | 搜索在检查点发现耗时达到 5 ms 软预算，转入 `EMERGENCY_BRAKING`。日志中的 `search_ms` 是实际耗时，可能超过预算。 |

[关节空间应急制动](three_link_arm_kinematics/joint_emergency_brake.py)按实测速度设置目标减速度 `-10 × dq`，用逆动力学计算力矩，逐关节限幅到 ±5.3 N·m。进入应急状态时，服务结束待执行目标并拒绝新目标。当前目标即使完成应急减速也以错误码 `-100` 结束。

- 各关节速度绝对值不超过 0.02 rad/s、相对记录姿态的偏移不超过 0.02 rad，且重力补偿在限幅内，持续 2 s 后进入 `EMERGENCY_HOLD`。
- 应急开始后 3 s 内未满足停稳判据，或进入保持后又失稳，转入 `EMERGENCY_FAILED`。反馈和控制器正常时仍持续输出限幅制动力矩。应急计时使用节点时钟，此 Gazebo 入口使用仿真时间。
- 应急期间若控制器失活、反馈超时或关节越界（位置绝对值超过 3.14 rad，速度绝对值超过 2 rad/s），服务转入 `FAULT` 并发布零力矩。监视器持续检查[六项力矩调试消息](../../scripts/README.md#控制器与-osc-输出监视)。

## OSC 力矩计算模式

[`OSCControlCore`](three_link_arm_kinematics/osc_control_core.py) 默认使用 `A_strict`，将各关节的参考力矩裁剪到配置上限。直接调用 Python 接口时，可用 `OSCControlCore(control_mode="D_qp")` 选择[总力矩 QP 求解器](three_link_arm_kinematics/osc_torque_qp.py)，需要 NumPy、SciPy 和 OSQP。在线动作服务也可通过启动参数 `control_mode:=D_qp` 选用该模式。`/osc_qp_debug` 依次发布策略编号（0 为 `clip`、1 为 `nominal`、2 为 `hard`、3 为 `soft`）、任务残差、最小力矩余量、力矩策略计算耗时和控制核心总耗时，后两项单位为 ms。

正常 OSC 控制会在同一条故障日志中列出本周期触发的所有边界，包括最小奇异值低于 `0.005`、关节位置绝对值超过 3.14 rad、速度绝对值超过 10 rad/s，或关节位置跟踪误差的二范数超过 1 rad。位置和速度超限会标出对应关节，跟踪误差超限会标出最大分量所在关节。

`calculate()` 的结果中，`raw` 和 `torque` 分别是参考力矩和输出力矩，`strategy` 标记本次计算采用的策略。D 模式先尝试直接使用可行参考力矩（`nominal`），再尝试满足任务加速度等式和力矩上限的解（`hard`）。若求解器判定硬约束问题不可行，则保留力矩上限并最小化任务误差（`soft`）。可用 `accel_error` 查看任务残差，用 `torque_margin` 查看各关节中最小的剩余力矩余量。

## 计算模块与实验

| 文件或目录 | 内容 |
| --- | --- |
| [`dynamics_model.py`](three_link_arm_kinematics/dynamics_model.py) | 关节空间动力学模型 |
| [`operational_space_kinematics.py`](three_link_arm_kinematics/operational_space_kinematics.py) | 末端位置、雅可比与雅可比导数 |
| [`operational_space_controller.py`](three_link_arm_kinematics/operational_space_controller.py) | 任务空间前馈加 PD 加速度控制 |
| [`operational_space_dynamics.py`](three_link_arm_kinematics/operational_space_dynamics.py) | 操作空间惯量、偏差项、动态一致广义逆与零空间投影 |
| [`task_space_trajectory.py`](three_link_arm_kinematics/task_space_trajectory.py) | 五次时间缩放的任务轨迹采样，结束后保持终点 |
| [`manual_tests/`](manual_tests/) | 数值核对、闭环积分、模型误差、零空间和奇异点实验 |
| [`test/`](test/) | 包的版权、代码风格与文档字符串检查入口，不是闭环验收测试 |

OSC 任务是平面末端 `[x, y]`，不控制末端姿态。直接逆解要求任务惯量矩阵可逆，完全伸直的 `[0, 0, 0]` 构型对该二维任务奇异；应区分离线数值实验和 ROS/Gazebo 的实际运行结果。

## OSC 接口

| 接口 | 类型 | 含义 |
| --- | --- | --- |
| `/joint_states` | `sensor_msgs/msg/JointState` | 关节位置与速度输入，按关节名称读取 |
| `/joint_effort_command` | `std_msgs/msg/Float64MultiArray` | 三关节限幅后的力矩指令；Gazebo launch 重映射到 `/effort_controller/commands` |
| `/osc_tracking` | `std_msgs/msg/Float64MultiArray` | 同次控制计算得到的 16 个跟踪数值 |
| `/osc_ready` | `std_srvs/srv/Trigger` | 自动激活前检查；不启动轨迹 |
| `/osc_start` | `std_srvs/srv/Trigger` | 从保持状态启动当前模式的运动；同次运行不支持重新触发，周期往返无需重复调用 |

`/osc_tracking` 的零基索引如下，切片区间右端不包含在内：

| 索引/切片 | 数据 | 单位 |
| --- | --- | --- |
| `0` | 启动后累计轨迹时间 `t`，等待时为零，周期模式也不逐周期归零 | s |
| `1:3` | 期望末端位置 `x_d` | m |
| `3:5` | 实际末端位置 `x` | m |
| `5:7` | 末端误差 `x_d - x` | m |
| `7:10` | 关节位置 `q` | rad |
| `10:13` | 关节速度 `q_dot` | rad/s |
| `13:16` | 限幅后发布的力矩指令 `tau` | N·m |

最后三个字段不是原始需求力矩或传感器测量力矩。现有 CSV 记录器只接收 `/computed_torque_tracking`，不能直接用来记录 OSC 的 16 字段消息；OSC 录包与曲线见[实验记录](../../osc_records/README.md)。

## 参数、就绪与故障

本节描述原 `operational_space_control_monitor`；文件驱动的新节点见下一节。

启动参数与当前配置值见[配置说明](../three_link_arm_description/README.md#osc-启动参数)。从工作空间根目录单独运行时可显式加载配置：

```bash
ros2 run three_link_arm_kinematics operational_space_control_monitor --ros-args \
  --params-file src/three_link_arm_description/config/osc_params.yaml
```

该命令只启动控制节点，仍需要合适的状态源与力矩接收端。首次有效反馈后先保持；`/osc_start` 成功才开始移动。

`trajectory_mode` 在节点中默认为 `single`，但上面的 YAML 将其设为 `periodic`。单次模式在 `move_duration` 后保持终点；周期模式前一段从起点到目标，后一段沿同一路径返回，之后重复。当前每段 `2 s`，完整周期 `4 s`；各段均调用五次轨迹采样函数，段间位置、速度和加速度连续。时长必须有限且大于零，模式只接受 `single` 或 `periodic`。

节点仍只在启动约 `4 s` 时打印一次统计，周期运行不会每轮重置统计或自动停止。长时间实验的全程误差与曲线应使用[周期录包绘图脚本](../../scripts/README.md#周期往返录包绘图)，不能把首个统计窗口当成全部记录的指标。

`/osc_ready` 检查无故障、反馈与正常力矩新鲜度、尚未启动轨迹、低关节速度，并要求原始需求力矩不超过逐关节限幅。限幅后的输出正常不等于原始需求满足就绪门槛；`/osc_start` 不复用完整的就绪检查。

控制器先做有限值、奇异性、反馈超时和 `100 N·m` 原始力矩异常值检查，再执行可配置的力矩裁剪。故障后锁定并持续发布零力矩；零力矩不是姿态保持，也不会让仍持续收到命令的独立动力学仿真器触发超时暂停。Gazebo 的独立[状态监视脚本](../../scripts/README.md)是另一层暂停机制。

## MoveIt 文件轨迹 OSC

[`moveit_osc_effort_monitor.py`](three_link_arm_kinematics/moveit_osc_effort_monitor.py) 是独立节点入口，使用 `trajectory_file` 参数读取 NPZ，不接收 `FollowJointTrajectory` 动作或 MoveIt 新规划。完整启动命令见[描述包](../three_link_arm_description/README.md#moveit-文件轨迹-osc-启动)。

输入至少包含 `t, q, dq, ddq, joint_names, task_frame`：时间从零开始、严格递增且至少两点；关节数组为 `N × 3`，数值有限；名称顺序严格为 `joint1, joint2, joint3`，任务坐标系为 `arm_base`。原始采集文件缺少 `task_frame`，应使用[转换/插值后的文件](../../moveit_trajectory_records/README.md)。

节点按 `0.01 s` 定时周期对 `q/dq/ddq` 分别线性采样，再计算 `x_d`、`J(q_d)dq_d`、`J(q_d)ddq_d + J_dot(q_d,dq_d)dq_d`；不直接读取 NPZ 的 `x/dx/ddx`。离线生成密集文件使用五次 Hermite 插值，与在线线性采样是不同过程。

零空间目标随参考姿态移动：`tau_id = M ddq_d + V + G`，对 `tau_id + Kp0(q_d-q) + Kd0(dq_d-dq)` 施加 `N.T` 投影后，与任务力矩相加。启动前保持文件起点，结束后保持终点，参考速度与加速度为零。任务增益默认 `[10,10]` / `[4.43,4.43]`，姿态增益 `1.0` / `0.5`，重力 `9.8`。

| 检查 | 新节点当前条件 |
| --- | --- |
| `/osc_ready` | 无故障、完整反馈、反馈年龄 ≤ `0.2 s`、正常力矩年龄 ≤ `0.1 s`、未启动、逐关节速度 ≤ `0.1 rad/s`、起点偏差 ≤ `0.02 rad`、原始需求力矩不超限 |
| `/osc_start` | 复用完整就绪检查，再要求 activity 消息中 effort 控制器为 `active` 且仿真时间大于零；同次运行只能启动一次 |
| 运行边界 | `sigma_min(J) < 0.005`、任一关节角绝对值 > `3.14 rad`、速度绝对值 > `10 rad/s`，或关节误差范数 > `1 rad` 时故障 |
| 其他故障 | 反馈超时、仿真时间退到启动时刻之前、计算异常、非有限力矩或原始力矩绝对值 > `100 N·m` |
| 输出限幅 | `torque_limit` 默认 `[10,10,10] N·m`，须为三个有限正数；限幅警告约每秒最多一次 |

本节点增加 `/controller_manager/activity` 订阅，其余状态、力矩、服务和 16 字段跟踪格式与原 OSC 共用名称，不能同时启动两个 OSC 节点。故障后持续发布零力矩并停止 `/osc_tracking`；配套监视器在观察到 effort 激活后，可因跟踪超时请求暂停 Gazebo。零力矩不等于保持姿态，暂停是否成功应看监视器确认日志。
