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
| `osc_auto_activator` | 等待 `/osc_ready` 后激活 Gazebo 力矩控制器；不调用 `/osc_start` |
| `moveit_osc_effort_monitor` | 加载 MoveIt NPZ，计算严格 OSC 主任务与移动姿态零空间力矩 |
| `moveit_osc_action_server` | 接收在线三关节轨迹，发布执行反馈，处理路径容差、终点容差和取消请求 |

节点源文件位于 [`three_link_arm_kinematics/`](three_link_arm_kinematics/)。位置型 mock 控制器不会消费 `/joint_effort_command`；独立软件仿真和 Gazebo 是两条不同的力矩闭环路径，不能混用状态源。

## 在线轨迹动作服务

[`moveit_osc_action_server.py`](three_link_arm_kinematics/moveit_osc_action_server.py) 以 100 Hz 控制，向动作客户端最多每 0.1 s 回报一次期望状态、实测位置和速度及其误差。启动 Gazebo 入口及查看服务状态的方法见[工作空间 README](../../README.md#14-通过-ros-2-action-在线执行-osc-轨迹)。

**发送目标。** 服务端点为 `/osc_goal_probe/follow_joint_trajectory`。轨迹必须包含 `joint1`、`joint2`、`joint3`，至少两个轨迹点，每点给出三个位置、速度和加速度。轨迹头时间戳为零，首点时间为零，其后严格递增。首点与反馈的逐关节位置差须在 0.02 rad 内，速度差须在 0.1 rad/s 内。末点速度和加速度的绝对值均须小于等于 `1e-8`。

| 执行阶段 | 默认逐关节位置容差 | 默认逐关节速度容差 | 处理方式 |
| --- | ---: | ---: | --- |
| 跟踪路径 | 0.05 rad | 0.2 rad/s | 超限时尝试进入平滑停止 |
| 保持终点 | 0.02 rad | 0.05 rad/s | 默认允许 1 s 达到容差，超时返回终点容差错误 |
| 平滑停止后 | 0.02 rad | 0.02 rad/s | 停止参考结束后额外允许 1 s 收敛 |

客户端可为具名关节指定路径和终点容差。位置、速度容差给零沿用默认值，给正值覆盖，给 `-1` 关闭该项检查。

**运行中替换目标。** 服务同时保留一个当前目标和至多一个待执行目标。新目标通过检查后，处理方式取决于当前阶段。

| 收到新目标时的阶段 | 服务如何处理 |
| --- | --- |
| 准备执行（`PREPARING`） | 新目标直接替换尚未启动的目标。 |
| 跟踪路径或保持终点（`EXECUTING` / `FINISHING`） | 新目标进入等待，当前轨迹开始平滑停止。因替换而停止的旧目标在停止完成后返回 `ABORTED`，结果码为项目自定义的 `-100`。 |
| 正在停止（`STOPPING`） | 继续当前停止过程，只保留最新的待执行目标。 |

交接时，服务将待执行轨迹的首点与停止后的实测关节状态逐一比较。任一关节位置差超过 0.02 rad 或速度差超过 0.1 rad/s，该目标以 `INVALID_GOAL` 结束，服务回到空闲状态。客户端可读取新的关节状态，重新规划起点后再发送。待执行目标可单独取消。如果服务已经开始平滑停止，取消待执行目标后仍会完成停止。

**取消与停止。** 当前轨迹因取消、目标替换或路径超限而需要停止时，服务用当前参考位置、速度和加速度生成 0.5 s 的[停止参考轨迹](three_link_arm_kinematics/stop_trajectory_sampler.py)。控制器先检查整段参考的位置、速度和加速度限位，再跟踪到停止姿态。只有实测位置和速度也进入停止容差，客户端才会收到取消完成或路径超限的最终结果。停止参考限位检查失败或收敛超时会进入 `FAULT`，控制循环持续发布零力矩。查看 `/osc_torque_debug` 可对照前三个限幅前力矩和后三个发布力矩。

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
| `/osc_qp_debug` | `std_msgs/msg/Float64MultiArray` | 在线 D-QP 诊断：策略码、任务残差、最小力矩余量、求解耗时、迭代次数、原始/对偶残差及求解状态 |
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

在线 D-QP 还发布独立的 `/osc_qp_debug`，避免改变已有六字段 `/osc_torque_debug` 和 16 字段 `/osc_tracking` 的兼容格式。其数组字段顺序为：

| 索引 | 字段 | 说明 |
| --- | --- | --- |
| 0 | strategy_code | 0=传统裁剪（仅关闭 QP 时）；1=nominal；2=hard；3=soft |
| 1 | accel_error | \\(\|D\\tau-b\|_2\\)，任务加速度等式残差 |
| 2 | min_torque_margin | \\(\\min_i(\\tau_{max,i}-|\\tau_i|)\\)，最小力矩余量 [Nm] |
| 3 | solve_time_ms | QP 求解器调用耗时 [ms]；nominal 快速路径为 0 |
| 4 | iterations | 最后一次 OSQP 求解迭代次数 |
| 5 | primal_residual | OSQP 原始约束残差 |
| 6 | dual_residual | OSQP 对偶残差 |
| 7 | solver_status_val | 最后一次 OSQP 状态码；nominal 为 0 |
| 8 | hard_status_val | Hard QP 状态码；未运行为 0 |

在线策略与离线 D_qp 一致：参考总力矩满足任务残差和力矩边界时采用 `nominal`；否则先求解硬任务 QP；只有 OSQP 明确报告原始问题不可行（状态码 3 或 4）时才降级到软任务 QP。其他求解失败会进入现有 FAULT 保护，不会静默裁剪。在线求解器在节点初始化时创建并在周期之间复用，使用热启动；QP 依赖通过 `setup.py` 和 `package.xml` 声明。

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
