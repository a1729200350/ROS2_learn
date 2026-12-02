# three_link_arm_description

三连杆机械臂的模型、显示、控制器与 Gazebo 启动配置。返回[工作空间说明](../../README.md)。

## 启动入口

以下命令在工作空间构建完成并加载 ROS 2 与 `install/setup.bash` 后执行。不同入口用于不同实验，不要同时启动多套关节状态源。

| 命令（`ros2 launch three_link_arm_description …`） | 用途 | 状态与控制来源 |
| --- | --- | --- |
| [`display.launch.py`](launch/display.launch.py) | RViz 模型显示 | 只启动状态转换与显示；需外部 `/joint_states`，GUI 启动代码当前已注释 |
| [`ros2_control.launch.py`](launch/ros2_control.launch.py) | 位置轨迹实验 | 展开独立 mock Xacro，使用 `mock_components/GenericSystem`；不进行 Gazebo 动力学仿真 |
| [`three_link_arm_gazebo.launch.py`](launch/three_link_arm_gazebo.launch.py) | Gazebo 力矩控制实验 | Gazebo 状态、OSC 力矩、就绪检查、自动激活及独立状态监视 |
| [`three_link_arm_jtc.launch.py`](launch/three_link_arm_jtc.launch.py) | Gazebo 位置轨迹实验 | 独立 position 型 JTC，加载后保持 `inactive`，不运行 OSC |
| [`three_link_arm_moveit_osc.launch.py`](launch/three_link_arm_moveit_osc.launch.py) | 文件轨迹 OSC 实验 | MoveIt NPZ、effort 模型、就绪检查、自动激活与监视器 |
| [`three_link_arm_moveit_osc_action.launch.py`](launch/three_link_arm_moveit_osc_action.launch.py) | 在线轨迹 OSC 实验 | `FollowJointTrajectory` 动作服务、力矩控制器与独立监视器 |

JTC 启动文件已从原来的双层 `launch/launch/` 移到正常 `launch/` 目录，命令见下文。

在线动作服务默认使用 `control_mode:=A_strict` 和固定 0.5 s 停止轨迹。可在该启动命令末尾加 `control_mode:=D_qp` 选择总力矩 QP，或加 `experimental_adaptive_stop:=true` 启用停止时长搜索和关节空间应急制动。见[动作服务说明](../three_link_arm_kinematics/README.md#自适应停止与应急状态)。

## 模型与配置对应关系

| 文件 | 作用 |
| --- | --- |
| [`urdf/three_link_arm.urdf`](urdf/three_link_arm.urdf) | 公共机械结构、碰撞与惯性参数；不再内嵌 ros2_control 硬件配置 |
| [`urdf/three_link_arm_mock.urdf.xacro`](urdf/three_link_arm_mock.urdf.xacro) | 包含公共模型，添加一套 `arm_system` mock 硬件及三关节 position 命令、position/velocity 状态接口 |
| [`config/controllers.yaml`](config/controllers.yaml) | `joint_state_broadcaster` 与位置型 `joint_trajectory_controller` |
| [`urdf/three_link_arm_gazebo.urdf`](urdf/three_link_arm_gazebo.urdf) | 世界固定基座、碰撞/惯性参数及 `gz_ros2_control` effort 接口；初始关节角 `[0.5, -0.8, 1.2]` |
| [`config/three_link_arm_controllers.yaml`](config/three_link_arm_controllers.yaml) | OSC Gazebo 的管理器当前为 `200 Hz`，使用状态广播器与 `effort_controller`；另声明但不由原 launch 加载 effort 型 JTC |
| [`urdf/three_link_arm_jtc_gazebo.urdf`](urdf/three_link_arm_jtc_gazebo.urdf) | 独立 Gazebo position 命令接口，初始关节角 `[0.5, -0.8, 1.2]`，插件 `position_proportional_gain = 0.2` |
| [`config/three_link_arm_jtc_controllers.yaml`](config/three_link_arm_jtc_controllers.yaml) | 独立 position 型 JTC 与状态广播器，管理器更新频率 `100 Hz` |
| [`config/osc_params.yaml`](config/osc_params.yaml) | OSC 启动参数；由 Gazebo launch 自动传给控制节点 |

`launch/`、`config/`、`urdf/` 通过 CMake 安装到功能包共享目录。新增配置文件后应重新构建，并确认当前终端加载的是本工作空间。

`ros2_control.launch.py` 现在通过 `xacro` 展开 mock 入口，描述包已声明对应运行依赖。MoveIt 包自己的包装 Xacro 仍包含公共 `three_link_arm.urdf`，再添加它自己的 mock 控制块；不会从公共模型重复引入硬件配置。本次只验证两种 Xacro 入口均可展开，且各含一套三关节控制配置，没有启动控制器或 Gazebo 做运行验收。

## OSC 启动参数

以下为当前 `osc_params.yaml` 的值；其中 `trajectory_mode` 配置为 `periodic`，与节点内默认的 `single` 不同：

| 参数 | 当前值 | 含义 |
| --- | --- | --- |
| `gravity` | `9.8` | 控制器动力学模型的重力加速度，m/s² |
| `task_kp` | `[10.0, 10.0]` | 末端 x/y 位置误差增益 |
| `task_kd` | `[4.43, 4.43]` | 末端 x/y 速度误差增益 |
| `posture_target` | `[0.5, -0.8, 1.2]` | 零空间姿态目标，rad；不直接设置仿真初始状态 |
| `posture_kp` | `1.0` | 零空间姿态比例增益，乘以三阶单位矩阵 |
| `posture_kd` | `0.5` | 零空间姿态阻尼增益，乘以三阶单位矩阵 |
| `trajectory_delta` | `[0.01, -0.006]` | 相对首次有效反馈末端位置的 x/y 位移，m |
| `torque_limit` | `[10.0, 10.0, 10.0]` | 各关节输出力矩绝对值上限，N·m；须为三个有限正数 |
| `move_duration` | `2.0` | 每段移动时长，s；必须为有限正数 |
| `trajectory_mode` | `"periodic"` | `single` 单次后保持终点；`periodic` 持续往返，完整周期为 `2 × move_duration` |

参数在节点初始化时读取，当前不支持通过运行时改参数来同步更新控制计算。OSC Gazebo launch 另设 `use_sim_time: true`；单独运行控制节点时，需要显式传入 `--params-file` 才会读取这个 YAML。当前配置每段 `2 s`、往返周期 `4 s`，仍需手动调用 `/osc_start` 才开始运动。轨迹模式、原始力矩就绪门槛与限幅后的输出含义见[控制功能包说明](../three_link_arm_kinematics/README.md)。

## OSC Gazebo 启动与检查

当前顺序为：模型生成成功 → 状态广播器 → 加载但不激活力矩控制器 → 启动 OSC 与自动激活器 → `/osc_ready` 通过 → 激活力矩控制器。

```bash
ros2 launch three_link_arm_description three_link_arm_gazebo.launch.py
```

在另一已加载环境的终端确认控制器状态，看到自动激活成功后再手动启动轨迹：

```bash
ros2 control list_controllers
ros2 service call /osc_start std_srvs/srv/Trigger "{}"
```

自动激活不会自动启动轨迹。此 launch 已包含 OSC，不应再运行第二个力矩控制节点或独立的 `joint_dynamics_simulator`。

独立监视器随 launch 启动，使用 `/usr/bin/python3` 执行固定路径 `~/ros2_ws/scripts/osc_controller_state_watch.py`。它的暂停服务与状态检查固定针对 `empty` 世界；工作空间位置和世界名称不同会影响行为。依赖、故障条件及副作用见[脚本说明](../../scripts/README.md)。

## 独立 Gazebo JTC 实验

完成构建并加载当前工作空间环境后运行：

```bash
ros2 launch three_link_arm_description three_link_arm_jtc.launch.py
```

此启动文件读取 JTC 专用 URDF；该 URDF 的 Gazebo 插件加载 `three_link_arm_jtc_controllers.yaml`。模型生成成功后先启动状态广播器，再加载 JTC，两次 spawner 的管理器等待超时均为 `120 s`。JTC 使用 `--inactive`，需后续明确激活步骤后才能用于轨迹执行；本入口不会自动发送轨迹。

JTC YAML 使用 `position` 命令及 `position/velocity` 状态接口，并设置 `set_last_command_interface_value_as_state_on_activation: false`。这与 OSC 配置中新增的 effort 型 JTC 定义不是同一实验，不能混换 YAML。此入口不运行 OSC、自动激活器或 OSC 故障监视器。

JTC 专用 URDF 在 `gz_ros2_control` 插件中配置 `position_proportional_gain: 0.2`。它与 OSC 参数文件中的任务空间或零空间增益无关，也不代表录包名包含 `gain020` 就已经保存了该参数的快照。

[MoveIt 配置包](../three_link_arm_moveit_config/README.md)提供同名 JTC 的动作映射及 `move_group_gazebo.launch.py`。后者使用仿真时间并允许执行，但禁用自动控制器管理；需单独启动规划组件并确认 JTC 已激活，没有统一的一键启动入口。已有跟踪录包及曲线见[JTC 实验记录](../../jtc_records/README.md)。OSC 与 JTC 两个 Gazebo 入口都使用 `empty` 世界与同名控制器管理器，应分开运行。

## MoveIt 文件轨迹 OSC 启动

新增入口复用 `three_link_arm_gazebo.urdf` 和 effort 控制器，不使用 JTC 的 position 模型。必须提供 `trajectory_file`：

```bash
ros2 launch three_link_arm_description three_link_arm_moveit_osc.launch.py \
  trajectory_file:=$HOME/ros2_ws/moveit_trajectory_records/moveit_trajectory_20261013_085205_osc_interp_100hz.npz
```

模型生成、状态广播器、未激活 effort 控制器按成功退出事件顺序启动，随后运行 `moveit_osc_effort_monitor` 与 `osc_auto_activator`。监视器也由 launch 启动。控制节点使用仿真时间，将 `/joint_effort_command` 重映射到 `/effort_controller/commands`。

此 launch 显式传入任务增益 `[10,10]` / `[4.43,4.43]`、重力 `9.8`、姿态增益 `1.0` / `0.5` 和逐关节 `10 N·m` 限幅。源码虽定义了 OSC YAML 路径变量，但没有实际加载该文件；修改 `osc_params.yaml` 不会自动改变此入口参数。

复用的 effort 控制器 YAML 当前将管理器更新率设为 `200 Hz`；文件驱动 OSC 节点定时周期仍为 `0.01 s`（`100 Hz`），参考文件的 100 Hz 采样又是另一层，不应把三者视作同一实测频率。

就绪后自动激活 effort 控制器，轨迹仍需手动 `/osc_start`。逐关节起点偏差须不超过 `0.02 rad`。控制逻辑见[节点说明](../three_link_arm_kinematics/README.md#moveit-文件轨迹-osc)，文件生成见[轨迹工具](../three_link_arm_moveit_config/tools/README.md)。

与其他 Gazebo 入口共用世界、话题和服务名，应分开运行。监视器仍依赖 `~/ros2_ws/scripts/osc_controller_state_watch.py` 与 `empty` 世界。静态配置和已有录包不等于对任意新轨迹的闭环或硬件验收。
