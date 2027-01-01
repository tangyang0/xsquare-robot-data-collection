# 桌面双臂采集

桌面机用同一入口提供采集、视频回放和真机复现。启动服务、开始采集任务和视频回放均不占用控制权，也不发送运动指令。**每条录制前都会回零。真机复现会先自动回到该条记录的实际起点，四路原时钟版本的验证范围见下文。**

## 配置

可通过 `--config` 指定已有的桌面机配置文件。要求配置包含 `camera_topics.front`、`left`、`right`。首次部署可将 [配置模板](../config/desktop.example.json) 复制为仓库根目录下的 `desktop.local.json`，替换全部示例话题。不要复用其他工位的设备标识。

1. 运行 `docker ps --format '{{.Names}}'` 查看容器。只有一个 tools 容器时可自动匹配，否则填写 `containers.tools`。在 `hostname` 填写本机主机名。启动示教前会核对该值。
2. 在工具容器中加载 `/opt/xr/bot/setup.bash` 后，用 `ros2 topic list -t` 核对三路 sensor_msgs/msg/CompressedImage（JPEG）、sensor_msgs/msg/JointState。相机配置必须是三个不同的绝对话题。
3. 默认读取 `/joint_states`，按名称拆出两组六轴关节、左右夹爪。反馈顺序可变化，缺字段不会填零。默认识别 left_arm_joint1 至 left_arm_joint6、left_arm_gripper 及右侧对应名称。自定义映射时使用 joint_names.left_arm、right_arm、left_gripper、right_gripper 数组。优先使用采集配置里的 arms.left.joint_names 和 arms.right.joint_names。
4. 仅在存在这些数据时配置可选项。指定 `master_joint_topic` 可启用聚合主臂反馈，默认名称增加 master_ 前缀。指定 `pose_topics.left` 及 `pose_topics.right` 两个 PoseStamped 话题可采集末端位姿。配置的每一路都必须有数据。默认相机最低频率为 27 Hz，可根据真实设备设置 `min_camera_hz`。

如果主臂关节在 `/joint_states` 中，主臂夹爪单独发布，可将下列字段合并至本机配置。`joint_topics` 按数据流覆盖默认话题，`joint_names` 指定消息里的关节名。启用前请核对各话题实际发布的数据。

```json
{
  "master_joint_topic": "/joint_states",
  "joint_topics": {
    "master_left_gripper": "/master_left_gripper/joint_states",
    "master_right_gripper": "/master_right_gripper/joint_states"
  },
  "joint_names": {
    "master_left_gripper": ["master_left_gripper"],
    "master_right_gripper": ["master_right_gripper"]
  }
}
```

## 部署和启动

使用数采自己的 Python 3.12 虚拟环境。将下方 wheel 路径换成本地分发包的实际路径。`--check` 读取设备数据流并检查采集条件，输出频率后退出。

```bash
python3.12 -m venv .venv
.venv/bin/python -m pip install /path/to/xsquare_robot_core-0.1.1-py3-none-any.whl -r requirements-motion.txt
.venv/bin/python desktop.py --config desktop.local.json --check
.venv/bin/python desktop.py --config desktop.local.json
```

数采服务按需手动启动，不设开机自启。已安装用户服务时，运行 `systemctl --user start xsquare-data-collection.service`。曾开启自启的设备可用 `systemctl --user disable xsquare-data-collection.service` 取消自启，当前进程继续运行。

用户服务模板见 [xsquare-data-collection.service](../deploy/xsquare-data-collection.service)。手动运行和用户服务使用同一个入口，二者不要同时启动。

在机载浏览器打开 <http://127.0.0.1:18125/>。其他电脑可使用 `ssh -N -L 18125:127.0.0.1:18125 <桌面机器人SSH别名>`，再打开相同地址。页面只接受本机来源，不要开放公网端口。

仅旧版 SDK 固定周期复现需要构建时间选择程序。

```bash
mkdir -p bin
c++ -std=c++17 -O3 xsquare_data/playback/timing.cpp -o bin/replay-clock
```

## 网页上的数据工具

采集页顶栏的「质量分析」和「LeRobot 导出」会在新标签页打开数据管理。默认选择单任务，可以切换多任务、手选 Episode 或按日期筛选。只处理已保存的数据。报告可在线查看或下载，报告和数据集保存在机器人用户目录下的 `~/xsquare_exports/`。导出使用 [独立环境](dataset.md) `~/.venvs/xsquare-export/bin/python`。导出任务在后台运行，关闭数据页不会取消，执行期间请勿重启服务。

采集任务名旁的「保留原始高频数据」从下一条开始生效，录制期间锁定。刷新网页沿用当前服务设置，重启后按启动参数恢复，未传 `--keep-raw-data` 时默认关闭。开启后保留对齐前的 CSV 及原始 JPEG，磁盘占用会增加。

## 采集任务与单条录制

1. 输入任务名，点「开始采集任务」。系统锁定名称。按录制开始时的本机日期保存到 `~/xsquare_desktop_data/YYYY-MM-DD/任务名/episode_000001/`，同日同名续号，换日从 1 开始。
2. 清空主从臂和夹爪的运动范围，安排现场急停看护。任务开启后，点「回零」可单独让主从臂回零并开启跟随，不录制、不分配编号。要开始录制，点「回零并录制」或在输入框外按 `R`，仍会回零。若本任务的上一轮示教仍在运行，程序先结束它并确认空闲，再启动带回零的原厂末端位姿遥操作。其他控制方占用时，请在原控制端处理。
3. 程序核对原厂任务、控制模式 13、双侧重力补偿和从臂笛卡尔控制器。显示「正在录制」后再示教，录制期间保持页面在线。若准备失败，先核实设备和原厂任务状态，避免重复触发运动。
4. 点击「停止并保存」或按 `S` 提交后台导出。点击「放弃本条」会永久删除当前临时数据。两种操作均释放单条锁，**遥操作仍保持**。同一任务继续录制时，再点「回零并录制」，仍会重新回零。
5. 完成最后一条后点「结束任务 · 退出遥操作」。退出时可能回位，请保持工作区清空，确认设备停稳后再离开。关闭网页不会退出遥操作。

默认写入 `~/xsquare_desktop_data`，可通过 `--data` 指定独立目录。默认 7 路，启用主臂后 11 路，再加末端位姿共 13 路。待导出完成后，可在「数据回放与真机复现」查看画面和主从臂反馈。点击曲线可同步定位画面和游标。

## 资源隔离示例

[写盘与导出](../xsquare_data/recording/workers.py)分属独立子进程。写盘进程接收分批传输的样本，收尾时执行 `fsync` 并核对字节数。导出进程以较低的 CPU 调度优先级逐条生成 CSV 和 MP4。在装有 `ionice` 的 Linux 上，导出还使用空闲 I/O 优先级。后台导出时可以继续录制，有 4 条待处理时需先等待。失败时保留临时数据，排除故障后可点「重试转换」。关机前确认转换完成且无失败项。

以下仅为桌面机 **.203** 的 systemd 用户服务示例。文件可放在 `~/.config/systemd/user/xsquare-data-collection.service.d/resources.conf`。

```ini
[Service]
Environment=XSQUARE_WRITER_CPUS=8
Environment=XSQUARE_EXPORT_CPUS=10,11
```

这两个变量分别限制写盘进程和导出进程（含 FFmpeg），不会给整个服务绑核，也不改变原厂控制进程的亲和性。**其他工位和轮式机型请勿照抄核号。** 根据本机拓扑和服务允许的 CPU 列表选择，避开厂商保留核心。未设置时子进程继承原有亲和性，指定超出允许范围的 CPU 会导致相应子进程启动失败。

## 桌面真机复现

**四路原时钟版本的验证范围见下文。** 其他轨迹、不同负载、接触过程及制动效果仍需单独验证。复现使用左右从臂六轴及两路夹爪的实测反馈。原厂回零与轨迹执行分开计时，视频倍速不改变实机速度。

### 复现模式

同时包含左右从臂末端位姿的 30 Hz 记录默认使用「末端位姿」，可手动切换到「关节角度」。缺少末端位姿的旧记录仍使用关节角度。切换选项不会驱动设备。两种方式共用同一条对齐、裁剪后的时间轴和左右夹爪目标。额外保留的 raw 数据不参与复现。

末端位姿模式使用原厂 `x2robot_action_dispatcher_cpp`。程序从本机 `desktop_client-robot_client-1` 的镜像启动临时实例，禁用网络、共享 IPC 和设备访问。线上推理分发器保持原配置。实测原厂四元数队列按固定周期取点，因此临时实例使用 `control_dt=1/30`，关闭队列衔接混合。仅接受原始 30 Hz 时间轴。每侧一次提交全部 XYZ、四元数 XYZW 和夹爪，左右共用时间戳。分发器准备失败时不回退到逐帧 SDK 调用。

SDK 负责申请控制和切换末端模式。独立实例输出经现有复现进程逐帧核对，按首帧时钟和原始纳秒偏移放行。原厂 ROS 控制器接收 `/{left,right}_arm_cartesian_controller/pose_cmd` 和 `/{left,right}_gripper_controller/commands`。每帧保留一次容器发布回执。机器人一侧不缓存整段轨迹，停止复现后私有队列不能继续向机器人发指令。界面耗时统计从首帧到末帧的 ROS 发布完成时间，实际机械运动仍需依据反馈判断。

关节路径检查覆盖示教时记录的关节轨迹。原厂末端控制器在线解算的关节路径可能不同。末端模式目前仅完成离线验证，实机切换、持续 30 Hz 应答和实际跟随效果尚未验证。下文的四路实测结果仅适用于关节模式。

### 复现前检查

- `XSQUARE_ROBOT_HOME` 默认为 `~/.config/xsquare-robot`。核对其下的 `config/desktop.json`、`config/local/desktop.local.json`、`config/local/workcell.local.json` 和 `config/local/desktop.local.urdf`。这些设备配置与仓库根目录下的采集配置分开管理。核对主机名、设备序列号、装配、控制器、ROS 容器及运动授权。
- 用 `.venv/bin/python -m xsquare_robot.desktop.model status` 查询碰撞检查服务。若未运行，核实配置后使用同一命令的 `start` 子命令启动。缺少公共包、工位配置、控制权或有效的碰撞检查结果时，禁止复现。
- 录制期间不能进入回放。请先保存或放弃本条。转码期间可以回放已导出的记录。点击「真机复现」后，程序退出本任务的遥操作（可能回位），确认空闲后再申请 SDK 控制权。其他会话不会被强制中断。复现结束后点「返回采集 · 回零并恢复遥操作」会回零并恢复跟随，不自动录制。「仅返回页面」不会启动遥操作。先用「视频回放」核对记录、工件、负载和路径。清空从当前位置到记录起点及后续整段轨迹的运动范围，确认实体急停可用并有人看护。

### 启动、原厂回零与停止

**单击「真机复现」即发起预检和执行，无需长按或二次确认。** 网页收到启动回复后立即发送首次心跳，首个心跳到达前不接管或运动。首次等待使用浏览器请求超时，开始后仍使用 web_heartbeat。独立复现通过 /application/request/task_operation 启动一次原厂 TASK_TYPE_HOMING 任务，通过 /realtime_controller_manager/is_robot_at_home 和空闲状态确认。退出遥操作已确认回零时复用该结果，未确认则不自动重试。请清空主从臂和夹爪运动范围。回零后核对首帧偏差及路径，从第 1 帧跟踪，不生成回首帧的过渡轨迹。

[桌面复现代码](../xsquare_data/desktop/motion.py)的 `match_start` 分阶段核对反馈。下表列出 [config/replay_limits.json](../config/replay_limits.json) 中的字段，单位为弧度。

| 检查阶段 | 每个关节允许的最大偏差 | 每个夹爪允许的最大偏差 |
|---|---|---|
| 运动前，复核当前姿态相对规划时实测姿态的漂移 | `desktop.preflight_drift_rad` | `desktop.preflight_drift_rad` |
| 原厂回零后与记录首帧比较 | `tracking.initial_rad` | `desktop.gripper_initial_rad` |
| 运动中，反馈相对上一条指令 | `tracking.moving_rad` | `tracking.moving_rad` |
| 终点 | `tracking.final_rad` | `tracking.final_rad` |


设置 `XSQUARE_DESKTOP_FOUR=1` 后，由 SDK 管理控制权，原厂 ROS 2 双臂和两只夹爪控制器使用同一个单调时钟。视频、关节、夹爪和位姿均使用[共享 30 Hz 时间轴](../README.md#统一-30-hz-时间轴)。源数据保存在 raw 目录。按相对首帧的纳秒偏移执行，双臂和夹爪逐帧使用对齐后的目标。夹爪闭合负零偏仅在原有容差内归零。

桌面原始时间戳复现前，`trajectory.adjacent_target_rad` 限定相邻两帧目标的最大角差。运动中，`tracking.moving_rad` 限定实测反馈与目标的最大角差。两者均以 rad 为单位，独立配置。

程序按本机 URDF 和 MoveIt 参数核对目标。四路复现不拟合关节、不将夹爪动作分摊到相邻帧、不拉长时间轴。原始目标无法通过现有检查时会报告原因并停止。

桌面 30 Hz 记录的每帧只发布一组四路目标，按首帧时钟加原始偏移调度。不插入额外指令。反馈超差时停发并确认停稳，不等待后续补发，也不顺延时钟。无法确认停稳、通信异常或发布结果不明时可能请求急停。完成提示按第一帧到最后一帧的 ROS 发布时间计算，不计准备、原厂回零和终点确认。系统调度和通信会产生抖动。

所有下发路径均检查双臂与夹爪的组合姿态。空场景下的长路径在工具容器内用同版 MoveIt 模型批量计算，在线服务检查首尾和每 128 个样本，场景有障碍物时使用逐点服务。每次都重新核对实时反馈和配置。MoveIt 在指令点之间加密采样，离散检查仍可能漏检，且无法覆盖未建模障碍物和动态接触。异常恢复、离线演示、跨机型记录和存在阻断性告警的轨迹不得用于复现。

准备或执行中，再点「停止复现」或按 `Esc` 可请求停止。页面失焦、隐藏、离开、心跳超时或反馈异常也会中止后续下发。**已下发运动指令后中断可能触发原厂急停。** 请现场确认停稳及急停状态，网页停止不能替代实体急停。

离线测试可运行 `python3 -m unittest tests.test_desktop_motion -v`。

### 原始时钟测试（无运动）

在数采仓库运行 `python3 -m xsquare_data.playback.source_clock /路径/episode_000004`。程序读取从臂四路 CSV，要求原始纳秒时间戳逐条一致，以首帧为零点，按绝对截止时间等待。每帧将双臂及两只夹爪共 14 个原始数值合并，发送给进程内的本地套接字，逐帧核对数据和顺序。输出包含总时长、接收延迟和超过 5 毫秒的帧数。测试不连接控制器，不能用于证明 SDK 或电机支持该速率。

### 连续录制的回零流程

数采服务启动时在工具容器中预热常驻 ROS 2 示教节点，仅订阅状态并建立任务客户端。首条从空闲启动时请求全身回零。连续录制时，原厂退出示教会执行主从臂回零。只有同一进程观察到本轮全身回零完成、设备稳定空闲，才在一秒内发送一次不重复请求回零的启动指令。仍需确认双侧重力补偿和从臂跟随后才录制。未确认回零、通信中断或超时均不自动重发运动请求。用服务日志中的 teach status、stop、resume 和 start 查看耗时。
