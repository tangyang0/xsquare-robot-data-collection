# 桌面双臂采集

桌面机默认运行只读采集服务，监听本机 `127.0.0.1:18127`。用已有的主臂或控制台操作机器人。采集页不接管控制、回零、切换模式或向关节发指令。与 Quanta X1 Pro 使用不同的数据根目录。

## 配置

如果已有 X Square Robot Console 的 `config/local/desktop.local.json` 或 Quanta Codex Control 的 `config/desktop.local.json`，可通过 `--config` 直接指定。要求配置包含 `camera_topics.front`、`left`、`right`。没有配置则执行 `cp desktop.example.json desktop.local.json`，替换全部示例话题。不要复用其他工位的设备标识。

1. 运行 `docker ps --format '{{.Names}}'` 查看容器。只有一个 tools 容器时可自动匹配，否则填写 `containers.tools`。如填写 hostname，启动时将核对当前主机名。
2. 在工具容器中加载 `/opt/xr/bot/setup.bash` 后，用 `ros2 topic list -t` 核对三路 sensor_msgs/msg/CompressedImage（JPEG）、sensor_msgs/msg/JointState。相机配置必须是三个不同的绝对话题。
3. 默认读取 `/joint_states`，按名称拆出两组六轴关节、左右夹爪。反馈顺序可变化，缺字段不会填零。默认识别 left_arm_joint1 至 left_arm_joint6、left_arm_gripper 及右侧对应名称。自定义映射时使用 joint_names.left_arm、right_arm、left_gripper、right_gripper 数组。优先使用控制台配置里的 arms.left.joint_names 和 arms.right.joint_names。
4. 仅在存在这些数据时配置可选项。指定 `master_joint_topic` 可启用聚合主臂反馈，默认名称增加 master_ 前缀。指定 `pose_topics.left` 及 `pose_topics.right` 两个 PoseStamped 话题可采集末端位姿。配置的每一路都必须有数据。默认相机最低频率为 27 Hz，可根据真实设备设置 min_camera_hz。

## 启动

```bash
python3 desktop.py --config desktop.local.json --check
python3 desktop.py --config desktop.local.json
```

在机载浏览器打开 http://127.0.0.1:18127/ 。其他电脑可使用 `ssh -N -L 18127:127.0.0.1:18127 <桌面机器人SSH别名>`，再打开相同地址。页面只接受本机来源，不要开放公网端口。

输入任务名，等待采集流就绪后点「开始录制」。完成后点「停止并保存」，或直接「放弃本条」。R 和 S 在输入框外生效。单击放弃会清除当前临时数据。转码完成后点「数据回放」，可拖动时间轴、逐帧查看，检查最后两秒。没有主臂时只显示从臂。

默认写入 `~/xsquare_desktop_data`，可通过 `--data` 指定独立目录。默认 7 路，启用主臂后 11 路，再加末端位姿共 13 路。若配置与实际不符请先修正话题与关节名。默认启动方式不加载运动接口。

## 桌面真机复现（实验性，未做实机验证）

在桌面机上使用已安装的 [X Square Robot Console](https://github.com/tangyang0/xsquare-robot-console/tree/e752530d96c224d02590c85153e6b2b711f6232f) 的 Python 环境。这里使用桌面端原生反馈、SDK 传输和工位检查接口。普通采集不依赖这个仓库。路径必须指向可信的本地源码。

1. 按控制台桌面机说明核对实机序列号、主机名、装配 URDF、两臂安装位置、控制器和 ROS 容器。确认桌面 MoveIt 工位服务已运行，配置与现场一致。缺少 `config/local/desktop.local.json`、`workcell.local.json` 或有效的桌面运动授权时会拒绝执行。
2. 停止已有的只读数采服务，使用下面的方式启动。若控制台目录不同，请修改第一行。服务只监听本机，启动、查看历史和播放视频均不发送运动指令。

```bash
CONSOLE="$HOME/xsquare-robot-console"
"$CONSOLE/.venv/bin/python" desktop.py \
  --config "$CONSOLE/config/local/desktop.local.json" \
  --motion-console "$CONSOLE"
```

3. 打开「数据回放」选择已完成的桌面记录，先用「视频回放」核对工件和路径。释放其他程序的控制会话，人工核对双臂和夹爪的起点。点击「真机复现」进行预检，只读检查会临时占用本地互斥锁。不得在机器人运动时调整现场。
4. 现场确认路径、负载、工位及实体急停，人员离开运动范围。持续按住执行键超过 1.5 秒，系统重新获取独占锁、核验记录和工位并重新检查轨迹，通过后才尝试进入 SDK 关节控制模式。长轨迹的检查需要时间，松开即取消。不会自动回零或抢占原控制者。
5. 松开、页面失焦、连接中断或反馈异常会中止后续下发。已经发出指令时，中断会请求原厂急停。**软件无法保证即时制动，现场必须具备独立急停和安全防护。**

### 执行范围

- 输入为从臂左右六轴及两路夹爪反馈，采用标准关节名、弧度与同一 ROS 时钟。四路共同时间段以外的样本不参与执行。无需轮式机型的头部、底盘、升降或主臂数据。离线演示数据、跨机型记录、异常恢复记录及带未解决告警的轨迹会被拒绝。
- 规划共用限速时间轴，按 20 Hz 依次发送同一周期的四路目标。SDK 调用不是硬件原子同步。限速会改变时长。默认遵守桌面普通任务夹爪行程上限，取 0.31 rad 与工位 `grip_max` 的较小值。反馈低于 −0.002 rad 或高于配置上限会被拒绝。
- 实际反馈和首点的每轴误差不得超过 0.008 rad。核对关节和 TCP 速度、控制器、心跳与跟踪误差。MoveIt 检查包含两臂和夹爪的组合姿态，并在指令点间加密采样。离散检查无法保证连续无碰撞，也无法覆盖未建模的障碍物或动态接触。
- 以 `python3 -m unittest test_desktop_motion -v` 运行纯离线执行测试。模拟通过不代表实机安全。未在目标硬件上验证控制延迟、夹爪标定或制动效果。
