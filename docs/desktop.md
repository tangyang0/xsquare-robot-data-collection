# 桌面双臂采集

桌面机独立运行一个只读采集服务，监听本机 `127.0.0.1:18127`。用已有的主臂或控制台操作机器人。采集页不接管控制、回零、切换模式或向关节发指令。与 Quanta X1 Pro 使用不同的数据根目录。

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

默认写入 `~/xsquare_desktop_data`，可通过 `--data` 指定独立目录。默认 7 路，启用主臂后 11 路，再加末端位姿共 13 路。若配置与实际不符请先修正话题与关节名。程序不提供桌面实机动作复现。
