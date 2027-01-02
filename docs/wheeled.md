# Quanta X1 Pro 示教采集

在主臂机浏览器打开 <http://127.0.0.1:18125/>。主臂机提供本地操作页面，机载端负责采集、写盘和导出。机载服务仅接受指定地址的 TLS 请求并检查共享令牌。启动服务、开始采集任务和视频回放均不占用控制权，也不发送运动指令。

**轮式真机复现仅做过离线验证。** 现场需要手动对齐双臂和夹爪的记录起点，并核对头部、升降和底盘姿态。

## 初次安装

在运行复现的机载端安装公共包后，从仓库根目录构建时间选择程序。

```bash
mkdir -p bin
c++ -std=c++17 -O3 xsquare_data/playback/timing.cpp -o bin/replay-clock
```

在机器人和主臂机上分别将项目放到 `~/xsquare-robot-data-collection`，以可使用 Docker 的普通用户运行。在两端分别将 [配置模板](../config/wheeled.example.json) 复制为仓库根目录下的 `wheeled.local.json`，填写机器人及主臂机 IPv4 地址和原厂绑定列表的完整设备标识。不要把示例标识用于实机。两端均需原厂 ROS 2 和 Docker 环境。机器人端需要 `ex001-sdk_server-1` 容器和带 libx264 的 FFmpeg。主臂端需要 `ex001_master-teleoperation-1` 容器。不同固件先检查容器、关节命名、话题及协议。

在机器人端项目目录初次生成本地证书和共享令牌。已有部署请沿用原配对材料，勿覆盖。仅通过可信渠道将 `robot.crt` 和 `secret` 复制到主臂端项目目录，私钥只保留在机器人端。

```bash
umask 077
IP=$(python3 -c "from xsquare_data.site_config import wheeled; print(wheeled()['robot_ip'])")
test ! -e robot.key && test ! -e robot.crt && test ! -e secret &&
openssl req -x509 -newkey rsa:3072 -nodes -keyout robot.key -out robot.crt -days 365 -subj /CN=robot-recorder -addext "subjectAltName=IP:$IP" &&
openssl rand -hex 32 > secret
```

机载端使用数采自己的 Python 3.12 虚拟环境。运行 `python3.12 -m venv .venv` 和 `.venv/bin/python -m pip install /path/to/xsquare_robot_core-0.1.1-py3-none-any.whl -r requirements-motion.txt`。将本机核验过的硬件配置放入 `$XSQUARE_ROBOT_HOME/config/wheeled.json`，设备根目录默认为 `~/.config/xsquare-robot`。使用 `.venv/bin/python robot.py` 启动。

主臂端运行 `python3 leader.py`。两个进程分别负责采集和浏览器交互，均不依赖 Robot Console。页面统一提供录制、视频回放和真机复现。机载端缺少公共模块时，复现被禁止，录制与视频回放仍可用。

两端均按需手动启动，不设开机自启。如使用用户服务，先退出前台进程，再将 `deploy/quanta-recorder.service` 和 `deploy/quanta-capture.service` 分别复制到机载端和主臂机的 `~/.config/systemd/user/`，执行 `systemctl --user daemon-reload`。仅在隔离控制网段部署，不要映射到公网。

机载端使用 [quanta-recorder.service](../deploy/quanta-recorder.service)。

```bash
systemctl --user start quanta-recorder
systemctl --user status quanta-recorder
```

主臂机使用 [quanta-capture.service](../deploy/quanta-capture.service)。

```bash
systemctl --user start quanta-capture
systemctl --user status quanta-capture
```

两端应部署同一版本的完整仓库，保留 `xsquare_data/`、`web/` 和 [config/replay_limits.json](../config/replay_limits.json)。两端的[复现参数](../README.md#真机复现参数)应一致。地址发生变化后需更新机器人证书。

## 采集任务与单条录制

1. 核对目标机器人绑定、供电、急停、头部、升降和底盘姿态。输入任务名，点击「开始采集任务」。名称随即锁定。此时不启动遥操作。
2. 清空主从臂和夹爪运动范围，安排现场急停看护。点击「回零并录制」或在输入框外按 `R`，机载端才为本条申请互斥控制。**每条都回零**。如果本任务的上一轮示教仍在运行，先结束该轮遥操作，再核实主臂回零保持，启动带回零的主从末端位姿遥操作和双侧重力补偿。SDK 或推理任务占用时，请在原控制端处理。
3. 等待从臂原厂到位信号、主从臂零位、双侧重力补偿和固定姿态通过检查，看到「正在录制」后再示教。准备期间点「取消录制准备」只能取消后续步骤，已发出的动作不会撤销。
4. 点「停止并保存」或按 `S` 将本条送入后台导出。点「放弃本条」会永久删除本条临时数据。两者均释放单条控制锁，**遥操作仍保持**。下一条再次点「回零并录制」。
5. 最后一条保存或放弃后，点击「结束任务 · 退出遥操作」。确认设备已空闲、任务名已解锁。退出时可能回位，关闭网页不能代替结束任务。

### 姿态变化与异常处理

- 首条录制前记录本次任务的姿态基准。头部或底盘朝向偏移超过 1°、升降超过 5 mm、底盘位置超过 1 cm 时会提示。若沿用原姿态基准，先恢复原姿态。若要采用新姿态，等待导出完成，确认双臂、夹爪和机身静止，核对页面提示后点「回零并录制」。系统会更新姿态基准再回零，任务名不变，旧数据保留。
- 主臂模式 0 表示未指定，10 表示回零模式，两者都不能作为示教就绪的依据。主臂尚未释放时不要强行拖动。**不要在主臂机调用 `/realtime_controller_manager/is_robot_at_home`**，现场曾因此发生原厂主臂管理进程崩溃。仅从臂使用其本机到位服务。
- 保持控制页面在线。采集循环正常运行时，控制页失联超过 30 秒、必要数据流或主臂数据中断超过 1 秒、可用空间低于 4 GiB，均会触发自动结束录制并标记异常。全部断流另有 1.5 秒超时。自动保存不保证退出遥操作，断电或进程挂死也无法保证保存成功。
- 已保存的记录可在导出空闲时点「移出最近保存的一条」，移入机载端 `~/quanta_data/.excluded/YYYY-MM-DD/任务名/`。文件仍占用空间，编号可复用。请在下次开始新任务前操作。

## 机载写盘、导出与资源隔离

[写盘和导出](../xsquare_data/recording/workers.py)分别在机载端的独立子进程中运行。录制时批量传输样本，写盘结束时执行 `fsync` 并核对字节数。保存后，导出队列逐条生成 CSV 和 MP4，核对样本数和视频解码帧数后才发布正式目录。导出期间可继续录制，待处理达到 4 条时暂停新录制。

导出进程降低 CPU 调度优先级，Linux 安装了 `ionice` 时还使用空闲 I/O 优先级。如需限制 CPU，仅在机载端 `quanta-recorder.service` 的用户服务配置中按需设置 `XSQUARE_WRITER_CPUS` 和 `XSQUARE_EXPORT_CPUS`，分别作用于写盘进程和导出进程（含 FFmpeg）。未设置时继承原有亲和性。请按本机拓扑、服务允许的 CPU 列表和厂商保留核心选取，**不要照抄桌面 .203 的核号，也不要把配置加到主臂机服务**。

导出失败会保留临时数据。检查磁盘空间、FFmpeg 和子进程配置，待录制和导出空闲后点「重试未完成的转换」。重启时服务会尝试恢复已写入的完整样本，异常恢复的记录需要人工复核。关机前确认待导出为零且无失败项。

## 保存格式 v2

机器人上的目录为 `~/quanta_data/YYYY-MM-DD/任务名/episode_000001/`。同日同名续号，换日从 1 开始。放弃未保存的录制不占号，待导出记录保留编号，已移出的记录不占号。同一编号再次移出时，系统给隐藏目录中的新副本加后缀，保留之前的副本。完整记录包含 22 路数据，共 26 个文件。

- `episode.json` 汇总任务、时长、固定姿态基准 reference、数据流映射 files、质量告警 warnings 和统计 stats。每路提供样本数、有效频率、最长帧间隔和首尾时间戳。质量信息合并在本文件中。
- `videos/` 下有 head、left_wrist 和 right_wrist 三路 MP4 及同名 CSV。视频为 H.264 有损编码，标准输出为 30 FPS。勾选保留原始数据后，原始帧及采样记录另存 raw 目录。时间对齐以 CSV 的 frame（从 0 开始）和 source_ns 为准。
- `leader/` 和 `follower/` 以 left、right 区分左右臂。arm.csv 记录各关节位置、速度和 effort，arm_pose.csv 保存末端位置（米）和四元数（xyzw），gripper.csv 记录夹爪数据。从臂还包括 wrench.csv（局部坐标）和 wrench_world.csv（世界坐标）的六维力与力矩。
- `robot/` 包含 head.csv、lift.csv 和 odometry.csv。里程计保留位姿、速度和协方差。

各路按原采样频率独立记录。time_s 从最早的样本开始计秒，source_ns 是消息头的纳秒时间戳，received_ns 是机载接收时间，frame_id 表示原坐标系。关节角度用弧度，升降高度用米。建议用文本方式导入 19 位纳秒时间戳，避免表格软件舍入。没有插值或训练动作标签。

机器人端需要 `bin/ffmpeg` 或系统 PATH 上的 FFmpeg（含 libx264）。运行 `python3 -m xsquare_data.tools.inspect_episode 录制目录 --video` 可核对表格行数并完整解码视频。命令 `python3 -m xsquare_data.recording.export_episode 旧目录 新目录` 只用于转换本机旧版 22 路数据库，新目录必须不存在，旧目录保持不变。

## 命名与时间戳

`topics`、`files` 和 `stats` 共享同一组英文键。head_camera、left_wrist_camera、right_wrist_camera 代表图像，head_joint_states、lift_joint_states 和 odometry 代表头部关节、升降和底盘里程计。ROS 话题路径和已有文件相对路径不变。旧版数据可用 `python3 -m xsquare_data.tools.migrate_names 数据根目录 备份目录` 更新元数据并检查 CSV。迁移前请停止数采服务，备份目录应独立于数据根目录。

重复时间戳、时间倒退、非有限数值、接收中断和首尾缺失会记入质量信息。检查 stats 中的 duplicates、backwards、nonfinite_rows、max_receive_gap_ms、start_lag_ms 和 end_lag_ms。原始样本按接收顺序保留，处理异常时间戳时可参考 received_ns。

## 数据回放

在主臂机采集页点击「数据回放」或打开 <http://127.0.0.1:18125/replay>，选择已保存的记录。空格播放或暂停，左右方向键逐帧，支持 0.25、0.5、1、2 倍速和「最后 2 秒」。点击关节或夹爪曲线定位。「视频回放」只播放已保存的画面和反馈，空格键不会执行真机复现。录制时阻止新回放请求。视频只在回看时按需读取。

采用[统一 30 Hz 时间轴](../README.md#统一-30-hz-时间轴)，主相机为头部相机。实时播放受网络、解码和浏览器调度影响，检查关键动作时建议暂停逐帧查看。时间差为匹配样本时间减去基准样本时间。差值绝对值超过 100 ms 时留空。关节角由弧度转为度，夹爪保留原始反馈。夹爪与物体是否脱离、是否放稳需要人工看视频确认。

## 数据管理

主臂机和机载端需要同时更新。采集页可单独回零并开启跟随，也可勾选保留原始数据。质量分析和 LeRobot 导出使用机载端已完成的记录，导出环境按[数据集文档](dataset.md)安装在机载端，输出默认在机载端 `~/xsquare_exports`。

## 轮式真机复现（仅离线验证）

对齐记录具备双侧末端数据时默认使用末端位姿。位姿从从臂 CSV 读取，坐标系为各侧 `*_arm_neutral`。机载端通过 xsquare-robot-core 申请 SDK 控制，执行原厂双臂回零，核对起点后切换控制模式。末端模式按帧调用左右 `ArmController/SetEndPose` 和 `GripperController/SetPosition`，关节模式调用 `SetJointPositions` 和同一夹爪接口。需要机载端提供原厂回零容器 `ex001-robot_client-1` 及对应 SDK 接口。四路 RPC 依次发送，尚未测量真机同步误差。

### 离线检查记录

在项目目录下运行以下命令，将两个路径换成本地记录目录和机型配置副本。命令仅从磁盘读取数据，不连接控制服务。

```bash
python3 -m xsquare_data.playback.motion_replay /path/to/episode_000001 --profile /path/to/wheeled.json
```

预检使用左右从臂和夹爪的实测反馈，主臂仅供对照。头部、升降和底盘不参与轨迹执行。报告中 `physical_commands` 为 0，`hardware_blockers` 只列出轨迹本身的拦截项。离线模拟使用理想反馈，无法确认控制权、现场起点、碰撞、动力学、接触、抓取效果或制动距离。

### 现场前提与停止方式

- 录制时请先保存或放弃本条。转码期间可以复现其他已保存记录。当前任务的遥操作由主臂机在发起复现后退出。点击「返回采集 · 回零并恢复遥操作」可恢复跟随，点击「仅返回页面」不会启动跟随。其他控制方须释放设备。
- 网页发起复现会先请求原厂双臂回零。回零后若关节或夹爪与首帧不符，会停止复现。 头部、升降和底盘须与示教基准相符。系统没有自动避碰能力。现场需核对负载、夹爪标定、整段路径、运动范围和实体急停，并安排急停看护。
- **单击「真机复现」即发起预检和执行，无需长按或二次确认。** 视频暂停，机载端复核记录和现场状态，执行进程按需申请独占控制。条件不足时页面提示原因并禁止运动。视频倍速不改变实机速度。
- 再点「停止复现」或按 `Esc` 可取消准备或请求停止。页面失焦、隐藏、离开或心跳超时也会中止复现。**已下发运动指令后中断可能触发原厂急停。** 现场确认设备停稳并核查急停状态，网页停止不能替代实体急停。

### 复现预检的提示和拦截

- 仅当配置的闭合角为零时，才将处于 `tracking.closed_gripper_bias_rad` 容差内的历史负反馈映射到零开度。超出容差或高于开度上限的记录仍被拦截，原始 CSV 保持不变。
- 头部时间戳重复时，只有在逐行检查除接收时间之外各字段一致、无回退、姿态稳定并且条数吻合时才转为提示。主臂短间隔异常仍显示在数据质量区。复现使用从臂反馈，从臂控制流中断超过 100 ms 仍会被拦截。
- 视频、曲线及关节目标共用同一 30 Hz 时间轴。每帧按绝对时刻调度，共用桌面版的相邻目标、跟踪误差、发布时限配置。30 Hz 的差分速度和加速度只用于统计。目标不可执行或指令超时即中止，不追发。轮式实机 RPC 耗时尚未验证。
