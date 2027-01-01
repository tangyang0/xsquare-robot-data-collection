# X Square Robot Data Collection

Record and review multi-camera demonstrations on Quanta X1 Pro and desktop dual-arm robots.

面向自变量机器人的独立数采工具。图像与关节数据在机器人本地落盘，浏览器负责录制操作、质量检查和回看。工程不包含现场数据、凭据、标定文件或厂商容器。

| 机型 | 启动方式 | 采集与回放 | 控制边界 |
|---|---|---|---|
| [桌面双臂](docs/desktop.md) | `python3 desktop.py --config desktop.local.json` | 三路相机、左右臂、夹爪，支持配置主臂和末端位姿 | 默认只读。使用 `--motion-console` 启用双臂及夹爪轨迹复现 |
| [Quanta X1 Pro](docs/wheeled.md) | 机载端 `python3 robot.py`，主臂机 `python3 leader.py` | 22 路数据、姿态监测、视频和主从臂曲线 | 包含实机控制，需独立验证硬件及工位 |

**验证范围**　桌面适配使用模拟数据、模拟执行器和真实 FFmpeg 完成离线验证，尚未在桌面硬件上验收。轮式版已有真机采集记录。实机轨迹复现仅完成离线模拟，未验证现场安全。不要将软件停止当作实体急停。

## 先跑离线测试

使用 Linux、Python 3.11+ 和带 libx264 的 FFmpeg。机载 ROS 依赖由设备原有容器提供。无需连接机器人即可运行测试。

```bash
python3 -m unittest discover -v
python3 test_desktop.py --fixture /tmp/desktop-example
python3 inspect_episode.py /tmp/desktop-example/*/episode_000001 --video
```

每次生成示例时使用新的空目录。FFmpeg 不可用时媒体集成测试会跳过。开始实机采集前请阅读对应机型的配置说明。

## 数据布局

每条示教存放在一个批次的独立目录中。相机输出 H.264 MP4 和逐帧时间戳表，其他数据流按原采样频率独立写入 CSV。不同相机的帧号不保证时间相同。跨设备对齐使用 `source_ns`，`received_ns` 用于排查传输和排队延迟。

```text
episode_000001/
├── episode.json      # 任务、话题、文件映射、频率和质量告警
├── videos/           # front 或 head、left_wrist、right_wrist
├── follower/         # 左右臂及夹爪
├── leader/           # 有主臂反馈时生成
└── robot/            # 轮式机型的头部、升降和里程计
```

录制时使用临时文件。后台核对样本数及视频解码帧数后才发布正式目录。离线查看已有记录可用 `python3 inspect_episode.py <episode目录> --video`。

## 接口参考

- [X Square 官方 SDK 示例](https://github.com/X-Square-Robot/sdk_robot)
- [X Square Robot Console](https://github.com/tangyang0/xsquare-robot-console)
- [Quanta Codex Control](https://github.com/tangyang0/quanta-codex-control)

本仓库独立维护，无需复制参考仓库中的私有配置或凭据到 Git。
