# ROS 2 双臂及夹爪隔离实验

实验只使用 `mock_components/GenericSystem`、`mock_` 开头的关节名、`/clock_lab_mock` 命名空间和 localhost 独立域 181。没有物理硬件插件、实机控制权、使能或切换实机模式的入口。实验程序不由数采网页调用。

## 三种对照

| CLOCK_LAB_MODE | 双臂 | 两只夹爪 |
| --- | --- | --- |
| forward（默认，旧对照） | JointTrajectoryController | 位置转发模拟，提前 6 ms |
| topics | 两个 JointImpedanceController | 两个 GripperImpedanceController |
| jaws | JointTrajectoryController | 两个 GripperImpedanceController |

后两种使用安装环境中的原厂阻抗控制器插件，夹爪命令为弧度。模拟硬件回显命令，不能模拟电机、负载或夹持力。topics 使用简化关节模型和实验机的管理器限位设置，未复现原机控制器链路、保护、接管及断连行为。jaws 使用 12 个模拟从臂关节，真实轨迹控制器还包含主臂。原厂桌面配置中能看到轨迹控制器和两只夹爪在回零时共同启用，未找到独立的关节回放配置。不能将回零模式当作复现接口。

## 复测

在独立测试目录准备由 `xsquare_data.playback.source_clock.frames` 返回的二进制 packet，按顺序拼成 `frames.bin`。需要相同的 ROS 和原厂插件环境，且独立域中没有其他节点。每次实验保留单独的输出文件。

```bash
export ROS_DOMAIN_ID=181 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset CYCLONEDDS_URI ROS_STATIC_PEERS ROS_DISCOVERY_SERVER ROS_LOCALHOST_ONLY
CLOCK_LAB_MODE=topics CLOCK_LAB_SMOKE=1 python3 launch.py
CLOCK_LAB_MODE=topics python3 launch.py
mv measured.npz topics.npz
CLOCK_LAB_MODE=jaws python3 launch.py
mv measured.npz jaws.npz
CLOCK_LAB_MODE=jaws CLOCK_LAB_ALIGNMENT=1 python3 launch.py
mv measured.npz aligned.npz
for run in topics jaws aligned; do
    python3 verify.py "$run.npz" /path/to/episode
    python3 measure.py "$run.npz"
done
```

`q` 保存原始反馈，`targets` 保存模拟输入，`actual` 保存模拟反馈。录制顺序为左臂、左爪、右臂、右爪，控制器顺序为左臂、右臂、左爪、右爪。验证按名称对照四份原始 CSV。早期无 names 字段的结果通道错位，不可复用。后两种实验仅对模拟副本中的右 J3 单点重复采样异常做按时间线性插值，并将闭合零偏在 −0.03 到 0 rad 内的夹爪反馈映射为 0。没有改写原始文件或拉伸时间。位置差分校验不能替代动力学检查。

## sample switch 的一次实验

10,295 个时间戳共 51.610207573 秒。右 J3 仅更改第 6254 帧（从 0 计）。该记录左侧几乎静止，无法测出左侧跟随延迟。14 通道另以不同幅度的合成信号测试。下表统计右夹爪经过 0.3 rad 的 12 个时刻，最大调度延迟覆盖所有发送批次。

| 模拟输入 | 右臂整体拟合延迟 | 右爪过阈值延迟 | 最大发送迟到 |
| --- | ---: | ---: | ---: |
| 四路 Topic | 46.5 ms | 5.68–10.77 ms | 32.68 ms |
| 整轨与双爪 | 0 ms | 6.27–6.99 ms | 27.14 ms |
| 整轨与双爪，模拟夹爪提前 6.5 ms | 0 ms | 1.99–2.61 ms | 58.94 ms |

拟合分辨率为 0.25 ms。0 表示拟合最优值落在零点。提前量仅供模拟对照，不能用于真机标定。最后一组有 46 批发送迟到超过 5 ms，不能据过阈值结果推断每帧都已按时执行。

## 24 轴 Action 与夹爪的联合验证

`CLOCK_LAB_MODE=action` 使用 24 轴模拟控制器、12 个非零主臂初值、只包含 12 个从臂关节的 FollowJointTrajectory 目标和两只原厂夹爪插件。独立进程只取消预先分配给本次测试的 UUID。夹爪与轨迹共享时间原点，迟到时跳过已过期的夹爪样本，不连续补发。测试没有为夹爪预设提前量。镜像环境需把包含 `xsquare_data` 的项目根目录加入 PYTHONPATH。

在前述隔离环境中，从本目录逐个执行测试。每次都会新建模拟硬件。

```bash
export CLOCK_LAB_MODE=action
for case_name in smoke cancel disconnect client_loss guarded_loss full; do
    CLOCK_LAB_CASE="$case_name" python3 launch.py || exit 1
done
python3 verify.py action.npz /path/to/episode
python3 measure.py action.npz
```

- smoke 验证各通道的合成信号，cancel 和 disconnect 分别模拟操作员取消和会话失效。
- client_loss 故意让模拟发送子进程提前终止，观察原有目标是否继续执行。guarded_loss 增加独立进程，发送端退出后请求按 UUID 取消并检查模拟关节反馈。取消测试未覆盖整机掉电、监护进程丢失、真实制动距离或 ROS 网络分区。
- full 读取本目录 frames.bin。保存的 indices 是实际发送的夹爪样本编号，不能用轨迹点总数代替发送次数。末帧下发时刻、Action 返回成功时刻、机械臂到位时刻是不同指标。

这里只验证通信、模拟反馈和异常处理。实验不会修改 ROS 实机参数，也没有接入网页真机按钮。当前桌面版原厂 manager.conf 将整轨控制器与两只夹爪同时启用的配置用于回零。SDK 关节控制使用左右独立控制器，不能直接沿用它的接管和释放逻辑。未经验证的回零模式不能作为自定义轨迹控制权入口。
