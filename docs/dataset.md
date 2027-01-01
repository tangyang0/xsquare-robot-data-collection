# 任务统计与 LeRobot v3 导出

在仓库根目录使用 Python 3.12，指定包含日期目录的数据根目录。在离线机器上使用数据副本即可。工具读取已保存的 Episode，不访问机器人控制接口，不上传数据。

新记录中左右主臂夹爪只保存开度 position 和原有时间、质量等元数据。raw 和 30 Hz CSV 均省略这两路的 velocity 与 effort。LeRobot 合并新旧记录时也不将四个占位字段作为训练特征，旧文件在 xsquare_originals 中原样保留。主从臂关节和从臂夹爪字段不变。

## 质量报告

```bash
python3 -m xsquare_data.tools.dataset stats ~/xsquare_desktop_data \
  --profile desktop --task "sample switch" --output report.html
```

省略 `--task` 汇总所有任务，每个任务单独统计。省略 `--output` 打印摘要，指定 `.json` 导出机器可读的明细。日期按文件夹计算，`--start 2027-01-01 --end 2027-01-02` 含首尾两天。轮式机改用 `--profile wheeled` 并提供机载数据根目录。

报告按各条记录的原始时长求和，统计对齐帧数、质量提示、缺失样本和主从臂关节与夹爪位置分布。位置基于 30 Hz 对齐 CSV 的有效样本，使用总体标准差。只汇总采集和对齐质量，视频解码完整性可另用 `python3 -m xsquare_data.tools.inspect_episode 记录路径 --video` 核对。

成功率需要人工标注。可用 `--labels labels.json` 读入以下格式，分母仅包含已标注的记录。示例值仅作格式演示。

```json
{
  "2027-01-01/sample switch/episode_000001": true,
  "2027-01-02/sample switch/episode_000001": false
}
```

## 导出一项任务

单独安装导出依赖，保留原数采环境。目标目录必须尚不存在。

```bash
python3.12 -m venv ~/.venvs/xsquare-export
~/.venvs/xsquare-export/bin/python -m pip install -r requirements-export.txt
~/.venvs/xsquare-export/bin/python -m xsquare_data.tools.dataset export ~/xsquare_desktop_data \
  --profile desktop --task "sample switch" --output ~/datasets/sample-switch-v1
```

默认合并所选机型同名任务的所有日期。可以加日期范围，或者重复指定 `--exclude "2027-01-02/sample switch/episode_000009"` 排除明确选中的条目。缺失必要数据时报告来源，不填零或静默跳过。训练帧基于正式对齐数据。已有 raw 随包复制，移出区和待转码目录不参与导出。每个来源目录对应一次 `save_episode()`，每天从 1 开始的同名编号各自独立。输出的 `meta/xsquare_sources.json` 保存新索引与原路径、原时间戳、帧数、告警的对应关系。LeRobot v3 可以把多个 Episode 放在同一个视频或 Parquet 文件内。

单任务、多任务和自选记录默认使用 4 个工作进程，按 Episode 并行归档、解码三路视频和计算图像统计。主进程按选定顺序合并数值、索引和统计，直接复用原始 MP4。若工作进程异常退出或资源不足，程序会改用 2 个进程，从尚未合并的第一条继续，复用已完成的原始文件副本。再次失败或发现数据错误时会报告错误，不发布残缺的数据集。已启动的导出沿用启动时的版本。

## 合并多个任务

重复传入 `--task`，同机型的多个任务会写到同一数据集。每条 Episode 保留原任务名。若某个任务没有匹配记录，工具会指出该任务，避免无意漏选。

```bash
~/.venvs/xsquare-export/bin/python -m xsquare_data.tools.dataset export ~/xsquare_desktop_data \
  --profile desktop --task "sample switch" --task "pick cube" --output ~/datasets/multi-v1
```

## 自选 Episode

少量记录可以重复指定 `--episode`。批量筛选时，用 UTF-8 文本文件列出相对于数据根目录的路径，每行一条。路径要包含日期和任务名，同一编号可在不同日期重复出现。

```bash
~/.venvs/xsquare-export/bin/python -m xsquare_data.tools.dataset export ~/xsquare_desktop_data \
  --profile desktop --episode "2027-01-02/sample switch/episode_000001" \
  --episode "2027-01-03/pick cube/episode_000003" --output ~/datasets/picked-v1

~/.venvs/xsquare-export/bin/python -m xsquare_data.tools.dataset export ~/xsquare_desktop_data \
  --profile desktop --episode-list selected.txt --output ~/datasets/picked-v2
```

自选时不要传入 `--task`。命令行的记录排在清单之前，重复路径只保留首次出现的位置。若有记录不存在、机型不符或不在日期范围内，导出会报错。将上述命令中的 `export` 换成 `stats` 并将输出改为 `--output review.html` 即可先看同一批记录的质量报告。

## 导出字段

| 字段 | 内容 |
|---|---|
| observation.state | 14 维从臂位置反馈 |
| action | 同帧 14 维主臂位置反馈，作为示教动作代理 |
| observation.images.* | 正面或头部、左腕、右腕三路 RGB 视频，30 FPS |
| task | 原任务名 |
| observation.position | 主从臂及夹爪位置的 float64 副本 |
| observation.velocity、observation.effort | 关节和夹爪速度、驱动力或力矩，保留传感器单位 |
| observation.end_pose | 已采集末端的 XYZ 和四元数 XYZW |
| observation.auxiliary | 其余数值，如轮式底盘里程计、头部与升降位置、力传感器 |
| observation.source_ns | 每路对齐时间 |
| observation.raw_source_ns、observation.raw_source_end_ns | 每路用于对齐的原始采样时间区间 |
| observation.received_ns、observation.received_end_ns | 对齐区间两端的接收时间 |
| observation.raw_frame、observation.quality | 相机原始帧号、各路质量码 |

附加字段按整批源文件的列并集生成，整批没有的列不会生成。每个字段的列顺序见 `meta/info.json` 中的 `features[字段名].names`。时间戳为 int64 纳秒，连续数值在 Parquet 中为 float64。每个扩展字段有同形状的有效性标记，例如训练时读取 `observation.effort` 需同时使用 `observation.valid_effort`，1 表示有效，0 表示缺测，缺测位置的占位零不能作为实测值。质量码映射见 `meta/xsquare_sources.json`。

训练视频直接使用原有 30 FPS H.264 MP4，每条记录每个视角独立一个文件。解码仅用于核对帧和计算图像统计，不做二次编码。格式、帧数或时间轴不匹配会报告错误。每条记录还原样复制到 `xsquare_originals/episode_XXXXXX/`，包含导出前的 MP4、对齐 CSV、episode.json 和已有的 raw 目录。原表中的坐标系名、图像格式等文本可在此查阅。导出包与采集目录相互独立。包内训练视频与原件优先通过硬链接共享磁盘空间，编辑其中一个也会影响另一个。文件系统不支持硬链接时会额外复制。未采集或已清理的高频样本无法从 30 Hz 数据还原。

标准 observation.state 与 action 均为 float32，按左臂六关节、左夹爪、右臂六关节、右夹爪拼接，保留 CSV 单位。要求同一数据集的各条记录关节列顺序和相机分辨率一致。轮式底盘、升降、头部动作和末端位姿均未写入动作向量。使用末端遥操作采集时，主臂反馈与从臂关节目标含义不同，训练和部署时应核对动作定义。导出不根据质量告警推断任务成功，也不自动选择成功样本。
