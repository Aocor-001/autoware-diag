# Autoware MCAP Diagnostics

为 Autoware / Pix Robobus 提供本地 MCAP 分诊、故障复盘和图证。给 Codex 一个故障描述和录包标识，`$autoware-diag` 会定位录包、选择 CLI 命令、对齐关键消息并组织报告。也可以直接运行 CLI，获取结构化 JSON。依赖安装完成后，CLI 只读本地录包即可离线分析。

## 适用范围与限制

专项诊断按当前代码支持的 Autoware / Pix 话题、消息定义和字段语义分析。换用其他车型、Autoware 版本或话题命名时，先用 `inspect` 核对话题和 Schema，再用有人工结论的录包验证相关专项。话题存在本身不代表内容可解码；当前通用 ROS 2 解码路径支持 CDR 配合 `ros2msg` 定义，会跳过 `ros2idl` Schema。个别专项对特定消息的解析不代表通用 IDL 支持。

## 快速开始

在仓库根目录安装基础依赖。需要相机取帧、视频或俯视图时，再安装可选的媒体依赖。

```bash
python3 -m venv .venv
.venv/bin/python -m pip install -r requirements.txt
.venv/bin/python -m pip install -r requirements-camera.txt  # 可选
.venv/bin/python scripts/autoware_diag.py --help
```

在 Codex 中打开仓库，可以直接提供安全员原话。

> 使用 $autoware-diag 看一下 <车辆> 在 <日期> 的 <包名或编号>。安全员说「车刚起步就突然急刹」。请先定位事件，然后核对 AEB、规划控制和接管状态，有合适的相机帧就附图。

有故障时间时，附上时区，例如 `2026-12-05T11:26:38.288+08:00`。只想先了解录包，也可以直接提供绝对路径并要求整包分诊。Skill 从自身路径定位仓库，优先使用仓库的 `.venv/bin/python`。

### 录包查找

直接提供绝对路径，或让 Skill 在 `$HOME/.pix-mcap-cache/pix-failcase-data/<车辆>/<日期>/Mcap/` 下按车辆、日期和标识定位。多个候选包可用 `inspect` 核对实际录制时间。仍有歧义时，Skill 会列出候选并请你确认。缺少 MCAP Summary 表示摘要覆盖未知。手动调用 CLI 时传入真实文件路径。

### 手动调用

```bash
BAG=/absolute/path/to/recording.mcap
INCIDENT_TIME='2026-12-05T11:26:38.288+08:00'

.venv/bin/python scripts/autoware_diag.py inspect "$BAG"
.venv/bin/python scripts/autoware_diag.py triage "$BAG"
.venv/bin/python scripts/autoware_diag.py incident "$BAG" \
  --timestamp-iso "$INCIDENT_TIME" --window-seconds 2
```

`inspect` 读 MCAP Summary，无 Summary 时返回可用信息。`triage` 一次扫描聚合覆盖、频率、日志、诊断状态和 AEB/MRM。默认输出预算为 16 KiB，可用 `--details` 展开有界明细。CLI 成功时向 stdout 输出 JSON，参数或分析失败时向 stderr 输出错误并返回非零退出码。

## 按现象选命令

| 要核对的问题 | 入口 |
|---|---|
| 录包覆盖、未知异常、已知时刻的一般排查 | `inspect`、`triage`、`incident` |
| 某个模块的上下游接口 | `module --module NAME` |
| 急刹、预警、MRM 与目标碰撞几何 | `aeb`、`mrm`、`aeb-scene`，再结合控制请求和执行反馈 |
| 实物类别、动静误判与绕障、巡航、停车、减速 | `bev-review`，有合适视角时加 `--camera-frames` |
| 红绿灯识别、规划停车、地图停止线 | `traffic-light-review` 查已知窗口，`traffic-light` 查整包 |
| 采集时延、录包间隔、相机缺帧、感知闪烁 | `sensor-timing` |
| 变道、变道取消、疑似车道覆盖异常 | 先用 `module --module planning`，需要核对地图几何时加 `map-review` |
| 最终轨迹长时间重复、跨分包持续时间 | `trajectory-staleness` |
| 实际道路和车辆运动 | `camera-frames`、`camera-clip` |
| 话题、Schema、整包专项分析 | `topics`、`schema`、`custom-messages`、`overview`、`mcap`、`rosout`、`diagnostics`、`health`、`anomalies`、`perception`、`localization`、`planning-control`、`chassis` |

各子命令的完整参数见 `<command> --help`。诊断命令通常接收一个包。`trajectory-staleness` 接收 1–16 个包并按 `log_time` 合并轨迹消息，输出字节完全相同的连续片段和分包计数。默认报告至少 1 秒的片段，相邻样本间隔超过 0.5 秒时断开。是否发生规划回退，以及控制或 AEB 是否采用这条轨迹，需要另查对应接口。

### 时间窗口

用 `--timestamp-iso` 或 `--timestamp` 指定中心点，`--window-seconds` 表示**前后各多少秒**。也可用 `--start-iso` 与 `--end-iso` 或 `--start` 与 `--end` 指定范围。数字时间为 Unix 秒，建议 ISO 时间包含时区。命令按 `log_time` 选取窗口，跨话题对齐再看消息时间、目标身份和配对差。以返回的 `time_range` 或 `requested_window` 为准。

| 命令 | 中心点默认前后各 | 窗口总长上限 |
|---|---:|---:|
| `incident` | 2 秒 | 由请求决定 |
| `module`、`sensor-timing` | 2 秒 | 60 秒 |
| `bev-review`、`traffic-light-review`、`map-review` | 2 秒 | 15 秒 |
| `aeb-scene` | 0.3 秒 | 10 秒 |
| `camera-frames`、`camera-clip` | 3 秒 | 分别为 60 秒、15 秒 |
| `trajectory-staleness` | 2 秒 | 指定窗口时最多 1 小时 |

`sensor-timing` 在 Summary 能确认包长不超过 60 秒时可省略时间参数。`trajectory-staleness` 可省略窗口扫描所给录包的轨迹话题。其他窗口命令需要指定时间。较大的包优先查目标窗口，无时间索引时可能退回线性读取。

## 七模块与专项证据

```bash
.venv/bin/python scripts/autoware_diag.py module "$BAG" --module prediction \
  --timestamp-iso "$INCIDENT_TIME" --object-uuid "$OBJECT_UUID"
```

`module` 每次查询一个包和一个模块，返回话题覆盖、时间戳、关键样本、状态变化及证据缺口。`--max-samples` 可调整每话题的样本上限（1–40）。感知和预测接受完整目标 UUID。

| 模块 | 主要证据 |
|---|---|
| `localization` 定位 | NDT、EKF 诊断，GNSS、自车位姿及协方差 |
| `perception` 感知 | BEV 原始、校验后检测和跟踪的类别、位置、速度与运动标志 |
| `prediction` 预测 | 同一目标的跟踪和预测配对，初始速度、路径端点、步长及置信度 |
| `planning` 规划 | 场景、行为路径、候选路径、最终轨迹速度、零速点与校验状态 |
| `control` 控制 | 轨迹跟踪与门控后指令、底盘反馈、控制权、AEB/FCW 和 MRM |
| `hardware` 硬件 | 转向、驱动、制动的指令和反馈，通信状态、计数器及消息间隔 |
| `system` 系统 | `/diagnostics`、`/rosout`、运行模式、急停和 MRM |

[专项判读规则和 Pix 驾驶模式](.agents/skills/autoware-diag/references/modules.md)保留了各接口的配对条件及字段语义。底盘／门控 `AUTO/AUTO` 为自动，`MANUAL/AUTO` 为启动自驾后切到手动，`MANUAL/MANUAL` 为手动。用 `pix_control_mode.at_timestamp` 核对点查询，同时检查两路状态的新鲜度和时间差。窗口首个状态只给出首次观测。

- **AEB**　`aeb-scene --plot` 展示 `base_link` 下的碰撞调试点、扫掠路径和速度字段。指定 UUID 的预测框是待核对的叠加候选。有效请求、底盘触发反馈与实际制动响应应分别核对。[判读说明](.agents/skills/autoware-diag/references/modules.md#repeated-trajectory-and-aeb-geometry)
- **BEV**　`bev-review --camera-frames` 并排展示带类别标签的俯视图和实录。BEV 原始检测通过时间、坐标系和空间位置提出候选。虚拟墙需要结合增删标记、发布分支和最终轨迹速度解释。[判读说明](.agents/skills/autoware-diag/references/camera.md#bev-review)
- **红绿灯**　`traffic-light-review --camera-frames` 在帧时间、相机坐标系和图像尺寸匹配时叠加精检测框，并对照灯组、规划 `traffic_light`、零速点和地图停止线候选。车道和信号组的绑定需要显式引用或地图拓扑。[判读说明](.agents/skills/autoware-diag/references/traffic-lights.md)
- **传感器时序**　`sensor-timing` 分别统计 `header.stamp`、`publish_time` 和 `log_time` 的间隔和差值。`--topic` 可补流，`--reference-topic` 更换参考，`--expected-hz TOPIC HZ` 提供标称频率。`--object-uuid` 追查消失及重现，`--bev-roi X_MIN X_MAX Y_MIN Y_MAX` 检查固定区域占用。`--camera NAME --decode-camera` 统计可解码帧，全程无需导出媒体。[判读说明](.agents/skills/autoware-diag/references/sensor-timing.md)

## 本地矢量地图

默认用录包排查。变道或取消时，先用 `module --module planning` 对齐候选路径、行为路径、最终轨迹和校验状态，再交叉核对定位、控制和相机。红绿灯复盘可用录包里的停止线标记补充几何证据。需要核对车道边界、覆盖范围或地图规则时，可在 `map/` 中保存多份 Lanelet2 `.osm`，每次按相对 `map/` 的路径选一份。

### 加载与降级

```bash
MAP_FILE='site-a/lanelet2_map.osm'  # 替换为相对 map/ 的路径

# 只查录包
.venv/bin/python scripts/autoware_diag.py map-review "$BAG" \
  --timestamp-iso "$INCIDENT_TIME"

# 查看地图要素统计
.venv/bin/python scripts/autoware_diag.py map-review "$BAG" \
  --timestamp-iso "$INCIDENT_TIME" --map-file "$MAP_FILE"

# 核实录包使用的地图版本和坐标约定后，检查车道覆盖并生成叠加图
.venv/bin/python scripts/autoware_diag.py map-review "$BAG" \
  --timestamp-iso "$INCIDENT_TIME" --map-file "$MAP_FILE" \
  --confirm-map-alignment --plot
```

`map-review` 始终查询录包的定位样本、规划样本和话题覆盖。`map_status` 表示地图证据的可用范围。

| `map_status` | 条件及输出 |
|---|---|
| `not_requested` | 省略 `--map-file`，仅返回录包证据。 |
| `unavailable` | 文件找不到、打不开或解析失败，自动回到录包证据。 |
| `alignment_unverified` | 地图读取成功，返回 `map_features`，地图覆盖和叠加图跳过。 |
| `available` | 调用者已确认版本和坐标对齐，可比较录包位姿与地图几何。 |

### 地图要素与判读

| 要素 | 解析和用途 |
|---|---|
| 车道类型 | 识别机动车道、人行道、自行车道和斑马线等。机动车道还结合显式 `participant:*` 标签区分。 |
| 边界线型 | 识别实线、虚线、双实线、双虚线和虚实组合。俯视图按实线、虚线和混合线型显示。 |
| 高亮车道 | `high_priority` 引导 Pix 规划器选用标记车道。用录包中的路线、行为路径车道 ID 和最终轨迹核对实际选道。 |
| 二轮停止区 | `type=two_wheeler_parking_area`，兼容 `two-wheeler-praking-area`。用于抑制预测为区内静止二轮车生成运动，减少误刹。按 UUID 对照同一目标的跟踪速度、预测初始速度和轨迹，再核对停车原因或 AEB 请求。 |
| 站点、灯体与停止线 | 读取站点和交通设施。红绿灯规则通过 `refers` 关联灯体，通过 `ref_line` 关联停止线。 |
| 高程 | 二维几何读取节点 `local_x`、`local_y`。另读取节点高程 `ele` 和灯体 `height`，供统计和核查。 |

[Pix 地图规则排查](.agents/skills/autoware-diag/references/modules.md#pix-map-rules)

加 `--confirm-map-alignment` 前，核实地图版本、原点、轴向和投影。`ego_2d_reference_point_coverage` 检查全部车道多边形，`ego_2d_motor_vehicle_lanelet_coverage` 检查机动车道多边形，`ego_lanelet_context` 汇总中心时间附近与自车参考点重合的候选车道及其引用的灯体和停止线。结果基于定位估计的 XY 参考点。上下层车道归属需结合高程和地图拓扑核对，车身跨线、通行资格和变道取消原因需结合录包中的对应证据。

`--plot` 需要 Pillow、已确认对齐的地图，以及距中心时间不超过 250 毫秒的可用自车位姿。叠加图展示自车周围 80 × 80 米的地图和时间匹配的规划路径。`local_plot` 给出保存在 `map/.autoware-diag/` 的本地 PNG 路径，车道和地图设施用图例标出。

已用一份本地实图核对二维绘制，覆盖机动车道、人行道、斑马线、虚实线、高亮车道、二轮停止区、站点、灯体和停止线。灯体的节点高程及高度通过字段核对。自行车道的解析与绘制由合成用例覆盖。该次实图验证使用静态俯视图，录包坐标对齐需用对应录包验证。

### 私有地图管理

地图、私有文件名、坐标及衍生图仅供本机使用。共享报告只保留可公开的诊断结论。仓库根 `.gitignore` 排除了整个 `map/`。启用仓库提供的 Git hook 后，可拦截含地图文件的提交，以及历史中含 `map/` 的分支推送。已有自定义 hook 时先合并检查逻辑。

```bash
git config --local core.hooksPath scripts/git-hooks
```

保留忽略规则和 hook 检查，避免用 `git add -f`、`--no-verify` 或将地图及衍生图复制到可跟踪目录。

## 相机、视频与缓存

```bash
.venv/bin/python scripts/autoware_diag.py camera-frames "$BAG" \
  --timestamp-iso "$INCIDENT_TIME" --camera front_left --frame-count 3
.venv/bin/python scripts/autoware_diag.py camera-clip "$BAG" \
  --timestamp-iso "$INCIDENT_TIME" --camera front_3mm --window-seconds 2
.venv/bin/python scripts/autoware_diag.py camera-cleanup "$LEASE_ID"
```

默认选择 `front_3mm`。按目标位置选用录包里的其他视角，例如 `front_left` 和 `rear_right`。截图支持 1–12 帧，默认取窗口起点、中点和终点附近的可解码帧。相机支持 Annex B H.265 和 JPEG/PNG 压缩图像，短片输出 H.264 MP4，需要 PyAV 提供 `libx264`。H.265 从请求窗口前的可解码关键帧起读，导出限定于窗口内。输出保留采集戳和录包戳，MP4 可用 JSON 的 `frame_times` 对齐。

媒体命令每次输出最多 20 MiB，返回临时路径和 `lease_id`。独立调用时，读完用 `camera-cleanup` 清理。使用 `--hold` 时，CLI 输出路径后等待 stdin 确认或关闭，最多等待 10 分钟。中断或失败时走清理逻辑，异常退出遗留文件会在后续媒体导出时回收。需要给用户留图时，只保留选中的报告图证。

Skill 依据当前会话的读取能力选择视频、关键帧或 JSON。无视频读取能力时用同一路相机、同一时间范围的帧。画面不可解码或无法读取时，报告指出哪些现场观察尚未核实，并继续使用话题证据。手动调用 CLI 的消费者需要自行选择输入形式。[相机证据与清理规则](.agents/skills/autoware-diag/references/camera.md)

`inspect` 和 `triage` 的摘要缓存默认位于 `$HOME/.pix-mcap-cache/.autoware-diag-cache/`，可用 `AUTOWARE_DIAG_CACHE_DIR` 指定。上限为每包 1 MiB、总计 256 MiB 或 500 个包，命中前核验源文件身份。用 `cache info` 查看，`cache clear` 清理，或用 `inspect --no-cache`、`triage --no-cache` 跳过读写。原始录包由运行者管理。

## 诊断报告

完整报告依次给出**一句结论、现场图证、信号时间线、归因与复测**。图上标明实际采集时间、录包时间、话题和坐标系。时间线保留录包路径、故障窗口、关键字段与复查命令。结论写明最早观测到异常的接口，并区分已确认的事实、支持的解释和待核验的环节。[报告与证据规则](.agents/skills/autoware-diag/SKILL.md#report-format)

| 证据状态 | 报告写法 |
|---|---|
| 摘要或计数证明话题未录制或没有消息 | 未录制／此话题无消息 |
| 话题存在，目标窗口内没有消息 | 本窗口内未观察到 |
| 解码失败或解码器不可用 | 内容不可用，事件仍待核验 |
| 过滤或截断影响判断 | 输出覆盖有限，注明被过滤或省略的范围 |
| 话题覆盖、解码和检测条件足够 | 在已检查范围内未检测到 |

报告图和 JSON 可能包含车辆、路径或现场信息，公开分享前请脱敏。矢量地图及含地图的图证仅限本机查看。

## 开发与验证

[CLI 入口](scripts/autoware_diag.py)注册命令，[诊断实现](autoware_diag/)读取与解释 MCAP，[Skill 入口](.agents/skills/autoware-diag/SKILL.md)负责路线选择、证据核验和报告格式。回归测试使用合成 MCAP 和地图，可离线运行。只安装基础依赖时，测试应正常发现并执行，缺少媒体依赖的用例标为 `skipped`；安装 `requirements-camera.txt` 后，再验证媒体提取和清理。跳过媒体测试不代表媒体链路已经验证通过。

```bash
.venv/bin/python -m unittest discover -s tests -v
```

macOS 下已验证以下依赖组合。

| Python | mcap | mcap-ros2-support | 媒体依赖 | 结果 |
|---|---|---|---|---|
| 3.9.6 | 1.4.0 | 0.5.7 | 未安装 PyAV | 早期 61 项版本，53 项通过、8 项跳过，无错误 |
| 3.12.16 | 1.6.0 | 0.6.0 | PyAV 19.0.2、Pillow 13.0.0 | 69 项全部通过，含地图加载、降级、本地出图和 Git 保护测试 |

兼容性回归覆盖诊断消息的 `values` 字段编码，以及分别缺少 PyAV、Pillow 或两者时的测试发现。以上为合成录包验证，不代替实车录包、其他车型或所有依赖版本组合的验证。
