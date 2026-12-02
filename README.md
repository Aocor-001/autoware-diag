# Autoware MCAP Diagnostics

面向 Autoware / Pix Robobus 的本地 MCAP 录包诊断工具，配套 Codex Skill，将“描述车辆现象”衔接到“查找录包、提取证据、验证候选原因、给出复测建议”。支持整包快速分诊、故障时间窗口查询，以及感知、红绿灯、规划控制、底盘、定位、AEB / FCW 和 MRM 等专项分析。

使用时，可以在 Codex 中描述问题，由 `$autoware-diag` Skill 组织排查；也可以直接运行 CLI，获得结构化 JSON。CLI 的分析在本地执行，不需要联网，也不会修改原始录包。

## Skill 与 CLI 如何配合

这套诊断流程由三部分协作完成：

| 组成 | 职责 | 输入与输出 |
|---|---|---|
| 用户 | 描述现象，提供录包标识和故障时间（如有） | 车辆、日期、文件路径、时间范围、关注的问题 |
| Codex + `$autoware-diag` Skill | 按诊断规则定位文件、选择命令、检查证据、追查候选原因并组织报告 | 将自然语言需求转为 CLI 调用，再根据返回数据形成结论 |
| 本地 CLI | 读取实际 MCAP，提取话题、日志、状态和事件 | 每次分析一个 MCAP 文件，向 stdout 输出 JSON；失败时向 stderr 输出错误并返回非零退出码 |

Skill 的完整规则位于 [SKILL.md](.agents/skills/autoware-diag/SKILL.md)，命令入口位于 [scripts/autoware_diag.py](scripts/autoware_diag.py)。Skill 通过本地命令调用工具，不需要额外部署 MCP 服务；诊断报告中的事实依据来自 CLI 返回的录包数据。

## 安装与开始使用

在仓库根目录运行：

```bash
python3 -m venv .venv
.venv/bin/python -m pip install -r requirements.txt
.venv/bin/python scripts/autoware_diag.py --help
```

### 在 Codex 中发起诊断

在 Codex 中打开仓库根目录，显式使用 `$autoware-diag`，并提供实际录包路径或车辆、日期和录包标识。以下路径、车辆及时间均为示例，使用前请替换。

**只想先看这个包有什么问题：**

```text
使用 $autoware-diag 分析 /absolute/path/to/recording.mcap，
先做整包分诊，说明关键话题覆盖、主要异常和建议继续排查的方向。
```

**已知故障时间：**

```text
使用 $autoware-diag 分析 /absolute/path/to/recording.mcap。
车辆在 2025-01-01T12:00:00+08:00 出现急刹，请检查前后各 2 秒，
区分 AEB、MRM、规划控制和接管相关证据。
```

**按车辆、日期查找录包，并排查指定现象：**

```text
使用 $autoware-diag 分析 <车辆> 在 <日期> 的 <录包名称>。
现象是绿灯后车辆没有起步，请检查红绿灯识别、规划停车和控制状态。
```

Skill 会从自身所在路径确定仓库位置，并优先使用仓库的 `.venv/bin/python`。无需先手动激活虚拟环境；若依赖缺失，应先完成上述安装。

### 录包放在哪里

直接提供实际文件路径即可。未提供绝对路径时，Skill 默认在**当前用户**的 `$HOME/.pix-mcap-cache/` 内按车辆、日期和录包标识查找，常用结构为：

```text
~/.pix-mcap-cache/
└── pix-failcase-data/
    └── <车辆>/<日期>/Mcap/
        └── <录包名称>.mcap
```

Skill 只查找请求指定的车辆和日期范围，不递归遍历整个缓存根目录。唯一匹配时使用该文件；候选不唯一时列出完整路径并确认；找不到时说明缺失并请求更精确的标识。CLI 本身不负责查找录包，调用时始终需要实际文件路径。

## 一次诊断的完整工作流

### 1. 确定现象、录包和时间范围

Skill 根据用户描述确认分析对象，并在报告中保留选中的 MCAP 绝对路径。用户已提供时间或起止区间时，按原值传给工具，不自动偏移或扩大；如果时间缺少时区且会影响录包或窗口选择，会先确认时区。

多个候选包需要核对故障时间时，先用 `inspect` 读取各包的 Summary，判断实际 `log_time` 覆盖范围。缺少 Summary 表示覆盖情况未知，不能仅凭文件名或缺失元数据排除该包。

### 2. 根据问题选择分析入口

| 用户提供的信息 | Skill 的首个分析入口 | 后续动作 |
|---|---|---|
| 单个包 + 明确时间或区间 | `incident` | 直接查询目标窗口，核对返回的 `time_range`，按证据补充专项分析 |
| 单个包，没有现象和时间 | `triage` | 一次分诊汇总覆盖、日志、诊断状态及 AEB/MRM 事件，再提出最有价值的下一步 |
| 已知现象，没有时间 | 对应专项命令 | 如急刹先查 `aeb` 或 `mrm`，绿灯不走先查 `traffic-light` |
| 多个候选包 + 故障时间 | `inspect` | 核对候选包覆盖，再对需要的文件分别分析；仍有歧义时确认选择 |

每次追加分析都应回答一个具体问题，例如“减速是否由 AEB 请求引起”或“控制指令已发出但底盘没有响应”。复用本轮已有 JSON，不默认逐个运行全部模块，也不对同一个包发起相互重叠的并行扫描。

### 3. 先检查证据是否可用

在解释异常或判断“没有事件”之前，Skill 会检查话题与窗口消息数、`ros2_decoding`、解码失败、过滤和输出截断信息，并区分：

| 数据情况 | 报告中的含义 |
|---|---|
| 话题清单或计数证明没有录制 | 未录制该话题 / 该话题无消息 |
| 话题存在，但目标窗口没有消息 | 本窗口内未观察到 |
| 内容无法解码 | 内容不可用，不能排除事件 |
| 明细被过滤或截断 | 返回结果不完整 |
| 覆盖、解码和检测条件充分 | 在已检查范围内未检测到 |

“工具没有返回事件”本身不能证明车辆没有发生该事件。依赖未安装或命令失败也属于工具执行问题，不能解释为录包缺少证据。

### 4. 沿上下游交叉验证候选原因

Skill 用 `log_time` 整理时间线，将异常与上下游、同级话题对齐，再判断它能支持哪个候选解释。每条结论应能追溯到来源文件、命令、话题和时间戳；单条异常只能作为候选线索，记录先后也不能直接证明因果。

以“绿灯后车辆不走”为例，预期排查过程如下（这是流程示例，不是实际诊断结果）：

1. 有明确时间时，先运行 `incident` 获取窗口内的规划、控制及安全事件背景；没有时间时，先运行 `traffic-light`。
2. 通过 `traffic-light` 检查相关信号组的识别结果和最终 `/perception/traffic_light_recognition/traffic_signals`，核对是否对应同一时段、同一信号组。`incident` 本身不能独立证明红绿灯状态。
3. 如果仍缺少停车或放行证据，补充 `planning-control`；如果缺少检测器或接管日志，补充 `rosout`，并复用已有结果。
4. 对齐最终信号、规划停车证据、控制模式和接管状态。检测器报错只是候选原因；接管后车辆移动，也不能证明自动驾驶已经放行。
5. 证据链完整时给出支持的解释；缺少任一关键环节时，明确尚不能确认的原因及需要补录的数据。

急刹同样需要区分 AEB/MRM 请求、规划控制和接管证据。AEB / FCW 优先看 `/pix/AebInfoShadow` 的 `*_req_filter`；仅未滤波请求激活，不足以证明有效制动请求已经激活。

### 5. 交付诊断报告

报告优先呈现失控、MRM、AEB 故障等严重事件，并包含：

- **现象与范围**：用户描述、实际录包绝对路径、请求的故障时间或区间。
- **证据可用性**：话题与时间覆盖、解码情况、过滤或截断限制。
- **证据链与时间线**：关键观察对应的话题、时间戳、来源命令和文件，以及时间对齐的限制。
- **候选原因**：支持证据、反证、缺失证据，以及已支持、未获支持或尚未解决的状态。
- **结论**：区分直接观察和原因推断，仅在证据充分时确认根因。
- **后续与复测**：短期动作、需要补录的话题或日志、前后时间窗口、运行条件和验证依据。

存在多个合理解释时，使用候选原因表对照证据，不凭空给置信度分数。没有已有要求、配置或有效基线支持时，复测阈值标为待确定。

### 6. 根据证据继续追查或安排复测

可以在同一对话中继续指定候选原因、时间范围或补充录包，Skill 会复用已有结果，并根据缺失证据选择下一步。若当前数据不足以区分候选原因，报告应说明需要采集什么、为什么需要，以及什么可观察结果能验证修复。

当前 CLI 每次分析一个文件，没有内置的多文件联合窗口查询、统一跨包时间线或正常/异常自动对比工具。跨包排查时应分别记录来源与覆盖范围，不能跨录制缺口推断状态连续。

## 直接使用 CLI

无需通过 Skill 时，可在仓库根目录手动调用命令。下面的 `BAG` 为示例路径，运行前替换为实际录包路径：

```bash
BAG="$HOME/path/to/recording.mcap"

# 不确定问题在哪，先做整包分诊
.venv/bin/python scripts/autoware_diag.py triage "$BAG"

# 已知故障时间，查询前后各 2 秒
.venv/bin/python scripts/autoware_diag.py incident "$BAG" \
  --timestamp-iso '2025-01-01T12:00:00+08:00' --window-seconds 2

# 核对录制时间和话题，不扫描消息正文
.venv/bin/python scripts/autoware_diag.py inspect "$BAG"
```

`incident` 也支持用 `--start-iso` 和 `--end-iso` 指定起止时间。窗口按 `log_time` 取闭区间，有时间索引时跳过无关 chunk，无索引时标记 `linear_fallback`。窗口首条可用状态已经激活时，不能据此判定事件在窗口内首次触发。Skill 使用的 `--window-seconds` 不超过 30 秒，除非用户要求更大的窗口。

`triage` 一次消息迭代汇总关键话题覆盖与频率、WARN/ERROR、诊断状态及 AEB/MRM 事件。默认输出不超过 16 KiB，每类最多 10 条代表明细；`--details` 展开更多有界明细。总计数与展示明细数量不同。

`inspect` 仅读取 MCAP Summary，返回可用的录制时间、消息数、话题和 Schema；无 Summary 时不自动扫描。对于超过 500 MB 的文件，整包扫描可能较慢，已知时间或现象时优先选择目标窗口或相关专项命令。

### 命令参考

| 关注内容 | 命令 |
|---|---|
| 分诊、元数据与故障窗口 | `triage`、`inspect`、`incident` |
| 内容概览、话题、消息定义 | `overview`、`mcap`、`topics`、`schema`、`custom-messages` |
| 日志、诊断状态、健康与频率 | `rosout`、`diagnostics`、`health`、`anomalies` |
| 感知、红绿灯、规划控制 | `perception`、`traffic-light`、`planning-control` |
| 底盘、定位和安全事件 | `chassis`、`localization`、`aeb`、`mrm` |

各分析命令均接收一个 MCAP 路径，可用 `<command> --help` 查看参数，例如：

```bash
.venv/bin/python scripts/autoware_diag.py incident --help
```

## 派生缓存与结果分享

`inspect` 和 `triage` 的派生缓存默认保存在 `~/.pix-mcap-cache/.autoware-diag-cache/`，可用 `AUTOWARE_DIAG_CACHE_DIR` 指定其他目录。它与存放原始 MCAP 的目录用途不同，只保留元数据和已完整分析的有界摘要，不复制录包或保存原始消息正文。

缓存上限为每包 1 MiB、总计 256 MiB / 500 个包，超出时优先淘汰最久未使用的条目。命中前会核验源文件身份；缓存不可用时继续分析。

```bash
.venv/bin/python scripts/autoware_diag.py cache info
.venv/bin/python scripts/autoware_diag.py cache clear
.venv/bin/python scripts/autoware_diag.py triage "$BAG" --no-cache
```

`cache clear` 只清理本工具的派生缓存；`inspect` 和 `triage` 均支持 `--no-cache`。分析 JSON 可能含来源绝对路径、车辆或文件标识及诊断内容。**公开分享前请先脱敏**，不要把真实录包、缓存或原始诊断输出提交到仓库。

## 开发与验证

测试使用程序生成的 MCAP，不依赖真实录包：

```bash
.venv/bin/python -m unittest discover -s tests -v
```
