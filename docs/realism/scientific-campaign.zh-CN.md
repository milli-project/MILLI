# 科研工位闭环记录核验

[核验工具](../../tools/check_scientific_campaign.py)读取 `examples.scientific` 保存的完整工程试验，按 S01–S30 逐站检查。可以在批处理进行中使用，也可以单独核验选定工位。工具只读试验目录，在内存中重新计算工程判据和电子仪器的图像。它不会启动 Cycles、重渲机载图像或重新积分动作轨迹。

## 本轮闭环

当前模型的种子 0 在两组各 30 个工位通过逐站工程判据与主读数上限。每组 39,058 个控制步、1,562,320 个积分步。按实际调用计数，每组 73 次机载 RGB 和 129 次电子仪器取数。28 个工位使用机载 RGB，S05 的 8 次和 S06 的 11 次请求均为仪器通道。只有 28 个工位能比较两种机载输入。控制器还读取本体状态和仪表，不能由此得出仅靠像素即可完成任务。

28 组的请求时刻和通道全部一致。25 组关节命令和位置序列一致。S11、S19、S26 的命令与位置序列都发生了变化，主读数之差（Cycles 减 MuJoCo）分别为 0、+0.025762、−0.016794 mm。三个值各自对应不同测量对象，不能求平均排名。

### 两轮模型之间的可重复性

保留旧轮和本轮各 30 站的两套独立传感记录，共 120 份完整记录。旧轮的初态、模型和计时口径与本轮有差异。它的验收发生在旧模型上，当前脚本会拒绝将旧版 S04 记录挂接到新版画面。可对照[滚轮实验](scientific-rollers.zh-CN.md)、[手轮质量分布](scientific-scope-drive.zh-CN.md)、[测高仪零位](scientific-height-zero.zh-CN.md)与[计时修订](scientific-timing.zh-CN.md)。

[跨轮比对](scientific-revisions.json)只复查已审计的 Cycles 组，按工位、控制步、机位及同一步内请求序号对齐。21 个工位的模型、初态与位置摘要相同，可比的 53 对机载图像中 48 对逐字节一致。S11 的 3 对及 S30 的 2 对各有少数 RGB 通道差 1 级，合计 98 个通道。其余每轮 20 张因物理条件变化不逐像素比较。相同位置摘要不能证明跨平台渲染逐位可复现。

复核跨轮结果需要各轮保存的审计报告和完整原始目录。旧报告缺少仪器收据时，会按原哈希重新读取工程记录。

```bash
d=runs/continuous
bash milli python -m tools.scientific_revisions "$(mktemp -d)/comparison.json" \
  --before "$d/lab-check-01.json" "$d/lab-cycles" \
  --after "$d/lab-check-02.json" "$d/lab-v2"
```

## 使用

在仓库根目录运行。默认检查种子 0、注册机器人、固定布局、`reference` 档和每像素 12 次采样。原生对照目录可省略。命令使用新的输出文件，以便保留每次检查的独立快照。

```bash
report=$(mktemp -d)
bash milli python -m tools.check_scientific_campaign runs/continuous/lab-v2 \
  --native runs/continuous/quality/controllers --out "$report/comparison.json"
```

复查单站或子集时，用 `--cells` 指定工位。去掉 `--out` 将完整 JSON 写到标准输出。

```bash
bash milli python -m tools.check_scientific_campaign runs/continuous/lab-v2 \
  --native runs/continuous/quality/controllers --cells S04 S15 S25 \
  --profile reference --samples 12 --seed 0 --require-pass
bash milli python -m unittest tools.test_scientific_campaign
```

- 每个根目录下的存档路径形如 `S04/S04-001-…/episode.json`。保留同级的工程记录、轨迹、表面审计、全部传感器原图和 Cycles 的 `optics/`。同一工位有多次尝试时分别使用独立根目录，避免选择性汇报。
- 可选的 `timing` 文件按行追加日期、时间、工位与状态，例如 `2026-12-28 00:22:30 S04 start`。状态允许 `start`、`complete`、`failed`，以每个工位最后一行的状态为准。只有开始标记时暂不读取工位数据。结束后再运行命令以刷新快照。
- 可选的 `S04.log` 用于定位未保存完整试验的异常。工具只摘取终端异常，不使用日志中的分数。即使日志显示成功，缺少证据仍会拒绝。
- `--profile` 还支持第一轮 `reference-r1` 和基线 `realistic`。它按工位匹配当前版本，旧版存档在新版设定下会显示版本不符。
- 遇到不一致的证据或不可比的初始条件，输出逐站诊断并返回 1。`--require-complete` 还要求每站有终态，已明确失败的试验可满足这一条件。`--require-pass` 要求选中两侧的全部试验通过各自工程判据。参数、目录或输出路径错误返回 2。

## 如何解读

`rows` 中每项包含工位编号、名称及两组记录。这里的 `cycles` 和 `native` 指输入目录。判断传感器类型时读各自的 `cameras.mode`。一个工位可以同时读取机械臂相机和电子仪器。

| 传感器类型 | 识别条件 |
| --- | --- |
| `cycles_rgb` | 有机载 RGB 取像，并核对了对应的 Cycles 渲染凭据、采样预算、相机标定和图像 |
| `mujoco_rgb` | 有 MuJoCo 机载 RGB 取像 |
| `instrument_only` | 只有仪器通道。S06 参考控制器只读光具座的 `screen`，即使设置了 Cycles 采样数也不计为机载 RGB |
| `profiler` | S05 使用近、远两张翻转屏。核对 116 个控制步周期中第 29、87 步的读数。其机载 Cycles 比较标为 `unsupported` |
| `unverified` | 未取得可核验的完整记录，不计入已验证的帧数和物理步数 |

`counts` 按目录、传感器类型、运行状态分别计数。`totals` 只按同类输入汇总可核验的控制步、物理步、RGB 帧和仪器帧，包含有完整证据的失败试验。没有跨传感器或跨量纲总分。

| 状态 | 解释 |
| --- | --- |
| `passed` | 严格工程判据和该工位主读数上限均通过 |
| `failed` | 工程过程失败、读数超限或程序异常。查看 `failure`、`failures` 及 `detail` |
| `invalid` | 记录矛盾、数据缺失或损坏、模型不符、物理或表面审计拒绝、同站多份记录等。先复核证据再解释任务表现 |
| `unsupported` | 执行程序明确报告功能未实现 |
| `not_run` | 扫描时没有该工位的启动或试验记录 |
| `pending` | 只有开始标记，不能证明进程仍在运行 |
| `incomplete` | 存在文件但没有结束标记、完整试验或可识别异常 |

程序异常类别为诊断提示。工具按末条异常区分渲染异常、感知异常、命令预算耗尽、其他运行异常。只有失败结束标记时记录 `process_exit`。缺失读数保持为空，不能作为零误差处理。

## 各项复核的边界

1. 使用[现有工程审计入口](../../engine/milli_scientific/workcells/cli.py)核验物理模型、初态、公开指令转换、500 µs 轨迹、接触与网格记录。控制频率为 50 Hz，一个控制步含 40 个物理步。仪器扫描或负载检测可能一次调用跨越多个控制步，因而 `public_calls` 可以小于 `control_steps`。
2. 根据实际取像时刻重建相机外参、检查标定及像素摘要。对 Cycles 另外比较原始图像、渲染凭据、版本与投影误差。仪器口通过重建的物理状态复算像素。
3. 从原有测量流重算任务过程判据与[各站主读数](../../engine/milli_scientific/workcells/measurement.py)，同时核对报告中的字段、数值、单位和上限。S25 的主读数来自两段载荷窗口内的双通道最大绝对误差，单位为 N。
4. `comparison` 仅在同一工位、机器人、种子、模型、初态和设计读数一致的 RGB 记录之间提供配对分析。两个控制器可以选择不同动作或取像时刻。双方通过时的 `delta_cycles_minus_native` 是 Cycles 读数减去原生读数，沿用该站单位。
5. `same_joint_stream` 比较关节命令摘要，`same_positions` 比较控制时刻的位置流摘要，`same_requests` 比较取像时刻与通道。只有位置流和请求都相同时才报告 `different_rgb_frames`。读到不同画面不能证明这些像素决定了动作。控制器还可以使用公开仪表读数与本体信息。

这项审计检查保存的证据及其一致性。它不认证控制器源代码的身份，不评估跨种子的稳定性，也不能替代真机标定。
