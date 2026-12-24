# MILLI Scientific · 30 个精细操作工位

[任务与判据表](../../../docs/scientific/cells.zh-CN.md)列出每项的仪器、机械臂、实际采图通道、主诊断量与关键接触条件。下列数量按默认控制器统计，六机型的完整接入范围见[安装和随机布局](../../../docs/scientific/layouts.zh-CN.md)。14 项使用 Panda，8 项使用单台 PiPER，另有 8 项使用双 PiPER。机载相机、测量光路、仪器示值和机器人反馈都可参与闭环。Scientific 独立于 v4 的 63 项计分目录。

## 接入 MILLI 统一接口

```bash
./milli scientific check
./milli scientific show S17
./milli python -m examples.scientific S17 --out ./runs/scientific
```

[完整示例](../../../examples/scientific.py)使用 `milli_sim.environment` 驱动参考策略。输出的 `episode` 为本次运行目录，可交给 `inspect` 和 `certify`。同一输出根目录下，每次复位会新建子目录。以下片段只用于测试接线与时钟。单步保持会被判为未完成。

```python
import numpy as np
from milli_sim import environment

with environment(task_id="S17", observation="proprio", horizon=1) as (task, env):
    first, _ = env.reset(seed=0)
    port = env.interface()
    print(port.robot, port.active_sides, env.instruction["layout"])
    gap = first["target_gripper"]
    target = first["target_q"].reshape(len(gap), -1)
    hold = np.column_stack((target, gap)).ravel()
    obs, reward, success, truncated, _ = env.step(hold)
    assert truncated and not success and env.report()["ticks"] == 40
```

- 传入 `S01` 至 `S30` 或 `scientific/<slug>`。缺省选择登记本体，固定起始方式为 `feed`，控制频率 50 Hz。每回合最多 6,000 个控制间隔。控制模式为 `joint`、`pose_base`、`delta_base` 或 `delta_tool`，默认 `joint`。位姿使用各臂基座坐标、米和 xyzw 四元数。增量旋转以弧度表达。末项始终是夹爪开口，单位为米。双臂按左、右顺序拼接。
- `observation` 可选 `proprio`、`rgb`、`rgb_proprio`、`state`。最后一种含额外物理状态，仅用于调试。默认 `rgb_proprio` 以 MuJoCo 生成机载图像。`stride` 控制取图间隔，`exposure_s` 对应曝光时刻，`time_s` 对应当前物理时间。设置 `on_demand=True` 可延迟渲染，旧图在重置或关闭后失效。每个已读取的取景时刻只登记一次像素摘要。
- 用 `env.instruction` 取得本次布局、左右臂和可用仪器通道。`env.instrument()` 返回任务公开的示值，`env.image(name)` 触发独立的一次取图，返回图像及标定。它们与逐步观测中的 `images` 分开记录。S05 使用 `env.profile()` 读取两块翻靶。S03、S17、S22 使用 `env.challenge()` 按标定载荷试推或试拉并卸载，共占用 24 个控制间隔。
- 提前结束时调用 `env.finish()`。达到时限自动判分，奖励仅在末步按成败给出。即时 `strict` 检查任务、主指标、物理接触和控制时刻的网格。正式复核使用 `certify` 重放 2 kHz 轨迹。`out` 未指定时，重置或关闭将清理临时文件。指定时另写 `engineering.json`，保留协议、标定和机载取图摘要。
- 固定 `seed` 可复现初态。反例使用 `variant` 指定工装或初始条件。应把传感输入、动作、状态和任务条件共同用于识别回合。只凭状态摘要去重会混淆相同运动但不同光通量的记录。

## 首批工位示例

| 工位 | MILLI 本体 | 控制器读取的外部信号 | 一次成功的必要条件 |
|---|---|---|---|
| S01 六位滤光轮 | Panda | 头部与腕部 RGB 的片位识别结果 | 一片两档，两指握轮缘，钢珠越肩再回槽，目标孔偏心 ≤0.30 mm。释放后连续 300 ms 达标 |
| S05 双反射镜 | Panda | 两块可翻入光路的灰度采样屏 | 先后调 A、B 镜，支点贴合，撤靶后近远两孔光轴各 ≤0.30 mm。光束通行且命中末端至少 500 ms |
| S11 百分表 | 双臂 PiPER | 右腕 RGB 中的指针与可转表圈 | 左手提针，右手送块和调圈。第二次落座后，预压 0.5–1.5 mm，零位偏差 ≤1.8°，行程差 ≤0.01 mm，保持 300 ms |
| S26 天平 | PiPER | 头部 RGB 中的砝码位置与 0.01 g 级显示读数 | 中心及四角各一次，每次重新抓取、抬离、放手。落点误差 ≤0.75 mm，倾斜 ≤1°，滑移 ≤0.10 mm，末段连续稳定至少 400 ms |

各项还检查操作顺序、接触对象、负载、几何约束和触碰后果。完整条件见每个模块的 `score`，测量值和单位由 `read` 与 `units` 定义。所有指标都用于仿真判分。尺寸来源、开源许可、等效机构与未标定的参数见 [材料与来源](REFERENCES.zh-CN.md)。

## 直接运行参考策略

在 NAS 交付目录用 `source env.sh` 设置运行路径，然后进入 `$R`。下面的命令对全部工位通用。输出位置必须为空，以免覆盖试验。建议使用已分配的计算节点。

```bash
./milli scientific cells
./milli scientific run S01 --out "$BASE/sandbox/filter"
./milli scientific inspect "$BASE/sandbox/filter"
./milli scientific certify "$BASE/sandbox/filter" --out "$BASE/sandbox/filter-check"
```

- `run` 默认在独立的 Linux 进程中运行控制器。控制器接收公开指令、机器人状态、测量值或图像。它独立装载仅含机器人本体的逆运动学模型。进程间通信使用本地管道。此结构用于检查数据依赖，不构成安全隔离。
- 默认用 MuJoCo 相机。`run --cycles 16` 为控制器主动调用的机载相机逐次渲染标定后的 Cycles RGB。30 项参考控制器中，28 项使用机载图。S05 和 S06 只读取专用的翻靶或像屏。灰度测量通道始终由仪器模型计算。通过统一入口使用 `cycles=16` 时，`env.image(name)` 遵循同一设置，每步自动返回的 RGB 仍由 MuJoCo 生成。需要在当前进程运行时可加 `--inline`。
- `--seed` 改变任务初态或角位顺序。研究人员还可以给 `--variant` 传入工装参数。公开任务指令与控制器并不直接包含这些隐变量。首批四项示例见 `suite.json`，扩展工位的机械参数和控制策略在 `expanded/` 中。
- `inspect` 只读重建并重判记录。`certify` 从相同初态只重放命令，比较每个数组和判分，用独立网格复核每个物理步，结果写入新目录。`coherent` 表示证据可复核，任务成败由 `evaluation.pass_task` 与各项碰撞检查共同决定。重放长任务时检查网格可能显著慢于控制过程。

## 连接其他控制器

通过 [Session](session.py) 控制机器人。公开接口使用 50 Hz 单步命令，每步推进 40 个 0.5 ms 物理步。控制向量按 `instruction["arms"]` 逐臂拼接，每臂先为关节目标（弧度），再为夹爪开口（米）。工具坐标按米与 xyzw 四元数表达。工装坐标在字段名中明确标为毫米。标定矩阵沿用 MILLI 相机定义。

```python
from engine.milli_scientific.workcells.session import Session
from engine.milli_scientific.workcells.policy import control

with Session("S11", "new_run", variant={"phase": -110.0}) as env:
    print(env.instruction, env.space)
    controller_record = control(env)
    verdict = env.finish()
print(verdict["success"], verdict["episode"])
```

- 用 `env.observe()` 读取编码器、关节速度、手爪、末端与上次目标值。换用自定义策略时循环调用 `env.step(command)`，返回下一步观测。Panda、PiPER、双 PiPER 的关节命令分别含 8、7、14 个数。双臂每步同时更新。
- `env.image(cam)` 对机载镜头返回 640 × 480 彩色图与标定，对专用仪器返回 240 × 240 灰度图及其参数，不推进仿真。`env.profile()` 仅用于 S05，保持机器人命令并依次翻入和收回两张采样屏。每次消耗 116 个控制间隔，返回两张 240 × 240 灰度图。S26 的 `grams` 是传感器示值。
- `finish()` 在完成或提前停止时生成证据。空命令流不产生判分，静止一步会得到完整失败记录。外部策略应自行处理时间预算和错误。Session 的即时返回包括接触和控制边界外形检查。正式复核再运行 `certify`。

## 证据与三维重放

- `episode.json` 记录初态标识、装配摘要、观测、接触和判分。`episode.npz` 是 50 Hz 的动作、执行器输入、关节反馈等。`measure.npz` 为 2 kHz、有单位的测量及独立终点。`dense.npz` 含初态和每个物理步的广义坐标。最后一帧不增加持续时间。
- `live.json` 记录独立控制器的请求次数、返回图像摘要与动作注释。事件名只用于定位镜头。判分器不读取动作注释或 IK 目标。
- `frames` 输出安装网格、已测姿态和机载相机标定。`studio.timeline` 将全部 50 Hz 帧打包为 Blender 4.5 场景。`studio.archive` 在禁用脚本后重新打开并核对每个部件及相机。时间线第 1 帧对应 0 秒。机载镜头需用 640 × 480，外景镜头为 16∶9。
- 场景布置、仪表面板、工作台、遮光帘、记事簿、压圈与器具盒均为三维几何和程序材质。环境表面在 `dress_audit` 中独立比对，固定安装座内部的装配交叠另列。插头、记录纸和收纳件不承担本轮操作目标。
- `inventory` 检查同刚体重复代理以及被盒形代理包住的基本体。`verification` 检查阈值边界、错误单位、缺失终点并注入独立网格障碍。`clearance` 检查指爪与指定易损件。`bundle` 对 S05 追踪中心及束缘射线。开放网格查横向穿越，不能由此断定体积侵入深度。离散检测不能排除采样点之间的所有行为。
