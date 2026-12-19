# MILLI Scientific 四个实验工位

这是一组能在 MILLI 本体上交互、记录和复核的仿真任务。四项通过单独的工程入口运行。原有 63 项正式计分任务与 30 项 Scientific 设计目录保留各自的版本及摘要。

| 工位 | MILLI 本体 | 控制器读取的外部信号 | 一次成功的必要条件 |
|---|---|---|---|
| S01 六位滤光轮 | Panda | 头部与腕部 RGB 的片位识别结果 | 一片两档，两指握轮缘，钢珠越肩再回槽，目标孔偏心 ≤0.30 mm。释放后连续 300 ms 达标 |
| S05 双反射镜 | Panda | 两块可翻入光路的灰度采样屏 | 先后调 A、B 镜，支点贴合，撤靶后近远两孔光轴各 ≤0.30 mm。光束通行且命中末端至少 500 ms |
| S11 百分表 | 双臂 PiPER | 右腕 RGB 中的指针与可转表圈 | 左手提针，右手送块和调圈。第二次落座后，预压 0.5–1.5 mm，零位偏差 ≤1.8°，行程差 ≤0.01 mm，保持 300 ms |
| S26 天平 | PiPER | 头部 RGB 中的砝码位置与 0.01 g 级显示读数 | 中心及四角各一次，每次重新抓取、抬离、放手。落点误差 ≤0.75 mm，倾斜 ≤1°，滑移 ≤0.10 mm，末段连续稳定至少 400 ms |

各项还检查操作顺序、接触对象、负载、几何约束和触碰后果。完整条件见每个模块的 `score`，测量值和单位由 `read` 与 `units` 定义。所有指标都用于仿真判分。尺寸来源、开源许可、等效机构与未标定的参数见 [材料与来源](REFERENCES.zh-CN.md)。

## 运行

在 NAS 交付目录用 `source env.sh` 设置运行路径，然后进入 `$R`。下面的命令对四个工位通用。输出位置必须为空，以免覆盖试验。建议使用已分配的计算节点。

```bash
./milli scientific cells
./milli scientific run S01 --out "$BASE/sandbox/filter"
./milli scientific inspect "$BASE/sandbox/filter"
./milli scientific certify "$BASE/sandbox/filter" --out "$BASE/sandbox/filter-check"
```

- `run` 默认在独立的 Linux 进程中运行控制器。控制器接收公开指令、机器人状态、测量值或图像。它独立装载仅含机器人本体的逆运动学模型。进程间通信使用本地管道。此结构用于检查数据依赖，不构成安全隔离。
- 默认用 MuJoCo 相机。对 S01、S11 和 S26 加 `--cycles 16` 可逐次渲染写实机载 RGB，再根据这些像素发指令。S05 的反馈由翻靶触发，不使用离线宣传镜头。需要在当前进程运行时可加 `--inline`。
- `--seed` 改变任务初态或角位顺序。研究人员还可以给 `--variant` 传入工装参数。公开任务指令与控制器并不直接包含这些隐变量。完整案例见 `suite.json` 和 `python -m engine.milli_scientific.workcells.coverage_suite . --plan`。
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

- 用 `env.observe()` 读取编码器、关节速度、手爪、末端与上次目标值。换用自定义策略时循环调用 `env.step(command)`，返回下一步观测。向量长度依次为 8、8、14 和 7。双臂每步同时更新。
- `env.image(cam)` 返回 640 × 480 彩色图与标定，不推进仿真。`env.profile()` 仅用于 S05，保持机器人命令并依次翻入和收回两张采样屏。每次消耗 116 个控制间隔，返回两张 240 × 240 灰度图。S26 的 `grams` 是传感器示值。
- `finish()` 在完成或提前停止时生成证据。空命令流不产生判分，静止一步会得到完整失败记录。外部策略应自行处理时间预算和错误。Session 的即时返回包括接触和控制边界外形检查。正式复核再运行 `certify`。

## 证据与三维重放

- `episode.json` 记录初态标识、装配摘要、观测、接触和判分。`episode.npz` 是 50 Hz 的动作、执行器输入、关节反馈等。`measure.npz` 为 2 kHz、有单位的测量及独立终点。`dense.npz` 含初态和每个物理步的广义坐标。最后一帧不增加持续时间。
- `live.json` 记录独立控制器的请求次数、返回图像摘要与动作注释。事件名只用于定位镜头。判分器不读取动作注释或 IK 目标。
- `frames` 输出安装网格、已测姿态和机载相机标定。`studio.timeline` 将全部 50 Hz 帧打包为 Blender 4.5 场景。`studio.archive` 在禁用脚本后重新打开并核对每个部件及相机。时间线第 1 帧对应 0 秒。机载镜头需用 640 × 480，外景镜头为 16∶9。
- 场景布置、仪表面板、工作台、遮光帘、记事簿、压圈与器具盒均为三维几何和程序材质。环境表面在 `dress_audit` 中独立比对，固定安装座内部的装配交叠另列。插头、记录纸和收纳件不承担本轮操作目标。
- `inventory` 检查同刚体重复代理以及被盒形代理包住的基本体。`verification` 检查阈值边界、错误单位、缺失终点并注入独立网格障碍。`clearance` 检查指爪与指定易损件。`bundle` 对 S05 追踪中心及束缘射线。开放网格查横向穿越，不能由此断定体积侵入深度。离散检测不能排除采样点之间的所有行为。
