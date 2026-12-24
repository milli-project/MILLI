# Scientific 的随机布局与六机型接口

Scientific 是工程域，使用 50 Hz 关节指令和 2 kHz 物理积分。原有 milli-63-v4 的 63 项保持独立。任务 S01 至 S30 可以从同一环境入口加载。

## 打开环境

```python
import milli_sim

with milli_sim.environment("S02", robot="ac", spatial=True,
                           observation="proprio") as (case, env):
    observation, info = env.reset(seed=11)
    print(env.manifest["installation"])
    print(env.interface().active_sides)
    print(env.action_space)

with milli_sim.environment("S16", robot="piper", paired=True,
                           observation="proprio") as (case, env):
    observation, info = env.reset(seed=29)
    print(env.instruction["cameras"])
```

- 六个型号 ID 为 `ac`、`dual_piper`、`tianji`、`piper`、`panda`、`l5`。省略机型时用任务注册的默认机型。
- S03、S11、S12、S13、S16、S17、S22、S29 需要两只手。后三个单臂型号只能在这些任务中以两台独立整机配对，须显式传入 `paired=True`。首台、第二台各有头部和腕部相机。报告中把 24 个双机组合与 156 个单机组合分开。只传一台单臂会被拒绝。
- 默认 seed 0 保留原安装。非零 seed 自动抽取工位。传 `spatial=True` 会对 0 也抽取，`False` 固定安装但保留任务自身变量，`"fine"` 将常规抽样幅度缩至十分之一。相同模型、参数和种子可复现。相机和机械臂共用安装变换。
- 在仪器坐标系内保持设备、测量轴与物理求解一致，对整套机器人施加逆平面刚体变换。相对于机器人而言，实际改变的是整个工位的横纵位置及偏航。各仪器内部零件的相对位置受对应装配约束。没有给每件零件独立打乱位置。
- 初次平移抽样半幅为 X 42 mm、Y 110 mm，偏航半幅 13°。受限安装会缩小范围重试，靠近臂展边缘时可绕肩轴转动。最多尝试 32 次，失败会明确报错。没有保证均匀覆盖整张桌面。
- 在 `installation.transform` 中查看 `xy_mm`、`yaw_deg`、`pivot_mm`、`attempt`。实际装配用 `translation_mm` 与 `yaw_rad`。两组参数的方向和旋转中心不同。头部视野优先覆盖更多操作姿态，`head_probes` 与 `probes` 只代表投影点。网格预检和逆运动学检查不替代全程验收。

## 运行与复验

在仓库根目录使用安装好依赖的 Python。各命令使用不同的空输出目录。

```bash
python -m engine.milli_scientific cells
python -m engine.milli_scientific run S02 --seed 2 --spatial --out ./run-s02
python -m engine.milli_scientific run S02 --robot ac --seed 0 --out ./run-ac
python -m engine.milli_scientific run S16 --robot piper --paired --seed 0 --out ./run-pair
python -m engine.milli_scientific inspect ./run-s02
python -m engine.milli_scientific diagnose ./run-ac
python -m engine.milli_scientific certify ./run-s02 --out ./proof-s02
```

默认机型调用各任务控制器。额外机型使用关节示教，报告标识为 `joint_reference`。示教仅包含关节目标、开度与仪器周期起点，未保存仿真状态或评分。每次从环境复位开始执行物理积分。S05 翻屏期间支持同步发送 116 拍经过校验的动作，S03、S17、S22 仍由公共试载接口产生 24 拍受力时序。示教在变换后的工位上按末端位姿重新求逆解，无法自行重新识别全部实验变量，包括交换样品、随机目标与仪器初值。不可达、有碰撞或没有满足量测条件都需要按失败处理。跨任务泛化应另行使用自有控制器通过环境入口评测。

## 如何读证据

1. 环境层要验证复位、动作空间、实装相机位置和保持动作下的几何，同时空动作不可拿到成功分。
2. 完整回合要求过程评分和终点主指标同时通过。每 0.5 ms 检查动力学接触和自碰。另核对每个控制帧的碰撞几何与可见三角面。检测包含允许的持物接触，成功并不等同于绝对无接触。
3. `certify` 将动作独立重新积分，逐项检查 13 个数组，另在每个物理步检查可见和碰撞两套几何。证书仅对对应模型、动作和状态有效。
4. `diagnose` 默认检查主手夹爪中心在相机中的投影，并记录手臂运动、接触时段、帧内范围与终点距离。中央区域为图像中间一半宽、一半高。指定 `--target` 可检查给定几何中心射线。投影、中心射线和可辨认整个物体是三种不同要求。
5. 复位和回位分别处理。S01、S04、S05 对稳定释放的固定工位提供独立回位验证，可运行 `python -m engine.milli_scientific.workcells.return_home EPISODE --out NEW_DIRECTORY --execute`。未释放、仍在施加载荷或不适用的工位不强行执行。回位不计入原回合得分。

部署时一起保留 workcells 目录下的 `installations.json`、`clearance.npz` 和 `control_paths.npz`。前两者提供安装、工作姿态及避障检查，最后一项仅供示教控制器使用。仓库入口不依赖采集目录。仪器响应和相机外参均为仿真模型，未做实机标定。

## 批量复验安装

以下命令对 180 个组合验证正序和反序两次复位，检查关节动作、40 个积分步、静止保持不能成功、碰撞体和可见网格。相同种子的安装记录、编译后的模型、动作与单步状态摘要必须一致，两个不同种子的模型必须不同。输出目录需要是新目录。指定 `--tasks S02 S16` 可只复验这两个任务。

```bash
python -m tools.check_scientific_layouts --out ./layout-check --seeds 11 29 --jobs 8
```
