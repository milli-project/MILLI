# PiPER 工业工位实验 · workshop-3

六项独立任务沿用 [控制面板](panel.zh-CN.md) 的命令行、PiPER 控制接口和 MILLI 的碰撞检查。每回合最多 15 秒，默认 50 Hz 控制、2 kHz 积分和接触采样。**这组实验与正式 63 项分别计分。** 本次只改变方孔恢复工装和判据。历史 `workshop-1`、`workshop-2` 的成绩请按版本分别保存。

本页的 PiPER 图像来自 MuJoCo 快速渲染，用于检查几何和可见性。需要核对微米级接触和光学外观时，请看单独的 [AC-One 六针排针装配实验](icsp-guarded.zh-CN.md)。两个工位的任务、相机和评分相互独立。

## 先运行一项

从已安装 MILLI 的仓库根目录运行，每次选择新目录。物理回归不需要图形界面。视频与 RGB 需要 MuJoCo 能建立 OpenGL 上下文，编码另需 PyAV。

```bash
bash milli python -m milli_panel demo pull --difficulty hard --seed 1 --video --out runs/draw
bash milli python -m milli_panel demo recover --negative --out runs/wrong-socket
bash milli python -m milli_panel check --tasks dial thread pull conveyor inspect recover \
  --seeds 0 1 2 3 4 --out runs/workshop-check
bash milli python -m unittest discover -s tools -p 'test_workshop*.py'
```

`check` 和 `eval` 默认仍运行七项面板任务。使用上面的 `--tasks` 选择六项工业工位。固定种子后，按档位对照同一组采样条件。参考程序可访问布局并做逆运动学，只向机器人发关节命令。所有工件用物理接触驱动。正例须满足功能条件并连续稳定 0.2 秒，通过机器人碰撞和可视网格检查。每个负例还要证明执行了预期的错误动作，几何违规或控制故障不会算作有效反例。

## 场景与难度

| 任务 | easy / nominal / hard | 关键物理证据 | 反例 |
| --- | --- | --- | --- |
| `dial` 旋钮 | 轴阻力矩 8 / 16 / 25 mN·m，角度容差 ±8 / 5 / 3° | 双指夹持转至 ±40° 或 ±55°，松开后角速度低于 0.04 rad/s | 转到目标角的 45% |
| `thread` 引头穿环 | 喉口半径 11 / 8.5 / 6.5 mm | 半径 4 mm 的金属引头经入口、中面、出口，伸出出口至少 12 mm | 在入口前停下 |
| `pull` 线身牵引 | 同一套导环，线身半径 3 mm | 至少四个新增材料点穿过三道截面，线身仍穿在环内 | 只拉动 20 mm |
| `conveyor` 动态截取 | 24 / 40 / 58 mm/s，托盘内半宽 37 / 32 / 28 mm | 运动中接触并夹住工件，抬高 14 mm，再放稳 | 横向偏移 40 mm 抓空 |
| `inspect` 缺针分拣 | 板位散布 ±0 / 2 / 5 mm，朝向 ±0 / 4 / 9°，托盘内半宽 35 / 30 / 26 mm | 找到缺一根针的 2×3 排针板，夹住载具并分拣，保留两件良品 | 搬走良品 |
| `recover` 错插恢复 | 方孔**单侧**间隙 1.2 / 0.6 / 0.275 mm | 从红色盲孔完全拔出，在绿色孔口上方对准，双指送到肩隙不超过 0.7 mm 后松开，肩面承重并稳定在 24 mm 深处 | 拔出后插回红孔 |

### 旋钮与移动抓取

| 旋钮 | 动力辊道 |
| --- | --- |
| ![带止挡、指针和圆角夹持面的旋钮](media/workshop-dial.png) | ![在旋转辊道上截取工件](media/workshop-conveyor.png) |

- **接触扭矩。** 参考 [RoboCasa](https://arxiv.org/abs/2406.02523) 的旋钮角度任务。阻力矩选在 [Alps Alpine RK271111001T](https://tech.alpsalpine.com/e/products/detail/RK271111001T/) 给出的 8–35 mN·m 量级内。模型将接触力和力矩转回世界系，按相对轴心的力臂求和，再对角位移积分。验证两指在旋柄对向宽面上分别承担至少 0.25 N 的载荷。未有效夹持时累计转角超过 1°，或绝对扭矩连续 10 ms 超过 0.13 N·m，均锁定失败。转子按模型体积与指定密度求惯性。约 ±83° 的止挡、过载线与几何属于实验设计，与该电位器规格不同。
- **动力辊道。** 参考 [Burkhardt 等的移动抓取实验，§IV.A](https://arxiv.org/abs/2310.17923) 设置运动中抓取与速度分组。52 根直径 7.6 mm、节距 8 mm 的辊子分别有转动副，合计切向驱动力上限 8 N。38 g 工件由接触摩擦带动。判分先验证随辊输送，再检查夹持瞬间工件和承载辊子的速度，以及离开辊面后持续夹持抬升的过程。停车后再搬进盘不能得分。托盘判定检查工件包络、底面支撑、线速度与角速度。

### 线缆及导环

![金属引头与导环](media/workshop-thread.png)

线密度 29 g/m 和弯曲刚度 EI = 1.6×10⁻⁴ N·m² 沿用 [MILLI 网线模型](../engine/ethernet/cord.py) 的研究假设。10 段各长 13 mm，球铰转动刚度按 EI 除以段长计算。每段用圆柱惯性和胶囊碰撞体，金属套管和夹持块按各自质量计算组合质心。导环由 24 个凸扇区拼接，厚 12 mm，两侧都有 1 mm × 45° 倒角。

[The Grasp Loop Signature](https://arxiv.org/abs/2403.01611) 讨论柔性体与周边物件的穿绕关系。本场景针对单孔使用三个有序截面和线身中线相交检查。引头穿环另检查倾斜杆相对喉口的完整净空。拉线从已穿好的独立初态开始，反向退出撤销进度，折返或绕环不算通过。导环接触穿透超过 0.25 mm 锁定失败。没有模拟护套拉伸、内部导体滑移和断裂。

### ICSP 分拣与方孔恢复

![缺针分拣的快速渲染，左侧为工位全景，右侧为运动中的腕部相机](media/workshop-inspect.png)

![从红色盲孔拔出方插头，朝向绿色插座移动](media/workshop-recover.png)

- **ICSP 分拣。** 参考 [MVTec LOCO AD](https://www.mvtec.com/research-teaching/datasets/mvtec-loco-ad) 对必需组件缺失的定义，直接复用 [MILLI ICSP 排针网格](../assets/electronics/icsp_header/model.xml) 和[原任务的针序、质量参数](../engine/throughhole/model.py)。三档均为 2.54 mm 节距、0.635 mm 方针，故障件同时移除对应针柱、针尾及质量。两指必须接触载具两侧，针脚载荷单独记录。良品位移超过 4 mm 或旋转超过 5° 即失败。板上器件和机械载具为实验设计，未模拟针脚塑性或通电状态。
- **方孔恢复。** 参考 [NIST 插装板的拔出与重插任务](https://tsapps.nist.gov/publication/get_pdf.cfm?pub_id=923756#page=6) 以及 [IndustReal 表 XII](https://arxiv.org/pdf/2305.17110#page=20) 的间隙与偏航范围。[IndustRealKit](https://github.com/NVlabs/industrealkit) 说明配合件实测总间隙为 0.5–0.6 mm。困难档采用 16 mm 方杆与 16.55 mm 方孔，目标孔横向偏移 ±8 mm、偏转 ±5°，孔口和杆端分别有 1.5 和 0.7 mm 的 45° 倒角。检查插头从 7 mm 深盲孔完整拔出、方杆两端投影净空、肩部四角最大间隙、实际支撑及释放后的姿态。工件与工装穿透超过 0.12 mm，或拔出后支撑载荷超过 30 N 并持续 5 ms，均锁定失败。任务从已知错插开始，未覆盖任意故障诊断。

## 视觉策略及回放

```bash
bash milli python -m milli_panel eval --agent milli_panel.workshop.vision:make \
  --tasks inspect recover --observation rgb_proprio --action pose_base \
  --width 640 --stride 25 --seeds 0 1 2 3 4 --out runs/cell-rgb

bash milli python -m milli_panel eval --agent milli_panel.workshop.vision:make \
  --tasks inspect recover --levels hard --observation rgb_proprio --action pose_base \
  --width 640 --stride 25 --seeds 2 --video --out runs/cell-replay
```

[视觉基线](../milli_panel/workshop/vision.py) 使用机载 RGB、标定、本体观测与已知尺寸。分拣先定位绿色盘，再让腕部相机依次移到三块板上方，等待稳定后的新曝光。根据四个定位点估计每块板的位置与偏航，检查六处应有针位。恢复任务从头部图像估计白色标记和绿色插座的姿态，接近孔口后低速插入。两项都检查实际夹爪开度。没有足够图像证据时保持姿态。策略依赖已知安装高度、标记、颜色和光照，不能据此推断真实产线的泛化能力。

`eval --video` 在任务名、档位、种子对应的子目录生成 `review.mp4`。ICSP 回放并排展示工位和腕部视角。视频按物理状态离线重绘，策略仍然只接收指定曝光频率与分辨率的机载图像。结果分别保存在 `episodes.jsonl` 和 `summary.json`。

## 物理校验与数据

- [转动功测试](../tools/test_workshop_dial.py)比较接触做功、轴摩擦和黏性耗散，并用单指偏推验证拒绝路径。
- [线缆测试](../tools/test_workshop_cable.py)在 0.1 倍重力下对比悬臂小挠度与离散静力预测，检查回退、跳过截面及折返。
- [输送测试](../tools/test_workshop_conveyor.py)覆盖完整停车、双方去摩擦后工件不随动、停车后才夹取。
- [配合与排针测试](../tools/test_workshop_fit.py)直接测量编译后的网格尺寸，并检查中心对准但边角干涉的情况。

`demo` 保存布局、模型标识、事件和结果到 `episode.json`。在 `trajectory.npz` 中，关节命令按控制频率记录，接触轨迹按积分频率记录。位置相对于工位原点。法向力标量和与腕部净力不同。`belt_mm` 表示平均辊面弧长，实际工件位移应由 `y_mm` 计算。

```python
import numpy as np

with np.load("runs/draw/trajectory.npz", allow_pickle=False) as data:
    trace = dict(zip(data["columns"], data["samples"].T))
    print(trace["drawn_links"][-1], trace["eye_normal_N"].max())
```

所有量级参照、物理回归和低重力测试只用于验证建模假设与实现的一致性。摩擦、刚度、阻尼、工装和判分阈值仍需实物标定，不能作为硬件安全限值。

### 提前松手对照

旧工装的目标孔底面和肩面会同时承重，工件也能在孔口松爪后靠重力落座。新版在目标孔底铣出 1 mm 退让槽，单独累加手柄肩面与孔口承载面之间向上的接触力。摩擦卡住杆身或杆尖触底都不能代替肩面支撑。夹爪必须在同一次插入中双侧接触并送至剩余肩隙不超过一个杆端倒角长度，松开后肩面须连续 0.2 s 承受至少 50% 的工件重力。

困难档种子 2 的两条轨迹最后均插入 24.00 mm，肩面负载均为 0.35316 N。区别发生在松手前。

| 操作 | 最后双指夹持时的最大肩隙 | 接触峰值 | 结果 |
| --- | ---: | ---: | --- |
| 送至座面附近 | 0.336 mm | 2.26 N | 通过 |
| 提前松手 | 2.190 mm | 7.08 N | 拒绝 |

在三档各复测这一对动作，3 个完整送入均通过，3 个提前松手均被拒绝。0.7 mm 和 50% 是本实验的判据，尚未用实物标定。报告含 `guided_to_seat`、`last_grip_gap_mm`、`shoulder_support_N`，逐步数据另含 `bilateral_grip`。

## 本地验证记录

以下全套成绩来自历史 `workshop-2`。50 Hz 参考动作、种子 0–4、三档六项共 90 次完成，90 个指定反例均被正确拒绝。视觉基线在 640×480、每 25 步一次曝光下，分拣与恢复共完成 30/30 次。另用 71、89、97、101、113 五个种子只测困难档，完成 10/10 次。样本范围局限于上述布局、固定灯光和已知的工位尺寸。

以下快慢下压对照已在 `workshop-3` 全部复跑。困难档恢复的五对参考动作保持孔宽、角度、求解器、释放位置与判分不变，只改变最后约 28 mm 的下压时间。以下数字是拔出后工件与工装之间的法向载荷峰值，单位 N。

| 下压时间 | 种子 0 | 1 | 2 | 3 | 4 |
| --- | ---: | ---: | ---: | ---: | ---: |
| 1.75 s | 23.48 | 23.22 | 22.75 | 23.22 | 23.06 |
| 3.70 s | 2.28 | 2.58 | 2.26 | 2.94 | 2.58 |

两组都能插到底。默认参考动作采用较慢的末段，下压时间增加 1.95 秒。该比较不包含视觉定位误差。用以下命令复验种子 0，读取 `episode.json` 中的 `report.peak_socket_N`。

```bash
bash milli python -m milli_panel demo recover --difficulty hard --seed 0 --insert-seconds 1.75 --out runs/fast
bash milli python -m milli_panel demo recover --difficulty hard --seed 0 --insert-seconds 3.70 --out runs/slow
```
