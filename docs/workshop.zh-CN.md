# PiPER 工业工位实验 · workshop-4

八项任务沿用[控制面板](panel.zh-CN.md)的 PiPER 控制接口和 MILLI 碰撞检查。每回合最多 15 秒，默认 50 Hz 控制、2 kHz 积分与接触采样。**工业实验和正式 63 项分开计分。** 跨版本比较时须保留任务版本、控制频率、渲染后端和种子。

| 弹簧钢球分度 | 有凸缘的青铜轴套 |
| --- | --- |
| ![松手后钢球卡入凸轮槽底](media/workshop-v4/index-detail-final.png) | ![轴套、供料座及两根相同直径的定位轴](media/workshop-v4/sleeve-review-0.png) |

图像来自已跑过评分的物理轨迹。除标注为机载的图像外，均为离线复查机位。近景可检查孔口、凸轮和安装关系，不能用来推断策略的视觉能力。针脚插装另见 [AC-One 六针排针实验](icsp-guarded.zh-CN.md)。

## 先运行一项

从已安装 MILLI 的仓库根目录运行，每次选择新目录。物理回归不需要图形界面。快速 RGB 与视频需要 MuJoCo 能建立 OpenGL 上下文，编码另需 PyAV。光线追踪需要[完整安装](guide.md#installation)中的 Cycles 环境。

```bash
bash milli python -m milli_panel demo pull --difficulty hard --seed 1 --video --out runs/draw
bash milli python -m milli_panel demo recover --negative --out runs/wrong-socket
bash milli python -m milli_panel check --tasks dial thread pull conveyor inspect recover index sleeve \
  --seeds 0 1 2 3 4 --out runs/workshop-check
bash milli python -m unittest discover -s tools -p 'test_workshop*.py'
```

`check` 和 `eval` 默认仍运行七项面板任务。使用上面的 `--tasks` 选择八项工业工位。固定种子后，按档位对照同一组采样条件。参考程序可访问布局并做逆运动学，只向机器人发关节命令。所有工件用物理接触驱动。正例须满足功能条件并连续稳定 0.2 秒，通过机器人碰撞和可视网格检查。每个负例还要证明执行了预期的错误动作，几何违规或控制故障不会算作有效反例。

## 场景与难度

| 任务 | easy / nominal / hard | 关键物理证据 | 反例 |
| --- | --- | --- | --- |
| `index` 弹簧钢球分度 | 12 / 18 / 24 齿，角度容差 ±2 / 1.5 / 1° | 双指越过相应齿数，松开后钢球复位，弹簧与齿面均承载 | 停在相邻槽 |
| `sleeve` 轴套装配 | Ø14 mm 立轴，最小径向间隙 0.60 / 0.30 / 0.15 mm | 提离供料座，导入绿色座的立轴，夹持至接近座面，释放后凸缘承重 | 完整套到错误立轴 |
| `dial` 旋钮 | 轴阻力矩 8 / 16 / 25 mN·m，角度容差 ±8 / 5 / 3° | 双指夹持转至 ±40° 或 ±55°，松开后角速度低于 0.04 rad/s | 转到目标角的 45% |
| `thread` 引头穿环 | 喉口半径 11 / 8.5 / 6.5 mm | 半径 4 mm 的金属引头经入口、中面、出口，伸出出口至少 12 mm | 在入口前停下 |
| `pull` 线身牵引 | 同一套导环，线身半径 3 mm | 至少四个新增材料点穿过三道截面，线身仍穿在环内 | 只拉动 20 mm |
| `conveyor` 动态截取 | 24 / 40 / 58 mm/s，托盘内半宽 37 / 32 / 28 mm | 运动中接触并夹住工件，抬高 14 mm，再放稳 | 横向偏移 40 mm 抓空 |
| `inspect` 缺针分拣 | 板位散布 ±0 / 2 / 5 mm，朝向 ±0 / 4 / 9°，托盘内半宽 35 / 30 / 26 mm | 找到缺一根针的 2×3 排针板，夹住载具并分拣，保留两件良品 | 搬走良品 |
| `recover` 错插恢复 | 方孔**单侧**间隙 1.2 / 0.6 / 0.275 mm | 从红色盲孔完全拔出，在绿色孔口上方对准，双指送到肩隙不超过 0.7 mm 后松开，肩面承重并稳定在 24 mm 深处 | 拔出后插回红孔 |

### 分度和轴套的对照实验

| 正常分度松手后 | 轴套在导向段与立轴接触 |
| --- | --- |
| ![指针到达目标槽](media/workshop-v4/index-review-final.png) | ![夹指保持轴套对准](media/workshop-v4/sleeve-detail-engaged.png) |

**分度。** 钢球随直线导向件平移，接触由凸轮实体产生。弹簧刚度为 650 / 850 / 1000 N/m，预载为 0.85 / 1 / 1.2 N。只有钢球已经越过齿峰并回落至槽底附近、残余行程小于 0.08 mm、弹簧力和齿面法向力均超过预载一半时，机械定位才有效。未模拟钢球自转与材料磨损。

困难档种子 1 复用同一组关节命令，仅在对照组将弹簧刚度设为零。两次终态指针角度都在 45° 的 0.00002° 内。正常件钢球末端相对槽底偏差为 −0.019 mm，峰值扭矩 30.07 mN·m，接触做功 4.77 mJ。失效件偏差为 +1.070 mm，末端齿面载荷为零，接触做功 1.89 mJ，评分拒绝。负偏差反映接触求解器的柔顺性。

**轴套。** 青铜套长 22 mm，筒体外径 22 mm，夹持平面间距 20 mm，凸缘直径 28 mm。两圈各用 48 个凸扇区形成真实通孔。孔的最小内径为 15.20 / 14.60 / 14.30 mm，入口倒角 0.8 mm，轴端倒角 1 mm。多边形的相对相位可使实际径向间隙增大约 0.015 mm。按实体体积和假设密度 8500 kg/m³ 计算惯量。检查三点支承、双侧夹持和松手时机。[松手后的轴套近景](media/workshop-v4/sleeve-detail-final.png)可复查轴端伸出量与夹指位置。工装穿透超过 0.10 mm 或接触过载超过 20 N 持续 5 ms 时锁定失败。

在种子 2 上，每一行固定相同的横向偏差，三档复用同一条关节命令序列，成功后提前终止。下表每格依次给出立轴法向载荷峰值（N）与冲量（N·s）。六次都能落座，但间隙减小会明显增加导向载荷。该实验仅用于观察接触代价，不能据此推断策略成功率。

| 横向偏差 | easy | nominal | hard |
| --- | ---: | ---: | ---: |
| +0.35 mm | 0.00 / 0.00 | 10.94 / 2.47 | 11.67 / 6.17 |
| +0.60 mm | 10.90 / 1.35 | 12.44 / 8.57 | 15.24 / 13.54 |

[对照数据与动作摘要](media/workshop-v4/mechanics.json)可用以下命令复算。单次试验可用 `--offset-mm` 指定 ±1 mm 内的有符号偏差。

```bash
bash milli python -m tools.workshop_mechanics --out runs/mechanics
bash milli python -m milli_panel demo sleeve --difficulty hard --seed 2 --offset-mm 0.35 --out runs/fit
```

### 旋钮与移动抓取

| 旋钮 | 动力辊道 |
| --- | --- |
| ![带止挡、指针和圆角夹持面的旋钮](media/workshop-v4/dial-review-final.png) | ![在旋转辊道上截取工件](media/workshop-v4/conveyor-review-grasp.png) |

- **接触扭矩。** 参考 [RoboCasa](https://arxiv.org/abs/2406.02523) 的旋钮角度任务。阻力矩选在 [Alps Alpine RK271111001T](https://tech.alpsalpine.com/e/products/detail/RK271111001T/) 给出的 8–35 mN·m 量级内。模型将接触力和力矩转回世界系，按相对轴心的力臂求和，再对角位移积分。验证两指在旋柄对向宽面上分别承担至少 0.25 N 的载荷。未有效夹持时累计转角超过 1°，或绝对扭矩连续 10 ms 超过 0.13 N·m，均锁定失败。转子按模型体积与指定密度求惯性。约 ±83° 的止挡、过载线与几何属于实验设计，与该电位器规格不同。
- **动力辊道。** 参考 [Burkhardt 等的移动抓取实验，§IV.A](https://arxiv.org/abs/2310.17923) 设置运动中抓取与速度分组。52 根直径 7.6 mm、节距 8 mm 的辊子分别有转动副，合计切向驱动力上限 8 N。辊面宽 74 mm，按钢轴、铝芯及聚氨酯外层的同轴惯量驱动。[104 个轴端](media/workshop-v4/conveyor-detail-90.png)有可见的轴颈、轴承端面与密封圈，内部轴承用转动副和黏性阻力近似。搬运件由底座、密封垫、铝盖、螺钉及铭牌构成，合计 40.526 g，完全由辊面摩擦带动。判分先验证随辊输送，再检查夹持瞬间工件和承载辊子的速度，以及离开辊面后持续夹持抬升的过程。停车后再搬进盘不能得分。托盘判定检查工件包络、底面支撑、线速度与角速度。

### 线缆及导环

| 引头通过出口截面 | 夹住端子拉出线身 |
| --- | --- |
| ![中空引头穿过有倒角的导环](media/workshop-v4/thread-detail-through_eye.png) | ![从另一侧观察线身和阶梯护套](media/workshop-v4/pull-detail-183.png) |

线密度 29 g/m 和弯曲刚度 EI = 1.6×10⁻⁴ N·m² 沿用 [MILLI 网线模型](../engine/ethernet/cord.py) 的研究假设。10 段各长 13 mm，球铰转动刚度按 EI 除以段长计算。每段用圆柱惯性和胶囊碰撞体，引头按开口黄铜薄壁管积分惯量，外接直径 8 mm，最小内径约 7.06 mm，鼻端倒角 0.2 mm，后端有 8 mm 阶梯护套。导环由 24 个凸扇区拼接，厚 12 mm，两侧都有 1 mm × 45° 倒角。

[The Grasp Loop Signature](https://arxiv.org/abs/2403.01611) 讨论柔性体与周边物件的穿绕关系。本场景针对单孔使用三个有序截面和线身中线相交检查。对引头及倾斜线身的完整截面检查双侧倒角和喉口净空，记录首次碰环时间、接触时长及冲量。拉线从已穿好的独立初态开始，反向退出撤销进度，折返或绕环不算通过。导环接触穿透超过 0.25 mm 锁定失败。没有模拟护套拉伸、内部导体滑移和断裂。

### ICSP 分拣与方孔恢复

| 离线微距检查 | 同一时刻的机载腕部视野 |
| --- | --- |
| ![板上排针、SMD 器件与紧固件](media/workshop-v4/inspect-detail-0.png) | ![腕部原始视角保留遮挡](media/workshop-v4/inspect-wrist-0.png) |

![从红色盲孔拔出方插头，朝向绿色插座移动](media/workshop-v4/recover-review-aligned.png)

- **ICSP 分拣。** 参考 [MVTec LOCO AD](https://www.mvtec.com/research-teaching/datasets/mvtec-loco-ad) 对必需组件缺失的定义，直接复用 [MILLI ICSP 排针网格](../assets/electronics/icsp_header/model.xml) 和[原任务的针序、质量参数](../engine/throughhole/model.py)。三档均为 2.54 mm 节距、0.635 mm 方针，故障件同时移除对应针柱、针尾及质量。PCB 设六个直径 0.95 mm 的十六边形通孔，针尾下方留 0.66 mm 空间。板上补齐紧固件、电阻端帽、焊盘和 1.27 mm 节距的弯脚。两指必须接触载具两侧。每根外露针汇总自己的法向力，任一针达到 0.05 N 即记为 `lead_contact`。这是禁触实验阈值，不能用于预测损坏。良品位移超过 4 mm 或旋转超过 5° 即失败。板上器件和机械载具为实验设计，未模拟针脚塑性或通电状态。
- **方孔恢复。** 参考 [NIST 插装板的拔出与重插任务](https://tsapps.nist.gov/publication/get_pdf.cfm?pub_id=923756#page=6) 以及 [IndustReal 表 XII](https://arxiv.org/pdf/2305.17110#page=20) 的间隙与偏航范围。[IndustRealKit](https://github.com/NVlabs/industrealkit) 说明配合件实测总间隙为 0.5–0.6 mm。困难档采用 16 mm 方杆与 16.55 mm 方孔，目标孔横向偏移 ±8 mm、偏转 ±5°，孔口和杆端分别有 1.5 和 0.7 mm 的 45° 倒角。检查插头从 7 mm 深盲孔完整拔出、方杆两端投影净空、肩部四角最大间隙、实际支撑及释放后的姿态。工件与工装穿透超过 0.12 mm，或拔出后支撑载荷超过 30 N 并持续 5 ms，均锁定失败。任务从已知错插开始，未覆盖任意故障诊断。

## 从评分轨迹复查外观与接触

```bash
bash milli python -m milli_panel demo index --difficulty hard --seed 1 --out runs/index
bash milli python -m milli_panel render runs/index --shots review-final detail-final head-0 wrist-grasp \
  --width 864 --samples 16 --threads 4 --out runs/index-views
```

- `render` 校验轨迹文件摘要与模型版本，从初态重放动作，逐帧核对关节和工件状态、逐积分步核对接触记录，最后核对判分。旧版缺少姿态序列的记录需要重新执行 `demo`。同一软件与平台下使用精确比较，跨平台浮点差异可能导致拒绝。
- `review` 和 `detail` 为离线相机。机载相机依照实际挂载位姿投影。后缀可以是从零开始的控制步、`final` 或事件名，事件取发生后的第一帧。渲染时保留夹爪遮挡。面板的七个任务也能使用同一接口。
- Cycles 读取编译后的可见物体和机器人 CAD。导环、引头和轴套去除扇区内部公共面，保留物理孔径。线身沿各关节的实际位置生成。材质、印字、微小边缘圆角和工作室灯光只影响画面。每次运行的 `frames.json` 记录相机、物理时刻、投影误差和文件摘要。参见[所用图像的复查记录](media/workshop-v4/frames.json)。
- 策略在线评测可用 `eval --renderer cycles --samples 4 --threads 4` 配合 RGB 观测，或在 Python 的 `environment` 中指定 `renderer="cycles"`。只提供正式机载视图。默认的 `mujoco` 快速渲染和 `--video` 快速复查保留原路径。原生基线和 Cycles 适配版使用独立的策略入口。

## 视觉策略及回放

[完整的 Cycles 对照实验和逐回合结果](workshop-vision.zh-CN.md)覆盖已有视觉策略的 `inspect` 和 `recover`。两者共用运动控制器，保留原生基线 `make`，光追适配版入口为 `make_cycles`。以下首条命令跑三档五种子，共 30 回合。

```bash
bash milli python -m milli_panel eval --agent milli_panel.workshop.vision:make_cycles \
  --tasks inspect recover --observation rgb_proprio --action pose_base \
  --width 640 --stride 25 --seeds 0 1 2 3 4 --renderer cycles --samples 4 --threads 4 \
  --on-demand --save-rgb --out runs/cell-cycles
```

原生 MuJoCo 基线与快速回放可用以下命令运行。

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

新增[轴套净空与承重测试](../tools/test_workshop_sleeve.py)、[针脚误碰实验](../tools/test_workshop_inspection.py)和[渲染几何与回放校验](../tools/test_workshop_optics.py)。

- [转动功测试](../tools/test_workshop_dial.py)比较接触做功、轴摩擦和黏性耗散，并用单指偏推验证拒绝路径。
- [线缆测试](../tools/test_workshop_cable.py)在 0.1 倍重力下对比悬臂小挠度与离散静力预测，检查回退、跳过截面及折返。
- [输送测试](../tools/test_workshop_conveyor.py)覆盖完整停车、双方去摩擦后工件不随动、停车后才夹取。
- [配合与排针测试](../tools/test_workshop_fit.py)直接测量编译后的网格尺寸，并检查中心对准但边角干涉的情况。

`demo` 保存布局、模型标识、事件和结果到 `episode.json`。在 `trajectory.npz` 中，关节命令按控制频率记录，`qpos` 额外包含初始帧，接触轨迹按积分频率记录。位置相对于工位原点。法向力标量和与腕部净力不同。`belt_mm` 表示平均辊面弧长，实际工件位移应由 `y_mm` 计算。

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

`workshop-4` 采用种子 2、50 Hz 关节控制，八项三档各运行一对轨迹。24 个参考动作完成，24 个定向反例按预期被拒绝。参考动作可读布局，这组结果只验证物理与评分。

缺针分拣另用原生 MuJoCo RGB 视觉基线运行种子 0–4，三档共完成 15/15 次。分辨率为 640×480，每 25 个控制步曝光一次。误碰对照将合爪后下探的 TCP 高度从相对板心 26.90 mm 降为 26.34 mm。两次都把缺针板送至距托盘中心 0.044 mm 以内，后者触及良品排针，单针峰值 1.505 N，判为失败。

另以困难档种子 2、864×648、16 样本在 CPU 上比对 Cycles 在线腕部图像与相同步骤的离线机载图像。初始帧的最大像素差为零。该检查只验证成像一致性。后续的[闭环成绩](workshop-vision.zh-CN.md)单独使用 640×480、每像素 4 个样本。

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
