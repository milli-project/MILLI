# PiPER 工业工位实验

`workshop-1` 提供六项独立任务。它们沿用 [控制面板](panel.zh-CN.md) 的命令行、PiPER 机器人和碰撞检查，单独记录成绩，不改动正式 63 项任务。控制默认 50 Hz，物理积分与载荷记录为 2 kHz。每回合最多 15 秒。

| 金属引头穿环 | 移动抓取 |
| --- | --- |
| ![夹住端子，送入金属引头](media/workshop-thread.png) | ![从运动的输送面上提起工件](media/workshop-conveyor.png) |

## 运行与回放

在仓库根目录运行，每次使用新的输出目录。去掉 `--video` 即可只跑物理仿真。RGB 与视频需要可用的 OpenGL 上下文，视频还需要 PyAV。

```bash
bash milli python -m milli_panel demo thread --difficulty hard --seed 1 --video --out runs/eye
bash milli python -m milli_panel demo pull --difficulty hard --seed 1 --video --out runs/draw
bash milli python -m milli_panel demo recover --negative --out runs/wrong-socket
bash milli python -m milli_panel check --tasks dial thread pull conveyor inspect recover \
  --seeds 0 1 2 3 4 --out runs/cell-check
bash milli python -m unittest tools.test_workshop tools.test_panel
```

`check` 和 `eval` 未指定任务时保持原先七项面板实验的默认范围。上面的命令选择全部六个新工位。每个种子改变工位位置及任务相关条件。同一任务和种子跨档配对。演示轨迹读取布局、做逆运动学、只发送关节命令，物体由重力、摩擦、约束和接触运动。验收要求满足功能条件并保持 0.2 秒，通过原有机器人碰撞和网格检查。

## 模型和判分

以下参数是可重复实验的设计值。质量、惯性、摩擦、刚度及载荷阈值尚未经过实物标定，不能作为设备安全限值使用。

| 任务 | easy / nominal / hard | 完成条件 | 物理反例 |
| --- | --- | --- | --- |
| `dial` 旋钮 | 轴阻力矩 8 / 16 / 25 mN·m，角度容差 ±8 / 5 / 3° | 两指夹持并转到 ±40° 或 ±55°，释放后角速度低于 0.04 rad/s | 只旋转目标角的 45% |
| `thread` 穿环 | 导环内半径 11 / 8.5 / 6.5 mm | 夹持端子，半径 4 mm 的金属引头由近侧经过孔心截面，尖端超过出口至少 12 mm，保持稳定 | 在入口前停下 |
| `pull` 拉线 | 同一组导环，线身半径 3 mm | 夹起出口侧端子，至少四个新增线段中心经孔内穿过出口，线尾仍在另一侧 | 只拉动 20 mm |
| `conveyor` 移动抓取 | 24 / 40 / 58 mm/s，托盘内半宽 37 / 32 / 28 mm | 在输送面运动时夹持并提起至少 14 mm，放入托盘、松手并停稳 | 横向偏移 40 mm 抓空 |
| `inspect` 缺针分拣 | 插针直径 6 / 4.6 / 3.4 mm | 挑出三件中缺一根针的连接器并放入分拣盘，两件良品位移不超过 4 mm | 搬走一件良品 |
| `recover` 错插恢复 | 方插座单侧间隙 3 / 1.6 / 0.85 mm | 从红色盲孔完全拔出，在绿色孔上方对准，插入 24 mm 并释放，倾角小于 2° | 拔出后插回红色孔 |

**旋钮**使用有行程止挡的转动副、干摩擦和黏性阻尼。将每个手指接触点的局部力和接触力矩转到世界坐标系，按轴心力臂求和。记录扭矩峰值与转动功。绝对扭矩连续 10 ms 超过 0.13 N·m 会锁定失败。测试还包含越过约 83° 止挡的动作。

**线缆**由十段长 13 mm 的胶囊体和带角度限位、弹性及阻尼的球铰组成，支持重力下垂、弯曲和接触。导环由 24 块相切的凸体围成，中间可穿过。穿环与拉线为两个独立初始状态，拉线预先穿好线头。材料点逐段过孔后还须越过出口平面，回退会影响计数。这是离散弯曲模型，未模拟护套拉伸、断裂或内部导体滑移。

**输送面**为有行程限制的直线输送段，驱动力限幅 8 N，行程末端减速。38 g 自由工件由接触摩擦带动。夹取和抬升时带速均需超过设定值的 80%，从夹住到提起不超过 0.7 秒。模型覆盖一次抓取窗口，未模拟循环回程带和滚筒磨损。

**分拣与恢复**使用实际缺失的插针几何和不同深度的实体插座。恢复任务从插头已经误插 7 mm 开始，目标孔沿横向独立偏移 ±5 mm。拔出后监测工件和外部支撑之间的法向载荷，超过 30 N 并持续 5 ms 即失败。场景考察对已知错插的纠正，未覆盖任意装配故障的自主诊断。

## 视觉策略

```bash
bash milli python -m milli_panel eval --agent milli_panel.workshop.vision:make \
  --tasks inspect recover --observation rgb_proprio --action pose_base \
  --width 640 --stride 25 --seeds 0 1 2 3 4 --out runs/cell-rgb
```

[示例策略](../milli_panel/workshop/vision.py)使用初始头部 RGB 图像、相机标定和本体观测。分拣时识别金色插针的连通区域，反投影后按列分组，选择只有三根针的连接器。恢复时分别定位白色插头标记和绿色插座。两者都会在夹持后检查夹爪开度，抓空或受阻即停止搬运。策略依赖已知零件尺寸、安装高度、固定颜色和光照，并不读取随机种子、缺陷编号或仿真物体状态。它只在抓取前定位，未在运动中持续视觉跟踪。

在 640×480、50 Hz 控制、每 25 步一次曝光的本地测试中，两项视觉策略对种子 0–4 的三档共完成 30/30 回合。另用种子 11、23、31、47、53 单测困难档，完成 10/10 回合。困难档恢复初版在五个种子中完成三次，快速下压造成卡边。将入口前接近和低速插入分开后，五次中最高的支撑接触力峰值由约 123 N 降至 6.1 N。结果仅适用于上述场景、动作与渲染条件。

## 读取接触轨迹

`demo` 的 `episode.json` 包含物理模型标识、布局、指令、阶段事件、几何检查和任务指标。特写回放 `review.mp4` 不进入策略观测。`trajectory.npz` 同时保存控制频率下的关节命令和物理积分频率下的接触数据，两者行数不同。位置相对于工位原点，以毫米表示。夹持载荷是手指接触法向力的标量和，与腕部净力不同。

```python
import numpy as np

with np.load("runs/draw/trajectory.npz", allow_pickle=False) as data:
    trace = dict(zip(data["columns"], data["samples"].T))
    print(trace["drawn_links"][-1], trace["eye_normal_N"].max())
```

`check` 分别保存每个正反例到 `episodes.jsonl`。反例必须出现指定的物理行为，且仿真和几何检查有效。正反例通过率用于回归验证，策略成功率由 `eval` 另行统计。
