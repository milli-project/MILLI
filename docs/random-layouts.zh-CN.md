# 随机布局评测

[English](random-layouts.md) · [任务编号](tasks.md) · [固定案例](guide.md) · [可运行的对照示例](../examples/random_layouts.py)

请在当前源码目录运行 `bash install.sh` 或 `.\install.cmd` 完成安装。每次评测使用新目录。工业固定、工业随机和生活任务均使用 [`milli.robot/1` 接口](robot-interface.zh-CN.md)。

## 先跑两步

完整 `test` 自动导出[全局和输入视频](evaluation.zh-CN.md)。原始文件在 `records/raw/<variant>/<episode>/`。下面的短测加 `--videos` 即可得到同样的结构。

```bash
bash milli test 1 runs/new --arm ac --agent hold --frames 2 --record
bash milli audit runs/new
bash milli record-info runs/new
bash milli python examples/random_layouts.py
```

```powershell
.\milli.cmd test 1 runs\new --arm ac --agent hold --frames 2 --record
.\milli.cmd audit runs\new
.\milli.cmd record-info runs\new
.\milli.cmd python examples\random_layouts.py
```

`hold` 重复当前关节目标，只测试接口。`verified: true` 表示动作和观测可复放。`strict: false` 表示没有完成装配。正式评测时将 `hold` 改成 `my_policy:make`，用 `--plugins PATH` 指向可信策略目录，去掉 `--frames`。工厂函数收到任务、机载相机、控制频率、动作边界等信息，可返回接收观测的函数、有 `act` 方法的对象，或策略和技能字典组成的二元组。可参考[分块输出动作示例](../examples/hold_policy.py)。

## 工业装配难度梯度

在随机布局中用 `--difficulty easy|nominal|hard` 选择物理难度。省略参数与 `nominal` 完全一致，沿用原始模型、布局格式和评分。简单档和困难档修改 MuJoCo 碰撞几何或弹簧参数，保留原来的控制频率、时限、判分条件和安全限制。仅下表中的任务支持这两个实验档。

| 任务编号 | 配合部位 | easy | nominal | hard |
| --- | --- | ---: | ---: | ---: |
| 04、05、08 | M3 插入、旋紧、全循环的导向孔直径 | 3.30 mm | 3.14 mm | 3.06 mm |
| 06 | M3 反拧的内六角槽对边宽度 | 2.62 mm | 2.56 mm | 2.53 mm |
| 10 | FFC 侧向导轨入口宽度 | 6.70 mm | 6.57 mm | 6.53 mm |
| 11 | M.2 防呆键槽宽度 | 1.25 mm | 1.20 mm | 1.15 mm |
| 12 | DIN 导轨卡扣弹簧刚度 | 0.56 N/mm | 0.94 N/mm | 1.40 N/mm |
| 13、14 | 接线端子套环入口直径 | 4.10 mm | 3.94 mm | 3.77 mm |
| 15、16、17 | 6004 轴承内圈与立轴的单边间隙 | 34 µm | 14 µm | 5 µm |
| 18 | O 形圈槽宽 | 3.55 mm | 3.30 mm | 2.88 mm |
| 21、22 | 镜片与镜筒定位段的单边间隙 | 155 µm | 42 µm | 23 µm |
| 23–25 | 弹性线夹开口宽度 | 3.32 mm | 2.90 mm | 2.44 mm |
| 26–29 | 载玻片夹具通道高度 | 1.22 mm | 1.098 mm | 1.04 mm |
| 30、32、33 | 量规销与孔的单边间隙 | 47.5 µm | 10 µm | 2.5 µm |

[对照实验指南](benchmark-studies.zh-CN.md)涵盖 25 个任务和 12 类物理参数。线缆直径为 3.60 mm，线夹每侧需要弹开 140、350、580 µm。DIN 导轨卡扣改变刚度时保持阻尼比不变。表中是仿真设计值，非制造公差标准。

M3 螺钉保持 3 mm 公称直径和 0.5 mm 螺距。改变上部 6 mm 光孔时，内外螺纹都保持原样。反拧从已受载状态开始，缩孔会导致初始穿透，所以只调整尚未与 2.50 mm 扳手接触的六角槽。07 归位沿用原存档。轴承档位采用已有的轴径和内圈尺寸组合。镜片档位保持玻璃尺寸不变。

```bash
bash milli test 5 runs/m3-hard --difficulty hard --seed 0 --agent hold --frames 2 --observation proprio --record
bash milli audit runs/m3-hard
bash milli eval --plan examples/industrial_difficulty.json --out runs/fit-demo --video-renderer mujoco --video-width 640
bash milli verify-export runs/fit-demo
bash milli python -m tools.test_industrial_difficulty
```

Python 可用 `environment(task_id="m3-drive", difficulty="hard", observation="proprio")`。在 `reset(seed=0)` 后，评测端可从 `env.manifest["difficulty"]` 或 `layout.json` 读取实验档位、模型变体和设计参数。原始档没有该字段。用相同任务、种子、机器人和起始姿态做对照，并核对 `attempt` 和 `placement`。实验档分组保存，勿与统一基准合并计分。

[示例计划](../examples/industrial_difficulty.json) 对四种配合各跑三档。每回合保持关节目标两步，只检查执行和复放。实际策略实验应替换 `agent`、删除 `frames`，并用多组配对种子统计成功率、耗时与安全违规率。

### 接触验证

测试在独立数据副本中对齐零件，固定插入深度，沿一个方向以 1 µm 分辨率二分查找首次碰壁的横向偏移。种子 0 下，按 easy、nominal、hard 排列，M3 导向孔为 150、70、31 µm，内六角为 61、31、16 µm，轴承为 35、15、6 µm，镜片为 151、38、19 µm。镜筒截面由直线段近似圆弧，接触会略早于标称半径。以上数值只描述该截面的几何容差。间隙更大也可能增加晃动或扳手空行程，任务成功率仍需用实际策略测量。

## 同一摆位，两种起点

```bash
bash milli test 1 runs/home --seed 42 --agent hold --frames 1 --observation proprio
bash milli test 1 runs/ready --seed 42 --posture ready --agent hold --frames 1 --observation proprio
```

- `test N` 以任务编号进入随机评测。省略 `--seed` 自动抽取新的 32 位无符号整数。相同构建、任务、本体和种子用于复测。不同本体采用各自的可达范围与相机，同一整数不保证坐标一致。
- 31 个料位任务默认用 `home`。物料在料座上，机械臂从各自的待机位出发。策略从第一步起负责找物、接近、抓取及后续操作。`ready` 把起点改到料座附近，物料仍未夹持。多槽料盘可以从料盘上方开始，仍需选择指令指定的物件。
- M3 反拧与归位（任务 06 和 07）只允许 `handoff`，省略姿态参数会自动选择。每个任务按种子从四个归档中加载已有的接触状态。夹持、螺纹和工件位置保留，只重新摆放空料座及空扳手架。
- `run base/01-ac-n00` 指定登记的工件和种子。固定评测单独计分。随机评测应分别列出待机、预抓取和交接三种起点。

## Python 接口

```python
from milli_sim import environment

def evaluate(policy, seed=None):
    with environment(task_id="rj45", robot="ac", observation="rgb_proprio",
                     command="joint", hz=20) as (task, env):
        obs, _ = env.reset(seed=seed)
        while True:
            action = policy(obs)
            obs, reward, done, timeout, _ = env.step(action)
            if done or timeout:
                return env.report(), env.manifest
```

同一环境再次调用 `reset()` 就会重新摆放，`reset(seed=n)` 可复测。每轮选中的操作臂可能改变，双臂本体停靠的另一只手仍有画面。重置后再读取相机名称和动作边界。评测器也可用 `env.prepare(seed)` 先确定接口并缓存首帧，随后的重置消费首帧。重置前访问动作或观测空间同样会准备一个样本。底层资产依赖工作目录，建议每个进程独立运行一个环境。

## 策略控制什么

固定 `run` 和随机 `test` 默认使用 `--views mounted`。AC-One 的视觉观测包含 `head`、`left_wrist`、`right_wrist`，PiPER、L5 和 Panda 均提供 `head` 和 `wrist`。所有图像均为 4∶3。显式指定 `--views active` 时，AC-One 的单臂操作只保留头部和活动腕部视角，双臂操作仍有三路。请将此类对照单独报告。

对需要特定操作臂的 AC-One 模型，使用 `--hand left` 或 `--hand right`。系统先按默认规则确定同一个摆位，再检查该手能否使用。没有可行接近姿态时，程序会报告种子和候选编号并停止该回合。请保留这类记录，勿替补种子。`env.interface().mounted_sides` 列出已安装的臂，`active_sides` 给出动作和观测顺序，`control_hand` 标明本轮的控制方式。向 `env.forward(q, side)` 传入单条活动臂的关节角和侧别，得到该臂固定基座系中的 TCP 位置与旋转矩阵。

默认 `rgb_proprio` 含机载头部与腕部画面、本体感知、任务指令和时间。默认图宽 320 像素，动作频率 20 Hz，每个控制步更新画面。`rgb` 不给关节读数，`proprio` 不给图片，`state` 包含特权几何量，需单独报告。请勿将 `layout.json`、种子或环境对象发给策略。进程内插件只适合可信代码，复放不能证明输入隔离。

| 模式 | 每只手臂的一段动作，最后一项均为绝对夹爪开口，单位米 |
| --- | --- |
| `joint` | 各关节绝对位置（弧度），随后是开口 |
| `pose_base` | 基座系下的末端位置（米）与单位四元数（x、y、z、w），随后是开口 |
| `delta_base` | 基座系平移增量（米）和旋转向量（弧度），随后是开口 |
| `delta_tool` | 工具系平移增量（米）和旋转向量（弧度），随后是开口 |

增量相对于上一条指令的目标位姿。按表中顺序，AC-One 单臂为 7、8、7、7 维。双臂先左后右，拼成 14、16、14、14 维。Panda 有七个臂关节，`joint` 为 8 维。以 `env.action_space` 为准。底层使用位置伺服与目标插值，笛卡尔模式包含逆运动学求解。没有开放力矩接口，也没有自动下压、松爪或撤离阶段。支持的控制频率为 5、10、20、25、40、50、100、200、400、500 和 1000 Hz。`step` 每次接收一条动作，评测器默认允许策略一次返回最多 12 条。

## 每轮会变什么

AC-One 覆盖全部 33 项。PiPER、L5 和 Panda 另外支持其中的任务 01、02、03、09。当前采样器版本为 `milli-layouts-a1`。

| 工位 | 摆放变化 |
| --- | --- |
| RJ45、USB-C、USB-A | 端口位置和方向、料座相对偏移、线缆路径及可行夹持方向 |
| M3 | 工件、料座和扳手架位置，交接任务遵守前述限制 |
| ICSP | 排针料架与电路板各自的位置、朝向 |
| 排线、M.2、DIN 继电器 | 工装位置和角度、料位偏移、导轨安装位置及相应侧工具 |
| 端子排、轴承、密封圈 | 端子编号、轴承与挡圈料位、密封圈供料位置。第 20 项保留 0.7 mm 局部偏心 |
| 镜片、线束 | 镜片与压圈料位、线束支承点、导线夹的位置和间距 |
| 玻片与双销检具 | 料盘和工作台相对位置、玻片间距与编号、检具料位 |

首帧前按任务检查几何、关节和两种料位起点。可达性检查中的姿态不会作为策略动作执行。投影检查用于限制画面边界，无法保证始终无遮挡，也不保证从待机位出发一定存在无碰路径或装配一定成功。每轮最多尝试 32 次，耗尽则抛出 `NoLayout`，不换成固定案例。策略开始后失败不会触发重抽。应单独记录无有效初态和缺失的轮次。

`layout.json` 记录种子、采样器版本、从 0 开始的提案序号、被排除的原因和世界坐标（毫米）。`episode.npz` 保存动作、奖励、观测摘要和报告。`--record` 另存 HDF5。复放从种子重建工位，逐步比对观测、奖励、结束点和最终物理判决。请记录代码提交号和实测种子列表。经过可达性筛选后，摆位在空间中并非均匀分布。

```bash
bash milli python tools/check_layouts.py --seed 42 --paired
```

该命令检查 45 个任务与本体组合的重置、首条动作和评分。其中 43 个组合对照待机和预抓取，2 个组合核对归档交接状态。它不测装配成功率。
