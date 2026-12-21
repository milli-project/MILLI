# PiPER 控制面板实验

这组实验用同一个固定面板测试选键、接触持续时间、动作时序、精细定位和双手配合。面板包括三枚弹簧按键、一条带干摩擦的直线滑轨和一个黄色目标标记。六项任务使用单臂 PiPER，双手联锁使用双臂 PiPER。实验版本为 `panel-1`，独立于 MILLI 正式 63 项任务，不参与正式总分。

| 线性滑轨、刻度与按键 | 双臂 PiPER 同时按下两端按键 |
| --- | --- |
| ![滑块确认工位](media/workshop-v4/confirm-review-0.png) | ![联锁实验第 117 个控制步](media/workshop-v4/interlock-review-117.png) |

两图均来自困难档种子 1 的物理回放，使用 Cycles 离线复查相机。面板实体和判据沿用 `panel-1`。轨迹核验、机载成像与相机参数详见[工位渲染说明](workshop.zh-CN.md#从评分轨迹复查外观与接触)。

## 复现

在已安装 MILLI 的仓库根目录运行。每次指定新的输出目录。物理测试可以在无图形环境运行，RGB 和视频需要 MuJoCo 能创建 OpenGL 上下文，视频编码还需要 PyAV。

```bash
bash milli python -m milli_panel demo confirm --difficulty hard --seed 0 --video --out runs/confirm
bash milli python -m milli_panel demo interlock --difficulty hard --seed 1 --out runs/dual
bash milli python -m milli_panel render runs/dual --shots review-117 --width 864 --out runs/dual-views
bash milli python -m milli_panel demo interlock --negative --seed 1 --out runs/single-hand
bash milli python -m milli_panel check --seeds 0 1 2 3 4 --out runs/panel-check
bash milli python -m milli_panel probe --seeds 0 1 2 --out runs/panel-probe
```

- `demo` 保存任务说明、布局、物理模型哈希和结果到 `episode.json`，保存实际关节命令、逐控制步姿态及接触轨迹到 `trajectory.npz`。加 `--video` 会用仿真状态离线生成 `review.mp4`。特写相机仅供检查，策略看不到。
- `check` 在每个组合运行参考轨迹和一条故意出错的轨迹。正例须通过完整判分，反例须因预期行为未完成任务，同时满足几何检查且无仿真故障。若有异常，进程退出码为 1。用 `--tasks hold slide --levels nominal --hz 20` 缩小范围。
- `probe` 对选键、长按、滑块和联锁各生成两条边界轨迹。每条只在标称档规划一次，三档按同一序列执行到各自终止。查看 `pairs.jsonl` 中的计划命令哈希、实际步数、几何检查与事件记录。`matched` 统计结果符合预设边界的组数。

## 任务与反例

| 任务 | 完成条件 | 反例 |
| --- | --- | --- |
| `select` | 按指令选色，按下并松开 | 按错颜色 |
| `hold` | 连续按住指定键达到时限后松开 | 提前松手 |
| `double` | 同色键按两次，第一次释放确认后 0.8 秒内开始第二次有效按压 | 只按一次 |
| `sequence` | 按指定颜色顺序操作三键，每次都要完全释放 | 倒序操作 |
| `slide` | 推至黄色目标，松手并停稳 | 行程不足 |
| `confirm` | 先完成滑块定位并保持该位置，再按绿键并松开 | 提前确认 |
| `interlock` | 两只手在规定时间差内按下两端按键，共同保持 0.3 秒后释放 | 只有一只手操作 |

同一个种子固定面板位置、朝向、键位、指令顺序与标记位置。滑块目标从 −25、−18、18、25 毫米中选取。以下参数随难度变化，单位和阈值均为仿真实验设定，尚未用实物标定。

| 难度 | 键宽 mm | 弹簧刚度 N/m | 触发行程 mm | 长按 s | 滑块容差 mm | 双手最大时间差 ms |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| easy | 32 | 240 | 2.0 | 0.4 | ±4 | 250 |
| nominal | 26 | 340 | 2.5 | 0.7 | ±2 | 150 |
| hard | 20 | 440 | 3.0 | 1.0 | ±1 | 80 |

按键行程上限 6 mm。普通按压需要指部带载接触和足够行程连续维持 60 ms，释放要求所有键回到 0.5 mm 内且手指脱离 50 ms。联锁中任一按键离开触发区会中断操作。若仅接触力瞬时归零，连续保持时间重新计算。滑块须经过手指接触，脱手后在容差内、速度不超过 1 mm/s 持续 200 ms。误触其他键、抢先确认及确认期间扰动滑块会锁定失败。

物理积分和接触采样为 2 kHz。记录每个积分区间末的位移和该区间求解的法向力。各接触点法向力按标量求和，峰值与积分只用于诊断，不代表腕部净力或硬件安全限值。继续使用 Everyday 的碰撞和可视网格穿透检查。

## 运行策略

```bash
bash milli python -m milli_panel eval --agent hold --tasks select interlock \
  --levels nominal --seeds 0 1 --horizon 5 --out runs/panel-idle

bash milli python -m milli_panel eval --agent my_policy:make --observation rgb_proprio \
  --action joint --language zh --seeds 0 1 2 --out runs/panel-agent
```

`hold` 是保持当前姿态的接口自检策略，预期得分为零。第二条命令的 `my_policy:make` 需替换为本地可导入的策略工厂。工厂接收 MILLI 的 `Interface`，返回可调用策略或带 `act(obs)` 的对象。支持 `joint`、`pose_base`、`delta_base`、`delta_tool`，每次可返回最多 12 步。默认控制频率 50 Hz、时限 15 秒。按任务和档位查看 `summary.json`，逐回合指标在 `episodes.jsonl`。

默认 `proprio` 只有语言、时间和本体观测。视觉策略可选 `rgb` 或 `rgb_proprio`，默认使用 MuJoCo 原生机载相机，也可显式选择 [Cycles](workshop-vision.zh-CN.md)。`state` 包含真实关节和物体状态，属于特权观测，应单列结果。参考轨迹使用真实布局和逆运动学规划，仅发送关节命令。对自定义循环可直接使用 Python 环境。

```python
from milli_panel import environment

with environment("sequence", difficulty="hard", observation="rgb_proprio") as env:
    observation, _ = env.reset(seed=4)
    port = env.interface()
    print(port.active_sides, port.cameras, observation["instruction"])
    # 每步调用 env.step(action)，终止后用 env.report() 和 env.contact_trace() 检查结果。
```

## 边界实验解读

在种子 0、1、2 下，分别测试目标下压 2.4 / 2.9 mm、指令停留 0.4 / 0.7 s、滑块少推 3 / 1.5 mm 和右手延迟 200 / 100 ms。指令停留时间不含按下和抬起过程中的有效接触。24 组边界输入在 easy、nominal、hard 上分别完成 24、12、0 组。这些输入刻意选在相邻阈值之间，结果只验证三档的响应差异。完整参考动作在种子 0–4 的三档共 105 回合全部成功，对应的 105 条反例全部被拒绝。评估实际模型能力时请用独立种子和 `eval`。
