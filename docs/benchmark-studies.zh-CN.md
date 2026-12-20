# MILLI 对照实验指南

[任务编号](tasks.md) · [物理参数表](random-layouts.zh-CN.md#工业装配难度梯度) · [评测和视频](evaluation.zh-CN.md) · [正式计分](../README.zh-CN.md)

用这套流程回答四个问题。当前环境能否执行所有注册组合？同一策略换零件公差、指令语言或机器人后有什么变化？评分器能否识别关键操作错误？哪些差异有足够证据支持？

在仓库根目录运行命令。首次运行可用 `bash install.sh --physics-only`。下例使用本体观测和 MuJoCo 回放，视觉策略需要另行安装渲染环境。每次实验使用新的计划文件和输出目录。

## 1. 检查机器人和控制接口

```bash
bash milli python -m tools.benchmark_matrix --out runs/interfaces
bash milli python -m tools.benchmark_matrix --out runs/cartesian \
  --tasks rj45 usb-c m3-drive ffc lens keycap zipper \
  --commands pose_base delta_base delta_tool
```

打开输出目录下的 `index.html`，按任务名、场景或异常筛选。灰色的未注册组合和已注册但未测的组合分开显示。`probes.jsonl` 保存每次检查的耗时和异常堆栈，`summary.json` 记录协议、计分规则、版本、平台和 MuJoCo 版本。

默认用种子 0 检查 63 个任务、13 种机器人共 435 个注册组合。Industrial 有 33 个任务和 45 个组合，Everyday 有 30 个任务和 390 个组合。检查包含重置、观测边界、正运动学和短步控制。绝对位姿模式还会测试非法四元数和不可达目标。可用 `--seeds 0 1 2` 或 `--robots ac panda` 限定范围。通过表示接口工作正常，无法据此判断机器人能否完成任务。

## 2. 生成可重复的评测计划

| 计划 | 默认每个种子的回合数 | 保持不变的条件及干预方式 |
| --- | ---: | --- |
| `coverage` | 63 | 默认用 AC 覆盖所有任务，指定多台机器人时取各自支持的组合 |
| `fit` | 75 | 25 个工业任务各跑 easy、nominal、hard 三档，保留评分阈值和时限 |
| `language` | 126 | 同一任务、机器人和种子分别使用中文与英文指令 |
| `transfer` | 390 | 默认取 13 台机器人共同支持的 30 个任务，指定 AC 和 Panda 时取 34 个任务 |

```bash
bash milli python -m tools.benchmark_study coverage --out runs/coverage.json
bash milli python -m tools.benchmark_study fit --out runs/fit.json
bash milli python -m tools.benchmark_study language --tasks m3-drive lens keycap --out runs/language.json
bash milli python -m tools.benchmark_study transfer --robots ac panda --tasks lens zipper keycap --out runs/transfer.json
for study in fit language transfer; do
  bash milli eval --plan "runs/$study.json" --out "runs/$study" --video-renderer mujoco --video-width 320
  bash milli verify-export "runs/$study"
done
```

默认 `hold` 仅保持关节目标两步，用于检查计划、执行、录制、评分和导出。报告位于各目录的 `report.html`。将 `--frames 0` 与真实策略工厂配合使用即可按任务原定时限运行。下面的命令假设可信插件目录中已有 `my_policy.py` 并定义了 `make`。有权重文件时，在计划顶层填写 `checkpoint` 和 `checkpoint_sha256` 以识别模型版本。

```bash
bash milli python -m tools.benchmark_study fit --tasks m3-drive --agent my_policy:make \
  --observation proprio --frames 0 --seeds 0 1 2 3 4 5 6 7 8 9 --out runs/m3-policy.json
bash milli eval --plan runs/m3-policy.json --plugins /path/to/plugins \
  --out runs/m3-policy --video-renderer mujoco
bash milli verify-export runs/m3-policy
```

物理档位在评测侧记录，默认档保持原布局格式。各档位表示设计上的难易假设。较大的间隙也可能引入晃动，增加空行程。先看每个任务的配对结果，再判断档位是否适合用作训练课程。正式统一评测继续使用 `bash milli score plan unified`，实验档单独报告。

## 3. 核对每对回合并解释差异

```bash
bash milli python -m tools.benchmark_pairs runs/fit --axis difficulty --baseline default --candidate default-hard --out runs/hard-vs-nominal
bash milli python -m tools.benchmark_pairs runs/fit --axis difficulty --baseline default --candidate default-easy --out runs/easy-vs-nominal
bash milli python -m tools.benchmark_pairs runs/language --axis language --baseline zh --candidate en --out runs/en-vs-zh
bash milli python -m tools.benchmark_pairs runs/transfer --axis robot --baseline ac --candidate panda --out runs/panda-vs-ac
```

比较两个策略时使用 `--axis policy`，用 `--other runs/second` 指向候选策略的导出目录。`--baseline` 和 `--candidate` 使用各自的变体名，机器人对照用机器人名。

- **匹配条件**　先核验导出，再按任务、机器人或变体、轨道、种子和重复编号配对。比较实际布局、控制、预算、相机输入、发布版本等。换机器人时允许机器人本体和模型标识变化，场景摆放仍需一致。相同种子如果触发不同的布局重采样，也会标为不匹配。
- **差值方向**　`pairs.csv` 记录候选减基线的分数、功能成功和安全通过差值。后两项使用 0 和 1，均值乘以 100 得到百分点。`check_changes` 列出逐项判据状态变化。未到达、未知和明确失败分别保留。
- **覆盖与权重**　`summary.json` 中 `mean_delta` 对可用配对等权，`task_macro_delta` 先在每个任务内求均值，再对任务等权。后一项仅在该指标完整时提供。跨多个机器人汇总优先看任务等权结果，以免组合多的任务占据更大权重。缺失、未评分或条件不符的配对保留在表中，命令写出报告后返回 2。
- **不确定性**　对照完整、至少 10 个不同随机种子、每个种子有相同任务和机器人组合且全部为完整预算时，按种子整组有放回抽样 2,000 次，报告 95% 百分位区间。短测、固定案例和覆盖不齐的指标不生成区间。缺失值不补零。
- **版本边界**　引擎、模型或发布清单变化会影响证据指纹。保留旧记录，用对应的源码版本核验。跨版本需要在同一版本上重跑两边。

## 4. 给评分器做正负对照

```bash
bash milli python -m tools.benchmark_controls --out runs/controls --jobs 3
bash milli python -m tools.benchmark_controls --out runs/controls --jobs 3 --resume
```

脚本读取[原有六项任务](everyday.zh-CN.md)和 [13 项扩展示例](everyday-expansion.zh-CN.md)的参考轨迹与错误动作，共 19 条正常轨迹和 28 条反例，使用各任务声明的机器人与种子。每个任务先跑正常轨迹，再在同一布局中分别注入错误，例如耳机左右错放、拉链未入座和键帽偏位。可以用 `--tasks lens earbuds keycap` 只跑指定任务。`--resume` 会核验已有记录，重新生成当前版本的关节指令和阶段标签并逐步比较。发现旧轨迹时请使用新的输出目录。换种子或机器人可能超出已编写的参考轨迹适用范围。

`controls.json` 保存实际步数、布局摘要、预期与实际功能判定、安全判定和失败条件。正常轨迹需要通过原生严格判定和公开功能判定。正常轨迹与反例都必须通过公开安全和独立的仿真几何检查。故障轨迹必须在指定判据上失败。例如，钥匙已经转动但还未拉门的反例应在开门角度上失败。如果钥匙根本没有入座，这个反例无法检验开门动作。仿真异常或回放失败都不计为符合预期。

打开 `index.html` 可筛选需复查的记录，并从对应条件跳到原始报告。`matched` 统计各条轨迹是否符合预期。`validated` 进一步排除重复动作以及正常轨迹失败的任务下的全部反例。后者标为 `inconclusive`，避免基线本身无法完成任务时高估评分器的识别能力。存在未验证通过的条目时脚本保留报告并返回 1。

参考控制器会读取初始几何，只适合检查评分和物理回放，不能作为公开策略成绩。

### 参考动作与反例回归

在 macOS arm64、MuJoCo 3.16.0 上，修正参考动作后，19 条正常轨迹均通过功能和安全检查，28 条反例均触发预期的失败判据。初始布局、碰撞模型和评分阈值均保持原样。这些数值只描述指定种子与机器人。

| 任务 | 机器人与种子 | 原始问题 | 调整与复测结果 |
| --- | --- | --- | --- |
| `door-key` | AC · 0 | 6.2915 s 时左臂与立柱支架自碰撞 | 缩短交接距离，调整夹钥匙的角度，补偿 0.30 mm 横向偏移。两根锁舌均已收回，门打开 7.91°，自碰撞步数为 0 |
| `yellow-leaf` | Piper · 4 | 摘下黄叶的同时误伤一片绿叶 | 以 40° 接近叶柄中点。黄叶脱离后夹持 0.164 s，绿叶损失为 0 |
| `change-refill` | Piper · 20 | 旧芯已放好，新芯未稳定入座 | 把最后推入动作改为水平进给，抬高接触点。插入 130.999 mm，稳定 0.194 s |
| `remote` | Piper · 80 | 两节电池虽然已接通模拟触点，原生几何检查记录到夹指和电池异常穿透 | 首节电池的按压轨迹抬高 0.17 mm。最大接触穿透由 35.000 mm 降至 0.161 mm，两侧弹簧分别压缩 1.459 和 1.469 mm |
| `earbuds` | AC · 4 | 左右错放反例中，右臂经过中线时撞到已停放的左臂 | 只在错放反例中把左手停放点向外移 50 mm，单独检验耳机入槽判据 |

```bash
bash milli python -m tools.benchmark_controls --tasks door-key yellow-leaf change-refill remote earbuds --out runs/reference-review --jobs 2
bash milli life audit runs/reference-review/door-key-normal --check-reference
```

不带 `--check-reference` 的普通审计保留了历史轨迹回放能力。它验证已有指令在对应发布版本中是否可以复现。带该参数时还核对当前参考控制器、动作预算和实际执行的指令前缀。手动触发 Native Mac check 的 full 检查时会运行表中五组正反例。

## 5. 测量夹爪开度指令偏差

```bash
bash milli python -m tools.benchmark_sensitivity --out runs/grip-study \
  --tasks door-key yellow-leaf change-refill --bias-um -200 -100 -50 50 100 200 --jobs 4
```

工具自动加入 0 µm 基线。每次从相同布局重置，在 50 Hz 关节命令中只调整每只夹爪的总开度目标。正值放宽、负值收紧，单位为微米。目标受到机器人动作边界限制。实际指尖间距还会受到物体接触和控制器动态的影响。可从有参考轨迹的 19 个任务中选取其他组合。

打开 `index.html` 查看各偏差下的结果。`sensitivity.json` 保存每组的机器人、种子、模型布局摘要、原始与执行动作摘要、执行步数、限幅次数、末阶段、物理测量值与失败判据。原始轨迹、布局或动作预算变化的行会标为不匹配。基线功能或安全失败时整组无效。可判定的受扰失败是实验结果，只有执行异常、几何异常、不可比较或判定不明确时命令才返回非零状态。

每个偏差只运行一个参考布局。偶尔出现更大偏差成功、更小偏差失败的情况时，保留逐点结果，不把它们拟合成单一的制造公差或策略能力边界。

### 本轮七点复测

同一台 AC、种子 0 的开柜门动作和 Piper、种子 4 的摘黄叶动作在七个偏差点均通过。Piper、种子 20 的换芯动作在两个偏差点完成入座。所有回合的夹爪指令均未触及限幅。

| 夹爪偏差（µm） | −200 | −100 | −50 | 0 | +50 | +100 | +200 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 换芯最终插入深度（mm） | 120.627 | 121.147 | 121.127 | 130.999 | 121.157 | 131.000 | 110.868 |
| 入座并稳定保持 | 否 | 否 | 否 | 是 | 否 | 是 | 否 |

换芯任务中，放宽 50 µm 时没有入座，放宽 100 µm 时反而通过。后续比较控制器时应保留偏差方向、插入深度与松手稳定时间，并在更多布局上验证。这里没有把单次通过解释为量产装配容差。
