# MILLI Scientific 评测与复核

`milli-scientific/1` 单独统计科学仪器操作成功率。工业与生活仍按原有 `milli-63-v4` 评测，63 项目录和协议摘要保持不变。

## 先冻结计划

在已安装 MILLI 的仓库根目录运行。Windows 将 `./milli` 换成 `.\milli.cmd`。计划和报告分别写入新目录。

```bash
./milli score scientific plan runs/plan --task S17 --robot dual_piper --robot piper --paired --episodes 2
./milli score scientific verify runs/plan
```

这份计划包含四个回合。种子 0 和 1 各执行一次双 PiPER，另执行一次两台独立 PiPER 的协作任务。每一行都预先确定任务、机器人、种子、安装方式及所用的本体与评测程序版本。

| 选择 | 每个种子的回合数 | 说明 |
|---|---:|---|
| 无筛选 | 156 | 22 项单手任务适用全部 6 款本体，8 项双手任务适用 3 款双臂本体 |
| `--paired` | 156 + 24 | 将 8 项双手任务和 3 款单臂本体组成的同型双机配置单独列出 |
| `--defaults` | 30 | 每项仅用默认注册本体。不能与 `--robot` 或 `--paired` 同用 |

- `--task S17` 与 `--task scientific/probe-hook` 指向同一工位。可重复指定不同任务或机型。
- `--seed 4 --episodes 3` 冻结种子 4、5、6。`--seed 0 --seed 2` 指定离散种子。
- 默认与科学工位一致，种子 0 使用固定布局，其余种子使用空间随机布局。可用 `--spatial` 或 `--no-spatial` 统一覆盖布局模式。
- 单机表含单臂或双臂的一台本体。双机表只收录两台相同型号单臂的协作回合。单机表不计算因臂数不兼容而跳过的格子，计划中的 `excluded.csv` 会列出这些组合。
- 工位、模型或判定逻辑发生变化后，校验旧计划会报错。不同实验应分别冻结计划并保存源码。计划文件的摘要用于检测变化，不证明文件的提交时间或来源。

## 采集与复核

按 `plan.json` 的 `cases` 逐行执行。命令行的 `--paired` 表示计划包含双机条目，Python 端只对该行的 `paired` 为真时启用双机。以下例子只保持一拍，演示缺少动作时如何保留失败证据。

```python
import json
from pathlib import Path

import numpy as np
from milli_sim import environment

plan = json.loads(Path("runs/plan/plan.json").read_text(encoding="utf-8"))
for c in plan["cases"]:
    with environment(
        task_id=c["key"], robot=c["robot"], paired=c["paired"],
        spatial=c["spatial"], observation="proprio", horizon=1,
        out=Path("runs/submission") / c["id"],
    ) as (_, env):
        first, _ = env.reset(seed=c["seed"])
        gap = first["target_gripper"]
        q = first["target_q"].reshape(len(gap), -1)
        env.step(np.column_stack((q, gap)).ravel())
        print(c["id"], env.path, env.report()["success"])
```

实际策略应使用对应的控制时限、观测与动作，按[工位接口](../../engine/milli_scientific/workcells/README.zh-CN.md)完成任务。使用统一 SDK 时需设置 `out` 保留证据。单次复核以含有 `episode.json` 的实际回合目录为输入，例中的 `env.path` 就是这个目录。

```bash
./milli score scientific inspect EPISODE
./milli score scientific certify EPISODE --out runs/audit-one
./milli score scientific report runs/plan runs/submission runs/preview --inspect-only
./milli score scientific report runs/plan runs/submission runs/report --jobs 2 --require-complete
```

- `inspect` 读原生轨迹，核对身份、接触与控制边界网格，重新判定工位和主指标。预览只列检查结果，不给正式分数。
- `certify` 在新目录从初态重放控制和仪器记录，逐项对照 13 个数组，对可视网格及碰撞体进行 2 kHz 检查。返回的 `coherent` 表明证据一致。任务仍可能失败。公开指令与图像的核验范围见 `native.recording`，早期或 Session 记录可能没有上游指令凭证。
- `report` 默认对每一例重新认证，不直接采信已有的判定文件。设置 `--jobs` 可并发处理。报告目录应独立于输入目录。读取时以证据内的任务、本体、配置、种子匹配计划，忽略原生认证产出的 `replay` 控制重放副本。重复、计划外或无法确定身份的输入会中止汇总。标准计划不接受自定义 `variant`。
- `--require-complete` 遇到缺失或无效证据时，在保存报告后返回非零退出码。已核实的任务失败仍计入完成数。方案中的控制预算为 50 Hz 下最多 6,000 拍，每拍 40 个物理间隔。

## 如何读分

打开 `report.html` 查看机型和种子分组，可按任务、机型和失败原因搜索。原始复核在 `audit/`，逐例明细在 `cases.csv`，完整数值及证据摘要在 `report.json`。单机和双机的明细表分别以前缀 `single-` 和 `paired-` 保存。

报告读取 `controller.json` 或 `live.json` 中的 `controller.policy`。默认参考控制器标记为 `native`，开环关节示教标记为 `joint_reference`。旧默认本体的控制器记录具有匹配的任务指令与事件列表时，可推断为早期参考控制器，来源字段带 `/legacy`。仅有统一接口记录的回合标为 `sdk`。不能识别的旧记录标为 `unspecified`。这些标签描述记录来源，无法独立证明策略自主性。

单机与双机表都提供 `by_policy` 和 `by_robot_policy`。同一分组出现多种策略时不合并出分。关节示教的分数只体现已知指令序列的任务完成率。缺少证据而无法识别策略的回合以 `unassigned` 单列，仍计入上级分组的分母。

1. 认证通过且工位过程判据与有量纲主指标均通过，该回合计一次成功。
2. 过程失败、主指标越界或必要测量缺失，记为任务失败。即使接触、运动和重放都正常，也不能将该回合计为成功。
3. 原生校验拒绝的记录（含几何门槛未通过）、复跑不一致或超预算，记为证据无效。计划中找不到对应记录，记为缺失。
4. 每组分数为成功回合数除以计划回合数，再乘 100。组内有无效或缺失项时，正式分数为空，只给出这些回合全失败和全成功时的上下界。不同机型覆盖的任务数可能不同，横向比较应先对齐任务与种子集合。

Python API 位于 `milli_eval.scientific`。用 `build_plan` 和 `verify_plan` 冻结与校验计划，`review(path, destination)` 认证一个回合，`evaluate(plan, runs, audit=output, jobs=2)` 认证整份计划。省略输出目录时仅做预览。

回归测试可运行 `./milli python -m unittest tools.test_score_scientific` 和 `./milli python scorecard/test_score.py`。
