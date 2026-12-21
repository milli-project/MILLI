# PiPER 工位视觉策略的 Cycles 闭环评测

评测覆盖 [workshop-4](workshop.zh-CN.md) 中已有机载视觉策略的两项任务。其余六项只有参考控制器，未纳入视觉成功率。所有运行均为单臂 PiPER，策略输入是机载 RGB、标定、语言与本体观测。策略知道工装的名义尺寸，拿不到布局、种子、真实物体位姿、接触力和离线复查视图。

## 成绩

在相同的 30 个场景中，原策略使用原生 MuJoCo 图像完成 30/30，直接切换为 Cycles 后完成 0/30。保留原运动控制器，替换目标识别与配准方法后，Cycles 完成 **30/30**。

| 任务 | 档位 | 原策略 · MuJoCo | 原策略 · Cycles | 适配后 · Cycles |
| --- | --- | ---: | ---: | ---: |
| 缺针分拣 | easy | 5/5 | 0/5 | 5/5 |
| 缺针分拣 | nominal | 5/5 | 0/5 | 5/5 |
| 缺针分拣 | hard | 5/5 | 0/5 | 5/5 |
| 方插头恢复 | easy | 5/5 | 0/5 | 5/5 |
| 方插头恢复 | nominal | 5/5 | 0/5 | 5/5 |
| 方插头恢复 | hard | 5/5 | 0/5 | 5/5 |

固定策略后单列三组附加检查。灯光组复用额外组的困难档种子 71 和 113，改变曝光、灯光功率和色温。两组灯光的曝光调整分别约为 +0.167 EV 与 −0.179 EV。相同布局重复运行，不把这 8 次算作新的独立场景。

| 附加检查 | 缺针分拣 | 方插头恢复 |
| --- | ---: | ---: |
| 额外五种子，困难档 | 5/5 | 5/5 |
| 照明种子 22，困难档 | 2/2 | 2/2 |
| 照明种子 25，困难档 | 2/2 | 2/2 |

[逐回合记录](media/workshop-v4/vision-study.json)包含成功、故障、物理量、模型摘要、动作摘要、观测链和按需读取的像素摘要。设置与版本相同的情况下，可以按任务、难度和种子核对配对样本。两种视觉策略的差别限于图像处理，关节求解、轨迹插值、接触模型、几何检查、成功判据与超时预算相同。

### 失败原因和修正

| 检测板，腕部第 175 步曝光 | 方插头，头部初始曝光 |
| --- | --- |
| ![简单档种子 4 的第三个腕部视角](media/workshop-v4/vision-inspect-wrist.png) | ![困难档种子 4 的插头、插座及夹爪反光](media/workshop-v4/vision-recover-head.png) |

两张图都是策略实际读取的 640×480 原图。左图中的针脚仅占几个像素，右图的机械臂表面有强反光。

- **缺针分拣。** 原策略用三个颜色通道都超过 225 的像素搜索白色圆点，在第一块板上失去定位，15 回合全部超时。新版先用投影面积筛选，再从候选点中找唯一符合 24×16 mm 四角和对角线约束的组合。只有一组可行解才继续。针脚按 2.54 mm 节距投影，检查每根针上段的局部颜色，三块板的计数必须恰好为一个 5 和两个 6。
- **方插头恢复。** 原策略在 9 个回合里将机械臂高光认成插头白条，生成不可达目标，另外 6 个回合未取得足够证据而超时。新版在蓝色握柄附近寻找白条，并检查其物理尺寸。绿色插座的中心和偏航由四颗安装螺钉组成的 44 mm 方阵估计。缺少标记、配准残差过大或识别含糊时保持原姿态。
- **第二次分拣修正。** 首次适配版本 `7e8732a` 的分拣成绩为 12/15。反光焊盘形成额外候选点，导致简单档种子 4、标称档种子 1 和困难档种子 1 放弃操作。最终版使用上述唯一矩形匹配，三个样本都保留在回归组中。近侧边框遮住了部分托盘底面，远侧壁又反射绿色，直接在 4 mm 高的底面投影绿色区域会产生定位偏差。最终版仅用绿色选择托盘，在 12 mm 高的铝框内沿估计中心。

### 精细操作指标

| 成功回合的物理量 | 中位数 | 最大值 |
| --- | ---: | ---: |
| 分拣结束后板中心至托盘中心的距离 | 0.071 mm | 0.121 mm |
| 分拣中单根针法向载荷峰值 | 0 N | 0 N |
| 方插头落座后的横向误差 | 0.077 mm | 0.233 mm |
| 拔出后插头与工装的法向载荷峰值 | 4.00 N | 12.17 N |

表中每项来自适配版对应任务的 15 个标准回合。第一次适配的 12 个成功分拣回合中，落点误差中位数为 3.787 mm。方插头在困难档种子 2 上的接触峰值为 12.17 N，整个原生基线的最大值为 4.69 N。成功率相同仍可能伴随不同的接触代价。上述载荷均为仿真值，不能当作硬件安全限值。

## 实验边界

- 标准组使用种子 0–4，包含开发期间查看过的图像。额外组使用 71、89、97、101、113，独立列出困难档结果。额外组没有参与阈值拟合。所有样本均计入分母。每回合上限 15 秒，50 Hz 控制，2 kHz 物理积分，`pose_base` 动作，最多 12 步一组。
- Cycles 使用 CPU，默认光照配置为 `legacy`，每像素 4 个样本，启用去噪。头部和腕部相机每 25 个控制步曝光一次。分拣在第 0 步读取头部图，分别在第 76、127、178 步读取第 75、125、175 步的腕部图。方插头恢复只读取第 0 步头部图。后续使用本体反馈与预定运动，未做逐帧视觉伺服。
- `--on-demand` 在原定曝光时刻冻结物体和相机位姿。策略在回调中首次访问某一视图时才渲染该曝光，重复读取使用相同像素的隔离副本。策略需要跨回调保留图片时须在回调内复制。只提供实际读取的视图，因此完整渲染与按需渲染的观测链含义不同。计时中分开记录取图耗时和策略计算耗时。
- `--save-rgb` 将按需交付的帧保存到 `任务/难度/种子/rgb/`。每条 `rgb_reads` 同时记录请求步、曝光步、相机和未压缩像素摘要。`--video` 仍是 MuJoCo 快速复查录像，不能拿它核对光追输入。

**交叉核验。** 原策略与适配版在 Cycles 中共同读取了 45 张相同曝光的图像，逐一核对 RGB 字节摘要，全部一致。适配版在标准组共使用 75 张图像。另对两个任务的困难档种子 2 逐曝光渲染两台相机，完整渲染与按需渲染的动作摘要、控制步数和全部评分字段均一致。验证仅限这两个回合，未对所有样本做重复全量渲染。

这些工位使用固定相机安装、已知元件尺寸、有限范围的摆放和可辨识的色彩。重复场景和改变光照的小样本只用于回归检查，尚不能说明真实产线或任意材质下的表现。

## 复现全部对照

从已完成 RGB 安装的仓库根目录执行。每次用新目录，先取消已有的视觉预设。两组灯光变化使用相同的场景种子，单独指定照明种子。

```bash
unset MILLI_VISUAL_PROFILE MILLI_VISUAL_SEED
root=runs/vision-study
run_workshop_vision() {
    local dest="$1" policy="$2"
    shift 2
    bash milli python -m milli_panel eval --agent "milli_panel.workshop.vision:$policy" \
      --tasks inspect recover --observation rgb_proprio --action pose_base \
      --width 640 --stride 25 --samples 4 --threads 4 --out "$root/$dest" "$@"
}
run_workshop_cycles() {
    run_workshop_vision "$@" --renderer cycles --on-demand --save-rgb
}
run_workshop_vision native make --seeds 0 1 2 3 4
run_workshop_cycles original make --seeds 0 1 2 3 4
run_workshop_cycles adapted make_cycles --seeds 0 1 2 3 4
run_workshop_cycles extra make_cycles --levels hard --seeds 71 89 97 101 113
run_workshop_vision eager make_cycles --renderer cycles --levels hard --seeds 2
MILLI_VISUAL_PROFILE=light MILLI_VISUAL_SEED=22 run_workshop_cycles bright make_cycles --levels hard --seeds 71 113
MILLI_VISUAL_PROFILE=light MILLI_VISUAL_SEED=25 run_workshop_cycles dim make_cycles --levels hard --seeds 71 113

bash milli python -m tools.workshop_vision_study \
  --native "$root/native" --original "$root/original" --adapted "$root/adapted" \
  --extra "$root/extra" --eager "$root/eager" --bright "$root/bright" --dim "$root/dim" \
  --out "$root/vision-study.json"
```

[汇总工具](../tools/workshop_vision_study.py)会拒绝缺失或重复的样本、相机曝光时间错位、输入像素摘要不匹配、物理模型不一致，以及按需与完整渲染的动作或评分不一致。光照变化两组可省略。若分别执行两个任务，可在同一参数下传入多个运行目录，或用 `运行目录/inspect`、`运行目录/recover` 选取单项任务的所有回合。
