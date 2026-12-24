# MILLI Scientific · 仪器操作基准

30 个实验工位均接入 `milli.robot/1`。每项提供一个默认控制器，并支持[六种机型的安装和随机布局](layouts.zh-CN.md)。通过 [30 项仪器与判据表](cells.zh-CN.md)查找型号、控制通道、关键接触与精度上限。参阅[交互、参考策略和逐步复验](../../engine/milli_scientific/workcells/README.zh-CN.md)。

```bash
./milli scientific cells
./milli python -m examples.scientific S17 --out ./runs/scientific
./milli python -m unittest tools.test_scientific tools.test_scientific_measurement tools.test_scientific_meter tools.test_scientific_port
```

156 个单机组合已登记为 `engineering`。8 个双手工位另支持 24 个双机组合，使用两台独立单臂时须指定 `--paired`。默认控制器和关节示教分别统计，详见[评测与复核](scorecard.zh-CN.md)。工程任务使用 50 Hz 控制、2 kHz 物理积分和独立的逐步复核。原有 63 项基准使用独立的 v4 协议。工程回合不产生该榜单分数。以下基线保留 [P1 任务设计](../../engine/milli_scientific/tasks.json)与 P0 台架试验的复现方法。

## P0 与 P1 设计基线

在安装好 MILLI 的根目录运行以下命令。输出目录需为新的空目录。Windows 使用 .\milli.cmd 替换 bash milli。

```sh
bash milli scientific list
bash milli scientific show S17
bash milli scientific check
bash milli scientific plan
bash milli python -m unittest tools.test_scientific
bash milli python -m tools.check_scientific runs/lab-qualification
```

- 设计在 milli_eval.domains.catalog(include_designs=True) 注册。candidates 按机械臂数量筛查，robots 只记录已完成工位验证的支持组合。规划中的操作均使用现有平行双指夹爪与机载相机。不得将未核验候选放入正式运行清单。
- 直接构建台架时，在 milli_sim.session() 范围内建立 Bench。沿用原机器人注册、控制、编译与自碰配置。参考台架使用 50 Hz 保持动作，重力测头在独立测砧上接触。每台本体记录 200 个积分步并独立重播，检查物理轨迹、原始测量、每条判据与错误行程反例。这一早期台架只复核测量通道。实际机械臂操作从上面的工程入口启动。
- 物理步的接触点和几何位姿在步首读取。控制末尾经过 mj_forward 后再验末态，不能把这次采样算成额外保持时间。实际初态、机器人、相机、物理参数、布局、指令和测量通道均进入证据标识。时钟使用整数纳秒。
- 在 Monitor 中列出每个关键接触副。夹指软垫、硬质导向面、禁触光学面分别限制。沿用统一的机器人几何检查，1 mm 仅作原有机器人穿透上限，单个工位另设更严公差。移动盒形支撑面由当前世界位姿计算。凹网格的顶点检查有边面漏检风险，狭缝和止挡必须补独立凸体接触对。
- 给开钩、越线、闭合、撤手等阶段分别声明 Window。把同时成立的量放进同一个窗口，用 requires 明确先后关系。复测用 Trace.read 读取原始流，评估器检测几何摘要和时长。缺失通道或证据不足不计为通过。
- 开发期用 recheck.RunKey 对比本体、引擎、机构、真实布局、动作、传感、测量、终止条件、评分、材质与展示。实际证据齐全且仅改阈值时可以离线复判。评分改变提前结束时刻时，须更新 end_condition 并重跑。改变闭环策略可见内容后，不能沿用原策略成绩。发布时另做全量评测。

## 任务图纸与精度

原厂事实见 fact，图纸及授权范围见 sources。只有 S05 镜架和光阑、S26 数字秤主体归入核心开放。其他开放件不代表商用总成开放。未获准再分发的厂商文件只链接，不打包。建模前锁定原文件版本、署名、许可和来源。资料不足的卡槽、簧片、消隙和变形量需要实测或独立设计，禁止从外观推断为厂商原值。

P1 的 precision 与 primary 是设计目标。已实现的主指标、单位和判据分别见 `measurement.py` 与工位 `score`。自动边界测试检查每项主指标在阈值内、等于、阈值外时的逻辑。正式工位还要独立进行末端扰动、步长收敛、接触对照和随机布局分析。完整动作须覆盖松手、静置、回弹和主动复查窗口。6 个优先样板为 S01、S04、S05、S13、S16、S27。

## 图纸复核记录

[30 项原件台账与制作要求](reference-review.zh-CN.md) 区分原厂几何、开放主体、仅有局部尺寸和同类参考。原矩阵的 coverage 表示开放设计覆盖范围，不代表已下载该仪器的全套图纸。当前样张采用原厂滤光轮几何、功率计与测量记录。旧版匿名仪表与空白书脊不再作为制作参考。

## 视觉基线

![光功率计与滤光轮复核](wide.png)

深海松绿高柜和遮光帘、乳白面板、石墨色阳极氧化件、拉丝银台面与红色防护套构成识别元素。侧窗形成宽软反光，近场仪器灯只补工作面。玻璃高光随视角变化，金属划痕沿加工方向，常接触处有轻微粗糙度变化。避免用均匀环境亮度抹平刻线与孔缘。

- 光路区使用遮光帘、光阑、光束终端和孔阵基座。显微区提供载台、屏幕与低反射挡板。光斑由实际命中面显示。
- 计量区用隔振石台、量具架和标准块盒。电子区分开探针架、端子排及线槽。力学区留出加载轴线与摆动物体净空。
- 远景墙面、柜体和室外窗景可只渲染。任何可能进入机械臂扫掠范围的线缆、台沿和仪表必须有物理代理。遮挡与光照检查仍覆盖装饰物。
- 机器人视角包括头部与腕部相机。一些工位另有目镜、对准屏、示波器和仪器示值，应在原始分辨率下核对刻度、工作面、孔缘和接触区。样张是独立视觉开发图，采用展示相机及景深，不能用作正式观测或碰撞证据。

## 复现 P1 设计稿

当前两图来自本轮 NAS 工作区 review/visual 的 final-wheel.png 和 final-wide.png，复现见该目录 README.md。hero.py 仅用于追溯首稿。设计图为原理草图，不可作为加工图。保留当轮六机检查快照 rigs.json。从仓库根目录运行 python docs/scientific/book.py NEW.pdf 可重新排版。需要 ReportLab、Pillow、DejaVu Sans / Mono 和 Droid Sans Fallback。工位规格、展示图和检测结果更新后，同步核对矩阵统计和说明。
