# MILLI 精细操作评测使用说明

以 `ec73614` 为代码基线。工业 15 个工位对应 33 个任务，日常、科研各 30 个工位各 30 个任务。75 个工位共有 93 个任务、591 个注册的任务与机器人组合。三类任务的判据和传感器不同，分别报告。原版默认外观和评分入口保留。

## 打开交付版

本次本地交付目录是 `runs/continuous/quality/`。打开 `review.html`，或把 `review.zip` 整体解压后打开其中的同名页面。图像、诊断和数据可以离线浏览，外部实景链接需要联网。复核用 `bash milli realism check runs/continuous/quality/review.zip`。原始运行文件留在工作区，源代码补丁不包含运行目录。

1. 先用工位总览或任务名定位场景，切换相机和对照轮次。对照图配准到相同初态。展开参考资料核对实物构造、来源类型与可用范围。346 条参考记录对应 314 个不同链接，多个工位可以引用同一资料。
2. 查看首个相交表面和目标范围，检查视野、遮挡与像素尺度。320、640、1280 三档共检查 223 组视角和目标，其中 121 组始终可见，98 组没有投影，3 组一直被挡，1 组随分辨率变化。公用工作站使用几何代理，科研站按可见组检查。柜门和箱盖遮挡见[真实动作开合试验](studies/furniture-opening.zh-CN.md)。
3. 对照物理状态摘要和短程扰动。种子 13 在全部 591 个组合上各保持初始关节目标 5 步，均跑满。它可以发现初始化异常，不能据此推算任务完成率。参见[柜门碰撞修复](studies/door-key-start.zh-CN.md)和[模型指纹](physics-fingerprint.zh-CN.md)。
4. 科研控制页使用固定布局种子 0，原生与 Cycles 两组各 30 项均通过原有工程判据。各组 28 项读相机，另有轮廓仪和纯仪表各一项。可审查[两版控制记录](scientific-campaign.zh-CN.md)与[快门及运动模糊](studies/shutter.zh-CN.md)。种子 13 的额外空间安装试跑出现脱离手柄和不可达，未形成完整配对，不计入固定布局结果。

## 版本与回放

本分支更新了 `runner/inventory.json` 内柜门待机和 M3 孔径采集两处源码摘要，保留原有检查。旧版 runner 记录按原清单识别，需在对应版本回放。未把不同清单下的结果并作同一发布版。可用 `bash milli verify --engine` 复核。

## 复现

在仓库根目录按项目常规流程准备引擎和 Cycles。使用单独的新目录。命令可复用配置和校验一致的完整采集。基础流程会采图、核对机械重置、检查可见性、生成离线页及压缩包。控制器、载荷与专题试验单独运行，用 `bash milli realism review --help` 查看接入选项。

```sh
bash milli realism run runs/check-three --cells 04 keycap S04
bash milli realism check runs/check-three/review.zip
bash milli realism run runs/check-all --quality full
bash milli realism check runs/check-all/review.zip
```

完整画质为工业和日常 800 × 600、12 spp，科研 640 × 480、16 spp。每个工位对照 `realistic`、`reference-r1`、`reference` 三档，45 个工位各三台相机，30 个科研站各一台，共 495 张重置图。所有配对要求解码后图像有变化，起始与最终档还要求至少一个像素的通道差超过 5。工业 10 的首轮固定灯位在此采样下有像素变化，但没有通道差超过 5 的像素。页面同时列出两种计数。像素差仅用于排查重复帧，不能量化真实性。实拍同机位标定和真机载荷对照仍待完成。

## 从现象追到证据

- M3 工位 04 可查看五种入口内径和 `m3/index.html`。3.06、3.09、3.14、3.20、3.30 mm 改的是光滑导向段，螺纹保持 M3。八条完整过程保留原判分。试次 0 平滑驱动消除了拧紧超速，拧松仍有夹爪穿入超限。试次 3 拧紧超速，收纳通过，拧松未跑完。详见[几何](m3.zh-CN.md)、[导孔动力学和异常复核](studies/guide-entry.zh-CN.md)与[摩擦扫描](studies/m3-friction.jsonl)。极紧配合出现数值增能，不把单次法向力和当作实测冲击。
- 工业装配可沿[排线窗口](ffc-window.zh-CN.md)、[翻盖运动](ffc-lid.zh-CN.md)、[排针量规](icsp-gauge.zh-CN.md)、[水晶头端接](rj45-termination.zh-CN.md)、[挡圈](studies/spindle.zh-CN.md)、[密封圈](studies/gland.zh-CN.md)和[整线扣持](studies/wirepath-factorial.zh-CN.md)检查配合与误判。
- 日常操作可对比[展边穿扣](shirt-closure.zh-CN.md)、[拉链](studies/zipper.zh-CN.md)、[滤网补压](studies/lint-filter.zh-CN.md)与[电池接触](battery-insertion.zh-CN.md)。注意区分动作台架、机器人闭环与重置视图。
- 科研仪器可核对[支承](scientific-supports.zh-CN.md)、[试样](scientific-coupon.zh-CN.md)、[滚轮](scientific-rollers.zh-CN.md)、[针脚](scientific-kelvin-pin.zh-CN.md)和[光电门](scientific-photogate.zh-CN.md)。各站测量误差按原工程单位报告。
