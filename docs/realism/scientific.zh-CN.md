# Scientific 仪器表面和受力响应复核

覆盖 S01–S25、S27–S30。S26 有独立的[数字秤实物与闭环试验](scale.zh-CN.md)。本次保留了原有任务、机器人、装配变换、碰撞体和评分逻辑。S05 沿用离线取像。

## 两轮建模

- `reference-r1` 对应 `science-reference-v1`。按[逐件清单](../../engine/milli_scientific/workcells/studio/component_specs.py)为 196 个仪器表面分配材质。喷涂件用独立清漆层，车削件与磨削件的微纹理沿各自的局部轴向或长边，打印件沿层高方向。材质和颜色是参考假设，未做实物光谱或反射分布测量。
- `reference` 对应 `science-reference-v2`。保留首轮材质，针对首轮仍连续光滑的 94 个壳体、握柄和机械件，将原始侧面重构成[封闭截面网格](../../engine/milli_scientific/workcells/studio/component_shape.py)。沿本件轴向生成圆角、斜肩、槽底和端面，子件和原装配变换不动。车槽、板边退台、壳缝、握槽的最大深度分别为 24、31、48、67 µm，临近圆角会缩小。这是加工外观的估计，未将这些尺寸写成实际接触间隙。
- 94 件中有 90 件对应已启用碰撞的几何体。S01 的套筒和压块、S11 的表壳和夹座只对应可视件。所有轮廓都保持六个支承平面，圆柱顶点也限制在原半径之内。接触模型仍按原始光滑表面计算，不能由细槽推断真实握持力。在 29 份种子 0 的 Blender 回放上逐件检查最终网格，变换保持一致，半径和支承面检查均满足 0.00005 mm 的数值容差。此容差用于比对浮点顶点，与实物公差无关。

下表中第一列给出器材或部件依据，第二列指向场景、演示或补充图片。完整的[来源与使用边界](scientific.json)区分同款、同系列和近似参考。参考图约束装配关系和材料类别，不足以确定勾缝位置、粗糙度或动力学参数。


### 光学平台

| 工位与参考 | 实景核对内容 | 首轮材质 | 二轮形状 | 尚需实测 |
|---|---|---|---|---|
| [S01 滤光轮](https://www.edmundoptics.com/f/rotating-filter-wheels/12842/) | [立柱和镜筒的相对位置](https://www.oeabt.com/uploadfile/upload/image/20250121/2025012116542726.jpg) | 镀铬立柱、消光轮体与硬氧套筒分色 | 在套筒两端车环槽，压块侧面退台 | 柱塞阻力与十二档定位力 |
| [S02 双通道样品架](https://www.agilent.com/en/p/spectroscopy/molecular/uv-vis-nir/accessories/solid-sample-holder) | [暗舱中前后架与导轨](https://altlabsource.com/cdn/shop/products/57_72933fd8-0229-4748-88a0-622772c4a788.jpg?v=1703308952&width=1445) | 暗色舱壁、浅色法兰、磨削导轨 | 对称重做两片法兰的接缝和两把手各五道握槽 | 夹片刚度与槽底公差 |
| [S03 光学立柱](https://www.ebay.com/itm/254516944786) | [锁紧侧和底座遮挡](https://media.thorlabs.com/globalassets/family-pages/sharedassets/m/mi/miniseries_postholder_clamp_a1-780.jpg) | 高反射柱面与深色压板、镜背分离 | 在座套和镜背车止口，压板边件开拼缝 | 制动预载与附加底座差异 |
| [S04 偏振分析](https://www.pasco.com/products/lab-apparatus/light-and-optics/polarization/polarization-analyzer) | [成组镜架与传感器排列](https://www.youtube.com/watch?v=nL1JrtVSPIA) | 消光脚垫、磨削支座和树脂仪表 | 四座同高车肩，光具座退台，仪表壳开缝 | 滚轮阻尼和传感器版本 |
| [S05 双镜调光](https://docs.openuc2.com/usage/disc/holobox/tutorials/first-michelson-fringes/) | [双镜架与支柱的安装层次](https://pgw.udn.com.tw/gw/photo.php?exp=3600&fw=800&sh=0&sl=W&sw=0&u=https%3A%2F%2Fuc.udn.com.tw%2Fphoto%2F2025%2F03%2F27%2Frealtime%2F31727935.jpg&w=800&x=0&y=0) | 分出打印底脚层纹、两支杆和消光光源 | 两块安装盘车止口，光源外壳前后开三道环槽 | 镜架空程与实物光斑 |
| [S06 光具座成像](https://www.pasco.com/products/lab-apparatus/light-and-optics/beginning-optics-system) | [直轨、灯箱、光屏与手位](https://sklep.fpnnysa.com.pl/userdata/public/gfx/91cb774ec842771617456bfe6e9d3d2f.jpg) | 缎面挤型、磨削双轨、橡胶握块分层 | 型材上下退台，灯壳开缝，滑车握块开三道槽 | 滑车摩擦和焦面反馈 |

### 显微镜

| 工位与参考 | 实景核对内容 | 首轮材质 | 二轮形状 | 尚需实测 |
|---|---|---|---|---|
| [S07 物镜换档](https://www.microscope.healthcare.nikon.com/products/upright-microscopes/ei) | [转换器与细调手位](https://www.yaraschool.net/staticImages/lab1.webp) | 浅色搪瓷机架、深色物镜盘和消光台肋 | 转换座开接缝，转盘和两只细调轮各车双肩 | 定位珠压力与磨损 |
| [S08 显微测微](https://www.microscopeworld.com/microscope-calibration/) | [目镜与二维测微台](https://yunpan.cdn.site.joinf.com/2469193113797632/2022/02/bkDtE4AB38.jpg) | 上漆支柱、研磨导向件和消光目镜 | 目镜座开缝，眼圈及纵横滑道套圈各车单槽 | 两轴回差和分划板刻度 |
| [S09 偏光调心](https://downloads.microscope.healthcare.nikon.com/phase7/literature/Brochures/LV100NPOL_Ci-POL_2CE-ENSH-5.pdf#page=5) | [圆台、偏振片与调心机构](https://swau.edu/assets/JL-BiologicalSciences-Student.webp) | 消光偏振件、浅漆肩座及镀铬滚道 | 方位座合模，方位和两只调心轴套各车双肩 | 转台径跳及消光位置 |
| [S10 视场光阑](https://www.microscope.healthcare.nikon.com/en_EU/products/upright-microscopes/eclipse-si) | [载台下光路与拨盘](https://www.yaraschool.net/staticImages/lab1.webp) | 机架、光源槽与三向聚光器座分色 | 光阑座开接缝，拨盘侧面车槽 | 光阑开度与照度响应 |

### 尺寸计量

| 工位与参考 | 实景核对内容 | 首轮材质 | 二轮形状 | 尚需实测 |
|---|---|---|---|---|
| [S11 百分表](https://www.mitutoyo.com/webfoo/wp-content/uploads/Common_Mistakes_in_Dimensional_Calibration_Methods_Presentation.pdf#page=11) | [表体夹持、测杆和表座](https://app.generaltechshop.com/assets/catalog/Mitutoyo_2046A-60_Dial_Gauge.pdf#page=1) | 蓝漆表体、镀铬测杆与研磨轨座 | 表体前圈车双槽，夹座侧面退台 | 测头往返滞后 |
| [S12 外径千分尺](https://www.mitutoyo.com/webfoo/wp-content/uploads/Handheld-Measuring-Instruments_GB_SMALL.pdf#page=16) | [两测量面与套筒运动](https://www.youtube.com/watch?v=Bkh4a9HR7kY) | 蓝漆弓架、磨削杆与镀铬衬套 | 衬套车缩口，检验台分壳 | 测量力与套筒刻度 |
| [S13 测厚规](https://www.orange-book.com/ja/c/products/index.html?itemCd=7301++++++++++++++++++++++++++7031) | [片材与杠杆相对位置](https://down-th.img.susercontent.com/file/9cf465a104f3087e8e144072ea67e006) | 表圈、滑轨、轴和软握块分材质 | 表壳车双肩，握柄九道贴条改为凹槽 | 压杆回位与测足压力 |
| [S14 涂层测厚](https://www.elcometer.com/en/smooth-substrate-calibration-using-the-elcometer-456-coating-thickness-gauge) | [垂直探头、校准片与底板](https://labomat.eu/3599-large_default/defelsko-thickness-gauge-blocks.jpg) | 区分钢底、夹轨、软握块和镀铬导套 | 探头握块四槽，导套单肩，底垫侧面开缝 | 探头顺应性与零点漂移 |
| [S15 高度尺](https://pim.mitutoyo.com/products/small-tool-instruments-and-data-management/height-gages/digimatic-height-gages/dial-height-gage/) | [双立柱与平台](https://images.squarespace-cdn.com/content/v1/649dfb7b7663e0453163295b/170fe39b-c192-436d-a28d-8f028e2cd5d9/052423_AllFabPrecision_0%2B72.jpg) | 镀铬双柱、蓝漆底座和缎面传动件 | 基座与底板退台，齿条套圈车肩，支架开缝 | 齿条回程和量块误差 |

### 电测

| 工位与参考 | 实景核对内容 | 首轮材质 | 二轮形状 | 尚需实测 |
|---|---|---|---|---|
| [S16 双表笔](https://www.fluke.com/en-us/learn/blog/digital-multimeters/how-to-measure-resistance) | [测点与护套的握持空间](https://www.progettiarduino.com/uploads/8/1/0/8/81088074/multimetro-digitale-led-e-resistenza_orig.jpg) | 区分黄色表套、深色表壳、软触旋钮与胶脚 | 护套下部开三槽，表壳开缝，旋钮车肩 | 触点压力和接触电阻 |
| [S17 可伸缩探钩](https://www.keysight.com/us/en/assets/9018-07557/quick-start-guides/9018-07557.pdf#page=1) | [钩头、护套与被测板](https://circuitdigest.com/sites/default/files/projectimage/How-to-Measure-Current-with-an-Oscilloscope.jpg) | 区分硬握柄、软管、护圈和金属支座 | 握柄开缝，套管下段四槽，护圈双肩 | 回缩弹力与行程 |
| [S18 开尔文夹](https://www.mouser.com/datasheet/2/878/16089_90030-1888643.pdf#page=13) | [双夹与分流器接点](https://static.wixstatic.com/media/3740fe_48b217b724cd4977b8455cf9ec318e3b~mv2.jpg/v1/fill/w_980%2Ch_1307%2Cal_c%2Cq_85%2Cusm_0.66_1.00_0.01%2Cenc_avif%2Cquality_auto/3740fe_48b217b724cd4977b8455cf9ec318e3b~mv2.jpg) | 铜色导条、绝缘座、金属支柱和胶垫 | 双柱车肩，双底座开接缝，定位板退台 | 夹口预载与四线接触 |
| [S19 米桥滑触](https://www.sitttrkerala.ac.in/index.php?id=f696ffee-df35-11f1-b7d6-02fff800531f&r=masters%2Fdownloads%2Fshow-pdf#page=28) | [标尺、滑线和寻零探头](https://aust.edu/storage/files/rUWGUbd1sHWTdNd1hbPh4S6RBh1p9g9l0EcaeAuc.jpeg) | 铜排、磨削导轨、亮圈和电木握座分离 | 亮圈车肩，电木座下部开缝 | 滑触电阻和桥丝张力 |
| [S20 探头补偿](https://www.keysight.com/zz/en/assets/6123-2213/lessons/0155Oscilloscopes101DeepDiveLesson3ProbingPart1CompensatingPassiveProbes.html) | [面板、接头与调节位置](https://www.techeyesonline.com/img/article/23_02-2021-08-001-Y_F19.png) | 浅色机壳、深色面板、橡胶支脚 | 示波器外壳开接缝，夹座上沿退台 | 微调器扭矩和补偿响应 |

### 材料与无损检测

| 工位与参考 | 实景核对内容 | 首轮材质 | 二轮形状 | 尚需实测 |
|---|---|---|---|---|
| [S21 三点弯曲](https://www.instron.com/en/products/testing-accessories/flexure-fixtures/three-point-bend-test-fixtures/) | [跨距支点与居中压头](https://www.galdabini.de/pictures/822f997cc53c459ba046a0abd36b0613.jpg?height=&q=85&width=1200) | 磨削导轨、深色横梁、缎面支板和镀铬轴 | 横梁退台，主轴车肩，托盘开缝 | 支点柔度和辊径 |
| [S22 拉伸装夹](https://www.instron.com/en/products/testing-accessories/grips/screw-side-action-grips/) | [双端钳口与标距段](https://wtb-machine.com/wp-content/uploads/2025/07/tensile-test.png) | 深色压板、磨削双柱和镀铬测力件 | 上下桥与压板分层退台，测力件车双肩 | 夹紧力、钳面摩擦 |
| [S23 铆钉列扫查](https://www.youtube.com/watch?v=LQ-flm_tP4Y) | [探头在铆钉列上方的姿态](https://www.qualitymag.com/ext/resources/Issues/2022/April/Test-%26-Inspection/QM0422-FEAT-Test-Fig4-Olympus.jpg) | 区分背板、收发端盖、软套与锚件 | 背板退台，双端盖及夹座开缝，护套开三槽 | 提离量对检测信号的影响 |
| [S24 倾斜起滑](https://matech.group/wp-content/uploads/2024/06/Matest_Cat_ENG_2023.pdf#page=67) | [侧框、转轴和调节手位](https://4.bp.blogspot.com/-OxNEjfQ54_M/VROvKL110_I/AAAAAAAAALk/ffMmcJDnL3o/s1600/frictionangle1.JPG) | 漆座、磨削耳轴、硬氧侧板和电木手轮 | 基座退台，驱动壳开缝，手轮车双肩 | 试样界面静摩擦 |
| [S25 弹簧压缩](https://mark-10.com/products/manual-test-stands/es30/) | [手轮进给及上下压盘](https://mark-10.com/img/seriesf/springsample_700x.jpg) | 电木轮缘、橡胶摇柄、镀铬受力柱 | 轮缘车双槽，摇柄五道握槽，测力表外壳开缝 | 实物弹簧刚度和传力间隙 |

### 天平与力学

| 工位与参考 | 实景核对内容 | 首轮材质 | 二轮形状 | 尚需实测 |
|---|---|---|---|---|
| [S27 三梁天平](https://allinonehighschool.com/wp-content/uploads/2018/05/day-1-metric-ladder-powerpoint.pdf#page=14) | [游码、三条梁和指示位置](https://www.youtube.com/watch?v=3rmuhbreg6w) | 蓝绿支架、缎面三梁与磨削支轴 | 底座和支臂退台，枢轴近两端车槽 | 游码卡槽阻力及零点漂移 |
| [S28 光电门单摆](https://www.pasco.com/resources/video/WzoBLozhjfY) | [摆球与门槽相对位置](https://myslu.stlawu.edu/~jmil/physics/labs/103_lab/setup_manual/img/pend_timer.jpg) | 消光横梁、深色侧壳、亮柱夹和橡胶把手 | 两门柱外壳开缝，手柄开四道握槽 | 遮光阈值与轴耗散 |
| [S29 转动惯量](https://cdn.pasco.com/product_document/Mini-Rotational-Accessory-Manual-CI-6691.pdf#page=2) | [横杆、双配重和读出机构](https://physicsbykinsella.weebly.com/uploads/4/7/5/3/47539039/7486887_orig.jpg) | 缎面盘、双夹桥、消光编码器和磨削环 | 盘侧退台，编码器壳开缝，转环车肩 | 锁紧预载与转子质量分布 |
| [S30 天平调平](https://shop.sartorius.com/medias/Operating-Instruction-Entris-.pdf?context=bWFzdGVyfGRvY3VtZW50c3wyNDg4ODE4fGFwcGxpY2F0aW9uL3BkZnxhR0ZtTDJnNVl5ODVOemt3TVRnek1URXlOek0wfDJmZDEwZTVkMjBkZTA1ZGU5Y2UwYjFkNjhiNGNlZWEyOGM0Njc5ZDMyMWY0NGFjZjJmZjk4NDk4OGFkNGUxMDg#page=10) | [双脚与水平泡的布置](https://www.pharmazeutische-zeitung.de/fileadmin/_processed_/9/8/csm_62880_948bde944c.jpg) | 蓝绿手柄、亮轴头、磨削螺杆和树脂轮缘 | 左右柄合模缝与两侧轮缘各三道握槽 | 螺距误差和气泡阻尼 |

### 本地资源差异

以下三处兼容处理在三种渲染设置中均生效，避免把缺件修复计入两轮外观改动。

- S25 本机没有 `assets/product/ES30.npz`。保留回放中的机架、梁、导套、立柱和驱动几何体，铭牌和螺栓按其外表面重定位。螺杆仍按原手轮记录旋转。文件存在时继续强制校验 SHA-256，实测损坏文件会报错。此处未验证原 STEP 转换或其碰撞净距。
- S28 本机没有 `Knob28.npz`，使用参数化 18 瓣盲孔旋钮。原资产存在时仍校验摘要。瓣数和孔底几何是近似。
- S30 使用已注册的左右各 64 段轴套代替旧单件引用，保留中央通孔。

## 受力与步长试验

以下载荷轨迹是第一批模型的对照记录，S04 当时仍用固定中心轴承重。当前版本由三只弹簧导轮支承，局部接触容差也有调整。[导轮承载和接触切换](scientific-rollers.zh-CN.md)给出了新数据。S22 和 S28 的动态复测分别见[试片惯量](scientific-coupon.zh-CN.md)和[光电门摆](scientific-photogate.zh-CN.md)。

[完整记录](scientific-probes.json)来自 MuJoCo 3.16.0，在种子 0、7 的原始场景上各执行一次几何与载荷检查。每一步长、每一方向都复制初始状态，在一个关节施加 10 ms 升余弦力或力矩，再释放 20 ms。各积分区间用脉冲积分均值匹配冲量。用同一步长的零载对照消除初态自由运动，每 0.5 ms 同步采样一次。施力只发生在诊断副本上，未通过机器人夹指加载。

每组先测 500、250、125 µs。对相邻步长，在两个方向、全部采样时刻取响应差绝对值的最大值，除以较细步长的最大响应。下表的 Δ 为该比率在两个种子中的较大值。峰值列为种子 0 在 125 µs 步长下的较大绝对响应。对直线关节使用 N 和 mm，对转动关节使用 N·m 和 mrad。此处 Δ 衡量数值敏感性，不能解释为实物误差。

| 工位 | 测试关节 | 外载峰值 | 响应峰值 | Δ 500/250 | Δ 250/125 |
|---|---|---:|---:|---:|---:|
| S01 | `s01_push` | ±0.16 N | 0.0008478 mm | 2.12% | 1.02% |
| S02 | `sample/leaf-1-1` | ±0.024 N | 0.1062 mm | 1.74% | 0.87% |
| S03 | `shoe/y` | ±0.12 N | 7.501e-05 mm | 5.55% | 2.95% |
| S04 | `roller/0/travel` | ±0.09 N | 7.827e-05 mm | 64.03% | 60.31% |
| S05 | `A/turn_yaw` | ±0.0007 N·m | 4.006 mrad | 1.64% | 0.83% |
| S06 | `bearing` | ±0.33 N | 7.856e-05 mm | 2.52% | 1.25% |
| S07 | `plunger` | ±0.06 N | 0.0002001 mm | 5.25% | 2.59% |
| S08 | `lost/x` | ±0.32 N | 0.002528 mm | 20.73% | 13.98% |
| S09 | `runout/u` | ±0.25 N | 0.02113 mm | 1.50% | 0.80% |
| S10 | `field-stop` | ±0.001 N·m | 0.001181 mrad | 4.83% | 2.37% |
| S11 | `s11_travel` | ±0.044 N | 3.118e-06 mm | 5.42% | 2.73% |
| S12 | `cell` | ±0.62 N | 0.0009046 mm | 4.16% | 2.15% |
| S13 | `reading` | ±0.07 N | 1.724e-05 mm | 4.45% | 2.19% |
| S14 | `compliance` | ±0.084 N | 0.07902 mm | 31.24% | 13.77% |
| S15 | `feel` | ±0.23 N | 0.06539 mm | 2.07% | 1.85% |
| S16 | `positive/travel` | ±0.13 N | 0.137 mm | 2.69% | 1.32% |
| S17 | `retract` | ±0.12 N | 0.0001097 mm | 5.55% | 2.77% |
| S18 | `high/source/pivot` | ±0.004 N·m | 0.0339 mrad | 36.06% | 28.42% |
| S19 | `travel` | ±0.08 N | 0.0916 mm | 1.48% | 0.72% |
| S20 | `angle` | ±5e-05 N·m | 0.1237 mrad | 1.74% | 0.88% |
| S21 | `near/spring` | ±0.45 N | 0.0003852 mm | 1.53% | 0.73% |
| S22 | `upper/squeeze` | ±0.78 N | 0.0224 mm | 4.26% | 2.06% |
| S23 | `transmit/flex` | ±0.11 N | 0.04451 mm | 2.01% | 0.96% |
| S24 | `pad` | ±0.4 N | 0.01839 mm | 3.09% | 1.83% |
| S25 | `compression` | ±0.17 N | 0.05622 mm | 4.47% | 2.34% |
| S27 | `angle` | ±0.003 N·m | 0.01268 mrad | 1.86% | 1.01% |
| S28 | `swing` | ±0.012 N·m | 0.1312 mrad | 0.50% | 0.25% |
| S29 | `north/preload` | ±0.4 N | 0.04571 mm | 9.01% | 3.51% |
| S30 | `left/clearance` | ±0.113 N | 5.154e-05 mm | 3.46% | 1.66% |

### 对高敏感度工位加密步长

250/125 µs 比率超过 10% 的四站追加 62.5、31.25 µs。10% 仅用来分配复测预算。两轮合计 570 条独立轨迹，均未触发 MuJoCo 警告，所测坐标有限。

| 工位 | Δ 125/62.5 | Δ 62.5/31.25 | 两个最细步长的最大绝对差 |
|---|---:|---:|---:|
| S04 | 37.79% | 24.84% | 1.991e-05 mm |
| S08 | 4.14% | 2.46% | 6.044e-05 mm |
| S14 | 8.21% | 0.23% | 0.0001793 mm |
| S18 | 19.79% | 12.38% | 0.004118 mrad |

S08 和 S14 在更细的两档下差异收窄。S04 的滚轮受预紧约束，本次测得的响应仅约 0.08 µm，分母很小。S18 的夹口轴由等比约束联动。两者在最细两档仍超过 10%，需分别检查滚轮接触切换和夹口联动，不能据此宣称力学已收敛。本试验未测整段机器人任务、真实载荷曲线、传感延迟或材料破坏。

### 对 S04 和 S18 单独复测求解器容差

[额外的 72 条轨迹](scientific-constraints.json)重复两个种子，比较 62.5、31.25、15.625 µs 步长，并将求解器停止容差由 10⁻¹⁰ 收紧至 10⁻¹³。保留每次最多 42 次迭代。这一改变只在试验副本上存在。下表取 31.25/15.625 µs 的比率，分母统一为整段细步长轨迹峰值。

| 工位 | 容差 | 加载 0–10 ms | 全程 0–30 ms | 最大差出现时间 |
|---|---:|---:|---:|---:|
| S04 | 10⁻¹⁰ | 16.16% | 28.71% | 30 ms |
| S04 | 10⁻¹³ | 16.16% | 24.59% | 27.5 ms |
| S18 | 10⁻¹⁰ | 5.15% | 6.93% | 11.5 ms |
| S18 | 10⁻¹³ | 5.15% | 6.93% | 11.5 ms |

S04 在原容差下继续缩小步长后，全程偏差从 24.84% 升到 28.71%，最差时刻在卸载末段。S18 的差异随步长减半继续下降，收紧停止容差在当前精度下没有可见收益。暂时保留正式仿真的参数，后续应以接触切换和台架力曲线为依据。

### S04 的预紧力和接触切换

[滚轮补验](scientific-preload.json)检查了前述高相对偏差是否伴随脱离接触。在两种初态下，从弹簧力读得 0.27131 N 的初始预紧力。按零载荷、0.09 N、初始预紧力及其 1.5 倍、2 倍施加 10 ms 向外脉冲，卸载 20 ms。对 500、62.5、31.25、15.625 µs 四档逐积分步检查滚轮和轮圈之间的有效接触约束。共 40 条仿真轨迹，两个种子的局部结果一致。可用 `bash milli python -m tools.check_roller_preload runs/roller.json` 复查。

- 0.09 N 组和载荷等于预紧力的组都未失去接触。0.09 N 的亚微米位移对步长仍敏感，未发现接触脱离导致该现象的证据。
- 1.5 倍和 2 倍预紧力时各脱离一次并恢复接触。最细两档分别得到 56.96–56.97 µm 和 153.24–153.27 µm 外移峰值，最细档分别脱离约 6.69 和 8.55 ms。按初态位置计算峰值，与上表扣除无载轨迹后的微小位移不同。

这些读数约束的是模型内部行为。接触切换时刻、预紧力和加载曲线还缺实物试验。

## 远景能看到多少细节

29 站各有 `realistic`、`reference-r1`、`reference` 三个头部初态画面。本轮共核验 87 份图像摘要，同站三档的姿态摘要和相机标定一致，图像摘要互不相同。投影复核最大误差小于 0.000068 px。每像素仅 3 次采样，远景里的小字、表盘和细槽可能被去噪抹平，不能据此判断读数准确性。

使用种子 0 的头部相机内外参，以每个槽位处的局部轴线为中心，将名义槽宽两端投影到 640 × 480 像面。150 处中有 150 处估计不足一像素，最大约 0.78 px。这是尺度估算，未检测侧面可见性、遮挡、圆角裁窄或局部反光。头部远景适合检查配色、装配和比例。槽形需结合近景和几何检查，不宜仅凭远景像素差判断质量。

### S13 同机位近景

首轮的九道凸条只覆盖正面。第二轮保留各道中心高度，用侧面连续的九道凹槽替换凸条，避免两组纹理交叉。两图都沿用种子 0 的同一份回放，使用独立检查相机与 16 次采样。该镜头不提供给策略，也不计入主相机评测。

| 首轮握柄 | 二轮握柄 |
|---|---|
| ![九道正面贴条](s13-grip-v1.png) | ![绕握柄延伸的九道槽](s13-grip-v2.png) |

## 复现

在项目根目录执行。诊断输出需使用未占用的文件名。

```bash
bash milli python -m unittest tools.test_scientific_reference
bash milli python -m tools.check_scientific_reference runs/scientific-probes.json
bash milli python -m tools.check_scientific_reference runs/scientific-constraints.json \
  --cells S04 S18 --investigate
```

以 S25 和 S13 为例，离线生成相同初态的三档回放。在独立进程中检查 S25 的材料、变换、网格有效性和边界，再单独渲染 S13 的检查视图。若本机的 bpy 位于其他路径，替换示例解释器。

```bash
d="$PWD/runs/scientific-studio"
bash milli python -m tools.scientific_survey "$d" --cells S25 S13 \
  --profiles realistic reference-r1 reference --samples 3
export PYTHONPATH="$PWD/engine/milli_scientific/workcells"
for profile in science-reference-v1 science-reference-v2; do
  engine/optics/cpu/bin/python tools/check_scientific_studio.py \
    "$d/S25/realistic/packet" --profile "$profile"
  engine/optics/cpu/bin/python tools/check_scientific_studio.py \
    "$d/S13/realistic/packet" --profile "$profile" --detail-s13 "$d/grip-$profile"
done
```
