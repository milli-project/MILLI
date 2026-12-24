# Scientific 任务、仪器与操作判据

从 [工程入口](../../engine/milli_scientific/workcells/README.zh-CN.md) 运行。每行列出默认控制器使用的本体。[机型与布局说明](layouts.zh-CN.md)列出其他适配组合。名称与型号指明设计依据，仿真采用的局部机构、阻尼、间隙与传感响应均有独立建模。诊断量单位跟随仪器，合格还须满足过程、释放、接触和网格检查。

括号内为主回合中真实采集的传感通道。数字示值、标定负载与位姿反馈按任务提供。表中的阈值是本项目仿真标准，不能推为厂商保证的实际精度。

## 光路与调整

| 任务号与名称 | 本体与观测 | 参考仪器 | 主诊断量与上限 | 关键过程与验收条件 |
|---|---|---|---|---|
| S01 六位滤光轮换片 | Panda (head, wrist) | [Edmund Optics 56-658](https://www.edmundoptics.co.uk/document/download/485759) | 孔心偏差 ≤ 0.3 mm | 一片跨两档。夹持时柱塞行程达到 0.60 mm 并持续 20 ms，离手后降至 0.114 mm 以内并带载稳定 70 ms。角差 ≤0.5°，孔偏 ≤0.30 mm，净半径 ≥11 mm。离手且定位珠有压力，保持 300 ms。 |
| S02 双光束分光仪装片 | Panda (head) | [Agilent Cary 5000](https://www.agilent.com/cs/library/flyers/Public/5991-2220EN_PromoFlyer_UV_Solid_Sample_Holder.pdf) | 框边落座缝隙 ≤ 0.2 mm | 每槽两处挡肩和四处压片分别测力。插入时压片要让开超过 0.08 mm，释放后仍压紧框边。双槽对应正确。框缝 ≤0.20 mm，倾角 ≤0.5°，束边净空 ≥0.50 mm。撤手后同时保持 300 ms。 |
| S03 光学立柱定高锁紧 | 双 PiPER (head, reticle, left_wrist, right_wrist) | [Newport VPH-3](https://api.p1.mks.com/medias/sys_master/images/images/hbb/hac/8933962088478/VPH-S.pdf) | 光轴高度误差 ≤ 0.25 mm | 松开时制动块仍有弹簧预压。锁住时制动块与两条支承筋同时受力，需在不扶旋钮时完成主动试推。高度误差 ≤0.25 mm，方位误差 ≤0.5°。脱手承受 1 N 达 200 ms，滑移 ≤0.10 mm，卸载后稳住 300 ms。 |
| S04 偏振片消光调整 | Panda (head) | [PASCO EX-5543A](https://www.pasco.com/products/complete-experiments/waves-and-optics/polarization-experiment) | 偏振轴交叉角误差 ≤ 1 deg | 三只导轮支承转盘。手柄先正转超过 6°，探测器示值越过最低点后重新上升，反转量须大于 0.45°。交叉角误差 ≤1°，扣除基线后透射比 ≤0.0004，角速度绝对值 <0.25°/s。撤手后保持 300 ms。 |
| S05 双反射镜光路对准 | Panda (near_screen, far_screen) | [openUC2 45° 运动镜架](https://github.com/openUC2/UC2-GIT/blob/afc9de36f27d5a387e6b9ef1d85ae0cf33b4d3d6/CAD/RAW/STL/20_Cube_Insert_Kinematic_Mirrormount_45_base_part2_v3.stl) | 两孔最大偏心 ≤ 0.3 mm | 每镜三个承点保持接触，螺纹进给误差小于 0.005 mm。支座间隙不超过 10 μm，基准螺钉不得被误调。近、远孔偏心均 ≤0.30 mm。束斑须完整通过两孔，经两次反射抵达末端，撤手后保持 500 ms。 |
| S06 光具座透镜成像 | Panda (screen) | [PASCO OS-8459](https://cdn.pasco.com/product_document/012-09655B.pdf#page=3) | 像面偏差 ≤ 1 mm | 两只滑脚全程各承受超过 0.04 N。夹持期间扫描行程超过 2 mm，到峰值位置后需向回移动超过 0.10 mm。像面差和偏心各 ≤1 mm，条纹对比度 ≥0.90，通光比 ≥0.70。静置 400 ms，放大率须在指定共轭支路。 |

## 显微成像

| 任务号与名称 | 本体与观测 | 参考仪器 | 主诊断量与上限 | 关键过程与验收条件 |
|---|---|---|---|---|
| S07 显微镜换倍复焦 | Panda (head, eyepiece) | [Nikon ECLIPSE Ei](https://www.microscope.healthcare.nikon.com/guides/ei/en/page/observing.html) | 物镜档位角误差 ≤ 0.3 deg | 分度槽分段建模。柱塞顶起并带载越肩的角程须超过 65°，入槽复位 ≥90%，终态弹力 >0.025 N。档位角差 ≤0.3°，物镜不得碰片。高倍偏心 ≤22.5 μm，清晰度 ≥0.90，撤手后保持 350 ms。 |
| S08 目镜测微尺对线 | Panda (head, plate, ocular, coincidence) | [Nikon CFI 10XCM](https://www.microscope.healthcare.nikon.com/products/accessories/eyepieces) | 锚点位置误差 ≤ 3 um | 目镜环先于两只平移手轮动作。把手轮回差和台尺的实际位移分开记录，同时检查零线与远端刻线。两个锚点偏差各 ≤3 μm，夹角 ≤0.2°，每格 10.00 ± 0.12 μm。松手后保持 400 ms。 |
| S09 偏光显微镜旋转调心 | Panda (head, eyepiece) | [Nikon LV100N POL LED](https://www.microscope.healthcare.nikon.com/products/polarizing-microscopes/eclipse-lv100n-pol-led/specifications) | 最大径向漂移 ≤ 15 um | 三只导轮分别监测接触。复核期间不允许靠手轮继续追着标记走。记录整段轨迹，包括两次停表之间的峰值。同向转过 359–361°，全程标记可见，最大径向漂移 ≤15 μm。结束时角速度 <0.25°/s，稳定 300 ms。 |
| S10 柯勒照明调校 | Panda (head, illuminator) | [Nikon ECLIPSE Si](https://www.microscope.healthcare.nikon.com/guides/si/en/page/condenser.html) | 像心相对视场直径 ≤ 1 % | 八片叶片各有独立销槽。每条边都要移动超过 1.55 mm，驱动销全程偏差 <0.085 mm。收小居中后须脱手 200 ms。像心偏差 ≤视场直径的 1%，边缘模糊 ≤2%。光阑终径为视场的 102%–105%，无遮挡保持 400 ms。 |

## 精密尺寸

| 任务号与名称 | 本体与观测 | 参考仪器 | 主诊断量与上限 | 关键过程与验收条件 |
|---|---|---|---|---|
| S11 百分表校零与复测 | 双 PiPER (right_wrist) | [Mitutoyo 2046A](https://www.mitutoyo.co.jp/public/cms-assets/FAQ/R452_%E3%83%80%E3%82%A4%E3%83%A4%E3%83%AB%E3%82%B2%E3%83%BC%E3%82%B8%E3%83%A2%E3%83%87%E3%83%AB%E3%83%81%E3%82%A7%E3%83%B3%E3%82%B8%E3%81%AE%E3%81%94%E6%A1%88%E5%86%85.pdf#page=2) | 两次落点行程差 ≤ 0.01 mm | 独立检查球、锥体、套筒和支承面。测球力 ≤1.4 N，压入量 ≤0.01 mm。两段接触均至少 120 ms，中间须完全离开。预压行程 0.5–1.5 mm，指针距零 ≤1.8°。两次行程差 ≤0.01 mm，撤手后再次归零并保持 300 ms。 |
| S12 外径千分尺测量 | 双 PiPER (head, left_wrist, right_wrist) | [Mitutoyo 103-137](https://www.mitutoyo.com/webfoo/wp-content/uploads/B_section.pdf#page=12) | 直径误差 ≤ 0.03 mm | 棘爪抬升 >0.17 mm 达 5 ms，随后回到 0.055 mm 以下。越齿段棘轮相对转动 >9°，测杆转角变化 <7°。两侧测力均在 5–10 N，直径差 ≤0.03 mm，偏斜 ≤1°。扶持读数和全部撤手各要稳定 200 ms。 |
| S13 机械测厚规测片 | 双 PiPER (head, right_wrist) | [Mitutoyo 7301](https://www.mitutoyo.com/webfoo/wp-content/uploads/F_section.pdf#page=50) | 测厚误差 ≤ 0.03 mm | 穿越时净空 >0.42 mm。上下砧分别承压，测砧投影距板边和孔边均 ≥0.50 mm，拨叉必须退出受力。有效读数段 ≥250 ms，上砧压力 ≤1.4 N，测厚误差 ≤0.03 mm，波动 ≤0.01 mm。退出后复零 200 ms。 |
| S14 涂层测厚探头校验 | PiPER (head, wrist) | [Elcometer 456 · T456CF1S](https://www.elcometer.com/pub/media/contentmanager/content/456.pdf#page=15) | 端面倾角 ≤ 2 deg | 端面分四区，每区压力都要超过 0.002 N 并同时持续 200 ms。相邻测点之间抬离至少 2 mm，不能拖动探头。按指定次序完成五次。倾角 ≤2°，落点偏差 ≤0.50 mm，单次接触滑移 ≤0.10 mm，归座保持 220 ms。 |
| S15 高度尺测台阶 | Panda (head) | [Mitutoyo 192-130](https://www.mitutoyo.com/webfoo/wp-content/uploads/D_section.pdf#page=42) | 阶差误差 ≤ 0.05 mm | 同一次复零中两键须共同压下 100 ms。移动期间尖端净空 >0.08 mm，测量距台阶边缘 ≥0.30 mm。三次落座各保持 200 ms。阶差误差 ≤0.05 mm，回程闭合差 ≤0.02 mm，底座抬离 ≤0.05 mm。 |

## 电子测量

| 任务号与名称 | 本体与观测 | 参考仪器 | 主诊断量与上限 | 关键过程与验收条件 |
|---|---|---|---|---|
| S16 万用表双表笔测量 | 双 PiPER (head, left_wrist, right_wrist) | [Fluke TP175 · 测试板](https://media.cityelectricsupply.com/media/fluke/tp175/documents/fluke_datasheet_1119173.pdf#page=1) | 双针最大径向误差 ≤ 0.65 mm | 焊盘直径 2 mm。分开检测正确焊盘、邻位焊盘和护套。每支针都要在本次接触中限制滑移，两个时间窗还必须重叠。每针径向误差 ≤0.65 mm，滑移 ≤0.15 mm。各承压 0.10–1.00 N，重叠 ≥250 ms，归座稳定 220 ms。 |
| S17 示波器探钩挂接 | 双 PiPER (head, inspection) | [Keysight N2843A 探钩](https://prc.keysight.com/Content/PDF_Files/N2840-97002.pdf#page=9) | 线桥相对钩喉滑移 ≤ 0.3 mm | 张口、下穿、入腔必须按顺序发生。闭合后钩唇和套口两侧都要受力，逃逸口比线径窄至少 0.10 mm。试拉前脱手 ≥250 ms，再承受 0.10 N 至少 100 ms。滑移 ≤0.30 mm，不能碰邻桥，终态稳住 250 ms。 |
| S18 开尔文夹四线接合 | Panda (head, wrist) | [Keysight 16089B](https://www.cmc.ca/wp-content/uploads/2023/01/16047E_5965-4792.pdf#page=18) | 夹体滑移 ≤ 0.3 mm | 每只夹头的送流和取样触点分别记录。张口要比端柱宽至少 0.30 mm，夹紧后上下边缘各留 0.50 mm 以上。四路压力分别 >0.028 N，夹头角度 <4°，滑移 ≤0.30 mm。不能误碰旁路，撤手后共同稳定 300 ms。 |
| S19 滑线电桥寻零 | PiPER (head) | [IIT Roorkee 米桥](https://www.iitr.ac.in/Academics/static/Department/Physics/Preparatory/Autumn/5._Meter_bridge.pdf#page=1) | 轴向误差 ≤ 1 mm | 滑触脉冲至少 60 ms。两侧都要出现幅度超过 0.7° 的有效反向偏转。避开铜条，单次点触的滑移不得超过 0.20 mm。距平衡点 ≤1 mm，指针偏转 ≤满量程的 2%，移动速度 <1.5 mm/s。保持接触稳定 300 ms。 |
| S20 示波器探头补偿 | Panda (head, scope, boresight) | [Keysight N2843A 补偿器](https://prc.keysight.com/Content/PDF_Files/N2840-97002.pdf#page=17) | 刀头偏轴 ≤ 0.15 mm | 驱动时偏轴 ≤0.15 mm，插入深度为槽深的 60%–103%。槽壁须受力，刀尖不得刮碰外壳，调节角程 ≥2°。拔出后连续 250 ms 内，过冲和平台误差各 ≤2%，至少有五个完整周期，回转漂移 ≤0.5°。 |

## 材料试验

| 任务号与名称 | 本体与观测 | 参考仪器 | 主诊断量与上限 | 关键过程与验收条件 |
|---|---|---|---|---|
| S21 三点弯曲装样 | PiPER (head) | [Instron 2810-182](https://www.instron.com/wp-content/uploads/2024/07/2810-series-flexure-fixture-2810182-1.pdf#page=2) | 跨中偏心 ≤ 0.25 mm | 两座都须在持柄时卸力到 0.02 N 以下至少 65 ms。放试条前重新锁至 0.50 N 以上，不能让试条坐在挡肩上。跨距误差 ≤0.50 mm，跨中偏心 ≤0.25 mm，端部偏差 ≤1 mm，偏航 ≤1°。辊距漂移 ≤0.10 mm，稳住 300 ms。 |
| S22 拉伸试片双端装夹 | 双 PiPER (head, marks) | [Instron 2710-111](https://www.instron.com/wp-content/uploads/2024/07/2710-11x-screw-action-grips-reference-manual.pdf#page=14) | 夹区中心误差 ≤ 0.3 mm | 各端的固定和活动钳口都要承压。限制销的侧偏 ≤0.075 mm。夹紧力必须作用在夹持段，不能咬住肩部。两端中心误差 ≤0.30 mm，深度误差 ≤0.50 mm，倾角 ≤0.50°。试拉 1 N 达 300 ms，滑移 ≤0.10 mm，卸载后保持 300 ms。 |
| S23 涡流探头沿排扫查 | PiPER (head) | [Evident LTW2018-1](https://ims.evidentscientific.com/en/probes/eddy-current/sliding) | 扫查横向偏差 ≤ 0.5 mm | 两侧压力均需超过 0.03 N。每个紧固件中心单独设窗，按顺序检查七次。有效覆盖按扫过的距离计算。横向偏移 ≤0.50 mm，倾角和航向偏差各 ≤1°。掉压间隔 ≤10 ms，覆盖 ≥98%，七个窗口全部有效。 |
| S24 倾斜摩擦起滑检测 | PiPER (head) | [Matest A122-10](https://www.matest.com/en/product/a122-10-tilt-test) | 起滑角超调 ≤ 0.3 deg | 试样先自由静置 300 ms。相对速度 ≥2 mm/s 且持续 50 ms 才认定起滑，取这段运动的起点为基准。有效进给角速度 0.20–1.00°/s。起滑后最大超调 ≤0.30°，终态在 ±0.05° 内稳定 300 ms。 |
| S25 弹簧定载压缩 | PiPER (head) | [Mark-10 ES30](https://mark-10.com/downloads/product-downloads/ES30.zip) | 档位载荷绝对误差 ≤ 0.15 N | 稳定段内逐点比较仪表示值与上端圈载荷。两路都在目标 ±0.15 N 内，且手轮转速 <2.5°/s，才累计时间。两档各 ≥300 ms，峰值分别 ≤2.30 和 4.30 N，偏心 ≤0.50 mm。卸载示值 ≤0.05 N，分离后保持 200 ms。 |

## 力学与称量

| 任务号与名称 | 本体与观测 | 参考仪器 | 主诊断量与上限 | 关键过程与验收条件 |
|---|---|---|---|---|
| S26 天平五点偏载检验 | PiPER (head) | [Hubbard–Pearce 数字秤](https://osf.io/download/hdk53/?version=1) | 五点最大落点误差 ≤ 0.75 mm | 砝码每次抬离 ≥3 mm，落下后只允许底面接触。单次滑移 ≤0.10 mm，压入量 <0.12 mm，整个序列不能返回桌面。各点偏差 ≤0.75 mm，倾角 ≤1°，速度 ≤0.20 mm/s。示值为 100.0 ± 0.5 g，五处分别稳定 400 ms。 |
| S27 三梁天平调衡 | Panda (head, index) | [OHAUS 750-S0](https://pimcore.imlab.eu/Bestanden/Ohaus/ohaus-triple-beam-700-series-mechanical-balances-manual-en.pdf) | 指针距零线 ≤ 0.5 mm | 两枚粗游码须各提起至少 3.3 mm。落到最近槽后，横向错位和竖向余隙各 ≤0.10 mm，底脚实压 >0.01 N。读数误差 ≤0.10 g，指针距零 ≤0.50 mm，梁速 ≤0.20°/s。游码与秤盘均无异常接触，脱手平衡 500 ms。 |
| S28 单摆光电门对准 | Panda (head, alignment) | [PASCO ME-9506 与 ME-8752](https://cdn.pasco.com/product_document/Pendulum-Clamp-Manual-ME-9506.pdf#page=4) | 过门偏心 ≤ 1 mm | 锁块压力 >0.4 N，门架漂移 ≤0.20 mm。释放角度为 10° ± 0.5°，释放速度 ≤1°/s。随后不能碰球或误挡光。连续四次完整过门且方向交替，过门偏心 ≤1 mm。第四次离开后至少 100 ms 内光路保持畅通。 |
| S29 转动惯量仪配重 | 双 PiPER (head) | [PASCO ME-3420](https://cdn.pasco.com/product_document/012-16356B.pdf) | 半径差 ≤ 0.3 mm | 每块移动都要有另一端支撑，锁柄转角须超过 12°。两侧锁紧力 >0.35 N，松手后持续检查孔与杆的相对移动。两侧目标误差各 ≤0.50 mm，半径差 ≤0.30 mm，滑移 ≤0.20 mm。完全离手后同向自由转过至少 180°。 |
| S30 分析天平调平 | PiPER (head, vial) | [Sartorius CPA 系列](https://www.uvm.edu/cosmolab/om/SartoriusCPA432S_manual.pdf#page=14) | 机座最大倾角 ≤ 0.05 deg | 两脚都要实际转动超过 5°。全程三只支脚各承压 >0.10 N，底座漂移 ≤0.50 mm，偏航 ≤0.20°。两轴倾角各 ≤0.05°，气泡偏心 ≤0.30 mm，泡心速度 ≤0.25 mm/s。撤手后同时满足 500 ms。 |

## 核对来源

型号链接指向主资料。对于缺少原厂内部结构图的设备，形状参考、配套开放件与重新设计的接触模型分别登记。见[原件复核](reference-review.zh-CN.md)、[首批四项与扩展工位的材料记录](../../engine/milli_scientific/workcells/REFERENCES.zh-CN.md)及配套资料中的逐项来源页。
