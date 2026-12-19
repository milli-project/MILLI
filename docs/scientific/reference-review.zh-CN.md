# Scientific 原件核查与场景要求

以下记录对应 NAS 上的 P1 复核版。原件路径、版本和完整散列见同项目 review/verified_files.json，按任务查 review/matrix.json。开放来源与厂商参考资料分开保管。不得把厂商对外参考图标成开源加工图。未取得任一商用整机的完整带公差制造图、装配工艺和受力标定。

## 光路工位

- 参考 56658 编号图与公开 STEP。PDF 标 6 × Ø23 有效口径，分度圆 Ø101.49。CAD 的六个 Ø23.4 台阶孔圆柱面分布在 R50.8 上。按实际装配孔、压圈、净口分别检查，保存版本与冲突。不能把两组半径混算成制造公差。
- STEP 里轮背十二槽的圆柱曲面半径 1.5 mm，轴线距主轴 10.5 mm。取过柱塞中心的横截面，固定柱塞时，中心射线在对槽位置约有 0.29 mm 余量，在 15° 位置约有 0.71 mm 重合。这个差值只反映静态几何。外壳与运动接触头应分开，需验证行程、预压与撤手回弹。禁止把厂商外观网格直接用于所有接触。
- 孔心纯转动误差为 2R sin(|θ|/2)，R 为实际孔心半径。以 50.8 mm 为例，0.33° 与 0.34° 分别偏 0.293 与 0.301 mm。角差和孔心要同时满足，以位姿直接测量。另测停在 30° 暗位、柱塞未复位、手指仍顶住轮缘、失去通光四类反例。Ø22 mm 检验截面只作几何判据，和台上的测量光束分开。
- 功率计面板按 PM100D 手册核对按键、单位、探头名、波长和量程，S120C 通过 DB9 接入。逐段核对光轴、支架、线缆端点与支撑面。书架及表单应有具体用途，能看到纸页、装订、翻折和取放差异。展示用数据不得直接成为机器人答案。
- 留存整景、仪表与文档近摄，另在真实腕摄及头部机位核验可读性。对照器件照片和图纸检查比例、倒角、材料、反射方向、接触阴影和玻璃透射。仅可见且不进入工作空间的墙柜、远景资料无需增加碰撞。进入机械臂扫掠范围的线缆、手册和夹板应有合适的物理代理。视觉稿不能替代碰撞和策略测试。

## 按设备核对

点击资料名称查看来源。尺寸单位为 mm。在线尺寸图表示仅在线核阅，未存入 NAS。

|编号|任务|取得层级|依据|已核对|还需补齐|
|---|---|---|---|---|---|
|S01|六位滤光轮换片|原厂 CAD|[56658 · PDF / STEP](https://www.edmundoptics.co.uk/document/download/485759)|6 片位、12 槽。通光 Ø23，槽形可量。|柱塞行程、预压与回弹。|
|S02|双光束分光仪装片|同类 CAD|[Cary 50 · STEP](https://github.com/BioStruct-UdeM/microscopy-filter-analysis/blob/9b80702252587598dabc46426d7b41c52099ecf4/3D_models/filter_holder.step)|下载了 Cary 50 片夹，型号和 5000 不同。|双束间距、压片及导轨。|
|S03|光学立柱定高锁紧|在线尺寸图|[VPH-S · 第 1 页](https://api.p1.mks.com/medias/sys_master/images/images/hbb/hac/8933962088478/VPH-S.pdf)|VPH-3 行高 76.2，内径 12.7。未存原件。|制动蹄剖面、摩擦与预压。|
|S04|偏振片消光调整|产品说明|[EX-5543A](https://www.pasco.com/products/complete-experiments/waves-and-optics/polarization-experiment)|偏振片、传动带和测角装置的关系。|带张力、转轴间隙和零位。|
|S05|双反射镜光路对准|开放主体|[UC2 · 45° 镜架 STL](https://github.com/openUC2/UC2-GIT/blob/afc9de36f27d5a387e6b9ef1d85ae0cf33b4d3d6/CAD/RAW/STL/20_Cube_Insert_Kinematic_Mirrormount_45_base_part2_v3.stl)|镜架底座、镜托及光阑叶片的原始网格。|磁力和调节螺钉回差。|
|S06|光具座透镜成像|操作手册|[OS-8459 · 第 3 页](https://cdn.pasco.com/product_document/012-09655B.pdf#page=3)|光轨、观察屏和透镜组成。|滑块导向面与夹紧行程。|
|S07|显微镜换倍复焦|同类 CAD|[Ei 使用指南](https://www.microscope.healthcare.nikon.com/guides/ei/en/page/observing.html)|Ei 换倍流程。另有 UC2 调焦件 STL。|转盘定位槽和焦距回差。|
|S08|目镜测微尺对线|产品规格|[Nikon · 10XCM](https://www.microscope.healthcare.nikon.com/products/accessories/eyepieces)|目镜类型和视场数。|分划实际节距和旋转阻尼。|
|S09|偏光显微镜旋转调心|产品规格|[LV100N POL LED](https://www.microscope.healthcare.nikon.com/products/polarizing-microscopes/eclipse-lv100n-pol-led/specifications)|可调心转换器和可旋转载台。|调心螺钉几何及传动比。|
|S10|柯勒照明调校|同类 CAD|[ECLIPSE Si 指南](https://www.microscope.healthcare.nikon.com/guides/si/en/page/condenser.html)|调光步骤。备有 UC2 光阑件，型号不同。|虹膜叶片行程、共轭位置。|
|S11|百分表校零与复测|尺寸图|[2046A · 第 2 页](https://www.mitutoyo.co.jp/public/cms-assets/FAQ/R452_%E3%83%80%E3%82%A4%E3%83%A4%E3%83%AB%E3%82%B2%E3%83%BC%E3%82%B8%E3%83%A2%E3%83%87%E3%83%AB%E3%83%81%E3%82%A7%E3%83%B3%E3%82%B8%E3%81%AE%E3%81%94%E6%A1%88%E5%86%85.pdf#page=2)|耳背款，柄 Ø8 公差 +0 / −0.009，球头 Ø3。|齿轮回差和回位弹簧。|
|S12|外径千分尺测量|系列尺寸图|[103-137 · B-12](https://www.mitutoyo.com/webfoo/wp-content/uploads/B_section.pdf#page=12)|按 0–25 档查表，测微螺杆 Ø6.35。|棘轮齿形和滑脱力矩。|
|S13|机械测厚规测片|局部尺寸图|[7301 · F-50](https://www.mitutoyo.com/webfoo/wp-content/uploads/F_section.pdf#page=50)|右下共用图，砧 Ø10、喉深 30。|提杆、转轴和回簧。|
|S14|涂层测厚探头校验|尺寸表|[456 · 第 15 页](https://www.elcometer.com/pub/media/contentmanager/content/456.pdf#page=15)|直探头长 45。最小试样直径为 4。|探头接触面、压入行程。|
|S15|高度尺测台阶|系列尺寸图|[192-130 · D-42](https://www.mitutoyo.com/webfoo/wp-content/uploads/D_section.pdf#page=42)|300 档的 h 为 470，公制划针另有分图。|尖端圆角、进给回差。|
|S16|万用表双表笔测量|开放辅件|[TP175 · 第 1 页](https://media.cityelectricsupply.com/media/fluke/tp175/documents/fluke_datasheet_1119173.pdf#page=1)|露针 4–19。KiCad 焊盘 Ø2，属被测件。|针尖半径、护套及锁止。|
|S17|示波器探钩挂接|开放辅件|[N2843A · 第 9 页](https://prc.keysight.com/Content/PDF_Files/N2840-97002.pdf#page=9)|KiCad 线桥 STEP 的脚距 5.08，线径 1。|钩喉尺寸、闭合行程和回簧。|
|S18|开尔文夹四线接合|局部尺寸图|[16089B · 第 18 页](https://www.cmc.ca/wp-content/uploads/2023/01/16047E_5965-4792.pdf#page=18)|图下部为 B 型。夹头约 41，端子 ≤7.9。|分离触面和实际开口曲线。|
|S19|滑线电桥寻零|电路图|[米桥 · 第 1–3 页](https://www.iitr.ac.in/Academics/static/Department/Physics/Preparatory/Autumn/5._Meter_bridge.pdf#page=1)|有效线长 1 m，附电路和滑触说明。|触针曲率、线径及夹座。|
|S20|示波器探头补偿|同类 CAD|[探头 · 第 17–18 页](https://prc.keysight.com/Content/PDF_Files/N2840-97002.pdf#page=17)|调节操作图。另存 TZC3 同类微调件。|实际槽深、工具和扭矩。|
|S21|三点弯曲装样|尺寸图|[2810-182 · 第 2 页](https://www.instron.com/wp-content/uploads/2024/07/2810-series-flexure-fixture-2810182-1.pdf#page=2)|英文表给出上下辊 Ø10，跨距 30–250。|锁紧行程。日文版数据有异。|
|S22|拉伸试片双端装夹|系列尺寸图|[2710-111 · 第 14–15 页](https://www.instron.com/wp-content/uploads/2024/07/2710-11x-screw-action-grips-reference-manual.pdf#page=14)|A 为 94，图 2-1 配表 2-2，另有防转销图。|夹齿、肩螺钉和回程间隙。|
|S23|涡流探头沿排扫查|尺寸表|[LTW2018-1](https://ims.evidentscientific.com/en/probes/eddy-current/sliding)|外形 25.4 × 44.7 × 25.4，按型号行查阅。|耐磨面、垫片和导向净空。|
|S24|倾斜摩擦起滑检测|产品规格|[A122-10](https://www.matest.com/en/product/a122-10-tilt-test)|外形及 0–75° 工作范围。|铰轴、丝杆和升降回差。|
|S25|弹簧定载压缩|原厂 CAD|[ES30 · STP / DWG](https://mark-10.com/downloads/product-downloads/ES30.zip)|原厂四格式包。每转进给 1.27 见规格表。|传动回差与加装弹簧的刚度。|
|S26|天平五点偏载检验|开放主体|[OSF · FreeCAD](https://osf.io/download/hdk53/?version=1)|秤盘、底座及四件打印文件。|传感器响应和砝码支承。|
|S27|三梁天平调衡|零件手册|[750-S0 · 第 1–2 页](https://pimcore.imlab.eu/Bestanden/Ohaus/ohaus-triple-beam-700-series-mechanical-balances-manual-en.pdf)|零件号、秤盘直径、游码安装和调零。|粗梁凹槽、游码足和阻尼。|
|S28|单摆光电门对准|操作手册|[ME-9506 · 第 4 页](https://cdn.pasco.com/product_document/Pendulum-Clamp-Manual-ME-9506.pdf#page=4)|摆夹和支杆的装配要求。|夹持细节与光电门净空。|
|S29|转动惯量仪配重|装配图|[ME-3420 · 第 1 页](https://cdn.pasco.com/product_document/012-16356B.pdf)|杆、重块、阶梯轮及键位的装配关系。|轴孔公差与锁紧扭矩。|
|S30|分析天平调平|操作手册|[CPA · 第 14 页](https://www.uvm.edu/cosmolab/om/SartoriusCPA432S_manual.pdf#page=14)|水平泡及调脚的操作顺序。|调脚螺距、支点和气泡响应。|

## NAS 上的机构首件

当前 Scientific 工作区的 review/models 有 S01 滤光轮、S05 单镜架、S11 百分表和 S26 五点称量台。复核结果见 review/models/certification.json，独立装载包为 reports/Scientific-components-01.zip。模型、原始资料与台架记录由本轮 NAS 工作区单独保存，不包含在 Git 仓库里。它们用于机构验证，尚未完成整套任务的机器人闭环评测。使用说明见 review/README.zh-CN.md。
