# 工业工位的实景对照与装配检查

这轮覆盖 13 个工业工位。[M3 的孔阵试验](m3.zh-CN.md)和 [FFC 的夹持试验](ffc.zh-CN.md)单列。下表首列使用每个工位的代表任务编号。实拍、厂商图纸和操作记录的原链接、能支持的判断见[工业来源库](industrial.json)。实拍用于核对安装关系、材料类别和工装布置。灯位、反射率、附属零件尺寸为建模假设，未从实拍反求。

## 同一布局的两次修改

从 `realistic` 出发，`reference-r1` 在各工位原有磨损、纹理、粗糙度节点上调整具体材料，保留原有反射纹理。12 站把原本对准当前工件的局部灯改为固定朝向，RJ45 沿用已固定的灯。第二轮 `reference` 在此基础上改装配几何。默认 `legacy` 保持原样。两轮均沿用原相机、机器人、控制、碰撞和评分。下表中沉台、槽印和机柜外壳等仅作为渲染几何，不增加碰撞体。

| 工位 | 实景对照 | 第一轮材料 | 第二轮几何及复核范围 |
|---|---|---|---|
| 01 RJ45 | Moxa 安装图、[HYDRO 通信柜](<https://www.hydro.ch/data/images/galeries/Telecommunication/Vissoie_AC_HD7.png>)、[水晶头端接](rj45-termination.zh-CN.md) | 透明聚碳酸酯、烤漆与 PVC 护套 | 端子和通风孔避让。重建四对双绞线的解绞段、排线与压接齿，八条绝缘线之间的最小间距下界为 54.04 µm。 |
| 02 USB-C | Adafruit 母座、[rbaron 电源板](<https://img.youtube.com/vi/3Acu_VfSuck/maxres1.jpg>) | 拉伸镍壳、阻焊层 | 电容底座原先压住 M3 固定焊盘，中心向板内移 2.5 mm，补铝壳卷边和泄压刻线。 |
| 03 USB-A | SparkFun 接口、[MySKU 测试桌](<https://pic.mysku-st.net/uploads/pictures/06/60/83/2019/04/18/c06f77.jpg>) | 镍壳、滤光片、粉末喷涂钢板 | 将盖板分成连续肋和槽间桥，105 个孔实际穿过外蒙皮，内侧有背板，边缘有斜折片。 |
| 09 ICSP | Arduino Uno 引脚图、[教学实验板](<https://lab.arts.ac.uk/uploads/images/gallery/2024-10/scaled-1680-/9BsiOQuvRG7T3Xcl-avr-greenlight.jpg>) | 镀锡引脚、玻纤板边、绝缘塑料 | 六个钻孔随直径同步调整孔壁和焊盘。插针入口跟随引脚节距，支柱补定位台肩和底部垫圈。 |
| 11 M.2 | iFixit、[Kingston 装机实拍](<https://www.tomshardware.com/news/worldwide-ssd-shipments-fall-by-over-10-percent>) | 阻焊层、封装树脂、磷青铜 | 补半孔内侧电镀，沉孔避开平移后的托座。远景看不到孔壁，复查后补阳极氧化底板两边的裸铝接地带与接地孔。 |
| 12 DIN | [Phoenix Contact 控制柜](<https://caas.phoenixcontact.com/caas/v1/stable/media/73424/full/b700?format=jpg>)、安装演示 | 玻纤尼龙、继电器封装、镀锌轨 | 螺钉井内补驱动槽，导轨腹板增加固定 25 mm 节距的冲压槽印。槽印保留钢板背衬。 |
| 13 弹簧端子 | [Phoenix Contact](<https://caas.phoenixcontact.com/caas/v1/stable/media/76756/full/b700?format=jpg>)、PackExpo 接线演示 | 端子壳、按钮、压接端面 | 重复的整块底脚换成接触台垫的四个支脚，去掉导轨腹板重复绘制的开口。 |
| 15 轴承 | SKF 6004、KNIPEX、[C-Tech 维护现场](<https://www.c-tech.co.th/mmservice>) | 磷化卡环、工具板、钢球油膜 | 保持架九个铆钉补背面镦头，轴座外半径对齐 25.90 mm 碰撞包络并移动车削纹。 |
| 18 活塞密封 | Parker 手册、[HARSLE](<https://5nrorwxhlpporik.leadongcdn.com/cloud/ijBplKimRijSnmpkoolok/18.png>) 与液压缸装配实拍 | 丁腈橡胶、聚甲醛定位件、拉丝钢 | 后挡条和三颗固定螺钉整体移至局部 Y = −52.48 mm，避开送料底座。计入任务 20 最大 0.7 mm 偏置后，极端位置仍留 0.325 mm。 |
| 21 光学装配 | Edmund、Thorlabs、[瓦萨学院光学实验室](<https://pages.vassar.edu/ultrafast/>) | 光学平台、消光层、PTFE 支座 | 下蒙皮与 27 × 35 孔阵沿 X 对中，消除芯板高度间隙，用四条封边补合外壁。 |
| 23 布线 | [NIST 线束任务板与工装](<https://www.nist.gov/system/files/documents/2023/12/06/Rules%202024%20%20Seperated%20Quadrants%20Edition.pdf#page=2>) | 尼龙、护套、弹性体 | 箱体底面落在 1.54 mm 台垫上。副线沿线夹中心布线，内孔由 1.78 增至 1.89 mm，给半径 1.815 mm 的线留空间。 |
| 26 载玻片 | Nikon 载台、[奥胡斯大学放片实拍](<https://health.au.dk/en/display/artikel/millions-to-aarhus-researchers>) | 磨砂面、氧化铝条、机身漆 | 盒角螺钉跟随槽距并配垫片，玻片下方增加两条低位消光挡片，避开支承台阶。 |
| 30 量规 | Carr Lane、MISUMI、[BREKA 计量室](<https://www.breka.it/metrology-traceability/>) | 油膜钢、铸件漆、灰色台面 | 台面、衬垫、减振橡胶与铸件底部依次贴合。在五道 T 形槽两端加低于工作面的防屑堵头。 |

## 再渲染复核

三档共检查 117 帧，每站核对同一布局的头部、左腕和右腕初始观察。各站跨档的种子、状态摘要、图像宽度 384 和每像素 4 次采样一致。第二轮首版 M.2 的孔壁被遮挡，三帧逐字节相同。增加接地带和加工底板后重新渲染，三个视角合计有 3,184 个像素至少一个 RGB 通道变化超过 4 个八位灰度级。量规站首版台垫与世界零平面重合，出现大面积黑底，将顶面恢复到 0.045 mm 并调整减振层后复渲，黑底消失。

最终版两次迭代中，每个工位至少一个视角出现可见差异。DIN 轨的第二轮差异只有 71 个像素超过上述阈值，腕部视角没有超过阈值的变化。该计数用于发现遮挡和渲染异常，不能据此判断真实度提升幅度。

## 12 号 DIN 导轨的局部复查

[控制柜实拍](<https://caas.phoenixcontact.com/caas/v1/stable/media/73424/full/b700?format=jpg>)可以辨认成排器件、两侧线槽和安装关系，不能据此量出螺钉间隙。为检查第一轮远景中难以分辨的端子排，保持 `base/12-ac-n00` 的原头相机、镜头、姿态及种子 6453600，用 Cycles 将全帧重渲到 1536 × 1152，每像素 4 次采样、2 线程。按图像左上角坐标从 (352, 552) 到 (1200, 1152) 截取同一块 848 × 600 区域，不插值。工具只在复位后调用头相机，不下发动作。两次放大观察的本体状态摘要相同。全帧有 785 个像素超过上述差异阈值，其中 777 个位于截取区域。

| 第一轮 | 修正后 |
|---|---|
| [![端子排与未加工的导轨腹板](din-r1.png)](din-r1.png) | [![端子井与导轨冲压槽印](din-final.png)](din-final.png) |

放大图能看到端子排与继电器之间露出的腰形槽印，螺钉仍受井口遮挡。进一步检查六个螺钉井的建模剖面，发现原底座半径 1.86 mm，井孔半径 1.64 mm，径向重叠 0.22 mm。原井套底面和底座还分别高出盲孔底面 0.19 与 0.285 mm。第二轮把二者落在同一底面，底座改为半径 1.57 mm，顶面与半径 1.585 mm 的螺钉面相接。按 32 边井孔的内切半径保守计算，最小径向余量为 0.0471 mm。脚本读取实际建模尺寸并检查接触面高度和间隙。这些是静态外观件的几何检查，不代表制造公差或旋紧力矩。

```sh
bash milli python -m tools.inspect_din_reference runs/din-detail
bash milli python -m tools.realism runs/din-survey --capture --profiles reference --cells 12 --width 384 --samples 4 --threads 2
```

## 可复查的负例

```sh
bash milli python -m tools.check_industrial_reference runs/industrial-check.json
bash milli python engine/throughhole/drill_face.py
```

[逐步结果](industrial-negative.json)记录了 13 个代表任务、每个两个随机装夹布局、三个档位的 78 次运行，共 54,000 个 MuJoCo 积分步。种子 17 保持初始命令，种子 29 给第一关节依次加 0.001、−0.001、0 rad。每条运行有三个 200 Hz 控制周期。三个档位在每个布局的关节状态、速度、控制量、接触对、接触距离、奖励及已有积分摘要一致，全部按时结束，未触发严格成功或故障。每档记录相同，结果文件只保留一份。最小接触距离约 −0.000231 mm，统计范围是控制周期末的接触，未对周期内部的极值作保证。

ICSP 扫孔时发现直接缩放原三角网会翻面。孔径 1.10 mm 时有 30 个三角形翻转。现在预留固定外圈并以局部环带衔接动态内壁，0.10、0.75、0.89、0.95、1.03、1.10、1.39 mm 七个测试点均通过六孔半径、朝向与板材净面积检查。极小孔径只用于几何压力测试。原始 0.95 mm 使用原面片。`--build` 可从仓库中的原网格重新生成连接表。

这些短时本体感知试验检查档位是否误改动力学及是否误报成功。它们没有运行 RGB 策略，也不测完整插入、卡滞、磨损、力曲线或真实任务成功率。腕相机在初始姿态可能只拍到夹爪，局部细节在低分辨率图中也可能被遮住。实机标定和完整轨迹仍需要独立验证。
