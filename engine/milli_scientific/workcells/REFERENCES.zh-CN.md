# 数据来源与使用边界

[30 项任务索引](../../../docs/scientific/cells.zh-CN.md)列出对应实物与主资料。首批四项的材料记录保留在下方。扩展工位的源模型与许可另见 [NIST 试件及 Open-Pull 试样](expanded/SOURCES.md)。其余部件按来源表的尺寸与工程假设建模。项目配套资料为每项列出来源页、同类开源件、适用范围和独立设计内容。

## 首批四项的材料记录

在本次 NAS 内部交付中，sources 放在工作目录，与代码仓库并列。sources/geometry 保留的是较早的零件测量记录，S11.json 记录的是无机械臂的单件试验。整机验收请看当前运行产生的 episode.json、接触及表面报告和重放检查。开源件按各自许可保留准确信息。厂商资料仅作为外形及型号依据，不应从整机工程提取后对外分发。

## S01 · Edmund Optics #56-658

- [产品资料](https://www.edmundoptics.com/p/6-position-filter-wheel-assembly-for-1quot-diameter-filters/13628)、[56658 编号图](https://www.edmundoptics.co.uk/document/download/485759)及[原厂 STEP](https://www.edmundoptics.co.uk/document/download/384209)。原图为参考尺寸，图中声明不得据此制造。未见开放硬件授权。STEP 的 SHA-256 为 `d4590553c984ff40c02f5cd465a05299d4c5e1afa59f4543cc51e47590b44d3b`。
- S01/meshes 的 00 至 11 为按旋转轴对齐的十二个源部件。模型补全六片玻璃、标号和刻线。六孔通光口径 23 mm，编号图标 Ø101.49 mm，右上孔按 STEP 相对转轴的两倍半径为 101.486 mm。六孔以各自坐标保留，拟合孔群分布圆直径约 101.6 mm，中心相对转轴有约 0.066 mm 的公共横向偏移。二维外缘代理最大近似误差 0.084 mm。柱塞球半径 1.9812 mm 由端部球面拟合，槽唇参与接触。弹簧特性、摩擦、滤片折射和镀膜色为模型参数。压圈背后不可达小缝没有独立判据。
- [Thorlabs PM100D 使用手册 17654-D02 第 12 页](https://media.thorlabs.com/globalassets/items/p/pm/pm1/pm100d/17654-d02.pdf#page=12)与 [S120C 厂商数据表镜像第 3 页](https://azimp.ru/upload/pdf-static/Thorlabs/Photodiode%20Power%20Sensors/S120C-SpecSheet.pdf#page=3)。程序重建面板、探头和接口。仪表 HOLD 示值只用于说明型号和工况，未求解光功率。DB9 在本任务中预先连接，插拔不计分。

## S05 · openUC2 双镜

原件、授权和改动见 [S05/NOTICE.md](S05/NOTICE.md)。[斜置镜架](https://github.com/openUC2/UC2-GIT/tree/master/CAD/ASSEMBLY_CUBE_Mirror_Kinematic_45)与[七叶光阑](https://github.com/openUC2/UC2-GIT/tree/master/CAD/ASSEMBLY_CUBE_Aperture_Circular)各自使用四种原始 STL，重复装配。代理接触、光学首交、夹持行程和可见表面分开记录。

## S11 · 三丰 2046A 外形参考

- [三丰 2046A 产品变更通知第 2 页](https://www.mitutoyo.co.jp/public/cms-assets/FAQ/R452_%E3%83%80%E3%82%A4%E3%83%A4%E3%83%AB%E3%82%B2%E3%83%BC%E3%82%B8%E3%83%A2%E3%83%87%E3%83%AB%E3%83%81%E3%82%A7%E3%83%B3%E3%82%B8%E3%81%AE%E3%81%94%E6%A1%88%E5%86%85.pdf#page=2)。以外形图重建表壳、耳板和套筒。表圈直径 57 mm、表身 52 mm、套筒名义直径 8 mm、测杆 4.8 mm、球头 3 mm。分度值 0.01 mm，每转 1 mm，测力上限 1.4 N。该文件没有提供内部传动 CAD。
- 重新绘制标盘与小指针。为 PiPER 加装顶端提钮和导向进给工装。量块为仿真专用 35 × 12 × 10 mm，另有 11 mm 的负例。进给与竖直落座自由，横向和偏摆由导轨限制。静力预载、阻尼和表针传动为等效模型。分度值不是整机精度声明。

## S26 · Hubbard 与 Pearce 开源天平

- Benjamin R. Hubbard 和 Joshua M. Pearce，[原文](https://doi.org/10.3390/instruments4030018)、[OSF 仓库](https://osf.io/me9a8/)、[FreeCAD v1](https://osf.io/download/hdk53/?version=1)、[STL v1](https://osf.io/download/vxrb9/?version=1)。按 [GPL-3.0](S26/assets/GPL-3.0.txt) 保留原件及派生硬件。S26/assets 收录 FCStd、原始归档和四个打印件。底壳、上盖、称盘采用原始网格，防尘盖在测量时取下。
- [TAL220 平行梁尺寸页](https://cdn.sparkfun.com/datasheets/Sensors/ForceFlex/TAL220M4M5Update.pdf#page=1)为选型依据。梁为 80 × 12.7 × 12.7 mm，两对固定孔的中心间距均为 15 mm。为消除与打印支脚的 1 mm 装配干涉，上移盘及其随动五金 1 mm。双孔轮廓、应变区和布线为视觉近似。载荷响应采用竖向与两轴倾角的等效弹性模型。
- [Sartorius 偏载检查示意](https://www.sartorius.com/resource/blob/580748/7019104350a4de6f324df00b7500a706/balance-test-report-white-paper-en-sartorius-pdf-data.pdf#page=3)。本任务约定中央及四个角位，另制带抓取颈部的 100 g 试块。图上五点不代表法定校准工序。MILLI 的抓持、偏移、姿态、等待时长和支撑阈值均为仿真判据。

## 机器人和布景

机械臂、相机、安装和许可证沿用 [MILLI 原有本体](../../milli_robots/ASSETS.zh-CN.md)。三十个场景由 studio 的几何、程序材质与灯光生成。墙面记录、书册、资产编号、合格签、温湿度值和贴纸均属虚拟道具。它们没有实际校准或认证效力。打包场景中的字体来源另见交付包字体许可。
