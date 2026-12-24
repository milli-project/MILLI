# S05 双反射镜及双光阑

内部研究场景，2026-12-19。硬件几何由 openUC2 斜置运动镜架与可变光阑 v3 改编。原团队、版权、许可及免责声明见 [UC2-LICENSE.md](UC2-LICENSE.md) 和[上游许可](https://github.com/openUC2/UC2-GIT/blob/master/License.md)。改编硬件和相应设计文档保留 CERN OHL v1.2。上游打印件与安装说明、原件 SHA-256 和测量数据随 NAS 交付件的 sources 留存。

## 装配依据

- [45° 镜架](https://github.com/openUC2/UC2-GIT/tree/master/CAD/ASSEMBLY_CUBE_Mirror_Kinematic_45)的底板、立架、镜托与调节套均使用分件 v3。四个原件按安装轴线摆正。未混入旧版一体底座、圆镜转换件或 Cube 外罩。底板 49.8 × 49.8 mm，立架后表面距基准 16.4012 mm。底座固定螺钉采用 M3×8，适配 9 mm 可用盲孔，三颗调节螺钉按安装步骤取 M3×18。
- 面镜 30 × 30 mm。玻璃加反射层 1.50 mm，背胶 0.25 mm。三球腔按截面拟合，用直径 4.90 mm 的有效球面。预载采用工作点附近的线性近似。打印材料的压入、脱磁和翻转不在本模型内。
- [圆光阑](https://github.com/openUC2/UC2-GIT/tree/master/CAD/ASSEMBLY_CUBE_Aperture_Circular)保留 Guide、Lid、Wheel、Leaf 的 v3 原始打印件。见 [iris_fit.py](../iris_fit.py) 和 [fit.json](iris/fit.json)。按销轴、长槽和叠片装配，七叶锁在 3 mm 通光孔。叠片按已安装状态拟合，本任务不让手爪改变孔径，也未求解薄片柔性。
- [mirrors.py](../mirrors.py) 将单座装配到两处，由 Panda 夹持 A、B 两座的俯仰和偏航套。基准端也在检查范围。整机中的丝杆均由接触带动，导程为设定值 0.50 mm/转。独立辅助执行器只操作两块采样翻靶。单座源文件保留初期检具定义，正式装配以 Python 构造结果为准。
- 反射点和法线按三维姿态求得。沿出射方向，近、远孔距第二镜面名义上为 86 和 300 mm。中心线逐段求首个交点，另验镜面余量、有限束径通孔余量和末端接收。采样屏在翻入位置成像，反馈为两张灰度图。散射、光谱、衍射、相干性、镀膜效率不在求解范围。
