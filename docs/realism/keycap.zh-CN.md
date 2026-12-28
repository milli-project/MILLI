# 键帽装配的实物对照与台架试验

`life/keycap` 仍使用原有平底键盘、自由关节、目标采样和判分。设置 `MILLI_VISUAL_PROFILE=reference` 只更换外观。四脚支承会抬高轴心 2.5 mm，单独在无机械臂台架上对照，不进入正式成绩。

## 从实物到渲染

- 根据 MIMKB-83 的[实物照片](https://github.com/mimnix/mimkb-83/blob/b3caa0b2120fb7ba820a438e0f6c3706ac9c9b9f/assets/Keyboard.jpg)和[装轴照片](https://github.com/mimnix/mimkb-83/blob/b3caa0b2120fb7ba820a438e0f6c3706ac9c9b9f/assets/Plate_w_switches.jpg)，采用珊瑚色 3D 打印外壳、深色字母区和黄色点缀。照片无色卡，颜色和 0.2 mm 打印层纹均为外观估计。
- 核对[上下壳四个 STL](https://github.com/mimnix/mimkb-83/tree/b3caa0b2120fb7ba820a438e0f6c3706ac9c9b9f/model/body/STL)与[仓库记录的 SHA-256](../../engine/milli_living/keycap_assets/sources.md)。以上壳局部高度 3.9 mm 的横截面为主，平移 (3.391, 9.4875) mm 对齐键盘中心。按轮廓重建阶梯拼缝、后肩、空格键等三枚大键下的六个稳定器开口，以及相对中心右移约 4.99 mm 的底壳接缝。
- 第一轮发现后肩与面板投影重叠，修正后用多边形检测验证面板互不相交、拼缝与开孔避开轴座。近景复查发现 ISO 回车键显示为两键，合并为一个封闭的 L 形键帽，收紧内圆角。测试控制轮廓相对原两段碰撞体的偏差。
- 原作使用 Outemu 轴和 Cherry 高度键帽。本场景保留 MX 十字轴、DSA 键帽、14 mm 面板标高和后沿碰撞体。大键开口与拼缝仅在渲染中可见。该版本没有验证实物插拔力或色差。

## 场景复测

AC-One、种子 4、800 × 600、Cycles 每像素 12 次采样。头部与双腕相机的 `realistic` 三张图与初始对照逐一哈希相同。切换到 `visual-v2-reference` 后，重置的非图像状态 SHA-256 仍为 `6f89f3c599566d877f9981369d5aa13b20e6d051c18715ac133f802341c4995c`。两次保持关节目标的步进也得到相同的广义位置与评测报告。该检查未覆盖视觉闭环策略。

## 四脚支承台架

[零件表](https://github.com/mimnix/mimkb-83/tree/b3caa0b2120fb7ba820a438e0f6c3706ac9c9b9f)给出四枚直径 8 mm、高 2.5 mm 的橡胶脚。台架 `Keycap(seed, feet=True)` 将脚心设在 (±145, ±58) mm，位置为假设。接触圆柱与渲染共用尺寸和局部坐标。总质量、惯量和摩擦参数沿用平底对照，未拟合橡胶的压缩或防滑特性。

种子 13，从轴心沿键盘横向偏置 0、±0.5、±1、±2、+4 mm 后对键帽加载至 0.9 N，再卸载。两种支承均仅中心样本就位，16 次均回弹，均未误计为任务成功。平底中心行程 4.013 mm，偏置 +1 mm 时行程仍有 4.011 mm，但卸载后键帽倾斜 23.93°，说明只看行程会漏判装歪。

种子 4、13、21，先静置 100 ms，再经键盘质心沿初始局部 X 轴侧推 100 ms，卸载观察 200 ms。每个仿真步记录倾角、底面最高点离桌高度和法向合力大于 0.00001 N 的支承体数量。下表为 2 kHz、每次 601 个采样点的结果，峰值取三个种子的最大值。平底只有一个支承体。

| 支承与推力 | 最终滑移 mm | 峰值倾角 ° | 峰值离桌 mm | 最少承载支承体数 |
|---|---:|---:|---:|---:|
| 四脚 3 N | <0.001 | <0.000002 | 0 | 4 |
| 平底 5.5 N | 3.491–3.573 | 0.00894 | 0.03729 | 0 |
| 四脚 5.5 N | 3.487 | 0.000040 | 0.02436 | 0 |

四脚在 5.5 N 下每次均有 138 个采样点无有效桌面支承。升至 4 和 8 kHz 后，最大离桌高度降至 0.02028 和 0.00807 mm，仍会间歇卸载，8 kHz 的滑移范围为 3.511–3.684 mm。结果对时间步敏感，暂不能据此认定实物会跳动或四脚更稳定。

## 复现

每次试验使用新的报告文件名和图像目录。

```sh
bash milli python -m unittest -v tools.test_keycap_realism
bash milli python tools/check_keycap.py
bash milli python tools/check_keycap.py --compare-supports runs/keycap-support.json
bash milli python tools/visual_survey.py runs/keycap-images --cells keycap --profiles realistic reference --seed 4 --width 800 --samples 12 --threads 5
```
