# 01　8P8C 插头里的八根芯线

从装配姿态看，原版可动插头在护套口几乎只能分辨一束线。检查几何发现，线间距从触片处的 1.02 mm 缩到入口处的 0.357 mm，圆截面直径仍为 0.762 mm。相邻中心间距比直径小 0.405 mm。裸线端原有绝缘直径是 0.96 mm，两端表达也不一致。

[trueCABLE 的非穿透式排线图解](https://www.truecable.com/blogs/cable-academy/how-to-terminating-a-cat6-6a-standard-load-bar-unshielded-rj45-connector)展示了去护套、散开四对导线、按色序分线、伸入排线件和压接的过程。[Fluke Networks 的布线说明](https://www.flukenetworks.com/knowledge-base/cableiq/residential-cabling-specification)强调接近端接处才解绞。这些资料用于约束分组、次序和结构。厂商的排线件、线规和接触尺寸不直接套用到当前单排插头。

## 重建与检查

- 以运动插头局部坐标建立四组绞线，在护套内逐渐减小扭转，进入前端后分到原有八片触点。绿色线对从蓝色线对下方绕出，外侧导线先展开。双色线上的条带使用同一张网格，不额外叠加涂层几何。
- 沿用当前线缆尾端直径 0.96 mm 和铜芯直径 0.412 mm。铜芯截面与绝缘层共用一圈顶点。每根线的两片压接齿由触片下缘伸入绝缘层。绞距、齿形和路径长度属于建模选择。
- 试制时，若同组两根线同时横移，虽然同一横截面上看起来分开，实际斜向间距仍会小于直径。调整外侧线的展开时刻后，逐对计算整段空间间距。在 28 个组合中，绝缘表面间隙保守下界最小为 **54.04 µm**。护套内的线束外半径上界为 2.620 mm，现有外护套半径为 2.925 mm。
- 间距下界由两段所有端点间的最小平方距离减去各自段长平方的四分之一得到。对平方下界取非负平方根，再扣去两根半径。计算中将一段两端的顶点环全部包在相应中心线段的胶囊体内。结果只对生成的折线和网格有效。

模型只改动 `reference` 的可动插头，复用原机载相机和物理刚体。机柜旁已插好的静态线缆仍按原图形表达。外部接触由原碰撞壳和弹片控制，内部芯线随插头整体移动。当前未测量绞距、压接电阻或疲劳寿命，未建模护套内导体的独立滑移。透明材料仍是近似的实体外壳，不能据此推算真实折射或电气性能。

```bash
bash milli python -m unittest tools.test_rj45_termination
bash milli python -m tools.check_rj45_termination runs/wires.json
# 可选的两次左腕 Cycles 采集，均使用注册布局和同一姿态
bash milli python -m tools.check_rj45_termination runs/wires-optical.json --wrist runs/wires-optical
```
