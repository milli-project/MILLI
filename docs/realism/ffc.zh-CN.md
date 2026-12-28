# 12 位排线翻盖锁的接触与遮挡

[Hirose FH12-12S-0.5SH(55)](https://www.hirose.com/product/p/CL0586-0704-0-55)用于核对针位、0.5 mm 节距和下接点形式。结合 [iFixit 的翻盖操作近景](https://www.ifixit.com/Guide/Recognizing+%26+Disconnecting+Cable+Connectors/25629)和 [RasPad 3 装配照片](https://docs.sunfounder.com/projects/raspad3/en/latest/appendix/assemble_the_camera_module.html)检查夹持、排线弯曲和工具遮挡。这两组操作图的接头型号与任务有差异。台架使用原有 6.50 mm 宽、0.295 mm 厚的排线，未拟合实际接插件的力曲线或电阻。

## 从接触体生成簧片触点

旧版以长 0.162 mm 的圆柱近似触点。新版从 [MuJoCo 模型](../../engine/flexlock/fixture.py)导出每个簧片的局部朝向、半径和轴长，以[同一胶囊外形](../../engine/flexlock/appearance.py)建模。直段 0.058 mm、两端半径 0.137 mm，整体沿 Y 方向占 0.332 mm。触点随各自的弹簧体移动。这里只校正仿真中可见面与接触面的关系，真实冲压端子的截面仍待实测。

原 `missing` 变体删除第 5 个触点时，翻盖同列的塑料肋、壳体开窗和焊尾反光也一起消失。现在保留 12 处塑料结构和原有焊尾，只移去缺失的内部簧片及其触点。五盏工作灯以固定标称工位中心 (352, −2.5, 51) mm 为目标，不随随机布局瞄准工件。旧视觉档位保留原行为。

注册用例 `base/10-ac-n00` 种子 6453400，两档各取头部和双腕三帧，初态非图像摘要一致。另以种子 6 复核缺簧片构型，右腕成像后保持关节一步，轨迹摘要一致。摄像头无法可靠分辨端子内部接触，需要结合几何和载荷记录。展示的左腕图使用 `handoff` 起点，已执行双臂抓取及开盖前缀，未进行完整机器人装配评测。

## 六个对照条件

使用现有 [直线台架](../../engine/flexlock/stage.py)驱动夹具和开盖工具，每 0.3 ms 记录一次。分别以 20、10、5 微秒积分，共 18 次。按同一编号累计金属触点与排线导体间的法向力。下表统计撤离后最后固定观察阶段，在所有采样点均大于 0.005 N 的对应针位数。深度差以 2 mm 目标位置为基准取绝对值。表中为三个时间步的范围，保留三位小数。

| 条件 | 终态深度差 mm | 持续受力的对应针位 | 观察 |
| --- | ---: | ---: | --- |
| 标称 | 0.007 | 12 | 合盖且到位 |
| 少送入 0.42 mm | 0.394–0.395 | 12 | 接触齐全仍可未插到底 |
| 第 5 枚簧片缺失 | 0.007 | 11 | 外部位姿接近标称 |
| 反插 | 0.002 | 0 | 深度正常，导体朝向错误 |
| 不合盖并回抽 | 3.282–3.283 | 0 | 翻盖保持打开 |
| 闭盖送入 | 0.352–0.441 | 12 | 对步长敏感，未到位 |

[逐例数据](ffc-results.json)包含每个针位的最小法向力与翻盖角度。接触力无法直接证明电气导通。闭盖送入的深度差随时间步变化较大。尚缺实测的翻盖转矩、插拔力和保持力，因此沿用原有机器人评分，台架不计作机器人成功。

```bash
bash milli python -m tools.check_ffc_realism runs/ffc-probe.json --steps 20 10 5
bash milli python -m unittest tools.test_ffc_realism
bash milli python -m tools.realism runs/ffc-views --capture --cells 10 --profiles realistic reference --width 800 --samples 12 --threads 5
```
