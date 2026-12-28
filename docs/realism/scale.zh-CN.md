# S26 数字秤的实物对照与闭环复测

[Hubbard 与 Pearce 的原型论文](https://www.mdpi.com/2410-390X/4/3/18)提供了[实物图 7](https://mdpi-res.com/instruments/instruments-04-00018/article_deploy/html/images/instruments-04-00018-g007.png)。可对照黄色打印秤盘、壳体分层、螺钉与绿色显示窗。照片的光源、曝光和白平衡未知。设备结构还可参看 [TAL220 梁体图纸](https://cdn.sparkfun.com/datasheets/Sensors/ForceFlex/TAL220M4M5Update.pdf)。五个目标位置与判据沿用 MILLI 的工程任务。

## 两轮材料试验

1. 在 [Cycles 中按部件选择材质](../../engine/milli_scientific/workcells/studio/scale_finish.py)。将秤盘、外壳、底座、显示窗分开上色。打印层纹跟随部件局部坐标，凹凸节点不改变接触面。保留秤盘螺钉、数字段和读数来源。
2. 首轮秤盘高光偏白。第二轮调低镜面反射、加深上盖，并取消显示窗自发光。固定头部相机初态，取像素行 210–229、列 257–273 的中位 RGB，两轮分别为 (226, 192, 128) 和 (226, 181, 109)。这仅记录画面变动，无法证明已复现原型反射率。继续调整需要同机曝光记录与色卡。

保留原仪器读数模型，尚未标定显示延迟、负载滞后或温漂。论文的滤波与采集电子学不能直接移植到本项目。未安装原 Linux 字体的机器使用仓库内 DejaVu Sans Mono，跨平台排版或像素可能不同。

## 首批材料对照结果

- 固定控制对照在种子 0 重置 PiPER，读取一次头部图像后保持关节目标三步。两版相机内外参、非图像观测、指令和状态摘要一致。均未完成五点放置，符合该负例预期。
- 闭环对照使用原工程参考控制器。相同初态、50 Hz、2 kHz 物理、Cycles 4.5.3 LTS、640 × 480、每像素 12 次采样。两次各执行 1,117 个控制步，仿真时间 22.34 秒，第 0 与 1,017 步调用头部相机。控制器同时使用公开的仪器读数和本体状态。
- 两版均通过完整工程判据。见[五个落点与图像摘要](results.json)。最大落点误差分别为 0.04486 和 0.04445 mm，上限 0.75 mm。闭环控制的动作和状态轨迹会随画面而变，单个种子不足以判定精度改善。
- 新版记录包含 `s26-print-v2`。离线导出从记录恢复档位。回放器检查状态摘要和档位，校验脚本比较相机、时间、样本预算与像素。两帧最大通道差均为 0，内部投影误差最大约 0.0000672 像素。该数字只衡量仿真相机投影的一致性。

## 砝码几何与视觉定位

在同一个种子、控制器、采样和工程判据下继续试验。称量盘与底部接触面、砝码抓取平面和侧面纹路都保持原样。肩部与颈部的车削退刀槽是加工外观假设，最大径向深度为 0.024 mm。保留对旧版的离线渲染支持。

| 试验 | 结果 |
| --- | --- |
| 首版错误地给黄铜顶冠加上钢色 | 冠面颜色对比不足，原控制器在拾取前中止。作废，不纳入对照图。 |
| [v3](scale-v3.json) 恢复金属种类，重建肩部与顶冠截面 | 五点通过，最大落点误差 0.20660 mm。视觉定位依靠黄铜冠面边界，试验中改动其轮廓后误差增大。 |
| [v4](scale-v4.json) 保留原顶冠，改为加工砝码肩部与颈部 | 五点通过，最大误差 0.03530 mm。两个取像时刻离线回放像素完全相同。 |

![最终版机载视角](../media/realism/s26-v4.png)

当前 `reference` 写入 `s26-print-v4`。闭环只验证了种子 0。原始报告与本轮不同版本分列，不能从单次落点变化推断真实称重精度。

## 复现

在装有 Cycles 的项目根目录运行。每次使用新的输出目录。下例采用本轮的 macOS 路径，其他安装可通过 `MILLI_STUDIO_PYTHON` 指定带 bpy 的解释器。

```bash
d="$PWD/runs/scale-review"
mkdir "$d"
for profile in realistic reference; do
  MILLI_VISUAL_PROFILE="$profile" bash milli python -m examples.scientific S26 \
    --seed 0 --cycles 12 --out "$d/$profile"
done
baseline=$(find "$d/realistic" -type d -name 'S26-*')
candidate=$(find "$d/reference" -type d -name 'S26-*')
bash milli python -m engine.milli_scientific.workcells.frames "$candidate" "$d/replay" --stride 1
PYTHONPATH="$PWD/engine/milli_scientific/workcells" \
  "${MILLI_STUDIO_PYTHON:-$PWD/engine/optics/cpu/bin/python}" -m studio.observer \
  "$d/replay" "$d/replay-images" 12 --episode "$candidate"
bash milli python -m tools.check_scale_realism "$baseline" "$candidate" "$d/replay-images"
```
