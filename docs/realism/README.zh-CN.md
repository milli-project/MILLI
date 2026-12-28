# MILLI 实景对照与建模复核

基线为 `ec73614`。工业 15 个工位覆盖 33 个任务，日常 30 个场景覆盖 30 个任务，Scientific 30 个工位使用独立的工程判据。按 75 个场景跟踪证据，不将 93 个任务混合计分。

[当前交付版使用说明](release.zh-CN.md)包含离线浏览、复现命令、专题索引和未完成项。

## 初版全库结果

[两轮建模与复现命令](iterations.zh-CN.md)覆盖 75 个工位，共 495 帧同初态 Cycles 对照。按领域查看[工业装配](industrial.zh-CN.md)、[日常精细操作](everyday.zh-CN.md)、[科研仪器](scientific.zh-CN.md)的实拍链接、两轮改动和物理验证。各站[逐帧校验值与机械记录摘要](verification.json)可离线检查。

## 方法

1. 从场景定义和 Scientific 任务表生成清单，保留每条外部证据的来源、类型与适用边界。区分产品示意、现场照片、操作视频、尺寸图和力学测量。缺资料时保留空项。未授权再发布的素材只存链接。
2. 第一批在 M3 与键帽上验证流程。先复现旧位置漏画、支脚重叠和错误压装，再改模型。先固定几何和支承，再调整光照或材料。对现有画面、仿真状态、接触和判分分别做对照。
3. 检查 RJ45 初始化与 S26 渲染兼容性，再扩展到排线、轴承、仪器和其余工位。涉及接触、传感延迟或判分口径变化的实验单独标记版本。
4. 每轮输出参考、具体假设、改动、逐例结果和剩余误差。只在条件相同的组内比较，记录失败样本。没有实际运行就不计为通过。

## 保留与退回

- M3 先用种子 0–9 复现，保留 10–29 作第一轮复核。使用真实支脚变换，分别计算孔盖中心落入、圆面相交和多余留白。修复后均须为零。几何验证独立于像素可见性。
- 键帽用固定载荷探针对比居中和 1 mm 偏移，检查卸载后的帽高、倾角、回弹和接触。新增偏移单独报告。无手探针不得计为完整任务成功。
- 纯视觉候选用相同重置、固定动作和机载标定复查非图像观测与机械结果。几何错误、穿透、错误成功或隐藏状态泄漏阻止候选升级。闭环策略重新运行，不能沿用旧视觉成绩。
- 只有带标定的同机实拍才用于逐像素误差；同类产品照只约束部件结构。记录尺寸、内外参、曝光、载荷曲线、拍摄批次和不确定度。按实物或批次留出验证数据。
- 连续两轮改进未超过重复测量误差，或缺少关键实测量时，冻结该参数并转向下一个可检验问题。保留旧版和残差，已用于诊断的样本下一轮列入开发集。仿真一致性不代表真机验证。

## 首批结果存档

下表均为机载相机生成的 Cycles 原图，每像素 12 次采样。数字秤为 640 × 480，其余为 800 × 600。点击工位名查看实物出处、对照方式和未决问题。[原图校验值与分项结果](results.json)供复查。实物资料没有与模拟相机严格配准，不能从图像差值计算真实度得分。

| 工位与本轮发现 | 基线 realistic | 实验版 reference |
| --- | --- | --- |
| [M3 紧固](m3.zh-CN.md)　30 个随机布局，56 个多余留白、39 个孔盖相交和 3 个承载柱越过钢板边缘的问题均已修正。 | ![M3 基线](../media/realism/m3-realistic.png) | ![M3 新版](../media/realism/m3-reference.png) |
| [键帽压装](keycap.zh-CN.md)　重建壳体拼缝、稳定器开口和 ISO 回车键。四脚支承在侧推下间歇卸载，保留在独立台架。 | ![键盘基线](../media/realism/keycap-realistic.png) | ![键盘新版](../media/realism/keycap-reference.png) |
| [S26 数字秤](scale.zh-CN.md)　两版均通过五点放置。新版两次采集与离线回放的 RGB 逐像素相同。 | ![秤基线](../media/realism/s26-realistic.png) | ![秤新版](../media/realism/s26-reference.png) |
| [排线翻盖锁](ffc.zh-CN.md)　夹持开盖后的左腕图。18 次独立台架试验中，少插时仍可能 12 针全部受力。 | ![FFC 基线](../media/realism/ffc-realistic.png) | ![FFC 新版](../media/realism/ffc-reference.png) |

未设置环境变量时沿用原有视觉与评分方式。首批结果使用早期 `visual-v2-reference` 和 `s26-print-v2`。当前 `MILLI_VISUAL_PROFILE=reference` 使用全库第二轮候选，版本和复查方法见[全库实验记录](iterations.zh-CN.md)。

## 全库证据覆盖

[工业](industrial.json)、[日常](everyday.json)和[科研仪器](scientific.json)分别登记来源、类别、用途与限制。另从 Scientific 原有清单合并 95 条记录。来源类型按工位去重计数，同一工位可有多类资料。当前共 346 条记录、314 个不同链接。206 个不同链接来自本轮联网检索。部分视频只核对了页面说明，保留原库资料的登记状态。照片可能来自同类产品或其他代次。环境实拍包含可见装配区域、夹持工具与周边部件的操作局部和视频帧，现在每个工位均有此类资料。

| 范围 | 工位 | 环境照片 | 实物细节 | 操作视频 | 图文操作 | 图纸或 CAD | 规格 | 测量数据 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 工业 | 15 | 15 | 4 | 5 | 7 | 4 | 7 | 0 |
| 日常 | 30 | 30 | 17 | 9 | 13 | 23 | 15 | 1 |
| 科研仪器 | 30 | 30 | 8 | 16 | 8 | 1 | 8 | 1 |
| 合计 | 75 | 75 | 29 | 30 | 28 | 28 | 30 | 2 |

全库初态检查包含 45 个工业和日常工位的 AC-One 头部、左右腕部相机，Cycles 384 × 288、每像素 4 次采样。工业使用注册用例种子，日常使用种子 4。30 个 Scientific 工位使用各自的机器人、种子 0 和 MuJoCo 原生头部相机，640 × 480。总计 165 帧。该检查用于排查缺图、视角、遮挡和几何问题。每个工业工位只取一个代表用例。

## 复现与下一轮

从装好 RGB 支持的项目根目录运行。第一条只建索引，第二条采集缺失初态，第三条离线复查。打开输出目录中的 `index.html`，可按资料类型筛选、切换相机、同步比较指定档位，点击图像可局部放大。机器可读清单在 `index.json`。

```bash
unset MILLI_VISUAL_SEED
bash milli python -m tools.realism runs/sources --catalog-only
bash milli python -m tools.realism runs/overview --capture
bash milli python -m tools.realism runs/overview
bash milli python -m tools.realism runs/pair --capture --cells 04 keycap --profiles realistic reference --width 800 --samples 12 --threads 5
bash milli python -m tools.build_visual_review runs/pair runs/pair/compare.html
bash milli python -m unittest tools.test_realism tools.test_fastener_appearance tools.test_keycap_realism tools.test_ffc_realism tools.test_unified tools.test_scientific_recording tools.test_scientific_port
bash milli verify --engine
```

重复采集时会校验已有文件。种子、档位、图像预算、相机、非图像重置状态或 PNG 校验值不符会报错，错误工位保留在清单中。换模型或改预算时使用新目录。`04` 在这里使用注册用例，重现随机布局种子 6 请用 [M3 专项命令](m3.zh-CN.md)。通用清单中 Scientific 只采集原生画面，全库 Cycles 对照使用[独立采集命令](iterations.zh-CN.md)。

初态巡检时，RJ45 和 USB-A 在独立距离复核阶段失败。复现时 MuJoCo 3.16 在较大查询距离下返回的两个远距离值分别小于包围球间距的下界。[复核代码](../../engine/workpose/geometry.py)只排除由几何下界证明更远的几何体对。保留所有可能更近、相交或无界的几何体对，继续独立检查原生扫描报告的最近对。01、02、03、09 均通过重置和一步保持回归，未修改碰撞体、间隙阈值或评分。

下一轮优先测排线的力与位移曲线、轴承挡圈的槽口和回弹。两者都需要把操作照片、截面图和实测力分开。对照时先验证错误插入与未完全入槽能否被识别，再对新种子运行策略。缺乏力曲线和同机照片时只报告可检查的几何关系。
