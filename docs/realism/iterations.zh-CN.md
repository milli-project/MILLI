# 75 个工位的两轮实景对照

本轮在 `ec73614` 的工位定义上进行。资料库有 346 条记录、314 个不同链接。每个工位至少一项环境或操作实拍。部分器材只有同系列、近似结构或手部操作局部可参考。先按照片、图纸核对部件身份、配合方式与遮挡，再用第一轮机载图复核材质、形状和装配细节，第二轮保留有效改动并重做有问题的部件。未从未标定的照片反推载荷和间隙。

| 范围 | 工位数 | 三档图像 | 各站参考、模型差异、力学试验与局限 |
|---|---:|---:|---|
| 工业 | 15 | 135 | [13 个装配工位](industrial.zh-CN.md)、[M3 孔阵](m3.zh-CN.md)、[FFC 翻盖锁](ffc.zh-CN.md) |
| 日常 | 30 | 270 | [29 种日用品](everyday.zh-CN.md)、[键帽与稳定器](keycap.zh-CN.md) |
| 科研 | 30 | 90 | [29 台仪器](scientific.zh-CN.md)、[数字秤和砝码](scale.zh-CN.md) |

## 如何看图

[全库校验记录](verification.json)逐站列出重置摘要、每帧 SHA-256、渲染线程数、逐视角变化、机械轨迹摘要和科研原生闭环结果。完成下方命令后打开 `review.html`，可筛选工位、切换三组对照、同步放大、查看实拍出处与适用范围。可离线浏览渲染结果。外部资料仅存原链接，需联网打开。

- 工业与日常使用 AC-One 头部、左腕、右腕，384 × 288，每像素 4 次采样。工业每站只取一个注册用例，日常种子为 4。覆盖 75 个工位，不代表全部 93 项任务、所有容差或随机布局都已运行。
- 科研仪器使用对应机器人的头部标定、种子 0，640 × 480，每像素 3 次采样。这里的基线为原有 Studio Cycles，三档均从同一姿态生成。S05 单独导出检查图，正式闭环仍使用轮廓仪。S25、S28 缺少可选 CAD 转换件，三档都使用同一套替代表示。S30 适配 64 段轴承几何。详见[科研兼容性记录](scientific.zh-CN.md)。
- `realistic`、`reference-r1`、`reference` 分别为基线、第一轮、最终候选。工业与日常两轮使用 `visual-v3-reference-r1` 和 `visual-v3-reference`。科研使用 `science-reference-v1/v2`，S26 使用 `s26-print-v1/v4`。保持现有默认视觉档和评分逻辑。改动主要在可见几何、装配关系、灯光和表面。未将加工纹、饰面和壳缝写成新的碰撞凸起。
- 每一对图在同站至少有一个相机的某个 RGB 通道变化超过 5。计数用于发现未生效、遮挡或错图。视角被挡、低采样噪声、去噪和小于一像素的结构都会影响差值。渲染使用 2–4 个 CPU 线程，三档的分辨率、采样数、姿态摘要和注册相机一致。科研投影复核最大偏差为 0.000068 像素以内，只验证模拟相机。

## 复查引起的修改

1. M.2 的初版修改完全被挡住。对照接地带与装配底板后，复渲的头部和腕部画面出现差异。量规站的桌垫和世界零平面重合，修正后消除了大片黑底。
2. DIN 导轨六个螺钉座在视觉几何中越过井壁，重做底座并校验落底和间隙。测厚规手柄原有凸条会与新凹槽相交，按原有位置改为九道连续槽。下方两组均为真实 Cycles 输出。DIN 使用原相机高分辨率截取，测厚规使用独立检查镜头。
3. 四个笔记本工位的 CAD 平面渲染出三角形高光。保留模型的法线分裂角后复渲了 12 个视角。木箱两站在初始姿态下，钥匙中心均不在三个相机的视锥内，保留了原有遮挡条件。
4. 数字秤的首次砝码修改用错了金属材质，拾取前识别失败。恢复黄铜但改变顶冠轮廓时，最大落点误差为 0.20660 mm。保留原顶冠并改进肩颈后为 0.03530 mm。原版 0.04486 mm。同一原控制器、种子 0 和五个放置点，未调整识别阈值。三次结果不构成统计优势。

| 第一轮 | 第二轮 |
|---|---|
| ![DIN 端子排](din-r1.png) | ![DIN 端子与螺钉座修正](din-final.png) |
| ![测厚规贴条](s13-grip-v1.png) | ![测厚规一体握槽](s13-grip-v2.png) |

## 物理验证的适用范围

全库三档共 225 次短程探针。对同一初态，在关节空间保持、给首个关节 0.0003 rad 指令偏移、再回到原目标。工业与日常 20 Hz，科研 50 Hz。三个档位的本体观测、关节位置和速度、控制、接触对、距离、奖励、终止与采样力记录一致。各站未见求解器警告、非有限值、故障或误判成功。重置与三个控制周期末的最大采样穿透为 0.01461 mm，出现在 S03。69 站在这些时刻测到正法向力。未测到力的工位不据此判断配合或夹持正确。周期内部瞬态峰值可能更高。

专项试验另列工业 78 次装夹与运动负例、日常 116 次静置或侧推、科研 642 条载荷轨迹及 40 条滚轮预紧补验。另有首批四站的专门试验。历史固定中心轴版 S04 在微小载荷下，31.25 与 15.625 µs 步长的归一化差仍达 28.71%。加大到 1.5 倍预紧力后，两种步长都能复现一次脱离及恢复接触。S18 同一细步长对的差异为 6.93%。当前 S04 已改用[三点滚轮支承](scientific-rollers.zh-CN.md)，请使用新模型对应的重测结果。

## 科研闭环与回放

种子 0 的 30 个科研工位均由原工程控制器完成整段操作，严格判据、网格校验及各自的测量上限均通过。累计 39,057 个 50 Hz 控制步，1,562,280 个 2 kHz 物理步，模拟时间 781.14 秒。共核验 202 次采集，其中 S05 使用 8 张轮廓仪数据，其余 29 站使用 MuJoCo 原生画面。逐例的 `controller` 字段记录读数、单位、上限和状态摘要。控制器还使用公开仪器读数和本体观测。

另在 [S26](scale.zh-CN.md) 单独验证了 Cycles 闭环和离线逐像素回放。全库的 495 张初态图不能替代 Cycles 策略评测。工业和日常尚未按全部任务跑完闭环。各领域均缺同一设备、同一视角、带测量不确定度的实物验证集，暂不提供真实性总分。

## 复现

在带有 MuJoCo 和 Cycles 的项目根目录下使用新输出目录。全库初态采集与原生闭环分开执行。需要原生闭环结果时执行循环并传入 `--controllers`。只复查图片和配对物理探针时，可跳过循环并去掉该选项。现有截图不会自动随代码更新，重新建模后应重新采集受影响工位。

```bash
unset MILLI_VISUAL_PROFILE MILLI_VISUAL_SEED
d="$PWD/runs/realism-review"
mkdir -p "$d"
for domain in industrial everyday; do
  bash milli python -m tools.realism "$d/$domain" --domain "$domain" --capture \
    --profiles realistic reference-r1 reference --width 384 --samples 4
done
bash milli python -m tools.scientific_survey "$d" --profiles realistic reference-r1 reference --samples 3
bash milli python -m tools.realism_physics "$d/physics"
for i in {1..30}; do
  id=$(printf 'S%02d' "$i")
  bash milli python -m examples.scientific "$id" --seed 0 --cycles 0 --out "$d/controllers/$id"
done
bash milli python -m tools.realism_review "$d" --controllers --archive
bash milli python -m unittest tools.test_realism tools.test_fastener_appearance tools.test_keycap_realism \
  tools.test_ffc_realism tools.test_unified tools.test_scientific_recording tools.test_scientific_port \
  tools.test_living_reference tools.test_scientific_reference
bash milli verify --engine
```

`review.zip` 包含浏览页、各档原图与元数据、两组补拍、短程机械记录和闭环摘要。原始闭环轨迹与离线回放包留在实验目录。对照页没有运行第三方网页脚本。跨系统字体、渲染器、线程以及可选资产差异可能造成像素变化，校验值对应本轮归档。
