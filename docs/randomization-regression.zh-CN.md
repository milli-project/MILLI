# 环境随机化回归记录

在 Windows x64 下使用 Python 3.10、MuJoCo 3.16.0 和独立的 Blender 4.5.3 渲染进程测试。原版对照来自单独解包的 `ec73614`，使用相同依赖、原生库、动作与种子。

## 整屋替换与桌面材质更新

这次更新复测了下列范围。后面的初版记录对应更早的代码，更新后没有重跑全部固定评测用例。

| 项目 | 结果 | 检查内容 |
| --- | --- | --- |
| 随机化、场景集成和渲染 | 46 项通过，56 个子测试通过 | 四类房间、十种材质、独立种子、导出重载与真实成像。两条预览警告均为 OpenGL 用有方向的盒体近似曲面 |
| 可编辑布局 | 45/45 通过 | 重复采样、保存重载、仿真步进和清除随机化 |
| 原生任务 | 63/63 短轨迹一致 | 同一份代码开启与关闭 `native.yaml`，使用种子 17 对照初始本体观测、两次保持动作、奖励和终局报告 |
| 遥控器任务 | 4 个种子、12 张 Cycles 原图 | 种子 4、7、11、53，每组使用头部、桌面近景和全景相机。与更新前同种子记录比对，任务清单、光源采样和前两个机位相同。分辨率 960 × 720，每像素 16 次采样 |
| 运行环境 | 通过 | `verify --engine` 校验 1,364 份文件，`smoke` 通过 RJ45 保持动作和 HDF5 采集检查 |

使用已安装 RGB 支持的开发环境在仓库根目录运行以下命令，可复测采样、成像和短轨迹。

```powershell
.\milli.cmd python -m pytest -q tools/test_randomization.py tools/test_randomization_layout.py tools/test_randomization_renderer.py tools/test_randomization_preview.py tools/test_randomization_blender.py tools/test_surface_presets.py tools/test_randomized_rooms.py tools/test_scene_integration.py tools/test_room_workers.py
.\milli.cmd python -m tools.check_randomization --group all
```

## 初版验证范围

| 项目 | 结果 | 检查内容 |
| --- | --- | --- |
| 随机化专项 | 26 项通过，32 个子测试通过 | 分通道种子、约束拒绝、失败回滚、物体增删、保存和导出、原生任务、渲染器 |
| MJCF 资产及模板 | 210 个资产、45 个模板通过 | 单独加载、步进、多实例、移除、保留关节控制量和时间、MJCF 导出重载 |
| 布局复现 | 45/45 通过 | 同一模板和种子重复采样、保存重载、恢复基础实例。43 个改变摆放，`wire` 和 `zipper` 没有默认可移动的自由物体 |
| 原生仿真对照 | 63/63 一致 | AC-One，种子 17。原版、重构后默认模式和开启 `native.yaml` 的本体观测模式对照初始观测、两次保持动作后的观测指纹、奖励和终局报告摘要 |
| 任务与机器人 | 435/435 通过 | 模板打开、原生重置、单步、终局判分。对 45 个 AC-One 参考装配额外核对相机局部位姿、视场、关节、驱动器及求解参数 |
| 控制接口 | 1,740/1,740 通过 | 13 款机器人，435 个组合各测 `joint`、`pose_base`、`delta_base`、`delta_tool`。另通过全部 13 款本体的接触和夹爪探针 |
| 科学工位安装 | 180/180 通过 | 30 个工位与 6 款本体，以种子 11、29 正序和逆序各运行一遍，共 720 次启动。核对布局、动作及状态摘要、网格和可见性 |
| 固定用例 | 916/934 通过 | 其余 18 个在原版上以同一种子复现相同的异常类型和错误信息 |
| 仓库与运行时 | 通过 | 1,359 个文件的校验，948 项登记、934 项可运行，物理步进与采集冒烟测试 |

图像测试使用真实渲染。工业 `rj45`、`usb-c` 和生活 `remote` 的默认首帧与显式关闭随机化时的首帧逐像素一致，开启随机化后均发生变化。S01 的 MuJoCo 头部、腕部图像可以复现，另验证过一次 Cycles 640×480 成像。渲染专项覆盖四类光源、背景、纹理和物理隔离。没有对所有任务逐帧比对 RGB。

上游更新了 AC-One 腕部相机，15 份工装仍使用旧外壳和相机位姿。本次将它们与当前机器人模型同步，增加左右腕支架的可视和碰撞几何，共 4 个几何体。RJ45 参考模板中的 4 件物体按当前原生种子 17 重新对齐。几何数值 ID 可能变化，读取时应使用名称。原生任务的采样器、初姿检查和判分阈值保持不变。

## 自动化测试和科学工位实测

扩展 pytest 套件完整复跑得到 449 项通过、1 项失败、2 项跳过，另有 7,360 个子测试通过。较早一次并发采集日志检查只读到一条记录，单独重跑及扩展套件复跑均通过。保留原测试和并发度。

随后用 `workcells.session.Session` 和 `workcells.policy.control` 运行种子 0 的完整操作，为 S08、S13 至 S20 和 S23 生成仿真测量轨迹。在带测量数据的复测中，`test_physical_scoring.py` 的 10 项测试和 10 个子测试通过，其中 1 项原先缺数据跳过。合并去重后为 **450 项通过、1 项失败、1 项跳过**。剩余的 XPolicyLab 转换测试依赖 `MILLI_XPL_DEMOS` 指定的外部验收示教数据，本机未提供。

S17 首次以固定安装运行时，机构穿透约 0.429 毫米，触发 `assembly_penetration`。用原版重新执行同一套 676 步控制，测量数组逐项一致。为验证评分器对合格轨迹及扰动副本的判断，保留种子 0 和默认控制策略，另外运行了一次 `spatial=True` 的 S17。该次通过任务、网格与可见性检查，机构穿透约 0.00593 毫米。实测复判使用此次记录，另外 9 个工位使用原固定安装记录。未替换固定安装的失败结果。

## 原版也会失败的检查

| 工位 | 用例 | 失败阶段 |
| --- | --- | --- |
| USB-C | `usb_c/common/10/l5` | 初始姿态不可用 |
| USB-A | `usb_a/common/{00,01,02,03,09,11}/l5`、`usb_a/common/01/piper` | 找不到满足机械和可见性约束的初姿 |
| USB-A | `usb_a/common/{03,04,11}/ac` | 没有可接受的预抓取姿态 |
| ICSP | `icsp/extended/00/piper`、`icsp/extended/{02,04,06}/{l5,panda}` | 找不到可见且无碰撞的初姿 |
| S09 | `test_s09_loaded_sector_sweep` | 滚轮经过扇形拼缝时，原版和当前代码都测到约 76.10 微米的穿透，超过 50 微米上限 |

固定用例和 S09 的失败仍会使相应命令返回非零状态。没有更换种子、排除失败样本、放松测试或关闭多点碰撞检测。保持动作验证的是仿真和接口一致性，不能当作任务求解成功率。

## 复跑

以下命令在仓库根目录执行。首次运行科学工位检查时使用新的输出目录。Windows 使用 `.\milli.cmd python`，Linux 和 macOS 可改用 `bash milli python`。

```powershell
.\milli.cmd verify --engine
.\milli.cmd smoke
.\milli.cmd python -m tools.check_randomization
.\milli.cmd python -m tools.check_scene_assets -v
.\milli.cmd python -m tools.check_robot_assets --check
.\milli.cmd python -m tools.check_scene_tasks --group pairs --workers 2
.\milli.cmd python -m tools.check_scene_tasks --group cases --workers 4
.\milli.cmd python -m tools.check_robot_interface --all --commands joint pose_base delta_base delta_tool
.\milli.cmd python -m tools.check_scientific_layouts --out runs/scientific-regression --jobs 2
.\milli.cmd python -m pytest tools diagnostics/test_everyday_outcomes.py milli_lerobot/test_bridge.py scorecard/test_score.py engine/milli_scientific/workcells/expanded/test_physical_scoring.py -q --tb=short -rs
```

若已有实测记录，在测试前设置 `SCIENTIFIC_REGRESSION_ROOT` 指向包含 `S08/measure.npz` 等文件的目录。以下代码可以在新的输出目录生成对应的合格轨迹。直接使用 Python 时将仓库根目录及其 `engine`、`runner`、`link` 目录加入 `PYTHONPATH`。

```python
from pathlib import Path
from engine.milli_scientific.workcells.session import Session
from engine.milli_scientific.workcells.policy import control

for key in "S08 S13 S14 S15 S16 S17 S18 S19 S20 S23".split():
    with Session(key, Path("runs/seed0") / key, seed=0, spatial=(key == "S17")) as session:
        control(session)
        result = session.finish()
        print(key, result["success"])
```

[环境随机化使用方法](randomization.zh-CN.md) · [原有场景重构的历史回归](scene-regression.zh-CN.md)
