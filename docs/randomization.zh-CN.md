# 环境随机化和渲染接口

[回归结果和复跑命令](randomization-regression.zh-CN.md) · [可编辑场景入门](scenes.zh-CN.md)

`RandomizationManager` 在每次重置时生成一次方案。一个回合内，所有相机、按需读取的图像和后续帧共用同一套参数。没有传入配置、设置 `enabled: false` 或关闭所有通道时，仿真沿用原流程，包括原生任务原本就有的随机采样。

## 从一个模板开始

在仓库根目录运行。Windows 使用以下命令，Linux 和 macOS 将 `.\milli.cmd` 换成 `bash milli`。输出使用新路径，避免覆盖已有实验。

```powershell
.\milli.cmd python -m tools.scene scenes/industrial/bearing.json --randomization configs/randomization/default.yaml --seed 42 --save runs/bearing-42.json --export runs/bearing-42.xml --record-randomization runs/bearing-42-plan.json
.\milli.cmd python -m tools.scene runs/bearing-42.json --view
```

- [可编辑场景示例](../configs/randomization/default.yaml)控制摆放、光源、背景、桌面材质和可选干扰物。
- [紧配合示例](../configs/randomization/precision.yaml)将扰动限制到 ±0.1 毫米、±0.1°。适合 `slide`、`gauge` 等公差小的模板。遇到碰撞可缩小范围或只移动指定零件。
- [原生任务示例](../configs/randomization/native.yaml)使用原生布局采样和评分。加上 `--rgb` 可以将首帧保存到新目录。

```powershell
.\milli.cmd python -m tools.scene scenes/industrial/bearing.json --task bearing-seat --steps 1 --randomization configs/randomization/native.yaml --seed 17 --rgb runs/bearing-rgb --record-randomization runs/bearing-native-plan.json
```

## 可编辑场景

```python
from milli_sim import Scene, RandomizationManager

s = Scene.load("scenes/industrial/bearing.json")
manager = RandomizationManager(
    seed=42,
    layout={"targets": ["bearing"], "position_range": 0.005, "rotation_range": 5},
    lighting={"types": ["area", "spot"], "count": [2, 4]},
    background={"type": "room", "categories": ["factory", "laboratory"]},
    materials={"targets": ["table"], "presets": True},
    distractors={"assets": ["bearing"], "count": 1,
                 "bounds": [[0.28, -0.2, 0.06], [0.52, 0.2, 0.06]]},
)
record = s.randomize(manager)
print(record["seed"], record["attempt"], s.renderer_diagnostics)
s.step(10)
extra = s.add("bearing", position=(0.6, -0.2, 0.09))
s.remove(extra)
s.save("runs/edited.json")

# 读取已实现的摆放和视觉参数，无需重新抽样
restored = Scene.load("runs/edited.json")
restored.compile()
restored.randomize(manager, seed=43)
restored.clear_randomization()
```

每次 `randomize` 从未扰动的实例出发，初始化新的仿真状态。成功后重新获取 `model`、`data` 和数值 ID。连续使用同一种子不会累积位移或重复堆叠干扰物。手动增删保留在后续重置的基础布局中，自动干扰物按回合重新生成。回合内手动增删继续按名称转移已有的关节、控制量和仿真时间。

`save` 保存可编辑布局、基础实例和采样参数，读取时从初始状态开始。需要保留当前速度或积分器状态时，应另存仿真检查点。`export_mjcf` 一并导出灯光、背景和纹理资源。裸 MJCF 沿用原有导出限制，Python 外力回调和判分器仍由 MILLI 运行。

## 原生任务

```python
from pathlib import Path
from milli_sim import open_task
from engine.randomization import save_record

out = Path("runs/native-plan.json").resolve()
with open_task(task_id="binder", robot="ac", observation="rgb_proprio",
               randomization="configs/randomization/native.yaml") as task:
    obs, info = task.reset(seed=17)
    print(task.randomization["native"])
    save_record(out, task.randomization)
```

`milli_sim.environment`、`open_task` 和未编辑模板的 `scene.open_task` 接受相同的 `randomization` 参数，可以是管理器、字典、JSON 或 YAML 路径。也可以用 `True` 开启默认布局、光源和背景，或用 `False` 关闭。进入原生会话后工作目录会改变，先解析输出路径。沿用每个进程一个活动会话的用法。

工业、生活和科学任务继续使用各自的几何约束、重试、初姿、控制器和计分流程。通过 `layout.seed` 固定原生物理布局，再改变根种子即可单独测试视觉变化。登记用例始终使用登记的物理种子。传入与登记值冲突的 `layout.seed` 会报错。原生任务拒绝自由摆放参数和新增干扰物，编辑过的布局也不能冒充登记用例。请在可编辑场景里进行这类实验。

采样记录只交给评测侧。记录包含实际布局种子、原生 `manifest`（若有）、外观和各通道种子。策略观测和动作格式不变。`proprio` 路径不为视觉随机化额外启动 RGB 工作进程。科学任务的机器人相机使用 MuJoCo 实时预览，启用 `cycles` 的仪器成像使用 Blender。S05 专用物理探测器保留原有测量方式。

## 配置和复现

各通道可以写布尔值或字典，省略表示关闭该通道。默认根种子来自系统随机源，调用时提供的 `seed` 优先于配置中的根种子。每个通道的 `seed` 可独立覆盖派生值。布局默认沿用根种子，其他通道由固定编号和根种子派生。也可写 `RandomizationManager(layout_seed=17, lighting_seed=7, background=True)`。

| 通道 | 参数 | 说明 |
| --- | --- | --- |
| `lighting` | `count`、`types`、`position_min`、`position_max`、`target` | 1 至 8 盏灯。支持 `area`、`point`、`spot`、`sun`，位置和目标以米计 |
| `lighting` | `temperature`、`color`、`intensity`、`size`、`ambient`、`exposure` | 色温单位 K，RGB 和环境强度取 0 至 1，灯尺寸以米计，曝光以档计。强度为适配器相对值 |
| `layout` | `targets`、`exclude`、`position_range`、`rotation_range` | 实例名称。默认仅移动具有自由关节的物品，保护机器人与工装。标量仅扰动 XY，也可传 XYZ 三分量。绕世界 Z 轴旋转，单位度 |
| `layout` | `camera`、`reach_center` 和 `reach_radius`、`settle_steps` 和 `settle_tolerance` | 可选相机视锥和遮挡检测、实例原点的球形可达范围、独立副本试步及漂移上限 |
| `distractors` | `assets` 或 `categories`、`count`、`fixed`、`rotation_range` | 从 MJCF 目录选取真实物体。需要时按工位高度设置放置区 |
| `layout`、`distractors` | `bounds`、`min_distance`、`collision_check` | 实例原点的最小和最大 XYZ、原点间距、实体几何检查。长度单位为米 |
| `background` | `type`、`categories`、`colors`、`files` | 房间 `room`、纯色 `color`、图片 `image`、环境贴图 `hdri`。房间可选 `home`、`office`、`factory`、`laboratory` |
| `materials` | `targets`、`presets`、`colors`、`roughness`、`metallic`、`textures` | 选择实例名、`table` 或 `*`。桌面支持成套材质，也可以直接指定纹理，仅改外观 |

可变标量如光源数和色温可以传固定值或 `[下限, 上限]`。资源路径相对于仓库根目录。预设见 [灯光](../assets/lights/)、[背景](../assets/backgrounds/)、[HDRI](../assets/hdri/)、[材质](../assets/materials/)和[纹理](../assets/textures/)。使用已有图像和贴图，无需另行下载。

编辑器默认拒绝新增或加深的跨实例穿透。原有接触只允许 1 微米的数值误差。默认最多尝试 32 次，可用 `max_attempts` 修改。摆放和干扰物分别抽样、联合校验，失败时一起重试，视觉参数保持不变。全部失败时给出原因，保留原模型和仿真时间。可达球只做几何筛选。需要精确逆解时可传入 `scene.randomize(manager, validator=check_ik)`，回调接收已编译的候选场景，返回真假值。

## 房间与桌面

在 [原生任务配置](../configs/randomization/native.yaml) 或 [编辑器配置](../configs/randomization/default.yaml) 里可以单独限制房间和桌面候选集。下面的例子固定房间种子，重置时换根种子仍可改变桌面材质和任务布局。

```yaml
randomization:
  layout: true
  background:
    type: room
    categories: [home, office]
    seed: 42
  materials:
    targets: [table]
    presets: [honey_oak, walnut, white_quartz]
```

房间采样器生成四面墙、地板、天花板、门窗、灯具和家具。客厅有沙发和落地灯，办公室有书架和电脑，实验室有试剂架和示波器，工厂有工具墙和货架。每次采样也会改变窗户方向、家具细节或配色。房间和桌面独立抽样，同一类房间可以搭配多种桌面。房间只参与成像，不进入碰撞和任务判分。发光窗、灯具和反射会影响画面亮度，即使保持随机光源参数不变。

房间的尺寸和配色见 [背景目录](../assets/backgrounds/catalog.json)，家具组合见 [房间生成器](../engine/randomization/rooms.py)。`visual.background.room_version: 1` 表示完整房间，`props` 保存实际抽到的每个部件。位置和尺寸以米计，旋转以 XYZ 欧拉角表示，单位为度。默认工作台面为 Z=0，渲染器按照任务坐标系对齐。未带此字段的历史记录仍使用原来的背景装饰逻辑。用当前代码重新采样旧配置会得到新版房间，精确回放旧外观应使用已保存的视觉记录。

`materials.presets: true` 从 [材质目录](../assets/materials/presets.json) 的全部预设中抽取，也可以用列表限定候选项。预设只匹配 `table`，可通过 `colors`、`roughness`、`metallic` 分别覆盖默认值。显式指定 `textures` 时沿用原纹理逻辑，包括 `textures: false`。关闭预设后仍可单独随机颜色和粗糙度。材质不改变摩擦系数或工作台高度。

| 类型 | 预设 |
| --- | --- |
| 木材 | 蜂蜜色橡木 `honey_oak`、桦木胶合板 `birch_plywood`、胡桃木 `walnut` |
| 石材 | 白石英石 `white_quartz`、水磨石 `terrazzo`、板岩 `slate` |
| 皮革和织物 | 干邑色皮革 `cognac_leather`、牛仔布 `denim` |
| 金属 | 拉丝钢 `brushed_steel`、石墨色金属 `graphite_metal` |

## 新增渲染器

实现 [Renderer 协议](../engine/rendering/interface.py)，在渲染场景装配完成后、第一帧前调用一次 `scene.configure_renderer(adapter)`。也可直接消费 `record["visual"]`。接口接收已解析参数，省略的通道保留原样。返回的字符串列表用来报告未匹配的材质或后端近似。

```python
from engine.rendering import Renderer

class Adapter(Renderer):
    def __init__(self, backend):
        self.backend = backend

    def set_lighting(self, cfg):
        return self.backend.lights(cfg["lights"], cfg["ambient"], cfg["exposure"])

    def set_background(self, cfg):
        return self.backend.background(cfg)

    def set_materials(self, rows):
        return self.backend.materials(rows)
```

Blender 子进程通过临时文件 `MILLI_RANDOMIZATION_FILE` 读取视觉参数，关闭时恢复环境。仅传递视觉部分，不包含控制数据和评分。完整房间模式下，工作进程在构建场景时跳过原有背景布置，保留任务工作台、操作对象和设备。Blender 支持面光源、HDRI 环境照明、法线和粗糙度贴图以及程序化材质。向下的工作相机可能只看到台面。

MuJoCo 编辑器使用静态皮肤绘制背景，保持原有碰撞几何和关节。OpenGL 以带旋转的盒体近似复杂部件，用颜色纹理和标量粗糙度近似材质。面光源近似为宽角聚光灯，点光源采用无阴影全向照明，曝光转为光强增益，HDRI 转为天空盒。科学任务的实时预览支持桌面纹理，无法上传时报告并回退到颜色，图片背景和 HDRI 也简化为颜色。不同渲染器共享参数，成像结果可能不同。EXR 文件还需要本地 OpenCV 支持相应编解码器。
