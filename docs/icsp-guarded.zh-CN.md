# 六针排针装配实验

在 AC-One 工位上，机械臂从料架夹取 2×3 排针，插入 UNO Rev3e 板，松爪并撤离。实验把**触壁后能否纠偏、插入时是否过载、撤离时有没有带起零件**分开检查。使用 MILLI 原有的机械臂、板上元件、夹持和六针穿板判据。实验编号 `icsp-guarded-1`，单独报告，不并入正式榜单。

## 同一次插入的两个视角

下图使用 [AC-One 关节轨迹](media/icsp-guarded/trace.npz) 和 [逐步审计结果](media/icsp-guarded/report.json)。两张图都是第 2824 个控制周期的 Cycles 渲染。左图的针尖被夹爪和底座遮挡，右图是独立的离线复查机位。本实验的控制程序只接收标称装配坐标、末端运动学反馈和夹具合力。

| 机器人左腕 | 夹具侧面近景 |
| --- | --- |
| ![左腕相机在第一次保护动作时的视野](media/icsp-guarded/left_wrist-contact.png) | ![相同物理状态下针尖刚进入孔口](media/icsp-guarded/macro-contact.png) |

按该帧左腕外参和内参投影，固定相机后将排针座中心从标称位置沿板的 X 轴平移 60 µm，在 1024×768 图像上仅移动约 **0.25 像素**。这是理想针孔投影的差值，尚未计入遮挡和镜头误差。板底是否穿透还需独立核验。

板上六孔的中心来自 [EAGLE 布局](../engine/experiments/tht/board.json)。改孔径时同时重建正反面三角网格、孔壁和焊盘内圈，保留走线和其他钻孔。孔壁与碰撞几何均用 64 边形。夹具近景采用固定外参的理想针孔相机，36 mm 参考画幅、120 mm 焦距。没有隐藏夹具、移动排针或合成照片。光照、金属微表面和镜头仍是仿真假设。

## 对照设计

[NIST 插装对照实验](https://tsapps.nist.gov/publication/get_pdf.cfm?pub_id=922206#page=2)让两个系统经历相同的平面定位误差。这里把这一方法用于六根方针同时对孔。只平移目标板及其工装，料架、工件初始世界坐标和控制器标称坐标不变。误差单位为微米，方向取 PCB 局部坐标轴，每轴范围 ±250 µm。可另用 `--yaw-deg` 在夹爪指令上叠加 ±2° 以内的偏航，当前控制器只纠正平移。首轮触碰前不向控制器传入实际板位、针号或工件真值。控制器已知固定工位和料架位置，不能据此推断视觉定位能力。

每根方针宽 0.635 mm，节距 2.54 mm。针尾长 2.54 mm，末段 0.38 mm 的半宽从 0.3175 mm 收到 0.145 mm。审计分别计算板上焊盘面和板下表面的四个截面角点，取所有孔壁的最小有符号净空。下表是居中、直立、一次只改变一个自由度时的几何极限。混合误差需重新计算。

| 变体 | 成孔直径 mm | 单轴位移 µm | 对角线位移 µm | 绕排针中心偏航 |
| --- | ---: | ---: | ---: | ---: |
| `limit` | 0.91 | 8.07 | 5.99 | 0.124° |
| `tight` | 0.93 | 21.55 | 15.99 | 0.332° |
| `nominal` | 0.95 | 35.03 | 25.99 | 0.541° |
| `roomy` | 1.01 | 75.00 | 55.99 | 1.167° |

- **控制**。每 1 ms 采样一次夹具上所有接触的三维合力，包含摩擦，转换至标称板坐标并量化到 1 mN。反力模长达到 0.025 N 即回撤。若横向信号至少 0.005 N，且还有预算，则在脱离孔口后沿横向反力方向平移 43 µm 再试，最多两次。没有直接读孔心误差，也不按针号指定方向。一个角点的反力可能接近对角线，需要第二次修正。
- **审计**。默认每 25 µs 记录六针法向载荷，独立计算瞬时总峰值、分针峰值、法向冲量和达到 0.8 N 的累计时长。相反方向的力在合力里可能抵消。0.8 N 是原生任务的评测门槛，未经损伤试验标定。
- **撤离**。松爪指令为 8.2 mm，先用 1.10 s 提至 10 mm，再加速离开。此前直接快速抬升会使指尖横漂、带起排针或撞到相邻芯片 ZU4。除原生评分外，实验还要求连续搬运、完成撤离、慢提开始后工件回升小于 12 µm。最终 0.2 s 验证六针全部穿过、支撑、稳定、松手与干涉。
- **缺陷**。`missing` 去掉第 4 根针及对应质量，`bent` 将第 4 根针尾预偏 0.20 mm。缺针控制在居中位置可以落座，其余五针穿过，仍会因不完整而失败。弯针按预制刚体处理，未模拟弹塑性、焊接、电气连通或断裂。

## 实测结果

以下是固定工位的确定性物理回归。每行一次完整尝试或保护停机。相同动作重复回放用于检测复现误差，不能当作独立样本统计成功率。

| 0.95 mm 孔的板偏移 (µm) | 物理步长 | 纠偏次数 | 针载荷峰值 | 法向冲量 | 结果 |
| --- | ---: | ---: | ---: | ---: | --- |
| (0, 0) | 25 µs | 0 | 0 N | 0 mN·s | 通过 |
| (60, 0)，禁止重试 | 25 µs | 0 | 0.663 N | 11.71 mN·s | 触壁退回 |
| (60, 0)，允许重试 | 25 µs | 2 | 0.663 N | 15.79 mN·s | 通过 |
| (60, 0)，允许重试 | 12.5 µs | 2 | 0.659 N | 15.74 mN·s | 通过 |
| (35, 35) | 25 µs | 1 | 0.365 N | 8.90 mN·s | 通过 |

60 µm 这对试验在分叉前的 124,960 个物理步针载荷完全相同。第 5 根针于 2.823600 s 最先接触，固定该时刻横向位置和姿态，按倒角与孔壁平面求交预测触深 352.796 µm，仿真为 352.807 µm。两者共用几何参数，这项对照只检查几何与接触时序的一致性。控制器到 2.824 s 才发起保护。两次纠偏后，六根针均露出板底 0.905 mm，最小壁面净空 16.50 µm，未检测到退爪回带。

| 第 4545 步，第二次修正后 | 第 8765 步，撤离后 |
| --- | --- |
| ![排针回撤后在孔口上方调整](media/icsp-guarded/macro-correct.png) | ![松开并撤离的工件](media/icsp-guarded/macro-verify.png) |

下面是同一第 8765 步的板底视图。中央两排各三根带倒角的方针是目标件，左侧属于板上已有的器件。可用[上方与腕部帧记录](media/icsp-guarded/frames.json)及[板底帧记录](media/icsp-guarded/underside.json)中的相机矩阵、姿态和 PNG 摘要核对。

![装配后的背面，六针均穿过 PCB](media/icsp-guarded/underside-verify.png)

### 插入速度对照

把板偏移固定为 (35, 35) µm，每对只改变探测结束后的插入和落座时间。常速分别为 530、200 ms，慢速为 1060、400 ms。表中为六针法向力和的峰值，0 表示未检测到针与孔壁的接触载荷，夹爪和底座仍有受力。

| 成孔直径 | 每次最多纠偏 | 常速 | 慢速 |
| --- | ---: | --- | --- |
| 0.93 mm | 2 | 2.483 N，停机 | 0.377 N，通过 |
| 0.95 mm | 2 | 0.365 N，通过 | 0.365 N，通过 |
| 1.01 mm | 0 | 1.238 N，停机 | 0 N，通过 |

1.01 mm 孔在初探时留有间隙，到较深位置才因跟踪误差碰壁。0.95 mm 下两次试验的峰值都来自减速前的探测阶段。不同孔径行的重试预算有差异，只比较行内两种速度。[配对记录](media/icsp-guarded/pairs.json)包含纠偏对照、紧孔与宽孔的指令分叉点、载荷、事件和轨迹摘要。

## 复现

从仓库根目录执行。物理实验可用 `bash install.sh --physics-only` 安装，Cycles 画面需完整的 `bash install.sh`。请为每次运行指定尚未创建的输出目录。

```bash
bash milli python tools/icsp_study.py verify docs/media/icsp-guarded
bash milli python tools/icsp_study.py run runs/icsp-stop --offset-um 60 0 --retries 0
bash milli python tools/icsp_study.py run runs/icsp-retry --offset-um 60 0 --retries 2
bash milli python tools/icsp_study.py compare runs/icsp-stop runs/icsp-retry
bash milli python tools/icsp_study.py verify runs/icsp-retry
bash milli python tools/icsp_study.py run runs/icsp-finer --offset-um 60 0 --step-us 12.5
bash milli python tools/icsp_study.py run runs/icsp-missing --variant missing --offset-um 0 0
bash milli python tools/icsp_study.py render runs/icsp-retry runs/icsp-images \
  --shots left_wrist-contact macro-contact macro-correct macro-verify
bash milli python tools/icsp_study.py render runs/icsp-retry runs/icsp-under \
  --width 960 --samples 18 --threads 4 --shots underside-verify
for duration in 1 2; do
  bash milli python tools/icsp_study.py run "runs/icsp-tight-$duration" \
    --offset-um 35 35 --variant tight --retries 2 --feed-scale "$duration"
done
bash milli python tools/icsp_study.py compare runs/icsp-tight-1 runs/icsp-tight-2
```

`verify` 从初态只重放关节指令，对比全部控制周期的位姿与合力、物理步针载荷和重新计算的判据。精确复放要求相同的模型和数值环境。仓库附带的样例在 macOS arm64、MuJoCo 3.16.0 上采集。`compare` 只接受一个变量变化的配对记录，还会检查指令分叉前的姿态、合力和针载荷。

`trace.npz` 内的 `time_s`、`phase`、`qpos`、`ctrl` 和 `reaction_N` 含第 0 行初态。第 i 行指令驱动第 i−1 至第 i 个控制周期之间的状态转换。`pin_N` 每行是一次物理步的六针法向载荷，时间间隔取报告的 `audit.dt`。仅回放进程向独立模型写入记录姿态来生成图像。`contact` 取控制器首次触发保护的帧，其他阶段取该阶段最后一帧，缺失阶段会报错。
