# 同机检查 75 个代表场景的物理模型

从项目根目录执行。每次采集用新目录，默认按 `tools.realism.catalog()` 的代表任务和默认机械臂重置。工业 15 站取注册种子，日常 30 站取 4，科研 30 站取 0。前两类 20 Hz，科研 50 Hz，统一 `reference`、关节指令和本体观测。标准重置含工位自己的静置流程，之后不推进、不拍照。可在首条采集命令末尾加 `--cells 01 binder S08` 缩小范围。

```bash
root=$(mktemp -d)
bash milli python -m tools.physics_fingerprint capture "$root/first.json"
bash milli python -m tools.physics_fingerprint verify "$root/first.json" \
  --save "$root/second.json" --out "$root/comparison.json"
bash milli python -m tools.physics_fingerprint compare "$root/first.json" "$root/second.json"
PHYSICS_FINGERPRINT_ROOT="$root" bash milli python -m unittest discover \
  -s tools -p test_physics_fingerprint.py
```

`verify` 从当前工位表重建原选择，`compare` 只读两份采集。两份记录一致返回 0，有差异返回 1，格式错误、未知工位或输出已存在返回 2。最后一条命令中的环境变量只在全量复核时设置。文件格式为 `milli.physics-fingerprint/1`，与原 episode 分开，不为旧记录补写推断值。

## 怎样解读差异

| 路径 | 含义 |
|---|---|
| `mujoco`、`present`、`case.*` | 运行库版本、工位集合、领域、任务键、种子、机械臂和频率 |
| `mechanics.option.*` | 直接列出求解选项的前后值，含 `tolerance`、`ls_tolerance`、`ccd_tolerance`、迭代数、积分器和开关 |
| `mechanics` 下其他组 | 刚体与关节运动学、质量和惯性、阻尼、传动与驱动限幅、约束、腱、接触求解参数及形状。几何含所引用的网格、凸包和高度场 |
| `observations.*` | 相机与传感器、其余几何、指垫检查和光束遮挡所用几何分组及包围半径 |
| `integration.state.*` | 重置后的积分字段，含速度、热启动、控制、外力、约束激活状态 |
| `physical_reset_sha256` | 沿用 `tools.realism_state.reset_identity` 的位姿、相机和接触等共同重置证据 |

数组逐字段记录类型、形状和规范化小端内容的 SHA-256，合并浮点正负零，不做数值舍入。显式接触对、绕腱和流体作用几何即使碰撞掩码全零也保留。颜色、材质、灯光、名字、临时路径和未引用的网格不参与。分组变化可影响[指垫筛选](../../engine/milli_living/collision.py)或[光路读数](../../engine/milli_scientific/workcells/expanded/rail.py)，所以独立报告。

## 两次复算与单变量对照

同机 MuJoCo 3.16.0 两个独立进程各重置 75 站，差异为 0。两份完整 JSON 文件的 SHA-256 均为 `c35bb101fa50c04feabb4c291f613d61216903c6c85200a88a6a290ad7042080`。其中 61 站有约束组记录，11 站有腱。结果限于所选任务、种子和机械臂。

S08 在静置完成后只把 `m.opt.tolerance` 从 `1e-10` 改为 `1e-15`，不重算初态。旧 `physics_id`、积分状态原始字节和共同重置证据均不变。新检查只报 `S08 mechanics.option.tolerance 1e-10 -> 1e-15`，恢复原值后差异清零。[回归测试](../../tools/test_physics_fingerprint.py)直接复现实验。[另一项 S08 试验](scientific-scope-drive.zh-CN.md)从初始化开始改变容差，初态和读数都可能变化。

本检查定位已编译的 MuJoCo 参数和初态差异。它不覆盖外部控制、评分代码、全部图像处理或重置后的参数修改，遇到外部 MuJoCo 插件会拒绝采集。一致性不能证明实物标定正确或不同平台轨迹逐位相同。
