<div align="center">

# MultiModal Dataset Generator

面向机器人抓取研究的 MuJoCo IK、物理交互与多模态数据生成工具。

![MuJoCo](https://img.shields.io/badge/MuJoCo-3.11-0A84FF)
![Python](https://img.shields.io/badge/Python-3.13-3776AB)
![Tests](https://img.shields.io/badge/Tests-29%20passed-2EA44F)
[![License](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE)

</div>

项目将机械臂、夹爪、目标物体、相机和数据标注放在同一个 MuJoCo 场景中。
结构完整的标准 URDF 可以导入并自动验证 IK；尺寸适合夹爪的刚性 STEP 物体
可以直接进入 CR5 抓取与数据采集流程。

CR5 与 TG9801 是当前完整抓取示例。其他机械臂可通过 URDF 导入并验证约束 IK，
但新夹爪仍需要配置关节配对、闭合方向和指垫位置。

## GUI

![数据集生成 GUI](work/mujoco-cr5-ik/docs/media/gui-overview.png)

GUI 集成了 URDF/STEP 导入、机器人查看、CR5 抓取预览、相机设置、采集字段选择、
输出目录配置和任务日志。嵌入式预览直接渲染 MuJoCo 场景，不是静态示意图。

## 模型导入与域随机化

机械臂导入器解析 URDF 关节树、mesh 路径、base 和 TCP，并根据自由度选择位置约束
或完整位姿约束。物体导入器解析 STEP 尺寸，估算夹持宽度并检查 TG9801 开口。

![六组光照、背景、地面、桌面和物体材质随机化对比](work/mujoco-cr5-ik/docs/media/domain-randomization/domain-randomization-grid.png)

每个采集回合可以独立随机物体位置与视觉域。视觉随机化包括主光源、补光、环境光、
天空背景、地面纹理、桌面颜色，以及物体颜色亮度、高光和光泽度。

上图固定机械臂、物体、相机和抓取时刻，只改变随机种子，因此可以直接观察视觉域差异。

随机化由 seed 控制，同一种子可复现。实际参数会写入每个回合的 `metadata.json`，
便于重建场景和分析不同视觉条件下的数据。

## 约束 IK

三种机械臂使用相同的 mocap target 与 constraint 求解流程。低自由度模型跟踪位置，
六轴和七轴模型跟踪完整位姿。点击动图可以查看原始录制。

<table>
  <tr>
    <th align="center">Dobot Magician<br><small>低自由度</small></th>
    <th align="center">Dobot CR5<br><small>6 轴</small></th>
    <th align="center">Franka Panda<br><small>7 轴</small></th>
  </tr>
  <tr>
    <td><a href="work/mujoco-cr5-ik/docs/media/ik-mujoco/magician/dobot_mujoco_constraint_ik.gif"><img src="work/mujoco-cr5-ik/docs/media/ik-mujoco/magician/dobot_mujoco_constraint_ik_readme.gif" alt="Dobot Magician MuJoCo 约束 IK" width="100%"></a></td>
    <td><a href="work/mujoco-cr5-ik/docs/media/ik-mujoco/cr5/cr5_mujoco_constraint_ik.gif"><img src="work/mujoco-cr5-ik/docs/media/ik-mujoco/cr5/cr5_mujoco_constraint_ik_readme.gif" alt="6 轴 CR5 MuJoCo 约束 IK" width="100%"></a></td>
    <td><a href="work/mujoco-cr5-ik/docs/media/ik-mujoco/panda/panda_mujoco_constraint_ik.gif"><img src="work/mujoco-cr5-ik/docs/media/ik-mujoco/panda/panda_mujoco_constraint_ik_readme.gif" alt="7 轴 Panda MuJoCo 约束 IK" width="100%"></a></td>
  </tr>
  <tr>
    <td align="center">中位误差 0.74 mm</td>
    <td align="center">中位误差 0.39 mm</td>
    <td align="center">中位误差 0.37 mm</td>
  </tr>
</table>

导入器会推断 base、TCP 和 base-to-TCP 关节链。生成 MJCF 后，验证程序移动目标
25 mm，并检查 Jacobian 秩、跟踪误差、关节速度和数值稳定性。

这些结果用于展示同一套约束 IK 对不同机械臂结构的复用能力，不代表与解析 IK、
Jacobian 迭代器或 MoveIt 的性能对比。

## 抓取

抓取流程为：`接近 → 下降 → 闭合 → 提升 → 搬运 → 放置 → 稳定 → 松开 → 撤离`。

### 纯物理模式

`physics` 模式不会把物体 weld 到 TCP。物体仅依靠指垫碰撞、执行器压力和摩擦保持。
双侧接触后，每侧夹指继续向内移动 2.5 mm，以减少闭合宽度误差造成的滑落。

<p align="center">
  <img src="work/mujoco-cr5-ik/docs/media/physics-tennis-stable/cr5_grasp_tennis.gif" alt="CR5 纯物理网球抓取" width="78%">
</p>

### 混合模式

`hybrid` 模式先要求双侧接触和有效 IK 位姿，再启用物体到 TCP 的 weld。它适合需要
稳定、可重复轨迹的数据生成，但不应当作为纯接触抓取结果。

<table>
  <tr>
    <th align="center">网球</th>
    <th align="center">可乐罐</th>
    <th align="center">魔方</th>
  </tr>
  <tr>
    <td><img src="work/mujoco-cr5-ik/docs/media/tennis/cr5_grasp_tennis.gif" alt="CR5 抓取网球" width="100%"></td>
    <td><img src="work/mujoco-cr5-ik/docs/media/coke/cr5_grasp_coke.gif" alt="CR5 抓取可乐罐" width="100%"></td>
    <td><img src="work/mujoco-cr5-ik/docs/media/rubik/cr5_grasp_rubik.gif" alt="CR5 抓取魔方" width="100%"></td>
  </tr>
</table>

两种模式都保留 target 到 TCP 的 weld，用于约束 IK 解算。这条约束控制机械臂，
不会直接绑定被抓取物体。

## 数据采集

![RGB、米制深度和实例分割同步采集](work/mujoco-cr5-ik/docs/media/dataset-capture-overview.png)

RGB、米制深度、实例分割和机器人状态来自同一个仿真时刻，并使用相同帧号。
每个相机保存内参、外参和目标 2D 包围框。

状态数据包含关节位置与速度、TCP 和物体位姿、IK 误差、执行器状态、双指接触力，
以及 HKVL-75 安装位置处的三轴力和三轴力矩。

仓库内附有两组可直接检查的数据：

| 目标 | 模式 | 随机种子 | 帧数 | 数据索引 |
| --- | --- | ---: | ---: | --- |
| 网球 | physics | 42 | 20 | [dataset.json](work/mujoco-cr5-ik/docs/sample-dataset/dataset.json) |
| 可乐罐 | physics | 123 | 20 | [dataset.json](work/mujoco-cr5-ik/docs/sample-dataset-coke/dataset.json) |

## 核心能力

| 模块 | 当前支持 |
| --- | --- |
| 机械臂 | URDF 关节树分析、base/TCP 推断、MJCF 转换、位置或完整位姿约束 IK |
| 抓取物体 | STEP 尺寸测量、抓取宽度估计、适配检查和工作空间随机化 |
| 夹爪与接触 | TG9801 双指控制、碰撞、摩擦、接触力、纯物理与混合抓取 |
| 视觉数据 | RGB、米制深度、实例分割和 2D 包围框 |
| 机器人状态 | 关节状态、TCP/物体位姿、IK 误差和执行器数据 |
| 力觉数据 | 双指接触力、腕部三轴力与三轴力矩 |
| 相机 | 四个预设视角、自定义 look-at、距离、方位角、俯仰角和 FOV |
| 域随机化 | 物体位置、光照、天空背景、地面/桌面颜色和物体材质 |

## 验证结果

纯物理抓取的成功条件包括双侧接触、提升至少 `0.12 m`、水平移动至少 `0.12 m`，
并完成放置。下表只随机改变受约束的 XY 位置，姿态、质量和摩擦参数保持固定。

| 物体 | 随机位置测试 | 成功次数 |
| --- | ---: | ---: |
| 网球 | 20 | 20/20 |
| 可乐罐 | 20 | 20/20 |
| 魔方 | 20 | 20/20 |
| 80 × 60 × 100 mm STEP 方块 | 20 | 20/20 |

URDF 自动导入验证：

| 模型 | 自动识别结果 | 25 mm 跟踪最终误差 |
| --- | --- | ---: |
| Dobot CR5 | 6 轴，`tcp_link`，完整位姿约束 | 约 0.49 mm |
| Franka Panda | 7 轴，`panda_grasptarget`，冗余完整位姿约束 | 约 0.02 mm |

项目当前包含 `29` 项自动测试。原始记录位于 `work/mujoco-cr5-ik/docs/`。

## 当前边界

- 完整抓取流程目前只适配 CR5 与 TG9801。
- 通用夹爪尚不能只靠 URDF 自动识别全部控制参数。
- STEP 碰撞体使用轴对齐包围盒，尚未进行凸分解。
- 腕部六维力为理想仿真值，不包含噪声、零漂和标定误差。
- Xacro 需要先展开为 URDF。
- 第三方机械臂、夹爪和物体模型需要分别核对再分发许可。

## 文档

- [部署与运行](DEPLOYMENT.md)
- [第三方资源说明](THIRD_PARTY_NOTICES.md)
- [CR5 抓取与采集实现说明](work/mujoco-cr5-ik/README.md)
- [相机配置示例](work/mujoco-cr5-ik/camera-config.example.json)
- [域随机化渲染脚本](work/mujoco-cr5-ik/render_domain_randomization.py)
- [网球示例数据集](work/mujoco-cr5-ik/docs/sample-dataset/dataset.json)
- [可乐罐示例数据集](work/mujoco-cr5-ik/docs/sample-dataset-coke/dataset.json)
