# 部署与运行

本文档集中说明项目环境、启动方式、模型导入、数据采集和常见问题。

## 运行环境

当前启动脚本面向 Windows 10/11 x64，并在 Python 3.13 与 MuJoCo 3.11 上验证。
交互窗口需要可用的 OpenGL 驱动。

STEP 转换使用单独的 Python 3.10 环境，因为 CadQuery/OpenCascade 与主环境分开安装。
不导入 STEP 时，无需安装该环境。

## 获取项目

```bat
git clone https://github.com/bulinbuhei/MultiModal-Dataset-Generator.git
cd MultiModal-Dataset-Generator
```

PowerShell 中运行仓库脚本时需要带 `./` 或 `.\` 前缀。

## 安装主环境

```powershell
.\setup.cmd
```

脚本会在仓库根目录创建 `.venv`，安装 `requirements.txt` 中的固定版本依赖，
并检查 `mujoco.viewer` 是否可导入。

手动验证：

```powershell
.\.venv\Scripts\python.exe -c "import mujoco, mujoco.viewer; print(mujoco.__version__)"
```

预期输出的版本为 `3.11.0`。

## 启动 GUI

在仓库根目录运行：

```powershell
.\run-gui.cmd
```

GUI 可以导入 URDF 和 STEP、查看机器人、预览 CR5 抓取、设置相机与采集字段，
选择数据输出目录，并分别启用物体位置随机化与视觉域随机化。

通用 URDF 导入结果可以单独打开并验证 IK。GUI 内嵌的抓取预览和数据采集目前固定使用
CR5 与 TG9801 场景。

## 运行内置抓取

```powershell
cd work\mujoco-cr5-ik
.\run-grasp.cmd tennis
.\run-grasp.cmd coke
.\run-grasp.cmd rubik
```

离线运行会生成 GIF、代表帧和指标 JSON，默认保存到 `grasp-output/<object>/`。

打开 MuJoCo 原生交互窗口：

```powershell
.\run-grasp-interactive.cmd tennis
```

参数可以替换为 `coke` 或 `rubik`。

## 采集数据集

采集一个随机位置的纯物理抓取回合：

```powershell
cd work\mujoco-cr5-ik
.\run-collect.cmd tennis 1 physics
```

`run-collect.cmd` 的参数顺序为：

```text
run-collect.cmd [object] [episodes] [physics|hybrid] [output]
```

需要设置多相机、分辨率或采集字段时，可以直接调用 Python 入口：

```bat
..\..\.venv\Scripts\python.exe collect_dataset.py ^
  --object tennis ^
  --episodes 10 ^
  --randomize ^
  --domain-randomization ^
  --seed 42 ^
  --grasp-mode physics ^
  --camera front ^
  --camera left ^
  --fps 10 ^
  --width 640 ^
  --height 480 ^
  --modalities rgb,depth,seg,state ^
  --output dataset-output\tennis
```

预设相机包括 `front`、`left`、`right` 和 `top`。自定义格式见
[camera-config.example.json](work/mujoco-cr5-ik/camera-config.example.json)。

### 视觉域随机化

`--domain-randomization` 会在每个回合随机主光源、补光、环境光、天空背景、地面纹理、
桌面颜色和物体材质。它只修改视觉参数，不改变质量、碰撞、摩擦、重力或控制器。

`--seed` 同时控制物体位置和视觉域。每个回合使用 `seed + episode_index`，随机参数会
写入 `capture_xxxxxx/metadata.json` 和数据集总索引。

## 导入机械臂 URDF

```powershell
cd work\mujoco-cr5-ik
.\import-robot.cmd "D:\robots\robot.urdf" my-robot
.\run-robot-interactive.cmd my-robot
```

导入器支持 URDF 相对路径、`file://`、`package://` 和外部 mesh 目录。
base、TCP、home 姿态和 IK 约束类型可以通过 `import_robot.py` 的参数手动指定。

六个及以上可控自由度默认使用完整位姿约束，低自由度机械臂默认使用位置约束。
Xacro 文件需要先展开为 URDF。

## 安装 STEP 环境

先确保电脑已安装 Python 3.10，然后在仓库根目录运行：

```powershell
.\setup-step.cmd
```

脚本会创建 `.step-venv` 并安装 CadQuery/OpenCascade。

如果 `py -3.10` 不可用，可以手动指定 Python 3.10：

```powershell
$env:STEP_BOOTSTRAP_PYTHON = "C:\Path\To\Python310\python.exe"
.\setup-step.cmd
```

## 导入 STEP 物体

```powershell
cd work\mujoco-cr5-ik
.\import-step.cmd "D:\models\part.step" part-name 0.25
```

参数分别为 STEP 路径、物体键和质量（kg）。导入器会测量包围盒、选择较窄的水平尺寸
作为抓取宽度，并检查物体是否超过 TG9801 的标定开口。

运行随机抓取：

```powershell
.\run-step-grasp.cmd part-name 42 physics
```

采集导入物体的数据：

```powershell
.\run-step-collect.cmd part-name 10 42 physics
```

## 运行测试

```powershell
cd work\mujoco-cr5-ik
..\..\.venv\Scripts\python.exe -m unittest discover -s tests -v
```

只安装主环境时，预期结果为 `25 passed, 4 skipped`；跳过的是需要 CadQuery 的
STEP 转换测试。运行 `setup-step.cmd` 后，完整结果为 `29/29 passed`。

## 输出位置

| 内容 | 默认目录 |
| --- | --- |
| 抓取 GIF、PNG 与指标 | `work/mujoco-cr5-ik/grasp-output/` |
| 数据集 | `work/mujoco-cr5-ik/dataset-output/` |
| 导入的机械臂 | `work/mujoco-cr5-ik/robots/` |
| 导入的 STEP 物体 | `work/mujoco-cr5-ik/user_objects/` |
| GUI 自定义相机配置 | `work/mujoco-cr5-ik/generated/` |

## 常见问题

### PowerShell 找不到脚本

确认当前目录正确，并在脚本名前加 `.\`：

```powershell
cd C:\path\to\MultiModal-Dataset-Generator
.\run-gui.cmd
```

### `No module named 'mujoco.viewer'`

不要使用旧的共享 `pydeps-runtime`。回到仓库根目录重新运行：

```powershell
.\setup.cmd
```

随后用本文档中的手动验证命令检查实际加载的 MuJoCo。

### pip 下载中断

`setup.cmd` 已设置重试与较长超时。网络恢复后再次运行即可，pip 会复用已经下载或安装的包。

### 找不到 Python 3.10

主程序可以使用 Python 3.13，但 STEP 转换需要 Python 3.10。安装后重试，或设置
`STEP_BOOTSTRAP_PYTHON` 指向对应的 `python.exe`。

### 交互窗口黑屏或无法创建 OpenGL 上下文

更新显卡驱动，并确认程序没有在缺少桌面会话的远程环境中启动。离线采集也需要可用的
MuJoCo 渲染后端。

## 其他平台

仓库目前只提供 Windows 启动脚本。Linux 和 Docker 尚未形成经过验证的一键部署方案。
