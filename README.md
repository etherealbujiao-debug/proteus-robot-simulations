# proteus仿真实现的机器人

四个可以独立运行的 Proteus 仿真项目。想看小车在地图上移动，先打开 **智能扫地机器人**。想观察编码器、转向计数和清扫轨迹，打开 **saodi**。

## 下载和运行

1. [下载完整仓库 ZIP](https://github.com/etherealbujiao-debug/proteus-robot-simulations/archive/refs/heads/main.zip) 并解压，保留原来的文件夹层级。工程会按相对路径读取固件和地图。
2. 使用 Proteus 8.17 或兼容版本，按下表打开一个 `.pdsprj`。仓库已附编译好的 HEX。3D 导航还需要运行 Python 程序。
3. 点击 Proteus 左下角的 ▶，再按对应项目的启停键。更换固件前先停止仿真。

| 项目 | 工程入口 | 首次操作 |
| --- | --- | --- |
| 3D 导航机器人 | [JoystickNav / 新工程.pdsprj](3D导航机器人/JoystickNav/新工程.pdsprj) | 配好串口对并运行 Python，调高 A0，按 D4 |
| 智能扫地机器人 | [Avoid Obstacles.pdsprj](智能扫地机器人/Avoid%20Obstacles.pdsprj) | 把 RV1 调到中间，按 D0，观察地图 |
| saodi | [仿真小车.pdsprj](saodi/仿真小车.pdsprj) | 先将距离设为 50 cm，RV1 调至中间，按 D11 |
| 抓取机械臂 | [机械臂180度.pdsprj](抓取机械臂/机械臂180度.pdsprj) | 将四个反馈电位器放在中间，上电后单击 K6 |

## 3D 导航机器人

[控制程序](3D导航机器人/JoystickNav/JoystickNav.ino) 与 [3D 场景](3D导航机器人/JoystickNav/robot_3d.py) 通过串口交换目标位置、障碍距离和运动指令。以下步骤以 Windows 为例。

1. 创建一对互通的虚拟串口。默认让 Proteus 的 COMPIM 打开 `COM1`，Python 打开 `COM2`，通信参数为 **9600、8N1**。若使用其他端口，修改 COMPIM 的物理端口和 Python 文件顶部的 `PORT`。
2. 安装 Python 3，在解压后的仓库根目录打开 PowerShell，执行以下命令安装依赖。

```powershell
python -m pip install pyserial vpython
```

3. 启动 Proteus 仿真，再在同一窗口运行 3D 场景。

```powershell
python ".\3D导航机器人\JoystickNav\robot_3d.py"
```

4. 看到仓库场景后，保留默认站点，调高 A0，按 D4 启动。再次按 D4 可暂停。D2 切换红外优先与摇杆优先，D3 灯亮表示红外优先。
5. 用“设小车起点”改变初始位置，用“+ 装货点”和“+ 卸货点”布置任务。“正顶俯视”便于观察路线。

## 智能扫地机器人 · Virtual Turtle

将 [obstacles.png](智能扫地机器人/obstacles.png) 与工程放在同一目录。运行后观察虚拟地图，按 D0 切换启停。OLED 上的 `RUN`、`STOP` 表示运行状态，`SPD` 是速度百分比，`N` 是转向计数。

- **RV1 / A1** 调节速度。调到最低时停车。
- **A2 / A3** 分别触发左转和右转。两个方向键同时按住时停车。
- [控制程序](智能扫地机器人/TurtleRobot/TurtleRobot.ino) 使用舵机带动超声波探头扫描。有效距离小于 11 cm 时触发避障，小于 6 cm 时执行后退脱困。手动转向采用定时控制，角度会随速度变化。

## saodi · 编码器轨迹与计圈

工程中有两块 Arduino Uno。[SmartCar](saodi/SmartCar/SmartCar.ino) 控制车轮、按键及清扫电机，[TrajectoryPlotter](机器人实验资料/扫地机器人/源码与仿真/TrajectoryPlotter/TrajectoryPlotter.ino) 根据左右轮的脉冲与方向估算轨迹。请保留仓库根目录下的 **机器人实验资料** 文件夹。

1. 把超声距离设为 50 cm，松开方向键，RV1 调到中间，按 D11。LCD 应显示 `N:0 FWD`。第一行的 `T` 是目标转速上限，`A` 是左轮反馈转速幅值。
2. 将距离改为 29 cm。车应右转一次，`N` 加 1。保持近障只触发一次，转完仍有障碍时停车。把距离调回至少 30 cm 后，下一次近障才能再次触发。
3. 在前方畅通时，单按 D0 左转并减 1，单按 D1 右转并加 1。长按只触发一次。再次按 D11 停止，重新启动时计数归零。
4. 观察第二块 Arduino 连接的 OLED。绘图程序读取 D2、D3 的轮速脉冲和 D7～D10 的电机方向信号，默认轮径 60 mm、轮距 150 mm、每转 24 个脉冲。轨迹是轮式里程计估算值，转向计数由触发事件决定。

## 抓取机械臂

打开上表中的 ±180° 工程。启动前将四个反馈电位器调至中间，程序会把上电位置作为反馈零点。LCD 的 `K` 是按键编号，`T` 是目标角，`A` 是电位器反馈角。

1. 从零位单击 K6，底座目标角应变为 −9°。松开后再次单击，目标角应变为 −18°。K7 每次增加 9°。
2. 调节底座反馈电位器，观察 `A` 变化。其余关节按同样方法检查。目标角范围为 −180° 到 +180°。
3. 需要重新构建时，进入 [源码与仿真](抓取机械臂/机械臂实验资料/源码与仿真/)，使用 Keil ARM Compiler 6、CMSIS 6.1.0 与 STM32F1xx_DFP 2.4.1。按本机安装位置给 [build.ps1](抓取机械臂/机械臂实验资料/源码与仿真/build.ps1) 传入 `-ToolBin` 和 `-PackRoot`。脚本在该子目录的 Objects 中生成 HEX。使用根目录工程时，需把 Program File 指向新生成的文件。

[机械臂实验报告](抓取机械臂/机械臂实验资料/机械臂实验报告.docx) · [调试日志](抓取机械臂/机械臂实验资料/调试日志.md)

## 找不到固件或设备没有响应

停止仿真，双击对应单片机，在 **Program File** 中选择下表文件。这里的路径均从仓库根目录开始。

| 设备 | 固件路径 |
| --- | --- |
| 3D 导航 Uno | `3D导航机器人/JoystickNav/JoystickNav.ino.hex` |
| Virtual Turtle Uno | `智能扫地机器人/TurtleRobot/build/arduino.avr.uno/TurtleRobot.ino.hex` |
| saodi 主控 | `saodi/SmartCar/SmartCar.ino.hex` |
| saodi 绘图板 | `机器人实验资料/扫地机器人/源码与仿真/TrajectoryPlotter/TrajectoryPlotter.ino.hex` |
| 机械臂 STM32 | `抓取机械臂/Objects/arm_0180.hex` |

- **3D 场景不动**。检查虚拟串口是否配对、串口监视器是否占用端口，以及 D4 是否已经启动。
- **Virtual Turtle 地图空白**。检查 Virtual Turtle 的 Obstacle Map 是否指向同目录的 `obstacles.png`。
- **saodi 显示 ECHO?**。检查 Trig、Echo 和超声模型的距离输入。若车轮在动但轨迹为空，再检查第二块 Uno 的固件和编码器接线。
- **机械臂按键无响应**。核对是否打开 ±180° 工程并加载 `arm_0180.hex`，再检查按键是否已释放。

## 开源许可证

本仓库四个机器人项目的原创程序代码采用 [GNU 通用公共许可证第 3 版](LICENSE)（仅限第 3 版，`GPL-3.0-only`）。你可以依照许可证使用、修改和再分发这些代码。分发受 GPL 约束的修改版时，请保留版权及许可声明，注明修改和日期，并按 GPL 第 3 版授权。分发相应的可执行文件或固件时，请按许可证第 6 条提供对应源码。

第三方组件和资源（包括 Proteus 示例资源、STM32 启动文件和外部库）适用各自的授权条款。实验报告和配图不在上述代码许可范围内。
