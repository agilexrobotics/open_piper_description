# open_piper_description

Open Piper 双臂设备的 ROS 2 模型描述包，提供 **Piper / Piper X、600 / 612 mm 双臂间距、D435 / 大白相机**共 8 种配置，可用于整机外形查看、关节运动可视化、TF 查询和算法开发中的模型加载。

**使用环境：ROS 2 Humble。可动模型包含左右臂各 6 个关节，夹爪固定。当前模型用于可视化和算法原型，不是经过硬件标定或验证的动力学模型。**

![全部配置的可动模型](img/open_piper_all_articulated.png)

## 1. 快速开始

### 构建功能包


将整个 `open_piper_description` 目录放入其 `src/` 目录，然后在工作空间根目录安装依赖并构建：

```bash
mkdir -p open_piper_ws/src
cd ~/open_piper_ws/src
git clone https://github.com/agilexrobotics/open_piper_description.git
rosdep install --from-paths src --ignore-src -r -y
colcon build 
source /opt/ros/humble/setup.bash
source install/setup.bash
```

每次打开新终端，使用模型前都需要加载 ROS 和工作空间环境：

```bash
source /opt/ros/humble/setup.bash
source ~/open_piper_ws/install/setup.bash
```

### 在 RViz 中调整机械臂关节

以 **Piper、612 mm 双臂间距、大白相机**为例：

```bash
ros2 launch open_piper_description display_open_piper.launch.py \
  configuration:=open_piper612_dabai mode:=articulated
```

该命令启动 RViz、机器人状态发布节点和关节滑条窗口。调整滑条即可查看左右臂运动；腕部相机和夹爪跟随对应机械臂，立柱相机固定。

仅查看完整固定装配：

```bash
ros2 launch open_piper_description display_open_piper.launch.py \
  configuration:=open_piper612_dabai mode:=reference
```

无图形环境时，仅运行状态发布节点：

```bash
ros2 launch open_piper_description display_open_piper.launch.py \
  configuration:=open_piper612_dabai mode:=articulated \
  use_gui:=false with_rviz:=false
```

按 `Ctrl+C` 停止当前 Launch 启动的节点。

## 2. 选择模型

使用 `configuration` 参数选择配置。8 种配置具有一致的关节和功能框架命名。

| `configuration` | 机械臂 | 双臂间距 | 相机 |
|---|---|---|---|
| `open_piper600_d435` | Piper | 600 mm | D435 |
| `open_piper600_dabai` | Piper | 600 mm | 大白 |
| `open_piper612_d435` | Piper | 612 mm | D435 |
| `open_piper612_dabai` | Piper | 612 mm | 大白 |
| `open_piper_x600_d435` | Piper X | 600 mm | D435 |
| `open_piper_x600_dabai` | Piper X | 600 mm | 大白 |
| `open_piper_x612_d435` | Piper X | 612 mm | D435 |
| `open_piper_x612_dabai` | Piper X | 612 mm | 大白 |

**600 / 612 表示双臂基座间距，不表示机械臂长度。**

例如，使用 Piper X、600 mm 间距和 D435：

```bash
ros2 launch open_piper_description display_open_piper.launch.py \
  configuration:=open_piper_x600_d435 mode:=articulated
```

### 模型模式

| `mode` | 对应文件 | 用途 |
|---|---|---|
| `articulated` | `<configuration>_articulated.urdf.xacro` / `.urdf` | 12 轴可动模型；初始 12 个关节角均为 0 |
| `static` | `<configuration>_static.urdf` | 将可动模型固定在同一零关节角姿态，适合无关节发布器的静态显示 |
| `reference` | `<configuration>_reference.urdf` | 原始 CAD 装配参考；保持 STEP 中的装配姿态，不保证等于 URDF 零位 |
| `raw` | `<configuration>_raw.urdf` | 原始固定装配，额外保留相机视野示意几何 |

检查零位时选用 `articulated` 或 `static`。`reference`/`raw` 是 CAD 装配参考，姿态可能与 URDF 的零关节角不同；`raw` 中的大尺寸视野表面也可能遮挡整机。

**省略所有参数时，默认加载 `open_piper_x600_d435` 的 `articulated` 模型，关节初始值为零。**

## 3. Launch 参数

| 参数 | 默认值 | 说明 |
|---|---|---|
| `configuration` | `open_piper_x600_d435` | 上表中的模型配置名称 |
| `mode` | `articulated` | `articulated`、`static`、`reference` 或 `raw` |
| `use_gui` | `true` | 可动模式是否使用关节滑条；`false` 仍会启动非 GUI 关节状态发布节点 |
| `with_rviz` | `true` | 是否启动 RViz |
| `with_world` | `false` | 是否添加 `world → base_link` 固定变换 |
| `world_xyz` | `0 0 0` | `base_link` 原点在 `world` 中的位置，单位米；仅在 `with_world:=true` 时使用 |
| `world_rpy` | `0 0 0` | `base_link` 相对 `world` 的固定轴 roll、pitch、yaw，单位弧度；仅在 `with_world:=true` 时使用 |
| `rviz_config` | 包内 `rviz/open_piper.rviz` | 自定义 RViz 配置文件路径 |

查看参数列表：

```bash
ros2 launch open_piper_description display_open_piper.launch.py --show-args
```

将整机放到指定世界位置：

```bash
ros2 launch open_piper_description display_open_piper.launch.py \
  configuration:=open_piper612_dabai mode:=articulated \
  with_world:=true world_xyz:="1 0 0.8" world_rpy:="0 0 1.57079632679"
```

如果其他节点已发布 `world → base_link`，保持 `with_world:=false`，避免同一 child frame 有重复的 TF 发布者。零变换只是默认放置方式，不代表实验室标定结果。

## 4. TF 与坐标约定

### 整机坐标

默认根框架为 `base_link`：

- 原点：两个机械臂基座框架原点的中点。
- +X：设备正前方、主要操作区域，中央立柱位于后方。
- +Y：设备自身左侧。
- +Z：竖直向上。

左臂基座位于 `(0, +间距/2, 0)`，右臂基座位于 `(0, -间距/2, 0)`。例如 612 mm 配置中，左右基座位置分别为 `(0, 0.306, 0)` 和 `(0, -0.306, 0)`，单位米。

左右名称按设备自身方向定义，不随 RViz 的观察角度变化，也不自动对应硬件 CAN ID。单臂内部的连杆轴向以该机械臂运动学定义为准，不要求每个连杆都与整机坐标轴平行。

### 可动模型的 TF 树

下图中的 `link_1 → … → link_6` 表示 6 个依次连接的机械臂连杆：

```text
base_link
├── mast_link
│   └── mast_camera_link
├── left_arm_base_link
│   └── left_arm_link_1 → … → left_arm_link_6
│                              ├── left_gripper_link
│                              └── left_wrist_camera_bracket_link
│                                  └── left_wrist_camera_link
└── right_arm_base_link
    └── right_arm_link_1 → … → right_arm_link_6
                               ├── right_gripper_link
                               └── right_wrist_camera_bracket_link
                                   └── right_wrist_camera_link
```

可动模型共 23 个 link、12 个转动关节及 10 个固定关节；`static` 使用相同的 23 个 link，并将 22 个连接全部固定在零角状态。`reference` 和 `raw` 是原始 CAD 装配的 11 个固定功能框架，没有用于运动的 `arm_link_1…6`。

相机框架原点位于实体外壳包围盒中心；夹爪框架原点位于夹爪外壳包围盒中心。左右腕部支架各有独立的 `*_wrist_camera_bracket_link`，相机固定挂在支架下。普通 Piper 的可动/静态零位模型中，夹爪、支架与腕部相机的 +Y 轴均与对应 `arm_link_6`（J6）的 +Y 轴对齐。相机与支架保持刚性安装关系。普通 Piper 的相机/支架位置按原始 STEP 中相对于夹爪的安装偏移重新表达，使零位支架处于夹爪上方；本次仅平移该总成，保留已对齐的姿态，J6 和夹爪位姿不变。Piper X 已恢复修改前的原 CAD 夹爪、相机与支架安装位置和朝向，不应用上述 Y 轴修正；保留独立支架 TF 与关节全零设置。`reference`/`raw` 则保留原始 CAD 装配几何。以上是模型显示/框架约定，不是硬件安装标定。

**相机机身框架不是光学框架，夹爪框架不是工具中心点（TCP）。** 接入视觉或抓取算法时，需要另外提供实际光学框架、标定外参或任务所需 TCP。

查询左臂末端相对于整机基座的位姿：

```bash
ros2 run tf2_ros tf2_echo base_link left_arm_link_6
```

查询左腕相机相对于左臂末端的固定安装关系：

```bash
ros2 run tf2_ros tf2_echo left_arm_link_6 left_wrist_camera_bracket_link
ros2 run tf2_ros tf2_echo left_wrist_camera_bracket_link left_wrist_camera_link
```

以上查询需先启动 `mode:=articulated`。

## 5. 关节状态与初始姿态

关节名称为：

```text
left_arm_joint_1  left_arm_joint_2  left_arm_joint_3
left_arm_joint_4  left_arm_joint_5  left_arm_joint_6

right_arm_joint_1 right_arm_joint_2 right_arm_joint_3
right_arm_joint_4 right_arm_joint_5 right_arm_joint_6
```

关节位置单位为**弧度**，各关节限位定义在 URDF 的 `joint/limit` 中。夹爪没有可动手指关节。

可动模式自动加载：

```text
config/open_piper/<configuration>_joint_defaults.yaml
```

其中所有 `zeros` 字段默认为 `0`，对应各 Piper 源 URDF 的关节坐标系；**不表示硬件校准零位**。`static` 模型由可动模型在同一零角状态下固定生成。`reference`/`raw` 则保留 CAD 原始装配姿态。

查看关节状态：

```bash
ros2 topic echo /joint_states --once
```

可动模式发布 `/joint_states`；机器人状态发布节点据此发布动态 `/tf`，固定连接发布到 `/tf_static`。固定模式不启动关节状态发布节点。

**`/joint_states` 是状态输入，不是控制命令。** 使用自己的轨迹、记录数据或硬件状态时，应由自己的节点发布关节状态，并使用下一节的自定义加载方式；不要同时保留本包显示 Launch 中的关节状态发布节点。

## 6. 在代码或其他 Launch 中使用

### 读取 URDF/Xacro

通过包索引定位资源，避免在程序中写死绝对路径：

```python
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
import xacro

package = Path(get_package_share_directory("open_piper_description"))
configuration = "open_piper612_dabai"

# 加载完整的可动 Xacro 模型。
model = package / "urdf" / "open_piper" / f"{configuration}_articulated.urdf.xacro"
robot_description = xacro.process_file(str(model)).toxml()

# 如果加载普通 URDF 文件，可直接读取文本。
urdf = package / "urdf" / "open_piper" / f"{configuration}_articulated.urdf"
urdf_text = urdf.read_text(encoding="utf-8")
```

Xacro 展开结果与同配置的可动 `.urdf` 文件等价。默认模型以 `base_link` 为根，不包含 `world`。

### 配合自己的关节状态发布节点

下面的 Python Launch 只加载机器人描述，不启动关节滑条或另一个 `/joint_states` 发布者：

```python
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
import xacro


def generate_launch_description():
    package = Path(get_package_share_directory("open_piper_description"))
    model = package / "urdf/open_piper/open_piper612_dabai_articulated.urdf.xacro"
    description = xacro.process_file(str(model)).toxml()

    return LaunchDescription([
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            parameters=[{"robot_description": description}],
            output="screen",
        ),
    ])
```

自己的节点向 `/joint_states` 发布 `sensor_msgs/msg/JointState`：

- `name` 使用本模型的关节名称。
- `position` 与 `name` 一一对应，单位弧度。
- 填写有效时间戳，遵守 URDF 关节限位。
- 使用仿真时间时，让状态发布节点、机器人状态发布节点及 RViz 使用一致的时间源。

RViz 的 Fixed Frame 设置为 `base_link`，RobotModel 的描述主题设置为 `/robot_description`。需要显示实验室世界坐标时，可另行发布唯一的 `world → base_link` 变换并选择 `world` 为 Fixed Frame。

## 7. 模型资源与常见问题

主要使用文件：

```text
open_piper_description/
├── launch/display_open_piper.launch.py
├── urdf/open_piper/
│   ├── <configuration>_articulated.urdf.xacro
│   ├── <configuration>_articulated.urdf
│   ├── <configuration>_reference.urdf
│   ├── <configuration>_static.urdf
│   └── <configuration>_raw.urdf
├── meshes/open_piper/                         # 整机附件网格
├── vendor/agx_arm_urdf/                       # 单臂模型所需网格
├── config/open_piper/<configuration>_joint_defaults.yaml
├── rviz/open_piper.rviz
└── img/                                      # 模型预览
```

URDF 通过 `package://open_piper_description/...` 引用网格，使用时应安装完整功能包，不要只复制一个 URDF 文件。包内 STL 顶点单位已为米，不需要额外乘以 `0.001`。

| 问题 | 检查方法 |
|---|---|
| 提示找不到功能包 | 确认已构建并加载 `install/setup.bash`；运行 `ros2 pkg prefix open_piper_description` |
| RViz 中没有模型或提示 TF 错误 | 默认 Fixed Frame 应为 `base_link`；如果选 `world`，需要对应世界变换 |
| 没有关节滑条 | 使用 `mode:=articulated use_gui:=true`；`static`、`reference` 和 `raw` 均为固定模型 |
| 模型显示但关节不动 | 检查 `/joint_states`，确认名称和时间戳正确，并且只有一个预期的状态数据源 |
| 在服务器上 GUI 启动失败 | 添加 `use_gui:=false with_rviz:=false` |
| 外形被大面积表面遮挡 | 将 `mode:=raw` 改为 `mode:=reference` 或 `articulated` |
| 自定义程序找不到 STL/DAE | 保留网格目录，使用包索引定位资源；确认程序支持 URDF 的 package URI 解析 |

## 8. 使用范围

- 支持整机外形、关节运动和附件跟随关系的可视化，以及基于当前模型的运动学算法原型。
- 不包含硬件驱动、控制器或可直接执行的真机控制配置。
- 不包含 MoveIt 的 SRDF、规划组和完整规划配置。
- 不包含相机驱动、光学框架标定、仿真传感器或已确认 TCP。
- 夹爪固定；新增固定附件未提供完整质量和惯性。碰撞模型与接触动力学未完成验证。

用于真机控制、碰撞安全判断或物理仿真前，需要根据实际设备补充并验证相应参数。

## License

程序许可见 [LICENSE](LICENSE)，第三方资源说明见 [THIRD_PARTY.md](THIRD_PARTY.md)。
