# Open Piper 科研使用的坐标与命名约定

2026-12-02 起，全部 8 种配置采用相同的语义名称（frame schema version 2）。这是本项目约定，轴向采用 ROS REP-103 的右手系；不是厂家标定证书。

## 整机基座与左右定义

- 默认根框架：`base_link`，原点在两条机械臂几何配准后的基座框架原点中点。
- +X：设备正前方、操作区；在这些 STEP 中定义为 CAD +Z，中央立柱位于后方。
- +Y：设备自身左侧，对应 CAD +X。
- +Z：向上，对应 CAD +Y。
- 整机基座左臂位于 `(0, +间距/2, 0)`，右臂位于 `(0, -间距/2, 0)`。
- `left_arm_base_link` / `right_arm_base_link` 保留已有单臂基座框架的朝向；并不强行与整机基座的朝向相同。

从 CAD 坐标转到整机坐标的旋转为：

```text
[ 0  0  1 ]
[ 1  0  0 ]
[ 0  1  0 ]
```

平移为将两臂基座中点移到原点。该矩阵行列式为 +1，不对网格做镜像或负尺度变换。

**注意迁移：旧模型按 CAD X 从小到大把两臂叫 left/right，新定义需要交换两臂标签。** 这是名称及世界坐标约定的改变，不是交换两个机械臂的物理安装位置，更不是改变关节方向。

## 可动模型的 TF 树

```text
base_link
├── mast_link
│   └── mast_camera_link
├── left_arm_base_link
│   └── left_arm_link_1
│       └── left_arm_link_2
│           └── left_arm_link_3
│               └── left_arm_link_4
│                   └── left_arm_link_5
│                       └── left_arm_link_6
│                           ├── left_gripper_link
│                           └── left_wrist_camera_link
└── right_arm_base_link
    └── right_arm_link_1
        └── right_arm_link_2
            └── right_arm_link_3
                └── right_arm_link_4
                    └── right_arm_link_5
                        └── right_arm_link_6
                            ├── right_gripper_link
                            └── right_wrist_camera_link
```

共 21 个 link、12 个转动关节、8 个固定 joint；不添加未确认的 `flange`、`tool0`、TCP 或 optical frame。

关节名称：`left_arm_joint_1` … `left_arm_joint_6`，`right_arm_joint_1` … `right_arm_joint_6`。

底板和底部安装块的几何合并到 `base_link`；立柱及顶部安装块合并到 `mast_link`；腕部支架、Piper X 法兰外形并入所属 `arm_link_6`。合并表示删除无需求的固定 TF，不是丢失外形。

## 固定参考模型

`reference` 和 `raw` 使用相同的 9 个语义框架：整机基座、立柱、立柱相机，以及左右臂各自的机械臂基座、夹爪、腕部相机。

这两个模式中的整臂仍是固定 CAD 网格，不虚构 6 个运动连杆；夹爪和腕部相机固定挂到对应 `arm_base_link`。它们的默认几何位置与可动模型附件一致。`raw` 额外保留原始相机视野几何，但**也使用新坐标及语义 TF，不再保留 CAD 定义坐标作为 TF**。

## 相机与夹爪框架的准确含义

- `*_camera_link` 原点：提取出的实体相机外壳在原始网格定义坐标下的包围盒中心，经过安装变换后表达在整机坐标中。
- `*_gripper_link` 原点：CAD 夹爪外壳包围盒中心，不是抓取点或 TCP。
- 相机与夹爪框架在默认展示姿态下与整机基座轴向一致；腕部相机和夹爪随后随 link6 刚性运动。
- 此处一致的轴向是本项目机械框架约定，并未确认相机镜头或夹爪夹持方向。
- 夹爪仍锁定；相机框架不包含已标定成像中心、内参、深度/彩色流外参。不能仅将这些框架改名为 `*_optical_frame`。
- 后续接相机驱动时，以驱动实际框架及标定数据补充机身到光学坐标的变换，避免重复发布同一 child frame。

所有原网格定义偏移均补偿在 URDF 的 `visual/origin` 和已有 `collision/origin` 中。例如大白相机原定义原点距外壳超过 1 m，现在相机 TF 原点位于外壳中心，但 STL 顶点无需改写。

## 可选世界坐标

默认不发布 `world`，便于科研系统自行挂载整机。若需要由本 Launch 提供外部世界框架：

```bash
ros2 launch open_piper_description display_open_piper.launch.py \
  configuration:=open_piper612_dabai mode:=articulated \
  with_world:=true world_xyz:="1 0 0.8" world_rpy:="0 0 0"
```

它发布 `world -> base_link`。`world_xyz` 单位为米，`world_rpy` 为固定轴 RPY、单位弧度。默认零变换只是占位，不是实验室定位结果。如果其他节点已经发布此变换，应保持 `with_world:=false`，不要产生两个 TF 发布者。

## 旧接口迁移

| 旧名称（先前已交付的模型） | 新名称 |
|---|---|
| `left_base_link` | `right_arm_base_link` |
| `right_base_link` | `left_arm_base_link` |
| `left_link1` … `left_link6` | `right_arm_link_1` … `right_arm_link_6` |
| `right_link1` … `right_link6` | `left_arm_link_1` … `left_arm_link_6` |
| `left_joint1` … `left_joint6` | `right_arm_joint_1` … `right_arm_joint_6` |
| `right_joint1` … `right_joint6` | `left_arm_joint_1` … `left_arm_joint_6` |
| `left_cad_gripper` | `right_gripper_link` |
| `right_cad_gripper` | `left_gripper_link` |
| `cad_frame`、CAD 装配根节点 | 不再发布；固定几何变换已合并 |
| `cad_*` 相机/支架 | 由功能与真实所属机械臂命名，或合并为所在刚体的几何 |

每种配置的精确对应关系和坐标变换在 `config/open_piper/<id>_frames.json`：

- `legacy_link_mapping`：旧 TF 到新语义角色的对应。合并的角色不表示新旧框架的原点/轴向相同。
- `legacy_joint_mapping`：旧关节名称到新名称；角度不取反，不增加零位偏移。
- `previous_world_to_base_m`：先前默认 world 坐标到新基座坐标的整体刚体变换。
- `geometry_mapping`：每个原 CAD 实例对应的新 link 和 visual。
- `components`：原产品名称、原装配变换与语义角色。

迁移历史轨迹时按 joint 映射重命名；迁移位姿数据时还需应用框架变换，不能仅改字符串。不要修改上游单臂 URDF 或硬件 CAN 编号来迁就这些新名称。

## 不变项与验证范围

单臂内部 joint origin、axis、limit、质量及惯性数据保持原样，只有外围安装变换和接口名称变更。新增固定件仍未估计惯性，接触动力学和硬件标定仍未验证。

检查覆盖正确右手系、左右安装位置、原始网格位姿补偿、相机机身原点、关节参数保持、腕部附件跟随、URDF/Xacro 等价性及 ROS 发布。命名标准化不等于模型完成物理标定。
