# Open Piper 科研使用的坐标与命名约定

2026-12-03 起，全部 8 种配置采用相同的语义名称（frame schema version 3，新增左右腕部相机支架框架）。这是本项目约定，轴向采用 ROS REP-103 的右手系；不是厂家标定证书。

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
│                           └── left_wrist_camera_bracket_link
│                               └── left_wrist_camera_link
└── right_arm_base_link
    └── right_arm_link_1
        └── right_arm_link_2
            └── right_arm_link_3
                └── right_arm_link_4
                    └── right_arm_link_5
                        └── right_arm_link_6
                            ├── right_gripper_link
                            └── right_wrist_camera_bracket_link
                                └── right_wrist_camera_link
```

共 23 个 link、12 个转动关节、10 个固定 joint；不添加未确认的 `flange`、`tool0`、TCP 或 optical frame。

关节名称：`left_arm_joint_1` … `left_arm_joint_6`，`right_arm_joint_1` … `right_arm_joint_6`。

底板和底部安装块的几何合并到 `base_link`；立柱及顶部安装块合并到 `mast_link`；Piper X 法兰外形并入所属 `arm_link_6`；腕部支架保留独立 `*_wrist_camera_bracket_link`，通过固定关节挂在 J6 下，相机再固定挂在支架下。合并表示删除无需求的固定 TF，不是丢失外形。

## 固定参考模型

`reference` 和 `raw` 使用相同的 11 个语义框架：整机基座、立柱、立柱相机，以及左右臂各自的机械臂基座、夹爪、腕部相机支架、腕部相机。

这两个模式中的整臂仍是固定 CAD 网格，不虚构 6 个运动连杆；夹爪和腕部支架固定挂到对应 `arm_base_link`，相机挂到支架。两种参考模式保持原始 CAD 几何，不应用可动/静态零位模型的安装旋转修正。`raw` 额外保留原始相机视野几何，但**也使用新坐标及语义 TF，不再保留 CAD 定义坐标作为 TF**。

## 相机与夹爪框架的准确含义

- `*_camera_link` 原点：提取出的实体相机外壳在原始网格定义坐标下的包围盒中心，经过安装变换后表达在整机坐标中。
- `*_wrist_camera_bracket_link` 原点：CAD 支架包围盒中心；修正安装朝向时，该中心随相机/支架总成旋转而移动。
- `*_gripper_link` 原点：CAD 夹爪外壳包围盒中心，不是抓取点或 TCP。
- `reference`/`raw` 保留 CAD 拟合姿态；在普通 Piper 的 `articulated`/`static` 零位模型中，夹爪、腕部相机及支架框架 +Y 均与所属 `arm_link_6`（J6）+Y 精确对齐。生成器将附件 +X 投影到垂直于目标 +Y 的平面，并重建右手系；不改动 J6 和夹爪位姿，保留已对齐的相机/支架姿态。普通 Piper 进一步恢复原 CAD 相对于夹爪的安装位置，使总成处于夹爪上方；Piper X 已撤销先前的安装对齐修正，恢复原 CAD 夹爪/相机/支架安装位置与朝向，保留独立支架框架。相机与支架应用同一刚体变换，不能分别绕各自中心旋转。
- 支架修正公式（均表达在 J6 下）：`B_new = C_new @ inverse(C_old) @ B_old`；相机固定安装变换为 `inverse(B_new) @ C_new`。这保持相机与支架原 CAD 安装关系，包括位置和旋转。普通 Piper 的 `C_new` 平移按下一节计算，旋转则保持已对齐的姿态；Piper X 不应用该旋转修正，直接保留原 CAD 安装变换。
- 这些附件安装方向是零位显示/框架约定，不是硬件标定；未确认相机光学框架或夹爪实际夹持方向。
- 夹爪仍锁定；相机框架不包含已标定成像中心、内参、深度/彩色流外参。不能仅将这些框架改名为 `*_optical_frame`。
- 后续接相机驱动时，以驱动实际框架及标定数据补充机身到光学坐标的变换，避免重复发布同一 child frame。

所有原网格定义偏移均补偿在 URDF 的 `visual/origin` 和已有 `collision/origin` 中。例如大白相机原定义原点距外壳超过 1 m，现在相机 TF 原点位于外壳中心，但 STL 顶点无需改写。

## 普通 Piper 的腕部安装位置校正

2026-12-03 对普通 Piper 的 600/612、D435/大白四种配置核对原始 STEP 装配。支架在原装配中位于夹爪上方；先前仅围绕相机中心修正姿态，保留了相机中心的旧位置，却没有同步恢复相对于已摆正夹爪的安装偏移，导致总成移到了夹爪侧面。

位置从源 CAD 中的相对安装关系计算，不手工猜测世界坐标偏移。设 `G_old` / `G_new` 是 CAD / 已对齐夹爪框架，`C_old` 是 CAD 相机框架，所有变换均表达在 J6 下：

```text
p_C_new = (G_new @ inverse(G_old) @ C_old)[:3, 3]
R_C_new = R_C_aligned                         # 保持本次修改前的正确姿态
B_new = C_new @ inverse(C_old) @ B_old       # 支架与相机整体平移
```

这样既恢复相机/支架相对于夹爪的源 CAD 安装关系，也保持 J6、夹爪和相机到支架的固定变换不变。校正只改变 `*_wrist_camera_bracket_link_mount_joint/origin/xyz`，不改任何 `rpy`、网格或机械臂关节参数，并随 J6 运动。`static` 使用相同的零位位置；`raw`/`reference` 不改位置；该普通 Piper 位置校正不应用于 Piper X。

精确源安装变换和本次 J6 坐标下的平移量记录在 `<id>_kinematics.json` / `<id>_frames.json` 的 `wrist_camera_mount_position` 中（位置修订版本 1，TF schema 仍为 3）。这些数据来自模型装配，不是实机标定。

## Piper X 恢复原 CAD 腕部附件安装

Piper X 的 600/612、D435/大白四种配置原来的腕部附件安装正确，不应套用普通 Piper 的 Y 轴对齐修正。2026-12-03 撤销先前对 Piper X 的夹爪、相机与支架安装变换的修改，恢复源 STEP/CAD 中的位置与朝向。保留 `J6 → wrist_camera_bracket_link → wrist_camera_link` 固定连接和关节全零初值，不还原 CAD 拟合的非零关节角。

在 CAD 拟合参考姿态下，附件框架与实体网格的完整位姿均与源 CAD 一致；任意关节角下仍保持同一 J6 相对安装变换。支架拆分为独立 link 只改变 TF 树，不改变安装几何。`static` 使用恢复后安装变换的全零姿态，普通 Piper 刚完成的位置校正不受影响。

恢复标识写入 `<id>_kinematics.json` / `<id>_frames.json` 的 `wrist_accessory_mount_restoration`（版本 1）。该版本检查可避免转换脚本错误复用先前对齐后的 Piper X 产物。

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
| `cad_*` 相机/支架 | `*_wrist_camera_link` / `*_wrist_camera_bracket_link`（按实际所属侧） |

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
