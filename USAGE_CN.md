# RM_auto_aim_sim 使用说明（本机已装好）

组长（LC-RoboMaster）的 MuJoCo + ROS2 自瞄仿真器。本文档记录**本机特有的安装方式**和用法。

---

## 一、本机安装情况（和组长 README 的差异）

| 项目 | 组长 README | 本机实际 |
|---|---|---|
| Python 环境 | conda `rm_auto_aim_sim` | **venv `~/mujoco_env`**（等效，省空间） |
| MuJoCo | 3.3.7（conda 内 pip） | **3.3.7**（`~/mujoco_env`，清华源装的） |
| 代码位置 | — | `~/RM_auto_aim_sim` |
| 实测帧率 | 100-150 FPS | **115 FPS**（核显，达标） |

**为什么用 venv**：本机没装 conda，venv 完全等效——`build.sh` 只要求"一个装了 MuJoCo 3.3.7 的 Python"，用 `CONDA_PREFIX=<venv路径>` 传给它即可。

---

## 二、启动（每次用）

```bash
cd ~/RM_auto_aim_sim
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch rm_auto_aim_sim sim.launch.py
```

弹出 MuJoCo 窗口（含官方 simulate 菜单 + 右侧 Auto Aim 菜单），同时发布 ROS 话题。

**看相机画面**：
```bash
ros2 run rqt_image_view rqt_image_view     # 选 /image_raw（本分支话题名）
```

---

## 三、窗口操作

### 手动模式（默认）

| 操作 | 效果 |
|---|---|
| W / S | 前进 / 后退（沿当前 yaw 朝向） |
| A / D | 左右平移 |
| E / Q | 底座升高 / 降低 |
| ↑ / ↓ | 抬头 / 低头 |
| ← / → | yaw 左转 / 右转 |
| 空格 | 暂停 / 继续物理 |
| F | 切换 自由相机 / 云台相机 |
| 自由相机 | 鼠标拖拽旋转、滚轮缩放（官方 viewer 逻辑） |

### 第一人称（云台相机）

| 操作 | 效果 |
|---|---|
| 按住右键拖动 | 改变云台瞄准角度 |
| **按住左键** | **连续发射弹丸**（15 Hz），松开停止 |

### 自动模式（ROS 控制）

右侧菜单 `Auto Aim` → `Control mode` 选 **AUTO (ROS2)**，之后由 ROS 话题控制云台和开火。

---

## 四、ROS2 接口

### 订阅（你发给它 = 控制）

| 话题 | 类型 | 含义 |
|---|---|---|
| `/gimbal/target_yaw` | `std_msgs/Float64` | **绝对目标 yaw，单位弧度**，向左为正，范围 ±π |
| `/gimbal/target_pitch` | `std_msgs/Float64` | **绝对目标 pitch，弧度**，抬头为正，范围 -30°~45° |
| `/gimbal/fire` | `std_msgs/Bool` | true = 持续连射，false = 停止（保持型命令） |

```bash
# 测试（先切到 AUTO 模式）
ros2 topic pub --once /gimbal/target_pitch std_msgs/msg/Float64 '{data: 0.15}'
ros2 topic pub --once /gimbal/target_yaw std_msgs/msg/Float64 '{data: 0.4}'
ros2 topic pub --once /gimbal/fire std_msgs/msg/Bool '{data: true}'
ros2 topic pub --once /gimbal/fire std_msgs/msg/Bool '{data: false}'
```

### 发布（它发给你 = 传感器）

| 话题 | 类型 | 说明 |
|---|---|---|
| `/camera/image_raw` | `sensor_msgs/Image` | **rgb8**，640×480，115 FPS，仿真时间戳 |
| `/camera/camera_info` | `sensor_msgs/CameraInfo` | 与图像同 stamp，针孔模型，畸变 0 |
| `/gimbal/yaw` `/gimbal/pitch` | `std_msgs/Float64` | 当前云台角度（弧度） |
| `/joint_states` | `sensor_msgs/JointState` | 关节角度 + 伺服角速度 |
| `/tf` `/tf_static` | `tf2_msgs/TFMessage` | 完整 TF 树 |
| `/clock` | `rosgraph_msgs/Clock` | 仿真时间 |
| `/sim/shot_count` | `std_msgs/UInt64` | 累计发射数 |
| `/sim/projectile_hit` | `std_msgs/String` | 弹丸首次碰撞 JSON（**注意：还不是装甲板命中判定**） |
| `/sim/camera_fps` | `std_msgs/Float64` | 实际帧率 |

**QoS 注意**：图像/CameraInfo 用 **SensorDataQoS（best effort, depth=2）**，订阅时必须用 `rclcpp::SensorDataQoS()` 或 `qos_profile_sensor_data`，否则收不到！

### TF 树

```
world → base_link → yaw_link → pitch_link → camera_link → camera_optical_frame
                                          └→ muzzle_link
```

用 TF 时记得 `use_sim_time:=true`，并用**图像 header 的 stamp** 查询。

---

## 五、和我们的自瞄代码对接

我们的 `gimbal_controller` 输出 `control/gimbal_control`（自定义消息），这个仿真器要 `Float64` + `Bool`，需要一个**桥接节点**（和之前 Daedalus 的做法一样）：

```
你的检测/跟踪/云台控制 → control/gimbal_control
                              ↓ (桥接节点)
                    /gimbal/target_yaw, /gimbal/target_pitch, /gimbal/fire
                              ↓
                      MuJoCo 仿真器（自动模式）
```

**单位一致**：两边都是**绝对角度、弧度** ✓，我们的 yaw/pitch 定义（左正/上正）也和它一致 ✓

**待验证的坐标系细节**：yaw=0 时它的相机朝向 vs 我们的 +x 朝向是否一致——对接时用仿真器画面确认一下（发 yaw=0 看相机朝哪）。

需要桥接节点时告诉我，十分钟能写好（参考 `~/RM_Simulation/src/rm_sim/rm_sim/daedalus_bridge.py`）。

---

## 六、常用脚本（工程自带）

```bash
cd ~/RM_auto_aim_sim && source install/setup.bash

# 自动控制演示（含开火）
ros2 run rm_auto_aim_sim auto_control_demo.py --fire

# ROS 接口自检（检查图像帧率、话题是否正常）
ros2 run rm_auto_aim_sim check_ros.py --seconds 10 --min-fps 100

# 查相机 TF
ros2 run tf2_ros tf2_echo world camera_optical_frame
```

---

## 七、重新编译（改了代码或配置后）

```bash
cd ~/RM_auto_aim_sim
source /opt/ros/humble/setup.bash
CONDA_PREFIX=~/mujoco_env bash build.sh          # ROS2 版
# 或纯仿真版（无 ROS）：
CONDA_PREFIX=~/mujoco_env bash build.sh --standalone
```

**配置**：`src/rm_auto_aim_sim/config/sim.yaml`（分辨率、帧率、发射频率、弹速、云台限位、话题名……改完重启生效）

---

## 八、其他

- 组长的原始文档：`~/RM_auto_aim_sim/README.md`（英文细节更全：QoS、超时、坐标系、测试）
- 测试结果：`~/RM_auto_aim_sim/TEST_RESULTS.md`
- **不要** `sudo rm` 或改动 `~/RM_Simulation`（我之前的自制仿真）和 `~/at_vision_simulator`（Daedalus 3D）——那两套是独立的，保留备用

---

## 九、分支说明：feat/rmuc-armor-lab（当前使用）

学长说 main 有 bug，**当前已切到 `feat/rmuc-armor-lab` 分支**（v0.2 装甲板实验室）。

### 这个分支多了什么

- **四块真实外观装甲板**（0/90/180/270 度排列，朝外），可设旋转速度 → 练小陀螺
- **命中统计**：Fired / Armor hits / Hit rate / 四板分别计数 + 曲线图
- **命中判定**：板半尺寸 (0.012, 0.0675, 0.0625) m，正背面都算命中（支架/场地不算）
- **相机内参可配**：可填真实标定值（fx/fy/cx/cy），CameraInfo 同步
- **UI 面板**：ARMOR TARGET（编辑装甲板）、HIT STATISTICS（统计）、CAMERA/LIGHT（内参与亮度）

### 重要变化（和 main 不同，对接时注意！）

| 项目 | main | **本分支** |
|---|---|---|
| 图像话题 | `/camera/image_raw` | **`/image_raw`** |
| 内参话题 | `/camera/camera_info` | **`/camera_info`** |
| 分辨率 | 640×480 | **1280×1024**（配置里改） |
| 实测帧率 | 115 FPS | **56 FPS**（场景更重，仍然很快） |
| 编码 | rgb8 | **rgb8**（检测器用 cv_bridge 转 bgr8 即可） |

### 新增统计话题

| 话题 | 类型 | 含义 |
|---|---|---|
| `/sim/armor_hit_count` | UInt64 | 本周期命中数 |
| `/sim/armor_hit_rate` | Float64 | 命中率 0~1 |
| `/sim/statistics` | String | JSON：`{"epoch":1,"shots":0,"hits":0,"hit_rate":0,"plate_hits":[0,0,0,0]}` |

### 装甲板参数（`src/rm_auto_aim_sim/config/sim.yaml`）

```yaml
target_enabled: true
target_x/y/z: 5 / 0 / 0      # 旋转轴位置（米）
target_r1/r2: 0.6 / 0.6      # 板到轴的水平距离
target_h1/h2: 0.8 / 0.8      # 板相对轴的高度
target_tilt_deg: 15.0        # 板面外倾角
target_angular_speed: 0.0    # 旋转速度 rad/s（+ 为俯视逆时针）→ 练小陀螺改这里
target_color: "blue"         # red / blue
lighting_brightness: 0.135   # 场景亮度 0~3（当前偏暗，想亮改大）
camera_use_intrinsics: true  # 用真实内参（fx=1576.115 已填）
```

### RMUC 真实场地（可选，需要额外下载）

想用真实 RMUC 场地需要上游 `ling37luo/rmuc2026-mujoco` 场地包（约 1.25 GB 官方 STEP），
按 `src/rm_auto_aim_sim/docs/ARMOR_LAB.md` 第 1 节导入。**不装也能用默认装甲板场景。**

### 分支切换命令（如果以后要换回 main）

```bash
cd ~/RM_auto_aim_sim
git checkout main          # 切回 main
CONDA_PREFIX=~/mujoco_env bash build.sh   # 重新编译
```

---

## 十、接入我们的自瞄代码（已完成，直接用）

自瞄管线已桥接好，**检测器/跟踪器/云台控制器都是 RM_vision_HBUT 里的真实代码**。

### 一键启动（两个终端）

```bash
# 终端 1：MuJoCo 仿真器
~/RM_Simulation/mujoco_bringup.sh sim

# 终端 2：自瞄管线（检测→跟踪→云台控制→桥接）
~/RM_Simulation/mujoco_bringup.sh aim
```

**然后在 MuJoCo 窗口：`Auto Aim` → `Control mode` → `AUTO (ROS2)`**

之后就是完整闭环：仿真图像 → 你的检测器 → 你的跟踪器 → 你的云台控制器 →
桥接节点 → MuJoCo 云台自动瞄准 + 自动开火 → **HIT STATISTICS 面板显示命中率**。

### 数据流

```
MuJoCo (/image_raw 1280x1024 + /camera_info + TF world→odom→yaw_link→pitch_link→camera_optical_frame)
   ↓
armor_detector（真实，硬编码订阅 /image_raw + /camera_info，天然匹配）
   ↓ /detector/armors
armor_tracker（真实，target_frame = odom）
   ↓ /tracker/target
gimbal_controller（真实，shoot_speed=22 匹配仿真器弹速）
   ↓ control/gimbal_control
mujoco_bridge（`~/RM_Simulation/src/rm_sim/rm_sim/mujoco_bridge.py`）
   ↓ /gimbal/target_yaw, /gimbal/target_pitch, /gimbal/fire
MuJoCo 云台 + 弹丸物理 + 命中判定
```

### 对接中的三个关键点（都已处理）

1. **必须用仿真时间**：MuJoCo 发布 `/clock`，所有节点都要 `use_sim_time=true`，
   否则 tracker 的 TF 过滤器会报 "queue is full" 一直丢消息。
2. **target_frame 必须是 `odom`**：这个分支的 TF 树是
   `world → odom → yaw_link → pitch_link → camera_optical_frame`（**没有 base_link**）。
3. **枪口高度补偿**：gimbal_controller 假设枪口在坐标系原点，实际枪口在 odom 上方
   0.26 m，`mujoco_bridge` 里自动减去 `atan(0.26 / 距离)`（10 m 处约 1.5°，不补偿会打高）。

### 常见调整

```bash
# 检测阈值（默认 140）
ros2 param set /armor_detector binary_thres 120

# 装甲板颜色：目标当前是蓝色，detect_color 默认 0；若改成红色装甲板，改
#   ~/RM_Simulation/src/rm_sim/launch/mujoco_launch.py 里 detector_params['detect_color']
# 或运行时: ros2 param set /armor_detector detect_color 1

# 目标距离（太远检测不到）：改 ~/RM_auto_aim_sim/src/rm_auto_aim_sim/config/sim.yaml
#   target_x: -2.0   # 云台在 -5，所以距离约 3 m；改完重启仿真器
```

### 看命中率

MuJoCo 窗口右侧 **HIT STATISTICS** 面板：Fired / Armor hits / Hit rate / 四板计数 + 曲线。
也可以从 ROS 读：

```bash
ros2 topic echo /sim/statistics        # JSON: shots/hits/hit_rate/plate_hits
ros2 topic echo /sim/armor_hit_rate    # 0~1
```
