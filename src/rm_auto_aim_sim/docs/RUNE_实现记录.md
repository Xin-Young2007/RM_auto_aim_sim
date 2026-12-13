# 能量机关（Power Rune）实现记录

> 状态：**代码已回退**，本文档保留实现方法与踩坑记录，以后需要时可按文末方式恢复。

## 一、数据来源

```
~/at_vision_simulator/                     Rust + Bevy 模拟器
└── src/assets/
    ├── POWER.glb    (40 MB)   能量机关模型（Blender 导出，glTF 2.0）
    ├── vehicle.glb  (72 MB)   车辆模型（未挖掘）
    └── GROUND_DISPLAY.glb
```

`POWER.glb` 结构：
- 102 个节点、99 个 mesh、2 个材质
- 材质 0 = `BASE_MATERIAL`（黑 `0.014,0.014,0.014`）
- 材质 1 = `RED_EMISSION`（黑底 + 红色自发光 `1,0.005,0.005`）
- 节点名规律：`BASE` / `FACE_{1,2}_...` / `FACE_{i}_TARGET_{1..5}_{STATE}`

## 二、关键发现（重要，避免重复踩坑）

### 1. 这是「零件库」，不是装配好的场景

- 102 个节点**平铺**，没有父子层级
- `FACE_1` 和 `FACE_2` 是两套完整的五臂零件（各 49 个 mesh）
- 五个 `TARGET_1..5` 的位置构成五边形（半径≈0.7 m），但**不在同一平面**，
  且各自绕局部 Y 轴倾斜约 60°
- Rust 侧靠 `insert_all_child` + 按名字查找（`FACE_{i}_R_POWERED` 等）在运行时组装

**直接整模搬到 MuJoCo 的实测结果**：五臂风车结构可见，但 **5 个靶里只有 1 个露出发光环**
（其余因倾斜转到背面）。

### 2. 单个靶的网格是居中的

`FACE_1_TARGET_1_ACTIVE` 的顶点**已经相对靶心**：
- 中心 ≈ (0, 0, 0)
- 半径 0.008 ~ 0.148（Φ296 ≈ 有效检测 Φ300）✓
- 所以复制 5 份、按五边形摆放即可，不需要做 translation 补偿

### 3. 发光部分是立体灯罩，需要压扁

- `TARGET_1_ACTIVE` 的材质 1（发光）：7630 顶点，**z 厚度 0.204 m**
- MuJoCo 里用 `<mesh scale="1 1 0.15">` 压到 ~0.03 m

### 4. 各状态 mesh 的顶点数（FACE_1_TARGET_1）

| mesh | 顶点 | 说明 |
|---|---|---|
| `TARGET_1_ACTIVE` | mat1=7630, mat0=18169 | **点亮状态**：发光环带 + 靶面 |
| `TARGET_1_ACTIVATED` | mat0=430, mat1=824 | 已激活（环数灯效）|
| `TARGET_1_COMPLETED` | mat0=1217, mat1=791 | 完成 |
| `TARGET_1_DISABLED` | mat0=1081 | 未点亮（纯黑靶面）|
| `TARGET_1_PADDING` | mat1=18746 | 底板 |
| `TARGET_1_LEGGING_1/2/3` | mat1=24~32 | 进度灯 |
| `R_POWERED` / `R_UNPOWERED` | 100 | 中心 R 标识 |

## 三、提取方法（脚本见 `tools/export_rune_mesh.py`）

GLB 是 glTF 2.0 二进制：
```
[12 字节 header: magic, version, length]
[chunk 0: length(4) + type(4) + JSON]
[chunk 1: length(4) + type(4) + BIN]
```

解析步骤：
1. 读 JSON chunk 拿到 `nodes` / `meshes` / `accessors` / `bufferViews` / `materials`
2. 从 `accessor` → `bufferView` → BIN chunk 读 `POSITION`（VEC3 f32）和 `indices`（SCALAR u16/u32）
3. 按 `primitive.material` 拆分（同一 mesh 可能含发光和黑色两个 primitive）
4. **丢弃节点 rotation**（否则靶面倾斜 60°，从正面看是椭圆）
5. 导出 OBJ（`v` + `f`）

产出：
- `ring_glow.obj`：7630 顶点，三条 20 mm 宽同心环带 + 中心 R 标识（Φ296）
- `plate_dark.obj`：1081 顶点，黑色靶面底板（Φ300）

## 四、当时采用的最终方案

**手绘五臂结构 + 原模型的靶面图案**：

- 五臂/靶座/中心轮毂：MuJoCo 基本几何（box + cylinder）手工搭建，
  这样可以精确控制半径（0.7 m）、72° 间隔、朝向
- 靶面图案：用从 `POWER.glb` 提取的 `ring_glow.obj` + `plate_dark.obj`，复制 5 份
- 效果：靶面上有原模型的三圈环带纹理（带缺口的真实图案），比纯同心圆更像真机

**规则参数**（来自 `dengzhihang520/rm_aim_sim` 的 `docs/power_rune.md`）：

| 项目 | 数值 |
|---|---|
| 五臂 | 等分 72° |
| 靶心旋转半径 | 700 mm |
| 圆靶直径 | 308 mm（有效检测 Φ300）|
| 中心 R 标识 | Φ106 mm |
| 三圈灯带 | 半径 15–35 / 55–75 / 115–135 mm（宽 20 mm）|
| 小符转速 | π/3 rad/s ≈ 1.047（匀速）|
| 大符转速 | `a·sin(ωt)+b`，a∈[0.780,1.045]、ω∈[1.884,2.000]、b=2.090−a |
| 大符角度 | `angle(t) = angle0 + b·t + (a/ω)(1−cos(ωt))` |
| 符心高度 | 2.6 m |

## 五、踩过的坑（以后加任何目标模块都会遇到）

### 1. `mj_setConst` 会重置 qpos/qvel ⚠️ 最坑

`RuneTarget::Configure` 里调 `mj_setConst(model_, data_)` 会把**整个 data 的
qpos/qvel 重置到 qpos0/0**，把场景里四板、前哨站的关节角一起清零
（表现：outpost 的 `outpost_spin` 从 0.37 rad 变 0，ctest 直接失败）。

**正确做法**：调用前后备份/恢复
```cpp
std::vector<mjtNum> qpos_backup(data->qpos, data->qpos + model_->nq);
std::vector<mjtNum> qvel_backup(data->qvel, data->qvel + model_->nv);
const mjStatistic statistics = model_->stat;
mj_setConst(model_, data);
std::copy(qpos_backup.begin(), qpos_backup.end(), data->qpos);
std::copy(qvel_backup.begin(), qvel_backup.end(), data->qvel);
model_->stat = statistics;
```

### 2. glTF 是 Y-up，MuJoCo 是 Z-up

- **底座**（`BASE`）高度在 glTF 的 Y 轴 → 需要转：`(x,y,z) → (x,-z,y)`
- **符面**（五臂/靶）本身在 glTF 的 **XY 平面**（法线 Z）→ **不要转**，
  转了反而把符面立成 XZ 平面
- 两者要分别处理，不能一刀切

### 3. MuJoCo 的 UI 字体只支持 ASCII

`mjMAXUINAME = 40` 字节，字体是内置 `mjFONT_NORMAL/SHADOW/BIG`（ASCII 32–126），
**没有** `mjr_setFont` 之类的自定义字体接口，pip 装的又是预编译库。
写入 UTF-8 中文**不崩溃但显示乱码**，所以模拟器 UI 只能保持英文。

### 4. 新增目标模块的接入点清单

加一个新模块（类似 rune）需要改这些地方：

| 文件 | 改动 |
|---|---|
| `scenes/xxx.xml` | 模型（含 `<asset>` 材质）|
| `scenes/lab.xml` | `<include file="xxx.xml" />` |
| `include/rm_auto_aim_sim/config_fields.def` | `xxx_enabled` 等配置字段（X-macro）|
| `src/config.cpp` | 参数校验 `require(...)` |
| `include/rm_auto_aim_sim/xxx.hpp` + `src/xxx.cpp` | 目标类（Configure/Apply/Advance/Reset/SetEnabled）|
| `include/rm_auto_aim_sim/engine.hpp` | `#include`、`XxxTarget* Xxx()`、成员 |
| `src/engine.cpp` | 创建/Reset/Apply/Advance + `StateFrame.xxx_enabled` |
| `include/rm_auto_aim_sim/types.hpp` | `StateFrame` 加 `bool xxx_enabled` |
| `src/viewer_hooks.cpp` | UI 面板 + `kXxxEnabledItem` 索引 + 事件处理 + 灰显循环 |
| `src/ros_bridge.cpp` | `/sim/xxx_enabled` latched 发布 |
| `CMakeLists.txt` | `aim_core` 源文件列表 |
| `config/sim.yaml` | 配置段 |

## 六、如何恢复

代码在 git 历史里（分支 `feat/rmuc-armor-lab`）：

```
e450179  feat(rune): 靶面图案改用 Rust 模拟器 POWER.glb 的原始发光环带
daf72c9  feat(rune): 补齐连接臂、靶座、中心轮毂
efced32  feat: 新增能量机关（Power Rune）模型，独立 enable 开关
```

恢复方式（任选）：

```bash
# 只恢复文件
git checkout e450179 -- \
  src/rm_auto_aim_sim/scenes/rune.xml \
  src/rm_auto_aim_sim/scenes/rune_mesh/ \
  src/rm_auto_aim_sim/include/rm_auto_aim_sim/rune.hpp \
  src/rm_auto_aim_sim/src/rune.cpp \
  tools/export_rune_mesh.py

# 然后把下面这些地方重新接上（回退时已撤销）：
#   lab.xml 的 include、config_fields.def 的 rune_* 字段、config.cpp 校验、
#   engine.hpp/cpp 的 rune_ 成员、types.hpp 的 rune_enabled、
#   viewer_hooks.cpp 的 POWER RUNE 面板、ros_bridge.cpp 的 /sim/rune_enabled、
#   CMakeLists.txt 的 src/rune.cpp、sim.yaml 的 rune 段
```

**注意**：`rune_mesh/*.obj` 是从 `POWER.glb` **生成**的，不是手写资产。
重新生成：
```bash
# 把 tools/export_rune_mesh.py 里的 SRC 指向 POWER.glb，然后
python3 tools/export_rune_mesh.py
# 产出 ring_glow.obj / plate_dark.obj 到脚本同目录
```

## 七、没做的事（如果以后要继续）

- 原模型五臂是立体零件库，没做运行时组装（需要复刻 Rust 的 `insert_all_child` 逻辑）
- 没做「流水箭头」动画和灯效状态机（待击打/命中/完成/进度）
- 没做「小符/大符」的规则状态机（只做了转速差异：匀速 vs 正弦）
- `vehicle.glb`（72 MB）没挖，里面可能有前哨站/装甲车模型
