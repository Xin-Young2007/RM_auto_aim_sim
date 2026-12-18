# 能量机关（Power Rune）实现记录

> 状态：**已集成并验证**（2026-12-18，分支 `feat/rmuc-armor-lab`）。
> 用户指南见 `/home/twy/RM_Simulation/RUNE_GUIDE.md`；接口与语义以代码和本文为准。
> 规则依据：RMUC 2027 V1.0.0 §4.3.2.3（p54–56）、§5.6.3（p97–102）；视觉/反馈参考 Rust
> `at_vision_simulator`（`POWER.glb` + `src/robomaster/power_rune.rs`）与 Godot
> `dengzhihang520/rm_aim_sim`（2027 预设）。

## 1. 数据来源与模型提取

```
~/at_vision_simulator/src/assets/POWER.glb   (40 MB)   Rust 模拟器能量机关模型
tools/export_rune_mesh.py                     (可复现导出脚本)
src/rm_auto_aim_sim/scenes/rune_mesh/*.obj    (14 个 OBJ，共 8.4 MB)
```

`POWER.glb` 要点：
- 102 个节点、99 个 mesh、2 个材质：mat0 `BASE_MATERIAL`（暗色），mat1 `RED_EMISSION`（发光）。
- 结构是**平铺零件库**：`BASE`（底座/立柱/横梁）、`FACE_1`（红/小侧 49 节点）、`FACE_2`（蓝/大侧 49 节点）。
  本实现只取 FACE_1 几何、在 MuJoCo 中按 `rune_color` 重新着色（FACE_2 几何几乎相同）。
- 节点带旋转（`FACE_1_TARGET_i` 等），必须**应用全部节点 TRS**（`world = parent * node`，glTF Y-up）。
- 五个靶心构成半径 ≈0.6987 m 的五边形、间隔 72°；T1 靶心位于面局部 (0.303, −0.629, 0.003)，
  径向角 −64.294°。导出时把 T1 重新居中并按 −θ 旋到臂局部系（靶心在原点、+X 径向向外、+Y 切向、+Z 朝前），
  转子框 `FACE_1_BASE` 同样旋到 T1 对齐角，使 5 个臂体按 72° 摆放即与模型一致。

导出产物（`rune_mesh/`，单材质/文件、仅 `v`+`f`、保留右手缠绕，法线由 MuJoCo 重算）：

| 文件 | 顶点/三角 | 内容（臂局部系，除注明外）|
|---|---|---|
| `pedestal.obj` | — | 根 `BASE` 底座+立柱+横梁（面局部系；y 拉伸至底部 −2.6 m）|
| `rotor_frame.obj` | 最大 | `FACE_1_BASE` 五臂风车骨架（面局部系）|
| `target_disabled.obj` | — | T1 DISABLED 暗靶盘 Φ300（常显，共用 `rune_dark`）|
| `target_active.obj` | 7630 / 3826 | 待击打图案：3 条 20 mm 环带（r 15–35/55–75/115–135 mm）+4 辐条+中心 |
| `target_activated.obj` | 824 / 512 | 外圈（r 134.6–150.4 mm）|
| `target_completed.obj` | 791 / 512 | 中心小环（r 29.6–45.4 mm）|
| `padding.obj` | 18746 / 6366 | 靶板外框 382×372 mm（r 0.00–0.19 m 附近）|
| `legging_1.obj` | 30 / 11 | V 框+靠轮毂实心中轴（r 0.138–0.317 m，y ±0.199）|
| `legging_2.obj` / `legging_3.obj` | 24 / 32 | 中轴远端两段（r 0.315–0.408 / 0.404–0.524 m）|
| `arrows.obj` | 69 / 45 | 流水箭头纹（静态 chevron，r 0.183–0.492 m）|
| `r_padding.obj` / `r_powered.obj` / `r_unpowered.obj` | 692 / 100 / 100 | 中心 R 标识 Φ106（面局部 z≈0.17，不随转子转）|

合计 **250,445 顶点 / 87,988 三角 / 8.73 MB**；重新运行 `export_rune_mesh.py --out <tmp>` 与仓库文件逐字节一致
（2026-12-18 验证）。对原始 glTF 的唯一坐标修正是 R 字形沿面局部 +Z 平移 **1.0 mm**（原始与 R_PADDING 浮雕
共面会 z-fighting）；底座 y 拉伸因子 1.09968 使底面落在 −2.6 m。

## 2. 场景与材质（`scenes/rune.xml`、`scenes/lab.xml`）

对象命名（冻结，`RuneTarget` 按名字查找）：
- `rune_center`（mocap，默认 `pos="-1 0 2.6" quat="0.5 0.5 -0.5 -0.5"`：面局部 +Z→世界 −X（正对初始相机）、
  +Y→世界 +Z、+X→世界 −Y）→ 子树：
  - `rune_pedestal`（固定）：`rune_pedestal_mesh`（`rune_dark`，group 2）。世界 z 范围 [0, 2.888]（底座落地）。
  - `rune_hub`（固定）：`rune_r_padding`（暗）、`rune_r_powered`、`rune_r_unpowered`。不随转子旋转。
  - `rune_rotor`（hinge `rune_spin` 绕局部 +Z，无阻尼、微小惯量；由 `RuneTarget` 运动学驱动）：
    `rune_frame_mesh` + 5 个 `rune_arm_i`（`pos=(0.7cos72i°, 0.7sin72i°,0)`，`quat=Rz(72i°)`）。
  - 每个 `rune_arm_i`：`rune_t{i}_target_{disabled,active,activated,completed}`、`_padding`、
    `_legging_{1,2,3}`、`_arrows`、`_progress_{0..4}`（5 个盒体覆盖 `legging_1` 实心中轴，
    x=−0.5245..−0.3993、y=±0.0301、z=0.0135，位于 V 框/中轴前方避免 z-fighting）、
    碰撞圆柱 `rune_hitbox_{i}`（r=0.150、半高 0.010、`contype=1 conaffinity=2`、`group=3`、rgba 透明）。
- 材质：常显暗色机构共用 `rune_dark`（0.035/0.035/0.04，specular 0.3）；**67 个可切换 geom 各有独立材质**
  （`rune_mat_t{i}_{active,activated,completed,padding,legging_1,legging_2,legging_3,arrows,progress_0..4}` = 65 个
  + `rune_mat_r_powered` + `rune_mat_r_unpowered`），默认隐藏（alpha 0、emission 0），仅 `r_unpowered` 默认可见。
  `RuneTarget::BindObjects` 会校验 67 个切换材质不重复，否则启动抛错。
- 全部发光材质由 `RuneTarget` 通过 `geom_matid → mat_rgba / mat_emission` 驱动：
  可见 = 队伍色按 `light_whiteness` 混白 + alpha 1 + emission 1；隐藏 = alpha 0 + emission 0；
  R 未通电 = 深灰（0.34 + emission 0.35，§7.1 抬亮）；命中反馈无闪光（Rust 对齐，§7.2）。
- `lab.xml` 添加一次 `<include file="rune.xml" />`；`Engine` 在模型含 `rune_center` 时创建 `RuneTarget`。
- 几何/编译实测（`tests/check_rune_geometry.py`）：5 臂 r=0.7000 m、间隔 72.00°、法线 (−1,0,0)；
  碰撞圆柱 r=0.150 半高 0.010、位于靶心；靶盘实测 Φ300.0 mm（规则名义 Φ308/有效 Φ300）；
  `MjModel.from_xml_path(lab.xml)` 热缓存 0.06 s、冷启动 ≈0.5 s（目标 <1.5 s）。

## 3. 规则状态机（`src/rune.cpp`，`include/rm_auto_aim_sim/rune.hpp`）

状态：`inactive / activating / activated / failed`。`Advance(dt, data)` 由 `Engine::Step` 每物理步（0.5 ms）调用，
`HandleContact(event, data)` 由 `ProjectilePool` 命中回调在**同一物理步**内调用（先于 `Advance`），
因此命中灯效/计时在下一帧相机前就生效。计时用 `clock_`（仅 enabled 时推进）与绝对 deadline，容差 1e-9 s。

- 进入 `activating`（`EnterActivating`）：清空 progress/hits/rings/arm_hits/目标/增益（无黑屏/闪光状态）；
  `global_deadline = clock + 20`；大符抽取 `a∈[0.780,1.045]`、`ω∈[1.884,2.000]`（`b=2.090−a`）、`t=0`、
  `angle0=angle`；立即 `ChooseGroup()`（首组即时点亮）；小符 `detection_radius` 恒 0.150。
- `ChooseGroup`：小符从 `arm_hits[i]==0` 的臂中随机 1 个；大符从 5 臂随机 2 个不同臂（`PickArm` 不放回）；
  `target_deadline = clock + 2.5`。
- 接受命中（正面且径向 ≤ `DetectionRadius()`、activating、臂在 `targets_` 内）：
  `ring = clamp(11 − ceil(round(radial_mm)/15), 1, 10)`；`hits++`、`rings_`、实时 `average_ring_`、`arm_hits[arm]++`。
  **Rust 即时反馈**：小符：移除该臂、`progress++`，≥5 → `EnterActivated()`，否则**同瞬间** `ChooseGroup()`
  （下一未命中臂立即点亮；无黑屏）。大符：第一次命中（`!secondary_`）→ 移除该臂、`progress++`、`secondary_=true`、
  `target_deadline=∞`、`secondary_deadline=clock+1.0`（第 5 组同样给 1 s）；第二次命中（`secondary_`）→ 移除剩余臂、
  `secondary_=false`，`progress_≥5` → `EnterActivated()`，否则**同瞬间** `ChooseGroup()`（下一组立即点亮；无黑屏）。
- `Advance` 优先级：全局超时（`global_timeout`）→ 大符第二靶超时（`secondary_=false`；`progress_≥5` → `EnterActivated()`，
  否则 `ChooseGroup()` 立即下一组）→ 主窗口超时（`target_timeout`）→ 激活/失败停留结束（`EnterInactive`）。
  没有黑屏计时分支。
- `HandleContact` 判定顺序：`enabled` → 臂号有效 → **背面**（`dot(velocity, target_normal) ≥ 0` → `backside`，
  不进统计、不改状态）→ 径向 > `DetectionRadius()+1e-9` → `outside_detection`（计入 contacts/rejected，**不失败**）
  → 状态非 activating → `inactive/activated_state/failed_state` → 非点亮臂/已命中臂 → `wrong_blade`：
  `wrong_hit_fails=false`（默认）只 `rejected++`、`last_outcome="wrong_blade"`，**不改状态/目标/计时/视觉**；
  `wrong_hit_fails=true` 才 `EnterFailed("wrong_blade")`。否则接受。
- `EnterActivated`：`total_activations_++`；大符 `activation_count_++`；`UpdateBenefit()`（平均环与增益表）；
  停留 = `activated_hold>0 ? activated_hold : gain_duration`；`last_outcome="activated"`。
- `EnterFailed`：清空进度/命中/环/臂计数/目标/**增益**；`last_outcome=reason`；`ApplyVisuals()` 全灭；停留 `failed_hold` 后 `EnterInactive`。
- `EnterInactive`：清空进度/命中/环/臂计数/增益；保留 `last_outcome`；`auto_start` 时 `inactive_deadline=clock+delay`。
- `Configure`：校验后实时应用 center/heading/color/whiteness/auto_start/失败策略等；**不调用 `mj_setConst`**；
  仅在 `auto_start`/`inactive_delay` 变化时重置未激活计时；模式切换 → 重开一轮并把大符累计次数恢复为启动值；
  `settings.activation_count` 始终视为启动初值（运行中累计由 `activation_count_` 维护）。
- `Trigger`：任意状态立即重开一轮（保留 `activation_count_`/`total_activations_`）；`enabled=false` 时忽略。
- `Reset`：恢复启动配置（含初始方向模式/随机重抽）、累计次数与总次数、统计、状态、角度、时钟；
  不改 viewer 相机/外观。`ResetStatistics`：仅清 rune 会话统计（contacts/accepted/rejected/plate_hits），机制继续。
- `SetEnabled(false)`：`WritePose` 把 `rune_center` 停放到 (1000, 1000+10·mocapid, −1000)，材质全灭（含 R），
  `Advance` 直接返回（时钟/角度冻结）；重新启用恢复原姿态、材质与状态。
- 旋转：`WritePose` 写 `mocap_pos=center`、`mocap_quat=Rz(heading)·q0`、`qpos=remainder(angle,2π)`、`qvel=角速度`；
  大符 activating 用解析积分 `angle = angle0 + dir·(b·t + a/ω·(1−cos ωt))`，`activating_t_` 每步 +dt；
  其余状态 `angle += dir·π/3·dt`。`Snapshot` 额外暴露 `big_amplitude/big_omega/activating_time`。
- 碰撞统计：`contacts_` = enabled 时所有正面 rune 接触；`accepted_hits_` = 接受命中；`rejected_hits_` = 其余正面接触；
  `hit_rate = accepted/contacts`；背面/停用不计数。rune 命中**不计入**池的 `armor_hits_/plate_hits_/outpost_plate_hits_`。

增益表（`UpdateBenefit`）：大符 `duration = {30,35,40,45,50,60}[clamp(hits−5,0,5)]`；
`attack = avg≤7 ? 150 : (avg≤9 ? 200 : 300)`；`defense = avg≤9 ? 25 : 50`；
`cooling = avg≤3 ? 0 : (avg≤8 ? 2 : (avg≤9 ? 3 : 5))`；`experience = 750`。
小符固定 `45 s / 0 / 25 / 0 / 1200`。

## 4. 视觉映射（`RuneTarget::ApplyVisuals`，Rust 对齐）

**Rust 灯图**（`power_rune.rs::RuneVisual::apply` + `visibility.rs`）：高亮/待打靶 = `target_active` + `arrows`；
小符命中臂 = `target_activated` + `legging_1/2/3`；大符命中臂 = **仅 `legging_1`**（靶盘暗、无 `target_activated`、无闪光）；
已完成 = `target_completed` + `padding` + `legging_1/2/3` + `progress_0..4`；R 在 activating/activated 通电。
无黑屏、无闪光（`blackout` 恒 false、`flash_arm` 恒 −1，保留字段兼容）；命中臂若在后续大符组再次被点亮，高亮优先
（只显示 `target_active`+`arrows`，不显示历史 `legging_1`）。

| 状态 | 规则 |
|---|---|
| 未激活/失败/停用 | 全部切换材质灭；R 未通电（停用时连 R 也灭，且整机停放场外）|
| activating 高亮臂（`targets_` 非 −1）| `target_active+arrows`；`legging_1/2/3` 关（即使曾命中过；高亮优先）|
| 小符命中臂 | `target_activated` + `legging_1/2/3`（不亮 `padding`；无闪光；命中瞬间即亮，与下一靶同帧可见）|
| 大符命中臂 | **仅 `legging_1`**（V 框+实心中轴）；`target_activated`/`target_active`/`arrows`/`legging_2/3`/`padding` 不亮；无闪光 |
| 大符进度段 | 非高亮臂显示 `progress_0..display_progress−1`（`display = secondary ? progress−1 : progress`）；高亮臂隐藏（箭头占用中轴）|
| 大符第二靶窗口 | 剩余 1 靶保持 `target_active+arrows`；命中臂 `legging_1`；进度段仍为 `progress−1`；无黑屏/闪光 |
| 大符第二靶命中 / 1 s 到期 | 下一组 2 靶**同瞬间**点亮 `target_active+arrows`；进度段跳到新 `display_progress`；无黑屏空档 |
| 已激活 | 五臂 `target_completed+padding+legging_1/2/3+progress_0..4`；箭头/`target_active`/`target_activated` 灭；R 亮 |

设计说明：命中反馈完全按 Rust（`on_target_hit` 即时切组 + `RuneVisual::apply` 灯图）；2027 五组/双靶/最多 10 命中与
20 s 全局窗口保留（Rust Large 每条臂只激活一次、≤5 命中、20 s 每轮重置，见 RUNE_GUIDE §8.3）；错靶/重复命中默认宽容
（`rune_wrong_hit_fails=false`），`Strict rules` 可切回 2027 严格失败；进度段是本项目为规则“灯臂中部亮起约 1/5”
新增的 5 个盒体（POWER.glb 无此几何），与箭头同占中轴时优先箭头、进度段只在非高亮臂显示。详见 `RUNE_GUIDE.md` §5/§8。

## 5. 集成点（新增模块接入清单）

| 文件 | 改动 |
|---|---|
| `tools/export_rune_mesh.py` | POWER.glb → 14 OBJ（节点 TRS、T1 对齐、底座拉伸、R +1 mm、进度/箭头统计）|
| `scenes/rune.xml` / `scenes/rune_mesh/*` | 场景/材质/碰撞体（可独立加载）|
| `scenes/lab.xml` | `<include file="rune.xml" />` 一次 |
| `include/rm_auto_aim_sim/config_fields.def` | 17 个 `rune_*` 字段（`rune_enabled` 缺省 false，sim.yaml 为 true）|
| `src/config.cpp` | rune 参数校验（坐标/朝向/枚举/时长/seed/activation_count）|
| `include/rm_auto_aim_sim/rune.hpp` + `src/rune.cpp` | `RuneTarget` 状态机/视觉/统计/旋转 |
| `include/rm_auto_aim_sim/types.hpp` | `RuneState`、`RuneSnapshot`、`HitEvent.rune_*`、`StateFrame.rune(_enabled)` |
| `include/rm_auto_aim_sim/engine.hpp` + `src/engine.cpp` | `Rune()/RequestRuneTrigger()/TakeRuneTrigger()`；创建/SetEnabled/Apply/Advance/Reset/ResetStatistics/CopyRenderSettings 兼容；pool 命中回调 → `HandleContact` |
| `include/rm_auto_aim_sim/projectile_pool.hpp` + `src/projectile_pool.cpp` | `rune_hitbox_i` 映射、`target_type="rune"`、`velocity` 填充、`SetHitCallback`、rune 不计入 armor/outpost 统计 |
| `src/viewer_hooks.cpp` | POWER RUNE 面板（section 3）、10 行状态读数、HIT STATISTICS 两行、默认 Orbit 取景、`Restore YAML look` 混白、历史重置同步 |
| `src/ros_bridge.cpp` | `/sim/rune_enabled`(latched)、`/sim/rune_state`、`/sim/rune_hit`、`/sim/rune_trigger`、`/sim/statistics` 与 `/sim/projectile_hit` 追加字段 |
| `CMakeLists.txt` | `src/rune.cpp` + `aim_rune_tests`（`rune_mechanics`）+ render probe 扩展 |
| `config/sim.yaml` | rune 段（全部字段带行内注释）|
| `tests/rune_tests.cpp` | 机制/视觉/统计/真实弹丸/回归测试（61 KB）|
| `tests/render_probe.cpp` | `RunRuneRenderProbe`：24 张状态渲染 + 材质/像素/snapshot 断言 |
| `tests/run_render_test.py` | 追加 `RunRuneRenderProbe` 调用与 PNG 转换 |
| `tests/run_rune_render_test.py` / `check_rune_geometry.py` / `ros_rune_check.py` / `run_ros_case.sh` | 独立复现脚本（见 `RUNE_GUIDE.md` §9）|

`Engine::CopyRenderSettings` 已包含 `mat_rgba/mat_emission` 等数组，独立相机线程的模型副本会同步 rune 材质；
`RuneTarget` 不再使用 `mj_setConst`（全部几何 XML 定型），因此不会重置四板/前哨站关节角。

## 6. 测试与验证结果（2026-12-18；命中反馈重写后已复验）

- `bash build.sh`：**ctest 6/6 通过**——`gimbal_projectile_lifecycle`、`armor_target_statistics`、
  `outpost_mechanics_continuous_yaw`、`rune_mechanics`、`configuration_contract`、`bounded_camera_publication`。
- `rune_tests.cpp`（重写）：Rust 即时反馈（命中同瞬间下一组、无黑屏/无闪光，`blackout=false flash_arm=-1`）、
  小符命中臂外圈+三灯/下一靶同帧、大符命中臂仅 `legging_1`（`target_activated` 不亮）、1 s 第二靶窗口与显示进度滞后、
  第 5 组 10 命中与 9 命中两路径、重亮臂高亮优先、宽容错靶/重复命中（`TestForgivingWrongHits`：状态/目标/视觉不变、
  rejected++、last=wrong_blade，随后仍完成）、严格错靶与严格重复命中 → Failed、真实弹丸错靶忽略+下一发接受、
  环数/半径（150/105/60 mm 边界）、增益表、确定性、auto_start/Trigger/失败恢复/规则时长 hold、AimGimbalAt 等。
- 渲染探针 `tests/run_rune_render_test.py`：重写为 25 帧 + 逐项断言（无黑屏/闪光帧；小符同帧命中、大符 V 框 only、
  即时下一组、宽容重复/错靶、严格失败、红/停用/恢复、宽视角），全过；报告并入 `screenshots/rune_verification_report.txt`。
- ROS 端到端（`ROS_DOMAIN_ID=96`，真实弹丸）：`run_ros_case.sh big` 30/30、`small` 31/31（默认宽容：5 命中完成 +
  重复命中已命中臂忽略 + 错靶忽略，`rune_hits=5, contacts=7, rejected=2`）、`strict` 12/12（错靶/重复命中 → Failed）、
  `disabled` 8/8；`/sim/rune_hit`、`/sim/projectile_hit`、`/sim/statistics` 三处一致。
- Viewer 实拍：ui-ros task-7 干净取证（`rune_25`–`rune_34`）+ verify task-8 独立会话（`rune_46`–`rune_48`，small 宽容：
  命中帧 `progress=1 hits=1 targets=[1,-1]`；重复命中 `wrong_blade` 忽略后继续完成 5 命中，`rings=[9,8,7,8,8]`、
  `contacts=6 accepted=5 rejected=1`）；`rune_31` 读显 `Last: ignored hit`、无 Failed（对应用户反馈场景）。
- 既有回归：`run_render_test.py`（全部探针 + rune 段）通过；四板/前哨站 ctest 与各渲染探针在 rune 存在时全过；
  rune 命中不污染 armor/outpost 统计。
- 性能：模型编译 0.06 s（热）/≈0.5 s（冷）；render ceiling rune ON 1242 FPS vs OFF 1176 FPS；step 0.080 vs 0.079 ms；
  NVIDIA 环境 viewer 相机 149.96–150.1 FPS（llvmpipe 基线约 34–42 FPS，非回归）。

## 7. 踩坑记录

1. **`mj_setConst` 会重置 qpos/qvel**（历史坑）：旧实现曾导致 outpost 关节角被清零。现全部几何 XML 定型，
   运行时不调用 `mj_setConst`；`RuneTarget` 只写 mocap/qpos/qvel/材质。
2. **POWER.glb 是平铺零件库 + 节点旋转**：必须应用全部节点 TRS；T1 要重新居中/旋转；否则只有 1 个靶面朝前。
3. **glTF Y-up → MuJoCo Z-up**：符面在 XY 平面（法线 +Z）不转；底座 BASE 单独处理并拉伸落地。
4. **MuJoCo 网格自动惯性系**：编译器把 mesh 顶点转到自动惯性主轴（`mesh_pos/mesh_quat`），
   用 Python 读 `model.mesh_vert` 做局部坐标检查会被误导；布局/尺寸以 OBJ 或渲染为准。
5. **可切换材质必须唯一**：67 个切换 geom 各用独立材质，`BindObjects` 会检查；常显机构用 `rune_dark`/`rune_dark_plate`（§7.1），绝非切换材质。
6. **R 字形 z-fighting**：导出时 +1.0 mm 前移。
7. **UI 索引/宽度**：section/item 索引全部常量（`kRun*`），改 section 顺序不再漏项；1280×720 下 STATIC 值列
   实际仅约 21 字符，读数每行需 ≤20 字符（超长会被截断）。
8. **自由相机 azimuth**：205° 拍背面、25° 拍正面 3/4（`RunRuneRenderProbe` 宽视角用 25°）；viewer Orbit 用
   `azimuth = heading`。
9. **Gimbal 视角看不见符（已修）**：符心 2.6 m、云台 0.65 m、4 m 距离 → 平视时仰角 22°（半视场约 18°），必须抬头；
   且初版常显材质 0.035 在暗天空下近乎纯黑。修复：材质抬亮（§7.1）+ `Aim at rune` + 可降 Height；
   暗场相机未激活/失败仍零发光（`bright=0/glow=0`），并非“纯黑无像素”：抬亮后非黑像素 71.7k→363.3k、均值 1.78→11.91，
   但都低于 140 亮度阈值。亮场景下机身偏浅灰。
10. **ROS 多进程串扰**：默认 `ROS_DOMAIN_ID=0` 下多个仿真的 `/sim/rune_state`、`/sim/rune_hit`、`/sim/statistics`
    会混流（每个仿真的 `shot_id` 都从 1 开始，易误判“重号事件”）。所有 ROS 验收用独立 domain（脚本默认 93）。
11. **手动连发/重复命中与 Strict rules**：默认 `rune_wrong_hit_fails=false`（Rust `FUNNY=true`）——15 Hz 连发第二发
    打在同一已命中臂上只产生 `wrong_blade`（UI `Last: ignored hit`），状态/灯效/计时不变、不失败；只有勾上 **Strict rules**
    （`true`）才立即 Failed。用户反馈的“手动打中之后反馈不对/整轮 Failed”即旧默认 strict + 旧 200 ms 黑屏/闪光所致（§7.2）。
12. **20 s 全局超时为安全网**：实时 2000 Hz 下，未命中会先触发 2.5 s 主超时；无黑屏后满命中流程最多 17.5 s < 20 s，
    因此实时运行观察不到 `global_timeout`（仅单步大 dt/未来时序变化才会触发；`rune_mechanics` 用单步 20.5 s 覆盖）。
    注意 20 s 从进入 activating 起算、换组**不**重置（Rust 每轮重建 20 s，见 RUNE_GUIDE §8.3）。
13. **弹丸首接触统计**：`projectile_hit_lifetime: 2.0` 使已命中弹丸继续参与碰撞 2 s，但每发只产生一次 `HitEvent`
    （`slot.hit_time` 守卫）；不要据此误判重复命中。
14. **`blackout` / `flash_arm` 是兼容字段**：Rust 对齐后恒为 `false` / `-1`；ROS 消费方不要再用它们做“黑屏/闪光”判断。
    旧 contract/探针里的黑屏帧、闪光帧、+0.60 混白断言已删除（§7.2）。
15. **宽容错靶也要记 rejected**：`wrong_blade` 默认不改状态，但 `contacts++`、`rejected++`、`last_outcome="wrong_blade"`，
    `/sim/rune_hit` 与 `/sim/projectile_hit` 照常发布（`rune_hit=false, ring=0`）；`rune_rate=accepted/contacts` 会因错靶下降。
16. **第二靶窗口期间 `targets[0]` 可能为 −1**：剩余靶可在任一槽（如 `[-1, 4]`），消费方/测试应取非 −1 项；
    `target_remaining=0` 而 `secondary_remaining>0`；小符不会重新点亮已命中臂。

## 7.1 跟进版（2026-12-18 晚）：Gimbal 可见性、位置滑条与 Aim at rune

用户反馈：Gimbal 视角里能量机关太黑/看不见；希望像四板/前哨站一样有红蓝、易调距离和大小符切换。
诊断与改动（Lead 定稿、verify 独立复验）：

1. **常显机构材质抬亮**（`scenes/rune.xml`）：
   - `rune_dark`: rgba **0.24 0.24 0.27**、emission **0.40**、specular 0.3（底座/立柱/横梁/风车骨架）；
   - 新增 `rune_dark_plate`: rgba **0.32 0.32 0.36**、emission **0.40**（未点亮靶盘 `rune_t*_target_disabled` + R 底板 `rune_r_padding`）；
   - `RuneTarget::SetMaterial(!glow)`（R 未通电）：rgb **0.34**、emission **0.35**（原 0.05/0）。
   - 原 0.035/0.05 无自发光，在暗天空 + Scene light 0.285 下近乎纯黑，Gimbal 视角未激活/失败完全不可见；
     0.40 低于 HDR Shader 灯条阈值 0.5，所以暗场相机 `/image_raw` 的 `bright=0/glow=0` 断言不变
     （实测未激活非黑像素 71,719→363,286、均值 1.78→11.91；激活 blue glow 97,764→103,941）。亮场景会略偏浅灰，属可读性取向。
2. **`Engine::AimGimbalAt(world_point)` + `CommandMailbox::ClearAngleCommands()`**（`engine.hpp/.cpp`）：
   固定运动链 `base(mocap)→yaw→pitch→camera_body→camera` 下迭代 6 次解 yaw/pitch（`camera_body+camera` 局部偏移和、
   `Ry(−pitch)` 旋转），写入 `target_pitch_/target_yaw_`（受 pitch 限位与 yaw 连续/限位约束）；随后清空 mailbox 的
   旧角度锁存（AUTO 下避免被过期 ROS 命令拉回，下一条新命令再接管）。`rune_tests.cpp` 增加 `TestAimGimbalAt`
   （pitch∈(0.30,0.55)、|yaw|<0.02、光轴与符心夹角 <0.01 rad）。实测默认场景（`ros2 topic echo /gimbal/pitch`）：
   **pitch 0 → 0.381327 rad (21.85°)**、yaw 0.0，约 0.1 s 收敛。该值是相机光轴对准符心的解析解（相机在俯仰轴前上方
   0.14+0.04 m、高 0.08 m），**不是 0.42**——0.42 是枪口弹道粗略估计；ui-ros 与 Lead 独立测得同值。
3. **UI 重排**（`viewer_hooks.cpp`）：section 顺序改为 0 AUTO AIM LAB、**1 POWER RUNE**、2 ARMOR、3 OUTPOST、
   4 CAMERA/LIGHT、5 HIT STATISTICS、6 PERFORMANCE（常量 `kControlSection…kPerformanceSection`，item 常量同步重编）；
   POWER RUNE 17 项：Center XYZ、Distance/Lateral/Height、Heading、Size、Color、Direction、Restart run、Reset rune、
   **Aim at rune**、LED white mix、Auto start、Strict rules、State、Geometry、Enabled。
   位置滑条基准 = 云台底座：`Distance=center.x−base.x`(1–10)、`Lateral=center.y−base.y`(−6..6)、`Height=center.z`(0.3–4.5)；
   拖滑条 → `center = 当前 base + (d,l,h)`；改 Center XYZ/其它项/Reset/viewer 重置后 `SyncRunePositionFromCenter`
   按 `center−base` 回写；WASD 移动底座不拖动符。Aim 按钮调用 `AimGimbalAt(Settings().center)`，不改 rune 状态/模式/开火。
4. **复验**：ctest 6/6；`run_rune_render_test.py` 24 状态断言全过（暗场 `bright=0/glow=0` 保持、未激活/失败非黑像素大增）；
   `run_render_test.py`（全部既有探针 + rune 段）通过；viewer Gimbal/Orbit 截图（现编号 rune_35–rune_44，命中反馈另见 rune_25–rune_34/46–48）；XTest 实测
   Aim at rune（MANUAL：pitch 0→0.381327 rad、yaw 0，画面 Pitch 0.381；AUTO 由 Lead 测试：先发旧 `/gimbal/target_pitch`
   再点 Aim 仍收敛，新命令可接管）、
   Color Red/Blue、Size Small/Big、Height 滑条降到 ~1.7 平视可见、Center XYZ↔滑条同步、Reset/Restart/Enabled。
5. **局限**：Aim 只对准符心（不预测旋转/弹道）；AUTO 下点 Aim 会清掉旧的角度锁存命令；滑条是相对底座量，
   底座移动后需一次 rune 编辑/Reset 才刷新显示；抬亮材质在亮场景偏浅灰。

## 7.2 命中反馈重写（2026-12-18 晚，Rust 对齐；Lead 改核心、verify 复验）

用户反馈：“击打逻辑不太对……手动打中之后反馈效果机制不对……去看看 rust 里面的打中机制是咋写的，然后把 mujoco 里面的改对”。
Lead 对照 `at_vision_simulator/src/robomaster/power_rune.rs`（`on_target_hit`、`RuneVisual::apply`、`visibility.rs`、`FUNNY=true`）重写核心：

1. **移除 200 ms 黑屏**：`StartBlackout/kBlackout/Pending` 删除；`snapshot.blackout` 恒 `false`；命中后没有暗场空档
   （小符命中即点亮下一未命中臂；大符第二靶命中/1 s 到期即点亮下一组）。
2. **移除 0.15 s 命中闪光**：`kHitFlash/flash_arm_/whiteness +0.60` 删除；`snapshot.flash_arm` 恒 `-1`。
3. **即时下一组**：接受命中同瞬间 `ChooseGroup()`；大符第一靶命中后剩余靶保持并开 1 s 第二靶窗口，
   第二靶命中或 1 s 到期后立即下一组；第 5 组仍保留 1 s 窗口（10 命中 / 9 命中两条路径、增益表不变）；
   20 s 全局窗口从进入 activating 起算。
4. **精确 Rust 灯图**（`ApplyVisuals`）：高亮 = `target_active+arrows`；小符命中臂 = `target_activated+legging_1/2/3`；
   大符命中臂 = **仅 `legging_1`**（`target_activated` 不亮、靶盘暗）；完成 = `target_completed+padding+legging_1/2/3`+进度；
   R 在 activating/activated 通电；大符重亮已命中臂 = 高亮优先（只显示待打靶图案+箭头，不亮历史 `legging_1`）。
5. **宽容错靶默认**：`rune_wrong_hit_fails` 默认 `false`（`config_fields.def` + `sim.yaml`，原默认 `true`）；
   错靶/重复命中 → `wrong_blade`、`rejected++`、`last_outcome=wrong_blade`、无状态/视觉变化、不失败；
   `Strict rules=true` 仍严格失败。UI 读显 `ShortOutcome`：宽容 `wrong_blade` → `ignored hit`，严格失败 → `wrong target`；
   状态行去掉黑屏 `*`、Det 行去掉闪光臂（`viewer_hooks.cpp`，ui-ros task-7）。
6. **测试/探针/脚本**：`rune_tests.cpp` 重写（含 `TestForgivingWrongHits`、严格失败、9/10 命中、即时切组、重亮、真实弹丸错靶忽略+下一发接受）；
   `render_probe.cpp` 重写为 25 帧（无黑屏/闪光帧，含小符同帧命中、大符 V 框 only、即时下一组、宽容重复/错靶、严格失败）；
   `ros_rune_check.py`/`run_ros_case.sh` 增 `strict` 模式，`small` 改宽容（重复/错靶忽略后仍完成 5 命中）。
7. **Rust vs 2027 保留差异**（RUNE_GUIDE §8.2/§8.3）：Rust Large 每条臂只激活一次（≤5 命中完成）、20 s 每轮重置、
   `accurate=true` 错靶计入命中统计；本实现保留 2027 五组双靶/最多 10 命中、20 s 全局从进入 activating 起算、错靶只进 rejected。
8. **复验**（verify）：ctest 6/6；`run_rune_render_test.py` 25 帧全过；`run_render_test.py` 全过；ROS big/small/strict/disabled 全过；
   viewer 实测手动打符命中帧（小符命中臂+下一靶同帧）与重复命中忽略帧（`Last: ignored hit`，仍 Activating）见 RUNE_GUIDE §9.1/§9.2。

## 8. 已知简化与后续可做

- 只实现 2027 规则；无 2025 兼容。
- 静态 chevron 箭头（Rust 同款无滚动）；无音效；无 0–50 mm 机构下坠；不模拟红蓝双侧共轴反转。
- 单台可配置颜色/方向的能量机关；比赛赛程/机会经济、增益对队友/建筑的实际作用不模拟（仅记录/发布）。
- 靶盘实测 Φ300（POWER.glb 原始）而非名义 Φ308；命中/检测口径为 Φ300。
- 自瞄栈尚无能量机关检测/跟踪模型；提供 `/sim/rune_state`、`/sim/rune_hit` 供后续接入。
- 未在官方 RMUC 场地包（`field_xml`）下验证摆放/遮挡；未做数分钟级长稳/内存压力测试。
- `activation_count` 运行中可 >2（累计语义），`rune_activation_count` 初值/Reset/切换大小符限 0..2。
