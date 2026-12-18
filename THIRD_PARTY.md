# Third-party sources

The integration reference was read from `Spaaaace-yyj/RM_Dron_mujoco_sim`, commit
`7536db08450ad63586081d622386fdb3c4bd186f` (main, accessed 2026-10-13).

`src/rm_auto_aim_sim/third_party/simulate` contains the MuJoCo 3.3.7 official
simulate viewer sources distributed in that reference. Copyright and Apache-2.0
headers are preserved; the license is in `third_party/MUJOCO_LICENSE`.

Application changes remove the drone-specific hooks, add the Auto Aim menu and
input hooks, route paused single-step through Engine, prevent live model replacement,
and expose the GLFW window for application key polling. New simulation, camera,
projectile and ROS2 modules are separate from the viewer.

`third_party/lodepng` is the reference's vendored LodePNG encoder/decoder. Its zlib
license and attribution are embedded in lodepng.cpp/lodepng.h; those files are unmodified.

MuJoCo, GLFW, yaml-cpp and ROS2 are linked dependencies installed by the user;
their binaries are not included in this source archive.

## 装甲板与场地

- 装甲外观来自用户上传的 `mujoco_models.zip` 中 `rm21_armor_module`；
  使用的原文件与来源说明位于 `scenes/armor/README.md`。
- RMUC 接口参考 https://github.com/ling37luo/rmuc2026-mujoco ，验证版本
  `3db8efe6ebd478c1a6da42aaa4e2323c26129b8a`。本仓库仅实现导入接口，
  不包含官方 STEP/PDF 或派生场地资产；遵循上游 `ASSET_POLICY.md`。

## 能量机关（Power Rune）

- 外观模型来自本地 Rust/Bevy 模拟器 `at_vision_simulator`（`Blackjack200/at_vision_simulator`，
  AGPL-3.0）的 `src/assets/POWER.glb`（FACE_1 一侧）。`tools/export_rune_mesh.py`
  仅在本地把该 glTF 的节点变换与材质拆分成 `scenes/rune_mesh/*.obj`，未复制 Rust 源码；
  派生网格沿用源模型的外观设计，版权归原作者/原赛事素材权利人所有。
- 2027 规则参数与机制参考 RMUC 2027 规则手册 V1.0.0 §4.3.2.3 / §5.6.3，以及
  `dengzhihang520/rm_aim_sim`（Godot，MIT）的 `docs/power_rune.md` 与
  `scripts/power_rune.gd`（仅作为 2027 行为与灯效语义的对照，未复制其代码或网格）。
- 规则原文与品牌标识版权归 DJI / RoboMaster；规则引用不代表官方认证。
