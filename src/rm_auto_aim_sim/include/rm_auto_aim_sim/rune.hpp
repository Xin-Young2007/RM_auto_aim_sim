#pragma once

#include <mujoco/mujoco.h>

#include <array>

#include "rm_auto_aim_sim/config.hpp"

namespace rm_auto_aim_sim {

// 能量机关（Power Rune）。
//
// 几何（依据 RMUC 规则 / 参考实现 docs/power_rune.md）：
//   五臂等分、间隔 72°，靶心旋转半径 700 mm；
//   圆靶直径 308 mm，有效检测直径 300 mm，中心 R 标识直径 106 mm；
//   三条 20 mm 宽同心环带（半径 15-35 / 55-75 / 115-135 mm）。
//
// 运动：
//   小符：匀速 π/3 rad/s，方向由 angular_speed 的符号决定；
//   大符：角速度 a*sin(omega*t)+b，其中 a∈[0.780,1.045]、omega∈[1.884,2.000]、
//         b = 2.090 - a。角度按公式解析积分：
//           angle(t) = angle0 + b*t + (a/omega)*(1 - cos(omega*t))
//         其对时间的导数正好是 b + a*sin(omega*t)。
//
// 符面朝向：局部 +Z 是符面法线，默认指向世界 -X（朝初始相机）。
// heading 绕世界 Z 轴旋转整个符面。
struct RuneSettings {
  std::array<double, 3> center{4, 0, 2.6};
  double heading = 0;                                  // 符面朝向 [rad]
  double angular_speed = mjPI / 3;                     // 小符匀速 [rad/s]
  double angle = 0;                                    // 当前旋转角 [rad]
  bool big = false;                                    // true = 大符（正弦）
  double a = 1.0;                                      // 大符正弦幅值
  double omega = 2.0;                                  // 大符正弦频率
  int color = 0;                                       // 0 red, 1 blue
  double light_whiteness = 0.06;
  // 大符积分用的基准角与起点时刻
  double angle0 = 0;
  double t = 0;
};

class RuneTarget {
 public:
  RuneTarget(const Config& config, mjModel* model);

  const RuneSettings& Settings() const { return settings_; }
  void Configure(const RuneSettings& value, mjData* data);
  void Apply(mjData* data);
  void Advance(double dt, mjData* data);
  void Reset(mjData* data);

  bool Enabled() const { return enabled_; }
  void SetEnabled(bool enabled, mjData* data);

  // 当前瞬时角速度（小符恒定；大符由正弦公式给出）[rad/s]
  double AngularSpeed() const;

 private:
  void ApplyLampMaterial();
  void ApplyHeading(mjData* data);

  bool enabled_ = false;
  int plate_count_ = 5;
  mjModel* model_;
  RuneSettings settings_, initial_;
  int center_mocap_, qpos_, dof_, material_;
  std::array<int, 5> bodies_{};
};

}  // namespace rm_auto_aim_sim
