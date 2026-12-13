#include "rm_auto_aim_sim/rune.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <vector>

namespace rm_auto_aim_sim {
namespace {
int Id(const mjModel* model, mjtObj type, const std::string& name) {
  const int id = mj_name2id(model, type, name.c_str());
  if (id < 0) throw std::runtime_error("Rune object missing: " + name);
  return id;
}
// 局部 +Z（符面法线）转到世界 -X，即 heading==0 时正对初始相机。
constexpr double kHalfSqrt2 = 0.7071067811865476;
}  // namespace

RuneTarget::RuneTarget(const Config& config, mjModel* model) : model_(model) {
  const int rune_body = Id(model, mjOBJ_BODY, "rune_center");
  center_mocap_ = model->body_mocapid[rune_body];
  if (center_mocap_ < 0 || center_mocap_ >= model->nmocap)
    throw std::runtime_error("rune_center must be a mocap body (mocapid invalid)");
  const int joint = Id(model, mjOBJ_JOINT, "rune_spin");
  qpos_ = model->jnt_qposadr[joint];
  dof_ = model->jnt_dofadr[joint];
  material_ = Id(model, mjOBJ_MATERIAL, "rune_glow");
  for (int i = 0; i < plate_count_; ++i)
    bodies_[i] = Id(model, mjOBJ_BODY, "rune_" + std::to_string(i));

  settings_.center = {config.rune_x, config.rune_y, config.rune_z};
  settings_.heading = config.rune_heading;
  settings_.big = config.rune_size == "big";
  settings_.angular_speed = config.rune_angular_speed;
  settings_.angle = config.rune_initial_angle;
  settings_.color = config.rune_color == "blue" ? 1 : 0;
  settings_.light_whiteness = config.rune_light_whiteness;
  settings_.a = config.rune_big_amplitude;
  settings_.omega = config.rune_big_frequency;
  settings_.angle0 = settings_.angle;
  settings_.t = 0;
  initial_ = settings_;
}

double RuneTarget::AngularSpeed() const {
  if (!settings_.big) return settings_.angular_speed;
  const double b = 2.090 - settings_.a;
  return settings_.a * std::sin(settings_.omega * settings_.t) + b;
}

void RuneTarget::Configure(const RuneSettings& value, mjData* data) {
  for (double x : value.center)
    if (!std::isfinite(x)) throw std::runtime_error("Rune XYZ invalid");
  if (!std::isfinite(value.heading) || std::abs(value.heading) > mjPI + 1e-9 ||
      !std::isfinite(value.angular_speed) || std::abs(value.angular_speed) > 30 ||
      !std::isfinite(value.angle) || value.color < 0 || value.color > 1 ||
      !std::isfinite(value.light_whiteness) || value.light_whiteness < 0 ||
      value.light_whiteness > 1)
    throw std::runtime_error("Rune settings out of range");
  if (value.big &&
      (!std::isfinite(value.a) || value.a < 0.5 || value.a > 1.5 ||
       !std::isfinite(value.omega) || value.omega < 0.5 || value.omega > 4.0))
    throw std::runtime_error("Rune big-rune sine parameters out of range");

  // 保留正弦运动的相位：运行中调参数不应该把符打回原点重来。
  const double keep_t = settings_.t;
  const double keep_angle0 = settings_.angle0;
  settings_ = value;
  settings_.t = keep_t;
  settings_.angle0 = keep_angle0;
  if (settings_.big) {
    settings_.a = std::clamp(value.a, 0.780, 1.045);
    settings_.omega = std::clamp(value.omega, 1.884, 2.000);
  }

  // 五臂位置是固定的（半径 0.7 m、72° 等分），这里只需保证与 XML 一致。
  for (int i = 0; i < plate_count_; ++i) {
    const double phase = i * 2 * mjPI / plate_count_;
    auto* pos = model_->body_pos + 3 * bodies_[i];
    pos[0] = 0.7 * std::cos(phase);
    pos[1] = 0.7 * std::sin(phase);
    pos[2] = 0;
    const mjtNum quat[4] = {1, 0, 0, 0};
    std::copy(quat, quat + 4, model_->body_quat + 4 * bodies_[i]);
  }

  ApplyLampMaterial();
  // mj_setConst 会把 qpos/qvel 重置到 qpos0/0，这里先备份再恢复 ——
  // 否则会把场景里其它目标（四板、前哨站）的关节角一起清零。
  std::vector<mjtNum> qpos_backup(data->qpos, data->qpos + model_->nq);
  std::vector<mjtNum> qvel_backup(data->qvel, data->qvel + model_->nv);
  const mjStatistic statistics = model_->stat;
  mj_setConst(model_, data);
  std::copy(qpos_backup.begin(), qpos_backup.end(), data->qpos);
  std::copy(qvel_backup.begin(), qvel_backup.end(), data->qvel);
  model_->stat = statistics;
  Apply(data);
  mj_forward(model_, data);
}

void RuneTarget::ApplyLampMaterial() {
  const float color[3] = {settings_.color == 0 ? 1.f : .02f, settings_.color == 0 ? .03f : .12f,
                          settings_.color == 0 ? .02f : 1.f};
  auto* rgba = model_->mat_rgba + 4 * material_;
  for (int i = 0; i < 3; ++i) rgba[i] = color[i] + (1 - color[i]) * settings_.light_whiteness;
  rgba[3] = 1;
  model_->mat_emission[material_] = 1;
}

void RuneTarget::ApplyHeading(mjData* data) {
  // mocap_quat = Rz(heading) * Ry(-90deg)
  const double qz[4] = {std::cos(settings_.heading / 2), 0, 0,
                        std::sin(settings_.heading / 2)};
  const double qy[4] = {kHalfSqrt2, 0, -kHalfSqrt2, 0};
  mjtNum out[4];
  mju_mulQuat(out, qz, qy);
  std::copy(out, out + 4, data->mocap_quat + 4 * center_mocap_);
}

void RuneTarget::Apply(mjData* data) {
  auto* center = data->mocap_pos + 3 * center_mocap_;
  if (!enabled_) {
    // 停到场地外：viewer / 相机都看不到，弹丸也够不着。
    center[0] = 1000.0;
    center[1] = 1000.0 + 10.0 * center_mocap_;
    center[2] = -1000.0;
    data->qpos[qpos_] = 0;
    data->qvel[dof_] = 0;
    return;
  }
  std::copy(settings_.center.begin(), settings_.center.end(), center);
  ApplyHeading(data);
  data->qpos[qpos_] = settings_.angle;
  data->qvel[dof_] = AngularSpeed();
}

void RuneTarget::Advance(double dt, mjData* data) {
  if (!enabled_) return;
  settings_.t += dt;
  if (settings_.big) {
    const double b = 2.090 - settings_.a;
    settings_.angle = settings_.angle0 + b * settings_.t +
                      (settings_.a / settings_.omega) * (1 - std::cos(settings_.omega * settings_.t));
  } else {
    settings_.angle =
        std::remainder(settings_.angle + dt * settings_.angular_speed, 2 * mjPI);
  }
  Apply(data);
}

void RuneTarget::SetEnabled(bool enabled, mjData* data) {
  if (enabled_ == enabled) return;
  enabled_ = enabled;
  Apply(data);
  mj_forward(model_, data);
}

void RuneTarget::Reset(mjData* data) {
  settings_ = initial_;
  settings_.t = 0;
  settings_.angle = initial_.angle;
  settings_.angle0 = initial_.angle;
  Configure(settings_, data);
}

}  // namespace rm_auto_aim_sim
