#include "rm_auto_aim_sim/rune.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <set>
#include <stdexcept>
#include <utility>

namespace rm_auto_aim_sim {
namespace {
constexpr double kInf = std::numeric_limits<double>::infinity();
constexpr double kEps = 1e-9;
// Face frame at heading 0: local +Z -> world -X (towards the initial camera),
// local +Y -> world +Z (up), local +X -> world -Y (viewer right).
// MuJoCo quaternion order is (w, x, y, z).
constexpr double kFaceQuat[4] = {0.5, 0.5, -0.5, -0.5};

int Id(const mjModel* model, mjtObj type, const std::string& name) {
  const int id = mj_name2id(model, type, name.c_str());
  if (id < 0) throw std::runtime_error("Rune object missing: " + name);
  return id;
}

bool Finite(double value) { return std::isfinite(value); }

double Dot(const std::array<double, 3>& a, const std::array<double, 3>& b) {
  return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}
}  // namespace

RuneTarget::RuneTarget(const Config& config, mjModel* model) : model_(model) {
  settings_.center = {config.rune_x, config.rune_y, config.rune_z};
  settings_.heading = config.rune_heading;
  settings_.big = config.rune_mode == "big";
  settings_.color = config.rune_color == "blue" ? 1 : 0;
  settings_.light_whiteness = config.rune_light_whiteness;
  settings_.auto_start = config.rune_auto_start;
  settings_.inactive_delay = config.rune_inactive_delay;
  settings_.activated_hold = config.rune_activated_hold;
  settings_.failed_hold = config.rune_failed_hold;
  settings_.wrong_hit_fails = config.rune_wrong_hit_fails;
  settings_.seed = static_cast<unsigned int>(std::max(0, config.rune_seed));
  settings_.activation_count = std::clamp(config.rune_activation_count, 0, 2);
  initial_angle_ = config.rune_initial_angle;
  direction_mode_ = config.rune_direction;
  initial_direction_mode_ = direction_mode_;
  SeedRandom();
  if (direction_mode_ == "cw") {
    settings_.direction = -1;
  } else if (direction_mode_ == "ccw") {
    settings_.direction = 1;
  } else {
    settings_.direction = (rng_() & 1u) ? 1 : -1;
  }
  initial_ = settings_;

  BindObjects();

  angle_ = initial_angle_;
  angle0_ = angle_;
  activation_count_ = settings_.activation_count;
  clock_ = 0.0;
  state_ = RuneState::kInactive;
  state_start_ = 0.0;
  inactive_deadline_ = settings_.auto_start ? settings_.inactive_delay : kInf;
  target_deadline_ = secondary_deadline_ = global_deadline_ = blackout_deadline_ = hold_deadline_ =
      kInf;
  UpdateAngularState();
  ApplyLampMaterials();
}

int RuneTarget::Id(mjtObj type, const std::string& name) const {
  return rm_auto_aim_sim::Id(model_, type, name);
}

void RuneTarget::BindObjects() {
  const int center = Id(mjOBJ_BODY, "rune_center");
  center_mocap_ = model_->body_mocapid[center];
  if (center_mocap_ < 0 || center_mocap_ >= model_->nmocap)
    throw std::runtime_error("rune_center must be a mocap body");
  pedestal_body_ = Id(mjOBJ_BODY, "rune_pedestal");
  hub_body_ = Id(mjOBJ_BODY, "rune_hub");
  rotor_body_ = Id(mjOBJ_BODY, "rune_rotor");
  const int joint = Id(mjOBJ_JOINT, "rune_spin");
  qpos_ = model_->jnt_qposadr[joint];
  dof_ = model_->jnt_dofadr[joint];
  std::set<int> used_materials;
  auto material_of = [&](const std::string& geom_name) {
    const int geom = Id(mjOBJ_GEOM, geom_name);
    const int material = model_->geom_matid[geom];
    if (material < 0)
      throw std::runtime_error("Rune visual geom has no material: " + geom_name);
    if (!used_materials.insert(material).second)
      throw std::runtime_error("Rune toggle geoms must use unique materials: " + geom_name);
    return material;
  };
  for (int i = 0; i < kArmCount; ++i) {
    arm_bodies_[i] = Id(mjOBJ_BODY, "rune_arm_" + std::to_string(i));
    hitboxes_[i] = Id(mjOBJ_GEOM, "rune_hitbox_" + std::to_string(i));
    auto& v = visuals_[i];
    v.target_active = material_of("rune_t" + std::to_string(i) + "_target_active");
    v.target_activated = material_of("rune_t" + std::to_string(i) + "_target_activated");
    v.target_completed = material_of("rune_t" + std::to_string(i) + "_target_completed");
    v.padding = material_of("rune_t" + std::to_string(i) + "_padding");
    v.legging_1 = material_of("rune_t" + std::to_string(i) + "_legging_1");
    v.legging_2 = material_of("rune_t" + std::to_string(i) + "_legging_2");
    v.legging_3 = material_of("rune_t" + std::to_string(i) + "_legging_3");
    v.arrows = material_of("rune_t" + std::to_string(i) + "_arrows");
    for (int k = 0; k < 5; ++k)
      progress_materials_[i][k] = material_of("rune_t" + std::to_string(i) + "_progress_" +
                                              std::to_string(k));
  }
  r_powered_ = material_of("rune_r_powered");
  r_unpowered_ = material_of("rune_r_unpowered");
}

void RuneTarget::SeedRandom() {
  if (settings_.seed == 0) {
    std::random_device device;
    rng_.seed(device());
  } else {
    rng_.seed(settings_.seed);
  }
}

double RuneTarget::RollBigAmplitude() {
  return std::uniform_real_distribution<double>(kBigAmplitudeMin, kBigAmplitudeMax)(rng_);
}

double RuneTarget::RollBigOmega() {
  return std::uniform_real_distribution<double>(kBigOmegaMin, kBigOmegaMax)(rng_);
}

int RuneTarget::PickArm(const std::vector<int>& candidates) {
  if (candidates.empty()) return -1;
  return candidates[std::uniform_int_distribution<std::size_t>(0, candidates.size() - 1)(rng_)];
}

double RuneTarget::DetectionRadius() const {
  if (!settings_.big || activation_count_ <= 0) return kTargetRadius;
  return activation_count_ == 1 ? 0.105 : 0.060;
}

double RuneTarget::AngularSpeed() const {
  if (settings_.big && state_ == RuneState::kActivating) {
    const double b = kBigSpeedOffset - big_a_;
    return settings_.direction * (big_a_ * std::sin(big_omega_ * activating_t_) + b);
  }
  return settings_.direction * kSmallSpeed;
}

void RuneTarget::UpdateAngularState() { angular_speed_ = AngularSpeed(); }

void RuneTarget::UpdateDetectionSettings() { ApplyVisuals(); }

void RuneTarget::AdvanceRotation(double dt) {
  if (settings_.big && state_ == RuneState::kActivating) {
    activating_t_ += dt;
    const double b = kBigSpeedOffset - big_a_;
    angle_ = angle0_ + settings_.direction *
                          (b * activating_t_ +
                           (big_a_ / big_omega_) * (1.0 - std::cos(big_omega_ * activating_t_)));
  } else {
    angle_ += settings_.direction * kSmallSpeed * dt;
  }
}

void RuneTarget::UpdateBenefit() {
  double total = 0;
  for (int ring : rings_) total += ring;
  average_ring_ = hits_ > 0 ? total / hits_ : 0.0;
  if (!settings_.big) {
    // RMUC 2027 small rune: 25 % defense for robots / structures, 45 s, extra exp cap 1200.
    gain_duration_ = kSmallGainDuration;
    attack_percent_ = 0;
    defense_percent_ = 25;
    cooling_multiplier_ = 0;
    experience_ = 1200;
    return;
  }
  static constexpr int kDurations[6] = {30, 35, 40, 45, 50, 60};
  gain_duration_ = kDurations[std::clamp(hits_ - 5, 0, 5)];
  attack_percent_ = average_ring_ <= 7.0 ? 150 : (average_ring_ <= 9.0 ? 200 : 300);
  defense_percent_ = average_ring_ <= 9.0 ? 25 : 50;
  cooling_multiplier_ = average_ring_ <= 3.0   ? 0
                        : average_ring_ <= 8.0 ? 2
                        : average_ring_ <= 9.0 ? 3
                                               : 5;
  experience_ = 750;
}

void RuneTarget::ChooseGroup() {
  targets_.fill(-1);
  secondary_ = false;
  pending_ = Pending::kNone;
  secondary_deadline_ = kInf;
  if (!settings_.big) {
    std::vector<int> candidates;
    for (int i = 0; i < kArmCount; ++i)
      if (arm_hits_[i] == 0) candidates.push_back(i);
    if (candidates.empty()) {
      for (int i = 0; i < kArmCount; ++i) candidates.push_back(i);
    }
    targets_[0] = PickArm(candidates);
  } else {
    std::vector<int> candidates = {0, 1, 2, 3, 4};
    const int first = PickArm(candidates);
    candidates.erase(std::find(candidates.begin(), candidates.end(), first));
    targets_[0] = first;
    targets_[1] = PickArm(candidates);
  }
  target_deadline_ = clock_ + kPrimaryWindow;
}

void RuneTarget::StartBlackout() {
  targets_.fill(-1);
  secondary_ = false;
  secondary_deadline_ = kInf;
  target_deadline_ = kInf;
  pending_ = Pending::kBlackout;
  blackout_deadline_ = clock_ + kBlackout;
}

void RuneTarget::EnterInactive() {
  state_ = RuneState::kInactive;
  state_start_ = clock_;
  targets_.fill(-1);
  secondary_ = false;
  pending_ = Pending::kNone;
  target_deadline_ = secondary_deadline_ = global_deadline_ = blackout_deadline_ = kInf;
  progress_ = 0;
  hits_ = 0;
  rings_.clear();
  arm_hits_.fill(0);
  average_ring_ = 0.0;
  gain_duration_ = 0.0;
  attack_percent_ = defense_percent_ = cooling_multiplier_ = experience_ = 0;
  flash_arm_ = -1;
  flash_until_ = 0.0;
  inactive_deadline_ = settings_.auto_start ? clock_ + settings_.inactive_delay : kInf;
}

void RuneTarget::EnterActivating() {
  state_ = RuneState::kActivating;
  state_start_ = clock_;
  progress_ = 0;
  hits_ = 0;
  rings_.clear();
  arm_hits_.fill(0);
  secondary_ = false;
  pending_ = Pending::kNone;
  targets_.fill(-1);
  blackout_deadline_ = kInf;
  secondary_deadline_ = kInf;
  target_deadline_ = kInf;
  flash_arm_ = -1;
  flash_until_ = 0.0;
  last_outcome_.clear();
  gain_duration_ = 0.0;
  attack_percent_ = defense_percent_ = cooling_multiplier_ = experience_ = 0;
  average_ring_ = 0.0;
  global_deadline_ = clock_ + kGlobalWindow;
  activating_t_ = 0.0;
  angle0_ = angle_;
  if (settings_.big) {
    big_a_ = RollBigAmplitude();
    big_omega_ = RollBigOmega();
  }
  ChooseGroup();
  UpdateAngularState();
}

void RuneTarget::EnterActivated() {
  state_ = RuneState::kActivated;
  state_start_ = clock_;
  targets_.fill(-1);
  secondary_ = false;
  pending_ = Pending::kNone;
  target_deadline_ = secondary_deadline_ = global_deadline_ = blackout_deadline_ = kInf;
  ++total_activations_;
  if (settings_.big) ++activation_count_;
  UpdateBenefit();
  const double hold = settings_.activated_hold > 0 ? settings_.activated_hold : gain_duration_;
  hold_deadline_ = clock_ + hold;
  last_outcome_ = "activated";
  flash_arm_ = -1;
  flash_until_ = 0.0;
  UpdateDetectionSettings();
  ApplyVisuals();
}

void RuneTarget::EnterFailed(const char* reason) {
  state_ = RuneState::kFailed;
  state_start_ = clock_;
  targets_.fill(-1);
  secondary_ = false;
  pending_ = Pending::kNone;
  target_deadline_ = secondary_deadline_ = global_deadline_ = blackout_deadline_ = kInf;
  progress_ = 0;
  hits_ = 0;
  rings_.clear();
  arm_hits_.fill(0);
  average_ring_ = 0.0;
  gain_duration_ = 0.0;
  attack_percent_ = defense_percent_ = cooling_multiplier_ = experience_ = 0;
  last_outcome_ = reason ? reason : "failed";
  flash_arm_ = -1;
  flash_until_ = 0.0;
  hold_deadline_ = clock_ + settings_.failed_hold;
  ApplyVisuals();
}

void RuneTarget::ResetRun() {
  state_ = RuneState::kInactive;
  state_start_ = clock_;
  targets_.fill(-1);
  secondary_ = false;
  pending_ = Pending::kNone;
  target_deadline_ = secondary_deadline_ = global_deadline_ = blackout_deadline_ = hold_deadline_ =
      kInf;
  progress_ = 0;
  hits_ = 0;
  rings_.clear();
  arm_hits_.fill(0);
  average_ring_ = 0.0;
  gain_duration_ = 0.0;
  attack_percent_ = defense_percent_ = cooling_multiplier_ = experience_ = 0;
  last_outcome_.clear();
  flash_arm_ = -1;
  flash_until_ = 0.0;
  inactive_deadline_ = settings_.auto_start ? clock_ + settings_.inactive_delay : kInf;
}

void RuneTarget::Advance(double dt, mjData* data) {
  data_ = data;
  if (!enabled_) return;
  clock_ += dt;
  if (state_ == RuneState::kInactive) {
    if (settings_.auto_start && clock_ >= inactive_deadline_ - kEps) EnterActivating();
  } else if (state_ == RuneState::kActivating) {
    if (clock_ >= global_deadline_ - kEps) {
      EnterFailed("global_timeout");
    } else if (pending_ == Pending::kBlackout) {
      if (clock_ >= blackout_deadline_ - kEps) {
        pending_ = Pending::kNone;
        blackout_deadline_ = kInf;
        ChooseGroup();
      }
    } else if (secondary_) {
      if (clock_ >= secondary_deadline_ - kEps) {
        secondary_ = false;
        secondary_deadline_ = kInf;
        if (progress_ >= 5) {
          EnterActivated();
        } else {
          StartBlackout();
        }
      }
    } else if (targets_[0] >= 0 && clock_ >= target_deadline_ - kEps) {
      EnterFailed("target_timeout");
    }
  } else if (state_ == RuneState::kActivated) {
    if (clock_ >= hold_deadline_ - kEps) EnterInactive();
  } else if (state_ == RuneState::kFailed) {
    if (clock_ >= hold_deadline_ - kEps) EnterInactive();
  }
  AdvanceRotation(dt);
  UpdateAngularState();
  Apply(data);
}

void RuneTarget::Apply(mjData* data) {
  data_ = data;
  WritePose(data);
  ApplyVisuals();
}

void RuneTarget::WritePose(mjData* data) const {
  auto* center = data->mocap_pos + 3 * center_mocap_;
  if (!enabled_) {
    // Park outside the arena like the armor/outpost modules: invisible in viewer and
    // camera, unreachable by projectiles, pose settings survive for re-enabling.
    center[0] = 1000.0;
    center[1] = 1000.0 + 10.0 * center_mocap_;
    center[2] = -1000.0;
    data->qpos[qpos_] = settings_.direction * 0.0;
    data->qvel[dof_] = 0.0;
    return;
  }
  for (int axis = 0; axis < 3; ++axis) center[axis] = settings_.center[axis];
  // mocap_quat = Rz(heading) * kFaceQuat
  const double qz[4] = {std::cos(settings_.heading / 2), 0, 0, std::sin(settings_.heading / 2)};
  mjtNum out[4];
  mju_mulQuat(out, qz, kFaceQuat);
  std::copy(out, out + 4, data->mocap_quat + 4 * center_mocap_);
  data->qpos[qpos_] = std::remainder(angle_, 2 * mjPI);
  data->qvel[dof_] = angular_speed_;
}

void RuneTarget::SetMaterial(int material, bool visible, bool glow, double whiteness_boost) {
  if (material < 0) return;
  float* rgba = model_->mat_rgba + 4 * material;
  if (!visible) {
    rgba[0] = rgba[1] = rgba[2] = 0.0f;
    rgba[3] = 0.0f;
    model_->mat_emission[material] = 0.0f;
    return;
  }
  if (!glow) {
    // Unpowered R mark: dark grey with a little self-emission so the rune centre is
    // readable in the dark-sky viewer, matching the lifted `rune_dark_plate` material.
    rgba[0] = rgba[1] = rgba[2] = 0.34f;
    rgba[3] = 1.0f;
    model_->mat_emission[material] = 0.35f;
    return;
  }
  // Same team colours as armor/outpost; blend toward white to simulate saturated LED
  // emission (armor_light_whiteness / outpost_light_whiteness use the same algorithm).
  const double red[3] = {1.0, 0.03, 0.02};
  const double blue[3] = {0.02, 0.12, 1.0};
  const double* base = settings_.color == 0 ? red : blue;
  const double whiteness = std::clamp(settings_.light_whiteness + whiteness_boost, 0.0, 1.0);
  for (int axis = 0; axis < 3; ++axis)
    rgba[axis] = static_cast<float>(base[axis] + (1.0 - base[axis]) * whiteness);
  rgba[3] = 1.0f;
  model_->mat_emission[material] = 1.0f;
}

void RuneTarget::ApplyVisuals() {
  const bool flashing = enabled_ && flash_arm_ >= 0 && clock_ < flash_until_;
  if (!flashing && flash_arm_ >= 0 && clock_ >= flash_until_) flash_arm_ = -1;
  const bool activating = state_ == RuneState::kActivating;
  const bool blackout = activating && pending_ == Pending::kBlackout;
  const bool activated = state_ == RuneState::kActivated;
  const bool rune_lit = enabled_ && (activating || activated);
  const int display_progress =
      settings_.big && secondary_ ? std::max(0, progress_ - 1) : progress_;

  SetMaterial(r_powered_, rune_lit, true);
  SetMaterial(r_unpowered_, enabled_ && !rune_lit, false);

  for (int i = 0; i < kArmCount; ++i) {
    const auto& v = visuals_[i];
    // Highlighted (pending) arms are dark during the 200 ms gap before a new group; hit
    // arms keep their "activated" lights through the gap so a hit is acknowledged at
    // once (Rust hit feedback). A previously hit arm that is highlighted again shows the
    // pending pattern + arrows instead of its history lights (Rust/Godot re-highlight).
    const bool highlighted = activating && !blackout && (targets_[0] == i || targets_[1] == i);
    const bool hit = arm_hits_[i] > 0;
    const bool flash = flashing && flash_arm_ == i;
    const double boost = flash ? 0.60 : 0.0;
    bool show_active = highlighted;
    bool show_activated = false;
    if (activating) {
      if (!settings_.big) {
        // 2027 small rune: the hit arm keeps the outer ring, V frame and all arm lights.
        show_activated = hit;
      } else {
        // 2027 big rune: the hit arm's target goes dark; a short outer-ring flash marks
        // the hit, then the arm lights (V frame + progress bar) carry the feedback.
        show_activated = flash;
      }
    }
    const bool show_completed = activated;
    const bool show_padding = activated;
    const bool show_leg1 = activated || (activating && hit && !highlighted);
    const bool show_leg2 = activated || (activating && !settings_.big && hit && !highlighted);
    const bool show_leg3 = show_leg2;
    const bool show_arrows = highlighted;
    const bool show_progress_any =
        activating && !blackout && settings_.big && !highlighted;

    SetMaterial(v.target_active, enabled_ && show_active, true, boost);
    SetMaterial(v.target_activated, enabled_ && show_activated, true, boost);
    SetMaterial(v.target_completed, enabled_ && show_completed, true, boost);
    SetMaterial(v.padding, enabled_ && show_padding, true);
    SetMaterial(v.legging_1, enabled_ && show_leg1, true, boost);
    SetMaterial(v.legging_2, enabled_ && show_leg2, true, boost);
    SetMaterial(v.legging_3, enabled_ && show_leg3, true, boost);
    SetMaterial(v.arrows, enabled_ && show_arrows, true);
    for (int k = 0; k < 5; ++k) {
      const bool show = activated || (show_progress_any && k < display_progress);
      SetMaterial(progress_materials_[i][k], enabled_ && show, true);
    }
  }
}

void RuneTarget::ApplyLampMaterials() { ApplyVisuals(); }

void RuneTarget::SetLightWhiteness(double whiteness) {
  if (!Finite(whiteness) || whiteness < 0 || whiteness > 1)
    throw std::runtime_error("Rune lamp whiteness must be in [0,1]");
  settings_.light_whiteness = whiteness;
  ApplyVisuals();
}

void RuneTarget::Configure(const RuneSettings& value, mjData* data) {
  for (double axis : value.center)
    if (!Finite(axis)) throw std::runtime_error("Rune XYZ invalid");
  if (!Finite(value.heading) || std::abs(value.heading) > mjPI + 1e-9)
    throw std::runtime_error("Rune heading out of range");
  if (value.direction != -1 && value.direction != 1) throw std::runtime_error("Rune direction invalid");
  if (value.color < 0 || value.color > 1) throw std::runtime_error("Rune colour invalid");
  if (!Finite(value.light_whiteness) || value.light_whiteness < 0 || value.light_whiteness > 1)
    throw std::runtime_error("Rune lamp whiteness out of range");
  if (!Finite(value.inactive_delay) || value.inactive_delay < 0 || value.inactive_delay > 120)
    throw std::runtime_error("Rune inactive delay out of range");
  if (!Finite(value.activated_hold) || value.activated_hold < 0 || value.activated_hold > 600)
    throw std::runtime_error("Rune activated hold out of range");
  if (!Finite(value.failed_hold) || value.failed_hold <= 0 || value.failed_hold > 60)
    throw std::runtime_error("Rune failed hold out of range");
  if (value.seed > 100000000u) throw std::runtime_error("Rune seed out of range");
  if (value.activation_count < 0 || value.activation_count > 2)
    throw std::runtime_error("Rune activation_count out of range");

  const bool mode_changed = value.big != settings_.big;
  const unsigned int old_seed = settings_.seed;
  const double old_whiteness = settings_.light_whiteness;
  const bool old_auto_start = settings_.auto_start;
  const double old_inactive_delay = settings_.inactive_delay;
  const int old_direction = settings_.direction;

  settings_ = value;
  // activation_count in RuneSettings is the startup value only; the live cumulative
  // counter is driven by successful big activations and restored by Reset().
  settings_.activation_count = initial_.activation_count;
  direction_mode_ = settings_.direction < 0 ? "cw" : "ccw";
  if (value.seed != old_seed) SeedRandom();
  if (mode_changed) {
    activation_count_ = initial_.activation_count;
    ResetRun();
  } else if (state_ == RuneState::kActivating && settings_.big &&
             settings_.direction != old_direction) {
    // Practice-only live direction edit during a big activation: rebase the analytic
    // integral at the current angle so the rotor does not jump to the mirrored position.
    angle0_ = angle_;
    activating_t_ = 0.0;
    big_a_ = RollBigAmplitude();
    big_omega_ = RollBigOmega();
  }
  if (state_ == RuneState::kInactive) {
    if (!settings_.auto_start) {
      inactive_deadline_ = kInf;
    } else if (!old_auto_start || old_inactive_delay != settings_.inactive_delay ||
               !std::isfinite(inactive_deadline_)) {
      inactive_deadline_ = clock_ + settings_.inactive_delay;
    }
  }
  if (settings_.light_whiteness != old_whiteness) ApplyLampMaterials();
  UpdateAngularState();
  Apply(data);
  mj_forward(model_, data);
}

void RuneTarget::Reset(mjData* data) {
  settings_ = initial_;
  direction_mode_ = initial_direction_mode_;
  SeedRandom();
  if (direction_mode_ == "random") {
    settings_.direction = (rng_() & 1u) ? 1 : -1;
  } else {
    settings_.direction = initial_.direction;
  }
  angle_ = initial_angle_;
  angle0_ = angle_;
  activating_t_ = 0.0;
  big_a_ = 1.0;
  big_omega_ = 2.0;
  activation_count_ = initial_.activation_count;
  total_activations_ = 0;
  clock_ = 0.0;
  state_start_ = 0.0;
  state_ = RuneState::kInactive;
  pending_ = Pending::kNone;
  targets_.fill(-1);
  secondary_ = false;
  target_deadline_ = secondary_deadline_ = global_deadline_ = blackout_deadline_ = hold_deadline_ =
      kInf;
  progress_ = 0;
  hits_ = 0;
  rings_.clear();
  arm_hits_.fill(0);
  average_ring_ = 0.0;
  gain_duration_ = 0.0;
  attack_percent_ = defense_percent_ = cooling_multiplier_ = experience_ = 0;
  last_outcome_.clear();
  flash_arm_ = -1;
  flash_until_ = 0.0;
  inactive_deadline_ = settings_.auto_start ? settings_.inactive_delay : kInf;
  ResetStatistics();
  UpdateAngularState();
  Apply(data);
  mj_forward(model_, data);
}

void RuneTarget::ResetStatistics() {
  contacts_ = 0;
  accepted_hits_ = 0;
  plate_hits_.fill(0);
  rejected_hits_ = 0;
}

void RuneTarget::SetEnabled(bool enabled, mjData* data) {
  if (enabled_ == enabled) return;
  enabled_ = enabled;
  data_ = data;
  Apply(data);
  mj_forward(model_, data);
}

void RuneTarget::Trigger(mjData* data) {
  if (!enabled_) return;
  data_ = data;
  flash_arm_ = -1;
  flash_until_ = 0.0;
  EnterActivating();
  Apply(data);
  mj_forward(model_, data);
}

std::array<double, 3> RuneTarget::TargetCenter(int arm, const mjData* data) const {
  if (arm < 0 || arm >= kArmCount) throw std::runtime_error("Rune arm index out of range");
  const mjData* source = data ? data : data_;
  if (!source) throw std::runtime_error("Rune kinematics unavailable");
  const int body = arm_bodies_[arm];
  return {source->xpos[3 * body], source->xpos[3 * body + 1], source->xpos[3 * body + 2]};
}

std::array<double, 3> RuneTarget::TargetNormal(int arm, const mjData* data) const {
  if (arm < 0 || arm >= kArmCount) throw std::runtime_error("Rune arm index out of range");
  const mjData* source = data ? data : data_;
  if (!source) throw std::runtime_error("Rune kinematics unavailable");
  const int body = arm_bodies_[arm];
  // MuJoCo xmat is row-major; local +Z is the third column (indices 2, 5, 8).
  return {source->xmat[9 * body + 2], source->xmat[9 * body + 5], source->xmat[9 * body + 8]};
}

std::array<double, 3> RuneTarget::FaceNormal(const mjData* data) const {
  const mjData* source = data ? data : data_;
  if (!source) throw std::runtime_error("Rune kinematics unavailable");
  return {source->xmat[9 * rotor_body_ + 2], source->xmat[9 * rotor_body_ + 5],
          source->xmat[9 * rotor_body_ + 8]};
}

void RuneTarget::HandleContact(HitEvent& event, mjData* data) {
  data_ = data;
  event.rune_hit = false;
  event.rune_ring = 0;
  event.rune_radial_mm = 0.0;
  event.rune_outcome.clear();
  if (!enabled_) {
    event.rune_outcome = "disabled";
    return;
  }
  const int arm = event.rune_index;
  if (arm < 0 || arm >= kArmCount) {
    event.rune_outcome = "invalid";
    return;
  }
  const std::array<double, 3> center = TargetCenter(arm, data);
  const std::array<double, 3> normal = TargetNormal(arm, data);
  // Only front-side impacts are detected: the projectile must travel against the face normal.
  if (!(Dot(event.velocity, normal) < 0.0)) {
    event.rune_outcome = "backside";
    return;
  }
  const std::array<double, 3> offset = {event.position[0] - center[0],
                                        event.position[1] - center[1],
                                        event.position[2] - center[2]};
  const double axial = Dot(offset, normal);
  const std::array<double, 3> tangential = {offset[0] - axial * normal[0],
                                            offset[1] - axial * normal[1],
                                            offset[2] - axial * normal[2]};
  const double radial = std::sqrt(Dot(tangential, tangential));
  const long radial_mm = std::lround(radial * 1000.0);
  event.rune_radial_mm = static_cast<double>(radial_mm);
  ++contacts_;

  auto reject = [&](const char* reason, bool count_rejected = true) {
    event.rune_outcome = reason;
    if (count_rejected) ++rejected_hits_;
  };

  if (radial > DetectionRadius() + kEps) {
    reject("outside_detection");
    return;
  }
  if (state_ != RuneState::kActivating) {
    reject(state_ == RuneState::kInactive   ? "inactive"
           : state_ == RuneState::kActivated ? "activated_state"
                                             : "failed_state");
    return;
  }
  if (pending_ == Pending::kBlackout) {
    reject("wrong_blade");
    last_outcome_ = "wrong_blade";
    if (settings_.wrong_hit_fails) EnterFailed("wrong_blade");
    return;
  }
  const bool highlighted = targets_[0] == arm || targets_[1] == arm;
  if (!highlighted) {
    reject("wrong_blade");
    last_outcome_ = "wrong_blade";
    if (settings_.wrong_hit_fails) EnterFailed("wrong_blade");
    return;
  }

  // Accepted hit: ring number is 10 in the central 15 mm band down to 1 at the outer edge.
  int ring = 11 - static_cast<int>(std::ceil(static_cast<double>(radial_mm) / 15.0));
  ring = std::clamp(ring, 1, 10);
  event.rune_hit = true;
  event.rune_ring = ring;
  ++accepted_hits_;
  ++plate_hits_[arm];
  ++hits_;
  rings_.push_back(ring);
  {
    int total = 0;
    for (int value : rings_) total += value;
    average_ring_ = static_cast<double>(total) / static_cast<double>(rings_.size());
  }
  ++arm_hits_[arm];
  flash_arm_ = arm;
  flash_until_ = clock_ + kHitFlash;

  if (!settings_.big) {
    for (int& target : targets_)
      if (target == arm) target = -1;
    ++progress_;
    if (progress_ >= 5) {
      event.rune_outcome = "activated";
      EnterActivated();
    } else {
      event.rune_outcome = "accepted";
      last_outcome_ = "accepted";
      StartBlackout();
    }
  } else if (!secondary_) {
    // First hit of a big-rune group: the group counts as activated, the remaining
    // highlighted arm stays lit with its arrow flow during the 1 s secondary window.
    for (int& target : targets_)
      if (target == arm) target = -1;
    ++progress_;
    secondary_ = true;
    target_deadline_ = kInf;
    secondary_deadline_ = clock_ + kSecondaryWindow;
    event.rune_outcome = "accepted";
    last_outcome_ = "accepted";
  } else {
    for (int& target : targets_)
      if (target == arm) target = -1;
    secondary_ = false;
    secondary_deadline_ = kInf;
    if (progress_ >= 5) {
      event.rune_outcome = "activated";
      EnterActivated();
    } else {
      event.rune_outcome = "accepted";
      last_outcome_ = "accepted";
      StartBlackout();
    }
  }
  ApplyVisuals();
}

RuneSnapshot RuneTarget::Snapshot(const mjData* data) const {
  (void)data;
  RuneSnapshot snapshot;
  snapshot.enabled = enabled_;
  snapshot.state = state_;
  snapshot.big = settings_.big;
  snapshot.color = settings_.color;
  snapshot.direction = settings_.direction;
  snapshot.angle = std::remainder(angle_, 2 * mjPI);
  snapshot.angular_speed = AngularSpeed();
  if (settings_.big && state_ == RuneState::kActivating) {
    snapshot.big_amplitude = big_a_;
    snapshot.big_omega = big_omega_;
    snapshot.activating_time = activating_t_;
  }
  snapshot.center = settings_.center;
  snapshot.heading = settings_.heading;
  snapshot.progress = progress_;
  snapshot.display_progress =
      settings_.big && secondary_ ? std::max(0, progress_ - 1) : progress_;
  snapshot.hits = hits_;
  snapshot.rings = rings_;
  snapshot.average_ring = average_ring_;
  snapshot.targets = targets_;
  snapshot.arm_hits = arm_hits_;
  snapshot.detection_radius = DetectionRadius();
  if (state_ == RuneState::kActivating) {
    snapshot.global_remaining = std::max(0.0, global_deadline_ - clock_);
    if (pending_ == Pending::kNone && !secondary_ && targets_[0] >= 0)
      snapshot.target_remaining = std::max(0.0, target_deadline_ - clock_);
    if (secondary_) snapshot.secondary_remaining = std::max(0.0, secondary_deadline_ - clock_);
    snapshot.blackout = pending_ == Pending::kBlackout;
  }
  snapshot.activation_count = activation_count_;
  snapshot.total_activations = total_activations_;
  snapshot.gain_duration = gain_duration_;
  snapshot.attack_percent = attack_percent_;
  snapshot.defense_percent = defense_percent_;
  snapshot.cooling_multiplier = cooling_multiplier_;
  snapshot.experience = experience_;
  snapshot.last_outcome = last_outcome_;
  snapshot.flash_arm = enabled_ && flash_arm_ >= 0 && clock_ < flash_until_ ? flash_arm_ : -1;
  snapshot.contacts = contacts_;
  snapshot.accepted_hits = accepted_hits_;
  snapshot.plate_hits = plate_hits_;
  snapshot.rejected_hits = rejected_hits_;
  snapshot.hit_rate = contacts_ > 0 ? double(accepted_hits_) / double(contacts_) : 0.0;
  return snapshot;
}

}  // namespace rm_auto_aim_sim
