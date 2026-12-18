#pragma once

#include <mujoco/mujoco.h>

#include <array>
#include <cstdint>
#include <random>
#include <string>
#include <vector>

#include "rm_auto_aim_sim/config.hpp"
#include "rm_auto_aim_sim/types.hpp"

namespace rm_auto_aim_sim {

// Power Rune (能量机关) for RMUC 2027 final rules V1.0.0 section 5.6.3.
//
// Model: the five-arm rune imported from the Rust simulator's POWER.glb
// (at_vision_simulator/src/assets/POWER.glb, FACE_1). Geometry: five arms 72 deg
// apart, target centres 700 mm from the rune centre, target disc Phi 308 mm with
// 300 mm effective detection, three 20 mm light bands (15-35 / 55-75 / 115-135 mm),
// centre R mark Phi 106 mm.
//
// Mechanics (RMUC 2027 rules + Rust simulator hit feedback):
//   * small rune: constant pi/3 rad/s; 5 groups x 1 randomly highlighted un-hit arm;
//     2.5 s hit window, 20 s global window.
//   * big rune: pi/3 rad/s unless activating; while activating the signed speed is
//     dir*(a*sin(omega*t)+b), a in [0.780,1.045], omega in [1.884,2.000],
//     b = 2.090-a, all reset when entering activating and integrated analytically.
//     5 groups x 2 highlighted distinct arms (any two of five, repeats across groups
//     allowed); first hit <= 2.5 s, optional second hit <= 1.0 s; up to 10 hits;
//     ring score 1..10 by radius (15 mm bands); detection radius shrinks from
//     150 mm to 105 mm (after 1 successful activation) and 60 mm (after 2).
//   * HIT FEEDBACK follows the Rust simulator (at_vision_simulator/src/robomaster/
//     power_rune.rs on_target_hit + visibility.rs):
//       - accepted hit switches the hit arm's lamps immediately and the next group is
//         selected in the same instant: small -> next un-hit arm highlighted; big ->
//         remaining target stays highlighted for the 1 s secondary window; after the
//         second hit / secondary expiry the next group is highlighted immediately.
//         There is no dark gap and no hit flash (Rust has neither).
//       - small hit arm: outer ring (target_activated) + all three legging lights;
//         big hit arm: target goes dark (no outer ring) + legging_1 only;
//         completed: centre ring + padding + legging 1/2/3; highlighted arm: active
//         pattern + flowing arrows. R is powered while activating/activated.
//       - wrong / duplicate hits (non-highlighted arm, already-hit arm) are ignored
//         like Rust's FUNNY=true: no state change and no failure, only rejected-hit
//         statistics. Set rune_wrong_hit_fails=true ("Strict rules") for the literal
//         2027 rule where hitting a non-highlighted arm fails the activation.
//   * primary 2.5 s timeout and 20 s global timeout fail the activation; the optional
//     big secondary window expiring is not a failure.
//   * The 2027 five-group / up-to-10-hit big structure is kept (Rust's Large mode only
//     ever activates each arm once and completes at 5 hits); the 20 s global window
//     starts when entering activating (Rust rebuilds it each round).
//
// Visual state is driven through per-geom materials: hidden = alpha 0 / emission 0,
// visible = team colour blended toward white by light_whiteness, alpha 1, emission 1.
// See docs/RUNE_实现记录.md for the exact mapping and rule references.
struct RuneSettings {
  std::array<double, 3> center{-1.0, 0.0, 2.6};  // rune centre in world metres
  double heading = 0.0;                          // face yaw about world Z [rad]; 0 faces -X
  bool big = false;                              // false = small rune, true = big rune
  int direction = -1;                            // resolved: -1 CW, +1 CCW (facing the rune)
  int color = 1;                                 // 0 red, 1 blue
  double light_whiteness = 0.06;                 // glow blend toward white [0,1]
  bool auto_start = true;                        // enter activating after inactive_delay
  double inactive_delay = 1.0;                   // [s]
  double activated_hold = 6.0;                   // [s]; 0 = rule gain duration (30-60 s)
  double failed_hold = 1.5;                      // [s]
  bool wrong_hit_fails = false;                  // false = Rust FUNNY (default); true = 2027 strict
  unsigned int seed = 1;                         // 0 = random_device
  int activation_count = 0;                      // initial cumulative big activations (0..2)
};

class RuneTarget {
 public:
  static constexpr int kArmCount = 5;
  static constexpr double kArmRadius = 0.7;          // centre to target centre [m]
  static constexpr double kTargetRadius = 0.150;     // effective detection radius [m]
  static constexpr double kTargetDiameter = 0.308;   // physical target disc [m]
  static constexpr double kArmSpacing = 2 * mjPI / 5;
  static constexpr double kSmallSpeed = mjPI / 3;    // rad/s, small and non-activating big
  static constexpr double kPrimaryWindow = 2.5;      // s
  static constexpr double kSecondaryWindow = 1.0;    // s (big, after first hit)
  static constexpr double kGlobalWindow = 20.0;      // s
  static constexpr double kRingWidth = 0.015;        // m per ring
  static constexpr double kSmallGainDuration = 45.0; // s
  static constexpr double kBigAmplitudeMin = 0.780;
  static constexpr double kBigAmplitudeMax = 1.045;
  static constexpr double kBigOmegaMin = 1.884;
  static constexpr double kBigOmegaMax = 2.000;
  static constexpr double kBigSpeedOffset = 2.090;

  RuneTarget(const Config& config, mjModel* model);

  const RuneSettings& Settings() const { return settings_; }
  double InitialAngle() const { return initial_angle_; }

  // Validates and applies pose/heading/colour/whiteness and rule options live. A mode
  // (small <-> big) change restarts the practice run while keeping the cumulative big
  // activation count. No mj_setConst is needed: all rune geometry is authored in XML.
  void Configure(const RuneSettings& value, mjData* data);
  void Apply(mjData* data);
  void Advance(double dt, mjData* data);
  // Full scene reset: restores startup settings, cumulative activation count, state and
  // rune hit statistics (mirrors ProjectilePool::Reset).
  void Reset(mjData* data);
  // Session hit statistics only (HIT STATISTICS reset button); mechanics continue.
  void ResetStatistics();

  bool Enabled() const { return enabled_; }
  void SetEnabled(bool enabled, mjData* data);
  // Start/restart a practice activation from group 1 (UI Restart run / /sim/rune_trigger).
  void Trigger(mjData* data);
  void SetLightWhiteness(double whiteness);

  // Called from ProjectilePool's hit callback for target_type == "rune". Fills the
  // rune_* event fields and applies the state transition/visual feedback immediately.
  void HandleContact(HitEvent& event, mjData* data);

  RuneSnapshot Snapshot(const mjData* data = nullptr) const;
  // World pose helpers for tests / diagnostics.
  std::array<double, 3> TargetCenter(int arm, const mjData* data) const;
  std::array<double, 3> FaceNormal(const mjData* data) const;
  std::array<double, 3> TargetNormal(int arm, const mjData* data) const;

  // Effective detection radius [m] for the current cumulative activation count.
  double DetectionRadius() const;
  // Current signed instantaneous angular speed [rad/s].
  double AngularSpeed() const;

 private:
  // Toggleable visuals store the MuJoCo material id of their unique glow material.
  struct Visual {
    int target_active = -1;
    int target_activated = -1;
    int target_completed = -1;
    int padding = -1;
    int legging_1 = -1;
    int legging_2 = -1;
    int legging_3 = -1;
    int arrows = -1;
  };

  int Id(mjtObj type, const std::string& name) const;
  void BindObjects();
  void ResetRun();
  void EnterInactive();
  void EnterActivating();
  void EnterActivated();
  void EnterFailed(const char* reason);
  void ChooseGroup();
  void UpdateDetectionSettings();
  void UpdateBenefit();
  void UpdateAngularState();
  void AdvanceRotation(double dt);
  void SeedRandom();
  double RollBigAmplitude();
  double RollBigOmega();
  int PickArm(const std::vector<int>& candidates);
  void ApplyVisuals();
  void ApplyLampMaterials();
  void SetMaterial(int material_id, bool visible, bool glow);
  void WritePose(mjData* data) const;

  bool enabled_ = true;
  mjModel* model_;
  mjData* data_ = nullptr;
  RuneSettings settings_, initial_;
  double initial_angle_ = 0.0;

  // MuJoCo objects.
  int center_mocap_ = -1;
  int pedestal_body_ = -1;
  int hub_body_ = -1;
  int rotor_body_ = -1;
  int qpos_ = -1, dof_ = -1;
  std::array<int, kArmCount> arm_bodies_{};
  std::array<int, kArmCount> hitboxes_{};
  std::array<Visual, kArmCount> visuals_{};
  int r_powered_ = -1, r_unpowered_ = -1;
  std::array<std::array<int, 5>, kArmCount> progress_materials_{};
  std::string direction_mode_ = "cw";
  std::string initial_direction_mode_ = "cw";

  // Mechanics.
  RuneState state_ = RuneState::kInactive;
  double clock_ = 0.0;
  double state_start_ = 0.0;
  double inactive_deadline_ = 0.0;
  double target_deadline_ = 0.0;
  double secondary_deadline_ = 0.0;
  double global_deadline_ = 0.0;
  double hold_deadline_ = 0.0;
  int progress_ = 0;  // completed groups 0..5
  bool secondary_ = false;
  std::array<int, 2> targets_{-1, -1};
  std::array<int, 5> arm_hits_{};
  std::vector<int> rings_;
  int hits_ = 0;
  int activation_count_ = 0;
  int total_activations_ = 0;
  std::string last_outcome_;

  // Rotation. angle_ is unwrapped; qpos receives the wrapped value.
  double angle_ = 0.0;
  double angle0_ = 0.0;
  double activating_t_ = 0.0;
  double big_a_ = 1.0;
  double big_omega_ = 2.0;
  double angular_speed_ = 0.0;

  // Gain (rule tables).
  double gain_duration_ = 0.0;
  int attack_percent_ = 0;
  int defense_percent_ = 0;
  int cooling_multiplier_ = 0;
  int experience_ = 0;
  double average_ring_ = 0.0;

  // Session statistics (reset by ResetStatistics / Reset).
  std::uint64_t contacts_ = 0;
  std::uint64_t accepted_hits_ = 0;
  std::array<std::uint64_t, kArmCount> plate_hits_{};
  std::uint64_t rejected_hits_ = 0;

  std::mt19937 rng_{1};
};

}  // namespace rm_auto_aim_sim
