// Power Rune mechanics, visuals, hit feedback and projectile contact tests.
// Rules: RMUC 2027 V1.0.0 section 5.6.3; model: Rust simulator POWER.glb.
#include <cmath>
#include <cstdint>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

#include "rm_auto_aim_sim/engine.hpp"

namespace aim = rm_auto_aim_sim;
namespace {
constexpr double kPi = 3.14159265358979323846;

void Check(bool ok, const std::string& message) {
  if (!ok) throw std::runtime_error(message);
}
bool Near(double a, double b, double tol = 1e-6) { return std::abs(a - b) <= tol; }
bool AngleNear(double a, double b, double tol = 1e-6) {
  return std::abs(std::remainder(a - b, 2 * kPi)) <= tol;
}

double MatAlpha(const aim::Engine& engine, const std::string& geom_name) {
  const int geom = mj_name2id(engine.Model(), mjOBJ_GEOM, geom_name.c_str());
  Check(geom >= 0, "Missing rune geom " + geom_name);
  const int material = engine.Model()->geom_matid[geom];
  Check(material >= 0, "Missing material for " + geom_name);
  return engine.Model()->mat_rgba[4 * material + 3];
}
double MatEmission(const aim::Engine& engine, const std::string& geom_name) {
  const int geom = mj_name2id(engine.Model(), mjOBJ_GEOM, geom_name.c_str());
  const int material = engine.Model()->geom_matid[geom];
  return engine.Model()->mat_emission[material];
}
bool Visible(const aim::Engine& engine, const std::string& geom_name) {
  return MatAlpha(engine, geom_name) > 0.5;
}
bool Glowing(const aim::Engine& engine, const std::string& geom_name) {
  return Visible(engine, geom_name) && MatEmission(engine, geom_name) > 0.5;
}

std::string ArmGeom(int arm, const std::string& suffix) {
  return "rune_t" + std::to_string(arm) + "_" + suffix;
}

void Forward(aim::Engine& engine) { mj_forward(engine.Model(), engine.Data()); }

// Advances only the rune mechanics/rotation on the engine's own mjData (no physics).
// This isolates rule timers from the 2000 Hz projectile simulation and is much faster.
void AdvanceRune(aim::Engine& engine, double seconds, double dt = 0.01) {
  auto* rune = engine.Rune();
  Check(rune != nullptr, "Rune target missing");
  const int steps = static_cast<int>(std::llround(seconds / dt));
  for (int i = 0; i < steps; ++i) rune->Advance(dt, engine.Data());
  Forward(engine);
}

aim::RuneSettings SettingsFromEngine(aim::Engine& engine) { return engine.Rune()->Settings(); }

void ConfigureSmall(aim::Engine& engine) {
  auto settings = SettingsFromEngine(engine);
  settings.big = false;
  engine.Rune()->Configure(settings, engine.Data());
}
void ConfigureBig(aim::Engine& engine) {
  auto settings = SettingsFromEngine(engine);
  settings.big = true;
  engine.Rune()->Configure(settings, engine.Data());
}

std::uint64_t shot_counter = 0;

// Synthetic front-side hit at a known radial offset (mm) on `arm`, using the live arm
// pose. Mirrors what ProjectilePool reports: contact on the front face, velocity along
// the inward face normal.
aim::HitEvent Hit(aim::Engine& engine, int arm, double radial_mm) {
  auto* rune = engine.Rune();
  Check(rune != nullptr, "Rune target missing");
  const auto center = rune->TargetCenter(arm, engine.Data());
  const auto normal = rune->TargetNormal(arm, engine.Data());
  aim::HitEvent event;
  event.shot_id = ++shot_counter;
  event.time = engine.Data()->time;
  event.target_type = "rune";
  event.rune_index = arm;
  event.geom_name = "rune_hitbox_" + std::to_string(arm);
  // Contact on the front face, then a radial offset along world +Z projected into the
  // target plane (the face normal is always horizontal, so +Z is perpendicular to it).
  event.position = {center[0] + normal[0] * 0.005, center[1] + normal[1] * 0.005,
                    center[2] + normal[2] * 0.005};
  const double radial = radial_mm / 1000.0;
  const double z_dot_n = normal[2];
  event.position[0] += (-z_dot_n * normal[0]) * radial;
  event.position[1] += (-z_dot_n * normal[1]) * radial;
  event.position[2] += (1.0 - z_dot_n * normal[2]) * radial;
  event.velocity = {-normal[0] * 25.0, -normal[1] * 25.0, -normal[2] * 25.0};
  rune->HandleContact(event, engine.Data());
  return event;
}

int RemainingTarget(const aim::RuneSnapshot& snapshot) {
  return snapshot.targets[0] >= 0 ? snapshot.targets[0] : snapshot.targets[1];
}

int NonHighlightedArm(const aim::RuneSnapshot& snapshot) {
  for (int arm = 0; arm < 5; ++arm)
    if (snapshot.targets[0] != arm && snapshot.targets[1] != arm) return arm;
  return -1;
}

void CheckArmVisualsDark(aim::Engine& engine, int arm) {
  const std::string prefix = "arm " + std::to_string(arm) + ": ";
  Check(!Visible(engine, ArmGeom(arm, "target_active")), prefix + "target_active should be hidden");
  Check(!Visible(engine, ArmGeom(arm, "target_activated")),
        prefix + "target_activated should be hidden");
  Check(!Visible(engine, ArmGeom(arm, "target_completed")),
        prefix + "target_completed should be hidden");
  Check(!Visible(engine, ArmGeom(arm, "padding")), prefix + "padding should be hidden");
  Check(!Visible(engine, ArmGeom(arm, "legging_1")), prefix + "legging_1 should be hidden");
  Check(!Visible(engine, ArmGeom(arm, "legging_2")), prefix + "legging_2 should be hidden");
  Check(!Visible(engine, ArmGeom(arm, "legging_3")), prefix + "legging_3 should be hidden");
  Check(!Visible(engine, ArmGeom(arm, "arrows")), prefix + "arrows should be hidden");
  for (int k = 0; k < 5; ++k)
    Check(!Visible(engine, ArmGeom(arm, "progress_" + std::to_string(k))),
          prefix + "progress segment should be hidden");
}

void CheckAllArmsDark(aim::Engine& engine) {
  for (int arm = 0; arm < 5; ++arm) CheckArmVisualsDark(engine, arm);
  Check(Visible(engine, "rune_r_unpowered"), "R unpowered should be visible");
  Check(!Visible(engine, "rune_r_powered"), "R powered should be hidden");
}

void CheckActivatedVisuals(aim::Engine& engine) {
  for (int arm = 0; arm < 5; ++arm) {
    Check(!Visible(engine, ArmGeom(arm, "target_active")), "activated: target_active off");
    Check(!Visible(engine, ArmGeom(arm, "target_activated")), "activated: target_activated off");
    Check(Visible(engine, ArmGeom(arm, "target_completed")), "activated: target_completed on");
    Check(Visible(engine, ArmGeom(arm, "padding")), "activated: padding on");
    Check(Visible(engine, ArmGeom(arm, "legging_1")), "activated: legging_1 on");
    Check(Visible(engine, ArmGeom(arm, "legging_2")), "activated: legging_2 on");
    Check(Visible(engine, ArmGeom(arm, "legging_3")), "activated: legging_3 on");
    Check(!Visible(engine, ArmGeom(arm, "arrows")), "activated: arrows off");
    for (int k = 0; k < 5; ++k)
      Check(Visible(engine, ArmGeom(arm, "progress_" + std::to_string(k))),
            "activated: progress segment on");
  }
  Check(Visible(engine, "rune_r_powered"), "activated: R powered");
  Check(!Visible(engine, "rune_r_unpowered"), "activated: R unpowered off");
}

// Completes one small-rune group: hit the highlighted arm. Rust-style hit feedback
// selects the next un-hit arm in the same instant (no dark gap, no flash), so there is
// nothing to wait for.
void SmallHitAndSettle(aim::Engine& engine, double radial_mm) {
  auto snapshot = engine.Rune()->Snapshot();
  Check(snapshot.state == aim::RuneState::kActivating, "small: expected activating");
  Check(!snapshot.blackout, "small: Rust feedback has no blackout");
  Check(snapshot.targets[0] >= 0, "small: expected one highlighted arm");
  const auto event = Hit(engine, snapshot.targets[0], radial_mm);
  Check(event.rune_hit, "small: highlighted hit must be accepted");
  snapshot = engine.Rune()->Snapshot();
  Check(snapshot.blackout == false, "small: hit must not start a blackout");
  if (snapshot.state == aim::RuneState::kActivating)
    Check(snapshot.targets[0] >= 0, "small: next arm must highlight immediately");
}

// Completes one big-rune group with two controlled hits. The next group (or activation)
// is selected immediately after the second hit (Rust feedback, no dark gap).
void BigHitPair(aim::Engine& engine, double first_mm, double second_mm) {
  auto snapshot = engine.Rune()->Snapshot();
  Check(snapshot.state == aim::RuneState::kActivating && !snapshot.blackout,
        "big: expected highlights on");
  Check(snapshot.targets[0] >= 0 && snapshot.targets[1] >= 0 &&
            snapshot.targets[0] != snapshot.targets[1],
        "big: expected two distinct highlighted arms");
  const int first = snapshot.targets[0];
  const int second = snapshot.targets[1];
  auto event = Hit(engine, first, first_mm);
  Check(event.rune_hit, "big: first hit must be accepted");
  event = Hit(engine, second, second_mm);
  Check(event.rune_hit, "big: second hit must be accepted");
  snapshot = engine.Rune()->Snapshot();
  Check(snapshot.blackout == false, "big: second hit must not start a blackout");
  if (snapshot.state == aim::RuneState::kActivating)
    Check(snapshot.targets[0] >= 0 && snapshot.targets[1] >= 0,
          "big: next group must highlight immediately");
}

void TestPoseAndMaterials(aim::Engine& engine) {
  auto* rune = engine.Rune();
  Check(rune != nullptr, "Rune target missing from lab scene");
  Check(rune->Enabled(), "Rune should start enabled from config");
  const auto initial = rune->Snapshot();
  Check(initial.state == aim::RuneState::kInactive, "Rune should start inactive");
  Check(initial.enabled && initial.big && initial.color == 1 && initial.direction == -1,
        "Startup snapshot mismatch");
  Check(Near(initial.center[0], -2.0) && Near(initial.center[1], 0.0) &&
            Near(initial.center[2], 2.6),
        "Startup rune centre mismatch");

  // Five arms on a 0.7 m circle, 72 degrees apart, facing -X at heading 0.
  for (int arm = 0; arm < 5; ++arm) {
    const double theta = arm * 2 * kPi / 5;
    const auto center = rune->TargetCenter(arm, engine.Data());
    Check(Near(center[0], -2.0) && Near(center[1], -0.7 * std::cos(theta), 2e-6) &&
              Near(center[2], 2.6 + 0.7 * std::sin(theta), 2e-6),
          "Arm target centre orbit mismatch");
    const auto normal = rune->TargetNormal(arm, engine.Data());
    Check(Near(normal[0], -1.0) && Near(normal[1], 0.0, 1e-6) && Near(normal[2], 0.0, 1e-6),
          "Arm face normal must point to -X at heading 0");
    const auto face = rune->FaceNormal(engine.Data());
    Check(Near(face[0], -1.0) && Near(face[1], 0.0, 1e-6), "Face normal mismatch");
    const int geom = mj_name2id(engine.Model(), mjOBJ_GEOM,
                                ("rune_hitbox_" + std::to_string(arm)).c_str());
    Check(geom >= 0, "Rune hitbox missing");
    const auto* hit_pos = engine.Data()->geom_xpos + 3 * geom;
    Check(Near(hit_pos[0], center[0], 1e-6) && Near(hit_pos[1], center[1], 1e-6) &&
              Near(hit_pos[2], center[2], 1e-6),
          "Hitbox must sit at the target centre");
    Check(Near(engine.Model()->geom_size[3 * geom], 0.150, 1e-6) &&
              Near(engine.Model()->geom_size[3 * geom + 1], 0.010, 1e-6),
          "Hitbox must be a 150 mm radius, 20 mm thick cylinder");
  }
  Check(MatAlpha(engine, "rune_pedestal_mesh") > 0.5 && MatAlpha(engine, "rune_frame_mesh") > 0.5,
        "Dark structure should always be visible");
  CheckAllArmsDark(engine);

  // Trigger: R powers on; the highlighted arm(s) show the target pattern + arrows.
  rune->Trigger(engine.Data());
  Forward(engine);
  auto snapshot = rune->Snapshot();
  Check(snapshot.state == aim::RuneState::kActivating, "Trigger must start activating");
  Check(snapshot.targets[0] >= 0, "Starting highlight missing");
  if (snapshot.big)
    Check(snapshot.targets[1] >= 0 && snapshot.targets[1] != snapshot.targets[0],
          "Big rune must highlight two arms");
  else
    Check(snapshot.targets[1] == -1, "Small rune must highlight one arm");
  Check(Glowing(engine, "rune_r_powered") && !Visible(engine, "rune_r_unpowered"),
        "R mark must be powered while activating");
  for (int arm = 0; arm < 5; ++arm) {
    const bool selected = snapshot.targets[0] == arm || snapshot.targets[1] == arm;
    Check(Visible(engine, ArmGeom(arm, "target_active")) == selected,
          "Only highlighted arms show target_active");
    Check(Visible(engine, ArmGeom(arm, "arrows")) == selected,
          "Only highlighted arms show arrow flow");
    Check(!Visible(engine, ArmGeom(arm, "padding")), "padding must stay off while activating");
    Check(!Visible(engine, ArmGeom(arm, "target_activated")), "no hit arm yet");
    for (int k = 0; k < 5; ++k)
      Check(!Visible(engine, ArmGeom(arm, "progress_" + std::to_string(k))),
            "no progress segments at display 0");
  }
  // Blue team colour + 6 % white mix, emission on.
  const int mat_geom = mj_name2id(engine.Model(), mjOBJ_GEOM,
                                  ArmGeom(snapshot.targets[0], "target_active").c_str());
  const int mat = engine.Model()->geom_matid[mat_geom];
  const float* rgba = engine.Model()->mat_rgba + 4 * mat;
  Check(Near(rgba[0], 0.02 + 0.98 * 0.06, 1e-5) && Near(rgba[1], 0.12 + 0.88 * 0.06, 1e-5) &&
            Near(rgba[2], 1.0, 1e-6) && Near(rgba[3], 1.0, 1e-6),
        "Blue rune glow material colour wrong");
  Check(MatEmission(engine, ArmGeom(snapshot.targets[0], "target_active")) == 1.0,
        "Glow emission must be 1");

  // Runtime pose / heading / colour edits.
  auto settings = rune->Settings();
  settings.center = {1.5, -0.25, 2.0};
  settings.heading = kPi / 2;
  settings.color = 0;
  settings.light_whiteness = 0.5;
  rune->Configure(settings, engine.Data());
  Forward(engine);
  snapshot = rune->Snapshot();
  const auto arm0 = rune->TargetCenter(0, engine.Data());
  // heading +90 deg: face normal -X -> -Y; arm 0 (+X local) -> world +X.
  Check(AngleNear(snapshot.heading, kPi / 2) && snapshot.color == 0, "Configure snapshot");
  const auto face = rune->FaceNormal(engine.Data());
  Check(Near(face[0], 0.0, 1e-6) && Near(face[1], -1.0, 1e-6) && Near(face[2], 0.0, 1e-6),
        "Heading rotation of face normal failed");
  Check(Near(arm0[0], 1.5 + 0.7, 1e-6) && Near(arm0[1], -0.25, 1e-6) && Near(arm0[2], 2.0, 1e-6),
        "Heading rotation of arm positions failed");
  const int red_geom = mj_name2id(engine.Model(), mjOBJ_GEOM,
                                  ArmGeom(snapshot.targets[0], "target_active").c_str());
  const int red_mat = engine.Model()->geom_matid[red_geom];
  const float* red = engine.Model()->mat_rgba + 4 * red_mat;
  Check(Near(red[0], 1.0, 1e-5) && Near(red[1], 0.03 + 0.97 * 0.5, 1e-5) &&
            Near(red[2], 0.02 + 0.98 * 0.5, 1e-5),
        "Red team colour / whiteness wrong");
  rune->SetLightWhiteness(0.0);
  Check(Near(engine.Model()->mat_rgba[4 * red_mat + 1], 0.03, 1e-5),
        "SetLightWhiteness failed");

  // Disabled module is parked far away and freezes while keeping its state.
  const int mocap = engine.Model()->body_mocapid[mj_name2id(engine.Model(), mjOBJ_BODY, "rune_center")];
  rune->SetEnabled(false, engine.Data());
  Check(std::abs(engine.Data()->mocap_pos[3 * mocap] - 1000.0) < 1e-6,
        "Disabled rune must be parked outside the arena");
  const auto parked = rune->Snapshot();
  rune->Advance(1.0, engine.Data());
  const auto frozen = rune->Snapshot();
  Check(frozen.state == parked.state && Near(frozen.angle, parked.angle, 1e-12),
        "Disabled rune must freeze mechanics/rotation");
  Check(!rune->Enabled(), "Enabled flag mismatch");
  rune->SetEnabled(true, engine.Data());
  Forward(engine);
  Check(rune->Enabled() && Near(engine.Data()->mocap_pos[3 * mocap], 1.5),
        "Re-enabling rune failed");
  // Reset restores the startup pose/settings and inactive state.
  rune->Reset(engine.Data());
  snapshot = rune->Snapshot();
  Check(snapshot.state == aim::RuneState::kInactive && snapshot.color == 1 &&
            Near(snapshot.center[0], -2.0) && Near(snapshot.heading, 0.0),
        "Rune reset did not restore startup settings");
}

void TestSmallRun(aim::Engine& engine) {
  ConfigureSmall(engine);
  auto* rune = engine.Rune();
  rune->ResetStatistics();
  rune->Trigger(engine.Data());
  Forward(engine);
  auto snapshot = rune->Snapshot();
  Check(snapshot.state == aim::RuneState::kActivating && snapshot.big == false,
        "Small run must start activating");
  Check(snapshot.angle == 0.0 || Near(snapshot.angle, 0.0, 1e-9), "Initial angle expected 0");
  Check(Near(snapshot.target_remaining, 2.5, 1e-9) && Near(snapshot.global_remaining, 20.0, 1e-9),
        "Initial small timers wrong");
  Check(snapshot.detection_radius == 0.150, "Small detection radius must stay 150 mm");
  Check(!snapshot.blackout && snapshot.flash_arm == -1, "Rust feedback has no blackout/flash");

  // Constant clockwise rotation: -pi/3 rad/s, independent of state.
  AdvanceRune(engine, 0.5);
  snapshot = rune->Snapshot();
  Check(AngleNear(snapshot.angle, -0.5 * kPi / 3, 1e-9), "Small clockwise speed wrong");
  Check(Near(snapshot.angular_speed, -kPi / 3, 1e-9), "Small angular speed snapshot wrong");
  Check(Near(snapshot.target_remaining, 2.0, 1e-9), "Primary timer did not tick");
  const int first_arm = snapshot.targets[0];
  Check(first_arm >= 0, "No small target");

  // Hit 1: centre -> ring 10. Rust hit feedback (power_rune.rs / visibility.rs):
  //   * hit arm immediately shows target_activated + legging_1/2/3 (fully lit arm),
  //     target_active and arrows off, padding off;
  //   * the next un-hit arm is highlighted in the same instant (target_active + arrows);
  //   * there is no 200 ms dark gap and no hit flash.
  auto event = Hit(engine, first_arm, 0.0);
  Check(event.rune_hit && event.rune_ring == 10 && event.rune_outcome == "accepted",
        "Small hit 1 event wrong");
  Check(event.rune_radial_mm == 0.0, "Radial mm wrong");
  snapshot = rune->Snapshot();
  Check(snapshot.progress == 1 && snapshot.hits == 1 && snapshot.state == aim::RuneState::kActivating,
        "Small hit 1 state wrong");
  Check(!snapshot.blackout, "Small hit must not insert a dark gap");
  Check(snapshot.flash_arm == -1, "Rust feedback has no hit flash");
  Check(snapshot.targets[0] >= 0 && snapshot.targets[0] != first_arm,
        "Next un-hit arm must highlight immediately");
  const int second_arm = snapshot.targets[0];
  Check(snapshot.arm_hits[first_arm] == 1, "arm_hits not updated");
  Check(!Visible(engine, ArmGeom(first_arm, "target_active")),
        "Hit arm pending pattern must turn off");
  Check(Glowing(engine, ArmGeom(first_arm, "target_activated")), "Hit arm outer ring must light");
  Check(Glowing(engine, ArmGeom(first_arm, "legging_1")) &&
            Glowing(engine, ArmGeom(first_arm, "legging_2")) &&
            Glowing(engine, ArmGeom(first_arm, "legging_3")),
        "Small hit arm must be fully lit");
  Check(!Visible(engine, ArmGeom(first_arm, "arrows")), "Hit arm arrows off");
  Check(!Visible(engine, ArmGeom(first_arm, "padding")), "Small hit arm padding stays off");
  for (int k = 0; k < 5; ++k)
    Check(!Visible(engine, ArmGeom(first_arm, "progress_" + std::to_string(k))),
          "Small rune shows no progress bars");
  Check(Glowing(engine, ArmGeom(second_arm, "target_active")) &&
            Glowing(engine, ArmGeom(second_arm, "arrows")),
        "Next highlighted arm must light its target pattern and arrows");
  Check(!Visible(engine, ArmGeom(second_arm, "target_activated")) &&
            !Visible(engine, ArmGeom(second_arm, "legging_1")) &&
            !Visible(engine, ArmGeom(second_arm, "legging_2")) &&
            !Visible(engine, ArmGeom(second_arm, "legging_3")),
        "Pending arm must not show completed hit lights");
  for (int arm = 0; arm < 5; ++arm)
    if (arm != first_arm && arm != second_arm) CheckArmVisualsDark(engine, arm);
  Check(Glowing(engine, "rune_r_powered") && !Visible(engine, "rune_r_unpowered"),
        "R stays powered while activating");
  Check(snapshot.target_remaining > 2.49 && snapshot.target_remaining <= 2.5 + 1e-9,
        "Next group timer must reset to 2.5 s immediately");

  // The feedback is stable as time advances: hit arm stays lit, pending arm stays
  // highlighted, no flicker/blackout and no flash to decay.
  AdvanceRune(engine, 0.2);
  snapshot = rune->Snapshot();
  Check(snapshot.state == aim::RuneState::kActivating && !snapshot.blackout &&
            snapshot.flash_arm == -1,
        "Small feedback must not change after the hit instant");
  Check(Glowing(engine, ArmGeom(first_arm, "target_activated")) &&
            Glowing(engine, ArmGeom(first_arm, "legging_1")) &&
            Glowing(engine, ArmGeom(second_arm, "target_active")) &&
            Glowing(engine, ArmGeom(second_arm, "arrows")),
        "Small hit/pending lights must persist");
  Check(Near(snapshot.target_remaining, 2.3, 1e-9), "New group timer tick wrong");

  // Hit 2: 50 mm -> ring 7 (ceil(50/15)=4 -> 7). Next arm highlights immediately and
  // small never re-highlights an arm that was already hit.
  event = Hit(engine, second_arm, 50.0);
  Check(event.rune_hit && event.rune_ring == 7, "Ring 7 mapping wrong");
  snapshot = rune->Snapshot();
  Check(snapshot.progress == 2 && snapshot.hits == 2 && snapshot.state == aim::RuneState::kActivating,
        "Progress after 2 groups");
  Check(snapshot.targets[0] >= 0 && snapshot.targets[0] != first_arm &&
            snapshot.targets[0] != second_arm,
        "Small rune must highlight an un-hit arm immediately");
  int third_arm = snapshot.targets[0];
  Check(!Visible(engine, ArmGeom(third_arm, "target_activated")) &&
            Glowing(engine, ArmGeom(third_arm, "target_active")),
        "Third arm pending visuals wrong");

  // Hit 3: 16 mm -> ring 9; Hit 4: 150 mm -> ring 1; Hit 5: 149 mm -> ring 1 (activated).
  event = Hit(engine, third_arm, 16.0);
  Check(event.rune_hit && event.rune_ring == 9, "Ring 9 mapping wrong");
  snapshot = rune->Snapshot();
  Check(snapshot.progress == 3 && snapshot.targets[0] >= 0, "Third group did not advance");
  const int fourth_arm = snapshot.targets[0];
  Check(fourth_arm != first_arm && fourth_arm != second_arm && fourth_arm != third_arm,
        "Small rune must not repeat arms");
  event = Hit(engine, fourth_arm, 150.0);
  Check(event.rune_hit && event.rune_ring == 1, "Ring 1 boundary mapping wrong");
  snapshot = rune->Snapshot();
  Check(snapshot.progress == 4 && snapshot.targets[0] >= 0, "Fourth group did not advance");
  const int fifth_arm = snapshot.targets[0];
  Check(fifth_arm != first_arm && fifth_arm != second_arm && fifth_arm != third_arm &&
            fifth_arm != fourth_arm,
        "Small rune must hit all five arms once");
  // Before the final hit: four hit arms fully lit and the fifth pending.
  for (int arm : {first_arm, second_arm, third_arm, fourth_arm}) {
    Check(Glowing(engine, ArmGeom(arm, "target_activated")) &&
              Glowing(engine, ArmGeom(arm, "legging_1")) &&
              Glowing(engine, ArmGeom(arm, "legging_2")) &&
              Glowing(engine, ArmGeom(arm, "legging_3")),
          "Small hit arm must stay fully lit");
    Check(!Visible(engine, ArmGeom(arm, "target_active")) &&
              !Visible(engine, ArmGeom(arm, "arrows")),
          "Small hit arm must not show pending pattern/arrows");
  }
  event = Hit(engine, fifth_arm, 149.0);
  Check(event.rune_hit && event.rune_ring == 1 && event.rune_outcome == "activated",
        "Final small hit should activate");
  Forward(engine);
  snapshot = rune->Snapshot();
  Check(snapshot.state == aim::RuneState::kActivated && snapshot.progress == 5,
        "Small run should be activated after five groups");
  Check(snapshot.hits == 5 && snapshot.rings.size() == 5, "Small hit count/ring history wrong");
  const std::vector<int> expected_rings = {10, 7, 9, 1, 1};
  Check(snapshot.rings == expected_rings, "Small ring history wrong");
  Check(snapshot.activation_count == 0, "Small rune must not increase big activation count");
  Check(snapshot.total_activations == 1, "Total activation count wrong");
  Check(Near(snapshot.gain_duration, 45.0) && snapshot.defense_percent == 25 &&
            snapshot.experience == 1200 && snapshot.attack_percent == 0 &&
            snapshot.cooling_multiplier == 0,
        "Small rune gain table wrong");
  Check(snapshot.targets[0] == -1 && snapshot.targets[1] == -1, "Activated clears highlights");
  Check(snapshot.flash_arm == -1 && !snapshot.blackout, "No flash/blackout on activation");
  CheckActivatedVisuals(engine);
  Check(snapshot.accepted_hits == 5 && snapshot.contacts == 5 && snapshot.rejected_hits == 0 &&
            Near(snapshot.hit_rate, 1.0),
        "Rune hit statistics wrong");
  for (int arm = 0; arm < 5; ++arm) Check(snapshot.plate_hits[arm] == 1, "Per-arm plate hits wrong");

  // Activated hold (0.6 s in the fixture): still activated at 0.5 s, inactive by 0.7 s.
  AdvanceRune(engine, 0.5);
  Check(rune->Snapshot().state == aim::RuneState::kActivated, "Activated hold ended too early");
  AdvanceRune(engine, 0.2);
  snapshot = rune->Snapshot();
  Check(snapshot.state == aim::RuneState::kInactive, "Activated hold did not end");
  Check(snapshot.progress == 0 && snapshot.hits == 0, "Inactive must clear progress");
  Check(snapshot.last_outcome == "activated", "Last outcome should remain activated");
  CheckAllArmsDark(engine);
  // auto_start is false in the fixture: the rune stays inactive until triggered.
  AdvanceRune(engine, 1.0);
  Check(rune->Snapshot().state == aim::RuneState::kInactive, "auto_start=false must stay inactive");

  // ResetStatistics clears rune counters without touching mechanics.
  rune->ResetStatistics();
  snapshot = rune->Snapshot();
  Check(snapshot.contacts == 0 && snapshot.accepted_hits == 0 && snapshot.rejected_hits == 0 &&
            snapshot.plate_hits[0] == 0 && snapshot.hit_rate == 0.0,
        "Rune ResetStatistics failed");
  Check(snapshot.state == aim::RuneState::kInactive, "Statistics reset must not reset state");
}

void TestSmallFailures(aim::Engine& engine) {
  ConfigureSmall(engine);
  auto* rune = engine.Rune();
  // Strict rules (2027 literal): hitting a non-highlighted arm fails the activation.
  auto strict = SettingsFromEngine(engine);
  strict.wrong_hit_fails = true;
  rune->Configure(strict, engine.Data());
  rune->ResetStatistics();
  rune->Trigger(engine.Data());
  Forward(engine);
  auto snapshot = rune->Snapshot();
  const int good = snapshot.targets[0];
  const int bad = NonHighlightedArm(snapshot);
  Check(bad >= 0, "No non-highlighted arm");

  // Wrong arm (strict): rejects and fails the activation.
  auto event = Hit(engine, bad, 0.0);
  Check(!event.rune_hit && event.rune_outcome == "wrong_blade" && event.rune_ring == 0,
        "Wrong-arm event wrong");
  snapshot = rune->Snapshot();
  Check(snapshot.state == aim::RuneState::kFailed && snapshot.last_outcome == "wrong_blade",
        "Strict wrong-arm hit must fail the activation");
  Check(snapshot.progress == 0 && snapshot.hits == 0 && snapshot.rejected_hits == 1 &&
            snapshot.contacts == 1,
        "Wrong-arm stats/state wrong");
  CheckAllArmsDark(engine);
  Check(!Visible(engine, "rune_r_powered") && Visible(engine, "rune_r_unpowered"),
        "Failed state must power R off");
  AdvanceRune(engine, 0.2);
  Check(rune->Snapshot().state == aim::RuneState::kFailed, "failed_hold too short");
  AdvanceRune(engine, 0.15);
  Check(rune->Snapshot().state == aim::RuneState::kInactive, "Failed state must recover to inactive");

  // Primary 2.5 s timeout.
  rune->Trigger(engine.Data());
  Forward(engine);
  AdvanceRune(engine, 2.49);
  snapshot = rune->Snapshot();
  Check(snapshot.state == aim::RuneState::kActivating, "Timed out before 2.5 s");
  Check(Near(snapshot.target_remaining, 0.01, 1e-9), "Primary remaining wrong");
  AdvanceRune(engine, 0.02);
  snapshot = rune->Snapshot();
  Check(snapshot.state == aim::RuneState::kFailed && snapshot.last_outcome == "target_timeout",
        "2.5 s timeout must fail with target_timeout");
  AdvanceRune(engine, 0.35);
  Check(rune->Snapshot().state == aim::RuneState::kInactive, "Timeout recovery failed");

  // Outside emission radius: rejected, no failure, highlights stay.
  rune->ResetStatistics();
  rune->Trigger(engine.Data());
  Forward(engine);
  snapshot = rune->Snapshot();
  event = Hit(engine, snapshot.targets[0], 151.0);
  Check(!event.rune_hit && event.rune_outcome == "outside_detection" && event.rune_ring == 0,
        "Outside-detection event wrong");
  snapshot = rune->Snapshot();
  Check(snapshot.state == aim::RuneState::kActivating && snapshot.targets[0] >= 0 &&
            snapshot.rejected_hits == 1 && snapshot.contacts == 1,
        "Outside-detection must be rejected without failing");
  // Backside contact: ignored, not counted.
  {
    const int arm = snapshot.targets[0];
    const auto center = rune->TargetCenter(arm, engine.Data());
    const auto normal = rune->TargetNormal(arm, engine.Data());
    aim::HitEvent back;
    back.shot_id = ++shot_counter;
    back.target_type = "rune";
    back.rune_index = arm;
    back.position = {center[0] + normal[0] * 0.005, center[1] + normal[1] * 0.005,
                     center[2] + normal[2] * 0.005};
    back.velocity = {normal[0] * 25.0, normal[1] * 25.0, normal[2] * 25.0};
    rune->HandleContact(back, engine.Data());
    Check(!back.rune_hit && back.rune_outcome == "backside", "Backside contact must be ignored");
    snapshot = rune->Snapshot();
    Check(snapshot.contacts == 1 && snapshot.rejected_hits == 1 && snapshot.state == aim::RuneState::kActivating,
          "Backside contact must not change rune state/statistics");
  }

  // Strict rules + Rust timing: after a good hit the next arm highlights immediately and
  // the just-hit arm keeps its activated lights; hitting that now non-highlighted arm is
  // treated as a wrong target and fails the activation (literal 2027 rule).
  {
    snapshot = rune->Snapshot();
    const int hit_arm = snapshot.targets[0];
    event = Hit(engine, hit_arm, 0.0);
    Check(event.rune_hit && event.rune_outcome == "accepted", "Good hit before repeat test");
    snapshot = rune->Snapshot();
    Check(snapshot.state == aim::RuneState::kActivating && snapshot.targets[0] >= 0 &&
              snapshot.targets[0] != hit_arm,
          "Next arm must highlight immediately before repeat test");
    event = Hit(engine, hit_arm, 0.0);
    Check(!event.rune_hit && event.rune_outcome == "wrong_blade",
          "Re-hitting the just-hit arm is a wrong target");
    snapshot = rune->Snapshot();
    Check(snapshot.state == aim::RuneState::kFailed && snapshot.last_outcome == "wrong_blade" &&
              snapshot.progress == 0,
          "Strict repeat hit must fail and reset progress");
    AdvanceRune(engine, 0.35);
    Check(rune->Snapshot().state == aim::RuneState::kInactive, "Repeat-fail recovery");
  }

  // Four-hit state then wrong hit on a previously hit arm -> failure (non-highlighted).
  rune->Trigger(engine.Data());
  Forward(engine);
  for (int i = 0; i < 4; ++i) SmallHitAndSettle(engine, 0.0);
  snapshot = rune->Snapshot();
  Check(snapshot.progress == 4 && snapshot.state == aim::RuneState::kActivating, "Setup 4 groups");
  int hit_arm = -1;
  for (int arm = 0; arm < 5; ++arm)
    if (snapshot.arm_hits[arm] > 0 && snapshot.targets[0] != arm) hit_arm = arm;
  event = Hit(engine, hit_arm, 0.0);
  Check(!event.rune_hit && event.rune_outcome == "wrong_blade", "Re-hitting a lit arm is wrong");
  Check(rune->Snapshot().state == aim::RuneState::kFailed && rune->Snapshot().progress == 0,
        "Wrong re-hit must fail and reset progress");

  // Inactive contacts are ignored but counted as rejected (Reset restores startup settings).
  rune->Reset(engine.Data());
  rune->ResetStatistics();
  Forward(engine);
  event = Hit(engine, 0, 0.0);
  Check(!event.rune_hit && event.rune_outcome == "inactive", "Inactive contact outcome wrong");
  snapshot = rune->Snapshot();
  Check(snapshot.contacts == 1 && snapshot.rejected_hits == 1 && snapshot.accepted_hits == 0,
        "Inactive contact stats wrong");
}

void TestForgivingWrongHits(aim::Engine& base) {
  auto config = base.GetConfig();
  config.rune_wrong_hit_fails = false;
  config.rune_mode = "small";
  config.rune_auto_start = false;
  aim::Engine engine(config);
  auto* rune = engine.Rune();
  Check(!rune->Settings().wrong_hit_fails, "Rust FUNNY must be the forgiving default");
  rune->Trigger(engine.Data());
  Forward(engine);
  auto snapshot = rune->Snapshot();
  const int good = snapshot.targets[0];
  const int bad = NonHighlightedArm(snapshot);
  const auto event = Hit(engine, bad, 0.0);
  Check(!event.rune_hit && event.rune_outcome == "wrong_blade", "Forgiving wrong-arm event wrong");
  auto after = rune->Snapshot();
  Check(after.state == aim::RuneState::kActivating && after.targets == snapshot.targets,
        "Forgiving mode must keep the activation alive");
  Check(after.progress == 0 && after.hits == 0 && after.rejected_hits == 1 &&
            after.accepted_hits == 0 && after.last_outcome == "wrong_blade",
        "Forgiving wrong hit must not count as a hit");
  Check(Glowing(engine, ArmGeom(good, "target_active")) &&
            Glowing(engine, ArmGeom(good, "arrows")) && Glowing(engine, "rune_r_powered"),
        "Forgiving wrong hit must leave the pending target and R untouched");
  CheckArmVisualsDark(engine, bad);

  // A good hit still works and immediately highlights the next un-hit arm.
  auto good_event = Hit(engine, good, 0.0);
  Check(good_event.rune_hit && good_event.rune_outcome == "accepted",
        "Forgiving mode must accept a good hit");
  snapshot = rune->Snapshot();
  Check(snapshot.state == aim::RuneState::kActivating && snapshot.progress == 1 &&
            snapshot.hits == 1 && snapshot.targets[0] >= 0 && snapshot.targets[0] != good,
        "Forgiving good hit must advance immediately");

  // Duplicate hit on the arm that was just hit (now non-highlighted): Rust FUNNY ignores
  // it; no failure, no state/progress/visual change.
  const int pending = snapshot.targets[0];
  auto duplicate = Hit(engine, good, 0.0);
  Check(!duplicate.rune_hit && duplicate.rune_outcome == "wrong_blade",
        "Duplicate hit on a hit arm must be rejected");
  after = rune->Snapshot();
  Check(after.state == aim::RuneState::kActivating && after.progress == 1 && after.hits == 1 &&
            after.rejected_hits == 2 && after.accepted_hits == 1 &&
            after.arm_hits[good] == 1 && after.targets == snapshot.targets,
        "Forgiving duplicate hit must be ignored without state change");
  Check(Glowing(engine, ArmGeom(good, "target_activated")) &&
            Glowing(engine, ArmGeom(good, "legging_1")) &&
            Glowing(engine, ArmGeom(pending, "target_active")) &&
            Glowing(engine, ArmGeom(pending, "arrows")),
        "Forgiving duplicate hit must not disturb the hit/pending lights");

  // Complete the remaining groups, interleaving ignored wrong-arm hits.
  for (int i = 0; i < 4; ++i) {
    snapshot = rune->Snapshot();
    Check(snapshot.state == aim::RuneState::kActivating && snapshot.targets[0] >= 0,
          "Forgiving loop setup");
    auto hit_event = Hit(engine, snapshot.targets[0], 0.0);
    Check(hit_event.rune_hit, "Forgiving loop good hit");
    if (i < 3) {
      after = rune->Snapshot();
      const int stray = NonHighlightedArm(after);
      auto stray_event = Hit(engine, stray, 0.0);
      Check(!stray_event.rune_hit && stray_event.rune_outcome == "wrong_blade",
            "Stray hit must be rejected");
      after = rune->Snapshot();
      Check(after.state == aim::RuneState::kActivating && after.progress == i + 2 &&
                after.hits == i + 2,
            "Stray hit must not stop or undo progress in forgiving mode");
    }
  }
  after = rune->Snapshot();
  Check(after.state == aim::RuneState::kActivated && after.progress == 5 && after.hits == 5 &&
            after.accepted_hits == 5 && after.rejected_hits == 5,
        "Forgiving run should still activate after five accepted hits");

  // "Strict rules" restores the literal 2027 rule: wrong arm and duplicate hits fail.
  config.rune_wrong_hit_fails = true;
  aim::Engine strict(config);
  auto* strict_rune = strict.Rune();
  strict_rune->Trigger(strict.Data());
  Forward(strict);
  auto s = strict_rune->Snapshot();
  auto e = Hit(strict, NonHighlightedArm(s), 0.0);
  Check(!e.rune_hit && e.rune_outcome == "wrong_blade" &&
            strict_rune->Snapshot().state == aim::RuneState::kFailed &&
            strict_rune->Snapshot().last_outcome == "wrong_blade",
        "Strict wrong-arm hit must fail");
  strict_rune->Trigger(strict.Data());
  Forward(strict);
  s = strict_rune->Snapshot();
  const int strict_hit = s.targets[0];
  e = Hit(strict, strict_hit, 0.0);
  Check(e.rune_hit && e.rune_outcome == "accepted", "Strict good hit");
  e = Hit(strict, strict_hit, 0.0);
  Check(!e.rune_hit && e.rune_outcome == "wrong_blade" &&
            strict_rune->Snapshot().state == aim::RuneState::kFailed &&
            strict_rune->Snapshot().progress == 0,
        "Strict duplicate hit must fail the activation");
}

void TestBigRun(aim::Engine& engine) {
  ConfigureBig(engine);
  auto* rune = engine.Rune();
  rune->Reset(engine.Data());  // startup config is big in the fixture
  rune->ResetStatistics();
  rune->Trigger(engine.Data());
  Forward(engine);
  auto snapshot = rune->Snapshot();
  Check(snapshot.state == aim::RuneState::kActivating && snapshot.big, "Big run must start");
  Check(snapshot.targets[0] >= 0 && snapshot.targets[1] >= 0 &&
            snapshot.targets[0] != snapshot.targets[1],
        "Big run must highlight two distinct arms");
  Check(snapshot.detection_radius == 150.0 / 1000.0, "Big first-run detection radius");
  Check(snapshot.big_amplitude >= 0.780 && snapshot.big_amplitude <= 1.045,
        "a out of [0.780,1.045]");
  Check(snapshot.big_omega >= 1.884 && snapshot.big_omega <= 2.000, "omega out of [1.884,2.000]");
  Check(!snapshot.blackout && snapshot.flash_arm == -1, "Rust feedback has no blackout/flash");
  const double a = snapshot.big_amplitude;
  const double omega = snapshot.big_omega;
  const double b = 2.090 - a;
  Check(Near(snapshot.angular_speed, -(a * std::sin(0.0) + b), 1e-9),
        "Big rune activating speed at t=0 wrong");
  // Exact analytic integration: angle(t) = dir*(b*t + a/omega*(1-cos(omega*t))).
  for (int step = 1; step <= 25; ++step) {
    AdvanceRune(engine, 0.02);
    snapshot = rune->Snapshot();
    const double t = 0.02 * step;
    const double expected_angle = -(b * t + (a / omega) * (1.0 - std::cos(omega * t)));
    Check(AngleNear(snapshot.angle, expected_angle, 1e-7),
          "Big rune analytic angle integral mismatch");
    Check(Near(snapshot.angular_speed, -(a * std::sin(omega * t) + b), 1e-7),
          "Big rune speed formula mismatch");
    Check(Near(snapshot.activating_time, t, 1e-9), "activating_time mismatch");
  }
  Check(snapshot.angular_speed <= 1e-9, "Clockwise big rune speed must be negative");

  // Group 1 first hit (30 mm -> ring 9). Rust big-rune feedback:
  //   * hit arm's target pattern/arrows go dark and it shows legging_1 only (V frame +
  //     solid bar); no outer-ring flash, target_activated stays off;
  //   * the remaining highlighted arm keeps target_active + arrows for the 1 s window;
  //   * progress display keeps the previous group count (0/5) during the window.
  const int first_arm = snapshot.targets[0];
  const int group1_second = snapshot.targets[1];
  auto event = Hit(engine, first_arm, 30.0);
  Check(event.rune_hit && event.rune_ring == 9 && event.rune_outcome == "accepted",
        "Big first hit wrong");
  snapshot = rune->Snapshot();
  Check(snapshot.progress == 1 && snapshot.hits == 1 && snapshot.secondary_remaining > 0.99 &&
            !snapshot.blackout,
        "Big first hit state wrong");
  Check(snapshot.display_progress == 0, "Progress light must lag during secondary window");
  Check(RemainingTarget(snapshot) == group1_second,
        "Remaining target must stay highlighted during secondary window");
  Check(snapshot.target_remaining == 0.0, "Primary timer stops after first hit");
  Check(snapshot.flash_arm == -1, "Big hit must not flash");
  Check(snapshot.arm_hits[first_arm] == 1, "Big first arm_hits wrong");
  Check(!Visible(engine, ArmGeom(first_arm, "target_active")),
        "Big hit arm pending pattern must turn off");
  Check(!Visible(engine, ArmGeom(first_arm, "target_activated")),
        "Big hit arm must not show the outer ring (target goes dark)");
  Check(Glowing(engine, ArmGeom(first_arm, "legging_1")), "Big hit arm V frame must light");
  Check(!Visible(engine, ArmGeom(first_arm, "legging_2")) &&
            !Visible(engine, ArmGeom(first_arm, "legging_3")),
        "Big hit arm lights only legging_1");
  Check(!Visible(engine, ArmGeom(first_arm, "arrows")) &&
            !Visible(engine, ArmGeom(first_arm, "padding")),
        "Big hit arm arrows/padding off");
  for (int k = 0; k < 5; ++k)
    Check(!Visible(engine, ArmGeom(first_arm, "progress_" + std::to_string(k))),
          "No progress segments on a highlighted arm / while display progress is 0");
  Check(Glowing(engine, ArmGeom(group1_second, "target_active")) &&
            Glowing(engine, ArmGeom(group1_second, "arrows")),
        "Remaining target must keep pattern and arrows");
  Check(!Visible(engine, ArmGeom(group1_second, "legging_1")) &&
            !Visible(engine, ArmGeom(group1_second, "target_activated")),
        "Remaining pending arm must not show hit lights");
  for (int arm = 0; arm < 5; ++arm)
    if (arm != first_arm && arm != group1_second) CheckArmVisualsDark(engine, arm);
  Check(Glowing(engine, "rune_r_powered"), "R stays powered during secondary window");

  // The feedback is stable as the 1 s window runs down (no flash decay, no blackout).
  AdvanceRune(engine, 0.2);
  snapshot = rune->Snapshot();
  Check(!snapshot.blackout && snapshot.flash_arm == -1 &&
            Near(snapshot.secondary_remaining, 0.8, 1e-9),
        "Secondary timer tick wrong");
  Check(Glowing(engine, ArmGeom(first_arm, "legging_1")) &&
            !Visible(engine, ArmGeom(first_arm, "target_activated")),
        "Big hit arm feedback must persist unchanged");
  Check(Glowing(engine, ArmGeom(group1_second, "target_active")) &&
            Glowing(engine, ArmGeom(group1_second, "arrows")),
        "Remaining target must stay highlighted");

  // Second hit within 1 s (16 mm -> ring 9): the next group highlights immediately in the
  // same instant (Rust feedback; no 200 ms dark gap), hit arms keep legging_1 unless
  // re-highlighted, and the progress lights advance to 1/5.
  event = Hit(engine, group1_second, 16.0);
  Check(event.rune_hit && event.rune_ring == 9 && event.rune_outcome == "accepted",
        "Big second hit wrong");
  snapshot = rune->Snapshot();
  Check(snapshot.state == aim::RuneState::kActivating && snapshot.progress == 1 &&
            snapshot.hits == 2 && !snapshot.blackout && snapshot.flash_arm == -1,
        "Big second hit must switch group immediately");
  Check(snapshot.display_progress == 1, "Next group must start at 1/5");
  Check(snapshot.targets[0] >= 0 && snapshot.targets[1] >= 0 &&
            snapshot.targets[0] != snapshot.targets[1],
        "Next big group must highlight two arms immediately");
  Check(snapshot.target_remaining > 2.49 && snapshot.target_remaining <= 2.5 + 1e-9 &&
            snapshot.secondary_remaining == 0.0,
        "Next group must start a fresh 2.5 s primary window");
  for (int arm = 0; arm < 5; ++arm) {
    const bool selected = snapshot.targets[0] == arm || snapshot.targets[1] == arm;
    const bool was_hit = arm == first_arm || arm == group1_second;
    Check(Visible(engine, ArmGeom(arm, "target_active")) == selected, "Highlight pattern");
    Check(Visible(engine, ArmGeom(arm, "arrows")) == selected, "Highlight arrows");
    Check(!Visible(engine, ArmGeom(arm, "target_activated")),
          "Big activating must never show target_activated (no flash)");
    Check(!Visible(engine, ArmGeom(arm, "target_completed")) &&
              !Visible(engine, ArmGeom(arm, "padding")),
          "Activating arms must not show completed lights");
    Check(Glowing(engine, ArmGeom(arm, "legging_1")) == (was_hit && !selected),
          "Hit arm keeps legging_1 unless re-highlighted");
    Check(!Visible(engine, ArmGeom(arm, "legging_2")) &&
              !Visible(engine, ArmGeom(arm, "legging_3")),
          "Big activating shows legging_1 only");
    Check(Glowing(engine, ArmGeom(arm, "progress_0")) == !selected,
          "Progress segment 0 visible on non-highlighted arms only");
    for (int k = 1; k < 5; ++k)
      Check(!Visible(engine, ArmGeom(arm, "progress_" + std::to_string(k))),
            "Only progress_0 should be lit at 1/5");
    if (selected && was_hit)
      Check(!Visible(engine, ArmGeom(arm, "legging_1")),
            "Re-highlighted hit arm must hide its history lights");
  }

  // Group 2: first hit 100 mm -> ring 4, then let the 1 s secondary window expire. The
  // next group highlights immediately (not a failure); only the first hit counts.
  event = Hit(engine, snapshot.targets[0], 100.0);
  Check(event.rune_hit && event.rune_ring == 4, "Ring 4 mapping at 100 mm wrong");
  snapshot = rune->Snapshot();
  Check(snapshot.progress == 2 && snapshot.hits == 3 && snapshot.display_progress == 1,
        "Big second group first hit state wrong");
  AdvanceRune(engine, 0.5);
  Check(rune->Snapshot().secondary_remaining > 0.49 &&
            rune->Snapshot().state == aim::RuneState::kActivating,
        "Secondary window must still be open at 0.5 s");
  AdvanceRune(engine, 0.55);
  snapshot = rune->Snapshot();
  Check(snapshot.state == aim::RuneState::kActivating && !snapshot.blackout &&
            snapshot.progress == 2 && snapshot.hits == 3 && snapshot.display_progress == 2,
        "Secondary expiry must switch to the next group immediately");
  Check(snapshot.targets[0] >= 0 && snapshot.targets[1] >= 0 &&
            snapshot.target_remaining > 2.35 && snapshot.target_remaining <= 2.5,
        "New group after secondary expiry must start a fresh 2.5 s window");
  for (int arm = 0; arm < 5; ++arm) {
    const bool selected = snapshot.targets[0] == arm || snapshot.targets[1] == arm;
    Check(Visible(engine, ArmGeom(arm, "progress_0")) == !selected &&
              Visible(engine, ArmGeom(arm, "progress_1")) == !selected &&
              !Visible(engine, ArmGeom(arm, "progress_2")),
          "Group 3 must show 2/5 on non-highlighted arms");
  }

  // Groups 3 and 4: both hits, centre -> ring 10 each; each second hit switches group
  // immediately.
  BigHitPair(engine, 0.0, 0.0);
  snapshot = rune->Snapshot();
  Check(snapshot.progress == 3 && snapshot.hits == 5 && !snapshot.blackout &&
            snapshot.display_progress == 3,
        "After group 3");
  BigHitPair(engine, 0.0, 0.0);
  snapshot = rune->Snapshot();
  Check(snapshot.progress == 4 && snapshot.hits == 7 && snapshot.display_progress == 4,
        "After group 4");
  for (int arm = 0; arm < 5; ++arm) {
    const bool selected = snapshot.targets[0] == arm || snapshot.targets[1] == arm;
    for (int k = 0; k < 5; ++k)
      Check(Visible(engine, ArmGeom(arm, "progress_" + std::to_string(k))) == (!selected && k < 4),
            "Group 5 must show 4/5 on non-highlighted arms");
  }

  // Group 5: first hit -> progress 5, display still 4/5; the 1 s second-hit window is
  // still given (rules table 5-23 includes 10 arms -> 60 s).
  const int fifth_first = snapshot.targets[0];
  const int fifth_second = snapshot.targets[1];
  event = Hit(engine, fifth_first, 0.0);
  Check(event.rune_hit && event.rune_outcome == "accepted", "Fifth group first hit");
  snapshot = rune->Snapshot();
  Check(snapshot.state == aim::RuneState::kActivating && snapshot.progress == 5 &&
            snapshot.hits == 8 && snapshot.display_progress == 4,
        "Fifth group must still wait for its 1 s second-hit window");
  Check(RemainingTarget(snapshot) == fifth_second && snapshot.secondary_remaining > 0.99,
        "Fifth group remaining target/window wrong");
  for (int arm = 0; arm < 5; ++arm) {
    const bool selected = snapshot.targets[0] == arm || snapshot.targets[1] == arm;
    Check(Visible(engine, ArmGeom(arm, "progress_3")) == !selected,
          "At 4/5 progress segments 0..3 are lit on non-highlighted arms");
    Check(!Visible(engine, ArmGeom(arm, "progress_4")), "progress_4 stays off at 4/5");
  }
  event = Hit(engine, fifth_second, 0.0);
  Check(event.rune_hit && event.rune_ring == 10 && event.rune_outcome == "activated",
        "Tenth hit should activate the big rune");
  Forward(engine);
  snapshot = rune->Snapshot();
  Check(snapshot.state == aim::RuneState::kActivated && snapshot.progress == 5,
        "Big rune activated after 5 groups");
  Check(snapshot.hits == 9 && snapshot.rings.size() == 9, "Big hit count (9) wrong");
  Check(snapshot.activation_count == 1 && snapshot.total_activations == 1,
        "Big cumulative activation count wrong");
  // Rings: 9, 9, 4, 10, 10, 10, 10, 10, 10 -> average 82/9 = 9.111 -> 300/50/5x, 9 hits -> 50 s.
  Check(Near(snapshot.average_ring, 82.0 / 9.0, 1e-9), "Average ring wrong");
  Check(snapshot.attack_percent == 300 && snapshot.defense_percent == 50 &&
            snapshot.cooling_multiplier == 5 && snapshot.experience == 750 &&
            Near(snapshot.gain_duration, 50.0),
        "Big gain table wrong (avg 9.11, 9 hits)");
  Check(Near(snapshot.detection_radius, 0.105, 1e-9),
        "Detection radius must shrink to 105 mm after first big activation");
  CheckActivatedVisuals(engine);
  Check(snapshot.accepted_hits == 9 && snapshot.contacts == 9 && snapshot.rejected_hits == 0 &&
            Near(snapshot.hit_rate, 1.0),
        "Big hit statistics wrong");

  // Hold ends -> inactive, cumulative count survives; next run uses the 105 mm radius.
  AdvanceRune(engine, 0.5);
  Check(rune->Snapshot().state == aim::RuneState::kActivated, "Big hold ended too early");
  AdvanceRune(engine, 0.2);
  snapshot = rune->Snapshot();
  Check(snapshot.state == aim::RuneState::kInactive && snapshot.activation_count == 1 &&
            Near(snapshot.detection_radius, 0.105, 1e-9),
        "Big activation count must survive hold->inactive");
  rune->Trigger(engine.Data());
  Forward(engine);
  snapshot = rune->Snapshot();
  Check(Near(snapshot.detection_radius, 0.105, 1e-9) &&
            snapshot.activation_count == 1,
        "Second big run must keep the 105 mm radius");
  // 110 mm is outside the shrunk radius: rejected, no failure, no wrong_blade.
  event = Hit(engine, snapshot.targets[0], 110.0);
  Check(!event.rune_hit && event.rune_outcome == "outside_detection",
        "Shrunk radius must reject 110 mm as outside_detection");
  Check(rune->Snapshot().state == aim::RuneState::kActivating &&
            rune->Snapshot().targets == snapshot.targets,
        "Outside-detection must not fail the run");
  // 105 mm -> ring 4 (ceil(105/15)=7 -> 4): group 1 first hit, secondary window opens.
  event = Hit(engine, snapshot.targets[0], 105.0);
  Check(event.rune_hit && event.rune_ring == 4, "105 mm -> ring 4 mapping wrong");
  // Strict rules: wrong hit on a non-highlighted arm fails this run.
  {
    auto strict = SettingsFromEngine(engine);
    strict.wrong_hit_fails = true;
    rune->Configure(strict, engine.Data());
    auto failed = rune->Snapshot();
    event = Hit(engine, NonHighlightedArm(failed), 0.0);
    Check(!event.rune_hit && event.rune_outcome == "wrong_blade", "Wrong arm after shrink");
    Check(rune->Snapshot().state == aim::RuneState::kFailed,
          "Strict wrong hit must fail big run");
  }
  AdvanceRune(engine, 0.4);
  Check(rune->Snapshot().state == aim::RuneState::kInactive, "Big failure recovery");
  Check(rune->Snapshot().activation_count == 1, "Failure must not change cumulative count");

  // Third run -> second successful activation shrinks to 60 mm (10-hit run). Do not
  // Reset(): the live cumulative activation count from the first run must survive.
  rune->ResetStatistics();
  rune->Trigger(engine.Data());
  Forward(engine);
  for (int group = 0; group < 5; ++group) BigHitPair(engine, 0.0, 0.0);
  snapshot = rune->Snapshot();
  Check(snapshot.state == aim::RuneState::kActivated && snapshot.activation_count == 2,
        "Second big activation should increment cumulative count to 2");
  Check(Near(snapshot.detection_radius, 0.060, 1e-9),
        "Detection radius must shrink to 60 mm after second big activation");
  Check(snapshot.hits == 10 && snapshot.rings.size() == 10, "Ten-hit run expected");
  Check(Near(snapshot.average_ring, 10.0) && Near(snapshot.gain_duration, 60.0) &&
            snapshot.attack_percent == 300 && snapshot.defense_percent == 50 &&
            snapshot.cooling_multiplier == 5,
        "Ten-hit gain table wrong");
  AdvanceRune(engine, 0.7);
  Check(rune->Snapshot().state == aim::RuneState::kInactive, "Second activation hold");
  rune->Trigger(engine.Data());
  Forward(engine);
  snapshot = rune->Snapshot();
  Check(Near(snapshot.detection_radius, 0.060, 1e-9), "60 mm radius on third run");
  event = Hit(engine, snapshot.targets[0], 70.0);
  Check(!event.rune_hit && event.rune_outcome == "outside_detection",
        "70 mm must be outside the 60 mm radius");
  event = Hit(engine, snapshot.targets[0], 60.0);
  Check(event.rune_hit && event.rune_ring == 7, "60 mm -> ring 7 mapping wrong");
}

void TestBigTimingAndEdges(aim::Engine& engine) {
  // Fixture starts at startup config -> big mode; reset first.
  engine.Rune()->Reset(engine.Data());
  auto* rune = engine.Rune();
  auto snapshot = rune->Snapshot();
  Check(snapshot.big && snapshot.state == aim::RuneState::kInactive &&
            snapshot.activation_count == 0,
        "TestBigTimingAndEdges fixture assumptions");

  // Fifth group without a second hit: 1 s secondary window then direct activation
  // (9-hit / 50 s path). No dark gap before the decision.
  rune->Trigger(engine.Data());
  Forward(engine);
  for (int group = 0; group < 4; ++group) BigHitPair(engine, 0.0, 0.0);
  snapshot = rune->Snapshot();
  Check(snapshot.progress == 4 && snapshot.hits == 8, "Setup for 9-hit run");
  const auto first_event = Hit(engine, snapshot.targets[0], 50.0);  // ring 7
  Check(first_event.rune_hit, "Fifth group first hit");
  snapshot = rune->Snapshot();
  Check(snapshot.progress == 5 && snapshot.hits == 9 && snapshot.display_progress == 4 &&
            snapshot.state == aim::RuneState::kActivating && !snapshot.blackout,
        "Fifth group first hit must wait for secondary window");
  AdvanceRune(engine, 0.9);
  snapshot = rune->Snapshot();
  Check(snapshot.state == aim::RuneState::kActivating &&
            Near(snapshot.secondary_remaining, 0.1, 1e-9),
        "Still inside fifth-group secondary window at 0.9 s");
  AdvanceRune(engine, 0.15);
  snapshot = rune->Snapshot();
  Check(snapshot.state == aim::RuneState::kActivated && snapshot.hits == 9,
        "Fifth group must activate after its 1 s window expires");
  // Rings: 10,10,10,10,10,10,10,10,7 -> average 87/9 = 9.667 -> 300/50/5x, 9 hits -> 50 s.
  Check(Near(snapshot.average_ring, 87.0 / 9.0, 1e-9) && snapshot.attack_percent == 300 &&
            snapshot.defense_percent == 50 && snapshot.cooling_multiplier == 5 &&
            Near(snapshot.gain_duration, 50.0),
        "9-hit gain table wrong");
  Check(snapshot.activation_count == 1, "Fifth-group 9-hit run should count one activation");

  // 5-hit run (no second hits): average 7.0 -> 150/25/2x, duration 30 s. Each first hit
  // opens the 1 s secondary window; expiry selects the next group immediately and the
  // fifth expiry activates directly.
  rune->Reset(engine.Data());
  rune->Trigger(engine.Data());
  Forward(engine);
  for (int group = 0; group < 5; ++group) {
    snapshot = rune->Snapshot();
    Check(snapshot.state == aim::RuneState::kActivating && !snapshot.blackout &&
              snapshot.targets[0] >= 0,
          "Focus group");
    const auto event = Hit(engine, snapshot.targets[0], 50.0);  // ring 7
    Check(event.rune_hit, "5-hit run first hit");
    if (rune->Snapshot().state == aim::RuneState::kActivating) {
      Check(rune->Snapshot().secondary_remaining > 0.99 && !rune->Snapshot().blackout,
            "First hit must open the 1 s secondary window");
      AdvanceRune(engine, aim::RuneTarget::kSecondaryWindow + 0.01);
      Check(!rune->Snapshot().blackout, "Secondary expiry must not insert a dark gap");
    }
  }
  snapshot = rune->Snapshot();
  Check(snapshot.state == aim::RuneState::kActivated && snapshot.hits == 5,
        "5-hit run should activate after five first hits");
  Check(Near(snapshot.average_ring, 7.0, 1e-9) && Near(snapshot.gain_duration, 30.0) &&
            snapshot.attack_percent == 150 && snapshot.defense_percent == 25 &&
            snapshot.cooling_multiplier == 2 && snapshot.experience == 750,
        "5-hit / average-7 gain table wrong (expect 30 s, 150/25/2x)");

  // Faults: strict wrong arm, forgiving wrong arm, primary timeout.
  rune->Reset(engine.Data());
  {
    auto strict = SettingsFromEngine(engine);
    strict.wrong_hit_fails = true;
    rune->Configure(strict, engine.Data());
  }
  rune->Trigger(engine.Data());
  Forward(engine);
  snapshot = rune->Snapshot();
  auto event = Hit(engine, NonHighlightedArm(snapshot), 0.0);
  Check(!event.rune_hit && event.rune_outcome == "wrong_blade" &&
            rune->Snapshot().state == aim::RuneState::kFailed &&
            rune->Snapshot().last_outcome == "wrong_blade",
        "Big wrong arm must fail under strict rules");
  AdvanceRune(engine, 0.4);
  // Reset restores the fixture's Rust default (forgiving). A wrong hit is ignored and
  // the run continues with the same highlighted arms.
  rune->Reset(engine.Data());
  Check(!rune->Settings().wrong_hit_fails, "Reset must restore Rust forgiving default");
  rune->Trigger(engine.Data());
  Forward(engine);
  snapshot = rune->Snapshot();
  event = Hit(engine, NonHighlightedArm(snapshot), 0.0);
  Check(!event.rune_hit && event.rune_outcome == "wrong_blade", "Forgiving big wrong arm event");
  Check(rune->Snapshot().state == aim::RuneState::kActivating &&
            rune->Snapshot().targets == snapshot.targets &&
            rune->Snapshot().progress == 0 && rune->Snapshot().rejected_hits == 1,
        "Forgiving big wrong arm must be ignored");
  // A second hit on an already-hit arm during the secondary window is also ignored.
  const int big_first = snapshot.targets[0];
  const int big_second = snapshot.targets[1];
  event = Hit(engine, big_first, 0.0);
  Check(event.rune_hit && event.rune_outcome == "accepted", "Forgiving big first hit");
  event = Hit(engine, big_first, 0.0);
  Check(!event.rune_hit && event.rune_outcome == "wrong_blade", "Duplicate hit event");
  snapshot = rune->Snapshot();
  Check(snapshot.state == aim::RuneState::kActivating && snapshot.progress == 1 &&
            snapshot.hits == 1 && snapshot.targets[0] == -1,
        "Duplicate hit must not change progress or highlights");
  Check(RemainingTarget(snapshot) == big_second,
        "Forgiving duplicate hit must keep the remaining target highlighted");
  event = Hit(engine, big_second, 0.0);
  Check(event.rune_hit && event.rune_outcome == "accepted", "Forgiving big second hit");
  snapshot = rune->Snapshot();
  Check(snapshot.state == aim::RuneState::kActivating && snapshot.progress == 1 &&
            snapshot.hits == 2 && snapshot.targets[0] >= 0 && snapshot.targets[1] >= 0,
        "Forgiving big duplicate must not stop the next group");
  AdvanceRune(engine, 2.51);
  Check(rune->Snapshot().state == aim::RuneState::kFailed &&
            rune->Snapshot().last_outcome == "target_timeout",
        "Big primary timeout must fail");
  AdvanceRune(engine, 0.4);

  // Practice-only live direction edit during a big activation: the analytic integral is
  // rebased, so the rotor angle stays continuous and new sine parameters are drawn.
  rune->Reset(engine.Data());
  rune->Trigger(engine.Data());
  Forward(engine);
  AdvanceRune(engine, 0.4);
  const auto before_flip = rune->Snapshot();
  auto flipped = rune->Settings();
  flipped.direction = -flipped.direction;
  rune->Configure(flipped, engine.Data());
  Forward(engine);
  const auto after_flip = rune->Snapshot();
  Check(after_flip.state == aim::RuneState::kActivating &&
            AngleNear(after_flip.angle, before_flip.angle, 1e-9) &&
            after_flip.direction == -before_flip.direction,
        "Live big-rune direction edit must keep angle continuous");
  Check(after_flip.big_amplitude >= 0.780 && after_flip.big_amplitude <= 1.045 &&
            after_flip.big_omega >= 1.884 && after_flip.big_omega <= 2.000,
        "Live direction edit must redraw valid sine parameters");
  const double b = 2.090 - after_flip.big_amplitude;
  Check(Near(after_flip.angular_speed, after_flip.direction * b, 1e-9),
        "Live direction edit must restart the sine at t=0 with the new sign");
  AdvanceRune(engine, 0.2);
  Check(rune->Snapshot().direction == after_flip.direction &&
            rune->Snapshot().state == aim::RuneState::kActivating,
        "Rune must keep the edited direction and keep running");

  // Re-highlight rule (2027 big rune may highlight any two arms again): a previously hit
  // arm that is selected in a later group shows the pending pattern + arrows only
  // (legging_1 off) while unselected hit arms keep legging_1; no target_activated.
  {
    bool found = false;
    for (unsigned seed = 1; seed <= 64 && !found; ++seed) {
      auto cfg = SettingsFromEngine(engine);
      cfg.seed = seed;
      cfg.wrong_hit_fails = false;
      rune->Configure(cfg, engine.Data());
      rune->Trigger(engine.Data());
      Forward(engine);
      auto s = rune->Snapshot();
      const int g1a = s.targets[0];
      const int g1b = s.targets[1];
      auto e1 = Hit(engine, g1a, 0.0);
      auto e2 = Hit(engine, g1b, 0.0);
      if (!e1.rune_hit || !e2.rune_hit) continue;
      s = rune->Snapshot();
      const bool a_selected = s.targets[0] == g1a || s.targets[1] == g1a;
      const bool b_selected = s.targets[0] == g1b || s.targets[1] == g1b;
      if (!a_selected && !b_selected) continue;
      for (int arm : {g1a, g1b}) {
        const bool selected = s.targets[0] == arm || s.targets[1] == arm;
        Check(Visible(engine, ArmGeom(arm, "target_active")) == selected,
              "Re-highlight pending pattern");
        Check(Visible(engine, ArmGeom(arm, "arrows")) == selected,
              "Re-highlight arrows");
        Check(Glowing(engine, ArmGeom(arm, "legging_1")) == !selected,
              "Re-highlighted hit arm must hide legging_1; unselected keeps it");
        Check(!Visible(engine, ArmGeom(arm, "target_activated")) &&
                  !Visible(engine, ArmGeom(arm, "target_completed")) &&
                  !Visible(engine, ArmGeom(arm, "padding")),
              "Re-highlighted hit arm must not show completed/hit target lights");
      }
      // Re-hitting the re-highlighted arm is accepted and restores its hit lights.
      const int rehit = a_selected ? g1a : g1b;
      auto e3 = Hit(engine, rehit, 0.0);
      Check(e3.rune_hit && e3.rune_outcome == "accepted", "Re-highlighted arm hit accepted");
      s = rune->Snapshot();
      Check(s.progress == 2 && s.hits == 3, "Re-highlighted arm hit progress");
      Check(Glowing(engine, ArmGeom(rehit, "legging_1")) &&
                !Visible(engine, ArmGeom(rehit, "target_activated")),
            "Re-highlighted arm restores big hit lights");
      found = true;
    }
    Check(found, "No seed produced a re-highlighted big group in 64 tries");
  }

  // Global 20 s window: safety-net branch (normal play finishes in <= 17.5 s without a gap).
  rune->Reset(engine.Data());
  rune->Trigger(engine.Data());
  Forward(engine);
  rune->Advance(20.5, engine.Data());  // single large step exercises the deadline branch
  Forward(engine);
  snapshot = rune->Snapshot();
  Check(snapshot.state == aim::RuneState::kFailed && snapshot.last_outcome == "global_timeout",
        "Global 20 s timeout must fail with global_timeout");
}

void TestAutoStartAndTrigger(aim::Engine& base) {
  auto config = base.GetConfig();
  config.rune_mode = "small";
  config.rune_auto_start = true;
  config.rune_inactive_delay = 0.2;
  config.rune_activated_hold = 0.25;
  config.rune_failed_hold = 0.25;
  config.rune_direction = "cw";
  config.rune_wrong_hit_fails = true;  // wrong hit -> failure setup for recovery timing
  aim::Engine engine(config);
  auto* rune = engine.Rune();
  Check(rune->Snapshot().state == aim::RuneState::kInactive, "auto_start starts inactive");
  AdvanceRune(engine, 0.1);
  Check(rune->Snapshot().state == aim::RuneState::kInactive, "auto_start delay not elapsed");
  AdvanceRune(engine, 0.15);
  Check(rune->Snapshot().state == aim::RuneState::kActivating, "auto_start should activate");
  // Trigger restarts from group 1 and keeps state; also works when already activating.
  AdvanceRune(engine, 0.5);
  const auto before = rune->Snapshot();
  Check(before.target_remaining < 2.0, "Timer should have advanced");
  rune->Trigger(engine.Data());
  Forward(engine);
  auto after = rune->Snapshot();
  Check(after.state == aim::RuneState::kActivating &&
            Near(after.target_remaining, 2.5, 1e-9),
        "Trigger must restart the 2.5 s window");
  // Fail -> failed hold -> inactive -> auto starts again.
  const int bad = NonHighlightedArm(after);
  Hit(engine, bad, 0.0);
  Check(rune->Snapshot().state == aim::RuneState::kFailed, "Auto-start failure setup");
  AdvanceRune(engine, 0.2);
  Check(rune->Snapshot().state == aim::RuneState::kFailed, "failed_hold not elapsed");
  AdvanceRune(engine, 0.1);
  Check(rune->Snapshot().state == aim::RuneState::kInactive, "failed -> inactive");
  AdvanceRune(engine, 0.10);
  Check(rune->Snapshot().state == aim::RuneState::kInactive, "inactive delay after recovery");
  AdvanceRune(engine, 0.10);
  Check(rune->Snapshot().state == aim::RuneState::kActivating,
        "auto_start did not restart after failure recovery");

  // Complete a small run, hold, then auto start again.
  for (int i = 0; i < 5; ++i) SmallHitAndSettle(engine, 0.0);
  Check(rune->Snapshot().state == aim::RuneState::kActivated, "auto run activated");
  AdvanceRune(engine, 0.2);
  Check(rune->Snapshot().state == aim::RuneState::kActivated, "activated_hold not elapsed");
  AdvanceRune(engine, 0.1);
  Check(rune->Snapshot().state == aim::RuneState::kInactive, "activated hold -> inactive");
  AdvanceRune(engine, 0.10);
  Check(rune->Snapshot().state == aim::RuneState::kInactive, "inactive delay");
  AdvanceRune(engine, 0.10);
  Check(rune->Snapshot().state == aim::RuneState::kActivating, "auto_start after activation");

  // Mailbox trigger (UI button / /sim/rune_trigger path through Engine::Step).
  rune->Reset(engine.Data());
  Check(rune->Snapshot().state == aim::RuneState::kInactive, "Reset to inactive");
  engine.Mailbox().RequestRuneTrigger();
  engine.Step();
  Check(rune->Snapshot().state == aim::RuneState::kActivating,
        "Mailbox trigger must start the rune inside Engine::Step");
  Forward(engine);
}

void TestRuleDurationHold(aim::Engine& base) {
  auto config = base.GetConfig();
  config.rune_mode = "small";
  config.rune_auto_start = false;
  config.rune_activated_hold = 0.0;  // use rule gain duration (45 s for small)
  config.rune_direction = "cw";
  aim::Engine engine(config);
  auto* rune = engine.Rune();
  rune->Trigger(engine.Data());
  Forward(engine);
  for (int i = 0; i < 5; ++i) SmallHitAndSettle(engine, 0.0);
  auto snapshot = rune->Snapshot();
  Check(snapshot.state == aim::RuneState::kActivated && Near(snapshot.gain_duration, 45.0),
        "Small rule-duration run setup");
  AdvanceRune(engine, 44.0, 0.5);
  Check(rune->Snapshot().state == aim::RuneState::kActivated, "Rule hold ended before 45 s");
  AdvanceRune(engine, 1.5, 0.5);
  Check(rune->Snapshot().state == aim::RuneState::kInactive, "Rule hold did not end at 45 s");
}

void TestDetectionRadiusConfig(aim::Engine& base) {
  for (int count : {1, 2}) {
    auto config = base.GetConfig();
    config.rune_mode = "big";
    config.rune_auto_start = false;
    config.rune_activation_count = count;
    config.rune_direction = "cw";
    config.rune_wrong_hit_fails = true;
    aim::Engine engine(config);
    auto* rune = engine.Rune();
    auto snapshot = rune->Snapshot();
    const double expected_radius = count == 1 ? 0.105 : 0.060;
    Check(Near(snapshot.detection_radius, expected_radius, 1e-9),
          "Configured detection radius wrong");
    Check(snapshot.activation_count == count, "Configured activation count wrong");
    rune->Trigger(engine.Data());
    Forward(engine);
    snapshot = rune->Snapshot();
    // Ordering: outside_detection wins over wrong_blade on a non-highlighted arm.
    const int bad = NonHighlightedArm(snapshot);
    auto event = Hit(engine, bad, (count == 1 ? 110.0 : 70.0));
    Check(!event.rune_hit && event.rune_outcome == "outside_detection",
          "Outside radius must be outside_detection even on an unlit arm");
    Check(rune->Snapshot().state == aim::RuneState::kActivating, "Outside must not fail");
    // Just inside the boundary gives ring 4 (105 mm) / ring 7 (60 mm).
    event = Hit(engine, snapshot.targets[0], count == 1 ? 105.0 : 60.0);
    Check(event.rune_hit && event.rune_ring == (count == 1 ? 4 : 7),
          "Shrunk-radius boundary ring wrong");
    // One millimetre beyond is rejected.
    event = Hit(engine, snapshot.targets[0], count == 1 ? 106.0 : 61.0);
    Check(!event.rune_hit && event.rune_outcome == "outside_detection",
          "Shrunk radius + 1 mm must be outside");
  }
}

void TestDeterminism(aim::Engine& base) {
  auto config = base.GetConfig();
  config.rune_mode = "big";
  config.rune_direction = "random";
  config.rune_seed = 4242;
  config.rune_auto_start = false;
  aim::Engine first(config);
  aim::Engine second(config);
  for (auto* engine : {&first, &second}) {
    engine->Rune()->Trigger(engine->Data());
    Forward(*engine);
  }
  const auto a = first.Rune()->Snapshot();
  const auto b = second.Rune()->Snapshot();
  Check(a.direction == b.direction && a.targets == b.targets &&
            Near(a.big_amplitude, b.big_amplitude, 1e-12) &&
            Near(a.big_omega, b.big_omega, 1e-12),
        "Seeded rune randomness must be reproducible");
  AdvanceRune(first, 0.5);
  AdvanceRune(second, 0.5);
  Check(Near(first.Rune()->Snapshot().angle, second.Rune()->Snapshot().angle, 1e-12),
        "Seeded rotation must be reproducible");
}

// End-to-end projectile contact: real 17 mm sphere hits the rotating target hitbox.
void TestProjectileHit(aim::Engine& base) {
  auto config = base.GetConfig();
  config.rune_mode = "small";
  config.rune_auto_start = false;
  config.rune_direction = "cw";
  config.rune_seed = 7;
  config.rune_wrong_hit_fails = true;  // wrong-arm projectile must fail the strict activation
  config.rune_x = -2.0;
  config.rune_y = 0.0;
  config.rune_z = 2.0;
  config.rune_initial_angle = 0.0;
  config.projectile_pool_size = 8;
  aim::Engine engine(config);
  auto* rune = engine.Rune();
  rune->Trigger(engine.Data());
  Forward(engine);
  auto snapshot = rune->Snapshot();
  const int highlighted = snapshot.targets[0];
  const auto center = rune->TargetCenter(highlighted, engine.Data());
  const auto normal = rune->TargetNormal(highlighted, engine.Data());

  aim::ProjectilePool pool(config, engine.Model());
  pool.Reset(engine.Data());
  pool.SetHitCallback([&](aim::HitEvent& event) {
    if (event.target_type == "rune") rune->HandleContact(event, engine.Data());
  });
  aim::Pose muzzle;
  muzzle.position = {center[0] + normal[0] * 0.6, center[1] + normal[1] * 0.6,
                     center[2] + normal[2] * 0.6};
  muzzle.quaternion = {1, 0, 0, 0};  // muzzle +X is forward; -normal is +X here
  Check(pool.Spawn(engine.Data(), muzzle), "Cannot spawn rune test projectile");
  for (int step = 0; step < 240 && rune->Snapshot().hits == 0; ++step) {
    pool.BeforeStep(engine.Data());
    rune->Apply(engine.Data());
    mj_step(engine.Model(), engine.Data());
    pool.AfterStep(engine.Data());
    rune->Advance(engine.Model()->opt.timestep, engine.Data());
  }
  Forward(engine);
  snapshot = rune->Snapshot();
  Check(snapshot.hits == 1, "Real projectile did not register a rune hit");
  Check(snapshot.state == aim::RuneState::kActivating, "Real projectile hit should start group 1");
  Check(snapshot.contacts == 1 && snapshot.accepted_hits == 1 && snapshot.rejected_hits == 0,
        "Real projectile rune statistics wrong");
  Check(pool.ArmorHits() == 0 && pool.PlateHits()[0] == 0,
        "Rune hit must not count as an armor hit");
  const auto events = pool.TakeHitEvents();
  bool saw_rune = false;
  for (const auto& event : events) {
    if (event.target_type != "rune") continue;
    saw_rune = true;
    Check(event.rune_hit && event.rune_index == highlighted && event.rune_ring >= 1 &&
              event.rune_ring <= 10 && event.rune_outcome == "accepted",
          "Real projectile rune event fields wrong");
    Check(event.armor_hit == false && event.armor_index == -1 && event.armor_index < 0,
          "Rune event must not claim armor_hit/armor_index");
  }
  Check(saw_rune, "No rune hit event published for real projectile");

  // Miss the target deliberately: projectile flying wide must not count.
  pool.ResetStatistics();
  rune->ResetStatistics();
  rune->Reset(engine.Data());  // inactive
  rune->Trigger(engine.Data());
  Forward(engine);
  snapshot = rune->Snapshot();
  // Aim at a non-highlighted arm: real contact must fail the strict activation.
  const int bad = NonHighlightedArm(snapshot);
  const auto bad_center = rune->TargetCenter(bad, engine.Data());
  const auto bad_normal = rune->TargetNormal(bad, engine.Data());
  aim::Pose bad_muzzle;
  bad_muzzle.position = {bad_center[0] + bad_normal[0] * 0.6,
                         bad_center[1] + bad_normal[1] * 0.6,
                         bad_center[2] + bad_normal[2] * 0.6};
  bad_muzzle.quaternion = {1, 0, 0, 0};
  pool.BeforeStep(engine.Data());
  Check(pool.Spawn(engine.Data(), bad_muzzle), "Spawn wrong-arm shot");
  for (int step = 0; step < 240 && rune->Snapshot().state == aim::RuneState::kActivating; ++step) {
    pool.BeforeStep(engine.Data());
    rune->Apply(engine.Data());
    mj_step(engine.Model(), engine.Data());
    pool.AfterStep(engine.Data());
    rune->Advance(engine.Model()->opt.timestep, engine.Data());
  }
  Forward(engine);
  snapshot = rune->Snapshot();
  Check(snapshot.state == aim::RuneState::kFailed && snapshot.last_outcome == "wrong_blade" &&
            snapshot.rejected_hits == 1 && snapshot.accepted_hits == 0,
        "Real projectile hitting an unlit arm must fail with wrong_blade");
  const auto wrong_events = pool.TakeHitEvents();
  bool saw_wrong = false;
  for (const auto& event : wrong_events) {
    if (event.target_type != "rune") continue;
    saw_wrong = true;
    Check(!event.rune_hit && event.rune_outcome == "wrong_blade" && event.rune_ring == 0,
          "Wrong-arm projectile event wrong");
  }
  Check(saw_wrong, "Wrong-arm projectile event missing");

  // Rust FUNNY default: a real projectile hitting an unlit arm is ignored; the activation
  // keeps running and a following projectile on the highlighted arm is accepted.
  {
    auto funny_config = config;
    funny_config.rune_wrong_hit_fails = false;
    aim::Engine funny_engine(funny_config);
    auto* funny_rune = funny_engine.Rune();
    funny_rune->Trigger(funny_engine.Data());
    Forward(funny_engine);
    aim::ProjectilePool funny_pool(funny_config, funny_engine.Model());
    funny_pool.Reset(funny_engine.Data());
    funny_pool.SetHitCallback([&](aim::HitEvent& event) {
      if (event.target_type == "rune") funny_rune->HandleContact(event, funny_engine.Data());
    });
    auto funny_snapshot = funny_rune->Snapshot();
    const int funny_bad = NonHighlightedArm(funny_snapshot);
    const auto funny_bad_center = funny_rune->TargetCenter(funny_bad, funny_engine.Data());
    const auto funny_bad_normal = funny_rune->TargetNormal(funny_bad, funny_engine.Data());
    aim::Pose funny_muzzle;
    funny_muzzle.position = {funny_bad_center[0] + funny_bad_normal[0] * 0.6,
                             funny_bad_center[1] + funny_bad_normal[1] * 0.6,
                             funny_bad_center[2] + funny_bad_normal[2] * 0.6};
    funny_muzzle.quaternion = {1, 0, 0, 0};
    Check(funny_pool.Spawn(funny_engine.Data(), funny_muzzle), "Spawn forgiving wrong shot");
    for (int step = 0; step < 240 && funny_rune->Snapshot().contacts == 0; ++step) {
      funny_pool.BeforeStep(funny_engine.Data());
      funny_rune->Apply(funny_engine.Data());
      mj_step(funny_engine.Model(), funny_engine.Data());
      funny_pool.AfterStep(funny_engine.Data());
      funny_rune->Advance(funny_engine.Model()->opt.timestep, funny_engine.Data());
    }
    Forward(funny_engine);
    funny_snapshot = funny_rune->Snapshot();
    Check(funny_snapshot.state == aim::RuneState::kActivating &&
              funny_snapshot.rejected_hits == 1 && funny_snapshot.accepted_hits == 0 &&
              funny_snapshot.last_outcome == "wrong_blade",
          "Forgiving wrong-arm projectile must be ignored without failing");
    Check(funny_snapshot.targets[0] >= 0,
          "Forgiving wrong-arm projectile must keep the highlighted arm");
    // Now hit the still-highlighted arm with a real projectile.
    const int funny_good = funny_snapshot.targets[0];
    const auto funny_good_center = funny_rune->TargetCenter(funny_good, funny_engine.Data());
    const auto funny_good_normal = funny_rune->TargetNormal(funny_good, funny_engine.Data());
    aim::Pose good_muzzle;
    good_muzzle.position = {funny_good_center[0] + funny_good_normal[0] * 0.6,
                            funny_good_center[1] + funny_good_normal[1] * 0.6,
                            funny_good_center[2] + funny_good_normal[2] * 0.6};
    good_muzzle.quaternion = {1, 0, 0, 0};
    const std::uint64_t accepted_before = funny_snapshot.accepted_hits;
    Check(funny_pool.Spawn(funny_engine.Data(), good_muzzle), "Spawn forgiving good shot");
    for (int step = 0; step < 240 && funny_rune->Snapshot().accepted_hits == accepted_before;
         ++step) {
      funny_pool.BeforeStep(funny_engine.Data());
      funny_rune->Apply(funny_engine.Data());
      mj_step(funny_engine.Model(), funny_engine.Data());
      funny_pool.AfterStep(funny_engine.Data());
      funny_rune->Advance(funny_engine.Model()->opt.timestep, funny_engine.Data());
    }
    Forward(funny_engine);
    funny_snapshot = funny_rune->Snapshot();
    Check(funny_snapshot.state == aim::RuneState::kActivating &&
              funny_snapshot.accepted_hits == 1 && funny_snapshot.progress == 1 &&
              funny_snapshot.hits == 1 && funny_snapshot.targets[0] >= 0,
          "Real projectile on the highlighted arm must advance immediately after an ignored hit");
  }

  // Armor/outpost behaviour must be untouched while the rune is active.
  auto armor_config = base.GetConfig();
  armor_config.rune_mode = "small";
  armor_config.rune_auto_start = false;
  armor_config.rune_wrong_hit_fails = true;
  armor_config.projectile_pool_size = 8;
  aim::Engine armor_engine(armor_config);
  armor_engine.Rune()->Trigger(armor_engine.Data());
  armor_engine.Target()->Configure(armor_engine.Target()->Settings(), armor_engine.Data());
  auto armor_settings = armor_engine.Target()->Settings();
  armor_settings.center = {5, 0, 0};
  armor_settings.r1 = armor_settings.r2 = 0.6;
  armor_settings.h1 = armor_settings.h2 = 0.8;
  armor_settings.angle = 0;
  armor_settings.angular_speed = 0;
  armor_engine.Target()->Configure(armor_settings, armor_engine.Data());
  aim::ProjectilePool armor_pool(armor_config, armor_engine.Model());
  armor_pool.Reset(armor_engine.Data());
  aim::Pose armor_muzzle;
  armor_muzzle.position = {3.5, 0, 0.8};
  Check(armor_pool.Spawn(armor_engine.Data(), armor_muzzle), "Spawn armor shot");
  for (int step = 0; step < 150; ++step) {
    armor_pool.BeforeStep(armor_engine.Data());
    armor_engine.Rune()->Apply(armor_engine.Data());
    armor_engine.Target()->Apply(armor_engine.Data());
    mj_step(armor_engine.Model(), armor_engine.Data());
    armor_pool.AfterStep(armor_engine.Data());
    armor_engine.Rune()->Advance(armor_engine.Model()->opt.timestep, armor_engine.Data());
  }
  Check(armor_pool.ArmorHits() == 1 && armor_pool.PlateHits()[2] == 1,
        "Armor hit regressed while rune is present");
}
}  // namespace

// Practice convenience: Engine::AimGimbalAt points the gimbal camera at a world point.
void TestAimGimbalAt(aim::Engine& engine) {
  engine.Rune()->Reset(engine.Data());
  const auto center = engine.Rune()->Settings().center;
  engine.AimGimbalAt(center);
  for (int i = 0; i < 2000; ++i) engine.Step();
  Forward(engine);
  const auto state = engine.State();
  Check(state.pitch > 0.30 && state.pitch < 0.55, "AimGimbalAt pitch out of expected range");
  Check(std::abs(state.yaw) < 0.02, "AimGimbalAt yaw out of expected range");
  const double qw = state.optical.quaternion[0], qx = state.optical.quaternion[1];
  const double qy = state.optical.quaternion[2], qz = state.optical.quaternion[3];
  // Optical +Z (forward) = third column of the quaternion rotation matrix.
  const double fx = 2 * (qx * qz + qw * qy);
  const double fy = 2 * (qy * qz - qw * qx);
  const double fz = 1 - 2 * (qx * qx + qy * qy);
  const double dx = center[0] - state.optical.position[0];
  const double dy = center[1] - state.optical.position[1];
  const double dz = center[2] - state.optical.position[2];
  const double norm = std::sqrt(dx * dx + dy * dy + dz * dz);
  const double dot = (fx * dx + fy * dy + fz * dz) / norm;
  Check(dot > std::cos(0.01), "AimGimbalAt camera axis did not converge on the rune centre");
}

int main(int argc, char** argv) {
  try {
    Check(argc == 2, "Pass fixture config YAML");
    auto config = aim::Config::Load(argv[1]);
    config.projectile_pool_size = 8;
    config.rune_enabled = true;
    config.rune_x = -2.0;
    config.rune_y = 0.0;
    config.rune_z = 2.6;
    config.rune_heading = 0.0;
    config.rune_initial_angle = 0.0;
    config.rune_mode = "big";
    config.rune_direction = "cw";
    config.rune_seed = 2027;
    config.rune_color = "blue";
    config.rune_light_whiteness = 0.06;
    config.rune_auto_start = false;
    config.rune_inactive_delay = 0.2;
    config.rune_activated_hold = 0.6;
    config.rune_failed_hold = 0.3;
    config.rune_wrong_hit_fails = false;  // Rust FUNNY default; strict tests opt in
    config.rune_activation_count = 0;

    {
      aim::Engine engine(config);
      TestPoseAndMaterials(engine);
      TestSmallRun(engine);
      TestSmallFailures(engine);
      TestBigRun(engine);
      TestBigTimingAndEdges(engine);
      TestRuleDurationHold(engine);
      TestDetectionRadiusConfig(engine);
      TestDeterminism(engine);
      TestProjectileHit(engine);
      TestAimGimbalAt(engine);
    }
    {
      aim::Engine engine(config);
      TestForgivingWrongHits(engine);
      TestAutoStartAndTrigger(engine);
    }
    std::cout << "PASS: rune pose/kinematics/materials, small and big 2027 rules, rings, gain tables, "
                 "timers, strict/forgiving faults, detection shrink, determinism, real projectile "
                 "hit + wrong-arm failure, armor regression.\n";
    return 0;
  } catch (const std::exception& error) {
    std::cerr << "RUNE FAIL: " << error.what() << '\n';
    return 1;
  }
}
