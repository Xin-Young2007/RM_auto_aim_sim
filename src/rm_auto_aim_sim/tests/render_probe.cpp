#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "rm_auto_aim_sim/camera_renderer.hpp"
#include "rm_auto_aim_sim/engine.hpp"

// Called by Python after EGL has made an OpenGL context current.
extern "C" int RunRenderProbe(const char* config_path, const char* output_path) {
  try {
    auto config = rm_auto_aim_sim::Config::Load(config_path);
    config.scene_path =
        (std::filesystem::path(config.scene_path).parent_path() / "arena.xml").string();
    config.armor_enabled = false;
    config.camera_use_intrinsics = true;
    config.camera_fx = 800;
    config.camera_fy = 910;
    config.camera_cx = 301;
    config.camera_cy = 218;
    rm_auto_aim_sim::Engine engine(config);
    rm_auto_aim_sim::CameraRenderer renderer(engine.Model(), engine.CameraId(), config.camera_width,
                                             config.camera_height);
    rm_auto_aim_sim::CameraFrame frame;
    renderer.Render(engine.Data(), frame);
    std::ofstream image(output_path, std::ios::binary);
    image << "P6\n" << frame.width << ' ' << frame.height << "\n255\n";
    image.write(reinterpret_cast<const char*>(frame.rgb.data()), frame.rgb.size());
    image.close();
    int red_pixels = 0, blue_pixels = 0;
    double blue_x = 0, blue_y = 0;
    for (std::size_t index = 0; index < frame.rgb.size(); index += 3) {
      if (frame.rgb[index] > 150 && frame.rgb[index + 1] < 100 && frame.rgb[index + 2] < 100)
        ++red_pixels;
      if (frame.rgb[index + 2] > 150 && frame.rgb[index] < 100 && frame.rgb[index + 1] < 100) {
        ++blue_pixels;
        blue_x += (index / 3) % frame.width;
        blue_y += (index / 3) / frame.width;
      }
    }
    if (!image || frame.width != config.camera_width || frame.height != config.camera_height ||
        red_pixels < 5 || blue_pixels < 5)
      throw std::runtime_error("RGB target visibility check failed");
    // Check a visible target against the published pinhole model and optical TF.
    const int target = mj_name2id(engine.Model(), mjOBJ_BODY, "blue_target");
    const auto optical = engine.State().optical;
    mjtNum difference[3], inverse[4], point[3];
    mju_sub3(difference, engine.Data()->xpos + 3 * target, optical.position.data());
    mju_negQuat(inverse, optical.quaternion.data());
    mju_rotVecQuat(point, difference, inverse);
    const double expected_x = frame.cx + frame.fx * point[0] / point[2];
    const double expected_y = frame.cy + frame.fy * point[1] / point[2];
    if (std::abs(blue_x / blue_pixels - expected_x) > 2.0 ||
        std::abs(blue_y / blue_pixels - expected_y) > 2.0) {
      throw std::runtime_error("Rendered projection disagrees with CameraInfo/optical frame");
    }
    engine.SetMode(rm_auto_aim_sim::ControlMode::kAuto);
    engine.Mailbox().SetFire(true);
    engine.Step();
    engine.Mailbox().SetFire(false);
    for (int index = 0; index < 59; ++index) engine.Step();
    renderer.Render(engine.Data(), frame);
    int green_pixels = 0;
    for (std::size_t index = 0; index < frame.rgb.size(); index += 3) {
      if (frame.rgb[index + 1] > 180 && frame.rgb[index] < 100 && frame.rgb[index + 2] < 100)
        ++green_pixels;
    }
    if (green_pixels < 2) throw std::runtime_error("Green projectile emission is not visible");
    const auto start = std::chrono::steady_clock::now();
    for (int index = 0; index < 3; ++index) renderer.Render(engine.Data(), frame);
    const double seconds =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
    std::cout << "PASS: RGB8 size, target projection, green emissive projectile, camera render. "
                 "Unthrottled render FPS="
              << 3 / seconds << " (this machine only)\n";
    return 0;
  } catch (const std::exception& error) {
    std::cerr << "RENDER FAIL: " << error.what() << '\n';
    return 1;
  }
}

// Check the imported user mesh lamps with zero environmental lighting, then
// switch colour and pose; the real render must observe all UI-mutable arrays.
extern "C" int RunLabRenderProbe(const char* config_path, const char* output_path) {
  try {
    auto config = rm_auto_aim_sim::Config::Load(config_path);
    config.projectile_pool_size = 8;
    rm_auto_aim_sim::Engine engine(config);
    auto settings = engine.Target()->Settings();
    settings.center = {-2, 0, 0};
    settings.h1 = settings.h2 = .99;
    settings.color = 0;
    engine.Target()->Configure(settings, engine.Data());
    engine.SetBrightness(0);
    rm_auto_aim_sim::CameraRenderer renderer(engine.Model(), engine.CameraId(), 640, 480);
    rm_auto_aim_sim::CameraFrame frame;
    auto pixels = [&]() {
      int red = 0, blue = 0;
      for (std::size_t i = 0; i < frame.rgb.size(); i += 3) {
        if (frame.rgb[i] > 180 && frame.rgb[i + 1] < 100 && frame.rgb[i + 2] < 100) ++red;
        if (frame.rgb[i + 2] > 180 && frame.rgb[i] < 100 && frame.rgb[i + 1] < 100) ++blue;
      }
      return std::make_pair(red, blue);
    };
    renderer.Render(engine.Data(), frame);
    if (pixels().first < 5) throw std::runtime_error("Red emissive mesh bars not visible");
    settings.color = 1;
    engine.Target()->Configure(settings, engine.Data());
    renderer.Render(engine.Data(), frame);
    if (pixels().second < 5 || pixels().first)
      throw std::runtime_error("Blue lamp switch not rendered");
    // Snapshot model must see colour, radius, lighting and calibration edits.
    mjModel* copy = mj_copyModel(nullptr, engine.Model());
    mjData* data = mj_makeData(copy);
    settings.color = 0;
    settings.r1 = .9;
    engine.Target()->Configure(settings, engine.Data());
    engine.SetIntrinsics({700, 850, 300, 220});
    engine.SetBrightness(.4);
    engine.CopyRenderSettings(copy);
    mj_copyData(data, copy, engine.Data());
    {
      rm_auto_aim_sim::CameraRenderer worker(copy, engine.CameraId(), 640, 480);
      worker.Render(data, frame);
      const auto copied_rgb = frame.rgb;
      mj_forward(copy, data);
      worker.Render(data, frame);
      if (frame.rgb != copied_rgb)
        throw std::runtime_error("Copied snapshot needs a redundant physics forward pass");
      if (pixels().first < 5 || std::abs(frame.fy - 850) > 1e-4 || std::abs(frame.cx - 300) > 1e-4)
        throw std::runtime_error("Worker snapshot did not observe UI edits");
    }
    mj_deleteData(data);
    mj_deleteModel(copy);
    std::ofstream image(output_path, std::ios::binary);
    image << "P6\n640 480\n255\n";
    image.write(reinterpret_cast<const char*>(frame.rgb.data()), frame.rgb.size());
    std::cout << "PASS: imported red/blue emission, radius edit, camera/light snapshot sync.\n";
    return 0;
  } catch (const std::exception& e) {
    std::cerr << "LAB RENDER FAIL: " << e.what() << '\n';
    return 1;
  }
}

// RGB luminance and background checks target the detector's threshold input,
// including a live style change on an existing independent camera context.
extern "C" int RunDarkRenderProbe(const char* config_path, const char* output_path) {
  namespace aim = rm_auto_aim_sim;
  try {
    auto config = aim::Config::Load(config_path);
    config.projectile_pool_size = 8;
    aim::Engine engine(config);
    auto settings = engine.Target()->Settings();
    settings.center = {-2, 0, 0};
    settings.h1 = settings.h2 = .99;
    settings.angle = 0;
    settings.angular_speed = 0;
    settings.color = 0;
    engine.Target()->Configure(settings, engine.Data());
    engine.SetBrightness(.03);
    engine.Environment().SetAlbedo(0);
    engine.Environment().SetDarkSky(true);
    engine.Target()->SetLightWhiteness(.65);
    std::unique_ptr<mjModel, decltype(&mj_deleteModel)> copy(mj_copyModel(nullptr, engine.Model()),
                                                             mj_deleteModel);
    std::unique_ptr<mjData, decltype(&mj_deleteData)> data(mj_makeData(copy.get()), mj_deleteData);
    aim::CameraRenderer renderer(copy.get(), engine.CameraId(), config.camera_width,
                                 config.camera_height);
    aim::CameraFrame frame;
    auto render = [&]() {
      engine.CopyRenderSettings(copy.get());
      mj_copyData(data.get(), copy.get(), engine.Data());
      mj_forward(copy.get(), data.get());
      frame.state = engine.State();
      renderer.Render(data.get(), frame);
    };
    auto save = [&](const std::string& path) {
      std::ofstream image(path, std::ios::binary);
      image << "P6\n" << frame.width << ' ' << frame.height << "\n255\n";
      image.write(reinterpret_cast<const char*>(frame.rgb.data()), frame.rgb.size());
    };
    auto check = [&](int dominant, int other) {
      int white_lamps = 0;
      for (std::size_t i = 0; i < frame.rgb.size(); i += 3) {
        const double gray = .299 * frame.rgb[i] + .587 * frame.rgb[i + 1] + .114 * frame.rgb[i + 2];
        if (gray > 150 && frame.rgb[i + dominant] > frame.rgb[i + other] + 60) ++white_lamps;
      }
      if (white_lamps < 5)
        throw std::runtime_error("Lamp grayscale threshold/color difference failed");
      // Corners in this view are sky (top) and floor (bottom), away from targets.
      for (int row : {5, frame.height - 6})
        for (int col : {5, frame.width - 6})
          for (int ch = 0; ch < 3; ++ch)
            if (frame.rgb[(row * frame.width + col) * 3 + ch] > 2)
              throw std::runtime_error("Sky/floor is not black in sensor RGB");
    };
    render();
    check(0, 2);
    save(std::string(output_path) + ".red.ppm");
    settings = engine.Target()->Settings();
    settings.color = 1;
    engine.Target()->Configure(settings, engine.Data());
    render();
    check(2, 0);
    save(std::string(output_path) + ".blue.ppm");
    // Restoring sky on the same GL context must restore source sky pixels.
    engine.Environment().SetDarkSky(false);
    render();
    if (frame.rgb[5 * frame.width * 3 + 5 * 3 + 2] < 50)
      throw std::runtime_error("Sky toggle cannot restore original sky");
    std::cout
        << "PASS: black RGB sky/floor, red/blue gray>150 and color gap>60, live sky restore.\n";
    return 0;
  } catch (const std::exception& error) {
    std::cerr << "DARK RENDER FAIL: " << error.what() << '\n';
    return 1;
  }
}

extern "C" int RunShaderRenderProbe(const char* config_path, const char* output_path) {
  namespace aim = rm_auto_aim_sim;
  try {
    auto config = aim::Config::Load(config_path);
    // Exercise the high-contrast YAML look even though the regression fixture
    // intentionally starts with a bright scene.
    config.lighting_brightness = .03;
    config.dark_sky = true;
    config.environment_albedo = 0;
    config.armor_light_whiteness = .65;
    config.camera_bloom = .9;
    config.camera_lamp_intensity = 8;
    aim::Engine engine(config);
    auto settings = engine.Target()->Settings();
    // Put the facing plate near the camera so the generated preview exposes
    // the LED core, its halo, and the surrounding material response.
    settings.center = {-3, 0, 0};
    settings.h1 = settings.h2 = .99;
    settings.color = 0;
    settings.light_whiteness = config.armor_light_whiteness;
    engine.Target()->Configure(settings, engine.Data());
    aim::CameraRenderer renderer(engine.Model(), engine.CameraId(), config.camera_width,
                                 config.camera_height);
    aim::CameraFrame native, output;
    native.state = engine.State();
    renderer.Render(engine.Data(), native);
    {
      std::ofstream image(std::string(output_path) + ".native.ppm", std::ios::binary);
      image << "P6\n" << native.width << ' ' << native.height << "\n255\n";
      image.write(reinterpret_cast<const char*>(native.rgb.data()), native.rgb.size());
    }
    aim::CameraMetrics metrics;
    auto capture = [&](bool shader) {
      for (int attempt = 0; attempt < 30; ++attempt) {
        aim::CameraFrame frame;
        frame.state = engine.State();
        frame.state.time = 17.0 + attempt * .01;
        frame.capture_wall_time = 123.0 + attempt;
        if (renderer.RenderAsync(engine.Data(), std::move(frame), output,
                                 shader, false, 1.0, config.camera_bloom,
                                 config.camera_lamp_intensity, metrics)) return;
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
      }
      throw std::runtime_error("PBO queue did not complete a camera frame");
    };
    capture(false);
    if (output.rgb != native.rgb || output.fx != native.fx || output.fy != native.fy)
      throw std::runtime_error("Native async readback changed RGB orientation or intrinsics");
    // Drain the previously submitted native captures; then look for a shader
    // frame with its own capture timestamp (queue contents must not be mixed).
    bool got_shader = false;
    for (int attempt = 0; attempt < 40; ++attempt) {
      aim::CameraFrame frame;
      frame.state = engine.State();
      frame.state.time = 100 + attempt;
      frame.capture_wall_time = 1000 + attempt;
      if (renderer.RenderAsync(engine.Data(), std::move(frame), output,
                               true, false, 1.0, config.camera_bloom,
                               config.camera_lamp_intensity, metrics) &&
          output.state.time >= 100) {
        got_shader = true;
        break;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    if (!got_shader || !std::isfinite(metrics.gpu_ms) || metrics.gpu_ms <= 0 ||
        !std::isfinite(metrics.gpu_transfer_ms) || metrics.gpu_transfer_ms <= 0 ||
        output.rgb.size() != native.rgb.size() ||
        output.capture_wall_time != 1000 + (output.state.time - 100))
      throw std::runtime_error("Shader output or PBO capture metadata mismatched");
    std::size_t changed = 0;
    for (std::size_t i = 0; i < output.rgb.size(); ++i)
      changed += output.rgb[i] != native.rgb[i];
    if (changed < 1000) throw std::runtime_error("HDR shader did not change camera image");
    std::ofstream image(output_path, std::ios::binary);
    image << "P6\n" << output.width << ' ' << output.height << "\n255\n";
    image.write(reinterpret_cast<const char*>(output.rgb.data()), output.rgb.size());
    if (!image) throw std::runtime_error("Cannot save Shader probe image");
    for (int row : {5, output.height - 6})
      for (int col : {5, output.width - 6})
        for (int ch = 0; ch < 3; ++ch)
          if (output.rgb[(row * output.width + col) * 3 + ch] > 3)
            throw std::runtime_error("Shader camera sky/floor is not black at " +
                                     std::to_string(col) + "," + std::to_string(row) +
                                     ": " + std::to_string(output.rgb[(row * output.width + col) * 3 + ch]));
    const auto lit = output.rgb;
    bool got_unlit = false;
    for (int attempt = 0; attempt < 40; ++attempt) {
      aim::CameraFrame frame;
      frame.state = engine.State();
      frame.state.time = 200 + attempt;
      if (renderer.RenderAsync(engine.Data(), std::move(frame), output,
                               true, false, 1.0, 0.0, 0.0, metrics) &&
          output.state.time >= 200) {
        got_unlit = true;
        break;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    if (!got_unlit) throw std::runtime_error("Cannot capture no-lamp baseline");
    {
      std::ofstream image(std::string(output_path) + ".unlit.ppm", std::ios::binary);
      image << "P6\n" << output.width << ' ' << output.height << "\n255\n";
      image.write(reinterpret_cast<const char*>(output.rgb.data()), output.rgb.size());
    }
    std::size_t lamp_changed = 0;
    for (std::size_t i = 0; i < lit.size(); ++i)
      lamp_changed += std::abs(int(lit[i]) - int(output.rgb[i])) >= 3;
    if (lamp_changed < 100)
      throw std::runtime_error("LED radiance/bloom control changed only " +
                               std::to_string(lamp_changed) + " RGB components");
    std::size_t threshold_lamps = 0;
    for (std::size_t i = 0; i < lit.size(); i += 3) {
      const double gray_lit = .299 * lit[i] + .587 * lit[i + 1] + .114 * lit[i + 2];
      const double gray_unlit = .299 * output.rgb[i] + .587 * output.rgb[i + 1] +
                                .114 * output.rgb[i + 2];
      if (gray_lit > 150 && gray_lit > gray_unlit + 20) ++threshold_lamps;
    }
    if (threshold_lamps < 5)
      throw std::runtime_error("HDR LEDs do not reach binary-image threshold");
    settings.color = 1;
    engine.Target()->Configure(settings, engine.Data());
    bool got_blue = false;
    for (int attempt = 0; attempt < 40; ++attempt) {
      aim::CameraFrame frame;
      frame.state = engine.State();
      frame.state.time = 300 + attempt;
      if (renderer.RenderAsync(engine.Data(), std::move(frame), output,
                               true, false, 1.0, config.camera_bloom,
                               config.camera_lamp_intensity, metrics) &&
          output.state.time >= 300) {
        got_blue = true;
        break;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    if (!got_blue) throw std::runtime_error("Cannot capture blue HDR LEDs");
    {
      std::ofstream image(std::string(output_path) + ".blue.ppm", std::ios::binary);
      image << "P6\n" << output.width << ' ' << output.height << "\n255\n";
      image.write(reinterpret_cast<const char*>(output.rgb.data()), output.rgb.size());
    }
    std::cout << "PASS: async RGB orientation, HDR shader, capture metadata, estimated buffers "
              << metrics.gpu_estimate_mib << " MiB\n";
    return 0;
  } catch (const std::exception& error) {
    std::cerr << "SHADER RENDER FAIL: " << error.what() << '\n';
    return 1;
  }
}

// ---------------------------------------------------------------------------
// Power Rune (RMUC 2027 section 5.6.3) state captures.
//
// Drives the public RuneTarget API (Trigger / HandleContact, with Engine::Step for the
// 2000 Hz clocks) through every rule state and captures the real C++ CameraRenderer
// output (HDR shader camera, 1280x1024, pitch-up gimbal view), a free-camera 3D view and
// a material-visibility report in <output_dir>/rune_report.txt. This is verification
// tooling, not a runtime path: synthetic front-side contacts mirror the HitEvents that
// ProjectilePool delivers in tests/rune_tests.cpp and during ROS runs.
// ---------------------------------------------------------------------------
namespace rune_probe {
namespace aim = rm_auto_aim_sim;

constexpr double kPi = 3.14159265358979323846;

bool Near(double a, double b, double tolerance = 1e-6) { return std::abs(a - b) <= tolerance; }

const char* StateName(aim::RuneState state) {
  switch (state) {
    case aim::RuneState::kInactive: return "inactive";
    case aim::RuneState::kActivating: return "activating";
    case aim::RuneState::kActivated: return "activated";
    case aim::RuneState::kFailed: return "failed";
  }
  return "unknown";
}

struct PixelStats {
  std::size_t bright = 0;  // pixels with max channel >= 140
  std::size_t glow = 0;    // bright and saturated (max - min >= 50)
  std::size_t red = 0;     // red-dominant glow pixels
  std::size_t blue = 0;    // blue-dominant glow pixels
};

PixelStats AnalyzePixels(const std::vector<unsigned char>& rgb) {
  PixelStats stats;
  for (std::size_t index = 0; index + 2 < rgb.size(); index += 3) {
    const int r = rgb[index], g = rgb[index + 1], b = rgb[index + 2];
    const int high = std::max(r, std::max(g, b));
    const int low = std::min(r, std::min(g, b));
    if (high < 140) continue;
    ++stats.bright;
    if (high - low < 50) continue;
    ++stats.glow;
    if (r > g + 35 && r > b + 35) ++stats.red;
    else if (b > r + 35 && b > g + 35) ++stats.blue;
  }
  return stats;
}

void WritePpm(const std::string& path, const std::vector<unsigned char>& rgb, int width,
              int height) {
  std::ofstream out(path, std::ios::binary);
  out << "P6\n" << width << ' ' << height << "\n255\n";
  out.write(reinterpret_cast<const char*>(rgb.data()), static_cast<std::streamsize>(rgb.size()));
  if (!out) throw std::runtime_error("Cannot write image " + path);
}

struct ArmExpect {
  bool active = false;     // target_active (pending pattern)
  bool activated = false;  // target_activated (outer ring / hit flash)
  bool completed = false;  // target_completed (all five groups done)
  bool padding = false;    // arm board outline
  bool leg1 = false;       // V frame + hub-side solid bar
  bool leg2 = false;       // outer dashes
  bool leg3 = false;
  bool arrows = false;     // LEGGING_PROGRESSING arrow flow on the highlighted arm
  int progress = -1;       // visible progress segments 0..5; -1 = do not check
};

class RuneProbe {
 public:
  RuneProbe(const aim::Config& config, const std::string& directory)
      : config_(config),
        directory_(directory),
        engine_(config),
        renderer_(engine_.Model(), engine_.CameraId(), config.camera_width,
                  config.camera_height) {
    std::filesystem::create_directories(directory_);
    report_.open((std::filesystem::path(directory_) / "rune_report.txt").string());
    if (!report_) throw std::runtime_error("Cannot open rune probe report");
  }

  void Run() {
    auto* target = rune();
    Require(target != nullptr, "RuneTarget missing: scenes/rune.xml not included in the lab scene");
    report_ << "Rune capture probe: " << config_.camera_width << "x" << config_.camera_height
            << " shader=" << config_.camera_shader << " exposure=" << config_.camera_exposure
            << " bloom=" << config_.camera_bloom
            << " lamp_intensity=" << config_.camera_lamp_intensity
            << " shadows=" << config_.camera_shadows << "\n";
    // Pixel-count assertions assume the production dark-sky camera look (sim.yaml): with
    // dark_sky=false the bright sky/floor itself is coloured, so only the material-map
    // and snapshot assertions are meaningful there (e.g. from test_config.yaml).
    const bool dark_look = config_.dark_sky;
    report_ << "Dark-sky pixel assertions: " << (dark_look ? "on" : "skipped (bright scene)") << "\n";

    // Deterministic practice setup: Rust-aligned feedback (forgiving wrong hits default,
    // no dark gap, no hit flash, immediate next group). Small rune, CCW, blue.
    aim::RuneSettings base = target->Settings();
    base.center = {config_.rune_x, config_.rune_y, config_.rune_z};
    base.heading = config_.rune_heading;
    base.auto_start = false;
    base.big = false;
    base.direction = 1;
    base.color = 1;
    base.light_whiteness = config_.rune_light_whiteness;
    base.activated_hold = config_.rune_activated_hold;
    base.failed_hold = config_.rune_failed_hold;
    base.wrong_hit_fails = false;  // Rust FUNNY default (forgiving)
    base.seed = config_.rune_seed;
    base.activation_count = 0;
    target->Configure(base, engine_.Data());
    AimAt(base.center);
    Step(40);

    // ---- 1. Inactive: dark mechanism (lifted materials), R unpowered, no glow ----
    Record("rune_inactive");
    {
      const auto snap = target->Snapshot(engine_.Data());
      Check(snap.state == aim::RuneState::kInactive && !snap.big && snap.color == 1 &&
                snap.direction == 1 && !snap.blackout && snap.flash_arm == -1,
            "inactive: snapshot");
      VerifyDark("inactive");
      if (dark_look) Check(last_pixel_.glow <= 3, "inactive: image has coloured glow pixels");
    }
    report_ << "\n=== rune_wide_inactive (free camera) ===\n";
    {
      const double brightness = engine_.Brightness();
      engine_.SetBrightness(0.90);
      engine_.Environment().SetAlbedo(0.32);
      engine_.Environment().SetDarkSky(false);
      FreeCapture("rune_wide_inactive", {-1.0, 0.0, 1.50}, 5.2, 25.0, -10.0, 1280, 960, false);
      engine_.SetBrightness(brightness);
      engine_.Environment().SetAlbedo(config_.environment_albedo);
      engine_.Environment().SetDarkSky(config_.dark_sky);
    }

    // ---- 2. Small rune: immediate hit switch (no gap/flash), forgiving duplicate hit ----
    target->Trigger(engine_.Data());
    Step(10);
    Record("rune_small_highlight");
    {
      const auto snap = target->Snapshot(engine_.Data());
      Check(snap.state == aim::RuneState::kActivating && !snap.big && snap.progress == 0 &&
                snap.targets[0] >= 0 && snap.targets[1] == -1 && !snap.blackout &&
                snap.flash_arm == -1,
            "small highlight: snapshot");
      VerifySmallActivating("small highlight");
      if (dark_look) Check(last_pixel_.blue > 30, "small highlight: blue glow pixels missing");
    }
    // Hit 1 at 60 mm -> ring 7. The next un-hit arm is highlighted in the SAME instant:
    // in one frame the hit arm shows outer ring + all arm lights while the next arm shows
    // the pending pattern + arrows. No dark gap, no flash.
    auto small_event = HitHighlighted(0.060);
    Check(small_event.rune_hit && small_event.rune_ring == 7 &&
              small_event.rune_outcome == "accepted",
          "small hit 1: event");
    {
      const auto snap = target->Snapshot(engine_.Data());
      Check(snap.state == aim::RuneState::kActivating && !snap.blackout &&
                snap.flash_arm == -1 && snap.progress == 1 && snap.hits == 1 &&
                snap.targets[0] >= 0 && snap.targets[0] != small_event.rune_index,
            "small hit immediate: next arm highlighted in same instant, no gap/flash");
      VerifySmallActivating("small hit immediate");
      const std::string hit_arm = "rune_t" + std::to_string(small_event.rune_index) + "_";
      Check(GeomVisible(hit_arm + "target_activated") && GeomVisible(hit_arm + "legging_1") &&
                GeomVisible(hit_arm + "legging_2") && GeomVisible(hit_arm + "legging_3"),
            "small hit arm: outer ring + legging 1/2/3");
      Check(!GeomVisible(hit_arm + "target_active") && !GeomVisible(hit_arm + "arrows"),
            "small hit arm: pending pattern/arrows off");
      const std::string next_arm = "rune_t" + std::to_string(snap.targets[0]) + "_";
      Check(GeomVisible(next_arm + "target_active") && GeomVisible(next_arm + "arrows") &&
                !GeomVisible(next_arm + "target_activated"),
            "small next arm: pending pattern + arrows only");
    }
    Record("rune_small_hit_immediate");
    // Forgiving duplicate hit: a burst second shot on the already-hit arm is ignored
    // (Rust FUNNY=true): no state/visual/timer change, only rejected stats + Last label.
    {
      const auto before = target->Snapshot(engine_.Data());
      const std::string visuals_before = Visuals();
      auto duplicate = HitArm(small_event.rune_index, 0.050);
      Check(!duplicate.rune_hit && duplicate.rune_outcome == "wrong_blade" &&
                duplicate.rune_ring == 0,
            "forgiving duplicate hit: event wrong_blade");
      const auto after = target->Snapshot(engine_.Data());
      Check(after.state == aim::RuneState::kActivating && after.progress == before.progress &&
                after.hits == before.hits && after.targets == before.targets &&
                after.arm_hits == before.arm_hits &&
                after.rejected_hits == before.rejected_hits + 1 &&
                after.contacts == before.contacts + 1 && after.last_outcome == "wrong_blade",
            "forgiving duplicate hit: state/targets unchanged, rejected+1, last=wrong_blade");
      Check(Visuals() == visuals_before, "forgiving duplicate hit: visuals unchanged");
      Record("rune_small_duplicate_forgiven");
      Check(Visuals() == visuals_before, "forgiving duplicate hit: visuals still unchanged");
    }
    // Remaining 4 small groups: every accepted hit highlights the next arm immediately.
    while (target->Snapshot(engine_.Data()).state == aim::RuneState::kActivating) {
      const auto snap = target->Snapshot(engine_.Data());
      Require(snap.targets[0] >= 0 && snap.targets[1] == -1, "small run: expected pending arm");
      auto event = HitHighlighted(0.030);
      Check(event.rune_hit && event.rune_ring == 9, "small run: 30 mm -> ring 9");
      if (target->Snapshot(engine_.Data()).state == aim::RuneState::kActivating) {
        const auto next = target->Snapshot(engine_.Data());
        Check(next.targets[0] >= 0 && next.targets[0] != event.rune_index &&
                  next.progress == snap.progress + 1 && next.hits == snap.hits + 1 &&
                  !next.blackout && next.flash_arm == -1,
              "small run: next un-hit arm highlighted immediately after hit");
      }
    }
    Record("rune_small_activated");
    {
      const auto snap = target->Snapshot(engine_.Data());
      Check(snap.state == aim::RuneState::kActivated && snap.progress == 5 && snap.hits == 5 &&
                snap.rings.size() == 5,
            "small activated: snapshot");
      Check(Near(snap.gain_duration, 45.0) && snap.attack_percent == 0 &&
                snap.defense_percent == 25 && snap.cooling_multiplier == 0 &&
                snap.experience == 1200,
            "small activated: gain");
      Check(snap.activation_count == 0 && snap.total_activations == 1,
            "small activated: activation counts");
      VerifyActivated("small activated");
    }

    // ---- 3. Big rune: Rust feedback, 2027 five-group/10-hit structure ----
    base.big = true;
    target->Configure(base, engine_.Data());
    target->Trigger(engine_.Data());
    Step(10);
    Record("rune_big_group1");
    {
      const auto snap = target->Snapshot(engine_.Data());
      Check(snap.state == aim::RuneState::kActivating && snap.big && snap.progress == 0 &&
                snap.display_progress == 0 && !snap.blackout && snap.flash_arm == -1,
            "big group1: snapshot");
      VerifyBigActivating("big group1");
    }
    // Group 1 first hit at 20 mm -> ring 9. Rust mapping: hit arm shows legging_1 ONLY
    // (target disc dark, no outer ring, no flash); remaining target keeps pattern+arrows;
    // 1 s secondary window; display progress stays 0/5.
    auto big_first = HitHighlighted(0.020);
    Check(big_first.rune_hit && big_first.rune_ring == 9 && big_first.rune_outcome == "accepted",
          "big g1 first hit: event");
    {
      const auto snap = target->Snapshot(engine_.Data());
      Check(snap.state == aim::RuneState::kActivating && !snap.blackout &&
                snap.flash_arm == -1 && snap.secondary_remaining > 0.99 &&
                snap.progress == 1 && snap.hits == 1 && snap.display_progress == 0,
            "big first hit: secondary window, display lags at 0/5, no gap/flash");
      VerifyBigActivating("big first hit");
      const std::string hit_arm = "rune_t" + std::to_string(big_first.rune_index) + "_";
      Check(GeomVisible(hit_arm + "legging_1"), "big hit arm: V frame (legging_1) on");
      Check(!GeomVisible(hit_arm + "target_activated") &&
                !GeomVisible(hit_arm + "target_active") && !GeomVisible(hit_arm + "arrows") &&
                !GeomVisible(hit_arm + "legging_2") && !GeomVisible(hit_arm + "legging_3"),
            "big hit arm: target dark, no outer ring, only legging_1");
      Check(GeomRed(hit_arm + "legging_1") < 0.2, "big hit arm: no whiteness flash boost");
    }
    Record("rune_big_first_hit");
    Step(400);  // +0.2 s: still the 1 s window; nothing flashes
    Record("rune_big_secondary_no_flash");
    {
      const auto snap = target->Snapshot(engine_.Data());
      Check(snap.secondary_remaining > 0.75 && snap.secondary_remaining < 0.85 &&
                snap.flash_arm == -1 && snap.state == aim::RuneState::kActivating,
            "big secondary (0.2 s later): still open, no flash");
      VerifyBigActivating("big secondary no flash");
    }
    // Group 1 second hit at 85 mm -> ring 5. Next group is highlighted in the SAME instant
    // (no dark gap); progress lights advance to 1/5; both hit arms show legging_1 + 1/5 bar.
    auto big_second = HitHighlighted(0.085);
    Check(big_second.rune_hit && big_second.rune_ring == 5 &&
              big_second.rune_outcome == "accepted",
          "big g1 second hit: event");
    {
      const auto snap = target->Snapshot(engine_.Data());
      Check(snap.state == aim::RuneState::kActivating && !snap.blackout &&
                snap.flash_arm == -1 && snap.progress == 1 && snap.hits == 2 &&
                snap.display_progress == 1 && snap.secondary_remaining == 0.0 &&
                snap.targets[0] >= 0 && snap.targets[1] >= 0 &&
                snap.targets[0] != snap.targets[1],
            "big second hit: next group highlighted immediately, no gap, 1/5");
      VerifyBigActivating("big group2 immediate");
    }
    Record("rune_big_group2_immediate");
    // Group 2 first hit at 45 mm -> ring 8; display stays 1/5 during the 1 s window.
    auto g2_first = HitHighlighted(0.045);
    Check(g2_first.rune_hit && g2_first.rune_ring == 8 && g2_first.rune_outcome == "accepted",
          "big g2 first hit: event");
    {
      const auto snap = target->Snapshot(engine_.Data());
      Check(snap.progress == 2 && snap.hits == 3 && snap.display_progress == 1 &&
                snap.secondary_remaining > 0.99 && snap.state == aim::RuneState::kActivating,
            "big group2 secondary: progress 2, display stays 1");
      VerifyBigActivating("big group2 secondary");
    }
    Record("rune_big_group2_secondary");
    auto g2_second = HitHighlighted(0.0);
    Check(g2_second.rune_hit && g2_second.rune_ring == 10, "big g2 second hit: event");
    {
      const auto snap = target->Snapshot(engine_.Data());
      Check(snap.state == aim::RuneState::kActivating && snap.progress == 2 &&
                snap.display_progress == 2 && snap.targets[0] >= 0 && snap.targets[1] >= 0,
            "big g2 second hit: group3 immediate");
      VerifyBigActivating("big group3");
    }
    Record("rune_big_group3");
    auto g3_first = HitHighlighted(0.0);
    Check(g3_first.rune_hit && g3_first.rune_ring == 10, "big g3 first hit: event");
    auto g3_second = HitHighlighted(0.105);
    Check(g3_second.rune_hit && g3_second.rune_ring == 4,
          "big g3 second hit: 105 mm -> ring 4");
    {
      const auto snap = target->Snapshot(engine_.Data());
      Check(snap.state == aim::RuneState::kActivating && snap.progress == 3 &&
                snap.display_progress == 3,
            "big g3 second hit: group4 immediate");
      VerifyBigActivating("big group4");
    }
    Record("rune_big_group4");
    auto g4_first = HitHighlighted(0.0);
    Check(g4_first.rune_hit && g4_first.rune_ring == 10, "big g4 first hit: event");
    auto g4_second = HitHighlighted(0.0);
    Check(g4_second.rune_hit && g4_second.rune_ring == 10, "big g4 second hit: event");
    {
      const auto snap = target->Snapshot(engine_.Data());
      Check(snap.state == aim::RuneState::kActivating && snap.progress == 4 &&
                snap.display_progress == 4,
            "big g4 second hit: group5 immediate");
      VerifyBigActivating("big group5");
    }
    Record("rune_big_group5");
    // Group 5 first hit: progress 5 but still activating, display stays 4/5, 1 s window for
    // the 10th hit; progress_4 stays dark while 4/5 is shown.
    auto g5_first = HitHighlighted(0.0);
    Check(g5_first.rune_hit && g5_first.rune_outcome == "accepted", "big g5 first hit: event");
    {
      const auto snap = target->Snapshot(engine_.Data());
      const bool one_target = (snap.targets[0] >= 0) != (snap.targets[1] >= 0);
      Check(snap.state == aim::RuneState::kActivating && snap.progress == 5 &&
                snap.display_progress == 4 && snap.hits == 9 &&
                snap.secondary_remaining > 0.99 && one_target,
            "big group5 secondary: still 4/5, 1 s window open, 9 hits");
      VerifyBigActivating("big group5 secondary");
      for (int arm = 0; arm < 5; ++arm)
        Check(!GeomVisible("rune_t" + std::to_string(arm) + "_progress_4"),
              "big group5 secondary: progress_4 must stay dark at 4/5");
    }
    Record("rune_big_group5_secondary");
    auto g5_second = HitHighlighted(0.0);
    Check(g5_second.rune_hit && g5_second.rune_ring == 10 &&
              g5_second.rune_outcome == "activated",
          "big g5 second hit: event -> activated");
    Record("rune_big_activated");
    {
      const auto snap = target->Snapshot(engine_.Data());
      Check(snap.state == aim::RuneState::kActivated && snap.progress == 5 && snap.hits == 10 &&
                snap.rings.size() == 10 && !snap.blackout && snap.flash_arm == -1,
            "big activated: snapshot");
      const std::vector<int> expected_rings = {9, 5, 8, 10, 10, 4, 10, 10, 10, 10};
      Check(snap.rings == expected_rings, "big activated: ring sequence");
      Check(Near(snap.average_ring, 8.6, 1e-9), "big activated: average ring");
      Check(Near(snap.gain_duration, 60.0) && snap.attack_percent == 200 &&
                snap.defense_percent == 25 && snap.cooling_multiplier == 3 &&
                snap.experience == 750,
            "big activated: gain table (avg 8.6, 10 hits)");
      Check(snap.activation_count == 1 && snap.total_activations == 2,
            "big activated: cumulative counts");
      VerifyActivated("big activated");
    }
    report_ << "\n=== rune_wide_activated (free camera) ===\n";
    {
      const double brightness = engine_.Brightness();
      engine_.SetBrightness(0.85);
      engine_.Environment().SetAlbedo(0.30);
      engine_.Environment().SetDarkSky(false);
      FreeCapture("rune_wide_activated", {-1.0, 0.0, 1.50}, 5.2, 25.0, -10.0, 1280, 960, false);
      engine_.SetBrightness(brightness);
      engine_.Environment().SetAlbedo(config_.environment_albedo);
      engine_.Environment().SetDarkSky(config_.dark_sky);
    }

    // ---- 4. Forgiving wrong/duplicate hits (default): ignored, run continues ----
    // Second big run (cumulative count 1 -> detection radius 0.105 m).
    target->Trigger(engine_.Data());
    Step(10);
    {
      const auto snap = target->Snapshot(engine_.Data());
      Check(Near(snap.detection_radius, 0.105, 1e-9) && snap.activation_count == 1,
            "second big run: detection radius 105 mm");
    }
    auto forgive_first = HitHighlighted(0.020);
    Check(forgive_first.rune_hit, "forgiving run: g1 first hit");
    {
      const auto before = target->Snapshot(engine_.Data());
      const std::string visuals_before = Visuals();
      auto duplicate = HitArm(forgive_first.rune_index, 0.030);
      Check(!duplicate.rune_hit && duplicate.rune_outcome == "wrong_blade",
            "forgiving big duplicate (already-hit arm in 1 s window): wrong_blade");
      const auto after = target->Snapshot(engine_.Data());
      Check(after.state == aim::RuneState::kActivating && after.secondary_remaining > 0.9 &&
                after.targets == before.targets && after.hits == before.hits &&
                after.progress == before.progress &&
                after.rejected_hits == before.rejected_hits + 1 &&
                after.last_outcome == "wrong_blade",
            "forgiving big duplicate: ignored, secondary window/state/targets unchanged");
      Check(Visuals() == visuals_before, "forgiving big duplicate: visuals unchanged");
      Record("rune_big_duplicate_forgiven");
    }
    auto forgive_second = HitHighlighted(0.030);
    Check(forgive_second.rune_hit, "forgiving run: g1 second hit still accepted");
    {
      const auto snap = target->Snapshot(engine_.Data());
      Check(snap.state == aim::RuneState::kActivating && snap.progress == 1 &&
                snap.hits == 2 && snap.targets[0] >= 0 && snap.targets[1] >= 0,
            "forgiving run: next group immediate after duplicate");
    }
    {
      const auto before = target->Snapshot(engine_.Data());
      const std::string visuals_before = Visuals();
      auto wrong = HitUnlit(0.020);
      Check(!wrong.rune_hit && wrong.rune_outcome == "wrong_blade",
            "forgiving wrong arm: wrong_blade event");
      const auto after = target->Snapshot(engine_.Data());
      Check(after.state == aim::RuneState::kActivating &&
                after.targets == before.targets && after.progress == before.progress &&
                after.hits == before.hits &&
                after.rejected_hits == before.rejected_hits + 1 &&
                after.last_outcome == "wrong_blade",
            "forgiving wrong arm: ignored, state/targets unchanged");
      Check(Visuals() == visuals_before, "forgiving wrong arm: visuals unchanged");
      Record("rune_big_wrong_forgiven");
    }
    {
      // The activation still completes normally after the ignored wrong hit.
      auto a = HitHighlighted(0.0);
      Check(a.rune_hit, "forgiving run: hit after wrong arm accepted");
      auto b = HitHighlighted(0.0);
      Check(b.rune_hit, "forgiving run: second hit after wrong arm accepted");
      const auto snap = target->Snapshot(engine_.Data());
      Check(snap.state == aim::RuneState::kActivating && snap.progress == 2 && snap.hits == 4 &&
                snap.targets[0] >= 0 && snap.targets[1] >= 0,
            "forgiving run: continues to group 3 after ignored wrong hit");
    }

    // ---- 5. Strict rules (rune_wrong_hit_fails=true): 2027 literal failure ----
    base.wrong_hit_fails = true;
    target->Configure(base, engine_.Data());
    target->Trigger(engine_.Data());
    Step(10);
    {
      auto wrong = HitUnlit(0.020);
      Check(!wrong.rune_hit && wrong.rune_outcome == "wrong_blade",
            "strict wrong arm: wrong_blade event");
      const auto snap = target->Snapshot(engine_.Data());
      Check(snap.state == aim::RuneState::kFailed && snap.last_outcome == "wrong_blade" &&
                snap.progress == 0 && snap.hits == 0 && snap.rings.empty() &&
                snap.gain_duration == 0.0,
            "strict wrong arm -> failed(wrong_blade), progress/hits/gain cleared");
      VerifyDark("strict failed");
    }
    Record("rune_strict_failed");
    if (dark_look) Check(last_pixel_.glow <= 3, "strict failed: image has coloured glow pixels");
    Step(3100);  // 1.55 s > failed_hold (1.5 s from sim.yaml)
    {
      const auto snap = target->Snapshot(engine_.Data());
      Check(snap.state == aim::RuneState::kInactive && snap.last_outcome == "wrong_blade" &&
                snap.gain_duration == 0.0 && snap.activation_count == 1,
            "strict failed -> inactive: snapshot");
      VerifyDark("inactive after strict failed");
    }
    target->Trigger(engine_.Data());
    Step(10);
    {
      // Strict duplicate hit: the already-hit arm of a big group fails under strict rules.
      auto first = HitHighlighted(0.020);
      Check(first.rune_hit, "strict duplicate setup: first hit accepted");
      auto duplicate = HitArm(first.rune_index, 0.020);
      Check(!duplicate.rune_hit && duplicate.rune_outcome == "wrong_blade",
            "strict duplicate hit: wrong_blade event");
      const auto snap = target->Snapshot(engine_.Data());
      Check(snap.state == aim::RuneState::kFailed && snap.last_outcome == "wrong_blade" &&
                snap.hits == 0 && snap.progress == 0,
            "strict duplicate hit -> failed(wrong_blade)");
    }
    report_ << "\n=== rune_wide_failed (free camera) ===\n";
    {
      const double brightness = engine_.Brightness();
      engine_.SetBrightness(0.90);
      engine_.Environment().SetAlbedo(0.32);
      engine_.Environment().SetDarkSky(false);
      FreeCapture("rune_wide_failed", {-1.0, 0.0, 1.50}, 5.2, 25.0, -10.0, 1280, 960, false);
      engine_.SetBrightness(brightness);
      engine_.Environment().SetAlbedo(config_.environment_albedo);
      engine_.Environment().SetDarkSky(config_.dark_sky);
    }

    // ---- 6. Red colour, runtime disable/enable, wide 3D view ----
    base.wrong_hit_fails = false;
    base.color = 0;
    target->Configure(base, engine_.Data());
    target->Trigger(engine_.Data());
    Step(10);
    Record("rune_red_group1");
    {
      const auto snap = target->Snapshot(engine_.Data());
      Check(snap.state == aim::RuneState::kActivating && snap.color == 0, "red run: snapshot");
      VerifyBigActivating("red group1");
      if (dark_look)
        Check(last_pixel_.red > last_pixel_.blue && last_pixel_.red > 30,
              "red run: image is red-dominant");
    }
    const auto active_before = target->Snapshot(engine_.Data());
    target->SetEnabled(false, engine_.Data());
    Step(5);
    Record("rune_disabled");
    {
      const int mocap =
          engine_.Model()->body_mocapid[mj_name2id(engine_.Model(), mjOBJ_BODY, "rune_center")];
      const auto snap = target->Snapshot(engine_.Data());
      Check(!snap.enabled && snap.state == aim::RuneState::kActivating,
            "disabled: snapshot keeps state");
      Check(std::abs(engine_.Data()->mocap_pos[3 * mocap] - 1000.0) < 1e-6,
            "disabled: rune parked outside the arena");
      for (int arm = 0; arm < 5; ++arm) ExpectArm(arm, ArmExpect{}, "disabled");
      Check(!GeomVisible("rune_r_powered") && !GeomVisible("rune_r_unpowered"),
            "disabled: R hidden");
      if (dark_look) Check(last_pixel_.glow <= 3, "disabled: image has rune glow pixels");
      Check(Near(snap.angle, active_before.angle, 1e-12), "disabled: rotation frozen");
    }
    target->SetEnabled(true, engine_.Data());
    Step(5);
    Record("rune_reenabled");
    {
      const auto snap = target->Snapshot(engine_.Data());
      Check(snap.enabled && snap.state == aim::RuneState::kActivating &&
                snap.targets == active_before.targets,
            "re-enabled: snapshot restored");
      VerifyBigActivating("re-enabled");
      if (dark_look) Check(last_pixel_.red > 30, "re-enabled: red glow restored");
    }
    base.color = 1;
    target->Configure(base, engine_.Data());
    target->Trigger(engine_.Data());
    Step(10);
    auto wide_first = HitHighlighted(0.020);
    Check(wide_first.rune_hit, "wide setup: g1 first hit");
    auto wide_second = HitHighlighted(0.085);
    Check(wide_second.rune_hit, "wide setup: g1 second hit");
    {
      const auto snap = target->Snapshot(engine_.Data());
      Check(snap.state == aim::RuneState::kActivating && snap.progress == 1 &&
                snap.display_progress == 1 && snap.targets[0] >= 0 && snap.targets[1] >= 0,
            "wide setup: group 2 at 1/5 immediately");
      VerifyBigActivating("wide group2");
    }
    report_ << "\n=== rune_wide_3d (free camera) ===\n";
    {
      const double brightness = engine_.Brightness();
      engine_.SetBrightness(0.95);
      engine_.Environment().SetAlbedo(0.32);
      engine_.Environment().SetDarkSky(false);
      FreeCapture("rune_wide_3d", {-1.0, 0.0, 1.50}, 5.2, 25.0, -10.0, 1280, 960, false);
      engine_.SetBrightness(brightness);
      engine_.Environment().SetAlbedo(config_.environment_albedo);
      engine_.Environment().SetDarkSky(config_.dark_sky);
    }

    report_ << "\n";
    if (failures_ > 0) {
      report_ << "RESULT: " << failures_ << " check(s) FAILED\n";
      throw std::runtime_error("Rune capture probe had " + std::to_string(failures_) +
                               " failed checks");
    }
    report_ << "RESULT: all rune capture checks passed\n";
  }

 private:
  aim::RuneTarget* rune() { return engine_.Rune(); }

  void Check(bool ok, const std::string& message) {
    if (ok) return;
    ++failures_;
    report_ << "  FAIL: " << message << "\n";
    std::cerr << "RUNE CHECK FAIL: " << message << '\n';
  }
  void Require(bool ok, const std::string& message) {
    if (!ok) throw std::runtime_error("Rune probe setup failed: " + message);
  }
  void Step(int steps) {
    for (int index = 0; index < steps; ++index) engine_.Step();
  }

  bool GeomVisible(const std::string& geom_name) const {
    const int geom = mj_name2id(engine_.Model(), mjOBJ_GEOM, geom_name.c_str());
    if (geom < 0) return false;
    const int material = engine_.Model()->geom_matid[geom];
    return material >= 0 && engine_.Model()->mat_rgba[4 * material + 3] > 0.5f;
  }
  double GeomRed(const std::string& geom_name) const {
    const int geom = mj_name2id(engine_.Model(), mjOBJ_GEOM, geom_name.c_str());
    if (geom < 0) return -1.0;
    const int material = engine_.Model()->geom_matid[geom];
    return material >= 0 ? engine_.Model()->mat_rgba[4 * material] : -1.0;
  }

  std::string Visuals() const {
    std::string out;
    for (int arm = 0; arm < 5; ++arm) {
      const std::string prefix = "rune_t" + std::to_string(arm) + "_";
      std::string parts;
      auto add = [&](const char* label, const char* suffix) {
        if (!GeomVisible(prefix + suffix)) return;
        if (!parts.empty()) parts += ",";
        parts += label;
      };
      add("active", "target_active");
      add("activated", "target_activated");
      add("completed", "target_completed");
      add("pad", "padding");
      add("leg1", "legging_1");
      add("leg2", "legging_2");
      add("leg3", "legging_3");
      add("arrows", "arrows");
      std::string progress;
      for (int k = 0; k < 5; ++k)
        progress += GeomVisible(prefix + "progress_" + std::to_string(k)) ? '1' : '0';
      out += "arm" + std::to_string(arm) + "[" + (parts.empty() ? "-" : parts) +
             " prog=" + progress + "] ";
    }
    out += std::string("R=") +
           (GeomVisible("rune_r_powered") ? "powered"
            : GeomVisible("rune_r_unpowered") ? "unpowered"
                                              : "none");
    return out;
  }

  std::string SnapshotText(const aim::RuneSnapshot& snap) const {
    std::ostringstream out;
    out << "state=" << StateName(snap.state) << " enabled=" << snap.enabled
        << " big=" << snap.big << " color=" << snap.color << " dir=" << snap.direction
        << " angle=" << snap.angle << " speed=" << snap.angular_speed
        << " progress=" << snap.progress << " display=" << snap.display_progress
        << " hits=" << snap.hits << " rings=[";
    for (std::size_t index = 0; index < snap.rings.size(); ++index) {
      if (index) out << ',';
      out << snap.rings[index];
    }
    out << "] avg=" << snap.average_ring << " targets=[" << snap.targets[0] << ','
        << snap.targets[1] << "] arm_hits=[" << snap.arm_hits[0] << ',' << snap.arm_hits[1] << ','
        << snap.arm_hits[2] << ',' << snap.arm_hits[3] << ',' << snap.arm_hits[4] << "]"
        << " detect=" << snap.detection_radius << " target_rem=" << snap.target_remaining
        << " sec_rem=" << snap.secondary_remaining << " global_rem=" << snap.global_remaining
        << " blackout=" << snap.blackout << " act_count=" << snap.activation_count
        << " total_acts=" << snap.total_activations << " gain={dur=" << snap.gain_duration
        << ",atk=" << snap.attack_percent << ",def=" << snap.defense_percent
        << ",cool=" << snap.cooling_multiplier << ",exp=" << snap.experience << "}"
        << " last=" << snap.last_outcome << " flash=" << snap.flash_arm
        << " stats={contacts=" << snap.contacts << ",accepted=" << snap.accepted_hits
        << ",rejected=" << snap.rejected_hits << ",rate=" << snap.hit_rate << ",plate=["
        << snap.plate_hits[0] << ',' << snap.plate_hits[1] << ',' << snap.plate_hits[2] << ','
        << snap.plate_hits[3] << ',' << snap.plate_hits[4] << "]}";
    if (snap.big && snap.state == aim::RuneState::kActivating)
      out << " a=" << snap.big_amplitude << " omega=" << snap.big_omega
          << " t=" << snap.activating_time;
    return out.str();
  }

  void Record(const std::string& name, bool capture = true) {
    const auto snap = rune()->Snapshot(engine_.Data());
    report_ << "\n=== " << name << " ===\n  snapshot: " << SnapshotText(snap)
            << "\n  visuals: " << Visuals() << "\n";
    if (!capture) return;
    ShaderCapture(name);
  }

  void ShaderCapture(const std::string& name) {
    aim::CameraMetrics metrics;
    aim::CameraFrame ready;
    const double marker = static_cast<double>(++marker_);
    bool done = false;
    for (int attempt = 0; attempt < 400 && !done; ++attempt) {
      aim::CameraFrame frame;
      frame.state = engine_.State();
      frame.capture_wall_time = marker;
      const bool completed = renderer_.RenderAsync(
          engine_.Data(), std::move(frame), ready, config_.camera_shader, config_.camera_shadows,
          config_.camera_exposure, config_.camera_bloom, config_.camera_lamp_intensity, metrics);
      if (completed && ready.capture_wall_time == marker)
        done = true;
      else
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    if (!done) throw std::runtime_error("Rune shader capture timed out: " + name);
    WritePpm((std::filesystem::path(directory_) / (name + ".ppm")).string(), ready.rgb,
             ready.width, ready.height);
    last_pixel_ = AnalyzePixels(ready.rgb);
    report_ << "  camera " << ready.width << 'x' << ready.height
            << " bright=" << last_pixel_.bright << " glow=" << last_pixel_.glow
            << " red=" << last_pixel_.red << " blue=" << last_pixel_.blue << "\n";
  }

  void FreeCapture(const std::string& name, const std::array<double, 3>& lookat, double distance,
                   double azimuth, double elevation, int width, int height, bool dark_sky) {
    mjvScene scene;
    mjrContext context;
    mjv_defaultScene(&scene);
    mjr_defaultContext(&context);
    mjv_makeScene(engine_.Model(), &scene, engine_.Model()->ngeom + 100);
    mjr_makeContext(engine_.Model(), &context, mjFONTSCALE_100);
    mjr_resizeOffscreen(width, height, &context);
    mjr_setBuffer(mjFB_OFFSCREEN, &context);
    if (context.currentBuffer != mjFB_OFFSCREEN) {
      mjv_freeScene(&scene);
      mjr_freeContext(&context);
      throw std::runtime_error("Free-camera offscreen framebuffer unavailable");
    }
    mjvOption option;
    mjv_defaultOption(&option);
    option.geomgroup[3] = 0;  // hide hitbox proxies like the viewer
    mjvCamera camera;
    mjv_defaultCamera(&camera);
    camera.type = mjCAMERA_FREE;
    for (int axis = 0; axis < 3; ++axis) camera.lookat[axis] = lookat[axis];
    camera.distance = distance;
    camera.azimuth = azimuth;
    camera.elevation = elevation;
    mjv_updateScene(engine_.Model(), engine_.Data(), &option, nullptr, &camera, mjCAT_ALL, &scene);
    aim::SetBlackSky(&scene, dark_sky);
    mjr_render({0, 0, width, height}, &scene, &context);
    std::vector<unsigned char> raw(static_cast<std::size_t>(width) * height * 3);
    mjr_readPixels(raw.data(), nullptr, {0, 0, width, height}, &context);
    std::vector<unsigned char> rgb(raw.size());
    const std::size_t row_size = static_cast<std::size_t>(width) * 3;
    for (int row = 0; row < height; ++row)
      std::memcpy(rgb.data() + row * row_size, raw.data() + (height - 1 - row) * row_size,
                  row_size);
    mjv_freeScene(&scene);
    mjr_freeContext(&context);
    WritePpm((std::filesystem::path(directory_) / (name + ".ppm")).string(), rgb, width, height);
    last_pixel_ = AnalyzePixels(rgb);
    report_ << "  free camera " << width << 'x' << height << " lookat=(" << lookat[0] << ','
            << lookat[1] << ',' << lookat[2] << ") dist=" << distance << " az=" << azimuth
            << " el=" << elevation << " dark_sky=" << dark_sky
            << " bright=" << last_pixel_.bright << " glow=" << last_pixel_.glow
            << " red=" << last_pixel_.red << " blue=" << last_pixel_.blue << "\n";
  }

  // Points the gimbal at the rune centre and reports the projection error.
  double AimAt(const std::array<double, 3>& target) {
    engine_.SetMode(aim::ControlMode::kAuto);
    double pitch = 0.0;
    double yaw = 0.0;
    for (int iteration = 0; iteration < 8; ++iteration) {
      engine_.Mailbox().SetPitch(pitch);
      engine_.Mailbox().SetYaw(yaw);
      for (int index = 0; index < 160; ++index) engine_.Step();
      const auto state = engine_.State();
      mjtNum diff[3] = {target[0] - state.optical.position[0],
                        target[1] - state.optical.position[1],
                        target[2] - state.optical.position[2]};
      mjtNum inverse[4], local[3];
      mju_negQuat(inverse, state.optical.quaternion.data());
      mju_rotVecQuat(local, diff, inverse);
      const double pitch_error = std::atan2(-local[1], local[2]);
      const double yaw_error = -std::atan2(local[0], local[2]);
      pitch = std::clamp(pitch + pitch_error, -0.52, 0.78);
      yaw = std::remainder(yaw + yaw_error, 2 * mjPI);
      if (std::abs(pitch_error) < 5e-4 && std::abs(yaw_error) < 5e-4) break;
    }
    engine_.Mailbox().SetPitch(pitch);
    engine_.Mailbox().SetYaw(yaw);
    for (int index = 0; index < 160; ++index) engine_.Step();
    const auto state = engine_.State();
    mjtNum diff[3] = {target[0] - state.optical.position[0],
                      target[1] - state.optical.position[1],
                      target[2] - state.optical.position[2]};
    mjtNum inverse[4], local[3];
    mju_negQuat(inverse, state.optical.quaternion.data());
    mju_rotVecQuat(local, diff, inverse);
    const auto k = engine_.Intrinsics();
    const double px = k.cx + k.fx * local[0] / local[2];
    const double py = k.cy + k.fy * local[1] / local[2];
    report_ << "Aim: pitch=" << pitch << " rad (" << pitch * 180.0 / kPi << " deg), yaw=" << yaw
            << ", rune centre projects to (" << px << ", " << py << ") in "
            << config_.camera_width << 'x' << config_.camera_height << " with K (" << k.fx << ", "
            << k.fy << ", " << k.cx << ", " << k.cy << ")\n";
    Check(px > config_.camera_width * 0.35 && px < config_.camera_width * 0.65 &&
              py > config_.camera_height * 0.35 && py < config_.camera_height * 0.65,
          "gimbal camera did not centre the rune");
    return pitch;
  }

  // Synthetic front-side contact on a rune hitbox, mirroring ProjectilePool's HitEvent.
  aim::HitEvent HitArm(int arm, double radial_m, bool front = true) {
    auto* target = rune();
    const auto center = target->TargetCenter(arm, engine_.Data());
    const auto normal = target->TargetNormal(arm, engine_.Data());
    // In-plane basis: world +Z projected into the target plane (targets are vertical).
    double up[3] = {-normal[2] * normal[0], -normal[2] * normal[1], 1.0 - normal[2] * normal[2]};
    const double length = std::sqrt(up[0] * up[0] + up[1] * up[1] + up[2] * up[2]);
    if (length > 1e-9) {
      up[0] /= length;
      up[1] /= length;
      up[2] /= length;
    } else {
      up[0] = 1.0;
      up[1] = 0.0;
      up[2] = 0.0;
    }
    aim::HitEvent event;
    event.shot_id = ++shot_id_;
    event.time = engine_.Data()->time;
    event.target_type = "rune";
    event.rune_index = arm;
    event.geom_name = "rune_hitbox_" + std::to_string(arm);
    const double side = front ? -1.0 : 1.0;
    for (int axis = 0; axis < 3; ++axis)
      event.position[axis] = center[axis] + normal[axis] * 0.004 + up[axis] * radial_m;
    for (int axis = 0; axis < 3; ++axis) event.velocity[axis] = side * normal[axis] * 25.0;
    target->HandleContact(event, engine_.Data());
    report_ << "  hit arm=" << arm << " radial=" << radial_m * 1000.0
            << " mm front=" << front << " -> rune_hit=" << event.rune_hit
            << " ring=" << event.rune_ring << " radial_mm=" << event.rune_radial_mm
            << " outcome=" << event.rune_outcome << "\n";
    return event;
  }

  aim::HitEvent HitHighlighted(double radial_m) {
    const auto snap = rune()->Snapshot(engine_.Data());
    const int arm = snap.targets[0] >= 0 ? snap.targets[0] : snap.targets[1];
    Require(arm >= 0, "HitHighlighted: no highlighted arm");
    return HitArm(arm, radial_m);
  }

  aim::HitEvent HitUnlit(double radial_m, bool front = true) {
    const auto snap = rune()->Snapshot(engine_.Data());
    int arm = -1;
    for (int index = 0; index < 5; ++index)
      if (snap.targets[0] != index && snap.targets[1] != index) {
        arm = index;
        break;
      }
    Require(arm >= 0, "HitUnlit: no unlit arm");
    return HitArm(arm, radial_m, front);
  }

  void ExpectArm(int arm, const ArmExpect& expect, const std::string& where) {
    const std::string prefix = "rune_t" + std::to_string(arm) + "_";
    auto visible = [&](const char* suffix) { return GeomVisible(prefix + suffix); };
    const std::string label = where + ": arm" + std::to_string(arm) + " ";
    Check(visible("target_active") == expect.active, label + "target_active");
    Check(visible("target_activated") == expect.activated, label + "target_activated");
    Check(visible("target_completed") == expect.completed, label + "target_completed");
    Check(visible("padding") == expect.padding, label + "padding");
    Check(visible("legging_1") == expect.leg1, label + "legging_1");
    Check(visible("legging_2") == expect.leg2, label + "legging_2");
    Check(visible("legging_3") == expect.leg3, label + "legging_3");
    Check(visible("arrows") == expect.arrows, label + "arrows");
    if (expect.progress >= 0)
      for (int k = 0; k < 5; ++k)
        Check(visible(("progress_" + std::to_string(k)).c_str()) == (k < expect.progress),
              label + "progress_" + std::to_string(k));
  }

  void VerifyDark(const std::string& where) {
    for (int arm = 0; arm < 5; ++arm) ExpectArm(arm, ArmExpect{}, where);
    Check(GeomVisible("rune_r_unpowered") && !GeomVisible("rune_r_powered"),
          where + ": R unpowered visible / powered hidden");
  }

  void VerifyActivated(const std::string& where) {
    for (int arm = 0; arm < 5; ++arm) {
      ArmExpect expect;
      expect.completed = true;
      expect.padding = true;
      expect.leg1 = expect.leg2 = expect.leg3 = true;
      expect.progress = 5;
      ExpectArm(arm, expect, where);
    }
    Check(GeomVisible("rune_r_powered") && !GeomVisible("rune_r_unpowered"),
          where + ": R powered");
  }

  // Rust feedback while activating, small rune: highlighted arm = pending pattern + arrows;
  // every hit arm = target_activated + legging_1/2/3; no blackout and no flash.
  void VerifySmallActivating(const std::string& where) {
    const auto snap = rune()->Snapshot(engine_.Data());
    Check(snap.state == aim::RuneState::kActivating && !snap.big && !snap.blackout &&
              snap.flash_arm == -1 && snap.progress == static_cast<int>(snap.rings.size()) &&
              snap.targets[0] >= 0 && snap.targets[1] == -1,
          where + ": small activating snapshot");
    if (snap.hits > 0) {
      int total = 0;
      for (int ring : snap.rings) total += ring;
      Check(Near(snap.average_ring, static_cast<double>(total) / snap.hits, 1e-9),
            where + ": live average_ring");
    }
    Check(GeomVisible("rune_r_powered") && !GeomVisible("rune_r_unpowered"),
          where + ": R powered");
    for (int arm = 0; arm < 5; ++arm) {
      const bool highlighted = snap.targets[0] == arm;
      const bool hit = snap.arm_hits[arm] > 0;
      Check(!(highlighted && hit), where + ": small rune must not re-highlight a hit arm");
      ArmExpect expect;
      expect.active = highlighted;
      expect.arrows = highlighted;
      expect.activated = hit;  // small hit arm keeps its outer ring
      expect.leg1 = expect.leg2 = expect.leg3 = hit;
      expect.progress = 0;
      ExpectArm(arm, expect, where);
    }
  }

  // Rust feedback while activating, big rune: highlighted arm = pending pattern + arrows;
  // hit arms = legging_1 only + progress bars (no outer ring, no flash, no gap). During
  // the 1 s secondary window exactly one target remains highlighted and the display keeps
  // progress-1; otherwise two targets are highlighted and display == progress.
  void VerifyBigActivating(const std::string& where) {
    const auto snap = rune()->Snapshot(engine_.Data());
    const bool secondary = snap.secondary_remaining > 0.0;
    const int target_count = (snap.targets[0] >= 0 ? 1 : 0) + (snap.targets[1] >= 0 ? 1 : 0);
    const int expected_count = secondary ? 1 : 2;
    Check(snap.state == aim::RuneState::kActivating && snap.big && !snap.blackout &&
              snap.flash_arm == -1,
          where + ": big activating snapshot (no blackout, no flash)");
    Check(target_count == expected_count, where + ": highlighted target count");
    if (expected_count == 2)
      Check(snap.targets[0] != snap.targets[1], where + ": two distinct targets");
    Check(snap.hits == static_cast<int>(snap.rings.size()),
          where + ": hits == ring history size");
    int total = 0;
    for (int ring : snap.rings) total += ring;
    Check(Near(snap.average_ring, snap.hits > 0 ? static_cast<double>(total) / snap.hits : 0.0,
               1e-9),
          where + ": live average_ring");
    const int expected_display = secondary ? snap.progress - 1 : snap.progress;
    Check(snap.display_progress == expected_display, where + ": display_progress formula");
    Check(GeomVisible("rune_r_powered") && !GeomVisible("rune_r_unpowered"),
          where + ": R powered");
    for (int arm = 0; arm < 5; ++arm) {
      const bool highlighted = snap.targets[0] == arm || snap.targets[1] == arm;
      const bool hit = snap.arm_hits[arm] > 0;
      ArmExpect expect;
      expect.active = highlighted;
      expect.arrows = highlighted;
      expect.activated = false;  // big hit arms never show the outer ring in Rust mapping
      expect.leg1 = hit && !highlighted;
      expect.progress = highlighted ? 0 : snap.display_progress;
      ExpectArm(arm, expect, where);
    }
  }

  aim::Config config_;
  std::string directory_;
  aim::Engine engine_;
  aim::CameraRenderer renderer_;
  std::ofstream report_;
  int marker_ = 0;
  std::uint64_t shot_id_ = 0;
  PixelStats last_pixel_;
  int failures_ = 0;
};
}  // namespace rune_probe

extern "C" int RunRuneRenderProbe(const char* config_path, const char* output_dir) {
  namespace aim = rm_auto_aim_sim;
  try {
    auto config = aim::Config::Load(config_path);
    // Only the rune is in frame; armour/outpost regression is covered by their own probes.
    config.armor_enabled = false;
    config.outpost_enabled = false;
    config.rune_enabled = true;
    rune_probe::RuneProbe probe(config, output_dir);
    probe.Run();
    std::cout << "PASS: rune states captured through CameraRenderer into " << output_dir
              << " (see rune_report.txt)\n";
    return 0;
  } catch (const std::exception& error) {
    std::cerr << "RUNE RENDER FAIL: " << error.what() << '\n';
    return 1;
  }
}
