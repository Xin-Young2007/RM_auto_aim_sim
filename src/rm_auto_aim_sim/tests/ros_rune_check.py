#!/usr/bin/env python3
"""ROS2 end-to-end checks for the Power Rune bridge.

Modes (run alongside one rm_auto_aim_sim process started with the matching YAML):
  big       default sim.yaml: latched /sim/rune_enabled, /sim/rune_state auto cycle
            (inactive -> activating -> failed target_timeout -> inactive -> activating),
            big rotation formula a*sin(omega*t)+b, /sim/rune_trigger restart, 20 s global
            timeout (global_timeout), /sim/statistics, /camera/image_raw snapshot.
  small     small fixture (rune_mode small, auto_start false): real projectiles hit the
            highlighted arms via /gimbal/* commands -> /sim/rune_hit + /sim/projectile_hit
            + /sim/statistics, 5-hit activation, then a deliberate wrong-arm shot.
  disabled  rune_enabled=false at startup: latched false, inactive, trigger ignored,
            counters zero, armor still enabled.

Writes <evidence-dir>/ros_evidence_<mode>.json and prints PASS/FAIL lines. Start the sim on
an isolated ROS_DOMAIN_ID (see run_ros_case.sh) so other simulators cannot mix topics.
Note: the 20 s global timeout is a safety net that real-time 2000 Hz play cannot reach
before the 2.5 s primary timeout (max perfect run is 18.3 s); it is covered in
rune_mechanics via a single 20.5 s step. This script checks the observable auto cycle.
"""
import argparse
import json
import math
import sys
import threading
import time
from pathlib import Path

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, Float64, String

BASE_X, BASE_Y, BASE_Z = -5.0, 0.0, 0.65
ARM_RADIUS = 0.7
PROJECTILE_SPEED = 25.0
GRAVITY = 9.81

RESULTS = []


def check(ok, label, detail=""):
    RESULTS.append({"ok": bool(ok), "label": label, "detail": detail})
    print(("PASS  " if ok else "FAIL  ") + label + ((" | " + detail) if detail else ""), flush=True)
    return ok


def muzzle_position(pitch, yaw):
    """Camera/gimbal model: base (-5,0,0.65) -> yaw +0.12 -> pitch +0.14 -> muzzle +0.48."""
    return (
        BASE_X + 0.48 * math.cos(pitch) * math.cos(yaw),
        BASE_Y + 0.48 * math.cos(pitch) * math.sin(yaw),
        BASE_Z + 0.12 + 0.14 + 0.48 * math.sin(pitch),
    )


def target_world(center, angle, arm, heading=0.0):
    theta = math.radians(72.0 * arm) + angle
    return (
        center[0] + ARM_RADIUS * math.cos(theta) * math.sin(heading),
        center[1] - ARM_RADIUS * math.cos(theta) * math.cos(heading),
        center[2] + ARM_RADIUS * math.sin(theta),
    )


def solve_aim(state, arm, pitch_now, yaw_now):
    """Predict the target position at impact (rotation + gravity) and solve pitch/yaw."""
    center = state["center"]
    heading = state.get("heading", 0.0)
    theta0 = math.radians(72.0 * arm) + state["angle"]
    omega = state["angular_speed"]
    pitch, yaw = pitch_now, yaw_now
    flight = 0.17
    for _ in range(6):
        theta = theta0 + omega * flight
        target = target_world(center, theta - math.radians(72.0 * arm), arm, heading)
        muzzle = muzzle_position(pitch, yaw)
        dx, dy, dz = (target[0] - muzzle[0], target[1] - muzzle[1], target[2] - muzzle[2])
        horizontal = math.hypot(dx, dy)
        flight = math.hypot(horizontal, dz) / PROJECTILE_SPEED
        aim_z = target[2] + 0.5 * GRAVITY * flight * flight
        new_yaw = math.atan2(dy, dx)
        new_pitch = math.atan2(aim_z - muzzle[2], horizontal)
        pitch, yaw = new_pitch, new_yaw
    return pitch, yaw, flight, target


class RuneRosCheck(Node):
    def __init__(self):
        super().__init__("rune_ros_check")
        self.lock = threading.Lock()
        self.enabled = {}
        self.rune_states = []
        self.rune_hits = []
        self.proj_hits = []
        self.stats = []
        self.pitch = 0.0
        self.yaw = 0.0
        self.shot_count = 0
        self.image = None
        self.sim_time = 0.0
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        for topic in ("/sim/rune_enabled", "/sim/armor_enabled", "/sim/outpost_enabled"):
            self.create_subscription(Bool, topic, lambda msg, t=topic: self._on_bool(t, msg), latched)
        self.create_subscription(String, "/sim/rune_state", self._on_state, 50)
        self.create_subscription(String, "/sim/rune_hit", self._on_rune_hit, 50)
        self.create_subscription(String, "/sim/projectile_hit", self._on_proj_hit, 50)
        self.create_subscription(String, "/sim/statistics", self._on_stats, 20)
        self.create_subscription(Float64, "/gimbal/pitch", self._on_pitch, 20)
        self.create_subscription(Float64, "/gimbal/yaw", self._on_yaw, 20)
        sensor = QoSProfile(depth=2, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Image, "/image_raw", self._on_image, sensor)
        self.create_subscription(Image, "/camera/image_raw", self._on_image, sensor)
        from rosgraph_msgs.msg import Clock
        self.create_subscription(Clock, "/clock", self._on_clock, sensor)
        command = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.VOLATILE)
        self.pub_trigger = self.create_publisher(Bool, "/sim/rune_trigger", command)
        self.pub_pitch = self.create_publisher(Float64, "/gimbal/target_pitch", 10)
        self.pub_yaw = self.create_publisher(Float64, "/gimbal/target_yaw", 10)
        self.pub_fire = self.create_publisher(Bool, "/gimbal/fire", 10)
        self.stop_spin = threading.Event()
        self.spin_thread = threading.Thread(target=self._spin, daemon=True)
        self.spin_thread.start()

    def _spin(self):
        while not self.stop_spin.is_set() and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.01)

    def close(self):
        self.stop_spin.set()
        self.spin_thread.join(timeout=2.0)

    def _on_bool(self, topic, msg):
        with self.lock:
            self.enabled[topic] = bool(msg.data)

    def _on_state(self, msg):
        try:
            state = json.loads(msg.data)
        except Exception as error:  # noqa: BLE001
            state = {"_parse_error": str(error), "_raw": msg.data}
        with self.lock:
            self.rune_states.append(state)

    def _on_rune_hit(self, msg):
        try:
            event = json.loads(msg.data)
        except Exception as error:  # noqa: BLE001
            event = {"_parse_error": str(error), "_raw": msg.data}
        event["_wall"] = time.time()
        with self.lock:
            self.rune_hits.append(event)

    def _on_proj_hit(self, msg):
        try:
            event = json.loads(msg.data)
        except Exception as error:  # noqa: BLE001
            event = {"_parse_error": str(error), "_raw": msg.data}
        with self.lock:
            self.proj_hits.append(event)

    def _on_stats(self, msg):
        try:
            stats = json.loads(msg.data)
        except Exception:  # noqa: BLE001
            return
        with self.lock:
            self.stats.append(stats)
            if len(self.stats) > 200:
                self.stats = self.stats[-200:]

    def _on_pitch(self, msg):
        with self.lock:
            self.pitch = float(msg.data)

    def _on_yaw(self, msg):
        with self.lock:
            self.yaw = float(msg.data)

    def _on_image(self, msg):
        with self.lock:
            self.image = msg

    def _on_clock(self, msg):
        with self.lock:
            self.sim_time = msg.clock.sec + msg.clock.nanosec * 1e-9

    def latest_state(self):
        with self.lock:
            return dict(self.rune_states[-1]) if self.rune_states else None

    def latest_stats(self):
        with self.lock:
            return dict(self.stats[-1]) if self.stats else None

    def state_count(self):
        with self.lock:
            return len(self.rune_states)

    def states_since(self, index):
        with self.lock:
            return [dict(s) for s in self.rune_states[index:]]

    def hits_since(self, index):
        with self.lock:
            return [dict(h) for h in self.rune_hits[index:]]

    def proj_since(self, index):
        with self.lock:
            return [dict(h) for h in self.proj_hits[index:]]

    def hit_count(self):
        with self.lock:
            return len(self.rune_hits)

    def proj_count(self):
        with self.lock:
            return len(self.proj_hits)

    def wait_until(self, predicate, timeout, poll=0.01):
        deadline = time.time() + timeout
        while time.time() < deadline:
            if predicate():
                return True
            time.sleep(poll)
        return predicate()

    def wait_state(self, predicate, timeout, poll=0.01):
        deadline = time.time() + timeout
        while time.time() < deadline:
            state = self.latest_state()
            if state is not None and predicate(state):
                return state
            time.sleep(poll)
        return self.latest_state() if predicate(self.latest_state() or {}) else None

    def trigger(self):
        message = Bool()
        message.data = True
        self.pub_trigger.publish(message)

    def set_fire(self, enabled):
        message = Bool()
        message.data = bool(enabled)
        self.pub_fire.publish(message)

    def command_aim(self, pitch, yaw, settle=0.16):
        p = Float64()
        p.data = float(pitch)
        self.pub_pitch.publish(p)
        y = Float64()
        y.data = float(yaw)
        self.pub_yaw.publish(y)
        time.sleep(settle)
        # Wait for the ideal servo (8 rad/s) to settle on the commanded angle.
        deadline = time.time() + 0.4
        while time.time() < deadline:
            with self.lock:
                actual_pitch, actual_yaw = self.pitch, self.yaw
            if abs(actual_pitch - pitch) < 0.004 and abs(actual_yaw - yaw) < 0.004:
                break
            time.sleep(0.01)
        return actual_pitch, actual_yaw

    def save_image(self, path):
        with self.lock:
            image = self.image
        if image is None:
            return False
        data = bytes(image.data)
        if image.encoding == "rgb8" and len(data) == image.width * image.height * 3:
            with open(path, "wb") as handle:
                handle.write(b"P6\n%d %d\n255\n" % (image.width, image.height))
                handle.write(data)
            return True
        return False


def run_big(node, evidence):
    """Default sim.yaml: auto cycle, formula, trigger, 20 s global timeout, camera image."""
    ok = True
    ok &= check(node.wait_until(lambda: "/sim/rune_enabled" in node.enabled, 6.0),
                "latched /sim/rune_enabled received")
    with node.lock:
        enabled = dict(node.enabled)
    evidence["enabled"] = enabled
    ok &= check(enabled.get("/sim/rune_enabled") is True, "/sim/rune_enabled == true (sim.yaml)",
                str(enabled.get("/sim/rune_enabled")))
    ok &= check(enabled.get("/sim/armor_enabled") is True, "/sim/armor_enabled still true",
                str(enabled.get("/sim/armor_enabled")))
    ok &= check(enabled.get("/sim/outpost_enabled") is False, "/sim/outpost_enabled false",
                str(enabled.get("/sim/outpost_enabled")))
    state = node.wait_state(lambda s: s.get("state") == "activating", 12.0)
    ok &= check(state is not None, "auto_start enters activating")
    if state is None:
        return False
    contract_keys = {
        "enabled", "state", "mode", "color", "direction", "angle", "angular_speed", "center",
        "heading", "progress", "display_progress", "hits", "rings", "average_ring", "targets",
        "arm_hits", "detection_radius", "target_remaining", "secondary_remaining",
        "global_remaining", "blackout", "activation_count", "total_activations", "gain",
        "last_outcome", "flash_arm", "stats",
    }
    ok &= check(contract_keys.issubset(state.keys()), "/sim/rune_state has all contract keys",
                "missing=" + str(sorted(contract_keys - set(state.keys()))))
    ok &= check(isinstance(state.get("direction"), int) and state["direction"] in (-1, 1),
                "/sim/rune_state direction is signed int -1|+1", str(state.get("direction")))
    ok &= check(state.get("mode") == "big" and state.get("color") == "blue",
                "sim.yaml mode=big color=blue", f"{state.get('mode')}/{state.get('color')}")
    ok &= check(state.get("state") == "activating" and state.get("progress") == 0,
                "auto run starts at group 1")
    targets = state.get("targets", [])
    ok &= check(len(targets) == 2 and targets[0] >= 0 and targets[1] >= 0 and targets[0] != targets[1],
                "big activating highlights 2 distinct arms", str(targets))
    ok &= check(state.get("display_progress") == 0 and abs(state.get("detection_radius", 0) - 0.150) < 1e-9,
                "display 0 and detection radius 150 mm at start",
                f"display={state.get('display_progress')} detect={state.get('detection_radius')}")
    formula_records = []
    start_index = node.state_count()
    time.sleep(0.85)
    samples = [s for s in node.states_since(start_index)
               if s.get("state") == "activating" and s.get("mode") == "big"]
    ok &= check(len(samples) >= 20, "collected big activating state samples", f"n={len(samples)}")
    max_speed_error = 0.0
    for sample in samples:
        a = sample.get("big_amplitude", 0.0)
        omega = sample.get("big_omega", 0.0)
        t = sample.get("activating_time", 0.0)
        b = 2.090 - a
        expected = sample.get("direction", 1) * (a * math.sin(omega * t) + b)
        max_speed_error = max(max_speed_error, abs(sample.get("angular_speed", 0.0) - expected))
        formula_records.append({"a": a, "omega": omega, "t": t,
                                "speed": sample.get("angular_speed"), "expected": expected})
    evidence["big_formula"] = {"samples": formula_records[:40], "max_speed_error": max_speed_error}
    ok &= check(max_speed_error < 2e-3, "big speed matches dir*(a*sin(omega*t)+b)",
                f"max_err={max_speed_error:.2e} a={samples[0].get('big_amplitude'):.3f} "
                f"omega={samples[0].get('big_omega'):.3f}")
    ok &= check(all(0.780 <= s.get("big_amplitude", 0) <= 1.045 for s in samples) and
                all(1.884 <= s.get("big_omega", 0) <= 2.000 for s in samples),
                "a in [0.780,1.045] and omega in [1.884,2.000] from published data")
    t_values = [s.get("activating_time", 0.0) for s in samples]
    ok &= check(all(b >= a for a, b in zip(t_values, t_values[1:])), "activating_time monotonic")
    # Let the primary 2.5 s window expire -> failed(target_timeout), then recover to inactive.
    failed = node.wait_state(lambda s: s.get("state") == "failed", 3.0)
    ok &= check(failed is not None and failed.get("last_outcome") == "target_timeout",
                "2.5 s primary timeout -> failed(target_timeout)",
                f"last_outcome={failed.get('last_outcome') if failed else None}")
    if failed:
        ok &= check(failed.get("progress") == 0 and failed.get("hits") == 0 and
                    failed.get("gain", {}).get("duration", 1) == 0,
                    "failed clears progress/hits/gain")
    inactive = node.wait_state(lambda s: s.get("state") == "inactive", 2.5)
    ok &= check(inactive is not None and inactive.get("last_outcome") == "target_timeout",
                "failed_hold 1.5 s -> inactive (last_outcome kept)",
                f"last_outcome={inactive.get('last_outcome') if inactive else None}")
    ok &= check(inactive is not None and inactive.get("progress") == 0 and
                inactive.get("game", None) is None, "inactive snapshot readable")
    time.sleep(1.4)
    restarted = node.wait_state(lambda s: s.get("state") == "activating", 2.0)
    ok &= check(restarted is not None, "auto_start restarts activating after inactive_delay")
    # Trigger from activating must restart the run immediately (progress 0, fresh 2.5 / 20 s timers).
    before = node.latest_state()
    trigger_wall = time.time()
    node.trigger()
    fresh = node.wait_state(lambda s: s.get("state") == "activating" and
                            abs(s.get("target_remaining", 0.0) - 2.5) < 0.35 and
                            s.get("global_remaining", 0.0) > 19.4 and
                            s.get("progress") == 0, 1.5)
    ok &= check(fresh is not None, "/sim/rune_trigger restarts the run (fresh timers)",
                f"before target_rem={before.get('target_remaining') if before else None}")
    if fresh:
        evidence["after_trigger"] = fresh
        ok &= check(len(fresh.get("targets", [])) == 2 and all(t >= 0 for t in fresh["targets"]),
                    "triggered run highlights 2 targets", str(fresh.get("targets")))
    # Capture the real /image_raw (default sim.yaml topic) while the big rune is activating.
    time.sleep(1.2)
    image_path = "/tmp/verify_tools/ros_camera_big.ppm"
    ok &= check(node.wait_until(lambda: node.image is not None, 3.0),
                "received /image_raw (sensor_msgs/Image)")
    ok &= check(node.save_image(image_path), "saved real /image_raw frame", image_path)
    # Real-time auto cycle: with no hits the 2.5 s primary window fires before the 20 s
    # global window (max perfect run is 18.3 s), so target_timeout is the observable
    # outcome; global_timeout is covered by rune_mechanics (single 20.5 s step).
    timeout = node.wait_state(lambda s: s.get("state") == "failed" and
                              s.get("last_outcome") == "target_timeout", 3.0)
    ok &= check(timeout is not None, "triggered run without hits -> target_timeout (2.5 s)",
                f"last_outcome={timeout.get('last_outcome') if timeout else None}")
    if timeout:
        evidence["after_trigger_timeout"] = timeout
        ok &= check(timeout.get("progress") == 0 and timeout.get("hits") == 0 and
                    timeout.get("gain", {}).get("duration", 1) == 0,
                    "timeout clears progress/hits/gain")
    inactive2 = node.wait_state(lambda s: s.get("state") == "inactive", 2.5)
    ok &= check(inactive2 is not None and inactive2.get("last_outcome") == "target_timeout",
                "failed_hold 1.5 s -> inactive after triggered run")
    restarted2 = node.wait_state(lambda s: s.get("state") == "activating", 2.0)
    ok &= check(restarted2 is not None, "auto_start restarts after triggered-run timeout")
    stats = node.latest_stats()
    evidence["statistics"] = stats
    if stats:
        ok &= check(all(k in stats for k in ("shots", "hits", "hit_rate", "plate_hits",
                                             "outpost_plate_hits", "rune_hits", "rune_rate",
                                             "rune_plate_hits")),
                    "/sim/statistics has old + rune keys", str(sorted(stats.keys())))
        ok &= check(stats.get("rune_hits") == 0 and stats.get("rune_rate") == 0 and
                    stats.get("rune_plate_hits") == [0, 0, 0, 0, 0],
                    "statistics rune counters remain 0 without contacts", str(stats.get("rune_hits")))
    return ok


def fire_once(node, state, arm, evidence, label, wait=0.42):
    """Aim at `arm` (lead + gravity) and fire a short burst; return new rune_hit events."""
    with node.lock:
        pitch_now, yaw_now = node.pitch, node.yaw
    pitch, yaw, flight, target = solve_aim(state, arm, pitch_now, yaw_now)
    actual_pitch, actual_yaw = node.command_aim(pitch, yaw)
    # Re-solve with the achieved pose.
    pitch, yaw, flight, target = solve_aim(node.latest_state() or state, arm, actual_pitch, actual_yaw)
    node.command_aim(pitch, yaw, settle=0.05)
    index = node.hit_count()
    node.set_fire(True)
    time.sleep(0.045)
    node.set_fire(False)
    deadline = time.time() + wait
    while time.time() < deadline:
        if node.hit_count() > index:
            break
        time.sleep(0.01)
    events = node.hits_since(index)
    evidence.setdefault("shots", []).append({
        "label": label, "arm": arm, "aim_pitch": pitch, "aim_yaw": yaw,
        "flight": flight, "target": target, "events": events,
    })
    return events


def run_small_hits(node, evidence):
    ok = True
    ok &= check(node.wait_until(lambda: "/sim/rune_enabled" in node.enabled, 6.0),
                "latched /sim/rune_enabled received")
    state = node.wait_state(lambda s: s.get("state") == "inactive", 5.0)
    ok &= check(state is not None and state.get("mode") == "small",
                "small fixture starts inactive", f"mode={state.get('mode') if state else None}")
    if state is None:
        return False
    node.trigger()
    state = node.wait_state(lambda s: s.get("state") == "activating" and
                            s.get("targets", [-1])[0] >= 0, 2.0)
    ok &= check(state is not None, "/sim/rune_trigger starts small run")
    if state is None:
        return False
    accepted = 0
    attempts = 0
    while attempts < 24:
        state = node.latest_state()
        if state is None:
            break
        if state.get("state") == "activated":
            break
        if state.get("state") != "activating":
            break
        if state.get("blackout"):
            time.sleep(0.03)
            continue
        arm = state["targets"][0] if state["targets"][0] >= 0 else state["targets"][1]
        if arm < 0:
            time.sleep(0.03)
            continue
        attempts += 1
        before = state.get("hits", 0)
        events = fire_once(node, state, arm, evidence, f"small-accept-{attempts}")
        time.sleep(0.03)
        after = node.latest_state()
        if after and after.get("hits", 0) > before:
            accepted += 1
            ok &= check(any(e.get("rune_hit") is True and e.get("outcome") in ("accepted", "activated")
                            for e in events),
                        f"accepted hit {accepted}: /sim/rune_hit rune_hit=true",
                        str([(e.get("outcome"), e.get("ring"), e.get("radial_mm")) for e in events]))
        else:
            # A wrong-arm contact (should not happen when aiming at the highlighted arm) fails strict.
            if after and after.get("state") == "failed":
                break
            time.sleep(0.05)
    final = node.latest_state()
    evidence["final_state"] = final
    ok &= check(final is not None and final.get("state") == "activated",
                "small run reaches activated (5 accepted hits)",
                f"state={final.get('state') if final else None} hits={final.get('hits') if final else None} accepted={accepted}")
    if final and final.get("state") == "activated":
        gain = final.get("gain", {})
        ok &= check(final.get("hits") == 5 and final.get("progress") == 5 and
                    final.get("arm_hits") == [1, 1, 1, 1, 1],
                    "small activation uses 5 distinct arms", str(final.get("arm_hits")))
        ok &= check(gain.get("duration") == 45 and gain.get("attack_percent") == 0 and
                    gain.get("defense_percent") == 25 and gain.get("cooling_multiplier") == 0 and
                    gain.get("experience") == 1200,
                    "small gain table 45 s / 0 / 25 / 0 / 1200", str(gain))
        ok &= check(final.get("activation_count") == 0 and final.get("total_activations") == 1,
                    "small activation does not increment big activation_count",
                    f"count={final.get('activation_count')} total={final.get('total_activations')}")
    all_hits = node.hits_since(0)
    accepted_events = [e for e in all_hits if e.get("rune_hit") is True]
    ok &= check(len(accepted_events) >= 1, "at least one accepted /sim/rune_hit event",
                f"n={len(accepted_events)}")
    if accepted_events:
        e = accepted_events[0]
        keys = {"shot_id", "sim_time", "arm", "rune_hit", "ring", "radial_mm", "outcome",
                "position", "velocity", "target_type"}
        ok &= check(keys.issubset(e.keys()), "/sim/rune_hit has all contract keys",
                    "missing=" + str(sorted(keys - set(e.keys()))))
        ok &= check(e.get("target_type") == "rune" and 1 <= e.get("ring", 0) <= 10 and
                    e.get("outcome") in ("accepted", "activated"),
                    "accepted event fields sane", f"ring={e.get('ring')} radial_mm={e.get('radial_mm')}")
        radial_mm = e.get("radial_mm", 0.0)
        expected_ring = max(1, min(10, 11 - math.ceil(round(radial_mm) / 15.0)))
        ok &= check(e.get("ring") == expected_ring,
                    "event ring matches clamp(11-ceil(round(radial_mm)/15),1,10)",
                    f"radial_mm={radial_mm} ring={e.get('ring')} expected={expected_ring}")
        ok &= check(isinstance(e.get("position"), list) and len(e["position"]) == 3 and
                    isinstance(e.get("velocity"), list) and len(e["velocity"]) == 3,
                    "event position/velocity are 3-arrays")
        ok &= check(isinstance(e.get("arm"), int) and 0 <= e["arm"] <= 4, "event arm 0..4")
    # /sim/projectile_hit must carry the same event with rune_* fields appended.
    proj_rune = [p for p in node.proj_since(0) if p.get("target_type") == "rune"]
    evidence["proj_rune_count"] = len(proj_rune)
    ok &= check(len(proj_rune) == len(all_hits), "/sim/projectile_hit rune count == /sim/rune_hit",
                f"{len(proj_rune)} vs {len(all_hits)}")
    if proj_rune:
        p = proj_rune[0]
        ok &= check(all(k in p for k in ("shot_id", "sim_time", "armor_hit", "target_type",
                                         "armor_index", "geom", "position", "rune_index",
                                         "rune_hit", "rune_ring", "rune_radial_mm",
                                         "rune_outcome")),
                    "/sim/projectile_hit rune event has old + rune keys")
        ok &= check(p.get("armor_hit") is False and p.get("armor_index") == -1 and
                    p.get("rune_index") == p.get("rune_index"),
                    "rune event armor_hit=false armor_index=-1")
        paired = [e for e in all_hits if e.get("shot_id") == p.get("shot_id")]
        ok &= check(bool(paired) and paired[0].get("outcome") == p.get("rune_outcome") and
                    paired[0].get("ring") == p.get("rune_ring"),
                    "rune_hit / projectile_hit fields agree for same shot_id")
    stats = node.latest_stats()
    evidence["statistics_before_wrong"] = stats
    if stats:
        ok &= check(stats.get("rune_hits") == 5 and stats.get("rune_plate_hits") == [1, 1, 1, 1, 1],
                    "/sim/statistics rune_hits=5 and plate_hits=[1,1,1,1,1]",
                    f"hits={stats.get('rune_hits')} plates={stats.get('rune_plate_hits')}")
        ok &= check(stats.get("hits") == 0 and stats.get("plate_hits") == [0, 0, 0, 0],
                    "rune hits do not increment armor hit counters", str(stats.get("hits")))
        ok &= check(stats.get("rune_rate", 0) > 0, "rune_rate > 0", str(stats.get("rune_rate")))
    # Deliberate wrong-arm shot -> strict failure wrong_blade.
    node.trigger()
    state = node.wait_state(lambda s: s.get("state") == "activating" and
                            s.get("targets", [-1])[0] >= 0, 2.0)
    ok &= check(state is not None, "trigger for wrong-arm failure run")
    if state is not None:
        events = []
        failed = None
        for attempt in range(4):
            current = node.latest_state()
            if current is None or current.get("state") != "activating":
                break
            targets = current["targets"]
            bad_arm = next(i for i in range(5) if i not in targets)
            events = fire_once(node, current, bad_arm, evidence, f"wrong-arm-{attempt}", wait=0.5)
            failed = node.wait_state(lambda s: s.get("state") == "failed", 1.0)
            if failed is not None:
                break
        wrong = [e for e in events if e.get("outcome") == "wrong_blade"]
        ok &= check(bool(wrong) and wrong[0].get("rune_hit") is False and
                    wrong[0].get("ring") == 0,
                    "unlit arm projectile -> /sim/rune_hit outcome=wrong_blade, rune_hit=false, ring=0",
                    str([(e.get("outcome"), e.get("rune_hit"), e.get("ring")) for e in events]))
        ok &= check(failed is not None and failed.get("last_outcome") == "wrong_blade",
                    "wrong arm -> failed(last_outcome=wrong_blade)",
                    f"last={failed.get('last_outcome') if failed else None}")
        if failed:
            ok &= check(failed.get("progress") == 0 and failed.get("hits") == 0 and
                        failed.get("gain", {}).get("duration") == 0,
                        "failed clears progress/hits/gain")
        stats = node.latest_stats()
        evidence["statistics_after_wrong"] = stats
        if stats:
            ok &= check(stats.get("rune_hits") == 5, "accepted rune count unchanged by wrong hit",
                        str(stats.get("rune_hits")))
        proj_wrong = [p for p in node.proj_since(0) if p.get("rune_outcome") == "wrong_blade"]
        ok &= check(bool(proj_wrong), "/sim/projectile_hit carries rune_outcome=wrong_blade",
                    f"n={len(proj_wrong)}")
    return ok


def run_disabled(node, evidence):
    ok = True
    ok &= check(node.wait_until(lambda: "/sim/rune_enabled" in node.enabled, 6.0),
                "latched /sim/rune_enabled received")
    with node.lock:
        enabled = dict(node.enabled)
    evidence["enabled"] = enabled
    ok &= check(enabled.get("/sim/rune_enabled") is False,
                "/sim/rune_enabled == false when rune_enabled:false", str(enabled.get("/sim/rune_enabled")))
    ok &= check(enabled.get("/sim/armor_enabled") is True, "/sim/armor_enabled still true")
    state = node.wait_state(lambda s: s is not None, 3.0)
    ok &= check(state is not None and state.get("enabled") is False,
                "/sim/rune_state enabled=false", str(state.get("enabled") if state else None))
    if state:
        ok &= check(state.get("state") == "inactive", "disabled rune stays inactive",
                    str(state.get("state")))
    time.sleep(2.2)
    state = node.latest_state()
    ok &= check(state is not None and state.get("state") == "inactive",
                "disabled rune does not auto-start", str(state.get("state") if state else None))
    node.trigger()
    time.sleep(0.6)
    state = node.latest_state()
    ok &= check(state is not None and state.get("state") == "inactive",
                "trigger ignored while rune disabled", str(state.get("state") if state else None))
    stats = node.latest_stats()
    evidence["statistics"] = stats
    if stats:
        ok &= check(stats.get("rune_hits") == 0 and stats.get("rune_plate_hits") == [0, 0, 0, 0, 0],
                    "statistics rune counters zero when disabled")
    return ok


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("mode", choices=["big", "small", "disabled"])
    parser.add_argument("--evidence-dir", default="/tmp")
    args = parser.parse_args()
    rclpy.init()
    node = RuneRosCheck()
    evidence = {"mode": args.mode, "started": time.time()}
    try:
        if args.mode == "big":
            ok = run_big(node, evidence)
        elif args.mode == "small":
            ok = run_small_hits(node, evidence)
        else:
            ok = run_disabled(node, evidence)
    except Exception as error:  # noqa: BLE001
        import traceback
        traceback.print_exc()
        ok = False
        evidence["exception"] = str(error)
    evidence["results"] = RESULTS
    evidence["passed"] = bool(ok)
    path = Path(args.evidence_dir) / f"ros_evidence_{args.mode}.json"
    path.write_text(json.dumps(evidence, indent=1, default=str))
    failed = [r for r in RESULTS if not r["ok"]]
    print(f"\n{'PASS' if ok else 'FAIL'}: {len(RESULTS) - len(failed)}/{len(RESULTS)} checks passed; "
          f"evidence -> {path}", flush=True)
    node.close()
    node.destroy_node()
    rclpy.shutdown()
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
