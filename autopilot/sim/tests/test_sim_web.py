#!/usr/bin/env python3
"""
Unit and integration tests for the Python Web Simulator (sim_web.py).
Tests ctypes byte contract compatibility, kinematic follower physics,
3D geometric collision detection, and camera perception raycasting.
"""

import unittest
import math
import ctypes
import sys
import os

# Ensure autopilot/sim is in python import path
sim_dir = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if sim_dir not in sys.path:
    sys.path.insert(0, sim_dir)

import sim_web


class TestCtypesPacketLayouts(unittest.TestCase):
    """Verify that ctypes packed struct sizes match shared C++ contract sizes."""

    def test_pose_struct_size(self):
        self.assertEqual(ctypes.sizeof(sim_web.Pose), 64)

    def test_flight_command_struct_size(self):
        self.assertEqual(ctypes.sizeof(sim_web.FlightCommand), 34)

    def test_vision_packet_struct_size(self):
        self.assertEqual(ctypes.sizeof(sim_web.VisionPacket), 588)

    def test_ui_command_packet_struct_size(self):
        self.assertEqual(ctypes.sizeof(sim_web.UICommandPacket), 45)

    def test_telemetry_packet_struct_size(self):
        self.assertEqual(ctypes.sizeof(sim_web.TelemetryPacket), 152)

    def test_tag_measurement_struct_size(self):
        self.assertEqual(ctypes.sizeof(sim_web.TagMeasurement), 35)

    def test_ui_status_packet_struct_size(self):
        self.assertEqual(ctypes.sizeof(sim_web.UIStatusPacket), 37)

    def test_mavlink_v2_encode_packet(self):
        import struct
        payload = struct.pack("<IBBBBB", 0, 2, 3, 0, 4, 3)
        packet = sim_web.mavlink_v2_encode(
            seq=1, sysid=1, compid=1,
            msgid=sim_web.MAVLINK_MSG_ID_HEARTBEAT,
            crc_extra=sim_web.MAVLINK_CRC_EXTRA_HEARTBEAT,
            payload_bytes=payload
        )
        self.assertEqual(packet[0], sim_web.MAVLINK_STX_V2) # 0xFD
        self.assertEqual(packet[1], len(payload)) # 9 bytes
        self.assertEqual(len(packet), 10 + len(payload) + 2) # 21 bytes

    def test_flight_command_binary_roundtrip(self):
        cmd = sim_web.FlightCommand()
        cmd.tx = 1.25
        cmd.ty = -2.5
        cmd.tz = 1.15
        cmd.tyaw = 0.785
        cmd.en = 1
        cmd.est = 0

        raw_bytes = ctypes.string_at(ctypes.byref(cmd), ctypes.sizeof(cmd))
        self.assertEqual(len(raw_bytes), 34)

        recovered = sim_web.FlightCommand.from_buffer_copy(raw_bytes)
        self.assertAlmostEqual(recovered.tx, 1.25, places=5)
        self.assertAlmostEqual(recovered.ty, -2.5, places=5)
        self.assertAlmostEqual(recovered.tz, 1.15, places=5)
        self.assertAlmostEqual(recovered.tyaw, 0.785, places=4)
        self.assertEqual(recovered.en, 1)
        self.assertEqual(recovered.est, 0)


class TestFollowerPhysics(unittest.TestCase):
    """Verify kinematic follower lag, saturation, wind drift, and vision correction."""

    def setUp(self):
        self.follower = sim_web.FollowerSimulator()
        self.follower.noise_enabled = False
        self.reset_follower(0.0, 0.0, 1.0, 0.0)

    def reset_follower(self, x=0.0, y=0.0, z=1.0, yaw=0.0):
        self.follower.true_x = x
        self.follower.true_y = y
        self.follower.true_z = z
        self.follower.true_yaw = yaw
        self.follower.vx = 0.0
        self.follower.vy = 0.0
        self.follower.vz = 0.0
        self.follower.feedback_x = x
        self.follower.feedback_y = y
        self.follower.feedback_z = z
        self.follower.feedback_yaw = yaw

    def test_step_response_approaches_target(self):
        cmd = sim_web.FlightCommand()
        cmd.tx = 2.0
        cmd.ty = 1.0
        cmd.tz = 1.5
        cmd.tyaw = 0.5
        cmd.en = 1

        for _ in range(100):
            self.follower.step(cmd, dt=0.05)

        self.assertAlmostEqual(self.follower.true_x, 2.0, delta=0.05)
        self.assertAlmostEqual(self.follower.true_y, 1.0, delta=0.05)
        self.assertAlmostEqual(self.follower.true_z, 1.5, delta=0.05)
        self.assertAlmostEqual(self.follower.true_yaw, 0.5, delta=0.05)

    def test_vector_acceleration_limiting(self):
        self.follower.max_acceleration = 5.0
        cmd = sim_web.FlightCommand()
        cmd.tx = 100.0
        cmd.ty = 100.0
        cmd.tz = 50.0
        cmd.en = 1

        dt = 0.01
        prev_vx, prev_vy, prev_vz = 0.0, 0.0, 0.0
        for i in range(50):
            self.follower.step(cmd, dt=dt)
            if i > 0:
                ax = (self.follower.vx - prev_vx) / dt
                ay = (self.follower.vy - prev_vy) / dt
                az = (self.follower.vz - prev_vz) / dt
                lin_acc = math.sqrt(ax * ax + ay * ay + az * az)
                self.assertLessEqual(lin_acc, self.follower.max_acceleration + 0.1)
            prev_vx = self.follower.vx
            prev_vy = self.follower.vy
            prev_vz = self.follower.vz

    def test_velocity_saturation_limits(self):
        self.follower.max_velocity_xy = 2.0
        self.follower.max_velocity_z = 1.0
        cmd = sim_web.FlightCommand()
        cmd.tx = 50.0
        cmd.ty = 50.0
        cmd.tz = 50.0
        cmd.en = 1

        for _ in range(100):
            self.follower.step(cmd, dt=0.05)
            h_speed = math.sqrt(self.follower.vx ** 2 + self.follower.vy ** 2)
            self.assertLessEqual(h_speed, self.follower.max_velocity_xy + 1e-4)
            self.assertLessEqual(abs(self.follower.vz), self.follower.max_velocity_z + 1e-4)

    def test_wind_drift_integration(self):
        self.follower.drift_vel_x = 0.20
        self.follower.drift_vel_y = -0.10
        cmd = sim_web.FlightCommand()
        cmd.tx = 0.0
        cmd.ty = 0.0
        cmd.tz = 1.0
        cmd.en = 1

        for _ in range(40):
            self.follower.step(cmd, dt=0.05)

        # Controller opposes drift, resulting in steady-state wind offset
        self.assertGreater(self.follower.total_dist, 0.02)
        self.assertGreater(self.follower.true_x, 0.02)
        self.assertLess(self.follower.true_y, -0.01)

    def test_tag_drift_correction(self):
        self.reset_follower(1.5, -0.7, 1.0, 0.0)
        self.follower.correct_drift(2.0, -1.0, 1.0, 0.0, confidence=0.95)

        # Innovation should shift feedback pose closer to surveyed location
        self.assertGreater(self.follower.feedback_x, 1.7)
        self.assertLess(self.follower.feedback_y, -0.8)

    def test_initial_ground_level(self):
        new_follower = sim_web.FollowerSimulator()
        self.assertEqual(new_follower.true_z, 0.0)

    def test_disarmed_fall_downward(self):
        self.reset_follower(0.0, 0.0, 1.0, 0.0)
        disarm_cmd = sim_web.FlightCommand(0.0, 0.0, 1.0, 0.0, False, False)
        for _ in range(20):
            self.follower.step(disarm_cmd, dt=0.05)
        # 20 * 0.05s * 2.0 m/s = 2.0m descent, clamped to 0.0
        self.assertAlmostEqual(self.follower.true_z, 0.0, delta=0.01)

    def test_estop_gravitational_acceleration(self):
        self.reset_follower(0.0, 0.0, 10.0, 0.0)
        estop_cmd = sim_web.FlightCommand(0.0, 0.0, 10.0, 0.0, False, True)
        self.follower.step(estop_cmd, dt=0.1)
        self.assertAlmostEqual(self.follower.vz, -0.981, delta=0.01)
        self.follower.step(estop_cmd, dt=0.1)
        self.assertAlmostEqual(self.follower.vz, -1.962, delta=0.01)


class TestCollisionDetection(unittest.TestCase):
    """Verify 3D hoop rim, aperture, and pylon collision detection."""

    def setUp(self):
        self.goals = [
            {"shape": 1, "x": 2.5, "y": 0.0, "z": 1.0, "yaw": 0.0},     # Circle (R=0.22)
            {"shape": 2, "x": 2.5, "y": -1.3, "z": 1.0, "yaw": 0.0},    # Triangle
            {"shape": 3, "x": 2.5, "y": 1.3, "z": 1.0, "yaw": 0.0},     # Square (L=0.1768)
        ]

    def test_aperture_pass_through_no_collision(self):
        collided, reason = sim_web.check_collision(2.5, 0.0, 1.0, 0.0, self.goals)
        self.assertFalse(collided)

    def test_circle_rim_collision(self):
        # Circle rim at radius 0.22m in gate plane (u = 0, v = 0.22)
        collided, reason = sim_web.check_collision(2.5, 0.22, 1.0, 0.0, self.goals)
        self.assertTrue(collided)
        self.assertIn("Gate 1 hoop rim", reason)

    def test_vertical_pylon_collision(self):
        # Post below the gate (z = 0.40m, directly under circle gate center at x=2.5, y=0.0)
        collided, reason = sim_web.check_collision(2.5, 0.0, 0.40, 0.0, self.goals)
        self.assertTrue(collided)
        self.assertIn("Gate 1 pylon", reason)

    def test_triangle_aperture_no_collision(self):
        collided, reason = sim_web.check_collision(2.5, -1.3, 1.0, 0.0, self.goals)
        self.assertFalse(collided)

    def test_triangle_apex_collision(self):
        # Triangle apex is at (u=0, w=+0.35) -> z = 1.35
        collided, reason = sim_web.check_collision(2.5, -1.3, 1.35, 0.0, self.goals)
        self.assertTrue(collided)
        self.assertIn("Gate 2 hoop rim", reason)

    def test_square_aperture_no_collision(self):
        collided, reason = sim_web.check_collision(2.5, 1.3, 1.0, 0.0, self.goals)
        self.assertFalse(collided)

    def test_square_edge_collision(self):
        # Square edge at w = 0.1768m -> z = 1.1768m
        collided, reason = sim_web.check_collision(2.5, 1.3, 1.1768, 0.0, self.goals)
        self.assertTrue(collided)
        self.assertIn("Gate 3 hoop rim", reason)

    def test_far_drone_no_collision(self):
        collided, reason = sim_web.check_collision(0.0, 0.0, 1.0, 0.0, self.goals)
        self.assertFalse(collided)

    def test_oblique_approach_clips_gate_rim(self):
        # A corrupted diagonal approach trajectory from an off-axis standoff (e.g. y = -1.05m)
        # entering Gate 2 (at x=2.5, y=-1.3) clips the hoop rim where lateral displacement
        # exceeds the inner aperture boundary (offset = 0.25m > hoop aperture)
        collided, reason = sim_web.check_collision(2.45, -1.05, 1.0, -0.48, self.goals)
        self.assertTrue(collided)
        self.assertIn("Gate 2 hoop rim", reason)

    def test_orthogonal_approach_maintains_clearance(self):
        # A strictly orthogonal approach path through Gate 1 center (y = 0.0 for self.goals[0])
        # maintains high clearance across the entire traversal without collisions
        for x in [1.75, 2.0, 2.25, 2.5, 2.75, 3.0, 3.25]:
            collided, reason = sim_web.check_collision(x, 0.0, 1.0, 0.0, self.goals)
            self.assertFalse(collided, f"Unexpected collision at x={x}: {reason}")


class TestCameraPerception(unittest.TestCase):
    """Verify camera frustum, range limits, and tag raycasting."""

    def setUp(self):
        self.tags = [
            {"id": 10, "x": 1.5, "y": 0.0, "z": 1.0, "size": 0.16},
            {"id": 11, "x": -2.0, "y": 0.0, "z": 1.0, "size": 0.16}, # Behind drone
        ]

    def test_tag_ahead_detected(self):
        tag_detections = sim_web.evaluate_camera_tags(0.5, 0.0, 1.0, 0.0, self.tags)
        tag_ids = [t["id"] for t in tag_detections]
        self.assertIn(10, tag_ids)
        self.assertNotIn(11, tag_ids) # Tag 11 is behind camera

    def test_back_facing_tag_occluded(self):
        # Drone is past the tag (at x=2.5) looking back (-X) at tag (x=1.5, yaw=0) whose front faces -X
        tags = [{"id": 12, "x": 1.5, "y": 0.0, "z": 1.0, "yaw": 0.0, "size": 0.16}]
        dets = sim_web.evaluate_camera_tags(2.5, 0.0, 1.0, math.pi, tags)
        self.assertEqual(dets, [])

    def test_tag_occluded_by_gate_rim_and_pylon(self):
        goals = [{"shape": 1, "x": 2.0, "y": 0.0, "z": 1.0, "yaw": 0.0, "present": True}]
        # Tag behind Circle rim (y=0, z=1.22 -> radius 0.22m rim blocks ray)
        rim_tag = [{"id": 20, "x": 3.0, "y": 0.0, "z": 1.22, "yaw": 0.0, "size": 0.16}]
        self.assertEqual(sim_web.evaluate_camera_tags(0.82, 0.0, 1.18, 0.0, rim_tag, goals=goals), [])
        # Tag behind Circle support pylon (y=0, z=0.50 -> pylon at x=2.0, y=0, z<0.75 blocks ray)
        pylon_tag = [{"id": 21, "x": 3.0, "y": 0.0, "z": 0.50, "yaw": 0.0, "size": 0.16}]
        self.assertEqual(sim_web.evaluate_camera_tags(0.82, 0.0, 0.46, 0.0, pylon_tag, goals=goals), [])
        # Tag visible cleanly through open center of Circle
        clear_tag = [{"id": 22, "x": 3.0, "y": 0.0, "z": 1.00, "yaw": 0.0, "size": 0.16}]
        self.assertEqual([t["id"] for t in sim_web.evaluate_camera_tags(0.82, 0.0, 0.96, 0.0, clear_tag, goals=goals)], [22])

    def test_default_surveyed_tags_loaded(self):
        tags = sim_web.load_default_surveyed_tags()
        self.assertGreater(len(tags), 0)
        for t in tags:
            self.assertIn("id", t)
            self.assertIn("x", t)
            self.assertIn("y", t)
            self.assertIn("z", t)


class TestRepeatedSimulations(unittest.TestCase):
    """Verify repeated simulations and run-after-run sequences for collision-free orthogonal traversal."""

    def setUp(self):
        self.goals = [
            {"id": 1, "shape": 1, "x": 2.5, "y": -1.3, "z": 1.0, "yaw": 0.0},
            {"id": 2, "shape": 2, "x": 2.5, "y":  0.0, "z": 1.0, "yaw": 0.0},
            {"id": 3, "shape": 3, "x": 2.5, "y":  1.3, "z": 1.0, "yaw": 0.0},
        ]

    def test_repeated_runs_traversal_direction_and_no_collision(self):
        """Run 5 repeated simulations, verifying order (1->2->3), right directions (+X, -X, +X), and zero collisions."""
        num_runs = 5
        for run in range(num_runs):
            # Waypoint corridor segments through default arena gates:
            # 1. Takeoff from (0, 0, 1) and approach Gate 1 entrance standoff (1.75, -1.3, 1.0)
            # 2. Traverse Gate 1 orthogonally from (1.75, -1.3, 1.0) to (3.25, -1.3, 1.0) [+X direction]
            # 3. Transit to Gate 2 entrance standoff (3.25, 0.0, 1.0)
            # 4. Traverse Gate 2 orthogonally from (3.25, 0.0, 1.0) to (1.75, 0.0, 1.0) [-X direction]
            # 5. Transit to Gate 3 entrance standoff (1.75, 1.3, 1.0)
            # 6. Traverse Gate 3 orthogonally from (1.75, 1.3, 1.0) to (3.25, 1.3, 1.0) [+X direction]
            segments = [
                ((0.0, 0.0, 1.0, 0.0), (1.75, -1.3, 1.0, 0.0)),         # transit to Gate 1 standoff
                ((1.75, -1.3, 1.0, 0.0), (3.25, -1.3, 1.0, 0.0)),       # Gate 1 traversal (+X)
                ((3.25, -1.3, 1.0, math.pi), (3.25, 0.0, 1.0, math.pi)),# transit to Gate 2 standoff
                ((3.25, 0.0, 1.0, math.pi), (1.75, 0.0, 1.0, math.pi)), # Gate 2 traversal (-X)
                ((1.75, 0.0, 1.0, 0.0), (1.75, 1.3, 1.0, 0.0)),         # transit to Gate 3 standoff
                ((1.75, 1.3, 1.0, 0.0), (3.25, 1.3, 1.0, 0.0)),         # Gate 3 traversal (+X)
            ]

            traversed_gates = []
            for (p_start, p_end) in segments:
                steps = 50
                for s in range(steps + 1):
                    alpha = s / float(steps)
                    x = p_start[0] + alpha * (p_end[0] - p_start[0])
                    y = p_start[1] + alpha * (p_end[1] - p_start[1])
                    z = p_start[2] + alpha * (p_end[2] - p_start[2])
                    yaw = p_start[3] + alpha * (p_end[3] - p_start[3])

                    collided, msg = sim_web.check_collision(x, y, z, yaw, self.goals)
                    self.assertFalse(collided, f"Run {run} collided: {msg} at ({x:.3f}, {y:.3f}, {z:.3f})")

                    # Check aperture crossing at X = 2.5
                    if abs(x - 2.5) < 0.02:
                        for g in self.goals:
                            if math.hypot(y - g["y"], z - g["z"]) < 0.25:
                                dir_str = "+X" if (p_end[0] > p_start[0]) else "-X"
                                if not traversed_gates or traversed_gates[-1][0] != g["shape"]:
                                    traversed_gates.append((g["shape"], dir_str))

            self.assertEqual(len(traversed_gates), 3, f"Run {run} traversed count != 3")
            self.assertEqual(traversed_gates[0], (1, "+X"), f"Run {run} Gate 1 not +X")
            self.assertEqual(traversed_gates[1], (2, "-X"), f"Run {run} Gate 2 not -X")
            self.assertEqual(traversed_gates[2], (3, "+X"), f"Run {run} Gate 3 not +X")

    def test_continuous_run_after_run_chaining(self):
        """Verify back-to-back mission chaining where the drone finishes a mission and continues next without resetting."""
        # Mission A: 1 -> 2 -> 3 (ends at X=3.25, Y=1.3)
        # Mission B: 3 -> 2 -> 1 (starts at X=3.25, Y=1.3, ends at X=1.75, Y=-1.3)
        # Mission C: 1 -> 2 -> 3 (starts at X=1.75, Y=-1.3, ends at X=3.25, Y=1.3)
        chained_legs = [
            # Mission A
            ((0.0, 0.0, 1.0, 0.0), (1.75, -1.3, 1.0, 0.0)),
            ((1.75, -1.3, 1.0, 0.0), (3.25, -1.3, 1.0, 0.0)),
            ((3.25, -1.3, 1.0, math.pi), (3.25, 0.0, 1.0, math.pi)),
            ((3.25, 0.0, 1.0, math.pi), (1.75, 0.0, 1.0, math.pi)),
            ((1.75, 0.0, 1.0, 0.0), (1.75, 1.3, 1.0, 0.0)),
            ((1.75, 1.3, 1.0, 0.0), (3.25, 1.3, 1.0, 0.0)),
            # Mission B (reverse)
            ((3.25, 1.3, 1.0, math.pi), (1.75, 1.3, 1.0, math.pi)),
            ((1.75, 1.3, 1.0, 0.0), (1.75, 0.0, 1.0, 0.0)),
            ((1.75, 0.0, 1.0, 0.0), (3.25, 0.0, 1.0, 0.0)),
            ((3.25, 0.0, 1.0, math.pi), (3.25, -1.3, 1.0, math.pi)),
            ((3.25, -1.3, 1.0, math.pi), (1.75, -1.3, 1.0, math.pi)),
            # Mission C (forward again)
            ((1.75, -1.3, 1.0, 0.0), (3.25, -1.3, 1.0, 0.0)),
            ((3.25, -1.3, 1.0, math.pi), (3.25, 0.0, 1.0, math.pi)),
            ((3.25, 0.0, 1.0, math.pi), (1.75, 0.0, 1.0, math.pi)),
            ((1.75, 0.0, 1.0, 0.0), (1.75, 1.3, 1.0, 0.0)),
            ((1.75, 1.3, 1.0, 0.0), (3.25, 1.3, 1.0, 0.0)),
        ]

        for (p_start, p_end) in chained_legs:
            steps = 40
            for s in range(steps + 1):
                alpha = s / float(steps)
                x = p_start[0] + alpha * (p_end[0] - p_start[0])
                y = p_start[1] + alpha * (p_end[1] - p_start[1])
                z = p_start[2] + alpha * (p_end[2] - p_start[2])
                yaw = p_start[3] + alpha * (p_end[3] - p_start[3])

                collided, msg = sim_web.check_collision(x, y, z, yaw, self.goals)
                self.assertFalse(collided, f"Chained mission collided: {msg} at ({x:.3f}, {y:.3f}, {z:.3f})")


class TestResetSimulatorState(unittest.TestCase):
    """Verify simulator reset restores physics, metrics, collision status, and tag counters."""

    def test_reset_simulator_state_clears_all_state(self):
        sim_web.follower.true_x = 2.4
        sim_web.follower.true_y = -0.7
        sim_web.follower.true_z = 1.1
        sim_web.follower.total_dist = 8.5
        sim_web.follower.tag_corrections = 12
        sim_web.collision_state["collision"] = True
        sim_web.collision_state["object"] = "Clipped Gate 3"
        sim_web.mission_status_text = "CRASH: Clipped Gate 3"

        sim_web.reset_simulator_state()

        state = sim_web.follower.get_state()
        self.assertEqual(state["drone"]["x"], 0.0)
        self.assertEqual(state["drone"]["y"], 0.0)
        self.assertEqual(state["drone"]["z"], 0.0)
        self.assertEqual(state["metrics"]["distance"], 0.0)
        self.assertEqual(state["metrics"]["tag_corrections"], 0)
        self.assertFalse(sim_web.collision_state["collision"])
        self.assertEqual(sim_web.collision_state["object"], "")
        self.assertEqual(sim_web.mission_status_text, "STANDBY (Ready)")

    def test_index_html_uses_pure_gate_colors_for_vision_segmentation(self):
        index_path = os.path.join(sim_dir, "index.html")
        with open(index_path, "r", encoding="utf-8") as f:
            html = f.read()
        self.assertIn("0x0000ff", html)
        self.assertIn("0xff0000", html)
        self.assertIn("0x00ff00", html)

    def test_crash_banner_and_reset_action_in_index_html(self):
        index_path = os.path.join(sim_dir, "index.html")
        with open(index_path, "r", encoding="utf-8") as f:
            html = f.read()
        self.assertIn('id="crash-banner"', html)
        self.assertIn("dismissCrashBanner", html)
        self.assertIn("startBtn.onclick = resetSim;", html)

    def test_step_fcu_collision_does_not_deadlock_and_recovers_on_reset(self):
        orig_enabled = sim_web.crash_log_enabled
        sim_web.crash_log_enabled = False
        try:
            sim_web.reset_simulator_state()
            g3 = sim_web.vision_goals[2]
            sim_web.follower.true_x = float(g3["x"])
            sim_web.follower.true_y = float(g3["y"]) + 0.17678
            sim_web.follower.true_z = float(g3["z"])

            cmd = sim_web.step_fcu(dt=0.02)
            self.assertTrue(cmd.est)
            self.assertFalse(cmd.en)
            self.assertTrue(sim_web.collision_state["collision"])
            self.assertIn("Gate 3", sim_web.collision_state["object"])
            self.assertIn("CRASH:", sim_web.mission_status_text)
            self.assertGreaterEqual(len(sim_web.flight_history), 1)

            sim_web.reset_simulator_state()
            self.assertFalse(sim_web.collision_state["collision"])
            self.assertEqual(sim_web.collision_state["object"], "")
            self.assertEqual(sim_web.mission_status_text, "STANDBY (Ready)")
            self.assertEqual(len(sim_web.flight_history), 0)
        finally:
            sim_web.crash_log_enabled = orig_enabled

    def test_crash_report_json_written_when_enabled(self):
        import tempfile, json
        orig_dir = sim_web.SIM_LOG_DIR
        orig_latest = sim_web.LATEST_CRASH_LOG_PATH
        orig_enabled = sim_web.crash_log_enabled
        try:
            with tempfile.TemporaryDirectory() as tmpdir:
                sim_web.SIM_LOG_DIR = tmpdir
                sim_web.LATEST_CRASH_LOG_PATH = os.path.join(tmpdir, "latest_crash.json")
                sim_web.crash_log_enabled = True
                sim_web.reset_simulator_state()
                g1 = sim_web.vision_goals[0]
                sim_web.follower.true_x = float(g1["x"])
                sim_web.follower.true_y = float(g1["y"]) + 0.22
                sim_web.follower.true_z = float(g1["z"])
                sim_web.step_fcu(dt=0.02)
                self.assertTrue(os.path.exists(sim_web.LATEST_CRASH_LOG_PATH))
                with open(sim_web.LATEST_CRASH_LOG_PATH, "r", encoding="utf-8") as f:
                    data = json.load(f)
                self.assertIn("Gate 1", data["collision"]["object"])
                self.assertGreaterEqual(len(data["history"]), 1)
                sim_web.reset_simulator_state()
        finally:
            sim_web.SIM_LOG_DIR = orig_dir
            sim_web.LATEST_CRASH_LOG_PATH = orig_latest
            sim_web.crash_log_enabled = orig_enabled

    def test_net_enclosure_and_inward_wall_tags_configured(self):
        index_path = os.path.join(sim_dir, "index.html")
        with open(index_path, "r", encoding="utf-8") as f:
            html = f.read()
        self.assertIn("const NET_SIZE = 1.83;", html)
        self.assertIn("id=\"lyr-net\"", html)
        self.assertIn("netGroup.visible = false;", html)
        self.assertNotIn("baseMesh", html)

        tags = sim_web.load_net_wall_tags()
        self.assertEqual(len(tags), 4)
        cx, cy = 0.785, 0.0
        for t in tags:
            # Tag center must lie inside [-0.13, 1.70] x [-0.915, 0.915] x [0, 1.83]
            self.assertGreaterEqual(t["x"], -0.13)
            self.assertLessEqual(t["x"], 1.70)
            self.assertGreaterEqual(t["y"], -0.915)
            self.assertLessEqual(t["y"], 0.915)
            self.assertGreater(t["z"], 0.0)
            self.assertLess(t["z"], 1.83)
            # Front face normal (-cos(yaw), -sin(yaw)) must point inward toward cage center
            nx, ny = -math.cos(t["yaw"]), -math.sin(t["yaw"])
            to_center_x, to_center_y = cx - t["x"], cy - t["y"]
            self.assertGreater(nx * to_center_x + ny * to_center_y, 0.5)


class TestSpectatorMode(unittest.TestCase):
    def test_websocket_reports_autopilot_connected_with_telemetry_only(self):
        if sim_web.websockets is None or sim_web.serve is None:
            self.skipTest("websockets package not installed")
        import asyncio
        import json
        from unittest.mock import patch

        async def check():
            async with sim_web.serve(sim_web.handler, "127.0.0.1", 0) as server:
                port = server.sockets[0].getsockname()[1]
                async with sim_web.websockets.connect(f"ws://127.0.0.1:{port}/") as ws:
                    state = json.loads(await asyncio.wait_for(ws.recv(), timeout=2))
                    self.assertTrue(state["autopilot_connected"])

        with patch.multiple(sim_web, latest_ui_status=None, last_cmd_time=0.0,
                            last_cpp_autopilot_time=sim_web.time.time()):
            asyncio.run(check())

    """Verify read-only spectator route, WebSocket state broadcasting, and mutation isolation."""

    def test_spectator_path_classification_and_http_serve(self):
        import asyncio
        self.assertTrue(sim_web.is_spectator_path("/spectator"))
        self.assertTrue(sim_web.is_spectator_path("/spectator/"))
        self.assertTrue(sim_web.is_spectator_path("/spectator.html"))
        self.assertTrue(sim_web.is_spectator_path("/ws/spectator"))
        self.assertFalse(sim_web.is_spectator_path("/"))
        self.assertFalse(sim_web.is_spectator_path("/index.html"))

        async def _check():
            resp = await sim_web.process_request("/spectator", {})
            self.assertIsNotNone(resp)
            status, headers, body = resp
            self.assertEqual(int(status), 200)
            html = body.decode("utf-8")
            self.assertIn("IS_SPECTATOR", html)
            self.assertIn("syncSpectatorFromState", html)
            self.assertIn("READ-ONLY SPECTATOR", html)

        asyncio.run(_check())

    def test_spectator_messages_cannot_mutate_sim_state(self):
        orig_goals = list(sim_web.vision_goals)
        orig_tags = list(sim_web.vision_tags)
        orig_enabled = sim_web.vision_enabled
        orig_cfg = dict(sim_web.mission_config)
        orig_noise = sim_web.follower.noise_enabled
        try:
            self.assertFalse(sim_web.apply_operator_message({"type": "toggle", "enabled": False}, is_spectator=True))
            self.assertFalse(sim_web.apply_operator_message({"type": "follower_config", "noise_enabled": False}, is_spectator=True))
            self.assertFalse(sim_web.apply_operator_message({"type": "update_goals", "goals": []}, is_spectator=True))
            self.assertFalse(sim_web.apply_operator_message({"type": "update_tags", "tags": []}, is_spectator=True))
            self.assertFalse(sim_web.apply_operator_message({"type": "mission_config", "preset": "yawed"}, is_spectator=True))
            self.assertEqual(sim_web.vision_enabled, orig_enabled)
            self.assertEqual(sim_web.follower.noise_enabled, orig_noise)
            self.assertEqual(sim_web.vision_goals, orig_goals)
            self.assertEqual(sim_web.vision_tags, orig_tags)
            self.assertEqual(sim_web.mission_config, orig_cfg)
        finally:
            sim_web.vision_goals = orig_goals
            sim_web.vision_tags = orig_tags
            sim_web.vision_enabled = orig_enabled
            sim_web.mission_config.update(orig_cfg)
            sim_web.follower.noise_enabled = orig_noise

    def test_live_spectator_websocket_receives_configs_and_blocks_edits(self):
        if sim_web.websockets is None or sim_web.serve is None:
            self.skipTest("websockets package not installed")
        import asyncio
        import json

        orig_goals = list(sim_web.vision_goals)
        orig_cfg = dict(sim_web.mission_config)
        orig_noise = sim_web.follower.noise_enabled

        async def _check():
            async with sim_web.serve(sim_web.handler, "127.0.0.1", 0, process_request=sim_web.process_request) as server:
                port = server.sockets[0].getsockname()[1]
                async with sim_web.websockets.connect(f"ws://127.0.0.1:{port}/ws/spectator") as spec_ws:
                    state0 = json.loads(await spec_ws.recv())
                    self.assertTrue(state0["read_only"])
                    self.assertIn("config", state0)
                    self.assertIn("goals", state0)
                    self.assertIn("tags", state0)
                    self.assertIn("mission_config", state0)

                    # Attempt unauthorized edits over spectator socket
                    await spec_ws.send(json.dumps({"type": "follower_config", "noise_enabled": False}))
                    await spec_ws.send(json.dumps({"type": "mission_config", "preset": "corridor", "sequence": [3, 2, 1], "end_action": 0}))
                    await spec_ws.send(json.dumps({"type": "reset_sim"}))
                    await asyncio.sleep(0.12)
                    self.assertEqual(sim_web.follower.noise_enabled, orig_noise)
                    self.assertEqual(sim_web.mission_config["preset"], orig_cfg["preset"])

                    # Controller connection mutates config and spectator receives it
                    async with sim_web.websockets.connect(f"ws://127.0.0.1:{port}/") as op_ws:
                        await op_ws.send(json.dumps({"type": "follower_config", "noise_enabled": False}))
                        await op_ws.send(json.dumps({"type": "mission_config", "preset": "yawed", "sequence": [1, 3, 2], "end_action": 0}))
                        await asyncio.sleep(0.12)

                    # Drain latest state on spectator
                    latest = None
                    for _ in range(5):
                        latest = json.loads(await spec_ws.recv())
                    self.assertFalse(latest["config"]["noise_enabled"])
                    self.assertEqual(latest["mission_config"]["preset"], "yawed")
                    self.assertEqual(latest["mission_config"]["sequence"], [1, 3, 2])
                    self.assertEqual(latest["mission_config"]["end_action"], 0)

        try:
            asyncio.run(_check())
        finally:
            sim_web.vision_goals = orig_goals
            sim_web.mission_config.update(orig_cfg)
            sim_web.follower.noise_enabled = orig_noise


if __name__ == '__main__':
    unittest.main()
