import collections
import ctypes
import socket
import threading
import time
import json
import math
import os
import random
import asyncio
import sys
import glob
import base64
import subprocess
import atexit
import signal
import struct

try:
    import websockets
    from websockets.server import serve
except ImportError:
    for root, dirs, _ in os.walk(os.path.expanduser("~/.cache/uv")):
        if any(d.startswith("websockets-") for d in dirs):
            if "websockets" in dirs:
                sys.path.insert(0, root)
                break
    try:
        import websockets
        from websockets.server import serve
    except ImportError:
        websockets = None
        serve = None

from http import HTTPStatus
import urllib.parse

# ---------------------------------------------------------------------------
# C-Compatible Data Contracts
# ---------------------------------------------------------------------------
class Pose(ctypes.Structure):
    _pack_ = 1
    _fields_ = [("x", ctypes.c_double), ("y", ctypes.c_double), ("z", ctypes.c_double), 
                ("roll", ctypes.c_double), ("pitch", ctypes.c_double), ("yaw", ctypes.c_double), 
                ("timestamp", ctypes.c_double), ("confidence", ctypes.c_double)]

class FlightCommand(ctypes.Structure):
    _pack_ = 1
    _fields_ = [("tx", ctypes.c_double), ("ty", ctypes.c_double), ("tz", ctypes.c_double), 
                ("tyaw", ctypes.c_double), ("en", ctypes.c_bool), ("est", ctypes.c_bool)]

class Telemetry(ctypes.Structure):
    _pack_ = 1
    _fields_ = [("p", Pose), ("bat", ctypes.c_int), ("err", ctypes.c_bool)]

class Vec3f(ctypes.Structure):
    _pack_ = 1
    _fields_ = [("x", ctypes.c_float), ("y", ctypes.c_float), ("z", ctypes.c_float)]

class Quatf(ctypes.Structure):
    _pack_ = 1
    _fields_ = [("w", ctypes.c_float), ("x", ctypes.c_float), ("y", ctypes.c_float), ("z", ctypes.c_float)]

class Point2f(ctypes.Structure):
    _pack_ = 1
    _fields_ = [("u", ctypes.c_float), ("v", ctypes.c_float)]

    @property
    def x(self): return self.u
    @x.setter
    def x(self, val): self.u = float(val)

    @property
    def y(self): return self.v
    @y.setter
    def y(self, val): self.v = float(val)

class TagMeasurement(ctypes.Structure):
    _pack_ = 1
    _fields_ = [
        ("tag_id", ctypes.c_uint16),
        ("is_valid", ctypes.c_uint8),
        ("camera_pos_world", Vec3f),
        ("camera_att_world", Quatf),
        ("confidence", ctypes.c_float),
    ]

class PoseHypothesis(ctypes.Structure):
    _pack_ = 1
    _fields_ = [
        ("position_cam", Vec3f),
        ("orientation_cam", Quatf),
        ("confidence", ctypes.c_float),
    ]

class GoalMeasurement(ctypes.Structure):
    _pack_ = 1
    _fields_ = [
        ("shape_type", ctypes.c_uint8),
        ("is_detected", ctypes.c_uint8),
        ("centroid", Point2f),
        ("contour_area", ctypes.c_float),
        ("num_hypotheses", ctypes.c_uint8),
        ("hypotheses", PoseHypothesis * 4),
    ]

class VisionPacket(ctypes.Structure):
    _pack_ = 1
    _fields_ = [
        ("msg_type", ctypes.c_uint8),
        ("sequence_id", ctypes.c_uint32),
        ("timestamp_ns", ctypes.c_uint64),
        ("error_state", ctypes.c_uint32),
        ("num_tags_detected", ctypes.c_uint8),
        ("tags", TagMeasurement * 4),
        ("num_goals_reported", ctypes.c_uint8),
        ("goals", GoalMeasurement * 3),
    ]

class UICommandPacket(ctypes.Structure):
    _pack_ = 1
    _fields_ = [
        ("msg_type", ctypes.c_uint8),
        ("command_id", ctypes.c_uint32),
        ("timestamp_ns", ctypes.c_uint64),
        ("command", ctypes.c_uint8),
        ("sequence_length", ctypes.c_uint8),
        ("goal_sequence", ctypes.c_uint8 * 16),
        ("end_action", ctypes.c_uint8),
        ("hover_timeout_s", ctypes.c_float),
        ("use_tube_constraint", ctypes.c_uint8),
        ("tube_rail_y", ctypes.c_float),
        ("tube_rail_z", ctypes.c_float),
    ]

class GoalTrackTelemetry(ctypes.Structure):
    _pack_ = 1
    _fields_ = [
        ("shape_type", ctypes.c_uint8),
        ("state", ctypes.c_uint8),
        ("world_position", Vec3f),
        ("spatial_variance", ctypes.c_float),
    ]

class TelemetryPacket(ctypes.Structure):
    _pack_ = 1
    _fields_ = [
        ("msg_type", ctypes.c_uint8),
        ("sequence_id", ctypes.c_uint32),
        ("timestamp_ns", ctypes.c_uint64),
        ("drone_pos_ned", Vec3f),
        ("drone_vel_ned", Vec3f),
        ("drone_att_ned", Quatf),
        ("target_pos_ned", Vec3f),
        ("target_vel_ned", Vec3f),
        ("goals", GoalTrackTelemetry * 3),
        ("num_tags_in_view", ctypes.c_uint8),
        ("tag_ids_in_view", ctypes.c_uint16 * 4),
        ("optical_flow_quality", ctypes.c_float),
        ("ekf_pos_variance", ctypes.c_float),
        ("cpu_temperature_c", ctypes.c_float),
    ]

class UIStatusPacket(ctypes.Structure):
    _pack_ = 1
    _fields_ = [
        ("msg_type", ctypes.c_uint8),
        ("sequence_id", ctypes.c_uint32),
        ("timestamp_ns", ctypes.c_uint64),
        ("flight_state", ctypes.c_uint8),
        ("is_armed", ctypes.c_uint8),
        ("estop_active", ctypes.c_uint8),
        ("active_sequence_len", ctypes.c_uint8),
        ("current_seq_index", ctypes.c_uint8),
        ("current_target_shape", ctypes.c_uint8),
        ("configured_end_action", ctypes.c_uint8),
        ("battery_voltage", ctypes.c_float),
        ("battery_remaining", ctypes.c_float),
        ("active_error_flags", ctypes.c_uint32),
        ("last_acked_cmd_id", ctypes.c_uint32),
        ("cmd_ack_result", ctypes.c_uint8),
    ]

# ---------------------------------------------------------------------------
# MAVLink v2 Protocol Encoder & Checksum Helpers
# ---------------------------------------------------------------------------
MAVLINK_STX_V2 = 0xFD
MAVLINK_MSG_ID_HEARTBEAT = 0
MAVLINK_CRC_EXTRA_HEARTBEAT = 50
MAVLINK_MSG_ID_ATTITUDE = 30
MAVLINK_CRC_EXTRA_ATTITUDE = 39
MAVLINK_MSG_ID_LOCAL_POSITION_NED = 32
MAVLINK_CRC_EXTRA_LOCAL_POSITION_NED = 185

def mavlink_crc_accumulate(data_byte, crc):
    tmp = data_byte ^ (crc & 0xFF)
    tmp = (tmp ^ (tmp << 4)) & 0xFF
    return ((crc >> 8) ^ (tmp << 8) ^ (tmp << 3) ^ (tmp >> 4)) & 0xFFFF

def mavlink_v2_encode(seq, sysid, compid, msgid, crc_extra, payload_bytes):
    p_len = len(payload_bytes)
    hdr = struct.pack("<BBBBBBB3B", MAVLINK_STX_V2, p_len, 0, 0, seq & 0xFF, sysid, compid,
                      msgid & 0xFF, (msgid >> 8) & 0xFF, (msgid >> 16) & 0xFF)
    crc = 0xFFFF
    for b in hdr[1:]:
        crc = mavlink_crc_accumulate(b, crc)
    for b in payload_bytes:
        crc = mavlink_crc_accumulate(b, crc)
    crc = mavlink_crc_accumulate(crc_extra, crc)
    return hdr + payload_bytes + struct.pack("<H", crc)

# ---------------------------------------------------------------------------
# Kinematic Follower with Configurable Imputed Noise
# ---------------------------------------------------------------------------
class FollowerSimulator:
    def __init__(self):
        self.lock = threading.Lock()
        self.tau_xy = 0.15
        self.tau_z = 0.20
        self.tau_yaw = 0.10
        self.max_velocity_xy = 2.5
        self.max_velocity_z = 1.5
        self.max_acceleration = 8.0
        self.max_yaw_rate = 2.0

        self.noise_enabled = True
        self.pos_noise_std_xy = 0.03
        self.pos_noise_std_z = 0.015
        self.yaw_noise_std = 0.02

        self.drift_vel_x = 0.0
        self.drift_vel_y = 0.0
        self.drift_vel_z = 0.0

        self.true_x = 0.0
        self.true_y = 0.0
        self.true_z = 0.0 # Start at launchpad ground level
        self.true_yaw = 0.0
        self.vx = 0.0
        self.vy = 0.0
        self.vz = 0.0

        self.feedback_x = 0.0
        self.feedback_y = 0.0
        self.feedback_z = 0.0
        self.feedback_yaw = 0.0
        self.est_bias_x = 0.0
        self.est_bias_y = 0.0
        self.est_bias_z = 0.0
        self.est_bias_yaw = 0.0

        self.total_samples = 0
        self.sum_sq_err = 0.0
        self.max_error = 0.0
        self.current_error = 0.0
        self.total_dist = 0.0
        self.tag_corrections = 0
        self.last_target = {"x": 0.0, "y": 0.0, "z": 0.0, "yaw": 0.0}

    def reset_state(self):
        with self.lock:
            self.true_x = 0.0
            self.true_y = 0.0
            self.true_z = 0.0
            self.true_yaw = 0.0
            self.feedback_x = 0.0
            self.feedback_y = 0.0
            self.feedback_z = 0.0
            self.feedback_yaw = 0.0
            self.est_bias_x = 0.0
            self.est_bias_y = 0.0
            self.est_bias_z = 0.0
            self.est_bias_yaw = 0.0
            self.vx = 0.0
            self.vy = 0.0
            self.vz = 0.0
            self.total_samples = 0
            self.sum_sq_err = 0.0
            self.max_error = 0.0
            self.current_error = 0.0
            self.total_dist = 0.0
            self.tag_corrections = 0
            self.last_target = {"x": 0.0, "y": 0.0, "z": 0.0, "yaw": 0.0}

    def correct_drift(self, x, y, z, yaw, confidence=0.95):
        with self.lock:
            k = min(0.95, max(0.20, confidence))
            self.est_bias_x += k * ((x - self.true_x) - self.est_bias_x)
            self.est_bias_y += k * ((y - self.true_y) - self.est_bias_y)
            self.est_bias_z += k * ((z - self.true_z) - self.est_bias_z)
            self.feedback_x += k * (x - self.feedback_x)
            self.feedback_y += k * (y - self.feedback_y)
            self.feedback_z += k * (z - self.feedback_z)
            dyaw = yaw - self.feedback_yaw
            while dyaw > math.pi: dyaw -= 2 * math.pi
            while dyaw < -math.pi: dyaw += 2 * math.pi
            self.feedback_yaw += k * dyaw
            self.est_bias_yaw += k * (-self.est_bias_yaw)
            self.tag_corrections += 1

    def step(self, cmd, dt):
        with self.lock:
            if cmd and cmd.est:
                self.vx = 0.0
                self.vy = 0.0
                self.vz -= 9.81 * dt # Integrate gravitational acceleration
                self.true_z = max(0.0, self.true_z + self.vz * dt)
                if self.true_z <= 0.0:
                    self.vz = 0.0
                self._apply_noise()
                return

            if not cmd or not cmd.en:
                self.vx = 0.0
                self.vy = 0.0
                self.vz = 0.0
                if self.true_z > 0.0:
                    self.true_z = max(0.0, self.true_z - 2.0 * dt)
                self._apply_noise()
                return

            self.last_target = {"x": cmd.tx, "y": cmd.ty, "z": cmd.tz, "yaw": cmd.tyaw}

            # Close inner loop on estimated (feedback) state when noise is enabled so sensor/EKF
            # noise produces realistic trajectory perturbations rather than ruler-straight flight.
            ctrl_x = self.feedback_x if self.noise_enabled else self.true_x
            ctrl_y = self.feedback_y if self.noise_enabled else self.true_y
            ctrl_z = self.feedback_z if self.noise_enabled else self.true_z
            ctrl_yaw = self.feedback_yaw if self.noise_enabled else self.true_yaw

            des_vx = (cmd.tx - ctrl_x) / max(0.01, self.tau_xy)
            des_vy = (cmd.ty - ctrl_y) / max(0.01, self.tau_xy)
            des_vz = (cmd.tz - ctrl_z) / max(0.01, self.tau_z)

            h_speed = math.sqrt(des_vx*des_vx + des_vy*des_vy)
            if h_speed > self.max_velocity_xy and h_speed > 1e-6:
                scale = self.max_velocity_xy / h_speed
                des_vx *= scale
                des_vy *= scale
            des_vz = max(-self.max_velocity_z, min(self.max_velocity_z, des_vz))

            # 3D vector acceleration magnitude clamping
            max_dv = self.max_acceleration * dt
            dvx = des_vx - self.vx
            dvy = des_vy - self.vy
            dvz = des_vz - self.vz
            dv_mag = math.sqrt(dvx * dvx + dvy * dvy + dvz * dvz)
            if dv_mag > max_dv and dv_mag > 1e-9:
                scale = max_dv / dv_mag
                dvx *= scale
                dvy *= scale
                dvz *= scale
            self.vx += dvx
            self.vy += dvy
            self.vz += dvz

            dx = (self.vx + self.drift_vel_x) * dt
            dy = (self.vy + self.drift_vel_y) * dt
            dz = (self.vz + self.drift_vel_z) * dt
            self.true_x += dx
            self.true_y += dy
            self.true_z = max(0.0, self.true_z + dz)
            self.total_dist += math.sqrt(dx*dx + dy*dy + dz*dz)

            dyaw = cmd.tyaw - ctrl_yaw
            while dyaw > math.pi: dyaw -= 2 * math.pi
            while dyaw < -math.pi: dyaw += 2 * math.pi

            yaw_rate = max(-self.max_yaw_rate, min(self.max_yaw_rate, dyaw / max(0.01, self.tau_yaw)))
            self.true_yaw += yaw_rate * dt
            while self.true_yaw > math.pi: self.true_yaw -= 2 * math.pi
            while self.true_yaw < -math.pi: self.true_yaw += 2 * math.pi

            self._apply_noise(dt)

            err_x = cmd.tx - self.true_x
            err_y = cmd.ty - self.true_y
            err_z = cmd.tz - self.true_z
            self.current_error = math.sqrt(err_x*err_x + err_y*err_y + err_z*err_z)
            if self.current_error > self.max_error:
                self.max_error = self.current_error
            self.sum_sq_err += self.current_error * self.current_error
            self.total_samples += 1

    def _apply_noise(self, dt=0.02):
        if self.noise_enabled:
            tau_corr = 0.45
            decay = math.exp(-dt / tau_corr)
            diff_scale = math.sqrt(max(0.0, 1.0 - decay * decay))
            self.est_bias_x = self.est_bias_x * decay + random.gauss(0, self.pos_noise_std_xy * 0.25 * diff_scale)
            self.est_bias_y = self.est_bias_y * decay + random.gauss(0, self.pos_noise_std_xy * 0.25 * diff_scale)
            self.est_bias_z = self.est_bias_z * decay + random.gauss(0, self.pos_noise_std_z * 0.25 * diff_scale)
            self.est_bias_yaw = self.est_bias_yaw * decay + random.gauss(0, self.yaw_noise_std * 0.25 * diff_scale)
            nx = self.est_bias_x + random.gauss(0, self.pos_noise_std_xy * 0.75)
            ny = self.est_bias_y + random.gauss(0, self.pos_noise_std_xy * 0.75)
            nz = self.est_bias_z + random.gauss(0, self.pos_noise_std_z * 0.75)
            nyaw = self.est_bias_yaw + random.gauss(0, self.yaw_noise_std * 0.75)
        else:
            self.est_bias_x = 0.0
            self.est_bias_y = 0.0
            self.est_bias_z = 0.0
            self.est_bias_yaw = 0.0
            nx = 0.0
            ny = 0.0
            nz = 0.0
            nyaw = 0.0

        self.feedback_x = self.true_x + nx
        self.feedback_y = self.true_y + ny
        self.feedback_z = max(0.0, self.true_z + nz)
        self.feedback_yaw = self.true_yaw + nyaw

    def get_state(self):
        with self.lock:
            rmse = math.sqrt(self.sum_sq_err / max(1, self.total_samples))
            c_yaw = math.cos(self.true_yaw)
            s_yaw = math.sin(self.true_yaw)
            v_fwd = self.vx * c_yaw + self.vy * s_yaw
            v_right = self.vx * s_yaw - self.vy * c_yaw
            return {
                "drone": {
                    "x": self.true_x, "y": self.true_y, "z": self.true_z,
                    "yaw": self.true_yaw,
                    "pitch": max(-0.35, min(0.35, v_fwd / 9.81)),
                    "roll": max(-0.35, min(0.35, v_right / 9.81))
                },
                "feedback": {
                    "x": self.feedback_x, "y": self.feedback_y, "z": self.feedback_z,
                    "yaw": self.feedback_yaw
                },
                "command": self.last_target,
                "metrics": {
                    "current_error": round(self.current_error, 4),
                    "rmse": round(rmse, 4),
                    "max_error": round(self.max_error, 4),
                    "distance": round(self.total_dist, 2),
                    "tag_corrections": self.tag_corrections
                },
                "config": {
                    "noise_enabled": self.noise_enabled,
                    "pos_noise_std": self.pos_noise_std_xy,
                    "yaw_noise_std": self.yaw_noise_std,
                    "drift_x": self.drift_vel_x,
                    "drift_y": self.drift_vel_y,
                    "tau": self.tau_xy
                }
            }

follower = FollowerSimulator()
state_lock = threading.RLock()
vision_goals = [
    {"id": 1, "shape": 1, "x": 0.77, "y": -0.60, "z": 0.95, "yaw": 0.0},
    {"id": 2, "shape": 2, "x": 0.77, "y":  0.00, "z": 0.95, "yaw": 0.0},
    {"id": 3, "shape": 3, "x": 0.77, "y":  0.60, "z": 0.95, "yaw": 0.0}
]

TAGS_JSON_PATH = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "config", "surveyed_tags.json")

def load_default_surveyed_tags():
    tags = []
    if os.path.exists(TAGS_JSON_PATH):
        try:
            with open(TAGS_JSON_PATH, "r") as f:
                data = json.load(f)
            for t in data.get("tags", []):
                pos = t.get("position_ned", [0.0, 0.0, 0.0])
                rpy = t.get("attitude_rpy_deg", [0.0, 0.0, 0.0])
                tags.append({
                    "id": int(t["id"]),
                    "label": str(t.get("label", f"Tag {t['id']}")),
                    "x": float(pos[0]),
                    "y": float(pos[1]),
                    "z": float(pos[2]),
                    "yaw": math.radians(float(rpy[2])),
                    "pitch": math.radians(float(rpy[1])),
                    "roll": math.radians(float(rpy[0])),
                    "size": float(t.get("size_m", 0.16)),
                    "confidence": 0.95
                })
        except Exception as e:
            print(f"Error loading {TAGS_JSON_PATH}: {e}")
    if not tags:
        tags = [
            {"id": 1, "label": "Infield Navigation Anchor", "x": 1.0, "y": -0.8, "z": 0.4, "yaw": 0.0, "pitch": 0.0, "roll": 0.0, "size": 0.16, "confidence": 0.95},
            {"id": 2, "label": "West Perimeter Landmark", "x": 2.2, "y": -2.2, "z": 0.8, "yaw": math.radians(30.0), "pitch": 0.0, "roll": 0.0, "size": 0.16, "confidence": 0.95},
            {"id": 3, "label": "Far Outfield Landmark", "x": 4.2, "y": -0.5, "z": 1.0, "yaw": math.radians(180.0), "pitch": 0.0, "roll": 0.0, "size": 0.16, "confidence": 0.95},
            {"id": 4, "label": "East Perimeter Landmark", "x": 1.8, "y": 2.2, "z": 0.6, "yaw": math.radians(-30.0), "pitch": 0.0, "roll": 0.0, "size": 0.20, "confidence": 0.95}
        ]
    return tags

def load_net_wall_tags():
    """Return 4 surveyed AprilTags mounted flat on the interior walls of the 1.83m (6x6x6ft) net box."""
    return [
        {"id": 1, "label": "Front Net Wall (+X)", "x":  1.69,  "y": -0.35,  "z": 0.85, "yaw":  0.0,    "pitch": 0.0, "roll": 0.0, "size": 0.16, "confidence": 0.95},
        {"id": 2, "label": "Right Net Wall (-Y)", "x":  0.785, "y": -0.905, "z": 0.95, "yaw": -1.5708, "pitch": 0.0, "roll": 0.0, "size": 0.16, "confidence": 0.95},
        {"id": 3, "label": "Back Net Wall (-X)",  "x": -0.12,  "y":  0.35,  "z": 0.95, "yaw":  3.1416, "pitch": 0.0, "roll": 0.0, "size": 0.16, "confidence": 0.95},
        {"id": 4, "label": "Left Net Wall (+Y)",  "x":  0.785, "y":  0.905, "z": 0.95, "yaw":  1.5708, "pitch": 0.0, "roll": 0.0, "size": 0.20, "confidence": 0.95},
    ]

vision_tags = load_net_wall_tags()
current_tag_detections = []
vision_enabled = True
global_detections = []

# ---------------------------------------------------------------------------
# Vision Perception & Collision Modeling
# ---------------------------------------------------------------------------
current_tag_detections = []
collision_state = {"collision": False, "object": "", "time": 0.0}
mission_status_text = "STANDBY (Ready)"
mission_config = {"preset": "slalom", "sequence": [1, 2, 3], "end_action": 1}
last_cmd_time = 0.0

def _is_tag_occluded(cam_x, cam_y, cam_z, tx, ty, tz, dist, goals):
    """Return True if the camera-to-tag ray is blocked by any gate hoop rim or pylon."""
    if not goals or dist < 1e-4:
        return False
    rx = (tx - cam_x) / dist
    ry = (ty - cam_y) / dist
    rz = (tz - cam_z) / dist

    for g in goals:
        if g.get("present", True) is False or g.get("enabled", True) is False:
            continue
        gx, gy, gz = float(g["x"]), float(g["y"]), float(g["z"])
        gyaw = float(g.get("yaw", 0.0))
        shape_type = int(g.get("shape", g.get("id", 1)))

        gnx, gny = math.cos(gyaw), math.sin(gyaw)
        denom = rx * gnx + ry * gny
        if abs(denom) > 1e-4:
            t_hit = ((gx - cam_x) * gnx + (gy - cam_y) * gny) / denom
            if 0.05 < t_hit < dist - 0.02:
                hx = cam_x + t_hit * rx
                hy = cam_y + t_hit * ry
                hz = cam_z + t_hit * rz
                u = -(hx - gx) * gny + (hy - gy) * gnx
                w = hz - gz
                if shape_type == 1:
                    d_2d = abs(math.hypot(u, w) - 0.22)
                    pylon_bot = -0.25
                elif shape_type == 2:
                    d_2d = min(
                        dist_to_segment_2d(u, w, -0.30311, -0.175, 0.30311, -0.175),
                        dist_to_segment_2d(u, w, -0.30311, -0.175, 0.0, 0.35),
                        dist_to_segment_2d(u, w, 0.30311, -0.175, 0.0, 0.35),
                    )
                    pylon_bot = -0.205
                else:
                    L = 0.17678
                    d_2d = min(
                        dist_to_segment_2d(u, w, -L, L, L, L),
                        dist_to_segment_2d(u, w, -L, -L, L, -L),
                        dist_to_segment_2d(u, w, -L, -L, -L, L),
                        dist_to_segment_2d(u, w, L, -L, L, L),
                    )
                    pylon_bot = -0.207
                if d_2d < 0.045:
                    return True
                if w < pylon_bot and hz >= 0.0 and abs(u) < 0.035:
                    return True
    return False

def evaluate_camera_tags(true_x, true_y, true_z, true_yaw, tags, true_pitch=0.0, true_roll=0.0, add_noise=True, goals=None):
    cy, sy = math.cos(true_yaw), math.sin(true_yaw)
    cp, sp = math.cos(true_pitch), math.sin(true_pitch)
    cr, sr = math.cos(true_roll), math.sin(true_roll)

    # 3D attitude matrix (order YZX: R = Ry(yaw) * Rz(-pitch) * Rx(roll))
    r00 = cy * cp
    r01 = cy * sp * cr + sy * sr
    r02 = -cy * sp * sr + sy * cr

    r10 = -sp
    r11 = cp * cr
    r12 = -cp * sr

    r20 = -sy * cp
    r21 = -sy * sp * cr + cy * sr
    r22 = sy * sp * sr + cy * cr

    # Camera origin in world coordinates (mount offset: 0.18m forward, 0.04m up):
    cam_x = true_x + r00 * 0.18 + r01 * 0.04
    cam_y = true_y - (r20 * 0.18 + r21 * 0.04)
    cam_z = true_z + r10 * 0.18 + r11 * 0.04

    # Camera basis vectors in world coordinates:
    fwd_x, fwd_y, fwd_z = r00, -r20, r10
    right_x, right_y, right_z = r02, -r22, r12
    down_x, down_y, down_z = -r01, r21, -r11

    # Match Three.js PerspectiveCamera(fov=70 deg vertical, aspect=320/240)
    f_cam = 120.0 / math.tan(math.radians(35.0))
    fx = f_cam
    fy = f_cam
    max_h_angle = math.atan2(160.0, f_cam)
    max_v_angle = math.radians(35.0)

    tag_detections = []

    for t in tags:
        tx, ty, tz = float(t["x"]), float(t["y"]), float(t["z"])
        tyaw = float(t.get("yaw", 0.0))
        tag_id = int(t.get("id", 1))

        dx = tx - cam_x
        dy = ty - cam_y
        dz = tz - cam_z
        dist = math.sqrt(dx*dx + dy*dy + dz*dz)

        # Range filter [0.15m, 6.00m]
        if dist < 0.15 or dist > 6.00:
            continue

        # Back-face culling: AprilTag face in Three.js points along (-cos(tyaw), -sin(tyaw), 0)
        # behind a dark backing box, so dot(front_normal, cam - tag) = +(dx*cos + dy*sin) > 0.
        front_dot = (dx * math.cos(tyaw) + dy * math.sin(tyaw)) / dist
        if front_dot <= 0.10:
            continue

        fwd = dx * fwd_x + dy * fwd_y + dz * fwd_z
        lat = dx * right_x + dy * right_y + dz * right_z
        vert_down = dx * down_x + dy * down_y + dz * down_z

        # Must be in front of camera
        if fwd <= 0.15:
            continue

        h_angle = math.atan2(lat, fwd)
        v_angle = math.atan2(vert_down, fwd)
        if abs(h_angle) > max_h_angle or abs(v_angle) > max_v_angle:
            continue

        if _is_tag_occluded(cam_x, cam_y, cam_z, tx, ty, tz, dist, goals):
            continue

        u = int(160.0 + fx * (lat / fwd))
        v = int(120.0 + fy * (vert_down / fwd))
        tag_size = float(t.get("size", 0.16))
        box_size = int(max(14, min(120, fx * tag_size / fwd)))

        noise_pos = (0.008 * (dist / 1.5)) if add_noise else 0.0
        noise_yaw = 0.015 if add_noise else 0.0
        meas_x = tx + (random.gauss(0, noise_pos) if add_noise else 0.0)
        meas_y = ty + (random.gauss(0, noise_pos) if add_noise else 0.0)
        meas_z = tz + (random.gauss(0, noise_pos * 0.5) if add_noise else 0.0)
        meas_yaw = tyaw + (random.gauss(0, noise_yaw) if add_noise else 0.0)
        meas_cam_x = true_x + (random.gauss(0, noise_pos) if add_noise else 0.0)
        meas_cam_y = true_y + (random.gauss(0, noise_pos) if add_noise else 0.0)
        meas_cam_z = true_z + (random.gauss(0, noise_pos * 0.5) if add_noise else 0.0)
        meas_cam_yaw = true_yaw + (random.gauss(0, noise_yaw) if add_noise else 0.0)
        conf = max(0.50, min(0.99, 1.0 - (dist / 6.00) * 0.35))

        tag_detections.append({
            "id": tag_id,
            "label": t.get("label", f"Tag {tag_id}"),
            "dist": round(dist, 2),
            "x": meas_x,
            "y": meas_y,
            "z": meas_z,
            "yaw": meas_yaw,
            "cam_x": meas_cam_x,
            "cam_y": meas_cam_y,
            "cam_z": meas_cam_z,
            "cam_yaw": meas_cam_yaw,
            "conf": round(conf, 2),
            "u": u,
            "v": v,
            "box_size": box_size
        })

    return tag_detections

def dist_to_segment_2d(pu, pw, ax, ay, bx, by):
    vx = bx - ax
    vy = by - ay
    l2 = vx*vx + vy*vy
    if l2 < 1e-8:
        return math.hypot(pu - ax, pw - ay)
    t = max(0.0, min(1.0, ((pu - ax)*vx + (pw - ay)*vy) / l2))
    return math.hypot(pu - (ax + t * vx), pw - (ay + t * vy))

def check_collision(px, py, pz, pyaw, goals):
    drone_radius = 0.06
    tube_radius = 0.03
    collision_dist = tube_radius + drone_radius # 0.09m

    for g in goals:
        gx, gy, gz = float(g["x"]), float(g["y"]), float(g["z"])
        gyaw = float(g.get("yaw", 0.0))
        shape_type = int(g.get("shape", g.get("id", 1)))

        rx = px - gx
        ry = py - gy
        rz = pz - gz

        gnx = math.cos(gyaw)
        gny = math.sin(gyaw)
        h = rx * gnx + ry * gny # axial distance along normal
        u = -rx * gny + ry * gnx # horizontal distance in hoop plane
        w = rz # vertical distance in hoop plane

        # 1. Circle (shape 1): Torus R = 0.22m, tube = 0.03m
        if shape_type == 1:
            rho = math.hypot(u, w)
            d_2d = abs(rho - 0.22)
            d_tube = math.hypot(d_2d, h)
            if d_tube < collision_dist:
                return True, f"Clipped Gate 1 hoop rim! (d={d_tube:.2f}m, radial: {rho:.2f}m)"
            # Pylon extends below bottom of hoop: w < -0.25m
            if w < -0.25 and pz >= 0.0:
                dist_pylon = math.hypot(rx, ry)
                if dist_pylon < (0.015 + drone_radius):
                    return True, "Collided with Gate 1 pylon!"

        # 2. Triangle (shape 2): Equilateral triangle, R = 0.35m, apex UP
        elif shape_type == 2:
            # Vertices: Apex at (0, 0.35), Bottom-Left at (-0.3031, -0.175), Bottom-Right at (+0.3031, -0.175)
            d_base = dist_to_segment_2d(u, w, -0.30311, -0.175, 0.30311, -0.175)
            d_left = dist_to_segment_2d(u, w, -0.30311, -0.175, 0.0, 0.35)
            d_right = dist_to_segment_2d(u, w, 0.30311, -0.175, 0.0, 0.35)
            d_2d = min(d_base, d_left, d_right)
            d_tube = math.hypot(d_2d, h)
            if d_tube < collision_dist:
                return True, f"Clipped Gate 2 hoop rim! (d={d_tube:.2f}m, in-plane: {d_2d:.2f}m)"
            # Pylon extends below bottom of base: w < -0.205m
            if w < -0.205 and pz >= 0.0:
                dist_pylon = math.hypot(rx, ry)
                if dist_pylon < (0.015 + drone_radius):
                    return True, "Collided with Gate 2 pylon!"

        # 3. Square (shape 3): Upright square, half-width L = 0.1768m
        elif shape_type == 3:
            L = 0.17678
            d_top = dist_to_segment_2d(u, w, -L, L, L, L)
            d_bot = dist_to_segment_2d(u, w, -L, -L, L, -L)
            d_left = dist_to_segment_2d(u, w, -L, -L, -L, L)
            d_right = dist_to_segment_2d(u, w, L, -L, L, L)
            d_2d = min(d_top, d_bot, d_left, d_right)
            d_tube = math.hypot(d_2d, h)
            if d_tube < collision_dist:
                return True, f"Clipped Gate 3 hoop rim! (d={d_tube:.2f}m, in-plane: {d_2d:.2f}m)"
            # Pylon extends below bottom edge: w < -0.207m
            if w < -0.207 and pz >= 0.0:
                dist_pylon = math.hypot(rx, ry)
                if dist_pylon < (0.015 + drone_radius):
                    return True, "Collided with Gate 3 pylon!"

    return False, ""

# ---------------------------------------------------------------------------
# UI Protocol & Status Management (Port 14552 / Ingress Port 14558)
# ---------------------------------------------------------------------------
ui_client_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
try:
    ui_client_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    ui_client_sock.bind(("0.0.0.0", 14558))
except Exception as e:
    print(f"[SIM] Warning binding ui_client_sock to 14558: {e}")

latest_ui_status = None
last_ui_status_time = 0.0
cmd_counter = 0

FLIGHT_STATE_NAMES = {
    0: "BOOT",
    1: "STANDBY (Disarmed)",
    2: "ARMED",
    3: "TAKEOFF",
    4: "GOAL SEEK",
    5: "PATH FOLLOWING",
    6: "HOVER WAIT",
    7: "LANDING",
    8: "ROTOR STOPPED",
    9: "ESTOP TRIPPED"
}

def send_ui_command(cmd_val, sequence=None, end_action=0, use_tube=0, tube_y=0.0, tube_z=0.0):
    global cmd_counter
    cmd = UICommandPacket()
    cmd.msg_type = 2 # MSG_TYPE_UI_CMD
    with state_lock:
        cmd_counter += 1
        cmd.command_id = cmd_counter
    cmd.timestamp_ns = int(time.time() * 1e9)
    cmd.command = cmd_val
    if sequence is not None:
        cmd.sequence_length = min(len(sequence), 16)
        for i, s in enumerate(sequence[:16]):
            cmd.goal_sequence[i] = int(s)
    else:
        cmd.sequence_length = 0
    cmd.end_action = int(end_action)
    cmd.hover_timeout_s = 0.0
    cmd.use_tube_constraint = int(use_tube)
    cmd.tube_rail_y = float(tube_y)
    cmd.tube_rail_z = float(tube_z)
    try:
        ui_client_sock.sendto(bytes(cmd), ("127.0.0.1", 14552))
    except Exception:
        pass

def ui_status_thread():
    global latest_ui_status, last_ui_status_time, mission_status_text
    ui_client_sock.settimeout(0.2)
    last_poll_time = 0.0
    while True:
        now = time.time()
        # Poll UI status at 5 Hz with UI_CMD_NONE (0)
        if now - last_poll_time >= 0.2:
            send_ui_command(0)
            last_poll_time = now

        try:
            data, addr = ui_client_sock.recvfrom(2048)
            if len(data) == ctypes.sizeof(UIStatusPacket):
                pkt = UIStatusPacket.from_buffer_copy(data)
                if pkt.msg_type == 3: # MSG_TYPE_UI_STATUS
                    latest_ui_status = pkt
                    last_ui_status_time = time.time()
                    with state_lock:
                        if not collision_state["collision"]:
                            if pkt.estop_active or pkt.flight_state == 9:
                                mission_status_text = "ESTOP TRIPPED"
                            else:
                                mission_status_text = FLIGHT_STATE_NAMES.get(pkt.flight_state, f"STATE {pkt.flight_state}")
        except socket.timeout:
            pass
        except Exception:
            time.sleep(0.05)
def fcu_thread():
    try:
        _fcu_thread()
    except Exception as e:
        import traceback; traceback.print_exc()

last_step_cmd = None
last_fcu_cmd = None
reset_guard_until = 0.0
manage_backend = False

SIM_LOG_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "logs")
LATEST_CRASH_LOG_PATH = os.path.join(SIM_LOG_DIR, "latest_crash.json")
crash_log_enabled = True
flight_history = collections.deque(maxlen=400)
latest_ap_log = {}

def _build_flight_frame(now, active_cmd):
    with follower.lock:
        dx, dy, dz, dyaw = follower.true_x, follower.true_y, follower.true_z, follower.true_yaw
        fx, fy, fz, fyaw = follower.feedback_x, follower.feedback_y, follower.feedback_z, follower.feedback_yaw
    return {
        "t": round(now, 3),
        "drone": {"x": round(dx, 4), "y": round(dy, 4), "z": round(dz, 4), "yaw": round(dyaw, 4)},
        "feedback": {"x": round(fx, 4), "y": round(fy, 4), "z": round(fz, 4), "yaw": round(fyaw, 4)},
        "cmd": {
            "tx": round(active_cmd.tx, 4), "ty": round(active_cmd.ty, 4),
            "tz": round(active_cmd.tz, 4), "tyaw": round(active_cmd.tyaw, 4),
            "en": bool(active_cmd.en), "est": bool(active_cmd.est),
        } if active_cmd else None,
        "flight_state": int(latest_ui_status.flight_state) if latest_ui_status is not None else -1,
        "seq_index": int(latest_ui_status.current_seq_index) if latest_ui_status is not None else 0,
        "target_shape": int(latest_ui_status.current_target_shape) if latest_ui_status is not None else 0,
        "ap_log": dict(latest_ap_log) if latest_ap_log else None,
        "detections": [{"shape": d.get("shape"), "dist": d.get("dist"), "x": d.get("x"), "y": d.get("y")} for d in vision_node_detections],
        "estimator": [{"shape": e.get("shape"), "state": e.get("state_name"), "x": e.get("x"), "y": e.get("y")} for e in cpp_autopilot_estimates],
    }

def _dump_crash_report(hit_msg, now, goals_snapshot, tags_snapshot, history_snapshot):
    report = {
        "timestamp": now,
        "collision": {"object": hit_msg, "drone": history_snapshot[-1]["drone"] if history_snapshot else follower.get_state()["drone"]},
        "status_text": f"CRASH: {hit_msg}",
        "config": follower.get_state()["config"],
        "goals": goals_snapshot,
        "tags": tags_snapshot,
        "history": history_snapshot,
    }
    print(f"[SIM] CRASH TRACE (last {min(8, len(history_snapshot))} frames):")
    for fr in history_snapshot[-8:]:
        ap = fr.get("ap_log") or {}
        cmd = fr.get("cmd") or {}
        print(
            f"  t={fr['t']:.2f} fs={fr['flight_state']} seq={fr['seq_index']} "
            f"gp={ap.get('goal_phase', '-')} seek={ap.get('seek_ticks', '-')} "
            f"pos=({fr['drone']['x']:.2f},{fr['drone']['y']:.2f},{fr['drone']['z']:.2f},{fr['drone']['yaw']:.2f}) "
            f"cmd=({cmd.get('tx',0):.2f},{cmd.get('ty',0):.2f},{cmd.get('tyaw',0):.2f}) "
            f"dets={[(d['shape'], d['dist']) for d in fr['detections']]}"
        )
    if not crash_log_enabled:
        return None
    try:
        os.makedirs(SIM_LOG_DIR, exist_ok=True)
        ts_str = time.strftime("%Y%m%d_%H%M%S", time.localtime(now))
        hist_path = os.path.join(SIM_LOG_DIR, f"crash_{ts_str}.json")
        for path in (LATEST_CRASH_LOG_PATH, hist_path):
            with open(path, "w", encoding="utf-8") as f:
                json.dump(report, f, indent=2)
        print(f"[SIM] Crash report saved to {LATEST_CRASH_LOG_PATH}")
        return LATEST_CRASH_LOG_PATH
    except Exception as e:
        print(f"[SIM] Warning writing crash report: {e}")
        return None

def ap_log_thread():
    global latest_ap_log
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        sock.bind(("0.0.0.0", 14557))
    except Exception as e:
        print(f"Autopilot telemetry logger bind warning: {e}")
        return
    sock.settimeout(0.5)
    while True:
        try:
            data, _ = sock.recvfrom(4096)
            parsed = json.loads(data.decode("utf-8"))
            with state_lock:
                latest_ap_log = parsed
        except socket.timeout:
            continue
        except Exception:
            time.sleep(0.05)

def step_fcu(dt=0.05, last_cmd=None, now=None):
    global last_cmd_time, mission_status_text, collision_state, last_step_cmd

    if now is None:
        now = time.time()

    active_cmd = None

    if last_cmd is not None and (now - last_cmd_time) < 1.0 and last_cmd.en:
        active_cmd = last_cmd
    else:
        # Hover / standby when Autopilot has not engaged motors or is disarmed
        active_cmd = FlightCommand(follower.true_x, follower.true_y, follower.true_z, follower.true_yaw, False, False)

    # Check for physical collisions against hoop structures
    send_estop_notify = False
    crash_dump_args = None
    with state_lock:
        if active_cmd.en:
            flight_history.append(_build_flight_frame(now, active_cmd))
        if collision_state["collision"]:
            active_cmd = FlightCommand(follower.true_x, follower.true_y, max(0.0, follower.true_z - 0.2), follower.true_yaw, False, True)
        else:
            is_hit, hit_msg = check_collision(follower.true_x, follower.true_y, follower.true_z,
                                              follower.true_yaw, vision_goals)
            if is_hit:
                if not active_cmd.en:
                    flight_history.append(_build_flight_frame(now, active_cmd))
                collision_state["collision"] = True
                collision_state["object"] = hit_msg
                collision_state["time"] = now
                mission_status_text = f"CRASH: {hit_msg}"
                print(f"[SIM] CRASH: {hit_msg} at drone pos=({follower.true_x:.3f}, {follower.true_y:.3f}, {follower.true_z:.3f})")
                send_estop_notify = True
                crash_dump_args = (hit_msg, now, list(vision_goals), list(vision_tags), list(flight_history))
                active_cmd = FlightCommand(follower.true_x, follower.true_y, max(0.0, follower.true_z - 0.2), follower.true_yaw, False, True)

    if send_estop_notify:
        send_ui_command(7) # UI_CMD_ESTOP: notifies AutopilotNode to trip estop immediately outside lock
    if crash_dump_args is not None:
        _dump_crash_report(*crash_dump_args)

    follower.step(active_cmd, dt)
    last_step_cmd = active_cmd
    return active_cmd

def _fcu_thread():
    global last_cmd_time, last_fcu_cmd
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    except Exception:
        pass
    sock.bind(("0.0.0.0", 14551))
    sock.setblocking(False)

    last_fcu_cmd = None
    dt = 0.05
    mav_seq = 0
    step_count = 0
    start_time = time.time()

    while True:
        in_reset_guard = (time.time() < reset_guard_until)
        while True:
            try:
                data, addr = sock.recvfrom(2048)
                if in_reset_guard:
                    continue
                if len(data) == ctypes.sizeof(FlightCommand):
                    last_fcu_cmd = FlightCommand.from_buffer_copy(data)
                    last_cmd_time = time.time()
                elif len(data) >= 12 and data[0] == 0xFD:
                    # MAVLink v2 packet
                    msgid = data[7] | (data[8] << 8) | (data[9] << 16)
                    if msgid == 102 and len(data) >= 10 + 32: # VISION_POSITION_ESTIMATE (NED Z -> NEU -Z)
                        usec, x, y, z, roll, pitch, yaw = struct.unpack_from("<Qffffff", data[10:])
                        follower.correct_drift(x, y, -z, yaw)
                    elif msgid == 84 and len(data) >= 10 + 53: # SET_POSITION_TARGET_LOCAL_NED
                        t_boot, x, y, z, vx, vy, vz, afx, afy, afz, yaw, yaw_rate = struct.unpack_from("<Ifffffffffff", data[10:])
                        last_fcu_cmd = FlightCommand(x, y, -z, yaw, True, False)
                        last_cmd_time = time.time()
                    elif msgid == 76 and len(data) >= 10 + 30: # COMMAND_LONG
                        param1, param2, p3, p4, p5, p6, p7, command = struct.unpack_from("<fffffffH", data[10:])
                        if command == 400: # MAV_CMD_COMPONENT_ARM_DISARM
                            if param1 == 0.0:
                                is_estop = (param2 == 21196.0)
                                last_fcu_cmd = FlightCommand(follower.true_x, follower.true_y, follower.true_z, follower.true_yaw, False, is_estop)
                                last_cmd_time = time.time()
            except BlockingIOError:
                break
            except Exception as e:
                print(f"FCU error: {e}")
                break

        if in_reset_guard:
            last_fcu_cmd = None
        active_cmd = step_fcu(dt, last_fcu_cmd)

        # Transmit feedback pose in Telemetry datagram and MAVLink v2 to Autopilot
        with follower.lock:
            c_yaw = math.cos(follower.true_yaw)
            s_yaw = math.sin(follower.true_yaw)
            v_fwd = follower.vx * c_yaw + follower.vy * s_yaw
            v_right = follower.vx * s_yaw - follower.vy * c_yaw
            f_pitch = max(-0.35, min(0.35, v_fwd / 9.81))
            f_roll = max(-0.35, min(0.35, v_right / 9.81))
            fb_x = follower.feedback_x
            fb_y = follower.feedback_y
            fb_z = follower.feedback_z
            fb_yaw = follower.feedback_yaw
            f_vx = follower.vx
            f_vy = follower.vy
            f_vz = follower.vz
            p = Pose(fb_x, fb_y, fb_z, f_roll, f_pitch, fb_yaw, time.time(), 1.0)

        # 1. Direct mock Telemetry struct (backward compatibility)
        telem = Telemetry(p, 92, False)
        sock.sendto(bytes(telem), ("127.0.0.1", 14550))

        # 2. MAVLink v2 LOCAL_POSITION_NED (#32)
        # Note: ArduPilot NED convention: -Z corresponds to +altitude
        time_boot_ms = int((time.time() - start_time) * 1000) & 0xFFFFFFFF
        pos_payload = struct.pack("<Iffffff", time_boot_ms, fb_x, fb_y, -fb_z, f_vx, f_vy, -f_vz)
        mav_pos = mavlink_v2_encode(mav_seq, 1, 1, MAVLINK_MSG_ID_LOCAL_POSITION_NED, MAVLINK_CRC_EXTRA_LOCAL_POSITION_NED, pos_payload)
        sock.sendto(mav_pos, ("127.0.0.1", 14550))

        # 3. MAVLink v2 ATTITUDE (#30)
        att_payload = struct.pack("<Iffffff", time_boot_ms, f_roll, f_pitch, fb_yaw, 0.0, 0.0, 0.0)
        mav_att = mavlink_v2_encode(mav_seq, 1, 1, MAVLINK_MSG_ID_ATTITUDE, MAVLINK_CRC_EXTRA_ATTITUDE, att_payload)
        sock.sendto(mav_att, ("127.0.0.1", 14550))

        # 4. Periodic MAVLink v2 HEARTBEAT (#0) at ~1 Hz (every 20 steps)
        if step_count % 20 == 0:
            hb_payload = struct.pack("<IBBBBB", 0, 2, 3, 0, 4, 3)
            mav_hb = mavlink_v2_encode(mav_seq, 1, 1, MAVLINK_MSG_ID_HEARTBEAT, MAVLINK_CRC_EXTRA_HEARTBEAT, hb_payload)
            sock.sendto(mav_hb, ("127.0.0.1", 14550))

        mav_seq = (mav_seq + 1) & 0xFF
        step_count += 1
        time.sleep(dt)

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
INDEX_PATH = os.path.join(SCRIPT_DIR, "index.html")

pip_forward_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
last_vision_node_time = 0.0
vision_node_detections = []
last_cpp_autopilot_time = 0.0
cpp_autopilot_estimates = []

def autopilot_telemetry_thread():
    global last_cpp_autopilot_time, cpp_autopilot_estimates
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        sock.bind(("0.0.0.0", 14554))
    except Exception as e:
        print(f"Autopilot telemetry bind warning: {e}")
        return
    sock.settimeout(0.5)
    while True:
        try:
            data, _ = sock.recvfrom(2048)
            if len(data) == ctypes.sizeof(TelemetryPacket):
                pkt = TelemetryPacket.from_buffer_copy(data)
                last_cpp_autopilot_time = time.time()
                ests = []
                for g in pkt.goals:
                    ests.append({
                        "shape": g.shape_type,
                        "state": g.state,
                        "state_name": ["SEARCHING", "CONVERGING", "LOCKED", "OCCLUDED (MEMORY)"][min(3, g.state)],
                        "x": round(g.world_position.x, 3),
                        "y": round(g.world_position.y, 3),
                        "z": round(g.world_position.z, 3),
                        "variance": round(g.spatial_variance, 4),
                        "confidence": 0.95 if g.state == 2 else (0.80 if g.state == 3 else (0.50 if g.state == 1 else 0.0)),
                        "age": 0.0,
                        "is_confident": (g.state == 2 or g.state == 3)
                    })
                with state_lock:
                    cpp_autopilot_estimates = ests
        except socket.timeout:
            continue
        except Exception:
            time.sleep(0.1)

def vision_feedback_thread():
    global last_vision_node_time, vision_node_detections
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        sock.bind(("0.0.0.0", 14556))
    except Exception as e:
        print(f"Vision feedback bind warning: {e}")
        return
    sock.settimeout(0.5)
    while True:
        try:
            data, _ = sock.recvfrom(2048)
            if len(data) == ctypes.sizeof(VisionPacket):
                pkt = VisionPacket.from_buffer_copy(data)
                last_vision_node_time = time.time()
                dets = []
                if pkt.num_goals_reported > 0:
                    for i in range(pkt.num_goals_reported):
                        gm = pkt.goals[i]
                        if gm.is_detected:
                            pos = gm.hypotheses[0].position_cam
                            q = gm.hypotheses[0].orientation_cam
                            det_yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
                            dist = math.sqrt(pos.x * pos.x + pos.y * pos.y + pos.z * pos.z)
                            # GateDetector stores linear bbox_size (max(width, height) in px) in gm.contour_area
                            box_sz = int(round(gm.contour_area)) if gm.contour_area > 0 else 48
                            box_sz = max(16, min(260, box_sz))
                            dets.append({
                                "shape": gm.shape_type,
                                "u": gm.centroid.u,
                                "v": gm.centroid.v,
                                "x": pos.x,
                                "y": pos.y,
                                "z": pos.z,
                                "dist": round(dist, 2),
                                "yaw": det_yaw,
                                "conf": gm.hypotheses[0].confidence,
                                "box_size": box_sz
                            })
                with state_lock:
                    vision_node_detections = dets
        except socket.timeout:
            continue
        except Exception:
            time.sleep(0.1)

threading.Thread(target=autopilot_telemetry_thread, daemon=True).start()
threading.Thread(target=vision_feedback_thread, daemon=True).start()

backend_procs = []

def _find_backend_binaries():
    script_dir = os.path.dirname(os.path.abspath(__file__))
    autopilot_dir = os.path.dirname(script_dir)
    repo_dir = os.path.dirname(autopilot_dir)

    vision_bin = os.path.join(repo_dir, "build", "vision-processing", "vision_node")
    if not (os.path.isfile(vision_bin) and os.access(vision_bin, os.X_OK)):
        vision_bin = os.path.join(repo_dir, "vision-processing", "vision_node")
    autopilot_bin = os.path.join(repo_dir, "build", "autopilot", "autopilot_node")
    if not (os.path.isfile(autopilot_bin) and os.access(autopilot_bin, os.X_OK)):
        autopilot_bin = os.path.join(autopilot_dir, "autopilot_node_bin")
    return vision_bin, autopilot_bin

def _terminate_proc(proc):
    try:
        proc.terminate()
        proc.wait(timeout=1.5)
    except Exception:
        try:
            proc.kill()
            proc.wait(timeout=0.5)
        except Exception:
            pass

def start_backend_nodes():
    global manage_backend
    manage_backend = True
    ensure_backend_nodes()

def ensure_backend_nodes():
    global backend_procs
    vision_bin, autopilot_bin = _find_backend_binaries()
    backend_procs = [p for p in backend_procs if p.poll() is None]

    v_running = any("vision_node" in str(p.args) for p in backend_procs)
    if not v_running and os.path.isfile(vision_bin) and os.access(vision_bin, os.X_OK):
        try:
            p_v = subprocess.Popen([vision_bin, "--sim", "--headless"])
            backend_procs.append(p_v)
            print(f"[SIM] Started C++ Vision Node (PID {p_v.pid}): Listening for piped frames on UDP 14555.")
        except Exception as e:
            print(f"[SIM] Note: Could not launch vision_node: {e}")

    a_running = any("autopilot_node" in str(p.args) for p in backend_procs)
    if not a_running and os.path.isfile(autopilot_bin) and os.access(autopilot_bin, os.X_OK):
        try:
            p_a = subprocess.Popen([autopilot_bin])
            backend_procs.append(p_a)
            print(f"[SIM] Started C++ Autopilot Node (PID {p_a.pid}): Real GoalEstimator & PathPlanner active.")
        except Exception as e:
            print(f"[SIM] Note: Could not launch autopilot_node: {e}")

def restart_autopilot_node():
    global backend_procs
    remaining = []
    for p in backend_procs:
        if "autopilot_node" in str(p.args):
            _terminate_proc(p)
        else:
            remaining.append(p)
    backend_procs = remaining
    ensure_backend_nodes()

def stop_backend_nodes():
    for p in backend_procs:
        _terminate_proc(p)
    backend_procs.clear()

atexit.register(stop_backend_nodes)

def vision_thread():
    global current_tag_detections
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    seq_id = 0
    while True:
        now = time.time()
        with state_lock:
            enabled = vision_enabled
            tags = list(vision_tags)
            goals = list(vision_goals)

        tag_dets = []
        if enabled:
            with follower.lock:
                tx, ty, tz, tyaw = follower.true_x, follower.true_y, follower.true_z, follower.true_yaw
                c_yaw = math.cos(tyaw)
                s_yaw = math.sin(tyaw)
                v_fwd = follower.vx * c_yaw + follower.vy * s_yaw
                v_right = follower.vx * s_yaw - follower.vy * c_yaw
                tpitch = max(-0.35, min(0.35, v_fwd / 9.81))
                troll = max(-0.35, min(0.35, v_right / 9.81))
                add_tag_noise = follower.noise_enabled

            tag_dets = evaluate_camera_tags(tx, ty, tz, tyaw, tags, tpitch, troll, add_noise=add_tag_noise, goals=goals)

            with state_lock:
                current_tag_detections = list(tag_dets)

            # VisionPacket: forward surveyed AprilTags to AutopilotNode for EKF3 drift correction.
            # All hoop/gate detection is strictly owned by the C++ vision_node over UDP 14553.
            pkt = VisionPacket()
            pkt.msg_type = 1 # MSG_TYPE_VISION
            pkt.sequence_id = seq_id
            seq_id += 1
            pkt.timestamp_ns = int(now * 1e9)
            pkt.num_goals_reported = 0

            # Global Tag Targets: populate detected tags
            pkt.num_tags_detected = min(len(tag_dets), 4)
            for i, td in enumerate(tag_dets[:4]):
                tm = pkt.tags[i]
                tm.tag_id = int(td["id"])
                tm.is_valid = 1
                tm.camera_pos_world = Vec3f(float(td.get("cam_x", td["x"])), float(td.get("cam_y", td["y"])), float(td.get("cam_z", td["z"])))
                yaw = float(td.get("cam_yaw", td.get("yaw", 0.0)))
                tm.camera_att_world = Quatf(math.cos(yaw / 2.0), 0.0, 0.0, math.sin(yaw / 2.0))
                tm.confidence = float(td.get("conf", 0.95))
            for i in range(len(tag_dets), 4):
                pkt.tags[i].is_valid = 0

            if pkt.num_tags_detected > 0:
                sock.sendto(bytes(pkt), ("127.0.0.1", 14553))
        else:
            with state_lock:
                current_tag_detections = []

        time.sleep(0.05)

def is_spectator_path(path):
    clean = str(path or "/").split("?")[0].rstrip("/")
    return clean in ("/spectator", "/spectator.html", "/ws/spectator")

def is_spectator_websocket(websocket):
    ws_path = getattr(websocket, "path", None)
    if ws_path is None:
        req = getattr(websocket, "request", None)
        ws_path = getattr(req, "path", "/") if req is not None else "/"
    return is_spectator_path(ws_path)

async def process_request(path, request_headers):
    # If this is a WebSocket upgrade handshake, proceed directly
    if request_headers.get("Upgrade", "").lower() == "websocket":
        return None

    clean_path = str(path).split("?")[0]
    if clean_path == "/crash-log":
        try:
            with open(LATEST_CRASH_LOG_PATH, "rb") as f:
                return HTTPStatus.OK, [("Content-Type", "application/json; charset=utf-8")], f.read()
        except FileNotFoundError:
            return HTTPStatus.NOT_FOUND, [("Content-Type", "application/json")], b'{"error":"No crash log recorded yet"}'

    # Serve the simulation dashboard for both controller (/) and read-only spectator (/spectator)
    try:
        with open(INDEX_PATH, "rb") as f:
            content = f.read()
        return HTTPStatus.OK, [("Content-Type", "text/html; charset=utf-8")], content
    except FileNotFoundError:
        return HTTPStatus.NOT_FOUND, [], b"Not found"

def reset_simulator_state():
    """Reset simulated drone physics, metrics, detections, and AutopilotNode state cleanly."""
    global last_fcu_cmd, last_cmd_time, latest_ui_status, last_ui_status_time
    global last_cpp_autopilot_time, reset_guard_until, mission_status_text, latest_ap_log
    reset_guard_until = time.time() + 0.25
    last_fcu_cmd = None
    last_cmd_time = 0.0
    latest_ui_status = None
    last_ui_status_time = 0.0
    last_cpp_autopilot_time = 0.0

    with state_lock:
        mission_status_text = "STANDBY (Ready)"
        collision_state["collision"] = False
        collision_state["object"] = ""
        collision_state["time"] = 0.0
        current_tag_detections.clear()
        vision_node_detections.clear()
        cpp_autopilot_estimates.clear()
        flight_history.clear()
        latest_ap_log = {}

    follower.reset_state()

    if manage_backend:
        restart_autopilot_node()
    else:
        # External autopilot node (--no-backend): transition cleanly out of airborne/hover states to STANDBY
        send_ui_command(7)  # UI_CMD_ESTOP
        time.sleep(0.08)
        send_ui_command(2)  # UI_CMD_DISARM

def apply_operator_message(data, is_spectator=False):
    """Apply a JSON WebSocket command from the controller; reject all mutations from spectators."""
    global vision_enabled, vision_goals, vision_tags, mission_status_text
    if is_spectator or not isinstance(data, dict):
        return False

    msg_type = data.get("type")

    if msg_type == "pip_frame":
        raw_b64 = data.get("frame", "")
        if "," in raw_b64:
            raw_b64 = raw_b64.split(",")[-1]
        if raw_b64:
            try:
                jpeg_bytes = base64.b64decode(raw_b64)
                if len(jpeg_bytes) <= 65000:
                    pip_forward_sock.sendto(jpeg_bytes, ("127.0.0.1", 14555))
            except Exception:
                pass

    elif msg_type == "ui":
        cmd_val = data.get("command", 3)
        goals_to_send = data.get("goals", vision_goals)
        end_act = int(data.get("end_action", mission_config.get("end_action", 0)))
        seq = [int(g.get("shape", g.get("id", i + 1))) for i, g in enumerate(goals_to_send)]
        with state_lock:
            if seq:
                mission_config["sequence"] = list(seq)
            if cmd_val == 3:
                mission_config["end_action"] = end_act
        if cmd_val in (2, 7): # DISARM or ESTOP
            with state_lock:
                mission_status_text = "EMERGENCY STOPPED" if cmd_val == 7 else "DISARMED"
            with follower.lock:
                follower.vx = 0.0; follower.vy = 0.0; follower.vz = 0.0
                if cmd_val == 7: # ESTOP immediately cuts power
                    follower.vz = -2.0
        send_ui_command(cmd_val, sequence=seq, end_action=end_act)

    elif msg_type == "mission_config":
        with state_lock:
            if "preset" in data:
                mission_config["preset"] = str(data["preset"])
            if "sequence" in data and isinstance(data["sequence"], list):
                mission_config["sequence"] = [int(x) for x in data["sequence"][:3]]
            if "end_action" in data:
                mission_config["end_action"] = int(data["end_action"])

    elif msg_type == "follower_config":
        with follower.lock:
            if "pos_noise_std" in data:
                follower.pos_noise_std_xy = float(data["pos_noise_std"])
                follower.pos_noise_std_z = follower.pos_noise_std_xy * 0.5
            if "yaw_noise_std" in data:
                follower.yaw_noise_std = float(data["yaw_noise_std"])
            if "drift_x" in data:
                follower.drift_vel_x = float(data["drift_x"])
            if "drift_y" in data:
                follower.drift_vel_y = float(data["drift_y"])
            if "tau" in data:
                follower.tau_xy = float(data["tau"])
                follower.tau_z = follower.tau_xy * 1.33
            if "noise_enabled" in data:
                follower.noise_enabled = bool(data["noise_enabled"])

    elif msg_type == "toggle":
        with state_lock:
            vision_enabled = bool(data["enabled"])

    elif msg_type == "update_goals":
        with state_lock:
            vision_goals = data["goals"]
            ui_state = latest_ui_status.flight_state if latest_ui_status is not None else 1
        # Avoid resetting seq_index mid-flight when user relocates or hides gates during a demo
        if ui_state in (0, 1, 2, 6, 8, 9):
            seq = [int(g.get("shape", g.get("id", i + 1))) for i, g in enumerate(vision_goals)]
            with state_lock:
                if seq:
                    mission_config["sequence"] = list(seq)
            send_ui_command(8, sequence=seq) # UI_CMD_SET_SEQUENCE (8)

    elif msg_type == "update_tags":
        with state_lock:
            vision_tags = data["tags"]
    else:
        return False

    return True

async def handler(websocket):
    spectator = is_spectator_websocket(websocket)

    async def send_state():
        while True:
            try:
                sim_state = follower.get_state()
                now = time.time()
                with state_lock:
                    sim_state["goals"] = vision_goals
                    sim_state["tags"] = vision_tags
                    sim_state["vision_enabled"] = vision_enabled
                    sim_state["status_text"] = mission_status_text
                    sim_state["collision"] = dict(collision_state)
                    sim_state["mission_config"] = dict(mission_config)

                    ui_alive = latest_ui_status is not None and (now - last_ui_status_time) < 2.0
                    if ui_alive:
                        sim_state["flight_state"] = latest_ui_status.flight_state
                        sim_state["is_armed"] = bool(latest_ui_status.is_armed)
                        sim_state["estop_active"] = bool(latest_ui_status.estop_active)
                        sim_state["seq_index"] = latest_ui_status.current_seq_index
                        sim_state["target_shape"] = latest_ui_status.current_target_shape
                        sim_state["active_seq_len"] = latest_ui_status.active_sequence_len
                    else:
                        sim_state["flight_state"] = 1 if (follower.true_z <= 0.05) else 6
                        sim_state["is_armed"] = False
                        sim_state["estop_active"] = False
                        sim_state["seq_index"] = 0
                        sim_state["target_shape"] = 0
                        sim_state["active_seq_len"] = 0

                    # Authoritative detections from real C++ vision node
                    vision_alive = (now - last_vision_node_time) < 2.0
                    if vision_alive:
                        sim_state["detections"] = list(vision_node_detections)
                    else:
                        sim_state["detections"] = []

                    sim_state["tag_detections"] = list(current_tag_detections)

                    # Authoritative goal estimates from real C++ GoalEstimator in AutopilotNode
                    if (now - last_cpp_autopilot_time) < 2.0 and cpp_autopilot_estimates:
                        sim_state["estimator"] = list(cpp_autopilot_estimates)
                    else:
                        sim_state["estimator"] = [
                            {"shape": 1, "state": 0, "state_name": "SEARCHING", "x": 0.0, "y": 0.0, "z": 0.0, "variance": 0.0, "confidence": 0.0, "age": 0.0, "is_confident": False},
                            {"shape": 2, "state": 0, "state_name": "SEARCHING", "x": 0.0, "y": 0.0, "z": 0.0, "variance": 0.0, "confidence": 0.0, "age": 0.0, "is_confident": False},
                            {"shape": 3, "state": 0, "state_name": "SEARCHING", "x": 0.0, "y": 0.0, "z": 0.0, "variance": 0.0, "confidence": 0.0, "age": 0.0, "is_confident": False}
                        ]

                    sim_state["autopilot_connected"] = (
                        ui_alive or (now - last_cpp_autopilot_time < 2.0) or (now - last_cmd_time < 1.5)
                    )
                    sim_state["vision_connected"] = vision_alive
                    sim_state["read_only"] = spectator
                await websocket.send(json.dumps(sim_state))
            except Exception:
                break
            await asyncio.sleep(0.05) # 20Hz telemetry

    task = asyncio.create_task(send_state())

    try:
        async for message in websocket:
            if spectator:
                continue
            data = json.loads(message)
            if data.get("type") == "reset_sim":
                await asyncio.to_thread(reset_simulator_state)
            else:
                apply_operator_message(data, is_spectator=False)

    except Exception:
        pass
    finally:
        task.cancel()

async def main(port=5000):
    if serve is None:
        raise RuntimeError("websockets is required to run the simulation server. Please install websockets: pip install websockets or sudo apt install python3-websockets")
    print(f"Autopilot Simulation Server running at http://localhost:{port}")
    print(f"Spectator View (Read-Only) running at http://localhost:{port}/spectator")
    async with serve(handler, "", port, process_request=process_request):
        await asyncio.Future()

if __name__ == '__main__':
    port = 5000
    for i, arg in enumerate(sys.argv):
        if arg.startswith("--port="):
            port = int(arg.split("=")[1])
        elif arg == "--port" and i + 1 < len(sys.argv):
            port = int(sys.argv[i + 1])

    if "--no-backend" not in sys.argv:
        start_backend_nodes()
    t1 = threading.Thread(target=fcu_thread, daemon=True)
    t2 = threading.Thread(target=vision_thread, daemon=True)
    t3 = threading.Thread(target=ui_status_thread, daemon=True)
    t4 = threading.Thread(target=ap_log_thread, daemon=True)
    t1.start()
    t2.start()
    t3.start()
    t4.start()
    try:
        asyncio.run(main(port))
    except Exception as e:
        print(f"MAIN FATAL ERROR: {repr(e)}")
    finally:
        stop_backend_nodes()
