#!/usr/bin/python3
# -*- coding: utf-8 -*-
"""Kibo-RPC 7 初賽策略。距離用 m、時間用 s、四元數為 xyzw。
只有收到 start 才啟動任務。此模組在沒有 ROS 時也能離線測試數學與路徑。
"""
import json
import math
import threading
import time
from collections import namedtuple

try:
    import rospy
    from geometry_msgs.msg import PoseStamped, WrenchStamped
    from sensor_msgs.msg import Image, CameraInfo
    from krpc_ib2_msgs.msg import CheckpointPassedGoal
    from ib2_msgs.msg import CtlCommandGoal, CtlCommandResult, CtlStatusType, Navigation
except ImportError:
    rospy = None  # 離線測試

np = cv2 = None
_HAS_ARUCO = False


def load_vision():
    global np, cv2, _HAS_ARUCO
    try:
        import numpy as _np
        import cv2 as _cv
        np, cv2 = _np, _cv
        _HAS_ARUCO = hasattr(cv2, 'aruco')
    except (ImportError, OSError, RuntimeError):
        _HAS_ARUCO = False


APP_VERSION = 'Kibo7-Regular-R17-Hard'
MISSION_TIME_LIMIT_SEC = 300.0
FINISH_RESERVE = 3.0
JUDGE_RESERVE = 1.6
NAV_MAX_AGE = 0.60
STABLE_LINEAR_SPEED_MPS = 0.028
STABLE_ANGULAR_SPEED_RPS = 0.040
# 取自本機模擬器的 SafeArea，額外的捷徑和復原點也必須留在範圍內。
LOW = (0.20, -0.80, 0.00)
HIGH = (7.00, 0.85, 1.68)

# Int-Ball2 主相機安裝位置（機體座標系 body：+X 前、+Y 左、+Z 上）
CAMERA_OFFSET_BODY = [0.14, 0.00, 0.00]

# AR 標記規格：4x4 字典、ID 1~12、實際邊長 0.02 公尺 (2 cm)
ARUCO_MARKER_LENGTH_M = 0.02

# 停靠站預設起始位置與姿態 (Rulebook Table 2.2.2-3)
DEFAULT_START_POS = [0.200, 0.000, 0.000]
DEFAULT_START_QUAT = [0.000, 0.000, 0.000, 1.000]

# 官方公布之 12 個 AR 標記固定座標與姿態（僅於 API 未提供 marker_pose 時作為備援）
KNOWN_AR_MARKERS = {
    1: {'position': [1.451, -1.001, 0.681], 'quaternion': [-0.70710678, 0.0, 0.0, 0.70710678]},
    2: {'position': [2.973, -1.001, 0.718], 'quaternion': [-0.70710678, 0.0, 0.0, 0.70710678]},
    3: {'position': [3.313, -1.001, 0.523], 'quaternion': [-0.70710678, 0.0, 0.0, 0.70710678]},
    4: {'position': [4.181, -1.001, 0.523], 'quaternion': [-0.70710678, 0.0, 0.0, 0.70710678]},
    5: {'position': [5.754, -1.001, 0.838], 'quaternion': [-0.70710678, 0.0, 0.0, 0.70710678]},
    6: {'position': [1.895, -0.282, -0.208], 'quaternion': [0.0, 0.0, 0.70710678, -0.70710678]},
    7: {'position': [1.451, -1.001, 0.372], 'quaternion': [-0.70710678, 0.0, 0.0, 0.70710678]},
    8: {'position': [4.779, 0.112, 1.884], 'quaternion': [-0.70710678, 0.70710678, 0.0, 0.0]},
    9: {'position': [2.066, 1.046, -0.014], 'quaternion': [0.0, 0.70710678, -0.70710678, 0.0]},
    10: {'position': [5.851, 0.010, 1.884], 'quaternion': [-0.70710678, 0.70710678, 0.0, 0.0]},
    11: {'position': [7.195, 0.363, 1.230], 'quaternion': [0.5, 0.5, -0.5, -0.5]},
    12: {'position': [0.000, -0.059, -0.102], 'quaternion': [-0.5, 0.5, -0.5, 0.5]},
}

class Math3D(object):

    @staticmethod
    def clamp(val, low, high):
        if val < low:
            return low
        if val > high:
            return high
        return val

    @staticmethod
    def vec_add(a, b):
        return [a[0] + b[0], a[1] + b[1], a[2] + b[2]]

    @staticmethod
    def vec_sub(a, b):
        return [a[0] - b[0], a[1] - b[1], a[2] - b[2]]

    @staticmethod
    def vec_scale(a, s):
        return [a[0] * s, a[1] * s, a[2] * s]

    @staticmethod
    def vec_dot(a, b):
        return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]

    @staticmethod
    def vec_cross(a, b):
        return [
            a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0],
        ]

    @staticmethod
    def vec_norm(a):
        return math.sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2])

    @classmethod
    def vec_dist(cls, a, b):
        return cls.vec_norm(cls.vec_sub(a, b))

    @classmethod
    def vec_unit(cls, a, fallback=None):
        n = cls.vec_norm(a)
        if n < 1e-9:
            return list(fallback) if fallback is not None else [1.0, 0.0, 0.0]
        return [a[0] / n, a[1] / n, a[2] / n]

    @classmethod
    def angle_between_vecs_deg(cls, a, b):
        na = cls.vec_norm(a)
        nb = cls.vec_norm(b)
        if na < 1e-9 or nb < 1e-9:
            return 0.0
        c = cls.clamp(cls.vec_dot(a, b) / (na * nb), -1.0, 1.0)
        return math.degrees(math.acos(c))

    @staticmethod
    def quat_normalize(q):
        x, y, z, w = float(q[0]), float(q[1]), float(q[2]), float(q[3])
        n = math.sqrt(x * x + y * y + z * z + w * w)
        if n < 1e-9:
            return [0.0, 0.0, 0.0, 1.0]
        return [x / n, y / n, z / n, w / n]

    @staticmethod
    def quat_conj(q):
        return [-q[0], -q[1], -q[2], q[3]]

    @staticmethod
    def quat_mul(q1, q2):
        x1, y1, z1, w1 = q1
        x2, y2, z2, w2 = q2
        return [
            w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
            w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
            w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
            w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
        ]

    @classmethod
    def quat_align_hemisphere(cls, q, q_ref):
        qn = cls.quat_normalize(q)
        if q_ref is None:
            return qn
        dot = qn[0] * q_ref[0] + qn[1] * q_ref[1] + qn[2] * q_ref[2] + qn[3] * q_ref[3]
        if dot < 0.0:
            return [-qn[0], -qn[1], -qn[2], -qn[3]]
        return qn

    @classmethod
    def quat_angle_rad(cls, q1, q2):
        a = cls.quat_normalize(q1)
        b = cls.quat_normalize(q2)
        dot = abs(a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3])
        return 2.0 * math.acos(cls.clamp(dot, 0.0, 1.0))

    @classmethod
    def quat_to_rotmat(cls, q):
        x, y, z, w = cls.quat_normalize(q)
        xx, yy, zz = x * x, y * y, z * z
        xy, xz, yz = x * y, x * z, y * z
        wx, wy, wz = w * x, w * y, w * z
        return [
            [1.0 - 2.0 * (yy + zz), 2.0 * (xy - wz), 2.0 * (xz + wy)],
            [2.0 * (xy + wz), 1.0 - 2.0 * (xx + zz), 2.0 * (yz - wx)],
            [2.0 * (xz - wy), 2.0 * (yz + wx), 1.0 - 2.0 * (xx + yy)],
        ]

    @classmethod
    def rotmat_to_quat(cls, R):
        r00, r01, r02 = R[0][0], R[0][1], R[0][2]
        r10, r11, r12 = R[1][0], R[1][1], R[1][2]
        r20, r21, r22 = R[2][0], R[2][1], R[2][2]
        tr = r00 + r11 + r22
        if tr > 0.0:
            s = math.sqrt(tr + 1.0) * 2.0
            w = 0.25 * s
            x = (r21 - r12) / s
            y = (r02 - r20) / s
            z = (r10 - r01) / s
        elif r00 > r11 and r00 > r22:
            s = math.sqrt(1.0 + r00 - r11 - r22) * 2.0
            w = (r21 - r12) / s
            x = 0.25 * s
            y = (r01 + r10) / s
            z = (r02 + r20) / s
        elif r11 > r22:
            s = math.sqrt(1.0 + r11 - r00 - r22) * 2.0
            w = (r02 - r20) / s
            x = (r01 + r10) / s
            y = 0.25 * s
            z = (r12 + r21) / s
        else:
            s = math.sqrt(1.0 + r22 - r00 - r11) * 2.0
            w = (r10 - r01) / s
            x = (r02 + r20) / s
            y = (r12 + r21) / s
            z = 0.25 * s
        return cls.quat_normalize([x, y, z, w])

    @staticmethod
    def rotmat_col(R, col_idx):
        return [R[0][col_idx], R[1][col_idx], R[2][col_idx]]

    @classmethod
    def quat_rotate_vec(cls, q, v):
        R = cls.quat_to_rotmat(q)
        return [
            R[0][0] * v[0] + R[0][1] * v[1] + R[0][2] * v[2],
            R[1][0] * v[0] + R[1][1] * v[1] + R[1][2] * v[2],
            R[2][0] * v[0] + R[2][1] * v[1] + R[2][2] * v[2],
        ]

    @classmethod
    def quat_from_two_unit_vecs(cls, u_from, u_to, fallback_axis=None):
        """計算將單位向量 u_from 旋至 u_to 的最短弧零扭轉四元數 (Swing Rotation)。"""
        u1 = cls.vec_unit(u_from)
        u2 = cls.vec_unit(u_to)
        dot = cls.clamp(cls.vec_dot(u1, u2), -1.0, 1.0)
        if dot > 0.9999999999999:
            return [0.0, 0.0, 0.0, 1.0]
        if dot < -0.9999999999999:
            if fallback_axis is not None:
                ortho = cls.vec_sub(fallback_axis, cls.vec_scale(u1, cls.vec_dot(fallback_axis, u1)))
                if cls.vec_norm(ortho) > 1e-6:
                    axis = cls.vec_unit(ortho)
                    return [axis[0], axis[1], axis[2], 0.0]
            cand = [0.0, 0.0, 1.0] if abs(u1[2]) < 0.9 else [0.0, 1.0, 0.0]
            axis = cls.vec_unit(cls.vec_cross(u1, cand))
            return [axis[0], axis[1], axis[2], 0.0]
        cross = cls.vec_cross(u1, u2)
        s = math.sqrt((1.0 + dot) * 2.0)
        inv_s = 1.0 / s
        return cls.quat_normalize([cross[0] * inv_s, cross[1] * inv_s, cross[2] * inv_s, 0.5 * s])

    @classmethod
    def compute_aim_quaternion(cls, robot_pos, marker_pos, ref_quat=None):
        """
        計算機器人位於 robot_pos 時，使主相機光軸 (+X_body) 精準指向 marker_pos，
        且繞視線軸之 Roll 與 ref_quat (attitude.quaternion) 零扭轉對齊的目標四元數。
        因相機位於 body [+0.14, 0, 0]，+X_body 對準 (marker_pos - robot_pos) 時機體與相機視差皆為 0 度。
        """
        diff = cls.vec_sub(marker_pos, robot_pos)
        if cls.vec_norm(diff) < 1e-6:
            return cls.quat_normalize(ref_quat) if ref_quat is not None else [0.0, 0.0, 0.0, 1.0]

        x_des = cls.vec_unit(diff)
        if ref_quat is not None:
            q_ref = cls.quat_normalize(ref_quat)
            R_ref = cls.quat_to_rotmat(q_ref)
            x_ref = cls.rotmat_col(R_ref, 0)
            z_ref = cls.rotmat_col(R_ref, 2)
            q_swing = cls.quat_from_two_unit_vecs(x_ref, x_des, fallback_axis=z_ref)
            return cls.quat_normalize(cls.quat_mul(q_swing, q_ref))

        up_hint = [0.0, 0.0, -1.0] if abs(x_des[2]) < 0.92 else [0.0, 1.0, 0.0]
        y_des = cls.vec_unit(cls.vec_cross(up_hint, x_des))
        z_des = cls.vec_unit(cls.vec_cross(x_des, y_des))
        R = [
            [x_des[0], y_des[0], z_des[0]],
            [x_des[1], y_des[1], z_des[1]],
            [x_des[2], y_des[2], z_des[2]],
        ]
        return cls.rotmat_to_quat(R)


    @classmethod
    def twist(cls, q, axis):
        # 兩個絕對姿態投影到同一條「當前位置到標記」的視線上，角度以 2π 取模。
        return 2.0 * math.atan2(cls.vec_dot(q[:3], axis), q[3])

    @classmethod
    def roll_delta(cls, q, ref, axis):
        d = cls.twist(q, axis) - cls.twist(ref, axis)
        return (d + math.pi) % (2.0 * math.pi) - math.pi

    @classmethod
    def aim(cls, pos, marker, ref):
        axis = cls.vec_unit(cls.vec_sub(marker, pos))
        if ref is not None:
            xref = cls.rotmat_col(cls.quat_to_rotmat(ref), 0)
            # 幾乎反向看向 -X 時，先保留已經對準的參考姿態。
            if cls.vec_dist(axis, xref) < 1e-8:
                return list(ref)
        base = cls.compute_aim_quaternion(pos, marker, ref)
        if ref is None:
            return base
        if min(math.hypot(cls.vec_dot(q[:3], axis), q[3]) for q in (ref, base)) < 1e-7:
            return base
        half = cls.roll_delta(ref, base, axis) * 0.5
        correction = cls.vec_scale(axis, math.sin(half)) + [math.cos(half)]
        return cls.quat_normalize(cls.quat_mul(correction, base))


M = Math3D

def coordinates(values, n):
    if (not isinstance(values, (list, tuple)) or len(values) != n
            or any(isinstance(v, bool) for v in values)):
        raise ValueError('invalid vector length or type')
    v = [float(x) for x in values]
    if not all(math.isfinite(x) and abs(x) < 100 for x in v):
        raise ValueError('invalid coordinates')
    if n == 4:
        if sum(x*x for x in v) < 1e-10:
            raise ValueError('invalid quaternion')
        return M.quat_normalize(v)
    return v


def inside(p):
    return all(lo - 1e-7 <= x <= hi + 1e-7 for x, lo, hi in zip(p, LOW, HIGH))


def number(x):
    if isinstance(x, bool) or int(x) != float(x):
        raise ValueError('integer expected')
    return int(x)


def bands(raw, field):
    if raw is None or raw == []:
        return ()
    out = []
    for b in raw:
        threshold = float(b[field])
        level = number(b['level'])
        if level not in (1, 2, 3) or not 0.0 < threshold <= (180 if field == 'angle' else 2):
            raise ValueError('invalid band')
        out.append((threshold, level))
    return tuple(sorted(out))


def aim_at(cp, p, previous):
    if not cp['requires_attitude']:
        return list(previous)
    if not cp['centering_bands']:
        return list(cp['ref_quat'])
    return M.aim(p, cp['marker_pos'], cp['ref_quat'])


class CheckpointParser:
    @staticmethod
    def parse_payload(raw, course='regular'):
        data = json.loads(raw)
        if course not in ('regular', 'beginner') or not isinstance(data, dict):
            raise ValueError('bad course or payload')
        items = data.get('checkpoints', data.get('Checkpoints'))
        if not isinstance(items, list) or not 1 <= len(items) <= 12:
            raise ValueError('invalid checkpoint list')
        if number(data.get('checkpoint_count', len(items))) != len(items):
            raise ValueError('incomplete checkpoint list')
        goal = data.get('goalpoint_id')
        if goal is None:
            goal = (data.get('Goal') or data.get('goal') or {}).get('checkpoint_id')
        goal = number(goal)
        points, seen = [], set()
        for item in items:
            cid = number(item.get('checkpoint_id', item.get('checkpointid', item.get('id'))))
            if cid in seen or not 1 <= cid <= 12:
                raise ValueError('duplicate or unknown checkpoint')
            seen.add(cid)
            p = coordinates(item['position'], 3)
            if not inside(p):
                raise ValueError('CP%d outside safe area' % cid)
            radii = bands(item.get('score_bands', item.get('bands')), 'radius')
            if not radii:
                raise ValueError('missing position bands')
            # Beginner 也可能收到完整 attitude，不能只靠 JSON 猜組別。
            att = (item.get('attitude') or {}) if course == 'regular' else {}
            center = bands(att.get('centering_bands'), 'angle')
            roll = bands(att.get('roll_bands'), 'angle')
            ref = coordinates(att['quaternion'], 4) if roll or center else None
            marker = (item.get('marker_pose') or {}).get('position')
            if marker is None:
                marker = KNOWN_AR_MARKERS[cid]['position']
            marker = coordinates(marker, 3)
            if (center or roll) and M.vec_dist(marker, p) <= CAMERA_OFFSET_BODY[0]:
                raise ValueError('marker too close')
            cp = dict(checkpoint_id=cid, position=p, marker_pos=marker, ref_quat=ref,
                      score_bands=radii, centering_bands=center, roll_bands=roll,
                      requires_attitude=bool(center or roll), is_goal=cid == goal)
            cp['aim_quat'] = aim_at(cp, p, DEFAULT_START_QUAT)
            points.append(cp)
        if goal not in seen:
            raise ValueError('goal not found in payload')
        return dict(checkpoints=points, goalpoint_id=goal)


def classify(value, thresholds):
    for limit, level in thresholds:
        if value <= limit:
            return level
    return 0 if thresholds else 3


Assessment = namedtuple('Assessment', 'level distance center roll margin optical')


def evaluate(p, q, cp):
    distance = M.vec_dist(p, cp['position'])
    center = roll = optical = 0.0
    if cp['requires_attitude']:
        axis = M.vec_sub(cp['marker_pos'], p)
        front = M.rotmat_col(M.quat_to_rotmat(q), 0)
        center = M.angle_between_vecs_deg(front, axis)
        optical = M.angle_between_vecs_deg(front, M.vec_sub(axis, M.vec_scale(front, CAMERA_OFFSET_BODY[0])))
        roll = abs(math.degrees(M.roll_delta(q, cp['ref_quat'], M.vec_unit(axis))))
        if M.vec_norm(axis) < 1e-7:
            center = optical = 180.0
    # 評分看機體至標記的夾角。鏡頭前移 14 cm 的光學夾角另作保險。
    terms = [(distance, cp['score_bands']), (center, cp['centering_bands']), (roll, cp['roll_bands'])]
    level = min(classify(value, limits) for value, limits in terms)
    ratio = max(value / limits[0][0] for value, limits in terms if limits)
    if cp['centering_bands']:
        ratio = max(ratio, optical / cp['centering_bands'][0][0])
    return Assessment(level, distance, center, roll, ratio, optical)

class TspRoutePlanner:
    """沿用原本的梯形速度模型。每趟以實際飛行秒數修正平移和旋轉的成本。"""
    V_MAX_MPS = 0.135
    A_MAX_MPS2 = 0.0125
    OMEGA_MAX_RPS = 0.35
    ALPHA_MAX_RPS2 = 0.15
    STOP_OVERHEAD_SEC = 1.7

    def __init__(self):
        self.linear, self.angular = 1.0, 1.04
        self.samples = 0
        self.dense = False
        self.drift_alert = False

    @staticmethod
    def _trapezoid_time(d, v, a):
        if d <= 1e-6:
            return 0.0
        return 2 * math.sqrt(d / a) if d < v*v/a else d/v + v/a

    def components(self, a, qa, b, qb, rotation=True):
        t = self._trapezoid_time(M.vec_dist(a, b), self.V_MAX_MPS, self.A_MAX_MPS2)
        r = self._trapezoid_time(M.quat_angle_rad(qa, qb), self.OMEGA_MAX_RPS,
                                 self.ALPHA_MAX_RPS2) if rotation else 0.0
        # Short translations with near-opposite attitudes can have a long
        # rotation tail. Smooth cap avoids a discontinuity in route cost.
        if rotation:
            turn = M.clamp((M.quat_angle_rad(qa, qb)-1.95)/0.65, 0., 1.)
            near = M.clamp((1.45-M.vec_dist(a,b))/0.50, 0., 1.)
            r += 4.0*turn*near
        return t, r

    def estimate_leg_time_sec(self, pos_a, quat_a, pos_b, quat_b, consider_rotation=True):
        t, r = self.components(pos_a, quat_a, pos_b, quat_b, consider_rotation)
        return self.linear*t + self.angular*r + self.STOP_OVERHEAD_SEC

    def observe(self, p, q, target, elapsed):
        # 只學習一次就成功的主航段。限制單次修正幅度，避免某次異常污染剩下所有路段。
        t, r = self.components(p, q, *target)
        if not 1.0 < elapsed < 120.0 or t + r < 3:
            return
        expected = self.linear*t + self.angular*r + self.STOP_OVERHEAD_SEC
        residual = M.clamp(elapsed - expected, -0.55*expected, 0.75*expected)
        gain = (0.24 if self.samples < 3 else 0.18) * residual / (t*t + r*r + 10)
        self.linear = M.clamp(self.linear + t*gain, 0.76, 1.35)
        self.angular = M.clamp(self.angular + r*gain, 0.70, 1.45)
        self.samples += 1

    def cost(self, a, b):
        return self.estimate_leg_time_sec(a[0], a[1], b[0], b[1])

    def plan_optimal_route(self, start_pos, start_quat, checkpoints, goalpoint_id, subsets=False):
        """求解固定起點、巡訪全部非終點檢查點、最終抵達 GoalPoint 之全域最低成本順序。"""
        if not checkpoints:
            return []

        goal_cps = [cp for cp in checkpoints if cp['checkpoint_id'] == goalpoint_id]
        inter_cps = [cp for cp in checkpoints if cp['checkpoint_id'] != goalpoint_id]
        goal_cp = goal_cps[0] if goal_cps else None

        m = len(inter_cps)
        if m == 0:
            return [goal_cp] if goal_cp is not None else []

        if m > 11 or goal_cp is None:
            raise ValueError('invalid route size or goal')

        inf = 1e18
        full_mask = (1 << m) - 1
        dp = [[inf] * m for _ in range(1 << m)]
        parent = [[-1] * m for _ in range(1 << m)]

        for i in range(m):
            cp_i = inter_cps[i]
            dp[1 << i][i] = self.estimate_leg_time_sec(
                start_pos, start_quat,
                cp_i['position'], cp_i['aim_quat'],
                consider_rotation=cp_i['requires_attitude'],
            )

        cost_matrix = [[0.0] * m for _ in range(m)]
        for i in range(m):
            for j in range(m):
                if i != j:
                    cost_matrix[i][j] = self.estimate_leg_time_sec(
                        inter_cps[i]['position'], inter_cps[i]['aim_quat'],
                        inter_cps[j]['position'], inter_cps[j]['aim_quat'],
                        consider_rotation=inter_cps[j]['requires_attitude'],
                    )

                    # Modest route preference only, not extra time in the return reserve.
                    if self.dense and (inter_cps[i]['checkpoint_id'], inter_cps[j]['checkpoint_id']) == (8, 10):
                        cost_matrix[i][j] += 5.0

        for mask in range(1, full_mask + 1):
            row = dp[mask]
            for last in range(m):
                if not (mask & (1 << last)):
                    continue
                curr_cost = row[last]
                if curr_cost >= inf:
                    continue
                rem = full_mask ^ mask
                nxt = 0
                while rem:
                    if rem & 1:
                        nxt_mask = mask | (1 << nxt)
                        cand = curr_cost + cost_matrix[last][nxt]
                        if cand < dp[nxt_mask][nxt]:
                            dp[nxt_mask][nxt] = cand
                            parent[nxt_mask][nxt] = last
                    rem >>= 1
                    nxt += 1

        back = [self.cost((cp['position'],cp['aim_quat']),
                          (goal_cp['position'],goal_cp['aim_quat']))
                if goal_cp['requires_attitude'] else self.estimate_leg_time_sec(
                    cp['position'],cp['aim_quat'],goal_cp['position'],goal_cp['aim_quat'],False)
                for cp in inter_cps]

        def route(mask, last):
            path = []
            while last != -1:
                path.append(inter_cps[last])
                mask, last = mask ^ (1 << last), parent[mask][last]
            return path[::-1] + [goal_cp]

        if not subsets:
            return route(full_mask,min(range(m),key=lambda i:dp[full_mask][i]+back[i]))
        # Reuse Held-Karp states for every subset, including the cost to CP12.
        groups = {}
        for mask in range(1,full_mask+1):
            cost,last = min((dp[mask][i]+back[i],i) for i in range(m) if mask & (1<<i))
            groups.setdefault(bin(mask).count('1'),[]).append((cost,mask,last))
        return [route(mask,last) for k in sorted(groups,reverse=True)
                for _,mask,last in sorted(groups[k])[:2]]

    @staticmethod
    def goal_pose(cp, current):
        """當視線接近 -X 時，降低姿態小擾動對 roll 的放大效應。"""
        p = cp['position']
        q = aim_at(cp, p, current)
        if not cp['roll_bands'] or not cp['centering_bands']:
            return p, q
        ray = M.vec_sub(cp['marker_pos'], p)
        axis = M.vec_unit(ray)
        projection = M.vec_dot(q[:3], axis)
        sensitivity = math.hypot(projection, q[3])
        if sensitivity >= 0.16 or M.quat_angle_rad(q, cp['ref_quat']) > 1e-5:
            return p, q
        # 固定參考姿態，沿視線的切平面微調位置，增大 twist 投影的長度。
        # 同時限制實際光學視角、位置半徑和安全區，保留至少一半 Lv3 餘裕。
        tangent = M.vec_unit(M.vec_sub(q[:3], M.vec_scale(axis, projection)))
        optical_limit = math.radians(cp['centering_bands'][0][0]*0.40)
        step = min(0.025, cp['score_bands'][0][0]*0.28,
                   (M.vec_norm(ray)-CAMERA_OFFSET_BODY[0])*math.tan(optical_limit))
        if step < 0.002:
            return p, q
        shift = M.vec_scale(tangent, -step if projection > 0.0 else step)
        x = [M.clamp(v+d, lo, hi) for v,d,lo,hi in zip(p, shift, LOW, HIGH)]
        new_axis = M.vec_unit(M.vec_sub(cp['marker_pos'], x))
        quality = math.hypot(M.vec_dot(q[:3], new_axis), q[3])
        predicted = evaluate(x, q, cp)
        if quality > sensitivity + 0.002 and predicted.level == 3 and predicted.margin < 0.50:
            return x, q
        return p, q

    def _candidates(self, cp, a, b):
        """非終點只在 Lv3 內小幅縮短轉角，終點優先保留穩定度。"""
        p, q = cp['position'], cp['aim_quat']
        if cp['is_goal']:
            yield self.goal_pose(cp, q)
            return
        yield p, q
        if cp['score_bands'][0][1] != 3:
            return
        if cp['requires_attitude']:
            ray = M.vec_unit(M.vec_sub(cp['marker_pos'], p))
            if math.hypot(M.vec_dot(q[:3], ray), q[3]) < 0.38:
                return
        # For well-conditioned views try small body-axis rolls. The DP
        # charges both incoming and outgoing turns, not just the next turn.
        if cp['requires_attitude'] and cp['roll_bands']:
            half = math.radians(min(4.0, 0.28*cp['roll_bands'][0][0]))/2
            for sign in (-1, 1):
                alt = M.quat_mul(q, [sign*math.sin(half), 0, 0, math.cos(half)])
                ev = evaluate(p, alt, cp)
                if ev.level == 3 and ev.margin < 0.36:
                    yield p, alt
        radius = cp['score_bands'][0][0]
        step = min(0.035 if cp['requires_attitude'] else 0.045, 0.40*radius)
        if self.dense:
            step = min(step, 0.014, radius*0.18)
        u = M.vec_unit(M.vec_sub(a, p))
        v = M.vec_unit(M.vec_sub(b, p))
        directions = [M.vec_unit(M.vec_add(u, v)), u, v]
        if cp['requires_attitude']:
            directions.extend([ray, M.vec_scale(ray, -1.0)])
        for direction in directions:
            x = M.vec_add(p, M.vec_scale(direction, step))
            if not inside(x) or not 0.35 <= x[0] <= 6.90:
                continue
            if cp['requires_attitude'] and M.vec_dist(x, cp['marker_pos']) < 0.40:
                continue
            orient = aim_at(cp, x, q)
            # 不為節省距離而引入大角度的姿態變化。
            if M.quat_angle_rad(orient, q) > math.radians(7):
                continue
            estimate = evaluate(x, orient, cp)
            if estimate.level == 3 and estimate.margin < 0.48:
                yield x, orient

    def hard_options(self, cp, a, b, prev_q, next_q):
        yield from self._candidates(cp, a, b)
        if not self.dense or cp['is_goal'] or not cp['centering_bands']:
            return
        p, q = cp['position'], cp['aim_quat']
        axis = M.vec_unit(M.vec_sub(cp['marker_pos'], p))
        if math.hypot(M.vec_dot(q[:3], axis), q[3]) < 0.38:
            return
        u, v = [M.vec_unit(M.vec_sub(x, p)) for x in (a,b)]
        bis = M.vec_unit(M.vec_add(u,v))
        # Following a large tracking error, keep the next approach conservative.
        if self.drift_alert and M.vec_dist(p,a) > 0.75:
            return
        radius = min(0.104, 0.53*cp['score_bands'][0][0])
        # Project the marker onto the shared viewing ray. Both endpoints
        # independently verify the exact same orientation against their bands.
        for other in (prev_q, next_q):
            delta = M.quat_angle_rad(q,other)
            if not math.radians(2) < delta < math.radians(35):
                continue
            other = M.quat_align_hemisphere(other,q)
            for ratio in (0.0,0.5,1.0):
                shared = M.quat_normalize([(1-ratio)*x+ratio*y for x,y in zip(q,other)])
                front = M.quat_rotate_vec(shared,[1.,0.,0.])
                ray = M.vec_sub(cp['marker_pos'],p)
                shift = M.vec_sub(ray,M.vec_scale(front,M.vec_dot(front,ray)))
                shift = M.vec_scale(shift,min(1.,radius/max(1e-8,M.vec_norm(shift))))
                x = M.vec_add(p,shift)
                if not inside(x) or not 0.35 <= x[0] <= 6.9 or M.vec_dist(x,cp['marker_pos']) < .40:
                    continue
                grade = evaluate(x,shared,cp)
                if grade.level == 3 and grade.margin <= .55:
                    yield x,shared
        for direction in (bis, u, v, M.vec_scale(axis,-1.), M.vec_scale(bis,0.55)):
            pos = M.vec_add(p,M.vec_scale(direction,radius))
            if not inside(pos) or not 0.35 <= pos[0] <= 6.9:
                continue
            if M.vec_dist(pos,cp['marker_pos']) < 0.4:
                continue
            orient = aim_at(cp,pos,q)
            if M.quat_angle_rad(q,orient) > math.radians(18):
                continue
            ev = evaluate(pos,orient,cp)
            if ev.level != 3 or ev.margin > 0.55:
                continue
            yield pos,orient
            for ref in (prev_q,next_q):
                # Rotate up to three degrees toward the adjacent attitude.
                ref = M.quat_align_hemisphere(ref,orient)
                angle = M.quat_angle_rad(orient,ref)
                if angle < 1e-6:
                    continue
                f = min(1.,math.radians(3)/angle)
                alt = M.quat_normalize([(1-f)*x+f*y for x,y in zip(orient,ref)])
                score = evaluate(pos,alt,cp)
                if score.level == 3 and score.margin <= 0.55:
                    yield pos,alt

    @staticmethod
    def goal_only(left, direct, outbound, back):
        # Do not start a leg that would be cancelled by the return reserve.
        margin = FINISH_RESERVE + 2*JUDGE_RESERVE
        return (left < direct*1.12 + 7 and left < outbound + back + margin) or (
            left < outbound + back + margin)

    def last_chance(self, here, home, cp, left):
        # Only after the usual full-precision route would skip the final CP.
        if not self.dense or cp['is_goal'] or not cp['centering_bands']:
            return None
        p = cp['position']
        u,v = [M.vec_unit(M.vec_sub(x[0],p)) for x in (here,home)]
        options = []
        for axis in (u,v,M.vec_unit(M.vec_add(u,v))):
            for fraction in (0.72,1.1,1.35):
                x = M.vec_add(p,M.vec_scale(axis,min(.27,cp['score_bands'][0][0]*fraction)))
                if not inside(x) or not .35 <= x[0] <= 6.9 or M.vec_dist(x,cp['marker_pos']) < .42:
                    continue
                q = aim_at(cp,x,here[1])
                if M.quat_angle_rad(q,cp['aim_quat']) > math.radians(32):
                    continue
                for orient in (q,here[1],home[1]):
                    ev = evaluate(x,orient,cp)
                    if ev.level < 2 or ev.margin > 1.4:
                        continue
                    stop = x,orient
                    out,back = self.cost(here,stop),self.cost(stop,home)
                    # Only the final pair may use the smaller reporting cushion.
                    if (out+back+3.55 <= left and out+back*.93+5.0 <= left
                            and left >= self.cost(here,home)*1.12+7):
                        options.append((-ev.level,out+back,stop))
        return min(options,key=lambda row:row[:2])[2] if options else None

    def reduce_turns(self, here, plan, left, full):
        """Jointly select attitudes, charging both adjacent legs for every change."""
        order, targets, legs = plan
        n = len(order)
        if n < 2 or self.drift_alert:
            return plan,0
        tight = full and left-sum(legs)-1.35*n < 8.
        # Keep the original target as an option at every stop. CP12 is fixed.
        states = [(0.,here,[],0)]
        for i,cp in enumerate(order):
            x,q = targets[i]
            choices = [(targets[i],0)]
            if i<n-1 and cp['centering_bands'] and cp['roll_bands']:
                prev = targets[i-1] if i else here
                following = targets[i+1]
                # Include a bisector for the incoming and outgoing sight lines.
                bisector = M.quat_normalize([a+b for a,b in zip(
                    prev[1],M.quat_align_hemisphere(following[1],prev[1]))])
                for ref in (following[1],prev[1],bisector):
                    ref = M.quat_align_hemisphere(ref,q)
                    angle = math.degrees(M.quat_angle_rad(q,ref))
                    if angle < 1.:
                        continue
                    for deg in (2.,5.,8.,12.,18.,25.):
                        f = min(1.,deg/angle)
                        alt = M.quat_normalize([(1-f)*a+f*b for a,b in zip(q,ref)])
                        front = M.quat_rotate_vec(alt,[1.,0.,0.])
                        ray = M.vec_sub(cp['marker_pos'],x)
                        shift = M.vec_sub(ray,M.vec_scale(front,M.vec_dot(front,ray)))
                        step = min(.10 if tight else .045,M.vec_norm(shift))
                        pos = M.vec_add(x,M.vec_scale(shift,step/max(1e-8,M.vec_norm(shift))))
                        for point in (x,pos):
                            if not inside(point) or not .35<=point[0]<=6.9 or M.vec_dist(point,cp['marker_pos'])<.4:
                                continue
                            ev = evaluate(point,alt,cp)
                            if ev.level<2:
                                continue
                            level = 3 if ev.margin<=.72 else 2
                            if level==2:
                                if not tight or any(val>.78*max((r for r,l in bands if l>=2),default=0.)
                                    for val,bands in [(ev.distance,cp['score_bands']),
                                        (max(ev.center,ev.optical),cp['centering_bands']),
                                        (ev.roll,cp['roll_bands'])]):
                                    continue
                            choices.append(((point,alt),2 if level==2 else 0))
                        if f>=1.:
                            break
            updated = []
            for stop,loss in choices:
                best = None
                for value,last,path,spent in states:
                    t,r = self.components(*last,*stop)
                    # A small requested turn can be ignored by the controller.
                    angle = math.degrees(M.quat_angle_rad(last[1],stop[1]))
                    stall = .65 if 5.<angle<18. else 0.
                    price = value+self.linear*t+1.24*self.angular*r+.35*max(0.,r-.55*t)+stall+.68*loss
                    if i+1<n:
                        # Avoid deferring large turns to a short approach.
                        nt,nr = self.components(*stop,*targets[i+1])
                        price += .22*max(0.,nr-.45*nt)
                    if best is None or price<best[0]:
                        best = price,stop,path+[stop],spent+loss
                updated.append(best)
            states = updated
        _,_,path,loss = min(states,key=lambda v:v[0])
        times = [self.cost(a,b) for a,b in zip([here]+path,path)]
        def rotation(stops):
            return sum(self.components(*a,*b)[1] for a,b in zip([here]+stops,stops))
        saved = rotation(targets)-rotation(path)
        if sum(times)>=sum(legs) or saved<=0:
            return plan,0
        rospy.loginfo('R17 predicted rotation saved=%.2f ETA saved=%.2f risk=%d',
                      saved,sum(legs)-sum(times),loss)
        return (order,path,times),loss

    def score_plan(self, here, pending, goal, left, passed, total, previous):
        # Only commit to the first stop. Omitted stops stay eligible next round.
        for cp in pending:
            if not cp['requires_attitude']:
                cp['aim_quat'] = list(here[1])
        end = next(c for c in pending if c['is_goal'])
        routes = [[end]]
        if len(pending)>1:
            routes.extend(self.plan_optimal_route(here[0],here[1],pending,goal,True))
        best, details, sweep = None, {}, None
        for path in routes:
            plan = self.refine(here[0],here[1],path)
            order,targets,legs = plan
            n = len(order)
            ids = [c['checkpoint_id'] for c in order]
            # Small planning penalty for excursions seen in HARD logs.
            risk = sum({(8,10):5.,(10,8):3.,(8,9):2.,(9,6):2.}.get(pair,0.)
                       for pair in zip([previous]+ids,ids))
            full = passed+n == total
            loss = 0
            free = left-sum(legs)-1.35*n
            if full:
                sweep = ids
                if n>1:
                    plan,loss = self.reduce_turns(here,plan,left,True)
                    order,targets,legs = plan
                    free = left-sum(legs)-1.35*n
            guard = FINISH_RESERVE + min(7.,.025*sum(legs))
            if full and n>1:
                guard = 8.0
            if n>1 and free<guard:
                continue
            # HARD 1.3 awards 30 only for a complete route including CP12.
            base = 9.8*(passed+n)-loss
            confidence = max(.0,min(1.,.60+(free-risk)/max(12.,n*2.5)))
            score = (base+(30.*confidence if full else 0.))*(1.+max(0.,free-risk)/MISSION_TIME_LIMIT_SEC)
            # Within model noise prefer the extra checkpoint.
            # A shared prefix keeps options open while measuring real speed.
            shared = 0
            for i,j in zip(ids,sweep or []):
                if i!=j:
                    break
                shared += 1
            key = (score + 0.45*n + 0.32*min(shared,3),n,free)
            details[n] = max(details.get(n,0.),round(score,2))
            if best is None or key>best[0]:
                best = key,plan,free
        rospy.loginfo('R17 candidates by remaining count=%s selected reserve=%.2f',
                      details,best[2])
        chosen = best[1]
        if passed+len(chosen[0])<total:
            chosen,_ = self.reduce_turns(here,chosen,left,False)
        return chosen

    def fallback(self, here, home, order, targets, left):
        options = []
        for cp, target in zip(order[:-1], targets[:-1]):
            out = self.cost(here, target)
            back = self.cost(target, home)
            if out + back + FINISH_RESERVE + 2*JUDGE_RESERVE + 2 <= left:
                options.append((out+back, cp, target))
        if options:
            _, cp, target = min(options, key=lambda x:x[0])
            return cp, target
        return order[-1], home

    def plan(self, p, q, remaining, goal):
        for cp in remaining:
            if not cp['requires_attitude']:
                cp['aim_quat'] = list(q)
        order = self.plan_optimal_route(p, q, remaining, goal)
        return self.refine(p,q,order)

    def refine(self,p,q,order):
        # 第二次動態規劃：固定順序，聯合選擇每個停留位置，不讓單段捷徑拖慢下一段。
        states = [(0.0, (p, q), [])]
        for i, cp in enumerate(order):
            a = order[i-1]['position'] if i else p
            b = order[i+1]['position'] if i+1 < len(order) else cp['position']
            new, holds = [], []
            for k, candidate in enumerate(self.hard_options(
                    cp, a, b, order[i-1]['aim_quat'] if i else q,
                    order[i+1]['aim_quat'] if i+1 < len(order) else q)):
                price, path = min(((s + self.cost(prev, candidate), path)
                                   for s, prev, path in states), key=lambda entry: entry[0])
                new.append((price + (0.045 if k else 0), candidate, path + [candidate]))
            if self.dense and not cp['is_goal'] and cp['centering_bands']:
                # Only reuse a real incoming attitude when the view is valid.
                for price, prev, path in states:
                    if M.quat_angle_rad(prev[1], cp['aim_quat']) > 0.42:
                        continue
                    choices = []
                    for pos in dict.fromkeys(tuple(node[1][0]) for node in new):
                        pos = list(pos)
                        ev = evaluate(pos,prev[1],cp)
                        if ev.level == 3 and ev.margin < 0.50:
                            hold = (pos,prev[1])
                            choices.append((price+self.cost(prev,hold),hold,path+[hold]))
                    if choices:
                        new_hold = min(choices,key=lambda z:z[0])
                        holds.append(new_hold)
                new.extend(holds)
            states = new
        targets = min(states, key=lambda s: s[0])[2]
        legs = [self.cost(x, y) for x, y in zip([(p, q)] + targets, targets)]
        return order, targets, legs

class ArucoDetector(object):

    def __init__(self):
        self.available = bool(cv2 is not None and np is not None and _HAS_ARUCO)
        self._dict = None
        self._params = None
        if self.available:
            try:
                cv2.setNumThreads(1)
                if hasattr(cv2.aruco, 'Dictionary_get'):
                    self._dict = cv2.aruco.Dictionary_get(cv2.aruco.DICT_4X4_50)
                else:
                    self._dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
                if hasattr(cv2.aruco, 'DetectorParameters_create'):
                    self._params = cv2.aruco.DetectorParameters_create()
                else:
                    self._params = cv2.aruco.DetectorParameters()
            except Exception:
                self.available = False

    @staticmethod
    def decode_ros_image_to_gray(img_msg):
        """直接以 NumPy 解析 sensor_msgs/Image 為灰階影像，避免 Python 3 cv_bridge ABI 衝突。"""
        if np is None or cv2 is None or img_msg is None:
            return None
        h = int(img_msg.height)
        w = int(img_msg.width)
        step = int(img_msg.step)
        enc = (img_msg.encoding or '').lower()
        if h <= 0 or w <= 0 or step <= 0 or not img_msg.data:
            return None

        raw = np.frombuffer(img_msg.data, dtype=np.uint8)
        if raw.size < h * step:
            return None
        rows = raw[:h * step].reshape((h, step))

        if enc in ('mono8', '8uc1') and step >= w:
            return np.ascontiguousarray(rows[:, :w])
        if enc in ('mono16', '16uc1') and step >= w * 2:
            pixels = np.ascontiguousarray(rows[:, :w * 2]).reshape(h, w, 2)
            dtype = np.dtype('>u2' if img_msg.is_bigendian else '<u2')
            return (pixels.view(dtype).reshape(h, w) >> 8).astype(np.uint8)
        if enc in ('bgr8', '8uc3') and step >= w * 3:
            bgr = rows[:, :w * 3].reshape((h, w, 3))
            return cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
        if enc == 'rgb8' and step >= w * 3:
            rgb = rows[:, :w * 3].reshape((h, w, 3))
            return cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY)
        if enc in ('bgra8', '8uc4') and step >= w * 4:
            bgra = rows[:, :w * 4].reshape((h, w, 4))
            return cv2.cvtColor(bgra, cv2.COLOR_BGRA2GRAY)
        if enc == 'rgba8' and step >= w * 4:
            rgba = rows[:, :w * 4].reshape((h, w, 4))
            return cv2.cvtColor(rgba, cv2.COLOR_RGBA2GRAY)
        if enc == 'bayer_rggb8' and step >= w:
            bayer = np.ascontiguousarray(rows[:, :w])
            return cv2.cvtColor(bayer, cv2.COLOR_BayerBG2GRAY)
        return None

    def detect_marker(self, img_msg, cam_info_msg, target_marker_id):
        if not self.available or img_msg is None or cam_info_msg is None:
            return None

        gray = self.decode_ros_image_to_gray(img_msg)
        if gray is None:
            return None

        K_raw = list(cam_info_msg.K)
        if not all(math.isfinite(v) for v in K_raw) or len(K_raw) != 9 or K_raw[0] <= 0.0 or K_raw[4] <= 0.0:
            return None

        K = np.array(K_raw, dtype=np.float64).reshape((3, 3))
        if cam_info_msg.width > 0 and cam_info_msg.height > 0:
            sx = float(gray.shape[1]) / float(cam_info_msg.width)
            sy = float(gray.shape[0]) / float(cam_info_msg.height)
            if abs(sx - 1.0) > 1e-3 or abs(sy - 1.0) > 1e-3:
                K[0, 0] *= sx
                K[0, 2] *= sx
                K[1, 1] *= sy
                K[1, 2] *= sy

        D_raw = list(cam_info_msg.D) if cam_info_msg.D else [0.0, 0.0, 0.0, 0.0, 0.0]
        D = np.array(D_raw, dtype=np.float64)

        if hasattr(cv2.aruco, 'detectMarkers'):
            detect_ret = cv2.aruco.detectMarkers(gray, self._dict, parameters=self._params)
        else:
            detect_ret = cv2.aruco.ArucoDetector(self._dict, self._params).detectMarkers(gray)
        corners, ids = detect_ret[0], detect_ret[1]
        if ids is None or len(ids) == 0:
            return None

        ids_flat = [int(x) for x in ids.flatten()]
        selected_idx = None
        for idx, mid in enumerate(ids_flat):
            if mid == target_marker_id:
                selected_idx = idx
                break
        if selected_idx is None:
            return None

        target_corners = [corners[selected_idx]]
        if hasattr(cv2.aruco, 'estimatePoseSingleMarkers'):
            pose_ret = cv2.aruco.estimatePoseSingleMarkers(target_corners, ARUCO_MARKER_LENGTH_M, K, D)
            tvec = pose_ret[1][0][0]
        else:
            half = ARUCO_MARKER_LENGTH_M / 2.0
            object_points = np.array(
                [[-half, half, 0], [half, half, 0], [half, -half, 0], [-half, -half, 0]],
                dtype=np.float64,
            )
            ok, _, tvec = cv2.solvePnP(
                object_points, target_corners[0].reshape(4, 2), K, D, flags=getattr(cv2, 'SOLVEPNP_IPPE_SQUARE', cv2.SOLVEPNP_ITERATIVE)
            )
            if not ok:
                return None
            tvec = tvec.reshape(3)

        xc, yc, zc = float(tvec[0]), float(tvec[1]), float(tvec[2])
        if not all(math.isfinite(v) for v in (xc, yc, zc)) or zc <= 0.05 or zc > 3.0:
            return None

        center_angle_deg = math.degrees(math.atan2(math.sqrt(xc * xc + yc * yc), zc))
        marker_in_body = [
            CAMERA_OFFSET_BODY[0] + zc,
            CAMERA_OFFSET_BODY[1] - xc,
            CAMERA_OFFSET_BODY[2] - yc,
        ]
        dist_m = math.sqrt(xc * xc + yc * yc + zc * zc)
        return {
            'marker_id': target_marker_id,
            'center_angle_deg': center_angle_deg,
            'marker_in_body': marker_in_body,
            'distance_m': dist_m,
        }

class Interrupted(RuntimeError):
    """取消未確認、時鐘失效或接獲停止指令，整趟中止。"""


class TimedOut(RuntimeError):
    pass


def clock():
    return rospy.Time.now().to_sec()


def timestamp(header, now):
    try:
        stamp = float(header.stamp.to_sec())
        return stamp if stamp > 0.0 and math.isfinite(stamp) else now
    except (AttributeError, TypeError, ValueError):
        return now


def worker(fn):
    """用牆鐘監督 ROS 呼叫，模擬時鐘凍結時主執行緒仍可取消。"""
    done, result = threading.Event(), []

    def run():
        try:
            result.append((True, fn()))
        except Exception as exc:
            result.append((False, exc))
        finally:
            done.set()

    threading.Thread(target=run, daemon=True).start()
    return done, result


class Active:
    def __init__(self, client, label):
        self.client = client
        self.label = label
        self.cancelled = False
        self.done = threading.Event()
        self.confirmed = False
        self.result = None
        self.status = None

    def watch(self):
        # wait_for_result 確認 ActionClient 已完成轉換，不能只看狀態碼。
        try:
            if self.client.wait_for_result(rospy.Duration(360.0)):
                self.status = self.client.get_state()
                self.result = self.client.get_result()
                # PREEMPTED, SUCCEEDED, ABORTED, REJECTED, RECALLED
                self.confirmed = self.status in (2, 3, 4, 5, 8)
        except Exception as exc:
            rospy.logerr('Waiting for %s failed: %s', self.label, exc)
        finally:
            self.done.set()


Nav = namedtuple('Nav', 't p q speed spin velocity omega')
Nav.__new__.__defaults__ = (None,None)


class MissionIO:
    def __init__(self, course, command, checkpoint, start, finish, fetch):
        if rospy is None:
            raise RuntimeError('ROS messages not available')
        self.course = course
        self.command, self.judge = command, checkpoint
        self.start, self.finish, self.fetch = start, finish, fetch
        self.lock = threading.Lock()
        self.sensors = threading.Lock()
        self.halt = threading.Event()
        self.active = None
        self.vision_slow = False
        self.start_time = None
        self.latest = None
        self.sync_disabled = False
        self.return_now = False
        self.stop_pending = False
        self.mode = None
        self.last_output = None
        self.mode_since = None
        self.thrust = rospy.Publisher('/ctl/wrench',WrenchStamped,queue_size=1)
        self.frames = []
        self.calibration = None
        self.planner = TspRoutePlanner()
        self.subs = [rospy.Subscriber('/sensor_fusion/navigation', Navigation, self._nav, queue_size=1)]
        from ib2_msgs.msg import CtlStatus
        self.subs.append(rospy.Subscriber('/ctl/wrench',WrenchStamped,self._output,queue_size=1))
        self.subs.append(rospy.Subscriber('/ctl/status',CtlStatus,self._mode,queue_size=1))
        if course == 'regular':
            load_vision()
        self.camera = ArucoDetector() if course == 'regular' else None
        if self.camera and self.camera.available:
            self.subs.extend([
                rospy.Subscriber('/camera_main/camera_info', CameraInfo, self._info, queue_size=1),
                rospy.Subscriber('/camera_main/image_raw', Image, self._image, queue_size=1, buff_size=2**24)
            ])
        rospy.loginfo('[%s] course=%s aruco=%s', APP_VERSION, course, bool(self.camera and self.camera.available))

    def _output(self, data):
        # Only examine the quiet window BEFORE our first wrench.
        self.last_output = clock()

    def _mode(self, data):
        now = clock()
        if self.mode is None or self.mode[1]!=data.type.type or now-self.mode[0]>.30:
            self.mode_since = now
        self.mode = (now,data.type.type)

    def _nav(self, data):
        try:
            t = timestamp(data.pose.header, clock())
            pos, ori = data.pose.pose.position, data.pose.pose.orientation
            p = coordinates([pos.x, pos.y, pos.z], 3)
            q = coordinates([ori.x, ori.y, ori.z, ori.w], 4)
            v, w = data.twist.linear, data.twist.angular
            speed, spin = [M.vec_norm(coordinates([x.x, x.y, x.z], 3)) for x in (v, w)]
            if t - clock() > 0.10 or speed > 2.0 or spin > 5.0:
                return
            with self.sensors:
                if self.latest is None or t > self.latest.t:
                    self.latest = Nav(t,p,q,speed,spin,[v.x,v.y,v.z],[w.x,w.y,w.z])
        except (TypeError, ValueError, AttributeError, OverflowError):
            return

    def _info(self, data):
        with self.sensors:
            self.calibration = data

    def _image(self, data):
        with self.sensors:
            self.frames = self.frames[-2:] + [(timestamp(data.header, clock()), data)]

    def nav(self):
        with self.sensors:
            item = self.latest
        if item is not None and -0.10 <= clock() - item.t <= NAV_MAX_AGE:
            return item
        return None

    def read_marker(self, cp, sample):
        if self.vision_slow or not self.camera or not self.camera.available or not cp['centering_bands']:
            return None
        with self.sensors:
            frames, info = self.frames, self.calibration
        now = clock()
        frame = min((f for f in frames if -0.05 <= now-f[0] < 0.40),
                    key=lambda f: abs(f[0]-sample.t), default=None)
        if (not frame or info is None or abs(frame[0] - sample.t) > 0.27
                or not -0.05 <= clock() - frame[0] < 0.40):
            rospy.logwarn('CP%d: navigation only frames=%d info=%s age=%s nav_dt=%s',
                          cp['checkpoint_id'], len(frames), info is not None,
                          now-frames[-1][0] if frames else None,
                          frames[-1][0]-sample.t if frames else None)
            return None
        try:
            begin = clock()
            det = self.camera.detect_marker(frame[1], info, cp['checkpoint_id'])
            if clock() - begin > 0.32:
                self.vision_slow = True
                rospy.logwarn('Slow ArUco detection; switching to navigation')
                return None
            if not det or clock() - frame[0] > 0.60:
                return None
            world = M.vec_add(sample.p, M.quat_rotate_vec(sample.q, det['marker_in_body']))
            if M.vec_dist(world, cp['marker_pos']) > 0.055:
                return None
            return det['center_angle_deg']
        except Exception as exc:
            rospy.logwarn('Vision skipped: %s', exc)
            return None

    def check(self):
        if self.halt.is_set() or rospy.is_shutdown():
            raise Interrupted('stop requested')
        if self.start_time is not None and clock() < self.start_time - 0.05:
            raise Interrupted('ROS clock moved backwards')

    def left(self):
        return MISSION_TIME_LIMIT_SEC - max(0.0, clock() - self.start_time)

    def pause(self, seconds):
        self.halt.wait(seconds)
        self.check()

    def _cancel(self, ticket):
        with self.lock:
            if self.active is ticket and not ticket.done.is_set() and not ticket.cancelled:
                ticket.cancelled = True
                try:
                    ticket.client.cancel_goal()
                except Exception as exc:
                    rospy.logerr('Cancel failed for %s: %s', ticket.label, exc)
                    return False
        if ticket.done.wait(3.0) and ticket.confirmed:
            return True
        rospy.logerr('Unconfirmed cancellation: %s', ticket.label)
        return False

    def stop(self):
        with self.lock:
            self.halt.set()
            ticket = self.active
        if ticket is None:
            return True
        return self._cancel(ticket)

    def limited(self, fn, wall_limit, reserve):
        self.check()
        if self.left() <= reserve:
            raise TimedOut('no remaining budget')
        done, response = worker(fn)
        until = time.monotonic() + wall_limit
        while not done.wait(0.025):
            self.check()
            if time.monotonic() >= until or self.left() <= reserve:
                raise TimedOut('ROS response timeout')
        self.check()
        ok, data = response[0]
        if not ok:
            raise data
        return data

    def service(self, name, proxy, reserve=FINISH_RESERVE):
        def call():
            for i in range(2):
                try:
                    rospy.wait_for_service(name, timeout=1.6)
                    break
                except rospy.ROSException:
                    self.check()
                    if i or self.left() <= reserve:
                        raise
            self.check()
            if self.left() <= reserve:
                raise TimedOut('service budget expired')
            return proxy()
        res = self.limited(call, 5.0, reserve)
        rospy.loginfo('%s success=%s remaining=%.2f', name, res.success, self.left())
        if not res.success:
            raise RuntimeError('%s: %s' % (name, res.message))
        return res.message

    def action(self, client, goal, label, timeout, reserve):
        if self.left() <= reserve + 0.10:
            return None
        ready = self.limited(lambda: client.wait_for_server(rospy.Duration(5.0)), 9.0, reserve)
        if not ready:
            raise Interrupted('server unavailable: ' + label)
        ticket = Active(client, label)
        t0 = clock()
        last_sim, last_wall = t0, time.monotonic()
        wall_end = time.monotonic() + max(14.0, timeout*4)
        with self.lock:
            self.check()
            if self.active is not None:
                raise Interrupted('another action is active')
            if self.left() <= reserve + 0.10:
                return None
            self.active = ticket
            try:
                client.send_goal(goal)
                threading.Thread(target=ticket.watch, daemon=True).start()
            except Exception:
                self.halt.set()
                raise
        expired = False
        track = getattr(self, 'track', None) if client is self.command else None
        moving_since = None
        off_since = None
        trend = None
        nav_seen = t0
        last_turn_sample = None
        next_sample = t0
        try:
            while not ticket.done.wait(0.02):
                if track and clock() >= next_sample:
                    next_sample = clock() + 0.10
                    nav = self.nav()
                    if not nav and clock()-nav_seen>.9:
                        self.line_fault = True
                        expired = True
                        rospy.logwarn('R17 navigation gap %s',label)
                    if nav:
                        nav_seen = clock()
                        # Measure near-target rotation using fresh live navigation only.
                        both = nav.speed > .025 and nav.spin > .07
                        if both and moving_since is not None and 0 < nav.t-moving_since < .35:
                            self.overlap_seconds += nav.t-moving_since
                        moving_since = nav.t if both else None
                        turning = nav.speed < .01 and nav.spin > .02 and M.vec_dist(nav.p,track[1]) < .10
                        if turning and last_turn_sample is not None and 0 < nav.t-last_turn_sample < .35:
                            self.turn_seconds += nav.t-last_turn_sample
                        last_turn_sample = nav.t if turning else None
                        drift = self.segment_error(nav.p, *track)
                        home = getattr(self,'watch_home',None)
                        if home is not None:
                            back = self.planner.cost((nav.p,nav.q),self.planner.goal_pose(self.home_cp,nav.q))
                            if self.left() <= back+10.:
                                self.return_now = True
                                expired = True
                        length = M.vec_dist(*track)
                        if trend is None or nav.t-trend[0]>.8:
                            trend = nav.t,drift
                        elif nav.t-trend[0]>=.4:
                            if self.departing(trend,nav.t,drift,length):
                                self.line_fault = True
                                expired = True
                                rospy.logwarn('R17 predicted departure %s d=%.3f',label,drift)
                            trend = nav.t,drift
                        if drift < .75*self.line_limit(length):
                            off_since = None
                        elif off_since is None:
                            off_since = (nav.t,drift)
                        elif self.needs_brake(off_since,nav.t,drift,M.vec_dist(nav.p,track[1]),length):
                            self.line_fault = True
                            expired = True
                            rospy.logwarn('R17 brake %s drift=%.3f',label,drift)
                        if drift > self.peak_drift:
                            self.peak_drift = drift
                            if drift > 0.22 and not self.planner.drift_alert:
                                self.planner.drift_alert = True
                                rospy.logwarn('R17 drift %s error=%.3f pos=%s', label, drift, nav.p)
                if clock() > last_sim:
                    last_sim, last_wall = clock(), time.monotonic()
                if (expired or self.halt.is_set() or rospy.is_shutdown() or clock() < t0 - 0.05
                        or time.monotonic() - last_wall > 12.0
                        or clock() - t0 >= timeout or time.monotonic() >= wall_end
                        or self.left() <= reserve):
                    expired = True
                    if not self._cancel(ticket):
                        self.halt.set()
                        raise Interrupted('stop not confirmed: ' + label)
                    break
            self.check()
            if not ticket.confirmed:
                self.halt.set()
                raise Interrupted('lost action: ' + label)
            if (client is self.command and label.endswith(' standby') and
                    getattr(ticket.result,'type',None)==CtlCommandResult.TERMINATE_INVALID_CMD):
                rospy.logwarn('R17 standby unsupported, disabling sync')
                return None
            if (client is self.command and getattr(ticket.result, 'type', None) in
                    (CtlCommandResult.TERMINATE_INVALID_NAV, CtlCommandResult.TERMINATE_INVALID_CMD)):
                raise Interrupted('controller rejected command or navigation')
            if (track and expired and ticket.cancelled and ticket.status == 2
                    and self.left() <= reserve and clock() >= t0):
                self.budget_cancel = True
            if expired or ticket.cancelled or ticket.status != 3:
                rospy.logwarn('%s ended: status=%s expired=%s code=%s', label, ticket.status,
                              expired, getattr(ticket.result, 'type', None))
                return None
            return ticket.result
        finally:
            with self.lock:
                if ticket.confirmed:
                    self.active = None

    def wait_nav(self, seconds=1.4):
        deadline = clock() + seconds
        wall = time.monotonic() + max(4.0, seconds*4)
        while clock() < deadline and time.monotonic() < wall:
            self.check()
            sample = self.nav()
            if sample is not None:
                return sample
            self.pause(0.025)
        raise Interrupted('no fresh navigation')

    def get_data(self):
        for attempt in range(3):
            try:
                raw = self.service('/mission/get_checkpoints', self.fetch)
                return CheckpointParser.parse_payload(raw, self.course)
            except Interrupted:
                raise
            except Exception as exc:
                rospy.logwarn('get_checkpoints #%d failed: %s', attempt+1, exc)
                self.pause(0.10)
        raise Interrupted('cannot obtain a complete checkpoint list')

class Mission(MissionIO):
    @staticmethod
    def segment_error(p, start, end):
        d = M.vec_sub(end, start)
        u = M.clamp(M.vec_dot(M.vec_sub(p,start),d)/max(1e-9,M.vec_dot(d,d)),0.,1.)
        return M.vec_dist(p, M.vec_add(start,M.vec_scale(d,u)))

    def recover_check(self, cp, reserve):
        self.check()
        if self.active is not None or self.left() <= reserve+1.45:
            return False
        state = self.settle(cp, reserve+1.20, rush=True, final=True)
        if not state:
            return False
        nav, ev = state
        if (ev.level < 1 or not inside(nav.p) or not self.quiet(nav)
                or self.left() <= reserve+1.15):
            return False
        cid = cp['checkpoint_id']
        rospy.loginfo('R17 recovery CP%s Lv%s left=%.2f reserve=%.2f',
                      cid, ev.level, self.left(), reserve)
        res = self.action(self.judge, CheckpointPassedGoal(checkpoint_id=cid),
                          'CP%02d recovery check' % cid, 3., reserve)
        passed = bool(getattr(res,'success',False))
        rospy.loginfo('R17 recovery CP%s accepted=%s',cid,passed)
        return passed

    def move_once(self, target, label, reserve, timeout=None, learn=False):
        self.check()
        if self.stop_pending or (self.return_now and self.watch_home is not None):
            return False
        sample = self.wait_nav()
        pos, quat = target
        if not inside(pos):
            raise Interrupted('unsafe move requested')
        q = M.quat_align_hemisphere(quat, sample.q)
        msg = PoseStamped()
        msg.header.stamp = rospy.Time.now()
        msg.header.frame_id = 'iss_body'
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = pos
        o = msg.pose.orientation
        o.x, o.y, o.z, o.w = q
        cmd = CtlStatusType(type=CtlStatusType.MOVE_TO_ABSOLUTE_TARGET)
        goal = CtlCommandGoal(target=msg, type=cmd)
        predicted = self.planner.cost((sample.p, sample.q), target)
        limit = timeout or min(125.0, max(32.0, 2.2*predicted + 9))
        rospy.loginfo('%s target=%s xyzw=%s eta=%.2f left=%.2f', label,
                      [round(x, 4) for x in pos], [round(x, 5) for x in q], predicted, self.left())
        t0 = clock()
        self.track = (sample.p, pos)
        self.peak_drift = 0.
        self.overlap_seconds = 0.
        self.turn_seconds = 0.
        self.budget_cancel = False
        try:
            res = self.action(self.command, goal, label, limit, reserve)
        finally:
            self.track = None
        if not learn and getattr(res,'type',None)!=CtlCommandResult.TERMINATE_SUCCESS:
            if self.brake(label) is None:
                return False
            if getattr(self,'watch_home',None) is not None:self.return_now = True
        if learn:
            rospy.loginfo('R17 %s overlap=%.2f',label,self.overlap_seconds)
            rospy.loginfo('R17 %s near_target_turn_sec=%.2f',label,self.turn_seconds)
            rospy.loginfo('R17 %s peak_drift=%.3f',label,self.peak_drift)
            self.planner.drift_alert = self.peak_drift > .12
        dt = clock() - t0
        code = getattr(res, 'type', None)
        ok = code == CtlCommandResult.TERMINATE_SUCCESS
        rospy.loginfo('%s move code=%s elapsed=%.2f', label, code, dt)
        if code in (CtlCommandResult.TERMINATE_INVALID_NAV, CtlCommandResult.TERMINATE_INVALID_CMD):
            raise Interrupted('invalid navigation or command')
        if ok and learn and self.peak_drift < .20:
            self.planner.observe(sample.p, sample.q, target, dt)
        return ok

    @staticmethod
    def line_limit(length):
        return min(.145,max(.075,.16*length))

    @classmethod
    def needs_brake(cls,first,now,error,remaining,length):
        age = now-first[0]
        limit = cls.line_limit(length)
        return (age>=.25 and error>=1.45*limit) or (
            age>=.50 and error>=limit and (error>first[1]+.006 or age>=1.0))

    @staticmethod
    def bounded(v,cap):
        return M.vec_scale(v,min(1.,cap/max(1.e-9,M.vec_norm(v))))

    @staticmethod
    def rotvec(a,b):
        q = M.quat_mul(M.quat_conj(a),M.quat_align_hemisphere(b,a))
        return M.vec_scale(q[:3],M.quat_angle_rad(a,b)/max(1.e-8,M.vec_norm(q[:3])))

    @classmethod
    def departing(cls,prev,t,d,length):
        dt = t-prev[0]
        if not .35<=dt<=.8:return False
        rate = (d-prev[1])/dt
        limit = cls.line_limit(length)
        return d>=max(.055,.60*limit) and rate>.035 and d+rate*.95>limit

    def push(self,f,w):
        msg = WrenchStamped()
        msg.header.stamp = rospy.Time.now()
        msg.header.frame_id = 'body'
        msg.wrench.force.x,msg.wrench.force.y,msg.wrench.force.z = f
        msg.wrench.torque.x,msg.wrench.torque.y,msg.wrench.torque.z = w
        self.thrust.publish(msg)

    def idle_mode(self):
        return (self.active is None and self.mode is not None and
                0<=clock()-self.mode[0]<.35 and self.mode[1] == 0)

    def acquire(self,label,reserve):
        # KEEP_POSE continuously publishes wrench even with no active goal.
        if (self.active is not None or self.mode is None or self.mode[1] not in (0,10)
                or not 0<=clock()-self.mode[0]<.25 or self.last_output is None):
            return None
        if self.mode[1]==10:
            if clock()-self.last_output>.25:return None
            request = CtlCommandGoal()
            request.type = CtlStatusType(type=CtlStatusType.STAND_BY)
            result = self.action(self.command,request,label+' standby',2.,reserve)
            if getattr(result,'type',None)!=CtlCommandResult.TERMINATE_SUCCESS:
                self.sync_disabled = True
                return False
        since = clock()
        wall = time.monotonic()+4.
        while clock()-since<.85 and time.monotonic()<wall and self.left()>reserve+3.:
            self.check()
            if (self.idle_mode() and self.mode_since is not None and
                    self.mode[0]-max(since,self.mode_since)>=.12 and
                    clock()-self.last_output>=.16):
                rospy.loginfo('R17 %s standby confirmed, wrench quiet',label)
                return True
            self.pause(.015)
        self.sync_disabled = True
        rospy.logwarn('R17 %s standby not confirmed',label)
        return False

    def paired(self,start,target,reserve,label):
        # No active action. Test response before committing to the full profile.
        x,q = target
        d = M.vec_dist(start.p,x)
        angle = M.quat_angle_rad(start.q,q)
        if (self.sync_disabled or self.watch_home is None or self.planner.drift_alert
                or not .60<=d<=3.4 or not .35<=angle<=2.95
                or self.thrust.get_num_connections()<2
                or start.speed>.012 or start.spin>.03
                or any(min(a-lo,hi-a)<.14 for pos in (start.p,x)
                       for a,lo,hi in zip(pos,LOW,HIGH))):
            return None
        # Shared trapezoidal profile with a bounded initial acceleration.
        ramp = min(math.sqrt(d/.012),.12/.012)
        duration = max(ramp+d/(.012*ramp),ramp+angle/.215,ramp+angle/(ramp*.09))
        cruise = 1./(duration-ramp)
        if self.left()-reserve < duration+12.:return None
        granted = self.acquire(label,reserve)
        if granted is not True:return granted
        current = self.nav()
        if (not current or clock()-current.t>.2 or self.left()-reserve<duration+12. or current.speed>.018 or current.spin>.045 or
                M.vec_dist(start.p,current.p)>.025 or M.quat_angle_rad(start.q,current.q)>.05):
            self.sync_disabled = True
            return False
        start = current
        rospy.loginfo('R17 sync start %s mode=%s duration=%.2f',label,self.mode[1],duration)
        delta = M.vec_sub(x,start.p)
        axis = self.rotvec(start.q,q)
        t0 = clock()
        wall = time.monotonic()+duration*6+12
        prev = start
        vel = spin = [0.,0.,0.]
        ok = False
        overlap = distance = 0.
        peak = 0.
        try:
            while time.monotonic()<wall:
                self.check()
                n = self.nav()
                t = clock()-t0
                if (not n or not self.idle_mode() or clock()-n.t>.2 or t>duration+2.
                        or self.left()<reserve+6. or not inside(n.p)
                        or self.left()<self.planner.cost((n.p,n.q),self.watch_home)+13.
                        or self.segment_error(n.p,start.p,x)>.065 or n.speed>.15 or n.spin>.32):
                    break
                dt = n.t-prev.t
                if dt<.055:
                    self.pause(.012)
                    continue
                if dt>.23:break
                peak = max(peak,self.segment_error(n.p,start.p,x))
                if n.speed>.01 and n.spin>.02:
                    overlap+=dt
                    distance+=n.speed*dt
                def filtered(old,change):
                    return M.vec_add(M.vec_scale(old,.75),M.vec_scale(change,.25/dt))
                # Navigation linear velocity is ISS-frame, angular velocity body-frame.
                if n.velocity is None or n.omega is None:break
                vel = filtered(vel,M.vec_scale(n.velocity,dt))
                spin = filtered(spin,M.vec_scale(n.omega,dt))
                prev = n
                u = min(1.,max(0.,t/duration))
                h = max(0.,min(t,duration-t))
                v = cruise*min(1.,h/ramp)
                acc = (cruise/ramp if t<ramp else -cruise/ramp if duration-ramp<t<duration else 0.)
                f = .5*v*h if h<ramp else cruise*(h-.5*ramp)
                if t>duration*.5:f = 1.-f
                ep = M.vec_sub(M.vec_add(start.p,M.vec_scale(delta,f)),n.p)
                er = M.vec_sub(self.rotvec(n.q,q),M.vec_scale(axis,1-f))
                if (M.vec_norm(ep)>.085 or M.vec_norm(er)>.16 or
                        (t>2.5 and f>.009 and ((d*f>.025 and M.vec_dist(start.p,n.p)<.009) or
                        (angle*f>.025 and M.quat_angle_rad(start.q,n.q)<.008)))):break
                if u>=1. and M.vec_norm(ep)<.035 and M.vec_norm(er)<.045 and self.quiet(n):
                    ok = True
                    break
                def drive(path,e,velocity,kp,kd):
                    return M.vec_add(M.vec_scale(path,acc+kd*v),
                        M.vec_sub(M.vec_scale(e,kp),M.vec_scale(velocity,kd)))
                force = M.quat_rotate_vec(M.quat_conj(n.q),drive(delta,ep,vel,.4,1.1))
                torque = drive(axis,er,spin,1.5,2.1)
                self.push(self.bounded(M.vec_scale(force,3.5),.065),
                          self.bounded(M.vec_scale(torque,.014),.0025))
                self.pause(.012)
        finally:
            self.push([0.]*3,[0.]*3)
        rospy.loginfo('R17 %s sync overlap=%.2f peak=%.3f simultaneous_distance=%.3f leg=%.3f',label,overlap,peak,d)
        rospy.loginfo('R17 %s paired=%s elapsed=%.2f',label,ok,clock()-t0)
        if not ok:self.sync_disabled = True
        return ok

    def brake(self,label):
        stop = CtlCommandGoal()
        stop.type = CtlStatusType(type=CtlStatusType.STOP_MOVING)
        res = self.action(self.command,stop,label+' stop',8.,FINISH_RESERVE)
        if getattr(res,'type',None)!=CtlCommandResult.TERMINATE_SUCCESS:
            raise Interrupted('STOP_MOVING failed')
        return self.confirm_stop(label)

    def confirm_stop(self,label):
        self.stop_pending = True
        begin = clock()
        wall = time.monotonic()+12.
        first = last = None
        while clock()-begin < 3. and time.monotonic()<wall and self.left()>FINISH_RESERVE+2.:
            self.check()
            nav = self.nav()
            if nav and nav.t>=begin and (last is None or nav.t>last):
                if nav.speed>.012 or nav.spin>.025:
                    first = None
                elif first is None or nav.t-last>.18:
                    first = nav.t
                elif nav.t-first>=.32:
                    self.stop_pending = False
                    return nav
                last = nav.t
            self.pause(.02)
        rospy.logwarn('R17 stop unsettled %s',label)
        self.return_now = True
        return None

    def move(self, target, label, reserve, spare):
        self.line_fault = False
        start = self.wait_nav()
        t0 = clock()
        if getattr(self,'stop_pending',False) or (
                getattr(self,"return_now",False) and self.watch_home is None and not self.quiet(start)):
            start = self.brake(label)
            if start is None:return False
        paired = self.paired(start,target,reserve,label)
        if paired is True:
            # A zero wrench does not guarantee stationary hold.
            stable = self.brake(label)
            if stable is not None and M.vec_dist(stable.p,target[0])<.05 and M.quat_angle_rad(stable.q,target[1])<.06:
                return True
            self.sync_disabled = True
            paired = False
        if paired is False:
            start = self.wait_nav()
            if not (self.mode is not None and self.mode[1]==10 and
                    0<=clock()-self.mode[0]<.25 and start.speed<.009 and start.spin<.02):
                start = self.brake(label)
            else:
                start = self.confirm_stop(label)
            if start is None:return False
            if self.return_now or self.left()<reserve+self.planner.cost((start.p,start.q),target)+3.:
                self.return_now = True
                return False
        if self.move_once(target, label, reserve, learn=True):
            return True
        # A cancelled command must be stopped before any change of destination.
        now = self.brake(label)
        if now is None:return False
        if self.watch_home is not None:
            back = self.planner.cost((now.p,now.q),self.planner.goal_pose(self.home_cp,now.q))
            if (self.return_now or self.budget_cancel or self.left()<back+12.
                    or self.left()<reserve+self.planner.cost((now.p,now.q),target)+3.):
                self.return_now = True
                return False
        if self.left()-reserve<5.:return False
        if self.line_fault:
            # Isolate attitude control on the recovery leg only.
            self.sync_disabled = True
            cost = self.planner.cost((now.p,now.q),target)
            if self.watch_home is not None and self.left() < reserve+cost+5.:
                self.return_now = True
                return False
            if M.vec_dist(now.p,target[0]) > .14:
                if not self.move_once((target[0],now.q),label+' straight',reserve):
                    return False
                now = self.wait_nav()
                if M.vec_dist(now.p,target[0])>.14:
                    if self.watch_home is not None:self.return_now = True
                    return False
            if M.vec_dist(now.p,target[0])<.035 and M.quat_angle_rad(now.q,target[1]) < .025:
                return True
            return self.move_once(target,label+' align',reserve)
        return self.move_once(target,label+' retry',reserve)

    @staticmethod
    def quiet(sample):
        return sample.speed <= STABLE_LINEAR_SPEED_MPS and sample.spin <= STABLE_ANGULAR_SPEED_RPS

    @staticmethod
    def usable_view(cp, nav, ev):
        return (not cp['is_goal'] and ev.level >= 2 and nav.speed <= .070
                and nav.spin <= .095 and ev.distance + nav.speed * 1.1 < .185
                and max(ev.center, ev.roll) + math.degrees(nav.spin)*1.1 < 19.5)

    def settle(self, cp, reserve, rush=False, final=False, rescue=False, corrected=False):
        # 只有不同時間戳的連續新樣本能證明停穩。1 s 正式採樣由 checkpoint Action 執行。
        begin = clock()
        deadline = begin + (2.65 if corrected else (1.15 if rush else 1.9))
        wall = time.monotonic() + (10.0 if corrected else 6.0)
        start = prev = window = None
        while clock() < deadline and time.monotonic() < wall and self.left() > reserve:
            self.check()
            nav = self.nav()
            if nav is not None and nav.t >= begin - 0.03 and (prev is None or nav.t > prev):
                ev = evaluate(nav.p, nav.q, cp)
                if rescue and self.usable_view(cp, nav, ev) and clock()-nav.t <= .15:
                    if window is None or prev is None or nav.t-prev > .12:
                        window = nav.t
                    if nav.t-window >= .30 and not self.quiet(nav):
                        return nav, ev
                else:
                    window = None
                if not self.quiet(nav):
                    start = None
                elif start is None or nav.t - prev > 0.32:
                    start = nav.t
                prev = nav.t
                if start is not None:
                    dwell = 0.12 if rush else 0.20
                    if not final and not rush and ev.margin > 0.85:
                        dwell = 0.46
                    if nav.t - start >= dwell:
                        return nav, ev
            self.pause(0.018)
        return None

    @staticmethod
    def refinement(cp, nav, ev, force_center=False):
        # 位置已足夠好就只旋轉，否則一起回中心。瞄準起點必須等於實際送出的目標位置。
        p = cp['position']
        if (not force_center and cp['centering_bands'] and inside(nav.p)
                and ev.distance < cp['score_bands'][0][0]*0.62
                and M.vec_dist(nav.p, cp['marker_pos']) > 0.35):
            candidate = aim_at(cp, nav.p, nav.q)
            if M.quat_angle_rad(candidate, cp['aim_quat']) < math.radians(10):
                p = nav.p
        return p, aim_at(cp, p, nav.q)

    @staticmethod
    def short_turn(level, same_position, delta, left, reserve, used, final):
        # One optional attitude correction per visit, two per mission.
        return (level == 1 and same_position and 10 <= delta <= 30
                and not final and used < 2 and left >= 90
                and left - reserve >= 15)

    def observe_view(self, cp, nav, ev, reserve):
        # Do not judge a stale sample or interrupt a converging rotation.
        begin = clock()
        deadline = begin + (1.65 if cp['is_goal'] else 1.05)
        wall = time.monotonic()+6.
        last = nav.t
        first = max(ev.center, ev.roll)
        quiet_since = None
        while clock() < deadline and time.monotonic()<wall and self.left()>reserve+1.6:
            self.check()
            self.pause(.024)
            sample = self.nav()
            if sample is None or sample.t <= last:
                continue
            if sample.t-last > .30:
                quiet_since = None
            last = sample.t
            grade = evaluate(sample.p,sample.q,cp)
            if not self.quiet(sample):
                quiet_since = None
                continue
            if quiet_since is None:
                quiet_since = last
            if last-quiet_since >= .14:
                if grade.level == 3 and max(grade.center,grade.roll) <= 9.0:
                    return sample,grade
                if clock()-begin >= .34 and max(grade.center,grade.roll) >= first-.3:
                    return sample,grade
        return None

    def best_fix(self, cp, nav, ev):
        center = self.refinement(cp,nav,ev,True)
        if (not cp['centering_bands'] or not inside(nav.p)
                or ev.distance > .78*cp['score_bands'][0][0]
                or M.vec_dist(nav.p,cp['marker_pos']) < .36):
            return center
        turn = nav.p, aim_at(cp,nav.p,nav.q)
        grade = evaluate(*turn,cp)
        here = nav.p,nav.q
        if (grade.level==3 and grade.margin <= .80 and
                self.planner.cost(here,turn) <= self.planner.cost(here,center)):
            return turn
        return center

    def visit(self, cp, target, spare, reserve, revisiting=False):
        cid = cp['checkpoint_id']
        label = 'CP%02d%s' % (cid, ' GOAL' if cp['is_goal'] else '')
        initial_time = clock()
        start = self.wait_nav()
        expected = self.planner.cost((start.p, start.q), target)
        self.budget_cancel = False
        if not self.move(target, label, reserve+JUDGE_RESERVE, spare):
            if not cp["is_goal"] and getattr(self,"return_now",False):
                return False
            if self.budget_cancel and not cp['is_goal'] and not revisiting:
                # Keep finish + goal judgement and most of the predicted return.
                nav = self.nav()
                if nav is None:
                    return False
                back = self.planner.cost((nav.p,nav.q), self.planner.goal_pose(self.home_cp,nav.q))
                floor = max(back+10.,reserve)
                return self.recover_check(cp, floor)
            return False
        max_checks = 1 if revisiting else (3 if cp['is_goal'] else 2)
        checked = adjusted = 0
        watched = False
        requested = math.degrees(M.quat_angle_rad(start.q,target[1]))
        for step in range(5):
            free = self.left() - reserve
            slack = spare + expected - (clock() - initial_time)
            rush = free < 9 or slack < 4.0
            if free < 1.15:
                return False
            state = self.settle(cp, reserve+1.08, rush,
                                rescue=not cp['is_goal'] and checked == 0 and free > 2.4,
                                corrected=adjusted > 0 and not cp['is_goal'] and free > 5)
            if not state:
                rospy.logwarn('%s no stable fresh pose', label)
                if (step == 0 and free > 5) or (cp['is_goal'] and step==1 and free>12.):
                    continue
                return False
            nav, ev = state
            # 每站最多解一幀；ARM 上解碼太慢時，下一輪直接用新導航資料。
            rolling = not self.quiet(nav)
            observed = self.read_marker(cp, nav) if not rolling and step == 0 and free > 3.0 else None
            # 影像處理後再次取導航資料，不用舊幀取代較新的位置。
            current = self.nav()
            if not current or current.t - nav.t > 0.35 or (not rolling and not self.quiet(current)):
                continue
            nav = current
            ev = evaluate(nav.p, nav.q, cp)
            if rolling:
                if (clock()-nav.t > .15 or self.left()-reserve < 1.6 or
                        not self.usable_view(cp,nav,ev)):
                    continue
                rospy.loginfo('R17 %s residual motion check v=%.3f w=%.3f',label,nav.speed,nav.spin)
            moved = math.degrees(M.quat_angle_rad(start.q,nav.q))
            stalled = 7 <= requested <= 32 and moved < .28*requested and nav.spin < .014
            if not rolling and not watched and not adjusted and 0 < ev.level < 3 and cp['centering_bands']:
                watched = True
                rospy.loginfo('R17 %s turn requested=%.2f net=%.2f stalled=%s',label,requested,moved,stalled)
                if not stalled and self.left()-reserve > 3.6:
                    update = self.observe_view(cp,nav,ev,reserve)
                    if update is None:
                        continue
                    nav,ev = update
                    rospy.loginfo('R17 %s after wait Lv%s',label,ev.level)
            slack = (self.left()-reserve-JUDGE_RESERVE if cp['is_goal']
                     else spare+expected-(clock()-initial_time))
            rospy.loginfo('%s before check: level=%d d=%.4f center=%.2f roll=%.2f image=%s left=%.2f',
                          label, ev.level, ev.distance, ev.center, ev.roll,
                          '-' if observed is None else round(observed, 2), self.left())
            # 不浪費時間重飛已在 Lv3 的點。影像僅在與導航接近且接近門檻時加強校正。
            visual_risk = (observed is not None and abs(observed-ev.optical) < 2.5
                           and observed > cp['centering_bands'][0][0] and ev.margin > 0.85)
            improve = False
            if not rolling and adjusted == 0 and ev.level > 0 and (ev.level < 3 or visual_risk):
                correction = self.best_fix(cp,nav,ev)
                need = max(5.5, self.planner.cost((nav.p, nav.q), correction) + 2.5)
                # Slack includes pending legs and their judge calls.
                improve = slack > need and self.left() > reserve + need + JUDGE_RESERVE
                delta = math.degrees(M.quat_angle_rad(nav.q, correction[1]))
                used = getattr(self, 'extra_turns', 0)
                if (not improve and stalled and ev.level==2 and used==0
                        and not revisiting and not cp['is_goal'] and slack > 1.0
                        and self.left()>150 and self.left()-reserve>25
                        and M.vec_dist(nav.p, correction[0])<.001 and delta<=25):
                    self.extra_turns = used+1
                    improve = True
                    rospy.loginfo('R17 %s missed turn retry',label)
                if not improve and self.short_turn(
                        ev.level, M.vec_dist(nav.p, correction[0]) < 0.001,
                        delta, self.left(), reserve, used, cp['is_goal'] or revisiting):
                    self.extra_turns = used + 1
                    improve = True
                    rospy.loginfo('%s R4 turn %.2f deg count=%d', label, delta, used+1)
                # Passing even at Lv1 preserves eligibility for the goal bonus.
                if getattr(self,'sweep',False) and ev.level in (1,2):
                    gain = 5. if ev.level==1 else 2.
                    improve = improve and slack>need+4. and gain>need*125./300.
                if ev.level==2 and (slack<need+3. or need>6.):
                    improve = False
                rospy.loginfo('%s correction need=%.2f slack=%.2f allowed=%s',
                              label, need, slack, improve)
            if cp["is_goal"] and ev.level > 0:
                improve = False
            if ev.level == 0 or improve:
                if adjusted >= (2 if cp['is_goal'] else 1) or self.left() - reserve < 5.0:
                    return False
                refined = correction if improve else self.refinement(cp,nav,ev,force_center=adjusted>0)
                if not self.move_once(refined, label+' refine', reserve+JUDGE_RESERVE, timeout=21):
                    if self.stop_pending or self.return_now or not improve or self.active is not None or self.left()-reserve < 3.:
                        return False
                    rospy.logwarn('R17 %s correction failed, reassessing fresh pose',label)
                adjusted += 1
                continue

            if self.left() - reserve < 1.08:
                return False
            result = self.action(self.judge, CheckpointPassedGoal(checkpoint_id=cid),
                                 label+' check', 9.0, reserve)
            checked += 1
            message = str(getattr(result, 'message', 'no result'))
            passed = bool(getattr(result, 'success', False))
            # 確認同一 ID 的先前成功回覆，避免二次申報。
            if message.strip().lower() == 'checkpoint already passed: %d' % cid:
                passed = True
            rospy.loginfo('%s check #%d passed=%s message=%s', label, checked, passed, message)
            if passed:
                return True
            if 'mission already finished' in message.lower():
                raise Interrupted(message)
            if checked >= max_checks or self.left() - reserve < 2.0:
                return False
            # 失敗後重新量測。若仍在範圍內可原地再驗，漂出範圍則在下一輪校正。
            if 'outermost margin' in message.lower() and adjusted == 0 and self.left()-reserve > 7:
                if not self.move_once((cp['position'], aim_at(cp, cp['position'], nav.q)),
                                      label+' recenter', reserve+JUDGE_RESERVE, timeout=20):
                    return False
                adjusted += 1
        return False

    def report(self, goal, passed, total):
        # 終點在 mission_finished 會重新採樣。此後不再發移動指令，讓控制器保持姿態。
        state = self.settle(goal, 1.65, rush=True, final=True)
        if state is None and self.left()>3.2:
            # Missing fresh samples after an accepted CP12 is not evidence
            # of a bad pose. Re-sample once before considering another move.
            state = self.settle(goal,1.65,rush=True,final=True)
        if state is None or state[1].level == 0:
            if self.left() < 7.0:
                raise Interrupted('goal pose not confirmed before finish')
            nav = self.wait_nav()
            if not self.move_once(self.planner.goal_pose(goal, nav.q),
                                  'GOAL hold', FINISH_RESERVE, timeout=20):
                raise Interrupted('goal hold failed')
            state = self.settle(goal, 1.65, rush=True, final=True)
            if not state or state[1].level == 0:
                raise Interrupted('cannot confirm stable goal')
        rospy.loginfo('At goal; confirmed=%d/%d passed=%s left=%.2f',
                      len(passed), total, sorted(passed), self.left())
        self.service('/event/mission_finished', self.finish, reserve=1.10)

    def run(self):
        wall_end = time.monotonic() + 4.0
        while clock() <= 0:
            if time.monotonic() > wall_end:
                raise Interrupted('ROS clock unavailable')
            self.pause(0.02)
        self.extra_turns = 0
        self.start_time = clock()
        self.service('/event/mission_start', self.start)
        mission = self.get_data()
        pending = list(mission['checkpoints'])
        total = len(pending)
        self.planner.dense = total >= 10
        gid = mission['goalpoint_id']
        goal = next(cp for cp in pending if cp['is_goal'])
        self.home_cp = goal
        passed, missed, retried = set(), [], set()
        previous = None
        for _ in range(2*total + 1):
            self.check()
            sample = self.wait_nav(seconds=2.5)
            here = sample.p, sample.q
            home = self.planner.goal_pose(goal, sample.q)
            direct = self.planner.cost(here, home)
            if not getattr(self,'return_now',False) and len(pending) == 1 and missed:
                # 只有在回終點前仍有時間時，按額外航程由小至大補訪一次。
                def extra(cp):
                    stop = cp['position'], aim_at(cp, cp['position'], sample.q)
                    return self.planner.cost(here, stop) + self.planner.cost(stop, home)
                retry = min(missed, key=extra)
                required = extra(retry)*1.12 + FINISH_RESERVE + 6
                if self.left() > required:
                    pending.append(retry)
                    missed.remove(retry)
                    retried.add(retry['checkpoint_id'])
            if previous is None:
                rospy.loginfo('R17 start pose=%s quat=%s', sample.p, sample.q)
                for item in pending:
                    rospy.loginfo('R17 CP %s center=%s aim=%s', item['checkpoint_id'],
                                  item['position'], item['aim_quat'])
            if getattr(self,'return_now',False):
                order,targets,legs = [goal],[home],[direct]
            elif self.planner.dense:
                order, targets, legs = self.planner.score_plan(
                    here,pending,gid,self.left(),len(passed),total,previous)
            else:
                order, targets, legs = self.planner.plan(sample.p,sample.q,pending,gid)
            slack = self.left() - sum(legs) - len(legs)*JUDGE_RESERVE - FINISH_RESERVE
            rospy.loginfo('Plan %s ETA=%.1f slack=%.1f scale=%.2f/%.2f',
                          [x['checkpoint_id'] for x in order], sum(legs), slack,
                          self.planner.linear, self.planner.angular)
            cp, target = order[0], targets[0]
            # 每站只執行首段，出發前再次檢查回程預算。
            if not cp['is_goal']:
                home = self.planner.goal_pose(goal,target[1])
                needed = self.planner.cost(here,target) + self.planner.cost(target,home)
                if getattr(self,'return_now',False) or self.left() < needed*1.035 + 12.:
                    rospy.logwarn('R17 return now left=%.2f via=%.2f',self.left(),needed)
                    cp, target = goal, self.planner.goal_pose(goal,sample.q)
                    slack = 0.
            self.watch_home = None if cp['is_goal'] else home
            rospy.loginfo('R17 CP%s offset=%.3f turn=%.2f',
                          cp['checkpoint_id'], M.vec_dist(target[0],cp['position']),
                          math.degrees(M.quat_angle_rad(sample.q,target[1])))
            reserve = FINISH_RESERVE
            if not cp['is_goal']:
                return_time = self.planner.cost(target, home)
                reserve = return_time + 10.
            cid = cp['checkpoint_id']
            self.sweep = len(passed)+len(order)==total
            if self.sweep and not cp['is_goal']:
                slack -= 2.
            ok = self.visit(cp, target, slack, reserve, cid in retried)
            if ok:
                passed.add(cid)
            elif not cp['is_goal'] and cid not in retried:
                missed.append(cp)
            previous = cid
            pending.remove(cp)
            if cp['is_goal']:
                if not ok and self.left()>6.5:
                    # One bounded retry after checking the latest navigation.
                    sample = self.wait_nav(seconds=.6)
                    retry_target = self.planner.goal_pose(goal,sample.q)
                    if self.stop_pending:
                        sample = self.brake('CP12 recovery')
                        if sample is None:raise Interrupted('CP12 still moving')
                        retry_target = self.planner.goal_pose(goal,sample.q)
                    if evaluate(sample.p,sample.q,goal).level>0:
                        rospy.logwarn('R17 retry CP12 at current pose')
                        state = self.settle(goal,FINISH_RESERVE+1.2,rush=True,final=True)
                        if state and state[1].level>0 and self.left()>5.:
                            result = self.action(self.judge,CheckpointPassedGoal(checkpoint_id=cid),
                                                 'CP12 retry',4.,FINISH_RESERVE)
                            ok = bool(result and result.success)
                    elif self.left()>self.planner.cost((sample.p,sample.q),retry_target)+8:
                        ok = self.visit(goal,retry_target,0.,FINISH_RESERVE,True)
                    if ok:
                        passed.add(cid)
                if not ok:
                    raise Interrupted('goal checkpoint not accepted')
                self.report(goal, passed, total)
                return
        raise Interrupted('visit limit exceeded')
