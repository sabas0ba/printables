"""腕の加減速でカメラに掛かる力の上限 (グリッパ座標)。build.py から使う。

上流の MuJoCo モデル (so101_new_calib.xml) の body の配置・関節・慣性・armature と、STS3215 の上限トルク
(同じモデルの actuator の forcerange ±2.94 N·m = 30 kg·cm に Feetech の仕様書の公差 +10 %) と無負荷の速さ
(Feetech の仕様書で速い方の 7.4 V 版 C001 の 0.192 s/60° に公差 +10 %) から、
姿勢・関節の速さ・トルクの組を振り、カメラの外形の箱の角の加速度から重力を引いた値の最大を求める。

点の加速度は、トルクの寄与 J M⁻¹ τ (τ について一次なので、最大は τ の箱の角) と、重力の寄与と、速さの寄与
(関節の速さについて斉次の二次式 Σ q̇_i q̇_j c_ij) を別々に上から押さえて足す (三角不等式による上限)。速さの
寄与は |Σ q̇_i q̇_j c_ij| ≤ s² Σ_{i≤j} |c_ij + c_ji| (s は速さの上限、c_ij は分極で求める) で押さえる。減衰と摩擦は加速度を減らすので入れない。カメラとマウントは
グリッパの body に固定した質点と見なし、その質量は M(q) に入れる。
"""
import itertools
import math
import xml.etree.ElementTree as ET

import numpy as np

from common import CACHE, MUJOCO, to_gripper_points
import params as P

# 上限トルク: so101_new_calib.xml の default class "sts3215" の forcerange 2.94 N·m (= 12 V 版 C047 の仕様書の
# 停動トルク 30 kg·cm) に、仕様書の公差 ±10 % の上側を掛ける。7.4 V 版 C001 は 19.5 kg·cm で小さい。
TORQUE_NM = 2.94 * 1.1
# 無負荷の速さ: Feetech の仕様書で 12 V 版 C047 は 0.222 s/60°、7.4 V 版 C001 は 7.4 V で 0.192 s/60° (公差 ±10 %)。
# どちらの版でも上回らないよう、速い方に公差の上側を掛ける。
SPEED_RAD_S = math.radians(60) / 0.192 * 1.1
GRAVITY = 9.81
CHAIN = ("shoulder", "upper_arm", "lower_arm", "wrist", "gripper", "moving_jaw_so101_v1")
SAMPLES = 1000
SEED = 0


def _quat(q):
    w, x, y, z = np.asarray(q, float) / np.linalg.norm(q)
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def _floats(element, key, default):
    return np.array([float(v) for v in element.get(key, default).split()])


class Chain:
    """直列の 6 関節 (base は固定)。長さは m、慣性は kg·m²。"""

    def __init__(self, extra):
        root = ET.parse(CACHE / MUJOCO).getroot()
        armature = {}
        for d in root.iter("default"):
            j = d.find("joint")
            if j is not None and j.get("armature"):
                armature[d.get("class")] = float(j.get("armature"))
        self.links = []
        for body in root.iter("body"):
            if body.get("name") not in CHAIN:
                continue
            joint = body.find("joint")
            inertial = body.find("inertial")
            full = _floats(inertial, "fullinertia", "0 0 0 0 0 0")
            ixx, iyy, izz, ixy, ixz, iyz = full
            inertia = np.array([[ixx, ixy, ixz], [ixy, iyy, iyz], [ixz, iyz, izz]])
            mass, com = float(inertial.get("mass")), _floats(inertial, "pos", "0 0 0")
            if body.get("name") == "gripper":   # 質点を足し、慣性を合わせた重心のまわりへ移す
                masses = [(mass, com, inertia)] + [(m, np.asarray(c, float), np.zeros((3, 3))) for m, c in extra]
                total = sum(m for m, _, _ in masses)
                new_com = sum(m * c for m, c, _ in masses) / total
                inertia = sum(i + m * ((c - new_com) @ (c - new_com) * np.eye(3) - np.outer(c - new_com, c - new_com))
                              for m, c, i in masses)
                mass, com = total, new_com
            self.links.append({
                "name": body.get("name"), "pos": _floats(body, "pos", "0 0 0"), "rot": _quat(_floats(body, "quat", "1 0 0 0")),
                "axis": _floats(joint, "axis", "0 0 1"), "range": _floats(joint, "range", "0 0"),
                "armature": armature.get(joint.get("class"), 0.0), "mass": mass, "com": com, "inertia": inertia})
        assert [l["name"] for l in self.links] == list(CHAIN)

    def frames(self, q):
        """各 body の (回転, 原点) を base 座標で。CHAIN の最後 (可動爪) の親はグリッパ。"""
        out, rot, pos = [], np.eye(3), np.zeros(3)
        for i, link in enumerate(self.links):
            parent = out[CHAIN.index("gripper")] if link["name"] == "moving_jaw_so101_v1" else (rot, pos)
            prot, ppos = parent
            pos = ppos + prot @ link["pos"]
            axis = link["axis"] / np.linalg.norm(link["axis"])
            c, s = math.cos(q[i]), math.sin(q[i])
            k = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
            rot = prot @ link["rot"] @ (np.eye(3) + s * k + (1 - c) * k @ k)
            out.append((rot, pos))
        return out

    def rnea(self, q, qd, qdd, gravity=True, points=()):
        """関節トルクと、グリッパに固定した点 (グリッパ座標、m) の加速度 (base 座標、重力加速度を含まない)。"""
        frames = self.frames(q)
        n = len(self.links)
        w, al, a = [None] * n, [None] * n, [None] * n
        g = np.array([0, 0, GRAVITY if gravity else 0.0])   # 重力は base の上向きの加速度として入れる
        parent_of = [i - 1 for i in range(n)]
        parent_of[CHAIN.index("moving_jaw_so101_v1")] = CHAIN.index("gripper")
        for i, link in enumerate(self.links):
            rot, pos = frames[i]
            z = rot @ (link["axis"] / np.linalg.norm(link["axis"]))
            p = parent_of[i]
            if p < 0:
                wp, alp, ap, pp = np.zeros(3), np.zeros(3), g, np.zeros(3)
            else:
                wp, alp, ap, pp = w[p], al[p], a[p], frames[p][1]
            r = pos - pp
            a[i] = ap + np.cross(alp, r) + np.cross(wp, np.cross(wp, r))
            w[i] = wp + z * qd[i]
            al[i] = alp + z * qdd[i] + np.cross(wp, z * qd[i])
        f, tau = [np.zeros(3)] * n, np.zeros(n)
        torque = [np.zeros(3)] * n
        for i in reversed(range(n)):
            link = self.links[i]
            rot, pos = frames[i]
            c = rot @ link["com"]
            ac = a[i] + np.cross(al[i], c) + np.cross(w[i], np.cross(w[i], c))
            inertia = rot @ link["inertia"] @ rot.T
            fi = link["mass"] * ac
            ni = inertia @ al[i] + np.cross(w[i], inertia @ w[i]) + np.cross(c, fi)
            for j in range(n):
                if parent_of[j] == i:
                    fi = fi + f[j]
                    ni = ni + torque[j] + np.cross(frames[j][1] - pos, f[j])
            f[i], torque[i] = fi, ni
            z = rot @ (link["axis"] / np.linalg.norm(link["axis"]))
            tau[i] = z @ ni + link["armature"] * qdd[i]
        gi = CHAIN.index("gripper")
        rot, pos = frames[gi]
        acc = []
        for pt in points:
            r = rot @ pt
            acc.append(a[gi] + np.cross(al[gi], r) + np.cross(w[gi], np.cross(w[gi], r)) - g)
        return tau, np.array(acc), rot


def power_check(chain, rng, count=20, dt=1e-6):
    """RNEA の検算: 重力なしで q̇·τ が運動エネルギー ½ q̇ᵀ M(q) q̇ の時間微分と一致するか (相対誤差の最大)。"""
    n = len(chain.links)
    zeros = np.zeros(n)

    def mass(q):
        return np.array([chain.rnea(q, zeros, np.eye(n)[j], gravity=False)[0] for j in range(n)]).T

    worst = 0.0
    for _ in range(count):
        q, qd, qdd = rng.uniform(-1.5, 1.5, n), rng.uniform(-5, 5, n), rng.uniform(-50, 50, n)
        tau = chain.rnea(q, qd, qdd, gravity=False)[0]
        energy = lambda q_, qd_: 0.5 * qd_ @ mass(q_) @ qd_
        rate = (energy(q + qd * dt, qd + qdd * dt) - energy(q - qd * dt, qd - qdd * dt)) / (2 * dt)
        worst = max(worst, abs(rate - qd @ tau) / max(abs(rate), 1e-9))
    return worst


def camera_corners_m():
    """ホルダの外形の箱 (カメラとピンを含む) の角 (グリッパ座標、m)。剛体の点の加速度は位置について一次なので、
    箱の中の点の最大は角で出る。"""
    lo = np.array([P.HOLDER_X0, -P.END_OUT, P.TOP - P.DEEP_OUT])
    hi = np.array([P.SIDE_REACH, -P.FRONT_OUT, P.TOP - P.TOP_OUT])
    corners = np.array(list(itertools.product(*zip(lo, hi))))
    return to_gripper_points(corners) / 1000.0


def run(mount_volume_mm3, mount_centroid_mm, density_g_cm3=1.3):
    """マウントは中実として質量を出す (PLA の密度 1.24〜1.26 g/cm³ より大きい 1.3 で、重い側)。"""
    corners = camera_corners_m()
    camera_com = corners.mean(axis=0)
    mount_mass = mount_volume_mm3 * density_g_cm3 / 1e6
    chain = Chain([(P.CAMERA_MASS, camera_com), (mount_mass, np.asarray(mount_centroid_mm) / 1000.0)])
    n = len(chain.links)
    rng = np.random.default_rng(SEED)
    lows, highs = np.array([l["range"][0] for l in chain.links]), np.array([l["range"][1] for l in chain.links])
    torque_corners = np.array(list(itertools.product((-TORQUE_NM, TORQUE_NM), repeat=n)))
    best = {"torque": 0.0, "bias": 0.0}
    worst_q = None
    zeros = np.zeros(n)
    for k in range(SAMPLES):
        q = lows + (highs - lows) * rng.random(n)
        _, a0, _ = chain.rnea(q, zeros, zeros, gravity=False, points=corners)
        mass = np.zeros((n, n))
        jac = np.zeros((len(corners), 3, n))
        for j in range(n):
            e = np.zeros(n)
            e[j] = 1.0
            tau, acc, _ = chain.rnea(q, zeros, e, gravity=False, points=corners)
            mass[:, j] = tau
            jac[:, :, j] = acc - a0
        inv = np.linalg.inv(mass)
        # トルクの寄与: 各角で J M⁻¹ τ
        acc_t = np.einsum("cij,jk,tk->tci", jac, inv, torque_corners)
        peak_t = float(np.linalg.norm(acc_t, axis=2).max())
        # 重力の寄与: q̇ = 0 で q̈ = -M⁻¹ g(q)
        h, a_g, _ = chain.rnea(q, zeros, zeros, gravity=True, points=corners)
        gravity_part = a_g + np.einsum("cij,j->ci", jac, -inv @ h)

        # 速さの寄与 V(q̇) = a_v(q̇) - J M⁻¹ h_v(q̇) (重力なし、q̇ について斉次の二次式)
        def velocity(qd):
            h, a_v, _ = chain.rnea(q, qd, zeros, gravity=False, points=corners)
            return a_v + np.einsum("cij,j->ci", jac, -inv @ h)
        unit = [velocity(np.eye(n)[i]) for i in range(n)]
        bound = sum(np.linalg.norm(u, axis=1) for u in unit)
        for i in range(n):
            for j in range(i + 1, n):
                pair = velocity(np.eye(n)[i] + np.eye(n)[j]) - unit[i] - unit[j]
                bound = bound + np.linalg.norm(pair, axis=1)
        peak_b = float((np.linalg.norm(gravity_part, axis=1) + SPEED_RAD_S ** 2 * bound).max())
        if peak_t + peak_b > best["torque"] + best["bias"]:
            best, worst_q = {"torque": peak_t, "bias": peak_b}, q
    peak = best["torque"] + best["bias"]
    return {
        "rnea_power_check_max_relative_error": float(f"{power_check(chain, rng):.2e}"),
        "torque_limit_nm": TORQUE_NM, "speed_limit_rad_s": round(SPEED_RAD_S, 3),
        "samples": SAMPLES, "camera_mass_kg": P.CAMERA_MASS, "mount_mass_kg": round(mount_mass, 4),
        "peak_from_torque_m_s2": round(best["torque"], 1), "peak_from_speed_and_gravity_m_s2": round(best["bias"], 1),
        "peak_m_s2": round(peak, 1), "peak_g": round(peak / GRAVITY, 2),
        "camera_force_n": round(P.CAMERA_MASS * peak, 2), "mount_force_n": round(mount_mass * peak, 2),
        "worst_joint_deg": [round(math.degrees(v), 1) for v in worst_q]}
