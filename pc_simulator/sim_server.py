import argparse
import json
import math
import os
import socket
import sys
import time
import numpy as np
import pybullet as p
import pybullet_data
from pybullet_utils.bullet_client import BulletClient

# Run relative to pc_simulator/ (where convert_meshes.py and mycobot_320_m5_2022/ live)
_SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
if os.path.exists(os.path.join(_SCRIPT_DIR, "convert_meshes.py")):
    os.chdir(_SCRIPT_DIR)
    if _SCRIPT_DIR not in sys.path:
        sys.path.insert(0, _SCRIPT_DIR)
else:
    _FALLBACK_DIR = os.path.expanduser(r"~\Documents\VSCode_Projects\MyCobot_3D_Render")
    if os.path.exists(os.path.join(_FALLBACK_DIR, "convert_meshes.py")):
        os.chdir(_FALLBACK_DIR)
        if _FALLBACK_DIR not in sys.path:
            sys.path.insert(0, _FALLBACK_DIR)

from convert_meshes import prepare_robot

SIM_HZ = 60.0
SIM_DT = 1.0 / SIM_HZ
GRIPPER_CLOSED_ANGLE = -0.6
GRIPPER_OPEN_ANGLE = 0.0
TCP_OFFSET = 0.125           # Gripper tip offset from link6 flange along tool +Z (125 mm)
MIN_TCP_Z = 0.015            # Minimum allowed TCP height above floor (15 mm)
COLLISION_MARGIN = -0.003    # Ignore penetrations shallower than 3 mm
PINV_RCOND = 1e-2            # Pseudoinverse singular-value cutoff
MAX_JOINT_VEL = 2.5          # Safety clamp on resolved-rate joint speed (rad/s)
JOINT_LIMIT_MARGIN = 0.02    # Guard margin before hard URDF joint stops (rad)
CMD_WATCHDOG_SEC = 0.25      # Zero velocities if no UDP packet arrives within 250 ms
CUBE_MASS = 0.05             # Test cube mass (kg)

# Bent elbow-up pose directly over +X workspace with gripper pointing straight down (-180, 0, 0).
# Avoids the J2+J3+J4=0 wrist singularity so pinv(J, rcond=1e-2) retains full 6-DOF rank.
HOME_JOINTS = [0.491885, 0.25, -1.30, -0.520796, 1.570796, -1.078912]

GRIPPER_MIMIC = {
    "gripper_controller": 1.0,
    "gripper_base_to_gripper_left2": 1.0,
    "gripper_left3_to_gripper_left1": -1.0,
    "gripper_base_to_gripper_right3": -1.0,
    "gripper_base_to_gripper_right2": -1.0,
    "gripper_right3_to_gripper_right1": 1.0,
}

DEFAULT_LIMITS = (-2.85, 2.85)
CUBE_START_POS = [0.22, 0.0, 0.02]
CUBE_START_ORN = [0.0, 0.0, 0.0, 1.0]
UDP_IP = "0.0.0.0"
UDP_PORT = 5005


def clamp(value, lo, hi):
    return min(max(value, lo), hi)


def flange_to_tcp(flange_pos, orn):
    """Convert wrist flange (link6) position + orientation to gripper-tip TCP position."""
    rot = p.getMatrixFromQuaternion(orn)
    return [
        flange_pos[0] + rot[2] * TCP_OFFSET,
        flange_pos[1] + rot[5] * TCP_OFFSET,
        flange_pos[2] + rot[8] * TCP_OFFSET,
    ]


class SimRobotModel:
    """Shared kinematics, Jacobian resolved-rate solver, and collision guard in DIRECT mode."""

    def __init__(self, urdf_path):
        self.client = BulletClient(connection_mode=p.DIRECT)
        self.client.setAdditionalSearchPath(pybullet_data.getDataPath())
        self.plane_id = self.client.loadURDF("plane.urdf")
        self.robot_id = self.client.loadURDF(
            urdf_path, [0, 0, 0], useFixedBase=True, flags=p.URDF_USE_SELF_COLLISION
        )

        self.arm_joints = []
        self.gripper_joints = []
        self.gripper_links = set()
        self.all_movable_joints = []
        self.arm_lower = []
        self.arm_upper = []

        for j in range(self.client.getNumJoints(self.robot_id)):
            info = self.client.getJointInfo(self.robot_id, j)
            name = info[1].decode("utf-8")
            joint_type = info[2]
            link_name = info[12].decode("utf-8")
            if link_name.startswith("gripper_"):
                self.gripper_links.add(j)
            if joint_type not in (p.JOINT_REVOLUTE, p.JOINT_PRISMATIC):
                continue
            lo, hi = info[8], info[9]
            if lo >= hi:
                lo, hi = DEFAULT_LIMITS
            self.all_movable_joints.append(j)
            if name in GRIPPER_MIMIC:
                self.gripper_joints.append((j, GRIPPER_MIMIC[name], lo, hi))
            elif len(self.arm_joints) < 6:
                self.arm_joints.append(j)
                self.arm_lower.append(lo)
                self.arm_upper.append(hi)

        self.end_effector_link_index = self.arm_joints[-1]
        self.num_dofs = len(self.all_movable_joints)
        self.zero_dofs = [0.0] * self.num_dofs

        self.link_names = {-1: "base"}
        for j in range(self.client.getNumJoints(self.robot_id)):
            self.link_names[j] = self.client.getJointInfo(self.robot_id, j)[12].decode("utf-8")
        self.last_collision_pair = []

        # Reset immediately to bent elbow-up HOME_JOINTS before measuring baseline overlaps / FK
        self.apply_joints_direct(HOME_JOINTS, gripper_angle=GRIPPER_OPEN_ANGLE)
        self.client.performCollisionDetection()
        self.ignored_pairs = set()
        for cp in self.client.getContactPoints(bodyA=self.robot_id, bodyB=self.robot_id):
            self.ignored_pairs.add(self._pair_of(cp))

    @staticmethod
    def _pair_of(cp):
        return tuple(sorted((cp[3], cp[4])))

    def apply_joints_direct(self, joints, gripper_angle=None):
        for j, angle in zip(self.arm_joints, joints):
            self.client.resetJointState(self.robot_id, j, angle, 0.0)
        if gripper_angle is not None:
            for j, mult, lo, hi in self.gripper_joints:
                self.client.resetJointState(self.robot_id, j, clamp(gripper_angle * mult, lo, hi), 0.0)

    def fk_tcp(self, joints):
        self.apply_joints_direct(joints)
        ls = self.client.getLinkState(
            self.robot_id, self.end_effector_link_index, computeForwardKinematics=True
        )
        tcp_pos = flange_to_tcp(ls[4], ls[5])
        return tcp_pos, list(ls[5])

    def has_collision(self, joints):
        tcp_pos, _ = self.fk_tcp(joints)
        if tcp_pos[2] < MIN_TCP_Z:
            self.last_collision_pair = ["tcp", f"floor_min_z({tcp_pos[2]:.3f}m)"]
            return True

        self.client.performCollisionDetection()

        # 1. Floor contacts (ignore base link -1)
        for cp in self.client.getContactPoints(bodyA=self.robot_id, bodyB=self.plane_id):
            a = cp[3]
            if a == -1 or cp[8] >= 0.0:
                continue
            self.last_collision_pair = [self.link_names.get(a, a), "floor"]
            return True

        # 2. Filtered self-collisions
        for cp in self.client.getContactPoints(bodyA=self.robot_id, bodyB=self.robot_id):
            if cp[8] > COLLISION_MARGIN:
                continue
            a, b = cp[3], cp[4]
            if abs(a - b) <= 2:
                continue
            if a in self.gripper_links and b in self.gripper_links:
                continue
            if self._pair_of(cp) in self.ignored_pairs:
                continue
            self.last_collision_pair = [self.link_names.get(a, a), self.link_names.get(b, b)]
            return True

        return False

    def compute_jacobian_6x6(self, current_arm_joints, gripper_angle=GRIPPER_OPEN_ANGLE):
        """Compute the 6x6 world-frame geometric Jacobian at the gripper tip (TCP = [0, 0, 0.125])."""
        self.apply_joints_direct(current_arm_joints, gripper_angle=gripper_angle)
        q_all = [self.client.getJointState(self.robot_id, j)[0] for j in self.all_movable_joints]
        jac_t, jac_r = self.client.calculateJacobian(
            self.robot_id,
            self.end_effector_link_index,
            [0.0, 0.0, TCP_OFFSET],
            q_all,
            self.zero_dofs,
            self.zero_dofs,
        )
        return np.vstack([np.array(jac_t)[:, :6], np.array(jac_r)[:, :6]])

    def resolve_joint_velocities(
        self, current_arm_joints, vx, vy, vz, base_vel, tilt_roll, tilt_pitch, gripper_angle
    ):
        """
        Compute resolved-rate joint velocities q_dot for either pure Joint-1 base rotation or
        6-DOF Cartesian/angular velocity via pseudoinverse of the gripper-tip Jacobian.
        """
        warning = "NONE"

        if abs(base_vel) > 1e-6:
            q_dot = [float(base_vel), 0.0, 0.0, 0.0, 0.0, 0.0]
            if (
                current_arm_joints[0] <= self.arm_lower[0] + JOINT_LIMIT_MARGIN and q_dot[0] < 0.0
            ) or (
                current_arm_joints[0] >= self.arm_upper[0] - JOINT_LIMIT_MARGIN and q_dot[0] > 0.0
            ):
                return [0.0] * 6, "JOINT_LIMIT"
        elif any(abs(v) > 1e-6 for v in (vx, vy, vz, tilt_roll, tilt_pitch)):
            J = self.compute_jacobian_6x6(current_arm_joints, gripper_angle=gripper_angle)
            v_des = np.array([vx, vy, vz, tilt_roll, tilt_pitch, 0.0], dtype=float)
            q_dot_arr = np.linalg.pinv(J, rcond=PINV_RCOND) @ v_des

            peak = float(np.max(np.abs(q_dot_arr)))
            if peak > MAX_JOINT_VEL:
                q_dot_arr = q_dot_arr * (MAX_JOINT_VEL / peak)
            q_dot = q_dot_arr.tolist()

            for i in range(6):
                if (
                    current_arm_joints[i] <= self.arm_lower[i] + JOINT_LIMIT_MARGIN and q_dot[i] < 0.0
                ) or (
                    current_arm_joints[i] >= self.arm_upper[i] - JOINT_LIMIT_MARGIN and q_dot[i] > 0.0
                ):
                    return [0.0] * 6, "JOINT_LIMIT"
        else:
            return [0.0] * 6, "NONE"

        # Lookahead collision / floor guard (check 2 simulation steps ahead)
        tcp_now, _ = self.fk_tcp(current_arm_joints)
        if tcp_now[2] <= MIN_TCP_Z and vz < 0.0:
            return [0.0] * 6, "COLLISION"

        q_lookahead = [current_arm_joints[i] + q_dot[i] * (2.0 * SIM_DT) for i in range(6)]
        if self.has_collision(q_lookahead):
            return [0.0] * 6, "COLLISION"

        return q_dot, warning


def _get_arm_joints(client, robot_id, arm_joint_indices):
    return [client.getJointState(robot_id, j)[0] for j in arm_joint_indices]


def run_self_test():
    urdf_path = prepare_robot()
    model = SimRobotModel(urdf_path)

    sim = BulletClient(connection_mode=p.DIRECT)
    sim.setAdditionalSearchPath(pybullet_data.getDataPath())
    sim.setGravity(0, 0, 0)
    sim.setTimeStep(SIM_DT)
    sim.loadURDF("plane.urdf")
    robot_id = sim.loadURDF(urdf_path, [0, 0, 0], useFixedBase=True)

    tcp0, orn0 = model.fk_tcp(HOME_JOINTS)
    eul0 = [math.degrees(x) for x in p.getEulerFromQuaternion(orn0)]
    print(
        f"HOME TCP (mm): {[round(v * 1000.0, 2) for v in tcp0]}, "
        f"Eul (deg): {[round(v, 2) for v in eul0]}, "
        f"Base (deg): {round(math.degrees(HOME_JOINTS[0]), 2)}"
    )

    if model.has_collision(HOME_JOINTS):
        print(f"FAIL: Collision at HOME_JOINTS: {model.last_collision_pair}")
        return 1

    tests = [
        ("zero", (0.0, 0.0, 0.0, 0.0, 0.0, 0.0), (0.0, 0.0, 0.0), 0.0, 0.0),
        ("+vx", (0.05, 0.0, 0.0, 0.0, 0.0, 0.0), (50.0, 0.0, 0.0), 0.0, 0.0),
        ("-vx", (-0.05, 0.0, 0.0, 0.0, 0.0, 0.0), (-50.0, 0.0, 0.0), 0.0, 0.0),
        ("+vy", (0.0, 0.05, 0.0, 0.0, 0.0, 0.0), (0.0, 50.0, 0.0), 0.0, 0.0),
        ("-vy", (0.0, -0.05, 0.0, 0.0, 0.0, 0.0), (0.0, -50.0, 0.0), 0.0, 0.0),
        ("+vz", (0.0, 0.0, 0.05, 0.0, 0.0, 0.0), (0.0, 0.0, 50.0), 0.0, 0.0),
        ("-vz", (0.0, 0.0, -0.05, 0.0, 0.0, 0.0), (0.0, 0.0, -50.0), 0.0, 0.0),
        ("tilt_roll", (0.0, 0.0, 0.0, 0.0, 0.3, 0.0), (0.0, 0.0, 0.0), math.degrees(0.3), 0.0),
        ("tilt_pitch", (0.0, 0.0, 0.0, 0.0, 0.0, 0.3), (0.0, 0.0, 0.0), math.degrees(0.3), 0.0),
        ("base_rot", (0.0, 0.0, 0.0, 0.5, 0.0, 0.0), None, math.degrees(0.5), math.degrees(0.5)),
    ]

    all_passed = True
    for name, (vx, vy, vz, bvel, troll, tpitch), exp_mm, exp_ang_deg, exp_base_deg in tests:
        for j, angle in zip(model.arm_joints, HOME_JOINTS):
            sim.resetJointState(robot_id, j, angle, 0.0)
        for j, mult, lo, hi in model.gripper_joints:
            sim.resetJointState(robot_id, j, clamp(GRIPPER_OPEN_ANGLE * mult, lo, hi), 0.0)

        warnings = []
        for _ in range(int(SIM_HZ)):
            q_curr = _get_arm_joints(sim, robot_id, model.arm_joints)
            q_dot, warn = model.resolve_joint_velocities(
                q_curr, vx, vy, vz, bvel, troll, tpitch, GRIPPER_OPEN_ANGLE
            )
            if warn != "NONE":
                warnings.append(warn)
            sim.setJointMotorControlArray(
                robot_id, model.arm_joints, p.VELOCITY_CONTROL, targetVelocities=q_dot
            )
            sim.stepSimulation()

        q_end = _get_arm_joints(sim, robot_id, model.arm_joints)
        tcp_end, orn_end = model.fk_tcp(q_end)
        d_mm = [(tcp_end[i] - tcp0[i]) * 1000.0 for i in range(3)]
        dot = abs(sum(a * b for a, b in zip(orn0, orn_end)))
        d_ang = math.degrees(2.0 * math.acos(min(1.0, dot)))
        d_base = math.degrees(q_end[0] - HOME_JOINTS[0])

        ok = len(warnings) == 0
        if exp_mm is not None:
            axis_err = [abs(d_mm[i] - exp_mm[i]) for i in range(3)]
            if max(axis_err) > 2.0 or abs(d_ang - exp_ang_deg) > 1.0:
                ok = False
        else:
            if abs(d_base - exp_base_deg) > 1.0 or abs(d_ang - exp_ang_deg) > 1.0:
                ok = False

        if not ok:
            all_passed = False

        print(
            f"  {name:10s}: d_tcp_mm={[round(v, 2) for v in d_mm]} "
            f"d_orn={d_ang:.2f}deg d_base={d_base:.2f}deg warn={warnings or 'NONE'} "
            f"-> {'OK' if ok else 'FAIL'}"
        )

    print("SELF-TEST:", "PASS" if all_passed else "FAIL")
    return 0 if all_passed else 1


def run_server():
    urdf_path = prepare_robot()
    model = SimRobotModel(urdf_path)
    home_tcp_pos, home_tcp_orn = model.fk_tcp(HOME_JOINTS)
    home_eul = [round(math.degrees(x), 1) for x in p.getEulerFromQuaternion(home_tcp_orn)]
    print(
        f"HOME TCP (mm): {[round(v * 1000.0, 1) for v in home_tcp_pos]}, "
        f"Eul (deg): {home_eul}, Base (deg): {round(math.degrees(HOME_JOINTS[0]), 1)}"
    )

    gui = BulletClient(connection_mode=p.GUI)
    gui.configureDebugVisualizer(p.COV_ENABLE_RENDERING, 0)
    gui.configureDebugVisualizer(p.COV_ENABLE_GUI, 0)
    gui.configureDebugVisualizer(p.COV_ENABLE_SHADOWS, 0)
    gui.setAdditionalSearchPath(pybullet_data.getDataPath())
    # Disable world gravity on the arm so pure VELOCITY_CONTROL holds position with zero sag;
    # downward gravity is applied explicitly to the test cube each step.
    gui.setGravity(0, 0, 0)
    gui.setTimeStep(SIM_DT)
    gui.loadURDF("plane.urdf")

    robot_id = gui.loadURDF(urdf_path, [0, 0, 0], useFixedBase=True)
    for j, angle in zip(model.arm_joints, HOME_JOINTS):
        gui.resetJointState(robot_id, j, angle, 0.0)
    for j, mult, lo, hi in model.gripper_joints:
        gui.resetJointState(robot_id, j, clamp(GRIPPER_OPEN_ANGLE * mult, lo, hi), 0.0)

    cube_half = [0.02, 0.02, 0.02]
    cube_col = gui.createCollisionShape(p.GEOM_BOX, halfExtents=cube_half)
    cube_vis = gui.createVisualShape(p.GEOM_BOX, halfExtents=cube_half, rgbaColor=[1.0, 0.3, 0.1, 1.0])
    cube_id = gui.createMultiBody(
        baseMass=CUBE_MASS,
        baseCollisionShapeIndex=cube_col,
        baseVisualShapeIndex=cube_vis,
        basePosition=CUBE_START_POS,
    )
    gui.changeDynamics(cube_id, -1, lateralFriction=1.5)

    gui.configureDebugVisualizer(p.COV_ENABLE_RENDERING, 1)
    gui.resetDebugVisualizerCamera(
        cameraDistance=0.9, cameraYaw=45, cameraPitch=-25, cameraTargetPosition=[0, 0, 0.25]
    )

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind((UDP_IP, UDP_PORT))
    sock.setblocking(False)
    print(f"Simulator pornit (Jacobian Velocity Control)! Ascult pe portul UDP {UDP_PORT}...")

    vx = 0.0
    vy = 0.0
    vz = 0.0
    base_vel = 0.0
    tilt_pitch = 0.0
    tilt_roll = 0.0
    gripper_closed = False
    reset_requested = False

    last_addr = None
    last_cmd_time = 0.0
    last_warning = "NONE"
    last_gripper_state = None
    status_text_id = -1

    while gui.isConnected():
        frame_start = time.perf_counter()

        try:
            while True:
                data, addr = sock.recvfrom(1024)
                try:
                    cmd = json.loads(data.decode("utf-8"))
                    vx = float(cmd.get("vx", 0.0))
                    vy = float(cmd.get("vy", 0.0))
                    vz = float(cmd.get("vz", 0.0))
                    base_vel = float(cmd.get("base_vel", 0.0))
                    tilt_pitch = float(cmd.get("tilt_pitch", 0.0))
                    tilt_roll = float(cmd.get("tilt_roll", 0.0))
                    gripper_closed = bool(cmd.get("gripper", 0))
                    if cmd.get("reset", False):
                        reset_requested = True
                    last_addr = addr
                    last_cmd_time = frame_start
                except (ValueError, KeyError, TypeError, AttributeError) as e:
                    print(f"Pachet invalid de la {addr}: {e}")
        except (BlockingIOError, ConnectionResetError):
            pass

        if last_cmd_time > 0.0 and (frame_start - last_cmd_time) > CMD_WATCHDOG_SEC:
            vx = vy = vz = base_vel = tilt_pitch = tilt_roll = 0.0

        grip_angle = GRIPPER_CLOSED_ANGLE if gripper_closed else GRIPPER_OPEN_ANGLE
        warning = "NONE"

        if reset_requested:
            for j, angle in zip(model.arm_joints, HOME_JOINTS):
                gui.resetJointState(robot_id, j, angle, 0.0)
            gui.setJointMotorControlArray(
                robot_id, model.arm_joints, p.VELOCITY_CONTROL, targetVelocities=[0.0] * 6
            )
            gui.resetBasePositionAndOrientation(cube_id, CUBE_START_POS, CUBE_START_ORN)
            gui.resetBaseVelocity(cube_id, [0, 0, 0], [0, 0, 0])
            vx = vy = vz = base_vel = tilt_pitch = tilt_roll = 0.0
            reset_requested = False
        else:
            q_curr = _get_arm_joints(gui, robot_id, model.arm_joints)
            q_dot, warning = model.resolve_joint_velocities(
                q_curr, vx, vy, vz, base_vel, tilt_roll, tilt_pitch, grip_angle
            )
            gui.setJointMotorControlArray(
                robot_id, model.arm_joints, p.VELOCITY_CONTROL, targetVelocities=q_dot
            )

        for joint_idx, mult, lo, hi in model.gripper_joints:
            target = clamp(grip_angle * mult, lo, hi)
            gui.setJointMotorControl2(robot_id, joint_idx, p.POSITION_CONTROL, targetPosition=target)

        if gripper_closed != last_gripper_state:
            status_text = "GRIPPER: CLOSED" if gripper_closed else "GRIPPER: OPEN"
            color = [1, 0, 0] if gripper_closed else [0, 1, 0]
            status_text_id = gui.addUserDebugText(
                status_text,
                [0, 0, 0.55],
                textColorRGB=color,
                textSize=1.5,
                replaceItemUniqueId=status_text_id,
            )
            last_gripper_state = gripper_closed

        gui.applyExternalForce(
            cube_id, -1, [0.0, 0.0, -9.81 * CUBE_MASS], [0.0, 0.0, 0.0], p.WORLD_FRAME
        )
        gui.stepSimulation()

        if warning != last_warning:
            print(
                f"Avertisment: {warning}"
                + (f" {model.last_collision_pair}" if warning == "COLLISION" else "")
            )
            last_warning = warning

        if last_addr is not None:
            q_live = _get_arm_joints(gui, robot_id, model.arm_joints)
            tcp_pos, tcp_orn = model.fk_tcp(q_live)
            ee_rx, ee_ry, ee_rz = map(math.degrees, p.getEulerFromQuaternion(tcp_orn))
            reply = {
                "warning": warning,
                "x": round(tcp_pos[0] * 1000.0, 1),
                "y": round(tcp_pos[1] * 1000.0, 1),
                "z": round(tcp_pos[2] * 1000.0, 1),
                "rx": round(ee_rx, 1),
                "ry": round(ee_ry, 1),
                "rz": round(ee_rz, 1),
                "base_angle": round(math.degrees(q_live[0]), 1),
            }
            try:
                sock.sendto(json.dumps(reply).encode("utf-8"), last_addr)
            except OSError:
                pass

        remaining = SIM_DT - (time.perf_counter() - frame_start)
        if remaining > 0:
            time.sleep(remaining)


def main():
    parser = argparse.ArgumentParser(description="MyCobot 320 PyBullet UDP Simulator")
    parser.add_argument(
        "--self-test",
        action="store_true",
        help="Run headless resolved-rate Jacobian velocity verification and exit.",
    )
    args = parser.parse_args()
    if args.self_test:
        sys.exit(run_self_test())
    run_server()


if __name__ == "__main__":
    main()
