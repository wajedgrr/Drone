
import numpy as np
import matplotlib.pyplot as plt
from dataclasses import dataclass

# ============================================================
# MINI DRONE SIMULATOR V2.1
# 4 motors | rigid-body attitude | motor dynamics | wind
# ============================================================

@dataclass
class Config:
    dt: float = 0.005
    duration: float = 40.0
    seed: int = 42

    mass: float = 0.060
    gravity: float = 9.81
    arm: float = 0.055

    max_motor_thrust: float = 0.35
    motor_tau: float = 0.045

    # Illustrative inertia values, not measured
    Ix: float = 0.00012
    Iy: float = 0.00012
    Iz: float = 0.00020

    # Angular damping
    angular_damping: float = 0.000015

    # Translational drag
    drag_xy: float = 0.12
    drag_z: float = 0.08

    max_tilt: float = np.deg2rad(18)

    arm_time: float = 1.0
    takeoff_duration: float = 2.0
    target_altitude: float = 1.0

    wifi_loss_start: float = 26.0
    wifi_loss_end: float = 30.0
    failsafe_hold: float = 1.5
    landing_speed: float = 0.18

    max_xy_speed: float = 0.55
    max_xy_accel: float = 1.8
    max_jerk: float = 5.0

    kp_position: float = 1.15
    kp_velocity: float = 2.8
    ki_velocity: float = 0.08

    kp_altitude: float = 2.5
    kd_altitude: float = 1.5

    kp_angle: float = 5.0
    kd_rate: float = 2.5

    kp_yaw: float = 2.0
    kd_yaw: float = 0.08


C = Config()
rng = np.random.default_rng(C.seed)

DT = C.dt
N = int(C.duration / DT)
G = C.gravity
WEIGHT = C.mass * G

# ============================================================
# UTILITIES
# ============================================================

def clamp(value, low, high):
    return np.clip(value, low, high)


def rotation_matrix(roll, pitch, yaw):
    cr, sr = np.cos(roll), np.sin(roll)
    cp, sp = np.cos(pitch), np.sin(pitch)
    cy, sy = np.cos(yaw), np.sin(yaw)

    Rx = np.array([
        [1, 0, 0],
        [0, cr, -sr],
        [0, sr, cr]
    ])

    Ry = np.array([
        [cp, 0, sp],
        [0, 1, 0],
        [-sp, 0, cp]
    ])

    Rz = np.array([
        [cy, -sy, 0],
        [sy, cy, 0],
        [0, 0, 1]
    ])

    return Rz @ Ry @ Rx


def quintic(t):
    t = clamp(t, 0.0, 1.0)
    return 10*t**3 - 15*t**4 + 6*t**5


# ============================================================
# QUAD-X MOTOR GEOMETRY
# Motor order:
# 0 front-left, 1 front-right,
# 2 rear-right, 3 rear-left
# ============================================================

a = C.arm / np.sqrt(2)

motor_positions = np.array([
    [ a,  a, 0],
    [ a, -a, 0],
    [-a, -a, 0],
    [-a,  a, 0]
])

# Alternating propeller rotation directions
spin_direction = np.array([1, -1, 1, -1])

# Approximate yaw reaction torque / thrust ratio
YAW_RATIO = 0.012

allocation = np.zeros((4, 4))

for i, (x, y, _) in enumerate(motor_positions):
    allocation[0, i] = 1.0
    allocation[1, i] = y
    allocation[2, i] = -x
    allocation[3, i] = spin_direction[i] * YAW_RATIO

# ============================================================
# CONTROLLER
# ============================================================

class Controller:

    def __init__(self):
        self.xy_integral = np.zeros(2)
        self.previous_accel = np.zeros(2)

    def desired_xy_acceleration(self, position, velocity, target):
        
        error = target[:2] - position[:2]


        desired_velocity = C.kp_position * error
        speed = np.linalg.norm(desired_velocity)

        if speed > C.max_xy_speed:
            desired_velocity *= C.max_xy_speed / speed

        velocity_error = desired_velocity - velocity[:2]

        self.xy_integral += velocity_error * DT
        self.xy_integral = clamp(self.xy_integral, -1.0, 1.0)

        accel = (
            C.kp_velocity * velocity_error
            + C.ki_velocity * self.xy_integral
        )

        magnitude = np.linalg.norm(accel)

        if magnitude > C.max_xy_accel:
            accel *= C.max_xy_accel / magnitude

        # Jerk limitation
        delta = accel - self.previous_accel
        max_delta = C.max_jerk * DT

        delta_norm = np.linalg.norm(delta)

        if delta_norm > max_delta:
            delta *= max_delta / delta_norm

        accel = self.previous_accel + delta
        self.previous_accel = accel.copy()

        return accel

    def altitude_thrust(self, z, vz, target_z):
        error = target_z - z

        accel = (
            C.kp_altitude * error
            - C.kd_altitude * vz
        )

        total = C.mass * (G + accel)
        return clamp(total, 0.0, 4*C.max_motor_thrust)

    def attitude_torque(self, angles, rates, desired_angles):
        roll, pitch, yaw = angles
        p, q, r = rates

        errors = np.array([
            desired_angles[0] - roll,
            desired_angles[1] - pitch,
            desired_angles[2] - yaw
        ])

        return np.array([
            C.Ix * C.kp_angle * errors[0]
                - C.Ix * C.kd_rate * p,

            C.Iy * C.kp_angle * errors[1]
                - C.Iy * C.kd_rate * q,

            C.Iz * C.kp_yaw * errors[2]
                - C.Iz * C.kd_yaw * r
        ])


# ============================================================
# SIMULATION
# ============================================================

def simulate():

    position = np.zeros(3)
    velocity = np.zeros(3)

    angles = np.zeros(3)
    rates = np.zeros(3)

    motor_thrust = np.zeros(4)
    controller = Controller()

    target = np.zeros(3)
    home = np.zeros(2)

    phase = "DISARMED"
    failsafe_time = None
    failsafe_target = None
    touchdown_time = None

    logs = {
        key: [] for key in [
            "time", "position", "velocity", "angles",
            "rates", "motors", "requested_thrust",
            "actual_thrust", "wind", "phase",
            "wifi", "desired_angles"
        ]
    }

    for step in range(N):

        t = step * DT

        # ------------------------------
        # Wi-Fi status
        # ------------------------------
        wifi_ok = not (
            C.wifi_loss_start <= t <= C.wifi_loss_end
        )

        # ------------------------------
        # Arming and takeoff
        # ------------------------------
        if t < C.arm_time:
            phase = "DISARMED"
            desired_total = 0.0
            desired_torque = np.zeros(3)

        else:
            if t < C.arm_time + C.takeoff_duration:
                phase = "TAKEOFF"
                ramp = quintic(
                    (t - C.arm_time) / C.takeoff_duration
                )
                target[2] = C.target_altitude * ramp

            elif phase not in [
                "FAILSAFE_HOLD",
                "FAILSAFE_LANDING",
                "LANDED"
            ]:
                phase = "NAVIGATION"

            # --------------------------
            # Waypoint mission
            # --------------------------
            if wifi_ok and phase == "NAVIGATION":

                if t < 7.0:
                    target[:2] = [0.60, 0.0]

                elif t < 11.0:
                    target[:2] = [0.60, 0.45]

                else:
                    # Smooth return home
                    if failsafe_target is None:
                        failsafe_target = position[:2].copy()

                    progress = quintic((t - 11.0) / 4.0)
                    target[:2] = (
                        failsafe_target * (1-progress)
                    )

            # --------------------------
            # Failsafe
            # --------------------------
            if not wifi_ok and failsafe_time is None:
                failsafe_time = t
                phase = "FAILSAFE_HOLD"
                failsafe_target = position[:2].copy()
                target[2] = position[2]

            if failsafe_time is not None:

                elapsed = t - failsafe_time

                if elapsed < C.failsafe_hold:
                    phase = "FAILSAFE_HOLD"
                    target[:2] = failsafe_target
                    target[2] = max(position[2], 0.15)

                else:
                    phase = "FAILSAFE_LANDING"
                    target[:2] = failsafe_target
                    target[2] = max(
                        0.0,
                        target[2] - C.landing_speed * DT
                    )

            # --------------------------
            # XY controller
            # --------------------------
            accel_xy = controller.desired_xy_acceleration(
                position, velocity, target
            )

            desired_pitch = clamp(
                accel_xy[0] / G,
                -C.max_tilt,
                C.max_tilt
            )

            desired_roll = clamp(
                -accel_xy[1] / G,
                -C.max_tilt,
                C.max_tilt
            )

            desired_angles = np.array([
                desired_roll,
                desired_pitch,
                0.0
            ])

            desired_total = controller.altitude_thrust(
                position[2],
                velocity[2],
                target[2]
            )

            desired_torque = controller.attitude_torque(
                angles, rates, desired_angles
            )

        if t < C.arm_time or phase == "LANDED":
            desired_motor_thrust = np.zeros(4)
        else:
            # Inverse allocation:
            # [total thrust, roll torque, pitch torque, yaw torque]
            command = np.array([
                desired_total,
                desired_torque[0],
                desired_torque[1],
                desired_torque[2]
            ])

            desired_motor_thrust = np.linalg.solve(
                allocation, command
            )

            desired_motor_thrust = clamp(
                desired_motor_thrust,
                0.0,
                C.max_motor_thrust
            )

        # ------------------------------
        # Motor first-order response
        # ------------------------------
        motor_thrust += (
            (desired_motor_thrust - motor_thrust)
            * DT / C.motor_tau
        )

        motor_thrust = clamp(
            motor_thrust, 0.0, C.max_motor_thrust
        )

        total_thrust = np.sum(motor_thrust)

        # ------------------------------
        # Actual torque from motors
        # ------------------------------
        torque = np.zeros(3)

        for i in range(4):
            x, y, _ = motor_positions[i]
            f = motor_thrust[i]

            torque[0] += y * f
            torque[1] += -x * f
            torque[2] += (
                spin_direction[i] * YAW_RATIO * f
            )

        # ------------------------------
        # Rigid-body angular dynamics
        # ------------------------------
        inertia = np.array([C.Ix, C.Iy, C.Iz])

        angular_accel = (
            torque
            - C.angular_damping * rates
            - np.cross(rates, inertia * rates)
        ) / inertia

        rates += angular_accel * DT
        angles += rates * DT

        angles[0] = clamp(
            angles[0], -np.pi/2, np.pi/2
        )
        angles[1] = clamp(
            angles[1], -np.pi/2, np.pi/2
        )

        # ------------------------------
        # Wind disturbance
        # ------------------------------
        wind = np.zeros(3)

        if 8.0 < t < 12.0:
            wind[0] = 0.35

        if 17.0 < t < 20.0:
            wind[1] = -0.30

        if 27.0 < t < 29.0:
            wind[0] = 0.25
            wind[1] = 0.20

        # ------------------------------
        # Translational physics
        # ------------------------------
        R = rotation_matrix(*angles)

        thrust_body = np.array([0.0, 0.0, total_thrust])
        thrust_world = R @ thrust_body

        drag = np.array([
            -C.drag_xy * velocity[0],
            -C.drag_xy * velocity[1],
            -C.drag_z * velocity[2]
        ])

        gravity_force = np.array([
            0.0, 0.0, -WEIGHT
        ])

        acceleration = (
            thrust_world
            + gravity_force
            + drag
            + C.mass * wind
        ) / C.mass

        velocity += acceleration * DT
        position += velocity * DT

        # ------------------------------
        # Ground collision / landing lock
        # ------------------------------
        if position[2] <= 0.0:
            position[2] = 0.0

            if velocity[2] < 0:
                velocity[2] = 0.0

            if t > C.arm_time + 1:
                if touchdown_time is None:
                    touchdown_time = t

                phase = "LANDED"
                motor_thrust[:] = 0.0
                velocity[:] = 0.0
                rates[:] = 0.0

        # ------------------------------
        # Logging
        # ------------------------------
        logs["time"].append(t)
        logs["position"].append(position.copy())
        logs["velocity"].append(velocity.copy())
        logs["angles"].append(angles.copy())
        logs["rates"].append(rates.copy())
        logs["motors"].append(motor_thrust.copy())
        logs["requested_thrust"].append(
            np.sum(desired_motor_thrust)
        )
        logs["actual_thrust"].append(total_thrust)
        logs["wind"].append(wind.copy())
        logs["phase"].append(phase)
        logs["wifi"].append(wifi_ok)
        logs["desired_angles"].append(
            desired_angles.copy()
            if t >= C.arm_time else np.zeros(3)
        )

    return {
        key: np.array(value)
        for key, value in logs.items()
    }, touchdown_time


# ============================================================
# RESULTS
# ============================================================

def main():

    data, touchdown = simulate()

    time = data["time"]
    pos = data["position"]
    angles = np.rad2deg(data["angles"])
    motors = data["motors"]

    horizontal_error = np.linalg.norm(
        pos[:, :2], axis=1
    )

    flight = pos[:, 2] > 0.05

    print("\n========== DRONE SIMULATION V2.1 ==========")
    print(f"Mass: {C.mass:.3f} kg")
    print(f"Weight: {WEIGHT:.3f} N")
    print(f"Maximum thrust per motor: {C.max_motor_thrust:.3f} N")

    print(f"Maximum altitude: {np.max(pos[:,2]):.3f} m")
    print(
        "Final position X/Y/Z: "
        f"{pos[-1,0]:.3f} / "
        f"{pos[-1,1]:.3f} / "
        f"{pos[-1,2]:.3f} m"
    )

    if np.any(flight):
        print(
            "Maximum horizontal distance from home: "
            f"{np.max(horizontal_error[flight]):.3f} m"
        )

    print(
        "Maximum roll/pitch: "
        f"{np.max(np.abs(angles[:,:2])):.2f} deg"
    )

    peak_thrust = np.max(data["actual_thrust"])

    print(f"Peak actual thrust: {peak_thrust:.3f} N")
    print(f"Peak thrust-to-weight ratio: {peak_thrust/WEIGHT:.2f}")

    print(
        "Motor command saturation samples: "
        f"{100*np.mean(np.any(motors >= C.max_motor_thrust*0.999,axis=1)):.2f}%"
    )

    print(f"Wi-Fi loss simulated: {not np.all(data['wifi'])}")
    print(f"Touchdown: {touchdown is not None}")

    if touchdown is not None:
        print(f"Touchdown time: {touchdown:.2f} s")

    print("===========================================\n")

    # ------------------------------
    # PLOTS
    # ------------------------------
    fig, ax = plt.subplots(3, 2, figsize=(14, 11))

    ax[0,0].plot(time, pos[:,0], label="X")
    ax[0,0].plot(time, pos[:,1], label="Y")
    ax[0,0].set_title("Horizontal position")
    ax[0,0].set_ylabel("Position (m)")
    ax[0,0].legend()
    ax[0,0].grid()

    ax[0,1].plot(time, pos[:,2])
    ax[0,1].axhline(C.target_altitude, linestyle="--")
    ax[0,1].set_title("Altitude")
    ax[0,1].set_ylabel("Altitude (m)")
    ax[0,1].grid()

    ax[1,0].plot(time, angles[:,0], label="Roll")
    ax[1,0].plot(time, angles[:,1], label="Pitch")
    ax[1,0].plot(time, angles[:,2], label="Yaw")
    ax[1,0].set_title("Attitude")
    ax[1,0].set_ylabel("Degrees")
    ax[1,0].legend()
    ax[1,0].grid()

    for i in range(4):
        ax[1,1].plot(time, motors[:,i], label=f"M{i+1}")

    ax[1,1].set_title("Individual motor thrust")
    ax[1,1].set_ylabel("Thrust (N)")
    ax[1,1].legend()
    ax[1,1].grid()

    ax[2,0].plot(
        time, data["actual_thrust"], label="Actual"
    )
    ax[2,0].plot(
        time, data["requested_thrust"],
        linestyle="--", label="Requested"
    )
    ax[2,0].axhline(WEIGHT, linestyle=":", label="Weight")
    ax[2,0].set_title("Total thrust")
    ax[2,0].set_ylabel("Thrust (N)")
    ax[2,0].legend()
    ax[2,0].grid()

    ax[2,1].plot(
        pos[:,0], pos[:,1], label="Flight path"
    )
    ax[2,1].scatter([0], [0], marker="x", label="Home")
    ax[2,1].set_title("XY flight path")
    ax[2,1].set_xlabel("X (m)")
    ax[2,1].set_ylabel("Y (m)")
    ax[2,1].axis("equal")
    ax[2,1].legend()
    ax[2,1].grid()

    plt.tight_layout()
    plt.show()


if __name__ == "__main__":
    main()
