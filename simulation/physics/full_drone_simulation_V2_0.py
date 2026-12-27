
"""
ESP32-C3 MINI DRONE — V2.0
Educational simulation — NOT flight-certified.

Run from project root:
python simulation/physics/full_drone_simulation_V2_0.py

Dependencies:
pip install numpy matplotlib

Features:
- 3D translational dynamics
- Simplified attitude dynamics
- MPU6050 gyro bias and noise
- Accelerometer specific force including translation
- Complementary filter with accelerometer gating
- ESTIMATED vs FIXED_ZERO heading comparison
- Wi-Fi failsafe, hold, landing and landing lock

IMPORTANT:
XY position/velocity feedback is idealized.
An MPU6050 alone cannot provide absolute XY position.
"""

from dataclasses import dataclass
import numpy as np
import matplotlib.pyplot as plt


# ============================================================
# CONFIGURATION
# ============================================================

@dataclass
class Config:
    dt: float = 0.005
    duration: float = 40.0
    seed: int = 42

    mass: float = 0.060
    gravity: float = 9.81
    arm: float = 0.055

    max_thrust_per_motor: float = 0.35
    motor_tau: float = 0.045

    arming_time: float = 1.0
    takeoff_ramp: float = 2.0
    target_altitude: float = 1.0

    wifi_loss_start: float = 26.0
    wifi_loss_end: float = 30.0

    failsafe_hold_time: float = 1.5
    landing_speed: float = 0.18

    max_xy_speed: float = 0.55
    max_xy_accel: float = 1.8

    kp_position: float = 1.15
    kp_velocity: float = 2.8
    ki_velocity: float = 0.08

    max_tilt_deg: float = 18.0

    # MPU6050 parameters
    gyro_bias_deg_s: tuple = (0.12, -0.08, 0.20)
    gyro_noise_std_deg_s: float = 0.18

    accel_noise_std: float = 0.10
    accel_bias: tuple = (0.025, -0.018, 0.030)

    complementary_tau: float = 0.45
    accel_gate_tolerance: float = 1.6

    # Attitude dynamics
    attitude_tau: float = 0.18
    max_rate_deg_s: float = 180.0


CFG = Config()

MODES = ("ESTIMATED", "FIXED_ZERO")


# ============================================================
# MATHEMATICAL HELPERS
# ============================================================

def clamp(value, minimum, maximum):
    return np.minimum(np.maximum(value, minimum), maximum)


def wrap_angle_deg(angle):
    return (angle + 180.0) % 360.0 - 180.0


def rotation_body_to_world(roll, pitch, yaw):

    cr, sr = np.cos(roll), np.sin(roll)
    cp, sp = np.cos(pitch), np.sin(pitch)
    cy, sy = np.cos(yaw), np.sin(yaw)

    return np.array([
        [
            cy * cp,
            cy * sp * sr - sy * cr,
            cy * sp * cr + sy * sr
        ],
        [
            sy * cp,
            sy * sp * sr + cy * cr,
            sy * sp * cr - cy * sr
        ],
        [
            -sp,
            cp * sr,
            cp * cr
        ]
    ])


def desired_euler_from_accel(ax, ay, yaw):

    cy = np.cos(yaw)
    sy = np.sin(yaw)

    ax_body = cy * ax + sy * ay
    ay_body = -sy * ax + cy * ay

    pitch = np.arctan2(ax_body, CFG.gravity)
    roll = -np.arctan2(ay_body, CFG.gravity)

    limit = np.deg2rad(CFG.max_tilt_deg)

    roll = clamp(roll, -limit, limit)
    pitch = clamp(pitch, -limit, limit)

    return float(roll), float(pitch)


# ============================================================
# MPU6050 SIMULATION
# ============================================================

class MPU6050Sim:

    def __init__(self, rng):

        self.rng = rng

        self.bias = np.deg2rad(
            np.array(CFG.gyro_bias_deg_s, dtype=float)
        )

        self.gyro_noise = np.deg2rad(
            CFG.gyro_noise_std_deg_s
        )

        self.accel_bias = np.array(
            CFG.accel_bias, dtype=float
        )

        self.estimated = np.zeros(3)

        self.accepted = 0
        self.rejected = 0

    def measure(self, euler, body_rates, accel_world):

        R = rotation_body_to_world(*euler)

        gravity_world = np.array([
            0.0,
            0.0,
            -CFG.gravity
        ])

        # Specific force measured by accelerometer.
        specific_force_world = accel_world - gravity_world

        specific_force_body = R.T @ specific_force_world

        gyro = (
            body_rates
            + self.bias
            + self.rng.normal(
                0.0,
                self.gyro_noise,
                3
            )
        )

        accel = (
            specific_force_body
            + self.accel_bias
            + self.rng.normal(
                0.0,
                CFG.accel_noise_std,
                3
            )
        )

        return gyro, accel

    def update(self, gyro, accel, dt):

        # Gyroscope integration.
        self.estimated += gyro * dt

        # Accelerometer magnitude.
        accel_norm = np.linalg.norm(accel)

        # Accept accelerometer correction only if its
        # magnitude is sufficiently close to gravity.
        valid = (
            abs(accel_norm - CFG.gravity)
            <= CFG.accel_gate_tolerance
        )

        if valid:

            ax, ay, az = accel

            roll_acc = np.arctan2(ay, az)

            pitch_acc = np.arctan2(
                -ax,
                np.sqrt(ay**2 + az**2)
            )

            alpha = (
                CFG.complementary_tau
                / (CFG.complementary_tau + dt)
            )

            self.estimated[0] = (
                alpha * self.estimated[0]
                + (1 - alpha) * roll_acc
            )

            self.estimated[1] = (
                alpha * self.estimated[1]
                + (1 - alpha) * pitch_acc
            )

            self.accepted += 1

        else:

            self.rejected += 1

        # MPU6050 has no magnetometer:
        # yaw is integrated and can drift.
        self.estimated[2] = (
            self.estimated[2] + np.pi
        ) % (2 * np.pi) - np.pi

        return self.estimated.copy()


# ============================================================
# MISSION
# ============================================================

def mission_target(time):

    if time < 7.0:
        return np.array([0.60, 0.00])

    if time < 11.0:
        return np.array([0.60, 0.45])

    return np.array([0.00, 0.00])


# ============================================================
# MAIN SIMULATION
# ============================================================

def simulate(mode):

    rng = np.random.default_rng(CFG.seed)

    imu = MPU6050Sim(rng)

    dt = CFG.dt
    n = int(CFG.duration / dt) + 1

    time = np.arange(n) * dt

    position = np.zeros((n, 3))
    velocity = np.zeros((n, 3))
    acceleration = np.zeros((n, 3))

    euler = np.zeros((n, 3))
    rates = np.zeros((n, 3))
    estimated = np.zeros((n, 3))

    accel_norm = np.zeros(n)
    accel_gate = np.zeros(n, dtype=bool)

    motors = np.zeros((n, 4))
    thrust_actual = np.zeros(n)
    thrust_requested = np.zeros(n)

    wind = np.zeros((n, 2))

    target_xy = np.zeros((n, 2))

    phase = np.empty(n, dtype=object)
    wifi = np.ones(n, dtype=bool)

    motor_state = np.zeros(4)

    xy_integral = np.zeros(2)

    armed = False
    landed = False

    failsafe_active = False
    failsafe_start = None
    failsafe_xy = None
    failsafe_altitude = None

    touchdown_time = None

    max_horizontal_error = 0.0
    max_error_time = 0.0

    max_wind = 0.0

    # --------------------------------------------------------
    # TIME LOOP
    # --------------------------------------------------------

    for i in range(n):

        now = time[i]

        # ----------------------------------------------------
        # LANDING LOCK
        # ----------------------------------------------------

        if landed:

            phase[i] = "LANDED"

            position[i] = position[i - 1]
            velocity[i] = np.zeros(3)

            euler[i] = euler[i - 1]
            rates[i] = np.zeros(3)

            motors[i] = np.zeros(4)
            motor_state[:] = 0.0

            thrust_actual[i] = 0.0
            thrust_requested[i] = 0.0

            target_xy[i] = failsafe_xy

            wifi[i] = not (
                CFG.wifi_loss_start
                <= now
                <= CFG.wifi_loss_end
            )

            continue

        # ----------------------------------------------------
        # ARMING
        # ----------------------------------------------------

        if now >= CFG.arming_time:
            armed = True

        # ----------------------------------------------------
        # WIFI
        # ----------------------------------------------------

        wifi_ok = not (
            CFG.wifi_loss_start
            <= now
            <= CFG.wifi_loss_end
        )

        wifi[i] = wifi_ok

        # ----------------------------------------------------
        # WIND
        # ----------------------------------------------------

        gust = np.array([
            0.24 * np.sin(0.73 * now)
            + (
                0.30
                if 14.0 < now < 15.0
                else 0.0
            ),

            0.20 * np.cos(0.51 * now)
            - (
                0.25
                if 21.0 < now < 22.0
                else 0.0
            )
        ])

        wind[i] = gust

        max_wind = max(
            max_wind,
            np.linalg.norm(gust)
        )

        # ----------------------------------------------------
        # FAILSAFE ACTIVATION
        # ----------------------------------------------------

        if (
            armed
            and not wifi_ok
            and not failsafe_active
        ):

            failsafe_active = True
            failsafe_start = now

            failsafe_xy = (
                position[i - 1, :2].copy()
                if i > 0
                else np.zeros(2)
            )

            failsafe_altitude = (
                max(position[i - 1, 2], 0.0)
                if i > 0
                else 0.0
            )

        # ----------------------------------------------------
        # TARGETS
        # ----------------------------------------------------

        if not armed:

            current_phase = "DISARMED"

            desired_xy = np.zeros(2)
            desired_z = 0.0

            desired_vz = 0.0

        elif failsafe_active:

            elapsed = now - failsafe_start

            desired_xy = failsafe_xy.copy()

            if elapsed <= CFG.failsafe_hold_time:

                current_phase = "FAILSAFE_HOLD"

                desired_z = failsafe_altitude
                desired_vz = 0.0

            else:

                current_phase = "FAILSAFE_LANDING"

                desired_z = max(
                    0.0,
                    failsafe_altitude
                    - CFG.landing_speed
                    * (
                        elapsed
                        - CFG.failsafe_hold_time
                    )
                )

                desired_vz = (
                    -CFG.landing_speed
                    if desired_z > 0
                    else 0.0
                )

        else:

            ramp = clamp(
                (now - CFG.arming_time)
                / CFG.takeoff_ramp,
                0.0,
                1.0
            )

            desired_z = CFG.target_altitude * ramp
            desired_xy = mission_target(now)

            desired_vz = 0.0

            if ramp < 1.0:
                current_phase = "TAKEOFF"

            elif now < 11.0:
                current_phase = "WAYPOINT_NAVIGATION"

            else:
                current_phase = "RETURN_HOME"

        target_xy[i] = desired_xy

        # ----------------------------------------------------
        # IDEAL XY POSITION CONTROLLER
        # ----------------------------------------------------

        previous_position = (
            position[i - 1]
            if i > 0
            else np.zeros(3)
        )

        previous_velocity = (
            velocity[i - 1]
            if i > 0
            else np.zeros(3)
        )

        error_xy = desired_xy - previous_position[:2]

        velocity_target = clamp(
            CFG.kp_position * error_xy,
            -CFG.max_xy_speed,
            CFG.max_xy_speed
        )

        velocity_error = (
            velocity_target - previous_velocity[:2]
        )

        xy_integral += velocity_error * dt

        xy_integral = clamp(
            xy_integral,
            -1.0,
            1.0
        )

        acceleration_command = (
            CFG.kp_velocity * velocity_error
            + CFG.ki_velocity * xy_integral
        )

        acceleration_command = clamp(
            acceleration_command,
            -CFG.max_xy_accel,
            CFG.max_xy_accel
        )

        # ----------------------------------------------------
        # HEADING MODES
        # ----------------------------------------------------

        if mode == "ESTIMATED":

            heading = (
                estimated[i - 1, 2]
                if i > 0
                else 0.0
            )

        else:

            heading = 0.0

        desired_roll, desired_pitch = (
            desired_euler_from_accel(
                acceleration_command[0],
                acceleration_command[1],
                heading
            )
        )

        desired_attitude = np.array([
            desired_roll,
            desired_pitch,
            0.0
        ])

        # ----------------------------------------------------
        # ATTITUDE DYNAMICS
        # ----------------------------------------------------

        previous_euler = (
            euler[i - 1]
            if i > 0
            else np.zeros(3)
        )

        previous_rates = (
            rates[i - 1]
            if i > 0
            else np.zeros(3)
        )

        attitude_error = (
            desired_attitude - previous_euler
        )

        attitude_error[2] = np.deg2rad(
            wrap_angle_deg(
                np.rad2deg(attitude_error[2])
            )
        )

        desired_rates = clamp(
            attitude_error / CFG.attitude_tau,
            -np.deg2rad(CFG.max_rate_deg_s),
            np.deg2rad(CFG.max_rate_deg_s)
        )

        rates_next = (
            previous_rates
            + (
                desired_rates - previous_rates
            ) * dt / CFG.attitude_tau
        )

        euler_next = (
            previous_euler + rates_next * dt
        )

        euler_next[2] = (
            euler_next[2] + np.pi
        ) % (2 * np.pi) - np.pi

        # ----------------------------------------------------
        # VERTICAL CONTROLLER
        # ----------------------------------------------------

        z_error = (
            desired_z - previous_position[2]
        )

        vertical_acceleration_command = (
            3.0 * z_error
            + 2.0 * (
                desired_vz - previous_velocity[2]
            )
        )

        total_requested = CFG.mass * (
            CFG.gravity
            + vertical_acceleration_command
        )

        total_requested = float(
            clamp(
                total_requested,
                0.0,
                4.0 * CFG.max_thrust_per_motor
            )
        )

        # ----------------------------------------------------
        # MOTOR MIXER
        # ----------------------------------------------------

        base = total_requested / 4.0

        roll_mix = desired_roll * 0.0009
        pitch_mix = desired_pitch * 0.0009

        requested_motors = np.array([
            base + roll_mix + pitch_mix,
            base - roll_mix + pitch_mix,
            base - roll_mix - pitch_mix,
            base + roll_mix - pitch_mix
        ])

        requested_motors = clamp(
            requested_motors,
            0.0,
            CFG.max_thrust_per_motor
        )

        if not armed:
            requested_motors[:] = 0.0

        # ----------------------------------------------------
        # MOTOR RESPONSE
        # ----------------------------------------------------

        motor_state += (
            requested_motors - motor_state
        ) * dt / CFG.motor_tau

        motor_state = clamp(
            motor_state,
            0.0,
            CFG.max_thrust_per_motor
        )

        total_actual = float(np.sum(motor_state))

        # ----------------------------------------------------
        # TRANSLATIONAL DYNAMICS
        # ----------------------------------------------------

        R = rotation_body_to_world(*euler_next)

        thrust_world = R @ np.array([
            0.0,
            0.0,
            total_actual
        ])

        gravity_force = np.array([
            0.0,
            0.0,
            -CFG.mass * CFG.gravity
        ])

        wind_acceleration = np.array([
            gust[0],
            gust[1],
            0.0
        ])

        acceleration_next = (
            (thrust_world + gravity_force)
            / CFG.mass
            + wind_acceleration
        )

        velocity_next = (
            previous_velocity
            + acceleration_next * dt
        )

        position_next = (
            previous_position
            + velocity_next * dt
        )

        # ----------------------------------------------------
        # GROUND CONTACT
        # ----------------------------------------------------

        if (
            position_next[2] <= 0.0
            and now > CFG.arming_time + 0.2
        ):

            position_next[2] = 0.0
            velocity_next[2] = 0.0

            if (
                failsafe_active
                and now - failsafe_start
                > CFG.failsafe_hold_time
            ):

                landed = True
                touchdown_time = now

                velocity_next[:] = 0.0
                motor_state[:] = 0.0

                current_phase = "LANDED"

        # ----------------------------------------------------
        # SAVE STATE
        # ----------------------------------------------------

        position[i] = position_next
        velocity[i] = velocity_next
        acceleration[i] = acceleration_next

        euler[i] = euler_next
        rates[i] = rates_next

        motors[i] = (
            motor_state
            / CFG.max_thrust_per_motor
        )

        thrust_actual[i] = total_actual
        thrust_requested[i] = np.sum(
            requested_motors
        )

        phase[i] = current_phase

        # ----------------------------------------------------
        # MPU6050 SENSOR UPDATE
        # ----------------------------------------------------

        gyro, accel = imu.measure(
            euler_next,
            rates_next,
            acceleration_next
        )

        accel_norm[i] = np.linalg.norm(accel)

        accel_gate[i] = (
            abs(accel_norm[i] - CFG.gravity)
            <= CFG.accel_gate_tolerance
        )

        estimated[i] = imu.update(
            gyro,
            accel,
            dt
        )

        # ----------------------------------------------------
        # FLIGHT ERROR
        # ----------------------------------------------------

        if current_phase not in (
            "DISARMED",
            "LANDED"
        ):

            error = np.linalg.norm(
                position[i, :2] - desired_xy
            )

            if error > max_horizontal_error:

                max_horizontal_error = error
                max_error_time = now

    # ========================================================
    # METRICS
    # ========================================================

    flight_mask = np.array([
        p not in ("DISARMED", "LANDED")
        for p in phase
    ])

    xy_error = position[:, :2] - target_xy

    if np.any(flight_mask):

        rms_xy = np.sqrt(
            np.mean(
                xy_error[flight_mask] ** 2,
                axis=0
            )
        )

        max_altitude = float(
            np.max(position[:, 2])
        )

        max_tilt = float(
            np.max(
                np.rad2deg(
                    np.sqrt(
                        euler[flight_mask, 0] ** 2
                        + euler[flight_mask, 1] ** 2
                    )
                )
            )
        )

    else:

        rms_xy = np.zeros(2)
        max_altitude = 0.0
        max_tilt = 0.0

    attitude_error = np.rad2deg(
        estimated - euler
    )

    attitude_error[:, 2] = wrap_angle_deg(
        attitude_error[:, 2]
    )

    attitude_rmse = np.sqrt(
        np.mean(attitude_error ** 2, axis=0)
    )

    attitude_max = np.max(
        np.abs(attitude_error),
        axis=0
    )

    touchdown_delay = (
        touchdown_time - CFG.wifi_loss_start
        if touchdown_time is not None
        else np.nan
    )

    landing_indices = np.where(
        phase == "LANDED"
    )[0]

    if landed and len(landing_indices) > 0:

        landing_index = landing_indices[0]

        post_landing_drift = float(
            np.max(
                np.linalg.norm(
                    position[landing_index:, :2]
                    - position[landing_index, :2],
                    axis=1
                )
            )
        )

    else:

        post_landing_drift = np.nan

    return {
        "mode": mode,
        "time": time,
        "position": position,
        "velocity": velocity,
        "euler": euler,
        "estimated": estimated,
        "attitude_error": attitude_error,
        "attitude_rmse": attitude_rmse,
        "attitude_max": attitude_max,
        "motors": motors,
        "thrust_actual": thrust_actual,
        "thrust_requested": thrust_requested,
        "wind": wind,
        "target_xy": target_xy,
        "phase": phase,
        "wifi": wifi,
        "accel_norm": accel_norm,
        "accel_gate": accel_gate,
        "accepted": imu.accepted,
        "rejected": imu.rejected,
        "max_altitude": max_altitude,
        "max_horizontal_error": max_horizontal_error,
        "max_error_time": max_error_time,
        "rms_xy": rms_xy,
        "max_tilt": max_tilt,
        "touchdown_time": touchdown_time,
        "touchdown_delay": touchdown_delay,
        "landed": landed,
        "final_phase": phase[-1],
        "post_landing_drift": post_landing_drift,
        "max_wind": max_wind
    }


# ============================================================
# REPORT
# ============================================================

def print_report(result):

    print("\n" + "=" * 68)
    print(
        f"       ESP32-C3 MINI DRONE — V2.0 "
        f"({result['mode']})"
    )
    print("=" * 68)

    print("\n--- MPU6050 ATTITUDE ESTIMATION ---")

    print(
        "Roll/Pitch/Yaw RMSE: "
        f"{result['attitude_rmse'][0]:.3f} / "
        f"{result['attitude_rmse'][1]:.3f} / "
        f"{result['attitude_rmse'][2]:.3f} deg"
    )

    print(
        "Maximum attitude error: "
        f"{result['attitude_max'][0]:.3f} / "
        f"{result['attitude_max'][1]:.3f} / "
        f"{result['attitude_max'][2]:.3f} deg"
    )

    print(
        "Accelerometer corrections accepted: "
        f"{result['accepted']}"
    )

    print(
        "Accelerometer corrections rejected: "
        f"{result['rejected']}"
    )

    print(
        "Accelerometer gate accepted: "
        f"{100*np.mean(result['accel_gate']):.1f}%"
    )

    print("\n--- FLIGHT ---")

    print(
        f"Maximum altitude: "
        f"{result['max_altitude']:.3f} m"
    )

    print(
        "Final position X/Y/Z: "
        f"{result['position'][-1,0]:.3f} / "
        f"{result['position'][-1,1]:.3f} / "
        f"{result['position'][-1,2]:.3f} m"
    )

    print(
        "Maximum horizontal error: "
        f"{result['max_horizontal_error']:.3f} m"
    )

    print(
        "Time of maximum horizontal error: "
        f"{result['max_error_time']:.3f} s"
    )

    print(
        "RMS X/Y error: "
        f"{result['rms_xy'][0]:.3f} / "
        f"{result['rms_xy'][1]:.3f} m"
    )

    print(
        f"Maximum roll/pitch: "
        f"{result['max_tilt']:.2f} deg"
    )

    print("\n--- FAILSAFE / LANDING ---")

    print(
        f"Wi-Fi loss simulated: "
        f"{not np.all(result['wifi'])}"
    )

    print(
        f"Drone landed: {result['landed']}"
    )

    print(
        f"Touchdown time: {result['touchdown_time']}"
    )

    print(
        "Time from Wi-Fi loss to touchdown: "
        f"{result['touchdown_delay']:.2f} s"
    )

    print(
        f"Final phase: {result['final_phase']}"
    )

    print(
        "Maximum post-landing horizontal drift: "
        f"{result['post_landing_drift']:.6f} m"
    )

    print("\n--- LIMITATIONS ---")

    print(
        "XY position/velocity feedback is idealized."
    )

    print(
        "MPU6050 alone cannot provide absolute XY position."
    )

    print(
        "No magnetometer: yaw can drift."
    )

    print(
        "Motor and physical parameters are illustrative."
    )

    print(
        "Simulation is not proof of real flight capability."
    )

    print("=" * 68)


# ============================================================
# PLOTS
# ============================================================

def plot_results(results):

    fig, axes = plt.subplots(
        3,
        2,
        figsize=(14, 13)
    )

    fig.suptitle(
        "ESP32-C3 MINI DRONE — V2.0",
        fontsize=16
    )

    for result in results:

        label = result["mode"]
        time = result["time"]

        position = result["position"]

        axes[0, 0].plot(
            position[:, 0],
            position[:, 1],
            label=label
        )

        axes[0, 1].plot(
            time,
            position[:, 2],
            label=label
        )

        axes[1, 0].plot(
            time,
            result["attitude_error"][:, 0],
            label=f"{label} Roll"
        )

        axes[1, 0].plot(
            time,
            result["attitude_error"][:, 1],
            linestyle="--",
            label=f"{label} Pitch"
        )

        axes[1, 1].plot(
            time,
            result["attitude_error"][:, 2],
            label=label
        )

        axes[2, 0].plot(
            time,
            result["accel_norm"],
            label=label
        )

        axes[2, 1].plot(
            time,
            result["thrust_actual"],
            label=label
        )

    axes[0, 0].set_title("XY trajectory")
    axes[0, 0].set_xlabel("X (m)")
    axes[0, 0].set_ylabel("Y (m)")
    axes[0, 0].axis("equal")

    axes[0, 1].set_title("Altitude")
    axes[0, 1].set_xlabel("Time (s)")
    axes[0, 1].set_ylabel("Altitude (m)")

    axes[1, 0].set_title("Roll/Pitch estimation error")
    axes[1, 0].set_xlabel("Time (s)")
    axes[1, 0].set_ylabel("Error (deg)")

    axes[1, 1].set_title("Yaw estimation error")
    axes[1, 1].set_xlabel("Time (s)")
    axes[1, 1].set_ylabel("Error (deg)")

    axes[2, 0].set_title("Accelerometer specific force")
    axes[2, 0].set_xlabel("Time (s)")
    axes[2, 0].set_ylabel("Magnitude (m/s²)")

    axes[2, 0].axhline(
        CFG.gravity,
        linestyle=":",
        label="Gravity"
    )

    axes[2, 0].axhline(
        CFG.gravity + CFG.accel_gate_tolerance,
        linestyle=":",
        label="Gate upper"
    )

    axes[2, 0].axhline(
        CFG.gravity - CFG.accel_gate_tolerance,
        linestyle=":",
        label="Gate lower"
    )

    axes[2, 1].set_title("Actual total thrust")
    axes[2, 1].set_xlabel("Time (s)")
    axes[2, 1].set_ylabel("Thrust (N)")

    for ax in axes.flat:

        ax.grid(True, alpha=0.3)
        ax.legend(fontsize=8)

    plt.tight_layout()
    plt.show()


# ============================================================
# MAIN
# ============================================================

def main():

    results = []

    for mode in MODES:

        result = simulate(mode)

        results.append(result)

        print_report(result)

    print("\n" + "=" * 68)
    print("                 MODE COMPARISON")
    print("=" * 68)

    for result in results:

        print(
            f"{result['mode']:12s} | "
            f"Max XY error: "
            f"{result['max_horizontal_error']:.3f} m | "
            f"RMS XY: "
            f"{result['rms_xy'][0]:.3f}/"
            f"{result['rms_xy'][1]:.3f} m | "
            f"Landed: {result['landed']} | "
            f"Final: {result['final_phase']}"
        )

    print("\nFIXED_ZERO is a diagnostic baseline only.")
    print("Both modes use the same random seed.")
    print("This is an educational simulation, not a flight test.")

    plot_results(results)


if __name__ == "__main__":
    main()
