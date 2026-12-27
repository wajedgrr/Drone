
"""
ESP32-C3 MINI DRONE — V1.8
MPU6050 Sensor Simulation
Complementary Filter
Wind Robustness + Wi-Fi Failsafe + Landing

Educational simulation only.
Physical parameters are illustrative.
XY position and velocity feedback remain ideal.
No real hardware flight capability is implied.
"""

import numpy as np
import matplotlib.pyplot as plt

# ============================================================
# 1. SETTINGS
# ============================================================

DT = 0.005
DURATION = 40.0
STEPS = int(DURATION / DT)
TIME = np.arange(STEPS) * DT

ARMING_TIME = 1.0
TAKEOFF_RAMP_TIME = 2.0
TARGET_ALTITUDE = 1.0

WIFI_LOSS_START = 26.0
WIFI_LOSS_END = 30.0

FAILSAFE_LAND_DELAY = 1.5
FAILSAFE_DESCENT_SPEED = 0.18

MASS = 0.060
G = 9.81
ARM = 0.055

MAX_THRUST_PER_MOTOR = 0.35
MOTOR_TAU = 0.045

MAX_TILT = np.deg2rad(22.0)
MAX_YAW_TORQUE = 0.0018

INERTIA = np.array([1.2e-4, 1.2e-4, 2.0e-4])
ANGULAR_DAMPING = np.array([2e-4, 2e-4, 2.5e-4])
LINEAR_DRAG = np.array([0.10, 0.10, 0.06])

# XY controller
KP_VEL_XY = 2.8
KI_XY = 0.08

MAX_XY_SPEED = 0.55
MAX_XY_ACCEL = 1.8
MAX_XY_JERK = 5.0
INTEGRAL_LIMIT = 0.25

KP_Z = 3.0
KD_Z = 2.0

KP_ATT = np.array([0.016, 0.016, 0.0030])
KD_ATT = np.array([0.0022, 0.0022, 0.0012])

# Return Home
RETURN_START_TIME = 11.0
RETURN_DURATION = 4.0
HOME_XY = np.array([0.0, 0.0])

# MPU6050 model
GYRO_BIAS = np.deg2rad(
    np.array([0.20, -0.15, 0.30])
)

GYRO_NOISE_STD = np.deg2rad(0.08)
ACCEL_NOISE_STD = 0.035

COMPLEMENTARY_ALPHA = 0.98


# ============================================================
# 2. HELPER FUNCTIONS
# ============================================================

def clamp(value, low, high):
    return np.minimum(np.maximum(value, low), high)


def limit_vector(vector, maximum):

    norm = float(np.linalg.norm(vector))

    if norm > maximum and norm > 1e-12:
        return vector * maximum / norm

    return vector.copy()


def rotation_matrix(roll, pitch, yaw):

    cr, sr = np.cos(roll), np.sin(roll)
    cp, sp = np.cos(pitch), np.sin(pitch)
    cy, sy = np.cos(yaw), np.sin(yaw)

    return np.array([
        [cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr],
        [sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr],
        [-sp, cp*sr, cp*cr]
    ])


def desired_attitude_from_xy(ax_cmd, ay_cmd, yaw):

    c, s = np.cos(yaw), np.sin(yaw)

    ax_body = c*ax_cmd + s*ay_cmd
    ay_body = -s*ax_cmd + c*ay_cmd

    pitch = np.arctan2(ax_body, G)
    roll = np.arctan2(-ay_body, G)

    return (
        float(clamp(roll, -MAX_TILT, MAX_TILT)),
        float(clamp(pitch, -MAX_TILT, MAX_TILT))
    )


def allocate_motors(total_thrust, tau_roll, tau_pitch, tau_yaw):

    hover_each = total_thrust / 4.0

    roll_delta = tau_roll / (4.0*ARM)
    pitch_delta = tau_pitch / (4.0*ARM)
    yaw_delta = tau_yaw / (4.0*MAX_YAW_TORQUE)

    delta = np.array([
        -roll_delta + pitch_delta - yaw_delta,
         roll_delta + pitch_delta + yaw_delta,
         roll_delta - pitch_delta - yaw_delta,
        -roll_delta - pitch_delta + yaw_delta
    ])

    thrusts = clamp(
        hover_each + delta,
        0.0,
        MAX_THRUST_PER_MOTOR
    )

    return thrusts / MAX_THRUST_PER_MOTOR


# ============================================================
# 3. WIND
# ============================================================

def wind_at(t):

    gust_navigation = 0.30 if 6.0 < t < 8.0 else 0.0
    gust_return = 0.35 if 12.0 < t < 16.0 else 0.0
    gust_late = -0.25 if 20.0 < t < 23.0 else 0.0

    wind_x = (
        0.22*np.sin(0.75*t)
        + gust_navigation
        + gust_return
        + gust_late
    )

    wind_y = (
        0.16*np.sin(0.53*t + 0.8)
        + (0.20 if 13.0 < t < 17.0 else 0.0)
    )

    return np.array([wind_x, wind_y])


# ============================================================
# 4. MPU6050 SENSOR MODEL
# ============================================================

def simulate_mpu6050(true_euler, true_omega):

    """
    Simplified MPU6050 simulation.

    Gyroscope:
        True angular velocity + constant bias + white noise.

    Accelerometer:
        Gravity direction expressed in body coordinates
        + white measurement noise.

    This model is intended for an attitude-only test.
    Translational acceleration is not included in the
    accelerometer measurement model.
    """

    gyro_measurement = (
        true_omega
        + GYRO_BIAS
        + np.random.normal(
            0.0,
            GYRO_NOISE_STD,
            3
        )
    )

    R = rotation_matrix(*true_euler)

    gravity_world = np.array([
        0.0,
        0.0,
        G
    ])

    gravity_body = R.T @ gravity_world

    accel_measurement = (
        gravity_body
        + np.random.normal(
            0.0,
            ACCEL_NOISE_STD,
            3
        )
    )

    return gyro_measurement, accel_measurement


def accelerometer_angles(accel):

    ax, ay, az = accel

    roll = np.arctan2(
        ay,
        az
    )

    pitch = np.arctan2(
        -ax,
        np.sqrt(ay*ay + az*az)
    )

    return np.array([roll, pitch])


# ============================================================
# 5. COMPLEMENTARY FILTER
# ============================================================

estimated_attitude = np.zeros(3)


def update_complementary_filter(
    estimated,
    gyro_measurement,
    accel_measurement,
    dt
):

    accel_angle = accelerometer_angles(
        accel_measurement
    )

    # Gyroscope integration
    gyro_roll = (
        estimated[0]
        + gyro_measurement[0]*dt
    )

    gyro_pitch = (
        estimated[1]
        + gyro_measurement[1]*dt
    )

    # Complementary filter
    estimated[0] = (
        COMPLEMENTARY_ALPHA*gyro_roll
        + (1.0-COMPLEMENTARY_ALPHA)*accel_angle[0]
    )

    estimated[1] = (
        COMPLEMENTARY_ALPHA*gyro_pitch
        + (1.0-COMPLEMENTARY_ALPHA)*accel_angle[1]
    )

    # No magnetometer: yaw is gyro-integrated only.
    estimated[2] += gyro_measurement[2]*dt

    estimated[2] = (
        estimated[2]+np.pi
    )%(2*np.pi)-np.pi

    return estimated.copy()


# ============================================================
# 6. MISSION
# ============================================================

def mission_target(t):

    if t < ARMING_TIME:
        return np.zeros(3)

    progress = float(clamp(
        (t-ARMING_TIME)/TAKEOFF_RAMP_TIME,
        0.0,
        1.0
    ))

    if t < ARMING_TIME + TAKEOFF_RAMP_TIME:

        return np.array([
            0.0,
            0.0,
            TARGET_ALTITUDE*progress
        ])

    if t < 7.0:

        return np.array([
            0.60,
            0.0,
            TARGET_ALTITUDE
        ])

    if t < RETURN_START_TIME:

        return np.array([
            0.60,
            0.45,
            TARGET_ALTITUDE
        ])

    return np.array([
        0.0,
        0.0,
        TARGET_ALTITUDE
    ])


def smooth_return_target(t, start_position):

    progress = float(clamp(
        (t-RETURN_START_TIME)/RETURN_DURATION,
        0.0,
        1.0
    ))

    s = (
        10.0*progress**3
        - 15.0*progress**4
        + 6.0*progress**5
    )

    return start_position + (HOME_XY-start_position)*s


# ============================================================
# 7. LOGGING
# ============================================================

pos = np.zeros((STEPS, 3))
vel = np.zeros((STEPS, 3))
att = np.zeros((STEPS, 3))

estimated_att_log = np.zeros((STEPS, 3))
gyro_log = np.zeros((STEPS, 3))
accel_log = np.zeros((STEPS, 3))

motor_cmd = np.zeros((STEPS, 4))
motor_thrust = np.zeros((STEPS, 4))

requested_thrust_log = np.zeros(STEPS)
actual_thrust_log = np.zeros(STEPS)

wifi_connected = np.ones(STEPS, dtype=bool)
armed_log = np.zeros(STEPS, dtype=bool)
failsafe_log = np.zeros(STEPS, dtype=bool)
landed_log = np.zeros(STEPS, dtype=bool)

target_log = np.zeros((STEPS, 3))

desired_velocity_log = np.zeros((STEPS, 2))
desired_acceleration_log = np.zeros((STEPS, 2))

wind_log = np.zeros((STEPS, 2))

phase_log = np.empty(STEPS, dtype=object)


# ============================================================
# 8. INITIAL STATE
# ============================================================

p = np.zeros(3)
v = np.zeros(3)

euler = np.zeros(3)
omega = np.zeros(3)

estimated_attitude = np.zeros(3)

actual_motor = np.zeros(4)

xy_integral = np.zeros(2)
xy_accel_command = np.zeros(2)
desired_xy_velocity = np.zeros(2)

failsafe_active = False
failsafe_start_time = None
failsafe_hold_point = None
failsafe_hold_altitude = None

return_start_position = None

landed = False
touchdown_time = None


# ============================================================
# 9. MAIN SIMULATION LOOP
# ============================================================

for i, t in enumerate(TIME):

    # WIFI

    wifi_ok = not (
        WIFI_LOSS_START <= t < WIFI_LOSS_END
    )

    wifi_connected[i] = wifi_ok

    armed = t >= ARMING_TIME and not landed

    nominal_target = mission_target(t)

    # Sensor measurements

    gyro_measurement, accel_measurement = (
        simulate_mpu6050(euler, omega)
    )

    gyro_log[i] = gyro_measurement
    accel_log[i] = accel_measurement

    estimated_attitude = (
        update_complementary_filter(
            estimated_attitude,
            gyro_measurement,
            accel_measurement,
            DT
        )
    )

    estimated_att_log[i] = estimated_attitude

    # Failsafe activation

    if (
        not wifi_ok
        and not failsafe_active
        and not landed
    ):

        failsafe_active = True
        failsafe_start_time = t

        failsafe_hold_point = p[:2].copy()
        failsafe_hold_altitude = max(
            float(p[2]), 0.0
        )

    # Target selection

    if not armed:

        target = np.zeros(3)
        phase = "DISARMED"

    elif landed:

        target = np.zeros(3)
        phase = "LANDED"

    elif failsafe_active:

        target = np.zeros(3)
        target[:2] = failsafe_hold_point

        elapsed = t - failsafe_start_time

        if elapsed < FAILSAFE_LAND_DELAY:

            target[2] = failsafe_hold_altitude
            phase = "FAILSAFE_HOLD"

        else:

            descent_time = (
                elapsed - FAILSAFE_LAND_DELAY
            )

            target[2] = max(
                0.0,
                failsafe_hold_altitude
                - FAILSAFE_DESCENT_SPEED*descent_time
            )

            phase = "FAILSAFE_LANDING"

    else:

        target = nominal_target.copy()

        if t < ARMING_TIME + TAKEOFF_RAMP_TIME:

            phase = "TAKEOFF"

        elif t < RETURN_START_TIME:

            phase = "WAYPOINT_NAVIGATION"

        else:

            phase = "RETURN_HOME"

            if return_start_position is None:
                return_start_position = p[:2].copy()

            target[:2] = smooth_return_target(
                t,
                return_start_position
            )

    # Landing detection

    if (
        failsafe_active
        and not landed
        and p[2] <= 0.005
        and abs(v[2]) < 0.08
        and t > failsafe_start_time + FAILSAFE_LAND_DELAY
    ):

        landed = True
        armed = False
        touchdown_time = t

        target = np.zeros(3)
        phase = "LANDED"

        actual_motor[:] = 0.0
        v[2] = 0.0

    armed_log[i] = armed
    failsafe_log[i] = failsafe_active
    landed_log[i] = landed

    target_log[i] = target
    phase_log[i] = phase

    # XY cascaded controller

    xy_error = target[:2] - p[:2]

    if armed and not landed:

        distance = float(
            np.linalg.norm(xy_error)
        )

        if distance > 1e-8:

            direction = xy_error / distance

            braking_speed = np.sqrt(
                2.0*MAX_XY_ACCEL*distance
            )

            allowed_speed = min(
                MAX_XY_SPEED,
                braking_speed
            )

            desired_xy_velocity = (
                direction*allowed_speed
            )

        else:

            desired_xy_velocity = np.zeros(2)

        velocity_error = (
            desired_xy_velocity-v[:2]
        )

        if not failsafe_active:

            xy_integral += velocity_error*DT

            xy_integral[:] = clamp(
                xy_integral,
                -INTEGRAL_LIMIT,
                INTEGRAL_LIMIT
            )

        else:

            xy_integral[:] = 0.0

        raw_acceleration = (
            KP_VEL_XY*velocity_error
            + KI_XY*xy_integral
        )

        raw_acceleration = limit_vector(
            raw_acceleration,
            MAX_XY_ACCEL
        )

        maximum_change = MAX_XY_JERK*DT

        acceleration_delta = (
            raw_acceleration-xy_accel_command
        )

        acceleration_delta = limit_vector(
            acceleration_delta,
            maximum_change
        )

        xy_accel_command += acceleration_delta

    else:

        desired_xy_velocity[:] = 0.0
        xy_integral[:] = 0.0
        xy_accel_command[:] = 0.0

    a_xy = xy_accel_command.copy()

    desired_velocity_log[i] = desired_xy_velocity
    desired_acceleration_log[i] = a_xy

    # Vertical controller

    a_z = (
        KP_Z*(target[2]-p[2])
        - KD_Z*v[2]
    )

    a_z = float(clamp(
        a_z,
        -3.0,
        3.0
    ))

    # Attitude controller
    # IMPORTANT: uses estimated attitude, not true attitude.

    desired_roll, desired_pitch = (
        desired_attitude_from_xy(
            a_xy[0],
            a_xy[1],
            estimated_attitude[2]
        )
    )

    desired_yaw = 0.0

    angle_error = np.array([
        desired_roll-estimated_attitude[0],
        desired_pitch-estimated_attitude[1],
        desired_yaw-estimated_attitude[2]
    ])

    angle_error[2] = (
        angle_error[2]+np.pi
    )%(2*np.pi)-np.pi

    torque_cmd = (
        KP_ATT*angle_error
        - KD_ATT*gyro_measurement
    )

    torque_cmd = clamp(
        torque_cmd,
        -np.array([0.0015, 0.0015, 0.0007]),
        np.array([0.0015, 0.0015, 0.0007])
    )

    # Thrust

    vertical_projection = max(
        0.65,
        np.cos(estimated_attitude[0])
        *np.cos(estimated_attitude[1])
    )

    total_thrust_cmd = (
        MASS*(G+a_z)/vertical_projection
    )

    total_thrust_cmd = float(clamp(
        total_thrust_cmd,
        0.0,
        4.0*MAX_THRUST_PER_MOTOR
    ))

    if armed and not landed:

        desired_motor = allocate_motors(
            total_thrust_cmd,
            torque_cmd[0],
            torque_cmd[1],
            torque_cmd[2]
        )

    else:

        desired_motor = np.zeros(4)
        total_thrust_cmd = 0.0
        torque_cmd[:] = 0.0

    requested_thrust_log[i] = total_thrust_cmd
    motor_cmd[i] = desired_motor

    # Motor dynamics

    actual_motor += (
        desired_motor-actual_motor
    )*(DT/MOTOR_TAU)

    actual_motor = clamp(
        actual_motor,
        0.0,
        1.0
    )

    thrust_each = (
        actual_motor*MAX_THRUST_PER_MOTOR
    )

    motor_thrust[i] = thrust_each

    total_thrust = float(
        np.sum(thrust_each)
    )

    actual_thrust_log[i] = total_thrust

    # Angular dynamics

    angular_acceleration = (
        torque_cmd
        - ANGULAR_DAMPING*omega
    )/INERTIA

    omega += angular_acceleration*DT
    euler += omega*DT

    euler[:2] = clamp(
        euler[:2],
        -np.deg2rad(50.0),
        np.deg2rad(50.0)
    )

    euler[2] = (
        euler[2]+np.pi
    )%(2*np.pi)-np.pi

    # Translational dynamics

    R = rotation_matrix(*euler)

    thrust_world = R @ np.array([
        0.0,
        0.0,
        total_thrust
    ])

    wind = wind_at(t)
    wind_log[i] = wind

    acceleration = (
        thrust_world/MASS
        - np.array([0.0, 0.0, G])
    )

    acceleration[:2] += wind
    acceleration -= LINEAR_DRAG*v

    v += acceleration*DT
    p += v*DT

    if p[2] < 0.0:

        p[2] = 0.0

        if v[2] < 0.0:
            v[2] = 0.0

    pos[i] = p
    vel[i] = v
    att[i] = euler


# ============================================================
# 10. DIAGNOSTICS
# ============================================================

error = target_log-pos

horizontal_error = np.linalg.norm(
    error[:, :2],
    axis=1
)

max_index = int(
    np.argmax(horizontal_error)
)

weight = MASS*G

peak_thrust = float(
    np.max(actual_thrust_log)
)

peak_requested = float(
    np.max(requested_thrust_log)
)

roll_error = (
    estimated_att_log[:,0]-att[:,0]
)

pitch_error = (
    estimated_att_log[:,1]-att[:,1]
)

yaw_error = (
    estimated_att_log[:,2]-att[:,2]
)

roll_error_deg = np.rad2deg(roll_error)
pitch_error_deg = np.rad2deg(pitch_error)
yaw_error_deg = np.rad2deg(yaw_error)

attitude_rmse = np.array([
    np.sqrt(np.mean(roll_error**2)),
    np.sqrt(np.mean(pitch_error**2)),
    np.sqrt(np.mean(yaw_error**2))
])

phase_order = [
    "DISARMED",
    "TAKEOFF",
    "WAYPOINT_NAVIGATION",
    "RETURN_HOME",
    "FAILSAFE_HOLD",
    "FAILSAFE_LANDING",
    "LANDED"
]

phase_rms = {}

for name in phase_order:

    mask = (
        (phase_log == name)
        & armed_log
    )

    if np.any(mask):

        phase_rms[name] = float(
            np.sqrt(
                np.mean(horizontal_error[mask]**2)
            )
        )

return_mask = (
    phase_log == "RETURN_HOME"
)

if np.any(return_mask):

    return_rms = float(
        np.sqrt(
            np.mean(horizontal_error[return_mask]**2)
        )
    )

else:

    return_rms = float("nan")

landing_detected = touchdown_time is not None


# ============================================================
# 11. PRINT RESULTS
# ============================================================

print("\n"+"="*64)
print("       ESP32-C3 MINI DRONE — V1.8 DIAGNOSTICS")
print("="*64)

print("\n--- MPU6050 ATTITUDE ESTIMATION ---")

print(
    f"Roll RMSE: "
    f"{np.rad2deg(attitude_rmse[0]):.3f} deg"
)

print(
    f"Pitch RMSE: "
    f"{np.rad2deg(attitude_rmse[1]):.3f} deg"
)

print(
    f"Yaw RMSE: "
    f"{np.rad2deg(attitude_rmse[2]):.3f} deg"
)

print(
    f"Maximum absolute roll estimation error: "
    f"{np.max(np.abs(roll_error_deg)):.3f} deg"
)

print(
    f"Maximum absolute pitch estimation error: "
    f"{np.max(np.abs(pitch_error_deg)):.3f} deg"
)

print(
    f"Maximum absolute yaw estimation error: "
    f"{np.max(np.abs(yaw_error_deg)):.3f} deg"
)

print("\n--- FLIGHT ---")

print(
    f"Maximum altitude: "
    f"{np.max(pos[:,2]):.3f} m"
)

print(
    f"Final position: "
    f"{pos[-1,0]:.3f}, "
    f"{pos[-1,1]:.3f}, "
    f"{pos[-1,2]:.3f} m"
)

print(
    f"Maximum horizontal error: "
    f"{horizontal_error[max_index]:.3f} m"
)

print(
    f"Time of maximum horizontal error: "
    f"{TIME[max_index]:.3f} s"
)

print(
    f"RMS X/Y: "
    f"{np.sqrt(np.mean(error[:,0]**2)):.3f} / "
    f"{np.sqrt(np.mean(error[:,1]**2)):.3f} m"
)

print(
    f"Return Home RMS: {return_rms:.3f} m"
)

print(
    f"Maximum roll/pitch: "
    f"{np.rad2deg(np.max(np.abs(att[:,:2]))):.2f} deg"
)

print("\n--- MOTORS ---")

print(
    f"Peak requested thrust: "
    f"{peak_requested:.3f} N"
)

print(
    f"Peak actual thrust: "
    f"{peak_thrust:.3f} N"
)

print(
    f"Weight: {weight:.3f} N"
)

print(
    f"Peak TWR: {peak_thrust/weight:.2f}"
)

print("\n--- WIFI FAILSAFE ---")

print(
    "Wi-Fi loss simulated:",
    bool(np.any(~wifi_connected))
)

print(
    "Failsafe activated:",
    bool(np.any(failsafe_log))
)

print(
    "Drone landed:",
    bool(np.any(landed_log))
)

print(
    "Final phase:",
    phase_log[-1]
)

print("\n--- LANDING VALIDATION ---")

print(
    "Touchdown detected:",
    landing_detected
)

if landing_detected:

    print(
        f"Touchdown time: {touchdown_time:.2f} s"
    )

    print(
        f"Time after Wi-Fi loss: "
        f"{touchdown_time-WIFI_LOSS_START:.2f} s"
    )

print(
    f"Final altitude: {pos[-1,2]:.4f} m"
)

print(
    f"Final vertical velocity: {vel[-1,2]:.4f} m/s"
)

print("\n--- LIMITATIONS ---")

print("Ideal XY position/velocity feedback is used.")
print("Accelerometer model assumes gravity-only attitude sensing.")
print("No magnetometer: yaw estimate can drift.")
print("No translational acceleration compensation is included.")
print("Parameters are illustrative, not measured.")
print("Simulation is not proof of real flight capability.")

print("="*64)


# ============================================================
# 12. PLOTS
# ============================================================

fig = plt.figure(figsize=(18, 13))

fig.suptitle(
    "ESP32-C3 MINI DRONE — V1.8 MPU6050 SIMULATION",
    fontsize=16
)

# 3D trajectory

ax1 = fig.add_subplot(331, projection="3d")

ax1.plot(
    pos[:,0],
    pos[:,1],
    pos[:,2],
    label="Drone"
)

ax1.plot(
    target_log[:,0],
    target_log[:,1],
    target_log[:,2],
    "--",
    label="Target"
)

ax1.set_title("3D trajectory")
ax1.set_xlabel("X (m)")
ax1.set_ylabel("Y (m)")
ax1.set_zlabel("Z (m)")
ax1.legend(fontsize=7)

# True and estimated roll

ax2 = fig.add_subplot(332)

ax2.plot(
    TIME,
    np.rad2deg(att[:,0]),
    label="True roll"
)

ax2.plot(
    TIME,
    np.rad2deg(estimated_att_log[:,0]),
    "--",
    label="Estimated roll"
)

ax2.set_title("Roll estimation")
ax2.set_xlabel("Time (s)")
ax2.set_ylabel("Degrees")
ax2.grid()
ax2.legend(fontsize=7)

# True and estimated pitch

ax3 = fig.add_subplot(333)

ax3.plot(
    TIME,
    np.rad2deg(att[:,1]),
    label="True pitch"
)

ax3.plot(
    TIME,
    np.rad2deg(estimated_att_log[:,1]),
    "--",
    label="Estimated pitch"
)

ax3.set_title("Pitch estimation")
ax3.set_xlabel("Time (s)")
ax3.set_ylabel("Degrees")
ax3.grid()
ax3.legend(fontsize=7)

# Attitude estimation error

ax4 = fig.add_subplot(334)

ax4.plot(
    TIME,
    roll_error_deg,
    label="Roll error"
)

ax4.plot(
    TIME,
    pitch_error_deg,
    label="Pitch error"
)

ax4.set_title("Attitude estimation error")
ax4.set_xlabel("Time (s)")
ax4.set_ylabel("Degrees")
ax4.grid()
ax4.legend(fontsize=7)

# XY position

ax5 = fig.add_subplot(335)

ax5.plot(
    TIME,
    pos[:,0],
    label="X actual"
)

ax5.plot(
    TIME,
    target_log[:,0],
    "--",
    label="X target"
)

ax5.plot(
    TIME,
    pos[:,1],
    label="Y actual"
)

ax5.plot(
    TIME,
    target_log[:,1],
    "--",
    label="Y target"
)

ax5.set_title("XY position")
ax5.set_xlabel("Time (s)")
ax5.grid()
ax5.legend(fontsize=7)

# Altitude

ax6 = fig.add_subplot(336)

ax6.plot(
    TIME,
    pos[:,2],
    label="Altitude"
)

ax6.plot(
    TIME,
    target_log[:,2],
    "--",
    label="Target"
)

ax6.set_title("Altitude")
ax6.set_xlabel("Time (s)")
ax6.grid()
ax6.legend(fontsize=7)

# Motor thrust

ax7 = fig.add_subplot(337)

for m in range(4):

    ax7.plot(
        TIME,
        motor_thrust[:,m],
        label=f"Motor {m+1}"
    )

ax7.set_title("Motor thrust")
ax7.set_xlabel("Time (s)")
ax7.set_ylabel("N")
ax7.grid()
ax7.legend(fontsize=7)

# Wind

ax8 = fig.add_subplot(338)

ax8.plot(
    TIME,
    wind_log[:,0],
    label="Wind X"
)

ax8.plot(
    TIME,
    wind_log[:,1],
    label="Wind Y"
)

ax8.set_title("Wind disturbance")
ax8.set_xlabel("Time (s)")
ax8.grid()
ax8.legend(fontsize=7)

# Safety

ax9 = fig.add_subplot(339)

ax9.plot(
    TIME,
    wifi_connected.astype(float),
    label="Wi-Fi"
)

ax9.plot(
    TIME,
    failsafe_log.astype(float),
    label="Failsafe"
)

ax9.plot(
    TIME,
    landed_log.astype(float),
    label="Landed"
)

ax9.set_title("Safety")
ax9.set_xlabel("Time (s)")
ax9.set_ylim(-0.1, 1.2)
ax9.grid()
ax9.legend(fontsize=7)

plt.tight_layout(
    rect=[0, 0, 1, 0.95]
)

plt.show()
