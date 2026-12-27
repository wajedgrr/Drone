
"""
ESP32-C3 MINI DRONE — V1.7
Cascaded XY Control
Smooth Return Home + Predictive Braking
Wind Robustness + Complete Landing Validation

Educational simulation only.
All physical parameters are illustrative.
Ideal position/velocity feedback is used.
This simulation does not prove real flight capability.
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

# Cascaded XY controller
KP_POS_XY = 1.15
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

# Return Home trajectory
RETURN_START_TIME = 11.0
RETURN_DURATION = 4.0
HOME_XY = np.array([0.0, 0.0])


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
# 3. WIND MODEL — V1.7
# ============================================================

def wind_at(t):

    gust_navigation = (
        0.30 if 6.0 < t < 8.0 else 0.0
    )

    gust_return = (
        0.35 if 12.0 < t < 16.0 else 0.0
    )

    gust_late = (
        -0.25 if 20.0 < t < 23.0 else 0.0
    )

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
# 4. MISSION
# ============================================================

def mission_target(t):

    if t < ARMING_TIME:
        return np.zeros(3)

    progress = float(clamp(
        (t-ARMING_TIME)/TAKEOFF_RAMP_TIME,
        0.0, 1.0
    ))

    if t < ARMING_TIME + TAKEOFF_RAMP_TIME:

        return np.array([
            0.0,
            0.0,
            TARGET_ALTITUDE*progress
        ])

    if t < 7.0:
        return np.array([
            0.60, 0.0, TARGET_ALTITUDE
        ])

    if t < RETURN_START_TIME:
        return np.array([
            0.60, 0.45, TARGET_ALTITUDE
        ])

    return np.array([
        0.0, 0.0, TARGET_ALTITUDE
    ])


def smooth_return_target(t, start_position):

    progress = (t - RETURN_START_TIME) / RETURN_DURATION

    progress = float(clamp(
        progress, 0.0, 1.0
    ))

    s = (
        10.0*progress**3
        - 15.0*progress**4
        + 6.0*progress**5
    )

    return start_position + (HOME_XY-start_position)*s


# ============================================================
# 5. LOGGING
# ============================================================

pos = np.zeros((STEPS, 3))
vel = np.zeros((STEPS, 3))
att = np.zeros((STEPS, 3))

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
# 6. INITIAL STATE
# ============================================================

p = np.zeros(3)
v = np.zeros(3)

euler = np.zeros(3)
omega = np.zeros(3)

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
# 7. MAIN SIMULATION LOOP
# ============================================================

for i, t in enumerate(TIME):

    # --------------------------------------------------------
    # WIFI CONNECTION
    # --------------------------------------------------------

    wifi_ok = not (
        WIFI_LOSS_START <= t < WIFI_LOSS_END
    )

    wifi_connected[i] = wifi_ok

    armed = t >= ARMING_TIME and not landed

    nominal_target = mission_target(t)

    # --------------------------------------------------------
    # ACTIVATE FAILSAFE
    # --------------------------------------------------------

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

    # --------------------------------------------------------
    # SELECT TARGET
    # --------------------------------------------------------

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

    # --------------------------------------------------------
    # LANDING DETECTION
    # --------------------------------------------------------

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

    # --------------------------------------------------------
    # CASCADED XY CONTROL
    # --------------------------------------------------------

    xy_error = target[:2] - p[:2]

    if armed and not landed:

        distance_to_target = float(
            np.linalg.norm(xy_error)
        )

        if distance_to_target > 1e-8:

            direction = (
                xy_error / distance_to_target
            )

            braking_speed = np.sqrt(
                2.0 * MAX_XY_ACCEL * distance_to_target
            )

            allowed_speed = min(
                MAX_XY_SPEED,
                braking_speed
            )

            desired_xy_velocity = (
                direction * allowed_speed
            )

        else:

            desired_xy_velocity = np.zeros(2)

        velocity_error = (
            desired_xy_velocity - v[:2]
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
            raw_acceleration - xy_accel_command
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

    # --------------------------------------------------------
    # VERTICAL CONTROL
    # --------------------------------------------------------

    a_z = (
        KP_Z*(target[2]-p[2])
        - KD_Z*v[2]
    )

    a_z = float(clamp(
        a_z, -3.0, 3.0
    ))

    # --------------------------------------------------------
    # ATTITUDE CONTROL
    # --------------------------------------------------------

    desired_roll, desired_pitch = (
        desired_attitude_from_xy(
            a_xy[0],
            a_xy[1],
            euler[2]
        )
    )

    desired_yaw = 0.0

    angle_error = np.array([
        desired_roll-euler[0],
        desired_pitch-euler[1],
        desired_yaw-euler[2]
    ])

    angle_error[2] = (
        angle_error[2]+np.pi
    ) % (2*np.pi)-np.pi

    torque_cmd = (
        KP_ATT*angle_error
        - KD_ATT*omega
    )

    torque_cmd = clamp(
        torque_cmd,
        -np.array([0.0015, 0.0015, 0.0007]),
        np.array([0.0015, 0.0015, 0.0007])
    )

    # --------------------------------------------------------
    # TOTAL THRUST
    # --------------------------------------------------------

    vertical_projection = max(
        0.65,
        np.cos(euler[0])*np.cos(euler[1])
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

    # --------------------------------------------------------
    # MOTOR RESPONSE
    # --------------------------------------------------------

    actual_motor += (
        desired_motor-actual_motor
    )*(DT/MOTOR_TAU)

    actual_motor = clamp(
        actual_motor, 0.0, 1.0
    )

    thrust_each = (
        actual_motor*MAX_THRUST_PER_MOTOR
    )

    motor_thrust[i] = thrust_each

    total_thrust = float(
        np.sum(thrust_each)
    )

    actual_thrust_log[i] = total_thrust

    # --------------------------------------------------------
    # ANGULAR DYNAMICS
    # --------------------------------------------------------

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

    # --------------------------------------------------------
    # TRANSLATIONAL DYNAMICS
    # --------------------------------------------------------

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

    # Ground contact

    if p[2] < 0.0:

        p[2] = 0.0

        if v[2] < 0.0:
            v[2] = 0.0

    pos[i] = p
    vel[i] = v
    att[i] = euler


# ============================================================
# 8. DIAGNOSTICS
# ============================================================

error = target_log - pos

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

# Return Home diagnostics

return_mask = (
    phase_log == "RETURN_HOME"
)

if np.any(return_mask):

    return_rms = float(
        np.sqrt(
            np.mean(horizontal_error[return_mask]**2)
        )
    )

    return_max_error = float(
        np.max(horizontal_error[return_mask])
    )

    last_return_index = np.where(
        return_mask
    )[0][-1]

    return_final_error = float(
        horizontal_error[last_return_index]
    )

    return_positions = pos[
        return_mask, :2
    ]

    closest_home_distance = float(
        np.min(
            np.linalg.norm(
                return_positions-HOME_XY,
                axis=1
            )
        )
    )

else:

    return_rms = float("nan")
    return_max_error = float("nan")
    return_final_error = float("nan")
    closest_home_distance = float("nan")

# Landing diagnostics

final_altitude = float(pos[-1, 2])
final_vertical_velocity = float(vel[-1, 2])

landing_detected = touchdown_time is not None

if landing_detected:

    time_from_wifi_loss = (
        touchdown_time-WIFI_LOSS_START
    )

else:

    time_from_wifi_loss = float("nan")


# ============================================================
# 9. PRINT RESULTS
# ============================================================

print("\n"+"="*64)
print("       ESP32-C3 MINI DRONE — V1.7 DIAGNOSTICS")
print("="*64)

print("\n--- MOTOR ARMING ---")

print(
    "Motors OFF before arming:",
    bool(
        np.all(
            motor_cmd[TIME < ARMING_TIME] == 0
        )
    )
)

print("\n--- TAKEOFF ---")

print(
    f"Maximum altitude: "
    f"{np.max(pos[:,2]):.3f} m"
)

print("\n--- HORIZONTAL CONTROL ---")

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
    f"Time of maximum error: "
    f"{TIME[max_index]:.3f} s"
)

print(
    f"RMS X/Y: "
    f"{np.sqrt(np.mean(error[:,0]**2)):.3f} / "
    f"{np.sqrt(np.mean(error[:,1]**2)):.3f} m"
)

print(
    f"Maximum commanded XY speed: "
    f"{np.max(np.linalg.norm(desired_velocity_log,axis=1)):.3f} m/s"
)

print(
    f"Maximum commanded XY acceleration: "
    f"{np.max(np.linalg.norm(desired_acceleration_log,axis=1)):.3f} m/s²"
)

print("\n--- RMS BY FLIGHT PHASE ---")

for name in phase_order:

    if name in phase_rms:

        print(
            f"{name}: {phase_rms[name]:.3f} m"
        )

print("\n--- RETURN HOME DETAILS ---")

print(
    f"Return Home RMS: {return_rms:.3f} m"
)

print(
    f"Return Home maximum error: "
    f"{return_max_error:.3f} m"
)

print(
    f"Return Home final tracking error: "
    f"{return_final_error:.3f} m"
)

print(
    f"Closest distance to Home: "
    f"{closest_home_distance:.3f} m"
)

print("\n--- ATTITUDE ---")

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
    f"Drone weight: {weight:.3f} N"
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
        f"Time from Wi-Fi loss to touchdown: "
        f"{time_from_wifi_loss:.2f} s"
    )

else:

    print("Touchdown time: NOT DETECTED")

print(
    f"Final altitude: {final_altitude:.4f} m"
)

print(
    f"Final vertical velocity: "
    f"{final_vertical_velocity:.4f} m/s"
)

print("\n--- WIND ---")

print(
    f"Maximum wind magnitude: "
    f"{np.max(np.linalg.norm(wind_log, axis=1)):.3f} m/s²"
)

print("\n--- LIMITATIONS ---")

print("Ideal position/velocity feedback is used.")
print("Parameters are illustrative, not measured.")
print("No real MPU6050 position estimation is simulated.")
print("Wind is a simplified acceleration disturbance.")
print("Simulation is not proof of real flight capability.")

print("="*64)


# ============================================================
# 10. PLOTS
# ============================================================

fig = plt.figure(figsize=(17, 12))

fig.suptitle(
    "ESP32-C3 MINI DRONE — V1.7",
    fontsize=16
)

# 3D trajectory

ax1 = fig.add_subplot(241, projection="3d")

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

ax1.scatter(
    HOME_XY[0],
    HOME_XY[1],
    0,
    marker="x",
    label="Home"
)

ax1.set_title("3D trajectory")
ax1.set_xlabel("X (m)")
ax1.set_ylabel("Y (m)")
ax1.set_zlabel("Z (m)")
ax1.legend(fontsize=7)

# Altitude

ax2 = fig.add_subplot(242)

ax2.plot(
    TIME,
    pos[:,2],
    label="Actual"
)

ax2.plot(
    TIME,
    target_log[:,2],
    "--",
    label="Target"
)

ax2.axvline(
    WIFI_LOSS_START,
    linestyle=":",
    label="Wi-Fi loss"
)

if landing_detected:

    ax2.axvline(
        touchdown_time,
        linestyle="--",
        label="Touchdown"
    )

ax2.set_title("Altitude and landing")
ax2.set_xlabel("Time (s)")
ax2.set_ylabel("m")
ax2.grid()
ax2.legend(fontsize=7)

# XY position

ax3 = fig.add_subplot(243)

ax3.plot(
    TIME,
    pos[:,0],
    label="X actual"
)

ax3.plot(
    TIME,
    target_log[:,0],
    "--",
    label="X target"
)

ax3.plot(
    TIME,
    pos[:,1],
    label="Y actual"
)

ax3.plot(
    TIME,
    target_log[:,1],
    "--",
    label="Y target"
)

ax3.axvline(
    RETURN_START_TIME,
    linestyle=":",
    label="Return starts"
)

ax3.set_title("XY position")
ax3.set_xlabel("Time (s)")
ax3.grid()
ax3.legend(fontsize=7)

# Attitude

ax4 = fig.add_subplot(244)

ax4.plot(
    TIME,
    np.rad2deg(att[:,0]),
    label="Roll"
)

ax4.plot(
    TIME,
    np.rad2deg(att[:,1]),
    label="Pitch"
)

ax4.plot(
    TIME,
    np.rad2deg(att[:,2]),
    label="Yaw"
)

ax4.set_title("Attitude")
ax4.set_xlabel("Time (s)")
ax4.set_ylabel("Degrees")
ax4.grid()
ax4.legend(fontsize=7)

# Motor thrust

ax5 = fig.add_subplot(245)

for m in range(4):

    ax5.plot(
        TIME,
        motor_thrust[:,m],
        label=f"Motor {m+1}"
    )

ax5.set_title("Motor thrust")
ax5.set_xlabel("Time (s)")
ax5.set_ylabel("N")
ax5.grid()
ax5.legend(fontsize=7)

# Horizontal tracking error

ax6 = fig.add_subplot(246)

ax6.plot(
    TIME,
    horizontal_error,
    label="Horizontal error"
)

ax6.axvline(
    TIME[max_index],
    linestyle="--",
    label="Maximum"
)

ax6.axvline(
    RETURN_START_TIME,
    linestyle=":",
    label="Return starts"
)

ax6.axvline(
    WIFI_LOSS_START,
    linestyle="-.",
    label="Wi-Fi loss"
)

ax6.set_title("Tracking error")
ax6.set_xlabel("Time (s)")
ax6.set_ylabel("m")
ax6.grid()
ax6.legend(fontsize=7)

# Safety

ax7 = fig.add_subplot(247)

ax7.plot(
    TIME,
    armed_log.astype(float),
    label="Armed"
)

ax7.plot(
    TIME,
    wifi_connected.astype(float),
    label="Wi-Fi"
)

ax7.plot(
    TIME,
    failsafe_log.astype(float),
    label="Failsafe"
)

ax7.plot(
    TIME,
    landed_log.astype(float),
    label="Landed"
)

ax7.set_title("Safety")
ax7.set_xlabel("Time (s)")
ax7.set_ylim(-0.1, 1.2)
ax7.grid()
ax7.legend(fontsize=7)

# Wind

ax8 = fig.add_subplot(248)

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

ax8.axvline(
    WIFI_LOSS_START,
    linestyle=":",
    label="Wi-Fi loss"
)

ax8.set_title("Wind disturbance")
ax8.set_xlabel("Time (s)")
ax8.set_ylabel("Acceleration (m/s²)")
ax8.grid()
ax8.legend(fontsize=7)

plt.tight_layout(
    rect=[0, 0, 1, 0.95]
)

plt.show()
