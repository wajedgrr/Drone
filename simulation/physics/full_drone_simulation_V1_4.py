
r"""
ESP32-C3 MINI DRONE — V1.4
Motor Arming, Smooth Takeoff & Flight Diagnostics
--------------------------------------------------
Educational simulation only.
All physical parameters are illustrative, not measured hardware data.

Features:
- 3D position and velocity simulation
- Simplified roll, pitch and yaw dynamics
- Four motors with first-order response
- Motor arming delay
- Gradual takeoff
- Horizontal position control
- Wind disturbance
- Wi-Fi failsafe with latched hold and controlled landing
- Flight phase diagnostics
- Maximum horizontal error and timestamp
- Motor thrust tracking diagnostics

Run from project root:
    .\.venv\Scripts\Activate.ps1
    python simulation/physics/full_drone_simulation.py

Dependencies:
    numpy
    matplotlib
"""

import numpy as np
import matplotlib.pyplot as plt

# ============================================================
# 1. SIMULATION SETTINGS
# ============================================================

DT = 0.005
DURATION = 24.0
STEPS = int(DURATION / DT)
TIME = np.arange(STEPS) * DT

# Motor arming and takeoff
ARMING_TIME = 1.0
TAKEOFF_RAMP_TIME = 2.0
TARGET_ALTITUDE = 1.0

# Wi-Fi failsafe
WIFI_LOSS_START = 13.0
WIFI_LOSS_END = 17.0
FAILSAFE_LAND_DELAY = 1.5
FAILSAFE_DESCENT_SPEED = 0.18

# Physical parameters (illustrative)
MASS = 0.060
G = 9.81
ARM = 0.055

MAX_THRUST_PER_MOTOR = 0.35
MOTOR_TAU = 0.045

MAX_TILT = np.deg2rad(22.0)
MAX_YAW_TORQUE = 0.0018

INERTIA = np.array([1.2e-4, 1.2e-4, 2.0e-4])
ANGULAR_DAMPING = np.array([2.0e-4, 2.0e-4, 2.5e-4])

LINEAR_DRAG = np.array([0.10, 0.10, 0.06])

# Position controller
KP_XY = 2.0
KD_XY = 2.3
KI_XY = 0.12

KP_Z = 3.0
KD_Z = 2.0

# Attitude controller
KP_ATT = np.array([0.016, 0.016, 0.0030])
KD_ATT = np.array([0.0022, 0.0022, 0.0012])

# ============================================================
# 2. HELPER FUNCTIONS
# ============================================================

def clamp(value, low, high):
    return np.minimum(np.maximum(value, low), high)


def rotation_matrix(roll, pitch, yaw):
    """Body-to-world rotation matrix using ZYX Euler convention."""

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


def desired_attitude_from_xy(ax_cmd, ay_cmd, yaw):
    """Convert horizontal acceleration into desired roll and pitch."""

    c = np.cos(yaw)
    s = np.sin(yaw)

    ax_body = c * ax_cmd + s * ay_cmd
    ay_body = -s * ax_cmd + c * ay_cmd

    pitch = np.arctan2(ax_body, G)
    roll = np.arctan2(-ay_body, G)

    return (
        float(clamp(roll, -MAX_TILT, MAX_TILT)),
        float(clamp(pitch, -MAX_TILT, MAX_TILT))
    )


def allocate_motors(total_thrust, tau_roll, tau_pitch, tau_yaw):
    """Simplified X-frame motor mixer."""

    hover_each = total_thrust / 4.0

    roll_delta = tau_roll / (4.0 * ARM)
    pitch_delta = tau_pitch / (4.0 * ARM)
    yaw_delta = tau_yaw / (4.0 * MAX_YAW_TORQUE)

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


def wind_at(t):
    """Horizontal wind disturbance in m/s²."""

    return np.array([
        0.22 * np.sin(0.75 * t)
        + (0.30 if 6.0 < t < 8.0 else 0.0),

        0.16 * np.sin(0.53 * t + 0.8)
    ])


# ============================================================
# 3. FLIGHT MISSION
# ============================================================

def mission_target(t):
    """
    Mission:
    0-1 s: Disarmed / ground
    1-3 s: Smooth takeoff
    3-7 s: First waypoint
    7-11 s: Second waypoint
    11-13 s: Return toward home
    13 s onward: Wi-Fi failsafe if connection is lost
    """

    if t < ARMING_TIME:
        return np.array([0.0, 0.0, 0.0])

    takeoff_progress = float(clamp(
        (t - ARMING_TIME) / TAKEOFF_RAMP_TIME,
        0.0,
        1.0
    ))

    if t < ARMING_TIME + TAKEOFF_RAMP_TIME:
        return np.array([
            0.0,
            0.0,
            TARGET_ALTITUDE * takeoff_progress
        ])

    if t < 7.0:
        return np.array([0.60, 0.0, TARGET_ALTITUDE])

    if t < 11.0:
        return np.array([0.60, 0.45, TARGET_ALTITUDE])

    return np.array([0.0, 0.0, TARGET_ALTITUDE])


# ============================================================
# 4. LOGGING ARRAYS
# ============================================================

pos = np.zeros((STEPS, 3))
vel = np.zeros((STEPS, 3))

att = np.zeros((STEPS, 3))
rates = np.zeros((STEPS, 3))

motor_cmd = np.zeros((STEPS, 4))
motor_thrust = np.zeros((STEPS, 4))

requested_total_thrust_log = np.zeros(STEPS)
actual_total_thrust_log = np.zeros(STEPS)

wind_log = np.zeros((STEPS, 2))

wifi_connected = np.ones(STEPS, dtype=bool)
armed_log = np.zeros(STEPS, dtype=bool)
failsafe_log = np.zeros(STEPS, dtype=bool)
landed_log = np.zeros(STEPS, dtype=bool)

target_log = np.zeros((STEPS, 3))
desired_att_log = np.zeros((STEPS, 2))

phase_log = np.empty(STEPS, dtype=object)

# ============================================================
# 5. INITIAL STATE
# ============================================================

p = np.array([0.0, 0.0, 0.0])
v = np.zeros(3)

euler = np.zeros(3)
omega = np.zeros(3)

actual_motor = np.zeros(4)

xy_integral = np.zeros(2)

# Failsafe state
failsafe_active = False
failsafe_start_time = None
failsafe_hold_point = None
failsafe_hold_altitude = None

landed = False

# ============================================================
# 6. MAIN SIMULATION LOOP
# ============================================================

for i, t in enumerate(TIME):

    # --------------------------------------------------------
    # Wi-Fi connection
    # --------------------------------------------------------

    wifi_ok = not (
        WIFI_LOSS_START <= t < WIFI_LOSS_END
    )

    wifi_connected[i] = wifi_ok

    # --------------------------------------------------------
    # Motor arming
    # --------------------------------------------------------

    armed = t >= ARMING_TIME and not landed

    # --------------------------------------------------------
    # Mission target
    # --------------------------------------------------------

    nominal_target = mission_target(t)

    # --------------------------------------------------------
    # Activate failsafe once, then keep it latched
    # --------------------------------------------------------

    if not wifi_ok and not failsafe_active and not landed:

        failsafe_active = True
        failsafe_start_time = t

        failsafe_hold_point = p[:2].copy()
        failsafe_hold_altitude = max(
            p[2],
            0.0
        )

    # --------------------------------------------------------
    # Select target and flight phase
    # --------------------------------------------------------

    if not armed:

        target = np.array([0.0, 0.0, 0.0])
        phase = "DISARMED"

    elif landed:

        target = np.array([0.0, 0.0, 0.0])
        phase = "LANDED"

    elif failsafe_active:

        target = np.zeros(3)

        target[:2] = failsafe_hold_point

        elapsed_failsafe = (
            t - failsafe_start_time
        )

        if elapsed_failsafe < FAILSAFE_LAND_DELAY:

            target[2] = failsafe_hold_altitude
            phase = "FAILSAFE_HOLD"

        else:

            descent_time = (
                elapsed_failsafe - FAILSAFE_LAND_DELAY
            )

            target[2] = max(
                0.0,
                failsafe_hold_altitude
                - FAILSAFE_DESCENT_SPEED * descent_time
            )

            phase = "FAILSAFE_LANDING"

    else:

        target = nominal_target.copy()

        if t < ARMING_TIME + TAKEOFF_RAMP_TIME:
            phase = "TAKEOFF"

        elif t < 11.0:
            phase = "WAYPOINT_NAVIGATION"

        else:
            phase = "RETURN_HOME"

    # --------------------------------------------------------
    # Landing detection
    # --------------------------------------------------------

    if (
        failsafe_active
        and p[2] <= 0.005
        and abs(v[2]) < 0.08
        and t > failsafe_start_time + FAILSAFE_LAND_DELAY
    ):

        landed = True
        armed = False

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
    # Position controller
    # --------------------------------------------------------

    xy_error = target[:2] - p[:2]

    if armed and not landed and not failsafe_active:

        xy_integral += xy_error * DT

        xy_integral[:] = clamp(
            xy_integral,
            -0.35,
            0.35
        )

    else:

        xy_integral[:] = 0.0

    a_xy = (
        KP_XY * xy_error
        - KD_XY * v[:2]
        + KI_XY * xy_integral
    )

    a_xy = clamp(a_xy, -2.5, 2.5)

    a_z = (
        KP_Z * (target[2] - p[2])
        - KD_Z * v[2]
    )

    a_z = float(clamp(a_z, -3.0, 3.0))

    # --------------------------------------------------------
    # Attitude controller
    # --------------------------------------------------------

    desired_roll, desired_pitch = desired_attitude_from_xy(
        a_xy[0],
        a_xy[1],
        euler[2]
    )

    desired_yaw = 0.0

    desired_att_log[i] = [
        desired_roll,
        desired_pitch
    ]

    angle_error = np.array([
        desired_roll - euler[0],
        desired_pitch - euler[1],
        desired_yaw - euler[2]
    ])

    angle_error[2] = (
        angle_error[2] + np.pi
    ) % (2.0 * np.pi) - np.pi

    torque_cmd = (
        KP_ATT * angle_error
        - KD_ATT * omega
    )

    torque_cmd = clamp(
        torque_cmd,
        -np.array([0.0015, 0.0015, 0.0007]),
        np.array([0.0015, 0.0015, 0.0007])
    )

    # --------------------------------------------------------
    # Total thrust request
    # --------------------------------------------------------

    vertical_projection = max(
        0.65,
        np.cos(euler[0]) * np.cos(euler[1])
    )

    total_thrust_cmd = (
        MASS * (G + a_z) / vertical_projection
    )

    total_thrust_cmd = float(clamp(
        total_thrust_cmd,
        0.0,
        4.0 * MAX_THRUST_PER_MOTOR
    ))

    # --------------------------------------------------------
    # Motor arming interlock
    # --------------------------------------------------------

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

    requested_total_thrust_log[i] = total_thrust_cmd

    motor_cmd[i] = desired_motor

    # --------------------------------------------------------
    # Motor first-order response
    # --------------------------------------------------------

    actual_motor += (
        desired_motor - actual_motor
    ) * (DT / MOTOR_TAU)

    actual_motor = clamp(
        actual_motor,
        0.0,
        1.0
    )

    thrust_each = (
        actual_motor * MAX_THRUST_PER_MOTOR
    )

    motor_thrust[i] = thrust_each

    total_thrust = float(np.sum(thrust_each))

    actual_total_thrust_log[i] = total_thrust

    # --------------------------------------------------------
    # Angular dynamics
    # --------------------------------------------------------

    angular_acc = (
        torque_cmd - ANGULAR_DAMPING * omega
    ) / INERTIA

    omega += angular_acc * DT

    euler += omega * DT

    euler[0:2] = clamp(
        euler[0:2],
        -np.deg2rad(50),
        np.deg2rad(50)
    )

    euler[2] = (
        euler[2] + np.pi
    ) % (2.0 * np.pi) - np.pi

    # --------------------------------------------------------
    # Translational dynamics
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
        thrust_world / MASS
        - np.array([0.0, 0.0, G])
    )

    acceleration[:2] += wind

    acceleration -= LINEAR_DRAG * v

    v += acceleration * DT

    p += v * DT

    # --------------------------------------------------------
    # Ground contact
    # --------------------------------------------------------

    if p[2] < 0.0:

        p[2] = 0.0

        if v[2] < 0.0:
            v[2] = 0.0

    # Save state
    pos[i] = p
    vel[i] = v

    att[i] = euler
    rates[i] = omega


# ============================================================
# 7. FLIGHT DIAGNOSTICS
# ============================================================

error_x = target_log[:, 0] - pos[:, 0]
error_y = target_log[:, 1] - pos[:, 1]

horizontal_error = np.linalg.norm(
    pos[:, :2] - target_log[:, :2],
    axis=1
)

altitude_error = np.abs(
    pos[:, 2] - target_log[:, 2]
)

max_horizontal_index = int(
    np.argmax(horizontal_error)
)

max_horizontal_error = float(
    horizontal_error[max_horizontal_index]
)

max_horizontal_error_time = float(
    TIME[max_horizontal_index]
)

max_altitude = float(np.max(pos[:, 2]))

max_error_x = float(
    np.max(np.abs(error_x))
)

max_error_y = float(
    np.max(np.abs(error_y))
)

rms_error_x = float(
    np.sqrt(np.mean(error_x ** 2))
)

rms_error_y = float(
    np.sqrt(np.mean(error_y ** 2))
)

max_tilt_deg = float(
    np.rad2deg(np.max(np.abs(att[:, :2])))
)

weight = MASS * G

peak_total_thrust = float(
    np.max(actual_total_thrust_log)
)

peak_requested_thrust = float(
    np.max(requested_total_thrust_log)
)

peak_twr = peak_total_thrust / weight

# Motor command saturation
motor_saturation_percent = (
    100.0 * np.mean(motor_cmd >= 0.999)
)

# Thrust tracking error after motor response settles
thrust_tracking_error = (
    requested_total_thrust_log
    - actual_total_thrust_log
)

stable_motor_mask = (
    armed_log
    & (TIME >= ARMING_TIME + 0.5)
    & (~landed_log)
)

if np.any(stable_motor_mask):

    max_stable_thrust_error = float(
        np.max(
            np.abs(
                thrust_tracking_error[stable_motor_mask]
            )
        )
    )

else:

    max_stable_thrust_error = 0.0

# Check that commands are zero before arming
prearm_mask = TIME < ARMING_TIME

motors_off_before_arming = bool(
    np.all(motor_cmd[prearm_mask] == 0.0)
)

# ============================================================
# 8. PRINT RESULTS
# ============================================================

print("\n")
print("=" * 58)
print("       ESP32-C3 MINI DRONE — V1.4 DIAGNOSTICS")
print("=" * 58)

print("\n--- MOTOR ARMING ---")

print(f"Arming delay: {ARMING_TIME:.2f} s")

print(
    f"Motors OFF before arming: "
    f"{motors_off_before_arming}"
)

print(
    f"First armed time: "
    f"{TIME[np.argmax(armed_log)]:.3f} s"
)

print("\n--- TAKEOFF ---")

print(f"Takeoff ramp duration: {TAKEOFF_RAMP_TIME:.2f} s")

print(f"Target altitude: {TARGET_ALTITUDE:.2f} m")

print(f"Maximum altitude: {max_altitude:.3f} m")

print("\n--- POSITION CONTROL ---")

print(
    f"Final position X/Y/Z: "
    f"{pos[-1,0]:.3f} / "
    f"{pos[-1,1]:.3f} / "
    f"{pos[-1,2]:.3f} m"
)

print(
    f"Maximum horizontal error: "
    f"{max_horizontal_error:.3f} m"
)

print(
    f"Time of maximum horizontal error: "
    f"{max_horizontal_error_time:.3f} s"
)

print(
    f"Maximum absolute X error: "
    f"{max_error_x:.3f} m"
)

print(
    f"Maximum absolute Y error: "
    f"{max_error_y:.3f} m"
)

print(
    f"RMS X/Y error: "
    f"{rms_error_x:.3f} / "
    f"{rms_error_y:.3f} m"
)

print("\n--- ATTITUDE ---")

print(
    f"Maximum roll/pitch magnitude: "
    f"{max_tilt_deg:.2f} deg"
)

print("\n--- MOTORS ---")

print(
    f"Peak requested thrust: "
    f"{peak_requested_thrust:.3f} N"
)

print(
    f"Peak actual thrust: "
    f"{peak_total_thrust:.3f} N"
)

print(
    f"Maximum thrust tracking error "
    f"after motor stabilization: "
    f"{max_stable_thrust_error:.3f} N"
)

print(
    f"Motor command saturation samples: "
    f"{motor_saturation_percent:.2f}%"
)

print(f"Drone weight: {weight:.3f} N")

print(f"Peak thrust-to-weight ratio: {peak_twr:.2f}")

print("\n--- WIFI FAILSAFE ---")

print(
    f"Wi-Fi loss simulated: "
    f"{np.any(~wifi_connected)}"
)

print(
    f"Failsafe activated: "
    f"{np.any(failsafe_log)}"
)

print(
    f"Drone landed: "
    f"{bool(np.any(landed_log))}"
)

print(
    f"Final phase: "
    f"{phase_log[-1]}"
)

print("\n--- FLIGHT PHASES ---")

for phase_name in np.unique(phase_log):

    mask = phase_log == phase_name

    if np.any(mask):

        print(
            f"{phase_name}: "
            f"{TIME[np.where(mask)[0][0]]:.2f} s "
            f"to "
            f"{TIME[np.where(mask)[0][-1]]:.2f} s"
        )

print("\n--- MODEL LIMITATIONS ---")

print(
    "All parameters are illustrative, "
    "not measured hardware data."
)

print(
    "This is a simplified simulation, "
    "not proof of real flight capability."
)

print("=" * 58)


# ============================================================
# 9. PLOTS
# ============================================================

fig = plt.figure(figsize=(17, 12))

fig.suptitle(
    "ESP32-C3 MINI DRONE — V1.4",
    fontsize=16
)

# ------------------------------------------------------------
# 3D trajectory
# ------------------------------------------------------------

ax1 = fig.add_subplot(241, projection="3d")

ax1.plot(
    pos[:, 0],
    pos[:, 1],
    pos[:, 2],
    label="Drone trajectory"
)

ax1.plot(
    target_log[:, 0],
    target_log[:, 1],
    target_log[:, 2],
    "--",
    label="Target"
)

ax1.set_xlabel("X (m)")
ax1.set_ylabel("Y (m)")
ax1.set_zlabel("Z (m)")
ax1.set_title("3D trajectory")
ax1.legend(fontsize=7)

# ------------------------------------------------------------
# Altitude
# ------------------------------------------------------------

ax2 = fig.add_subplot(242)

ax2.plot(
    TIME,
    pos[:, 2],
    label="Actual altitude"
)

ax2.plot(
    TIME,
    target_log[:, 2],
    "--",
    label="Target altitude"
)

ax2.set_xlabel("Time (s)")
ax2.set_ylabel("Altitude (m)")
ax2.set_title("Altitude control")
ax2.grid(True)
ax2.legend(fontsize=7)

# ------------------------------------------------------------
# XY position
# ------------------------------------------------------------

ax3 = fig.add_subplot(243)

ax3.plot(
    TIME,
    pos[:, 0],
    label="X actual"
)

ax3.plot(
    TIME,
    target_log[:, 0],
    "--",
    label="X target"
)

ax3.plot(
    TIME,
    pos[:, 1],
    label="Y actual"
)

ax3.plot(
    TIME,
    target_log[:, 1],
    "--",
    label="Y target"
)

ax3.set_xlabel("Time (s)")
ax3.set_ylabel("Position (m)")
ax3.set_title("XY position")
ax3.grid(True)
ax3.legend(fontsize=7)

# ------------------------------------------------------------
# Attitude
# ------------------------------------------------------------

ax4 = fig.add_subplot(244)

ax4.plot(
    TIME,
    np.rad2deg(att[:, 0]),
    label="Roll"
)

ax4.plot(
    TIME,
    np.rad2deg(att[:, 1]),
    label="Pitch"
)

ax4.plot(
    TIME,
    np.rad2deg(att[:, 2]),
    label="Yaw"
)

ax4.set_xlabel("Time (s)")
ax4.set_ylabel("Degrees")
ax4.set_title("Attitude")
ax4.grid(True)
ax4.legend(fontsize=7)

# ------------------------------------------------------------
# Motor thrust
# ------------------------------------------------------------

ax5 = fig.add_subplot(245)

for m in range(4):

    ax5.plot(
        TIME,
        motor_thrust[:, m],
        label=f"Motor {m+1}"
    )

ax5.set_xlabel("Time (s)")
ax5.set_ylabel("Thrust (N)")
ax5.set_title("Motor thrust")
ax5.grid(True)
ax5.legend(fontsize=7)

# ------------------------------------------------------------
# Horizontal error
# ------------------------------------------------------------

ax6 = fig.add_subplot(246)

ax6.plot(
    TIME,
    horizontal_error,
    label="Horizontal error"
)

ax6.axvline(
    max_horizontal_error_time,
    linestyle="--",
    label="Maximum error time"
)

ax6.set_xlabel("Time (s)")
ax6.set_ylabel("Error (m)")
ax6.set_title("Horizontal tracking error")
ax6.grid(True)
ax6.legend(fontsize=7)

# ------------------------------------------------------------
# Arming / Wi-Fi / Failsafe
# ------------------------------------------------------------

ax7 = fig.add_subplot(247)

ax7.plot(
    TIME,
    armed_log.astype(float),
    label="Armed"
)

ax7.plot(
    TIME,
    wifi_connected.astype(float),
    label="Wi-Fi connected"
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

ax7.set_xlabel("Time (s)")
ax7.set_title("Arming and safety")
ax7.set_ylim(-0.1, 1.2)
ax7.grid(True)
ax7.legend(fontsize=7)

# ------------------------------------------------------------
# Wind
# ------------------------------------------------------------

ax8 = fig.add_subplot(248)

ax8.plot(
    TIME,
    wind_log[:, 0],
    label="Wind X"
)

ax8.plot(
    TIME,
    wind_log[:, 1],
    label="Wind Y"
)

ax8.set_xlabel("Time (s)")
ax8.set_ylabel("Acceleration (m/s²)")
ax8.set_title("Wind disturbance")
ax8.grid(True)
ax8.legend(fontsize=7)

plt.tight_layout(rect=[0, 0, 1, 0.95])

plt.show()