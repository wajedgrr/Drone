import numpy as np
import matplotlib.pyplot as plt
from dataclasses import dataclass

# MINI DRONE SIMULATOR V2.6 — simulated MPU6050 attitude estimation
# Educational model only. Parameters are illustrative, not measured.

@dataclass
class Config:
    dt: float = 0.005
    duration: float = 40.0
    mass: float = 0.060
    gravity: float = 9.81
    arm: float = 0.055
    max_motor_thrust: float = 0.35
    motor_tau: float = 0.045
    Ix: float = 0.00012
    Iy: float = 0.00012
    Iz: float = 0.00020
    angular_damping: float = 0.000015
    drag_xy: float = 0.12
    drag_z: float = 0.08
    max_tilt_deg: float = 18.0
    arm_time: float = 1.0
    takeoff_duration: float = 2.0
    target_altitude: float = 1.0
    wifi_loss_start: float = 26.0
    wifi_loss_end: float = 30.0
    failsafe_hold: float = 1.5
    landing_speed: float = 0.18
    max_xy_speed: float = 0.45
    max_xy_accel: float = 1.5
    max_jerk: float = 4.0
    kp_position: float = 0.90
    kp_velocity: float = 3.2
    ki_velocity: float = 0.04
    waypoint_blend_duration: float = 2.0
    imu_gyro_bias_dps: tuple = (0.12, -0.08, 0.20)
    imu_gyro_noise_dps: float = 0.18
    imu_accel_noise_g: float = 0.012
    imu_accel_delay_samples: int = 2
    complementary_alpha: float = 0.985
    kp_altitude: float = 2.5
    kd_altitude: float = 1.5
    kp_angle: float = 5.0
    kd_rate: float = 2.5
    kp_yaw: float = 2.0
    kd_yaw: float = 0.08

C = Config()
DT = C.dt
N = int(C.duration / DT)
G = C.gravity
WEIGHT = C.mass * G
MAX_TILT = np.deg2rad(C.max_tilt_deg)
YAW_RATIO = 0.012

def clamp(x, lo, hi):
    return np.clip(x, lo, hi)

def quintic(u):
    u = clamp(u, 0.0, 1.0)
    return 10*u**3 - 15*u**4 + 6*u**5

def rotation_matrix(roll, pitch, yaw):
    cr, sr = np.cos(roll), np.sin(roll)
    cp, sp = np.cos(pitch), np.sin(pitch)
    cy, sy = np.cos(yaw), np.sin(yaw)
    Rx = np.array([[1,0,0],[0,cr,-sr],[0,sr,cr]])
    Ry = np.array([[cp,0,sp],[0,1,0],[-sp,0,cp]])
    Rz = np.array([[cy,-sy,0],[sy,cy,0],[0,0,1]])
    return Rz @ Ry @ Rx

# Quad-X layout: FL, FR, RR, RL
a = C.arm / np.sqrt(2)
MOTOR_POS = np.array([[a,a,0],[a,-a,0],[-a,-a,0],[-a,a,0]])
SPIN = np.array([1.,-1.,1.,-1.])

# Maps motor thrust to [collective, roll torque, pitch torque, yaw torque].
ALLOC = np.zeros((4,4))
for i, (x,y,_) in enumerate(MOTOR_POS):
    ALLOC[0,i] = 1.0
    ALLOC[1,i] = y
    ALLOC[2,i] = -x
    ALLOC[3,i] = SPIN[i] * YAW_RATIO
if np.linalg.matrix_rank(ALLOC) != 4:
    raise RuntimeError("Motor allocation matrix is singular.")

class SimulatedMPU6050:
    """Synthetic 6-axis IMU. Values are illustrative, not hardware-calibrated."""
    def __init__(self):
        self.bias = np.deg2rad(np.array(C.imu_gyro_bias_dps, dtype=float))
        self.rng = np.random.default_rng(2605)
        self.accel_queue = []
        self.estimated_angles = np.zeros(3)
        self.last_accel_angles = np.zeros(2)
        self.accepted = 0
        self.rejected = 0

    def update(self, true_angles, true_rates, specific_force_body):
        gyro = true_rates + self.bias + np.deg2rad(C.imu_gyro_noise_dps) * self.rng.normal(size=3)
        accel = specific_force_body + C.imu_accel_noise_g * G * self.rng.normal(size=3)
        self.accel_queue.append(accel)
        delay = max(0, int(C.imu_accel_delay_samples))
        delayed = self.accel_queue[-1-delay] if len(self.accel_queue) > delay else accel

        ax, ay, az = delayed
        accel_angles = np.array([np.arctan2(ay, az), np.arctan2(-ax, np.sqrt(ay*ay+az*az))])
        # Reject accelerometer correction when measured magnitude is far from 1 g.
        magnitude_g = np.linalg.norm(delayed) / G
        valid = 0.85 <= magnitude_g <= 1.15
        alpha = C.complementary_alpha
        self.estimated_angles += gyro * DT
        if valid:
            self.estimated_angles[:2] = (alpha*self.estimated_angles[:2]
                                          + (1-alpha)*accel_angles)
            self.accepted += 1
        else:
            self.rejected += 1
        # Yaw has no magnetometer reference and therefore drifts.
        return self.estimated_angles.copy(), gyro.copy(), valid, magnitude_g

class Controller:
    def __init__(self):
        self.xy_i = np.zeros(2)
        self.prev_accel = np.zeros(2)

    def xy_accel(self, pos, vel, target_xy, target_velocity):
        # Feedforward follows the planned trajectory; feedback corrects tracking error.
        error = target_xy - pos[:2]
        v_target = target_velocity + C.kp_position * error
        speed = np.linalg.norm(v_target)
        if speed > C.max_xy_speed:
            v_target *= C.max_xy_speed / speed
        v_error = v_target - vel[:2]
        self.xy_i = clamp(self.xy_i + v_error*DT, -1.0, 1.0)
        accel = C.kp_velocity*v_error + C.ki_velocity*self.xy_i
        mag = np.linalg.norm(accel)
        if mag > C.max_xy_accel:
            accel *= C.max_xy_accel/mag
        delta = accel - self.prev_accel
        max_delta = C.max_jerk*DT
        dmag = np.linalg.norm(delta)
        if dmag > max_delta:
            delta *= max_delta/dmag
        self.prev_accel += delta
        return self.prev_accel.copy()

    def altitude_thrust(self, z, vz, target_z):
        az = C.kp_altitude*(target_z-z) - C.kd_altitude*vz
        return clamp(C.mass*(G+az), 0.0, 4*C.max_motor_thrust)

    def attitude_torque(self, angles, rates, desired):
        e = desired - angles
        return np.array([
            C.Ix*(C.kp_angle*e[0] - C.kd_rate*rates[0]),
            C.Iy*(C.kp_angle*e[1] - C.kd_rate*rates[1]),
            C.Iz*(C.kp_yaw*e[2] - C.kd_yaw*rates[2])
        ])

def allocate_motors(total, torque):
    raw = np.linalg.solve(ALLOC, np.array([total, *torque]))
    limited = clamp(raw, 0.0, C.max_motor_thrust)
    return limited, raw, not np.allclose(raw, limited, atol=1e-9)

def mixer_test():
    print("\\n========== MOTOR MIXER TEST ==========")
    for i in range(4):
        f = np.zeros(4)
        f[i] = 0.10
        wrench = ALLOC @ f
        print(f"M{i+1}: thrust={wrench[0]:.3f} N, "
              f"roll={wrench[1]:+.5f} Nm, pitch={wrench[2]:+.5f} Nm, "
              f"yaw={wrench[3]:+.5f} Nm")
    print(f"Allocation matrix rank: {np.linalg.matrix_rank(ALLOC)}/4")
    print("======================================")

def simulate(use_imu=True):
    pos = np.zeros(3)
    vel = np.zeros(3)
    angles = np.zeros(3)
    rates = np.zeros(3)
    motors = np.zeros(4)
    ctrl = Controller()
    imu = SimulatedMPU6050()
    estimated_angles = np.zeros(3)
    estimated_rates = np.zeros(3)

    home_xy = np.zeros(2)
    target_xy = home_xy.copy()
    target_velocity = np.zeros(2)
    target_z = 0.0

    phase = "DISARMED"
    return_start_xy = None
    return_start_time = 11.0
    return_duration = 4.0
    waypoint2_start_xy = np.array([0.60, 0.0])
    waypoint2_end_xy = np.array([0.60, 0.45])
    waypoint2_start_time = 7.0
    waypoint2_duration = C.waypoint_blend_duration

    # Separate Wi-Fi failsafe state; never reused by waypoint return.
    failsafe_time = None
    failsafe_hold_xy = None
    failsafe_hold_z = None
    landing_start_z = None
    touchdown_time = None
    landing_locked = False

    logs = {k: [] for k in (
        "time position velocity angles estimated_angles motors requested actual phase wifi "
        "saturated desired_angles target_xy target_velocity target_z wind imu_valid imu_mag_g"
    ).split()}

    for k in range(N):
        t = k*DT
        wifi_ok = not (C.wifi_loss_start <= t < C.wifi_loss_end)
        requested_total = 0.0
        desired_torque = np.zeros(3)
        desired_angles = np.zeros(3)
        raw_motor = np.zeros(4)
        saturated = False

        if landing_locked:
            phase = "LANDED"
            motor_command = np.zeros(4)
        elif t < C.arm_time:
            phase = "DISARMED"
            motor_command = np.zeros(4)
        else:
            if t < C.arm_time + C.takeoff_duration:
                phase = "TAKEOFF"
                target_z = C.target_altitude * quintic(
                    (t-C.arm_time)/C.takeoff_duration)
                target_xy = home_xy.copy()
                target_velocity = np.zeros(2)
            elif failsafe_time is None:
                phase = "NAVIGATION"

            # Smooth quintic waypoint transition with analytical velocity feedforward.
            if failsafe_time is None:
                if t < waypoint2_start_time:
                    target_xy = waypoint2_start_xy.copy()
                    target_velocity = np.zeros(2)
                elif t < waypoint2_start_time + waypoint2_duration:
                    u = clamp((t-waypoint2_start_time)/waypoint2_duration, 0.0, 1.0)
                    q = quintic(u)
                    qdot = (30*u**2 - 60*u**3 + 30*u**4) / waypoint2_duration
                    delta = waypoint2_end_xy - waypoint2_start_xy
                    target_xy = waypoint2_start_xy + q*delta
                    target_velocity = qdot*delta
                elif t < return_start_time:
                    target_xy = waypoint2_end_xy.copy()
                    target_velocity = np.zeros(2)
                else:
                    if return_start_xy is None:
                        return_start_xy = pos[:2].copy()
                    u = clamp((t-return_start_time)/return_duration, 0.0, 1.0)
                    q = quintic(u)
                    qdot = (30*u**2 - 60*u**3 + 30*u**4) / return_duration
                    delta = home_xy - return_start_xy
                    target_xy = return_start_xy + q*delta
                    target_velocity = qdot*delta
                    phase = "RETURN_HOME"

            # Latch the actual location once, at the first lost Wi-Fi sample.
            if not wifi_ok and failsafe_time is None:
                failsafe_time = t
                failsafe_hold_xy = pos[:2].copy()
                failsafe_hold_z = float(pos[2])
                landing_start_z = float(pos[2])
                phase = "FAILSAFE_HOLD"

            if failsafe_time is not None:
                elapsed = t-failsafe_time
                target_xy = failsafe_hold_xy.copy()
                target_velocity = np.zeros(2)
                if elapsed < C.failsafe_hold:
                    phase = "FAILSAFE_HOLD"
                    target_z = failsafe_hold_z
                else:
                    phase = "FAILSAFE_LANDING"
                    target_z = max(
                        0.0,
                        landing_start_z-C.landing_speed*(elapsed-C.failsafe_hold)
                    )

            accel_xy = ctrl.xy_accel(pos, vel, target_xy, target_velocity)
            desired_angles = np.array([
                clamp(-accel_xy[1]/G, -MAX_TILT, MAX_TILT),
                clamp(accel_xy[0]/G, -MAX_TILT, MAX_TILT),
                0.0
            ])
            requested_total = ctrl.altitude_thrust(pos[2], vel[2], target_z)
            feedback_angles = estimated_angles if use_imu else angles
            feedback_rates = estimated_rates if use_imu else rates
            desired_torque = ctrl.attitude_torque(feedback_angles, feedback_rates, desired_angles)
            motor_command, raw_motor, saturated = allocate_motors(
                requested_total, desired_torque)

        # First-order motor response; immediate stop after confirmed landing.
        if landing_locked:
            motors[:] = 0.0
        else:
            motors += (motor_command-motors)*(DT/C.motor_tau)
            motors = clamp(motors, 0.0, C.max_motor_thrust)

        total_thrust = float(np.sum(motors))

        # Physical torques from the four individual motors.
        torque = np.zeros(3)
        for i, (x,y,_) in enumerate(MOTOR_POS):
            torque[0] += y*motors[i]
            torque[1] += -x*motors[i]
            torque[2] += SPIN[i]*YAW_RATIO*motors[i]

        # Specific force in body coordinates: gravity plus translational acceleration.
        if not landing_locked:
            # The translational acceleration is computed below; this first-order
            # attitude estimate uses the previous-step acceleration estimate.
            pass
        inertia = np.array([C.Ix,C.Iy,C.Iz])
        if not landing_locked:
            ang_momentum = inertia*rates
            ang_accel = (torque-C.angular_damping*rates
                         -np.cross(rates,ang_momentum))/inertia
            rates += ang_accel*DT
            angles += rates*DT
            angles[0] = clamp(angles[0], -np.pi/2, np.pi/2)
            angles[1] = clamp(angles[1], -np.pi/2, np.pi/2)

        # Repeatable wind disturbances, expressed as acceleration.
        wind = np.zeros(3)
        if 8.0 < t < 12.0:
            wind[0] = 0.45
        if 17.0 < t < 20.0:
            wind[1] = -0.40
        if 27.0 < t < 29.0:
            wind[:2] = [0.35, 0.30]

        if not landing_locked:
            thrust_world = rotation_matrix(*angles) @ np.array([0.,0.,total_thrust])
            drag = np.array([-C.drag_xy*vel[0], -C.drag_xy*vel[1],
                             -C.drag_z*vel[2]])
            gravity_force = np.array([0.,0.,-WEIGHT])
            acceleration = (thrust_world+gravity_force+drag+C.mass*wind)/C.mass
            # Accelerometer measures specific force (non-gravitational acceleration)
            # expressed in body coordinates. This includes translational effects.
            specific_force_world = acceleration - np.array([0.0, 0.0, -G])
            specific_force_body = rotation_matrix(*angles).T @ specific_force_world
            estimated_angles, estimated_rates, accel_valid, accel_mag_g = imu.update(
                angles, rates, specific_force_body)
            vel += acceleration*DT
            pos += vel*DT

            # Only count touchdown after the failsafe has commanded landing.
            if pos[2] <= 0.0:
                pos[2] = 0.0
                if vel[2] < 0.0:
                    vel[2] = 0.0
                if failsafe_time is not None and phase == "FAILSAFE_LANDING":
                    if touchdown_time is None:
                        touchdown_time = t
                    landing_locked = True
                    phase = "LANDED"
                    motors[:] = 0.0
                    vel[:] = 0.0
                    rates[:] = 0.0

        logs["time"].append(t)
        logs["position"].append(pos.copy())
        logs["velocity"].append(vel.copy())
        logs["angles"].append(angles.copy())
        logs["estimated_angles"].append(estimated_angles.copy())
        logs["motors"].append(motors.copy())
        logs["requested"].append(requested_total)
        logs["actual"].append(total_thrust)
        logs["phase"].append(phase)
        logs["wifi"].append(wifi_ok)
        logs["saturated"].append(saturated)
        logs["desired_angles"].append(desired_angles.copy())
        logs["target_xy"].append(target_xy.copy())
        logs["target_velocity"].append(target_velocity.copy())
        logs["target_z"].append(target_z)
        logs["wind"].append(wind.copy())
        logs["imu_valid"].append(accel_valid if 'accel_valid' in locals() else False)
        logs["imu_mag_g"].append(accel_mag_g if 'accel_mag_g' in locals() else 1.0)

    result = {k: np.asarray(v) for k,v in logs.items()}
    result["imu_accepted"] = np.array(imu.accepted)
    result["imu_rejected"] = np.array(imu.rejected)
    return result, touchdown_time

def main():
    mixer_test()
    ideal, ideal_touchdown = simulate(use_imu=False)
    d, touchdown = simulate(use_imu=True)
    t, p = d["time"], d["position"]
    ang = np.rad2deg(d["angles"])
    motors = d["motors"]
    airborne = p[:,2] > 0.05
    distance = np.linalg.norm(p[:,:2], axis=1)
    xy_error = d["target_xy"] - p[:,:2]
    tracking_error = np.linalg.norm(xy_error, axis=1)
    flight_mask = airborne & (d["phase"] != "LANDED")

    print("\\n========== DRONE SIMULATION V2.6 — MPU6050 ==========")
    print(f"Mass: {C.mass:.3f} kg | Weight: {WEIGHT:.3f} N")
    print(f"Ideal-feedback baseline touchdown: {ideal_touchdown is not None}")
    print(f"Sensor-based touchdown: {touchdown is not None}")
    print(f"Maximum altitude: {np.max(p[:,2]):.3f} m")
    print(f"Final position X/Y/Z: {p[-1,0]:.3f} / {p[-1,1]:.3f} / {p[-1,2]:.3f} m")
    if np.any(airborne):
        print(f"Maximum horizontal distance from home: {np.max(distance[airborne]):.3f} m")
        print(f"Final horizontal distance from home: {np.linalg.norm(p[-1,:2]):.3f} m")
        print(f"Maximum horizontal speed: {np.max(np.linalg.norm(d['velocity'][:,:2], axis=1)):.3f} m/s")
        print(f"RMS tracking error to active target: "
              f"{np.sqrt(np.mean(tracking_error[flight_mask]**2)):.3f} m")
        print(f"Mean tracking error: {np.mean(tracking_error[flight_mask]):.3f} m")
        print(f"Maximum tracking error: {np.max(tracking_error[flight_mask]):.3f} m")
        for phase_name in ("TAKEOFF", "NAVIGATION", "RETURN_HOME", "FAILSAFE_HOLD", "FAILSAFE_LANDING"):
            mask = flight_mask & (d["phase"] == phase_name)
            if np.any(mask):
                print(f"  {phase_name} RMS tracking error: "
                      f"{np.sqrt(np.mean(tracking_error[mask]**2)):.3f} m")
    est_deg = np.rad2deg(d["estimated_angles"])
    attitude_error = np.rad2deg(d["estimated_angles"] - d["angles"])
    print(f"Maximum absolute roll/pitch: {np.max(np.abs(ang[:,:2])):.2f} deg")
    print(f"IMU roll/pitch/yaw estimation RMSE: "
          f"{np.sqrt(np.mean(attitude_error[:,0]**2)):.3f} / "
          f"{np.sqrt(np.mean(attitude_error[:,1]**2)):.3f} / "
          f"{np.sqrt(np.mean(attitude_error[:,2]**2)):.3f} deg")
    print(f"Accelerometer corrections accepted/rejected: "
          f"{int(d['imu_accepted'])} / {int(d['imu_rejected'])}")
    print(f"Accelerometer gate acceptance: {100*np.mean(d['imu_valid']):.1f}%")
    peak = np.max(d["actual"])
    print(f"Peak actual thrust: {peak:.3f} N")
    print(f"Peak thrust-to-weight ratio: {peak/WEIGHT:.2f}")
    print(f"Motor command saturation samples: {100*np.mean(d['saturated']):.2f}%")
    print(f"Maximum simulated wind acceleration: {np.max(np.linalg.norm(d['wind'], axis=1)):.2f} m/s^2")
    print(f"Wi-Fi loss simulated: {not np.all(d['wifi'])}")
    print(f"Touchdown detected: {touchdown is not None}")
    if touchdown is not None:
        print(f"Touchdown time: {touchdown:.2f} s")
    print(f"Final phase: {d['phase'][-1]}")
    print("============================================\\n")

    fig, ax = plt.subplots(3,2,figsize=(14,11))
    ax[0,0].plot(t,p[:,0],label="X")
    ax[0,0].plot(t,p[:,1],label="Y")
    ax[0,0].plot(t,d["target_xy"][:,0],"--",alpha=0.7,label="Target X")
    ax[0,0].plot(t,d["target_xy"][:,1],"--",alpha=0.7,label="Target Y")
    ax[0,0].set_title("Horizontal position"); ax[0,0].set_ylabel("m")
    ax[0,0].legend(); ax[0,0].grid()

    ax[0,1].plot(t,p[:,2],label="Altitude")
    ax[0,1].axhline(C.target_altitude,ls="--",label="Target")
    ax[0,1].set_title("Altitude"); ax[0,1].set_ylabel("m")
    ax[0,1].legend(); ax[0,1].grid()

    ax[1,0].plot(t,ang[:,0],label="Roll")
    ax[1,0].plot(t,ang[:,1],label="Pitch")
    ax[1,0].plot(t,ang[:,2],label="Yaw")
    ax[1,0].set_title("Attitude"); ax[1,0].set_ylabel("degrees")
    ax[1,0].legend(); ax[1,0].grid()

    for i in range(4):
        ax[1,1].plot(t,motors[:,i],label=f"M{i+1}")
    ax[1,1].set_title("Individual motor thrust"); ax[1,1].set_ylabel("N")
    ax[1,1].legend(); ax[1,1].grid()

    ax[2,0].plot(t,d["actual"],label="Actual")
    ax[2,0].plot(t,d["requested"],"--",label="Requested")
    ax[2,0].axhline(WEIGHT,ls=":",label="Weight")
    ax[2,0].set_title("Total thrust"); ax[2,0].set_ylabel("N")
    ax[2,0].legend(); ax[2,0].grid()

    ax[2,1].plot(p[:,0],p[:,1],label="Flight path")
    ax[2,1].plot(d["target_xy"][:,0],d["target_xy"][:,1],"--",alpha=0.7,label="Target path")
    ax[2,1].scatter([0],[0],marker="x",label="Home")
    ax[2,1].set_title("XY flight path"); ax[2,1].set_xlabel("X (m)")
    ax[2,1].set_ylabel("Y (m)"); ax[2,1].axis("equal")
    ax[2,1].legend(); ax[2,1].grid()

    ax[1,0].plot(t,est_deg[:,0],"--",alpha=0.65,label="Estimated roll")
    ax[1,0].plot(t,est_deg[:,1],"--",alpha=0.65,label="Estimated pitch")
    fig.suptitle("Mini Drone Simulation V2.6 — simulated MPU6050", fontsize=14)
    plt.tight_layout()

    plt.figure(figsize=(10,4))
    plt.plot(t, tracking_error, label="Distance to active XY target")
    plt.axhline(0.10, color="gray", linestyle=":", label="0.10 m reference")
    plt.xlabel("Time (s)"); plt.ylabel("Error (m)")
    plt.title("Waypoint tracking error — V2.5")
    plt.grid(True); plt.legend(); plt.tight_layout()

    plt.figure(figsize=(10,4))
    target_speed = np.linalg.norm(d["target_velocity"], axis=1)
    actual_speed = np.linalg.norm(d["velocity"][:,:2], axis=1)
    plt.plot(t, actual_speed, label="Actual XY speed")
    plt.plot(t, target_speed, "--", label="Planned XY speed")
    plt.xlabel("Time (s)"); plt.ylabel("Speed (m/s)")
    plt.title("Velocity feedforward — V2.5")
    plt.grid(True); plt.legend(); plt.tight_layout()
    plt.figure(figsize=(10,4))
    plt.plot(t, attitude_error[:,0], label="Roll estimation error")
    plt.plot(t, attitude_error[:,1], label="Pitch estimation error")
    plt.plot(t, attitude_error[:,2], label="Yaw estimation error")
    plt.xlabel("Time (s)"); plt.ylabel("Error (degrees)")
    plt.title("MPU6050 attitude estimation error — V2.6")
    plt.grid(True); plt.legend(); plt.tight_layout()

    plt.figure(figsize=(10,4))
    plt.plot(t, d["imu_mag_g"], label="Measured acceleration magnitude")
    plt.axhline(1.0, color="gray", linestyle=":", label="1 g")
    plt.axhspan(0.85, 1.15, color="green", alpha=0.08, label="Correction gate")
    plt.xlabel("Time (s)"); plt.ylabel("g")
    plt.title("Accelerometer magnitude gate — V2.6")
    plt.grid(True); plt.legend(); plt.tight_layout()
    plt.show()

if __name__ == "__main__":
    main()
