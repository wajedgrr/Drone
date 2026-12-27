import numpy as np
import matplotlib.pyplot as plt
from dataclasses import dataclass

# MINI DRONE SIMULATOR V2.12 — horizontal damping and drift-control test
# Educational simulation. All sensor parameters are illustrative placeholders.

@dataclass
class Config:
    dt: float = 0.005
    duration: float = 40.0
    mass: float = 0.060
    gravity: float = 9.81
    arm: float = 0.055
    max_motor_thrust: float = 0.35
    motor_tau: float = 0.045
    inertia: tuple = (0.00012, 0.00012, 0.00020)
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
    max_xy_speed: float = 0.30
    max_xy_accel: float = 1.25
    max_jerk: float = 4.0
    kp_position: float = 0.75
    kp_velocity: float = 3.2
    ki_velocity: float = 0.01
    kp_altitude: float = 2.5
    kd_altitude: float = 1.5
    kp_angle: float = 4.5
    kd_rate: float = 3.2
    kp_yaw: float = 2.0
    kd_yaw: float = 0.08
    gyro_bias_dps: tuple = (0.12, -0.08, 0.20)
    gyro_noise_dps: float = 0.18
    accel_noise_g: float = 0.012
    optical_flow_rate_hz: float = 50.0
    optical_flow_velocity_noise: float = 0.035
    optical_flow_bias: tuple = (0.008, -0.006)
    flow_calibration_start: float = 0.20
    flow_calibration_end: float = 0.90
    optical_flow_dropout_start: float = 23.0
    optical_flow_dropout_end: float = 24.50
    barometer_rate_hz: float = 25.0
    barometer_noise_m: float = 0.035
    tof_rate_hz: float = 20.0
    tof_noise_m: float = 0.008
    complementary_alpha: float = 0.985

C = Config()
DT = C.dt
N = int(C.duration / DT)
G = C.gravity
WEIGHT = C.mass * G
MAX_TILT = np.deg2rad(C.max_tilt_deg)
INERTIA = np.array(C.inertia, dtype=float)
YAW_RATIO = 0.012
RNG = np.random.default_rng(2701)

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

# Quad-X motor geometry: front-left, front-right, rear-right, rear-left.
a = C.arm / np.sqrt(2)
MOTOR_POS = np.array([[a,a,0],[a,-a,0],[-a,-a,0],[-a,a,0]])
SPIN = np.array([1.,-1.,1.,-1.])
ALLOC = np.zeros((4,4))
for i,(x,y,_) in enumerate(MOTOR_POS):
    ALLOC[:,i] = [1.0, y, -x, SPIN[i]*YAW_RATIO]
if np.linalg.matrix_rank(ALLOC) != 4:
    raise RuntimeError("Singular motor allocation matrix")

class SensorFusion:
    """Simulated IMU + optical flow + barometer + downward ToF."""
    def __init__(self):
        self.rng = np.random.default_rng(2702)
        self.att = np.zeros(3)
        self.gyro_bias = np.deg2rad(np.array(C.gyro_bias_dps))
        self.flow_period = max(1, round(1/(C.optical_flow_rate_hz*DT)))
        self.baro_period = max(1, round(1/(C.barometer_rate_hz*DT)))
        self.tof_period = max(1, round(1/(C.tof_rate_hz*DT)))
        self.flow_velocity = np.zeros(2)
        self.flow_valid = False
        self.flow_bias_est = np.zeros(2)
        self.flow_cal_samples = []
        self.flow_calibrated = False
        self.last_flow_sample_k = -1
        self.baro_z = 0.0
        self.tof_z = 0.0
        self.z_est = 0.0
        self.vz_est = 0.0
        self.xy_est = np.zeros(2)
        self.vxy_est = np.zeros(2)
        self.last_z = 0.0
        self.flow_updates = 0
        self.flow_drops = 0
        self.baro_updates = 0
        self.tof_updates = 0
        self.imu_accept = 0
        self.imu_reject = 0

    def update(self, k, t, true_angles, true_rates, specific_force_body,
               true_pos, true_vel):
        # MPU6050: gyro integration + gated accelerometer gravity correction.
        gyro = true_rates + self.gyro_bias + np.deg2rad(C.gyro_noise_dps)*self.rng.normal(size=3)
        accel = specific_force_body + C.accel_noise_g*G*self.rng.normal(size=3)
        ax, ay, az = accel
        accel_angles = np.array([np.arctan2(ay,az),
                                 np.arctan2(-ax,np.sqrt(ay*ay+az*az))])
        mag_g = np.linalg.norm(accel)/G
        self.att += gyro*DT
        valid_imu = 0.85 <= mag_g <= 1.15
        if valid_imu:
            self.att[:2] = C.complementary_alpha*self.att[:2] + (1-C.complementary_alpha)*accel_angles
            self.imu_accept += 1
        else:
            self.imu_reject += 1

        # Optical flow is sampled and fused only at its actual sensor rate.
        # During the disarmed ground period, estimate the sensor's stationary bias.
        flow_ok = not (C.optical_flow_dropout_start <= t < C.optical_flow_dropout_end)
        if k % self.flow_period == 0:
            self.last_flow_sample_k = k
            raw_flow = (true_vel[:2] + np.array(C.optical_flow_bias)
                        + self.rng.normal(0, C.optical_flow_velocity_noise, 2))
            if C.flow_calibration_start <= t <= C.flow_calibration_end:
                self.flow_cal_samples.append(raw_flow.copy())
                self.flow_valid = False
            elif flow_ok and true_pos[2] > 0.08:
                if not self.flow_calibrated and self.flow_cal_samples:
                    self.flow_bias_est = np.mean(self.flow_cal_samples, axis=0)
                    self.flow_calibrated = True
                corrected = raw_flow - self.flow_bias_est
                self.flow_velocity = corrected
                self.flow_valid = True
                self.flow_updates += 1
            else:
                self.flow_valid = False
                if not flow_ok:
                    self.flow_drops += 1

            if self.flow_valid:
                self.vxy_est = 0.65*self.vxy_est + 0.35*self.flow_velocity
            elif true_pos[2] > 0.08:
                # Brief dropout: coast with mild damping; do not repeatedly
                # re-fuse an old optical-flow sample at every physics step.
                self.vxy_est *= 0.998

        self.xy_est += self.vxy_est*DT

        # Barometer: slow, noisy absolute altitude measurement.
        if k % self.baro_period == 0:
            self.baro_z = max(0.0, true_pos[2] + self.rng.normal(0,C.barometer_noise_m))
            self.baro_updates += 1
        # Downward ToF: more precise short-range ground distance.
        if k % self.tof_period == 0 and true_pos[2] < 2.5:
            self.tof_z = max(0.0, true_pos[2] + self.rng.normal(0,C.tof_noise_m))
            self.tof_updates += 1
        # Fuse barometer and ToF; ToF dominates near the ground.
        z_measure = 0.25*self.baro_z + 0.75*self.tof_z
        old_z = self.z_est
        self.z_est = 0.82*self.z_est + 0.18*z_measure
        measured_vz = (self.z_est-old_z)/DT
        self.vz_est = 0.85*self.vz_est + 0.15*measured_vz
        return self.att.copy(), gyro, valid_imu, mag_g

def mix_motors(collective, torque):
    """Fit requested wrench without independently clipping motor outputs."""
    collective = float(clamp(collective, 0.0, 4*C.max_motor_thrust))
    torque = np.asarray(torque, dtype=float)

    def solve(scale):
        return np.linalg.solve(ALLOC, np.array([collective, *(torque*scale)]))

    full = solve(1.0)
    if np.all(full >= 0.0) and np.all(full <= C.max_motor_thrust):
        return full, 1.0
    lo, hi = 0.0, 1.0
    best = solve(0.0)
    for _ in range(24):
        mid = 0.5*(lo+hi)
        candidate = solve(mid)
        if np.all(candidate >= 0.0) and np.all(candidate <= C.max_motor_thrust):
            lo, best = mid, candidate
        else:
            hi = mid
    return clamp(best, 0.0, C.max_motor_thrust), lo


class Controller:
    def __init__(self):
        self.integral = np.zeros(2)
        self.prev_accel = np.zeros(2)

    def xy_accel(self, estimated_xy, estimated_vxy, target_xy, target_vxy):
        error = target_xy-estimated_xy
        desired_v = target_vxy + C.kp_position*error
        speed = np.linalg.norm(desired_v)
        if speed > C.max_xy_speed:
            desired_v *= C.max_xy_speed/speed
        v_error = desired_v-estimated_vxy
        self.integral = clamp(self.integral+v_error*DT,-1.0,1.0)
        accel = C.kp_velocity*v_error+C.ki_velocity*self.integral
        mag = np.linalg.norm(accel)
        if mag > C.max_xy_accel:
            accel *= C.max_xy_accel/mag
        delta = accel-self.prev_accel
        dmag = np.linalg.norm(delta)
        if dmag > C.max_jerk*DT:
            delta *= C.max_jerk*DT/dmag
        self.prev_accel += delta
        return self.prev_accel.copy()

    def altitude_thrust(self, z_est, vz_est, target_z):
        az = C.kp_altitude*(target_z-z_est)-C.kd_altitude*vz_est
        return clamp(C.mass*(G+az),0.0,4*C.max_motor_thrust)

    def attitude_torque(self, est_angles, est_rates, desired):
        e = desired-est_angles
        return np.array([
            INERTIA[0]*(C.kp_angle*e[0]-C.kd_rate*est_rates[0]),
            INERTIA[1]*(C.kp_angle*e[1]-C.kd_rate*est_rates[1]),
            INERTIA[2]*(C.kp_yaw*e[2]-C.kd_yaw*est_rates[2])
        ])

def simulate():
    pos = np.zeros(3); vel = np.zeros(3)
    angles = np.zeros(3); rates = np.zeros(3)
    motors = np.zeros(4)
    estimator = SensorFusion()
    controller = Controller()
    home = np.zeros(2)
    target_xy = home.copy(); target_vxy = np.zeros(2); target_z = 0.0
    return_start = None
    failsafe_time = None; hold_xy = None; hold_z = 0.0; landing_z = 0.0
    touchdown = None; landed = False
    torque_scale_log = []
    logs = {k:[] for k in (
        "time pos vel angles est_angles est_xy est_vxy est_z target_xy target_z "
        "phase motors thrust wind imu_valid imu_mag"
    ).split()}

    for k in range(N):
        t = k*DT
        wifi_ok = not (C.wifi_loss_start <= t < C.wifi_loss_end)
        wind = np.zeros(3)
        if 8<t<12: wind[0]=0.45
        if 17<t<20: wind[1]=-0.40
        if 27<t<29: wind[:2]=[0.35,0.30]

        if landed:
            phase="LANDED"; motor_cmd=np.zeros(4); desired=np.zeros(3); requested=0.0
            torque_scale = 1.0
        elif t<C.arm_time:
            phase="DISARMED"; motor_cmd=np.zeros(4); desired=np.zeros(3); requested=0.0
            torque_scale = 1.0
        else:
            if t<C.arm_time+C.takeoff_duration:
                phase="TAKEOFF"
                target_z=C.target_altitude*quintic((t-C.arm_time)/C.takeoff_duration)
                target_xy=home.copy(); target_vxy=np.zeros(2)
            if failsafe_time is None:
                # 3-13 s: dedicated 10-second stationary hover at home.
                if t < 13.0:
                    target_xy = home.copy()
                    target_vxy = np.zeros(2)
                    if t >= C.arm_time + C.takeoff_duration:
                        phase = "HOVER_TEST"
                # 13-17 s: one smooth outbound leg.
                elif t < 17.0:
                    u = (t-13.0)/4.0
                    q = quintic(u)
                    qd = (30*u*u-60*u**3+30*u**4)/4.0
                    delta = np.array([0.60, 0.0])
                    target_xy = home + q*delta
                    target_vxy = qd*delta
                    phase = "NAVIGATION"
                # 17-22 s: smooth return to home from the estimated position.
                elif t < 22.0:
                    if return_start is None:
                        return_start = estimator.xy_est.copy()
                    u = (t-17.0)/5.0
                    q = quintic(u)
                    qd = (30*u*u-60*u**3+30*u**4)/5.0
                    delta = home-return_start
                    target_xy = return_start+q*delta
                    target_vxy = qd*delta
                    phase = "RETURN_HOME"
                else:
                    target_xy = home.copy()
                    target_vxy = np.zeros(2)
                    phase = "HOME_HOLD"

            if not wifi_ok and failsafe_time is None:
                failsafe_time=t
                hold_xy=estimator.xy_est.copy()
                hold_z=estimator.z_est
                landing_z=estimator.z_est
                phase="FAILSAFE_HOLD"
            if failsafe_time is not None:
                elapsed=t-failsafe_time
                target_xy=hold_xy.copy(); target_vxy=np.zeros(2)
                if elapsed<C.failsafe_hold:
                    phase="FAILSAFE_HOLD"; target_z=hold_z
                else:
                    phase="FAILSAFE_LANDING"
                    target_z=max(0.0,landing_z-C.landing_speed*(elapsed-C.failsafe_hold))

            # CRITICAL: controller receives only estimator outputs, never true pos/vel.
            accel_xy=controller.xy_accel(estimator.xy_est,estimator.vxy_est,target_xy,target_vxy)
            desired=np.array([
                clamp(-accel_xy[1]/G,-MAX_TILT,MAX_TILT),
                clamp(accel_xy[0]/G,-MAX_TILT,MAX_TILT),0.0
            ])
            requested=controller.altitude_thrust(estimator.z_est,estimator.vz_est,target_z)
            torque=controller.attitude_torque(estimator.att, gyro_est, desired) if False else None
            # gyro_est is updated below from current sensor sample; use previous filtered gyro here.
            est_rates = getattr(estimator,"last_gyro",np.zeros(3))
            torque=controller.attitude_torque(estimator.att,est_rates,desired)
            motor_cmd, torque_scale = mix_motors(requested, torque)

        motors += (motor_cmd-motors)*(DT/C.motor_tau)
        motors=clamp(motors,0.0,C.max_motor_thrust)
        total=float(np.sum(motors))
        body_torque=np.zeros(3)
        for i,(x,y,_) in enumerate(MOTOR_POS):
            body_torque += np.array([y*motors[i],-x*motors[i],SPIN[i]*YAW_RATIO*motors[i]])

        if not landed:
            ang_acc=(body_torque-C.angular_damping*rates-np.cross(rates,INERTIA*rates))/INERTIA
            rates += ang_acc*DT
            angles += rates*DT
            angles[0]=clamp(angles[0],-np.pi/2,np.pi/2)
            angles[1]=clamp(angles[1],-np.pi/2,np.pi/2)
            thrust_world=rotation_matrix(*angles)@np.array([0.,0.,total])
            drag=np.array([-C.drag_xy*vel[0],-C.drag_xy*vel[1],-C.drag_z*vel[2]])
            gravity=np.array([0.,0.,-WEIGHT])
            acceleration=(thrust_world+gravity+drag+C.mass*wind)/C.mass
            specific_world=acceleration-np.array([0.,0.,-G])
            specific_body=rotation_matrix(*angles).T@specific_world
            est_angles, gyro, imu_valid, imu_mag=estimator.update(
                k,t,angles,rates,specific_body,pos,vel)
            estimator.last_gyro=gyro
            vel += acceleration*DT
            pos += vel*DT
            if pos[2]<=0.0:
                pos[2]=0.0
                if vel[2]<0: vel[2]=0.0
                if failsafe_time is not None and phase=="FAILSAFE_LANDING":
                    touchdown=t; landed=True; phase="LANDED"
                    motors[:]=0.0; vel[:]=0.0; rates[:]=0.0
        else:
            est_angles=estimator.att.copy(); imu_valid=False; imu_mag=1.0

        logs["time"].append(t); logs["pos"].append(pos.copy()); logs["vel"].append(vel.copy())
        logs["angles"].append(angles.copy()); logs["est_angles"].append(estimator.att.copy())
        logs["est_xy"].append(estimator.xy_est.copy()); logs["est_vxy"].append(estimator.vxy_est.copy())
        logs["est_z"].append(estimator.z_est); logs["target_xy"].append(target_xy.copy())
        logs["target_z"].append(target_z); logs["phase"].append(phase)
        logs["motors"].append(motors.copy()); logs["thrust"].append(total)
        logs["wind"].append(wind.copy()); logs["imu_valid"].append(imu_valid)
        logs["imu_mag"].append(imu_mag)
        torque_scale_log.append(torque_scale if "torque_scale" in locals() else 1.0)

    d={k:np.asarray(v) for k,v in logs.items()}
    d["flow_updates"]=estimator.flow_updates; d["flow_drops"]=estimator.flow_drops
    d["baro_updates"]=estimator.baro_updates; d["tof_updates"]=estimator.tof_updates
    d["imu_accept"]=estimator.imu_accept; d["imu_reject"]=estimator.imu_reject
    d["flow_bias_est"]=estimator.flow_bias_est.copy()
    d["flow_calibrated"]=estimator.flow_calibrated
    d["torque_scale"]=np.asarray(torque_scale_log)
    return d,touchdown

def main():
    d,touchdown=simulate()
    t=d["time"]; p=d["pos"]; est=d["est_xy"]
    airborne=p[:,2]>0.05
    truth_error=np.linalg.norm(est-p[:,:2],axis=1)
    target_error=np.linalg.norm(d["target_xy"]-est,axis=1)
    mask=airborne & (d["phase"]!="LANDED")
    print("\\n========== DRONE SIMULATION V2.12 — HORIZONTAL DAMPING TEST ==========")
    print(f"Mass: {C.mass:.3f} kg | Weight: {WEIGHT:.3f} N")
    print(f"Maximum altitude: {np.max(p[:,2]):.3f} m")
    print(f"Final true position X/Y/Z: {p[-1,0]:.3f} / {p[-1,1]:.3f} / {p[-1,2]:.3f} m")
    print(f"Final estimated XY: {est[-1,0]:.3f} / {est[-1,1]:.3f} m")
    if np.any(mask):
        print(f"XY estimate RMSE: {np.sqrt(np.mean(truth_error[mask]**2)):.3f} m")
        print(f"RMS estimated tracking error: {np.sqrt(np.mean(target_error[mask]**2)):.3f} m")
        print(f"Maximum estimated tracking error: {np.max(target_error[mask]):.3f} m")
        print(f"X/Y estimate RMSE overall: {np.sqrt(np.mean((est[mask,0]-p[mask,0])**2)):.3f} / {np.sqrt(np.mean((est[mask,1]-p[mask,1])**2)):.3f} m")
    hover_mask = (d["phase"] == "HOVER_TEST") & airborne
    if np.any(hover_mask):
        hover_xy = np.linalg.norm(p[hover_mask,:2], axis=1)
        hover_x = p[hover_mask,0]
        hover_y = p[hover_mask,1]
        hover_est_err = est[hover_mask] - p[hover_mask,:2]
        print(f"Hover test duration: {np.sum(hover_mask)*DT:.2f} s")
        print(f"Hover mean distance from home: {np.mean(hover_xy):.3f} m")
        print(f"Hover maximum distance from home: {np.max(hover_xy):.3f} m")
        print(f"Hover X/Y mean absolute drift: {np.mean(np.abs(hover_x)):.3f} / {np.mean(np.abs(hover_y)):.3f} m")
        print(f"Hover true X/Y peak drift: {np.max(np.abs(hover_x)):.3f} / {np.max(np.abs(hover_y)):.3f} m")
        print(f"Hover estimator X/Y RMSE: {np.sqrt(np.mean(hover_est_err[:,0]**2)):.3f} / {np.sqrt(np.mean(hover_est_err[:,1]**2)):.3f} m")
        print(f"Hover estimator X/Y final error: {hover_est_err[-1,0]:.3f} / {hover_est_err[-1,1]:.3f} m")
    print(f"Maximum roll/pitch: {np.max(np.abs(np.rad2deg(d['angles'][:,:2]))):.2f} deg")
    att_err=np.rad2deg(d["est_angles"]-d["angles"])
    print(f"IMU roll/pitch/yaw RMSE: {np.sqrt(np.mean(att_err[:,0]**2)):.3f} / {np.sqrt(np.mean(att_err[:,1]**2)):.3f} / {np.sqrt(np.mean(att_err[:,2]**2)):.3f} deg")
    print(f"Optical-flow updates/dropouts: {d['flow_updates']} / {d['flow_drops']}")
    print(f"Optical-flow dropout duration: {C.optical_flow_dropout_end-C.optical_flow_dropout_start:.2f} s")
    print(f"Optical-flow dropout test window: {C.optical_flow_dropout_start:.2f}-{C.optical_flow_dropout_end:.2f} s")
    drop_mask = (t >= C.optical_flow_dropout_start) & (t < C.optical_flow_dropout_end)
    if np.any(drop_mask):
        drop_err = truth_error[drop_mask]
        print(f"Optical-flow dropout XY estimate error: start {drop_err[0]:.3f} m | end {drop_err[-1]:.3f} m | peak {np.max(drop_err):.3f} m")
        print(f"Optical-flow dropout estimated speed mean: {np.mean(np.linalg.norm(d['est_vxy'][drop_mask],axis=1)):.3f} m/s")
    print(f"Wi-Fi loss test window: {C.wifi_loss_start:.2f}-{C.wifi_loss_end:.2f} s")
    print(f"Optical-flow bias calibrated: {d['flow_calibrated']}")
    print(f"Estimated optical-flow bias X/Y: {d['flow_bias_est'][0]:.4f} / {d['flow_bias_est'][1]:.4f} m/s")
    print(f"Mean torque authority scale: {np.mean(d['torque_scale']):.3f}")
    print(f"Barometer / ToF updates: {d['baro_updates']} / {d['tof_updates']}")
    print(f"IMU accel corrections accepted/rejected: {d['imu_accept']} / {d['imu_reject']}")
    print(f"Peak thrust: {np.max(d['thrust']):.3f} N | TWR: {np.max(d['thrust'])/WEIGHT:.2f}")
    print(f"Wi-Fi loss simulated: {np.any(~np.array([not (C.wifi_loss_start <= x < C.wifi_loss_end) for x in t]))}")
    print(f"Touchdown detected: {touchdown is not None}")
    if touchdown is not None: print(f"Touchdown time: {touchdown:.2f} s")
    print(f"Final phase: {d['phase'][-1]}")
    print("===========================================================\\n")

    fig,ax=plt.subplots(3,2,figsize=(14,11))
    ax[0,0].plot(t,p[:,0],label="True X"); ax[0,0].plot(t,est[:,0],"--",label="Estimated X")
    ax[0,0].plot(t,p[:,1],label="True Y"); ax[0,0].plot(t,est[:,1],"--",label="Estimated Y")
    ax[0,0].set_title("XY: true vs estimated"); ax[0,0].set_ylabel("m"); ax[0,0].legend(); ax[0,0].grid()
    ax[0,1].plot(t,p[:,2],label="True altitude"); ax[0,1].plot(t,d["est_z"],"--",label="Estimated altitude")
    ax[0,1].set_title("Barometer + ToF altitude"); ax[0,1].set_ylabel("m"); ax[0,1].legend(); ax[0,1].grid()
    ax[1,0].plot(t,np.rad2deg(d["angles"][:,0]),label="True roll"); ax[1,0].plot(t,np.rad2deg(d["est_angles"][:,0]),"--",label="Estimated roll")
    ax[1,0].plot(t,np.rad2deg(d["angles"][:,1]),label="True pitch"); ax[1,0].plot(t,np.rad2deg(d["est_angles"][:,1]),"--",label="Estimated pitch")
    ax[1,0].set_title("MPU6050 attitude"); ax[1,0].set_ylabel("deg"); ax[1,0].legend(); ax[1,0].grid()
    ax[1,1].plot(t,truth_error,label="XY estimate error"); ax[1,1].plot(t,target_error,label="Estimated target error")
    ax[1,1].set_title("Position and tracking errors"); ax[1,1].set_ylabel("m"); ax[1,1].legend(); ax[1,1].grid()
    for i in range(4): ax[2,0].plot(t,d["motors"][:,i],label=f"M{i+1}")
    ax[2,0].set_title("Individual motor thrust"); ax[2,0].set_ylabel("N"); ax[2,0].legend(); ax[2,0].grid()
    ax[2,1].plot(p[:,0],p[:,1],label="True path"); ax[2,1].plot(est[:,0],est[:,1],"--",label="Estimated path")
    ax[2,1].plot(d["target_xy"][:,0],d["target_xy"][:,1],":",label="Target")
    ax[2,1].set_title("XY flight path — V2.12"); ax[2,1].set_xlabel("X (m)"); ax[2,1].set_ylabel("Y (m)")
    ax[2,1].axis("equal"); ax[2,1].legend(); ax[2,1].grid()
    plt.tight_layout(); plt.show()

if __name__=="__main__":
    main()
