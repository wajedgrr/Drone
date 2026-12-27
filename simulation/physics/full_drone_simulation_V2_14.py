import numpy as np
import matplotlib.pyplot as plt
from dataclasses import dataclass

# V2.14 — optical-flow quality, outlier rejection, stale-data and wind-direction tests.
# Educational simulation only. Parameters are illustrative, not flight-ready.

@dataclass
class Config:
    dt: float = 0.005
    duration: float = 42.0
    mass: float = 0.060
    g: float = 9.81
    arm: float = 0.055
    max_motor_thrust: float = 0.35
    motor_tau: float = 0.045
    inertia: tuple = (0.00012, 0.00012, 0.00020)
    angular_damping: float = 0.000015
    drag_xy: float = 0.20
    drag_z: float = 0.08
    arm_time: float = 1.0
    takeoff_time: float = 2.0
    target_z: float = 1.0
    max_tilt_deg: float = 18.0
    max_xy_speed: float = 0.30
    max_xy_accel: float = 1.25
    max_jerk: float = 4.0
    kp_pos: float = 0.75
    kp_vel: float = 3.2
    ki_vel: float = 0.01
    kp_z: float = 2.5
    kd_z: float = 1.5
    kp_att: float = 4.5
    kd_rate: float = 3.2
    kp_yaw: float = 2.0
    kd_yaw: float = 0.08
    wifi_start: float = 26.0
    wifi_end: float = 30.0
    failsafe_hold: float = 1.5
    land_speed: float = 0.18
    flow_hz: float = 50.0
    flow_pixel_noise: float = 0.28
    flow_focal_px: float = 30.0
    flow_bias_px_s: tuple = (0.12, -0.09)
    flow_dropout_start: float = 23.0
    flow_dropout_end: float = 25.5
    baro_hz: float = 25.0
    baro_noise: float = 0.035
    tof_hz: float = 20.0
    tof_noise: float = 0.008
    gyro_bias_dps: tuple = (0.12, -0.08, 0.20)
    gyro_noise_dps: float = 0.18
    accel_noise_g: float = 0.012
    alpha: float = 0.985
    flow_max_age: float = 0.12
    flow_min_quality: float = 0.18
    flow_max_velocity: float = 2.0

C = Config()
DT = C.dt
N = int(C.duration / DT)
WEIGHT = C.mass * C.g
I = np.array(C.inertia, float)
MAX_TILT = np.deg2rad(C.max_tilt_deg)
YAW_RATIO = 0.012
rng = np.random.default_rng(2713)

def clamp(x, lo, hi):
    return np.clip(x, lo, hi)

def smooth5(u):
    u = float(clamp(u, 0, 1))
    return 10*u**3 - 15*u**4 + 6*u**5

def rotmat(r, p, y):
    cr,sr=np.cos(r),np.sin(r); cp,sp=np.cos(p),np.sin(p); cy,sy=np.cos(y),np.sin(y)
    return np.array([[cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr],
                     [sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr],
                     [-sp, cp*sr, cp*cr]])

a = C.arm / np.sqrt(2)
motor_pos = np.array([[a,a], [a,-a], [-a,-a], [-a,a]])
spin = np.array([1.,-1.,1.,-1.])
A = np.zeros((4,4))
for j,(x,y) in enumerate(motor_pos):
    A[:,j] = [1., y, -x, spin[j]*YAW_RATIO]
if np.linalg.matrix_rank(A) != 4:
    raise RuntimeError("Motor allocation matrix is singular")

def mix(total, torque):
    total = float(clamp(total, 0, 4*C.max_motor_thrust))
    def solve(s):
        return np.linalg.solve(A, np.array([total, *(torque*s)]))
    full = solve(1.)
    if np.all((full >= 0) & (full <= C.max_motor_thrust)):
        return full, 1.
    lo, hi = 0., 1.
    best = solve(0.)
    for _ in range(25):
        mid=(lo+hi)/2
        candidate=solve(mid)
        if np.all((candidate >= 0) & (candidate <= C.max_motor_thrust)):
            lo,best=mid,candidate
        else:
            hi=mid
    return np.clip(best,0,C.max_motor_thrust),lo

class Estimator:
    """IMU + image-plane optical flow + range-assisted altitude estimate."""
    def __init__(self):
        self.rng=np.random.default_rng(2714)
        self.att=np.zeros(3); self.bias=np.deg2rad(C.gyro_bias_dps)
        self.gyro=np.zeros(3)
        self.xy=np.zeros(2); self.vxy=np.zeros(2)
        self.z=0.; self.vz=0.
        self.flow_period=max(1,round(1/(C.flow_hz*DT)))
        self.baro_period=max(1,round(1/(C.baro_hz*DT)))
        self.tof_period=max(1,round(1/(C.tof_hz*DT)))
        self.flow_count=0; self.flow_drop=0; self.baro_count=0; self.tof_count=0
        self.accept=0; self.reject=0
        self.flow_bias_px=np.zeros(2); self.bias_samples=[]
        self.bias_ready=False; self.flow_valid=False
        self.last_baro=0.; self.last_tof=0.
        self.last_flow_time=0.
        self.flow_age=0.
        self.last_good_flow_time=-1.0
        self.flow_rejected=0
        self.flow_quality_log=[]

    def update(self,k,t,angles,rates,specific_body,pos,vel):
        gyro=rates+self.bias+np.deg2rad(C.gyro_noise_dps)*self.rng.normal(size=3)
        accel=specific_body+C.accel_noise_g*C.g*self.rng.normal(size=3)
        ax,ay,az=accel
        acc_angles=np.array([np.arctan2(ay,az),np.arctan2(-ax,np.sqrt(ay*ay+az*az))])
        self.att += gyro*DT
        if .85 <= np.linalg.norm(accel)/C.g <= 1.15:
            self.att[:2]=C.alpha*self.att[:2]+(1-C.alpha)*acc_angles
            self.accept+=1
        else: self.reject+=1
        self.gyro=gyro

        # Simulate image-plane flow (pixels/s). Translation and body rotation
        # both move image features. Controller receives only compensated velocity.
        if k % self.flow_period == 0:
            dropped=C.flow_dropout_start <= t < C.flow_dropout_end
            h=max(float(pos[2]),0.08)
            transl_px = C.flow_focal_px * np.array([vel[0],vel[1]]) / h
            rotational_px = C.flow_focal_px * np.array([rates[1],-rates[0]])
            raw_px = transl_px + rotational_px + np.array(C.flow_bias_px_s)
            raw_px += self.rng.normal(0,C.flow_pixel_noise,2)
            tilt = float(np.hypot(angles[0], angles[1]))
            quality = float(np.clip(1.0 - 0.9*tilt - 0.12/max(h, 0.12), 0.05, 1.0))
            self.flow_quality_log.append(quality)
            if self.rng.random() < 0.012:
                raw_px += self.rng.normal(0, 8.0, 2)
            if t < 0.95 and pos[2] < 0.03:
                self.bias_samples.append(raw_px.copy())
                self.flow_valid=False
            elif dropped:
                self.flow_valid=False; self.flow_drop+=1
            elif pos[2] > 0.08:
                if not self.bias_ready and self.bias_samples:
                    self.flow_bias_px=np.mean(self.bias_samples,axis=0)
                    self.bias_ready=True
                corrected_px=raw_px-self.flow_bias_px
                corrected_px -= C.flow_focal_px*np.array([gyro[1],-gyro[0]])
                candidate = corrected_px*h/C.flow_focal_px
                if quality >= C.flow_min_quality and np.linalg.norm(candidate) <= C.flow_max_velocity:
                    self.flow_velocity = candidate
                    self.flow_valid=True; self.flow_count+=1
                    self.last_good_flow_time=t
                else:
                    self.flow_valid=False
                    self.flow_rejected += 1
            else:
                self.flow_valid=False
            if self.flow_valid:
                self.vxy=.65*self.vxy+.35*self.flow_velocity
            elif pos[2] > .08:
                age = t-self.last_good_flow_time if self.last_good_flow_time >= 0 else 999.0
                self.flow_age = age
                self.vxy *= 0.998 if age <= C.flow_max_age else 0.985
        self.xy += self.vxy*DT

        if k % self.baro_period == 0:
            self.last_baro=max(0.,pos[2]+self.rng.normal(0,C.baro_noise)); self.baro_count+=1
        if k % self.tof_period == 0 and pos[2] < 2.5:
            self.last_tof=max(0.,pos[2]+self.rng.normal(0,C.tof_noise)); self.tof_count+=1
        zmeas=.25*self.last_baro+.75*self.last_tof
        old=self.z
        self.z=.82*self.z+.18*zmeas
        self.vz=.85*self.vz+.15*(self.z-old)/DT
        return

class Controller:
    def __init__(self):
        self.iv=np.zeros(2); self.acc_prev=np.zeros(2)
    def xy(self,xy,vxy,target,tv):
        vd=tv+C.kp_pos*(target-xy)
        n=np.linalg.norm(vd)
        if n>C.max_xy_speed: vd*=C.max_xy_speed/n
        ev=vd-vxy
        self.iv=np.clip(self.iv+ev*DT,-1,1)
        ac=C.kp_vel*ev+C.ki_vel*self.iv
        n=np.linalg.norm(ac)
        if n>C.max_xy_accel: ac*=C.max_xy_accel/n
        da=ac-self.acc_prev; n=np.linalg.norm(da)
        if n>C.max_jerk*DT: da*=C.max_jerk*DT/n
        self.acc_prev+=da
        return self.acc_prev.copy()
    def thrust(self,z,vz,target):
        az=C.kp_z*(target-z)-C.kd_z*vz
        return float(clamp(C.mass*(C.g+az),0,4*C.max_motor_thrust))
    def torque(self,att,gyro,desired):
        e=desired-att
        return np.array([I[0]*(C.kp_att*e[0]-C.kd_rate*gyro[0]),
                         I[1]*(C.kp_att*e[1]-C.kd_rate*gyro[1]),
                         I[2]*(C.kp_yaw*e[2]-C.kd_yaw*gyro[2])])

def simulate():
    pos=np.zeros(3); vel=np.zeros(3); ang=np.zeros(3); rates=np.zeros(3); motors=np.zeros(4)
    est=Estimator(); ctl=Controller()
    home=np.zeros(2); target=home.copy(); target_v=np.zeros(2); target_z=0.
    failsafe=None; hold=None; hold_z=0.; landing_z=0.; landed=False; touchdown=None
    rows={key:[] for key in ["t","pos","vel","ang","estang","xy","vxy","z","target","phase","motors","thrust","flowvalid"]}
    for k in range(N):
        t=k*DT; wifi=not(C.wifi_start<=t<C.wifi_end)
        wind=np.zeros(3)
        if 8<t<12: wind[0]=.45
        if 17<t<20: wind[1]=-.40
        if 27<t<29: wind[:2]=[.35,.30]
        if 31<t<33: wind[:2]=[-.30,.38]
        if landed:
            phase="LANDED"; cmd=np.zeros(4); desired=np.zeros(3); thrust_cmd=0.
        elif t<C.arm_time:
            phase="DISARMED"; cmd=np.zeros(4); desired=np.zeros(3); thrust_cmd=0.
        else:
            if t<C.arm_time+C.takeoff_time:
                phase="TAKEOFF"; target_z=C.target_z*smooth5((t-C.arm_time)/C.takeoff_time)
            if failsafe is None:
                if t<13:
                    target=home.copy(); target_v[:]=0
                    if t>=3: phase="HOVER_TEST"
                elif t<17:
                    u=(t-13)/4; q=smooth5(u); qd=(30*u*u-60*u**3+30*u**4)/4
                    delta=np.array([.60,0.]); target=home+q*delta; target_v=qd*delta; phase="NAVIGATION"
                elif t<22:
                    if not hasattr(simulate,"return_start"): simulate.return_start=est.xy.copy()
                    start=simulate.return_start
                    u=(t-17)/5; q=smooth5(u); qd=(30*u*u-60*u**3+30*u**4)/5
                    delta=home-start; target=start+q*delta; target_v=qd*delta; phase="RETURN_HOME"
                else:
                    target=home.copy(); target_v[:]=0; phase="HOME_HOLD"
            if not wifi and failsafe is None:
                failsafe=t; hold=est.xy.copy(); hold_z=est.z; landing_z=est.z
            if failsafe is not None:
                elapsed=t-failsafe; target=hold.copy(); target_v[:]=0
                if elapsed<C.failsafe_hold:
                    phase="FAILSAFE_HOLD"; target_z=hold_z
                else:
                    phase="FAILSAFE_LANDING"; target_z=max(0,landing_z-C.land_speed*(elapsed-C.failsafe_hold))
            accxy=ctl.xy(est.xy,est.vxy,target,target_v)
            desired=np.array([clamp(-accxy[1]/C.g,-MAX_TILT,MAX_TILT),
                              clamp(accxy[0]/C.g,-MAX_TILT,MAX_TILT),0.])
            thrust_cmd=ctl.thrust(est.z,est.vz,target_z)
            torque=ctl.torque(est.att,est.gyro,desired)
            cmd,scale=mix(thrust_cmd,torque)
        motors += (cmd-motors)*(DT/C.motor_tau)
        motors=np.clip(motors,0,C.max_motor_thrust)
        total=float(motors.sum())
        torque_body=np.zeros(3)
        for j,(x,y) in enumerate(motor_pos):
            torque_body += np.array([y*motors[j],-x*motors[j],spin[j]*YAW_RATIO*motors[j]])
        if not landed:
            angacc=(torque_body-C.angular_damping*rates-np.cross(rates,I*rates))/I
            rates+=angacc*DT; ang+=rates*DT
            ang[:2]=np.clip(ang[:2],-np.pi/2,np.pi/2)
            thrust_world=rotmat(*ang)@np.array([0,0,total])
            drag=np.array([-C.drag_xy*vel[0],-C.drag_xy*vel[1],-C.drag_z*vel[2]])
            acc=(thrust_world+np.array([0,0,-WEIGHT])+drag+C.mass*wind)/C.mass
            specific_body=rotmat(*ang).T@(acc-np.array([0,0,-C.g]))
            est.update(k,t,ang,rates,specific_body,pos,vel)
            vel+=acc*DT; pos+=vel*DT
            if pos[2]<=0:
                pos[2]=0
                if vel[2]<0: vel[2]=0
                if failsafe is not None and phase=="FAILSAFE_LANDING":
                    touchdown=t; landed=True; motors[:]=0; vel[:]=0; rates[:]=0
        rows["t"].append(t); rows["pos"].append(pos.copy()); rows["vel"].append(vel.copy())
        rows["ang"].append(ang.copy()); rows["estang"].append(est.att.copy())
        rows["xy"].append(est.xy.copy()); rows["vxy"].append(est.vxy.copy()); rows["z"].append(est.z)
        rows["target"].append(target.copy()); rows["phase"].append(phase)
        rows["motors"].append(motors.copy()); rows["thrust"].append(total); rows["flowvalid"].append(est.flow_valid)
    d={k:np.asarray(v) for k,v in rows.items()}
    d["flow_count"]=est.flow_count; d["flow_drop"]=est.flow_drop
    d["baro_count"]=est.baro_count; d["tof_count"]=est.tof_count
    d["imu_accept"]=est.accept; d["imu_reject"]=est.reject
    d["flow_bias"]=est.flow_bias_px.copy(); d["flow_calibrated"]=est.bias_ready
    d["flow_rejected"]=est.flow_rejected
    d["flow_quality_mean"]=float(np.mean(est.flow_quality_log)) if est.flow_quality_log else 0.0
    if hasattr(simulate,"return_start"): delattr(simulate,"return_start")
    return d,touchdown

def main():
    d,touchdown=simulate()
    t=d["t"]; p=d["pos"]; xy=d["xy"]
    err=np.linalg.norm(xy-p[:,:2],axis=1)
    target_err=np.linalg.norm(d["target"]-xy,axis=1)
    airborne=p[:,2]>.05
    hover=(d["phase"]=="HOVER_TEST") & airborne
    print("\n========== DRONE SIMULATION V2.14 — FLOW QUALITY + FAILURE TESTS ==========")
    print(f"Mass/weight: {C.mass:.3f} kg / {WEIGHT:.3f} N")
    print(f"Max altitude: {p[:,2].max():.3f} m | peak thrust: {d['thrust'].max():.3f} N | TWR: {d['thrust'].max()/WEIGHT:.2f}")
    print(f"XY estimator RMSE while airborne: {np.sqrt(np.mean(err[airborne]**2)):.3f} m")
    print(f"Estimated target tracking RMS: {np.sqrt(np.mean(target_err[airborne]**2)):.3f} m")
    if np.any(hover):
        hdist=np.linalg.norm(p[hover,:2],axis=1)
        print(f"10 s hover mean/max distance from home: {hdist.mean():.3f} / {hdist.max():.3f} m")
        print(f"10 s hover final true XY: {p[hover][-1,0]:.3f} / {p[hover][-1,1]:.3f} m")
        print(f"10 s hover estimator RMSE X/Y: {np.sqrt(np.mean((xy[hover,0]-p[hover,0])**2)):.3f} / {np.sqrt(np.mean((xy[hover,1]-p[hover,1])**2)):.3f} m")
    ae=np.rad2deg(d["estang"]-d["ang"])
    print(f"IMU attitude RMSE roll/pitch/yaw: {np.sqrt(np.mean(ae**2,axis=0))[0]:.3f} / {np.sqrt(np.mean(ae**2,axis=0))[1]:.3f} / {np.sqrt(np.mean(ae**2,axis=0))[2]:.3f} deg")
    print(f"Optical-flow valid updates/dropouts: {d['flow_count']} / {d['flow_drop']}")
    print(f"Flow bias calibration complete: {d['flow_calibrated']} | estimated pixel bias: {d['flow_bias'][0]:.3f}, {d['flow_bias'][1]:.3f} px/s")
    print(f"Flow rejected frames: {d['flow_rejected']} | mean simulated image quality: {d['flow_quality_mean']:.3f}")
    print(f"Flow stale-data timeout: {C.flow_max_age:.2f} s | max accepted velocity: {C.flow_max_velocity:.2f} m/s")
    print("Crosswind tests: 8-12 s, 17-20 s, 27-29 s, 31-33 s")
    print(f"Barometer/ToF updates: {d['baro_count']} / {d['tof_count']}")
    print(f"IMU accel corrections accepted/rejected: {d['imu_accept']} / {d['imu_reject']}")
    print(f"Wi-Fi loss simulated: True ({C.wifi_start:.1f}-{C.wifi_end:.1f} s)")
    print(f"Touchdown: {touchdown is not None}" + (f" at {touchdown:.2f} s" if touchdown is not None else ""))
    print(f"Final phase: {d['phase'][-1]}")
    print("NOTE: simulated optical flow remains simplified; no real camera image processing or hardware validation.")
    fig,ax=plt.subplots(3,2,figsize=(14,11))
    ax[0,0].plot(t,p[:,0],label="True X"); ax[0,0].plot(t,xy[:,0],"--",label="Estimated X")
    ax[0,0].plot(t,p[:,1],label="True Y"); ax[0,0].plot(t,xy[:,1],"--",label="Estimated Y")
    ax[0,0].set_title("XY: true vs estimated"); ax[0,0].set_ylabel("m"); ax[0,0].legend(); ax[0,0].grid()
    ax[0,1].plot(t,p[:,2],label="True altitude"); ax[0,1].plot(t,d["z"],"--",label="Estimated altitude")
    ax[0,1].set_title("Barometer + ToF altitude"); ax[0,1].set_ylabel("m"); ax[0,1].legend(); ax[0,1].grid()
    ax[1,0].plot(t,np.rad2deg(d["ang"][:,0]),label="True roll"); ax[1,0].plot(t,np.rad2deg(d["estang"][:,0]),"--",label="Estimated roll")
    ax[1,0].plot(t,np.rad2deg(d["ang"][:,1]),label="True pitch"); ax[1,0].plot(t,np.rad2deg(d["estang"][:,1]),"--",label="Estimated pitch")
    ax[1,0].set_title("MPU6050 attitude"); ax[1,0].set_ylabel("deg"); ax[1,0].legend(); ax[1,0].grid()
    ax[1,1].plot(t,err,label="XY estimate error"); ax[1,1].plot(t,target_err,label="Estimated target error")
    ax[1,1].set_title("Position and tracking errors"); ax[1,1].set_ylabel("m"); ax[1,1].legend(); ax[1,1].grid()
    for j in range(4): ax[2,0].plot(t,d["motors"][:,j],label=f"M{j+1}")
    ax[2,0].set_title("Individual motor thrust"); ax[2,0].set_ylabel("N"); ax[2,0].legend(); ax[2,0].grid()
    ax[2,1].plot(p[:,0],p[:,1],label="True path"); ax[2,1].plot(xy[:,0],xy[:,1],"--",label="Estimated path")
    ax[2,1].plot(d["target"][:,0],d["target"][:,1],":",label="Target")
    ax[2,1].set_title("XY flight path — V2.14"); ax[2,1].set_xlabel("X (m)"); ax[2,1].set_ylabel("Y (m)")
    ax[2,1].axis("equal"); ax[2,1].legend(); ax[2,1].grid()
    plt.tight_layout(); plt.show()

if __name__=="__main__":
    main()
