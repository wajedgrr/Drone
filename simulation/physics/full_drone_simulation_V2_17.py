import sys
import numpy as np
import matplotlib.pyplot as plt
from dataclasses import dataclass

# V2.17 — attitude PID tuned for unequal motors, ground blocks rotation, plant mismatch tests.
# The estimator no longer reads the true height or world-frame velocity.
# Usage: python full_drone_simulation_V2_17.py          (one flight + plots)
#        python full_drone_simulation_V2_17.py --test   (robustness scenarios)
# Educational simulation only. Parameters are illustrative, not flight-ready.

@dataclass
class Config:
    dt: float = 0.005
    duration: float = 50.0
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
    ramp_start: float = 0.60        # takeoff ramp, in nominal hover thrust units
    ramp_rate: float = 0.40         # per second
    ramp_max: float = 1.60          # no liftoff at this level -> abort
    liftoff_z: float = 0.05
    sensor_lag: float = 0.05
    ki_z: float = 1.0
    max_iz_accel: float = 4.5       # integral authority (m/s^2)
    kp_att: float = 100.0           # attitude gains in rad/s^2 per rad, rad/s, rad.s
    kd_rate: float = 18.0
    ki_att: float = 150.0
    max_i_att: float = 20.0         # integral authority (rad/s^2)
    kp_yaw: float = 8.0
    kd_yaw: float = 5.0
    ki_yaw: float = 4.0
    max_i_yaw: float = 5.0
    wifi_start: float = 26.0
    wifi_end: float = 30.0
    failsafe_hold: float = 1.5
    land_speed: float = 0.18
    land_target_min: float = -0.30  # push target below ground to unload the motors
    land_detect_z: float = 0.06
    land_detect_vz: float = 0.15
    land_detect_time: float = 0.40
    land_margin: float = 4.0        # extra time before forced descent
    forced_thrust: float = 0.93     # fraction of learned hover thrust
    forced_max: float = 6.0         # then motors are cut unconditionally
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
    flow_gate: float = 0.15         # max jump vs current velocity estimate (m/s)
    calib_end: float = 0.95         # gyro/flow calibration window, before arming
    flow_min_z: float = 0.08

C = Config()
DT = C.dt
N = int(C.duration / DT)
WEIGHT = C.mass * C.g
I = np.array(C.inertia, float)
MAX_TILT = np.deg2rad(C.max_tilt_deg)
YAW_RATIO = 0.012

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
    def __init__(self,seed=2714,tof_stuck_from=None,gyro_bias_dps=None):
        self.rng=np.random.default_rng(seed)
        self.tof_stuck_from=tof_stuck_from
        self.att=np.zeros(3); self.bias=np.deg2rad(C.gyro_bias_dps if gyro_bias_dps is None else gyro_bias_dps)
        self.gyro_sum=np.zeros(3); self.gyro_n=0; self.gyro_offset=np.zeros(3)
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
        self.flow_rejected=0; self.flow_gated=0
        self.flow_quality_log=[]

    def update(self,k,t,angles,rates,specific_body,pos,vel):
        gyro=rates+self.bias+np.deg2rad(C.gyro_noise_dps)*self.rng.normal(size=3)
        # Gyro offset measured at rest before arming, then subtracted.
        if t<C.calib_end:
            self.gyro_sum+=gyro; self.gyro_n+=1; self.gyro_offset=self.gyro_sum/self.gyro_n
        gyro=gyro-self.gyro_offset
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
            # The sensor sees velocity in the drone frame, over the slant range.
            cos_tilt=max(np.cos(angles[0])*np.cos(angles[1]),0.5)
            v_body=rotmat(*angles).T@vel
            transl_px = C.flow_focal_px * v_body[:2] * cos_tilt / h
            rotational_px = C.flow_focal_px * np.array([rates[1],-rates[0]])
            raw_px = transl_px + rotational_px + np.array(C.flow_bias_px_s)
            raw_px += self.rng.normal(0,C.flow_pixel_noise,2)
            tilt = float(np.hypot(angles[0], angles[1]))
            quality = float(np.clip(1.0 - 0.9*tilt - 0.12/max(h, 0.12), 0.05, 1.0))
            self.flow_quality_log.append(quality)
            if self.rng.random() < 0.012:
                raw_px += self.rng.normal(0, 8.0, 2)
            if t < C.calib_end:
                self.bias_samples.append(raw_px.copy())
                self.flow_valid=False
            elif dropped:
                self.flow_valid=False; self.flow_drop+=1
            elif self.z > C.flow_min_z:
                if not self.bias_ready and self.bias_samples:
                    self.flow_bias_px=np.mean(self.bias_samples,axis=0)
                    self.bias_ready=True
                corrected_px=raw_px-self.flow_bias_px
                corrected_px -= C.flow_focal_px*np.array([gyro[1],-gyro[0]])
                # Estimated height, tilt and yaw only: back to world-frame velocity.
                est_cos=max(np.cos(self.att[0])*np.cos(self.att[1]),0.5)
                vb=corrected_px*max(self.z,C.flow_min_z)/est_cos/C.flow_focal_px
                cy,sy=np.cos(self.att[2]),np.sin(self.att[2])
                candidate=np.array([cy*vb[0]-sy*vb[1], sy*vb[0]+cy*vb[1]])
                # Innovation gate; skipped when data is stale so flow can re-acquire.
                stale=self.last_good_flow_time<0 or t-self.last_good_flow_time>C.flow_max_age
                jump=np.linalg.norm(candidate-self.vxy)>C.flow_gate and not stale
                self.flow_gated+=int(jump)
                if quality >= C.flow_min_quality and np.linalg.norm(candidate) <= C.flow_max_velocity and not jump:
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
            elif self.z > C.flow_min_z:
                age = t-self.last_good_flow_time if self.last_good_flow_time >= 0 else 999.0
                self.flow_age = age
                self.vxy *= 0.998 if age <= C.flow_max_age else 0.985
        self.xy += self.vxy*DT

        if k % self.baro_period == 0:
            self.last_baro=max(0.,pos[2]+self.rng.normal(0,C.baro_noise)); self.baro_count+=1
        tof_ok=self.tof_stuck_from is None or t < self.tof_stuck_from
        if k % self.tof_period == 0 and pos[2] < 2.5 and tof_ok:
            slant=pos[2]/max(np.cos(angles[0])*np.cos(angles[1]),0.5)
            self.last_tof=max(0.,slant+self.rng.normal(0,C.tof_noise))*np.cos(self.att[0])*np.cos(self.att[1]); self.tof_count+=1
        zmeas=.25*self.last_baro+.75*self.last_tof
        old=self.z
        self.z=.82*self.z+.18*zmeas
        self.vz=.85*self.vz+.15*(self.z-old)/DT
        return

class Controller:
    def __init__(self):
        self.iv=np.zeros(2); self.acc_prev=np.zeros(2)
        self.az_i=0.
        self.att_i=np.zeros(3)      # rad/s^2, learns motor mismatch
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
    def thrust(self,z,vz,target,target_vz=0.,target_az=0.):
        # Integral action learns the thrust error (battery sag, wrong mass...).
        e=target-z
        az_i=float(clamp(self.az_i+C.ki_z*e*DT,-C.max_iz_accel,C.max_iz_accel))
        raw=C.mass*(C.g+C.kp_z*e+az_i+C.kd_z*(target_vz-vz)+target_az)
        out=float(clamp(raw,0,4*C.max_motor_thrust))
        # Anti-windup: freeze the integral if it would push further into saturation.
        if raw==out or (raw-out)*e<0: self.az_i=az_i
        return out
    def learn_hover(self,ramp):
        # Thrust excess built up between true liftoff and its detection:
        # thrust ramp => z = (ramp_rate/hover)*g*t^3/6, plus motor/sensor lags.
        hover=ramp
        for _ in range(5):
            delay=(6*C.liftoff_z*hover/(C.ramp_rate*C.g))**(1/3)+C.motor_tau+C.sensor_lag
            hover=ramp-C.ramp_rate*delay
        self.az_i=float(clamp(C.g*(hover-1),-C.max_iz_accel,C.max_iz_accel))
    def hover_thrust(self):
        return C.mass*(C.g+self.az_i)
    def torque(self,att,gyro,desired,airborne=True,yaw_rate=0.):
        e=desired-att
        if airborne:                # never integrate while resting on the ground
            lim=np.array([C.max_i_att,C.max_i_att,C.max_i_yaw])
            self.att_i=np.clip(self.att_i+np.array([C.ki_att,C.ki_att,C.ki_yaw])*e*DT,-lim,lim)
        return np.array([I[0]*(C.kp_att*e[0]-C.kd_rate*gyro[0]+self.att_i[0]),
                         I[1]*(C.kp_att*e[1]-C.kd_rate*gyro[1]+self.att_i[1]),
                         I[2]*(C.kp_yaw*e[2]+C.kd_yaw*(yaw_rate-gyro[2])+self.att_i[2])])

def simulate(thrust_scale=1.0,seed=2714,tof_stuck_from=None,gyro_bias_dps=None,yaw_target_deg=0.0,inertia_scale=1.0,motor_tau=None):
    """thrust_scale: real/expected motor thrust (one value or one per motor).
    inertia_scale, motor_tau: real drone differs from the model. All unknown to the controller."""
    Ip=I*inertia_scale; tau=C.motor_tau if motor_tau is None else motor_tau
    pos=np.zeros(3); vel=np.zeros(3); ang=np.zeros(3); rates=np.zeros(3); motors=np.zeros(4)
    est=Estimator(seed,tof_stuck_from,gyro_bias_dps); ctl=Controller()
    home=np.zeros(2); target=home.copy(); target_v=np.zeros(2); target_z=0.; target_vz=0.
    liftoff=None; liftoff_z=0.
    failsafe=None; hold=None; hold_z=0.; landing_z=0.; landed=False; touchdown=None
    contact=None; contact_speed=0.; still=0.; landing_t=None; cut_reason=None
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
            target_vz=0.; target_az=0.
            ramp=C.ramp_start+C.ramp_rate*(t-C.arm_time)
            if liftoff is None and est.z>C.liftoff_z:
                liftoff=t; liftoff_z=est.z; ctl.learn_hover(ramp)
            climbing=liftoff is None or t<liftoff+C.takeoff_time
            if liftoff is None: phase="THRUST_RAMP"
            elif climbing:
                phase="TAKEOFF"; u=(t-liftoff)/C.takeoff_time; climb=C.target_z-liftoff_z
                target_z=liftoff_z+climb*smooth5(u)
                target_vz=climb*(30*u*u-60*u**3+30*u**4)/C.takeoff_time
                target_az=climb*(60*u-180*u*u+120*u**3)/C.takeoff_time**2
            else: target_z=C.target_z
            if failsafe is None:
                if t<13:
                    target=home.copy(); target_v[:]=0
                    if not climbing: phase="HOVER_TEST"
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
                    phase="FAILSAFE_LANDING"
                    if landing_t is None: landing_t=t
                    target_z=max(C.land_target_min,landing_z-C.land_speed*(t-landing_t))
                    if target_z>C.land_target_min: target_vz=-C.land_speed
            accxy=ctl.xy(est.xy,est.vxy,target,target_v)
            # Rotate the world-frame command into the drone heading.
            cy,sy=np.cos(est.att[2]),np.sin(est.att[2])
            ax_h=cy*accxy[0]+sy*accxy[1]; ay_h=-sy*accxy[0]+cy*accxy[1]
            u=0. if climbing else min((t-liftoff-C.takeoff_time)/2,1.)
            yaw_ref=np.deg2rad(yaw_target_deg)*smooth5(u)
            yaw_rate=np.deg2rad(yaw_target_deg)*(30*u*u-60*u**3+30*u**4)/2
            desired=np.array([clamp(-ay_h/C.g,-MAX_TILT,MAX_TILT),
                              clamp(ax_h/C.g,-MAX_TILT,MAX_TILT),yaw_ref])
            forced=0.
            if liftoff is None and ramp>C.ramp_max:
                landed=True; touchdown=t; cut_reason="NO_LIFTOFF"
            if landing_t is not None:
                expected=(landing_z-C.land_target_min)/C.land_speed
                forced=t-landing_t-expected-C.land_margin
            if liftoff is None:
                thrust_cmd=min(ramp,C.ramp_max)*WEIGHT
            elif forced>0:
                # Altitude estimate no longer trusted: slow open-loop descent.
                phase="FORCED_DESCENT"; thrust_cmd=C.forced_thrust*ctl.hover_thrust()
            else:
                thrust_cmd=ctl.thrust(est.z,est.vz,target_z,target_vz,target_az)
            # Touchdown decided from estimates only, never from the true state.
            if landing_t is not None:
                quiet=target_z<0 and est.z<C.land_detect_z and abs(est.vz)<C.land_detect_vz
                still=still+DT if quiet else 0.
                if still>=C.land_detect_time: cut_reason="DETECTED"
                elif forced>C.forced_max: cut_reason="TIMEOUT"
                if cut_reason is not None:
                    landed=True; touchdown=t
            torque=ctl.torque(est.att,est.gyro,desired,liftoff is not None,yaw_rate)
            cmd,scale=mix(thrust_cmd,torque)
            if landed: phase="LANDED"; cmd=np.zeros(4)
        motors += (cmd-motors)*(DT/tau)
        motors=np.clip(motors,0,C.max_motor_thrust)
        real=motors*thrust_scale
        total=float(real.sum())
        torque_body=np.zeros(3)
        for j,(x,y) in enumerate(motor_pos):
            torque_body += np.array([y*real[j],-x*real[j],spin[j]*YAW_RATIO*real[j]])
        if not (landed and pos[2]<=0):
            angacc=(torque_body-C.angular_damping*rates-np.cross(rates,Ip*rates))/Ip
            rates+=angacc*DT; ang+=rates*DT
            ang[:2]=np.clip(ang[:2],-np.pi/2,np.pi/2)
            thrust_world=rotmat(*ang)@np.array([0,0,total])
            drag=np.array([-C.drag_xy*vel[0],-C.drag_xy*vel[1],-C.drag_z*vel[2]])
            acc=(thrust_world+np.array([0,0,-WEIGHT])+drag+C.mass*wind)/C.mass
            if pos[2]<=0 and acc[2]<0:      # ground reaction and friction
                acc=np.zeros(3); vel[:]=0; rates[:]=0; ang[:2]=0
            specific_body=rotmat(*ang).T@(acc-np.array([0,0,-C.g]))
            est.update(k,t,ang,rates,specific_body,pos,vel)
            vel+=acc*DT; pos+=vel*DT
            if pos[2]<=0:
                pos[2]=0
                if landing_t is not None and contact is None:
                    contact=t; contact_speed=float(-vel[2])
                if vel[2]<0: vel[2]=0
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
    d["flow_rejected"]=est.flow_rejected; d["flow_gated"]=est.flow_gated
    d["flow_quality_mean"]=float(np.mean(est.flow_quality_log)) if est.flow_quality_log else 0.0
    d["contact"]=contact; d["contact_speed"]=contact_speed
    d["cut_reason"]=cut_reason; d["az_i"]=ctl.az_i
    if hasattr(simulate,"return_start"): delattr(simulate,"return_start")
    return d,touchdown

def run_tests():
    """Robustness scenarios. Returns True if every scenario passes."""
    cases=[(f"thrust x{s:.2f} seed {n}",dict(thrust_scale=s,seed=n),"DETECTED")
           for s in (.75,.80,.90,1.,1.10,1.20) for n in (1,2,3)]
    cases.append(("ToF stuck from 28 s",dict(tof_stuck_from=28.),"TIMEOUT"))
    cases.append(("thrust x0.50",dict(thrust_scale=.5),"NO_LIFTOFF"))
    cases+=[("gyro bias 1 dps",dict(gyro_bias_dps=(1.,-1.,1.)),"DETECTED"),
            ("yaw 45 deg",dict(yaw_target_deg=45.),"DETECTED"),
            ("yaw 90 deg",dict(yaw_target_deg=90.),"DETECTED"),
            ("yaw -90, bias, x0.80",dict(yaw_target_deg=-90.,gyro_bias_dps=(-1.,1.,-1.),thrust_scale=.8),"DETECTED")]
    lr=lambda e: np.array([1+e,1-e,1-e,1+e])
    cases+=[("motors L/R +-2%",dict(thrust_scale=lr(.02)),"DETECTED"),
            ("motors L/R +-5%",dict(thrust_scale=lr(.05)),"DETECTED"),
            ("LIMIT L/R +-10%",dict(thrust_scale=lr(.10)),"DETECTED"),
            ("motor 3 -10%",dict(thrust_scale=np.array([1.,1.,.9,1.])),"DETECTED"),
            ("LIMIT motor 3 -20%",dict(thrust_scale=np.array([1.,1.,.8,1.])),"DETECTED"),
            ("inertia x0.7",dict(inertia_scale=.7),"DETECTED"),
            ("inertia x1.5",dict(inertia_scale=1.5),"DETECTED"),
            ("motor tau 70 ms",dict(motor_tau=.070),"DETECTED"),
            ("combined",dict(thrust_scale=.9*lr(.05),inertia_scale=.8,motor_tau=.055),"DETECTED")]
    ok_all=True
    print(f"{'scenario':24s} {'z 8-13s':>8s} {'z max':>6s} {'contact':>8s} {'cut':>7s} {'impact':>7s} {'reason':>11s} {'yaw err':>7s} {'XY err':>6s} {'tilt':>5s} {'shake':>5s}")
    for name,kw,expected in cases:
        d,td=simulate(**kw); t=d["t"]; z=d["pos"][:,2]
        zm=z[(t>=8)&(t<13)].mean(); c=d["contact"]
        ok=(abs(zm-C.target_z)<.10 and z.max()<1.15*C.target_z and td is not None and c is not None
            and td>=c and d["cut_reason"]==expected and z[-1]==0)
        if expected=="NO_LIFTOFF": ok=d["cut_reason"]==expected and z.max()==0
        if expected=="DETECTED": ok=ok and d["contact_speed"]<.5
        air=z>.05
        yaw_err=np.rad2deg(np.abs(d["estang"]-d["ang"])[air,2]).max() if air.any() else 0.
        xy_err=np.linalg.norm(d["xy"]-d["pos"][:,:2],axis=1)[air].max() if air.any() else 0.
        # tilt: worst angle in flight. shake: roll/pitch rate RMS in hover (oscillation).
        tilt=np.rad2deg(np.abs(d["ang"][air,:2])).max() if air.any() else 0.
        hov=(t>=6)&(t<8); shake=np.rad2deg(np.sqrt(np.mean((np.diff(d["ang"][hov,:2],axis=0)/DT)**2)))
        ok=ok and yaw_err<2. and xy_err<.50 and tilt<20. and shake<15.
        if air.any(): ok=ok and abs(np.rad2deg(d["ang"][(t>=9)&(t<13),2].mean())-kw.get("yaw_target_deg",0.))<3.
        limit=name.startswith("LIMIT")   # beyond the supported mismatch: must land, precision not judged
        if limit: ok=d["cut_reason"]==expected and z[-1]==0
        ok_all&=bool(ok)
        f=lambda v: f"{v:.2f}" if v is not None else "-"
        print(f"{name:24s} {zm:8.3f} {z.max():6.3f} {f(c):>8s} {f(td):>7s} {d['contact_speed']:7.2f} {str(d['cut_reason']):>11s} {yaw_err:7.2f} {xy_err:6.3f} {tilt:5.1f} {shake:5.1f} {('lands' if limit else 'OK') if ok else 'FAIL'}")
    print("ALL PASSED" if ok_all else "FAILURES")
    return ok_all

def main():
    d,touchdown=simulate()
    t=d["t"]; p=d["pos"]; xy=d["xy"]
    err=np.linalg.norm(xy-p[:,:2],axis=1)
    target_err=np.linalg.norm(d["target"]-xy,axis=1)
    airborne=p[:,2]>.05
    hover=(d["phase"]=="HOVER_TEST") & airborne
    print("\n========== DRONE SIMULATION V2.17 — ATTITUDE PID + UNEQUAL MOTORS ==========")
    print(f"Mass/weight: {C.mass:.3f} kg / {WEIGHT:.3f} N")
    print(f"Max altitude: {p[:,2].max():.3f} m | peak thrust: {d['thrust'].max():.3f} N | TWR: {d['thrust'].max()/WEIGHT:.2f}")
    print(f"XY estimator RMSE while airborne: {np.sqrt(np.mean(err[airborne]**2)):.3f} m")
    print(f"Estimated target tracking RMS: {np.sqrt(np.mean(target_err[airborne]**2)):.3f} m")
    if np.any(hover):
        hdist=np.linalg.norm(p[hover,:2],axis=1)
        print(f"Hover mean/max distance from home: {hdist.mean():.3f} / {hdist.max():.3f} m")
        print(f"Hover final true XY: {p[hover][-1,0]:.3f} / {p[hover][-1,1]:.3f} m")
        print(f"Hover estimator RMSE X/Y: {np.sqrt(np.mean((xy[hover,0]-p[hover,0])**2)):.3f} / {np.sqrt(np.mean((xy[hover,1]-p[hover,1])**2)):.3f} m")
    ae=np.rad2deg(d["estang"]-d["ang"])
    print(f"IMU attitude RMSE roll/pitch/yaw: {np.sqrt(np.mean(ae**2,axis=0))[0]:.3f} / {np.sqrt(np.mean(ae**2,axis=0))[1]:.3f} / {np.sqrt(np.mean(ae**2,axis=0))[2]:.3f} deg")
    print(f"Optical-flow valid updates/dropouts: {d['flow_count']} / {d['flow_drop']}")
    print(f"Flow bias calibration complete: {d['flow_calibrated']} | estimated pixel bias: {d['flow_bias'][0]:.3f}, {d['flow_bias'][1]:.3f} px/s")
    print(f"Flow rejected frames: {d['flow_rejected']} (outlier gate: {d['flow_gated']}) | mean simulated image quality: {d['flow_quality_mean']:.3f}")
    print(f"Flow stale-data timeout: {C.flow_max_age:.2f} s | max accepted velocity: {C.flow_max_velocity:.2f} m/s")
    print("Crosswind tests: 8-12 s, 17-20 s, 27-29 s, 31-33 s")
    print(f"Barometer/ToF updates: {d['baro_count']} / {d['tof_count']}")
    print(f"IMU accel corrections accepted/rejected: {d['imu_accept']} / {d['imu_reject']}")
    print(f"Wi-Fi loss simulated: True ({C.wifi_start:.1f}-{C.wifi_end:.1f} s)")
    if d["contact"] is not None: print(f"Ground contact: {d['contact']:.2f} s | impact speed: {d['contact_speed']:.2f} m/s")
    print(f"Motor cut: {touchdown is not None}" + (f" at {touchdown:.2f} s ({d['cut_reason']})" if touchdown is not None else ""))
    print(f"Learned altitude correction: {d['az_i']:.2f} m/s^2")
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
    ax[2,1].set_title("XY flight path — V2.17"); ax[2,1].set_xlabel("X (m)"); ax[2,1].set_ylabel("Y (m)")
    ax[2,1].axis("equal"); ax[2,1].legend(); ax[2,1].grid()
    plt.tight_layout(); plt.show()

if __name__=="__main__":
    if "--test" in sys.argv: sys.exit(0 if run_tests() else 1)
    main()
