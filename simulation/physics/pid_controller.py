
import numpy as np
import matplotlib.pyplot as plt

# MINI DRONE - PID ROLL CONTROLLER

dt = 0.002
duration = 10.0
time = np.arange(0, duration, dt)

# Parametres physiques provisoires
inertia = 0.002
damping = 0.004

# Reglages PID
Kp = 0.08
Ki = 0.02
Kd = 0.025

# Limite du couple de commande
max_torque = 0.08

# Etat initial
angle = np.radians(15)  # Inclinaison initiale
angular_velocity = 0.0

integral = 0.0
previous_error = 0.0

angles = []
targets = []
torques = []

for t in time:

    # Angle souhaite : retour a l'horizontale
    target = 0.0

    error = target - angle

    integral += error * dt
    derivative = (error - previous_error) / dt

    # Commande PID
    torque = (
        Kp * error
        + Ki * integral
        + Kd * derivative
    )

    torque = np.clip(
        torque,
        -max_torque,
        max_torque
    )

    # Dynamique de rotation
    angular_acceleration = (
        torque - damping * angular_velocity
    ) / inertia

    angular_velocity += angular_acceleration * dt
    angle += angular_velocity * dt

    previous_error = error

    angles.append(np.degrees(angle))
    targets.append(np.degrees(target))
    torques.append(torque)

print("MINI DRONE - TEST PID")
print("======================")
print(f"Angle initial : 15 deg")
print(f"Angle final : {np.degrees(angle):.2f} deg")

# Affichage
plt.figure(figsize=(10, 5))

plt.plot(time, angles, label="Angle du drone")
plt.plot(time, targets, "--", label="Angle souhaite")

plt.xlabel("Temps (secondes)")
plt.ylabel("Angle Roll (degres)")
plt.title("Stabilisation PID - Axe Roll")
plt.grid(True)
plt.legend()
plt.tight_layout()
plt.show()
