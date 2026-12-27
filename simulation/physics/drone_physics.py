
import numpy as np
import matplotlib.pyplot as plt

# ESP32-C3 MINI DRONE
# Simulation physique - Version 0.1

# Parametres provisoires du drone
mass = 0.060          # Masse : 60 grammes
gravity = 9.81        # Gravite : m/s²
max_thrust = 0.25     # Poussee maximale par moteur (N)

# Simulation
dt = 0.01
duration = 5.0
time = np.arange(0, duration, dt)

# Quatre moteurs identiques
motor_power = np.full(4, 0.77)

# Etat initial
altitude = 0.0
velocity = 0.0

altitudes = []
velocities = []
total_thrusts = []

for t in time:

    # Poussee de chaque moteur
    motor_thrusts = max_thrust * motor_power**2
    total_thrust = np.sum(motor_thrusts)

    # Deux forces : poussee et poids
    weight = mass * gravity
    acceleration = (total_thrust - weight) / mass

    # Integration numerique
    velocity += acceleration * dt
    altitude += velocity * dt

    # Le sol empeche le drone de descendre sous zero
    if altitude < 0:
        altitude = 0
        velocity = max(0, velocity)

    altitudes.append(altitude)
    velocities.append(velocity)
    total_thrusts.append(total_thrust)

print("ESP32-C3 MINI DRONE")
print("======================")
print(f"Masse : {mass * 1000:.1f} g")
print(f"Poids : {mass * gravity:.3f} N")
print(f"Poussee totale : {total_thrust:.3f} N")
print(f"Altitude finale : {altitude:.2f} m")

if total_thrust > weight:
    print("Resultat : poussee suffisante pour decoller.")
else:
    print("Resultat : poussee insuffisante pour decoller.")

# Graphiques
plt.figure(figsize=(10, 6))

plt.subplot(2, 1, 1)
plt.plot(time, altitudes)
plt.ylabel("Altitude (m)")
plt.title("Simulation verticale du mini drone")
plt.grid(True)

plt.subplot(2, 1, 2)
plt.plot(time, velocities)
plt.xlabel("Temps (s)")
plt.ylabel("Vitesse (m/s)")
plt.grid(True)

plt.tight_layout()
plt.show()
