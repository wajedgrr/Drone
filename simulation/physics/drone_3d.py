
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation

# ESP32-C3 MINI DRONE
# Visualisation 3D - Version 0.1

# Dimensions provisoires
ARM_LENGTH = 0.12  # 12 cm du centre à chaque moteur

# Positions des 4 moteurs dans le repère du drone
d = ARM_LENGTH / np.sqrt(2)

motors = np.array([
    [ d,  d, 0],  # Avant gauche
    [ d, -d, 0],  # Avant droite
    [-d, -d, 0],  # Arriere droite
    [-d,  d, 0]   # Arriere gauche
])

# Rotation : roulis, tangage et lacet
def rotation_matrix(roll, pitch, yaw):

    cr, sr = np.cos(roll), np.sin(roll)
    cp, sp = np.cos(pitch), np.sin(pitch)
    cy, sy = np.cos(yaw), np.sin(yaw)

    Rx = np.array([
        [1, 0, 0],
        [0, cr, -sr],
        [0, sr, cr]
    ])

    Ry = np.array([
        [cp, 0, sp],
        [0, 1, 0],
        [-sp, 0, cp]
    ])

    Rz = np.array([
        [cy, -sy, 0],
        [sy, cy, 0],
        [0, 0, 1]
    ])

    return Rz @ Ry @ Rx


# Figure 3D
fig = plt.figure(figsize=(9, 7))
ax = fig.add_subplot(111, projection="3d")

ax.set_xlim(-0.25, 0.25)
ax.set_ylim(-0.25, 0.25)
ax.set_zlim(-0.25, 0.25)

ax.set_xlabel("X - Avant")
ax.set_ylabel("Y - Gauche")
ax.set_zlabel("Z - Haut")

ax.set_title("ESP32-C3 MINI DRONE - Simulation 3D")

# Repere du monde
ax.quiver(0, 0, 0, 0.18, 0, 0, color="red")
ax.quiver(0, 0, 0, 0, 0.18, 0, color="green")
ax.quiver(0, 0, 0, 0, 0, 0.18, color="blue")

# Objets graphiques
arms, = ax.plot([], [], [], linewidth=5)
rotors, = ax.plot([], [], [], "o", markersize=10)
body, = ax.plot([], [], [], "ko", markersize=8)

# Animation
def update(frame):

    t = frame * 0.04

    # Angles de demonstration
    roll = np.radians(20) * np.sin(t)
    pitch = np.radians(15) * np.sin(t * 0.7)
    yaw = np.radians(30) * np.sin(t * 0.4)

    R = rotation_matrix(roll, pitch, yaw)

    # Transformation des moteurs
    rotated_motors = (R @ motors.T).T

    # Bras du drone
    x_values = [0]
    y_values = [0]
    z_values = [0]

    for motor in rotated_motors:
        x_values.extend([motor[0], 0])
        y_values.extend([motor[1], 0])
        z_values.extend([motor[2], 0])

    arms.set_data(x_values, y_values)
    arms.set_3d_properties(z_values)

    # Moteurs
    rotors.set_data(
        rotated_motors[:, 0],
        rotated_motors[:, 1]
    )
    rotors.set_3d_properties(rotated_motors[:, 2])

    # Centre du drone
    body.set_data([0], [0])
    body.set_3d_properties([0])

    ax.set_title(
        f"MINI DRONE 3D | "
        f"Roll: {np.degrees(roll):.1f}° | "
        f"Pitch: {np.degrees(pitch):.1f}° | "
        f"Yaw: {np.degrees(yaw):.1f}°"
    )

    return arms, rotors, body


animation = FuncAnimation(
    fig,
    update,
    frames=250,
    interval=40,
    blit=False
)

plt.tight_layout()
plt.show()
