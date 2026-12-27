
import numpy as np
import matplotlib.pyplot as plt

# ESP32-C3 MINI DRONE
# Initial simulation environment

print("================================")
print(" ESP32-C3 MINI DRONE")
print(" PYTHON SIMULATION")
print("================================")

# Four virtual motors
motor_names = [
    "Front Left",
    "Front Right",
    "Rear Right",
    "Rear Left"
]

# Simulated motor commands (0 to 100%)
motor_power = np.array([0, 0, 0, 0])

print("\nInitial motor states:")

for name, power in zip(motor_names, motor_power):
    print(f"{name}: {power}%")

# Simulate a throttle command
motor_power[:] = 25

print("\nAfter throttle command:")

for name, power in zip(motor_names, motor_power):
    print(f"{name}: {power}%")

# Display motor output chart
plt.figure(figsize=(8, 4))
plt.bar(motor_names, motor_power)
plt.ylim(0, 100)
plt.ylabel("Motor power (%)")
plt.title("Mini Drone - Four Motor Test")
plt.xticks(rotation=15)
plt.tight_layout()

plt.show()

print("\nSimulation test completed.")
