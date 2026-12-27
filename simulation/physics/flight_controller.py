
import numpy as np

# ESP32-C3 MINI DRONE
# Flight Controller - Version 0.2

DT = 0.01

# Puissance collective de base
BASE_THROTTLE = 0.65

# Limite de correction par axe
MAX_CORRECTION = 0.15


class PIDController:

    def __init__(self, kp, ki, kd, output_limit):

        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.output_limit = output_limit

        self.integral = 0.0
        self.previous_error = 0.0
        self.first_update = True

    def update(self, target, measured, dt):

        error = target - measured

        # Calcul de l'integrale
        self.integral += error * dt

        # Eviter le pic de derivee au premier calcul
        if self.first_update:
            derivative = 0.0
            self.first_update = False
        else:
            derivative = (
                error - self.previous_error
            ) / dt

        # Calcul PID
        output = (
            self.kp * error
            + self.ki * self.integral
            + self.kd * derivative
        )

        # Limitation de la correction
        output = np.clip(
            output,
            -self.output_limit,
            self.output_limit
        )

        self.previous_error = error

        return output


# Trois controleurs PID
roll_pid = PIDController(
    0.008, 0.0002, 0.001, MAX_CORRECTION
)

pitch_pid = PIDController(
    0.008, 0.0002, 0.001, MAX_CORRECTION
)

yaw_pid = PIDController(
    0.005, 0.0001, 0.0005, MAX_CORRECTION
)


def motor_mixer(throttle, roll, pitch, yaw):

    # Ordre des moteurs :
    # 1 = Avant gauche
    # 2 = Avant droite
    # 3 = Arriere droite
    # 4 = Arriere gauche

    motors = np.array([
        throttle + roll - pitch + yaw,
        throttle - roll - pitch - yaw,
        throttle - roll + pitch + yaw,
        throttle + roll + pitch - yaw
    ])

    # Limiter les commandes entre 0 et 100 %
    motors = np.clip(motors, 0.0, 1.0)

    return motors


def main():

    print("================================")
    print(" ESP32-C3 MINI DRONE")
    print(" FLIGHT CONTROLLER V0.2")
    print("================================")

    # Angles souhaites
    target_roll = 0.0
    target_pitch = 0.0
    target_yaw = 0.0

    # Mesures fictives du drone
    measured_roll = 15.0
    measured_pitch = -5.0
    measured_yaw = 10.0

    # Calcul des corrections PID
    roll_correction = roll_pid.update(
        target_roll, measured_roll, DT
    )

    pitch_correction = pitch_pid.update(
        target_pitch, measured_pitch, DT
    )

    yaw_correction = yaw_pid.update(
        target_yaw, measured_yaw, DT
    )

    # Distribution vers les quatre moteurs
    motor_power = motor_mixer(
        BASE_THROTTLE,
        roll_correction,
        pitch_correction,
        yaw_correction
    )

    print("\nCorrections PID :")
    print(f"Roll  : {roll_correction:.3f}")
    print(f"Pitch : {pitch_correction:.3f}")
    print(f"Yaw   : {yaw_correction:.3f}")

    print("\nCommandes des moteurs :")

    names = [
        "Avant gauche",
        "Avant droite",
        "Arriere droite",
        "Arriere gauche"
    ]

    for name, power in zip(names, motor_power):
        print(f"{name}: {power * 100:.1f} %")

    print("\nVerification :")

    if np.all((motor_power >= 0) & (motor_power <= 1)):
        print("OK : toutes les commandes sont entre 0 et 100 %.")
    else:
        print("ERREUR : commande moteur invalide.")


if __name__ == "__main__":
    main()
