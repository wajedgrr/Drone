
#include <Arduino.h>

// ESP32-C3 MINI DRONE
// Firmware foundation - Version 0.1

#define MOTOR_1 1
#define MOTOR_2 3
#define MOTOR_3 4
#define MOTOR_4 7

#define PWM_FREQ 20000
#define PWM_RESOLUTION 10

const int motorPins[] = {
    MOTOR_1,
    MOTOR_2,
    MOTOR_3,
    MOTOR_4};

void stopMotors()
{
    for (int i = 0; i < 4; i++)
    {
        ledcWrite(motorPins[i], 0);
    }
}

void setup()
{
    Serial.begin(115200);
    delay(1000);

    Serial.println("================================");
    Serial.println(" ESP32-C3 MINI DRONE");
    Serial.println(" Firmware Version 0.1");
    Serial.println("================================");

    for (int i = 0; i < 4; i++)
    {
        if (!ledcAttach(
                motorPins[i],
                PWM_FREQ,
                PWM_RESOLUTION))
        {
            Serial.println("PWM initialization error!");
            while (true)
            {
                delay(1000);
            }
        }
    }

    stopMotors();

    Serial.println("GPIO configuration completed.");
    Serial.println("All motor outputs are OFF.");
}

void loop()
{
    // Flight control will be implemented later.
    delay(100);
}
