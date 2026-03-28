#include <Wire.h>
#include <Arduino.h>
#include <MadgwickAHRS.h>
#include <pid.h>

// ICM-20602 I2C address (default is 0x68 when AD0 is low)
#define ICM20602_ADDR 0x68

// Register addresses
#define WHO_AM_I 0x75
#define PWR_MGMT_1 0x6B
#define ACCEL_XOUT_H 0x3B

float pitch_consign = 0, roll_consign = 0, yaw_consign = 180;

float pitch_error, pitch_previous_error = 0, pitch_error_sum = 0;
float pitch_Kp = 1.0, pitch_Ki = 0.05, pitch_Kd = 0.02;

float roll_error, roll_previous_error = 0, roll_error_sum = 0;
float roll_Kp = 1.0, roll_Ki = 0.05, roll_Kd = 0.02;

float yaw_error, yaw_previous_error = 0, yaw_error_sum = 0;
float yaw_Kp = 1.0, yaw_Ki = 0.05, yaw_Kd = 0.02;

float throttle = 0;

Madgwick filter;
int mad_freq = 100; // 100 Hz update rate for Madgwick filter
float roll, pitch, heading;

String p1 = ";";

float convertRawAcceleration(int aRaw)
{
    // since we are using 2G range
    // -2g maps to a raw value of -32768
    // +2g maps to a raw value of 32767

    float a = (aRaw * 2.0) / 32768.0;
    return a;
}

float convertRawGyro(int gRaw)
{
    // since we are using 250 degrees/seconds range
    // -250 maps to a raw value of -32768
    // +250 maps to a raw value of 32767

    float g = (gRaw * 250.0) / 32768.0;
    return g;
}

void frontRightController(int throttle)
{
    int value = constrain(throttle, DSHOT_THROTTLE_MIN, DSHOT_THROTTLE_MAX);
    motor01.sendThrottleValue(value);
}
void frontLeftController(int throttle)
{
    int value = constrain(throttle, DSHOT_THROTTLE_MIN, DSHOT_THROTTLE_MAX);
    motor02.sendThrottleValue(value); // PWM pin for front left motor
}
void backRightController(int throttle)
{
    int value = constrain(throttle, DSHOT_THROTTLE_MIN, DSHOT_THROTTLE_MAX);
    motor03.sendThrottleValue(value); // PWM pin for back right motor
}
void backLeftController(int throttle)
{
    int value = constrain(throttle, DSHOT_THROTTLE_MIN, DSHOT_THROTTLE_MAX);
    motor04.sendThrottleValue(value); // PWM pin for back left motor
}

#if PID_SETUP
void chgmt_pid(void *parameters)
{
    for (;;)
    {
        bool rep = false; // petit pd cet fois je mets des trucs pour comprendre ce que j'écris
        int packetSize = udp.parsePacket(); // on lit si il y a un paquet disponible et on prend la valeur de la taille
        if (packetSize == 42)
        {                                               // Si on a bien les 22 octtets  du header( predixe) et après les ifnormations avec 4 octets par valeur
            uint8_t buffer[42];                         // crée un tableau d’octets de 64 éléments pour stocker le contenu du paquet
            int len = udp.read(buffer, sizeof(buffer)); // il met dans buffer et prends la taille
            if (len == 42)
            { // si il y a qlq chose
                if (buffer[0] == 0xAB && buffer[1] == 0x55)
                { // on vérifie que le paquet contient bien l'entête qu'on avait définit
                    memcpy(&roll_Kd, &buffer[2], 4);
                    memcpy(&roll_Ki, &buffer[6], 4);
                    memcpy(&roll_Kp, &buffer[10], 4);
                    memcpy(&pitch_Kd, &buffer[14], 4);
                    memcpy(&pitch_Ki, &buffer[18], 4);
                    memcpy(&pitch_Kp, &buffer[22], 4);
                    memcpy(&yaw_Kd, &buffer[26], 4);
                    memcpy(&yaw_Ki, &buffer[30], 4);
                    memcpy(&yaw_Kp, &buffer[34], 4);
                    memcpy(&throttle, &buffer[38], 4);
                    rep = true;
                }

                Serial.print("Received PID parameters: ");
                Serial.println("Roll Kp: " + String(roll_Kp) + ", Ki: " + String(roll_Ki) + ", Kd: " + String(roll_Kd));
            }
        }
        vTaskDelay(5 / portTICK_PERIOD_MS); // Small delay to prevent task hogging CPU
    }
}
#endif

void computeAngle(void *parameters)
{
    int16_t aix, aiy, aiz, tempRaw;
    int16_t gix, giy, giz;
    float ax, ay, az;
    float gx, gy, gz;
    unsigned long microsNow;

    filter.begin(mad_freq);

    TickType_t last = xTaskGetTickCount();
    const TickType_t period = pdMS_TO_TICKS(1000 / mad_freq);

    for (;;)
    {

        // Pointer le registre ACCEL_XOUT_H
        Wire.beginTransmission(ICM20602_ADDR);
        Wire.write(ACCEL_XOUT_H);
        Wire.endTransmission(false); // repeated start important pour lire les deux octets

        // Demander 2 octets (High + Low)
        Wire.requestFrom(ICM20602_ADDR, 14);

        if (Wire.available() == 14)
        { // S'assurer que 6 octets sont disponibles (3 axes)
            aix = (Wire.read() << 8) | Wire.read();
            aiy = (Wire.read() << 8) | Wire.read();
            aiz = (Wire.read() << 8) | Wire.read();
            tempRaw = (Wire.read() << 8) | Wire.read();
            gix = (Wire.read() << 8) | Wire.read();
            giy = (Wire.read() << 8) | Wire.read();
            giz = (Wire.read() << 8) | Wire.read();
            ax = convertRawAcceleration(aix);
            ay = convertRawAcceleration(aiy);
            az = convertRawAcceleration(aiz);
            gx = convertRawGyro(gix);
            gy = convertRawGyro(giy);
            gz = convertRawGyro(giz);

            filter.updateIMU(gx, gy, gz, ax, ay, az);

            xSemaphoreTake(((DroneState *)parameters)->mutex, portMAX_DELAY);
            ((DroneState *)parameters)->roll = filter.getRoll();
            ((DroneState *)parameters)->pitch = filter.getPitch();
            ((DroneState *)parameters)->yaw = filter.getYaw();
            xSemaphoreGive(((DroneState *)parameters)->mutex);

            #if debug
            Serial.println(String(((DroneState *)parameters)->roll) + p1 + String(((DroneState *)parameters)->pitch) + p1 + String(((DroneState *)parameters)->yaw));
            // write the same print but with arbitrary values
            // Serial.println(String(90) + p1 + String(0) + p1 + String(180));
            #endif
        }
        else
        {
            // Serial.println("Erreur lecture I2C");
        }
        vTaskDelayUntil(&last, period);
    }
}

void flyDrone(void *parameters)
{

    TickType_t last = xTaskGetTickCount();
    const TickType_t period = pdMS_TO_TICKS(1000 / mad_freq);

    for (;;)
    {

        static uint32_t lastMicros = micros();
        uint32_t nowMicros = micros();

        float dt = (nowMicros - lastMicros) / 1e-6;
        lastMicros = nowMicros;

        xSemaphoreTake(((DroneState *)parameters)->mutex, portMAX_DELAY);
        roll = ((DroneState *)parameters)->roll;
        pitch = ((DroneState *)parameters)->pitch;
        heading = ((DroneState *)parameters)->yaw;
        xSemaphoreGive(((DroneState *)parameters)->mutex);

        // PID control for pitch
        pitch_error = pitch_consign - pitch;
        pitch_error_sum += pitch_error * dt;
        pitch_error_sum = constrain(pitch_error_sum, -100, 100); // Anti-windup for integral term
        float pitch_error_diff = (pitch_error - pitch_previous_error) / dt;
        float pitch_output = pitch_Kp * pitch_error + pitch_Ki * pitch_error_sum + pitch_Kd * pitch_error_diff;
        pitch_output = constrain(pitch_output, -50, 50); // Limit output to prevent excessive motor speeds
        pitch_previous_error = pitch_error;

        // PID control for roll
        roll_error = roll_consign - roll;
        roll_error_sum += roll_error * dt;
        roll_error_sum = constrain(roll_error_sum, -100, 100); // Anti-windup for integral term
        float roll_error_diff = (roll_error - roll_previous_error) / dt;
        float roll_output = roll_Kp * roll_error + roll_Ki * roll_error_sum + roll_Kd * roll_error_diff;
        roll_output = constrain(roll_output, -50, 50); // Limit output to prevent excessive motor speeds
        roll_previous_error = roll_error;

        // PID control for yaw
        yaw_error = yaw_consign - heading;
        yaw_error_sum += yaw_error * dt;
        yaw_error_sum = constrain(yaw_error_sum, -100, 100); // Anti-windup for integral term
        float yaw_error_diff = (yaw_error - yaw_previous_error) / dt;
        float yaw_output = yaw_Kp * yaw_error + yaw_Ki * yaw_error_sum + yaw_Kd * yaw_error_diff;
        yaw_output = constrain(yaw_output, -50, 50); // Limit output to prevent excessive motor speeds
        yaw_previous_error = yaw_error;

        float base_throttle = 100; // Base throttle for hover

        // Adjust throttle based on PID output
        frontLeftController(base_throttle - 0 + roll_output + 0);  // Front left motor
        frontRightController(base_throttle - 0 - roll_output - 0); // Front right motor
        backLeftController(base_throttle + 0 + roll_output - 0);   // Back left motor
        backRightController(base_throttle + 0 - roll_output + 0);  // Back right motor

        xTaskDelayUntil(&last, period);
    }
}
