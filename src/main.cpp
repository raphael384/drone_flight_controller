#include <Wire.h>
#include <Arduino.h>
#include <MadgwickAHRS.h>
#include <pid.h>
#include <WiFi.h>

// ICM-20602 I2C address (default is 0x68 when AD0 is low)
#define ICM20602_ADDR 0x68

// Register addresses
#define WHO_AM_I 0x75
#define PWR_MGMT_1 0x6B
#define ACCEL_XOUT_H 0x3B


// ---------- CONFIG WiFi ----------
const char *ssid = "A3 Hotspot";
const char *password = "raphraph";

// ---------- CONFIG UDP ----------
WiFiUDP udp;
const int localPort = 4210; // port d'écoute de l'ESP32

static unsigned long loopCounter = 0;

void frequency(void *parameters)
{
  for (;;)
  {
    Serial.println(loopCounter);
    loopCounter = 0;
    vTaskDelay(1000 / portTICK_PERIOD_MS);
  }
}

void setup()
{
  Wire.begin(21, 22);   // Initialize I2C communication
  Serial.begin(115200); // Initialize serial communication for debugging

  // Connexion WiFi
  Serial.println("Connexion au WiFi...");
  WiFi.begin(ssid, password);
  while (WiFi.status() != WL_CONNECTED)
  {
    delay(500);
    Serial.print(".");
  }
  Serial.println("\nWiFi connecté !");
  Serial.print("Adresse IP ESP32: ");
  Serial.println(WiFi.localIP());

  // Démarre UDP
  udp.begin(localPort);

  // Wake up the ICM-20602
  Wire.beginTransmission(ICM20602_ADDR);
  Wire.write(PWR_MGMT_1); // Power management register
  Wire.write(0x00);       // Set to 0 to wake up the sensor
  Wire.endTransmission();

  // Verify communication by reading the WHO_AM_I register
  Wire.beginTransmission(ICM20602_ADDR);
  Wire.write(WHO_AM_I);
  Wire.endTransmission();
  Wire.requestFrom(ICM20602_ADDR, 1);

  if (Wire.available())
  {
    byte whoAmI = Wire.read();
    if (whoAmI == 0x12)
    { // Expected WHO_AM_I value for ICM-20602
      Serial.println("ICM-20602 detected!");
    }
    else
    {
      Serial.print("Unexpected WHO_AM_I value: 0x");
      Serial.println(whoAmI, HEX);
    }
  }
  else
  {
    Serial.println("Failed to communicate with ICM-20602.");
  }

  // Ensure the pins used for controllers are outputs (required for LEDs/PWM)
  pinMode(5, OUTPUT);
  pinMode(17, OUTPUT);
  pinMode(16, OUTPUT);
  pinMode(2, OUTPUT);

  static DroneState droneState;
  droneState.mutex = xSemaphoreCreateMutex();
  droneState.roll = 0.0f;
  droneState.pitch = 0.0f;
  droneState.yaw = 0.0f;
  droneState.freq = 100; // 100 Hz update rate

  xTaskCreate(computeAngle, "ComputeAngleTask", 4096, &droneState, 1, NULL);
  xTaskCreate(flyDrone, "FlyDroneTask", 4096, &droneState, 1, NULL);

#if PID_SETUP
  xTaskCreate(chgmt_pid, "ChangePIDTask", 4096, NULL, 1, NULL); // Run on core 0 to handle UDP communication
#endif
  // xTaskCreate(frequency, "FrequencyTask", 2048, NULL, 1, NULL);
}

void loop()
{
}
