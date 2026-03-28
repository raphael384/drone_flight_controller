#pragma once
#include <WiFiUdp.h>
#include <DSHOTRMT.h>

// State variables
#define PID_SETUP 1
#define debug 0

// ICM-20602 I2C address (default is 0x68 when AD0 is low)
#define ICM20602_ADDR 0x68

// Register addresses
#define WHO_AM_I 0x75
#define PWR_MGMT_1 0x6B
#define ACCEL_XOUT_H 0x3B

// Pin definitions
constexpr auto MOTOR01_PIN = GPIO_NUM_17;
constexpr auto MOTOR02_PIN = GPIO_NUM_16;
constexpr auto MOTOR03_PIN = GPIO_NUM_5;
constexpr auto MOTOR04_PIN = GPIO_NUM_2;

constexpr auto DSHOT_MODE = DSHOT600;

constexpr auto I2C_SDA_PIN = GPIO_NUM_21;
constexpr auto I2C_SCL_PIN = GPIO_NUM_22;

constexpr auto WIFI_SSID = "A3 Hotspot";
constexpr auto WIFI_PASSWORD = "raphraph";




extern DShotRMT motor01;
extern DShotRMT motor02;
extern DShotRMT motor03;
extern DShotRMT motor04;

void computeAngle(void *parameters);
void flyDrone(void * parameters);
void chgmt_pid (void * parameters);
extern WiFiUDP udp;

typedef struct
{
    float roll, pitch, yaw;
    SemaphoreHandle_t mutex;
    int freq;
} DroneState;