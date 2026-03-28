#pragma once
#include <WiFiUdp.h>
#include <DSHOTRMT.h>

#define PID_SETUP 1
#define debug 0


constexpr auto MOTOR01_PIN = GPIO_NUM_17;
constexpr auto MOTOR02_PIN = GPIO_NUM_16;
constexpr auto MOTOR03_PIN = GPIO_NUM_5;
constexpr auto MOTOR04_PIN = GPIO_NUM_2;

constexpr auto DSHOT_MODE = DSHOT600;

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