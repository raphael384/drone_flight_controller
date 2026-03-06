#pragma once
#include <WiFiUdp.h>

#define PID_SETUP 1
#define debug 0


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