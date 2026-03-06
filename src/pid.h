#pragma once
# include <MadgwickAHRS.h>

void computeAngle(void *parameters);
void flyDrone(void * parameters);

typedef struct
{
    float roll, pitch, yaw;
    SemaphoreHandle_t mutex;
    int freq;
} DroneState;