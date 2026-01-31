//pid.h
#pragma once
typedef struct {
    float Kp;
    float Ki;
    float Kd;

    float prev_error;
    float integral;
    
    float output_min;
    float output_max;
} PIDController;

//Initialize PID
void PID_Init(PIDController *pid, float Kp, float Ki, float Kd, float output_min, float output_max);

//compute PID output
float PID_Compute(PIDController *pid, float setpoint, float measured_value, float dt);
