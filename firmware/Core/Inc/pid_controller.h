#ifndef PID_CONTROLLER_H
#define PID_CONTROLLER_H

typedef struct {
    float kp, ki, kd;
    float integral;
    float prev_error;
    float output_min, output_max;
    float integral_limit;
} PIDController;

void  PID_Init(PIDController *pid, float kp, float ki, float kd,
               float out_min, float out_max, float integral_limit);
float PID_Update(PIDController *pid, float error, float dt_sec);
void  PID_Reset(PIDController *pid);
void  PID_SetGains(PIDController *pid, float kp, float ki, float kd);

#endif /* PID_CONTROLLER_H */
