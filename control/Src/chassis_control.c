#include "chassis_control.h"

Chassis_t chassis;
Chassis_Status_t chassis_status = CHASSIS_INIT;

SpeedRampController x_ramp = {0};
SpeedRampController y_ramp = {0};
SpeedRampController gyro_ramp = {0};

/**
 * @brief 应用速度渐变控制
 * @param ramp 速度渐变控制器
 * @param target_speed 目标速度
 * @param dt 时间间隔（秒）
 * @return 更新后的当前速度
 */
float Apply_Speed_Ramp(SpeedRampController *ramp, float target_speed, float dt)
{
    // 计算速度差值
    float speed_diff = target_speed - ramp->current_speed;

    // 判断是加速还是减速
    float max_accel = (speed_diff > 0) ? ramp->max_acceleration : ramp->max_deceleration;
  
    // 应用加速度限制
    float allowed_diff = copysignf(
        fminf(fabsf(speed_diff), max_accel * dt),
        speed_diff);

    // 更新当前速度
    ramp->current_speed += allowed_diff;

    // 应用速度限制88
    ramp->current_speed = CLAMP(ramp->current_speed, -ramp->max_speed, ramp->max_speed);

    return ramp->current_speed;
}

void Chassis_Init(void)
{
    // ID=1 电机速度环PID: kp=15, ki=0.4, kd=0, i_limit=8000, 死区=0, 输出限幅=16000
    PID_Set_Config(&chassis.chassis_motors[0].speed_pid, 15, 0.4, 0, 8000, 0, 16000);
}

void Handle_Chassis_Motors(void)
{
    /* 节拍限流 5ms = 200Hz */
    static uint32_t last_tick = 0;
    uint32_t now = HAL_GetTick();
    if (now - last_tick < 5)
        return;
    last_tick = now;

    /* CH0 映射为目标转速 (-5000 ~ +5000 RPM) */
    chassis.chassis_motors[0].chassis_target = (int16_t)(RC_Ctl.rc.ch0 * 5000.0f);

    /* 闭环PID: 速度误差 → 电流输出 */
    int16_t force[4] = {0};
    force[0] = (int16_t)PID_Set_Err(
        &chassis.chassis_motors[0].speed_pid,
        chassis.chassis_motors[0].chassis_target - chassis.chassis_motors[0].speed);

    Send_Motor_Currents(&hcan1, 0x200, force);
}

void Handle_Supercap(uint8_t *data)
{
    // chassis.capacitor.input_voltage = (float)((data[1] << 8) | data[0]) / 100.0f;
    chassis.capacitor.cap_voltage = (float)((data[3] << 8) | data[2]) / 100.0f;
    // chassis.capacitor.input_current = (float)((data[5] << 8) | data[4]) / 100.0f;
    chassis.capacitor.set_power = (float)((data[7] << 8) | data[6]) / 100.0f;

    PID_Set_Err(&chassis.capacitor.cap_pid,
                12 - chassis.capacitor.cap_voltage);

    x_ramp.max_speed = -chassis.capacitor.cap_pid.output;
    y_ramp.max_speed = -chassis.capacitor.cap_pid.output;
}

void Chassis_Receive(void)
{
    chassis_status = CHASSIS_RECEIVING;
}

void Chassis_Control_Calculate(int16_t vx, int16_t vy, int16_t omega)
{
    for (int i = 0; i < 4; i++)
    {
        chassis.chassis_motors[i].chassis_target = (int16_t)(vx * MECANUM_MATRIX[i][0] +
                                                             vy * MECANUM_MATRIX[i][1] +
                                                             omega * MECANUM_MATRIX[i][2]);
    }
}
