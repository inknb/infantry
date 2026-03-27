#include "robot_status.h"
#include "chassis_control.h"
#include "can_rx.h"

// 阈值定义
#define RC_FLAG_THRESHOLD 10
#define CHASSIS_FLAG_THRESHOLD 200

// 系统状态变量
RC_State_t rc_state = RC_STATE_INIT;

// 计数标志位
uint32_t robot_rc_flag = 0;
uint32_t robot_chassis_flag = 0;

void robot_init(void)
{
    Can_Init();
    Dbus_Init();
    Chassis_Init();
}

//=========================================定时器=========================================//

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim == &htim2)
    {
        INCREMENT_FLAG(robot_rc_flag, RC_FLAG_THRESHOLD);
        INCREMENT_FLAG(robot_chassis_flag, CHASSIS_FLAG_THRESHOLD);
    }
}
//=========================================遥控器=========================================//

static void Update_rc_state(void)
{
    if (robot_rc_flag)
    {
        return;
    }
    robot_rc_flag = RC_FLAG_THRESHOLD;

    switch (rc_state)
    {
    case RC_STATE_PROCESSING:
        if (_Parse_RC_Data())
        {
            rc_state = RC_STATE_COMPLETE;
        }
        break;
    default:
        break;
    }
}

//=========================================主循环===========================================//

void Update_Robot_Status(void)
{
    Update_rc_state();
    Handle_Chassis_Motors();
}

// 空实现，供 gimbal_control.c 链接用
void Set_Shooter_Data_Updated(void)
{
}
