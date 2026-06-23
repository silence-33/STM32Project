#include "control.h"
#include "headfile.h"
#include "remote.h"

#define CTRL_PERIOD   5
#define COMM_PERIOD   10
#define OTHER_PERIOD  100

void StartControlTask(void const * argument)
{
    for(;;)
    {
        Flow_GetData();

        IMU_Get_GyroAcc(&gyro_acc);

        IMU_Get_EulerAngle(&gyro_acc, &euler_angle, CTRL_PERIOD / 1000.0f);

        Flight_Calculate_PID(&gyro_acc,
                             &euler_angle,
                             &flight_rc_data,
                             CTRL_PERIOD / 1000.0f);

        HeightPidCtrl(&mini,
                      &flight_rc_data,
                      CTRL_PERIOD / 1000.0f);

        FlyControl();

        osDelay(CTRL_PERIOD);
    }
}

void StartCommTask(void const * argument)
{
    for(;;)
    {
        Remote_ReceiveData();

        osDelay(COMM_PERIOD);
    }
}

void StartOtherTask(void const * argument)
{
    for(;;)
    {
        LedScan();

        osDelay(OTHER_PERIOD);
    }
}