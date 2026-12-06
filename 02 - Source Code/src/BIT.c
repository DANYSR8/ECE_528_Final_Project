/*
 * BIT.c
 *
 */

#include <stdint.h>
#include "../inc/BIT.h"


static uint32_t LeftMotor_StalledTime_ms = 0;           // how long each wheel has been commanded but not moving
static uint32_t RightMotor_StalledTime_ms = 0;
static uint8_t  Last_AtRest_Batt_Low_State  = 0;        // last resting-voltage verdict



void BIT_Update_Stall(int8_t Left_Motor_Last_CMD, int8_t Right_Motor_Last_CMD, int32_t LeftMotor_Speed, int32_t RightMotor_Speed,uint32_t ElapseTime_ms, uint8_t Bumper_Status)
{

    // Left Motor Check
    if (Left_Motor_Last_CMD != 0 && LeftMotor_Speed == 0 && Bumper_Status == 0 )
    {
        LeftMotor_StalledTime_ms = LeftMotor_StalledTime_ms + ElapseTime_ms;
    }

    else
    {
        LeftMotor_StalledTime_ms = 0;
    }


    // Right Motor Check
    if (Right_Motor_Last_CMD != 0 && RightMotor_Speed == 0 && Bumper_Status == 1 )
    {
        RightMotor_StalledTime_ms = RightMotor_StalledTime_ms + ElapseTime_ms;
    }

    else
    {
        RightMotor_StalledTime_ms = 0;
    }


}



void BIT_Update_Battery(uint16_t BatteryVoltage_mV,int32_t LeftMotor_Speed, int32_t RightMotor_Speed)
{

    if(LeftMotor_Speed == 0 && RightMotor_Speed == 0)
    {
        Last_AtRest_Batt_Low_State = BatteryVoltage_mV < BATTERY_LOW_THRESHOLD ;
    }

    else
    {
        Last_AtRest_Batt_Low_State = Last_AtRest_Batt_Low_State;
    }

}



uint8_t BIT_Get_Faults(uint8_t Link_Lost_Status, uint8_t Bumper_Status)
{

    uint8_t BIT_STATUS_WORD = 0;               // Word to Contain bits of the BIT indicating status


    if (Last_AtRest_Batt_Low_State == 1)
    {
        BIT_STATUS_WORD |= BIT_BATT_LOW ;           // Flips/Sets Low Battery BIT to True
    }


    if(LeftMotor_StalledTime_ms > MOTOR_STALLED_THRESHOLD)
    {
        BIT_STATUS_WORD |= BIT_STALL_L ;            // Flips/Sets Left Motor Stalled BIT to True
    }


    if(RightMotor_StalledTime_ms > MOTOR_STALLED_THRESHOLD)
    {
        BIT_STATUS_WORD |= BIT_STALL_R ;            // Flips/Sets Right Motor Stalled BIT to True
    }


    if(Link_Lost_Status == 1)
    {
        BIT_STATUS_WORD |= BIT_LINK_LOST;            // Flips/Sets Lost Link/Comms BIT to True
    }


    if(Bumper_Status == 1 )
    {
        BIT_STATUS_WORD |= BIT_BUMP_STATUS;         // Flips/Sets Bumper Status BIT to True

    }

return BIT_STATUS_WORD;

}
