/*
 * BIT.h
 *
 * Quick Built in Test Functionality
 *  Battery Level
 *  Motor Stalled
 *  Link Lost Status Occured
 *  Bumper Status
 */

#ifndef INC_BIT_H_
#define INC_BIT_H_


#include <stdint.h>

#define BIT_BATT_LOW        0x01    // resting battery < 7.2 V
#define BIT_STALL_L         0x02    // left motor commanded, no ticks for 500 ms
#define BIT_STALL_R         0x04    // right motor commanded, no ticks for 500 ms
#define BIT_LINK_LOST       0x08    // copy of Link_Lost
#define BIT_BUMP_STATUS     0x10    // copy of collision_detected

#define BATTERY_LOW_THRESHOLD 7200
#define MOTOR_STALLED_THRESHOLD 500


void BIT_Update_Stall(int8_t Left_Motor_Last_CMD, int8_t Right_Motor_Last_CMD, int32_t LeftMotor_Speed, int32_t RightMotor_Speed,uint32_t ElapseTime_ms, uint8_t Bumper_Status);   // every 20 ms

void BIT_Update_Battery(uint16_t BatteryVoltage_mV,int32_t LeftMotor_Speed, int32_t RightMotor_Speed); // every 200 ms

uint8_t BIT_Get_Faults(uint8_t Link_Lost_Status, uint8_t Bumper_Status);  // builds the fault byte


#endif /* INC_BIT_H_ */
