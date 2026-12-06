/*
 * Control.h
 *
 * To contain Odomentry and Return to Start/Home Functionality Call Outs
 *
 */

#ifndef INC_CONTROL_H_
#define INC_CONTROL_H_


#include <stdint.h>
#include "../inc/Packet.h"



typedef enum { RTS_OFF = 0,
              RTS_ROTATE = 1,
              RTS_DRIVE = 2,
              RTS_ARRIVED = 3
             } RTS_State_t;





void  Odom_Reset(void);                                      // SET_HOME: x = y = heading = 0

void  Odom_Update(int32_t deltaL_ticks, int32_t deltaR_ticks);       // Update Position Base on Current Reading does the calulations

float Odom_X_mm(void);                                       // Returns X position of the rover in mm

float Odom_Y_mm(void);                                       // Returns  the Y position of the rover in mm

float Odom_Heading_rad(void);                                // Returns  the Heading based on initial start in rads



void RTS_Start(void);                                       // Return to Start Command Received

void RTS_Cancel(void);                                      // Stops RTS automation, Should be possible with user control inputs and bumper, or lost link/connection

RTS_State_t RTS_GetState(void);                             // Tell what state of the RTS is in

void RTS_Step(int8_t *LeftMotor_Percent, int8_t *RightMotor_Percent); // Contains the control mechanism/algorthim for RTS, when in RTS this should be call the same as Odometery Readings



#endif /* INC_CONTROL_H_ */
