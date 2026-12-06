/*
 * Control.h
 *
 * To contain Odomentry and Return to Start/Home Functionality Call Outs
 *
 */

#ifndef INC_CONTROL_H_
#define INC_CONTROL_H_


#include <stdint.h>



void  Odom_Reset(void);                                      // SET_HOME: x = y = heading = 0

void  Odom_Update(int32_t deltaL_ticks, int32_t deltaR_ticks);       // Update Position Base on Current Reading does the calulations

float Odom_X_mm(void);                                       // Returns X position of the rover in mm

float Odom_Y_mm(void);                                       // Returns  the Y position of the rover in mm

float Odom_Heading_rad(void);                                // Returns  the Heading based on initial start in rads



#endif /* INC_CONTROL_H_ */
