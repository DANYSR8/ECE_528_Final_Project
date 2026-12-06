/*
 * Control.c
 *
 *
 *
 *
 *Design choices (simplest working setup for counting wheel ticks):
 * - The Odometry readings and calulation are to happnen the same timeling loop as the
 * motor Speed reporting(20ms).
 */


#include "msp.h"
#include <stdint.h>
#include <math.h>
#include "../inc/Control.h"


#define MM_PER_TICK 0.612f
#define ROVER_WHEEL_WIDTH_MM 140.0f
#define PI 3.14159f


static float X_position = 0;
static float Y_position = 0;
static float Theta_Heading = 0;


void Odom_Reset(void)
{

    X_position = 0;
    Y_position = 0;
    Theta_Heading = 0;

}




void Odom_Update(int32_t deltaL_ticks, int32_t deltaR_ticks)
{

    float delta_L = deltaL_ticks * MM_PER_TICK ;
    float delta_R = deltaR_ticks * MM_PER_TICK ;

    float Center_Dist = (delta_L + delta_R)/2.0f ;
    float delta_Theta_Heading = (delta_R - delta_L)/ROVER_WHEEL_WIDTH_MM;

    X_position = X_position + (Center_Dist * cosf(Theta_Heading + delta_Theta_Heading/2));
    Y_position = Y_position + (Center_Dist * sinf(Theta_Heading + delta_Theta_Heading/2));
    Theta_Heading = Theta_Heading + delta_Theta_Heading;

    if (Theta_Heading > PI)
    {

    Theta_Heading = Theta_Heading - 2 * PI ;

    }

    else if (Theta_Heading < -PI)
    {

    Theta_Heading = Theta_Heading + 2 * PI ;

    }

}



float Odom_X_mm(void)
{
    return X_position;
}


float Odom_Y_mm(void)
{
    return Y_position;
}


float Odom_Heading_rad(void)
{
    return Theta_Heading;
}
