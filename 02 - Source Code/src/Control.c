/*
 * Control.c
 *
 *
 *
 *
 *Design choices (simplest working setup for counting wheel ticks):
 * - The Odometry readings and calulation are to happnen the same timeling loop as the
 *   motor Speed reporting(20ms).
 * - Theta Heading is  to -pi..+pi, + = counter-clockwise.
 * - Return-to-start is open-loop: rotate until within 10 deg, drive straight
 *   (30%, 20% within 300 mm), re-aim above 20 deg , stop within 100 mm
 */


#include "msp.h"
#include <stdint.h>
#include <math.h>
#include "../inc/Control.h"



#define MM_PER_TICK 0.612f
#define ROVER_WHEEL_WIDTH_MM 142.0f
#define PI 3.14159f

#define DEG_TO_RAD (PI / 180.0f)

static float X_position = 0;
static float Y_position = 0;
static float Theta_Heading = 0;

static RTS_State_t Rover_RTS_State = RTS_OFF;

// --------------------------- Odometry Functions -------------------------------------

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




// --------------------------- Return to Start Functions -------------------------------------


void RTS_Start(void)
{
    Rover_RTS_State = RTS_ROTATE;  // Begin to rotate towards correct heading
}



void RTS_Cancel(void)
{
    Rover_RTS_State = RTS_OFF;  // Stop/Cancel rover's RTS by going into RTS OFF
}


RTS_State_t RTS_GetState(void)
{
    return Rover_RTS_State;
}


void RTS_Step(int8_t *LeftMotor_Percent, int8_t *RightMotor_Percent)
{

    if(RTS_GetState() == RTS_OFF || RTS_GetState() == RTS_ARRIVED)
    {
       *LeftMotor_Percent = 0 ;
       *RightMotor_Percent = 0 ;
        return;
    }


    float RTS_X_Position = -X_position;
    float RTS_Y_Position = -Y_position;

    float Distance_To_Start = sqrtf(RTS_X_Position*RTS_X_Position + RTS_Y_Position*RTS_Y_Position);
    float Angle_Direction_To_Start = atan2f(RTS_Y_Position,RTS_X_Position);

    float Angle_Direction_Error = Angle_Direction_To_Start - Theta_Heading;


    if (Angle_Direction_Error > PI)
    {
       Angle_Direction_Error = Angle_Direction_Error - 2 * PI ;
    }


    else if (Angle_Direction_Error < -PI)
    {
        Angle_Direction_Error = Angle_Direction_Error + 2 * PI ;
    }

    // ARRIVED STATE
    if(Distance_To_Start < 100.0f)
    {
       Rover_RTS_State = RTS_ARRIVED ;
       *LeftMotor_Percent = 0 ;
       *RightMotor_Percent = 0 ;

       return;
    }



    // ROTATE STATE
    if(Rover_RTS_State == RTS_ROTATE)
    {
        if(fabsf(Angle_Direction_Error) < 10.0f * DEG_TO_RAD)
        {
            Rover_RTS_State = RTS_DRIVE ;                                   // Drive is next step
            *LeftMotor_Percent = 0 ;
            *RightMotor_Percent = 0 ;
        }

        else if(Angle_Direction_Error > 0.0f)                              // Home-point is to the left side
        {
           *LeftMotor_Percent = -25 ;
           *RightMotor_Percent = 25 ;
        }

        else
        {
            *LeftMotor_Percent = 25 ;                                      // Home-point is to the right side
            *RightMotor_Percent = -25 ;
        }
    }



    //DRIVE STATE
    else
    {
        if (fabsf(Angle_Direction_Error) > 20.0f * DEG_TO_RAD)
        {
            Rover_RTS_State = RTS_ROTATE;
            *LeftMotor_Percent = 0 ;
            *RightMotor_Percent = 0 ;
        }

        else
        {
            if(Distance_To_Start < 300.0f)
            {
                *LeftMotor_Percent = 20 ;
                *RightMotor_Percent = 20 ;
            }

            else
            {
                *LeftMotor_Percent = 30 ;
                *RightMotor_Percent = 30 ;
            }
        }
    }

}




