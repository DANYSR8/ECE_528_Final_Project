/*
 * main.c
 *
 * ECE 528 Final Project - Telemetry Rover with Link-Loss Return-to-Start
 * TI-RSLK MAX (MSP432P401R) controlled from a Windows laptop over an HC-05 Bluetooth link.
 *
 * Main loop (non-blocking, timed with SysTick Elapsed_ms):
 *  - Packets:     Packet_Poll() reads laptop commands (DRIVE, STOP, HEARTBEAT, SET_HOME, GO_HOME).
 *  - Link watch:  no valid packet for 300 ms -> stop motors and start Return-to-Start.
 *  - Every 20 ms: read encoders -> wheel speed (mm/s), odometry update, RTS step, BIT stall check.
 *  - Every 200 ms: battery read + BIT battery check, send one $T telemetry line (13 fields + checksum).
 *  - Bumper ISR stops the motors instantly; the main loop cancels RTS and handles back-up/clear.
 *
 * Modules used:
 *  HC05_UART / Packet  - Bluetooth UART, ring buffer, packet decode
 *  Motor / Timer_A0    - PWM motor drive
 *  Encoder             - wheel ticks (Timer_A3 capture)
 *  Control             - odometry and Return-to-Start state machine
 *  Battery_ADC         - battery voltage (ADC14, P6.0)
 *  BIT                 - built-in test fault word
 *  Bumper_Switches, SysTick_Interrupt, Clock, EUSCI_A0_UART (printf) - lab drivers
 */



#include "msp.h"
#include <stdint.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "inc/Clock.h"
#include "inc/CortexM.h"
#include "inc/GPIO.h"
#include "inc/EUSCI_A0_UART.h"
#include "inc/Motor.h"
#include "inc/HC05_UART.h"
#include "inc/Timer_A0_PWM.h"
#include "inc/Timer_A1_Interrupt.h"
#include "inc/Bumper_Switches.h"
#include "inc/SysTick_Interrupt.h"
#include "inc/Packet.h"
#include "inc/Battery_ADC.h"
#include "inc/Encoder.h"
#include "inc/Control.h"
#include "inc/BIT.h"




// ============ DEFINE CONSTANTS =====================================================================

#define READING_SPEED_PERIOD_MS 20

// ====================================================================================================
/*
 *
 *
 *
 *
 */
// =============== Global Variables ==================================================================


// Global flag that gets set in Bumper_Switches_Handler.
// This is used to detect if any collisions occurred when any one of the bumper switches are pressed.
volatile uint8_t collision_detected = 0;


// Initialize a global variable for SysTick to keep track of elapsed time in milliseconds resets every 500ms
volatile uint32_t SysTick_ms_elapsed = 0;

// Initlaize global varible to keep track how many milliseconds have gone by since the loop has started
// Increments with SysTick Handaler the Excutes every ms
volatile uint32_t Elapsed_ms = 0;


// Inizltizing Global Variables to be used calculate speed from Encoder readings
static uint32_t Last_Speed_Reading_Time_ms = 0;
static int32_t LeftEncoder_LastPostion = 0;
static int32_t RightEncoder_LastPostion = 0;

static int32_t LeftMotor_CurrentSpeedValue = 0;
static int32_t RightMotor_CurrentSpeedValue = 0;

// Initzlaion of Global Variables for Motor Stalling, the last command given for the motors (percent values)
static int8_t Left_Motor_Last_CMD = 0 ;
static int8_t Right_Motor_Last_CMD = 0;


// ====================================================================================================
/*
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 */
// =============== Additional Handler Functions =======================================================


/*
void TX_Msg_Test(void)
{

    HC05_UART_OutChar(170);
    Clock_Delay1ms(1);
    HC05_UART_OutChar(85);
    Clock_Delay1ms(1);
    HC05_UART_OutChar(255);
    Clock_Delay1ms(1);
    HC05_UART_OutChar(0);
    Clock_Delay1ms(1);

}
*/

/**
 * @brief Bumper switch interrupt handler function.
 *
 * This is the interrupt handler for the bumper switch interrupts. It is called when a falling edge event is detected on
 * any of the bumper switch pins. The function checks if a collision has already been detected; if not, it prints a collision
 * detection message along with the bumper switch state and sets the collision_detected flag to prevent further detections.
 *
 * @param bumper_switch_state An 8-bit unsigned integer representing the bumper switch states at the time of the interrupt.
 *
 * @return None
 */
void Bumper_Switches_Handler(uint8_t bumper_switch_state)
{
    if (collision_detected == 0)
    {
    printf("Collision Detected! Bumper Switch State: 0x%02X\n", bumper_switch_state);
    collision_detected = 1;

    // Temporray Motor Stop
    Motor_Stop();

    }
}


/**
 * @brief Interrupt service routine for the SysTick timer.
 *
 * The interrupt service routine for the SysTick timer increments the SysTick_ms_elapsed
 * global variable to keep track of the elapsed milliseconds. If collision_detected is 0, then
 * it checks if 500 milliseconds passed. It toggles the front yellow LEDs and turns off the back red LEDs
 * on the chassis board. Otherwise, if collision_detected is set, it turns off the front yellow LEDs
 * and turns on the back red LEDs on the chassis board.
 *
 * @param None
 *
 * @return None
 */
void SysTick_Handler(void)
{
    SysTick_ms_elapsed++;
    Elapsed_ms++;

    if (collision_detected == 0)
    {
        if (SysTick_ms_elapsed >= 500)
        {
            P8->OUT &= ~0xC0;
            P8->OUT ^= 0x21;
            SysTick_ms_elapsed = 0;
        }
    }

    else
    {
        P8->OUT |= 0xC0;
        P8->OUT &= ~0x21;
    }
}


/*
 *  Function aims to handle what to do when collision is detected, this is where we mostlty enter Safe mode
 */
void Handle_Collision()
{
    Motor_Backward(PWM_NOMINAL, PWM_NOMINAL);
    Clock_Delay1ms(1000);
    Motor_Stop();

    if (Bumper_Read() == 0)                     // all bumpers released
    {
        collision_detected = 0;
        printf("Collision cleared \n");
    }
    else                                        // still touching something
    {
        printf("Bumper still pressed, send STOP again \n");
    }


}



void Motor_Set(int8_t left_percent, int8_t right_precent) // Drives both motors from a percent value (-100 to 100). Negative = reverse.
{


    // Keeping values in range just in case accidental overshoot
    if (left_percent  >  100)
    {
        left_percent  =  100;
    }

    if (left_percent  < -100)
    {
        left_percent  = -100;
    }

    if (right_precent >  100)
    {
        right_precent =  100;
    }


    if (right_precent < -100){
        right_precent = -100;
    }

    // Saving Last Known Motor Commands
    Left_Motor_Last_CMD = left_percent;
    Right_Motor_Last_CMD = right_precent;


    // Percent to PWM: 100% = 14000 (period is 15000)
    uint16_t left_pwm  = abs(left_percent)  * 140;
    uint16_t right_pwm = abs(right_precent) * 140;


    if (left_percent == 0 && right_precent == 0)
    {
        Motor_Stop();
    }

    else if (left_percent >= 0 && right_precent >= 0)
    {
        Motor_Forward (left_pwm, right_pwm);
    }

    else if (left_percent <  0 && right_precent <  0)
    {
        Motor_Backward(left_pwm, right_pwm);
    }
    else if (left_percent <  0)
    {
        Motor_Left    (left_pwm, right_pwm);   // left back, right forward
    }

    else
    {
        Motor_Right(left_pwm, right_pwm);   // left forward, right back
    }
}

/*
   Telemetry Packet with  Telemnetry ID($T),
                          TimeElapsed(ms),
                          Link Staus(1/0),
                          Bump Status (1/0),
                          Number of RX Packets Good ,
                          Number of RX Packets Bad,
                          Battery Level,
                          Left Motro Speed,
                          Right Motor Speed,
                          X_position in mm,
                          Y Postion in mm ,
                          Heading in degrees,
                          RTS State,
                          BIT Status Word,
                          Checksum
*/
// Used to help with this :
// https://www.geeksforgeeks.org/c/snprintf-c-library/
// https://gist.github.com/lesovsky/d32a984f97cfcb991c54b27b5d6d3e0d

void Send_Telementry(uint8_t LinkLost_Status,
                     uint16_t BatteryVoltage_mV,
                     int32_t LeftMotor_CurrentSpeed,
                     int32_t RightMotor_CurrentSpeed,
                     long X_position,
                     long Y_position,
                     long Theta_Heading,
                     uint8_t Rover_RTS_State,
                     uint8_t BIT_Status_Word
                     )
{

    char telementry_packet[128] ;

    // Contructing Packert with System Data
    int unchecked_packet_len = snprintf(telementry_packet, sizeof(telementry_packet),
                                        "$T,%lu,%u,%u,%lu,%lu,%u,%ld,%ld,%ld,%ld,%ld,%u,%u",
                                        (unsigned long)Elapsed_ms,
                                        LinkLost_Status,
                                        collision_detected ,
                                        (unsigned long)pkt_stats.ok ,
                                        (unsigned long)pkt_stats.bad_chk,
                                        BatteryVoltage_mV,
                                        (long)LeftMotor_CurrentSpeed,
                                        (long)RightMotor_CurrentSpeed,
                                        X_position,
                                        Y_position,
                                        Theta_Heading,
                                        Rover_RTS_State,
                                        BIT_Status_Word
                                        );


    // Add a checksum to Telementry Packert
    uint8_t checksum = 0;
    for (int i = 1; i < unchecked_packet_len; i++)
    {
        checksum = checksum ^ telementry_packet[i];
    }


    // Adding checksum to  the end of telemnery packet
    snprintf(telementry_packet + unchecked_packet_len, sizeof(telementry_packet) - unchecked_packet_len, "*%02X\r\n", checksum);
    //printf("Sending Telementry \n");
    HC05_UART_OutString(telementry_packet);
}






// ========================================================================================================
/*
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 *
 */
// ================================ MAIN Loop ===========================================================
// ======================================================================================================
void main(void)
{

// Initialization

    DisableInterrupts();                                // Disables Interrupts from Cortex.c
    Clock_Init48MHz();                                  // Enables 48MHz Clock 'Master/System Clock'
    LED1_Init();                                        // Enables Red LED 'One Color'
    LED2_Init();                                        // Enables RGB LED 'MulitColor'
    EUSCI_A0_UART_Init_Printf();                        // Enables UART messages to be put in printf function

    Motor_Init();                                       // Enables Motors/Motor Driver to be used

    Bumper_Switches_Init(&Bumper_Switches_Handler);     // Enables Bumper Switch to be use as in Motor Control lab
    SysTick_Interrupt_Init(48000, 2);                   // Enables System Clock Interrupts for 48000 Clock Cycles priority level 2
    EnableInterrupts();                                 // ReEnables Interrupts

    HC05_UART_Init();                                   // Enables HC05 UART Bluetooth Comms
    Battery_ADC_Init();                                 // ADC14 on P6.0 (A15) for battery voltage
    Encoder_Init();                                     // Enables Encoder/TimerA3 to measure wheel movement
    Odom_Reset();                                       // Initialize the Odomentry Readings to zero

    char HC05_UART_Buffer[HC05_UART_BUFFER_SIZE] = {0};
    uint32_t Last_RX_ms = 0;
    uint32_t Last_TX_ms = 0;
    uint8_t Link_Lost = 0;


    Command_t LaptopCMD;

    while(1)
    {

    // -- Motor Testing --
        //MotorCheck();
        //Handle_Collision();



    // -- UART with Laptop  --
    int PacketType = Packet_Poll(&LaptopCMD, HC05_UART_Buffer);

    if (PacketType == 1)                            // new 6-byte packet
    {
        Last_RX_ms = Elapsed_ms;
        Link_Lost = 0;

        if (LaptopCMD.cmd == CMD_DRIVE)
        {
            RTS_Cancel();
            if (collision_detected == 0)
            {
                Motor_Set(LaptopCMD.arg1, LaptopCMD.arg2);
            }
        }



        else if (LaptopCMD.cmd == CMD_STOP)
        {
            RTS_Cancel();
            Motor_Set(0,0);
            if (collision_detected == 1)   // clear bump only if no switch pressed
            {
                Handle_Collision();
                Last_RX_ms = Elapsed_ms;

            }
        }



        else if (LaptopCMD.cmd == CMD_SET_HOME)
        {
            Odom_Reset();
            printf("Homepoint Has Been Set \n");
        }




        else if (LaptopCMD.cmd == CMD_GO_HOME)
        {

            if (collision_detected == 0)
            {
            RTS_Start();
            printf("Return to Home Started \n");
            }

        }



        // CMD_HEARTBEAT: nothing else to do, the link timer was already reset



    }
    else if (PacketType == 2)                       // Old "!B" packet
    {
        Last_RX_ms = Elapsed_ms;
        Link_Lost = 0;

        if (collision_detected == 0)
        {
            Decode_Controller_Packet(HC05_UART_Buffer);
        }
        else if (HC05_UART_Buffer[3] == '0')
        {
            Handle_Collision();
            Last_RX_ms = Elapsed_ms;

        }
    }



    // -- Link lost (once per loss) --
    if (Link_Lost == 0 && (Elapsed_ms - Last_RX_ms) > 300)
    {
        Motor_Set(0, 0);
        printf("LINK LOST \n");
        Link_Lost = 1;

        if (collision_detected == 0)
        {
            RTS_Start();
        }
    }



    // -- Motor Speed Calculation --
    // Calculate by taking (current - previous encoder position) / difference in time

    uint32_t dt = Elapsed_ms - Last_Speed_Reading_Time_ms;

    if(dt >= READING_SPEED_PERIOD_MS)
    {

        int32_t LeftEncoder_CurrentPosition ;
        int32_t RightEncoder_CurrentPosition ;

       Encoder_Read(&LeftEncoder_CurrentPosition, &RightEncoder_CurrentPosition);

       LeftMotor_CurrentSpeedValue = ((LeftEncoder_CurrentPosition - LeftEncoder_LastPostion) * ENC_MICROMETER_PER_TICK)/ (int32_t)dt ;
       RightMotor_CurrentSpeedValue =  ((RightEncoder_CurrentPosition - RightEncoder_LastPostion) * ENC_MICROMETER_PER_TICK)/ (int32_t)dt ;


       // Motor Stalled BIT Updates
       BIT_Update_Stall(Left_Motor_Last_CMD, Right_Motor_Last_CMD, LeftMotor_CurrentSpeedValue, RightMotor_CurrentSpeedValue, dt, collision_detected );


       // -- Odemtry Reporting --
       Odom_Update(LeftEncoder_CurrentPosition - LeftEncoder_LastPostion, RightEncoder_CurrentPosition - RightEncoder_LastPostion);


       // -- Return to Start (RTS) Entry Condtion --

       if (collision_detected == 1)
       {
           RTS_Cancel();
       }

       else if(RTS_GetState() != RTS_OFF )
       {

           int8_t RTS_Left_Motor_Percent = 0;
           int8_t RTS_Right_Motor_Percent = 0;

           RTS_Step(&RTS_Left_Motor_Percent, &RTS_Right_Motor_Percent);

           if (collision_detected == 0)          // bump may have arrived during RTS_Step
           {
               Motor_Set(RTS_Left_Motor_Percent, RTS_Right_Motor_Percent);
           }


       }

       LeftEncoder_LastPostion = LeftEncoder_CurrentPosition;
       RightEncoder_LastPostion = RightEncoder_CurrentPosition;
       Last_Speed_Reading_Time_ms = Elapsed_ms;

    }





    // -- Telemetry every 200 ms --
    if (Elapsed_ms - Last_TX_ms >= 200)
    {
        Last_TX_ms = Elapsed_ms;


        // Battery BIT & BIT Status Word Construction

        uint16_t BatteryVoltage_mV = Battery_Read_mV();
        BIT_Update_Battery(BatteryVoltage_mV, LeftMotor_CurrentSpeedValue, RightMotor_CurrentSpeedValue);

        uint8_t BIT_Status_WORD = BIT_Get_Faults(Link_Lost, collision_detected);

        Send_Telementry(Link_Lost,
                        BatteryVoltage_mV,
                        LeftMotor_CurrentSpeedValue,
                        RightMotor_CurrentSpeedValue,
                        (long)Odom_X_mm(),
                        (long)Odom_Y_mm(),
                        (long)(Odom_Heading_rad()*57.2958f),
                        RTS_GetState(),
                        BIT_Status_WORD
                        );
    }



    // ================================ ARCHIVE CODE ======================================

    /* OLD CONTROL TEST METHOD USING TERRATERM
     * // -- UART --
    if (HC05_UART_Data_Ready() == 1){

        Last_RX_ms = Elapsed_ms ;
        Link_Lost = 0 ;
        HC05_UART_InPacket(HC05_UART_Buffer);


        // -- Bumper check --
        if (collision_detected == 0)
        {
            Decode_Controller_Packet(HC05_UART_Buffer);   // drive normally
        }
        else if (HC05_UART_Buffer[3] == '0')        // a stop packet (!B50x) clears the bump
        {
            Handle_Collision();
            printf("Collision cleared \n");
        }
    }
    */



    /*
     *  Function aims to check motor are functioning, can potentially modify as a BIT check
     */
    /*
    void MotorCheck(void){


        Motor_Forward(PWM_NOMINAL, PWM_NOMINAL);
        Clock_Delay1ms(100);

        Motor_Stop();
        Clock_Delay1ms(1000);


        Motor_Backward(PWM_NOMINAL, PWM_NOMINAL);
        Clock_Delay1ms(100);

        Motor_Stop();
        Clock_Delay1ms(1000);


        Motor_Left(PWM_NOMINAL, PWM_NOMINAL);
        Clock_Delay1ms(100);

        Motor_Stop();
        Clock_Delay1ms(1000);


        Motor_Right(PWM_NOMINAL, PWM_NOMINAL);
        Clock_Delay1ms(100);

        Motor_Stop();
        Clock_Delay1ms(3000);


    }
    */



    /*
    void Process_HC05_UART_Data(char HC05_UART_Buffer[])
    {

        if(Check_HC05_UART_Data(HC05_UART_Buffer, "RGB LED GREEN"))
            {
                LED2_Output(RGB_LED_GREEN);

            }
        else if (Check_HC05_UART_Data(HC05_UART_Buffer,"RGB LED OFF"))
            {

                LED2_Output(RGB_LED_OFF);

            }


        else if(Check_HC05_UART_Data(HC05_UART_Buffer,"DANY"))
            {
                    TX_Msg_Test();
                    printf("Sending TX Msg A \n");
            }

        else
            {

            printf("HC05 UART Command Not Found \n");

            }

    }
    */





    }

}
