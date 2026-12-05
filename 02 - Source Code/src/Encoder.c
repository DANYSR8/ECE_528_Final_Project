/*
 * Encoder.c
 *
 * Encoder_Init
 *
 * Design choices (simplest working setup for counting wheel ticks):
 *  - A channels on Timer_A3 capture: Port 10 has no pin interrupts, so a capture
 *    interrupt on each rising edge is the simplest way to catch every tick.
 *  - B channels as plain GPIO: read once per tick to decide forward or backward.
 *  - Count rising edges of A only: 360 ticks per wheel turn is plenty, and it keeps
 *    the interrupt rate low.
 *  - Timer runs continuously; we only use the interrupts, not the captured times.
 */



#include "msp.h"
#include <stdint.h>
#include "../inc/Encoder.h"


volatile int32_t enc_right = 0;        // right wheel ticks, + = forward
volatile int32_t enc_left  = 0;        // left wheel ticks,  + = forward


void Encoder_Init(void)
{
                                        // A channels: P10.4 (right) and P10.5 (left) -> Timer_A3 capture inputs
    P10->SEL0 |=  0x30;                 // P10.4, P10.5 SEL0 = 1
    P10->SEL1 &= ~0x30;                 // P10.4, P10.5 SEL1 = 0  -> TA3.CCI0A / TA3.CCI1A
    P10->DIR  &= ~0x30;                 //  Set to inputs

                                        // B channels: P5.0 (right) and P5.2 (left) -> plain GPIO inputs
    P5->SEL0 &= ~0x05;                  // P5.0, P5.2 SEL0 = 0
    P5->SEL1 &= ~0x05;                  // P5.0, P5.2 SEL1 = 0  -> GPIO
    P5->DIR  &= ~0x05;                  // inputs

                                        //   Timer_A3 Set up
    TIMER_A3->CTL  = 0x0000;            //   Disable Timer so that it can be configured
    TIMER_A3->CTL |= 0x0200;            //   Bits 8-9   TASSEL = 10  clock = SMCLK (12 MHz)
    TIMER_A3->CTL |= 0x00C0;            //   Bits 6-7   ID     = 11  divide by 8 -> 1.5 MHz
    TIMER_A3->CTL |= 0x0004;            //   Bit 2      TACLR  = 1   clear the counter
    TIMER_A3->EX0  = 0x0000;            //   Extra divider = 1

                                        //   Capture channel 0 (right wheel)
    TIMER_A3->CCTL[0]  = 0x0000;        //   Make everything zero before configuring
    TIMER_A3->CCTL[0] |= 0x4000;        //   Bits 14-15 CM   = 01  capture on rising edge
    TIMER_A3->CCTL[0] |= 0x0800;        //   Bit 11     SCS  = 1   sync capture to the timer clock
    TIMER_A3->CCTL[0] |= 0x0100;        //   Bit 8      CAP  = 1   capture mode
    TIMER_A3->CCTL[0] |= 0x0010;        //   Bit 4      CCIE = 1   interrupt on each capture

                                        //   Capture channel 1 (left wheel): same settings
    TIMER_A3->CCTL[1]  = 0x4910;        //   --- Same Settings as Channel 0


    NVIC_SetPriority(TA3_0_IRQn, 2);    // CCR0 interrupt (right wheel)
    NVIC_EnableIRQ(TA3_0_IRQn);
    NVIC_SetPriority(TA3_N_IRQn, 2);    // CCR1-4  interrupt (left wheel)
    NVIC_EnableIRQ(TA3_N_IRQn);

                                        //   Start the timer ----
    TIMER_A3->CTL |= 0x0020;            //   Bits 4-5   MC = 10  continuous mode
}




void TA3_0_IRQHandler(void)                     // Right Wheel
{
    TIMER_A3->CCTL[0] &= ~0x0001;               // Acknowledge Capture/Compare interrupt and clear it

    uint8_t Right_Encoder_Channel_B = (P5->IN & 0x01);    // ERB (P5.0) -> 0 or 1 Read Status of Pin 5



    if (Right_Encoder_Channel_B == ENC_RIGHT_FWD_WHEN_B_HIGH)
    {
        enc_right++;
    }

    else
    {
        enc_right--;
    }
}




void TA3_N_IRQHandler(void)                         // Left wheel
{
    if (TIMER_A3->CCTL[1] & 0x0001)                 // CCR1 capture flag set?
    {
        TIMER_A3->CCTL[1] &= ~0x0001;               // Clear it
        uint8_t Left_Encoder_Channel_B = (P5->IN & 0x04) >> 2;   // ELB (P5.2) -> shift bit so we can compare  0 or 1

        if (Left_Encoder_Channel_B == ENC_LEFT_FWD_WHEN_B_HIGH)
            enc_left++;
        else
            enc_left--;
    }
}



// Found PRIMASK is an ARM core register and cna be used
// to trun off ISR so that we can copy both counts with interrupts off so left and right
// come from the same instant.

// Use Refrence
// https://onlinedocs.microchip.com/oxy/GUID-199548F4-607C-436B-80C7-E4F280C1CAD2-en-US-1/GUID-1845A3E3-4F0E-4EB8-87E3-FDBF566799FE.html

void Encoder_Read(int32_t *left, int32_t *right)
{
    uint32_t primask = __get_PRIMASK();   // save current interrupt state
    __disable_irq();                      // no ISR can run during the copy
    *left  = enc_left;
    *right = enc_right;
    __set_PRIMASK(primask);               // restore (re-enables if it was on)
}
