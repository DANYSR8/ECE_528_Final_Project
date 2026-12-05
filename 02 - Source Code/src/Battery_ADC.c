/*
 * Refrence Resources
 * https://www.youtube.com/watch?v=Z7Ne_P2q4gE
 *
 *
 * This file uses a voltage divider with R1 and R2 values being 330k and 100k with the middle
 * node connected to Pin 6.0
 *
 * Pin Diagram
 * VSW --[ 33 k ]----- node --- P6.0 (J1.2)
 *                  |
 *                [ 10 k ]
 *                  |
 * GND -------------
 *
 *
 *
 * Design choices:
 *
 *  - Pin P6.0 / A15: a free analog pin on the RSLK not being used
 *
 *  - Single channel, single conversion, software start: battery voltage changes slowly, so one
 *    reading on demand is enough. No sequences, timers or DMA are needed.
 *
 *  - Polling instead of interrupts: a conversion takes only a few microseconds, so waiting for
 *    it is simpler than an ISR and costs almost nothing.
 *
 *  - AVCC (3.3 V) as the reference: no internal reference to set up. The 0.2326 divider keeps a
 *    full 9.6 V pack at 2.23 V, well under 3.3 V, and one calibration constant absorbs the
 *    regulator's small error.
 *
 *  - 14-bit result (the default): about 0.87 mV of battery voltage per count, far finer than
 *    the 100 mV accuracy we need. (2^14 = 16,384 levels for raw data, would need to multiply
 *    the voltage diver inverse to get what the true value of the battery is
 *    (R1 + R2) / R2  =  (330k + 100k) / 100k  =  4.3 for the scale factor)
 *
 *  - MODCLK with a 96-clock sample time (~3.8 us): the ADC's own clock, so no clock setup. The
 *    sample time is long enough for the divider to settle.
 */

#include "msp.h"                    // ADC14, P6 register names
#include <stdint.h>                 // uint16_t, uint32_t, uint64_t
#include "../inc/Battery_ADC.h"     // this driver's prototypes and #defines





void Battery_ADC_Init(void)
{
    //                                  P6.0 -> analog input A15 (datasheet Table 6-72: SEL1 = 1, SEL0 = 1)
    P6->SEL0 |= 0x01;                   // P6.0 SEL0 = 1
    P6->SEL1 |= 0x01;                   // P6.0 SEL1 = 1


    ADC14->CTL0 &= ~0x00000002;         // Bit 1 -> ENC = 0   settings can only change while ENC = 0

    //
    ADC14->CTL0  = 0x00000000;          // Start from all zeros
                                        //   Bit 0       SC     = 0     no conversion running
                                        //   Bits 17-18  CONSEQ = 00    one channel, one conversion
                                        //   Bits 19-21  SSEL   = 000   clock = MODCLK (~25 MHz)
                                        //   Bits 22-24  DIV    = 000   clock divide by 1
                                        //   Bits 27-29  SHS    = 000   start by software (SC bit)
    ADC14->CTL0 |= 0x00000010;          //   Bit 4       ON     = 1     power the ADC on
    ADC14->CTL0 |= 0x00000500;          //   Bits 8-11   SHT0   = 0101  sample for 96 clocks (~3.8 us)
    ADC14->CTL0 |= 0x04000000;          //   Bit 26      SHP    = 1     sample timer controls sample time



    ADC14->CTL1  = 0x00000030;          //   Bits 4-5    RES    = 11    14-bit result (0 to 16383)
                                        //   Bit 3       DF     = 0     unsigned result
                                        //   Bits 16-20  CSTARTADD = 0  result goes to MEM[0]


    ADC14->MCTL[0]  = 0x0000000F;       //   Bits 0-4    INCH   = 01111 input channel A15 (P6.0)
    ADC14->MCTL[0] |= 0x00000080;       //   Bit 7       EOS    = 1     last (only) channel in the sequence
                                        //   Bits 8-11   VRSEL  = 0000  V+ = AVCC (3.3 V), V- = GND
                                        //   Bit 13      DIF    = 0     single-ended (not differential)


    ADC14->IER0 = 0;                    // No ADC interrupts


    ADC14->CTL0 |= 0x00000002;          // Bit 1       ENC    = 1   Enabled/Start ADC
}





// Starts one conversion on A15 (P6.0), waits for it to finish, and returns the raw result (0-16383)

uint16_t Battery_ADC_ReadRaw(void)
{
    ADC14->CTL0 |= 0x00000001;                       // Bit 0  SC = 1: start one conversion (clears itself)
    while ((ADC14->IFGR0 & 0x00000001) == 0) { }     // Wait until MEM0's "result ready" flag is set
    return (uint16_t)ADC14->MEM[0];                  // Read the result; reading MEM0 also clears the flag
}



// Convert Reads and Converts ADC values to mV

uint16_t Battery_Read_mV(void)
{
    uint32_t sum_VoltReading = 0;


    for (int i= 0 ; i < 10 ; i++)
    {
        sum_VoltReading = sum_VoltReading + Battery_ADC_ReadRaw();  // take in 10 ADC readings
    }


    uint32_t avg_BatteryVoltage_raw = sum_VoltReading/10 ; // Getting average battery voltage form the 10 readings


    // Implementing the following equation:           max ADC voltage            (R1 + R2)
    //                                    raw  *     ------------------     *    ---------
    //                                              Number of ADC levels           R2
    //

    // Tried uint32_t then notice needed more values.

    uint64_t numerator = (uint64_t)avg_BatteryVoltage_raw * ADC_MAX_VOLTS_mV * (RESISTOR_1+RESISTOR_2);
    uint64_t denominator =  (uint64_t)ADC_LEVEL * RESISTOR_2 ;

    uint64_t BatteryVoltage_Reading_mV = numerator/denominator;

return (uint16_t)BatteryVoltage_Reading_mV;

}
