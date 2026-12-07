/*
 * Battery_ADC.h
 *
 * Reference Resources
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
 */

#ifndef INC_BATTERY_ADC_H_
#define INC_BATTERY_ADC_H_


#include <stdint.h>

#define VBAT_LOW_MV      7200
#define VBAT_CRIT_MV     6600
#define VBAT_HYST_MV      200

#define RESISTOR_1 33000
#define RESISTOR_2 10000
#define ADC_LEVEL  16384
#define ADC_MAX_VOLTS_mV  3300


void     Battery_ADC_Init(void);       // Set up ADC14: P6.0 (A15)
uint16_t Battery_ADC_ReadRaw(void);    // Run one conversion and return the raw result (0-16383)
uint16_t Battery_Read_mV(void);        // Average 10 readings and convert to battery voltage in mV (divider ratio applied)




#endif /* INC_BATTERY_ADC_H_ */
