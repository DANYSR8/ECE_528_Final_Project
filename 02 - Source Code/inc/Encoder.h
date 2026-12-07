/*
 * Encoder.h
 *
 * From RSLK MAX User Guide:
 * Uses Pins 10.4 and 10.5 for Channel A Pins of Encoder
 * Uses Pins 5.0 and 5.2  for Channel B Pins of Encoder
 *
 *
 * Encoder Principle:
 *
 *  [Channel A]    [Channel B]
 *       |              |
 *       |              |
 *
 * Depending which channel goes high first when rotaing we can
 * determine direction of the wheel
 */

#ifndef INC_ENCODER_H_
#define INC_ENCODER_H_

#include <stdint.h>


#define ENC_RIGHT_FWD_WHEN_B_HIGH   1
#define ENC_LEFT_FWD_WHEN_B_HIGH    1

#define ENC_MICROMETER_PER_TICK 612         // 1 Meter Test Display 1634 Ticks

extern volatile int32_t enc_right;
extern volatile int32_t enc_left;

void Encoder_Init(void);                             // Set up P10.4/P10.5 as Timer_A3 captures and P5.0/P5.2 as input
void Encoder_Read(int32_t *left, int32_t *right);    // Copy both tick counts at the same instant (interrupts briefly disabled)


#endif /* INC_ENCODER_H_ */
