#ifndef INC_FIR_H_
#define INC_FIR_H_

#include <stdint.h>

/* Decimating FIR of the 1-bit sigma-delta stream.
 * Input: 1 for +1, 0 for -1. Output: signed value x 10000.
 * Supported decimation factors: 32, 64, 128, 256, 512, 1024.
 * FIR_CaptureOutput() is called in EXTI at every decimation boundary.
 * FIR_GetOutput() is called from the main loop (never within SD EXTI).
 * Normal: 16*R-1 Q15 coefficients (about 75 dB at 0.5*fOUT).
 * High: 24*R-1 Q23 coefficients (>=100 dB stopband for supported R).
 */
void FIR_Init(void);
void FIR_SelectHighAttenuation(uint8_t enabled); // 0: normal, 1: high
uint8_t FIR_IsHighAttenuation(void);
void FIR_SetDecimation(uint16_t ratio);
void FIR_PushBit(uint8_t bit);
void FIR_CaptureOutput(void);
int32_t FIR_GetOutput(void);

#endif
