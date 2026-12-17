#ifndef _BALANCE_H_
#define _BALANCE_H_

#include <stdint.h>


extern float   ang_kp, ang_kd, ang_out, pitch_offset;
extern uint8_t state;

void BAL_Lieeeeee(void);
void BAL_FREE(void);
void BAL_STOP(void);
void BAL_LOOP(void);

#endif
