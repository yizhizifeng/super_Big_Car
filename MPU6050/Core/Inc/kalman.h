#ifndef _KALMAN_H_
#define _KALMAN_H_

#include <stdint.h>

typedef struct
{
    float Q_angle;
    float Q_bias;
    float R_measure;

    float angle;
    float bias;
    float rate;

    float P[2][2];
} kalman_typedef;

void KALMAN_INIT(kalman_typedef *kalman);
float KALMAN_UPDATE(kalman_typedef *kalman, float newAngle, float newRate, float dt);

#endif // _KALMAN_H_