#ifndef FURUTA_EKF_H
#define FURUTA_EKF_H
#include <stdint.h>

typedef struct {
    float x[4]; // arm angle/rate, pendulum angle/rate; unwrapped angles
    float covariance[4][4];
    uint8_t initialized;
} FurutaEKF;

/* Returns 1 on success. Uses the command applied during the previous interval.
 * mask bit 0: valid arm measurement; bit 1: valid pendulum measurement. */
uint8_t FurutaEKF_Step(FurutaEKF *filter, float arm, float pendulum, float previous_u, float dt,
                       uint8_t measurement_mask);
/* Predicted prior BEFORE correction by this sample, for an MHE arrival cost.
 * A delayed copy can summarize only measurements preceding the MHE window. */
uint8_t FurutaEKF_StepWithPrior(FurutaEKF *filter, float arm, float pendulum, float previous_u,
                                float dt, uint8_t measurement_mask, float prior_x[4],
                                float prior_covariance[4][4]);
#endif
