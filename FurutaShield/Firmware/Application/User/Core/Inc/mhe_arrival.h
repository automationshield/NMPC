#ifndef MHE_ARRIVAL_H
#define MHE_ARRIVAL_H

/* Quadratic arrival factor owned by MHE. No recursive state observer is run. */
typedef struct {
    double mean[4];
    double information[4][4];
} MHEArrival;

typedef struct {
    double x[4], w[2];       // linearization point from the oldest MHE node
    double next[4];          // f(x,w,known command)
    double A[4][4], B[4][2]; // exact derivatives of the generated discrete model
    double y[2];             // ONLY the measurement leaving the window
    double r[2], q[2];       // measurement and acceleration-noise variances
} MHEArrivalFactor;

/* Gaussian marginalization of the oldest measurement, state and process noise.
 * Only information leaving the moving window is folded into the arrival cost.
 * On error, the arrival factor is unchanged. */
int MHEArrival_Advance(MHEArrival *arrival, const MHEArrivalFactor *factor);
#endif
