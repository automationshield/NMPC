#ifndef FURUTA_MHE_H
#define FURUTA_MHE_H
#include <stdint.h>
typedef struct {
    double preparation_us, estimation_us, rti_us, metrics_read_us;
    uint32_t valid; /* 1 iff an acados solve was attempted in this sample. */
} FurutaMHEPhaseMetrics;
const FurutaMHEPhaseMetrics *FurutaMHE_GetPhaseMetrics(void);
/* Read after control computations, before telemetry; solver times persist per capsule. */
void FurutaMHE_ReadPhaseMetrics(void);
/* Pure C API, also used by native replay tests. Control/shadow selection is external. */
int FurutaMHE_Init(void);
void FurutaMHE_Reset(void);
void FurutaMHE_Push(float arm, float pendulum, float previous_u, const float seed[4],
                    uint8_t valid);
int FurutaMHE_Solve(void);
void FurutaMHE_Skip(void); // -6: no time left; keep measurements, invalidate warm start
void FurutaMHE_GetState(double state[4]);
int FurutaMHE_GetStatus(
    void); // -7: disabled, -2: filling window, 0: solved; positive: acados status
int FurutaMHE_GetHorizon(void);
void FurutaMHE_GetArrival(double mean[4], double information[16]);
#endif
