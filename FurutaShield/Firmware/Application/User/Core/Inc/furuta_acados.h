/*
 * furuta_acados.h
 *
 *  Created on: 3. 6. 2026
 *      Author: ocuap
 */

#ifndef FURUTA_ACADOS_H
#define FURUTA_ACADOS_H

#include <stdint.h>
#include "nmpc_qp_metrics.h"
#include "furuta.h"

#ifdef __cplusplus
extern "C" {
#endif

void FurutaAcados_Create(void);
void FurutaAcados_Initialize(FurutaState x);
float FurutaAcados_Compute(FurutaState x);
float FurutaAcados_Feedback(FurutaState x);
void FurutaAcados_Preparation(FurutaState x);

uint8_t FurutaAcados_IsCreated(void);
uint8_t FurutaAcados_IsInitialized(void);
int FurutaAcados_GetLastStatus(void);
int FurutaAcados_GetFeedbackStatus(void);
int FurutaAcados_GetPreparationStatus(void);
int FurutaAcados_GetCostMode(void); // 0 = swing-up, 1 = stabilization
int FurutaAcados_GetHorizon(void);
const NmpcQpMetrics *FurutaAcados_GetQpMetrics(void);

#ifdef __cplusplus
}
#endif

#endif /* FURUTA_ACADOS_H */
