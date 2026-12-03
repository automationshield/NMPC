#ifndef ARM_REFERENCE_H
#define ARM_REFERENCE_H
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
uint8_t ArmReference_Init(void);
void ArmReference_Reset(void);
void ArmReference_Update(uint8_t tracking_enabled);
float ArmReference_Get(void);
float ArmReference_Target(void);
uint32_t ArmReference_Raw(void);
uint8_t ArmReference_Valid(void);
#ifdef __cplusplus
}
#endif
#endif
