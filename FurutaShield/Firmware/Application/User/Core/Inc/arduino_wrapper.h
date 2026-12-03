/*
 * arduino_wrapper.h
 *
 *  Created on: 28. 5. 2026
 *      Author: ocuap
 */

#ifndef ARDUINO_WRAPPER_H
#define ARDUINO_WRAPPER_H

#include "main.h"
#include <stdint.h>

#define HIGH GPIO_PIN_SET
#define LOW GPIO_PIN_RESET

#ifdef __cplusplus
extern "C" {
#endif

/* GPIO */
void digitalWrite(GPIO_TypeDef *port, uint16_t pin, GPIO_PinState state);
GPIO_PinState digitalRead(GPIO_TypeDef *port, uint16_t pin);
void digitalToggle(GPIO_TypeDef *port, uint16_t pin);

/* Timing */
void delay(uint32_t ms);
uint32_t millis(void);

/* Double-buffer telemetry rows and send them via UART interrupts. */
void Serial_beginFrame(void);
int Serial_endFrame(void);
int Serial_writeBytes(const char *data, int length);
uint32_t Serial_droppedFrames(void);
void Serial_printStr(const char *text);
void Serial_printlnStr(const char *text);

void Serial_printInt(int value);
void Serial_printLong(long value);
void Serial_printUInt(uint32_t value);
void Serial_printFloat(float value, int decimals);
void Serial_printDouble(double value, int decimals);

void Serial_printFloat_default(float value);
void Serial_printDouble_default(double value);

int Serial_available(void);
int Serial_read(void);
int Serial_readLine(char *buffer, uint16_t max_len);

#ifdef __cplusplus
}
#endif

/*
 * _Generic funguje iba v C, nie v C++.
 * Preto tieto Arduino-like makrá schováme pred C++.
 */
#ifndef __cplusplus

#define Serial_print(x)                                                                            \
    _Generic((x),                                                                                  \
        char *: Serial_printStr,                                                                   \
        const char *: Serial_printStr,                                                             \
        int: Serial_printInt,                                                                      \
        long: Serial_printLong,                                                                    \
        uint32_t: Serial_printUInt,                                                                \
        float: Serial_printFloat_default,                                                          \
        double: Serial_printDouble_default)(x)

#define Serial_println(x)                                                                          \
    do {                                                                                           \
        Serial_print(x);                                                                           \
        Serial_printStr("\r\n");                                                                   \
    } while (0)

#endif /* !__cplusplus */

#endif /* ARDUINO_WRAPPER_H */ /* APPLICATION_USER_CORE_ARDUINO_WRAPPER_H_ */
