/*
 * arduino_wrapper.c
 *
 *  Created on: 28. 5. 2026
 *      Author: ocuap
 */

#include "arduino_wrapper.h"
#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include <errno.h>
#include <math.h>
#include <limits.h>
#include "stm32h7xx_nucleo.h"
/////////////////////////////////////////////////////////
//////////////////   PIN MODE   ////////////////////////
////////////////////////////////////////////////////////

void digitalWrite(GPIO_TypeDef *port, uint16_t pin, GPIO_PinState state) {
    HAL_GPIO_WritePin(port, pin, state);
}

GPIO_PinState digitalRead(GPIO_TypeDef *port, uint16_t pin) {
    return HAL_GPIO_ReadPin(port, pin);
}

void digitalToggle(GPIO_TypeDef *port, uint16_t pin) {
    HAL_GPIO_TogglePin(port, pin);
}

/////////////////////////////////////////////////////////
//////////////////	   TIME	   ////////////////////////
////////////////////////////////////////////////////////

void delay(uint32_t ms) {
    HAL_Delay(ms);
}

uint32_t millis(void) {
    return HAL_GetTick();
}

/////////////////////////////////////////////////////////
////////////////// SERIAL PRINT ////////////////////////
////////////////////////////////////////////////////////
#define SERIAL_FRAME_CAPACITY 1024U
extern UART_HandleTypeDef hcom_uart[];
static uint8_t serial_frame[2][SERIAL_FRAME_CAPACITY];
static uint16_t serial_frame_length;
static uint8_t serial_frame_active, serial_frame_overflow;
static uint8_t serial_frame_index;
static volatile uint8_t serial_tx_active;
static uint32_t serial_dropped;

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *uart) {
    if (uart == &hcom_uart[COM1])
        serial_tx_active = 0;
}

uint32_t Serial_droppedFrames(void) {
    return serial_dropped;
}

int Serial_writeBytes(const char *data, int length) {
    if (length < 0 || (!data && length)) {
        errno = EINVAL;
        return -1;
    }
    if (serial_frame_active) {
        if ((unsigned)length > SERIAL_FRAME_CAPACITY - serial_frame_length) {
            serial_frame_overflow = 1;
        } else if (!serial_frame_overflow && length) {
            memcpy(serial_frame[serial_frame_index] + serial_frame_length, data, (unsigned)length);
            serial_frame_length += (uint16_t)length;
        }
        // Keep stdio usable; Serial_endFrame reports overflow and drops the whole row.
        return length;
    }
    // Boot/error messages remain synchronous; let any queued row finish first.
    const uint32_t start = HAL_GetTick();
    while (serial_tx_active) {
        if ((uint32_t)(HAL_GetTick() - start) >= 20U) {
            errno = EIO;
            return -1;
        }
    }
    int sent = 0;
    while (sent < length) {
        uint16_t chunk = (length - sent) > 65535 ? 65535 : (uint16_t)(length - sent);
        if (HAL_UART_Transmit(&hcom_uart[COM1], (uint8_t *)(data + sent), chunk, 20) != HAL_OK) {
            errno = EIO;
            return -1;
        }
        sent += chunk;
    }
    return sent;
}

void Serial_beginFrame(void) {
    if (serial_frame_active)
        return;
    fflush(stdout);
    serial_frame_length = 0;
    serial_frame_overflow = 0;
    serial_frame_active = 1;
}

int Serial_endFrame(void) {
    if (!serial_frame_active)
        return 0;
    fflush(stdout);
    serial_frame_active = 0;
    if (serial_frame_overflow) {
        ++serial_dropped;
        const char warning[] = "# serial frame overflow\r\n";
        Serial_writeBytes(warning, (int)sizeof(warning) - 1);
        return -1;
    }
    if (!serial_frame_length)
        return 0;
    if (serial_tx_active) {
        ++serial_dropped;
        return -1;
    }
    serial_tx_active = 1;
    if (HAL_UART_Transmit_IT(&hcom_uart[COM1], serial_frame[serial_frame_index],
                             serial_frame_length) != HAL_OK) {
        serial_tx_active = 0;
        ++serial_dropped;
        return -1;
    }
    // This buffer stays untouched until the completion callback; fill the other one.
    serial_frame_index ^= 1U;
    return serial_frame_length;
}

void Serial_printStr(const char *text) {
    if (text)
        Serial_writeBytes(text, (int)strlen(text));
}

void Serial_printlnStr(const char *text) {
    Serial_printStr(text);
    Serial_writeBytes("\r\n", 2);
}

static void serial_printUnsigned(unsigned long value) {
    char buffer[3 * sizeof(unsigned long) + 1];
    char *end = buffer + sizeof(buffer);
    char *cursor = end;
    do {
        *--cursor = (char)('0' + value % 10UL);
        value /= 10UL;
    } while (value);
    Serial_writeBytes(cursor, (int)(end - cursor));
}

void Serial_printInt(int value) {
    Serial_printLong((long)value);
}

void Serial_printLong(long value) {
    if (value < 0) {
        Serial_writeBytes("-", 1);
        serial_printUnsigned(0UL - (unsigned long)value); // includes LONG_MIN
    } else
        serial_printUnsigned((unsigned long)value);
}

void Serial_printUInt(uint32_t value) {
    serial_printUnsigned((unsigned long)value);
}

void Serial_printFloat_default(float value) {
    Serial_printFloat(value, 3);
}

void Serial_printDouble_default(double value) {
    Serial_printDouble(value, 3);
}

void Serial_printFloat(float value, int decimals) {
    Serial_printDouble((double)value, decimals);
}

void Serial_printDouble(double value, int decimals) {
    if (isnan(value)) {
        Serial_printStr("nan");
        return;
    }
    if (isinf(value)) {
        Serial_printStr(value < 0 ? "-inf" : "inf");
        return;
    }
    if (decimals < 0)
        decimals = 0;
    if (decimals > 6)
        decimals = 6;

    if (value < 0.0) {
        Serial_printStr("-");
        value = -value;
    }
    if (value >= (double)LONG_MAX) {
        Serial_printStr("ovf");
        return;
    }

    long int_part = (long)value;
    double frac = value - (double)int_part;
    long scale = 1;
    for (int i = 0; i < decimals; i++)
        scale *= 10;
    long frac_part = decimals ? (long)(frac * scale + 0.5) : 0;
    // Carry decimal rounding before emitting the integer: 1.96 -> 2.0,
    // not "1.10". Needed for sub-microsecond timing and sensor telemetry.
    if (decimals && frac_part >= scale) {
        ++int_part;
        frac_part = 0;
    }
    Serial_printLong(int_part);
    if (decimals > 0) {
        Serial_printStr(".");
        char buffer[6];
        for (int j = decimals - 1; j >= 0; --j) {
            buffer[j] = (char)('0' + frac_part % 10L);
            frac_part /= 10L;
        }
        Serial_writeBytes(buffer, decimals);
    }
}

/////////////////////////////////////////////////////////
////////////////// SERIAL READ /////////////////////////
/////////////////////////////////////////////////////////

extern UART_HandleTypeDef hcom_uart[];

int Serial_available(void) {
    /* Compatibility stub. Serial_read polls the UART for each byte. */
    return 1;
}

int Serial_read(void) {
    uint8_t ch;

    /* Poll without blocking. A return value of -1 indicates no byte was read. */
    if (HAL_UART_Receive(&hcom_uart[COM1], &ch, 1, 0) == HAL_OK) {
        return (int)ch;
    }

    return -1;
}

int Serial_readLine(char *buffer, uint16_t max_len) {
    static uint16_t idx = 0;

    int c;

    if (buffer == NULL || max_len == 0) {
        return 0;
    }

    while ((c = Serial_read()) >= 0) {
        if (c == '\r') {
            continue;
        }

        if (c == '\n') {
            buffer[idx] = '\0';
            idx = 0;
            return 1; // complete line received
        }

        if (idx < max_len - 1) {
            buffer[idx++] = (char)c;
        } else {
            // Discard the partial line on overflow.
            idx = 0;
            buffer[0] = '\0';
            return -1;
        }
    }

    return 0; // line still incomplete
}
