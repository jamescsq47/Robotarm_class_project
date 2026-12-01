#pragma once

#include <stdbool.h>
#include <stdint.h>

typedef enum { LINK_PC, LINK_PI, LINK_ZIGBEE, LINK_COUNT } SerialLink;
typedef enum { LINE_NONE, LINE_READY, LINE_INVALID } LineResult;

#define SERIAL_LINE_SIZE 192U
#define SERIAL_TX_SIZE 384U

void Serial_Init(void);
void Serial_Service(void);
bool Serial_CanWrite(SerialLink id);
bool Serial_Send(SerialLink id, const char *text);
LineResult Serial_ReadLine(SerialLink id, uint32_t now, const char **line);
uint8_t Serial_TakeEmergency(void);
