#pragma once
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
void Mission_Init(void);
void Mission_DebugPoll(uint32_t now);
void Mission_Points(void);
bool Mission_Active(void);
void Mission_Stop(void);
void Mission_Process(uint32_t now);
void Mission_Radio(const char *text, uint32_t now, bool busy);
void Mission_Camera(char *line, uint32_t now, char *reply, size_t size);
void Mission_Status(char *text, size_t size, uint32_t now);
void Mission_Heading(char *out, size_t size, uint32_t now);
void Mission_Config(char *text, char *reply, size_t size);
