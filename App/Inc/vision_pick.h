#pragma once

#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>

bool Vision_Active(void);
void Vision_Stop(void);
const char *Vision_Begin(uint16_t stop_mm, uint16_t width_px, bool pick, uint32_t now);
void Vision_Receive(char *line, uint32_t now, char *reply, size_t size);
void Vision_Process(uint32_t now);
void Vision_Status(char *out, size_t size, uint32_t now);
bool Vision_BeginBox(uint16_t mm, uint32_t now);
bool Vision_Docked(void);
unsigned Vision_BoxRange(int angle10, uint32_t now);
const char *Vision_Reason(void);
void Vision_Box(uint16_t seq, int lock, int x, int angle10, int width, unsigned age, uint32_t now);
