#pragma once
#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* Identical on both MCUs. Payload is ASCII without the final space + CRC. */
static inline uint16_t WireCrc(const char *s)
{
    uint16_t crc = 0xffff;
    while (*s) {
        crc ^= (uint16_t)(unsigned char)*s++ << 8;
        for (int i = 0; i < 8; ++i)
            crc = (uint16_t)((crc << 1) ^ ((crc & 0x8000) ? 0x1021 : 0));
    }
    return crc;
}
static inline bool WireSeal(char *s, size_t cap)
{
    size_t n = strlen(s);
    if (!n || n + 8 > cap) return false;
    return snprintf(s+n, cap-n, " %04X\r\n", (unsigned)WireCrc(s)) == 7;
}
static inline int WireOpen(char *s, char **fields, int cap)
{
    char *last = strrchr(s, ' ');
    if (!last || strlen(last+1) != 4 || strspn(last+1, "0123456789ABCDEF") != 4) return 0;
    *last = 0;
    if (WireCrc(s) != strtoul(last+1, NULL, 16)) return 0;
    int n = 0;
    for (;;) {
        if (!*s || *s == ' ' || n == cap) return 0;
        fields[n++] = s;
        s = strchr(s, ' ');
        if (!s) return n;
        *s++ = 0;
    }
}
static inline bool WireInt(const char *s, int32_t lo, int32_t hi, int32_t *out)
{
    bool neg = *s == '-';
    if (neg) ++s;
    if (!*s || strlen(s)>9 || s[strspn(s,"0123456789")]) return false;
    int32_t v = (int32_t)strtol(s,NULL,10);
    if (neg) v = -v;
    if (v < lo || v > hi) return false;
    *out = v;
    return true;
}
