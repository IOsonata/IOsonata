/* SPDX-License-Identifier: MIT
 * Copyright (c) 2026, I-SYST inc.
 * OS services for the unchanged, pinned WPA sources.
 */
#ifndef IOSONATA_WPA_PORT_H
#define IOSONATA_WPA_PORT_H
#include <stddef.h>
#ifdef __cplusplus
extern "C" {
#endif
void *Esp32WpaAlloc(size_t Size);
void *Esp32WpaZalloc(size_t Size);
void *Esp32WpaRealloc(void *pMem, size_t Size);
void *Esp32WpaCalloc(size_t Count, size_t Size);
void Esp32WpaFree(void *pMem);
char *Esp32WpaStrdup(const char *pStr);
int Esp32WpaCompare(const void *pA, const void *pB, size_t Size);
#ifdef __cplusplus
}
#endif
#define os_malloc Esp32WpaAlloc
#define os_zalloc Esp32WpaZalloc
#define os_calloc Esp32WpaCalloc
#define os_realloc Esp32WpaRealloc
#define os_free Esp32WpaFree
#define os_strdup Esp32WpaStrdup
#define os_memcmp_const Esp32WpaCompare
#define os_bzero(p, n) memset((p), 0, (n))
#endif
