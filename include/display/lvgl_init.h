// SPDX-License-Identifier: MIT
#pragma once

#include <stdbool.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

// Call instead of lv_init() with caller-owned, pointer-aligned storage. Keep the pool
// available until lv_deinit(). Repeated initialization requires the same pool.
bool LvglInit(void *pMem, size_t Size);

#ifdef __cplusplus
}
#endif
