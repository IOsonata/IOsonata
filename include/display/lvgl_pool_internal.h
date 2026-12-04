// SPDX-License-Identifier: MIT
#pragma once

// LVGL includes this hook only in its built-in allocator implementation.
// Its TLSF free-list geometry is compiled separately using the configured limit.
extern void *g_LvglPool;
extern size_t g_LvglPoolSize;

#undef LV_MEM_SIZE
#define LV_MEM_SIZE g_LvglPoolSize
#define LV_MEM_POOL_ALLOC(Size) g_LvglPool
