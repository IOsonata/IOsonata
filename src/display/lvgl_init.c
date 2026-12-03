// SPDX-License-Identifier: MIT
#include <stdint.h>
#include "display/lvgl_init.h"
#include "lvgl.h"
#include "src/stdlib/builtin/lv_tlsf.h"

void *g_LvglPool;
size_t g_LvglPoolSize;

bool LvglInit(void *pMem, size_t Size)
{
	if (lv_is_initialized())
	{
		return pMem == g_LvglPool && Size == g_LvglPoolSize;
	}
	// Allow the TLSF control structure and LVGL's minimum 2 KiB of working memory.
	if (pMem == NULL || ((uintptr_t)pMem % lv_tlsf_align_size()) != 0 ||
		Size < lv_tlsf_size() + lv_tlsf_pool_overhead() + 2048U ||
		Size > lv_tlsf_block_size_max() || (uintptr_t)pMem > UINTPTR_MAX - Size)
	{
		return false;
	}
	g_LvglPool = pMem;
	g_LvglPoolSize = Size;
	lv_init();

	return lv_is_initialized();
}
