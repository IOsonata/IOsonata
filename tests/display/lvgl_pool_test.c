// SPDX-License-Identifier: MIT
#include <assert.h>
#include <stdint.h>
#include <string.h>

#include "display/lvgl_init.h"
#include "lvgl.h"

#define GUARD_SIZE 8U

static _Alignas(8) uint8_t s_Small[48U * 1024U + 2U * GUARD_SIZE];
static _Alignas(8) uint8_t s_Large[512U * 1024U + 2U * GUARD_SIZE];

static void CheckPool(uint8_t *pStorage, size_t Bytes, uint8_t *pOther)
{
	uint8_t *pool = pStorage + GUARD_SIZE;
	size_t size = Bytes - 2U * GUARD_SIZE;
	size_t request = size / 4;
	uint8_t *block;
	lv_mem_monitor_t usage;
	size_t i;

	memset(pStorage, 0xa5, Bytes);
	assert(LvglInit(pool, size));
	assert(LvglInit(pool, size));
	assert(!LvglInit(pool, size - GUARD_SIZE));
	assert(!LvglInit(pOther, size));

	lv_mem_monitor(&usage);
	assert(usage.total_size <= size);
	block = lv_malloc(request);
	assert((uintptr_t)block >= (uintptr_t)pool);
	assert((uintptr_t)block <= (uintptr_t)pool + size - request);
	memset(block, 0x5a, request);
	block = lv_realloc(block, 2U * request);
	assert((uintptr_t)block >= (uintptr_t)pool);
	assert((uintptr_t)block <= (uintptr_t)pool + size - 2U * request);
	for (i = 0; i < request; i++)
	{
		assert(block[i] == 0x5a);
	}
	assert(lv_malloc(size) == NULL);
	lv_free(block);
	assert(lv_mem_test() == LV_RESULT_OK);
	lv_deinit();
	for (i = 0; i < GUARD_SIZE; i++)
	{
		assert(pStorage[i] == 0xa5);
		assert(pool[size + i] == 0xa5);
	}
}

int main(void)
{
	assert(!LvglInit(NULL, sizeof(s_Small)));
	assert(!LvglInit(s_Small + 1, sizeof(s_Small) - 1));
	assert(!LvglInit(s_Small, 32));
	assert(!LvglInit(s_Small, SIZE_MAX));
	CheckPool(s_Small, sizeof(s_Small), s_Large);
	CheckPool(s_Large, sizeof(s_Large), s_Small);

	return 0;
}
