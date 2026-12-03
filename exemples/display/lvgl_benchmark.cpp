// SPDX-License-Identifier: MIT
#include "demos/lv_demos.h"

// The upstream scene table persists after the results screen is drawn.
const lv_demo_benchmark_scene_dsc_t * volatile g_LvglBenchmarkResults __attribute__((used));

static void ShowResults(const lv_demo_benchmark_summary_t *pSummary)
{
	lv_demo_benchmark_summary_display(pSummary);
	g_LvglBenchmarkResults = pSummary->scenes;
}

void LvglCreateScreen()
{
	lv_demo_benchmark_set_end_cb(ShowResults);
	lv_demo_benchmark();
}
