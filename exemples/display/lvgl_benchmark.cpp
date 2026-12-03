// SPDX-License-Identifier: MIT
#include <string.h>
#include "board.h"
#include "coredev/uart.h"
#include "iopinctrl.h"
#include "demos/lv_demos.h"

// The upstream scene table persists after the results screen is drawn.
const lv_demo_benchmark_scene_dsc_t * volatile g_LvglBenchmarkResults __attribute__((used));

static const IOPinCfg_t s_UartPins[] = {
	{UART_RX_PORT, UART_RX_PIN, UART_RX_PINOP, IOPINDIR_INPUT, IOPINRES_PULLUP, IOPINTYPE_NORMAL},
	{UART_TX_PORT, UART_TX_PIN, UART_TX_PINOP, IOPINDIR_OUTPUT, IOPINRES_NONE, IOPINTYPE_NORMAL},
};
static const UARTCfg_t s_UartCfg = {
	.DevNo = UART_DEVNO,
	.pIOPinMap = s_UartPins,
	.NbIOPins = sizeof(s_UartPins) / sizeof(s_UartPins[0]),
	.Rate = UART_BAUDRATE,
	.DataBits = 8,
	.Parity = UART_PARITY_NONE,
	.StopBits = 1,
	.FlowControl = UART_FLWCTRL_NONE,
};
static UARTDev_t s_Uart;

static void WriteLine(const char *pLine)
{
	int remaining = strlen(pLine);
	int sent;
	uint32_t start = lv_tick_get();

	while (remaining > 0 && lv_tick_elaps(start) < 100)
	{
		sent = DeviceIntrfTx(&s_Uart.DevIntrf, 0, (const uint8_t *)pLine, remaining);
		if (sent < 0)
		{
			break;
		}
		pLine += sent;
		remaining -= sent;
	}
}

static void PrintRow(const char *pName, uint32_t Count, uint32_t Cpu, uint32_t Fps,
	uint32_t Render, uint32_t Flush)
{
	char line[96];

	if (Count)
	{
		lv_snprintf(line, sizeof(line), "%s,%u,%u,%u,%u\r\n", pName,
			(unsigned)(Cpu / Count), (unsigned)(Fps / Count),
			(unsigned)(Render / Count), (unsigned)(Flush / Count));
	}
	else
	{
		lv_snprintf(line, sizeof(line), "%s,N/A,N/A,N/A,N/A\r\n", pName);
	}
	WriteLine(line);
}

static void ShowResults(const lv_demo_benchmark_summary_t *pSummary)
{
	const lv_demo_benchmark_scene_dsc_t *scene = pSummary->scenes;

	lv_demo_benchmark_summary_display(pSummary);
	g_LvglBenchmarkResults = pSummary->scenes;
	if (UARTInit(&s_Uart, &s_UartCfg))
	{
		WriteLine("Scene,CPU_percent,FPS,render_ms,flush_ms\r\n");
		while (scene->create_cb)
		{
			PrintRow(scene->name, scene->measurement_cnt, scene->cpu_avg_usage,
				scene->fps_avg, scene->render_avg_time, scene->flush_avg_time);
			scene++;
		}
		PrintRow("All scenes avg.", pSummary->valid_scene_cnt, pSummary->total_avg_cpu,
			pSummary->total_avg_fps, pSummary->total_avg_render_time, pSummary->total_avg_flush_time);
	}
}

void LvglCreateScreen()
{
	lv_demo_benchmark_set_end_cb(ShowResults);
	lv_demo_benchmark();
}
