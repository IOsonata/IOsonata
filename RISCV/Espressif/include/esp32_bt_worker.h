/* SPDX-License-Identifier: MIT */
/* Private port for the single C3/C6 controller task. */
#ifndef IOSONATA_ESP32_BT_WORKER_H
#define IOSONATA_ESP32_BT_WORKER_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define ESP32_BT_MSTATUS_MIE (1U << 3)
#define ESP32_BT_IRAM __attribute__((section(".iram.text.bt_irq")))

typedef void (*Esp32BtHandler_t)(void *);

/* The vendor task-create callbacks take a stack size in bytes and return 1
 * on success. The task runs on the next foreground poll. */
int Esp32BtTaskCreate(void *pEntry, const char *pName, uint32_t StackBytes,
	void *pArg, uint32_t Priority, void *pHandle, uint32_t Core);
void Esp32BtTaskDelete(void *pHandle);
void *Esp32BtCurrentTask(void);
void Esp32BtTaskYield(void);
void Esp32BtWorkerPoll(void);
bool Esp32BtWorkerPending(void);

/* Sample before checking the queue/semaphore. Park only if a producer
 * has not signalled since the sample. ISR callers only signal. */
uint32_t Esp32BtWakeCount(void);
void Esp32BtWorkerWake(void);
void Esp32BtWorkerWait(uint32_t Count, uint32_t TimeoutMs);
uint32_t Esp32BtMillis(void);

bool Esp32BtInRadioIrq(void);
int Esp32BtC3IrqAlloc(int Core, int Source, Esp32BtHandler_t Handler, void *pArg, void **pHandle);
int Esp32BtC6IrqAlloc(int Source, int Flags, Esp32BtHandler_t Handler, void *pArg, void **pHandle);
int Esp32BtIrqEnable(void *pHandle);
int Esp32BtIrqDisable(void *pHandle);
int Esp32BtC3IrqFree(void *pHandle);
int Esp32BtC6IrqFree(void **pHandle);

#ifdef __cplusplus
}
#endif
#endif
