/**-------------------------------------------------------------------------
@file	ResetEntry.c

@brief	Generic ResetEntry code for ARM CMSIS with GCC compiler

@author	Hoang Nguyen Hoan
@date	Mar. 14, 2014

@license

Copyright (c) 2014, I-SYST inc., all rights reserved

Permission to use, copy, modify, and distribute this software for any purpose
with or without fee is hereby granted, provided that the above copyright
notice and this permission notice appear in all copies, and none of the
names : I-SYST or its contributors may be used to endorse or
promote products derived from this software without specific prior written
permission.

For info or contributing contact : hnhoan at i-syst dot com

THIS SOFTWARE IS PROVIDED BY THE REGENTS AND CONTRIBUTORS ``AS IS'' AND ANY
EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
DISCLAIMED. IN NO EVENT SHALL THE REGENTS OR CONTRIBUTORS BE LIABLE FOR ANY
DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
(INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND
ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
(INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF
THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

----------------------------------------------------------------------------*/
#include <stdint.h>
#include <string.h>
#include <stdio.h>
#include <sys/types.h>
#include <sys/stat.h>
#include <errno.h>

#if defined ( __ARMCC_VERSION )
extern int Image$$ER_ZI$$Length;
extern char Image$$ER_ZI$$Base[];
#else
extern unsigned long __etext;	// Begin of data in FLASH location
extern unsigned long __data_loc__;
extern unsigned long __data_start__;	// RAM data start
extern unsigned long __data_size__;
extern unsigned long __data_end__;
extern unsigned long __bss_start__;
extern unsigned long __bss_end__;
extern unsigned long __bss_size__;
extern unsigned long __heap_start__;
extern unsigned long __heap_size__;
extern unsigned long __heap_end__;
#endif

#ifdef __ICCARM__
extern void __iar_init_core( void );
extern void __iar_init_vfp( void );
extern void __iar_data_init3(void);
extern void _call_main(void);
#endif

//extern void _start(void);	// Not called, see the end of ResetEntry
extern void _rtos_start(void);
extern int main (void);
extern void __libc_init_array(void);
#if !defined(__ARMCC_VERSION) && !defined(__ICCARM__)
// Defined only in a build with semihosting (rdimon)
extern void initialise_monitor_handles(void) __attribute__((weak));
#endif
extern void SystemInit(void);
extern void SystemCoreClockUpdate(void);
extern uint32_t SystemCoreClock;

extern	void (* const __Vectors[])(void);

// Just to make the linker to keep the __Vectors
__attribute__ ((used)) static uint32_t s_StackPtr = (uint32_t)__Vectors;

// usDelay loops per us, 16 fraction bits: 1 loop per us until the port sets it
uint32_t SystemMicroSecLoopCnt = 65536UL;

/**
 * @brief	Get RAM start address
 *
 * @return	Pointer to start of RAM
 */
void *SystemRamStart(void)
{
	return &__data_start__;
}

/**
 *	This is entry point after reset
 */
#if defined ( __ARMCC_VERSION )
__attribute__ ((section (".AppStart")))
void Reset_Handler (void)
{
	/*
	 * Clear the ".bss" segment.
	 */
	memset(Image$$ER_ZI$$Base, 0, (size_t)&Image$$ER_ZI$$Length);
#else
__attribute__ ((section (".AppStart")))
void ResetEntry (void)
{
#ifdef __ICCARM__
  __iar_init_core();
  __iar_init_vfp();
  __iar_data_init3();
#else
  	/*
	 * Copy the initialized data of the ".data" segment
	 * from the flash to ram.
	 */

	if (&__data_start__ != &__data_loc__)
	{
		size_t dsize = (size_t)&__data_size__;	// this is a workaround for m0+ compiler in debug build
		memcpy((void *)&__data_start__, (void *)&__data_loc__, dsize);
	}

	/*
	 * Clear the ".bss" segment.
	 */
	size_t sz = (uint32_t)&__bss_size__; // this is a workaround for m0+ compiler in debug build
	memset((void *)&__bss_start__, 0, sz);
#endif
#endif

	/*
	 * Core clock initialization using CMSIS
	 */
	SystemInit();

	/*
	 * Now memory has been initialized
	 * Update core clock data
	 */
	SystemCoreClockUpdate();

	/*
	 * We are ready to enter main application
	 */
#ifndef __CMSIS_RTOS
	// Bare bone app
#if defined ( __ARMCC_VERSION )
	main();
#else
#ifdef __ICCARM__
	   //__iar_program_start();
	   _call_main();
#else
	// Do not call the C library start code (_start, _mainCRTStartup in
	// newlib) here:
	//
	//	_start();
	//
	// It clears .bss a second time before it runs the C++ static
	// constructors and main. .data and .bss are already initialized above
	// and SystemInit has since stored the clock rates and startup state in
	// .bss variables: _start would set them back to 0 and the clock
	// functions would then return 0 Hz. Do here what _start does after its
	// .bss clear: open the semihosting handles of a semihosting build
	// (rdimon), run the C++ static constructors, then call main.
	if (initialise_monitor_handles)
	{
		initialise_monitor_handles();
	}
	__libc_init_array();
	main();
#endif
#endif
#else
	// RTX based app
	_rtos_start();
#endif

	/*
	 * Embedded system don't return to OS.  main() should not normally
	 * returns.  In case it does, just loop here.
	 */
	__asm("BKPT #0");
	while(1);

}

#if !defined(__ARMCC_VERSION) && !defined(__ICCARM__)
// fixed gcc 14 linker warning with libnano

__attribute__((weak)) void _exit(int Status)
{
	__asm("BKPT #0");
	while(1);
}

// Firmware does not return to an operating system: when main returns, the
// only thing left to do is to stop in _exit. The C library versions of the
// functions below keep a table of exit handlers and bring in the stdio file
// table and the code that walks both, in every image, for an exit that
// never runs them. These replace them. Nothing is registered and nothing is
// run at exit, which includes the destructors of static objects.
// They are weak so that an application that does need exit handling can
// provide its own.
__attribute__((weak)) void exit(int Status)
{
	_exit(Status);
	while(1);
}

__attribute__((weak)) int atexit(void (*pFunc)(void))
{
	(void)pFunc;

	return 0;
}

// Registration of the destructor of a static C++ object
__attribute__((weak)) int __cxa_atexit(void (*pFunc)(void *), void *pArg, void *pDso)
{
	(void)pFunc;
	(void)pArg;
	(void)pDso;

	return 0;
}

// Same, the ARM EABI entry the compiler calls
__attribute__((weak)) int __aeabi_atexit(void *pArg, void (*pFunc)(void *), void *pDso)
{
	(void)pArg;
	(void)pFunc;
	(void)pDso;

	return 0;
}

__attribute__((weak)) caddr_t _sbrk(int incr)
{
	static uint32_t top = (uint32_t)&__heap_start__;
	uint32_t heap = top;

	top += incr;

	if (top > (uint32_t)&__heap_end__)
	{
		top = heap;
		errno = ENOMEM;

		return (caddr_t)-1; // error - no more memory
	}

	return (caddr_t) heap;
}

__attribute__ ((weak)) int _open(const char * const pPathName, int Flags, int Mode)
{
	return -1;
}

__attribute__ ((weak)) int _close(int Fd)
{
	return -1;
}

__attribute__ ((weak)) int _lseek(int Fd, int Offset)
{
	return -1;
}


__attribute__ ((weak)) int _read (int Fd, char *pBuff, size_t Len)
{
	return -1;
}

__attribute__ ((weak)) int _write (int Fd, char *pBuff, size_t Len)
{
	return -1;
}

__attribute__ ((weak)) int _fstat(int file, struct stat *st)
{
	st->st_mode = S_IFCHR;

	return 0;
}

__attribute__ ((weak)) int _isatty(int file)
{
	return 1;
}

__attribute__ ((weak)) void _kill(int pid, int sig)
{
	return;
}

__attribute__ ((weak)) int _getpid(void)
{
	return -1;
}

#endif
