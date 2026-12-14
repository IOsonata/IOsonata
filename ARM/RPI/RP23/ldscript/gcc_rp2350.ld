/* Raspberry Pi Pico 2: secure Arm image, vectors at flash origin. */
MEMORY
{
	FLASH (rx) : ORIGIN = 0x10000000, LENGTH = 4M - 8K
	NVM1 (rw) : ORIGIN = 0x103FE000, LENGTH = 8K
	RAM (rwx) : ORIGIN = 0x20000000, LENGTH = 520K
}
__rp_flash_end = 0x10000000 + 4M;
EXTERN(__Vectors RpImageDef)
SECTIONS
{
	nvm1 (NOLOAD) :
	{
		__start_nvm1 = .;
		KEEP(*(nvm1))
		. = ORIGIN(NVM1) + LENGTH(NVM1);
		__stop_nvm1 = .;
	} > NVM1
}
INCLUDE gcc_arm_flash.ld
ASSERT(RpImageDef < ORIGIN(FLASH) + 4096, "image definition outside boot ROM search window")
