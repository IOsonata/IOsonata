/* nRF7120 and nRF7120E BLE application in slot 0. */

SEARCH_DIR(.)
SEARCH_DIR("../../../../ldscript")
SEARCH_DIR("../../../../../ldscript")
SEARCH_DIR("../../../../../../ldscript")
SEARCH_DIR("../../../../../../../ldscript")
SEARCH_DIR("../../IOsonata/ARM/ldscript")
SEARCH_DIR("../../../IOsonata/ARM/ldscript")
SEARCH_DIR("../../../../IOsonata/ARM/ldscript")
SEARCH_DIR("../../../../../IOsonata/ARM/ldscript")
SEARCH_DIR("../../../../../../IOsonata/ARM/ldscript")
GROUP(-lgcc -lc)

INCLUDE "gcc_nrf7120_xxaa_dfu_layout.ld"

MEMORY
{
	FLASH (rx) : ORIGIN = __dfu_slot0_start, LENGTH = __dfu_slot0_end - __dfu_slot0_start
	NVM0 (rw) : ORIGIN = __dfu_nvm0_start, LENGTH = __dfu_nvm_size
	RAM (rwx) : ORIGIN = 0x20000000, LENGTH = __dfu_flag - 0x20000000
	RAM1 (rwx) : ORIGIN = 0x20080000, LENGTH = 0x40000
	RAM2 (rwx) : ORIGIN = 0x200C0000, LENGTH = 0x20000
	RAM3 (rwx) : ORIGIN = 0x200E0000, LENGTH = 0x1E000
}

/* NvmMcuIntrf may write the incoming image only in slot 1. */
__start_nvm1 = __dfu_slot1_start;
__stop_nvm1 = __dfu_slot1_end;

SECTIONS
{
	nvm0 (NOLOAD) :
	{
		__start_nvm0 = .;
		KEEP(*(nvm0))
		. = ORIGIN(NVM0) + LENGTH(NVM0);
		__stop_nvm0 = .;
	} > NVM0
}

INCLUDE "gcc_arm_flash.ld"
