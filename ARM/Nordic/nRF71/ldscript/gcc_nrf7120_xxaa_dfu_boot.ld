/* nRF7120 and nRF7120E stage 0 boot at the reset vector. */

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
	FLASH (rx) : ORIGIN = __dfu_boot_start, LENGTH = __dfu_boot_end - __dfu_boot_start
	RAM (rwx) : ORIGIN = 0x20000000, LENGTH = __dfu_flag - 0x20000000
}

/* The boot can update the image record, slot 0 and the slot 1 trailer.
 * The boot itself and the application's NVM0 are outside this range.
 */
__start_nvm1 = __dfu_rec_start;
__stop_nvm1 = __dfu_slot1_end;

INCLUDE "gcc_arm_flash.ld"
