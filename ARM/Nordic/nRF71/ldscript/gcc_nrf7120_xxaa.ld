/* Linker script to configure memory regions. */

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

MEMORY
{
  FLASH (rx) : ORIGIN = 0x00000000, LENGTH = 0x2BD000 /* Inside MRAM */
  NVM0 (rw) : ORIGIN = 0x2BD000, LENGTH = 0x3000
  RAM (rwx) : ORIGIN = 0x20000000, LENGTH = 0x80000
  RAM1 (rwx) : ORIGIN = 0x20080000, LENGTH = 0x40000
  RAM2 (rwx) : ORIGIN = 0x200C0000, LENGTH = 0x20000
  RAM3 (rwx) : ORIGIN = 0x200E0000, LENGTH = 0x1E000
}


SECTIONS
{
	nvm0 (NOLOAD) :
	{
		__start_nvm0 = .;
		KEEP(*(nvm0))
		. = ORIGIN(NVM0) + LENGTH(NVM0);
		__stop_nvm0 = .;
	} > NVM0

	/* Wi-Fi core mailboxes, RF data and packet buffers. Empty without Wi-Fi. */
	.wifi (NOLOAD) :
	{
		*(.wifi)
		. = ALIGN(0x10000);
	} > RAM2
	ASSERT(SIZEOF(.wifi) <= 0x10000, "Wi-Fi buffers exceed the shared RAM2 region")
}

INCLUDE "gcc_arm_flash.ld"
