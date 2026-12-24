OUTPUT_ARCH( "riscv" )

SEARCH_DIR(.)
SEARCH_DIR("../../../ldscript")
SEARCH_DIR("../../../../ldscript")
SEARCH_DIR("../../../../../ldscript")
SEARCH_DIR("../../../../../../ldscript")
SEARCH_DIR("../../../../../../../ldscript")
SEARCH_DIR("../../../../../../../../ldscript")
SEARCH_DIR("../../IOsonata/RISCV/ldscript")
SEARCH_DIR("../../../IOsonata/RISCV/ldscript")
SEARCH_DIR("../../../../IOsonata/RISCV/ldscript")
SEARCH_DIR("../../../../../IOsonata/RISCV/ldscript")
SEARCH_DIR("../../../../../../IOsonata/RISCV/ldscript")
SEARCH_DIR("../../../../../../../IOsonata/RISCV/ldscript")
GROUP( -lstdc++ -lgcc -lc)

/* Direct Boot, flash offset zero. Reserve upper SRAM used by ROM.
 * Memory limits checked against ESP-IDF v5.5.1 esp32c5 memory.ld.in.
 * 32 KiB IRAM: the Bluetooth controller and PHY archives place up to
 * 34.9 KB of code here (.iram1 of libble_app.a and libphy.a); an image
 * takes only the functions it calls. RAM keeps its end at 0x4084C000.
 */
MEMORY
{
	IRAM (RWX) : ORIGIN = 0x40800000, LENGTH = 0x8000
	RAM (RW) : ORIGIN = 0x40808000, LENGTH = 0x44000
	FLASH (RX) : ORIGIN = 0x42000000, LENGTH = 0x200000
}
PROVIDE(Esp32RomClockUpdate = 0x40000044);
RESET_VECTOR = 0x42000008;
__global_pointer$ = ORIGIN(RAM) + 0x800;
SECTIONS
{
	.dboot_hdr ORIGIN(FLASH) :
	{
		LONG(0xaedb041d);
		LONG(0xaedb041d);
	} > FLASH
}
INCLUDE "gcc_riscv_flash.ld"
