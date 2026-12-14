OUTPUT_ARCH(riscv)
MEMORY
{
	FLASH (rx)  : ORIGIN = 0x10000000, LENGTH = 2M
	RAM   (rwx) : ORIGIN = 0x20000000, LENGTH = 520K
}
REGION_ALIAS("IRAM", RAM)
RESET_VECTOR = ORIGIN(FLASH);
__global_pointer$ = ORIGIN(RAM) + 0x800;
__rp_flash_end = 0x10000000 + 2M;
EXTERN(ResetEntry RpImageDef)
SEARCH_DIR("../../../../../../../ldscript")
INCLUDE gcc_riscv_flash.ld
ASSERT(RpImageDef < ORIGIN(FLASH) + 4096, "image definition outside boot ROM search window")
