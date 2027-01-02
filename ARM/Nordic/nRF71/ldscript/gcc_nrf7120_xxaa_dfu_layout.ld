/* nRF7120 and nRF7120E application core MRAM.
 * The last 12 KiB remain available for NVM0. Slot 1 holds the payload,
 * image header, TLVs and two 16-byte state words. Reserve the top 16 bytes
 * of RAM0 for the recovery request across a reset.
 */

__dfu_flag			= 0x2007FFF0;
__dfu_boot_start	= 0x00000000;
__dfu_boot_end		= 0x00010000;
__dfu_rec_start		= 0x00010000;
__dfu_rec_end		= 0x00011000;
__dfu_slot0_start	= 0x00011000;
__dfu_slot0_end		= 0x00166000;
__dfu_slot1_start	= 0x00166000;
__dfu_slot1_end		= 0x002BD000;
__dfu_nvm0_start	= 0x002BD000;
__dfu_nvm_size		= 0x00003000;
__dfu_state_unit	= 16;
