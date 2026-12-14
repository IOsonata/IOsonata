/* ESP32-C6 direct boot maps flash offset zero at 0x42000000.
 * Keep the last four sectors of the first 2 MiB out of the load image. */
__start_nvm0 = 0x421FC000;
__stop_nvm0 = 0x42200000;
