/* STM32F072CB: 128 KB flash and 16 KB RAM.
   The last 16 KB of the flash hold the height and the settings, see logic/src/memory.rs.
   Loading new firmware leaves them alone, since only the pages that the program needs are erased. */
MEMORY
{
  FLASH : ORIGIN = 0x08000000, LENGTH = 112K
  RAM   : ORIGIN = 0x20000000, LENGTH = 16K
}
