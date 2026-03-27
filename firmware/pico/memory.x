MEMORY {
     /* RP2350 (Pico 2) 拥有 4MB Flash 和 520KB RAM */
     FLASH : ORIGIN = 0x10000000, LENGTH = 4096K
     RAM   : ORIGIN = 0x20000000, LENGTH = 520K
// Hidden Lines

 /* 强制保留引导块定义 */
 EXTERN(RP2350_IMAGE_DEF);

 /* 正常链接所需符号 */
 EXTERN(__vectors);
 EXTERN(PICOTOOL_HEADER);

 __stack_size__ = 0x4000;