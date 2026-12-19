/* NUCLEO-H753ZI. FLASH is bank 1 only: bank 2 stays free for the Phase 8
   manifest A/B banks (D-013).

   The stack has DTCM (128K) to itself: zero-wait, never cached, and the
   manifest decode at boot alone needs ~85K of it. Statics (.data, .bss)
   live in AXI SRAM (512K), which every DMA master can reach (the Ethernet
   DMA cannot address DTCM). The D-cache stays off, so neither needs cache
   maintenance, and the probe reads RTT from AXI SRAM directly.

   Overflow guard: the stack grows down from the top of DTCM; past its
   bottom (0x20000000) the addresses are reserved on the H7, so an overflow
   faults on its first write instead of corrupting statics, the guarantee
   flip-link gave when they shared DTCM. */
MEMORY
{
  FLASH : ORIGIN = 0x08000000, LENGTH = 1024K
  RAM   : ORIGIN = 0x24000000, LENGTH = 512K
  DTCM  : ORIGIN = 0x20000000, LENGTH = 128K
}

_stack_start = ORIGIN(DTCM) + LENGTH(DTCM);
_stack_end = ORIGIN(DTCM);
