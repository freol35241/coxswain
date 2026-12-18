/* NUCLEO-H753ZI. FLASH is bank 1 only: bank 2 stays free for the Phase 8
   manifest A/B banks (D-013). RAM is DTCM: zero-wait, never cached, so the
   probe's RTT reads need no cache maintenance and tick timings do not
   depend on cache state. AXI SRAM (512K) is there when DTCM runs out. */
MEMORY
{
  FLASH : ORIGIN = 0x08000000, LENGTH = 1024K
  RAM   : ORIGIN = 0x20000000, LENGTH = 128K
}
