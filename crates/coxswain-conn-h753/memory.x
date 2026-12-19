/* NUCLEO-H753ZI. FLASH is bank 1 only: bank 2 stays free for the Phase 8
   manifest A/B banks (D-013). RAM is DTCM: zero-wait, never cached, so the
   probe's RTT reads need no cache maintenance and tick timings do not
   depend on cache state. AXI SRAM (512K, 0x24000000) is outside every
   region here, so the linker places nothing in it: the net module claims
   its start for the Ethernet DMA, which cannot address DTCM. */
MEMORY
{
  FLASH : ORIGIN = 0x08000000, LENGTH = 1024K
  RAM   : ORIGIN = 0x20000000, LENGTH = 128K
}
