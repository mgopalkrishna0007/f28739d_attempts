/*
 * Linker command file for the PLL-RC SAPF project, CPU1, program in RAM
 * (loaded by the debugger, like the GCI project).
 * Based on TI's 2837xD_RAM_lnk_cpu1.cmd; GS RAM is joined into two large
 * blocks: GS0-3 for the simulation state, GS4-15 for the CCS graph buffers
 * (the last 8 words of GS15 stay free, TI errata "prefetching beyond valid
 * memory").
 */
MEMORY
{
PAGE 0 :    /* program */
   BEGIN        : origin = 0x000000, length = 0x000002   /* boot to SARAM entry */
   RAMM0        : origin = 0x000123, length = 0x0002DD
   RAMLS0_4     : origin = 0x008000, length = 0x002800   /* LS0..LS4 */
   RAMD0        : origin = 0x00B000, length = 0x000800
   RESET        : origin = 0x3FFFC0, length = 0x000002

PAGE 1 :    /* data */
   BOOT_RSVD    : origin = 0x000002, length = 0x000121   /* boot ROM stack */
   RAMM1        : origin = 0x000400, length = 0x0003F8
   RAMLS5       : origin = 0x00A800, length = 0x000800
   RAMD1        : origin = 0x00B800, length = 0x000800
   RAMGS0_3     : origin = 0x00C000, length = 0x004000   /* SapfState + trend FIFO (~10k words) */
   RAMGS4_15    : origin = 0x010000, length = 0x00BFF8   /* CCS graph buffers (40k words)       */
   CPU2TOCPU1RAM: origin = 0x03F800, length = 0x000400
   CPU1TOCPU2RAM: origin = 0x03FC00, length = 0x000400
}

SECTIONS
{
   codestart        : > BEGIN,      PAGE = 0
   .text            : >> RAMLS0_4 | RAMD0, PAGE = 0
   .cinit           : > RAMM0,      PAGE = 0
   .switch          : > RAMM0,      PAGE = 0
   .reset           : > RESET,      PAGE = 0, TYPE = DSECT
   .stack           : > RAMM1,      PAGE = 1

#if defined(__TI_EABI__)
   .bss             : > RAMLS5,     PAGE = 1
   .bss:output      : > RAMLS5,     PAGE = 1
   .init_array      : > RAMM0,      PAGE = 0
   .const           : > RAMD1,      PAGE = 1
   .data            : > RAMLS5,     PAGE = 1
   .sysmem          : > RAMLS5,     PAGE = 1
#else
   .pinit           : > RAMM0,      PAGE = 0
   .ebss            : > RAMLS5,     PAGE = 1
   .econst          : > RAMD1,      PAGE = 1
   .esysmem         : > RAMLS5,     PAGE = 1
#endif

   sapf_state       : > RAMGS0_3,   PAGE = 1
   sapf_logs        : > RAMGS4_15,  PAGE = 1     /* 12 x 1000 + 4 x 2000 floats */

#ifdef __TI_COMPILER_VERSION__
   #if __TI_COMPILER_VERSION__ >= 15009000
    .TI.ramfunc     : {} > RAMM0,   PAGE = 0
   #else
    ramfuncs        : > RAMM0,      PAGE = 0
   #endif
#endif
}
