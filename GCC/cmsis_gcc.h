/* Target GCC adapter for the CMSIS subset used by this firmware.
 * ARM instructions are real; this is separate from Tests/support.
 */
#ifndef C30D_GCC_CMSIS_H
#define C30D_GCC_CMSIS_H
#if !defined(__arm__) && !defined(__thumb__)
#error This adapter is for ARM target builds only
#endif
#define __ASM __asm
#define __INLINE inline
#define __STATIC_INLINE static inline
#define __PACKED __attribute__((packed))
#define __ALIGNED(x) __attribute__((aligned(x)))
__STATIC_INLINE void __NOP(void) { __asm volatile ("nop"); }
__STATIC_INLINE void __DSB(void) { __asm volatile ("dsb 0xf" ::: "memory"); }
__STATIC_INLINE void __ISB(void) { __asm volatile ("isb 0xf" ::: "memory"); }
#endif
