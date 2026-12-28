#ifndef MINI_MEMORY_H
#define MINI_MEMORY_H
#include <stddef.h>
#include <stdint.h>
/* Bounded RAM clears in the control ISR. Nano-libc's byte loop exceeded
 * the measured frame budget; volatile word stores prevent re-lowering. */
static inline void MiniMemory_Clear(void *memory,size_t size)
{
  volatile unsigned char *bytes=(volatile unsigned char *)memory;
  while(size && ((uintptr_t)bytes&3U)){*bytes++=0;--size;}
#if defined(__GNUC__)
  typedef uint32_t AliasWord __attribute__((may_alias));
  volatile AliasWord *words=(volatile AliasWord *)bytes;
  while(size>=16U){words[0]=0;words[1]=0;words[2]=0;words[3]=0;words+=4;size-=16U;}
  while(size>=4U){*words++=0;size-=4U;}
  bytes=(volatile unsigned char *)words;
#endif
  while(size--)*bytes++=0;
}
#endif
