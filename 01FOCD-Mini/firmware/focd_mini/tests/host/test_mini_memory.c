#undef NDEBUG
#include "mini_memory.h"
#include <assert.h>
int main(void)
{
  unsigned char buffer[80];
  for(unsigned offset=1;offset<=4;offset++)for(unsigned n=0;n<64;n++)
  {
    for(unsigned i=0;i<80;i++)buffer[i]=0xa5;
    MiniMemory_Clear(buffer+offset,n);
    for(unsigned i=0;i<80;i++)assert(buffer[i]==(i>=offset && i<offset+n?0:0xa5));
  }
  return 0;
}
