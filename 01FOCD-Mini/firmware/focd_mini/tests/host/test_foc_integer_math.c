#undef NDEBUG
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "../../Core/Src/mini_foc.c"

static void check_norm(uint64_t x)
{
  uint64_t r=(uint64_t)sqrt((double)x);
  while(r*r>x)--r;
  while((r+1U)*(r+1U)<=x)++r;
  assert(norm_ceil(x)==(int32_t)(r+(r*r!=x)));
}
int main(void)
{
  const unsigned shifts[]={1,12,15};
  for(unsigned k=0;k<3;k++)
    for(int32_t n=-1000000;n<=1000000;n++)
      assert(rounded(n,1<<shifts[k])==rounded_shift(n,shifts[k]));
  for(uint64_t x=0;x<=524289;x++)check_norm(x);
  for(uint64_t r=1;r<524288;r+=13)
  {check_norm(r*r-1);check_norm(r*r);check_norm(r*r+1);}
  uint64_t state=1;
  for(unsigned n=0;n<100000;n++)
  {state=state*6364136223846793005ULL+1;check_norm(state&((1ULL<<38)-1));}
  check_norm(UINT32_MAX);check_norm((uint64_t)UINT32_MAX+1);
  puts("PASS: signed rounding equivalence and exact ceiling norm boundaries");
}
