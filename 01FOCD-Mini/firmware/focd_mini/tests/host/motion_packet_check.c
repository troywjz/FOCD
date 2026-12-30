/* Native offline decoder for cross-language packet compatibility. */
#include <stdio.h>
#include "motion_mailbox.h"
int main(int argc,char **argv)
{
  if(argc!=2)return 2;
  FILE *f=fopen(argv[1],"rb");if(!f)return 2;
  MotionUpload p;
  int valid=fread(&p,1,sizeof(p),f)==sizeof(p) && fgetc(f)==EOF;
  fclose(f);
  if(!valid || p.commit || !p.session || p.mode<MOT_CURRENT || p.mode>MOT_HAPTIC ||
      (p.mode==MOT_HAPTIC && p.target!=0) ||
      p.check!=MotionMailbox_Check(&p))return 1;
  printf("%lu %lu %lu %ld %lu\n",(unsigned long)p.session,(unsigned long)p.seq,
         (unsigned long)p.mode,(long)p.target,(unsigned long)p.duration_ms);
  return 0;
}
