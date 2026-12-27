#include "motor_song.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* Host adapter: decode the compact variable-length score into the firmware ABI,
 * then call the production validation and pulse-building functions. */
int main(int argc, char **argv)
{
  if (argc != 4) { fprintf(stderr, "usage: song_trace.exe score.bin axis level\n"); return 2; }
  char *end = NULL;
  unsigned long axis = strtoul(argv[2], &end, 10);
  if (!end || *end || (axis != 1 && axis != 2 && axis != 4)) return 2;
  unsigned long level = strtoul(argv[3], &end, 10);
  if (!end || *end || level < 1 || level > 2) return 2;
  FILE *f = fopen(argv[1], "rb");
  if (!f) { perror("score"); return 2; }
  uint32_t header[4];
  if (fread(header, sizeof(uint32_t), 4, f) != 4 || header[1] == 0 || header[1] > SONG_CAPACITY) {
    fprintf(stderr, "invalid score header\n"); fclose(f); return 2;
  }
  MotorSong song = {0};
  song.magic = header[0]; song.count = header[1]; song.end_tick = header[2]; song.crc = header[3];
  if (fread(song.notes, sizeof(SongNote), song.count, f) != song.count || fgetc(f) != EOF) {
    fprintf(stderr, "invalid score length\n"); fclose(f); return 2;
  }
  fclose(f);
  if (!MotorSong_Valid(&song)) { fprintf(stderr, "score validation failed\n"); return 2; }
  puts("time_us,mask,duration_us,note_index,window_index");
  unsigned window_index = 0;
  for (unsigned i = 0; i < song.count; ++i) {
    SongNote *n = &song.notes[i];
    unsigned parts = MotorSong_Parts(n);
    for (unsigned part = 0; part < parts; ++part) {
      SongWindow w;
      if (!MotorSong_Build(n, part, (unsigned)axis, (unsigned)level, &w)) {
        fprintf(stderr, "pulse build failed at note %u part %u\n", i, part); return 3;
      }
      for (unsigned j = 0; j < w.count; ++j)
        printf("%llu,%u,2.5,%u,%u\n",
          (unsigned long long)w.start_ms * 1000ULL + w.at_us[j], w.mask[j], i, window_index);
      ++window_index;
    }
  }
  return ferror(stdout) ? 4 : 0;
}
