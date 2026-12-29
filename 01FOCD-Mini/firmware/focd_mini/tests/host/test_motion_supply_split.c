/* Exercise the production board supply contract with the shipped 10 kHz
 * interleaved configuration as well as the ordinary board-test target. */
#define main legacy_board_test_main
#include "test_motion_board.c"
#undef main
int main(void)
{
  test_supply_latch_and_no_battery();
  return 0;
}
