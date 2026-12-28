#ifndef MOTION_CPU_BENCH_H
#define MOTION_CPU_BENCH_H

#include <stdbool.h>
#include <stdint.h>

/* Serialized bench calls only. All input frames are synthetic and every
 * RuntimeOutput is discarded; this harness has no actuator/endpoint reference. */
enum {
  MOTION_CPU_BENCH_MAGIC = 0x3142434DU,
  MOTION_CPU_BENCH_VERSION = 2U, /* reserved[2]&1: IRQ timing fields unmeasured. */
  MOTION_CPU_BENCH_CASES = 6U,
  MOTION_CPU_BENCH_FRAMES = 2400U, /* 120 ms: score + startup + settling tail. */
  MOTION_CPU_BENCH_MAX_FRAMES = 6000U
};

typedef enum {
  MOTION_CPU_IDLE_SENSOR = 0,
  MOTION_CPU_CURRENT_SENSOR = 1,
  MOTION_CPU_PROBE_SENSOR = 2,
  MOTION_CPU_ALIGN_QUALIFIED_SYNTHETIC = 3,
  MOTION_CPU_ROTATE_QUALIFIED_SYNTHETIC = 4,
  MOTION_CPU_MUSIC_FOUR_VOICE_SYNTHETIC = 5
} MotionCpuBenchCase;

typedef struct {
  uint32_t case_id;
  uint32_t min_cycles, max_cycles, first_cycles, outer_frame_max;
  uint32_t startup_cycles, mailbox_cycles, active_cycles, music_cycles;
  uint32_t peak_frame, fault, frames;
} MotionCpuBenchRow;

/* Stable 32-bit SWD snapshot; total size stays below 512 bytes. */
typedef struct {
  uint32_t magic, version, status, case_count, completed_cases, reserved[3];
  MotionCpuBenchRow rows[MOTION_CPU_BENCH_CASES];
} MotionCpuBenchReport;

typedef enum {
  MOTION_CPU_BENCH_IDLE = 0,
  MOTION_CPU_BENCH_RUNNING = 1,
  MOTION_CPU_BENCH_DONE = 2,
  MOTION_CPU_BENCH_FAULT = 3
} MotionCpuBenchStatus;

extern volatile MotionCpuBenchReport motion_cpu_bench_report;

/* Call after GPIO/TIM1 initialization while the driver remains inhibited. */
bool MotionCpuBench_Init(void);
/* Starts one case without looping. Synthetic qualified flags are used only
 * in cases 3..5 to exercise their software paths; they are not board facts. */
bool MotionCpuBench_BeginCase(MotionCpuBenchCase case_id);
/* Executes one synthetic 50 us-labeled frame. Returns true
 * while the case is running, false once complete or faulted. */
bool MotionCpuBench_StepFrame(void);
/* Convenience wrapper: one bounded case, suitable for a main-loop poll. */
bool MotionCpuBench_RunOneCase(MotionCpuBenchCase case_id);
/* Explicitly restore original DWT/trace state after a multi-stage run. */
void MotionCpuBench_Finish(void);
void MotionCpuBench_ServiceMain(void);
/* ADC wrapper owns equivalent before/after physical guards while true. */
void MotionCpuBench_SetExternalGuard(bool enabled);

#endif
