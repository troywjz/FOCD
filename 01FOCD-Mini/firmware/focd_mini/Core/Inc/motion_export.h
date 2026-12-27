#ifndef MOTION_EXPORT_H
#define MOTION_EXPORT_H
/* These SRAM symbols are part of the SWD host ABI, including under LTO. */
#if defined(__GNUC__)
#define MOTION_SWDEXPORT __attribute__((used,externally_visible))
#else
#define MOTION_SWDEXPORT
#endif
#if defined(FOCD_MOTION_RAM) && (defined(__arm__) || defined(__thumb__))
/* The existing linker/startup copies .RamFunc as part of initialized .data. */
#define MOTION_FASTCODE __attribute__((section(".RamFunc"),noinline))
/* Keep larger mode branches out of the SRAM fast loop under release LTO. */
#define MOTION_OUTLINE __attribute__((noinline))
#else
#define MOTION_FASTCODE
#define MOTION_OUTLINE
#endif
#endif
