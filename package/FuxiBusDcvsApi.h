/* SPDX-License-Identifier: GPL-2.0-only */
/* The calls between the L3, LLCC and DDR clocks (FuxiBusDcvs.cpp), the CPU frequency governor (CpuFreqProbe.cpp) and the sysctl. */
#ifndef FUXI_BUS_DCVS_API_H
#define FUXI_BUS_DCVS_API_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
/* Hints that raise the clocks (FuxiBusDcvs.h fuxi_bus_hints). */
enum { FUXI_HINT_SCROLL = 1, FUXI_HINT_DRAG = 2, FUXI_HINT_LAUNCH = 4 };
enum { FUXI_DDR_HOT_KHZ = 2092800 };        /* kalama-thermal.dtsi ddr_cdev state 5 */

void fuxi_bus_dcvs_start(void);
/* The system goes to sleep, or is awake again. May sleep. */
void fuxi_bus_dcvs_sleep(bool asleep);
/* Once per governor window: whether the display is off, the running hints (FUXI_HINT_*), the clocks held at their highest for a measurement
 * (1 L3, 2 LLCC and DDR), and whether the DDR is above its trip temperature. */
void fuxi_bus_dcvs_poll(bool display_off, uint32_t hints, uint32_t boost, bool ddr_hot);
struct fuxi_bus_votes { uint32_t ready, ddr_khz, llcc_khz, sends, fails; };
void fuxi_bus_dcvs_votes(struct fuxi_bus_votes *out);
size_t fuxi_bus_dcvs_text(char *out, size_t capacity);

/* CpuFreqProbe.cpp: sets the L3 to the lowest level at or above khz. False until the L3's table was read. One caller at a time. */
bool fuxi_cpufreq_l3_commit(uint32_t khz);
#ifdef __cplusplus
}
#endif
#endif
