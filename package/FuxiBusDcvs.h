/* SPDX-License-Identifier: GPL-2.0-only */
/* The clocks of L3, LLCC and DDR, decided as the stock kernel of the Xiaomi 13 (fuxi, SM8550 v2) does: a port of its two monitors and of
 * the layer that combines their votes, as integer code without kernel dependencies. FuxiBusDcvs.cpp has the hardware side.
 *   memlat  drivers/soc/qcom/dcvs/memlat.c: a CPU that misses its caches often asks for the memory clocks that go with its frequency
 *   bwmon   drivers/soc/qcom/dcvs/bwmon.c: hardware byte counters at the LLCC and at the DDR ask for the measured bandwidth
 *   dcvs    drivers/soc/qcom/dcvs/dcvs.c: the votes of all sources for one clock
 * Sources:
 *   [src] MiCode Xiaomi_Kernel_OpenSource, branch fuxi-t-oss. bwmon.c is the version of branch sheng-u-oss (Xiaomi Pad 6S Pro, same SoC), the
 *         one that reads qcom,second-vote; the device tree of fuxi's OS2.0.203.0.VMCCNXM has that property.
 *   [dt]  the kalama-v2 device tree in vendor_boot.img of OS2.0.203.0.VMCCNXM
 *   [boot] vendor/bin/init.kernel.post_boot-kalama.sh, [perf] vendor/etc/perf/perfboostsconfig.xml (Target kalama), same version. */
#ifndef FUXI_BUS_DCVS_H
#define FUXI_BUS_DCVS_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "FuxiBusDcvsApi.h"

#ifndef FUXI_DCVS_RO_CONST
#ifdef __APPLE__
#define FUXI_DCVS_RO_CONST __attribute__((section("__DATA_CONST,__const")))
#else
#define FUXI_DCVS_RO_CONST
#endif
#endif
/* Register access of the bandwidth monitors. */
#ifndef FUXI_BWMON_READ
#define FUXI_BWMON_READ(address) (*(volatile uint32_t *)(address))
#define FUXI_BWMON_WRITE(value, address) ((void)(*(volatile uint32_t *)(address) = (value)))
#define FUXI_BWMON_BARRIER() __asm__ volatile("dsb sy" ::: "memory")
#endif

/* ---- dcvs.c ---- */

/* dcvs.h enum dcvs_hw_type */
enum { FUXI_DCVS_DDR, FUXI_DCVS_LLCC, FUXI_DCVS_L3, FUXI_DCVS_DDRQOS, FUXI_DCVS_HWS };
enum { FUXI_DCVS_ALL = 0xf };
/* Who votes on the slow path: memlat for L3 and DDRQOS, the LLCC monitor for LLCC and L3, the DDR monitor for DDR. */
enum { FUXI_VOTER_MEMLAT, FUXI_VOTER_BWMON_LLCC, FUXI_VOTER_BWMON_DDR, FUXI_VOTERS };

/* [dt] ddr-freq-table, llcc-freq-table, ddrqos-freq-table; qcom,bus-width of the qcom,dcvs-hw nodes. The L3's table is in the hardware. */
static const uint32_t fuxi_ddr_table[] FUXI_DCVS_RO_CONST = { 547000, 768000, 1555000, 1708000, 2092000, 2736000, 3187000, 3686000, 4224000 };
static const uint32_t fuxi_llcc_table[] FUXI_DCVS_RO_CONST = { 300000, 466000, 600000, 806000, 933000, 1066000 };
static const uint32_t fuxi_qos_table[] FUXI_DCVS_RO_CONST = { 0, 1 };
enum { FUXI_DDR_WIDTH = 4, FUXI_LLCC_WIDTH = 16 };
enum { FUXI_DDR_MIN_KHZ = 547000, FUXI_DDR_MAX_KHZ = 4224000, FUXI_LLCC_MIN_KHZ = 300000, FUXI_LLCC_MAX_KHZ = 1066000 };

struct fuxi_dcvs_vote { uint32_t ib, ab; };
struct fuxi_dcvs {
    struct fuxi_dcvs_vote vote[FUXI_DCVS_HWS][FUXI_VOTERS];
    uint32_t boost[FUXI_DCVS_HWS];      /* boost_freq: a minimum of the slow path; [boot] sets it to the lowest frequency */
};

/* get_target_freq */
static inline uint32_t fuxi_dcvs_round(const uint32_t *table, unsigned count, uint32_t khz)
{
    unsigned i = 0;
    while (i + 1u < count && khz > table[i]) ++i;
    return table[i];
}
#define FUXI_DCVS_ROUND(table, khz) fuxi_dcvs_round(table, (unsigned)(sizeof(table) / sizeof((table)[0])), khz)

/* The aggregation of qcom_dcvs_sp_update: the highest ib, the sum of the ab. The L3 table is applied where the L3 is written. */
static inline struct fuxi_dcvs_vote fuxi_dcvs_slow(const struct fuxi_dcvs *d, unsigned hw)
{
    struct fuxi_dcvs_vote v = { d->boost[hw], 0 };
    for (unsigned i = 0; i < FUXI_VOTERS; ++i) {
        if (d->vote[hw][i].ib > v.ib) v.ib = d->vote[hw][i].ib;
        v.ab += d->vote[hw][i].ab;
    }
    if (hw == FUXI_DCVS_DDR) v.ib = FUXI_DCVS_ROUND(fuxi_ddr_table, v.ib);
    if (hw == FUXI_DCVS_LLCC) v.ib = FUXI_DCVS_ROUND(fuxi_llcc_table, v.ib);
    if (hw == FUXI_DCVS_DDRQOS) v.ib = FUXI_DCVS_ROUND(fuxi_qos_table, v.ib);
    return v;
}

/* ---- memlat.c ---- */

struct fuxi_memlat_row { uint32_t cpu_khz, mem_khz; };
/* [dt] qcom,cpufreq-memfreq-tbl of all monitors, one after the other */
static const struct fuxi_memlat_row fuxi_memlat_rows[] FUXI_DCVS_RO_CONST = {
    /*  0 ddr:silver */ { 1113600, 547000 }, { 1555200, 768000 }, { 2016000, 1555000 },
    /*  3 ddr:gold, ddr:prime */ { 614400, 547000 }, { 940800, 768000 }, { 1171200, 1555000 }, { 1401600, 1708000 }, { 1920000, 2736000 },
                          { 2726400, 3686000 }, { 3398400, 4224000 },
    /* 10 ddr:gold-compute */ { 2054400, 547000 }, { 3398400, 1555000 },
    /* 12 ddr:prime-latfloor */ { 2726400, 547000 }, { 3398400, 4224000 },
    /* 14 llcc:silver */ { 902400, 300000 }, { 1555200, 466000 }, { 2016000, 600000 },
    /* 17 llcc:gold */ { 614400, 300000 }, { 1171200, 466000 }, { 1401600, 600000 }, { 1920000, 806000 }, { 2726400, 933000 }, { 3398400, 1066000 },
    /* 23 llcc:gold-compute */ { 1920000, 300000 }, { 3398400, 600000 },
    /* 25 l3:silver */ { 307200, 307200 }, { 441600, 384000 }, { 556800, 499200 }, { 787200, 729600 }, { 902400, 844800 }, { 1017600, 940800 },
                       { 1113600, 1056000 }, { 1228800, 1152000 }, { 1344000, 1267200 }, { 1555200, 1478400 }, { 1900800, 1689600 }, { 2016000, 1804800 },
    /* 37 l3:gold, l3:prime */ { 499200, 307200 }, { 614400, 499200 }, { 940800, 729600 }, { 1171200, 940800 }, { 1401600, 1056000 },
                       { 1651200, 1267200 }, { 2054400, 1478400 }, { 2803200, 1689600 }, { 3398400, 1804800 },
    /* 46 l3:prime-compute */ { 2054400, 307200 }, { 3398400, 1804800 },
    /* 48 ddrqos:gold */ { 1881600, 0 }, { 2995200, 1 },
    /* 50 ddrqos:prime */ { 1401600, 0 }, { 2995200, 1 },
    /* 52 ddrqos:prime-latfloor */ { 2054400, 0 }, { 2995200, 1 },
};

/* [dt] qcom,memlat-mon nodes. ipm_ceil: [boot], else the driver's 400. A compute monitor counts its CPUs whatever they miss. The write back
 * filter (wb_pct_thres) and the stall floors are left out of the table: the device tree names no write back, access or stall events, so the
 * driver takes 0 % write backs, below the threshold of 100 %, and 100 % stalls, at the floor of 0 %. */
struct fuxi_memlat_monitor { char name[16]; uint8_t hw, cpus, first, rows, compute; uint16_t ipm_ceil; };
enum { FUXI_MEMLAT_MONITORS = 15, FUXI_MEMLAT_DDR_GOLD = 1, FUXI_MEMLAT_DDR_PRIME = 2, FUXI_MEMLAT_L3_PRIME = 10 };
static const struct fuxi_memlat_monitor fuxi_memlat_monitors[FUXI_MEMLAT_MONITORS] FUXI_DCVS_RO_CONST = {
    { "ddr:silver", FUXI_DCVS_DDR, 0x07, 0, 3, 0, 400 },
    { "ddr:gold", FUXI_DCVS_DDR, 0x78, 3, 7, 0, 400 },
    { "ddr:prime", FUXI_DCVS_DDR, 0x80, 3, 7, 0, 400 },
    { "ddr:gold-comp", FUXI_DCVS_DDR, 0xf8, 10, 2, 1, 400 },
    { "ddr:latfloor", FUXI_DCVS_DDR, 0x80, 12, 2, 0, 25000 },
    { "llcc:silver", FUXI_DCVS_LLCC, 0x07, 14, 3, 0, 400 },
    { "llcc:gold", FUXI_DCVS_LLCC, 0xf8, 17, 6, 0, 400 },
    { "llcc:gold-comp", FUXI_DCVS_LLCC, 0xf8, 23, 2, 1, 400 },
    { "l3:silver", FUXI_DCVS_L3, 0x07, 25, 12, 0, 400 },
    { "l3:gold", FUXI_DCVS_L3, 0x78, 37, 9, 0, 4000 },
    { "l3:prime", FUXI_DCVS_L3, 0x80, 37, 9, 0, 20000 },
    { "l3:prime-comp", FUXI_DCVS_L3, 0x80, 46, 2, 1, 400 },
    { "qos:gold", FUXI_DCVS_DDRQOS, 0xf8, 48, 2, 0, 50 },
    { "qos:prime", FUXI_DCVS_DDRQOS, 0x80, 50, 2, 0, 100 },
    { "qos:latfloor", FUXI_DCVS_DDRQOS, 0x80, 52, 2, 0, 25000 },
};
/* [boot] DDR prime monitor: freq_scale_pct, freq_scale_floor_mhz, freq_scale_ceil_mhz */
enum { FUXI_MEMLAT_SCALE_PCT = 25, FUXI_MEMLAT_SCALE_FLOOR_MHZ = 1500, FUXI_MEMLAT_SCALE_CEIL_MHZ = 2726 };

/* [perf] Ids 0x1094 and 0x109B, memlat_settings/sample_ms by refresh rate. */
static inline uint32_t fuxi_memlat_sample_ms(uint32_t hz)
{
    return hz >= 120u ? 8u : hz >= 90u ? 12u : hz >= 60u ? 16u : hz >= 45u ? 20u : 32u;
}

/* The counts of one CPU: instructions, cycles, and the miss events of the groups: LLCC read misses (0x1000, LLCC PMU) for DDR and DDRQOS,
 * LL_CACHE_MISS_RD (0x37) for the LLCC, L2D_CACHE_REFILL (0x17) for the L3. */
enum { FUXI_CPUS_ALL = 8, FUXI_MISS_LLCC = 0, FUXI_MISS_L3, FUXI_MISS_L2, FUXI_MISSES };
struct fuxi_memlat_counts { uint64_t inst, cyc, miss[FUXI_MISSES]; };
struct fuxi_memlat_cpu {
    struct fuxi_memlat_counts prev, curr, delta;
    uint64_t sample_ns, last_ns;
    bool idle;                          /* curr was taken on the way to idle */
    uint32_t mhz, ipm[FUXI_MISSES];
};
struct fuxi_memlat {
    struct fuxi_memlat_cpu cpu[FUXI_CPUS_ALL];
    uint64_t last_update_ns;
    uint32_t min_khz[FUXI_MEMLAT_MONITORS], cur_khz[FUXI_MEMLAT_MONITORS];
};
static inline unsigned fuxi_memlat_miss(unsigned hw)
{
    return hw == FUXI_DCVS_L3 ? FUXI_MISS_L2 : hw == FUXI_DCVS_LLCC ? FUXI_MISS_L3 : FUXI_MISS_LLCC;
}

/* cpufreq_to_memfreq */
static inline uint32_t fuxi_memlat_lookup(const struct fuxi_memlat_monitor *mon, uint32_t cpu_mhz)
{
    const struct fuxi_memlat_row *row = &fuxi_memlat_rows[mon->first];
    unsigned i = 0;
    while (i + 1u < mon->rows && row[i].cpu_khz / 1000u < cpu_mhz) ++i;
    return row[i].mem_khz;
}
static inline uint32_t fuxi_memlat_lowest(unsigned mon) { return fuxi_memlat_lookup(&fuxi_memlat_monitors[mon], 0); }
static inline uint32_t fuxi_memlat_highest(unsigned mon) { return fuxi_memlat_lookup(&fuxi_memlat_monitors[mon], UINT32_MAX); }
/* store_min_freq */
static inline void fuxi_memlat_set_min(struct fuxi_memlat *m, unsigned mon, uint32_t khz)
{
    const uint32_t low = fuxi_memlat_lowest(mon), high = fuxi_memlat_highest(mon);
    m->min_khz[mon] = khz < low ? low : khz > high ? high : khz;
}

/* calculate_sampling_stats: the effective frequency and the instructions per miss of each CPU since the last call. With every CPU's counts
 * locked by the caller. */
static inline void fuxi_memlat_stats(struct fuxi_memlat *m, uint64_t now_ns)
{
    const uint64_t update_us = (now_ns - m->last_update_ns) / 1000u;
    m->last_update_ns = now_ns;
    for (unsigned c = 0; c < FUXI_CPUS_ALL; ++c) {
        struct fuxi_memlat_cpu *s = &m->cpu[c];
        uint64_t us;
        if (s->idle) {
            us = update_us;
            s->last_ns = now_ns;
        } else {
            us = (s->sample_ns - s->last_ns) / 1000u;
            s->last_ns = s->sample_ns;
        }
        s->delta.inst = s->curr.inst - s->prev.inst;
        s->delta.cyc = s->curr.cyc - s->prev.cyc;
        s->mhz = us ? (uint32_t)(s->delta.cyc / us) : 0u;      /* the arm64 division gives 0 for 0 */
        for (unsigned i = 0; i < FUXI_MISSES; ++i) {
            s->delta.miss[i] = s->curr.miss[i] - s->prev.miss[i];
            s->ipm[i] = (uint32_t)s->delta.inst;
            if (s->delta.miss[i]) s->ipm[i] = (uint32_t)(s->ipm[i] / s->delta.miss[i]);
        }
        s->prev = s->curr;
    }
}

/* calculate_mon_sampling_freq and the loop of memlat_update_work: each monitor's frequency, and the highest of each group. */
static inline void fuxi_memlat_votes(struct fuxi_memlat *m, uint32_t khz[FUXI_DCVS_HWS])
{
    for (unsigned h = 0; h < FUXI_DCVS_HWS; ++h) khz[h] = 0;
    for (unsigned i = 0; i < FUXI_MEMLAT_MONITORS; ++i) {
        const struct fuxi_memlat_monitor *mon = &fuxi_memlat_monitors[i];
        uint32_t highest = 0;
        for (unsigned c = 0; c < FUXI_CPUS_ALL; ++c) {
            if (!(mon->cpus >> c & 1u)) continue;
            const struct fuxi_memlat_cpu *s = &m->cpu[c];
            const uint32_t ipm = s->ipm[fuxi_memlat_miss(mon->hw)];
            uint32_t mhz = s->mhz;
            if (!mon->compute) {
                if (ipm > mon->ipm_ceil) continue;
                if (i == FUXI_MEMLAT_DDR_PRIME && mhz > FUXI_MEMLAT_SCALE_FLOOR_MHZ && mhz < FUXI_MEMLAT_SCALE_CEIL_MHZ) {
                    mhz += s->mhz * (mon->ipm_ceil - ipm) * FUXI_MEMLAT_SCALE_PCT / (mon->ipm_ceil * 100u);
                    if (mhz > FUXI_MEMLAT_SCALE_CEIL_MHZ) mhz = FUXI_MEMLAT_SCALE_CEIL_MHZ;
                }
            }
            if (mhz > highest) highest = mhz;
        }
        uint32_t mem = fuxi_memlat_lookup(mon, highest);
        if (mem < m->min_khz[i]) mem = m->min_khz[i];
        m->cur_khz[i] = mem;
        if (mem > khz[mon->hw]) khz[mon->hw] = mem;
    }
}

/* ---- bwmon.c ---- */

/* [dt] qcom,hw-timer-hz and qcom,count-unit 0x10000, and the driver's limits */
enum { FUXI_BWMON_HZ = 19200000, FUXI_BWMON_SHIFT = 16, FUXI_BWMON_MAX_COUNT = 0xffff, FUXI_BWMON_MAX_WINDOW = 0xffffff, FUXI_BWMON_MIN_MBPS = 500 };
/* [boot], the same for both monitors; decay_rate, bw_step, up_thres, down_count and hyst_trigger_count are the driver's (configure_hwmon_node). */
enum {
    FUXI_BWMON_SAMPLE_MS = 4, FUXI_BWMON_WINDOW_MS = 40, FUXI_BWMON_IO_PERCENT = 80, FUXI_BWMON_HIST_MEMORY = 20, FUXI_BWMON_HYST_LENGTH = 5,
    FUXI_BWMON_IDLE_LENGTH = 1, FUXI_BWMON_DOWN_THRES = 30, FUXI_BWMON_UP_SCALE = 250, FUXI_BWMON_IDLE_MBPS = 1600, FUXI_BWMON_DECAY_RATE = 90,
    FUXI_BWMON_BW_STEP = 190, FUXI_BWMON_UP_THRES = 10, FUXI_BWMON_DOWN_COUNT = 3, FUXI_BWMON_HYST_TRIGGER = 3, FUXI_BWMON_PEAK_TOL = 75,
};
enum { FUXI_BWMON_LLCC_MAX_KHZ = 806000, FUXI_BWMON_DDR_MAX_KHZ = 2736000 };
enum { FUXI_BWMON_ZONES = 6 };
static const uint16_t fuxi_bwmon_zones[2][FUXI_BWMON_ZONES] FUXI_DCVS_RO_CONST = {
    { 4577, 7110, 9155, 12298, 14236, 15258 },      /* LLCC */
    { 2086, 5931, 6515, 7980, 12191, 16259 },       /* DDR */
};
/* [dt] qcom,llcc-l3-vote: the L3 frequency the LLCC monitor votes next to its own */
static const struct fuxi_memlat_row fuxi_bwmon_l3_map[] FUXI_DCVS_RO_CONST = {
    { 300000, 300000 }, { 466000, 499200 }, { 600000, 614400 }, { 806000, 729600 }, { 933000, 844800 }, { 1066000, 940800 },
};

enum { FUXI_BWMON_NO_WAKE, FUXI_BWMON_UP_WAKE, FUXI_BWMON_DOWN_WAKE };
struct fuxi_bwmon {
    bool ddr;                           /* the DDR's monitor (qcom,bwmon5, MON3 registers), else the LLCC's (qcom,bwmon4, MON2) */
    uintptr_t base, global;             /* global: the LLCC monitor's second window; its qcom,mport is 0 */
    uint32_t window_programmed_ms, intr_status;
    uint32_t min_khz, max_khz, khz, ab_khz, l3_khz;
    uint64_t up_wake_mbps, down_wake_mbps;
    uint32_t down_count;
    uint64_t prev_ab, prev_req, max_mbps, hist_max_mbps, hist_mem, hyst_peak, hyst_mbps, hyst_trig_win, hyst_en, idle_en;
    unsigned wake;
    bool sampled;
    uint32_t last_zone, last_mbps, last_req_mbps;      /* of the last decision, for the report */
};

/* bwmon.h register offsets */
enum {
    FUXI_BWMON_GLB_INT_CLR = 0x108, FUXI_BWMON_GLB_INT_EN = 0x10c,
    FUXI_MON2_INT_STATUS = 0x100, FUXI_MON2_INT_CLR = 0x108, FUXI_MON2_INT_EN = 0x10c, FUXI_MON2_INT_MASK = 0xf0, FUXI_MON2_INT_SHIFT = 4,
    FUXI_MON2_EN = 0x2a0, FUXI_MON2_CLEAR = 0x2a4, FUXI_MON2_SW = 0x2a8, FUXI_MON2_THRES_HI = 0x2ac, FUXI_MON2_THRES_MED = 0x2b0,
    FUXI_MON2_THRES_LO = 0x2b4, FUXI_MON2_ZONE_ACTIONS = 0x2b8, FUXI_MON2_ZONE_CNT_THRES = 0x2bc, FUXI_MON2_ZONE_CNT = 0x2d8, FUXI_MON2_ZONE_MAX = 0x2e0,
    FUXI_MON3_INT_STATUS = 0x00, FUXI_MON3_INT_CLR = 0x08, FUXI_MON3_INT_EN = 0x0c, FUXI_MON3_INT_MASK = 0x0f,
    FUXI_MON3_EN = 0x10, FUXI_MON3_CLEAR = 0x14, FUXI_MON3_SW = 0x20, FUXI_MON3_THRES_HI = 0x24, FUXI_MON3_THRES_MED = 0x28, FUXI_MON3_THRES_LO = 0x2c,
    FUXI_MON3_ZONE_ACTIONS = 0x30, FUXI_MON3_ZONE_CNT_THRES = 0x34, FUXI_MON3_ZONE_CNT = 0x40, FUXI_MON3_ZONE_MAX = 0x44,
};
#define FUXI_MON(b, name) ((b)->ddr ? (uint32_t)FUXI_MON3_##name : (uint32_t)FUXI_MON2_##name)
static inline uint32_t fuxi_bwmon_read(const struct fuxi_bwmon *b, uint32_t offset) { return FUXI_BWMON_READ(b->base + offset); }
static inline void fuxi_bwmon_write(const struct fuxi_bwmon *b, uint32_t value, uint32_t offset) { FUXI_BWMON_WRITE(value, b->base + offset); }

/* mon_enable, mon_disable */
static inline void fuxi_bwmon_enable(struct fuxi_bwmon *b) { fuxi_bwmon_write(b, 1, FUXI_MON(b, EN)); }
static inline void fuxi_bwmon_disable(struct fuxi_bwmon *b)
{
    fuxi_bwmon_write(b, 0, FUXI_MON(b, EN));
    FUXI_BWMON_BARRIER();
}
/* mon_clear: the counters, or with all also the maxima */
static inline void fuxi_bwmon_clear(struct fuxi_bwmon *b, bool all)
{
    fuxi_bwmon_write(b, all ? 2u : 1u, FUXI_MON(b, CLEAR));
    if (b->ddr) {                       /* not self-clearing */
        FUXI_BWMON_BARRIER();
        fuxi_bwmon_write(b, 0, FUXI_MON3_CLEAR);
    }
    FUXI_BWMON_BARRIER();
}
/* mon_irq_clear, mon_glb_irq_clear */
static inline void fuxi_bwmon_irq_clear(struct fuxi_bwmon *b)
{
    if (b->ddr) {
        fuxi_bwmon_write(b, FUXI_MON3_INT_MASK, FUXI_MON3_INT_CLR);
        FUXI_BWMON_BARRIER();
        fuxi_bwmon_write(b, 0, FUXI_MON3_INT_CLR);
        return;
    }
    fuxi_bwmon_write(b, FUXI_MON2_INT_MASK, FUXI_MON2_INT_CLR);
    FUXI_BWMON_BARRIER();
    FUXI_BWMON_WRITE(1u, b->global + FUXI_BWMON_GLB_INT_CLR);
    FUXI_BWMON_BARRIER();
}
/* mon_irq_enable, mon_irq_disable */
static inline void fuxi_bwmon_irq_switch(struct fuxi_bwmon *b, bool on)
{
    const uint32_t mask = b->ddr ? FUXI_MON3_INT_MASK : FUXI_MON2_INT_MASK;
    if (!b->ddr) {
        const uint32_t global = FUXI_BWMON_READ(b->global + FUXI_BWMON_GLB_INT_EN);
        FUXI_BWMON_WRITE(on ? global | 1u : global & ~1u, b->global + FUXI_BWMON_GLB_INT_EN);
    }
    const uint32_t enabled = fuxi_bwmon_read(b, FUXI_MON(b, INT_EN));
    fuxi_bwmon_write(b, on ? enabled | mask : enabled & ~mask, FUXI_MON(b, INT_EN));
    FUXI_BWMON_BARRIER();
}
/* mon_irq_status: the zones that reached their interrupt count, one bit each */
static inline uint32_t fuxi_bwmon_irq_status(const struct fuxi_bwmon *b)
{
    const uint32_t status = fuxi_bwmon_read(b, FUXI_MON(b, INT_STATUS));
    return b->ddr ? status & FUXI_MON3_INT_MASK : (status & FUXI_MON2_INT_MASK) >> FUXI_MON2_INT_SHIFT;
}

/* mbps_to_count: units of 64 KB in one sample, rounded up */
static inline uint32_t fuxi_bwmon_count(uint64_t mbps, uint32_t ms) { return (uint32_t)(((mbps * ms << (20 - FUXI_BWMON_SHIFT)) + 999u) / 1000u); }

/* mon_set_zones: the hardware timer's period and the zones. Zone 3 is above up_wake and interrupts on its first sample, zone 1 is under
 * down_wake and interrupts after down_count samples, zones 0 and 2 never do. */
static inline void fuxi_bwmon_set_zones(struct fuxi_bwmon *b, uint32_t sample_ms)
{
    if (sample_ms != b->window_programmed_ms) {
        const uint64_t ticks = (uint64_t)sample_ms * FUXI_BWMON_HZ / 1000u;
        b->window_programmed_ms = sample_ms;
        fuxi_bwmon_write(b, ticks > FUXI_BWMON_MAX_WINDOW ? FUXI_BWMON_MAX_WINDOW : (uint32_t)ticks, FUXI_MON(b, SW));
    }
    uint32_t hi = fuxi_bwmon_count(b->up_wake_mbps, sample_ms), med = fuxi_bwmon_count(b->down_wake_mbps, sample_ms);
    const uint32_t down = b->down_count < 0xffu ? b->down_count : 0xffu;
    if (hi > FUXI_BWMON_MAX_COUNT || med > hi) {
        if (hi > FUXI_BWMON_MAX_COUNT) hi = FUXI_BWMON_MAX_COUNT;
        if (med > hi - 1u) med = hi - 1u;
    }
    fuxi_bwmon_write(b, hi, FUXI_MON(b, THRES_HI));
    fuxi_bwmon_write(b, med, FUXI_MON(b, THRES_MED));
    fuxi_bwmon_write(b, 0, FUXI_MON(b, THRES_LO));
    fuxi_bwmon_write(b, 0xffu | down << 8 | 0xffu << 16 | 1u << 24, FUXI_MON(b, ZONE_CNT_THRES));
}

/* get_bytes_and_clear2, get_bytes_and_clear3: the highest count of a sample in the highest zone reached, in bytes */
static inline uint64_t fuxi_bwmon_bytes(struct fuxi_bwmon *b)
{
    fuxi_bwmon_disable(b);
    uint32_t zone = 0;
    if (b->intr_status) {
        zone = 31u - (uint32_t)__builtin_clz(b->intr_status);
    } else {
        const uint32_t counts = fuxi_bwmon_read(b, FUXI_MON(b, ZONE_CNT));
        if (counts) zone = (31u - (uint32_t)__builtin_clz(counts)) / 8u;
    }
    b->intr_status = 0;
    b->last_zone = zone;
    uint64_t count = fuxi_bwmon_read(b, FUXI_MON(b, ZONE_MAX) + 4u * zone);
    if (count) ++count;
    fuxi_bwmon_clear(b, false);
    fuxi_bwmon_irq_clear(b);
    fuxi_bwmon_enable(b);
    return count << FUXI_BWMON_SHIFT;
}

/* __bw_hwmon_hw_sample_end */
static inline void fuxi_bwmon_sample(struct fuxi_bwmon *b)
{
    const uint64_t bytes = fuxi_bwmon_bytes(b), mbps = (bytes * 1000u / FUXI_BWMON_SAMPLE_MS + 0xfffffu) >> 20;
    b->max_mbps = mbps;
    b->wake = mbps > b->up_wake_mbps ? FUXI_BWMON_UP_WAKE : mbps < b->down_wake_mbps ? FUXI_BWMON_DOWN_WAKE : FUXI_BWMON_NO_WAKE;
    b->sampled = true;
}
/* __bwmon_intr_handler. False when the line was not raised by this monitor; else fuxi_bwmon_decide has to run. */
static inline bool fuxi_bwmon_interrupt(struct fuxi_bwmon *b)
{
    b->intr_status = fuxi_bwmon_irq_status(b);
    if (!b->intr_status) return false;
    fuxi_bwmon_sample(b);
    return true;
}

/* KHZ_TO_MBPS and MBPS_TO_KHZ of bwmon.h */
static inline uint64_t fuxi_bwmon_mbps(const struct fuxi_bwmon *b, uint32_t khz)
{
    return (uint64_t)khz * ((b->ddr ? FUXI_DDR_WIDTH : FUXI_LLCC_WIDTH) * 1000u) >> 20;
}
static inline uint32_t fuxi_bwmon_khz(const struct fuxi_bwmon *b, uint32_t mbps)
{
    return (uint32_t)(((uint64_t)mbps << 20) / ((b->ddr ? FUXI_DDR_WIDTH : FUXI_LLCC_WIDTH) * 1000u));
}

/* get_bw_and_set_irq: what to ask for after the measurements since the last call, and the thresholds for the next interrupt. With the
 * interrupt handler locked out. Returns the bandwidths before the conversion to frequencies. */
static inline void fuxi_bwmon_bandwidth(struct fuxi_bwmon *b, uint32_t *ab_mbps, uint32_t *ib_mbps)
{
    if (!b->sampled) fuxi_bwmon_sample(b);
    b->sampled = false;
    const uint64_t meas = b->max_mbps;
    uint64_t req = meas;
    b->max_mbps = 0;

    /* The peak of the last hist_memory decisions. */
    if (meas > b->hist_max_mbps || !b->hist_mem) {
        b->hist_max_mbps = meas;
        b->hist_mem = FUXI_BWMON_HIST_MEMORY;
    } else if (meas >= b->hist_max_mbps * FUXI_BWMON_PEAK_TOL / 100u) {
        b->hist_mem = FUXI_BWMON_HIST_MEMORY;
    } else {
        b->hist_mem--;
    }

    /* The bandwidth of the zone the measurement falls into, the limit of the step below. */
    const uint64_t wanted = meas * 100u / FUXI_BWMON_IO_PERCENT;
    uint64_t zone = 0;
    for (unsigned i = 0; i < FUXI_BWMON_ZONES && !zone; ++i) if (fuxi_bwmon_zones[b->ddr][i] >= wanted) zone = fuxi_bwmon_zones[b->ddr][i];
    if (!zone) zone = fuxi_bwmon_mbps(b, b->max_khz);
    zone = zone * FUXI_BWMON_IO_PERCENT / 100u;
    if (zone < meas) zone = meas;

    /* The bandwidth rises: ask for more than was measured. */
    if (b->wake == FUXI_BWMON_UP_WAKE) {
        req += (meas - b->prev_req) * FUXI_BWMON_UP_SCALE / 100u;
        if (req > b->hist_max_mbps && meas < b->hist_max_mbps) req = b->hist_max_mbps;
        if (req > zone) req = zone;
    }

    /* A peak that came back hyst_trigger_count times is kept for hyst_length decisions after the last one. */
    uint64_t low = b->hyst_mbps * FUXI_BWMON_PEAK_TOL / 100u;
    if (meas > b->hyst_mbps && meas > FUXI_BWMON_MIN_MBPS) {
        low = meas * FUXI_BWMON_PEAK_TOL / 100u;
        b->hyst_peak = 0;
        b->hyst_trig_win = FUXI_BWMON_HYST_LENGTH;
        b->hyst_mbps = meas;
        if (b->hyst_en) b->hyst_en = FUXI_BWMON_HYST_LENGTH;
    }
    if (meas >= low && meas > FUXI_BWMON_MIN_MBPS && ++b->hyst_peak >= FUXI_BWMON_HYST_TRIGGER) {
        b->hyst_peak = 0;
        b->hyst_en = FUXI_BWMON_HYST_LENGTH;
    }
    if (b->hyst_trig_win) b->hyst_trig_win--;
    if (b->hyst_en) b->hyst_en--;
    if (!b->hyst_trig_win && !b->hyst_en) b->hyst_peak = b->hyst_mbps = 0;
    if (b->hyst_en) {
        if (meas > FUXI_BWMON_IDLE_MBPS) {
            if (req < b->hyst_mbps) req = b->hyst_mbps;
            b->idle_en = FUXI_BWMON_IDLE_LENGTH;
        } else if (b->idle_en) {
            if (req < b->hyst_mbps) req = b->hyst_mbps;
            b->idle_en--;
        }
    }

    if (meas < FUXI_BWMON_MIN_MBPS) {
        b->up_wake_mbps = (req > FUXI_BWMON_MIN_MBPS ? req : FUXI_BWMON_MIN_MBPS) * (100u + FUXI_BWMON_UP_THRES) / 100u;
        b->down_wake_mbps = 0;
    } else {
        b->up_wake_mbps = req * (100u + FUXI_BWMON_UP_THRES) / 100u;
        b->down_wake_mbps = meas * FUXI_BWMON_DOWN_THRES / 100u;
    }
    b->down_count = FUXI_BWMON_DOWN_COUNT;
    /* __set_hw_events */
    fuxi_bwmon_disable(b);
    fuxi_bwmon_clear(b, false);
    fuxi_bwmon_irq_clear(b);
    fuxi_bwmon_set_zones(b, FUXI_BWMON_SAMPLE_MS);
    fuxi_bwmon_enable(b);

    b->wake = FUXI_BWMON_NO_WAKE;
    b->prev_req = req;
    b->last_mbps = (uint32_t)meas;
    b->last_req_mbps = (uint32_t)req;

    /* guard_band_mbps is 0. A falling request decays. */
    const uint32_t bw = req > b->prev_ab ? (uint32_t)req
        : (uint32_t)(req * FUXI_BWMON_DECAY_RATE + b->prev_ab * (100u - FUXI_BWMON_DECAY_RATE)) / 100u;
    b->prev_ab = bw;
    *ib_mbps = bw * 100u / FUXI_BWMON_IO_PERCENT;
    *ab_mbps = (bw + FUXI_BWMON_BW_STEP - 1u) / FUXI_BWMON_BW_STEP * FUXI_BWMON_BW_STEP;
}

/* bwmon_update_cur_freq after get_bw_and_set_irq. True when the votes changed. */
static inline bool fuxi_bwmon_frequencies(struct fuxi_bwmon *b, uint32_t ab_mbps, uint32_t ib_mbps)
{
    const uint32_t ab = fuxi_bwmon_khz(b, ab_mbps);
    uint32_t ib = fuxi_bwmon_khz(b, ib_mbps);
    if (ib < b->min_khz) ib = b->min_khz;
    if (ib > b->max_khz) ib = b->max_khz;
    if (ib == b->khz && ab == b->ab_khz) return false;
    b->khz = ib;
    b->ab_khz = ab;
    if (!b->ddr) {
        unsigned i = 0;
        while (i + 1u < sizeof(fuxi_bwmon_l3_map) / sizeof(fuxi_bwmon_l3_map[0]) && fuxi_bwmon_l3_map[i].cpu_khz < ib) ++i;
        b->l3_khz = fuxi_bwmon_l3_map[i].mem_khz;
    }
    return true;
}

/* qcom_bwmon_driver_probe and start_monitor with __start_bw_hwmon: the registers of a monitor that starts at its lowest frequency. */
static inline void fuxi_bwmon_init(struct fuxi_bwmon *b, bool ddr, uintptr_t base, uintptr_t global)
{
    __builtin_memset(b, 0, sizeof *b);
    b->ddr = ddr;
    b->base = base;
    b->global = global;
    b->min_khz = b->khz = ddr ? FUXI_DDR_MIN_KHZ : FUXI_LLCC_MIN_KHZ;
    b->max_khz = ddr ? FUXI_BWMON_DDR_MAX_KHZ : FUXI_BWMON_LLCC_MAX_KHZ;
}
static inline void fuxi_bwmon_start(struct fuxi_bwmon *b)
{
    b->prev_ab = 0;
    b->up_wake_mbps = fuxi_bwmon_mbps(b, b->khz) * FUXI_BWMON_IO_PERCENT / 100u;
    b->down_wake_mbps = FUXI_BWMON_MIN_MBPS;
    b->window_programmed_ms = 0;        /* the register may have lost its value while the system slept */
    fuxi_bwmon_disable(b);
    fuxi_bwmon_clear(b, false);
    fuxi_bwmon_set_zones(b, FUXI_BWMON_WINDOW_MS);
    /* calc_zone_actions: each zone counts itself and clears the lower ones */
    fuxi_bwmon_write(b, 0x01u | 0x09u << 8 | 0x25u << 16 | 0x95u << 24, FUXI_MON(b, ZONE_ACTIONS));
    fuxi_bwmon_irq_clear(b);
    fuxi_bwmon_irq_switch(b, true);
    fuxi_bwmon_enable(b);
}
/* __stop_bw_hwmon */
static inline void fuxi_bwmon_stop(struct fuxi_bwmon *b)
{
    fuxi_bwmon_irq_switch(b, false);
    fuxi_bwmon_disable(b);
    fuxi_bwmon_clear(b, true);
    fuxi_bwmon_irq_clear(b);
}

/* ---- hints ---- */

/* [perf], the resources of the hints at 120 Hz that act on these clocks. They raise a monitor's minimum (or maximum), which its next decision
 * applies.
 *   scroll 0x1080 Type 1: bwmon-ddr min_freq 0xA6428, memlat:l3:prime min_freq 0xD2F00, while the list moves
 *   drag   0x1087 Type 1: bwmon-ddr min_freq 0x858B8, memlat:l3:prime min_freq 0xD2F00, while the finger moves
 *   launch 0x1081 Type 1: bwmon-llcc max_freq and min_freq 0x104410, memlat:ddr:gold min_freq 0x401640, memlat:l3:prime min_freq 0x1B8A00, 2 s */
enum {
    FUXI_SCROLL_DDR_KHZ = 681000, FUXI_DRAG_DDR_KHZ = 547000, FUXI_SCROLL_L3_KHZ = 864000, FUXI_LAUNCH_L3_KHZ = 1804800,
    FUXI_LAUNCH_LLCC_KHZ = 1066000, FUXI_LAUNCH_DDR_KHZ = 4200000,
};
static inline void fuxi_bus_hints(struct fuxi_memlat *m, struct fuxi_bwmon *llcc, struct fuxi_bwmon *ddr, uint32_t hints)
{
    const bool launch = hints & FUXI_HINT_LAUNCH;
    fuxi_memlat_set_min(m, FUXI_MEMLAT_L3_PRIME, launch ? FUXI_LAUNCH_L3_KHZ : hints ? FUXI_SCROLL_L3_KHZ : 0);
    fuxi_memlat_set_min(m, FUXI_MEMLAT_DDR_GOLD, launch ? FUXI_LAUNCH_DDR_KHZ : 0);
    llcc->max_khz = launch ? (uint32_t)FUXI_LAUNCH_LLCC_KHZ : (uint32_t)FUXI_BWMON_LLCC_MAX_KHZ;
    llcc->min_khz = launch ? (uint32_t)FUXI_LAUNCH_LLCC_KHZ : (uint32_t)FUXI_LLCC_MIN_KHZ;
    ddr->min_khz = hints & FUXI_HINT_SCROLL ? (uint32_t)FUXI_SCROLL_DDR_KHZ : hints & FUXI_HINT_DRAG ? (uint32_t)FUXI_DRAG_DDR_KHZ : (uint32_t)FUXI_DDR_MIN_KHZ;
}
#endif
