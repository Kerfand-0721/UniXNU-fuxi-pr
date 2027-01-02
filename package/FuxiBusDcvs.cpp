// SPDX-License-Identifier: GPL-2.0-only
// The clocks of L3, LLCC and DDR on the Xiaomi 13. FuxiBusDcvs.h decides; this file counts, samples and votes as the stock drivers do
// (MiCode Xiaomi_Kernel_OpenSource: drivers/soc/qcom/dcvs/memlat.c, bwmon.c, pmu_lib.c, dcvs_icc.c, dcvs_fp.c, drivers/perf/qcom_llcc_pmu.c).
//
// Counting. Every CPU keeps its own counts and hands them over on a tick once sample_ms have passed, and each time it goes idle
// (memlat_sched_tick_cb, memlat_pmu_idle_cb); the kernel calls fuxi_bus_tick_hook and fuxi_bus_idle_hook for that. Cycles and
// instructions come from the activity monitors (AMEVCNTR00, AMEVCNTR02), L2D_CACHE_REFILL and LL_CACHE_MISS_RD from the last two event
// counters of the core, the misses that reach the LLCC from the LLCC PMU (kalama.dtsi qcom,pmu-events-tbl). A core without readable
// activity monitors counts all of them in its PMU, three event counters and the cycle counter, as pmu_lib.c does. XNU is built
// without CPU counters; kern.unixnu_pmu uses the event counters below the ones taken here (sheng_pmu_reserved).
//
// Sampling. 100 us after the first tick that finds sample_ms over, the memory latency votes are made from all CPUs' counts. The bandwidth
// monitors measure by themselves: their interrupt asks for a decision, and a tick does once window_ms have passed since the last one.
// While no CPU ticks, the CPU frequency governor's loop makes the decisions that are due, so the votes fall when the CPUs rest.
//
// Votes. L3: the memory latency group and the LLCC monitor's second vote, written to the L3's vote register (CpuFreqProbe.cpp).
// LLCC and DDR: the memory latency group through the fast path (SH5 and MC4), the monitors through the interconnect (SH0 and MC0, active
// only). DDRQOS: the memory latency group through the interconnect with the performance tag (ACV).
// The stock kernel powers the CPU cluster off while all CPUs rest, and the sleep set then drops these votes; the cluster stays on here, so
// with the display off a vote for the lowest frequency is dropped instead.
//
// Registers, all read and written by the stock kernel without a clock or power domain (kalama.dtsi), and only while the system is awake:
// the LLCC monitor 0x240b6300 and 0x240b6400, the DDR monitor 0x24091000, the LLCC PMU 0x24095200 to 0x2409523f.
//
// Boot-arg `busdcvs=<bits>`, default 0x3f: 1 the memory latency votes, 2 the LLCC monitor, 4 the DDR monitor, 8 the LLCC PMU (without it DDR
// and DDRQOS have no misses), 0x10 the activity monitors, 0x20 the fast path (without it its votes go through the interconnect).
// kern.unixnu_bus_dcvs shows the state.
#include <IOKit/IOLib.h>
#include <IOKit/IODeviceMemory.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <kern/thread_call.h>
#include <mach/mach_time.h>
#include <pexpert/pexpert.h>
#include <string.h>
#include "FuxiBusDcvs.h"
#include "FuxiBusDcvsApi.h"
#define FUXI_ICC_API
#include "FuxiIcc.h"

extern "C" {
IOReturn armcpu_spi_attach(uint32_t intid, bool edge, void (*handler)(void *), void *context, uint32_t *readback,
                           uint64_t *router) __attribute__((weak));
IOReturn armcpu_spi_mask(uint32_t intid, bool masked) __attribute__((weak));
// patches/xnu/fuxi-bus-dcvs.patch: osfmk/kern/sched_prim.c and osfmk/arm64/cpu.c. Both hooks run with interrupts disabled.
extern void (*fuxi_bus_tick_hook)(unsigned int cpu) __attribute__((weak_import));
extern void (*fuxi_bus_idle_hook)(unsigned int cpu, boolean_t enter, boolean_t from_reset) __attribute__((weak_import));
extern uint8_t sheng_pmu_reserved[8] __attribute__((weak_import));
}

namespace {
#define BUS_RO_CONST __attribute__((section("__DATA_CONST,__const")))
enum : uint32_t {kMemlat = 1, kBwmonLlcc = 2, kBwmonDdr = 4, kLlccPmu = 8, kAmu = 0x10, kFast = 0x20, kEverything = 0x3f};
constexpr uint64_t kHalfTickNs = 2000000;                    // HALF_TICK_NS with CONFIG_HZ=250, the kernel's tick here as well
constexpr uint64_t kUpdateDelayNs = 100000;                  // memlat.c MEMLAT_UPDATE_DELAY
constexpr uint64_t kWindowNs = FUXI_BWMON_WINDOW_MS * 1000000ull;
constexpr uint64_t kLlccMonPage = 0x240b6000, kDdrMonBase = 0x24091000, kLlccPmuBase = 0x24095000;
constexpr uint32_t kLlccMonGlobal = 0x300, kLlccMonLocal = 0x400;
constexpr uint32_t kMonCfg = 0x200, kMonCnt = 0x220, kMonCntMask = 0xffffff, kMonCntShift = 3;    // qcom_llcc_pmu.c, version 2
constexpr uint32_t kSpi[2] = {32 + 581, 32 + 81};            // kalama.dtsi interrupts of bwmon_llcc and bwmon_ddr
constexpr uint32_t kIncludeEl2 = 1u << 27;                   // perf_event.c armv8pmu_set_event_filter
enum {kEventL2Refill = 0x17, kEventLlcMissRead = 0x37, kEventInstructions = 0x08};
enum {kLlcc, kDdr, kMonitors};

uint32_t gMode;
bool gActive;                       // written under gVotes and gCounts; the hooks and the handlers do nothing without it
IOLock *gVotes;                     // the decisions and everything sent
IOSimpleLock *gCounts;              // the CPUs' counts and the LLCC PMU (memlat.c ctrs_lock, qcom_llcc_pmu.c counter_lock)
IOSimpleLock *gSamples;             // the monitors' registers (bwmon.c sample_irq_lock)

struct CpuCounters {
    bool ready, amu;
    uint8_t first;                  // the first event counter taken
    uint32_t last[3];
    uint64_t lastCycles, lastInstructions;
    uint64_t samples, abs;          // hook calls that read the counters, and the time they took
    uint32_t setups;
} gCpu[FUXI_CPUS_ALL];
volatile uint32_t *gLlccPmu;
fuxi_memlat gMemlat;
uint64_t gSampleNs;                 // sample_ms
uint64_t gLastTickNs;               // memlat.c last_jiffy_ts
thread_call_t gMemlatCall;
uint32_t gMemlatUpdates;

struct Monitor {
    fuxi_bwmon hw;
    bool started;
    uint64_t lastUpdateNs;
    uint32_t pending;               // kDue, kInterrupted
    thread_call_t call;
    uint32_t interrupts, spurious, spuriousRun, decisions;
    uint32_t zone[FUXI_BWMON_ZONES + 1];       // decisions by the mbps zone of the measurement, the last one above all
    uint32_t highest;               // measured since the last report, MB/s
    int attach;
} gMonitor[kMonitors];
enum : uint32_t {kDue = 1, kInterrupted = 2};

fuxi_dcvs gDcvs;
uint32_t gFastWant[2];              // DDR, LLCC
struct Sent {uint32_t ib, ab;} gFastSent[2], gSlowSent[FUXI_DCVS_HWS];
bool gUnsent;                       // something failed to go out, or the system slept
bool gReleased;                     // the display is off: no vote in place of the lowest one
uint32_t gHints, gBoost;
bool gHot, gFastPath;
struct fuxi_icc_path *gSlowPath[FUXI_DCVS_HWS], *gFastIcc[2], *gHotPath;
struct {uint32_t sends, fails;} gStats;

uint64_t toNs(uint64_t abs) {uint64_t ns = 0; absolutetime_to_nanoseconds(abs, &ns); return ns;}
uint64_t nowNs() {return toNs(mach_absolute_time());}

// ---- Counters of a CPU, on that CPU with interrupts disabled ----

#define SYS_READ(name) ({uint64_t v_; __asm__ volatile("mrs %0, " name : "=r"(v_)); v_;})
#define SYS_WRITE(name, value) ({const uint64_t v_ = (value); __asm__ volatile("msr " name ", %0" :: "r"(v_));})
void isb() {__asm__ volatile("isb" ::: "memory");}
uint64_t amuCycles() {return SYS_READ("S3_3_C13_C4_0");}        // SYS_AMEVCNTR0_CORE_EL0
uint64_t amuInstructions() {return SYS_READ("S3_3_C13_C4_2");}  // SYS_AMEVCNTR0_INST_RET_EL0

void setupCounters(unsigned cpu) {
    CpuCounters &c = gCpu[cpu];
    c.amu = (gMode & kAmu) && (SYS_READ("ID_AA64PFR0_EL1") >> 44 & 0xf) && amuCycles() && amuInstructions();
    const unsigned total = SYS_READ("PMCR_EL0") >> 11 & 0x1f, taken = c.amu ? 2 : 3;
    if (total < taken) return;
    c.first = (uint8_t)(total - taken);
    if (&sheng_pmu_reserved) __atomic_store_n(&sheng_pmu_reserved[cpu], (uint8_t)taken, __ATOMIC_RELAXED);
    static const uint8_t events[3] BUS_RO_CONST = {kEventL2Refill, kEventLlcMissRead, kEventInstructions};
    uint64_t mask = 0;
    for (unsigned i = 0; i < taken; ++i) {
        SYS_WRITE("PMSELR_EL0", c.first + i);
        isb();
        SYS_WRITE("PMXEVTYPER_EL0", events[i] | kIncludeEl2);
        SYS_WRITE("PMXEVCNTR_EL0", 0);
        c.last[i] = 0;
        mask |= 1ull << (c.first + i);
    }
    SYS_WRITE("PMINTENCLR_EL1", mask);
    if (!c.amu) {
        SYS_WRITE("PMCCFILTR_EL0", kIncludeEl2);
        mask |= 1ull << 31;
    }
    c.lastCycles = c.amu ? amuCycles() : SYS_READ("PMCCNTR_EL0");
    c.lastInstructions = c.amu ? amuInstructions() : 0;
    SYS_WRITE("PMCNTENSET_EL0", mask);
    SYS_WRITE("PMCR_EL0", (SYS_READ("PMCR_EL0") & ~(1ull << 3)) | 1ull << 6 | 1);     // enabled, 64-bit cycle counter that counts every cycle
    isb();
    c.ready = true;
    ++c.setups;
}

uint64_t since(uint64_t &last, uint64_t now) {
    const uint64_t d = now >= last ? now - last : now;       // the core was off and its counter began anew
    last = now;
    return d;
}

// qcom_pmu_read_all_local and qcom_llcc_event_read, with gCounts held.
void readCounters(unsigned cpu, fuxi_memlat_counts &counts) {
    CpuCounters &c = gCpu[cpu];
    if (!c.ready || !(SYS_READ("PMCR_EL0") & 1)) setupCounters(cpu);
    uint32_t events[3] = {};
    isb();
    for (unsigned i = 0; c.ready && i < (c.amu ? 2u : 3u); ++i) {
        SYS_WRITE("PMSELR_EL0", c.first + i);
        isb();
        const uint32_t value = (uint32_t)SYS_READ("PMXEVCNTR_EL0");
        events[i] = value - c.last[i];
        c.last[i] = value;
    }
    counts.miss[FUXI_MISS_L2] += events[0];
    counts.miss[FUXI_MISS_L3] += events[1];
    if (c.amu) {
        counts.cyc += since(c.lastCycles, amuCycles());
        counts.inst += since(c.lastInstructions, amuInstructions());
    } else if (c.ready) {
        counts.cyc += since(c.lastCycles, SYS_READ("PMCCNTR_EL0"));
        counts.inst += events[2];
    }
    if (!gLlccPmu) return;
    volatile uint32_t &config = gLlccPmu[kMonCfg / 4];
    const uint32_t others = config & ~(1u << cpu);
    config = others;                                         // mon_disable
    counts.miss[FUXI_MISS_LLCC] += (uint64_t)(gLlccPmu[kMonCnt / 4 + cpu] & kMonCntMask) << kMonCntShift;
    config = others | 1u << (16 + cpu);                      // mon_clear
    config = others;
    config = others | 1u << cpu;                             // mon_enable
}

// ---- Votes, with gVotes held ----

uint32_t lowestKHz(unsigned hw) {return hw == FUXI_DCVS_DDR ? (uint32_t)FUXI_DDR_MIN_KHZ : hw == FUXI_DCVS_LLCC ? (uint32_t)FUXI_LLCC_MIN_KHZ : 0u;}

bool sent(bool ok) {
    ++(ok ? gStats.sends : gStats.fails);
    if (!ok) gUnsent = true;
    return ok;
}

// qcom_dcvs_sp_update with commit_icc_freq or commit_epss_l3_shared.
void commitSlow(unsigned hw) {
    fuxi_dcvs_vote v = fuxi_dcvs_slow(&gDcvs, hw);
    if (gReleased && lowestKHz(hw) && v.ib <= lowestKHz(hw)) v = {};
    if (v.ib == gSlowSent[hw].ib && v.ab == gSlowSent[hw].ab) return;
    const uint32_t width = hw == FUXI_DCVS_DDR ? FUXI_DDR_WIDTH : hw == FUXI_DCVS_LLCC ? FUXI_LLCC_WIDTH : 1;
    if (sent(hw == FUXI_DCVS_L3 ? fuxi_cpufreq_l3_commit(v.ib) : !fuxi_icc_set_bw(gSlowPath[hw], v.ab * width, v.ib * width)))
        gSlowSent[hw] = {v.ib, v.ab};
}

// qcom_dcvs_fp_update with ddrllcc_fp_commit.
void commitFast() {
    uint32_t khz[2] = {gFastWant[0] ? FUXI_DCVS_ROUND(fuxi_ddr_table, gFastWant[0]) : 0, gFastWant[1] ? FUXI_DCVS_ROUND(fuxi_llcc_table, gFastWant[1]) : 0};
    uint32_t mask = 0;
    for (unsigned i = 0; i < 2; ++i) {
        if (gReleased && khz[i] <= lowestKHz(i)) khz[i] = 0;
        if (khz[i] != gFastSent[i].ib) mask |= 1u << i;
    }
    if (!mask) return;
    if (gFastPath) {
        if (!sent(!fuxi_icc_fast_path(khz[0], khz[1], mask))) return;
        for (unsigned i = 0; i < 2; ++i) if (mask & 1u << i) gFastSent[i].ib = khz[i];
        return;
    }
    for (unsigned i = 0; i < 2; ++i)
        if (mask & 1u << i && sent(!fuxi_icc_set_bw(gFastIcc[i], 0, khz[i] * (i ? FUXI_LLCC_WIDTH : FUXI_DDR_WIDTH)))) gFastSent[i].ib = khz[i];
}

void commitAll() {
    gUnsent = false;
    commitFast();
    for (unsigned hw = 0; hw < FUXI_DCVS_HWS; ++hw) commitSlow(hw);
}

// calculate_sampling_stats and memlat_update_work.
void updateMemlat() {
    const IOInterruptState state = IOSimpleLockLockDisableInterrupt(gCounts);
    fuxi_memlat_stats(&gMemlat, nowNs());
    IOSimpleLockUnlockEnableInterrupt(gCounts, state);
    uint32_t khz[FUXI_DCVS_HWS];
    fuxi_memlat_votes(&gMemlat, khz);
    ++gMemlatUpdates;
    gFastWant[0] = khz[FUXI_DCVS_DDR];
    gFastWant[1] = khz[FUXI_DCVS_LLCC];
    commitFast();
    gDcvs.vote[FUXI_DCVS_L3][FUXI_VOTER_MEMLAT] = {khz[FUXI_DCVS_L3], 0};
    gDcvs.vote[FUXI_DCVS_DDRQOS][FUXI_VOTER_MEMLAT] = {khz[FUXI_DCVS_DDRQOS], 0};
    commitSlow(FUXI_DCVS_L3);
    commitSlow(FUXI_DCVS_DDRQOS);
}

void memlatWork(thread_call_param_t, thread_call_param_t) {
    IOLockLock(gVotes);
    if (gActive) updateMemlat();
    IOLockUnlock(gVotes);
}

// bwmon_update_cur_freq and qcom_dcvs_update_votes.
void decide(Monitor &m) {
    uint32_t ab, ib;
    const IOInterruptState state = IOSimpleLockLockDisableInterrupt(gSamples);
    fuxi_bwmon_bandwidth(&m.hw, &ab, &ib);
    IOSimpleLockUnlockEnableInterrupt(gSamples, state);
    ++m.decisions;
    unsigned zone = 0;
    while (zone < FUXI_BWMON_ZONES && fuxi_bwmon_zones[m.hw.ddr][zone] < m.hw.last_mbps * 100u / FUXI_BWMON_IO_PERCENT) ++zone;
    ++m.zone[zone];
    if (m.hw.last_mbps > m.highest) m.highest = m.hw.last_mbps;
    if (!fuxi_bwmon_frequencies(&m.hw, ab, ib)) return;
    const unsigned hw = m.hw.ddr ? FUXI_DCVS_DDR : FUXI_DCVS_LLCC, voter = m.hw.ddr ? FUXI_VOTER_BWMON_DDR : FUXI_VOTER_BWMON_LLCC;
    gDcvs.vote[hw][voter] = {m.hw.khz, m.hw.ab_khz};
    commitSlow(hw);
    if (m.hw.ddr) return;
    gDcvs.vote[FUXI_DCVS_L3][voter] = {m.hw.l3_khz, 0};
    commitSlow(FUXI_DCVS_L3);
}

// bwmon_monitor_work after the window, update_bw_hwmon after an interrupt: the latter also starts a new window.
void monitorWork(thread_call_param_t which, thread_call_param_t) {
    Monitor &m = gMonitor[(uintptr_t)which];
    IOLockLock(gVotes);
    const uint32_t pending = __atomic_exchange_n(&m.pending, 0u, __ATOMIC_ACQ_REL);
    if (gActive && m.started && pending) {
        decide(m);
        if (pending & kInterrupted) __atomic_store_n(&m.lastUpdateNs, nowNs(), __ATOMIC_RELAXED);
    }
    if (pending & kInterrupted) (void)armcpu_spi_mask(kSpi[(uintptr_t)which], false);
    IOLockUnlock(gVotes);
}

// __bwmon_intr_handler. The line stays masked until the decision is made (IRQF_ONESHOT).
void monitorInterrupt(void *which) {
    Monitor &m = gMonitor[(uintptr_t)which];
    IOSimpleLockLock(gSamples);
    const bool ours = gActive && m.started && fuxi_bwmon_interrupt(&m.hw);
    IOSimpleLockUnlock(gSamples);
    if (!ours) {
        // A line that stays up without a cause in the monitor would hold this core here.
        ++m.spurious;
        if (++m.spuriousRun >= 1000) (void)armcpu_spi_mask(kSpi[(uintptr_t)which], true);
        return;
    }
    m.spuriousRun = 0;
    ++m.interrupts;
    (void)armcpu_spi_mask(kSpi[(uintptr_t)which], true);
    __atomic_fetch_or(&m.pending, kInterrupted, __ATOMIC_ACQ_REL);
    thread_call_enter(m.call);
}

// ---- Hooks of the kernel ----

// memlat_sched_tick_cb, memlat_jiffies_update_cb and bwmon_jiffies_update_cb.
void tickHook(unsigned int cpu) {
    if (cpu >= FUXI_CPUS_ALL || !__atomic_load_n(&gActive, __ATOMIC_ACQUIRE)) return;
    const uint64_t abs = mach_absolute_time(), now = toNs(abs);
    if (gMode & kMemlat) {
        IOSimpleLockLock(gCounts);
        fuxi_memlat_cpu &s = gMemlat.cpu[cpu];
        if (gActive && now + kHalfTickNs >= s.last_ns + gSampleNs) {
            s.sample_ns = now;
            s.idle = false;
            readCounters(cpu, s.curr);
            ++gCpu[cpu].samples;
            gCpu[cpu].abs += mach_absolute_time() - abs;
        }
        IOSimpleLockUnlock(gCounts);
    }
    uint64_t last = __atomic_load_n(&gLastTickNs, __ATOMIC_RELAXED);
    if (now > last && now - last + kHalfTickNs > gSampleNs &&
        __atomic_compare_exchange_n(&gLastTickNs, &last, now, false, __ATOMIC_ACQ_REL, __ATOMIC_RELAXED) && (gMode & kMemlat)) {
        uint64_t delay = 0;
        nanoseconds_to_absolutetime(kUpdateDelayNs, &delay);
        thread_call_enter_delayed_with_leeway(gMemlatCall, nullptr, abs + delay, 0, THREAD_CALL_DELAY_SYS_CRITICAL);
    }
    for (Monitor &m : gMonitor) {
        if (!m.started) continue;
        uint64_t updated = __atomic_load_n(&m.lastUpdateNs, __ATOMIC_RELAXED);
        if (now <= updated || now - updated + kHalfTickNs <= kWindowNs ||
            !__atomic_compare_exchange_n(&m.lastUpdateNs, &updated, now, false, __ATOMIC_ACQ_REL, __ATOMIC_RELAXED)) continue;
        __atomic_fetch_or(&m.pending, kDue, __ATOMIC_ACQ_REL);
        thread_call_enter(m.call);
    }
}

// memlat_pmu_idle_cb. A core that was powered off has its event counters set up again before it runs anything.
void idleHook(unsigned int cpu, boolean_t enter, boolean_t fromReset) {
    if (cpu >= FUXI_CPUS_ALL || !__atomic_load_n(&gActive, __ATOMIC_ACQUIRE)) return;
    if (!enter) {
        if (fromReset) setupCounters(cpu);
        return;
    }
    const uint64_t abs = mach_absolute_time();
    IOSimpleLockLock(gCounts);
    if (gActive) {
        readCounters(cpu, gMemlat.cpu[cpu].curr);
        gMemlat.cpu[cpu].idle = true;
        ++gCpu[cpu].samples;
        gCpu[cpu].abs += mach_absolute_time() - abs;
    }
    IOSimpleLockUnlock(gCounts);
}

// ---- Start, sleep and wake ----

void setActive(bool on) {
    const IOInterruptState state = IOSimpleLockLockDisableInterrupt(gCounts);
    __atomic_store_n(&gActive, on, __ATOMIC_RELEASE);
    IOSimpleLockUnlockEnableInterrupt(gCounts, state);
}

// With gVotes held. The interrupt line may have been up since the boot loader; it counts from here on.
void startMonitors() {
    for (uintptr_t i = 0; i < kMonitors; ++i) {
        Monitor &m = gMonitor[i];
        if (!m.hw.base) continue;
        const IOInterruptState state = IOSimpleLockLockDisableInterrupt(gSamples);
        fuxi_bwmon_start(&m.hw);
        m.started = true;
        IOSimpleLockUnlockEnableInterrupt(gSamples, state);
        __atomic_store_n(&m.lastUpdateNs, nowNs(), __ATOMIC_RELAXED);
        m.spuriousRun = 0;
        (void)armcpu_spi_mask(kSpi[i], false);
    }
}
void stopMonitors() {
    for (Monitor &m : gMonitor) {
        if (!m.started) continue;
        const IOInterruptState state = IOSimpleLockLockDisableInterrupt(gSamples);
        m.started = false;
        fuxi_bwmon_stop(&m.hw);
        IOSimpleLockUnlockEnableInterrupt(gSamples, state);
    }
}

volatile uint32_t *map(uint64_t base) {
    IODeviceMemory *memory = IODeviceMemory::withRange(base, 0x1000);
    IOMemoryMap *mapping = memory ? memory->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;      // kept
    if (memory) memory->release();
    return mapping ? reinterpret_cast<volatile uint32_t *>(mapping->getVirtualAddress()) : nullptr;
}

void startThread(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "fuxi-bus-dcvs");
    for (uintptr_t i = 0; i < kMonitors; ++i) {
        Monitor &m = gMonitor[i];
        m.attach = -1;
        if (!(gMode & (i == kLlcc ? kBwmonLlcc : kBwmonDdr)) || !armcpu_spi_attach || !armcpu_spi_mask) continue;
        m.call = thread_call_allocate_with_options(monitorWork, (thread_call_param_t)i, THREAD_CALL_PRIORITY_HIGH, THREAD_CALL_OPTIONS_ONCE);
        if (!m.call) continue;
        // The interrupt controller's driver may start after this one.
        for (unsigned tries = 0;; ++tries) {
            m.attach = armcpu_spi_attach(kSpi[i], false, monitorInterrupt, (void *)i, nullptr, nullptr);
            if (m.attach != kIOReturnNotReady || tries == 240) break;
            IOSleep(250);
        }
        if (m.attach) continue;
        const uintptr_t base = (uintptr_t)map(i == kLlcc ? kLlccMonPage : kDdrMonBase);
        if (base) fuxi_bwmon_init(&m.hw, i == kDdr, i == kLlcc ? base + kLlccMonLocal : base, i == kLlcc ? base + kLlccMonGlobal : 0);
        m.hw.ddr = i == kDdr;
    }
    if (gMode & kMemlat) {
        gMemlatCall = thread_call_allocate_with_options(memlatWork, nullptr, THREAD_CALL_PRIORITY_HIGH, THREAD_CALL_OPTIONS_ONCE);
        if (!gMemlatCall || !&fuxi_bus_tick_hook || !&fuxi_bus_idle_hook) gMode &= ~(uint32_t)kMemlat;
        if (gMode & kMemlat && gMode & kLlccPmu) gLlccPmu = map(kLlccPmuBase);
    }
    gSlowPath[FUXI_DCVS_DDR] = fuxi_icc_get("bwmon-ddr", FUXI_ICC_MASTER_LLCC, FUXI_ICC_SLAVE_EBI1, FUXI_ICC_TAG_ACTIVE_ONLY);
    gSlowPath[FUXI_DCVS_LLCC] = fuxi_icc_get("bwmon-llcc", FUXI_ICC_MASTER_APPSS_PROC, FUXI_ICC_SLAVE_LLCC, FUXI_ICC_TAG_ACTIVE_ONLY);
    gSlowPath[FUXI_DCVS_DDRQOS] = fuxi_icc_get("memlat-ddrqos", FUXI_ICC_MASTER_LLCC, FUXI_ICC_SLAVE_EBI1,
                                               FUXI_ICC_TAG_ACTIVE_ONLY | FUXI_ICC_TAG_PERF_MODE);
    gHotPath = fuxi_icc_get("ddr-cdev", FUXI_ICC_MASTER_LLCC, FUXI_ICC_SLAVE_EBI1, 0);      // drivers/thermal/qcom/ddr_cdev.c
    gFastPath = (gMode & kFast) && !fuxi_icc_fast_path_init();
    if (!gFastPath) {
        gFastIcc[0] = fuxi_icc_get("memlat-ddr", FUXI_ICC_MASTER_LLCC, FUXI_ICC_SLAVE_EBI1, FUXI_ICC_TAG_ACTIVE_ONLY);
        gFastIcc[1] = fuxi_icc_get("memlat-llcc", FUXI_ICC_MASTER_APPSS_PROC, FUXI_ICC_SLAVE_LLCC, FUXI_ICC_TAG_ACTIVE_ONLY);
    }
    IOLockLock(gVotes);
    for (unsigned i = 0; i < FUXI_MEMLAT_MONITORS; ++i) fuxi_memlat_set_min(&gMemlat, i, 0);
    gMemlat.last_update_ns = nowNs();
    gUnsent = true;
    startMonitors();
    setActive(true);
    if (gMode & kMemlat) {
        __atomic_store_n(&fuxi_bus_idle_hook, idleHook, __ATOMIC_RELEASE);
        __atomic_store_n(&fuxi_bus_tick_hook, tickHook, __ATOMIC_RELEASE);
    } else if (&fuxi_bus_tick_hook) {
        __atomic_store_n(&fuxi_bus_tick_hook, tickHook, __ATOMIC_RELEASE);
    }
    IOLockUnlock(gVotes);
    printf("[fuxi-bus] mode %#x, sample %llu ms, fast path %d, interrupts %d %d\n", gMode, gSampleNs / 1000000, gFastPath,
           gMonitor[kLlcc].attach, gMonitor[kDdr].attach);
}
}

extern "C" void fuxi_bus_dcvs_start(void) {
    if (gVotes) return;
    unsigned mode = kEverything, hz = 120;
    PE_parse_boot_argn("busdcvs", &mode, sizeof mode);
    PE_parse_boot_argn("vsync", &hz, sizeof hz);             // the display's refresh rate, as LegacyDisplayProbe.cpp reads it
    gMode = mode;
    gSampleNs = fuxi_memlat_sample_ms(hz ? hz : 120) * 1000000ull;
    gCounts = IOSimpleLockAlloc();
    gSamples = IOSimpleLockAlloc();
    IOLock *votes = IOLockAlloc();
    if (!mode || !gCounts || !gSamples || !votes) return;
    __atomic_store_n(&gVotes, votes, __ATOMIC_RELEASE);
    thread_t thread = nullptr;
    if (kernel_thread_start(startThread, nullptr, &thread) == KERN_SUCCESS) thread_deallocate(thread);
}

// The monitors stop and every vote is dropped before the system sleeps; afterwards both come back.
extern "C" void fuxi_bus_dcvs_sleep(bool asleep) {
    static bool slept;
    if (!__atomic_load_n(&gVotes, __ATOMIC_ACQUIRE)) return;
    IOLockLock(gVotes);
    if (asleep && gActive) {
        slept = true;
        setActive(false);
        stopMonitors();
        struct fuxi_icc_path *const paths[] = {gSlowPath[FUXI_DCVS_DDRQOS], gSlowPath[FUXI_DCVS_LLCC], gSlowPath[FUXI_DCVS_DDR], gHotPath, gFastIcc[0], gFastIcc[1]};
        for (struct fuxi_icc_path *path : paths) (void)fuxi_icc_set_bw(path, 0, 0);
        if (gFastPath) (void)fuxi_icc_fast_path(0, 0, 3);
        memset(gFastSent, 0, sizeof gFastSent);
        memset(gSlowSent, 0, sizeof gSlowSent);
        gHot = false;
        gUnsent = true;
    } else if (!asleep && slept) {
        slept = false;
        for (CpuCounters &c : gCpu) c.ready = false;         // the cores were off
        startMonitors();
        setActive(true);
        commitAll();
    }
    IOLockUnlock(gVotes);
}

// From the CPU frequency governor's loop.
extern "C" void fuxi_bus_dcvs_poll(bool displayOff, uint32_t hints, uint32_t boost, bool ddrHot) {
    if (!__atomic_load_n(&gActive, __ATOMIC_ACQUIRE)) return;
    IOLockLock(gVotes);
    if (gActive) {
        if (hints != gHints) {
            gHints = hints;
            fuxi_bus_hints(&gMemlat, &gMonitor[kLlcc].hw, &gMonitor[kDdr].hw, hints);
        }
        if (boost != gBoost) {                               // kern.unixnu_mem_floor: boost_freq at the highest frequency
            gBoost = boost;
            gDcvs.boost[FUXI_DCVS_L3] = boost & 1 ? (uint32_t)FUXI_LAUNCH_L3_KHZ : 0u;
            gDcvs.boost[FUXI_DCVS_LLCC] = boost & 2 ? (uint32_t)FUXI_LLCC_MAX_KHZ : 0u;
            gDcvs.boost[FUXI_DCVS_DDR] = boost & 2 ? (uint32_t)FUXI_DDR_MAX_KHZ : 0u;
            gUnsent = true;
        }
        if (ddrHot != gHot && !fuxi_icc_set_bw(gHotPath, 0, ddrHot ? (uint32_t)FUXI_DDR_HOT_KHZ * (uint32_t)FUXI_DDR_WIDTH : 0)) gHot = ddrHot;
        if (displayOff != gReleased) {
            gReleased = displayOff;
            gUnsent = true;
        }
        const uint64_t now = nowNs(), last = __atomic_load_n(&gLastTickNs, __ATOMIC_RELAXED);
        if (now > last && now - last >= 2 * gSampleNs) {
            __atomic_store_n(&gLastTickNs, now, __ATOMIC_RELAXED);
            if (gMode & kMemlat) updateMemlat();
        }
        for (Monitor &m : gMonitor) {
            const uint64_t updated = __atomic_load_n(&m.lastUpdateNs, __ATOMIC_RELAXED);
            if (!m.started || now <= updated || now - updated < kWindowNs + 2 * kHalfTickNs) continue;
            __atomic_store_n(&m.lastUpdateNs, now, __ATOMIC_RELAXED);
            decide(m);
        }
        if (gUnsent) commitAll();
    }
    IOLockUnlock(gVotes);
    fuxi_icc_retry();
}

extern "C" void fuxi_bus_dcvs_votes(struct fuxi_bus_votes *out) {
    *out = {};
    if (!__atomic_load_n(&gVotes, __ATOMIC_ACQUIRE)) return;
    IOLockLock(gVotes);
    out->ready = gActive;
    out->ddr_khz = gFastSent[0].ib > gSlowSent[FUXI_DCVS_DDR].ib ? gFastSent[0].ib : gSlowSent[FUXI_DCVS_DDR].ib;
    out->llcc_khz = gFastSent[1].ib > gSlowSent[FUXI_DCVS_LLCC].ib ? gFastSent[1].ib : gSlowSent[FUXI_DCVS_LLCC].ib;
    out->sends = gStats.sends;
    out->fails = gStats.fails;
    IOLockUnlock(gVotes);
}

extern "C" size_t fuxi_bus_dcvs_text(char *out, size_t capacity) {
    if (!out || !capacity || !__atomic_load_n(&gVotes, __ATOMIC_ACQUIRE)) return 0;
    static const char kHead[] BUS_RO_CONST =
        "version=1 mode=%#x active=%u sample_ms=%llu updates=%u fast_path=%u llcc_pmu=%u hints=%u boost=%u released=%u ddr_hot=%u sends=%u fails=%u\n";
    static const char kVotes[] BUS_RO_CONST =
        "l3 memlat=%u bwmon=%u sent=%u\nllcc memlat=%u bwmon=%u ab=%u sent=%u,%u\nddr memlat=%u bwmon=%u ab=%u sent=%u,%u\nddrqos memlat=%u sent=%u\n";
    static const char kMon[] BUS_RO_CONST =
        "bwmon-%s started=%u irq=%d interrupts=%u spurious=%u decisions=%u mbps=%u req=%u highest=%u zone=%u up_wake=%llu down_wake=%llu hist=%llu hyst=%llu,%llu freq=%u..%u by_zone=%u,%u,%u,%u,%u,%u,%u\n";
    static const char kCpuRow[] BUS_RO_CONST =
        "cpu%u mhz=%u inst=%llu cyc=%llu l2_miss=%llu l3_miss=%llu llcc_miss=%llu ipm=%u,%u,%u amu=%u setups=%u samples=%llu sample_ns=%llu\n";
    static const char kMonitorRow[] BUS_RO_CONST = "%s %u min=%u\n";
    static const char kNames[2][5] BUS_RO_CONST = {"llcc", "ddr"};
    IOLockLock(gVotes);
    size_t n = (size_t)snprintf(out, capacity, kHead, gMode, gActive, gSampleNs / 1000000, gMemlatUpdates, gFastPath, gLlccPmu != nullptr,
                                gHints, gBoost, gReleased, gHot, gStats.sends, gStats.fails);
    const auto &v = gDcvs.vote;
    if (n < capacity)
        n += (size_t)snprintf(out + n, capacity - n, kVotes, v[FUXI_DCVS_L3][FUXI_VOTER_MEMLAT].ib, v[FUXI_DCVS_L3][FUXI_VOTER_BWMON_LLCC].ib,
                              gSlowSent[FUXI_DCVS_L3].ib, gFastWant[1], v[FUXI_DCVS_LLCC][FUXI_VOTER_BWMON_LLCC].ib, v[FUXI_DCVS_LLCC][FUXI_VOTER_BWMON_LLCC].ab,
                              gFastSent[1].ib, gSlowSent[FUXI_DCVS_LLCC].ib, gFastWant[0], v[FUXI_DCVS_DDR][FUXI_VOTER_BWMON_DDR].ib,
                              v[FUXI_DCVS_DDR][FUXI_VOTER_BWMON_DDR].ab, gFastSent[0].ib, gSlowSent[FUXI_DCVS_DDR].ib, v[FUXI_DCVS_DDRQOS][FUXI_VOTER_MEMLAT].ib,
                              gSlowSent[FUXI_DCVS_DDRQOS].ib);
    for (unsigned i = 0; i < kMonitors && n < capacity; ++i) {
        Monitor &m = gMonitor[i];
        n += (size_t)snprintf(out + n, capacity - n, kMon, kNames[i], m.started, m.attach, m.interrupts, m.spurious, m.decisions, m.hw.last_mbps,
                              m.hw.last_req_mbps, m.highest, m.hw.last_zone, m.hw.up_wake_mbps, m.hw.down_wake_mbps, m.hw.hist_max_mbps, m.hw.hyst_mbps,
                              m.hw.hyst_en, m.hw.min_khz, m.hw.max_khz, m.zone[0], m.zone[1], m.zone[2], m.zone[3], m.zone[4], m.zone[5], m.zone[6]);
        m.highest = 0;
    }
    for (unsigned c = 0; c < FUXI_CPUS_ALL && n < capacity; ++c) {
        const fuxi_memlat_cpu &s = gMemlat.cpu[c];
        const CpuCounters &k = gCpu[c];
        n += (size_t)snprintf(out + n, capacity - n, kCpuRow, c, s.mhz, s.curr.inst, s.curr.cyc, s.curr.miss[FUXI_MISS_L2], s.curr.miss[FUXI_MISS_L3],
                              s.curr.miss[FUXI_MISS_LLCC], s.ipm[FUXI_MISS_L2], s.ipm[FUXI_MISS_L3], s.ipm[FUXI_MISS_LLCC], k.amu, k.setups, k.samples,
                              k.samples ? toNs(k.abs) / k.samples : 0);
    }
    for (unsigned i = 0; i < FUXI_MEMLAT_MONITORS && n < capacity; ++i)
        n += (size_t)snprintf(out + n, capacity - n, kMonitorRow, fuxi_memlat_monitors[i].name, gMemlat.cur_khz[i], gMemlat.min_khz[i]);
    IOLockUnlock(gVotes);
    return n < capacity ? n + 1 : capacity;
}
