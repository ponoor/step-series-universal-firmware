// perfStats.cpp

#include <string.h>
#include "perfStats.h"
#include "utils.h"
#include "watchdog.h"

PerfStats perfStats;

void perfStatsReset()
{
    memset(&perfStats, 0, sizeof(perfStats));
}

static void printStat(const char *name, const PerfStat &stat)
{
    uint32_t avg = stat.count ? (uint32_t)(stat.sumUs / stat.count) : 0;
    dbgPrint("%-14s max %6lu us  avg %6lu us  n %lu\n", name,
             (unsigned long)stat.maxUs, (unsigned long)avg, (unsigned long)stat.count);
}

void perfStatsPrint()
{
    PerfStats s = perfStats; // snapshot, then reset
    perfStatsReset();
    printStat("loop", s.loop);
    printStat("oscReceive", s.oscReceive);
    printStat("updateServo", s.updateServo);
    printStat("checkStatus", s.checkStatus);
    printStat("servoInterval", s.servoInterval);
    printStat("serialReceive", s.serialReceive);
    printStat("serialSend", s.serialSend);
    dbgPrint("oscSlowPath    %lu\n", (unsigned long)s.oscSlowPathCount);
    dbgPrint("oscNotMatched  %lu\n", (unsigned long)s.oscNotMatchedCount);
    dbgPrint("slotLate       %lu\n", (unsigned long)s.slotLateCount);
    dbgPrint("reportClockRealign %lu\n", (unsigned long)s.reportClockRealignCount);
    dbgPrint("udpSendFailed  %lu\n", (unsigned long)s.udpSendFailedCount);
    dbgPrint("udpSendDropped %lu\n", (unsigned long)s.udpSendDroppedCount);
    dbgPrint("arpResolve     %lu\n", (unsigned long)s.arpResolveCount);
    dbgPrint("arpProbe       %lu\n", (unsigned long)s.arpProbeCount);
    dbgPrint("arpProbeFailed %lu\n", (unsigned long)s.arpProbeFailedCount);
    dbgPrint("arpResolved    %lu\n", (unsigned long)s.arpResolvedCount);
    dbgPrint("arpTimeout     %lu\n", (unsigned long)s.arpTimeoutCount);
    dbgPrint("arpDestIpSent  %lu\n", (unsigned long)s.arpDestIpSentCount);
    dbgPrint("arpDropped     %lu\n", (unsigned long)s.arpDroppedCount);
    dbgPrint("serialDropped  %lu\n", (unsigned long)s.serialDroppedCount);
#ifdef HIL_PROBE
    uint32_t gapUs, gapFrom, gapTo;
    watchdogGapTake(gapUs, gapFrom, gapTo);
    dbgPrint("wdtGapMax      %lu us  from 0x%08lX to 0x%08lX\n", (unsigned long)gapUs,
             (unsigned long)gapFrom, (unsigned long)gapTo);
#endif
}
