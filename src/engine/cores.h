#pragma once
// The cores this program may run on (2026-11-25): the ones the system lets it use, not every core the machine has.
// The same on an ordinary desktop; under a limit (a container, a test held to 4 cores like a low-end machine) the
// standard count still said all of them, so the work started a thread for every core and they took turns.
#include <algorithm>
#include <cstdlib>
#include <cstring>
#include <thread>
#ifdef __linux__
#include <sched.h>
#endif

namespace omamake {

inline int usableCores() {
    static const int n = [] {
#ifdef __linux__
        cpu_set_t set;
        if (sched_getaffinity(0, sizeof set, &set) == 0 && CPU_COUNT(&set) > 0)
            return CPU_COUNT(&set);
#endif
        return std::max(1, int(std::thread::hardware_concurrency()));
    }();
    return n;
}

// The cores model work spreads over: all but one on 4 or more (owner, 2026-11-25: tune for an Intel N200, 4 cores).
// Held to 4 cores, Done made ahead on all 4 left the window and its drawing taking turns with it: frames of 200 to
// 275 ms that took 4 ms to draw. On 10 cores it made little difference. Test only: OMAMAKE_CPU_TEST=allcores, every one.
inline int workCores() {
    static const int n = [] {
        const char *t = std::getenv("OMAMAKE_CPU_TEST");
        const int all = usableCores();
        return all >= 4 && !(t && std::strstr(t, "allcores")) ? all - 1 : all;
    }();
    return n;
}

// How much slower than the reference the processor measured at the first-start check (machinecheck.h): 1 = as fast or
// faster, up to 4. Long Heavy steps' time limits grow by it (owner, 2026-11-25: Thread's 60 s ran out on Done for 22
// shafts about half the time on the N200 stand-in). Set once in main(), before any work.
inline double &machineSlowness() {
    static double s = 1;
    return s;
}

// The Lite engine running in low-power mode (machinecheck.h; owner, 2026-11-25): what is drawn while viewing and
// editing may be lighter than the model's own geometry (sketch curves sized to the screen, document.cpp
// `screenSized`). Viewing and editing only: an export will be worked out again in full from every value the person
// entered (sketches, Extrude, Chamfer, Fillet, Thread...) as a true solid with real curves, matched against what the
// Heavy engine (OpenCascade) makes, with the view paused to give the export the whole machine (planned). Never true
// with the Heavy engine or on a full-power machine. Set once in main(), before any work.
inline bool &liteLowPower() {
    static bool on = false;
    return on;
}

}   // namespace omamake
