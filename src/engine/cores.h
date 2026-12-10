#pragma once
// The cores this program may run on (2026-11-25): the ones the system lets it use, not every core the machine has.
// The same on an ordinary desktop; under a limit (a container, a test held to 4 cores like a low-end machine) the
// standard count still said all of them, so the work started a thread for every core and they took turns.
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <vector>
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

// One unit of the processor test (machinecheck.cpp's score and cpuScoreNow below count the same work).
inline double cpuWorkUnit(int round) {
    static thread_local std::vector<double> v(4096, 1.0);
    double sum = 0;
    for (std::size_t i = 0; i < v.size(); ++i) {
        v[i] = std::sqrt(v[i] * 0.5 + double(i) * 1e-3 + double(round));
        sum += v[i];
    }
    return sum;
}

// The processor score the first-start check measured or remembered (work units a ms, every usable core busy); 0 when
// unknown. Set once in main(), before any work.
inline double &machineCpuScore() {
    static double s = 0;
    return s;
}

// The same score measured now (about 0.1 s at full speed): the best of two tries on every usable core, each half the
// first-start check's own try (a tenth of it read 40 % low: threads still starting up).
inline double cpuScoreNow() {
    const int cores = usableCores();
    constexpr int kUnits = 1250;   // half the first-start check's try
    double best = 0;
    for (int attempt = 0; attempt < 2; ++attempt) {
        std::vector<std::thread> threads;
        std::vector<double> sums(std::size_t(cores), 0.0);
        const auto t0 = std::chrono::steady_clock::now();
        for (int c = 0; c < cores; ++c)
            threads.emplace_back([&sums, c] { for (int r = 0; r < kUnits; ++r) sums[std::size_t(c)] += cpuWorkUnit(r); });
        for (std::thread &t : threads)
            t.join();
        const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
        if (ms > 0 && sums[0] > 0)
            best = std::max(best, double(cores * kUnits) / ms);
    }
    return best;
}

// How much longer a long step's time limit is now: slower than the reference machine (machineSlowness), or slower than
// this machine's own first-start score right now (owner, 2026-12-02: on battery in Windows' energy saving the VM ran at
// a third of its speed and a 22-shaft thread stopped at its 60 s; "we would want this to be able to account for that").
// 1 to 4.
inline double timeLimitScale(double *now = nullptr) {
    double scale = machineSlowness();
    const double was = machineCpuScore();
    if (was > 0) {
        // Measured again at most every 10 s (a preview asks on every change; one measure costs about 0.1 s).
        static std::atomic<long long> lastAt{0};
        static std::atomic<double> last{0};
        const long long nowMs = std::chrono::duration_cast<std::chrono::milliseconds>(
                                    std::chrono::steady_clock::now().time_since_epoch()).count();
        if (last.load() <= 0 || nowMs - lastAt.load() > 10000) {
            last = cpuScoreNow();
            lastAt = nowMs;
        }
        const double score = last.load();
        if (now)
            *now = score;
        if (score > 0)
            scale = std::max(scale, std::clamp(was / score, 1.0, 4.0));
    }
    return scale;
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
