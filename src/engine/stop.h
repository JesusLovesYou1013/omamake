#pragma once
// Stopping long engine work (GB-089, 2026-11-16).
//
// Two reasons a job is stopped part way:
//  - time: Extrude's automatic second try with Fuzzy profile has a limit (kFuzzySeconds in document.cpp). The worker
//    doing it opens a StopScope with that many seconds; OpenCascade's Boolean is asked through its progress range
//    (Message_ProgressIndicator::UserBreak, heavyengine.cpp BreakCheck) and between its own steps (stopAsked()), so
//    it gives up, the extrude puts everything back and says why.
//  - memory: the memory guard (src/document/recovery.cpp) found the system's free memory under its limit while heavy
//    work ran. Every job then stops (stopAsked() is true on every thread); once they've ended and memory is back the
//    window stays open and says so, else OmaMake closes itself, after saving.
// HeavyScope marks a worker's heavy work, so the guard watches only while some runs.
#include <atomic>
#include <chrono>
#include <memory>

namespace omamake {

// The work on this thread should stop: the memory guard asked, or this thread's StopScope ran out of time.
bool stopAsked();
// Why this thread was asked to stop, for the log ("" when it wasn't): never silent.
const char *stopWhy();
// Asked by the memory guard (every job stops; the window then closes).
void requestMemoryStop();
bool memoryStopRequested();
// The window is closing (owner, 2026-12-02: closed while Done was still working, the program crashed as its parts went
// with a worker still using them): every job stops as for memory, and the window waits for them before it goes.
void requestQuitStop();
bool quitStopRequested();
// The memory stop lifted (owner, 2026-11-21: "force stop the operation, and give a large toast ... instead of fully
// closing"): the stopped jobs have ended and memory is back, so work may run again.
void clearMemoryStop();
// What the engine keeps to be quick next time (Thread's tools and pieces) let go: called by the memory guard once the
// stopped jobs have ended. Defined in heavyengine.cpp.
void dropEngineCaches();
// Freed memory handed back to the system where a big step ends (malloc_trim; a few ms). OMAMAKE_KEEP_FREED (test
// only) turns it off; OMAMAKE_THREAD_STAGES logs each. Defined in heavyengine.cpp.
void giveMemoryBack(const char *after);
// The deadline of this thread's innermost StopScope (time_point::max(): none). A Boolean's break check takes a copy,
// as OpenCascade may ask it from its own threads.
std::chrono::steady_clock::time_point stopDeadline();

// A job dropped before it's done (a preview made out of date by the next click, owner 2026-11-20: picking 24 holes one
// by one, each preview waited for the last to finish, over 10 s): its owner sets the flag, the work on the thread that
// holds it in a CancelScope stops as it would for time (stopAsked(), and OpenCascade's Boolean through its break check).
using CancelFlag = std::shared_ptr<std::atomic_bool>;
CancelFlag cancelFlag();   // this thread's (null: none)
class CancelScope {
public:
    explicit CancelScope(CancelFlag flag);
    ~CancelScope();
    CancelScope(const CancelScope &) = delete;
    CancelScope &operator=(const CancelScope &) = delete;
private:
    CancelFlag m_was;
};

// This thread's stop (its deadline and cancel flag) carried onto a helper thread doing part of its work (Thread's
// pieces each on a core of their own, 2026-11-20): taken on the thread that owns the work, opened on the helper.
class StopCarry {
public:
    StopCarry();                       // this thread's, taken
    class Scope {                      // ... and held on a helper thread
    public:
        explicit Scope(const StopCarry &carry);
        ~Scope();
        Scope(const Scope &) = delete;
        Scope &operator=(const Scope &) = delete;
    private:
        std::chrono::steady_clock::time_point m_was;
        CancelFlag m_wasCancel;
    };
private:
    std::chrono::steady_clock::time_point m_deadline;
    CancelFlag m_cancel;
};

// A step already made once, made again (an opened file's background rebuild, the steps after a Timeline edit; owner,
// 2026-11-22: a 22-shaft thread made in 45 s ran past its 60 s limit when the opened file was built again, and no
// step of that file could be changed): while one is held on this thread, a StopScope sets no time limit. The memory
// guard and a cancel still stop the work.
bool noTimeLimit();   // one is held on this thread (to carry it onto a worker)
class NoTimeLimitScope {
public:
    explicit NoTimeLimitScope(bool on = true);
    ~NoTimeLimitScope();
    NoTimeLimitScope(const NoTimeLimitScope &) = delete;
    NoTimeLimitScope &operator=(const NoTimeLimitScope &) = delete;
private:
    bool m_on;
};

class StopScope {
public:
    explicit StopScope(double seconds);
    ~StopScope();
    StopScope(const StopScope &) = delete;
    StopScope &operator=(const StopScope &) = delete;
    // This scope's time ran out (checked when asked).
    bool timedOut() const;
private:
    std::chrono::steady_clock::time_point m_was, m_deadline;
};

// Heavy work running on this thread (an extrude, import, fit, rebuild, preview's solid): counted while it lasts.
class HeavyScope {
public:
    HeavyScope();
    ~HeavyScope();
    HeavyScope(const HeavyScope &) = delete;
    HeavyScope &operator=(const HeavyScope &) = delete;
};
int heavyCount();

} // namespace omamake
