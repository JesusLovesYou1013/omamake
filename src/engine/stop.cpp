#include "engine/stop.h"


namespace omamake {

namespace {
std::atomic_bool g_memoryStop{false};
std::atomic_bool g_quitStop{false};
std::atomic_int g_heavy{0};
thread_local std::chrono::steady_clock::time_point t_deadline = std::chrono::steady_clock::time_point::max();
thread_local CancelFlag t_cancel;
} // namespace

CancelFlag cancelFlag() { return t_cancel; }
CancelScope::CancelScope(CancelFlag flag) : m_was(t_cancel) { t_cancel = std::move(flag); }
CancelScope::~CancelScope() { t_cancel = m_was; }

StopCarry::StopCarry() : m_deadline(t_deadline), m_cancel(t_cancel) {}
StopCarry::Scope::Scope(const StopCarry &carry) : m_was(t_deadline), m_wasCancel(t_cancel) {
    t_deadline = carry.m_deadline;
    t_cancel = carry.m_cancel;
}
StopCarry::Scope::~Scope() {
    t_deadline = m_was;
    t_cancel = m_wasCancel;
}

bool stopAsked() {
    return g_memoryStop.load(std::memory_order_relaxed) || g_quitStop.load(std::memory_order_relaxed) || (t_cancel && t_cancel->load(std::memory_order_relaxed)) ||
           std::chrono::steady_clock::now() > t_deadline;
}

void requestMemoryStop() { g_memoryStop = true; }
bool memoryStopRequested() { return g_memoryStop.load(); }
void clearMemoryStop() { g_memoryStop = false; }
const char *stopWhy() {
    if (g_memoryStop.load())
        return "the memory guard asked";
    if (g_quitStop.load())
        return "the window is closing";
    if (t_cancel && t_cancel->load())
        return "a newer one replaced it";
    if (std::chrono::steady_clock::now() > t_deadline)
        return "its time limit ran out";
    return "";
}
void requestQuitStop() { g_quitStop = true; }
bool quitStopRequested() { return g_quitStop.load(); }
std::chrono::steady_clock::time_point stopDeadline() { return t_deadline; }

thread_local int t_noTimeLimit = 0;
bool noTimeLimit() { return t_noTimeLimit > 0; }
NoTimeLimitScope::NoTimeLimitScope(bool on) : m_on(on) { if (m_on) ++t_noTimeLimit; }
NoTimeLimitScope::~NoTimeLimitScope() { if (m_on) --t_noTimeLimit; }

StopScope::StopScope(double seconds)
    : m_was(t_deadline),
      m_deadline(t_noTimeLimit > 0 ? std::chrono::steady_clock::time_point::max()
                                   : std::chrono::steady_clock::now() + std::chrono::milliseconds(static_cast<long long>(seconds * 1000))) {
    if (m_deadline < t_deadline)
        t_deadline = m_deadline;
}

StopScope::~StopScope() { t_deadline = m_was; }

bool StopScope::timedOut() const { return std::chrono::steady_clock::now() > m_deadline; }

HeavyScope::HeavyScope() { ++g_heavy; }
HeavyScope::~HeavyScope() { --g_heavy; }
int heavyCount() { return g_heavy.load(); }

} // namespace omamake
