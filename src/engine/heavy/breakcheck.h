// GB-089: OpenCascade's Boolean asks this, through its progress range, whether to stop. The memory guard's stop
// (every job), the job's cancel flag (a newer preview's, set on the one it replaces) or the starting thread's
// StopScope deadline (copied here: the Boolean may ask from its own threads).
#pragma once

#include <chrono>
#include <Message_ProgressIndicator.hxx>
#include <Message_ProgressRange.hxx>
#include "engine/stop.h"

namespace omamake {

class BreakCheck : public Message_ProgressIndicator {
public:
    BreakCheck() : m_deadline(omamake::stopDeadline()), m_cancel(omamake::cancelFlag()) {}
    Standard_Boolean UserBreak() override {
        return omamake::memoryStopRequested() || omamake::quitStopRequested() || (m_cancel && m_cancel->load()) || std::chrono::steady_clock::now() > m_deadline;
    }
    void Show(const Message_ProgressScope &, const Standard_Boolean) override {}
private:
    std::chrono::steady_clock::time_point m_deadline;
    omamake::CancelFlag m_cancel;   // copied: the Boolean may ask from its own threads
};

} // namespace omamake
