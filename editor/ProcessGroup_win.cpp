// A plugin's group on Windows (ProcessGroup.h): a job object holding the plugin and what it starts - killed as one, and
// ended by the system when the editor's handle to it closes, however the editor ends.
#include "ProcessGroup.h"

#include <QProcess>
#include <QVariant>

#include <windows.h>

namespace processgroup {

void lead(QProcess& p) {
    HANDLE job = ::CreateJobObjectW(nullptr, nullptr);
    if (!job) return;
    JOBOBJECT_EXTENDED_LIMIT_INFORMATION limits{};
    limits.BasicLimitInformation.LimitFlags = JOB_OBJECT_LIMIT_KILL_ON_JOB_CLOSE;
    ::SetInformationJobObject(job, JobObjectExtendedLimitInformation, &limits, sizeof limits);
    p.setProperty("keJob", QVariant::fromValue(quintptr(job)));
    QObject::connect(&p, &QProcess::started, &p, [&p, job] {
        if (HANDLE child = ::OpenProcess(PROCESS_SET_QUOTA | PROCESS_TERMINATE, FALSE, DWORD(p.processId()))) {
            ::AssignProcessToJobObject(job, child);
            ::CloseHandle(child);
        }
    });
    QObject::connect(&p, &QObject::destroyed, [job] { ::CloseHandle(job); }); // closed: what is still in it ends
}

void end(QProcess& p, bool hard) {
    if (!hard) return p.terminate();
    if (const quintptr job = p.property("keJob").value<quintptr>()) ::TerminateJobObject(HANDLE(job), 1);
    p.kill();
}

} // namespace processgroup
