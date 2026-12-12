// A plugin's process group where a process can head one (ProcessGroup.h): setpgid in the child, a signal to the group.
#include "ProcessGroup.h"

#include <QProcess>

#include <csignal>
#include <unistd.h>

namespace processgroup {

void lead(QProcess& p) {
    p.setChildProcessModifier([] { ::setpgid(0, 0); });
}

void end(QProcess& p, bool hard) {
    const qint64 pid = p.processId();
    if (pid > 0 && ::kill(-pid_t(pid), hard ? SIGKILL : SIGTERM) == 0) return; // the group: its leader's id, negative
    if (hard) p.kill(); // no group to signal (it never became one): the process itself
    else p.terminate();
}

} // namespace processgroup
