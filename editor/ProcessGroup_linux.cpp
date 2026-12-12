// A plugin's process group on Linux (ProcessGroup.h): as on any POSIX system, and the plugin is told to end when the editor
// is gone however it went (PR_SET_PDEATHSIG) - a window killed or crashed left its plugins and their Nav2 running.
#include "ProcessGroup.h"

#include <QProcess>

#include <csignal>
#include <sys/prctl.h>
#include <unistd.h>

namespace processgroup {

void lead(QProcess& p) {
    const pid_t editor = ::getpid();
    p.setChildProcessModifier([editor] {
        ::setpgid(0, 0);
        ::prctl(PR_SET_PDEATHSIG, SIGTERM);
        if (::getppid() != editor) ::raise(SIGTERM); // the editor went between the fork and the prctl
    });
}

void end(QProcess& p, bool hard) {
    const qint64 pid = p.processId();
    if (pid > 0 && ::kill(-pid_t(pid), hard ? SIGKILL : SIGTERM) == 0) return; // the group: its leader's id, negative
    if (hard) p.kill(); // no group to signal (it never became one): the process itself
    else p.terminate();
}

} // namespace processgroup
