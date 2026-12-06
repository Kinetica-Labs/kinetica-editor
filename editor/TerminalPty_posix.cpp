// TerminalPty on Linux and macOS (TerminalPty.h): a POSIX pseudo-terminal pair, the program on its slave side as a session
// leader, the master side read when it has bytes. The Windows half is TerminalPty_win.cpp.
#include "TerminalPty.h"

#include <QSocketNotifier>

#include <cerrno>
#include <csignal>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <string>
#include <sys/ioctl.h>
#include <sys/wait.h>
#include <termios.h>
#include <unistd.h>
#include <vector>

extern char** environ;

struct TerminalPty::Impl {
    int master = -1;
    pid_t pid = -1;
    QSocketNotifier* notifier = nullptr;
};

TerminalPty::TerminalPty(QObject* parent) : QObject(parent), d_(std::make_unique<Impl>()) {}

TerminalPty::~TerminalPty() {
    if (d_->pid > 0) {
        ::kill(-d_->pid, SIGHUP); // the program and what it started, as a closed terminal does
        if (::waitpid(d_->pid, nullptr, WNOHANG) == 0) ::kill(-d_->pid, SIGKILL), ::waitpid(d_->pid, nullptr, 0);
    }
    if (d_->master >= 0) ::close(d_->master);
}

bool TerminalPty::start(const QString& program, const QStringList& args, const QString& folder, const QStringList& env, int columns, int rows, QString& why) {
    const int master = ::posix_openpt(O_RDWR | O_NOCTTY);
    if (master < 0 || ::grantpt(master) != 0 || ::unlockpt(master) != 0) {
        why = QString("posix_openpt: %1").arg(std::strerror(errno));
        if (master >= 0) ::close(master);
        return false;
    }
    const std::string slave = ::ptsname(master);
    winsize size{};
    size.ws_col = static_cast<unsigned short>(columns), size.ws_row = static_cast<unsigned short>(rows);
    ::ioctl(master, TIOCSWINSZ, &size);
    // Everything the child needs is made before the fork: after it only calls that allocate nothing.
    std::vector<std::string> argStrings{program.toStdString()}, envStrings;
    for (const QString& a : args) argStrings.push_back(a.toStdString());
    for (char** e = environ; *e; ++e) {
        const std::string own(*e);
        bool replaced = false;
        for (const QString& v : env) replaced = replaced || own.rfind(v.section('=', 0, 0).toStdString() + "=", 0) == 0;
        if (!replaced) envStrings.push_back(own);
    }
    for (const QString& v : env) envStrings.push_back(v.toStdString());
    std::vector<char*> argv, envp;
    for (std::string& s : argStrings) argv.push_back(s.data());
    for (std::string& s : envStrings) envp.push_back(s.data());
    argv.push_back(nullptr), envp.push_back(nullptr);
    const std::string where = folder.toStdString();
    const pid_t pid = ::fork();
    if (pid < 0) {
        why = QString("fork: %1").arg(std::strerror(errno));
        ::close(master);
        return false;
    }
    if (pid == 0) {
        ::setsid();
        const int fd = ::open(slave.c_str(), O_RDWR);
        if (fd < 0) ::_exit(126);
        ::ioctl(fd, TIOCSCTTY, 0);
        ::dup2(fd, 0), ::dup2(fd, 1), ::dup2(fd, 2);
        if (fd > 2) ::close(fd);
        ::close(master);
        if (!where.empty() && ::chdir(where.c_str()) != 0) {}
        environ = envp.data();
        ::execvp(argv[0], argv.data());
        ::_exit(127);
    }
    ::fcntl(master, F_SETFL, ::fcntl(master, F_GETFL) | O_NONBLOCK);
    d_->master = master, d_->pid = pid;
    d_->notifier = new QSocketNotifier(master, QSocketNotifier::Read, this);
    connect(d_->notifier, &QSocketNotifier::activated, this, [this] {
        char buffer[16384];
        for (;;) {
            const ssize_t n = ::read(d_->master, buffer, sizeof buffer);
            if (n > 0) {
                emit output(QByteArray(buffer, int(n)));
                continue;
            }
            if (n < 0 && (errno == EAGAIN || errno == EINTR)) return;
            d_->notifier->setEnabled(false); // the slave side is closed: the program has ended
            int status = 0;
            ::waitpid(d_->pid, &status, 0);
            d_->pid = -1;
            emit finished(WIFEXITED(status) ? WEXITSTATUS(status) : 128 + WTERMSIG(status));
            return;
        }
    });
    return true;
}

void TerminalPty::write(const QByteArray& bytes) {
    for (qsizetype done = 0; d_->master >= 0 && done < bytes.size();) {
        const ssize_t n = ::write(d_->master, bytes.constData() + done, size_t(bytes.size() - done));
        if (n > 0) done += n;
        else if (errno != EAGAIN && errno != EINTR) return;
    }
}

void TerminalPty::resize(int columns, int rows) {
    if (d_->master < 0) return;
    winsize size{};
    size.ws_col = static_cast<unsigned short>(columns), size.ws_row = static_cast<unsigned short>(rows);
    ::ioctl(d_->master, TIOCSWINSZ, &size); // the program gets SIGWINCH and draws again
}
