// TerminalPty on Windows (TerminalPty.h): not there yet - its pseudo-console (ConPTY) is the next step; start says so in
// words, and the terminal shows them. The POSIX half is TerminalPty_posix.cpp.
#include "TerminalPty.h"

#include "UiLanguage.h"

struct TerminalPty::Impl {};

TerminalPty::TerminalPty(QObject* parent) : QObject(parent), d_(std::make_unique<Impl>()) {}
TerminalPty::~TerminalPty() = default;

bool TerminalPty::start(const QString&, const QStringList&, const QString&, const QStringList&, int, int, QString& why) {
    why = uiText("Kinetica", "Терминал на Windows ещё не готов: псевдоконсоль ConPTY - следующий шаг");
    return false;
}

void TerminalPty::write(const QByteArray&) {}
void TerminalPty::resize(int, int) {}
