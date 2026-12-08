#pragma once
// A pseudo-terminal: a program run as if at a terminal - its own screen size, colours and keys - its output read as bytes.
// The platform's half is TerminalPty_posix.cpp or TerminalPty_win.cpp (CMake builds the one); TerminalView draws the screen.
#include <QObject>
#include <QStringList>

#include <memory>

class TerminalPty : public QObject {
    Q_OBJECT
public:
    explicit TerminalPty(QObject* parent = nullptr);
    ~TerminalPty() override; // the program gets a hangup, as when a terminal's window closes

    // Runs program with args in folder, with env ("NAME=value") over this process's environment, on a screen of columns x
    // rows; false and why when it did not start.
    bool start(const QString& program, const QStringList& args, const QString& folder, const QStringList& env, int columns, int rows, QString& why);
    void write(const QByteArray& bytes);
    void resize(int columns, int rows);

signals:
    void output(const QByteArray& bytes);
    void finished(int exitCode);

private:
    struct Impl;
    std::unique_ptr<Impl> d_;
};
