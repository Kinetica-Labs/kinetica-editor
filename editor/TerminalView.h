#pragma once
// A terminal in the window (the bottom panel's «Терминал»): a program on a pseudo-terminal (TerminalPty.h) - a shell, and in it
// whatever a person runs, an agent's command line too -, its screen kept by libvterm (extern/libvterm) and drawn as a grid of
// cells with their colours; keys go to the program, the editor's shortcuts stay out while it has the keyboard; lines that
// scroll off the top are kept and the wheel goes back to them. The dock and the shell it runs: MainWindowTerminal.cpp.
#include <QByteArray>
#include <QColor>
#include <QFont>
#include <QWidget>

#include <deque>

struct VTerm;
struct VTermScreen;
class TerminalPty;

class TerminalView : public QWidget {
    Q_OBJECT
public:
    explicit TerminalView(QWidget* parent = nullptr);
    ~TerminalView() override;

    // Runs program in folder with env over this process's; false: it did not start - why is also on the screen.
    bool start(const QString& program, const QStringList& args, const QString& folder, const QStringList& env, QString& why);
    bool running() const { return running_; }
    int exitCode() const { return exitCode_; } // -1 while it runs
    QString text() const;                      // the screen as lines of text, its bottom blanks trimmed
    QColor foregroundAt(int row, int column) const;

signals:
    void finished(int exitCode);
    void restartAsked(); // Enter after the program has ended

protected:
    bool event(QEvent* e) override;
    void paintEvent(QPaintEvent*) override;
    void resizeEvent(QResizeEvent*) override;
    void keyPressEvent(QKeyEvent* e) override;
    void wheelEvent(QWheelEvent* e) override;
    bool focusNextPrevChild(bool) override { return false; } // Tab is the program's: completion in a shell

private:
    friend struct TerminalCallbacks;
    void feed(const QByteArray& bytes);
    void say(const QString& line); // the terminal's own words, dimmed, on its screen

    VTerm* vt_ = nullptr;
    VTermScreen* screen_ = nullptr;
    TerminalPty* pty_ = nullptr;
    QFont font_;
    int cellWidth_ = 8, cellHeight_ = 16, rows_ = 24, columns_ = 80;
    int cursorRow_ = 0, cursorColumn_ = 0;
    bool cursorVisible_ = true, running_ = false;
    int exitCode_ = -1;
    std::deque<QByteArray> history_; // lines scrolled off the top, the newest last: their libvterm cells as bytes
    int back_ = 0;                                     // how many lines of history the view shows above the screen
};
