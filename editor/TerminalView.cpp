// TerminalView (TerminalView.h): libvterm's screen of a program on a pseudo-terminal, drawn and typed into.
#include "TerminalView.h"

#include "TerminalPty.h"
#include "UiLanguage.h"

#include <QApplication>
#include <QClipboard>
#include <QFontDatabase>
#include <QKeyEvent>
#include <QPainter>

#include <vterm.h>

namespace {
constexpr int kHistory = 5000; // lines kept above the screen
const QColor kBackground(24, 25, 30), kForeground(214, 218, 226), kDim(130, 136, 150), kCursor(230, 180, 80);
} // namespace

// libvterm's calls back into the view: what changed, where the cursor is, lines scrolled off the top.
struct TerminalCallbacks {
    static int damage(VTermRect, void* user) { return static_cast<TerminalView*>(user)->update(), 1; }
    static int moveCursor(VTermPos pos, VTermPos, int visible, void* user) {
        auto* v = static_cast<TerminalView*>(user);
        v->cursorRow_ = pos.row, v->cursorColumn_ = pos.col, v->cursorVisible_ = visible != 0;
        return v->update(), 1;
    }
    static int property(VTermProp prop, VTermValue* value, void* user) {
        auto* v = static_cast<TerminalView*>(user);
        if (prop == VTERM_PROP_CURSORVISIBLE) v->cursorVisible_ = value->boolean;
        return 1;
    }
    static int pushLine(int columns, const VTermScreenCell* cells, void* user) {
        auto* v = static_cast<TerminalView*>(user);
        v->history_.emplace_back(reinterpret_cast<const char*>(cells), int(sizeof(VTermScreenCell)) * columns);
        if (int(v->history_.size()) > kHistory) v->history_.pop_front();
        if (v->back_ > 0) v->back_ = std::min(v->back_ + 1, int(v->history_.size())); // what is read stays where it is
        return 1;
    }
    static int clearHistory(void* user) {
        auto* v = static_cast<TerminalView*>(user);
        v->history_.clear(), v->back_ = 0;
        return 1;
    }
    static void output(const char* bytes, size_t length, void* user) {
        if (auto* pty = static_cast<TerminalView*>(user)->pty_) pty->write(QByteArray(bytes, int(length)));
    }
};

namespace {
const VTermScreenCallbacks kCallbacks = [] {
    VTermScreenCallbacks c{};
    c.damage = TerminalCallbacks::damage, c.movecursor = TerminalCallbacks::moveCursor, c.settermprop = TerminalCallbacks::property;
    c.sb_pushline = TerminalCallbacks::pushLine, c.sb_clear = TerminalCallbacks::clearHistory;
    return c;
}();
} // namespace

TerminalView::TerminalView(QWidget* parent) : QWidget(parent), font_(QFontDatabase::systemFont(QFontDatabase::FixedFont)) {
    setObjectName("terminalView");
    setFocusPolicy(Qt::StrongFocus);
    setAttribute(Qt::WA_InputMethodEnabled); // it takes text, as a line edit does: the window's letter keys (T of a pult) leave it its keys
    setAttribute(Qt::WA_OpaquePaintEvent);
    setMinimumSize(120, 60);
    const QFontMetrics m(font_);
    cellWidth_ = std::max(1, m.horizontalAdvance('M')), cellHeight_ = std::max(1, m.height());
    vt_ = vterm_new(rows_, columns_);
    vterm_set_utf8(vt_, 1);
    vterm_output_set_callback(vt_, &TerminalCallbacks::output, this);
    screen_ = vterm_obtain_screen(vt_);
    vterm_screen_set_callbacks(screen_, &kCallbacks, this);
    vterm_screen_set_damage_merge(screen_, VTERM_DAMAGE_SCROLL);
    vterm_screen_enable_altscreen(screen_, 1);
    vterm_screen_reset(screen_, 1);
}

TerminalView::~TerminalView() {
    delete pty_, pty_ = nullptr; // before the screen it writes to
    vterm_free(vt_);
}

bool TerminalView::start(const QString& program, const QStringList& args, const QString& folder, const QStringList& env, QString& why) {
    delete pty_;
    pty_ = new TerminalPty(this);
    connect(pty_, &TerminalPty::output, this, &TerminalView::feed);
    connect(pty_, &TerminalPty::finished, this, [this](int code) {
        running_ = false, exitCode_ = code;
        say(QString(uiText("Kinetica", "[процесс завершён, код %1 - Enter: новый]")).arg(code));
        emit finished(code);
    });
    exitCode_ = -1;
    running_ = pty_->start(program, args, folder, QStringList(env) << "TERM=xterm-256color" << "COLORTERM=truecolor", columns_, rows_, why);
    if (!running_) say(why);
    return running_;
}

void TerminalView::feed(const QByteArray& bytes) {
    vterm_input_write(vt_, bytes.constData(), size_t(bytes.size()));
    back_ = 0; // new output brings the view down to it
    update();
}

void TerminalView::say(const QString& line) { feed(("\r\n\x1b[2m" + line + "\x1b[0m\r\n").toUtf8()); }

namespace {
QColor colour(const VTermScreen* screen, const VTermColor& given, bool foreground) {
    if (foreground ? VTERM_COLOR_IS_DEFAULT_FG(&given) : VTERM_COLOR_IS_DEFAULT_BG(&given)) return foreground ? kForeground : kBackground;
    VTermColor c = given;
    vterm_screen_convert_color_to_rgb(screen, &c);
    return QColor(c.rgb.red, c.rgb.green, c.rgb.blue);
}
} // namespace

QString TerminalView::text() const {
    QStringList lines;
    for (int row = 0; row < rows_; ++row) {
        QString line;
        for (int column = 0; column < columns_; ++column) {
            VTermScreenCell cell;
            if (!vterm_screen_get_cell(screen_, VTermPos{row, column}, &cell) || cell.width == 0) continue;
            line += cell.chars[0] ? QString::fromUcs4(reinterpret_cast<const char32_t*>(cell.chars), 1) : QString(" ");
        }
        while (line.endsWith(' ')) line.chop(1);
        lines << line;
    }
    while (!lines.isEmpty() && lines.last().isEmpty()) lines.removeLast();
    return lines.join('\n');
}

QColor TerminalView::foregroundAt(int row, int column) const {
    VTermScreenCell cell;
    return vterm_screen_get_cell(screen_, VTermPos{row, column}, &cell) ? colour(screen_, cell.fg, true) : QColor();
}

void TerminalView::paintEvent(QPaintEvent*) {
    QPainter p(this);
    p.fillRect(rect(), kBackground);
    p.setFont(font_);
    const int ascent = QFontMetrics(font_).ascent(), shown = std::min(back_, int(history_.size()));
    for (int line = 0; line < rows_; ++line) {
        const int y = line * cellHeight_;
        const QByteArray* oldBytes = line < shown ? &history_[history_.size() - size_t(shown) + size_t(line)] : nullptr;
        const auto* old = oldBytes ? reinterpret_cast<const VTermScreenCell*>(oldBytes->constData()) : nullptr;
        const int oldColumns = oldBytes ? int(oldBytes->size() / int(sizeof(VTermScreenCell))) : 0;
        for (int column = 0; column < columns_; ++column) {
            VTermScreenCell cell{};
            if (old) {
                if (column >= oldColumns) break;
                cell = old[column];
            } else if (!vterm_screen_get_cell(screen_, VTermPos{line - shown, column}, &cell)) continue;
            if (cell.width == 0) continue; // the right half of a wide character
            QColor fg = colour(screen_, cell.fg, true), bg = colour(screen_, cell.bg, false);
            if (cell.attrs.reverse) std::swap(fg, bg);
            const QRect box(column * cellWidth_, y, cellWidth_ * std::max<int>(1, cell.width), cellHeight_);
            if (bg != kBackground) p.fillRect(box, bg);
            const bool cursorHere = !old && hasFocus() && cursorVisible_ && line - shown == cursorRow_ && column == cursorColumn_;
            if (cursorHere) p.fillRect(box, kCursor), fg = kBackground;
            if (!cell.chars[0] || cell.chars[0] == ' ') continue;
            QFont f = font_;
            f.setBold(cell.attrs.bold), f.setItalic(cell.attrs.italic), f.setUnderline(cell.attrs.underline);
            p.setFont(f);
            p.setPen(fg);
            int count = 0;
            while (count < VTERM_MAX_CHARS_PER_CELL && cell.chars[count]) ++count;
            p.drawText(box.x(), y + ascent, QString::fromUcs4(reinterpret_cast<const char32_t*>(cell.chars), count));
        }
    }
    if (!hasFocus() && running_) { // where to click to type: the cursor as an outline
        p.setPen(kDim);
        p.drawRect(cursorColumn_ * cellWidth_, (cursorRow_ + shown) * cellHeight_, cellWidth_ - 1, cellHeight_ - 1);
    }
}

void TerminalView::resizeEvent(QResizeEvent*) {
    rows_ = std::max(2, height() / cellHeight_), columns_ = std::max(10, width() / cellWidth_);
    vterm_set_size(vt_, rows_, columns_);
    if (pty_) pty_->resize(columns_, rows_);
}

// While it has the keyboard every key is the program's: the editor's shortcuts (Space - Пуск, Delete, Ctrl+Z) stay out.
bool TerminalView::event(QEvent* e) {
    if (e->type() == QEvent::ShortcutOverride) return e->accept(), true;
    if (e->type() == QEvent::FocusIn || e->type() == QEvent::FocusOut) update();
    return QWidget::event(e);
}

void TerminalView::keyPressEvent(QKeyEvent* e) {
    const Qt::KeyboardModifiers m = e->modifiers();
    if (!running_) { // ended: Enter runs it again (the dock's job)
        if (e->key() == Qt::Key_Return || e->key() == Qt::Key_Enter) emit restartAsked();
        return;
    }
    if (m == (Qt::ControlModifier | Qt::ShiftModifier) && e->key() == Qt::Key_V) { // paste, as terminals do
        vterm_keyboard_start_paste(vt_);
        for (const uint c : QApplication::clipboard()->text().toUcs4()) vterm_keyboard_unichar(vt_, c, VTERM_MOD_NONE);
        vterm_keyboard_end_paste(vt_);
        return;
    }
    int mod = VTERM_MOD_NONE;
    if (m & Qt::ShiftModifier) mod |= VTERM_MOD_SHIFT;
    if (m & Qt::AltModifier) mod |= VTERM_MOD_ALT;
    if (m & Qt::ControlModifier) mod |= VTERM_MOD_CTRL;
    static const std::pair<int, VTermKey> keys[] = {
        {Qt::Key_Return, VTERM_KEY_ENTER}, {Qt::Key_Enter, VTERM_KEY_ENTER}, {Qt::Key_Tab, VTERM_KEY_TAB}, {Qt::Key_Backtab, VTERM_KEY_TAB},
        {Qt::Key_Backspace, VTERM_KEY_BACKSPACE}, {Qt::Key_Escape, VTERM_KEY_ESCAPE}, {Qt::Key_Up, VTERM_KEY_UP}, {Qt::Key_Down, VTERM_KEY_DOWN},
        {Qt::Key_Left, VTERM_KEY_LEFT}, {Qt::Key_Right, VTERM_KEY_RIGHT}, {Qt::Key_Insert, VTERM_KEY_INS}, {Qt::Key_Delete, VTERM_KEY_DEL},
        {Qt::Key_Home, VTERM_KEY_HOME}, {Qt::Key_End, VTERM_KEY_END}, {Qt::Key_PageUp, VTERM_KEY_PAGEUP}, {Qt::Key_PageDown, VTERM_KEY_PAGEDOWN}};
    for (const auto& [qt, key] : keys)
        if (e->key() == qt) return vterm_keyboard_key(vt_, key, VTermModifier(mod));
    if (e->key() >= Qt::Key_F1 && e->key() <= Qt::Key_F12) return vterm_keyboard_key(vt_, VTermKey(VTERM_KEY_FUNCTION(e->key() - Qt::Key_F1 + 1)), VTermModifier(mod));
    if ((m & Qt::ControlModifier) && e->key() >= Qt::Key_A && e->key() <= Qt::Key_Z) // Ctrl+C, Ctrl+D whatever the layout
        return vterm_keyboard_unichar(vt_, uint32_t('a' + (e->key() - Qt::Key_A)), VTermModifier(mod & ~VTERM_MOD_SHIFT));
    for (const uint c : e->text().toUcs4())
        if (c >= 0x20 && c != 0x7f) vterm_keyboard_unichar(vt_, c, VTermModifier(mod & ~VTERM_MOD_SHIFT)); // Shift is in the letter
}

void TerminalView::wheelEvent(QWheelEvent* e) {
    back_ = std::clamp(back_ + e->angleDelta().y() / 40, 0, int(history_.size())); // three lines a notch
    update();
}
