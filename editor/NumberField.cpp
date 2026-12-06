// A number of the window (NumberField.h): typing, dragging and units of every number field.
#include "NumberField.h"
#include "UiLanguage.h"

#include <QApplication>
#include <QFormLayout>
#include <QKeyEvent>
#include <QLabel>
#include <QLineEdit>
#include <QMouseEvent>
#include <QRegularExpression>
#include <QTimer>
#include <QToolTip>

#include <algorithm>
#include <cmath>

namespace {

// The words a field takes for its unit, by world practice: metric first, then the inch and the foot of CAD.
struct UnitWord {
    const char* unit;
    const char* words;
    double factor;
};
const UnitWord kWords[] = {
    {"м", "mm мм", 0.001}, {"м", "cm см", 0.01}, {"м", "m м", 1}, {"м", "km км", 1000}, {"м", "in дюйм", 0.0254}, {"м", "ft фут", 0.3048},
    {"°", "° deg град", 1}, {"°", "rad рад", 57.29577951308232},
    {"кг", "g г", 0.001}, {"кг", "kg кг", 1}, {"кг", "t т", 1000},
    {"с", "ms мс", 0.001}, {"с", "s с", 1}, {"с", "min мин", 60}};

constexpr int kPixelsPerStep = 4;

} // namespace

NumberField::NumberField(QWidget* parent) : QDoubleSpinBox(parent) {
    setButtonSymbols(QAbstractSpinBox::NoButtons); // dragged or typed: one look for every number
    setKeyboardTracking(false);                     // «1.5» typed is one edit, not three
    lineEdit()->installEventFilter(this);
    lineEdit()->setCursor(Qt::SizeVerCursor); // «drag me»; typing shows the caret
}

QString NumberField::unit() const {
    if (!suffix().trimmed().isEmpty()) return suffix().trimmed();
    for (const QWidget* w = this; w && w->parentWidget(); w = w->parentWidget()) { // the field, or the row of three it is in
        QList<QFormLayout*> forms = w->parentWidget()->findChildren<QFormLayout*>();
        if (auto* own = qobject_cast<QFormLayout*>(w->parentWidget()->layout())) forms.prepend(own);
        for (QFormLayout* f : forms)
            if (const auto* label = qobject_cast<QLabel*>(f->labelForField(const_cast<QWidget*>(w)))) {
                const int comma = label->text().lastIndexOf(", ");
                return comma < 0 ? QString() : label->text().mid(comma + 2).trimmed();
            }
        if (w != this) break;
    }
    return {};
}

QString NumberField::body(QString text) const {
    if (text.startsWith(prefix())) text.remove(0, prefix().size());
    if (!suffix().isEmpty() && text.endsWith(suffix())) text.chop(suffix().size());
    return text.trimmed();
}

std::optional<double> NumberField::read(const QString& typed, QString* refusal) const {
    static const QRegularExpression number(QString::fromUtf8(R"(^([-+]?\d*[.,]?\d+|[-+]?\d+[.,]?)\s*([\p{L}°]*)\.?$)"));
    const QRegularExpressionMatch m = number.match(body(typed));
    QString why;
    std::optional<double> v;
    if (!m.hasMatch()) why = uiText("Kinetica", "не число");
    else {
        const double n = QString(m.captured(1)).replace(',', '.').toDouble();
        const QString word = m.captured(2).toLower();
        QStringList known;
        for (const UnitWord& u : kWords) {
            if (unit() != QString::fromUtf8(u.unit)) continue;
            const QStringList words = QString::fromUtf8(u.words).split(' ');
            if (!word.isEmpty() && words.contains(word)) v = n * u.factor;
            known << words.first();
        }
        if (word.isEmpty()) v = n;
        if (!v) why = known.isEmpty() ? QString(uiText("Kinetica", "«%1» — поле без единиц, только число")).arg(word)
                                      : QString(uiText("Kinetica", "«%1» — не единица поля (%2): %3")).arg(word, unit(), known.join(", "));
        else if (*v < minimum() || *v > maximum())
            why = QString(uiText("Kinetica", "%1 — вне поля: от %2 до %3")).arg(locale().toString(*v)).arg(locale().toString(minimum())).arg(locale().toString(maximum())), v.reset();
    }
    if (refusal) *refusal = why;
    return v;
}

// Its own numbers as Qt reads them; '.' where the locale writes ','; a number with a unit; and, on the way to Enter, a number
// past the range or a word not yet a unit («90» before «мм» in a field up to 20 m) - the old validator refused both.
QValidator::State NumberField::validate(QString& input, int& pos) const {
    if (QDoubleSpinBox::validate(input, pos) == QValidator::Acceptable) return QValidator::Acceptable;
    if (read(input, nullptr)) return QValidator::Acceptable;
    static const QRegularExpression typing(QString::fromUtf8(R"(^[-+]?\d*[.,]?\d*\s*[\p{L}°]*\.?$)"));
    return typing.match(body(input)).hasMatch() ? QValidator::Intermediate : QValidator::Invalid;
}

double NumberField::valueFromText(const QString& text) const {
    const std::optional<double> v = read(text, nullptr);
    return v ? *v : QDoubleSpinBox::valueFromText(text);
}

// What Enter could not take: said at the field (Qt then puts the old number back).
void NumberField::fixup(QString& input) const {
    QString refusal;
    if (input != specialValueText() && !read(input, &refusal) && !refusal.isEmpty())
        QToolTip::showText(mapToGlobal(QPoint(0, height())), refusal, const_cast<NumberField*>(this), {}, 6000);
}

bool NumberField::event(QEvent* e) {
    if (e->type() == QEvent::ShortcutOverride && static_cast<QKeyEvent*>(e)->key() == Qt::Key_Escape) return e->accept(), true;
    return QDoubleSpinBox::event(e);
}

// A tester pressed Escape to undo what he typed: the window's Escape took the selection, the inspector went empty.
void NumberField::keyPressEvent(QKeyEvent* e) {
    if (e->key() != Qt::Key_Escape) return QDoubleSpinBox::keyPressEvent(e);
    setValue(value()); // the text it shows again, what was typed gone
    clearFocus();
    e->accept();
}

void NumberField::focusInEvent(QFocusEvent* e) {
    QDoubleSpinBox::focusInEvent(e);
    if (e->reason() == Qt::MouseFocusReason) selectOnRelease_ = true;
    lineEdit()->setCursor(Qt::IBeamCursor);
}

void NumberField::focusOutEvent(QFocusEvent* e) {
    QDoubleSpinBox::focusOutEvent(e);
    lineEdit()->setCursor(Qt::SizeVerCursor);
}

void NumberField::wheelEvent(QWheelEvent* e) {
    if (hasFocus()) return QDoubleSpinBox::wheelEvent(e);
    e->ignore(); // the panel under it scrolls: a scrolled panel once turned a width to -299998 under the pointer
}

bool NumberField::eventFilter(QObject* to, QEvent* e) {
    if (to != lineEdit() || !isEnabled() || isReadOnly()) return QDoubleSpinBox::eventFilter(to, e);
    const auto type = e->type();
    if (type != QEvent::MouseButtonPress && type != QEvent::MouseMove && type != QEvent::MouseButtonRelease) return false;
    const auto* m = static_cast<QMouseEvent*>(e);
    if (type == QEvent::MouseButtonPress) {
        // A field already being typed in: its press places the caret. One the press just gave the keyboard to: a drag or a click.
        pressed_ = m->button() == Qt::LeftButton && (!hasFocus() || selectOnRelease_);
        last_ = m->globalPosition().toPoint(), travelled_ = 0, dragging_ = false;
        return false;
    }
    if (!pressed_) return false;
    if (type == QEvent::MouseButtonRelease) {
        pressed_ = false;
        if (std::exchange(dragging_, false)) {
            QApplication::restoreOverrideCursor();
            selectOnRelease_ = false;
            clearFocus(); // the keys go back to the window
            return true;
        }
        if (std::exchange(selectOnRelease_, false) && !lineEdit()->hasSelectedText()) QTimer::singleShot(0, this, [this] { selectAll(); });
        return false;
    }
    if (!(m->buttons() & Qt::LeftButton)) return false;
    const QPoint now = m->globalPosition().toPoint(), d = now - last_;
    if (!dragging_ && std::abs(d.x()) + std::abs(d.y()) < kPixelsPerStep) return false;
    if (!dragging_) dragging_ = true, QApplication::setOverrideCursor(Qt::SizeVerCursor), lineEdit()->deselect();
    last_ = now;
    travelled_ += d.x() - d.y();
    const int steps = int(travelled_ / kPixelsPerStep);
    travelled_ -= steps * kPixelsPerStep;
    if (steps) {
        const double scale = m->modifiers() & Qt::ShiftModifier ? 0.1 : m->modifiers() & Qt::ControlModifier ? 10 : 1;
        const double floor = property("realMinimum").isValid() ? property("realMinimum").toDouble() : minimum(); // a mixed field's own
        const double from = text() == specialValueText() && !specialValueText().isEmpty() ? std::max(floor, 0.0) : value();
        setValue(std::clamp(from + steps * std::max(scale, decimals() ? 0.0 : 1.0) * singleStep(), floor, maximum()));
    }
    return true;
}

void NumberField::applyOnPressElsewhere(QApplication& app) {
    struct Rule : QObject {
        using QObject::QObject;
        bool eventFilter(QObject* to, QEvent* e) override {
            if (e->type() != QEvent::MouseButtonPress && e->type() != QEvent::Shortcut) return false;
            auto* pressed = qobject_cast<QWidget*>(to);
            for (QWidget* focus : {QApplication::focusWidget(), pressed ? pressed->window()->focusWidget() : nullptr})
                if (auto* box = qobject_cast<QAbstractSpinBox*>(focus); box && pressed != box && !box->isAncestorOf(pressed)) box->interpretText();
            return false;
        }
    };
    app.installEventFilter(new Rule(&app));
}
