// A number of the window (NumberField.cpp): one class for every number field - typed, dragged, read with a unit, said
// when refused. The inspector's rows are built with it in InspectorWidgets; nothing else of the window handles numbers.
#pragma once

#include <QDoubleSpinBox>

#include <optional>

class QApplication;

// What a person does with it, as world practice taught (a colour grader's and a 3D package's fields):
//   - drag with the button held: up or right more, a step per 4 pixels, Shift a tenth, Ctrl ten; one undo step;
//   - click: the whole number is selected (at the release, as an address bar does) - what is typed replaces it;
//   - type a number with a unit - «7 cm», «90 мм», «90 deg», «500 g» - read in the field's own; '.' or ',' alike;
//   - a unit not its own or a number past its range is said at the field, the old number kept - never dropped silently;
//   - the wheel over it without the keyboard scrolls the panel under it, it does not turn the number;
//   - Escape while typing puts the number back and leaves the field - the selection of the scene stays.
class NumberField : public QDoubleSpinBox {
    Q_OBJECT
public:
    explicit NumberField(QWidget* parent = nullptr);

    // The unit it is in: its suffix, else its row's label after the last ", " («Где, м» - «м»); empty: none known.
    QString unit() const;
    // A typed text in its own unit; none, with the reason in refusal, for a foreign unit or a number past its range.
    std::optional<double> read(const QString& typed, QString* refusal) const;

    QValidator::State validate(QString& input, int& pos) const override;
    double valueFromText(const QString& text) const override;
    void fixup(QString& input) const override;

    // The window's one rule a field cannot see by itself: a press anywhere else, or a shortcut, applies what was typed in
    // the field that has the keyboard (an inactive window - the unattended editor's - sends no focus-out to it).
    static void applyOnPressElsewhere(QApplication& app);

protected:
    bool event(QEvent* e) override;                     // Escape is the field's while it has the keyboard, not the window's
    void keyPressEvent(QKeyEvent* e) override;          // Escape: the number it held back, the keyboard to the window
    bool eventFilter(QObject* to, QEvent* e) override; // its own line edit: the drag, the select on click
    void focusInEvent(QFocusEvent* e) override;
    void focusOutEvent(QFocusEvent* e) override;
    void wheelEvent(QWheelEvent* e) override;

private:
    QString body(QString text) const; // without its prefix and suffix
    bool selectOnRelease_ = false;    // the press gave it the keyboard: the click selects the number when it ends
    bool pressed_ = false, dragging_ = false;
    QPoint last_;
    double travelled_ = 0; // pixels along up-or-right since the last whole step
};
