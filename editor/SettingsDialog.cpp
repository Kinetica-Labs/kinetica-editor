// The settings window (SettingsDialog.h): built from the settings table, each field named setting_<key> ('/' as '_') for the
// self-test and the agent's pointer; a change is settings_set from the hand ("ui" in the journal).
#include "SettingsDialog.h"

#include "EditorOps.h"
#include "Settings.h"
#include "UiLanguage.h"

#include <QAction>
#include <QCheckBox>
#include <QComboBox>
#include <QDialogButtonBox>
#include <QFileDialog>
#include <QFormLayout>
#include <QHBoxLayout>
#include <QJsonObject>
#include <QLabel>
#include <QLineEdit>
#include <QListWidget>
#include <QPointer>
#include <QSpinBox>
#include <QStackedWidget>
#include <QPushButton>
#include <QToolButton>
#include <QVBoxLayout>

namespace {

QString fieldName(const char* key) { return "setting_" + QString(key).replace('/', '_'); }

} // namespace

SettingsDialog::SettingsDialog(EditorOps& ops, QWidget* parent) : QDialog(parent), ops_(ops) {
    setObjectName("settingsDialog");
    setWindowTitle(uiText("Kinetica", "Настройки"));
    resize(820, 480);
    auto* sections = new QListWidget(this);
    sections->setObjectName("settingsSections");
    sections->setFixedWidth(190);
    sections->setStyleSheet("QListWidget { border: none; background: #1f232a; padding: 6px; font-size: 14px; }"
                            "QListWidget::item { padding: 9px 10px; border-radius: 6px; }"
                            "QListWidget::item:selected { background: #2f4a73; color: white; }");
    auto* pages = new QStackedWidget(this);
    QStringList order;
    for (const SettingSpec& s : settingSpecs())
        if (!order.contains(s.section)) order << s.section;
    for (const QString& section : order) {
        sections->addItem(uiText("Kinetica", section.toUtf8().constData()));
        pages->addWidget(page(section));
    }
    connect(sections, &QListWidget::currentRowChanged, pages, &QStackedWidget::setCurrentIndex);
    sections->setCurrentRow(0);
    auto* row = new QHBoxLayout;
    row->addWidget(sections);
    row->addWidget(pages, 1);
    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Close, this);
    connect(buttons, &QDialogButtonBox::rejected, this, &QDialog::close);
    auto* layout = new QVBoxLayout(this);
    layout->addLayout(row, 1);
    auto* note = new QLabel(uiText("Kinetica", "Изменения сохраняются сразу. Пути сборки получают «Терминал» и сборка игр."), this);
    note->setStyleSheet("color: #9aa3b2;");
    layout->addWidget(note);
    layout->addWidget(buttons);
}

QWidget* SettingsDialog::page(const QString& section) {
    auto* page = new QWidget(this);
    auto* column = new QVBoxLayout(page);
    column->setContentsMargins(18, 8, 12, 8);
    auto* title = new QLabel(uiText("Kinetica", section.toUtf8().constData()), page);
    title->setStyleSheet("font-size: 18px; font-weight: 600; padding-bottom: 8px;");
    column->addWidget(title);
    auto* form = new QFormLayout;
    form->setLabelAlignment(Qt::AlignRight | Qt::AlignVCenter);
    form->setFieldGrowthPolicy(QFormLayout::AllNonFixedFieldsGrow);
    form->setHorizontalSpacing(14), form->setVerticalSpacing(12);
    column->addLayout(form);
    column->addStretch(1);
    const auto set = [this](const char* key, const QJsonValue& value, QLabel* mark) {
        ops_.run("settings_set", {{"key", key}, {"value", value}}, [mark](const QJsonObject& r) {
            if (!mark) return;
            const bool found = r.value("found").toBool(true);
            mark->setText(found ? "✓" : "✗");
            mark->setStyleSheet(found ? "color: #4ade80;" : "color: #f87171;");
            mark->setToolTip(found ? uiText("Kinetica", "Папка найдена") : uiText("Kinetica", "Такой папки нет"));
        }, "ui");
    };
    for (const SettingSpec& s : settingSpecs()) {
        if (section != s.section) continue;
        QWidget* field = nullptr;
        const QVariant value = settingValue(s);
        switch (s.kind) {
        case SettingSpec::Kind::Bool: {
            auto* box = new QCheckBox(page);
            box->setChecked(value.toBool());
            connect(box, &QCheckBox::toggled, this, [set, s](bool on) { set(s.key, on, nullptr); });
            field = box;
            break;
        }
        case SettingSpec::Kind::Choice: {
            auto* list = new QComboBox(page);
            for (const QString& c : s.choices) list->addItem(c == "ru" ? "Русский" : c == "en" ? "English" : c, c);
            list->setCurrentIndex(std::max(0, list->findData(value.toString())));
            QPushButton* again = nullptr;
            if (QString(s.key) == "ui/language") { // kept now, the window opens in it when asked: an arrow key over the list once restarted it
                again = new QPushButton(uiText("Kinetica", "Перезапустить сейчас"), page);
                again->setObjectName("settingsRestart");
                again->setVisible(false);
                connect(again, &QPushButton::clicked, this, [this, list] {
                    if (auto* act = parentWidget()->findChild<QAction*>("language_" + list->currentData().toString())) act->trigger();
                });
            }
            connect(list, &QComboBox::activated, this, [list, set, s, again] {
                set(s.key, list->currentData().toString(), nullptr);
                if (again) again->setVisible(list->currentData().toString() != UiLanguage::active());
            });
            if (again) {
                auto* holder = new QWidget(page);
                auto* row = new QHBoxLayout(holder);
                row->setContentsMargins(0, 0, 0, 0);
                row->addWidget(list, 1);
                row->addWidget(again);
                list->setObjectName(fieldName(s.key));
                field = holder;
            } else {
                field = list;
            }
            break;
        }
        case SettingSpec::Kind::Int: {
            auto* spin = new QSpinBox(page);
            spin->setRange(s.least, s.most);
            spin->setValue(value.toInt());
            spin->setKeyboardTracking(false);
            connect(spin, &QSpinBox::valueChanged, this, [set, s](int n) { set(s.key, n, nullptr); });
            field = spin;
            break;
        }
        case SettingSpec::Kind::Text:
        case SettingSpec::Kind::Folder: {
            auto* line = new QLineEdit(value.toString(), page);
            auto* holder = new QWidget(page);
            auto* row = new QHBoxLayout(holder);
            row->setContentsMargins(0, 0, 0, 0);
            row->addWidget(line, 1);
            QLabel* mark = nullptr;
            if (s.kind == SettingSpec::Kind::Folder) {
                auto* pick = new QToolButton(holder);
                pick->setText("…");
                pick->setObjectName(fieldName(s.key) + "_pick");
                row->addWidget(pick);
                if (!s.made) { // a folder the editor makes when it writes there is not looked for
                    mark = new QLabel(holder);
                    mark->setObjectName(fieldName(s.key) + "_found");
                    mark->setFixedWidth(16);
                    row->addWidget(mark);
                }
                connect(pick, &QToolButton::clicked, this, [this, line, s] {
                    const QString chosen = QFileDialog::getExistingDirectory(this, uiText("Kinetica", s.label), line->text());
                    if (!chosen.isEmpty()) line->setText(chosen), emit line->editingFinished();
                });
                if (mark) {
                    const bool found = settingFound(s);
                    mark->setText(found ? "✓" : "✗");
                    mark->setStyleSheet(found ? "color: #4ade80;" : "color: #f87171;");
                }
            }
            line->setObjectName(fieldName(s.key));
            connect(line, &QLineEdit::editingFinished, this, [set, s, line, mark] { set(s.key, line->text(), mark); });
            field = holder;
            break;
        }
        }
        if (s.kind != SettingSpec::Kind::Text && s.kind != SettingSpec::Kind::Folder && field->objectName().isEmpty()) field->setObjectName(fieldName(s.key));
        QString tip = uiText("Kinetica", s.help);
        if (*s.env) tip += "\n" + QString(uiText("Kinetica", "Переменная среды: %1")).arg(s.env);
        if (s.restart) tip += "\n" + QString(uiText("Kinetica", "Действует со следующего запуска"));
        field->setToolTip(tip);
        auto* label = new QLabel(uiText("Kinetica", s.label), page);
        label->setToolTip(tip);
        form->addRow(label, field);
    }
    return page;
}

void SettingsDialog::open(EditorOps& ops, QWidget* parent) {
    static QPointer<SettingsDialog> one;
    int section = 0;
    if (one) section = one->findChild<QListWidget*>("settingsSections")->currentRow(), one->deleteLater(); // made again: the values as they are now (settings_set may have changed them)
    one = new SettingsDialog(ops, parent);
    one->setAttribute(Qt::WA_DeleteOnClose);
    one->findChild<QListWidget*>("settingsSections")->setCurrentRow(section);
    one->show(), one->raise(), one->activateWindow();
}
