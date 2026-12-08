// The window's pictures, asked for by a person: File ▸ Скриншот (the view as it is, without the editor's marks, the whole window), the traced picture with its size
// and rays, the animation into numbered pictures, and the stereo camera's pair the «Стерео» panel saves. Each asks what it needs and then calls the operation a script or an
// agent calls (view_screenshot, sequence_render, sensor_frame): the menu and the API are one.
#include "MainWindow.h"
#include "AnimationRender.h"
#include "EditorOps.h"
#include "Icons.h"
#include "NumberField.h"
#include "SceneBuilder.h"
#include "UiLanguage.h"
#include "scene/Animation.h"

#include <QCheckBox>
#include <QComboBox>
#include <QDateTime>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDir>
#include <QFile>
#include <QFileDialog>
#include <QFileInfo>
#include <QFormLayout>
#include <QHBoxLayout>
#include <QLabel>
#include <QLineEdit>
#include <QMenu>
#include <QMessageBox>
#include <QProgressDialog>
#include <QPushButton>
#include <QSettings>
#include <QStandardPaths>
#include <QStatusBar>

#include <algorithm>

namespace {

QString stamp() { return QDateTime::currentDateTime().toString("yyyyMMdd_hhmmss"); }

// Where a person wants a PNG: the dialog's answer, `.png` added when the name has no suffix (a picture is not saved without one), empty when cancelled.
QString askPng(QWidget* parent, const QString& title, const QString& name) {
    const QString path = QFileDialog::getSaveFileName(parent, title, name, "PNG (*.png)");
    return path.isEmpty() || !QFileInfo(path).suffix().isEmpty() ? path : path + ".png";
}

// The two choices of a traced picture - how wide, how many rays a pixel - as two boxes of a form, remembered between runs.
struct TracedChoice {
    QComboBox *width, *rays;
    TracedChoice(QFormLayout* form, QWidget* parent) : width(new QComboBox(parent)), rays(new QComboBox(parent)) {
        const QSettings settings;
        width->setObjectName("tracedWidth");
        for (const int w : {1280, 1920, 3840}) width->addItem(QString("%1 px").arg(w), w);
        rays->setObjectName("tracedRays");
        rays->addItem(uiText("Kinetica", "Черновик: 8 лучей на пиксель"), 8);
        rays->addItem(uiText("Kinetica", "Обычное: 32 луча"), 32);
        rays->addItem(uiText("Kinetica", "Чистое: 128 лучей"), 128);
        width->setCurrentIndex(std::max(0, width->findData(settings.value("traced/width", 1920))));
        rays->setCurrentIndex(std::max(0, rays->findData(settings.value("traced/rays", 32))));
        form->addRow(uiText("Kinetica", "Ширина:"), width);
        form->addRow(uiText("Kinetica", "Качество:"), rays);
    }
    void remember() const {
        QSettings settings;
        settings.setValue("traced/width", width->currentData());
        settings.setValue("traced/rays", rays->currentData());
    }
};

// A time left, in words: «2 ч 10 мин», «5 мин», «40 с».
QString spoken(double seconds) {
    const int s = int(seconds + 0.5);
    return s >= 3600 ? QString(uiText("Kinetica", "%1 ч %2 мин")).arg(s / 3600).arg(s % 3600 / 60)
         : s >= 60   ? QString(uiText("Kinetica", "%1 мин")).arg(s / 60)
                     : QString(uiText("Kinetica", "%1 с")).arg(s);
}

} // namespace

// File ▸ Скриншот ▸ three kinds of one picture; Ctrl+P is the first, as it was.
void MainWindow::addScreenshotActions(QMenu* file) {
    QMenu* menu = file->addMenu(uiText("Kinetica", "Скриншот"));
    menu->setObjectName("screenshotMenu");
    const auto add = [&](const char* name, const char* picture, const char* label, const char* tip, QJsonObject how) { // `picture`: data/icons/render/<picture>.svg
        QAction* action = menu->addAction(svgIcon(QString("render/") + picture, 16), label);
        action->setObjectName(name);
        action->setToolTip(tip);
        connect(action, &QAction::triggered, this, [this, how, title = QString(label).remove(QChar(0x2026))] { screenshot(how, title); });
        return action;
    };
    add("screenshotView", "screenshot-view", uiText("Kinetica", "Вид как на экране…"), uiText("Kinetica", "3D-вид с метками, надписями и гизмо, как он сейчас стоит"), {})
        ->setShortcut(QKeySequence("Ctrl+P"));
    add("screenshotCamera", "screenshot-clean", uiText("Kinetica", "Вид без меток…"),
        uiText("Kinetica", "3D-вид без меток редактора, гизмо и плашек; сетка пола и сама сцена остаются"), {{"clean", true}, {"marks", false}});
    add("screenshotWindow", "screenshot-window", uiText("Kinetica", "Окно целиком…"), uiText("Kinetica", "Всё окно: панели, графики, секвенсор"), {{"window", true}});
}

// The picture of `how` (view_screenshot's arguments): taken at once - a scene that runs does not move on while the dialog is open - and put where a person names.
void MainWindow::screenshot(QJsonObject how, const QString& title) {
    const QString taken = QDir::temp().filePath(QString("kinetica-shot-%1.png").arg(stamp()));
    how.insert("file", taken);
    ops_->run("view_screenshot", how, [this, title, taken](const QJsonObject& r) {
        if (!r.value("ok").toBool()) return void(statusBar()->showMessage(r.value("error").toString(), 6000));
        const QString path = askPng(this, title, QString("kinetica_%1.png").arg(stamp()));
        if (!path.isEmpty()) QFile::remove(path), QFile::copy(taken, path), statusBar()->showMessage(QString(uiText("Kinetica", "Сохранено: ")) + path, 6000);
        QFile::remove(taken);
    }, "ui");
}

// «Снимок «точно»…»: how wide and how clean (rays a pixel), then where; the count of rays is the time it takes.
void MainWindow::tracedPicture() {
    QDialog dialog(this);
    dialog.setObjectName("tracedDialog");
    dialog.setWindowTitle(uiText("Kinetica", "Снимок «точно»"));
    auto* form = new QFormLayout(&dialog);
    const TracedChoice traced(form, &dialog);
    auto* hint = new QLabel(uiText("Kinetica", "Лучи считаются на потоках пула, окно не ждёт. Чем шире и чище снимок, тем дольше счёт."), &dialog);
    hint->setWordWrap(true);
    form->addRow(hint);
    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dialog);
    connect(buttons, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
    connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
    form->addRow(buttons);
    if (dialog.exec() != QDialog::Accepted) return;
    traced.remember();
    const QString path = askPng(this, uiText("Kinetica", "Снимок «точно»"), QString("traced_%1.png").arg(stamp()));
    if (path.isEmpty()) return;
    statusBar()->showMessage(uiText("Kinetica", "Считаю снимок «точно»…"));
    ops_->run("view_screenshot", {{"traced", true}, {"file", path}, {"width", traced.width->currentData().toInt()}, {"samples", traced.rays->currentData().toInt()}},
              [this](const QJsonObject& r) {
                  statusBar()->showMessage(r.value("ok").toBool() ? QString(uiText("Kinetica", "Снимок готов за %1 с: %2")).arg(r.value("seconds").toDouble(), 0, 'f', 1).arg(r.value("file").toString())
                                                                  : r.value("error").toString(), 15000);
              }, "ui");
}

// «Анимация…»: the active sequence into numbered pictures. A dialog asks what sequence_render needs; the job's progress is a dialog that blocks edits meanwhile and has «Отмена».
void MainWindow::animationRender() {
    const ke::SequenceObject* q = ke::activeSequence(builder_->graph());
    if (!q || q->tracks.empty())
        return void(QMessageBox::information(this, uiText("Kinetica", "Анимация"), uiText("Kinetica", "Нужна секвенция с ключами: поставьте их в «Секвенсоре»")));
    const double length = double(q->length());
    const QString name = QString::fromStdString(q->name);
    QSettings settings;
    QDialog dialog(this);
    dialog.setObjectName("animationDialog");
    dialog.setWindowTitle(uiText("Kinetica", "Анимация"));
    auto* form = new QFormLayout(&dialog);
    auto* folder = new QLineEdit(settings.value("render/folder", QStandardPaths::writableLocation(QStandardPaths::MoviesLocation) + "/kinetica-frames").toString(), &dialog);
    folder->setObjectName("animationFolder");
    auto* browse = new QPushButton(uiText("Kinetica", "Выбрать…"), &dialog);
    connect(browse, &QPushButton::clicked, &dialog, [&] {
        const QString chosen = QFileDialog::getExistingDirectory(&dialog, uiText("Kinetica", "Папка кадров"), folder->text());
        if (!chosen.isEmpty()) folder->setText(chosen);
    });
    auto* where = new QHBoxLayout;
    where->addWidget(folder, 1);
    where->addWidget(browse);
    form->addRow(uiText("Kinetica", "Папка:"), where);
    auto* method = new QComboBox(&dialog);
    method->setObjectName("animationMethod");
    method->addItem(uiText("Kinetica", "Лучами: точно, долго"), true);
    method->addItem(uiText("Kinetica", "Как в окне: быстро, размером вида"), false);
    method->setCurrentIndex(settings.value("render/traced", true).toBool() ? 0 : 1);
    form->addRow(uiText("Kinetica", "Способ:"), method);
    const TracedChoice traced(form, &dialog);
    const auto tracedOnly = [&] { traced.width->setEnabled(method->currentData().toBool()), traced.rays->setEnabled(method->currentData().toBool()); };
    connect(method, &QComboBox::currentIndexChanged, &dialog, tracedOnly);
    tracedOnly();
    auto* fps = new NumberField(&dialog);
    fps->setDecimals(0);
    fps->setObjectName("animationFps");
    fps->setRange(1, 120);
    fps->setValue(settings.value("render/fps", 30).toInt());
    form->addRow(uiText("Kinetica", "Кадров в секунду:"), fps);
    auto* resume = new QCheckBox(uiText("Kinetica", "Не считать заново кадры, которые уже есть в папке"), &dialog);
    resume->setObjectName("animationResume");
    form->addRow(resume);
    auto* count = new QLabel(&dialog);
    count->setWordWrap(true);
    const auto recount = [&] { count->setText(QString(uiText("Kinetica", "Секвенция «%1»: %2 с, %3 кадров. Лучами это секунды и минуты на кадр.")).arg(name).arg(length, 0, 'f', 1).arg(int(length * fps->value() + 1e-9) + 1)); };
    connect(fps, &QDoubleSpinBox::valueChanged, &dialog, recount);
    recount();
    form->addRow(count);
    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dialog);
    connect(buttons, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
    connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
    form->addRow(buttons);
    if (dialog.exec() != QDialog::Accepted) return;
    traced.remember();
    settings.setValue("render/folder", folder->text()), settings.setValue("render/traced", method->currentData()), settings.setValue("render/fps", int(std::lround(fps->value())));
    QString failed;
    int total = 0;
    ops_->run("sequence_render", {{"folder", folder->text()}, {"traced", method->currentData().toBool()}, {"width", traced.width->currentData().toInt()},
                                  {"samples", traced.rays->currentData().toInt()}, {"fps", int(std::lround(fps->value()))}, {"resume", resume->isChecked()}},
              [&](const QJsonObject& r) { r.value("ok").toBool() ? void(total = r.value("total").toInt()) : void(failed = r.value("error").toString()); }, "ui");
    if (!failed.isEmpty()) return void(QMessageBox::warning(this, uiText("Kinetica", "Анимация"), failed));
    auto* progress = new QProgressDialog(uiText("Kinetica", "Считаю кадры…"), uiText("Kinetica", "Отмена"), 0, total, this);
    progress->setObjectName("animationProgress");
    progress->setWindowTitle(uiText("Kinetica", "Анимация"));
    progress->setWindowModality(Qt::WindowModal); // nothing is edited while the scene is led through its time
    progress->setAttribute(Qt::WA_DeleteOnClose);
    progress->setAutoClose(false), progress->setAutoReset(false), progress->setMinimumDuration(0);
    AnimationRender* job = ops_->animationRender();
    connect(job, &AnimationRender::progress, progress, [progress](int done, int all, double left) {
        progress->setMaximum(all), progress->setValue(done);
        progress->setLabelText(QString(uiText("Kinetica", "Кадр %1 из %2")).arg(done).arg(all) + (left >= 0 ? QString(uiText("Kinetica", " · осталось примерно %1")).arg(spoken(left)) : QString()));
    });
    connect(progress, &QProgressDialog::canceled, job, &AnimationRender::cancel);
    connect(job, &AnimationRender::finished, progress, [this, job, progress](bool ok, const QString& why) {
        disconnect(progress, &QProgressDialog::canceled, job, nullptr);
        progress->close();
        statusBar()->showMessage(ok ? QString(uiText("Kinetica", "Анимация готова: %1 кадров в %2")).arg(job->done()).arg(job->folder())
                                    : why == "cancelled" ? QString(uiText("Kinetica", "Анимация остановлена: готово %1 из %2 кадров")).arg(job->done()).arg(job->total()) : why, 30000);
    });
    progress->show();
}

// The «Стерео» panel's «Сохранить кадр…': the camera's left and right pictures under one name a person gives; the focal length and baseline go to the status line.
void MainWindow::saveStereoFrame(int sensor) {
    const QString path = QFileDialog::getSaveFileName(this, uiText("Kinetica", "Кадр стереокамеры"), QString("kinetica_stereo_%1").arg(stamp()), "PNG (*.png)");
    if (path.isEmpty()) return;
    const QString base = QFileInfo(path).suffix().compare("png", Qt::CaseInsensitive) == 0 ? path.chopped(4) : path;
    ops_->run("sensor_frame", {{"sensor", sensor}, {"file", base}}, [this, base](const QJsonObject& r) {
        statusBar()->showMessage(r.value("ok").toBool() ? QString(uiText("Kinetica", "Сохранено: %3_left.png и %3_right.png; фокус %1 px, база %2 см"))
                                                              .arg(r.value("focal_px").toDouble(), 0, 'f', 1).arg(r.value("baseline_m").toDouble() * 100, 0, 'f', 1).arg(base) // the path last: a %2 in it stays
                                                        : r.value("error").toString(), 30000);
    }, "ui");
}
