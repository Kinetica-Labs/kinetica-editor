// The window's pictures, asked for by a person: File ▸ Скриншот (the view as it is, without the editor's marks, the whole window), the traced picture with its size
// and rays, and the stereo camera's pair the «Стерео» panel saves. Each asks where the file goes and then calls the operation a script or an agent calls
// (view_screenshot, sensor_frame): the menu and the API are one.
#include "MainWindow.h"
#include "EditorOps.h"
#include "UiLanguage.h"

#include <QComboBox>
#include <QDateTime>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDir>
#include <QFile>
#include <QFileDialog>
#include <QFileInfo>
#include <QFormLayout>
#include <QLabel>
#include <QMenu>
#include <QSettings>
#include <QStatusBar>

#include <algorithm>

namespace {

QString stamp() { return QDateTime::currentDateTime().toString("yyyyMMdd_hhmmss"); }

// Where a person wants a PNG: the dialog's answer, `.png` added when the name has no suffix (a picture is not saved without one), empty when cancelled.
QString askPng(QWidget* parent, const QString& title, const QString& name) {
    const QString path = QFileDialog::getSaveFileName(parent, title, name, "PNG (*.png)");
    return path.isEmpty() || !QFileInfo(path).suffix().isEmpty() ? path : path + ".png";
}

} // namespace

// File ▸ Скриншот ▸ three kinds of one picture; Ctrl+P is the first, as it was.
void MainWindow::addScreenshotActions(QMenu* file) {
    QMenu* menu = file->addMenu(uiText("Kinetica", "Скриншот"));
    menu->setObjectName("screenshotMenu");
    const auto add = [&](const char* name, const char* label, const char* tip, QJsonObject how) {
        QAction* action = menu->addAction(label);
        action->setObjectName(name);
        action->setToolTip(tip);
        connect(action, &QAction::triggered, this, [this, how, title = QString(label).remove(QChar(0x2026))] { screenshot(how, title); });
        return action;
    };
    add("screenshotView", uiText("Kinetica", "Вид как на экране…"), uiText("Kinetica", "3D-вид с метками, надписями и гизмо, как он сейчас стоит"), {})
        ->setShortcut(QKeySequence("Ctrl+P"));
    add("screenshotCamera", uiText("Kinetica", "Вид без меток…"),
        uiText("Kinetica", "3D-вид без меток редактора, гизмо и плашек; сетка пола и сама сцена остаются"), {{"clean", true}, {"marks", false}});
    add("screenshotWindow", uiText("Kinetica", "Окно целиком…"), uiText("Kinetica", "Всё окно: панели, графики, секвенсор"), {{"window", true}});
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
    QSettings settings;
    QDialog dialog(this);
    dialog.setObjectName("tracedDialog");
    dialog.setWindowTitle(uiText("Kinetica", "Снимок «точно»"));
    auto* form = new QFormLayout(&dialog);
    auto* width = new QComboBox(&dialog);
    width->setObjectName("tracedWidth");
    for (const int w : {1280, 1920, 3840}) width->addItem(QString("%1 px").arg(w), w);
    auto* rays = new QComboBox(&dialog);
    rays->setObjectName("tracedRays");
    rays->addItem(uiText("Kinetica", "Черновик: 8 лучей на пиксель"), 8);
    rays->addItem(uiText("Kinetica", "Обычное: 32 луча"), 32);
    rays->addItem(uiText("Kinetica", "Чистое: 128 лучей"), 128);
    width->setCurrentIndex(std::max(0, width->findData(settings.value("traced/width", 1920))));
    rays->setCurrentIndex(std::max(0, rays->findData(settings.value("traced/rays", 32))));
    form->addRow(uiText("Kinetica", "Ширина:"), width);
    form->addRow(uiText("Kinetica", "Качество:"), rays);
    auto* hint = new QLabel(uiText("Kinetica", "Лучи считаются на потоках пула, окно не ждёт. Чем шире и чище снимок, тем дольше счёт."), &dialog);
    hint->setWordWrap(true);
    form->addRow(hint);
    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dialog);
    connect(buttons, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
    connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
    form->addRow(buttons);
    if (dialog.exec() != QDialog::Accepted) return;
    settings.setValue("traced/width", width->currentData());
    settings.setValue("traced/rays", rays->currentData());
    const QString path = askPng(this, uiText("Kinetica", "Снимок «точно»"), QString("traced_%1.png").arg(stamp()));
    if (path.isEmpty()) return;
    statusBar()->showMessage(uiText("Kinetica", "Считаю снимок «точно»…"));
    ops_->run("view_screenshot", {{"traced", true}, {"file", path}, {"width", width->currentData().toInt()}, {"samples", rays->currentData().toInt()}},
              [this](const QJsonObject& r) {
                  statusBar()->showMessage(r.value("ok").toBool() ? QString(uiText("Kinetica", "Снимок готов за %1 с: %2")).arg(r.value("seconds").toDouble(), 0, 'f', 1).arg(r.value("file").toString())
                                                                  : r.value("error").toString(), 15000);
              }, "ui");
}

// The «Стерео» panel's «Сохранить кадр…»: the camera's left and right pictures under one name a person gives; the focal length and baseline go to the status line.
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
