// The "Смотрю через" list in the corner of the 3D view (see CameraPicker.h).
#include "CameraPicker.h"
#include "UiLanguage.h"

#include "Icons.h"

#include <QComboBox>
#include <QFrame>
#include <QHBoxLayout>

// Where the list sits in the view: on the scene name's line (its baseline y 24), a gap after the name.
static constexpr int kGap = 12, kTop = 9;

CameraPicker::CameraPicker(QWidget* view) : QObject(view) {
    // 1. A bare holder on top of the view: the list alone, small and flat as a viewport's menu in Unreal - the view is what
    //    one looks at, the list only names whose eye it is (its tooltip says what it does).
    frame_ = new QFrame(view);
    frame_->setObjectName("cameraPicker");
    auto* row = new QHBoxLayout(frame_);
    row->setContentsMargins(0, 0, 0, 0);

    // 2. The list itself.
    list_ = new QComboBox;
    list_->setObjectName("cameraPickerList");
    list_->setToolTip(uiText("Kinetica", "Через чей глаз показан вид: свободная камера редактора или одна из камер сцены. "
                      "Esc — назад к виду редактора"));
    list_->setCursor(Qt::PointingHandCursor);
    list_->setSizeAdjustPolicy(QComboBox::AdjustToContents);
    row->addWidget(list_);

    // 3. A pick from the user (not a refill from the scene) asks to look through that camera.
    connect(list_, &QComboBox::activated, this, [this](int index) {
        if (!filling_) emit chosen(list_->itemData(index).toUInt());
    });

    standBeside(100);
    showCameras({}, 0);
}

void CameraPicker::showCameras(const std::vector<Choice>& cameras, uint32_t current) {
    filling_ = true;
    // 1. Refill the list only when the scene's cameras changed (a move of the view does not).
    if (cameras != shown_ || list_->count() == 0) {
        list_->clear();
        list_->addItem(sceneIcon(SceneIcon::Camera, 14), uiText("Kinetica", "Вид редактора"), 0u);
        for (const Choice& c : cameras) list_->addItem(sceneIcon(SceneIcon::Camera, 14), c.name, c.cameraId);
        shown_ = cameras;
    }
    // 2. Point at the camera the view looks through now.
    const int at = list_->findData(current);
    list_->setCurrentIndex(at >= 0 ? at : 0);
    frame_->setVisible(!retired_ && (!cameras.empty() || current != 0)); // nothing to look through: not in the way
    frame_->adjustSize();
    filling_ = false;
}

void CameraPicker::standBeside(int x) { frame_->move(x + kGap, kTop); }
