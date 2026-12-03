// The big bar on top of the window (see MainWindow.h): what you can create (shapes, a model, the
// lights, a camera), then run+record / pause / stop, then what acts on a body (the magnet, a joint, a force, the sensors), then
// undo / redo, and at the right end the text
// buttons Примеры, Лаборатория, Графики. A shape of «Фигура ▾» is drawn
// with the mouse in the view (CreateTool, ViewportTools.h) and made by one call of scene_add.
//
// A narrow window never cuts a word ("Кол...еры"): the bar gives up room step by step instead:
// first the captioned buttons sit closer together, then the
// create buttons drop their captions (the icon and the tooltip stay), then run / step / undo do too,
// then the icons get smaller. fitMainToolbar() picks the first step at which everything fits, on
// every resize of the window.
#include "MainWindow.h"
#include "UiLanguage.h"
#include "JointTool.h"
#include "MagnetController.h"
#include "SurfaceMagnet.h"

#include "EditorOps.h"
#include "Icons.h"
#include "SceneBuilder.h"
#include "Viewport.h"

#include <QAction>
#include <QJsonArray>
#include <QJsonObject>
#include <QLayout>
#include <QActionGroup>
#include <QMenu>
#include <QMenuBar>
#include <QProxyStyle>
#include <QResizeEvent>
#include <QStatusBar>
#include <QToolBar>
#include <QTabWidget>
#include <QDockWidget>
#include <QToolButton>

namespace {

// How a button of the bar looks: `tight` - no minimum width and less padding, `iconOnly` - the
// caption goes too. The button's own style sheet (not a property rule of the window's sheet): setting
// it tells the button that its style changed, so it measures itself again.
void setLook(QToolButton* b, bool tight, bool iconOnly) {
    const Qt::ToolButtonStyle style = iconOnly ? Qt::ToolButtonIconOnly : Qt::ToolButtonTextUnderIcon;
    const QString sheet = tight ? "QToolButton { min-width: 0; padding: 4px 4px; }" : QString();
    if (b->styleSheet() == sheet && b->toolButtonStyle() == style) return;
    b->setStyleSheet(sheet);
    b->setToolButtonStyle(style);
}

} // namespace

void MainWindow::buildMainToolbar() {
    auto* tb = new QToolBar(uiText("Kinetica", "Создать"), this);
    createBar_ = tb;
    tb->setObjectName("createBar");
    tb->setMovable(false);
    tb->setIconSize(QSize(48, 48));
    tb->setToolButtonStyle(Qt::ToolButtonTextUnderIcon);
    addToolBar(Qt::TopToolBarArea, tb);
    std::vector<QAction*> create = shapeCreateActions();
    connect(view_, &Viewport::created, this, &MainWindow::addDrawn);
    auto* modelAct = new QAction(shapeIcon(ke::ShapeKind::Mesh, 48), uiText("Kinetica", "Модель"), this);
    modelAct->setToolTip(uiText("Kinetica", "Модель из файла OBJ / STL: только форма, роль — плитками справа"));
    connect(modelAct, &QAction::triggered, this, &MainWindow::importModel);
    create.push_back(modelAct);
    addShapeButton(tb, create);
    addLightButtons(tb);
    tb->addSeparator();
    const auto addRun = [this, tb](QAction* a) { // a step: «.», Симуляция
        tb->addAction(a);
        runButtons_.push_back(qobject_cast<QToolButton*>(tb->widgetForAction(a)));
    };
    for (QAction* a : {playAct_, recordAct_, pauseAct_, stopAct_}) addRun(a);
    tb->addSeparator(); // what acts on a made body - links it, pushes it, measures it - before undo
    // a link on a face, with a joint; a joint between two shapes that stand (MagnetController)
    for (QAction* a : {magnet_->action(), joint_->action(), surface_->action()}) {
        tb->addAction(a);
        if (auto* b = qobject_cast<QToolButton*>(tb->widgetForAction(a))) {
            if (a->menu()) b->setPopupMode(QToolButton::MenuButtonPopup); // an arrow only where there is a list
            createButtons_.push_back(b); // narrows with the shapes on a narrow window
        }
    }
    addMirrorButton(tb);
    addForceButton(tb);
    addSensorButton(tb);
    tb->addSeparator();
    for (QAction* a : {builder_->undoAction(), builder_->redoAction()}) addRun(a);
    tb->addSeparator();
    addRenderButton(tb);
    auto* spacer = new QWidget;
    spacer->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Preferred);
    tb->addWidget(spacer);
    addCompactButtons(tb);
}

// Compact text buttons at the right end: the examples, the Laboratory, the graphs. They keep their words at every width.
// The world's physics is the inspector's «Мир» tab (Симуляция → Физика мира… opens it); the colliders' wireframes
// are a switch of «Вид» (MainWindow.cpp, buildMenus).
void MainWindow::addCompactButtons(QToolBar* tb) {
    auto compact = [tb](QToolButton* b) {
        b->setObjectName("compactButton");
        b->setToolButtonStyle(Qt::ToolButtonTextOnly);
        tb->addWidget(b);
    };
    auto* samplesButton = new QToolButton;
    samplesButton->setText(uiText("Kinetica", "Примеры"));
    samplesButton->setToolTip(uiText("Kinetica", "Все готовые сцены картинками: UR5e, рука-манипулятор, текстуры… Нажмите — откроется"));
    connect(samplesButton, &QToolButton::clicked, this, &MainWindow::openGallery);
    compact(samplesButton);
    auto* physicsAction = new QAction(uiText("Kinetica", "Физика мира…"), this); physicsAction->setObjectName("worldPhysics");
    connect(physicsAction, &QAction::triggered, this, [this] {
        auto* dock = findChild<QDockWidget*>("inspectorDock"); dock->show(); dock->raise();
        inspectorTabs_->setCurrentIndex(2);
    });
    physicsAction->setToolTip(uiText("Kinetica", "Физика мира: гравитация, шаг и подшаги, контакты, жёсткость суставов — вкладка «Мир» инспектора"));
    menuBar()->findChild<QMenu*>("simulationMenu")->addAction(physicsAction);
    for (QAction* a : {labAct_, graphsAct_}) {
        auto* b = new QToolButton;
        b->setDefaultAction(a);
        compact(b);
    }
}

// "Фигура ▾": the primitives in one list - the
// cube, sphere, cylinder, cone, plane, then a model from a file - so the bar keeps room for the sensors.
void MainWindow::addShapeButton(QToolBar* tb, const std::vector<QAction*>& shapes) {
    auto* button = new QToolButton;
    button->setObjectName("shapesButton");
    button->setText(uiText("Kinetica", "Фигура ▾"));
    button->setIcon(shapeIcon(ke::ShapeKind::Box, 48));
    button->setIconSize(tb->iconSize());
    button->setToolButtonStyle(Qt::ToolButtonTextUnderIcon);
    button->setToolTip(uiText("Kinetica", "Создать фигуру: куб, сфера, цилиндр, конус, плоскость или модель из файла. Только форма — роль плитками справа"));
    button->setPopupMode(QToolButton::InstantPopup);
    auto* menu = new QMenu(button);
    menu->setToolTipsVisible(true);
    for (size_t k = 0; k < shapes.size(); ++k) {
        if (k + 1 == shapes.size()) menu->addSeparator(); // the model: from a file, not a primitive
        menu->addAction(shapes[k]);
    }
    button->setMenu(menu);
    tb->addWidget(button);
    createButtons_.push_back(button);
}

// The primitives of «Фигура ▾»: each starts making its shape with the mouse in the view, step by step and
// one after another. The builder's own create actions still add a shape at
// once over a free spot, as scene_add with no place does for a script or an agent.
std::vector<QAction*> MainWindow::shapeCreateActions() {
    const char* tips[] = {uiText("Kinetica", "Куб: щелчок или протяжка — основание, щелчок — высота; двойной щелчок — готовый куб 0,2 м; размер можно набрать и Enter; Shift — ставить подряд"),
                          uiText("Kinetica", "Шар: щелчок или протяжка от центра — радиус; двойной щелчок — готовый шар 0,2 м"),
                          uiText("Kinetica", "Цилиндр: щелчок или протяжка от центра — радиус, щелчок — высота; двойной щелчок — готовый 0,2 м"),
                          uiText("Kinetica", "Конус: щелчок или протяжка от центра — радиус, щелчок — высота; двойной щелчок — готовый 0,2 м"),
                          uiText("Kinetica", "Плоскость: щелчок или протяжка — от угла до угла; двойной щелчок — готовая 1 м")};
    std::vector<QAction*> out;
    for (int k = 0; k < 5; ++k) {
        CreateWhat what;
        what.shape = ke::ShapeKind(k);
        out.push_back(createAction(what, shapeIcon(what.shape, 48), shapeName(what.shape), tips[k], shapeWord(what.shape)));
    }
    return out;
}

QAction* MainWindow::createAction(const CreateWhat& what, const QIcon& icon, const QString& text, const QString& tip, const QString& name) {
    auto* a = new QAction(icon, text, this);
    a->setObjectName("create_" + name);
    a->setToolTip(tip);
    connect(a, &QAction::triggered, this, [this, what] { startCreating(what); });
    return a;
}

// A shape chosen with the magnet «На грань» on is what the magnet puts next: the choice and the action stay two (SurfaceMagnet.h).
void MainWindow::startCreating(const CreateWhat& what) {
    if (!builder_->editing()) return statusBar()->showMessage(uiText("Kinetica", "Создавать можно в режиме правки — остановите сцену"), 6000);
    if (what.kind == CreateWhat::Kind::Shape) surface_->setShape(what.shape);
    if (what.kind == CreateWhat::Kind::Shape && surface_->active()) return;
    magnet_->setActive(false);
    joint_->setActive(false);
    surface_->setActive(false);
    statusBar()->clearMessage(); // the hint line says what the mouse does now
    view_->setCreateMode(true, what);
    view_->setFocus(); // Esc and Backspace go to the view at once
}

// The thing made with the mouse as one call of the API, the line a script would write: one undo step, a
// line in the console and the journal; the window selects it.
void MainWindow::addDrawn(const CreateWhat& what, const ke::Vector3& position, const ke::Vector3& size, const ke::Vector3& target, const ke::Vector3& axis) {
    const auto array = [](const ke::Vector3& v) { return QJsonArray{double(v.x), double(v.y), double(v.z)}; };
    QString op = "scene_add", py;
    QJsonObject args;
    if (what.kind == CreateWhat::Kind::Shape) {
        args = {{"shape", shapeWord(what.shape)}, {"position", array(position)}, {"size", array(size)}};
        py = QString("scene.add(\"%1\", position=%2, size=%3").arg(shapeWord(what.shape), tuple(position), tuple(size));
        if (!ke::FaceFrame(axis).flat()) args["axis"] = array(axis), py += ", axis=" + tuple(axis); // drawn on a slanted face
        py += ")";
    } else if (what.kind == CreateWhat::Kind::Light) {
        op = "scene_add_light";
        args = {{"kind", lightWord(what.light)}, {"position", array(position)}};
        py = QString("scene.add_light(\"%1\", position=%2").arg(lightWord(what.light), tuple(position));
        if (what.light != ke::LightKind::Point) args["target"] = array(target), py += ", target=" + tuple(target); // a lamp shines everywhere
        py += ")";
    } else {
        op = "scene_add_camera";
        args = {{"eye", array(position)}, {"target", array(target)}};
        py = QString("scene.add_camera(eye=%1, target=%2").arg(tuple(position), tuple(target));
        if (what.target) { // the object the aim lies on, seen from the camera: its target; else the point
            args["kind"] = "target", py += ", kind=\"target\"";
            const ke::Vector3 along = target - position;
            const float far = ke::length(along);
            const std::vector<PickHit> hits = far > 0 ? view_->pickAll(Ray{position, along / far}) : std::vector<PickHit>();
            const auto first = std::min_element(hits.begin(), hits.end(), [](const PickHit& a, const PickHit& b) { return a.t < b.t; });
            if (first != hits.end() && std::fabs(first->t - far) < 0.02f) args["at"] = int(first->id), py += QString(", at=%1").arg(first->id);
        }
        py += ")";
    }
    const bool joined = !what.joint.isEmpty(), mirrored = ke::length2(what.mirror) > 0.0f;
    if (what.on && (joined || mirrored)) { // the magnet's phrase: the shape, the joint that holds it, its mirror image - one step
        QJsonArray steps{QJsonObject{{"as", "shape"}, {"op", op}, {"args", args}}};
        if (joined) { // on the face, under the shape's centre (a round one's on its axis); about the axis the magnet picked (A)
            const ke::Vector3 n = ke::normalize(what.normal), anchor = position - n * ke::dot(position - what.face, n);
            steps.append(QJsonObject{{"op", "assembly_joint"}, {"args", QJsonObject{{"a", "$shape"}, {"b", int(what.on)}, {"type", what.joint},
                                                                                      {"anchor", array(anchor)}, {"axis", array(what.jointAxis)}}}});
        }
        if (mirrored)
            steps.append(QJsonObject{{"op", "scene_mirror"}, {"args", QJsonObject{{"ids", QJsonArray{"$shape"}}, {"normal", array(what.mirror)}, {"point", array(what.mirrorAt)}}}});
        const QJsonObject done = ops_->runNow("scene_batch", {{"ops", steps}});
        if (!done.value("ok").toBool()) return statusBar()->showMessage(uiText("Kinetica", "Создание: ") + done.value("error").toString(), 6000);
        const QJsonArray results = done.value("results").toArray();
        builder_->selectMany({uint32_t(results.first().toObject().value("id").toInt())});
        if (const QString note = joined ? results.at(1).toObject().value("note").toString() : QString(); !note.isEmpty()) statusBar()->showMessage(note, 6000);
        return;
    }
    args["_py"] = py;
    const QJsonObject done = ops_->runNow(op, args);
    if (!done.value("ok").toBool()) statusBar()->showMessage(uiText("Kinetica", "Создание: ") + done.value("error").toString(), 6000);
}

// "Свет ▾" opens its three lights at once (no second click on an arrow); "Камера" beside it. Each is placed
// with the mouse: where it stands, how high, where it looks.
void MainWindow::addLightButtons(QToolBar* tb) {
    auto* lights = new QToolButton;
    lights->setObjectName("lightsButton");
    lights->setText(uiText("Kinetica", "Свет ▾"));
    lights->setIcon(sceneIcon(SceneIcon::Bulb, 48));
    lights->setIconSize(tb->iconSize());
    lights->setToolButtonStyle(Qt::ToolButtonTextUnderIcon);
    lights->setToolTip(uiText("Kinetica", "Свет: солнце, лампа или прожектор. Физика его не видит — он для глаза и скриншотов"));
    lights->setPopupMode(QToolButton::InstantPopup);
    auto* menu = new QMenu(lights);
    menu->setToolTipsVisible(true);
    const char* tips[] = {uiText("Kinetica", "Солнце: место, высота, куда светит — важно только направление; с тенями"),
                          uiText("Kinetica", "Лампа: место, затем высота; светит во все стороны"), uiText("Kinetica", "Прожектор: место, высота, куда светит — конус света")};
    for (int k = 0; k < 3; ++k) {
        CreateWhat what;
        what.kind = CreateWhat::Kind::Light;
        what.light = ke::LightKind(k);
        menu->addAction(createAction(what, sceneIcon(lightIcon(what.light), 48), lightName(what.light), tips[k], lightWord(what.light)));
    }
    lights->setMenu(menu);
    tb->addWidget(lights);
    createButtons_.push_back(lights);
    // Two kinds: a free camera looks where it is turned; a target camera always looks at its
    // target - the object its third click aims at (a robot's gripper: the camera follows it in play), or a point.
    auto* cameras = new QToolButton;
    cameras->setObjectName("camerasButton");
    cameras->setText(uiText("Kinetica", "Камера ▾"));
    cameras->setIcon(sceneIcon(SceneIcon::Camera, 48));
    cameras->setIconSize(tb->iconSize());
    cameras->setToolButtonStyle(Qt::ToolButtonTextUnderIcon);
    cameras->setPopupMode(QToolButton::InstantPopup);
    cameras->setToolTip(uiText("Kinetica", "Камера: свободная или с целью. Место, высота, куда смотрит. Через неё — вид и скриншоты"));
    auto* cameraMenu = new QMenu(cameras);
    CreateWhat camera, aimed;
    camera.kind = aimed.kind = CreateWhat::Kind::Camera;
    aimed.target = true;
    cameraMenu->addAction(createAction(camera, sceneIcon(SceneIcon::Camera, 48), uiText("Kinetica", "Свободная камера"),
                                       uiText("Kinetica", "Свободная: смотрит туда, куда повёрнута. Место, высота, куда смотрит"), "camera"));
    cameraMenu->addAction(createAction(aimed, sceneIcon(SceneIcon::Camera, 48), uiText("Kinetica", "Камера с целью"),
                                       uiText("Kinetica", "С целью: всегда смотрит на цель — объект под третьим щелчком (схват робота: камера следит за ним в игре) "
                                       "или точку. Двигаете камеру — она продолжает смотреть на цель"), "camera_target"));
    cameras->setMenu(cameraMenu);
    tb->addWidget(cameras);
    createButtons_.push_back(cameras);
}

// A menu's icons at `size` px, not a menu's usual 16: a picture that differs from its neighbour by small marks.
class MenuIcons : public QProxyStyle {
public:
    explicit MenuIcons(int size) : size_(size) {}
    int pixelMetric(PixelMetric m, const QStyleOption* o, const QWidget* w) const override {
        return m == PM_SmallIconSize ? size_ : QProxyStyle::pixelMetric(m, o, w);
    }

private:
    int size_;
};

// "Датчик ▾": a sensor has no shape of its own - it is put on the selected shape (a face toward the view) or on the
// joint the shape hangs on, as a property.
void MainWindow::addSensorButton(QToolBar* tb) {
    auto* sensors = new QToolButton;
    sensors->setObjectName("sensorsButton");
    sensors->setText(uiText("Kinetica", "Датчик ▾"));
    sensors->setIcon(deviceIcon(DeviceIcon::Sensor, 48));
    sensors->setIconSize(tb->iconSize());
    sensors->setToolButtonStyle(Qt::ToolButtonTextUnderIcon);
    sensors->setToolTip(uiText("Kinetica", "Датчик на выбранное тело или на его сочленение: без своей формы, накидывается как свойство"));
    sensors->setPopupMode(QToolButton::InstantPopup);
    auto* menu = new QMenu(sensors);
    menu->setToolTipsVisible(true);
    auto* icons = new MenuIcons(28); // as the forces' menu: a picture at 16 px is a smudge
    icons->setParent(menu);
    menu->setStyle(icons);
    const std::vector<QAction*>& kinds = builder_->sensorActions();
    menu->addSection(uiText("Kinetica", "На тело"));
    for (int k : {1, 2, 6, 3}) // IMU, sonar, lidar, touch (SceneBuilder::sensorActions: the kinds, then the lidar)
        if (size_t(k) < kinds.size()) menu->addAction(kinds[size_t(k)]);
    menu->addSection(uiText("Kinetica", "На сочленение тела"));
    for (int k : {0, 4, 5}) // encoder, wrench, effort
        if (size_t(k) < kinds.size()) menu->addAction(kinds[size_t(k)]);
    connect(menu, &QMenu::aboutToShow, builder_, &SceneBuilder::updateSensorActions);
    sensors->setMenu(menu);
    tb->addWidget(sensors);
    createButtons_.push_back(sensors);
}

// "Рендер ▾": how the 3D view is drawn while a person works - «Быстро» or «Красиво», the picture on the button is the one that is on - and, below, the pictures made for
// output: the traced snapshot and the animation. A choice of this run: never written to the settings, the view starts quick.
void MainWindow::addRenderButton(QToolBar* tb) {
    auto* render = new QToolButton;
    render->setObjectName("renderButton");
    render->setText(uiText("Kinetica", "Рендер ▾"));
    render->setIconSize(tb->iconSize());
    render->setToolButtonStyle(Qt::ToolButtonTextUnderIcon);
    render->setPopupMode(QToolButton::InstantPopup);
    auto* menu = new QMenu(render);
    menu->setToolTipsVisible(true);
    auto* icons = new MenuIcons(28); // as the sensors' menu: a picture at 16 px is a smudge
    icons->setParent(menu);
    menu->setStyle(icons);
    auto* choices = new QActionGroup(this);
    const auto add = [&](const char* name, RenderIcon icon, const QString& text, const QString& tip, Viewport::RenderQuality quality, bool checked) {
        QAction* action = menu->addAction(renderIcon(icon, 28), text);
        action->setObjectName(name);
        action->setToolTip(tip);
        action->setCheckable(true);
        action->setChecked(checked);
        choices->addAction(action);
        const auto show = [render, icon, text] { // the button says which way is on
            render->setIcon(renderIcon(icon, 48));
            render->setToolTip(QString(uiText("Kinetica", "Рендер: %1. Как рисуется вид, пока вы работаете; ниже - картинки для вывода лучами")).arg(text.toLower()));
        };
        if (checked) show();
        connect(action, &QAction::toggled, this, [this, quality, show](bool on) {
            if (!on) return;
            if (view_) view_->setRenderQuality(quality);
            show();
        });
    };
    menu->addSection(uiText("Kinetica", "Для работы"));
    add("qualityQuick", RenderIcon::Quick, uiText("Kinetica", "Быстро"), uiText("Kinetica", "Сцена как она есть: самое лёгкое для видеокарты"), Viewport::RenderQuality::Quick, true);
    add("qualityBeautiful", RenderIcon::Beautiful, uiText("Kinetica", "Красиво"),
        uiText("Kinetica", "Те же кадры через цепочку шейдеров: тень в складках, свечение вокруг бликов, гладкие края. Несколько миллисекунд видеокарты свыше"),
        Viewport::RenderQuality::Beautiful, false);
    menu->addSection(uiText("Kinetica", "На выход"));
    QAction* traced = menu->addAction(renderIcon(RenderIcon::Output, 28), uiText("Kinetica", "Снимок «точно»…"));
    traced->setObjectName("tracedPicture");
    traced->setToolTip(uiText("Kinetica", "Вид, нарисованный лучами: мягкие тени, отражения в линзах и на блестящем. Секунды на кадр, окно не ждёт; в живой вид не идёт"));
    connect(traced, &QAction::triggered, this, &MainWindow::tracedPicture);
    QAction* animation = menu->addAction(renderIcon(RenderIcon::Output, 28), uiText("Kinetica", "Анимация…"));
    animation->setObjectName("animationRender");
    animation->setToolTip(uiText("Kinetica", "Активная секвенция по кадрам в файлы frame_0001.png и дальше: лучами - точно и долго, или как в окне - быстро. Видео из них собирают потом"));
    connect(animation, &QAction::triggered, this, &MainWindow::animationRender);
    render->setMenu(menu);
    tb->addWidget(render);
    createButtons_.push_back(render); // narrows with the shapes on a narrow window
}

// "Отразить ▾": the selected parts' mirror images (scene_mirror) - with their joints, those to the body they hang on too - in a
// plane through the centre of that body: left to right, front to back, top to bottom. One step to undo; the images selected.
// With «На грань» on, a plane is held instead - a word of the magnet's phrase, the button pressed: each shape it puts gets its
// image too; the same plane again, or the magnet off, lets it go.
void MainWindow::addMirrorButton(QToolBar* tb) {
    auto* mirror = new QToolButton;
    mirror->setObjectName("mirrorButton");
    mirror->setText(uiText("Kinetica", "Отразить ▾"));
    mirror->setIcon(svgIcon("tools/mirror", 48));
    mirror->setIconSize(tb->iconSize());
    mirror->setToolButtonStyle(Qt::ToolButtonTextUnderIcon);
    mirror->setToolTip(uiText("Kinetica", "Зеркальные копии выбранных деталей вместе с их суставами — и с теми, что держат их на кузове: "
                                          "одна ступица с колесом даёт другую сторону. Плоскость — через центр того, на чём они держатся"));
    mirror->setPopupMode(QToolButton::InstantPopup);
    mirror->setCheckable(true); // pressed while held by the magnet's phrase
    auto* menu = new QMenu(mirror);
    struct Plane { const char* name; const char* text; double x, y, z; };
    const Plane planes[] = {{"mirrorZ", uiText("Kinetica", "Слева направо (поперёк Z)"), 0, 0, 1},
                            {"mirrorX", uiText("Kinetica", "Спереди назад (поперёк X)"), 1, 0, 0},
                            {"mirrorY", uiText("Kinetica", "Сверху вниз (поперёк Y)"), 0, 1, 0}};
    for (const Plane& p : planes) {
        auto* a = menu->addAction(p.text);
        a->setObjectName(p.name);
        connect(a, &QAction::triggered, this, [this, mirror, normal = QJsonArray{p.x, p.y, p.z}] {
            if (surface_->active()) { // a word of the magnet's phrase: held, or let go when held already
                const ke::Vector3 n(float(normal[0].toDouble()), float(normal[1].toDouble()), float(normal[2].toDouble()));
                const bool same = mirror->isChecked() && mirror->property("held").value<QJsonArray>() == normal;
                mirror->setChecked(!same), mirror->setProperty("held", same ? QJsonArray() : normal);
                return surface_->setMirror(same ? ke::Vector3(0.0f) : n);
            }
            if (!builder_->editing()) return statusBar()->showMessage(uiText("Kinetica", "Отражать можно в режиме правки — остановите сцену"), 6000);
            if (builder_->orderedSelection().empty()) return statusBar()->showMessage(uiText("Kinetica", "Отразить: выделите детали"), 6000);
            const QJsonObject done = ops_->runNow("scene_mirror", {{"normal", normal}});
            if (!done.value("ok").toBool()) statusBar()->showMessage(uiText("Kinetica", "Отразить: ") + done.value("error").toString(), 6000);
        });
    }
    mirror->setMenu(menu);
    connect(surface_, &SurfaceMagnet::wordsChanged, mirror, [this, mirror](bool takes) { // a force or a rope is not mirrored: greys
        mirror->setEnabled(takes || !surface_->active());
        if (!takes) mirror->setChecked(false), mirror->setProperty("held", QJsonArray());
    });
    tb->addWidget(mirror);
    createButtons_.push_back(mirror);
}

// "Сила ▾": the five forces, each added at once (over the selection, else at the scene's centre), like a sensor - or, the
// magnet «На грань» on, put by it where a click on a body says (SurfaceMagnet::setForce).
void MainWindow::addForceButton(QToolBar* tb) {
    auto* forces = new QToolButton;
    forces->setObjectName("forcesButton");
    forces->setText(uiText("Kinetica", "Сила ▾"));
    forces->setIcon(sceneIcon(SceneIcon::Force, 48));
    forces->setIconSize(tb->iconSize());
    forces->setToolButtonStyle(Qt::ToolButtonTextUnderIcon);
    forces->setToolTip(uiText("Kinetica", "Сила: толчок или взрыв разом, тяга или притяжение всё время, момент крутит тело. Действует на тела, пока идёт мир"));
    forces->setPopupMode(QToolButton::InstantPopup);
    auto* menu = new QMenu(forces);
    menu->setToolTipsVisible(true);
    auto* icons = new MenuIcons(28); // the four differ by small marks: at 16 px they are lost
    icons->setParent(menu);
    menu->setStyle(icons);
    struct Kind { const char* name; ke::ForceShape shape; ke::ForceMode mode; const char* text; };
    const Kind kinds[] = {
        {"addForcePush", ke::ForceShape::Directional, ke::ForceMode::Impulse, uiText("Kinetica", "Толчок")},
        {"addForceThrust", ke::ForceShape::Directional, ke::ForceMode::Constant, uiText("Kinetica", "Тяга")},
        {"addForceTorque", ke::ForceShape::Torque, ke::ForceMode::Constant, uiText("Kinetica", "Момент")},
        {"addForceBlast", ke::ForceShape::Radial, ke::ForceMode::Impulse, uiText("Kinetica", "Взрыв")},
        {"addForcePull", ke::ForceShape::Radial, ke::ForceMode::Constant, uiText("Kinetica", "Притяжение")}};
    const char* tips[] = {uiText("Kinetica", "Разовый импульс выбранному телу, Н·с"), uiText("Kinetica", "Постоянная сила на выбранном теле, Н"),
                          uiText("Kinetica", "Вращающий момент выбранного тела вокруг оси +Y момента, Н·м"),
                          uiText("Kinetica", "Разовый импульс от точки телам в радиусе, Н·с"), uiText("Kinetica", "Постоянная сила к точке на тела в радиусе, Н")};
    for (int k = 0; k < 5; ++k) { // on a body, then a field round a point
        if (k == 3) menu->addSeparator();
        auto* a = menu->addAction(sceneIcon(forceIcon(kinds[k].shape, kinds[k].mode), 48), kinds[k].text);
        a->setObjectName(kinds[k].name);
        a->setToolTip(tips[k]);
        connect(a, &QAction::triggered, this, [this, shape = kinds[k].shape, mode = kinds[k].mode] { // the magnet «На грань» on: what it puts next
            if (surface_->active()) return surface_->setForce(shape, mode);
            builder_->addForce(shape, mode);
        });
    }
    menu->addSeparator(); // between two points, drawn by the magnet
    for (const bool spring : {false, true}) {
        auto* a = menu->addAction(sceneIcon(spring ? SceneIcon::Spring : SceneIcon::Rope, 48), spring ? uiText("Kinetica", "Пружина") : uiText("Kinetica", "Трос"));
        a->setObjectName(spring ? "addSpring" : "addRope");
        a->setToolTip(spring ? uiText("Kinetica", "Пружина между двумя точками: тянет их к своей длине в покое. Магнитом: от грани тела протяните к опоре или в воздух")
                             : uiText("Kinetica", "Трос между двумя точками: не пускает дальше своей длины, ближе провисает. Магнитом: от грани тела протяните к опоре или в воздух"));
        connect(a, &QAction::triggered, this, [this, spring] { surface_->setTether(spring); });
    }
    forces->setMenu(menu);
    tb->addWidget(forces);
    createButtons_.push_back(forces);
}

// One step of giving up room (see the head of the file): 0 every caption, roomy; 1 every caption,
// tight; 2 the create buttons icons only; 3 run / step / undo too; 4 icons of 32 px instead of 48.
void MainWindow::setToolbarLevel(int level) {
    const int icon = level >= 4 ? 32 : 48;
    createBar_->setIconSize(QSize(icon, icon));
    for (QToolButton* b : createButtons_) {
        if (!b) continue;
        b->setIconSize(QSize(icon, icon));
        setLook(b, level >= 1, level >= 2);
    }
    for (QToolButton* b : runButtons_)
        if (b) setLook(b, level >= 1, level >= 3);
    // Keep the settings buttons captioned, but give them less padding on narrow windows.
    for (QToolButton* b : createBar_->findChildren<QToolButton*>("compactButton")) {
        const QString sheet = level >= 1 ? QString("QToolButton { min-width: 0; padding: 6px %1px; margin-left: 2px; }")
                                                .arg(level >= 4 ? 6 : 8) : QString();
        if (b->styleSheet() != sheet) b->setStyleSheet(sheet);
    }
}

// The first step at which the whole bar fits the window's width.
void MainWindow::fitMainToolbar() {
    if (!createBar_) return;
    const int room = width() - 8; // the bar's own frame
    for (int level = 0; level <= 4; ++level) {
        setToolbarLevel(level);
        createBar_->layout()->invalidate();
        if (createBar_->sizeHint().width() <= room) return;
    }
}

void MainWindow::resizeEvent(QResizeEvent* e) {
    QMainWindow::resizeEvent(e);
    if (e->size().width() != e->oldSize().width()) fitMainToolbar();
}
