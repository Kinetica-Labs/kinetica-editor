// Sensors in the scene builder (see SceneBuilder.h): putting one on a shape, its "Датчик" card, and
// what the selected joint reads while the scene plays.
//
// A sensor is a child of what carries it (ke::SensorObject), so it is a row under its shape in the
// list, moves with the gizmo (its pose on the shape is where it is mounted) and goes with the shape.
// Where a new one goes: an IMU flat on the shape's top (its z up, as a chip on a table); a sonar and a
// touch pad on the face that looks toward the view, the face the user is looking at; an encoder, a
// force-torque sensor and an effort sensor on the joint the shape hangs by. The menu and the API
// (assembly_sensor, assembly_encoder) make the same edit. The running world (src/sim) does not model
// the sensors' readings yet - the devices are in src/devices -, so their card says so instead of a number;
// a joint's own coordinate and effort are read live (the privileged loop's truth, SceneBuilderJoints.cpp).
#include "scene/CameraHousing.h"
#include "SceneBuilder.h"

#include "devices/Attitude.h"

#include <QDoubleSpinBox>

#include <algorithm>
#include <iterator>
#include <cmath>
#include "UiLanguage.h"

#include "InspectorWidgets.h"
#include "Resources.h"
#include "scene/Assembly.h"
#include "core/Units.h"
#include "scene/SensorSpec.h"

#include <QPushButton>
#include <QBoxLayout>
#include <QCoreApplication>
#include <QDir>
#include <QFile>
#include <QFileSystemWatcher>
#include <QFontDatabase>
#include <QLabel>
#include <QMenu>
#include <QPointer>
#include <QStandardPaths>
#include <QTimer>

using namespace ke;

QString jointLiveText(const Simulation& sim, uint32_t id); // SceneBuilderJoints.cpp
QString powerLiveText(const Simulation& sim, uint32_t id); // SceneBuilderDevices.cpp

namespace {

// SensorKind; a stereo camera of a scene file keeps its name, but none is offered: vision is a later stage.
const char* kSensorNames[] = {QT_TRANSLATE_NOOP("Kinetica", "Энкодер"), "IMU", QT_TRANSLATE_NOOP("Kinetica", "Сонар"), QT_TRANSLATE_NOOP("Kinetica", "Касание"), QT_TRANSLATE_NOOP("Kinetica", "Сила-момент"), QT_TRANSLATE_NOOP("Kinetica", "Усилие привода"), QT_TRANSLATE_NOOP("Kinetica", "Стереокамера"), QT_TRANSLATE_NOOP("Kinetica", "Лидар"),
                               QT_TRANSLATE_NOOP("Kinetica", "Оптический поток"), QT_TRANSLATE_NOOP("Kinetica", "Барометр"), "GNSS", QT_TRANSLATE_NOOP("Kinetica", "Камера"), QT_TRANSLATE_NOOP("Kinetica", "Датчик тока")};
// What each one answers, before its name, in the menus: a newcomer looks for what to measure, not for a part number.
const char* kSensorQuestions[] = {QT_TRANSLATE_NOOP("Kinetica", "Угол сустава"), QT_TRANSLATE_NOOP("Kinetica", "Наклон и вращение"),
                                  QT_TRANSLATE_NOOP("Kinetica", "Расстояние до препятствия"), QT_TRANSLATE_NOOP("Kinetica", "Почувствовать нажатие"),
                                  QT_TRANSLATE_NOOP("Kinetica", "Измерить силу и момент в суставе"), QT_TRANSLATE_NOOP("Kinetica", "Истинное усилие, без шума"),
                                  QT_TRANSLATE_NOOP("Kinetica", "Картинка и глубина"), QT_TRANSLATE_NOOP("Kinetica", "Что вокруг"),
                                  QT_TRANSLATE_NOOP("Kinetica", "Скорость над полом"), QT_TRANSLATE_NOOP("Kinetica", "Высота по давлению"),
                                  QT_TRANSLATE_NOOP("Kinetica", "Где на Земле"), QT_TRANSLATE_NOOP("Kinetica", "Картинка"), QT_TRANSLATE_NOOP("Kinetica", "Измерить ток мотора")};
static_assert(std::size(kSensorNames) == size_t(kLastSensorKind) + 1 && std::size(kSensorQuestions) == size_t(kLastSensorKind) + 1,
              "a name and a question for every SensorKind");
static_assert(int(DeviceIcon::Battery) == int(kLastSensorKind) + 1, "the device icons begin with one per SensorKind, in its order");
// What each kind is and where it goes, by SensorKind: the bar's «Приём ▾» and «+ Добавить компонент» say the same words.
const char* kSensorTips[] = {QT_TRANSLATE_NOOP("Kinetica", "Квадратурный энкодер на сочленение, которым держится это тело: фронты A/B/Z и счёт"),
                             QT_TRANSLATE_NOOP("Kinetica", "Акселерометр и гироскоп: частота, диапазон, шум и смещения — из паспорта модели (data/sensors/imu.csv)"),
                             QT_TRANSLATE_NOOP("Kinetica", "Ультразвуковой дальномер из грани, обращённой к виду: луч, дальность и точность — из паспорта модели"),
                             QT_TRANSLATE_NOOP("Kinetica", "Подушка на грани, обращённой к виду: нормальная сила контактов через неё — палец захвата, бампер, весы под ногой"),
                             QT_TRANSLATE_NOOP("Kinetica", "Шестиосевой датчик силы и момента на сочленении тела, как в запястье робота: вес груза, удар, касание стола"),
                             QT_TRANSLATE_NOOP("Kinetica", "Усилие привода по истине физики, без шума: для проверки - у настоящего робота так мерит только «Измерить ток мотора»"),
                             QT_TRANSLATE_NOOP("Kinetica", "Стереокамера с корпусом на грани, обращённой к виду: два глаза с базой и углом обзора; кадры и глубина по ним - во вкладке «Стерео»"),
                             QT_TRANSLATE_NOOP("Kinetica", "Лидар из грани, обращённой к виду: лучи по паспорту — луч, круг, сфера или фонарик; дальность каждого луча"),
                             QT_TRANSLATE_NOOP("Kinetica", "Камера потока на нижнюю грань, как у дрона: как быстро под ней бежит пол — с высотой даёт скорость без GPS"),
                             QT_TRANSLATE_NOOP("Kinetica", "Барометр на верх тела: давление воздуха его высоты — высота дрона или ракеты без GPS, около −12 Па на метр"),
                             QT_TRANSLATE_NOOP("Kinetica", "Приёмник GNSS на верх тела: где он на Земле и как быстро едет — ошибка в метрах блуждает медленно, первый фикс через полминуты"),
                             QT_TRANSLATE_NOOP("Kinetica", "Камера робота из грани, обращённой к виду: одна линза, кадр без глубины — линия на полу, метки, нейросеть по картинке"),
                             QT_TRANSLATE_NOOP("Kinetica", "Датчик тока на мотор сочленения, как ACS712 или INA219: ток обмотки с шумом по паспорту; момент — K·N·I по паспорту мотора")};
static_assert(std::size(kSensorTips) == size_t(kLastSensorKind) + 1, "a tip for every SensorKind");
QString sensorMenuText(int k) { return QString(uiText("Kinetica", kSensorQuestions[k])) + " — " + uiText("Kinetica", kSensorNames[k]); }
const SensorKind kOffered[] = {SensorKind::Encoder, SensorKind::Imu, SensorKind::Sonar, SensorKind::Touch, SensorKind::Wrench, SensorKind::Effort, SensorKind::Stereo, SensorKind::Lidar, SensorKind::OpticalFlow, SensorKind::Barometer, SensorKind::Gnss, SensorKind::Camera, SensorKind::Current}; // what a person can put
bool onJointKind(SensorKind k) { return k == SensorKind::Encoder || k == SensorKind::Wrench || k == SensorKind::Effort || k == SensorKind::Current; }
const char* kDofWords[] = {QT_TRANSLATE_NOOP("Kinetica", "ход по x"), QT_TRANSLATE_NOOP("Kinetica", "ход по y"), QT_TRANSLATE_NOOP("Kinetica", "ход по z"), QT_TRANSLATE_NOOP("Kinetica", "поворот вокруг x"), QT_TRANSLATE_NOOP("Kinetica", "поворот вокруг y"), QT_TRANSLATE_NOOP("Kinetica", "поворот вокруг z")};

// The face of the target whose world normal is nearest to `toward`.
BoxFace faceToward(const SceneGraph& g, const Entity& e, const Vector3& toward) {
    Vector3 p;
    Quaternion q;
    worldPose(g, e, p, q);
    const Vector3 local = q.conjugate().rotate(toward);
    int best = 0;
    for (int a = 1; a < 3; ++a)
        if (std::fabs(local[a]) > std::fabs(local[best])) best = a;
    return BoxFace(2 * best + (local[best] < 0 ? 1 : 0));
}

uint32_t jointOfLink(const SceneGraph& g, uint32_t entity) {
    for (const JointObject& j : g.joints)
        if (j.a == entity) return j.id;
    return 0;
}

// What the robot reads from a sensor now, in words, and the truth of its probe beside it - the person sees both.
QString sensorLiveText(const Simulation& s, uint32_t id) {
    const LiveSensor* x = s.robot() ? s.robot()->sensor(id) : nullptr;
    const ke::SensorObject* kind = nullptr;
    if (s.robot())
        for (const ke::SensorObject& o : s.robot()->live().sensors)
            if (o.id == id) kind = &o;
    if (!x && kind && (kind->kind == ke::SensorKind::Camera || kind->kind == ke::SensorKind::Stereo))
        return uiText("Kinetica", "Камера снимает кадр, когда его просят: «Смотреть через камеру», sensor_frame, мост ROS");
    if (!x) return uiText("Kinetica", "В работающем мире этого датчика нет");
    const SensorReading& r = x->reading();
    if (!r.problem.empty()) return uiText("Kinetica", "Не читает: ") + QString::fromStdString(r.problem);
    const auto n = [](double v, int d = 3) { return QString::number(v, 'f', d); };
    const auto vec = [&n](const Vector3& v, int d = 3) { return "(" + n(v.x, d) + ", " + n(v.y, d) + ", " + n(v.z, d) + ")"; };
    const SensorValues& t = x->truth();
    QString text;
    switch (x->spec().kind) {
    case SensorKind::Imu: {
        text = "a " + vec(r.a) + uiText("Kinetica", " м/с²\nω ") + vec(r.b, 4) + uiText("Kinetica", " рад/с\nистина: a ") + vec(t.a) + ", ω " + vec(t.b, 4);
        const Quaternion& q = r.orientation; // its axes in its start's level frame, z up: roll about x, pitch about y, heading about z
        const double deg = 180.0 / double(ke::kPi), roll = std::atan2(2.0 * (q.w * q.x + q.y * q.z), 1.0 - 2.0 * (q.x * q.x + q.y * q.y)) * deg,
                     pitch = std::asin(std::clamp(2.0 * (q.w * q.y - q.z * q.x), -1.0, 1.0)) * deg,
                     heading = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z)) * deg;
        text += r.oriented ? QString(uiText("Kinetica", "\nориентация от старта: крен %1°, тангаж %2°, курс %3°")).arg(n(roll, 1), n(pitch, 1), n(heading, 1))
                           : QString(uiText("Kinetica", "\nориентация: неподвижный старт, %1 с")).arg(n(AttitudeFilter::kStillSeconds, 2));
        break;
    }
    case SensorKind::Wrench: text = "F " + vec(r.a, 2) + uiText("Kinetica", " Н\nM ") + vec(r.b) + uiText("Kinetica", " Н·м\nистина: F ") + vec(t.a, 2) + ", M " + vec(t.b); break;
    case SensorKind::Sonar: text = (r.value < 0 ? QString(uiText("Kinetica", "эха нет")) : uiText("Kinetica", "дальность ") + n(r.value, 4) + uiText("Kinetica", " м")) + uiText("Kinetica", " · истина ") + (t.value < 0 ? QString(uiText("Kinetica", "нет эха")) : n(t.value, 4) + uiText("Kinetica", " м")); break;
    case SensorKind::Touch: text = uiText("Kinetica", "сила ") + n(r.value, 2) + uiText("Kinetica", " Н, точек ") + QString::number(r.count); break;
    case SensorKind::Effort: text = uiText("Kinetica", "усилие ") + n(r.value, 4); break;
    case SensorKind::Current: text = uiText("Kinetica", "ток ") + n(r.value, 4) + uiText("Kinetica", " А") + uiText("Kinetica", " · истина ") + n(t.value, 4) + uiText("Kinetica", " А"); break;
    case SensorKind::Encoder:
        text = uiText("Kinetica", "счёт ") + QString::number(r.count) + (r.referenced ? " · " + n(r.value, 5) : uiText("Kinetica", " · от старта ") + n(r.value, 5) + uiText("Kinetica", " (нуль не задан)")) +
               uiText("Kinetica", " · истина ") + n(t.value, 5);
        break;
    case SensorKind::Lidar: {
        const auto nearest = [](const std::vector<Real>& d) {
            Real m = -1;
            for (const Real x : d)
                if (x >= 0 && (m < 0 || x < m)) m = x;
            return m;
        };
        const Real seen = nearest(r.ranges), truly = nearest(t.ranges);
        text = uiText("Kinetica", "лучей ") + QString::number(r.ranges.size()) + uiText("Kinetica", " · ближе всего ") + (seen < 0 ? QString("—") : n(seen, 3) + uiText("Kinetica", " м")) +
               uiText("Kinetica", " · истина ") + (truly < 0 ? QString("—") : n(truly, 3) + uiText("Kinetica", " м"));
        break;
    }
    case SensorKind::OpticalFlow:
        text = r.count == 0 ? QString(uiText("Kinetica", "потока нет: поверхность ближе или дальше, чем видит, или скользит быстрее предела"))
                            : uiText("Kinetica", "поток ") + n(r.a.y, 3) + ", " + n(r.a.z, 3) + uiText("Kinetica", " рад/с · качество ") + QString::number(r.count);
        text += uiText("Kinetica", " · истина ") + n(t.a.y, 3) + ", " + n(t.a.z, 3) + uiText("Kinetica", " рад/с");
        break;
    case SensorKind::Barometer:
        text = uiText("Kinetica", "давление ") + n(r.value, 1) + uiText("Kinetica", " Па · истина ") + n(t.value, 1) + uiText("Kinetica", " Па (стандартная атмосфера)");
        break;
    case SensorKind::Gnss: {
        double lat, lon, alt;
        geodetic(r.a, lat, lon, alt);
        text = QString(uiText("Kinetica", "фикс %1° с. ш., %2° в. д., %3 м · скорость %4 м/с\nошибка %5 м от истины")).arg(n(lat, 6), n(lon, 6), n(alt, 1), n(length(r.b), 2), n(length(r.a - t.a), 2));
        break;
    }
    case SensorKind::Stereo:
    case SensorKind::Camera: break;
    }
    return text + (r.saturated ? uiText("Kinetica", "\nна пределе диапазона") : QString()) + uiText("Kinetica", "\nотсчёт ") + n(double(r.sampleNs) * 1e-9, 4) + uiText("Kinetica", " с");
}

} // namespace

// The tables of sensor models: the program's (data/sensors next to it when installed, else the source tree's) and
// the person's own (<app data>/sensors, its rows over the program's), read at start and again when one changes.
void SceneBuilder::loadSensorCatalog() {
    const QString data = resourceDir("data");
    const QStringList dirs{data + "/sensors", QStandardPaths::writableLocation(QStandardPaths::AppDataLocation) + "/sensors"};
    std::string problems;
    sensorCatalog().clear();
    for (const QString& dir : dirs)
        for (SensorKind kind : kTableKinds) {
            QFile file(dir + "/" + sensorKindKey(kind) + ".csv");
            if (file.open(QIODevice::ReadOnly)) problems += sensorCatalog().read(kind, file.readAll().toStdString(), file.fileName().toStdString());
        }
    if (!problems.empty()) emit statusMessage(uiText("Kinetica", "Таблицы датчиков: ") + QString::fromStdString(problems).trimmed().replace('\n', "; "));
    if (!catalogWatch_) {
        catalogWatch_ = new QFileSystemWatcher(this);
        connect(catalogWatch_, &QFileSystemWatcher::fileChanged, this, &SceneBuilder::loadSensorCatalog);
        connect(catalogWatch_, &QFileSystemWatcher::directoryChanged, this, &SceneBuilder::loadSensorCatalog);
    }
    for (const QString& dir : dirs)
        if (QDir(dir).exists() && !catalogWatch_->directories().contains(dir)) catalogWatch_->addPath(dir);
    for (const std::string& f : sensorCatalog().files())
        if (!catalogWatch_->files().contains(QString::fromStdString(f))) catalogWatch_->addPath(QString::fromStdString(f)); // an editor saves anew
    if (sensorById(selectedId_)) fillInspector();
}

SensorObject* SceneBuilder::sensorById(uint32_t id) {
    for (SensorObject& s : graph_.sensors)
        if (id != 0 && s.id == id) return &s;
    return nullptr;
}

// The window's cameras are the eyes alone: a sensor with a pose, no body in the scene (assembly_camera {housed: true} makes one as it is bought).
static CameraHousing bareEyes(SensorKind kind = SensorKind::Stereo) {
    CameraHousing h;
    h.housed = false;
    h.kind = kind;
    if (kind == SensorKind::Camera) h.name = "Камера", h.width = 640, h.height = 360; // 16:9, as a robot's camera of today
    return h;
}

bool SceneBuilder::sensorPreview(SensorKind kind, Vector3& at, Vector3& look) {
    const Entity* e = selectedEntity();
    if (!e) return false;
    if (onJointKind(kind)) {
        const JointObject* j = findJoint(graph_, jointOfLink(graph_, e->id));
        if (j) jointWorldFrame(graph_, *j, at, look);
        return j != nullptr;
    }
    const Vector3 eye = viewEye_ ? viewEye_() : worldPositionOf(e->id) + Vector3(1.0f, 1.0f, 1.0f);
    const Vector3 toward = kind == SensorKind::Imu || kind == SensorKind::Barometer || kind == SensorKind::Gnss ? Vector3(0.0f, 1.0f, 0.0f) : kind == SensorKind::OpticalFlow ? Vector3(0.0f, -1.0f, 0.0f) : normalize(eye - worldPositionOf(e->id));
    const FaceSnap snap = snapToFace(graph_, e->id, faceToward(graph_, *e, toward), Vector3(0.0f));
    at = snap.anchor, look = snap.normal;
    return snap.found;
}

void SceneBuilder::addSensor(SensorKind kind) {
    // A joint's sensor goes on the selected joint itself; nothing to put it on is said, never dropped (a tester's
    // «Энкодер» on a selected joint answered nothing and made nothing).
    const bool onJoint = onJointKind(kind);
    const uint32_t chosenJoint = onJoint && selection_.size() == 1 && findJoint(graph_, selectedId_) ? selectedId_ : 0;
    const Entity* e = selectedEntity();
    if (!e && !chosenJoint && (kind == SensorKind::Stereo || kind == SensorKind::Camera) && selection_.empty()) return addCameraHere(kind); // a camera of its own
    if (!e && !chosenJoint) return emit statusMessage(sensorMisfit(kind));
    const Entity target = e ? *e : Entity();
    const Vector3 eye = viewEye_ ? viewEye_() : worldPositionOf(target.id) + Vector3(1.0f, 1.0f, 1.0f);
    uint32_t made = 0;
    std::string error;
    transact([&](SceneGraph& g, std::string& err) {
        const uint32_t joint = chosenJoint ? chosenJoint : onJoint ? jointOfLink(g, target.id) : 0;
        if (kind == SensorKind::Encoder) made = attachEncoder(g, joint);
        else if (kind == SensorKind::Wrench || kind == SensorKind::Effort) made = attachJointSensor(g, joint, kind);
        else if (kind == SensorKind::Stereo) { // the eyes on the face that looks at the view: the sensor rides on the body, no housing of its own
            const PlacedCamera c = mountStereoCamera(g, bareEyes(), target.id, snapToFace(g, target.id, faceToward(g, target, normalize(eye - worldPositionOf(target.id))), Vector3(0.0f)));
            if (!c.problem.empty()) return err = c.problem, false;
            made = c.sensor;
        } else {
            const Vector3 toward = kind == SensorKind::Imu || kind == SensorKind::Barometer || kind == SensorKind::Gnss ? Vector3(0.0f, 1.0f, 0.0f) : kind == SensorKind::OpticalFlow ? Vector3(0.0f, -1.0f, 0.0f) : normalize(eye - worldPositionOf(target.id));
            made = attachSensor(g, target.id, snapToFace(g, target.id, faceToward(g, target, toward), Vector3(0.0f)), kind);
        }
        if (!made) err = uiText("Kinetica", "некуда поставить датчик");
        return made != 0;
    }, error);
    if (!made) return emit statusMessage(QString::fromStdString(error));
    setSelected(made);
    if (kind == SensorKind::Stereo) emit showStereoRequested();
    const char* said[int(kLastSensorKind) + 1] = { // by SensorKind; the rest say nothing (nullptr)
                          uiText("Kinetica", "Энкодер сел на сочленение: считает его поворот"), uiText("Kinetica", "IMU лёг на верх тела: в покое покажет +g по z, как микросхема на столе"),
                          uiText("Kinetica", "Сонар смотрит из грани к виду; повернуть — гизмо вращения (E)"),
                          uiText("Kinetica", "Касание легло на грань, обращённую к виду: сила контактов через неё, Н"),
                          uiText("Kinetica", "Сила-момент сел на сочленение тела: что оно передаёт телу, в его осях"), uiText("Kinetica", "Усилие привода сочленения: сила или момент его мотора"),
                          uiText("Kinetica", "Стереокамера встала на грань, обращённую к виду: база и угол — в карточке, кадры и глубина — во вкладке «Стерео»"),
                          uiText("Kinetica", "Лидар смотрит из грани к виду: круг лучей лежит ровно; луч, сфера или фонарик — числами его паспорта"),
                          uiText("Kinetica", "Оптический поток смотрит вниз из нижней грани: как быстро бежит пол, рад/с; умножьте на высоту — скорость")};
    said[int(SensorKind::Camera)] = uiText("Kinetica", "Камера смотрит из грани к виду: угол и разрешение — в карточке, кадр — sensor_frame");
    if (said[int(kind)]) emit statusMessage(said[int(kind)]);
}

void SceneBuilder::addStereoCameraHere() { addCameraHere(SensorKind::Stereo); }

// A camera of its own, free in the world (nothing selected): at the view's eye, looking at the scene's things - its gizmo
// moves it; on a selected body it is mounted on the face toward the view (addSensor).
void SceneBuilder::addCameraHere(SensorKind kind) {
    if (selectedEntity()) return addSensor(kind);
    const Vector3 eye = viewEye_ ? viewEye_() : Vector3(0.0f, 1.0f, 0.0f);
    // It looks at the things of the scene: the middle of the shapes that are not a floor or a wall (none longer than 3 m), else toward the origin.
    Vector3 middle(0.0f);
    int counted = 0;
    for (const Entity& s : graph_.entities)
        if (maxComp(s.size) < 3.0f) middle = middle + s.position, ++counted;
    Vector3 ahead = (counted ? middle * (1.0f / float(counted)) : Vector3(0.0f)) - eye;
    ahead = length(ahead) > 0.1f ? normalize(ahead) : Vector3(1.0f, 0.0f, 0.0f);
    uint32_t made = 0;
    std::string error;
    transact([&](SceneGraph& g, std::string& err) {
        const PlacedCamera c = addStereoCamera(g, bareEyes(kind), Vector3(eye.x, std::max(eye.y, 0.3f), eye.z), Vector3(eye.x, std::max(eye.y, 0.3f), eye.z) + ahead);
        if (!c.problem.empty()) return err = c.problem, false;
        made = c.sensor;
        return true;
    }, error);
    if (!made) return emit statusMessage(QString::fromStdString(error));
    setSelected(made);
    emit showStereoRequested();
    emit statusMessage(uiText("Kinetica", "Стереокамера стоит там, где вид, и смотрит на предметы сцены; кадры и глубина - во вкладке «Стерео»"));
}

QString SceneBuilder::sensorMisfit(SensorKind kind) const {
    const Entity* e = nullptr;
    for (const Entity& x : graph_.entities)
        if (x.id == selectedId_) e = &x;
    const bool onJoint = onJointKind(kind);
    if (onJoint && selection_.size() == 1 && findJoint(graph_, selectedId_)) return QString(); // the selected joint itself
    if ((kind == SensorKind::Stereo || kind == SensorKind::Camera) && selection_.empty()) return QString(); // nothing selected: it stands free in the world
    if (!e || selection_.size() != 1) return uiText("Kinetica", "Выберите одно тело: датчик встанет на него или на его сочленение");
    if (onJoint && !jointOfLink(graph_, e->id)) return uiText("Kinetica", "У «") + QString::fromStdString(e->name) + uiText("Kinetica", "» нет сочленения: этому датчику нечего мерить");
    return QString();
}

const std::vector<QAction*>& SceneBuilder::sensorActions() {
    if (!sensorActions_.empty()) return sensorActions_;
    for (const SensorKind kind : kOffered) {
        const int k = int(kind);
        auto* a = new QAction(deviceIcon(DeviceIcon(k), 24), sensorMenuText(k), this);
        a->setObjectName(QString("addSensor%1").arg(k));
        a->setData(k);
        connect(a, &QAction::triggered, this, [this, kind] { addSensor(kind); });
        sensorActions_.push_back(a);
    }
    return sensorActions_;
}

void SceneBuilder::updateSensorActions() {
    for (QAction* a : sensorActions()) {
        const int k = a->data().toInt();
        const QString misfit = sensorMisfit(SensorKind(k));
        a->setEnabled(misfit.isEmpty());
        a->setToolTip(misfit.isEmpty() ? uiText("Kinetica", kSensorTips[k]) : misfit);
    }
}

// The "Датчики" part of "+ Добавить компонент" for the selected shape.
void SceneBuilder::fillSensorMenu(const Entity& e, QMenu* menu) {
    menu->addSection(uiText("Kinetica", "Электрика"));
    uint32_t motor = 0;
    for (const JointObject& j : graph_.joints)
        for (int k = 0; k < 6 && j.a == e.id && !motor; ++k)
            if (j.dof[k].drive.enabled && j.dof[k].drive.constant > 0) motor = j.id;
    QAction* power = menu->addAction(deviceIcon(DeviceIcon::Driver, 24), uiText("Kinetica", "Питание от батареи"));
    power->setEnabled(motor != 0);
    power->setToolTip(motor ? uiText("Kinetica", "Драйвер мотора от батареи сцены (нет батареи — появится 3S): ШИМ, ток и заряд вместо идеального источника")
                            : uiText("Kinetica", "Нужен мотор постоянного тока на сочленении тела — заготовка «Мотор-колесо»"));
    connect(power, &QAction::triggered, this, [this, motor] {
        uint32_t made = 0;
        std::string error;
        transact([&](SceneGraph& g, std::string&) { return (made = powerMotor(g, motor)) != 0; }, error);
        if (made) {
            setSelected(made);
            emit statusMessage(uiText("Kinetica", "Мотор питается от батареи: ШИМ — в карточке драйвера, двигается и на ходу"));
        }
    });
    menu->addSection(uiText("Kinetica", "Датчики"));
    const bool joint = jointOfLink(graph_, e.id) != 0;
    for (const SensorKind kind : kOffered) { // an encoder, a wrench and an effort need the joint the body hangs on
        const int k = int(kind);
        const bool onJoint = onJointKind(kind);
        QAction* a = menu->addAction(deviceIcon(DeviceIcon(k), 24), sensorMenuText(k));
        a->setToolTip(onJoint && !joint ? uiText("Kinetica", "У тела нет сочленения: датчику нечего мерить") : uiText("Kinetica", kSensorTips[k]));
        a->setEnabled(!onJoint || joint);
        connect(a, &QAction::triggered, this, [this, kind] { addSensor(kind); });
    }
}

void SceneBuilder::buildSensorCard(QVBoxLayout* col) {
    sensorCard_ = new ComponentCard(uiText("Kinetica", "Датчик"), deviceIcon(DeviceIcon::Sonar, 22));
    sensorCard_->setObjectName("sensorCard");
    sensorCard_->setToolTip(uiText("Kinetica", "Датчик едет на своём теле: его поза на теле — место крепления, ось x — ось измерения"));
    sensorMount_ = new QLabel;
    sensorMount_->setWordWrap(true);
    sensorCard_->body()->addWidget(sensorMount_);
    sensorDepth_ = new QPushButton(uiText("Kinetica", "Картинка и глубина…"));
    sensorDepth_->setObjectName("sensorDepth");
    sensorDepth_->setToolTip(uiText("Kinetica", "Открыть панель «Стерео» на этой камере: левый и правый кадры и глубина, найденная по ним; там же выбор, кто и чем её считает"));
    connect(sensorDepth_, &QPushButton::clicked, this, [this] { emit showStereoRequested(); });
    sensorCard_->body()->addWidget(sensorDepth_);
    sensorThrough_ = new QPushButton(sceneIcon(SceneIcon::Camera, 20), uiText("Kinetica", "Смотреть через камеру"));
    sensorThrough_->setObjectName("sensorThrough");
    sensorThrough_->setCheckable(true);
    sensorThrough_->setToolTip(uiText("Kinetica", "Вид станет глазом этой камеры (у стерео — левым): её угол, её поза; движение вида двигает камеру. Esc — назад"));
    connect(sensorThrough_, &QPushButton::toggled, this, [this](bool on) { if (!filling_) lookThrough(on ? selectedId_ : 0); });
    sensorCard_->body()->addWidget(sensorThrough_);
    auto* find = new QPushButton(uiText("Kinetica", "К датчику"));
    find->setObjectName("sensorFrame");
    find->setToolTip(uiText("Kinetica", "Подвести вид к этому датчику (то же, что F): он мал и сидит на детали, к нему не подобраться мышью"));
    connect(find, &QPushButton::clicked, this, [this] { frameSelected(); });
    sensorCard_->body()->addWidget(find);
    SensorObject& s = sensorDraft_;
    const auto is = [&s](std::vector<SensorKind> kinds) { return [&s, kinds] { return std::count(kinds.begin(), kinds.end(), s.kind) > 0; }; };
    const auto encoder = is({SensorKind::Encoder}), noisy = is({SensorKind::Imu, SensorKind::Sonar, SensorKind::Wrench, SensorKind::Lidar}); // a datasheet's
    const auto rotary = [&s] { return s.dof >= DofRx; };
    sensorFields_ = new FieldForm([this](bool click) { commitDraft(sensorById(selectedId_), sensorDraft_, &SceneGraph::sensors, click); });
    FieldForm& f = *sensorFields_;
    f.number(uiText("Kinetica", "Штрихов"), 1, 1e6, 1, 0, [&s] { return s.lines; }, [&s](double v) { s.lines = int(v); }).name("sensorLines").shown(encoder)
        .label([rotary] { return rotary() ? uiText("Kinetica", "Штрихов/оборот (PPR)") : uiText("Kinetica", "Штрихов/метр"); }).tip(uiText("Kinetica", "Штрихов диска на оборот (у линейного — на метр): шагов в 4 раза больше"));
    // The count-zero reference: a calibration or a home position the person gives - never the true angle read now.
    f.toggle(uiText("Kinetica", "Известна координата при нулевом счёте"), [&s] { return s.hasEncoderReference; }, [&s](double on) { s.hasEncoderReference = on != 0; })
        .name("encoderReferenced").shown(encoder).tip(uiText("Kinetica", "Задайте калибровку или домашнюю позицию. Текущий истинный угол не считывается"));
    f.number(uiText("Kinetica", "Координата нуля"), -1e9, 1e9, 0.001, 9, [&s] { return s.encoderReference; }, [&s](double v) { s.encoderReference = Real(v); })
        .name("encoderReference").unit([rotary] { return FieldForm::Unit{rotary() ? uiText("Kinetica", " рад") : uiText("Kinetica", " м")}; }).shown([&s, encoder] { return encoder() && s.hasEncoderReference; });
    f.note([&s, rotary] {
        const double counts = 4.0 * s.lines, step = (rotary() ? 2 * 3.14159265358979323846 : 1) / counts;
        return QString(uiText("Kinetica", "%1 отсчётов/%2 · шаг %3 %4. Разрешение не равно точности; шум и потеря импульсов пока не моделируются."))
            .arg(counts, 0, 'g', 9).arg(rotary() ? uiText("Kinetica", "оборот (CPR)") : uiText("Kinetica", "метр")).arg(step, 0, 'g', 6).arg(rotary() ? uiText("Kinetica", "рад") : uiText("Kinetica", "м"));
    }).shown(encoder);
    QStringList dofs;
    for (const char* w : kDofWords) dofs << uiText("Kinetica", w);
    f.choice(uiText("Kinetica", "Мерит"), dofs, [&s] { return s.dof; }, [&s](double v) { s.dof = int(v); }).name("sensorDof").shown(is({SensorKind::Encoder, SensorKind::Effort}));
    f.choice(uiText("Kinetica", "Относительно"), [this, &s] {
        std::vector<FieldForm::Option> out{{uiText("Kinetica", "мир"), 0}};
        for (const Entity& e : graph_.entities)
            if (e.id != s.parent) out.push_back({QString::fromStdString(e.name), double(e.id)});
        return out;
    }, [&s] { return s.against; }, [&s](double v) { s.against = uint32_t(v); })
        .name("sensorAgainst").shown([this, &s, encoder] { return encoder() && !findJoint(graph_, s.parent); })
        .tip(uiText("Kinetica", "Относительно чего мерить поворот или ход: другого тела или мира"));
    // A camera's picture and lens (a stereo camera's too, but for its lens: a pair is rectified): what a datasheet or a
    // calibration gives - the angle, the pixels, the principal point - and OpenCV's D, k1 k2 p1 p2 k3 k4 k5 k6 (devices/Lens.h).
    const auto camera = is({SensorKind::Camera, SensorKind::Stereo}), mono = is({SensorKind::Camera});
    f.number(uiText("Kinetica", "Угол обзора"), 1, 169, 1, 1, [&s] { return s.fovDeg; }, [&s](double v) { s.fovDeg = Real(v); })
        .name("sensorFov").unit(QString::fromUtf8(" °")).shown(camera).tip(uiText("Kinetica", "Угол по горизонтали; по вертикали он следует из разрешения: пиксели квадратные"));
    // The same angle as a calibration gives it: fx of K, in pixels (a tester had to turn his K into an angle by hand).
    f.number(uiText("Kinetica", "Фокус fx = fy"), 1, 100000, 1, 1, [&s] { return s.lens.focalFor(s.width, s.fovDeg); },
             [&s](double v) { s.fovDeg = s.lens.fovFor(s.width, Real(v)); })
        .name("sensorFocal").unit(uiText("Kinetica", " пикс")).shown(camera)
        .tip(uiText("Kinetica", "fx из калибровки (матрица K); пиксели квадратные - fy тот же. Меняет угол обзора: это одно и то же число"));
    f.number(uiText("Kinetica", "Ширина кадра"), 16, 4096, 16, 0, [&s] { return s.width; }, [&s](double v) { s.width = int(v); })
        .name("sensorWidth").unit(uiText("Kinetica", " пикс")).shown(camera);
    f.number(uiText("Kinetica", "Высота кадра"), 16, 4096, 16, 0, [&s] { return s.height; }, [&s](double v) { s.height = int(v); })
        .name("sensorHeight").unit(uiText("Kinetica", " пикс")).shown(camera);
    f.number(uiText("Kinetica", "База"), 0.005, 2, 0.005, 3, [&s] { return s.baseline; }, [&s](double v) { s.baseline = Real(v); })
        .name("sensorBaseline").unit(uiText("Kinetica", " м")).shown(is({SensorKind::Stereo})).tip(uiText("Kinetica", "Расстояние между глазами"));
    f.number(uiText("Kinetica", "Главная точка x"), -1, 4096, 0.5, 2, [&s] { return s.cx; }, [&s](double v) { s.cx = Real(v); })
        .name("sensorCx").unit(uiText("Kinetica", " пикс")).shown(camera).tip(uiText("Kinetica", "Куда смотрит ось линзы, от центра левого пикселя; меньше 0 — середина кадра"));
    f.number(uiText("Kinetica", "Главная точка y"), -1, 4096, 0.5, 2, [&s] { return s.cy; }, [&s](double v) { s.cy = Real(v); })
        .name("sensorCy").unit(uiText("Kinetica", " пикс")).shown(camera).tip(uiText("Kinetica", "От центра верхнего пикселя; меньше 0 — середина кадра"));
    for (const char* axis : {"sensorCx", "sensorCy"}) // -1, the picture's middle, in words: «-1,00 px» read as a broken number
        if (auto* box = f.findChild<QDoubleSpinBox*>(axis)) box->setProperty("ownSpecial", uiText("Kinetica", "середина кадра")), box->setSpecialValueText(uiText("Kinetica", "середина кадра"));
    const char* lensWords[8] = {"k1", "k2", "p1", "p2", "k3", "k4", "k5", "k6"};
    const char* lensTips[8] = {QT_TRANSLATE_NOOP("Kinetica", "Радиальная дисторсия при r²: меньше 0 — бочка, больше — подушка"), QT_TRANSLATE_NOOP("Kinetica", "Радиальная при r⁴"),
                               QT_TRANSLATE_NOOP("Kinetica", "Тангенциальная: линза наклонена к матрице"), QT_TRANSLATE_NOOP("Kinetica", "Тангенциальная: линза наклонена к матрице"),
                               QT_TRANSLATE_NOOP("Kinetica", "Радиальная при r⁶"), QT_TRANSLATE_NOOP("Kinetica", "Рациональная модель, знаменатель при r²: из заводской калибровки"),
                               QT_TRANSLATE_NOOP("Kinetica", "Рациональная модель, знаменатель при r⁴"), QT_TRANSLATE_NOOP("Kinetica", "Рациональная модель, знаменатель при r⁶")};
    // The lens: a pinhole's polynomial (OpenCV's 5 or 8 numbers) or a fisheye's (its 4) - one switch between them, each
    // with its own numbers; a switch starts the other model from no bending (its numbers mean other things).
    const auto pinhole = [&s] { return s.kind == SensorKind::Camera && !s.lens.fisheye; };
    const auto fisheye = [&s] { return s.kind == SensorKind::Camera && s.lens.fisheye; };
    f.toggle(uiText("Kinetica", "Рыбий глаз"), [&s] { return s.lens.fisheye; }, [&s](double on) { s.lens = {}, s.lens.fisheye = on != 0; })
        .name("sensorFisheye").shown(mono)
        .tip(uiText("Kinetica", "Линза рыбий глаз (cv::fisheye, Kannala–Brandt; в ROS equidistant): угол луча, а не тангенс - видит шире 110°, до 170°"));
    for (size_t k = 0; k < 8; ++k)
        f.number(QString(uiText("Kinetica", "Линза ")) + lensWords[k], -100, 100, 0.01, 6, [&s, k] { return s.lens.D[k]; }, [&s, k](double v) { s.lens.D[k] = Real(v); })
            .name(QString("sensorLens_") + lensWords[k]).shown(pinhole).tip(uiText("Kinetica", lensTips[k]));
    for (size_t k = 0; k < 4; ++k) // a fisheye's k1..k4: theta_d = theta (1 + k1 theta^2 + k2 theta^4 + k3 theta^6 + k4 theta^8)
        f.number(QString(uiText("Kinetica", "Рыбий глаз k")) + QString::number(k + 1), -10, 10, 0.001, 6, [&s, k] { return s.lens.D[k]; }, [&s, k](double v) { s.lens.D[k] = Real(v); })
            .name(QString("sensorFisheye_k") + QString::number(k + 1)).shown(fisheye)
            .tip(uiText("Kinetica", "Угол в кадре θd = θ(1 + k1θ² + k2θ⁴ + k3θ⁶ + k4θ⁸); все 0 - равноугольная линза"));
    // Its picture made straight again, as a robot's software does (undistort; ROS' image_rect): the crop alpha - 0 every pixel
    // valid, 1 every pixel kept (black where the lens has none).
    f.toggle(uiText("Kinetica", "Выпрямлять кадр"), [&s] { return s.rectify >= 0; }, [&s](double on) { s.rectify = on != 0 ? std::max(s.rectify, Real(0)) : Real(-1); })
        .name("sensorRectify").shown(mono).tip(uiText("Kinetica", "Кадр выпрямляется обратно через модель линзы, как cv2.undistort и image_rect в ROS: прямые линии снова прямые"));
    f.number(uiText("Kinetica", "Обрезка"), 0, 1, 0.05, 2, [&s] { return std::max(s.rectify, Real(0)); }, [&s](double v) { s.rectify = Real(v); })
        .name("sensorRectifyAlpha").shown([&s] { return s.kind == SensorKind::Camera && s.rectify >= 0; })
        .tip(uiText("Kinetica", "0 — кадр обрезан до годных пикселей: угол меньше, чёрных краёв нет; 1 — сохранены все пиксели, по краям чёрные поля"));
    // A lidar's drawings in the view, as Isaac Sim's drawPoints and drawLines: the dots where its rays met surfaces, the rays
    // themselves - with the marks off too; the robot reads its ranges either way.
    f.toggle(uiText("Kinetica", "Точки попаданий"), [&s] { return s.hits; }, [&s](double on) { s.hits = on != 0; })
        .name("sensorHits").shown(is({SensorKind::Lidar}))
        .tip(uiText("Kinetica", "Точка там, где луч встретил поверхность: так видно, что видит лидар. Рисуется и с выключенными метками; на показания не влияет"));
    f.toggle(uiText("Kinetica", "Лучи"), [&s] { return s.rays; }, [&s](double on) { s.rays = on != 0; })
        .name("sensorRays").shown(is({SensorKind::Lidar}))
        .tip(uiText("Kinetica", "Лучи от лидара до того, что они встретили, полупрозрачным веером. Рисуются и с выключенными метками; на показания не влияют"));
    f.toggle(uiText("Kinetica", "Луч и эхо"), [&s] { return s.beam; }, [&s](double on) { s.beam = on != 0; })
        .name("sensorBeam").shown(is({SensorKind::Sonar}))
        .tip(uiText("Kinetica", "Конус луча до эха; эха нет — бледный до предела дальности, как Range в RViz. Рисуется и с выключенными метками; на показания не влияет"));
    f.toggle(uiText("Kinetica", "Сила нажатия"), [&s] { return s.force; }, [&s](double on) { s.force = on != 0; })
        .name("sensorForce").shown(is({SensorKind::Touch}))
        .tip(uiText("Kinetica", "Стрелка силы, что жмёт на площадку, 1 см на ньютон. Рисуется и с выключенными метками; на показания не влияет"));
    // A stereo camera's output: one row of the «Стерео» panel, its pictures and the depth found from them.
    f.toggle(uiText("Kinetica", "Глубина в панели «Стерео»"), [&s] { return s.depth; }, [&s](double on) { s.depth = on != 0; })
        .name("sensorDepthOn").shown(is({SensorKind::Stereo}))
        .tip(uiText("Kinetica", "Камера выводит в панель «Стерео» свои кадры и найденную по ним глубину, по одному выводу на камеру. Выключите - панель её не считает"));
    // The datasheet: a model of the kind's table, its numbers into the sensor, each to be typed over.
    const auto models = [&s] { return sensorCatalog().models(s.kind); };
    f.choice(uiText("Kinetica", "Модель"), [&s, models] {
        std::vector<FieldForm::Option> out;
        for (const SensorModel* m : models())
            out.push_back({QString::fromStdString(m->name) + (m->name == s.model && !specMatches(s, *m) ? uiText("Kinetica", " (числа изменены)") : ""), double(out.size())});
        if (!sensorCatalog().find(s.kind, s.model)) out.push_back({s.model.empty() ? QString(uiText("Kinetica", "свои числа")) : QString::fromStdString(s.model) + uiText("Kinetica", " (нет в таблице)"), -1});
        return out;
    }, [&s, models] {
        const auto all = models();
        const auto at = std::find_if(all.begin(), all.end(), [&s](const SensorModel* m) { return m->name == s.model; });
        return at == all.end() ? -1.0 : double(at - all.begin());
    }, [&s, models](double k) {
        if (k >= 0 && size_t(k) < models().size()) applyModel(s, *models()[size_t(k)]);
    }).name("sensorModel").shown([&s] { return !specFields(s.kind).empty(); })
        .tip(uiText("Kinetica", "Модель — строка таблицы data/sensors/<вид>.csv: её числа из техописания переносятся в датчик, каждое можно поправить"));
    for (SensorKind kind : kTableKinds)
        for (const Field& field : specFields(kind)) {
            const std::string key = field.key;
            f.number(uiText("Kinetica", field.label.c_str()), field.min, field.max, field.step, field.decimals, [&s, key] { return double(specValue(s, key)); },
                     [&s, key](double v) { s.spec[key] = Real(v); })
                .unit(QString::fromStdString(" " + (UiLanguage::active() == "en" ? field.unit : unitText(field.unit))))
                .name(QString::fromStdString("spec_" + key)).shown([&s, kind] { return s.kind == kind; });
        }
    f.note([&s] {
        const SensorModel* m = sensorCatalog().find(s.kind, s.model);
        return m && !m->source.empty() ? uiText("Kinetica", "Источник: ") + QString::fromStdString(m->source) : QString();
    }).name("roleRowLabel").shown([&s] { return !specFields(s.kind).empty(); });
    f.toggle(uiText("Kinetica", "Шум и смещения по паспорту"), [&s] { return s.noise; }, [&s](double on) { s.noise = on != 0; }).name("sensorNoise").shown(noisy)
        .label([&s] { return s.kind == SensorKind::Sonar ? uiText("Kinetica", "Дрожание по паспорту") : s.kind == SensorKind::Lidar ? uiText("Kinetica", "Шум по паспорту") : uiText("Kinetica", "Шум и смещения по паспорту"); })
        .tip(uiText("Kinetica", "Выключено — идеальный датчик: только для эталона и сравнения, управление робота так не читает"));
    f.number(uiText("Kinetica", "Зерно шума"), 0, 1e6, 1, 0, [&s] { return s.seed; }, [&s](double v) { s.seed = uint32_t(v); }).name("sensorSeed").shown(noisy)
        .tip(uiText("Kinetica", "Зерно шума: тот же номер — тот же экземпляр датчика. 0 — по id датчика"));
    sensorCard_->body()->addWidget(sensorFields_);
    sensorLive_ = new QLabel;
    sensorLive_->setFont(QFontDatabase::systemFont(QFontDatabase::FixedFont));
    sensorLive_->setWordWrap(true);
    sensorCard_->body()->addWidget(sensorLive_);
    connect(sensorCard_, &ComponentCard::removeClicked, this, &SceneBuilder::removeSelected);
    col->addWidget(sensorCard_);
    liveTimer_ = new QTimer(this);
    liveTimer_->setInterval(250);
    connect(liveTimer_, &QTimer::timeout, this, &SceneBuilder::pollLive);
    liveTimer_->start();
}

void SceneBuilder::fillSensorCard(const SceneObject& o) {
    const SensorObject* s = sensorById(o.id);
    sensorCard_->setVisible(s && selection_.size() == 1);
    if (!s) return;
    sensorDraft_ = *s;
    const JointObject* j = findJoint(graph_, s->parent);
    const SceneObject* carrier = findObject(graph_, s->parent);
    const QString on = j ? uiText("Kinetica", "на сочленении «") + QString::fromStdString(j->name) + "»" : carrier ? uiText("Kinetica", "на «") + QString::fromStdString(carrier->name) + "»"
                     : s->parent == 0 ? QString(uiText("Kinetica", "закреплён в мире")) : QString(uiText("Kinetica", "носитель удалён"));
    sensorMount_->setText(QString(uiText("Kinetica", kSensorNames[int(s->kind)])) + " · " + on + (j ? QString(uiText("Kinetica", " — место задаёт сочленение")) : QString()));
    sensorCard_->setIcon(deviceIcon(DeviceIcon(int(s->kind)), 22));
    sensorDepth_->setVisible(s->kind == SensorKind::Stereo);
    sensorThrough_->setVisible(s->kind == SensorKind::Stereo || s->kind == SensorKind::Camera);
    sensorThrough_->setChecked(lookingThrough() == s->id);
    sensorDepth_->setEnabled(s->depth); // a camera whose output is off has no row to open it on
    sensorFields_->fill();
    sensorLive_->setText(editing() ? uiText("Kinetica", "Показания — при пуске сцены: что читает робот и истина физики рядом") : "…");
}

// Four times a second while the scene plays: the selected joint's coordinate, target and effort, the selected
// battery's or driver's voltage and current, or the selected sensor's reading, read on the simulation's thread.
void SceneBuilder::pollLive() {
    const uint32_t id = selectedId_;
    const bool joint = findJoint(graph_, id) != nullptr;
    const bool battery = std::any_of(graph_.batteries.begin(), graph_.batteries.end(), [id](const BatteryObject& b) { return b.id == id; });
    const bool driver = std::any_of(graph_.drivers.begin(), graph_.drivers.end(), [id](const DriverObject& d) { return d.id == id; });
    if ((!joint && !battery && !driver && !sensorById(id)) || editing() || selection_.size() != 1) return;
    QPointer<SceneBuilder> self(this);
    QPointer<QLabel> shown(joint ? jointLive_ : battery ? batteryLive_ : driver ? driverLive_ : sensorLive_);
    const bool power = battery || driver;
    ctrl_->post([self, shown, id, joint, power](Simulation& s) {
        const QString text = joint ? jointLiveText(s, id) : power ? powerLiveText(s, id) : sensorLiveText(s, id);
        QMetaObject::invokeMethod(self, [self, shown, id, text] {
            if (self && shown && self->selectedId_ == id && !text.isEmpty()) shown->setText(text);
        }, Qt::QueuedConnection);
    });
}
