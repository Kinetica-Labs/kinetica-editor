// The «Стерео» panel (StereoPanel.h): the widget that shows a stereo pair and its depth, and the panel's pass - draw the pair,
// match it on a worker thread, show it.
#include "StereoPanel.h"
#include "SceneBuilder.h"
#include "UiLanguage.h"
#include "Resources.h"
#include "Viewport.h"
#include "devices/Inference.h"
#include "devices/ModelRecipe.h"

#include <QCheckBox>
#include <QComboBox>
#include <QDir>
#include <QFileInfo>
#include <QFileDialog>
#include <QPushButton>
#include <QSettings>
#include <QDoubleSpinBox>
#include <QElapsedTimer>
#include <QHBoxLayout>
#include <QLabel>
#include <QPainter>
#include <QPointer>
#include <QTimer>
#include <QVBoxLayout>

#include <algorithm>
#include <array>
#include <cmath>
#include <thread>

using ke::Real;

namespace {

ke::GrayImage gray(const QImage& image) {
    const QImage g = image.convertToFormat(QImage::Format_Grayscale8);
    ke::GrayImage out;
    out.width = g.width(), out.height = g.height(), out.pixels.resize(size_t(g.width()) * size_t(g.height()));
    for (int y = 0; y < g.height(); ++y) std::copy(g.constScanLine(y), g.constScanLine(y) + g.width(), out.pixels.begin() + ptrdiff_t(y) * g.width());
    return out;
}

int disparitiesFor(double focal, double baseline) { // down to 0.4 m, in the matcher's steps of 16
    return std::clamp(int(std::ceil(focal * baseline / 0.4 / 16.0)) * 16, 64, 256);
}

} // namespace

// What the panel shows: for every stereo camera of the scene its name, its two pictures (when asked for, side by side) and the depth as a heat map on the «turbo»
// scale - one scale and one bar for all. A plain widget painted with QPainter from pictures made already - not a second OpenGL widget: two of them in one window made
// Qt compose the window through its own contexts every frame, and with the display on another card than the renderer (PRIME) that took the whole window down to a few
// frames a second, whatever was drawn in it. The depth is coloured here from the disparity by a table of 256 colours: a fraction of a millisecond for 640 x 384.
class StereoView : public QWidget {
public:
    explicit StereoView(QWidget* parent) : QWidget(parent) {
        setMinimumSize(220, 300);
        setAttribute(Qt::WA_OpaquePaintEvent);
    }
    void setPair(uint32_t id, const QString& title, const QImage& left, const QImage& right) {
        Item& c = item(id, title);
        c.left = left.convertToFormat(QImage::Format_RGB32), c.right = right.convertToFormat(QImage::Format_RGB32);
        c.aspect = double(left.height()) / std::max(1, left.width());
        update();
    }
    void setDisparity(uint32_t id, const QString& title, const ke::DisparityMap& d, double focalTimesBaseline) {
        Item& c = item(id, title);
        c.disparity = d, c.fb = float(focalTimesBaseline);
        if (d.width > 0) c.aspect = double(d.height) / double(d.width);
        recolour(c), update();
    }
    void forgetExcept(const std::vector<uint32_t>& ids) { // a camera that is gone leaves nothing on the panel
        const size_t before = items_.size();
        items_.erase(std::remove_if(items_.begin(), items_.end(), [&](const Item& c) { return std::find(ids.begin(), ids.end(), c.id) == ids.end(); }), items_.end());
        if (items_.size() != before) update();
    }
    void clearAll() { items_.clear(), update(); }
    void setShowEyes(bool on) { showEyes_ = on, update(); } // the two pictures are the network's input; showing them is for a person who wants to see them
    // A failed pass says so where the depth would be - never a depth of an older pass under a new setting.
    void setFailure(const QString& why) { failure_ = why, update(); }
    void setRange(double nearMeters, double farMeters) {
        near_ = float(nearMeters), far_ = float(farMeters);
        for (Item& c : items_) recolour(c);
        update();
    }

protected:
    void paintEvent(QPaintEvent*) override {
        QPainter p(this);
        p.fillRect(rect(), QColor(23, 26, 31));
        p.setRenderHint(QPainter::SmoothPixmapTransform, true);
        const int W = width(), H = height();
        constexpr int kMargin = 8, kTitle = 16, kBar = 12, kTicks = 16, kGap = 6;
        const int n = std::max<int>(1, int(items_.size()));
        double a = 0.5625;
        for (const Item& c : items_) a = c.aspect;
        // A row a camera: its left eye and its depth side by side (the depth alone when the eye is off), as wide as the panel lets it; narrower only when the rows
        // would not fit the height. No margins to fill by hand: the panel grows with the dock.
        const int cols = showEyes_ ? 2 : 1;
        const int usable = W - 2 * kMargin - (cols - 1) * kGap;
        const int fixed = n * (kTitle + kGap) + (kTitle + kBar + kTicks + kGap) + 2 * kMargin;
        const int cell = std::max(40, std::min(usable / cols, int((H - fixed) / (n * a))));
        const int ch = int(cell * a), rowW = cols * cell + (cols - 1) * kGap, x0 = (W - rowW) / 2;
        QFont font = p.font();
        font.setPointSizeF(8.5);
        p.setFont(font);
        p.setPen(QColor(200, 205, 215));
        int y = kMargin;
        QRect firstDepth;
        if (items_.empty()) {
            p.drawText(QRect(x0, y, rowW, ch), Qt::AlignCenter, uiText("Kinetica", "В сцене нет стереокамеры\n(добавьте её: assembly_camera)"));
            y += ch + kTitle + kGap;
        }
        for (const Item& c : items_) {
            y += kTitle;
            p.drawText(x0, y - 3, c.title);
            int x = x0;
            if (showEyes_) {
                const QRect eye(x, y, cell, ch);
                if (!c.left.isNull()) p.drawImage(eye, c.left);
                x += cell + kGap;
            }
            const QRect depth(x, y, cell, ch);
            if (firstDepth.isNull()) firstDepth = depth;
            if (!c.depth.isNull() && failure_.isEmpty()) p.drawImage(depth, c.depth);
            y += ch + kGap;
        }
        if (!failure_.isEmpty() && !firstDepth.isNull()) {
            p.setPen(QColor(240, 120, 110));
            p.drawText(firstDepth.adjusted(6, 0, -6, 0), Qt::AlignCenter | Qt::TextWordWrap, failure_);
            p.setPen(QColor(200, 205, 215));
        }
        const int pw = rowW;
        y += kTitle;
        p.drawText(x0, y - 3, uiText("Kinetica", "Глубина, м (оценка матчера)"));
        const int barTop = y + 2;
        const QRect bar(x0, barTop, pw, kBar);
        for (int x = 0; x < bar.width(); ++x) p.fillRect(bar.x() + x, bar.y(), 1, bar.height(), turboColor(double(x) / std::max(1, bar.width() - 1)));
        for (int i = 0; i <= 4; ++i) {
            const double z = near_ + (far_ - near_) * i / 4.0;
            p.drawText(QRect(x0 + int(pw * i / 4.0) - 20, barTop + kBar + 1, 40, kTicks), Qt::AlignHCenter | Qt::AlignTop, QString::number(z, 'f', 1));
        }
    }

private:
    struct Item {
        uint32_t id = 0;
        QString title;
        QImage left, right, depth;
        ke::DisparityMap disparity;
        float fb = 1;        // f B in pixel metres: the distance of a disparity d is fb / d
        double aspect = 0.6; // height / width of its pictures
    };
    Item& item(uint32_t id, const QString& title) { // by the sensor's id, in the order of the ids: the panel does not reshuffle while the cameras are served in turn
        auto it = std::find_if(items_.begin(), items_.end(), [id](const Item& c) { return c.id == id; });
        if (it == items_.end()) {
            Item c;
            c.id = id;
            it = items_.insert(std::upper_bound(items_.begin(), items_.end(), id, [](uint32_t v, const Item& x) { return v < x.id; }), std::move(c));
        }
        it->title = title;
        return *it;
    }
    static QRgb turboColor(double t) {
        const ke::Rgb8 c = ke::turbo(Real(t));
        return qRgb(c.r, c.g, c.b);
    }
    // The depth picture from the disparity: Z = f B / d on the scale from near to far, 256 colours, the dark of "nothing" where the matcher found none.
    void recolour(Item& c) {
        if (c.disparity.width <= 0 || c.disparity.height <= 0) return c.depth = QImage(), void();
        static const std::array<QRgb, 256> table = [] {
            std::array<QRgb, 256> t{};
            for (int i = 0; i < 256; ++i) t[size_t(i)] = turboColor(i / 255.0);
            return t;
        }();
        if (c.depth.width() != c.disparity.width || c.depth.height() != c.disparity.height) c.depth = QImage(c.disparity.width, c.disparity.height, QImage::Format_RGB32);
        const float span = std::max(far_ - near_, 1e-3f);
        for (int y = 0; y < c.disparity.height; ++y) {
            QRgb* row = reinterpret_cast<QRgb*>(c.depth.scanLine(y));
            const Real* d = c.disparity.disparity.data() + size_t(y) * size_t(c.disparity.width);
            for (int x = 0; x < c.disparity.width; ++x)
                row[x] = d[x] <= 0 ? qRgb(15, 15, 18) : table[size_t(std::clamp(int((c.fb / float(d[x]) - near_) / span * 255.0f + 0.5f), 0, 255))];
        }
    }
    std::vector<Item> items_;
    bool showEyes_ = false;
    QString failure_;
    float near_ = 0.5f, far_ = 6.0f;
};

StereoPanel::StereoPanel(Viewport* view, SceneBuilder* builder, QWidget* parent) : QWidget(parent), view_(view), builder_(builder) {
    setObjectName("stereoPanel");
    auto* box = new QVBoxLayout(this);
    box->setContentsMargins(4, 4, 4, 4);
    gl_ = new StereoView(this);
    gl_->setObjectName("stereoGl");
    box->addWidget(gl_, 1);
    auto* who = new QHBoxLayout;
    who_ = new QComboBox(this);
    who_->setObjectName("stereoWho");
    who_->setToolTip(uiText("Kinetica", "Кто считает глубину по паре: алгоритм или нейросеть; список - таблица матчеров ядра"));
    for (const std::string& word : ke::stereoMatchers()) who_->addItem(QString::fromStdString(ke::stereoMatcherTitle(word)), QString::fromStdString(word));
    modelButton_ = new QPushButton(uiText("Kinetica", "Модель…"), this);
    modelButton_->setObjectName("stereoModel");
    modelButton_->setToolTip(uiText("Kinetica", "Файл нейросети (.engine для TensorRT): движок под него выбирается по расширению"));
    auto* add = new QPushButton(uiText("Kinetica", "＋ Камера"), this);
    add->setObjectName("stereoAdd");
    add->setToolTip(uiText("Kinetica", "Поставить стереокамеру: на выбранное тело (гранью к виду) или, если ничего не выбрано, туда, где стоит вид"));
    connect(add, &QPushButton::clicked, this, [this] { builder_->addStereoCameraHere(), lastFrame_ = nullptr; }); // the next tick draws it
    who->addWidget(add);
    who->addWidget(who_, 1);
    engine_ = new QComboBox(this);
    engine_->setObjectName("stereoEngine");
    engine_->setToolTip(uiText("Kinetica", "Чем запускать нейросеть: движок инференса (по умолчанию - тот, что читает файл модели); список - движки, собранные в программу"));
    engine_->addItem(uiText("Kinetica", "Движок: авто"), QString());
    for (const std::string& word : ke::inferenceEngines())
        if (ke::inferenceEngineListed(word)) engine_->addItem(QString::fromStdString(ke::inferenceEngineTitle(word)), QString::fromStdString(word));
    who->addWidget(engine_);
    connect(engine_, &QComboBox::currentIndexChanged, this, [this] { matcher_.reset(), lastFrame_ = nullptr; });
    who->addWidget(modelButton_);
    box->addLayout(who);
    model_ = QSettings().value("stereo/model").toString();
    if (model_.isEmpty()) model_ = qEnvironmentVariable("KE_STEREO_MODEL");
    if (model_.isEmpty()) { // the folder people keep their depth networks in, when it is there
        const QDir dir(QDir::home().filePath("DATA-MODELS_NN"));
        for (const char* pattern : {"lightstereo_opt_256x512_fp16.engine", "lightstereo*256x512*.engine", "lightstereo*.engine"}) { // the fast one first (a pair in about 4 ms): in this order, not the folder's
            const QStringList found = dir.entryList({pattern}, QDir::Files);
            if (!found.isEmpty()) {
                model_ = dir.filePath(found.first());
                break;
            }
        }
    }
    const auto sync = [this] {
        const bool network = ke::stereoMatcherNeedsModel(matcherWord().toStdString());
        modelButton_->setVisible(network);
        engine_->setVisible(network);
        modelButton_->setText(model_.isEmpty() ? uiText("Kinetica", "Модель…") : QFileInfo(model_).fileName());
    };
    connect(who_, &QComboBox::currentIndexChanged, this, [this, sync] { matcher_.reset(), lastFrame_ = nullptr, sync(); });
    connect(modelButton_, &QPushButton::clicked, this, [this, sync] {
        const QString file = QFileDialog::getOpenFileName(this, uiText("Kinetica", "Файл нейросети"), model_, uiText("Kinetica", "Модели (*.engine *.plan *.onnx *.xml);;Все файлы (*)"));
        if (!file.isEmpty()) chooseModel(file), QSettings().setValue("stereo/model", file), sync(); // a person's choice is remembered; a test's is not
    });
    sync();
    auto* row = new QHBoxLayout;
    live_ = new QCheckBox(uiText("Kinetica", "Считать"), this);
    live_->setObjectName("stereoLive");
    live_->setChecked(true);
    live_->setToolTip(uiText("Kinetica", "Пара рисуется и сопоставляется несколько раз в секунду, пока панель открыта"));
    near_ = new QDoubleSpinBox(this);
    far_ = new QDoubleSpinBox(this);
    for (QDoubleSpinBox* s : {near_, far_}) s->setRange(0.1, 100), s->setDecimals(1), s->setSingleStep(0.5), s->setSuffix(" m");
    near_->setValue(0.5), far_->setValue(6.0);
    near_->setObjectName("stereoNear"), far_->setObjectName("stereoFar");
    near_->setToolTip(uiText("Kinetica", "Шкала глубины: синий - этот предел, красный - дальний"));
    row->addWidget(live_);
    eyes_ = new QCheckBox(uiText("Kinetica", "Кадры глаз"), this);
    eyes_->setChecked(true); // the left eye of every camera beside its depth; off: the depths alone
    eyes_->setObjectName("stereoEyes");
    eyes_->setToolTip(uiText("Kinetica", "Показать левый и правый кадры над глубиной. Сети они нужны всегда, смотреть их не обязательно"));
    connect(eyes_, &QCheckBox::toggled, this, [this](bool on) { gl_->setShowEyes(on), lastFrame_ = nullptr; });
    gl_->setShowEyes(true);
    row->addWidget(eyes_);
    row->addStretch(1);
    row->addWidget(new QLabel(uiText("Kinetica", "Шкала:"), this));
    row->addWidget(near_);
    row->addWidget(far_);
    box->addLayout(row);
    status_ = new QLabel(uiText("Kinetica", "В сцене нет стереокамеры. Нажмите «＋ Камера»: она встанет туда, где вы смотрите."), this);
    status_->setObjectName("stereoStatus");
    status_->setWordWrap(true);
    box->addWidget(status_);
    const auto rescale = [this] { setRange(near_->value(), far_->value()); };
    connect(near_, &QDoubleSpinBox::valueChanged, this, rescale);
    connect(far_, &QDoubleSpinBox::valueChanged, this, rescale);
    timer_ = new QTimer(this);
    timer_->setInterval(4); // polled fast: a pass starts as soon as the last is done and the scene has a new frame; nothing runs while nothing changes
    connect(timer_, &QTimer::timeout, this, &StereoPanel::tick);
    timer_->start();
}

StereoPanel::~StereoPanel() = default;

void StereoPanel::setRange(double nearMeters, double farMeters) {
    near_->blockSignals(true), far_->blockSignals(true);
    near_->setValue(nearMeters), far_->setValue(std::max(farMeters, nearMeters + 0.5));
    near_->blockSignals(false), far_->blockSignals(false);
    gl_->setRange(near_->value(), far_->value());
}

QImage StereoPanel::grabPicture() { return gl_->grab().toImage(); }

// The GPU-resident pass: the pair drawn at the network's size, made its input by a shader, the network run on those textures and its answer a texture the
// panel draws as it is - nothing read back, nothing uploaded, the window's thread only issues the commands. False when this matcher or this engine has no such
// way (the caller goes the way of the processor), or when the card is still on the last pass (`why` empty: the next frame).
bool StereoPanel::gpuPass(int sensorId, QString* why) {
    if (why) why->clear();
    const std::shared_ptr<ke::StereoMatcher> matcher = matcherFor(matcherDisparities_ ? matcherDisparities_ : 128);
    if (!matcher) return false;
    if (gpu_ == 0) { // asked once a matcher: it opens its model here (the one slow step)
        std::string error;
        gpu_ = matcher->gpuInput(gpuInput_, error) ? 1 : 2;
        if (gpu_ == 2 && why) *why = QString::fromStdString(error);
    }
    if (gpu_ != 1) return false;
    const std::shared_ptr<const ke::Frame>& frame = view_->snapshot();
    const ke::SensorVis* found = nullptr;
    if (frame)
        for (const ke::SensorVis& s : frame->sensors)
            if (s.kind == 6 && (sensorId > 0 ? int(s.id) == sensorId : (!found || s.id == builder_->selectedId()))) found = &s;
    if (!found) return false; // the way of the processor says so
    Viewport::StereoInput in;
    in.width = gpuInput_.width, in.height = gpuInput_.height, in.scale = gpuInput_.scale;
    for (int k = 0; k < 3; ++k) in.mean[k] = gpuInput_.mean[k], in.deviation[k] = gpuInput_.deviation[k];
    QElapsedTimer clock;
    clock.start();
    std::string error;
    bool busy = false;
    Viewport::StereoTextures textures;
    std::vector<float> answer;
    const bool ok = view_->renderStereoOnGpu(*found, in, [&](const Viewport::StereoTextures& t) { return matcher->computeOnGl(t.left, t.right, t.disparity, error); }, &textures, &busy, &answer);
    if (busy) return true; // the card is still on the last pass: this frame is let go, not an error
    if (!ok) {
        if (why) *why = QString::fromStdString(error.empty() ? "the pair could not be drawn on the GPU" : error);
        gpu_ = 2; // this matcher goes the way of the processor from now on
        return false;
    }
    lastFrame_ = frame.get();
    renderMs_ = double(clock.nsecsElapsed()) * 1e-6;
    stages_ = {renderMs_, 0, 0, 0};
    focal_ = 0.5 * gpuInput_.width / std::tan(double(found->fovDeg) * M_PI / 360.0), baseline_ = double(found->baseline);
    ++passes_;
    gpuClock_.restart(); // the interval counts from the end of this pass
    gpuShown_ = true;
    gl_->setFailure(QString());
    status_->setStyleSheet(QString());
    ke::DisparityMap map;
    map.width = in.width, map.height = in.height, map.disparity.resize(answer.size());
    for (size_t i = 0; i < answer.size(); ++i) map.disparity[i] = answer[i] > 0.1f ? Real(answer[i]) : ke::DisparityMap::kNone;
    gl_->setDisparity(found->id, titleOf(found->id), map, focal_ * baseline_);
    if (!fpsClock_.isValid()) fpsClock_.start();
    ++fpsPasses_;
    if (fpsClock_.elapsed() >= 500) fps_ = 1000.0 * fpsPasses_ / double(fpsClock_.restart()), fpsPasses_ = 0;
    status_->setText(QString(uiText("Kinetica", "Датчик №%1, всё на видеокарте: сеть %2×%3, f = %4 px, база %5 см. Выдача команд %6 мс (%7)%8"))
                         .arg(found->id).arg(gpuInput_.width).arg(gpuInput_.height).arg(focal_, 0, 'f', 0).arg(baseline_ * 100, 0, 'f', 1).arg(renderMs_, 0, 'f', 1)
                         .arg(QString::fromStdString(matcher->name())).arg(fps_ >= 1 ? QString(". ") + QString(uiText("Kinetica", "%1 к/с")).arg(fps_, 0, 'f', 0) : QString()));
    return true;
}

bool StereoPanel::capture(int sensorId, Job& job, QString* why) {
    const std::shared_ptr<const ke::Frame>& frame = view_->snapshot();
    const ke::SensorVis* found = nullptr;
    if (frame) {
        for (const ke::SensorVis& s : frame->sensors) {
            if (s.kind != 6) continue;
            if (sensorId > 0 ? int(s.id) == sensorId : (!found || s.id == builder_->selectedId())) found = &s;
        }
    }
    if (!found) {
        if (why) *why = uiText("Kinetica", "В сцене нет стереокамеры. Нажмите «＋ Камера»: она встанет туда, где вы смотрите.");
        return false;
    }
    QElapsedTimer clock;
    clock.start();
    if (!view_->renderStereo(*found, job.left, job.right)) {
        if (why) *why = uiText("Kinetica", "картинку не удалось нарисовать");
        return false;
    }
    renderMs_ = double(clock.nsecsElapsed()) * 1e-6;
    gpuClock_.restart(); // the interval of the limiter in tick() counts from the end of a pass, either way
    job.sensor = *found;
    job.focal = 0.5 * found->width / std::tan(double(found->fovDeg) * M_PI / 360.0);
    job.baseline = double(found->baseline);
    lastFrame_ = frame.get();
    return true;
}

QString StereoPanel::titleOf(uint32_t sensor) const {
    for (const ke::SensorObject& s : builder_->graph().sensors)
        if (s.id == sensor) return QString::fromStdString(s.name);
    return QString("#%1").arg(sensor);
}

void StereoPanel::showEyes(bool on) { eyes_->setChecked(on); }

bool StereoPanel::chooseEngine(const QString& word) {
    const int i = engine_->findData(word);
    if (i < 0) return false;
    engine_->setCurrentIndex(i);
    return true;
}

QString StereoPanel::matcherWord() const { return who_->currentData().toString(); }

bool StereoPanel::chooseMatcher(const QString& word) {
    const int i = who_->findData(word);
    if (i < 0) return false;
    who_->setCurrentIndex(i);
    return true;
}

void StereoPanel::chooseModel(const QString& file) {
    model_ = file;
    matcher_.reset(), lastFrame_ = nullptr;
}

std::shared_ptr<ke::StereoMatcher> StereoPanel::matcherFor(int disparities) {
    // One matcher serves every camera of the scene: it is made again only when a camera needs a wider search than it has. (It was made again whenever the camera in turn
    // changed - each has its own range - and a network model was loaded again and again, 0.7 s a time, while the worker of the pass before still used the old one: the crash.)
    if (!matcher_ || disparities > matcherDisparities_) {
        disparities = std::max(disparities, matcherDisparities_);
        ke::StereoSettings settings;
        settings.maxDisparity = disparities;
        settings.model = model_.toStdString();
        settings.engine = engine_->currentData().toString().toStdString();
        settings.recipe = ke::ModelRecipe::find(settings.model, resourceDir("data").toStdString() + "/models");
        const QString word = matcherWord();
        if (!word.isEmpty()) matcher_ = ke::makeStereoMatcher(word.toStdString(), settings);
        gpu_ = 0;
        matcherDisparities_ = disparities;
    }
    return matcher_;
}

bool StereoPanel::refreshNow(int sensor, QString* why) {
    Job job;
    if (!capture(sensor, job, why)) return false;
    const std::shared_ptr<ke::StereoMatcher> matcher = matcherFor(disparitiesFor(job.focal, job.baseline));
    if (!matcher) {
        if (why) *why = uiText("Kinetica", "ни один матчер не собран (нужен OpenCV)");
        return false;
    }
    ke::DisparityMap disparity;
    std::string error;
    QElapsedTimer clock;
    clock.start();
    if (!matcher->compute(gray(job.left), gray(job.right), disparity, error)) {
        if (why) *why = QString::fromStdString(error);
        return false;
    }
    shown(job, std::move(disparity), double(clock.nsecsElapsed()) * 1e-6, QString::fromStdString(matcher->name()));
    return true;
}

void StereoPanel::matchAsync(Job job) {
    const std::shared_ptr<ke::StereoMatcher> matcher = matcherFor(disparitiesFor(job.focal, job.baseline));
    if (!matcher) return;
    busy_ = true;
    QPointer<StereoPanel> self(this);
    std::thread([self, matcher, job = std::move(job)]() mutable {
        ke::DisparityMap disparity;
        std::string error;
        QElapsedTimer clock;
        clock.start();
        const ke::GrayImage grayLeft = gray(job.left), grayRight = gray(job.right);
        const double greyMs = double(clock.nsecsElapsed()) * 1e-6;
        const bool ok = matcher->compute(grayLeft, grayRight, disparity, error);
        const double ms = double(clock.nsecsElapsed()) * 1e-6 - greyMs; // the matcher's own time, the grey conversion apart
        job.greyMs = greyMs;
        const QString name = QString::fromStdString(matcher->name());
        if (!self) return;
        QMetaObject::invokeMethod(self.data(), [self, job = std::move(job), disparity = std::move(disparity), ms, name, ok, error]() mutable {
            if (!self) return;
            if (ok) self->shown(job, std::move(disparity), ms, name);
            else self->failed(QString::fromStdString(error));
            self->busy_ = false;
            if (self->next_) { // the pair drawn meanwhile goes straight on
                Job waiting = std::move(*self->next_);
                self->next_.reset();
                self->matchAsync(std::move(waiting));
            }
        }, Qt::QueuedConnection);
    }).detach();
}

void StereoPanel::failed(const QString& why) {
    gl_->setFailure(why);
    status_->setStyleSheet("color: #f07a6e");
    status_->setText(why);
}

void StereoPanel::shown(const Job& job, ke::DisparityMap disparity, double matchMs, const QString& matcher) {
    QElapsedTimer showClock;
    showClock.start();
    gl_->setFailure(QString());
    status_->setStyleSheet(QString());
    if (!fpsClock_.isValid()) fpsClock_.start();
    ++fpsPasses_;
    if (fpsClock_.elapsed() >= 500) fps_ = 1000.0 * fpsPasses_ / double(fpsClock_.restart()), fpsPasses_ = 0; // passes shown a second
    disparity_ = std::move(disparity);
    focal_ = job.focal, baseline_ = job.baseline, matchMs_ = matchMs;
    ++passes_;
    stages_.draw = renderMs_, stages_.grey = job.greyMs, stages_.match = matchMs;
    if (eyes_->isChecked()) gl_->setPair(job.sensor.id, titleOf(job.sensor.id), job.left, job.right); // the pictures go to the screen only when they are shown
    gl_->setDisparity(job.sensor.id, titleOf(job.sensor.id), disparity_, job.focal * job.baseline);
    status_->setText(QString(uiText("Kinetica", "Датчик №%1, %2×%3, f = %4 px, база %5 см. Отрисовка пары %6 мс, сопоставление %7 мс (%8)%9"))
                         .arg(job.sensor.id).arg(job.sensor.width).arg(job.sensor.height).arg(job.focal, 0, 'f', 0).arg(job.baseline * 100, 0, 'f', 1)
                         .arg(renderMs_, 0, 'f', 1).arg(matchMs, 0, 'f', 0).arg(matcher).arg(fps_ >= 1 ? QString(". ") + QString(uiText("Kinetica", "%1 к/с")).arg(fps_, 0, 'f', 0) : QString()));
    stages_.show = double(showClock.nsecsElapsed()) * 1e-6;
}

void StereoPanel::tick() {
    if (!live_->isChecked() || !isVisible() || (busy_ && next_)) return;
    const std::shared_ptr<const ke::Frame>& frame = view_->snapshot();
    if (!frame || frame.get() == lastFrame_) return; // nothing new to look at
    // The window's thread draws the scene too, and a pass reads the picture back from the card, which stops the card's queue until it is read: so a pass is let go when
    // the last was too near - not before 1/20 s (20 passes a second is what a robot needs of its depth) and not before four times what the last pass took - and the panel never takes more than a fifth of the thread,
    // however many frames the scene gives (before this, the window fell to a frame a second with the panel open, whatever drew the depth).
    if (gpuClock_.isValid() && gpuClock_.elapsed() < std::max(50.0, 4.0 * renderMs_)) return;
    // The GPU-resident way is experimental: it shares OpenGL's textures with CUDA on the window's thread, and measured live (PRIME, a display on another card) it
    // stalls the window for a second at a time and once brought it down; the self-tests, with no display, run it clean. Off until it has a context and a thread of its own.
    static const bool gpuWay = qEnvironmentVariableIntValue("KE_GPU_STEREO") != 0;
    if (gpuWay && !eyes_->isChecked() && !busy_) { // the pictures of the eyes are asked for: the processor's way, they are read back; else the card does it all
        QString reason;
        if (gpuPass(0, &reason)) return;
        if (gpu_ == 2 && !reason.isEmpty() && !gpuWhyShown_) gpuWhyShown_ = true, status_->setToolTip(reason); // why this matcher is not on the GPU, for the curious
    }
    // Every stereo camera of the scene is served in turn, one pass each, so all their depths stand on the panel together.
    std::vector<uint32_t> cameras;
    for (const ke::SensorVis& s : frame->sensors)
        if (s.kind == 6) cameras.push_back(s.id);
    std::sort(cameras.begin(), cameras.end());
    gl_->forgetExcept(cameras);
    Job job;
    QString why;
    if (cameras.empty()) {
        gl_->clearAll();
        capture(0, job, &why); // says why there is nothing to show
        failed(why);
        return;
    }
    const uint32_t id = cameras[turn_++ % cameras.size()];
    if (!capture(int(id), job, &why)) {
        failed(why);
        return;
    }
    if (busy_) next_ = std::move(job);
    else matchAsync(std::move(job));
}
