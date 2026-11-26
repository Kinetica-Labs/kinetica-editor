// The «Стерео» panel (StereoPanel.h): the GL widget that draws a stereo pair and its depth on the GPU, and the panel's pass - draw the pair,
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
#include <QOpenGLFunctions>
#include <QOpenGLShaderProgram>
#include <QOpenGLTexture>
#include <QOpenGLVertexArrayObject>
#include <QOpenGLWidget>
#include <QPainter>
#include <QPointer>
#include <QTimer>
#include <QVBoxLayout>

#include <algorithm>
#include <cmath>
#include <thread>

using ke::Real;

namespace {

// One triangle over the panel's rectangle, three modes: a colour picture, the depth as a heat map (the disparity in, the distance and its
// colour made here), and the colour bar. The «turbo» polynomial is devices/StereoMatcher.h's.
const char* kVertex = R"(
out vec2 vUV;
void main() {
    vec2 p = vec2(float((gl_VertexID << 1) & 2), float(gl_VertexID & 2));
    vUV = p;
    gl_Position = vec4(p * 2.0 - 1.0, 0.0, 1.0);
}
)";
const char* kFragment = R"(
in vec2 vUV;
out vec4 o;
uniform int uMode;          // 0 a picture, 1 the depth, 2 the bar
uniform sampler2D uTex;
uniform float uFB, uNear, uFar; // f B in pixel metres, the scale's ends in metres
vec3 turbo(float t) {
    float t2 = t * t, t3 = t2 * t, t4 = t3 * t, t5 = t4 * t;
    return clamp(vec3(0.13572138 + 4.61539260 * t - 42.66032258 * t2 + 132.13108234 * t3 - 152.94239396 * t4 + 59.28637943 * t5,
                      0.09140261 + 2.19418839 * t + 4.84296658 * t2 - 14.18503333 * t3 + 4.27729857 * t4 + 2.82956604 * t5,
                      0.10667330 + 12.64194608 * t - 60.58204836 * t2 + 110.36276771 * t3 - 89.90310912 * t4 + 27.34824973 * t5), 0.0, 1.0);
}
void main() {
    if (uMode == 0) {
        o = vec4(texture(uTex, vUV).rgb, 1.0);
    } else if (uMode == 1) {
        float d = texture(uTex, vec2(vUV.x, 1.0 - vUV.y)).r; // the disparity's rows come from the picture's top
        if (d <= 0.0) o = vec4(0.06, 0.06, 0.07, 1.0);
        else o = vec4(turbo(clamp((uFB / d - uNear) / (uFar - uNear), 0.0, 1.0)), 1.0);
    } else {
        o = vec4(turbo(vUV.x), 1.0);
    }
}
)";

QImage gl8(const QImage& image) { return image.convertToFormat(QImage::Format_RGBA8888).mirrored(); } // rows from the bottom, as GL has them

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

class StereoGl : public QOpenGLWidget, protected QOpenGLFunctions {
public:
    explicit StereoGl(QWidget* parent) : QOpenGLWidget(parent) { setMinimumSize(220, 300); }

    void setPair(const QImage& left, const QImage& right) { left_ = gl8(left), right_ = gl8(right), pictures_ = true, aspect_ = double(left.height()) / std::max(1, left.width()); update(); }
    void setDisparity(const ke::DisparityMap& d) {
        disparity_.assign(d.disparity.begin(), d.disparity.end()), disparityW_ = d.width, disparityH_ = d.height, depthNew_ = true;
        update();
    }
    // A failed pass says so where the depth would be - never a depth of an older pass under a new setting.
    void setShowEyes(bool on) { showEyes_ = on, update(); } // the two pictures are the network's input; showing them is for a person who wants to see them
    void setFailure(const QString& why) { failure_ = why, update(); }
    void clearPictures() { pictures_ = false, left_ = right_ = QImage(), left_texture_.reset(), right_texture_.reset(), update(); } // a camera that is gone leaves no pictures
    void setScale(double focal, double baseline, double nearMeters, double farMeters) { fb_ = float(focal * baseline), near_ = float(nearMeters), far_ = float(farMeters); update(); }

protected:
    void initializeGL() override {
        initializeOpenGLFunctions();
        const QSurfaceFormat f = context()->format();
        const bool core = f.majorVersion() * 10 + f.minorVersion() >= 33 && f.profile() == QSurfaceFormat::CoreProfile;
        const QByteArray header = core ? "#version 330 core\n" : "#version 130\n";
        program_.addShaderFromSourceCode(QOpenGLShader::Vertex, header + kVertex);
        program_.addShaderFromSourceCode(QOpenGLShader::Fragment, header + kFragment);
        ok_ = program_.link();
        vao_.create();
    }

    void paintGL() override {
        const qreal dpr = devicePixelRatioF();
        glClearColor(0.09f, 0.10f, 0.12f, 1.0f);
        glClear(GL_COLOR_BUFFER_BIT);
        if (!ok_) return;
        upload();
        const int W = width(), H = height();
        constexpr int kMargin = 8, kTitle = 16, kBar = 12, kTicks = 16, kGap = 6;
        const double a = pictures_ ? aspect_ : 0.6;
        const int shown = showEyes_ ? 3 : 1; // the depth alone fills the panel, or the pair above it
        const int fixed = shown * (kTitle + kGap) + kBar + kTicks + 2 * kMargin;
        const int pw = std::max(40, std::min(W - 2 * kMargin, int((H - fixed) / (shown * a)))), ph = int(pw * a), x0 = (W - pw) / 2;
        int y = kMargin;
        struct Slot { int top; const char* title; QOpenGLTexture* texture; int mode; };
        const char* titles[3] = {uiText("Kinetica", "Левый глаз"), uiText("Kinetica", "Правый глаз"), uiText("Kinetica", "Глубина, м (оценка матчера)")};
        Slot panels[3] = {{0, titles[0], left_texture_.get(), 0}, {0, titles[1], right_texture_.get(), 0}, {0, titles[2], disp_texture_.get(), 1}};
        QOpenGLVertexArrayObject::Binder binder(&vao_);
        program_.bind();
        program_.setUniformValue("uTex", 0);
        program_.setUniformValue("uFB", fb_);
        program_.setUniformValue("uNear", near_);
        program_.setUniformValue("uFar", far_);
        const auto rect = [&](int top, int height) { glViewport(int(x0 * dpr), int((H - top - height) * dpr), int(pw * dpr), int(height * dpr)); };
        for (Slot& s : panels) {
            if (!showEyes_ && s.mode == 0) {
                s.top = -100; // not shown
                continue;
            }
            y += kTitle;
            s.top = y;
            if (s.texture && !(s.mode == 1 && !failure_.isEmpty())) {
                rect(y, ph);
                program_.setUniformValue("uMode", s.mode);
                s.texture->bind(0);
                glDrawArrays(GL_TRIANGLES, 0, 3);
            }
            y += ph + kGap;
        }
        const int barTop = y + 2;
        rect(barTop, kBar);
        program_.setUniformValue("uMode", 2);
        glDrawArrays(GL_TRIANGLES, 0, 3);
        program_.release();
        glViewport(0, 0, int(W * dpr), int(H * dpr));
        QPainter p(this); // the words: the titles, the pictures' sizes, the scale's ticks
        p.setPen(QColor(200, 205, 215));
        QFont font = p.font();
        font.setPointSizeF(8.5);
        p.setFont(font);
        for (const Slot& s : panels)
            if (s.top > 0) p.drawText(x0, s.top - 3, s.title);
        if (!pictures_ && showEyes_) p.drawText(QRect(x0, panels[0].top, pw, ph), Qt::AlignCenter, uiText("Kinetica", "В сцене нет стереокамеры\n(добавьте её: assembly_camera)"));
        if (!failure_.isEmpty()) {
            p.setPen(QColor(240, 120, 110));
            p.drawText(QRect(x0 + 6, panels[2].top, pw - 12, ph), Qt::AlignCenter | Qt::TextWordWrap, failure_);
            p.setPen(QColor(200, 205, 215));
        }
        for (int i = 0; i <= 4; ++i) {
            const double z = near_ + (far_ - near_) * i / 4.0;
            p.drawText(QRect(x0 + int(pw * i / 4.0) - 20, barTop + kBar + 1, 40, kTicks), Qt::AlignHCenter | Qt::AlignTop, QString::number(z, 'f', 1));
        }
    }

private:
    void upload() { // the context is current here
        const auto make = [](const QImage& image) {
            auto texture = std::make_unique<QOpenGLTexture>(QOpenGLTexture::Target2D);
            texture->setSize(image.width(), image.height());
            texture->setFormat(QOpenGLTexture::RGBA8_UNorm);
            texture->allocateStorage();
            texture->setData(QOpenGLTexture::RGBA, QOpenGLTexture::UInt8, image.constBits());
            texture->setMinMagFilters(QOpenGLTexture::Linear, QOpenGLTexture::Linear);
            texture->setWrapMode(QOpenGLTexture::ClampToEdge);
            return texture;
        };
        if (pictures_ && !left_.isNull()) left_texture_ = make(left_), right_texture_ = make(right_), left_ = QImage(), right_ = QImage();
        if (depthNew_ && disparityW_ > 0) {
            disp_texture_ = std::make_unique<QOpenGLTexture>(QOpenGLTexture::Target2D);
            disp_texture_->setSize(disparityW_, disparityH_);
            disp_texture_->setFormat(QOpenGLTexture::R32F);
            disp_texture_->allocateStorage(QOpenGLTexture::Red, QOpenGLTexture::Float32);
            disp_texture_->setData(QOpenGLTexture::Red, QOpenGLTexture::Float32, disparity_.data());
            disp_texture_->setMinMagFilters(QOpenGLTexture::Nearest, QOpenGLTexture::Nearest);
            disp_texture_->setWrapMode(QOpenGLTexture::ClampToEdge);
            depthNew_ = false;
        }
    }

    QOpenGLShaderProgram program_;
    QOpenGLVertexArrayObject vao_;
    bool ok_ = false, pictures_ = false, depthNew_ = false;
    QString failure_;
    bool showEyes_ = false;
    QImage left_, right_;
    std::vector<float> disparity_;
    int disparityW_ = 0, disparityH_ = 0;
    double aspect_ = 0.6;
    float fb_ = 1, near_ = 0.5f, far_ = 6.0f;
    std::unique_ptr<QOpenGLTexture> left_texture_, right_texture_, disp_texture_;
};

StereoPanel::StereoPanel(Viewport* view, SceneBuilder* builder, QWidget* parent) : QWidget(parent), view_(view), builder_(builder) {
    setObjectName("stereoPanel");
    auto* box = new QVBoxLayout(this);
    box->setContentsMargins(4, 4, 4, 4);
    gl_ = new StereoGl(this);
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
    eyes_->setObjectName("stereoEyes");
    eyes_->setToolTip(uiText("Kinetica", "Показать левый и правый кадры над глубиной. Сети они нужны всегда, смотреть их не обязательно"));
    connect(eyes_, &QCheckBox::toggled, this, [this](bool on) { gl_->setShowEyes(on), lastFrame_ = nullptr; });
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
    gl_->setScale(focal_ > 0 ? focal_ : 1, baseline_ > 0 ? baseline_ : 1, near_->value(), far_->value());
}

QImage StereoPanel::grabPicture() { return gl_->grabFramebuffer(); }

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
    job.sensor = *found;
    job.focal = 0.5 * found->width / std::tan(double(found->fovDeg) * M_PI / 360.0);
    job.baseline = double(found->baseline);
    lastFrame_ = frame.get();
    return true;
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
    if (!matcher_ || matcherDisparities_ != disparities) {
        ke::StereoSettings settings;
        settings.maxDisparity = disparities;
        settings.model = model_.toStdString();
        settings.engine = engine_->currentData().toString().toStdString();
        settings.recipe = ke::ModelRecipe::find(settings.model, resourceDir("data").toStdString() + "/models");
        const QString word = matcherWord();
        if (!word.isEmpty()) matcher_ = ke::makeStereoMatcher(word.toStdString(), settings);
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
    if (eyes_->isChecked()) gl_->setPair(job.left, job.right); // the pictures go to the screen only when they are shown
    gl_->setDisparity(disparity_);
    gl_->setScale(focal_, baseline_, near_->value(), far_->value());
    status_->setText(QString(uiText("Kinetica", "Датчик №%1, %2×%3, f = %4 px, база %5 см. Отрисовка пары %6 мс, сопоставление %7 мс (%8)%9"))
                         .arg(job.sensor.id).arg(job.sensor.width).arg(job.sensor.height).arg(job.focal, 0, 'f', 0).arg(job.baseline * 100, 0, 'f', 1)
                         .arg(renderMs_, 0, 'f', 1).arg(matchMs, 0, 'f', 0).arg(matcher).arg(fps_ > 0 ? QString(". ") + QString(uiText("Kinetica", "%1 к/с")).arg(fps_, 0, 'f', 0) : QString()));
    stages_.show = double(showClock.nsecsElapsed()) * 1e-6;
}

void StereoPanel::tick() {
    if (!live_->isChecked() || !isVisible() || (busy_ && next_)) return;
    const std::shared_ptr<const ke::Frame>& frame = view_->snapshot();
    if (!frame || frame.get() == lastFrame_) return; // nothing new to look at
    Job job;
    QString why;
    if (!capture(0, job, &why)) {
        gl_->clearPictures();
        failed(why);
        return;
    }
    if (busy_) next_ = std::move(job);
    else matchAsync(std::move(job));
}
