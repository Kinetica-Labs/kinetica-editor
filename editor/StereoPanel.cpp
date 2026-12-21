// The «Стерео» panel (StereoPanel.h): the widget that shows a stereo pair and its depth, and the panel's pass - draw the pair,
// match it on a worker thread, show it.
#include "StereoPanel.h"
#include "Icons.h"
#include "NumberField.h"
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
#include <QStandardItemModel>
#include <QAbstractItemView>
#include <QSignalBlocker>
#include <functional>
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

int disparitiesFor(double focal, double baseline) { // down to 0.3 m, in the matcher's steps of 16
    return std::clamp(int(std::ceil(focal * baseline / 0.3 / 16.0)) * 16, 64, 256);
}

// Re-read the directory only when the list opens. Never load a model just to list it.
class DepthChoices final : public QComboBox {
public:
    explicit DepthChoices(QWidget* parent) : QComboBox(parent) {}
    std::function<void()> refresh;
    void showPopup() override {
        refresh();
        QComboBox::showPopup();
    }
};

QString modelDirectory() { return QDir::home().filePath("DATA-MODELS_NN"); }

QStringList enginesFor(const QString& path) {
    const auto ext = ("." + QFileInfo(path).suffix().toLower()).toStdString();
    QStringList result;
    for (const auto& name : ke::inferenceEngines()) {
        if (!ke::inferenceEngineListed(name)) continue;
        const auto formats = ke::makeInferenceEngine(name)->extensions();
        if (std::find(formats.begin(), formats.end(), ext) != formats.end()) result << QString::fromStdString(name);
    }
    return result;
}

bool stereoFile(const QFileInfo& file) {
    if (!file.isFile() || !file.isReadable() || enginesFor(file.filePath()).isEmpty()) return false;
    const auto path = ke::ModelRecipe::find(file.absoluteFilePath().toStdString(), resourceDir("data").toStdString() + "/models");
    ke::ModelRecipe recipe;
    std::string error;
    return !path.empty() && ke::ModelRecipe::read(path, recipe, error) && recipe.task == "stereo";
}

} // namespace

// What the panel shows: for every stereo camera of the scene its name, its two pictures (when asked for, side by side) and the depth as a heat map on the «turbo»
// scale of its own, fitted to what that camera sees (a wrist camera's 0.2 to 0.5 m and a stand's 1 to 6 m are not one scale), with its bar under it; a fixed
// scale for all when the person asks. A plain widget painted with QPainter from pictures made already - not a second OpenGL widget: two of them in one window made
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
        refresh(c, c.depth.isNull() ? double(left.height()) / std::max(1, left.width()) : c.aspect); // the depth's shape rules the rows, the eye is drawn in the same box
    }
    // The scale a camera's depth is coloured on now: the fixed one, or (fit) its last fitted one - what the worker that colours the next pass starts from.
    using Scale = DepthScale;
    Scale scaleOf(uint32_t id) const {
        const auto it = std::find_if(items_.begin(), items_.end(), [id](const Item& c) { return c.id == id; });
        if (it == items_.end()) return {fit_, false, near_, far_, gray_};
        return {fit_, it->fitted, it->near, it->far, gray_};
    }
    void setGrayscale(bool on) {
        if (gray_ == on) return;
        gray_ = on;
        for (auto& c : items_) {
            c.truthDepth = {};
            auto scale = scaleOf(c.id);
            scale.fit = false;
            c.depth = colourDepth(c.disparity, c.fb, scale);
        }
        update();
    }
    static QRgb grayColor(int index) {
        const int g = 255 - index * 223 / 255; // Zero is reserved for unknown depth.
        return qRgb(g, g, g);
    }
    // The depth picture of a disparity on a scale (fitted to the picture first when the scale says so): the worker's job, a pass done off the window's thread.
    static QImage colourDepth(const ke::DisparityMap& d, float fb, Scale& scale) {
        if (scale.fit) fitScale(d, fb, scale);
        return colourMetres(d.width, d.height, scale, [&](size_t i) { const Real v = d.disparity[i]; return v > 0 ? fb / float(v) : 0.0f; });
    }
    // Metres on a scale (0: nothing there - near black): the estimate's depth and the truth's, the same colours for the same distance.
    template <class Metres> static QImage colourMetres(int w, int h, const Scale& scale, Metres metres) {
        if (w <= 0 || h <= 0) return QImage();
        static const std::array<QRgb, 256> table = [] {
            std::array<QRgb, 256> t{};
            for (int i = 0; i < 256; ++i) t[size_t(i)] = turboColor(i / 255.0);
            return t;
        }();
        QImage depth(w, h, QImage::Format_RGB32);
        const float span = std::max(scale.far - scale.near, 1e-3f);
        for (int y = 0; y < h; ++y) {
            QRgb* row = reinterpret_cast<QRgb*>(depth.scanLine(y));
            for (int x = 0; x < w; ++x) {
                const float z = metres(size_t(y) * size_t(w) + size_t(x));
                if (!(z > 0) || !std::isfinite(z)) {
                    row[x] = scale.grayscale ? qRgb(0, 0, 0) : qRgb(15, 15, 18);
                    continue;
                }
                const int index = int(std::clamp((z - scale.near) / span, 0.f, 1.f) * 255 + .5f);
                row[x] = scale.grayscale ? grayColor(index) : table[size_t(index)];
            }
        }
        return depth;
    }
    // Where the estimate is off: green within 2 % of the true depth, red beyond, black no estimate, grey no truth (the sky, beyond the eye's range).
    // within: of the pixels with both, the share within 2 %; dense: of the pixels with a truth, the share with an estimate.
    static QImage errorMap(const ke::DisparityMap& d, float fb, const std::vector<float>& truth, double& within, double& dense) {
        within = -1, dense = 0;
        if (d.width <= 0 || truth.size() != size_t(d.width) * size_t(d.height)) return QImage();
        QImage out(d.width, d.height, QImage::Format_RGB32);
        size_t good = 0, both = 0, seen = 0;
        for (int y = 0; y < d.height; ++y) {
            QRgb* row = reinterpret_cast<QRgb*>(out.scanLine(y));
            for (int x = 0; x < d.width; ++x) {
                const size_t i = size_t(y) * size_t(d.width) + size_t(x);
                const float z = truth[i];
                const Real v = d.disparity[i];
                if (z <= 0) { row[x] = qRgb(60, 62, 68); continue; }
                ++seen;
                if (v <= 0) { row[x] = qRgb(0, 0, 0); continue; }
                ++both;
                const bool ok = std::abs(fb / float(v) - z) <= 0.02f * z;
                good += ok;
                row[x] = ok ? qRgb(60, 170, 80) : qRgb(220, 60, 50);
            }
        }
        if (both) within = double(good) / double(both);
        if (seen) dense = double(both) / double(seen);
        return out;
    }
    // A pass the worker has coloured: its depth picture and the scale it is on go in as they are.
    void setTruth(uint32_t id, const QString& title, QImage truthDepth, QImage error) {
        Item& c = item(id, title);
        c.truthDepth = std::move(truthDepth), c.error = std::move(error);
        refresh(c, c.aspect);
    }
    void setShowTruth(bool on) { showTruth_ = on, update(); }
    void setDisparity(uint32_t id, const QString& title, const ke::DisparityMap& d, double focalTimesBaseline, QImage depth, const Scale& scale) {
        Item& c = item(id, title);
        c.disparity = d, c.fb = float(focalTimesBaseline), c.depth = std::move(depth), c.near = scale.near, c.far = scale.far, c.fitted = scale.fitted;
        refresh(c, d.width > 0 ? double(d.height) / double(d.width) : c.aspect);
    }
    QSize cell() const { return cell_; } // the size a picture is painted at, in pixels; empty before the first paint or when the screen's scale is not 1
    void forgetExcept(const std::vector<uint32_t>& ids) { // a camera that is gone leaves nothing on the panel
        const size_t before = items_.size();
        items_.erase(std::remove_if(items_.begin(), items_.end(), [&](const Item& c) { return std::find(ids.begin(), ids.end(), c.id) == ids.end(); }), items_.end());
        if (items_.size() != before) update();
    }
    void clearAll() { items_.clear(), update(); }
    bool drawInspector(QPainter& p, uint32_t id, const QRect& rect) const {
        const auto it = std::find_if(items_.begin(),items_.end(),[id](const Item& c){return c.id == id;});
        if (it == items_.end() || it->depth.isNull() || !failure_.isEmpty()) return false;
        const int height = (rect.height()-26)/3;
        p.save();
        p.setRenderHint(QPainter::SmoothPixmapTransform);
        for (int i = 0; i < 2; ++i) {
            const QImage& eye = i ? it->right : it->left;
            if (eye.isNull()) continue;
            const int w = (rect.width()-4)/2;
            QRect area(rect.x()+i*(w+4),rect.y(),w,height);
            QRect image(QPoint(),QSize(1000,int(1000*it->aspect)).scaled(area.size(), Qt::KeepAspectRatio));
            image.moveCenter(area.center());
            p.drawImage(image,eye);
            p.fillRect(QRect(image.x(),image.y(),18,18),QColor(0,0,0,180));
            p.setPen(Qt::white);
            p.drawText(image.x()+5,image.y()+14,i ? "R" : "L");
        }
        p.restore();
        return drawPreview(p,id,rect.adjusted(0,height+4,0,0));
    }
    bool drawPreview(QPainter& p, uint32_t id, const QRect& rect) const {
        const auto it = std::find_if(items_.begin(),items_.end(),[id](const Item& c){return c.id == id;});
        if (it == items_.end() || it->depth.isNull() || !failure_.isEmpty()) return false;
        const QRect area = rect.adjusted(0,0,0,-23);
        QRect image(QPoint(),it->depth.size().scaled(area.size(),Qt::KeepAspectRatio));
        image.moveCenter(area.center());
        p.save();
        p.setRenderHint(QPainter::SmoothPixmapTransform);
        p.drawImage(image,it->depth);
        p.setPen(QColor("#c4d5e5"));
        drawBar(p,QRect(rect.left(),area.bottom()+4,rect.width(),5),it->near,it->far);
        p.restore();
        return true;
    }
    size_t count() const { return items_.size(); } // the rows on the panel
    void setShowEyes(bool on) { showEyes_ = on, update(); } // the two pictures are the network's input; showing them is for a person who wants to see them
    // A failed pass says so where the depth would be - never a depth of an older pass under a new setting.
    void setFailure(const QString& why) { failure_ = why, update(); }
    // The fixed scale all the cameras share, when the fit is off.
    void setRange(double nearMeters, double farMeters) {
        near_ = float(nearMeters), far_ = float(farMeters);
        for (Item& c : items_) recolour(c);
        update();
    }
    void setFit(bool on) {
        fit_ = on;
        for (Item& c : items_) c.fitted = false, recolour(c);
        update();
    }

protected:
    void paintEvent(QPaintEvent*) override {
        QPainter p(this);
        p.fillRect(rect(), QColor(23, 26, 31));
        p.setRenderHint(QPainter::SmoothPixmapTransform, true);
        const int W = width(), H = height();
        constexpr int kMargin = 8, kTitle = 16, kBar = 7, kTicks = 14, kGap = 6;
        const int n = std::max<int>(1, int(items_.size()));
        double a = 0.5625;
        for (const Item& c : items_) a = c.aspect;
        // A camera's pictures: its left eye and its depth side by side (the depth alone when the eye is off), with the truth its true depth and the error under them, two
        // a row; as wide as the panel lets them, narrower only when the rows would not fit the height. No margins to fill by hand: the panel grows with the dock.
        const int pictures = (showEyes_ ? 1 : 0) + 1 + (showTruth_ ? 2 : 0);
        const int cols = std::min(2, pictures), lines = (pictures + cols - 1) / cols;
        const int usable = W - 2 * kMargin - (cols - 1) * kGap;
        const int fixed = n * (kTitle + kBar + kTicks + kGap + (lines - 1) * kGap) + 2 * kMargin;
        const int cell = std::max(40, std::min(usable / cols, int((H - fixed) / (n * lines * a))));
        const int ch = int(cell * a), rowW = cols * cell + (cols - 1) * kGap, x0 = (W - rowW) / 2;
        cell_ = qFuzzyCompare(devicePixelRatioF(), 1.0) ? QSize(cell, ch) : QSize();
        QFont font = p.font();
        font.setPointSizeF(8.5);
        p.setFont(font);
        p.setPen(QColor(200, 205, 215));
        int y = kMargin;
        QRect firstDepth;
        if (items_.empty()) {
            p.drawText(QRect(x0, y, rowW, ch), Qt::AlignCenter, uiText("Kinetica", "Нет стереокамеры с включённой глубиной\n(«＋ Камера» или «Глубина» в инспекторе камеры)"));
            y += ch + kTitle + kGap;
        }
        for (const Item& c : items_) {
            const int top = y;
            y += kTitle;
            p.drawText(x0, y - 3, c.title);
            const QImage none;
            std::vector<std::pair<const QImage*, QString>> shown; // what goes in the cells, in order; a label only on the truth's two
            if (showEyes_) shown.push_back({&c.left, QString()});
            shown.push_back({failure_.isEmpty() ? &c.depth : &none, QString()});
            if (showTruth_) shown.push_back({&c.truthDepth, uiText("Kinetica", "истина")}), shown.push_back({&c.error, uiText("Kinetica", "ошибка: зелёный ≤ 2 %, красный хуже")});
            QRect depth;
            for (size_t k = 0; k < shown.size(); ++k) {
                const QRect at(x0 + int(k % size_t(cols)) * (cell + kGap), y + int(k / size_t(cols)) * (ch + kGap), cell, ch);
                if (k == (showEyes_ ? 1u : 0u)) depth = at;
                if (!shown[k].first->isNull()) p.drawImage(at, *shown[k].first);
                if (!shown[k].second.isEmpty()) {
                    const QRect label(at.x(), at.y(), std::min(at.width(), p.fontMetrics().horizontalAdvance(shown[k].second) + 8), 15);
                    p.fillRect(label, QColor(0, 0, 0, 150));
                    p.drawText(label, Qt::AlignCenter, shown[k].second);
                }
            }
            if (firstDepth.isNull()) firstDepth = depth;
            y += lines * ch + (lines - 1) * kGap;
            drawBar(p, QRect(depth.x(), y + 2, cell, kBar), c.near, c.far);
            y += kBar + kTicks + kGap;
            c.area = QRect(x0, top, rowW, y - top); // where the camera's row stands: a pass of it repaints this and no more
        }
        if (!failure_.isEmpty() && !firstDepth.isNull()) {
            p.setPen(QColor(240, 120, 110));
            p.drawText(firstDepth.adjusted(6, 0, -6, 0), Qt::AlignCenter | Qt::TextWordWrap, failure_);
            p.setPen(QColor(200, 205, 215));
        }
    }

private:
    // A camera's scale under its depth: the colours, and the metres at the ends and in the middle.
    void drawBar(QPainter& p, const QRect& bar, float nearMetres, float farMetres) const {
        static const QImage strip = [] { // the turbo scale, one pixel a colour: stretched under a depth, not painted column by column
            QImage s(256, 1, QImage::Format_RGB32);
            for (int i = 0; i < 256; ++i) s.setPixel(i, 0, turboColor(i / 255.0));
            return s;
        }();
        static const QImage grayStrip = [] {
            QImage s(256, 1, QImage::Format_RGB32);
            for (int i = 0; i < 256; ++i) s.setPixel(i, 0, grayColor(i));
            return s;
        }();
        p.drawImage(bar, gray_ ? grayStrip : strip);
        const int decimals = farMetres - nearMetres < 2.0f ? 2 : 1;
        constexpr int kLabel = 60;
        for (int i = 0; i <= 2; ++i) {
            const int x = i == 0 ? bar.left() : i == 2 ? bar.right() - kLabel + 1 : bar.center().x() - kLabel / 2;
            const int align = i == 0 ? Qt::AlignLeft : i == 2 ? Qt::AlignRight : Qt::AlignHCenter;
            p.drawText(QRect(x, bar.bottom() + 1, kLabel, 14), align | Qt::AlignTop, QString::number(nearMetres + (farMetres - nearMetres) * i / 2.0f, 'f', decimals) + (i == 2 ? " m" : ""));
        }
    }
    struct Item {
        uint32_t id = 0;
        QString title;
        QImage left, right, depth, truthDepth, error;
        ke::DisparityMap disparity;
        float fb = 1;        // f B in pixel metres: the distance of a disparity d is fb / d
        double aspect = 0.6; // height / width of its pictures
        float near = 0.5f, far = 6.0f; // the scale its depth is coloured on, m
        bool fitted = false;           // the scale has been fitted to a picture of this camera
        mutable QRect area;            // its row as the last paint laid it out
    };
    // A camera has a new picture: its row is painted again, and the whole panel only when the row is not yet laid out or the picture's shape changed (the rows shift).
    void refresh(Item& c, double aspect) {
        const bool shifts = c.area.isNull() || aspect != c.aspect;
        c.aspect = aspect;
        if (shifts) update();
        else update(c.area);
    }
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
    // The scale of a camera: from the nearer to the farther of what it sees (a tenth of the points off at each end: a far wall or a noisy speck must not stretch it), rounded out to a tenth of a metre, at
    // least 0.3 m wide; it moves a quarter of the way to a new picture's, so a lamp passing in front does not make the colours flicker.
    static void fitScale(const ke::DisparityMap& d, float fb, Scale& scale) {
        std::vector<float> metres;
        for (size_t i = 0; i < d.disparity.size(); i += 5)
            if (const Real v = d.disparity[i]; v > 0) metres.push_back(fb / float(v));
        if (metres.size() < 50) return; // too little seen to say: the last scale stays
        const size_t lo = metres.size() / 10, hi = metres.size() * 9 / 10;
        std::nth_element(metres.begin(), metres.begin() + ptrdiff_t(lo), metres.end());
        const float nearest = metres[lo];
        std::nth_element(metres.begin(), metres.begin() + ptrdiff_t(hi), metres.end());
        const float farthest = metres[hi];
        float wantNear = std::floor(nearest * 0.85f * 10.0f) / 10.0f, wantFar = std::ceil(farthest * 1.15f * 10.0f) / 10.0f;
        wantFar = std::max(wantFar, wantNear + 0.3f);
        scale.near = scale.fitted ? scale.near + 0.25f * (wantNear - scale.near) : wantNear;
        scale.far = scale.fitted ? scale.far + 0.25f * (wantFar - scale.far) : wantFar;
        scale.fitted = true;
    }
    // A camera's depth again, from its disparity, when the scale was changed by the hand (the range, the fit): the window's thread, rarely.
    void recolour(Item& c) {
        Scale scale{fit_, c.fitted, c.near, c.far, gray_};
        if (!fit_) scale.near = near_, scale.far = far_;
        c.depth = colourDepth(c.disparity, c.fb, scale);
        c.near = scale.near, c.far = scale.far, c.fitted = scale.fitted;
    }
    std::vector<Item> items_;
    QSize cell_;
    bool showEyes_ = false, showTruth_ = false, gray_ = false;
    bool fit_ = true; // every camera on a scale of its own; off: the one fixed scale (near_, far_)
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
    auto* choices = new DepthChoices(this);
    who_ = choices;
    choices->refresh = [this] { refreshSources(); };
    who_->setObjectName("stereoWho");
    who_->setAccessibleName(uiText("Kinetica", "Глубина"));
    who_->setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon);
    who_->setMinimumContentsLength(15);
    who_->setMaxVisibleItems(16);
    auto* browse = new QPushButton(uiText("Kinetica", "Модель…"), this);
    browse->setObjectName("stereoModel");
    browse->setToolTip(uiText("Kinetica", "Открыть файл стереосети из другой папки"));
    auto* add = new QPushButton(uiText("Kinetica", "＋ Камера"), this);
    add->setObjectName("stereoAdd");
    add->setToolTip(uiText("Kinetica", "Поставить стереокамеру: на выбранное тело (гранью к виду) или, если ничего не выбрано, туда, где стоит вид"));
    connect(add, &QPushButton::clicked, this, [this] { builder_->addStereoCameraHere(), lastFrame_ = nullptr; }); // the next tick draws it
    who->addWidget(add);
    who->addWidget(new QLabel(uiText("Kinetica", "Глубина"), this));
    who->addWidget(who_, 1);
    engine_ = new QComboBox(this);
    engine_->setObjectName("stereoEngine");
    engine_->setToolTip(uiText("Kinetica", "Чем запускать нейросеть: движок инференса (по умолчанию - тот, что читает файл модели); список - движки, собранные в программу"));
    engine_->addItem(uiText("Kinetica", "Движок: авто"), QString());
    for (const std::string& word : ke::inferenceEngines())
        if (ke::inferenceEngineListed(word)) engine_->addItem(QString::fromStdString(ke::inferenceEngineTitle(word)), QString::fromStdString(word));
    who->addWidget(engine_);
    who->addWidget(browse);
    box->addLayout(who);
    const QSettings settings;
    model_ = settings.value("stereo/model").toString();
    if (!stereoFile(QFileInfo(model_))) model_ = qEnvironmentVariable("KE_STEREO_MODEL");
    if (!model_.isEmpty() && !stereoFile(QFileInfo(model_))) model_.clear();
    if (!model_.isEmpty()) model_ = QFileInfo(model_).absoluteFilePath();
    const auto& matchers = ke::stereoMatchers();
    matcherKey_ = settings.value("stereo/matcher").toString();
    if (std::find(matchers.begin(), matchers.end(), matcherKey_.toStdString()) == matchers.end() ||
        (model_.isEmpty() && ke::stereoMatcherNeedsModel(matcherKey_.toStdString())))
        matcherKey_ = QString::fromStdString(matchers.front());
    if (model_.isEmpty() && ke::stereoMatcherNeedsModel(matcherKey_.toStdString()))
        model_ = stereoFiles(modelDirectory()).value(0);
    refreshSources();
    connect(who_, &QComboBox::activated, this, [this](int index) {
        emit depthRequested(who_->itemData(index).toString(), "auto");
        who_->setCurrentIndex(who_->findData(depthSource()));
    });
    connect(engine_, &QComboBox::activated, this, [this](int) { emit depthRequested(depthSource(), engineWord()); });
    connect(browse, &QPushButton::clicked, this, [this] {
        const QString file = QFileDialog::getOpenFileName(this, uiText("Kinetica", "Файл нейросети"), model_.isEmpty() ? modelDirectory() : model_,
            uiText("Kinetica", "Модели (*.engine *.plan *.trt *.onnx *.xml);;Все файлы (*)"));
        if (!file.isEmpty()) emit depthRequested(file, "auto");
    });
    auto* row = new QHBoxLayout;
    live_ = new QCheckBox(uiText("Kinetica", "Считать"), this);
    live_->setObjectName("stereoLive");
    live_->setChecked(true);
    live_->setToolTip(uiText("Kinetica", "Пара рисуется и сопоставляется несколько раз в секунду, пока панель открыта"));
    near_ = new NumberField(this);
    far_ = new NumberField(this);
    for (QDoubleSpinBox* s : {near_, far_}) s->setRange(0.1, 100), s->setDecimals(1), s->setSingleStep(0.5), s->setSuffix(" m");
    near_->setValue(0.5), far_->setValue(6.0);
    near_->setObjectName("stereoNear"), far_->setObjectName("stereoFar");
    near_->setToolTip(uiText("Kinetica", "Шкала глубины: синий - этот предел, красный - дальний"));
    fit_ = new QCheckBox(uiText("Kinetica", "Авто"), this);
    fit_->setObjectName("stereoFit");
    fit_->setChecked(true);
    fit_->setToolTip(uiText("Kinetica", "Шкала каждой камеры - по тому, что она видит (запястная смотрит на 0,2-0,5 м, стойка - на 1-6 м). Выключено: одна шкала для всех, её пределы - справа"));
    near_->setEnabled(false), far_->setEnabled(false);
    connect(fit_, &QCheckBox::toggled, this, [this](bool on) {
        near_->setEnabled(!on), far_->setEnabled(!on);
        gl_->setFit(on);
    });
    row->addWidget(live_);
    eyes_ = new QCheckBox(uiText("Kinetica", "Кадры глаз"), this);
    eyes_->setChecked(true); // the left eye of every camera beside its depth; off: the depths alone
    eyes_->setObjectName("stereoEyes");
    eyes_->setToolTip(uiText("Kinetica", "Показать левый и правый кадры над глубиной. Сети они нужны всегда, смотреть их не обязательно"));
    connect(eyes_, &QCheckBox::toggled, this, [this](bool on) { gl_->setShowEyes(on), lastFrame_ = nullptr; });
    gl_->setShowEyes(true);
    row->addWidget(eyes_);
    gray_ = new QCheckBox(uiText("Kinetica", "Ч/Б"), this);
    gray_->setObjectName("stereoGrayscale");
    gray_->setToolTip(uiText("Kinetica", "Ближе — светлее. Чёрный — нет измерения."));
    connect(gray_, &QCheckBox::clicked, this, &StereoPanel::grayscaleRequested);
    row->addWidget(gray_);
    truth_ = new QCheckBox(uiText("Kinetica", "Истина"), this);
    truth_->setObjectName("stereoTruth");
    truth_->setToolTip(uiText("Kinetica", "Истинная глубина рендера и где оценка ошибается больше чем на 2 %: для проверки, роботу её не видно"));
    connect(truth_, &QCheckBox::toggled, this, [this](bool on) { gl_->setShowTruth(on), lastFrame_ = nullptr, within_ = -1; });
    row->addWidget(truth_);
    auto* save = new QPushButton(uiText("Kinetica", "Сохранить кадр…"), this);
    save->setObjectName("stereoSave");
    save->setIcon(svgIcon("render/save-frame", 16));
    save->setToolTip(uiText("Kinetica", "Левый и правый кадры камеры в PNG: для своей сети или проверки. Фокус и базу скажет строка состояния"));
    connect(save, &QPushButton::clicked, this, &StereoPanel::saveClicked);
    row->addWidget(save);
    row->addStretch(1);
    row->addWidget(fit_);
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
    connect(view_, &Viewport::stereoPair, this, &StereoPanel::pairArrived, Qt::QueuedConnection);
    connect(builder_, &SceneBuilder::sceneFileChanged, this, [this] {
        if (pairing_) view_->dropStereoRequest();
        pairing_ = false;
        next_.reset();
        resetMatcher();
        gl_->clearAll();
        served_.clear();
        lastCamera_ = 0;
    });
    timer_->start();
}

StereoPanel::~StereoPanel() = default;

int StereoPanel::pickedSensor() const {
    const std::shared_ptr<const ke::Frame>& frame = view_->snapshot();
    const ke::SensorVis* found = frame ? pick(*frame, 0) : nullptr;
    return found ? int(found->id) : 0;
}

void StereoPanel::setRange(double nearMeters, double farMeters) {
    fit_->setChecked(false); // a scale asked for is the scale for all
    near_->blockSignals(true), far_->blockSignals(true);
    near_->setValue(nearMeters), far_->setValue(std::max(farMeters, nearMeters + 0.5));
    near_->blockSignals(false), far_->blockSignals(false);
    gl_->setRange(near_->value(), far_->value());
}

QImage StereoPanel::grabPicture() { return gl_->grab().toImage(); }

bool StereoPanel::drawGraphDepth(QPainter& painter, uint32_t sensor, const QRect& rect) const {
    return live_->isChecked() && serves(sensor) && gl_->drawPreview(painter,sensor,rect);
}

bool StereoPanel::drawInspector(QPainter& painter, uint32_t sensor, const QRect& rect) const {
    return live_->isChecked() && inspectorCameras_.count(sensor) && gl_->drawInspector(painter,sensor,rect);
}

void StereoPanel::setInspectorCameras(std::set<uint32_t> ids) {
    if (ids == inspectorCameras_) return;
    inspectorCameras_ = std::move(ids);
    lastFrame_ = nullptr;
    if (!isVisible()) {
        std::vector<uint32_t> keep(graphCameras_.begin(), graphCameras_.end());
        keep.insert(keep.end(), inspectorCameras_.begin(), inspectorCameras_.end());
        gl_->forgetExcept(keep);
    }
}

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
    const ke::SensorVis* found = frame ? pick(*frame, sensorId) : nullptr;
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
    took(frame.get(), found->id);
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
    DepthScale scale = gl_->scaleOf(found->id);
    QImage depth = StereoView::colourDepth(map, float(focal_ * baseline_), scale);
    gl_->setDisparity(found->id, titleOf(found->id), map, focal_ * baseline_, std::move(depth), scale);
    if (graphCameras_.count(found->id)) emit graphDepthChanged();
    if (!fpsClock_.isValid()) fpsClock_.start();
    ++fpsPasses_;
    if (fpsClock_.elapsed() >= 500) fps_ = 1000.0 * fpsPasses_ / double(fpsClock_.restart()), fpsPasses_ = 0;
    status_->setText(QString(uiText("Kinetica", "Датчик №%1, всё на видеокарте: сеть %2×%3, f = %4 px, база %5 см. Выдача команд %6 мс (%7)%8"))
                         .arg(found->id).arg(gpuInput_.width).arg(gpuInput_.height).arg(focal_, 0, 'f', 0).arg(baseline_ * 100, 0, 'f', 1).arg(renderMs_, 0, 'f', 1)
                         .arg(QString::fromStdString(matcher->name())).arg(fps_ >= 1 ? QString(". ") + QString(uiText("Kinetica", "%1 к/с")).arg(fps_, 0, 'f', 0) : QString()));
    return true;
}

// Why the panel has nothing to show: the scene has no stereo camera, or the output of every one is turned off (the inspector's «Глубина»).
static QString nothingToShow(const ke::Frame* frame) {
    const bool cameras = frame && std::any_of(frame->sensors.begin(), frame->sensors.end(), [](const ke::SensorVis& s) { return s.kind == 6; });
    return cameras ? QString(uiText("Kinetica", "Глубина выключена у всех стереокамер сцены. Включите её в инспекторе камеры: «Глубина в панели «Стерео»»."))
                   : QString(uiText("Kinetica", "В сцене нет стереокамеры. Нажмите «＋ Камера»: она встанет туда, где вы смотрите."));
}

const ke::SensorVis* StereoPanel::pick(const ke::Frame& frame, int sensorId) const {
    const ke::SensorVis* found = nullptr;
    for (const ke::SensorVis& s : frame.sensors)
        if (s.kind == 6 && serves(s.id) && (sensorId > 0 ? int(s.id) == sensorId : (!found || s.id == builder_->selectedId()))) found = &s; // by id: asked for; else the selected one or the first
    return found;
}

bool StereoPanel::capture(int sensorId, Job& job, QString* why) {
    const std::shared_ptr<const ke::Frame>& frame = view_->snapshot();
    const ke::SensorVis* found = frame ? pick(*frame, sensorId) : nullptr;
    if (!found) {
        if (why) *why = nothingToShow(frame.get());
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
    took(frame.get(), found->id);
    return true;
}

bool StereoPanel::beginPair(int sensorId, QString* why) {
    const std::shared_ptr<const ke::Frame>& frame = view_->snapshot();
    const ke::SensorVis* found = frame ? pick(*frame, sensorId) : nullptr;
    if (!found) {
        if (why) *why = nothingToShow(frame.get());
        return false;
    }
    pair_ = Job();
    pair_.sensor = *found;
    pair_.focal = 0.5 * found->width / std::tan(double(found->fovDeg) * M_PI / 360.0);
    pair_.baseline = double(found->baseline);
    took(frame.get(), found->id);
    pairing_ = true;
    pairTicket_ = view_->requestStereo(pair_.sensor, isVisible() && truth_->isChecked());
    return true;
}

void StereoPanel::pairArrived(quint64 ticket, QImage left, QImage right, double ms) {
    if (!pairing_ || ticket != pairTicket_) return; // a pair of a request let go, or of an earlier one
    pairing_ = false;
    if (!serves(pair_.sensor.id)) return; // its output was turned off while the card drew the pair
    if (left.isNull() || right.isNull()) {
        failed(uiText("Kinetica", "картинку не удалось нарисовать"));
        return;
    }
    pair_.left = std::move(left), pair_.right = std::move(right);
    pair_.truth = view_->takeStereoDepth();
    renderMs_ = ms;
    gpuClock_.restart(); // the interval of the limiter in tick() counts from the end of a pass
    if (busy_) next_ = std::move(pair_);
    else matchAsync(std::move(pair_));
}

QString StereoPanel::titleOf(uint32_t sensor) const {
    for (const ke::SensorObject& s : builder_->graph().sensors)
        if (s.id == sensor) return QString::fromStdString(s.name);
    return QString("#%1").arg(sensor);
}

size_t StereoPanel::rows() const { return gl_->count(); }

bool StereoPanel::serves(uint32_t sensor) const {
    for (const ke::SensorObject& s : builder_->graph().sensors)
        if (s.id == sensor) return s.kind == ke::SensorKind::Stereo && s.depth;
    return false;
}

std::vector<uint32_t> StereoPanel::servedCameras(const ke::Frame& frame) const {
    std::vector<uint32_t> out;
    std::set<uint32_t> enabled;
    for (const auto& s : builder_->graph().sensors)
        if (s.kind == ke::SensorKind::Stereo && s.depth) enabled.insert(s.id);
    for (const ke::SensorVis& s : frame.sensors)
        if (s.kind == 6 && enabled.count(s.id)) out.push_back(s.id);
    std::sort(out.begin(), out.end());
    return out;
}

void StereoPanel::took(const ke::Frame* frame, uint32_t sensor) {
    lastCamera_ = sensor;
    if (frame != lastFrame_) lastFrame_ = frame, served_.clear();
    served_.insert(sensor);
}

void StereoPanel::saveClicked() {
    const std::shared_ptr<const ke::Frame>& frame = view_->snapshot();
    if (const int sensor = pickedSensor()) emit saveRequested(sensor);
    else status_->setText(nothingToShow(frame.get()));
}

void StereoPanel::showEyes(bool on) { eyes_->setChecked(on); }

void StereoPanel::showTruth(bool on) { truth_->setChecked(on); }
bool StereoPanel::grayscale() const { return gray_->isChecked(); }
void StereoPanel::setGrayscale(bool on) {
    gray_->setChecked(on);
    gl_->setGrayscale(on);
    lastFrame_ = nullptr;
    emit graphDepthChanged();
}

bool StereoPanel::truthShown() const { return truth_->isChecked(); }

QStringList StereoPanel::stereoFiles(const QString& directory) {
    QStringList paths;
    for (const auto& file : QDir(directory).entryInfoList(QDir::Files | QDir::Readable, QDir::Name | QDir::IgnoreCase))
        if (stereoFile(file)) paths << file.absoluteFilePath();
    return paths;
}

QStringList StereoPanel::depthSources() const {
    QStringList sources;
    for (const auto& word : ke::stereoMatchers())
        if (!ke::stereoMatcherNeedsModel(word)) sources << QString::fromStdString(word);
    sources << stereoFiles(modelDirectory());
    if (!model_.isEmpty() && !sources.contains(model_) && stereoFile(QFileInfo(model_))) sources << model_;
    return sources;
}

QString StereoPanel::depthSource() const {
    return ke::stereoMatcherNeedsModel(matcherKey_.toStdString()) ? model_ : matcherKey_;
}

QString StereoPanel::engineWord() const {
    return engine_->currentIndex() > 0 ? engine_->currentData().toString() : QStringLiteral("auto");
}

void StereoPanel::refreshSources() {
    const QSignalBlocker block(who_);
    who_->clear();
    for (const QString& source : depthSources()) {
        const bool file = QDir::isAbsolutePath(source);
        who_->addItem(file ? QFileInfo(source).fileName() : QString::fromStdString(ke::stereoMatcherTitle(source.toStdString())), source);
        if (file) who_->setItemData(who_->count() - 1, source, Qt::ToolTipRole);
    }
    who_->setPlaceholderText(uiText("Kinetica", "Выберите модель…"));
    who_->setCurrentIndex(who_->findData(depthSource()));
    who_->setToolTip(depthSource() + "\n" + modelDirectory());
    who_->view()->setMinimumWidth(who_->view()->sizeHintForColumn(0) + 40);
    const bool network = ke::stereoMatcherNeedsModel(matcherKey_.toStdString());
    engine_->setVisible(network);
    const auto supported = enginesFor(model_);
    auto* items = static_cast<QStandardItemModel*>(engine_->model());
    for (int i = 1; i < engine_->count(); ++i)
        items->item(i)->setEnabled(supported.contains(engine_->itemData(i).toString()));
}

void StereoPanel::resetMatcher() {
    matcher_.reset();
    lastFrame_ = nullptr;
    within_ = -1;
    fps_ = fpsPasses_ = 0;
    fpsClock_.invalidate();
    gpuWhyShown_ = false;
    status_->setToolTip({});
}

bool StereoPanel::selectDepthSource(const QString& source, const QString& engine, QString& error) {
    const bool file = QDir::isAbsolutePath(source);
    const QString word = file ? QStringLiteral("neural-stereo") : source;
    const auto& matchers = ke::stereoMatchers();
    if (file && !stereoFile(QFileInfo(source))) {
        error = uiText("Kinetica", "Проверьте файл модели, рецепт stereo и поддержку формата движком.");
        return false;
    }
    if (!file && (std::find(matchers.begin(), matchers.end(), word.toStdString()) == matchers.end() ||
                  ke::stereoMatcherNeedsModel(word.toStdString()))) {
        error = "Choose a depth source from sensor_watch {models: true}";
        return false;
    }
    if (engine != "auto" && (!file || !enginesFor(source).contains(engine))) {
        error = "Incompatible inference engine: " + engine;
        return false;
    }
    matcherKey_ = word;
    if (file) model_ = source;
    engine_->setCurrentIndex(engine == "auto" ? 0 : engine_->findData(engine));
    resetMatcher();
    refreshSources();
    return true;
}

bool StereoPanel::chooseEngine(const QString& word) {
    const int i = engine_->findData(word);
    if (i < 0) return false;
    engine_->setCurrentIndex(i);
    resetMatcher();
    return true;
}

QString StereoPanel::matcherWord() const { return matcherKey_; }

bool StereoPanel::chooseMatcher(const QString& word) {
    const auto& matchers = ke::stereoMatchers();
    if (std::find(matchers.begin(), matchers.end(), word.toStdString()) == matchers.end()) return false;
    matcherKey_ = word;
    resetMatcher();
    refreshSources();
    return true;
}

void StereoPanel::chooseModel(const QString& file) {
    model_ = file;
    resetMatcher();
    refreshSources();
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
    job.scale = gl_->scaleOf(job.sensor.id); // where the camera's colours stand now: the worker goes on from there
    job.cell = gl_->cell();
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
        if (ok) { // what the window's thread would spend on the pass is done here: the depth coloured, the pictures in the format the panel paints
            const float fb = float(job.focal * job.baseline);
            job.depth = StereoView::colourDepth(disparity, fb, job.scale);
            if (!job.truth.empty()) {
                job.truthDepth = StereoView::colourMetres(disparity.width, disparity.height, job.scale, [&](size_t i) { return job.truth[i]; });
                job.error = StereoView::errorMap(disparity, fb, job.truth, job.within, job.dense);
            }
            job.left = job.left.convertToFormat(QImage::Format_RGB32), job.right = job.right.convertToFormat(QImage::Format_RGB32);
            for (QImage* picture : {&job.depth, &job.left, &job.truthDepth, &job.error}) // what the panel paints, at the size it paints it: no scaling on the window's thread
                if (job.cell.isValid() && !picture->isNull() && picture->size() != job.cell) *picture = picture->scaled(job.cell, Qt::IgnoreAspectRatio, Qt::SmoothTransformation);
        }
        const QString name = QString::fromStdString(matcher->name());
        if (!self) return;
        QMetaObject::invokeMethod(self.data(), [self, matcher, job = std::move(job), disparity = std::move(disparity), ms, name, ok, error]() mutable {
            if (!self) return;
            if (self->matcher_ == matcher) { // a late answer of the previous choice must not replace the new depth
                if (ok) self->shown(job, std::move(disparity), ms, name);
                else self->failed(QString::fromStdString(error));
            }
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
    if (!graphCameras_.empty()) emit graphDepthChanged();
    status_->setStyleSheet("color: #f07a6e");
    status_->setText(why);
}

void StereoPanel::shown(Job& job, ke::DisparityMap disparity, double matchMs, const QString& matcher) {
    if (!serves(job.sensor.id)) return; // a result that came after its camera's output was turned off: no row comes back for it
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
    if (eyes_->isChecked() || inspectorCameras_.count(job.sensor.id))
        gl_->setPair(job.sensor.id, titleOf(job.sensor.id), job.left, job.right);
    if (!job.depth.isNull() && job.scale.grayscale != grayscale()) {
        job.depth = {};
        job.error = {};
        lastFrame_ = nullptr;
    }
    if (job.depth.isNull()) job.scale = gl_->scaleOf(job.sensor.id), job.depth = StereoView::colourDepth(disparity_, float(job.focal * job.baseline), job.scale); // a pass done whole here
    gl_->setDisparity(job.sensor.id, titleOf(job.sensor.id), disparity_, job.focal * job.baseline, std::move(job.depth), job.scale);
    if (graphCameras_.count(job.sensor.id)) emit graphDepthChanged();
    if (!job.error.isNull()) gl_->setTruth(job.sensor.id, titleOf(job.sensor.id), std::move(job.truthDepth), std::move(job.error)), within_ = job.within;
    status_->setText(QString(uiText("Kinetica", "Датчик №%1, %2×%3, f = %4 px, база %5 см. Отрисовка пары %6 мс, сопоставление %7 мс (%8)%9"))
                         .arg(job.sensor.id).arg(job.sensor.width).arg(job.sensor.height).arg(job.focal, 0, 'f', 0).arg(job.baseline * 100, 0, 'f', 1)
                         .arg(renderMs_, 0, 'f', 1).arg(matchMs, 0, 'f', 0).arg(matcher).arg(fps_ >= 1 ? QString(". ") + QString(uiText("Kinetica", "%1 к/с")).arg(fps_, 0, 'f', 0) : QString())
                     + (job.within >= 0 ? QString(uiText("Kinetica", ". В пределах 2 % от истины: %1 % пикселей (плотность %2 %)")).arg(100 * job.within, 0, 'f', 1).arg(100 * job.dense, 0, 'f', 0) : QString()));
    stages_.show = double(showClock.nsecsElapsed()) * 1e-6;
}

void StereoPanel::tick() {
    const bool graphOnly = !isVisible();
    if (!live_->isChecked() || (graphOnly && graphCameras_.empty() && inspectorCameras_.empty())) {
        if (pairing_) pairing_ = false, view_->dropStereoRequest(); // the panel is off: a pair asked for is let go, not taken from a stale scene later
        return;
    }
    if (pairing_ || (busy_ && next_)) return;
    const std::shared_ptr<const ke::Frame>& frame = view_->snapshot();
    if (!frame) return;
    // When the dock is hidden, render only the cameras requested by visible cards or list rows.
    // One pass serves all cards bound to that camera, even while the dock is open.
    if (graphOnly && gpuClock_.isValid() && gpuClock_.elapsed() < 66) return;
    auto cameras = servedCameras(*frame);
    if (graphOnly) {
        cameras.erase(std::remove_if(cameras.begin(),cameras.end(),
            [&](uint32_t id){ return !graphCameras_.count(id) && !inspectorCameras_.count(id); }),cameras.end());
        if (cameras.empty()) return;
    }
    // Continue round-robin across frames. A moving world used to starve all but camera one.
    const auto nextCamera = std::upper_bound(cameras.begin(), cameras.end(), lastCamera_);
    std::rotate(cameras.begin(), nextCamera, cameras.end());
    const bool sameFrame = frame.get() == lastFrame_;
    const auto waiting = std::find_if(cameras.begin(), cameras.end(), [&](uint32_t id) { return !sameFrame || !served_.count(id); });
    if (sameFrame && (cameras.empty() || waiting == cameras.end())) return; // nothing new to look at: every camera has had this frame
    // A pass is let go when the last was too near: not before 1/60 s (a person watching sees no more; 1/20 s - what a robot needs - held the panel at 14 a second, the
    // pair's way through the window's frames adding its own two) and not before four times what the window's thread spent on the last one - the pair costs the card two
    // draws of the scene, and the network the card's time too, so the panel keeps to its share however many frames the scene gives.
    if (gpuClock_.isValid() && gpuClock_.elapsed() < std::max(1000.0 / 60.0, 4.0 * renderMs_)) return;
    // The GPU-resident way is experimental: it shares OpenGL's textures with CUDA on the window's thread, and measured live (PRIME, a display on another card) it
    // stalls the window for a second at a time and once brought it down; the self-tests, with no display, run it clean. Off until it has a context and a thread of its own.
    static const bool gpuWay = qEnvironmentVariableIntValue("KE_GPU_STEREO") != 0;
    if (gpuWay && !graphOnly && inspectorCameras_.empty() && !eyes_->isChecked() && !busy_) { // the pictures of the eyes are asked for: the processor's way, they are read back; else the card does it all
        QString reason;
        if (gpuPass(0, &reason)) return;
        if (gpu_ == 2 && !reason.isEmpty() && !gpuWhyShown_) gpuWhyShown_ = true, status_->setToolTip(reason); // why this matcher is not on the GPU, for the curious
    }
    gl_->forgetExcept(cameras);
    QString why;
    if (cameras.empty()) {
        Job job;
        gl_->clearAll();
        capture(0, job, &why); // says why there is nothing to show
        failed(why);
        took(frame.get(), 0);
        return;
    }
    if (!beginPair(int(*waiting), &why)) failed(why);
}
