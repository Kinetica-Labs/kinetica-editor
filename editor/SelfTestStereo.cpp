// A stereo camera's pair, from the window to a matcher and back to the truth: a textured scene, a stereo camera looking at it, sensor_frame
// drawing the two eyes at the camera's size with the renderer's true depth beside the left one; the pair is consistent with that depth
// (a pixel of the left picture is the right one's d pixels over, d = f B / Z), and a stereo matcher of the table, given only the pictures,
// finds the depth of the near box within a few per cent.
#include "SelfTestSupport.h"
#include "EditorOps.h"
#include "MainWindow.h"
#include "StereoPanel.h"
#include <QDockWidget>
#include "devices/Inference.h"
#include "devices/ModelRecipe.h"
#include "devices/StereoMatcher.h"
#include <QAction>
#include <QCheckBox>
#include <QGraphicsView>
#include <QMouseEvent>
#include <QListWidget>
#include <QScrollBar>
#include <QTabWidget>
#include <QComboBox>
#include <QTemporaryDir>
#include <QDir>
#include <QElapsedTimer>
#include <QPushButton>
#include <QTimer>
#include <QFileDialog>
#include <QApplication>
#include <QSettings>
#include <QMenu>
#include <QFileInfo>

namespace {
// In front, not hidden behind the inspector tab it shares a dock with: a tabbed-away widget is not visible.
bool stereoPanelShown(QMainWindow& w) {
    StereoPanel* panel = dynamic_cast<MainWindow&>(w).stereoPanel();
    return panel && panel->isVisible();
}
} // namespace
#include <QFile>
#include <QImage>
#include <QJsonArray>
#include <QJsonObject>
using namespace ke;
using namespace selftest;

namespace {

GrayImage gray(const QImage& image) {
    const QImage g = image.convertToFormat(QImage::Format_Grayscale8);
    GrayImage out;
    out.width = g.width(), out.height = g.height(), out.pixels.resize(size_t(g.width()) * size_t(g.height()));
    for (int y = 0; y < g.height(); ++y) std::copy(g.constScanLine(y), g.constScanLine(y) + g.width(), out.pixels.begin() + ptrdiff_t(y) * g.width());
    return out;
}

} // namespace

int runStereoTests(QMainWindow& w, SceneBuilder& b, Viewport* view, const QString&) {
    Checker c;
    EditorOps& ops = *dynamic_cast<MainWindow&>(w).operators();
    const auto call = [&](const QString& op, const QJsonObject& args) {
        QJsonObject answer;
        ops.run(op, args, [&answer](const QJsonObject& r) { answer = r; }, "ui");
        waitUntil([&] { return !answer.isEmpty(); }, 5000);
        return answer;
    };
    // A catalogue query must neither open the dock nor run untrusted weights. Use empty stand-ins.
    {
        auto* dock = w.findChild<QDockWidget*>("stereoDock");
        auto* choices = w.findChild<QComboBox*>("stereoWho");
        const bool wasVisible = dock->isVisible();
        const auto state = call("sensor_watch", {{"models", true}});
        c.check(state["ok"].toBool() && state["models"].isArray() && dock->isVisible() == wasVisible,
                "listing the stereo models preserves the dock");
        const auto gray = call("sensor_watch", {{"grayscale", true}});
        auto* toggle = w.findChild<QCheckBox*>("stereoGrayscale");
        c.check(gray["grayscale"].toBool() && toggle && toggle->isChecked() && dock->isVisible() == wasVisible,
                "switching depth palettes preserves the dock");
        if (toggle) toggle->click();
        c.check(!call("sensor_watch", {{"models",true}})["grayscale"].toBool(), "the depth palette button and API agree");
        const QString ext = makeInferenceEngine("openvino") ? ".onnx" : makeInferenceEngine("tensorrt") ? ".engine" : "";
        QTemporaryDir dir;
        if (!ext.isEmpty() && dir.isValid()) {
            const auto put = [&](const QString& name, const QByteArray& data) {
                QFile file(dir.filePath(name));
                return file.open(QIODevice::WriteOnly) && file.write(data) == data.size();
            };
            put("custom" + ext, "test");
            put("custom.json", R"({"task":"stereo"})");
            put("other" + ext, "test");
            put("other.json", R"({"task":"detector"})");
            put("unknown" + ext, "test");
            put("lightstereo_sample" + ext, "test");
            put("lightstereo_sample.bin", "test");
            const QString custom = dir.filePath("custom" + ext);
            c.check(StereoPanel::stereoFiles(dir.path()) == QStringList{custom, dir.filePath("lightstereo_sample" + ext)},
                    "only stereo recipes of supported formats, by sidecar or family");
            const auto chosen = call("sensor_watch", {{"on", false}, {"model", custom}});
            c.check(chosen["model"] == custom && choices && choices->currentData() == custom,
                    "a custom model is the same selection in the panel and the API");
            c.check(!call("sensor_watch", {{"model", dir.filePath("other" + ext)}})["ok"].toBool() &&
                    !call("sensor_watch", {{"model", custom}, {"engine", "unknown"}})["ok"].toBool() &&
                    call("sensor_watch", {{"models", true}})["model"] == custom,
                    "invalid recipe or engine leaves the model intact");
            QFile::remove(custom);
            c.check(!StereoPanel::stereoFiles(dir.path()).contains(custom), "reopening the list drops a removed model");
            if (!state["model"].toString().isEmpty())
                call("sensor_watch", {{"on", wasVisible}, {"model", state["model"]}, {"engine", state["engine"]}});
        }
    }
    b.newScene();
    pump(100);
    const auto box = [&](const char* name, double x, double y, double z, double sx, double sy, double sz, const char* kind, int repeats) {
        const QString block = QString("entity \"%1\"\n  object id 0 visible 1 locked 0\n  shape box size %2 %3 %4 position %5 %6 %7 rotation 0 0 0 color 0.8 0.8 0.8\n"
                                      "  texture kind %8 repeats %9 file \"\"\n  rigid density 1000 friction 0.5 restitution 0 fixed 1 velocity 0 0 0 angular_velocity 0 0 0\n"
                                      "  collider kind auto fit 1 size 0.2 0.2 0.2 offset 0 0 0 rotation 0 0 0\nend\n").arg(name).arg(sx).arg(sy).arg(sz).arg(x).arg(y).arg(z).arg(kind).arg(repeats);
        call("scene_put", {{"block", block}});
    };
    box("floor", 3, -0.1, 0, 8, 0.2, 6, "stone", 10);
    box("wall", 5, 1, 0, 0.2, 3, 6, "speckle", 8);
    box("cube", 2.5, 0.35, 0.3, 0.7, 0.7, 0.7, "stone", 6);
    const QJsonObject made = call("assembly_camera", {{"position", QJsonArray{0.0, 0.7, 0.0}}, {"look_at", QJsonArray{4.0, 0.7, 0.0}}, {"width", 640}, {"height", 384}, {"baseline", 0.12}});
    const int sensor = made.value("sensor").toInt();
    // A click on the frustum (pickAll: a hit is what clickTarget makes of it) takes the camera's housing first, its eyes at the next click: the eyes alone were
    // dragged out of the housing (a trial).
    call("selection_set", {{"ids", QJsonArray{}}});
    const uint32_t first = b.clickTarget(uint32_t(sensor));
    call("selection_set", {{"ids", QJsonArray{made.value("housing").toInt()}}});
    const uint32_t second = b.clickTarget(uint32_t(sensor));
    call("selection_set", {{"ids", QJsonArray{}}});
    c.check(first == uint32_t(made.value("housing").toInt()) && second == uint32_t(sensor), "a click on a housed camera's frustum takes its housing, the next its eyes");
    call("sim_step", {{"frames", 1}, {"state", false}});
    const QString base = QDir::temp().filePath("kinetica-selftest-stereo");
    const QJsonObject frame = call("sensor_frame", {{"sensor", sensor}, {"truth", true}, {"file", base}});
    QImage left(frame.value("left").toString()), right(frame.value("right").toString());
    const int W = frame.value("width").toInt(), H = frame.value("height").toInt();
    const double focal = frame.value("focal_px").toDouble(), baseline = frame.value("baseline_m").toDouble();
    c.check(frame.value("ok").toBool() && left.width() == 640 && left.height() == 384 && right.size() == left.size() && W == 640 && H == 384,
            "sensor_frame draws the pair at the camera's own size, 640 x 384");
    QFile depthFile(frame.value("depth").toString());
    std::vector<float> depth;
    if (depthFile.open(QIODevice::ReadOnly)) {
        const QByteArray bytes = depthFile.readAll();
        depth.assign(reinterpret_cast<const float*>(bytes.constData()), reinterpret_cast<const float*>(bytes.constData()) + bytes.size() / int(sizeof(float)));
    }
    c.check(depth.size() == size_t(W) * size_t(H) && focal > 400 && focal < 600 && std::fabs(baseline - 0.12) < 1e-6,
            "the truth is a float per pixel; the focal length (about 500 px) and the baseline (12 cm) come with the pair");
    if (depth.size() != size_t(W) * size_t(H) || left.isNull() || right.isNull()) {
        c.check(false, "the pair and its depth are there to be checked");
        return c.failures;
    }
    // Consistency of the geometry: the right picture at x - d is the left one at x, d = f B / Z, far better than at a shift of 4 px.
    const QImage L = left.convertToFormat(QImage::Format_Grayscale8), R = right.convertToFormat(QImage::Format_Grayscale8);
    double exact = 0, shifted = 0;
    long n = 0;
    for (int y = 40; y < H - 40; y += 2)
        for (int x = 80; x < W - 80; x += 2) {
            const float Z = depth[size_t(y) * size_t(W) + size_t(x)];
            if (Z <= 0) continue;
            const int d = int(std::lround(focal * baseline / Z));
            if (d < 3 || x - d - 4 < 0) continue;
            exact += std::abs(int(L.constScanLine(y)[x]) - int(R.constScanLine(y)[x - d])), shifted += std::abs(int(L.constScanLine(y)[x]) - int(R.constScanLine(y)[x - d - 4])), ++n;
        }
    std::printf("  the pair against the truth: %ld pixels, mean grey difference %.2f at the true disparity, %.2f four pixels off\n", n, exact / double(n), shifted / double(n));
    c.check(n > 1000 && exact / double(n) < 0.35 * shifted / double(n), "a pixel of the left picture is the right one's d = f B / Z pixels over, far better than four pixels off");
    // A matcher of the table that needs no model file (OpenCV's, when it is built in; the table's first row may be a network), given the two pictures alone, finds the near box's depth.
    std::string plain;
    for (const std::string& word : stereoMatchers())
        if (!stereoMatcherNeedsModel(word)) { plain = word; break; }
    if (plain.empty()) {
        std::printf("  no stereo matcher without a model file is built in (OpenCV was not found): the matching is skipped\n");
    } else {
        StereoSettings settings;
        settings.maxDisparity = 128;
        const auto matcher = makeStereoMatcher(plain, settings);
        DisparityMap found;
        std::string error;
        const bool computed = matcher && matcher->compute(gray(left), gray(right), found, error);
        c.check(computed, "the matcher takes the camera's pair");
        if (computed) {
        double within = 0;
        long counted = 0, valid = 0;
        for (int y = 150; y < 230; ++y)
            for (int x = 280; x < 360; ++x) { // inside the box's front face, clear of its edges
                const float Z = depth[size_t(y) * size_t(W) + size_t(x)];
                if (Z <= 0 || Z > 3.0f) continue;
                ++counted;
                const Real z = depthFromDisparity(Real(focal), Real(baseline), found.at(x, y));
                if (z > 0) ++valid, within += std::fabs(double(z) - double(Z)) < 0.04 * double(Z);
            }
        std::printf("  %s: the near box, %ld pixels, %ld found, %.1f%% of them within 4%% of the true distance\n", matcher ? matcher->name().c_str() : "-", counted, valid, valid ? 100.0 * within / double(valid) : 0.0);
        c.check(counted > 1000 && valid > 0.8 * double(counted) && within > 0.9 * double(valid), "the matcher finds the box's distance from the pictures alone");
        // The error by distance, where the matcher found one: a pixel of disparity weighs more the farther the point.
        const auto bandOf = [&](const DisparityMap& found, float zLo, float zHi, const char* name) {
            std::vector<double> errors;
            long all = 0;
            for (int y = 20; y < H - 20; ++y)
                for (int x = 160; x < W - 20; ++x) {
                    const float Z = depth[size_t(y) * size_t(W) + size_t(x)];
                    if (Z < zLo || Z >= zHi) continue;
                    ++all;
                    const Real z = depthFromDisparity(Real(focal), Real(baseline), found.at(x, y));
                    if (z > 0) errors.push_back(std::fabs(double(z) - double(Z)) / double(Z));
                }
            std::sort(errors.begin(), errors.end());
            if (errors.empty()) return;
            std::printf("  %-22s %6ld pixels, %5.1f%% found, relative error: median %.2f%%, 90th percentile %.2f%%\n", name, all, 100.0 * double(errors.size()) / double(all),
                        100.0 * errors[errors.size() / 2], 100.0 * errors[errors.size() * 9 / 10]);
        };
        const auto band = [&](float zLo, float zHi, const char* name) { bandOf(found, zLo, zHi, name); };
        band(1.5f, 3.0f, "the near box (2.2 m)");
        band(3.0f, 4.6f, "the floor (3 to 4.6 m)");
        band(4.6f, 6.0f, "the far wall (4.9 m)");
        // Every network that is here, on the same pair, by the same bands: who is how accurate (the matcher, its model, its engine - the choices of the panel).
        {
            struct Net { const char* label; const char* file; const char* engine; };
            const QString folder = QDir::home().filePath("DATA-MODELS_NN");
            for (const Net& net : {Net{"LightStereo 256x512 fp16 (the fast one)", "lightstereo_opt_256x512_fp16.engine", "tensorrt"}, Net{"LightStereo 576x960", "lightstereo_576x960_rtx3060.engine", "tensorrt"}, Net{"CREStereo 240x320", "crestereo_combined_240x320.engine", "tensorrt"},
                                   Net{"FFStereo 576x960", "ffstereo_576x960_fp16.engine", "tensorrt"}, Net{"LightStereo 256x512 (OpenVINO)", "lightstereo_opt_256x512.xml", "openvino"}}) {
                const QString path = folder + "/" + net.file;
                if (!QFileInfo::exists(path) || (std::string(net.engine) == "tensorrt" ? false : !makeInferenceEngine(net.engine))) continue;
                if (!makeInferenceEngine(net.engine)) continue;
                StereoSettings ns;
                ns.model = path.toStdString(), ns.engine = net.engine;
                ns.recipe = ModelRecipe::find(ns.model, (QDir(QCoreApplication::applicationDirPath()).filePath("../data/models")).toStdString());
                if (ns.recipe.empty()) ns.recipe = ModelRecipe::find(ns.model, std::string(KE_SOURCE_DIR) + "/data/models");
                const auto net_matcher = makeStereoMatcher("neural-stereo", ns);
                DisparityMap nf;
                std::string why;
                if (!net_matcher || !net_matcher->compute(gray(left), gray(right), nf, why)) {
                    std::printf("  %s: %s\n", net.label, why.c_str());
                    continue;
                }
                std::printf("  -- %s\n", net.label);
                bandOf(nf, 1.5f, 3.0f, "the near box (2.2 m)");
                bandOf(nf, 3.0f, 4.6f, "the floor (3 to 4.6 m)");
                bandOf(nf, 4.6f, 6.0f, "the far wall (4.9 m)");
            }
        }
        // A picture to look at: the left eye, the true depth, the matcher's depth, the error - the same scale (1.5 to 5 m, «turbo»), black where none.
        const auto heat = [&](Real z) { const Rgb8 k = z > 0 ? turbo((z - 1.5_r) / 3.5_r) : Rgb8{0, 0, 0}; return qRgb(k.r, k.g, k.b); };
        QImage sheet(W * 2, H * 2, QImage::Format_RGB32);
        sheet.fill(Qt::black);
        for (int y = 0; y < H; ++y)
            for (int x = 0; x < W; ++x) {
                const Real truth = Real(depth[size_t(y) * size_t(W) + size_t(x)]), est = depthFromDisparity(Real(focal), Real(baseline), found.at(x, y));
                sheet.setPixel(x, y, left.pixel(x, y));
                sheet.setPixel(W + x, y, heat(truth));
                sheet.setPixel(x, H + y, heat(est));
                const Real e = truth > 0 && est > 0 ? std::fabs(est - truth) / truth : Real(-1); // relative error, 0..10 % on the scale
                sheet.setPixel(W + x, H + y, e < 0 ? qRgb(0, 0, 0) : heat(1.5_r + 3.5_r * std::min<Real>(e / 0.10_r, 1)));
            }
        sheet.save(QDir::temp().filePath("kinetica-stereo-check.png"));
        }
    }
    // «Рендер: красиво»: the same view through the chain of shaders (occlusion, glow, smooth edges) is a picture of its own - drawn, not blank, not the quick one -
    // chosen through the API as the menu has it, and a camera's own picture is not touched by it.
    {
        const auto frame = [&](const char* quality) {
            call("view_set_quality", {{"quality", quality}});
            pump(250);
            return view->grabFramebuffer().convertToFormat(QImage::Format_RGB32);
        };
        const QImage quick = frame("quick"), beautiful = frame("beautiful");
        double different = 0;
        for (int y = 0; y < std::min(quick.height(), beautiful.height()); y += 2)
            for (int x = 0; x < std::min(quick.width(), beautiful.width()); x += 2)
                different += std::abs(qGray(quick.pixel(x, y)) - qGray(beautiful.pixel(x, y)));
        different /= std::max(1.0, double(quick.width() / 2) * double(quick.height() / 2));
        std::printf("  the beautiful frame differs from the quick one by %.2f grey levels a pixel; the chain's passes took %.2f ms on the card\n", different, view->beautifulMs());
        if (view->beautifulAvailable()) {
            c.check(!MainWindow::looksBlank(beautiful) && different > 0.3, "the beautiful frame is drawn and is not the quick one");
            c.check(call("view_set_quality", {}).value("quality").toString() == "beautiful", "view_set_quality answers the choice made");
            const QJsonObject pair = call("sensor_frame", {{"sensor", sensor}, {"file", QDir::temp().filePath("kinetica-selftest-quality")}});
            QImage inBeautiful(pair.value("left").toString());
            call("view_set_quality", {{"quality", "quick"}});
            const QJsonObject again = call("sensor_frame", {{"sensor", sensor}, {"file", QDir::temp().filePath("kinetica-selftest-quality")}});
            c.check(inBeautiful == QImage(again.value("left").toString()), "a camera's own picture is the same in both qualities");
            QFile::remove(QDir::temp().filePath("kinetica-selftest-quality_left.png")), QFile::remove(QDir::temp().filePath("kinetica-selftest-quality_right.png"));
        } else std::printf("  (this GL cannot run the chain: the beautiful frame is skipped)\n");
        // «Каркас»: the bodies' edges, no fill - a frame of its own; Alt+Z (its action) goes there and back to what was on
        call("view_set_quality", {{"quality", "quick"}});
        const QImage wire = frame("wire");
        c.check(!MainWindow::looksBlank(wire) && wire != quick && call("view_set_quality", {}).value("quality").toString() == "wire", "«Каркас» draws a frame of its own");
        QAction* key = w.findChild<QAction*>("qualityWire");
        const auto now = [&] { return call("view_set_quality", {}).value("quality").toString(); };
        key->trigger(), pump(50);
        const QString back = now();
        key->trigger(), pump(50);
        c.check(back == "quick" && now() == "wire" && key->shortcut() == QKeySequence("Alt+Z"), "Alt+Z turns «Каркас» off to the quality before it and on again");
        call("view_set_quality", {{"quality", "quick"}});
    }
    // «Точно»: the view traced by rays - a picture of its own, saved, of the size asked and not blank; the answer comes from the pool's thread when it is done.
    {
        const QString file = QDir::temp().filePath("kinetica-selftest-traced.png");
        const QJsonObject r = call("view_screenshot", {{"traced", true}, {"width", 192}, {"samples", 4}, {"file", file}});
        const QImage image = QImage(file).convertToFormat(QImage::Format_RGB32);
        std::printf("  the traced picture: %dx%d, %.2f s\n", image.width(), image.height(), r.value("seconds").toDouble());
        c.check(r.value("ok").toBool() && r.value("traced").toBool() && image.width() == 192 && !MainWindow::looksBlank(image), "view_screenshot {traced} draws the view by tracing rays");
        QFile::remove(file);
    }
    // The panel: the same camera in the «Стерео» dock - the two pictures as textures, the depth coloured by the GPU from the disparity alone.
    if (StereoPanel* panel = dynamic_cast<MainWindow&>(w).stereoPanel(); panel && !plain.empty()) { // a matcher that needs no model file: the table's first row may be a network, and then there is no depth to draw
        panel->chooseMatcher(QString::fromStdString(plain));
        w.findChild<QDockWidget*>("stereoDock")->show();
        pump(100);
        panel->setRange(0.5, 6.0);
        QString why;
        const bool shown = panel->refreshNow(0, &why);
        pump(150);
        const QImage picture = panel->grabPicture().convertToFormat(QImage::Format_RGB32);
        c.check(shown && panel->disparity().width == 640 && panel->focalPixels() > 400, "the panel draws the camera's pair and matches it");
        // What the shader made of the scene: the wall (4.9 m) is the scale's red-orange, the box (2.2 m) its cyan, and the wall stands above the box,
        // as in the picture (an upside-down depth would put it below).
        long warm = 0, cool = 0;
        double warmY = 0, coolY = 0;
        for (int y = 0; y < picture.height(); ++y)
            for (int x = 0; x < picture.width(); ++x) {
                const QRgb p = picture.pixel(x, y);
                const bool isWarm = qRed(p) > 170 && qBlue(p) < 90 && qGreen(p) < 140, isCool = qBlue(p) > 150 && qRed(p) < 100 && qGreen(p) > 120;
                warm += isWarm, cool += isCool, warmY += isWarm ? y : 0, coolY += isCool ? y : 0;
            }
        std::printf("  the panel %dx%d: %ld pixels of the wall's colour, %ld of the box's; the wall's mean row %.0f, the box's %.0f; %.1f ms to draw the pair, %.0f ms to match it\n",
                    picture.width(), picture.height(), warm, cool, warm ? warmY / double(warm) : 0.0, cool ? coolY / double(cool) : 0.0, panel->renderMs(), panel->matchMs());
        c.check(warm > 1500 && cool > 500 && warmY / double(warm) < coolY / double(cool), "the GPU colours the depth: the wall is the scale's red, the box its cyan, the wall above the box");
        // The timer's own way: a new frame of the scene is drawn here and matched on a worker thread, the window kept going meanwhile.
        const int before = panel->passes();
        call("sim_step", {{"frames", 2}, {"state", false}});
        const bool timed = waitUntil([&] { return panel->passes() > before; }, 5000);
        c.check(timed, "the panel's timer takes a new frame and its depth comes back from the worker thread");
        // «Истина»: the left eye's true depth comes with the live pair, the same way, and the estimate is held against it on the worker.
        panel->showTruth(true);
        const int beforeTruth = panel->passes();
        call("sim_step", {{"frames", 2}, {"state", false}});
        const bool truthTimed = waitUntil([&] { return panel->passes() > beforeTruth && panel->within() >= 0; }, 5000);
        std::printf("  «Истина»: %.1f %% of the estimated pixels within 2 %% of the true depth\n", 100 * panel->within());
        // The whole frame at 2 % - walls, floor, edges: measured 74 % (the box's face alone at 4 %, above: over 90 %); a truth a row off would leave a few per cent.
        c.check(truthTimed && panel->within() > 0.6, "«Истина»: the true depth comes with the live pair, and the matcher's depth is within 2 % of it over most of the frame");
        panel->showTruth(false);
        // Who computes it is the panel's choice: the same camera through every network of the folder that has a recipe - each a file and its recipe, no
        // code of its own (LightStereo: ImageNet-normalised, one channel; CREStereo: raw 0..255, two channels, four inputs of two sizes) - the same two colours.
        const QString folder = QDir::home().filePath("DATA-MODELS_NN");
        struct Network { const char* file; const char* engine; };
        for (const Network& net : {Network{"lightstereo_576x960_rtx3060.engine", "tensorrt"}, Network{"crestereo_combined_240x320.engine", "tensorrt"}, Network{"lightstereo_opt_256x512.xml", "openvino"}, Network{"ffstereo_576x960_fp16.engine", "tensorrt"}}) {
            const QString file = net.file;
            if (!panel->chooseEngine(net.engine)) {
                std::printf("  (the %s engine is not built in: %s skipped)\n", net.engine, net.file);
                continue;
            }
            if (!QFileInfo::exists(folder + "/" + file)) {
                std::printf("  (%s is not here: skipped)\n", file.toUtf8().constData());
                continue;
            }
            panel->chooseMatcher("neural-stereo");
            panel->chooseModel(folder + "/" + file);
            QString whyNot;
            const bool shownNet = panel->refreshNow(0, &whyNot);
            pump(150);
            const QImage shot = panel->grabPicture().convertToFormat(QImage::Format_RGB32);
            long nwarm = 0, ncool = 0;
            for (int y = 0; y < shot.height(); ++y)
                for (int x = 0; x < shot.width(); ++x) {
                    const QRgb p = shot.pixel(x, y);
                    nwarm += qRed(p) > 170 && qBlue(p) < 90 && qGreen(p) < 140, ncool += qBlue(p) > 150 && qRed(p) < 100 && qGreen(p) > 120;
                }
            std::printf("  %s on %s: %ld pixels of the wall's colour, %ld of the box's; %.0f ms\n", net.file, net.engine, nwarm, ncool, panel->matchMs());
            c.check(shownNet && nwarm > 800 && ncool > 200, (std::string("the network ") + net.file + " on " + net.engine + " gives the depth the same two colours: " + whyNot.toStdString()).c_str());
        }
        // All on the GPU: the same fast network, the pair drawn at its size, made its input by a shader, run on those textures and its answer a texture the panel draws -
        // nothing read back. The same two colours as the processor's way; and how many passes a second the card does when nothing else limits it.
        if (QFileInfo::exists(folder + "/lightstereo_opt_256x512_fp16.engine") && panel->chooseEngine("tensorrt")) {
            panel->chooseMatcher("neural-stereo");
            panel->chooseModel(folder + "/lightstereo_opt_256x512_fp16.engine");
            panel->showEyes(false);
            QString whyNot;
            const bool ran = panel->gpuPassNow(0, &whyNot);
            const bool noNvidiaGl = !ran && whyNot.contains("NVIDIA card"); // the window's OpenGL is another card's: CUDA cannot share its textures, the processor's way serves
            pump(250);
            const QImage gpuShot = panel->grabPicture().convertToFormat(QImage::Format_RGB32);
            long gwarm = 0, gcool = 0;
            for (int y = 0; y < gpuShot.height(); ++y)
                for (int x = 0; x < gpuShot.width(); ++x) {
                    const QRgb p = gpuShot.pixel(x, y);
                    gwarm += qRed(p) > 170 && qBlue(p) < 90 && qGreen(p) < 140, gcool += qBlue(p) > 150 && qRed(p) < 100 && qGreen(p) > 120;
                }
            std::printf("  all on the GPU: %ld pixels of the wall's colour, %ld of the box's (%s)\n", gwarm, gcool, whyNot.toUtf8().constData());
            if (noNvidiaGl) std::printf("  (the window's OpenGL is not on the NVIDIA card: the GPU-resident pass is skipped)\n");
            else c.check(ran && gwarm > 800 && gcool > 200, ("the GPU-resident pass gives the depth the same two colours: " + whyNot.toStdString()).c_str());
            const int before = panel->passes();
            if (noNvidiaGl) panel->chooseMatcher(QString::fromStdString(stereoMatchers().front()));
            QElapsedTimer loop;
            loop.start();
            QString lastWhy;
            while (loop.elapsed() < 2000) {
                if (!panel->gpuPassNow(0, &whyNot)) lastWhy = whyNot;
                pump(0);
            }
            if (!lastWhy.isEmpty()) std::printf("  (a pass said: %s)\n", lastWhy.toUtf8().constData());
            std::printf("  the GPU-resident pass, one after another: %.0f a second (a pair drawn, made the input, run, shown: no pixel on the way through the processor); the window's thread spends %.1f ms issuing a pass\n", 1000.0 * double(panel->passes() - before) / double(loop.elapsed()), panel->renderMs());
        }
        // How fast it runs live: the fast network, the scene playing, the panel drawing and matching every new frame - passes a second.
        if (QFileInfo::exists(folder + "/lightstereo_opt_256x512_fp16.engine") && panel->chooseEngine("tensorrt")) {
            panel->chooseMatcher("neural-stereo");
            panel->chooseModel(folder + "/lightstereo_opt_256x512_fp16.engine");
            QAction* realtime = nullptr; // Simulation > "No faster than real time": on by default, one frame of 1/60 s per 1/60 s at most
            for (QAction* a : w.findChildren<QAction*>())
                if (a->isCheckable() && (a->text().contains("реального времени") || a->text().contains("real time", Qt::CaseInsensitive))) realtime = a;
            double rate[2] = {0, 0}; // passes a second: limited to real time, not
            for (const bool limited : {true, false}) {
                if (realtime) realtime->setChecked(limited);
                call("sim_play", {});
                pump(1500); // the model loads, the pipeline warms up
                const void* lastSnapshot = nullptr;
                int distinct = 0;
                QElapsedTimer probe;
                probe.start();
                while (probe.elapsed() < 1500) { // how many different frames of the scene the playing simulation gives a second
                    pump(1);
                    const void* now = view->snapshot().get();
                    distinct += now != lastSnapshot, lastSnapshot = now;
                }
                std::printf("  the playing scene gives %.0f new frames a second\n", 1000.0 * distinct / double(probe.elapsed()));
                const int from = panel->passes();
                QElapsedTimer clock;
                clock.start();
                pump(3000);
                const double fps = rate[limited ? 0 : 1] = 1000.0 * double(panel->passes() - from) / double(clock.elapsed());
                call("sim_stop", {});
                std::printf("  the panel live, the fast network: %.0f passes a second (a pair drawn, matched, coloured by the GPU each); drawing the pair %.1f ms, matching it %.1f ms\n", fps, panel->renderMs(), panel->matchMs());
                const StereoPanel::Stages st = panel->stages();
                std::printf("  one pass: draw the pair %.1f ms (window thread), grey %.1f + network %.1f ms (worker), show %.1f ms (window thread); worker %.1f, window %.1f ms of every pass\n", st.draw, st.grey, st.match, st.show, st.grey + st.match, st.draw + st.show);
                if (limited) std::printf("  (limited to real time)\n"); else std::printf("  (no real-time limit)\n");
            }
            if (realtime) realtime->setChecked(true);
            c.check(rate[0] > 4, "the panel keeps up with the playing scene on the fast network (60 passes a second at most: the limiter; the floor is low for a slow integrated GPU, the NVIDIA card gives 10-16)");
        }
        panel->chooseEngine(QString());
        panel->chooseMatcher(QString::fromStdString(stereoMatchers().front()));
        w.findChild<QDockWidget*>("stereoDock")->hide();
    }
    // The Sensor menu offers it: on a selected body the «Стереокамера» entry puts a camera with its housing on the face toward the view, and the
    // camera films at once.
    {
        b.newScene();
        pump(100);
        box("block", 2.0, 0.5, 0.0, 0.6, 0.6, 0.6, "stone", 6);
        call("selection_set", {{"ids", QJsonArray{call("scene_list", {{"kind", "entity"}}).value("objects").toArray().first().toObject().value("id").toInt()}}});
        pump(100);
        QAction* offered = nullptr;
        for (QAction* a : w.findChildren<QAction*>("addSensor6")) offered = a;
        if (!offered) offered = w.findChild<QAction*>("addSensor6");
        c.check(offered != nullptr, "the Sensor menu offers the stereo camera (addSensor6)");
        const size_t before = b.graph().sensors.size(), shapes = b.graph().entities.size();
        w.findChild<QDockWidget*>("stereoDock")->hide();
        if (offered) trigger(w, "addSensor6");
        pump(150);
        c.check(w.findChild<QDockWidget*>("stereoDock")->isVisible() && stereoPanelShown(w), "the Sensor menu's camera brings the «Стерео» panel in front of the inspector");
        const SensorObject* camera = nullptr;
        for (const SensorObject& s : b.graph().sensors)
            if (s.kind == SensorKind::Stereo) camera = &s;
        c.check(b.graph().sensors.size() == before + 1 && camera && camera->parent != 0 && b.graph().entities.size() == shapes, "the menu entry makes a stereo sensor that rides on the body, with no housing of its own");
        if (camera) {
            const QJsonObject pair = call("sensor_frame", {{"sensor", int(camera->id)}, {"file", QDir::temp().filePath("kinetica-selftest-menu-stereo")}});
            c.check(pair.value("ok").toBool() && pair.value("width").toInt() == camera->width, "the camera made from the menu films");
            QFile::remove(QDir::temp().filePath("kinetica-selftest-menu-stereo_left.png")), QFile::remove(QDir::temp().filePath("kinetica-selftest-menu-stereo_right.png"));
        }
    }
    // The camera's own card has the way in: «Картинка и глубина…» opens the panel on it, in front.
    {
        b.newScene();
        pump(100);
        call("assembly_camera", {{"position", QJsonArray{0.0, 0.7, 0.0}}, {"look_at", QJsonArray{3.0, 0.7, 0.0}}, {"housed", false}});
        const QJsonArray sensors = call("scene_list", {{"kind", "sensor"}}).value("objects").toArray();
        c.check(!sensors.isEmpty(), "a bare camera is in the scene list");
        if (!sensors.isEmpty()) call("selection_set", {{"ids", QJsonArray{sensors.first().toObject().value("id").toInt()}}});
        pump(150);
        w.findChild<QDockWidget*>("stereoDock")->hide();
        pump(50);
        QPushButton* depth = w.findChild<QPushButton*>("sensorDepth");
        c.check(depth && depth->isVisibleTo(depth->window()), "a stereo camera's card has the button to its picture and depth");
        if (depth) depth->click();
        pump(150);
        c.check(stereoPanelShown(w), "the card's button brings the «Стерео» panel in front");
    }
    // «К датчику» (and F): the view comes up to a small sensor instead of back to the whole scene.
    {
        b.newScene();
        pump(100);
        const QJsonObject made = call("assembly_camera", {{"position", QJsonArray{3.0, 0.7, 0.0}}, {"look_at", QJsonArray{4.0, 0.7, 0.0}}, {"housed", false}});
        call("selection_set", {{"ids", QJsonArray{made.value("sensor").toInt()}}});
        pump(150);
        call("view_look", {{"eye", QJsonArray{9.0, 5.0, 9.0}}, {"target", QJsonArray{0.0, 0.0, 0.0}}, {"glide", 0.0}});
        pump(100);
        const double far = call("view_get", {}).value("distance").toDouble();
        QPushButton* find = w.findChild<QPushButton*>("sensorFrame");
        c.check(find != nullptr, "a sensor's card has the «К датчику» button");
        if (find) find->click();
        pump(900);
        const double near = call("view_get", {}).value("distance").toDouble();
        std::printf("  the view from %.1f m to %.1f m of the sensor\n", far, near);
        c.check(near < 0.3 * far && near < 3.0, "the view comes up to the sensor");
    }
    // The panel's own «＋ Камера»: with nothing selected it stands a free camera where the view is, and that camera films.
    {
        b.newScene();
        pump(100);
        call("selection_set", {{"ids", QJsonArray{}}});
        const size_t before = b.graph().sensors.size(), shapes = b.graph().entities.size();
        QPushButton* add = w.findChild<QPushButton*>("stereoAdd");
        c.check(add != nullptr, "the stereo panel has the add-camera button");
        w.findChild<QDockWidget*>("stereoDock")->hide();
        pump(50);
        if (add) add->click();
        pump(150);
        c.check(w.findChild<QDockWidget*>("stereoDock")->isVisible() && stereoPanelShown(w), "a camera just made brings the «Стерео» panel in front of the inspector");
        const SensorObject* free = b.graph().sensors.empty() ? nullptr : &b.graph().sensors.back();
        c.check(b.graph().sensors.size() == before + 1 && free->kind == SensorKind::Stereo && free->parent == 0 && b.graph().entities.size() == shapes, "the panel's button stands a stereo camera in an empty scene: eyes alone, no body");
        if (free) { // and it films, with nothing in the scene to hold it
            const QJsonObject pair = call("sensor_frame", {{"sensor", int(free->id)}, {"file", QDir::temp().filePath("kinetica-selftest-free-stereo")}});
            c.check(pair.value("ok").toBool() && pair.value("width").toInt() == free->width, "a camera with no body films");
            QFile::remove(QDir::temp().filePath("kinetica-selftest-free-stereo_left.png")), QFile::remove(QDir::temp().filePath("kinetica-selftest-free-stereo_right.png")), QFile::remove(QDir::temp().filePath("kinetica-selftest-free-stereo_depth.f32"));
        }
    }
    // What a person has by hand of all this: the panel's «Сохранить кадр…» asks the window for the camera it serves; File ▸ Скриншот holds three kinds of one picture
    // (each the operation view_screenshot); «Настройки» has the switch of the agent plate.
    {
        auto* panel = w.findChild<StereoPanel*>();
        auto* save = w.findChild<QPushButton*>("stereoSave");
        int asked = -1;
        const QMetaObject::Connection listen = QObject::connect(panel, &StereoPanel::saveRequested, [&asked](int s) { asked = s; });
        // The click opens the window's file dialog, a modal loop: cancelled by a timer, as the gallery test does; where a dialog answers at once with its default name, the pair goes to the temporary folder, then gone.
        QTimer::singleShot(150, [] {
            if (auto* dialog = qobject_cast<QFileDialog*>(QApplication::activeModalWidget())) dialog->reject();
        });
        const QString here = QDir::currentPath();
        QDir::setCurrent(QDir::tempPath());
        if (save) save->click();
        pump(300);
        QDir::setCurrent(here);
        QObject::disconnect(listen);
        for (const QString& f : QDir::temp().entryList({"kinetica_stereo_2*.png"}, QDir::Files)) QFile::remove(QDir::temp().filePath(f));
        c.check(save && panel->pickedSensor() != 0 && asked == panel->pickedSensor(), "«Сохранить кадр…» in the panel asks the window to save the camera the panel serves");
        // The depth is the camera's own: the inspector's switch takes its row off the panel and puts it back; the camera the panel serves is never one that is off.
        int cam = 0; // a stereo camera of the scene as it stands now
        for (const ke::SensorObject& s : b.graph().sensors)
            if (s.kind == ke::SensorKind::Stereo) cam = int(s.id);
        b.select(uint32_t(cam));
        pump(100);
        QWidget* inspector = b.inspectorPanel();
        auto* output = inspector->findChild<QCheckBox*>("sensorDepthOn");
        const auto depthOf = [&b, &cam] {
            for (const ke::SensorObject& s : b.graph().sensors)
                if (int(s.id) == cam) return s.depth;
            return false;
        };
        const QJsonObject second = call("assembly_camera", {{"position", QJsonArray{1.0, 0.8, 1.5}}, {"look_at", QJsonArray{3.0, 0.5, 0.0}}, {"width", 320}, {"height", 240}});
        size_t cameras = 0; // the cameras whose output is on: a scene that stands still shows each of them, not the first only
        for (const ke::SensorObject& s : b.graph().sensors) cameras += s.kind == ke::SensorKind::Stereo && s.depth;
        pump(1500);
        const bool offered = output && output->isVisibleTo(inspector) && output->isChecked() && depthOf() && panel->pickedSensor() == cam && (plain.empty() || panel->rows() == cameras);
        if (output) output->setChecked(false);
        pump(1200);
        const bool turnedOff = !depthOf() && !panel->serves(uint32_t(cam)) && panel->pickedSensor() != cam && (plain.empty() || panel->rows() == cameras - 1);
        QString why;
        const bool none = !panel->refreshNow(1 << 30, &why) && !why.isEmpty(); // a camera that is not there: the reason is said
        if (output) output->setChecked(true);
        pump(1500);
        std::printf("  the camera's depth output: %zu cameras, offered %d, turned off %d, reason said %d, back on %d (served %d, camera %d, rows %zu)\n", cameras, offered, turnedOff, none, depthOf(), panel->pickedSensor(), cam, panel->rows());
        c.check(cameras >= 2 && offered && turnedOff && none && depthOf() && panel->pickedSensor() == cam && (plain.empty() || panel->rows() == cameras),
                "the inspector's «Глубина в панели «Стерео»» is the camera's own switch: off, the panel serves another camera; on, this one is back");
        call("scene_delete", {{"ids", QJsonArray{second.value("sensor").toInt()}}});
        pump(100);
        auto* menu = w.findChild<QMenu*>("screenshotMenu");
        QStringList kinds;
        if (menu)
            for (const QAction* a : menu->actions()) kinds << a->objectName();
        const QAction* shown = w.findChild<QAction*>("screenshotView");
        c.check(kinds == QStringList({"screenshotView", "screenshotCamera", "screenshotWindow"}) && shown && shown->shortcut() == QKeySequence("Ctrl+P"),
                "File ▸ Скриншот: the view as it stands (Ctrl+P), without the editor's marks, the whole window");
        const QString asIs = QDir::temp().filePath("kinetica-selftest-shot-view.png"), camera = QDir::temp().filePath("kinetica-selftest-shot-camera.png"),
                      whole = QDir::temp().filePath("kinetica-selftest-shot-window.png");
        const bool made = call("view_screenshot", {{"file", asIs}}).value("ok").toBool() && call("view_screenshot", {{"file", camera}, {"clean", true}, {"marks", false}}).value("ok").toBool() &&
                          call("view_screenshot", {{"file", whole}, {"window", true}}).value("ok").toBool();
        c.check(made && !QImage(asIs).isNull() && !QImage(camera).isNull() && !QImage(whole).isNull(), "the three kinds of screenshot each write a picture");
        QFile::remove(asIs), QFile::remove(camera), QFile::remove(whole);
        auto* plate = w.findChild<QAction*>("agentPlate");
        const bool before = QSettings().value("ui/agentPlate", true).toBool();
        if (plate) plate->setChecked(!before);
        const bool turned = plate && QSettings().value("ui/agentPlate", true).toBool() == !before;
        if (plate) plate->setChecked(before);
        c.check(plate && plate->isCheckable() && turned && QSettings().value("ui/agentPlate", true).toBool() == before, "«Настройки» has the agent plate's switch: it is remembered, and turned back");
    }
    w.findChild<QDockWidget*>("stereoDock")->hide(); // the panels that follow start from a closed one
    pump(50);
    QFile::remove(base + "_left.png"), QFile::remove(base + "_right.png"), QFile::remove(base + "_depth.f32");
    // The lens is a camera's K, not a field of view about the centre: DEPZ Minima's rectified eye (640 x 360, fx 705.2459 px - 48.81 degrees -,
    // the principal point off the centre at 322.95, 182.03) looks at a floor and a wall turned 40 degrees, and the true depth of every pixel is the
    // one its ray through K meets: u = fx X / Z + cx, the top left pixel's centre 0, 0. A principal point 0.1 px off moves the wall's depth 0.4 mm.
    b.newScene();
    pump(50);
    box("floor", 3, -0.1, 0, 8, 0.2, 8, "stone", 10);
    const double turn = 40 * M_PI / 180;
    call("scene_put", {{"block", QString("entity \"wall\"\n  object id 0 visible 1 locked 0\n  shape box size 0.1 4 6 position 3 2 0 rotation 0 40 0 color 0.8 0.8 0.8\n"
                                          "  texture kind speckle repeats 8 file \"\"\nend\n")}});
    const double fx = 705.2459, cx = 322.95, cy = 182.03, B = 0.060676, height = 0.5;
    const int lens = call("assembly_camera", {{"position", QJsonArray{0.0, height, 0.0}}, {"look_at", QJsonArray{4.0, height, 0.0}}, {"housed", false}, {"width", 640}, {"height", 360},
                                              {"fov", 2 * std::atan(320 / fx) * 180 / M_PI}, {"baseline", B}}).value("sensor").toInt();
    const QString text = call("scene_get", {{"id", lens}}).value("text").toString();
    call("scene_put", {{"block", QString(text).replace("projector 1", "projector 0 cx 322.95 cy 182.03")}});
    call("sim_step", {{"frames", 1}, {"state", false}});
    const QString pin = QDir::temp().filePath("kinetica-selftest-pinhole");
    const QJsonObject shot = call("sensor_frame", {{"sensor", lens}, {"truth", true}, {"file", pin}});
    c.check(std::fabs(shot.value("fx").toDouble() - fx) < 1e-3 && std::fabs(shot.value("cx").toDouble() - cx) < 1e-4 && std::fabs(shot.value("cy").toDouble() - cy) < 1e-4 &&
                QFileInfo(shot.value("camera").toString()).size() > 0 && QString(text).contains("projector 1") && !QString(text).contains(" cx "),
            "sensor_frame answers the camera's K - fx from the field of view, cx and cy as the scene has them - and writes it to _camera.json");
    const auto floats = [](const QString& file) {
        QFile f(file);
        const QByteArray bytes = f.open(QIODevice::ReadOnly) ? f.readAll() : QByteArray();
        return std::vector<float>(reinterpret_cast<const float*>(bytes.constData()), reinterpret_cast<const float*>(bytes.constData()) + bytes.size() / int(sizeof(float)));
    };
    const std::vector<float> Z = floats(shot.value("depth").toString()), D = floats(shot.value("disparity").toString());
    const QImage seen = QImage(shot.value("seen").toString()).convertToFormat(QImage::Format_Grayscale8);
    const double nx = std::cos(turn), nz = -std::sin(turn), wall = nx * (3 - 0.05 * nx) + nz * (0 - 0.05 * nz); // the wall's front: n . X = wall
    double worst = 0, sum = 0, worstD = 0;
    long counted = 0, seenCount = 0, edge = 0;
    if (Z.size() == size_t(640 * 360) && D.size() == Z.size() && seen.width() == 640)
        for (int v = 0; v < 360; ++v)
            for (int u = 0; u < 640; ++u) {
                const double dy = -(v - cy) / fx, dz = (u - cx) / fx, ox = 0, oy = height, oz = -B / 2; // the ray of the left eye's pixel, its forward part 1
                const double tWall = (wall - nx * ox - nz * oz) / (nx + nz * dz), tFloor = dy < 0 ? -oy / dy : 1e9;
                if (std::fabs(tWall - tFloor) < 0.05) continue; // where the two meet a pixel may be either
                const double expected = std::min(tWall, tFloor), z = Z[size_t(v) * 640 + size_t(u)];
                if (expected > 50) continue;
                worst = std::max(worst, std::fabs(z - expected)), sum += std::fabs(z - expected), ++counted;
                worstD = std::max(worstD, std::fabs(D[size_t(v) * 640 + size_t(u)] - fx * B / z));
                seenCount += seen.constScanLine(v)[u] != 0, edge += u < 8 && seen.constScanLine(v)[u] == 0;
            }
    std::printf("  the pinhole K: %ld pixels, depth against the ray through K worst %.3f mm, mean %.4f mm; disparity file against fx B / Z worst %.2g px; "
                "seen by both %ld, the left edge unseen %ld\n", counted, worst * 1000, counted ? sum / double(counted) * 1000 : 0.0, worstD, seenCount, edge);
    c.check(counted > 200000 && worst < 3e-4, "every pixel's true depth is where its ray through K (fx, cx, cy off the centre) meets the wall or the floor, within 0.3 mm");
    c.check(worstD < 1e-3 && seenCount > 0.9 * double(counted) && edge > 1000, "the disparity is fx B / Z; the left eye's leftmost columns, beyond the right eye's frame, are not seen by both");
    // A pixel as its area: drawn 3 x 3 finer and gathered, the edges are the mean of what the pixel covers, and the truth stays the pixels' centres
    // (within the ray check's 0.3 mm: the finer depth buffer rounds a little otherwise).
    const QJsonObject fine = call("sensor_frame", {{"sensor", lens}, {"truth", true}, {"file", pin + "-fine"}, {"samples", 3}});
    const std::vector<float> Zfine = floats(fine.value("depth").toString());
    const QImage sharp = QImage(shot.value("left").toString()).convertToFormat(QImage::Format_Grayscale8), soft = QImage(fine.value("left").toString()).convertToFormat(QImage::Format_Grayscale8);
    double depthGap = Zfine.size() == Z.size() ? 0 : 1, between = 0;
    for (size_t i = 0; i < Z.size() && i < Zfine.size(); ++i) depthGap = std::max(depthGap, double(std::fabs(Zfine[i] - Z[i])));
    long levels = 0; // grey levels a pixel takes in the fine picture and in neither neighbour's of the sharp one: the mean of a mixed pixel
    for (int v = 1; v < 359 && !soft.isNull() && !sharp.isNull(); ++v)
        for (int u = 1; u < 639; ++u) between += std::abs(int(soft.constScanLine(v)[u]) - int(sharp.constScanLine(v)[u])), ++levels;
    std::printf("  3 x 3 samples a pixel: the truth moved at most %.3g mm, the picture %.2f grey levels a pixel on average\n", depthGap * 1000, levels ? between / double(levels) : 0.0);
    c.check(fine.value("ok").toBool() && fine.value("samples").toInt() == 3 && soft.size() == sharp.size() && depthGap < 3e-4 && between > 0.2,
            "samples 3: the picture is the pixels' areas gathered, the size and the true depth at the pixels' centres the same as one sample's");
    // The ROS bridge reads packed RGB and axial depth from this very exposure.
    const auto raw = call("sensor_frame", {{"sensor", lens}, {"truth", true}, {"raw", true}, {"file", pin + "-raw"}});
    const auto sameEye = [&](const QString& key) {
        QFile file(raw.value(key).toString());
        const QImage rgb = QImage(shot.value(key).toString()).convertToFormat(QImage::Format_RGB888);
        return !rgb.isNull() && file.open(QIODevice::ReadOnly) &&
               file.readAll() == QByteArray::fromRawData(reinterpret_cast<const char*>(rgb.constBits()), 640 * 360 * 3);
    };
    c.check(raw.value("time").toDouble(-1) > 0 && raw.value("time") == shot.value("time") && sameEye("left") && sameEye("right") &&
                !raw.contains("seen") && !raw.contains("disparity") && floats(raw.value("depth").toString()) == Z,
            "raw stereo gives the PNG pixels in RGB order and the same left Z and simulation time");
    const QJsonObject profile{{"width", 321}, {"height", 181}, {"baseline_m", 0.08}, {"focal_px", 350.0}};
    const auto packed = call("sensor_frame", {{"sensor", lens}, {"stereo", profile}, {"raw", true}, {"file", pin + "-raw"}});
    c.check(QFileInfo(packed.value("left").toString()).size() == 321 * 181 * 3 && packed.value("cx").toDouble() == 160 &&
                std::fabs(packed.value("fx").toDouble() - 350) < 1e-3 && std::fabs(packed.value("baseline_m").toDouble() - 0.08) < 1e-6 &&
                call("scene_get", {{"id", lens}}).value("text").toString().contains("cx 322.95"),
            "a one-shot stereo profile keeps the scene lens intact and unpads odd-width rows");
    // A helper in front of the wall must leave exactly the original pair and depth, not a hole.
    {
        call("sim_stop", {});
        const int id = call("scene_put", {{"block", "entity \"marker\"\n  object id 0\n"
            "  shape box size 0.25 0.25 0.25 position 1 0.5 0 color 0 1 0 opacity 0.42\nend\n"}})["id"].toInt();
        call("selection_set", {{"ids", QJsonArray{id}}});
        auto* ghost = b.inspectorPanel()->findChild<QCheckBox*>("cameraGhost");
        if (ghost) ghost->click();
        const Entity* marker = findEntity(b.graph(), id);
        c.check(ghost && marker && marker->cameraGhost && marker->visible && marker->opacity == Real(0.42),
                "the inspector hides the marker from cameras without editing its visibility or opacity");
        const auto capture = [&] {
            call("sim_step", {{"frames", 1}, {"state", false}});
            return call("sensor_frame", {{"sensor", lens}, {"truth", true}, {"raw", true}, {"file", pin + "-raw"}});
        };
        const auto hidden = capture();
        c.check(hidden["ok"].toBool() && sameEye("left") && sameEye("right") && floats(hidden["depth"].toString()) == Z,
                "a ghost leaves both eyes and the depth of the background unchanged");
        const auto toggle = call("scene_set", {{"id", id}, {"line", "shape"}, {"key", "camera_ghost"}, {"values", QJsonArray{0}}});
        const auto visible = capture();
        c.check(toggle["ok"].toBool() && visible["ok"].toBool() && visible["time"].toDouble() > hidden["time"].toDouble() &&
                !sameEye("left") && !sameEye("right"), "turning the ghost off restores both silhouettes during Play");
        call("sim_stop", {});
        call("scene_set", {{"id", id}, {"line", "shape"}, {"key", "opacity"}, {"values", QJsonArray{1}}});
        call("scene_set", {{"id", id}, {"line", "shape"}, {"key", "camera_ghost"}, {"values", QJsonArray{0}}});
        const auto solid = capture();
        const auto front = floats(solid["depth"].toString());
        c.check(front.size() == 640 * 360 && front[180 * 640 + 320] < 1, "an opaque control box writes near depth");
        call("scene_set", {{"id", id}, {"line", "shape"}, {"key", "camera_ghost"}, {"values", QJsonArray{1}}});
        const auto background = capture();
        c.check(background["ok"].toBool() && floats(background["depth"].toString()) == Z && sameEye("left") && sameEye("right"),
                "an opaque ghost also reveals the original background in both cameras and truth");
    }
    for (const char* end : {"_left.rgb", "_right.rgb", "_depth.f32", "_camera.json"}) QFile::remove(pin + "-raw" + end);
    for (const QString& prefix : {pin, pin + "-fine"})
        for (const char* end : {"_left.png", "_right.png", "_depth.f32", "_disparity.f32", "_seen.png", "_camera.json"}) QFile::remove(prefix + end);
    // A long inspector is one viewport. Exercise a real scene and actual typed outputs.
    call("sim_stop",{});
    {
        QTemporaryDir tmp;
        QFile file(tmp.filePath("outputs.kscene"));
        if (!file.open(QIODevice::WriteOnly)) return c.failures+1;
        file.write("world gravity 0 -9.81 0 size 40 3 40\n");
        for (int i = 0; i < 100; ++i)
            file.write(QString("sensor \"Stereo %1\"\n  object id %1 visible 1 locked 0\n"
                               "  pose position 0 1 0 rotation -90 0 0 color 0.2 0.8 0.7\n"
                               "  stereo width 320 height 192 fov 75 baseline 0.1 projector 0 noise 0 seed 0\nend\n")
                       .arg(1000+i).toUtf8());
        file.close();
        QString why;
        c.check(b.openFile(file.fileName(),why), "open 100 stereo cameras for the signal inspector");
        QJsonArray nodes;
        for (int i = 1; i <= 200; ++i)
            nodes.append(QJsonObject{{"id",i},{"name",QString("Source %1").arg(i)},{"type","generator"},
                                     {"x",0},{"y",i*160},{"generator",QJsonObject{{"signal","value"},{"wave","sine"}}}});
        nodes.append(QJsonObject{{"id",201},{"name","Stereo"},{"type","stereo"},{"object",1002},
                                 {"x",500},{"y",0},{"depth_preview",true}});
        const auto graph = call("graph_compile",{{"apply",true},{"document",QJsonObject{{"nodes",nodes},{"wires",QJsonArray{}}}}});
        const auto open = call("ui_show_signals",{{"mode","all"}});
        auto* list = w.findChild<QListWidget*>("signalList");
        pump(150);
        c.check(graph["ok"].toBool() && list && list->isVisible() && list->count()==300 && open["count"].toInt()==300,
                "100 stereo cameras and 200 graph signals share a scrolling list");
        if (list && list->count() == 300) {
            auto* bar = list->verticalScrollBar();
            bar->setValue(bar->maximum());
            pump(250);
            c.check(bar->maximum()>0 && bar->value()==bar->maximum() &&
                    list->visualItemRect(list->item(299)).intersects(list->viewport()->rect()) &&
                    list->item(299)->toolTip().contains("node/200/value"),
                    "live updates preserve scrolling to the last output");
            auto* canvas = w.findChild<QGraphicsView*>("graphCanvas");
            auto* back = w.findChild<QPushButton*>("signalBack");
            auto* tabs = w.findChild<QTabWidget*>("inspectorTabs");
            if (canvas && tabs && back) {
                auto* plots = w.findChild<QDockWidget*>("resultsDock");
                const auto glyph = tabs->tabIcon(tabs->currentIndex()).pixmap(16,16).toImage();
                c.check(plots && !glyph.isNull() && glyph != plots->windowIcon().pixmap(16,16).toImage(),
                        "Signals and Plots are visually distinct at tab size");
                auto mouse = [&](QEvent::Type type, QPoint position, Qt::MouseButton button) {
                    auto* area = canvas->viewport();
                    const auto at = canvas->mapFromScene(position);
                    QMouseEvent event(type, at, area->mapToGlobal(at), button, button, Qt::NoModifier);
                    QApplication::sendEvent(area, &event);
                };
                tabs->setCurrentIndex(0);
                call("graph_edit",{{"action","frame"},{"id",201}});
                mouse(QEvent::MouseButtonDblClick,{650,150},Qt::LeftButton);
                c.check(list->isVisible() && back->isVisible() && list->count()==1 &&
                        list->item(0)->data(Qt::UserRole)=="camera/1002",
                        "double-click stereo image opens its bound camera in Signals");
                back->click();
                pump(100);
                c.check(list->count()==300 && bar->maximum()>0 && bar->value()==bar->maximum(),
                        "back restores the long list at the previous scroll position");
                call("graph_edit",{{"action","frame"},{"id",1}});
                mouse(QEvent::MouseButtonDblClick,{255,207},Qt::LeftButton);
                c.check(list->count()==1 && list->item(0)->data(Qt::UserRole)=="node/1/value",
                        "double-click port focuses its exact signal, excluding similar IDs");
                mouse(QEvent::MouseButtonPress,{30,175},Qt::RightButton);
                auto* menu = canvas->findChild<QMenu*>("graphOutputMenu");
                if (menu && !menu->actions().isEmpty()) menu->actions().first()->trigger();
                if (menu) menu->close();
                c.check(menu && call("ui_show_signals",{})["key"]=="node/1" && list->count()==1 &&
                        call("graph_compile",{})["revision"]==graph["revision"],
                        "node menu opens its outputs without changing graph revision");
                back->click();
            } else c.check(false,"signal navigation widgets exist");
            const auto clickCard = [&](int x) {
                auto* area = list->viewport();
                const QPoint at(x,list->visualItemRect(list->item(list->count()-1)).top()+13);
                for (auto type : {QEvent::MouseButtonPress,QEvent::MouseButtonRelease}) {
                    QMouseEvent event(type,at,area->mapToGlobal(at),Qt::LeftButton,
                                      type == QEvent::MouseButtonPress ? Qt::LeftButton : Qt::NoButton,Qt::NoModifier);
                    QApplication::sendEvent(area,&event);
                }
            };
            bar->setValue(bar->maximum());
            clickCard(26);
            c.check(call("ui_show_signals",{})["key"]=="node/200/value" && list->count()==1,
                    "click a card to expand it without changing favourites");
            clickCard(list->viewport()->width()-16);
            call("ui_show_signals",{{"key",""}});
            call("ui_show_signals",{{"key","camera/1099"},{"on",true}});
            const auto favorites = call("ui_show_signals",{{"mode","favorites"}});
            c.check(favorites["count"].toInt()==2 && call("ui_show_signals",{{"text","Source"}})["count"].toInt()==1 &&
                    call("ui_show_signals",{{"mode","cameras"},{"text",""},{"index",99}})["count"].toInt()==100,
                    "filter, star and scroll both kinds without replacing the graph");
            c.check(!call("ui_show_signals",{{"key","node/201/value"},{"on",true}})["ok"].toBool() &&
                    !call("ui_show_signals",{{"index",100}})["ok"].toBool(), "reject unknown signals and missing rows");
        }
        if (auto* tabs = w.findChild<QTabWidget*>("inspectorTabs")) tabs->setCurrentIndex(0);
        b.newScene();
    }
    return c.failures;
}
