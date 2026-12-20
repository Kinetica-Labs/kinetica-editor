// The traced frame (TracedFrame.h): the view's frame and eye taken for the ray tracer, the pictures its surfaces name read as the view reads them, and the PNG written.
#include "TracedFrame.h"
#include "OrbitCamera.h"
#include "Viewport.h"

#include <QElapsedTimer>
#include <QImage>
#include <QImageReader>

#include <algorithm>

namespace {

// A picture a surface names, read as the view reads it (at most 2048 px a side) into the core's own plain pixels.
std::shared_ptr<const ke::Picture> readPicture(const std::string& file) {
    QImageReader reader(QString::fromStdString(file));
    reader.setAutoTransform(true);
    if (const QSize size = reader.size(); size.isValid() && (size.width() > 2048 || size.height() > 2048)) reader.setScaledSize(size.scaled(2048, 2048, Qt::KeepAspectRatio));
    const QImage image = reader.read().convertToFormat(QImage::Format_RGB888);
    if (image.isNull()) return nullptr;
    auto out = std::make_shared<ke::Picture>();
    out->width = image.width(), out->height = image.height();
    for (int y = 0; y < image.height(); ++y) out->rgb.insert(out->rgb.end(), image.constScanLine(y), image.constScanLine(y) + 3 * image.width());
    return out;
}

ke::Vector3 vec(const QVector3D& v) { return ke::Vector3(v.x(), v.y(), v.z()); }

} // namespace

TracedFrame tracedFrame(Viewport& view, int width, int samples) {
    TracedFrame out;
    out.frame = view.displayFrame();
    if (!out.frame) return out;
    const OrbitCamera& c = view.camera();
    out.eye.eye = vec(c.eye()), out.eye.forward = vec(c.forward()), out.eye.up = vec(c.up()), out.eye.verticalFovDeg = c.fovDeg();
    out.settings.width = width > 0 ? std::clamp(width, 16, 8192) : std::max(16, int(view.width() * view.devicePixelRatioF()));
    out.settings.height = std::max(9, int(double(out.settings.width) * double(view.height()) / double(std::max(1, view.width()))));
    out.settings.samples = std::clamp(samples, 1, 4096);
    return out;
}

bool traceToFile(const TracedFrame& job, const QString& file, double* seconds, QString* why) {
    QElapsedTimer clock;
    clock.start();
    const ke::LinearImage picture = ke::RayTracer(*job.frame, readPicture).render(job.eye, job.settings);
    const std::vector<uint8_t> bytes = ke::toSrgb8(picture);
    const QImage image(bytes.data(), picture.width, picture.height, picture.width * 3, QImage::Format_RGB888);
    if (seconds) *seconds = double(clock.elapsed()) / 1000.0;
    if (file.isEmpty() || !image.save(file)) return why ? (*why = "cannot save '" + file + "'", false) : false;
    return true;
}
