// The stereo matcher on OpenCV (calib3d and contrib's ximgproc): semi-global block matching in its 3-way mode - the accuracy of the
// full semi-global matcher at a third of its time - and the weighted-least-squares filter that fills the holes from the picture's own
// edges. The only file of the repository that includes OpenCV; built when CMake finds it (KE_OPENCV).
#include "devices/StereoMatcher.h"

#include <opencv2/calib3d.hpp>
#include <opencv2/core.hpp>
#include <opencv2/ximgproc.hpp>

#include <algorithm>

namespace ke {

namespace {

class OpencvSgbmWls final : public StereoMatcher {
public:
    explicit OpencvSgbmWls(const StereoSettings& s) : fill_(s.fillHoles) {
        const int disparities = std::max(16, (s.maxDisparity + 15) / 16 * 16); // OpenCV takes a multiple of 16
        const int block = std::max(3, s.window | 1);
        left_ = cv::StereoSGBM::create(0, disparities, block, 8 * block * block, 32 * block * block, 1, 63, 10, 100, 1, cv::StereoSGBM::MODE_SGBM_3WAY);
        right_ = cv::ximgproc::createRightMatcher(left_);
        wls_ = cv::ximgproc::createDisparityWLSFilter(left_);
        wls_->setLambda(8000.0);
        wls_->setSigmaColor(1.5);
    }
    std::string name() const override { return std::string("OpenCV StereoSGBM 3-way + WLS ") + CV_VERSION; }

    bool compute(const GrayImage& l, const GrayImage& r, DisparityMap& out, std::string& error) override {
        if (l.width <= 0 || l.height <= 0 || l.width != r.width || l.height != r.height || l.pixels.size() != size_t(l.width) * size_t(l.height) ||
            r.pixels.size() != l.pixels.size()) {
            error = "the pictures of the pair are empty or differ in size";
            return false;
        }
        const cv::Mat L(l.height, l.width, CV_8U, const_cast<uint8_t*>(l.pixels.data())), R(r.height, r.width, CV_8U, const_cast<uint8_t*>(r.pixels.data()));
        cv::Mat disparity16;
        try {
            left_->compute(L, R, disparity16);
            if (fill_) {
                cv::Mat right16, filtered;
                right_->compute(R, L, right16);
                wls_->filter(disparity16, L, filtered, right16);
                disparity16 = filtered;
            }
        } catch (const cv::Exception& e) {
            error = e.what();
            return false;
        }
        out.width = l.width, out.height = l.height;
        out.disparity.assign(size_t(l.width) * size_t(l.height), DisparityMap::kNone);
        for (int y = 0; y < l.height; ++y)
            for (int x = 0; x < l.width; ++x) {
                const short v = disparity16.at<short>(y, x); // fixed point, 4 fractional bits
                if (v > 0) out.disparity[size_t(y) * size_t(l.width) + size_t(x)] = Real(v) / 16;
            }
        return true;
    }

private:
    bool fill_;
    cv::Ptr<cv::StereoSGBM> left_;
    cv::Ptr<cv::StereoMatcher> right_;
    cv::Ptr<cv::ximgproc::DisparityWLSFilter> wls_;
};

} // namespace

std::unique_ptr<StereoMatcher> makeOpencvSgbmWls(const StereoSettings& settings) { return std::make_unique<OpencvSgbmWls>(settings); }

} // namespace ke
