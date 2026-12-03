// Dynamic feature filtering for monocular ORB-SLAM3.
//   off                no filtering (C1)
//   semantic           remove every feature that falls inside a mask (C2)
//   geometry           ignore masks, remove features by epipolar distance only (C3)
//   semantic_geometry  re-check masked features with epipolar geometry and keep
//                      those consistent with a static scene (C4)
//
// Environment variables:
//   DYN_MODE        one of the above, default off
//   DYN_MASK_DIR    mask directory; file names equal the rgb image names
//                   (8-bit single channel, 0 = background, 1..N = instance id)
//   DYN_DILATE      mask dilation in pixels, default 0
//   DYN_GAP         compare with the frame this many steps back, default 3
//   DYN_EPI_TH      point-to-epipolar-line threshold in pixels, default 1.0
//   DYN_INST_RATIO  an instance is removed entirely if its share of moving
//                   points exceeds this value, default 0.4
//   DYN_DUMP_DIR    optional, for figures only: write the per-feature decision to
//                   <dir>/<image name>.csv. The directory must already exist.
//                   When unset nothing is written and filtering is unaffected
//   DYN_DUMP_LIST   optional text file with one image file name per line;
//                   only these frames are dumped
#ifndef DYNAMIC_FILTER_H
#define DYNAMIC_FILTER_H

#include <deque>
#include <set>
#include <string>
#include <vector>
#include <opencv2/core/core.hpp>

namespace ORB_SLAM3
{

struct DynamicFilterStats
{
    int total = 0;     // features before filtering
    int removed = 0;   // features removed
    int checked = 0;   // features that received a geometric test
    int restored = 0;  // masked features kept after the re-check
    int geoOk = 0;     // fundamental matrix estimated for this frame
};

struct GeoParams
{
    int gap = 3;
    double epiTh = 1.0;
    double instRatio = 0.4;
    double fbTh = 1.0;      // forward-backward optical flow error limit (px)
    int minPairs = 30;      // minimum correspondences for the fundamental matrix
    int minTracked = 5;     // instances with fewer testable points are removed
};

class DynamicFilter
{
public:
    enum Mode { OFF, SEMANTIC, GEOMETRY, SEMANTIC_GEOMETRY };

    static DynamicFilter& Instance();

    // Read the environment and clear the frame history. Throws std::runtime_error on bad values.
    void ConfigureFromEnv();
    Mode GetMode() const { return mMode; }
    bool UsesMask() const { return mMode == SEMANTIC || mMode == SEMANTIC_GEOMETRY; }
    bool UsesGeometry() const { return mMode == GEOMETRY || mMode == SEMANTIC_GEOMETRY; }

    // Call before each frame: load the mask matching the rgb file name. A missing or
    // wrongly sized mask throws, so a run can never silently finish unfiltered.
    void SetFrame(const std::string& rgbFile, const cv::Size& imageSize);

    // Remove dynamic keypoints and their descriptors (before undistortion).
    // The geometric modes need the gray image and the camera parameters.
    void Apply(std::vector<cv::KeyPoint>& keys, cv::Mat& descriptors,
               const cv::Mat& gray = cv::Mat(), const cv::Mat& K = cv::Mat(),
               const cv::Mat& distCoef = cv::Mat());

    DynamicFilterStats LastStats() const { return mStats; }

    // The two functions below are pure, which keeps them unit-testable.
    static int RemoveMasked(std::vector<cv::KeyPoint>& keys, cv::Mat& descriptors,
                            const cv::Mat& mask);

    // cur/ref: undistorted pixel positions in the current and reference frame; label: 0 background, >0 instance.
    // Returns a remove flag per point. If epi is given it receives each epipolar distance (px), -1 if untested.
    static std::vector<char> Decide(const std::vector<cv::Point2f>& cur,
                                    const std::vector<cv::Point2f>& ref,
                                    const std::vector<char>& tracked,
                                    const std::vector<int>& label, Mode mode,
                                    const GeoParams& params, DynamicFilterStats& stats,
                                    std::vector<float>* epi = nullptr);

private:
    static int RemoveFlagged(std::vector<cv::KeyPoint>& keys, cv::Mat& descriptors,
                             const std::vector<char>& remove);
    std::vector<char> GeometricFlags(const std::vector<cv::KeyPoint>& keys,
                                     const std::vector<int>& label, const cv::Mat& gray,
                                     const cv::Mat& K, const cv::Mat& distCoef);
    bool Dumping() const;
    void Dump(const std::vector<cv::KeyPoint>& keys, const std::vector<int>& label,
              const std::vector<char>& remove) const;

    Mode mMode = OFF;
    std::string mMaskDir;
    int mDilate = 0;
    GeoParams mGeo;
    cv::Mat mMask;
    std::deque<cv::Mat> mHistory;
    DynamicFilterStats mStats;

    // used by the optional dump only
    std::string mDumpDir, mFrameName;
    std::set<std::string> mDumpList;
    std::vector<char> mTracked;
    std::vector<float> mEpi;
    std::vector<cv::Point2f> mRef;     // tracked position in the reference frame (raw pixels)
};

} // namespace ORB_SLAM3

#endif
