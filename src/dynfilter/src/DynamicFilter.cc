#include "DynamicFilter.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <map>
#include <stdexcept>

#include <opencv2/calib3d/calib3d.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc/imgproc.hpp>
#include <opencv2/video/tracking.hpp>

namespace ORB_SLAM3
{

namespace
{
std::string env(const char* name, const std::string& fallback)
{
    const char* v = std::getenv(name);
    return v ? v : fallback;
}

int labelAt(const cv::Mat& mask, const cv::Point2f& p)
{
    const int x = std::min(std::max(cvRound(p.x), 0), mask.cols - 1);
    const int y = std::min(std::max(cvRound(p.y), 0), mask.rows - 1);
    return mask.at<uchar>(y, x);
}
} // namespace

DynamicFilter& DynamicFilter::Instance()
{
    static DynamicFilter instance;
    return instance;
}

void DynamicFilter::ConfigureFromEnv()
{
    const std::string m = env("DYN_MODE", "off");
    if (m == "off") mMode = OFF;
    else if (m == "semantic") mMode = SEMANTIC;
    else if (m == "geometry") mMode = GEOMETRY;
    else if (m == "semantic_geometry") mMode = SEMANTIC_GEOMETRY;
    else throw std::runtime_error("unknown DYN_MODE: " + m);

    mMaskDir = env("DYN_MASK_DIR", "");
    if (UsesMask() && mMaskDir.empty())
        throw std::runtime_error("DYN_MASK_DIR is required when DYN_MODE=" + m);

    mDilate = std::stoi(env("DYN_DILATE", "0"));
    mGeo = GeoParams();
    mGeo.gap = std::stoi(env("DYN_GAP", "3"));
    mGeo.epiTh = std::stod(env("DYN_EPI_TH", "1.0"));
    mGeo.instRatio = std::stod(env("DYN_INST_RATIO", "0.4"));
    if (mDilate < 0) throw std::runtime_error("DYN_DILATE must be >= 0");
    if (mGeo.gap < 1) throw std::runtime_error("DYN_GAP must be >= 1");
    if (!(mGeo.epiTh > 0)) throw std::runtime_error("DYN_EPI_TH must be > 0");
    if (!(mGeo.instRatio >= 0 && mGeo.instRatio <= 1))
        throw std::runtime_error("DYN_INST_RATIO must be in [0,1]");
    mDumpDir = env("DYN_DUMP_DIR", "");
    mDumpList.clear();
    const std::string list = env("DYN_DUMP_LIST", "");
    if (!list.empty())
    {
        std::ifstream in(list);
        if (!in)
            throw std::runtime_error("cannot read DYN_DUMP_LIST: " + list);
        for (std::string line; std::getline(in, line);)
            if (!line.empty())
                mDumpList.insert(line);
    }
    mHistory.clear();
    mStats = DynamicFilterStats();
}

void DynamicFilter::SetFrame(const std::string& rgbFile, const cv::Size& imageSize)
{
    mStats = DynamicFilterStats();
    const std::string::size_type slash = rgbFile.find_last_of('/');
    const std::string name = slash == std::string::npos ? rgbFile : rgbFile.substr(slash + 1);
    mFrameName = name;
    if (!UsesMask())
        return;

    const std::string path = mMaskDir + "/" + name;

    mMask = cv::imread(path, cv::IMREAD_UNCHANGED);
    if (mMask.empty())
        throw std::runtime_error("missing mask: " + path);
    if (mMask.type() != CV_8UC1)
        throw std::runtime_error("mask must be 8-bit single channel: " + path);
    if (mMask.size() != imageSize)
        throw std::runtime_error("mask size differs from image: " + path);

    if (mDilate > 0)
    {
        const cv::Mat kernel = cv::getStructuringElement(
            cv::MORPH_ELLIPSE, cv::Size(2 * mDilate + 1, 2 * mDilate + 1));
        cv::dilate(mMask, mMask, kernel);
    }
}

void DynamicFilter::Apply(std::vector<cv::KeyPoint>& keys, cv::Mat& descriptors,
                          const cv::Mat& gray, const cv::Mat& K, const cv::Mat& distCoef)
{
    mStats = DynamicFilterStats();
    mStats.total = static_cast<int>(keys.size());
    if (mMode == OFF)
        return;
    mTracked.clear();
    mEpi.clear();
    mRef.clear();
    if (mMode == SEMANTIC)
    {
        if (Dumping())
        {
            std::vector<int> label(keys.size(), 0);
            std::vector<char> remove(keys.size(), 0);
            for (size_t i = 0; i < keys.size(); ++i)
                remove[i] = (label[i] = labelAt(mMask, keys[i].pt)) != 0;
            Dump(keys, label, remove);
        }
        if (!keys.empty())
            mStats.removed = RemoveMasked(keys, descriptors, mMask);
        return;
    }

    if (gray.empty() || gray.type() != CV_8UC1 || K.empty())
        throw std::runtime_error("geometry modes need the gray image and camera matrix");

    std::vector<int> label(keys.size(), 0);
    if (UsesMask())
        for (size_t i = 0; i < keys.size(); ++i)
            label[i] = labelAt(mMask, keys[i].pt);

    std::vector<char> remove(keys.size(), 0);
    if (!keys.empty() && !mHistory.empty())
        remove = GeometricFlags(keys, label, gray, K, distCoef);
    else
        for (size_t i = 0; i < keys.size(); ++i)
            remove[i] = label[i] > 0;   // no reference frame yet: fall back to semantic

    mHistory.push_back(gray.clone());
    while (static_cast<int>(mHistory.size()) > mGeo.gap)
        mHistory.pop_front();

    if (Dumping())
        Dump(keys, label, remove);

    if (!keys.empty())
        mStats.removed = RemoveFlagged(keys, descriptors, remove);
}

std::vector<char> DynamicFilter::GeometricFlags(const std::vector<cv::KeyPoint>& keys,
                                                const std::vector<int>& label,
                                                const cv::Mat& gray, const cv::Mat& K,
                                                const cv::Mat& distCoef)
{
    const cv::Mat& refImage = mHistory.front();
    std::vector<cv::Point2f> cur, ref, back;
    cv::KeyPoint::convert(keys, cur);

    std::vector<uchar> forward, backward;
    std::vector<float> err;
    cv::calcOpticalFlowPyrLK(gray, refImage, cur, ref, forward, err, cv::Size(21, 21), 3);
    cv::calcOpticalFlowPyrLK(refImage, gray, ref, back, backward, err, cv::Size(21, 21), 3);

    std::vector<char> tracked(cur.size(), 0);
    for (size_t i = 0; i < cur.size(); ++i)
        tracked[i] = forward[i] && backward[i] && cv::norm(back[i] - cur[i]) <= mGeo.fbTh
                     && ref[i].x >= 0 && ref[i].y >= 0
                     && ref[i].x <= gray.cols - 1 && ref[i].y <= gray.rows - 1;

    const bool dumping = Dumping();
    if (dumping)
    {
        mTracked = tracked;
        mRef = ref;
    }

    if (!distCoef.empty() && cv::countNonZero(distCoef) > 0)
    {
        std::vector<cv::Point2f> curU, refU;
        cv::undistortPoints(cur, curU, K, distCoef, cv::noArray(), K);
        cv::undistortPoints(ref, refU, K, distCoef, cv::noArray(), K);
        cur.swap(curU);
        ref.swap(refU);
    }
    return Decide(cur, ref, tracked, label, mMode, mGeo, mStats, dumping ? &mEpi : nullptr);
}

std::vector<char> DynamicFilter::Decide(const std::vector<cv::Point2f>& cur,
                                        const std::vector<cv::Point2f>& ref,
                                        const std::vector<char>& tracked,
                                        const std::vector<int>& label, Mode mode,
                                        const GeoParams& params, DynamicFilterStats& stats,
                                        std::vector<float>* epi)
{
    CV_Assert(cur.size() == ref.size() && cur.size() == tracked.size() && cur.size() == label.size());
    const size_t n = cur.size();
    std::vector<char> remove(n, 0);
    const bool semGeo = mode == SEMANTIC_GEOMETRY;
    if (epi)
        epi->assign(n, -1.f);

    // Fundamental matrix: semantic_geometry uses unmasked points only; geometry uses all
    // points and relies on RANSAC to reject the moving ones
    std::vector<cv::Point2f> a, b;
    for (size_t i = 0; i < n; ++i)
        if (tracked[i] && (!semGeo || label[i] == 0))
        {
            a.push_back(ref[i]);
            b.push_back(cur[i]);
        }

    cv::Mat F;
    if (static_cast<int>(a.size()) >= params.minPairs)
    {
        std::vector<uchar> inliers;
        F = cv::findFundamentalMat(a, b, cv::FM_RANSAC, params.epiTh, 0.99, inliers);
        if (F.rows != 3 || F.cols != 3 || cv::countNonZero(inliers) < params.minPairs / 2)
            F.release();
    }
    if (F.empty())
    {
        if (semGeo)
            for (size_t i = 0; i < n; ++i)
                remove[i] = label[i] > 0;   // estimation failed: fall back to semantic
        return remove;
    }
    F.convertTo(F, CV_64F);
    stats.geoOk = 1;

    const auto distance = [&F](const cv::Point2f& r, const cv::Point2f& c) {
        const double* f = F.ptr<double>(0);
        const double la = f[0] * r.x + f[1] * r.y + f[2];
        const double lb = f[3] * r.x + f[4] * r.y + f[5];
        const double lc = f[6] * r.x + f[7] * r.y + f[8];
        const double norm = std::sqrt(la * la + lb * lb);
        return norm > 1e-12 ? std::abs(la * c.x + lb * c.y + lc) / norm : 0.0;
    };

    std::vector<char> moving(n, 0);
    std::map<int, std::pair<int, int>> instances;   // instance id -> (testable, moving)
    for (size_t i = 0; i < n; ++i)
    {
        if (semGeo && label[i] == 0)
            continue;
        if (!tracked[i])
            continue;
        ++stats.checked;
        const double d = distance(ref[i], cur[i]);
        moving[i] = d > params.epiTh;
        if (epi)
            (*epi)[i] = static_cast<float>(d);
        if (semGeo)
        {
            ++instances[label[i]].first;
            instances[label[i]].second += moving[i];
        }
    }

    for (size_t i = 0; i < n; ++i)
    {
        if (!semGeo)
        {
            remove[i] = moving[i];
            continue;
        }
        if (label[i] == 0)
            continue;
        const auto it = instances.find(label[i]);
        const bool instanceStatic = it != instances.end()
            && it->second.first >= params.minTracked
            && it->second.second <= params.instRatio * it->second.first;
        remove[i] = !(instanceStatic && tracked[i] && !moving[i]);
        stats.restored += !remove[i];
    }
    return remove;
}

bool DynamicFilter::Dumping() const
{
    return !mDumpDir.empty() && (mDumpList.empty() || mDumpList.count(mFrameName));
}

void DynamicFilter::Dump(const std::vector<cv::KeyPoint>& keys, const std::vector<int>& label,
                         const std::vector<char>& remove) const
{
    const std::string path = mDumpDir + "/" + mFrameName.substr(0, mFrameName.find_last_of('.')) + ".csv";
    std::ofstream out(path);
    out << "x,y,octave,label,removed,tracked,epi_dist,ref_x,ref_y,geo_ok\n";
    for (size_t i = 0; i < keys.size(); ++i)
    {
        const bool t = i < mTracked.size() && mTracked[i];
        out << keys[i].pt.x << ',' << keys[i].pt.y << ',' << keys[i].octave << ',' << label[i] << ','
            << int(remove[i]) << ',' << int(t) << ',' << (i < mEpi.size() ? mEpi[i] : -1.f) << ','
            << (t ? mRef[i].x : -1.f) << ',' << (t ? mRef[i].y : -1.f) << ',' << mStats.geoOk << '\n';
    }
    if (!out)
        throw std::runtime_error("cannot write feature dump: " + path);
}

int DynamicFilter::RemoveFlagged(std::vector<cv::KeyPoint>& keys, cv::Mat& descriptors,
                                 const std::vector<char>& remove)
{
    CV_Assert(static_cast<int>(keys.size()) == descriptors.rows && keys.size() == remove.size());
    std::vector<cv::KeyPoint> kept;
    kept.reserve(keys.size());
    cv::Mat keptDesc(descriptors.rows, descriptors.cols, descriptors.type());

    for (size_t i = 0; i < keys.size(); ++i)
    {
        if (remove[i])
            continue;
        descriptors.row(static_cast<int>(i)).copyTo(keptDesc.row(static_cast<int>(kept.size())));
        kept.push_back(keys[i]);
    }

    const int removed = static_cast<int>(keys.size() - kept.size());
    descriptors = keptDesc.rowRange(0, static_cast<int>(kept.size())).clone();
    keys.swap(kept);
    return removed;
}

int DynamicFilter::RemoveMasked(std::vector<cv::KeyPoint>& keys, cv::Mat& descriptors,
                                const cv::Mat& mask)
{
    std::vector<char> remove(keys.size(), 0);
    for (size_t i = 0; i < keys.size(); ++i)
        remove[i] = labelAt(mask, keys[i].pt) != 0;
    return RemoveFlagged(keys, descriptors, remove);
}

} // namespace ORB_SLAM3
