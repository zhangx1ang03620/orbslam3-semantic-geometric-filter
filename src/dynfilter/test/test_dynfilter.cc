// Unit tests for DynamicFilter (no SLAM system needed). Prints ALL_TESTS_PASSED on success.
#include <cstdio>
#include <cstdlib>
#include <iostream>
#include <stdexcept>

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc/imgproc.hpp>

#include "DynamicFilter.h"

using ORB_SLAM3::DynamicFilter;

#define CHECK(cond) do { if (!(cond)) { std::cerr << "FAILED line " << __LINE__ << ": " #cond "\n"; return 1; } } while (0)

static bool throws(const std::string& file, const cv::Size& size)
{
    try { DynamicFilter::Instance().SetFrame(file, size); }
    catch (const std::runtime_error&) { return true; }
    return false;
}

// Synthetic scene: camera translates along x and rotates slightly. Background and instance 1
// are static, instance 2 moves along y.
static int testGeometry()
{
    cv::RNG rng(7);
    const double fx = 500, cx = 320, cy = 240;
    const auto project = [&](cv::Point3d p) {
        return cv::Point2f(float(fx * p.x / p.z + cx), float(fx * p.y / p.z + cy));
    };
    const auto secondView = [](cv::Point3d p) {
        const double a = 0.02;
        return cv::Point3d(std::cos(a) * p.x + std::sin(a) * p.z - 0.15, p.y,
                           -std::sin(a) * p.x + std::cos(a) * p.z + 0.02);
    };
    std::vector<cv::Point2f> cur, ref;
    std::vector<char> tracked;
    std::vector<int> label;
    const auto add = [&](int count, int id, double dy) {
        for (int i = 0; i < count; ++i)
        {
            cv::Point3d p(rng.uniform(-1.5, 1.5), rng.uniform(-1.0, 1.0), rng.uniform(2.0, 6.0));
            ref.push_back(project(p));
            p.y += dy;
            cur.push_back(project(secondView(p)));
            tracked.push_back(1);
            label.push_back(id);
        }
    };
    add(200, 0, 0.0);
    add(40, 1, 0.0);
    add(40, 2, 0.12);

    ORB_SLAM3::GeoParams params;
    ORB_SLAM3::DynamicFilterStats st;
    std::vector<char> r = DynamicFilter::Decide(cur, ref, tracked, label,
                                                DynamicFilter::SEMANTIC_GEOMETRY, params, st);
    int removed[3] = {0, 0, 0};
    for (size_t i = 0; i < r.size(); ++i) removed[label[i]] += r[i];
    std::cout << "semantic_geometry removed bg/static/moving: " << removed[0] << " " << removed[1]
              << " " << removed[2] << " restored " << st.restored << std::endl;
    CHECK(st.geoOk == 1 && removed[0] == 0 && removed[1] == 0 && removed[2] == 40);
    CHECK(st.checked == 80 && st.restored == 40);

    st = ORB_SLAM3::DynamicFilterStats();
    r = DynamicFilter::Decide(cur, ref, tracked, label, DynamicFilter::GEOMETRY, params, st);
    removed[0] = removed[1] = removed[2] = 0;
    for (size_t i = 0; i < r.size(); ++i) removed[label[i]] += r[i];
    std::cout << "geometry removed bg/static/moving: " << removed[0] << " " << removed[1]
              << " " << removed[2] << std::endl;
    CHECK(removed[0] + removed[1] <= 5 && removed[2] >= 35);

    // too few background points: semantic_geometry falls back to semantic, geometry removes nothing
    std::vector<char> few(tracked.size(), 0);
    for (size_t i = 0; i < few.size(); ++i) few[i] = label[i] > 0 || i < 10;
    st = ORB_SLAM3::DynamicFilterStats();
    r = DynamicFilter::Decide(cur, ref, few, label, DynamicFilter::SEMANTIC_GEOMETRY, params, st);
    int n = 0;
    for (size_t i = 0; i < r.size(); ++i) { n += r[i]; CHECK(r[i] == (label[i] > 0)); }
    CHECK(st.geoOk == 0 && n == 80);

    // untracked points of an instance are removed, other static points are kept
    std::vector<char> partial = tracked;
    for (int i = 200; i < 210; ++i) partial[i] = 0;
    st = ORB_SLAM3::DynamicFilterStats();
    r = DynamicFilter::Decide(cur, ref, partial, label, DynamicFilter::SEMANTIC_GEOMETRY, params, st);
    CHECK(r[200] && !r[215] && st.restored == 30);
    return 0;
}

// End to end: static camera, static texture. First frame falls back to semantic, later masked points are kept
static int testApply()
{
    DynamicFilter& f = DynamicFilter::Instance();
    setenv("DYN_MODE", "semantic_geometry", 1);
    setenv("DYN_MASK_DIR", "/tmp", 1);
    setenv("DYN_DILATE", "0", 1);
    f.ConfigureFromEnv();
    cv::Mat gray(480, 640, CV_8U);
    cv::RNG rng(3);
    rng.fill(gray, cv::RNG::UNIFORM, 0, 255);
    cv::GaussianBlur(gray, gray, cv::Size(5, 5), 1.2);
    cv::Mat mask = cv::Mat::zeros(gray.size(), CV_8U);
    mask(cv::Rect(0, 0, 200, 480)).setTo(1);
    CHECK(cv::imwrite("/tmp/dynfilter_test.png", mask));
    std::vector<cv::KeyPoint> base;
    for (int y = 40; y < 440; y += 40)
        for (int x = 40; x < 600; x += 40) base.push_back(cv::KeyPoint(float(x), float(y), 7.f));
    const cv::Mat K = (cv::Mat_<float>(3, 3) << 500, 0, 320, 0, 500, 240, 0, 0, 1);
    int inside = 0;
    for (const auto& kp : base) inside += kp.pt.x < 200;
    for (int frame = 0; frame < 3; ++frame)
    {
        std::vector<cv::KeyPoint> k = base;
        cv::Mat d = cv::Mat::zeros(int(k.size()), 32, CV_8U);
        f.SetFrame("rgb/dynfilter_test.png", gray.size());
        f.Apply(k, d, gray, K, cv::Mat::zeros(4, 1, CV_32F));
        const auto st = f.LastStats();
        std::cout << "apply frame " << frame << " removed " << st.removed << " restored "
                  << st.restored << " geoOk " << st.geoOk << std::endl;
        if (frame == 0) CHECK(st.removed == inside && st.geoOk == 0);
        else CHECK(st.geoOk == 1 && st.removed == 0 && st.restored == inside);
        CHECK(int(k.size()) == d.rows);
    }
    return 0;
}

int main()
{
    // 4 keypoints; descriptor row i is filled with i to check points and descriptors stay aligned
    std::vector<cv::KeyPoint> keys = {
        cv::KeyPoint(2.f, 2.f, 1.f), cv::KeyPoint(12.f, 2.f, 1.f),
        cv::KeyPoint(15.4f, 8.f, 1.f), cv::KeyPoint(19.9f, 9.9f, 1.f)};
    cv::Mat desc(4, 32, CV_8U);
    for (int i = 0; i < 4; ++i) desc.row(i).setTo(i);
    cv::Mat mask = cv::Mat::zeros(10, 20, CV_8U);
    mask(cv::Rect(10, 0, 6, 10)).setTo(3);          // covers x = 10..15

    std::vector<cv::KeyPoint> k = keys;
    cv::Mat d = desc.clone();
    CHECK(DynamicFilter::RemoveMasked(k, d, mask) == 2);
    CHECK(k.size() == 2 && d.rows == 2);
    CHECK(k[0].pt.x == 2.f && k[1].pt.x == 19.9f);   // 19.9 is clamped into the image
    CHECK(d.at<uchar>(0, 0) == 0 && d.at<uchar>(1, 31) == 3);

    // remove all, keep all
    k = keys; d = desc.clone();
    CHECK(DynamicFilter::RemoveMasked(k, d, cv::Mat(10, 20, CV_8U, cv::Scalar(1))) == 4);
    CHECK(k.empty() && d.rows == 0);
    k = keys; d = desc.clone();
    CHECK(DynamicFilter::RemoveMasked(k, d, cv::Mat::zeros(10, 20, CV_8U)) == 0);
    CHECK(k.size() == 4 && cv::countNonZero(d != desc) == 0);

    // configuration and mask loading
    DynamicFilter& f = DynamicFilter::Instance();
    setenv("DYN_MODE", "semantic", 1);
    setenv("DYN_MASK_DIR", "/tmp", 1);
    setenv("DYN_DILATE", "0", 1);
    f.ConfigureFromEnv();
    CHECK(f.GetMode() == DynamicFilter::SEMANTIC);
    CHECK(cv::imwrite("/tmp/dynfilter_test.png", mask));
    CHECK(!throws("rgb/dynfilter_test.png", cv::Size(20, 10)));
    k = keys; d = desc.clone();
    f.Apply(k, d);
    CHECK(f.LastStats().total == 4 && f.LastStats().removed == 2);
    CHECK(throws("rgb/dynfilter_test.png", cv::Size(640, 480)));   // wrong size
    CHECK(throws("rgb/no_such_mask.png", cv::Size(20, 10)));       // missing mask

    // after 2 px dilation x = 8..17 is covered
    setenv("DYN_DILATE", "2", 1);
    f.ConfigureFromEnv();
    f.SetFrame("rgb/dynfilter_test.png", cv::Size(20, 10));
    std::vector<cv::KeyPoint> edge = {cv::KeyPoint(8.f, 5.f, 1.f), cv::KeyPoint(6.f, 5.f, 1.f)};
    cv::Mat ed = cv::Mat::zeros(2, 32, CV_8U);
    f.Apply(edge, ed);
    CHECK(edge.size() == 1 && edge[0].pt.x == 6.f);

    // off: nothing changes
    setenv("DYN_MODE", "off", 1);
    f.ConfigureFromEnv();
    f.SetFrame("rgb/no_such_mask.png", cv::Size(20, 10));
    k = keys; d = desc.clone();
    f.Apply(k, d);
    CHECK(k.size() == 4 && f.LastStats().removed == 0);

    if (testGeometry() || testApply()) return 1;

    std::remove("/tmp/dynfilter_test.png");
    std::cout << "ALL_TESTS_PASSED" << std::endl;
    return 0;
}
