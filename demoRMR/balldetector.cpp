#include "balldetector.h"

#ifndef DISABLE_OPENCV
#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <cmath>

namespace {
constexpr int kWorkWidth = 320;         // frames are downscaled to this width first
constexpr double kCannyHigh = 100.0;    // HoughCircles param1
constexpr double kAccumulator = 20.0;   // HoughCircles param2: lower = more (weaker) circles
constexpr int kMinRadiusPx = 4;         // in the downscaled image
constexpr double kMinContrast = 45.0;   // colour distance ball <-> surroundings (BGR, 0..441)
constexpr double kMinEdgeSupport = 0.7; // share of the circle outline lying on image edges
constexpr double kPi = 3.14159265358979323846;

// Mean colour inside the circle (inner 70 %) and in a ring around it.
bool circleContrast(const cv::Mat &bgr, cv::Point2f c, float r, double *contrast)
{
    cv::Mat inner = cv::Mat::zeros(bgr.size(), CV_8U);
    cv::Mat ring = cv::Mat::zeros(bgr.size(), CV_8U);
    cv::circle(inner, c, std::max(1, int(r * 0.7f)), 255, cv::FILLED);
    cv::circle(ring, c, int(r * 1.6f), 255, cv::FILLED);
    cv::circle(ring, c, int(r * 1.15f), 0, cv::FILLED);
    if (cv::countNonZero(inner) < 5 || cv::countNonZero(ring) < 10)
        return false;
    const cv::Scalar in = cv::mean(bgr, inner);
    const cv::Scalar out = cv::mean(bgr, ring);
    *contrast = std::sqrt(std::pow(in[0] - out[0], 2) + std::pow(in[1] - out[1], 2) + std::pow(in[2] - out[2], 2));
    return true;
}
// Share of points on the circle outline that lie on an edge. A real ball has an edge
// all around; Hough also fires on corners where only parts of the outline are edges.
double edgeSupport(const cv::Mat &edges, cv::Point2f c, float r)
{
    constexpr int kSamples = 48;
    int hits = 0;
    for (int i = 0; i < kSamples; ++i) {
        const double a = 2.0 * kPi * i / kSamples;
        const int x = cvRound(c.x + r * std::cos(a));
        const int y = cvRound(c.y + r * std::sin(a));
        if (x >= 0 && y >= 0 && x < edges.cols && y < edges.rows && edges.at<uchar>(y, x))
            ++hits;
    }
    return double(hits) / kSamples;
}
} // namespace

std::unique_ptr<BallDetector> createBallDetector()
{
    return std::make_unique<HoughBallDetector>();
}

BallSighting HoughBallDetector::detect(const cv::Mat &bgr)
{
    BallSighting result;
    if (bgr.empty() || bgr.type() != CV_8UC3)
        return result;

    const double scale = bgr.cols > kWorkWidth ? double(kWorkWidth) / bgr.cols : 1.0;
    cv::Mat small, gray, hsv;
    cv::resize(bgr, small, cv::Size(), scale, scale, cv::INTER_AREA);
    cv::cvtColor(small, gray, cv::COLOR_BGR2GRAY);
    cv::cvtColor(small, hsv, cv::COLOR_BGR2HSV);
    cv::Mat saturation;
    cv::extractChannel(hsv, saturation, 1);
    cv::medianBlur(gray, gray, 5);
    cv::medianBlur(saturation, saturation, 5);

    double bestScore = 0.0;
    cv::Point2f bestCenter;
    float bestRadius = 0.0f;
    // Brightness alone misses balls as bright as the floor (an orange ball on grey),
    // so the transform also runs on the saturation channel.
    for (const cv::Mat &channel : {gray, saturation}) {
        // Edges as HoughCircles sees them (Canny with param1), widened by a pixel.
        cv::Mat edges;
        cv::Canny(channel, edges, kCannyHigh / 2.0, kCannyHigh);
        cv::dilate(edges, edges, cv::Mat(), cv::Point(-1, -1), 1);

        std::vector<cv::Vec3f> circles;
        cv::HoughCircles(channel, circles, cv::HOUGH_GRADIENT, 1.2, small.rows / 6.0, kCannyHigh, kAccumulator,
                         kMinRadiusPx, small.rows / 3);
        for (const cv::Vec3f &c : circles) {
            const cv::Point2f center(c[0], c[1]);
            const float radius = c[2];
            // A circle cut by the image border cannot be verified.
            if (center.x - radius < 1 || center.y - radius < 1 || center.x + radius > small.cols - 1
                || center.y + radius > small.rows - 1)
                continue;
            double contrast = 0.0;
            if (!circleContrast(small, center, radius, &contrast) || contrast < kMinContrast)
                continue;
            if (edgeSupport(edges, center, radius) < kMinEdgeSupport)
                continue;
            const double score = contrast * radius;
            if (score > bestScore) {
                bestScore = score;
                bestCenter = center;
                bestRadius = radius;
            }
        }
    }
    if (bestScore <= 0.0)
        return result;

    const double w = small.cols, h = small.rows;
    // Pinhole model: focal length in pixels from the horizontal field of view.
    const double focal = (w / 2.0) / std::tan(kCameraFovDeg * kPi / 360.0);
    result.found = true;
    result.bearingRad = std::atan2(w / 2.0 - bestCenter.x, focal);
    result.angularRadiusRad = std::atan2(bestRadius, focal);
    result.box = QRectF((bestCenter.x - bestRadius) / w, (bestCenter.y - bestRadius) / h,
                        2.0 * bestRadius / w, 2.0 * bestRadius / h);
    return result;
}
#endif
