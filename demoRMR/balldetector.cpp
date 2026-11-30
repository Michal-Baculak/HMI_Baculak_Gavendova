#include "balldetector.h"

#ifndef DISABLE_OPENCV
#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <cmath>
#include <vector>

namespace {
constexpr int kWorkWidth = 320;         // frames are downscaled to this width first
constexpr double kMinAreaPx = 40.0;     // region area in the downscaled image
constexpr double kMaxFitError = 0.08;   // RMS distance of the outline from the circle / radius
constexpr double kMinVisible = 0.35;    // region area / full circle area (ball may be cut by the edge)
constexpr double kMinFill = 0.6;        // region area / part of the circle that lies inside the image
constexpr double kPi = 3.14159265358979323846;

struct HueRange
{
    int hueMin, hueMax; // OpenCV hue, 0..180
    int satMin, valMin;
};
// Ball colours. Red wraps around hue 0, so it is two ranges that are searched together.
// Measured: lab ball H 170..180 / 0..5, S 150..180, V 90..110; simulator ball H 60, S 194.
const std::vector<std::vector<HueRange>> kBallColours = {
    {{0, 8, 110, 50}, {165, 180, 110, 50}}, // red
    {{45, 80, 120, 60}},                    // green
};

// Least-squares circle through points (x^2 + y^2 + D x + E y + F = 0).
bool fitCircle(const std::vector<cv::Point> &points, cv::Point2d *center, double *radius, double *rmsError)
{
    cv::Mat a(int(points.size()), 3, CV_64F), b(int(points.size()), 1, CV_64F);
    for (int i = 0; i < int(points.size()); ++i) {
        const double x = points[i].x, y = points[i].y;
        a.at<double>(i, 0) = x;
        a.at<double>(i, 1) = y;
        a.at<double>(i, 2) = 1.0;
        b.at<double>(i, 0) = -(x * x + y * y);
    }
    cv::Mat s;
    if (!cv::solve(a, b, s, cv::DECOMP_SVD))
        return false;
    const double cx = -s.at<double>(0) / 2.0, cy = -s.at<double>(1) / 2.0;
    const double r2 = cx * cx + cy * cy - s.at<double>(2);
    if (r2 <= 0.0)
        return false;
    const double r = std::sqrt(r2);
    double sum = 0.0;
    for (const cv::Point &p : points) {
        const double d = std::hypot(p.x - cx, p.y - cy) - r;
        sum += d * d;
    }
    *center = {cx, cy};
    *radius = r;
    *rmsError = std::sqrt(sum / points.size());
    return true;
}
} // namespace

std::unique_ptr<BallDetector> createBallDetector()
{
    return std::make_unique<ColourBallDetector>();
}

BallSighting ColourBallDetector::detect(const cv::Mat &bgr)
{
    BallSighting result;
    if (bgr.empty() || bgr.type() != CV_8UC3)
        return result;

    const double scale = bgr.cols > kWorkWidth ? double(kWorkWidth) / bgr.cols : 1.0;
    cv::Mat small, hsv;
    cv::resize(bgr, small, cv::Size(), scale, scale, cv::INTER_AREA);
    cv::GaussianBlur(small, small, cv::Size(5, 5), 0);
    cv::cvtColor(small, hsv, cv::COLOR_BGR2HSV);
    const int w = small.cols, h = small.rows;

    double bestArea = 0.0;
    cv::Point2d bestCenter;
    double bestRadius = 0.0;
    for (const auto &colour : kBallColours) {
        cv::Mat mask = cv::Mat::zeros(small.size(), CV_8U), part;
        for (const HueRange &r : colour) {
            cv::inRange(hsv, cv::Scalar(r.hueMin, r.satMin, r.valMin), cv::Scalar(r.hueMax, 255, 255), part);
            mask |= part;
        }
        // Remove speckles, then close the dark pattern patches on the ball.
        cv::morphologyEx(mask, mask, cv::MORPH_OPEN, cv::getStructuringElement(cv::MORPH_ELLIPSE, {3, 3}));
        cv::morphologyEx(mask, mask, cv::MORPH_CLOSE, cv::getStructuringElement(cv::MORPH_ELLIPSE, {9, 9}));

        std::vector<std::vector<cv::Point>> contours;
        cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_NONE);
        for (const auto &contour : contours) {
            std::vector<cv::Point> hull;
            cv::convexHull(contour, hull);
            const double area = cv::contourArea(hull);
            if (area < kMinAreaPx || area <= bestArea)
                continue;
            // Outline points on the image border are where the image ends, not the ball.
            std::vector<cv::Point> outline;
            for (const cv::Point &p : contour)
                if (p.x > 1 && p.y > 1 && p.x < w - 2 && p.y < h - 2)
                    outline.push_back(p);
            if (outline.size() < 10)
                continue;
            cv::Point2d center;
            double radius = 0.0, error = 0.0;
            if (!fitCircle(outline, &center, &radius, &error))
                continue;
            if (radius < 4.0 || radius > 0.9 * h || error > kMaxFitError * radius)
                continue;
            // The region must fill the part of the circle that is inside the image, and
            // enough of the ball must be visible for the fit to be trusted.
            cv::Mat circle = cv::Mat::zeros(small.size(), CV_8U);
            cv::circle(circle, cv::Point(cvRound(center.x), cvRound(center.y)), cvRound(radius), 255, cv::FILLED);
            const int inside = cv::countNonZero(circle);
            if (inside == 0 || area / inside < kMinFill || area / (kPi * radius * radius) < kMinVisible)
                continue;
            bestArea = area;
            bestCenter = center;
            bestRadius = radius;
        }
    }
    if (bestArea <= 0.0)
        return result;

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
