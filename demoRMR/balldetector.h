#ifndef BALLDETECTOR_H
#define BALLDETECTOR_H

#include <QMetaType>
#include <QRectF>
#include <memory>

// One camera frame checked for the ball. The image box is normalized (0..1) so it
// can be drawn on any scaled copy of the frame.
struct BallSighting
{
    bool found = false;
    double bearingRad = 0.0;       // direction from the camera axis, counter-clockwise (left) positive
    double angularRadiusRad = 0.0; // half of the angle the ball covers in the image
    QRectF box;                    // normalized image rectangle around the ball
};
Q_DECLARE_METATYPE(BallSighting)

// Horizontal field of view of the robot camera (simulator and Kobuki webcam).
constexpr double kCameraFovDeg = 60.0;

#ifndef DISABLE_OPENCV
#include <opencv2/core.hpp>

// Ball detector interface. The HMI only needs the ball's position in the image;
// range, confirmation and drawing are done by MainWindow. A YOLO (cv::dnn) detector
// can be added as another implementation and returned by createBallDetector().
class BallDetector
{
public:
    virtual ~BallDetector() = default;
    virtual BallSighting detect(const cv::Mat &bgr) = 0;
};

// Hough circle transform on the grey image; every circle is verified by its colour
// contrast to the surroundings, so wall corners and edges are not taken for a ball.
class HoughBallDetector : public BallDetector
{
public:
    BallSighting detect(const cv::Mat &bgr) override;
};

std::unique_ptr<BallDetector> createBallDetector();
#endif

#endif // BALLDETECTOR_H
