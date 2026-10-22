#ifndef GESTURE_HPP
#define GESTURE_HPP

#include "skeleton.h"
#include <atomic>

// Total screen proportion used for control, centered on the hand's closure position.
constexpr double LEFT_HAND_CONTROL_SPAN = 0.3;
constexpr double RIGHT_HAND_CONTROL_SPAN = 0.3;

enum class VelocityProfile
{
    Linear,
    Exponential
};

constexpr VelocityProfile LEFT_HAND_VELOCITY_PROFILE = VelocityProfile::Exponential;
constexpr VelocityProfile RIGHT_HAND_VELOCITY_PROFILE = VelocityProfile::Exponential;

// Higher values give finer control near zero. Zero gives a linear response.
constexpr double LEFT_HAND_EXPONENTIAL_STRENGTH = 3.0;
constexpr double RIGHT_HAND_EXPONENTIAL_STRENGTH = 3.0;

// Mean squared spread relative to squared palm length (wrist to middle MCP).
constexpr double FIST_CLOSE_DISPERSION_THRESHOLD = 0.1;
constexpr double FIST_OPEN_DISPERSION_THRESHOLD = 0.15;

struct Point
{
    double x;
    double y;
};

struct HandState
{
    int wristID;         //index of wrist klb
    int fingersID[5][4]; // thumb, index, middle, ring, pinky; CMC, MCP, IP, tip
    Point position;
    Point closure_point;
    bool is_closed;
};

class GestureParser
{
private:
    std::atomic<double> left_exponential_strength_{LEFT_HAND_EXPONENTIAL_STRENGTH};
    std::atomic<double> right_exponential_strength_{RIGHT_HAND_EXPONENTIAL_STRENGTH};
    HandState right_hand_{};
    HandState left_hand_{};

    bool isFistClosed(const HandState &hand, const Point (&points)[20],
                      const Point &center, const klb &wrist);
    void updateHand(HandState &hand, const skeleton &skel);

    bool is_valid_ = false;

public:
    GestureParser();
    void process(skeleton);
    void setExponentialStrengths(double left, double right);

    bool isValid() { return is_valid_; } //return false if one of hands is invisible

    bool isLeftHandClosed();
    bool isRightHandClosed();

    double getRightHandDelta();
    double getLeftHandDelta();
};

#endif // GESTURE_HPP
