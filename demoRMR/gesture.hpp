#ifndef GESTURE_HPP
#define GESTURE_HPP

#include "skeleton.h"
#include "parameters.h"
#include <atomic>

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
