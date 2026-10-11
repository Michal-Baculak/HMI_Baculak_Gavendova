#ifndef GESTURE_HPP
#define GESTURE_HPP

#include "skeleton.h"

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
    HandState right_hand_{};
    HandState left_hand_{};

    double closed_threshold_; // mean squared distance in skeleton x/y units

    void updateHand(HandState &hand, const skeleton &skel);

    bool is_valid_ = false;

public:
    explicit GestureParser(double closed_threshold = 0.01);
    void setClosedThreshold(double threshold);
    void process(skeleton);

    bool isValid() { return is_valid_; } //return false if one of hands is invisible

    bool isLeftHandClosed();
    bool isRightHandClosed();

    double getRightHandDelta();
    double getLeftHandDelta();
};

#endif // GESTURE_HPP
