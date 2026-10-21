#include "gesture.hpp"
#include "skeleton.h"
#include <algorithm>
#include <cmath>
#include <iostream>
namespace
{
double applyVelocityProfile(double input, VelocityProfile profile, double strength)
{
    const double value = std::max(-1.0, std::min(1.0, input));
    if (profile == VelocityProfile::Linear || strength <= 0.0) {
        return value;
    }

    const double magnitude = std::expm1(strength * std::abs(value)) / std::expm1(strength);
    return std::copysign(magnitude, value);
}

Point mean(const Point (&points)[20])
{
    Point center{};
    for (const Point &point : points) {
        center.x += point.x;
        center.y += point.y;
    }
    center.x /= 20;
    center.y /= 20;
    return center;
}

double dispersion(const Point (&points)[20], const Point &center)
{
    double sum = 0.0;
    for (const Point &point : points) {
        const double dx = point.x - center.x;
        const double dy = point.y - center.y;
        sum += dx * dx + dy * dy;
    }
    return sum / 20;
}
}
GestureParser::GestureParser()
{
    right_hand_.wristID = jointnames::right_wrist;
    right_hand_.fingersID[0][0] = jointnames::right_thumb_cmc;
    right_hand_.fingersID[0][1] = jointnames::right_thumb_mcp;
    right_hand_.fingersID[0][2] = jointnames::right_thumb_ip;
    right_hand_.fingersID[0][3] = jointnames::right_thumb_tip;

    right_hand_.fingersID[1][0] = jointnames::right_index_cmc;
    right_hand_.fingersID[1][1] = jointnames::right_index_mcp;
    right_hand_.fingersID[1][2] = jointnames::right_index_ip;
    right_hand_.fingersID[1][3] = jointnames::right_index_tip;

    right_hand_.fingersID[2][0] = jointnames::right_middle_cmc;
    right_hand_.fingersID[2][1] = jointnames::right_middle_mcp;
    right_hand_.fingersID[2][2] = jointnames::right_middle_ip;
    right_hand_.fingersID[2][3] = jointnames::right_middle_tip;

    right_hand_.fingersID[3][0] = jointnames::right_ring_cmc;
    right_hand_.fingersID[3][1] = jointnames::right_ring_mcp;
    right_hand_.fingersID[3][2] = jointnames::right_ring_ip;
    right_hand_.fingersID[3][3] = jointnames::right_ringy_tip;

    right_hand_.fingersID[4][0] = jointnames::right_pinky_cmc;
    right_hand_.fingersID[4][1] = jointnames::right_pink_mcp;
    right_hand_.fingersID[4][2] = jointnames::right_pink_ip;
    right_hand_.fingersID[4][3] = jointnames::right_pink_tip;

    left_hand_.wristID = jointnames::left_wrist;
    left_hand_.fingersID[0][0] = jointnames::left_thumb_cmc;
    left_hand_.fingersID[0][1] = jointnames::left_thumb_mcp;
    left_hand_.fingersID[0][2] = jointnames::left_thumb_ip;
    left_hand_.fingersID[0][3] = jointnames::left_thumb_tip;

    left_hand_.fingersID[1][0] = jointnames::left_index_cmc;
    left_hand_.fingersID[1][1] = jointnames::left_index_mcp;
    left_hand_.fingersID[1][2] = jointnames::left_index_ip;
    left_hand_.fingersID[1][3] = jointnames::left_index_tip;

    left_hand_.fingersID[2][0] = jointnames::left_middle_cmc;
    left_hand_.fingersID[2][1] = jointnames::left_middle_mcp;
    left_hand_.fingersID[2][2] = jointnames::left_middle_ip;
    left_hand_.fingersID[2][3] = jointnames::left_middle_tip;

    left_hand_.fingersID[3][0] = jointnames::left_ring_cmc;
    left_hand_.fingersID[3][1] = jointnames::left_ring_mcp;
    left_hand_.fingersID[3][2] = jointnames::left_ring_ip;
    left_hand_.fingersID[3][3] = jointnames::left_ringy_tip;

    left_hand_.fingersID[4][0] = jointnames::left_pinky_cmc;
    left_hand_.fingersID[4][1] = jointnames::left_pink_mcp;
    left_hand_.fingersID[4][2] = jointnames::left_pink_ip;
    left_hand_.fingersID[4][3] = jointnames::left_pink_tip;
}

bool GestureParser::isFistClosed(const HandState &hand, const Point (&points)[20],
                                 const Point &center, const klb &wrist)
{
    // Middle MCP is point 9 in the flattened finger array.
    const double dx = points[9].x - wrist.x;
    const double dy = points[9].y - wrist.y;
    const double palm_length_squared = dx * dx + dy * dy;
    if (palm_length_squared <= 0.0) {
        return false;
    }

    const double normalized_dispersion = dispersion(points, center) / palm_length_squared;
    std::cout << "normalized_dispersion: " << normalized_dispersion << std::endl;
    if (hand.is_closed) {
        return normalized_dispersion <= FIST_OPEN_DISPERSION_THRESHOLD;
    }
    return normalized_dispersion < FIST_CLOSE_DISPERSION_THRESHOLD;
}
void GestureParser::updateHand(HandState &hand, const skeleton &skel)
{
    Point points[20];
    int index = 0;
    for (const auto &finger : hand.fingersID) {
        for (int jointID : finger) {
            const klb &joint = skel.joints[jointID];
            points[index++] = {joint.x, joint.y};
        }
    }
    Point hand_mean = mean(points);
    if (isFistClosed(hand, points, hand_mean, skel.joints[hand.wristID])) {
        if (!hand.is_closed) {
            // hand has just been closed
            hand.closure_point = hand_mean;
        }
        hand.is_closed = true;
    } else //if hand appears open
    {
        hand.is_closed = false;
    }
    hand.position = hand_mean;
}
bool isVisible(klb klbik)
{
    if (klbik.x <= 0 && klbik.y <= 0 && klbik.z <= 0)
        return false;
    return true;
}

void GestureParser::process(skeleton skel)
{
    updateHand(right_hand_, skel);
    updateHand(left_hand_, skel);

    is_valid_ = true;
    if (!isVisible(skel.joints[jointnames::right_wrist])
        || !isVisible(skel.joints[jointnames::left_wrist])) {
        is_valid_ = false;
        std::cout << "Hand outside view!" << std::endl;
    }
}

bool GestureParser::isLeftHandClosed()
{
    return left_hand_.is_closed;
}

bool GestureParser::isRightHandClosed()
{
    return right_hand_.is_closed;
}

Point getHandDelta(HandState hand)
{
    Point output{0, 0};
    if (!hand.is_closed)
        return output;
    output.x = hand.closure_point.x - hand.position.x;
    output.y = hand.closure_point.y - hand.position.y;
    return output;
}

double GestureParser::getLeftHandDelta()
{
    if (left_hand_.is_closed) {
        const double output = getHandDelta(left_hand_).x / (LEFT_HAND_CONTROL_SPAN / 2.0);
        return applyVelocityProfile(output, LEFT_HAND_VELOCITY_PROFILE,
                                    left_exponential_strength_.load());
    }
    return 0;
}

double GestureParser::getRightHandDelta()
{
    if (right_hand_.is_closed) {
        const double output = getHandDelta(right_hand_).y / (RIGHT_HAND_CONTROL_SPAN / 2.0);
        return applyVelocityProfile(output, RIGHT_HAND_VELOCITY_PROFILE,
                                    right_exponential_strength_.load());
    }
    return 0;
}

void GestureParser::setExponentialStrengths(double left, double right)
{
    if (left >= 0.0 && right >= 0.0) {
        left_exponential_strength_.store(left);
        right_exponential_strength_.store(right);
    }
}