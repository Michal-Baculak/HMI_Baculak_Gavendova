#include "CKobuki.h"
#include <cassert>
#include <limits>

int field(const std::vector<unsigned char>& packet, int offset)
{
    const int value = packet[offset] + 256 * packet[offset + 1];
    return value >= 32768 ? value - 65536 : value;
}

void checkPacket(const std::vector<unsigned char>& packet)
{
    assert(packet.size() == 14);
    unsigned char checksum = 0;
    for (size_t i = 2; i < packet.size(); ++i) checksum ^= packet[i];
    assert(checksum == 0);
}

int main()
{
    CKobuki robot;
    for (double linear : {-1.0, -0.1, 0.0, 0.1, 1.0}) {
        for (double angular : {-1.0, 1.0}) {
            const auto packet = robot.setVelocity(linear, angular);
            checkPacket(packet);
            assert(field(packet, 11) == 1);
            assert(field(packet, 9) * angular > 0);
        }
    }
    for (double linear : {-500.0, 500.0}) {
        for (double angular : {-1.0, 1.0}) {
            const auto packet = robot.setVelocity(linear, angular);
            checkPacket(packet);
            assert(field(packet, 9) * linear > 0);
            assert(field(packet, 9) * angular * field(packet, 11) > 0);
            assert(std::abs(field(packet, 11)) == 500);
        }
    }
    // Large radii must not wrap into the reserved pure-rotation radius.
    for (double radius : {-65537.0, -65535.0, 65535.0, 65537.0}) {
        const auto packet = robot.setVelocity(500, 500 / radius);
        checkPacket(packet);
        assert(field(packet, 11) == 0);
        assert(field(packet, 9) == 500);
    }
    for (double invalid : {std::numeric_limits<double>::infinity(), std::numeric_limits<double>::quiet_NaN()}) {
        assert(field(robot.setVelocity(invalid, 1), 9) == 0);
        assert(field(robot.setVelocity(500, invalid), 9) == 0);
    }
    assert(field(robot.setVelocity(0, 0), 9) == 0);
    assert(field(robot.setArcSpeed(-1, -1), 9) > 0);
    std::cout << "Velocity packet sign, reserved radius, overflow and stop checks passed\n";
}
