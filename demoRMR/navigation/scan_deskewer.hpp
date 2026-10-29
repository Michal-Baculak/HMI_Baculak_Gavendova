#pragma once

#include "../parameters.h"

#include "pose_history.hpp"

namespace navigation {

enum class DeskewStatus { Success, EmptyScan, InvalidScan, MissingPose };

class ScanDeskewer {
public:
    explicit ScanDeskewer(const DeskewConfig& config = DeskewConfig());
    // Skips invalid ranges/angles. Missing time coverage rejects the entire scan.
    // Output is empty on failure; source order and hit flags are preserved.
    DeskewStatus deskew(const RawScan& scan, const PoseHistory& poses,
                       DeskewedScan& output) const;

private:
    DeskewConfig config_;
};

} // namespace navigation
