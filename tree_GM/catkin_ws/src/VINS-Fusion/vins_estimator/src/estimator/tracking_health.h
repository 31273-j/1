#pragma once

#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <cmath>

// Limits for this project's handheld stereo-only test (metres, seconds, radians).
inline bool plausibleTrackingMotion(const Eigen::Vector3d &p, const Eigen::Matrix3d &r,
                                    const Eigen::Vector3d &previous_p,
                                    const Eigen::Matrix3d &previous_r, double dt)
{
    if (!p.allFinite() || !r.allFinite() || !std::isfinite(dt) || dt <= 0 || dt > 0.5)
        return false;
    if ((p - previous_p).norm() > 0.1 + 3.0 * dt)
        return false;
    const double angle = Eigen::AngleAxisd(previous_r.transpose() * r).angle();
    return std::isfinite(angle) && angle <= 0.15 + 6.0 * dt;
}
