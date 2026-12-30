#ifndef OPENMW_COMPONENTS_NATUPY_DRIVE_H
#define OPENMW_COMPONENTS_NATUPY_DRIVE_H

#include "swaymodel.hpp"

#include <array>

/// The input side of NatuPy (src/natupy/drive.py): from the motion of the thorax to SwayModel's input.
namespace NatuPy
{
    /// arm_swing(): the arm input from the angles of the two upper arms seen from the thorax (degrees, hanging = 0,
    /// forward = +).
    double armSwing(double leftDegrees, double rightDegrees);

    /// drive_from_poses() for a pose that arrives one frame at a time. The Python version fits a spline through a
    /// whole recording; this one differentiates from the frames before and smooths the accelerations with a
    /// first-order lag, so it runs during play, slightly late. Acceleration (40 m/s^2), angular velocity (20 rad/s)
    /// and angular acceleration (200 rad/s^2) are capped, so a hitch cannot throw the model about.
    class DriveTracker
    {
    public:
        /// @param smoothing time constant of the lag on the accelerations (s)
        explicit DriveTracker(double smoothing = 0.025);

        /// Forgets the motion: the next pose is taken as standing still.
        void reset();

        /// @param dt time since the previous pose (s)
        /// @param origin the thorax origin (m) in a world frame
        /// @param axes the body's left, up and forward axes in that world frame (unit length): the columns of the
        ///        thorax rotation
        /// @param gravity gravity in that world frame (m/s^2), e.g. (0, -9.80665, 0) when y is up
        Drive update(double dt, const Vec3& origin, const std::array<Vec3, 3>& axes, const Vec3& gravity);

    private:
        double mSmoothing;
        bool mHasPose = false;
        Vec3 mOrigin{};
        std::array<Vec3, 3> mAxes{};
        bool mHasVelocity = false;
        Vec3 mVelocity{};
        Vec3 mAcceleration{};
        bool mHasSpin = false;
        Vec3 mSpin{};
        Vec3 mSpinAcceleration{};
    };
}

#endif
