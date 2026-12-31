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

    /// The motion of the thorax, in its own frame (x left, y up, z forward).
    struct ThoraxMotion
    {
        Vec3 mAcceleration{}; // m/s^2
        Vec3 mSpin{}; // angular velocity, rad/s
        Vec3 mSpinAcceleration{}; // rad/s^2
    };

    /// How SwayModel's input is made from the motion and the pose. 1, 1, 0 is the true input.
    struct DriveScales
    {
        double mMotion = 1.0; // the body's acceleration and turning
        double mGravity = 1.0; // the change in gravity's direction as the body leaves upright
        double mSag = 0.0; // extra gravity, as a fraction of g: a steady droop below the modelled shape
    };

    /// SwayModel's input for a thorax whose left, up and forward axes are @p axes in a world frame with z up and
    /// gravity (0, 0, -sGravity). It is the specific force (gravity minus acceleration), split so that motion and
    /// gravity can be scaled apart:
    ///     f = (1 + sag) (g_upright + gravity (g - g_upright)) - motion a,
    /// where g is gravity seen from the thorax and g_upright = (0, -sGravity, 0) is gravity seen from an upright one.
    /// Standing upright and still gives (0, -sGravity, 0): NatuPy's rest, the shape the mesh was modelled in.
    Drive makeDrive(const ThoraxMotion& motion, const std::array<Vec3, 3>& axes, const DriveScales& scales = {});

    /// drive_from_poses() for a pose that arrives one frame at a time. The Python version fits a spline through a
    /// whole recording; this one differentiates from the frames before and smooths with first-order lags, so it runs
    /// during play, slightly late. Acceleration (40 m/s^2), angular velocity (20 rad/s) and angular acceleration
    /// (200 rad/s^2) are capped, so a hitch cannot throw the model about.
    ///
    /// The position is taken in two parts: a base, where the body stands, and the thorax relative to it. In a game
    /// the base is moved by physics, which lifts a body onto a stair step, off the ground or onto it in a single
    /// frame, a jolt no real body has; the steps lag spreads those moves out. The rest is animation.
    class DriveTracker
    {
    public:
        /// @param animation time constant (s) of the lag on the accelerations of the thorax relative to the base
        /// @param steps time constant (s) of the two lags, on the velocity and then on the acceleration, of the base
        explicit DriveTracker(double animation = 0.025, double steps = 0.0);

        void setSmoothing(double animation, double steps);

        /// Forgets the motion: the next pose is taken as standing still.
        void reset();

        /// @param dt time since the previous pose (s)
        /// @param base where the body stands (m), in a world frame with z up
        /// @param offset the thorax origin relative to the base (m)
        /// @param axes the body's left, up and forward axes in that frame (unit length): the columns of the thorax
        ///        rotation
        ThoraxMotion track(double dt, const Vec3& base, const Vec3& offset, const std::array<Vec3, 3>& axes);

        /// The true input (makeDrive with scales 1, 1, 0) for a thorax at @p origin, all of it taken as animation.
        Drive update(double dt, const Vec3& origin, const std::array<Vec3, 3>& axes);

    private:
        double mAnimation;
        double mSteps;
        bool mHasPose = false;
        Vec3 mBase{};
        Vec3 mOffset{};
        std::array<Vec3, 3> mAxes{};
        bool mHasVelocity = false;
        Vec3 mVelocity{};
        Vec3 mAcceleration{};
        Vec3 mBaseVelocity{};
        Vec3 mBaseAcceleration{};
        bool mHasSpin = false;
        Vec3 mSpin{};
        Vec3 mSpinAcceleration{};
    };
}

#endif
