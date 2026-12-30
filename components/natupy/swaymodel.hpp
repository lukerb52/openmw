#ifndef OPENMW_COMPONENTS_NATUPY_SWAYMODEL_H
#define OPENMW_COMPONENTS_NATUPY_SWAYMODEL_H

#include <array>
#include <cstddef>
#include <memory>
#include <string_view>

/// C++ port of NatuPy 0.1.0 (https://github.com/mino-minomushi/NatuPy, src/natupy/model.py): a reduced-order model of
/// the displacement of 19 points on one breast, driven by the motion of the thorax and fitted to finite element
/// analysis of one adult body. Its authors ask that it be attached to adult bodies only.
///
/// Units are SI (m, s, rad). The thorax frame: x = the body's left, y = up, z = forward.
///
/// NatuPy is MIT licensed; the notice is in swaymodel.cpp.
namespace NatuPy
{
    inline constexpr double sGravity = 9.80665;

    inline constexpr std::size_t sVolumeCount = 9;
    /// Volume of one breast (mL) of each coefficient set.
    inline constexpr std::array<double, sVolumeCount> sVolumesMl
        = { 100.0, 200.0, 300.0, 400.0, 534.21, 635.07, 743.54, 859.93, 984.55 };
    /// The same, as written in the data file names (<volume>_<condition>.json).
    inline constexpr std::array<std::string_view, sVolumeCount> sVolumeNames
        = { "100", "200", "300", "400", "534.21", "635.07", "743.54", "859.93", "984.55" };
    inline constexpr std::array<std::string_view, 4> sConditions = { "none", "bra", "sports", "bikini" };

    inline constexpr std::size_t sPointCount = 19;
    /// T, U, M, N, B are rows from top to bottom; numbers go from the inner to the outer side.
    inline constexpr std::array<std::string_view, sPointCount> sPoints = { "T1", "T2", "U1", "U2", "U3", "U4", "U5",
        "M1", "M2", "M3", "M4", "M5", "N1", "N2", "N3", "N4", "N5", "B2", "B3" };
    /// Index of N3, the tip.
    inline constexpr std::size_t sTip = 14;

    using Vec3 = std::array<double, 3>;
    /// Specific force (gravity minus acceleration, m/s^2), angular velocity (rad/s) and angular acceleration
    /// (rad/s^2) of the thorax, all in the thorax frame.
    using Drive = std::array<double, 9>;
    inline constexpr Drive sAtRest = { 0.0, -sGravity, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0 };

    inline constexpr double sMinSoftness = 1.0;
    inline constexpr double sMaxSoftness = 2.0;
    inline constexpr double sMinDamping = 0.25;
    inline constexpr double sMaxDamping = 1.0;

    /// The coefficients of one volume and condition.
    struct Coefficients;
    struct SwayState;

    /// Parses one data file (src/natupy/data/<volume>_<condition>.json). Throws std::runtime_error when it is
    /// malformed or its arrays do not have the expected sizes.
    std::shared_ptr<const Coefficients> parseCoefficients(std::string_view json);

    /// Index into sVolumesMl of the size nearest to @p volumeMl.
    std::size_t nearestVolume(double volumeMl);

    /// Standing positions of the 19 points of the left side (m, thorax frame).
    std::array<Vec3, sPointCount> restPositions(const Coefficients& coefficients);

    /// The model of one side.
    class SwayModel
    {
    public:
        /// @param left the left breast; the right one is the exact mirror image of the left (x negated).
        /// @param softness 1 (standard) to 2: softer tissue and support, a wider sway.
        /// @param damping 1 (standard) down to 0.25: the sway lasts longer.
        SwayModel(std::shared_ptr<const Coefficients> coefficients, bool left, double softness = 1.0,
            double damping = 1.0);
        ~SwayModel();

        SwayModel(const SwayModel&) = delete;
        SwayModel& operator=(const SwayModel&) = delete;

        /// Changes softness and damping (clamped to their ranges); may be done in the middle of a motion.
        void tune(double softness, double damping);

        /// Back to standing still.
        void reset();

        /// Advances by @p dt seconds and returns the displacement of the 19 points from standing (m, thorax frame).
        /// The input is taken as linear between calls; the first call only sets the starting input. @p arm is the
        /// arm swing, -1 to 1. A call with dt <= 0 or a non-finite input changes nothing.
        const std::array<Vec3, sPointCount>& step(double dt, const Drive& drive, double arm = 0.0);

        /// Standing positions of the 19 points (m, thorax frame, origin on the midline of the trunk).
        const std::array<Vec3, sPointCount>& rest() const { return mRest; }

        double volumeMl() const;
        bool left() const { return mLeft; }

    private:
        std::shared_ptr<const Coefficients> mCoefficients;
        bool mLeft;
        double mSoftness = 1.0;
        double mDamping = 1.0;
        std::array<Vec3, sPointCount> mRest{};
        std::array<Vec3, sPointCount> mOut{};
        std::unique_ptr<SwayState> mState;
    };
}

#endif
