// The input side of NatuPy 0.1.0 (https://github.com/mino-minomushi/NatuPy), after src/natupy/drive.py.
//
// MIT License
//
// Copyright (c) 2026 るー (@ru__ru__ru__ru)
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in all
// copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
// SOFTWARE.

#include "drive.hpp"

#include <algorithm>
#include <cmath>

namespace NatuPy
{
    namespace
    {
        constexpr double sArmSwingDegrees = 62.0; // difference between the two upper arms that counts as 1
        constexpr double sMaxAcceleration = 40.0; // m/s^2
        constexpr double sMaxSpin = 20.0; // rad/s
        constexpr double sMaxSpinAcceleration = 200.0; // rad/s^2

        double dot(const Vec3& a, const Vec3& b)
        {
            return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
        }

        Vec3 clampLength(const Vec3& v, double max)
        {
            const double length = std::sqrt(dot(v, v));
            if (length <= max)
                return v;
            const double k = max / length;
            return { v[0] * k, v[1] * k, v[2] * k };
        }

        // _rotation_vector(): the rotation vector of a rotation matrix.
        Vec3 rotationVector(const double (&r)[3][3])
        {
            const Vec3 axis = { r[2][1] - r[1][2], r[0][2] - r[2][0], r[1][0] - r[0][1] };
            const double sine = std::sqrt(dot(axis, axis)) / 2;
            const double angle = std::atan2(sine, (r[0][0] + r[1][1] + r[2][2] - 1) / 2);
            const double k = angle < 1e-6 ? 0.5 : angle / (2 * sine);
            return { k * axis[0], k * axis[1], k * axis[2] };
        }

        // The weight of the new value in a first-order lag with time constant tau, over dt; 1 = no lag.
        double lagWeight(double dt, double tau)
        {
            return tau > 0 ? -std::expm1(-dt / tau) : 1.0;
        }
    }

    double armSwing(double leftDegrees, double rightDegrees)
    {
        return std::clamp((leftDegrees - rightDegrees) / sArmSwingDegrees, -1.0, 1.0);
    }

    Drive makeDrive(const ThoraxMotion& motion, const std::array<Vec3, 3>& axes, const DriveScales& scales)
    {
        Drive drive{};
        for (std::size_t i = 0; i < 3; ++i)
        {
            const double upright = i == 1 ? -sGravity : 0.0;
            const double gravity = -sGravity * axes[i][2];
            drive[i] = (1 + scales.mSag) * (upright + scales.mGravity * (gravity - upright))
                - scales.mMotion * motion.mAcceleration[i];
            drive[3 + i] = scales.mMotion * motion.mSpin[i];
            drive[6 + i] = scales.mMotion * motion.mSpinAcceleration[i];
        }
        return drive;
    }

    DriveTracker::DriveTracker(double animation, double steps)
        : mAnimation(animation)
        , mSteps(steps)
    {
    }

    void DriveTracker::setSmoothing(double animation, double steps)
    {
        mAnimation = animation;
        mSteps = steps;
    }

    void DriveTracker::reset()
    {
        mHasPose = mHasVelocity = mHasSpin = false;
        mAcceleration = {};
        mBaseAcceleration = {};
        mSpinAcceleration = {};
    }

    ThoraxMotion DriveTracker::track(double dt, const Vec3& base, const Vec3& offset, const std::array<Vec3, 3>& axes)
    {
        if (mHasPose && dt > 0)
        {
            const double animationLag = lagWeight(dt, mAnimation);
            const double stepLag = lagWeight(dt, mSteps);
            Vec3 velocity, baseVelocity;
            for (std::size_t i = 0; i < 3; ++i)
            {
                velocity[i] = (offset[i] - mOffset[i]) / dt;
                baseVelocity[i] = (base[i] - mBase[i]) / dt;
            }
            if (mHasVelocity)
                for (std::size_t i = 0; i < 3; ++i)
                {
                    mAcceleration[i] += ((velocity[i] - mVelocity[i]) / dt - mAcceleration[i]) * animationLag;
                    // The base's velocity is lagged before it is differentiated, and its acceleration again: a move
                    // made in one frame becomes a push spread over about two time constants.
                    const double smoothed = mBaseVelocity[i] + (baseVelocity[i] - mBaseVelocity[i]) * stepLag;
                    mBaseAcceleration[i] += ((smoothed - mBaseVelocity[i]) / dt - mBaseAcceleration[i]) * stepLag;
                    mBaseVelocity[i] = smoothed;
                }
            else
                mBaseVelocity = baseVelocity;
            mVelocity = velocity;
            mHasVelocity = true;

            // The turn since the previous pose, seen from the body: the rotation vector of R_previous^T R
            // (_relative() and _rotation_vector() in drive.py).
            double turn[3][3];
            for (std::size_t i = 0; i < 3; ++i)
                for (std::size_t j = 0; j < 3; ++j)
                    turn[i][j] = dot(mAxes[i], axes[j]);
            const Vec3 angle = rotationVector(turn);
            Vec3 spin;
            for (std::size_t i = 0; i < 3; ++i)
                spin[i] = angle[i] / dt;
            if (mHasSpin)
                for (std::size_t i = 0; i < 3; ++i)
                    mSpinAcceleration[i] += ((spin[i] - mSpin[i]) / dt - mSpinAcceleration[i]) * animationLag;
            mSpin = spin;
            mHasSpin = true;
        }
        mBase = base;
        mOffset = offset;
        mAxes = axes;
        mHasPose = true;

        Vec3 acceleration;
        for (std::size_t i = 0; i < 3; ++i)
            acceleration[i] = mAcceleration[i] + mBaseAcceleration[i];
        acceleration = clampLength(acceleration, sMaxAcceleration);
        ThoraxMotion motion;
        for (std::size_t i = 0; i < 3; ++i)
            motion.mAcceleration[i] = dot(acceleration, axes[i]);
        motion.mSpin = clampLength(mSpin, sMaxSpin);
        motion.mSpinAcceleration = clampLength(mSpinAcceleration, sMaxSpinAcceleration);
        return motion;
    }

    Drive DriveTracker::update(double dt, const Vec3& origin, const std::array<Vec3, 3>& axes)
    {
        return makeDrive(track(dt, Vec3{}, origin, axes), axes);
    }
}
