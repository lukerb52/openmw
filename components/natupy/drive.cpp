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
    }

    double armSwing(double leftDegrees, double rightDegrees)
    {
        return std::clamp((leftDegrees - rightDegrees) / sArmSwingDegrees, -1.0, 1.0);
    }

    DriveTracker::DriveTracker(double smoothing)
        : mSmoothing(smoothing)
    {
    }

    void DriveTracker::reset()
    {
        mHasPose = mHasVelocity = mHasSpin = false;
        mAcceleration = {};
        mSpinAcceleration = {};
    }

    Drive DriveTracker::update(double dt, const Vec3& origin, const std::array<Vec3, 3>& axes, const Vec3& gravity)
    {
        if (mHasPose && dt > 0)
        {
            const double smoothing = -std::expm1(-dt / mSmoothing);
            Vec3 velocity;
            for (std::size_t i = 0; i < 3; ++i)
                velocity[i] = (origin[i] - mOrigin[i]) / dt;
            if (mHasVelocity)
                for (std::size_t i = 0; i < 3; ++i)
                    mAcceleration[i] += ((velocity[i] - mVelocity[i]) / dt - mAcceleration[i]) * smoothing;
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
                    mSpinAcceleration[i] += ((spin[i] - mSpin[i]) / dt - mSpinAcceleration[i]) * smoothing;
            mSpin = spin;
            mHasSpin = true;
        }
        mOrigin = origin;
        mAxes = axes;
        mHasPose = true;

        // Specific force: gravity minus the acceleration, seen from the thorax.
        const Vec3 acceleration = clampLength(mAcceleration, sMaxAcceleration);
        const Vec3 force = { gravity[0] - acceleration[0], gravity[1] - acceleration[1], gravity[2] - acceleration[2] };
        const Vec3 spin = clampLength(mSpin, sMaxSpin);
        const Vec3 spinAcceleration = clampLength(mSpinAcceleration, sMaxSpinAcceleration);
        return { dot(force, axes[0]), dot(force, axes[1]), dot(force, axes[2]), spin[0], spin[1], spin[2],
            spinAcceleration[0], spinAcceleration[1], spinAcceleration[2] };
    }
}
