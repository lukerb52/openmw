// C++ port of NatuPy 0.1.0 (https://github.com/mino-minomushi/NatuPy), src/natupy/model.py.
// The operations follow the Python code one for one, in the same order, so the two agree to rounding.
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

#include "swaymodel.hpp"

#include <components/misc/strings/conversion.hpp>

#include <algorithm>
#include <cmath>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace NatuPy
{
    namespace
    {
        constexpr std::size_t sDof = 5;
        constexpr std::size_t sStraps = 12;
        constexpr double sMaxStep = 0.002; // s, longest integration step
        constexpr std::size_t sHistoryFeatures = 49;
        constexpr std::size_t sHistoryValues = 4 * sHistoryFeatures;
        constexpr std::size_t sOutputs = 3 * sPointCount;
        // Readout terms: z, arm, products of the bent z; then (not for 743.54 mL) arm |arm|, arm^2, velocity and force.
        constexpr std::size_t sReferenceTerms = sDof + 1 + sDof * (sDof + 1) / 2;
        constexpr std::size_t sFullTerms = sReferenceTerms + 2 + sDof + 3;
        constexpr std::size_t sMemoryTerms = 26;
        constexpr std::size_t sStateTerms = 28;

        // A minimal JSON reader: the data files only hold objects, arrays, numbers and plain strings.
        struct Json
        {
            enum class Type
            {
                Null,
                Bool,
                Number,
                String,
                Array,
                Object,
            };
            Type mType = Type::Null;
            double mNumber = 0.0;
            std::string mString;
            std::vector<Json> mItems; // array elements, or object values
            std::vector<std::string> mKeys; // object keys, parallel to mItems

            const Json* find(std::string_view key) const
            {
                if (mType == Type::Object)
                    for (std::size_t i = 0; i < mKeys.size(); ++i)
                        if (mKeys[i] == key)
                            return &mItems[i];
                return nullptr;
            }

            const Json& operator[](std::string_view key) const
            {
                if (const Json* value = find(key))
                    return *value;
                throw std::runtime_error("NatuPy data: missing \"" + std::string(key) + "\"");
            }

            const std::vector<Json>& array(std::size_t size) const
            {
                if (mType != Type::Array || mItems.size() != size)
                    throw std::runtime_error("NatuPy data: expected an array of " + std::to_string(size));
                return mItems;
            }

            double number() const
            {
                if (mType != Type::Number)
                    throw std::runtime_error("NatuPy data: expected a number");
                return mNumber;
            }

            template <std::size_t N>
            std::array<double, N> numbers() const
            {
                const std::vector<Json>& items = array(N);
                std::array<double, N> out{};
                for (std::size_t i = 0; i < N; ++i)
                    out[i] = items[i].number();
                return out;
            }

            std::vector<double> numbers(std::size_t size) const
            {
                const std::vector<Json>& items = array(size);
                std::vector<double> out(size);
                for (std::size_t i = 0; i < size; ++i)
                    out[i] = items[i].number();
                return out;
            }
        };

        class JsonParser
        {
        public:
            explicit JsonParser(std::string_view text)
                : mText(text)
            {
            }

            Json parse()
            {
                Json value = parseValue(0);
                skipSpace();
                if (mPos != mText.size())
                    fail("unexpected text after the data");
                return value;
            }

        private:
            std::string_view mText;
            std::size_t mPos = 0;

            [[noreturn]] void fail(const std::string& what) const
            {
                throw std::runtime_error("NatuPy data: " + what + " at offset " + std::to_string(mPos));
            }

            void skipSpace()
            {
                while (mPos < mText.size()
                    && (mText[mPos] == ' ' || mText[mPos] == '\n' || mText[mPos] == '\r' || mText[mPos] == '\t'))
                    ++mPos;
            }

            bool consume(char c)
            {
                skipSpace();
                if (mPos < mText.size() && mText[mPos] == c)
                {
                    ++mPos;
                    return true;
                }
                return false;
            }

            void expect(char c)
            {
                if (!consume(c))
                    fail(std::string("expected '") + c + "'");
            }

            Json parseValue(int depth)
            {
                if (depth > 32)
                    fail("nested too deeply");
                skipSpace();
                if (mPos >= mText.size())
                    fail("unexpected end");
                Json value;
                const char c = mText[mPos];
                if (c == '{')
                {
                    ++mPos;
                    value.mType = Json::Type::Object;
                    if (!consume('}'))
                    {
                        do
                        {
                            skipSpace();
                            value.mKeys.push_back(parseString());
                            expect(':');
                            value.mItems.push_back(parseValue(depth + 1));
                        } while (consume(','));
                        expect('}');
                    }
                }
                else if (c == '[')
                {
                    ++mPos;
                    value.mType = Json::Type::Array;
                    if (!consume(']'))
                    {
                        do
                        {
                            value.mItems.push_back(parseValue(depth + 1));
                        } while (consume(','));
                        expect(']');
                    }
                }
                else if (c == '"')
                {
                    value.mType = Json::Type::String;
                    value.mString = parseString();
                }
                else if (mText.substr(mPos, 4) == "true" || mText.substr(mPos, 5) == "false")
                {
                    value.mType = Json::Type::Bool;
                    value.mNumber = c == 't' ? 1.0 : 0.0;
                    mPos += c == 't' ? 4 : 5;
                }
                else if (mText.substr(mPos, 4) == "null")
                    mPos += 4;
                else
                {
                    value.mType = Json::Type::Number;
                    value.mNumber = parseNumber();
                }
                return value;
            }

            std::string parseString()
            {
                if (mPos >= mText.size() || mText[mPos] != '"')
                    fail("expected a string");
                ++mPos;
                std::string out;
                while (true)
                {
                    if (mPos >= mText.size())
                        fail("unterminated string");
                    const char c = mText[mPos++];
                    if (c == '"')
                        return out;
                    if (c != '\\')
                    {
                        out += c;
                        continue;
                    }
                    if (mPos >= mText.size())
                        fail("unterminated string");
                    switch (const char e = mText[mPos++])
                    {
                        case '"':
                        case '\\':
                        case '/':
                            out += e;
                            break;
                        case 'n':
                            out += '\n';
                            break;
                        case 't':
                            out += '\t';
                            break;
                        default:
                            fail("unsupported escape in a string");
                    }
                }
            }

            double parseNumber()
            {
                const std::size_t start = mPos;
                while (mPos < mText.size()
                    && ((mText[mPos] >= '0' && mText[mPos] <= '9') || mText[mPos] == '-' || mText[mPos] == '+'
                        || mText[mPos] == '.' || mText[mPos] == 'e' || mText[mPos] == 'E'))
                    ++mPos;
                if (mPos == start)
                    fail("expected a value");
                // A copy, so the istringstream fallback of toNumeric stops at the end of the number.
                const std::optional<double> number
                    = Misc::StringUtils::toNumeric<double>(std::string(mText.substr(start, mPos - start)));
                if (!number || !std::isfinite(*number))
                    fail("bad number");
                return *number;
            }
        };

        double dot(const double* a, const double* b, std::size_t n)
        {
            double sum = 0.0;
            for (std::size_t i = 0; i < n; ++i)
                sum += a[i] * b[i];
            return sum;
        }

        Vec3 cross(const Vec3& a, const Vec3& b)
        {
            return { a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0] };
        }

        // Smooth limiter: x for small x, +-1 for large x.
        double saturate(double x)
        {
            return x / std::sqrt(1.0 + x * x);
        }

        // Smooth max(x, 0) with corner width w.
        double hinge(double x, double w)
        {
            return 0.5 * (x + std::sqrt(x * x + w * w));
        }

        double hingeSlope(double x, double w)
        {
            return 0.5 * (1.0 + x / std::sqrt(x * x + w * w));
        }

        // First-order lag, exact for an input that is linear from u0 to u1 during dt.
        template <class Values>
        void lag(Values& y, const Values& u0, const Values& u1, double dt, double tau)
        {
            const double q = dt / tau;
            const double e = std::exp(-q);
            const double m = -std::expm1(-q) / q;
            for (std::size_t i = 0; i < y.size(); ++i)
                y[i] = e * y[i] + (m - e) * u0[i] + (1.0 - m) * u1[i];
        }
    }

    struct Strap
    {
        std::array<double, sDof> mDirection;
        double mSlack;
        double mDamping;
    };

    struct Point
    {
        Vec3 mRest;
        std::array<std::vector<double>, 3> mWeights;
        double mLimit;
    };

    // Extra output terms that exist only for 400 mL with a bra (identified in an earlier stage).
    struct Readout400
    {
        std::array<double, 3> mTau;
        double mLevel;
        double mArmWeight;
        std::vector<std::array<double, sMemoryTerms>> mMemoryWeights;
        std::vector<std::array<double, sStateTerms>> mStateWeights;
        std::array<double, sPointCount> mVertical;
        double mVerticalLevel;
        double mSoften;
    };

    struct Coefficients
    {
        double mVolumeMl = 0.0;
        // This volume (743.54 mL) was identified without velocity and force terms in the readout.
        bool mReference = false;

        Vec3 mCenter;
        std::array<Vec3, sDof> mForce;
        std::array<Vec3, sDof> mSpin;
        std::array<std::array<double, 6>, sDof> mSpinSquared;
        std::array<double, sDof> mArm;
        double mCorner;
        std::array<std::array<double, sDof>, sDof> mStiffness;
        std::array<std::array<double, sDof>, sDof> mDamping;
        std::array<Strap, sStraps> mStraps;
        double mStopRadius;
        double mStopStiffness;

        double mBendLimit;
        std::array<Point, sPointCount> mPoints;

        double mCapMm;
        std::vector<std::array<double, sHistoryValues>> mHistoryWeights;

        std::optional<Readout400> mReadout400;
    };

    std::shared_ptr<const Coefficients> parseCoefficients(std::string_view text)
    {
        const Json json = JsonParser(text).parse();
        auto c = std::make_shared<Coefficients>();
        c->mVolumeMl = json["volume_ml"].number();

        const Json& dynamics = json["dynamics"];
        c->mCenter = dynamics["center"].numbers<3>();
        for (std::size_t k = 0; k < sDof; ++k)
        {
            c->mForce[k] = dynamics["force"].array(sDof)[k].numbers<3>();
            c->mSpin[k] = dynamics["spin"].array(sDof)[k].numbers<3>();
            c->mSpinSquared[k] = dynamics["spin_squared"].array(sDof)[k].numbers<6>();
            c->mStiffness[k] = dynamics["stiffness"].array(sDof)[k].numbers<sDof>();
            c->mDamping[k] = dynamics["damping"].array(sDof)[k].numbers<sDof>();
        }
        c->mArm = dynamics["arm"].numbers<sDof>();
        c->mCorner = dynamics["corner"].number();
        const std::vector<Json>& straps = dynamics["straps"].array(sStraps);
        for (std::size_t s = 0; s < sStraps; ++s)
            c->mStraps[s] = { straps[s]["direction"].numbers<sDof>(), straps[s]["slack"].number(),
                straps[s]["damping"].number() };
        c->mStopRadius = dynamics["stop"]["radius"].number();
        c->mStopStiffness = dynamics["stop"]["stiffness"].number();

        const Json& readout = json["readout"];
        c->mBendLimit = readout["bend_limit"].number();
        const Json& firstWeights = readout["points"][sPoints[0]]["weights"].array(3)[0];
        if (firstWeights.mType != Json::Type::Array)
            throw std::runtime_error("NatuPy data: expected readout weights");
        const std::size_t terms = firstWeights.mItems.size();
        if (terms != sReferenceTerms && terms != sFullTerms)
            throw std::runtime_error("NatuPy data: unexpected number of readout terms " + std::to_string(terms));
        c->mReference = terms == sReferenceTerms;
        if (c->mReference != (c->mVolumeMl == 743.54))
            throw std::runtime_error("NatuPy data: readout terms do not match the volume");
        for (std::size_t p = 0; p < sPointCount; ++p)
        {
            const Json& point = readout["points"][sPoints[p]];
            c->mPoints[p].mRest = point["rest"].numbers<3>();
            for (std::size_t a = 0; a < 3; ++a)
                c->mPoints[p].mWeights[a] = point["weights"].array(3)[a].numbers(terms);
            c->mPoints[p].mLimit = point["limit"].number();
        }

        const Json& history = json["history"];
        c->mCapMm = history["cap_mm"].number();
        const std::vector<Json>& rows = history["weights"].array(sOutputs);
        c->mHistoryWeights.resize(sOutputs);
        for (std::size_t o = 0; o < sOutputs; ++o)
            c->mHistoryWeights[o] = rows[o].numbers<sHistoryValues>();

        if (const Json* extra = json.find("readout400"))
        {
            Readout400& r = c->mReadout400.emplace();
            const Json& memory = (*extra)["memory"];
            r.mTau = memory["tau"].numbers<3>();
            r.mLevel = memory["level"].number();
            r.mArmWeight = memory["arm_weight"].number();
            const std::vector<Json>& memoryRows = (*extra)["memory_weights"].array(sOutputs);
            const std::vector<Json>& stateRows = (*extra)["state_weights"].array(sOutputs);
            for (std::size_t o = 0; o < sOutputs; ++o)
            {
                r.mMemoryWeights.push_back(memoryRows[o].numbers<sMemoryTerms>());
                r.mStateWeights.push_back(stateRows[o].numbers<sStateTerms>());
            }
            r.mVertical = (*extra)["vertical"].numbers<sPointCount>();
            r.mVerticalLevel = (*extra)["vertical_level"].number();
            r.mSoften = (*extra)["vertical_soften"].number();
        }
        return c;
    }

    std::size_t nearestVolume(double volumeMl)
    {
        std::size_t best = 0;
        for (std::size_t i = 1; i < sVolumeCount; ++i)
            if (std::abs(sVolumesMl[i] - volumeMl) < std::abs(sVolumesMl[best] - volumeMl))
                best = i;
        return best;
    }

    std::array<Vec3, sPointCount> restPositions(const Coefficients& coefficients)
    {
        std::array<Vec3, sPointCount> out;
        for (std::size_t p = 0; p < sPointCount; ++p)
            out[p] = coefficients.mPoints[p].mRest;
        return out;
    }

    struct SwayState
    {
        // Five coupled oscillators with twelve one-sided straps, stepped semi-implicitly.
        struct TunedStrap
        {
            std::array<double, sDof> mDirection;
            double mSlack;
            double mDamping;
            double mPreload;
        };
        std::array<std::array<double, sDof>, sDof> mStiffness{};
        std::array<std::array<double, sDof>, sDof> mDamping{};
        std::array<TunedStrap, sStraps> mStraps{};
        std::array<double, sDof> mZ{};
        std::array<double, sDof> mV{};

        // History: 49 input features through three single lags and one triple lag.
        bool mHistoryStarted = false;
        std::array<std::array<double, sHistoryFeatures>, 3> mSingle{};
        std::array<std::array<double, sHistoryFeatures>, 3> mTriple{};
        std::array<double, sHistoryFeatures> mLastFeatures{};

        // Readout400 memory.
        bool mExtraStarted = false;
        double mEnergy = 0.0;
        std::array<std::array<double, 7>, 3> mLags{};
        std::array<double, 7> mLastX{};
        double mLastEnergy = 0.0;

        Vec3 mForce{};
        bool mHasLast = false;
        Drive mLastDrive{};
        double mLastArm = 0.0;
    };

    SwayModel::SwayModel(std::shared_ptr<const Coefficients> coefficients, bool left, double softness, double damping)
        : mCoefficients(std::move(coefficients))
        , mLeft(left)
    {
        if (!mCoefficients)
            throw std::invalid_argument("NatuPy: no coefficients");
        const double sign = mLeft ? 1.0 : -1.0;
        for (std::size_t p = 0; p < sPointCount; ++p)
        {
            const Vec3& rest = mCoefficients->mPoints[p].mRest;
            mRest[p] = { sign * rest[0], rest[1], rest[2] };
        }
        mSoftness = std::clamp(softness, sMinSoftness, sMaxSoftness);
        mDamping = std::clamp(damping, sMinDamping, sMaxDamping);
        reset();
    }

    SwayModel::~SwayModel() = default;

    double SwayModel::volumeMl() const
    {
        return mCoefficients->mVolumeMl;
    }

    void SwayModel::tune(double softness, double damping)
    {
        if (!std::isfinite(softness) || !std::isfinite(damping))
            return;
        mSoftness = std::clamp(softness, sMinSoftness, sMaxSoftness);
        mDamping = std::clamp(damping, sMinDamping, sMaxDamping);
        // Divide the stiffness of tissue and straps by softness, and scale all damping.
        const Coefficients& c = *mCoefficients;
        const double k = 1 / std::sqrt(mSoftness);
        for (std::size_t i = 0; i < sDof; ++i)
            for (std::size_t j = 0; j < sDof; ++j)
            {
                mState->mStiffness[i][j] = c.mStiffness[i][j] / mSoftness;
                mState->mDamping[i][j] = c.mDamping[i][j] * mDamping;
            }
        for (std::size_t s = 0; s < sStraps; ++s)
        {
            SwayState::TunedStrap& strap = mState->mStraps[s];
            for (std::size_t i = 0; i < sDof; ++i)
                strap.mDirection[i] = c.mStraps[s].mDirection[i] * k;
            strap.mSlack = c.mStraps[s].mSlack;
            strap.mDamping = c.mStraps[s].mDamping * mDamping;
            strap.mPreload = hinge(-c.mStraps[s].mSlack, c.mCorner);
        }
    }

    void SwayModel::reset()
    {
        mState = std::make_unique<SwayState>();
        tune(mSoftness, mDamping);
        mOut = {};
    }

    namespace
    {
        std::array<double, sHistoryFeatures> features(const Drive& d, double p)
        {
            const double a = saturate(d[0] / 5), b = saturate((d[1] + sGravity) / 5), c = saturate(d[2] / 5);
            const double u = saturate(d[3] / 2.5), v = saturate(d[4] / 2.5), w = saturate(d[5] / 2.5);
            const double x = saturate(d[6] / 25), y = saturate(d[7] / 25), z = saturate(d[8] / 25);
            return { a, b, c, p, p * std::abs(p), p * p, b * std::abs(b), a * a, c * c, b * p, u, v, w, x, y, z, v * v,
                v * w, u * v, u * u, w * w, y * y, y * v, v * p, y * p, u * p, w * p, v * a, v * b, v * c, y * a, y * b,
                y * c, std::abs(v) * v, std::abs(y) * y, y * z, v * z, y * w, x * v, v * v * v, v * v * y, y * y * v,
                b * b, b * c, a * c, a * b, p * a, p * c, p * y * y };
        }

        Vec3 forceAtRest(const Coefficients& c, const Drive& d)
        {
            const Vec3& r = c.mCenter;
            const Vec3 w = { d[3], d[4], d[5] };
            const Vec3 euler = cross({ d[6], d[7], d[8] }, r);
            const Vec3 centrifugal = cross(w, cross(w, r));
            Vec3 out;
            for (std::size_t i = 0; i < 3; ++i)
                out[i] = d[i] - euler[i] - centrifugal[i] + (i == 1 ? sGravity : 0.0);
            return out;
        }

        // Gaussian elimination without pivoting (m is positive definite). Overwrites its arguments.
        std::array<double, sDof> solve(std::array<std::array<double, sDof>, sDof>& m, std::array<double, sDof>& y)
        {
            for (std::size_t k = 0; k < sDof; ++k)
                for (std::size_t j = k + 1; j < sDof; ++j)
                {
                    const double q = m[j][k] / m[k][k];
                    for (std::size_t i = k; i < sDof; ++i)
                        m[j][i] -= q * m[k][i];
                    y[j] -= q * y[k];
                }
            std::array<double, sDof> x{};
            for (std::size_t k = sDof; k-- > 0;)
            {
                double sum = 0.0;
                for (std::size_t j = k + 1; j < sDof; ++j)
                    sum += m[k][j] * x[j];
                x[k] = (y[k] - sum) / m[k][k];
            }
            return x;
        }
    }

    namespace
    {
        void substep(const Coefficients& c, SwayState& s, double h, const Drive& drive, double arm)
        {
            const std::array<double, sDof>& z = s.mZ;
            const std::array<double, sDof>& v = s.mV;
            const Vec3 f = { drive[0], drive[1], drive[2] };
            const Vec3 w = { drive[3], drive[4], drive[5] };
            const Vec3 a = { drive[6], drive[7], drive[8] };
            // Specific force at the moving centre of the tissue; zero when standing still.
            Vec3 r, rv;
            for (std::size_t i = 0; i < 3; ++i)
            {
                double sum = 0.0, sumV = 0.0;
                for (std::size_t k = 0; k < sDof; ++k)
                {
                    sum += c.mForce[k][i] * z[k];
                    sumV += c.mForce[k][i] * v[k];
                }
                r[i] = c.mCenter[i] + sum;
                rv[i] = sumV;
            }
            const Vec3 euler = cross(a, r), centrifugal = cross(w, cross(w, r)), coriolis = cross(w, rv);
            Vec3 u;
            for (std::size_t i = 0; i < 3; ++i)
                u[i] = f[i] - euler[i] - centrifugal[i] - 2 * coriolis[i];
            u[1] += sGravity;
            const std::array<double, 6> ww = { w[0] * w[0], w[1] * w[1], w[2] * w[2], w[0] * w[1], w[1] * w[2],
                w[0] * w[2] };
            std::array<double, sDof> g;
            for (std::size_t k = 0; k < sDof; ++k)
            {
                double sum = 0.0;
                for (std::size_t i = 0; i < 3; ++i)
                    sum += c.mForce[k][i] * u[i] + c.mSpin[k][i] * a[i];
                g[k] = c.mArm[k] * arm + dot(c.mSpinSquared[k].data(), ww.data(), 6) + sum
                    - dot(s.mStiffness[k].data(), z.data(), sDof);
            }
            std::array<std::array<double, sDof>, sDof> m;
            for (std::size_t k = 0; k < sDof; ++k)
                for (std::size_t j = 0; j < sDof; ++j)
                    m[k][j] = (k == j ? 1.0 : 0.0) + h * s.mDamping[k][j];
            for (const SwayState::TunedStrap& strap : s.mStraps)
            {
                const double stretch = dot(strap.mDirection.data(), z.data(), sDof) - strap.mSlack;
                const double tension = hinge(stretch, c.mCorner) - strap.mPreload;
                const double hd = h * strap.mDamping * hingeSlope(stretch, c.mCorner);
                for (std::size_t k = 0; k < sDof; ++k)
                {
                    g[k] -= strap.mDirection[k] * tension;
                    for (std::size_t j = 0; j < sDof; ++j)
                        m[k][j] += hd * strap.mDirection[k] * strap.mDirection[j];
                }
            }
            const double size = std::sqrt(dot(z.data(), z.data(), sDof));
            if (size > c.mStopRadius)
                for (std::size_t k = 0; k < sDof; ++k)
                    g[k] -= c.mStopStiffness * (size - c.mStopRadius) / size * z[k];
            std::array<double, sDof> y;
            for (std::size_t k = 0; k < sDof; ++k)
                y[k] = v[k] + h * g[k];
            s.mV = solve(m, y);
            for (std::size_t k = 0; k < sDof; ++k)
                s.mZ[k] = z[k] + h * s.mV[k];
        }

        void stepDynamics(const Coefficients& c, SwayState& s, double dt, const Drive& d0, const Drive& d1, double a0,
            double a1)
        {
            const int n = std::max(1, static_cast<int>(std::ceil(dt / sMaxStep - 1e-9)));
            for (int i = 0; i < n; ++i)
            {
                const double q = (i + 0.5) / n;
                Drive drive;
                for (std::size_t j = 0; j < drive.size(); ++j)
                    drive[j] = d0[j] + (d1[j] - d0[j]) * q;
                substep(c, s, dt / n, drive, a0 + (a1 - a0) * q);
            }
        }

        std::array<double, sHistoryValues> stepHistory(SwayState& s, double dt, const Drive& d, double p)
        {
            static constexpr std::array<double, 3> sLags = { 0.018, 0.075, 0.24 };
            static constexpr double sCascade = 0.030;
            const std::array<double, sHistoryFeatures> f = features(d, p);
            if (!s.mHistoryStarted)
            {
                s.mSingle = { f, f, f };
                s.mTriple = { f, f, f };
                s.mHistoryStarted = true;
            }
            else
            {
                for (std::size_t i = 0; i < 3; ++i)
                    lag(s.mSingle[i], s.mLastFeatures, f, dt, sLags[i]);
                std::array<double, sHistoryFeatures> before = s.mLastFeatures;
                std::array<double, sHistoryFeatures> now = f;
                for (std::array<double, sHistoryFeatures>& stage : s.mTriple)
                {
                    const std::array<double, sHistoryFeatures> old = stage;
                    lag(stage, before, now, dt, sCascade);
                    now = stage;
                    before = old;
                }
            }
            s.mLastFeatures = f;
            std::array<double, sHistoryValues> out;
            for (std::size_t i = 0; i < 3; ++i)
                std::copy(s.mSingle[i].begin(), s.mSingle[i].end(), out.begin() + i * sHistoryFeatures);
            std::copy(s.mTriple[2].begin(), s.mTriple[2].end(), out.begin() + 3 * sHistoryFeatures);
            return out;
        }

        void stepReadout400(const Readout400& r, SwayState& s, double dt, const Drive& d, double p,
            std::array<double, sOutputs>& xyz)
        {
            static constexpr double sEnergyLag = 0.13;
            const std::array<double, 7> x = { p, d[0], d[1] + sGravity, d[2], d[6] * 0.1, d[7] * 0.1, d[8] * 0.1 };
            const double energy = dot(x.data() + 1, x.data() + 1, 6) + r.mArmWeight * p * p;
            if (!s.mExtraStarted)
            {
                s.mEnergy = energy;
                s.mLags = { x, x, x };
                s.mExtraStarted = true;
            }
            else
            {
                std::array<double, 1> e = { s.mEnergy };
                lag(e, std::array<double, 1>{ s.mLastEnergy }, std::array<double, 1>{ energy }, dt, sEnergyLag);
                s.mEnergy = e[0];
                for (std::size_t i = 0; i < 3; ++i)
                    lag(s.mLags[i], s.mLastX, x, dt, r.mTau[i]);
            }
            s.mLastX = x;
            s.mLastEnergy = energy;
            const double q = s.mEnergy;
            const std::array<double, 7>& a = s.mLags[0];
            const std::array<double, 7>& b = s.mLags[1];
            const std::array<double, 7>& c = s.mLags[2];

            // 1. Arm swing and slow inputs, faded out for vigorous motion.
            const double gate = 1 / (1 + std::max(0.0, q) / (r.mLevel * r.mLevel));
            const std::array<double, 4> arm = { a[0], b[0], c[0], p - a[0] };
            std::array<double, sMemoryTerms> f;
            std::size_t n = 0;
            for (double t : arm)
                f[n++] = t;
            for (const std::array<double, 7>& lagged : s.mLags)
                f[n++] = lagged[0] * std::abs(lagged[0]);
            for (const std::array<double, 7>& lagged : s.mLags)
                f[n++] = lagged[0] * lagged[0];
            for (double t : arm)
                f[n++] = gate * t;
            for (const std::array<double, 7>* lagged : { &a, &b })
                for (std::size_t i = 1; i < 7; ++i)
                    f[n++] = gate * (*lagged)[i] * 0.1;
            std::array<double, sOutputs> out;
            for (std::size_t o = 0; o < sOutputs; ++o)
                out[o] = xyz[o] + 0.001 * dot(f.data(), r.mMemoryWeights[o].data(), sMemoryTerms);

            // 2. For gentle motion the vertical response becomes a scaled copy of the base model.
            const double level = std::max(0.0, q) / (r.mVerticalLevel * r.mVerticalLevel);
            const double weight = 1 / (1 + level * level);
            for (std::size_t i = 0; i < sPointCount; ++i)
            {
                const std::size_t k = 3 * i + 1;
                out[k] += weight * ((1 + r.mVertical[i]) * xyz[k] - out[k]);
            }

            // 3. State-dependent terms.
            std::array<double, sStateTerms> g;
            n = 0;
            for (double t : s.mZ)
                g[n++] = saturate(t / 0.009);
            for (double t : s.mV)
                g[n++] = saturate(t / 0.28);
            for (double t : { p, a[0], b[0], c[0], std::abs(p) * p, p * p })
                g[n++] = t;
            for (const std::array<double, 7>* lagged : { &a, &b })
                for (std::size_t i = 1; i < 7; ++i)
                    g[n++] = 0.1 * (*lagged)[i];
            for (std::size_t o = 0; o < sOutputs; ++o)
                out[o] = out[o] + 0.001 * dot(r.mStateWeights[o].data(), g.data(), sStateTerms);
            const double ratio = 1 - r.mSoften / (1 + (q / 16) * (q / 16));
            for (std::size_t o = 0; o < sOutputs; ++o)
                xyz[o] = o % 3 == 1 ? out[o] * ratio : out[o];
        }

        std::array<double, sOutputs> read(const Coefficients& c, const SwayState& s, double p)
        {
            std::array<double, sFullTerms> f;
            std::size_t n = 0;
            for (double t : s.mZ)
                f[n++] = t;
            f[n++] = p;
            std::array<double, sDof> bent;
            for (std::size_t i = 0; i < sDof; ++i)
            {
                const double q = s.mZ[i] / c.mBendLimit;
                bent[i] = s.mZ[i] / std::sqrt(1 + q * q);
            }
            for (std::size_t i = 0; i < sDof; ++i)
                for (std::size_t j = i; j < sDof; ++j)
                    f[n++] = bent[i] * bent[j];
            if (!c.mReference)
            {
                f[n++] = p * std::abs(p);
                f[n++] = p * p;
                for (double t : s.mV)
                    f[n++] = t / std::sqrt(1 + (t / 0.9) * (t / 0.9));
                for (double t : s.mForce)
                    f[n++] = t / std::sqrt(1 + (t / 23) * (t / 23));
            }
            std::array<double, sOutputs> out;
            for (std::size_t i = 0; i < sPointCount; ++i)
            {
                const Point& point = c.mPoints[i];
                Vec3 d;
                for (std::size_t a = 0; a < 3; ++a)
                    d[a] = dot(f.data(), point.mWeights[a].data(), n);
                const double size = std::sqrt(dot(d.data(), d.data(), 3));
                const double cap = point.mLimit;
                if (size > cap) // smooth safety limit, never more than 1.5 * cap
                    for (double& t : d)
                        t = t * (cap + 0.5 * cap * (1 - std::exp(-(size - cap) / (0.5 * cap)))) / size;
                for (std::size_t a = 0; a < 3; ++a)
                    out[3 * i + a] = d[a];
            }
            return out;
        }
    }

    const std::array<Vec3, sPointCount>& SwayModel::step(double dt, const Drive& drive, double arm)
    {
        if (!(dt > 0) || !std::isfinite(dt) || !std::isfinite(arm)
            || !std::all_of(drive.begin(), drive.end(), [](double x) { return std::isfinite(x); }))
            return mOut;
        const Coefficients& c = *mCoefficients;
        SwayState& s = *mState;
        Drive d = drive;
        double p = std::clamp(arm, -1.0, 1.0);
        if (!mLeft)
        {
            d = { -d[0], d[1], d[2], d[3], -d[4], -d[5], d[6], -d[7], -d[8] };
            p = -p;
        }
        if (s.mHasLast)
        {
            stepDynamics(c, s, dt, s.mLastDrive, d, s.mLastArm, p);
            if (!c.mReference)
                lag(s.mForce, forceAtRest(c, s.mLastDrive), forceAtRest(c, d), dt, 0.015);
        }
        s.mHasLast = true;
        s.mLastDrive = d;
        s.mLastArm = p;
        std::array<double, sOutputs> out = read(c, s, p);
        if (c.mReadout400)
            stepReadout400(*c.mReadout400, s, dt, d, p, out);
        const std::array<double, sHistoryValues> history = stepHistory(s, dt, d, p);
        const double cap = c.mCapMm;
        for (std::size_t o = 0; o < sOutputs; ++o)
            out[o] = out[o]
                + 0.001 * std::clamp(dot(c.mHistoryWeights[o].data(), history.data(), sHistoryValues), -cap, cap);
        const double sign = mLeft ? 1.0 : -1.0;
        for (std::size_t i = 0; i < sPointCount; ++i)
            mOut[i] = { sign * out[3 * i], out[3 * i + 1], out[3 * i + 2] };
        return mOut;
    }
}
