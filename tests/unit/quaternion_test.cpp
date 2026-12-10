#include <gtest/gtest.h>

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <ostream>
#include <random>
#include <string>
#include <vector>

#include "fdyn/quaternion.hpp"

// Conventions under test (see fdyn/quaternion.hpp):
//   - Hamilton product; Quaternion = Eigen::Quaterniond, constructed as (w, x, y, z).
//   - q_nb rotates body -> navigation; omega is body rate relative to navigation, in the body frame.
//   - QuaternionDerivative is a Vector4d in (w, x, y, z) order. Index it with d(0)..d(3);

namespace fdyn {
namespace {

constexpr double kTol = 1e-12;
constexpr double kPi = 3.14159265358979323846;

// ---------- Helpers ----------

Quaternion RandomUnitQuat(std::mt19937& rng) {
    std::normal_distribution<double> dist(0.0, 1.0);
    Eigen::Vector4d vec;
    for (int i = 0; i < 4; i++) {
        vec(i) = dist(rng);
    }
    Quaternion q(vec(0), vec(1), vec(2), vec(3));  // (w, x, y, z); order is arbitrary for i.i.d. samples
    q.normalize();
    return q;
}

Eigen::Vector3d RandomVec3(std::mt19937& rng) {
    std::normal_distribution<double> dist(0.0, 1.0);
    Eigen::Vector3d vec;
    for (int i = 0; i < 3; i++) {
        vec(i) = dist(rng);
    }
    return vec;
}

// Cross-product matrix [w]x.
Eigen::Matrix3d Skew(const Eigen::Vector3d& w) {
    Eigen::Matrix3d m;
    m <<   0.0, -w.z(),  w.y(),
         w.z(),    0.0, -w.x(),
        -w.y(),  w.x(),    0.0;
    return m;
}

// Fixture data for the parameterized rotation tests.
struct RotationCase {
    Quaternion q;
    Eigen::Vector3d v;
};

// Lets gtest print the case that failed, instead of a raw byte dump.
[[maybe_unused]] void PrintTo(const RotationCase& c, std::ostream* os) {
    *os << "q(w,x,y,z)=(" << c.q.w() << ", " << c.q.x() << ", " << c.q.y() << ", " << c.q.z()
        << "), v=(" << c.v.transpose() << ")";
}

// Runs at static-init time (via ValuesIn), so it uses only local state and a fixed seed.
std::vector<RotationCase> RotationCases() {
    std::vector<RotationCase> cases;
    const Eigen::Vector3d generic(1.8, -2.4, 3.3);
    const Eigen::Vector3d diagonal(1.0, 1.0, 1.0);
    const Eigen::Vector3d tilted(2.4, 1.9, 3.2);

    // Special attitudes against a generic vector.
    cases.push_back({Quaternion::Identity(), generic});
    cases.push_back({Quaternion(Eigen::AngleAxisd(kPi, Eigen::Vector3d::UnitX())), generic});
    cases.push_back({Quaternion(Eigen::AngleAxisd(kPi, Eigen::Vector3d::UnitY())), generic});
    cases.push_back({Quaternion(Eigen::AngleAxisd(kPi, Eigen::Vector3d::UnitZ())), generic});
    cases.push_back({Quaternion(Eigen::AngleAxisd(kPi, diagonal.normalized())), generic});
    cases.push_back({Quaternion(Eigen::AngleAxisd(2.0 * kPi / 3.0, diagonal.normalized())), generic});
    cases.push_back({Quaternion(Eigen::AngleAxisd(1e-9, tilted.normalized())), generic});  // tiny angle
    cases.push_back({Quaternion(Eigen::AngleAxisd(kPi / 2.0, Eigen::Vector3d::UnitZ())),
                     Eigen::Vector3d(1.0, 0.0, 0.0)});

    // Random attitudes with random vectors (separate statements keep the draw order explicit).
    std::mt19937 rng(12345);
    for (int i = 0; i < 20; ++i) {
        const Quaternion q = RandomUnitQuat(rng);
        const Eigen::Vector3d v = RandomVec3(rng);
        cases.push_back({q, v});
    }

    // Vector edge cases against one random attitude: zero, large, tiny.
    const Quaternion q = RandomUnitQuat(rng);
    const Eigen::Vector3d r = RandomVec3(rng);
    cases.push_back({q, Eigen::Vector3d::Zero()});
    cases.push_back({q, 1e3 * r});
    cases.push_back({q, 1e-6 * r});

    // Negated quaternion (w < 0 branch, double cover).
    cases.push_back({Quaternion(-q.w(), -q.x(), -q.y(), -q.z()), generic});
    return cases;
}

struct AxisCase {
    int axis;     // 0 = x, 1 = y, 2 = z
    double sign;  // +1 or -1
};

[[maybe_unused]] void PrintTo(const AxisCase& c, std::ostream* os) {
    static const std::array<char, 3> kNames = {'x','y','z'};
    *os << (c.sign > 0 ? "+" : "-") << kNames[static_cast<std::size_t>(c.axis)] << " axis";
}

std::string AxisCaseName(const ::testing::TestParamInfo<AxisCase>& info) {
    static const std::array<char, 3> kNames = {'X','Y','Z'};
    return std::string(info.param.sign > 0 ? "Plus" : "Minus") + kNames[static_cast<std::size_t>(info.param.axis)];
}

}  // namespace

// ---------- Rotation: convention pins ----------

TEST(QuaternionRotationTest, IdentityQuaternionBodyToNavigation) {
    const Quaternion q = Quaternion::Identity();
    const Eigen::Vector3d v(1.8, 2.4, 3.3);
    EXPECT_LT((rotate_body_to_navigation(q, v) - v).norm(), kTol);
}

TEST(QuaternionRotationTest, IdentityQuaternionNavigationToBody) {
    const Quaternion q = Quaternion::Identity();
    const Eigen::Vector3d v(1.8, 2.4, 3.3);
    EXPECT_LT((rotate_navigation_to_body(q, v) - v).norm(), kTol);
}

TEST(QuaternionRotationTest, Positive90DegreeYawBodyToNavigation) {
    const Quaternion q(Eigen::AngleAxisd(kPi / 2.0, Eigen::Vector3d::UnitZ()));
    // Expected vectors are hand-derived literals
    EXPECT_LT((rotate_body_to_navigation(q, Eigen::Vector3d(1.0, 0.0, 0.0)) - Eigen::Vector3d(0.0, 1.0, 0.0)).norm(), kTol);
    EXPECT_LT((rotate_body_to_navigation(q, Eigen::Vector3d(0.0, 1.0, 0.0)) - Eigen::Vector3d(-1.0, 0.0, 0.0)).norm(), kTol);
    EXPECT_LT((rotate_body_to_navigation(q, Eigen::Vector3d(0.0, 0.0, 1.0)) - Eigen::Vector3d(0.0, 0.0, 1.0)).norm(), kTol);
}

TEST(QuaternionRotationTest, Positive90DegreeYawNavigationToBody) {
    const Quaternion q(Eigen::AngleAxisd(kPi / 2.0, Eigen::Vector3d::UnitZ()));
    // Same q. This pins that the second function is the inverse, not a copy of the first.
    EXPECT_LT((rotate_navigation_to_body(q, Eigen::Vector3d(1.0, 0.0, 0.0)) - Eigen::Vector3d(0.0, -1.0, 0.0)).norm(), kTol);
    EXPECT_LT((rotate_navigation_to_body(q, Eigen::Vector3d(0.0, 1.0, 0.0)) - Eigen::Vector3d(1.0, 0.0, 0.0)).norm(), kTol);
    EXPECT_LT((rotate_navigation_to_body(q, Eigen::Vector3d(0.0, 0.0, 1.0)) - Eigen::Vector3d(0.0, 0.0, 1.0)).norm(), kTol);
}

TEST(QuaternionRotationTest, CyclicPermutationAboutDiagonal) {
    // 120 deg about (1,1,1): body x -> nav y, body y -> nav z, body z -> nav x.
    // Exercises all nine matrix entries, which the yaw test cannot.
    // AngleAxis needs a unit axis, so normalize inline where it is used.
    const Quaternion q(Eigen::AngleAxisd(2.0 * kPi / 3.0, Eigen::Vector3d(1.0, 1.0, 1.0).normalized()));
    const Eigen::Vector3d ex(1.0, 0.0, 0.0);
    const Eigen::Vector3d ey(0.0, 1.0, 0.0);
    const Eigen::Vector3d ez(0.0, 0.0, 1.0);
    EXPECT_LT((rotate_body_to_navigation(q, ex) - ey).norm(), kTol);
    EXPECT_LT((rotate_body_to_navigation(q, ey) - ez).norm(), kTol);
    EXPECT_LT((rotate_body_to_navigation(q, ez) - ex).norm(), kTol);
    // And the inverse direction.
    EXPECT_LT((rotate_navigation_to_body(q, ey) - ex).norm(), kTol);
    EXPECT_LT((rotate_navigation_to_body(q, ez) - ey).norm(), kTol);
    EXPECT_LT((rotate_navigation_to_body(q, ex) - ez).norm(), kTol);
}


TEST(QuaternionRotationTest, RotationMatrixIsProperOrthogonal) {
    std::mt19937 rng(2024);
    for (int i = 0; i < 100; ++i) {
        const Eigen::Matrix3d m = RandomUnitQuat(rng).toRotationMatrix();
        EXPECT_LT((m.transpose() * m - Eigen::Matrix3d::Identity()).norm(), kTol);
        EXPECT_LT(std::abs(m.determinant() - 1.0), kTol);
    }
}

// ---------- Rotation: invariants (parameterized over RotationCases()) ----------

class QuaternionRotationParameterizedTest : public ::testing::TestWithParam<RotationCase> {};

TEST_P(QuaternionRotationParameterizedTest, BodyToNavigationPreservesVectorMagnitude) {
    const auto& [q, v_b] = GetParam();
    const double tol = kTol * std::max(1.0, v_b.norm());
    EXPECT_LT(std::abs(rotate_body_to_navigation(q, v_b).norm() - v_b.norm()), tol);
}

TEST_P(QuaternionRotationParameterizedTest, BodyToNavigationAndBackRecoversOriginalVector) {
    const auto& [q, v] = GetParam();
    const double tol = kTol * std::max(1.0, v.norm());
    EXPECT_LT((rotate_navigation_to_body(q, rotate_body_to_navigation(q, v)) - v).norm(), tol);
    EXPECT_LT((rotate_body_to_navigation(q, rotate_navigation_to_body(q, v)) - v).norm(), tol);
}

TEST_P(QuaternionRotationParameterizedTest, ConjugateEqualsInverseRotation) {
    const auto& [q, v] = GetParam();
    const double tol = kTol * std::max(1.0, v.norm());
    EXPECT_LT((rotate_body_to_navigation(q.conjugate(), v) - rotate_navigation_to_body(q, v)).norm(), tol);
}

TEST_P(QuaternionRotationParameterizedTest, QuaternionAndNegationEquivalentRotation) {
    const auto& [q, v] = GetParam();
    const Quaternion neg_q(-q.w(), -q.x(), -q.y(), -q.z());

    // Same direction, q versus -q. (Comparing body->nav of q with nav->body of -q would be
    // comparing a rotation with its inverse.)
    EXPECT_LT((rotate_body_to_navigation(q, v) - rotate_body_to_navigation(neg_q, v)).norm(), kTol);
    EXPECT_LT((rotate_navigation_to_body(q, v) - rotate_navigation_to_body(neg_q, v)).norm(), kTol);
}

INSTANTIATE_TEST_SUITE_P(Cases, QuaternionRotationParameterizedTest,
                         ::testing::ValuesIn(RotationCases()));

// ---------- Derivative ----------

TEST(QuaternionDerivativeTest, ZeroAngularVelocityReturnsZeroDerivatives) {
    const Quaternion q(Eigen::AngleAxisd(kPi / 3.0, Eigen::Vector3d(2.7, 1.3, 3.5).normalized()));
    EXPECT_LT(body_rates_to_quat_derivative(q, Eigen::Vector3d::Zero()).norm(), kTol);
}

TEST(QuaternionDerivativeTest, IdentityAttitudeReturnsExpectedDerivative) {
    const Quaternion q = Quaternion::Identity();
    const Eigen::Vector3d omega(2.2, 4.3, 6.7);  // distinct components would expose an x/y/z swap
    const Eigen::Vector4d expected(0.0, omega.x() / 2.0, omega.y() / 2.0, omega.z() / 2.0);  // (w,x,y,z)
    EXPECT_LT((body_rates_to_quat_derivative(q, omega) - expected).norm(), kTol);
}

TEST(QuaternionDerivativeTest, ArbitraryAttitudeAndRateMatchesExpectedDerivative) {
    Quaternion q(0.3, -0.5, 0.7, 0.2);  // (w, x, y, z)
    q.normalize();
    const Eigen::Vector3d omega(2.6, -1.4, -5.3);
    // Expected (w,x,y,z) from an independent numpy computation, q_dot = 0.5 * Omega(omega) @ q, with
    // Omega = [[0,-wx,-wy,-wz],[wx,0,wz,-wy],[wy,-wz,0,wx],[wz,wy,-wx,0]] and q = [0.3,-0.5,0.7,0.2]/norm.
    // Cross-checked against an explicit Hamilton product (agreement ~2e-16).
    const Eigen::Vector4d expected(1.7904279331791175, -1.420549108660078,
                                   -1.3669434819181883, -1.452712484705212);
    EXPECT_LT((body_rates_to_quat_derivative(q, omega) - expected).norm(), kTol);
}

TEST(QuaternionDerivativeTest, UnitQuaternionDerivativeIsOrthogonalToQuaternion) {
    const Quaternion q(Eigen::AngleAxisd(kPi / 3.0, Eigen::Vector3d(2.5, -1.2, 3.6).normalized()));
    const Eigen::Vector3d omega(3.3, 1.8, -4.3);
    const Eigen::Vector4d q_dot = body_rates_to_quat_derivative(q, omega);
    const Eigen::Vector4d q_wxyz(q.w(), q.x(), q.y(), q.z());  // same order as the derivative, not coeffs()
    EXPECT_LT(std::abs(q_wxyz.dot(q_dot)), kTol);
}

class QuaternionDerivativeParameterizedTest : public ::testing::TestWithParam<AxisCase> {};

TEST_P(QuaternionDerivativeParameterizedTest, PureAxisRateProducesExpectedDerivative) {
    const auto& [axis, sign] = GetParam();
    Eigen::Vector3d omega = Eigen::Vector3d::Zero();
    omega(axis) = sign;
    Quaternion q(0.4, -0.3, 0.7, 0.6);  // (w, x, y, z), non-identity
    q.normalize();
    const double w = q.w();
    const double x = q.x();
    const double y = q.y();
    const double z = q.z();

    // Hand-derived from q_dot = 1/2 q (x) [0, omega] with omega = unit axis, in (w,x,y,z) order:
    //   omega = +x: 1/2 (-x,  w,  z, -y)
    //   omega = +y: 1/2 (-y, -z,  w,  x)
    //   omega = +z: 1/2 (-z,  y, -x,  w)
    Eigen::Vector4d expected;
    switch (axis) {
        case 0:  expected << -x,  w,  z, -y; break;
        case 1:  expected << -y, -z,  w,  x; break;
        default: expected << -z,  y, -x,  w; break;
    }
    expected *= 0.5 * sign;
    EXPECT_LT((body_rates_to_quat_derivative(q, omega) - expected).norm(), kTol);
}

INSTANTIATE_TEST_SUITE_P(Axes, QuaternionDerivativeParameterizedTest,
                         ::testing::Values(AxisCase{0, 1.0}, AxisCase{0, -1.0},
                                           AxisCase{1, 1.0}, AxisCase{1, -1.0},
                                           AxisCase{2, 1.0}, AxisCase{2, -1.0}),
                         AxisCaseName);

TEST(QuaternionDerivativeTest, DerivativeConsistentWithRotationMatrixKinematics) {
    Quaternion q0(0.4, 0.7, -0.3, -0.1);  // (w, x, y, z)
    q0.normalize();
    const Eigen::Vector3d omega(2.3, -4.2, 3.3);
    const Eigen::Matrix3d r0 = q0.toRotationMatrix();
    const Eigen::Vector4d q0_wxyz(q0.w(), q0.x(), q0.y(), q0.z());

    // One Euler step of the quaternion, renormalized, versus the first-order matrix update
    // R (I + [omega]x dt). Both agree with the true rotation to O(dt^2), so their difference is O(dt^2).
    auto step_error = [&](double dt) {
        const Eigen::Vector4d q1_wxyz = q0_wxyz + dt * body_rates_to_quat_derivative(q0, omega);
        Quaternion q1(q1_wxyz(0), q1_wxyz(1), q1_wxyz(2), q1_wxyz(3));
        q1.normalize();
        const Eigen::Matrix3d r_expected = r0 + r0 * Skew(omega) * dt;
        return (q1.toRotationMatrix() - r_expected).norm();
    };

    const double dt_coarse = 1e-3;
    const double dt_fine = 5e-4;
    const double err_coarse = step_error(dt_coarse);
    const double err_fine = step_error(dt_fine);

    // Halving dt should cut the error by ~4 (second order). The wrong frame convention (omega (x) q)
    // makes the error first order, giving a ratio near 2.
    const double ratio = err_coarse / err_fine;
    EXPECT_GT(ratio, 3.5);
    EXPECT_LT(ratio, 4.5);
    // Absolute scale: the error should be of order |omega|^2 dt^2, not merely shrinking.
    EXPECT_LT(err_fine, 2.0 * omega.squaredNorm() * dt_fine * dt_fine);
}

// Policy tests: add once decided how to treat non-unit or zero quaternions.

} // namespace fdyn
