#include "satutil/attitude_utility.h"

#include <array>
#include <cassert>
#include <cmath>
#include <iostream>
#include <numbers>

namespace {

bool near(double a, double b, double tol = 1e-9) {
    return std::fabs(a - b) <= tol;
}

double quat_norm(const Quaternion& q) {
    return std::sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
}

bool quat_near(const Quaternion& a, const Quaternion& b, double tol = 1e-9) {
    // q and -q represent the same rotation.
    const bool same = near(a.w, b.w, tol) && near(a.x, b.x, tol) &&
                      near(a.y, b.y, tol) && near(a.z, b.z, tol);
    const bool flipped = near(a.w, -b.w, tol) && near(a.x, -b.x, tol) &&
                         near(a.y, -b.y, tol) && near(a.z, -b.z, tol);
    return same || flipped;
}

}  // namespace

int main() {
    Quaternion identity;
    identity.Normalize();
    assert(near(identity.w, 1.0));
    assert(near(quat_norm(identity), 1.0));

    Quaternion scaled{2.0, 0.0, 0.0, 0.0};
    scaled.Normalize();
    assert(near(scaled.w, 1.0));
    assert(near(quat_norm(scaled), 1.0));

    Quaternion zero{0.0, 0.0, 0.0, 0.0};
    zero.Normalize();
    assert(near(zero.w, 1.0) && near(zero.x, 0.0));

    // 90 deg yaw about +Z: q = [cos(45°), 0, 0, sin(45°)]
    const double half = std::numbers::pi / 4.0;
    Quaternion q_yaw90{std::cos(half), 0.0, 0.0, std::sin(half)};
    q_yaw90.Normalize();

    EulerAngles e_id = QuaternionToEuler(identity);
    assert(near(e_id.roll, 0.0, 1e-12));
    assert(near(e_id.pitch, 0.0, 1e-12));
    assert(near(e_id.yaw, 0.0, 1e-12));

    Quaternion q_from_euler = EulerToQuaternion(0.1, 0.2, 0.3);
    assert(near(quat_norm(q_from_euler), 1.0, 1e-12));
    EulerAngles e_back = QuaternionToEuler(q_from_euler);
    assert(near(e_back.roll, 0.1, 1e-12));
    assert(near(e_back.pitch, 0.2, 1e-12));
    assert(near(e_back.yaw, 0.3, 1e-12));

    Quaternion q_round = EulerToQuaternion(e_back.roll, e_back.pitch, e_back.yaw);
    assert(quat_near(q_from_euler, q_round, 1e-12));

    DCM dcm_id = QuaternionToDCM(identity);
    assert(near(dcm_id.m[0][0], 1.0));
    assert(near(dcm_id.m[1][1], 1.0));
    assert(near(dcm_id.m[2][2], 1.0));
    assert(near(dcm_id.m[0][1], 0.0));

    Quaternion q_from_dcm = DCMToQuaternion(dcm_id);
    assert(quat_near(q_from_dcm, identity, 1e-12));

    DCM dcm_yaw = QuaternionToDCM(q_yaw90);
    Quaternion q_dcm_back = DCMToQuaternion(dcm_yaw);
    assert(quat_near(q_dcm_back, q_yaw90, 1e-9));

    DCM dcm_from_euler_q = QuaternionToDCM(q_from_euler);
    Quaternion q_dcm_euler = DCMToQuaternion(dcm_from_euler_q);
    assert(quat_near(q_dcm_euler, q_from_euler, 1e-9));

    DCM ident = IdentityDCM();
    assert(near(ident.m[0][0], 1.0) && near(ident.m[1][1], 1.0) && near(ident.m[2][2], 1.0));

    Quaternion conj = QuaternionConjugate(q_yaw90);
    assert(near(conj.w, q_yaw90.w));
    assert(near(conj.z, -q_yaw90.z));

    Quaternion product = QuaternionMultiply(q_yaw90, conj);
    product.Normalize();
    assert(quat_near(product, identity, 1e-9));

    AttitudeError err = ComputeAttitudeError(identity, q_yaw90);
    assert(near(err.error_angle_deg, 90.0, 1e-6));
    assert(near(err.error_angle_rad, std::numbers::pi / 2.0, 1e-9));
    assert(near(err.yaw_error_deg, 90.0, 1e-6));
    assert(near(err.roll_error_deg, 0.0, 1e-6));
    assert(near(err.pitch_error_deg, 0.0, 1e-6));
    assert(near(std::fabs(err.error_quat.w), std::cos(half), 1e-9));
    assert(near(std::fabs(err.error_quat.z), std::sin(half), 1e-9));

    const double small_angle_norm = ComputeQuaternionErrorNorm(err.error_quat);
    assert(small_angle_norm > 1.4 && small_angle_norm < 1.5);

    AttitudeError zero_err = ComputeAttitudeError(identity, identity);
    assert(near(zero_err.error_angle_rad, 0.0, 1e-12));
    assert(near(ComputeQuaternionErrorNorm(zero_err.error_quat), 0.0, 1e-12));

    const double pointing = ComputePointingError(identity, identity);
    assert(near(pointing, 0.0, 1e-9));

    std::array<double, 3> omega{0.001, 0.0, -0.0005};
    Quaternion propagated = QuaternionKinematics(identity, omega, 0.1);
    assert(near(quat_norm(propagated), 1.0, 1e-12));
    assert(propagated.x > 0.0);
    assert(propagated.z < 0.0);

    Quaternion q_prop = identity;
    PropagateQuaternion(q_prop, omega, 0.1);
    assert(quat_near(q_prop, propagated, 1e-12));

    std::array<double, 3> inertia{10.0, 12.0, 8.0};
    const double H = ComputeAngularMomentum(omega, inertia);
    assert(H > 0.0);

    std::array<double, 3> alpha = GetAngularAcceleration(omega, omega, 0.1);
    assert(near(alpha[0], 0.0) && near(alpha[1], 0.0) && near(alpha[2], 0.0));

    std::array<double, 3> a{1.0, 0.0, 0.0};
    std::array<double, 3> b{0.0, 1.0, 0.0};
    auto c = CrossProduct(a, b);
    assert(near(c[0], 0.0) && near(c[1], 0.0) && near(c[2], 1.0));

    auto torque = ComputePDTorque(err, omega, 0.8, 2.5, inertia);
    assert(std::isfinite(torque[0]) && std::isfinite(torque[1]) && std::isfinite(torque[2]));

    std::array<double, 3> b_body{20e-6, -15e-6, 35e-6};
    std::array<double, 3> b_dot{0.5e-6, -0.3e-6, 1.2e-6};
    auto bdot_tau = ComputeBDotTorque(b_body, b_dot, 1.2e5);
    assert(std::isfinite(bdot_tau[0]) && std::isfinite(bdot_tau[1]) && std::isfinite(bdot_tau[2]));

    const double margin = ComputeStabilityMargin(err, omega, inertia, 0.9, 2.5);
    assert(margin > 0.0);

    const double power = ComputePowerConsumption(torque, omega, 0.90);
    assert(power >= 2.0);  // includes the 2 W base load in the model

    std::cout << "test_attitude: all assertions passed\n";
    return 0;
}
