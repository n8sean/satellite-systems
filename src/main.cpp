#include <array>
#include <cctype>
#include <iomanip>
#include <iostream>
#include <numbers>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

#include "satutil/attitude_utility.h"
#include "satutil/orbital_utility.h"

using json = nlohmann::json;

namespace {

json quat_json(const Quaternion& q) {
    return {{"w", q.w}, {"x", q.x}, {"y", q.y}, {"z", q.z}};
}

json euler_json(const EulerAngles& e) {
    return {{"roll", e.roll}, {"pitch", e.pitch}, {"yaw", e.yaw}};
}

json dcm_json(const DCM& d) {
    return json::array({
        json::array({d.m[0][0], d.m[0][1], d.m[0][2]}),
        json::array({d.m[1][0], d.m[1][1], d.m[1][2]}),
        json::array({d.m[2][0], d.m[2][1], d.m[2][2]}),
    });
}

void print_attitude_representations(const Quaternion& q) {
    const EulerAngles e = QuaternionToEuler(q);
    const DCM dcm = QuaternionToDCM(q);
    std::cout << std::fixed << std::setprecision(6);
    std::cout << "Quaternion: [" << q.w << ", " << q.x << ", " << q.y << ", " << q.z << "]\n";
    std::cout << "Euler Angles (rad): Roll=" << e.roll << " Pitch=" << e.pitch << " Yaw=" << e.yaw
              << "\n";
    PrintDCM(dcm, "DCM");
}

std::array<double, 3> error_mode_omega(const AttitudeParams& params) {
    if (params.omega_set) {
        return {params.wx, params.wy, params.wz};
    }
    return {0.01, 0.005, 0.002};
}

}  // namespace

int handle_orbit(int argc, char* argv[]) {
    const orbitParams params = GetOrbitalParams(argc, argv);
    if (!params.str_help.empty()) {
        std::cout << params.str_help << std::endl;
        return 0;
    }
    if (!params.error.empty()) {
        std::cerr << "ERROR: " << params.error << std::endl;
        return 1;
    }

    const double radius_m = altitudetoRadius(params.radius, params.alt);
    const double period_s = OrbitalPeriod(params.sma, params.mu);
    const double velocity = OrbitalVelocity(radius_m, params.mu);
    const double energy = SpecificMechanicalEnergy(params.sma, params.mu);
    const double mean_motion = MeanMotion(params.sma, params.mu);
    const double escape = EscapeVelocity(radius_m, params.mu);

    HohmannResult hohmann;
    if (params.use_hohmann) {
        hohmann = ComputeHohmannTransfer(params.r1, params.r2, params.mu);
        if (!hohmann.valid) {
            std::cerr << "ERROR: Invalid radii for Hohmann transfer (r1 < r2 required)" << std::endl;
            return 1;
        }
    }

    if (params.json_output) {
        json data;
        data["body"] = params.body;
        data["body_radius_m"] = params.radius;
        data["altitude_m"] = params.alt;
        data["radius_m"] = radius_m;
        data["sma_m"] = params.sma;
        data["period_s"] = period_s;
        data["velocity_m_s"] = velocity;
        data["energy_j_kg"] = energy;
        data["mean_motion_rad_s"] = mean_motion;
        data["escape_velocity_m_s"] = escape;
        if (params.use_hohmann) {
            data["hohmann"] = {
                {"r1_m", params.r1},
                {"r2_m", params.r2},
                {"transfer_sma_m", hohmann.transfer_sma_m},
                {"delta_v1_m_s", hohmann.delta_v1_m_s},
                {"delta_v2_m_s", hohmann.delta_v2_m_s},
                {"transfer_time_s", hohmann.transfer_time_s},
            };
        }
        std::cout << data.dump() << std::endl;
        return 0;
    }

    std::string body_upper = params.body;
    for (char& ch : body_upper) {
        ch = static_cast<char>(std::toupper(static_cast<unsigned char>(ch)));
    }

    std::cout << "===============================================================" << std::endl;
    std::cout << "-=-+-=-+-=-+-=-  Orbital Mechanics Calculator  -=-+-=-+-=-+-=-\n";
    std::cout << "===============================================================" << std::endl;
    std::cout << "  Body\t\t\t\t" << body_upper << std::endl;
    std::cout << "  Body Radius\t\t\t" << params.radius * 1e-3 << " km" << std::endl;
    std::cout << "  Satellite Altitude\t\t" << std::fixed << std::setprecision(2) << params.alt * 1e-3
              << " km" << std::endl;
    std::cout << "  Satellite Radius\t\t" << std::fixed << std::setprecision(2) << radius_m * 1e-3
              << " km" << std::endl;
    std::cout << "  Semi-major Axis\t\t" << std::fixed << std::setprecision(2) << params.sma * 1e-3
              << " km" << std::endl;
    std::cout << "  ---------------\t\t---------" << std::endl;
    std::cout << "  Period\t\t\t" << std::fixed << std::setprecision(2) << period_s / 60.0 << " min"
              << std::endl;
    std::cout << "  Velocity\t\t\t" << std::fixed << std::setprecision(2) << velocity << " m/s"
              << std::endl;
    std::cout << "  Specific Mechanical Energy\t" << std::fixed << std::setprecision(2)
              << energy * 1e-6 << " MJ/kg" << std::endl;
    std::cout << "  Mean Motion\t\t\t" << std::fixed << std::setprecision(6) << mean_motion
              << " rad/s" << std::endl;
    std::cout << "  Escape Velocity\t\t" << std::fixed << std::setprecision(2) << escape * 1e-3
              << " km/s" << std::endl;
    if (params.use_hohmann) {
        std::cout << "  ---------------\t\t---------\n";
        HohmannTransfer(params.r1, params.r2, params.mu);
    }
    return 0;
}

int handle_attitude(int argc, char* argv[]) {
    AttitudeParams params = GetAttitudeParams(argc, argv);
    if (params.help) {
        std::cout << params.str_help << std::endl;
        return 0;
    }
    if (!params.error.empty()) {
        std::cerr << "ERROR: " << params.error << std::endl;
        return 1;
    }

    Quaternion q;
    std::string mode = params.mode;
    if (mode.empty() && params.num_q > 0) {
        mode = "quaternion";
    }

    if (mode == "error") {
        if (params.num_q < 2) {
            std::cerr << "ERROR: --error requires two --q <w x y z> (q_ref then q_meas)\n"
                      << "Example: satutil attitude --error --q 1 0 0 0 --q 0.7071 0 0 0.7071\n";
            return 1;
        }
    } else if (mode == "dcm") {
        q = DCMToQuaternion(params.input_dcm);
        q.Normalize();
    } else if (mode == "euler") {
        double roll = params.input_euler.roll;
        double pitch = params.input_euler.pitch;
        double yaw = params.input_euler.yaw;
        if (params.use_deg) {
            roll *= std::numbers::pi / 180.0;
            pitch *= std::numbers::pi / 180.0;
            yaw *= std::numbers::pi / 180.0;
        }
        q = EulerToQuaternion(roll, pitch, yaw);
    } else if (mode == "omega") {
        const std::array<double, 3> omega = {params.wx, params.wy, params.wz};
        Quaternion q0 = (params.num_q > 0) ? params.input_q : Quaternion{};
        q = QuaternionKinematics(q0, omega, params.dt);
    } else if (mode == "quaternion" || params.num_q > 0) {
        q = params.input_q;
        mode = "quaternion";
    } else {
        std::cerr << "ERROR: provide --q, --euler, --dcm, --omega, or --error\n";
        return 1;
    }

    if (params.json_output) {
        json data;
        data["mode"] = mode;
        if (mode == "error") {
            const Quaternion& q_ref = params.input_q;
            const Quaternion& q_meas = params.input_q_meas;
            const AttitudeError err = ComputeAttitudeError(q_ref, q_meas);
            const std::array<double, 3> omega = error_mode_omega(params);
            const std::array<double, 3> inertia = {10.0, 12.0, 8.0};
            const auto torque = ComputePDTorque(err, omega, 0.8, 2.5, inertia);
            const std::array<double, 3> b_body = {20e-6, -15e-6, 35e-6};
            const std::array<double, 3> b_dot_body = {0.5e-6, -0.3e-6, 1.2e-6};
            const auto b_dot_torque = ComputeBDotTorque(b_body, b_dot_body, 1.2e5);
            const double dt = (params.dt > 0.0) ? params.dt : 0.05;
            Quaternion q_kin = q_ref;
            json propagation = json::array();
            for (int s = 1; s <= 10; ++s) {
                PropagateQuaternion(q_kin, omega, dt);
                if (s % 2 == 0 || s == 10) {
                    propagation.push_back({{"t_s", s * dt}, {"quaternion", quat_json(q_kin)}});
                }
            }
            data["q_ref"] = quat_json(q_ref);
            data["q_meas"] = quat_json(q_meas);
            data["error_angle_rad"] = err.error_angle_rad;
            data["error_angle_deg"] = err.error_angle_deg;
            data["small_angle_norm_rad"] = ComputeQuaternionErrorNorm(err.error_quat);
            data["roll_error_deg"] = err.roll_error_deg;
            data["pitch_error_deg"] = err.pitch_error_deg;
            data["yaw_error_deg"] = err.yaw_error_deg;
            data["error_quaternion"] = quat_json(err.error_quat);
            data["pd_torque_nm"] = torque;
            data["bdot_torque_nm"] = b_dot_torque;
            data["omega_rad_s"] = omega;
            data["dt_s"] = dt;
            data["propagation"] = propagation;
            data["angular_momentum"] = ComputeAngularMomentum(omega, inertia);
            data["angular_acceleration_rad_s2"] = GetAngularAcceleration(omega, omega, dt);
            data["stability_margin"] = ComputeStabilityMargin(err, omega, inertia, 0.9, 2.5);
            data["actuator_power_w"] = ComputePowerConsumption(torque, omega, 0.90);
        } else {
            data["quaternion"] = quat_json(q);
            data["euler_rad"] = euler_json(QuaternionToEuler(q));
            data["dcm"] = dcm_json(QuaternionToDCM(q));
            if (mode == "euler") {
                data["input_euler"] = euler_json(params.input_euler);
                data["use_deg"] = params.use_deg;
            } else if (mode == "dcm") {
                data["input_dcm"] = dcm_json(params.input_dcm);
            } else if (mode == "omega") {
                data["omega_rad_s"] = {params.wx, params.wy, params.wz};
                data["dt_s"] = params.dt;
            }
        }
        std::cout << data.dump() << std::endl;
        return 0;
    }

    std::cout << "=================================================================" << std::endl;
    std::cout << "-=-+-=-+-=-+-=-       Attitude & Kinematics       -=-+-=-+-=-+-=-\n";
    std::cout << "=================================================================" << std::endl;

    if (mode == "error") {
        const Quaternion& q_ref = params.input_q;
        const Quaternion& q_meas = params.input_q_meas;
        std::cout << "=== Attitude Error Metrics (ADCS) ===\n"
                  << std::fixed << std::setprecision(6) << "  q_ref  = [" << q_ref.w << ", "
                  << q_ref.x << ", " << q_ref.y << ", " << q_ref.z << "]\n"
                  << "  q_meas = [" << q_meas.w << ", " << q_meas.x << ", " << q_meas.y << ", "
                  << q_meas.z << "]\n";
        GetErrorMetrics(q_ref, q_meas);

        const AttitudeError err = ComputeAttitudeError(q_ref, q_meas);
        const std::array<double, 3> omega = error_mode_omega(params);
        const std::array<double, 3> inertia = {10.0, 12.0, 8.0};
        const auto torque = ComputePDTorque(err, omega, 0.8, 2.5, inertia);
        std::cout << "\n= PD Control Torque [Nm]  -------------------------------------|\n  ["
                  << torque[0] << ", " << torque[1] << ", " << torque[2] << "]\n";

        const std::array<double, 3> b_body = {20e-6, -15e-6, 35e-6};
        const std::array<double, 3> b_dot_body = {0.5e-6, -0.3e-6, 1.2e-6};
        const auto b_dot_torque = ComputeBDotTorque(b_body, b_dot_body, 1.2e5);
        std::cout << "\n= B-dot Torque [uN*m]  ----------------------------------------|\n  ["
                  << std::scientific << std::setprecision(4) << (b_dot_torque[0] * 1e6) << ", "
                  << (b_dot_torque[1] * 1e6) << ", " << (b_dot_torque[2] * 1e6) << "]\n";
        std::cout << std::defaultfloat;

        std::cout << "\n= Kinematic Propagation & Stability (Embedded ADCS)  ----------|\n";
        Quaternion q_kin = q_ref;
        const double dt = (params.dt > 0.0) ? params.dt : 0.05;
        const int steps = 10;
        std::cout << "\n  Initial Quaternion  -----------------------------------------|\n    ["
                  << std::fixed << std::setprecision(6) << q_kin.w << ", " << q_kin.x << ", "
                  << q_kin.y << ", " << q_kin.z << "]\n";
        std::cout << "\n  Body Rates [rad/s]  -----------------------------------------|\n    ["
                  << omega[0] << ", " << omega[1] << ", " << omega[2] << "]\n";
        std::cout << "\n  Quaternion Timestep, dt  ------------------------------------|\n    " << dt
                  << " seconds | Steps: " << steps << "\n";
        for (int s = 1; s <= steps; ++s) {
            PropagateQuaternion(q_kin, omega, dt);
            if (s % 2 == 0 || s == steps) {
                std::cout << "    t=" << std::fixed << std::setprecision(2) << (s * dt) << "s  q=["
                          << std::setprecision(6) << q_kin.w << ", " << q_kin.x << ", " << q_kin.y
                          << ", " << q_kin.z << "]\n";
            }
        }
        const double H = ComputeAngularMomentum(omega, inertia);
        std::cout << "\n  Angular Momentum |H| [kg*m^2/s]  ----------------------------|\n    "
                  << std::fixed << std::setprecision(4) << H << "\n";
        const auto alpha = GetAngularAcceleration(omega, omega, dt);
        std::cout << "\n  Angular Acceleration, estimated [rad/s^2]  ------------------|\n    ["
                  << alpha[0] << ", " << alpha[1] << ", " << alpha[2] << "]\n";
        const double margin = ComputeStabilityMargin(err, omega, inertia, 0.9, 2.5);
        std::cout << "\n  Stability Margin (higher = more robust)  --------------------|\n    "
                  << std::fixed << std::setprecision(2) << margin << "\n";
        std::cout << "\n= Bus Voltage [V]  --------------------------------------------|\n    "
                  << 28.5 << "\n";
        const double power = ComputePowerConsumption(torque, omega, 0.90);
        std::cout << "\n= Actuator Power, estimated [W]  ------------------------------|\n    "
                  << std::fixed << std::setprecision(2) << power << "\n";
        return 0;
    }

    if (mode == "euler") {
        if (params.use_deg) {
            std::cout << "Input Euler (deg): Roll=" << params.input_euler.roll
                      << " Pitch=" << params.input_euler.pitch << " Yaw=" << params.input_euler.yaw
                      << "\n";
        } else {
            std::cout << "Input Euler (rad): Roll=" << params.input_euler.roll
                      << " Pitch=" << params.input_euler.pitch << " Yaw=" << params.input_euler.yaw
                      << "\n";
        }
    } else if (mode == "dcm") {
        PrintDCM(params.input_dcm, "Input DCM");
    } else if (mode == "omega") {
        std::cout << "=== Angular Rate Propagation ===\n";
        std::cout << "Input omega (rad/s)\t[" << params.wx << ", " << params.wy << ", " << params.wz
                  << "]\n";
        std::cout << "dt (seconds)\t\t" << params.dt << "\n";
    } else {
        std::cout << "Input Quaternion\n";
    }

    print_attitude_representations(q);
    return 0;
}

int main(int argc, char* argv[]) {
    if (argc < 2) {
        std::cerr << "Usage: " << argv[0] << " <subcommand> [options...]\n\n";
        std::cerr << "  orbit\t\tOrbital mechanics calculator\n";
        std::cerr << "  attitude\tAttitude representation & kinematics converter\n";
        std::cerr << "\nRun '" << argv[0] << " orbit --help' or '" << argv[0]
                  << " attitude --help' for details.\n";
        return 1;
    }

    const std::string subcmd = argv[1];
    if (subcmd == "orbit") {
        return handle_orbit(argc, argv);
    }
    if (subcmd == "attitude") {
        return handle_attitude(argc, argv);
    }
    if (subcmd == "--help" || subcmd == "-h") {
        std::cout << "Usage: " << argv[0] << " <subcommand> [options...]\n\n";
        std::cout << "  orbit\t\tOrbital mechanics calculator\n";
        std::cout << "  attitude\tAttitude representation & kinematics converter\n";
        return 0;
    }

    std::cerr << "Unknown subcommand: " << subcmd << "\n";
    return 1;
}
