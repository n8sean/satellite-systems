#include <nlohmann/json.hpp>

#include <sys/wait.h>

#include <array>
#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

using json = nlohmann::json;

namespace {

std::string g_bin;

struct CmdResult {
    int exit_code = 1;
    std::string out;
    std::string err;
};

std::string shell_quote(const std::string& value) {
    std::string quoted = "'";
    for (char ch : value) {
        if (ch == '\'') {
            quoted += "'\\''";
        } else {
            quoted += ch;
        }
    }
    quoted += "'";
    return quoted;
}

CmdResult run_satutil(const std::vector<std::string>& args) {
    const std::string out_path = "cli_stdout.txt";
    const std::string err_path = "cli_stderr.txt";
    std::ostringstream cmd;
    cmd << shell_quote(g_bin);
    for (const auto& arg : args) {
        cmd << " " << shell_quote(arg);
    }
    cmd << " > " << out_path << " 2> " << err_path;
    const int status = std::system(cmd.str().c_str());
    CmdResult result;
    result.exit_code = status;
    if (status != -1) {
        result.exit_code = WEXITSTATUS(status);
    }
    std::ifstream out_file(out_path);
    std::ifstream err_file(err_path);
    result.out.assign(std::istreambuf_iterator<char>(out_file), std::istreambuf_iterator<char>());
    result.err.assign(std::istreambuf_iterator<char>(err_file), std::istreambuf_iterator<char>());
    return result;
}

bool contains(const std::string& haystack, const std::string& needle) {
    return haystack.find(needle) != std::string::npos;
}

json parse_strict_json(const std::string& text) {
    const auto start = text.find_first_not_of(" \t\r\n");
    assert(start != std::string::npos);
    assert(text[start] == '{' || text[start] == '[');
    return json::parse(text);
}

}  // namespace

int main(int argc, char* argv[]) {
    assert(argc == 2);
    g_bin = argv[1];

    {
        const auto result = run_satutil({});
        assert(result.exit_code != 0);
        assert(contains(result.err, "orbit"));
        assert(contains(result.err, "attitude"));
        assert(!contains(result.err, "telemetry"));
        assert(!contains(result.err, "packet"));
    }

    {
        const auto result = run_satutil({"telemetry"});
        assert(result.exit_code != 0);
        assert(contains(result.err, "Unknown subcommand"));
    }

    {
        const auto result = run_satutil({"orbit"});
        assert(result.exit_code != 0);
        assert(contains(result.err, "--alt") || contains(result.err, "--sma"));
        assert(!contains(result.out, "inf"));
        assert(!contains(result.out, "Semi-major Axis\t\t0.00"));
    }

    {
        const auto result = run_satutil({"orbit", "--body", "earth", "--alt", "550000"});
        assert(result.exit_code == 0);
        assert(contains(result.out, "Satellite Altitude"));
        assert(contains(result.out, "Satellite Radius"));
        assert(!contains(result.out, "Sattelite"));
        assert(contains(result.out, "95.65 min"));
    }

    {
        const auto result = run_satutil({"orbit", "--sma", "6928137"});
        assert(result.exit_code == 0);
        assert(contains(result.out, "550.00 km"));
        assert(contains(result.out, "6928.14 km"));
    }

    {
        const auto result =
            run_satutil({"orbit", "--body", "mars", "--alt", "400000", "--json"});
        assert(result.exit_code == 0);
        const json data = parse_strict_json(result.out);
        assert(data.at("body") == "mars");
        assert(std::fabs(data.at("altitude_m").get<double>() - 400000.0) < 1e-9);
        assert(data.at("period_s").get<double>() > 7000.0);
        assert(!data.contains("hohmann"));
    }

    {
        const auto result = run_satutil({"orbit", "--body", "earth", "--alt", "400000", "--hohmann",
                                         "--r1", "6778000", "--r2", "13216400", "--json"});
        assert(result.exit_code == 0);
        const json data = parse_strict_json(result.out);
        assert(data.contains("hohmann"));
        assert(std::fabs(data.at("hohmann").at("delta_v1_m_s").get<double>() - 1148.66) < 1.0);
        assert(data.at("hohmann").at("transfer_time_s").get<double>() > 0.0);
    }

    {
        const auto result = run_satutil({"attitude", "--q", "0.7071", "0.0", "0.0", "0.7071"});
        assert(result.exit_code == 0);
        assert(contains(result.out, "0.707"));
        assert(!contains(result.out, "Quaternion: [1, 0, 0, 0]"));
        assert(contains(result.out, "Euler Angles"));
        assert(contains(result.out, "DCM"));
        assert(contains(result.out, "Yaw="));
    }

    {
        const auto result = run_satutil({"attitude", "--euler", "0.1", "0.2", "0.3"});
        assert(result.exit_code == 0);
        assert(contains(result.out, "Input Euler (rad)"));
        assert(contains(result.out, "Quaternion:"));
        assert(contains(result.out, "DCM"));
        assert(contains(result.out, "Roll=0.100000"));
    }

    {
        const auto result =
            run_satutil({"attitude", "--dcm", "1", "0", "0", "0", "1", "0", "0", "0", "1"});
        assert(result.exit_code == 0);
        assert(contains(result.out, "Input DCM"));
        assert(contains(result.out, "Quaternion:"));
        assert(contains(result.out, "1.000000"));
    }

    {
        const auto result =
            run_satutil({"attitude", "--q", "0.7071", "0.0", "0.0", "0.7071", "--json"});
        assert(result.exit_code == 0);
        const json data = parse_strict_json(result.out);
        assert(data.at("mode") == "quaternion");
        assert(std::fabs(data.at("quaternion").at("z").get<double>() - 0.7071067811865476) < 1e-9);
        assert(data.contains("euler_rad"));
        assert(data.contains("dcm"));
        assert(std::fabs(data.at("euler_rad").at("yaw").get<double>() - 1.5707963267948966) < 1e-6);
    }

    {
        const auto result =
            run_satutil({"attitude", "--euler", "0", "0", "90", "--deg", "--json"});
        assert(result.exit_code == 0);
        const json data = parse_strict_json(result.out);
        assert(data.at("mode") == "euler");
        assert(std::fabs(data.at("euler_rad").at("yaw").get<double>() - 1.5707963267948966) < 1e-9);
    }

    {
        const auto result = run_satutil(
            {"attitude", "--error", "--q", "1", "0", "0", "0", "--q", "0.7071", "0", "0", "0.7071",
             "--omega", "0.02", "-0.01", "0.005", "--dt", "0.05"});
        assert(result.exit_code == 0);
        assert(contains(result.out, "Attitude Error Metrics"));
        assert(contains(result.out, "90.0000 deg"));
        assert(contains(result.out, "0.020000"));
        assert(contains(result.out, "uN*m"));
        assert(!contains(result.out, "[-0.0000, -0.0000, 0.0000]"));
    }

    {
        const auto before = run_satutil(
            {"attitude", "--omega", "0.02", "-0.01", "0.005", "--dt", "0.05", "--error", "--q", "1",
             "0", "0", "0", "--q", "0.7071", "0", "0", "0.7071", "--json"});
        const auto after = run_satutil(
            {"attitude", "--error", "--q", "1", "0", "0", "0", "--q", "0.7071", "0", "0", "0.7071",
             "--omega", "0.02", "-0.01", "0.005", "--dt", "0.05", "--json"});
        assert(before.exit_code == 0);
        assert(after.exit_code == 0);
        const json a = parse_strict_json(before.out);
        const json b = parse_strict_json(after.out);
        assert(a.at("mode") == "error");
        assert(b.at("mode") == "error");
        assert(std::fabs(a.at("error_angle_deg").get<double>() - 90.0) < 1e-6);
        assert(std::fabs(b.at("error_angle_deg").get<double>() - 90.0) < 1e-6);
        assert(a.at("omega_rad_s") == b.at("omega_rad_s"));
        assert(a.at("pd_torque_nm") == b.at("pd_torque_nm"));
    }

    {
        const auto result = run_satutil({"attitude", "--omega", "0.001", "0.0", "-0.0005", "--dt",
                                         "0.1", "--json"});
        assert(result.exit_code == 0);
        const json data = parse_strict_json(result.out);
        assert(data.at("mode") == "omega");
        assert(data.at("quaternion").at("x").get<double>() > 0.0);
    }

    std::cout << "test_cli: all assertions passed\n";
    return 0;
}
