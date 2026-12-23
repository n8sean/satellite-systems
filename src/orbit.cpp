/*
Focused on circular and elliptical orbits around a central body (primarily Earth by default)
*/
#include "satutil/orbital_utility.h"
#include <numbers>
#include <cmath>
#include <string>
#include <iostream>
#include <vector>
#include <iomanip>

namespace {

std::string to_lower(std::string value) {
    for (char& ch : value) {
        if (ch >= 'A' && ch <= 'Z') {
            ch = static_cast<char>(ch - 'A' + 'a');
        }
    }
    return value;
}

}  // namespace

// ============= PARSING =============
orbitParams GetOrbitalParams(int argc, char* argv[]) {
    orbitParams params;
    params.body = "earth";
    params.mu = satutil::MU_EARTH;
    params.radius = satutil::R_EARTH;
    for (int i = 2; i < argc; ++i) {
        std::string arg = argv[i];
        if (arg == "--body" && i + 1 < argc) {
            std::string body = to_lower(argv[++i]);
            params.body = body;
            if (body == "earth") {
                params.mu = satutil::MU_EARTH;
                params.radius = satutil::R_EARTH;
            } else if (body == "mars") {
                params.mu = satutil::MU_MARS;
                params.radius = satutil::R_MARS;
            } else if (body == "moon") {
                params.mu = satutil::MU_MOON;
                params.radius = satutil::R_MOON;
            } else {
                params.error = "Unknown --body '" + body + "' (expected earth, mars, or moon)";
            }
        } else if (arg == "--alt" && i + 1 < argc) {
            params.alt = std::stod(argv[++i]);
            params.alt_set = true;
        } else if (arg == "--sma" && i + 1 < argc) {
            params.sma = std::stod(argv[++i]);
            params.sma_set = true;
        } else if (arg == "--hohmann") {
            params.use_hohmann = true;
        } else if (arg == "--r1" && i + 1 < argc) {
            params.r1 = std::stod(argv[++i]);
        } else if (arg == "--r2" && i + 1 < argc) {
            params.r2 = std::stod(argv[++i]);
        } else if (arg == "--json") {
            params.json_output = true;
        } else if (arg == "--help") {
            params.str_help = GetOrbitHelp();
        } else {
            params.error = "Unknown flag: " + arg;
        }
    }

    if (!params.str_help.empty() || !params.error.empty()) {
        return params;
    }

    if (!params.alt_set && !params.sma_set) {
        params.error = "--alt <meters> or --sma <meters> is required";
        return params;
    }

    if (params.sma_set) {
        if (params.sma <= params.radius) {
            params.error = "--sma must be greater than the central-body radius";
            return params;
        }
        if (params.alt_set) {
            const double expected_sma = params.radius + params.alt;
            if (std::fabs(params.sma - expected_sma) > 1e-6) {
                params.error = "--alt and --sma are inconsistent (sma must equal body radius + altitude)";
                return params;
            }
        } else {
            params.alt = params.sma - params.radius;
            params.alt_set = true;
        }
    } else {
        if (params.alt < 0.0) {
            params.error = "--alt must be >= 0";
            return params;
        }
        params.sma = params.radius + params.alt;
        params.sma_set = true;
    }

    if (params.use_hohmann && (params.r1 <= 0.0 || params.r2 <= 0.0)) {
        params.error = "--hohmann requires --r1 <meters> and --r2 <meters>";
        return params;
    }

    return params;
}

// ============= ORBITAL CALCULATIONS =============
double OrbitalPeriod(double a, double mu) {
    /*
        Calculate orbital period for a circular or elliptical orbit
        a = semi-major axis in meters
        Returns period in seconds
    */
    return 2.0 * std::numbers::pi * std::sqrt((a * a * a) / mu);  // seconds
}

double OrbitalVelocity(double r, double mu) {
    /*
        Calculate circular orbital velocity
        r = radius (or semi-major axis for circular orbits) in meters
        Returns velocity in m/s
    */
    return std::sqrt(mu / r);  // meters per second
}

double SpecificMechanicalEnergy(double a, double mu) {
    /*
        Specific Mechanical Energy (ε) for an orbit
        a = semi-major axis in meters
        Returns energy in J/kg (negative for bound/closed orbits)
    */
    return -mu / (2.0 * a);  // negative for bound orbits
}

double MeanMotion(double a, double mu) {
    /* Calculate the mean motion */
    return 2 * std::numbers::pi / OrbitalPeriod(a, mu);
}

double EscapeVelocity(double r, double mu) {
    /*
        Escape velocity from a given radius
        r = distance from center of Earth in meters
        Returns velocity in m/s
    */
    return std::sqrt(2.0 * mu / r);
}

double altitudetoRadius(double r, double alt) {
    /* Convert the altitude to radius */
    return r + alt;
}

HohmannResult ComputeHohmannTransfer(double r1, double r2, double mu) {
    HohmannResult result;
    if (r1 <= 0.0 || r2 <= 0.0 || r1 >= r2) {
        return result;
    }
    result.transfer_sma_m = (r1 + r2) / 2.0;
    result.delta_v1_m_s =
        std::sqrt(mu * ((2.0 / r1) - (1.0 / result.transfer_sma_m))) - std::sqrt(mu / r1);
    result.delta_v2_m_s =
        std::sqrt(mu / r2) - std::sqrt(mu * ((2.0 / r2) - (1.0 / result.transfer_sma_m)));
    result.transfer_time_s =
        std::numbers::pi * std::sqrt(result.transfer_sma_m * result.transfer_sma_m *
                                     result.transfer_sma_m / mu);
    result.valid = true;
    return result;
}

void HohmannTransfer(double r1, double r2, double mu) {
    /*
    Calculate the Hohmann transfer parameters;
    the transfer between 2 circular orbits;
    Required: r1 < r2
    */
    const HohmannResult result = ComputeHohmannTransfer(r1, r2, mu);
    if (!result.valid) {
        std::cout << "   Error: Invalid radii for Hohmann transfer (r1 < r2 required)\n";
        return;
    }
    std::cout << "  Hohmann Transfer Params\t\t" << std::endl;
    std::cout << std::fixed << std::setprecision(2) << "    Transfer SMA\t\t"
              << result.transfer_sma_m * 1e-3 << " km" << std::endl;
    std::cout << std::fixed << std::setprecision(2) << "    delta_v1 (at r1)\t\t"
              << result.delta_v1_m_s << " m/s" << std::endl;
    std::cout << std::fixed << std::setprecision(2) << "    delta_v2 (at r2)\t\t"
              << result.delta_v2_m_s << " m/s" << std::endl;
    std::cout << std::fixed << std::setprecision(2) << "    Transfer Time\t\t"
              << result.transfer_time_s / 3600.0 << " hr" << std::endl;
}

// ============= UTILITY =============
std::string GetOrbitHelp() {
    return R"HELP(
Usage: satutil orbit [options...]

Orbital mechanics calculator.

OPTIONS:
--body <earth|mars|moon>     Central body (default: earth)
--alt <meters>               Altitude above surface (required unless --sma is given)
--sma <meters>               Semi-major axis (alternative to --alt)
--hohmann                    Enable Hohmann transfer calculation
--r1 <meters>                Initial orbit radius for Hohmann
--r2 <meters>                Target orbit radius for Hohmann (r2 > r1)
--json                       Output results as JSON only
--help                       Show this help message

EXAMPLES:
satutil orbit --body earth --alt 550000
satutil orbit --body mars --alt 400000 --json
satutil orbit --sma 6928137
satutil orbit --body earth --alt 400000 --hohmann --r1 6778000 --r2 13216400

OUTPUT INCLUDES:
- Body radius, satellite radius & SMA
- Orbital period, velocity, specific energy
- Mean motion, escape velocity
- Hohmann transfer delta_V & time (when enabled)

)HELP";
}
