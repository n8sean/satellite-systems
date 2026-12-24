#include "satutil/orbital_utility.h"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <iostream>
#include <numbers>

namespace {

constexpr double kTol = 1e-9;

bool near(double a, double b, double tol = kTol) {
    return std::fabs(a - b) <= tol * std::max(1.0, std::fabs(b));
}

}  // namespace

int main() {
    const double r_leo = satutil::R_EARTH + 550000.0;
    const double mu = satutil::MU_EARTH;

    const double period = OrbitalPeriod(r_leo, mu);
    const double expected_period =
        2.0 * std::numbers::pi * std::sqrt((r_leo * r_leo * r_leo) / mu);
    assert(near(period, expected_period));
    assert(period > 5400.0 && period < 6000.0);  // ~95 min LEO

    const double velocity = OrbitalVelocity(r_leo, mu);
    assert(near(velocity, std::sqrt(mu / r_leo)));
    assert(velocity > 7500.0 && velocity < 7800.0);

    const double energy = SpecificMechanicalEnergy(r_leo, mu);
    assert(near(energy, -mu / (2.0 * r_leo)));
    assert(energy < 0.0);

    const double mean_motion = MeanMotion(r_leo, mu);
    assert(near(mean_motion, 2.0 * std::numbers::pi / period));

    const double v_esc = EscapeVelocity(r_leo, mu);
    assert(near(v_esc, std::sqrt(2.0) * velocity));

    assert(near(altitudetoRadius(satutil::R_EARTH, 550000.0), r_leo));

    // Hohmann transfer LEO (6778 km) to the example higher circular orbit (13216.4 km).
    const double r1 = 6778000.0;
    const double r2 = 13216400.0;
    assert(r1 < r2);
    const double a_trans = (r1 + r2) / 2.0;
    const double dv1 =
        std::sqrt(mu * ((2.0 / r1) - (1.0 / a_trans))) - std::sqrt(mu / r1);
    const double dv2 =
        std::sqrt(mu / r2) - std::sqrt(mu * ((2.0 / r2) - (1.0 / a_trans)));
    const double t_transfer =
        std::numbers::pi * std::sqrt(a_trans * a_trans * a_trans / mu);
    assert(dv1 > 0.0);
    assert(dv2 > 0.0);
    assert(t_transfer > 0.0);
    assert(near(a_trans, 9997200.0, 1e-12));
    assert(dv1 > 1000.0 && dv1 < 1300.0);
    assert(dv2 > 800.0 && dv2 < 1100.0);
    assert(t_transfer > 4000.0 && t_transfer < 6000.0);

    const HohmannResult hohmann = ComputeHohmannTransfer(r1, r2, mu);
    assert(hohmann.valid);
    assert(near(hohmann.transfer_sma_m, a_trans));
    assert(near(hohmann.delta_v1_m_s, dv1));
    assert(near(hohmann.delta_v2_m_s, dv2));
    assert(near(hohmann.transfer_time_s, t_transfer));
    assert(!ComputeHohmannTransfer(r2, r1, mu).valid);

    // Mars / Moon constants are wired and produce finite circular-orbit values.
    const double r_mars = satutil::R_MARS + 400000.0;
    assert(OrbitalPeriod(r_mars, satutil::MU_MARS) > 0.0);
    assert(OrbitalVelocity(r_mars, satutil::MU_MARS) > 0.0);
    const double r_moon = satutil::R_MOON + 100000.0;
    assert(OrbitalPeriod(r_moon, satutil::MU_MOON) > 0.0);
    assert(EscapeVelocity(r_moon, satutil::MU_MOON) > OrbitalVelocity(r_moon, satutil::MU_MOON));

    std::cout << "test_orbit: all assertions passed\n";
    return 0;
}
