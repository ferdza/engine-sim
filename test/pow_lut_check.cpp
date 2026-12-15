// Standalone check: g++ -O2 -std=c++17 -I../include pow_lut_check.cpp && ./a.out
#include "pow_lut.h"
#include <cstdio>
#include <random>
int main() {
    std::mt19937_64 g(7);
    int bad = 0;
    for (int dof : {3, 5, 7}) {
        const double hcr = (dof + 2.0) / dof;
        const double lo = std::pow(2.0 / (hcr + 1), hcr / (hcr - 1));
        std::uniform_real_distribution<double> r(lo, 1.0);
        double worst = 0;
        for (int i = 0; i < 5000000; ++i) {
            const double x = r(g), ref = std::pow(x, 1 / hcr);
            worst = std::fmax(worst, std::fabs(InvPowLut::eval(x, hcr, lo) - ref) / ref);
        }
        std::printf("hcr=%.4f lo=%.4f max rel err %.2e\n", hcr, lo, worst);
        if (worst > 1e-13) ++bad;
    }
    // outside the table range and NaN must still match std::pow
    if (InvPowLut::eval(0.1, 1.4, 0.5283) != std::pow(0.1, 1 / 1.4)) ++bad;
    if (!std::isnan(InvPowLut::eval(NAN, 1.4, 0.5283))) ++bad;
    std::puts(bad ? "FAIL" : "OK");
    return bad;
}
