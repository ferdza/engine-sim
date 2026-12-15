// Build and run: g++ -O2 -std=c++17 test_pipe1d.cpp -o /tmp/pipe1d_test && /tmp/pipe1d_test
#include "pipe1d.h"
#include <cstdio>

static int failures = 0;
static void check(bool ok, const char *what, double got, double want) {
    std::printf("%s %-46s got %.5g, want %.5g\n", ok ? "ok  " : "FAIL", what, got, want);
    if (!ok) ++failures;
}

// Sod shock tube: plateau values of the exact solution at t = 0.2.
static void sod() {
    const int N = 400;
    Pipe1D p(N, 1.0, 1.4);
    for (int i = 0; i < N; ++i) {
        if ((i + 0.5) / N < 0.5) p.setPrimitive(i, 1.0, 0, 1.0);
        else p.setPrimitive(i, 0.125, 0, 0.1);
    }
    p.setEnds(Pipe1D::End::Wall, Pipe1D::End::Wall, 1.0);
    double t = 0;
    while (t < 0.2) { const double dt = std::min(p.stableDt(), 0.2 - t); p.step(dt); t += dt; }
    const int a = (int)(0.60 * N), b = (int)(0.77 * N);   // between contact and shock, rarefaction and contact
    check(std::abs(p.pressure(a) / 0.30313 - 1) < 0.02, "Sod p* (left star region)", p.pressure(a), 0.30313);
    check(std::abs(p.vel(a) / 0.92745 - 1) < 0.02, "Sod u*", p.vel(a), 0.92745);
    check(std::abs(p.rho(a) / 0.42632 - 1) < 0.02, "Sod rho*L", p.rho(a), 0.42632);
    check(std::abs(p.rho(b) / 0.26557 - 1) < 0.02, "Sod rho*R", p.rho(b), 0.26557);
}

// Closed-open pipe: fundamental acoustic mode must ring at f = c / (4 L).
static void quarterWave() {
    const double L = 1.0, gamma = 1.4, p0 = 101325.0, rho0 = 1.2;
    const double c = std::sqrt(gamma * p0 / rho0);
    const int N = 200;
    Pipe1D p(N, L, gamma);
    for (int i = 0; i < N; ++i) {
        const double x = (i + 0.5) * L / N;
        const double dp = 100.0 * std::cos(M_PI * x / (2 * L));       // small: linear acoustics
        p.setPrimitive(i, rho0 + dp / (c * c), 0, p0 + dp);
    }
    p.setEnds(Pipe1D::End::Wall, Pipe1D::End::OpenAmbient, p0);
    double t = 0, prev = 0, lastCross = -1, sum = 0; int periods = 0;
    while (t < 6 * 4 * L / c) {
        const double dt = p.stableDt(); p.step(dt); t += dt;
        const double v = p.pressure(0) - p0;
        if (prev < 0 && v >= 0) {
            const double tc = t - dt * v / (v - prev);                 // interpolated upward zero crossing
            if (lastCross >= 0) { sum += tc - lastCross; ++periods; }
            lastCross = tc;
        }
        prev = v;
    }
    const double f = periods / sum;
    check(periods >= 4 && std::abs(f / (c / (4 * L)) - 1) < 0.02, "quarter-wave resonance f=c/4L (Hz)", f, c / (4 * L));
}

int main() {
    sod();
    quarterWave();
    std::puts(failures ? "FAILED" : "ALL OK");
    return failures;
}
