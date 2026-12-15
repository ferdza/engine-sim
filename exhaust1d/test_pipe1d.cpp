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

// ---- analytic references ---------------------------------------------------------------------
static double fannoParam(double M, double g) {           // Darcy f * L* / D for adiabatic pipe flow
    return (1 - M * M) / (g * M * M) + (g + 1) / (2 * g) * std::log((g + 1) * M * M / (2 + (g - 1) * M * M));
}
static double areaRatio(double M, double g) {            // A / A* for isentropic flow
    return (1 / M) * std::pow(2 / (g + 1) * (1 + 0.5 * (g - 1) * M * M), 0.5 * (g + 1) / (g - 1));
}
static double bisect(const std::function<double(double)> &f, double lo, double hi) {   // f decreasing
    for (int i = 0; i < 100; ++i) { const double m = 0.5 * (lo + hi); (f(m) > 0 ? lo : hi) = m; }
    return 0.5 * (lo + hi);
}
static void runTo(Pipe1D &p, double T) {
    double t = 0;
    while (t < T) { const double dt = std::min(p.stableDt(), T - t); p.step(dt); t += dt; }
}

// Adiabatic pipe with friction (Fanno flow): inlet Mach 0.3, f L / D = 1.
static void fanno() {
    const double g = 1.4, R = 287, D = 0.05, L = 1.0, f = 1.0 * D / L, p0 = 2e5, T0 = 300, M1 = 0.3;
    const double M2 = bisect([&](double M) { return fannoParam(M, g) - (fannoParam(M1, g) - f * L / D); }, 0.3, 0.99);
    const double p1 = p0 * std::pow(1 + 0.5 * (g - 1) * M1 * M1, -g / (g - 1));
    const double p2 = p1 * (M1 / M2) * std::sqrt((2 + (g - 1) * M1 * M1) / (2 + (g - 1) * M2 * M2));
    const int N = 200;
    Pipe1D p(N, L, g, R);
    p.setArea([&](double) { return M_PI * D * D / 4; });
    p.setFriction(f);
    p.setLeft(Pipe1D::End::Inflow, p0, T0);
    p.setRight(Pipe1D::End::BackPressure, p2);
    for (int i = 0; i < N; ++i) p.setPrimitive(i, p1 / (R * T0), M1 * 340, p1);
    runTo(p, 0.5);
    check(std::abs(p.mach(0) / M1 - 1) < 0.03, "Fanno inlet Mach", p.mach(0), M1);
    check(std::abs(p.mach(N - 1) / M2 - 1) < 0.03, "Fanno outlet Mach", p.mach(N - 1), M2);
    const double q0 = p.rho(0) * p.vel(0), q1 = p.rho(N / 2) * p.vel(N / 2);
    check(std::abs(q1 / q0 - 1) < 0.01, "Fanno mass flux constant along pipe", q1, q0);
}

// Subsonic converging-diverging duct: Mach follows the isentropic area relation.
static void nozzle() {
    const double g = 1.4, R = 287, L = 1.0, p0 = 1.5e5, T0 = 300, Mexit = 0.4;
    auto A = [&](double x) { return 0.7 + 0.3 * (2 * x / L - 1) * (2 * x / L - 1); };
    const double aStar = A(L) / areaRatio(Mexit, g);
    const double pb = p0 * std::pow(1 + 0.5 * (g - 1) * Mexit * Mexit, -g / (g - 1));
    const int N = 200;
    Pipe1D p(N, L, g, R);
    p.setArea(A);
    p.setLeft(Pipe1D::End::Inflow, p0, T0);
    p.setRight(Pipe1D::End::BackPressure, pb);
    for (int i = 0; i < N; ++i) p.setPrimitive(i, pb / (R * T0), 5.0, pb);
    runTo(p, 0.5);
    double worst = 0, flux = 0, fluxSpread = 0;
    for (int i = 5; i < N - 5; i += 10) {
        const double x = (i + 0.5) * L / N, target = A(x) / aStar;
        double lo = 0.05, hi = 1.0;                              // subsonic branch: A/A* decreases with M
        for (int k = 0; k < 100; ++k) { const double m = 0.5 * (lo + hi); (areaRatio(m, g) > target ? lo : hi) = m; }
        worst = std::max(worst, std::abs(p.mach(i) / (0.5 * (lo + hi)) - 1));
        const double q = p.rho(i) * p.vel(i) * p.area(i);
        if (flux == 0) flux = q;
        fluxSpread = std::max(fluxSpread, std::abs(q / flux - 1));
    }
    check(worst < 0.03, "nozzle Mach vs area relation (max rel err)", worst, 0.0);
    check(fluxSpread < 0.01, "nozzle mass flow constant (max spread)", fluxSpread, 0.0);
}

// Converging nozzle discharging below the critical pressure ratio: exit Mach 1, mass flow = A* p0 sqrt(g/(R T0)) (2/(g+1))^((g+1)/(2(g-1))).
static void chokedExit() {
    const double g = 1.4, R = 287, L = 1.0, p0 = 3e5, T0 = 300, pb = 0.3 * p0;   // 0.3 < 0.528
    const double aExit = 0.5;
    const int N = 200;
    Pipe1D p(N, L, g, R);
    p.setArea([&](double x) { return 1.0 - 0.5 * x / L; });
    p.setLeft(Pipe1D::End::Inflow, p0, T0);
    p.setRight(Pipe1D::End::BackPressure, pb);
    for (int i = 0; i < N; ++i) p.setPrimitive(i, pb / (R * T0), 5.0, pb);
    runTo(p, 0.5);
    const double want = aExit * p0 * std::sqrt(g / (R * T0)) * std::pow(2 / (g + 1), (g + 1) / (2 * (g - 1)));
    const double got = p.rho(N - 1) * p.vel(N - 1) * p.area(N - 1);
    // smooth subsonic zone (the sonic point itself is a sqrt singularity: convergence is slower there)
    const int k = (int)(0.9 * N);
    const double target = p.area(k) / aExit;
    double lo = 0.05, hi = 1.0;
    for (int q = 0; q < 100; ++q) { const double m = 0.5 * (lo + hi); (areaRatio(m, g) > target ? lo : hi) = m; }
    check(std::abs(p.mach(k) / (0.5 * (lo + hi)) - 1) < 0.01, "choked nozzle: Mach at x=0.9 vs area relation", p.mach(k), 0.5 * (lo + hi));
    check(p.mach(N - 1) > 0.93 && p.mach(N - 1) < 1.0, "choked nozzle: last cell is just below Mach 1", p.mach(N - 1), 0.97);
    check(std::abs(got / want - 1) < 0.02, "choked nozzle: mass flow vs analytic", got, want);
}

// Closed pipe, hot gas, cold wall: T relaxes exponentially with tau = rho cv D / (4 h).
static void wallCooling() {
    const double g = 1.4, R = 287, D = 0.05, rho0 = 1.2, T0 = 400, Tw = 300, h = 50;
    const double tau = rho0 * (R / (g - 1)) * D / (4 * h);
    Pipe1D p(20, 1.0, g, R);
    p.setArea([&](double) { return M_PI * D * D / 4; });
    p.setWallHeat(h, Tw);
    for (int i = 0; i < 20; ++i) p.setPrimitive(i, rho0, 0, rho0 * R * T0);
    runTo(p, tau);
    const double want = Tw + (T0 - Tw) * std::exp(-1.0);
    check(std::abs(p.temperature(10) / want - 1) < 0.005, "wall cooling T(tau)", p.temperature(10), want);
}

// Resting gas must stay at rest in a varying-area pipe; closed pipe must conserve mass.
static void restAndMass() {
    const int N = 100;
    Pipe1D rest(N, 1.0, 1.4), mass(N, 1.0, 1.4);
    auto A = [](double x) { return 0.7 + 0.3 * (2 * x - 1) * (2 * x - 1); };
    rest.setArea(A); mass.setArea(A);
    for (int i = 0; i < N; ++i) {
        rest.setPrimitive(i, 1.2, 0, 101325.0);
        const double x = (i + 0.5) / N;
        mass.setPrimitive(i, 1.2, 0, 101325.0 * (1 + 0.3 * std::exp(-200 * (x - 0.3) * (x - 0.3))));
    }
    const double m0 = mass.mass();
    runTo(rest, 0.05); runTo(mass, 0.05);
    double umax = 0;
    for (int i = 0; i < N; ++i) umax = std::max(umax, std::abs(rest.vel(i)));
    check(umax < 1e-9, "rest state in varying area stays at rest (m/s)", umax, 0.0);
    check(std::abs(mass.mass() / m0 - 1) < 1e-12, "closed pipe conserves mass (rel change)", std::abs(mass.mass() / m0 - 1), 0.0);
}

int main() {
    sod();
    quarterWave();
    fanno();
    nozzle();
    wallCooling();
    chokedExit();
    restAndMass();
    std::puts(failures ? "FAILED" : "ALL OK");
    return failures;
}
