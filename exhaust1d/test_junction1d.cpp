// Build and run: g++ -O2 -std=c++17 test_junction1d.cpp -o /tmp/junction1d_test && /tmp/junction1d_test
#include "junction1d.h"
#include <cstdio>

static int failures = 0;
static void check(bool ok, const char *what, double got, double want) {
    std::printf("%s %-52s got %.5g, want %.5g\n", ok ? "ok  " : "FAIL", what, got, want);
    if (!ok) ++failures;
}

static const double g = 1.4, p0 = 101325.0, rho0 = 1.2, R = p0 / (rho0 * 300.0);
static const double c0 = std::sqrt(g * p0 / rho0);

// Right-going acoustic Gaussian pulse in pipe `a` (junction at its right end), then:
// linear acoustics gives p_t = 2 Y1 / (Y1 + Y2) p_i and p_r = (Y1 - Y2) / (Y1 + Y2) p_i, Y = A / (rho c).
static void pulseAtJunction(const char *name, double areaA, const std::vector<double> &outAreas) {
    const double L = 4.0, sigma = 0.3, P = 200.0;
    const int N = 400;
    Pipe1D a(N, L, g, R);
    a.setArea([&](double) { return areaA; });
    a.setLeft(Pipe1D::End::Wall);
    std::vector<Pipe1D> outs;
    for (double A : outAreas) {
        outs.emplace_back(N, L, g, R);
        outs.back().setArea([A](double) { return A; });
        outs.back().setRight(Pipe1D::End::Wall);
    }
    Junction1D j;
    j.connect(a, true);
    for (auto &o : outs) j.connect(o, false);
    for (int i = 0; i < N; ++i) {
        const double x = (i + 0.5) * L / N, dp = P * std::exp(-(x - 2.5) * (x - 2.5) / (2 * sigma * sigma));
        a.setPrimitive(i, rho0 + dp / (c0 * c0), dp / (rho0 * c0), p0 + dp);
        for (auto &o : outs) o.setPrimitive(i, rho0, 0, p0);
    }
    const int probeA = (int)(3.0 / L * N), probeB = (int)(1.0 / L * N);
    double incident = 0, reflected = 0, transmitted = 0, t = 0;
    while (t < 0.0125) {
        double dt = a.stableDt();
        for (auto &o : outs) dt = std::min(dt, o.stableDt());
        j.apply();
        a.step(dt);
        for (auto &o : outs) o.step(dt);
        t += dt;
        const double pa = a.pressure(probeA) - p0;
        if (t < 0.004) incident = std::max(incident, pa);
        else if (t > 0.005 && std::abs(pa) > std::abs(reflected)) reflected = pa;
        transmitted = std::max(transmitted, outs[0].pressure(probeB) - p0);
    }
    double Y2 = 0;
    for (double A : outAreas) Y2 += A;
    const double wantR = (areaA - Y2) / (areaA + Y2), wantT = 2 * areaA / (areaA + Y2);
    char buf[96];
    std::snprintf(buf, sizeof buf, "%s: reflection coefficient", name);
    check(std::abs(reflected / incident - wantR) < 0.03, buf, reflected / incident, wantR);
    std::snprintf(buf, sizeof buf, "%s: transmission coefficient", name);
    check(std::abs(transmitted / incident - wantT) < 0.04, buf, transmitted / incident, wantT);
}

// Closed T network (all far ends walls), strong pulse: mass and energy must be conserved.
static void closedNetwork() {
    const int N = 200;
    Pipe1D a(N, 2.0, g, R), b(N, 2.0, g, R), c(N, 2.0, g, R);
    a.setArea([](double) { return 1.0; }); b.setArea([](double) { return 0.6; }); c.setArea([](double) { return 0.8; });
    Junction1D j; j.connect(a, true); j.connect(b, false); j.connect(c, false);
    for (int i = 0; i < N; ++i) {
        const double x = (i + 0.5) * 2.0 / N, dp = 0.4 * p0 * std::exp(-(x - 1.0) * (x - 1.0) / (2 * 0.1 * 0.1));
        a.setPrimitive(i, rho0 * std::pow(1 + dp / p0, 1 / g), 0, p0 + dp);
        b.setPrimitive(i, rho0, 0, p0); c.setPrimitive(i, rho0, 0, p0);
    }
    auto totals = [&](double &m, double &e) {
        m = e = 0;
        for (Pipe1D *q : {&a, &b, &c}) for (int i = 0; i < N; ++i) {
            const double v = q->area(i) * q->dx(), u = q->vel(i);
            m += q->rho(i) * v;
            e += (q->pressure(i) / (g - 1) + 0.5 * q->rho(i) * u * u) * v;
        }
    };
    double m0, e0, m1, e1;
    totals(m0, e0);
    double t = 0;
    while (t < 0.02) {
        const double dt = std::min({a.stableDt(), b.stableDt(), c.stableDt()});
        j.apply(); a.step(dt); b.step(dt); c.step(dt); t += dt;
    }
    totals(m1, e1);
    check(std::abs(m1 / m0 - 1) < 1e-3, "closed T network: mass drift (relative)", std::abs(m1 / m0 - 1), 0.0);
    check(std::abs(e1 / e0 - 1) < 1e-3, "closed T network: energy drift (relative)", std::abs(e1 / e0 - 1), 0.0);
}

// Two streams at 300 K and 600 K merge into one pipe: the mixed stagnation temperature must be the
// mass-weighted mean (energy conservation), and mass must balance.
static void mixing() {
    const int N = 100;
    const double pIn = 1.5e5, pOut = 1.2e5, T1 = 300, T2 = 600;
    Pipe1D a(N, 1.0, g, R), b(N, 1.0, g, R), c(N, 1.0, g, R);
    a.setArea([](double) { return 1.0; }); b.setArea([](double) { return 1.0; }); c.setArea([](double) { return 2.0; });
    a.setLeft(Pipe1D::End::Inflow, pIn, T1); b.setLeft(Pipe1D::End::Inflow, pIn, T2);
    c.setRight(Pipe1D::End::BackPressure, pOut);
    Junction1D j; j.connect(a, true); j.connect(b, true); j.connect(c, false);
    for (int i = 0; i < N; ++i) {
        a.setPrimitive(i, pOut / (R * T1), 20, pOut); b.setPrimitive(i, pOut / (R * T2), 20, pOut);
        c.setPrimitive(i, pOut / (R * 450), 20, pOut);
    }
    double t = 0;
    while (t < 0.3) {
        const double dt = std::min({a.stableDt(), b.stableDt(), c.stableDt()});
        j.apply(); a.step(dt); b.step(dt); c.step(dt); t += dt;
    }
    const double cp = g * R / (g - 1);
    const double ma = a.rho(N - 1) * a.vel(N - 1), mb = b.rho(N - 1) * b.vel(N - 1);   // area 1 each
    const int k = N / 2;
    const double mc = c.rho(k) * c.vel(k) * 2.0;
    const double T0c = c.temperature(k) + 0.5 * c.vel(k) * c.vel(k) / cp;
    const double want = (ma * T1 + mb * T2) / (ma + mb);
    check(std::abs(mc / (ma + mb) - 1) < 0.01, "mixing: mass in = mass out", mc, ma + mb);
    check(std::abs(T0c / want - 1) < 0.015, "mixing: outlet stagnation T = mass-weighted mean", T0c, want);
}

int main() {
    pulseAtJunction("area step 1 -> 0.5", 1.0, {0.5});
    pulseAtJunction("T split 1 -> (1, 1)", 1.0, {1.0, 1.0});
    pulseAtJunction("matched T 1 -> (0.5, 0.5)", 1.0, {0.5, 0.5});
    closedNetwork();
    mixing();
    std::puts(failures ? "FAILED" : "ALL OK");
    return failures;
}
