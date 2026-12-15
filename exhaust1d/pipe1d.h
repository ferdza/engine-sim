#ifndef ATG_ENGINE_SIM_PIPE1D_H
#define ATG_ENGINE_SIM_PIPE1D_H

// Quasi-1D compressible Euler solver for a pipe of varying area (SI units, ideal gas):
// MUSCL-Hancock, HLLC flux, minmod limiter, second order; area-ratio source term that keeps a
// resting gas at rest; Darcy wall friction (adiabatic, semi-implicit) and Newton wall cooling.
// shortcut: constant gamma, circular section, ends are quasi-steady (no reverse-flow entropy mixing),
// area changes must be gentle -- add variable gamma, junctions and choked outlets before engine use.

#include <algorithm>
#include <cmath>
#include <deque>
#include <mutex>
#include <functional>
#include <vector>

// x^e for a fixed exponent: cubic-Hermite table over [kLo, 1], reciprocal symmetry above 1; falls back to std::pow outside
// [kLo, 1/kLo]. mingw-w64's pow costs ~100 ns; this is a few ns at ~1e-12 relative error.
class FastPow {
    public:
        explicit FastPow(double e) : m_e(e), m_t(table(e)) {}
        double operator()(double x) const {
            if (!(x >= kLo)) return std::pow(x, m_e);          // also NaN
            if (x > 1.0) return x <= 1 / kLo ? 1.0 / eval(1.0 / x) : std::pow(x, m_e);
            return eval(x);
        }
    private:
        static constexpr double kLo = 0.02;
        static constexpr int kN = 1025;
        struct Table { double e; double f[kN], d[kN]; };
        // tables are shared by every pipe with the same exponent (one 16 KB table, not one per pipe)
        static const Table *table(double e) {
            static std::mutex lock;
            static std::deque<Table> tables;
            std::lock_guard<std::mutex> g(lock);
            for (const Table &t : tables) if (t.e == e) return &t;
            tables.emplace_back();
            Table &t = tables.back();
            t.e = e;
            const double h = (1 - kLo) / (kN - 1);
            for (int i = 0; i < kN; ++i) {
                const double x = kLo + i * h;
                t.f[i] = std::pow(x, e);
                t.d[i] = e * std::pow(x, e - 1) * h;
            }
            return &t;
        }
        double eval(double x) const {
            const double s = (x - kLo) * ((kN - 1) / (1 - kLo));
            int i = (int)s;
            if (i > kN - 2) i = kN - 2;
            const double u = s - i, u2 = u * u, u3 = u2 * u;
            return (2 * u3 - 3 * u2 + 1) * m_t->f[i] + (u3 - 2 * u2 + u) * m_t->d[i]
                 + (-2 * u3 + 3 * u2) * m_t->f[i + 1] + (u3 - u2) * m_t->d[i + 1];
        }
        double m_e;
        const Table *m_t;
};

class Pipe1D {
    public:
        struct Cons { double rho, mom, E; };
        enum class End { Wall, OpenAmbient, Inflow, BackPressure, External };   // External: set by a Junction1D
        struct Bc { End type = End::Wall; double a = 101325.0, b = 300.0; };   // a: p (or p0), b: T0

        Pipe1D(int cells, double length, double gamma, double gasConstant = 287.0)
            : m_n(cells), m_len(length), m_dx(length / cells), m_gamma(gamma), m_R(gasConstant),
              m_u(cells + 4), m_aC(cells + 4, 1.0), m_aF(cells + 5, 1.0),
              m_critRatio(std::pow(2 / (gamma + 1), gamma / (gamma - 1))), m_powInvG(1 / gamma), m_powIsen((gamma - 1) / gamma) {}

        // Cross-section area as a function of the position x in [0, L] (m^2).
        void setArea(const std::function<double(double)> &area) {
            auto at = [&](double x) { return area(std::min(std::max(x, 0.0), m_len)); };
            for (int i = 0; i < m_n + 4; ++i) m_aC[i] = at((i - 1.5) * m_dx);
            for (int j = 0; j < m_n + 5; ++j) m_aF[j] = at((j - 2) * m_dx);
        }
        void setFriction(double darcyF) { m_f = darcyF; }
        void setWallHeat(double h, double wallTemperature) { m_h = h; m_tw = wallTemperature; }
        void setLeft(End t, double a = 101325.0, double b = 300.0) { m_left = {t, a, b}; }
        void setRight(End t, double a = 101325.0, double b = 300.0) { m_right = {t, a, b}; }
        void setEnds(End left, End right, double pAmbient) {   // convenience for Wall/OpenAmbient
            setLeft(left, pAmbient); setRight(right, pAmbient);
        }

        void setPrimitive(int i, double rho, double u, double p) {
            m_u[i + 2] = {rho, rho * u, p / (m_gamma - 1) + 0.5 * rho * u * u};
            if (m_rhoRef == 0) { m_rhoRef = rho; m_pRef = p; }
        }
        double rho(int i) const { return m_u[i + 2].rho; }
        double vel(int i) const { return m_u[i + 2].mom / m_u[i + 2].rho; }
        double pressure(int i) const { return press(m_u[i + 2]); }
        double temperature(int i) const { return press(m_u[i + 2]) / (m_u[i + 2].rho * m_R); }
        double mach(int i) const { return vel(i) / std::sqrt(m_gamma * pressure(i) / rho(i)); }
        double area(int i) const { return m_aC[i + 2]; }
        double dx() const { return m_dx; }
        double gamma() const { return m_gamma; }
        double gasConstant() const { return m_R; }

        // State of the interior cell next to an end, for junction coupling.
        struct EndData { double rho, u, p, area; };
        EndData endData(bool right) const {
            const int i = right ? m_n - 1 : 0;
            return {rho(i), vel(i), pressure(i), m_aC[i + 2]};
        }
        void setExternal(bool right, double rho, double u, double p) {
            (right ? m_extR : m_extL) = {rho, rho * u, p / (m_gamma - 1) + 0.5 * rho * u * u};
        }
        int cells() const { return m_n; }
        double mass() const {
            double m = 0;
            for (int i = 0; i < m_n; ++i) m += m_u[i + 2].rho * m_aC[i + 2] * m_dx;
            return m;
        }

        // Mass that crossed the left / right end face since the last call (kg, + toward +x); resets the counters.
        void takeFluxes(double &left, double &right) { left = m_fluxL; right = m_fluxR; m_fluxL = m_fluxR = 0; }

        // Largest stable step for the current state.
        double stableDt(double cfl = 0.5) const {
            double s = 1e-12;
            for (int i = 2; i < m_n + 2; ++i) {
                const double u = m_u[i].mom / m_u[i].rho;
                s = std::max(s, std::abs(u) + std::sqrt(m_gamma * press(m_u[i]) / m_u[i].rho));
            }
            return cfl * m_dx / s;
        }

        void step(double dt) {
            applyEnds();
            const int n = m_n;
            std::vector<Cons> &uL = m_uL, &uR = m_uR, &f = m_f2;   // reused buffers: no allocation per step
            uL.resize(n + 4); uR.resize(n + 4); f.resize(n + 1);
            const double c = 0.5 * dt / m_dx;
            for (int i = 1; i < n + 3; ++i) {
                const Cons s = slope(m_u[i - 1], m_u[i], m_u[i + 1]);
                Cons l = {m_u[i].rho - 0.5 * s.rho, m_u[i].mom - 0.5 * s.mom, m_u[i].E - 0.5 * s.E};
                Cons r = {m_u[i].rho + 0.5 * s.rho, m_u[i].mom + 0.5 * s.mom, m_u[i].E + 0.5 * s.E};
                if (!admissible(l) || !admissible(r)) {   // positivity: drop the slope where the reconstruction fails
                    l = r = m_u[i];
                }
                const Cons fl = flux(l), fr = flux(r);
                const double am = m_aF[i], ap = m_aF[i + 1], ac = m_aC[i];
                const double dm = -c / ac * (ap * fr.rho - am * fl.rho);
                const double dq = -c / ac * (ap * fr.mom - am * fl.mom) + c * press(m_u[i]) * (ap - am) / ac;
                const double de = -c / ac * (ap * fr.E - am * fl.E);
                uL[i] = {l.rho + dm, l.mom + dq, l.E + de};
                uR[i] = {r.rho + dm, r.mom + dq, r.E + de};
                if (!admissible(uL[i]) || !admissible(uR[i])) uL[i] = uR[i] = m_u[i];   // first-order fallback
            }
            for (int j = 0; j <= n; ++j) f[j] = hllc(uR[j + 1], uL[j + 2]);
            // a solid wall passes no mass or energy; only the pressure force (exact conservation)
            if (m_left.type == End::Wall) f[0].rho = f[0].E = 0;
            if (m_right.type == End::Wall) f[n].rho = f[n].E = 0;
            m_fluxL += dt * m_aF[2] * f[0].rho;        // kg through the end faces, positive toward +x
            m_fluxR += dt * m_aF[n + 2] * f[n].rho;
            for (int j = 0; j < n; ++j) {
                const int i = j + 2;
                const double am = m_aF[i], ap = m_aF[i + 1], ac = m_aC[i], k = dt / m_dx;
                Cons &u = m_u[i];
                const double p = press(u);
                u.rho -= k / ac * (ap * f[j + 1].rho - am * f[j].rho);
                u.mom -= k / ac * (ap * f[j + 1].mom - am * f[j].mom) - k * p * (ap - am) / ac;
                u.E -= k / ac * (ap * f[j + 1].E - am * f[j].E);
                sources(u, ac, dt);
                floorState(u);
            }
        }

    private:
        void sources(Cons &u, double area, double dt) const {
            const double d = std::sqrt(4 * area / M_PI);
            if (m_f > 0) {   // friction: momentum only, total energy kept (kinetic loss becomes heat)
                const double v = u.mom / u.rho;
                u.mom = u.rho * v / (1 + dt * m_f / (2 * d) * std::abs(v));
            }
            if (m_h > 0) {   // Newton cooling through the wall: 4/D heat-transfer area per unit volume
                const double T = press(u) / (u.rho * m_R);
                u.E += dt * m_h * (m_tw - T) * 4 / d;
            }
        }
        bool admissible(const Cons &c) const { return c.rho > 0 && press(c) > 0; }   // also false for NaN
        // shortcut: floors density and pressure in a cell that a strong rarefaction drove to vacuum;
        // that cell loses conservation, which only matters in pathological blowdowns.
        void floorState(Cons &c) const {
            const double rhoMin = 1e-3 * m_rhoRef, pMin = 1e-3 * m_pRef;   // relative to the initial state
            if (!(c.rho > rhoMin)) c.rho = rhoMin;
            const double kin = 0.5 * c.mom * c.mom / c.rho;
            if (!(press(c) > pMin)) c.E = kin + pMin / (m_gamma - 1);
        }
        double press(const Cons &c) const {
            return (m_gamma - 1) * (c.E - 0.5 * c.mom * c.mom / c.rho);
        }
        Cons flux(const Cons &c) const {
            const double u = c.mom / c.rho, p = press(c);
            return {c.mom, c.mom * u + p, (c.E + p) * u};
        }
        static double minmod(double a, double b) {
            return (a * b <= 0) ? 0 : (std::abs(a) < std::abs(b) ? a : b);
        }
        static Cons slope(const Cons &a, const Cons &b, const Cons &c) {
            return {minmod(b.rho - a.rho, c.rho - b.rho), minmod(b.mom - a.mom, c.mom - b.mom),
                    minmod(b.E - a.E, c.E - b.E)};
        }
        Cons hllc(const Cons &l, const Cons &r) const {
            const double ul = l.mom / l.rho, ur = r.mom / r.rho;
            const double pl = press(l), pr = press(r);
            const double cl = std::sqrt(m_gamma * pl / l.rho), cr = std::sqrt(m_gamma * pr / r.rho);
            const double sl = std::min(ul - cl, ur - cr), sr = std::max(ul + cl, ur + cr);
            const double ss = (pr - pl + l.rho * ul * (sl - ul) - r.rho * ur * (sr - ur))
                            / (l.rho * (sl - ul) - r.rho * (sr - ur));
            const Cons fl = flux(l), fr = flux(r);
            if (sl >= 0) return fl;
            if (sr <= 0) return fr;
            auto star = [&](const Cons &q, double s, double uq, double pq) {
                const double k = q.rho * (s - uq) / (s - ss);
                return Cons{k, k * ss, k * (q.E / q.rho + (ss - uq) * (ss + pq / (q.rho * (s - uq))))};
            };
            if (ss >= 0) {
                const Cons q = star(l, sl, ul, pl);
                return {fl.rho + sl * (q.rho - l.rho), fl.mom + sl * (q.mom - l.mom), fl.E + sl * (q.E - l.E)};
            }
            const Cons q = star(r, sr, ur, pr);
            return {fr.rho + sr * (q.rho - r.rho), fr.mom + sr * (q.mom - r.mom), fr.E + sr * (q.E - r.E)};
        }
        // Ghost state for an end; `inner` is the adjacent interior cell, `sign` +1 left end, -1 right end.
        Cons ghostState(const Bc &bc, const Cons &c, double sign) const {
            const double u = c.mom / c.rho, p = press(c);
            auto fromPressure = [&](double pg, double ug) {
                const double rg = c.rho * m_powInvG(pg / p);
                return Cons{rg, rg * ug, pg / (m_gamma - 1) + 0.5 * rg * ug * ug};
            };
            switch (bc.type) {
                case End::Wall: return {c.rho, -c.mom, c.E};
                case End::OpenAmbient:
                    return fromPressure(std::max(2 * bc.a - p, 1e-3 * bc.a), u);   // antisymmetric p
                case End::BackPressure:   // supersonic exit: nothing travels back, so extrapolate
                    if (sign < 0 && u >= std::sqrt(m_gamma * p / c.rho)) return c;
                    return fromPressure(bc.a, u);
                case End::External: return c;   // handled in applyEnds
                case End::Inflow: {   // isentropic from stagnation (p0 = a, T0 = b) at the interior pressure
                    const double cp = m_gamma * m_R / (m_gamma - 1);
                    // entrance of a constant-area pipe is at most sonic: bound the ghost pressure at the critical ratio
                    const double pCrit = bc.a * m_critRatio;
                    const double pp = std::max(std::min(p, bc.a), pCrit);
                    const double T = bc.b * m_powIsen(pp / bc.a);
                    const double ug = sign * std::sqrt(2 * cp * std::max(bc.b - T, 0.0));
                    const double rg = pp / (m_R * T);
                    return {rg, rg * ug, pp / (m_gamma - 1) + 0.5 * rg * ug * ug};
                }
            }
            return c;
        }
        void applyEnds() {
            if (m_left.type == End::External) m_u[0] = m_u[1] = m_extL;
            else { m_u[1] = ghostState(m_left, m_u[2], +1); m_u[0] = ghostState(m_left, m_u[3], +1); }
            if (m_right.type == End::External) m_u[m_n + 2] = m_u[m_n + 3] = m_extR;
            else {
                m_u[m_n + 2] = ghostState(m_right, m_u[m_n + 1], -1);
                m_u[m_n + 3] = ghostState(m_right, m_u[m_n], -1);
            }
        }

        std::vector<Cons> m_uL, m_uR, m_f2;
        double m_critRatio;   // p*/p0 of a sonic throat
        FastPow m_powInvG, m_powIsen;   // x^(1/gamma), x^((gamma-1)/gamma)
        double m_rhoRef = 0, m_pRef = 0;   // first primitive state set, scale for the positivity floors
        double m_fluxL = 0, m_fluxR = 0;
        int m_n;
        double m_len, m_dx, m_gamma, m_R;
        double m_f = 0, m_h = 0, m_tw = 300;
        Bc m_left, m_right;
        Cons m_extL{1, 0, 1}, m_extR{1, 0, 1};
        std::vector<Cons> m_u;
        std::vector<double> m_aC, m_aF;   // cell-centre areas, face areas (face j sits left of cell j)
};

#endif /* ATG_ENGINE_SIM_PIPE1D_H */
