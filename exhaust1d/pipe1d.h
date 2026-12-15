#ifndef ATG_ENGINE_SIM_PIPE1D_H
#define ATG_ENGINE_SIM_PIPE1D_H

// 1-D compressible Euler solver for a constant-area pipe (SI units, ideal gas):
// MUSCL-Hancock, HLLC flux, minmod limiter, second order in space and time.
// shortcut: constant area, constant gamma, no friction / wall heat, simple ends --
// add area change, friction, heat loss and proper subsonic/choked outlets before engine use.

#include <algorithm>
#include <cmath>
#include <vector>

class Pipe1D {
    public:
        struct Cons { double rho, mom, E; };
        enum class End { Wall, OpenAmbient };

        Pipe1D(int cells, double length, double gamma)
            : m_n(cells), m_dx(length / cells), m_gamma(gamma), m_u(cells + 4) {}

        void setPrimitive(int i, double rho, double u, double p) {
            m_u[i + 2] = {rho, rho * u, p / (m_gamma - 1) + 0.5 * rho * u * u};
        }
        double rho(int i) const { return m_u[i + 2].rho; }
        double vel(int i) const { return m_u[i + 2].mom / m_u[i + 2].rho; }
        double pressure(int i) const { return press(m_u[i + 2]); }
        double dx() const { return m_dx; }

        void setEnds(End left, End right, double pAmbient) {
            m_left = left; m_right = right; m_pAmb = pAmbient;
        }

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
            std::vector<Cons> uL(n + 4), uR(n + 4);
            for (int i = 1; i < n + 3; ++i) {
                Cons s = slope(m_u[i - 1], m_u[i], m_u[i + 1]);
                Cons l = {m_u[i].rho - 0.5 * s.rho, m_u[i].mom - 0.5 * s.mom, m_u[i].E - 0.5 * s.E};
                Cons r = {m_u[i].rho + 0.5 * s.rho, m_u[i].mom + 0.5 * s.mom, m_u[i].E + 0.5 * s.E};
                const Cons fl = flux(l), fr = flux(r);
                const double c = 0.5 * dt / m_dx;
                uL[i] = {l.rho + c * (fl.rho - fr.rho), l.mom + c * (fl.mom - fr.mom), l.E + c * (fl.E - fr.E)};
                uR[i] = {r.rho + c * (fl.rho - fr.rho), r.mom + c * (fl.mom - fr.mom), r.E + c * (fl.E - fr.E)};
            }
            std::vector<Cons> f(n + 1);
            for (int i = 0; i <= n; ++i) f[i] = hllc(uR[i + 1], uL[i + 2]);
            for (int i = 0; i < n; ++i) {
                const double c = dt / m_dx;
                Cons &u = m_u[i + 2];
                u.rho -= c * (f[i + 1].rho - f[i].rho);
                u.mom -= c * (f[i + 1].mom - f[i].mom);
                u.E -= c * (f[i + 1].E - f[i].E);
            }
        }

    private:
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
        void ghost(int g, int inner, End type) {
            const Cons &c = m_u[inner];
            if (type == End::Wall) {
                m_u[g] = {c.rho, -c.mom, c.E};
            }
            else {
                // pressure-release: antisymmetric p about the ambient value, isentropic density
                const double u = c.mom / c.rho, p = press(c);
                const double pg = std::max(2 * m_pAmb - p, 1e-3 * m_pAmb);
                const double rg = c.rho * std::pow(pg / p, 1 / m_gamma);
                m_u[g] = {rg, rg * u, pg / (m_gamma - 1) + 0.5 * rg * u * u};
            }
        }
        void applyEnds() {
            ghost(1, 2, m_left); ghost(0, 3, m_left);
            ghost(m_n + 2, m_n + 1, m_right); ghost(m_n + 3, m_n, m_right);
        }

        int m_n;
        double m_dx, m_gamma, m_pAmb = 101325.0;
        End m_left = End::Wall, m_right = End::Wall;
        std::vector<Cons> m_u;
};

#endif /* ATG_ENGINE_SIM_PIPE1D_H */
