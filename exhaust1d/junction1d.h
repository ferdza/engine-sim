#ifndef ATG_ENGINE_SIM_JUNCTION1D_H
#define ATG_ENGINE_SIM_JUNCTION1D_H

// Junction of several Pipe1D ends: one common static pressure, zero net mass flow, and energy-conserving
// mixing. Each end gives its outgoing Riemann invariant v + 2c/(gamma-1) (v = velocity toward the junction);
// the common pressure p solves  sum_k rho_k(p) v_k(p) A_k = 0  by bisection. Streams entering the junction
// are mixed by mass-weighted stagnation enthalpy; pipes receiving flow get that mixed temperature.
// shortcut: equal gas composition in all pipes (no species mixing), static-pressure continuity (no
// stagnation-pressure loss at bends/junctions) -- add loss coefficients before calibrating a real exhaust.

#include "pipe1d.h"

#include <cmath>
#include <vector>

class Junction1D {
    public:
        void connect(Pipe1D &pipe, bool rightEnd) {
            if (rightEnd) pipe.setRight(Pipe1D::End::External); else pipe.setLeft(Pipe1D::End::External);
            m_ports.push_back({&pipe, rightEnd});
        }

        // Call before every Pipe1D::step() of the connected pipes.
        void apply() {
            struct Port { Pipe1D::EndData d; double sigma, c, inv; };
            std::vector<Port> q;
            double pMin = 1e300, pMax = 0, h0 = 0;
            const double g = m_ports[0].pipe->gamma(), Rg = m_ports[0].pipe->gasConstant();
            const double cp = g * Rg / (g - 1);
            for (const auto &pt : m_ports) {
                const Pipe1D::EndData d = pt.pipe->endData(pt.right);
                const double sigma = pt.right ? 1.0 : -1.0, c = std::sqrt(g * d.p / d.rho);
                q.push_back({d, sigma, c, sigma * d.u + 2 * c / (g - 1)});
                pMin = std::min(pMin, d.p); pMax = std::max(pMax, d.p);
                h0 += cp * d.p / (d.rho * Rg) + 0.5 * d.u * d.u;
            }
            h0 /= q.size();
            // boundary state of port k at pressure p; streams leaving the junction take the mixed enthalpy
            auto boundary = [&](const Port &k, double p, double hMix, double &rho, double &v) {
                const double r = p / k.d.p;
                v = k.inv - 2 * k.c * std::pow(r, (g - 1) / (2 * g)) / (g - 1);
                if (v > 0) rho = k.d.rho * std::pow(r, 1 / g);
                else rho = p / (Rg * std::max((hMix - 0.5 * v * v) / cp, 1.0));
            };
            double p = pMax;
            for (int outer = 0; outer < 6; ++outer) {
                auto net = [&](double pp) {
                    double sum = 0;
                    for (const auto &k : q) { double rho, v; boundary(k, pp, h0, rho, v); sum += rho * v * k.d.area; }
                    return sum;
                };
                double lo = 0.05 * pMin, hi = 20 * pMax;   // net() decreases with p
                for (int i = 0; i < 100; ++i) { const double m = 0.5 * (lo + hi); (net(m) > 0 ? lo : hi) = m; }
                p = 0.5 * (lo + hi);
                double mIn = 0, hIn = 0;                    // mass-weighted stagnation enthalpy of the inflow
                for (const auto &k : q) {
                    double rho, v;
                    boundary(k, p, h0, rho, v);
                    if (v > 0) {
                        const double m = rho * v * k.d.area;
                        mIn += m; hIn += m * (cp * p / (rho * Rg) + 0.5 * v * v);
                    }
                }
                if (mIn > 0) h0 = hIn / mIn;
            }
            for (size_t i = 0; i < q.size(); ++i) {
                double rho, v;
                boundary(q[i], p, h0, rho, v);
                m_ports[i].pipe->setExternal(m_ports[i].right, rho, q[i].sigma * v, p);
            }
        }

    private:
        struct Attach { Pipe1D *pipe; bool right; };
        std::vector<Attach> m_ports;
};

#endif /* ATG_ENGINE_SIM_JUNCTION1D_H */
