#ifndef ATG_ENGINE_SIM_JUNCTION1D_H
#define ATG_ENGINE_SIM_JUNCTION1D_H

// Junction of several Pipe1D ends: one common static pressure and zero net mass flow.
// Each end gives its outgoing Riemann invariant v + 2c/(gamma-1) (v = velocity toward the junction);
// the common pressure p solves  sum_k rho_k(p) v_k(p) A_k = 0  by bisection.
// shortcut: equal gas in all pipes, static (not stagnation) pressure continuity, and the entropy of a
// stream entering a pipe is taken from that pipe's own end cell (no mixing). Fine for low Mach number;
// add stagnation-pressure losses and enthalpy mixing before using it for strong exhaust pulses.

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
            struct Port { Pipe1D::EndData d; double sigma, c, R; };
            std::vector<Port> q;
            double pMin = 1e300, pMax = 0;
            for (const auto &pt : m_ports) {
                const Pipe1D::EndData d = pt.pipe->endData(pt.right);
                const double g = pt.pipe->gamma(), sigma = pt.right ? 1.0 : -1.0;
                const double c = std::sqrt(g * d.p / d.rho);
                q.push_back({d, sigma, c, sigma * d.u + 2 * c / (g - 1)});
                pMin = std::min(pMin, d.p); pMax = std::max(pMax, d.p);
            }
            const double g = m_ports[0].pipe->gamma();
            auto boundary = [&](const Port &k, double p, double &rho, double &v) {
                const double r = p / k.d.p;
                rho = k.d.rho * std::pow(r, 1 / g);
                v = k.R - 2 * k.c * std::pow(r, (g - 1) / (2 * g)) / (g - 1);
            };
            auto net = [&](double p) {   // net mass flow into the junction
                double sum = 0;
                for (const auto &k : q) { double rho, v; boundary(k, p, rho, v); sum += rho * v * k.d.area; }
                return sum;
            };
            double lo = 0.05 * pMin, hi = 20 * pMax;   // net() decreases with p
            for (int i = 0; i < 100; ++i) { const double m = 0.5 * (lo + hi); (net(m) > 0 ? lo : hi) = m; }
            const double p = 0.5 * (lo + hi);
            for (size_t i = 0; i < q.size(); ++i) {
                double rho, v;
                boundary(q[i], p, rho, v);
                m_ports[i].pipe->setExternal(m_ports[i].right, rho, q[i].sigma * v, p);
            }
        }

    private:
        struct Attach { Pipe1D *pipe; bool right; };
        std::vector<Attach> m_ports;
};

#endif /* ATG_ENGINE_SIM_JUNCTION1D_H */
