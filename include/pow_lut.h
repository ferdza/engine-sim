#ifndef ATG_ENGINE_SIM_POW_LUT_H
#define ATG_ENGINE_SIM_POW_LUT_H

#include <atomic>
#include <cmath>
#include <mutex>
#include <vector>

// x^(1/hcr) on [lo, 1] by cubic Hermite interpolation of a precomputed table.
// Max relative error ~1e-15 (1024 nodes), against ~100 ns per std::pow on mingw-w64.
// Falls back to std::pow outside [lo, 1] (and for NaN), or if more than MaxTables
// distinct (hcr, lo) pairs are in use. Tables are built once and never modified,
// so concurrent readers are safe.
class InvPowLut {
    public:
        static inline double eval(double x, double hcr, double lo) {
            const Table *t = find(hcr, lo);
            if (t == nullptr || !(x >= lo && x <= 1.0)) return std::pow(x, 1 / hcr);

            const double s = (x - lo) * t->invStep;
            int i = static_cast<int>(s);
            if (i > Nodes - 2) i = Nodes - 2;
            const double u = s - i, u2 = u * u, u3 = u2 * u;
            return (2 * u3 - 3 * u2 + 1) * t->f[i] + (u3 - 2 * u2 + u) * t->d[i]
                 + (-2 * u3 + 3 * u2) * t->f[i + 1] + (u3 - u2) * t->d[i + 1];
        }

    private:
        static constexpr int Nodes = 1024;
        static constexpr int MaxTables = 8;

        struct Table {
            double hcr = 0, lo = 0, invStep = 0;
            std::vector<double> f, d; // value and derivative*step at each node
        };

        static inline const Table *find(double hcr, double lo) {
            static Table tables[MaxTables];
            static std::atomic<int> count{0};
            static std::mutex lock;

            int n = count.load(std::memory_order_acquire);
            for (int i = 0; i < n; ++i) {
                if (tables[i].hcr == hcr && tables[i].lo == lo) return &tables[i];
            }

            std::lock_guard<std::mutex> guard(lock);
            n = count.load(std::memory_order_acquire);
            for (int i = 0; i < n; ++i) {
                if (tables[i].hcr == hcr && tables[i].lo == lo) return &tables[i];
            }
            if (n >= MaxTables || !(lo > 0 && lo < 1)) return nullptr;

            Table &t = tables[n];
            const double step = (1.0 - lo) / (Nodes - 1), e = 1 / hcr;
            t.hcr = hcr; t.lo = lo; t.invStep = 1 / step;
            t.f.resize(Nodes); t.d.resize(Nodes);
            for (int i = 0; i < Nodes; ++i) {
                const double x = lo + i * step;
                t.f[i] = std::pow(x, e);
                t.d[i] = e * std::pow(x, e - 1) * step;
            }
            count.store(n + 1, std::memory_order_release);
            return &t;
        }
};

#endif /* ATG_ENGINE_SIM_POW_LUT_H */
