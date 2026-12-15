// Headless full-throttle dyno sweep: no window, no audio. Writes rpm, torque (N*m), power (kW), us/step.
// Usage (run from build dir): engine-sim-headless [script.mr] [seconds per point] [rpm,rpm,...] [speed control 0..1]
#include "../include/engine.h"
#include "../include/simulator.h"
#include "../include/transmission.h"
#include "../include/units.h"
#include "../include/vehicle.h"
#include "../scripting/include/compiler.h"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

// Minimal 16-bit PCM mono WAV reader/writer (the impulse responses and the output are that format).
static std::vector<int16_t> readWav(const std::string &path) {
    std::ifstream f(path, std::ios::binary);
    std::vector<char> b((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
    for (size_t i = 12; i + 8 <= b.size();) {   // walk the RIFF chunks to "data"
        uint32_t len;
        std::memcpy(&len, &b[i + 4], 4);
        if (std::memcmp(&b[i], "data", 4) == 0) {
            const size_t n = std::min<size_t>(len, b.size() - i - 8) / 2;
            std::vector<int16_t> out(n);
            std::memcpy(out.data(), &b[i + 8], n * 2);
            return out;
        }
        i += 8 + len + (len & 1);
    }
    return {};
}

static void writeWav(const std::string &path, const std::vector<int16_t> &s) {
    std::ofstream f(path, std::ios::binary);
    const uint32_t data = (uint32_t)(s.size() * 2), riff = 36 + data, fmt = 16, rate = 44100, byteRate = rate * 2;
    const uint16_t pcm = 1, ch = 1, align = 2, bits = 16;
    f.write("RIFF", 4); f.write((const char *)&riff, 4); f.write("WAVEfmt ", 8); f.write((const char *)&fmt, 4);
    f.write((const char *)&pcm, 2); f.write((const char *)&ch, 2); f.write((const char *)&rate, 4);
    f.write((const char *)&byteRate, 4); f.write((const char *)&align, 2); f.write((const char *)&bits, 2);
    f.write("data", 4); f.write((const char *)&data, 4); f.write((const char *)s.data(), data);
}

int main(int argc, char **argv) {
    const std::string script = argc > 1 ? argv[1] : "../assets/main.mr";
    const double seconds = argc > 2 ? std::atof(argv[2]) : 3.0;
    const double speedControl = argc > 4 ? std::atof(argv[4]) : 1.0;   // what the game calls "speed control"

    es_script::Compiler compiler;
    compiler.initialize();
    if (!compiler.compile(script.c_str())) {
        std::fprintf(stderr, "could not compile %s\n", script.c_str());
        return 1;
    }
    const es_script::Compiler::Output output = compiler.execute();
    Engine *engine = output.engine;
    Vehicle *vehicle = output.vehicle;
    Transmission *transmission = output.transmission;
    if (engine == nullptr) {
        std::fprintf(stderr, "script defines no engine\n");
        return 1;
    }

    if (vehicle == nullptr) {   // same defaults as EngineSimApplication::loadScript
        Vehicle::Parameters v;
        v.mass = units::mass(1597, units::kg);
        v.diffRatio = 3.42;
        v.tireRadius = units::distance(10, units::inch);
        v.dragCoefficient = 0.25;
        v.crossSectionArea = units::distance(6.0, units::foot) * units::distance(6.0, units::foot);
        v.rollingResistance = 2000.0;
        vehicle = new Vehicle;
        vehicle->initialize(v);
    }
    if (transmission == nullptr) {
        const double ratios[] = { 2.97, 2.07, 1.43, 1.00, 0.84, 0.56 };
        Transmission::Parameters t;
        t.GearCount = 6;
        t.GearRatios = ratios;
        t.MaxClutchTorque = units::torque(1000.0, units::ft_lb);
        transmission = new Transmission;
        transmission->initialize(t);
    }

    Simulator *sim = engine->createSimulator(vehicle, transmission);
    engine->calculateDisplacement();
    sim->setSimulationFrequency(engine->getSimulationFrequency());
    engine->getIgnitionModule()->m_enabled = std::getenv("ES_NO_IGN") == nullptr;   // ES_NO_IGN=1: motoring test

    std::vector<double> rpms;
    if (argc > 3) {
        std::stringstream ss(argv[3]);
        for (std::string item; std::getline(ss, item, ',');) rpms.push_back(std::atof(item.c_str()));
    }
    else {
        const double redline = engine->getRedline() / units::rpm(1);
        for (double r = 1000; r <= redline; r += 500) rpms.push_back(r);
    }

    if (std::getenv("ES_WAV") != nullptr) {   // offline sound: idle, rev up to the limiter, lift off; writes ES_WAV
        for (int i = 0; i < engine->getExhaustSystemCount(); ++i) {
            ImpulseResponse *r = engine->getExhaustSystem(i)->getImpulseResponse();
            std::string path = r->getFilename();   // already relative to the build dir, with Windows separators
            std::replace(path.begin(), path.end(), '\\', '/');
            const std::vector<int16_t> ir = readWav(path);
            if (ir.empty()) { std::fprintf(stderr, "cannot read impulse response %s\n", r->getFilename().c_str()); return 1; }
            sim->synthesizer().initializeImpulseResponse(ir.data(), (unsigned int)ir.size(), r->getVolume(), i);
        }
        sim->startAudioRenderingThread();
        std::vector<int16_t> pcm, buf(44100);
        std::ofstream rpmLog(std::string(std::getenv("ES_WAV")) + ".rpm.csv");
        rpmLog << "t,rpm\n";
        const double phases[][2] = { {0.0, 3.0}, {1.0, 5.0}, {0.0, 3.0} };   // speed control, seconds
        double t = 0;
        for (int ph = -1; ph < 3; ++ph) {
            const double s = ph < 0 ? speedControl : phases[ph][0];
            const double dur = ph < 0 ? 1.5 : phases[ph][1];
            engine->setSpeedControl(s);
            for (double done = 0; done < dur; done += 0.01) {
                sim->m_starterMotor.m_enabled = ph < 0;
                sim->startFixedSteps((int)(0.01 * sim->getSimulationFrequency()));
                while (sim->simulateStep()) {}
                sim->endFrame();
                sim->synthesizer().waitProcessed();
                const int n = sim->readAudioOutput(441, buf.data());
                pcm.insert(pcm.end(), buf.begin(), buf.begin() + 441);
                rpmLog << t << "," << engine->getRpm() << "\n";
                (void)n;
                t += 0.01;
                if (((int)std::round(t * 100)) % 50 == 0) std::printf("t=%.1fs rpm=%.0f\n", t, engine->getRpm());
            }
        }
        sim->endAudioRenderingThread();
        writeWav(std::getenv("ES_WAV"), pcm);
        std::printf("wrote %zu samples\n", pcm.size());
        return 0;
    }

    if (!rpms.empty() && rpms[0] == 0) {   // free run: starter 2 s, then idle on the governor; prints rpm every 0.5 s
        engine->setSpeedControl(speedControl);
        for (int k = 0; k < 16; ++k) {
            sim->m_starterMotor.m_enabled = k < 4;
            sim->startFixedSteps((int)(0.5 * sim->getSimulationFrequency()));
            while (sim->simulateStep()) {}
            sim->endFrame();
            std::printf("t=%.1fs rpm=%.0f throttle=%.3f manifold=%.1f kPa\n", 0.5 * (k + 1), engine->getRpm(),
                        engine->getThrottle(), engine->getManifoldPressure() / 1000.0);
        }
        return 0;
    }

    std::printf("# rpm, torque_Nm, power_kW, us_per_step\n");
    const int chunk = 200;
    const double dtChunk = chunk / (double)sim->getSimulationFrequency();
    // Spin forward with the starter first, as in the game: the dyno picks its direction from the sign of the
    // crank speed, so engaging it at standstill would drive the engine backwards.
    engine->setSpeedControl(speedControl);
    sim->m_starterMotor.m_enabled = true;
    sim->startFixedSteps((int)(1.0 * sim->getSimulationFrequency()));
    while (sim->simulateStep()) {}
    sim->endFrame();
    sim->m_starterMotor.m_enabled = false;
    double dynoSpeed = engine->getSpeed();   // ramp like the game does: a sudden jump to speed is not physical
    for (double rpm : rpms) {
        engine->setSpeedControl(speedControl);
        sim->m_dyno.m_enabled = true;
        sim->m_dyno.m_hold = true;
        const double target = units::rpm(rpm);
        const int measureChunks = std::max(1, (int)(seconds * sim->getSimulationFrequency() / chunk));
        double torqueSum = 0, powerSum = 0;
        int samples = 0, steps = 0;
        auto t0 = std::chrono::steady_clock::now();
        // ramp, then settle for `seconds`, then measure for `seconds`
        for (int k = 0, settled = 0; settled < 2 * measureChunks; ++k) {
            if (dynoSpeed < target) dynoSpeed = std::min(target, dynoSpeed + units::rpm(2000) * dtChunk);
            else dynoSpeed = target;
            sim->m_dyno.m_rotationSpeed = dynoSpeed;
            sim->startFixedSteps(chunk);
            while (sim->simulateStep()) {}
            sim->endFrame();
            steps += chunk;
            if (dynoSpeed < target) continue;
            if (settled++ >= measureChunks) {
                torqueSum += sim->getFilteredDynoTorque();
                powerSum += sim->getDynoPower();
                ++samples;
            }
        }
        const double us = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count();
        std::printf("%.0f, %.2f, %.2f, %.2f   [engine rpm %.0f, throttle %.3f, manifold %.1f kPa, ignition %d, collector %.1f kPa]\n", rpm,
                    torqueSum / samples, powerSum / samples / 1000.0, us / steps, engine->getRpm(),
                    engine->getThrottle(), engine->getManifoldPressure() / 1000.0, (int)engine->getIgnitionModule()->m_enabled,
                    engine->getExhaustSystem(0)->getSystem()->pressure() / 1000.0);
        std::fflush(stdout);
    }

    sim->destroy();
    return 0;
}
