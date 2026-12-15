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
#include <sstream>
#include <string>
#include <vector>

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
        std::printf("%.0f, %.2f, %.2f, %.2f   [engine rpm %.0f, throttle %.3f, manifold %.1f kPa, ignition %d]\n", rpm,
                    torqueSum / samples, powerSum / samples / 1000.0, us / steps, engine->getRpm(),
                    engine->getThrottle(), engine->getManifoldPressure() / 1000.0, (int)engine->getIgnitionModule()->m_enabled);
        std::fflush(stdout);
    }

    sim->destroy();
    return 0;
}
