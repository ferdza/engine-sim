#include "../include/exhaust_system.h"

#include "../include/units.h"
#include "../exhaust1d/pipe1d.h"

#include <cstdlib>

ExhaustSystem::ExhaustSystem() {
    m_primaryFlowRate = 0;
    m_outletFlowRate = 0;
    m_collectorCrossSectionArea = 0;
    m_length = 0;
    m_primaryTubeLength = 0;
    m_audioVolume = 0;
    m_velocityDecay = 0;
    m_flow = 0;
    m_index = -1;
    m_impulseResponse = nullptr;
}

ExhaustSystem::~ExhaustSystem() {
    /* void */
}

void ExhaustSystem::initialize(const Parameters &params) {
    const double systemWidth = std::sqrt(params.collectorCrossSectionArea);
    const double volume = params.collectorCrossSectionArea * params.length;
    const double systemLength = params.length;
    m_system.initialize(
            units::pressure(1.0, units::atm),
            volume,
            units::celcius(25.0));
    m_system.setGeometry(
        systemLength,
        systemWidth,
        1.0,
        0.0);

    m_atmosphere.initialize(
        units::pressure(1.0, units::atm),
        units::volume(1000.0, units::m3),
        units::celcius(25.0));
    m_atmosphere.setGeometry(
        units::distance(10.0, units::m),
        units::distance(10.0, units::m),
        1.0,
        0.0);

    m_primaryFlowRate = params.primaryFlowRate;
    m_audioVolume = params.audioVolume;
    m_outletFlowRate = params.outletFlowRate;
    m_collectorCrossSectionArea = params.collectorCrossSectionArea;
    m_velocityDecay = params.velocityDecay;
    m_impulseResponse = params.impulseResponse;
    m_length = params.length;
    m_primaryTubeLength = params.primaryTubeLength;

    if (const char *env = std::getenv("ES_TAILPIPE")) {
        const double L = std::atof(env);
        if (L > 0.05 && params.collectorCrossSectionArea > 0) {
            const double dx = std::getenv("ES_CELL") ? std::atof(std::getenv("ES_CELL")) : 0.10;   // cell size (m)
            const int cells = std::max(6, (int)std::ceil(L / dx));
            m_tail = new Pipe1D(cells, L, 1.4, constants::R / units::AirMolecularMass);
            const double area = params.collectorCrossSectionArea;
            m_tail->setArea([area](double) { return area; });
            m_tail->setFriction(std::getenv("ES_TAIL_F") ? std::atof(std::getenv("ES_TAIL_F")) : 0.02);
            m_tail->setRight(Pipe1D::End::BackPressure, units::pressure(1.0, units::atm));
            for (int i = 0; i < cells; ++i) {
                const double T = units::celcius(25.0), p = units::pressure(1.0, units::atm);
                m_tail->setPrimitive(i, p * units::AirMolecularMass / (constants::R * T), 0.0, p);
            }
        }
    }
}

void ExhaustSystem::destroy() {
    delete m_tail;
    m_tail = nullptr;
}

// Advance the tailpipe and exchange mass with the collector node (which loses/gains gas at its own energy
// per mol, as GasSystem::flow does). shortcut: no momentum exchange with the node, constant gamma.
void ExhaustSystem::stepTail(double dt) {
    m_tail->setLeft(Pipe1D::End::Inflow, std::max(m_system.pressure(), 1.0), std::max(m_system.temperature(), 200.0));
    m_tail->step(dt);

    double left, right;
    m_tail->takeFluxes(left, right);
    double dn = left / units::AirMolecularMass;   // moles from the node into the pipe
    if (dn > 0) dn = std::min(dn, 0.5 * m_system.n());
    else dn = std::max(dn, -0.5 * m_system.n());
    const double ePerMol = GasSystem::kineticEnergyPerMol(m_tail->temperature(0), m_system.degreesOfFreedom());
    if (dn > 0) m_system.loseN(dn, m_system.kineticEnergyPerMol());
    else if (dn < 0) m_system.gainN(-dn, ePerMol, m_system.mix());
    m_flow += -right / units::AirMolecularMass;   // moles leaving the pipe end (negative = out, as before)
    m_outflowStep += right / units::AirMolecularMass;
}

void ExhaustSystem::process(double dt) {
    GasSystem::Mix airMix;
    airMix.p_fuel = 0;
    airMix.p_inert = 1.0;
    airMix.p_o2 = 0.0;

    m_atmosphere.reset(units::pressure(1.0, units::atm), units::celcius(25.0), airMix);
    GasSystem::FlowParameters flowParams;
    flowParams.crossSectionArea_0 = m_collectorCrossSectionArea;
    flowParams.crossSectionArea_1 = units::area(10, units::m2);
    flowParams.direction_x = 1.0;
    flowParams.direction_y = 0.0;
    flowParams.dt = dt;
    flowParams.system_0 = &m_atmosphere;
    flowParams.system_1 = &m_system;
    flowParams.k_flow = m_outletFlowRate;

    if (m_tail != nullptr) {
        m_flow = 0;
        m_tailAcc += dt;
        const double h = m_tail->stableDt(0.8);
        for (int guard = 0; m_tailAcc >= h && guard < 64; ++guard) {   // cap: a blown-up state must not hang the sim
            stepTail(h);
            m_tailAcc -= h;
        }
        if (m_tailAcc >= h) m_tailAcc = 0;
    }
    else {
        m_flow = m_system.flow(flowParams);
    }

    m_system.dissipateExcessVelocity();
    m_system.updateVelocity(dt, m_velocityDecay);
}
