// Procedural node-beam car "NB-Compact": an original design sized like BeamNG's
// published Ibishu Covet 1.5 DXi (M) data (1051 kg, FWD, 88 bhp, 125 Nm), with
// tyres built from BeamNG's documented "advanced" pressure-wheel example.
#pragma once
#include <array>
#include <string>
#include <vector>

#include "nb.h"

namespace nb {

enum Zone { Z_BUMPER = 1, Z_CRUMPLE, Z_FIREWALL, Z_CABIN, Z_ROOF, Z_GLASS, Z_REAR, Z_ENGINE, Z_MOUNT,
            Z_SUSP, Z_KNUCKLE, Z_HUB, Z_TYRE, Z_PIVOT, Z_COUNT };
const char* zoneName(int z);

struct VehicleParams {
    double mass = 1051.0;          // kg (BeamNG Covet 1.5 DXi (M), published)
    double frontShare = 0.61;      // HYPOTHESIS: front axle share, typical FWD subcompact
    double wheelbase = 2.40, track = 1.40;
    // tyre (BeamNG documented advanced pressureWheel example)
    double tyreRadius = 0.28, tyreWidth = 0.135, hubRadius = 0.18, hubWidth = 0.16;
    int numRays = 16;
    double treadNodeWeight = 0.11, hubNodeWeight = 0.40;
    double tyrePSI = 30.0;         // HYPOTHESIS: road tyre pressure (doc range 25-35 psi)
    double noLoadCoef = 1.28, fullLoadCoef = 0.4, loadSensitivitySlope = 0.00019;
    double frictionCoef = 1.0, slidingFrictionCoef = 1.0;
    // Rolling-loss calibration (HYPOTHESIS, physical target Crr ~0.013 at 60 km/h): the documented
    // tyre damping is scaled down and the tread/ground contact is lightly damped.
    double tyreDampScale = 0.15;   // multiplier on the documented tyre beam damping
    double tyreContactZeta = 0.1;  // tread node / ground contact damping ratio (not documented by BeamNG)
    double hubSpringScale = 1.0;   // multiplier on the documented hub beam springs (stability, see README)
    // body crash calibration: deform force of a crumple-zone beam (N)
    double crumpleDeform = 18000;  // calibrated with the factors below by tools/calibrate_crash.py
    double strength = 1.0;         // global multiplier on body deform/strength
    double bodySpringScale = 2.0;  // multiplier on body beam stiffness (springback study, see report)
    double crumpleCap = 3.0;       // deformLimitStress of crumple beams, in units of crumpleDeform
    double bumperFactor = 0.8;     // bumper deform force relative to crumpleDeform (crush-curve shape)
    double firewallFactor = 2.4;   // firewall-zone deform force relative to crumpleDeform
    double engineSetback = 0.10;   // engine front 0.50 m behind the bumper face (stack-up timing)
    // suspension
    double springF = 23000, springR = 20000;          // wheel rate N/m (ride ~1.4 Hz)
    double dampBumpF = 800, dampReboundF = 1600, dampBumpR = 700, dampReboundR = 1400;  // HYPOTHESIS: ride damping ~0.2-0.35
    double steerMaxDeg = 35.0;
    // powertrain (88 bhp @ 5750-6500 rpm, 125 Nm @ 3150-4450 rpm: published)
    std::vector<double> gears = {3.25, 1.89, 1.30, 0.97, 0.78};  // HYPOTHESIS
    double finalDrive = 4.06;                                      // HYPOTHESIS
    double drivelineEff = 0.92;                                    // HYPOTHESIS
    double engineInertia = 0.12;                                   // kg m2, HYPOTHESIS
    double cdA = 0.61;                                             // m2, HYPOTHESIS (Cd 0.34 x 1.8 m2)
    double brakeTorqueF = 1200, brakeTorqueR = 500;                // Nm per wheel at full pedal
};

struct Wheel {
    bool front = false, steered = false, driven = false;
    double side = 1;  // +1 left, -1 right
    int axleIn = -1, axleOut = -1, lbj = -1, ubj = -1, sa = -1;
    std::vector<int> knuckle;          // non-rotating cluster
    std::vector<int> hubIn, hubOut, treadIn, treadOut;
    std::vector<int> rotating;         // hub + tread nodes
    int spring = -1, tieRod = -1;
    std::vector<int> suspBeams;        // arms, tie rod, spring, pivots
    double omega = 0;                  // spin rate about the axle (rad/s), + = forward rolling
    double load = 0;                   // ground normal force on tread nodes (N)
    double driveTorque = 0, brakeTorque = 0;
};

struct Powertrain {
    double omegaE = 0;      // engine speed rad/s
    int gear = 0;           // index into gears
    double clutch = 1;      // pedal engagement 0..1
    bool locked = false;
    double twist = 0;       // wheel-side driveline twist (rad)
    double shiftTimer = 0;
    double torqueWheel = 0; // total torque delivered to the driven axle (Nm)
    bool autoShift = true;
};

struct Controls { double throttle = 0, brake = 0, steer = 0, handbrake = 0; };

struct Vehicle {
    VehicleParams P;
    std::vector<Wheel> wheels;
    std::vector<int> body;        // structural nodes (grid + pivots)
    std::vector<int> sprung;      // body + engine
    std::vector<int> engine;
    std::vector<int> all;
    std::vector<std::array<int, 6>> stations;  // per station: lowL lowR midL midR highL highR (-1 if none)
    std::vector<double> stationX;
    int frontL = -1, frontR = -1;  // bumper face nodes
    std::vector<int> cabinRef;     // B-pillar sill nodes (length reference)
    std::vector<int> cabinFloor;   // floor nodes of stations 4-7 (accelerometer average)
    std::vector<int> frameFront, frameRear;  // cabin floor nodes for heading
    Powertrain pt;
    Controls ctl;
    double steerTarget = 0, steerRate = 2.5;  // input units per second
    double cogHeight = 0, cogX = 0;
    std::vector<int> glassBeams, latchBeams;
    int mountBeamsBegin = 0, mountBeamsEnd = 0;

    // diagnostics
    V3 forward(const Sim& s) const;
    V3 left(const Sim& s) const;
    double yaw(const Sim& s) const;
    double steerAngle(const Sim& s, const Wheel& w) const;  // rad, wheel heading vs body
    double length(const Sim& s) const;   // bumper-to-B-pillar distance along heading (m)
    double lengthSide(const Sim& s, double side) const;
    double engineRPM() const { return pt.omegaE * 60.0 / (2 * PI); }
    void updateWheelStates(const Sim& s);
    void forces(Sim& s);          // powertrain, brakes, aero, steering input
};

Vehicle buildVehicle(Sim& sim, const VehicleParams& P, V3 origin = V3(0, 0, 0));
double engineTorqueCurve(double rpm);

// wheel spin helpers
double wheelOmega(const Sim& s, const Wheel& w);
void applyWheelTorque(Sim& s, const Wheel& w, double T);

}  // namespace nb
