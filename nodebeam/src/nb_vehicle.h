// Procedural node-beam car "NB-Compact": an original design sized like BeamNG's
// published Ibishu Covet 1.5 DXi (M) data (1051 kg, FWD, 88 bhp, 125 Nm), with
// tyres built from BeamNG's documented "advanced" pressure-wheel example.
#pragma once
#include <array>
#include <string>
#include <vector>

#include "nb.h"
#include "nb_body.h"

namespace nb {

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
    // dry-asphalt grip: peak and locked-wheel levels (HYPOTHESIS, targets in reference/physical.json)
    double frictionCoef = 0.94, slidingFrictionCoef = 0.70, stribeckSpeed = 9.0;
    bool smoothTread = true;       // extra contact points on the tread arcs between nodes
    // Rolling-loss calibration (HYPOTHESIS, physical target Crr ~0.013 at 60 km/h): the documented
    // tyre damping is scaled down and the tread/ground contact is lightly damped.
    double tyreDampScale = 0.15;   // multiplier on the documented tyre beam damping
    double tyreContactZeta = 0.2;  // tread node / ground contact damping ratio (not documented by BeamNG)
    // Rubber loses the same energy per cycle at any frequency (hysteresis), so the viscous beam
    // damping is divided by the wheel spin above this speed (m/s at the tread). 0 = plain viscous.
    double hystereticSpeed = 8.0;
    double hubSpringScale = 1.0;   // multiplier on the documented hub beam springs (stability, see README)
    // body: crush force of the first (bumper) and last (firewall) front bay, N. Set by
    // tools/calibrate_crash.py on the calibration speeds only.
    double crushF0 = 90e3, crushF1 = 200e3;
    double rearF0 = 130e3, rearF1 = 90e3;  // same for the rear bays
    double strength = 1.0;         // global multiplier on body forces
    double bayStiffness = 6.0e7;   // axial stiffness of one bay, N/m (sets the springback)
    double bumperStiffness = 3.0e6;  // first bay (cover, foam, crush cans), N/m
    double springGrowth = 1.5;     // stiffening exponent of crushed beams (see Material)
    double crumpleCap = 2.0;       // hardened threshold limit of crushed beams, in units of the initial one
    double minRest = 0.18;         // solid height of a crushed beam
    double tensionRatio = 3.0;     // body members stretch at this multiple of their folding force
    double solidVolume = 0.22, solidBulk = 8.0e6;  // compacted structure (see CrushCell)
    double sideForce = 20e3, doorForce = 6e3, doorMembrane = 0.65;  // side structure, see BodyParams
    double engineSetback = 0.0;    // m; 0 puts the engine front 0.40 m behind the bumper face
    // suspension
    double springF = 23000, springR = 20000;          // wheel rate N/m (ride ~1.4 Hz)
    double dampBumpF = 800, dampReboundF = 1600, dampBumpR = 700, dampReboundR = 1400;  // HYPOTHESIS: ride damping ~0.2-0.35
    double antiRollF = 9000, antiRollR = 5000;  // anti-roll bars, N m per rad of body roll (HYPOTHESIS: roll gradient ~5.5 deg/g)
    double steerMaxDeg = 35.0;
    // powertrain (88 bhp @ 5750-6500 rpm, 125 Nm @ 3150-4450 rpm: published)
    std::vector<double> gears = {3.25, 1.89, 1.30, 0.97, 0.78};  // HYPOTHESIS
    double finalDrive = 4.06;                                      // HYPOTHESIS
    double drivelineEff = 0.92;                                    // HYPOTHESIS
    double engineInertia = 0.12;                                   // kg m2, HYPOTHESIS
    double cdA = 0.61;                                             // m2, HYPOTHESIS (Cd 0.34 x 1.8 m2)
    double brakeTorqueF = 1350, brakeTorqueR = 320;                // Nm per wheel at full pedal: front wheels lock first
    bool abs = false;                                              // slip-controlled brake pressure, one channel per wheel
};

struct Wheel {
    bool front = false, steered = false, driven = false;
    double side = 1;  // +1 left, -1 right
    int axleIn = -1, axleOut = -1, lbj = -1, ubj = -1, sa = -1;
    std::vector<int> knuckle;          // non-rotating cluster
    std::vector<int> hubIn, hubOut, treadIn, treadOut;
    std::vector<int> rotating;         // hub + tread nodes
    int spring = -1, tieRod = -1;
    int dampGroup = -1;                // index in Sim::dampScale
    int barPivot = -1;                 // body end of the anti-roll bar
    std::vector<int> suspBeams;        // arms, tie rod, spring, pivots
    double omega = 0;                  // spin rate about the axle (rad/s), + = forward rolling
    double load = 0;                   // ground normal force on tread nodes (N)
    double driveTorque = 0, brakeTorque = 0;
    double pressure = 1;               // anti-lock modulation of the brake torque, 0..1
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
    Body shell;                   // stations and rows of the body grid
    int frontL = -1, frontR = -1;  // bumper face nodes
    std::vector<int> cabinRef;     // B-pillar sill nodes (length reference)
    std::vector<int> cabinFloor;   // floor nodes from the A-pillar to the rear bulkhead (accelerometer average)
    std::vector<int> firewallLow, toePan;  // sill ends and inner firewall nodes (intrusion)
    std::vector<int> frameFront, frameRear;  // cabin floor nodes for heading
    Powertrain pt;
    Controls ctl;
    double steerTarget = 0, steerRate = 2.5;  // input units per second
    double cogHeight = 0, cogX = 0;
    std::vector<int> glassBeams;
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
// Turn a vehicle about the vertical axis of the origin, then move it.
void placeVehicle(Sim& sim, const Vehicle& veh, double yaw, V3 shift);
// Same velocity for the whole vehicle along its heading, wheels rolling on the ground.
void setSpeed(Sim& sim, Vehicle& veh, double speed, double groundZ);
// Let the body, the tyres and the engine touch the other vehicles.
void addVehicleSkin(Sim& sim, const Vehicle& veh, int group);
double engineTorqueCurve(double rpm);

// wheel spin helpers
double wheelOmega(const Sim& s, const Wheel& w);
void applyWheelTorque(Sim& s, const Wheel& w, double T);

}  // namespace nb
