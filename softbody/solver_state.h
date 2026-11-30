#ifndef SOFTBODY_SOLVER_STATE_H
#define SOFTBODY_SOLVER_STATE_H

#include "ccd.h"
#include <array>
#include <vector>

struct Mesh {
    std::vector<SbBinding> bindings;
    std::vector<SbFace> faces;
};

struct State {
    std::vector<SbVec3> positions, velocities;
    std::vector<SbBeamState> beams;
};

struct Influence { uint32_t node; double weight; };
struct Sample {
    std::array<Influence, 12> influences{};
    uint32_t count = 0;
    double inverse_mass = 0;
    double movable_weight = 0;
};

struct SbCore {
    std::vector<SbVec3> rest;
    std::vector<double> inverse_mass;
    std::vector<SbBeam> beam_specs;
    std::vector<double> rest_length;
    std::vector<SbTet> tetrahedra;
    std::vector<double> rest_determinants;
    Mesh visual, collision;
    ccd::World world;
    std::vector<Sample> samples;
    State state;
    SbCcdStats ccd_stats{0,0,0,0,0,0,-1};
};

#endif
