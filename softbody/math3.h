#ifndef SOFTBODY_V_LAB_MATH3_H
#define SOFTBODY_V_LAB_MATH3_H

#include "softbody.h"
#include <cmath>

inline SbVec3 operator+(SbVec3 a, SbVec3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
inline SbVec3 operator-(SbVec3 a, SbVec3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
inline SbVec3 operator*(SbVec3 a, double s) { return {a.x * s, a.y * s, a.z * s}; }
inline SbVec3& operator+=(SbVec3& a, SbVec3 b) { return a = a + b; }
inline double dot(SbVec3 a, SbVec3 b) { return a.x*b.x + a.y*b.y + a.z*b.z; }
inline SbVec3 cross(SbVec3 a, SbVec3 b) { return {a.y*b.z-a.z*b.y, a.z*b.x-a.x*b.z, a.x*b.y-a.y*b.x}; }
inline double length(SbVec3 a) { return std::sqrt(dot(a, a)); }
inline SbVec3 unit(SbVec3 a) { return a * (1 / length(a)); }
inline bool finite(SbVec3 a) { return std::isfinite(a.x) && std::isfinite(a.y) && std::isfinite(a.z); }

#endif
