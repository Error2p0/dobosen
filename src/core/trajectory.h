#pragma once
#include "geometry.h"
#include <vector>

struct Limits { double vx, ax, vy, v0; };   // mm/s, mm/s2, deg/s, start speed mm/s
struct Slice { long dx, dy, speed; };       // pulses, pulses, pulses/s of the longer axis

// Slices for the card's motion buffer: strip and bender move together along
// from -> path. The slices add up exactly to the rounded target positions.
std::vector<Slice> planPath(Pt from, const std::vector<Pt>& path, const Limits& l,
                            double xppu, double yppu, double dt);
