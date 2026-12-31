// Turns contours into a list of machine operations.
#pragma once
#include "geometry.h"
#include "params.h"
#include <string>
#include <vector>

// Control points of one piece, on the drawn contour. The start point of a closed
// contour appears again as the last point.
struct CtlPt {
    Pt p; bool corner;
    double shorter;        // strip taken out at this corner, mm
    CtlPt(Pt a = Pt(), bool c = false) : p(a), corner(c), shorter(0) {}
};
struct ControlPath {
    std::vector<CtlPt> pts;
    bool closed;
    double endTurn;        // turn where the two ends meet, deg
    std::string warning;
    ControlPath() : closed(false), endTurn(0) {}
};
ControlPath buildControl(const Contour& c, const Params& p);
// What the router bit diameter alone takes out at point i of a contour.
double bitShortening(const Contour& c, size_t i, const Params& p);

enum OpType {
    OP_FEED,          // a = strip position, mm
    OP_BEND,          // a = bender angle, deg (strip stands still)
    OP_BENDPATH,      // path = (strip position, bender angle), moved together
    OP_SYNC,          // correct the strip position from the encoder
    OP_CLAMP, OP_UNCLAMP,
    OP_SPINDLE_ON, OP_SPINDLE_OFF,
    OP_SWING,         // a = cutter swing, deg
    OP_LIFT,          // a = cutter down, mm (0 = up)
    OP_DWELL,         // a = ms
    OP_PAUSE          // a = s, time to take the finished piece away
};
struct Op {
    OpType type;
    double a;
    std::vector<Pt> path;
    Op(OpType t = OP_DWELL, double v = 0) : type(t), a(v) {}
};

struct Slot { double x; double turn; int kind; bool back; double swing1, swing2; int piece; };
struct Job {
    std::vector<Op> ops;
    std::vector<Slot> slots;
    std::vector<double> pieceStart, pieceLength;
    double stripLength;     // strip that passes the cutter, mm
    std::vector<std::string> warnings;
    std::string error;
    Job() : stripLength(0) {}
};
Job planJob(const std::vector<ControlPath>& pieces, const Params& p);
// Single operations for the test buttons.
std::vector<Op> slotOps(double turn, const Params& p, bool sync);

std::string describe(const Op& op);
std::string jobText(const Job& j);
