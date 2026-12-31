#include "planner.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <sstream>

static const double PI = 3.14159265358979323846;
static double sgn(double v) { return v < 0 ? -1 : 1; }

// A round router bit cannot cut a sharp corner into the acrylic: where the face has an inside corner
// it leaves a rounding of its own radius. The strip has one sharp fold, which can only sit in the
// middle of that rounding: it runs along two chords instead of into the corner.
// Outside corners come out sharp. In holes it is the other way round.
double bitShortening(const Contour& c, size_t i, const Params& p) {
    size_t n = c.pts.size();
    if (!c.closed || n < 3 || p.bitDiameter <= 0) return 0;
    double turn = turnDeg(c.pts[(i + n - 1) % n], c.pts[i], c.pts[(i + 1) % n]);
    if (std::fabs(turn) < p[SLOT_ANG]) return 0;
    bool outward = (turn > 0) == (c.area() > 0);
    if (outward != c.hole) return 0;
    // The strip lies beside the line; inside the rounding that leaves it a smaller radius.
    double r = std::max(0., p.bitDiameter / 2 + (c.hole ? p.offset : -p.offset));
    double a = std::min(std::fabs(turn), 150.) * PI / 180;
    return r * (2 * std::tan(a / 2) - 4 * std::sin(a / 4));
}

ControlPath buildControl(const Contour& c, const Params& p) {
    ControlPath r;
    r.closed = c.closed;
    std::vector<Pt> v = c.pts;
    for (size_t i = 0; i < v.size(); i++) { v[i].x *= p[XK]; v[i].y *= p[YK]; }
    if (c.closed && !v.empty()) v.push_back(v[0]);
    if (v.size() < 2) return r;
    if (c.closed) r.endTurn = turnDeg(v[v.size() - 2], v[0], v[1]);

    // Split at corners, then space points along every section by its curvature.
    double shortest = 1e9;
    size_t a = 0;
    struct Shorter {
        static double at(const Contour& c, size_t i, const Params& p) {
            i %= c.pts.size();
            const CornerFix* f = fixAt(c, c.pts[i]);
            return f ? f->shorter : bitShortening(c, i, p);
        }
    };
    const bool joint = c.closed && std::fabs(r.endTurn) >= p[SLOT_ANG];
    r.pts.push_back(CtlPt(v[0], true));
    if (joint) r.pts.back().shorter = Shorter::at(c, 0, p);
    for (size_t b = 1; b < v.size(); b++) {
        bool last = b + 1 == v.size();
        if (!last && std::fabs(turnDeg(v[b - 1], v[b], v[b + 1])) < p[SLOT_ANG]) continue;
        std::vector<double> s(1, 0);
        for (size_t i = a + 1; i <= b; i++) s.push_back(s.back() + dist(v[i - 1], v[i]));
        double L = s.back();
        shortest = std::min(shortest, L);
        struct At {
            static Pt pos(const std::vector<Pt>& v, const std::vector<double>& s, size_t a, double d) {
                size_t k = std::upper_bound(s.begin(), s.end(), d) - s.begin();
                if (k >= s.size()) return v[a + s.size() - 1];
                if (k == 0) return v[a];
                double f = (d - s[k - 1]) / (s[k] - s[k - 1]);
                Pt q = v[a + k - 1], w = v[a + k];
                return Pt(q.x + (w.x - q.x) * f, q.y + (w.y - q.y) * f);
            }
        };
        std::vector<double> at;
        double d = 0;
        while (d < L) {
            // Tightest radius over the next few millimetres decides the spacing.
            double rad = 1e9;
            for (double o = 0; o <= 4; o += 1) {
                double m = std::min(std::max(d + o, 1.5), std::max(1.5, L - 1.5));
                if (m - 1.5 < 0 || m + 1.5 > L) break;
                rad = std::min(rad, std::fabs(radius3(At::pos(v, s, a, m - 1.5), At::pos(v, s, a, m), At::pos(v, s, a, m + 1.5))));
            }
            d += p.pointSpacing(rad);
            if (d < L) at.push_back(d);
        }
        if (!at.empty() && L - at.back() < 0.6 * (at.back() - (at.size() > 1 ? at[at.size() - 2] : 0))) at.pop_back();
        for (size_t i = 0; i < at.size(); i++) r.pts.push_back(CtlPt(At::pos(v, s, a, at[i]), false));
        r.pts.push_back(CtlPt(v[b], true));
        if (!last || joint) r.pts.back().shorter = Shorter::at(c, b, p);
        a = b;
    }
    if (shortest < 5) {
        char t[120];
        std::sprintf(t, "Two corners are only %.1f mm apart; the slots will run into each other.", shortest);
        r.warning = t;
    }
    return r;
}

// Parallel contour. For closed contours a positive offset is always outside, whichever way round they run;
// for open ones it is to the right.
static std::vector<Pt> offsetPath(const ControlPath& c, double d) {
    std::vector<Pt> o;
    size_t n = c.pts.size();
    double area = 0;
    for (size_t i = 0; i + 1 < n; i++) area += c.pts[i].p.x * c.pts[i + 1].p.y - c.pts[i + 1].p.x * c.pts[i].p.y;
    if (c.closed && area < 0) d = -d;
    for (size_t i = 0; i < n; i++) {
        Pt b = c.pts[i].p;
        Pt a = i ? c.pts[i - 1].p : (c.closed ? c.pts[n - 2].p : b);
        Pt e = i + 1 < n ? c.pts[i + 1].p : (c.closed ? c.pts[1].p : b);
        double ux = b.x - a.x, uy = b.y - a.y, vx = e.x - b.x, vy = e.y - b.y;
        double lu = std::sqrt(ux * ux + uy * uy), lv = std::sqrt(vx * vx + vy * vy);
        if (lu == 0) { ux = vx; uy = vy; lu = lv; }
        if (lv == 0) { vx = ux; vy = uy; lv = lu; }
        ux /= lu; uy /= lu; vx /= lv; vy /= lv;
        double nx = uy + vy, ny = -(ux + vx), k = 1 + ux * vx + uy * vy;
        k = std::max(k, 0.1);
        o.push_back(Pt(b.x + d * nx / k, b.y + d * ny / k));
    }
    return o;
}

// ----------------------------------------------------------------- slotting

enum { SLOT_START = 0, SLOT_MID = 1, SLOT_END = 2 };

static double clampAbs(double v, double m) { return std::fabs(v) > m ? sgn(v) * m : v; }

// Cutter swing for the two flanks. A corner needs a groove of the corner angle; the
// blade itself gives blade_angle, the rest comes from swinging to both sides. At a
// piece end only one flank belongs to the piece, so both strokes use the same side.
static Slot makeSlot(double x, double turn, int kind, int piece, const Params& p) {
    Slot s;
    s.x = x; s.turn = turn; s.kind = kind; s.piece = piece;
    s.back = kind == SLOT_MID ? turn < 0 : turn < -5;
    double ang = std::fabs(turn);
    if (kind == SLOT_MID) ang = std::max(ang, p[BLADE_ANG]);
    double sw = (ang - p[BLADE_ANG]) / 2;
    bool fromBack = s.back && p[SLOT_CTL] < .5;
    bool straight = (s.back ? p[BSWING_MODE] : p[FSWING_MODE]) > .5;
    if (straight) sw = 0;
    sw = clampAbs(sw, std::max(0., fromBack ? p[BSWING_MAX] : p[FSWING_MAX]));   // negative: no swing
    if (kind == SLOT_MID) { s.swing1 = sw; s.swing2 = -sw; }
    else {
        double e = kind == SLOT_START ? sw : -sw;
        if (p[INV_ENDSWING] > .5) e = -e;
        s.swing1 = s.swing2 = e;
    }
    if (fromBack) {
        if (kind != SLOT_MID) s.swing1 = s.swing2 = 0;
        s.swing1 += 180; s.swing2 += 180;
    }
    return s;
}

static void addSlot(std::vector<Op>& o, const Slot& s, const Params& p, bool sync) {
    double base = s.back && p[SLOT_CTL] < .5 ? 180 : 0;
    double depth = s.back ? p[BACK_DOWN_STROKE] : p[DOWN_STROKE];
    bool enc = sync && p[HAS_ENC] > .5;
    o.push_back(Op(OP_DWELL, enc ? 400 : 200));
    if (enc) o.push_back(Op(OP_SYNC));
    o.push_back(Op(OP_CLAMP));
    o.push_back(Op(OP_SWING, base));
    o.push_back(Op(OP_SPINDLE_ON));
    if (p.spinUpMs > 0) o.push_back(Op(OP_DWELL, p.spinUpMs));
    for (int t = 0; t < (int)p[TIMES]; t++)
        for (size_t i = 0; i < p.seq.size(); i++) switch (p.seq[i]) {
            case 'P': o.push_back(Op(OP_SWING, s.swing1)); break;
            case 'N': o.push_back(Op(OP_SWING, s.swing2)); break;
            case 'D': o.push_back(Op(OP_LIFT, depth)); break;
            case 'U': o.push_back(Op(OP_LIFT, 0)); break;
        }
    o.push_back(Op(OP_SPINDLE_OFF));
    o.push_back(Op(OP_SWING, base));
    o.push_back(Op(OP_UNCLAMP));
    o.push_back(Op(OP_DWELL, 500));
}

std::vector<Op> slotOps(double turn, const Params& p, bool sync) {
    std::vector<Op> o;
    addSlot(o, makeSlot(0, turn, SLOT_MID, 0, p), p, sync);
    o.push_back(Op(OP_SWING, 0));
    return o;
}

// ------------------------------------------------------------------ bending

// What happens at the bender, by strip position.
struct Ev {
    enum Kind { STAND, LINE, PAUSE } kind;   // STAND: move the bender with the strip at rest
    double x, y;
    Ev(Kind k, double a, double b) : kind(k), x(a), y(b) {}
};

static void bendEvents(const ControlPath& c, const std::vector<double>& s, double start,
                       const Params& p, std::vector<Ev>& ev, double& released, bool& tooTight) {
    size_t n = c.pts.size();
    std::vector<double> rad(n, 1e9);
    for (size_t i = 1; i + 1 < n; i++)
        if (!c.pts[i].corner) {
            rad[i] = radius3(c.pts[i - 1].p, c.pts[i].p, c.pts[i + 1].p);
            if (std::fabs(rad[i]) < (rad[i] > 0 ? p.bendPos : p.bendNeg).back().second * 0.98) tooTight = true;
        }
    const double D = start + p[BEND_DIST];
    size_t i = 1;
    while (i < n) {
        if (std::fabs(rad[i]) > p[MAX_R]) { i++; continue; }
        // Run of points bent the same way, between two corners.
        bool pos = rad[i] > 0;
        size_t j = i;
        while (j + 1 < n && std::fabs(rad[j + 1]) <= p[MAX_R] && (rad[j + 1] > 0) == pos) j++;
        double sg = pos ? 1 : -1, space = pos ? p[POS_SPACE] : p[NEG_SPACE];
        std::vector<double> y(j - i + 1), x(j - i + 1);
        std::vector<char> tap(j - i + 1);
        for (size_t k = i; k <= j; k++) {
            double r = std::fabs(rad[k]);
            tap[k - i] = r < p[PAT_R];
            double f = tap[k - i] ? (pos ? p[K_POSPAT] : p[K_NEGPAT]) : (pos ? p[K_POSCONT] : p[K_NEGCONT]);
            y[k - i] = sg * std::min(p.bendAngle(r, pos) * f + space, p[MAX_BEND]);
            x[k - i] = D + s[k];
        }
        // Approach: take up the backlash one point early, then close in on the angle.
        double first = c.pts[i - 1].corner ? D + s[i - 1] : x[0];
        double lead = std::max(released, first - (s[i] - s[i - 1]));
        bool down = false;   // bender is pressed against the strip
        if (!tap[0]) {
            ev.push_back(Ev(Ev::STAND, lead, sg * space));
            if (first > lead + 1e-6) ev.push_back(Ev(Ev::LINE, first, y[0]));
            else ev.push_back(Ev(Ev::STAND, lead, y[0]));
            down = true;
        }
        for (size_t k = 0; k < x.size(); k++) {
            if (tap[k]) {
                double back = p[PAT_BACK] > .01 ? std::max(std::fabs(y[k]) - p[PAT_BACK], 0.) : space;
                ev.push_back(Ev(Ev::STAND, x[k], y[k]));
                ev.push_back(Ev(Ev::STAND, x[k], sg * back));
                down = false;
            } else {
                double at = ev.back().x;
                if (!down) ev.push_back(Ev(Ev::STAND, at, sg * space));
                if (x[k] > at + 1e-6) ev.push_back(Ev(Ev::LINE, x[k], y[k]));
                down = true;
            }
        }
        released = x.back();
        ev.push_back(Ev(Ev::STAND, released, 0));
        i = j + 1;
    }
}

// Extra or missing strip at the corners, half of it on each side. Between two corners the points keep
// their distances, except close to a shortened corner, where they move together.
static bool fitCorners(const ControlPath& c, const Params& p, std::vector<double>& s) {
    const std::vector<double> o = s;
    size_t a = 0;
    for (size_t b = 1; b < s.size(); b++) {
        if (!c.pts[b].corner) continue;
        const double L = o[b] - o[a], ca = (p.cornerComp - c.pts[a].shorter) / 2, cb = (p.cornerComp - c.pts[b].shorter) / 2;
        const double ma = ca < 0 ? std::min(-4 * ca, L / 2) : 0, mb = cb < 0 ? std::min(-4 * cb, L / 2) : 0;
        if ((ca < 0 && ma < -1.25 * ca) || (cb < 0 && mb < -1.25 * cb)) return false;
        for (size_t i = a + 1; i <= b; i++) {
            double u = o[i] - o[a], w = u + ca;
            if (u < ma) w = u * (ma + ca) / ma;
            if (i == b) w = L + ca + cb;
            else if (L - u < mb) w = L + ca + cb - (L - u) * (mb + cb) / mb;
            s[i] = s[a] + w;
        }
        a = b;
    }
    for (size_t i = 1; i < s.size(); i++) if (s[i] <= s[i - 1]) return false;
    return true;
}

Job planJob(const std::vector<ControlPath>& pieces, const Params& p) {
    Job job;
    job.error = p.unsupported();
    if (job.error.empty() && pieces.empty()) job.error = "Nothing is selected.";
    if (!job.error.empty()) return job;
    job.warnings = p.warnings();

    std::vector<Ev> ev;
    double start = 0, released = 0;
    bool tight = false, limited = false, back = false;
    for (size_t k = 0; k < pieces.size(); k++) {
        const ControlPath& c = pieces[k];
        if (c.pts.size() < 2) { job.error = "A contour has no length."; return job; }
        if (!c.warning.empty()) job.warnings.push_back(c.warning);
        std::vector<Pt> o = offsetPath(c, p.offset);
        std::vector<double> s(1, 0);
        for (size_t i = 1; i < o.size(); i++) s.push_back(s.back() + dist(o[i - 1], o[i]));
        if (!fitCorners(c, p, s)) {
            job.error = "The strip would be shortened by more than a side of this contour is long.";
            return job;
        }
        double endTurn = c.closed ? c.endTurn : p[BLADE_ANG];
        job.slots.push_back(makeSlot(start, endTurn, SLOT_START, (int)k, p));
        for (size_t i = 1; i + 1 < c.pts.size(); i++)
            if (c.pts[i].corner)
                job.slots.push_back(makeSlot(start + s[i], turnDeg(c.pts[i - 1].p, c.pts[i].p, c.pts[i + 1].p),
                                             SLOT_MID, (int)k, p));
        job.slots.push_back(makeSlot(start + s.back(), endTurn, SLOT_END, (int)k, p));
        bendEvents(c, s, start, p, ev, released, tight);
        job.pieceStart.push_back(start);
        job.pieceLength.push_back(s.back());
        double end = start + s.back() + p[BEND_DIST];
        if (k + 1 < pieces.size() && p[PAUSE_S] > 0) {
            double at = std::max(end + std::min(10., p.gap / 2), released);
            ev.push_back(Ev(Ev::PAUSE, at, 0));
            released = at;
        }
        start += s.back() + p.gap;
    }
    for (size_t i = 0; i < job.slots.size(); i++) {
        const Slot& s = job.slots[i];
        if (s.kind == SLOT_MID && std::fabs(s.turn) > p[BLADE_ANG] + 2 * (s.back ? p[BSWING_MAX] : p[FSWING_MAX]) + 2 &&
            (s.back ? p[BSWING_MODE] : p[FSWING_MODE]) < .5) limited = true;
        if (s.back && p[SLOT_CTL] < .5) back = true;
    }
    if (tight) job.warnings.push_back("Some curves are tighter than the bend table; they will come out too open.");
    if (limited) job.warnings.push_back("Some corners are sharper than the cutter can open; bend them to shape by hand.");
    if (back) job.warnings.push_back("Inside corners are slotted from the back: the cutter head turns by 180 degrees.");

    // Merge slots (at the cutter) with bends (further on) in order of strip position.
    double x = 0, y = 0, lx = 0, ly = 0;   // l*: last bender event, for splitting lines
    size_t si = 0;
    struct Out {
        static void feed(std::vector<Op>& o, double& x, double to) {
            if (to > x + 1e-6) { o.push_back(Op(OP_FEED, to)); x = to; }
        }
        static void line(std::vector<Op>& o, double& x, double& y, double tx, double ty) {
            if (tx <= x + 1e-6) return;
            if (o.empty() || o.back().type != OP_BENDPATH) o.push_back(Op(OP_BENDPATH));
            o.back().path.push_back(Pt(tx, ty));
            x = tx; y = ty;
        }
    };
    for (size_t e = 0; e <= ev.size(); e++) {
        bool last = e == ev.size();
        double ex = last ? 1e18 : ev[e].x;
        while (si < job.slots.size() && job.slots[si].x <= ex) {
            double sx = job.slots[si].x;
            if (!last && ev[e].kind == Ev::LINE)
                Out::line(job.ops, x, y, sx, ly + (ev[e].y - ly) * (sx - lx) / (ev[e].x - lx));
            else Out::feed(job.ops, x, sx);
            addSlot(job.ops, job.slots[si++], p, true);
        }
        if (last) break;
        if (ev[e].kind == Ev::LINE) Out::line(job.ops, x, y, ev[e].x, ev[e].y);
        else {
            Out::feed(job.ops, x, ev[e].x);
            if (ev[e].kind == Ev::PAUSE) job.ops.push_back(Op(OP_PAUSE, p[PAUSE_S]));
            else if (ev[e].y != y) { job.ops.push_back(Op(OP_BEND, ev[e].y)); y = ev[e].y; }
        }
        if (ev[e].kind != Ev::PAUSE) { lx = ev[e].x; ly = ev[e].y; }
    }
    double end = job.pieceStart.back() + job.pieceLength.back();
    Out::feed(job.ops, x, end + p[BEND_DIST]);
    Out::feed(job.ops, x, end + p[BEND_DIST] + p.gap);
    job.ops.push_back(Op(OP_SWING, 0));
    job.stripLength = end;
    return job;
}

// --------------------------------------------------------------------- text

std::string describe(const Op& op) {
    char b[160];
    switch (op.type) {
        case OP_FEED: std::sprintf(b, "Feed strip to %.2f mm", op.a); break;
        case OP_BEND: std::sprintf(b, "Bender to %.2f deg", op.a); break;
        case OP_BENDPATH: std::sprintf(b, "Bend while feeding to %.2f mm (%d points)", op.path.back().x, (int)op.path.size()); break;
        case OP_SYNC: return "Check strip position (encoder)";
        case OP_CLAMP: return "Clamp strip";
        case OP_UNCLAMP: return "Release strip";
        case OP_SPINDLE_ON: return "Cutter motor on";
        case OP_SPINDLE_OFF: return "Cutter motor off";
        case OP_SWING: std::sprintf(b, "Swing cutter to %.2f deg", op.a); break;
        case OP_LIFT: std::sprintf(b, op.a == 0 ? "Cutter up" : "Cutter down %.1f mm", op.a); break;
        case OP_DWELL: std::sprintf(b, "Wait %.0f ms", op.a); break;
        case OP_PAUSE: std::sprintf(b, "Pause %.0f s - take the finished piece", op.a); break;
        default: return "?";
    }
    return b;
}

std::string jobText(const Job& j) {
    std::ostringstream o;
    for (size_t i = 0; i < j.ops.size(); i++) {
        o << i + 1 << "\t" << describe(j.ops[i]) << "\r\n";
        if (j.ops[i].type == OP_BENDPATH)
            for (size_t k = 0; k < j.ops[i].path.size(); k++) {
                char b[80];
                std::sprintf(b, "\t    strip %.2f mm  bender %.2f deg\r\n", j.ops[i].path[k].x, j.ops[i].path[k].y);
                o << b;
            }
    }
    return o.str();
}
