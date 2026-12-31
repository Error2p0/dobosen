#include "../src/core/geometry.h"
#include "../src/core/planner.h"
#include "../src/core/trajectory.h"
#include "../src/machine/controller.h"
#include "../src/machine/simcard.h"
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <time.h>
#include <unistd.h>

static int fails = 0, checks = 0;
#define CHECK(c) do { checks++; if (!(c)) { fails++; std::printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #c); } } while (0)
#define NEAR(a, b, t) do { checks++; double A = (a), B = (b); if (!(std::fabs(A - B) <= (t))) { fails++; \
    std::printf("FAIL %s:%d  %s = %g, expected %g\n", __FILE__, __LINE__, #a, A, B); } } while (0)

static std::string slurp(const std::string& n) {
    std::ifstream f(("tests/data/" + n).c_str(), std::ios::binary);
    std::stringstream s; s << f.rdbuf();
    if (s.str().empty()) { std::printf("missing %s\n", n.c_str()); std::exit(2); }
    return s.str();
}

static Params machine() {
    Params p;
    CHECK(parseSysIni(slurp("SYS_1.ini"), p) == "");
    CHECK(parseTable(slurp("bend_table.ini"), p.bendPos) == "");
    p.bendNeg = p.bendPos;
    CHECK(parseSpacing(slurp("spacing.ini"), p.spacing) == "");
    parseFormText(slurp("formtext.ini"), p);
    return p;
}

// ------------------------------------------------------------------ settings

static void testParams() {
    Params p = machine();
    NEAR(p[X_PPU], 157.952513532628, 1e-9); NEAR(p[Y_ZOFF], -70, 0); NEAR(p[A_ZOFF], 34, 0);
    NEAR(p[BEND_DIST], 301, 0); NEAR(p[ENC_PPU], 106.395709395781, 1e-9); NEAR(p[BACK2FRONT_ANG], 0, 0);
    NEAR(p[FSWING_MAX], 14.5, 0); NEAR(p[MAX_R], 550, 0); NEAR(p[FEED_ZERO], 303, 0);
    CHECK(p.seq == "PDNU"); NEAR(p.offset, 0.6, 1e-12); NEAR(p.gap, 20, 0);
    CHECK(p.unsupported() == ""); CHECK(p.warnings().empty());
    NEAR(p.bendAngle(560, true), 16, 1e-9); NEAR(p.bendAngle(5000, true), 16, 1e-9);
    NEAR(p.bendAngle(25, true), 32, 1e-9); NEAR(p.bendAngle(1, true), 52, 1e-9);
    NEAR(p.pointSpacing(30), 1.5, 0); NEAR(p.pointSpacing(1e9), 4, 0);
    Params q;
    q.v[X_PPU] = 1; q.bendPos.clear(); q.seq = "X";
    CHECK(loadConfig(saveConfig(p), q) == "");
    for (int i = 0; i < PARAM_COUNT; i++) if (i != SEQ) NEAR(q.v[i], p.v[i], 1e-9 * std::fabs(p.v[i]));
    CHECK(q.seq == p.seq && q.bendPos.size() == p.bendPos.size() && q.spacing.size() == p.spacing.size());
    CHECK(parseSysIni("1\n2\n", q) != ""); CHECK(parseTable("10, 5\n9, 4\n", q.bendPos) != "");
    q.v[UPDN_CTL] = 0; CHECK(q.unsupported() != "");
    q = p; q.seq = "PD"; CHECK(q.unsupported() != "");
}

// ------------------------------------------- comparison with the original job

static ControlPath originalPoints(const char* file) {
    std::istringstream f(slurp(file));
    std::string line;
    ControlPath c;
    c.closed = true;
    while (std::getline(f, line)) {
        double x, y; int t;
        if (line.compare(0, 6, "SPLINE") == 0) {
            if (c.pts.empty()) c.endTurn = -std::atof(line.c_str() + 6);   // original counts left turns negative
            else break;
            continue;
        }
        if (std::sscanf(line.c_str(), "%lf %lf %d", &x, &y, &t) != 3) continue;
        if (t == 2) continue;
        if (t == 1 && !c.pts.empty() && c.pts.back().corner && dist(c.pts.back().p, Pt(x, y)) < 1e-9) continue;
        c.pts.push_back(CtlPt(Pt(x, y), t == 1));
    }
    return c;
}

struct Rec { char k; double x, v; };   // one machine action at strip position x

static std::vector<Rec> originalJob() {
    std::istringstream f(slurp("original_job.dat"));
    const double K = 3.4309 / 16.2;   // the random factor hiding the bend angles in this file
    std::vector<Rec> r;
    std::string l;
    double x = 0;
    bool body = false;
    while (std::getline(f, l)) {
        if (l.compare(0, 9, "G92 X0 Y0") == 0) { body = true; continue; }
        if (!body) continue;
        size_t p;
        double nx = x;
        if ((p = l.find('X')) != std::string::npos) nx = std::atof(l.c_str() + p + 1);
        x = nx;
        Rec a = {0, x, 0};
        if ((p = l.find('Y')) != std::string::npos) { a.k = 'Y'; a.v = std::atof(l.c_str() + p + 1) / K; }
        else if ((p = l.find('Z')) != std::string::npos) { a.k = 'Z'; a.v = std::atof(l.c_str() + p + 1); }
        else if (l[0] == 'A') { a.k = 'A'; a.v = std::atof(l.c_str() + 1); }
        else if (l[0] == 'M') { a.k = 'M'; a.v = std::atof(l.c_str() + 1); }
        else continue;
        r.push_back(a);
    }
    return r;
}

static std::vector<Rec> flat(const Job& j) {
    std::vector<Rec> r;
    double x = 0;
    for (size_t i = 0; i < j.ops.size(); i++) {
        const Op& o = j.ops[i];
        Rec a = {'M', x, 0};
        switch (o.type) {
            case OP_FEED: x = o.a; continue;
            case OP_BEND: a.k = 'Y'; a.v = o.a; break;
            case OP_BENDPATH:
                for (size_t k = 0; k < o.path.size(); k++) { Rec b = {'Y', o.path[k].x, o.path[k].y}; r.push_back(b); x = b.x; }
                continue;
            case OP_SYNC: a.v = 34; break;
            case OP_CLAMP: a.v = 16; break;
            case OP_UNCLAMP: a.v = 17; break;
            case OP_SPINDLE_ON: a.v = 10; break;
            case OP_SPINDLE_OFF: a.v = 11; break;
            case OP_SWING: a.k = 'A'; a.v = o.a; break;
            case OP_LIFT: a.k = 'Z'; a.v = o.a; break;
            default: continue;
        }
        r.push_back(a);
    }
    return r;
}

static void testAgainstOriginal() {
    Params p = machine();
    ControlPath c = originalPoints("original_points.dat");
    CHECK(c.pts.size() > 40);
    Job j = planJob(std::vector<ControlPath>(1, c), p);
    CHECK(j.error == ""); CHECK(j.slots.size() == 3);
    NEAR(j.pieceLength[0], 200.3128, 0.002);   // length of the original's own offset contour

    std::vector<Rec> a = originalJob(), b = flat(j);
    // Slotting: identical sequence, positions and angles.
    std::vector<Rec> sa, sb;
    for (size_t i = 0; i < a.size(); i++) if (a[i].k != 'Y') sa.push_back(a[i]);
    for (size_t i = 0; i < b.size(); i++) if (b[i].k != 'Y') sb.push_back(b[i]);
    sa.pop_back();   // the original ends with one more encoder correction
    CHECK(sa.size() == sb.size());
    for (size_t i = 0; i < sa.size() && i < sb.size(); i++) {
        CHECK(sa[i].k == sb[i].k);
        NEAR(sb[i].x, sa[i].x, 0.002);
        NEAR(sb[i].v, sa[i].v, 0.001);
    }
    // Bending: every position and angle of the original must lie on our profile.
    std::vector<Rec> ya, yb;
    for (size_t i = 0; i < a.size(); i++) if (a[i].k == 'Y') ya.push_back(a[i]);
    for (size_t i = 0; i < b.size(); i++) if (b[i].k == 'Y') yb.push_back(b[i]);
    int matched = 0;
    for (size_t i = 0; i < ya.size(); i++) {
        double best = 1e9;
        for (size_t k = 0; k < yb.size(); k++)
            if (std::fabs(yb[k].x - ya[i].x) < 0.01) best = std::min(best, std::fabs(yb[k].v - ya[i].v));
        if (best < 0.05) matched++;
        else std::printf("  original only: strip %.3f bender %.3f\n", ya[i].x, ya[i].v);
    }
    std::printf("  bend steps: original %d, ours %d, identical %d\n", (int)ya.size(), (int)yb.size(), matched);
    // The rest is how the bender approaches and leaves a curve; no curve point may differ.
    CHECK(matched >= 36);
}

// ------------------------------------------------------------------- drawings

static std::string dxf(const std::string& body) {
    return "0\nSECTION\n2\nENTITIES\n" + body + "0\nENDSEC\n0\nEOF\n";
}

static void testGeometry() {
    Drawing d;
    CHECK(loadDxf(dxf("0\nLINE\n10\n0\n20\n0\n11\n100\n21\n0\n0\nLINE\n10\n100\n20\n50\n11\n100\n21\n0\n"
                      "0\nLINE\n10\n0\n20\n50\n11\n0\n21\n0\n0\nLINE\n10\n0\n20\n50\n11\n100\n21\n50\n"
                      "0\nCIRCLE\n10\n50\n20\n25\n40\n15\n"), d) == "");
    CHECK(d.contours.size() == 2);
    CHECK(d.contours[0].closed && !d.contours[0].hole); NEAR(d.contours[0].area(), 5000, 1e-6);
    CHECK(d.contours[1].closed && d.contours[1].hole); NEAR(d.contours[1].area(), M_PI * 225, 1.5);
    Params p = machine();
    ControlPath c = buildControl(d.contours[0], p);
    int corners = 0;
    for (size_t i = 0; i < c.pts.size(); i++) corners += c.pts[i].corner;
    CHECK(corners == 5); NEAR(c.endTurn, 90, 1e-9);

    // Rounded rectangle: R20 stays an arc, R1 becomes a corner. Bulge = tan(22.5 deg).
    for (int k = 0; k < 2; k++) {
        double r = k ? 1 : 20, w = 200, h = 100;
        std::ostringstream o;
        double v[8][3] = {{r, 0, 0}, {w - r, 0, .41421356}, {w, r, 0}, {w, h - r, .41421356},
                          {w - r, h, 0}, {r, h, .41421356}, {0, h - r, 0}, {0, r, .41421356}};
        o << "0\nLWPOLYLINE\n90\n8\n70\n1\n";
        for (int i = 0; i < 8; i++) o << "10\n" << v[i][0] << "\n20\n" << v[i][1] << "\n42\n" << v[i][2] << "\n";
        Drawing e;
        CHECK(loadDxf(dxf(o.str()), e) == ""); CHECK(e.contours.size() == 1);
        NEAR(e.contours[0].length(), k ? 600 : 2 * (w + h) - 8 * r + 2 * M_PI * r, 0.1);   // R1 is squared off
        ControlPath cp = buildControl(e.contours[0], p);
        corners = 0; double rmin = 1e9;
        for (size_t i = 0; i < cp.pts.size(); i++) {
            corners += cp.pts[i].corner;
            if (i && i + 1 < cp.pts.size() && !cp.pts[i].corner)
                rmin = std::min(rmin, std::fabs(radius3(cp.pts[i - 1].p, cp.pts[i].p, cp.pts[i + 1].p)));
        }
        CHECK(corners == (k ? 5 : 2));
        if (!k) NEAR(rmin, 20, 0.5);
        std::vector<ControlPath> one(1, cp);
        Job j = planJob(one, p);
        CHECK(j.error == ""); CHECK(j.slots.size() == (k ? 5u : 2u));
    }
    Drawing s;   // quadratic B-spline half circle-like arc, and a file without anything useful
    CHECK(loadDxf(dxf("0\nSPLINE\n70\n8\n71\n2\n72\n6\n73\n3\n40\n0\n40\n0\n40\n0\n40\n1\n40\n1\n40\n1\n"
                      "10\n0\n20\n0\n10\n50\n20\n50\n10\n100\n20\n0\n"), s) == "");
    CHECK(s.contours.size() == 1 && !s.contours[0].closed);
    double top = 0; for (size_t i = 0; i < s.contours[0].pts.size(); i++) top = std::max(top, s.contours[0].pts[i].y);
    NEAR(top, 25, 0.01);
    Drawing z; CHECK(loadDxf(dxf("0\nTEXT\n1\nhello\n"), z) != ""); CHECK(loadDxf("garbage", z) != ""); CHECK(loadDxf("", z) != "");
    Drawing q; CHECK(loadPlt("IN;SP1;PU0,0;PD4000,0,4000,4000,0,4000,0,0;PU;", q) == "");
    CHECK(q.contours.size() == 1 && q.contours[0].closed); NEAR(q.contours[0].length(), 400, 1e-6);
    // The drawing the original job came from.
    Drawing real; CHECK(loadDxf(slurp("original_drawing.dxf"), real) == "");
    bool found = false;
    for (size_t i = 0; i < real.contours.size(); i++) if (std::fabs(real.contours[i].length() - 197.6) < 1.5) found = true;
    std::printf("  original drawing: %d contours\n", (int)real.contours.size());
    CHECK(found);
    // Loading that drawing and planning the same contour gives the original's slots.
    for (size_t i = 0; i < real.contours.size(); i++) {
        if (!real.contours[i].hole) continue;
        CHECK(real.contours[i].area() > 0);
        Job j = planJob(std::vector<ControlPath>(1, buildControl(real.contours[i], p)), p);
        CHECK(j.slots.size() == 3); NEAR(j.pieceLength[0], 200.31, 0.3);
        for (size_t k = 0; k < j.slots.size(); k++) { CHECK(!j.slots[k].back); NEAR(std::fabs(j.slots[k].swing1), 14.19, 0.35); }   // finer curve points than the original
    }
}

static void testInsideCorner() {
    Drawing d;   // L shape: one inside corner
    CHECK(loadPlt("PU0,0;PD8000,0,8000,4000,4000,4000,4000,8000,0,8000,0,0;PU;", d) == "");
    Params p = machine();
    Job j = planJob(std::vector<ControlPath>(1, buildControl(d.contours[0], p)), p);
    int back = 0; bool turned = false;
    for (size_t i = 0; i < j.slots.size(); i++) if (j.slots[i].back) { back++; NEAR(j.slots[i].swing1, 180, 1e-9); }
    for (size_t i = 0; i < j.ops.size(); i++) if (j.ops[i].type == OP_SWING && j.ops[i].a == 180) turned = true;
    CHECK(back == 1); CHECK(turned); CHECK(j.slots.size() == 7);
    p.v[SLOT_CTL] = 1;
    j = planJob(std::vector<ControlPath>(1, buildControl(d.contours[0], p)), p);
    for (size_t i = 0; i < j.ops.size(); i++) if (j.ops[i].type == OP_SWING) CHECK(std::fabs(j.ops[i].a) <= 14.5);
}

// Any start and either direction: same size, same slots, only seen from the other side.
static void testStartAndDirection() {
    Params p = machine();
    p.offset = 0.6;
    Drawing d;
    CHECK(loadPlt("PU0,0;PD8000,0,8000,4000,4000,4000,4000,8000,0,8000,0,0;PU;", d) == "");
    const size_t n = d.contours[0].pts.size();
    CHECK(n == 6);
    for (int turn = 0; turn < 2; turn++)
        for (size_t i = 0; i < n; i++) {
            Contour c = d.contours[0];
            setStart(c, i);
            Pt start = c.pts[0];
            if (turn) reverseContour(c);
            NEAR(dist(c.pts[0], start), 0, 0);                        // turning round keeps the start
            Job j = planJob(std::vector<ControlPath>(1, buildControl(c, p)), p);
            CHECK(j.error == ""); CHECK(j.slots.size() == 7); NEAR(j.pieceLength[0], 804.8, 1e-6);
            int back = 0;
            for (size_t k = 1; k + 1 < j.slots.size(); k++) back += j.slots[k].back;
            bool inside = start.x == 100 && start.y == 100;           // the inside corner is the joint
            CHECK(back == (turn ? (inside ? 5 : 4) : (inside ? 0 : 1)));
        }
    Contour c = d.contours[0];
    size_t k = splitEdge(c, 0, 0.25);
    CHECK(c.pts.size() == n + 1); setStart(c, k);
    Job j = planJob(std::vector<ControlPath>(1, buildControl(c, p)), p);
    NEAR(j.pieceLength[0], 804.8, 1e-6); CHECK(j.slots.size() == 8);  // six corners and both ends
    CHECK(splitEdge(c, 1, 0.0001) == 1 && splitEdge(c, 1, 0.9999) == 2 && c.pts.size() == n + 1);
}

static void testTrajectory() {
    Limits l = {133.3, 2374, 133.3, 6.3};
    std::vector<Pt> path;
    path.push_back(Pt(5, 30)); path.push_back(Pt(60, 35)); path.push_back(Pt(61, -20)); path.push_back(Pt(200, -25));
    std::vector<Slice> s = planPath(Pt(0, 16.2), path, l, 157.95, 166.67, 0.01);
    long x = 0, y = 0; double t = 0, vlast = 0;
    for (size_t i = 0; i < s.size(); i++) {
        x += s[i].dx; y += s[i].dy;
        double m = std::max(std::labs(s[i].dx), std::labs(s[i].dy)), dt = m / s[i].speed, v = s[i].dx / 157.95 / dt;
        t += dt;
        CHECK(s[i].dx >= 0); CHECK(v < 133.3 * 1.1); CHECK(std::fabs(s[i].dy / 166.67 / dt) < 133.3 * 1.1);
        if (dt > 0.004) { CHECK(std::fabs(v - vlast) < 2374 * 0.011 + 12); vlast = v; }
    }
    CHECK(x == std::lround(200 * 157.95)); CHECK(y == std::lround(-25 * 166.67) - std::lround(16.2 * 166.67));
    CHECK(t > 1.9 && t < 3.5);
}

// --------------------------------------------------------- simulated machine

struct FakeClock : Clock {
    double t;
    FakeClock() : t(0) {}
    double now() { return t; }
    void sleepMs(double ms) { t += ms / 1000; }
};
struct Rig {
    Params p; FakeClock clk; SimCard sim; Controller ctl;
    static std::vector<std::string>& lines() { static std::vector<std::string> l; return l; }
    static void log(void*, const std::string& s) { lines().push_back(s); }
    explicit Rig(const Params& q) : p(q), sim(clk, q), ctl(sim, clk, q, log, 0) { lines().clear(); }
    Status run(const Command& c) { ctl.execute(c); return ctl.status(); }
    Status job(const Job& j) { Command c(CMD_RUN); c.ops = j.ops; return run(c); }
    void clean() { for (size_t i = 0; i < sim.violations.size(); i++) { CHECK(!"unsafe"); std::printf("  unsafe: %s\n", sim.violations[i].c_str()); } }
};

// Strip profiles: flat (group 1) and folded edge (group 2) of the original program, and new ones.
static void testMaterials() {
    Params edged = machine(), p = edged;
    CHECK(parseSysIni(slurp("SYS_0.ini"), p) == ""); parseFormText(slurp("formtext_0.ini"), p);
    CHECK(p.unsupported() == ""); NEAR(p[FSWING_MAX], -20.5, 0); NEAR(p.offset, 0, 0);
    ControlPath c = originalPoints("original_points.dat");
    std::vector<ControlPath> one(1, c);
    Job j = planJob(one, p);
    CHECK(j.error == "" && j.slots.size() == 3);
    double drawn = 0;
    for (size_t i = 1; i < c.pts.size(); i++) drawn += dist(c.pts[i - 1].p, c.pts[i].p);
    NEAR(j.pieceLength[0], drawn, 1e-6);
    for (size_t i = 0; i < j.ops.size(); i++) if (j.ops[i].type == OP_SWING) NEAR(j.ops[i].a, 0, 0);   // straight slots
    { Rig r(p); r.run(Command(CMD_HOME)); CHECK(r.job(j).message == "Job finished."); CHECK(r.sim.cuts.size() == 3); r.clean(); }

    // The settings file written by version 1.2 keeps both kinds of strip.
    Params q;
    CHECK(loadConfig(slurp("config_1_2.ini"), q) == "");
    CHECK(q.profiles.size() == 2 && q.current == 0 && q.profiles[0].name == "Flat strip" && q.profiles[1].name == "Folded edge strip");
    NEAR(q[FSWING_MODE], 1, 0); NEAR(q.offset, 0, 0); NEAR(q[Z_PPU], 36.23636363, 1e-9); NEAR(q[TIMES], 1, 0); NEAR(q.cutSpeed, 20000, 0);
    q.selectProfile(1); NEAR(q[FSWING_MODE], 0, 0); NEAR(q[FSWING_MAX], 14.5, 0); NEAR(q.offset, .6, 1e-9); NEAR(q[TIMES], 1, 0); NEAR(q[X_AUTOV], 8000, 0);

    q.addProfile("Hlinik 0.8 \xC4\x8D");
    q.thickness = 0.8; q.width = 80; q.v[K_POSCONT] = 1.1; q.v[X_PPU] = 160; q.cutSpeed = 5000;
    Params t;
    CHECK(loadConfig(saveConfig(q), t) == ""); CHECK(t.profiles.size() == 3 && t.current == 2 && t.profiles[2].name == q.profiles[2].name);
    NEAR(t.thickness, .8, 1e-12); NEAR(t.width, 80, 0); NEAR(t[K_POSCONT], 1.1, 1e-12); NEAR(t.cutSpeed, 5000, 0);
    t.selectProfile(0); NEAR(t[K_POSCONT], 1, 0); NEAR(t.thickness, 0, 0); NEAR(t[X_PPU], 160, 0);   // calibration is shared
    t.selectProfile(2); NEAR(t.thickness, .8, 1e-12);
    t.removeProfile(2); CHECK(t.profiles.size() == 2 && t.current == 1); t.removeProfile(0); t.removeProfile(0); CHECK(t.profiles.size() == 1);

    // Extra length: a rectangle has four corners, the one at the joint shared by both ends.
    Drawing d; CHECK(loadPlt("PU0,0;PD8000,0,8000,4000,0,4000,0,0;PU;", d) == "");
    std::vector<ControlPath> rect(1, buildControl(d.contours[0], p));
    p.cornerComp = 0.5;
    Job k = planJob(rect, p);
    NEAR(k.pieceLength[0], 602, 1e-6); NEAR(k.slots[1].x - k.slots[0].x, k.slots[3].x - k.slots[2].x, 1e-6);
    p.cornerComp = -150; CHECK(planJob(rect, p).error != ""); p.cornerComp = 0;
    p.width = 150; p.v[DOWN_STROKE] = 100; CHECK(p.warnings().size() == 2); p.width = 0; p.v[DOWN_STROKE] = 178;

    // Test arc: too open means stronger; the corrected value would have given the wanted radius.
    p.v[K_POSCONT] = p.v[K_POSPAT] = 1;
    CHECK(applyArcResult(p, 50, 60, true) == ""); CHECK(p[K_POSCONT] > 1 && p[K_POSCONT] < 1.1); NEAR(p[K_NEGCONT], 1, 0);
    NEAR(p.bendAngle(60, true) * p[K_POSCONT], p.bendAngle(50, true), 1e-9);
    CHECK(applyArcResult(p, 50, 45, false) == ""); CHECK(p[K_NEGCONT] < 1);
    CHECK(applyArcResult(p, 50, 5000, true) != ""); CHECK(applyArcResult(p, 20, 300, true) != "");

    // Cutting speed: the way down takes longer, the way up does not.
    Params slow = machine(); slow.cutSpeed = 2000;
    Rig a(machine()), b(slow);
    Command op(CMD_OPS); op.ops = slotOps(90, slow, false);
    a.run(Command(CMD_HOME)); b.run(Command(CMD_HOME));
    double ta = a.clk.t, tb = b.clk.t;
    a.run(op); b.run(op); ta = a.clk.t - ta; tb = b.clk.t - tb;
    NEAR(tb - ta, 178 / 2000. * 60 - 178 / 20000. * 60, 0.1); b.clean();
}

// Corners made shorter for faces cut with a round router bit.
static void testShorterCorners() {
    Params p = machine();
    p.offset = 0;
    Drawing d;   // L with a square hole
    CHECK(loadPlt("PU0,0;PD8000,0,8000,4000,4000,4000,4000,8000,0,8000,0,0;PU;PU400,400;PD2000,400,2000,2000,400,2000,400,400;PU;", d) == "");
    CHECK(d.contours.size() == 2 && !d.contours[0].hole && d.contours[1].hole);
    Contour l = d.contours[0], h = d.contours[1];
    NEAR(planJob(std::vector<ControlPath>(1, buildControl(l, p)), p).pieceLength[0], 800, 1e-6);
    p.bitDiameter = 6;
    const double one = 3 * (2 - 4 * std::sin(M_PI / 8));                       // 1.41 mm at a right angle
    NEAR(one, 1.408, 0.001);
    for (int turn = 0; turn < 2; turn++)
        for (size_t i = 0; i < 6; i++) {                                       // one inside corner; four in the hole
            Contour c = l;
            setStart(c, i);
            if (turn) reverseContour(c);
            Job j = planJob(std::vector<ControlPath>(1, buildControl(c, p)), p);
            NEAR(j.pieceLength[0], 800 - one, 1e-6); CHECK(j.slots.size() == 7);
        }
    Job j = planJob(std::vector<ControlPath>(1, buildControl(h, p)), p);
    NEAR(j.pieceLength[0], 160 - 4 * one, 1e-6);
    for (size_t k = 1; k < j.slots.size(); k++) NEAR(j.slots[k].x - j.slots[k - 1].x, 40 - one, 1e-6);   // evenly
    p.offset = 0.4; NEAR(planJob(std::vector<ControlPath>(1, buildControl(l, p)), p).pieceLength[0], 800 + 8 * .4 - one * 2.6 / 3, 1e-6); p.offset = 0;

    // One corner by hand: found again after turning, a new start and scaling; 0 switches the automatic value off.
    Drawing e = d;
    Pt corner(0, 0), inner(100, 100);
    setFix(e.contours[0], corner, 5);
    setFix(e.contours[0], inner, 0);
    reverseContour(e.contours[0]); setStart(e.contours[0], 2);
    scaleDrawing(e, 2, 2);
    j = planJob(std::vector<ControlPath>(1, buildControl(e.contours[0], p)), p);
    NEAR(j.pieceLength[0], 1600 - 5, 1e-6);
    for (size_t i = 0; i < 6; i++) { Contour c = e.contours[0]; setStart(c, i); NEAR(planJob(std::vector<ControlPath>(1, buildControl(c, p)), p).pieceLength[0], 1595, 1e-6); }
    clearFix(e.contours[0], Pt(200, 200));
    NEAR(planJob(std::vector<ControlPath>(1, buildControl(e.contours[0], p)), p).pieceLength[0], 1595 - one, 1e-6);
    setFix(l, corner, 300); CHECK(planJob(std::vector<ControlPath>(1, buildControl(l, p)), p).error != "");

    // Curves next to a shortened corner stay in order and the job runs.
    Drawing real; CHECK(loadDxf(slurp("original_drawing.dxf"), real) == "");
    p.bitDiameter = 12;
    std::vector<ControlPath> all;
    for (size_t i = 0; i < real.contours.size(); i++) all.push_back(buildControl(real.contours[i], p));
    Job q = planJob(all, p); CHECK(q.error == "");
    Rig r(p); r.run(Command(CMD_HOME)); CHECK(r.job(q).message == "Job finished."); CHECK(r.sim.cuts.size() == q.slots.size()); r.clean();
}

static Job letters(const Params& p) {
    Drawing d;   // L with an inside corner, a disc, a large ring: jobs overlap at the bender
    CHECK(loadDxf(dxf("0\nLWPOLYLINE\n70\n1\n10\n0\n20\n0\n10\n300\n20\n0\n10\n300\n20\n80\n10\n80\n20\n80\n10\n80\n20\n400\n10\n0\n20\n400\n"
                      "0\nCIRCLE\n10\n600\n20\n200\n40\n120\n0\nCIRCLE\n10\n600\n20\n200\n40\n60\n0\nCIRCLE\n10\n900\n20\n0\n40\n12\n"), d) == "");
    std::vector<ControlPath> c;
    for (size_t i = 0; i < d.contours.size(); i++) c.push_back(buildControl(d.contours[i], p));
    CHECK(c.size() == 4);
    return planJob(c, p);
}

static void testMachine() {
    Params p = machine();
    {
        Rig r(p);
        Job j = planJob(std::vector<ControlPath>(1, originalPoints("original_points.dat")), p);
        CHECK(r.job(j).state == ST_FAULT);                       // refuses before homing
        Status s = r.run(Command(CMD_HOME));
        CHECK(s.state == ST_IDLE && s.homed);
        for (int a = AX_BEND; a <= AX_SWING; a++) NEAR(r.sim.truePos(a), 0, 60);   // real zero, about 0.4 deg
        s = r.job(j);
        CHECK(s.message == "Job finished."); CHECK(s.state == ST_IDLE);
        CHECK(r.sim.cuts.size() == 3);
        NEAR(r.sim.cuts[0], 0, .01); NEAR(r.sim.cuts[1], 144.26, .02); NEAR(r.sim.cuts[2], 200.31, .02);
        CHECK(r.sim.get_out(OUT_CLAMP) == 0 && r.sim.get_out(OUT_SPINDLE) == 0);
        r.clean();
        std::printf("  simulated job time: %.0f s\n", r.clk.t);
        s = r.run(Command(CMD_HOME)); CHECK(s.homed);            // homing again from zero
        for (int a = AX_BEND; a <= AX_SWING; a++) NEAR(r.sim.truePos(a), 0, 60);
        r.clean();
    }
    {   // four pieces with 1 % roller slip: the encoder must keep the cuts in place
        Rig r(p);
        r.sim.slip = 0.01;
        Job j = letters(p);
        CHECK(j.error == "");
        r.run(Command(CMD_HOME));
        Status s = r.job(j);
        CHECK(s.message == "Job finished.");
        if (s.message != "Job finished.") std::printf("  %s\n", s.message.c_str());
        CHECK(r.sim.cuts.size() == j.slots.size());
        for (size_t i = 0; i < r.sim.cuts.size() && i < j.slots.size(); i++) NEAR(r.sim.cuts[i], j.slots[i].x, 0.2);
        r.clean();
        std::printf("  four pieces: %d steps, %d cuts, %.0f s\n", (int)j.ops.size(), (int)r.sim.cuts.size(), r.clk.t);
    }
    Job j = letters(p);
    { Rig r(p); r.run(Command(CMD_HOME)); r.sim.clampFails = true; Status s = r.job(j);
      CHECK(s.state == ST_FAULT && s.message.find("clamp") != std::string::npos); CHECK(r.sim.cuts.empty()); r.clean(); }
    { Rig r(p); r.run(Command(CMD_HOME)); r.sim.encoderDead = true; Status s = r.job(j);
      CHECK(s.state == ST_FAULT && s.message.find("encoder") != std::string::npos); CHECK(r.sim.cuts.size() <= 1); r.clean(); }
    { Rig r(p); r.sim.noHomeSwitch = true; r.run(Command(CMD_HOME)); CHECK(r.sim.truePos(AX_LIFT) / p[Z_PPU] > -200); }
    { Rig r(p); r.sim.noHomeSwitch = true; Status s = r.run(Command(CMD_HOME));
      CHECK(s.state == ST_FAULT && !s.homed); CHECK(r.job(j).state == ST_FAULT); r.clean(); }
    { Rig r(p); r.run(Command(CMD_HOME)); r.sim.limitAt = 700; Status s = r.job(j);
      CHECK(s.state == ST_FAULT && s.message.find("limit") != std::string::npos);
      CHECK(r.sim.get_out(OUT_SPINDLE) == 0); r.clean(); }
    { Rig r(p); Status s = r.run(Command(CMD_FEED_BY, 0, 50)); CHECK(s.state == ST_FAULT);
      r.run(Command(CMD_HOME)); s = r.run(Command(CMD_FEED_BY, 0, -303)); CHECK(s.state == ST_IDLE); NEAR(s.pos[AX_FEED], -303, .01);
      s = r.run(Command(CMD_AXIS_TO, AX_BEND, 95)); CHECK(s.state == ST_FAULT);
      s = r.run(Command(CMD_AXIS_TO, AX_BEND, -40)); NEAR(s.pos[AX_BEND], -40, .01);
      s = r.run(Command(CMD_OUTPUT, OUT_CLAMP, 1)); CHECK(s.outputs & (1 << OUT_CLAMP));
      s = r.run(Command(CMD_FEED_BY, 0, 10)); CHECK(s.state == ST_FAULT);
      s = r.run(Command(CMD_OUTPUT, OUT_CLAMP, 0)); s = r.run(Command(CMD_FEED_BY, 0, 10)); CHECK(s.state == ST_IDLE);
      Command t(CMD_OPS); t.ops = slotOps(90, p, false); s = r.run(t); CHECK(s.state == ST_IDLE); CHECK(r.sim.cuts.size() == 1); r.clean(); }
    {   // machine buttons: ignored while held from the start, then feed while pressed
        Rig r(p); r.run(Command(CMD_HOME)); r.ctl.enableButtons(true); r.sim.buttons = 1;
        for (int i = 0; i < 5; i++) r.ctl.poll();
        NEAR(r.ctl.status().pos[AX_FEED], 0, 1e-9);
    }
}

// Stop at many different moments, with the controller in its own thread.
struct StopClock : Clock {
    double t, at; Controller* c;
    StopClock() : t(0), at(1e9), c(0) {}
    double now() { return t; }
    void sleepMs(double ms) { t += ms / 1000; if (c && t > at) { c->stop(); at = 1e9; } }
};
static void testStop() {
    Params p = machine();
    Job j = letters(p);
    int stopped = 0;
    for (int k = 0; k < 60; k++) {
        StopClock clk;
        SimCard sim(clk, p);
        Controller c(sim, clk, p);
        clk.c = &c;
        c.execute(Command(CMD_HOME));
        clk.at = clk.t + 0.3 + k * 1.37;
        Command r(CMD_RUN); r.ops = j.ops;
        c.execute(r);
        Status s = c.status();
        if (s.message == "Stopped.") stopped++;
        CHECK(sim.get_out(OUT_SPINDLE) == 0);
        double x0 = sim.truePos(AX_FEED); clk.t += 5; NEAR(sim.truePos(AX_FEED), x0, 0);
        bool down = sim.truePos(AX_LIFT) > 6 * p[Z_PPU];
        if (down) CHECK(sim.get_out(OUT_CLAMP) == 1);            // strip stays held around the cutter
        // stop flag is still set; a new command through the queue clears it
        CHECK(c.post(Command(CMD_HOME)));
        c.execute(Command(CMD_HOME));
        CHECK(c.status().homed); CHECK(sim.get_out(OUT_CLAMP) == 0);
        for (int a = AX_BEND; a <= AX_SWING; a++) NEAR(sim.truePos(a), 0, 60);
        for (size_t i = 0; i < sim.violations.size(); i++) { CHECK(!"unsafe"); std::printf("  unsafe: %s\n", sim.violations[i].c_str()); }
    }
    std::printf("  stopped at %d different moments\n", stopped);
    CHECK(stopped > 50);
}

// The controller in its own thread, on a clock running 100 times faster than real time.
struct FastClock : Clock {
    double now() { timespec s; clock_gettime(CLOCK_MONOTONIC, &s); return (s.tv_sec + s.tv_nsec * 1e-9) * 100; }
    void sleepMs(double ms) { usleep((useconds_t)(ms * 10) + 1); }
};
static bool waitFor(Controller& c, const char* msg) {
    for (int i = 0; i < 4000; i++) { if (c.status().message == msg) return true; usleep(1000); }
    std::printf("  waited for '%s', got '%s'\n", msg, c.status().message.c_str());
    return false;
}
static void testThread() {
    Params p = machine();
    FastClock clk;
    SimCard sim(clk, p);
    Controller c(sim, clk, p);
    c.start();
    CHECK(c.post(Command(CMD_HOME))); CHECK(!c.post(Command(CMD_HOME)));   // busy
    CHECK(waitFor(c, "Homed. Ready."));
    usleep(20000);
    Command r(CMD_RUN); r.ops = letters(p).ops;
    CHECK(c.post(r)); usleep(200000);
    c.pause(true); usleep(200000); CHECK(c.status().state == ST_PAUSED);
    double x = sim.truePos(AX_FEED); usleep(50000); NEAR(sim.truePos(AX_FEED), x, 0);
    c.pause(false); usleep(100000); CHECK(c.status().state == ST_RUNNING);
    c.stop(); CHECK(waitFor(c, "Stopped.")); usleep(20000);
    CHECK(c.post(Command(CMD_HOME))); CHECK(waitFor(c, "Homed. Ready.")); usleep(20000);
    CHECK(c.post(Command(CMD_JOG, 1))); usleep(30000); c.jogRelease(); CHECK(waitFor(c, "Ready."));
    CHECK(sim.truePos(AX_FEED) > x);
    usleep(20000);
    c.enableButtons(true); usleep(20000); sim.buttons = 2; x = sim.truePos(AX_FEED); usleep(50000); sim.buttons = 0; usleep(50000);
    CHECK(sim.truePos(AX_FEED) < x);
    x = sim.truePos(AX_FEED); usleep(20000); NEAR(sim.truePos(AX_FEED), x, 0);
    c.shutdown();
    for (size_t i = 0; i < sim.violations.size(); i++) { CHECK(!"unsafe"); std::printf("  unsafe: %s\n", sim.violations[i].c_str()); }
}

int main(int argc, char** argv) {
    struct { const char* n; void (*f)(); } t[] = {{"settings", testParams}, {"original_job", testAgainstOriginal},
        {"drawings", testGeometry}, {"inside_corners", testInsideCorner}, {"materials", testMaterials}, {"start_direction", testStartAndDirection}, {"shorter_corners", testShorterCorners}, {"trajectory", testTrajectory},
        {"machine", testMachine}, {"stop", testStop}, {"thread", testThread}};
    for (size_t i = 0; i < sizeof t / sizeof t[0]; i++)
        if (argc < 2 || std::string(argv[1]) == t[i].n) { std::printf("%s\n", t[i].n); t[i].f(); }
    std::printf("%d checks, %d failed\n", checks, fails);
    return fails ? 1 : 0;
}
