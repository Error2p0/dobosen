#include "geometry.h"
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <map>
#include <sstream>

static const double PI = 3.14159265358979323846;

double dist(Pt a, Pt b) { return std::sqrt((a.x - b.x) * (a.x - b.x) + (a.y - b.y) * (a.y - b.y)); }

double turnDeg(Pt a, Pt b, Pt c) {
    double ux = b.x - a.x, uy = b.y - a.y, vx = c.x - b.x, vy = c.y - b.y;
    return std::atan2(ux * vy - uy * vx, ux * vx + uy * vy) * 180 / PI;
}

double radius3(Pt a, Pt b, Pt c) {
    double cr = (b.x - a.x) * (c.y - b.y) - (b.y - a.y) * (c.x - b.x);
    double p = dist(a, b) * dist(b, c) * dist(a, c);
    if (std::fabs(cr) * 2e9 <= p) return 1e9;
    return p / (2 * cr);
}

double Contour::length() const {
    double l = 0;
    for (size_t i = 1; i < pts.size(); i++) l += dist(pts[i - 1], pts[i]);
    if (closed && pts.size() > 1) l += dist(pts.back(), pts[0]);
    return l;
}

double Contour::area() const {
    double a = 0;
    for (size_t i = 0; i < pts.size(); i++) {
        const Pt &p = pts[i], &q = pts[(i + 1) % pts.size()];
        a += p.x * q.y - q.x * p.y;
    }
    return a / 2;
}

const CornerFix* fixAt(const Contour& c, Pt p) {
    for (size_t i = 0; i < c.fixes.size(); i++) if (dist(c.fixes[i].at, p) < 1e-4) return &c.fixes[i];
    return 0;
}
void clearFix(Contour& c, Pt p) {
    for (size_t i = 0; i < c.fixes.size();) if (dist(c.fixes[i].at, p) < 1e-4) c.fixes.erase(c.fixes.begin() + i); else i++;
}
void setFix(Contour& c, Pt p, double shorter) {
    clearFix(c, p);
    CornerFix f = {p, shorter};
    c.fixes.push_back(f);
}

void reverseContour(Contour& c) {
    std::reverse(c.pts.begin(), c.pts.end());
    if (c.closed && !c.pts.empty()) std::rotate(c.pts.begin(), c.pts.end() - 1, c.pts.end());
}

void setStart(Contour& c, size_t i) {
    if (c.closed && i < c.pts.size()) std::rotate(c.pts.begin(), c.pts.begin() + i, c.pts.end());
}

size_t splitEdge(Contour& c, size_t i, double t) {
    size_t n = c.pts.size(), j = (i + 1) % n;
    Pt a = c.pts[i], b = c.pts[j], p(a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t);
    if (dist(a, p) < 0.5 || t <= 0) return i;
    if (dist(b, p) < 0.5 || t >= 1) return j;
    c.pts.insert(c.pts.begin() + i + 1, p);
    return i + 1;
}

void scaleDrawing(Drawing& d, double sx, double sy) {
    for (size_t i = 0; i < d.contours.size(); i++) {
        Contour& c = d.contours[i];
        for (size_t k = 0; k < c.pts.size(); k++) { c.pts[k].x *= sx; c.pts[k].y *= sy; }
        for (size_t k = 0; k < c.fixes.size(); k++) { c.fixes[k].at.x *= sx; c.fixes[k].at.y *= sy; }   // the mm stay as entered
    }
}

// ---------------------------------------------------------------- flattening

typedef std::vector<Pt> Poly;

// Fine steps (0.002 mm chord error, 1 degree at most): bend radii are measured on these points.
static int arcSteps(double r, double sweep) {
    double st = r > 0.02 ? 2 * std::acos(1 - 0.002 / r) : 0.0175;
    st = std::min(st, 0.0175);
    return std::max(1, std::min(20000, (int)std::ceil(std::fabs(sweep) / st)));
}

static Poly arc(double cx, double cy, double r, double a0, double sweep) {
    Poly p;
    int n = arcSteps(r, sweep);
    for (int i = 0; i <= n; i++) {
        double a = a0 + sweep * i / n;
        p.push_back(Pt(cx + r * std::cos(a), cy + r * std::sin(a)));
    }
    return p;
}

static void addBulge(Poly& p, Pt b, double bulge) {
    Pt a = p.back();
    double c = dist(a, b);
    if (std::fabs(bulge) < 1e-9 || c < 1e-9) { p.push_back(b); return; }
    double sweep = 4 * std::atan(bulge), r = c / (2 * std::sin(std::fabs(sweep) / 2));
    double h = (1 - bulge * bulge) / (4 * bulge);   // centre offset in chord units, to the left
    double cx = (a.x + b.x) / 2 - h * (b.y - a.y), cy = (a.y + b.y) / 2 + h * (b.x - a.x);
    Poly q = arc(cx, cy, r, std::atan2(a.y - cy, a.x - cx), sweep);
    for (size_t i = 1; i + 1 < q.size(); i++) p.push_back(q[i]);
    p.push_back(b);
}

static Pt deBoor(int deg, const std::vector<double>& k, const Poly& c, const std::vector<double>& w, double t) {
    int n = (int)c.size() - 1, s = deg;
    while (s < n && t >= k[s + 1]) s++;
    std::vector<double> x(deg + 1), y(deg + 1), z(deg + 1);
    for (int j = 0; j <= deg; j++) {
        int i = s - deg + j;
        z[j] = w[i]; x[j] = c[i].x * w[i]; y[j] = c[i].y * w[i];
    }
    for (int r = 1; r <= deg; r++)
        for (int j = deg; j >= r; j--) {
            int i = s - deg + j;
            double d = k[i + deg - r + 1] - k[i], a = d > 0 ? (t - k[i]) / d : 0;
            x[j] = (1 - a) * x[j - 1] + a * x[j];
            y[j] = (1 - a) * y[j - 1] + a * y[j];
            z[j] = (1 - a) * z[j - 1] + a * z[j];
        }
    return Pt(x[deg] / z[deg], y[deg] / z[deg]);
}

// ------------------------------------------------------------------ chaining

static void chain(std::vector<Poly>& in, Drawing& d) {
    const double TOL = 0.05;
    std::vector<Poly> segs;
    for (size_t i = 0; i < in.size(); i++) {
        Poly q;
        for (size_t k = 0; k < in[i].size(); k++)
            if (q.empty() || dist(q.back(), in[i][k]) > 1e-4) q.push_back(in[i][k]);
        if (q.size() < 2) continue;
        bool dup = false;   // the same line drawn twice is common in exported files
        if (q.size() == 2)
            for (size_t k = 0; k < segs.size() && !dup; k++)
                if (segs[k].size() == 2 &&
                    ((dist(segs[k][0], q[0]) < 1e-3 && dist(segs[k][1], q[1]) < 1e-3) ||
                     (dist(segs[k][0], q[1]) < 1e-3 && dist(segs[k][1], q[0]) < 1e-3))) dup = true;
        if (!dup) segs.push_back(q);
    }
    std::vector<char> used(segs.size(), 0);
    for (size_t i = 0; i < segs.size(); i++) {
        if (used[i]) continue;
        used[i] = 1;
        Poly p = segs[i];
        for (int side = 0; side < 2; side++) {
            for (;;) {
                if (p.size() > 2 && dist(p[0], p.back()) <= TOL) break;
                size_t best = segs.size();
                bool rev = false;
                double bd = TOL;
                for (size_t k = 0; k < segs.size(); k++) {
                    if (used[k]) continue;
                    double a = dist(p.back(), segs[k][0]), b = dist(p.back(), segs[k].back());
                    if (a <= bd) { bd = a; best = k; rev = false; }
                    if (b < bd) { bd = b; best = k; rev = true; }
                }
                if (best == segs.size()) break;
                used[best] = 1;
                if (rev) std::reverse(segs[best].begin(), segs[best].end());
                p.insert(p.end(), segs[best].begin() + 1, segs[best].end());
            }
            std::reverse(p.begin(), p.end());
        }
        Contour c;
        c.closed = p.size() > 3 && dist(p[0], p.back()) <= TOL;
        if (c.closed) p.pop_back();
        c.pts = p;
        if (c.length() > 1) d.contours.push_back(c);
    }
}

static bool inside(const Contour& c, Pt p) {
    bool in = false;
    for (size_t i = 0, j = c.pts.size() - 1; i < c.pts.size(); j = i++) {
        const Pt &a = c.pts[i], &b = c.pts[j];
        if ((a.y > p.y) != (b.y > p.y) && p.x < (b.x - a.x) * (p.y - a.y) / (b.y - a.y) + a.x) in = !in;
    }
    return in;
}

// Everything counter-clockwise, so that ordinary corners are slotted from the front.
static void orient(Drawing& d) {
    for (size_t i = 0; i < d.contours.size(); i++) {
        Contour& c = d.contours[i];
        if (!c.closed) continue;
        int depth = 0;
        for (size_t k = 0; k < d.contours.size(); k++)
            if (k != i && d.contours[k].closed && std::fabs(d.contours[k].area()) > std::fabs(c.area()) &&
                inside(d.contours[k], c.pts[0])) depth++;
        c.hole = depth % 2 == 1;
        if (c.area() < 0) reverseContour(c);
    }
}

// Fillets too tight for the bender become plain corners, which the machine slots.
static const double MIN_FILLET = 4;   // mm
static const double CORNER = 20;      // deg

static void squareFillets(Contour& c) {
    std::vector<Pt>& v = c.pts;
    if (v.size() < 4) return;
    Pt mid;
    if (c.closed) {   // begin in the middle of the longest edge, away from any fillet
        size_t e = 0, n = v.size();
        for (size_t i = 0; i < n; i++) if (dist(v[i], v[(i + 1) % n]) > dist(v[e], v[(e + 1) % n])) e = i;
        Pt a = v[e], b = v[(e + 1) % n];
        mid = Pt((a.x + b.x) / 2, (a.y + b.y) / 2);
        std::rotate(v.begin(), v.begin() + (e + 1) % n, v.end());
        v.insert(v.begin(), mid);
        v.push_back(mid);
    }
    std::vector<Pt> out;
    size_t n = v.size();
    for (size_t i = 0; i < n;) {
        if (i == 0 || i + 1 >= n) { out.push_back(v[i++]); continue; }
        double first = turnDeg(v[i - 1], v[i], v[i + 1]), sum = first, prev = first;
        size_t j = i;
        if (std::fabs(sum) > 0.05 && std::fabs(sum) < CORNER)
            while (j + 2 < n) {
                double t = turnDeg(v[j], v[j + 1], v[j + 2]);
                double step = (std::fabs(t) + std::fabs(prev)) / 2 * PI / 180;
                if (t * sum <= 0 || std::fabs(t) >= CORNER || dist(v[j], v[j + 1]) > step * MIN_FILLET) break;
                sum += t; prev = t; j++;
            }
        if (j > i && std::fabs(sum) >= CORNER && std::fabs(sum) < 170) {
            Pt a = v[i - 1], b = v[i], p = v[j], q = v[j + 1];
            double ux = b.x - a.x, uy = b.y - a.y, wx = q.x - p.x, wy = q.y - p.y, cr = ux * wy - uy * wx;
            if (std::fabs(cr) > 1e-12) {
                double t = ((p.x - b.x) * wy - (p.y - b.y) * wx) / cr;
                Pt x(b.x + ux * t, b.y + uy * t);
                if (dist(x, b) < 4 * MIN_FILLET && dist(x, p) < 4 * MIN_FILLET) { out.push_back(x); i = j + 1; continue; }
            }
        }
        out.push_back(v[i++]);
    }
    if (c.closed) { out.erase(out.begin()); out.pop_back(); }
    v = out;
}

// Start at the sharpest outside corner, else inside corner, else where it is straightest.
static void pickStart(Contour& c) {
    if (!c.closed) return;
    size_t n = c.pts.size(), best = 0;
    double bs = -1e18;
    for (size_t i = 0; i < n; i++) {
        double t = turnDeg(c.pts[(i + n - 1) % n], c.pts[i], c.pts[(i + 1) % n]);
        double s;
        if (t >= 20) s = 1000 + t;
        else if (t <= -20) s = 500 - t;
        else s = -std::fabs(t) + std::min(1., dist(c.pts[i], c.pts[(i + 1) % n]) / 100);
        if (s > bs + 0.5 || (s > bs - 0.5 && s > 400 && c.pts[i].y < c.pts[best].y - 1e-6)) { bs = std::max(s, bs); best = i; }
    }
    if (bs < 400) {   // no corner at all: put the joint in the middle of the longest straight
        size_t e = 0;
        for (size_t i = 0; i < n; i++)
            if (dist(c.pts[i], c.pts[(i + 1) % n]) > dist(c.pts[e], c.pts[(e + 1) % n])) e = i;
        Pt a = c.pts[e], b = c.pts[(e + 1) % n];
        if (dist(a, b) > 10) {
            c.pts.insert(c.pts.begin() + e + 1, Pt((a.x + b.x) / 2, (a.y + b.y) / 2));
            best = e + 1;
        }
    }
    setStart(c, best);
}

static std::string finish(std::vector<Poly>& segs, Drawing& d) {
    chain(segs, d);
    if (d.contours.empty()) return "No usable lines or curves were found in this file.";
    orient(d);
    int open = 0;
    for (size_t i = 0; i < d.contours.size(); i++) {
        squareFillets(d.contours[i]);
        pickStart(d.contours[i]);
        if (!d.contours[i].closed) open++;
    }
    if (open) {
        std::ostringstream o;
        o << open << " contour(s) are open.";
        d.notes.push_back(o.str());
    }
    return "";
}

// ----------------------------------------------------------------------- DXF

struct Group { int code; std::string val; };
typedef std::vector<Group> Groups;

static double num(const std::string& s) { return std::atof(s.c_str()); }
static double get(const Groups& g, int code, double def = 0) {
    for (size_t i = 0; i < g.size(); i++) if (g[i].code == code) return num(g[i].val);
    return def;
}

static void entity(const std::string& type, const Groups& g, std::vector<Poly>& out,
                   std::map<std::string, int>& ignored, Poly& poly, std::vector<double>& bulges, int& polyFlags,
                   bool& polyMirror) {
    std::vector<Poly> r;
    bool mirror = get(g, 230, 1) < 0;
    if (type == "LINE") {
        Poly p;
        p.push_back(Pt(get(g, 10), get(g, 20)));
        p.push_back(Pt(get(g, 11), get(g, 21)));
        r.push_back(p);
        mirror = false;   // LINE coordinates are always world coordinates
    } else if (type == "CIRCLE") {
        r.push_back(arc(get(g, 10), get(g, 20), get(g, 40), 0, 2 * PI));
    } else if (type == "ARC") {
        double a = get(g, 50) * PI / 180, b = get(g, 51) * PI / 180;
        while (b <= a) b += 2 * PI;
        r.push_back(arc(get(g, 10), get(g, 20), get(g, 40), a, b - a));
    } else if (type == "ELLIPSE") {
        double cx = get(g, 10), cy = get(g, 20), mx = get(g, 11), my = get(g, 21), k = get(g, 40, 1);
        double a = get(g, 41, 0), b = get(g, 42, 2 * PI), s = mirror ? -1 : 1;
        while (b <= a) b += 2 * PI;
        int n = arcSteps(std::sqrt(mx * mx + my * my), b - a);
        Poly p;
        for (int i = 0; i <= n; i++) {
            double t = a + (b - a) * i / n, c = std::cos(t), q = std::sin(t) * k * s;
            p.push_back(Pt(cx + mx * c - my * q, cy + my * c + mx * q));
        }
        r.push_back(p);
        mirror = false;   // ELLIPSE coordinates are world coordinates
    } else if (type == "LWPOLYLINE") {
        Poly v; std::vector<double> bu;
        for (size_t i = 0; i < g.size(); i++) {
            if (g[i].code == 10) { v.push_back(Pt(num(g[i].val), 0)); bu.push_back(0); }
            else if (g[i].code == 20 && !v.empty()) v.back().y = num(g[i].val);
            else if (g[i].code == 42 && !v.empty()) bu.back() = num(g[i].val);
        }
        bool cl = ((int)get(g, 70)) & 1;
        if (v.size() > 1) {
            Poly p(1, v[0]);
            for (size_t i = 1; i < v.size(); i++) addBulge(p, v[i], bu[i - 1]);
            if (cl) addBulge(p, v[0], bu.back());
            r.push_back(p);
        }
    } else if (type == "POLYLINE") {
        poly.clear(); bulges.clear();
        polyFlags = (int)get(g, 70);
        polyMirror = mirror;
    } else if (type == "VERTEX") {
        if (((int)get(g, 70)) & 16) return;   // spline frame control point
        poly.push_back(Pt(get(g, 10), get(g, 20)));
        bulges.push_back(get(g, 42));
    } else if (type == "SEQEND") {
        if (poly.size() > 1) {
            Poly p(1, poly[0]);
            for (size_t i = 1; i < poly.size(); i++) addBulge(p, poly[i], bulges[i - 1]);
            if (polyFlags & 1) addBulge(p, poly[0], bulges.back());
            r.push_back(p);
            mirror = polyMirror;
        }
        poly.clear();
    } else if (type == "SPLINE") {
        int deg = (int)get(g, 71, 3);
        std::vector<double> k, w; Poly c, f;
        for (size_t i = 0; i < g.size(); i++) {
            double x = num(g[i].val);
            switch (g[i].code) {
                case 40: k.push_back(x); break;
                case 41: w.push_back(x); break;
                case 10: c.push_back(Pt(x, 0)); break;
                case 20: if (!c.empty()) c.back().y = x; break;
                case 11: f.push_back(Pt(x, 0)); break;
                case 21: if (!f.empty()) f.back().y = x; break;
            }
        }
        mirror = false;
        if (deg >= 1 && deg <= 10 && (int)c.size() > deg && k.size() == c.size() + deg + 1) {
            if (w.size() != c.size()) w.assign(c.size(), 1.);
            Poly p;
            for (size_t s = deg; s < c.size(); s++) {
                double a = k[s], b = k[s + 1];
                if (b - a < 1e-12) continue;
                double len = 0;
                Pt last = deBoor(deg, k, c, w, a);
                for (int i = 1; i <= 8; i++) {
                    Pt q = deBoor(deg, k, c, w, a + (b - a) * i / 8 * (1 - 1e-12));
                    len += dist(last, q); last = q;
                }
                int n = std::max(16, std::min(4000, (int)std::ceil(len / 0.2)));
                for (int i = p.empty() ? 0 : 1; i <= n; i++)
                    p.push_back(deBoor(deg, k, c, w, a + (b - a) * i / n * (1 - 1e-12)));
            }
            r.push_back(p);
        } else if (f.size() > 1) {
            r.push_back(f);
            ignored["SPLINE without control points (drawn as straight lines)"]++;
        } else ignored[type]++;
    } else if (type != "POINT" && type != "VIEWPORT") {
        ignored[type]++;
    }
    for (size_t i = 0; i < r.size(); i++) {
        if (mirror) for (size_t j = 0; j < r[i].size(); j++) r[i][j].x = -r[i][j].x;
        bool ok = true;
        for (size_t j = 0; j < r[i].size(); j++) if (!std::isfinite(r[i][j].x) || !std::isfinite(r[i][j].y)) ok = false;
        if (ok) out.push_back(r[i]);
    }
}

std::string loadDxf(const std::string& data, Drawing& d) {
    if (data.compare(0, 18, "AutoCAD Binary DXF") == 0) return "Binary DXF is not supported. Save it as ASCII DXF.";
    std::vector<std::string> l;
    std::string cur;
    for (size_t i = 0; i <= data.size(); i++) {
        if (i == data.size() || data[i] == '\n') {
            size_t a = cur.find_first_not_of(" \t\r"), b = cur.find_last_not_of(" \t\r");
            l.push_back(a == std::string::npos ? "" : cur.substr(a, b - a + 1));
            cur.clear();
        } else cur += data[i];
    }
    std::vector<Poly> segs;
    std::map<std::string, int> ignored;
    bool ents = false, any = false;
    std::string type;
    Groups g;
    Poly poly; std::vector<double> bulges; int flags = 0; bool pm = false;
    for (size_t i = 0; i + 1 < l.size(); i += 2) {
        int code = std::atoi(l[i].c_str());
        const std::string& v = l[i + 1];
        if (code == 0) {
            if (ents && !type.empty()) entity(type, g, segs, ignored, poly, bulges, flags, pm);
            type.clear(); g.clear();
            if (v == "ENDSEC") ents = false;
            else if (ents) type = v;
            else if (v == "SECTION" && i + 3 < l.size() && l[i + 3] == "ENTITIES") { ents = any = true; i += 2; }
        } else if (ents && !type.empty()) {
            Group x; x.code = code; x.val = v;
            g.push_back(x);
        }
    }
    if (!any) return "This is not a DXF drawing (no ENTITIES section).";
    for (std::map<std::string, int>::iterator it = ignored.begin(); it != ignored.end(); ++it) {
        std::ostringstream o;
        o << "Ignored: " << it->second << " x " << it->first;
        d.notes.push_back(o.str());
    }
    return finish(segs, d);
}

// ---------------------------------------------------------------- PLT (HPGL)

std::string loadPlt(const std::string& s, Drawing& d) {
    std::vector<Poly> segs;
    Poly cur;
    bool down = false, abs = true;
    Pt pos;
    size_t i = 0;
    while (i + 1 < s.size()) {
        if (!std::isalpha((unsigned char)s[i]) || !std::isalpha((unsigned char)s[i + 1])) { i++; continue; }
        std::string cmd;
        cmd += (char)std::toupper((unsigned char)s[i]);
        cmd += (char)std::toupper((unsigned char)s[i + 1]);
        i += 2;
        std::vector<double> a;
        while (i < s.size() && s[i] != ';' && !std::isalpha((unsigned char)s[i])) {
            const char* b = s.c_str() + i;
            char* e;
            double v = std::strtod(b, &e);
            if (e != b) { a.push_back(v); i += e - b; } else i++;
        }
        if (cmd == "PU" || cmd == "PD") {
            if (cmd == "PU") {
                if (cur.size() > 1) segs.push_back(cur);
                cur.clear();
                down = false;
            } else if (!down) { down = true; cur.assign(1, pos); }
        } else if (cmd == "PA") abs = true;
        else if (cmd == "PR") abs = false;
        else continue;
        for (size_t k = 0; k + 1 < a.size(); k += 2) {
            Pt p(a[k] / 40, a[k + 1] / 40);   // 40 plotter units per mm
            if (!abs) { p.x += pos.x; p.y += pos.y; }
            pos = p;
            if (down) cur.push_back(p);
        }
    }
    if (cur.size() > 1) segs.push_back(cur);
    return finish(segs, d);
}
