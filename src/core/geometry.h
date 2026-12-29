#pragma once
#include <string>
#include <vector>

struct Pt { double x, y; Pt(double a = 0, double b = 0) : x(a), y(b) {} };
double dist(Pt a, Pt b);
// Signed turn at b, in degrees. Left turns are positive.
double turnDeg(Pt a, Pt b, Pt c);
// Signed radius of the circle through three points; 1e9 when straight.
double radius3(Pt a, Pt b, Pt c);

// A finely flattened contour. For closed contours the first point is not repeated.
struct Contour {
    std::vector<Pt> pts;
    bool closed;
    bool hole;
    Contour() : closed(false), hole(false) {}
    double length() const;
    double area() const;   // signed, counter-clockwise positive
};

struct Drawing {
    std::vector<Contour> contours;
    std::vector<std::string> notes;   // ignored entities and similar
};

// Both return an empty string on success.
std::string loadDxf(const std::string& data, Drawing& d);
std::string loadPlt(const std::string& data, Drawing& d);

void reverseContour(Contour& c);
// Makes pts[i] the first point of a closed contour.
void setStart(Contour& c, size_t i);
// Adds a point on the edge after pts[i] (or finds one that is already there) and returns its index.
size_t splitEdge(Contour& c, size_t i, double t);
void scaleDrawing(Drawing& d, double sx, double sy);
