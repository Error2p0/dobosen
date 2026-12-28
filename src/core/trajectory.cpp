#include "trajectory.h"
#include <algorithm>
#include <cmath>

std::vector<Slice> planPath(Pt from, const std::vector<Pt>& path, const Limits& l,
                            double xppu, double yppu, double dt) {
    std::vector<Slice> out;
    size_t n = path.size();
    std::vector<Pt> p(1, from);
    p.insert(p.end(), path.begin(), path.end());
    std::vector<double> vmax(n), node(n + 1);
    for (size_t i = 0; i < n; i++) {
        double dx = p[i + 1].x - p[i].x, dy = std::fabs(p[i + 1].y - p[i].y);
        vmax[i] = std::min(l.vx, dy > 0 ? l.vy * dx / dy : l.vx);
    }
    // Feed speed at every point: limited by both neighbours and by acceleration.
    for (size_t i = 0; i <= n; i++) {
        double v = l.vx;
        if (i > 0) v = std::min(v, vmax[i - 1]);
        if (i < n) v = std::min(v, vmax[i]);
        if (i == 0 || i == n) v = std::min(v, l.v0);
        node[i] = v;
    }
    for (size_t i = 0; i < n; i++)
        node[i + 1] = std::min(node[i + 1], std::sqrt(node[i] * node[i] + 2 * l.ax * (p[i + 1].x - p[i].x)));
    for (size_t i = n; i-- > 0;)
        node[i] = std::min(node[i], std::sqrt(node[i + 1] * node[i + 1] + 2 * l.ax * (p[i + 1].x - p[i].x)));

    long px = std::lround(from.x * xppu), py = std::lround(from.y * yppu);
    for (size_t i = 0; i < n; i++) {
        double d = p[i + 1].x - p[i].x, a = node[i], b = node[i + 1];
        double top = std::min(vmax[i], std::sqrt((2 * l.ax * d + a * a + b * b) / 2));
        double t1 = (top - a) / l.ax, t3 = (top - b) / l.ax;
        double d1 = (a + top) / 2 * t1, d3 = (top + b) / 2 * t3;
        double t2 = std::max(0., (d - d1 - d3) / top), T = t1 + t2 + t3;
        int k = std::max(1, (int)std::ceil(T / dt));
        for (int j = 1; j <= k; j++) {
            double t = T * j / k, s;
            if (j == k) s = d;
            else if (t < t1) s = a * t + l.ax * t * t / 2;
            else if (t < t1 + t2) s = d1 + top * (t - t1);
            else s = d - (b * (T - t) + l.ax * (T - t) * (T - t) / 2);
            long nx = std::lround((p[i].x + s) * xppu);
            long ny = std::lround((p[i].y + (p[i + 1].y - p[i].y) * s / d) * yppu);
            Slice c;
            c.dx = nx - px; c.dy = ny - py;
            if (!c.dx && !c.dy) continue;
            c.speed = std::max(1L, std::lround(std::max(std::labs(c.dx), std::labs(c.dy)) / (T / k)));
            out.push_back(c);
            px = nx; py = ny;
        }
    }
    return out;
}
