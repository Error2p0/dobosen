#include "simcard.h"
#include <algorithm>
#include <cmath>

SimCard::SimCard(Clock& c, const Params& p)
    : clampFails(false), encoderDead(false), noHomeSwitch(false), slip(0), limitAt(0), buttons(0),
      enc(0), last(c.now()), clampSince(-1), feedTotal(0), down(false), clk(c), prm(p) {
    for (int i = 0; i < 16; i++) out[i] = 0;
    // Somewhere away from zero, as after a power cut. True zero is mechanical position 0.
    ax[AX_BEND].phys = 12 * p[Y_PPU];
    ax[AX_LIFT].phys = 25 * p[Z_PPU];
    ax[AX_SWING].phys = -8 * p[A_PPU];
}

double SimCard::truePos(int a) { Lock l(mx); advance(); return ax[a].phys; }

void SimCard::check(bool ok, const char* what) {
    if (!ok && (violations.empty() || violations.back() != what)) violations.push_back(what);
}

// Each home switch sits "home offset" away from zero and covers a few degrees.
bool SimCard::homeSwitch(int a) {
    if (noHomeSwitch) return false;
    double off, ppu, dir;
    if (a == AX_BEND) { off = prm[Y_ZOFF]; ppu = prm[Y_PPU]; dir = prm[Y_HOMEV]; }
    else if (a == AX_LIFT) { off = prm[Z_ZOFF]; ppu = prm[Z_PPU]; dir = prm[Z_HOMEV]; }
    else if (a == AX_SWING) { off = prm[A_ZOFF]; ppu = prm[A_PPU]; dir = prm[A_HOMEV]; }
    else return false;
    double past = (ax[a].phys / ppu + off) * (dir > 0 ? 1 : -1);   // degrees beyond the switch edge
    return past >= -1e-6 && past < 8;
}

void SimCard::moveBy(int a, double d) {
    if (d == 0) return;
    ax[a].cmd += d;
    if (a == AX_FEED) {
        ax[a].phys += d * (1 - slip);
        feedTotal += std::fabs(d);
        if (!encoderDead) enc += d * (1 - slip) / prm[X_PPU] * prm[ENC_PPU];
        check(!out[OUT_CLAMP], "strip fed while clamped");
        check(ax[AX_LIFT].phys / prm[Z_PPU] < 6, "strip fed with the cutter down");
    } else ax[a].phys += d;
    if (a == AX_LIFT) {
        double z = ax[a].phys / prm[Z_PPU];
        if (z > 90 && d > 0) {
            check(out[OUT_SPINDLE] != 0, "cutter lowered with its motor off");
            check(out[OUT_CLAMP] != 0, "cutter lowered without clamping");
        }
        if (z > 170 && !down) {
            down = true;
            cuts.push_back(ax[AX_FEED].phys / prm[X_PPU]);
            cutSwing.push_back(ax[AX_SWING].phys / prm[A_PPU]);
        }
        if (z < 20) down = false;
    }
}

void SimCard::step(double dt) {
    for (int a = 1; a <= 4; a++) {
        Ax& x = ax[a];
        if (x.left == 0) continue;
        if (x.stop0 && homeSwitch(a)) { x.left = 0; x.stopdata |= 4; continue; }
        double d = std::min(std::fabs(x.left), x.speed * dt) * (x.left > 0 ? 1 : -1);
        if (a == AX_FEED && limitAt > 0 && x.limitOn && (x.phys + d) / prm[X_PPU] > limitAt) {
            x.left = 0; x.stopdata |= 1; continue;
        }
        moveBy(a, d);
        x.left -= d;
        if (std::fabs(x.left) < 1e-6) { x.left = 0; x.cmd = std::floor(x.cmd + .5); }
    }
    while (dt > 1e-12 && !fifo.empty()) {
        Seg& s = fifo.front();
        double m = std::max(std::fabs(s.p1), std::fabs(s.p2)), t = m / s.speed, u = std::min(t, dt);
        double f = t > 0 ? u / t : 1;
        double d1 = s.p1 * f, d2 = s.p2 * f;
        moveBy(AX_FEED, d1);
        moveBy(AX_BEND, d2);
        s.p1 -= d1; s.p2 -= d2;
        if (f >= 1 - 1e-12) {
            fifo.pop_front();
            ax[AX_FEED].cmd = std::floor(ax[AX_FEED].cmd + .5);
            ax[AX_BEND].cmd = std::floor(ax[AX_BEND].cmd + .5);
        }
        dt -= u;
    }
}

void SimCard::advance() {
    double t = clk.now(), d = t - last;
    last = t;
    while (d > 0) { double s = std::min(d, 0.002); step(s); d -= s; }
}

int SimCard::set_limit_mode(int a, int v1, int, int) { Lock l(mx); ax[a].limitOn = v1 == 0; return 0; }
int SimCard::set_stop0_mode(int a, int v, int) { Lock l(mx); advance(); ax[a].stop0 = v != 0; return 0; }
int SimCard::get_status(int a, int* v) { Lock l(mx); advance(); *v = ax[a].left != 0; return 0; }
int SimCard::get_inp_status(int* v) { Lock l(mx); advance(); *v = !fifo.empty(); return 0; }
int SimCard::get_stopdata(int a, int* v) { Lock l(mx); *v = ax[a].stopdata; return 0; }
int SimCard::set_acc(int, long v) { return v < 1 || v > 64000; }
int SimCard::set_startv(int, long v) { return v < 1 || v > 2000000; }
int SimCard::set_speed(int a, long v) {
    if (v < 1 || v > 2000000) return 1;
    Lock l(mx); advance(); ax[a].speed = v; return 0;
}
int SimCard::set_command_pos(int a, long v) { Lock l(mx); advance(); ax[a].cmd = v; return 0; }
int SimCard::set_actual_pos(int a, long v) { Lock l(mx); advance(); if (a == AX_FEED) enc = v; return 0; }
int SimCard::get_command_pos(int a, long* v) { Lock l(mx); advance(); *v = std::lround(ax[a].cmd); return 0; }
int SimCard::get_actual_pos(int a, long* v) { Lock l(mx); advance(); *v = a == AX_FEED ? std::lround(enc) : 0; return 0; }
int SimCard::pmove(int a, long p) {
    Lock l(mx); advance();
    check(ax[a].left == 0 && fifo.empty(), "new move while still moving");
    ax[a].stopdata = 0; ax[a].left = p; return 0;
}
int SimCard::dec_stop(int a) { Lock l(mx); advance(); ax[a].left = 0; ax[a].cmd = std::floor(ax[a].cmd + .5); return 0; }
int SimCard::sudden_stop(int a) { return dec_stop(a); }
int SimCard::read_bit(int n) {
    Lock l(mx); advance();
    switch (n) {
        case IN_CLAMPED: return !(out[OUT_CLAMP] && !clampFails && clk.now() - clampSince > 0.15);
        case IN_BEND_HOME: return !homeSwitch(AX_BEND);
        case IN_LIFT_HOME: return !homeSwitch(AX_LIFT);
        case IN_SWING_HOME: return !homeSwitch(AX_SWING);
        case IN_BTN_FEED: return !(buttons & 1);
        case IN_BTN_BACK: return !(buttons & 2);
    }
    return 1;
}
int SimCard::get_out(int n) { Lock l(mx); return n >= 0 && n < 16 ? out[n] : -1; }
int SimCard::write_bit(int n, int v) {
    if (n < 0 || n > 15) return 1;
    Lock l(mx); advance();
    if (n == OUT_CLAMP && v && !out[n]) clampSince = clk.now();
    if (n == OUT_CLAMP && !v) check(ax[AX_LIFT].phys / prm[Z_PPU] < 6, "clamp released with the cutter down");
    out[n] = v; return 0;
}
int SimCard::fifo_inp_move2(int a, int b, long p, long q, long s) {
    Lock l(mx); advance();
    if (a != AX_FEED || b != AX_BEND || s < 1 || fifo.size() >= 512) return 1;
    Seg g = {(double)p, (double)q, (double)s};
    fifo.push_back(g); return 0;
}
int SimCard::reset_fifo() { Lock l(mx); advance(); fifo.clear(); return 0; }
int SimCard::read_fifo_full() { Lock l(mx); advance(); return fifo.size() >= 512; }
int SimCard::read_fifo_empty() { Lock l(mx); advance(); return fifo.empty(); }
