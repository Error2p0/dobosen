// A simulated card with the machine attached to it. Used without hardware and by the tests.
#pragma once
#include "../core/params.h"
#include "card.h"
#include "platform.h"
#include <deque>
#include <string>
#include <vector>

struct SimCard : Card {
    SimCard(Clock& c, const Params& p);

    // Fault injection and results for the tests.
    bool clampFails, encoderDead, noHomeSwitch;
    double slip;                 // fraction of feed lost between rollers and strip
    double limitAt;              // feed position (mm) where a limit input trips, 0 = never
    int buttons;                 // 1 = feed pressed, 2 = back pressed
    std::vector<std::string> violations;
    std::vector<double> cuts;    // strip position of every completed cutter stroke
    std::vector<double> cutSwing;
    double truePos(int axis);    // mechanical position, in pulses

    int set_limit_mode(int, int, int, int);
    int set_stop0_mode(int, int, int);
    int get_status(int, int*);
    int get_inp_status(int*);
    int get_stopdata(int, int*);
    int set_acc(int, long);
    int set_startv(int, long);
    int set_speed(int, long);
    int set_command_pos(int, long);
    int set_actual_pos(int, long);
    int get_command_pos(int, long*);
    int get_actual_pos(int, long*);
    int pmove(int, long);
    int dec_stop(int);
    int sudden_stop(int);
    int read_bit(int);
    int get_out(int);
    int write_bit(int, int);
    int fifo_inp_move2(int, int, long, long, long);
    int reset_fifo();
    int read_fifo_full();
    int read_fifo_empty();

private:
    struct Ax {
        double phys, cmd;        // mechanical and commanded position, pulses
        double left;             // pulses still to go, signed
        double speed;            // pulses/s
        bool stop0; int stopdata; bool limitOn;
        Ax() : phys(0), cmd(0), left(0), speed(1000), stop0(false), stopdata(0), limitOn(true) {}
    } ax[5];
    struct Seg { double p1, p2, speed; };
    std::deque<Seg> fifo;
    double enc, last, clampSince, feedTotal;
    int out[16];
    bool down;
    Clock& clk;
    Params prm;
    Mutex mx;

    void advance();
    void step(double dt);
    void moveBy(int a, double d);
    bool homeSwitch(int a);
    void check(bool ok, const char* what);
};
