// The functions of the ADTECH ADT-8940A1 motion card this program uses.
// Meaning of arguments and return values as in ADTECH's adt8940a1.h.
#pragma once
#include <string>
#include <vector>

enum Axis { AX_FEED = 1, AX_BEND = 2, AX_LIFT = 3, AX_SWING = 4 };

// Terminals, as used by the original program.
enum Input {
    IN_FEED_HOME = 2, IN_CLAMPED = 3, IN_BEND_HOME = 8, IN_LIFT_HOME = 14,
    IN_BTN_FEED = 18, IN_BTN_BACK = 19, IN_SWING_HOME = 20
};
enum Output { OUT_SPINDLE = 0, OUT_CLAMP = 3, OUT_BENDER = 4, OUT_REVERSE = 7 };

struct Card {
    virtual ~Card() {}
    virtual int set_limit_mode(int axis, int v1, int v2, int logic) = 0;
    virtual int set_stop0_mode(int axis, int v, int logic) = 0;
    virtual int get_status(int axis, int* v) = 0;
    virtual int get_inp_status(int* v) = 0;
    virtual int get_stopdata(int axis, int* v) = 0;
    virtual int set_acc(int axis, long v) = 0;
    virtual int set_startv(int axis, long v) = 0;
    virtual int set_speed(int axis, long v) = 0;
    virtual int set_command_pos(int axis, long v) = 0;
    virtual int set_actual_pos(int axis, long v) = 0;
    virtual int get_command_pos(int axis, long* v) = 0;
    virtual int get_actual_pos(int axis, long* v) = 0;
    virtual int pmove(int axis, long pulses) = 0;
    virtual int dec_stop(int axis) = 0;
    virtual int sudden_stop(int axis) = 0;
    virtual int read_bit(int n) = 0;
    virtual int get_out(int n) = 0;
    virtual int write_bit(int n, int v) = 0;
    virtual int fifo_inp_move2(int a1, int a2, long p1, long p2, long speed) = 0;
    virtual int reset_fifo() = 0;
    virtual int read_fifo_full() = 0;
    virtual int read_fifo_empty() = 0;
};

// Finds the 8940A1.dll that fits this Windows version (in the folder, its subfolders or the
// system folder), loads it and initialises the card. Returns 0 when there is no usable card.
struct CardReport {
    void (*log)(void* ctx, const std::string& line);
    void* ctx;
    std::string info;                  // card description, or what to do about the problem
    std::vector<std::string> lines;    // details for the log
    std::wstring setup;                // ADTECH's driver setup, if found
    bool needSetup;
    CardReport() : log(0), ctx(0), needSetup(false) {}
};
Card* findAdtCard(const wchar_t* folder, int cardNo, CardReport& r);
