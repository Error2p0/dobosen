#include "card.h"
#include <windows.h>
#include <cstdio>

namespace {
typedef int(__stdcall* F0)();
typedef int(__stdcall* F1)(int);
typedef int(__stdcall* F1P)(int, int*);
typedef int(__stdcall* F2)(int, int);
typedef int(__stdcall* F3)(int, int, int);
typedef int(__stdcall* F3L)(int, int, long);
typedef int(__stdcall* F3P)(int, int, int*);
typedef int(__stdcall* F3LP)(int, int, long*);
typedef int(__stdcall* F4)(int, int, int, int);
typedef int(__stdcall* F5)(int, int, int, int, int);
typedef int(__stdcall* FF)(int, int, int, long, long, long);
typedef float(__stdcall* FVer)(int);
typedef int(__stdcall* FIdx)(int*);

struct AdtCard : Card {
    HMODULE dll;
    int c;
    F5 limit; F4 stop0; F3P status; F1P inp; F3P stopdata; F3L acc, startv, speed, scmd, sact;
    F3LP gcmd, gact; F3L move; F2 dec, sudden, rbit, gout; F3 wbit; FF fifo; F1 rfifo, full, empty;

    AdtCard() : dll(0), c(0) {}
    ~AdtCard() { if (dll) FreeLibrary(dll); }

    int set_limit_mode(int a, int p, int n, int l) { return limit(c, a, p, n, l); }
    int set_stop0_mode(int a, int v, int l) { return stop0(c, a, v, l); }
    int get_status(int a, int* v) { return status(c, a, v); }
    int get_inp_status(int* v) { return inp(c, v); }
    int get_stopdata(int a, int* v) { return stopdata(c, a, v); }
    int set_acc(int a, long v) { return acc(c, a, v); }
    int set_startv(int a, long v) { return startv(c, a, v); }
    int set_speed(int a, long v) { return speed(c, a, v); }
    int set_command_pos(int a, long v) { return scmd(c, a, v); }
    int set_actual_pos(int a, long v) { return sact(c, a, v); }
    int get_command_pos(int a, long* v) { return gcmd(c, a, v); }
    int get_actual_pos(int a, long* v) { return gact(c, a, v); }
    int pmove(int a, long v) { return move(c, a, v); }
    int dec_stop(int a) { return dec(c, a); }
    int sudden_stop(int a) { return sudden(c, a); }
    int read_bit(int n) { return rbit(c, n); }
    int get_out(int n) { return gout(c, n); }
    int write_bit(int n, int v) { return wbit(c, n, v); }
    int fifo_inp_move2(int a, int b, long p, long q, long s) { return fifo(c, a, b, p, q, s); }
    int reset_fifo() { return rfifo(c); }
    int read_fifo_full() { return full(c); }
    int read_fifo_empty() { return empty(c); }
};

template <class T> bool load(HMODULE h, const char* n, T& f, std::string& err) {
    f = (T)(void*)GetProcAddress(h, n);
    if (!f && err.empty()) err = std::string("8940A1.dll has no function ") + n;
    return f != 0;
}
}  // namespace

Card* openAdtCard(const wchar_t* path, int cardNo, std::string& info) {
    char b[200];
    HMODULE h = LoadLibraryW(path);
    if (!h) {
        std::sprintf(b, "8940A1.dll could not be loaded (Windows error %lu).", GetLastError());
        info = b;
        return 0;
    }
    AdtCard* k = new AdtCard;
    k->dll = h;
    F0 init; F1 lib; FVer hw;
    std::string err;
    load(h, "adt8940a1_initial", init, err);
    load(h, "get_lib_version", lib, err);
    load(h, "get_hardware_ver", hw, err);
    load(h, "set_limit_mode", k->limit, err);
    load(h, "set_stop0_mode", k->stop0, err);
    load(h, "get_status", k->status, err);
    load(h, "get_inp_status", k->inp, err);
    load(h, "get_stopdata", k->stopdata, err);
    load(h, "set_acc", k->acc, err);
    load(h, "set_startv", k->startv, err);
    load(h, "set_speed", k->speed, err);
    load(h, "set_command_pos", k->scmd, err);
    load(h, "set_actual_pos", k->sact, err);
    load(h, "get_command_pos", k->gcmd, err);
    load(h, "get_actual_pos", k->gact, err);
    load(h, "pmove", k->move, err);
    load(h, "dec_stop", k->dec, err);
    load(h, "sudden_stop", k->sudden, err);
    load(h, "read_bit", k->rbit, err);
    load(h, "get_out", k->gout, err);
    load(h, "write_bit", k->wbit, err);
    load(h, "fifo_inp_move2", k->fifo, err);
    load(h, "reset_fifo", k->rfifo, err);
    load(h, "read_fifo_full", k->full, err);
    load(h, "read_fifo_empty", k->empty, err);
    if (!err.empty()) { info = err; delete k; return 0; }

    int n = init();
    if (n <= 0) {
        const char* why = n == 0 ? "no ADT-8940A1 card found"
                        : n == -1 ? "the card driver is not installed"
                        : n == -2 ? "PCI bridge fault"
                        : n == -3 ? "two cards have the same number"
                        : n == -4 ? "the card number switch cannot be read" : "unknown error";
        std::sprintf(b, "Motion card not available: %s (code %d).", why, n);
        info = b;
        delete k;
        return 0;
    }
    k->c = cardNo;
    // Newer library versions number the cards by the rotary switch on the card.
    FIdx index = (FIdx)(void*)GetProcAddress(h, "get_card_index");
    int idx[10] = {0};
    if (index && cardNo == 0 && index(idx) == 0 && idx[0] >= 0 && idx[0] < 10) k->c = idx[0];
    std::sprintf(b, "ADT-8940A1 card %d, hardware V%.1f, library %d", k->c, (double)hw(k->c), lib(k->c));
    info = b;
    return k;
}
