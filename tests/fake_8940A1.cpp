// Stand-in for ADTECH's 8940A1.dll with the signatures of adt8940a1.h, driving the simulated
// machine four times faster than real time. Lets the EXE run its real-card code without hardware.
// Unsafe situations are written to fake_card.txt.
#include "../src/machine/simcard.h"
#include <cstdio>
#define API extern "C" int __stdcall
struct Quick : Clock {
    double now() { LARGE_INTEGER t, f; QueryPerformanceCounter(&t); QueryPerformanceFrequency(&f); return 4.0 * t.QuadPart / f.QuadPart; }
    void sleepMs(double) {}
};
static Quick clk;
static SimCard* sim;
static void report() {
    FILE* f = fopen("fake_card.txt", "w");
    if (!f) return;
    fprintf(f, "cuts %d\nunsafe %d\n", (int)sim->cuts.size(), (int)sim->violations.size());
    for (size_t i = 0; i < sim->cuts.size(); i++) fprintf(f, "cut at %.3f swing %.2f\n", sim->cuts[i], sim->cutSwing[i]);
    for (size_t i = 0; i < sim->violations.size(); i++) fprintf(f, "%s\n", sim->violations[i].c_str());
    fclose(f);
}
API adt8940a1_initial() { if (!sim) sim = new SimCard(clk, Params()); return 1; }
API get_lib_version(int) { return 60; }
extern "C" float __stdcall get_hardware_ver(int) { return 3.2f; }
API get_card_index(int* i) { i[0] = 7; return 0; }
#define C if (cardno != 7) return 1;
API set_limit_mode(int cardno, int axis, int v1, int v2, int logic) { C return sim->set_limit_mode(axis, v1, v2, logic); }
API set_stop0_mode(int cardno, int axis, int v, int logic) { C return sim->set_stop0_mode(axis, v, logic); }
API get_status(int cardno, int axis, int* v) { C return sim->get_status(axis, v); }
API get_inp_status(int cardno, int* v) { C return sim->get_inp_status(v); }
API get_stopdata(int cardno, int axis, int* v) { C return sim->get_stopdata(axis, v); }
API set_acc(int cardno, int axis, long v) { C return sim->set_acc(axis, v); }
API set_startv(int cardno, int axis, long v) { C return sim->set_startv(axis, v); }
API set_speed(int cardno, int axis, long v) { C return sim->set_speed(axis, v); }
API set_command_pos(int cardno, int axis, long v) { C return sim->set_command_pos(axis, v); }
API set_actual_pos(int cardno, int axis, long v) { C return sim->set_actual_pos(axis, v); }
API get_command_pos(int cardno, int axis, long* v) { C return sim->get_command_pos(axis, v); }
API get_actual_pos(int cardno, int axis, long* v) { C return sim->get_actual_pos(axis, v); }
API pmove(int cardno, int axis, long pos) { C return sim->pmove(axis, pos); }
API dec_stop(int cardno, int axis) { C return sim->dec_stop(axis); }
API sudden_stop(int cardno, int axis) { C return sim->sudden_stop(axis); }
API read_bit(int cardno, int n) { if (cardno != 7) return -1; return sim->read_bit(n); }
API get_out(int cardno, int n) { if (cardno != 7) return -1; return sim->get_out(n); }
API write_bit(int cardno, int n, int v) { C int r = sim->write_bit(n, v); if (n == 0 && !v) report(); return r; }
API fifo_inp_move2(int cardno, int a1, int a2, long p1, long p2, long speed) { C return sim->fifo_inp_move2(a1, a2, p1, p2, speed); }
API reset_fifo(int cardno) { C return sim->reset_fifo(); }
API read_fifo_full(int cardno) { return cardno == 7 ? sim->read_fifo_full() : 1; }
API read_fifo_empty(int cardno) { return cardno == 7 ? sim->read_fifo_empty() : 0; }
