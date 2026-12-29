#include "controller.h"
#include "../core/trajectory.h"
#include <algorithm>
#include <cmath>
#include <cstdio>

static const char* axisName(int a) {
    static const char* n[] = {"", "strip feed", "bender", "cutter up/down", "cutter swing"};
    return n[a];
}

static std::string fmt(const char* f, double a, double b = 0) {
    char t[200];
    std::sprintf(t, f, a, b);
    return t;
}

Controller::Controller(Card& c, Clock& k, const Params& prm, LogFn l, void* ctx)
    : card(c), clk(k), p(prm), logFn(l), logCtx(ctx), hasCmd(false), busy(false), stopReq(false),
      pauseReq(false), quit(false), jogHold(false), buttonsOn(false), xNominal(0), btnSeen(0),
      btnCount(0), btnArmed(false) {
    for (int i = 0; i < 5; i++) known[i] = false;
    initCard();
    st.message = "Not homed. Press Home before the first job.";
    refresh();
}

void Controller::initCard() {
    card.reset_fifo();
    for (int a = 1; a <= 4; a++) {
        card.set_command_pos(a, 0);
        card.set_actual_pos(a, 0);
        card.set_startv(a, 1000);
        card.set_stop0_mode(a, 0, 0);
    }
    // IN18 and IN19 carry the feed buttons on this machine, not limit switches of the
    // swing axis. Without this, pressing a button would stop the swing in mid-cut.
    card.set_limit_mode(AX_SWING, 1, 1, 0);
}

void Controller::start() { thread.start(entry, this); }
void Controller::entry(void* self) { ((Controller*)self)->loop(); }

void Controller::shutdown() {
    stopReq = true;
    quit = true;
    thread.join();
    halt();
    out(OUT_CLAMP, 0);
    card.set_limit_mode(AX_SWING, 0, 0, 0);   // as the card powers up
}

void Controller::loop() {
    while (!quit) {
        Command c;
        {
            Lock l(mx);
            if (hasCmd) { c = queued; hasCmd = false; }
        }
        if (c.type != CMD_NONE) {
            execute(c);
            Lock l(mx);
            busy = false;
        } else {
            poll();
            clk.sleepMs(15);
        }
    }
}

bool Controller::post(const Command& c) {
    Lock l(mx);
    if (busy || quit) return false;
    busy = hasCmd = true;
    stopReq = pauseReq = false;
    if (c.type == CMD_JOG) jogHold = true;
    queued = c;
    return true;
}

void Controller::stop() { stopReq = true; jogHold = false; }
void Controller::pause(bool on) { pauseReq = on; }
void Controller::jogRelease() { jogHold = false; }
void Controller::enableButtons(bool on) { buttonsOn = on; }
Status Controller::status() { Lock l(mx); return st; }
void Controller::log(const std::string& s) { if (logFn) logFn(logCtx, s); }

void Controller::say(State s, const std::string& m) {
    Lock l(mx);
    st.state = s;
    st.message = m;
}

void Controller::refresh() {
    double pos[5] = {0};
    for (int a = 1; a <= 4; a++) pos[a] = degOf(a);
    long e = 0;
    card.get_actual_pos(AX_FEED, &e);
    unsigned in = 0, o = 0;
    static const int ins[] = {IN_FEED_HOME, IN_CLAMPED, IN_BEND_HOME, IN_LIFT_HOME, IN_BTN_FEED, IN_BTN_BACK, IN_SWING_HOME};
    for (size_t i = 0; i < sizeof ins / sizeof ins[0]; i++) if (card.read_bit(ins[i]) == 0) in |= 1u << ins[i];
    for (int i = 0; i < 8; i++) if (card.get_out(i) == 1) o |= 1u << i;
    Lock l(mx);
    for (int a = 1; a <= 4; a++) st.pos[a] = pos[a];
    st.encoder = p[ENC_PPU] > 0 ? e / p[ENC_PPU] : 0;
    st.inputs = in;
    st.outputs = o;
    st.homed = known[AX_BEND] && known[AX_LIFT] && known[AX_SWING];
}

void Controller::fail(const std::string& why) { Abort a = {why, true}; throw a; }

void Controller::checkStop() {
    if (stopReq) { Abort a = {"Stopped.", false}; throw a; }
}

void Controller::wait(double ms) {
    double end = clk.now() + ms / 1000;
    int n = 0;
    while (clk.now() < end) {
        checkStop();
        clk.sleepMs(std::min(5., std::max(1., (end - clk.now()) * 1000)));
        if (++n % 10 == 0) refresh();
    }
}

double Controller::ppu(int a) const {
    return a == AX_FEED ? p[X_PPU] : a == AX_BEND ? p[Y_PPU] : a == AX_LIFT ? p[Z_PPU] : p[A_PPU];
}

double Controller::degOf(int a) {
    long v = 0;
    card.get_command_pos(a, &v);
    return v / ppu(a);
}

void Controller::setSpeed(int a, double unitsPerMin) {
    static const ParamId acc[] = {X_ACC, X_ACC, Y_ACC, Z_ACC, A_ACC};
    long v = std::max(1L, std::min(1000000L, std::lround(std::fabs(unitsPerMin) * ppu(a) / 60)));
    long ac = std::max(1L, std::min(64000L, std::lround(p[acc[a]] * 10000)));   // card unit: 125 pulses/s2
    if (card.set_startv(a, std::min(1000L, v)) || card.set_speed(a, v) || card.set_acc(a, ac))
        fail(std::string("The card refused the speed settings of the ") + axisName(a) + ".");
}

void Controller::waitStop(int a) {
    double t = clk.now();
    for (int n = 0;; n++) {
        int v = 0, q = 0;
        card.get_status(a, &v);
        card.get_inp_status(&q);
        if (!v && !q) return;
        checkStop();
        if (n % 10 == 9) refresh();
        if (clk.now() - t > 600) fail(std::string("Timeout: the ") + axisName(a) + " does not stop.");
        clk.sleepMs(4);
    }
}

static std::string stopReason(int d) {
    std::string s;
    if (d & 1) s += " plus limit";
    if (d & 2) s += " minus limit";
    if (d & 4) s += " home switch";
    if (d & 8) s += " stop input";
    return s.empty() ? " unknown cause" : s;
}

void Controller::moveBy(int a, long pulses, double speed, const char* what) {
    if (!pulses) return;
    checkStop();
    long from = 0, to = 0;
    card.get_command_pos(a, &from);
    setSpeed(a, speed);
    if (card.pmove(a, pulses)) fail(std::string("The card refused to move: ") + what);
    waitStop(a);
    card.get_command_pos(a, &to);
    if (to != from + pulses) {
        int d = 0;
        card.get_stopdata(a, &d);
        known[a] = false;
        fail(std::string("The ") + what + " stopped early:" + stopReason(d) + ".");
    }
}

void Controller::moveTo(int a, double units, double speed) {
    long cur = 0;
    card.get_command_pos(a, &cur);
    moveBy(a, std::lround(units * ppu(a)) - cur, speed, axisName(a));
}

// Everything off, everything still. The clamp keeps its state: the cutter may be in the strip.
void Controller::halt() {
    card.write_bit(OUT_SPINDLE, 0);
    card.reset_fifo();
    for (int a = 1; a <= 4; a++) card.dec_stop(a);
    double t = clk.now();
    bool moving = true, forced = false;
    while (moving && clk.now() - t < 2) {
        moving = false;
        for (int a = 1; a <= 4; a++) { int v = 0; card.get_status(a, &v); if (v) moving = true; }
        if (moving && !forced && clk.now() - t > 1) {
            for (int a = 1; a <= 4; a++) { card.sudden_stop(a); known[a] = false; }
            forced = true;
        }
        if (moving) clk.sleepMs(5);
    }
    card.reset_fifo();
    for (int a = 1; a <= 4; a++) card.set_stop0_mode(a, 0, 0);
    static const int off[] = {OUT_SPINDLE, 1, 2, OUT_BENDER, 5, 6, OUT_REVERSE};
    for (size_t i = 0; i < sizeof off / sizeof off[0]; i++) card.write_bit(off[i], 0);
}

void Controller::out(int n, int v) {
    if (card.write_bit(n, v)) fail(fmt("Output %.0f could not be switched.", n));
}

// ------------------------------------------------------------------- homing

void Controller::homeAxis(int a) {
    ParamId hv = a == AX_BEND ? Y_HOMEV : a == AX_LIFT ? Z_HOMEV : A_HOMEV;
    ParamId zo = a == AX_BEND ? Y_ZOFF : a == AX_LIFT ? Z_ZOFF : A_ZOFF;
    ParamId zv = a == AX_BEND ? Y_ZOFFV : a == AX_LIFT ? Z_ZOFFV : A_ZOFFV;
    ParamId av = a == AX_BEND ? Y_AUTOV : a == AX_LIFT ? Z_AUTOV : A_AUTOV;
    int home = a == AX_BEND ? IN_BEND_HOME : a == AX_LIFT ? IN_LIFT_HOME : IN_SWING_HOME;
    double dir = p[hv] > 0 ? 1 : -1;
    say(ST_BUSY, std::string("Homing: ") + axisName(a));
    card.set_stop0_mode(a, 0, 0);
    // Same approach as the original program: get clear of the switch, then seek it.
    if (a != AX_LIFT) {
        if (known[a]) moveTo(a, 0, p[av]);
        else moveBy(a, std::lround(-dir * (a == AX_BEND ? 30 : std::fabs(p[zo])) * ppu(a)), p[av], axisName(a));
    }
    known[a] = false;
    checkStop();
    long from = 0, to = 0;
    card.get_command_pos(a, &from);
    // The cutter slide is about 180 mm long; do not push on if its switch fails.
    const long reach = std::lround(dir * (a == AX_LIFT ? 220 : 400) * ppu(a));
    bool seen = card.read_bit(home) == 0;
    setSpeed(a, p[hv]);
    // Already on the switch: the card may ignore the move, which is fine.
    if (card.set_stop0_mode(a, 1, 0) || (card.pmove(a, reach) && !seen))
        fail(std::string("The card refused to home the ") + axisName(a) + ".");
    for (int n = 0;; n++) {
        int v = 0;
        card.get_status(a, &v);
        if (card.read_bit(home) == 0) seen = true;
        if (!v) break;
        checkStop();
        if (n % 10 == 9) refresh();
        clk.sleepMs(2);
    }
    int d = 0;
    card.get_stopdata(a, &d);
    card.set_stop0_mode(a, 0, 0);
    card.get_command_pos(a, &to);
    if (to - from == reach) fail(std::string("Home switch not found: ") + axisName(a) + ".");
    if (!seen && !(d & 4)) fail(std::string("Homing the ") + axisName(a) + " ended early:" + stopReason(d) + ".");
    moveBy(a, std::lround(p[zo] * ppu(a)), p[zv], axisName(a));
    card.set_command_pos(a, 0);
    card.set_actual_pos(a, 0);
    known[a] = true;
}

void Controller::homeAll() {
    out(OUT_SPINDLE, 0);
    homeAxis(AX_LIFT);       // cutter out of the strip before anything else moves
    out(OUT_CLAMP, 0);
    homeAxis(AX_SWING);
    homeAxis(AX_BEND);
}

// ---------------------------------------------------------------- job steps

void Controller::requireFeedSafe() {
    if (!known[AX_LIFT]) fail("Home the machine before feeding.");
    if (std::fabs(degOf(AX_LIFT)) > 1) fail("The cutter is not up. Home the machine first.");
    if (card.get_out(OUT_CLAMP) == 1) fail("The strip is still clamped.");
}

void Controller::feedTo(double x) {
    requireFeedSafe();
    xNominal = x;
    moveTo(AX_FEED, x, p[X_AUTOV]);
}

void Controller::bendPath(const std::vector<Pt>& path) {
    requireFeedSafe();
    Limits l;
    l.vx = p[X_AUTOV] / 60;
    l.vy = p[Y_AUTOV] / 60;
    l.ax = p[X_ACC] * 1250000 / p[X_PPU];
    l.v0 = 1000 / p[X_PPU];
    long x0 = 0, y0 = 0, x1 = 0, y1 = 0;
    card.get_command_pos(AX_FEED, &x0);
    card.get_command_pos(AX_BEND, &y0);
    std::vector<Slice> s = planPath(Pt(x0 / p[X_PPU], y0 / p[Y_PPU]), path, l, p[X_PPU], p[Y_PPU], 0.01);
    xNominal = path.back().x;
    card.reset_fifo();
    // Slices beyond the buffer size follow while the first ones run.
    for (size_t i = 0; i < s.size(); i++) {
        double t = clk.now();
        while (card.read_fifo_full() == 1) {
            checkStop();
            refresh();
            if (clk.now() - t > 60) fail("The card's motion buffer does not empty.");
            clk.sleepMs(10);
        }
        checkStop();
        if (card.fifo_inp_move2(AX_FEED, AX_BEND, s[i].dx, s[i].dy, s[i].speed))
            fail("The card refused a combined move.");
    }
    double t = clk.now(), idle = 0;
    for (int n = 0;; n++) {
        int a = 0, b = 0, q = 0;
        card.get_status(AX_FEED, &a);
        card.get_status(AX_BEND, &b);
        card.get_inp_status(&q);
        bool empty = card.read_fifo_empty() == 1;
        if (!a && !b && !q) {
            if (empty) break;
            // Not moving although steps are waiting: a limit input stopped the axes.
            if (idle == 0) idle = clk.now();
            else if (clk.now() - idle > 0.5) break;
        } else idle = 0;
        checkStop();
        if (n % 10 == 9) refresh();
        if (clk.now() - t > 600) fail("Timeout in a combined move.");
        clk.sleepMs(4);
    }
    card.get_command_pos(AX_FEED, &x1);
    card.get_command_pos(AX_BEND, &y1);
    if (x1 != std::lround(path.back().x * p[X_PPU]) || y1 != std::lround(path.back().y * p[Y_PPU])) {
        int d = 0, e = 0;
        card.get_stopdata(AX_FEED, &d);
        card.get_stopdata(AX_BEND, &e);
        known[AX_BEND] = false;
        fail("Bending stopped early:" + stopReason(d | e) + ".");
    }
}

// The rollers can slip. Before every cut the strip is moved until the encoder agrees.
void Controller::sync() {
    if (p[HAS_ENC] < .5) return;
    requireFeedSafe();
    double tol = std::max(p[ENC_PREC], 2 / p[X_PPU]), err = 0;
    long nominal = std::lround(xNominal * p[X_PPU]);
    for (int i = 0; i < 10; i++) {
        long e = 0;
        card.get_actual_pos(AX_FEED, &e);
        err = nominal / p[X_PPU] - e / p[ENC_PPU];
        if (std::fabs(err) <= tol) {
            card.set_command_pos(AX_FEED, nominal);
            if (i) log(fmt("  encoder correction: %.0f step(s), %.3f mm left", i, err));
            return;
        }
        if (std::fabs(err) > 5 + 0.03 * xNominal)
            fail(fmt("The encoder reads %.1f mm but the strip should be at %.1f mm. "
                     "Check that the strip is gripped and the encoder wheel turns.", e / p[ENC_PPU], xNominal));
        moveBy(AX_FEED, std::lround(err * p[X_PPU]), p[X_AUTOV], axisName(AX_FEED));
        wait(60);
    }
    fail(fmt("The strip position could not be corrected (still %.2f mm off).", err));
}

void Controller::clamp() {
    out(OUT_CLAMP, 1);
    double t = clk.now();
    while (card.read_bit(IN_CLAMPED) != 0) {
        checkStop();
        if (clk.now() - t > 5) {
            out(OUT_CLAMP, 0);
            fail("The clamp did not report closed. Check the air pressure (0.6 - 0.8 MPa).");
        }
        clk.sleepMs(5);
    }
}

void Controller::doOp(const Op& op) {
    switch (op.type) {
        case OP_FEED: feedTo(op.a); break;
        case OP_BEND:
            if (!known[AX_BEND]) fail("Home the machine before bending.");
            if (std::fabs(op.a) > p[MAX_BEND] + .01) fail("Bender angle beyond the maximum.");
            moveTo(AX_BEND, op.a, p[Y_AUTOV]);
            break;
        case OP_BENDPATH: bendPath(op.path); break;
        case OP_SYNC: sync(); break;
        case OP_CLAMP: clamp(); break;
        case OP_UNCLAMP:
            if (!known[AX_LIFT] || std::fabs(degOf(AX_LIFT)) > 1) fail("The cutter is still down; the clamp stays closed.");
            out(OUT_CLAMP, 0);
            break;
        case OP_SPINDLE_ON: out(OUT_SPINDLE, 1); break;
        case OP_SPINDLE_OFF: out(OUT_SPINDLE, 0); break;
        case OP_SWING:
            if (!known[AX_SWING]) fail("Home the machine before cutting.");
            moveTo(AX_SWING, op.a, p[A_AUTOV]);
            break;
        case OP_LIFT:
            if (!known[AX_LIFT]) fail("Home the machine before cutting.");
            if (op.a > 1 && (card.get_out(OUT_CLAMP) != 1 || card.read_bit(IN_CLAMPED) != 0))
                fail("The strip is not clamped; the cutter stays up.");
            if (op.a > 1 && card.get_out(OUT_SPINDLE) != 1) fail("The cutter motor is off; the cutter stays up.");
            moveTo(AX_LIFT, op.a, op.a > 1 ? p.cutSpeed : p[Z_AUTOV]);
            break;
        case OP_DWELL: wait(op.a); break;
        case OP_PAUSE: wait(op.a * 1000); break;
    }
}

void Controller::run(const std::vector<Op>& ops, bool job) {
    if (!known[AX_BEND] || !known[AX_LIFT] || !known[AX_SWING]) fail("Home the machine first.");
    if (job) {
        requireFeedSafe();
        for (int a = AX_BEND; a <= AX_SWING; a++) moveTo(a, 0, a == AX_BEND ? p[Y_AUTOV] : a == AX_LIFT ? p[Z_AUTOV] : p[A_AUTOV]);
        card.set_command_pos(AX_FEED, 0);
        card.set_actual_pos(AX_FEED, 0);
        xNominal = 0;
    }
    for (size_t i = 0; i < ops.size(); i++) {
        std::string d = describe(ops[i]);
        {
            Lock l(mx);
            st.op = (int)i;
            st.opCount = (int)ops.size();
        }
        if (pauseReq) {
            say(ST_PAUSED, "Paused. Next: " + d);
            log("paused");
            while (pauseReq) { checkStop(); refresh(); clk.sleepMs(20); }
        }
        checkStop();
        say(job ? ST_RUNNING : ST_BUSY, d);
        log(fmt("%5.0f  ", i + 1.) + d);
        doOp(ops[i]);
        refresh();
        Lock l(mx);
        st.feed = xNominal;
    }
    Lock l(mx);
    st.op = st.opCount;
}

void Controller::jog(int dir) {
    requireFeedSafe();
    say(ST_BUSY, dir > 0 ? "Feeding strip" : "Pulling strip back");
    if (dir < 0) out(OUT_REVERSE, 1);
    setSpeed(AX_FEED, p[X_MANV]);
    if (card.pmove(AX_FEED, dir * std::lround(10000 * p[X_PPU]))) fail("The card refused to feed.");
    for (int n = 0;; n++) {
        int v = 0;
        card.get_status(AX_FEED, &v);
        if (!v) break;
        if (stopReq || !jogHold) card.dec_stop(AX_FEED);
        if (n % 10 == 9) refresh();
        clk.sleepMs(5);
    }
    out(OUT_REVERSE, 0);
    checkStop();
}

void Controller::execute(const Command& c) {
    try {
        switch (c.type) {
            case CMD_HOME: log("home"); homeAll(); say(ST_IDLE, "Homed. Ready."); break;
            case CMD_RUN:
                log(fmt("job start, %.0f steps", (double)c.ops.size()));
                run(c.ops, true);
                say(ST_IDLE, "Job finished.");
                log("job finished");
                break;
            case CMD_OPS: run(c.ops, false); say(ST_IDLE, "Done."); break;
            case CMD_FEED_BY:
                requireFeedSafe();
                say(ST_BUSY, fmt("Feeding %.1f mm", c.value));
                if (c.value < 0) out(OUT_REVERSE, 1);
                moveBy(AX_FEED, std::lround(c.value * p[X_PPU]), p[X_MANV], axisName(AX_FEED));
                out(OUT_REVERSE, 0);
                say(ST_IDLE, "Ready.");
                break;
            case CMD_AXIS_TO:
                if (c.n != AX_BEND && c.n != AX_SWING) fail("Only the bender and the swing can be moved by hand.");
                if (!known[c.n]) fail("Home the machine first.");
                if (c.n == AX_SWING && (!known[AX_LIFT] || std::fabs(degOf(AX_LIFT)) > 1)) fail("The cutter is not up.");
                if (c.n == AX_BEND && std::fabs(c.value) > p[MAX_BEND]) fail("Bender angle beyond the maximum.");
                if (c.n == AX_SWING && (c.value < -45 || c.value > 200)) fail("Swing angle out of range.");
                say(ST_BUSY, std::string("Moving the ") + axisName(c.n));
                moveTo(c.n, c.value, c.n == AX_BEND ? p[Y_MANV] : p[A_MANV]);
                say(ST_IDLE, "Ready.");
                break;
            case CMD_OUTPUT:
                if (c.n == OUT_CLAMP && c.value == 0 && !(known[AX_LIFT] && std::fabs(degOf(AX_LIFT)) <= 1))
                    fail("The cutter may be in the strip. Home the machine; that releases the clamp.");
                if (c.n != OUT_CLAMP && c.n != OUT_SPINDLE) fail("This output is not available by hand.");
                out(c.n, c.value != 0);
                say(ST_IDLE, "Ready.");
                break;
            case CMD_JOG: jog(c.n); say(ST_IDLE, "Ready."); break;
            case CMD_PARAMS: {
                // Pulses per unit may change, so the axis counters lose their meaning.
                bool same = c.params[Y_PPU] == p[Y_PPU] && c.params[Z_PPU] == p[Z_PPU] && c.params[A_PPU] == p[A_PPU] &&
                            c.params[Y_ZOFF] == p[Y_ZOFF] && c.params[Z_ZOFF] == p[Z_ZOFF] && c.params[A_ZOFF] == p[A_ZOFF];
                p = c.params;
                if (!same) for (int a = 1; a <= 4; a++) known[a] = false;
                say(ST_IDLE, same ? "Settings changed." : "Settings changed. Home the machine again.");
                break;
            }
            case CMD_NONE: break;
        }
    } catch (const Abort& a) {
        // State at the moment of the fault, for finding the cause from the log file.
        refresh();
        Status s = status();
        char t[200];
        std::sprintf(t, "  strip %.2f encoder %.2f bender %.2f lift %.2f swing %.2f inputs %06x outputs %02x",
                     s.pos[1], s.encoder, s.pos[2], s.pos[3], s.pos[4], s.inputs, s.outputs);
        halt();
        jogHold = false;
        log((a.fault ? "FAULT: " : "") + a.why);
        log(t);
        say(a.fault ? ST_FAULT : ST_IDLE, a.why);
    }
    pauseReq = false;
    refresh();
}

void Controller::poll() {
    refresh();
    int b = 0;
    if (card.read_bit(IN_BTN_FEED) == 0) b |= 1;
    if (card.read_bit(IN_BTN_BACK) == 0) b |= 2;
    // Only react to a button that was seen released before and is pressed twice in a row.
    if (b == 0) btnArmed = true;
    btnCount = b == btnSeen ? btnCount + 1 : 0;
    btnSeen = b;
    if (!buttonsOn || !btnArmed || (b != 1 && b != 2) || btnCount < 2) return;
    int n = b == 1 ? IN_BTN_FEED : IN_BTN_BACK;
    {
        Lock l(mx);
        if (busy) return;
        busy = true;
        stopReq = false;
    }
    btnArmed = false;
    try {
        requireFeedSafe();
        say(ST_BUSY, b == 1 ? "Feeding strip (button)" : "Pulling strip back (button)");
        if (b == 2) out(OUT_REVERSE, 1);
        setSpeed(AX_FEED, p[X_MANV]);
        card.pmove(AX_FEED, (b == 1 ? 1 : -1) * std::lround(10000 * p[X_PPU]));
        for (int k = 0;; k++) {
            int v = 0;
            card.get_status(AX_FEED, &v);
            if (!v) break;
            if (stopReq || card.read_bit(n) != 0) card.dec_stop(AX_FEED);
            if (k % 10 == 9) refresh();
            clk.sleepMs(5);
        }
        out(OUT_REVERSE, 0);
        say(ST_IDLE, "Ready.");
    } catch (const Abort& a) {
        halt();
        say(a.fault ? ST_FAULT : ST_IDLE, a.why);
    }
    Lock l(mx);
    busy = false;
}
