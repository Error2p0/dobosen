// Runs jobs and manual commands on the card in a thread of its own.
#pragma once
#include "../core/params.h"
#include "../core/planner.h"
#include "card.h"
#include "platform.h"
#include <atomic>
#include <string>
#include <vector>

enum State { ST_IDLE, ST_BUSY, ST_RUNNING, ST_PAUSED, ST_FAULT };

struct Status {
    State state;
    std::string message;
    double pos[5];           // strip mm, bender deg, cutter down mm, swing deg (index = Axis)
    double encoder;          // mm
    bool homed;
    unsigned inputs, outputs;   // bit set = signal active
    int op, opCount;         // progress of the running job
    double feed;             // strip position within the job
    Status() : state(ST_IDLE), encoder(0), homed(false), inputs(0), outputs(0), op(0), opCount(0), feed(0) {
        for (int i = 0; i < 5; i++) pos[i] = 0;
    }
};

enum CmdType { CMD_NONE, CMD_HOME, CMD_RUN, CMD_FEED_BY, CMD_AXIS_TO, CMD_OUTPUT, CMD_OPS, CMD_JOG, CMD_PARAMS };
struct Command {
    CmdType type;
    int n;                   // axis, output number or jog direction
    double value;
    std::vector<Op> ops;
    Params params;
    Command(CmdType t = CMD_NONE, int k = 0, double v = 0) : type(t), n(k), value(v) {}
};

typedef void (*LogFn)(void* ctx, const std::string& line);

class Controller {
public:
    Controller(Card& card, Clock& clock, const Params& p, LogFn log = 0, void* logCtx = 0);
    void start();                    // starts the thread
    void shutdown();                 // stops everything and ends the thread

    bool post(const Command& c);     // false when busy
    void stop();                     // stop button: ends any motion at once
    void pause(bool on);             // takes effect between two steps
    void jogRelease();               // ends CMD_JOG
    void enableButtons(bool on);     // physical feed/back buttons on the machine
    Status status();

    void execute(const Command& c);  // one command on the calling thread (used by the tests)
    void poll();                     // idle work: buttons and status

private:
    struct Abort { std::string why; bool fault; };
    Card& card;
    Clock& clk;
    Params p;
    LogFn logFn; void* logCtx;
    Thread thread;
    Mutex mx;
    Status st;
    Command queued;
    bool hasCmd, busy;
    std::atomic<bool> stopReq, pauseReq, quit, jogHold, buttonsOn;
    bool known[5];                   // axis position is trustworthy
    double xNominal;
    int btnSeen, btnCount;
    bool btnArmed;

    static void entry(void* self);
    void loop();
    void log(const std::string& s);
    void say(State s, const std::string& m);
    void refresh();
    void fail(const std::string& why);
    void checkStop();
    void wait(double ms);
    double ppu(int axis) const;
    double degOf(int axis);
    void setSpeed(int axis, double unitsPerMin);
    void moveBy(int axis, long pulses, double speed, const char* what);
    void moveTo(int axis, double units, double speed);
    void waitStop(int axis);
    void halt();
    void initCard();

    void out(int n, int v);
    void homeAll();
    void homeAxis(int axis);
    void run(const std::vector<Op>& ops, bool job);
    void doOp(const Op& op);
    void feedTo(double x);
    void bendPath(const std::vector<Pt>& path);
    void sync();
    void clamp();
    void requireFeedSafe();
    void jog(int dir);
};
