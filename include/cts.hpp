#pragma once
// Clock tree synthesis on a placed design, with useful skew (clock concurrent optimization):
//  1. the clock network below the clock port (any buffer tree from synthesis) is taken out and
//     its clock pins (registers, SRAMs) collected
//  2. a new tree is built on the placement: the clock pins are split into groups of nearby pins
//     (recursive bisection, at most max_fanout per buffer), a buffer at each group's centre, and
//     the same again over the buffers up to the clock port. Every clock pin sits behind the same
//     number of tree buffers.
//  3. useful skew: a register whose hold fails gets an earlier clock than the registers feeding
//     it (they get pad buffers above their leaf buffer), as far as setup allows. The pad counts
//     come from a system of difference constraints, one per launch -> capture pair, solved as
//     shortest paths (Bellman-Ford). Pairs that conflict are left to delay cells.
#include "cell_netlist.hpp"
#include "floorplan.hpp"
#include "lef.hpp"
#include "liberty.hpp"
#include "timer.hpp"
#include <map>
#include <string>
#include <tuple>
#include <unordered_map>
#include <vector>

struct CtsOptions {
    std::string leaf_buffer = "sg13cmos5l_buf_8";   // drives the clock pins
    std::string buffer = "sg13cmos5l_buf_16";       // drives other tree buffers
    std::string pad_buffer = "sg13cmos5l_buf_2";    // extra delay above a leaf buffer (useful skew)
    int max_fanout = 16;
};

struct CtsResult {
    int sinks = 0;      // clock pins
    int removed = 0;    // buffers of the old clock network taken out
    int buffers = 0;    // tree buffers
    int pads = 0;       // pad buffers for useful skew
    int levels = 0;     // tree buffers between the clock port and a clock pin
};

// The net driven by the clock source port (the first source of the first SDC clock), or -1
int clockNet(const CellNetlist& nl, const std::vector<std::string>& sources);

// Rebuilds the clock network below `clock_net` on the current placement. pads[instance name]
// gives a clock pin's pad buffers; the pins with the same count share leaf buffers.
CtsResult buildClockTree(Floorplan& fp, CellNetlist& nl, const Lef& lef, const Library& lib, int clock_net,
                         const std::unordered_map<std::string, int>& pads, const CtsOptions& opt = {});

// One corner's timing for the skew solver: delay of one pad buffer there, and which checks to use
struct SkewCorner {
    const TimingResult* timing = nullptr;
    double pad_ps = 0;
    bool hold = false, setup = false;
    double hold_target = 0;   // hold slack to reach (the margin at the fast corner)
};

struct SkewReport {
    int registers = 0;          // instances with a clock pin in the constraints
    int pairs = 0;              // launch -> capture constraints
    int dropped = 0;            // hold constraints needing more than max_pads (delay cells do the rest)
    double relaxed = 0;         // pads every hold bound was relaxed by, where the constraints conflict
    int padded = 0;             // registers with at least one pad
    int pads = 0;               // sum of pads over the registers
};

// Constraints measured so far, kept between calls (the worst path into an endpoint changes as
// the clocks move): (launch, capture, hold) by instance name ("" for a port) -> bound in pads
using SkewMemory = std::map<std::tuple<std::string, std::string, bool>, double>;

// New pad counts per instance name, from timing measured with `current` pads in place
std::unordered_map<std::string, int> usefulSkew(const CellNetlist& nl, const std::vector<SkewCorner>& corners,
                                                const std::unordered_map<std::string, int>& current, int max_pads,
                                                SkewMemory& memory, SkewReport& report);

// Delay of one pad buffer driving a leaf buffer, in a corner's Liberty library (ps)
double padDelay(const Library& lib, const CtsOptions& opt = {});
