#pragma once
// Hold repair from real timing: delay cells in front of the flip-flop inputs whose hold check
// fails, as OpenROAD's repair_timing -hold does. Run it at the fast corner (where hold is
// tightest), with post-route SPEF when there is one.
//
// Each round times the netlist, puts one delay cell before every data pin whose hold slack is
// below the margin, and times it again; a delay cell that makes its own endpoint fail setup
// (when it passed before) is taken out again and that pin is left alone.
#include "cell_netlist.hpp"
#include "liberty.hpp"
#include "sdc.hpp"
#include "timer.hpp"
#include <functional>
#include <string>

struct HoldFixOptions {
    std::string delay_cell = "sg13cmos5l_dlygate4sd3_1";
    double margin_ps = 0;        // hold slack to reach (LibreLane's PL_RESIZER_HOLD_SLACK_MARGIN)
    int max_rounds = 10;
    // Setup is judged by this timer when given (for example the slow corner, where setup is
    // tightest), instead of the corner the hold check runs at
    std::function<TimingResult(const CellNetlist&)> setup_timer;
};

struct HoldFixReport {
    int rounds = 0;
    int inserted = 0;            // delay cells left in the netlist
    int reverted = 0;            // taken out again because they broke setup
    int violations_before = 0, violations_after = 0;
    double wns_before = 0, wns_after = 0;   // worst hold slack, ps
    int setup_violations_before = 0, setup_violations_after = 0;
};

HoldFixReport fixHoldViolations(CellNetlist& netlist, const Library& lib, const Sdc& sdc, const TimerOptions& timer_options,
                                const HoldFixOptions& options = {});
