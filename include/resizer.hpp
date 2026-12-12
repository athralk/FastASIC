#pragma once
#include "cell_netlist.hpp"
#include "liberty.hpp"
#include <set>
#include <string>

// Lean-backed O(1) constructive resizer (replaces LibreLane's iterative OpenROAD.RepairDesign
// and OpenROAD.ResizerTiming passes). Every transformation is backed by a kernel-checked theorem
// in formal/FastRules/TimingRules.lean (exported to include/generated_timing_rules.hpp):
//   - Rule L3: cap/slew envelope + fanout repair (repairDesignByRules)
//   - Rule L1: two-stage RC/NLDM gate upsizing across Liberty drive families (sizeUpByRules)
//   - Rule L2: symmetric input pin-swapping (swapSymmetricPinsByRules)
//   - Rule L4: critical/off-path load splitting (splitCriticalLoadsByRules)
struct ResizeOptions {
    int max_fanout = 0;                   // 0 = auto from Library::default_max_fanout (8 on IHP, else 16)
    int timing_passes = 6;                // fast forward/backward sweeps (~1-2 ms each)
    double output_load_ff = 6.0;          // primary output external load (fF)
    double default_input_slew_ps = 60.0;  // primary input slew estimate (ps)
    double wire_cap_per_fanout_ff = 1.5;  // pre-placement wire capacitance estimate per fanout (fF)
    std::vector<double> net_wire_cap_ff;  // optional per-net post-placement wire C (fF) from HPWL
    bool in_place_only = false;           // if true, only pin-swap & same-cell-count transforms (no new buffers/clones)
    bool do_repair_design = true;         // Rule L3: max_cap / max_slew / max_fanout
    bool do_size_up = true;               // Rule L1: drive-strength upsizing
    bool do_swap_pins = true;             // Rule L2: symmetric input pin swapping
    bool do_split_loads = true;           // Rule L4 + L7: split off-path / clone / buffer weak 1x drivers
    std::set<std::string> skip_ports = {"clk", "clock", "CLK"};
};

struct ResizeReport {
    int design_upsized = 0;
    int design_buffers = 0;
    int timing_upsized = 0;
    int pins_swapped = 0;
    int loads_split = 0;
    int gates_cloned = 0;
    int weak_buffered = 0;
    double worst_arrival_before_ps = 0;
    double worst_arrival_after_ps = 0;
    double ms = 0;
};

ResizeReport resizeByRules(CellNetlist& nl, const Library& lib, const ResizeOptions& opts = {});
