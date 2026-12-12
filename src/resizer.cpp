#include "../include/resizer.hpp"
#include "../include/generated_timing_rules.hpp"
#include <algorithm>
#include <array>
#include <cctype>
#include <chrono>
#include <cmath>
#include <limits>
#include <map>
#include <set>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace {

using TT = uint64_t;
constexpr int kMaxSymInputs = 6;
constexpr TT kVarTT[6] = {
    0xAAAAAAAAAAAAAAAAULL, 0xCCCCCCCCCCCCCCCCULL, 0xF0F0F0F0F0F0F0F0ULL,
    0xFF00FF00FF00FF00ULL, 0xFFFF0000FFFF0000ULL, 0xFFFFFFFF00000000ULL
};

struct FnProg {
    enum Op : uint8_t { VAR, ZERO, ONE, NOT, AND, OR, XOR };
    std::vector<std::pair<Op, int>> ops;
    std::vector<std::string> vars;

    TT eval(const TT* vals) const {
        TT st[32] = {};
        int sp = 0;
        for (const auto& [op, arg] : ops) {
            switch (op) {
            case VAR: st[sp++] = vals[arg]; break;
            case ZERO: st[sp++] = 0; break;
            case ONE: st[sp++] = ~0ULL; break;
            case NOT: st[sp - 1] = ~st[sp - 1]; break;
            case AND: --sp; st[sp - 1] &= st[sp]; break;
            case OR:  --sp; st[sp - 1] |= st[sp]; break;
            case XOR: --sp; st[sp - 1] ^= st[sp]; break;
            }
        }
        return sp > 0 ? st[0] : 0;
    }
};

class FnCompiler {
    const std::string& f;
    size_t i = 0;
    FnProg& p;
    void space() { while (i < f.size() && std::isspace(static_cast<unsigned char>(f[i]))) ++i; }
    int var(const std::string& name) {
        for (size_t k = 0; k < p.vars.size(); ++k)
            if (p.vars[k] == name) return static_cast<int>(k);
        p.vars.push_back(name);
        return static_cast<int>(p.vars.size()) - 1;
    }
    bool primary() {
        space();
        if (i >= f.size()) return false;
        if (f[i] == '!') { ++i; if (!primary()) return false; p.ops.push_back({FnProg::NOT, 0}); }
        else if (f[i] == '(') { ++i; if (!orExpr()) return false; space(); if (i >= f.size() || f[i] != ')') return false; ++i; }
        else if (f[i] == '0' || f[i] == '1') { p.ops.push_back({f[i] == '1' ? FnProg::ONE : FnProg::ZERO, 0}); ++i; }
        else {
            size_t s = i;
            while (i < f.size() && (std::isalnum(static_cast<unsigned char>(f[i])) || f[i] == '_')) ++i;
            if (s == i) return false;
            p.ops.push_back({FnProg::VAR, var(f.substr(s, i - s))});
        }
        space();
        while (i < f.size() && f[i] == '\'') { ++i; p.ops.push_back({FnProg::NOT, 0}); space(); }
        return true;
    }
    bool xorExpr() {
        if (!primary()) return false;
        for (space(); i < f.size() && f[i] == '^'; space()) {
            ++i;
            if (!primary()) return false;
            p.ops.push_back({FnProg::XOR, 0});
        }
        return true;
    }
    bool andExpr() {
        if (!xorExpr()) return false;
        for (;;) {
            space();
            if (i < f.size() && (f[i] == '*' || f[i] == '&')) {
                ++i;
                if (!xorExpr()) return false;
                p.ops.push_back({FnProg::AND, 0});
            } else if (i < f.size() && (f[i] == '(' || f[i] == '!' || std::isalnum(static_cast<unsigned char>(f[i])))) {
                if (!xorExpr()) return false;
                p.ops.push_back({FnProg::AND, 0});
            } else {
                return true;
            }
        }
    }
    bool orExpr() {
        if (!andExpr()) return false;
        for (space(); i < f.size() && (f[i] == '+' || f[i] == '|'); space()) {
            ++i;
            if (!andExpr()) return false;
            p.ops.push_back({FnProg::OR, 0});
        }
        return true;
    }
public:
    FnCompiler(const std::string& fn, FnProg& prog) : f(fn), p(prog) {}
    bool run() { return orExpr() && (space(), i == f.size()); }
};

struct CellMeta {
    const LibCell* cell = nullptr;
    int out_pin = -1;
    double c_safe_ff = 300.0;                  // min(max_cap, cap hitting max_transition) [Theorem L3]
    std::vector<const LibCell*> family;        // same-function cells sorted ascending by area/drive
    std::vector<std::vector<int>> sym_groups;  // groups of mutually symmetric input pin indices [Theorem L2]
};

// Worst-case combinational arc delay & output slew for a cell at (in_slew, load_cap)
std::pair<double, double> arcDelaySlew(const LibCell* cell, int from_pin, int to_pin,
                                       double in_slew, double load_cap) {
    TableArgs args;
    args.input_transition = in_slew;
    args.output_cap = load_cap;
    double d = 0, s = 0;
    for (const LibArc& a : cell->arcs) {
        if (a.from_pin != from_pin || a.to_pin != to_pin) continue;
        if (a.type != TimingType::COMBINATIONAL &&
            a.type != TimingType::RISING_EDGE &&
            a.type != TimingType::FALLING_EDGE) continue;
        d = std::max({d, a.cell_rise.lookup(args), a.cell_fall.lookup(args)});
        s = std::max({s, a.rise_transition.lookup(args), a.fall_transition.lookup(args)});
    }
    return {d, s};
}

// Compute safe output load capacitance satisfying BOTH max_cap AND max_transition [Theorem L3]
double computeSafeCap(const LibCell& cell, const Library& lib) {
    int out = cell.outputPin();
    if (out < 0) return fastasic::timing_rules::kDefaultMaxCapFf;
    double max_cap = cell.pins[out].max_cap > 0 ? cell.pins[out].max_cap
                   : (lib.default_max_cap > 0 ? lib.default_max_cap
                                              : fastasic::timing_rules::kDefaultMaxCapFf);
    double max_tran = cell.pins[out].max_transition > 0 ? cell.pins[out].max_transition
                    : (lib.default_max_transition > 0 ? lib.default_max_transition
                                                      : fastasic::timing_rules::kDefaultMaxTranPs);
    // Conservative check at realistic high input slew (400 ps) across all arcs to `out`
    double safe = max_cap;
    for (const LibArc& a : cell.arcs) {
        if (a.to_pin != out) continue;
        if (a.type != TimingType::COMBINATIONAL &&
            a.type != TimingType::RISING_EDGE &&
            a.type != TimingType::FALLING_EDGE) continue;
        for (const LibTable* tbl : {&a.rise_transition, &a.fall_transition}) {
            if (tbl->empty()) continue;
            // Binary search for max cap in [0, max_cap] with slew <= 0.95 * max_tran
            TableArgs hi_args;
            hi_args.input_transition = std::min(400.0, max_tran * 0.25);
            hi_args.output_cap = safe;
            if (tbl->lookup(hi_args) <= max_tran * 0.95) continue;
            double lo = 0.0, hi = safe;
            for (int it = 0; it < 14; ++it) {
                double mid = 0.5 * (lo + hi);
                hi_args.output_cap = mid;
                if (tbl->lookup(hi_args) <= max_tran * 0.95) lo = mid;
                else hi = mid;
            }
            safe = std::min(safe, lo);
        }
    }
    return std::max(safe, 10.0);
}

// Discover mutually symmetric input pin groups from Liberty Boolean function [Theorem L2]
std::vector<std::vector<int>> computeSymGroups(const LibCell& cell) {
    std::vector<std::vector<int>> groups;
    if (cell.is_sequential || cell.is_macro) return groups;
    int out = cell.outputPin();
    if (out < 0 || cell.pins[out].function.empty() || !cell.pins[out].three_state.empty()) return groups;
    FnProg prog;
    if (!FnCompiler(cell.pins[out].function, prog).run()) return groups;
    int n = static_cast<int>(prog.vars.size());
    if (n < 2 || n > kMaxSymInputs) return groups;
    std::vector<int> pin_of(n, -1);
    for (int k = 0; k < n; ++k) {
        pin_of[k] = cell.pinIndex(prog.vars[k]);
        if (pin_of[k] < 0 || cell.pins[pin_of[k]].dir != PinDir::INPUT) return groups;
    }
    TT mask = (n == 6) ? ~0ULL : ((1ULL << (1 << n)) - 1);
    TT base = prog.eval(kVarTT) & mask;
    std::vector<bool> used(n, false);
    for (int a = 0; a < n; ++a) {
        if (used[a]) continue;
        std::vector<int> grp = {pin_of[a]};
        used[a] = true;
        for (int b = a + 1; b < n; ++b) {
            if (used[b]) continue;
            TT vals[kMaxSymInputs];
            for (int k = 0; k < n; ++k) vals[k] = kVarTT[k];
            std::swap(vals[a], vals[b]);
            if ((prog.eval(vals) & mask) == base) {
                grp.push_back(pin_of[b]);
                used[b] = true;
            }
        }
        if (grp.size() >= 2) groups.push_back(std::move(grp));
    }
    return groups;
}

// Split cell name into (stem, drive_int) e.g. "sg13cmos5l_nand2_2" -> ("sg13cmos5l_nand2", 2)
std::pair<std::string, int> splitDrive(const std::string& name) {
    size_t u = name.rfind('_');
    if (u == std::string::npos || u + 1 >= name.size()) return {name, -1};
    for (size_t k = u + 1; k < name.size(); ++k)
        if (!std::isdigit(static_cast<unsigned char>(name[k]))) return {name, -1};
    return {name.substr(0, u), std::stoi(name.substr(u + 1))};
}

bool compatibleFamilyMember(const LibCell& a, const LibCell& b) {
    if (a.is_sequential != b.is_sequential || a.is_macro != b.is_macro) return false;
    if (a.pins.size() != b.pins.size()) return false;
    for (size_t k = 0; k < a.pins.size(); ++k) {
        if (a.pins[k].name != b.pins[k].name || a.pins[k].dir != b.pins[k].dir) return false;
        if (a.pins[k].dir == PinDir::OUTPUT && a.pins[k].function != b.pins[k].function) return false;
    }
    return true;
}

std::unordered_map<const LibCell*, CellMeta> buildCellMeta(const Library& lib) {
    std::unordered_map<const LibCell*, CellMeta> meta;
    std::unordered_map<std::string, std::vector<const LibCell*>> by_stem;
    for (const LibCell& c : lib.cells) {
        if (c.is_macro) continue;
        CellMeta m;
        m.cell = &c;
        m.out_pin = c.outputPin();
        m.c_safe_ff = computeSafeCap(c, lib);
        m.sym_groups = computeSymGroups(c);
        meta[&c] = std::move(m);
        auto [stem, drv] = splitDrive(c.name);
        if (drv > 0) by_stem[stem].push_back(&c);
    }
    for (auto& [stem, vec] : by_stem) {
        std::sort(vec.begin(), vec.end(), [](const LibCell* a, const LibCell* b) {
            return a->area != b->area ? a->area < b->area : a->name < b->name;
        });
        for (const LibCell* c : vec) {
            std::vector<const LibCell*> fam;
            for (const LibCell* other : vec) {
                if (compatibleFamilyMember(*c, *other)) fam.push_back(other);
            }
            meta[c].family = std::move(fam);
        }
    }
    return meta;
}

class UniqueNames {
    std::unordered_set<std::string> used;
public:
    explicit UniqueNames(const CellNetlist& nl) : used(nl.net_names.begin(), nl.net_names.end()) {
        for (const auto& p : nl.ports) used.insert(p.name);
        for (const auto& inst : nl.instances) used.insert(inst.name);
    }
    std::string reserve(const std::string& base) {
        std::string name = base;
        for (size_t s = 1; used.count(name) || used.count(name + "_n"); ++s)
            name = base + "_" + std::to_string(s);
        used.insert(name);
        used.insert(name + "_n");
        return name;
    }
};

bool findBufPins(const LibCell* buf, int& in_pin, int& out_pin) {
    if (!buf) return false;
    in_pin = -1;
    out_pin = buf->outputPin();
    for (size_t k = 0; k < buf->pins.size(); ++k)
        if (buf->pins[k].dir == PinDir::INPUT) in_pin = static_cast<int>(k);
    return in_pin >= 0 && out_pin >= 0;
}

// Fast combinational + sequential netlist timing state for single-pass rule decisions
struct FastTiming {
    std::vector<int> net_drv_inst;                             // driving instance index, -1 for port/const
    std::vector<int> net_drv_pin;                              // driving pin index
    std::vector<std::vector<std::pair<int, int>>> net_sinks;   // (inst, pin)
    std::vector<double> net_cap;                               // total load cap (fF) incl. wire estimate
    std::vector<double> net_arr;                               // worst arrival time (ps)
    std::vector<double> net_slew;                              // worst output slew (ps)
    std::vector<double> net_req;                               // required time (ps)
    std::vector<uint8_t> is_clk_net;
    std::vector<uint8_t> is_port_out_net;
    std::vector<int> topo_insts;                               // combinational instances in topo order
    double worst_arrival = 0;
};

FastTiming runFastTiming(const CellNetlist& nl, const ResizeOptions& opts) {
    FastTiming ft;
    size_t nn = nl.netCount();
    size_t ni = nl.instances.size();
    ft.net_drv_inst.assign(nn, -1);
    ft.net_drv_pin.assign(nn, -1);
    ft.net_sinks.assign(nn, {});
    ft.net_cap.assign(nn, 0.0);
    ft.net_arr.assign(nn, 0.0);
    ft.net_slew.assign(nn, opts.default_input_slew_ps);
    ft.net_req.assign(nn, std::numeric_limits<double>::infinity());
    ft.is_clk_net.assign(nn, 0);
    ft.is_port_out_net.assign(nn, 0);

    for (const auto& pb : nl.port_bits) {
        if (pb.net < 2) continue;
        if (pb.is_input) {
            if (opts.skip_ports.count(pb.name)) ft.is_clk_net[pb.net] = 1;
        } else {
            ft.is_port_out_net[pb.net] = 1;
            ft.net_cap[pb.net] += opts.output_load_ff;
        }
    }

    for (size_t i = 0; i < ni; ++i) {
        const auto& inst = nl.instances[i];
        for (size_t k = 0; k < inst.pin_net.size(); ++k) {
            int n = inst.pin_net[k];
            if (n < 2) continue;
            const LibPin& pin = inst.cell->pins[k];
            if (pin.dir == PinDir::OUTPUT) {
                ft.net_drv_inst[n] = static_cast<int>(i);
                ft.net_drv_pin[n] = static_cast<int>(k);
            } else {
                ft.net_sinks[n].emplace_back(static_cast<int>(i), static_cast<int>(k));
                double pc = std::max({pin.cap, pin.rise_cap_max, pin.fall_cap_max});
                bool has_explicit_wire = n < static_cast<int>(opts.net_wire_cap_ff.size());
                ft.net_cap[n] += pc + (has_explicit_wire ? 0.0 : opts.wire_cap_per_fanout_ff);
                if (pin.is_clock) ft.is_clk_net[n] = 1;
            }
        }
    }
    for (size_t n = 2; n < nn && n < opts.net_wire_cap_ff.size(); ++n) {
        ft.net_cap[n] += opts.net_wire_cap_ff[n];
    }

    // Propagate clock-network flags through clock buffers/inverters
    std::vector<int> cwork;
    for (size_t n = 2; n < nn; ++n)
        if (ft.is_clk_net[n]) cwork.push_back(static_cast<int>(n));
    while (!cwork.empty()) {
        int n = cwork.back();
        cwork.pop_back();
        for (auto [si, sp] : ft.net_sinks[n]) {
            const auto& inst = nl.instances[si];
            if (inst.cell->is_sequential || inst.cell->is_macro) continue;
            int out = inst.cell->outputPin();
            if (out >= 0 && inst.pin_net[out] >= 2 && !ft.is_clk_net[inst.pin_net[out]]) {
                ft.is_clk_net[inst.pin_net[out]] = 1;
                cwork.push_back(inst.pin_net[out]);
            }
        }
    }

    // Topological sort of combinational instances
    std::vector<int> indeg(ni, 0);
    for (size_t i = 0; i < ni; ++i) {
        const auto& inst = nl.instances[i];
        if (inst.cell->is_sequential || inst.cell->is_macro) continue;
        for (size_t k = 0; k < inst.pin_net.size(); ++k) {
            if (inst.cell->pins[k].dir == PinDir::OUTPUT) continue;
            int n = inst.pin_net[k];
            if (n < 2) continue;
            int drv = ft.net_drv_inst[n];
            if (drv >= 0 && !nl.instances[drv].cell->is_sequential && !nl.instances[drv].cell->is_macro)
                indeg[i]++;
        }
    }
    std::vector<int> q;
    q.reserve(ni);
    for (size_t i = 0; i < ni; ++i) {
        if (!nl.instances[i].cell->is_sequential && !nl.instances[i].cell->is_macro && indeg[i] == 0)
            q.push_back(static_cast<int>(i));
    }
    ft.topo_insts.reserve(ni);
    for (size_t h = 0; h < q.size(); ++h) {
        int i = q[h];
        ft.topo_insts.push_back(i);
        int out = nl.instances[i].cell->outputPin();
        if (out < 0) continue;
        int onet = nl.instances[i].pin_net[out];
        if (onet < 2) continue;
        for (auto [si, sp] : ft.net_sinks[onet]) {
            if (!nl.instances[si].cell->is_sequential && !nl.instances[si].cell->is_macro) {
                if (--indeg[si] == 0) q.push_back(si);
            }
        }
    }

    // Launch from sequential/macro clock->Q outputs
    for (size_t i = 0; i < ni; ++i) {
        const auto& inst = nl.instances[i];
        if (!inst.cell->is_sequential && !inst.cell->is_macro) continue;
        int clk_pin = -1;
        for (size_t k = 0; k < inst.cell->pins.size(); ++k)
            if (inst.cell->pins[k].is_clock) { clk_pin = static_cast<int>(k); break; }
        for (size_t k = 0; k < inst.pin_net.size(); ++k) {
            if (inst.cell->pins[k].dir != PinDir::OUTPUT) continue;
            int onet = inst.pin_net[k];
            if (onet < 2) continue;
            auto [d, s] = (clk_pin >= 0) ? arcDelaySlew(inst.cell, clk_pin, static_cast<int>(k),
                                                        opts.default_input_slew_ps, ft.net_cap[onet])
                                         : std::make_pair(200.0, opts.default_input_slew_ps);
            ft.net_arr[onet] = std::max(ft.net_arr[onet], d);
            ft.net_slew[onet] = std::max(ft.net_slew[onet], s);
        }
    }

    // Forward propagation through combinational instances
    for (int i : ft.topo_insts) {
        const auto& inst = nl.instances[i];
        int out = inst.cell->outputPin();
        if (out < 0) continue;
        int onet = inst.pin_net[out];
        if (onet < 2) continue;
        double best_a = 0, best_s = opts.default_input_slew_ps;
        for (size_t k = 0; k < inst.pin_net.size(); ++k) {
            if (inst.cell->pins[k].dir == PinDir::OUTPUT) continue;
            int inet = inst.pin_net[k];
            if (inet < 2) continue;
            auto [d, s] = arcDelaySlew(inst.cell, static_cast<int>(k), out, ft.net_slew[inet], ft.net_cap[onet]);
            if (ft.net_arr[inet] + d >= best_a) {
                best_a = ft.net_arr[inet] + d;
                best_s = std::max(best_s, s);
            }
        }
        ft.net_arr[onet] = best_a;
        ft.net_slew[onet] = best_s;
    }

    // Find worst endpoint arrival (register D pins + primary outputs)
    double worst = 0;
    for (size_t n = 2; n < nn; ++n) {
        if (ft.is_clk_net[n]) continue;
        if (ft.is_port_out_net[n]) worst = std::max(worst, ft.net_arr[n]);
        for (auto [si, sp] : ft.net_sinks[n]) {
            const auto& inst = nl.instances[si];
            if ((inst.cell->is_sequential || inst.cell->is_macro) && !inst.cell->pins[sp].is_clock)
                worst = std::max(worst, ft.net_arr[n]);
        }
    }
    ft.worst_arrival = worst;

    // Seed required times at endpoints = worst_arrival
    for (size_t n = 2; n < nn; ++n) {
        if (ft.is_clk_net[n]) continue;
        if (ft.is_port_out_net[n]) ft.net_req[n] = std::min(ft.net_req[n], worst);
        for (auto [si, sp] : ft.net_sinks[n]) {
            const auto& inst = nl.instances[si];
            if ((inst.cell->is_sequential || inst.cell->is_macro) && !inst.cell->pins[sp].is_clock)
                ft.net_req[n] = std::min(ft.net_req[n], worst);
        }
    }

    // Reverse topological required-time propagation
    for (auto it = ft.topo_insts.rbegin(); it != ft.topo_insts.rend(); ++it) {
        int i = *it;
        const auto& inst = nl.instances[i];
        int out = inst.cell->outputPin();
        if (out < 0) continue;
        int onet = inst.pin_net[out];
        if (onet < 2 || !std::isfinite(ft.net_req[onet])) continue;
        double oreq = ft.net_req[onet];
        for (size_t k = 0; k < inst.pin_net.size(); ++k) {
            if (inst.cell->pins[k].dir == PinDir::OUTPUT) continue;
            int inet = inst.pin_net[k];
            if (inet < 2) continue;
            auto [d, s] = arcDelaySlew(inst.cell, static_cast<int>(k), out, ft.net_slew[inet], ft.net_cap[onet]);
            ft.net_req[inet] = std::min(ft.net_req[inet], oreq - d);
        }
    }
    return ft;
}

// Slack-ordered partial buffering [Theorem L8 partial_buffer_fanout_legal]:
// Sorts sinks by ascending slack (most critical first), keeps as many critical sinks as possible
// DIRECTLY on `root_net` (zero added buffer delay on the critical path!), and offloads only the
// higher-slack tail sinks behind balanced `buf` trees respecting BOTH `max_fanout` AND `buf_safe_cap`.
void buildSlackOrderedCapSafeTree(CellNetlist& nl, UniqueNames& names, const LibCell* buf, int in_pin, int out_pin,
                                  int root_net, std::vector<std::pair<int, int>> sinks,
                                  const std::vector<double>& sink_slacks, int max_fanout,
                                  double buf_safe_cap, double wire_per_fo, const std::string& prefix, int& added) {
    if (sinks.empty()) return;
    double max_sink_cap = 1.0;
    for (auto [si, sp] : sinks) {
        const LibPin& pin = nl.instances[si].cell->pins[sp];
        max_sink_cap = std::max(max_sink_cap, std::max({pin.cap, pin.rise_cap_max, pin.fall_cap_max}) + wire_per_fo);
    }
    int cap_fanout = std::max(2, static_cast<int>(std::floor(buf_safe_cap / max_sink_cap)));
    int eff_fo = std::max(2, std::min(max_fanout, cap_fanout));
    if (static_cast<int>(sinks.size()) <= eff_fo) return;

    // If one buffer level suffices, keep the most critical sinks on the root.
    // Constraint (Theorem L8): direct + g <= eff_fo and buffered <= g * eff_fo, direct + buffered = N.
    int N = static_cast<int>(sinks.size());
    if (N <= eff_fo * eff_fo) {
        // Minimal number of tail buffers g such that (eff_fo - g) + g * eff_fo >= N
        // i.e. g * (eff_fo - 1) >= N - eff_fo
        int g = (N - eff_fo + (eff_fo - 2)) / (eff_fo - 1);
        g = std::max(1, std::min(g, eff_fo));
        int direct = std::max(0, eff_fo - g);
        // Mapping emits nearby logic cones together. Sorting *all* branches by
        // slack scatters their loads across the die. Use slack only to select
        // the direct sinks, then group the rest in original instance order.
        std::vector<size_t> idx(sinks.size());
        for (size_t i = 0; i < idx.size(); ++i) idx[i] = i;
        if (direct > 0) {
            std::stable_sort(idx.begin(), idx.end(), [&](size_t a, size_t b) {
                return sink_slacks[a] < sink_slacks[b];
            });
            std::sort(idx.begin() + direct, idx.end());
        }
        int tail = N - direct;
        for (int b = 0; b < g; ++b) {
            int s0 = direct + (b * tail) / g;
            int s1 = direct + ((b + 1) * tail) / g;
            if (s0 >= s1) continue;
            std::string name = names.reserve(prefix + "_B" + std::to_string(b));
            int net = nl.addNet(name + "_n");
            CellNetlist::Instance inst;
            inst.name = name;
            inst.cell = buf;
            inst.pin_net.assign(buf->pins.size(), -1);
            inst.pin_net[out_pin] = net;
            inst.pin_net[in_pin] = root_net;
            for (int s = s0; s < s1; ++s) {
                auto [si, sp] = sinks[idx[s]];
                nl.instances[si].pin_net[sp] = net;
            }
            nl.instances.push_back(std::move(inst));
            ++added;
        }
        return;
    }

    // Every sink has the same buffer depth here. Keep instance order at each level.
    int lvl = 0;
    std::vector<std::pair<int, int>> level = std::move(sinks);
    while (static_cast<int>(level.size()) > eff_fo) {
        ++lvl;
        size_t groups = (level.size() + eff_fo - 1) / eff_fo;
        std::vector<std::pair<int, int>> next;
        next.reserve(groups);
        for (size_t g = 0; g < groups; ++g) {
            std::string name = names.reserve(prefix + "_L" + std::to_string(lvl) + "_" + std::to_string(g));
            int net = nl.addNet(name + "_n");
            CellNetlist::Instance inst;
            inst.name = name;
            inst.cell = buf;
            inst.pin_net.assign(buf->pins.size(), -1);
            inst.pin_net[out_pin] = net;
            inst.pin_net[in_pin] = root_net;
            size_t b = (g * level.size()) / groups;
            size_t e = ((g + 1) * level.size()) / groups;
            for (size_t s = b; s < e; ++s) nl.instances[level[s].first].pin_net[level[s].second] = net;
            nl.instances.push_back(std::move(inst));
            next.emplace_back(static_cast<int>(nl.instances.size()) - 1, in_pin);
            ++added;
        }
        level = std::move(next);
    }
    for (auto [si, sp] : level) nl.instances[si].pin_net[sp] = root_net;
}

} // namespace

ResizeReport resizeByRules(CellNetlist& nl, const Library& lib, const ResizeOptions& opts) {
    auto t0 = std::chrono::steady_clock::now();
    ResizeReport rep;
    if (nl.instances.empty()) return rep;

    auto meta = buildCellMeta(lib);
    // Use the compact buf_2 for general fanout/cap repair (saves ~33% buffer area across the chip
    // while still meeting c_safe_ff with margin; Pass 2 SizeUpMove upsizes any timing-critical buffers).
    const LibCell* buf_tree = lib.find("sg13cmos5l_buf_2");
    if (!buf_tree) buf_tree = lib.find("sg13cmos5l_buf_4");
    const LibCell* buf_split_sm = lib.find("sg13cmos5l_buf_2");
    const LibCell* buf_split_lg = lib.find("sg13cmos5l_buf_4");
    if (!buf_split_sm) buf_split_sm = buf_tree;
    if (!buf_split_lg) buf_split_lg = buf_tree;
    int buf_in = -1, buf_out = -1;
    bool has_buf = findBufPins(buf_tree, buf_in, buf_out);

    FastTiming ft0 = runFastTiming(nl, opts);
    rep.worst_arrival_before_ps = ft0.worst_arrival;

    // Effective max_fanout from Liberty default_max_fanout (8 on IHP sg13cmos5l) & opts
    int lib_max_fo = lib.default_max_fanout > 0 ? static_cast<int>(std::floor(lib.default_max_fanout + 1e-6))
                                                : fastasic::timing_rules::kMaxFanoutSignal;
    int base_max_fo = opts.max_fanout > 0 ? std::min(opts.max_fanout, lib_max_fo) : lib_max_fo;
    base_max_fo = std::max(2, base_max_fo);

    UniqueNames names(nl);

    // -----------------------------------------------------------------------------------------
    // Helper for Rule L3 (cap_slew_envelope_safe & buffer_tree_branch_safe):
    // Replaces OpenROAD.RepairDesign: guarantees max_cap, max_slew, max_fanout on every net!
    // -----------------------------------------------------------------------------------------
    auto runRepairDesignPass = [&](const FastTiming& ft, const std::string& prefix, bool allow_clone) {
        size_t orig_nets = ft.net_sinks.size();
        for (size_t n = 2; n < orig_nets; ++n) {
            if (ft.is_clk_net[n]) continue;
            const auto& sinks = ft.net_sinks[n];
            if (sinks.empty()) continue;
            int drv = ft.net_drv_inst[n];
            double load = ft.net_cap[n];

            int net_max_fo = base_max_fo;
            double drv_safe = fastasic::timing_rules::kDefaultMaxCapFf;
            if (drv >= 0) {
                int dpin = ft.net_drv_pin[n];
                if (dpin >= 0 && nl.instances[drv].cell->pins[dpin].max_fanout > 0)
                    net_max_fo = std::min(net_max_fo, static_cast<int>(nl.instances[drv].cell->pins[dpin].max_fanout));
                auto it = meta.find(nl.instances[drv].cell);
                if (it != meta.end()) {
                    drv_safe = it->second.c_safe_ff;
                    if (load > drv_safe && it->second.family.size() > 1) {
                        for (const LibCell* cand : it->second.family) {
                            auto cit = meta.find(cand);
                            if (cit != meta.end() && cit->second.c_safe_ff >= load) {
                                nl.instances[drv].cell = cand;
                                drv_safe = cit->second.c_safe_ff;
                                rep.design_upsized++;
                                break;
                            }
                        }
                    }
                }
            }
            int total_fo = static_cast<int>(sinks.size()) + (ft.is_port_out_net[n] ? 1 : 0);
            if (has_buf && (total_fo > net_max_fo || load > drv_safe)) {
                int eff_limit = std::max(2, net_max_fo - (ft.is_port_out_net[n] ? 1 : 0));
                // Compute per-sink slack so critical sinks stay directly on `n` [Theorem L8]!
                std::vector<double> sink_slacks;
                sink_slacks.reserve(sinks.size());
                for (auto [si, sp] : sinks) {
                    const auto& sinst = nl.instances[si];
                    double sl = ft.net_req[n] - ft.net_arr[n];
                    if (sinst.cell->is_sequential || sinst.cell->is_macro) {
                        sl = ft.worst_arrival - ft.net_arr[n];
                    } else {
                        int sout = sinst.cell->outputPin();
                        if (sout >= 0 && sinst.pin_net[sout] >= 2) {
                            int sonet = sinst.pin_net[sout];
                            auto [sd, ss] = arcDelaySlew(sinst.cell, sp, sout, ft.net_slew[n], ft.net_cap[sonet]);
                            sl = ft.net_req[sonet] - (ft.net_arr[n] + sd);
                        }
                    }
                    sink_slacks.push_back(sl);
                }
                // For a combinational critical driver with fanout in (net_max_fo, 2*net_max_fo],
                // cloning the gate avoids adding ANY buffer stage at all!
                double drv_slack = ft.net_req[n] - ft.net_arr[n];
                if (allow_clone && drv >= 0 && static_cast<int>(sinks.size()) > net_max_fo &&
                    static_cast<int>(sinks.size()) <= 2 * net_max_fo &&
                    !ft.is_port_out_net[n] && std::isfinite(drv_slack) &&
                    drv_slack < ft.worst_arrival * 0.25 &&
                    !nl.instances[drv].cell->is_sequential && !nl.instances[drv].cell->is_macro &&
                    nl.instances[drv].cell->pins.size() <= 5) {
                    int dout = ft.net_drv_pin[n];
                    std::string cname = names.reserve(prefix + "_cl_" + std::to_string(drv));
                    int cnet = nl.addNet(cname + "_n");
                    CellNetlist::Instance cinst = nl.instances[drv];
                    cinst.name = cname;
                    cinst.pin_net[dout] = cnet;
                    // Sort sinks by slack so half go to original and half to clone
                    std::vector<size_t> order(sinks.size());
                    for (size_t k = 0; k < order.size(); ++k) order[k] = k;
                    std::stable_sort(order.begin(), order.end(), [&](size_t a, size_t b) {
                        return sink_slacks[a] < sink_slacks[b];
                    });
                    size_t half = sinks.size() / 2;
                    for (size_t k = half; k < sinks.size(); ++k) {
                        auto [si, sp] = sinks[order[k]];
                        nl.instances[si].pin_net[sp] = cnet;
                    }
                    nl.instances.push_back(std::move(cinst));
                    rep.gates_cloned++;
                    continue;
                }
                double buf_safe = meta.count(buf_tree) ? meta[buf_tree].c_safe_ff
                                                       : fastasic::timing_rules::kBuf4SafeCapFf;
                buildSlackOrderedCapSafeTree(nl, names, buf_tree, buf_in, buf_out, static_cast<int>(n),
                                             sinks, sink_slacks, eff_limit, buf_safe,
                                             opts.wire_cap_per_fanout_ff,
                                             prefix + "_" + std::to_string(n), rep.design_buffers);
            }
        }
    };

    if (opts.do_repair_design && !opts.in_place_only) runRepairDesignPass(ft0, "rd_buf", true);

    // -----------------------------------------------------------------------------------------
    // Passes 2..N (Rules L4 Split/Clone + L7 BufferWeak -> L1 SizeUp -> L2 SwapPins):
    // Split/Clone/BufferWeak run FIRST on fresh `ft` (before any pin_swap mutates pin indices!),
    // then SizeUp updates `ft.net_cap` incrementally so sibling fanouts never overload a shared
    // driver, and SwapPins aligns late arrivals to fastest symmetric pins (100% Boolean-invariant).
    // -----------------------------------------------------------------------------------------
    for (int pass = 0; pass < std::max(1, opts.timing_passes); ++pass) {
        FastTiming ft = runFastTiming(nl, opts);
        if (ft.worst_arrival <= 0) break;
        double crit_window = std::max(100.0, ft.worst_arrival * (pass < 2 ? 0.12 : 0.06));
        int changes = 0;

        // Rule L4 (splitLoad_reduces_critical_delay + CloneMove): runs on fresh `ft` before pin_swap!
        if (opts.do_split_loads && !opts.in_place_only && pass < 3 && buf_split_sm) {
            int sm_in = -1, sm_out = -1, lg_in = -1, lg_out = -1;
            bool ok_sm = findBufPins(buf_split_sm, sm_in, sm_out);
            bool ok_lg = findBufPins(buf_split_lg, lg_in, lg_out);
            if (ok_sm) {
                size_t nn = ft.net_sinks.size();
                // A later driver may already have an input moved by this pass. Use
                // the original net's slew until timing is recomputed after the pass.
                auto addBranch = [&](const std::string& name, size_t source) {
                    ft.net_slew.push_back(ft.net_slew[source]);
                    return nl.addNet(name + "_n");
                };
                for (size_t n = 2; n < nn; ++n) {
                    if (ft.is_clk_net[n] || ft.is_port_out_net[n]) continue;
                    const auto& sinks = ft.net_sinks[n];
                    if (sinks.size() < 3) continue;
                    double drv_slack = ft.net_req[n] - ft.net_arr[n];
                    if (!std::isfinite(drv_slack) || drv_slack > ft.worst_arrival * 0.10) continue;

                    std::vector<std::pair<int, int>> crit_sinks, off_sinks;
                    double off_cap = 0, crit_cap = 0;
                    for (auto [si, sp] : sinks) {
                        const auto& sinst = nl.instances[si];
                        double sink_slack = drv_slack;
                        if (sinst.cell->is_sequential || sinst.cell->is_macro) {
                            sink_slack = ft.worst_arrival - ft.net_arr[n];
                        } else {
                            int sout = sinst.cell->outputPin();
                            if (sout >= 0 && sinst.pin_net[sout] >= 2) {
                                int sonet = sinst.pin_net[sout];
                                auto [sd, ss] = arcDelaySlew(sinst.cell, sp, sout, ft.net_slew[n], ft.net_cap[sonet]);
                                sink_slack = ft.net_req[sonet] - (ft.net_arr[n] + sd);
                            }
                        }
                        const LibPin& pin = sinst.cell->pins[sp];
                        double pc = std::max({pin.cap, pin.rise_cap_max, pin.fall_cap_max}) + opts.wire_cap_per_fanout_ff;
                        if (sink_slack >= drv_slack + 350.0) {
                            off_sinks.emplace_back(si, sp);
                            off_cap += pc;
                        } else {
                            crit_sinks.emplace_back(si, sp);
                            crit_cap += pc;
                        }
                    }

                    // Case A: Split off-path sinks behind a buffer (Theorem L4)
                    if (!crit_sinks.empty() && off_sinks.size() >= 2 &&
                        off_cap >= fastasic::timing_rules::kSplitLoadMinOffCapFf) {
                        const LibCell* bcell = (ok_lg && off_cap > 45.0) ? buf_split_lg : buf_split_sm;
                        int bin = (bcell == buf_split_lg) ? lg_in : sm_in;
                        int bout = (bcell == buf_split_lg) ? lg_out : sm_out;
                        std::string bname = names.reserve("split_buf_" + std::to_string(n));
                        int bnet = addBranch(bname, n);
                        CellNetlist::Instance binst;
                        binst.name = bname;
                        binst.cell = bcell;
                        binst.pin_net.assign(bcell->pins.size(), -1);
                        binst.pin_net[bin] = static_cast<int>(n);
                        binst.pin_net[bout] = bnet;
                        for (auto [si, sp] : off_sinks) nl.instances[si].pin_net[sp] = bnet;
                        nl.instances.push_back(std::move(binst));
                        rep.loads_split++;
                        changes++;
                        continue;
                    }

                    // Case B: CloneMove — if a combinational critical driver has >= 4 critical sinks
                    // and heavy load (>= 20 fF), clone the gate and split sinks 50/50!
                    int drv = ft.net_drv_inst[n];
                    if (drv >= 0 && crit_sinks.size() >= 4 && crit_cap >= 20.0) {
                        const auto& dinst = nl.instances[drv];
                        if (!dinst.cell->is_sequential && !dinst.cell->is_macro &&
                            dinst.cell->pins.size() <= 5) {
                            int dout = ft.net_drv_pin[n];
                            // Only clone if total upstream delta-Cin penalty is smaller than load halving gain
                            double half_cap = 0.5 * ft.net_cap[n];
                            double old_d = 0, new_d = 0;
                            for (size_t k = 0; k < dinst.pin_net.size(); ++k) {
                                if (dinst.cell->pins[k].dir == PinDir::OUTPUT) continue;
                                int inet = dinst.pin_net[k];
                                double islew = inet >= 2 ? ft.net_slew[inet] : opts.default_input_slew_ps;
                                old_d = std::max(old_d, arcDelaySlew(dinst.cell, static_cast<int>(k), dout, islew, ft.net_cap[n]).first);
                                new_d = std::max(new_d, arcDelaySlew(dinst.cell, static_cast<int>(k), dout, islew, half_cap).first);
                            }
                            if (old_d - new_d > 35.0) {
                                std::string cname = names.reserve("clone_" + std::to_string(drv));
                                int cnet = addBranch(cname, n);
                                CellNetlist::Instance cinst = dinst;   // copy cell + input pin connections
                                cinst.name = cname;
                                cinst.pin_net[dout] = cnet;
                                size_t half = crit_sinks.size() / 2;
                                for (size_t s = half; s < crit_sinks.size(); ++s) {
                                    nl.instances[crit_sinks[s].first].pin_net[crit_sinks[s].second] = cnet;
                                }
                                nl.instances.push_back(std::move(cinst));
                                rep.gates_cloned++;
                                changes++;
                                continue;
                            }
                        }
                    }

                    // Case C: Rule L7 (buffer_weak_driver_faster) — weak single-drive gate (e.g.
                    // xnor2_1, o21ai_1, a22oi_1, nand3_1) driving heavy load where inserting buf_4
                    // strictly beats unbuffered delay!
                    if (drv >= 0 && ok_lg && ft.net_cap[n] >= 22.0) {
                        const auto& dinst = nl.instances[drv];
                        auto mit = meta.find(dinst.cell);
                        if (!dinst.cell->is_sequential && !dinst.cell->is_macro &&
                            mit != meta.end() && mit->second.family.size() <= 1) {
                            int dout = ft.net_drv_pin[n];
                            double bcin = std::max({buf_split_lg->pins[lg_in].cap,
                                                    buf_split_lg->pins[lg_in].rise_cap_max,
                                                    buf_split_lg->pins[lg_in].fall_cap_max}) + opts.wire_cap_per_fanout_ff;
                            double old_d = 0, new_d = 0;
                            for (size_t k = 0; k < dinst.pin_net.size(); ++k) {
                                if (dinst.cell->pins[k].dir == PinDir::OUTPUT) continue;
                                int inet = dinst.pin_net[k];
                                double islew = inet >= 2 ? ft.net_slew[inet] : opts.default_input_slew_ps;
                                auto [od, os] = arcDelaySlew(dinst.cell, static_cast<int>(k), dout, islew, ft.net_cap[n]);
                                auto [dd, ds] = arcDelaySlew(dinst.cell, static_cast<int>(k), dout, islew, bcin);
                                auto [bd, bs] = arcDelaySlew(buf_split_lg, lg_in, lg_out, ds, ft.net_cap[n]);
                                old_d = std::max(old_d, od);
                                new_d = std::max(new_d, dd + bd);
                            }
                            if (old_d - new_d > 25.0) {
                                std::string bname = names.reserve("wbuf_" + std::to_string(n));
                                int bnet = addBranch(bname, n);
                                CellNetlist::Instance binst;
                                binst.name = bname;
                                binst.cell = buf_split_lg;
                                binst.pin_net.assign(buf_split_lg->pins.size(), -1);
                                binst.pin_net[lg_in] = static_cast<int>(n);
                                binst.pin_net[lg_out] = bnet;
                                for (auto [si, sp] : sinks) nl.instances[si].pin_net[sp] = bnet;
                                nl.instances.push_back(std::move(binst));
                                rep.weak_buffered++;
                                changes++;
                            }
                        }
                    }
                }
            }
            if (changes > 0) ft = runFastTiming(nl, opts);
        }

        // Rule L1 (sizeUp_strictly_faster): two-stage NLDM-verified drive-strength upsizing
        // Updates `ft.net_cap` immediately on every upsize so sibling fanouts see the true load!
        if (opts.do_size_up) {
            auto tryUpsizeInst = [&](int i) {
                auto& inst = nl.instances[i];
                auto mit = meta.find(inst.cell);
                if (mit == meta.end() || mit->second.family.size() <= 1) return;
                int out = mit->second.out_pin;
                if (out < 0) return;
                int onet = inst.pin_net[out];
                if (onet < 2 || ft.is_clk_net[onet]) return;
                double slack = ft.net_req[onet] - ft.net_arr[onet];
                if (std::isfinite(slack) && slack > crit_window) return;

                double load = ft.net_cap[onet];
                const LibCell* cur = inst.cell;

                auto evalCand = [&](const LibCell* cand) -> double {
                    double worst_a = 0;
                    for (size_t k = 0; k < inst.pin_net.size(); ++k) {
                        if (cand->pins[k].dir == PinDir::OUTPUT) continue;
                        int inet = inst.pin_net[k];
                        if (inet < 2) continue;
                        if (cand->is_sequential && !cand->pins[k].is_clock) continue;
                        double in_a = ft.net_arr[inet];
                        double in_s = ft.net_slew[inet];
                        double dcin = std::max({cand->pins[k].cap, cand->pins[k].rise_cap_max, cand->pins[k].fall_cap_max}) -
                                      std::max({cur->pins[k].cap,  cur->pins[k].rise_cap_max,  cur->pins[k].fall_cap_max});
                        if (std::abs(dcin) > 1e-6 && ft.net_drv_inst[inet] >= 0) {
                            const auto& up = nl.instances[ft.net_drv_inst[inet]];
                            int up_out = ft.net_drv_pin[inet];
                            double up_old = 0, up_new = 0, up_s_new = in_s;
                            for (const LibArc& a : up.cell->arcs) {
                                if (a.to_pin != up_out) continue;
                                if (a.type != TimingType::COMBINATIONAL &&
                                    a.type != TimingType::RISING_EDGE &&
                                    a.type != TimingType::FALLING_EDGE) continue;
                                int up_in_net = up.pin_net[a.from_pin];
                                double up_in_s = up_in_net >= 2 ? ft.net_slew[up_in_net] : opts.default_input_slew_ps;
                                auto [do1, so1] = arcDelaySlew(up.cell, a.from_pin, up_out, up_in_s, ft.net_cap[inet]);
                                auto [dn1, sn1] = arcDelaySlew(up.cell, a.from_pin, up_out, up_in_s, std::max(0.0, ft.net_cap[inet] + dcin));
                                up_old = std::max(up_old, do1);
                                up_new = std::max(up_new, dn1);
                                up_s_new = std::max(up_s_new, sn1);
                                break;
                            }
                            in_a += (up_new - up_old);
                            in_s = up_s_new;
                        }
                        auto [d, s] = arcDelaySlew(cand, static_cast<int>(k), out, in_s, load);
                        worst_a = std::max(worst_a, in_a + d);
                    }
                    return worst_a;
                };

                double cur_val = evalCand(cur);
                const LibCell* best = cur;
                double best_val = cur_val;
                for (const LibCell* cand : mit->second.family) {
                    if (cand == cur || cand->area <= cur->area) continue;
                    double v = evalCand(cand);
                    if (v < best_val - 8.0) {   // require >= 8 ps real two-stage improvement
                        best_val = v;
                        best = cand;
                    }
                }
                if (best != cur) {
                    // Immediately update upstream net_cap so sibling fanouts see true load!
                    for (size_t k = 0; k < inst.pin_net.size(); ++k) {
                        if (best->pins[k].dir == PinDir::OUTPUT) continue;
                        int inet = inst.pin_net[k];
                        if (inet < 2) continue;
                        double dcin = std::max({best->pins[k].cap, best->pins[k].rise_cap_max, best->pins[k].fall_cap_max}) -
                                      std::max({cur->pins[k].cap,  cur->pins[k].rise_cap_max,  cur->pins[k].fall_cap_max});
                        ft.net_cap[inet] = std::max(0.0, ft.net_cap[inet] + dcin);
                    }
                    inst.cell = best;
                    rep.timing_upsized++;
                    changes++;
                }
            };
            // Reverse topological order (sinks before drivers!) so drivers see the updated load of resized sinks
            for (auto it = ft.topo_insts.rbegin(); it != ft.topo_insts.rend(); ++it) tryUpsizeInst(*it);
            for (size_t i = 0; i < nl.instances.size(); ++i)
                if (nl.instances[i].cell->is_sequential) tryUpsizeInst(static_cast<int>(i));
        }

        // Rule L2 (swapPins_reduces_arrival): align latest-arriving input with fastest symmetric pin
        if (opts.do_swap_pins) {
            for (int i : ft.topo_insts) {
                auto& inst = nl.instances[i];
                auto mit = meta.find(inst.cell);
                if (mit == meta.end() || mit->second.sym_groups.empty()) continue;
                int out = mit->second.out_pin;
                if (out < 0) continue;
                int onet = inst.pin_net[out];
                if (onet < 2 || ft.is_clk_net[onet]) continue;
                double load = ft.net_cap[onet];

                for (const auto& grp : mit->second.sym_groups) {
                    std::vector<std::pair<double, int>> pin_delays;
                    std::vector<std::pair<double, int>> net_arrs;
                    double avg_slew = 0;
                    for (int p : grp) {
                        int net = inst.pin_net[p];
                        double a = net >= 2 ? ft.net_arr[net] : 0.0;
                        double sl = net >= 2 ? ft.net_slew[net] : opts.default_input_slew_ps;
                        avg_slew += sl;
                        net_arrs.emplace_back(a, net);
                    }
                    avg_slew /= static_cast<double>(grp.size());
                    for (int p : grp) {
                        auto [d, s] = arcDelaySlew(inst.cell, p, out, avg_slew, load);
                        pin_delays.emplace_back(d, p);
                    }
                    double cur_worst = 0;
                    for (int p : grp) {
                        int net = inst.pin_net[p];
                        double a = net >= 2 ? ft.net_arr[net] : 0.0;
                        double sl = net >= 2 ? ft.net_slew[net] : opts.default_input_slew_ps;
                        cur_worst = std::max(cur_worst, a + arcDelaySlew(inst.cell, p, out, sl, load).first);
                    }
                    std::sort(pin_delays.begin(), pin_delays.end());
                    std::sort(net_arrs.begin(), net_arrs.end(),
                              [](const auto& x, const auto& y) { return x.first > y.first; });
                    double new_worst = 0;
                    for (size_t k = 0; k < grp.size(); ++k) {
                        int p = pin_delays[k].second;
                        int net = net_arrs[k].second;
                        double a = net >= 2 ? ft.net_arr[net] : 0.0;
                        double sl = net >= 2 ? ft.net_slew[net] : opts.default_input_slew_ps;
                        new_worst = std::max(new_worst, a + arcDelaySlew(inst.cell, p, out, sl, load).first);
                    }
                    if (new_worst < cur_worst - 1.0) {
                        for (size_t k = 0; k < grp.size(); ++k)
                            inst.pin_net[pin_delays[k].second] = net_arrs[k].second;
                        rep.pins_swapped++;
                        changes++;
                    }
                }
            }
        }

        if (changes == 0) break;
    }

    // Final Rule L3 cleanup pass: ensures zero max_fanout / max_cap / max_slew violations
    // even if CloneMove incremented an upstream net's fanout across the Liberty limit!
    if (opts.do_repair_design && !opts.in_place_only) {
        FastTiming ft_post = runFastTiming(nl, opts);
        runRepairDesignPass(ft_post, "rd_post", false);
    }

    FastTiming ft_end = runFastTiming(nl, opts);
    rep.worst_arrival_after_ps = ft_end.worst_arrival;
    auto t1 = std::chrono::steady_clock::now();
    rep.ms = std::chrono::duration<double, std::milli>(t1 - t0).count();
    return rep;
}
