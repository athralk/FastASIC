// Hold repair from timing: delay cells before failing flip-flop data pins (see hold_fix.hpp)
#include "../include/hold_fix.hpp"
#include <algorithm>
#include <map>
#include <set>
#include <stdexcept>
#include <unordered_map>
#include <unordered_set>

namespace {

struct PinSlack {
    double hold = 1e30, setup = 1e30;
};

// Worst hold and setup slack of every register data pin ("inst/pin")
std::unordered_map<std::string, PinSlack> slacks(const TimingResult& r) {
    std::unordered_map<std::string, PinSlack> out;
    for (const EndpointSlack& e : r.endpoints) {
        if (e.check == "hold") out[e.pin].hold = std::min(out[e.pin].hold, e.slack);
        else if (e.check == "setup") out[e.pin].setup = std::min(out[e.pin].setup, e.slack);
    }
    return out;
}

} // namespace

HoldFixReport fixHoldViolations(CellNetlist& nl, const Library& lib, const Sdc& sdc, const TimerOptions& topt, const HoldFixOptions& opt) {
    HoldFixReport rep;
    const LibCell* dly = lib.find(opt.delay_cell);
    if (!dly) throw std::runtime_error("hold delay cell " + opt.delay_cell + " is not in the library");
    int din = -1, dout = -1;
    for (size_t k = 0; k < dly->pins.size(); ++k) (dly->pins[k].dir == PinDir::OUTPUT ? dout : din) = static_cast<int>(k);
    if (din < 0 || dout < 0) throw std::runtime_error("hold delay cell " + opt.delay_cell + " is not a buffer");

    std::unordered_set<std::string> names(nl.net_names.begin(), nl.net_names.end());
    for (const auto& inst : nl.instances) names.insert(inst.name);
    auto fresh = [&](const std::string& base) {
        std::string n = base;
        for (int s = 1; names.count(n) || names.count(n + "_n"); ++s) n = base + "_" + std::to_string(s);
        names.insert(n);
        names.insert(n + "_n");
        return n;
    };

    TimerOptions quiet = topt;
    quiet.paths = 0;
    TimingResult r = analyzeNetlistTiming(nl, lib, sdc, quiet);
    rep.violations_before = r.hold_violations;
    rep.wns_before = r.wns_hold;
    rep.setup_violations_before = r.setup_violations;
    // hold slacks from r; setup slacks from r, or from the setup timer when there is one
    auto pinSlacks = [&](const TimingResult& res) {
        auto s = slacks(res);
        if (opt.setup_timer) {
            for (auto& [pin, v] : s) v.setup = 1e30;
            for (const EndpointSlack& e : opt.setup_timer(nl).endpoints)
                if (e.check == "setup") s[e.pin].setup = std::min(s[e.pin].setup, e.slack);
        }
        return s;
    };

    std::set<std::string> blocked;            // pins where a delay cell broke setup
    std::vector<bool> removed;                // delay instances taken out again
    struct Insert { int inst; int pin; int orig_net; int delay; std::string where; };
    for (int round = 0; round < opt.max_rounds; ++round) {
        auto before = pinSlacks(r);
        std::unordered_map<std::string, int> index;
        for (size_t i = 0; i < nl.instances.size(); ++i) index[nl.instances[i].name] = static_cast<int>(i);
        std::vector<Insert> added;
        for (const auto& [pin, s] : before) {
            if (s.hold >= opt.margin_ps || blocked.count(pin)) continue;
            size_t slash = pin.rfind('/');
            if (slash == std::string::npos) continue;   // an output port: not a register pin
            auto it = index.find(pin.substr(0, slash));
            if (it == index.end()) continue;
            CellNetlist::Instance& target = nl.instances[it->second];
            int k = -1;
            for (size_t q = 0; q < target.cell->pins.size(); ++q)
                if (target.cell->pins[q].name == pin.substr(slash + 1)) k = static_cast<int>(q);
            if (k < 0 || target.pin_net[k] < 2) continue;
            std::string name = fresh("hold_dly_" + std::to_string(rep.inserted + static_cast<int>(added.size())));
            int net = nl.addNet(name + "_n");
            CellNetlist::Instance d;
            d.name = name;
            d.cell = dly;
            d.pin_net.assign(dly->pins.size(), -1);
            d.pin_net[din] = target.pin_net[k];
            d.pin_net[dout] = net;
            added.push_back({it->second, k, target.pin_net[k], static_cast<int>(nl.instances.size()), pin});
            nl.instances[it->second].pin_net[k] = net;
            nl.instances.push_back(std::move(d));
        }
        if (added.empty()) break;
        rep.rounds++;
        removed.resize(nl.instances.size(), false);
        r = analyzeNetlistTiming(nl, lib, sdc, quiet);
        auto after = pinSlacks(r);
        bool reverted_any = false;
        for (const Insert& a : added) {
            const PinSlack& was = before[a.where];
            const PinSlack& now = after[a.where];
            if (now.setup < 0 && was.setup >= 0) {
                nl.instances[a.inst].pin_net[a.pin] = a.orig_net;
                removed[a.delay] = true;
                blocked.insert(a.where);
                rep.reverted++;
                reverted_any = true;
            } else {
                rep.inserted++;
            }
        }
        if (reverted_any) {
            // the removed delay cells drive nothing now: disconnect them, then re-time
            for (size_t i = 0; i < nl.instances.size(); ++i)
                if (i < removed.size() && removed[i]) std::fill(nl.instances[i].pin_net.begin(), nl.instances[i].pin_net.end(), -1);
            r = analyzeNetlistTiming(nl, lib, sdc, quiet);
        }
    }
    // Drop the disconnected delay cells
    if (!removed.empty()) {
        std::vector<CellNetlist::Instance> kept;
        for (size_t i = 0; i < nl.instances.size(); ++i)
            if (i >= removed.size() || !removed[i]) kept.push_back(std::move(nl.instances[i]));
        nl.instances = std::move(kept);
    }
    rep.violations_after = r.hold_violations;
    rep.wns_after = r.wns_hold;
    rep.setup_violations_after = r.setup_violations;
    return rep;
}
