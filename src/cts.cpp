#include "../include/cts.hpp"
#include "../include/antenna.hpp"
#include "../include/sdc.hpp"
#include <algorithm>
#include <cmath>
#include <deque>
#include <map>
#include <stdexcept>
#include <unordered_set>

namespace {

bool isBuffer(const LibCell* c) {
    return c && c->name.find("_buf_") != std::string::npos;
}

int pinOf(const LibCell* c, PinDir dir) {
    for (size_t k = 0; k < c->pins.size(); ++k)
        if (c->pins[k].dir == dir) return static_cast<int>(k);
    return -1;
}

struct Point {
    Dbu x, y;
    int id;
};

// Groups of at most `fanout` points, nearby points together: split the set in two across its
// wider side, sized so that both halves fill whole groups, until a part fits in one group
void bisect(std::vector<Point>& v, size_t lo, size_t hi, size_t fanout, std::vector<std::vector<int>>& out) {
    size_t n = hi - lo;
    if (n <= fanout) {
        std::vector<int> g;
        for (size_t k = lo; k < hi; ++k) g.push_back(v[k].id);
        out.push_back(std::move(g));
        return;
    }
    Dbu x0 = v[lo].x, x1 = x0, y0 = v[lo].y, y1 = y0;
    for (size_t k = lo; k < hi; ++k) {
        x0 = std::min(x0, v[k].x); x1 = std::max(x1, v[k].x);
        y0 = std::min(y0, v[k].y); y1 = std::max(y1, v[k].y);
    }
    size_t groups = (n + fanout - 1) / fanout;
    size_t left = n * (groups / 2) / groups;
    bool by_x = x1 - x0 >= y1 - y0;
    std::nth_element(v.begin() + lo, v.begin() + lo + left, v.begin() + hi,
                     [&](const Point& a, const Point& b) { return by_x ? (a.x < b.x || (a.x == b.x && a.id < b.id)) : (a.y < b.y || (a.y == b.y && a.id < b.id)); });
    bisect(v, lo, lo + left, fanout, out);
    bisect(v, lo + left, hi, fanout, out);
}

// fp.components is parallel to nl.instances: drop both and renumber
void removeInstances(CellNetlist& nl, Floorplan& fp, std::vector<int> drop) {
    if (drop.empty()) return;
    if (fp.components.size() != nl.instances.size()) throw std::runtime_error("CTS: floorplan components and netlist instances differ");
    std::sort(drop.begin(), drop.end());
    drop.erase(std::unique(drop.begin(), drop.end()), drop.end());
    std::vector<CellNetlist::Instance> insts;
    std::vector<FpComponent> comps;
    insts.reserve(nl.instances.size() - drop.size());
    comps.reserve(insts.capacity());
    size_t d = 0;
    for (size_t i = 0; i < nl.instances.size(); ++i) {
        if (d < drop.size() && drop[d] == static_cast<int>(i)) { d++; continue; }
        FpComponent c = fp.components[i];
        c.instance = static_cast<int>(insts.size());
        insts.push_back(std::move(nl.instances[i]));
        comps.push_back(c);
    }
    nl.instances = std::move(insts);
    fp.components = std::move(comps);
}

} // namespace

int clockNet(const CellNetlist& nl, const std::vector<std::string>& sources) {
    for (const auto& pb : nl.port_bits)
        for (const auto& s : sources)
            if (pb.is_input && (pb.name == s || globMatch(s, pb.name))) return pb.net;
    return -1;
}

CtsResult buildClockTree(Floorplan& fp, CellNetlist& nl, const Lef& lef, const Library& lib, int clock_net,
                         const std::unordered_map<std::string, int>& pads, const CtsOptions& opt) {
    CtsResult res;
    if (clock_net < 2) return res;
    // ---- the clock network: walk from the clock net through buffers; every other load is a clock pin
    std::vector<std::vector<std::pair<int, int>>> loads(nl.netCount());
    for (size_t i = 0; i < nl.instances.size(); ++i) {
        const auto& inst = nl.instances[i];
        for (size_t k = 0; k < inst.pin_net.size(); ++k)
            if (inst.pin_net[k] >= 2 && inst.cell->pins[k].dir != PinDir::OUTPUT) loads[inst.pin_net[k]].push_back({static_cast<int>(i), static_cast<int>(k)});
    }
    std::vector<std::pair<std::string, std::string>> sink_names;   // (instance, pin): indices change below
    std::vector<int> old;
    std::deque<int> todo{clock_net};
    std::unordered_set<int> seen{clock_net};
    while (!todo.empty()) {
        int net = todo.front();
        todo.pop_front();
        for (auto [i, k] : loads[net]) {
            const auto& inst = nl.instances[i];
            int out = pinOf(inst.cell, PinDir::OUTPUT);
            if (isBuffer(inst.cell) && out >= 0 && inst.pin_net[out] >= 2) {
                old.push_back(i);
                if (seen.insert(inst.pin_net[out]).second) todo.push_back(inst.pin_net[out]);
            } else {
                sink_names.push_back({inst.name, inst.cell->pins[k].name});
            }
        }
    }
    res.removed = static_cast<int>(old.size());
    for (int i : old)
        for (int& n : nl.instances[i].pin_net) n = -1;
    removeInstances(nl, fp, old);

    const LibCell* leaf = lib.find(opt.leaf_buffer);
    const LibCell* top = lib.find(opt.buffer);
    const LibCell* pad = lib.find(opt.pad_buffer);
    if (!leaf || !top || !pad) throw std::runtime_error("CTS: buffer cells missing from the library");

    // ---- clock pin positions, grouped by pad count
    std::unordered_map<std::string, int> index;
    for (size_t i = 0; i < nl.instances.size(); ++i) index[nl.instances[i].name] = static_cast<int>(i);
    struct Sink { int inst, pin; Dbu x, y; };
    std::vector<Sink> sinks;
    std::map<int, std::vector<int>> by_pads;   // pad count -> sink indices
    for (const auto& [iname, pname] : sink_names) {
        int i = index.at(iname);
        const auto& inst = nl.instances[i];
        int k = -1;
        for (size_t q = 0; q < inst.cell->pins.size(); ++q) if (inst.cell->pins[q].name == pname) k = static_cast<int>(q);
        const FpComponent& c = fp.components[i];
        Dbu x = c.x + c.macro->width / 2, y = c.y + c.macro->height / 2;
        pinCentre(c, pname, x, y);
        auto it = pads.find(iname);
        by_pads[it == pads.end() ? 0 : std::max(0, it->second)].push_back(static_cast<int>(sinks.size()));
        sinks.push_back({i, k, x, y});
    }
    res.sinks = static_cast<int>(sinks.size());
    if (sinks.empty()) return res;

    // ---- new cells
    std::unordered_set<std::string> used(nl.net_names.begin(), nl.net_names.end());
    for (const auto& inst : nl.instances) used.insert(inst.name);
    int serial = 0;
    auto fresh = [&](const char* kind) {
        std::string name;
        do name = std::string("cts_") + kind + "_" + std::to_string(serial++);
        while (used.count(name) || used.count(name + "_n"));
        used.insert(name);
        used.insert(name + "_n");
        return name;
    };
    FreeSites sites(fp);
    // a buffer at (x, y) whose output drives `net`; returns the instance
    auto addBuffer = [&](const LibCell* cell, const char* kind, int out_net, Dbu x, Dbu y) {
        std::string name = fresh(kind);
        CellNetlist::Instance b;
        b.name = name;
        b.cell = cell;
        b.pin_net.assign(cell->pins.size(), -1);
        b.pin_net[pinOf(cell, PinDir::OUTPUT)] = out_net;
        nl.instances.push_back(std::move(b));
        const LefMacro* m = lef.findMacro(cell->name);
        FpComponent c;
        c.instance = static_cast<int>(nl.instances.size()) - 1;
        c.macro = m;
        c.placed = true;
        Dbu px, py;
        Orient po;
        bool ok = false;
        for (int rows : {8, 32, 128})
            if ((ok = sites.take(m->width, x, y, 0, px, py, po, rows))) break;
        if (!ok) throw std::runtime_error("CTS: no free spot for clock buffer " + name);
        c.x = px;
        c.y = py;
        c.orient = po;
        fp.components.push_back(c);
        return c.instance;
    };
    const int leaf_in = pinOf(leaf, PinDir::INPUT), top_in = pinOf(top, PinDir::INPUT), pad_in = pinOf(pad, PinDir::INPUT);

    // ---- leaves: groups of nearby clock pins (by position only, so the leaves stay put when the
    // pads change), a leaf buffer at the centre. Inside a group, the pins with k pads hang off a
    // chain of k pad buffers from the leaf buffer.
    struct Head { int inst, pin; Dbu x, y; };
    std::vector<Head> heads;
    std::vector<int> pads_of(sinks.size(), 0);
    for (auto& [npads, members] : by_pads)
        for (int sidx : members) pads_of[sidx] = npads;
    {
        std::vector<Point> pts;
        for (size_t k = 0; k < sinks.size(); ++k) pts.push_back({sinks[k].x, sinks[k].y, static_cast<int>(k)});
        std::vector<std::vector<int>> groups;
        bisect(pts, 0, pts.size(), static_cast<size_t>(opt.max_fanout), groups);
        for (const auto& g : groups) {
            double sx = 0, sy = 0;
            for (int sidx : g) { sx += sinks[sidx].x; sy += sinks[sidx].y; }
            int leaf_net = nl.addNet(fresh("leaf") + "_n");
            int b = addBuffer(leaf, "leaf", leaf_net, static_cast<Dbu>(sx / g.size()), static_cast<Dbu>(sy / g.size()));
            res.buffers++;
            std::map<int, std::vector<int>> by_k;
            for (int sidx : g) by_k[pads_of[sidx]].push_back(sidx);
            for (auto& [k, members] : by_k) {
                int net = leaf_net;
                for (int p = 0; p < k; ++p) {
                    int pn = nl.addNet(fresh("pad") + "_n");
                    int q = addBuffer(pad, "pad", pn, fp.components[b].x, fp.components[b].y);
                    nl.instances[q].pin_net[pad_in] = net;
                    res.pads++;
                    net = pn;
                }
                for (int sidx : members) nl.instances[sinks[sidx].inst].pin_net[sinks[sidx].pin] = net;
            }
            heads.push_back({b, leaf_in, fp.components[b].x, fp.components[b].y});
        }
    }
    // ---- upper levels: the same grouping over the heads, until the clock port can drive them
    res.levels = 1;
    while (heads.size() > static_cast<size_t>(opt.max_fanout)) {
        std::vector<Point> pts;
        for (size_t k = 0; k < heads.size(); ++k) pts.push_back({heads[k].x, heads[k].y, static_cast<int>(k)});
        std::vector<std::vector<int>> groups;
        bisect(pts, 0, pts.size(), static_cast<size_t>(opt.max_fanout), groups);
        std::vector<Head> next;
        for (const auto& g : groups) {
            double sx = 0, sy = 0;
            for (int k : g) { sx += heads[k].x; sy += heads[k].y; }
            int net = nl.addNet(fresh("node") + "_n");
            for (int k : g) nl.instances[heads[k].inst].pin_net[heads[k].pin] = net;
            int b = addBuffer(top, "node", net, static_cast<Dbu>(sx / g.size()), static_cast<Dbu>(sy / g.size()));
            res.buffers++;
            next.push_back({b, top_in, fp.components[b].x, fp.components[b].y});
        }
        heads = std::move(next);
        res.levels++;
    }
    for (const Head& h : heads) nl.instances[h.inst].pin_net[h.pin] = clock_net;
    return res;
}

double padDelay(const Library& lib, const CtsOptions& opt) {
    const LibCell* pad = lib.find(opt.pad_buffer);
    const LibCell* leaf = lib.find(opt.leaf_buffer);
    if (!pad || !leaf) return 0;
    double load = 1.0;   // fF of wire
    for (const auto& p : leaf->pins) if (p.dir == PinDir::INPUT) load += std::max(p.rise_cap, p.fall_cap);
    double sum = 0;
    int n = 0;
    for (const LibArc& a : pad->arcs) {
        if (a.cell_rise.empty() || a.cell_fall.empty()) continue;
        TableArgs args;
        args.input_transition = 60;
        args.output_cap = load;
        sum += a.cell_rise.lookup(args) + a.cell_fall.lookup(args);
        n += 2;
    }
    return n ? sum / n : 0;
}

std::unordered_map<std::string, int> usefulSkew(const CellNetlist& nl, const std::vector<SkewCorner>& corners,
                                                const std::unordered_map<std::string, int>& current, int max_pads,
                                                SkewMemory& memory, SkewReport& rep) {
    // Variables: pad counts p of the clocked instances; node 0 stands for the ports (p = 0).
    // A pair launch i -> capture j, measured with pads c in place:
    //   hold  h + d (dp_i - dp_j) >= target  ->  p_j - p_i <= (h - target) / d + c_j - c_i
    //   setup s - d (dp_i - dp_j) >= 0       ->  p_i - p_j <= s / d + c_i - c_j
    // The bounds do not depend on the pads, so pairs measured earlier stay valid: the latest
    // measurement of each pair is kept in `memory`.
    // With y = -p every constraint is y_a - y_b <= w, an edge b -> a of weight w. Shortest paths
    // from node 0 give the largest y, so the fewest pads, within 0 <= p <= max_pads.
    auto nameOf = [&](int inst) { return inst < 0 ? std::string() : nl.instances[inst].name; };
    auto cur = [&](int inst) {
        if (inst < 0) return 0.0;
        auto it = current.find(nl.instances[inst].name);
        return it == current.end() ? 0.0 : static_cast<double>(it->second);
    };
    SkewMemory now;
    for (const SkewCorner& sc : corners) {
        if (!sc.timing || sc.pad_ps <= 0) continue;
        for (const EndpointSlack& e : sc.timing->endpoints) {
            if (e.inst == e.launch) continue;   // port to port, or a register feeding itself: skew cannot help
            bool hold = !e.max;
            if (hold ? !sc.hold : !sc.setup) continue;
            double w = hold ? (e.slack - sc.hold_target) / sc.pad_ps + cur(e.inst) - cur(e.launch)
                            : e.slack / sc.pad_ps + cur(e.launch) - cur(e.inst);
            auto key = std::make_tuple(nameOf(e.launch), nameOf(e.inst), hold);
            auto it = now.find(key);
            if (it == now.end() || w < it->second) now[key] = w;
        }
    }
    for (auto& [k, w] : now) memory[k] = w;

    std::unordered_map<std::string, int> index;
    for (size_t i = 0; i < nl.instances.size(); ++i) index[nl.instances[i].name] = static_cast<int>(i);
    std::unordered_map<int, int> var;   // instance -> node
    std::vector<int> inst_of{-1};
    auto node = [&](const std::string& name) {
        if (name.empty()) return 0;
        auto f = index.find(name);
        if (f == index.end()) return -1;
        auto [it, fresh] = var.emplace(f->second, static_cast<int>(inst_of.size()));
        if (fresh) inst_of.push_back(f->second);
        return it->second;
    };
    struct E { int from, to; double w; };
    std::vector<E> setup_edges, hold_edges;
    for (const auto& [k, bound] : memory) {
        const auto& [ln, cn, hold] = k;
        double w = bound;
        int i = node(ln), j = node(cn);
        if (i < 0 || j < 0 || i == j) continue;
        if (hold) {
            // more pads than allowed: go as far as allowed, delay cells do the rest
            if (w < -max_pads) { rep.dropped++; w = -max_pads; }
            hold_edges.push_back({j, i, w});                    // p_j - p_i <= w
        } else {
            setup_edges.push_back({i, j, w});                   // p_i - p_j <= w
        }
    }
    rep.pairs = static_cast<int>(setup_edges.size() + hold_edges.size());

    const int n = static_cast<int>(inst_of.size());
    rep.registers = n - 1;

    // Shortest paths (queue-based Bellman-Ford) with every hold bound relaxed by `slack` pads;
    // false on a negative cycle (conflicting constraints)
    std::vector<double> y;
    auto solve = [&](double slack) {
        std::vector<std::vector<std::pair<int, double>>> adj(n);
        for (int v = 1; v < n; ++v) {
            adj[0].push_back({v, 0.0});                                   // p_v >= 0
            adj[v].push_back({0, static_cast<double>(max_pads)});         // p_v <= max_pads
        }
        for (const E& e : setup_edges) adj[e.from].push_back({e.to, e.w});
        for (const E& e : hold_edges) adj[e.from].push_back({e.to, e.w + slack});
        y.assign(n, 1e300);
        y[0] = 0;
        std::vector<int> count(n, 0);
        std::vector<char> queued(n, 0);
        std::deque<int> q{0};
        queued[0] = 1;
        while (!q.empty()) {
            int u = q.front();
            q.pop_front();
            queued[u] = 0;
            for (auto [v, w] : adj[u]) {
                if (y[u] + w < y[v] - 1e-9) {
                    y[v] = y[u] + w;
                    if (++count[v] > n + 1) return false;
                    if (!queued[v]) { queued[v] = 1; q.push_back(v); }
                }
            }
        }
        return y[0] >= -1e-9;
    };
    // Clock skew scheduling (Fishburn): the smallest even relaxation of the hold bounds that is
    // consistent, so the worst hold slack is as good as it can be; delay cells do the rest
    double lo = 0, hi = 2.0 * max_pads + 1;
    if (!solve(lo)) {
        if (!solve(1e6)) return current;   // setup alone conflicts: leave the tree as it is
        for (int it = 0; it < 14; ++it) {
            double mid = (lo + hi) / 2;
            if (solve(mid)) hi = mid; else lo = mid;
        }
        rep.relaxed = hi;
        solve(hi);
    }
    std::unordered_map<std::string, int> out;
    for (int v = 1; v < n; ++v) {
        int p = static_cast<int>(std::lround(-y[v]));
        p = std::max(0, std::min(max_pads, p));
        if (p > 0) {
            out[nl.instances[inst_of[v]].name] = p;
            rep.padded++;
            rep.pads += p;
        }
    }
    return out;
}
