// Antenna check of routed nets (OpenROAD's partial / cumulative area model) and diode repair
#include "../include/antenna.hpp"
#include <algorithm>
#include <map>
#include <numeric>
#include <stdexcept>

namespace {

// A placed cell's shape in die coordinates
Rect placed(const FpComponent& c, Rect r) {
    Dbu w = c.macro->width, h = c.macro->height;
    switch (c.orient) {
    case Orient::S: r = {w - r.x1, h - r.y1, w - r.x0, h - r.y0}; break;
    case Orient::FN: r = {w - r.x1, r.y0, w - r.x0, r.y1}; break;
    case Orient::FS: r = {r.x0, h - r.y1, r.x1, h - r.y0}; break;
    default: break;
    }
    return {c.x + r.x0, c.y + r.y0, c.x + r.x1, c.y + r.y1};
}

bool touches(const Rect& a, const Rect& b) { return a.x0 <= b.x1 && b.x0 <= a.x1 && a.y0 <= b.y1 && b.y0 <= a.y1; }

// Piecewise-linear table lookup (diffusion area -> allowed ratio)
double pwl(const std::vector<std::pair<double, double>>& t, double x) {
    if (t.empty()) return 0;
    if (x <= t.front().first) return t.front().second;
    for (size_t k = 1; k < t.size(); ++k) {
        if (x <= t[k].first) {
            double f = (x - t[k - 1].first) / std::max(t[k].first - t[k - 1].first, 1e-12);
            return t[k - 1].second + f * (t[k].second - t[k - 1].second);
        }
    }
    return t.back().second;
}

struct Dsu {
    std::vector<int> p;
    explicit Dsu(size_t n) : p(n) { std::iota(p.begin(), p.end(), 0); }
    int find(int x) { while (p[x] != x) x = p[x] = p[p[x]]; return x; }
    void join(int a, int b) { p[find(a)] = find(b); }
};

} // namespace

bool pinCentre(const FpComponent& c, const std::string& pin, Dbu& x, Dbu& y) {
    int lp = c.macro->pinIndex(pin);
    if (lp < 0 || c.macro->pins[lp].shapes.empty()) return false;
    Rect r = placed(c, c.macro->pins[lp].shapes[0].rect);
    x = (r.x0 + r.x1) / 2;
    y = (r.y0 + r.y1) / 2;
    return true;
}

FreeSites::FreeSites(const Floorplan& fp) : fp_(fp) {
    for (const FpComponent& c : fp.components)
        if (c.placed && !c.fixed) used_[c.y].push_back({c.x, c.x + c.macro->width});
    for (auto& [y, v] : used_) std::sort(v.begin(), v.end());
}

bool FreeSites::isFree(const FpRow& r, Dbu x, Dbu width) {
    const Dbu sw = fp_.site->width, sh = fp_.site->height;
    Dbu x1 = x + width;
    if (x < r.x || x1 > r.x + r.count * sw) return false;
    for (const Rect& b : fp_.macro_blockages) if (b.overlaps({x, r.y, x1, r.y + sh})) return false;
    const auto& v = used_[r.y];
    auto it = std::lower_bound(v.begin(), v.end(), std::make_pair(x1, Dbu(0)));
    if (it != v.begin() && std::prev(it)->second > x) return false;
    return true;
}

bool FreeSites::take(Dbu width, Dbu gx, Dbu gy, Dbu gw, Dbu& out_x, Dbu& out_y, Orient& out_orient, int rows) {
    const Dbu sw = fp_.site->width, sh = fp_.site->height;
    // Nearest free spot: same row first, then the rows above and below
    const FpRow* best_row = nullptr;
    Dbu best_x = 0, best_d = -1;
    for (const FpRow& r : fp_.rows) {
        Dbu dy = std::llabs(r.y - gy);
        if (dy > rows * sh || (best_d >= 0 && dy > best_d)) continue;
        Dbu cx = r.x + ((std::max(gx, r.x) - r.x) / sw) * sw;
        for (Dbu step = 0; step < 200 * sw; step += sw) {
            for (Dbu x : {cx - step, cx + step + gw}) {
                Dbu xs = r.x + ((x - r.x) / sw) * sw;
                if (!isFree(r, xs, width)) continue;
                Dbu dist = dy + std::llabs(xs - gx);
                if (best_d < 0 || dist < best_d) { best_d = dist; best_row = &r; best_x = xs; }
            }
            if (best_row && step > best_d) break;
        }
    }
    if (!best_row) return false;
    out_x = best_x;
    out_y = best_row->y;
    out_orient = best_row->orient;
    auto& row = used_[out_y];
    row.insert(std::upper_bound(row.begin(), row.end(), std::make_pair(out_x, out_x + width)), {out_x, out_x + width});
    return true;
}

AntennaResult checkAntennas(const Floorplan& fp, const CellNetlist& nl, const Lef& lef, const DrouteResult& routes, double limit_scale,
                            const std::vector<int>* only) {
    AntennaResult res;
    std::vector<char> selected;
    if (only) {
        selected.assign(nl.netCount(), 0);
        for (int n : *only) if (n >= 0 && n < static_cast<int>(selected.size())) selected[n] = 1;
    }
    std::map<std::string, const LefVia*> via_by_name;
    for (const LefVia& v : lef.vias) via_by_name[v.name] = &v;
    std::map<int, Dbu> width;
    for (size_t g = 0; g < routes.wire_layer.size(); ++g) width[routes.wire_layer[g]] = routes.wire_width[g];

    // Instance pins on each net
    std::vector<std::vector<std::pair<int, int>>> on_net(nl.netCount());
    for (size_t i = 0; i < nl.instances.size(); ++i)
        for (size_t k = 0; k < nl.instances[i].pin_net.size(); ++k)
            if (nl.instances[i].pin_net[k] >= 0) on_net[nl.instances[i].pin_net[k]].push_back({static_cast<int>(i), static_cast<int>(k)});
    const double um2 = 1.0 / (static_cast<double>(lef.dbu) * lef.dbu);

    for (const DrouteNet& dn : routes.nets) {
        if (dn.netlist_net < 0 || (only && !selected[dn.netlist_net])) continue;
        // Elements: metal shapes (layer, rect), with via pads joined to their via; pins as shape groups
        struct Shape { int layer; Rect r; int group; };   // group: -1 metal, >= 0 via k (its pads), or pin
        std::vector<Shape> shapes;
        struct Cut { int layer; double area; int top; int first_pad, n_pads; };
        std::vector<Cut> cuts;
        for (const DrouteSegment& s : dn.wires) {
            Dbu w = width.count(s.layer) ? width[s.layer] : lef.layers[s.layer].width;
            shapes.push_back({s.layer, {std::min(s.x0, s.x1) - w / 2, std::min(s.y0, s.y1) - w / 2, std::max(s.x0, s.x1) + w / 2, std::max(s.y0, s.y1) + w / 2}, -1});
        }
        for (const auto& [layer, r] : dn.patches) shapes.push_back({layer, r, -1});
        for (const DrouteVia& v : dn.vias) {
            auto it = via_by_name.find(v.name);
            if (it == via_by_name.end()) continue;
            Cut c{-1, 0, -1, static_cast<int>(shapes.size()), 0};
            for (const LefShape& s : it->second->shapes) {
                Rect r{v.x + s.rect.x0, v.y + s.rect.y0, v.x + s.rect.x1, v.y + s.rect.y1};
                if (lef.layers[s.layer].type == LayerType::CUT) {
                    c.layer = s.layer;
                    c.area += r.width() * um2 * r.height();
                } else if (lef.layers[s.layer].type == LayerType::ROUTING) {
                    shapes.push_back({s.layer, r, static_cast<int>(cuts.size())});
                    c.top = std::max(c.top, s.layer);
                    c.n_pads++;
                }
            }
            cuts.push_back(c);
        }
        // Gate and diffusion pins on the net
        struct Pin { int inst, pin; double gate, diff; int first, n; };
        std::vector<Pin> pins;
        for (auto [i, k] : on_net[dn.netlist_net]) {
            const FpComponent& c = fp.components[i];
            if (!c.placed) continue;
            int mp = c.macro->pinIndex(nl.instances[i].cell->pins[k].name);
            if (mp < 0) continue;
            const LefPin& lp = c.macro->pins[mp];
            if (lp.antenna_gate_area <= 0 && lp.antenna_diff_area <= 0) continue;
            Pin p{i, k, lp.antenna_gate_area, lp.antenna_diff_area, static_cast<int>(shapes.size()), 0};
            for (const LefShape& s : lp.shapes) {
                shapes.push_back({s.layer, placed(c, s.rect), -2});
                p.n++;
            }
            pins.push_back(p);
        }
        bool has_gate = false;
        for (const Pin& p : pins) has_gate |= p.gate > 0;
        if (!has_gate) continue;
        res.nets_checked++;

        std::vector<double> cum(pins.size(), 0.0), worst(pins.size(), 0.0), worst_limit(pins.size(), 0.0);
        std::vector<int> worst_layer(pins.size(), -1);
        std::vector<int> layers = lef.routingLayers();
        const int top_used = [&] { int t = -1; for (const Shape& s : shapes) t = std::max(t, s.layer); return t; }();
        for (int L : layers) {
            if (L > top_used) break;
            // Everything that exists while L is etched: metal up to L, vias whose top is up to L
            Dsu d(shapes.size());
            auto present = [&](const Shape& s) { return s.layer <= L && (s.group < 0 || cuts[s.group].top <= L); };
            for (size_t a = 0; a < shapes.size(); ++a) {
                if (!present(shapes[a])) continue;
                for (size_t b = a + 1; b < shapes.size(); ++b) {
                    if (shapes[b].layer != shapes[a].layer || !present(shapes[b])) continue;
                    if (touches(shapes[a].r, shapes[b].r)) d.join(static_cast<int>(a), static_cast<int>(b));
                }
            }
            for (const Cut& c : cuts)
                if (c.top <= L) for (int q = 1; q < c.n_pads; ++q) d.join(c.first_pad, c.first_pad + q);
            for (const Pin& p : pins) for (int q = 1; q < p.n; ++q) d.join(p.first, p.first + q);
            // Per piece: metal area on L, cut area on the cut layer just below L, gate and diffusion area
            std::map<int, double> metal, cut, gate, diff;
            for (size_t a = 0; a < shapes.size(); ++a)
                if (present(shapes[a]) && shapes[a].layer == L && shapes[a].group != -2)
                    metal[d.find(static_cast<int>(a))] += shapes[a].r.width() * um2 * shapes[a].r.height();
            for (const Cut& c : cuts)
                if (c.top == L && c.n_pads) cut[d.find(c.first_pad)] += c.area;
            for (const Pin& p : pins) {
                int r = d.find(p.first);
                gate[r] += p.gate;
                diff[r] += p.diff;
            }
            const LefLayer& LL = lef.layers[L];
            const LefLayer* CL = L > 0 && lef.layers[L - 1].type == LayerType::CUT ? &lef.layers[L - 1] : nullptr;
            for (size_t g = 0; g < pins.size(); ++g) {
                if (pins[g].gate <= 0) continue;
                int r = d.find(pins[g].first);
                double ga = gate[r], df = diff[r];
                if (ga <= 0) continue;
                double par = metal[r] / ga;
                cum[g] += par;
                if (LL.antenna_cum_ratio > 0) {
                    double limit = limit_scale * (df > 0 && !LL.antenna_cum_diff.empty() ? pwl(LL.antenna_cum_diff, df) : LL.antenna_cum_ratio);
                    if (cum[g] > limit && cum[g] / limit > worst[g] / std::max(worst_limit[g], 1e-12)) {
                        worst[g] = cum[g]; worst_limit[g] = limit; worst_layer[g] = L;
                    }
                }
                if (CL && CL->antenna_ratio > 0 && cut.count(r)) {
                    double cpar = cut[r] / ga;
                    double limit = limit_scale * (df > 0 && !CL->antenna_diff.empty() ? pwl(CL->antenna_diff, df) : CL->antenna_ratio);
                    if (cpar > limit && cpar / limit > worst[g] / std::max(worst_limit[g], 1e-12)) {
                        worst[g] = cpar; worst_limit[g] = limit; worst_layer[g] = L - 1;
                    }
                }
            }
        }
        bool failing = false;
        for (size_t g = 0; g < pins.size(); ++g) {
            if (worst_layer[g] < 0) continue;
            res.violations.push_back({dn.netlist_net, pins[g].inst, pins[g].pin, worst_layer[g], worst[g], worst_limit[g]});
            failing = true;
        }
        res.nets_failing += failing;
    }
    return res;
}

int insertAntennaDiodes(Floorplan& fp, CellNetlist& nl, const Lef& lef, const Library& lib, const std::vector<AntennaViolation>& violations,
                        const std::string& diode_cell, int& no_room) {
    no_room = 0;
    const LefMacro* dm = lef.findMacro(diode_cell);
    const LibCell* dc = lib.find(diode_cell);
    if (!dm || !dc) throw std::runtime_error("antenna diode cell " + diode_cell + " is not in the LEF");
    int dpin = -1;
    for (size_t k = 0; k < dc->pins.size(); ++k) if (dc->pins[k].dir != PinDir::OUTPUT) dpin = static_cast<int>(k);
    if (dpin < 0) throw std::runtime_error("antenna diode cell " + diode_cell + " has no input pin");
    FreeSites sites(fp);
    // One diode per failing gate pin (a gate failing on several layers appears once)
    std::map<std::pair<int, int>, bool> done;
    int added = 0;
    for (const AntennaViolation& v : violations) {
        if (done[{v.instance, v.pin}]) continue;
        done[{v.instance, v.pin}] = true;
        const FpComponent& g = fp.components[v.instance];
        // Where the diode should go: at the cell, or for a macro (an SRAM) at the gate's pin, which
        // the nearest rows outside the macro's halo can reach
        Dbu gx = g.x, gy = g.y, gw = g.macro->width;
        if (g.macro->cls == MacroClass::BLOCK) {
            int lp = g.macro->pinIndex(nl.instances[v.instance].cell->pins[v.pin].name);
            if (lp >= 0 && !g.macro->pins[lp].shapes.empty()) {
                Rect r = placed(g, g.macro->pins[lp].shapes[0].rect);
                gx = (r.x0 + r.x1) / 2;
                gy = (r.y0 + r.y1) / 2;
                gw = 0;
            }
        }
        Dbu px, py;
        Orient po;
        if (!sites.take(dm->width, gx, gy, gw, px, py, po)) { no_room++; continue; }
        CellNetlist::Instance inst;
        inst.name = "ANTENNA_" + std::to_string(added) + "_" + nl.instances[v.instance].name;
        inst.cell = dc;
        inst.pin_net.assign(dc->pins.size(), -1);
        inst.pin_net[dpin] = v.net;
        nl.instances.push_back(inst);
        FpComponent c;
        c.instance = static_cast<int>(nl.instances.size()) - 1;
        c.macro = dm;
        c.placed = true;
        c.x = px;
        c.y = py;
        c.orient = po;
        fp.components.push_back(c);
        added++;
    }
    return added;
}
