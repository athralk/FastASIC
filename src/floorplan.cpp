// Floorplan: die/core sizing, rows, tracks, I/O pins, macro placement and the power grid
#include "../include/floorplan.hpp"
#include <algorithm>
#include <cmath>
#include <fstream>
#include <limits>
#include <map>
#include <sstream>
#include <stdexcept>

const char* orientName(Orient o) {
    switch (o) {
    case Orient::N: return "N";
    case Orient::S: return "S";
    case Orient::FN: return "FN";
    case Orient::FS: return "FS";
    }
    return "N";
}

namespace {

Dbu roundUp(Dbu v, Dbu grid) { return grid <= 0 ? v : ((v + grid - 1) / grid) * grid; }
Dbu roundDown(Dbu v, Dbu grid) { return grid <= 0 ? v : (v / grid) * grid; }
// Nearest point of the grid origin + k * step
Dbu snapNearest(Dbu v, Dbu origin, Dbu step) {
    if (step <= 0) return v;
    double k = std::round(static_cast<double>(v - origin) / step);
    return origin + static_cast<Dbu>(k) * step;
}

struct Interval {
    Dbu lo, hi;
};

// [lo, hi] minus the blocked intervals
std::vector<Interval> subtract(Dbu lo, Dbu hi, std::vector<Interval> blocked) {
    std::sort(blocked.begin(), blocked.end(), [](const Interval& a, const Interval& b) { return a.lo < b.lo; });
    std::vector<Interval> out;
    Dbu cur = lo;
    for (const Interval& b : blocked) {
        if (b.hi <= cur) continue;
        if (b.lo >= hi) break;
        if (b.lo > cur) out.push_back({cur, b.lo});
        cur = std::max(cur, b.hi);
    }
    if (cur < hi) out.push_back({cur, hi});
    return out;
}

std::vector<Interval> merge(std::vector<Interval> v) {
    std::sort(v.begin(), v.end(), [](const Interval& a, const Interval& b) { return a.lo < b.lo; });
    std::vector<Interval> out;
    for (const Interval& i : v) {
        if (!out.empty() && i.lo <= out.back().hi) out.back().hi = std::max(out.back().hi, i.hi);
        else out.push_back(i);
    }
    return out;
}

// A via filling a w x h overlap: metal pads on every metal layer from `lower` to `upper` and an
// array of cuts on each cut layer, kept inside the enclosure rules. Returns false if no cut fits.
bool makeViaStack(const Lef& lef, int lower, int upper, Dbu w, Dbu h, const std::string& name, FpVia& via) {
    via.name = name;
    via.shapes.clear();
    Rect pad{-w / 2, -h / 2, w - w / 2, h - h / 2};
    for (int i = lower; i <= upper; ++i) {
        const LefLayer& L = lef.layers[i];
        if (L.type == LayerType::ROUTING) {
            via.shapes.push_back({i, pad});
            continue;
        }
        if (L.type != LayerType::CUT) continue;
        Dbu c = L.width, s = L.spacing;
        if (c <= 0) return false;
        Dbu m = std::max({L.enclosure_below[0], L.enclosure_below[1], L.enclosure_above[0], L.enclosure_above[1]});
        Dbu nx = (w - 2 * m + s) / (c + s), ny = (h - 2 * m + s) / (c + s);
        if (nx >= 2 && ny >= 2 && L.adj_cut_spacing > s) {
            // A 2D array has cuts with >=3 neighbours; respect ADJACENTCUTS spacing.
            s = L.adj_cut_spacing;
            nx = (w - 2 * m + s) / (c + s);
            ny = (h - 2 * m + s) / (c + s);
        }
        if (nx < 1 || ny < 1) return false;
        Dbu span_x = nx * c + (nx - 1) * s, span_y = ny * c + (ny - 1) * s;
        Dbu x0 = roundDown(-span_x / 2, lef.manufacturing_grid), y0 = roundDown(-span_y / 2, lef.manufacturing_grid);
        for (Dbu iy = 0; iy < ny; ++iy) {
            for (Dbu ix = 0; ix < nx; ++ix) {
                Dbu x = x0 + ix * (c + s), y = y0 + iy * (c + s);
                via.shapes.push_back({i, {x, y, x + c, y + c}});
            }
        }
    }
    return true;
}

Rect orientMacroRect(Orient o, Dbu w, Dbu h, Rect r) {
    if (o == Orient::FS || o == Orient::S) { Dbu a = h - r.y1, b = h - r.y0; r.y0 = a; r.y1 = b; }
    if (o == Orient::FN || o == Orient::S) { Dbu a = w - r.x1, b = w - r.x0; r.x0 = a; r.x1 = b; }
    return r;
}

struct TrackSpec {
    std::string layer;
    bool x;
    double offset, pitch;
};

std::vector<TrackSpec> readTracksFile(const std::string& path) {
    std::ifstream in(path);
    if (!in) throw std::runtime_error("cannot open tracks file " + path);
    std::vector<TrackSpec> out;
    std::string line;
    while (std::getline(in, line)) {
        std::istringstream ss(line);
        TrackSpec t;
        std::string dir;
        if (!(ss >> t.layer >> dir >> t.offset >> t.pitch)) continue;
        t.x = dir == "X" || dir == "x";
        out.push_back(t);
    }
    return out;
}

// The digital TT template has one unrotated rectangular port per signal, with an
// empty special net for each supply. Reject other pin formats rather than moving them.
void readTileInterface(const std::string& path, Floorplan& fp, const CellNetlist& nl, const Lef& lef) {
    std::ifstream in(path);
    if (!in) throw std::runtime_error("cannot open tile template " + path);
    auto expect = [&](const std::string& want) {
        std::string got;
        if (!(in >> got) || got != want)
            throw std::runtime_error(path + ": expected " + want + ", got " + got);
    };
    auto point = [&]() {
        Dbu x, y;
        expect("(");
        if (!(in >> x >> y)) throw std::runtime_error(path + ": malformed coordinates");
        expect(")");
        return std::make_pair(x, y);
    };
    std::map<std::string, int> bits;
    for (size_t i = 0; i < nl.port_bits.size(); ++i) bits.emplace(nl.port_bits[i].name, i);
    bool units = false, supplies[2] = {};
    std::string key;
    while (in >> key) {
        if (key == "UNITS") {
            expect("DISTANCE"); expect("MICRONS"); expect(std::to_string(lef.dbu)); expect(";");
            units = true;
        } else if (key == "DIEAREA") {
            auto [x0, y0] = point();
            auto [x1, y1] = point();
            expect(";");
            if (x0 || y0 || x1 <= 0 || y1 <= 0) throw std::runtime_error(path + ": unsupported die outline");
            fp.die = {x0, y0, x1, y1};
        } else if (key == "PINS") {
            expect(std::to_string(bits.size())); expect(";");
            while (!bits.empty()) {
                std::string name, layer, placement;
                expect("-"); in >> name;
                auto bit = bits.find(name);
                if (bit == bits.end()) throw std::runtime_error(path + ": unexpected pin " + name);
                FpPin p;
                p.port_bit = bit->second;
                expect("+"); expect("NET"); expect(name); expect("+"); expect("DIRECTION");
                expect(nl.port_bits[p.port_bit].is_input ? "INPUT" : "OUTPUT");
                expect("+"); expect("USE"); expect("SIGNAL"); expect("+"); expect("PORT");
                expect("+"); expect("LAYER"); in >> layer;
                p.layer = lef.layerIndex(layer);
                if (p.layer < 0) throw std::runtime_error(path + ": unknown pin layer " + layer);
                auto [x0, y0] = point();
                auto [x1, y1] = point();
                if (x1 <= x0 || y1 <= y0) throw std::runtime_error(path + ": empty pin " + name);
                p.shape = {x0, y0, x1, y1};
                expect("+"); in >> placement;
                if (placement != "PLACED" && placement != "FIXED") throw std::runtime_error(path + ": unplaced pin " + name);
                std::tie(p.x, p.y) = point();
                expect("N"); expect(";");
                if (p.y + y1 == fp.die.y1) p.side = 'T';
                else if (p.y + y0 == fp.die.y0) p.side = 'B';
                else if (p.x + x1 == fp.die.x1) p.side = 'R';
                else if (p.x + x0 == fp.die.x0) p.side = 'L';
                else throw std::runtime_error(path + ": expected a tile-edge pin for " + name);
                fp.pins.push_back(p);
                bits.erase(bit);
            }
            expect("END"); expect("PINS");
        } else if (key == "SPECIALNETS") {
            expect("2"); expect(";");
            for (int k = 0; k < 2; ++k) {
                std::string name, use;
                expect("-"); in >> name; expect("+"); expect("USE"); in >> use; expect(";");
                int net = use == "POWER" ? 0 : 1;
                if ((use != "POWER" && use != "GROUND") || supplies[net]) throw std::runtime_error(path + ": invalid supplies");
                fp.supplies[net] = name;
                supplies[net] = true;
            }
            expect("END"); expect("SPECIALNETS");
        } else {
            std::string rest;
            std::getline(in, rest);
        }
    }
    if (!units || !bits.empty() || !supplies[0] || !supplies[1] || fp.supplies[0] == fp.supplies[1] || fp.die.width() <= 0)
        throw std::runtime_error(path + ": incomplete tile interface");
}

} // namespace

int insertTieCells(CellNetlist& nl, const Library& lib, const std::string& tie_lo, const std::string& tie_hi) {
    const LibCell* cells[2] = {lib.find(tie_lo), lib.find(tie_hi)};
    int added = 0;
    auto tie = [&](int value) {
        const LibCell* cell = cells[value];
        if (!cell || cell->outputPin() < 0) throw std::runtime_error("tie cell " + (value ? tie_hi : tie_lo) + " not found in the LEF");
        std::string base = value ? "tie_hi_" : "tie_lo_";
        int net = nl.addNet(base + "net" + std::to_string(added));
        CellNetlist::Instance inst;
        inst.name = base + std::to_string(added);
        inst.cell = cell;
        inst.pin_net.assign(cell->pins.size(), -1);
        inst.pin_net[cell->outputPin()] = net;
        nl.instances.push_back(inst);
        added++;
        return net;
    };
    size_t original = nl.instances.size();
    for (size_t i = 0; i < original; ++i) {
        for (size_t k = 0; k < nl.instances[i].pin_net.size(); ++k) {
            int n = nl.instances[i].pin_net[k];
            if (n != CellNetlist::kConst0 && n != CellNetlist::kConst1) continue;
            if (nl.instances[i].cell->pins[k].dir == PinDir::OUTPUT) continue;
            int net = tie(n == CellNetlist::kConst1);
            nl.instances[i].pin_net[k] = net;
        }
    }
    for (auto& pb : nl.port_bits) {
        if (pb.is_input) continue;
        if (pb.net == CellNetlist::kConst0 || pb.net == CellNetlist::kConst1) pb.net = tie(pb.net == CellNetlist::kConst1);
    }
    return added;
}

Floorplan buildFloorplan(const CellNetlist& nl, const Lef& lef, const FloorplanOptions& opt) {
    Floorplan fp;
    fp.design = nl.name;
    fp.dbu = lef.dbu;
    fp.site = lef.findSite(opt.site);
    if (!fp.site) throw std::runtime_error("site " + opt.site + " is not in the LEF");
    const Dbu sw = fp.site->width, sh = fp.site->height, grid = lef.manufacturing_grid;
    auto um = [&](double v) { return lef.toDbu(v); };

    fp.tt_tile = !opt.tt_template.empty();
    if (fp.tt_tile) readTileInterface(opt.tt_template, fp, nl, lef);

    // Components and areas
    std::vector<int> macro_instances;
    for (size_t i = 0; i < nl.instances.size(); ++i) {
        const auto& inst = nl.instances[i];
        const LefMacro* m = lef.findMacro(inst.cell->name);
        if (!m) throw std::runtime_error("cell " + inst.cell->name + " (instance " + inst.name + ") has no LEF macro");
        FpComponent c;
        c.instance = static_cast<int>(i);
        c.macro = m;
        double a = lef.toMicrons(m->width) * lef.toMicrons(m->height);
        if (m->cls == MacroClass::BLOCK) {
            fp.macro_area += a;
            macro_instances.push_back(static_cast<int>(i));
        } else {
            fp.cell_area += a;
        }
        fp.components.push_back(c);
    }

    // y grid for the core origin: the rail layer's track pitch, so rows sit on its tracks
    Dbu ygrid = sh;
    if (const LefLayer* rail = lef.findLayer(opt.rail_layer)) {
        if (rail->prefPitch() > 0 && sh % rail->prefPitch() == 0) ygrid = rail->prefPitch();
    }
    const Dbu halo = um(opt.macro_halo);
    const Dbu margin = um(opt.core_margin);

    // Minimum height of a band of rows next to a macro: room for a VDD + VSS pair of top straps
    const Dbu strip = opt.pdn ? roundUp(2 * um(opt.top_width) + um(2.0) + um(opt.rail_width), sh) : sh;
    // A column of rows is kept beside the macro shelves. The rows then surround the macros (OpenROAD
    // takes the rows' outline as the core), and power straps run past the macros, keeping the grid
    // above and below them one connected net.
    const Dbu column = macro_instances.empty() ? 0 : roundUp(um(20.0), sw);

    // Macro shelves: packed left to right from the top of the core, a new shelf when one is full
    auto packMacros = [&](const std::vector<int>& indices, Dbu core_w, std::vector<std::pair<Dbu, Dbu>>* at) {
        Dbu x = 0, shelf_y = 0, shelf_h = 0;
        for (int idx : indices) {
            const LefMacro* m = fp.components[idx].macro;
            Dbu fw = m->width + 2 * halo, fh = m->height + 2 * halo;
            if (x > 0 && x + fw > core_w) {
                shelf_y += shelf_h;
                x = 0;
                shelf_h = 0;
            }
            if (at) at->push_back({x + halo, shelf_y + halo + m->height});   // left, top measured down from shelf top
            x += fw;
            shelf_h = std::max(shelf_h, fh);
        }
        return shelf_y + shelf_h;
    };

    // Match explicit macro placements to netlist macro instances up front
    std::map<std::string, int> macro_by_name;
    for (int idx : macro_instances) macro_by_name[nl.instances[idx].name] = idx;
    std::map<int, MacroPlacement> explicit_macros;
    for (const MacroPlacement& mp : opt.macro_placements) {
        auto it = macro_by_name.find(mp.instance);
        if (it == macro_by_name.end()) throw std::runtime_error("macro placement for unknown block instance '" + mp.instance + "'");
        if (!explicit_macros.emplace(it->second, mp).second)
            throw std::runtime_error("duplicate macro placement for '" + mp.instance + "'");
    }
    std::vector<int> auto_macros;
    for (int idx : macro_instances) if (!explicit_macros.count(idx)) auto_macros.push_back(idx);

    Dbu core_w, core_h;
    if (fp.tt_tile || (opt.die_width > 0 && opt.die_height > 0)) {
        if (!fp.tt_tile) fp.die = {0, 0, roundDown(um(opt.die_width), grid), roundDown(um(opt.die_height), grid)};
        else if ((opt.die_width && um(opt.die_width) != fp.die.width()) || (opt.die_height && um(opt.die_height) != fp.die.height()))
            throw std::runtime_error("requested die size differs from tile template");
        fp.core.x0 = roundUp(margin, sw);
        fp.core.y0 = roundUp(margin, ygrid);
        core_w = roundDown(fp.die.x1 - margin - fp.core.x0, sw);
        core_h = roundDown(fp.die.y1 - margin - fp.core.y0, sh);
        if (core_w <= 0 || core_h <= 0) throw std::runtime_error("the die is smaller than twice the core margin");
    } else {
        if (opt.utilization <= 0 || opt.utilization > 1) throw std::runtime_error("utilization must be in (0, 1]");
        double halo_um = opt.macro_halo, macro_fp = 0, widest = 0;
        for (int idx : macro_instances) {
            const LefMacro* m = fp.components[idx].macro;
            double w = lef.toMicrons(m->width) + 2 * halo_um, h = lef.toMicrons(m->height) + 2 * halo_um;
            macro_fp += w * h;
            widest = std::max(widest, w);
        }
        double area = fp.cell_area / opt.utilization + macro_fp;
        double w = std::sqrt(area / opt.aspect);
        w = std::max(w, widest + lef.toMicrons(column));
        double h = area / w;
        // Never smaller than the I/O pins need (each group spread over two edges, every other
        // track of the coarser pin layer) nor than a few rows of cells
        size_t n_in = 0, n_out = 0;
        for (const auto& pb : nl.port_bits) (pb.is_input ? n_in : n_out)++;
        Dbu pin_pitch = 0;
        for (const std::string& name : {opt.pin_hlayer, opt.pin_vlayer}) {
            if (const LefLayer* L = lef.findLayer(name)) pin_pitch = std::max(pin_pitch, L->prefPitch());
        }
        Dbu min_side = std::max<Dbu>(um(10.0), static_cast<Dbu>((std::max(n_in, n_out) + 1) / 2 + 2) * 2 * pin_pitch);
        core_w = roundUp(std::max(um(w), min_side), sw);
        core_h = roundUp(std::max(um(h), min_side), sh);
        // Room for the macro shelves plus at least two rows of cells
        Dbu shelves = packMacros(auto_macros, core_w - column, nullptr);
        if (!auto_macros.empty() && shelves + strip > core_h) core_h = roundUp(shelves + strip, sh);
        if (core_h < 2 * sh) core_h = 2 * sh;
        fp.core.x0 = roundUp(margin, sw);
        fp.core.y0 = roundUp(margin, ygrid);
        fp.die = {0, 0, roundUp(fp.core.x0 + core_w + margin, grid), roundUp(fp.core.y0 + core_h + margin, grid)};
    }
    fp.core.x1 = fp.core.x0 + core_w;
    fp.core.y1 = fp.core.y0 + core_h;

    // Macros: explicit placements first, then auto-packed shelves for any remaining macros
    {
        for (const auto& [idx, mp] : explicit_macros) {
            FpComponent& c = fp.components[idx];
            Dbu x = snapNearest(um(mp.x), 0, grid);
            Dbu y = snapNearest(um(mp.y), 0, grid);
            Rect ra{x, y, x + c.macro->width, y + c.macro->height};
            if (!fp.core.contains(ra))
                throw std::runtime_error("macro " + nl.instances[c.instance].name + " placed outside the core");
            c.x = x;
            c.y = y;
            c.placed = c.fixed = true;
            c.orient = mp.orient;
            Rect b{x - halo, y - halo, x + c.macro->width + halo, y + c.macro->height + halo};
            b.x0 = std::max(b.x0, fp.core.x0); b.y0 = std::max(b.y0, fp.core.y0);
            b.x1 = std::min(b.x1, fp.core.x1); b.y1 = std::min(b.y1, fp.core.y1);
            fp.macro_blockages.push_back(b);
        }
        if (!auto_macros.empty()) {
            // In TT tile mode (no TopMetal1), leave a top row band above auto-packed macros so
            // horizontal Metal3 supply straps can catch top-edge VDDARRAY!/VSS! fingers clear of
            // top-edge Metal4 signal pins.
            Dbu tt_top_band = fp.tt_tile ? roundUp(std::max(um(18.0), 2 * um(opt.m3_strap_width) + um(8.0)), sh) : 0;
            std::vector<std::pair<Dbu, Dbu>> at;
            Dbu shelves = packMacros(auto_macros, core_w - column, &at);
            if (shelves + tt_top_band > core_h) throw std::runtime_error("the macros do not fit in the core");
            for (size_t k = 0; k < auto_macros.size(); ++k) {
                FpComponent& c = fp.components[auto_macros[k]];
                Dbu x = fp.core.x0 + roundUp(at[k].first, sw);
                Dbu top = fp.core.y1 - tt_top_band - at[k].second;
                Dbu y = fp.core.y0 + roundDown(top - fp.core.y0, sh);
                if (x + c.macro->width > fp.core.x1 || y < fp.core.y0)
                    throw std::runtime_error("macro " + nl.instances[c.instance].name + " does not fit in the core");
                c.x = x;
                c.y = y;
                c.placed = c.fixed = true;
                c.orient = Orient::N;
                Rect b{x - halo, y - halo, x + c.macro->width + halo, y + c.macro->height + halo};
                b.x0 = std::max(b.x0, fp.core.x0); b.y0 = std::max(b.y0, fp.core.y0);
                b.x1 = std::min(b.x1, fp.core.x1); b.y1 = std::min(b.y1, fp.core.y1);
                fp.macro_blockages.push_back(b);
            }
        }
    }

    // Rows, alternately N and FS (flipped rows share their power rails), cut around macros
    int nrows = static_cast<int>(core_h / sh);
    for (int r = 0; r < nrows; ++r) {
        Dbu y = fp.core.y0 + r * sh;
        std::vector<Interval> blocked;
        for (const Rect& b : fp.macro_blockages) {
            if (b.y0 < y + sh && y < b.y1) blocked.push_back({b.x0, b.x1});
        }
        int seg = 0;
        for (const Interval& iv : subtract(fp.core.x0, fp.core.x1, blocked)) {
            Dbu x0 = fp.core.x0 + roundUp(iv.lo - fp.core.x0, sw);
            Dbu x1 = fp.core.x0 + roundDown(iv.hi - fp.core.x0, sw);
            if (x1 - x0 < sw) continue;
            FpRow row;
            row.name = "ROW_" + std::to_string(r) + (seg ? "_" + std::to_string(seg) : "");
            row.x = x0;
            row.y = y;
            row.count = static_cast<int>((x1 - x0) / sw);
            row.orient = r % 2 ? Orient::FS : Orient::N;
            fp.rows.push_back(row);
            seg++;
        }
    }

    // Routing tracks over the whole die
    std::vector<TrackSpec> specs;
    if (!opt.tracks_file.empty()) specs = readTracksFile(opt.tracks_file);
    else {
        for (int li : lef.routingLayers()) {
            const LefLayer& L = lef.layers[li];
            specs.push_back({L.name, true, lef.toMicrons(L.offset_x), lef.toMicrons(L.prefPitch())});
            specs.push_back({L.name, false, lef.toMicrons(L.offset_y), lef.toMicrons(L.prefPitch())});
        }
    }
    for (const TrackSpec& s : specs) {
        int li = lef.layerIndex(s.layer);
        if (li < 0) throw std::runtime_error("tracks for unknown layer " + s.layer);
        FpTracks t;
        t.layer = li;
        t.x = s.x;
        t.step = um(s.pitch);
        Dbu lo = s.x ? fp.die.x0 : fp.die.y0, hi = s.x ? fp.die.x1 : fp.die.y1;
        t.start = lo + um(s.offset);
        if (t.step <= 0 || t.start > hi) continue;
        t.count = static_cast<int>((hi - t.start) / t.step) + 1;
        fp.tracks.push_back(t);
    }

    // I/O pins on the die edge: inputs on the left and bottom, outputs on the right and top,
    // each on a routing track of the edge's pin layer, spread evenly
    if (!fp.tt_tile) {
        int hl = lef.layerIndex(opt.pin_hlayer), vl = lef.layerIndex(opt.pin_vlayer);
        if (hl < 0 || vl < 0) throw std::runtime_error("pin layers " + opt.pin_hlayer + "/" + opt.pin_vlayer + " are not in the LEF");
        auto slots = [&](int layer, bool x_tracks, Dbu lo, Dbu hi) {
            std::vector<Dbu> out;
            for (const FpTracks& t : fp.tracks) {
                if (t.layer != layer || t.x != x_tracks) continue;
                for (int k = 0; k < t.count; ++k) {
                    Dbu p = t.start + k * t.step;
                    if (p >= lo && p <= hi) out.push_back(p);
                }
            }
            std::sort(out.begin(), out.end());
            out.erase(std::unique(out.begin(), out.end()), out.end());
            return out;
        };
        // Keep pins off the die corners: within the core span on each edge
        std::vector<Dbu> lr = slots(hl, false, fp.core.y0, fp.core.y1);
        std::vector<Dbu> bt = slots(vl, true, fp.core.x0, fp.core.x1);
        std::vector<int> inputs, outputs;
        for (size_t i = 0; i < nl.port_bits.size(); ++i) (nl.port_bits[i].is_input ? inputs : outputs).push_back(static_cast<int>(i));
        auto pinShape = [&](int layer, char side) {
            const LefLayer& L = lef.layers[layer];
            Dbu w = roundUp(L.width, 2 * grid);
            Dbu len = std::max(um(1.0), roundUp(static_cast<Dbu>(std::ceil(L.min_area * lef.dbu * lef.dbu / std::max<Dbu>(w, 1))), grid));
            switch (side) {
            case 'L': return Rect{0, -w / 2, len, w / 2};
            case 'R': return Rect{-len, -w / 2, 0, w / 2};
            case 'B': return Rect{-w / 2, 0, w / 2, len};
            default: return Rect{-w / 2, -len, w / 2, 0};
            }
        };
        // Places `bits` on one edge; every other track when there is room, else every track
        auto place = [&](const std::vector<int>& bits, char side) {
            if (bits.empty()) return;
            const std::vector<Dbu>& all = side == 'L' || side == 'R' ? lr : bt;
            std::vector<Dbu> s;
            for (size_t k = 0; k < all.size(); k += 2) s.push_back(all[k]);
            if (s.size() < bits.size()) s = all;
            if (s.size() < bits.size())
                throw std::runtime_error("not enough room for " + std::to_string(bits.size()) + " pins on one die edge; use a larger die or a lower utilization");
            int layer = side == 'L' || side == 'R' ? hl : vl;
            for (size_t k = 0; k < bits.size(); ++k) {
                size_t slot = static_cast<size_t>((k + 0.5) * s.size() / bits.size());
                FpPin p;
                p.port_bit = bits[k];
                p.layer = layer;
                p.side = side;
                p.shape = pinShape(layer, side);
                if (side == 'L') { p.x = fp.die.x0; p.y = s[slot]; }
                else if (side == 'R') { p.x = fp.die.x1; p.y = s[slot]; }
                else if (side == 'B') { p.x = s[slot]; p.y = fp.die.y0; }
                else { p.x = s[slot]; p.y = fp.die.y1; }
                fp.pins.push_back(p);
            }
        };
        // Split each group over its two edges in proportion to the slots there
        auto split = [&](const std::vector<int>& bits, char a, char b) {
            size_t ca = (a == 'L' || a == 'R' ? lr : bt).size(), cb = (b == 'L' || b == 'R' ? lr : bt).size();
            size_t na = ca + cb ? (bits.size() * ca + (ca + cb) / 2) / (ca + cb) : bits.size();
            na = std::min(na, bits.size());
            place(std::vector<int>(bits.begin(), bits.begin() + na), a);
            place(std::vector<int>(bits.begin() + na, bits.end()), b);
        };
        split(inputs, 'L', 'B');
        split(outputs, 'R', 'T');
    }

    // Power grid: Metal1 rails along every row boundary, vertical Metal4 straps, horizontal top
    // straps (TopMetal1 by default, or Metal3 in Metal4-only Tiny Tapeout tiles with macros),
    // via stacks where the same net crosses, and macro power pin connections.
    if (opt.pdn) {
        int rl = lef.layerIndex(opt.rail_layer), sl = lef.layerIndex(opt.strap_layer), tl = fp.tt_tile ? sl : lef.layerIndex(opt.top_layer);
        if (rl < 0 || sl < 0 || tl < 0 || !(rl < sl && (fp.tt_tile || sl < tl))) {
            if (fp.tt_tile) throw std::runtime_error("the Metal4 tile power grid requires the Metal1 and Metal4 routing layers");
            fp.notes.push_back("power grid skipped: layers " + opt.rail_layer + " < " + opt.strap_layer + " < " + opt.top_layer + " not found in the LEF");
        } else {
            const Dbu rw = roundUp(um(opt.rail_width), 2 * grid), stw = roundUp(um(opt.strap_width), 2 * grid), tw = roundUp(um(opt.top_width), 2 * grid);
            const bool tt_macro_pdn = fp.tt_tile && !macro_instances.empty();
            // Horizontal mesh layer below sl for Metal4-only TT tiles with macros (Metal3 in IHP)
            int ml = -1;
            if (tt_macro_pdn) {
                for (int i = sl - 1; i > rl; --i) {
                    if (lef.layers[i].type == LayerType::ROUTING && lef.layers[i].horizontal) { ml = i; break; }
                }
                if (ml < 0) throw std::runtime_error("the Metal4 tile macro power grid requires a horizontal routing layer (Metal3) below " + opt.strap_layer);
            }
            // Rails: boundary k is VSS when even (N rows have VSS at the bottom), VDD when odd
            struct Rail { int net; Dbu y; Interval x; };
            std::vector<Rail> rails;
            for (int k = 0; k <= nrows; ++k) {
                Dbu y = fp.core.y0 + k * sh;
                std::vector<Interval> xs;
                for (const FpRow& r : fp.rows) {
                    if (r.y == y || r.y + sh == y) xs.push_back({r.x, r.x + r.count * sw});
                }
                for (const Interval& iv : merge(xs)) rails.push_back({k % 2 ? 0 : 1, y, iv});
            }
            for (const Rail& r : rails) {
                FpSpecialWire w;
                w.net = r.net; w.layer = rl; w.width = rw; w.followpin = true;
                w.x0 = r.x.lo; w.x1 = r.x.hi; w.y0 = w.y1 = r.y;
                fp.special.push_back(w);
            }
            const LefLayer& SL = lef.layers[sl];
            const LefLayer& TL = lef.layers[tl];
            // Wide-wire spacing: the largest entry of the spacing table
            Dbu strap_gap = SL.spacing;
            for (const auto& row : SL.table) for (Dbu v : row) strap_gap = std::max(strap_gap, v);
            const Dbu top_gap = std::max(TL.spacing, grid);
            Dbu pitch = std::min(um(opt.strap_pitch), core_w);
            if (pitch <= 0) throw std::runtime_error("power strap pitch must be positive");

            // Keepouts around top-level signal pins on the strap layer (e.g. TT Metal4 edge pins)
            std::vector<Rect> pin_sl_keepout;
            for (const FpPin& p : fp.pins) {
                if (p.layer != sl) continue;
                pin_sl_keepout.push_back({p.x + p.shape.x0 - strap_gap, p.y + p.shape.y0 - strap_gap,
                                          p.x + p.shape.x1 + strap_gap, p.y + p.shape.y1 + strap_gap});
            }

            // Via definitions, one cut layer each (a stack is several vias at one point, as
            // OpenROAD's pdngen writes them), deduplicated by layer and size
            std::map<std::tuple<int, Dbu, Dbu>, int> via_ids;
            auto singleVia = [&](int lower, int upper, Dbu w, Dbu h) {
                auto key = std::make_tuple(lower, w, h);
                auto it = via_ids.find(key);
                if (it != via_ids.end()) return it->second;
                FpVia v;
                std::string name = "pdn_" + lef.layers[lower].name + "_" + lef.layers[upper].name + "_" + std::to_string(w) + "x" + std::to_string(h);
                int id = -1;
                if (makeViaStack(lef, lower, upper, w, h, name, v)) {
                    id = static_cast<int>(fp.vias.size());
                    fp.vias.push_back(v);
                }
                via_ids[key] = id;
                return id;
            };
            auto viaFor = [&](int lower, int upper, Dbu w, Dbu h) {
                std::vector<std::pair<int, int>> stack;
                int below = lower;
                for (int i = lower + 1; i <= upper; ++i) {
                    if (lef.layers[i].type != LayerType::ROUTING) continue;
                    int id = singleVia(below, i, w, h);
                    if (id < 0) return std::vector<std::pair<int, int>>{};
                    stack.push_back({id, below});
                    below = i;
                }
                return stack;
            };
            auto addVia = [&](int net, const std::vector<std::pair<int, int>>& stack, Dbu x, Dbu y) {
                for (auto [id, lower] : stack) {
                    FpSpecialWire w;
                    w.net = net; w.layer = lower; w.via = id; w.x0 = w.x1 = x; w.y0 = w.y1 = y;
                    fp.special.push_back(w);
                }
            };

            struct M3Strap { int net; Dbu y; Interval x; bool used_by_macro = false; };
            std::vector<M3Strap> m3_straps;
            std::vector<Rect> finger_sl_keepout;
            Dbu m3w = 0, m3_gap = 0;
            int missing = 0, macro_vias = 0;

            if (tt_macro_pdn) {
                const LefLayer& ML = lef.layers[ml];
                m3w = roundUp(um(opt.m3_strap_width), 2 * grid);
                m3_gap = ML.spacing;
                for (const auto& row : ML.table) for (Dbu v : row) m3_gap = std::max(m3_gap, v);

                // Place every horizontal Metal3 strap at a row centre, keeping > wide spacing
                // from the Metal1..Metal4 rail via stacks at row boundaries.
                auto rowMidY = [&](int r) {
                    Dbu mid = fp.core.y0 + r * sh + sh / 2;
                    Dbu y = snapNearest(mid, fp.die.y0 + ML.offset_y, ML.prefPitch());
                    Dbu lo_ok = fp.core.y0 + r * sh + rw / 2 + m3_gap + m3w / 2;
                    Dbu hi_ok = fp.core.y0 + (r + 1) * sh - rw / 2 - m3_gap - m3w / 2;
                    if (y < lo_ok || y > hi_ok) y = snapNearest(mid, 0, grid);
                    return y;
                };
                auto freeM3Spans = [&](Dbu y) {
                    std::vector<Interval> blocked;
                    for (int idx : macro_instances) {
                        const FpComponent& c = fp.components[idx];
                        if (c.y - m3_gap < y + m3w / 2 && y - m3w / 2 < c.y + c.macro->height + m3_gap)
                            blocked.push_back({c.x - m3_gap, c.x + c.macro->width + m3_gap});
                    }
                    for (const FpPin& p : fp.pins) {
                        if (p.layer != ml) continue;
                        if (p.y + p.shape.y0 - m3_gap < y + m3w / 2 && y - m3w / 2 < p.y + p.shape.y1 + m3_gap)
                            blocked.push_back({p.x + p.shape.x0 - m3_gap, p.x + p.shape.x1 + m3_gap});
                    }
                    return subtract(fp.core.x0, fp.core.x1, blocked);
                };
                auto m3Clashes = [&](Dbu y, const Interval& iv) {
                    for (const M3Strap& s : m3_straps) {
                        if (std::llabs(s.y - y) < m3w + m3_gap && s.x.lo - m3_gap < iv.hi && iv.lo < s.x.hi + m3_gap) return true;
                    }
                    return false;
                };
                auto addM3Row = [&](int net, Dbu y) {
                    bool added = false;
                    for (const Interval& iv : freeM3Spans(y)) {
                        if (iv.hi - iv.lo < stw || m3Clashes(y, iv)) continue;
                        m3_straps.push_back({net, y, iv});
                        added = true;
                    }
                    return added;
                };
                // Checks that a vertical Metal4 corridor from y0..y1 over [x0, x1] hits no other macro or Metal4 pin
                auto corridorClear = [&](int skip_idx, Dbu x0, Dbu x1, Dbu y0, Dbu y1) {
                    Rect box{x0 - strap_gap, y0, x1 + strap_gap, y1};
                    for (int idx : macro_instances) {
                        if (idx == skip_idx) continue;
                        const FpComponent& o = fp.components[idx];
                        if (box.overlaps({o.x, o.y, o.x + o.macro->width, o.y + o.macro->height})) return false;
                    }
                    for (const Rect& k : pin_sl_keepout) {
                        if (Rect{x0, y0, x1, y1}.overlaps(k)) return false;
                    }
                    return true;
                };
                // 1. Ensure each macro has horizontal Metal3 VPWR & VGND straps in its adjacent top
                // and bottom channels so every VDD!, VDDARRAY!, and VSS! finger can extend onto them.
                for (int idx : macro_instances) {
                    const FpComponent& c = fp.components[idx];
                    bool need[2][2] = {};   // [edge: 0 bot, 1 top][net: 0 VPWR, 1 VGND]
                    Dbu fx0[2][2], fx1[2][2];
                    for (int e = 0; e < 2; ++e) for (int n = 0; n < 2; ++n) { fx0[e][n] = c.x + c.macro->width; fx1[e][n] = c.x; }
                    for (const LefPin& p : c.macro->pins) {
                        if (!p.isSupply()) continue;
                        int net = p.use == PinUse::POWER ? 0 : 1;
                        for (const LefShape& s : p.shapes) {
                            if (s.layer != sl) continue;
                            Rect r = orientMacroRect(c.orient, c.macro->width, c.macro->height, s.rect);
                            r.x0 += c.x; r.x1 += c.x; r.y0 += c.y; r.y1 += c.y;
                            if (r.y0 <= c.y + grid) {
                                need[0][net] = true;
                                fx0[0][net] = std::min(fx0[0][net], r.x0);
                                fx1[0][net] = std::max(fx1[0][net], r.x1);
                            }
                            if (r.y1 >= c.y + c.macro->height - grid) {
                                need[1][net] = true;
                                fx0[1][net] = std::min(fx0[1][net], r.x0);
                                fx1[1][net] = std::max(fx1[1][net], r.x1);
                            }
                        }
                    }
                    Dbu bot = c.y, top = c.y + c.macro->height;
                    auto hasChannelM3 = [&](int edge, int net) {
                        for (const M3Strap& s : m3_straps) {
                            if (s.net != net || s.x.lo > fx0[edge][net] || s.x.hi < fx1[edge][net]) continue;
                            Dbu dist = edge == 0 ? (bot - s.y) : (s.y - top);
                            if (dist < m3w / 2 + m3_gap || dist > um(35.0)) continue;
                            Dbu y0 = edge == 0 ? s.y - m3w / 2 : top + grid;
                            Dbu y1 = edge == 0 ? bot - grid : s.y + m3w / 2;
                            if (corridorClear(idx, fx0[edge][net], fx1[edge][net], y0, y1)) return true;
                        }
                        return false;
                    };
                    for (int edge = 0; edge < 2; ++edge) {
                        for (int net = 0; net < 2; ++net) {
                            if (!need[edge][net] || hasChannelM3(edge, net)) continue;
                            // Below a macro, prefer rows > 6.2 um below the bottom edge so SRAM
                            // Metal2->Metal3 signal pin escapes stay completely unobstructed.
                            std::vector<int> cand_rows;
                            if (edge == 0) {
                                int r_start = std::min(nrows - 1, static_cast<int>((bot - fp.core.y0) / sh));
                                for (int pass = 0; pass < 2; ++pass) {
                                    Dbu keep = pass == 0 ? um(6.2) : (m3_gap + um(0.5));
                                    for (int r = r_start; r >= 0; --r) {
                                        Dbu y = rowMidY(r);
                                        if (y + m3w / 2 > bot - keep) continue;
                                        if (pass == 1 && y + m3w / 2 <= bot - um(6.2)) continue;
                                        cand_rows.push_back(r);
                                    }
                                }
                            } else {
                                int r_start = std::max(0, static_cast<int>((top - fp.core.y0) / sh));
                                for (int r = r_start; r < nrows; ++r) {
                                    Dbu y = rowMidY(r);
                                    if (y - m3w / 2 < top + m3_gap + um(0.5)) continue;
                                    cand_rows.push_back(r);
                                }
                            }
                            for (int r : cand_rows) {
                                Dbu y = rowMidY(r);
                                if (y - m3w / 2 < fp.core.y0 || y + m3w / 2 > fp.core.y1) continue;
                                Dbu y0 = edge == 0 ? y - m3w / 2 : top + grid;
                                Dbu y1 = edge == 0 ? bot - grid : y + m3w / 2;
                                if (!corridorClear(idx, fx0[edge][net], fx1[edge][net], y0, y1)) continue;
                                bool covers = false;
                                for (const Interval& iv : freeM3Spans(y)) {
                                    if (iv.lo <= fx0[edge][net] && fx1[edge][net] <= iv.hi && !m3Clashes(y, iv)) covers = true;
                                }
                                if (covers && addM3Row(net, y)) break;
                            }
                        }
                    }
                }
                // 2. Periodic horizontal Metal3 straps across the core (tie vertical Metal4 segments
                // above and below macros back to the full-height Metal4 supply port stripes).
                int row_step = std::max(2, static_cast<int>(std::round(um(opt.m3_strap_pitch) / static_cast<double>(sh))));
                for (int r = row_step / 4; r < nrows; r += row_step) {
                    addM3Row(0, rowMidY(r));
                    int r2 = r + row_step / 2;
                    if (r2 < nrows) addM3Row(1, rowMidY(r2));
                }
                // 3. Extend every SRAM macro's Metal4 power fingers onto the nearest adjacent Metal3
                // strap of the same net and drop a Metal3->Metal4 via.
                for (int idx : macro_instances) {
                    const FpComponent& c = fp.components[idx];
                    Dbu bot = c.y, top = c.y + c.macro->height;
                    for (const LefPin& p : c.macro->pins) {
                        if (!p.isSupply()) continue;
                        int net = p.use == PinUse::POWER ? 0 : 1;
                        for (const LefShape& s : p.shapes) {
                            if (s.layer != sl) continue;
                            Rect r = orientMacroRect(c.orient, c.macro->width, c.macro->height, s.rect);
                            r.x0 += c.x; r.x1 += c.x; r.y0 += c.y; r.y1 += c.y;
                            Dbu cx = snapNearest((r.x0 + r.x1) / 2, 0, grid);
                            Dbu fw = roundDown(std::min(2 * (cx - r.x0), 2 * (r.x1 - cx)), 2 * grid);
                            if (fw <= 0) fw = roundDown(r.width(), 2 * grid);
                            bool touches_bot = r.y0 <= bot + grid;
                            bool touches_top = r.y1 >= top - grid;
                            int linked = 0;
                            for (int edge = 0; edge < 2; ++edge) {
                                if ((edge == 0 && !touches_bot) || (edge == 1 && !touches_top)) continue;
                                M3Strap* best = nullptr;
                                Dbu best_dist = std::numeric_limits<Dbu>::max();
                                for (M3Strap& ms : m3_straps) {
                                    if (ms.net != net || ms.x.lo > cx - fw / 2 || ms.x.hi < cx + fw / 2) continue;
                                    Dbu dist = edge == 0 ? (bot - ms.y) : (ms.y - top);
                                    if (dist < m3w / 2 + m3_gap || dist >= best_dist) continue;
                                    Dbu y0 = edge == 0 ? ms.y - m3w / 2 : top + grid;
                                    Dbu y1 = edge == 0 ? bot - grid : ms.y + m3w / 2;
                                    if (!corridorClear(idx, cx - fw / 2, cx + fw / 2, y0, y1)) continue;
                                    best = &ms;
                                    best_dist = dist;
                                }
                                if (!best) continue;
                                auto stack = viaFor(ml, sl, fw, m3w);
                                if (stack.empty()) { missing++; continue; }
                                best->used_by_macro = true;
                                Dbu inside = edge == 0 ? std::min(r.y1, bot + um(0.5)) : std::max(r.y0, top - um(0.5));
                                Dbu y_lo = edge == 0 ? best->y - m3w / 2 : inside;
                                Dbu y_hi = edge == 0 ? inside : best->y + m3w / 2;
                                FpSpecialWire ext;
                                ext.net = net; ext.layer = sl; ext.width = fw; ext.port = false;
                                ext.x0 = ext.x1 = cx; ext.y0 = y_lo; ext.y1 = y_hi;
                                fp.special.push_back(ext);
                                addVia(net, stack, cx, best->y);
                                finger_sl_keepout.push_back({cx - fw / 2 - strap_gap, y_lo - strap_gap, cx + fw / 2 + strap_gap, y_hi + strap_gap});
                                macro_vias++;
                                linked++;
                            }
                            if (linked == 0)
                                throw std::runtime_error("cannot connect " + p.name + " finger of macro " + nl.instances[c.instance].name +
                                                         " to a Metal3 supply rail (leave a channel above and below macros)");
                        }
                    }
                }
            }

            // Vertical straps, VDD and VSS interleaved, centred on the strap layer's tracks and cut
            // around the macros (and any Metal4 SRAM finger extensions / edge pins)
            struct Strap { int net; Dbu c; Interval span; };
            std::vector<Strap> straps;
            auto isFullHeight = [&](const Interval& iv) {
                return fp.tt_tile && iv.lo <= um(10.0) && fp.die.y1 - iv.hi <= um(10.0);
            };
            auto freeSpans = [&](Dbu c) {
                std::vector<Interval> blocked;
                for (const Rect& b : fp.macro_blockages) {
                    if (b.x0 < c + stw / 2 && c - stw / 2 < b.x1) blocked.push_back({b.y0, b.y1});
                }
                for (int idx : macro_instances) {
                    const FpComponent& m = fp.components[idx];
                    if (m.x - strap_gap < c + stw / 2 && c - stw / 2 < m.x + m.macro->width + strap_gap)
                        blocked.push_back({m.y - strap_gap, m.y + m.macro->height + strap_gap});
                }
                for (const Rect& f : finger_sl_keepout) {
                    if (f.x0 < c + stw / 2 && c - stw / 2 < f.x1) blocked.push_back({f.y0, f.y1});
                }
                for (const Rect& k : pin_sl_keepout) {
                    if (k.x0 < c + stw / 2 && c - stw / 2 < k.x1) blocked.push_back({k.y0, k.y1});
                }
                // TT supply ports must reach within 10 um of both die edges.
                Dbu lo = fp.core.y0 - rw / 2, hi = fp.core.y1 + rw / 2;
                if (fp.tt_tile) {
                    lo = std::min(lo, um(5.0));
                    hi = std::max(hi, fp.die.y1 - um(5.0));
                }
                return subtract(lo, hi, blocked);
            };
            auto strapClashes = [&](Dbu c, const Interval& iv) {
                for (const Strap& s : straps) {
                    if (std::llabs(s.c - c) < stw + strap_gap && s.span.lo < iv.hi && iv.lo < s.span.hi) return true;
                }
                return false;
            };
            for (Dbu base = fp.core.x0 + pitch / 4; base < fp.core.x1; base += pitch) {
                for (int net = 0; net < 2; ++net) {
                    Dbu c = snapNearest(base + net * (pitch / 2), fp.die.x0 + SL.offset_x, SL.prefPitch());
                    if (c - stw / 2 < fp.core.x0 || c + stw / 2 > fp.core.x1) continue;
                    for (const Interval& iv : freeSpans(c)) {
                        if (iv.hi - iv.lo >= sh && !strapClashes(c, iv)) straps.push_back({net, c, iv});
                    }
                }
            }
            // In TT tile mode, guarantee at least one full-height Metal4 port stripe per supply net.
            if (fp.tt_tile) {
                for (int net = 0; net < 2; ++net) {
                    bool have_full = false;
                    for (const Strap& s : straps) if (s.net == net && isFullHeight(s.span)) have_full = true;
                    if (have_full) continue;
                    Dbu start = snapNearest(fp.core.x0 + stw / 2, fp.die.x0 + SL.offset_x, SL.prefPitch());
                    for (Dbu c = start; c + stw / 2 <= fp.core.x1 && !have_full; c += SL.prefPitch()) {
                        if (c - stw / 2 < fp.core.x0) continue;
                        for (const Interval& iv : freeSpans(c)) {
                            if (isFullHeight(iv) && !strapClashes(c, iv)) {
                                straps.push_back({net, c, iv});
                                have_full = true;
                                break;
                            }
                        }
                    }
                    if (!have_full)
                        throw std::runtime_error("no full-height vertical channel free for " + fp.supplies[net] + " Metal4 supply port");
                }
            }
            auto railHasStrap = [&](const Rail& r) {
                for (const Strap& s : straps) {
                    if (s.net == r.net && s.c - stw / 2 >= r.x.lo && s.c + stw / 2 <= r.x.hi && r.y - rw / 2 >= s.span.lo && r.y + rw / 2 <= s.span.hi) return true;
                }
                return false;
            };
            // Repair: a rail no strap reaches (a narrow row segment beside a macro) gets its own strap
            int unpowered = 0;
            for (const Rail& r : rails) {
                if (railHasStrap(r)) continue;
                bool done = false;
                Dbu mid = snapNearest((r.x.lo + r.x.hi) / 2, fp.die.x0 + SL.offset_x, SL.prefPitch());
                for (int k = 0; k < 64 && !done; ++k) {
                    Dbu c = mid + ((k % 2) ? -1 : 1) * ((k + 1) / 2) * SL.prefPitch();
                    if (c - stw / 2 < r.x.lo || c + stw / 2 > r.x.hi) continue;
                    for (const Interval& iv : freeSpans(c)) {
                        if (r.y - rw / 2 < iv.lo || r.y + rw / 2 > iv.hi) continue;
                        if (!strapClashes(c, iv)) {
                            straps.push_back({r.net, c, iv});
                            done = true;
                        }
                        break;
                    }
                }
                if (!done) unpowered++;
            }
            if (unpowered) fp.notes.push_back(std::to_string(unpowered) + " rail segments have no room for a power strap");

            // In TT macro tiles, repair any segmented vertical Metal4 strap not yet crossed by a
            // same-net horizontal Metal3 strap that also meets a full-height Metal4 supply stripe.
            if (tt_macro_pdn) {
                const LefLayer& ML = lef.layers[ml];
                auto rowMidY = [&](int r) {
                    Dbu mid = fp.core.y0 + r * sh + sh / 2;
                    Dbu y = snapNearest(mid, fp.die.y0 + ML.offset_y, ML.prefPitch());
                    Dbu lo_ok = fp.core.y0 + r * sh + rw / 2 + m3_gap + m3w / 2;
                    Dbu hi_ok = fp.core.y0 + (r + 1) * sh - rw / 2 - m3_gap - m3w / 2;
                    if (y < lo_ok || y > hi_ok) y = snapNearest(mid, 0, grid);
                    return y;
                };
                auto m3CrossesFull = [&](const M3Strap& m) {
                    for (const Strap& s : straps) {
                        if (s.net == m.net && isFullHeight(s.span) && s.c - stw / 2 >= m.x.lo && s.c + stw / 2 <= m.x.hi &&
                            m.y - m3w / 2 >= s.span.lo && m.y + m3w / 2 <= s.span.hi) return true;
                    }
                    return false;
                };
                auto freeM3Spans = [&](Dbu y) {
                    std::vector<Interval> blocked;
                    for (int idx : macro_instances) {
                        const FpComponent& c = fp.components[idx];
                        if (c.y - m3_gap < y + m3w / 2 && y - m3w / 2 < c.y + c.macro->height + m3_gap)
                            blocked.push_back({c.x - m3_gap, c.x + c.macro->width + m3_gap});
                    }
                    for (const FpPin& p : fp.pins) {
                        if (p.layer != ml) continue;
                        if (p.y + p.shape.y0 - m3_gap < y + m3w / 2 && y - m3w / 2 < p.y + p.shape.y1 + m3_gap)
                            blocked.push_back({p.x + p.shape.x0 - m3_gap, p.x + p.shape.x1 + m3_gap});
                    }
                    return subtract(fp.core.x0, fp.core.x1, blocked);
                };
                for (const Strap& s : straps) {
                    if (isFullHeight(s.span)) continue;
                    bool linked = false;
                    for (const M3Strap& m : m3_straps) {
                        if (m.net == s.net && s.c - stw / 2 >= m.x.lo && s.c + stw / 2 <= m.x.hi &&
                            m.y - m3w / 2 >= s.span.lo && m.y + m3w / 2 <= s.span.hi && m3CrossesFull(m)) {
                            linked = true; break;
                        }
                    }
                    if (linked) continue;
                    for (int r = 0; r < nrows && !linked; ++r) {
                        Dbu y = rowMidY(r);
                        if (y - m3w / 2 < std::max(s.span.lo, fp.core.y0) || y + m3w / 2 > std::min(s.span.hi, fp.core.y1)) continue;
                        for (const Interval& iv : freeM3Spans(y)) {
                            if (s.c - stw / 2 < iv.lo || s.c + stw / 2 > iv.hi) continue;
                            bool clash = false;
                            for (const M3Strap& m : m3_straps) {
                                if (std::llabs(m.y - y) < m3w + m3_gap && m.x.lo - m3_gap < iv.hi && iv.lo < m.x.hi + m3_gap) clash = true;
                            }
                            if (clash) continue;
                            M3Strap cand{s.net, y, iv, false};
                            if (!m3CrossesFull(cand)) continue;
                            m3_straps.push_back(cand);
                            linked = true;
                            break;
                        }
                    }
                }
                // Ensure every macro-feeding Metal3 strap reaches a full-height Metal4 supply port,
                // and drop any disconnected side-halo Metal3 stubs that no vertical strap crosses.
                for (M3Strap& m : m3_straps) {
                    if (!m.used_by_macro || m3CrossesFull(m)) continue;
                    Dbu start = snapNearest(std::max(fp.core.x0, m.x.lo) + stw / 2, fp.die.x0 + SL.offset_x, SL.prefPitch());
                    for (Dbu c = start; c + stw / 2 <= std::min(fp.core.x1, m.x.hi); c += SL.prefPitch()) {
                        if (c - stw / 2 < m.x.lo) continue;
                        bool added = false;
                        for (const Interval& iv : freeSpans(c)) {
                            if (isFullHeight(iv) && m.y - m3w / 2 >= iv.lo && m.y + m3w / 2 <= iv.hi && !strapClashes(c, iv)) {
                                straps.push_back({m.net, c, iv});
                                added = true;
                                break;
                            }
                        }
                        if (added) break;
                    }
                }
                std::vector<M3Strap> kept_m3;
                for (const M3Strap& m : m3_straps) {
                    if (!m3CrossesFull(m)) {
                        if (m.used_by_macro)
                            throw std::runtime_error("macro Metal3 supply rail has no connection to a full-height Metal4 supply stripe");
                        continue;
                    }
                    kept_m3.push_back(m);
                }
                m3_straps = std::move(kept_m3);
                for (const M3Strap& m : m3_straps) {
                    FpSpecialWire w;
                    w.net = m.net; w.layer = ml; w.width = m3w;
                    w.x0 = m.x.lo; w.x1 = m.x.hi; w.y0 = w.y1 = m.y;
                    fp.special.push_back(w);
                }
            }

            for (const Strap& s : straps) {
                FpSpecialWire w;
                w.net = s.net; w.layer = sl; w.width = stw;
                w.port = isFullHeight(s.span);
                w.x0 = w.x1 = s.c; w.y0 = s.span.lo; w.y1 = s.span.hi;
                fp.special.push_back(w);
            }
            // Horizontal top straps across the whole core (over the macros too) — non-TT mode only
            Dbu tpitch = std::min(um(opt.top_pitch), core_h);
            if (!fp.tt_tile && tpitch <= 0) throw std::runtime_error("top strap pitch must be positive");
            struct Top { int net; Dbu c; };
            std::vector<Top> tops;
            for (Dbu base = fp.core.y0 + tpitch / 4; !fp.tt_tile && base < fp.core.y1; base += tpitch) {
                for (int net = 0; net < 2; ++net) {
                    Dbu c = roundDown(base + net * (tpitch / 2), grid);
                    if (c - tw / 2 < fp.core.y0 || c + tw / 2 > fp.core.y1) continue;
                    tops.push_back({net, c});
                }
            }
            // Repair: a strap segment no top strap crosses (a short one under a macro) gets one
            int floating = 0;
            if (!fp.tt_tile) for (const Strap& s : straps) {
                bool reached = false;
                for (const Top& t : tops) reached |= t.net == s.net && t.c - tw / 2 >= s.span.lo && t.c + tw / 2 <= s.span.hi;
                if (reached) continue;
                bool done = false;
                // Lowest free spot first, so the other net still fits in the same band
                Dbu lo = std::max(s.span.lo, fp.core.y0), hi = std::min(s.span.hi, fp.core.y1);
                for (Dbu y = roundUp(lo + tw / 2, grid); y + tw / 2 <= hi && !done; y += roundUp(tw / 8, grid)) {
                    bool clash = false;
                    for (const Top& t : tops) clash |= std::llabs(t.c - y) < tw + top_gap;
                    if (!clash) {
                        tops.push_back({s.net, y});
                        done = true;
                    }
                }
                if (!done) floating++;
            }
            if (floating) fp.notes.push_back(std::to_string(floating) + " power straps have no room for a top strap");
            for (const Top& t : tops) {
                FpSpecialWire w;
                w.net = t.net; w.layer = tl; w.width = tw;
                w.x0 = fp.core.x0; w.x1 = fp.core.x1; w.y0 = w.y1 = t.c;
                fp.special.push_back(w);
            }
            for (const Rail& r : rails) {
                for (const Strap& s : straps) {
                    if (s.net != r.net || s.c - stw / 2 < r.x.lo || s.c + stw / 2 > r.x.hi) continue;
                    if (r.y - rw / 2 < s.span.lo || r.y + rw / 2 > s.span.hi) continue;
                    auto stack = viaFor(rl, sl, std::min(stw, roundUp(um(opt.rail_via_width), 2 * grid)), rw);
                    if (stack.empty()) { missing++; continue; }
                    addVia(r.net, stack, s.c, r.y);
                }
            }
            if (tt_macro_pdn) {
                for (const M3Strap& m : m3_straps) {
                    for (const Strap& s : straps) {
                        if (s.net != m.net || s.c - stw / 2 < m.x.lo || s.c + stw / 2 > m.x.hi) continue;
                        if (m.y - m3w / 2 < s.span.lo || m.y + m3w / 2 > s.span.hi) continue;
                        auto stack = viaFor(ml, sl, stw, m3w);
                        if (stack.empty()) { missing++; continue; }
                        addVia(m.net, stack, s.c, m.y);
                    }
                }
            }
            for (const Top& t : tops) {
                for (const Strap& s : straps) {
                    if (s.net != t.net || t.c - tw / 2 < s.span.lo || t.c + tw / 2 > s.span.hi) continue;
                    auto stack = viaFor(sl, tl, stw, tw);
                    if (stack.empty()) { missing++; continue; }
                    addVia(t.net, stack, s.c, t.c);
                }
            }
            // Non-TT mode: macro power pins on the strap layer, under a TopMetal1 strap of the same net
            if (!fp.tt_tile) {
                for (int idx : macro_instances) {
                    const FpComponent& c = fp.components[idx];
                    for (const LefPin& p : c.macro->pins) {
                        if (!p.isSupply()) continue;
                        int net = p.use == PinUse::POWER ? 0 : 1;
                        for (const LefShape& s : p.shapes) {
                            if (s.layer != sl) continue;
                            Rect r = orientMacroRect(c.orient, c.macro->width, c.macro->height, s.rect);
                            r.x0 += c.x; r.x1 += c.x; r.y0 += c.y; r.y1 += c.y;
                            for (const Top& t : tops) {
                                if (t.net != net || t.c - tw / 2 < r.y0 || t.c + tw / 2 > r.y1) continue;
                                Dbu w = roundDown(r.width(), 2 * grid);
                                auto stack = viaFor(sl, tl, w, tw);
                                if (stack.empty()) { missing++; continue; }
                                addVia(net, stack, r.x0 + r.width() / 2, t.c);
                                macro_vias++;
                            }
                        }
                    }
                }
            }
            if (fp.tt_tile && (missing || unpowered || straps.empty())) throw std::runtime_error("incomplete Metal4 tile power grid");
            if (missing) fp.notes.push_back(std::to_string(missing) + " power-grid crossings too small for a via");
            if (!macro_instances.empty() && macro_vias == 0) fp.notes.push_back("no top strap reaches a macro power pin; lower --top-pitch");
        }
    }
    return fp;
}

int insertFillers(Floorplan& fp, const Lef& lef, const std::vector<std::string>& names) {
    std::vector<const LefMacro*> fills;
    for (const auto& n : names) if (const LefMacro* m = lef.findMacro(n)) fills.push_back(m);
    std::sort(fills.begin(), fills.end(), [](const LefMacro* a, const LefMacro* b) { return a->width > b->width; });
    if (fills.empty()) return 0;
    fp.fillers.clear();
    const Dbu sw = fp.site->width;
    std::map<Dbu, std::vector<std::pair<Dbu, Dbu>>> used;   // row y -> occupied x intervals
    for (const FpComponent& c : fp.components) {
        if (c.placed && !c.fixed) used[c.y].push_back({c.x, c.x + c.macro->width});
    }
    for (const FpRow& r : fp.rows) {
        auto& cells = used[r.y];
        std::sort(cells.begin(), cells.end());
        Dbu x = r.x, end = r.x + static_cast<Dbu>(r.count) * sw;
        auto fill = [&](Dbu from, Dbu to) {
            for (const LefMacro* m : fills) {
                while (from + m->width <= to) {
                    fp.fillers.push_back({m, from, r.y, r.orient});
                    from += m->width;
                }
            }
        };
        for (const auto& [a, b] : cells) {
            if (b <= r.x || a >= end) continue;
            if (a > x) fill(x, a);
            x = std::max(x, b);
        }
        if (x < end) fill(x, end);
    }
    return static_cast<int>(fp.fillers.size());
}

std::vector<std::string> checkFloorplan(const Floorplan& fp, const CellNetlist& nl, const Lef& lef) {
    std::vector<std::string> bad;
    const Dbu sw = fp.site->width, sh = fp.site->height;
    if (!fp.die.contains(fp.core)) bad.push_back("core is not inside the die");
    double row_area = 0;
    for (const FpRow& r : fp.rows) {
        Rect rr{r.x, r.y, r.x + r.count * sw, r.y + sh};
        row_area += lef.toMicrons(rr.width()) * lef.toMicrons(rr.height());
        if (!fp.core.contains(rr)) bad.push_back("row " + r.name + " leaves the core");
        if ((r.x - fp.core.x0) % sw) bad.push_back("row " + r.name + " is off the site grid");
        for (const Rect& b : fp.macro_blockages) {
            if (b.overlaps(rr)) bad.push_back("row " + r.name + " overlaps a macro");
        }
    }
    if (fp.cell_area > row_area + 1e-9) bad.push_back("the standard cells do not fit in the rows");
    // Pins: inside the die, on a track of their layer, no two on the same spot
    std::map<std::tuple<int, Dbu, Dbu>, int> seen;
    for (const FpPin& p : fp.pins) {
        const std::string& name = nl.port_bits[p.port_bit].name;
        Rect r{p.x + p.shape.x0, p.y + p.shape.y0, p.x + p.shape.x1, p.y + p.shape.y1};
        if (!fp.die.contains(r)) bad.push_back("pin " + name + " leaves the die");
        bool vertical_edge = p.side == 'L' || p.side == 'R';
        Dbu pos = vertical_edge ? p.y : p.x;
        bool on_track = false;
        for (const FpTracks& t : fp.tracks) {
            if (t.layer != p.layer || t.x == vertical_edge) continue;
            if (pos >= t.start && (pos - t.start) % t.step == 0 && (pos - t.start) / t.step < t.count) on_track = true;
        }
        if (!on_track) bad.push_back("pin " + name + " is not on a routing track");
        if (seen[{p.layer, p.x, p.y}]++) bad.push_back("pin " + name + " shares its spot with another pin");
    }
    if (fp.pins.size() != nl.port_bits.size()) bad.push_back("not every port has a pin");
    // Macros: inside the core and apart
    for (size_t i = 0; i < fp.components.size(); ++i) {
        const FpComponent& a = fp.components[i];
        if (!a.placed) continue;
        Rect ra{a.x, a.y, a.x + a.macro->width, a.y + a.macro->height};
        if (!fp.core.contains(ra)) bad.push_back("macro " + nl.instances[a.instance].name + " leaves the core");
        for (size_t j = i + 1; j < fp.components.size(); ++j) {
            const FpComponent& b = fp.components[j];
            if (b.placed && ra.overlaps({b.x, b.y, b.x + b.macro->width, b.y + b.macro->height}))
                bad.push_back("macros " + nl.instances[a.instance].name + " and " + nl.instances[b.instance].name + " overlap");
        }
    }
    // No constant connections may remain (DEF has no 1'b0 / 1'b1)
    for (const auto& inst : nl.instances) {
        for (int n : inst.pin_net) {
            if (n == CellNetlist::kConst0 || n == CellNetlist::kConst1) {
                bad.push_back("instance " + inst.name + " is tied to a constant without a tie cell");
                break;
            }
        }
    }
    return bad;
}
