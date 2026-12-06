// DEF 5.8 writer
#include "../include/def.hpp"
#include <algorithm>
#include <cstdio>
#include <map>
#include <set>
#include <string>
#include <vector>

namespace {

// DEF names may not contain spaces or ';' and '/' is the hierarchy divider: escape them
std::string defName(const std::string& s) {
    std::string out;
    for (char c : s) {
        if (c == '/' || c == '#' || c == ';' || c == '*' || c == '"' || c == '(' || c == ')' || c == ' ' || c == '\\') out += '\\';
        out += c;
    }
    return out;
}

} // namespace

void writeDef(std::ostream& out, const Floorplan& fp, const CellNetlist& nl, const Lef& lef, const DrouteResult* routes) {
    out << "VERSION 5.8 ;\n"
        << "DIVIDERCHAR \"/\" ;\n"
        << "BUSBITCHARS \"[]\" ;\n"
        << "DESIGN " << defName(fp.design.empty() ? "top" : fp.design) << " ;\n"
        << "UNITS DISTANCE MICRONS " << fp.dbu << " ;\n\n"
        << "DIEAREA ( " << fp.die.x0 << " " << fp.die.y0 << " ) ( " << fp.die.x1 << " " << fp.die.y1 << " ) ;\n\n";

    for (const FpRow& r : fp.rows) {
        out << "ROW " << r.name << " " << fp.site->name << " " << r.x << " " << r.y << " " << orientName(r.orient) << " DO " << r.count
            << " BY 1 STEP " << fp.site->width << " 0 ;\n";
    }
    out << "\n";
    for (const FpTracks& t : fp.tracks) {
        out << "TRACKS " << (t.x ? "X " : "Y ") << t.start << " DO " << t.count << " STEP " << t.step << " LAYER " << lef.layers[t.layer].name << " ;\n";
    }
    out << "\n";

    // Routed wires wider than the layer's default width: one non-default rule for every routed net
    bool ndr = false;
    if (routes) {
        for (size_t l = 0; l < routes->wire_width.size(); ++l)
            if (routes->wire_layer[l] >= 0 && routes->wire_width[l] != lef.layers[routes->wire_layer[l]].width) ndr = true;
    }
    if (ndr) {
        // every routing layer must be listed (OpenROAD's reader rejects the rule otherwise):
        // the routed layers at their drawn width, the others at the default width
        out << "NONDEFAULTRULES 1 ;\n  - FASTPNR_PAD_WIDTH";
        for (int layer : lef.routingLayers()) {
            Dbu w = lef.layers[layer].width;
            for (size_t l = 0; l < routes->wire_width.size(); ++l)
                if (routes->wire_layer[l] == layer && routes->wire_width[l] > 0) w = routes->wire_width[l];
            out << "\n    + LAYER " << lef.layers[layer].name << " WIDTH " << w;
        }
        out << " ;\nEND NONDEFAULTRULES\n\n";
    }
    if (!fp.vias.empty()) {
        out << "VIAS " << fp.vias.size() << " ;\n";
        for (const FpVia& v : fp.vias) {
            out << "  - " << v.name;
            for (const LefShape& s : v.shapes) {
                out << "\n    + RECT " << lef.layers[s.layer].name << " ( " << s.rect.x0 << " " << s.rect.y0 << " ) ( " << s.rect.x1 << " " << s.rect.y1 << " )";
            }
            out << " ;\n";
        }
        out << "END VIAS\n\n";
    }

    out << "COMPONENTS " << fp.components.size() + fp.fillers.size() << " ;\n";
    for (const FpComponent& c : fp.components) {
        out << "  - " << defName(nl.instances[c.instance].name) << " " << c.macro->name;
        if (c.placed) out << " + " << (c.fixed ? "FIXED" : "PLACED") << " ( " << c.x << " " << c.y << " ) " << orientName(c.orient);
        out << " ;\n";
    }
    for (size_t k = 0; k < fp.fillers.size(); ++k) {
        const FpFiller& f = fp.fillers[k];
        out << "  - FILLER_" << k << " " << f.macro->name << " + SOURCE DIST + PLACED ( " << f.x << " " << f.y << " ) " << orientName(f.orient) << " ;\n";
    }
    out << "END COMPONENTS\n\n";

    // Power pins on the top-layer straps of each supply net, so the grid has named ports: one short
    // pin on the first strap, or (a Tiny Tapeout tile, or a block's abstract) every strap whole as a port
    bool per_strap = fp.tt_tile || fp.power_pin_per_strap;
    std::vector<std::vector<const FpSpecialWire*>> power_pin(2);
    int top_layer = -1;
    for (const FpSpecialWire& w : fp.special) if (w.via < 0) top_layer = std::max(top_layer, w.layer);
    for (const FpSpecialWire& w : fp.special) {
        if (w.via < 0 && w.layer == top_layer && (per_strap || power_pin[w.net].empty())) power_pin[w.net].push_back(&w);
    }
    size_t npower = !power_pin[0].empty() + !power_pin[1].empty();
    out << "PINS " << fp.pins.size() + npower << " ;\n";
    for (int net = 0; net < 2; ++net) {
        if (power_pin[net].empty()) continue;
        out << "  - " << defName(fp.supplies[net]) << " + NET " << defName(fp.supplies[net]) << " + SPECIAL + DIRECTION INOUT + USE "
            << (net == 0 ? "POWER" : "GROUND");
        for (const FpSpecialWire* w : power_pin[net]) {
            Dbu full = std::max(std::llabs(w->x1 - w->x0), std::llabs(w->y1 - w->y0));
            Dbu len = per_strap ? full : std::min<Dbu>(full, 10 * w->width);
            bool hor = w->y0 == w->y1;
            Dbu cx = hor ? std::min(w->x0, w->x1) + len / 2 : w->x0, cy = hor ? w->y0 : std::min(w->y0, w->y1) + len / 2;
            Dbu hx = hor ? len / 2 : w->width / 2, hy = hor ? w->width / 2 : len / 2;
            out << "\n    + PORT + LAYER " << lef.layers[w->layer].name << " ( " << -hx << " " << -hy << " ) ( " << hx << " " << hy << " )"
                << "\n    + FIXED ( " << cx << " " << cy << " ) N";
        }
        out << " ;\n";
    }
    for (const FpPin& p : fp.pins) {
        const auto& pb = nl.port_bits[p.port_bit];
        out << "  - " << defName(pb.name) << " + NET " << defName(nl.net_names[pb.net]) << " + DIRECTION " << (pb.is_input ? "INPUT" : "OUTPUT")
            << " + USE SIGNAL\n"
            << "    + PORT + LAYER " << lef.layers[p.layer].name << " ( " << p.shape.x0 << " " << p.shape.y0 << " ) ( " << p.shape.x1 << " " << p.shape.y1
            << " )\n"
            << (fp.tt_tile ? "    + FIXED ( " : "    + PLACED ( ") << p.x << " " << p.y << " ) N ;\n";
    }
    out << "END PINS\n\n";

    // Power: global connections to every supply pin name, plus the routed grid
    std::vector<std::vector<std::string>> supply_pins(2);
    supply_pins[0].push_back("VDD");
    supply_pins[1].push_back("VSS");
    for (const LefMacro& m : lef.macros) {
        for (const LefPin& p : m.pins) {
            if (!p.isSupply()) continue;
            auto& v = supply_pins[p.use == PinUse::POWER ? 0 : 1];
            bool used = false;
            for (const auto& c : fp.components) used |= c.macro == &m;
            if (used && std::find(v.begin(), v.end(), p.name) == v.end()) v.push_back(p.name);
        }
    }
    out << "SPECIALNETS 2 ;\n";
    for (int net = 0; net < 2; ++net) {
        out << "  - " << defName(fp.supplies[net]);
        for (const auto& name : supply_pins[net]) out << " ( * " << defName(name) << " )";
        out << " + USE " << (net == 0 ? "POWER" : "GROUND");
        bool first = true;
        for (const FpSpecialWire& w : fp.special) {
            if (w.net != net) continue;
            out << "\n    " << (first ? "+ ROUTED " : "NEW ") << lef.layers[w.layer].name << " ";
            first = false;
            if (w.via >= 0) {
                out << "0 + SHAPE STRIPE ( " << w.x0 << " " << w.y0 << " ) " << fp.vias[w.via].name;
            } else {
                out << w.width << " + SHAPE " << (w.followpin ? "FOLLOWPIN" : "STRIPE") << " ( " << w.x0 << " " << w.y0 << " ) ( " << w.x1 << " " << w.y1
                    << " )";
            }
        }
        out << " ;\n";
    }
    out << "END SPECIALNETS\n\n";

    // Signal nets: every instance pin and port on each net (constant nets are not written)
    std::vector<std::vector<std::pair<int, int>>> conns(nl.netCount());   // (instance or -1-port_bit, pin)
    for (size_t i = 0; i < nl.instances.size(); ++i) {
        const auto& inst = nl.instances[i];
        for (size_t k = 0; k < inst.pin_net.size(); ++k) {
            if (inst.pin_net[k] >= 0) conns[inst.pin_net[k]].push_back({static_cast<int>(i), static_cast<int>(k)});
        }
    }
    for (size_t b = 0; b < nl.port_bits.size(); ++b) {
        if (nl.port_bits[b].net >= 0) conns[nl.port_bits[b].net].push_back({-1 - static_cast<int>(b), 0});
    }
    size_t count = 0;
    for (size_t n = 2; n < conns.size(); ++n) count += !conns[n].empty();
    std::map<int, size_t> route_of;
    if (routes) {
        for (size_t k = 0; k < routes->nets.size(); ++k) route_of[routes->nets[k].netlist_net] = k;
    }
    out << "NETS " << count << " ;\n";
    for (size_t n = 2; n < conns.size(); ++n) {
        if (conns[n].empty()) continue;
        out << "  - " << defName(nl.net_names[n]);
        int col = 0;
        for (auto [who, pin] : conns[n]) {
            if (col++ % 4 == 0) out << "\n   ";
            if (who < 0) out << " ( PIN " << defName(nl.port_bits[-1 - who].name) << " )";
            else out << " ( " << defName(nl.instances[who].name) << " " << nl.instances[who].cell->pins[pin].name << " )";
        }
        out << " + USE SIGNAL";
        auto r = route_of.find(static_cast<int>(n));
        if (r != route_of.end() && ndr) out << " + NONDEFAULTRULE FASTPNR_PAD_WIDTH";
        if (r != route_of.end()) {
            const DrouteNet& dn = routes->nets[r->second];
            bool first = true;
            auto lead = [&](int layer) {
                out << "\n    " << (first ? "+ ROUTED " : "NEW ") << lef.layers[layer].name << " ";
                first = false;
            };
            for (const DrouteSegment& s : dn.wires) {
                lead(s.layer);
                out << "( " << s.x0 << " " << s.y0 << " ) ( " << (s.x1 == s.x0 ? std::string("*") : std::to_string(s.x1)) << " "
                    << (s.y1 == s.y0 ? std::string("*") : std::to_string(s.y1)) << " )";
            }
            for (const DrouteVia& v : dn.vias) {
                lead(v.bottom);
                out << "( " << v.x << " " << v.y << " ) " << v.name;
            }
            for (const auto& [layer, r] : dn.patches) {
                lead(layer);
                out << "( " << r.x0 << " " << r.y0 << " ) RECT ( 0 0 " << r.x1 - r.x0 << " " << r.y1 - r.y0 << " )";
            }
        }
        out << " ;\n";
    }
    out << "END NETS\n\nEND DESIGN\n";
}

void writeLefAbstract(std::ostream& out, const Floorplan& fp, const CellNetlist& nl, const Lef& lef, const DrouteResult* routes) {
    auto um = [&](Dbu d) {
        char buf[32];
        snprintf(buf, sizeof buf, "%.3f", lef.toMicrons(d));
        return std::string(buf);
    };
    auto rect = [&](const Rect& r) { return "RECT " + um(r.x0) + " " + um(r.y0) + " " + um(r.x1) + " " + um(r.y1) + " ;"; };
    const std::string name = fp.design.empty() ? "top" : fp.design;

    // Every metal shape of the design, by LEF layer
    std::map<int, std::vector<Rect>> metal;
    auto orientRect = [&](const FpComponent& c, Rect r) {
        Dbu w = c.macro->width, h = c.macro->height;
        switch (c.orient) {
        case Orient::S: r = {w - r.x1, h - r.y1, w - r.x0, h - r.y0}; break;
        case Orient::FN: r = {w - r.x1, r.y0, w - r.x0, r.y1}; break;
        case Orient::FS: r = {r.x0, h - r.y1, r.x1, h - r.y0}; break;
        default: break;
        }
        return Rect{c.x + r.x0, c.y + r.y0, c.x + r.x1, c.y + r.y1};
    };
    for (const FpComponent& c : fp.components) {
        if (!c.placed) continue;
        for (const LefShape& s : c.macro->obs) metal[s.layer].push_back(orientRect(c, s.rect));
        for (const LefPin& p : c.macro->pins)
            for (const LefShape& s : p.shapes) metal[s.layer].push_back(orientRect(c, s.rect));
    }
    std::map<std::string, const LefVia*> via_by_name;
    for (const LefVia& v : lef.vias) via_by_name[v.name] = &v;
    if (routes) {
        std::map<int, Dbu> width;
        for (size_t g = 0; g < routes->wire_layer.size(); ++g) width[routes->wire_layer[g]] = routes->wire_width[g];
        for (const DrouteNet& n : routes->nets) {
            for (const DrouteSegment& s : n.wires) {
                Dbu w = width.count(s.layer) ? width[s.layer] : lef.layers[s.layer].width;
                metal[s.layer].push_back({std::min(s.x0, s.x1) - w / 2, std::min(s.y0, s.y1) - w / 2, std::max(s.x0, s.x1) + w / 2, std::max(s.y0, s.y1) + w / 2});
            }
            for (const DrouteVia& v : n.vias) {
                auto it = via_by_name.find(v.name);
                if (it == via_by_name.end()) continue;
                for (const LefShape& s : it->second->shapes)
                    if (lef.layers[s.layer].type == LayerType::ROUTING) metal[s.layer].push_back({v.x + s.rect.x0, v.y + s.rect.y0, v.x + s.rect.x1, v.y + s.rect.y1});
            }
            for (const auto& [layer, r] : n.patches) metal[layer].push_back(r);
        }
    }
    // The power grid (vias included) and the pins' own layers
    std::vector<std::vector<Rect>> supply(2);
    std::set<int> exact_layers;
    int strap_layer = -1;
    for (const FpSpecialWire& w : fp.special) if (w.via < 0) strap_layer = std::max(strap_layer, w.layer);
    for (const FpSpecialWire& w : fp.special) {
        if (w.via >= 0) {
            for (const LefShape& s : fp.vias[w.via].shapes)
                if (lef.layers[s.layer].type == LayerType::ROUTING) metal[s.layer].push_back({w.x0 + s.rect.x0, w.y0 + s.rect.y0, w.x0 + s.rect.x1, w.y0 + s.rect.y1});
            continue;
        }
        bool hor = w.y0 == w.y1;
        Dbu ext = w.followpin ? 0 : 0;
        Rect r = hor ? Rect{std::min(w.x0, w.x1) - ext, w.y0 - w.width / 2, std::max(w.x0, w.x1) + ext, w.y0 + w.width / 2}
                     : Rect{w.x0 - w.width / 2, std::min(w.y0, w.y1) - ext, w.x0 + w.width / 2, std::max(w.y0, w.y1) + ext};
        if (w.layer == strap_layer) supply[w.net].push_back(r);
        else metal[w.layer].push_back(r);
    }
    if (strap_layer >= 0) exact_layers.insert(strap_layer);
    for (const FpPin& p : fp.pins) exact_layers.insert(p.layer);

    // Antenna areas behind each port: the gates it drives, or the diffusion driving it
    std::vector<std::vector<std::pair<int, int>>> on_net(nl.netCount());
    for (size_t i = 0; i < nl.instances.size(); ++i)
        for (size_t k = 0; k < nl.instances[i].pin_net.size(); ++k)
            if (nl.instances[i].pin_net[k] >= 0) on_net[nl.instances[i].pin_net[k]].push_back({static_cast<int>(i), static_cast<int>(k)});

    out << "VERSION 5.7 ;\n  NOWIREEXTENSIONATPIN ON ;\n  DIVIDERCHAR \"/\" ;\n  BUSBITCHARS \"[]\" ;\n"
        << "MACRO " << name << "\n  CLASS BLOCK ;\n  FOREIGN " << name << " ;\n  ORIGIN 0.000 0.000 ;\n"
        << "  SIZE " << um(fp.die.width()) << " BY " << um(fp.die.height()) << " ;\n";
    for (int net = 0; net < 2; ++net) {
        if (supply[net].empty()) continue;
        out << "  PIN " << fp.supplies[net] << "\n    DIRECTION INOUT ;\n    USE " << (net == 0 ? "POWER" : "GROUND") << " ;\n";
        for (const Rect& r : supply[net])
            out << "    PORT\n      LAYER " << lef.layers[strap_layer].name << " ;\n        " << rect(r) << "\n    END\n";
        out << "  END " << fp.supplies[net] << "\n";
    }
    for (const FpPin& p : fp.pins) {
        const auto& pb = nl.port_bits[p.port_bit];
        double gate = 0, diff = 0;
        if (pb.net >= 0) {
            for (auto [i, k] : on_net[pb.net]) {
                const auto& inst = nl.instances[i];
                const LefMacro* m = fp.components[i].macro;
                int mp = m->pinIndex(inst.cell->pins[k].name);
                if (mp < 0) continue;
                gate += m->pins[mp].antenna_gate_area;
                if (inst.cell->pins[k].dir == PinDir::OUTPUT) diff += m->pins[mp].antenna_diff_area;
            }
        }
        out << "  PIN " << pb.name << "\n    DIRECTION " << (pb.is_input ? "INPUT" : "OUTPUT") << " ;\n    USE SIGNAL ;\n";
        char buf[64];
        if (pb.is_input && gate > 0) { snprintf(buf, sizeof buf, "%.6f", gate); out << "    ANTENNAGATEAREA " << buf << " ;\n"; }
        if (!pb.is_input && diff > 0) { snprintf(buf, sizeof buf, "%.6f", diff); out << "    ANTENNADIFFAREA " << buf << " ;\n"; }
        Rect r{p.x + p.shape.x0, p.y + p.shape.y0, p.x + p.shape.x1, p.y + p.shape.y1};
        out << "    PORT\n      LAYER " << lef.layers[p.layer].name << " ;\n        " << rect(r) << "\n    END\n  END " << pb.name << "\n";
    }
    out << "  OBS\n";
    for (int layer : lef.routingLayers()) {
        auto it = metal.find(layer);
        if (it == metal.end() || it->second.empty()) continue;
        out << "      LAYER " << lef.layers[layer].name << " ;\n";
        if (exact_layers.count(layer)) {
            for (const Rect& r : it->second) out << "        " << rect(r) << "\n";
        } else {
            Rect b = it->second[0];
            for (const Rect& r : it->second) b = {std::min(b.x0, r.x0), std::min(b.y0, r.y0), std::max(b.x1, r.x1), std::max(b.y1, r.y1)};
            out << "        " << rect(b) << "\n";
        }
    }
    out << "  END\nEND " << name << "\nEND LIBRARY\n";
}
