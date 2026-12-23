// fastpnr: FastASIC's physical design tool: floorplan and place a gate-level netlist, write DEF.
#include "../include/antenna.hpp"
#include "../include/hold_fix.hpp"
#include "../include/cts.hpp"
#include "../include/liberty.hpp"
#include "../include/sdc.hpp"
#include "../include/timer.hpp"
#include "../include/cell_netlist.hpp"
#include "../include/def.hpp"
#include "../include/floorplan.hpp"
#include "../include/droute.hpp"
#include "../include/groute.hpp"
#include "../include/lef.hpp"
#include "../include/place.hpp"
#include "../include/progress.hpp"
#include "../include/spef.hpp"
#include <chrono>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <cctype>
#include <map>
#include <memory>
#include <set>
#include <cmath>
#include <cstdint>
#include <unordered_map>
#include <unordered_set>
#include <sstream>
#include <sys/stat.h>

namespace {

int usage() {
    std::cerr << "Usage: fastpnr [options] <netlist.v>\n"
              << "  -o FILE          write the floorplan as DEF\n"
              << "  -lef FILE        LEF file (repeatable; default: the IHP sg13cmos5l tech + cell LEF from $PDK_ROOT,\n"
              << "                   plus the SRAM macro LEFs the netlist uses)\n"
              << "  -util U          standard-cell utilization, 0..1 (default 0.5)\n"
              << "  -aspect A        core height / width (default 1)\n"
              << "  -die W H         fixed die size in um (overrides -util)\n"
              << "  -tt-template DEF use an IHP Tiny Tapeout digital tile interface and Metal4 power stripes\n"
              << "  -margin UM       die edge to core distance (default 10)\n"
              << "  -halo UM         free space around each macro (default 10)\n"
              << "  -tracks FILE     tracks.info (default: LibreLane's for sg13cmos5l)\n"
              << "  -strap-pitch UM  vertical Metal4 power strap pitch (default 75)\n"
              << "  -top-pitch UM    horizontal TopMetal1 power strap pitch (default 75)\n"
              << "  -no-top-straps   no TopMetal1 straps: the Metal4 straps join the rails on their own\n"
              << "  -pdn-names P G   supply net names (default VDD VSS)\n"
              << "  -no-pdn          no power grid\n"
              << "  -decap           fill row gaps with decap cells first, then filler cells\n"
              << "  -tt-def FILE     a Tiny Tapeout tile: die, rows, tracks and pins from its template DEF\n"
              << "                   (tt/tech/ihp-sg13cmos5l/def/tt_block_<tile>_pgvdd.def), Tiny Tapeout's power\n"
              << "                   grid (Metal4 VPWR/VGND stripes only, 2.1 um wide, 50 um pitch) and decap cells\n"
              << "  -macros-in-order on a -tt-def tile, macros side by side in netlist order instead of by connectivity\n"
              << "  -no-place        floorplan only (cells left unplaced)\n"
              << "  -density D       placement target density, 0..1 (default 0.6)\n"
              << "  -no-detailed     skip detailed placement\n"
              << "  -no-route        no global routing\n"
              << "  -droute          detailed routing too (wires and vias go into the DEF)\n"
              << "  -netlist-out FILE  write the final netlist (tie cells and antenna diodes included) as Verilog\n"
              << "  -no-antenna      no antenna check and diode repair after detailed routing\n"
              << "  -sdc FILE        after detailed routing, time the design at the fast, typ and slow corners\n"
              << "                   with the extracted wires (setup and hold per corner in the summary)\n"
              << "  -fix-hold        with -sdc: repair hold after routing (delay cells next to the failing\n"
              << "                   flip-flops, only their nets routed again; setup kept at the slow corner)\n"
              << "  -hold-margin PS  hold slack -fix-hold reaches at the fast corner (default 50; 0 at typ and slow)\n"
              << "  -cts             with -sdc: rebuild the clock tree on the placement (replaces any tree from\n"
              << "                   synthesis); with -fix-hold it uses useful skew first (clock concurrent optimization)\n"
              << "  -no-useful-skew  with -cts -fix-hold: a balanced tree only, hold left to delay cells\n"
              << "  -macro-place FILE  reuse the macro placement in FILE (its \"Macro\" lines) when it names the\n"
              << "                   netlist's macros; otherwise choose one and write it there\n"
              << "  -lef-out FILE    write the design's LEF abstract (a block: size, pins, obstructions)\n"
              << "  -spef FILE       extract post-route RC parasitics as IEEE 1481 SPEF (requires -droute)\n"
              << "  -j N             worker threads for detailed routing (default 1; portable std::thread)\n"
              << "  -guide FILE      write the global route guides (OpenROAD format)\n"
              << "  -adjust A        fraction of tracks held back for detailed routing (default 0.3)\n"
              << "  -gcell N         gcell size in tracks (default 15)\n"
              << "  -layers L1 L2    signal routing layers (default Metal2 Metal4)\n"
              << "  -q               no summary\n";
    return 2;
}

std::string pdkBase() {
    const char* root = std::getenv("PDK_ROOT");
    std::string base = root ? root : std::string(std::getenv("HOME") ? std::getenv("HOME") : "") + "/ttsetup/pdk";
    return base + "/ihp-sg13cmos5l";
}

bool exists(const std::string& p) {
    struct stat st;
    return stat(p.c_str(), &st) == 0;
}

double ms(std::chrono::steady_clock::time_point a, std::chrono::steady_clock::time_point b) {
    return std::chrono::duration<double, std::milli>(b - a).count();
}

} // namespace

int main(int argc, char* argv[]) {
    std::vector<std::string> lefs;
    std::string netlist_path, out_path, spef_path, lef_out_path, netlist_out_path;
    FloorplanOptions opt;
    bool quiet = false, place = true, route = true, droute = false, decap = false, antenna = true, macros_by_connectivity = true;
    int threads = 1;
    PlaceOptions popt;
    GrouteOptions gopt;
    std::string guide_path, macro_place_path, sdc_path;
    bool fix_hold = false, cts = false, useful_skew = true, timing_driven = true, setup_repair = true, congestion_repair = true;
    double hold_margin = 50;
    double time_limit_min = 0;   // -time-limit: wall-clock minutes for the whole run (0: none)
    const auto run_start = std::chrono::steady_clock::now();
    try {
        for (int i = 1; i < argc; ++i) {
            std::string a = argv[i];
            bool v = i + 1 < argc;
            if (a == "-o" && v) out_path = argv[++i];
            else if (a == "-lef" && v) lefs.push_back(argv[++i]);
            else if (a == "-util" && v) opt.utilization = std::stod(argv[++i]);
            else if (a == "-aspect" && v) opt.aspect = std::stod(argv[++i]);
            else if (a == "-die" && i + 2 < argc) {
                opt.die_width = std::stod(argv[++i]);
                opt.die_height = std::stod(argv[++i]);
            } else if (a == "-margin" && v) opt.core_margin = std::stod(argv[++i]);
            else if (a == "-halo" && v) opt.macro_halo = std::stod(argv[++i]);
            else if (a == "-tt-template" && v) opt.tt_template = argv[++i];
            else if (a == "-tracks" && v) opt.tracks_file = argv[++i];
            else if (a == "-strap-pitch" && v) opt.strap_pitch = std::stod(argv[++i]);
            else if (a == "-top-pitch" && v) opt.top_pitch = std::stod(argv[++i]);
            else if (a == "-no-pdn") opt.pdn = false;
            else if (a == "-no-top-straps") opt.top_layer.clear();
            else if (a == "-pdn-names" && i + 2 < argc) {
                opt.power_net = argv[++i];
                opt.ground_net = argv[++i];
            } else if (a == "-decap") decap = true;
            else if (a == "-tt-def" && v) {
                opt.template_def = argv[++i];
                applyTinyTapeoutPdn(opt);
                decap = true;
            }
            else if (a == "-no-place") place = false;
            else if (a == "-macros-in-order") macros_by_connectivity = false;
            else if (a == "-density" && v) popt.target_density = std::stod(argv[++i]);
            else if (a == "-no-detailed") popt.detailed = false;
            else if (a == "-no-route") route = false;
            else if (a == "-droute") droute = true;
            else if (a == "-spef" && v) spef_path = argv[++i];
            else if (a == "-lef-out" && v) lef_out_path = argv[++i];
            else if (a == "-netlist-out" && v) netlist_out_path = argv[++i];
            else if (a == "-no-antenna") antenna = false;
            else if (a == "-macro-place" && v) macro_place_path = argv[++i];
            else if (a == "-sdc" && v) sdc_path = argv[++i];
            else if (a == "-fix-hold") fix_hold = true;
            else if (a == "-cts") cts = true;
            else if (a == "-no-useful-skew") useful_skew = false;
            else if (a == "-no-timing-driven") timing_driven = false;
            else if (a == "-no-setup-repair") setup_repair = false;
            else if (a == "-no-congestion-repair") congestion_repair = false;
            else if (a == "-time-limit" && v) time_limit_min = std::atof(argv[++i]);
            else if (a == "-hold-margin" && v) hold_margin = std::atof(argv[++i]);
            else if (a == "-j" && v) threads = std::max(1, std::stoi(argv[++i]));
            else if (a == "-guide" && v) guide_path = argv[++i];
            else if (a == "-adjust" && v) gopt.adjustment = std::stod(argv[++i]);
            else if (a == "-gcell" && v) gopt.gcell_tracks = std::stoi(argv[++i]);
            else if (a == "-layers" && i + 2 < argc) {
                gopt.min_layer = argv[++i];
                gopt.max_layer = argv[++i];
            }
            else if (a == "-q") quiet = true;
            else if (!a.empty() && a[0] == '-') return usage();
            else netlist_path = a;
        }
        if (netlist_path.empty()) return usage();
        // -time-limit: detailed-routing negotiation and antenna repair stop once the run is this old
        const auto deadline = time_limit_min > 0 ? run_start + std::chrono::milliseconds(static_cast<long long>(time_limit_min * 60000))
                                                 : std::chrono::steady_clock::time_point::max();
        if (fix_hold && (sdc_path.empty() || !droute)) throw std::runtime_error("-fix-hold needs -sdc and -droute");
        if (cts && sdc_path.empty()) throw std::runtime_error("-cts needs -sdc (for the clock port and the timing)");
        if (!spef_path.empty() && (!place || !route || !droute)) {
            std::cerr << "fastpnr: -spef requires -droute with placement and routing enabled\n";
            return 2;
        }

        auto t0 = std::chrono::steady_clock::now();
        progress::start();
        progress::enabled() = !quiet;
        std::string base = pdkBase();
        if (lefs.empty()) {
            lefs.push_back(base + "/libs.ref/sg13cmos5l_stdcell/lef/sg13cmos5l_tech.lef");
            lefs.push_back(base + "/libs.ref/sg13cmos5l_stdcell/lef/sg13cmos5l_stdcell.lef");
            // SRAM macros named in the netlist
            std::ifstream in(netlist_path);
            if (!in) throw std::runtime_error("cannot open " + netlist_path);
            std::stringstream ss;
            ss << in.rdbuf();
            std::string text = ss.str();
            std::set<std::string> macros;
            for (size_t at = text.find("RM_IHPSG13_"); at != std::string::npos; at = text.find("RM_IHPSG13_", at + 1)) {
                size_t end = at;
                while (end < text.size() && (std::isalnum(static_cast<unsigned char>(text[end])) || text[end] == '_')) end++;
                macros.insert(text.substr(at, end - at));
            }
            for (const auto& m : macros) {
                std::string p = base + "/libs.ref/sg13cmos5l_sram/lef/" + m + ".lef";
                if (exists(p)) lefs.push_back(p);
            }
        }
        if (opt.tracks_file.empty()) {
            std::string t = base + "/libs.tech/librelane/sg13cmos5l_stdcell/tracks.info";
            if (exists(t)) opt.tracks_file = t;
        }
        Lef lef;
        for (const auto& f : lefs) readLef(f, lef);
        for (const auto& w : lef.warnings) std::cerr << "LEF warning: " << w << "\n";
        if (!opt.tt_template.empty() && (!opt.pdn || lef.layerIndex(gopt.max_layer) > lef.layerIndex("Metal4")))
            throw std::runtime_error("Tiny Tapeout requires a power grid and routing at or below Metal4");
        Library lib = libraryFromLef(lef);
        auto t1 = std::chrono::steady_clock::now();

        CellNetlist netlist = readCellNetlist(netlist_path, lib);
        int ties = insertTieCells(netlist, lib, opt.tie_lo, opt.tie_hi);
        auto t2 = std::chrono::steady_clock::now();

        progress::log("netlist: %zu cells, %zu nets", netlist.instances.size(), static_cast<size_t>(netlist.netCount()));
        // Macros on a tile by connectivity: the cells are placed once without them, then each macro
        // goes where its nets are shortest
        std::vector<std::string> macro_notes;
        bool has_macros = false;
        for (const auto& inst : netlist.instances) {
            const LefMacro* m = lef.findMacro(inst.cell->name);
            has_macros |= m && m->cls == MacroClass::BLOCK;
        }
        // A saved macro placement: the "Macro <instance> <cell> at (x, y) <orient>" lines of an earlier
        // run. Used when it names exactly this netlist's macros (a netlist that only gained buffers,
        // delay cells or diodes keeps them), so repeated runs keep the macros where they were.
        bool macros_from_file = false;
        if (has_macros && !macro_place_path.empty()) {
            std::ifstream in(macro_place_path);
            std::unordered_map<std::string, int> by_name;
            int n_macros = 0;
            for (size_t k = 0; k < netlist.instances.size(); ++k) {
                const LefMacro* m = lef.findMacro(netlist.instances[k].cell->name);
                if (m && m->cls == MacroClass::BLOCK) { by_name[netlist.instances[k].name] = static_cast<int>(k); n_macros++; }
            }
            std::vector<MacroPlace> places;
            std::string line, why;
            while (in && std::getline(in, line)) {
                char inst[512], cell[512], orient[16];
                double x, y;
                if (std::sscanf(line.c_str(), " Macro %511s %511s at (%lf, %lf) %15s", inst, cell, &x, &y, orient) != 5) continue;
                auto it = by_name.find(inst);
                if (it == by_name.end() || netlist.instances[it->second].cell->name != cell) { why = std::string(inst) + " is not a " + cell + " macro of this netlist"; break; }
                std::string o = orient;
                Orient ori = o == "FS" ? Orient::FS : o == "S" ? Orient::S : o == "FN" ? Orient::FN : Orient::N;
                places.push_back({it->second, static_cast<Dbu>(std::llround(x * lef.dbu)), static_cast<Dbu>(std::llround(y * lef.dbu)), ori});
            }
            if (!in.is_open()) why = "no file yet";
            else if (why.empty() && static_cast<int>(places.size()) != n_macros) why = std::to_string(places.size()) + " of " + std::to_string(n_macros) + " macros listed";
            if (why.empty()) {
                opt.macro_places = places;
                macros_from_file = true;
                macro_notes.push_back("macros placed as in " + macro_place_path);
                progress::log("macro placement: reused from %s", macro_place_path.c_str());
            } else {
                macro_notes.push_back("macro placement in " + macro_place_path + " not used (" + why + "); chosen again and written there");
            }
        }
        if (has_macros && !opt.template_def.empty() && macros_by_connectivity && place && !macros_from_file) {
            // Each candidate is judged by the wirelength of a real global placement around it, the
            // netlist-order placement included, so the choice is never worse than that one
            auto evaluate = [&](const std::vector<MacroPlace>& places, Floorplan& out) {
                FloorplanOptions o = opt;
                o.macro_places = places;
                o.pdn = false;
                try {
                    out = buildFloorplan(netlist, lef, o);
                } catch (const std::exception&) {
                    return 1e300;   // netlist order may not fit
                }
                PlaceOptions p = popt;
                p.global_only = true;
                return placeDesign(out, netlist, lef, p).hpwl_global;
            };
            auto same = [](const std::vector<MacroPlace>& a, const std::vector<MacroPlace>& b) {
                if (a.size() != b.size()) return false;
                for (size_t k = 0; k < a.size(); ++k)
                    if (a[k].instance != b[k].instance || a[k].x != b[k].x || a[k].y != b[k].y || a[k].orient != b[k].orient) return false;
                return true;
            };
            progress::log("macro placement: placing the cells without the macros");
            FloorplanOptions o0 = opt;
            o0.defer_macros = true;
            o0.pdn = false;
            Floorplan fp0 = buildFloorplan(netlist, lef, o0);
            PlaceOptions p0 = popt;
            p0.global_only = true;
            placeDesign(fp0, netlist, lef, p0);
            Floorplan scratch;
            const double in_order = evaluate({}, scratch);
            double best = in_order;
            std::vector<MacroPlace> best_plan;
            std::vector<std::vector<MacroPlace>> tried;
            if (in_order < 1e299) progress::log("macro placement: netlist order, global wirelength %.0f um", in_order);
            else progress::log("macro placement: netlist order does not fit");
            int round = 0;
            for (const auto& plan : planTemplateMacros(fp0, netlist, lef, opt, 3)) {
                bool seen = false;
                for (const auto& t : tried) seen |= same(t, plan);
                if (seen) continue;
                tried.push_back(plan);
                double h = evaluate(plan, scratch);
                if (std::getenv("FASTPNR_TRACE"))
                    for (const auto& m : plan)
                        fprintf(stderr, "  plan %s at %.2f %.2f %s\n", netlist.instances[m.instance].name.c_str(), lef.toMicrons(m.x), lef.toMicrons(m.y), orientName(m.orient));
                progress::log("macro placement: by connectivity, candidate %d, global wirelength %.0f um", ++round, h);
                if (h < best * (1 - 1e-3)) { best = h; best_plan = plan; }
            }
            char buf[200];
            if (!best_plan.empty() && in_order >= 1e299)
                snprintf(buf, sizeof buf, "macros placed by connectivity: global wirelength %.0f um (netlist order does not fit)", best);
            else if (!best_plan.empty())
                snprintf(buf, sizeof buf, "macros placed by connectivity: global wirelength %.0f um (netlist order: %.0f um)", best, in_order);
            else
                snprintf(buf, sizeof buf, "macros kept in netlist order: no placement by connectivity had shorter wires");
            macro_notes.push_back(buf);
            opt.macro_places = best_plan;
        }
        Floorplan fp = buildFloorplan(netlist, lef, opt);
        for (const auto& n : macro_notes) fp.notes.push_back(n);
        if (has_macros && !macro_place_path.empty() && !macros_from_file) {
            std::ofstream out(macro_place_path);
            if (!out) throw std::runtime_error("cannot write " + macro_place_path);
            out << std::fixed << std::setprecision(3);
            for (const FpComponent& c : fp.components)
                if (c.macro && c.macro->cls == MacroClass::BLOCK)
                    out << "Macro " << netlist.instances[c.instance].name << " " << c.macro->name << " at (" << lef.toMicrons(c.x) << ", " << lef.toMicrons(c.y) << ") "
                        << orientName(c.orient) << "\n";
        }
        fp.tie_cells = ties;
        std::vector<std::string> problems = checkFloorplan(fp, netlist, lef);
        auto t3 = std::chrono::steady_clock::now();
        PlaceResult pr;
        auto fill = [&]() {
            std::vector<std::string> decaps;
            if (decap) decaps = {"sg13cmos5l_decap_8", "sg13cmos5l_decap_4"};
            insertFillers(fp, lef, {"sg13cmos5l_fill_8", "sg13cmos5l_fill_4", "sg13cmos5l_fill_2", "sg13cmos5l_fill_1"}, decaps);
        };
        // ---- Hold repair (-sdc, -fix-hold). fastpnr's netlist is bound to cells made from the LEF (no
        // timing). For each corner, a copy is bound to that corner's Liberty cells (pins matched by name,
        // nets unchanged) and timed. Fixes are made on such a copy by the same code as lsta -fix-hold,
        // then replayed here: new nets, re-wired pins, delay cells placed next to what they feed.
        // It runs after placement with wires estimated from the placement (most of the cells go in
        // there, and are routed with everything else), then after routing with the real wires.
        double hold_ms = 0, hold_pre_ms = 0;
        int hold_added = 0, hold_pre = 0, hold_reverted = 0, hold_no_room = 0, hold_reroutes = 0;
        struct CornerTiming { std::string corner; double wns_setup; int setup_fail; double wns_hold; int hold_fail; };
        std::vector<CornerTiming> corner_timing;
        const std::vector<std::string> names = {"fast", "typ", "slow"};
        std::map<std::string, std::unique_ptr<Library>> L;
        std::map<std::string, Sdc> S;
        auto loadCorners = [&]() {
        if (!L.empty()) return;
        const std::string ref = pdkBase() + "/libs.ref/";
        std::set<std::string> srams;
        for (const auto& inst : netlist.instances)
            if (inst.cell->name.rfind("RM_IHPSG13_", 0) == 0) srams.insert(inst.cell->name);
        for (const std::string& c : names) {
            const std::string cf = c == "fast" ? "fast_1p32V_m40C" : c == "slow" ? "slow_1p08V_125C" : "typ_1p20V_25C";
            const std::string sf = c == "fast" ? "fast_1p32V_m55C" : cf;   // the SRAMs' fast corner is at -55 C
            auto lib_c = std::make_unique<Library>(readLiberty(ref + "sg13cmos5l_stdcell/lib/sg13cmos5l_stdcell_" + cf + ".lib"));
            for (const std::string& m : srams) {
                Library more = readLiberty(ref + "sg13cmos5l_sram/lib/" + m + "_" + sf + ".lib");
                for (auto& cell : more.cells) {
                    if (lib_c->find(cell.name)) continue;
                    lib_c->cell_index[cell.name] = static_cast<int>(lib_c->cells.size());
                    lib_c->cells.push_back(std::move(cell));
                }
            }
            S[c] = readSdc(sdc_path, lib_c->time_unit_ps, lib_c->cap_unit_ff);
            L[c] = std::move(lib_c);
        }
        };
        auto pinOf = [](const LibCell* c, const std::string& name) {
            for (size_t k = 0; k < c->pins.size(); ++k) if (c->pins[k].name == name) return static_cast<int>(k);
            return -1;
        };
        auto rebind = [&](const CellNetlist& from, const Library& to_lib) {
            CellNetlist to = from;
            for (auto& inst : to.instances) {
                const LibCell* c = to_lib.find(inst.cell->name);
                if (!c) throw std::runtime_error("cell " + inst.cell->name + " has no timing in the Liberty files");
                std::vector<int> pn(c->pins.size(), -1);
                for (size_t k = 0; k < inst.cell->pins.size(); ++k) {
                    int q = pinOf(c, inst.cell->pins[k].name);
                    if (q >= 0) pn[q] = inst.pin_net[k];
                }
                inst.cell = c;
                inst.pin_net = std::move(pn);
            }
            return to;
        };
        auto timeWith = [&](const CellNetlist& n, const std::string& c, const TimerOptions& to) { return analyzeNetlistTiming(rebind(n, *L[c]), *L[c], S[c], to); };
        // the slow corner with wires estimated from the placement, with each net's worst setup slack
        auto timeSlowEst = [&]() {
            std::stringstream ss;
            writePlacementSpef(ss, fp, netlist, lef);
            SpefData est = readSpef(ss);
            TimerOptions to;
            to.paths = 0;
            to.spef = &est;
            to.net_slack = true;
            return timeWith(netlist, "slow", to);
        };
        // One repair pass at the given wires: returns the delay cells placed; `changed` gets the nets
        // that gained or lost a pin
        auto holdPass = [&](const TimerOptions& to, std::set<int>& changed) -> int {
        auto timeAt = [&](const CellNetlist& n, const std::string& c) { return timeWith(n, c, to); };
        // fix on a Liberty copy, corner by corner; setup judged at the slow corner
        const size_t n0 = netlist.instances.size(), nets0 = netlist.netCount();
        CellNetlist work = rebind(netlist, *L["fast"]);
        int inserted = 0;
        for (const std::string& c : names) {
            CellNetlist here = rebind(work, *L[c]);
            HoldFixOptions ho;
            ho.margin_ps = c == "fast" ? hold_margin : 0.0;
            ho.max_rounds = 4;
            ho.setup_timer = [&](const CellNetlist& n) { return timeAt(n, "slow"); };
            HoldFixReport hr = fixHoldViolations(here, *L[c], S[c], to, ho);
            inserted += hr.inserted;
            hold_reverted += hr.reverted;
            work = std::move(here);
        }
        if (!inserted) return 0;
        // replay onto this netlist: new nets, re-wired pins, new delay cells
        for (size_t k = nets0; k < work.netCount(); ++k) netlist.addNet(work.net_names[k]);
        for (size_t i = 0; i < n0; ++i) {
            auto& inst = netlist.instances[i];
            for (size_t k = 0; k < inst.cell->pins.size(); ++k) {
                int q = pinOf(work.instances[i].cell, inst.cell->pins[k].name);
                if (q < 0 || work.instances[i].pin_net[q] == inst.pin_net[k]) continue;
                if (inst.pin_net[k] >= 0) changed.insert(inst.pin_net[k]);
                inst.pin_net[k] = work.instances[i].pin_net[q];
            }
        }
        // each new cell goes next to the existing cell at the end of its chain (the flip-flop)
        std::unordered_map<int, int> load_of;   // new net -> the instance it feeds
        for (size_t i = 0; i < work.instances.size(); ++i)
            for (size_t k = 0; k < work.instances[i].cell->pins.size(); ++k) {
                int n = work.instances[i].pin_net[k];
                if (n >= static_cast<int>(nets0) && work.instances[i].cell->pins[k].dir != PinDir::OUTPUT) load_of[n] = static_cast<int>(i);
            }
        auto outNet = [&](int i) {
            const auto& w = work.instances[i];
            for (size_t k = 0; k < w.cell->pins.size(); ++k) if (w.cell->pins[k].dir == PinDir::OUTPUT) return w.pin_net[k];
            return -1;
        };
        FreeSites sites(fp);
        int placed = 0;
        for (size_t i = n0; i < work.instances.size(); ++i) {
            const auto& w = work.instances[i];
            int anchor = static_cast<int>(i), anchor_net = -1;
            for (int hop = 0; hop < 32 && anchor >= static_cast<int>(n0); ++hop) {
                anchor_net = outNet(anchor);
                auto it = load_of.find(anchor_net);
                anchor = it == load_of.end() ? -1 : it->second;
            }
            const LibCell* cell = lib.find(w.cell->name);
            const LefMacro* m = lef.findMacro(w.cell->name);
            Dbu px = 0, py = 0;
            Orient po = Orient::N;
            bool room = anchor >= 0 && anchor < static_cast<int>(n0) && cell && m;
            if (room) {
                // next to the cell; for a macro (an SRAM), next to the pin it feeds
                const FpComponent& g = fp.components[anchor];
                Dbu gx = g.x, gy = g.y, gw = g.macro->width;
                const auto& a = work.instances[anchor];
                for (size_t k = 0; k < a.cell->pins.size(); ++k)
                    if (a.pin_net[k] == anchor_net && g.macro->cls == MacroClass::BLOCK && pinCentre(g, a.cell->pins[k].name, gx, gy)) gw = 0;
                room = sites.take(m->width, gx, gy, gw, px, py, po, 8);
                if (std::getenv("FASTPNR_TRACE_HOLD"))
                    fprintf(stderr, "hold cell %s -> %s (net %s) target %.2f %.2f w %.2f placed %.2f %.2f\n", w.name.c_str(), work.instances[anchor].name.c_str(),
                            work.net_names[anchor_net].c_str(), lef.toMicrons(gx), lef.toMicrons(gy), lef.toMicrons(gw), lef.toMicrons(px), lef.toMicrons(py));
            }
            int in_net = -1, out_net = outNet(static_cast<int>(i));
            for (size_t k = 0; k < w.cell->pins.size(); ++k) if (w.cell->pins[k].dir != PinDir::OUTPUT) in_net = w.pin_net[k];
            if (!room) {
                // no spot near the flip-flop: leave this delay out (its loads go back to its input)
                hold_no_room++;
                for (auto& inst : netlist.instances)
                    for (int& n : inst.pin_net) if (n == out_net) n = in_net;
                continue;
            }
            CellNetlist::Instance d;
            d.name = w.name;
            d.cell = cell;
            d.pin_net.assign(cell->pins.size(), -1);
            for (size_t k = 0; k < w.cell->pins.size(); ++k) {
                int q = pinOf(cell, w.cell->pins[k].name);
                if (q >= 0) d.pin_net[q] = w.pin_net[k];
            }
            netlist.instances.push_back(std::move(d));
            FpComponent c;
            c.instance = static_cast<int>(netlist.instances.size()) - 1;
            c.macro = m;
            c.placed = true;
            c.x = px;
            c.y = py;
            c.orient = po;
            fp.components.push_back(c);
            if (in_net >= 0) changed.insert(in_net);
            placed++;
        }
        return placed;
        };
        // ---- Clock tree on the placement (-cts), with useful skew when hold is repaired
        CtsOptions copt;
        const int max_pads = 8;
        struct { bool ran = false; int rounds = 0, best_round = 0, fail0 = 0, fail = 0; double wns0 = 0, tns0 = 0, wns = 0, tns = 0, ms = 0; } tdp;
        struct { bool ran = false; int rounds = 0, inflated = 0; long overflow0 = 0, overflow = 0; double ms = 0; } congestion;
        struct { bool ran = false; int rounds = 0, sized = 0, buffers = 0, fail0 = 0, fail = 0; double wns0 = 0, tns0 = 0, wns = 0, tns = 0, ms = 0; } srp;
        int cts_clock = -1;
        CtsResult cts_res;
        int cts_old = 0;   // buffers of the tree from synthesis
        SkewReport skew_rep;
        double cts_ms = 0;
        std::unordered_map<std::string, int> skew_pads;
        auto rebuildClock = [&]() { cts_res = buildClockTree(fp, netlist, lef, lib, cts_clock, skew_pads, copt); };
        if (place && problems.empty()) {
            progress::log("placement: started");
            pr = placeDesign(fp, netlist, lef, popt);
            progress::log("placement: done, HPWL %.0f um", pr.hpwl_final);
            for (const auto& p : checkPlacement(fp, netlist, lef)) problems.push_back(p);
            if (timing_driven && !sdc_path.empty() && problems.empty()) {
                // Timing-driven placement: time the placed design at the slow corner with wires estimated
                // from the placement; nets on failing (or nearly failing) paths pull harder, in proportion
                // to how bad their worst path is, and the design is placed again. Weights build up over
                // the rounds (a net critical twice pulls harder than one critical once); the round with
                // the best worst slack is kept. Nothing happens when setup already passes.
                auto tt0 = std::chrono::steady_clock::now();
                loadCorners();
                auto timeSlow = timeSlowEst;
                TimingResult t = timeSlow();
                tdp.wns0 = t.wns_setup;
                tdp.tns0 = t.tns_setup;
                tdp.fail0 = t.setup_violations;
                tdp.wns = t.wns_setup;
                tdp.tns = t.tns_setup;
                tdp.fail = t.setup_violations;
                progress::log("timing-driven placement: setup at slow %.0f ps, TNS %.0f ps (%d failing)", t.wns_setup, t.tns_setup, t.setup_violations);
                const auto& clocks = S["slow"].clocks;
                double period = clocks.empty() ? 0 : clocks[0].period;
                if (t.setup_violations && period > 0) {
                    std::vector<double> weight(netlist.netCount(), 1.0), best_weight;
                    std::vector<FpComponent> best_place = fp.components;
                    PlaceResult best_pr = pr;
                    const double near = 0.05 * period;   // paths within 5% of the period count as critical too
                    // up to 6 rounds; stops after 2 rounds without a better worst slack
                    for (int round = 1; round <= 6 && round - tdp.best_round <= 2; ++round) {
                        double wns = std::min(t.wns_setup, 0.0);
                        int weighted = 0;
                        for (size_t n = 0; n < weight.size() && n < t.net_setup_slack.size(); ++n) {
                            double sl = t.net_setup_slack[n];
                            if (sl >= near) continue;
                            double crit = std::clamp((near - sl) / (near - wns), 0.0, 1.0);
                            weight[n] = std::min(weight[n] * (1.0 + 2.0 * crit * crit), 16.0);
                            weighted++;
                        }
                        popt.net_weight = weight;
                        pr = placeDesign(fp, netlist, lef, popt);
                        t = timeSlow();
                        tdp.rounds = round;
                        progress::log("timing-driven placement %d: %d nets weighted, setup at slow %.0f ps, TNS %.0f ps (%d failing), HPWL %.0f um", round, weighted,
                                      t.wns_setup, t.tns_setup, t.setup_violations, pr.hpwl_final);
                        if (t.wns_setup > tdp.wns || (t.wns_setup == tdp.wns && t.tns_setup > tdp.tns)) {
                            tdp.wns = t.wns_setup;
                            tdp.tns = t.tns_setup;
                            tdp.fail = t.setup_violations;
                            tdp.best_round = round;
                            best_place = fp.components;
                            best_pr = pr;
                            best_weight = weight;
                        }
                        if (!t.setup_violations) break;
                    }
                    fp.components = best_place;
                    pr = best_pr;
                    popt.net_weight = best_weight;   // later re-placements (hold repair) keep the weights
                    progress::log("timing-driven placement: keeping round %d, setup at slow %.0f ps", tdp.best_round, tdp.wns);
                    for (const auto& p : checkPlacement(fp, netlist, lef)) problems.push_back(p);
                }
                tdp.ms = ms(tt0, std::chrono::steady_clock::now());
                tdp.ran = true;
            }
            if (setup_repair && !sdc_path.empty() && problems.empty()) {
                // Setup repair, measured and batched: each round times the design (slow corner, wires
                // estimated from the placement), then tries two kinds of fixes, each as one batch that is
                // kept only if the timing improves:
                //   1. sizing: the drivers of failing nets go one drive strength up
                //   2. load isolation: on a failing net, the loads with plenty of slack move behind a new
                //      buffer, so the driver sees less load on the critical path
                // A batch that makes things worse is undone and tried again on the worst quarter only.
                // Nothing happens when setup already passes. The design is placed again at the end.
                auto ts0 = std::chrono::steady_clock::now();
                loadCorners();
                TimingResult t = timeSlowEst();
                srp.wns0 = srp.wns = t.wns_setup;
                srp.tns0 = srp.tns = t.tns_setup;
                srp.fail0 = srp.fail = t.setup_violations;
                const auto& clocks = S["slow"].clocks;
                const double period = clocks.empty() ? 0 : clocks[0].period;
                if (t.setup_violations && period > 0) {
                    std::map<std::string, std::vector<std::pair<int, std::string>>> family;   // base name -> (drive, cell)
                    for (const auto& c : L["slow"]->cells) {
                        size_t u = c.name.rfind('_');
                        if (u == std::string::npos || u + 1 >= c.name.size()) continue;
                        std::string base = c.name.substr(0, u), tail = c.name.substr(u + 1);
                        if (tail.find_first_not_of("0123456789") != std::string::npos) continue;
                        if (base.find("dlygate") != std::string::npos || !lef.findMacro(c.name) || !lib.find(c.name)) continue;
                        family[base].push_back({std::stoi(tail), c.name});
                    }
                    for (auto& f : family) std::sort(f.second.begin(), f.second.end());
                    auto nextSize = [&](const std::string& name) -> std::string {
                        size_t u = name.rfind('_');
                        if (u == std::string::npos) return "";
                        auto it = family.find(name.substr(0, u));
                        if (it == family.end()) return "";
                        for (size_t k = 0; k + 1 < it->second.size(); ++k)
                            if (it->second[k].second == name) return it->second[k + 1].second;
                        return "";
                    };
                    auto resize = [&](int i, const std::string& to) {
                        auto& inst = netlist.instances[i];
                        const LibCell* c = lib.find(to);
                        std::vector<int> pn(c->pins.size(), -1);
                        for (size_t k = 0; k < inst.cell->pins.size(); ++k) {
                            int q = pinOf(c, inst.cell->pins[k].name);
                            if (q >= 0) pn[q] = inst.pin_net[k];
                        }
                        inst.cell = c;
                        inst.pin_net = std::move(pn);
                        fp.components[i].macro = lef.findMacro(to);
                    };
                    auto better = [](const TimingResult& a, const TimingResult& b) {   // a improves on b
                        return (a.tns_setup > b.tns_setup + 1e-6 && a.wns_setup >= b.wns_setup - 1.0) ||
                               (a.wns_setup > b.wns_setup + 1.0 && a.tns_setup >= b.tns_setup * 1.02);
                    };
                    const LibCell* buf2 = lib.find("sg13cmos5l_buf_2");
                    const LibCell* buf4 = lib.find("sg13cmos5l_buf_4");
                    int serial = 0;
                    for (int round = 1; round <= 12 && t.setup_violations; ++round) {
                        // drivers and loads of every net; each instance's slack as a load (rebuilt after
                        // sizing: a bigger cell may order its pins differently)
                        std::vector<int> driver;
                        std::vector<std::vector<std::pair<int, int>>> loads;
                        std::vector<double> inst_slack;
                        auto connectivity = [&]() {
                            driver.assign(netlist.netCount(), -1);
                            loads.assign(netlist.netCount(), {});
                            inst_slack.assign(netlist.instances.size(), 1e30);
                            for (size_t i = 0; i < netlist.instances.size(); ++i) {
                                const auto& inst = netlist.instances[i];
                                for (size_t k = 0; k < inst.cell->pins.size(); ++k) {
                                    int n = inst.pin_net[k];
                                    if (n <= CellNetlist::kConst1) continue;
                                    if (inst.cell->pins[k].dir == PinDir::OUTPUT) {
                                        driver[n] = static_cast<int>(i);
                                        if (static_cast<size_t>(n) < t.net_setup_slack.size()) inst_slack[i] = std::min(inst_slack[i], t.net_setup_slack[n]);
                                    } else {
                                        loads[n].push_back({static_cast<int>(i), static_cast<int>(k)});
                                    }
                                }
                            }
                            for (const auto& e : t.endpoints)
                                if (e.max && e.inst >= 0) inst_slack[e.inst] = std::min(inst_slack[e.inst], e.slack);
                        };
                        connectivity();
                        std::vector<std::pair<double, int>> failing;   // (slack, net), worst first
                        for (size_t n = 2; n < t.net_setup_slack.size(); ++n)
                            if (t.net_setup_slack[n] < 0 && driver[n] >= 0) failing.push_back({t.net_setup_slack[n], static_cast<int>(n)});
                        std::sort(failing.begin(), failing.end());
                        bool progress_made = false;
                        auto tryBatch = [&](const char* what, auto apply) -> int {
                            for (double frac : {1.0, 0.25}) {
                                CellNetlist nl_save = netlist;
                                std::vector<FpComponent> fp_save = fp.components;
                                int done = apply(frac);
                                if (!done) return 0;
                                TimingResult t2 = timeSlowEst();
                                if (better(t2, t)) {
                                    progress::log("setup repair %d: %s %d (%s), setup at slow %.0f ps, TNS %.0f ps (%d failing)", round, what, done,
                                                  frac < 1 ? "the worst quarter" : "all", t2.wns_setup, t2.tns_setup, t2.setup_violations);
                                    t = std::move(t2);
                                    progress_made = true;
                                    return done;
                                }
                                netlist = std::move(nl_save);
                                fp.components = std::move(fp_save);
                            }
                            return 0;
                        };
                        // 1. sizing
                        std::vector<int> grow;
                        {
                            std::set<int> seen;
                            for (const auto& [sl, n] : failing) {
                                int d = driver[n];
                                if (fp.components[d].fixed || fp.components[d].macro->cls == MacroClass::BLOCK || !seen.insert(d).second) continue;
                                if (!nextSize(netlist.instances[d].cell->name).empty()) grow.push_back(d);
                            }
                        }
                        srp.sized += tryBatch("cells sized up", [&](double frac) {
                            size_t k = std::max<size_t>(1, static_cast<size_t>(grow.size() * frac));
                            int done = 0;
                            for (size_t q = 0; q < grow.size() && q < k; ++q) {
                                resize(grow[q], nextSize(netlist.instances[grow[q]].cell->name));
                                done++;
                            }
                            return done;
                        });
                        // 2. load isolation
                        connectivity();
                        if (buf2 && buf4) {
                            const double plenty = 0.1 * period;
                            srp.buffers += tryBatch("loads moved behind buffers on", [&](double frac) {
                                size_t k = std::max<size_t>(1, static_cast<size_t>(failing.size() * frac));
                                int done = 0;
                                for (size_t q = 0; q < failing.size() && q < k; ++q) {
                                    auto [sl, n] = failing[q];
                                    if (n >= static_cast<int>(loads.size()) || loads[n].size() < 3) continue;
                                    std::vector<std::pair<int, int>> move;
                                    for (const auto& ld : loads[n])
                                        if (inst_slack[ld.first] > sl + plenty && !fp.components[ld.first].fixed &&
                                            fp.components[ld.first].macro->cls != MacroClass::BLOCK)
                                            move.push_back(ld);
                                    if (move.size() < 2 || move.size() == loads[n].size()) continue;
                                    const LibCell* bc = move.size() > 8 ? buf4 : buf2;
                                    int nn = netlist.addNet("setup_iso_net_" + std::to_string(serial));
                                    CellNetlist::Instance b;
                                    b.name = "setup_iso_buf_" + std::to_string(serial++);
                                    b.cell = bc;
                                    b.pin_net.assign(bc->pins.size(), -1);
                                    Dbu cx = 0, cy = 0;
                                    for (const auto& ld : move) {
                                        netlist.instances[ld.first].pin_net[ld.second] = nn;
                                        cx += fp.components[ld.first].x / static_cast<Dbu>(move.size());
                                        cy += fp.components[ld.first].y / static_cast<Dbu>(move.size());
                                    }
                                    for (size_t p = 0; p < bc->pins.size(); ++p) b.pin_net[p] = bc->pins[p].dir == PinDir::OUTPUT ? nn : n;
                                    netlist.instances.push_back(std::move(b));
                                    FpComponent c;
                                    c.instance = static_cast<int>(netlist.instances.size()) - 1;
                                    c.macro = lef.findMacro(bc->name);
                                    c.placed = true;
                                    c.x = cx;
                                    c.y = cy;
                                    fp.components.push_back(c);
                                    done++;
                                }
                                return done;
                            });
                        }
                        srp.rounds = round;
                        if (!progress_made) break;
                    }
                    if (srp.sized || srp.buffers) {
                        pr = placeDesign(fp, netlist, lef, popt);
                        for (const auto& p : checkPlacement(fp, netlist, lef)) problems.push_back(p);
                        t = timeSlowEst();
                        progress::log("setup repair: placed again, setup at slow %.0f ps, TNS %.0f ps (%d failing), HPWL %.0f um", t.wns_setup, t.tns_setup,
                                      t.setup_violations, pr.hpwl_final);
                    }
                    srp.wns = t.wns_setup;
                    srp.tns = t.tns_setup;
                    srp.fail = t.setup_violations;
                }
                srp.ms = ms(ts0, std::chrono::steady_clock::now());
                srp.ran = true;
            }
            if (cts && problems.empty()) {
                auto tc = std::chrono::steady_clock::now();
                loadCorners();
                const auto& clocks = S["slow"].clocks;
                cts_clock = clocks.empty() ? -1 : clockNet(netlist, clocks[0].sources);
                if (cts_clock < 0) problems.push_back("-cts: the SDC clock has no source port in the netlist");
                else {
                    rebuildClock();
                    cts_old = cts_res.removed;
                    progress::log("clock tree: %d clock pins, %d buffers in %d levels (%d buffers of the old tree taken out)", cts_res.sinks, cts_res.buffers,
                                  cts_res.levels, cts_res.removed);
                    if (fix_hold && useful_skew) {
                        std::map<std::string, double> pad_ps;
                        for (const std::string& c : names) pad_ps[c] = padDelay(*L[c], copt);
                        // rounds: time, solve, rebuild; the best round (least hold violation over the
                        // three corners) is kept, since the worst paths move as the clocks do
                        SkewMemory memory;
                        std::unordered_map<std::string, int> best = skew_pads;
                        double best_score = -1e300;
                        for (int it = 1; it <= 6; ++it) {
                            std::stringstream ss;
                            writePlacementSpef(ss, fp, netlist, lef);
                            SpefData est = readSpef(ss);
                            TimerOptions to;
                            to.paths = 0;
                            to.spef = &est;
                            TimingResult tf = timeWith(netlist, "fast", to), tt = timeWith(netlist, "typ", to), ts = timeWith(netlist, "slow", to);
                            double score = ts.setup_violations ? -1e299 : tf.tns_hold + tt.tns_hold + ts.tns_hold;
                            progress::log("useful skew %d: hold %.0f / %.0f / %.0f ps (%d / %d / %d failing), setup at slow %.0f ps, skew %.0f ps", it, tf.wns_hold,
                                          tt.wns_hold, ts.wns_hold, tf.hold_violations, tt.hold_violations, ts.hold_violations, ts.wns_setup, tf.clock_skew);
                            if (score > best_score) { best_score = score; best = skew_pads; }
                            SkewReport rep;
                            auto np = usefulSkew(netlist,
                                                 {{&tf, pad_ps["fast"], true, false, hold_margin}, {&tt, pad_ps["typ"], true, false, 0.0}, {&ts, pad_ps["slow"], true, true, 0.0}},
                                                 skew_pads, max_pads, memory, rep);
                            skew_rep = rep;
                            progress::log("useful skew %d: %d registers, %d pairs (%d need more than %d pads, bounds relaxed by %.1f pads); %d registers get %d pads", it,
                                          rep.registers, rep.pairs, rep.dropped, max_pads, rep.relaxed, rep.padded, rep.pads);
                            if (np == skew_pads) break;
                            skew_pads = std::move(np);
                            rebuildClock();
                        }
                        if (skew_pads != best) {
                            skew_pads = best;
                            rebuildClock();
                            progress::log("useful skew: keeping the best round (%d registers padded)", static_cast<int>(best.size()));
                        }
                    }
                }
                cts_ms = ms(tc, std::chrono::steady_clock::now());
            }
            if (fix_hold && problems.empty()) {
                // most of the hold repair: wires estimated from the placement, so the delay cells are
                // placed before the rows are filled and routed with everything else
                auto th = std::chrono::steady_clock::now();
                loadCorners();
                // passes until nothing is added: a large hold gap needs a chain of several delay cells
                int first_pass = 0;
                for (int pass = 1; pass <= 8; ++pass) {
                    std::stringstream ss;
                    writePlacementSpef(ss, fp, netlist, lef);
                    SpefData est = readSpef(ss);
                    TimerOptions to;
                    to.paths = 0;
                    to.spef = &est;
                    std::set<int> changed;
                    int placed = holdPass(to, changed);
                    hold_pre += placed;
                    progress::log("hold repair before routing, pass %d: %d delay cells placed (wires estimated from the placement)", pass, placed);
                    if (!placed) break;
                    if (pass == 1) first_pass = placed;
                    // a pass that adds under 1% of what the first one did is the tail: the few cells left
                    // are placed after routing, with the real wires, instead of re-placing the design again
                    bool tail = pass > 1 && placed * 100 < first_pass;
                    // place everything again with the delay cells in the netlist: the placer spreads them
                    // like any other cell, instead of packing them all next to the pins they feed
                    pr = placeDesign(fp, netlist, lef, popt);
                    progress::log("placement again with the delay cells: HPWL %.0f um", pr.hpwl_final);
                    if (cts_clock >= 0) rebuildClock();
                    if (tail) break;
                }
                for (const auto& p : checkPlacement(fp, netlist, lef)) problems.push_back(p);
                hold_pre_ms = ms(th, std::chrono::steady_clock::now());
            }
            fill();
        }
        auto t3b = std::chrono::steady_clock::now();
        GrouteResult gr;
        bool routed = route && place && problems.empty();
        if (routed) {
            if (timing_driven && !sdc_path.empty()) {
                // timing-driven routing: nets on failing or nearly failing paths (timed on the final
                // placement) are routed first and take fewer detours
                loadCorners();
                std::stringstream ss;
                writePlacementSpef(ss, fp, netlist, lef);
                SpefData est = readSpef(ss);
                TimerOptions to;
                to.paths = 0;
                to.spef = &est;
                to.net_slack = true;
                TimingResult t = timeWith(netlist, "slow", to);
                const auto& clocks = S["slow"].clocks;
                double near = clocks.empty() ? 0 : 0.05 * clocks[0].period, wns = std::min(t.wns_setup, 0.0);
                gopt.net_criticality.assign(netlist.netCount(), 0.0);
                int critical = 0;
                for (size_t n = 0; n < t.net_setup_slack.size(); ++n) {
                    double sl = t.net_setup_slack[n];
                    if (sl >= near) continue;
                    gopt.net_criticality[n] = std::clamp((near - sl) / (near - wns), 0.05, 1.0);
                    critical++;
                }
                progress::log("timing-driven routing: setup at slow %.0f ps before routing, %d nets critical", t.wns_setup, critical);
            }
            progress::log("global routing: started");
            gr = globalRoute(fp, netlist, lef, gopt);
            progress::log("global routing: done, overflow %ld", gr.overflow_2d);
            // only for an overflow above 0.2% of the gcell edges: detailed routing absorbs a few
            if (congestion_repair && static_cast<double>(gr.overflow_2d) > 0.002 * 2.0 * gr.gx * gr.gy) {
                // Congestion-driven placement, measured: global routing reports how full each gcell's
                // edges are. Cells in gcells that are over capacity count for more area when the design
                // is spread again (in proportion to how far over), so those regions empty out; cells
                // elsewhere are untouched. Placement and global routing run again; the round with the
                // least overflow is kept. Inflation builds up over the rounds where it is still needed.
                auto tc0 = std::chrono::steady_clock::now();
                congestion.overflow0 = gr.overflow_2d;
                std::vector<double> inflation(netlist.instances.size(), 1.0);
                for (int round = 1; round <= 3 && static_cast<double>(gr.overflow_2d) > 0.002 * 2.0 * gr.gx * gr.gy; ++round) {
                    int hot = 0;
                    for (const auto& c : fp.components) {
                        if (c.fixed || c.instance < 0 || c.macro->cls == MacroClass::BLOCK) continue;
                        int gx = std::clamp(static_cast<int>((c.x + c.macro->width / 2 - gr.origin_x) / gr.gcell), 0, gr.gx - 1);
                        int gy = std::clamp(static_cast<int>((c.y + c.macro->height / 2 - gr.origin_y) / gr.gcell), 0, gr.gy - 1);
                        float r = gr.gcell_congestion[static_cast<size_t>(gy) * gr.gx + gx];
                        if (r <= 1.0f) continue;
                        if (static_cast<size_t>(c.instance) >= inflation.size()) inflation.resize(c.instance + 1, 1.0);
                        inflation[c.instance] = std::min(inflation[c.instance] * (1.0 + std::min(1.0, 2.0 * (r - 1.0))), 3.0);
                        hot++;
                    }
                    if (!hot) break;
                    auto comps = fp.components;
                    auto nl_save = netlist;
                    PlaceResult pr_save = pr;
                    auto fillers = fp.fillers;
                    CtsResult cts_save = cts_res;
                    popt.cell_inflation = inflation;
                    pr = placeDesign(fp, netlist, lef, popt);
                    if (cts_clock >= 0) rebuildClock();
                    fp.fillers.clear();
                    fill();
                    GrouteResult g2 = globalRoute(fp, netlist, lef, gopt);
                    progress::log("congestion repair %d: %d cells in over-full gcells inflated; overflow %ld -> %ld, HPWL %.0f um", round, hot, gr.overflow_2d,
                                  g2.overflow_2d, pr.hpwl_final);
                    congestion.rounds = round;
                    if (g2.overflow_2d < gr.overflow_2d) {
                        gr = std::move(g2);
                        congestion.inflated = hot;
                    } else {
                        fp.components = std::move(comps);
                        netlist = std::move(nl_save);
                        pr = pr_save;
                        fp.fillers = std::move(fillers);
                        cts_res = cts_save;
                        break;
                    }
                }
                congestion.overflow = gr.overflow_2d;
                congestion.ran = true;
                congestion.ms = ms(tc0, std::chrono::steady_clock::now());
            }
            if (!guide_path.empty()) {
                std::ofstream g(guide_path);
                if (!g) throw std::runtime_error("cannot write " + guide_path);
                writeGuides(g, gr, netlist, lef);
            }
        }
        auto t3c = std::chrono::steady_clock::now();
        DrouteResult dr;
        AntennaResult ar;
        int antenna_first = 0, diodes = 0, antenna_reroutes = 0, antenna_no_room = 0, antenna_hops = 0;
        double antenna_ms = 0;
        int antenna_checked = 0;
        std::vector<std::string> antenna_left;   // one line per gate still failing
        bool detailed = routed && droute;
        if (detailed) {
            DrouteOptions dopt;
            dopt.threads = threads;
            dopt.deadline = deadline;
            if (const char* w = std::getenv("FASTPNR_ASTAR_WEIGHT")) dopt.astar_weight = std::atof(w);
            if (const char* v = std::getenv("FASTPNR_VIA_COST")) dopt.via_cost = std::atof(v);
            if (const char* v = std::getenv("FASTPNR_OTHER_LAYER")) dopt.other_layer = std::atof(v);
            if (const char* v = std::getenv("FASTPNR_ACCESS_PENALTY")) dopt.access_penalty = std::atof(v);
            if (const char* v = std::getenv("FASTPNR_TOP_VIA")) dopt.top_via_factor = std::atof(v);
            if (const char* v = std::getenv("FASTPNR_WRONG_WAY")) dopt.wrong_way = std::atof(v);
            if (const char* v = std::getenv("FASTPNR_THREADS")) dopt.threads = std::max(1, std::atoi(v));
            progress::log("detailed routing: started");
            dr = detailedRoute(fp, netlist, lef, gr, dopt);
            // ---- Timing after routing, and hold repair with the real wires: the changed nets are routed
            // again with everything else kept
            auto holdAfterRouting = [&](auto& repairAntennas) {
                loadCorners();
                const int max_rounds = 4;
                for (int round = 0; round <= max_rounds; ++round) {
                    std::stringstream ss;
                    writeSpef(ss, fp, netlist, lef, dr);
                    SpefData spef = readSpef(ss);
                    TimerOptions to;
                    to.paths = 0;
                    to.spef = &spef;
                    // where it stands at each corner (fast needs the margin, the others 0)
                    corner_timing.clear();
                    bool ok = true;
                    for (const std::string& c : names) {
                        TimingResult t = timeWith(netlist, c, to);
                        double need = c == "fast" ? hold_margin : 0.0;
                        int below = 0;
                        for (const EndpointSlack& e : t.endpoints) below += e.check == "hold" && e.slack < need;
                        ok &= below == 0;
                        corner_timing.push_back({c, t.wns_setup, t.setup_violations, t.wns_hold, t.hold_violations});
                        progress::log("timing %s: setup %.0f ps (%d failing), hold %.0f ps (%d failing)", c.c_str(), t.wns_setup, t.setup_violations, t.wns_hold,
                                      t.hold_violations);
                    }
                    if (ok || !fix_hold || round == max_rounds) break;
                    std::set<int> changed;
                    int placed = holdPass(to, changed);
                    hold_added += placed;
                    for (const auto& p : checkPlacement(fp, netlist, lef)) progress::log("hold repair: placement problem: %s", p.c_str());
                    if (!placed) break;
                    hold_reroutes++;
                    progress::log("hold repair %d: %d delay cells placed; re-routing %zu nets and the new ones", hold_reroutes, placed, changed.size());
                    fill();
                    DrouteOptions inc = dopt;
                    inc.keep = dr.state;
                    inc.reroute.assign(changed.begin(), changed.end());
                    dr = detailedRoute(fp, netlist, lef, gr, inc);
                    std::vector<int> touched = dr.rerouted;
                    repairAntennas(&touched);
                }
            };
            // Antenna repair, incremental: every other net keeps its routing, only the failing nets are
            // routed again. A net fails first time on a layer below the top: re-route it to climb off that
            // layer near its gates (layer hop). Still failing, or failing on the top layer: a diode beside
            // the gate. Repeat until none are left or a round makes no progress.
            auto ta = std::chrono::steady_clock::now();
            double antenna_scale = 1.0;
            if (const char* v = std::getenv("FASTPNR_ANTENNA_SCALE")) antenna_scale = std::atof(v);
            const int max_rounds = 8;
            double hop_cost = 4.0;   // 0: no layer hop, diodes only
            if (const char* v = std::getenv("FASTPNR_HOP_COST")) hop_cost = std::atof(v);
            const int top_layer = hop_cost > 0 && !dr.wire_layer.empty() ? dr.wire_layer.back() : -1;
            std::unordered_map<int, int> hop;   // netlist net -> layer it climbs off
            std::vector<DrouteOptions::HopSpot> hop_spots;
            // only_first: the nets to check in the first round (nullptr: all); after a partial re-route
            // only the nets it changed can have changed
            // what was tried on each net, for the logs and the summary
            std::unordered_map<int, std::pair<int, int>> antenna_tried;   // net -> (layer hops, diodes)
            auto antennaLine = [&](const AntennaViolation& v) {
                const auto& inst = netlist.instances[v.instance];
                auto t = antenna_tried.count(v.net) ? antenna_tried[v.net] : std::make_pair(0, 0);
                char buf[600];
                snprintf(buf, sizeof buf, "net %s: gate %s/%s on %s, ratio %.0f (limit %.0f); tried %d layer hop%s, %d diode%s", netlist.net_names[v.net].c_str(),
                         inst.name.c_str(), inst.cell->pins[v.pin].name.c_str(), lef.layers[v.layer].name.c_str(), v.ratio, v.limit, t.first, t.first == 1 ? "" : "s",
                         t.second, t.second == 1 ? "" : "s");
                return std::string(buf);
            };
            auto repairAntennas = [&](const std::vector<int>* only_first) {
            size_t last = SIZE_MAX;
            int stuck = 0;
            for (int round = 0; antenna && round < max_rounds; ++round) {
                if (std::chrono::steady_clock::now() >= deadline) {
                    progress::log("antenna: time limit reached, repair stopped");
                    break;
                }
                ar = checkAntennas(fp, netlist, lef, dr, antenna_scale, round ? &dr.rerouted : only_first);
                progress::log("antenna: %zu violations on %d nets (%d nets checked)", ar.violations.size(), ar.nets_failing, ar.nets_checked);
                if (round == 0 && !only_first) { antenna_first = static_cast<int>(ar.violations.size()); antenna_checked = ar.nets_checked; }
                // every failing gate, at most 40 per round
                for (size_t k = 0; k < ar.violations.size() && k < 40; ++k) progress::log("antenna:   %s", antennaLine(ar.violations[k]).c_str());
                if (ar.violations.size() > 40) progress::log("antenna:   ... and %zu more", ar.violations.size() - 40);
                if (ar.violations.empty()) break;
                if (round == max_rounds - 1) { progress::log("antenna: giving up after %d rounds", max_rounds); break; }
                stuck = ar.violations.size() >= last ? stuck + 1 : 0;
                if (stuck >= 2) { progress::log("antenna: giving up, 2 rounds without fewer violations"); break; }
                last = ar.violations.size();
                std::vector<AntennaViolation> need_diode;
                std::unordered_set<int> again;
                int hops = 0;
                std::unordered_set<int> hopped_now;
                for (const AntennaViolation& v : ar.violations) {
                    again.insert(v.net);
                    bool fresh = !hop.count(v.net) || hopped_now.count(v.net);
                    if (v.layer < top_layer && fresh) {
                        if (hopped_now.insert(v.net).second) { hops++; antenna_tried[v.net].first++; }
                        hop[v.net] = std::max(hop.count(v.net) ? hop[v.net] : -1, v.layer);
                        const FpComponent& g = fp.components[v.instance];
                        hop_spots.push_back({v.net, v.layer, g.x + g.macro->width / 2, g.y + g.macro->height / 2});
                    } else {
                        need_diode.push_back(v);   // hopped before and still failing, or on the top layer
                    }
                }
                int no_room = 0, added = 0;
                if (!need_diode.empty()) {
                    size_t before = netlist.instances.size();
                    added = insertAntennaDiodes(fp, netlist, lef, lib, need_diode, "sg13cmos5l_antennanp", no_room);
                    // count the diodes per net: a new diode instance's pin is on the net it protects
                    for (size_t i = before; i < netlist.instances.size(); ++i)
                        for (int n : netlist.instances[i].pin_net)
                            if (n >= 2) antenna_tried[n].second++;
                    if (no_room) progress::log("antenna:   %d gates had no free spot for a diode nearby", no_room);
                    antenna_no_room += no_room;
                    diodes += added;
                    if (added) fill();
                }
                if (!hops && !added) break;
                antenna_hops += hops;
                antenna_reroutes++;
                progress::log("antenna: repair %d, %d nets climb a layer, %d diodes added; re-routing %zu nets", antenna_reroutes, hops, added, again.size());
                DrouteOptions inc = dopt;
                inc.keep = dr.state;
                inc.reroute.assign(again.begin(), again.end());
                inc.hops = hop_spots;
                inc.hop_cost = hop_cost;
                if (const char* v = std::getenv("FASTPNR_HOP_RADIUS")) inc.hop_radius_gcells = std::atof(v);
                dr = detailedRoute(fp, netlist, lef, gr, inc);
            }
            };
            repairAntennas(nullptr);
            antenna_ms = ms(ta, std::chrono::steady_clock::now());
            if (!sdc_path.empty()) {
                auto th = std::chrono::steady_clock::now();
                holdAfterRouting(repairAntennas);
                hold_ms = ms(th, std::chrono::steady_clock::now());
            }
            if (fix_hold)
                for (const auto& c : corner_timing)
                    if (c.hold_fail) problems.push_back(std::to_string(c.hold_fail) + " hold violations left at the " + c.corner + " corner");
            if (antenna && !ar.violations.empty())
                problems.push_back(std::to_string(ar.violations.size()) + " antenna violations left on " + std::to_string(ar.nets_failing) + " nets");
            if (antenna)
                for (const auto& v : ar.violations) antenna_left.push_back(antennaLine(v));
            if (dr.conflicts) problems.push_back(std::to_string(dr.conflicts) + " detailed-routing conflicts left (" + std::to_string(dr.shorts) + " shorts, the rest spacing)");
            if (dr.unrouted) problems.push_back(std::to_string(dr.unrouted) + " nets not fully connected");
        }
        auto t3d = std::chrono::steady_clock::now();
        progress::log("writing outputs");

        if (!out_path.empty()) {
            std::ofstream out(out_path);
            if (!out) throw std::runtime_error("cannot write " + out_path);
            writeDef(out, fp, netlist, lef, detailed ? &dr : nullptr);
        }
        if (!netlist_out_path.empty()) {
            std::ofstream nout(netlist_out_path);
            if (!nout) throw std::runtime_error("cannot write " + netlist_out_path);
            writeCellNetlist(nout, netlist);
        }
        if (!lef_out_path.empty()) {
            std::ofstream lout(lef_out_path);
            if (!lout) throw std::runtime_error("cannot write " + lef_out_path);
            writeLefAbstract(lout, fp, netlist, lef, detailed ? &dr : nullptr);
        }
        if (!spef_path.empty() && detailed) {
            std::ofstream sout(spef_path);
            if (!sout) throw std::runtime_error("cannot write " + spef_path);
            writeSpef(sout, fp, netlist, lef, dr);
        }
        auto t4 = std::chrono::steady_clock::now();

        if (!quiet) {
            auto um = [&](Dbu d) { return lef.toMicrons(d); };
            size_t macros = 0, wires = 0, vias = 0, sites = 0;
            for (const auto& c : fp.components) macros += c.fixed;
            for (const auto& w : fp.special) (w.via >= 0 ? vias : wires)++;
            for (const auto& r : fp.rows) sites += r.count;
            double row_area = sites * um(fp.site->width) * um(fp.site->height);
            std::cout << std::fixed << std::setprecision(2)
                      << "Design      " << netlist.name << ": " << netlist.instances.size() << " cells (" << ties << " tie cells added), "
                      << macros << " macros, " << fp.pins.size() << " pins\n"
                      ;
            for (const auto& c : fp.components) {
                if (!c.fixed || c.macro->cls != MacroClass::BLOCK) continue;
                std::cout << "Macro       " << netlist.instances[c.instance].name << " " << c.macro->name << " at (" << um(c.x) << ", " << um(c.y) << ") "
                          << orientName(c.orient) << "\n";
            }
            std::cout << "Die         " << um(fp.die.width()) << " x " << um(fp.die.height()) << " um\n"
                      << "Core        " << um(fp.core.width()) << " x " << um(fp.core.height()) << " um at (" << um(fp.core.x0) << ", " << um(fp.core.y0)
                      << ")\n"
                      << "Rows        " << fp.rows.size() << " rows, " << sites << " sites\n"
                      << "Utilization " << std::setprecision(1) << 100.0 * fp.cell_area / std::max(row_area, 1e-9) << "% of the rows ("
                      << std::setprecision(2) << fp.cell_area << " um^2 of cells)\n"
                      << "Tracks      " << fp.tracks.size() << " track sets\n"
                      << "Power grid  " << wires << " wires, " << vias << " vias, " << fp.vias.size() << " via types\n";
            for (const auto& n : fp.notes) std::cout << "Note        " << n << "\n";
            if (place && problems.empty()) {
                std::cout << std::setprecision(0) << "Fillers     " << fp.fillers.size() << " filler cells close the gaps between cells\n";
                std::cout << std::setprecision(0) << "Placement   HPWL " << pr.hpwl_global << " um global (" << pr.iterations << " iterations), " << pr.hpwl_legal
                          << " legalized, " << pr.hpwl_final << " detailed\n"
                          << std::setprecision(2) << "            legalization moved cells " << pr.avg_displacement << " um on average, " << pr.max_displacement
                          << " um at most\n";
            }
            if (routed) {
                std::cout << std::setprecision(2) << "Routing     " << gr.gx << " x " << gr.gy << " gcells of " << lef.toMicrons(gr.gcell) << " um, "
                          << gr.routed_nets << " nets routed (" << gr.local_nets << " inside one gcell), " << gr.iterations << " negotiation rounds"
                          << (gr.critical_nets ? ", " + std::to_string(gr.critical_nets) + " timing-critical nets routed first" : std::string())
                          << (gr.stopped_slow ? ", stopped: overflow stopped falling" : std::string()) << "\n";
                std::cout << "            Layer      Dir  Resources  Derated   Demand  Usage   Overflow (max)\n";
                long tr = 0, td = 0, to = 0;
                for (const auto& l : gr.layers) {
                    std::cout << "            " << std::left << std::setw(10) << l.name << " " << (l.horizontal ? "H" : "V") << std::right << std::setw(12)
                              << l.resource_original << std::setw(9) << l.resource << std::setw(9) << l.demand << std::setw(6) << std::setprecision(1)
                              << (l.resource ? 100.0 * l.demand / l.resource : 0.0) << "%" << std::setw(9) << l.overflow << " (" << l.max_overflow << ")\n";
                    tr += l.resource; td += l.demand; to += l.overflow;
                }
                std::cout << "            Total            " << std::setw(19) << tr << std::setw(9) << td << std::setw(6) << std::setprecision(1)
                          << (tr ? 100.0 * td / tr : 0.0) << "%" << std::setw(9) << to << "\n"
                          << std::setprecision(0) << "            wirelength " << gr.wirelength_um << " um, " << gr.vias << " vias, 2D overflow " << gr.overflow_2d << "\n";
            }
            if (detailed) {
                std::cout << std::setprecision(0) << "Detailed    " << dr.nets.size() << " nets, " << dr.wirelength_um << " um of wire, " << dr.vias << " vias, "
                          << dr.iterations << " negotiation rounds; " << dr.conflicts << " conflicts, " << dr.unrouted << " unconnected nets, "
                          << dr.pins_without_access << " pins without access, min-area fixes " << dr.min_area_fixes << " (" << dr.min_area_left << " left), " << dr.notch_fills << " notches filled\n"
                          << std::setprecision(1) << "            time " << ms(t3c, t3d) << " ms (setup " << dr.ms_setup << ", route " << dr.ms_route << ", finish "
                          << dr.ms_finish << ")\n";
                if (dr.conflicts) std::cout << "Note        " << dr.shorts << " of the " << dr.conflicts << " conflicts are shorts (two nets on one node; DRC cannot see them)\n";
                for (const auto& n : dr.notes) std::cout << "Note        " << n << "\n";
                for (const auto& line : antenna_left) std::cout << "Antenna left  " << line << "\n";
                if (antenna)
                    std::cout << std::setprecision(1) << "Antenna     " << antenna_checked << " nets checked: " << antenna_first << " violations, " << antenna_hops
                              << " nets moved up a layer, " << diodes << " diodes inserted (" << antenna_reroutes << " re-routes), " << ar.violations.size()
                              << " left, " << antenna_ms / 1000 << " s"
                              << (antenna_no_room ? ", " + std::to_string(antenna_no_room) + " gates had no room for a diode" : std::string()) << "\n";
                if (tdp.ran)
                    std::cout << std::setprecision(0) << "Timing-driven placement  setup at slow " << tdp.wns0 << " ps, TNS " << tdp.tns0 << " ps (" << tdp.fail0 << " failing)"
                              << (tdp.fail0 ? " -> " + std::to_string(static_cast<long>(tdp.wns)) + " ps, TNS " + std::to_string(static_cast<long>(tdp.tns)) + " ps (" +
                                                 std::to_string(tdp.fail) + " failing) after " + std::to_string(tdp.rounds) + " weighted placements, round " +
                                                 std::to_string(tdp.best_round) + " kept"
                                           : std::string(", nothing to do"))
                              << std::setprecision(1) << ", " << tdp.ms / 1000 << " s\n";
                if (congestion.ran)
                    std::cout << std::setprecision(1) << "Congestion  global-routing overflow " << congestion.overflow0 << " -> " << congestion.overflow << " after "
                              << congestion.rounds << " rounds of re-placement with " << congestion.inflated << " cells in over-full gcells inflated, "
                              << congestion.ms / 1000 << " s\n";
                if (srp.ran)
                    std::cout << std::setprecision(0) << "Setup repair  setup at slow " << srp.wns0 << " ps, TNS " << srp.tns0 << " ps (" << srp.fail0 << " failing)"
                              << (srp.fail0 ? " -> " + std::to_string(static_cast<long>(srp.wns)) + " ps, TNS " + std::to_string(static_cast<long>(srp.tns)) + " ps (" +
                                                  std::to_string(srp.fail) + " failing): " + std::to_string(srp.sized) + " cells sized up, " +
                                                  std::to_string(srp.buffers) + " buffers isolating loads, " + std::to_string(srp.rounds) + " rounds"
                                            : std::string(", nothing to do"))
                              << std::setprecision(1) << ", " << srp.ms / 1000 << " s\n";
                if (cts_clock >= 0)
                    std::cout << std::setprecision(1) << "Clock tree  " << cts_res.sinks << " clock pins, " << cts_res.buffers << " buffers in " << cts_res.levels << " levels, "
                              << cts_res.pads << " pad buffers for useful skew (" << skew_rep.padded << " registers, " << skew_rep.dropped
                              << " hold pairs need delay cells too), " << cts_old << " old buffers taken out, " << cts_ms / 1000 << " s\n";
                if (fix_hold)
                    std::cout << std::setprecision(1) << "Hold repair " << hold_pre + hold_added << " delay cells placed (" << hold_pre << " before routing, "
                              << hold_added << " after it in " << hold_reroutes << " re-routes), " << hold_reverted << " left out because they broke setup, " << hold_no_room
                              << " with no room nearby, " << (hold_pre_ms + hold_ms) / 1000 << " s\n";
                for (const auto& c : corner_timing)
                    std::cout << std::setprecision(0) << "Timing      " << std::left << std::setw(5) << c.corner << std::right << " setup " << c.wns_setup << " ps ("
                              << c.setup_fail << " failing), hold " << c.wns_hold << " ps (" << c.hold_fail << " failing)\n";
            }
            std::cout << std::setprecision(1) << "Time        " << ms(t0, t4) << " ms (LEF " << ms(t0, t1) << ", netlist " << ms(t1, t2) << ", floorplan "
                      << ms(t2, t3) << ", placement " << ms(t3, t3b) << " [global " << pr.ms_global << ", legal " << pr.ms_legal << ", detailed "
                      << pr.ms_detailed << "], routing " << ms(t3b, t3c) << " [capacity " << gr.ms_capacity << ", pattern " << gr.ms_pattern
                      << ", negotiation " << gr.ms_negotiation << ", layers " << gr.ms_layers << "], DEF " << ms(t3c, t4) << ")\n";
        }
        for (const auto& p : problems) std::cerr << "Check failed: " << p << "\n";
        return problems.empty() ? 0 : 1;
    } catch (const std::exception& e) {
        std::cerr << "Error: " << e.what() << "\n";
        return 1;
    }
}
