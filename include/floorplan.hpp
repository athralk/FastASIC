#pragma once
// Floorplan: die and core outline, placement rows, routing tracks, I/O pins, macro placement and
// the power grid (PDN). The result is written as DEF (def.hpp) for placement and routing.
#include "cell_netlist.hpp"
#include "lef.hpp"
#include <string>
#include <vector>

enum class Orient { N, S, FN, FS };
const char* orientName(Orient o);

// A macro's fixed position: lower-left corner of its placed outline, and its orientation
struct MacroPlace {
    int instance = -1;    // index into CellNetlist::instances
    Dbu x = 0, y = 0;
    Orient orient = Orient::N;
};

struct FloorplanOptions {
    double utilization = 0.5;     // standard-cell area / core area
    double aspect = 1.0;          // core height / width
    double core_margin = 10.0;    // um between the die edge and the core (I/O pins and routing go here)
    double die_width = 0, die_height = 0;   // um; both set: a fixed die, overriding utilization
    double macro_halo = 10.0;     // um kept free of standard cells around each macro
    std::string site = "CoreSite";
    std::string tracks_file;      // LibreLane tracks.info ("layer X|Y offset pitch"); empty: from the LEF
    std::string pin_hlayer = "Metal3", pin_vlayer = "Metal2";   // pins on left/right, top/bottom edges
    std::string tt_template;      // IHP Tiny Tapeout tile DEF (die, signal pins and supply names)
    bool pdn = true;
    std::string rail_layer = "Metal1", strap_layer = "Metal4", top_layer = "TopMetal1";
    double rail_width = 0.44;     // um, Metal1 follow-pin rails along the rows
    double strap_width = 2.2, strap_pitch = 75.0;   // um, vertical Metal4 straps
    // Width of the rail-to-strap via stacks: narrower than the strap, so their Metal2/Metal3 pads
    // leave more of the tracks under each strap free for signal wiring (two cuts per layer still fit)
    double rail_via_width = 0.96;
    double top_width = 3.2, top_pitch = 75.0;       // um, horizontal TopMetal1 straps (top_layer empty: none)
    // Strap placement: the first power strap's centre this far (um) right of the core edge, the ground
    // strap of each pair strap_spacing um beside it (edge to edge); negative: a quarter and a half
    // pitch. snap_straps puts each centre on the strap layer's nearest track.
    double strap_offset = -1, strap_spacing = -1;
    bool snap_straps = true;
    std::string power_net = "VDD", ground_net = "VSS";   // supply net names in the DEF
    bool power_pin_per_strap = false;   // each top-layer strap a port of the supply pin (a block's abstract)
    // Macros on a grid without a top layer (a Tiny Tapeout tile): no strap is cut around a macro; the
    // straps over a macro run the full core height centred on the macro's own power columns on the
    // strap layer, and the regular straps keep clear of it
    bool macro_column_straps = false;
    // A block template DEF (Tiny Tapeout's tt_block_<tile>_pgvdd.def): die, rows, tracks and the exact
    // pins come from it instead of being sized and spread here
    std::string template_def;
    // Template macro placement. Empty: the macros go side by side along the bottom edge in netlist
    // order, then on the top edge (planTemplateMacros chooses better ones from connectivity)
    std::vector<MacroPlace> macro_places;
    // Macros left unplaced, nothing cut around them, for a first placement of the cells alone
    bool defer_macros = false;
    // Least clear height between a bottom-edge and a top-edge macro whose pins face each other
    double macro_pin_band = 100.0;
    std::string tie_lo = "sg13cmos5l_tielo", tie_hi = "sg13cmos5l_tiehi";
};

struct FpRow {
    std::string name;
    Dbu x = 0, y = 0;     // origin of the first site
    int count = 0;        // sites
    Orient orient = Orient::N;
};

struct FpTracks {
    int layer = -1;
    bool x = true;        // TRACKS X: vertical lines at x = start + k * step
    Dbu start = 0, step = 0;
    int count = 0;
};

struct FpPin {
    int port_bit = -1;    // index into CellNetlist::port_bits
    int layer = -1;
    Dbu x = 0, y = 0;     // DEF placement point (on the die edge)
    Rect shape;           // relative to (x, y)
    char side = 'L';      // L R B T
};

struct FpComponent {
    int instance = -1;    // index into CellNetlist::instances
    const LefMacro* macro = nullptr;
    bool placed = false, fixed = false;
    Dbu x = 0, y = 0;
    Orient orient = Orient::N;
};

// A special (power) wire segment, or a via when `via` >= 0
struct FpSpecialWire {
    int net = 0;          // 0 VDD, 1 VSS
    int layer = -1;
    Dbu width = 0;
    Dbu x0 = 0, y0 = 0, x1 = 0, y1 = 0;
    int via = -1;         // index into Floorplan::vias: a via placed at (x0, y0)
    bool followpin = false;
};

// A filler cell (no netlist instance): fills a gap in a row so N-wells and implants stay continuous
struct FpFiller {
    const LefMacro* macro = nullptr;
    Dbu x = 0, y = 0;
    Orient orient = Orient::N;
};

struct FpVia {
    std::string name;
    std::vector<LefShape> shapes;   // relative to the via centre
};

struct Floorplan {
    std::string design;
    std::string supplies[2] = {"VDD", "VSS"};   // supply net names (index = FpSpecialWire::net)
    bool power_pin_per_strap = false;
    bool tt_tile = false;   // a Tiny Tapeout tile from -tt-template: Metal4 stripes, pins fixed
    int dbu = 1000;
    Rect die, core;
    const LefSite* site = nullptr;
    std::vector<FpRow> rows;
    std::vector<FpTracks> tracks;
    std::vector<FpPin> pins;
    std::vector<FpComponent> components;   // one per netlist instance, same order
    std::vector<FpFiller> fillers;
    std::vector<FpVia> vias;
    std::vector<FpSpecialWire> special;
    std::vector<Rect> macro_blockages;     // macro outline plus halo
    std::vector<std::string> notes;
    double cell_area = 0, macro_area = 0;  // um^2
    int tie_cells = 0;
};

// Replaces constant connections (1'b0 / 1'b1 on cell pins and output ports) with tie cells,
// one per load, as OpenROAD's insert_tiecells does. Returns the number of tie cells added.
int insertTieCells(CellNetlist& netlist, const Library& lib, const std::string& tie_lo, const std::string& tie_hi);

Floorplan buildFloorplan(const CellNetlist& netlist, const Lef& lef, const FloorplanOptions& options);

// Fills every gap in every row with filler cells (widest first). Returns the number added.
// decap_cells go in first wherever one fits (decoupling capacitance on the supply, as LibreLane's
// fill step does), the filler cells close what is left.
int insertFillers(Floorplan& fp, const Lef& lef, const std::vector<std::string>& filler_cells,
                  const std::vector<std::string>& decap_cells = {});

// Macro placement on a template tile (all I/O pins on the top edge) from connectivity. fp0 is a
// floorplan whose standard cells are globally placed (PlaceOptions::global_only), with the macros
// deferred or placed. The macros stay packed as in netlist order: side by side along the bottom
// edge (FS or S: pins up), the rest on the top edge clear of the I/O pins (N or FN: pins down),
// halos apart, facing macros at least macro_pin_band apart. The choice of which macro takes which
// slot, which end the row is packed from and each macro's x-mirror minimises the wirelength of the
// macros' nets plus the cells the macros push aside. Returns up to `count` distinct plans, best
// estimate first (the estimate cannot see how crowded the logic gets, so the caller times each
// one with a real placement); empty when the macros do not fit.
std::vector<std::vector<MacroPlace>> planTemplateMacros(const Floorplan& fp0, const CellNetlist& netlist, const Lef& lef, const FloorplanOptions& options,
                                                        size_t count = 3);

// Tiny Tapeout settings for an IHP sg13cmos5l tile: Metal4 stripes only (TopMetal1 is the chip's),
// 2.1 um wide at a 50 um pitch, VPWR/VGND, placed as LibreLane places them for Tiny Tapeout
void applyTinyTapeoutPdn(FloorplanOptions& options);

// Consistency checks (pins on tracks and inside the die, rows inside the core and clear of
// macros, ...). Returns the problems found; empty when the floorplan is sound.
std::vector<std::string> checkFloorplan(const Floorplan& fp, const CellNetlist& netlist, const Lef& lef);
