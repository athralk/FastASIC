#pragma once
// Antenna check of the routed nets, and diode repair.
//
// While the chip is made, layer by layer, a wire that is connected to a transistor gate but not
// yet to any diffusion collects charge from the plasma etch: too much metal per unit of gate area
// breaks the gate oxide. The tech LEF bounds metal area / gate area per layer (ANTENNAAREARATIO,
// for cut layers here) and summed over the layers so far (ANTENNACUMAREARATIO, for metals), with
// a much higher bound once a driver's diffusion is connected (the ...DIFFAREARATIO tables).
//
// The check follows OpenROAD's antenna checker: for each routing layer L from the bottom up, the
// gate's piece of its net is the metal connected to it through layers up to L only (what exists
// when L is being etched); its ratio on L is that piece's area on L over the gate area of all the
// gates in the piece, and the cumulative ratio adds the ratios of the layers below.
//
// Repair inserts the PDK's antenna diode (a diffusion that drains the charge) beside each failing
// gate, connected to the gate's net; the design is then routed again.
#include "cell_netlist.hpp"
#include "droute.hpp"
#include "floorplan.hpp"
#include "lef.hpp"
#include <map>
#include <string>
#include <vector>

struct AntennaViolation {
    int net = -1;          // netlist net
    int instance = -1;     // the gate's instance
    int pin = -1;          // its pin (index into the cell's pins)
    int layer = -1;        // LEF layer where the ratio is exceeded
    double ratio = 0, limit = 0;
};

struct AntennaResult {
    std::vector<AntennaViolation> violations;   // the worst layer of each failing gate pin
    int nets_checked = 0;
    int nets_failing = 0;
};

// Free spots in the standard-cell rows (gaps between placed cells, fillers not counted), for cells
// added after placement: antenna diodes, hold delay cells
class FreeSites {
public:
    explicit FreeSites(const Floorplan& fp);
    // Nearest free spot for a cell `width` wide to (x, y), within `rows` rows; when the target is a
    // cell, `w` is its width (spots on both sides count). Marks the spot used.
    bool take(Dbu width, Dbu x, Dbu y, Dbu w, Dbu& out_x, Dbu& out_y, Orient& out_orient, int rows = 4);
private:
    const Floorplan& fp_;
    std::map<Dbu, std::vector<std::pair<Dbu, Dbu>>> used_;
    bool isFree(const FpRow& r, Dbu x, Dbu width);
};

// Centre of a placed cell's pin in die coordinates (false when the LEF has no shape for it)
bool pinCentre(const FpComponent& c, const std::string& pin, Dbu& x, Dbu& y);

// limit_scale multiplies every limit (below 1 makes the check stricter: a test hook). With `only`,
// just those netlist nets are checked (the ones a partial re-route changed)
AntennaResult checkAntennas(const Floorplan& fp, const CellNetlist& netlist, const Lef& lef, const DrouteResult& routes, double limit_scale = 1.0,
                            const std::vector<int>* only = nullptr);

// Places one `diode_cell` next to each failing gate (in a free gap of a nearby row) and connects it
// to the gate's net. Fillers are not touched: call insertFillers again afterwards. Returns the
// number of diodes placed; gates with no free spot within a few rows are counted in `no_room`.
int insertAntennaDiodes(Floorplan& fp, CellNetlist& netlist, const Lef& lef, const Library& lib, const std::vector<AntennaViolation>& violations,
                        const std::string& diode_cell, int& no_room);
