#pragma once
// DEF (Design Exchange Format) writer: the design's physical state (die, rows, tracks, components,
// pins, power grid, nets), readable by OpenROAD, KLayout and Magic.
#include "cell_netlist.hpp"
#include "droute.hpp"
#include "floorplan.hpp"
#include "lef.hpp"
#include <ostream>

// With `routes`, every routed net also gets its wires and vias (+ ROUTED)
void writeDef(std::ostream& out, const Floorplan& fp, const CellNetlist& netlist, const Lef& lef, const DrouteResult* routes = nullptr);

// LEF abstract of the whole design as one block (a Tiny Tapeout tile's .lef): its size, every pin
// (signal pins with their antenna areas, the supply pins with every top-layer strap as a port) and
// obstructions: the exact shapes on the layers that carry pins or straps, the bounding box of all
// metal on the layers below
void writeLefAbstract(std::ostream& out, const Floorplan& fp, const CellNetlist& netlist, const Lef& lef, const DrouteResult* routes);
