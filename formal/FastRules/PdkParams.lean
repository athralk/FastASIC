/-
  Tier-0 & Tier-1 PDK geometry and BEOL design rules in Lean 4.
  All coordinates are integer multiples of the manufacturing grid (1 unit = 5 nm on IHP).
  Using Int grid units, axis-aligned Rects, and a closed Layer enum eliminates ~60
  off-grid, non-Manhattan angle, and forbidden-layer DRC rules at the type level.
-/
namespace FastRules

/-- Grid unit in nm (1 grid unit = 5 nm for IHP sg13cmos5l / sg13g2). -/
def gridNm : Int := 5

/-- Closed set of legal BEOL layers for IHP sg13cmos5l (no Metal5, TopMetal2, MIM, ...). -/
inductive Layer where
  | M1 | V1 | M2 | V2 | M3 | V3 | M4 | TV1 | TM1
  deriving DecidableEq, Repr

/-- Axis-aligned rectangle on the 5 nm manufacturing grid (Manhattan-only by type). -/
structure Rect where
  x0 : Int
  y0 : Int
  x1 : Int
  y1 : Int
  deriving DecidableEq, Repr

def Rect.width (r : Rect) : Int := r.x1 - r.x0
def Rect.height (r : Rect) : Int := r.y1 - r.y0
def Rect.area (r : Rect) : Int := r.width * r.height

/-- Squared Euclidean distance between two axis-aligned rectangles (exact Int, no reals). -/
def sqDist (a b : Rect) : Int :=
  let dx := max 0 (max (a.x0 - b.x1) (b.x0 - a.x1))
  let dy := max 0 (max (a.y0 - b.y1) (b.y0 - a.y1))
  dx * dx + dy * dy

/-- Reflect a rectangle horizontally inside a cell of width W (FN / S mirroring). -/
def Rect.mirrorX (W : Int) (r : Rect) : Rect :=
  { x0 := W - r.x1, y0 := r.y0, x1 := W - r.x0, y1 := r.y1 }

/-- Translate a rectangle by (tx, ty) grid units. -/
def Rect.translate (tx ty : Int) (r : Rect) : Rect :=
  { x0 := r.x0 + tx, y0 := r.y0 + ty, x1 := r.x1 + tx, y1 := r.y1 + ty }

/-- Parametric BEOL design-rule table in 5 nm grid units (area in 25 nm^2 units). -/
structure PdkParams where
  name        : String
  m1Width     : Int   -- min M1 width
  m1Space     : Int   -- base M1 spacing
  m1SpaceWide : Int   -- wide-wire PRL spacing (e.g. to 0.44 um rails)
  m1Area      : Int   -- min M1 area in grid^2 units
  m1Pitch     : Int   -- M1 / M3 track pitch (Y)
  m2Width     : Int   -- min M2..M4 width
  m2Drawn     : Int   -- fastpnr drawn pad-width NDR on M2/M3
  m2Space     : Int   -- base M2..M4 spacing
  m2SpaceWide : Int   -- wide-wire PRL spacing on M2..M4
  m2Area      : Int   -- min M2..M4 area in grid^2 units
  m2Pitch     : Int   -- M2 / M4 track pitch (X)
  m3Pitch     : Int   -- M3 track pitch (Y)
  cutSize     : Int   -- exact Via1..Via3 cut width/height
  cutSpace    : Int   -- base cut-to-cut spacing
  cutSpaceArr : Int   -- V1.b1 >=4x4 array spacing
  viaPadCross : Int   -- via pad width across preferred direction (cut + 2*encSide, rounded to drawn)
  viaPadAlong : Int   -- via pad length along preferred direction (cut + 2*encEnd)
  railWidth   : Int   -- stdcell M1 VDD/VSS rail width
  rowHeight   : Int   -- stdcell row height (9 * m1Pitch)
  siteWidth   : Int   -- stdcell site width (= m2Pitch)
  antMaxRatio : Int   -- Ant.b cumulative metal/gate ratio threshold

/-- Exact parameters from ~/ttsetup/pdk/ihp-sg13cmos5l/libs.ref/sg13cmos5l_stdcell/lef/sg13cmos5l_tech.lef
    (all lengths divided by 5 nm; areas divided by 25 nm^2). -/
def ihpSg13cmos5l : PdkParams := {
  name        := "ihp-sg13cmos5l"
  m1Width     := 32     -- 0.160 um
  m1Space     := 36     -- 0.180 um
  m1SpaceWide := 44     -- 0.220 um (W >= 0.30 & PRL >= 1.0)
  m1Area      := 3600   -- 0.090 um^2 = 90000 nm^2 / 25
  m1Pitch     := 84     -- 0.420 um
  m2Width     := 40     -- 0.200 um
  m2Drawn     := 42     -- 0.210 um (fastpnr FASTPNR_PAD_WIDTH NDR)
  m2Space     := 42     -- 0.210 um
  m2SpaceWide := 48     -- 0.240 um (W >= 0.39 & PRL >= 1.0)
  m2Area      := 5760   -- 0.144 um^2 = 144000 nm^2 / 25
  m2Pitch     := 96     -- 0.480 um
  m3Pitch     := 84     -- 0.420 um
  cutSize     := 38     -- 0.190 um
  cutSpace    := 44     -- 0.220 um
  cutSpaceArr := 58     -- 0.290 um
  viaPadCross := 42     -- 0.210 um (Via2/Via3 bottom pad width = 0.210 um; Via1 top = 0.200 <= 0.210)
  viaPadAlong := 58     -- 0.290 um (0.190 + 2*0.050 endcap)
  railWidth   := 88     -- 0.440 um
  rowHeight   := 756    -- 3.780 um = 9 * 0.420 um
  siteWidth   := 96     -- 0.480 um = 1 * 0.480 um
  antMaxRatio := 200    -- Ant.b cumulative ratio
}

/-- IHP sg13g2 shares identical M1-M4/Via1-3 BEOL parameters. -/
def ihpSg13g2 : PdkParams := { ihpSg13cmos5l with name := "ihp-sg13g2" }

/-- Euclidean spacing predicate for two different-net rectangles. -/
def spaceOk (minSpace : Int) (a b : Rect) : Prop :=
  sqDist a b ≥ minSpace * minSpace

/-- Minimum width predicate for a single rectangle. -/
def widthOk (minW : Int) (r : Rect) : Prop :=
  r.width ≥ minW ∧ r.height ≥ minW

/-- Minimum area predicate for a single rectangle. -/
def minAreaOk (minA : Int) (r : Rect) : Prop :=
  r.area ≥ minA

/-- Signoff V1.b1 array spacing predicate (matches sg13cmos5l_maximal.drc):
    an m x n cut array with pitch gaps gx, gy is deck-legal iff base cutSpace holds
    on both axes AND if m >= 4 && n >= 4 then at least one axis has gap >= cutSpaceArr. -/
def viaArrayDeckOk (p : PdkParams) (m n gx gy : Int) : Prop :=
  gx ≥ p.cutSpace ∧ gy ≥ p.cutSpace ∧
  (m ≥ 4 → n ≥ 4 → gx ≥ p.cutSpaceArr ∨ gy ≥ p.cutSpaceArr)

end FastRules
