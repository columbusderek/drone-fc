// Wrist adapter: puts the existing stereo head (stereo_head.scad v0.4: cameras, HAT and Jetson on one
// printed part, captive 1/4"-20 tripod nut in its base) on the PAROL6 clone's Pneumatic_gripper_holder.
// Units: mm.  Frame: the holder's own frame (pneumatic_gripper_link), as in marker_cube_mount.scad:
//   z = tool axis, the holder's lower block ends at z = -37.4 (away from the wrist).
//
// One printed part:
//   cap   : slips over the holder block like the marker-cube cap, clamped by the same two M3 through-bolts
//           in the block's existing lower holes (nuts in traps).
//   plate : the cap's floor, widened; the head's base sits flat on it, held by one 1/4"-20 socket-head
//           screw on the tool axis into the head's tripod nut.  Two rails hug the sides of the head's base
//           (the 112 mm wide part under the Jetson) so it cannot turn on the screw.
// Head as mounted: its across axis (baseline) along holder x, cameras looking along holder -y, the head's
// "up" pointing away from the wrist (holder -z).  The tripod nut sits on the tool axis, which puts the
// head's estimated centre of mass close to it.
//
// Fitting order: 1/4"-20 x 1/2" socket-head screw through the plate from the pocket side, screw it into
// the head's nut with the rails over the base, tighten through the open pocket; then slide the cap over
// the holder block and fit the two M3 bolts.  Print plate face down (pocket up), supports off: the
// counterbore and the pocket are open upward.  PETG or PLA, 4 perimeters, 40 % infill.
// MEASURE the printed head's base width (nominal 112) and the holder block before printing.

part = "print";   // [print, assembly]

/* [Holder block (measure; same as marker_cube_mount.scad)] */
block_x0 = -22.05; block_x1 = 22.31;
block_y0 = -19.30; block_y1 = 15.30;
block_bottom = -37.4;
hole_y_axis_xz = [11.89, -33.54];   // hole running along y: (x, z)
hole_x_axis_yz = [-11.07, -33.03];  // hole running along x: (y, z)

/* [Cap] */
fit = 0.25;
wall = 3.0;
cap_depth = 13.0;
bolt_d = 3.3;          // M3 clearance
nut_af = 5.7;
nut_h = 2.6;

/* [Plate and head] */
floor_t = 10;          // plate thickness under the block (holds the 1/4" screw head below the block)
head_base_w = 112;     // stereo head base width under the Jetson (jet_w + 2 * jet_margin; MEASURE)
head_fit = 0.3;        // clearance per side between the rails and the head's base
rail_w = 4;
rail_h = 4;            // head base is 6 thick
plate_y = [-17, 15];   // plate extent along y (holder frame); the head's base is 112 wide only
                       // more than 17.2 behind the nut, so the rails must stay at y > -17.2
tripod_y_head = 55.2;  // nut position in the head's frame (y from the camera bar's front face)
quarter_d = 6.6;       // 1/4"-20 clearance
quarter_cb_d = 10.2;   // socket head 9.5
quarter_cb_h = 6.6;    // socket head 6.35

/* [Head envelope (stereo_head.scad v0.4, for the assembly view and the collision boxes)] */
head_bar_w = 210; head_d = 123; head_h = 92;

$fn = 64;
eps = 0.01;

bx = block_x1 - block_x0; by = block_y1 - block_y0;
bcx = (block_x0 + block_x1) / 2; bcy = (block_y0 + block_y1) / 2;
cap_top = block_bottom + cap_depth;
plate_face = block_bottom - floor_t;            // z of the face the head sits on
plate_w = head_base_w + 2 * (head_fit + rail_w);
cap_x = [bcx - bx/2 - fit - wall, bcx + bx/2 + fit + wall];
cap_y = [bcy - by/2 - fit - wall, bcy + by/2 + fit + wall];

module adapter() {
    difference() {
        union() {
            // cap walls
            translate([cap_x[0], cap_y[0], plate_face]) cube([cap_x[1] - cap_x[0], cap_y[1] - cap_y[0], cap_top - plate_face]);
            // plate, 45 deg chamfer up to the cap so it prints face down without support
            hull() {
                translate([-plate_w/2, plate_y[0], plate_face]) cube([plate_w, plate_y[1] - plate_y[0], 4]);
                translate([cap_x[0], min(plate_y[0], cap_y[0]), plate_face]) cube([cap_x[1] - cap_x[0], max(plate_y[1], cap_y[1]) - min(plate_y[0], cap_y[0]), floor_t - 1]);
            }
            // rails along y on both sides of the head's base
            for (s = [-1, 1])
                translate([s > 0 ? head_base_w/2 + head_fit : -plate_w/2, plate_y[0], plate_face - rail_h])
                    cube([rail_w, plate_y[1] - plate_y[0], rail_h + eps]);
        }
        // pocket for the holder block
        translate([bcx - bx/2 - fit, bcy - by/2 - fit, block_bottom]) cube([bx + 2*fit, by + 2*fit, cap_depth + 1]);
        // M3 bolt along y, nut trap on +y
        translate([hole_y_axis_xz[0], 0, hole_y_axis_xz[1]]) rotate([90, 0, 0]) cylinder(d = bolt_d, h = 200, center = true);
        translate([hole_y_axis_xz[0], cap_y[1] - nut_h + eps, hole_y_axis_xz[1]]) rotate([-90, 0, 0]) rotate([0, 0, 30]) cylinder(d = nut_af / cos(30), h = nut_h + 1, $fn = 6);
        // M3 bolt along x, nut trap on +x
        translate([0, hole_x_axis_yz[0], hole_x_axis_yz[1]]) rotate([0, 90, 0]) cylinder(d = bolt_d, h = 200, center = true);
        translate([cap_x[1] - nut_h + eps, hole_x_axis_yz[0], hole_x_axis_yz[1]]) rotate([0, 90, 0]) rotate([0, 0, 30]) cylinder(d = nut_af / cos(30), h = nut_h + 1, $fn = 6);
        // 1/4"-20 screw on the tool axis, counterbored from the pocket side
        translate([0, 0, plate_face - 1]) cylinder(d = quarter_d, h = floor_t + 2);
        translate([0, 0, block_bottom - quarter_cb_h]) cylinder(d = quarter_cb_d, h = quarter_cb_h + eps);
    }
}

// head envelope in the holder frame: head (x, y, z) -> holder (x, y - tripod_y_head, plate_face - z)
module head_ghost() {
    color("lightsteelblue", 0.45) {
        translate([-head_bar_w/2, -tripod_y_head, plate_face - head_h]) cube([head_bar_w, 16, head_h]);   // camera bar + flange
        translate([-head_base_w/2, -tripod_y_head, plate_face - 6]) cube([head_base_w, head_d, 6]);      // base
        translate([-50, -tripod_y_head + 38, plate_face - 45]) cube([100, 79, 39]);                     // Jetson + heatsink
    }
    color("black", 0.8) for (s = [-1, 1]) translate([s * 75, -tripod_y_head, plate_face - 40]) rotate([90, 0, 0]) cylinder(d = 14, h = 4);
}

color("orange") adapter();
if (part == "assembly") head_ghost();

screw_into_head = 12.7 - (floor_t - quarter_cb_h);
echo(str("plate face z = ", plate_face, "; plate ", plate_w, " x ", plate_y[1] - plate_y[0], "; rails inner gap ", head_base_w + 2*head_fit));
echo(str("1/4-20 x 1/2 screw: ", screw_into_head, " mm into the head (base floor 3 + nut 6 = 9; boss top 9, Jetson underside 13.7)",
         screw_into_head >= 8 && screw_into_head <= 12 ? "  OK" : "  <<< CHECK LENGTH"));
echo(str("rails start at y = ", plate_y[0], " vs head's wide part ends at y = ", 38 - tripod_y_head, plate_y[0] > 38 - tripod_y_head ? "  OK" : "  <<< CLASH"));
echo(str("head envelope (holder frame): x +-", head_bar_w/2, ", y ", -tripod_y_head, "..", head_d - tripod_y_head, ", z ", plate_face, "..", plate_face - head_h));
