// Marker-cube mount for the PAROL6 clone's Pneumatic_gripper_holder (Mode A tracking target).
// Units: mm. Frame: the holder's own frame (pneumatic_gripper_link in the URDF):
//   z = tool axis, the holder's lower block ends at z = -37.4 (away from the wrist);
//   the holder disc (wrist side) is at z = 0 .. +1.2.
// Geometry of the holder block taken from model/snapshot/urdf/meshes/parts/Pneumatic_gripper_holder.stl:
//   block x -22.05..22.31, y -19.30..15.30, z -37.4..-16.0
//   through-hole along y at x = 11.89, z = -33.54 (dia ~3.95)
//   through-hole along x at y = -11.07, z = -33.03 (dia ~3.93)
// MEASURE YOUR PRINTED HOLDER and update the block_* values before printing.
//
// Three printed parts, render each with part = "cap" | "cube" | "all":
//   cap  : slips over the block, clamped by two M3 through-bolts in the existing holes;
//          carries a stem on the tool axis.
//   cube : 50 mm cube, 5 marker faces with 0.4 mm label pockets; glues/screws onto the stem.
// The STLs come out in the holder frame; rotate in the slicer:
//   cap : open (rim) side down on the bed, stem up; enable support inside the pocket (the floor bridges ~45 mm).
//   cube: tip face down (its label pocket is only 0.4 mm), socket up; solid with 20-40 % infill.
// PETG or PLA, 4 perimeters. Ream the bolt holes to 3.2 mm.

part = "all";

/* [Holder block (measure)] */
block_x0 = -22.05; block_x1 = 22.31;
block_y0 = -19.30; block_y1 = 15.30;
block_bottom = -37.4;          // block end face, z
hole_y_axis_xz = [11.89, -33.54];   // hole running along y: (x, z)
hole_x_axis_yz = [-11.07, -33.03];  // hole running along x: (y, z)

/* [Cap] */
fit = 0.25;          // clearance per side around the block
wall = 3.0;
cap_depth = 13.0;    // how far the cap reaches up the block (must cover both holes + 3 mm)
floor_t = 4.0;
bolt_d = 3.3;        // M3 clearance
nut_af = 5.7;        // M3 nut across flats + clearance
nut_h = 2.6;

/* [Stem and cube] */
stem_d = 16;
stem_len = 12;       // gap between cap floor and cube face (keeps faces clear of the holder)
cube_e = 50;         // cube edge
cube_hollow = false;  // false: solid model, let the slicer infill it (no internal bridging)
cube_wall = 3;
marker_label = 46.4; // label pocket (46 mm printed label + 0.2 mm per side)
pocket_depth = 0.4;
stem_socket_depth = 10;

$fn = 64;

bx = block_x1 - block_x0; by = block_y1 - block_y0;
bcx = (block_x0 + block_x1) / 2; bcy = (block_y0 + block_y1) / 2;
cap_top = block_bottom + cap_depth;            // z of the cap rim
cap_bottom = block_bottom - floor_t;           // z of the cap floor's outer face
cube_face = cap_bottom - stem_len;             // z of the cube's mount face
cube_centre = cube_face - cube_e / 2;          // on the tool axis (x = y = 0)
echo(str("Cube centre in holder frame: [0, 0, ", cube_centre, "] mm; tip face at z = ", cube_centre - cube_e / 2));

module cap() {
    difference() {
        union() {
            translate([bcx - bx/2 - fit - wall, bcy - by/2 - fit - wall, cap_bottom])
                cube([bx + 2*(fit + wall), by + 2*(fit + wall), cap_top - cap_bottom]);
            // stem on the tool axis
            translate([0, 0, cube_face - stem_socket_depth]) cylinder(d = stem_d, h = cap_bottom - cube_face + stem_socket_depth + 0.01);
        }
        // pocket for the block
        translate([bcx - bx/2 - fit, bcy - by/2 - fit, block_bottom]) cube([bx + 2*fit, by + 2*fit, cap_depth + 1]);
        // bolt along y (through both cap walls and the block), nut trap on +y side
        translate([hole_y_axis_xz[0], 0, hole_y_axis_xz[1]]) rotate([90, 0, 0]) cylinder(d = bolt_d, h = 200, center = true);
        translate([hole_y_axis_xz[0], block_y1 + fit + wall - nut_h + 0.01, hole_y_axis_xz[1]]) rotate([-90, 0, 0]) rotate([0, 0, 30]) cylinder(d = nut_af / cos(30), h = nut_h + 1, $fn = 6);
        // bolt along x, nut trap on +x side
        translate([0, hole_x_axis_yz[0], hole_x_axis_yz[1]]) rotate([0, 90, 0]) cylinder(d = bolt_d, h = 200, center = true);
        translate([block_x1 + fit + wall - nut_h + 0.01, hole_x_axis_yz[0], hole_x_axis_yz[1]]) rotate([0, 90, 0]) rotate([0, 0, 30]) cylinder(d = nut_af / cos(30), h = nut_h + 1, $fn = 6);
        // M3 screw down the stem axis to fix the cube (heat-set insert in the cube socket)
        translate([0, 0, cube_face - stem_socket_depth - 1]) cylinder(d = bolt_d, h = 100);
        // counterbore for the M3x30 socket-head screw, from the pocket side (fit the screw before the cap goes on)
        translate([0, 0, block_bottom - 3.2]) cylinder(d = 6.0, h = 3.3);
    }
}

module cube_body() {
    difference() {
        translate([-cube_e/2, -cube_e/2, cube_centre - cube_e/2]) cube([cube_e, cube_e, cube_e]);
        // hollow (optional)
        if (cube_hollow) translate([-cube_e/2 + cube_wall, -cube_e/2 + cube_wall, cube_centre - cube_e/2 + cube_wall])
            cube([cube_e - 2*cube_wall, cube_e - 2*cube_wall, cube_e - 2*cube_wall]);
        // stem socket in the mount face (+z face, toward the holder)
        translate([0, 0, cube_face - stem_socket_depth]) cylinder(d = stem_d + 0.3, h = stem_socket_depth + 0.01);
        // hole for the M3 heat-set insert below the socket
        translate([0, 0, cube_face - stem_socket_depth - 8.1]) cylinder(d = 4.0, h = 8.2);
        // label pockets on the five marker faces: +x, -x, +y, -y, tip (-z)
        for (s = [-1, 1]) {
            translate([s * (cube_e/2 - pocket_depth/2) , 0, cube_centre]) cube([pocket_depth + 0.02, marker_label, marker_label], center = true);
            translate([0, s * (cube_e/2 - pocket_depth/2), cube_centre]) cube([marker_label, pocket_depth + 0.02, marker_label], center = true);
        }
        translate([0, 0, cube_centre - cube_e/2 + pocket_depth/2]) cube([marker_label, marker_label, pocket_depth + 0.02], center = true);
    }
    // boss with a hole for an M3 heat-set insert (only needed when the cube is hollow)
    if (cube_hollow) difference() {
        translate([0, 0, cube_face - stem_socket_depth - 8]) cylinder(d = 10, h = 8);
        translate([0, 0, cube_face - stem_socket_depth - 8.1]) cylinder(d = 4.0, h = 8.2);
    }
}

if (part == "cap" || part == "all") color("orange") cap();
if (part == "cube" || part == "all") color("white") cube_body();
