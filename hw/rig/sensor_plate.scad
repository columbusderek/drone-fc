// drone-fc sensor test plate v0.4 (D0-D2): one printed plate that carries the NUCLEO-H753ZI,
// the IMU, baro, GPS + compass mast and the RC receiver, so the whole FC sensor set can sit on
// the bench or bolt to the PAROL6 wrist as one rigid unit.  Units: mm.
//
// Frame (plate frame, top view): +x = FORWARD (arrow on the plate, = drone body +x),
// +y = LEFT, z = up, origin = centre of the 1/4"-20 mount on the plate's bottom face.
// Body FRD is then x_body = +x, y_body = -y, z_body = -z (the firmware's IMU rotation is
// calibrated on the arm in D2 anyway; this only fixes the nominal axes).
//
// Mount: captive 1/4"-20 hex nut in a boss on top of the plate, at the origin.
//   bench: any camera tripod / 1/4"-20 stand (same as the stereo head).
//   arm  : part = "arm_adapter" clamps on the Pneumatic_gripper_holder like the marker-cube
//          cap and carries a 1/4"-20 bolt as a stud; two M3 screws through arc slots then
//          lock the plate's rotation.
//
// Printed parts, all printed as modelled (flat face down, no supports):
//   part = "plate" | "imu_carrier" | "baro_carrier" | "gps_mast" | "arm_adapter" | "assembly"
//
// Board values come from the vendor CAD in C:\Projects\parol6\cad (v0.2): the Nucleo STEP, the
// Grove BMI088 Eagle board file, the Holybro Micro M10 STEP, the Adafruit BMP58x STEP, the FS-iA6B
// STEP and the PAROL6 Pneumatic_gripper_holder STEP.
// Check the real boards with calipers before printing; the fits have only 0.2-0.25 mm play.

part = "assembly";   // [plate, imu_carrier, baro_carrier, gps_mast, arm_adapter, assembly]

/* [Plate] */
plate_x0 = -80;  plate_x1 = 72;     // rear .. front edge
plate_y0 = -97;  plate_y1 = 97;     // right .. left edge
plate_t  = 5;
corner_r = 6;

/* [Mount] */
nut_af    = 11.3;    // 1/4"-20 hex nut is 7/16" (11.11) across flats + clearance
nut_h     = 6;
nut_floor = 3;       // plastic under the nut
boss_d    = 22;
bolt_d    = 6.8;
lock_r    = 28;      // radius of the two M3 lock screws (arm adapter)
lock_ang  = 64;      // their angles from +x: +lock_ang and -lock_ang
lock_slot = 12;      // +/- degrees of slot travel (to square the plate up)

/* [Boards (from vendor CAD)] */
// NUCLEO-H753ZI (MB1364): 133.34 x 70 x 1.6 mm.  Mounting holes from ST's STEP model: one in each
// corner, 2.0 mm in from both edges (model hole 4.0 mm; M3).  The ST-LINK USB end points to +y
// (plate left), so CN11 runs along the rear edge and CN12 along the front edge (UM2407: CN11 is
// on the left with the ST-LINK end up).  Parts and morpho pin tails reach 8.4 mm under the board.
nuc_l = 133.34; nuc_w = 70.0; nuc_t = 1.6;
nuc_x0 = -78;                 // rear edge of the board on the plate (long side along y)
nuc_holes = [[2, 2], [2, 131.34], [68, 2], [68, 131.34]];   // [across, along] from the board's rear/right corner
nuc_standoff_h = 15;          // clears the 8.4 mm of parts and pin tails under the board
nuc_hole_d = 2.8;             // M3 self-tap pilot in PETG
// Grove BMI088 v1.0, from Seeed's Eagle file.  Board frame (Eagle, top view): +x toward the
// single-tab end where the chip is, connector at -x.  Body 40 x 20 mm plus three round tabs.
grove_x0 = -20.635; grove_x1 = 19.365; grove_y0 = -10; grove_y1 = 10; imu_t = 1.6;
grove_holes = [[-10.64, 10.01], [-10.64, -10.01], [19.35, 0]];   // 2.2 mm holes (M2), each in a tab
grove_tab_r = 1.95;
grove_chip = [11.684, 0];     // BMI088 centre
grove_int = [[17.78, 6.35], [17.78, 3.81], [17.78, -3.81], [17.78, -6.35]];   // INT1, INT2, INT3, INT4 pads (back)
imu_hole_d = 1.7;             // M2 self-tap pilot
// Mounted chip up, long side along plate y, the silkscreen X arrow forward: the chip's axes are
// the plate's (+x fwd, +y left, +z up).  Carrier frame = plate axes, origin at the chip:
function g2c(p) = [-p[1], p[0] - grove_chip[0]];
imu_c = [36, 0];              // the BMI088 chip on the plate (36 mm ahead of the mount axis)
carrier_screws = [[0, -10], [0, -26]];   // M3 from under the plate; asymmetric, so it fits one way only
// Adafruit BMP58x breakout (BMP581 6407, ordered; the model in cad/ is the BMP585 6413, same board): 25.4 x 17.78, two M2.5 holes
// on one long edge, 2.54 mm in.
baro_w = 17.78; baro_l = 25.4;
baro_holes = [[2.54, 2.54], [2.54, 22.86]];   // [across, along] from the board's rear/right corner
baro_hole_d = 2.1;            // M2.5 self-tap pilot
baro_c = [36, -50];
baro_standoff_h = 10;         // free room under the baro board (header tails, solder joints)
// FS-iA6B receiver (cad/flysky ia6b.stp): case 47.1 x 26.2 x 15.0.  The servo/i-BUS pins sit in
// a well open at one end face (plugs push in lengthways, over the full 15 mm height); the two
// antennas leave the corners of the other end.  The cradle has side walls only, both ends open:
// header end to the rear (wires to CN12-19), antennas forward.  Held by a cable tie.
rx_l = 47.1; rx_w = 26.2; rx_h = 15;
rx_c = [38, 63];
// Bus board: stripboard ~20 x 30, 5 strips x 4 pins (3V3, 5V, GND, SCL, SDA), two M3 holes
// 22 mm apart.  Sits beside CN12's I2C1 pins (PB8/PB9 at CN12-3/5, about y = +31).
bus_c = [4, 32]; bus_w = 20; bus_l = 30; bus_hole_dy = 11; bus_standoff_h = 5;
// GPS + compass mast
mast_c = [50, -76];
mast_h = 60;          // keeps the compass ~60 mm above the Nucleo and its USB cable
// Holybro Micro M10 PCBA (STEP): 31 x 25 mm, 8.2 mm over the patch; two 1.5 mm holes beside the
// GH connector at 1.5 mm from that end, 22 mm apart.  Its antenna arrow points away from the
// connector, so the connector faces the rear (-x) and the arrow forward.
gps_l = 31; gps_w = 25; gps_h = 8.2;
gps_holes = [[-gps_l/2 + 1.5, 11], [-gps_l/2 + 1.5, -11]];   // relative to the module centre
gps_pad_l = 42; gps_pad_w = 34;    // pad under the module (x, y)
gps_post_h = 3;                    // clears parts under the GPS board

/* [IMU carrier] */
carrier_t = 5;        // base thickness
imu_standoff_h = 10;  // free room under the Grove board for soldered wires
imu_post_d1 = 8; imu_post_d2 = 5;    // standoff diameter at the base / under the board
carrier_ties = [-31, -3];            // cable-tie anchors, y in the carrier frame
fit = 0.2;

/* [Labels] */
label_size = 4;       // engraved text height
label_font = "Liberation Sans:style=Bold";
label_depth = 0.6;
// Engraved beside each board, clear of its footprint, so they stay readable with the boards on.
// [text, x, y, halign]
plate_labels = [
    ["NUCLEO-H753ZI", -50, -76, "center"],
    ["BUS", 4, 50, "center"],
    ["RECEIVER FS-iA6B", 68, 90, "right"],
    ["IMU BMI088", 33, 14.5, "center"],
    ["BARO", 46.5, -47, "left"],
    ["BMP581", 46.5, -53, "left"],
    ["GPS + COMPASS", 27, -76, "right"],
    ["M10 (on mast)", 27, -82, "right"],
];

$fn = 48;

// ---------------------------------------------------------------- helpers
module rounded_rect(x0, x1, y0, y1, r, h) {
    hull() for (x = [x0 + r, x1 - r], y = [y0 + r, y1 - r]) translate([x, y, 0]) cylinder(r = r, h = h);
}
module arc_slot(r, a0, a1, w, h) {
    for (a = [a0 : 2 : a1 - 2]) hull() {
        rotate(a) translate([r, 0, 0]) cylinder(d = w, h = h);
        rotate(a + 2) translate([r, 0, 0]) cylinder(d = w, h = h);
    }
}
// Nucleo frame: [across (plate x), along (plate y)] -> plate xy
function nuc_xy(p) = [nuc_x0 + p[0], -nuc_l / 2 + p[1]];

// ---------------------------------------------------------------- plate
module labels_2d() {
    for (l = plate_labels) translate([l[1], l[2]]) text(l[0], size = label_size, font = label_font, halign = l[3]);
}
module plate() {
    difference() {
        union() {
            rounded_rect(plate_x0, plate_x1, plate_y0, plate_y1, corner_r, plate_t);
            cylinder(d = boss_d, h = plate_t + nut_floor + nut_h);                       // nut boss
            for (h = nuc_holes) translate(concat(nuc_xy(h), 0)) cylinder(d = 7, h = plate_t + nuc_standoff_h);
            translate(concat(mast_c, 0)) cylinder(d = 16, h = plate_t + 6);                // mast socket
            for (s = [-1, 1]) translate([bus_c[0], bus_c[1] + s * bus_hole_dy, 0]) cylinder(d = 7, h = plate_t + bus_standoff_h);
            // receiver cradle: side walls only, ends open for the pin header and the antennas
            for (s = [-1, 1]) translate([rx_c[0] - rx_l/2 + 4, rx_c[1] + s * (rx_w/2 + fit + 1.1) - 1.1, 0])
                cube([rx_l - 8, 2.2, plate_t + 6]);
        }
        // 1/4"-20: bolt hole through, nut pocket from the top
        translate([0, 0, -1]) cylinder(d = bolt_d, h = 50);
        translate([0, 0, plate_t + nut_floor]) rotate(30) cylinder(d = nut_af / cos(30), h = nut_h + 1, $fn = 6);
        // M3 lock slots for the arm adapter
        for (s = [1, -1]) translate([0, 0, -1]) arc_slot(lock_r, s*lock_ang - lock_slot, s*lock_ang + lock_slot, 3.4, plate_t + 2);
        // Nucleo standoff pilots
        for (h = nuc_holes) translate(concat(nuc_xy(h), plate_t + 2)) cylinder(d = nuc_hole_d, h = nuc_standoff_h);
        // IMU carrier: 2 x M3 clearance (carrier screws from below into the carrier)
        for (p = carrier_screws) translate([imu_c[0] + p[0], imu_c[1] + p[1], -1]) cylinder(d = 3.4, h = plate_t + 2);
        for (p = carrier_screws) translate([imu_c[0] + p[0], imu_c[1] + p[1], -1]) cylinder(d = 6.2, h = 3.2);   // head counterbore
        // baro carrier: 2 x M2.5 clearance, screwed from below (a v0.3 plate has blind pilots here: drill them 3 mm)
        for (h = baro_holes) translate([baro_c[0] - baro_w/2 + h[0], baro_c[1] - baro_l/2 + h[1], -1]) { cylinder(d = 2.9, h = plate_t + 2); cylinder(d = 5.6, h = 3.2); }
        // bus board: M3 self-tap pilots in its standoffs
        for (s = [-1, 1]) translate([bus_c[0], bus_c[1] + s * bus_hole_dy, plate_t]) cylinder(d = nuc_hole_d, h = bus_standoff_h + 1);
        // mast socket: M3 from below
        translate(concat(mast_c, -1)) cylinder(d = 3.4, h = 20);
        translate(concat(mast_c, plate_t + 1)) cylinder(d = 10.4, h = 10);     // mast spigot hole
        // receiver tie: a slot each side, just outside the cradle walls
        for (s = [-1, 1]) translate([rx_c[0] - 2.5, rx_c[1] + s * (rx_w/2 + 4.5) - 1.5, -1]) cube([5, 3, plate_t + 2]);
        // cable-tie slots (pairs) along both long edges and beside the sensors
        for (y = [-60, -20, 20, 60]) for (x = [plate_x0 + 6, plate_x1 - 6]) translate([x - 1.5, y - 2.5, -1]) cube([3, 5, plate_t + 2]);
        for (p = [[20, -50], [17, 30], [55, 20], [20, 85]]) translate([p[0] - 1.5, p[1] - 2.5, -1]) cube([3, 5, plate_t + 2]);
        // forward arrow and label, engraved 0.6 mm in the top face
        translate([plate_x1 - 22, 10, plate_t - 0.6]) linear_extrude(1) polygon([[0, -4], [12, -4], [12, -8], [20, 0], [12, 8], [12, 4], [0, 4]]);
        translate([plate_x1 - 8, 40, plate_t - 0.6]) rotate(-90) linear_extrude(1) text("X FWD", size = 5, halign = "center");
        translate([-40, plate_y1 - 10, plate_t - 0.6]) linear_extrude(1) text("drone-fc sensor plate v0.4", size = 4, halign = "center");
        translate([nuc_x0 + nuc_w/2, nuc_l/2 + 8, plate_t - 0.6]) linear_extrude(1) text("ST-LINK USB end", size = 4, halign = "center");
        translate([0, 0, plate_t - label_depth]) linear_extrude(1) labels_2d();
        // weight relief under the Nucleo (keeps the standoff ring and the mount area solid)
        for (y = [-40, 0, 40]) translate([nuc_x0 + 35, y, -1]) rounded_rect(-18, 18, -14, 14, 5, plate_t + 2);
    }
}

// ---------------------------------------------------------------- IMU carrier
// Origin at the BMI088 chip.  v0.4: an open base with three screw standoffs, so wires can be
// soldered to the pads on the back of the Grove board (INT1-INT4 at the chip end, the four
// signal pads at the connector end) with imu_standoff_h of free room under it, open on all
// sides.  Chip up, X arrow forward; 3 x M2 self-tap down through the tabs into the standoffs.
// Two cable-tie anchors in the base take the pull off the solder joints: fit the ties through
// the base BEFORE screwing it to the plate.  Two M3 screws from under the plate hold it.
module grove_shape() {   // 2D, carrier frame
    translate([-grove_y1, grove_x0 - grove_chip[0]]) square([grove_y1 - grove_y0, grove_x1 - grove_x0]);
    for (h = grove_holes) translate(g2c(h)) circle(r = grove_tab_r);
}
module imu_posts() {
    for (h = grove_holes) translate(concat(g2c(h), carrier_t)) cylinder(d1 = imu_post_d1, d2 = imu_post_d2, h = imu_standoff_h);
}
module imu_carrier() {
    m = 2.6;                                  // base margin around the board
    xa = -grove_y1 - grove_tab_r - m; xb = -grove_y0 + grove_tab_r + m;
    ya = grove_x0 - grove_chip[0] - m;        yb = grove_holes[2][0] - grove_chip[0] + grove_tab_r + m;
    difference() {
        union() {
            rounded_rect(xa, xb, ya, yb, 3, carrier_t);
            imu_posts();
        }
        // M2 pilots, blind, 8 mm deep
        for (h = grove_holes) translate(concat(g2c(h), carrier_t + imu_standoff_h - 8)) cylinder(d = imu_hole_d, h = 9);
        for (p = carrier_screws) translate(concat(p, -1)) cylinder(d = 2.8, h = carrier_t + 2);   // M3 self-tap from below
        // cable-tie anchors: two slots joined by a groove in the underside
        for (y = carrier_ties) {
            for (s = [-1, 1]) translate([s * 6 - 1, y - 2, -1]) cube([2, 4, carrier_t + 2]);
            translate([-7, y - 2, -1]) cube([14, 4, 2.6]);
        }
        // arrow to the plate's front edge (+x)
        translate([7, -13, carrier_t - 0.6]) linear_extrude(1) polygon([[-3, -1.2], [1, -1.2], [1, -3], [5, 0], [1, 3], [1, 1.2], [-3, 1.2]]);
    }
}

// ---------------------------------------------------------------- baro carrier
// Standoff for the BMP58x breakout with a pin header soldered on.  Origin at the board's
// rear/right corner, [across (plate x), along (plate y)].  Two screw posts under the board's holes;
// two plain rests under the header edge's corners, outside the 8 pins, take the push of the
// plugs.  Each post is one M2.5 pilot right through: board screw from the top, plate screw
// from under the plate.
module baro_carrier() {
    e = 1.2;                                  // base margin around the board
    difference() {
        union() {
            rounded_rect(-e, baro_w + e, -e, baro_l + e, 2, carrier_t);
            for (h = baro_holes) translate(concat(h, carrier_t)) cylinder(d1 = 7, d2 = 5, h = baro_standoff_h);
            for (y = [-e, baro_l - 1.9]) translate([baro_w - 5, y, carrier_t - 0.1]) cube([5, 1.9 + e, baro_standoff_h + 0.1]);
        }
        for (h = baro_holes) translate(concat(h, -1)) cylinder(d = baro_hole_d, h = carrier_t + baro_standoff_h + 2);
    }
}

// ---------------------------------------------------------------- GPS mast
// Pad with four 3 mm posts under the Holybro Micro M10's corners; the two at the connector end
// have 1.1 mm pilots for M1.4 self-tap screws through the module's 1.5 mm holes.  A strap across
// the middle is the backup.  Connector end to the rear, with a cable-tie slot behind it.
module gps_mast() {
    difference() {
        union() {
            cylinder(d = 10, h = 6);                         // spigot into the plate socket
            translate([0, 0, 6]) cylinder(d1 = 16, d2 = 10, h = mast_h - 6);
            translate([-gps_pad_l/2, -gps_pad_w/2, mast_h]) cube([gps_pad_l, gps_pad_w, 3]);
            for (sx = [-1, 1], sy = [-1, 1]) translate([sx * (gps_l/2 - 1.5), sy * 11, mast_h + 3]) cylinder(d = 4, h = gps_post_h);
        }
        translate([0, 0, -1]) cylinder(d = 2.8, h = 14);    // M3 self-tap from under the plate
        for (h = gps_holes) translate([h[0], h[1], mast_h + 1]) cylinder(d = 1.1, h = gps_post_h + 3);
        for (s = [-1, 1]) translate([-3, s * (gps_pad_w/2 - 2.5) - 1.5, mast_h - 1]) cube([12, 3, 5]);   // strap slots
        translate([-gps_pad_l/2 + 1.5, -4, mast_h - 1]) cube([3, 8, 5]);                               // cable-tie slot
    }
}

// ---------------------------------------------------------------- arm adapter
// Same clamp as cad/marker-cube/marker_cube_mount.scad (holder block + two M3 through-bolts in
// its existing lower holes); the stem is replaced by a disc with a captive 1/4"-20 hex bolt
// (thread pointing away from the wrist) and two M3 heat-set inserts for the lock screws.
// Holder block values: MEASURE the printed holder, as for the marker cube.
block_x0 = -22.05; block_x1 = 22.31; block_y0 = -19.30; block_y1 = 15.30; block_bottom = -37.4;
hole_y_axis_xz = [11.89, -33.54]; hole_x_axis_yz = [-11.07, -33.03];
cap_wall = 3; cap_depth = 13; cap_floor = 8; disc_d = 70;
bolt_head_af = 11.3; bolt_head_h = 4.5;   // 1/4"-20 hex bolt head (7/16" AF)
module arm_adapter() {
    bx = block_x1 - block_x0; by = block_y1 - block_y0;
    bcx = (block_x0 + block_x1) / 2; bcy = (block_y0 + block_y1) / 2;
    top = block_bottom + cap_depth; bot = block_bottom - cap_floor;
    difference() {
        union() {
            translate([bcx - bx/2 - 0.25 - cap_wall, bcy - by/2 - 0.25 - cap_wall, bot])
                cube([bx + 0.5 + 2*cap_wall, by + 0.5 + 2*cap_wall, top - bot]);
            translate([0, 0, bot]) cylinder(d = disc_d, h = 4);
        }
        translate([bcx - bx/2 - 0.25, bcy - by/2 - 0.25, block_bottom]) cube([bx + 0.5, by + 0.5, cap_depth + 1]);
        translate([hole_y_axis_xz[0], 0, hole_y_axis_xz[1]]) rotate([90, 0, 0]) cylinder(d = 3.3, h = 200, center = true);
        translate([0, hole_x_axis_yz[0], hole_x_axis_yz[1]]) rotate([0, 90, 0]) cylinder(d = 3.3, h = 200, center = true);
        // 1/4"-20 bolt: head in a hex pocket on the block side, thread out through the floor
        translate([0, 0, bot - 1]) cylinder(d = 6.6, h = cap_floor + 2);
        translate([0, 0, block_bottom - bolt_head_h]) rotate(30) cylinder(d = bolt_head_af / cos(30), h = bolt_head_h + 0.1, $fn = 6);
        // M3 heat-set inserts for the lock screws (4.0 mm hole, 5 mm deep), matching the plate slots
        for (s = [1, -1]) rotate(s * lock_ang) translate([lock_r, 0, bot - 0.1]) cylinder(d = 4.0, h = 5.1);
    }
}

// ---------------------------------------------------------------- assembly
// Names floating over the parts, for the pictures only (never printed).
module tag(x, y, z, s, size = 4, rot = 0, c = "white") {
    color(c) translate([x, y, z]) rotate(rot) linear_extrude(0.4) text(s, size = size, font = label_font, halign = "center", valign = "center");
}
module assembly_tags() {
    zn = plate_t + nuc_standoff_h + nuc_t + 0.2; nx = nuc_x0 + nuc_w/2;
    tag(nx, 6, zn, "NUCLEO-", 7); tag(nx, -6, zn, "H753ZI", 7);
    tag(nx, 60, zn, "ST-LINK USB", 4); tag(nx, -60, zn, "Ethernet / user USB", 4);
    tag(nuc_x0 + 5, 0, zn, "CN11", 4, 90); tag(nuc_x0 + nuc_w - 5, 0, zn, "CN12", 4, 90);
    tag(bus_c[0], bus_c[1] + 4, plate_t + bus_standoff_h + 1.8, "BUS", 4); tag(bus_c[0], bus_c[1] - 3, plate_t + bus_standoff_h + 1.8, "BOARD", 3.6);
    zr = plate_t + rx_h + 0.2;
    tag(rx_c[0], rx_c[1] + 5, zr, "RECEIVER", 4.5); tag(rx_c[0], rx_c[1] - 2, zr, "FS-iA6B", 4);
    tag(rx_c[0], rx_c[1] - 9, zr, "< pins    antennas >", 3);
    zi = plate_t + carrier_t + imu_standoff_h + imu_t + 0.2;
    tag(imu_c[0] - 3, imu_c[1] - 12, zi, "IMU BMI088", 4, 90); tag(imu_c[0] + 4, imu_c[1] - 12, zi, "< Grove plug", 3, 90);
    tag(baro_c[0], baro_c[1] + 5, plate_t + carrier_t + baro_standoff_h + 1.8, "BARO", 4); tag(baro_c[0], baro_c[1] - 1, plate_t + carrier_t + baro_standoff_h + 1.8, "BMP581", 3.4);
    zg = plate_t + 1 + mast_h + 3 + gps_post_h + gps_h + 0.2;
    tag(mast_c[0], mast_c[1] + 5, zg, "GPS M10", 4.4); tag(mast_c[0], mast_c[1] - 1, zg, "+ compass", 3.6); tag(mast_c[0], mast_c[1] - 7, zg, "< plug", 3);
}
module ghost(c) { color(c, 0.55) children(); }
module assembly() {
    color("#e8a33d") plate();
    // Nucleo
    ghost("#2f7d32") translate([nuc_x0, -nuc_l/2, plate_t + nuc_standoff_h]) cube([nuc_w, nuc_l, nuc_t]);
    ghost("#444") translate([nuc_x0 + 3, -nuc_l/2, plate_t + nuc_standoff_h - 3]) cube([nuc_w - 6, nuc_l, 3]);  // morpho tails (indicative)
    // IMU carrier + board
    translate(concat(imu_c, plate_t)) { color("#d9622b") imu_carrier(); ghost("#1565c0") translate([0, 0, carrier_t + imu_standoff_h]) linear_extrude(imu_t) grove_shape(); }
    // bus board
    ghost("#827717") translate([bus_c[0] - bus_w/2, bus_c[1] - bus_l/2, plate_t + bus_standoff_h]) cube([bus_w, bus_l, 1.6]);
    // baro board
    translate([baro_c[0] - baro_w/2, baro_c[1] - baro_l/2, plate_t]) { color("#d9622b") baro_carrier(); ghost("#7b1fa2") translate([0, 0, carrier_t + baro_standoff_h]) cube([baro_w, baro_l, 1.6]); }
    // receiver
    ghost("#ad1457") translate([rx_c[0] - rx_l/2, rx_c[1] - rx_w/2, plate_t]) cube([rx_l, rx_w, rx_h]);
    // mast + GPS
    translate(concat(mast_c, plate_t + 1)) { color("#d9622b") gps_mast(); ghost("#455a64") translate([-gps_l/2, -gps_w/2, mast_h + 3 + gps_post_h]) cube([gps_l, gps_w, gps_h]); }
    // arm adapter under the plate (z flipped so its disc meets the plate's bottom face)
    color("#90a4ae", 0.8) translate([0, 0, block_bottom - cap_floor]) rotate([180, 0, 0]) arm_adapter();
    assembly_tags();
}

if (part == "plate") plate();
else if (part == "imu_carrier") imu_carrier();
else if (part == "baro_carrier") baro_carrier();
else if (part == "gps_mast") gps_mast();
else if (part == "arm_adapter") rotate([180, 0, 0]) arm_adapter();   // disc face down on the bed
else assembly();

echo(str("Plate ", plate_x1 - plate_x0, " x ", plate_y1 - plate_y0, " mm; IMU chip at ", imu_c, "; mount at origin"));
