// drone-fc sensor test plate v0.1 (D0-D2): one printed plate that carries the NUCLEO-H753ZI,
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
//   part = "plate" | "imu_carrier" | "gps_mast" | "arm_adapter" | "assembly"
//
// >>> MEASURE before printing: every value in the [Boards: MEASURE] section comes from
//     vendor outlines or is a placeholder (marked TBC); hole positions were NOT published for
//     the Nucleo-144 or the Grove board.  Measure the boards when they arrive.

part = "assembly";   // [plate, imu_carrier, gps_mast, arm_adapter, assembly]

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
lock_slot = 12;      // +/- degrees of slot travel (the plate turns when threaded on)

/* [Boards: MEASURE] */
// NUCLEO-H753ZI (MB1364, Nucleo-144): 133.34 x 70 mm per ST.  Hole positions TBC: measure.
nuc_l = 133.34; nuc_w = 70.0; nuc_t = 1.6;
nuc_x0 = -78;                 // rear edge of the board on the plate (long side along y)
nuc_holes = [[4, 4], [4, 129.34], [66, 4], [66, 129.34]];   // TBC: [across, along] from the board's rear/right corner
nuc_standoff_h = 15;          // clears the morpho pin tails (~3 mm) above the mount boss
nuc_hole_d = 2.8;             // M3 self-tap pilot in PETG
// Grove BMI088 (I2C only, see docs/IMU_TEST_RIG.md): 20 x 40 Grove twin-unit outline TBC.
imu_w = 20; imu_l = 40; imu_t = 1.6;
imu_holes = [[10, 5], [10, 35]];   // TBC: [across, along]; Grove holes are 2 mm
imu_hole_d = 1.7;             // M2 self-tap pilot
imu_c = [36, 0];              // carrier centre on the plate
// Adafruit BMP581 (STEMMA QT): 25.4 x 17.8 TBC
baro_w = 17.8; baro_l = 25.4;
baro_holes = [[2.5, 2.5], [2.5, 22.9]];   // TBC
baro_c = [36, -50];
// FS-iA6B receiver body (case): ~47 x 26 x 15 TBC
rx_l = 47; rx_w = 26.2; rx_h = 15;
rx_c = [38, 63];
// GPS + compass mast foot
mast_c = [50, -76];
mast_h = 60;          // keeps the compass ~60 mm above the Nucleo and its USB cable
gps_pad = 38;         // GPS top pad (square); M10 module strapped on

/* [IMU carrier] */
carrier_t = 4;        // floor under the board
pocket_d = 1.0;       // board edges sit in a pocket: sets the IMU yaw to the plate edges
fit = 0.2;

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
module plate() {
    difference() {
        union() {
            rounded_rect(plate_x0, plate_x1, plate_y0, plate_y1, corner_r, plate_t);
            cylinder(d = boss_d, h = plate_t + nut_floor + nut_h);                       // nut boss
            for (h = nuc_holes) translate(concat(nuc_xy(h), 0)) cylinder(d = 7, h = plate_t + nuc_standoff_h);
            translate(concat(mast_c, 0)) cylinder(d = 16, h = plate_t + 6);                // mast socket
            // receiver cradle walls
            translate([rx_c[0] - rx_l/2 - 2.2, rx_c[1] - rx_w/2 - 2.2, 0])
                difference() {
                    cube([rx_l + 4.4, rx_w + 4.4, plate_t + 6]);
                    translate([2.2 - fit, 2.2 - fit, plate_t]) cube([rx_l + 2*fit, rx_w + 2*fit, 10]);
                }
        }
        // 1/4"-20: bolt hole through, nut pocket from the top
        translate([0, 0, -1]) cylinder(d = bolt_d, h = 50);
        translate([0, 0, plate_t + nut_floor]) rotate(30) cylinder(d = nut_af / cos(30), h = nut_h + 1, $fn = 6);
        // M3 lock slots for the arm adapter
        for (s = [1, -1]) translate([0, 0, -1]) arc_slot(lock_r, s*lock_ang - lock_slot, s*lock_ang + lock_slot, 3.4, plate_t + 2);
        // Nucleo standoff pilots
        for (h = nuc_holes) translate(concat(nuc_xy(h), plate_t + 2)) cylinder(d = nuc_hole_d, h = nuc_standoff_h);
        // IMU carrier: 2 x M3 clearance (carrier screws from below into the carrier)
        for (dy = [-14, 14]) translate([imu_c[0], imu_c[1] + dy, -1]) cylinder(d = 3.4, h = plate_t + 2);
        for (dy = [-14, 14]) translate([imu_c[0], imu_c[1] + dy, -1]) cylinder(d = 6.2, h = 3.2);   // head counterbore
        // baro: M2 pilots, on 4 mm bosses cut as pockets would be weak, so screw straight in
        for (h = baro_holes) translate([baro_c[0] - baro_w/2 + h[0], baro_c[1] - baro_l/2 + h[1], 1]) cylinder(d = imu_hole_d, h = plate_t);
        // mast socket: M3 from below
        translate(concat(mast_c, -1)) cylinder(d = 3.4, h = 20);
        translate(concat(mast_c, plate_t + 1)) cylinder(d = 10.4, h = 10);     // mast spigot hole
        // cable-tie slots (pairs) along both long edges and beside the sensors
        for (y = [-60, -20, 20, 60]) for (x = [plate_x0 + 6, plate_x1 - 6]) translate([x - 1.5, y - 2.5, -1]) cube([3, 5, plate_t + 2]);
        for (p = [[20, -50], [20, 30], [55, 20], [20, 85]]) translate([p[0] - 1.5, p[1] - 2.5, -1]) cube([3, 5, plate_t + 2]);
        // forward arrow and label, engraved 0.6 mm in the top face
        translate([plate_x1 - 22, 10, plate_t - 0.6]) linear_extrude(1) polygon([[0, -4], [12, -4], [12, -8], [20, 0], [12, 8], [12, 4], [0, 4]]);
        translate([plate_x1 - 8, 40, plate_t - 0.6]) rotate(-90) linear_extrude(1) text("X FWD", size = 5, halign = "center");
        translate([-40, plate_y1 - 10, plate_t - 0.6]) linear_extrude(1) text("drone-fc sensor plate v0.1", size = 4, halign = "center");
        // weight relief under the Nucleo (keeps the standoff ring and the mount area solid)
        for (y = [-40, 0, 40]) translate([nuc_x0 + 35, y, -1]) rounded_rect(-18, 18, -14, 14, 5, plate_t + 2);
    }
}

// ---------------------------------------------------------------- IMU carrier
// Rigid printed block: the Grove board drops into a 1 mm pocket that sets its yaw against the
// plate's x axis, held by 2 x M2 screws.  Two M3 screws from under the plate hold the carrier.
module imu_carrier() {
    cw = imu_w + 8; cl = imu_l + 8;
    difference() {
        translate([-cw/2, -cl/2, 0]) cube([cw, cl, carrier_t + pocket_d]);
        translate([-imu_w/2 - fit, -imu_l/2 - fit, carrier_t]) cube([imu_w + 2*fit, imu_l + 2*fit, 5]);
        for (h = imu_holes) translate([-imu_w/2 + h[0], -imu_l/2 + h[1], 1]) cylinder(d = imu_hole_d, h = 10);
        for (dy = [-14, 14]) translate([0, dy, -1]) cylinder(d = 2.8, h = carrier_t - 0.5);   // M3 self-tap from below
        // relief under the components on the board's underside
        translate([-imu_w/2 + 3, -imu_l/2 + 9, carrier_t - 1.5]) cube([imu_w - 6, imu_l - 18, 3]);
    }
}

// ---------------------------------------------------------------- GPS mast
module gps_mast() {
    difference() {
        union() {
            cylinder(d = 10, h = 6);                         // spigot into the plate socket
            translate([0, 0, 6]) cylinder(d1 = 16, d2 = 10, h = mast_h - 6);
            translate([-gps_pad/2, -gps_pad/2, mast_h]) cube([gps_pad, gps_pad, 3]);
        }
        translate([0, 0, -1]) cylinder(d = 2.8, h = 14);    // M3 self-tap from under the plate
        for (s = [-1, 1]) translate([s * (gps_pad/2 - 5) - 1.5, -6, mast_h - 1]) cube([3, 12, 5]);   // strap slots
        translate([0, 0, mast_h - 1]) cylinder(d = 6, h = 5);  // cable pass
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
module ghost(c) { color(c, 0.55) children(); }
module assembly() {
    color("#e8a33d") plate();
    // Nucleo
    ghost("#2f7d32") translate([nuc_x0, -nuc_l/2, plate_t + nuc_standoff_h]) cube([nuc_w, nuc_l, nuc_t]);
    ghost("#444") translate([nuc_x0 + 3, -nuc_l/2, plate_t + nuc_standoff_h - 3]) cube([nuc_w - 6, nuc_l, 3]);  // morpho tails (indicative)
    // IMU carrier + board
    translate(concat(imu_c, plate_t)) { color("#d9622b") imu_carrier(); ghost("#1565c0") translate([-imu_w/2, -imu_l/2, carrier_t]) cube([imu_w, imu_l, imu_t]); }
    // baro board
    ghost("#7b1fa2") translate([baro_c[0] - baro_w/2, baro_c[1] - baro_l/2, plate_t]) cube([baro_w, baro_l, 1.6]);
    // receiver
    ghost("#ad1457") translate([rx_c[0] - rx_l/2, rx_c[1] - rx_w/2, plate_t]) cube([rx_l, rx_w, rx_h]);
    // mast + GPS
    translate(concat(mast_c, plate_t + 1)) { color("#d9622b") gps_mast(); ghost("#455a64") translate([-14, -14, mast_h + 3]) cube([28, 28, 8]); }
    // arm adapter under the plate (z flipped so its disc meets the plate's bottom face)
    color("#90a4ae", 0.8) translate([0, 0, block_bottom - cap_floor]) rotate([180, 0, 0]) arm_adapter();
}

if (part == "plate") plate();
else if (part == "imu_carrier") imu_carrier();
else if (part == "gps_mast") gps_mast();
else if (part == "arm_adapter") rotate([180, 0, 0]) arm_adapter();   // disc face down on the bed
else assembly();

echo(str("Plate ", plate_x1 - plate_x0, " x ", plate_y1 - plate_y0, " mm; IMU carrier centre ", imu_c, "; mount at origin"));
