// Camera and Jetson section: a sheet deck on four gel bushes carrying the Jetson, the HAT under it, and the
// tilting camera tube with its worm drive. Same coordinates as frame.scad (x forward, y left, z up, mm).
// Exports and checks: python make_frame.py.
include <frame.scad>
part = "cam_all";       // cam_all (whole drone), cam_section, deck, upright, camplate, or a vchk_* part
tilt = 0;               // -90 straight down, 0 forward, 90 straight up

// ---- deck
deck_z  = plate_t + iso_h + deck_t;     // top of the deck
deck_x  = [50, 162];    deck_y = 50;

// ---- Jetson Orin Nano dev kit, from NVIDIA's STEP file (P3766-P3768SKU4-P3767ENVELOPE): ports to the rear, so the
// power jack and camera plugs are on the LEFT. STEP (x, y) -> here (jet_x + y, jet_c - x). Holes 92 x 58 centre it.
jet_x   = 57;           jet_c = 46;
jet_holes = [for (x = [0, 92], y = [0, 58]) [jet_x + y, jet_c - x]];
jet_lift = 22;                                          // M2.5 standoffs
// ---- CamArray HAT (65 x 56 mm, 16 g), component side UP: camera plugs at the front, Jetson plug on the left
hat_c   = [79.5, 0];    hat_lift = 6;
hat_holes = [for (p = [[-24, -28.5], [25, -28.5], [-24, 29.5]]) hat_c + p];
// ---- tilting tube
ax      = [184, deck_z + 23.8];                         // x, z of the pivot line
tube_d  = 12.7;         tube_w = 0.89;  tube_l = 190;   // 1/2" x 0.035" round tube, one piece
base    = 150;                                          // between the lenses, as calibrated
bush_d  = 15.9;                                         // flanged plain bush, 1/2" bore, 5/8" outside
up_y    = 32;           up_t = 1.6;                     // uprights: from 1-1/2" x 1/16" angle, foot outwards
foot_x  = [136, 162];   foot_w = 18;    foot_holes = [141, 157];
plate_x = 9;            cam_pitch = 34.04;              // camera plate behind each 40 x 40 board
lens_reach = 28.1;                                      // lens front ahead of the pivot line
pico_c  = [126.5, 0];                                  // its rear edge under the Jetson's front
// ---- worm drive: module 0.5, single-thread worm (lead angle 2.9 deg, cannot be driven backwards), 40-tooth wheel.
// N20 gearmotor flat on the deck, about 500 rpm; 20 worm turns for the half turn. A torsion spring always pushes the
// tube one way to take up the gear play. The Pico drives the motor through a small H-bridge with a current limit and
// stops it by counting the encoder on the motor. At power-up, on the ground, it runs gently to the "up" stop for its zero.
// RULE (2026-12-20): the FC ignores the cameras while the tube is moving, so no IMU is needed on the tube.
wheel_r = 10;           worm_r = 5;     drive_y = 10;   // pitch radii; the wheel is bored to 12.7 and clamped to the tube
worm_x  = [179, 189];   worm_z = ax[1] - wheel_r - worm_r;
motor_x = [145, 178];                                   // N20 with encoder (ESTIMATE: 8 mm longer), 12 wide x 10 high
mount_holes = [[144, -1.5], [144, 21.5], [157, -1.5]];
stop_a  = -151.5;       stop_r = 15.5;                  // M3 stop screw in the left bracket, from the pivot line
over    = 5;                                            // the stops act this far past straight up and straight down
lug_half = 180 - 90 - over - asin(1.5 / stop_r);

module mirv() { children(); mirror([0, 1, 0]) children(); }
module at_axis() translate([ax[0], 0, ax[1]]) children();
module ycyl(y0, y1, d) translate([0, y0, 0]) rotate([-90, 0, 0]) cylinder(d = d, h = y1 - y0);

module deck_outline() offset(5) offset(-5) translate([deck_x[0], -deck_y]) square([deck_x[1] - deck_x[0], 2 * deck_y]);
module deck_holes(d = 0) {
    for (p = jet_holes) translate(p) circle(d = 2.7 + d);
    for (p = hat_holes) translate(p) circle(d = 2.7 + d);
    mir() for (x = foot_holes) translate([x, up_y + 10]) circle(d = m3 + d);
    for (p = mount_holes) translate(p) circle(d = 2.7 + d);
    for (x = [-1, 1], y = [-1, 1]) translate(pico_c + [x * 5.7, y * 23.5]) circle(d = 2.2 + d);
}
module deck_window() offset(5) offset(-5) rbox(63, 97, 23);
module deck2d() difference() { deck_outline(); deck_window(); deck_holes(); iso_pts() circle(d = gel_hole); }

// upright, flat: x forward, y = height above the deck
module upright_outline() {
    h = ax[1] - deck_z;
    hull() { translate([foot_x[0], 0]) square([foot_x[1] - foot_x[0], 8]); translate([ax[0], h]) circle(r = 12); }
}
module upright2d(left = false) difference() {
    upright_outline();
    translate([ax[0], ax[1] - deck_z]) { circle(d = bush_d); if (left) rotate(stop_a) translate([stop_r, 0]) circle(d = 2.5);   // tap M3
         }
}
module upright3d(left = false) {                        // drawn on the left side
    translate([0, up_y + up_t, deck_z]) rotate([90, 0, 0]) linear_extrude(up_t) upright2d(left);
    difference() {
        translate([foot_x[0], up_y, deck_z]) cube([foot_x[1] - foot_x[0], foot_w, up_t]);
        for (x = foot_holes) translate([x, up_y + 10, deck_z - 1]) cylinder(d = m3, h = 5);
    }
}
module camplate2d() difference() {                      // printed; the notch clears the plug on the board's back
    offset(2) offset(-2) square(40, center = true);
    for (x = [-1, 1], y = [-1, 1]) translate([x, y] * cam_pitch / 2) circle(d = 2.4);
    translate([-12, -21]) square([24, 10]);
}
module camera() {                                       // about the pivot line, looking along +x
    color("#111827") {
        translate([plate_x, 0, 0]) rotate([90, 0, 90]) linear_extrude(3) camplate2d();
        difference() { translate([-9, -8, -9]) cube([18, 16, 18]); ycyl(-9, 9, tube_d); }
        for (y = [-1, 1], z = [-1, 1]) translate([plate_x + 3, y * cam_pitch / 2, z * cam_pitch / 2]) rotate([0, 90, 0]) cylinder(d = 4.5, h = 3);
    }
    color("#15803d") translate([plate_x + 6, -20, -20]) cube([1.8, 40, 40]);
    color("#111827") translate([plate_x + 7.8, -9, -9]) cube([7, 18, 18]);
    color("#64748b") translate([plate_x + 14.8, 0, 0]) rotate([0, 90, 0]) cylinder(d = 14, h = lens_reach - plate_x - 14.8);
}
module cams() mirv() translate([0, base / 2, 0]) camera();
module tilting() {                                      // everything that turns, about the pivot line
    color("#e2e8f0") difference() { ycyl(-tube_l / 2, tube_l / 2, tube_d); ycyl(-tube_l, tube_l, tube_d - 2 * tube_w); translate([0, drive_y + 5, -20]) cylinder(d = 2, h = 40); }
    color("#111827") translate([0, drive_y + 5, -9.5]) cylinder(d = 2, h = 19);
    cams();
    color("#ea580c") difference() { union() {
        ycyl(-up_y - 11, -up_y - 5, 24);                // plain collar, keeps the tube from sliding
    } ycyl(-60, 60, tube_d); }
    color("#ea580c") collar();
    color("#eab308") wheel();
    color("#64748b") spring();
}
module collar() difference() {                          // with the lug that meets the stop screw
    union() {
        ycyl(up_y + 5, up_y + 11, 24);
        rotate([0, -(stop_a + 180), 0]) translate([0, up_y + 11, 0]) rotate([90, 0, 0]) rotate([0, 0, -lug_half])
            rotate_extrude(angle = 2 * lug_half) translate([10, 0]) square([7.5, 6]);
    }
    ycyl(-60, 60, tube_d);
}
module stop_screw() color("#facc15") at_axis() rotate([0, -stop_a, 0]) translate([stop_r, 0, 0]) ycyl(up_y, up_y + 11, 3);
module wheel() difference() {
    union() {
        difference() { ycyl(drive_y - 3, drive_y + 3, 21);
            for (k = [0:39]) rotate([0, k * 9, 0]) translate([10.1, drive_y, 0]) cube([2, 7, 0.75], center = true); }
        ycyl(drive_y + 3, drive_y + 7, 19);             // hub
    }
    ycyl(-60, 60, tube_d);
    translate([0, drive_y + 5, -20]) cylinder(d = 2, h = 40);   // 2 mm pin through hub and tube
}
module spring() for (k = [0:4]) translate([0, 18.6 + 1.7 * k, 0]) rotate([90, 0, 0]) rotate_extrude() translate([8, 0]) circle(d = 1.2, $fn = 12);
module worm() translate([worm_x[0], drive_y, worm_z]) rotate([0, 90, 0]) {
    linear_extrude(worm_x[1] - worm_x[0], twist = -360 * (worm_x[1] - worm_x[0]) / (PI * 0.5), slices = 200) translate([0.5, 0]) circle(r = worm_r - 0.5);
    translate([0, 0, motor_x[1] - worm_x[0]]) cylinder(d = 3, h = 2);
}
module motor() { translate([motor_x[0], drive_y - 6, worm_z - 5]) cube([motor_x[1] - motor_x[0], 12, 10]); }
module mount() difference() {                           // printed cradle with a strap over the motor
    union() {
        translate([139.5, -5.5, deck_z + 0.02]) cube([9, 31, 3.6]);
        translate([139.5, 2, deck_z + 0.02]) cube([28, 16, 3.6]);
        translate([153, -5.5, deck_z + 0.02]) cube([8, 9, 3.6]);
        translate([155, drive_y - 8, deck_z + 0.02]) cube([12, 16, worm_z - deck_z + 6.5]);
    }
    translate([motor_x[0] - 1, drive_y - 6.1, worm_z - 5.1]) cube([40, 12.2, 10.2]);
    for (p = mount_holes) translate([p[0], p[1], deck_z - 1]) cylinder(d = 2.7, h = 6);
}
module drive() { color("#64748b") motor(); color("#ea580c") mount(); color("#facc15") worm(); stop_screw(); }
module at_tilt(a) at_axis() rotate([0, -a, 0]) children();
module deck3d() color("#94a3b8") translate([0, 0, deck_z - deck_t]) linear_extrude(deck_t) deck2d();
module bushes() color("#b45309") mirv() at_axis() difference() { union() { ycyl(up_y - 1.5, up_y + 4, bush_d); ycyl(up_y - 3, up_y - 0.01, 20); } ycyl(0, 60, tube_d); }
module hat3d() {
    z = deck_z + hat_lift + 1.6;
    color("#4338ca") translate([hat_c[0] - 28, -32.5, z - 1.6]) cube([56, 65, 1.6]);
    color("#111827") {
        for (v = [5.7, -13.5]) translate([hat_c[0] + 19.8, v - 8, z]) cube([6, 16, 6]);
        translate([hat_c[0] + 14.9 - 8, 17.2, z]) cube([16, 6, 6]); }
    color("#d97706") for (p = hat_holes) translate([p[0], p[1], deck_z]) cylinder(d = 4.5, h = hat_lift);
}
module jbox(x0, x1, y0, y1, z0, z1) translate([jet_x + y0, jet_c - x1, deck_z + jet_lift + z0]) cube([y1 - y0, x1 - x0, z1 - z0]);
module jetson3d() {
    color("#15803d") jbox(-4, 96, -17, 62, 0, 1.6);                                  // carrier
    color("#166534") jbox(9.2, 78.8, 16.5, 61.5, 6.7, 12.3);                         // plug-in module
    color("#1f2937") jbox(15.1, 72.9, 22.5, 61.5, 11.9, 29.9);                       // heatsink and fan
    color("#cbd5e1") { jbox(-2.5, 7.6, -18.5, -4, 1.6, 12.6); jbox(9.8, 27.7, -18.9, -3.8, 1.6, 8.3); jbox(30.1, 64.1, -18.7, 0.1, 1.6, 18.2);
                       jbox(64.9, 81.1, -18.7, 2.8, 1.6, 15.2); jbox(82.9, 93, -18.6, -7.8, 1.6, 4.9); }        // jack, DP, USB, Ethernet, USB-C
    color("#111827") { jbox(5.2, 82.8, 11.5, 16.4, 1.6, 11); jbox(89.5, 94.5, 3.6, 54.4, 1.6, 10.2); }          // module socket, 40-pin header
    color("#f8fafc") { jbox(-3.6, 1.7, 8.1, 24.9, 1.6, 2.8); jbox(-3.6, 1.7, 33.1, 49.9, 1.6, 2.8); }           // two camera plugs
    color("#334155") { jbox(-2.1, 84.6, 12.4, 51, -4.8, 0); jbox(-3.9, 96.1, 59.6, 70.6, -2.9, -2.1); }         // SSD, Wi-Fi; its antennas
    color("#d97706") for (p = jet_holes) translate([p[0], p[1], deck_z]) cylinder(d = 5, h = jet_lift);
}
module pico() color("#15803d") translate([pico_c[0] - 10.5, -25.5, deck_z + 3]) cube([21, 51, 4]);
module fixed() { deck3d(); color("#cbd5e1") { upright3d(true); mirror([0, 1, 0]) upright3d(); } hat3d(); jetson3d(); pico(); drive(); }
module section() { fixed(); bushes(); at_tilt(tilt) tilting(); }
module airframe_but_flow() { top3d(); bottom3d(); arms3d(); motors(); battery(); fc_stack(); legs(); mounts(); extras(); }
module airframe() { airframe_but_flow(); flow(); }

if (part == "deck") deck2d();
if (part == "upright") upright2d();
if (part == "upright_left") upright2d(true);
if (part == "camplate") camplate2d();
if (part == "cam_section" || part == "cam_all") { section(); soft_mounts(); }
if (part == "cam_all") {
    color("#94a3b8") { top3d(); bottom3d(); }
    color("#cbd5e1") arms3d();
    color("#d97706") spacers3d();
    color("#1f2937") motors();
    color("#fbbf24") battery();
    flow();
    legs();
    mounts();
    extras();
    color("#34d399") fc_stack();
    color("#3b82f6") difference() { props(); props_cut(); }
}

// ---- checks: each must come out empty
tilts = [-90:15:90];
module big_props() mir() for (m = [motor_f, motor_r]) translate([m[0], m[1], pad_t + motor_h - 8]) cylinder(r = prop_r + 12, h = 24);
module view(a) mirv() at_tilt(a) translate([lens_reach + 0.5, base / 2, 0])         // what one camera sees, to 500 mm
    rotate([90, 0, 90]) linear_extrude(500, scale = 500) square([2 * 640 / 915, 2 * 400 / 915], center = true);
if (part == "vchk_swing") intersection() {                                          // cameras, any tilt, against the rest
    for (a = tilts) at_tilt(a) cams();
    union() { fixed(); airframe(); } }
if (part == "vchk_props") intersection() {                                          // 12 mm for the soft mount to move
    big_props(); union() { for (a = tilts) at_tilt(a) tilting(); fixed(); } }
if (part == "vchk_view") intersection() {
    for (a = tilts) view(a);
    union() { fixed(); airframe(); props(); } }
if (part == "vchk_view_self") intersection() { view(0); at_tilt(0) tilting(); }
if (part == "vchk_fixed") {
    intersection() { union() { motor(); mount(); worm(); pico(); translate([0, 0, 4]) pico(); } union() { mirv() upright3d(); jetson3d(); hat3d(); deck3d(); } }
    intersection() { drive(); pico(); }
    intersection() { mount(); union() { motor(); worm(); } }
    intersection() { hat3d(); jetson3d(); }
    intersection() { fixed(); airframe(); } }
if (part == "vchk_deck_edge") sl() {
    difference() {
        union() { deck_holes(2 * edge); iso_pts() circle(d = gel_hole + 2 * edge); }
        difference() { deck_outline(); deck_window(); } }
    intersection() { iso_pts() circle(d = gel_d + 1); deck_holes(1); } }               // the gel lies on whole metal
module on_deck() { mirv() upright3d(); jetson3d(); hat3d(); pico(); motor(); mount(); foot_heads(); mirror([0, 1, 0]) foot_heads(); }
if (part == "vchk_soft_mounts") {                                                    // 1.5 mm for the deck to move
    intersection() { union() { iso_metal(1.5); gel(0.5); } on_deck(); }
    intersection() { iso_metal(1.5); union() { bottom3d(); arms3d(); spacers3d(); legs(); power3d(); flow(); mounts(); fc_stack(); } } }
if (part == "must_clash_soft") intersection() { iso_metal(1.5); translate([150, 20, deck_z]) cube([8, 8, 10]); }
module foot_heads() for (x = foot_holes) translate([x, up_y + 10, deck_z + up_t]) cylinder(d = 5.7, h = 1.7);   // button heads
module at_stop(a) intersection() { stop_screw(); at_tilt(a) collar(); }
if (part == "vchk_stops") for (a = tilts) at_stop(a);                                // free over the whole swing
if (part == "vchk_drive") {                                                          // turning parts against the drive, any tilt
    intersection() { for (a = tilts) at_tilt(a) { wheel(); spring(); collar(); ycyl(-95, 95, tube_d); } union() { motor(); mount(); } }
    intersection() { at_axis() { spring(); collar(); ycyl(-95, 95, tube_d); } worm(); }
    intersection() { at_axis() { wheel(); spring(); } union() { mirv() upright3d(); bushes(); } }
    intersection() { for (a = tilts) at_tilt(a) collar(); union() { mirv() upright3d(); deck3d(); foot_heads(); } } }
if (part == "must_clash_up") at_stop(90 + over + 2);                                 // and the stops do stop it
if (part == "must_clash_down") at_stop(-90 - over - 2);
if (part == "vchk_flow_view") intersection() {                                       // nothing in the downward sensor's sight
    flow_view();
    union() { airframe_but_flow(); fixed(); for (a = tilts) at_tilt(a) tilting(); } }
if (part == "vchk_flow_fit") intersection() { flow(); union() { airframe_but_flow(); spacers3d(); } }
if (part == "must_clash_flow") intersection() { flow_view(); translate([110, -20, -80]) cube([4, 40, 20]); }   // a leg there would be seen

if (part == "power_view") { color("#94a3b8") bottom3d(); color("#cbd5e1") arms3d(); color("#d97706") spacers3d(); power3d(); color("#34d399") fc_stack(); flow(); }   // top plate and deck off
