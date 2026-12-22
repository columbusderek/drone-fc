// Main frame of the 7" deadcat, aluminium (6061-T6): two sheet plates clamping four square-tube arms,
// each with a motor pad welded on top of its end. Only the pads are welded; everything else is bolted.
//
// x forward, y left, z up, mm, from the middle of the FC/ESC stack; z = 0 at the top of the arms.
// The frame is the same left and right. Positions follow layout.py (the chosen layout).
// Exports and checks: python make_frame.py. "part" picks what is drawn.

part = "assembly";   // assembly, frame, top, bottom, pad, or a chk_* part (make_frame.py)
$fn = 72;

// ---- decided or measured
motor_f  = [85, 160];   motor_r = [-100, 105];
motor_bc = 19;          // 4 x M3 on a 19 mm circle (measured)
motor_d  = 34.5;        motor_h = 21;
batt     = [137.5, 42.5, 39.5];  batt_x = -101;  batt_gap = 5;     // soft strip between it and the plate: clears the rear legs' screw heads; measured; x from layout.py
stack    = 30.5;        // FC and ESC bolt square
prop_r   = 88.9;

// ---- design choices
tube     = 12.7;        // arms: 1/2" square tube
wall     = 1.5875;      // 1/16" wall
plate_t  = 1.6;         // top and bottom plates: 0.063" sheet
pad_t    = 3.175;       // motor pads: 1/8" plate
pad_r    = 17;          // motor pad radius
pad_w    = 23;          // pad width where it lies on the tube (room for a weld each side)
pad_back = 34;          // pad length behind the motor centre
tube_end = 12;          // the tube stops this far short of the motor centre, clear of the screw heads
root_f   = [30, 9];     root_r = [-29, 9];           // where the arm centre lines start
bolt_s   = [3, 33];     // the two clamp bolts of each arm, along it from the root point
arm_back = 5;           // tube behind the root point
m3       = 3.2;         // M3 clearance
arm_t    = tube;        // gap between the plates
// soft mounts: four Taica gel bushes, type S (sizes from the maker's drawing), for the 370 g of camera.scad. The gel sits
// in the camera deck; an M3 x 14 from above goes through it into a 12 mm hex post, which an M3 x 6 holds from below through the
// bottom plate's access hole. Take out those four lower screws and the whole deck lifts off. Centred on the deck's
// balance point (x 116): that keeps the cameras level better than a wider spacing does.
iso_at   = [[77, 38], [155, 24]];
deck_t   = 1.6;         // camera deck: 0.063" sheet, same as the body
post_h   = 12;          // female-female M3 hex post, 5.5 mm across flats
wash_t   = 0.8;         wash_d = 9;                  // wide M3 washer above and below each bush
gel_d    = 11;          gel_hole = 7;                // the bush's lips, and its hole in the deck
gel_lip  = 2.5;         // each lip pressed from 3 mm: needs a 6.6 mm sleeve (the one supplied, 6.0, is for a 1.0 mm plate)
iso_h    = post_h + wash_t + gel_lip;                // from the top plate to the underside of the deck
iso_top  = plate_t + iso_h + deck_t + gel_lip;       // where the upper washer lies
strap_x  = [-70, -128]; strap_y = 24.5;              // battery straps, 20 mm wide
spacers  = [[118, 38], [157, 8], [-101, 25], [-146, 20]];
// downward sensor: MicoAir MTF-01P (33.2 x 20.8 x 16.8 mm, 8 g, 42 deg view), laser tubes forward, connector on top
// and to the rear. M2 screws from below through 6 mm spacers, nuts inside the frame. Size and holes: seller and manual.
flow_x   = 117;         flow_size = [20.8, 33.2, 16.8];   flow_holes = [12, 24.3];
flow_gap = 6;           flow_plug = 4.3;                  // spacer; ESTIMATE: connector height above its board
// landing legs: four identical spring strips, 6061-T6 0.090" x 3/4", held under the bottom plate by the arm's two clamp
// bolts (M3 x 25). Flat end, 10 mm radius bend down, straight run, bend back to flat, rubber pad. No welding or heat.
leg_t    = 2.3;         leg_w = 19;     leg_r = 10;       // thickness, width, inside bend radius
leg_edge = 41;          leg_a = 38;                       // the first bend starts at the plate's edge; bend angle
leg_foot = 14;          leg_pad = 4;                      // flat foot; rubber pad under it
ground   = -75;                                           // 16 mm below the battery
leg_top  = -tube - plate_t;                               // the plate's underside
leg_rm   = leg_r + leg_t / 2;
leg_run  = (leg_top - leg_t - ground - leg_pad - 2 * leg_rm * (1 - cos(leg_a))) / sin(leg_a);    // straight part
leg_bend2 = leg_edge + leg_rm * sin(leg_a) + leg_run * cos(leg_a);                               // where the second bend starts
leg_out  = leg_bend2 + leg_rm * sin(leg_a);               // where the foot starts, from the arm's root point
leg_flat = [bolt_s[0] - leg_w/2, leg_edge];
// GPS mast: an offcut of the camera tube (1/2" x 0.035" round) in a printed base, with the rig's printed GPS pad on top
// (hw/rig/sensor_plate.scad). The base sits on the rear arms' outer clamp bolts and two new M3 holes.
mast_x   = -57;         mast_holes = [-66, 24.5];
gps_z    = 85;                                            // underside of the GPS pad: compass away from the power wires
mast_tube = [12.7, 0.89];   mast_in = 5;                  // the tube stands this far above the plate
gps      = [31, 25, 8.2];                                 // module, from its STEP file (see the rig)
// receiver FS-iA6B: rig's cradle on the spacer screws at x -101, plugs forward; its antennas point aft, 45 deg out and 30 deg up:
// 90 deg apart, neither lying flat, and well clear of the rear props
rx       = [47.1, 26.2, 15];    rx_x = -108;
ant_len  = 30;          ant_x = -156.5;                   // antenna tips and sleeves, just behind the plates' end
// power parts, on top of the bottom plate under the camera deck, reached through the top plate's front window
// 12 V regulator for the Jetson: Pololu D36V50F12, from its drawing; M2 on 5 mm spacers, wire holes to the rear
reg_c    = [82, 12.5];  reg_s = 25.4;   reg_h = 10.55;    reg_lift = 5;
reg_holes = [[-1, -1], [-1, 1], [1, -1]];                 // of the four corners, only these three have a hole
ubec_c   = [78, -15];   ubec = [45, 20, 8];               // RESERVED: the micro UBEC in hand is probably smaller; cable ties
cap_c    = [57, 11];    cap = [10, 18];                   // 220 uF 50 V input capacitor, lying across; ESTIMATE
tie_slots = [[62, -26.5, 0], [62, -3.5, 0], [84, -26.5, 0], [84, -3.5, 0], [50.5, 11, 90], [63.5, 11, 90]];
// Remote ID: RESERVED for a standalone module with its own GPS (Dronetag Beacon: 37 x 26 x 16 mm, 16 g), so it faces the
// sky: on a printed shelf clamped to the GPS mast, above the FC. No holes in the plates; can be added later.
rid      = [40, 27, 16];    rid_z = 55;     rid_x = -46;  // shelf underside; module's rear edge
head_clear = 4.5;       // radius kept free around the stack bolts between the plates

function len2(v) = sqrt(v[0]*v[0] + v[1]*v[1]);
function ang(r, m) = atan2(m[1]-r[1], m[0]-r[0]);
function at(r, m, s) = r + (m - r) / len2(m - r) * s;
module mir() { children(); mirror([0, 1]) children(); }
module along(r, m) translate(r) rotate(ang(r, m)) children();
module stack_pts() for (x = [-1, 1], y = [-1, 1]) translate([x, y] * stack / 2) children();
module spacer_pts() mir() for (p = spacers) translate(p) children();
module iso_pts() mir() for (p = iso_at) translate(p) children();
module clamp_pts() mir() for (a = [[root_f, motor_f], [root_r, motor_r]], s = bolt_s) translate(at(a[0], a[1], s)) children();
module motor_pts(L) for (k = [0:3]) translate([L, 0]) rotate(45 + 90 * k) translate([motor_bc / 2, 0]) children();

// ---- one arm, in the frame's coordinates (left side)
module tube2d(r, m) along(r, m) translate([-arm_back, -tube/2]) square([len2(m - r) - tube_end + arm_back, tube]);
module pad_outline() offset(-6) offset(6) {                    // motor centre at 0, arm towards -x
    circle(pad_r);
    translate([-pad_back, -pad_w/2]) square([pad_back, pad_w]);
}
module pad_holes(d = 0) { motor_pts(0) circle(d = m3 + d); circle(d = 8 + d); }
module pad2d() difference() { pad_outline(); pad_holes(); }
module arm3d(r, m) {
    L = len2(m - r);
    difference() {
        along(r, m) translate([-arm_back, 0, -tube/2]) rotate([0, 90, 0]) linear_extrude(L - tube_end + arm_back)
            difference() { square(tube, center = true); square(tube - 2 * wall, center = true); }
        along(r, m) for (s = bolt_s) translate([s, 0, -tube - 1]) cylinder(d = m3, h = tube + 2);
    }
    along(r, m) translate([L, 0, 0]) linear_extrude(pad_t) pad2d();
}
module sleeves3d() translate([0, 0, wall - tube]) linear_extrude(tube - 2 * wall) clamp_pts() difference() { circle(d = 6); circle(d = m3); }

// ---- plates
module rbox(x0, x1, h) translate([x0, -h]) square([x1 - x0, 2 * h]);
module plate_outline() offset(6) offset(-12) offset(6) {
    rbox(-45, 48, 27);
    rbox(40, 163, 44);
    rbox(-151, -40, 30.5);
    mir() for (a = [[root_f, motor_f], [root_r, motor_r]]) along(a[0], a[1])
        translate([-arm_back, -11]) square([bolt_s[1] + arm_back + 8, 22]);
}
module windows(front = true) offset(5) offset(-5) {            // corners: 10 mm drill
    if (front) rbox(51, 107, 27);                               // top plate only: the bottom one carries the power parts
    rbox(127, 141, 27);
    rbox(-94, -57, 19);   rbox(-139, -108, 15);
}
module power_holes(d = 0) {
    for (p = reg_holes) translate(reg_c + p * reg_h) circle(d = 2.4 + d);
    for (t = tie_slots) translate([t[0], t[1]]) rotate(t[2]) hull() for (e = [-1, 1]) translate([e * 1.5, 0]) circle(d = 2 + d);
}
module slots() mir() for (x = strap_x) translate([x, strap_y]) hull() for (e = [-1, 1]) translate([e * 9.5, 0]) circle(d = 4);
module plate_common_holes(d = 0) {
    clamp_pts() circle(d = m3 + d);
    spacer_pts() circle(d = m3 + d);
}
module mast_pts() mir() translate(mast_holes) children();       // top plate only; the strap slots are in the bottom plate only
module top2d() difference() {
    plate_outline(); windows(); plate_common_holes(); mast_pts() circle(d = m3);
    stack_pts() circle(d = m3);
    iso_pts() circle(d = m3);
    circle(d = 12);                                               // wires
}
module flow_pts() translate([flow_x, 0]) for (x = [-1, 1], y = [-1, 1]) translate([x * flow_holes[0], y * flow_holes[1]] / 2) children();
module bottom2d() difference() {
        plate_outline(); windows(false); slots(); plate_common_holes(); power_holes();
    stack_pts() circle(d = 7);                                    // reach the stack bolt heads
    iso_pts() circle(d = 7);                                      // reach the soft mounts' lower screws
    flow_pts() circle(d = 2.4);
    circle(d = 12);
}

module arms3d() mir() { arm3d(root_f, motor_f); arm3d(root_r, motor_r); }
module top3d() linear_extrude(plate_t) top2d();
module bottom3d() translate([0, 0, -arm_t - plate_t]) linear_extrude(plate_t) bottom2d();
module spacers3d() translate([0, 0, -arm_t]) linear_extrude(arm_t) spacer_pts() difference() { circle(d = 6); circle(d = m3); }

// ---- landing leg, along the arm: x from the root point, z as the frame
module sector(r0, r1, a0, a1) intersection() {
    difference() { circle(r1); circle(r0); }
    polygon([[0, 0], for (k = [0:8]) 2 * r1 * [cos(a0 + (a1 - a0) * k / 8), sin(a0 + (a1 - a0) * k / 8)]]);
}
module leg2d() {
    translate([leg_flat[0], leg_top - leg_t]) square([leg_flat[1] - leg_flat[0] + 0.01, leg_t]);
    translate([leg_edge, leg_top - leg_t - leg_r]) {
        sector(leg_r, leg_r + leg_t, 90 - leg_a, 90);
        rotate(-leg_a) translate([-0.01, leg_r]) square([leg_run + 0.02, leg_t]);
    }
    translate([leg_out, ground + leg_pad + leg_t + leg_r]) sector(leg_r, leg_r + leg_t, 270 - leg_a, 270);
    translate([leg_out - 0.01, ground + leg_pad]) square([leg_foot, leg_t]);
}
module leg_part() difference() {
    rotate([90, 0, 0]) linear_extrude(leg_w, center = true) leg2d();
    for (x = bolt_s) translate([x, 0, leg_top - 10]) cylinder(d = m3, h = 20);
    translate([leg_out + leg_foot/2, 0, ground]) cylinder(d = m3, h = 20);
    difference() {                                        // rounded inner end, so left and right do not meet
        translate([leg_flat[0] - 1, -20, leg_top - 5]) cube([leg_w/2 + 1, 40, 10]);
        translate([bolt_s[0], 0, leg_top - 6]) cylinder(d = leg_w, h = 12);
    }
}
module leg_pads() translate([leg_out + leg_foot/2, 0, ground]) cylinder(d = 12, h = leg_pad);
module leg_screws() for (x = bolt_s) translate([x, 0, leg_top - leg_t - 1.7]) cylinder(d = 5.7, h = 1.7);
module at_legs() mir3() { along(root_f, motor_f) children(); along(root_r, motor_r) children(); }
module mir3() { children(); mirror([0, 1, 0]) children(); }
module legs() { color("#cbd5e1") at_legs() leg_part(); color("#1f2937") at_legs() leg_pads(); color("#64748b") at_legs() leg_screws(); }

// ---- GPS mast
module boss_links(pts, w) for (p = pts) hull() { children(); translate(p) circle(d = w); }
mast_bolt = at(root_r, motor_r, bolt_s[1]);
module mast_base() difference() {
    union() {
        translate([0, 0, plate_t]) linear_extrude(4) mir() boss_links([mast_bolt, mast_holes], 10) translate([mast_x, 0]) circle(d = 14);
        translate([mast_x, 0, plate_t]) cylinder(d = 19, h = 20);
    }
    translate([mast_x, 0, plate_t + mast_in]) cylinder(d = mast_tube[0] + 0.15, h = 30);
    translate([mast_x, 0, -1]) cylinder(d = 8, h = 10);
    translate([mast_x, 20, plate_t + 14]) rotate([90, 0, 0]) cylinder(d = m3, h = 40);                 // M3 through the tube
    mir3() for (p = [mast_bolt, mast_holes]) translate([p[0], p[1], 0]) { cylinder(d = m3, h = 10); translate([0, 0, plate_t + 4]) cylinder(d = 7.5, h = 20); }
}
module mast_rod() translate([mast_x, 0, plate_t + mast_in]) difference() {
    cylinder(d = mast_tube[0], h = gps_z - plate_t - mast_in);
    translate([0, 0, -1]) cylinder(d = mast_tube[0] - 2 * mast_tube[1], h = 100);
}
module mast_top() translate([mast_x, 0, gps_z]) difference() {
    union() {
        translate([-21, -17, 0]) cube([42, 34, 3]);
        translate([0, 0, -14]) cylinder(d = 18, h = 14.01);
        for (x = [-1, 1], y = [-1, 1]) translate([x * 14, y * 11, 3]) cylinder(d = 4, h = 3);
    }
    translate([0, 0, -20]) cylinder(d = mast_tube[0] + 0.15, h = 20);
    translate([0, 20, -7]) rotate([90, 0, 0]) cylinder(d = m3, h = 40);
    for (y = [-11, 11]) translate([-14, y, 1]) cylinder(d = 1.1, h = 8);
    for (y = [-14.5, 14.5]) translate([-3, y - 1.5, -1]) cube([12, 3, 5]);                              // nylon strap over the module
    translate([-19.5, -4, -1]) cube([3, 8, 5]);                                                        // cable tie
}
module gps_module() translate([mast_x - gps[0]/2, -gps[1]/2, gps_z + 6]) cube(gps);
// ---- receiver
module rx_cradle() difference() {
    union() {
        translate([rx_x - rx[0]/2 + 4, -rx[1]/2 - 2.5, plate_t]) cube([rx[0] - 8, rx[1] + 5, 2]);
        for (s = [-1, 1]) translate([rx_x - rx[0]/2 + 4, s * (rx[1]/2 + 1.4) - 1.1, plate_t]) cube([rx[0] - 8, 2.2, 8]);
        mir3() translate([rx_x + 2, 14, plate_t]) cube([10, 16, 2]);
    }
    mir3() translate([rx_x + 7, 25, 0]) { cylinder(d = m3, h = 10); translate([0, 0, plate_t + 2]) cylinder(d = 6.5, h = 20); }
    mir3() translate([rx_x - 9, rx[1]/2 + 0.1, plate_t - 1]) cube([5, 3, 20]);                            // cable tie round the case
    translate([rx_x - 9, -20, plate_t - 0.01]) cube([5, 40, 1.4]);                                       // and under it
}
module receiver() translate([rx_x - rx[0]/2, -rx[1]/2, plate_t + 2.02]) cube(rx);
module ant_line(d, l) for (s = [-1, 1]) translate([ant_x, s * 4, plate_t + 4]) rotate([0, 60, s * atan2(sqrt(0.5), -0.5)]) cylinder(d = d, h = l);
module ant_holder() difference() {
    union() {
        translate([ant_x - 3.5, -24, plate_t]) cube([19, 48, 2.5]);
        intersection() { ant_line(7, 18); translate([ant_x - 24.5, -50, plate_t]) cube([60, 100, 40]); }
        hull() { translate([ant_x - 3.5, -9, plate_t]) cube([7, 18, 2.5]); translate([ant_x - 3.5, -5, plate_t]) cube([7, 10, 7]); }
    }
    ant_line(2.6, 40);
    for (s = [-1, 1]) translate([ant_x, s * 4, plate_t + 4]) { sphere(d = 4); rotate([0, 90, 0]) cylinder(d = 2.6, h = 20); }   // wires come in from the front
    mir3() translate([ant_x + 10.5, 20, 0]) { cylinder(d = m3, h = 10); translate([0, 0, plate_t + 2.5]) cylinder(d = 6.5, h = 20); }
}
module antennas() ant_line(2, ant_len);
// ---- power parts and Remote ID
module power3d() {
    z = -arm_t;
    translate([reg_c[0], reg_c[1], z]) {
        color("#d97706") for (p = reg_holes) translate(p * reg_h) cylinder(d = 4, h = reg_lift);
        color("#b91c1c") translate([-reg_s/2, -reg_s/2, reg_lift]) cube([reg_s, reg_s, 1.57]);
        color("#6b7280") translate([-6, -11, reg_lift + 1.57]) cube([17.5, 22, 6.1]);
        color("#6b7280") translate([-6, -8, reg_lift - 1.8]) cube([14, 16, 1.8]);
    }
    color("#2563eb") translate([ubec_c[0] - ubec[0]/2, ubec_c[1] - ubec[1]/2, z + 0.02]) cube(ubec);
    color("#0e7490") translate([cap_c[0], cap_c[1] - cap[1]/2, z + cap[0]/2 + 0.02]) rotate([-90, 0, 0]) cylinder(d = cap[0], h = cap[1]);
}
module rid_shelf() difference() {
    union() {
        translate([mast_x, 0, rid_z - 9]) cylinder(d = 20, h = 12);
        translate([mast_x - 17, -5, rid_z - 9]) cube([12, 10, 12]);                                    // clamp ears
        hull() { translate([mast_x, -8, rid_z - 9]) cube([4, 16, 12]); translate([rid_x + 6, -8, rid_z]) cube([1, 16, 3]); }
        translate([mast_x + 4, -rid[1]/2 - 2, rid_z]) cube([rid_x + rid[0] - mast_x - 4, rid[1] + 4, 3]);
    }
    translate([mast_x, 0, 0]) cylinder(d = mast_tube[0] + 0.15, h = 100);
    translate([mast_x - 20, -0.75, 0]) cube([20, 1.5, 100]);
    translate([mast_x - 13.5, 20, rid_z - 3]) rotate([90, 0, 0]) cylinder(d = m3, h = 40);
    for (x = [rid_x + 10, rid_x + 28], s = [-1, 1]) translate([x, s * (rid[1]/2) - 1.5 + s, rid_z - 1]) cube([4, 3, 5]);     // strap slots
}
module rid3d() color("#db2777") translate([rid_x, -rid[1]/2, rid_z + 3.02]) cube(rid);
module extras() { power3d(); color("#ea580c") rid_shelf(); rid3d(); }
module mounts() { color("#ea580c") { mast_base(); mast_top(); rx_cradle(); ant_holder(); }
    color("#e2e8f0") mast_rod(); color("#0f766e") gps_module(); color("#4c1d95") receiver(); color("#111827") antennas(); }

// ---- other parts, simplified, for looking and for clearance
module motors() mir() for (m = [motor_f, motor_r]) translate([m[0], m[1], pad_t]) cylinder(d = motor_d, h = motor_h);
module props(extra = 0) mir() for (m = [motor_f, motor_r]) translate([m[0], m[1], pad_t + motor_h - extra]) cylinder(r = prop_r + extra, h = 8 + 2 * extra);
module props_cut() mir() for (m = [motor_f, motor_r]) translate([m[0], m[1], pad_t + motor_h - 1]) { cylinder(r = prop_r - 1.5, h = 20); translate([0, 0, 4]) cylinder(r = 200, h = 20); }
module box(x0, x1, w, z0, z1) translate([x0, -w/2, z0]) cube([x1 - x0, w, z1 - z0]);
module battery() box(batt_x - batt[0]/2, batt_x + batt[0]/2, batt[1], -arm_t - plate_t - batt_gap - batt[2], -arm_t - plate_t - batt_gap);
module fc_stack() box(-30, 30, 40, plate_t + 4, plate_t + 28);
module gel(extra = 0) iso_pts() {
    translate([0, 0, plate_t + post_h + wash_t]) cylinder(d = gel_d + 2 * extra, h = gel_lip);
    translate([0, 0, iso_top - gel_lip]) cylinder(d = gel_d + 2 * extra, h = gel_lip);
}
module iso_metal(extra = 0) iso_pts() {              // fixed to the body: the deck moves around it
    translate([0, 0, plate_t]) cylinder(d = 5.5 / cos(30) + 2 * extra, h = post_h, $fn = extra ? 72 : 6);
    translate([0, 0, plate_t + post_h]) cylinder(d = wash_d + 2 * extra, h = wash_t);
    translate([0, 0, iso_top]) cylinder(d = wash_d + 2 * extra, h = wash_t + extra);
    translate([0, 0, iso_top + wash_t]) cylinder(d = 5.5 + 2 * extra, h = 3 + extra);
    translate([0, 0, -1.7]) cylinder(d = 5.7 + 2 * extra, h = 1.7);
}
module soft_mounts() { color("#f472b6") gel(); color("#64748b") iso_metal(); }
module flow() {                                          // from the underside of the bottom plate down
    z = -arm_t - plate_t;
    color("#d97706") flow_pts() translate([0, 0, z - flow_gap]) cylinder(d = 4, h = flow_gap);
    color("#111827") translate([flow_x - flow_size[0]/2, -flow_size[1]/2, z - flow_gap - 1.6]) cube([flow_size[0], flow_size[1], 1.6]);
    color("#e5e7eb") translate([flow_x - 10, -5, z - flow_gap]) cube([6, 10, flow_plug]);
    color("#ca8a04") for (y = [-6.5, 6.5]) translate([flow_x + 3, y, z - flow_gap + flow_plug - flow_size[2]]) cylinder(d = 11, h = flow_size[2] - flow_plug - 1.6);
    color("#374151") translate([flow_x - 9, -3.5, z - flow_gap - 5]) cube([7, 7, 3.4]);
}
module flow_view() translate([flow_x - 4, 0, -arm_t - plate_t - flow_gap - 5])                 // 42 deg plus 4 deg to spare each side
    mirror([0, 0, 1]) cylinder(r1 = 4, r2 = 4 + 200 * tan(25), h = 200);
module others() { battery(); flow(); fc_stack(); soft_mounts(); }   // the camera section is checked in camera.scad

if (part == "top") top2d();
if (part == "bottom") bottom2d();
if (part == "pad") pad2d();
if (part == "frame" || part == "assembly") {
    color("#94a3b8") { top3d(); bottom3d(); }
    color("#cbd5e1") arms3d();
    color("#d97706") { spacers3d(); sleeves3d(); }
}
if (part == "assembly") {
    color("#1f2937") motors();
    color("#3b82f6") difference() { props(); props_cut(); }      // rings: the prop circles
    color("#fbbf24") battery();
    color("#34d399") fc_stack();
    soft_mounts();
}

// ---- checks: each of these must come out empty (make_frame.py)
edge = 2.4;             // least carbon around any hole
module sl() linear_extrude(1) children();
if (part == "chk_pad_edge") sl() difference() { pad_holes(2 * edge); pad_outline(); }
if (part == "chk_screw_heads") sl() intersection() {          // motor screw heads (6 mm, plus 1.5 for the weld) and the tube
    motor_pts(0) circle(d = 9); translate([-100 - tube_end, -tube/2]) square([100, tube]); }
if (part == "chk_plate_edge") sl() difference() {
    union() { plate_common_holes(2 * edge); mast_pts() circle(d = m3 + 2 * edge); stack_pts() circle(d = 7 + 2 * edge); iso_pts() circle(d = 7 + 2 * edge); offset(edge) slots(); flow_pts() circle(d = 2.4 + 2 * edge); }
    difference() { plate_outline(); windows(); } }
if (part == "chk_power_holes") sl() {                        // bottom plate only
    difference() { power_holes(2 * edge); difference() { plate_outline(); windows(false); } }
    intersection() { power_holes(edge); union() { plate_common_holes(edge); stack_pts() circle(d = 7 + edge); iso_pts() circle(d = 7 + edge); flow_pts() circle(d = 2.4 + edge); circle(d = 12 + edge); } } }
if (part == "rid_shelf") rid_shelf();
if (part == "chk_extras") {                                  // power parts and Remote ID against everything
    intersection() { power3d(); union() { top3d(); bottom3d(); arms3d(); spacers3d(); soft_mounts(); legs(); flow(); fc_stack(); } }
    intersection() { union() { rid_shelf(); rid3d(); } union() { mounts(); fc_stack(); top3d(); props(8); } }
    intersection() { rid_shelf(); rid3d(); } }
if (part == "chk_hole_overlap") sl() {      // holes and slots with half the web around each must not meet
    e = edge / 2;
    intersection() { plate_common_holes(2 * e); union() { stack_pts() circle(d = 7 + 2 * e); iso_pts() circle(d = 7 + 2 * e); offset(e) slots(); circle(d = 12 + 2 * e); } }
    intersection() { iso_pts() circle(d = 7 + 2 * e); offset(e) slots(); }
    intersection() { flow_pts() circle(d = 2.4 + 2 * e); union() { spacer_pts() circle(d = m3 + 2 * e); iso_pts() circle(d = 7 + 2 * e); } }
    intersection() { spacer_pts() circle(d = m3 + 2 * e); clamp_pts() circle(d = m3 + 2 * e); } }
module tubes2d() { tube2d(root_f, motor_f); tube2d(root_r, motor_r); }
if (part == "chk_arms_meet") sl() {
    intersection() { tubes2d(); mirror([0, 1]) tubes2d(); }
    intersection() { tube2d(root_f, motor_f); tube2d(root_r, motor_r); } }
if (part == "chk_spacers_arms") sl() intersection() { union() { spacer_pts() circle(d = 7); stack_pts() circle(r = head_clear); } mir() tubes2d(); }
if (part == "chk_props") intersection() { props(5); union() { others(); top3d(); bottom3d(); } }
if (part == "chk_parts") intersection() { union() { top3d(); bottom3d(); arms3d(); motors(); } others(); }
if (part == "leg") leg_part();
if (part == "chk_legs") intersection() { legs(); union() { arms3d(); top3d(); bottom3d(); motors(); battery(); flow(); props(8); } }
if (part == "chk_ground") intersection() {                // only the legs come within 10 mm of the ground
    union() { top3d(); bottom3d(); arms3d(); motors(); battery(); flow(); }
    translate([-400, -400, ground - 50]) cube([800, 800, 60]); }
if (part == "chk_legs_meet") intersection() { along(root_f, motor_f) leg_part(); union() { mirror([0, 1, 0]) along(root_f, motor_f) leg_part(); along(root_r, motor_r) leg_part(); } }
if (part == "chk_legs_meet_rear") intersection() { along(root_r, motor_r) leg_part(); mirror([0, 1, 0]) along(root_r, motor_r) leg_part(); }
if (part == "chk_leg_access") intersection() { legs(); union() {     // stack bolts, wire hole and the soft mounts' screws stay reachable
    translate([0, 0, -40]) linear_extrude(40) { stack_pts() circle(d = 7); circle(d = 12); iso_pts() circle(d = 7); } } }
if (part == "mast_base") mast_base();
if (part == "mast_top") mast_top();
if (part == "rx_cradle") rx_cradle();
if (part == "ant_holder") ant_holder();
if (part == "chk_mounts") {
    intersection() { mounts(); union() { arms3d(); top3d(); bottom3d(); motors(); battery(); fc_stack(); legs(); props(5); } }
    intersection() { mast_rod(); union() { gps_module(); receiver(); } }
    intersection() { receiver(); union() { rx_cradle(); ant_holder(); mast_base(); } }
    intersection() { rx_cradle(); union() { ant_holder(); mast_base(); } }
    intersection() { gps_module(); mast_top(); } }
if (part == "chk_antennas") intersection() { union() { antennas(); ant_holder(); } props(15); }   // 15 mm clear of the rear props
