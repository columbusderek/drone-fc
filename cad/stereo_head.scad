// PAROL6 stereo head v0.4: one printed part that holds the two Arducam OV9281
// camera boards (B0266 kit), the Arducam CamArray HAT (UC-512D) and the Jetson
// Orin Nano dev kit carrier, on a captive 1/4"-20 tripod nut.  Units: mm.
//
// Frame: x = across (left/right), y = depth (0 = front face of the camera bar,
// +y towards the back), z = up (0 = bed / underside of the base).
// Printed base-down as modelled: no supports.  Every overhang is 45 deg or less
// (teardrop bosses and holes, peaked lens-window roofs, chamfered flange).
// The camera boards sit on the BACK of the bar; their lens holders poke forward
// through the windows.  The HAT sits on the back of the bar between them,
// component side facing back.  The Jetson carrier sits on four standoffs, I/O
// ports facing back (+y).
//
// part = "print"    : the printed part only (STL export)
// part = "assembly" : printed part + ghost boards, Jetson and cable runs
//
// Sources (C:\Projects\parol6\cad\vision):
//   OV9281_MIPI_Camera_Module_M12_DS.pdf       camera board, holes, lens holder, lens
//   arducam_camarray_uc512d_dimension.png      HAT outline, holes, connectors
//   jetson_orin_nano_devkit_carrier_board_specification_sp.pdf (SP-11324-001 v1.3)
//                                              carrier size, component heights;
//                                              hole and connector positions scaled
//                                              from its top/bottom-view figures (+-0.3)
// >>> Measured by the user: camera board 1.8 thick, cables ~125, Jetson M2.5 screws.

part = "print";   // [print, assembly]

/* [Stereo] */
baseline      = 150;   // camera centre-to-centre (decided: ~0.26 mm depth error at 0.6 m)
cam_z         = 40;    // camera centre height above the bed

/* [Camera board, Arducam OV9281 (datasheet)] */
cam_board     = 40;    // 40 x 40
cam_board_t   = 1.8;   // measured
cam_hole_pitch= 34.04; // square hole pattern
cam_hole_d    = 2.4;   // board holes are 2.1 (M2); 2.4 = M2 clearance in the bar
lens_holder_w = 18;    // M12 holder body width
lens_holder_h = 7;     // holder height in front of the board
lens_ear_w    = 28;    // holder flange with its two screw ears (across x)
lens_ear_t    = 4;     // holder mounting flange thickness on the board (measured ~4)
lens_ear_h    = 9;     // tab height (z) incl. screw heads
lens_relief   = 2.5;   // pocket in the bar's back face for the tabs (45 deg roof)
lens_d        = 14;    // M27280M07S lens head
lens_head_l   = 4.3;   // lens head length in front of the holder (thread fully in)
lens_clear    = 1.5;   // clearance each side of the holder in the window
cam_standoff  = 3;     // boss height behind the bar
cam_boss_d    = 6;
cam_back_h    = 5;     // FPC connector on the board's back, at its bottom edge

/* [CamArray HAT, Arducam UC-512D (drawing)] */
// Drawing frame: u right, v up, component side, origin at the board centre.
hat_du        = 56;    // drawing width
hat_dv        = 65;    // drawing height
hat_t         = 1.6;
hat_hole_su   = 49;    // hole spacing along u
hat_hole_sv   = 58;    // hole spacing along v
hat_hole_l    = 4;     // left holes: centre to left edge
hat_hole_b    = 4;     // bottom holes: centre to bottom edge
hat_hole_d    = 2.2;   // board holes 2.76 (M2.5): 2.2 = M2.5 self-tap pilot
hat_conn_tx   = [14.9, 20.2];   // MIPI TX (to Jetson) centre (u, v), opens to +v
hat_conn_rx0  = [22.8,  5.7];   // MIPI RX0 centre, opens to +u
hat_conn_rx1  = [22.8, -13.5];  // MIPI RX1 centre, opens to +u
// Mounted turned so the drawing's +u edge (RX0/RX1) faces DOWN and the TX
// connector opens towards -x:  x = -v,  z = hat_cz - u.  Seen from the back
// the board is 65 wide (x) by 56 tall (z).
hat_cz        = 44;    // HAT centre height (FPC bend room below, flange chamfer above)
hat_standoff  = 8;     // boss height: clears parts on the HAT's front (towards the bar)
hat_boss_d    = 6.5;
hat_back_h    = 6;     // tallest part on the HAT's back (FPC connectors)

/* [Jetson Orin Nano dev kit carrier (spec + figures)] */
// Carrier frame: u from the jack-side edge, w from the rear (port) edge.
jet_w         = 100;
jet_d         = 79;
jet_t         = 1.57;
jet_top_max   = 16.7;  // tallest carrier-top part (ports)
jet_under     = 4.3;   // tallest part under the carrier (spec max)
jet_sink_h    = 25;    // module + heatsink + fan above the carrier (ghost only)
jet_hole_u    = [4.1, 90.1];    // the four holes the dev kit's feet use: 86 x 58
jet_hole_w    = [17.0, 75.0];
jet_hole_d    = 2.2;   // M2.5 screws (user): self-tap pilot
jet_standoff  = 12;    // carrier underside height above the base top
jet_gap       = 32;    // gap from the bar's back face to the carrier's front edge
jack_side     = -1;    // barrel jack corner is at -x (ports face +y)
jack_u        = 6;     // DC jack centre from the jack-side edge
cam1_from_rear= 33.6;  // camera connector nearest the jack: centre from the rear edge
cam1_inset    = 2.6;   // its centre from the jack-side edge; it opens towards that edge
cam0_from_rear= 58.8;  // the other camera connector (ghost only)

/* [Cables] */
cam_cable_len = 125;   // kit cables, measured ~125
hat_cable_len = 125;   // kit cables, measured ~125
fold_allow    = 10;    // extra length per run for folds and the bend into each connector
fpc_bend      = 8;     // room needed beside a connector for the FPC to turn

/* [Structure] */
bar_t         = 6;     // camera bar thickness
bar_h         = 86;    // bar height above the base top (HAT must clear the flange chamfer)
base_t        = 6;     // base plate thickness
flange_d      = 16;    // top stiffening flange depth
flange_t      = 5;
gusset_t      = 6;
margin        = 10;    // bar beyond the camera boards
jet_margin    = 6;     // base beyond the Jetson carrier (sides and rear)
jet_boss_d    = 7;
tripod_nut_af = 11.3;  // 1/4"-20 hex nut is 7/16" (11.11) across flats
tripod_nut_h  = 6;
tripod_floor  = 3;     // plastic under the nut (takes the tripod screw's pull)
tripod_boss_d = 22;
tripod_bolt_d = 6.8;
bed_x         = 350;   // Creality K2 Plus (checks only)
bed_y         = 350;

$fn = 48;
eps = 0.01;

// ---------- derived ----------
bar_w    = baseline + cam_board + 2*margin;
jet_y0   = bar_t + jet_gap;                   // carrier front edge (y)
jet_cy   = jet_y0 + jet_d/2;
base_d   = jet_y0 + jet_d + jet_margin;
jet_z    = base_t + jet_standoff;             // carrier underside (z)
jet_top  = jet_z + jet_t;
cam_x    = [-baseline/2, baseline/2];
lens_window = lens_holder_w + 2*lens_clear;
cam_y    = bar_t + cam_standoff;              // camera board front face (y)
hat_y    = bar_t + hat_standoff;              // HAT front face (y)
hat_w    = hat_dv;                            // as mounted: across x
hat_h    = hat_du;                            //             tall in z
hat_z0   = hat_cz - hat_h/2;
hat_back = hat_y + hat_t + hat_back_h;
boss_top = tripod_floor + tripod_nut_h;
chamfer_z = base_t + bar_h - flange_t - (flange_d - bar_t);

// HAT drawing (u, v) -> bar (x, z)
function hat_xz(p) = [-p[1], hat_cz - p[0]];
hat_hole_uv = [[-hat_du/2 + hat_hole_l,               -hat_dv/2 + hat_hole_b],
               [-hat_du/2 + hat_hole_l + hat_hole_su, -hat_dv/2 + hat_hole_b],
               [-hat_du/2 + hat_hole_l,               -hat_dv/2 + hat_hole_b + hat_hole_sv]];
// Jetson carrier (u, w) -> base (x, y)
function jet_xy(u, w) = [jack_side * (jet_w/2 - u), jet_y0 + jet_d - w];
jet_holes = [for (u = jet_hole_u, w = jet_hole_w) jet_xy(u, w)];
// Tripod nut under the estimated centre of mass (Jetson 175 g, bar + cameras ~100 g)
tripod_y = (175*jet_cy + 100*(bar_t + 10)) / 275;

// ---------- helpers ----------
module hex(af, h) { cylinder(d = af / cos(30), h = h, $fn = 6); }

// 2D teardrop: circle with a 45 deg point; dir = +1 points to 3D +z after ybar()
module teardrop2d(d, dir) {
    hull() { circle(d = d); translate([0, dir * d/2 * sqrt(2)]) square(eps, center = true); }
}
// extrude a 2D profile (2D x -> 3D x, 2D y -> 3D z) along +y from y = y0 for length h
module ybar(y0, h) { translate([0, y0, 0]) rotate([-90, 0, 0]) mirror([0, 1, 0]) linear_extrude(h) children(); }

module boss_y(x, z, y0, h, d)  { translate([x, 0, z]) ybar(y0, h) teardrop2d(d, -1); }  // point down: no overhang under it
module hole_y(x, z, y0, h, d)  { translate([x, 0, z]) ybar(y0, h) teardrop2d(d,  1); }  // point up: self-supporting roof

// square window with a 45 deg peaked roof
module window_y(x, z, y0, h, w) {
    translate([x, 0, z]) ybar(y0, h)
        polygon([[-w/2, -w/2], [w/2, -w/2], [w/2, w/2], [0, w], [-w/2, w/2]]);
}

// ---------- printed part ----------
module bar() {
    translate([-bar_w/2, 0, 0]) cube([bar_w, bar_t, base_t + bar_h]);
    // top flange with a 45 deg chamfer underneath so it prints without support
    translate([-bar_w/2, 0, base_t + bar_h - flange_t]) cube([bar_w, flange_d, flange_t]);
    hull() {
        translate([-bar_w/2, bar_t - eps, chamfer_z]) cube([bar_w, eps, eps]);
        translate([-bar_w/2, bar_t - eps, base_t + bar_h - flange_t]) cube([bar_w, flange_d - bar_t + eps, eps]);
    }
}

module gussets() {
    // at both ends of the bar, tying it to the base
    for (sx = [-1, 1])
        translate([sx * (bar_w/2 - gusset_t/2) - gusset_t/2, bar_t - eps, base_t - eps])
            rotate([90, 0, 90]) linear_extrude(gusset_t)
                polygon([[0, 0], [jet_gap - 2, 0], [0, bar_h - flange_t + eps]]);
}

module base() {
    translate([-bar_w/2, 0, 0]) cube([bar_w, jet_y0, base_t]);                    // full width under the bar
    translate([-(jet_w + 2*jet_margin)/2, 0, 0]) cube([jet_w + 2*jet_margin, base_d, base_t]);
    for (p = jet_holes)                                                            // Jetson standoffs
        translate([p[0], p[1], base_t - eps]) cylinder(d = jet_boss_d, h = jet_standoff + eps);
    translate([0, tripod_y, 0]) cylinder(d = tripod_boss_d, h = boss_top);         // tripod boss
}

module cam_bosses() {
    for (cx = cam_x, sx = [-1, 1], sz = [-1, 1])
        boss_y(cx + sx * cam_hole_pitch/2, cam_z + sz * cam_hole_pitch/2, bar_t - eps, cam_standoff + eps, cam_boss_d);
}

module hat_bosses() {
    for (p = hat_hole_uv) let (q = hat_xz(p))
        boss_y(q[0], q[1], bar_t - eps, hat_standoff + eps, hat_boss_d);
}

module holes() {
    for (cx = cam_x) window_y(cx, cam_z, -1, bar_t + 2, lens_window);             // lens windows
    for (cx = cam_x) hull() {                                                     // relief for the holder's screw tabs
        translate([cx - lens_ear_w/2 - 0.5, bar_t - lens_relief, cam_z - lens_ear_h/2]) cube([lens_ear_w + 1, lens_relief + 1, lens_ear_h]);
        translate([cx - lens_ear_w/2 - 0.5, bar_t, cam_z - lens_ear_h/2]) cube([lens_ear_w + 1, 1, lens_ear_h + lens_relief]);
    }
    for (cx = cam_x, sx = [-1, 1], sz = [-1, 1])                                  // camera M2 through, nut on the board side
        hole_y(cx + sx * cam_hole_pitch/2, cam_z + sz * cam_hole_pitch/2, -1, bar_t + cam_standoff + 2, cam_hole_d);
    for (p = hat_hole_uv) let (q = hat_xz(p))                                     // HAT: self-tap from the back
        hole_y(q[0], q[1], -1, bar_t + hat_standoff + 2, hat_hole_d);
    for (p = jet_holes)                                                           // Jetson standoff pilots (blind)
        translate([p[0], p[1], 1]) cylinder(d = jet_hole_d, h = base_t + jet_standoff);
    // tripod: bolt hole from below + captive 1/4"-20 nut pocket from the top
    translate([0, tripod_y, -1]) cylinder(d = tripod_bolt_d, h = boss_top + 2);
    translate([0, tripod_y, tripod_floor]) hex(tripod_nut_af, tripod_nut_h + 1);
}

module printed() {
    difference() {
        union() { bar(); gussets(); base(); cam_bosses(); hat_bosses(); }
        holes();
    }
}

// ---------- assembly ghosts and cable runs ----------
tx      = hat_xz(hat_conn_tx);
rx      = [hat_xz(hat_conn_rx0), hat_xz(hat_conn_rx1)];
cam1    = jet_xy(cam1_inset, cam1_from_rear);
cam0    = jet_xy(cam1_inset, cam0_from_rear);
route_x = jack_side * (jet_w/2 + 4);           // run down the outside of the jack-side edge
route_z = jet_top + 2;
fpc_y   = hat_y + hat_t + 2;                   // FPC height above the HAT
under_z = hat_z0 - fpc_bend + 2;               // camera FPCs run under the HAT

// camera FPC: connector at the board's bottom edge (back) -> down -> across under
// the HAT -> up into an RX connector on the HAT's bottom edge.
// Each camera takes the RX connector on its own side.
function cam_rx(s) = s < 0 ? (rx[0][0] < rx[1][0] ? rx[0] : rx[1]) : (rx[0][0] < rx[1][0] ? rx[1] : rx[0]);
function cam_path(s) = let (r = cam_rx(s)) [
    [s * baseline/2, cam_y + cam_board_t + cam_back_h/2, cam_z - cam_board/2 + 2],
    [s * baseline/2, fpc_y, under_z],
    [r[0],           fpc_y, under_z],
    [r[0],           fpc_y, r[1]]];
// HAT TX -> out past the HAT's -x edge -> one 45 deg fold, diagonally down and back
// to the carrier's front corner on the jack side -> back along the outside of that
// edge -> into the camera connector nearest the jack.
hat_path = [
    [tx[0],               fpc_y,      tx[1]],
    [-hat_w/2 - 4,        fpc_y,      tx[1]],
    [route_x,             jet_y0 - 5, route_z],
    [route_x,             cam1[1],    route_z],
    [cam1[0],             cam1[1],    route_z]];

function path_len(p, i = 0) = i >= len(p) - 1 ? 0 : norm(p[i+1] - p[i]) + path_len(p, i + 1);

module run(p, d = 3) { for (i = [0 : len(p) - 2]) hull() { translate(p[i]) sphere(d = d, $fn = 12); translate(p[i+1]) sphere(d = d, $fn = 12); } }

// box on the carrier from (u0, w0) to (u1, w1), z0 up for h
module jbox(u0, w0, u1, w1, z0, h) {
    a = jet_xy(u0, w0); b = jet_xy(u1, w1);
    translate([min(a[0], b[0]), min(a[1], b[1]), z0]) cube([abs(b[0] - a[0]), abs(b[1] - a[1]), h]);
}
// HAT connector ghost: centre (u, v), long axis along v when it opens along u
module hat_conn(p, along_v) {
    q = hat_xz(p); cl = 16; wid = 5;
    translate([q[0] - (along_v ? cl : wid)/2, hat_y + hat_t, q[1] - (along_v ? wid : cl)/2])
        cube([along_v ? cl : wid, 2, along_v ? wid : cl]);
}

module ghosts() {
    for (cx = cam_x) {
        color("seagreen", 0.55) translate([cx - cam_board/2, cam_y, cam_z - cam_board/2]) cube([cam_board, cam_board_t, cam_board]);
        color("seagreen", 0.8)  translate([cx - 10, cam_y + cam_board_t, cam_z - cam_board/2]) cube([20, cam_back_h, 6]);
        color("dimgray", 0.8)   translate([cx - lens_ear_w/2, cam_y - lens_ear_t, cam_z - lens_ear_h/2]) cube([lens_ear_w, lens_ear_t, lens_ear_h]);
        color("dimgray", 0.8)   translate([cx - lens_holder_w/2, cam_y - lens_holder_h, cam_z - lens_holder_w/2]) cube([lens_holder_w, lens_holder_h, lens_holder_w]);
        color("black", 0.8)     translate([cx, cam_y - lens_holder_h, cam_z]) rotate([90, 0, 0]) cylinder(d = lens_d, h = lens_head_l);
    }
    color("royalblue", 0.5) translate([-hat_w/2, hat_y, hat_z0]) cube([hat_w, hat_t, hat_h]);
    color("navy", 0.9) { hat_conn(hat_conn_tx, false); hat_conn(hat_conn_rx0, true); hat_conn(hat_conn_rx1, true); }
    // Jetson: carrier, module + heatsink, rear I/O, DC jack, camera connectors, underside
    color("darkgreen", 0.5) jbox(0, 0, jet_w, jet_d, jet_z, jet_t);
    color("silver", 0.45)   jbox(12, 26, 86, 78, jet_top, jet_sink_h);
    color("gray", 0.6)      jbox(13, -2, 95, 14, jet_top, jet_top_max);
    color("gold", 0.8)      jbox(jack_u - 4.5, -2, jack_u + 4.5, 13, jet_top, 11);
    color("red", 0.9)       translate([cam1[0] - 2.5, cam1[1] - 8, jet_top]) cube([5, 16, 3]);
    color("orange", 0.9)    translate([cam0[0] - 2.5, cam0[1] - 8, jet_top]) cube([5, 16, 3]);
    color("purple", 0.4)    jbox(12, 20, 88, 75, jet_z - jet_under, jet_under);
    // cable runs
    color("orange") for (s = [-1, 1]) run(cam_path(s));
    color("red") run(hat_path);
}

if (part == "assembly") { color("lightsteelblue") printed(); ghosts(); }
else printed();

// ---------- checks (OpenSCAD console) ----------
function ok(c) = c ? "  OK" : "  <<< CLASH";
cam_len = max(path_len(cam_path(-1)), path_len(cam_path(1))) + fold_allow;
hat_len = path_len(hat_path) + fold_allow;
hat_hole_xz = [for (p = hat_hole_uv) hat_xz(p)];
echo(str("bar ", bar_w, " x base ", base_d, " mm, height ", base_t + bar_h, "; bed ", bed_x, " x ", bed_y, ok(bar_w <= bed_x && base_d <= bed_y)));
echo(str("tripod nut at y=", tripod_y, " (Jetson y ", jet_y0, "..", jet_y0 + jet_d, ")"));
echo(str("HAT holes (x, z): ", hat_hole_xz, "; TX at ", tx, ", RX0 ", rx[0], ", RX1 ", rx[1]));
echo(str("Jetson standoffs (x, y): ", jet_holes));
echo(str("HAT top z=", hat_z0 + hat_h, " vs flange chamfer bottom z=", chamfer_z, ok(hat_z0 + hat_h < chamfer_z)));
echo(str("HAT bottom z=", hat_z0, " vs base top z=", base_t, ": FPC bend room ", hat_z0 - base_t, ok(hat_z0 - base_t >= fpc_bend)));
echo(str("HAT edge x=", hat_w/2, " vs camera board edge x=", baseline/2 - cam_board/2, ok(hat_w/2 + 2 < baseline/2 - cam_board/2)));
echo(str("camera board edge x=", baseline/2 + cam_board/2, " vs gusset inner face x=", bar_w/2 - gusset_t, ok(baseline/2 + cam_board/2 < bar_w/2 - gusset_t)));
echo(str("lens window ", lens_window, ": web to the camera bosses ", cam_hole_pitch/2 - cam_boss_d/2 - lens_window/2, ok(cam_hole_pitch/2 - cam_boss_d/2 > lens_window/2)));
echo(str("lens holder tabs ", lens_ear_t, " vs room behind the bar ", cam_standoff + lens_relief, ok(lens_ear_t + 0.5 <= cam_standoff + lens_relief)));
echo(str("tab relief edge x=", lens_ear_w/2 + 0.5, " vs camera boss edge x=", cam_hole_pitch/2 - cam_boss_d/2, ok(lens_ear_w/2 + 0.5 < cam_hole_pitch/2 - cam_boss_d/2 || lens_ear_h/2 + lens_relief < cam_hole_pitch/2 - cam_boss_d/2)));
echo(str("lens front y=", cam_y - lens_holder_h - lens_head_l, " vs bar front y=0 (must stick out: no vignetting)", ok(cam_y - lens_holder_h - lens_head_l < 0)));
echo(str("HAT back y=", hat_back, " vs Jetson front y=", jet_y0, " (gap ", jet_y0 - hat_back, ")", ok(jet_y0 - hat_back >= fpc_bend)));
echo(str("Jetson lowest part z=", jet_z - jet_under, " vs tripod boss top z=", boss_top, ok(jet_z - jet_under > boss_top + 1)));
echo(str("Jetson standoffs on the base: ", ok(max([for (p = jet_holes) abs(p[0])]) + jet_boss_d/2 < jet_w/2 + jet_margin)));
echo(str("camera -> HAT FPC path ", round(cam_len), " mm (incl. ", fold_allow, " folds) vs cable ", cam_cable_len, ok(cam_len <= cam_cable_len)));
echo(str("HAT -> Jetson CAM (nearest jack) FPC path ", round(hat_len), " mm (incl. ", fold_allow, " folds) vs cable ", hat_cable_len, ok(hat_len <= hat_cable_len)));
