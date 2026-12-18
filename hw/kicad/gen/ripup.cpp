// Local rip-up-and-reroute router for the last connections on fc_rev_a (driven by ripup.py).
// ripup <in.txt> <out.txt> <seconds> <seed>
// Dijkstra on a 0.05 mm grid over F.Cu, In2.Cu, B.Cu. Pads, holes, edge, rule areas and protected
// nets are hard obstacles; other tracks and vias may be crossed at a cost, then are removed and
// their net is rerouted. The best state seen (fewest open connections) is written out.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdint>
#include <fstream>
#include <iostream>
#include <map>
#include <numeric>
#include <queue>
#include <random>
#include <set>
#include <string>
#include <vector>
using namespace std;
struct P { double x, y; };
typedef vector<P> Poly;
struct Box { double x0 = 1e9, y0 = 1e9, x1 = -1e9, y1 = -1e9;
  void add(P p) { x0 = min(x0, p.x); y0 = min(y0, p.y); x1 = max(x1, p.x); y1 = max(y1, p.y); } };
static Box boxOf(const Poly& q) { Box b; for (auto p : q) b.add(p); return b; }
static bool apart(const Box& a, const Box& b, double m) {
  return a.x0 > b.x1 + m || b.x0 > a.x1 + m || a.y0 > b.y1 + m || b.y0 > a.y1 + m; }
static double dps(P p, P a, P b) {
  double dx = b.x - a.x, dy = b.y - a.y, l = dx * dx + dy * dy;
  double t = l > 0 ? max(0.0, min(1.0, ((p.x - a.x) * dx + (p.y - a.y) * dy) / l)) : 0;
  return hypot(p.x - a.x - t * dx, p.y - a.y - t * dy); }
static double cr(P a, P b, P c) { return (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x); }
static double dss(P a, P b, P c, P d) {
  if (cr(a, b, c) * cr(a, b, d) < 0 && cr(c, d, a) * cr(c, d, b) < 0) return 0;
  return min(min(dps(a, c, d), dps(b, c, d)), min(dps(c, a, b), dps(d, a, b))); }
static bool inside(P p, const Poly& q) {
  bool in = false;
  for (size_t i = 0, j = q.size() - 1; i < q.size(); j = i++)
    if ((q[i].y > p.y) != (q[j].y > p.y) &&
        p.x < (q[j].x - q[i].x) * (p.y - q[i].y) / (q[j].y - q[i].y) + q[i].x) in = !in;
  return in; }
static double dpoly(P p, const Poly& q) {
  if (inside(p, q)) return 0;
  double d = 1e9;
  for (size_t i = 0, j = q.size() - 1; i < q.size(); j = i++) d = min(d, dps(p, q[j], q[i]));
  return d; }
static bool polyTouch(const Poly& a, const Box& ba, const Poly& b, const Box& bb) {
  if (apart(ba, bb, 0)) return false;
  for (auto p : a) if (inside(p, b)) return true;
  for (size_t i = 0, j = b.size() - 1; i < b.size(); j = i++) {
    if (max(b[i].x, b[j].x) < ba.x0 || min(b[i].x, b[j].x) > ba.x1 ||
        max(b[i].y, b[j].y) < ba.y0 || min(b[i].y, b[j].y) > ba.y1) continue;
    for (size_t k = 0, l = a.size() - 1; k < a.size(); l = k++) if (dss(a[k], a[l], b[i], b[j]) < 1e-9) return true;
    if (inside(b[i], a)) return true;
  }
  return false; }

struct Net { string name; double clr = .15, w = .15; bool prot = false, gnd = false, plane = false; };
struct Pad { int net, mask; bool solder; Poly q; Box b; P h1, h2; double hr; P c; };
struct Wire { int id, net, layer; P a, b; double w, drill; bool fix = false; };   // layer -1: via, w = diameter; fix: locked copper, never moved
struct Area { int mask; bool novia; Poly q; };
struct Ring { P c; double r; int exempt; };                      // grommet ring: no copper but the exempt net's
struct Zone { int net, layer; Poly q; Box b; vector<int> cell; set<int> pad; };
static map<int, Net> nets; static vector<Pad> pads; static vector<Area> areas; static vector<Ring> rings; static vector<Zone> zones; static Poly edge;
const double G = .05, VD = .5, VH = .3, EPS = .003;
// the outer GND pours between the MCU, IMU and SD socket are too broken up to rely on (they change
// shape at every refill): GND there needs a track or via. In2's 3V3 pour only near the IMU.
static bool noPour(P p, int layer) {
  if (layer == 1) return fabs(p.x - 100) < 3.5 && fabs(p.y - 100) < 3.5;
  return p.x > 91 && p.x < 109 && p.y > 88 && p.y < 107; }
static int NX, NY, N; static double X0, Y0;
static P pt(int i, int j) { return {X0 + i * G, Y0 + j * G}; }
static vector<uint8_t> areaHard[3], areaVia;
static vector<uint8_t> hard[3], hardV; static vector<float> soft[3], softV;

template <class F> static void cells(Box b, double r, F f) {
  int i0 = max(0, (int)floor((b.x0 - r - X0) / G)), i1 = min(NX - 1, (int)ceil((b.x1 + r - X0) / G));
  int j0 = max(0, (int)floor((b.y0 - r - Y0) / G)), j1 = min(NY - 1, (int)ceil((b.y1 + r - Y0) / G));
  for (int j = j0; j <= j1; j++) for (int i = i0; i <= i1; i++) f(j * NX + i, pt(i, j)); }
static Box segBox(P a, P b) { Box x; x.add(a); x.add(b); return x; }

static void statics() {
  for (auto& v : areaHard) v.assign(N, 0);
  areaVia.assign(N, 0);
  for (int j = 0; j < NY; j++) for (int i = 0; i < NX; i++) {
    P p = pt(i, j); double d = 1e9;
    for (size_t k = 0, l = edge.size() - 1; k < edge.size(); l = k++) d = min(d, dps(p, edge[l], edge[k]));
    bool in = inside(p, edge); int c = j * NX + i;
    if (!in || d < .3 + .125 + .01) for (auto& v : areaHard) v[c] = 1;
    if (!in || d < .3 + VD / 2 + .01) areaVia[c] = 1;
  }
  for (auto& a : areas) cells(boxOf(a.q), VD, [&](int c, P p) {
    double d = dpoly(p, a.q);
    if (a.novia && d < VD / 2 + EPS) areaVia[c] = 1;
    for (int l = 0; l < 3; l++) if ((a.mask >> l & 1) && d < .125 + EPS) areaHard[l][c] = 1; });
}

// zone cells by scanline, and the pads each zone touches: both fixed for a run
static void zoneCache() {
  for (auto& z : zones) {
    for (int j = 0; j < NY; j++) {
      double y = Y0 + j * G + 1e-7; vector<double> xs;
      for (size_t i = 0, k = z.q.size() - 1; i < z.q.size(); k = i++)
        if ((z.q[i].y > y) != (z.q[k].y > y)) xs.push_back((z.q[k].x - z.q[i].x) * (y - z.q[i].y) / (z.q[k].y - z.q[i].y) + z.q[i].x);
      sort(xs.begin(), xs.end());
      for (size_t i = 0; i + 1 < xs.size(); i += 2)
        for (int c = max(0, (int)ceil((xs[i] - X0) / G)); c <= min(NX - 1, (int)floor((xs[i + 1] - X0) / G)); c++) if (!noPour(pt(c, j), z.layer)) z.cell.push_back(z.layer * N + j * NX + c);
    }
    for (int i = 0; i < (int)pads.size(); i++)
      if (pads[i].net == z.net && !noPour(pads[i].c, z.layer) && (pads[i].mask >> z.layer & 1) && polyTouch(pads[i].q, pads[i].b, z.q, z.b)) z.pad.insert(i);
  }
}

static void buildGrid(int net, const vector<Wire>& ws, const map<int, double>& rip) {
  const Net& n = nets[net]; double hw = n.w / 2, vr = VD / 2;
  for (int l = 0; l < 3; l++) { hard[l] = areaHard[l]; soft[l].assign(N, 0); }
  hardV = areaVia; softV.assign(N, 0);
  for (auto& r : rings) if (r.exempt != net) cells(segBox(r.c, r.c), r.r + vr + .01, [&](int c, P q) {
    double d = hypot(q.x - r.c.x, q.y - r.c.y) - r.r;
    if (d < vr + EPS) hardV[c] = 1;
    if (d < hw + EPS) hard[0][c] = hard[2][c] = 1; });                   // outer layers only
  for (auto& p : pads) {
    bool same = p.net == net && net > 0;
    if (p.hr > 0) cells(segBox(p.h1, p.h2), p.hr + .7, [&](int c, P q) {
      double d = dps(q, p.h1, p.h2) - p.hr;
      if (d < VH / 2 + .25 + EPS) hardV[c] = 1;
      if (!same) { if (d < hw + .25 + EPS) for (auto& h : hard) h[c] = 1; if (d < vr + .25 + EPS) hardV[c] = 1; } });
    // no via hole in or touching a pad that gets soldered: it would drain the joint
    if (p.solder) cells(p.b, .3, [&](int c, P q) { if (!hardV[c] && dpoly(q, p.q) < VH / 2 + .1) hardV[c] = 1; });
    if (same || !p.mask) continue;
    double clr = max(n.clr, nets[p.net].clr);
    cells(p.b, vr + clr + .01, [&](int c, P q) {
      double d = dpoly(q, p.q);
      if (d < vr + clr + EPS) hardV[c] = 1;
      if (d < hw + clr + EPS) for (int l = 0; l < 3; l++) if (p.mask >> l & 1) hard[l][c] = 1; });
  }
  for (auto& w : ws) {
    bool same = w.net == net;
    if (w.layer < 0) cells(segBox(w.a, w.a), 1, [&](int c, P q) {
      double d = hypot(q.x - w.a.x, q.y - w.a.y) - w.drill / 2;
      if (d < VH / 2 + .25 + EPS) { if (same || w.fix || nets[w.net].prot) hardV[c] = 1; } });
    if (same) continue;
    const Net& o = nets[w.net]; double clr = max(n.clr, o.clr);
    auto it = rip.find(w.net); float k = (float)(1 + (it == rip.end() ? 0 : it->second));
    cells(segBox(w.a, w.b), vr + clr + w.w / 2 + .01, [&](int c, P q) {
      double d = dps(q, w.a, w.b) - w.w / 2;
      if (d < vr + clr + EPS) { if (o.prot || w.fix) hardV[c] = 1; else softV[c] += 30 * k; }
      if (d < hw + clr + EPS) for (int l = 0; l < 3; l++) if (w.layer < 0 || w.layer == l) {
        if (o.prot || w.fix) hard[l][c] = 1; else soft[l][c] = max(soft[l][c], (w.layer < 0 ? 7.f : 4.f) * k); } });
  }
}

struct Comp { vector<int> pad, wire, zone; bool plane = false; int weight() const { return (int)(pad.size() + wire.size() + 100 * zone.size() + (plane ? 10000 : 0)); } };
static vector<Comp> comps(int net, const vector<Wire>& ws) {
  vector<int> pi, wi, zi;
  for (int i = 0; i < (int)pads.size(); i++) if (pads[i].net == net && pads[i].mask) pi.push_back(i);
  for (int i = 0; i < (int)ws.size(); i++) if (ws[i].net == net) wi.push_back(i);
  if (nets[net].plane) for (int i = 0; i < (int)zones.size(); i++) if (zones[i].net == net) zi.push_back(i);
  int np = (int)pi.size(), nw = (int)wi.size(), nz = (int)zi.size(), tot = np + nw + nz + 1, pl = tot - 1;
  vector<int> u(tot); iota(u.begin(), u.end(), 0);
  auto find = [&](int a) { while (u[a] != a) a = u[a] = u[u[a]]; return a; };
  auto join = [&](int a, int b) { u[find(a)] = find(b); };
  for (int a = 0; a < nw; a++) {
    const Wire& A = ws[wi[a]];
    for (int b = 0; b < a; b++) {
      const Wire& B = ws[wi[b]];
      if (A.layer >= 0 && B.layer >= 0 && A.layer != B.layer) continue;
      const double e = .001;
      if (dps(A.a, B.a, B.b) <= B.w / 2 + e || dps(A.b, B.a, B.b) <= B.w / 2 + e || dps(B.a, A.a, A.b) <= A.w / 2 + e || dps(B.b, A.a, A.b) <= A.w / 2 + e) join(a + np, b + np);
    }
    for (int b = 0; b < np; b++) {
      const Pad& Q = pads[pi[b]];
      if (A.layer >= 0 && !(Q.mask >> A.layer & 1)) continue;
      if (dpoly(A.a, Q.q) < A.w / 2 - .02 || dpoly(A.b, Q.q) < A.w / 2 - .02 || dps(Q.c, A.a, A.b) <= A.w / 2) join(a + np, b);
    }
    for (int z = 0; z < nz; z++) {
      const Zone& Z = zones[zi[z]];
      if (A.layer >= 0 && A.layer != Z.layer) continue;
      if ((!noPour(A.a, Z.layer) && inside(A.a, Z.q)) || (!noPour(A.b, Z.layer) && inside(A.b, Z.q))) join(a + np, np + nw + z);
    }
    if (nets[net].gnd && A.layer < 0) join(a + np, pl);
  }
  for (int b = 0; b < np; b++) {
    const Pad& Q = pads[pi[b]];
    for (int z = 0; z < nz; z++) if ((Q.mask >> zones[zi[z]].layer & 1) && zones[zi[z]].pad.count(pi[b])) join(b, np + nw + z);
    if (nets[net].gnd && Q.hr > 0) join(b, pl);
  }
  map<int, Comp> m;
  for (int a = 0; a < np; a++) m[find(a)].pad.push_back(pi[a]);
  for (int a = 0; a < nw; a++) m[find(a + np)].wire.push_back(wi[a]);
  for (int a = 0; a < nz; a++) m[find(a + np + nw)].zone.push_back(zi[a]);
  if (nets[net].gnd) m[find(pl)].plane = true;
  vector<Comp> r;
  for (auto& k : m) if (!k.second.pad.empty() || k.second.plane || (!k.second.zone.empty() && !k.second.wire.empty())) r.push_back(k.second);
  sort(r.begin(), r.end(), [](const Comp& a, const Comp& b) { return a.weight() < b.weight(); });
  return r; }

static void compCells(const Comp& c, const vector<Wire>& ws, vector<int>& out) {
  for (int i : c.pad) cells(pads[i].b, 0, [&](int k, P p) { if (dpoly(p, pads[i].q) == 0) for (int l = 0; l < 3; l++) if (pads[i].mask >> l & 1) out.push_back(l * N + k); });
  for (int i : c.wire) { auto& w = ws[i]; cells(segBox(w.a, w.b), w.w / 2, [&](int k, P p) {
    if (dps(p, w.a, w.b) < w.w / 2 - .02) for (int l = 0; l < 3; l++) if (w.layer < 0 || w.layer == l) out.push_back(l * N + k); }); }
  for (int i : c.zone) out.insert(out.end(), zones[i].cell.begin(), zones[i].cell.end()); }

// remove stubs of net m that end in nothing
static void prune(int m, vector<Wire>& ws, bool strictVia = false) {
  for (bool again = true; again;) {
    again = false;
    for (size_t i = 0; i < ws.size(); i++) { if (ws[i].net != m || ws[i].fix) continue;
      auto& w = ws[i]; int ends = 0;
      auto touched = [&](P p, double r) { 
        for (auto& Q_ : pads) if (Q_.net == m && (w.layer < 0 || (Q_.mask >> w.layer & 1)) && dpoly(p, Q_.q) < r - .02) return true;
        for (size_t k = 0; k < ws.size(); k++) { auto& o = ws[k]; if (k == i || o.net != m || (w.layer >= 0 && o.layer >= 0 && o.layer != w.layer)) continue;
          if (dps(p, o.a, o.b) <= max(o.w / 2, r)) return true; }
        return false; };
      if (w.layer < 0) {                           // a via must join copper (strict: on two layers)
        int cnt = 0, mask = 0;
        for (auto& o : ws) if (o.net == m && o.id != w.id && dps(w.a, o.a, o.b) <= w.w / 2 + o.w / 2) { cnt++; mask |= o.layer < 0 ? 7 : 1 << o.layer; }
        for (auto& Q_ : pads) if (Q_.net == m && dpoly(w.a, Q_.q) < w.w / 2) { cnt++; mask |= Q_.mask; }
        ends = cnt >= 2 && (!strictVia || (mask & (mask - 1))) ? 2 : 0; }
      else ends = touched(w.a, w.w / 2) + touched(w.b, w.w / 2);
      if (ends < 2) { ws.erase(ws.begin() + i); again = true; break; } } }
}

static mt19937 rng;
static bool routeNet(int net, vector<Wire>& ws, map<int, double>& rip, set<int>& hit, int& nextId) {
  auto cs = comps(net, ws);
  if (cs.size() < 2) return true;
  buildGrid(net, ws, rip);
  vector<int> st; compCells(cs[0], ws, st);
  vector<uint8_t> goal(3 * N, 0); bool plane = false;
  for (size_t i = 1; i < cs.size(); i++) { vector<int> g; compCells(cs[i], ws, g); for (int k : g) goal[k] = 1; plane |= cs[i].plane; }
  vector<float> best(3 * N, 1e18f); vector<int> prev(3 * N, -1);
  typedef pair<float, int> Q; priority_queue<Q, vector<Q>, greater<Q>> q;
  for (int s : st) if (!hard[s / N][s % N]) { best[s] = 0; q.push({0, s}); }
  static const int di[8] = {1, -1, 0, 0, 1, 1, -1, -1}, dj[8] = {0, 0, 1, -1, 1, -1, 1, -1};
  uniform_real_distribution<float> jit(.7f, 1.4f); float viaCost = 30 * jit(rng), sf = jit(rng);
  int end = -1; bool endVia = false; const int PLANE = 3 * N;
  float planeCost = 1e18f; int planeFrom = -1;
  while (!q.empty()) {
    auto [g, c] = q.top(); q.pop();
    if (c == PLANE) { end = planeFrom; endVia = true; break; }
    if (g > best[c]) continue;
    if (goal[c]) { end = c; break; }
    int l = c / N, k = c % N, i = k % NX, j = k / NX;
    int pd = prev[c] >= 0 && prev[c] / N == l ? k - prev[c] % N : 0;
    for (int d = 0; d < 8; d++) {
      int ii = i + di[d], jj = j + dj[d]; if (ii < 0 || jj < 0 || ii >= NX || jj >= NY) continue;
      int kk = jj * NX + ii; if (hard[l][kk]) continue;
      float w = (d < 4 ? 1.f : 1.4142f) * (1 + sf * soft[l][kk]) + (pd && pd != kk - k ? .05f : 0);
      if (g + w < best[l * N + kk]) { best[l * N + kk] = g + w; prev[l * N + kk] = c; q.push({g + w, l * N + kk}); }
    }
    if (!hardV[k]) {
      float w = viaCost + sf * softV[k];
      for (int m = 0; m < 3; m++) if (m != l && !hard[m][k] && g + w < best[m * N + k]) { best[m * N + k] = g + w; prev[m * N + k] = c; q.push({g + w, m * N + k}); }
      if (plane && g + w < planeCost) { planeCost = g + w; planeFrom = c; q.push({planeCost, PLANE}); }
    }
  }
  if (end < 0) return false;
  vector<int> path; for (int c = end; c >= 0; c = prev[c]) path.push_back(c);
  reverse(path.begin(), path.end());
  vector<Wire> add; const Net& n = nets[net];
  auto P_ = [&](int c) { return pt(c % N % NX, c % N / NX); };
  size_t a = 0;
  if (path.size() == 1 && !endVia) {            // copper already overlaps: a short piece ties the two together
    P p = P_(path[0]); add.push_back({nextId++, net, path[0] / N, p, {p.x + G, p.y}, n.w, 0}); }
  for (size_t i = 1; i < path.size(); i++) {
    if (path[i] / N != path[i - 1] / N) { if (i - 1 > a) add.push_back({nextId++, net, path[a] / N, P_(path[a]), P_(path[i - 1]), n.w, 0});
      add.push_back({nextId++, net, -1, P_(path[i]), P_(path[i]), VD, VH}); a = i; continue; }
    if (i - 1 > a && path[i] - path[i - 1] != path[i - 1] - path[i - 2]) { add.push_back({nextId++, net, path[a] / N, P_(path[a]), P_(path[i - 1]), n.w, 0}); a = i - 1; }
  }
  if (path.size() - 1 > a) add.push_back({nextId++, net, path[a] / N, P_(path[a]), P_(path.back()), n.w, 0});
  if (endVia) add.push_back({nextId++, net, -1, P_(end), P_(end), VD, VH});
  vector<Wire> keep; set<int> affected;
  for (auto& w : ws) {
    bool bad = false;
    if (w.net != net && !w.fix) for (auto& x : add) {
      double d = dss(x.a, x.b, w.a, w.b);
      if (x.layer < 0 && w.layer < 0 && d < VH / 2 + w.drill / 2 + .25) bad = true;
      if ((x.layer < 0 || w.layer < 0 || x.layer == w.layer) && d < x.w / 2 + w.w / 2 + max(n.clr, nets[w.net].clr) - 1e-6) bad = true;
      if (bad) break; }
    if (bad) { affected.insert(w.net); } else keep.push_back(w);
  }
  ws = keep; ws.insert(ws.end(), add.begin(), add.end());
  for (int m : affected) { rip[m] += .6; hit.insert(m); }
  // prune stubs left dangling on the ripped nets
  for (int m : affected) if (!nets[m].plane) prune(m, ws);
  return true; }

static int openOf(int net, const vector<Wire>& ws) { return (int)comps(net, ws).size() - 1; }

int main(int c, char** v) {
  ifstream f(v[1]); double secs = atof(v[3]); rng.seed(atoi(v[4])); string t; vector<Wire> ws; int nextId = 1000000;
  auto poly = [&]() { int n; f >> n; Poly q(n); for (auto& p : q) f >> p.x >> p.y; return q; };
  while (f >> t) {
    if (t == "N") { int id; f >> id; Net n; f >> n.name >> n.clr >> n.w >> n.prot >> n.gnd >> n.plane; nets[id] = n; }
    else if (t == "P") { Pad p; f >> p.net >> p.mask >> p.solder >> p.c.x >> p.c.y >> p.h1.x >> p.h1.y >> p.h2.x >> p.h2.y >> p.hr; p.q = poly(); p.b = boxOf(p.q); pads.push_back(p); }
    else if (t == "T") { Wire w; f >> w.id >> w.net >> w.layer >> w.a.x >> w.a.y >> w.b.x >> w.b.y >> w.w >> w.drill >> w.fix; ws.push_back(w); }
    else if (t == "A") { Area a; f >> a.mask >> a.novia; a.q = poly(); areas.push_back(a); }
    else if (t == "Z") { Zone z; f >> z.net >> z.layer; z.q = poly(); z.b = boxOf(z.q); zones.push_back(z); }
    else if (t == "R") { Ring r; f >> r.c.x >> r.c.y >> r.r >> r.exempt; rings.push_back(r); }
    else if (t == "E") edge = poly();
  }
  Box eb = boxOf(edge); X0 = eb.x0; Y0 = eb.y0; NX = (int)((eb.x1 - X0) / G) + 1; NY = (int)((eb.y1 - Y0) / G) + 1; N = NX * NY;
  statics(); zoneCache();
  auto T0 = chrono::steady_clock::now(); auto el = [&]() { return chrono::duration<double>(chrono::steady_clock::now() - T0).count(); };
  for (auto& n : nets) if (n.first > 0 && !n.second.prot && !n.second.plane) prune(n.first, ws, true);
  map<int, int> open; auto total = [&]() { int s = 0; for (auto& o : open) s += o.second; return s; };
  for (auto& n : nets) if (n.first > 0) { int o = openOf(n.first, ws); if (o > 0) { open[n.first] = o; printf("open %d %s\n", o, n.second.name.c_str()); } }
  auto best = ws; auto bestOpen = open; int bestN = total(), since = 0, it = 0; map<int, double> rip; set<int> dead;
  printf("start %d open\n", bestN);
  while (total() > 0 && el() < secs) {
    vector<int> q; for (auto& o : open) if (o.second > 0 && !dead.count(o.first)) q.push_back(o.first);
    if (q.empty()) { if (bestN == total() && since == 0 && dead.size() == bestOpen.size()) break; since = 1000; }
    else {
      int net = q[rng() % q.size()]; set<int> hit; it++;
      if (!routeNet(net, ws, rip, hit, nextId)) { dead.insert(net); printf("no path: %s\n", nets[net].name.c_str()); }
      hit.insert(net); for (int m : hit) open[m] = openOf(m, ws);
      if (total() < bestN) { bestN = total(); best = ws; bestOpen = open; since = 0; printf("%.0f s, iter %d: %d open\n", el(), it, bestN); fflush(stdout); } else since++;
    }
    if (since > 150) { ws = best; open = bestOpen; rip.clear(); dead.clear(); since = 0; }
  }
  for (auto& n : nets) if (n.first > 0) {          // final tidy: stubs, and scraps that reach no pad
    if (!n.second.prot && !n.second.plane) prune(n.first, best);
    set<int> keep; for (auto& c_ : comps(n.first, best)) for (int w : c_.wire) keep.insert(best[w].id);
    best.erase(remove_if(best.begin(), best.end(), [&](const Wire& w) { return w.net == n.first && !w.fix && !keep.count(w.id); }), best.end());
  }
  printf("end: %d open, %d iterations, %.0f s\n", bestN, it, el());
  for (auto& o : bestOpen) if (o.second > 0) printf("  still open %d %s\n", o.second, nets[o.first].name.c_str());
  double len = 0; for (auto& w : best) len += hypot(w.a.x - w.b.x, w.a.y - w.b.y);
  printf("RESULT %d %.1f\n", bestN, len);
  for (auto& o : bestOpen) if (o.second > 0) { auto cs = comps(o.first, best);
    for (size_t i = 0; i + 1 < cs.size(); i++) { printf("  part of %s:", nets[o.first].name.c_str());
      for (int p : cs[i].pad) printf(" pad(%.2f,%.2f)", pads[p].c.x, pads[p].c.y);
      for (int w : cs[i].wire) printf(" L%d(%.3f,%.3f)-(%.3f,%.3f)", best[w].layer, best[w].a.x, best[w].a.y, best[w].b.x, best[w].b.y);
      printf(" zones %d\n", (int)cs[i].zone.size()); } }
  ofstream g(v[2]); g.precision(9);
  for (auto& w : best) g << w.id << ' ' << w.net << ' ' << w.layer << ' ' << w.a.x << ' ' << w.a.y << ' ' << w.b.x << ' ' << w.b.y << ' ' << w.w << ' ' << w.drill << '\n';
}
