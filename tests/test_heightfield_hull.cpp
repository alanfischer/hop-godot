// The heightfield traced as a hull (hop_heightfield_hull.h), checked four ways:
//
//   - a point sweep against hop's own heightfield_traceable::trace_segment, the raycast the
//     game runs today: the same triangles, so the same crossings;
//   - fixed16 against double, on inputs on the Q16.16 grid, as test_bsp_hull_fixed does;
//   - a box swept as a point over the grown grid against an exact reference: the first time
//     its bottom goes below the highest ground under its footprint, found by brute force;
//   - the same box sweeps against hop's trace_solid with a box, the triangle path the game
//     takes today, and still takes for a heightfield with no grids grown.
//
// Units are GoldSrc's: 32-unit cells, a 32 x 32 x 72 player box.

#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdio>
#include <memory>
#include <vector>

#include <hop/hop.h>
#include <hop/traceables/heightfield_traceable.h>

#include "hop_heightfield_hull.h"

using F = hop::fixed16;
using FM = hopbsp::hull_math<F>;
using T = double;
using V = hop::vec3<T>;

static double dbl(F x) { return x.raw / 65536.0; }
static double grid(double x) { return dbl(FM::lit(x)); }

static uint32_t rng = 2026;
static uint32_t next() {
	rng ^= rng << 13;
	rng ^= rng >> 17;
	rng ^= rng << 5;
	return rng;
}
static double uniform(double lo, double hi) { return grid(lo + (hi - lo) * (next() / 4294967296.0)); }

static constexpr int W = 33, D = 33;
static constexpr double CELL = 32;
static constexpr double ORIGIN = -(W - 1) * CELL / 2; // centred, as hop's traceable is

// A constant in either scalar.
template <typename S> static S lit(double x) { return hopbsp::hull_math<S>::lit(x); }

// A field's geometry: the test's grid, centred.
template <typename S, typename H> static void frame(hopbsp::heightfield<S, H> &f) {
	f.width = W;
	f.depth = D;
	for (int k = 0; k < 2; ++k) {
		f.origin[k] = lit<S>(ORIGIN);
		f.cell[k] = lit<S>(CELL);
	}
}

// The grid grown for a box of half width hx, as a caller would grow it.
template <typename S, typename H>
static void grow_for(const hopbsp::heightfield<S, H> &f, double hx, hopbsp::grown_field<S> &out) {
	const S r = lit<S>(hx) / f.cell[0];
	hopbsp::grow(f, hopbsp::fit_footprint<S>(r, r), out);
}

// hop's segment for ours: it is Y up, so our (x, y, z) is its (x, z, y).
static hop::segment<T> hop_segment(const double a[3], const double b[3]) {
	hop::segment<T> seg;
	seg.set_start_end(V(a[0], a[2], a[1]), V(b[0], b[2], b[1]));
	return seg;
}

// Rolling hills, steep banks and noise, on the Q16.16 grid so every scalar sees the same
// ground. Under 256 in magnitude, so a float holds each exactly too.
struct terrain {
	std::vector<double> hd;
	std::vector<F> hf;
	std::vector<float> hfloat;
	hopbsp::heightfield<double> d;
	hopbsp::heightfield<F> f;

	explicit terrain(bool flat = false) {
		for (int j = 0; j < D; ++j)
			for (int i = 0; i < W; ++i) {
				double h = 0;
				if (!flat) {
					h = 90 * std::sin(i * 0.35) * std::cos(j * 0.27) + 40 * std::sin(i * 0.9 + j * 0.6);
					if (i > 20 && i < 24) h += 60; // a ridge with steep banks
					h += uniform(-6, 6);
				}
				hd.push_back(grid(h));
				hf.push_back(FM::lit(grid(h)));
				hfloat.push_back((float)grid(h));
			}
		d.heights = { hd.data(), W };
		f.heights = { hf.data(), W };
		frame(d);
		frame(f);
	}

	// The game's traceable over the same heights: Y up, so our (x, y, z) is its (x, z, y).
	std::unique_ptr<hop::heightfield_traceable<T>> traceable() const {
		auto t = std::make_unique<hop::heightfield_traceable<T>>();
		t->build(W, D, hfloat.data(), V(CELL, 1, CELL), V());
		return t;
	}

	double height(double x, double y) const {
		double h = 0;
		bool ok = hopbsp::field_height(d, x, y, h);
		assert(ok);
		(void)ok;
		return h;
	}
};

static void to_f(const double in[3], F out[3]) {
	for (int k = 0; k < 3; ++k) out[k] = FM::lit(in[k]);
}
static double len3(const double a[3], const double b[3]) {
	return std::sqrt((a[0] - b[0]) * (a[0] - b[0]) + (a[1] - b[1]) * (a[1] - b[1]) + (a[2] - b[2]) * (a[2] - b[2]));
}

struct stats {
	std::vector<double> v;
	void add(double x) { v.push_back(x); }
	double pct(double p) {
		if (v.empty()) return 0;
		std::sort(v.begin(), v.end());
		return v[std::min(v.size() - 1, (size_t)(p * v.size()))];
	}
	double worst() { return pct(1); }
	double mean() {
		double s = 0;
		for (double x : v) s += x;
		return v.empty() ? 0 : s / v.size();
	}
};

// A point anywhere over the grid, kept a cell in from the edge.
static void somewhere(double p[2]) {
	p[0] = uniform(ORIGIN + CELL, -ORIGIN - CELL);
	p[1] = uniform(ORIGIN + CELL, -ORIGIN - CELL);
}

// --- a point sweep is hop's raycast ------------------------------------------------------

static void point_sweeps_match_hops_raycast() {
	terrain t;
	auto ht = t.traceable();
	int hits = 0, n = 4000, disagree = 0;
	stats err;
	for (int k = 0; k < n; ++k) {
		double a[3], b[3];
		somewhere(a);
		a[2] = grid(t.height(a[0], a[1]) + uniform(1, 120));
		b[0] = grid(std::clamp(a[0] + uniform(-300, 300), ORIGIN, -ORIGIN));
		b[1] = grid(std::clamp(a[1] + uniform(-300, 300), ORIGIN, -ORIGIN));
		b[2] = grid(t.height(b[0], b[1]) + uniform(-150, 40));

		hopbsp::hull_trace<double> tr = hopbsp::heightfield_sweep(t.d, a, b, 0.0, -hopbsp::DIST_EPSILON); // no back-off: the crossing itself

		hop::collision<T> c;
		ht->trace_segment(c, V(), hop::mat3<T>(), hop_segment(a, b), hop::default_trace_query);
		const bool hop_hit = c.time < 1.0;

		if (tr.hit != hop_hit) {
			++disagree;
			continue;
		}
		if (!tr.hit) continue;
		++hits;
		err.add(std::fabs(tr.fraction - c.time) * len3(a, b));
		// Same triangle, same normal (ours is (x, y, z), hop's (x, z, y)).
		assert(std::fabs(tr.normal[0] - c.normal.x) < 1e-9 && std::fabs(tr.normal[1] - c.normal.z) < 1e-9 &&
		       std::fabs(tr.normal[2] - c.normal.y) < 1e-9);
	}
	printf("  point sweeps vs hop's raycast: %d of %d hit, %d disagree; position error mean %.2g, worst %.2g units\n",
	       hits, n, disagree, err.mean(), err.worst());
	assert(disagree == 0);
	assert(err.worst() < 1e-6);
	assert(hits > n / 2);
}

// --- fixed16 against double ---------------------------------------------------------------

static void fixed16_matches_double() {
	terrain t;
	int n = 4000, hits = 0, disagree = 0;
	stats pos, nrm;
	for (int k = 0; k < n; ++k) {
		double a[3], b[3];
		somewhere(a);
		a[2] = grid(t.height(a[0], a[1]) + uniform(0.5, 120));
		const bool walk = k % 2 == 0; // half like a walk: short, along the ground
		const double reach = walk ? 24 : 600;
		b[0] = grid(std::clamp(a[0] + uniform(-reach, reach), ORIGIN, -ORIGIN));
		b[1] = grid(std::clamp(a[1] + uniform(-reach, reach), ORIGIN, -ORIGIN));
		b[2] = grid(walk ? a[2] + uniform(-20, 5) : t.height(b[0], b[1]) + uniform(-150, 40));

		F af[3], bf[3];
		to_f(a, af);
		to_f(b, bf);
		auto td = hopbsp::heightfield_sweep(t.d, a, b);
		auto tf = hopbsp::heightfield_sweep(t.f, af, bf);
		if (td.hit != tf.hit) {
			++disagree;
			continue;
		}
		if (!td.hit) continue;
		++hits;
		double e[3] = { dbl(tf.endpos[0]), dbl(tf.endpos[1]), dbl(tf.endpos[2]) };
		pos.add(len3(e, td.endpos));
		double nf[3] = { dbl(tf.normal[0]), dbl(tf.normal[1]), dbl(tf.normal[2]) };
		nrm.add(len3(nf, td.normal));
	}
	printf("  fixed16 vs double: %d of %d hit, %d disagree; endpos p99 %.2g, worst %.2g units; normal worst %.2g\n",
	       hits, n, disagree, pos.pct(0.99), pos.worst(), nrm.worst());
	assert(disagree == 0);
	assert(pos.worst() < 0.02);
	assert(nrm.worst() < 1e-3);

	// The grown grid too.
	hopbsp::grown_field<double> gd;
	hopbsp::grown_field<F> gf;
	grow_for(t.d, 16, gd);
	grow_for(t.f, 16, gf);
	assert(gd.q == 2 && gf.q == 2 && gd.heights.size() == gf.heights.size());
	double worst = 0;
	for (size_t k = 0; k < gd.heights.size(); ++k) worst = std::max(worst, std::fabs(gd.heights[k] - dbl(gf.heights[k])));
	printf("  grown grid, fixed16 vs double: worst %.2g units\n", worst);
	assert(worst < 0.01);
}

// --- a box is a point over the grown grid ---------------------------------------------------

static constexpr double HZ = 36; // hull 1's half height

// The exact answer by brute force: the first t at which the box's bottom is below the
// highest ground under its footprint.
static bool reference_box(const terrain &t, double HX, const double a[3], const double b[3], double &hit_t) {
	auto clear = [&](double s) {
		const double x = a[0] + (b[0] - a[0]) * s, y = a[1] + (b[1] - a[1]) * s, z = a[2] + (b[2] - a[2]) * s;
		double m = 0;
		bool ok = hopbsp::footprint_max(t.d, x, y, HX, HX, m);
		assert(ok);
		(void)ok;
		return z - HZ - m;
	};
	const int steps = 4000;
	double lo = 0;
	for (int k = 1; k <= steps; ++k) {
		const double s = (double)k / steps;
		if (clear(s) < 0) {
			double hi = s;
			for (int i = 0; i < 50; ++i) {
				const double m = (lo + hi) / 2;
				(clear(m) < 0 ? hi : lo) = m;
			}
			hit_t = lo;
			return true;
		}
		lo = s;
	}
	return false;
}

// HX is the box's half width; the grid is grown for it, or for the footprint it rounds up to.
static void box_sweeps_over_the_grown_grid(double HX, int want_q, double want_hx) {
	terrain t;
	hopbsp::grown_field<double> grown;
	grow_for(t.d, HX, grown);
	assert(grown.q == want_q && grown.hx == want_hx && grown.hy == want_hx);
	printf("  a %g-unit box: grown for %g on %d points a cell\n", 2 * HX, 2 * grown.hx, grown.q);
	const auto &g = grown.field;
	auto ht = t.traceable();
	std::shared_ptr<hop::solid<T>> box = std::make_shared<hop::solid<T>>();
	{
		hop::aa_box<T> bb;
		bb.mins = V(-HX, -HZ, -HX);
		bb.maxs = V(HX, HZ, HX);
		box->add_shape(std::make_shared<hop::shape<T>>(bb));
	}

	// How far the grown surface sits above the exact one: what the box can float by. Out to a
	// box hanging over the edge by all but its last unit, which still stands on the grid.
	stats above;
	for (int k = 0; k < 20000; ++k) {
		double p[2] = { uniform(ORIGIN - HX + 1, -ORIGIN + HX - 1), uniform(ORIGIN - HX + 1, -ORIGIN + HX - 1) };
		double gh = 0, m = 0;
		bool ok = hopbsp::field_height(g, p[0], p[1], gh) && hopbsp::footprint_max(t.d, p[0], p[1], HX, HX, m);
		assert(ok);
		(void)ok;
		assert(gh >= m - 1e-9);
		above.add(gh - m);
	}
	printf("    grown surface above the exact one: mean %.2g, p90 %.2g, p99 %.2g, worst %.2g units; never below\n",
	       above.mean(), above.pct(0.9), above.pct(0.99), above.worst());

	int n = 3000, hits = 0, missed = 0, extra = 0, hop_disagree = 0;
	stats late, early, sunk, hop_err;
	for (int k = 0; k < n; ++k) {
		// Standing heights from the grown grid, where the game's last sweep left the box.
		double a[3], b[3], m = 0;
		somewhere(a);
		hopbsp::field_height(g, a[0], a[1], m);
		const int kind = k % 3;
		if (kind == 0) { // a walking step from standing
			a[2] = grid(m + HZ + uniform(0.05, 4));
			b[0] = grid(a[0] + uniform(-24, 24));
			b[1] = grid(a[1] + uniform(-24, 24));
			b[2] = grid(a[2] + uniform(-20, 4));
		} else if (kind == 1) { // a run into whatever is ahead
			a[2] = grid(m + HZ + uniform(0.05, 30));
			b[0] = grid(a[0] + uniform(-200, 200));
			b[1] = grid(a[1] + uniform(-200, 200));
			b[2] = grid(a[2] + uniform(-30, 10));
		} else { // a fall
			a[2] = grid(m + HZ + uniform(10, 120));
			b[0] = grid(a[0] + uniform(-40, 40));
			b[1] = grid(a[1] + uniform(-40, 40));
			b[2] = grid(a[2] - uniform(20, 200));
		}
		b[0] = std::clamp(b[0], ORIGIN + HX, -ORIGIN - HX);
		b[1] = std::clamp(b[1], ORIGIN + HX, -ORIGIN - HX);

		auto tr = hopbsp::heightfield_sweep(g, a, b, HZ, -hopbsp::DIST_EPSILON); // stop on the surface
		double ref_t = 1;
		const bool ref = reference_box(t, HX, a, b, ref_t);
		const double l = len3(a, b);

		// The box at the end, against the true ground: how far it is sunk into it.
		double e = 0;
		hopbsp::footprint_max(t.d, tr.endpos[0], tr.endpos[1], HX, HX, e);
		sunk.add(std::max(0.0, e - (tr.endpos[2] - HZ)));

		if (ref && !tr.hit) {
			++missed;
		} else if (tr.hit && !ref) {
			++extra; // stopped where the exact box would not: allowed, it is the safe side
			early.add((1 - tr.fraction) * l);
		} else if (tr.hit) {
			++hits;
			late.add((tr.fraction - ref_t) * l);
			early.add(std::max(0.0, (ref_t - tr.fraction) * l));
		}

		// hop's triangle path, which the game takes today.
		hop::collision<T> c;
		ht->trace_solid(&c, 1, box.get(), V(), hop::mat3<T>(), hop_segment(a, b), T {}, hop::default_trace_query);
		const bool hop_hit = c.time < 1.0;
		if (hop_hit != ref)
			++hop_disagree;
		else if (hop_hit)
			hop_err.add(std::fabs(c.time - ref_t) * l);
	}
	printf("    box sweeps: %d of %d hit as the exact box does; %d missed, %d stopped where it would not\n",
	       hits, n, missed, extra);
	printf("    stops early: mean %.2g, p90 %.2g, p99 %.2g, worst %.2g units; later than exact: worst %.2g\n",
	       early.mean(), early.pct(0.9), early.pct(0.99), early.worst(), late.worst());
	printf("    sunk into the true ground at the end: worst %.2g units\n", sunk.worst());
	printf("    hop's trace_solid with the box: %d disagree with the exact box; error p99 %.2g, worst %.2g units\n",
	       hop_disagree, hop_err.pct(0.99), hop_err.worst());
	// Never into the ground: the grown surface is never below the exact one.
	assert(missed == 0);
	assert(late.worst() < 1e-6);
	assert(sunk.worst() < 1e-6);
	// And the reference is the box the game sweeps today.
	assert(hop_disagree <= 2 && hop_err.worst() < 0.05);
}

// --- the edges of its behaviour -------------------------------------------------------------

static void flat_ground_cases() {
	terrain t(true);
	// A drop onto flat ground stops DIST_EPSILON above it, facing up.
	{
		double a[3] = { 0, 0, 50 }, b[3] = { 0, 0, -50 };
		auto tr = hopbsp::heightfield_sweep(t.d, a, b);
		assert(tr.hit && !tr.allsolid);
		assert(std::fabs(tr.endpos[2] - hopbsp::DIST_EPSILON) < 1e-9);
		assert(tr.normal[0] == 0 && tr.normal[1] == 0 && tr.normal[2] == 1);
		F af[3], bf[3];
		to_f(a, af);
		to_f(b, bf);
		auto tf = hopbsp::heightfield_sweep(t.f, af, bf);
		// A Q16.16 fraction of a 100-unit drop is 0.0015 units a step.
		assert(tf.hit && dbl(tf.endpos[2]) > 0 && std::fabs(dbl(tf.endpos[2]) - hopbsp::DIST_EPSILON) < 0.002);
	}
	// Resting there, a walk along it is clear, and a 2-unit ground check hits at once.
	{
		double a[3] = { 0, 0, hopbsp::DIST_EPSILON }, b[3] = { 24, -10, hopbsp::DIST_EPSILON };
		assert(!hopbsp::heightfield_sweep(t.d, a, b).hit);
		double c[3] = { 0, 0, hopbsp::DIST_EPSILON - 2 };
		auto tr = hopbsp::heightfield_sweep(t.d, a, c);
		assert(tr.hit && tr.fraction == 0);
	}
	// Started below: free to rise, and the way out is recorded.
	{
		double a[3] = { 0, 0, -10 }, b[3] = { 0, 0, 10 };
		auto tr = hopbsp::heightfield_sweep(t.d, a, b);
		assert(!tr.hit && !tr.allsolid && tr.exited);
		assert(std::fabs(tr.exit_fraction - 0.5) < 1e-12 && tr.exit_normal[2] == 1);
	}
	// Started below: level is fine, deeper is not, and either way it never came out.
	{
		double a[3] = { 0, 0, -10 }, b[3] = { 100, 40, -10 }, c[3] = { 10, 0, -20 };
		auto level = hopbsp::heightfield_sweep(t.d, a, b);
		assert(!level.hit && level.allsolid && !level.exited);
		auto tr = hopbsp::heightfield_sweep(t.d, a, c);
		assert(tr.hit && tr.fraction == 0 && tr.allsolid);
	}
	// Out of the ground, a sweep that started below it stops at the next rise, not only once
	// it is deeper than it started.
	{
		terrain w(true);
		for (int j = 0; j < D; ++j)
			for (int i = 20; i <= 22; ++i) w.hd[j * W + i] = 50; // a wall from x = 96 to 128
		double a[3] = { ORIGIN + 5 * CELL, 0, -5 }, b[3] = { ORIGIN + 25 * CELL, 0, 10 };
		auto tr = hopbsp::heightfield_sweep(w.d, a, b);
		assert(tr.exited && tr.hit && !tr.allsolid);
		assert(tr.endpos[0] > 96 && tr.endpos[0] < 128 && tr.normal[0] < 0);
	}
	// Off the grid there is no ground; coming onto it, there is.
	{
		double a[3] = { -2000, 0, -10 }, b[3] = { -1000, 0, -30 };
		assert(!hopbsp::heightfield_sweep(t.d, a, b).hit);
		double c[3] = { -1000, 0, 10 }, e[3] = { 0, 0, -10 };
		auto tr = hopbsp::heightfield_sweep(t.d, c, e);
		assert(tr.hit && tr.endpos[0] > ORIGIN && tr.endpos[2] > 0);
	}
	printf("  flat ground cases ok\n");
}

// Every footprint gets a grid: exactly where some q up to max_q fits it, else rounded up.
static void footprints_fit() {
	auto fit = [](double ru, double rv, int max_q = 4, int min_q = 1) {
		return hopbsp::fit_footprint<double>(ru, rv, max_q, min_q);
	};
	auto is = [](hopbsp::field_fit<double> f, int q, double ru, double rv) {
		return f.q == q && std::fabs(f.ru - ru) < 1e-12 && std::fabs(f.rv - rv) < 1e-12;
	};
	assert(is(fit(0.5, 0.5), 2, 0.5, 0.5));
	assert(is(fit(1, 1), 1, 1, 1));
	assert(is(fit(0, 0), 1, 0, 0));          // a point: the source grid as it is
	assert(is(fit(0.75, 0.25), 4, 0.75, 0.25));
	assert(is(fit(0.375, 0.375), 2, 0.5, 0.5));       // needs 8: rounded up on 2, the fewest points
	assert(is(fit(0.375, 0.375, 8), 8, 0.375, 0.375)); // allowed 8, it fits
	assert(is(fit(0.4 / 0.8, 0.4 / 0.8), 2, 0.5, 0.5)); // metres, rounding and all
	assert(is(fit(0.5, 0.5, 4, 4), 4, 0.5, 0.5));    // finer than it needs, when asked
	// fixed16 rounds up the same way.
	auto f = hopbsp::fit_footprint<F>(FM::lit(0.375), FM::lit(0.375));
	assert(f.q == 2 && f.ru.raw == FM::lit(0.5).raw && f.rv.raw == FM::lit(0.5).raw);
	// A divide that rounded a hair over half a cell is still half a cell, in fixed16 too.
	f = hopbsp::fit_footprint<F>(F::from_raw(32768 + 2), F::from_raw(32768 + 2));
	assert(f.q == 2 && f.ru.raw == FM::lit(0.5).raw);
	printf("  footprints fit ok\n");
}

// Heights read as steps in place give what the same heights as an array give, and a field
// that knows its top gives what one that does not gives.
static void stepped_heights_match_dense() {
	std::vector<uint8_t> steps;
	std::vector<F> dense;
	const F base = FM::lit(-100), step = FM::lit(1.5);
	for (int k = 0; k < W * D; ++k) {
		steps.push_back((uint8_t)(next() % 200));
		dense.push_back(base + step * (int)steps.back());
	}
	hopbsp::heightfield<F, hopbsp::stepped_heights<F>> s;
	hopbsp::heightfield<F> d;
	s.heights = { steps.data(), W, base, step };
	d.heights = { dense.data(), W };
	frame(s);
	frame(d);
	// Told its top, a field gives the same answers, sooner: d is not told.
	s.top = *std::max_element(dense.begin(), dense.end());
	for (int k = 0; k < 500; ++k) {
		double a[3], b[3];
		somewhere(a);
		somewhere(b);
		a[2] = uniform(100, 300); // the top is under 200 + 36: some sweeps pass over it all
		b[2] = uniform(-150, 300);
		F af[3], bf[3];
		to_f(a, af);
		to_f(b, bf);
		auto ts = hopbsp::heightfield_sweep(s, af, bf, FM::lit(36));
		auto td = hopbsp::heightfield_sweep(d, af, bf, FM::lit(36));
		assert(ts.hit == td.hit && ts.allsolid == td.allsolid && ts.fraction.raw == td.fraction.raw);
		for (int i = 0; i < 3; ++i) assert(ts.endpos[i].raw == td.endpos[i].raw && ts.normal[i].raw == td.normal[i].raw);
	}
	hopbsp::grown_field<F> gs, gd;
	grow_for(s, 16, gs);
	grow_for(d, 16, gd);
	for (size_t k = 0; k < gs.heights.size(); ++k) assert(gs.heights[k].raw == gd.heights[k].raw);
	printf("  stepped heights, and a known top, change nothing\n");
}

int main() {
	setvbuf(stdout, nullptr, _IONBF, 0);
	printf("test_heightfield_hull\n");
	flat_ground_cases();
	point_sweeps_match_hops_raycast();
	fixed16_matches_double();
	footprints_fit();
	box_sweeps_over_the_grown_grid(16, 2, 16); // hull 1 and 3's: half a cell, fits exactly
	box_sweeps_over_the_grown_grid(32, 1, 32); // hull 2's: a whole cell, on the source grid
	box_sweeps_over_the_grown_grid(12, 2, 16); // a darkling's 24: grown as 32
	stepped_heights_match_dense();
	printf("all ok\n");
	return 0;
}
