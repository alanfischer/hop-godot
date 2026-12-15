// HopHeightfieldTraceable: a Godot heightmap traced as a hull, against hop's triangles.
//
// In float and Godot's frame (Y up, metres), as the server builds it: a 0.8 x 1.8 x 0.8
// player with its origin at its feet, on 0.4 m cells, which is Wanderyn's terrain and a
// GoldSrc player on 16-unit cells.
#include <cassert>
#include <cmath>
#include <cstdio>
#include <memory>
#include <random>
#include <vector>

#include "hop_heightfield_traceable.h"

using T = float;
using V = hop::vec3<T>;

static const int W = 33;
static const T CELL = 0.4f;
static const double HULL_UNIT = 0.025; // metres; the back-off is 1/32 of one

static V vec(double x, double y, double z) { return V((T)x, (T)y, (T)z); }

static std::shared_ptr<hop::solid<T>> player() {
	hop::aa_box<T> b;
	b.mins = vec(-0.4, 0, -0.4);
	b.maxs = vec(0.4, 1.8, 0.4);
	auto s = std::make_shared<hop::solid<T>>();
	s->add_shape(std::make_shared<hop::shape<T>>(b));
	return s;
}

struct ground {
	std::vector<float> heights;
	hopbsp::HopHeightfieldTraceable<T> hull;
	hop::heightfield_traceable<T> tris;

	explicit ground(double (*h)(int, int)) : heights(W * W) {
		for (int j = 0; j < W; ++j)
			for (int i = 0; i < W; ++i) heights[j * W + i] = (float)h(i, j);
		hull.build(W, W, heights.data(), vec(CELL, 1, CELL));
		tris.build(W, W, heights.data(), vec(CELL, 1, CELL), V());
	}
};

static double flat(int, int) { return 0.5; }
static double hills(int i, int j) {
	return 0.5 + 0.6 * std::sin(i * 0.37) * std::cos(j * 0.29) + 0.25 * std::sin((i + 2 * j) * 0.9);
}

static int sweep(hop::traceable<T> &t, hop::solid<T> *s, V from, V move, T margin = 0, hop::collision<T> *out = nullptr,
                 int max_out = 1, hop::mat3<T> orientation = hop::mat3<T>()) {
	hop::collision<T> local[4];
	if (out == nullptr) out = local;
	hop::segment<T> seg;
	seg.set_start_dir(from, move);
	return t.trace_solid(out, max_out, s, V(), orientation, seg, margin, hop::default_trace_query);
}

static void flat_ground() {
	ground g(flat);
	auto p = player();
	const double back_off = HULL_UNIT / 32;

	// Dropped: stops on the ground, the back-off above it.
	hop::collision<T> c;
	assert(sweep(g.hull, p.get(), vec(1, 3, -2), vec(0, -5, 0), 0, &c) == 1);
	printf("flat drop: time %.5f y %.5f normal (%.3f %.3f %.3f)\n", c.time, c.point.y, c.normal.x, c.normal.y, c.normal.z);
	assert(std::fabs(c.point.y - (0.5 + back_off)) < 1e-4);
	assert(std::fabs(c.normal.y - 1) < 1e-6);
	assert(std::fabs(c.impact.y - (0.5 + back_off)) < 1e-4); // under the feet, the back-off up

	// Resting there and walking: nothing in the way.
	assert(sweep(g.hull, p.get(), c.point, vec(0.3, 0, 0.2)) == 0);

	// Feet 0.2 m in the ground: an overlap, that deep, up.
	assert(sweep(g.hull, p.get(), vec(0, 0.3, 0), vec(0.1, 0, 0), 0, &c) == 1);
	printf("buried: time %.3f depth %.4f\n", c.time, c.depth);
	assert(c.time == 0 && std::fabs(c.depth - 0.2) < 1e-4 && c.normal.y > 0.99f);

	// Buried past its own reach (half its height): out by the reach, no further.
	assert(sweep(g.hull, p.get(), vec(0, -1.0, 0), V(), 0, &c) == 1);
	assert(std::fabs(c.depth - 0.9) < 1e-4);

	// A probe 1 cm up with a 4 cm margin: 3 cm inside the margin.
	assert(sweep(g.hull, p.get(), vec(0, 0.51, 0), V(), 0.04f, &c) == 1);
	printf("probe: depth %.4f\n", c.depth);
	assert(c.time == 0 && std::fabs(c.depth - 0.03) < 1e-4);
	assert(sweep(g.hull, p.get(), vec(0, 0.6, 0), V(), 0.04f, &c) == 0); // 10 cm up: clear

	// Walking within the margin: no hit ahead, but with room for it the ground is reported.
	hop::collision<T> several[4];
	assert(sweep(g.hull, p.get(), vec(0, 0.51, 0), vec(0.3, 0, 0), 0.04f, several, 1) == 0);
	assert(sweep(g.hull, p.get(), vec(0, 0.51, 0), vec(0.3, 0, 0), 0.04f, several, 4) == 1);
	assert(several[0].time == 0 && std::fabs(several[0].depth - 0.03) < 1e-4);
	// Falling into it within the margin: the hit at time 0, and no second copy of the ground.
	assert(sweep(g.hull, p.get(), vec(0, 0.51, 0), vec(0, -0.3, 0), 0.04f, several, 4) == 1);
	assert(several[0].time == 0 && std::fabs(several[0].depth - 0.03) < 1e-4);

	// Off the grid, nothing; hanging half over the edge, it stands on what is under it.
	const double edge = (W - 1) * 0.5 * CELL;
	assert(sweep(g.hull, p.get(), vec(edge + 1, 3, 0), vec(0, -5, 0)) == 0);
	assert(sweep(g.hull, p.get(), vec(edge + 0.3, 3, 0), vec(0, -5, 0), 0, &c) == 1);
	assert(std::fabs(c.point.y - (0.5 + back_off)) < 1e-4);
	assert(g.hull.grown_count() == 1);
}

// The highest ground under a player standing at `at`, by rays down a 33 x 33 lattice over its
// footprint: never above the true highest, and within a hair of it.
static double ground_under(hop::traceable<T> &t, V at) {
	double top = -1e9;
	for (int a = 0; a <= 32; ++a)
		for (int b = 0; b <= 32; ++b) {
			hop::collision<T> r;
			hop::segment<T> seg;
			seg.set_start_dir(vec(at.x - 0.4 + 0.8 * a / 32, 60, at.z - 0.4 + 0.8 * b / 32), vec(0, -120, 0));
			t.trace_segment(r, V(), hop::mat3<T>(), seg, hop::default_trace_query);
			if (r.time < 1 && r.point.y > top) top = r.point.y;
		}
	return top;
}

// Dropped anywhere on hills, the box comes to rest on the highest ground under it, or a little
// above where two slopes meet under it: never below. The triangles' sweep is no reference for
// that: it stops up to a few millimetres short.
static void hills_match_triangles() {
	ground g(hills);
	auto p = player();
	std::mt19937 rng(7);
	std::uniform_real_distribution<double> at(-5.5, 5.5);
	int n = 0;
	double worst_sunk = 0, worst_float = 0, mean_float = 0, worst_tris = 0;
	for (int k = 0; k < 500; ++k) {
		const V from = vec(at(rng), 4, at(rng));
		hop::collision<T> a, b;
		const int ha = sweep(g.hull, p.get(), from, vec(0.2, -6, 0.1), 0, &a);
		const int hb = sweep(g.tris, p.get(), from, vec(0.2, -6, 0.1), 0, &b);
		assert(ha == 1 && hb == 1);
		const double d = a.point.y - ground_under(g.tris, a.point);
		if (-d > worst_sunk) worst_sunk = -d;
		if (d > worst_float) worst_float = d;
		const double dt = b.point.y - ground_under(g.tris, b.point);
		if (dt > worst_tris) worst_tris = dt;
		mean_float += d;
		++n;
	}
	mean_float /= n;
	printf("hills, %d drops: feet below the ground worst %.5f, above it mean %.4f worst %.4f (triangles worst %.4f) m\n",
	       n, worst_sunk, mean_float, worst_float, worst_tris);
	assert(worst_sunk < 1e-5);
	assert(mean_float < 0.05 && worst_float < 0.25); // steep hills, one grid point a cell
	assert(g.hull.grown_count() == 1);

	// Walking downhill and uphill from rest: from where it stands, a step either way is
	// never refused at its start because the box is in the ground.
	int refused = 0;
	for (int k = 0; k < 200; ++k) {
		const V from = vec(at(rng), 4, at(rng));
		hop::collision<T> c;
		sweep(g.hull, p.get(), from, vec(0, -6, 0), 0, &c);
		const V rest = c.point;
		hop::collision<T> step;
		if (sweep(g.hull, p.get(), rest, vec(0.1, 0.05, 0), 0, &step) == 1 && step.time == 0 && step.depth > 0)
			++refused;
	}
	printf("hills, steps from rest refused as buried: %d of 200\n", refused);
	assert(refused == 0);
}

// What the hull leaves to the triangles comes back from them unchanged.
static void falls_back_to_triangles() {
	ground g(hills);
	auto p = player();
	p->set_mass(1);
	p->set_inertia(vec(1, 1, 1)); // turns: rotates_dynamically
	assert(p->rotates_dynamically());
	std::mt19937 rng(11);
	std::uniform_real_distribution<double> at(-5.0, 5.0);
	hop::mat3<T> turned;
	turned.set_at(0, 0, 0); turned.set_at(0, 2, 1); turned.set_at(2, 2, 0); turned.set_at(2, 0, -1);
	for (int k = 0; k < 50; ++k) {
		const V from = vec(at(rng), 3, at(rng));
		hop::collision<T> a, b;
		assert(sweep(g.hull, p.get(), from, vec(0.2, -5, 0), 0, &a) ==
		       sweep(g.tris, p.get(), from, vec(0.2, -5, 0), 0, &b));
		assert(a.time == b.time && a.point.y == b.point.y);

		// A turned grid, with a box that does not turn.
		auto q = player();
		assert(sweep(g.hull, q.get(), from, vec(0.2, -5, 0), 0, &a, 1, turned) ==
		       sweep(g.tris, q.get(), from, vec(0.2, -5, 0), 0, &b, 1, turned));
		assert(a.time == b.time);

		// Rays.
		hop::segment<T> seg;
		seg.set_start_dir(from, vec(0.5, -6, 0.3));
		a.reset();
		b.reset();
		g.hull.trace_segment(a, V(), hop::mat3<T>(), seg, hop::default_trace_query);
		g.tris.trace_segment(b, V(), hop::mat3<T>(), seg, hop::default_trace_query);
		assert(a.time == b.time && a.point.y == b.point.y && a.user_id == b.user_id);
	}
	assert(g.hull.grown_count() == 0); // every trace here was the triangles'
	printf("fallbacks: turning boxes, a turned grid and rays match the triangles exactly\n");
}

int main() {
	setvbuf(stdout, nullptr, _IONBF, 0);
	flat_ground();
	hills_match_triangles();
	falls_back_to_triangles();
	printf("ok\n");
	return 0;
}
