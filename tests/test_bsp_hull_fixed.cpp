// The hull trace in fixed16 (hop_bsp_hull.h), checked against the same trace in double.
//
// The double trace is the reference: it is what the game runs and what test_bsp_traceable
// pins down. fixed16 is what a target with no FPU runs (the GBA port), on the same trees
// with the same code, so the question here is only how much precision it costs. Inputs sit
// on the Q16.16 grid, so both scalars see the same segment and every difference is the
// trace's own.
//
// Every entry point is exercised in fixed16, which is also what makes this file the one
// that instantiates them: a template nothing calls is never compiled.

#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <memory>
#include <vector>

#include <hop/hop.h>
#include "hop_bsp_traceable.h"

using T = double;
using V = hop::vec3<T>;
using namespace hop_bsp;

#include "bsp_fixtures.h"

using F = hop::fixed16;
using FM = hopbsp::hull_math<F>;

static F fx(double x) { return F::from_raw(hopbsp::round_raw(x, 16)); }
static double dbl(F x) { return x.raw / 65536.0; }
static double grid(double x) { return dbl(fx(x)); }

static uint32_t rng = 2024;
static uint32_t next() { rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5; return rng; }
static double uniform(double lo, double hi) { return grid(lo + (hi - lo) * (next() / 4294967296.0)); }

// A map with every kind of plane the walk treats differently: an axial floor, and a pillar
// standing on it whose sides are tilted off-axis and therefore take the dot-product path.
// Hull 0 as nodes and leafs; hull 1 as clipnodes, expanded the way the compiler would.
static std::vector<uint8_t> make_pillar_map() {
	const double fmins[3] = { -512, -512, -64 }, fmaxs[3] = { 512, 512, 0 };
	const double pmins[3] = { -40, -24, 0 }, pmaxs[3] = { 40, 24, 200 };
	BlobBuilder b;
	BSPModel m {};
	for (int i = 0; i < 3; ++i) { m.mins[i] = (float)fmins[i]; m.maxs[i] = (float)fmaxs[i]; }
	m.maxs[2] = (float)pmaxs[2];
	const int f0 = add_box_brush(b, fmins, fmaxs, /*as_nodes=*/true);
	m.headnode[0] = add_box_brush(b, pmins, pmaxs, /*as_nodes=*/true, CONTENTS_SOLID, f0, /*oblique=*/true);
	for (int h = 1; h < 4; ++h) {
		double efmins[3], efmaxs[3], epmins[3], epmaxs[3];
		for (int i = 0; i < 3; ++i) {
			efmins[i] = fmins[i] - hopbsp::HULL_SIZES[h].maxs[i];
			efmaxs[i] = fmaxs[i] - hopbsp::HULL_SIZES[h].mins[i];
			epmins[i] = pmins[i] - hopbsp::HULL_SIZES[h].maxs[i];
			epmaxs[i] = pmaxs[i] - hopbsp::HULL_SIZES[h].mins[i];
		}
		const int ef = add_box_brush(b, efmins, efmaxs, /*as_nodes=*/false);
		m.headnode[h] = add_box_brush(b, epmins, epmaxs, /*as_nodes=*/false, CONTENTS_SOLID, ef, /*oblique=*/true);
	}
	b.models.push_back(m);
	return b.build();
}

// The same hull over the map's planes in both scalars.
struct both {
	std::shared_ptr<hopbsp::map_data> keep;
	std::vector<hopbsp::fixed_plane> planes;
	hopbsp::hull<double> d[4];
	hopbsp::hull<F> f[4];
};

static void load(both &m, const std::vector<uint8_t> &blob) {
	m.keep = std::make_shared<hopbsp::map_data>();
	bool ok = m.keep->load(blob.data(), blob.size());
	assert(ok);
	(void)ok;
	const auto &v = m.keep->view;
	for (int i = 0; i < v.plane_count; ++i) m.planes.push_back(hopbsp::to_fixed(v.planes[i]));
	for (int i = 0; i < 4; ++i) {
		hopbsp::hull<double> &d = m.d[i];
		d.planes = v.planes;
		d.leafs = v.leafs;
		d.leaf_count = v.leaf_count;
		d.root = v.models[0].headnode[i];
		if (i == 0) d.nodes = v.nodes, d.node_count = v.node_count;
		else d.clipnodes = v.clipnodes, d.node_count = v.clipnode_count;
		// The same trees, read through the aligned records: the blob's lumps are whole words.
		assert(reinterpret_cast<uintptr_t>(d.planes) % 4 == 0);
		hopbsp::hull<F> &f = m.f[i];
		f.planes = m.planes.data();
		f.nodes = reinterpret_cast<const hopbsp::aligned_node *>(d.nodes);
		f.leafs = reinterpret_cast<const hopbsp::aligned_leaf *>(d.leafs);
		f.clipnodes = reinterpret_cast<const hopbsp::aligned_clipnode *>(d.clipnodes);
		assert(reinterpret_cast<uintptr_t>(f.nodes) % 4 == 0 && reinterpret_cast<uintptr_t>(f.leafs) % 4 == 0 &&
		       reinterpret_cast<uintptr_t>(f.clipnodes) % 4 == 0);
		f.node_count = d.node_count, f.leaf_count = d.leaf_count, f.root = d.root;
	}
}

static void to_f(const double in[3], F out[3]) { for (int i = 0; i < 3; ++i) out[i] = fx(in[i]); }

// How far apart two answers are, as the worst of position, normal and fraction-over-length.
struct tally {
	int compared = 0, flips = 0;
	double worst_pos = 0, worst_normal = 0;
	void trace(const hopbsp::hull_trace<double> &d, const hopbsp::hull_trace<F> &f, double len) {
		++compared;
		if (d.hit != f.hit || d.allsolid != f.allsolid || d.exited != f.exited) { ++flips; return; }
		for (int i = 0; i < 3; ++i) {
			worst_pos = std::max(worst_pos, std::fabs(d.endpos[i] - dbl(f.endpos[i])));
			worst_normal = std::max(worst_normal, std::fabs(d.normal[i] - dbl(f.normal[i])));
			worst_normal = std::max(worst_normal, std::fabs(d.exit_normal[i] - dbl(f.exit_normal[i])));
		}
		worst_pos = std::max(worst_pos, std::fabs(d.fraction - dbl(f.fraction)) * len);
		if (d.exited) worst_pos = std::max(worst_pos, std::fabs(d.exit_fraction - dbl(f.exit_fraction)) * len);
	}
};

static void test_constants_round_to_nearest() {
	assert(FM::lit(hopbsp::DIST_EPSILON).raw == 2048);
	assert(FM::lit(hopbsp::STUCK_SLOP).raw == 1024);
	assert(FM::lit(0.1).raw == 6554);
	assert(FM::lit(-0.1).raw == -6554);
	assert(FM::lit(-1.0).raw == -65536);
	BSPPlane p {};
	p.normal[0] = 0.6f, p.normal[1] = -0.8f, p.dist = -123.25f, p.type = 3;
	const hopbsp::fixed_plane q = hopbsp::to_fixed(p);
	assert(std::fabs(q.normal[0] / 1073741824.0 - 0.6) < 1e-7);
	assert(std::fabs(q.normal[1] / 1073741824.0 + 0.8) < 1e-7);
	assert(q.dist.raw == -123 * 65536 - 16384 && q.type == 3);
	// A Q2.30 normal component read as Q16.16 rounds to nearest.
	assert(FM::n(q.normal[0]).raw == 39322 && FM::n(q.normal[1]).raw == -52429);
	printf("  constants and planes round to nearest ok\n");
}

static void test_length_is_exact_past_the_q16_square() {
	// 3-4-5 at a scale whose square overflows Q16.16 many times over.
	const F v[3] = { F::from_int(3000), F::from_int(-4000), F::from_int(0) };
	assert(FM::length(v).raw == F::from_int(5000).raw);
	for (int k = 0; k < 2000; ++k) {
		double d[3];
		for (double &c : d) c = uniform(-4096, 4096);
		F f[3];
		to_f(d, f);
		const double want = std::sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]);
		// floor(sqrt) of the exact square: never above, and within one step below.
		const double got = dbl(FM::length(f));
		assert(got <= want + 1e-9 && got > want - 1.0 / 65536 - 1e-9);
	}
	printf("  length is exact past the Q16.16 square ok\n");
}

// The walk and everything built on it, over random segments, boxes and turns.
static void test_fixed_traces_match_double() {
	both m;
	load(m, make_pillar_map());
	tally sweeps, boxes, turned, stuck, off;
	int contents_flips = 0, push_flips = 0, leaf_flips = 0, inside_flips = 0, confirmed_more = 0;
	double worst_depth = 0, worst_inside = 0, worst_support = 0;
	const int N = 20000;
	for (int k = 0; k < N; ++k) {
		const int hi = (next() % 3 == 0) ? 1 : 0;
		const hopbsp::hull<double> &hd = m.d[hi];
		const hopbsp::hull<F> &hf = m.f[hi];
		double a[3], b[3], half[3], prefer[3], dir[3] = { 0, 0, 0 };
		for (int i = 0; i < 3; ++i) {
			a[i] = uniform(i == 2 ? -80 : -200, i == 2 ? 260 : 200);
			b[i] = (next() & 1) ? grid(a[i] + uniform(-48, 48)) : uniform(i == 2 ? -80 : -200, i == 2 ? 260 : 200);
			half[i] = uniform(1, 18);
			prefer[i] = uniform(-3, 3);
		}
		dir[next() % 3] = (next() & 1) ? 1.0 : -1.0;
		F af[3], bf[3], halff[3], preferf[3], dirf[3];
		to_f(a, af), to_f(b, bf), to_f(half, halff), to_f(prefer, preferf), to_f(dir, dirf);
		const double len = std::sqrt((b[0] - a[0]) * (b[0] - a[0]) + (b[1] - a[1]) * (b[1] - a[1]) +
		                             (b[2] - a[2]) * (b[2] - a[2]));

		// A turn about z, on the grid in both, so the two bases are the same rotation.
		hopbsp::mover_basis<double> bd;
		hopbsp::mover_basis<F> bfx;
		const double yaw = uniform(0, 6.2831853);
		const double c = grid(std::cos(yaw)), s = grid(std::sin(yaw));
		const double ax[3][3] = { { c, -s, 0 }, { s, c, 0 }, { 0, 0, 1 } };
		for (int i = 0; i < 3; ++i)
			for (int j = 0; j < 3; ++j) bd.axis[i][j] = ax[i][j], bfx.axis[i][j] = fx(ax[i][j]);
		bd.oriented = bfx.oriented = true;
		for (int i = 0; i < 3; ++i) bd.hext[i] = half[i], bfx.hext[i] = halff[i];
		hopbsp::set_axial(bd);
		hopbsp::set_axial(bfx);
		for (int i = 0; i < 3; ++i) worst_support = std::max(worst_support, std::fabs(bd.axial[i] - dbl(bfx.axial[i])));

		contents_flips += hopbsp::hull_point_contents(hd, hd.root, a) != hopbsp::hull_point_contents(hf, hf.root, af);
		sweeps.trace(hopbsp::hull_sweep(hd, a, b), hopbsp::hull_sweep(hf, af, bf), len);
		if (hi == 0) {
			boxes.trace(hopbsp::hull_sweep_box(hd, a, b, hopbsp::BLOCK_SOLID, half, 0.0),
			            hopbsp::hull_sweep_box(hf, af, bf, hopbsp::BLOCK_SOLID, halff, F {}), len);
			turned.trace(hopbsp::hull_sweep_box(hd, a, b, hopbsp::BLOCK_SOLID, half, 0.0, bd),
			             hopbsp::hull_sweep_box(hf, af, bf, hopbsp::BLOCK_SOLID, halff, F {}, bfx), len);
		}
		stuck.trace(hopbsp::hull_sweep_stuck_band(hd, a, b, hopbsp::BLOCK_SOLID),
		            hopbsp::hull_sweep_stuck_band(hf, af, bf, hopbsp::BLOCK_SOLID), len);
		off.trace(hopbsp::hull_sweep_off_surface(hd, a, b, hopbsp::BLOCK_SOLID),
		          hopbsp::hull_sweep_off_surface(hf, af, bf, hopbsp::BLOCK_SOLID), len);

		bool vd = false, vf = false;
		const double id = hopbsp::hull_inside_distance(hd, hd.root, a, dir, 40.0, hopbsp::BLOCK_SOLID, &vd);
		const F idf = hopbsp::hull_inside_distance(hf, hf.root, af, dirf, F::from_int(40), hopbsp::BLOCK_SOLID, &vf);
		// Whether the far end is open air is sampled ON the exit plane in double, and a point
		// on a plane descends to its front: an exit through a face with solid in front of it
		// is never confirmed there. fixed16 samples just past the plane (hull_math::past), so
		// it confirms those too -- more often than double, never less.
		if ((id < 0) != (idf < 0) || (vd && !vf)) ++inside_flips;
		else {
			confirmed_more += vf && !vd;
			if (id >= 0) worst_inside = std::max(worst_inside, std::fabs(id - dbl(idf)));
		}

		double nd[3] = { 0, 0, 0 }, dd = 0;
		F nf[3] = {}, df {};
		bool sd = false, sf = false;
		const bool pd = hopbsp::hull_push_out(hd, hd.root, a, hopbsp::BLOCK_SOLID, half, nd, dd, &sd, prefer);
		const bool pf = hopbsp::hull_push_out(hf, hf.root, af, hopbsp::BLOCK_SOLID, halff, nf, df, &sf, preferf);
		if (pd != pf || sd != sf) ++push_flips;
		else if (pd) {
			for (int i = 0; i < 3; ++i)
				if (std::fabs(nd[i] - dbl(nf[i])) > 1e-3) { ++push_flips; break; }
			worst_depth = std::max(worst_depth, std::fabs(dd - dbl(df)));
		}

		double ld[3], ldd = 0;
		F lf[3], lfd {};
		const bool qd = hopbsp::hull_nearest_leaf_plane(hd, hd.root, a, hopbsp::BLOCK_SOLID, ld, ldd);
		const bool qf = hopbsp::hull_nearest_leaf_plane(hf, hf.root, af, hopbsp::BLOCK_SOLID, lf, lfd);
		leaf_flips += qd != qf;

		// The remaining helpers, for the instantiation as much as the answer.
		F sp[3], wh[3];
		hopbsp::box_support_point(halff, halff, bfx, sp);
		hopbsp::box_world_half(halff, bfx, wh);
		(void)hopbsp::stopped_against_sky(hf, hopbsp::hull_sweep(hf, af, bf), hopbsp::BLOCK_SOLID);
		(void)hopbsp::against_the_sweep(dirf, F::from_int(1), preferf);
	}

	tally *all[] = { &sweeps, &boxes, &turned, &stuck, &off };
	const char *names[] = { "point", "box", "turned box", "stuck band", "off surface" };
	for (int i = 0; i < 5; ++i)
		printf("    %-12s %5d traces, %d flips, worst position %.4f, worst normal %.5f\n", names[i],
		       all[i]->compared, all[i]->flips, all[i]->worst_pos, all[i]->worst_normal);
	printf("    contents flips %d, push-out flips %d (worst depth %.4f), inside-distance flips %d"
	       " (worst %.4f, %d more confirmed), leaf-plane flips %d, worst turned support %.5f\n",
	       contents_flips, push_flips, worst_depth, inside_flips, worst_inside, confirmed_more,
	       leaf_flips, worst_support);

	// Within a few Q16.16 steps of the double answer everywhere. A position is a Q16.16
	// fraction of the segment, so its error grows with the segment's length: 1/65536 of a
	// 600-unit trace is already 0.009.
	//
	// A different outcome needs an input within a hair of deciding differently, which a
	// random grid point almost never is: the one this seed finds (a turned box starting in
	// the floor) flips in double too, moved by a step or two of the grid. So allow one in
	// several thousand, and if this starts failing on counts, look at the rounding first.
	for (tally *t : all) {
		assert(t->flips * 5000 <= t->compared);
		assert(t->worst_pos < 0.03);
		assert(t->worst_normal < 1e-4);
	}
	assert(contents_flips == 0 && push_flips == 0 && inside_flips == 0 && leaf_flips == 0);
	assert(worst_depth < 0.01 && worst_inside < 0.01 && worst_support < 0.01);
	printf("  fixed16 traces match double ok\n");
}

int main() {
	printf("test_bsp_hull_fixed\n");
	test_constants_round_to_nearest();
	test_length_is_exact_past_the_q16_square();
	test_fixed_traces_match_double();
	printf("all bsp hull fixed16 tests passed\n");
	return 0;
}
