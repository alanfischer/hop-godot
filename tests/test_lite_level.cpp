// The level as hop::lite sees it, in fixed16: hop_bsp_lite_traceable.h, hop_heightfield_lite_traceable.h
// and lite_level (hop_lite_level.h), in a hop::lite simulator.

#include <cassert>
#include <cmath>
#include <cstdio>
#include <memory>
#include <vector>

#include <hop/hop.h>
#include "hop_bsp_traceable.h"

using T = double;
using V = hop::vec3<T>;
using namespace hop_bsp;

#include "bsp_fixtures.h"

#include "hop_bsp_lite_traceable.h"
#include "hop_heightfield_lite_traceable.h"
#include "hop_lite_level.h"

using F = hop::fixed16;
using FM = hopbsp::hull_math<F>;
using LV = hop::vec3<F>;
using U = hopbsp::lite_units<40>;
using simulator_t = hop::lite::simulator<F, 4, 1, true>;

static double dbl(F x) { return x.raw / 65536.0; }
static double units(F metres) { return dbl(U::to_units(metres)); }

// A map's four hulls in fixed16, over its own planes.
struct fixed_map {
	std::shared_ptr<hopbsp::map_data> keep;
	std::vector<hopbsp::fixed_plane> planes;
	hopbsp::hull<F> hulls[4];

	explicit fixed_map(const std::vector<uint8_t> &blob) {
		keep = std::make_shared<hopbsp::map_data>();
		bool ok = keep->load(blob.data(), blob.size());
		assert(ok);
		(void)ok;
		const auto &v = keep->view;
		for (int i = 0; i < v.plane_count; ++i) planes.push_back(hopbsp::to_fixed(v.planes[i]));
		for (int i = 0; i < 4; ++i) {
			const hopbsp::hull<double> d = hopbsp::hull_from_view(v, 0, i);
			hopbsp::hull<F> &f = hulls[i];
			f.planes = planes.data();
			f.nodes = reinterpret_cast<const hopbsp::aligned_node *>(d.nodes);
			f.leafs = reinterpret_cast<const hopbsp::aligned_leaf *>(d.leafs);
			f.clipnodes = reinterpret_cast<const hopbsp::aligned_clipnode *>(d.clipnodes);
			f.node_count = d.node_count, f.leaf_count = d.leaf_count, f.root = d.root;
		}
	}
};

static void units3(double x, double y, double z, F out[3]) { out[0] = FM::lit(x), out[1] = FM::lit(y), out[2] = FM::lit(z); }
static LV metres(double x, double y, double z) {
	F u[3];
	units3(x, y, z, u);
	return U::to_metres(u);
}

// A player's box, hull 1's 32 x 32 x 72 units, and a crate's, 32 x 32 x 32 (hull 3, its feet at the box's).
static hop::rounded_box<F> player_box() { return hop::rounded_box<F>::box(metres(16, 16, 36)); }
static hop::rounded_box<F> crate_box() { return hop::rounded_box<F>::box(metres(16, 16, 16)); }

static hop::segment<F> move(double x, double y, double z, double dx, double dy, double dz) {
	hop::segment<F> s;
	s.set_start_dir(metres(x, y, z), metres(dx, dy, dz));
	return s;
}

// A crate dropped on the floor comes to rest on it, and a player's box beside it meets the floor.
static void test_bsp_floor() {
	fixed_map m(make_wall_on_floor_map());
	F mins[3], maxs[3];
	units3(-4096, -4096, -4096, mins);
	units3(4096, 4096, 4096, maxs);
	hopbsp::bsp_lite_traceable<40> level(m.hulls, mins, maxs);
	simulator_t w;
	w.set_traceable(&level);
	w.set_restitution(simulator_t::traceable_hit, F {}); // a crate, not a ball
	const uint8_t crate = w.add_body(crate_box(), metres(200, 0, 60), F::from_int(20));
	for (int t = 0; t < 60; ++t) w.update(F::from_raw(3277)); // three seconds at 20 Hz
	const double z = units(w.get_position(crate).z);
	std::printf("  crate rests at z %.3f units (its half height 16)\n", z);
	assert(z > 15.9 && z < 16.2);

	hop::lite::trace_hit<F> hit;
	assert(w.trace_solid(hit, player_box(), move(100, 0, 36.1, 0, 0, -2)) == simulator_t::traceable_hit);
	assert(hit.normal.z > F::from_raw(65000) && hit.user_id == 1);
	std::printf("ok   bsp: a crate rests on the floor, and a player's box meets it\n");
}

// A player's box a hair into the wall, standing on the floor, traced down: the floor, not a miss.
// The level used to report only the wall's way out, which lite drops as a move along it, and the
// player sank through the floor (Wanderyn's walk on ww_2fort).
static void test_bsp_sunk_along_a_wall() {
	fixed_map m(make_wall_on_floor_map());
	F mins[3], maxs[3];
	units3(-4096, -4096, -4096, mins);
	units3(4096, 4096, 4096, maxs);
	hopbsp::bsp_lite_traceable<40> level(m.hulls, mins, maxs);
	simulator_t w;
	w.set_traceable(&level);
	// The wall is x <= -8 above z = 72: hull 1 puts its face at x = 8, and the floor's top at z = 36.
	hop::lite::trace_hit<F> hit;
	const uint8_t what = w.trace_solid(hit, player_box(), move(7.99, 0, 36.04, 0, 0, -2));
	std::printf("  down, sunk 0.01 into the wall: hit %d normal %.3f %.3f %.3f\n", what == simulator_t::traceable_hit,
	            dbl(hit.normal.x), dbl(hit.normal.y), dbl(hit.normal.z));
	assert(what == simulator_t::traceable_hit && hit.normal.z > F::from_raw(65000));
	// Along the wall, nothing ahead: not blocked by it.
	assert(w.trace_solid(hit, player_box(), move(7.99, 0, 40, 0, 50, 0)) == simulator_t::none);
	std::printf("ok   bsp: sunk a hair into a wall, a move along it still finds the floor\n");
}

// A slope rising along x, 0.25 units a unit, on 32-unit cells, its grids grown for each hull.
struct slope {
	std::vector<F> data;
	hopbsp::heightfield<F> field;
	hopbsp::grown_field<F> half16, half32;
	slope() {
		const int n = 17;
		data.resize(n * n);
		for (int j = 0; j < n; ++j)
			for (int i = 0; i < n; ++i) data[j * n + i] = FM::lit(i * 32 * 0.25);
		field.heights.data = data.data();
		field.heights.width = n;
		field.width = field.depth = n;
		field.origin[0] = field.origin[1] = FM::lit(-256);
		field.cell[0] = field.cell[1] = FM::lit(32);
		hopbsp::grow(field, hopbsp::fit_footprint<F>(FM::lit(0.5), FM::lit(0.5)), half16);
		hopbsp::grow(field, hopbsp::fit_footprint<F>(FM::lit(1), FM::lit(1)), half32);
	}
	static double height(double x) { return (x + 256) * 0.25; }
};
struct slope_grids {
	const slope *s;
	hopbsp::heightfield<F> grid(int hull) const {
		return hull == 0 ? s->field : hull == 2 ? s->half32.field : s->half16.field;
	}
};
using slope_traceable = hopbsp::heightfield_lite_traceable<hopbsp::dense_heights<F>, slope_grids, 40>;

// A crate dropped on the slope slides down it, never below the ground under it, and a box stood on it
// meets it.
static void test_heightfield() {
	slope s;
	F mins[3], maxs[3];
	units3(-300, -300, -100, mins);
	units3(300, 300, 300, maxs);
	slope_traceable level(slope_grids { &s }, FM::lit(10), mins, maxs);
	simulator_t w;
	w.set_traceable(&level);
	w.set_restitution(simulator_t::traceable_hit, F {});
	const uint8_t crate = w.add_body(crate_box(), metres(0, 0, 120), F::from_int(20));
	double worst = 1e9;
	for (int t = 0; t < 60; ++t) {
		w.update(F::from_raw(3277));
		const LV p = w.get_position(crate);
		// The highest ground under its footprint is under its uphill edge.
		// lite has no friction: it slides down and off the low edge, so count it while it is over.
		if (units(p.x) > -240) worst = std::min(worst, units(p.z) - 16 - slope::height(units(p.x) + 16));
	}
	assert(units(w.get_position(crate).x) < -240); // it slid
	std::printf("  crate on the slope: its lowest clearance %.3f units\n", worst);
	assert(worst > -0.1);

	hop::lite::trace_hit<F> hit;
	assert(w.trace_solid(hit, player_box(), move(-100, 0, slope::height(-100 + 16) + 36.2, 0, 0, -2)) ==
	       simulator_t::traceable_hit);
	assert(hit.user_id == 2 && hit.normal.z > F::from_raw(60000));
	F wet[3], dry[3];
	units3(-200, 0, 5, wet);
	units3(-200, 0, 15, dry);
	assert(level.liquid_at(wet) && !level.liquid_at(dry));
	std::printf("ok   heightfield: a crate slides down the slope on it, a box meets it, and below the water is water\n");
}

// The floor map and the slope as one level: each meets what is over it, and the earlier wins.
static void test_level_of_both() {
	fixed_map m(make_floor_map()); // a slab, its top at z = 0, x and y within ±512
	slope s;
	F mins[3], maxs[3];
	units3(-600, -600, -100, mins);
	units3(600, 600, 300, maxs);
	hopbsp::bsp_lite_traceable<40> bsp(m.hulls, mins, maxs);
	slope_traceable ground(slope_grids { &s }, FM::lit(-1000), mins, maxs);
	hopbsp::lite_level<hopbsp::bsp_lite_traceable<40>, slope_traceable, 40> level(&bsp, &ground, mins, maxs);
	simulator_t w;
	w.set_traceable(&level);
	hop::lite::trace_hit<F> hit;
	// Over the slope's high side the slope comes first; past its low edge (x < -256), the floor.
	assert(w.trace_solid(hit, player_box(), move(200, 0, 300, 0, 0, -400)) == simulator_t::traceable_hit);
	assert(hit.user_id == 2);
	assert(w.trace_solid(hit, player_box(), move(-400, 0, 100, 0, 0, -200)) == simulator_t::traceable_hit);
	assert(hit.user_id == 1);
	std::printf("ok   level: the slope where it is above the floor, the floor where it isn't\n");
}

// A player's box a hair into a wall of the BSP, falling along it onto the heightfield's ground:
// the ground, not a miss. The level used to trace only the wall then, whose way out lite only
// pushes the box out along, and the fall went on through the ground (Wanderyn's walk, jumping
// against the island's outpost wall).
static void test_level_sunk_along_a_wall() {
	fixed_map m(make_wall_on_floor_map()); // hull 1 puts the wall's face at x = 8
	slope s;
	F mins[3], maxs[3];
	units3(-600, -600, -100, mins);
	units3(600, 600, 300, maxs);
	hopbsp::bsp_lite_traceable<40> bsp(m.hulls, mins, maxs);
	slope_traceable ground(slope_grids { &s }, FM::lit(-1000), mins, maxs);
	hopbsp::lite_level<hopbsp::bsp_lite_traceable<40>, slope_traceable, 40> level(&bsp, &ground, mins, maxs);
	simulator_t w;
	w.set_traceable(&level);
	// 0.016 units in, as the island's player was: the BSP gives the wall's way out, +x, and that
	// depth. The slope is 70 units high under the box's uphill edge (x = 24): the box stands at 106.
	hop::lite::trace_hit<F> hit;
	const uint8_t what = w.trace_solid(hit, player_box(), move(7.984, 0, 130, 0, 0, -40));
	std::printf("  down along the wall, sunk 0.016 into it: hit %d (user %lu) at time %.3f normal %.3f %.3f %.3f depth %.5f\n",
	            what == simulator_t::traceable_hit, (unsigned long)hit.user_id, dbl(hit.time), dbl(hit.normal.x), dbl(hit.normal.y), dbl(hit.normal.z),
	            units(hit.depth));
	assert(what == simulator_t::traceable_hit && hit.user_id == 2 && hit.normal.z > F::from_raw(60000));
	std::printf("ok   level: sunk a hair into a wall, a fall along it meets the ground\n");
}

int main() {
	setvbuf(stdout, nullptr, _IONBF, 0);
	test_bsp_floor();
	test_bsp_sunk_along_a_wall();
	test_heightfield();
	test_level_of_both();
	test_level_sunk_along_a_wall();
	std::printf("all passed\n");
	return 0;
}
