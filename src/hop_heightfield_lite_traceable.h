// A heightfield as a hop::lite traceable (hop_lite_level.h), in fixed16: hop_heightfield_hull.h's
// sweep, with lite's rules on top.
//
// A box is swept as its centre over its hull's grid: the field grown by the hull's footprint
// (grow), so it stands on the highest ground under it and never sinks into a slope. The hull is
// GoldSrc's pick by the box's size, as the BSP's is (bsp_lite_traceable), and Grids gives each
// hull's grid, grown ahead of time:
//
//   heightfield<lite_scalar, Heights> grid(int hull) const    // hull 0's: the field itself
//
// The sweep backs off DIST_EPSILON from the surface, as a hull trace does. A box whose feet start
// within 1/64 unit of the ground, or under it, and that moves along it or off it, is swept from
// feet raised to 1/64 unit above it: the sweep stops at its last clear sample, and the height's
// rounding alone makes flat ground rise by a hair, so the touch would come before any wall ahead,
// and lite would drop it, and the wall with it. One that starts under the ground and moves into
// it reports the way out (inside).
//
// Below the water's level is water.
//
// Integer arithmetic throughout, so every machine agrees bit for bit.
#pragma once
#include <stdint.h>

#include "hop_heightfield_hull.h"
#include "hop_lite_level.h"

namespace hopbsp {

template <typename Heights, typename Grids, int32_t UnitsPerMetre = 40>
class heightfield_lite_traceable : public hop::lite::traceable<lite_scalar> {
public:
	using F = lite_scalar;
	using U = lite_units<UnitsPerMetre>;
	using field_t = heightfield<F, Heights>;

	// grids: each hull's grid. water: below it is water (map units). mins, maxs: its bound in map
	// units, for the simulator's cull.
	heightfield_lite_traceable(const Grids & grids, F water, const F mins[3], const F maxs[3])
	    : grids_(grids), water_(water) {
		bound_.mins = U::to_metres(mins);
		bound_.maxs = U::to_metres(maxs);
	}

	uintptr_t user_id = 2; // what its hits' user_id names

	bool liquid_at(const F u[3]) const { return u[up_axis] < water_; }

	// Into a cleared hit; true if the move started inside and the hit is the way out.
	bool trace(hop::lite::trace_hit<F> & result, const lite_move<UnitsPerMetre> & m) {
		return trace_ground(result, grids_.grid(m.hull), m.a, m.b, m.d, m.e[up_axis].raw);
	}

	void get_bound(hop::aa_box<F> & result) override { result = bound_; }
	void trace_segment(hop::lite::trace_hit<F> & result, const hop::segment<F> & seg) override {
		trace_solid(result, hop::rounded_box<F> {}, seg);
	}
	void trace_solid(hop::lite::trace_hit<F> & result, const hop::rounded_box<F> & c, const hop::segment<F> & seg) override {
		result = hop::lite::trace_hit<F> {};
		trace(result, lite_move<UnitsPerMetre>(c, seg));
	}

	// Q16 map units: the surface's height under (x, y), y being across_axis's, and its slope (rise
	// per unit, Q16) along x and y. Off the grid, the nearest edge cell's plane.
	static int32_t height(const field_t & f, int32_t x, int32_t y, int32_t * dx = nullptr, int32_t * dy = nullptr) {
		const F u = f.cells(0, F::from_raw(x)), v = f.cells(1, F::from_raw(y));
		const field_plane<F> p = field_plane_at(f, u, v);
		if (dx) {
			*dx = (p.a / f.cell[0]).raw;
			*dy = (p.b / f.cell[1]).raw;
		}
		return p.at(u, v).raw;
	}
	// The surface's normal at (x, y), Q16 map units: up, unit length.
	static void normal(const field_t & f, int32_t x, int32_t y, F n[3]) {
		field_normal(f, field_plane_at(f, f.cells(0, F::from_raw(x)), f.cells(1, F::from_raw(y))), n);
	}

private:
	// A move into a surface it touches by less than this (map units) is along it.
	static constexpr F along_slop = F::from_raw(256); // 1/256 unit
	// Feet closer to the ground than this (Q16 units) touch it.
	static constexpr int32_t ground_skin = 1024; // 1/64 unit

	Grids grids_;
	F water_;
	hop::aa_box<F> bound_;

	// The ground: the centre over its hull's grid, `below` (Q16 units) under it. Its sweep stops
	// DIST_EPSILON clear of the surface; one that starts under it stops where it would sink
	// further. True if it started under it, moving further in.
	bool trace_ground(hop::lite::trace_hit<F> & result, const field_t & f, const F a[3], const F b[3],
	                  const F d[3], int32_t below) {
		int32_t dx, dy;
		const int32_t clear = a[up_axis].raw - below - height(f, a[0].raw, a[across_axis].raw, &dx, &dy);
		if (clear < ground_skin) {
			// Touching it, or in it, and moving along it or off it: not blocked by it (the
			// traceable's rule), and lite drops such a hit. But reported, the touch would hide
			// whatever the move does meet: a player standing on the fort's ground walked through
			// its walls. (The sweep stops at its last clear sample, and the height's rounding alone
			// makes flat ground rise by a hair.) So sweep from the feet raised to a skin above it,
			// which finds the ground only where it truly rises ahead.
			//
			// Along or off, against the normal unnormalised, (-dx, -dy, 1): at least unit length,
			// so a move it calls along is along the normal too, and no root or divide is needed.
			// On a steep slope one just into the normal can read as into this: lite keeps that hit.
			F m[3];
			m[0] = F::from_raw(-dx);
			m[across_axis] = F::from_raw(-dy);
			m[up_axis] = F::from_int(1);
			if (lite_into(d, m) >= -along_slop) {
				sweep_ground(result, f, a, b, d, below - (ground_skin - clear));
				return false;
			}
		}
		if (clear < 0) {
			F n[3];
			normal(f, a[0].raw, a[across_axis].raw, n);
			result.hit = true;
			result.time = F {};
			result.normal = { n[0], n[1], n[2] };
			result.depth = U::to_metres(F::from_raw(-clear) * n[up_axis]); // the rise, along the normal
			result.user_id = user_id;
			return true;
		}
		sweep_ground(result, f, a, b, d, below);
		return false;
	}

	// The ground's sweep, from feet `below` (Q16 units) under a: into result, if it comes first.
	void sweep_ground(hop::lite::trace_hit<F> & result, const field_t & f, const F a[3], const F b[3],
	                  const F d[3], int32_t below) {
		const hull_trace<F> g = heightfield_sweep(f, a, b, F::from_raw(below));
		// Both at once: the one the move goes into harder (lite_level's rule).
		const F mn[3] = { result.normal.x, result.normal.y, result.normal.z };
		if (g.hit && (!result.hit || g.fraction < result.time ||
		              (g.fraction == result.time && lite_into(d, g.normal) < lite_into(d, mn)))) {
			result.hit = true;
			result.time = g.fraction;
			result.normal = { g.normal[0], g.normal[1], g.normal[2] };
			result.depth = F {};
			result.user_id = user_id;
		}
	}

};

} // namespace hopbsp
