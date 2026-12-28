// A BSP's hulls as a hop::lite traceable (hop_lite_level.h), in fixed16: hop_bsp_hull.h's walk,
// as hull_sweep traces it, with lite's rules on top.
//
// A mover is its bounding box (the hulls are boxes swept through planes), so rounding is lost
// against the BSP. The hull is GoldSrc's pick by size: under 32 units wide, hull 0 expanded by the
// box as it is walked; else hull 1, 2 or 3, which the compiler expanded for its own box, traced
// from the point that puts the mover's low corner on the hull's.
//
// What it does that a plain hull trace doesn't, each found by a body that misbehaved:
// - Sunk in. Hull 0's box sweep says a box touches a surface, not how far it is in: a box that
//   starts half into a pillar reads as resting on it. box_depth measures it, and lite pushes the
//   body out.
// - Touching, or sunk a hair, and moving along. The walk stops at time 0 on such a surface and
//   says nothing of what is beyond; lite rightly lets the body move along it, and a creature
//   sliding along a wall went through the floor. So it traces again from just off the surface
//   (twice, for a floor and a wall), then, if still touching, from the centre alone. A box that
//   started inside and moves off its way out, if the move then meets nothing, gets the way out,
//   which lite pushes it out along.
//
// Integer arithmetic throughout, so every machine agrees bit for bit.
#pragma once
#include <stdint.h>

#include "hop_bsp_hull.h"
#include "hop_bsp_format.h"
#include "hop_lite_level.h"

namespace hopbsp {

template <int32_t UnitsPerMetre = 40> class bsp_lite_traceable : public hop::lite::traceable<lite_scalar> {
public:
	using F = lite_scalar;
	using U = lite_units<UnitsPerMetre>;

	// hulls: the map's four, in fixed16. mins, maxs: its bound in map units, for the simulator's cull.
	bsp_lite_traceable(const hull<F> * hulls, const F mins[3], const F maxs[3]) : hulls_(hulls) {
		bound_.mins = U::to_metres(mins);
		bound_.maxs = U::to_metres(maxs);
	}

	uintptr_t user_id = 1; // what its hits' user_id names

	// Is u (map units) in water, slime or lava?
	bool liquid_at(const F u[3]) const {
		const int c = hull_point_contents(hulls_[0], hulls_[0].root, u);
		return c <= hop_bsp::CONTENTS_WATER && c >= hop_bsp::CONTENTS_LAVA;
	}

	// Into a cleared hit; true if the move started inside and the hit is the way out.
	bool trace(hop::lite::trace_hit<F> & result, const lite_move<UnitsPerMetre> & m) {
		return trace_map(result, m.a, m.b, m.d, m.e);
	}

	void get_bound(hop::aa_box<F> & result) override { result = bound_; }
	void trace_segment(hop::lite::trace_hit<F> & result, const hop::segment<F> & seg) override {
		trace_solid(result, hop::rounded_box<F> {}, seg);
	}
	void trace_solid(hop::lite::trace_hit<F> & result, const hop::rounded_box<F> & c, const hop::segment<F> & seg) override {
		result = hop::lite::trace_hit<F> {};
		trace(result, lite_move<UnitsPerMetre>(c, seg));
	}

private:
	// A move into a surface it touches by less than this (map units) is along it.
	static constexpr F along_slop = F::from_raw(256); // 1/256 unit

	const hull<F> * hulls_;
	hop::aa_box<F> bound_;

	// The trace from a to b moved along n, past `depth` (map units) and twice DIST_EPSILON.
	static void nudge_off(F a[3], F b[3], const F n[3], F depth) {
		const F off = depth + hull_math<F>::lit(DIST_EPSILON * 2);
		for (int i = 0; i < 3; ++i) {
			a[i] = a[i] + n[i] * off;
			b[i] = b[i] + n[i] * off;
		}
	}

	// The BSP: the box e moving from a to b (its centre; d = b - a), on its hull. True if it
	// started inside.
	//
	// Flattened on ARM (HOPBSP_LITE_FLATTEN), so the hull walk is inlined here, its loop over the
	// nodes with the sweep's parameters as constants. Called out of line, the walk read them from
	// memory at every node, and on the GBA a body's tick took 9% longer and the player's 4%.
	HOPBSP_LITE_FLATTEN bool trace_map(hop::lite::trace_hit<F> & result, const F a0[3], const F b0[3], const F d[3], const F e[3]) {
		// Hull 0 is expanded by the box as it is walked; a sized hull has its box in its tree,
		// and is traced from the point that puts the mover's low corner on the hull's. extent:
		// the box the hull behaves as, for a push-out.
		const int hi = lite_hull_for_size(e[0] + e[0], e[up_axis] + e[up_axis]);
		const hull<F> & h = hulls_[hi];
		const bool has_box = hi == 0 && (e[0].raw | e[1].raw | e[2].raw) != 0;
		const F none[3] = {};
		const F * half = hi == 0 ? e : none;
		F extent[3], a[3], b[3];
		for (int i = 0; i < 3; ++i) {
			extent[i] = hi == 0 ? e[i] : F::from_int(lite_hull_half[hi][i]);
			a[i] = a0[i] + extent[i] - e[i];
			b[i] = b0[i] + extent[i] - e[i];
		}
		// A body touching a surface and moving along it, or off it, isn't blocked by it (the
		// traceable's rule), but the walk stops there, at time 0, and says nothing of what is
		// ahead: a creature sliding along a wall went through the floor beyond. So trace again
		// from just off the surface it touches (past how far the box is sunk in it, and twice
		// DIST_EPSILON): an ordinary trace from outside it, which finds what the move meets.
		// Twice, for a body on a floor and along a wall. The body stays where it is, sunk in
		// or not: a move into the surface pushes it out.
		//
		// The same for a box that starts inside the hull, a hair into a wall, and moves along
		// it or off it: its way out would hide the floor under it, and a player walking along a
		// wall on ww_2fort sank through the floor. From past the way out; and if the move meets
		// nothing from there, the way out from where it was, which lite pushes it out along.
		hull_trace<F> tr;
		bool along = false;
		bool sunk = false; // started inside, moving along or off its way out
		F sunk_at[3];
		for (int nudge = 0;; ++nudge) {
			tr = has_box ? hull_sweep_box(h, a, b, BLOCK_SOLID, half, F {})
			             : hull_sweep(h, a, b, BLOCK_SOLID);
			F n[3], depth {};
			if ((tr.allsolid || tr.exited) && nudge < 2 &&
			    hull_push_out(h, h.root, a, BLOCK_SOLID, extent, n, depth) && lite_into(d, n) >= -along_slop) {
				if (!sunk)
					for (int i = 0; i < 3; ++i)
						sunk_at[i] = a[i];
				sunk = true;
				nudge_off(a, b, n, depth + hull_math<F>::support(n, half));
				continue;
			}
			along = !tr.allsolid && !tr.exited && tr.hit && tr.fraction == F {} && lite_into(d, tr.normal) >= -along_slop;
			if (!along || nudge == 2)
				break;
			nudge_off(a, b, tr.normal, has_box ? box_depth(h, a, tr.normal, half) : F {});
		}
		if (along && has_box) {
			// Still touching after both, and moving along: a box overlapping a corner its
			// centre is clear of, which box_depth can't measure. The centre's own trace, so it
			// stops at least at a floor ahead, where box_depth sees the box sunk in and the
			// push out lifts it.
			tr = hull_sweep(h, a, b, BLOCK_SOLID);
		}
		if (tr.allsolid || tr.exited) {
			// Started inside: which way out, and how far.
			inside(result, h, a, half, extent);
			return true;
		}
		if (sunk && !tr.hit) {
			inside(result, h, sunk_at, half, extent);
			return true;
		}
		if (tr.hit) {
			result.hit = true;
			result.time = tr.fraction;
			result.normal = { tr.normal[0], tr.normal[1], tr.normal[2] };
			result.user_id = user_id;
			if (has_box && tr.fraction == F {})
				result.depth = U::to_metres(box_depth(h, a, tr.normal, half));
		}
		return false;
	}

	// How far a box touching a surface at the start of its sweep is into it. Hull 0's sweep
	// expands each plane by the box, which finds the touch but says nothing of its depth: a box
	// that starts half into a wall reads as one resting on it, and lite lets it slide along, and
	// further in. So, from the box's centre along -n, the distance to the surface, against how
	// far the box reaches along n. A box resting on a surface sits a hair clear of it: no depth.
	static F box_depth(const hull<F> & h, const F p[3], const F n[3], const F half[3]) {
		const F reach = hull_math<F>::support(n, half);
		const F len = reach + F::from_int(1);
		const F q[3] = { p[0] - n[0] * len, p[1] - n[1] * len, p[2] - n[2] * len };
		const hull_trace<F> ray = hull_sweep(h, p, q, BLOCK_SOLID);
		const F depth = reach - ray.fraction * len;
		return depth > hull_math<F>::lit(DIST_EPSILON) ? depth : F {}; // map units
	}

	// A start inside the hull: hop-godot's answer (hull_push_out), the traced point's way out,
	// plus, on hull 0, how far the box reaches past it along that way (half is zero on a sized
	// hull: its tree has the box in it).
	void inside(hop::lite::trace_hit<F> & result, const hull<F> & h, const F p[3], const F half[3], const F extent[3]) {
		result.hit = true;
		result.time = F {};
		result.user_id = user_id;
		F n[3], depth {};
		if (hull_push_out(h, h.root, p, BLOCK_SOLID, extent, n, depth)) {
			result.normal = { n[0], n[1], n[2] };
			result.depth = U::to_metres(depth + hull_math<F>::support(n, half));
		} else {
			// The box overlaps a surface its centre is clear of, or is buried with no way out
			// found: in contact, no depth to give. Up, the way a fallen thing gets out.
			result.normal = { F {}, F {}, F::from_int(1) };
		}
	}
};

} // namespace hopbsp
