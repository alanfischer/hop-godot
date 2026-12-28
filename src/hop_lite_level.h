// A level for hop::lite: what its traceables share, and lite_level, which makes one traceable of
// two (a BSP and a heightfield: hop_bsp_lite_traceable.h, hop_heightfield_lite_traceable.h).
//
// hop::lite runs in fixed16 for machines without floats (the GBA). It works in metres, z up (or y: HOPBSP_UP):
// fixed16 holds ±32768, and lite's rounded-edge solve squares a body's offset times its move,
// which in map units runs past that for a body moving 20 units a tick. A level is in map units,
// so its traceables convert at their edge: metres to map units is a multiply of the raw value,
// exact; the one way back, a depth, is a divide, to the nearest raw.
//
// A traceable here follows lite's rule: something a move starts touching and goes along or off
// doesn't block it, and a start sunk in reports the way out (normal) and how far (depth). Each
// also traces from just off a surface it touches, or is sunk a hair into, when the move goes
// along it: a hull walk stops at time 0 on it and says nothing of what is beyond, and lite drops
// that touch, which hid the floor under a player sliding along a wall.
//
// Integer arithmetic throughout, so every machine agrees bit for bit.
#pragma once
#include <stdint.h>

#include <hop/lite.h>

#include "hop_bsp_hull.h"

// Inline everything a function calls: bsp_lite_traceable::trace_map, so the hull walk runs inlined
// there, with the sweep's parameters as constants. On ARM (the GBA) only, where the walk called out
// of line cost a body's tick 9%; on a PC it is worth a percent, and a sanitizer build of it takes
// minutes. Define it first to choose.
#ifndef HOPBSP_LITE_FLATTEN
#if defined(__GNUC__) && defined(__arm__)
#define HOPBSP_LITE_FLATTEN __attribute__((flatten))
#else
#define HOPBSP_LITE_FLATTEN
#endif
#endif

namespace hopbsp {

using lite_scalar = hop::fixed16;

// Map units to metres and back. UnitsPerMetre is the map's scale: 40 for Wanderyn's and Wizard
// Wars' maps.
template <int32_t UnitsPerMetre> struct lite_units {
	using F = lite_scalar;
	using vec = hop::vec3<F>;
	// Metres to map units: exact, in range to ±32768 / UnitsPerMetre metres.
	static F to_units(F m) { return F::from_raw(m.raw * UnitsPerMetre); }
	static void to_units(const vec & m, F u[3]) {
		for (int i = 0; i < 3; ++i)
			u[i] = to_units(m[i]);
	}
	// Map units to metres, to the nearest raw.
	static F to_metres(F u) {
		const int32_t r = u.raw;
		return F::from_raw(r >= 0 ? (r + UnitsPerMetre / 2) / UnitsPerMetre : -((-r + UnitsPerMetre / 2) / UnitsPerMetre));
	}
	static vec to_metres(const F u[3]) { return { to_metres(u[0]), to_metres(u[1]), to_metres(u[2]) }; }
};

// GoldSrc's hull for a box this many units across (x) and tall: hull_for_size, in integers, so
// a machine needs no floats for it. Under 32 units wide, hull 0 expanded by the box; else 1, 2
// or 3, which the compiler expanded for its own box.
inline int lite_hull_for_size(lite_scalar sx, lite_scalar sz) {
	using F = lite_scalar;
	if (sx < F::from_int(32))
		return 0;
	if (sx <= F::from_int(36))
		return sz <= F::from_int(36) ? 3 : 1;
	return 2;
}

// HULL_SIZES's half extents, in integers: that table is doubles.
inline constexpr int lite_hull_half[4][3] = {
	{ 0, 0, 0 },
	{ 16, up_axis == 1 ? 36 : 16, up_axis == 2 ? 36 : 16 },
	{ 32, 32, 32 },
	{ 16, up_axis == 1 ? 18 : 16, up_axis == 2 ? 18 : 16 },
};

// A move in map units: the mover's box e (half extents, to 1/256 unit) moving from a to b,
// its centre; d = b - a. The box is rounded because, read from metres, a box is a hair off its
// units (a player's 36 is 35.9998): hull 1 would then start that hair off GoldSrc's, and a
// 32-unit box read as 31.9995 took hull 0.
template <int32_t UnitsPerMetre> struct lite_move {
	using F = lite_scalar;
	F e[3], a[3], b[3], d[3];
	int hull; // GoldSrc's, by e's size

	lite_move(const hop::rounded_box<F> & c, const hop::segment<F> & seg) {
		using U = lite_units<UnitsPerMetre>;
		U::to_units(hop::vec3<F>(c.half.x + c.radius, c.half.y + c.radius, c.half.z + c.radius), e);
		for (F & x : e)
			x = F::from_raw((x.raw + 128) & ~255);
		U::to_units(seg.origin, a);
		U::to_units(seg.direction, d);
		for (int i = 0; i < 3; ++i)
			b[i] = a[i] + d[i];
		hull = lite_hull_for_size(e[0] + e[0], e[up_axis] + e[up_axis]);
	}
};

// How hard d goes into n.
inline lite_scalar lite_into(const lite_scalar d[3], const lite_scalar n[3]) { return d[0] * n[0] + d[1] * n[1] + d[2] * n[2]; }

// Two traceables as one, for a simulator (which takes one): First, then Second (null for none), the
// earlier hit. Each is a traceable here with
//
//   // Into a cleared hit; true if the move started inside and the hit is the way out.
//   bool trace(hop::lite::trace_hit<lite_scalar> &, const lite_move<UnitsPerMetre> &)
//   bool liquid_at(const lite_scalar u[3]) const     // u in map units
//
// - First sunk in (a hit at time 0 with depth) and the move going into it: that, and Second isn't
//   traced.
// - First sunk in and the move going along or off it: lite only pushes the body out of that and
//   lets the whole move go on, so Second is traced, and its hit, if it has one, is the hit. A
//   player a hair into a wall, falling along it, went through the ground: First's push out hid
//   it, and nothing stopped the fall.
// - Second started inside: that; it is the way out of Second.
// - Else the earlier; at a tie (a body in the crease of a rock and the ground), the one the move
//   goes into harder. lite takes that one's part of the velocity off and sweeps again, and meets
//   the other: in a few passes, along the crease. Always First's, Second's part was never taken
//   off, and the body hung there gathering gravity.
template <typename First, typename Second, int32_t UnitsPerMetre = 40> class lite_level : public hop::lite::traceable<lite_scalar> {
public:
	using F = lite_scalar;

	// mins, maxs: the level's bound in map units, for the simulator's cull.
	lite_level(First * first, Second * second, const F mins[3], const F maxs[3]) : first_(first), second_(second) {
		bound_.mins = lite_units<UnitsPerMetre>::to_metres(mins);
		bound_.maxs = lite_units<UnitsPerMetre>::to_metres(maxs);
	}

	int traces = 0; // traces asked of the level

	// Is u (map units) in liquid, in either?
	bool liquid_at(const F u[3]) const { return (second_ && second_->liquid_at(u)) || first_->liquid_at(u); }

	void get_bound(hop::aa_box<F> & result) override { result = bound_; }
	void trace_segment(hop::lite::trace_hit<F> & result, const hop::segment<F> & seg) override {
		trace_solid(result, hop::rounded_box<F> {}, seg);
	}
	void trace_solid(hop::lite::trace_hit<F> & result, const hop::rounded_box<F> & c, const hop::segment<F> & seg) override {
		++traces;
		const lite_move<UnitsPerMetre> m(c, seg);
		// First's straight into the simulator's hit: a copy a trace is a few percent of one on the GBA.
		result = hop::lite::trace_hit<F> {};
		first_->trace(result, m);
		const F rn[3] = { result.normal.x, result.normal.y, result.normal.z };
		const bool sunk = result.hit && result.time == F {} && result.depth > F {};
		const bool push_only = sunk && lite_into(m.d, rn) >= F {}; // lite pushes out, and moves on
		if (second_ && (!sunk || push_only)) {
			hop::lite::trace_hit<F> s;
			const bool inside = second_->trace(s, m);
			const F sn[3] = { s.normal.x, s.normal.y, s.normal.z };
			if (push_only ? inside || s.hit
			              : inside || (s.hit && (!result.hit || s.time < result.time ||
			                                     (s.time == result.time && lite_into(m.d, sn) < lite_into(m.d, rn)))))
				result = s;
		}
	}

private:
	First * first_;
	Second * second_;
	hop::aa_box<F> bound_;
};

} // namespace hopbsp
