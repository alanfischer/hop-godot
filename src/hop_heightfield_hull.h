#pragma once

#include <hop/fixed16.h>
#include <hop/scalar_traits.h>
#include <cmath>
#include <cstdint>
#include <type_traits>
#include <vector>

#include "hop_bsp_hull.h"

// A heightfield traced the way a GoldSrc hull is: a point against the surface, and a box as
// a point against the surface grown by the box. hop_bsp_hull.h is the same idea for BSPs.
//
// hop's heightfield_traceable sweeps a real shape (a capsule, a box) against each cell's
// two triangles, by conservative advancement: right for any shape, and about 250K cycles a
// sweep on the GBA. A GoldSrc mover is a box that never turns, and a heightfield has no
// overhangs, so the box overlaps the ground exactly when its bottom is below the highest
// ground under its footprint. Grow the grid by that footprint once (grow below), and the
// box's sweep is its bottom centre's sweep against the grown grid: a cell walk, as a hull
// trace is a tree walk.
//
// The grown grid is finer than the source when the footprint needs it (fit_footprint:
// half-cell points for a 32-unit box on 32-unit cells), so that between its points the grown
// surface can sit above the exact one but never below it: a box can stop a little early,
// where two slopes meet in a valley, but never sinks into the ground. Every footprint gets a
// grid, as every box gets a hull: one no fine enough grid fits is grown a little wider.
// test_heightfield_hull measures both.
//
// The frame is GoldSrc's: x and y across the grid, z up; or with HOPBSP_UP 1 (hop_bsp_hull.h),
// Godot's, where the grid's y is z. A cell's spacing may be negative: the grid then runs the other
// way along that axis. Point (i, j) is at
// origin + (i * cell[0], j * cell[1]) and its height is heights.at(i, j). Each cell is
// split along its diagonal (i, j)-(i+1, j+1), as hop's heightfield_traceable and Godot's
// HeightMapShape3D split it, so a point sweep meets the same triangles they do.
//
// Every function is templated on the scalar S, double or hop::fixed16, as the hull trace
// is, and the heights on a source with at(i, j): dense_heights reads an array of S, and
// stepped_heights reads 8- or 16-bit steps in place (a GBA's ROM). In fixed16 each divide
// is one whose quotient is known to be in range: a crossing's is a fraction of the sweep.

namespace hopbsp {

// What heightfields need from a scalar beyond hull_math: hop's scalar_traits (from_int,
// half), and rounding to whole cells, down or up. scalar_traits' to_int truncates a double,
// and the walk floors negative cell coordinates.
template <typename S> struct field_math;

template <> struct field_math<double> : hop::scalar_traits<double> {
	static int floor(double x) { return static_cast<int>(std::floor(x)); }
	static int ceil(double x) { return static_cast<int>(std::ceil(x)); }
};

template <> struct field_math<hop::fixed16> : hop::scalar_traits<hop::fixed16> {
	static int floor(hop::fixed16 x) { return x.raw >> 16; }
	static int ceil(hop::fixed16 x) { return -floor(-x); }
};

// Heights as an array of S, row-major: depth rows of width.
template <typename S> struct dense_heights {
	const S *data = nullptr;
	int width = 0;
	S at(int i, int j) const { return data[j * width + i]; }
};

// Heights as integer steps: base + step * steps[j * width + i]. Read in place, so a grid in
// ROM costs no RAM.
template <typename S, typename Q = uint8_t> struct stepped_heights {
	const Q *steps = nullptr;
	int width = 0;
	S base {};
	S step {};
	S at(int i, int j) const { return base + step * static_cast<int>(steps[j * width + i]); }
};

template <typename S, typename Heights = dense_heights<S>> struct heightfield {
	Heights heights;
	int width = 0;  // points along x
	int depth = 0;  // points along y
	S origin[2] {}; // where point (0, 0) is
	S cell[2] {};   // the spacing along x and along y
	// No height is above this. A sweep that stays clear above it returns at once, with no
	// cell walked; unknown, it is the largest S. grow sets it.
	S top = hull_math<S>::huge();

	bool valid() const { return width >= 2 && depth >= 2; }
	// x or y (axis 0 or 1) in cells from point (0, 0).
	S cells(int axis, same_t<S> x) const { return (x - origin[axis]) / cell[axis]; }
};

// One triangle of the surface, as a plane over cell coordinates (x and y in cells, from
// point (0, 0)): height = h0 + (u - i) * a + (v - j) * b, in the cell (i, j).
template <typename S> struct field_plane {
	int i = 0, j = 0;
	S h0 {}, a {}, b {};

	S at(same_t<S> u, same_t<S> v) const {
		return h0 + (u - field_math<S>::from_int(i)) * a + (v - field_math<S>::from_int(j)) * b;
	}
};

// The triangle under (u, v), in cell coordinates. Off the grid it is the nearest edge cell's,
// extended: callers that care keep to the grid.
template <typename S, typename H>
inline field_plane<S> field_plane_at(const heightfield<S, H> &f, same_t<S> u, same_t<S> v) {
	using FM = field_math<S>;
	field_plane<S> p;
	int i = FM::floor(u), j = FM::floor(v);
	i = i < 0 ? 0 : (i > f.width - 2 ? f.width - 2 : i);
	j = j < 0 ? 0 : (j > f.depth - 2 ? f.depth - 2 : j);
	p.i = i;
	p.j = j;
	const S h00 = f.heights.at(i, j), h11 = f.heights.at(i + 1, j + 1);
	p.h0 = h00;
	if (u - FM::from_int(i) >= v - FM::from_int(j)) {
		// (i, j) (i+1, j+1) (i+1, j): hop's triangle 1, below the diagonal.
		const S h10 = f.heights.at(i + 1, j);
		p.a = h10 - h00;
		p.b = h11 - h10;
	} else {
		// (i, j) (i, j+1) (i+1, j+1): hop's triangle 0.
		const S h01 = f.heights.at(i, j + 1);
		p.a = h11 - h01;
		p.b = h01 - h00;
	}
	return p;
}

// The surface's height at (x, y). False off the grid.
template <typename S, typename H>
inline bool field_height(const heightfield<S, H> &f, same_t<S> x, same_t<S> y, S &h) {
	if (!f.valid()) return false;
	const S u = f.cells(0, x), v = f.cells(1, y);
	const S zero {};
	if (u < zero || v < zero || u > field_math<S>::from_int(f.width - 1) || v > field_math<S>::from_int(f.depth - 1))
		return false;
	h = field_plane_at(f, u, v).at(u, v);
	return true;
}

// A plane's upward unit normal in the field's frame, and the length it was divided by:
// sqrt(1 + slope_x^2 + slope_y^2), which is how much farther a vertical gap is than the
// perpendicular one.
template <typename S, typename H>
inline S field_normal(const heightfield<S, H> &f, const field_plane<S> &p, S n[3]) {
	S g[3];
	g[0] = -(p.a / f.cell[0]);
	g[across_axis] = -(p.b / f.cell[1]);
	g[up_axis] = hull_math<S>::lit(1.0);
	const S len = hull_math<S>::length(g);
	for (int k = 0; k < 3; ++k) n[k] = g[k] / len;
	return len;
}

namespace field_detail {

// Where a + t d reaches k, for a k between a and a + d: a fraction of the sweep, so in range
// in fixed16.
template <typename S> inline S crossing(S a, S d, S k) {
	const S t = (k - a) / d;
	const S zero {}, one = hull_math<S>::lit(1.0);
	return t < zero ? zero : (t > one ? one : t);
}

// The part [lo, hi] of [0, 1] in which a + t d stays within [0, top]. False if none.
template <typename S> inline bool clip(S a, S d, S top, S &lo, S &hi) {
	const S zero {};
	const S b = a + d;
	if (a < zero) {
		if (b < zero) return false;
		const S t = crossing(a, d, zero);
		if (t > lo) lo = t;
	} else if (a > top) {
		if (b > top) return false;
		const S t = crossing(a, d, top);
		if (t > lo) lo = t;
	}
	if (b < zero) {
		const S t = crossing(a, d, zero);
		if (t < hi) hi = t;
	} else if (b > top) {
		const S t = crossing(a, d, top);
		if (t < hi) hi = t;
	}
	return lo <= hi;
}

// The integer lines k of one family (x = k, y = k, or the diagonals x - y = k, all in cells)
// that a + t d crosses for t in (lo, hi], in the order the sweep meets them.
template <typename S> struct lines {
	S a {}, d {};
	int k = 0, last = 0, step = 0;
	bool live = false;
	S next {};

	void start(S a_, S d_, S lo, S hi) {
		using FM = field_math<S>;
		a = a_;
		d = d_;
		const S zero {};
		live = false;
		if (d == zero) return;
		const S p = a + d * lo, q = a + d * hi;
		if (d > zero) {
			k = FM::floor(p) + 1;   // the first line above p
			last = FM::floor(q);    // the last at or below q
			step = 1;
			live = k <= last;
		} else {
			k = FM::ceil(p) - 1;    // the first line below p
			last = FM::ceil(q);     // the last at or above q
			step = -1;
			live = k >= last;
		}
		if (live) next = crossing(a, d, FM::from_int(k));
	}
	void advance() {
		if (k == last) {
			live = false;
			return;
		}
		k += step;
		next = crossing(a, d, field_math<S>::from_int(k));
	}
};

} // namespace field_detail

// A point swept from `start` to `end` against the surface, as a hull trace: where it first
// goes below it. `below` is how far under the point the mover's bottom is: 0 for a point,
// a box's half height when sweeping its centre against its grown grid.
//
// The result is backed off the surface by DIST_EPSILON + `grow`, measured square to the
// surface, as hull_sweep backs off a plane, so the next sweep starts clear of it.
//
// Below the surface is solid. A sweep that starts below it is free to rise, and stops only if
// it would sink deeper than it started; once out, it stops at the surface as any sweep does.
// `exited` records where it came out, and `allsolid` says it never did, as far as it went.
// Off the grid there is no surface.
template <typename S, typename H>
inline hull_trace<S> heightfield_sweep(const heightfield<S, H> &f, const same_t<S> start[3],
                                       const same_t<S> end[3], same_t<S> below = S {}, same_t<S> grow = S {}) {
	using FM = field_math<S>;
	hull_trace<S> tr;
	tr.allsolid = false;
	for (int k = 0; k < 3; ++k) tr.endpos[k] = end[k];
	if (!f.valid()) return tr;

	const S zero {};
	// Wholly above the highest ground, with a hair for rounding: nothing to meet. The hair
	// comes off this side, as top may be the largest S.
	const S low = start[up_axis] < end[up_axis] ? start[up_axis] : end[up_axis];
	if (low - below - hull_math<S>::lit(1.0 / 64) > f.top) return tr;

	// In cells from point (0, 0). A move straight up or down crosses no cells: no divide.
	const S u0 = f.cells(0, start[0]), v0 = f.cells(1, start[across_axis]);
	const S du = end[0] == start[0] ? zero : (end[0] - start[0]) / f.cell[0];
	const S dv = end[across_axis] == start[across_axis] ? zero : (end[across_axis] - start[across_axis]) / f.cell[1];
	const S dz = end[up_axis] - start[up_axis];

	S lo = zero, hi = hull_math<S>::lit(1.0);
	if (!field_detail::clip(u0, du, FM::from_int(f.width - 1), lo, hi)) return tr;
	if (!field_detail::clip(v0, dv, FM::from_int(f.depth - 1), lo, hi)) return tr;

	// The clearance at t, over one triangle's plane: the bottom's height above it.
	auto clearance = [&](const field_plane<S> &p, S t) {
		return start[up_axis] + dz * t - below - p.at(u0 + du * t, v0 + dv * t);
	};

	// The surface is linear between the lines the sweep crosses, so the clearance is too:
	// walk the pieces in order, each over the triangle under its middle.
	field_detail::lines<S> fam[3];
	fam[0].start(u0, du, lo, hi);
	fam[1].start(v0, dv, lo, hi);
	fam[2].start(u0 - v0, du - dv, lo, hi);

	// Where the sweep may go: not below the surface, or while it is still below where it
	// started, not deeper than that.
	S floor = zero;
	bool first = true;
	S a = lo;
	while (true) {
		S b = hi;
		for (const auto &l : fam)
			if (l.live && l.next < b) b = l.next;
		if (b < a) b = a;

		const S mid = (a + b) * FM::half();
		const field_plane<S> p = field_plane_at(f, u0 + du * mid, v0 + dv * mid);
		const S ca = clearance(p, a), cb = clearance(p, b);
		if (first) {
			first = false;
			if (lo == zero && ca < zero) floor = ca;
		}

		if (cb < floor) {
			// Stop where the clearance is the back-off (or, sunk, where it started), within
			// this piece.
			S n[3];
			const S len = field_normal(f, p, n);
			const S target = floor < zero ? floor : (hull_math<S>::lit(DIST_EPSILON) + grow) * len;
			S t = a;
			if (ca > target) t = a + (b - a) * ((ca - target) / (ca - cb));
			tr.fraction = t;
			for (int k = 0; k < 3; ++k) {
				tr.endpos[k] = start[k] + (end[k] - start[k]) * t;
				tr.normal[k] = n[k];
			}
			tr.hit = true;
			tr.allsolid = floor < zero;
			return tr;
		}
		if (floor < zero && ca < zero && cb >= zero) {
			tr.exited = true;
			tr.exit_fraction = a + (b - a) * ((zero - ca) / (cb - ca));
			field_normal(f, p, tr.exit_normal);
			floor = zero; // out: from here the surface stops it
		}

		if (b >= hi) {
			tr.allsolid = floor < zero && hi == hull_math<S>::lit(1.0);
			return tr;
		}
		for (auto &l : fam)
			while (l.live && l.next <= b) l.advance();
		a = b;
	}
}

// The highest the surface reaches over the rectangle [u0, u1] x [v0, v1], in cells and on
// the grid. Exact: the surface is linear on each triangle, so its maximum over a rectangle is
// at a grid point inside it, or where its edge crosses a grid line or a diagonal, or at a
// corner.
template <typename S, typename H>
inline S rect_max(const heightfield<S, H> &f, S u0, S u1, S v0, S v1) {
	using FM = field_math<S>;
	S out = field_plane_at(f, u0, v0).at(u0, v0); // a corner: one of the candidates below
	auto take = [&](S h) {
		if (h > out) out = h;
	};
	auto at = [&](S pu, S pv) { take(field_plane_at(f, pu, pv).at(pu, pv)); };

	// The grid points inside.
	for (int j = FM::ceil(v0); j <= FM::floor(v1); ++j)
		for (int i = FM::ceil(u0); i <= FM::floor(u1); ++i) take(f.heights.at(i, j));
	// The other corners.
	at(u1, v0);
	at(u0, v1);
	at(u1, v1);
	// Along the edges at v0 and v1: where they cross the lines x = k and the diagonals.
	const S vs[2] = { v0, v1 }, us[2] = { u0, u1 };
	for (const S ev : vs) {
		for (int k = FM::ceil(u0); k <= FM::floor(u1); ++k) at(FM::from_int(k), ev);
		for (int c = FM::ceil(u0 - ev); c <= FM::floor(u1 - ev); ++c) at(FM::from_int(c) + ev, ev);
	}
	// Along the edges at u0 and u1: the lines y = k and the diagonals.
	for (const S eu : us) {
		for (int k = FM::ceil(v0); k <= FM::floor(v1); ++k) at(eu, FM::from_int(k));
		for (int c = FM::ceil(eu - v1); c <= FM::floor(eu - v0); ++c) at(eu, eu - FM::from_int(c));
	}
	return out;
}

// The highest the surface reaches over the footprint of half extents (ru, rv) about (u, v),
// all in cells: rect_max of the part on the grid. False if none of it is.
template <typename S, typename H>
inline bool footprint_max_cells(const heightfield<S, H> &f, S u, S v, S ru, S rv, S &out) {
	using FM = field_math<S>;
	const S zero {};
	const S U = FM::from_int(f.width - 1), V = FM::from_int(f.depth - 1);
	const S u0 = u - ru, u1 = u + ru, v0 = v - rv, v1 = v + rv;
	if (u1 < zero || v1 < zero || u0 > U || v0 > V) return false;
	out = rect_max(f, u0 < zero ? zero : u0, u1 > U ? U : u1, v0 < zero ? zero : v0, v1 > V ? V : v1);
	return true;
}

// The highest the surface reaches under a box of half extents (hx, hy) centred over (x, y):
// the lowest the box's bottom can be there. False if the footprint misses the grid.
template <typename S, typename H>
inline bool footprint_max(const heightfield<S, H> &f, same_t<S> x, same_t<S> y, same_t<S> hx, same_t<S> hy, S &out) {
	return f.valid() && footprint_max_cells(f, f.cells(0, x), f.cells(1, y), hx / f.cell[0], hy / f.cell[1], out);
}

// The grid a footprint of half extents (ru, rv), in cells, is grown on: q points a cell, and
// the footprint it is grown for, (ru, rv) rounded up to whole steps of 1/q.
//
// Why whole steps. The grown surface is the highest of a set of pieces: the ground under each
// of the footprint's corners, along each of its edges, and each grid point while it is under
// the footprint. Each piece is linear between the lines x = k +- ru, y = k +- rv and the
// diagonals x - y = k +- ru +- rv, in cells. With the footprint a whole number of steps, those
// all lie on the grown grid's lines and diagonals, so on each of its triangles the surface is
// a maximum of linear pieces: convex. Linear between its exact corners, the grown grid then
// never sits below it. A box swept over it can stop a little early (where two slopes meet in
// a valley) but never sinks into the ground. Grown at the original points only, a 32-unit box
// on 32-unit cells sank 24 units into a sharp ridge in test_heightfield_hull.
//
// Every footprint gets a grid, as the BSP trace gives every box a hull and never sends one to
// the triangle path for its size. Unlike hull 0, which the BSP walk expands exactly for any
// small box, a grid only fits footprints of whole steps, so one that no q up to max_q fits is
// grown a little wider, on the q that widens it least (the fewest points on a tie): a 24-unit
// box on 32-unit cells is grown as 32. Rounding up, not to the nearest, keeps the never-sinks
// promise; the box floats over the ground by its extra reach at most. A larger max_q fits more
// footprints exactly, for q^2 times the memory, and min_q asks for a finer grid than the
// footprint needs, which floats a box less over valleys.
//
// The fit is the grid's key: grow builds the grid for a fit, so a caller keeps one grid a fit
// and finds a box's by fitting its footprint.
template <typename S> struct field_fit {
	int q = 1;
	S ru {}, rv {}; // the footprint grown for, in cells: at least the one asked for
};

template <typename S>
inline field_fit<S> fit_footprint(same_t<S> ru, same_t<S> rv, int max_q = 4, int min_q = 1) {
	using FM = field_math<S>;
	// Up to whole steps of 1/q, after a ten-thousandth of a cell of slack: a footprint of
	// 0.4 m on 0.8 m cells is half a cell, even if the divide that gave it rounded over.
	const S slack = hull_math<S>::lit(1e-4);
	auto up = [&](S r, int q) { return FM::from_int(FM::ceil(r * q - slack)) / q; };
	if (min_q < 1) min_q = 1;
	if (max_q < min_q) max_q = min_q;
	field_fit<S> best;
	for (int q = min_q; q <= max_q; ++q) {
		const S u = up(ru, q), v = up(rv, q);
		if (q == min_q || (u - ru) + (v - rv) < (best.ru - ru) + (best.rv - rv)) {
			best.q = q;
			best.ru = u;
			best.rv = v;
		}
	}
	return best;
}

// A grid grown by a box's footprint: its own heights and the field over them.
template <typename S> struct grown_field {
	std::vector<S> heights;
	heightfield<S> field; // over heights: q points a source cell
	int q = 0;
	S hx {}, hy {}; // the footprint it was grown for: at least the one asked for

	grown_field() = default;
	grown_field(const grown_field &) = delete;
	grown_field &operator=(const grown_field &) = delete;
	grown_field(grown_field &&) = default; // a moved vector keeps its buffer, so field stays good
	grown_field &operator=(grown_field &&) = default;
};

// The grid grown for a footprint (fit_footprint): at each point of a grid q times as fine,
// the highest ground under the footprint centred there. Sweeping a box's centre over it, with
// `below` the box's half height, sweeps the box against the ground. One grown grid serves
// every box with that footprint, whatever its height.
//
// It reaches past the source grid by the footprint, so a box hanging over the edge still
// stands on the part under it.
template <typename S, typename H>
inline void grow(const heightfield<S, H> &f, const field_fit<S> &fit, grown_field<S> &out) {
	using FM = field_math<S>;
	out.heights.clear();
	out.field = heightfield<S> {};
	if (!f.valid()) return;
	const int q = fit.q;
	const S ru = fit.ru, rv = fit.rv;
	// The margin in grown points: the footprint, a whole number of them.
	const int mu = FM::ceil(ru * q), mv = FM::ceil(rv * q);
	const int gw = (f.width - 1) * q + 1 + 2 * mu, gd = (f.depth - 1) * q + 1 + 2 * mv;
	out.q = q;
	out.hx = ru * f.cell[0];
	out.hy = rv * f.cell[1];
	out.heights.assign(static_cast<size_t>(gw) * gd, S {});
	// Each point in source cells: exact for q a power of two.
	std::vector<S> us(gw);
	for (int a = 0; a < gw; ++a) us[a] = FM::from_int(a - mu) / q;
	S top {};
	for (int b = 0; b < gd; ++b) {
		const S v = FM::from_int(b - mv) / q;
		for (int a = 0; a < gw; ++a) {
			S h {};
			footprint_max_cells(f, us[a], v, ru, rv, h); // always on the grid, by the margin
			out.heights[static_cast<size_t>(b) * gw + a] = h;
			if ((a == 0 && b == 0) || h > top) top = h;
		}
	}
	out.field.heights.data = out.heights.data();
	out.field.heights.width = gw;
	out.field.width = gw;
	out.field.depth = gd;
	out.field.top = top;
	for (int k = 0; k < 2; ++k) {
		out.field.cell[k] = f.cell[k] / q;
		out.field.origin[k] = f.origin[k] - out.field.cell[k] * (k == 0 ? mu : mv);
	}
}

} // namespace hopbsp
