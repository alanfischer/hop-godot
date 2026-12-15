#pragma once

#include <hop/hop.h>
#include <hop/traceables/heightfield_traceable.h>
#include <cmath>
#include <memory>
#include <mutex>
#include <vector>

#include "hop_heightfield_hull.h"

// A Godot HeightMapShape3D traced as a hull (hop_heightfield_hull.h), with hop's
// heightfield_traceable, today's triangles, kept for what a hull cannot answer.
//
// A box that does not turn is swept as a point: its centre, over the grid grown by its
// footprint, `below` its half height. That is the GoldSrc hull trace a BSP gets from
// HopBspTraceable, and the trace the GBA makes over the same grid in fixed16. Each footprint
// a mover brings grows its own grid, once, on its first trace; a 32 x 72 player on 16-unit
// cells needs one point a cell, the grid's own size again.
//
// The triangles answer:
//   * a mover that turns (rotates_dynamically), which a grown grid cannot hold, as hulls
//     1..3 cannot hold one in a BSP;
//   * a grid that is turned in the world (a rotated CollisionShape3D or body): the box would
//     no longer be square to the grid;
//   * rays. A point sweep meets exactly the triangles a ray does, so there is nothing to win,
//     and the triangles keep a ray from below the ground hitting its underside, where a hull
//     calls everything under the surface solid.
//
// A mover's box is its local bound: a capsule stands as the box around it, on the highest
// ground under its footprint, as a player does in GoldSrc, where today it sinks its rounded
// bottom into a slope.
//
// Frame: the hull works in GoldSrc-sized units, Godot metres over `units` (0.025 m), so that
// DIST_EPSILON, the gap a sweep stops short of the surface by, is the BSP's. Its axes are
// Godot's x, z, y: x and y across the grid and z up. That is a reflection, not the BSP's
// rotation, so that a cell's diagonal is the one Godot and the triangles split it along.

namespace hopbsp {

template <typename T>
class HopHeightfieldTraceable : public hop::traceable<T> {
public:
	// As heightfield_traceable::build: `heights` row-major, `scale` the shape's scale (x and
	// z the cell size, y the heights'), the grid centred on the shape's origin. `units` is
	// metres per hull unit.
	void build(int width, int depth, const float *heights, const hop::vec3<T> &scale,
	           double units = 0.025, int min_q = 1) {
		triangles_.build(width, depth, heights, scale, hop::vec3<T>());
		units_ = units;
		min_q_ = min_q;
		inv_units_ = 1.0 / units;
		const double cell[2] = { (double)scale.x * inv_units_, (double)scale.z * inv_units_ };
		const double up = (double)scale.y * inv_units_;
		heights_.resize(static_cast<size_t>(width) * depth);
		for (size_t k = 0; k < heights_.size(); ++k) heights_[k] = (double)heights[k] * up;
		field_ = heightfield<double> {};
		// A grid with no extent, or mirrored by a negative scale, is left to the triangles.
		if (width < 2 || depth < 2 || !(cell[0] > 0) || !(cell[1] > 0)) return;
		field_.heights.data = heights_.data();
		field_.heights.width = width;
		field_.width = width;
		field_.depth = depth;
		field_.top = heights_.empty() ? 0.0 : heights_[0];
		for (double h : heights_)
			if (h > field_.top) field_.top = h;
		field_.cell[0] = cell[0];
		field_.cell[1] = cell[1];
		field_.origin[0] = -(width - 1) * 0.5 * cell[0];
		field_.origin[1] = -(depth - 1) * 0.5 * cell[1];
	}

	void get_bound(hop::aa_box<T> &result) override { triangles_.get_bound(result); }

	void trace_segment(hop::collision<T> &result, const hop::vec3<T> &position, const hop::mat3<T> &orientation,
	                   const hop::segment<T> &seg, const hop::trace_query &query) override {
		triangles_.trace_segment(result, position, orientation, seg, query);
	}

	// out[0] is the box's sweep over its grown grid. A box that starts in the ground, or a
	// probe that does not move, is an overlap at time 0; with room for more and a margin, the
	// ground the box starts within the margin of is added (one surface: it is all one
	// heightfield).
	int trace_solid(hop::collision<T> out[], int max_out, hop::solid<T> *s, const hop::vec3<T> &position,
	                const hop::mat3<T> &orientation, const hop::segment<T> &seg, T margin,
	                const hop::trace_query &query) override {
		static const hop::mat3<T> identity;
		if (!field_.valid() || orientation != identity || (s != nullptr && s->rotates_dynamically()))
			return triangles_.trace_solid(out, max_out, s, position, orientation, seg, margin, query);
		if (max_out < 1) return 0;
		out[0].reset();

		// The box, in hull units: half its size, and where its centre is from the origin.
		double half[3] = { 0, 0, 0 }, centre[3] = { 0, 0, 0 };
		if (s != nullptr) {
			const hop::aa_box<T> &b = s->get_local_bound();
			to_field((b.mins.x + b.maxs.x) * 0.5, (b.mins.y + b.maxs.y) * 0.5, (b.mins.z + b.maxs.z) * 0.5, centre);
			to_field((b.maxs.x - b.mins.x) * 0.5, (b.maxs.y - b.mins.y) * 0.5, (b.maxs.z - b.mins.z) * 0.5, half);
		}
		const grown_field<double> &g = grown(half[0], half[1]);

		double start[3], end[3];
		to_field((double)(seg.origin.x - position.x), (double)(seg.origin.y - position.y),
		         (double)(seg.origin.z - position.z), start);
		double move[3];
		to_field((double)seg.direction.x, (double)seg.direction.y, (double)seg.direction.z, move);
		for (int k = 0; k < 3; ++k) {
			start[k] += centre[k];
			end[k] = start[k] + move[k];
		}
		const bool still = move[0] == 0 && move[1] == 0 && move[2] == 0;
		const double margin_f = (double)margin * inv_units_;

		// Where the box starts: its gap to the ground under its centre, square to the ground.
		// Off the grown grid the box is clear of the ground.
		double h = 0, n0[3] = { 0, 0, 1 }, gap = 0;
		const bool over = field_height(g.field, start[0], start[1], h);
		if (over) {
			const field_plane<double> p =
			    field_plane_at(g.field, g.field.cells(0, start[0]), g.field.cells(1, start[1]));
			gap = (start[2] - half[2] - h) / field_normal(g.field, p, n0);
		}
		const double reach0 = reach(n0, half);

		// In the ground (deeper than the stuck band, as a BSP hull counts it), or a probe:
		// an overlap, as deep as the box is in, plus the margin. Out by no more than the
		// box's own reach: past that it is buried, and walks out over a few frames rather
		// than being launched.
		if (over && (still || gap < -STUCK_SLOP)) {
			double depth = margin_f - gap;
			if (gap < 0 && -gap > reach0) depth = margin_f + reach0;
			if (depth <= 0) return 0;
			set_contact(out[0], depth, n0, start, gap + reach0, seg.origin, position);
			return 1;
		}

		const hull_trace<double> ht = heightfield_sweep(g.field, start, end, half[2], margin_f);
		int count = 0;
		if (ht.hit) {
			hop::collision<T> &c = out[0];
			c.time = (T)ht.fraction;
			c.depth = T {};
			// Up against it already, inside the margin: how far in, as the overlap reports it.
			if (margin_f > 0 && ht.fraction <= 0 && over && margin_f - gap > 0)
				c.depth = (T)((margin_f - gap) * units_);
			c.normal = from_field_dir(ht.normal);
			double at[3], w[3];
			const double r = reach(ht.normal, half);
			for (int k = 0; k < 3; ++k) {
				at[k] = ht.endpos[k] - centre[k];
				w[k] = ht.endpos[k] - ht.normal[k] * r; // down the normal onto the ground
			}
			c.point = from_field(at, position);
			c.impact = from_field(w, position);
			count = 1;
		}
		// The ground the box starts within the margin of, unless it is the surface just hit.
		if (max_out > 1 && max_out > count && margin_f > 0 && over && gap < margin_f &&
		    (count == 0 || ht.normal[0] * n0[0] + ht.normal[1] * n0[1] + ht.normal[2] * n0[2] <= 0.95)) {
			set_contact(out[count], margin_f - gap, n0, start, gap + reach0, seg.origin, position);
			++count;
		}
		return count;
	}

	// How many footprints have grown a grid: for tests and the log.
	int grown_count() const {
		std::lock_guard<std::mutex> lock(mutex_);
		return (int)grown_.size();
	}

private:
	hop::heightfield_traceable<T> triangles_;
	std::vector<double> heights_;
	heightfield<double> field_;
	double units_ = 0.025, inv_units_ = 40.0;
	int min_q_ = 1;

	struct grown_entry {
		field_fit<double> fit;
		grown_field<double> g;
	};
	// One grid a footprint, kept for the traceable's life: a world has few sizes of mover.
	// Built under the lock and never moved after (each behind its own pointer), so a grid
	// handed out stays good while another is grown.
	mutable std::mutex mutex_;
	std::vector<std::unique_ptr<grown_entry>> grown_;

	const grown_field<double> &grown(double hx, double hy) {
		const field_fit<double> fit = fit_footprint<double>(hx / field_.cell[0], hy / field_.cell[1], 4, min_q_);
		std::lock_guard<std::mutex> lock(mutex_);
		for (const auto &e : grown_)
			if (e->fit.q == fit.q && e->fit.ru == fit.ru && e->fit.rv == fit.rv) return e->g;
		auto e = std::make_unique<grown_entry>();
		e->fit = fit;
		grow(field_, fit, e->g);
		grown_.push_back(std::move(e));
		return grown_.back()->g;
	}

	// How far the box reaches past its centre along n.
	static double reach(const double n[3], const double half[3]) {
		return std::fabs(n[0]) * half[0] + std::fabs(n[1]) * half[1] + std::fabs(n[2]) * half[2];
	}

	// An overlap at time 0: `depth` in hull units against the inflated surface, the witness
	// `down` along -n from the box's centre.
	void set_contact(hop::collision<T> &c, double depth, const double n[3], const double start[3],
	                 double down, const hop::vec3<T> &origin, const hop::vec3<T> &position) const {
		c.time = T {};
		c.depth = (T)(depth * units_);
		c.normal = from_field_dir(n);
		c.point = origin;
		double w[3];
		for (int k = 0; k < 3; ++k) w[k] = start[k] - n[k] * down;
		c.impact = from_field(w, position);
	}

	// Godot (x, y, z) in metres to the hull's (x, z, y) in its units, and back. The swap is
	// its own inverse; directions take it with no scale.
	void to_field(double x, double y, double z, double out[3]) const {
		out[0] = x * inv_units_;
		out[1] = z * inv_units_;
		out[2] = y * inv_units_;
	}
	hop::vec3<T> from_field(const double p[3], const hop::vec3<T> &position) const {
		hop::vec3<T> v((T)(p[0] * units_), (T)(p[2] * units_), (T)(p[1] * units_));
		hop::add(v, position);
		return v;
	}
	static hop::vec3<T> from_field_dir(const double n[3]) { return hop::vec3<T>((T)n[0], (T)n[2], (T)n[1]); }
};

} // namespace hopbsp
