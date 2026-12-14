#pragma once

#include <hop/hop.h>
#include <cmath>
#include <cstdint>
#include <memory>
#include <utility>
#include <vector>

#include "hop_bsp_format.h"
#include "hop_bsp_hull.h"

// A traceable implementation for GoldSrc BSP hulls.
//
// GoldSrc precomputes four collision trees per model: hull 0 (the point hull,
// stored as nodes + leafs) and hulls 1..3 (clipnodes), each already Minkowski-
// expanded for one fixed box size. A mover is therefore reduced to a POINT and
// swept through whichever hull matches its bounding box — that is what gives
// GoldSrc its exact plane normals and true 18-unit steps, with no trimesh seam
// jitter.
//
// The descent runs in native GoldSrc space (Z-up, inches) against the planes
// exactly as they sit in the file. The Godot-space query is transformed in and
// the result transformed back out; no plane is ever pre-baked, so no float error
// accumulates across a map's thousands of planes.
//
// The walk itself is hop_bsp_hull.h, which needs nothing from hop but its scalars; this
// file is the traceable around it, in double.

namespace hopbsp {

// How far the body carrying a traceable moved over the last step, in world space.
// Recorded for every kinematic body, which is what every brush mover is.
//
// It exists for one job: handing hull_push_out a `prefer` (see there). A mover buried in a
// brush entity that is going somewhere came from the way that entity is heading — it
// either failed to keep up with it or was run over by it, and both have the same answer.
// A still entity says nothing and the old rule stands.
//
// A per-frame DISPLACEMENT rather than a velocity, because `prefer` needs a magnitude as
// much as a direction: an overlap no deeper than the surface's own travel since the last
// correction is this frame's graze, where the nearest exit is the right answer whichever
// way it points, and anything deeper did not get there from one frame of this surface's
// motion. The displacement is that scale; a velocity would need the step length to
// recover it, which this layer has no business knowing.
//
// Derived from a pose PAIR, and recorded where the new pose arrives rather than after the
// step. An earlier note here argued the pair could not be read at all — that a mover's
// transform write and the query that reads it are the same instant, so their difference is
// structurally zero. That is not so: the write lands in _body_set_state, which runs during
// _physics_process, and the pair there straddles the step the mover is taking right now.
// Recording it after the step instead is what made the difference useless, because every
// query in the next frame then read the PREVIOUS step — benign while a mover holds its
// course and sign-inverted the moment it reverses. Measured on ww_golem at the tick the
// stride's bob turns around: the deck rose 0.83 and this said it was falling 0.83.
template <typename T>
struct owner_motion {
	bool valid = false;
	hop::vec3<T> linear_step;   // world-space Δposition over the step
	hop::vec3<T> angular_step;  // world-space Δrotation (axis·angle) over the step
	hop::vec3<T> origin;        // the owner's origin, for Δrotation × r
};

// Set for the span of a depenetration probe and clear everywhere else, so a swept query,
// a ray or a public overlap test is answered exactly as it was before. One instance,
// owned by the server and pointed at by every traceable.
//
// It carries one answer back out, because the caller cannot recover it from the result:
// a traceable that finds the queried point in solid with no way out knows WHICH model
// swallowed it and how far that model just carried the point, and the normal/depth/time
// channel has no room for either. Reporting it here keeps the one derivation — the same
// `point_step` the push-out filters with below is the step the caller acts on, so a
// filter and an actuator cannot drift apart. The result channel also cannot be trusted
// to carry it: a directionless contact loses to any real one reported at the same time
// (hop::merge_collision adopts the first and, when averaging, blends the zero away).
template <typename T>
struct depen_hint {
	bool active = false;
	// Written only by a traceable answering "in solid, no way out". World space, over the
	// owner's last step, at the queried point. First writer wins: with two models each
	// swallowing the point, either is a defensible carrier and report order is arbitrary.
	bool buried = false;
	hop::vec3<T> buried_step;
};

// One map's stripped BSP, owned once and shared by every traceable built from it.
// A map has hundreds of brush entities and the blob runs to megabytes, so this is
// never copied per body. hop owns the bytes — it never points into another
// extension's parse, which could be freed underneath it.
struct map_data {
	std::vector<uint8_t> bytes;
	hop_bsp::BlobView view;

	bool load(const uint8_t *blob, size_t size) {
		bytes.assign(blob, blob + size);
		if (!hop_bsp::parse_blob(bytes.data(), bytes.size(), view)) { bytes.clear(); return false; }
		return true;
	}
	bool valid() const { return view.valid(); }
};

} // namespace hopbsp

// ---------------------------------------------------------------------------

template <typename T>
class HopBspTraceable : public hop::traceable<T> {
	using tr = hop::scalar_traits<T>;

public:
	// Hand this traceable what it needs to tell a wrong depenetration from a right one:
	// `owner` is how its own body moved over the last step, `hint` the server's one slot
	// saying a depenetration probe is what is asking. Both are owned elsewhere and outlive
	// this traceable (the body owns the solid that owns the shape that owns this; the
	// server owns the hint). Leaving them unset costs nothing and keeps every answer
	// exactly what it was — see `prefer` on hopbsp::hull_push_out.
	void set_depen_context(const hopbsp::owner_motion<T> *owner,
	                       hopbsp::depen_hint<T> *hint) {
		owner_motion_ = owner;
		depen_hint_ = hint;
	}

	// `scale` is the importer's GoldSrc-units → metres factor.
	bool build(std::shared_ptr<hopbsp::map_data> map, int model_index, T scale,
	           int blocking = hopbsp::BLOCK_SOLID) {
		map_ = std::move(map);
		blocking_ = blocking;
		scale_ = (double)scale;
		inv_scale_ = scale_ != 0.0 ? 1.0 / scale_ : 0.0;
		if (!map_ || !map_->valid()) { map_.reset(); return false; }
		view_ = map_->view;
		if (model_index < 0 || model_index >= view_.model_count) { map_.reset(); return false; }
		model_ = &view_.models[model_index];

		for (int i = 0; i < 4; ++i) {
			hulls_[i].planes = view_.planes;
			hulls_[i].leafs = view_.leafs;
			hulls_[i].leaf_count = view_.leaf_count;
			hulls_[i].root = model_->headnode[i];
			if (i == 0) {
				hulls_[i].nodes = view_.nodes;
				hulls_[i].node_count = view_.node_count;
			} else {
				hulls_[i].clipnodes = view_.clipnodes;
				hulls_[i].node_count = view_.clipnode_count;
			}
		}

		// Godot-space bound from the model's GoldSrc box, grown by the largest hull
		// so a mover reduced to a point is still inside the bound where it matters.
		hop::vec3<T> a = gs_to_godot(model_->mins[0] - 32, model_->mins[1] - 32, model_->mins[2] - 36);
		hop::vec3<T> b = gs_to_godot(model_->maxs[0] + 32, model_->maxs[1] + 32, model_->maxs[2] + 36);
		bound_.set(a, a);
		bound_.merge(b);
		return true;
	}

	// Convenience for callers holding raw bytes (tests): loads a private copy.
	bool build(const uint8_t *blob, size_t size, int model_index, T scale,
	           int blocking = hopbsp::BLOCK_SOLID) {
		auto map = std::make_shared<hopbsp::map_data>();
		if (!map->load(blob, size)) return false;
		return build(std::move(map), model_index, scale, blocking);
	}

	void get_bound(hop::aa_box<T> &result) override { result = bound_; }

	void trace_segment(hop::collision<T> &result,
	                   const hop::vec3<T> &position,
	                   const hop::mat3<T> &orientation,
	                   const hop::segment<T> &seg, const hop::trace_query &) override {
		if (model_ == nullptr) return;
		hop::vec3<T> lo, ld;
		to_local(seg.origin, seg.direction, position, orientation, lo, ld);

		double s[3], e[3];
		godot_to_gs(lo, s);
		hop::vec3<T> lend;
		hop::add(lend, lo, ld);
		godot_to_gs(lend, e);

		// A ray is a point mover: hull 0, no offset.
		hopbsp::hull_trace<double> ht = hopbsp::hull_sweep(hulls_[0], s, e, blocking_);

		// What it crossed wins, when it crossed anything -- but the report says whether the
		// segment also began buried, instead of making the caller infer it from the time.
		// For a BSP both are routinely true: one solid holds the whole map, so a ray from
		// inside a wall that goes on to hit a farther brush has a real crossing to report
		// AND a real "you started in solid" to declare.
		if (ht.hit && (T)ht.fraction < result.time
				&& !hopbsp::stopped_against_sky(hulls_[0], ht, blocking_)) {
			// Not `allsolid || exited`: the walk returns before setting `hit` if it never
			// left solid, so allsolid is false wherever this branch runs.
			result.started_inside = ht.exited;
			result.time = (T)ht.fraction;
			hop::vec3<T> hit_local = gs_to_godot(ht.endpos[0], ht.endpos[1], ht.endpos[2]);
			hop::vec3<T> hn_local = gs_dir_to_godot(ht.normal[0], ht.normal[1], ht.normal[2]);
			to_world(hit_local, hn_local, position, orientation, result.point, result.normal);
			result.impact = result.point;
			return;
		}

		// Nothing crossed. A segment that STARTED inside blocking contents reports the
		// overlap instead -- which is the rule the primitives in hop::collide.h follow:
		// report the nearest thing the segment meets. From inside a CONVEX shape nothing is
		// nearer than the overlap at t 0, which is why a box or a sphere reports it
		// unconditionally. A BSP is not convex, so a ray starting in one brush may cross a
		// second further along, and that crossing is nearer than nothing at all.
		//
		// Reporting the overlap INSTEAD of the crossing was tried and is wrong, measurably:
		// one `collision` carries one contact, and the whole world arrives as a single
		// traceable (hop_physics_server replaces the carrier shapes with one), so the
		// overlap and the farther brush are the same shape's answer and something has to
		// choose. Choosing the overlap loses the brush outright, because
		// HopDirectSpaceState::_intersect_ray drops a report of t <= 0 unless the caller
		// passed hit_from_inside. test_ray_from_inside_still_reports_a_farther_brush is
		// that case: two slabs with a gap, a ray starting in the first.
		//
		// Quake reports neither: its walk answers a start in solid with `allsolid` and no
		// impact plane, and `allsolid` never reached the caller, so "I am buried" and "the
		// path is clear" were one answer. That is what had intersect_point -- whose whole job
		// is "is this point inside something" -- calling every point inside world geometry
		// empty, and what let a siege monster placed inside ww_2fort's spawn-room wall be
		// tested, cleared, and dropped through to the room below.
		//
		// The sweep has already answered whether the start was buried, so the descent below
		// runs only when an overlap is actually going to be reported: `allsolid` means it
		// never left solid, `exited` means it started there and got out (that branch only
		// fires while allsolid). A ray starting in open air pays nothing for any of this.
		if (!(ht.allsolid || ht.exited) || T {} >= result.time)
			return;

		// The overlap carries the nearest bounding plane of the containing leaf, as a depth
		// and an outward normal. A BSP leaf is convex, so that is the same answer
		// hop::trace_convex_solid gives from inside a convex_solid. The warning on
		// hull_nearest_leaf_plane is about a different job -- ejecting a mover with extent,
		// where hull_push_out's verified axis probes are wanted instead.
		//
		// Hull 0 is the point hull, where sky is not blocking contents, so a start inside a
		// sky brush reads as empty and wants no stopped_against_sky of its own.
		double start_n[3], start_depth = 0;
		if (!hopbsp::hull_nearest_leaf_plane(hulls_[0], hulls_[0].root, s, blocking_,
				start_n, start_depth))
			return;
		result.time = T {};
		result.started_inside = true;
		result.depth = (T)(start_depth * scale_);
		// Only the normal needs carrying out of the traceable's frame; the contact point is
		// the query point itself, exactly, rather than a round trip through GoldSrc units.
		result.normal = to_world_dir(gs_dir_to_godot(start_n[0], start_n[1], start_n[2]),
				orientation);
		result.point.set(seg.origin);
		result.impact.set(seg.origin);
		return;
	}

	// out[0] is the hull trace's answer. With room for more and a speculative margin,
	// the six axis probes add each other surface the body is within the margin of
	// (traceable.h): in a corner, the floor and both walls.
	int trace_solid(hop::collision<T> out[], int max_out,
	                hop::solid<T> *s,
	                const hop::vec3<T> &position,
	                const hop::mat3<T> &orientation,
	                const hop::segment<T> &seg, T margin, const hop::trace_query &) override {
		if (max_out < 1) return 0;
		out[0].reset();
		probe_frame frame;
		trace_one(out[0], s, position, orientation, seg, margin, max_out > 1 ? &frame : nullptr);
		int n = out[0].time < hop::scalar_traits<T>::one() || out[0].depth > T {} ? 1 : 0;
		if (frame.valid && frame.margin_gs > 0)
			n = add_surfaces(out, n, max_out, frame, seg.origin, position, orientation);
		return n;
	}

private:
	// Where trace_one traced from, kept for add_surfaces: only for a body in open space.
	struct probe_frame {
		bool valid = false;
		int hull = 0;
		double start[3] = {}, offset[3] = {}, half[3] = {};
		hopbsp::mover_basis<double> basis;
		double margin_gs = 0;
	};

	void trace_one(hop::collision<T> &result,
	               hop::solid<T> *s,
	               const hop::vec3<T> &position,
	               const hop::mat3<T> &orientation,
	               const hop::segment<T> &seg, T margin, probe_frame *frame) {
		if (model_ == nullptr) return;

		// The mover's own box, in GoldSrc units, picks the hull. Its offset is what
		// turns the mover into a point: GoldSrc traces (origin + clip_mins - mins).
		double mins[3], maxs[3];
		solid_box_gs(s, mins, maxs);

		// The mover's own axes in this model's frame, for a body that turns under
		// torque. Everything else — players, doors, projectiles — gets the identity
		// and the axis-aligned path below, bit for bit as before.
		const hopbsp::mover_basis<double> basis = mover_basis_gs(s, orientation);

		int hi = hopbsp::hull_for_size(maxs[0] - mins[0], maxs[2] - mins[2]);
		// Hulls 1..3 are trees the map compiler already expanded for one fixed box, and
		// that baked expansion cannot be turned — which is why a tipped plate collides
		// fat on its thin axis in GoldSrc too. Hull 0 is the point hull, where the
		// expansion is still ours to compute per plane as the walk descends, so a mover
		// that turns is traced there whatever its size. It costs CLIP brushes (they
		// exist only in 1..3), which is the right trade for debris and the reason this
		// is gated on rotates_dynamically() rather than on having an orientation.
		if (basis.oriented) hi = 0;
		const hopbsp::hull<double> &h = hulls_[hi];
		if (!h.valid()) return;
		// The box this trace is effectively expanded around, and how the mover maps
		// onto it. Decided once, here, because four things downstream depend on it —
		// the trace point, the inflation, the eject budget, and the witness walk-back
		// — and when each decided for itself they did not all agree.
		//
		//   offset   add to the mover's origin to get the point that is traced
		//   box_*    the box the hull behaves as if it were expanded for
		//   half     the mover's own half-extents, which expand the hull as it is walked
		double offset[3], box_mins[3], box_maxs[3];
		double half[3] = { 0, 0, 0 };

		if (hi == 0) {
			// Hull 0 is the point hull, and GoldSrc's low-corner alignment is a poor
			// deal there: it puts the trace point on a CORNER of the mover's box, so
			// the same body stops its full width short of one face of a wall and clips
			// through the other. A hull-0 mover is traced from its box CENTRE instead,
			// and the tree expanded by the mover's own half-extents as the walk
			// descends it (sweep_skin). Expansion is symmetric by construction; a
			// translation never can be.
			//
			// Per-plane, so a box that is not a cube is exact rather than approximated
			// by one radius: a corpse capsule is 24 units wide and 40 tall, and a single
			// inscribed radius left it resting 8 units inside the floor on the axis it
			// under-covered — while the overlap probe measured the same body against a
			// different surface and shoved it back out, over and over. That disagreement
			// is what made corpses bounce.
			for (int i = 0; i < 3; ++i) {
				offset[i] = (mins[i] + maxs[i]) * 0.5;
				half[i] = (maxs[i] - mins[i]) * 0.5;
			}
			// The tree contributes nothing, so the effective box is the mover's own,
			// recentred on the traced point.
			for (int i = 0; i < 3; ++i) {
				box_mins[i] = mins[i] - offset[i];
				box_maxs[i] = maxs[i] - offset[i];
			}
		} else {
			// The three sized hulls are boxes a mover is meant to match, and there
			// GoldSrc's own rule is right: trace (origin + mins - clip_mins), aligning
			// the two low corners. Where the boxes match that is identical to centring.
			//
			// The offset is ZERO for a centre-origin box, which is what makes it easy
			// to get backwards and never notice — GoldSrc's own player is centre-origin.
			// Godot bodies are not: WizardWars offsets the player's collider upward so
			// the origin is at the feet, and with the sign flipped the trace point lands
			// a full half-height BELOW the feet, i.e. inside the floor, every frame.
			for (int i = 0; i < 3; ++i) {
				box_mins[i] = hopbsp::HULL_SIZES[hi].mins[i];
				box_maxs[i] = hopbsp::HULL_SIZES[hi].maxs[i];
				offset[i] = mins[i] - box_mins[i];
			}
		}

		// The offset is a WORLD-space translation of the mover, so on a rotated model
		// it has to arrive in the model's frame rotated — see rotate_offset_to_local.
		rotate_offset_to_local(orientation, offset);

		hop::vec3<T> lo, ld;
		to_local(seg.origin, seg.direction, position, orientation, lo, ld);

		double start[3], end[3];
		godot_to_gs(lo, start);
		hop::vec3<T> lend;
		hop::add(lend, lo, ld);
		godot_to_gs(lend, end);
		for (int i = 0; i < 3; ++i) { start[i] += offset[i]; end[i] += offset[i]; }

		// The speculative contact margin, in GoldSrc units. It widens what counts as a
		// contact; the mover's own size is `half`, and the two are added wherever a
		// distance is measured from the traced point (the overlap probes below).
		const double margin_gs = (double)margin * inv_scale_;

		const bool zero_dir = hop::length_squared(ld) == T {};

		// A mover that STARTS inside solid is reported as an overlap, whatever its
		// direction. Quake instead reports startsolid and leaves the trace clear,
		// because its callers check that flag and refuse the move — hop's caller has
		// no such flag, so "clear" reads as "the whole path is free" and the mover
		// sails through the wall it is embedded in. Standing on a floor and sinking
		// a hair into the expanded hull is enough to start it: each frame gravity
		// sweeps freely, sinking it deeper, until it drops out of the world. That is
		// exactly what happened to bots on ww_2fort's ramps.
		//
		// Resting exactly ON the surface is not inside it (contents test is d < 0),
		// so this costs the normal standing case nothing. hull_push_out works against
		// the bare hull, no margin: only REAL penetration counts as stuck, where
		// testing the inflated hull would call a mover merely within `margin` of a
		// wall stuck and stall it dead.
		//
		// HALF the mover's own box size per axis. It bounds how far one query may eject a
		// mover: past half its own size a body is more inside the surface than out of it,
		// which is buried rather than overlapping, and the honest response is to walk it
		// out over a few frames rather than launch it. hull_push_out searches within it;
		// the cap below also covers the leaf-plane fallback, which has no such bound of
		// its own.
		//
		// The full size was the first bound and it was too generous by exactly the factor
		// that matters: a hull-1 mover is 32 units wide, so it admitted a 28-unit eject —
		// and on ww_golem that is the whole width of the cockpit's rear wall, i.e. a rider
		// fired out of the golem's flank. A push longer than the mover's half-width cannot
		// be a surface it is leaning on; nothing it could be leaning on is that thick on
		// its own side of the mover's centre.
		//
		// Being buried is reachable in play: CLIP brushes exist only in hulls 1..3, so
		// a spot a player stands on quite happily under the trimesh colliders can be
		// solid here, and everyone inside one gets ejected the moment hulls come on.
		// Launching them is how you end up through a wall.
		//
		// Hull 0's box is a point, which would give a hull-0 mover no eject budget at
		// all. Its own box is the honest bound there, and it is the box the trace is
		// now centred on.
		// A turned box reaches further along a hull axis than its own half-extent on
		// that axis, so the budget is its world-aligned half bound, not its local one.
		double extent[3];
		{
			double wh[3];
			hopbsp::box_world_half(half, basis, wh);
			for (int i = 0; i < 3; ++i)
				extent[i] = basis.oriented ? wh[i] : (box_maxs[i] - box_mins[i]) * 0.5;
		}

		// How far this model carried the point the mover sits at over the last step, in the
		// model's own frame and GoldSrc axes. That is the direction a buried mover was
		// swept from, and the depth one frame of this surface can account for — the two
		// things the push-out needs to recognise an exit that goes out the far side (see
		// `prefer` on hull_push_out). Zero for a model standing still, which is every
		// static brush and a stopped door, and there the shortest-exit rule stands alone.
		double prefer[3];
		const double *prefer_ptr = nullptr;
		// The same step in world space, kept for the buried report below: `prefer` is
		// scaled and re-axed into the model's GoldSrc frame, which the caller cannot undo.
		hop::vec3<T> point_step;
		bool point_step_valid = false;
		if (depen_hint_ != nullptr && depen_hint_->active &&
		    owner_motion_ != nullptr && owner_motion_->valid) {
			hop::vec3<T> arm, spin;
			hop::sub(arm, seg.origin, owner_motion_->origin);
			hop::cross(spin, owner_motion_->angular_step, arm);
			hop::add(point_step, owner_motion_->linear_step, spin);
			point_step_valid = true;
			hop::vec3<T> local_step, ignored;
			to_local(point_step, hop::vec3<T> {}, hop::vec3<T> {}, orientation, local_step, ignored);
			godot_to_gs(local_step, prefer);
			// A model that moved less than a trace keeps its endpoints off surfaces by has
			// not moved: the sign of each component there is float noise, not a direction.
			const double len2 = prefer[0] * prefer[0] + prefer[1] * prefer[1] + prefer[2] * prefer[2];
			if (len2 > hopbsp::DIST_EPSILON * hopbsp::DIST_EPSILON) prefer_ptr = prefer;
		}

		double n[3], depth = 0;
		bool start_in_solid = false;
		const bool inside = hopbsp::hull_push_out(h, h.root, start, blocking_, extent, n, depth,
		                                          &start_in_solid, prefer_ptr);

		// hull_push_out answers "is there a way out of here", NOT "is the mover in
		// solid" — it returns false both for open space and for a point buried where no
		// probe found an exit, and reading the second as the first hands a deeply
		// embedded mover a clear sweep. The contents test answers the actual question,
		// with the same STUCK_SLOP band, so a mover resting ON a surface is not "in" it.
		const bool point_solid = inside || start_in_solid;
		if (frame != nullptr && !point_solid) {
			frame->valid = true;
			frame->hull = hi;
			for (int i = 0; i < 3; ++i) {
				frame->start[i] = start[i];
				frame->offset[i] = offset[i];
				frame->half[i] = half[i];
			}
			frame->basis = basis;
			frame->margin_gs = margin_gs;
		}

		// `inside` with zero depth means the mover is exactly ON a surface, not in it —
		// the ordinary state of standing on a floor. Reporting that as an overlap returns
		// without sweeping, leaving the caller with "t == 0" and one normal to guess
		// from; guessing frees the whole move whenever the motion does not drive into
		// THAT normal, including the part driving into a surface nobody looked at.
		//
		// So for a swept query only a real penetration is an overlap; merely touching
		// falls through to the sweep, which answers what was asked. Recovery is
		// unaffected — it probes with a zero-length segment, where the contact report is
		// the whole point. "Zero" means within STUCK_SLOP, the stuck test's own band.
		const bool touching_only = inside && !zero_dir && depth <= hopbsp::STUCK_SLOP;

		if ((point_solid && !touching_only) || zero_dir) {
			// This model CONTAINS the queried point — not merely touches it, which
			// `touching_only` has already taken out. So the step it just took at this
			// point is a displacement the point can be given without any sweep: it moves
			// with the solid, and no surface of that solid passes it. That is the only
			// motion a caller who can verify nothing from in here can still grant, and
			// the result channel has no room for it, so it goes on the hint (see
			// depen_hint). Containment is the whole predicate — how DEEP it is inside, and
			// whether the push-out happened to find a way out, are both beside the point.
			if (point_solid && point_step_valid && depen_hint_ != nullptr &&
			    !depen_hint_->buried) {
				depen_hint_->buried = true;
				depen_hint_->buried_step = point_step;
			}
			if (inside) {
				double cap = 0;
				for (int i = 0; i < 3; ++i)
					cap += (n[i] < 0 ? -n[i] : n[i]) * extent[i];
				// How far the box reaches past its centre along n, turned as it is.
				const double reach = hopbsp::box_support(n, half, basis);
				if (cap > 0 && depth > cap) depth = cap;
				// hull_push_out measured the traced POINT out of the solid; the body
				// around it still has to clear the surface, so add its own reach.
				depth += margin_gs + reach;
			} else if (point_solid) {
				// In solid, with no way out that the push-out could find. Report the
				// overlap with no direction and no depth: "you are inside something and
				// I cannot tell you which way out" is a different answer from "nothing
				// is there", and the caller has to be able to tell them apart.
				//
				n[0] = n[1] = n[2] = 0;
				depth = 0;
			} else {
				// Not inside, but a surface the BODY reaches — its own half-extent on
				// that axis, plus `margin` — still counts as a contact. Sweeping a probe
				// along every candidate normal is overkill, so use the six axes and take
				// the deepest. This is the contact a resting body has, so a hull-0 mover
				// asks for it even at zero margin: its box has reach of its own.
				if (margin_gs <= 0 && half[0] == 0 && half[1] == 0 && half[2] == 0) return;
				if (!nearest_surface(h, start, margin_gs, half, basis, n, depth)) return;
				if (depth <= 0) return;
			}
			if (T {} >= result.time) return;
			result.time = T {};
			result.depth = (T)(depth * scale_);
			hop::vec3<T> n_local = gs_dir_to_godot(n[0], n[1], n[2]);
			hop::vec3<T> p_local = gs_to_godot(start[0] - offset[0], start[1] - offset[1], start[2] - offset[2]);
			to_world(p_local, n_local, position, orientation, result.point, result.normal);
			// This is the contact a body at REST holds, so it is the one that decides
			// whether debris left on an edge tips onto a face. `start` is the traced
			// point, which for hull 0 is the box centre; the witness is the feature of
			// the box that actually touches. A mover with no orientation of its own
			// keeps the centre it has always reported.
			result.impact = result.point;
			if (basis.oriented && (n[0] != 0 || n[1] != 0 || n[2] != 0)) {
				double sp[3];
				hopbsp::box_support_point(n, half, basis, sp);
				hop::vec3<T> impact_local =
					gs_to_godot(start[0] + sp[0], start[1] + sp[1], start[2] + sp[2]);
				hop::vec3<T> ignored;
				to_world(impact_local, n_local, position, orientation, result.impact, ignored);
			}
			return;
		}

		hopbsp::hull_trace<double> ht = hopbsp::hull_sweep_box(h, start, end, blocking_, half, margin_gs, basis);

		// `margin_gs` inflates the hull, so a mover merely RESTING against a wall
		// starts the sweep inside the inflated solid even though it is not touching
		// the real surface. Quake's walk answers a trace that begins in solid with
		// allsolid and no surface at all — and !hit reads here as "nothing in the
		// way", which hands back the whole motion. Being flush against a wall is the
		// most ordinary state in the game, and it silently disabled that wall.
		//
		// It went unnoticed because a mover normally leans on ONE surface and the
		// motion that matters is tangential to it. Wedge one into a corner and the
		// wall it is flush with disables the wall it is walking into: a rider pressed
		// into the back corner of ww_golem's cockpit sat within the margin of the side
		// wall, so the sweep straight through the REAR wall came back clear and they
		// walked out of the golem.
		//
		// Re-run against the bare hull when that happens. The start is genuinely
		// outside the real geometry (hull_push_out already established it is not
		// embedded), so this is an ordinary empty-to-solid trace and it stops on the
		// surface the mover is actually driving into.
		if (!ht.hit && ht.allsolid && margin_gs > 0)
			ht = hopbsp::hull_sweep_box(h, start, end, blocking_, half, 0.0, basis);

		// Still no answer: the start is EXACTLY on the surface it is driving into.
		// The hull walk calls a start on the plane solid and gives up, so a mover
		// sitting flush on a face and pushing into it is told the whole path is clear —
		// and it walks straight through. This is not a rare pose: it is precisely where
		// depenetration leaves a body. On ww_golem the recovery lifted a rider out of
		// the cockpit's side wall onto its face, and the same tick's sweep then handed
		// back the full step through 15 cm of wall, out of the golem.
		//
		// Back the start off along the motion by DIST_EPSILON and trace again — the
		// same nudge Quake keeps every trace endpoint off surfaces by, and for the same
		// reason. From strictly outside it is an ordinary empty-to-solid trace that
		// stops on the face. A mover flush against a surface and moving AWAY needs no
		// special case: backing off puts the start inside the solid it is leaving, the
		// walk gives up again, and the move stays free, which is correct.
		if (!ht.hit && ht.allsolid) {
			hopbsp::hull_trace<double> nudged = hopbsp::hull_sweep_off_surface(h, start, end, blocking_, half, basis);
			if (nudged.hit) ht = nudged;
		}

		// Still nothing, because the solid the start is in is not the one the motion
		// drives into: backing off ALONG THE MOTION only clears a surface ahead, so a
		// mover touching a SIDE wall while travelling parallel to it is still inside.
		//
		// Underneath, two tests disagree about the same point. The stuck test and the
		// push-out measure against a hull shrunk by STUCK_SLOP, so a mover sub-slop
		// inside a face is deliberately "not in solid" to them — that is what stops
		// resting on a surface reading as buried in it. The sweep uses no such band, so
		// the identical point is allsolid to it and it gives up without looking ahead.
		// Neither answer is wrong alone; holding both is.
		//
		// So ask the sweep against the same shrunk hull. Costs STUCK_SLOP of accuracy on
		// where it stops (a quarter of a millimetre) against handing back the whole
		// motion. Only reachable in the band (0, STUCK_SLOP): deeper and the overlap is
		// reported above, shallower and the start is not in solid at all — which is
		// where traces routinely leave bodies, DIST_EPSILON being twice it.
		if (!ht.hit && ht.allsolid && !inside)
			ht = hopbsp::hull_sweep_stuck_band(h, start, end, blocking_, half, basis);

		if (!ht.hit || (T)ht.fraction >= result.time) return;
		if (hopbsp::stopped_against_sky(h, ht, blocking_)) return;

		result.time = (T)ht.fraction;
		result.depth = T {};
		// A sweep that yields NO motion means the mover is already up against this
		// surface, and a caller with a speculative margin reads `depth` as how far
		// inside the margin shell it sits — reporting zero tells hop's solver it has a
		// whole margin of room, every tick, so a resting body creeps into the floor
		// forever at margin-per-tick and is periodically shoved back out. (That creep
		// was the second half of the bouncing corpse.) Measure the real gap along the
		// normal we just hit — one probe, only on the touching path — and report it in
		// the same terms the overlap branch does. Zero margin (the public query) keeps
		// an exact depth of zero, since a mover that is merely touching is not inside.
		if (margin_gs > 0 && ht.fraction <= 0) {
			double reach = 0;
			for (int i = 0; i < 3; ++i)
				reach += (ht.normal[i] < 0 ? -ht.normal[i] : ht.normal[i]) * half[i];
			const double limit = reach + margin_gs;
			const double dir[3] = { -ht.normal[0], -ht.normal[1], -ht.normal[2] };
			const double gap = surface_gap(h, start, dir, limit);
			if (gap >= 0 && limit - gap > 0) result.depth = (T)((limit - gap) * scale_);
		}
		hop::vec3<T> n_local = gs_dir_to_godot(ht.normal[0], ht.normal[1], ht.normal[2]);
		// endpos is where the POINT stopped; undo the hull offset to get the mover's
		// origin, and place the witness point on the surface it stopped against.
		hop::vec3<T> p_local = gs_to_godot(ht.endpos[0] - offset[0], ht.endpos[1] - offset[1], ht.endpos[2] - offset[2]);
		to_world(p_local, n_local, position, orientation, result.point, result.normal);

		// The witness point: endpos sits on the EXPANDED surface, so walk back onto the
		// real geometry — straight DOWN THE NORMAL, by however far the box reaches that
		// way. The box is box_mins/box_maxs, the one this trace was actually expanded
		// around: the engine's hull box for a sized hull, the mover's own for hull 0.
		//
		// Which walk-back this is matters more than it looks, because the solver takes a
		// contact's lever arm as (impact − centre) and every contact is resolved about it.
		//
		//   * Leaving hull 0 out of the walk-back entirely (what this did) puts the point
		//     at the mover's CENTRE. Fine for a projectile, which only ever reads the
		//     contact as a position; useless for a tumbling rigid body, whose every
		//     contact then arrives with a zero arm and applies no torque at all. Gibs
		//     landed flat, slid, and never tipped, whatever they hit.
		//   * Taking the box's CORNER — its support point in −n, per axis — is exact for
		//     the plane the sweep stopped on, and catastrophic for a body resting on it:
		//     a floor normal says nothing about the two tangential axes, so the corner
		//     picks a lever arm ACROSS the face and the normal impulse holding the body
		//     up becomes a torque. A gib landing on a flat floor span up to 37 rad/s and
		//     kept gaining.
		//
		// Down the normal is the honest answer for a shape whose contact patch a hull
		// trace cannot resolve: the arm is parallel to the normal, so the support impulse
		// makes no torque, and friction across the face still tips the body as it should.
		//
		// result.impact also feeds velocity_at_local for moving-platform carry, where it
		// is the same improvement — a rider samples a turning platform's ω×r at the point
		// it stands on rather than at a corner of its own bounding box.
		double box_half[3];
		for (int i = 0; i < 3; ++i) box_half[i] = (box_maxs[i] - box_mins[i]) * 0.5;
		double w[3];
		if (basis.oriented) {
			// The feature of the turned box that met the surface. On a face contact
			// every axis ties and this reduces to the centre-down-the-normal point
			// below, which is what keeps a flat landing from torquing itself.
			double sp[3];
			hopbsp::box_support_point(ht.normal, box_half, basis, sp);
			for (int i = 0; i < 3; ++i) w[i] = ht.endpos[i] + sp[i];
		} else {
			// Axis-aligned mover: down the normal by the box's reach that way, exactly
			// as before. Players and doors are bit-identical through here.
			const double reach = hopbsp::box_support(ht.normal, box_half, basis);
			for (int i = 0; i < 3; ++i) w[i] = ht.endpos[i] - ht.normal[i] * reach;
		}
		hop::vec3<T> impact_local = gs_to_godot(w[0], w[1], w[2]);
		hop::vec3<T> ignored;
		to_world(impact_local, n_local, position, orientation, result.impact, ignored);
	}

public:
	// Contents at a Godot-space point, for tests and callers that want the raw
	// CONTENTS_* value rather than a trace.
	int contents_at_godot(const hop::vec3<T> &p) const {
		double gs[3];
		godot_to_gs(p, gs);
		return hopbsp::hull_point_contents(hulls_[0], hulls_[0].root, gs);
	}

private:
	// Set by set_depen_context; null unless the server wired them up.
	const hopbsp::owner_motion<T> *owner_motion_ = nullptr;
	hopbsp::depen_hint<T> *depen_hint_ = nullptr;
	// GoldSrc (Z-up, inches) ↔ Godot (Y-up, metres). The axis swap is its own
	// inverse and has determinant +1, so directions use the same map both ways and
	// normals need no special handling.
	hop::vec3<T> gs_to_godot(double x, double y, double z) const {
		hop::vec3<T> v;
		v.set((T)(-x * scale_), (T)(z * scale_), (T)(y * scale_));
		return v;
	}
	hop::vec3<T> gs_dir_to_godot(double x, double y, double z) const {
		hop::vec3<T> v;
		v.set((T)(-x), (T)z, (T)y);
		return v;
	}
	void godot_to_gs(const hop::vec3<T> &v, double out[3]) const {
		out[0] = -(double)v.x * inv_scale_;
		out[1] = (double)v.z * inv_scale_;
		out[2] = (double)v.y * inv_scale_;
	}

	// The hull offset in the model's axes. GoldSrc applies it in WORLD space —
	// SV_ClipMoveToEntity builds its matrix at the offset and inverse-transforms the
	// world endpoints through it, giving local + R⁻¹(mins - clip_mins).
	//
	// Unrotated it sends a standing player's 36-unit "raise the point to my centre"
	// along whichever model axis is up in the FILE. Identical on an unrotated brush;
	// on a plate authored lying down and rotated upright to close (ww_monoliths' spawn
	// gates) the raise goes sideways through the door instead, stopping the player 72
	// units off one face and putting their eye through the other.
	//
	// Only the offset rotates. The tree's own expansion stays in model space, where the
	// compiler baked it — which is why a tipped plate collides fat on its thin axis in
	// GoldSrc too.
	void rotate_offset_to_local(const hop::mat3<T> &orientation, double offset[3]) const {
		static const hop::mat3<T> identity;
		if (orientation == identity) return;
		const hop::vec3<T> w = gs_dir_to_godot(offset[0], offset[1], offset[2]);
		hop::mat3<T> Rt;
		hop::transpose(Rt, orientation);
		hop::vec3<T> l;
		hop::mul(l, Rt, w);
		// gs_dir_to_godot's axis swap is its own inverse, so the way back is the same map.
		offset[0] = -(double)l.x;
		offset[1] = (double)l.z;
		offset[2] = (double)l.y;
	}

	void to_local(const hop::vec3<T> &origin, const hop::vec3<T> &dir,
	              const hop::vec3<T> &position, const hop::mat3<T> &orientation,
	              hop::vec3<T> &lo, hop::vec3<T> &ld) const {
		static const hop::mat3<T> identity;
		hop::vec3<T> rel;
		hop::sub(rel, origin, position);
		if (orientation != identity) {
			hop::mat3<T> Rt;
			hop::transpose(Rt, orientation);
			hop::mul(lo, Rt, rel);
			hop::mul(ld, Rt, dir);
		} else {
			lo = rel;
			ld = dir;
		}
	}

	// Just the rotation half of to_world, for a report whose contact point is the query
	// point itself and so needs no round trip through the traceable's frame.
	hop::vec3<T> to_world_dir(const hop::vec3<T> &n_local, const hop::mat3<T> &orientation) const {
		static const hop::mat3<T> identity;
		if (orientation == identity)
			return n_local;
		hop::vec3<T> out;
		hop::mul(out, orientation, n_local);
		return out;
	}

	void to_world(const hop::vec3<T> &p_local, const hop::vec3<T> &n_local,
	              const hop::vec3<T> &position, const hop::mat3<T> &orientation,
	              hop::vec3<T> &p_out, hop::vec3<T> &n_out) const {
		static const hop::mat3<T> identity;
		if (orientation != identity) {
			hop::mul(p_out, orientation, p_local);
			hop::add(p_out, position);
		} else {
			hop::add(p_out, p_local, position);
		}
		n_out = to_world_dir(n_local, orientation);
	}

	// The mover's shape, expressed in this model's GoldSrc frame.
	//
	// `orientation` is the TRACEABLE's world rotation, so the mover's rotation relative
	// to the geometry is orientation^T . solid_orientation — the same conjugation
	// to_local does to the segment, applied to a basis rather than a point. Each column
	// then goes through the Y-up/Z-up axis swap, which is its own inverse and has
	// determinant +1, so it needs no special handling for a basis either.
	//
	// Gated on rotates_dynamically(): a body with no inertia never integrates an
	// orientation, so it gets the identity and every trace it makes is unchanged. That
	// gate is load-bearing beyond mere caution — an oriented mover is forced onto hull 0
	// (see trace_solid), so letting a player's capsule through here would take players
	// off the sized hulls they are built for.
	hopbsp::mover_basis<double> mover_basis_gs(hop::solid<T> *s, const hop::mat3<T> &orientation) const {
		hopbsp::mover_basis<double> b;
		if (s == nullptr || !s->rotates_dynamically()) return b;

		hop::mat3<T> Rm = s->get_orientation();
		static const hop::mat3<T> identity;
		if (orientation != identity) {
			hop::mat3<T> Rt, rel;
			hop::transpose(Rt, orientation);
			hop::mul(rel, Rt, Rm);
			Rm = rel;
		}
		// Then the COLLIDER's own turn, which is where the game's rotations actually
		// live: Godot authors a capsule along Y and a box axis-aligned, and puts the
		// attitude on the shape as local_rotation (hop_shape_data.cpp). Folded in here,
		// once, `Rm` is the mover's axes full stop and every case below reads it the
		// same way — hop/traceables/triangle_collision.h composes the same product for the same
		// reason. A shape with no turn of its own multiplies through exactly.
		if (const hop::shape<T> *only = single_centred_shape(s)) {
			hop::mat3<T> full;
			hop::mul(full, Rm, only->get_local_rotation());
			Rm = full;
		}

		// A capsule has to be carried at EVERY attitude, including square-on: traced as
		// its bounding box it is a brick, and a brick has corners a capsule does not.
		// A box square-on to the hull is exactly what the plain AABB path already
		// traces, so it stays on it and stays bit-identical.
		const bool round = single_centred_capsule(s, Rm, b) || single_centred_sphere(s, b);
		if (!round && Rm == identity) return b;

		if (!round) {
			// Half-extents along the mover's own axes. Prefer the shape's own box; fall
			// back to the local bound for anything this cannot describe exactly (a
			// compound, an off-centre shape), which is the same box the axis-aligned
			// path uses and no worse than what it had.
			if (!single_centred_box_hext(s, b.hext)) {
				hop::aa_box<T> lb = s->get_local_bound();
				b.hext[0] = 0.5 * (double)(lb.maxs.x - lb.mins.x) * inv_scale_;
				b.hext[1] = 0.5 * (double)(lb.maxs.z - lb.mins.z) * inv_scale_;
				b.hext[2] = 0.5 * (double)(lb.maxs.y - lb.mins.y) * inv_scale_;
			}
			// box_support pairs column j with hext[j], and both are indexed in GOLDSRC
			// axes — solid_box_gs already permuted the extents, so hext[1] is the
			// Godot-Z one and hext[2] the Godot-Y one. The columns take the same
			// permutation or each body axis is measured with another axis's extent: a
			// bone tipped on its edge asks how far it reaches downward and is told its
			// thickness, which is what it would have answered lying flat.
			//
			// Only the ORDER is permuted. Each column's components go through the
			// direction swap, and its sign is irrelevant — box_support takes |n.m_j|.
			static const int COL[3] = { 0, 2, 1 };  // gs x,y,z <- Godot local x,z,y
			for (int j = 0; j < 3; ++j) {
				const int c = COL[j];
				b.axis[0][j] = -(double)Rm.at(0, c);
				b.axis[1][j] = (double)Rm.at(2, c);
				b.axis[2][j] = (double)Rm.at(1, c);
			}
		}
		b.oriented = true;
		hopbsp::set_axial(b);
		return b;
	}

	// The one shape a solid is made of, if it is made of exactly one and that one sits on
	// the body's own origin. Everything the hull can carry exactly is of this form: an
	// expanded hull holds ONE symmetric offset per plane, which an off-centre shape (or a
	// second shape) has no way to be. The three cases below all start here.
	hop::shape<T> *single_centred_shape(hop::solid<T> *s, hop::shape_type want) const {
		hop::shape<T> *sh = single_centred_shape(s);
		return (sh != nullptr && sh->get_type() == want) ? sh : nullptr;
	}

	hop::shape<T> *single_centred_shape(hop::solid<T> *s) const {
		const auto &shapes = s->get_shapes();
		if (shapes.size() != 1) return nullptr;
		hop::shape<T> *sh = shapes[0].get();
		const hop::vec3<T> &lp = sh->get_local_position();
		if (!(lp.x == T {} && lp.y == T {} && lp.z == T {})) return nullptr;
		return sh;
	}

	// Half-extents of a solid that IS one centred box, in GoldSrc axis order. False for
	// anything else. The caller pairs these with Rm's columns, which carry the box's own
	// rotation, so the extents stay in the shape's frame where they are authored.
	bool single_centred_box_hext(hop::solid<T> *s, double hext[3]) const {
		hop::shape<T> *sh = single_centred_shape(s, hop::shape_type::box);
		if (sh == nullptr) return false;
		const hop::aa_box<T> &box = sh->get_box();
		hop::vec3<T> centre;
		hop::add(centre, box.mins, box.maxs);
		if (!(centre.x == T {} && centre.y == T {} && centre.z == T {})) return false;
		hext[0] = 0.5 * (double)(box.maxs.x - box.mins.x) * inv_scale_;
		hext[1] = 0.5 * (double)(box.maxs.z - box.mins.z) * inv_scale_;
		hext[2] = 0.5 * (double)(box.maxs.y - box.mins.y) * inv_scale_;
		return true;
	}

	// A solid that IS one centred sphere: no spine at all, the whole shape in `radius`.
	// A sphere is the one mover a hull can hold exactly without knowing which way it is
	// turned, so this takes no basis and cares about no rotation — every plane is pushed
	// out by the same radius. Traced as its bounding box instead (which is what it got
	// before), a ball rests on the box's corner reach: exact on a level floor, and a
	// whole 58% of its radius high on a 45-degree slope.
	bool single_centred_sphere(hop::solid<T> *s, hopbsp::mover_basis<double> &b) const {
		hop::shape<T> *sh = single_centred_shape(s, hop::shape_type::sphere);
		if (sh == nullptr) return false;
		const hop::sphere<T> &sp = sh->get_sphere();
		if (!(sp.origin.x == T {} && sp.origin.y == T {} && sp.origin.z == T {})) return false;
		if (sp.radius <= T {}) return false;
		// No axes and no extents to write: mover_basis is born with the identity and
		// zeroes, and a ball is the same reach whichever way it is turned.
		b.radius = (double)sp.radius * inv_scale_;
		return true;
	}

	// A solid that IS one centred capsule, laid into the basis: spine in column 0,
	// the other two extents zero, roundness in `radius`.
	//
	// The spine goes into a FIXED column whichever local axis it was authored along.
	// Godot builds capsules along Y and this file's own tests along X, and reading the
	// spine out of a fixed local slot gives one of them a zero-length spine — the
	// contact then lands under the centre, the lever arm vanishes, and a gib stands
	// exactly as it did before while the other axis's test passes.
	bool single_centred_capsule(hop::solid<T> *s, const hop::mat3<T> &Rm,
	                            hopbsp::mover_basis<double> &b) const {
		hop::shape<T> *sh = single_centred_shape(s, hop::shape_type::capsule);
		if (sh == nullptr) return false;
		const hop::capsule<T> &c = sh->get_capsule();
		hop::vec3<T> spine_half(c.direction);
		hop::mul(spine_half, hop::scalar_traits<T>::half());
		hop::vec3<T> centre;
		hop::add(centre, c.origin, spine_half);
		if (!(centre.x == T {} && centre.y == T {} && centre.z == T {})) return false;

		hop::vec3<T> spine_w;
		hop::mul(spine_w, Rm, spine_half);
		const double len = std::sqrt((double)spine_w.x * (double)spine_w.x +
		                             (double)spine_w.y * (double)spine_w.y +
		                             (double)spine_w.z * (double)spine_w.z);
		if (len <= 0) return false;  // a sphere in capsule clothing: no spine to lay
		b.axis[0][0] = -(double)spine_w.x / len;
		b.axis[1][0] = (double)spine_w.z / len;
		b.axis[2][0] = (double)spine_w.y / len;
		b.hext[0] = len * inv_scale_;
		for (int j = 1; j < 3; ++j) {
			b.hext[j] = 0;
			for (int i = 0; i < 3; ++i) b.axis[i][j] = (i == j) ? 1.0 : 0.0;
		}
		b.radius = (double)c.radius * inv_scale_;
		return true;
	}

	// The mover's own box, in GoldSrc units. hop maintains this union for us and
	// folds in each shape's local position/rotation, which a hand-rolled loop over
	// the intrinsic shape bounds would miss — and the box is what picks the hull.
	void solid_box_gs(hop::solid<T> *s, double mins[3], double maxs[3]) const {
		hop::aa_box<T> box;
		if (s != nullptr) box = s->get_local_bound();
		else { box.mins.set(T {}, T {}, T {}); box.maxs.set(T {}, T {}, T {}); }
		// Axis swap maps godot X to -gs X, so the box ends swap on that axis.
		double lo[3], hi[3];
		lo[0] = -(double)box.maxs.x * inv_scale_; hi[0] = -(double)box.mins.x * inv_scale_;
		lo[1] = (double)box.mins.z * inv_scale_;  hi[1] = (double)box.maxs.z * inv_scale_;
		lo[2] = (double)box.mins.y * inv_scale_;  hi[2] = (double)box.maxs.y * inv_scale_;
		for (int i = 0; i < 3; ++i) { mins[i] = lo[i]; maxs[i] = hi[i]; }
	}

	// The surfaces the six axis probes reach from `f` (see nearest_surface), one per
	// normal, the deepest of each, appended to out[0..n) as static overlaps; one with
	// out[0]'s normal is out[0]'s own. With no out[0], the deepest leads. Returns the
	// new count.
	int add_surfaces(hop::collision<T> out[], int n, int max_out, const probe_frame &f, const hop::vec3<T> &origin,
	                 const hop::vec3<T> &position, const hop::mat3<T> &orientation) const {
		static const double axes[6][3] = {
			{ 1, 0, 0 }, { -1, 0, 0 }, { 0, 1, 0 }, { 0, -1, 0 }, { 0, 0, 1 }, { 0, 0, -1 }
		};
		const double same_surface = 0.95;
		struct found { double n[3]; double depth; };
		found hits[6];
		int nh = 0;
		const hopbsp::hull<double> &h = hulls_[f.hull];
		double wh[3];
		hopbsp::box_world_half(f.half, f.basis, wh);
		for (int ai = 0; ai < 6; ++ai) {
			const double limit = wh[ai / 2] + f.margin_gs;
			double t_n[3];
			const double gap = surface_gap(h, f.start, axes[ai], limit, t_n);
			if (gap < 0 || limit - gap <= 0) continue;
			int k = 0;
			while (k < nh && t_n[0] * hits[k].n[0] + t_n[1] * hits[k].n[1] + t_n[2] * hits[k].n[2] <= same_surface) ++k;
			if (k == nh) {
				hits[nh].n[0] = t_n[0]; hits[nh].n[1] = t_n[1]; hits[nh].n[2] = t_n[2];
				hits[nh++].depth = limit - gap;
			} else if (limit - gap > hits[k].depth) {
				hits[k].depth = limit - gap;
			}
		}
		const int had = n;
		for (int k = 0; k < nh && n < max_out; ++k) {
			hop::collision<T> c;
			c.time = T {};
			c.depth = (T)(hits[k].depth * scale_);
			hop::vec3<T> n_local = gs_dir_to_godot(hits[k].n[0], hits[k].n[1], hits[k].n[2]);
			hop::vec3<T> p_local = gs_to_godot(f.start[0] - f.offset[0], f.start[1] - f.offset[1], f.start[2] - f.offset[2]);
			to_world(p_local, n_local, position, orientation, c.point, c.normal);
			c.point = origin;
			c.impact = c.point;
			if (f.basis.oriented) {
				double sp[3];
				hopbsp::box_support_point(hits[k].n, f.half, f.basis, sp);
				hop::vec3<T> impact_local = gs_to_godot(f.start[0] + sp[0], f.start[1] + sp[1], f.start[2] + sp[2]);
				hop::vec3<T> ignored;
				to_world(impact_local, n_local, position, orientation, c.impact, ignored);
			}
			if (had > 0 && hop::dot(c.normal, out[0].normal) > (T)same_surface) continue;
			out[n++] = c;
		}
		for (int k = 1; had == 0 && k < n; ++k)
			if (out[k].depth > out[0].depth) std::swap(out[0], out[k]);
		return n;
	}

	// Deepest blocking surface the mover's box reaches, by six axis probes: on each
	// axis it looks out `half` (the box's own reach that way) plus `margin`, and
	// reports how far past the surface that reaches. Only used for the speculative
	// (touching, not penetrating) contact case.
	//
	// Per-axis rather than one radius because the box need not be a cube — a 24x24x40
	// corpse capsule reaches 20 units down and 12 sideways, and measuring the floor
	// with the sideways number is what left it resting inside the floor.
	bool nearest_surface(const hopbsp::hull<double> &h, const double p[3], double margin,
	                     const double half[3], const hopbsp::mover_basis<double> &basis,
	                     double n[3], double &depth) const {
		static const double axes[6][3] = {
			{ 1, 0, 0 }, { -1, 0, 0 }, { 0, 1, 0 }, { 0, -1, 0 }, { 0, 0, 1 }, { 0, 0, -1 }
		};
		// The probes run along the HULL's axes, so what bounds each one is the turned
		// box's reach that way, not its own half-extent on a local axis.
		double wh[3];
		hopbsp::box_world_half(half, basis, wh);
		bool found = false;
		depth = 0.0;
		for (int ai = 0; ai < 6; ++ai) {
			const double limit = wh[ai / 2] + margin;
			if (limit <= 0) continue;
			double t_n[3];
			const double gap = surface_gap(h, p, axes[ai], limit, t_n);
			if (gap < 0) continue;
			const double d = limit - gap;  // how far past the surface the box reaches
			if (d > depth) {
				depth = d;
				n[0] = t_n[0]; n[1] = t_n[1]; n[2] = t_n[2];
				found = true;
			}
		}
		return found;
	}

	// Distance from `p` to the first blocking surface along `dir`, or -1 if none
	// within `limit`. `dir` is a unit GoldSrc-space direction; `out_n`, when given,
	// receives the surface normal.
	double surface_gap(const hopbsp::hull<double> &h, const double p[3], const double dir[3],
	                   double limit, double *out_n = nullptr) const {
		const double e[3] = { p[0] + dir[0] * limit, p[1] + dir[1] * limit, p[2] + dir[2] * limit };
		hopbsp::hull_trace<double> t = hopbsp::hull_sweep(h, p, e, blocking_);
		if (!t.hit && t.allsolid) {
			// `p` is exactly ON this surface. The hull walk calls a start that sits on
			// a plane solid and gives up with no surface at all, so the one contact a
			// resting mover definitely has — the floor under it — was the one contact
			// this probe could not see. Nothing then reported the mover as resting, so
			// nothing lifted it off the plane, and on ww_golem it sat on the seam where
			// the cockpit's rear wall meets its deck: inside neither, blocked by
			// neither, and out the back.
			//
			// Same remedy as the swept path: back off a hair along the probe and ask
			// again, which puts the start strictly outside and returns the real plane.
			// The distance is zero by construction — we started on it.
			t = hopbsp::hull_sweep_off_surface(h, p, e, blocking_);
		}
		if (!t.hit) return -1.0;
		if (out_n) { out_n[0] = t.normal[0]; out_n[1] = t.normal[1]; out_n[2] = t.normal[2]; }
		return t.fraction * limit;
	}

	std::shared_ptr<hopbsp::map_data> map_;  // keeps the shared bytes alive
	hop_bsp::BlobView view_;
	const hop_bsp::BSPModel *model_ = nullptr;
	hopbsp::hull<double> hulls_[4];
	hop::aa_box<T> bound_;
	int blocking_ = hopbsp::BLOCK_SOLID;
	double scale_ = 1.0;
	double inv_scale_ = 1.0;
};
