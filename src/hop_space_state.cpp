#include "hop_space_state.h"
#include "hop_physics_server.h"
#include "hop_body_data.h"
#include "hop_area_data.h"
#include "hop_shape_data.h"
#include "hop_conversions.h"

#include <godot_cpp/classes/object.hpp>
#include <godot_cpp/variant/utility_functions.hpp>
#include <godot_cpp/godot.hpp>


// A temporary solid carrying the caller's query shape, posed from a Godot shape
// transform. The split is the same one bodies and areas use — scale baked into the
// geometry, rotation onto the solid — and having it in one place is what keeps a new
// query entry point from being rotation-blind by default (all four of them had to be
// fixed by hand once already). Null when the shape can't be built.
//
// The solid is the shape's cached one (HopShapeData::query_solid), so everything a
// caller may set on it is reset here.
static std::shared_ptr<hop::solid<hop_scalar>> make_query_solid(HopShapeData *sd,
                                                                const Transform3D &p_transform) {
	Transform3D scale = scale_only_xform(p_transform.basis);
	if (!sd->query_solid || !sd->query_scale.is_equal_approx(scale.basis)) {
		sd->query_solid.reset();
		auto hs = sd->make_hop_shape(scale);
		if (!hs) return nullptr;
		auto s = std::make_shared<hop::solid<hop_scalar>>();
		s->set_infinite_mass();
		s->add_shape(hs);
		sd->query_solid = s;
		sd->query_scale = scale.basis;
	}
	auto &s = sd->query_solid;
	s->set_position(to_hop(p_transform.origin));
	s->set_orientation(to_hop_orientation(p_transform.basis));
	s->set_collision_scope(0);
	s->set_collide_with_scope(-1);
	s->set_collision_filter(nullptr);
	return s;
}

// Find areas in `space` overlapping `query_box` (broadphase) whose collision_layer
// matches `mask`, confirm with overlaps(area_solid), and record one result per
// overlapping area (capped at max_results); returns the updated count.  Shared by
// _intersect_point and _intersect_shape.  Uses the space's dedicated area_bvh, so
// far-away areas are pruned in O(log n) and there are no per-query shape rebuilds
// (area solids are built once; see HopPhysicsServer::rebuild_area_shapes).
template <typename Overlaps, typename Excluded>
static int collect_overlapping_areas(HopSpaceData *space, const hop::aa_box<hop_scalar> &query_box,
                                     uint32_t mask, PhysicsServer3DExtensionShapeResult *results,
                                     int count, int max_results, Overlaps overlaps, Excluded excluded) {
	auto &cand = space->size_for_areas(space->query_area_buffer);
	int n = space->area_bvh.find_solids_in_aa_box(query_box, cand.data(), (int)cand.size(), (int)mask);
	for (int i = 0; i < n && count < max_results; i++) {
		HopAreaData *area = static_cast<HopAreaData *>(cand[i]->get_user_data());
		if (!area) continue;
		if (!(mask & area->collision_layer)) continue;
		if (excluded(area->self_rid)) continue;

		// Narrow-phase confirm; only then resolve the collider (two engine calls).
		if (!overlaps(cand[i])) continue;

		// Skip the area if its backing node is gone, so a query never reports a hit
		// whose collider is dead (callers deref result.collider, e.g. ladder
		// detection's hits[0].collider.get_parent()).  get_collider_safe returns
		// the raw engine object pointer the result struct requires.
		uint64_t oid = area->object_instance_id;
		if (!UtilityFunctions::is_instance_id_valid((int64_t)oid)) continue;
		Object *collider = get_collider_safe(oid);
		if (!collider) continue;

		if (results) {
			results[count].rid = area->self_rid;
			results[count].collider_id = ObjectID(oid);
			results[count].collider = collider;
			results[count].shape = 0;
		}
		count++;
	}
	return count;
}

// Godot reports a face only for a ConcavePolygonShape3D hit: the trimesh's triangle,
// which it names as user_id. A body holding any other shape can't say which was hit, and
// a BSP hull carrier traces its tree, not its trimesh.
static int32_t face_index_of(HopPhysicsServer *p_server, hop::solid<hop_scalar> *p_hit,
                             const hop::collision<hop_scalar> &p_col) {
	HopBodyData *body = static_cast<HopBodyData *>(p_hit->get_user_data());
	if (!p_server || !body || body->shapes.empty() || body->bsp_checked == 2) return -1;
	for (const auto &entry : body->shapes) {
		HopShapeData *sd = p_server->shape_owner.get_or_null(entry.shape_rid);
		if (!sd || sd->type != PhysicsServer3D::SHAPE_CONCAVE_POLYGON) return -1;
	}
	return static_cast<int32_t>(p_col.user_id);
}

bool HopDirectSpaceState::_intersect_ray(const Vector3 &p_from, const Vector3 &p_to, uint32_t p_collision_mask, bool p_collide_with_bodies, bool p_collide_with_areas, bool p_hit_from_inside, bool p_hit_back_faces, bool p_pick_ray, PhysicsServer3DExtensionRayResult *p_result) {
	if (!space || (!p_collide_with_bodies && !p_collide_with_areas)) return false;

	hop::segment<hop_scalar> seg;
	seg.set_start_end(to_hop(p_from), to_hop(p_to));

	hop::vec3<hop_scalar> ep;
	seg.get_end_point(ep);
	hop::aa_box<hop_scalar> total;
	total.set(seg.origin, seg.origin);
	total.merge(ep);

	hop::collision<hop_scalar> result;
	result.reset();

	hop::trace_query query = mask_query(p_collision_mask);
	query.cull_back_faces = !p_hit_back_faces;

	if (p_collide_with_bodies) {
		auto &candidates = space->size_for_bodies(space->query_body_buffer);
		int count = space->simulator->find_solids_in_aa_box(total, candidates.data(), (int)candidates.size(),
			(int)p_collision_mask);

		const auto & sim_config = space->simulator->get_config();
		for (int i = 0; i < count; ++i) {
			hop::solid<hop_scalar> *s = candidates[i];
			if (!s || !(s->get_collision_scope() & p_collision_mask)) continue;

			HopBodyData *body = static_cast<HopBodyData *>(s->get_user_data());
			if (body && is_body_excluded_from_query(body->self_rid)) continue;

			// Declared per candidate rather than hoisted and part-reset: restoring only
			// `time` left started_inside set from whichever earlier solid the segment
			// began inside, so a later body's contact at t == 0 read as that caller's.
			hop::collision<hop_scalar> col;
			space->simulator->test_segment(col, seg, s, query);
			// A ray starting inside this solid only counts when hit_from_inside is set. Skip the
			// SOLID, not the query: merged in, its t<=0 wins as the nearest hit, and the tail guard
			// below then throws the whole ray away — losing a legitimate farther hit. That is what
			// killed +use on a listen host, where the ray starts inside the presser's own
			// server-side puppet (co-located with the local player and not in the exclude list):
			// every use press came back empty, so no dragon, door or button could be triggered.
			// Same rule the area loop below already applies.
			//
			// What is skipped is a report whose CONTACT is the start overlap — `started_inside`
			// says the segment began buried, and a zero time says this report is about that
			// rather than about something crossed later. Inferring it from the time alone also
			// caught an ordinary contact at fraction zero, which is a different thing.
			if (!p_hit_from_inside && col.is_start_overlap()) continue;
			hop::merge_collision(result, col, sim_config.epsilon, sim_config.average_normals);
		}
	}

	// Areas live only in the space's area_bvh — the simulator never sees them, so
	// the body sweep above can never report one. Trace the same segment against the
	// area candidates and keep whichever hit is nearer. Without this a raycast with
	// collide_with_areas passed straight through per-bone hitbox Area3Ds (hitscan
	// excludes the player capsules and relies on those volumes), so spotbolt and
	// lightningbolt went through enemies.
	HopAreaData *hit_area = nullptr;
	if (p_collide_with_areas) {
		auto &cand = space->size_for_areas(space->query_area_buffer);
		int n = space->area_bvh.find_solids_in_aa_box(total, cand.data(), (int)cand.size(),
			(int)p_collision_mask);
		for (int i = 0; i < n; ++i) {
			HopAreaData *area = static_cast<HopAreaData *>(cand[i]->get_user_data());
			if (!area) continue;
			if (!(p_collision_mask & area->collision_layer)) continue;
			if (is_body_excluded_from_query(area->self_rid)) continue;

			hop::collision<hop_scalar> col;
			space->simulator->test_segment(col, seg, cand[i], query);
			float t = to_godot_float(col.time);
			if (t >= to_godot_float(result.time)) continue;
			// A ray starting inside an area only counts when hit_from_inside is set;
			// skip it rather than the whole query so a farther hit still reports.
			if (!p_hit_from_inside && col.is_start_overlap()) continue;
			if (!UtilityFunctions::is_instance_id_valid((int64_t)area->object_instance_id)) continue;
			if (!get_collider_safe(area->object_instance_id)) continue;

			result.set(col);
			hit_area = area;
		}
	}

	if (to_godot_float(result.time) >= 1.0f) return false;
	if (!p_hit_from_inside && result.is_start_overlap()) return false;

	if (p_result) {
		p_result->position = to_godot(result.point);
		p_result->normal = to_godot(result.normal);
		p_result->face_index = -1;
		p_result->shape = 0;

		if (hit_area) {
			p_result->rid = hit_area->self_rid;
			p_result->collider_id = ObjectID(hit_area->object_instance_id);
			p_result->collider = get_collider_safe(hit_area->object_instance_id);
			return true;
		}

		// The hit solid is recorded in result.collider (test_segment sets it per
		// traced solid); result.collidee is null on the segment/trimesh path. Read
		// collider, falling back to collidee. Without this a raycast against
		// worldspawn (a trimesh traceable) reported a null collider, so impact
		// decals — which gate on `ray.result.collider is StaticBody3D` — never placed.
		hop::solid<hop_scalar> *hit = result.collider ? result.collider : result.collidee;
		if (hit) {
			p_result->face_index = face_index_of(server, hit, result);
			HopBodyData *hit_body = static_cast<HopBodyData *>(hit->get_user_data());
			if (hit_body) {
				p_result->rid = hit_body->self_rid;
				p_result->collider_id = ObjectID(hit_body->object_instance_id);
				p_result->collider = get_collider_safe(hit_body->object_instance_id);
			}
		}
	}
	return true;
}

int32_t HopDirectSpaceState::_intersect_point(const Vector3 &p_position, uint32_t p_collision_mask, bool p_collide_with_bodies, bool p_collide_with_areas, PhysicsServer3DExtensionShapeResult *p_results, int32_t p_max_results) {
	if (!space || p_max_results <= 0) return 0;
	if (!p_collide_with_bodies && !p_collide_with_areas) return 0;

	auto hp = to_hop(p_position);
	auto eps = to_hop_scalar(0.001f);
	hop::aa_box<hop_scalar> box(
		hop::vec3<hop_scalar>(hp.x - eps, hp.y - eps, hp.z - eps),
		hop::vec3<hop_scalar>(hp.x + eps, hp.y + eps, hp.z + eps)
	);

	int result_count = 0;

	if (p_collide_with_bodies) {
		// Sized to the whole space, not p_max_results: the broadphase returns statics and
		// dynamics alike and the mask filter below rejects most of them, so a buffer scaled
		// to the *output* cap would drop matching bodies before they were ever tested.
		auto &found = space->size_for_bodies(space->query_body_buffer);
		int count = space->simulator->find_solids_in_aa_box(box, found.data(), (int)found.size(),
			(int)p_collision_mask);

		hop::segment<hop_scalar> seg;
		seg.set_start_end(hp, hp);

		for (int i = 0; i < count && result_count < p_max_results; i++) {
			hop::solid<hop_scalar> *s = found[i];
			if (!s || !(s->get_collision_scope() & p_collision_mask)) continue;

			HopBodyData *body = static_cast<HopBodyData *>(s->get_user_data());
			if (!body || is_body_excluded_from_query(body->self_rid)) continue;

			hop::collision<hop_scalar> col;   // fresh per body: its member initialisers are
			                                  // exactly reset(), and a reused one keeps
			                                  // started_inside from the previous solid
			space->simulator->trace_segment(col, seg, mask_query(s->get_collision_scope()));
			// Asks the question directly rather than reading it out of a fraction. Not a
			// behaviour change: a zero-length segment cannot cross anything, so `time < 1`
			// already meant exactly "inside" here. It says what it means instead.
			if (!col.started_inside) continue;

			if (p_results) {
				p_results[result_count].rid = body->self_rid;
				p_results[result_count].collider_id = ObjectID(body->object_instance_id);
				p_results[result_count].collider = get_collider_safe(body->object_instance_id);
				p_results[result_count].shape = 0;
			}
			result_count++;
		}
	}

	if (p_collide_with_areas && server && result_count < p_max_results) {
		// Narrow-phase confirm using hop's native point-query form: a zero-length
		// segment at the point.  test_segment dispatches per shape type (box/sphere/
		// capsule/convex_solid/traceable) and sets `started_inside` when the point is
		// inside — no AABB assumptions, unlike a bounding-box containment test which
		// false-positives on thin or concave brushes (e.g. shallow water, whose bounding
		// box towers over the actual surface).  This is the branch the game's own point
		// queries use: water, ladders and hurt volumes are all Area3Ds.
		hop::segment<hop_scalar> zseg;
		zseg.set_start_end(hp, hp);

		result_count = collect_overlapping_areas(space, box, p_collision_mask, p_results, result_count, p_max_results,
			[&](hop::solid<hop_scalar> *area_solid) -> bool {
				hop::collision<hop_scalar> col;
				space->simulator->test_segment(col, zseg, area_solid);
				return col.started_inside;
			},
			[&](const RID &rid) -> bool { return is_body_excluded_from_query(rid); });
	}

	return result_count;
}

int32_t HopDirectSpaceState::_intersect_shape(const RID &p_shape_rid, const Transform3D &p_transform, const Vector3 &p_motion, float p_margin, uint32_t p_collision_mask, bool p_collide_with_bodies, bool p_collide_with_areas, PhysicsServer3DExtensionShapeResult *p_results, int32_t p_max_results) {
	if (!space || !server || p_max_results <= 0) return 0;
	if (!p_collide_with_bodies && !p_collide_with_areas) return 0;

	HopShapeData *sd = server->shape_owner.get_or_null(p_shape_rid);
	if (!sd) return 0;

	// Separation ray: fire a segment rather than sweeping a solid shape.
	// The ray fires along p_motion if given, otherwise straight down by the ray's length.
	if (sd->type == PhysicsServer3D::SHAPE_SEPARATION_RAY) {
		Dictionary ray_data = sd->data;
		float length = ray_data.get("length", 1.0f);
		Vector3 dir = p_motion.length_squared() > 0.0f ? p_motion : Vector3(0.0f, -length, 0.0f);

		hop::segment<hop_scalar> seg;
		seg.set_start_end(to_hop(p_transform.origin), to_hop(p_transform.origin + dir));

		hop::collision<hop_scalar> result;
		space->simulator->trace_segment(result, seg, mask_query(p_collision_mask));

		if (to_godot_float(result.time) >= 1.0f) return 0;

		if (p_results) {
			if (result.collidee) {
				HopBodyData *hit = static_cast<HopBodyData *>(result.collidee->get_user_data());
				if (hit) {
					p_results[0].rid = hit->self_rid;
					p_results[0].collider_id = ObjectID(hit->object_instance_id);
					p_results[0].collider = get_collider_safe(hit->object_instance_id);
					p_results[0].shape = 0;
				}
			}
		}
		return 1;
	}

	auto pos = to_hop(p_transform.origin);
	int result_count = 0;

	// --- Bodies ---
	if (p_collide_with_bodies) {
		auto temp_solid = make_query_solid(sd, p_transform);
		if (temp_solid) {
			// The caller's exclude list is what keeps a query from hitting the body
			// that issued it — e.g. can_uncrouch() excludes the player's own capsule,
			// which would otherwise always register as an overlap. It reaches an
			// extension through is_body_excluded_from_query(), not through the
			// arguments, which is easy to miss: filtering to STATIC bodies instead
			// happens to hide the querying body too, and silently hides every
			// kinematic brush entity with it (moving golem limbs, doors, platforms),
			// none of which Godot Physics omits.
			temp_solid->set_collide_with_scope(p_collision_mask);
			temp_solid->set_collision_filter([this](hop::solid<hop_scalar> *other) -> bool {
				auto *body = static_cast<HopBodyData *>(other->get_user_data());
				return !body || !is_body_excluded_from_query(body->self_rid);
			});

			space->simulator->add_solid(temp_solid);

			// Perform a narrow-phase overlap test via a zero-direction sweep.
			// All hop primitives return t=0 when the solid's origin is already inside
			// (aa_box/sphere/capsule via test_inside; trimesh via the static overlap
			// path in hop::trimesh_traceable::trace_solid).
			hop::segment<hop_scalar> seg;
			seg.set_start_end(pos, pos);

			hop::collision<hop_scalar> result;
			space->simulator->trace_solid(result, temp_solid.get(), seg, mask_query(p_collision_mask));

			space->simulator->remove_solid(temp_solid);

			if (to_godot_float(result.time) < 1.0f && result_count < p_max_results) {
				// At least one static solid overlaps the test shape.
				if (p_results) {
					p_results[result_count].rid = RID();
					p_results[result_count].collider_id = ObjectID();
					p_results[result_count].collider = nullptr;
					p_results[result_count].shape = 0;
					// The swept-query path records the hit partner in `collider` and
					// leaves `collidee` null (same convention _body_test_motion reads),
					// so check both — reading only collidee handed script callers a hit
					// whose .collider was null. Still null for trimesh hits, where hop
					// reports no partner solid at all.
					hop::solid<hop_scalar> *partner = result.collider;
					if (!partner || partner == temp_solid.get()) partner = result.collidee;
					if (partner && partner != temp_solid.get()) {
						HopBodyData *hit = static_cast<HopBodyData *>(partner->get_user_data());
						if (hit) {
							p_results[result_count].rid = hit->self_rid;
							p_results[result_count].collider_id = ObjectID(hit->object_instance_id);
							p_results[result_count].collider = get_collider_safe(hit->object_instance_id);
						}
					}
				}
				result_count++;
			}
		}
	}

	// --- Areas ---
	// Water / ladder volumes are Area3D, each backed by a persistent sensor solid
	// (built once).  Test the query shape against each candidate area's solid with
	// the narrow phase — no per-query geometry rebuilds.  The player probes these
	// with collide_with_areas = true, collide_with_bodies = false.
	if (p_collide_with_areas && result_count < p_max_results) {
		auto query_solid = make_query_solid(sd, p_transform);
		if (query_solid) {
			hop::segment<hop_scalar> zseg;
			zseg.set_start_end(pos, pos);

			hop::aa_box<hop_scalar> query_box = query_solid->get_world_bound();
			result_count = collect_overlapping_areas(space, query_box, p_collision_mask, p_results, result_count, p_max_results,
				[&](hop::solid<hop_scalar> *area_solid) -> bool {
					hop::collision<hop_scalar> col;
					space->simulator->test_solid(col, query_solid.get(), zseg, area_solid);
					return to_godot_float(col.time) < 1.0f;
				},
				[&](const RID &rid) -> bool { return is_body_excluded_from_query(rid); });
		}
	}

	return result_count;
}

bool HopDirectSpaceState::_cast_motion(const RID &p_shape_rid, const Transform3D &p_transform, const Vector3 &p_motion, float p_margin, uint32_t p_collision_mask, bool p_collide_with_bodies, bool p_collide_with_areas, float *p_closest_safe, float *p_closest_unsafe, PhysicsServer3DExtensionShapeRestInfo *p_info) {
	if (!space || !server) return false;

	HopShapeData *sd = server->shape_owner.get_or_null(p_shape_rid);
	if (!sd) return false;

	// Separation ray: fire a segment rather than sweeping a solid shape.
	// The ray fires along p_motion if given, otherwise straight down by the ray's length.
	if (sd->type == PhysicsServer3D::SHAPE_SEPARATION_RAY) {
		Dictionary ray_data = sd->data;
		float length = ray_data.get("length", 1.0f);
		Vector3 dir = p_motion.length_squared() > 0.0f ? p_motion : Vector3(0.0f, -length, 0.0f);

		hop::segment<hop_scalar> seg;
		seg.set_start_end(to_hop(p_transform.origin), to_hop(p_transform.origin + dir));

		hop::vec3<hop_scalar> ep;
		seg.get_end_point(ep);
		hop::aa_box<hop_scalar> total;
		total.set(seg.origin, seg.origin);
		total.merge(ep);

		auto &candidates = space->size_for_bodies(space->query_body_buffer);
		int count = space->simulator->find_solids_in_aa_box(total, candidates.data(), (int)candidates.size(),
			(int)p_collision_mask);

		hop::collision<hop_scalar> result;
		result.reset();

		const auto & sim_config = space->simulator->get_config();
		for (int i = 0; i < count; ++i) {
			hop::solid<hop_scalar> *s = candidates[i];
			if (!s || !(s->get_collision_scope() & p_collision_mask)) continue;

			HopBodyData *body = static_cast<HopBodyData *>(s->get_user_data());
			if (body && is_body_excluded_from_query(body->self_rid)) continue;

			// Per candidate, not hoisted and part-reset -- see the ray loop above.
			hop::collision<hop_scalar> col;
			space->simulator->test_segment(col, seg, s, mask_query(p_collision_mask));
			hop::merge_collision(result, col, sim_config.epsilon, sim_config.average_normals);
		}

		float time_f = to_godot_float(result.time);
		if (p_closest_safe) *p_closest_safe = time_f;
		if (p_closest_unsafe) *p_closest_unsafe = time_f;

		if (time_f < 1.0f && p_info) {
			p_info->point = to_godot(result.point);
			p_info->normal = to_godot(result.normal);
			p_info->shape = 0;
			hop::solid<hop_scalar> *hit = result.collider ? result.collider : result.collidee;
			if (hit) {
				HopBodyData *hit_body = static_cast<HopBodyData *>(hit->get_user_data());
				if (hit_body) {
					p_info->rid = hit_body->self_rid;
					p_info->collider_id = ObjectID(hit_body->object_instance_id);
					p_info->linear_velocity = hit_body->linear_velocity;
				}
			}
		}
		return time_f < 1.0f;
	}

	auto temp_solid = make_query_solid(sd, p_transform);
	if (!temp_solid) return false;
	temp_solid->set_collide_with_scope(p_collision_mask);
	temp_solid->set_collision_filter([this](hop::solid<hop_scalar> *other) -> bool {
		auto *body = static_cast<HopBodyData *>(other->get_user_data());
		return !body || !is_body_excluded_from_query(body->self_rid);
	});

	hop::segment<hop_scalar> seg;
	seg.set_start_end(to_hop(p_transform.origin), to_hop(p_transform.origin + p_motion));

	hop::collision<hop_scalar> result;
	result.reset();

	if (p_collide_with_bodies) {
		space->simulator->add_solid(temp_solid);
		space->simulator->trace_solid(result, temp_solid.get(), seg, mask_query(p_collision_mask));
		space->simulator->remove_solid(temp_solid);
	}

	// Sweep the same shape against the area sensors (simulator-invisible, see
	// _intersect_ray) and keep the earlier of the two contacts.  hitscan's fattened
	// corridor sweep runs through here, so without it a bolt's sphere cast never
	// saw a per-bone hitbox Area3D.
	HopAreaData *hit_area = nullptr;
	if (p_collide_with_areas) {
		hop::aa_box<hop_scalar> swept = temp_solid->get_world_bound();
		hop::aa_box<hop_scalar> moved;
		add(moved, swept, to_hop(p_motion));
		swept.merge(moved);

		auto &cand = space->size_for_areas(space->query_area_buffer);
		int n = space->area_bvh.find_solids_in_aa_box(swept, cand.data(), (int)cand.size(),
			(int)p_collision_mask);
		for (int i = 0; i < n; ++i) {
			HopAreaData *area = static_cast<HopAreaData *>(cand[i]->get_user_data());
			if (!area) continue;
			if (!(p_collision_mask & area->collision_layer)) continue;
			if (is_body_excluded_from_query(area->self_rid)) continue;

			hop::collision<hop_scalar> col;
			// With a margin: hop::test_solid itself, the simulator's own wrapper takes none.
			const auto &cfg = space->simulator->get_config();
			hop::test_solid(col, temp_solid.get(), seg, cand[i], cfg.epsilon, to_hop_scalar(p_margin),
					cfg.accurate_narrowphase);
			if (to_godot_float(col.time) >= to_godot_float(result.time)) continue;
			if (!UtilityFunctions::is_instance_id_valid((int64_t)area->object_instance_id)) continue;

			result.set(col);
			hit_area = area;
		}
	}

	float time_f = to_godot_float(result.time);
	if (p_closest_safe) *p_closest_safe = time_f;
	// hop reports a single first-contact time. Nudge the unsafe fraction just past
	// it so a caller that re-probes at closest_unsafe (the GoldSrc-style hitscan
	// corridor does) lands inside the contact instead of exactly on its surface.
	if (p_closest_unsafe) *p_closest_unsafe = MIN(time_f + 0.001f, 1.0f);

	if (time_f < 1.0f && p_info) {
		// Where the swept shape TOUCHES, not where its centre ended up: col.impact is
		// the contact point on the shape's surface. (The separation-ray branch above
		// keeps result.point — a segment trace has no Minkowski expansion, so hop sets
		// impact == point there and the two are the same thing.)
		p_info->point = to_godot(result.impact);
		p_info->normal = to_godot(result.normal);
		p_info->shape = 0;
		if (hit_area) {
			p_info->rid = hit_area->self_rid;
			p_info->collider_id = ObjectID(hit_area->object_instance_id);
			p_info->linear_velocity = Vector3();
		} else if (result.collidee) {
			HopBodyData *hit = static_cast<HopBodyData *>(result.collidee->get_user_data());
			if (hit) {
				p_info->rid = hit->self_rid;
				p_info->collider_id = ObjectID(hit->object_instance_id);
				p_info->linear_velocity = hit->linear_velocity;
			}
		}
	}

	// Godot's contract: true means "the query ran", not "something was hit" — a
	// miss is [1, 1]. Returning false here handed GDScript an EMPTY array on every
	// call (p_info is null from script), so cast_motion looked like a no-op: the
	// hitscan corridor never ran, the VR head probe never clamped, and the bot
	// baker's _sweep_clear read every edge as blocked.
	return true;
}

// Shared walk behind _collide_shape and _rest_info: pose a temporary solid from the
// caller's shape + transform, then narrow-phase it against every body and area its
// bound reaches, handing each overlap to `report`.
//
// hop returns ONE contact per solid pair (point, normal, depth), not a manifold, so
// both callers see one contact per overlapping collider rather than a full contact
// set. That is what the swept narrow phase computes and what everything else in this
// wrapper already consumes; a real manifold would have to come from hop.
//
// That single contact is folded with intra_merge::deepest, NOT the solver's default
// average. When several shapes of one collider overlap the query at once, averaging
// their normals reports a direction belonging to no surface: a character standing on
// a compound brush's floor while its wall overlaps got normalize((0,1,0)+(0,0,1)) —
// a 45° normal that reads as neither floor nor wall, and that did not change when the
// wall became the deeper overlap. Callers resolve a position against this contact and
// classify it by its normal, so it has to describe one real surface. `deepest` gives
// them the genuinely deepest shape, which also matches what Godot Physics reports.
template <typename Report>
bool HopDirectSpaceState::for_each_overlap(const RID &p_shape_rid, const Transform3D &p_transform,
                                           float p_margin, uint32_t p_collision_mask,
                                           bool p_collide_with_bodies, bool p_collide_with_areas,
                                           Report report) {
	if (!space || !server) return false;
	if (!p_collide_with_bodies && !p_collide_with_areas) return false;

	HopShapeData *sd = server->shape_owner.get_or_null(p_shape_rid);
	if (!sd) return false;

	auto query_solid = make_query_solid(sd, p_transform);
	if (!query_solid) return false;

	hop::segment<hop_scalar> zseg;
	zseg.set_start_end(query_solid->get_position(), query_solid->get_position());
	hop::aa_box<hop_scalar> query_box = query_solid->get_world_bound();
	const hop_scalar margin = to_hop_scalar(p_margin);

	bool any = false;

	// Narrow-phase confirm + liveness check + report, shared by the two candidate walks.
	// Returns false to stop the walk. A collider whose backing node is gone must never be
	// reported: callers dereference result.collider.
	auto emit = [&](hop::solid<hop_scalar> *other, const RID &rid, uint64_t oid,
	                HopBodyData *body, bool &keep_going) -> bool {
		hop::collision<hop_scalar> col;
		// With a margin and the deepest merge: hop::test_solid itself, the simulator's own
		// wrapper takes neither.
		const auto &cfg = space->simulator->get_config();
		hop::test_solid(col, query_solid.get(), zseg, other, cfg.epsilon, margin, cfg.accurate_narrowphase,
				hop::intra_merge::deepest);
		if (to_godot_float(col.time) >= 1.0f) return true;
		if (!UtilityFunctions::is_instance_id_valid((int64_t)oid)) return true;
		if (!get_collider_safe(oid)) return true;
		any = true;
		keep_going = report(col, rid, oid, body);
		return keep_going;
	};

	bool keep_going = true;

	if (p_collide_with_bodies) {
		auto &found = space->size_for_bodies(space->query_body_buffer);
		int count = space->simulator->find_solids_in_aa_box(query_box, found.data(), (int)found.size(),
			(int)p_collision_mask);
		for (int i = 0; i < count && keep_going; ++i) {
			auto *body = found[i] ? static_cast<HopBodyData *>(found[i]->get_user_data()) : nullptr;
			if (!body) continue;
			if (!(p_collision_mask & body->collision_layer)) continue;
			if (is_body_excluded_from_query(body->self_rid)) continue;
			emit(found[i], body->self_rid, body->object_instance_id, body, keep_going);
		}
	}

	if (p_collide_with_areas) {
		auto &cand = space->size_for_areas(space->query_area_buffer);
		int n = space->area_bvh.find_solids_in_aa_box(query_box, cand.data(), (int)cand.size(),
			(int)p_collision_mask);
		for (int i = 0; i < n && keep_going; ++i) {
			auto *area = static_cast<HopAreaData *>(cand[i]->get_user_data());
			if (!area) continue;
			if (!(p_collision_mask & area->collision_layer)) continue;
			if (is_body_excluded_from_query(area->self_rid)) continue;
			emit(cand[i], area->self_rid, area->object_instance_id, nullptr, keep_going);
		}
	}

	return any;
}

bool HopDirectSpaceState::_collide_shape(const RID &p_shape_rid, const Transform3D &p_transform, const Vector3 &p_motion, float p_margin, uint32_t p_collision_mask, bool p_collide_with_bodies, bool p_collide_with_areas, void *p_results, int32_t p_max_results, int32_t *p_result_count) {
	if (p_result_count) *p_result_count = 0;
	if (p_max_results <= 0) return false;

	// Godot's contract: two Vector3 per contact — the point on the QUERIED shape
	// first, then the point on the collider. col.impact is the contact point on the
	// queried shape's own surface; the collider-side point is that pushed out along
	// the normal by the penetration depth. (col.point is a different thing — the
	// queried solid's reference point/centre at impact — and reporting it here put
	// the "contact" a whole shape-radius away from any surface.)
	Vector3 *out = static_cast<Vector3 *>(p_results);
	int32_t count = 0;

	for_each_overlap(p_shape_rid, p_transform, p_margin, p_collision_mask,
		p_collide_with_bodies, p_collide_with_areas,
		[&](const hop::collision<hop_scalar> &col, const RID &, uint64_t, HopBodyData *) -> bool {
			if (out) {
				Vector3 on_query = to_godot(col.impact);
				Vector3 n = to_godot(col.normal);
				out[count * 2 + 0] = on_query;
				out[count * 2 + 1] = on_query + n * to_godot_float(col.depth);
			}
			count++;
			return count < p_max_results;  // stop once the caller's buffer is full
		});

	if (p_result_count) *p_result_count = count;
	return count > 0;
}

bool HopDirectSpaceState::_rest_info(const RID &p_shape_rid, const Transform3D &p_transform, const Vector3 &p_motion, float p_margin, uint32_t p_collision_mask, bool p_collide_with_bodies, bool p_collide_with_areas, PhysicsServer3DExtensionShapeRestInfo *p_rest_info) {
	// The deepest overlap is the one a caller wants to resolve against, so keep the
	// max-depth contact rather than the first one the broad phase happens to return.
	float best_depth = -1.0f;
	bool found = false;

	for_each_overlap(p_shape_rid, p_transform, p_margin, p_collision_mask,
		p_collide_with_bodies, p_collide_with_areas,
		[&](const hop::collision<hop_scalar> &col, const RID &rid, uint64_t oid, HopBodyData *body) -> bool {
			float depth = to_godot_float(col.depth);
			if (depth <= best_depth) return true;
			best_depth = depth;
			found = true;
			if (p_rest_info) {
				// col.impact is the contact point on the QUERIED shape's surface (hop's
				// "where it touches"); stepping it out along the normal by the penetration
				// depth lands on the collider's surface, which is what Godot's contract
				// asks for here. col.point is NOT that — it is the queried solid's
				// reference point/centre at impact, so reporting it put the contact a
				// shape-radius off the surface, inside the query hull and on the wrong
				// side of the collider's face.
				Vector3 on_query = to_godot(col.impact);
				Vector3 n = to_godot(col.normal);
				p_rest_info->point = on_query + n * depth;  // on the collider's surface
				p_rest_info->normal = n;
				p_rest_info->rid = rid;
				p_rest_info->collider_id = ObjectID(oid);
				p_rest_info->shape = 0;
				// Velocity at the contact point, so a caller resting on a moving or
				// spinning platform reads the platform's motion and not just its origin's.
				p_rest_info->linear_velocity = body
				    ? body->velocity_at_local(p_rest_info->point - body->transform.origin)
				    : Vector3();
			}
			return true;
		});

	return found;
}

Vector3 HopDirectSpaceState::_get_closest_point_to_object_volume(const RID &p_object, const Vector3 &p_point) const {
	// Unimplemented, deliberately. The obvious cheap answer — clamp to the object's world
	// AABB — is confidently wrong in exactly the way the rest of this wrapper has been
	// fixed not to be: it answers for an axis-aligned box the object may not be, so a
	// point in the gap between two shapes, or inside a rotated shape's AABB but outside
	// the shape, comes back as "you are already inside the volume" with no way for the
	// caller to tell. Returning the query point is at least an honest no-answer. The real
	// implementation is a per-shape hop::gjk_core_distance against a point solid, keeping
	// the minimum; worth writing when something actually calls this.
	return p_point;
}
