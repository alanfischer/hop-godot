#include "hop_physics_server.h"
#include "hop_body_state.h"
#include "hop_space_state.h"
#include "hop_conversions.h"
#include <hop/math/mat3.h>
#include <hop/math/quat.h>
#include <godot_cpp/classes/node.hpp>
#include <godot_cpp/classes/os.hpp>
#include <godot_cpp/variant/utility_functions.hpp>

#include <algorithm>
#include <cstdlib>
#include <unordered_map>

// Principal-axis inertia of the body's collision AABB treated as a solid
// box — I = mass/12 · (eᵧ²+e_z², e_x²+e_z², e_x²+eᵧ²) for full extents e. A sensible
// default for any shape so a dynamic RigidBody3D tumbles; the game can override via
// BODY_PARAM_INERTIA. A degenerate (zero-extent) bound yields zero inertia → no spin.
static hop::vec3<hop_scalar> aabb_box_inertia(const hop::aa_box<hop_scalar> &b, float mass) {
	hop::vec3<hop_scalar> e;
	hop::sub(e, b.maxs, b.mins);
	float ex = to_godot_float(e.x), ey = to_godot_float(e.y), ez = to_godot_float(e.z);
	float c = mass / 12.0f;
	return hop::vec3<hop_scalar>(to_hop_scalar(c * (ey * ey + ez * ez)),
	                             to_hop_scalar(c * (ex * ex + ez * ez)),
	                             to_hop_scalar(c * (ex * ex + ey * ey)));
}

// KINEMATIC bodies (the CharacterBody3D player) resolve contacts via sweep-and-slide
// so they slide along surfaces; dynamic and static bodies use the speculative solve
// (the space default, set in HopSpaceData). hop-godot is a generic backend with no
// "player" concept, so body mode is the only signal available — moving platforms are
// kinematic too, but contact_mode is moot for infinite-mass bodies, so this is safe.
static void apply_contact_mode(HopBodyData *body) {
	if (!body->hop_solid) return;
	body->hop_solid->set_contact_mode(
		body->mode == PhysicsServer3D::BODY_MODE_KINEMATIC
			? hop::contact_mode::sweep_slide
			: hop::contact_mode::speculative);
}

// A placement is not a carry. Past these per-frame thresholds a kinematic body did not
// travel, it was put somewhere — a respawn, a level load, a bone posed before a rig is
// handed over — and treating that as motion imparts a one-frame spike to everything
// touching it. 0.5 rad/frame is ~1800 deg/s, far above any real platform.
static constexpr float KINEMATIC_TELEPORT_DIST2 = 10.0f * 10.0f;
static constexpr float KINEMATIC_TELEPORT_ANGLE = 0.5f;

// Did this pose pair place the body rather than move it? Both consumers — the recorded
// step and the sweep that prescribes its velocity — have to answer this the same way, so
// they ask here rather than each spelling out the two comparisons.
static bool is_placement(const Vector3 &d, hop_scalar angle) {
	return d.length_squared() > KINEMATIC_TELEPORT_DIST2 ||
	       to_godot_float(angle) > KINEMATIC_TELEPORT_ANGLE;
}

// The world-frame rotation a body turned between two poses, as axis*angle — the
// displacement, not a rate. Zero when it did not turn.
//
// The bases are compared BEFORE converting: to_hop_orientation orthonormalizes and
// re-quaternionizes (four square roots each), so testing the hop matrices would pay eight
// of them to discover there was nothing to do. Most movers only translate.
static hop::vec3<hop_scalar> rotation_step(const Basis &from, const Basis &to,
                                           hop_scalar *out_angle = nullptr) {
	if (out_angle) *out_angle = hop_scalar {};
	if (to == from) return hop::vec3<hop_scalar>{};
	// dR = R_new * R_oldᵀ, then axis*angle off the quaternion.
	hop::mat3<hop_scalar> old_RT, dR;
	hop::transpose(old_RT, to_hop_orientation(from));
	hop::mul(dR, to_hop_orientation(to), old_RT);
	hop::quat<hop_scalar> dq;
	hop::set_quat_from_mat3(dq, dR);
	hop::vec3<hop_scalar> axis, step;
	const hop_scalar angle = hop::get_axis_angle_from_quat(
	    axis, dq, hop::scalar_traits<hop_scalar>::default_epsilon());
	if (out_angle) *out_angle = angle;
	hop::mul(step, axis, angle);
	return step;
}

// Record how far a kinematic body moved over one step, from the two poses it moved
// between — see hopbsp::owner_motion for what reads it.
//
// WHEN this is recorded is the whole point, and it is recorded where the new pose ARRIVES
// (_body_set_state) rather than after the step. It is the same rule the solid's own
// position already follows there, and for the same reason: a query that runs in the frame
// a mover moved has to be answered against where that mover now is, and against the step
// it just took. Recording after the step leaves every such query reading the PREVIOUS
// frame's motion — benign while a mover holds its course, and sign-inverted the moment it
// reverses. Measured on ww_golem: at the tick the stride's bob turns around, a rider in
// the cockpit was told the deck was still falling at 0.83 a tick while it was in fact
// rising at 0.83.
//
// The route this replaces went through the published velocities (linear_velocity * dt).
// That was not the error it looks like — the velocity is itself the measured delta over
// the same dt, so it round-tripped — but it put the recording a frame late, and it spent a
// rate on the clock to get back a displacement that was already in hand. Both components
// now come off the one transform pair, so the linear and angular halves cannot disagree.
static void record_owner_motion(HopBodyData *body, const Transform3D &from,
                                const Transform3D &to) {
	body->hop_motion.origin = to_hop(to.origin);
	body->hop_motion.valid = true;

	const Vector3 d = to.origin - from.origin;
	hop_scalar angle {};
	const hop::vec3<hop_scalar> angular = rotation_step(from.basis, to.basis, &angle);

	if (is_placement(d, angle)) {
		body->hop_motion.linear_step = hop::vec3<hop_scalar>{};
		body->hop_motion.angular_step = hop::vec3<hop_scalar>{};
		return;
	}
	body->hop_motion.linear_step = to_hop(d);
	body->hop_motion.angular_step = angular;
}

// ============================================================
// Shape API
// ============================================================

static RID make_shape(HopRIDOwner<HopShapeData> &owner, PhysicsServer3D::ShapeType type) {
	auto *s = new HopShapeData();
	s->type = type;
	return owner.make_rid(s);
}

RID HopPhysicsServer::_world_boundary_shape_create() { return make_shape(shape_owner, PhysicsServer3D::SHAPE_WORLD_BOUNDARY); }
RID HopPhysicsServer::_separation_ray_shape_create() { return make_shape(shape_owner, PhysicsServer3D::SHAPE_SEPARATION_RAY); }
RID HopPhysicsServer::_sphere_shape_create() { return make_shape(shape_owner, PhysicsServer3D::SHAPE_SPHERE); }
RID HopPhysicsServer::_box_shape_create() { return make_shape(shape_owner, PhysicsServer3D::SHAPE_BOX); }
RID HopPhysicsServer::_capsule_shape_create() { return make_shape(shape_owner, PhysicsServer3D::SHAPE_CAPSULE); }
RID HopPhysicsServer::_cylinder_shape_create() { return make_shape(shape_owner, PhysicsServer3D::SHAPE_CYLINDER); }
RID HopPhysicsServer::_convex_polygon_shape_create() { return make_shape(shape_owner, PhysicsServer3D::SHAPE_CONVEX_POLYGON); }
RID HopPhysicsServer::_concave_polygon_shape_create() { return make_shape(shape_owner, PhysicsServer3D::SHAPE_CONCAVE_POLYGON); }
RID HopPhysicsServer::_heightmap_shape_create() { return make_shape(shape_owner, PhysicsServer3D::SHAPE_HEIGHTMAP); }
RID HopPhysicsServer::_custom_shape_create() { return make_shape(shape_owner, PhysicsServer3D::SHAPE_CUSTOM); }

void HopPhysicsServer::_shape_set_data(const RID &p_shape, const Variant &p_data) {
	HopShapeData *s = shape_owner.get_or_null(p_shape);
	if (!s) return;
	s->set_data(s->type, p_data);

	// Bodies and areas hold geometry built from the data, so those that use the shape build it
	// again. A new shape is given its data before anything uses it, and skips the search.
	if (!s->built) return;
	auto uses = [&](const auto &shapes) {
		return std::any_of(shapes.begin(), shapes.end(), [&](const auto &e) { return e.shape_rid == p_shape; });
	};
	body_owner.for_each([&](HopBodyData *body) {
		if (!body->hop_solid || !body->space_rid.is_valid() || !uses(body->shapes)) return;
		rebuild_body_shapes(body);
	});
	area_owner.for_each([&](HopAreaData *area) {
		if (uses(area->shapes)) rebuild_area_shapes(area);
	});
}

void HopPhysicsServer::_shape_set_custom_solver_bias(const RID &p_shape, float p_bias) {
	HopShapeData *s = shape_owner.get_or_null(p_shape);
	if (s) s->custom_solver_bias = p_bias;
}

void HopPhysicsServer::_shape_set_margin(const RID &p_shape, float p_margin) {
	HopShapeData *s = shape_owner.get_or_null(p_shape);
	if (s) s->margin = p_margin;
}

float HopPhysicsServer::_shape_get_margin(const RID &p_shape) const {
	HopShapeData *s = shape_owner.get_or_null(p_shape);
	return s ? s->margin : 0.0f;
}

PhysicsServer3D::ShapeType HopPhysicsServer::_shape_get_type(const RID &p_shape) const {
	HopShapeData *s = shape_owner.get_or_null(p_shape);
	return s ? s->type : PhysicsServer3D::SHAPE_CUSTOM;
}

Variant HopPhysicsServer::_shape_get_data(const RID &p_shape) const {
	HopShapeData *s = shape_owner.get_or_null(p_shape);
	return s ? s->data : Variant();
}

float HopPhysicsServer::_shape_get_custom_solver_bias(const RID &p_shape) const {
	HopShapeData *s = shape_owner.get_or_null(p_shape);
	return s ? s->custom_solver_bias : 0.0f;
}

// ============================================================
// Space API
// ============================================================

RID HopPhysicsServer::_space_create() {
	auto *space = new HopSpaceData();
	RID rid = space_owner.make_rid(space);
	space->self_rid = rid;
	return rid;
}

void HopPhysicsServer::_space_set_active(const RID &p_space, bool p_active) {
	HopSpaceData *space = space_owner.get_or_null(p_space);
	if (space) space->active = p_active;
}

bool HopPhysicsServer::_space_is_active(const RID &p_space) const {
	HopSpaceData *space = space_owner.get_or_null(p_space);
	return space ? space->active : false;
}

void HopPhysicsServer::_space_set_param(const RID &p_space, PhysicsServer3D::SpaceParameter p_param, float p_value) {
	HopSpaceData *space = space_owner.get_or_null(p_space);
	if (!space) return;
	switch (p_param) {
		case PhysicsServer3D::SPACE_PARAM_CONTACT_RECYCLE_RADIUS: space->contact_recycle_radius = p_value; break;
		case PhysicsServer3D::SPACE_PARAM_CONTACT_MAX_SEPARATION: space->contact_max_separation = p_value; break;
		case PhysicsServer3D::SPACE_PARAM_CONTACT_MAX_ALLOWED_PENETRATION: space->contact_max_allowed_penetration = p_value; break;
		case PhysicsServer3D::SPACE_PARAM_CONTACT_DEFAULT_BIAS: space->contact_default_bias = p_value; break;
		case PhysicsServer3D::SPACE_PARAM_BODY_LINEAR_VELOCITY_SLEEP_THRESHOLD: space->body_linear_velocity_sleep_threshold = p_value; break;
		case PhysicsServer3D::SPACE_PARAM_BODY_ANGULAR_VELOCITY_SLEEP_THRESHOLD: space->body_angular_velocity_sleep_threshold = p_value; break;
		case PhysicsServer3D::SPACE_PARAM_BODY_TIME_TO_SLEEP: space->body_time_to_sleep = p_value; break;
		case PhysicsServer3D::SPACE_PARAM_SOLVER_ITERATIONS: space->solver_iterations = p_value; break;
		default: break;
	}
}

float HopPhysicsServer::_space_get_param(const RID &p_space, PhysicsServer3D::SpaceParameter p_param) const {
	HopSpaceData *space = space_owner.get_or_null(p_space);
	if (!space) return 0.0f;
	switch (p_param) {
		case PhysicsServer3D::SPACE_PARAM_CONTACT_RECYCLE_RADIUS: return space->contact_recycle_radius;
		case PhysicsServer3D::SPACE_PARAM_CONTACT_MAX_SEPARATION: return space->contact_max_separation;
		case PhysicsServer3D::SPACE_PARAM_CONTACT_MAX_ALLOWED_PENETRATION: return space->contact_max_allowed_penetration;
		case PhysicsServer3D::SPACE_PARAM_CONTACT_DEFAULT_BIAS: return space->contact_default_bias;
		case PhysicsServer3D::SPACE_PARAM_BODY_LINEAR_VELOCITY_SLEEP_THRESHOLD: return space->body_linear_velocity_sleep_threshold;
		case PhysicsServer3D::SPACE_PARAM_BODY_ANGULAR_VELOCITY_SLEEP_THRESHOLD: return space->body_angular_velocity_sleep_threshold;
		case PhysicsServer3D::SPACE_PARAM_BODY_TIME_TO_SLEEP: return space->body_time_to_sleep;
		case PhysicsServer3D::SPACE_PARAM_SOLVER_ITERATIONS: return space->solver_iterations;
		default: return 0.0f;
	}
}

PhysicsDirectSpaceState3D *HopPhysicsServer::_space_get_direct_state(const RID &p_space) {
	HopSpaceData *space = space_owner.get_or_null(p_space);
	if (!space) return nullptr;
	if (!space->direct_state) {
		space->direct_state = memnew(HopDirectSpaceState);
		space->direct_state->space = space;
		space->direct_state->server = this;
	}
	return space->direct_state;
}

void HopPhysicsServer::_space_set_debug_contacts(const RID &p_space, int32_t p_max_contacts) {
	HopSpaceData *space = space_owner.get_or_null(p_space);
	if (space) space->max_debug_contacts = p_max_contacts;
}

PackedVector3Array HopPhysicsServer::_space_get_contacts(const RID &p_space) const {
	HopSpaceData *space = space_owner.get_or_null(p_space);
	return space ? space->debug_contacts : PackedVector3Array();
}

int32_t HopPhysicsServer::_space_get_contact_count(const RID &p_space) const {
	HopSpaceData *space = space_owner.get_or_null(p_space);
	return space ? space->debug_contacts.size() : 0;
}

// ============================================================
// Area API
// ============================================================

RID HopPhysicsServer::_area_create() {
	auto *area = new HopAreaData();
	RID rid = area_owner.make_rid(area);
	area->self_rid = rid;
	return rid;
}

void HopPhysicsServer::_area_set_space(const RID &p_area, const RID &p_space) {
	HopAreaData *area = area_owner.get_or_null(p_area);
	if (!area) return;
	if (area->space_rid.is_valid()) remove_area_from_space(area);
	area->space_rid = p_space;
	if (p_space.is_valid()) {
		HopSpaceData *space = space_owner.get_or_null(p_space);
		if (space) add_area_to_space(area, space);
	}
}

RID HopPhysicsServer::_area_get_space(const RID &p_area) const {
	HopAreaData *area = area_owner.get_or_null(p_area);
	return area ? area->space_rid : RID();
}

void HopPhysicsServer::_area_add_shape(const RID &p_area, const RID &p_shape, const Transform3D &p_transform, bool p_disabled) {
	HopAreaData *area = area_owner.get_or_null(p_area);
	if (!area) return;
	area->shapes.push_back({ p_shape, p_transform, p_disabled });
	rebuild_area_shapes(area);
}

void HopPhysicsServer::_area_set_shape(const RID &p_area, int32_t p_shape_idx, const RID &p_shape) {
	HopAreaData *area = area_owner.get_or_null(p_area);
	if (!area || p_shape_idx < 0 || p_shape_idx >= (int32_t)area->shapes.size()) return;
	area->shapes[p_shape_idx].shape_rid = p_shape;
	rebuild_area_shapes(area);
}

void HopPhysicsServer::_area_set_shape_transform(const RID &p_area, int32_t p_shape_idx, const Transform3D &p_transform) {
	HopAreaData *area = area_owner.get_or_null(p_area);
	if (!area || p_shape_idx < 0 || p_shape_idx >= (int32_t)area->shapes.size()) return;
	area->shapes[p_shape_idx].local_xform = p_transform;
	rebuild_area_shapes(area);
}

void HopPhysicsServer::_area_set_shape_disabled(const RID &p_area, int32_t p_shape_idx, bool p_disabled) {
	HopAreaData *area = area_owner.get_or_null(p_area);
	if (!area || p_shape_idx < 0 || p_shape_idx >= (int32_t)area->shapes.size()) return;
	area->shapes[p_shape_idx].disabled = p_disabled;
	rebuild_area_shapes(area);
}

int32_t HopPhysicsServer::_area_get_shape_count(const RID &p_area) const {
	HopAreaData *area = area_owner.get_or_null(p_area);
	return area ? (int32_t)area->shapes.size() : 0;
}

RID HopPhysicsServer::_area_get_shape(const RID &p_area, int32_t p_shape_idx) const {
	HopAreaData *area = area_owner.get_or_null(p_area);
	if (!area || p_shape_idx < 0 || p_shape_idx >= (int32_t)area->shapes.size()) return RID();
	return area->shapes[p_shape_idx].shape_rid;
}

Transform3D HopPhysicsServer::_area_get_shape_transform(const RID &p_area, int32_t p_shape_idx) const {
	HopAreaData *area = area_owner.get_or_null(p_area);
	if (!area || p_shape_idx < 0 || p_shape_idx >= (int32_t)area->shapes.size()) return Transform3D();
	return area->shapes[p_shape_idx].local_xform;
}

void HopPhysicsServer::_area_remove_shape(const RID &p_area, int32_t p_shape_idx) {
	HopAreaData *area = area_owner.get_or_null(p_area);
	if (!area || p_shape_idx < 0 || p_shape_idx >= (int32_t)area->shapes.size()) return;
	area->shapes.erase(area->shapes.begin() + p_shape_idx);
	rebuild_area_shapes(area);
}

void HopPhysicsServer::_area_clear_shapes(const RID &p_area) {
	HopAreaData *area = area_owner.get_or_null(p_area);
	if (!area) return;
	area->shapes.clear();
	if (area->hop_solid) area->hop_solid->remove_all_shapes();
	mark_area_bvh_dirty(area);
}

void HopPhysicsServer::_area_attach_object_instance_id(const RID &p_area, uint64_t p_id) {
	HopAreaData *area = area_owner.get_or_null(p_area);
	if (area) area->object_instance_id = p_id;
}

uint64_t HopPhysicsServer::_area_get_object_instance_id(const RID &p_area) const {
	HopAreaData *area = area_owner.get_or_null(p_area);
	return area ? area->object_instance_id : 0;
}

void HopPhysicsServer::_area_set_param(const RID &p_area, PhysicsServer3D::AreaParameter p_param, const Variant &p_value) {
	HopAreaData *area = area_owner.get_or_null(p_area);
	if (!area) {
		// Not an area RID — Godot addresses a space's DEFAULT area by the SPACE rid
		// (World3D pushes physics/3d/default_gravity through here at startup, and
		// again whenever the setting changes). Dropping it left the simulator on its
		// construction-time 9.81 no matter what the project asked for, so every
		// dynamic body fell at the wrong rate while CharacterBody3D movement — which
		// integrates its own gravity in script — looked correct.
		if (HopSpaceData *space = space_owner.get_or_null(p_area)) {
			switch (p_param) {
				case PhysicsServer3D::AREA_PARAM_GRAVITY:
					space->default_gravity = p_value;
					space->apply_default_gravity();
					break;
				case PhysicsServer3D::AREA_PARAM_GRAVITY_VECTOR:
					space->default_gravity_direction = p_value;
					space->apply_default_gravity();
					break;
				default: break;  // the rest have no space-wide analogue in hop
			}
		}
		return;
	}
	switch (p_param) {
		case PhysicsServer3D::AREA_PARAM_GRAVITY: area->gravity = p_value; break;
		case PhysicsServer3D::AREA_PARAM_GRAVITY_VECTOR: area->gravity_direction = p_value; break;
		case PhysicsServer3D::AREA_PARAM_GRAVITY_IS_POINT: area->gravity_is_point = p_value; break;
		case PhysicsServer3D::AREA_PARAM_GRAVITY_POINT_UNIT_DISTANCE: area->gravity_point_distance = p_value; break;
		case PhysicsServer3D::AREA_PARAM_LINEAR_DAMP_OVERRIDE_MODE: area->linear_damp_override_mode = (PhysicsServer3D::AreaSpaceOverrideMode)(int)p_value; break;
		case PhysicsServer3D::AREA_PARAM_LINEAR_DAMP: area->linear_damp = p_value; break;
		case PhysicsServer3D::AREA_PARAM_ANGULAR_DAMP_OVERRIDE_MODE: area->angular_damp_override_mode = (PhysicsServer3D::AreaSpaceOverrideMode)(int)p_value; break;
		case PhysicsServer3D::AREA_PARAM_ANGULAR_DAMP: area->angular_damp = p_value; break;
		case PhysicsServer3D::AREA_PARAM_PRIORITY: area->priority = p_value; break;
		case PhysicsServer3D::AREA_PARAM_GRAVITY_OVERRIDE_MODE: area->space_override_mode = (PhysicsServer3D::AreaSpaceOverrideMode)(int)p_value; break;
		case PhysicsServer3D::AREA_PARAM_WIND_FORCE_MAGNITUDE: area->wind_force_magnitude = p_value; break;
		case PhysicsServer3D::AREA_PARAM_WIND_DIRECTION: area->wind_direction = p_value; break;
		case PhysicsServer3D::AREA_PARAM_WIND_ATTENUATION_FACTOR: area->wind_attenuation_factor = p_value; break;
		case PhysicsServer3D::AREA_PARAM_WIND_SOURCE: break; // node-path; not applicable
		default: break;
	}
}

void HopPhysicsServer::_area_set_transform(const RID &p_area, const Transform3D &p_transform) {
	HopAreaData *area = area_owner.get_or_null(p_area);
	if (!area) return;
	Transform3D old_transform = area->transform;
	area->transform = p_transform;
	// Position moves the persistent solid; a static rotation just updates its
	// orientation (no rebuild). Scale is baked into the geometry, so a scale
	// change requires a shape rebuild. The world bound shifts either way, so the
	// area broadphase must rebuild before its next query.
	if (area->hop_solid) {
		area->hop_solid->set_position(to_hop(area->transform.origin));
		if (!area->transform.basis.is_equal_approx(old_transform.basis)) {
			if (!area->transform.basis.get_scale().is_equal_approx(
			        old_transform.basis.get_scale())) {
				rebuild_area_shapes(area);
			}
			area->hop_solid->set_orientation(
			    to_hop_orientation(area->transform.basis));
		}
		mark_area_bvh_dirty(area);
	}
}

Variant HopPhysicsServer::_area_get_param(const RID &p_area, PhysicsServer3D::AreaParameter p_param) const {
	HopAreaData *area = area_owner.get_or_null(p_area);
	if (!area) return Variant();
	switch (p_param) {
		case PhysicsServer3D::AREA_PARAM_GRAVITY: return area->gravity;
		case PhysicsServer3D::AREA_PARAM_GRAVITY_VECTOR: return area->gravity_direction;
		case PhysicsServer3D::AREA_PARAM_GRAVITY_IS_POINT: return area->gravity_is_point;
		case PhysicsServer3D::AREA_PARAM_GRAVITY_POINT_UNIT_DISTANCE: return area->gravity_point_distance;
		case PhysicsServer3D::AREA_PARAM_LINEAR_DAMP_OVERRIDE_MODE: return (int)area->linear_damp_override_mode;
		case PhysicsServer3D::AREA_PARAM_LINEAR_DAMP: return area->linear_damp;
		case PhysicsServer3D::AREA_PARAM_ANGULAR_DAMP_OVERRIDE_MODE: return (int)area->angular_damp_override_mode;
		case PhysicsServer3D::AREA_PARAM_ANGULAR_DAMP: return area->angular_damp;
		case PhysicsServer3D::AREA_PARAM_PRIORITY: return area->priority;
		case PhysicsServer3D::AREA_PARAM_GRAVITY_OVERRIDE_MODE: return (int)area->space_override_mode;
		case PhysicsServer3D::AREA_PARAM_WIND_FORCE_MAGNITUDE: return area->wind_force_magnitude;
		case PhysicsServer3D::AREA_PARAM_WIND_DIRECTION: return area->wind_direction;
		case PhysicsServer3D::AREA_PARAM_WIND_ATTENUATION_FACTOR: return area->wind_attenuation_factor;
		case PhysicsServer3D::AREA_PARAM_WIND_SOURCE: return Variant();
		default: return Variant();
	}
}

Transform3D HopPhysicsServer::_area_get_transform(const RID &p_area) const {
	HopAreaData *area = area_owner.get_or_null(p_area);
	return area ? area->transform : Transform3D();
}

void HopPhysicsServer::_area_set_collision_layer(const RID &p_area, uint32_t p_layer) {
	HopAreaData *area = area_owner.get_or_null(p_area);
	if (!area) return;
	area->collision_layer = p_layer;
	if (area->hop_solid) {
		area->hop_solid->set_collision_scope(p_layer);
		area->hop_solid->set_trigger_scope(p_layer);
	}
}

uint32_t HopPhysicsServer::_area_get_collision_layer(const RID &p_area) const {
	HopAreaData *area = area_owner.get_or_null(p_area);
	return area ? area->collision_layer : 0;
}

void HopPhysicsServer::_area_set_collision_mask(const RID &p_area, uint32_t p_mask) {
	HopAreaData *area = area_owner.get_or_null(p_area);
	if (area) area->collision_mask = p_mask;
}

uint32_t HopPhysicsServer::_area_get_collision_mask(const RID &p_area) const {
	HopAreaData *area = area_owner.get_or_null(p_area);
	return area ? area->collision_mask : 0;
}

void HopPhysicsServer::_area_set_monitorable(const RID &p_area, bool p_monitorable) {
	HopAreaData *area = area_owner.get_or_null(p_area);
	if (area) area->monitorable = p_monitorable;
}

void HopPhysicsServer::_area_set_ray_pickable(const RID &p_area, bool p_enable) {
	HopAreaData *area = area_owner.get_or_null(p_area);
	if (area) area->ray_pickable = p_enable;
}

// Godot frees a body's RID after its node has already left the tree, so the next flush would
// otherwise report the exit through a RID that no longer resolves — or, if the area is out of the
// space by then, never report it at all.
void HopPhysicsServer::report_body_gone(HopBodyData *body) {
	if (!body || body->object_instance_id == 0) return;
	uint64_t id = body->object_instance_id;
	area_owner.for_each([&](HopAreaData *area) {
		auto it = area->overlapping_bodies.find(id);
		if (it == area->overlapping_bodies.end()) return;
		area->overlapping_bodies.erase(it);
		if (area->monitor_callback.is_valid()) {
			pending_monitor_exits.push_back({ area->self_rid, id });
		}
	});
}

void HopPhysicsServer::_area_set_monitor_callback(const RID &p_area, const Callable &p_callback) {
	HopAreaData *area = area_owner.get_or_null(p_area);
	if (!area) return;
	area->monitor_callback = p_callback;
	area->has_monitor_callback = p_callback.is_valid();
}

void HopPhysicsServer::_area_set_area_monitor_callback(const RID &p_area, const Callable &p_callback) {
	HopAreaData *area = area_owner.get_or_null(p_area);
	if (!area) return;
	area->area_monitor_callback = p_callback;
	area->has_area_monitor_callback = p_callback.is_valid();
}

// ============================================================
// Body API
// ============================================================

RID HopPhysicsServer::_body_create() {
	auto *body = new HopBodyData();
	RID rid = body_owner.make_rid(body);
	body->self_rid = rid;
	body->create_hop_solid();
	return rid;
}

// Flip BSP hull collision for every body already in the world, not just ones
// built from here on. Toggling has to be immediate and symmetric — the game
// replicates this flag, and a client whose collision lags the server's by even a
// map's worth of bodies mispredicts every step against the wrong geometry.
//
// Bodies are re-resolved from scratch (bsp_checked = 0) rather than remembered,
// so turning it back on picks up maps loaded while it was off.
void HopPhysicsServer::set_bsp_hulls_enabled(bool p_enabled) {
	if (bsp_hulls_enabled == p_enabled) return;
	bsp_hulls_enabled = p_enabled;

	int rebuilt = 0;
	int released = 0;
	body_owner.for_each([&](HopBodyData *body) {
		const bool was_carrier = body->bsp_checked == 2;
		if (!was_carrier && body->bsp_checked == 1 && !p_enabled) return;
		body->bsp_checked = 0;  // re-resolve; a map may have loaded while off
		if (!p_enabled) body->bsp_map.reset();  // stop pinning the tree while off
		if (!body->hop_solid || !body->space_rid.is_valid()) return;

		rebuild_body_shapes(body);
		// The solid's bound changes wholesale (a map-sized hull vs. per-brush
		// shapes), so re-register it with the broadphase as _body_set_mode does.
		HopSpaceData *space = space_owner.get_or_null(body->space_rid);
		if (space) {
			space->bvh_manager.remove_solid(body->hop_solid.get());
			space->bvh_manager.add_solid(body->hop_solid.get(),
				body->mode == PhysicsServer3D::BODY_MODE_STATIC);
		}
		if (body->bsp_checked == 2) {
			// Now tracing the hull, so this body's carrier shapes are dead weight.
			// Dropping the entry frees the shape and with it the built geometry
			// (verts, normals and BVH for a trimesh) — a hop::shape owns its
			// traceable, so there is nothing to work out about who else uses it.
			for (auto &entry : body->shapes) {
				if (entry.hop_shape) released++;
				entry.hop_shape.reset();
			}
		}
		if (was_carrier || body->bsp_checked == 2) rebuilt++;
	});

	// bsp_maps is a weak cache — entries expire on their own once the last body
	// holding the map is gone, so there is nothing to clear here.
	UtilityFunctions::print("[Hop] BSP hull collision ", p_enabled ? "ON" : "OFF",
		" — rebuilt ", rebuilt, " carrier body/bodies, released ", released,
		" unused shape geometr", released == 1 ? "y" : "ies");
}

// Flip heightfield hulls for every heightmap already in the world, as the BSP toggle does
// for carriers: each body with a heightmap shape rebuilds its shapes from scratch.
void HopPhysicsServer::set_heightfield_hulls_enabled(bool p_enabled) {
	if (HopShapeData::heightfield_hulls == p_enabled) return;
	HopShapeData::heightfield_hulls = p_enabled;

	int rebuilt = 0;
	shape_owner.for_each([&](HopShapeData *sd) {
		if (sd->type == PhysicsServer3D::SHAPE_HEIGHTMAP) sd->query_solid.reset();
	});
	body_owner.for_each([&](HopBodyData *body) {
		if (!body->hop_solid || !body->space_rid.is_valid()) return;
		bool has_heightmap = false;
		for (const auto &entry : body->shapes) {
			HopShapeData *sd = shape_owner.get_or_null(entry.shape_rid);
			if (sd && sd->type == PhysicsServer3D::SHAPE_HEIGHTMAP) { has_heightmap = true; break; }
		}
		if (!has_heightmap) return;
		rebuild_body_shapes(body);
		rebuilt++;
	});
	UtilityFunctions::print("[Hop] Heightfield hull collision ", p_enabled ? "ON" : "OFF",
		" — rebuilt ", rebuilt, " body/bodies");
}

// A body whose node carries goldsrc-godot's "bsp_model" metadata stands in for a
// real GoldSrc BSP hull: the trimesh/convex shapes on it exist so default Godot
// physics has something to collide with, but we can trace the compiler's own
// clipnode trees instead and get exact plane normals and true 18-unit steps.
//
// The blob itself lives once on the scene root under "bsp_data" (it runs to
// megabytes and a map has hundreds of brush entities), so walk up to find it and
// share one copy across every body of that map.
//
// Returns false whenever there is no hull to be had, leaving the carrier shapes
// to be built exactly as before — which is the entire fallback story.
std::unique_ptr<HopBspTraceable<hop_scalar>> HopPhysicsServer::try_build_bsp_hull(HopBodyData *body) {
	if (!bsp_hulls_enabled) return nullptr;
	if (body->bsp_checked == 1) return nullptr;  // known not to be a carrier

	body->bsp_checked = 1;
	if (body->object_instance_id == 0) return nullptr;
	Node *node = Object::cast_to<Node>(
		UtilityFunctions::instance_from_id((int64_t)body->object_instance_id));
	if (!node || !node->has_meta("bsp_model")) return nullptr;

	Node *root = node;
	while (root && !root->has_meta("bsp_data")) root = root->get_parent();
	if (!root) return nullptr;

	const uint64_t key = root->get_instance_id();
	std::shared_ptr<hopbsp::map_data> map;
	auto it = bsp_maps.find(key);
	if (it != bsp_maps.end()) map = it->second.lock();
	if (!map) {
		PackedByteArray blob = root->get_meta("bsp_data");
		if (blob.is_empty()) return nullptr;
		map = std::make_shared<hopbsp::map_data>();
		if (!map->load(blob.ptr(), (size_t)blob.size())) return nullptr;
		bsp_maps[key] = map;
		// Once per map: the tree is loaded once and shared by every body on it.
		UtilityFunctions::print("[Hop] BSP hull collision active for ", root->get_name(),
			" (", (int64_t)blob.size(), " byte tree, shared by all its bodies)");
	}

	auto traceable = std::make_unique<HopBspTraceable<hop_scalar>>();
	const int model = (int)node->get_meta("bsp_model");
	// No default: the scale is half the contract (it converts every query into the
	// map's units). A missing one means the tagging side and this side disagree,
	// and guessing WizardWars' 0.025 would silently trace a map at the wrong size.
	if (!node->has_meta("bsp_scale")) return nullptr;
	const float scale = (float)node->get_meta("bsp_scale");
	const int blocking = (int)node->get_meta("bsp_blocking", hopbsp::BLOCK_SOLID);
	if (!traceable->build(map, model, scalar_from_float<hop_scalar>(scale), blocking)) return nullptr;
	// Depenetration direction: how this body is moving, plus the one slot that says a
	// depenetration probe is what is asking (see hopbsp::hull_push_out).
	traceable->set_depen_context(&body->hop_motion, &depen_hint);

	// The resting gap _body_test_motion must leave, now that there is a hull trace to
	// answer from. Max rather than assignment: a map and its brush entities each build
	// their own traceable, and a second map can load before the first is freed.
	bsp_surface_clearance = std::max(bsp_surface_clearance,
		(double)hopbsp::DIST_EPSILON * (double)scale);

	body->bsp_map = map;    // pin the shared tree for as long as this body lives
	body->bsp_checked = 2;  // a carrier; the traceable itself is the shape's business
	return traceable;
}

// The only thing that stops a sphere rolling forever on flat ground. A sphere touches
// the floor at exactly one point however the manifold is built, so no amount of contact
// clipping holds it still, and hop's mu_roll — a torque opposing the spin at the
// contact, bounded by mu_roll*N*r, able only to remove spin — is the standard answer.
// It is opt-in in hop (0 by default) because no other shape here needs it.
//
// Godot has nothing to map it from: PhysicsMaterial carries friction, bounce and the
// combine flags and no rolling term. So the value is ours, and it is applied to exactly
// the bodies it describes — dynamic, and spherical in every enabled shape.
//
// hop averages the pair's coefficients and a floor contributes 0, so a contact sees
// half of this. At g 20 a 20 cm stone rolling at 5 m/s runs ~4 m before it stops and
// one at 17.5 m/s ~20 m. Tuned before hop #113, when a warm start that kept summing
// the normal impulse made the same budget brake ~20x harder; this keeps that feel.
static constexpr float SPHERE_ROLLING_FRICTION = 0.56f;

void HopPhysicsServer::apply_rolling_friction(HopBodyData *body) {
	if (!body || !body->hop_solid) return;
	bool rolls = !body->is_static_or_kinematic();
	int enabled = 0;
	for (const auto &entry : body->shapes) {
		if (entry.disabled) continue;
		++enabled;
		HopShapeData *sd = shape_owner.get_or_null(entry.shape_rid);
		if (!sd || sd->type != PhysicsServer3D::SHAPE_SPHERE) { rolls = false; break; }
	}
	hop::material<hop_scalar> m = body->hop_solid->get_material();
	m.rolling_friction = rolls && enabled > 0 ? to_hop_scalar(SPHERE_ROLLING_FRICTION) : hop_scalar{};
	body->hop_solid->set_material(m);
}

// The body's geometry, and all that follows from it, after its shapes or its scale change.
void HopPhysicsServer::rebuild_body_shapes(HopBodyData *body) {
	if (!body || !body->hop_solid) return;
	const hop::aa_box<hop_scalar> was = body->hop_solid->get_local_bound();
	build_body_shapes(body);
	update_body_inertia(body);
	HopSpaceData *space = space_owner.get_or_null(body->space_rid);
	if (!space) return;
	const hop::aa_box<hop_scalar> &now = body->hop_solid->get_local_bound();
	if (was.mins != now.mins || was.maxs != now.maxs) mark_body_bvh_dirty(body, space);
	space->simulator->wake_touching(body->hop_solid.get());
}

// A query before the next step has to find the body where it is now.
void HopPhysicsServer::mark_body_bvh_dirty(HopBodyData *body, HopSpaceData *space) {
	if (body->mode == PhysicsServer3D::BODY_MODE_STATIC) space->bvh_manager.mark_dirty();
	else space->bvh_manager.mark_dynamic_moved();
}

void HopPhysicsServer::build_body_shapes(HopBodyData *body) {
	apply_rolling_friction(body);   // reads the shape list, so it answers to every early exit below
	body->hop_solid->remove_all_shapes();

	// The game turns a brush entity intangible by disabling its CollisionShape3Ds
	// (EntityBase._apply_active_state does this for toggle-walls, opened doors and
	// anything out of PVS on a client). The hull stands in for those shapes, so it
	// has to answer to the same switch — otherwise a door that opened by going
	// non-solid stays solid under hulls.
	bool any_enabled = false;
	for (const auto &entry : body->shapes)
		if (!entry.disabled) { any_enabled = true; break; }

	// The hull replaces the carrier shapes outright — one traceable for the whole
	// model, at the body's own origin (BSP geometry is authored in exactly the
	// space the importer gives the node).
	if (any_enabled) {
		if (auto hull = try_build_bsp_hull(body)) {
			body->hop_solid->add_shape(
				std::make_shared<hop::shape<hop_scalar>>(std::move(hull)));
			if (body->mode == PhysicsServer3D::BODY_MODE_STATIC) body->hop_solid->deactivate();
			return;
		}
	}

	// Static rotation: the body's ROTATION is carried as the solid's orientation
	// (set in sync_to_hop / _body_set_state), not baked. hop has no scale, so the
	// body's SCALE is still baked into the shape geometry here — composed in front
	// of each shape's local transform (world = body_rot · body_scale · local · p,
	// and body_rot is applied by the narrowphase). make_hop_shape further splits
	// the resulting local transform into rotation (→ shape.local_rotation) + scale
	// (baked), so a rotated CollisionShape within the body is honored too.
	Transform3D body_scale_only = scale_only_xform(body->transform.basis);

	for (auto &entry : body->shapes) {
		if (entry.disabled) continue;

		HopShapeData *sd = shape_owner.get_or_null(entry.shape_rid);
		if (!sd) continue;

		auto hs = sd->make_hop_shape(body_scale_only * entry.local_xform);
		if (hs) {
			entry.hop_shape = hs;
			body->hop_solid->add_shape(hs);
		}
	}

	// add_shape calls activate() — re-deactivate static bodies
	if (body->mode == PhysicsServer3D::BODY_MODE_STATIC) {
		body->hop_solid->deactivate();
	}
}

void HopPhysicsServer::add_body_to_space(HopBodyData *body, HopSpaceData *space) {
	if (!body->hop_solid) {
		body->create_hop_solid();
	}
	body->sync_to_hop();
	body->stepped = false;  // a new space's first step has not run yet (see _flush_queries)
	build_body_shapes(body);
	space->simulator->add_solid(body->hop_solid);
	// The player (KINEMATIC CharacterBody3D) resolves via sweep-and-slide; dynamic/static
	// bodies use speculative. Applied here in case mode was set before the solid existed.
	apply_contact_mode(body);
	space->bvh_manager.add_solid(body->hop_solid.get(),
		body->mode == PhysicsServer3D::BODY_MODE_STATIC);

	// Deactivate static bodies AFTER shapes/position are set
	// (add_shape and set_position both call activate())
	if (body->mode == PhysicsServer3D::BODY_MODE_STATIC) {
		body->hop_solid->deactivate();
	}
}

void HopPhysicsServer::remove_body_from_space(HopBodyData *body) {
	if (!body->hop_solid) return;
	HopSpaceData *space = space_owner.get_or_null(body->space_rid);
	if (space) {
		space->bvh_manager.remove_solid(body->hop_solid.get());
		space->simulator->remove_solid(body->hop_solid);
	}
}

void HopPhysicsServer::ensure_area_solid(HopAreaData *area) {
	if (area->hop_solid) return;
	area->hop_solid = std::make_shared<hop::solid<hop_scalar>>();
	area->hop_solid->set_user_data(area);
	area->hop_solid->set_infinite_mass();
	// Sensor semantics: broadcasts on its layer (for future broad-phase use) and
	// tags that layer as a trigger, but listens to nothing and is never added to
	// the simulator/broadphase — so it can never block or be stepped.
	area->hop_solid->set_collision_scope(area->collision_layer);
	area->hop_solid->set_collide_with_scope(0);
	area->hop_solid->set_trigger_scope(area->collision_layer);
	area->hop_solid->set_position(to_hop(area->transform.origin));
	area->hop_solid->deactivate();
}

void HopPhysicsServer::rebuild_area_shapes(HopAreaData *area) {
	ensure_area_solid(area);
	area->hop_solid->remove_all_shapes();
	// Static rotation: bake the area's SCALE into the geometry (hop has no scale);
	// its ROTATION is carried as the solid's orientation below, like a body.
	Transform3D area_scale_only = scale_only_xform(area->transform.basis);
	for (auto &entry : area->shapes) {
		if (entry.disabled) {
			entry.hop_shape.reset();
			continue;
		}
		HopShapeData *sd = shape_owner.get_or_null(entry.shape_rid);
		if (!sd) continue;
		auto hs = sd->make_hop_shape(area_scale_only * entry.local_xform);
		if (hs) {
			entry.hop_shape = hs;
			area->hop_solid->add_shape(hs);
		}
	}
	// add_shape activates and set_position is unnecessary churn otherwise; keep the
	// position/orientation in sync and leave the solid inactive (it is never stepped).
	area->hop_solid->set_position(to_hop(area->transform.origin));
	area->hop_solid->set_orientation(to_hop_orientation(area->transform.basis));
	area->hop_solid->deactivate();
	// World bound changed — the area broadphase must see the new bounds next query.
	mark_area_bvh_dirty(area);
}

// Areas move constantly — every per-bone hitbox rides an animated skeleton — so this is
// a refit, not a rebuild. mark_dirty() would re-sort and rebuild the whole area tree on
// the next query, which profiled as more expensive than querying it.
void HopPhysicsServer::mark_area_bvh_dirty(HopAreaData *area) {
	HopSpaceData *space = space_owner.get_or_null(area->space_rid);
	if (space) space->area_bvh.mark_dynamic_moved();
}

void HopPhysicsServer::add_area_to_space(HopAreaData *area, HopSpaceData *space) {
	rebuild_area_shapes(area); // ensures the solid exists and its shapes are built
	// Dynamic bucket: areas are refit in place when they move. Registering them static
	// meant any one moving area invalidated the entire tree and forced a full rebuild.
	space->area_bvh.add_solid(area->hop_solid.get(), /*is_static=*/false);
}

void HopPhysicsServer::remove_area_from_space(HopAreaData *area) {
	if (!area->hop_solid) return;
	HopSpaceData *space = space_owner.get_or_null(area->space_rid);
	if (space) space->area_bvh.remove_solid(area->hop_solid.get());
}

void HopPhysicsServer::_body_set_space(const RID &p_body, const RID &p_space) {
	HopBodyData *body = body_owner.get_or_null(p_body);
	if (!body) return;

	// Remove from old space
	if (body->space_rid.is_valid()) {
		remove_body_from_space(body);
	}

	body->space_rid = p_space;

	// Add to new space
	if (p_space.is_valid()) {
		HopSpaceData *space = space_owner.get_or_null(p_space);
		if (space) {
			add_body_to_space(body, space);
		}
	}
}

RID HopPhysicsServer::_body_get_space(const RID &p_body) const {
	HopBodyData *body = body_owner.get_or_null(p_body);
	return body ? body->space_rid : RID();
}

void HopPhysicsServer::_body_set_mode(const RID &p_body, PhysicsServer3D::BodyMode p_mode) {
	HopBodyData *body = body_owner.get_or_null(p_body);
	if (!body) return;
	const bool was_kinematic = body->mode == PhysicsServer3D::BODY_MODE_KINEMATIC;
	if (p_mode != body->mode) {
		body->stepped = false;  // e.g. an unfrozen item: its last stepped pose is stale
		body->kinematic_reported = false;
	}
	body->mode = p_mode;

	// Becoming KINEMATIC: the first sweep starts from where the body is now, not from
	// wherever it last was under another mode — a body that has been simulating, or one
	// posed bone by bone before it is handed over, would otherwise be swept across that
	// whole gap in one step and arrive carrying the velocity to match.
	if (!was_kinematic && p_mode == PhysicsServer3D::BODY_MODE_KINEMATIC)
		body->sweep_prev_transform = body->transform;

	if (body->hop_solid) {
		if (body->mode == PhysicsServer3D::BODY_MODE_STATIC) {
			body->hop_solid->set_infinite_mass();
			body->hop_solid->set_coefficient_of_gravity(scalar_from_int<hop_scalar>(0));
			body->hop_solid->set_velocity(hop::vec3<hop_scalar>(scalar_from_int<hop_scalar>(0), scalar_from_int<hop_scalar>(0), scalar_from_int<hop_scalar>(0)));
			body->hop_solid->deactivate();
		} else if (body->mode == PhysicsServer3D::BODY_MODE_KINEMATIC) {
			// Kinematic bodies: infinite mass, no gravity, no self-propulsion in hop.
			// Stay active so dynamic bodies collide with them; position is driven by
			// Godot each frame via _body_set_state(TRANSFORM). hop must never integrate
			// their position, so we keep their hop velocity at zero (the _step loop
			// prescribes a per-frame velocity to sweep them, then snaps it back).
			body->hop_solid->set_infinite_mass();
			body->hop_solid->set_coefficient_of_gravity(scalar_from_int<hop_scalar>(0));
			body->hop_solid->set_velocity(hop::vec3<hop_scalar>(scalar_from_int<hop_scalar>(0), scalar_from_int<hop_scalar>(0), scalar_from_int<hop_scalar>(0)));
			body->hop_solid->activate();
		} else {
			body->hop_solid->set_mass(to_hop_scalar(body->mass));
			body->hop_solid->set_coefficient_of_gravity(to_hop_scalar(body->gravity_scale));
			body->hop_solid->activate();
			// Re-derive inertia for the new mode now, so toggling lock_rotation
			// (RIGID <-> RIGID_LINEAR) takes effect without waiting on a mass re-send.
			update_body_inertia(body);
		}

		// KINEMATIC (player) → sweep-and-slide; STATIC/RIGID → speculative solve.
		apply_contact_mode(body);
		apply_rolling_friction(body);

		// Re-register with the BVH manager — static/dynamic classification may have changed.
		if (body->space_rid.is_valid()) {
			HopSpaceData *space = space_owner.get_or_null(body->space_rid);
			if (space) {
				space->bvh_manager.remove_solid(body->hop_solid.get());
				space->bvh_manager.add_solid(body->hop_solid.get(),
					body->mode == PhysicsServer3D::BODY_MODE_STATIC);
			}
		}
	}
}

PhysicsServer3D::BodyMode HopPhysicsServer::_body_get_mode(const RID &p_body) const {
	HopBodyData *body = body_owner.get_or_null(p_body);
	return body ? body->mode : PhysicsServer3D::BODY_MODE_STATIC;
}

void HopPhysicsServer::_body_add_shape(const RID &p_body, const RID &p_shape, const Transform3D &p_transform, bool p_disabled) {
	HopBodyData *body = body_owner.get_or_null(p_body);
	if (!body) return;
	body->shapes.push_back({ p_shape, p_transform, p_disabled, nullptr });
	if (body->space_rid.is_valid()) {
		rebuild_body_shapes(body);
	}
}

void HopPhysicsServer::_body_set_shape(const RID &p_body, int32_t p_shape_idx, const RID &p_shape) {
	HopBodyData *body = body_owner.get_or_null(p_body);
	if (!body || p_shape_idx < 0 || p_shape_idx >= (int32_t)body->shapes.size()) return;
	body->shapes[p_shape_idx].shape_rid = p_shape;
	if (body->space_rid.is_valid()) rebuild_body_shapes(body);
}

void HopPhysicsServer::_body_set_shape_transform(const RID &p_body, int32_t p_shape_idx, const Transform3D &p_transform) {
	HopBodyData *body = body_owner.get_or_null(p_body);
	if (!body || p_shape_idx < 0 || p_shape_idx >= (int32_t)body->shapes.size()) return;
	body->shapes[p_shape_idx].local_xform = p_transform;
	if (body->space_rid.is_valid()) rebuild_body_shapes(body);
}

void HopPhysicsServer::_body_set_shape_disabled(const RID &p_body, int32_t p_shape_idx, bool p_disabled) {
	HopBodyData *body = body_owner.get_or_null(p_body);
	if (!body || p_shape_idx < 0 || p_shape_idx >= (int32_t)body->shapes.size()) return;
	body->shapes[p_shape_idx].disabled = p_disabled;
	if (body->space_rid.is_valid()) rebuild_body_shapes(body);
}

int32_t HopPhysicsServer::_body_get_shape_count(const RID &p_body) const {
	HopBodyData *body = body_owner.get_or_null(p_body);
	return body ? (int32_t)body->shapes.size() : 0;
}

RID HopPhysicsServer::_body_get_shape(const RID &p_body, int32_t p_shape_idx) const {
	HopBodyData *body = body_owner.get_or_null(p_body);
	if (!body || p_shape_idx < 0 || p_shape_idx >= (int32_t)body->shapes.size()) return RID();
	return body->shapes[p_shape_idx].shape_rid;
}

Transform3D HopPhysicsServer::_body_get_shape_transform(const RID &p_body, int32_t p_shape_idx) const {
	HopBodyData *body = body_owner.get_or_null(p_body);
	if (!body || p_shape_idx < 0 || p_shape_idx >= (int32_t)body->shapes.size()) return Transform3D();
	return body->shapes[p_shape_idx].local_xform;
}

void HopPhysicsServer::_body_remove_shape(const RID &p_body, int32_t p_shape_idx) {
	HopBodyData *body = body_owner.get_or_null(p_body);
	if (!body || p_shape_idx < 0 || p_shape_idx >= (int32_t)body->shapes.size()) return;
	body->shapes.erase(body->shapes.begin() + p_shape_idx);
	if (body->space_rid.is_valid()) rebuild_body_shapes(body);
}

void HopPhysicsServer::_body_clear_shapes(const RID &p_body) {
	HopBodyData *body = body_owner.get_or_null(p_body);
	if (!body) return;
	body->shapes.clear();
	if (body->hop_solid) body->hop_solid->remove_all_shapes();
}

void HopPhysicsServer::_body_attach_object_instance_id(const RID &p_body, uint64_t p_id) {
	HopBodyData *body = body_owner.get_or_null(p_body);
	if (body) body->object_instance_id = p_id;
}

uint64_t HopPhysicsServer::_body_get_object_instance_id(const RID &p_body) const {
	HopBodyData *body = body_owner.get_or_null(p_body);
	return body ? body->object_instance_id : 0;
}

void HopPhysicsServer::_body_set_enable_continuous_collision_detection(const RID &p_body, bool p_enable) {
	HopBodyData *body = body_owner.get_or_null(p_body);
	if (body) body->ccd_enabled = p_enable;
}

bool HopPhysicsServer::_body_is_continuous_collision_detection_enabled(const RID &p_body) const {
	HopBodyData *body = body_owner.get_or_null(p_body);
	return body ? body->ccd_enabled : false;
}

void HopPhysicsServer::_body_set_collision_layer(const RID &p_body, uint32_t p_layer) {
	HopBodyData *body = body_owner.get_or_null(p_body);
	if (!body) return;
	body->collision_layer = p_layer;
	if (body->hop_solid) body->hop_solid->set_collision_scope(p_layer);
}

uint32_t HopPhysicsServer::_body_get_collision_layer(const RID &p_body) const {
	HopBodyData *body = body_owner.get_or_null(p_body);
	return body ? body->collision_layer : 0;
}

void HopPhysicsServer::_body_set_collision_mask(const RID &p_body, uint32_t p_mask) {
	HopBodyData *body = body_owner.get_or_null(p_body);
	if (!body) return;
	body->collision_mask = p_mask;
	if (body->hop_solid) body->hop_solid->set_collide_with_scope(p_mask);
}

uint32_t HopPhysicsServer::_body_get_collision_mask(const RID &p_body) const {
	HopBodyData *body = body_owner.get_or_null(p_body);
	return body ? body->collision_mask : 0;
}

void HopPhysicsServer::_body_set_collision_priority(const RID &p_body, float p_priority) {
	HopBodyData *body = body_owner.get_or_null(p_body);
	if (body) body->collision_priority = p_priority;
}

float HopPhysicsServer::_body_get_collision_priority(const RID &p_body) const {
	HopBodyData *body = body_owner.get_or_null(p_body);
	return body ? body->collision_priority : 1.0f;
}

void HopPhysicsServer::_body_set_user_flags(const RID &p_body, uint32_t p_flags) {
	HopBodyData *body = body_owner.get_or_null(p_body);
	if (body) body->user_flags = p_flags;
}

uint32_t HopPhysicsServer::_body_get_user_flags(const RID &p_body) const {
	HopBodyData *body = body_owner.get_or_null(p_body);
	return body ? body->user_flags : 0;
}

void HopPhysicsServer::_body_set_param(const RID &p_body, PhysicsServer3D::BodyParameter p_param, const Variant &p_value) {
	HopBodyData *body = body_owner.get_or_null(p_body);
	if (!body) return;
	switch (p_param) {
		case PhysicsServer3D::BODY_PARAM_BOUNCE: {
			body->bounce = p_value;
			if (body->hop_solid) {
				hop::material<hop_scalar> m = body->hop_solid->get_material();
				m.restitution = to_hop_scalar(body->bounce);
				body->hop_solid->set_material(m);
			}
		} break;
		case PhysicsServer3D::BODY_PARAM_FRICTION: {
			body->friction = p_value;
			if (body->hop_solid) {
				hop::material<hop_scalar> m = body->hop_solid->get_material();
				m.static_friction = m.dynamic_friction = to_hop_scalar(body->friction);
				body->hop_solid->set_material(m);
			}
		} break;
		case PhysicsServer3D::BODY_PARAM_MASS: {
			body->mass = p_value;
			if (body->hop_solid && !body->is_static_or_kinematic()) {
				body->hop_solid->set_mass(to_hop_scalar(body->mass));
				update_body_inertia(body); // keep auto inertia in step with mass
			}
		} break;
		case PhysicsServer3D::BODY_PARAM_INERTIA: {
			// Explicit inertia from the game (Vector3 principal diagonal). A zero
			// vector means "let the engine compute it" (Godot's convention), so we
			// fall back to auto-compute; any non-zero value pins it (custom_inertia).
			Vector3 I = p_value;
			body->custom_inertia = I.length_squared() > 0.0f;
			if (body->hop_solid && !body->is_static_or_kinematic()) {
				if (body->custom_inertia)
					body->hop_solid->set_inertia(to_hop(I));
				else
					update_body_inertia(body);
			}
		} break;
		case PhysicsServer3D::BODY_PARAM_GRAVITY_SCALE: {
			body->gravity_scale = p_value;
			if (body->hop_solid) body->hop_solid->set_coefficient_of_gravity(to_hop_scalar(body->gravity_scale));
		} break;
		case PhysicsServer3D::BODY_PARAM_LINEAR_DAMP_MODE: break; // stored but not used differently
		case PhysicsServer3D::BODY_PARAM_ANGULAR_DAMP_MODE: break;
		case PhysicsServer3D::BODY_PARAM_LINEAR_DAMP: {
			body->linear_damp = p_value;
			if (body->hop_solid) body->hop_solid->set_coefficient_of_effective_drag(to_hop_scalar(body->linear_damp));
		} break;
		case PhysicsServer3D::BODY_PARAM_ANGULAR_DAMP: {
			body->angular_damp = p_value;
			if (body->hop_solid) body->hop_solid->set_coefficient_of_angular_damping(to_hop_scalar(body->angular_damp));
		} break;
		default: break;
	}
}

Variant HopPhysicsServer::_body_get_param(const RID &p_body, PhysicsServer3D::BodyParameter p_param) const {
	HopBodyData *body = body_owner.get_or_null(p_body);
	if (!body) return Variant();
	switch (p_param) {
		case PhysicsServer3D::BODY_PARAM_BOUNCE: return body->bounce;
		case PhysicsServer3D::BODY_PARAM_FRICTION: return body->friction;
		case PhysicsServer3D::BODY_PARAM_MASS: return body->mass;
		case PhysicsServer3D::BODY_PARAM_GRAVITY_SCALE: return body->gravity_scale;
		case PhysicsServer3D::BODY_PARAM_LINEAR_DAMP: return body->linear_damp;
		case PhysicsServer3D::BODY_PARAM_ANGULAR_DAMP: return body->angular_damp;
		case PhysicsServer3D::BODY_PARAM_INERTIA:
			return body->hop_solid ? to_godot(body->hop_solid->get_inertia()) : Vector3();
		default: return Variant();
	}
}

void HopPhysicsServer::_body_reset_mass_properties(const RID &p_body) {
	// Godot's "recompute inertia from shapes+mass". Drop any custom inertia and
	// re-derive; mass itself is handled directly via BODY_PARAM_MASS.
	HopBodyData *body = body_owner.get_or_null(p_body);
	if (!body) return;
	body->custom_inertia = false;
	update_body_inertia(body);
}

void HopPhysicsServer::update_body_inertia(HopBodyData *body) {
	if (!body || !body->hop_solid || body->is_static_or_kinematic())
		return;
	// lock_rotation: Godot maps RigidBody3D.lock_rotation onto BODY_MODE_RIGID_LINEAR
	// (rigid translation, rotation locked). Zero the inertia so inv_inertia==0 and
	// rotates_dynamically() stays false — the body is pushed/integrated linearly but
	// never tumbles, matching GodotPhysics. Overrides custom inertia, as lock_rotation
	// does in Godot (a locked body never spins regardless of its inertia tensor).
	if (body->mode == PhysicsServer3D::BODY_MODE_RIGID_LINEAR) {
		body->hop_solid->set_inertia(hop::vec3<hop_scalar>{}); // zero ⇒ inv_inertia 0 ⇒ never spins
		return;
	}
	if (body->custom_inertia)
		return;
	if (body->mass <= 0.0f)
		return;
	// local_bound_ encloses the (scale-baked) collision shapes; treat it as a solid
	// box. Zero extent (no shapes yet) → zero inertia → no spin until shapes exist;
	// the per-step lazy init in _step retries once they do.
	body->hop_solid->set_inertia(aabb_box_inertia(body->hop_solid->get_local_bound(), body->mass));
}

void HopPhysicsServer::_body_set_state(const RID &p_body, PhysicsServer3D::BodyState p_state, const Variant &p_value) {
	HopBodyData *body = body_owner.get_or_null(p_body);
	if (!body) return;
	switch (p_state) {
		case PhysicsServer3D::BODY_STATE_TRANSFORM: {
			Transform3D old_transform = body->transform;
			body->transform = p_value;
			// The step this mover is taking, known the moment its new pose is. A rider
			// querying later in this same frame has to be answered against it, not
			// against last frame's (see record_owner_motion). Measured from the start of
			// the pending sweep, so repeated sets in one frame stay relative to it.
			// Only a body with a solid can carry anything, and only a kinematic one is
			// read as a carrier, so nothing else pays for this.
			if (body->mode == PhysicsServer3D::BODY_MODE_KINEMATIC && body->hop_solid)
				record_owner_motion(body, body->sweep_prev_transform, body->transform);
			if (body->hop_solid) {
				// Place the solid now, in every mode. A KINEMATIC body is still swept
				// by _step rather than teleported — _step keeps the start point of the
				// sweep in sweep_prev_transform and rewinds the solid to it — but
				// between two steps the solid has to stand where the body stands: a
				// shape query, a ray or an area pairing that runs in the frame a body
				// was placed would otherwise look for it at the last place it was
				// stepped, and miss it.
				body->hop_solid->set_position(to_hop(body->transform.origin));

				// Static rotation: a rotation change just updates the solid's
				// orientation (cheap — no geometry rebake; the narrowphase honors
				// it directly). Scale is still baked into the shapes, so a scale
				// change requires a rebuild.
				if (!body->transform.basis.is_equal_approx(old_transform.basis)) {
					if (!body->transform.basis.get_scale().is_equal_approx(
					        old_transform.basis.get_scale())) {
						rebuild_body_shapes(body);
					}
					body->hop_solid->set_orientation(
					    to_hop_orientation(body->transform.basis));
				}

				// set_position calls activate() — re-deactivate static bodies
				if (body->mode == PhysicsServer3D::BODY_MODE_STATIC) {
					body->hop_solid->deactivate();
					// hop takes a static solid to stay put: what sleeps on it has to be woken.
					HopSpaceData *space = space_owner.get_or_null(body->space_rid);
					if (space && body->transform != old_transform) {
						mark_body_bvh_dirty(body, space);
						space->simulator->wake_touching(body->hop_solid.get());
					}
				}
			}
		} break;
		case PhysicsServer3D::BODY_STATE_LINEAR_VELOCITY: {
			body->linear_velocity = p_value;
			// Kinematic bodies are position-controlled by game script; hop must not
			// integrate their velocity, so only push to hop_solid for dynamic bodies.
			if (body->hop_solid && body->mode != PhysicsServer3D::BODY_MODE_KINEMATIC)
				body->hop_solid->set_velocity(to_hop(body->linear_velocity));
		} break;
		case PhysicsServer3D::BODY_STATE_ANGULAR_VELOCITY: {
			body->angular_velocity = p_value;
			// A directly-set ω on a dynamic body seeds its integrated spin.
			// Kinematic carry ω is still derived from the per-frame orientation delta
			// in _step (not this setter), so only push for dynamic bodies.
			if (body->hop_solid && body->mode != PhysicsServer3D::BODY_MODE_KINEMATIC)
				body->hop_solid->set_angular_velocity(to_hop(body->angular_velocity));
		} break;
		case PhysicsServer3D::BODY_STATE_SLEEPING: {
			body->sleeping = p_value;
			if (body->hop_solid) {
				if (body->sleeping) body->hop_solid->deactivate();
				else body->hop_solid->activate();
			}
		} break;
		case PhysicsServer3D::BODY_STATE_CAN_SLEEP: {
			body->can_sleep = p_value;
			if (body->hop_solid)
				body->hop_solid->set_stay_active(!body->can_sleep);
		} break;
		default: break;
	}
}

Variant HopPhysicsServer::_body_get_state(const RID &p_body, PhysicsServer3D::BodyState p_state) const {
	HopBodyData *body = body_owner.get_or_null(p_body);
	if (!body) return Variant();
	switch (p_state) {
		case PhysicsServer3D::BODY_STATE_TRANSFORM: return body->transform;
		case PhysicsServer3D::BODY_STATE_LINEAR_VELOCITY: return body->linear_velocity;
		case PhysicsServer3D::BODY_STATE_ANGULAR_VELOCITY: return body->angular_velocity;
		case PhysicsServer3D::BODY_STATE_SLEEPING: return body->sleeping;
		case PhysicsServer3D::BODY_STATE_CAN_SLEEP: return body->can_sleep;
		default: return Variant();
	}
}

void HopPhysicsServer::_body_apply_central_impulse(const RID &p_body, const Vector3 &p_impulse) {
	HopBodyData *body = body_owner.get_or_null(p_body);
	if (!body || !body->hop_solid || body->is_static_or_kinematic()) return;
	// impulse = mass * delta_v => delta_v = impulse / mass
	float m = body->mass;
	if (m > 0.0f) {
		Vector3 dv = p_impulse / m;
		body->linear_velocity += dv;
		body->hop_solid->set_velocity(to_hop(body->linear_velocity));
	}
}

void HopPhysicsServer::_body_apply_impulse(const RID &p_body, const Vector3 &p_impulse, const Vector3 &p_position) {
	// hop has no rotation, so position is ignored — just apply central impulse
	_body_apply_central_impulse(p_body, p_impulse);
}

void HopPhysicsServer::_body_apply_torque_impulse(const RID &p_body, const Vector3 &p_impulse) {
	// An angular impulse J changes angular momentum by J, so Δω = I⁻¹·J.
	// I⁻¹ is diagonal in the body frame, so rotate J in by Rᵀ, divide, rotate back.
	HopBodyData *body = body_owner.get_or_null(p_body);
	if (!body || !body->hop_solid || body->is_static_or_kinematic() || !body->hop_solid->rotates_dynamically()) return;
	hop::vec3<hop_scalar> dw; // Δω = I⁻¹·J (world), via the shared body-frame round-trip
	hop::apply_inv_inertia_world(body->hop_solid.get(), to_hop(p_impulse), dw);
	hop::vec3<hop_scalar> w = body->hop_solid->get_angular_velocity();
	hop::add(w, dw);
	body->hop_solid->set_angular_velocity(w);
}

void HopPhysicsServer::_body_apply_central_force(const RID &p_body, const Vector3 &p_force) {
	HopBodyData *body = body_owner.get_or_null(p_body);
	if (!body || !body->hop_solid || body->is_static_or_kinematic()) return;
	body->hop_solid->add_force(to_hop(p_force));
}

void HopPhysicsServer::_body_apply_force(const RID &p_body, const Vector3 &p_force, const Vector3 &p_position) {
	_body_apply_central_force(p_body, p_force);
}

void HopPhysicsServer::_body_apply_torque(const RID &p_body, const Vector3 &p_torque) {
	// A one-step world-frame torque; hop integrates ω += I⁻¹·τ·dt and
	// clears it each step (body-frame conversion handled in integrate_angular).
	HopBodyData *body = body_owner.get_or_null(p_body);
	if (!body || !body->hop_solid || body->is_static_or_kinematic()) return;
	body->hop_solid->add_torque(to_hop(p_torque));
}

void HopPhysicsServer::_body_add_constant_central_force(const RID &p_body, const Vector3 &p_force) {
	HopBodyData *body = body_owner.get_or_null(p_body);
	if (body) body->constant_force += p_force;
}

void HopPhysicsServer::_body_add_constant_force(const RID &p_body, const Vector3 &p_force, const Vector3 &p_position) {
	_body_add_constant_central_force(p_body, p_force);
}

void HopPhysicsServer::_body_add_constant_torque(const RID &p_body, const Vector3 &p_torque) {
	HopBodyData *body = body_owner.get_or_null(p_body);
	if (body) body->constant_torque += p_torque;
}

void HopPhysicsServer::_body_set_constant_force(const RID &p_body, const Vector3 &p_force) {
	HopBodyData *body = body_owner.get_or_null(p_body);
	if (body) body->constant_force = p_force;
}

Vector3 HopPhysicsServer::_body_get_constant_force(const RID &p_body) const {
	HopBodyData *body = body_owner.get_or_null(p_body);
	return body ? body->constant_force : Vector3();
}

void HopPhysicsServer::_body_set_constant_torque(const RID &p_body, const Vector3 &p_torque) {
	HopBodyData *body = body_owner.get_or_null(p_body);
	if (body) body->constant_torque = p_torque;
}

Vector3 HopPhysicsServer::_body_get_constant_torque(const RID &p_body) const {
	HopBodyData *body = body_owner.get_or_null(p_body);
	return body ? body->constant_torque : Vector3();
}

void HopPhysicsServer::_body_set_axis_velocity(const RID &p_body, const Vector3 &p_axis_velocity) {
	HopBodyData *body = body_owner.get_or_null(p_body);
	if (!body) return;
	Vector3 axis = p_axis_velocity.normalized();
	float proj = body->linear_velocity.dot(axis);
	body->linear_velocity += (p_axis_velocity.length() - proj) * axis;
	if (body->hop_solid) body->hop_solid->set_velocity(to_hop(body->linear_velocity));
}

void HopPhysicsServer::_body_set_axis_lock(const RID &p_body, PhysicsServer3D::BodyAxis p_axis, bool p_lock) {
	// No-op: hop doesn't support axis locking
}

bool HopPhysicsServer::_body_is_axis_locked(const RID &p_body, PhysicsServer3D::BodyAxis p_axis) const {
	return false;
}

void HopPhysicsServer::_body_add_collision_exception(const RID &p_body, const RID &p_excepted_body) {
	HopBodyData *body = body_owner.get_or_null(p_body);
	if (body) body->collision_exceptions.push_back(p_excepted_body);
}

void HopPhysicsServer::_body_remove_collision_exception(const RID &p_body, const RID &p_excepted_body) {
	HopBodyData *body = body_owner.get_or_null(p_body);
	if (!body) return;
	auto &vec = body->collision_exceptions;
	vec.erase(std::remove(vec.begin(), vec.end(), p_excepted_body), vec.end());
}

TypedArray<RID> HopPhysicsServer::_body_get_collision_exceptions(const RID &p_body) const {
	TypedArray<RID> result;
	HopBodyData *body = body_owner.get_or_null(p_body);
	if (body) {
		for (const RID &r : body->collision_exceptions) {
			result.push_back(r);
		}
	}
	return result;
}

void HopPhysicsServer::_body_set_max_contacts_reported(const RID &p_body, int32_t p_amount) {
	HopBodyData *body = body_owner.get_or_null(p_body);
	if (body) body->max_contacts_reported = p_amount;
}

int32_t HopPhysicsServer::_body_get_max_contacts_reported(const RID &p_body) const {
	HopBodyData *body = body_owner.get_or_null(p_body);
	return body ? body->max_contacts_reported : 0;
}

void HopPhysicsServer::_body_set_contacts_reported_depth_threshold(const RID &p_body, float p_threshold) {
	HopBodyData *body = body_owner.get_or_null(p_body);
	if (body) body->contacts_depth_threshold = p_threshold;
}

float HopPhysicsServer::_body_get_contacts_reported_depth_threshold(const RID &p_body) const {
	HopBodyData *body = body_owner.get_or_null(p_body);
	return body ? body->contacts_depth_threshold : 0.0f;
}

void HopPhysicsServer::_body_set_omit_force_integration(const RID &p_body, bool p_enable) {
	HopBodyData *body = body_owner.get_or_null(p_body);
	if (body) body->omit_force_integration = p_enable;
}

bool HopPhysicsServer::_body_is_omitting_force_integration(const RID &p_body) const {
	HopBodyData *body = body_owner.get_or_null(p_body);
	return body ? body->omit_force_integration : false;
}

void HopPhysicsServer::_body_set_state_sync_callback(const RID &p_body, const Callable &p_callable) {
	HopBodyData *body = body_owner.get_or_null(p_body);
	if (!body) return;
	body->state_sync_callback = p_callable;
	body->kinematic_reported = false;
}

void HopPhysicsServer::_body_set_force_integration_callback(const RID &p_body, const Callable &p_callable, const Variant &p_userdata) {
	HopBodyData *body = body_owner.get_or_null(p_body);
	if (!body) return;
	body->force_integration_callback = p_callable;
	body->force_integration_userdata = p_userdata;
}

void HopPhysicsServer::_body_set_ray_pickable(const RID &p_body, bool p_enable) {
	HopBodyData *body = body_owner.get_or_null(p_body);
	if (body) body->ray_pickable = p_enable;
}

bool HopPhysicsServer::_body_test_motion(const RID &p_body, const Transform3D &p_from, const Vector3 &p_motion, float p_margin, int32_t p_max_collisions, bool p_collide_separation_ray, bool p_recovery_as_collision, PhysicsServer3DExtensionMotionResult *p_result) const {
	HopBodyData *body = body_owner.get_or_null(p_body);
	if (!body || !body->hop_solid) return false;

	HopSpaceData *space = space_owner.get_or_null(body->space_rid);
	if (!space) return false;

	// This drives CharacterBody3D.move_and_slide().  For clean wall sliding it
	// must, like Godot's own physics: (1) depenetrate the body from anything it
	// currently overlaps (recovery), (2) leave a `margin`-sized gap between the
	// body and the wall it stops against (so the next slide step doesn't start
	// flush and immediately re-collide at t=0), and (3) report distinct
	// safe/unsafe fractions plus the recovery depth.
	hop::vec3<hop_scalar> orig_pos = body->hop_solid->get_position();

	// p_from is the full transform to test from, not just a position: move_and_slide
	// can probe a rotation the body's committed transform doesn't have yet. Pose the
	// solid to match for the duration of the query (it is restored with the position
	// below, since this is a const query). Scale is deliberately not applied — that
	// lives in the shape geometry and would mean a rebuild.
	// The quaternion, not the mat3, is what gets restored: set_orientation re-derives
	// orientation_q_ from the matrix, and under fixed-point that mat3→quat round trip
	// loses precision off a spinning body's integrated orientation — once per
	// move_and_slide, which accumulates.
	hop::quat<hop_scalar> orig_orient_q = body->hop_solid->get_orientation_quat();
	hop::mat3<hop_scalar> from_orient = to_hop_orientation(p_from.basis);
	const bool repose = from_orient != body->hop_solid->get_orientation();
	if (repose)
		body->hop_solid->set_orientation(from_orient);

	float margin = std::max(p_margin, 0.0f);
	// The resting gap: never leave a mover EXACTLY on a surface.
	//
	// Contents is a strict d < 0, so a point on a plane is inside neither solid that
	// plane bounds. A wall standing on a floor shares one plane once both are expanded
	// for a hull, so a mover resting there is in neither and sweeps through the wall.
	// GoldSrc avoids this by keeping every trace crosspoint DIST_EPSILON off its plane;
	// this restores the invariant for positions that did not come from a trace endpoint
	// (a carry, a snap, a teleport).
	//
	// It has to clear DIST_EPSILON, not merely be nonzero. A hull trace whose start sits
	// inside that band answers EVERY direction with fraction zero — including straight
	// back out — so a body parked there cannot move, cannot fall, and reports a
	// zero-depth support normal that its mover reads as standing on the ground. A fixed
	// 1e-4 m was four times too small at WizardWars' 0.025 m per unit: a monster that
	// slid flush into a wall was parked 0.004 units off it, inside a band 0.0156 units
	// wide, and froze there in mid-air for the rest of the round. Measured by shifting a
	// 32x32x72 hull off three such spots on ww_2fort a step at a time: paralysed at and
	// below 0.004 units, free from 0.0156 (STUCK_SLOP) onward, in whichever single
	// direction was open.
	//
	// bsp_surface_clearance is DIST_EPSILON in metres for the maps in play, recorded when
	// their hulls are built, and 0 when nothing uses a BSP hull — the band belongs to that
	// trace, so bodies that never meet one keep the hair they always had.
	float touch_eps = std::max(margin * 0.1f, 1e-4f);
	touch_eps = std::max(touch_eps, (float)bsp_surface_clearance);

	// --- (1) Recovery: iteratively push out of any static overlap ---
	//
	// Each iteration resolves the deepest overlap and re-probes, so successive passes
	// walk the surfaces a body is wedged between one at a time: for a rider jammed into
	// the corner where ww_golem's cockpit deck meets its rear wall, pass one is the wall
	// and pass two is the deck. That sequence is a contact MANIFOLD, and the only thing
	// missing was that we threw it away — the old code kept the LAST pass's normal beside
	// the MAX pass's depth and reported the pair as one contact. Those come from
	// different surfaces: that rider was reported as the wall's normal carrying the
	// deck's 6-unit depth, a contact belonging to neither.
	//
	// So keep two matched (normal, depth, body) pairs instead, split by whether the
	// surface supports the body against gravity. Callers ask genuinely independent
	// questions of them — "am I standing on something?" and "is something pressing into
	// me?" — and in a corner both answers are yes. Collapsing to one contact forced a
	// caller to pick, and which surface it happened to get depended on which BSP hull the
	// body's size selected, so a standing player and a ducked one in the same spot
	// classified the same corner differently.
	Vector3 recover;
	float recover_depth = 0.0f;

	// Blocking contacts are kept as a SET, not a single winner. Each recovery iteration
	// resolves one surface and re-probes, so a body wedged in a corner yields one wall
	// per pass, and a caller cannot reconstruct contacts it never received — a pusher
	// handed only the side wall never learns that the rear wall is the one advancing.
	// Godot asks for max_collisions contacts for exactly this reason.
	static const int MAX_BLOCK_CONTACTS = 4;
	Vector3 block_normal[MAX_BLOCK_CONTACTS], block_pos[MAX_BLOCK_CONTACTS];
	float block_depth[MAX_BLOCK_CONTACTS] = { 0.0f, 0.0f, 0.0f, 0.0f };
	HopBodyData *block_body[MAX_BLOCK_CONTACTS] = { nullptr, nullptr, nullptr, nullptr };
	int block_count = 0;

	Vector3 support_normal, support_pos;
	float support_depth = 0.0f;
	HopBodyData *support_body = nullptr;

	// Which way is "held up against gravity". Matches the ground probe below, and the
	// 0.7 threshold is the same one CharacterBody3D's default floor angle lands on, so
	// hop's split agrees with how the caller will classify the contact anyway.
	Vector3 gvec = to_godot(space->simulator->get_config().gravity);
	float glen = gvec.length();
	Vector3 up_dir = glen > 0.0f ? -gvec / glen : Vector3(0, 1, 0);

	// Tell the BSP push-out that this is a depenetration, for the span of the recovery
	// probes only. A buried mover's way OUT is the way it came IN, and which way that was
	// cannot be read off the geometry — see `prefer` on hopbsp::hull_push_out, and the
	// ww_golem cockpit case recorded there. Cleared below so the motion cast, the ground
	// probe and every public query are answered exactly as they were before.
	depen_hint.active = true;
	depen_hint.buried = false;
	depen_hint.buried_step = hop::vec3<hop_scalar>{};

	// Whether the very first probe found p_from clear, which is the whole answer to a
	// zero-motion cast from there (see step 2).
	bool start_clear = false;
	const int MAX_RECOVER_ITERS = 4;
	for (int i = 0; i < MAX_RECOVER_ITERS; ++i) {
		Vector3 test_pos = p_from.origin + recover;
		body->hop_solid->set_position(to_hop(test_pos));

		hop::segment<hop_scalar> probe;
		probe.set_start_end(to_hop(test_pos), to_hop(test_pos));

		hop::collision<hop_scalar> overlap;
		space->simulator->trace_solid(overlap, body->hop_solid.get(), probe, mask_query(body->collision_mask));

		// time >= 1 means no static overlap at this position.
		if (to_godot_float(overlap.time) > 0.0f) {
			start_clear = i == 0 && to_godot_float(overlap.time) >= 1.0f;
			break;
		}

		// `overlap.depth` is EXACT — no margin baked in. The public trace_solid query
		// passes margin 0 down both of the simulator's paths, and this server never
		// propagates a shape's own margin into hop; only the simulator's internal
		// discovery pass inflates, and none of it runs here.
		//
		// Reading it as margin-inflated (`depth - margin`) declared anything less than a
		// margin deep to be clear, so a body something was pushing into settled at
		// exactly one margin inside — and one margin inside a wall standing on a floor
		// is past the floor's edge. Do not push a body that has nothing to depenetrate,
		// and clear the surface by a hair rather than a whole margin when it does; a
		// margin of overshoot is what used to ping-pong a body between opposing faces.
		float depth = to_godot_float(overlap.depth);
		Vector3 n = to_godot(overlap.normal);
		if (n == Vector3()) break;  // in solid with no way out; see the buried clause
		if (depth <= touch_eps) {
			// Touching, not embedded: nothing to depenetrate, but it must not be left
			// exactly ON the plane either (see `touch_eps`).
			//
			// `depth + touch_eps`, same as the deep case below — NOT `touch_eps - depth`.
			// depth is how far IN we are, so clearing by a hair means travelling the
			// penetration plus the hair; subtracting undershoots by twice the depth and
			// collapses to nothing as depth approaches touch_eps, leaving the body inside
			// the DIST_EPSILON band where the hull walk can resolve nothing.
			//
			// Then KEEP GOING: a touching contact says nothing about the other surfaces
			// the body is in, and which one this query reports first is arbitrary.
			// Breaking here made recovery a coin flip on report order. It still
			// terminates — the next probe no longer overlaps the surface just cleared.
			if (depth >= 0.0f) recover += n * (depth + touch_eps);
			continue;
		}

		HopBodyData *other = body_of(overlap.collider, overlap.collidee, body->hop_solid.get());
		if (n.dot(up_dir) > 0.7f) {
			if (depth > support_depth) {
				support_depth = depth;
				support_normal = n;
				support_pos = test_pos;
				support_body = other;
			}
		} else {
			// Same surface seen again on a later pass: keep the deeper reading rather
			// than adding a duplicate. Anything else is a distinct surface.
			int slot = -1;
			for (int j = 0; j < block_count; ++j) {
				if (n.dot(block_normal[j]) > 0.99f) { slot = j; break; }
			}
			if (slot < 0 && block_count < MAX_BLOCK_CONTACTS) slot = block_count++;
			if (slot >= 0 && depth > block_depth[slot]) {
				block_depth[slot] = depth;
				block_normal[slot] = n;
				block_pos[slot] = test_pos;
				block_body[slot] = other;
			}
		}

		// Depth plus the resting hair, not plus a margin — see above.
		recover += n * (depth + touch_eps);
		if (depth > recover_depth) recover_depth = depth;
	}
	depen_hint.active = false;

	// Enforce the resting gap (see `touch_eps`). Recovery cannot: it reports only REAL
	// penetration, and a mover exactly on a plane is not penetrating anything.
	//
	// A short sweep along gravity answers it — a mover with any gap stops partway, one
	// ON the surface stops at fraction zero. Only when recovery found nothing; a mover
	// already being pushed out does not need a nudge as well.
	if (recover == Vector3() && touch_eps > 0.0f && glen > 0.0f) {
		const Vector3 down = gvec / glen;
		// A full margin, not a hair: a start exactly on a plane is answered by backing
		// off and re-sweeping, so a hair-long probe backs off further than it travels
		// and reports the floor underfoot as absent.
		const float rest_len = std::max(margin, touch_eps * 4.0f);
		body->hop_solid->set_position(to_hop(p_from.origin));
		hop::segment<hop_scalar> rest;
		rest.set_start_end(to_hop(p_from.origin), to_hop(p_from.origin + down * rest_len));
		hop::collision<hop_scalar> touch;
		space->simulator->trace_solid(touch, body->hop_solid.get(), rest, mask_query(body->collision_mask));
		const float gap = std::min(to_godot_float(touch.time), 1.0f) * rest_len;
		if (gap < touch_eps) {
			const Vector3 tn = to_godot(touch.normal);
			recover += (tn != Vector3() ? tn : -down) * (touch_eps - gap);
		}
	}

	Vector3 from_pos = p_from.origin + recover;

	// --- (2) Cast the motion from the recovered position ---
	// Extend the probe a `margin` beyond the requested motion so we also detect a
	// surface the body is already resting within `margin` of.  Step (3) leaves the
	// body sitting `margin` above whatever it stops against (the floor, after a
	// landing).  A standing body's per-frame motion is just the gravity sliver,
	// which is smaller than that gap, so an exact-length cast misses the floor and
	// is_on_floor() flickers as the body drifts in and out of the gap.  The
	// extension is detection-only: hit distances are re-expressed against the real
	// motion below, so mid-motion wall hits and sliding are unaffected.  (Walking
	// grounding doesn't rely on this; the movement code does its own down-cast.)
	float motion_len = p_motion.length();
	Vector3 probe_motion = p_motion;
	float probe_len = motion_len;
	if (motion_len > 1e-6f) {
		probe_motion += (p_motion / motion_len) * margin;
		probe_len = motion_len + margin;
	}

	body->hop_solid->set_position(to_hop(from_pos));

	hop::segment<hop_scalar> seg;
	seg.set_start_end(to_hop(from_pos), to_hop(from_pos + probe_motion));

	// Don't blend normals across triangles for this query: a beveled normal at a
	// triangle seam makes velocity.slide() over-cancel and the body catch on flat
	// walls.  We want the crisp face normal so sliding stays smooth.  The same holds for
	// every trace below.
	constexpr bool crisp_normals = false;
	hop::collision<hop_scalar> result;
	// A zero-motion cast from a start the recovery probe already found clear is that
	// same probe again (rest_info-style callers, such as a per-tick contact probe).
	if (!(start_clear && recover == Vector3() && motion_len <= 1e-6f))
		space->simulator->trace_solid(result, body->hop_solid.get(), seg, mask_query(body->collision_mask), crisp_normals);

	// --- (2b) Ground probe: detect the floor the body is resting on, independent
	// of the motion direction.  The motion-aligned cast above only sees the floor
	// when the motion points at it; it misses it whenever the motion is tangential
	// (running/strafing along a wall) or near-zero (just landed) — which is exactly
	// when is_on_floor(), and therefore the ability to jump, would wrongly drop
	// out.  Cast a short sweep straight down (along gravity) from the recovered
	// position; a hit becomes an extra resting contact reported below.  Skipped
	// while moving against gravity so a jump reads as airborne immediately.
	bool ground_hit = false;
	Vector3 ground_point;
	Vector3 ground_normal;
	HopBodyData *ground_body = nullptr;  // the floor body (for moving-platform carry velocity)
	if (p_recovery_as_collision) {
		if (glen > 0.0f) {
			Vector3 down = gvec / glen;
			// Cover the `margin` resting gap (step 3) with slack for numerics.
			float probe_dist = std::max(margin * 2.0f, 0.02f);

			// Probe from where the motion ENDS, not from where it starts, and do it
			// whichever way the motion points.
			//
			// This used to skip the probe entirely whenever the motion had any upward
			// component, so that a jump would read as airborne on its first tick. But
			// the sign of the motion cannot tell a jump from a rider being carried
			// UPWARD by the floor they are standing on. ww_golem rises as it strides,
			// so its riders' carry is up-and-forward — and hop called them airborne for
			// it. The game gates the ride on being grounded, so the carry then stopped,
			// and the golem walked out from under a rider frozen in place: two ticks of
			// that put them behind the cockpit's rear wall and out of the golem.
			//
			// Ending position is the honest discriminator and needs no special cases. A
			// jump clears the resting gap many times over in one tick and finds nothing
			// below it. A rider lifted a fraction of that stays inside the gap of a
			// floor that rose with them. A blocked upward move never leaves, so the
			// swept fraction keeps the probe where the body really is.
			const float swept = std::min(to_godot_float(result.time), 1.0f);
			const Vector3 gfrom = from_pos + p_motion * swept;
			body->hop_solid->set_position(to_hop(gfrom));
			hop::segment<hop_scalar> gseg;
			gseg.set_start_end(to_hop(gfrom), to_hop(gfrom + down * probe_dist));
			hop::collision<hop_scalar> gres;
			space->simulator->trace_solid(gres, body->hop_solid.get(), gseg, mask_query(body->collision_mask), crisp_normals);
			if (to_godot_float(gres.time) < 1.0f) {
				ground_hit = true;
				ground_point = to_godot(gres.point);
				ground_normal = to_godot(gres.normal);
				ground_body = body_of(gres.collider, gres.collidee, body->hop_solid.get());
			}
		}
	}

	// Restore the authoritative pose (this is a const query).
	body->hop_solid->set_position(orig_pos);
	if (repose)
		body->hop_solid->set_orientation_from_quat(orig_orient_q);

	// result.time is a fraction of the (possibly extended) probe.  Convert to a
	// hit distance, then back to a fraction of the *real* motion for Godot's
	// safe/unsafe semantics — a contact found only in the margin extension lands
	// at unsafe == 1 (body doesn't advance) but is still reported below.
	float probe_time = std::min(to_godot_float(result.time), 1.0f);
	float hit_dist = probe_time * probe_len;
	float unsafe = motion_len > 1e-6f ? std::min(hit_dist / motion_len, 1.0f)
	                                  : (probe_time < 1.0f ? 0.0f : 1.0f);

	// A t==0 swept contact means the body is already flush — within the speculative
	// margin of a surface — or inside one. Either way the swept fraction is 0 and, taken
	// at face value, every move the body makes is starved, including the ones the surface
	// has nothing to do with. Depenetration is handled separately by the recovery step
	// above; this clause is about what the body is allowed to MOVE.
	//
	// Do NOT infer the answer from the contact's normal. "This contact does not block
	// me" is not "nothing blocks me": the trace stops at the FIRST t==0 overlap and
	// discards every other hit for being no nearer, so the surface the motion actually
	// drives into may never have been looked at. Instead make the question answerable —
	// a sweep that BEGINS inside solid cannot answer, so step the start out first.
	if (probe_time <= 1e-4f && motion_len > 1e-6f) {
		// Step the start out of what it is inside and ask again. A corner takes one
		// iteration per surface, hence the loop; the displacement is a penetration depth
		// (millimetres), so the fraction still describes the motion the caller asked
		// about. Seeded with `result` — the cast this clause was entered on swept this
		// exact segment from this exact origin, so re-issuing it before stepping
		// anywhere would be a guaranteed duplicate on an already expensive path.
		Vector3 origin = from_pos;
		hop::collision<hop_scalar> retry = result;
		for (int tries = 0;; ++tries) {
			if (to_godot_float(retry.time) > 0.0f || tries >= 4) break;

			// Ask for the way out with the query that HAS one. `retry` is a swept trace:
			// its normal and depth describe the hit it stopped on, which for a sweep that
			// began inside solid is not a push-out and must not be used as one — it can
			// point straight INTO the surface. The static point-segment overlap is the
			// query that answers "how far in, and which way out", same sign convention as
			// the recovery loop above.
			body->hop_solid->set_position(to_hop(origin));
			hop::segment<hop_scalar> at_rest;
			at_rest.set_start_end(to_hop(origin), to_hop(origin));
			hop::collision<hop_scalar> stuck;
			space->simulator->trace_solid(stuck, body->hop_solid.get(), at_rest,
			                              mask_query(body->collision_mask), crisp_normals);
			const Vector3 rn = to_godot(stuck.normal);
			const float rd = to_godot_float(stuck.depth);
			if (rn == Vector3() || rd <= 0.0f) break;  // no way out to follow
			origin += rn * (rd + touch_eps);

			// Stepped somewhere new — now the sweep is worth re-running.
			body->hop_solid->set_position(to_hop(origin));
			hop::segment<hop_scalar> seg2;
			seg2.set_start_end(to_hop(origin), to_hop(origin + probe_motion));
			space->simulator->trace_solid(retry, body->hop_solid.get(), seg2,
			                              mask_query(body->collision_mask), crisp_normals);
		}

		float retry_time = std::min(to_godot_float(retry.time), 1.0f);

		if (retry_time > 0.0f) {
			// The start is outside solid, so this is a real sweep: the path is clear,
			// or it stops somewhere real. Either way it is an answer the trace gave
			// rather than one inferred from a single contact normal.
			probe_time = retry_time;
			hit_dist = probe_time * probe_len;
			unsafe = motion_len > 1e-6f ? std::min(hit_dist / motion_len, 1.0f)
			                           : (probe_time < 1.0f ? 0.0f : 1.0f);
			if (probe_time < 1.0f) result.set(retry);
		} else {
			// Buried deep enough that stepping out along the push-out never freed the
			// start, so no sweep has seen the path and there is nothing to go on.
			//
			// Neither absolute is right here. Refusing the move outright is what a
			// first cut did: an embedded body could not move in ANY direction, not
			// even out of what it was stuck in, and on ww_golem that froze a rider
			// solid for a tick or two while the golem strode on and the cockpit's rear
			// wall arrived and took them. Freeing it outright is the bug at the top of
			// this clause — "I cannot see" read as "nothing is there".
			//
			// There is one motion that needs no sweep to be safe: the motion the thing
			// it is buried IN is making. A body moving WITH a solid has no motion
			// relative to that solid, so it cannot be driven through any surface of it
			// — the geometry it cannot see does not move past it. That is GoldSrc's
			// answer too, and not a trace at all: SV_PushRotate adds the pusher's step
			// to its riders by assignment and only asks afterwards whether they are
			// stuck. On ww_golem it is the difference between a rider the walking golem
			// carries and one it strides out from under.
			//
			// So the budget is how far the thing that swallowed it took this point,
			// measured along the direction asked for — never more than the caller
			// requested, and never more than the carrier itself travelled that way. A
			// request larger than the carrier's step is the carrier's share plus the
			// body's own input, and only the carrier's share is covered by the argument
			// above: the rest IS motion relative to the solid and stays unverified.
			// That is what separates this from freeing the move outright, which measured
			// as a rider walking clean through the cockpit's rear wall.
			//
			// The step is whatever the traceable reported when it answered "no way out"
			// (see hopbsp::depen_hint) — the model that actually swallowed the point,
			// exactly, rather than a guess reconstructed from the recovery contacts.
			// With nothing reported, or a carrier going nowhere, this falls back to the
			// margin that was here before. Note that the margin alone never moved
			// anything: step (3) below subtracts a whole margin from this same cap, so
			// `safe` came out exactly zero and the "work itself free over a few frames"
			// this clause used to promise never happened.
			const float cap = std::max(margin, 1e-3f);
			const Vector3 step =
				depen_hint.buried ? to_godot(depen_hint.buried_step) : Vector3();
			const float along = step.dot(p_motion) / motion_len;
			unsafe = std::min(1.0f, std::max(cap, along) / motion_len);
			probe_time = probe_len > 1e-6f
				? std::min(1.0f, (unsafe * motion_len) / probe_len) : unsafe;
		}
	}


	bool recovered = recover != Vector3();
	bool collided = probe_time < 1.0f;

	if (!collided && !recovered && !ground_hit) {
		// Free motion, no overlap.
		if (p_result) {
			p_result->travel = p_motion;
			p_result->remainder = Vector3();
			p_result->collision_safe_fraction = 1.0f;
			p_result->collision_unsafe_fraction = 1.0f;
			p_result->collision_count = 0;
			p_result->collision_depth = 0.0f;
		}
		return false;
	}

	// --- (3) Back the stopping point off by `margin` so a gap remains ---
	float safe = unsafe;
	if (collided && motion_len > 0.0f) {
		safe = (unsafe * motion_len - margin) / motion_len;
		if (safe < 0.0f) safe = 0.0f;
		if (safe > unsafe) safe = unsafe;
	}

	if (p_result) {
		Vector3 motion_travel = p_motion * safe;
		// Recovery displacement is folded into travel so the body ends up
		// depenetrated; the leftover motion is what move_and_slide will slide.
		p_result->travel = recover + motion_travel;
		p_result->remainder = p_motion - motion_travel;
		p_result->collision_safe_fraction = safe;
		p_result->collision_unsafe_fraction = unsafe;
		p_result->collision_depth = recover_depth;

		int count = 0;
		int max_collisions = p_max_collisions > 0 ? p_max_collisions : 1;

		// Fill one contact entry (other/velocity default to none for static hits).
		// Callers guarantee a non-zero normal; re-normalize it because Godot's
		// CharacterBody3D asserts a unit normal before sliding along it, and a
		// fixed-point trace can hand back one a hair off length.
		auto add_collision = [&](const Vector3 &position, const Vector3 &normal, float depth, HopBodyData *other) {
			auto &col = p_result->collisions[count];
			col.position = position;
			col.normal = normal.normalized();
			col.depth = depth;
			col.local_shape = 0;
			col.collider_shape = 0;
			col.collider = other ? other->self_rid : RID();
			col.collider_id = other ? ObjectID(other->object_instance_id) : ObjectID();
			// Velocity at the contact point (v_linear + ω × r), so a CharacterBody3D
			// rider is carried by a moving/rotating platform.
			col.collider_velocity = other
			    ? other->velocity_at_local(position - other->transform.origin)
			    : Vector3();
			count++;
		};

		// Primary contact: the wall the swept motion stops against. test_solid
		// records the hit partner in `collider` (it sets col.collider = the other
		// solid and leaves collidee null on the swept-query path), so read that —
		// falling back to collidee for any path using the opposite convention, and
		// excluding self. Without this, move_and_collide().get_collider() came back
		// null/RID(0) for every static hit (worldspawn trimesh AND brush-entity
		// convex), since the old code read the always-null collidee.
		//
		// `collided` does not guarantee `result` names a surface: the buried-deep
		// branch above caps the motion at a margin without any sweep having landed a
		// hit, so the normal can still be the zero vector it was initialized with.
		// CharacterBody3D slides velocity along whatever we report here and errors out
		// on a non-unit normal ("The normal Vector3 (0,0,0) must be normalized"), then
		// slides along a zero vector — so name the only surface a stopped sweep can be
		// sure of, the one it drove into: -motion. Every other contact below is already
		// guarded this way. The unit check also absorbs a normal that arrives slightly
		// off-length from fixed-point.
		if (collided) {
			HopBodyData *other = body_of(result.collider, result.collidee, body->hop_solid.get());
			Vector3 n = to_godot(result.normal);
			if (n == Vector3() && motion_len > 1e-6f)
				n = -p_motion / motion_len;
			if (n != Vector3())
				add_collision(to_godot(result.point), n, 0.0f, other);
		}

		// Recovery contact: report the surface we pushed out of so callers that
		// asked for it (is_on_floor / wall stability) see a stable contact.
		// Recovery contacts: the surfaces we pushed out of, kept apart so a caller can
		// ask about ground and about an obstruction independently. The blocking one goes
		// first — a caller with room for only one contact wants the surface in its way,
		// not the one holding it up, which the ground probe below reports anyway.
		// Deepest blocking contact first, so a caller with room for only one gets the
		// surface most in its way.
		for (int emitted = 0; emitted < block_count && count < max_collisions; ++emitted) {
			int best = -1;
			for (int j = 0; j < block_count; ++j) {
				if (block_normal[j] == Vector3()) continue;
				if (best < 0 || block_depth[j] > block_depth[best]) best = j;
			}
			if (best < 0) break;
			if (p_recovery_as_collision)
				add_collision(block_pos[best], block_normal[best], block_depth[best],
				              block_body[best]);
			block_normal[best] = Vector3();  // consumed
		}
		if (p_recovery_as_collision && support_normal != Vector3() && count < max_collisions) {
			add_collision(support_pos, support_normal, support_depth, support_body);
		}

		// Ground-rest contact: the floor found by the gravity-down probe, reported
		// as a zero-depth touch (it never pushes the body) so is_on_floor() stays
		// true while the swept motion is sliding along a wall or has just stopped
		// after a landing.  CharacterBody3D still classifies floor-vs-wall by angle.
		if (ground_hit && ground_normal != Vector3() && count < max_collisions) {
			add_collision(ground_point, ground_normal, 0.0f, ground_body);
		}

		// Reporting "yes, something happened" with no contact to show for it is not an
		// answer Godot can use: its callers read collisions[0] the moment the query
		// returns true, without consulting collision_count. PhysicsBody3D asks for
		// collisions[0].depth, and CharacterBody3D slides the remainder along
		// collisions[0].normal — which for a contact that was never written is the
		// zero vector, hence "The normal Vector3 (0,0,0) must be normalized" and a slide
		// along nothing that kills the rest of the move.
		//
		// A recovery-only result is how we got there: pushing out of a merely TOUCHING
		// surface, or applying the resting-gap nudge, displaces the body without
		// recording a block/support contact (neither is penetration). With no swept hit
		// and no ground probe, that returned true carrying zero contacts. It normally
		// stayed invisible because a recovery-only result also leaves remainder at
		// exactly zero, which CharacterBody3D breaks on first — until floor_stop_on_slope
		// (on by default) makes the first slide iteration cancel sliding, and
		// move_and_collide rewrites remainder from travel. The recovery displacement is
		// in travel, so the rewritten remainder is a hair long instead of zero, and the
		// slide goes ahead with a normal nobody wrote.
		//
		// So close it where the invariant belongs: whoever we are about to tell "true",
		// hand a surface. The push-out direction IS the normal of what we are touching,
		// which is the honest answer; -motion for a sweep that stopped against something
		// it could not name, and up as a last resort.
		if (count == 0 && (collided || (p_recovery_as_collision && recovered) || ground_hit)) {
			Vector3 n = recover.normalized();
			if (n == Vector3() && motion_len > 1e-6f) n = -p_motion / motion_len;
			if (n == Vector3()) n = up_dir;
			add_collision(from_pos, n, recover_depth, nullptr);
		}

		p_result->collision_count = count;
	}

	return collided || (p_recovery_as_collision && recovered) || ground_hit;
}

PhysicsDirectBodyState3D *HopPhysicsServer::_body_get_direct_state(const RID &p_body) {
	HopBodyData *body = body_owner.get_or_null(p_body);
	if (!body) return nullptr;
	if (!body->direct_state) {
		body->direct_state = memnew(HopDirectBodyState);
		body->direct_state->body = body;
		body->direct_state->server = this;
	}
	return body->direct_state;
}

// ============================================================
// Soft Body API (all stubs)
// ============================================================

RID HopPhysicsServer::_soft_body_create() { return RID(); }
void HopPhysicsServer::_soft_body_update_rendering_server(const RID &p_body, PhysicsServer3DRenderingServerHandler *p_rendering_server_handler) {}
void HopPhysicsServer::_soft_body_set_space(const RID &p_body, const RID &p_space) {}
RID HopPhysicsServer::_soft_body_get_space(const RID &p_body) const { return RID(); }
void HopPhysicsServer::_soft_body_set_ray_pickable(const RID &p_body, bool p_enable) {}
void HopPhysicsServer::_soft_body_set_collision_layer(const RID &p_body, uint32_t p_layer) {}
uint32_t HopPhysicsServer::_soft_body_get_collision_layer(const RID &p_body) const { return 0; }
void HopPhysicsServer::_soft_body_set_collision_mask(const RID &p_body, uint32_t p_mask) {}
uint32_t HopPhysicsServer::_soft_body_get_collision_mask(const RID &p_body) const { return 0; }
void HopPhysicsServer::_soft_body_add_collision_exception(const RID &p_body, const RID &p_body_b) {}
void HopPhysicsServer::_soft_body_remove_collision_exception(const RID &p_body, const RID &p_body_b) {}
TypedArray<RID> HopPhysicsServer::_soft_body_get_collision_exceptions(const RID &p_body) const { return TypedArray<RID>(); }
void HopPhysicsServer::_soft_body_set_state(const RID &p_body, PhysicsServer3D::BodyState p_state, const Variant &p_variant) {}
Variant HopPhysicsServer::_soft_body_get_state(const RID &p_body, PhysicsServer3D::BodyState p_state) const { return Variant(); }
void HopPhysicsServer::_soft_body_set_transform(const RID &p_body, const Transform3D &p_transform) {}
void HopPhysicsServer::_soft_body_set_simulation_precision(const RID &p_body, int32_t p_simulation_precision) {}
int32_t HopPhysicsServer::_soft_body_get_simulation_precision(const RID &p_body) const { return 0; }
void HopPhysicsServer::_soft_body_set_total_mass(const RID &p_body, float p_total_mass) {}
float HopPhysicsServer::_soft_body_get_total_mass(const RID &p_body) const { return 0.0f; }
void HopPhysicsServer::_soft_body_set_linear_stiffness(const RID &p_body, float p_linear_stiffness) {}
float HopPhysicsServer::_soft_body_get_linear_stiffness(const RID &p_body) const { return 0.0f; }
void HopPhysicsServer::_soft_body_set_pressure_coefficient(const RID &p_body, float p_pressure_coefficient) {}
float HopPhysicsServer::_soft_body_get_pressure_coefficient(const RID &p_body) const { return 0.0f; }
void HopPhysicsServer::_soft_body_set_damping_coefficient(const RID &p_body, float p_damping_coefficient) {}
float HopPhysicsServer::_soft_body_get_damping_coefficient(const RID &p_body) const { return 0.0f; }
void HopPhysicsServer::_soft_body_set_drag_coefficient(const RID &p_body, float p_drag_coefficient) {}
float HopPhysicsServer::_soft_body_get_drag_coefficient(const RID &p_body) const { return 0.0f; }
void HopPhysicsServer::_soft_body_set_mesh(const RID &p_body, const RID &p_mesh) {}
AABB HopPhysicsServer::_soft_body_get_bounds(const RID &p_body) const { return AABB(); }
void HopPhysicsServer::_soft_body_move_point(const RID &p_body, int32_t p_point_index, const Vector3 &p_global_position) {}
Vector3 HopPhysicsServer::_soft_body_get_point_global_position(const RID &p_body, int32_t p_point_index) const { return Vector3(); }
void HopPhysicsServer::_soft_body_remove_all_pinned_points(const RID &p_body) {}
void HopPhysicsServer::_soft_body_pin_point(const RID &p_body, int32_t p_point_index, bool p_pin) {}
bool HopPhysicsServer::_soft_body_is_point_pinned(const RID &p_body, int32_t p_point_index) const { return false; }

// ============================================================
// Joint API
// ============================================================

RID HopPhysicsServer::_joint_create() {
	auto *j = new HopJointData();
	RID rid = joint_owner.make_rid(j);
	j->self_rid = rid;
	return rid;
}

void HopPhysicsServer::_joint_clear(const RID &p_joint) {
	HopJointData *j = joint_owner.get_or_null(p_joint);
	if (!j) return;
	if (j->hop_constraint) {
		j->hop_constraint->destroy();
		j->hop_constraint.reset();
	}
	j->type = PhysicsServer3D::JOINT_TYPE_MAX;
}

// hop reads a NEGATIVE span as "no limit", which is what keeps a plain pin a plain pin.
// Godot cannot express that, so a span it hands over at or beyond half a turn is treated as
// the same thing: a cone that wide cannot be reached (a swing angle is at most pi by
// construction) and paying for the rows would be waste.
static void push_cone_twist_params(HopJointData *j) {
	if (!j->hop_constraint) return;
	const float unlimited = 3.1415927f;
	j->hop_constraint->set_swing_span(to_hop_scalar(j->cone_swing_span >= unlimited ? -1.0f : j->cone_swing_span));
	j->hop_constraint->set_twist_span(to_hop_scalar(j->cone_twist_span >= unlimited ? -1.0f : j->cone_twist_span));
	j->hop_constraint->set_limit_bias(to_hop_scalar(j->cone_bias));
	j->hop_constraint->set_limit_softness(to_hop_scalar(j->cone_softness));
	j->hop_constraint->set_limit_relaxation(to_hop_scalar(j->cone_relaxation));
}

std::shared_ptr<hop::constraint<hop_scalar>> HopPhysicsServer::_make_rigid_joint(
		HopJointData *j, const RID &p_body_A, const RID &p_body_B,
		const Vector3 &p_local_A, const Vector3 &p_local_B) {
	_joint_clear(j->self_rid);

	j->body_a = p_body_A;
	j->body_b = p_body_B;
	j->local_a = p_local_A;
	j->local_b = p_local_B;

	HopBodyData *ba = body_owner.get_or_null(p_body_A);
	HopBodyData *bb = body_owner.get_or_null(p_body_B);
	if (!ba || !bb || !ba->hop_solid || !bb->hop_solid) return nullptr;

	j->hop_constraint = std::make_shared<hop::constraint<hop_scalar>>(ba->hop_solid, bb->hop_solid);
	// A rigid pin, not a stiff spring. The spring this used to build —
	// k=100, damping=10 — was a force, and a force spring holding a limb chain up SAGS by
	// construction: it needs a stretch to produce any force at all. hop's Pass-B solver
	// enforces the pin instead, driving the relative anchor velocity to zero and taking the
	// residual separation out positionally, which is what a ragdoll needs and also what
	// lets it sleep (see constraint::is_loaded).
	j->hop_constraint->set_type(hop::constraint<hop_scalar>::type::rigid);
	j->hop_constraint->set_rest_length(to_hop_scalar(0.0f));
	// The three pin params Godot exposes, which the force-spring build stored and never read.
	// They map straight onto the rigid solve; the clamp in particular is the safety valve
	// that turns a solver blow-up into a visibly floppy corpse rather than a body launched
	// out of the map. A cone-twist has no pin params of its own in Godot's API, so it runs
	// the ball-socket half on these defaults and drives its limits from the cone knobs.
	j->hop_constraint->set_damping_constant(to_hop_scalar(j->pin_damping));
	j->hop_constraint->set_bias(to_hop_scalar(j->pin_bias));
	j->hop_constraint->set_impulse_clamp(to_hop_scalar(j->pin_impulse_clamp));
	// Pin at the joint's anchor points, not the body centers. Godot's local_A/local_B
	// are offsets in each body's local frame — exactly hop's local anchors. Off-center
	// anchors also torque a dynamic body via their lever arm.
	j->hop_constraint->set_local_anchor_a(to_hop(j->local_a));
	j->hop_constraint->set_local_anchor_b(to_hop(j->local_b));

	HopSpaceData *space = space_owner.get_or_null(ba->space_rid);
	if (space) {
		space->simulator->add_constraint(j->hop_constraint);
	}
	return j->hop_constraint;
}

void HopPhysicsServer::_joint_make_pin(const RID &p_joint, const RID &p_body_A, const Vector3 &p_local_A, const RID &p_body_B, const Vector3 &p_local_B) {
	HopJointData *j = joint_owner.get_or_null(p_joint);
	if (!j) return;
	_make_rigid_joint(j, p_body_A, p_body_B, p_local_A, p_local_B);
	j->type = PhysicsServer3D::JOINT_TYPE_PIN;
}

void HopPhysicsServer::_pin_joint_set_param(const RID &p_joint, PhysicsServer3D::PinJointParam p_param, float p_value) {
	HopJointData *j = joint_owner.get_or_null(p_joint);
	if (!j) return;
	switch (p_param) {
		case PhysicsServer3D::PIN_JOINT_BIAS: j->pin_bias = p_value; break;
		case PhysicsServer3D::PIN_JOINT_DAMPING: j->pin_damping = p_value; break;
		case PhysicsServer3D::PIN_JOINT_IMPULSE_CLAMP: j->pin_impulse_clamp = p_value; break;
		default: break;
	}
	// Godot sets params after making the joint, so push them through to a live constraint.
	if (j->hop_constraint) {
		j->hop_constraint->set_damping_constant(to_hop_scalar(j->pin_damping));
		j->hop_constraint->set_bias(to_hop_scalar(j->pin_bias));
		j->hop_constraint->set_impulse_clamp(to_hop_scalar(j->pin_impulse_clamp));
	}
}

float HopPhysicsServer::_pin_joint_get_param(const RID &p_joint, PhysicsServer3D::PinJointParam p_param) const {
	HopJointData *j = joint_owner.get_or_null(p_joint);
	if (!j) return 0.0f;
	switch (p_param) {
		case PhysicsServer3D::PIN_JOINT_BIAS: return j->pin_bias;
		case PhysicsServer3D::PIN_JOINT_DAMPING: return j->pin_damping;
		case PhysicsServer3D::PIN_JOINT_IMPULSE_CLAMP: return j->pin_impulse_clamp;
		default: return 0.0f;
	}
}

void HopPhysicsServer::_pin_joint_set_local_a(const RID &p_joint, const Vector3 &p_local_A) {
	HopJointData *j = joint_owner.get_or_null(p_joint);
	if (!j) return;
	j->local_a = p_local_A;
	if (j->hop_constraint) j->hop_constraint->set_local_anchor_a(to_hop(p_local_A));
}

Vector3 HopPhysicsServer::_pin_joint_get_local_a(const RID &p_joint) const {
	HopJointData *j = joint_owner.get_or_null(p_joint);
	return j ? j->local_a : Vector3();
}

void HopPhysicsServer::_pin_joint_set_local_b(const RID &p_joint, const Vector3 &p_local_B) {
	HopJointData *j = joint_owner.get_or_null(p_joint);
	if (!j) return;
	j->local_b = p_local_B;
	if (j->hop_constraint) j->hop_constraint->set_local_anchor_b(to_hop(p_local_B));
}

Vector3 HopPhysicsServer::_pin_joint_get_local_b(const RID &p_joint) const {
	HopJointData *j = joint_owner.get_or_null(p_joint);
	return j ? j->local_b : Vector3();
}

// Hinge, slider, 6DOF — still stubs. A cone-twist with a narrow twist span is close enough
// to a hinge for a corpse (see the ragdoll builder's joint table), and nothing in the game
// wants a slider.
void HopPhysicsServer::_joint_make_hinge(const RID &p_joint, const RID &p_body_A, const Transform3D &p_hinge_A, const RID &p_body_B, const Transform3D &p_hinge_B) {}
void HopPhysicsServer::_joint_make_hinge_simple(const RID &p_joint, const RID &p_body_A, const Vector3 &p_pivot_A, const Vector3 &p_axis_A, const RID &p_body_B, const Vector3 &p_pivot_B, const Vector3 &p_axis_B) {}
void HopPhysicsServer::_hinge_joint_set_param(const RID &p_joint, PhysicsServer3D::HingeJointParam p_param, float p_value) {}
float HopPhysicsServer::_hinge_joint_get_param(const RID &p_joint, PhysicsServer3D::HingeJointParam p_param) const { return 0.0f; }
void HopPhysicsServer::_hinge_joint_set_flag(const RID &p_joint, PhysicsServer3D::HingeJointFlag p_flag, bool p_enabled) {}
bool HopPhysicsServer::_hinge_joint_get_flag(const RID &p_joint, PhysicsServer3D::HingeJointFlag p_flag) const { return false; }
void HopPhysicsServer::_joint_make_slider(const RID &p_joint, const RID &p_body_A, const Transform3D &p_local_ref_A, const RID &p_body_B, const Transform3D &p_local_ref_B) {}
void HopPhysicsServer::_slider_joint_set_param(const RID &p_joint, PhysicsServer3D::SliderJointParam p_param, float p_value) {}
float HopPhysicsServer::_slider_joint_get_param(const RID &p_joint, PhysicsServer3D::SliderJointParam p_param) const { return 0.0f; }
// A cone-twist is a pin plus angular limits, so it builds the same rigid
// constraint _joint_make_pin does and then hands hop the spans and the joint's rest frames.
// The anchors come from the transforms' origins and the frames from their bases — Godot
// gives both halves of the joint in one Transform3D per body.
//
// Worth knowing before trying to centre a cone off a joint's rest pose: through a
// PhysicalBone3D you cannot. _reload_joint derives BOTH transforms from one world frame
// (local_a = parent.global^-1 * global * joint_offset, local_b = joint_offset), so rotating
// joint_offset turns both and the relative rest orientation stays identity. A cone built
// this way is always symmetric about the pose the ragdoll was created in. A caller driving
// the server directly can of course hand the two frames whatever it likes.
void HopPhysicsServer::_joint_make_cone_twist(const RID &p_joint, const RID &p_body_A, const Transform3D &p_local_ref_A, const RID &p_body_B, const Transform3D &p_local_ref_B) {
	HopJointData *j = joint_owner.get_or_null(p_joint);
	if (!j) return;

	// The anchors are the transforms' origins, exactly as the pin's are; the bases are the
	// joint's rest frame in each body, which is the half a pin does not have.
	auto c = _make_rigid_joint(j, p_body_A, p_body_B, p_local_ref_A.origin, p_local_ref_B.origin);
	j->type = PhysicsServer3D::JOINT_TYPE_CONE_TWIST;
	if (!c) return;
	c->set_frame_a(to_hop_orientation(p_local_ref_A.basis));
	c->set_frame_b(to_hop_orientation(p_local_ref_B.basis));
	push_cone_twist_params(j);
}

void HopPhysicsServer::_cone_twist_joint_set_param(const RID &p_joint, PhysicsServer3D::ConeTwistJointParam p_param, float p_value) {
	HopJointData *j = joint_owner.get_or_null(p_joint);
	if (!j) return;
	switch (p_param) {
		case PhysicsServer3D::CONE_TWIST_JOINT_SWING_SPAN: j->cone_swing_span = p_value; break;
		case PhysicsServer3D::CONE_TWIST_JOINT_TWIST_SPAN: j->cone_twist_span = p_value; break;
		case PhysicsServer3D::CONE_TWIST_JOINT_BIAS: j->cone_bias = p_value; break;
		case PhysicsServer3D::CONE_TWIST_JOINT_SOFTNESS: j->cone_softness = p_value; break;
		case PhysicsServer3D::CONE_TWIST_JOINT_RELAXATION: j->cone_relaxation = p_value; break;
		default: return;
	}
	// Godot sets the params AFTER making the joint, so they have to be pushed on every set
	// and not only at creation — the same shape as the pin's.
	push_cone_twist_params(j);
}

float HopPhysicsServer::_cone_twist_joint_get_param(const RID &p_joint, PhysicsServer3D::ConeTwistJointParam p_param) const {
	HopJointData *j = joint_owner.get_or_null(p_joint);
	if (!j) return 0.0f;
	switch (p_param) {
		case PhysicsServer3D::CONE_TWIST_JOINT_SWING_SPAN: return j->cone_swing_span;
		case PhysicsServer3D::CONE_TWIST_JOINT_TWIST_SPAN: return j->cone_twist_span;
		case PhysicsServer3D::CONE_TWIST_JOINT_BIAS: return j->cone_bias;
		case PhysicsServer3D::CONE_TWIST_JOINT_SOFTNESS: return j->cone_softness;
		case PhysicsServer3D::CONE_TWIST_JOINT_RELAXATION: return j->cone_relaxation;
		default: return 0.0f;
	}
}
void HopPhysicsServer::_joint_make_generic_6dof(const RID &p_joint, const RID &p_body_A, const Transform3D &p_local_ref_A, const RID &p_body_B, const Transform3D &p_local_ref_B) {
	HopJointData *j = joint_owner.get_or_null(p_joint);
	if (!j) return;

	_joint_clear(p_joint);

	j->type = PhysicsServer3D::JOINT_TYPE_6DOF;
	j->body_a = p_body_A;
	j->body_b = p_body_B;

	HopBodyData *ba = body_owner.get_or_null(p_body_A);
	HopBodyData *bb = body_owner.get_or_null(p_body_B);
	if (!ba || !bb || !ba->hop_solid || !bb->hop_solid) return;

	j->hop_constraint = std::make_shared<hop::constraint<hop_scalar>>(ba->hop_solid, bb->hop_solid);
	j->hop_constraint->set_spring_constant(to_hop_scalar(j->linear_spring_stiffness));
	j->hop_constraint->set_damping_constant(to_hop_scalar(j->linear_spring_damping));
	j->hop_constraint->set_rest_length(to_hop_scalar(j->linear_spring_equilibrium));

	HopSpaceData *space = space_owner.get_or_null(ba->space_rid);
	if (space) {
		space->simulator->add_constraint(j->hop_constraint);
	}
}

void HopPhysicsServer::_generic_6dof_joint_set_param(const RID &p_joint, Vector3::Axis p_axis, PhysicsServer3D::G6DOFJointAxisParam p_param, float p_value) {
	HopJointData *j = joint_owner.get_or_null(p_joint);
	if (!j) return;

	// Map linear spring params (any axis) to hop constraint
	switch (p_param) {
		case PhysicsServer3D::G6DOF_JOINT_LINEAR_SPRING_STIFFNESS:
			j->linear_spring_stiffness = p_value;
			if (j->hop_constraint) j->hop_constraint->set_spring_constant(to_hop_scalar(p_value));
			break;
		case PhysicsServer3D::G6DOF_JOINT_LINEAR_SPRING_DAMPING:
			j->linear_spring_damping = p_value;
			if (j->hop_constraint) j->hop_constraint->set_damping_constant(to_hop_scalar(p_value));
			break;
		case PhysicsServer3D::G6DOF_JOINT_LINEAR_SPRING_EQUILIBRIUM_POINT:
			j->linear_spring_equilibrium = p_value;
			if (j->hop_constraint) j->hop_constraint->set_rest_length(to_hop_scalar(p_value));
			break;
		default:
			break;
	}
}

float HopPhysicsServer::_generic_6dof_joint_get_param(const RID &p_joint, Vector3::Axis p_axis, PhysicsServer3D::G6DOFJointAxisParam p_param) const {
	HopJointData *j = joint_owner.get_or_null(p_joint);
	if (!j) return 0.0f;
	switch (p_param) {
		case PhysicsServer3D::G6DOF_JOINT_LINEAR_SPRING_STIFFNESS: return j->linear_spring_stiffness;
		case PhysicsServer3D::G6DOF_JOINT_LINEAR_SPRING_DAMPING: return j->linear_spring_damping;
		case PhysicsServer3D::G6DOF_JOINT_LINEAR_SPRING_EQUILIBRIUM_POINT: return j->linear_spring_equilibrium;
		default: return 0.0f;
	}
}

void HopPhysicsServer::_generic_6dof_joint_set_flag(const RID &p_joint, Vector3::Axis p_axis, PhysicsServer3D::G6DOFJointAxisFlag p_flag, bool p_enable) {
	HopJointData *j = joint_owner.get_or_null(p_joint);
	if (!j) return;
	if (p_flag == PhysicsServer3D::G6DOF_JOINT_FLAG_ENABLE_LINEAR_SPRING) {
		j->linear_spring_enabled = p_enable;
	}
}

bool HopPhysicsServer::_generic_6dof_joint_get_flag(const RID &p_joint, Vector3::Axis p_axis, PhysicsServer3D::G6DOFJointAxisFlag p_flag) const {
	HopJointData *j = joint_owner.get_or_null(p_joint);
	if (!j) return false;
	if (p_flag == PhysicsServer3D::G6DOF_JOINT_FLAG_ENABLE_LINEAR_SPRING) return j->linear_spring_enabled;
	return false;
}

PhysicsServer3D::JointType HopPhysicsServer::_joint_get_type(const RID &p_joint) const {
	HopJointData *j = joint_owner.get_or_null(p_joint);
	return j ? j->type : PhysicsServer3D::JOINT_TYPE_MAX;
}

void HopPhysicsServer::_joint_set_solver_priority(const RID &p_joint, int32_t p_priority) {
	HopJointData *j = joint_owner.get_or_null(p_joint);
	if (j) j->solver_priority = p_priority;
}

int32_t HopPhysicsServer::_joint_get_solver_priority(const RID &p_joint) const {
	HopJointData *j = joint_owner.get_or_null(p_joint);
	return j ? j->solver_priority : 1;
}

// Stored and never read — nothing in hop pairs bodies by joint. Moot for a ragdoll, whose
// bones sit on collision layer 0 and never pair with each other in the first place, but do
// not assume it works if you wire up a joint between two colliding bodies.
void HopPhysicsServer::_joint_disable_collisions_between_bodies(const RID &p_joint, bool p_disable) {
	HopJointData *j = joint_owner.get_or_null(p_joint);
	if (j) j->disable_collisions = p_disable;
}

bool HopPhysicsServer::_joint_is_disabled_collisions_between_bodies(const RID &p_joint) const {
	HopJointData *j = joint_owner.get_or_null(p_joint);
	return j ? j->disable_collisions : false;
}

// ============================================================
// General / Stepping
// ============================================================

void HopPhysicsServer::_free_rid(const RID &p_rid) {
	if (shape_owner.owns(p_rid)) {
		HopShapeData *s = shape_owner.get_or_null(p_rid);
		shape_owner.free(p_rid);
		delete s;
	} else if (body_owner.owns(p_rid)) {
		HopBodyData *body = body_owner.get_or_null(p_rid);
		report_body_gone(body);
		note_moved(flush_moved_bodies, body->flush_print, uint32_t(body->flush_print.bits));
		remove_body_from_space(body);
		if (body->direct_state) {
			body->direct_state->body = nullptr;
			body->direct_state->server = nullptr;
			memdelete(body->direct_state);
			body->direct_state = nullptr;
		}
		body_owner.free(p_rid);
		delete body;
	} else if (area_owner.owns(p_rid)) {
		HopAreaData *area = area_owner.get_or_null(p_rid);
		if (area->flush_print.flags & HopFlushPrint::AREA_MONITORABLE)
			note_moved(flush_moved_areas, area->flush_print, uint32_t(area->flush_print.bits >> 32));
		remove_area_from_space(area);
		area_owner.free(p_rid);
		delete area;
	} else if (space_owner.owns(p_rid)) {
		HopSpaceData *space = space_owner.get_or_null(p_rid);
		if (space->direct_state) {
			space->direct_state->space = nullptr;
			space->direct_state->server = nullptr;
			memdelete(space->direct_state);
			space->direct_state = nullptr;
		}
		space_owner.free(p_rid);
		delete space;
	} else if (joint_owner.owns(p_rid)) {
		HopJointData *j = joint_owner.get_or_null(p_rid);
		if (j->hop_constraint) j->hop_constraint->destroy();
		joint_owner.free(p_rid);
		delete j;
	}
}

void HopPhysicsServer::_set_active(bool p_active) {
	active = p_active;
}

void HopPhysicsServer::_init() {
	HopShapeData::heightfield_hulls =
		OS::get_singleton()->get_environment("HOP_NO_HEIGHTFIELD_HULLS") != "1";
}

void HopPhysicsServer::_step(float p_step) {
	if (!active) return;
	last_step = p_step;

	// hop integrates in seconds (gravity is m/s²), so feed it the frame time
	// directly. Passing milliseconds here over-integrates by 1000x and blows
	// the scene apart on the first frame.
	hop_scalar dt = to_hop_scalar(p_step > 0.0f ? p_step : (1.0f / 60.0f));

	// Clear contacts from previous step
	body_owner.for_each([](HopBodyData *body) {
		body->contacts.clear();
	});

	// Apply constant forces to all dynamic bodies before stepping
	body_owner.for_each([&](HopBodyData *body) {
		if (!body->hop_solid || body->is_static_or_kinematic()) return;
		if (body->constant_force.length_squared() > 0.0f) {
			body->hop_solid->add_force(to_hop(body->constant_force));
		}
		// Per-step constant torque, and lazy auto-inertia (covers the
		// shapes-set-after-mass ordering — update_body_inertia is a no-op once set or
		// when the game pinned a custom inertia).
		if (body->constant_torque.length_squared() > 0.0f) {
			body->hop_solid->add_torque(to_hop(body->constant_torque));
		}
		if (!body->custom_inertia && body->mass > 0.0f && !body->hop_solid->rotates_dynamically()
				&& body->mode != PhysicsServer3D::BODY_MODE_RIGID_LINEAR) {
			update_body_inertia(body);
		}

		// Call force integration callback if set
		if (body->force_integration_callback.is_valid() && !body->omit_force_integration) {
			if (!body->direct_state) {
				body->direct_state = memnew(HopDirectBodyState);
				body->direct_state->body = body;
				body->direct_state->server = this;
			}
			body->force_integration_callback.call(body->direct_state, body->force_integration_userdata);
		}
	});

	// Apply area space overrides (gravity, linear damp) to dynamic bodies.
	// hop applies global gravity uniformly, so we must compensate here each step.
	body_owner.for_each([&](HopBodyData *body) {
		if (!body->hop_solid || body->is_static_or_kinematic()) return;
		HopSpaceData *space = space_owner.get_or_null(body->space_rid);
		if (!space) return;

		struct AreaMatch {
			int priority;
			PhysicsServer3D::AreaSpaceOverrideMode grav_mode;
			Vector3 gravity;
			PhysicsServer3D::AreaSpaceOverrideMode damp_mode;
			float lin_damp;
			Vector3 fluid_vel; // wind_direction * wind_force_magnitude
		};
		std::vector<AreaMatch> matched;
		auto body_wb = body->hop_solid->get_world_bound();

		area_owner.for_each([&](HopAreaData *area) {
			bool has_grav = area->space_override_mode != PhysicsServer3D::AREA_SPACE_OVERRIDE_DISABLED;
			bool has_damp = area->linear_damp_override_mode != PhysicsServer3D::AREA_SPACE_OVERRIDE_DISABLED;
			bool has_wind = area->wind_force_magnitude != 0.0f;
			if (!has_grav && !has_damp && !has_wind) return;
			if (!area->space_rid.is_valid() || area->space_rid != body->space_rid) return;
			if (!(area->collision_mask & body->hop_solid->get_collision_scope())) return;

			if (!area->hop_solid || area->hop_solid->get_shapes().empty()) return;
			hop::aa_box<hop_scalar> area_wb = area->hop_solid->get_world_bound();
			if (!hop::test_intersection(body_wb, area_wb)) return;

			Vector3 ag = area->gravity_direction.normalized() * area->gravity;
			Vector3 fv = area->wind_direction.normalized() * area->wind_force_magnitude;
			matched.push_back({ area->priority, area->space_override_mode, ag,
				area->linear_damp_override_mode, area->linear_damp, fv });
		});

		// Linear damp: always update so leaving an area resets the coefficient.
		float resolved_drag = body->linear_damp;
		{
			bool any_damp = false;
			if (!matched.empty()) {
				std::sort(matched.begin(), matched.end(), [](const AreaMatch &a, const AreaMatch &b) {
					return a.priority > b.priority;
				});
				resolved_drag = 0.0f;
				bool done = false;
				for (auto &e : matched) {
					if (e.damp_mode == PhysicsServer3D::AREA_SPACE_OVERRIDE_DISABLED) continue;
					any_damp = true;
					switch (e.damp_mode) {
						case PhysicsServer3D::AREA_SPACE_OVERRIDE_COMBINE:          resolved_drag += e.lin_damp; break;
						case PhysicsServer3D::AREA_SPACE_OVERRIDE_COMBINE_REPLACE:  resolved_drag += e.lin_damp; done = true; break;
						case PhysicsServer3D::AREA_SPACE_OVERRIDE_REPLACE:          resolved_drag  = e.lin_damp; done = true; break;
						case PhysicsServer3D::AREA_SPACE_OVERRIDE_REPLACE_COMBINE:  resolved_drag  = e.lin_damp; break;
						default: break;
					}
					if (done) break;
				}
				if (!done) resolved_drag += body->linear_damp;
			}
			if (!any_damp) resolved_drag = body->linear_damp;
			body->hop_solid->set_coefficient_of_effective_drag(to_hop_scalar(resolved_drag));
		}

		if (matched.empty()) return;

		// Gravity override: apply a force that corrects for area gravity vs global gravity.
		{
			bool any_grav = false;
			Vector3 result;
			bool done = false;
			for (auto &e : matched) {
				if (e.grav_mode == PhysicsServer3D::AREA_SPACE_OVERRIDE_DISABLED) continue;
				any_grav = true;
				switch (e.grav_mode) {
					case PhysicsServer3D::AREA_SPACE_OVERRIDE_COMBINE:          result += e.gravity; break;
					case PhysicsServer3D::AREA_SPACE_OVERRIDE_COMBINE_REPLACE:  result += e.gravity; done = true; break;
					case PhysicsServer3D::AREA_SPACE_OVERRIDE_REPLACE:          result  = e.gravity; done = true; break;
					case PhysicsServer3D::AREA_SPACE_OVERRIDE_REPLACE_COMBINE:  result  = e.gravity; break;
					default: break;
				}
				if (done) break;
			}
			if (!any_grav) return;
			Vector3 global_gravity = to_godot(space->simulator->get_config().gravity);
			if (!done) result += global_gravity;
			result *= body->gravity_scale;
			// hop already applies global_gravity * gravity_scale; add the difference.
			Vector3 correction = result - global_gravity * body->gravity_scale;
			if (correction.length_squared() > 0.0f) {
				body->hop_solid->add_force(to_hop(correction * body->mass));
			}
		}

		// Fluid / wind velocity: sum all area fluid velocities and apply a force
		// that drives the body toward that velocity via drag.
		// hop computes: a_drag = (fluid_vel_global - v) * drag_coeff / mass
		// With fluid_vel_global = 0, we add F = area_fluid_vel * drag_coeff to get
		// a_net = (area_fluid_vel - v) * drag_coeff / mass — without touching hop.
		{
			Vector3 fluid_vel_sum;
			for (auto &e : matched) {
				fluid_vel_sum += e.fluid_vel;
			}
			if (fluid_vel_sum.length_squared() > 0.0f && resolved_drag > 0.0f) {
				body->hop_solid->add_force(to_hop(fluid_vel_sum * resolved_drag));
			}
		}
	});

	// Drive kinematic bodies by computing velocity = (target - current) / dt.
	// This makes them sweep through space so they can push dynamic bodies in
	// their path, rather than teleporting and only passively blocking.
	{
		float fdt = p_step > 0.0f ? p_step : (1.0f / 60.0f);
		hop_scalar inv_dt = scalar_from_float<hop_scalar>(1.0f / fdt);

		body_owner.for_each([&](HopBodyData *body) {
			if (!body->hop_solid || body->mode != PhysicsServer3D::BODY_MODE_KINEMATIC) return;
			if (!body->space_rid.is_valid()) return;

			// hop leaves what sleeps on it asleep unless it is hit, so one that sinks or slides
			// from under a sleeper has to wake it.
			if (body->transform != body->sweep_prev_transform)
				if (HopSpaceData *space = space_owner.get_or_null(body->space_rid))
					space->simulator->wake_touching(body->hop_solid.get());

			// The sweep runs from where the body was at the last step to where Godot
			// has since put it. Both ends are read off the body, never off the solid:
			// the solid was moved to the new place the moment the body was (so a query
			// between steps finds it there), which is also why the sweep has to rewind
			// it below before prescribing the velocity that carries it back.
			hop::vec3<hop_scalar> old_pos = to_hop(body->sweep_prev_transform.origin);
			hop::vec3<hop_scalar> new_pos = to_hop(body->transform.origin);
			hop::vec3<hop_scalar> delta;
			hop::sub(delta, new_pos, old_pos);

			float dx = to_godot_float(delta.x);
			float dy = to_godot_float(delta.y);
			float dz = to_godot_float(delta.z);

			// Angular analog of the linear sweep: derive ω from the body's
			// per-frame orientation delta so a rotating kinematic platform
			// (func_rotating) carries the riders touching it. ΔR = R_new·R_oldᵀ
			// (world-frame delta) → axis-angle → ω = axis·θ/dt. hop snapshots
			// orientation per frame rather than integrating ω, so we also commit
			// the new orientation here; the post-step snap-back zeroes ω again.
			hop::mat3<hop_scalar> new_R = to_hop_orientation(body->transform.basis);
			hop_scalar angle {};
			hop::vec3<hop_scalar> omega;  // zero unless the body actually rotated
			hop::mul(omega, rotation_step(body->sweep_prev_transform.basis,
			                              body->transform.basis, &angle), inv_dt);

			// Snap instead of sweeping for a placement — same question, same answer as
			// the recorded step (see is_placement).
			bool jump = is_placement(body->transform.origin -
			                         body->sweep_prev_transform.origin, angle);

			// Orientation is committed every frame regardless (hop snapshots it and
			// never integrates it); only position / velocity / ω differ by branch.
			body->hop_solid->set_orientation(new_R);
			if (jump) {
				// Discontinuous jump (placement/respawn): snap, carry no motion.
				body->hop_solid->set_position(new_pos);
				body->hop_solid->set_velocity(hop::vec3<hop_scalar>{});
				body->hop_solid->set_angular_velocity(hop::vec3<hop_scalar>{});
				body->linear_velocity = Vector3();
				body->angular_velocity = Vector3();
			} else {
				// Set velocity so hop sweeps the body to new_pos (pushing dynamics and
				// feeding the contact solver's dynamic-rider carry via ω).
				hop::vec3<hop_scalar> vel;
				vel.x = delta.x * inv_dt;
				vel.y = delta.y * inv_dt;
				vel.z = delta.z * inv_dt;
				body->hop_solid->set_position(old_pos);  // rewind: the step is the move
				body->hop_solid->set_velocity(vel);
				body->hop_solid->set_angular_velocity(omega);
				body->hop_solid->activate();
				// Publish the per-frame motion as this body's velocity (as GodotPhysics3D
				// tracks a kinematic body), so a CharacterBody3D rider's platform carry
				// reads v + ω×r via get_velocity_at_local_position / collider_velocity —
				// the rider carries itself; it is not a hop dynamic body.
				body->linear_velocity = to_godot(vel);
				body->angular_velocity = to_godot(omega);
			}
		});
	}

	// Step all active spaces
	space_owner.for_each([&](HopSpaceData *space) {
		if (!space->active) return;
		space->simulator->update(dt, 0x3FFFFFFF);
		// No simulator steps the area tree, and queries only refit it.
		space->area_bvh.pre_update(dt);
	});

	// After stepping, snap kinematic bodies back to the Godot-authoritative
	// position and zero their hop velocity. hop may have stopped the swept body
	// short at a contact; Godot's transform is the target. (The platform-carry
	// velocity above lives on body->linear/angular, so it survives this.)
	body_owner.for_each([&](HopBodyData *body) {
		if (!body->hop_solid || body->mode != PhysicsServer3D::BODY_MODE_KINEMATIC) return;
		body->hop_solid->set_position(to_hop(body->transform.origin));
		body->hop_solid->set_velocity(hop::vec3<hop_scalar>{});
		body->hop_solid->set_angular_velocity(hop::vec3<hop_scalar>{});
		// _body_set_state recorded the step for every mover that pushed a transform this
		// frame, from this same pair, so re-recording would recompute a bit-identical
		// answer. The one case left is a mover that has STOPPED and will set no transform
		// again: there the pair is equal, the step is zero by construction, and this is
		// what zeroes it. Written out rather than re-derived so a stopped mover costs a
		// transform compare instead of a quaternion.
		if (body->transform == body->sweep_prev_transform) {
			body->hop_motion.origin = to_hop(body->transform.origin);
			body->hop_motion.linear_step = hop::vec3<hop_scalar>{};
			body->hop_motion.angular_step = hop::vec3<hop_scalar>{};
			body->hop_motion.valid = true;
		}
		body->sweep_prev_transform = body->transform;  // this step's target is the next one's start
	});

	// Sync positions from hop to Godot
	body_owner.for_each([&](HopBodyData *body) {
		body->sync_from_hop();
	});
}

void HopPhysicsServer::_sync() {
}

static void grow_box(hop::aa_box<hop_scalar> &box, hop_scalar by) {
	box.mins.x -= by; box.mins.y -= by; box.mins.z -= by;
	box.maxs.x += by; box.maxs.y += by; box.maxs.z += by;
}

static void merge_box(hop::aa_box<hop_scalar> &into, const hop::aa_box<hop_scalar> &b) {
	into.mins.x = b.mins.x < into.mins.x ? b.mins.x : into.mins.x;
	into.mins.y = b.mins.y < into.mins.y ? b.mins.y : into.mins.y;
	into.mins.z = b.mins.z < into.mins.z ? b.mins.z : into.mins.z;
	into.maxs.x = b.maxs.x > into.maxs.x ? b.maxs.x : into.maxs.x;
	into.maxs.y = b.maxs.y > into.maxs.y ? b.maxs.y : into.maxs.y;
	into.maxs.z = b.maxs.z > into.maxs.z ? b.maxs.z : into.maxs.z;
}

void HopPhysicsServer::note_moved(std::vector<FlushMoved> &moved, const HopFlushPrint &print, uint32_t layers) {
	if (!print.valid || print.space == 0) return;
	// Joins a cluster it comes within a metre of. Past the cap everything joins the first one in
	// its space: coarser, never wrong.
	constexpr size_t MAX_CLUSTERS = 32;
	const hop_scalar near = to_hop_scalar(1.0f);
	FlushMoved *fallback = nullptr;
	for (FlushMoved &m : moved) {
		if (m.space != print.space) continue;
		if (!fallback) fallback = &m;
		hop::aa_box<hop_scalar> grown = m.bound;
		grow_box(grown, near);
		if (hop::test_intersection(grown, print.bound)) {
			merge_box(m.bound, print.bound);
			m.layers |= layers;
			return;
		}
	}
	if (moved.size() >= MAX_CLUSTERS && fallback) {
		merge_box(fallback->bound, print.bound);
		fallback->layers |= layers;
		return;
	}
	moved.push_back({ print.space, print.bound, layers });
}

bool HopPhysicsServer::touches(const std::vector<FlushMoved> &moved, const HopAreaData *area) {
	if (moved.empty() || !area->hop_solid) return false;
	// Grown past the broadphase's own epsilon: a false hit only costs the query it would have run.
	hop::aa_box<hop_scalar> box = area->hop_solid->get_world_bound();
	grow_box(box, to_hop_scalar(0.01f));
	const uint64_t space = area->flush_print.space;
	for (const FlushMoved &m : moved) {
		if ((m.layers & area->collision_mask) && m.space == space
				&& hop::test_intersection(box, m.bound))
			return true;
	}
	return false;
}

HopFlushPrint HopPhysicsServer::flush_print_of(const HopBodyData *body) {
	HopFlushPrint p;
	p.valid = true;
	p.space = rid_key(body->space_rid);
	p.transform = body->transform;
	if (body->hop_solid) p.bound = body->hop_solid->get_world_bound();
	p.bits = body->collision_layer;
	p.shapes = HopFlushPrint::fold_shapes(body->hop_solid.get());
	return p;
}

HopFlushPrint HopPhysicsServer::flush_print_of(const HopAreaData *area) {
	HopFlushPrint p;
	p.valid = true;
	p.space = rid_key(area->space_rid);
	p.transform = area->transform;
	if (area->hop_solid) p.bound = area->hop_solid->get_world_bound();
	p.bits = uint64_t(area->collision_mask) | (uint64_t(area->collision_layer) << 32);
	p.flags = (area->monitorable ? HopFlushPrint::AREA_MONITORABLE : 0u)
		| (area->has_monitor_callback ? 2u : 0u) | (area->has_area_monitor_callback ? 4u : 0u);
	p.shapes = HopFlushPrint::fold_shapes(area->hop_solid.get());
	return p;
}

// Fingerprints every area and marks the ones whose print changed, noting their old and new
// bounds for the area-to-area pass (only a monitorable area can be what a detector sees).
// Uncommitted, the print stays as it was, so the next flush still sees the change.
void HopPhysicsServer::mark_changed_areas(bool commit) {
	area_owner.for_each([&](HopAreaData *area) {
		HopFlushPrint now = flush_print_of(area);
		if (now == area->flush_print) return;
		const HopFlushPrint &was = area->flush_print;
		if (was.flags & HopFlushPrint::AREA_MONITORABLE)
			note_moved(flush_moved_areas, was, uint32_t(was.bits >> 32));
		if (now.flags & HopFlushPrint::AREA_MONITORABLE)
			note_moved(flush_moved_areas, now, area->collision_layer);
		if (commit) area->flush_print = now;
		area->flush_changed = true;
	});
}

void HopPhysicsServer::_flush_queries() {
	flushing_queries = true;

	// Call state_sync_callback for all bodies that have one
	body_owner.for_each([&](HopBodyData *body) {
		if (body->mode == PhysicsServer3D::BODY_MODE_STATIC) return;
		const bool kinematic = body->mode == PhysicsServer3D::BODY_MODE_KINEMATIC;
		if (kinematic && body->kinematic_reported && body->transform == body->reported_transform
				&& body->linear_velocity == body->reported_linear_velocity
				&& body->angular_velocity == body->reported_angular_velocity)
			return;
		if (!body->state_sync_callback.is_valid()) return;
		// A dynamic body that has not been stepped has nothing to report, and reporting it
		// anyway is harmful. Godot runs this flush BEFORE it flushes queued node-transform
		// notifications, so a body spawned between ticks — add_child, then position it, as a
		// projectile fired from _input does — has its new pose still queued on the node while
		// the server holds the pose it entered the tree with. Calling back here would write
		// that stale pose onto the node and drop the queued one: the projectile restarts from
		// the world origin. GodotPhysics only calls back bodies a step moved; so do we.
		if (!kinematic && !body->stepped) return;
		if (kinematic) {
			body->kinematic_reported = true;
			body->reported_transform = body->transform;
			body->reported_linear_velocity = body->linear_velocity;
			body->reported_angular_velocity = body->angular_velocity;
		}

		if (!body->direct_state) {
			body->direct_state = memnew(HopDirectBodyState);
			body->direct_state->body = body;
			body->direct_state->server = this;
		}
		body->state_sync_callback.call(body->direct_state);
	});

	// Deferred exits for bodies that left the world outright (see report_body_gone). Reported here,
	// not at the moment they left, because that moment is inside the node's tree teardown and these
	// callbacks run game code.
	if (!pending_monitor_exits.empty()) {
		std::vector<PendingMonitorExit> exits;
		exits.swap(pending_monitor_exits);
		for (const PendingMonitorExit &e : exits) {
			HopAreaData *area = area_owner.get_or_null(e.area);
			if (area && area->monitor_callback.is_valid()) {
				area->monitor_callback.call(PhysicsServer3D::AREA_BODY_REMOVED,
					RID(), ObjectID(e.object_id), 0, 0);
			}
		}
	}

	// Fingerprinted after the callbacks above, which may have moved what they were handed.
	body_owner.for_each([&](HopBodyData *body) {
		HopFlushPrint now = flush_print_of(body);
		if (now == body->flush_print) return;
		note_moved(flush_moved_bodies, body->flush_print, uint32_t(body->flush_print.bits));
		note_moved(flush_moved_bodies, now, body->collision_layer);
		body->flush_print = now;
	});
	mark_changed_areas(true);

	// Area monitoring: detect body enter/exit for areas with monitor callbacks
	area_owner.for_each([&](HopAreaData *area) {
		// Nothing about it or near it changed, so neither did what it overlaps.
		if (!area->flush_changed && !touches(flush_moved_bodies, area)) return;
		// Nothing to report and nobody to report to: the common case, kept cheap.
		const bool has_callback = area->monitor_callback.is_valid();
		if (!has_callback && area->overlapping_bodies.empty()) return;
		HopSpaceData *space = area->space_rid.is_valid() ? space_owner.get_or_null(area->space_rid) : nullptr;
		bool can_monitor = has_callback && space
			&& area->hop_solid && !area->hop_solid->get_shapes().empty();

		// An area that stops monitoring — left its space, lost its callback, lost its shapes — still
		// owes an exit for everything it was holding. Skipping that leaves the overlap recorded here
		// forever: the listener never hears the body leave, and if the area comes back with the body
		// still inside, the re-entry diffs away to nothing and the body is never reported again.
		if (!can_monitor) {
			if (!area->overlapping_bodies.empty()) {
				std::map<uint64_t, RID> stale;
				stale.swap(area->overlapping_bodies);
				if (area->monitor_callback.is_valid()) {
					for (auto &[id, rid] : stale) {
						area->monitor_callback.call(PhysicsServer3D::AREA_BODY_REMOVED,
							rid, ObjectID(id), 0, 0);
					}
				}
			}
			return;
		}

		// The area's world AABB comes straight off its persistent solid.
		hop::aa_box<hop_scalar> area_aabb = area->hop_solid->get_world_bound();

		// Find bodies overlapping the area's AABB. The buffer holds every solid in the
		// space, so a body can never be crowded out of the result (see HopSpaceData).
		auto &found = space->size_for_bodies(space->monitor_body_buffer);
		int count = space->simulator->find_solids_in_aa_box(area_aabb, found.data(), (int)found.size(),
			(int)area->collision_mask);
		if (count == 0 && area->overlapping_bodies.empty()) return;  // most areas, most flushes

		// Zero-length sweep of the area's own sensor solid, for the narrow-phase
		// confirm below.
		hop::segment<hop_scalar> zseg;
		zseg.set_start_end(area->hop_solid->get_position(), area->hop_solid->get_position());

		std::map<uint64_t, RID> current_overlaps;
		for (int i = 0; i < count; i++) {
			hop::solid<hop_scalar> *s = found[i];
			if (!s) continue;

			// Check collision mask: area's mask vs body's layer
			if (!(area->collision_mask & s->get_collision_scope())) continue;

			HopBodyData *body = static_cast<HopBodyData *>(s->get_user_data());
			if (!body) continue;

			// Narrow-phase confirm — the broadphase only compared bounding boxes, and
			// the shapes inside them usually don't touch.  A CharacterBody3D resting
			// against a wall sits exactly its safe_margin (1mm) away, and a capsule
			// standing clear of a box's corner still has crossing AABBs: both read as
			// "inside" without this, so e.g. a func_door's blocked-detector treats a
			// player merely standing against the door as a rider and carries them up
			// with it.  Matches _intersect_shape, which confirms the same way.
			hop::collision<hop_scalar> col;
			space->simulator->test_solid(col, area->hop_solid.get(), zseg, s);
			if (to_godot_float(col.time) >= 1.0f) continue;

			current_overlaps[body->object_instance_id] = body->self_rid;
		}

		// Diff, COMMIT, then notify. The callbacks below run game code — a body_entered handler can
		// free the body, teleport it, or disable another area — so our own record has to be the new
		// one before any of it runs, and must not be touched again afterwards.
		std::vector<std::pair<uint64_t, RID>> entered, exited;
		for (auto &[id, rid] : current_overlaps) {
			if (area->overlapping_bodies.find(id) == area->overlapping_bodies.end())
				entered.push_back({ id, rid });
		}
		for (auto &[id, rid] : area->overlapping_bodies) {
			if (current_overlaps.find(id) == current_overlaps.end())
				exited.push_back({ id, rid });
		}
		area->overlapping_bodies.swap(current_overlaps);
		if (entered.empty() && exited.empty()) return;

		Callable cb = area->monitor_callback;
		for (auto &[id, rid] : entered)
			cb.call(PhysicsServer3D::AREA_BODY_ADDED, rid, ObjectID(id), 0, 0);
		for (auto &[id, rid] : exited)
			cb.call(PhysicsServer3D::AREA_BODY_REMOVED, rid, ObjectID(id), 0, 0);
	});

	// Again, for areas the body pass's callbacks moved. Left for the next flush to commit, so the
	// body pass there tests them where they are now.
	mark_changed_areas(false);

	// Area-to-area monitoring: detect when areas (monitoring=true) overlap monitorable areas
	area_owner.for_each([&](HopAreaData *detector) {
		if (!detector->flush_changed && !touches(flush_moved_areas, detector)) return;
		const bool has_callback = detector->area_monitor_callback.is_valid();
		if (!has_callback && detector->overlapping_areas.empty()) return;
		HopSpaceData *space = detector->space_rid.is_valid() ? space_owner.get_or_null(detector->space_rid) : nullptr;
		bool can_monitor = has_callback && space
			&& detector->hop_solid && !detector->hop_solid->get_shapes().empty();

		// Same debt as the body pass: a detector that stops monitoring owes an exit for every area
		// it was holding.
		if (!can_monitor) {
			if (!detector->overlapping_areas.empty()) {
				std::map<uint64_t, RID> stale;
				stale.swap(detector->overlapping_areas);
				if (detector->area_monitor_callback.is_valid()) {
					for (auto &[id, rid] : stale) {
						detector->area_monitor_callback.call(PhysicsServer3D::AREA_BODY_REMOVED,
							rid, ObjectID(id), 0, 0);
					}
				}
			}
			return;
		}

		// Detector AABB from its persistent solid.
		hop::aa_box<hop_scalar> det_aabb = detector->hop_solid->get_world_bound();

		// Broadphase the area index instead of scanning every area: the candidates
		// it returns already passed the AABB-overlap test against det_aabb, and are
		// all in this space (area_bvh is per-space).
		auto &cand = space->size_for_areas(space->monitor_area_buffer);
		int n = space->area_bvh.find_solids_in_aa_box(det_aabb, cand.data(), (int)cand.size(),
			(int)detector->collision_mask);
		if (n == 0 && detector->overlapping_areas.empty()) return;

		hop::segment<hop_scalar> zseg;
		zseg.set_start_end(detector->hop_solid->get_position(), detector->hop_solid->get_position());

		std::map<uint64_t, RID> current_area_overlaps;
		for (int i = 0; i < n; i++) {
			HopAreaData *target = static_cast<HopAreaData *>(cand[i]->get_user_data());
			if (!target || target == detector) continue;
			if (!target->monitorable) continue;
			if (!(detector->collision_mask & target->collision_layer)) continue;
			// Narrow-phase confirm, as in the body pass above.
			hop::collision<hop_scalar> col;
			space->simulator->test_solid(col, detector->hop_solid.get(), zseg, cand[i]);
			if (to_godot_float(col.time) >= 1.0f) continue;
			current_area_overlaps[target->object_instance_id] = target->self_rid;
		}

		// Diff, commit, then notify — as in the body pass.
		std::vector<std::pair<uint64_t, RID>> entered, exited;
		for (auto &[id, rid] : current_area_overlaps) {
			if (detector->overlapping_areas.find(id) == detector->overlapping_areas.end())
				entered.push_back({ id, rid });
		}
		for (auto &[id, rid] : detector->overlapping_areas) {
			if (current_area_overlaps.find(id) == current_area_overlaps.end())
				exited.push_back({ id, rid });
		}
		detector->overlapping_areas.swap(current_area_overlaps);
		if (entered.empty() && exited.empty()) return;

		Callable cb = detector->area_monitor_callback;
		for (auto &[id, rid] : entered)
			cb.call(PhysicsServer3D::AREA_BODY_ADDED, rid, ObjectID(id), 0, 0);
		for (auto &[id, rid] : exited)
			cb.call(PhysicsServer3D::AREA_BODY_REMOVED, rid, ObjectID(id), 0, 0);
	});

	flush_moved_bodies.clear();
	flush_moved_areas.clear();
	area_owner.for_each([](HopAreaData *area) { area->flush_changed = false; });
	flushing_queries = false;
}

void HopPhysicsServer::_end_sync() {
}

void HopPhysicsServer::_finish() {
	// Null out back-pointers on any remaining direct_state objects so
	// they are safe if Godot's ObjectDB cleans them up after us.
	body_owner.for_each([](HopBodyData *body) {
		if (body->direct_state) {
			body->direct_state->body = nullptr;
			body->direct_state->server = nullptr;
		}
	});
	space_owner.for_each([](HopSpaceData *space) {
		if (space->direct_state) {
			space->direct_state->space = nullptr;
			space->direct_state->server = nullptr;
		}
	});
}

bool HopPhysicsServer::_is_flushing_queries() const {
	return flushing_queries;
}

int32_t HopPhysicsServer::_get_process_info(PhysicsServer3D::ProcessInfo p_process_info) {
	return 0;
}
