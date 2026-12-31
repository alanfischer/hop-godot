extends RefCounted
## Changing what bodies and areas already collide with. `box.size = ...` at run time reaches
## the server as shape_set_data alone, and each user has to build its geometry again; and a
## body asleep on what changes, or on a static body that moves, has to wake.

var _tree: SceneTree
var _root: Node3D
var _floor: StaticBody3D
var _box: RigidBody3D


func _init(tree: SceneTree) -> void:
	_tree = tree


func _with_box(node: CollisionObject3D, size: Vector3, at: Vector3) -> CollisionObject3D:
	var cs := CollisionShape3D.new()
	cs.shape = BoxShape3D.new()
	(cs.shape as BoxShape3D).size = size
	node.add_child(cs)
	node.position = at
	_root.add_child(node)
	return node


func _shape(node: CollisionObject3D) -> BoxShape3D:
	return (node.get_child(0) as CollisionShape3D).shape


func setup() -> void:
	_root = Node3D.new()
	_tree.get_root().add_child(_root)
	_floor = _with_box(StaticBody3D.new(), Vector3(20, 1, 20), Vector3(0, -0.5, 0))
	_box = _with_box(RigidBody3D.new(), Vector3.ONE, Vector3(0, 0.5, 0))


func teardown() -> void:
	if is_instance_valid(_root):
		_root.free()
	_root = null
	_floor = null
	_box = null


func tests() -> Array:
	return [
		"a_shrunk_box_rests_at_its_new_size",
		"its_inertia_follows",
		"a_ray_sees_a_grown_wall_at_once",
		"an_area_grown_over_a_body_sees_it",
		"every_user_of_a_shared_shape_changes",
		"a_ray_sees_a_moved_wall_at_once",
		"a_sleeper_falls_when_its_floor_shrinks_away",
		"a_sleeper_falls_when_its_floor_is_switched_off",
		"a_sleeper_falls_when_its_floor_moves_away",
		"a_sleeper_falls_when_an_animated_floor_moves_away",
	]


func _frames(n: int) -> void:
	for i in n:
		await _tree.physics_frame


func a_shrunk_box_rests_at_its_new_size(t) -> void:
	_shape(_box).size = Vector3(1, 0.2, 1)
	await _frames(90)
	t.near(_box.position.y, 0.1, 0.02, "it lies on its new underside")


func its_inertia_follows(t) -> void:
	var state := PhysicsServer3D.body_get_direct_state(_box.get_rid())
	_shape(_box).size = Vector3(1, 1, 3)
	await _tree.physics_frame
	t.near(state.inverse_inertia.x, 12.0 / (1 + 9), 0.05, "about x, a box 1 by 3")


func a_ray_sees_a_grown_wall_at_once(t) -> void:
	var wall := _with_box(StaticBody3D.new(), Vector3.ONE, Vector3(8, 5, 0))
	await _tree.physics_frame
	var ray := PhysicsRayQueryParameters3D.create(Vector3(8, 5, 5), Vector3(8, 5, -5))
	var space := _root.get_world_3d().direct_space_state
	t.near(space.intersect_ray(ray).position.z, 0.5, 0.01, "before")
	_shape(wall).size = Vector3(1, 1, 6)
	t.near(space.intersect_ray(ray).position.z, 3.0, 0.01, "after, in the same frame")
	_shape(wall).size = Vector3(1, 0.5, 1)
	t.near(space.intersect_ray(ray).position.z, 0.5, 0.01, "and shrunk again")


func an_area_grown_over_a_body_sees_it(t) -> void:
	var area: Area3D = _with_box(Area3D.new(), Vector3.ONE, Vector3(4, 0.5, 0))
	await _frames(3)
	t.near(area.get_overlapping_bodies().count(_box), 0, 0, "out of reach")
	_shape(area).size = Vector3(9, 1, 1)
	await _frames(3)
	t.near(area.get_overlapping_bodies().count(_box), 1, 0, "grown over it")


func every_user_of_a_shared_shape_changes(t) -> void:
	var other: RigidBody3D = _with_box(RigidBody3D.new(), Vector3.ONE, Vector3(5, 0.5, 0))
	(other.get_child(0) as CollisionShape3D).shape = _shape(_box)
	_shape(_box).size = Vector3(1, 0.4, 1)
	await _frames(90)
	t.near(_box.position.y, 0.2, 0.02, "one")
	t.near(other.position.y, 0.2, 0.02, "the other")


func a_sleeper_falls_when_its_floor_shrinks_away(t) -> void:
	await _sleep(t)
	_shape(_floor).size = Vector3(20, 0.5, 20)
	await _frames(60)
	t.near(_box.position.y, 0.25, 0.02, "down on the lower floor")


func a_sleeper_falls_when_its_floor_is_switched_off(t) -> void:
	await _sleep(t)
	(_floor.get_child(0) as CollisionShape3D).disabled = true
	await _frames(60)
	t.lt(_box.position.y, -1, "nothing holds it up")


func a_sleeper_falls_when_its_floor_moves_away(t) -> void:
	await _sleep(t)
	_floor.position.y = -1
	await _frames(60)
	t.near(_box.position.y, 0.0, 0.02, "down on the lower floor")


func a_sleeper_falls_when_an_animated_floor_moves_away(t) -> void:
	var lift: AnimatableBody3D = _with_box(AnimatableBody3D.new(), Vector3(2, 1, 2), Vector3(0, 0.5, 0))
	_box.position.y = 1.5
	await _sleep(t)
	lift.position.x = 6
	await _frames(60)
	t.near(_box.position.y, 0.5, 0.02, "down on the floor")


func a_ray_sees_a_moved_wall_at_once(t) -> void:
	var wall := _with_box(StaticBody3D.new(), Vector3.ONE, Vector3(8, 5, 0))
	await _frames(2)
	wall.position.z = 20
	wall.force_update_transform()
	var ray := PhysicsRayQueryParameters3D.create(Vector3(8, 5, 25), Vector3(8, 5, 15))
	var hit := _root.get_world_3d().direct_space_state.intersect_ray(ray)
	t.near(hit.position.z if hit else 0.0, 20.5, 0.01, "where it was put")


func _sleep(t) -> void:
	await _frames(180)
	t.near(int(_box.sleeping), 1, 0, "asleep")
