extends RefCounted
## A CharacterBody3D on a HeightMapShape3D, traced as a hull (hop_heightfield_traceable.h)
## and, with the toggle off, as the triangles it falls back to.
##
## Wanderyn's setup: 0.4 m cells (the CollisionShape3D's X/Z scale) and a capsule player
## 0.4 m in radius and 1.8 m tall, its origin at its feet. The hull stands it on the highest
## ground under its 0.8 m footprint, as a box; the triangles let its round bottom down into a
## valley. Either way it lands, stays up, and walks.

const W := 33
const CELL := 0.4
const GRAVITY := 9.8

var _tree: SceneTree
var _root: Node3D
var _ground: StaticBody3D
var _player: CharacterBody3D


func _init(tree: SceneTree) -> void:
	_tree = tree


func tests() -> Array:
	return ["lands_and_stands_on_the_hills", "walks_across_the_hills", "toggles_to_the_triangles_and_back"]


func setup() -> void:
	_root = Node3D.new()
	_tree.get_root().add_child(_root)

	var shape := HeightMapShape3D.new()
	shape.map_width = W
	shape.map_depth = W
	var data := PackedFloat32Array()
	data.resize(W * W)
	for j in W:
		for i in W:
			data[j * W + i] = _height(i, j)
	shape.map_data = data
	_ground = StaticBody3D.new()
	var cs := CollisionShape3D.new()
	cs.shape = shape
	cs.scale = Vector3(CELL, 1.0, CELL)
	_ground.add_child(cs)
	_root.add_child(_ground)

	_player = CharacterBody3D.new()
	var pc := CollisionShape3D.new()
	var capsule := CapsuleShape3D.new()
	capsule.radius = 0.4
	capsule.height = 1.8
	pc.shape = capsule
	pc.position = Vector3(0, 0.9, 0)
	_player.add_child(pc)
	_root.add_child(_player)


func teardown() -> void:
	if is_instance_valid(_root):
		_root.free()
	_root = null


static func _height(i: int, j: int) -> float:
	return 0.5 + 0.6 * sin(i * 0.37) * cos(j * 0.29) + 0.1 * sin((i + 2 * j) * 0.9)


## The ground under (x, z), by a ray straight down that skips the player.
func _ground_at(x: float, z: float) -> float:
	var q := PhysicsRayQueryParameters3D.create(Vector3(x, 20, z), Vector3(x, -20, z))
	q.exclude = [_player.get_rid()]
	var hit := _root.get_world_3d().direct_space_state.intersect_ray(q)
	return hit.position.y if not hit.is_empty() else -INF


## Falls from `at` for a second; returns how far its feet are above the ground under its middle.
func _drop(at: Vector3) -> float:
	_player.global_position = at
	_player.velocity = Vector3.ZERO
	for k in 60:
		await _tree.physics_frame
		_player.velocity.y -= GRAVITY / 60.0
		_player.move_and_slide()
	var p := _player.global_position
	return p.y - _ground_at(p.x, p.z)


func lands_and_stands_on_the_hills(t) -> void:
	for at in [Vector3(0, 4, 0), Vector3(2.3, 4, -1.7), Vector3(-4.1, 4, 3.3), Vector3(5.0, 4, 5.0)]:
		var up: float = await _drop(at)
		t._check(_player.is_on_floor(), "on the floor", "at %s" % at)
		# Never in the ground; on a hull, a box stands at most a few cm over a valley's floor.
		t.gt(up, -0.01, "feet over the ground at %s" % at)
		t.lt(up, 0.3, "feet near the ground at %s" % at)


func walks_across_the_hills(t) -> void:
	await _drop(Vector3(-5, 4, -4))
	var lowest := INF
	var on_floor := 0
	for k in 180:
		await _tree.physics_frame
		_player.velocity.x = 3.0
		_player.velocity.z = 2.0
		_player.velocity.y -= GRAVITY / 60.0
		_player.move_and_slide()
		var p := _player.global_position
		lowest = minf(lowest, p.y - _ground_at(p.x, p.z))
		if _player.is_on_floor():
			on_floor += 1
	t.gt(_player.global_position.x, 2.0, "it got somewhere")
	t.gt(lowest, -0.01, "never in the ground")
	t.gt(on_floor, 150, "on the floor most of the way")


func toggles_to_the_triangles_and_back(t) -> void:
	t._check(PhysicsServer3D.has_method("set_heightfield_hulls_enabled"), "the toggle is bound", "")
	t._check(PhysicsServer3D.call("get_heightfield_hulls_enabled"), "on by default", "")
	PhysicsServer3D.call("set_heightfield_hulls_enabled", false)
	var tri_up: float = await _drop(Vector3(1.1, 4, 0.7))
	t._check(_player.is_on_floor(), "on the floor on the triangles", "")
	PhysicsServer3D.call("set_heightfield_hulls_enabled", true)
	var hull_up: float = await _drop(Vector3(1.1, 4, 0.7))
	t._check(_player.is_on_floor(), "on the floor on the hull", "")
	# The box stands on the highest ground under it; the capsule on the triangles may sit in
	# a dip, but not over it.
	t.gt(hull_up, tri_up - 0.01, "the hull's box stands no lower than the capsule")
	t.lt(absf(hull_up - tri_up), 0.3, "and near it")
