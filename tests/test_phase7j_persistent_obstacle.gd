extends SceneTree

const FIXED_STEP: float = 1.0 / 60.0
const MAX_TICKS: int = 12000
const PassengerJourney = preload("res://scripts/passenger_journey.gd")
const OffsetPathBuilder = preload("res://scripts/offset_path_builder.gd")
const VehicleDimensions = OffsetPathBuilder

var failures: int = 0
var assertions: int = 0
var diagnostic: FileAccess = null

func _initialize() -> void:
	call_deferred("_run_tests")

func _run_tests() -> void:
	diagnostic = FileAccess.open("C:/Users/USER/Documents/easy-drive-reports/phase7j-persistence-ticks.log", FileAccess.WRITE)
	await _test_persistence_across_four_bookings()
	await _test_clear_at_any_point()
	if failures == 0:
		print("Phase 7J persistent obstacle tests passed: %d assertions." % assertions)
		quit(0)
	else:
		push_error("%d of %d Phase 7J assertions failed." % [failures, assertions])
		quit(1)
	if diagnostic != null:
		diagnostic.close()

func _expect(condition: bool, message: String) -> void:
	assertions += 1
	if condition:
		print("PASS: " + message)
	else:
		push_error("FAIL: " + message)
		failures += 1

func _new_demo() -> Node:
	var packed: PackedScene = load("res://scenes/multi_route_demo.tscn")
	var demo: Node = packed.instantiate()
	root.add_child(demo)
	demo.set_physics_process(false)
	return demo

func _step(demo: Node, tick: int) -> Dictionary:
	var coordinator = demo.service_coordinator
	var snapshot: Dictionary = coordinator.step(FIXED_STEP, tick)
	var pose: Dictionary = coordinator.get_service_snapshot()
	demo.ego_car.position = Vector3(pose.position_xz.x, 0.2, pose.position_xz.y)
	demo.ego_car.rotation.y = pose.heading_rad
	demo._update_hud()
	return pose

func _vehicle_rectangle(demo: Node) -> Array[Vector2]:
	var pos: Vector2 = Vector2(demo.ego_car.global_position.x, demo.ego_car.global_position.z)
	var heading: float = demo.ego_car.rotation.y
	var forward: Vector2 = Vector2(sin(heading), cos(heading))
	var right: Vector2 = Vector2(forward.y, -forward.x)
	return _rectangle(pos, forward, right, VehicleDimensions.VEHICLE_LENGTH_M, VehicleDimensions.VEHICLE_WIDTH_M)

func _obstacle_rectangle(demo: Node) -> Array[Vector2]:
	var obstacle = demo.service_coordinator.active_obstacle
	if obstacle == null:
		return []
	var pos: Vector2 = obstacle.world_position_xz
	var heading: float = obstacle.world_heading_rad
	var forward: Vector2 = Vector2(sin(heading), cos(heading))
	var right: Vector2 = Vector2(forward.y, -forward.x)
	return _rectangle(pos, forward, right, obstacle.length_m, obstacle.width_m)

func _rectangle(center: Vector2, forward: Vector2, right: Vector2, length: float, width: float) -> Array[Vector2]:
	return [
		center + forward*length*0.5 + right*width*0.5,
		center + forward*length*0.5 - right*width*0.5,
		center - forward*length*0.5 - right*width*0.5,
		center - forward*length*0.5 + right*width*0.5
	]

func _oriented_clearance(a: Array[Vector2], b: Array[Vector2]) -> float:
	if a.is_empty() or b.is_empty():
		return INF
	var axes: Array[Vector2] = [(a[1]-a[0]).normalized(), (a[0]-a[3]).normalized(), (b[1]-b[0]).normalized(), (b[0]-b[3]).normalized()]
	var maximum_gap: float = 0.0
	var minimum_overlap: float = INF
	for axis in axes:
		var ap: Vector2 = _project(a, axis)
		var bp: Vector2 = _project(b, axis)
		var gap: float = maxf(bp.x-ap.y, ap.x-bp.y)
		if gap > 0.0:
			maximum_gap = maxf(maximum_gap, gap)
		else:
			minimum_overlap = minf(minimum_overlap, minf(ap.y,bp.y)-maxf(ap.x,bp.x))
	return maximum_gap if maximum_gap > 0.0 else -minimum_overlap

func _project(points: Array[Vector2], axis: Vector2) -> Vector2:
	var mn: float = INF
	var mx: float = -INF
	for point in points:
		var value: float = point.dot(axis)
		mn = minf(mn, value)
		mx = maxf(mx, value)
	return Vector2(mn,mx)

func _complete_booking(demo: Node, pickup: String, destination: String, tick: int, leg_count_label: String) -> int:
	var result: Dictionary = demo.service_coordinator.request_booking(pickup, destination)
	if not result.valid:
		for retry_index in range(12000):
			_step(demo, tick + retry_index)
			result = demo.service_coordinator.request_booking(pickup, destination)
			if result.valid:
				tick += retry_index + 1
				break
	if not result.valid:
		_expect(false, leg_count_label + " booking accepted: " + str(result.get("failure_reason", "")))
		return -1
	return _drive_current_booking(demo, tick, leg_count_label)

func _drive_current_booking(demo: Node, tick: int, leg_count_label: String) -> int:
	var completed: bool = false
	for index in range(MAX_TICKS):
		var snapshot: Dictionary = _step(demo, tick + index)
		if snapshot.service_state == PassengerJourney.BOARDING:
			demo.service_coordinator.confirm_boarding()
		if snapshot.service_state == PassengerJourney.DROPOFF:
			demo.service_coordinator.confirm_passenger_exit()
		var clearance: float = _oriented_clearance(_vehicle_rectangle(demo), _obstacle_rectangle(demo))
		if clearance < OffsetPathBuilder.LATERAL_MARGIN_M - 0.05:
			_expect(false, leg_count_label + " footprint clearance >= 0.30 m minus tolerance")
		if diagnostic != null:
			var obstacle_position: Vector2 = Vector2(INF, INF)
			if demo.service_coordinator.active_obstacle != null:
				obstacle_position = demo.service_coordinator.active_obstacle.world_position_xz
			diagnostic.store_line("%s tick=%d overlap=%s clearance=%.3f speed=%.3f state=%s ego=(%.2f,%.2f) box=(%.2f,%.2f) route_valid=%s lane=%s hold=%s obstacle=%s controller_distance=%s blocked=%s" % [
				leg_count_label, tick + index,
				str(clearance < -0.001), clearance, snapshot.speed_mps,
				snapshot.service_state,
				snapshot.position_xz.x, snapshot.position_xz.y,
				obstacle_position.x, obstacle_position.y,
				str(demo.service_coordinator.navigator.route_valid),
				str(snapshot.lane_change_active), str(snapshot.no_way_hold_active),
				str(snapshot.obstacle_active), str(snapshot.controller_obstacle_distance_m),
				str(snapshot.blocked_reason)
			])
			diagnostic.flush()
		if snapshot.service_state == PassengerJourney.IDLE:
			completed = true
			return tick + index
		if snapshot.blocked:
			return -1
	_expect(completed, leg_count_label + " booking completes")
	return -1

func _drive_until_obstacle_hold(demo: Node, tick: int) -> int:
	for index in range(2400):
		var snapshot: Dictionary = _step(demo, tick + index)
		if bool(snapshot.get("no_way_hold_active", false)):
			return tick + index
		if snapshot.service_state == PassengerJourney.BOARDING:
			demo.service_coordinator.confirm_boarding()
		if snapshot.service_state == PassengerJourney.DROPOFF:
			demo.service_coordinator.confirm_passenger_exit()
		if snapshot.blocked:
			return -1
	return -1

func _test_persistence_across_four_bookings() -> void:
	var demo: Node = _new_demo()
	var result: Dictionary = demo.service_coordinator.request_booking("north_gate", "library")
	_expect(result.valid, "booking 1 North Gate to Library accepted")
	var boarding_snapshot: Dictionary = _step(demo, 1)
	_expect(
	    boarding_snapshot.service_state == PassengerJourney.BOARDING,
	    "booking 1 reaches North Gate pickup"
	)
	demo.service_coordinator.confirm_boarding()
	demo.service_coordinator.place_obstacle(18.0)
	_expect(demo.service_coordinator.active_obstacle != null, "one obstacle remains active after placement")
	var tick: int = 2
	tick = _drive_current_booking(demo, tick, "booking 1")
	_expect(demo.service_coordinator.active_obstacle != null, "obstacle stays active after booking 1")
	result = demo.service_coordinator.request_booking("sports_hall", "innovation_centre")
	_expect(result.valid, "booking 2 accepted with obstacle still active")
	tick = _drive_until_obstacle_hold(demo, tick + 1)
	_expect(tick >= 0, "booking 2 re-evaluates the persistent obstacle and holds safely")
	_expect(
		demo.service_coordinator.active_obstacle != null,
		"obstacle remains active while booking 2 is holding"
	)
	demo.service_coordinator.clear_obstacle()
	tick = _drive_current_booking(demo, tick + 1, "booking 2 after clear")
	_expect(tick >= 0, "clearing the persistent obstacle completes booking 2")
	var bookings: Array = [
		["library", "north_gate"],
		["innovation_centre", "sports_hall"]
	]
	for booking_index in range(bookings.size()):
		if tick < 0:
			break
		var next_booking: Array = bookings[booking_index]
		result = demo.service_coordinator.request_booking(next_booking[0], next_booking[1])
		_expect(result.valid, "booking %d accepted" % (booking_index + 3))
		if result.valid:
			tick = _drive_current_booking(
				demo,
				tick + 1,
				"booking %d" % (booking_index + 3)
			)
			_expect(tick >= 0, "booking %d completes" % (booking_index + 3))
	demo.queue_free()
	await process_frame

func _test_clear_at_any_point() -> void:
	var demo: Node = _new_demo()
	var result: Dictionary = demo.service_coordinator.request_booking("north_gate", "library")
	_expect(result.valid, "clear test booking accepted")
	demo.service_coordinator.place_obstacle(18.0)
	demo.service_coordinator.clear_obstacle()
	var tick: int = 1
	var completed: bool = false
	for index in range(MAX_TICKS):
		var snapshot: Dictionary = _step(demo, tick + index)
		if snapshot.service_state == PassengerJourney.BOARDING:
			demo.service_coordinator.confirm_boarding()
		if snapshot.service_state == PassengerJourney.DROPOFF:
			demo.service_coordinator.confirm_passenger_exit()
		if snapshot.service_state == PassengerJourney.IDLE:
			completed = true
			break
		if snapshot.blocked:
			break
	_expect(completed, "clearing the obstacle lets the journey continue normally")
	demo.queue_free()
	await process_frame
