extends SceneTree

const FIXED_STEP: float = 1.0 / 60.0
const MAX_TICKS: int = 12000
const PassengerJourney = preload("res://scripts/passenger_journey.gd")
const OffsetPathBuilder = preload("res://scripts/offset_path_builder.gd")
const VehicleDimensions = OffsetPathBuilder
const RoadDimensions = preload("res://scripts/road_dimensions.gd")

var failures: int = 0
var assertions: int = 0

func _initialize() -> void:
	call_deferred("_run_tests")

func _run_tests() -> void:
	await _test_visual_box_never_moves_and_general_clearance()
	await _test_rejected_bypass_holds_each_leg()
	await _test_accepted_bypass_completes_each_leg()
	await _test_rejected_hold_clears_and_completes_each_leg()
	await _test_lane_change_obstacle_input_guard()
	await _test_obstacle_inputs_in_other_states()
	if failures == 0:
		print("Phase 7G multi-route demo end-to-end tests passed: %d assertions." % assertions)
		quit(0)
	else:
		push_error("%d of %d Phase 7G assertions failed." % [failures, assertions])
		quit(1)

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
	coordinator.step(FIXED_STEP, tick)
	var snapshot: Dictionary = coordinator.get_service_snapshot()
	demo.ego_car.position = Vector3(snapshot.position_xz.x, 0.2, snapshot.position_xz.y)
	demo.ego_car.rotation.y = snapshot.heading_rad
	demo._update_obstacle_visual(snapshot)
	demo._update_hud()
	return snapshot

func _advance_to_state(demo: Node, target_state: String, tick_start: int) -> int:
	var tick: int = tick_start
	for index in range(MAX_TICKS):
		var snapshot: Dictionary = _step(demo, tick)
		var state: String = snapshot.service_state
		if state == PassengerJourney.BOARDING:
			demo.service_coordinator.confirm_boarding()
		if state == PassengerJourney.DROPOFF:
			demo.service_coordinator.confirm_passenger_exit()
		if state == target_state:
			return tick
		if state == PassengerJourney.BLOCKED:
			return -1
		tick += 1
	return -1

func _prepare_leg(demo: Node, leg: String, tick: int) -> int:
	demo.service_coordinator.request_booking("sports_hall", "innovation_centre")
	var target_state: String = PassengerJourney.TO_PICKUP
	if leg == "TO_DESTINATION":
		target_state = PassengerJourney.TO_DESTINATION
	elif leg == "RETURNING_TO_SERVICE":
		target_state = PassengerJourney.RETURNING_TO_SERVICE
	return _advance_to_state(demo, target_state, tick)

func _place_mid(demo: Node) -> void:
	var coordinator = demo.service_coordinator
	var snapshot: Dictionary = coordinator.get_service_snapshot()
	var navigation = coordinator.navigator.find_nearest_point(snapshot.position_xz, true)
	var progress: float = navigation.progress_m
	var distance: float = coordinator.navigator.total_length_m - 8.0
	if snapshot.service_state == PassengerJourney.TO_PICKUP:
		distance = lerpf(progress + 1.0, coordinator.navigator.total_length_m - 12.0, 0.5)
	if distance <= progress:
		distance = progress + 5.0
	coordinator.place_obstacle(distance, 4.0, "", "", 5.0)
	demo._update_obstacle_visual(coordinator.get_service_snapshot())

func _place_mid_accepted(demo: Node) -> void:
	var coordinator = demo.service_coordinator
	var snapshot: Dictionary = coordinator.get_service_snapshot()
	var navigation = coordinator.navigator.find_nearest_point(snapshot.position_xz, true)
	var progress: float = navigation.progress_m
	var distance: float = minf(progress + 18.0, coordinator.navigator.total_length_m - 11.5)
	coordinator.place_obstacle(distance)
	demo._update_obstacle_visual(coordinator.get_service_snapshot())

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
	var pos: Vector2 = Vector2(demo.obstacle_visual.global_position.x, demo.obstacle_visual.global_position.z)
	var forward: Vector2 = Vector2(sin(demo.obstacle_visual.rotation.y), cos(demo.obstacle_visual.rotation.y))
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

func _test_visual_box_never_moves_and_general_clearance() -> void:
	for leg in ["TO_PICKUP", "TO_DESTINATION", "RETURNING_TO_SERVICE"]:
		var demo: Node = _new_demo()
		var tick: int = _prepare_leg(demo, leg, 1)
		if tick >= 0:
			demo._place_obstacle_pressed()
			var before: Vector3 = demo.obstacle_visual.global_position
			var moved: bool = false
			var overlap: bool = false
			for index in range(900):
				_step(demo, tick + index)
				if demo.obstacle_visual.global_position.distance_to(before) > 0.001:
					moved = true
				if _oriented_clearance(_vehicle_rectangle(demo), _obstacle_rectangle(demo)) < -0.001:
					overlap = true
				if demo.service_coordinator.lane_change_active:
					break
			_expect(not moved, leg + " visual box remains at its fixed world position")
			_expect(not overlap, leg + " EgoCar footprint never overlaps active visual box")
		demo.queue_free()
		await process_frame

func _test_rejected_bypass_holds_each_leg() -> void:
	for leg in ["TO_PICKUP", "TO_DESTINATION", "RETURNING_TO_SERVICE"]:
		var demo: Node = _new_demo()
		var tick: int = _prepare_leg(demo, leg, 1)
		if tick >= 0:
			for warmup in range(90):
				_step(demo, tick + warmup)
			tick += 90
			_place_mid(demo)
			var persist: bool = false
			for index in range(1200):
				var snapshot: Dictionary = _step(demo, tick + index)
				if snapshot.no_way_hold_active:
					persist = true
				if snapshot.no_way_hold_active and "NO CLEAR PATH - WAITING" in demo.hud_label.text:
					pass
			_expect(persist, leg + " rejected bypass reaches NO CLEAR PATH - WAITING hold")
			if persist:
				var snapshot: Dictionary = demo.service_coordinator.get_service_snapshot()
				_expect("NO CLEAR PATH - WAITING" in demo.hud_label.text, leg + " HUD displays waiting while hold persists")
			_demo_clear_and_finish(demo, tick + 300)
		demo.queue_free()
		await process_frame

func _capture_original_route(demo: Node) -> Dictionary:
	var navigator = demo.service_coordinator.navigator
	var points: Array[Vector2] = []
	var distance: float = 0.0
	while distance <= navigator.total_length_m:
		points.append(navigator.get_point_at_distance(distance))
		distance += 0.1
	points.append(navigator.get_point_at_distance(navigator.total_length_m))
	return {"points": points, "total_m": navigator.total_length_m}

func _nearest_original(point: Vector2, route: Dictionary) -> Dictionary:
	var points: Array = route.points
	var best_distance: float = INF
	var best_progress: float = 0.0
	var best_lateral: float = 0.0
	var cumulative: float = 0.0
	for index in range(points.size() - 1):
		var a: Vector2 = points[index]
		var b: Vector2 = points[index + 1]
		var ab: Vector2 = b - a
		var length: float = ab.length()
		if length <= 0.0001:
			continue
		var t: float = clampf((point-a).dot(ab)/(length*length), 0.0, 1.0)
		var closest: Vector2 = a + ab*t
		var distance: float = point.distance_to(closest)
		if distance < best_distance:
			var tangent: Vector2 = ab.normalized()
			best_distance = distance
			best_progress = cumulative + t*length
			best_lateral = (point-closest).cross(tangent)
		cumulative += length
	return {"progress_m": best_progress, "lateral_m": best_lateral, "distance_m": best_distance}

func _obstacle_alongside_and_clearance(demo: Node, route: Dictionary) -> Dictionary:
	var vehicle: Array[Vector2] = _vehicle_rectangle(demo)
	var obstacle: Array[Vector2] = _obstacle_rectangle(demo)
	if obstacle.is_empty():
		return {"alongside": false, "clearance_m": INF}
	var vehicle_center: Vector2 = Vector2(demo.ego_car.global_position.x, demo.ego_car.global_position.z)
	var obstacle_center: Vector2 = Vector2(demo.obstacle_visual.global_position.x, demo.obstacle_visual.global_position.z)
	var nearest: Dictionary = _nearest_original(obstacle_center, route)
	var points: Array = route.points
	var obstacle_progress: float = nearest.progress_m
	var obstacle_tangent: Vector2 = Vector2.ZERO
	var cumulative: float = 0.0
	for index in range(points.size() - 1):
		var a: Vector2 = points[index]
		var b: Vector2 = points[index + 1]
		var length: float = (b-a).length()
		if obstacle_progress >= cumulative && obstacle_progress <= cumulative + length:
			obstacle_tangent = (b-a).normalized()
			break
		cumulative += length
	if obstacle_tangent == Vector2.ZERO:
		obstacle_tangent = Vector2(0.0, 1.0)
	var longitudinal: float = (vehicle_center-obstacle_center).dot(obstacle_tangent)
	var vehicle_near: float = longitudinal - VehicleDimensions.VEHICLE_LENGTH_M*0.5
	var vehicle_far: float = longitudinal + VehicleDimensions.VEHICLE_LENGTH_M*0.5
	var obstacle_near: float = -float(demo.service_coordinator.active_obstacle.length_m)*0.5
	var obstacle_far: float = float(demo.service_coordinator.active_obstacle.length_m)*0.5
	var alongside: bool = vehicle_far >= obstacle_near && vehicle_near <= obstacle_far
	var clearance: float = _oriented_clearance(vehicle, obstacle) if alongside else INF
	return {"alongside": alongside, "clearance_m": clearance}

func _road_edge_distance(demo: Node, route: Dictionary) -> Dictionary:
	var position: Vector2 = Vector2(demo.ego_car.global_position.x, demo.ego_car.global_position.z)
	var nearest: Dictionary = _nearest_original(position, route)
	var distance: float = RoadDimensions.ROAD_WIDTH_M*0.5 - absf(nearest.lateral_m) - VehicleDimensions.VEHICLE_WIDTH_M*0.5
	return {"distance_m": distance, "progress_m": nearest.progress_m, "lateral_m": nearest.lateral_m}

func _leg_complete(demo: Node, leg: String) -> bool:
	var snapshot: Dictionary = demo.service_coordinator.get_service_snapshot()
	if leg.begins_with("TO_PICKUP"):
		return snapshot.service_state == PassengerJourney.BOARDING
	if leg.begins_with("TO_DESTINATION"):
		return snapshot.service_state == PassengerJourney.DROPOFF
	if leg.begins_with("RETURNING_TO_SERVICE"):
		return snapshot.service_state == PassengerJourney.IDLE
	return false

func _run_accepted_evidence(demo: Node, leg: String, tick: int, route: Dictionary) -> Dictionary:
	var obstacle = demo.service_coordinator.active_obstacle
	var obstacle_far: float = obstacle.distance_along_route_m + obstacle.length_m*0.5
	var original_start_progress: float = demo.service_coordinator.navigator.find_nearest_point(
		Vector2(demo.ego_car.global_position.x, demo.ego_car.global_position.z), true
	).progress_m
	var accepted: bool = false
	var passed: bool = false
	var overlap: bool = false
	var completed: bool = false
	var bypass_ticks: int = 0
	var saw_lane_change: bool = false
	var min_alongside: float = INF
	var min_road_edge: float = INF
	var min_road_edge_progress: float = 0.0
	var max_lateral_tracking: float = 0.0
	var max_lateral_tracking_progress: float = 0.0
	var rejoin_distance: float = INF
	for index in range(MAX_TICKS):
		var snapshot: Dictionary = _step(demo, tick + index)
		var state_at_tick: String = snapshot.service_state
		if snapshot.service_state == PassengerJourney.BOARDING:
			demo.service_coordinator.confirm_boarding()
		if snapshot.service_state == PassengerJourney.DROPOFF:
			demo.service_coordinator.confirm_passenger_exit()
		var nearest: Dictionary = _nearest_original(
			Vector2(demo.ego_car.global_position.x, demo.ego_car.global_position.z), route
		)
		if snapshot.lane_change_active:
			accepted = true
			saw_lane_change = true
			bypass_ticks += 1
			rejoin_distance = minf(rejoin_distance, nearest.distance_m)
		elif saw_lane_change:
			bypass_ticks += 1
			if not is_finite(rejoin_distance):
				rejoin_distance = nearest.distance_m
		var original_progress: float = nearest.progress_m
		if original_progress >= obstacle_far:
			passed = true
		var alongside: Dictionary = _obstacle_alongside_and_clearance(demo, route)
		if alongside.alongside:
			min_alongside = minf(min_alongside, alongside.clearance_m)
		var edge: Dictionary = _road_edge_distance(demo, route)
		if snapshot.lane_change_active && alongside.alongside:
			if edge.distance_m < min_road_edge:
				min_road_edge = edge.distance_m
				min_road_edge_progress = edge.progress_m
		var tracking: float = absf(float(snapshot.get("maximum_cross_track_error_m", 0.0)))
		if tracking > max_lateral_tracking:
			max_lateral_tracking = tracking
			max_lateral_tracking_progress = original_progress
		var obstacle_clearance: float = _oriented_clearance(_vehicle_rectangle(demo), _obstacle_rectangle(demo))
		if obstacle_clearance < -0.001:
			overlap = true
		print("EVIDENCE %s tick=%d original_progress=%.3f obstacle_far=%.3f alongside_clearance=%s road_edge_distance=%.3f lateral_m=%.3f lane_change=%s obstacle_hold=%s no_way_hold=%s" % [
			leg, tick + index, original_progress, obstacle_far,
			("%.3f" % alongside.clearance_m) if alongside.alongside else "-",
			edge.distance_m, edge.lateral_m,
			str(snapshot.lane_change_active), str(snapshot.obstacle_hold), str(snapshot.no_way_hold_active)
		])
		if leg.begins_with("TO_PICKUP") && state_at_tick == PassengerJourney.BOARDING:
			completed = true
			break
		if leg.begins_with("TO_DESTINATION") && state_at_tick == PassengerJourney.DROPOFF:
			completed = true
			break
		if leg.begins_with("RETURNING_TO_SERVICE") && state_at_tick == PassengerJourney.IDLE:
			completed = true
			break
		if snapshot.blocked:
			break
	var rejoin_text: String = "%.3f" % rejoin_distance if is_finite(rejoin_distance) else "-"
	print("EVIDENCE SUMMARY %s passed_far_end=%s min_alongside=%s min_road_edge=%.3f at_progress=%.3f rejoin_distance=%s max_tracking=%.3f at_progress=%.3f bypass_ticks=%d accepted=%s completed=%s overlap=%s" % [
		leg, str(passed), ("%.3f" % min_alongside) if is_finite(min_alongside) else "-",
		min_road_edge, min_road_edge_progress, rejoin_text,
		max_lateral_tracking, max_lateral_tracking_progress,
		bypass_ticks, str(accepted), str(completed), str(overlap)
	])
	var result: Dictionary = {
		"accepted": accepted,
		"passed": passed,
		"completed": completed,
		"overlap": overlap,
		"min_alongside": min_alongside,
		"min_road_edge": min_road_edge,
		"min_road_edge_progress": min_road_edge_progress,
		"rejoin_distance": rejoin_distance,
		"bypass_ticks": bypass_ticks
	}
	return result

func _test_accepted_bypass_completes_each_leg() -> void:
	for placement in ["DEFAULT", "MID_LEG"]:
		for leg in ["TO_PICKUP", "TO_DESTINATION", "RETURNING_TO_SERVICE"]:
			var demo: Node = _new_demo()
			var tick: int = _prepare_leg(demo, leg, 1)
			if tick >= 0:
				if placement == "MID_LEG":
					for warmup in range(90):
						_step(demo, tick + warmup)
					tick += 90
				var route: Dictionary = _capture_original_route(demo)
				if placement == "DEFAULT":
					demo._place_obstacle_pressed()
				else:
					_place_mid_accepted(demo)
				var result: Dictionary = _run_accepted_evidence(demo, leg + "_" + placement, tick, route)
				_expect(result.accepted, leg + " " + placement + " accepted bypass starts lane change")
				_expect(result.passed, leg + " " + placement + " shuttle centre passes obstacle far end")
				_expect(not result.overlap, leg + " " + placement + " accepted bypass has no footprint overlap")
				_expect(result.completed, leg + " " + placement + " accepted-bypass journey completes")
				if is_finite(result.min_alongside):
					_expect(result.min_alongside >= OffsetPathBuilder.LATERAL_MARGIN_M - 0.05,
						leg + " " + placement + " clearance alongside >= 0.30 m minus 0.05 m tolerance")
				else:
					_expect(false, leg + " " + placement + " has alongside-obstacle clearance sample")
				_expect(result.min_road_edge >= OffsetPathBuilder.ROAD_EDGE_MARGIN_M - 0.05,
					leg + " " + placement + " road-edge distance >= 0.30 m minus 0.05 m tolerance")
				if result.completed:
					_expect(is_finite(result.rejoin_distance) && result.rejoin_distance <= 0.5,
						leg + " " + placement + " rejoins original route within 0.50 m")
			demo.queue_free()
			await process_frame

func _test_rejected_hold_clears_and_completes_each_leg() -> void:
	for leg in ["TO_PICKUP", "TO_DESTINATION", "RETURNING_TO_SERVICE"]:
		var demo: Node = _new_demo()
		var tick: int = _prepare_leg(demo, leg, 1)
		if tick >= 0:
			for warmup in range(90):
				_step(demo, tick + warmup)
			tick += 90
			_place_mid(demo)
			for index in range(180):
				_step(demo, tick + index)
			demo.clear_obstacle_button.emit_signal("pressed")
			var completed: bool = _demo_clear_and_finish(demo, tick + 180)
			_expect(completed, leg + " clearing rejected hold resumes and completes journey")
		demo.queue_free()
		await process_frame

func _test_lane_change_obstacle_input_guard() -> void:
	for leg in ["TO_PICKUP", "TO_DESTINATION", "RETURNING_TO_SERVICE"]:
		var demo: Node = _new_demo()
		var tick: int = _prepare_leg(demo, leg, 1)
		if tick >= 0:
			for warmup in range(90):
				_step(demo, tick + warmup)
			tick += 90
			_place_mid_accepted(demo)
			var lane_started: bool = false
			for index in range(1200):
				var snapshot: Dictionary = _step(demo, tick + index)
				if snapshot.lane_change_active:
					lane_started = true
					tick += index
					break
			_expect(lane_started, leg + " lane change starts before obstacle-input guard test")
			if lane_started:
				var before: Vector3 = demo.obstacle_visual.global_position
				var result: Dictionary = demo.service_coordinator.place_obstacle(
					demo.service_coordinator.active_obstacle.distance_along_route_m + 2.0
				)
				_expect(str(result.get("failure_reason", "")) == "obstacle_locked_lane_change",
					leg + " Place obstacle is rejected during lane change")
				_expect(demo.obstacle_visual.global_position.distance_to(before) <= 0.001,
					leg + " visual box stays put when Place is rejected")
				demo.clear_obstacle_button.emit_signal("pressed")
				var bypass_survives: bool = true
				for index in range(20):
					var snapshot: Dictionary = _step(demo, tick + 1 + index)
					if not snapshot.lane_change_active:
						bypass_survives = false
						break
					if snapshot.blocked:
						bypass_survives = false
						break
				_expect(bypass_survives, leg + " Clear keeps the installed bypass active")
				var completed: bool = _demo_clear_and_finish(demo, tick + 21)
				_expect(completed, leg + " Clear during lane change completes the journey")
		demo.queue_free()
		await process_frame

func _test_obstacle_inputs_in_other_states() -> void:
	var idle_demo: Node = _new_demo()
	idle_demo._place_obstacle_pressed()
	_expect(idle_demo.service_coordinator.active_obstacle == null,
		"idle Place obstacle is ignored without an active route")
	idle_demo.clear_obstacle_button.emit_signal("pressed")
	_expect(idle_demo.service_coordinator.active_obstacle == null,
		"idle Clear obstacle leaves the idle journey clear")
	idle_demo.queue_free()
	await process_frame

	for leg in ["TO_PICKUP", "TO_DESTINATION", "RETURNING_TO_SERVICE"]:
		var demo: Node = _new_demo()
		var tick: int = _prepare_leg(demo, leg, 1)
		if tick >= 0:
			for warmup in range(30):
				_step(demo, tick + warmup)
			tick += 30
			demo._place_obstacle_pressed()
			var first_visible: bool = demo.obstacle_visual.visible
			demo._place_obstacle_pressed()
			_expect(first_visible && demo.obstacle_visual.visible,
				leg + " Place remains usable outside lane change")
			demo.clear_obstacle_button.emit_signal("pressed")
			_expect(not demo.obstacle_visual.visible,
				leg + " Clear removes the obstacle outside lane change")
			var completed: bool = _demo_clear_and_finish(demo, tick + 1)
			_expect(completed, leg + " journey completes after pre-bypass Place/Clear")
		demo.queue_free()
		await process_frame

func _demo_clear_and_finish(demo: Node, tick: int) -> bool:
	demo.service_coordinator.clear_obstacle()
	demo._update_obstacle_visual(demo.service_coordinator.get_service_snapshot())
	var leg: String = demo.service_coordinator.journey.state
	for index in range(MAX_TICKS):
		var snapshot: Dictionary = _step(demo, tick + index)
		if leg == PassengerJourney.TO_PICKUP and snapshot.service_state == PassengerJourney.BOARDING:
			return true
		if leg == PassengerJourney.TO_DESTINATION and snapshot.service_state == PassengerJourney.DROPOFF:
			return true
		if leg == PassengerJourney.RETURNING_TO_SERVICE and snapshot.service_state == PassengerJourney.IDLE:
			return true
		if snapshot.blocked:
			return false
	return false
