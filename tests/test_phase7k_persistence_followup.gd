extends SceneTree

const FIXED_STEP: float = 1.0 / 60.0
const HOLD_CONFIRM_TICKS: int = 120
const MAX_LEG_TICKS: int = 12000
const PassengerJourney = preload("res://scripts/passenger_journey.gd")
const OffsetPathBuilder = preload("res://scripts/offset_path_builder.gd")
const CampusRoutePlanner = preload("res://scripts/campus_route_planner.gd")
const MultiRouteDemo = preload("res://scripts/multi_route_demo.gd")

var failures: int = 0
var assertions: int = 0
var current_test: String = ""
var test_start_assertions: int = 0
var diagnostic: FileAccess
var leg_rows: Array[Dictionary] = []

func _initialize() -> void:
	call_deferred("_run_tests")

func _run_tests() -> void:
	diagnostic = FileAccess.open(
		"C:/Users/USER/Documents/easy-drive-reports/phase7k-followup-ticks.log",
		FileAccess.WRITE
	)
	if diagnostic == null:
		push_error("Could not open phase7k-followup-ticks.log")
		quit(1)
		return

	await _test_never_cleared()
	_end_test()
	await _test_clear_after_hold()
	_end_test()
	diagnostic.flush()
	diagnostic.close()
	if failures == 0:
		print("Phase 7K persistence follow-up passed: %d assertions." % assertions)
		quit(0)
	else:
		push_error("%d of %d Phase 7K follow-up assertions failed." % [failures, assertions])
		quit(1)

func _begin_test(name: String) -> void:
	current_test = name
	test_start_assertions = assertions
	leg_rows.clear()

func _end_test() -> void:
	print("TEST_COUNT|%s|%d" % [current_test, assertions - test_start_assertions])

func _expect(condition: bool, message: String) -> void:
	assertions += 1
	if not condition:
		failures += 1
		push_error("FAIL|%s|%s" % [current_test, message])

func _new_demo() -> Node:
	var packed: PackedScene = load("res://scenes/multi_route_demo.tscn")
	var demo: Node = packed.instantiate()
	root.add_child(demo)
	demo.set_physics_process(false)
	return demo

func _new_leg(label: String) -> Dictionary:
	var leg: Dictionary = {
		"label": label,
		"crossed_box": false,
		"decision": "none",
		"min_clearance_m": INF,
		"overlap_free": true,
		"completed": false,
		"tick_count": 0
	}
	leg_rows.append(leg)
	return leg

func _assert_leg_clearance(leg: Dictionary) -> void:
	if int(leg.tick_count) > 0 && not bool(leg.get("clearance_asserted", false)):
		leg["clearance_asserted"] = true
		_expect(
			bool(leg.overlap_free),
			"%s footprint never overlaps the obstacle" % str(leg.label)
		)

func _step(demo: Node, tick: int, leg: Dictionary) -> Dictionary:
	var coordinator = demo.service_coordinator
	coordinator.step(FIXED_STEP, tick)
	var snapshot: Dictionary = coordinator.get_service_snapshot()
	demo.ego_car.position = Vector3(snapshot.position_xz.x, 0.2, snapshot.position_xz.y)
	demo.ego_car.rotation.y = snapshot.heading_rad
	demo._update_obstacle_visual(snapshot)
	demo._update_hud()
	_observe_tick(demo, tick, snapshot, leg)
	return snapshot

func _observe_tick(demo: Node, tick: int, snapshot: Dictionary, leg: Dictionary) -> void:
	leg["tick_count"] = int(leg.get("tick_count", 0)) + 1
	var obstacle = demo.service_coordinator.active_obstacle
	var clearance: float = INF
	if obstacle != null && demo.obstacle_visual != null && demo.obstacle_visual.visible:
		clearance = _oriented_clearance(
			_vehicle_rectangle(demo),
			_obstacle_rectangle(demo)
		)
		leg["min_clearance_m"] = minf(float(leg.min_clearance_m), clearance)
		leg["overlap_free"] = bool(leg.overlap_free) && clearance >= 0.0
		if is_finite(float(obstacle.distance_along_route_m)):
			leg["crossed_box"] = true
	if snapshot.obstacle_hold:
		leg["decision"] = "stop"
	if snapshot.no_way_hold_active:
		leg["decision"] = "hold"
	if snapshot.lane_change_active:
		leg["decision"] = "bypass"

	var box_position: Vector2 = Vector2(INF, INF)
	if demo.obstacle_visual != null:
		box_position = Vector2(
			demo.obstacle_visual.global_position.x,
			demo.obstacle_visual.global_position.z
		)
	diagnostic.store_line(
		(
			"test=%s leg=%s tick=%d state=%s decision=%s clearance=%.3f speed=%.3f "
			+ "hold=%s lane=%s wait=%.3f rejoin=%.3f box=(%.3f,%.3f) ego=(%.3f,%.3f)"
		) % [
			current_test,
			str(leg.label),
			tick,
			str(snapshot.service_state),
			str(leg.decision),
			clearance,
			float(snapshot.speed_mps),
			str(snapshot.no_way_hold_active),
			str(snapshot.lane_change_active),
			float(snapshot.lane_change_wait_elapsed_s),
			float(snapshot.bypass_rejoin_distance_m),
			box_position.x,
			box_position.y,
			snapshot.position_xz.x,
			snapshot.position_xz.y
		]
	)

func _finish_leg(leg: Dictionary) -> void:
	if bool(leg.get("completion_asserted", false)):
		return
	_assert_leg_clearance(leg)
	if int(leg.tick_count) > 0:
		leg["completion_asserted"] = true
		_expect(
			bool(leg.completed),
			"%s reaches its requested service state" % str(leg.label)
		)

func _drive_to_state(
	demo: Node,
	target_state: String,
	tick_start: int,
	leg: Dictionary,
	capture_builder_attempt: bool = false
) -> int:
	var coordinator = demo.service_coordinator
	var builder_logged: bool = false
	var held_ticks: int = 0
	for index in range(MAX_LEG_TICKS):
		var tick: int = tick_start + index
		if capture_builder_attempt && not builder_logged \
			&& coordinator.lane_change_wait_elapsed_s + FIXED_STEP \
				>= OffsetPathBuilder.HOLD_BEFORE_BYPASS_S:
			_log_builder_metrics(str(leg.label), coordinator)
			builder_logged = true
		var snapshot: Dictionary = _step(demo, tick, leg)
		if snapshot.service_state == target_state:
			leg.completed = true
			_finish_leg(leg)
			return tick
		if snapshot.no_way_hold_active:
			held_ticks += 1
			if held_ticks >= HOLD_CONFIRM_TICKS:
				_finish_leg(leg)
				return -1
		else:
			held_ticks = 0
		if snapshot.blocked:
			_finish_leg(leg)
			return -1
	_finish_leg(leg)
	return -1

func _wait_for_expected_hold(
	demo: Node,
	tick_start: int,
	leg: Dictionary
) -> Dictionary:
	var coordinator = demo.service_coordinator
	var initial_box: Vector3 = demo.obstacle_visual.global_position
	var hold_ticks: int = 0
	var stationary: bool = true
	var fixed_box: bool = true
	var booking_alive: bool = true
	var state_is_pickup: bool = true
	var builder_logged: bool = false
	var last_tick: int = tick_start
	for index in range(MAX_LEG_TICKS):
		last_tick = tick_start + index
		var snapshot: Dictionary = _step(demo, last_tick, leg)
		if snapshot.no_way_hold_active:
			hold_ticks += 1
			if not builder_logged:
				_log_builder_metrics(str(leg.label), coordinator)
				builder_logged = true
			stationary = stationary \
				&& float(snapshot.speed_mps) <= OffsetPathBuilder.ARRIVAL_SPEED_TOLERANCE_MPS
			fixed_box = fixed_box \
				&& demo.obstacle_visual.global_position.distance_to(initial_box) <= 0.001
			booking_alive = booking_alive \
				&& not Dictionary(snapshot.active_booking).is_empty()
			state_is_pickup = state_is_pickup \
				&& snapshot.service_state == PassengerJourney.TO_PICKUP
			if hold_ticks >= HOLD_CONFIRM_TICKS:
				break
		elif snapshot.service_state == PassengerJourney.BOARDING:
			leg.completed = true
			break
		if snapshot.blocked:
			break

	print(
		"HOLD_EVIDENCE|%s|ticks=%d|stationary=%s|fixed_box=%s|booking_alive=%s|pickup_state=%s"
		% [
			current_test,
			hold_ticks,
			str(stationary),
			str(fixed_box),
			str(booking_alive),
			str(state_is_pickup)
		]
	)
	_expect(
		hold_ticks >= HOLD_CONFIRM_TICKS,
		"NO CLEAR PATH hold persists for %d consecutive ticks (%.2f seconds)"
		% [HOLD_CONFIRM_TICKS, HOLD_CONFIRM_TICKS * FIXED_STEP]
	)
	if hold_ticks >= HOLD_CONFIRM_TICKS:
		_expect(
			demo.hud_label.text.contains("NO CLEAR PATH - WAITING"),
			"HUD shows NO CLEAR PATH - WAITING during the confirmed hold"
		)
		_expect(stationary, "shuttle stays stationary for the full confirmed hold")
		_expect(fixed_box, "obstacle world position stays fixed for the full confirmed hold")
		_expect(booking_alive && state_is_pickup, "booking remains alive in the pickup leg")
		_log_builder_metrics(str(leg.label), coordinator, true)
	diagnostic.store_line(
		"HOLD_SUMMARY|test=%s|leg=%s|ticks=%d|tick_count=%d"
		% [current_test, str(leg.label), hold_ticks, int(leg.tick_count)]
	)
	return {
		"ticks": hold_ticks,
		"last_tick": last_tick,
		"stationary": stationary,
		"fixed_box": fixed_box,
		"booking_alive": booking_alive,
		"state_is_pickup": state_is_pickup
	}

func _prepare_booking_one(demo: Node, tick_start: int) -> Dictionary:
	var coordinator = demo.service_coordinator
	var request: Dictionary = coordinator.request_booking("north_gate", "library")
	_expect(request.get("valid", false), "booking 1 North Gate to Library is accepted")
	if not request.get("valid", false):
		return {"valid": false, "tick": tick_start}

	var tick: int = tick_start
	var pickup: Dictionary = _new_leg("booking 1 pickup")
	var initial: Dictionary = coordinator.get_service_snapshot()
	if initial.service_state != PassengerJourney.BOARDING:
		initial = _step(demo, tick, pickup)
		tick += 1
	if initial.service_state == PassengerJourney.BOARDING:
		pickup.completed = true
	else:
		_expect(false, "booking 1 reaches North Gate boarding")
	_finish_leg(pickup)
	coordinator.confirm_boarding()

	var placement: Dictionary = coordinator.place_obstacle(18.0)
	demo._update_obstacle_visual(coordinator.get_service_snapshot())
	_expect(placement.get("valid", false), "fixed obstacle is placed before booking 1 destination")
	_expect(demo.obstacle_visual.visible, "obstacle is visible for booking 1 destination")
	var route_plan: Dictionary = coordinator.planner.plan_route("north_gate", "library")
	var initial_segments: PackedStringArray = route_plan.get(
		"segment_ids",
		PackedStringArray()
	)
	_expect(not initial_segments.is_empty(), "booking 1 route identifies the blocked segment")
	var blocked_segment: String = str(initial_segments[0]) if not initial_segments.is_empty() else ""
	print("BLOCKED_SEGMENT|%s|%s" % [current_test, blocked_segment])
	if not blocked_segment.is_empty():
		_test_alternative_route(coordinator, blocked_segment)
	return {"valid": true, "tick": tick, "blocked_segment": blocked_segment}

func _test_alternative_route(coordinator: RefCounted, blocked_segment: String) -> void:
	var unavailable := PackedStringArray([blocked_segment])
	var filtered_network: RefCounted = MultiRouteDemo.SegmentFilteredNetwork.new(
		coordinator.network,
		unavailable
	)
	var planner = CampusRoutePlanner.new(filtered_network)
	var route: Dictionary = planner.plan_route("north_gate", "sports_hall")
	var route_segments: PackedStringArray = route.get("segment_ids", PackedStringArray())
	var has_alternative: bool = bool(route.get("valid", false)) \
		&& not route_segments.has(blocked_segment)
	print(
		"ALTERNATIVE_ROUTE|%s|exists=%s|blocked=%s|segments=%s|failure_reason=%s"
		% [
			current_test,
			str(has_alternative),
			blocked_segment,
			str(route_segments),
			str(route.get("failure_reason", ""))
		]
	)
	_expect(
		route.has("valid") && route.has("failure_reason"),
		"unavailable-segment planner returns a route result"
	)

func _check_booking_two_flags(coordinator: RefCounted) -> void:
	var flags_before: Dictionary = {
		"lane_change_active": coordinator.lane_change_active,
		"lane_change_wait_elapsed_s": coordinator.lane_change_wait_elapsed_s,
		"no_way_hold_active": coordinator.no_way_hold_active,
		"bypass_rejoin_distance_m": coordinator.bypass_rejoin_distance_m
	}
	var result: Dictionary = coordinator.request_booking("sports_hall", "innovation_centre")
	_expect(result.get("valid", false), "booking 2 Sports Hall to Innovation Centre is accepted")
	var reset_values: Dictionary = {
		"lane_change_active": coordinator.lane_change_active,
		"lane_change_wait_elapsed_s": coordinator.lane_change_wait_elapsed_s,
		"no_way_hold_active": coordinator.no_way_hold_active,
		"bypass_rejoin_distance_m": coordinator.bypass_rejoin_distance_m
	}
	print(
		"BOOKING2_FLAGS|%s|before=%s|after=%s"
		% [current_test, str(flags_before), str(reset_values)]
	)
	_expect(
		not coordinator.lane_change_active
			&& is_zero_approx(coordinator.lane_change_wait_elapsed_s)
			&& not coordinator.no_way_hold_active
			&& is_equal_approx(coordinator.bypass_rejoin_distance_m, -1.0),
		"booking 2 route installation resets all bypass, lane-change, and hold flags"
	)
	diagnostic.store_line(
		"BOOKING2_FLAGS|%s|before=%s|after=%s"
		% [current_test, str(flags_before), str(reset_values)]
	)

func _run_to_hold(demo: Node, tick: int) -> Dictionary:
	var coordinator = demo.service_coordinator
	var pickup: Dictionary = _new_leg("booking 2 pickup")
	var hold: Dictionary = _wait_for_expected_hold(demo, tick, pickup)
	_assert_leg_clearance(pickup)
	return {"leg": pickup, "hold": hold}

func _continue_booking_two_to_four(
	demo: Node,
	tick_start: int,
	pickup_leg: Dictionary
) -> int:
	var coordinator = demo.service_coordinator
	var tick: int = tick_start
	var pickup_tick: int = _drive_to_state(
		demo,
		PassengerJourney.BOARDING,
		tick,
		pickup_leg
	)
	if pickup_tick < 0:
		return -1
	tick = pickup_tick + 1
	coordinator.confirm_boarding()
	var booking_two_destination: Dictionary = _new_leg("booking 2 destination")
	tick = _drive_to_state(demo, PassengerJourney.DROPOFF, tick, booking_two_destination)
	if tick < 0:
		return -1
	coordinator.confirm_passenger_exit()
	var booking_two_return: Dictionary = _new_leg("booking 2 return")
	tick = _drive_to_state(demo, PassengerJourney.IDLE, tick + 1, booking_two_return)
	if tick < 0:
		return -1

	var bookings: Array[Array] = [
		["library", "north_gate"],
		["innovation_centre", "sports_hall"]
	]
	for index in range(bookings.size()):
		var booking: Array = bookings[index]
		var number: int = index + 3
		var accepted: Dictionary = coordinator.request_booking(
			str(booking[0]),
			str(booking[1])
		)
		_expect(
			accepted.get("valid", false),
			"booking %d %s to %s is accepted" % [number, booking[0], booking[1]]
		)
		if not accepted.get("valid", false):
			return -1
		var pickup: Dictionary = _new_leg("booking %d pickup" % number)
		tick = _drive_to_state(demo, PassengerJourney.BOARDING, tick + 1, pickup)
		if tick < 0:
			return -1
		coordinator.confirm_boarding()
		var destination: Dictionary = _new_leg("booking %d destination" % number)
		tick = _drive_to_state(
			demo,
			PassengerJourney.DROPOFF,
			tick + 1,
			destination
		)
		if tick < 0:
			return -1
		coordinator.confirm_passenger_exit()
		var returning: Dictionary = _new_leg("booking %d return" % number)
		tick = _drive_to_state(demo, PassengerJourney.IDLE, tick + 1, returning)
		if tick < 0:
			return -1
	return tick

func _run_initial_legs(demo: Node, tick: int) -> Dictionary:
	var coordinator = demo.service_coordinator
	var destination: Dictionary = _new_leg("booking 1 destination")
	var destination_tick: int = _drive_to_state(
		demo,
		PassengerJourney.DROPOFF,
		tick,
		destination,
		true
	)
	if destination_tick < 0:
		return {"valid": false, "tick": tick}
	coordinator.confirm_passenger_exit()
	var returning: Dictionary = _new_leg("booking 1 return")
	var return_tick: int = _drive_to_state(
		demo,
		PassengerJourney.IDLE,
		destination_tick + 1,
		returning
	)
	return {"valid": return_tick >= 0, "tick": return_tick + 1}

func _test_never_cleared() -> void:
	_begin_test("never-cleared")
	var demo: Node = _new_demo()
	var prepared: Dictionary = _prepare_booking_one(demo, 1)
	if prepared.valid:
		var initial: Dictionary = _run_initial_legs(demo, int(prepared.tick))
		if initial.valid:
			_check_booking_two_flags(demo.service_coordinator)
			var held: Dictionary = _run_to_hold(demo, int(initial.tick))
			var hold: Dictionary = held.hold
			_expect(
				int(hold.get("ticks", 0)) >= HOLD_CONFIRM_TICKS,
				"never-cleared scenario ends after the expected persistent hold"
			)
	print("NEVER_CLEARED|ticks_per_leg_are_in_LEG_TABLE|obstacle_cleared=false")
	_print_leg_table()
	demo.queue_free()
	await process_frame

func _test_clear_after_hold() -> void:
	_begin_test("clear-after-hold")
	var demo: Node = _new_demo()
	var prepared: Dictionary = _prepare_booking_one(demo, 1)
	if not prepared.valid:
		demo.queue_free()
		await process_frame
		return
	var initial: Dictionary = _run_initial_legs(demo, int(prepared.tick))
	if not initial.valid:
		demo.queue_free()
		await process_frame
		return
	var coordinator = demo.service_coordinator
	_check_booking_two_flags(coordinator)
	var held: Dictionary = _run_to_hold(demo, int(initial.tick))
	var pickup_leg: Dictionary = held.leg
	var hold: Dictionary = held.hold
	if int(hold.get("ticks", 0)) >= HOLD_CONFIRM_TICKS:
		coordinator.clear_obstacle()
		demo._update_obstacle_visual(coordinator.get_service_snapshot())
		_expect(coordinator.active_obstacle == null, "test clears the obstacle after expected hold")
		_expect(not demo.obstacle_visual.visible, "cleared obstacle is removed from the world")
		pickup_leg.completed = false
		var completed_tick: int = _drive_to_state(
			demo,
			PassengerJourney.BOARDING,
			int(hold.last_tick) + 1,
			pickup_leg
		)
		if completed_tick >= 0:
			pickup_leg.completed = true
			_finish_leg(pickup_leg)
			var final_tick: int = _continue_booking_two_to_four(
				demo,
				completed_tick + 1,
				pickup_leg
			)
			_expect(final_tick >= 0, "bookings 2 through 4 complete after clearing")
			_expect(
				coordinator.active_obstacle == null,
				"later legs run with no obstacle remaining in the world"
			)
	else:
		_expect(false, "clear-after-hold reaches the expected hold before clearing")
	print("CLEAR_AFTER_HOLD|ticks_per_leg_are_in_LEG_TABLE|cleared_after_hold=true")
	_print_leg_table()
	demo.queue_free()
	await process_frame

func _log_builder_metrics(
	label: String,
	coordinator: RefCounted,
	after_hold: bool = false
) -> void:
	var obstacle = coordinator.active_obstacle
	if obstacle == null || not obstacle.active:
		return
	var position := Vector2(
		coordinator.dynamics.position_x_m,
		coordinator.dynamics.position_z_m
	)
	var localization: Dictionary = coordinator.navigator.find_nearest_point(position, true)
	var progress: float = float(localization.get("progress_m", -1.0))
	var obstacle_distance: float = float(obstacle.distance_along_route_m)
	var remaining: float = coordinator.navigator.total_length_m - progress
	var rejoin: float = obstacle_distance + obstacle.length_m \
		+ OffsetPathBuilder.MIN_REJOIN_CLEARANCE_M
	var required_offset: float = obstacle.width_m * 0.5 \
		+ OffsetPathBuilder.VEHICLE_WIDTH_M * 0.5 \
		+ OffsetPathBuilder.LATERAL_MARGIN_M
	var offset: float = required_offset + OffsetPathBuilder.BYPASS_CLEARANCE_RESERVE_M
	var curvature_limit: float = tan(coordinator.dynamics.steering_limit_rad) \
		/ coordinator.dynamics.wheelbase_m
	var transition_length: float = sqrt(6.0 * offset / curvature_limit)
	var rejoin_point: Vector2 = coordinator.navigator.get_point_at_distance(rejoin)
	var nearest_zone_name: String = "none"
	var nearest_zone_distance: float = INF
	for node in coordinator.network.get_nodes():
		var distance: float = rejoin_point.distance_to(node.position_xz)
		if distance < nearest_zone_distance:
			nearest_zone_distance = distance
			nearest_zone_name = "junction:" + str(node.get("id", ""))
	for station in coordinator.network.get_stations():
		var distance: float = rejoin_point.distance_to(station.stop_position_xz)
		if distance < nearest_zone_distance:
			nearest_zone_distance = distance
			nearest_zone_name = "station:" + str(station.get("id", ""))

	var next_zone_name: String = "none"
	var next_zone_route_gap: float = INF
	var first_sample: int = ceili(maxf(progress, obstacle_distance) * 4.0)
	var end_sample: int = ceili(coordinator.navigator.total_length_m * 4.0)
	for sample_index in range(first_sample, end_sample):
		var route_distance: float = float(sample_index) * 0.25
		var route_point: Vector2 = coordinator.navigator.get_point_at_distance(route_distance)
		for node in coordinator.network.get_nodes():
			if route_point.distance_to(node.position_xz) < OffsetPathBuilder.JUNCTION_ZONE_M:
				next_zone_route_gap = route_distance - obstacle_distance
				next_zone_name = "junction:" + str(node.get("id", ""))
				break
		if not is_finite(next_zone_route_gap):
			for station in coordinator.network.get_stations():
				if route_point.distance_to(station.stop_position_xz) \
					< OffsetPathBuilder.STATION_STOP_ZONE_M:
					next_zone_route_gap = route_distance - obstacle_distance
					next_zone_name = "station:" + str(station.get("id", ""))
					break
		if is_finite(next_zone_route_gap):
			break

	var builder_result: Dictionary = coordinator.offset_path_builder.build(
		coordinator.navigator,
		coordinator.network,
		position,
		coordinator.dynamics.heading_rad,
		coordinator.dynamics.speed_mps,
		obstacle,
		coordinator.road_width_m,
		coordinator.dynamics.wheelbase_m,
		coordinator.dynamics.steering_limit_rad
	)
	var max_curvature: String = "not evaluated"
	if builder_result.has("max_curvature_per_m"):
		max_curvature = "%.6f" % float(builder_result.max_curvature_per_m)
	var data: String = (
		"GEOMETRY|%s|phase=%s|failure_reason=%s|progress_m=%.3f|route_distance_to_box_m=%.3f"
		+ "|remaining_leg_m=%.3f|required_rejoin_s=%.3f|rejoin_point=(%.3f,%.3f)"
		+ "|next_zone=%s|box_to_next_zone_center_m=%.3f|rejoin_nearest_zone=%s"
		+ "|rejoin_to_zone_center_m=%.3f|rejoin_zone_edge_gap_m=%.3f"
		+ "|required_offset_m=%.3f|chosen_offset_m=%.3f|transition_m=%.3f"
		+ "|curvature_limit_per_m=%.6f|max_curvature_per_m=%s|valid=%s"
	) % [
		label,
		"held" if after_hold else "pre-decision",
		str(builder_result.get("failure_reason", "")),
		progress,
		obstacle_distance,
		remaining,
		rejoin,
		rejoin_point.x,
		rejoin_point.y,
		next_zone_name,
		next_zone_route_gap,
		nearest_zone_name,
		nearest_zone_distance,
		nearest_zone_distance - OffsetPathBuilder.JUNCTION_ZONE_M,
		required_offset,
		offset,
		float(builder_result.get("transition_length_m", transition_length)),
		curvature_limit,
		max_curvature,
		str(builder_result.get("valid", false))
	]
	print(data)
	diagnostic.store_line(data)

func _vehicle_rectangle(demo: Node) -> Array[Vector2]:
	var center := Vector2(demo.ego_car.global_position.x, demo.ego_car.global_position.z)
	return _rectangle(
		center,
		demo.ego_car.rotation.y,
		OffsetPathBuilder.VEHICLE_LENGTH_M,
		OffsetPathBuilder.VEHICLE_WIDTH_M
	)

func _obstacle_rectangle(demo: Node) -> Array[Vector2]:
	var center := Vector2(
		demo.obstacle_visual.global_position.x,
		demo.obstacle_visual.global_position.z
	)
	return _rectangle(center, demo.obstacle_visual.rotation.y, 4.0, 1.8)

func _rectangle(center: Vector2, heading: float, length: float, width: float) -> Array[Vector2]:
	var forward: Vector2 = Vector2(sin(heading), cos(heading))
	var right: Vector2 = Vector2(forward.y, -forward.x)
	return [
		center + forward * length * 0.5 + right * width * 0.5,
		center + forward * length * 0.5 - right * width * 0.5,
		center - forward * length * 0.5 - right * width * 0.5,
		center - forward * length * 0.5 + right * width * 0.5
	]

func _oriented_clearance(a: Array[Vector2], b: Array[Vector2]) -> float:
	var axes: Array[Vector2] = [
		(a[1] - a[0]).normalized(),
		(a[0] - a[3]).normalized(),
		(b[1] - b[0]).normalized(),
		(b[0] - b[3]).normalized()
	]
	var max_gap: float = 0.0
	var min_overlap: float = INF
	for axis in axes:
		var ap: Vector2 = _project(a, axis)
		var bp: Vector2 = _project(b, axis)
		var gap: float = maxf(bp.x - ap.y, ap.x - bp.y)
		if gap > 0.0:
			max_gap = maxf(max_gap, gap)
		else:
			min_overlap = minf(min_overlap, minf(ap.y, bp.y) - maxf(ap.x, bp.x))
	return max_gap if max_gap > 0.0 else -min_overlap

func _project(points: Array[Vector2], axis: Vector2) -> Vector2:
	var low: float = INF
	var high: float = -INF
	for point in points:
		var projection: float = point.dot(axis)
		low = minf(low, projection)
		high = maxf(high, projection)
	return Vector2(low, high)

func _print_leg_table() -> void:
	print("LEG_TABLE_BEGIN|%s" % current_test)
	for row in leg_rows:
		var minimum: float = float(row.get("min_clearance_m", INF))
		print(
			"%s | crossed=%s | %s | min_clearance_m=%s | completed=%s | ticks=%d"
			% [
				str(row.get("label", "")),
				"yes" if row.get("crossed_box", false) else "no",
				str(row.get("decision", "none")),
				"%.3f" % minimum if is_finite(minimum) else "n/a",
				"yes" if row.get("completed", false) else "no",
				int(row.get("tick_count", 0))
			]
		)
	print("LEG_TABLE_END|%s" % current_test)
