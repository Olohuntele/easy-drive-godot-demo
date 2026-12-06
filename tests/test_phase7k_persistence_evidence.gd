extends SceneTree

const FIXED_STEP: float = 1.0 / 60.0
const MAX_TICKS: int = 12000
const CLEARANCE_TOLERANCE_M: float = 0.05
const PassengerJourney = preload("res://scripts/passenger_journey.gd")
const OffsetPathBuilder = preload("res://scripts/offset_path_builder.gd")

var failures: int = 0
var assertions: int = 0
var diagnostic: FileAccess
var strict_mode: bool = false
var current_test: String = ""
var test_start_assertions: int = 0
var leg_rows: Array[Dictionary] = []
var held_leg: Dictionary = {}

func _initialize() -> void:
	strict_mode = OS.get_cmdline_user_args().has("--strict")
	call_deferred("_run_tests")

func _run_tests() -> void:
	diagnostic = FileAccess.open(
		"C:/Users/USER/Documents/easy-drive-reports/phase7k-persistence-ticks.log",
		FileAccess.WRITE
	)
	if diagnostic == null:
		push_error("Could not open phase7k-persistence-ticks.log")
		quit(1)
		return

	await _test_four_booking_persistence_sequence()
	_end_test()
	if strict_mode && failures > 0:
		_finish()
		return
	await _test_opposite_segment_crossing()
	_end_test()
	if strict_mode && failures > 0:
		_finish()
		return
	await _test_clear_at_multiple_moments()
	_end_test()
	if strict_mode && failures > 0:
		_finish()
		return
	await _test_bypass_flags_reset_and_repeat()
	_end_test()
	_finish()

func _begin_test(name: String) -> void:
	current_test = name
	test_start_assertions = assertions

func _end_test() -> void:
	print("TEST_COUNT|%s|%d" % [current_test, assertions - test_start_assertions])

func _finish() -> void:
	_print_leg_rows()
	diagnostic.flush()
	diagnostic.close()
	if failures == 0:
		print("Phase 7K persistence evidence tests passed: %d assertions." % assertions)
		quit(0)
	else:
		push_error("%d of %d Phase 7K assertions failed." % [failures, assertions])
		quit(1)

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

func _step(demo: Node, tick: int, leg: Dictionary = {}) -> Dictionary:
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
	if leg.is_empty():
		return
	leg["tick_count"] = int(leg.get("tick_count", 0)) + 1
	var clearance: float = INF
	var box_visible: bool = demo.obstacle_visual != null && demo.obstacle_visual.visible
	if box_visible:
		clearance = _oriented_clearance(_vehicle_rectangle(demo), _obstacle_rectangle(demo))
		leg["min_clearance_m"] = minf(float(leg.get("min_clearance_m", INF)), clearance)
		leg["clearance_ok"] = bool(leg.get("clearance_ok", true)) \
			&& clearance >= OffsetPathBuilder.LATERAL_MARGIN_M - CLEARANCE_TOLERANCE_M
	if bool(snapshot.get("obstacle_hold", false)):
		leg["decision"] = "stop"
	if bool(snapshot.get("no_way_hold_active", false)):
		leg["decision"] = "hold"
	if bool(snapshot.get("lane_change_active", false)):
		leg["decision"] = "bypass"
	var obstacle = demo.service_coordinator.active_obstacle
	if obstacle != null:
		var projected_distance: float = obstacle.distance_along_route_m
		if is_finite(projected_distance):
			leg["crossed_box"] = true
	var box_position: Vector2 = Vector2(INF, INF)
	if demo.obstacle_visual != null:
		box_position = Vector2(
			demo.obstacle_visual.global_position.x,
			demo.obstacle_visual.global_position.z
		)
	diagnostic.store_line(
		(
			"test=%s leg=%s tick=%d state=%s crossed=%s decision=%s clearance=%.3f "
			+ "speed=%.3f lane=%s hold=%s wait=%.3f rejoin=%.3f box_visible=%s "
			+ "box=(%.3f,%.3f) ego=(%.3f,%.3f) blocked=%s"
		) % [
			current_test,
			str(leg.get("label", "journey")),
			tick,
			str(snapshot.get("service_state", "")),
			str(leg.get("crossed_box", false)),
			str(leg.get("decision", "none")),
			clearance,
			float(snapshot.get("speed_mps", 0.0)),
			str(snapshot.get("lane_change_active", false)),
			str(snapshot.get("no_way_hold_active", false)),
			float(snapshot.get("lane_change_wait_elapsed_s", 0.0)),
			float(snapshot.get("bypass_rejoin_distance_m", -1.0)),
			str(box_visible),
			box_position.x,
			box_position.y,
			snapshot.position_xz.x,
			snapshot.position_xz.y,
			str(snapshot.get("blocked_reason", ""))
		]
	)
	diagnostic.flush()

func _start_leg(label: String) -> Dictionary:
	var row: Dictionary = {
		"label": label,
		"crossed_box": false,
		"decision": "none",
		"min_clearance_m": INF,
		"clearance_ok": true,
		"tick_count": 0,
		"completed": false
	}
	leg_rows.append(row)
	return row

func _finish_leg_observation(leg: Dictionary) -> void:
	if leg.is_empty() || bool(leg.get("clearance_asserted", false)):
		return
	leg["clearance_asserted"] = true
	if int(leg.get("tick_count", 0)) > 0 && is_finite(float(leg.get("min_clearance_m", INF))):
		_expect(
			bool(leg.get("clearance_ok", true)),
			"%s maintains the required footprint clearance for its full tick span" % leg.label
		)

func _drive_to_state(
	demo: Node,
	target_state: String,
	tick_start: int,
	leg: Dictionary,
	max_hold_ticks: int = 240
) -> int:
	var held_ticks: int = 0
	for index in range(MAX_TICKS):
		var tick: int = tick_start + index
		var snapshot: Dictionary = _step(demo, tick, leg)
		if snapshot.service_state == target_state:
			leg["completed"] = true
			_finish_leg_observation(leg)
			return tick
		if snapshot.service_state == PassengerJourney.BOARDING:
			demo.service_coordinator.confirm_boarding()
		if snapshot.service_state == PassengerJourney.DROPOFF:
			demo.service_coordinator.confirm_passenger_exit()
		if snapshot.no_way_hold_active:
			held_ticks += 1
			if held_ticks >= max_hold_ticks:
				held_leg = leg
				_finish_leg_observation(leg)
				return -1
		if snapshot.blocked:
			_finish_leg_observation(leg)
			return -1
	_finish_leg_observation(leg)
	return -1

func _clearance_rectangle(
	center: Vector2,
	heading: float,
	length: float,
	width: float
) -> Array[Vector2]:
	var forward: Vector2 = Vector2(sin(heading), cos(heading))
	var right: Vector2 = Vector2(forward.y, -forward.x)
	return [
		center + forward * length * 0.5 + right * width * 0.5,
		center + forward * length * 0.5 - right * width * 0.5,
		center - forward * length * 0.5 - right * width * 0.5,
		center - forward * length * 0.5 + right * width * 0.5
	]

func _vehicle_rectangle(demo: Node) -> Array[Vector2]:
	var position: Vector2 = Vector2(
		demo.ego_car.global_position.x,
		demo.ego_car.global_position.z
	)
	return _clearance_rectangle(
		position,
		demo.ego_car.rotation.y,
		OffsetPathBuilder.VEHICLE_LENGTH_M,
		OffsetPathBuilder.VEHICLE_WIDTH_M
	)

func _obstacle_rectangle(demo: Node) -> Array[Vector2]:
	var position: Vector2 = Vector2(
		demo.obstacle_visual.global_position.x,
		demo.obstacle_visual.global_position.z
	)
	return _clearance_rectangle(position, demo.obstacle_visual.rotation.y, 4.0, 1.8)

func _oriented_clearance(a: Array[Vector2], b: Array[Vector2]) -> float:
	var axes: Array[Vector2] = [
		(a[1] - a[0]).normalized(),
		(a[0] - a[3]).normalized(),
		(b[1] - b[0]).normalized(),
		(b[0] - b[3]).normalized()
	]
	var maximum_gap: float = 0.0
	var minimum_overlap: float = INF
	for axis in axes:
		var ap: Vector2 = _project(a, axis)
		var bp: Vector2 = _project(b, axis)
		var gap: float = maxf(bp.x - ap.y, ap.x - bp.y)
		if gap > 0.0:
			maximum_gap = maxf(maximum_gap, gap)
		else:
			minimum_overlap = minf(minimum_overlap, minf(ap.y, bp.y) - maxf(ap.x, bp.x))
	return maximum_gap if maximum_gap > 0.0 else -minimum_overlap

func _project(points: Array[Vector2], axis: Vector2) -> Vector2:
	var minimum: float = INF
	var maximum: float = -INF
	for point in points:
		var value: float = point.dot(axis)
		minimum = minf(minimum, value)
		maximum = maxf(maximum, value)
	return Vector2(minimum, maximum)

func _test_four_booking_persistence_sequence() -> void:
	_begin_test("four-booking-persistence")
	leg_rows.clear()
	held_leg = {}
	var demo: Node = _new_demo()
	var coordinator = demo.service_coordinator
	var result: Dictionary = coordinator.request_booking("north_gate", "library")
	_expect(result.get("valid", false), "booking 1 North Gate to Library accepted")
	var tick: int = 1
	var initial: Dictionary = coordinator.get_service_snapshot()
	if initial.service_state != PassengerJourney.BOARDING:
		initial = _step(demo, tick)
		tick += 1
	_expect(initial.service_state == PassengerJourney.BOARDING, "booking 1 boards at North Gate")
	coordinator.confirm_boarding()
	var placement: Dictionary = coordinator.place_obstacle(18.0)
	demo._update_obstacle_visual(coordinator.get_service_snapshot())
	_expect(placement.get("valid", false), "fixed obstacle placed before booking 1 destination travel")
	_expect(demo.obstacle_visual.visible, "booking 1 obstacle is visible at journey start")

	var sequence_ok: bool = true
	var destination_leg: Dictionary = _start_leg("booking 1 destination")
	tick = _drive_to_state(demo, PassengerJourney.DROPOFF, tick, destination_leg)
	if tick < 0:
		sequence_ok = false
		_expect(false, "booking 1 destination completes by bypass or remains held until final clear; see tick log")
	else:
		coordinator.confirm_passenger_exit()
		var return_leg: Dictionary = _start_leg("booking 1 return")
		tick = _drive_to_state(demo, PassengerJourney.IDLE, tick + 1, return_leg)
		if tick < 0:
			sequence_ok = false
			_expect(false, "booking 1 return completes; see tick log")

	var bookings: Array[Array] = [
		["sports_hall", "innovation_centre"],
		["library", "north_gate"],
		["innovation_centre", "sports_hall"]
	]
	for booking_index in range(bookings.size()):
		if not sequence_ok:
			break
		var booking: Array = bookings[booking_index]
		result = coordinator.request_booking(str(booking[0]), str(booking[1]))
		_expect(
			result.get("valid", false),
			"booking %d %s to %s accepted with obstacle active" % [
				booking_index + 2,
				str(booking[0]),
				str(booking[1])
			]
		)
		if not result.get("valid", false):
			sequence_ok = false
			break
		var pickup_leg: Dictionary = _start_leg("booking %d pickup" % (booking_index + 2))
		tick = _drive_to_state(demo, PassengerJourney.BOARDING, tick + 1, pickup_leg)
		if tick < 0:
			sequence_ok = false
			_expect(
				false,
				"booking %d pickup completes without clearing the persistent obstacle; see tick log"
				% (booking_index + 2)
			)
			break
		coordinator.confirm_boarding()
		var leg: Dictionary = _start_leg("booking %d destination" % (booking_index + 2))
		tick = _drive_to_state(demo, PassengerJourney.DROPOFF, tick + 1, leg)
		if tick < 0:
			sequence_ok = false
			_expect(false, "booking %d destination completes; see tick log" % (booking_index + 2))
			break
		coordinator.confirm_passenger_exit()
		var returning: Dictionary = _start_leg("booking %d return" % (booking_index + 2))
		tick = _drive_to_state(demo, PassengerJourney.IDLE, tick + 1, returning)
		if tick < 0:
			sequence_ok = false
			_expect(false, "booking %d return completes; see tick log" % (booking_index + 2))
			break

	var remained_active: bool = coordinator.active_obstacle != null
	_expect(remained_active, "one obstacle remains installed until the sequence end")
	if not sequence_ok && held_leg.is_empty() == false:
		coordinator.clear_obstacle()
		demo._update_obstacle_visual(coordinator.get_service_snapshot())
		var resumed_state: String = PassengerJourney.IDLE
		if coordinator.journey.state == PassengerJourney.TO_PICKUP:
			resumed_state = PassengerJourney.BOARDING
		elif coordinator.journey.state == PassengerJourney.TO_DESTINATION:
			resumed_state = PassengerJourney.DROPOFF
		var resumed_tick: int = _drive_to_state(
			demo,
			resumed_state,
			maxi(tick, 1) + 1,
			held_leg
		)
		_expect(resumed_tick >= 0, "held leg completes only after obstacle is cleared at scenario end")
	elif sequence_ok:
		coordinator.clear_obstacle()
		demo._update_obstacle_visual(coordinator.get_service_snapshot())
		_expect(coordinator.active_obstacle == null, "obstacle is cleared only after all four bookings")
	else:
		coordinator.clear_obstacle()
		demo._update_obstacle_visual(coordinator.get_service_snapshot())
	_expect(sequence_ok, "the exact four-booking sequence completes without an intermediate Clear")
	demo.queue_free()
	await process_frame

func _route_has_opposite_segment(first_ids: PackedStringArray, second_ids: PackedStringArray, network: RefCounted) -> bool:
	for first_id in first_ids:
		var first_segment: Dictionary = network.get_segment(first_id)
		for second_id in second_ids:
			var second_segment: Dictionary = network.get_segment(second_id)
			if first_segment.get("start_node_id", "") == second_segment.get("end_node_id", "") \
				&& first_segment.get("end_node_id", "") == second_segment.get("start_node_id", ""):
				return true
	return false

func _nearest_route_distance(
	navigator: RefCounted,
	target: Vector2
) -> Dictionary:
	var best_distance: float = INF
	var best_progress: float = -1.0
	for sample_index in range(ceili(navigator.total_length_m * 4.0) + 1):
		var progress: float = float(sample_index) * 0.25
		if progress > navigator.total_length_m:
			break
		var distance: float = navigator.get_point_at_distance(progress).distance_to(target)
		if distance < best_distance:
			best_distance = distance
			best_progress = progress
	return {"distance_m": best_distance, "progress_m": best_progress}

func _test_opposite_segment_crossing() -> void:
	_begin_test("opposite-segment-crossing")
	var demo: Node = _new_demo()
	var coordinator = demo.service_coordinator
	var forward: Dictionary = coordinator.planner.plan_route("north_gate", "library")
	var reverse: Dictionary = coordinator.planner.plan_route("library", "north_gate")
	_expect(forward.get("valid", false), "forward real-scene route exists")
	_expect(reverse.get("valid", false), "reverse real-scene route exists")
	var opposite_segment: bool = _route_has_opposite_segment(
		forward.get("segment_ids", PackedStringArray()),
		reverse.get("segment_ids", PackedStringArray()),
		coordinator.network
	)
	_expect(opposite_segment, "route pair uses an opposite-direction road segment")

	var result: Dictionary = coordinator.request_booking("north_gate", "library")
	_expect(result.get("valid", false), "segment-crossing booking accepted")
	if result.get("valid", false):
		var tick: int = 1
		var boarding: Dictionary = _step(demo, tick)
		tick += 1
		if boarding.service_state == PassengerJourney.BOARDING:
			coordinator.confirm_boarding()
		var placement: Dictionary = coordinator.place_obstacle(18.0)
		demo._update_obstacle_visual(coordinator.get_service_snapshot())
		_expect(placement.get("valid", false), "obstacle placed on forward route's road segment")
		var obstacle_world_position: Vector2 = coordinator.active_obstacle.world_position_xz
		var leg: Dictionary = _start_leg("forward crossing")
		tick = _drive_to_state(demo, PassengerJourney.DROPOFF, tick, leg, 360)
		_expect(
			str(leg.get("decision", "none")) != "none",
			"shuttle stops, holds, or bypasses at the world-space obstacle"
		)
		if tick < 0:
			coordinator.clear_obstacle()
			demo._update_obstacle_visual(coordinator.get_service_snapshot())
			tick = _drive_to_state(demo, PassengerJourney.DROPOFF, 361, leg)
		if tick >= 0:
			coordinator.confirm_passenger_exit()
			var reverse_projection: Dictionary = _nearest_route_distance(
				coordinator.navigator,
				obstacle_world_position
			)
			_expect(
				float(reverse_projection.distance_m) <= 0.5,
				"reverse route passes through the saved world-space obstacle point"
			)
			var reverse_placement: Dictionary = coordinator.place_obstacle(
				float(reverse_projection.progress_m)
			)
			demo._update_obstacle_visual(coordinator.get_service_snapshot())
			_expect(
				reverse_placement.get("valid", false)
					&& coordinator.active_obstacle.world_position_xz.distance_to(
						obstacle_world_position
					) <= 0.5,
				"same physical box point is installed on the reverse route"
			)
			var reverse_leg: Dictionary = _start_leg("opposite-direction return crossing")
			tick = _drive_to_state(demo, PassengerJourney.IDLE, tick + 1, reverse_leg, 360)
			_expect(
				bool(reverse_leg.get("crossed_box", false)),
				"reverse-direction return leg reprojects the same world spot"
			)
			_expect(
				str(reverse_leg.get("decision", "none")) != "none",
				"reverse-direction shuttle sees and reacts to the obstacle"
			)
	demo.queue_free()
	await process_frame

func _prepare_destination_demo() -> Dictionary:
	var demo: Node = _new_demo()
	var coordinator = demo.service_coordinator
	var result: Dictionary = coordinator.request_booking("north_gate", "library")
	_expect(result.get("valid", false), "clear-timing booking accepted")
	var boarding: Dictionary = _step(demo, 1)
	if boarding.service_state == PassengerJourney.BOARDING:
		coordinator.confirm_boarding()
	else:
		_expect(false, "clear-timing shuttle reaches boarding")
	return {"demo": demo, "tick": 2}

func _clear_scenario(mode: String) -> void:
	var setup: Dictionary = await _prepare_destination_demo()
	var demo: Node = setup.demo
	var coordinator = demo.service_coordinator
	var tick: int = setup.tick
	var placement_distance: float = 18.0
	if mode == "while-holding":
		placement_distance = coordinator.navigator.total_length_m - 8.0
	var placement: Dictionary = coordinator.place_obstacle(
		placement_distance,
		4.0,
		"",
		"",
		5.0 if mode == "while-holding" else 1.8
	)
	demo._update_obstacle_visual(coordinator.get_service_snapshot())
	_expect(placement.get("valid", false), mode + " scenario places obstacle")
	var fixed_position: Vector3 = demo.obstacle_visual.global_position
	var leg: Dictionary = _start_leg(mode)
	var trigger_seen: bool = false
	var cleared: bool = false
	var saw_bypass: bool = false
	var saw_rejoin: bool = false
	var previous_lane_change: bool = false
	var fixed_position_ok: bool = true
	var observed_ticks: int = 0
	var target_state: String = PassengerJourney.IDLE
	for index in range(MAX_TICKS):
		var snapshot: Dictionary = _step(demo, tick + index, leg)
		observed_ticks += 1
		var lane_change: bool = bool(snapshot.get("lane_change_active", false))
		saw_bypass = saw_bypass || lane_change
		if previous_lane_change && not lane_change:
			saw_rejoin = true
		previous_lane_change = lane_change
		var should_clear: bool = false
		match mode:
			"before-stop":
				should_clear = index == 0
			"while-holding":
				should_clear = bool(snapshot.get("no_way_hold_active", false))
			"during-wait":
				should_clear = not lane_change \
					&& float(snapshot.get("lane_change_wait_elapsed_s", 0.0)) > 0.0
			"mid-bypass":
				should_clear = lane_change
			"after-rejoin":
				should_clear = saw_rejoin
			"during-later-leg":
				if snapshot.service_state == PassengerJourney.DROPOFF:
					target_state = PassengerJourney.IDLE
					should_clear = true
		if should_clear && not cleared:
			trigger_seen = true
			coordinator.clear_obstacle()
			demo._update_obstacle_visual(coordinator.get_service_snapshot())
			cleared = true
		fixed_position_ok = fixed_position_ok \
			&& demo.obstacle_visual.global_position.distance_to(fixed_position) <= 0.001
		if cleared && snapshot.service_state == target_state:
			leg["completed"] = true
			break
		if cleared && snapshot.service_state == PassengerJourney.BOARDING:
			coordinator.confirm_boarding()
		if cleared && snapshot.service_state == PassengerJourney.DROPOFF:
			coordinator.confirm_passenger_exit()
		if snapshot.blocked:
			break
	_finish_leg_observation(leg)
	_expect(trigger_seen, mode + " reached the requested clear moment")
	_expect(cleared, mode + " clears the obstacle")
	_expect(leg.get("completed", false), mode + " journey completes after clearing")
	_expect(
		fixed_position_ok,
		"%s keeps the obstacle world position fixed for %d ticks" % [mode, observed_ticks]
	)
	if mode == "mid-bypass":
		_expect(saw_bypass, "mid-bypass clear occurred while bypass was active")
	if mode == "after-rejoin":
		_expect(saw_rejoin, "after-rejoin clear occurred after bypass rejoin")
	demo.queue_free()
	await process_frame

func _test_clear_at_multiple_moments() -> void:
	_begin_test("clear-at-multiple-moments")
	for mode in [
		"before-stop",
		"while-holding",
		"during-wait",
		"mid-bypass",
		"after-rejoin",
		"during-later-leg"
	]:
		await _clear_scenario(mode)

func _test_bypass_flags_reset_and_repeat() -> void:
	_begin_test("bypass-flag-reset")
	var demo: Node = _new_demo()
	var coordinator = demo.service_coordinator
	var result: Dictionary = coordinator.request_booking("north_gate", "library")
	_expect(result.get("valid", false), "flag-reset booking accepted")
	var boarding: Dictionary = _step(demo, 1)
	if boarding.service_state == PassengerJourney.BOARDING:
		coordinator.confirm_boarding()
	var placement: Dictionary = coordinator.place_obstacle(18.0)
	demo._update_obstacle_visual(coordinator.get_service_snapshot())
	_expect(placement.get("valid", false), "flag-reset obstacle placed")
	var tick: int = 2
	var first_bypass_started: bool = false
	var first_rejoin: bool = false
	var first_leg: Dictionary = _start_leg("first bypass")
	for index in range(MAX_TICKS):
		var snapshot: Dictionary = _step(demo, tick + index, first_leg)
		first_bypass_started = first_bypass_started || snapshot.lane_change_active
		if first_bypass_started && not snapshot.lane_change_active:
			first_rejoin = true
			tick += index
			break
		if snapshot.blocked:
			break
	_expect(first_bypass_started, "first bypass begins")
	_expect(first_rejoin, "first bypass rejoins the original route")
	_finish_leg_observation(first_leg)
	if first_rejoin:
		_expect(not coordinator.lane_change_active, "lane_change_active resets after rejoin")
		_expect(not coordinator.no_way_hold_active, "no_way_hold_active resets after rejoin")
		var rejoin_distance: Variant = coordinator.get("bypass_rejoin_distance_m")
		_expect(
			rejoin_distance == null || float(rejoin_distance) < 0.0,
			"bypass rejoin distance resets after rejoin"
		)
		_expect(
			coordinator.lane_change_wait_elapsed_s <= 0.0001,
			"bypass wait timer resets after rejoin"
		)
	var destination: Dictionary = _start_leg("first bypass destination")
	tick = _drive_to_state(demo, PassengerJourney.DROPOFF, maxi(tick, 2) + 1, destination)
	if tick >= 0:
		coordinator.confirm_passenger_exit()
		var returning: Dictionary = _start_leg("first booking return after bypass")
		tick = _drive_to_state(
			demo,
			PassengerJourney.IDLE,
			tick + 1,
			returning
		)
		if tick >= 0:
			var later_booking: Dictionary = coordinator.request_booking(
				"north_gate",
				"library"
			)
			_expect(later_booking.get("valid", false), "later same-road booking is accepted")
			if later_booking.get("valid", false):
				var later_boarding: Dictionary = coordinator.confirm_boarding()
				_expect(
					later_boarding.get("valid", false),
					"later booking installs its destination route"
				)
				_expect(
					not coordinator.lane_change_active
						&& is_zero_approx(coordinator.lane_change_wait_elapsed_s)
						&& not coordinator.no_way_hold_active
						&& is_equal_approx(coordinator.bypass_rejoin_distance_m, -1.0),
					"later destination route resets all bypass and hold flags"
				)
				var second_bypass_leg: Dictionary = _start_leg(
					"second bypass on later booking destination"
				)
				tick = _drive_to_state(
					demo,
					PassengerJourney.DROPOFF,
					tick + 1,
					second_bypass_leg
				)
				_expect(
					str(second_bypass_leg.get("decision", "none")) == "bypass",
					"second bypass works on a later same-road destination leg"
				)
	else:
		_expect(false, "first bypass destination completes")
	demo.queue_free()
	await process_frame

func _print_leg_rows() -> void:
	print("LEG_TABLE_BEGIN")
	for row in leg_rows:
		var clearance: float = float(row.get("min_clearance_m", INF))
		var clearance_text: String = "%.3f" % clearance if is_finite(clearance) else "n/a"
		print(
			"%s | %s | %s | %s | %s | ticks=%d"
			% [
				str(row.get("label", "")),
				"yes" if row.get("crossed_box", false) else "no",
				str(row.get("decision", "none")),
				clearance_text,
				"yes" if row.get("completed", false) else "no",
				int(row.get("tick_count", 0))
			]
		)
	print("LEG_TABLE_END")
