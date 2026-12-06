extends SceneTree

const MultiRouteDemo = preload("res://scripts/multi_route_demo.gd")

var assertions: int = 0
var failures: int = 0
var booking_requested_hits: int = 0
var boarding_requested_hits: int = 0

func _initialize() -> void:
    call_deferred("_run_tests")

func _run_tests() -> void:
    await _test_booking_gate_pure_function()
    await _test_booking_refused_after_manual_route()
    await _test_space_key_on_focused_booking_buttons()

    if failures == 0:
        print("Phase 7P reproduction tests passed: %d assertions." % assertions)
        quit(0)
    else:
        push_error("%d of %d Phase 7P assertions failed." % [failures, assertions])
        quit(1)

func _test_booking_gate_pure_function() -> void:
    var same_pose = MultiRouteDemo.evaluate_booking_request(Vector2.ZERO, Vector2.ZERO, false)
    _expect(same_pose.get("allowed", false), "booking gate allows equal shuttle and coordinator poses")

    var near_pose = MultiRouteDemo.evaluate_booking_request(Vector2(0.3, 0.0), Vector2.ZERO, false)
    _expect(near_pose.get("allowed", false), "booking gate allows pose difference within 0.5 m")

    var far_pose = MultiRouteDemo.evaluate_booking_request(Vector2(5.0, 0.0), Vector2.ZERO, false)
    _expect(not far_pose.get("allowed", true), "booking gate refuses pose difference above 0.5 m")

    var manual_route_active = MultiRouteDemo.evaluate_booking_request(Vector2.ZERO, Vector2.ZERO, true)
    _expect(not manual_route_active.get("allowed", true), "booking gate refuses while manual route is active")

func _test_booking_refused_after_manual_route() -> void:
    var demo: Node = await _create_multi_route_demo()
    var key1_event := InputEventKey.new()
    key1_event.pressed = true
    key1_event.echo = false
    key1_event.keycode = KEY_1
    demo._input(key1_event)

    demo._on_passenger_booking_requested("north_gate", "library")
    var snapshot: Dictionary = demo.service_coordinator.get_service_snapshot()
    _expect(snapshot.get("active_booking", {}).is_empty(), "booking request is refused while manual route is active")
    _expect(
        demo.booking_panel.feedback_label.text == "Press R to reset the shuttle to North Gate before booking.",
        "refused booking shows reset-to-North-Gate guidance"
    )
    demo.queue_free()
    await process_frame

func _test_space_key_on_focused_booking_buttons() -> void:
    var demo: Node = await _create_multi_route_demo()
    var panel = demo.booking_panel
    booking_requested_hits = 0
    boarding_requested_hits = 0
    panel.booking_requested.connect(_on_booking_requested)
    panel.boarding_requested.connect(_on_boarding_requested)

    panel.request_button.grab_focus()
    await process_frame
    var running_before_request: bool = demo.simulation_running
    await _press_space()
    var request_snapshot: Dictionary = demo.service_coordinator.get_service_snapshot()
    _expect(
        booking_requested_hits == 1 && not request_snapshot.get("active_booking", {}).is_empty(),
        "pressing Space on focused Request Shuttle triggers booking action"
    )
    _expect(
        demo.simulation_running == running_before_request,
        "Space on focused Request Shuttle does not toggle simulation pause"
    )

    var synthetic_boarding_snapshot := {
        "active_booking": {"origin_station_id": "north_gate", "destination_station_id": "library"},
        "service_state": "BOARDING",
        "arrival_certified": true,
        "boarding_confirmed": false,
        "exit_confirmed": false,
        "blocked": false
    }
    panel.update_service_snapshot(synthetic_boarding_snapshot)
    panel.board_button.grab_focus()
    await process_frame
    var running_before_board: bool = demo.simulation_running
    await _press_space()
    _expect(boarding_requested_hits == 1, "pressing Space on focused Board Shuttle triggers boarding action")
    _expect(
        demo.simulation_running == running_before_board,
        "Space on focused Board Shuttle does not toggle simulation pause"
    )

    demo.queue_free()
    await process_frame

func _create_multi_route_demo() -> Node:
    var demo: Node = load("res://scenes/multi_route_demo.tscn").instantiate()
    root.add_child(demo)
    demo.set_physics_process(false)
    await process_frame
    return demo

func _press_space() -> void:
    var down := InputEventKey.new()
    down.pressed = true
    down.echo = false
    down.keycode = KEY_SPACE
    Input.parse_input_event(down)
    await process_frame
    var up := InputEventKey.new()
    up.pressed = false
    up.echo = false
    up.keycode = KEY_SPACE
    Input.parse_input_event(up)
    await process_frame

func _on_booking_requested(_pickup: String, _destination: String) -> void:
    booking_requested_hits += 1

func _on_boarding_requested() -> void:
    boarding_requested_hits += 1

func _expect(condition: bool, message: String) -> void:
    assertions += 1
    if condition:
        print("PASS: " + message)
    else:
        failures += 1
        push_error("FAIL: " + message)
