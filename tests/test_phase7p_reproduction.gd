extends SceneTree

const MultiRouteDemo = preload("res://scripts/multi_route_demo.gd")

var assertions: int = 0
var failures: int = 0

func _initialize() -> void:
    call_deferred("_run_tests")

func _run_tests() -> void:
    await _test_booking_gate_pure_function()
    await _test_booking_refused_after_manual_route()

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

func _create_multi_route_demo() -> Node:
    var demo: Node = load("res://scenes/multi_route_demo.tscn").instantiate()
    root.add_child(demo)
    demo.set_physics_process(false)
    await process_frame
    return demo

func _expect(condition: bool, message: String) -> void:
    assertions += 1
    if condition:
        print("PASS: " + message)
    else:
        failures += 1
        push_error("FAIL: " + message)
