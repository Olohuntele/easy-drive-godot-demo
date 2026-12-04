extends SceneTree

const DEMO_SCENE = preload("res://scenes/multi_route_demo.tscn")

var assertions: int = 0
var failures: int = 0
var obstacle_test_failed: bool = false

func _initialize() -> void:
    call_deferred("_run_tests")

func _run_tests() -> void:
    await _test_fresh_start_booking()
    await _test_manual_route_refusal_and_reset()
    await _test_obstacle_after_service_booking()

    if failures == 0:
        print("Phase 7P startup booking tests passed: %d assertions." % assertions)
        quit(0)
    else:
        push_error("%d of %d Phase 7P startup booking assertions failed." % [failures, assertions])
        quit(1)

func _test_fresh_start_booking() -> void:
    var demo: Node = await _create_demo()
    await _wait_physics_frames(120)
    demo._on_passenger_booking_requested("north_gate", "library")
    await _wait_physics_frames(60)

    var accepted: bool = demo.service_coordinator.journey.state != "IDLE"
    _expect(accepted, "fresh-start booking is accepted")
    _expect(
        demo.booking_panel.feedback_label.text != "Press R to reset the shuttle to North Gate before booking.",
        "fresh-start booking does not show reset refusal"
    )
    demo.queue_free()
    await process_frame

func _test_manual_route_refusal_and_reset() -> void:
    var demo: Node = await _create_demo()
    await _wait_physics_frames(120)

    var route_event := InputEventKey.new()
    route_event.pressed = true
    route_event.echo = false
    route_event.keycode = KEY_4
    demo._input(route_event)
    await _wait_physics_frames(120)
    var position_before_request := Vector2(demo.dynamics.position_x_m, demo.dynamics.position_z_m)
    demo._on_passenger_booking_requested("north_gate", "library")
    var position_after_request := Vector2(demo.dynamics.position_x_m, demo.dynamics.position_z_m)
    _expect(
        demo.service_coordinator.journey.state == "IDLE"
            && demo.booking_panel.feedback_label.text == "Press R to reset the shuttle to North Gate before booking.",
        "booking is refused after manual route driving"
    )
    _expect(
        position_after_request.distance_to(position_before_request) <= 0.0001,
        "refused manual-route booking does not change displayed shuttle position"
    )

    var reset_event := InputEventKey.new()
    reset_event.pressed = true
    reset_event.echo = false
    reset_event.keycode = KEY_R
    demo._input(reset_event)
    var coordinator_position: Vector2 = demo.service_coordinator.get_service_snapshot().position_xz
    var displayed_position := Vector2(demo.dynamics.position_x_m, demo.dynamics.position_z_m)
    _expect(
        displayed_position.distance_to(coordinator_position) <= 0.01,
        "reset aligns displayed shuttle with North Gate coordinator pose"
    )
    _expect(is_zero_approx(demo.dynamics.speed_mps), "reset leaves displayed shuttle stopped")
    demo._on_passenger_booking_requested("north_gate", "library")
    await _wait_physics_frames(1)
    _expect(
        demo.service_coordinator.journey.state != "IDLE",
        "booking is accepted after reset"
    )
    demo.queue_free()
    await process_frame

func _test_obstacle_after_service_booking() -> void:
    var demo: Node = await _create_demo()
    await _wait_physics_frames(120)
    demo._on_passenger_booking_requested("sports_hall", "library")
    await _wait_physics_frames(60)
    print("OBSTACLE TEST pre-place state: ", demo.service_coordinator.journey.state)
    print("OBSTACLE TEST pre-place route_valid: ", demo.service_coordinator.navigator.route_valid)
    print("OBSTACLE TEST pre-place pose: ", demo.service_coordinator.get_service_snapshot().position_xz)
    print("OBSTACLE TEST pre-place progress: ", demo.service_coordinator.navigator.find_nearest_point(demo.service_coordinator.get_service_snapshot().position_xz))
    demo._place_obstacle_pressed()
    await _wait_physics_frames(30)

    var coordinator_obstacle_active: bool = demo.service_coordinator.active_obstacle != null \
        && demo.service_coordinator.active_obstacle.active
    var visual_obstacle_active: bool = demo.obstacle_visual != null && demo.obstacle_visual.visible
    obstacle_test_failed = not (coordinator_obstacle_active && visual_obstacle_active)
    _expect(coordinator_obstacle_active, "Place obstacle activates coordinator obstacle after service driving")
    _expect(visual_obstacle_active, "Place obstacle creates visible box after service driving")
    if obstacle_test_failed:
        print("PLACE OBSTACLE EARLY RETURNS: coordinator null or navigator.route_valid false; nearest-point result invalid; candidate obstacle distance <= navigation.progress_m")
    demo.queue_free()
    await process_frame

func _create_demo() -> Node:
    var demo: Node = DEMO_SCENE.instantiate()
    root.add_child(demo)
    demo.set_physics_process(true)
    await process_frame
    return demo

func _wait_physics_frames(frame_count: int) -> void:
    for _i in range(frame_count):
        await physics_frame

func _expect(condition: bool, message: String) -> void:
    assertions += 1
    if condition:
        print("PASS: " + message)
    else:
        failures += 1
        push_error("FAIL: " + message)
