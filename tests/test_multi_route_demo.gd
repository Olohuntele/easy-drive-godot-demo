extends SceneTree

const CampusMultiRouteNetwork = preload("res://scripts/campus_multi_route_network.gd")
const CampusRoutePlanner = preload("res://scripts/campus_route_planner.gd")
const RouteNavigator = preload("res://scripts/route_navigator.gd")
const RouteFollowingController = preload("res://scripts/route_following_controller.gd")
const VehicleDynamics = preload("res://scripts/vehicle_dynamics.gd")

var failures: int = 0
var assertions: int = 0

func _initialize() -> void:
    call_deferred("_run_tests")

func _run_tests() -> void:
    print("================================================================================")
    print("EASY DRIVE — PHASE 5A.3A: MULTI-ROUTE DEMO & SCENE TESTS")
    print("================================================================================")

    var network = CampusMultiRouteNetwork.new()
    _expect(network.is_valid, "multi-route network is valid for demo scene")

    var planner = CampusRoutePlanner.new(network)
    var r1 = planner.plan_route("north_gate", "library")
    _expect(r1.get("valid", false), "demo route 1 plans successfully")

    # Test scene loading / parsing
    var scene = load("res://scenes/multi_route_demo.tscn")
    _expect(scene != null, "multi_route_demo.tscn loads successfully without parser errors")

    if scene != null:
        var node = scene.instantiate()
        _expect(node != null, "multi_route_demo scene instantiates successfully")
        if node != null:
            root.add_child(node)
            node.set_physics_process(false)
            node._update_hud()
            var hud_text: String = node.hud_label.text
            _expect(not hud_text.contains("â€”"), "HUD text uses clean ASCII without garbled em-dashes")
            _expect(node.obstacle_controls != null && is_zero_approx(node.obstacle_controls.anchor_left) && is_equal_approx(node.obstacle_controls.anchor_top, 1.0), "Obstacle controls are anchored at bottom-left")

            node.service_coordinator.request_booking("north_gate", "library")
            node.service_coordinator.step(1.0/60.0, 1)
            node.service_coordinator.confirm_boarding()
            node.service_coordinator.step(1.0/60.0, 2)
            node.service_coordinator.place_obstacle(18.0)
            node.service_coordinator.step(1.0/60.0, 3)
            node._update_hud()
            var hud_with_obstacle: String = node.hud_label.text
            _expect(hud_with_obstacle.contains("Obstacle:"), "HUD shows obstacle distance line when obstacle is active")

            node.service_coordinator.clear_obstacle()
            node.service_coordinator.step(1.0/60.0, 4)
            node._update_hud()
            var hud_cleared: String = node.hud_label.text
            _expect(not hud_cleared.contains("Obstacle:"), "HUD hides obstacle distance line when obstacle is cleared")

            node.queue_free()

    print("Multi-route demo tests complete: %d assertions, %d failures." % [assertions, failures])
    if failures == 0:
        quit(0)
    else:
        quit(1)

func _expect(condition: bool, message: String) -> void:
    assertions += 1
    if condition:
        print("PASS: " + message)
    else:
        push_error("FAIL: " + message)
        failures += 1
