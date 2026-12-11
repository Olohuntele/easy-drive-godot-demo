# Easy Drive Godot Demo

Easy Drive simulates an autonomous four-wheeled electric campus shuttle with a full passenger service: booking, pickup, boarding, destination, exit, return to North Gate, and next booking.
This is a simulation only.
It is separate from the C++ vehicle-sim repository and the planned ESP32 miniature robot.
The control ideas are shown here first, in simulation.

## The Easy Drive repositories

Easy Drive is a proposed autonomous electric campus shuttle. It is split into three repositories on purpose, so each stays small and clear. They share one design, not one codebase.

- vehicle-sim: main structure for the real vehicle (control core, booking backend, firmware). https://github.com/Olohuntele/vehicle-sim
- easy-drive-godot-demo (this repository): visual simulation of the full passenger service.
- easy-drive-mini-prototype: planned miniature ESP32 robot on a model campus. Not built yet.

## Status

| Implemented and tested | Planned (not built) |
| --- | --- |
| Route planning over a campus road network | Re-routing around a blocked road |
| Route following with steering and vehicle dynamics | QR-code booking website with online payment |
| Full passenger journey | Real sensors |
| Simulated obstacle-aware stopping with a hold and resume | ESP32 miniature robot |
| Lane change around an obstacle when the road allows | Fleet and charging |
| Hold with "NO CLEAR PATH - WAITING" when no safe path exists | |
| Obstacle persists across pickup, destination, and return legs | |
| Real trip progress bar | |
| Booking refused after manual driving until reset (press R) | |
| Automated test suites | |

## Screenshots

## Demo video

Demo video: coming soon

## How it works

### Manual visual check

1. Run `scenes/multi_route_demo.tscn` in the Godot GUI.
2. Choose different pickup and destination stops in the booking panel and request a shuttle. Confirm the panel shows the selected trip and progress.
3. Check that the journey moves through pickup, boarding, destination, exit, and return-to-service. Board Shuttle appears at certified pickup arrival; Exit Shuttle appears at certified destination arrival.
4. After selecting a manual route with `1`-`4`, try requesting a booking. The request should be refused with reset guidance. Press `R` to reset to North Gate before booking.
5. Use Place obstacle and Clear obstacle. The shuttle should brake and hold for stored obstacle data; if a safe lane bypass is available it can proceed around the obstacle. Otherwise it reports `NO CLEAR PATH - WAITING`. Clearing the obstacle lets the route continue.
6. Try both Sports Hall to Innovation Centre and Library to North Gate; check camera tracking, map/station alignment, and route handoff continuity.

### Passenger service foundation

The standalone `ShuttleDispatcher` and `PassengerJourney` scripts validate one booking at a time. The journey states are `IDLE`, `ASSIGNED`, `TO_PICKUP`, `BOARDING`, `TO_DESTINATION`, `DROPOFF`, `RETURNING_TO_SERVICE`, and `BLOCKED`. `CampusServiceCoordinator` connects the booking and journey logic to route planning and execution.

The dispatcher requires valid pickup, destination, and return routes. The journey requests route installation from its caller, which installs the centerline and confirms the result without resetting the vehicle pose. Station arrival requires certified route-following telemetry (or a validated stationary pickup/return), localization, proximity to the expected stop, speed at or below the arrival tolerance, and no manual intervention.

For route handoffs after the shuttle has moved, use `CampusRoutePlanner.plan_route_from_pose()` with the actual station position and heading, then pass that route to `PassengerJourney.request_next_route_installation()`. The dispatcher reserves station-to-station route availability but cannot predict later arrival headings; each leg is selected from the then-current vehicle pose.

### Passenger journey coordinator

`CampusServiceCoordinator` connects the dispatcher and journey state machine to pose-aware route planning, `RouteNavigator`, `RouteFollowingController`, and `VehicleDynamics`. It is testable headlessly and powers the service demo in `scenes/multi_route_demo.tscn` and passenger service mode in `scenes/main.tscn`.

Initialize a coordinator with `initialize_service(station_id, position_xz, heading_rad)`, then use `request_booking(pickup_station_id, destination_station_id)`, `step(delta)`, `confirm_boarding()`, `confirm_passenger_exit()`, and `get_service_snapshot()`. An optional unique non-negative physics tick ID on `step()` rejects duplicate calls within that tick; otherwise the coordinator uses Godot's current physics frame. Arrival and return-to-service are certified from controller telemetry and the dynamics snapshot. Route handoffs preserve vehicle pose. A failed route, manual intervention, or lost localization can leave an active booking blocked.

In the multi-route demo, booking is refused while a manual route is active or when the displayed shuttle and coordinator poses differ by more than 0.5 m. Press `R` to reset the shuttle to North Gate before booking.

Obstacle placement is stored simulation data. The route controller holds for an obstacle within its stopping range and gap. After a hold, the coordinator attempts a lane bypass when the road and rejoin area permit it; otherwise it waits with `NO CLEAR PATH - WAITING` until the obstacle is cleared.

## Run the demo

Open the project in Godot and run `scenes/multi_route_demo.tscn`, or from PowerShell (set `$GODOT` to your Godot console executable):

    $GODOT = "<path to Godot_v4.7.2-stable_win64_console.exe>"
    & $GODOT --path . --scene res://scenes/multi_route_demo.tscn

## Run the tests

From the repository root:

    & $GODOT --headless --path . --script tests/test_mode4_integration.gd
    & $GODOT --headless --path . --script tests/test_mode5_integration.gd
    & $GODOT --headless --path . --script tests/test_multi_route_rendering.gd
    & $GODOT --headless --path . --script tests/test_multi_route_demo.gd

Together these are the required automated test gate. Newer phase tests (for example `tests/test_phase7p_reproduction.gd`) are run the same way.

## Controls

- Booking panel: Request Shuttle, Board Shuttle, Exit Shuttle.
- Obstacle buttons (bottom-left): Place obstacle puts a box on the road ahead; Clear obstacle removes it.
- Keys: `1`-`4` manual routes (idle only), `C` camera, `Space` pause, `R` reset to North Gate, `Esc` release UI focus.
- `Space` is ignored while a booking button has keyboard focus.

## Known limitations

- Simulation only. No real sensors: the shuttle uses its simulated position, and obstacles are stored data.
- Lane change around an obstacle needs enough space and a clear zone (not near a junction, station or route end). Otherwise the shuttle holds and waits.
- No re-routing around a blocked road; the shuttle waits instead.
- No station brake: the shuttle may creep up to 0.1 m/s at a station.
- Four stations and a single shuttle. One passenger per trip is a simulation simplification; real shuttle capacity is undecided.
- Booking is a demo panel. The booking web page and backend in vehicle-sim are not connected to this demo. QR-code booking and online payment are planned, not built.
- Press `R` when switching between manual routes and service mode.

## Roadmap

- Add re-routing around a blocked road.
- Build a QR-code booking website with online payment.
- Add real sensors.
- Build an ESP32 miniature robot.
- Add fleet management and charging.
