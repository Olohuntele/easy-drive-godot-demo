# Easy Drive Godot Demo

A simulation of an autonomous four-wheeled electric campus shuttle with a full passenger service: booking, pickup, boarding, destination, exit, return to North Gate, next booking. It is a software simulation only. It is separate from the C++ `vehicle-sim` repository and from the planned ESP32 miniature robot. The project is implemented in GDScript, with scene resources contained in this repository.

## What you can see

- Route planning between four campus stations over a programmed road network, and route following with steering and vehicle dynamics.
- Simulated obstacle-aware stopping: the shuttle stops at a safe gap, holds, and resumes when the obstacle is cleared.
- Lane change around an obstacle when the road allows it. When it does not, the shuttle shows `NO CLEAR PATH - WAITING` and waits.
- One passenger per trip, with a booking panel and a trip progress bar.

## Requirements

- Godot 4.7.2 (standard build), Compatibility renderer.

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

Together these are the required assertion gate. Newer phase tests (for example `tests/test_phase7p_reproduction.gd`) are run the same way.

## Controls

- Booking panel: Request Shuttle, Board Shuttle, Exit Shuttle.
- Obstacle buttons (bottom-left): Place obstacle puts a box on the road ahead; Clear obstacle removes it.
- Keys: `1`-`4` manual routes (idle only), `C` camera, `Space` pause, `R` reset to North Gate, `Esc` release UI focus.
- `Space` is ignored while a booking button has keyboard focus.

## Known limitations

- Simulation only. No real sensors: the shuttle knows its exact position, and obstacles are stored data, not sensed.
- Lane change around an obstacle needs enough space and a clear zone (not near a junction, station or route end). Otherwise the shuttle holds and waits.
- No re-routing around a blocked road; the shuttle waits instead.
- No station brake: the shuttle may creep up to 0.1 m/s at a station.
- Four stations and a single shuttle. One passenger per trip.
- Booking is a demo panel. A QR-code booking website and online payment are planned, not built.
- Press `R` when switching between manual routes and service mode.
