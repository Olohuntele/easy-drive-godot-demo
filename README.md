# Easy Drive Godot Demo

## Runtime

- Engine: **Godot 4.7.2**
- Renderer: **Compatibility**
- Scene to launch: `scenes/multi_route_demo.tscn`

## Run the scene

```powershell
& "C:\Users\USER\Downloads\Godot_v4.7.2-stable_win64.exe\Godot_v4.7.2-stable_win64_console.exe" --path "C:\Users\USER\Documents\GitHub\easy-drive-godot-demo" --scene "res://scenes/multi_route_demo.tscn"
```

## Test commands

Run one focused test:

```powershell
& "C:\Users\USER\Downloads\Godot_v4.7.2-stable_win64.exe\Godot_v4.7.2-stable_win64_console.exe" --headless --path "C:\Users\USER\Documents\GitHub\easy-drive-godot-demo" --script tests/test_phase7p_reproduction.gd
```

Run the required full assertion gate (Mode 4 + Mode 5 + multi-route rendering + multi-route demo):

```powershell
& "C:\Users\USER\Downloads\Godot_v4.7.2-stable_win64.exe\Godot_v4.7.2-stable_win64_console.exe" --headless --path "C:\Users\USER\Documents\GitHub\easy-drive-godot-demo" --script tests/test_mode4_integration.gd
& "C:\Users\USER\Downloads\Godot_v4.7.2-stable_win64.exe\Godot_v4.7.2-stable_win64_console.exe" --headless --path "C:\Users\USER\Documents\GitHub\easy-drive-godot-demo" --script tests/test_mode5_integration.gd
& "C:\Users\USER\Downloads\Godot_v4.7.2-stable_win64.exe\Godot_v4.7.2-stable_win64_console.exe" --headless --path "C:\Users\USER\Documents\GitHub\easy-drive-godot-demo" --script tests/test_multi_route_rendering.gd
& "C:\Users\USER\Downloads\Godot_v4.7.2-stable_win64.exe\Godot_v4.7.2-stable_win64_console.exe" --headless --path "C:\Users\USER\Documents\GitHub\easy-drive-godot-demo" --script tests/test_multi_route_demo.gd
```

## Controls (multi_route_demo)

- `1` / `2` / `3` / `4`: select manual route variant
- `Space`: pause/resume simulation (ignored while a UI control has focus)
- `Esc`: release UI focus
- `C`: toggle camera mode
- `R`: reset shuttle/coordinator state to North Gate baseline
- Booking panel:
  - **Request Shuttle** button
  - **Board Shuttle** button (when available)
  - **Exit Shuttle** button (when available)

## Known limitations

- Simulation only.
- Obstacles are stored data and are not sensed.
- No station brake (the shuttle may creep up to 0.1 m/s).
- No re-routing around a blocked road (the shuttle waits instead).
- Press `R` when switching between manual routes and service mode.
