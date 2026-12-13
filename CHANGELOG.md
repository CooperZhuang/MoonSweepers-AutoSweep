# Changelog

## 0.24.1

- F8 while mounted resumes the saved spiral checkpoint; **Shift + F8** forces a fresh anchor.
- F7 while mounted scans a 115 m radius for the densest open dust region instead of the nearest one.
- Vehicle planning and turning tuning: wider lane spacing, early braking for wide turns, nav-based approach for unload trips.

## 0.23.1

- F8 anchors the plan at the player/vehicle position.
- F7 re-anchors to a more open area.
- F9 unload round trip: vehicle drives to the garage, unloads and returns; on foot walks to the nearest dust station, dumps dust and capsules, then walks back.
- Belt-region avoidance in both walking and vehicle planners (the F8 anchor hex is always kept).

## 0.19.0

- First version packaged for distribution: hex planner, lane sweeping, delivery controller, vehicle support.
