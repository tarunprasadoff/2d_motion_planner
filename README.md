# 2D Motion Planner for Drone Navigation

A C++17 motion planner that computes collision-free waypoint paths for a drone navigating from a start pose to a goal pose while avoiding No-Fly Zones (NFZs). The planner operates in a 2D horizontal plane, converting WGS-84 geographic coordinates to a local metric frame for computation, and producing a sequence of `(latitude, longitude, altitude, heading)` waypoints.

---

## Table of Contents

- [Prerequisites](#prerequisites)
- [Building](#building)
- [Running](#running)
- [Architecture Overview](#architecture-overview)
- [Pipeline Walkthrough](#pipeline-walkthrough)
  - [1. JSON Parsing](#1-json-parsing)
  - [2. Coordinate Projection](#2-coordinate-projection)
  - [3. Polygon Inflation with Safety Buffer](#3-polygon-inflation-with-safety-buffer)
  - [4. Polygon Simplification (Douglas-Peucker)](#4-polygon-simplification-douglas-peucker)
  - [5. Spatial Obstacle Filtering](#5-spatial-obstacle-filtering)
  - [6. Direct Path Check](#6-direct-path-check)
  - [7. Visibility Graph Construction](#7-visibility-graph-construction)
  - [8. A* Search](#8-a-search)
  - [9. Waypoint Generation](#9-waypoint-generation)
  - [10. SVG Visualization](#10-svg-visualization)
- [Optimizations](#optimizations)
- [Runtime Performance](#runtime-performance)
- [Visualization](#visualization)
- [Project Structure](#project-structure)

---

## Prerequisites

| Requirement | Minimum Version |
|---|---|
| **C++ compiler** | C++17 support (GCC 7+, Clang 5+, MSVC 2017+) |
| **CMake** | 3.14+ |
| **Git** | any recent version (for FetchContent) |
| **Internet access** | required on first build to fetch `nlohmann/json` |

No other external libraries are needed. The [nlohmann/json](https://github.com/nlohmann/json) header-only library is automatically downloaded via CMake `FetchContent`.

---

## Building

```bash
# Clone or navigate to the project directory
cd 2d_motion_planner

# Create a build directory and configure
mkdir -p build && cd build
cmake ..

# Build
cmake --build . -j$(nproc)
```

The executable `motion_planner` will be created inside the `build/` directory.

---

## Running

### Basic usage (outputs waypoints to stdout)

```bash
./build/motion_planner <input.json>
```

### Save output to a file

```bash
./build/motion_planner <input.json> <output.json>
```

### With SVG visualization (generates corridor + full-view SVGs)

```bash
./build/motion_planner <input.json> --visualize
```

### Running the provided test cases

```bash
# Ocotillo Long — 113 obstacles, ~1288m path
./build/motion_planner test_cases/Ocotillo_Long.json --visualize

# Ocotillo Short — 113 obstacles, direct ~35m path
./build/motion_planner test_cases/Ocotillo_Short.json --visualize

# Office 1 — 6 obstacles, ~49m path through tight corridors
./build/motion_planner test_cases/Office_1.json --visualize
```

Each `--visualize` run produces two SVG files alongside the input JSON:
- `<name>_corridor.svg` — zoomed into the search corridor where the path was found
- `<name>_full.svg` — overview showing all obstacles and a highlight box around the path area

---

## Architecture Overview

The planner is implemented as a **visibility graph** planner with **A\* search**. The overall pipeline is:

```
JSON Input
    │
    ▼
┌──────────────┐     ┌──────────────────┐     ┌────────────────────┐
│  JSON Parser │────▶│  Geo Projection  │────▶│  Polygon Inflation │
│              │     │  (WGS-84 → XY)   │     │  + Simplification  │
└──────────────┘     └──────────────────┘     └────────────────────┘
                                                        │
                                                        ▼
                                              ┌────────────────────┐
                                              │  Spatial Filtering │
                                              │  (AABB corridor)   │
                                              └────────────────────┘
                                                        │
                                              ┌─────────┴─────────┐
                                              ▼                   ▼
                                    ┌──────────────┐    ┌──────────────────┐
                                    │ Direct Path? │    │ Visibility Graph │
                                    │  (if clear)  │    │   + A* Search    │
                                    └──────────────┘    └──────────────────┘
                                              │                   │
                                              └─────────┬─────────┘
                                                        ▼
                                              ┌────────────────────┐
                                              │ Waypoint Generation│
                                              │ (heading, altitude)│
                                              └────────────────────┘
                                                        │
                                                        ▼
                                                  JSON Output
                                               + SVG (optional)
```

---

## Pipeline Walkthrough

### 1. JSON Parsing

**Files:** `include/json_parser.h`, `src/json_parser.cpp`

Parses the input JSON containing:
- **`start_pose`** and **`goal_pose`**: latitude, longitude, altitude, heading (nullable)
- **`obstacles`**: array of NFZs, each with a `buffer_m` value and a `coordinates` array in GeoJSON format (`[longitude, latitude]` order)

GeoJSON closed rings (where the first and last vertex are identical) are automatically de-duplicated.

### 2. Coordinate Projection

**Files:** `include/geo_utils.h`, `src/geo_utils.cpp`

Converts WGS-84 geographic coordinates to a local metric Cartesian frame using an **equirectangular projection** centred on the start pose:

```
x = (lon - lon_ref) × cos(lat_ref) × R_earth
y = (lat - lat_ref) × R_earth
```

where `R_earth = 6,371,000 m`. This projection is simple and accurate for the distances involved (sub-centimetre error over kilometres), and fast to compute in both directions.

### 3. Polygon Inflation with Safety Buffer

**Files:** `include/polygon_inflator.h`, `src/polygon_inflator.cpp`

Each NFZ polygon is expanded outward by its `buffer_m` (typically 5m) to create a safety zone. The inflation uses a **bisector offset** method:

1. Compute the outward unit normal for each edge of the CCW polygon
2. At each vertex, compute the bisector of the two adjacent edge normals
3. Offset the vertex along the bisector by `distance / cos(half_angle)`
4. Clamp `cos(half_angle) ≥ 0.15` to prevent extreme spikes at sharp concave corners

**Over-inflation for safety:** The actual inflation distance is `buffer_m + 0.5m` (the DP simplification tolerance). This guarantees that after simplification — which can cut inward by up to 0.5m — the effective clearance is always ≥ the requested `buffer_m`.

### 4. Polygon Simplification (Douglas-Peucker)

**File:** `src/polygon_inflator.cpp`

Inflated polygons with more than 24 vertices are simplified using the **Ramer-Douglas-Peucker** algorithm with a 0.5m tolerance. This reduces the vertex count while preserving the polygon's essential shape.

The algorithm works on closed polygons by:
1. Finding the two farthest vertices to anchor the split
2. Splitting the ring into two chains
3. Recursively simplifying each chain
4. Recombining the kept vertices

**Impact example:** For Ocotillo test cases, each 77-vertex obstacle is reduced to ~32 vertices (~58% reduction), and the 2514-vertex obstacle in Office_1 drops to ~30 vertices (~99% reduction). This directly reduces visibility graph size and yields a **6.5× speedup** on Ocotillo_Long.

### 5. Spatial Obstacle Filtering

**File:** `src/planner.cpp`

Not all obstacles are near the planned path. The planner uses an **expanding AABB corridor** to filter obstacles:

1. Compute an initial search bounding box around start and goal with margin = `max(25% of start-goal distance, 50m)`
2. Select only obstacles whose AABB overlaps this corridor
3. Attempt planning with this reduced set
4. Validate the resulting path against **all** obstacles
5. If the path is invalid or none is found, expand the margin by 1.5× and retry (up to 7 attempts)
6. Fall back to the full obstacle set if all attempts fail

**Impact:** For Ocotillo_Long (113 obstacles, 1288m path), only 8 obstacles fall in the corridor, reducing the visibility graph from thousands of nodes to 258 — a **~106× speedup**.

### 6. Direct Path Check

**File:** `src/planner.cpp`

Before building a visibility graph, the planner checks if the straight-line segment from start to goal is collision-free against all active obstacles. If so, the path is trivially the direct segment, bypassing the expensive graph construction entirely.

**Impact:** Ocotillo_Short uses this path — the start and goal are close together with no intervening obstacles, so planning completes with zero graph overhead.

### 7. Visibility Graph Construction

**Files:** `include/visibility_graph.h`, `src/visibility_graph.cpp`

When a direct path isn't available, a visibility graph is built:

- **Nodes:** start, goal, and all vertices of inflated (post-simplification) obstacle polygons within the active set
- **Edges:** exist between two nodes if the line segment between them:
  - Does not properly intersect any obstacle edge
  - Has its midpoint outside all obstacle interiors (catches segments entirely inside an obstacle)
- **Optimisations:**
  - Only O(N²/2) pairs are checked (symmetric)
  - AABB pre-filtering skips obstacle intersection checks when segment and obstacle bounding boxes don't overlap
  - Adjacent polygon vertices are always connected (boundary edges)
  - Non-adjacent vertices of the same polygon are checked for interior crossing

### 8. A* Search

**File:** `src/planner.cpp`

A standard **A\* search** is run on the visibility graph:

- **Heuristic:** Euclidean distance to the goal (admissible and consistent)
- **Data structures:** binary min-heap priority queue, visited-set for duplicate elimination
- **Guarantees:** finds the shortest collision-free path in the visibility graph

### 9. Waypoint Generation

**File:** `src/planner.cpp`

The A* path (in metric coordinates) is converted back to geographic waypoints with specific handling for heading and altitude:

**Start maneuver sequence (in-place at start position):**
1. **Initial heading:** if the start pose has a heading, emit a waypoint at start coordinates with the original heading
2. **Altitude adjustment:** if start and goal altitudes differ, emit a waypoint that climbs/descends to the goal altitude in one step (no linear interpolation)
3. **Turn to first segment:** emit a waypoint that turns in-place to face the first travel direction

**Travel waypoints:** each subsequent point on the A* path becomes a waypoint with heading pointing toward the next waypoint.

**Goal waypoint:** uses the goal's specified heading if provided, otherwise maintains the approach heading.

### 10. SVG Visualization

**Files:** `include/visualizer.h`, `src/visualizer.cpp`

A pure C++ SVG renderer generates visualizations **after** planning (no impact on computation time). Two views are produced:

- **Corridor view (`_corridor.svg`):** zoomed to the search corridor AABB — shows the path with full detail
- **Full view (`_full.svg`):** shows all obstacles with a highlighted rectangle around the path area

**Polygon layers** (drawn back-to-front):
| Layer | Color | Description |
|---|---|---|
| Inflated pre-simplification | Orange | Full-resolution inflated boundary |
| Inflated post-simplification | Red | Simplified boundary used for planning |
| Original NFZ | Blue | Raw obstacle shape from input |
| Planned path | Purple | A* path polyline |
| Start marker | Green | Filled circle |
| Goal marker | Black | Filled circle |

Scaling is adaptive: polygon outlines scale with scene extent, while path lines and markers scale with path extent (corridor view) or scene extent (full view) to ensure visibility at any zoom level.

---

## Optimizations

| Optimization | Description | Impact |
|---|---|---|
| **Polygon simplification** | Douglas-Peucker reduces vertex count (77 → ~32 per obstacle) | 6.5× speedup on Ocotillo_Long |
| **Spatial obstacle filtering** | AABB corridor selects only nearby obstacles | 106× speedup on Ocotillo_Long (113 → 8 obstacles) |
| **Direct path shortcut** | Skip visibility graph when straight-line is clear | Instant for Ocotillo_Short |
| **AABB pre-filtering** | Skip intersection tests for non-overlapping bounding boxes | Reduces per-edge cost in visibility graph |
| **Over-inflation** | Inflate by `buffer + DP_tolerance` so simplification never violates clearance | Zero runtime cost, correctness guarantee |
| **Symmetric edge check** | Only check N(N-1)/2 pairs instead of N² | 2× reduction in visibility graph construction |

---

## Runtime Performance

Measured on a standard developer machine. Times include JSON parsing, projection, inflation, simplification, graph construction, A* search, and waypoint generation.

| Test Case | Obstacles | Active Obstacles | Vis-Graph Nodes | Path Length | Planning Time |
|---|---|---|---|---|---|
| **Ocotillo_Long** | 113 | 8 | 258 | 1287.57 m | **~14 ms** |
| **Ocotillo_Short** | 113 | 0 (direct) | — | 34.75 m | **~6 ms** |
| **Office_1** | 6 | 3 | 73 | 49.44 m | **~5 ms** |

All test cases plan in well under 100 ms.

---

## Visualization

### Ocotillo Long — Corridor View
![Ocotillo Long Corridor](test_cases/Ocotillo_Long_corridor.svg)

### Ocotillo Short — Corridor View
![Ocotillo Short Corridor](test_cases/Ocotillo_Short_corridor.svg)

### Office 1 — Corridor View
![Office 1 Corridor](test_cases/Office_1_corridor.svg)

---

## Project Structure

```
2d_motion_planner/
├── CMakeLists.txt                  # Build configuration (C++17, FetchContent for nlohmann/json)
├── README.md                       # This file
│
├── include/                        # Header files
│   ├── types.h                     # Core data structures (Point2D, Pose, Polygon, AABB, PlannerInput/Output)
│   ├── json_parser.h               # JSON input parsing
│   ├── geo_utils.h                 # Equirectangular geo projection (WGS-84 ↔ metric)
│   ├── geometry.h                  # Geometric primitives (intersection, point-in-polygon, winding)
│   ├── polygon_inflator.h          # Polygon inflation + Douglas-Peucker simplification
│   ├── visibility_graph.h          # Visibility graph construction
│   ├── planner.h                   # A* search + full planning pipeline
│   └── visualizer.h                # SVG rendering
│
├── src/                            # Implementation files
│   ├── main.cpp                    # CLI entry point, argument parsing, output formatting
│   ├── json_parser.cpp             # Parses start/goal poses and GeoJSON obstacle rings
│   ├── geo_utils.cpp               # Equirectangular projection implementation
│   ├── geometry.cpp                # Segment intersection, point-in-polygon, signed area, segmentIsFree
│   ├── polygon_inflator.cpp        # Bisector-offset inflation, Ramer-Douglas-Peucker simplification
│   ├── visibility_graph.cpp        # O(N²) visibility graph with AABB pre-filtering
│   ├── planner.cpp                 # Spatial filtering loop, A* search, waypoint generation
│   └── visualizer.cpp              # SVG file generation with adaptive scaling
│
├── test_cases/                     # Input JSON and generated outputs
│   ├── Ocotillo_Long.json          # 113 circular NFZs, long path (~1288m)
│   ├── Ocotillo_Short.json         # 113 circular NFZs, short direct path (~35m)
│   ├── Office_1.json               # 6 complex NFZs, tight corridor path (~49m)
│   ├── *_corridor.svg              # Corridor-view visualizations (generated)
│   ├── *_full.svg                  # Full-view visualizations (generated)
│   └── *_result.json               # Planning output (generated)
│
└── build/                          # Build directory (generated by CMake)
```

### Key Design Decisions

- **No external planning libraries:** The visibility graph, A*, inflation, and simplification are all implemented from scratch
- **Header-only JSON dependency:** `nlohmann/json` is fetched automatically — no manual installation required
- **Visualization decoupled from planning:** SVGs are rendered after planning completes, ensuring zero impact on computation time
- **Over-inflation compensates simplification:** inflating by `buffer_m + DP_tolerance` guarantees the simplified polygon never encroaches on the required safety margin
