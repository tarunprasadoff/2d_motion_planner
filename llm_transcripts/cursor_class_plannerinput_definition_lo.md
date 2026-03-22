# Class PlannerInput definition location
_Exported on 3/21/2026 at 17:54:35 PDT from Cursor (2.3.34)_

---

**User**

@src/json_parser.cpp:60 

in this project where is the class PlannerInput defined?

---

**Cursor**

`PlannerInput` is defined as a struct in `include/types.h` at line 102.

---

**User**

@src/geometry.cpp:37-51 

please explain the logic of this function

---

**Cursor**

This function checks whether two line segments **properly intersect** — meaning they cross each other strictly in their interiors, with no endpoint touching the other segment.

It uses the **orientation test**, which determines the rotational direction of a triplet of points (clockwise, counter-clockwise, or collinear). The `orientation(p, q, r)` function returns:
- `+1` → counter-clockwise
- `-1` → clockwise
- `0` → collinear

**The logic, step by step:**

For segments `a1→a2` and `b1→b2`:

- `d1 = orientation(b1, b2, a1)` — which side of segment B is point `a1` on?
- `d2 = orientation(b1, b2, a2)` — which side of segment B is point `a2` on?
- `d3 = orientation(a1, a2, b1)` — which side of segment A is point `b1` on?
- `d4 = orientation(a1, a2, b2)` — which side of segment A is point `b2` on?

The segments properly intersect if and only if **all four conditions** hold:

1. `d1 != 0` — `a1` is not collinear with B
2. `d2 != 0` — `a2` is not collinear with B
3. `d3 != 0` — `b1` is not collinear with A
4. `d4 != 0` — `b2` is not collinear with A
5. `d1 != d2` — `a1` and `a2` are on **opposite sides** of segment B
6. `d3 != d4` — `b1` and `b2` are on **opposite sides** of segment A

Conditions 5 and 6 together guarantee the segments straddle each other. Conditions 1–4 exclude degenerate cases where an endpoint lies exactly on the other segment (collinear), which would be an *improper* intersection. The word "properly" in the function name reflects this exclusion.

---

**User**

what if b1 is on the line between a1 and a2, how is that case handled?

---

**Cursor**

If `b1` lies on segment `a1→a2`, then `orientation(a1, a2, b1) = 0`, making `d3 = 0`.

The condition `d3 != 0` on line 46 immediately fails, so the function returns `false`.

This is intentional — it's exactly the kind of case the "properly" in the function name is designed to exclude. An endpoint touching the interior of another segment is considered an **improper intersection** (a degenerate/touching case), not a proper crossing.

So the function returns `false` for:
- An endpoint of one segment lying on the other segment
- Two collinear overlapping segments
- Two segments sharing an endpoint

All of these require separate handling if you need to detect them. You'd typically see a companion function like `segmentsIntersect` (without "properly") that handles these degenerate cases using `onSegment`-style checks in addition to the orientation tests.

---

**User**

@src/geometry.cpp:71-79 this only check if point p is collinear with the line joining a and b

it does not check if p is between a and b

then how can we see conclusively if point is on segment

---

**Cursor**

The collinearity check is only the first half — the `onSegmentCollinear(a, p, b)` call on line 78 is what handles the "between" check. Let me look at its implementation.

Your concern is valid for the cross product check alone, but `onSegmentCollinear` covers the "between" part. Here's the full picture:

`pointOnSegment(p, a, b)` works in two steps:

1. **Collinearity check** (line 77): `cross2(a, b, p)` computes the 2D cross product. If it's non-zero (beyond `kEps`), `p` is not on the infinite line through `a` and `b` → return `false` immediately.

2. **Bounding box check** (line 78): `onSegmentCollinear(a, p, b)` checks that `p`'s coordinates fall within the axis-aligned bounding box of the segment:

```26:29:src/geometry.cpp
inline bool onSegmentCollinear(const Point2D& p, const Point2D& q, const Point2D& r) {
    return q.x <= std::max(p.x, r.x) + kEps && q.x >= std::min(p.x, r.x) - kEps &&
           q.y <= std::max(p.y, r.y) + kEps && q.y >= std::min(p.y, r.y) - kEps;
}
```

Note the argument order: `onSegmentCollinear(a, p, b)` — so `q = p` (the point being tested), and it checks that `p.x` is in `[min(a.x, b.x), max(a.x, b.x)]` and similarly for `y`.

The bounding box check is sufficient for "betweenness" **only because collinearity is already guaranteed** at that point. For a collinear point, lying within the bounding box of `a` and `b` is exactly equivalent to lying between them on the segment. The two checks together are both necessary and sufficient.

---

**User**

@src/geometry.cpp:81-103 

please explain this for me

---

**Cursor**

This function uses the classic **ray casting algorithm** to determine if point `p` is strictly inside a polygon.

**The core idea:** Cast an imaginary ray from `p` horizontally to the right (toward +∞) and count how many edges of the polygon it crosses. If the count is **odd**, the point is inside; if **even**, it's outside. This works for any simple (non-self-intersecting) polygon.

---

**Step by step:**

**Setup (lines 86–89)**
- Requires at least 3 vertices to form a polygon, otherwise returns `false`.
- The loop uses the `i, j` pair to iterate over consecutive edge pairs: `(polygon[0], polygon[n-1])`, `(polygon[1], polygon[0])`, etc. — i.e., every edge including the closing edge back to the first vertex.

**Boundary check (line 95)**
- Before the ray casting logic, it checks if `p` lies exactly on any edge. If so, it returns `false` — boundary points are considered **not** strictly inside.

**Ray crossing check (lines 97–100)**

The condition has two parts:

1. `(vi.y > p.y) != (vj.y > p.y)` — checks that the edge **straddles** the horizontal ray (one vertex is above `p.y`, the other is below). This filters out edges that don't cross the ray's horizontal level at all.

2. `p.x < (vj.x - vi.x) * (p.y - vi.y) / (vj.y - vi.y) + vi.x` — computes the x-coordinate where the edge crosses the horizontal line `y = p.y`, and checks that this crossing is **to the right** of `p`. This is just linear interpolation along the edge.

Each time both conditions are true, `inside` is toggled.

---

**Example intuition:**

```
        *--------*
        |        |
  p --> | ------>|-------->  (ray crosses 1 edge → odd → inside)
        |        |
        *--------*
```

```
p --> --|------->|-------->  (ray crosses 2 edges → even → outside)
        *--------*
```

---

**One subtle correctness detail:** The straddling condition `vi.y > p.y` (strict `>`) consistently handles the case where the ray passes exactly through a vertex — it ensures a vertex is counted at most once, avoiding double-counting at corners.

---

**User**

p.x < (vj.x - vi.x) * (p.y - vi.y) / (vj.y - vi.y) + vi.x

i understand lhs is estimating the x coordinate at which the ray would intersect the segment but why is it being checked if it is greater than the p's x coordinate value

---

**Cursor**

The right-hand side computes the **x-coordinate of where the edge crosses the horizontal line `y = p.y`**. Call it `x_intersect`.

The condition `p.x < x_intersect` means the crossing happens **to the right of `p`**.

This is because the ray is cast **rightward** (toward +∞). You only want to count edge crossings that the ray actually hits — i.e., crossings that lie to the right of the starting point `p`. Crossings to the left are behind the ray and should be ignored.

```
          *
         /
--------p-------x_intersect--------->  ray direction
       /
      *

  p.x < x_intersect → crossing is ahead of the ray → count it ✓
```

```
     *
      \
  x_intersect--------p------------------------->  ray direction
        \
         *

  p.x > x_intersect → crossing is behind the ray → ignore it ✗
```

If you instead cast the ray **leftward**, you'd flip the condition to `p.x > x_intersect`. The direction choice is arbitrary — what matters is consistency. Here the convention is rightward, so only crossings with `x_intersect > p.x` are counted.

---

**User**

@src/geometry.cpp:122-131 

please explain this function

---

**Cursor**

This implements the **Shoelace formula** (also called the surveyor's formula) for computing the signed area of a polygon given its vertices in order.

**The formula:**

\[
A = \frac{1}{2} \sum_{i=0}^{n-1} (x_i \cdot y_{i+1} - x_{i+1} \cdot y_i)
\]

where indices wrap around (so vertex `n` is vertex `0`).

Each term `x_i * y_{j} - x_j * y_i` is the **2D cross product** of consecutive vertices, which gives the signed area of the triangle formed by the origin and that edge. Summing over all edges and halving gives the total polygon area.

**Why "signed":**

The sign encodes the **winding direction** of the polygon vertices:
- **Positive** → vertices are ordered **counter-clockwise**
- **Negative** → vertices are ordered **clockwise**

This is useful beyond just measuring area — you can check `signedArea > 0` to test winding order without needing `std::fabs`.

**A simple example** — a unit square with CCW vertices `(0,0)→(1,0)→(1,1)→(0,1)`:

| i | j | `x_i*y_j` | `x_j*y_i` | difference |
|---|---|-----------|-----------|------------|
| 0 | 1 | 0×0 = 0   | 1×0 = 0   | 0          |
| 1 | 2 | 1×1 = 1   | 1×0 = 0   | 1          |
| 2 | 3 | 1×1 = 1   | 0×1 = 0   | 1          |
| 3 | 0 | 0×0 = 0   | 0×1 = 0   | 0          |

Sum = 2, × 0.5 = **+1.0** ✓ (positive because CCW)

---

**User**

@src/geometry.cpp:143-175 

please explain this function in detail and in simple words

---

**Cursor**

This function checks whether a straight path between two points `p1` and `p2` is clear of all obstacles — i.e., the segment doesn't pass through any obstacle polygon.

It works in three stages per obstacle:

---

**Stage 1 — Broad phase (AABB check, line 155)**

Before doing any expensive geometry, it computes the bounding box of the segment (`seg_aabb`) and checks if it even overlaps with the bounding box of the obstacle. If the boxes don't overlap, there's no way the segment touches that obstacle, so it's skipped entirely.

```
seg_aabb:  [min_x, max_x] × [min_y, max_y] of the segment
```

This is a cheap early-exit optimization — most obstacles will be ruled out here without any polygon math.

---

**Stage 2 — Edge intersection check (lines 161–165)**

For obstacles that pass the broad phase, it loops over every edge of the obstacle polygon and checks if the segment `p1→p2` properly crosses it. If any edge is crossed, the segment enters or exits the obstacle → **not free**.

```
         *-------*
         |       |
  p1-----+-------+-----p2     ← crosses 2 edges → not free
         |       |
         *-------*
```

---

**Stage 3 — Midpoint inside check (lines 170–172)**

There's a subtle case that Stage 2 misses: what if the segment lies **entirely inside** an obstacle without crossing any edge?

```
         *-----------*
         |           |
         |  p1---p2  |    ← 0 edge crossings, but still not free
         |           |
         *-----------*
```

To catch this, it checks whether the **midpoint** of the segment is inside the polygon. Using the midpoint (rather than `p1` or `p2`) is smart — if `p1` or `p2` happened to sit exactly on an edge, `pointInPolygon` would return `false` (boundary case). The midpoint is more robustly interior.

---

**If all three checks pass for every obstacle, the segment is free (line 174).**

One limitation worth noting: Stage 2 uses `segmentsProperlyIntersect`, which excludes the case where an endpoint of the segment touches an obstacle edge. Depending on the planner's requirements, grazing contact may or may not be acceptable — but the midpoint check in Stage 3 won't catch that either, since it only checks interior containment.

---

**User**

++oi

why is oi is preincremented won't we miss out the first obstacle?

---

**Cursor**

No, `++oi` doesn't cause the first obstacle to be skipped. This is a `for` loop:

```cpp
for (size_t oi = 0; oi < obstacles.size(); ++oi)
```

The three parts of a `for` loop work like this:

- `size_t oi = 0` — **initialization**, runs once before the loop starts. `oi` starts at `0`.
- `oi < obstacles.size()` — **condition**, checked before each iteration.
- `++oi` — **increment**, runs **after** each iteration, not before.

So the execution order is:

1. `oi = 0` → check condition → **process obstacle 0**
2. `++oi` → `oi = 1` → check condition → **process obstacle 1**
3. `++oi` → `oi = 2` → ...

The first obstacle (index `0`) is always processed. The `++oi` vs `oi++` distinction also doesn't matter here — both would give identical behavior in a `for` loop increment. `++oi` is just a minor style preference (avoids a temporary copy, though the compiler optimizes it away for primitives).

---

**User**

@src/geometry.cpp:161-165 what about the edge between the last polygon vertex and the first polygon vertex how is that being also checked for intersection?

---

**Cursor**

This is handled by the initialization `j = n - 1` at the start of the loop.

Trace through the first and last iterations for a polygon with `n = 4` vertices (indices 0, 1, 2, 3):

| Iteration | `i` | `j` | Edge checked |
|-----------|-----|-----|--------------|
| 1st | 0 | **3** | `poly[0] → poly[3]` ← the closing edge |
| 2nd | 1 | 0 | `poly[1] → poly[0]` |
| 3rd | 2 | 1 | `poly[2] → poly[1]` |
| 4th | 3 | 2 | `poly[3] → poly[2]` |

The closing edge (last vertex → first vertex) is checked **first**, in iteration 1, because `j` is initialized to `n - 1` before the loop body even runs.

The increment `j = i++` means: set `j` to the current value of `i`, then increment `i`. So `j` always trails one step behind `i`, and the initial `j = n - 1` seeds that trailing relationship to cover the wrap-around edge.

---

**User**

@src/polygon_inflator.cpp:28-50 

please explain what this is for and what this does and why this is needed in simple words?

---

**Cursor**

**What it's for — the big picture**

When you inflate a polygon (expand it outward by some margin), the resulting shape often has many more vertices than needed — especially around corners, where the inflation process generates a series of closely-spaced points to approximate a curve. This function **simplifies** that inflated polygon by removing redundant points that don't meaningfully change the shape.

---

**The algorithm — Ramer-Douglas-Peucker (RDP)**

The idea is simple: given a sequence of points, ask *"which points can I throw away without the shape changing much?"*

It works recursively:

1. Draw a straight line from the **first** to the **last** point of the current segment.
2. Find the point in between that is **farthest** from that line (perpendicular distance).
3. If that maximum distance is **less than `epsilon`** → all the in-between points are close enough to the line, so discard them all.
4. If it's **greater than `epsilon`** → that farthest point is important, mark it as `keep`, then **recurse** on the two sub-segments on either side of it.

```
Original points:  *--*--*--*--*--*--*
                  |                 |
Straight line:    *-----------------*

Farthest point:       *   ← keep this, recurse on left and right halves
```

`epsilon` controls the trade-off — larger `epsilon` = more aggressive simplification (fewer points), smaller = more faithful to the original shape.

---

**Why it's needed in a motion planner**

Inflated polygons with fewer vertices mean:
- **Faster collision checks** — fewer edges to test against
- **Fewer visibility graph nodes** — the planner builds a graph of vertices to plan paths through, so fewer vertices = faster planning
- **Cleaner paths** — the planner won't try to navigate around tiny bumps that are just artifacts of the inflation process

---

**User**

@src/polygon_inflator.cpp:115-158 

please explain this function in detail and how it works in simple words

---

**Cursor**

This function takes a polygon and pushes every vertex outward by a given `distance`, producing a larger polygon that forms a safety margin around the original.

---

**Step 1 — Compute outward normals for each edge (lines 124–128)**

For every edge of the polygon, it computes the **outward normal** — a unit vector pointing perpendicularly away from that edge, to the outside of the polygon.

```
         edge
    *----------->*
         |
         |  outward normal (points away from interior)
         v
```

---

**Step 2 — Move each vertex along the bisector (lines 135–155)**

Each vertex sits between two edges, each with its own outward normal. The question is: which direction should that vertex move?

The answer is along the **bisector** — the direction exactly halfway between the two adjacent edge normals.

```
   n_prev  bisector  n_curr
      \       |       /
       \      |      /
        \     |     /
         *----+----*   ← vertex moves along bisector
```

**Why not just move along one of the normals?**

If you moved purely along one edge's normal, the vertex would drift sideways and the inflated polygon would be skewed. The bisector keeps the inflation symmetric and ensures both adjacent edges are offset by exactly `distance`.

---

**Step 3 — Scale the offset distance (lines 150–153)**

Moving along the bisector by `distance` is not enough — you'd undershoot at sharp corners. Here's why:

At a sharp corner, the bisector cuts diagonally across, so you need to travel **farther** along it to actually move the edges out by `distance`. The scaling factor is `distance / cos(half_angle)`.

```
    sharp corner (small cos_half → large offset_dist)
          *
         /|
        / |  ← distance (how far the edge needs to move)
       /  |
      *   |
       \  |
        \ |  ← actual bisector travel (longer)
         \|
```

`cos_half = n_prev.dot(bisector)` gives the cosine of the half-angle. Dividing by it stretches the offset so the edges end up exactly `distance` away.

The clamp `if (cos_half < 0.15)` (line 151) is a safety guard — at extremely sharp corners the factor would blow up to infinity, producing a wildly large spike. Clamping caps the maximum inflation.

---

**The degenerate case (lines 144–147)**

If the bisector length is near zero, the two adjacent normals point in exactly opposite directions — meaning the vertex sits on a 180° straight line (not really a corner). In that case the bisector is undefined, so it just falls back to offsetting along one of the normals directly.

---

**Summary in one picture:**

```
Original polygon:        Inflated polygon:

    *-------*               *---------*
    |       |           *--*           *--*
    |       |           |                 |
    *-------*           *--*           *--*
                            *---------*
```

Every vertex moves outward along its bisector, scaled to maintain a consistent `distance` clearance from every edge.

---

**User**

@src/polygon_inflator.cpp:141 how does this even form the bisector of normals of 2 consecutive edges

---

**Cursor**

Great question. The key insight is that **both `n_prev` and `n_curr` are unit vectors**. When you add two unit vectors, the result points exactly halfway between them — i.e., along the bisector direction.

Here's the geometry:

```
         n_prev        n_curr
            \            /
             \          /
              \        /
               \      /
                \    /
                 \  /
                  \/   ← n_prev + n_curr (bisector direction)
                  *  (vertex)
```

This works because of vector addition's parallelogram rule. Since both vectors have the same length (both are unit vectors), the diagonal of the parallelogram they form falls exactly on the angle bisector:

```
n_prev + n_curr
     ^
     |      * ← tip of n_curr
     |     /|
     |    / |
     |   /  |
     |  /   |
     | /    |
     |/ angle
     *------* ← tip of n_prev
  origin
```

If the two vectors had **different lengths**, the sum would be biased toward the longer one and wouldn't bisect the angle. It only works as a bisector because both normals are unit length — which is guaranteed by `outwardNormal()` returning a normalized vector.

The result `bisector` is then normalized on line 149 (`bisector / bisector_len`) before use, since we only care about its direction, not its magnitude.

---

**User**

@polygon_inflator.cpp (30-111) why do we have to split the chain between the two maximally distant points in the first place to do the rdp recurse why is this needed

---

**Cursor**

Great question. This is because RDP is fundamentally designed for an **open polyline** (a sequence with a clear start and end), not a **closed polygon** (where the last point connects back to the first).

**The problem with a closed polygon:**

RDP needs a fixed start and end point to draw the baseline and measure perpendicular distances from. In an open polyline, that's naturally the first and last point. But a closed polygon has no natural start or end — it's a loop. If you just pick vertex 0 as both start and end, the "line" between them is a single point, and every other vertex would appear infinitely far from it, which breaks the algorithm.

**Why the two farthest points?**

The farthest pair of vertices acts as a natural **diameter** of the polygon — a meaningful baseline that splits the polygon into two halves. This gives both chains a well-defined straight line to measure distances from:

```
         *---*---*
        /           \
       *      A------B      ← farthest pair (idx_a, idx_b)
        \           /
         *---*---*

Chain 1: A → (upper vertices) → B
Chain 2: B → (lower vertices) → A
```

Each chain is now an open polyline — it has a definite start (`A` or `B`) and end (`B` or `A`) — so RDP can work normally on each one.

**What would go wrong with an arbitrary split point?**

If you split at a point that's not near the "diameter", one chain would be very short and the other very long and curved. The short chain's baseline (the line between its endpoints) would be a poor representative of the polygon's shape in that region, causing the algorithm to either over-simplify (removing important vertices) or under-simplify (keeping unnecessary ones) in an unbalanced way.

The farthest pair guarantees the most geometrically meaningful and balanced split possible.

