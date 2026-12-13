using System;
using System.Collections.Generic;
using MoonCleaners;
using UnityEngine;

namespace MoonAutoSweep
{
    public static class VehicleNav
    {
        private static readonly int[] Dx = { 1, -1, 0, 0, 1, 1, -1, -1 };
        private static readonly int[] Dy = { 0, 0, 1, -1, 1, -1, 1, -1 };
        private static readonly float[] MoveCost = { 1f, 1f, 1f, 1f, 1.4142f, 1.4142f, 1.4142f, 1.4142f };

        public static List<Vector3> ComputePath(
            MoonWorld world,
            Vector3 startPos,
            Vector3 goalPos,
            Transform ignoreRoot = null,
            float vehicleHalfWidth = 1.6f)
        {
            var result = new List<Vector3>();
            if (world == null)
            {
                result.Add(goalPos);
                return result;
            }

            Vector3 centre = world.transform.position;
            float sphereRadius = Mathf.Max(100f, Vector3.Distance(startPos, centre));
            Vector3 midDir = ((startPos + goalPos) * 0.5f - centre).normalized;
            if (midDir.sqrMagnitude < 0.001f) midDir = (startPos - centre).normalized;

            BuildTangentBasis(midDir, out Vector3 e1, out Vector3 e2);

            Vector2 Project(Vector3 pos)
            {
                Vector3 dir = (pos - centre).normalized;
                Vector3 off = (dir - midDir * Vector3.Dot(dir, midDir)) * sphereRadius;
                return new Vector2(Vector3.Dot(off, e1), Vector3.Dot(off, e2));
            }

            Vector2 startUV = Project(startPos);
            Vector2 goalUV = Project(goalPos);

            const float pad = 40f;
            float minU = Mathf.Min(startUV.x, goalUV.x) - pad;
            float maxU = Mathf.Max(startUV.x, goalUV.x) + pad;
            float minV = Mathf.Min(startUV.y, goalUV.y) - pad;
            float maxV = Mathf.Max(startUV.y, goalUV.y) + pad;

            float spanU = Mathf.Max(8f, maxU - minU);
            float spanV = Mathf.Max(8f, maxV - minV);
            float cellSize = Mathf.Max(2.0f, Mathf.Max(spanU, spanV) / 138f);

            int w = Mathf.Clamp(Mathf.CeilToInt(spanU / cellSize) + 1, 8, 140);
            int h = Mathf.Clamp(Mathf.CeilToInt(spanV / cellSize) + 1, 8, 140);
            int total = w * h;

            // 0 = free, 1 = blocked, 2 = near-obstacle soft penalty
            var grid = new byte[total];

            int ToGx(float u) => Mathf.Clamp(Mathf.FloorToInt((u - minU) / cellSize), 0, w - 1);
            int ToGy(float v) => Mathf.Clamp(Mathf.FloorToInt((v - minV) / cellSize), 0, h - 1);

            void MarkDisk(Vector2 uv, float hardRadius, float softRadius)
            {
                int cx = Mathf.FloorToInt((uv.x - minU) / cellSize);
                int cy = Mathf.FloorToInt((uv.y - minV) / cellSize);
                int rCells = Mathf.CeilToInt(softRadius / cellSize);
                float hardSq = hardRadius * hardRadius;
                float softSq = softRadius * softRadius;

                int x0 = Mathf.Max(0, cx - rCells);
                int x1 = Mathf.Min(w - 1, cx + rCells);
                int y0 = Mathf.Max(0, cy - rCells);
                int y1 = Mathf.Min(h - 1, cy + rCells);

                for (int y = y0; y <= y1; y++)
                {
                    float cv = minV + (y + 0.5f) * cellSize;
                    float dv = cv - uv.y;
                    for (int x = x0; x <= x1; x++)
                    {
                        float cu = minU + (x + 0.5f) * cellSize;
                        float du = cu - uv.x;
                        float dSq = du * du + dv * dv;
                        int idx = y * w + x;
                        if (dSq <= hardSq)
                        {
                            grid[idx] = 1;
                        }
                        else if (dSq <= softSq && grid[idx] == 0)
                        {
                            grid[idx] = 2;
                        }
                    }
                }
            }

            // 1. Rasterize all low conveyor belts
            if (world.conveyors != null)
            {
                float hardBeltR = vehicleHalfWidth + 0.5f;
                float softBeltR = hardBeltR + 2.0f;
                try
                {
                    foreach (var kv in world.conveyors)
                    {
                        var belt = kv.Value;
                        if (belt == null) continue;
                        var path = world.ConveyorPath(belt);
                        if (path == null) continue;

                        float len = path.Length;
                        int samples = Mathf.Max(2, Mathf.CeilToInt(len / 1.0f));
                        for (int i = 0; i <= samples; i++)
                        {
                            float s = (i == samples) ? len : (i * 1.0f);
                            Vector3 pt = path.Point(s);
                            Vector3 dir = (pt - centre).normalized;
                            bool lowBelt = true;
                            try
                            {
                                Vector3 surf = world.SurfaceAt(dir, out _, out _);
                                if (surf.sqrMagnitude > 1f)
                                {
                                    lowBelt = Vector3.Distance(pt, surf) < 2.2f;
                                }
                            }
                            catch { }

                            if (lowBelt)
                            {
                                MarkDisk(Project(pt), hardBeltR, softBeltR);
                            }
                        }
                    }
                }
                catch { }
            }

            // 2. Rasterize depots & processing machines
            if (world.depots != null)
            {
                try
                {
                    foreach (var kv in world.depots)
                    {
                        var dep = kv.Value;
                        if (dep == null) continue;
                        Vector3 depPos = centre + new Vector3(dep.x, dep.y, dep.z);
                        if (Vector3.Distance(depPos, goalPos) < 4.5f) continue;
                        if (Vector3.Distance(depPos, startPos) < 5.0f) continue;
                        MarkDisk(Project(depPos), 3.2f, 5.2f);
                    }
                }
                catch { }
            }

            // 2b. Rasterize MoonDustStation / base hub buildings
            try
            {
                var stations = UnityEngine.Object.FindObjectsOfType<MoonDustStation>();
                if (stations != null)
                {
                    foreach (var s in stations)
                    {
                        if (s == null) continue;
                        Vector3 sPos = s.transform.position;
                        if (Vector3.Distance(sPos, goalPos) < 9.0f) continue;
                        if (Vector3.Distance(sPos, startPos) < 6.0f) continue;
                        MarkDisk(Project(sPos), 6.0f, 8.5f);
                    }
                }
            }
            catch { }

            int sx = ToGx(startUV.x);
            int sy = ToGy(startUV.y);
            int gx = ToGx(goalUV.x);
            int gy = ToGy(goalUV.y);
            int startIdx = sy * w + sx;
            int goalIdx = gy * w + gx;

            grid[startIdx] = 0;
            grid[goalIdx] = 0;

            bool anyStartNeighborFree = false;
            for (int k = 0; k < 8; k++)
            {
                int nx = sx + Dx[k];
                int ny = sy + Dy[k];
                if (nx >= 0 && nx < w && ny >= 0 && ny < h && grid[ny * w + nx] != 1)
                {
                    anyStartNeighborFree = true;
                    break;
                }
            }
            if (!anyStartNeighborFree)
            {
                for (int k = 0; k < 8; k++)
                {
                    int nx = sx + Dx[k];
                    int ny = sy + Dy[k];
                    if (nx >= 0 && nx < w && ny >= 0 && ny < h) grid[ny * w + nx] = 0;
                }
            }

            if (startIdx == goalIdx)
            {
                result.Add(goalPos);
                return result;
            }

            // 3. Lazy onStructure + terrain height cache + 8-connected A* search
            var structCache = new sbyte[total]; // 0 = unknown, 1 = clear, -1 = blocked structure
            var cellRadius = new float[total];
            for (int i = 0; i < total; i++) cellRadius[i] = -1f;
            cellRadius[startIdx] = Vector3.Distance(startPos, centre);

            Vector3 CellToWorld(int x, int y)
            {
                float u = minU + (x + 0.5f) * cellSize;
                float v = minV + (y + 0.5f) * cellSize;
                Vector3 dir = (midDir * sphereRadius + e1 * u + e2 * v).normalized;
                try
                {
                    Vector3 surf = world.SurfaceAt(dir, out _, out _);
                    if (surf.sqrMagnitude > 1f) return surf;
                }
                catch { }
                return centre + dir * sphereRadius;
            }

            bool IsCellBlocked(int idx, int x, int y)
            {
                if (idx == startIdx || idx == goalIdx) return false;
                if (grid[idx] == 1) return true;

                sbyte sc = structCache[idx];
                if (sc != 0) return sc < 0;

                float u = minU + (x + 0.5f) * cellSize;
                float v = minV + (y + 0.5f) * cellSize;
                float dStartSq = (u - startUV.x) * (u - startUV.x) + (v - startUV.y) * (v - startUV.y);
                float dGoalSq = (u - goalUV.x) * (u - goalUV.x) + (v - goalUV.y) * (v - goalUV.y);
                if (dStartSq <= 25f || dGoalSq <= 12.25f)
                {
                    try
                    {
                        Vector3 dNear = (midDir * sphereRadius + e1 * u + e2 * v).normalized;
                        Vector3 sNear = world.SurfaceAt(dNear, out _, out _);
                        if (sNear.sqrMagnitude > 1f) cellRadius[idx] = Vector3.Distance(sNear, centre);
                    }
                    catch { }
                    structCache[idx] = 1;
                    return false;
                }

                bool blocked = false;
                try
                {
                    Vector3 dir = (midDir * sphereRadius + e1 * u + e2 * v).normalized;
                    Vector3 surf = world.SurfaceAt(dir, out Vector3 groundNormal, out bool onStruct);
                    if (surf.sqrMagnitude > 1f) cellRadius[idx] = Vector3.Distance(surf, centre);

                    if (onStruct)
                    {
                        blocked = true;
                    }
                    else if (surf.sqrMagnitude > 1f)
                    {
                        Vector3 n = groundNormal.sqrMagnitude > 0.1f ? groundNormal.normalized : dir;
                        var hits = Physics.OverlapSphere(surf + n * 1.25f, 0.95f);
                        if (hits != null)
                        {
                            for (int hi = 0; hi < hits.Length; hi++)
                            {
                                var c = hits[hi];
                                if (c == null || c.isTrigger) continue;
                                if (ignoreRoot != null && c.transform != null && c.transform.IsChildOf(ignoreRoot)) continue;
                                if (c.bounds.size.magnitude > 60f) continue;
                                blocked = true;
                                break;
                            }
                        }
                    }
                }
                catch { blocked = false; }

                structCache[idx] = blocked ? (sbyte)-1 : (sbyte)1;
                return blocked;
            }

            float Heuristic(int x, int y)
            {
                float dx = Mathf.Abs(x - gx);
                float dy = Mathf.Abs(y - gy);
                return (dx + dy) + (1.4142f - 2f) * Mathf.Min(dx, dy);
            }

            var gScore = new float[total];
            var parent = new int[total];
            var closed = new bool[total];
            for (int i = 0; i < total; i++)
            {
                gScore[i] = float.MaxValue;
                parent[i] = -1;
            }

            gScore[startIdx] = 0f;
            var heap = new MinHeap(256);
            heap.Push(Heuristic(sx, sy), startIdx);

            int bestReachedIdx = startIdx;
            float bestReachedH = Heuristic(sx, sy);
            bool foundGoal = false;

            while (heap.Count > 0)
            {
                var (_, cur) = heap.Pop();
                if (closed[cur]) continue;
                closed[cur] = true;

                if (cur == goalIdx)
                {
                    foundGoal = true;
                    break;
                }

                int cx = cur % w;
                int cy = cur / w;
                float ch = Heuristic(cx, cy);
                if (ch < bestReachedH)
                {
                    bestReachedH = ch;
                    bestReachedIdx = cur;
                }

                for (int k = 0; k < 8; k++)
                {
                    int nx = cx + Dx[k];
                    int ny = cy + Dy[k];
                    if (nx < 0 || nx >= w || ny < 0 || ny >= h) continue;
                    int nIdx = ny * w + nx;
                    if (closed[nIdx]) continue;
                    if (IsCellBlocked(nIdx, nx, ny)) continue;

                    if (cellRadius[cur] > 0f && cellRadius[nIdx] > 0f &&
                        Mathf.Abs(cellRadius[nIdx] - cellRadius[cur]) > 0.95f)
                    {
                        continue;
                    }

                    // Prevent cutting diagonally between two orthogonal obstacles
                    if (k >= 4)
                    {
                        int ox1 = cy * w + nx;
                        int ox2 = ny * w + cx;
                        if (IsCellBlocked(ox1, nx, cy) && IsCellBlocked(ox2, cx, ny)) continue;
                    }

                    float softPenalty = grid[nIdx] == 2 ? 1.5f : 0f;
                    float tentativeG = gScore[cur] + MoveCost[k] + softPenalty;
                    if (tentativeG < gScore[nIdx])
                    {
                        gScore[nIdx] = tentativeG;
                        parent[nIdx] = cur;
                        heap.Push(tentativeG + Heuristic(nx, ny), nIdx);
                    }
                }
            }

            int endIdx = foundGoal ? goalIdx : bestReachedIdx;
            if (endIdx == startIdx)
            {
                result.Add(goalPos);
                return result;
            }

            var rawGridPath = new List<int>();
            int trace = endIdx;
            int guard = 0;
            while (trace >= 0 && guard++ < total)
            {
                rawGridPath.Add(trace);
                if (trace == startIdx) break;
                trace = parent[trace];
            }
            rawGridPath.Reverse();

            // 4. Line-of-sight string pulling in 2D grid space
            bool HasLineOfSight(int idxA, int idxB)
            {
                float x0 = (idxA % w) + 0.5f;
                float y0 = (idxA / w) + 0.5f;
                float x1 = (idxB % w) + 0.5f;
                float y1 = (idxB / w) + 0.5f;
                float segLen = Mathf.Sqrt((x1 - x0) * (x1 - x0) + (y1 - y0) * (y1 - y0));
                int steps = Mathf.Max(2, Mathf.CeilToInt(segLen * 2f));
                for (int i = 1; i < steps; i++)
                {
                    float t = (float)i / steps;
                    int px = Mathf.Clamp(Mathf.FloorToInt(Mathf.Lerp(x0, x1, t)), 0, w - 1);
                    int py = Mathf.Clamp(Mathf.FloorToInt(Mathf.Lerp(y0, y1, t)), 0, h - 1);
                    int pIdx = py * w + px;
                    if (IsCellBlocked(pIdx, px, py)) return false;
                }
                return true;
            }

            var smoothed = new List<int>();
            int anchor = 0;
            while (anchor < rawGridPath.Count - 1)
            {
                int furthest = anchor + 1;
                for (int cand = rawGridPath.Count - 1; cand > anchor + 1; cand--)
                {
                    if (HasLineOfSight(rawGridPath[anchor], rawGridPath[cand]))
                    {
                        furthest = cand;
                        break;
                    }
                }
                smoothed.Add(rawGridPath[furthest]);
                anchor = furthest;
            }

            for (int i = 0; i < smoothed.Count; i++)
            {
                int cIdx = smoothed[i];
                if (i == smoothed.Count - 1 && foundGoal)
                {
                    result.Add(goalPos);
                }
                else
                {
                    result.Add(CellToWorld(cIdx % w, cIdx / w));
                }
            }

            if (!foundGoal)
            {
                result.Add(goalPos);
            }
            if (result.Count == 0)
            {
                result.Add(goalPos);
            }

            return result;
        }

        private static void BuildTangentBasis(Vector3 up, out Vector3 e1, out Vector3 e2)
        {
            Vector3 refAxis = Mathf.Abs(Vector3.Dot(up, Vector3.up)) < 0.9f ? Vector3.up : Vector3.right;
            e1 = Vector3.Cross(refAxis, up).normalized;
            e2 = Vector3.Cross(up, e1).normalized;
        }

        private sealed class MinHeap
        {
            private readonly List<(float f, int idx)> _items;

            public int Count => _items.Count;

            public MinHeap(int cap)
            {
                _items = new List<(float, int)>(cap);
            }

            public void Push(float f, int idx)
            {
                _items.Add((f, idx));
                int c = _items.Count - 1;
                while (c > 0)
                {
                    int p = (c - 1) >> 1;
                    if (_items[p].f <= _items[c].f) break;
                    var tmp = _items[p];
                    _items[p] = _items[c];
                    _items[c] = tmp;
                    c = p;
                }
            }

            public (float f, int idx) Pop()
            {
                var top = _items[0];
                int last = _items.Count - 1;
                _items[0] = _items[last];
                _items.RemoveAt(last);
                int p = 0;
                int n = _items.Count;
                while (true)
                {
                    int l = p * 2 + 1;
                    int r = l + 1;
                    if (l >= n) break;
                    int s = (r < n && _items[r].f < _items[l].f) ? r : l;
                    if (_items[p].f <= _items[s].f) break;
                    var tmp = _items[p];
                    _items[p] = _items[s];
                    _items[s] = tmp;
                    p = s;
                }
                return top;
            }
        }
    }
}
