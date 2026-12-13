using System;
using System.Collections.Generic;
using MoonCleaners;
using UnityEngine;

namespace MoonAutoSweep
{
    public struct SweepWaypoint
    {
        public Vector3 WorldPos;
        public Vector3 Dir;
        public int RingIndex;
    }

    public sealed class HexDustCell
    {
        public Vector3 WorldPos;
        public Vector3 Dir;
        public bool Visited;
        public bool Blocked;
    }

    public sealed class SweepLane
    {
        public Vector3 StartPos;
        public Vector3 EndPos;
        public Vector3 LaneDir;
        public float Length;
        public List<Vector3> Samples;
    }

    public sealed class HexPlanner
    {
        private bool _pointApiInformative;
        private int _pointApiSamples;

        public bool PointApiInformative => _pointApiInformative;

        public List<SweepWaypoint> BuildRingsForRegion(
            MoonWorld world,
            Vector3 worldCentre,
            float sphereRadius,
            int regionId,
            float effectiveBrushWidth,
            out int totalRings)
        {
            var waypoints = new List<SweepWaypoint>();
            totalRings = 1;

            var regions = world != null ? world.Regions : null;
            if (regions == null || regionId < 0 || regionId >= regions.Count)
            {
                return waypoints;
            }

            Vector3 centerDir = regions.Centers[regionId].normalized;
            var verts = BuildPolygon2D(regions, regionId, centerDir, sphereRadius, out Vector3 e1, out Vector3 e2);
            if (verts == null || verts.Count < 3)
            {
                Vector3 pos = SurfacePoint(world, worldCentre, sphereRadius, centerDir);
                waypoints.Add(new SweepWaypoint { WorldPos = pos, Dir = centerDir, RingIndex = 0 });
                return waypoints;
            }

            float apothem = float.MaxValue;
            int n = verts.Count;
            for (int i = 0; i < n; i++)
            {
                Vector2 a = verts[i];
                Vector2 b = verts[(i + 1) % n];
                Vector2 edge = b - a;
                float len = edge.magnitude;
                if (len < 0.001f) continue;
                float distToOrigin = Mathf.Abs(a.x * edge.y - a.y * edge.x) / len;
                if (distToOrigin < apothem) apothem = distToOrigin;
            }
            if (apothem == float.MaxValue || apothem < 0.5f)
            {
                apothem = regions.ActualDiameter > 1f ? regions.ActualDiameter * 0.45f : 6f;
            }

            float width = Mathf.Clamp(effectiveBrushWidth, 0.25f, 5.0f);
            float step = width * 0.72f;
            float outerInset = width * 0.42f;
            float scale = Mathf.Clamp(1.0f - outerInset / Mathf.Max(apothem, 0.5f), 0.15f, 0.98f);
            float scaleStep = step / Mathf.Max(apothem, 0.5f);
            float edgeSpacing = Mathf.Clamp(width * 0.85f, 0.45f, 2.5f);

            int ringIdx = 0;
            while (scale > 0.12f)
            {
                for (int i = 0; i < n; i++)
                {
                    Vector2 p0 = verts[i] * scale;
                    Vector2 p1 = verts[(i + 1) % n] * scale;
                    float edgeLen = Vector2.Distance(p0, p1);
                    int segs = Mathf.Max(1, Mathf.CeilToInt(edgeLen / edgeSpacing));
                    for (int k = 0; k < segs; k++)
                    {
                        float t = (float)k / segs;
                        Vector2 uv = Vector2.Lerp(p0, p1, t);
                        AddWaypoint(waypoints, world, worldCentre, sphereRadius, centerDir, e1, e2, uv, ringIdx);
                    }
                }
                ringIdx++;
                scale -= scaleStep;
            }

            AddWaypoint(waypoints, world, worldCentre, sphereRadius, centerDir, e1, e2, Vector2.zero, ringIdx);
            totalRings = ringIdx + 1;
            return waypoints;
        }

        public static Vector3 GetBaseAnchor(MoonWorld world, Vector3 fallbackPos)
        {
            if (world == null) return fallbackPos;
            try
            {
                if (world.collector != null)
                {
                    return world.collector.transform.position;
                }
            }
            catch { }
            try
            {
                var st = world.NearestStation(fallbackPos);
                if (st != null)
                {
                    return st.transform.position;
                }
            }
            catch { }
            return fallbackPos;
        }

        public static HashSet<int> CollectConveyorRegions(MoonWorld world)
        {
            var result = new HashSet<int>();
            if (world == null || world.Regions == null || world.conveyors == null)
            {
                return result;
            }

            Vector3 centre = world.transform.position;
            var regions = world.Regions;

            try
            {
                foreach (var kv in world.conveyors)
                {
                    try
                    {
                        var belt = kv.Value;
                        if (belt == null) continue;
                        var path = world.ConveyorPath(belt);
                        if (path == null) continue;

                        float len = path.Length;
                        int steps = Mathf.Max(1, Mathf.CeilToInt(len / 1.5f));
                        for (int i = 0; i <= steps; i++)
                        {
                            float s = (i == steps) ? len : (i * 1.5f);
                            Vector3 pt = path.Point(s);
                            Vector3 dir = (pt - centre).normalized;
                            if (dir.sqrMagnitude < 0.001f) continue;

                            int rid = regions.Find(dir);
                            if (rid >= 0 && rid < regions.Count)
                            {
                                result.Add(rid);
                            }
                        }
                    }
                    catch { }
                }
            }
            catch { }

            return result;
        }

        public int PickNextRegion(
            MoonWorld world,
            Vector3 worldCentre,
            Vector3 basePos,
            Vector3 playerPos,
            HashSet<int> finishedRegions,
            out int baseRingDepth,
            HashSet<int> excludedRegions = null)
        {
            baseRingDepth = 0;
            if (world == null || world.Regions == null) return -1;
            var regions = world.Regions;

            int baseRegionId = regions.Find((basePos - worldCentre).normalized);
            if (baseRegionId < 0 || baseRegionId >= regions.Count)
            {
                baseRegionId = regions.Find((playerPos - worldCentre).normalized);
            }
            if (baseRegionId < 0 || baseRegionId >= regions.Count) return -1;

            if (IsRegionCandidate(world, baseRegionId, finishedRegions, excludedRegions))
            {
                baseRingDepth = 0;
                return baseRegionId;
            }

            float sphereRadius = Mathf.Max(100f, Vector3.Distance(basePos, worldCentre));
            var visited = new HashSet<int> { baseRegionId };
            var queue = new Queue<int>();
            queue.Enqueue(baseRegionId);

            int ringDepth = 0;
            while (queue.Count > 0 && visited.Count < 1024)
            {
                ringDepth++;
                int layerCount = queue.Count;
                int bestId = -1;
                float bestScore = float.MaxValue;

                for (int layerIdx = 0; layerIdx < layerCount; layerIdx++)
                {
                    int id = queue.Dequeue();
                    int nCount = regions.NeighbourCount(id);
                    for (int i = 0; i < nCount; i++)
                    {
                        int nb = regions.Neighbour(id, i);
                        if (nb < 0 || nb >= regions.Count || !visited.Add(nb)) continue;
                        queue.Enqueue(nb);

                        if (!IsRegionCandidate(world, nb, finishedRegions, excludedRegions)) continue;

                        Vector3 nbPos = worldCentre + regions.Centers[nb].normalized * sphereRadius;
                        float distToBase = Vector3.Distance(nbPos, basePos);
                        float distToPlayer = Vector3.Distance(nbPos, playerPos);
                        float score = distToPlayer + distToBase * 0.25f;

                        if (score < bestScore)
                        {
                            bestScore = score;
                            bestId = nb;
                        }
                    }
                }

                if (bestId >= 0)
                {
                    baseRingDepth = ringDepth;
                    return bestId;
                }
            }

            return -1;
        }

        public List<int> PickNextRegionCluster(
            MoonWorld world,
            Vector3 worldCentre,
            Vector3 anchorPos,
            Vector3 playerPos,
            HashSet<int> finishedRegions,
            int maxCount,
            out int baseRingDepth,
            HashSet<int> excludedRegions = null,
            float stripHalfWidthMeters = 26f)
        {
            var cluster = new List<int>();
            int seedId = PickNextRegion(world, worldCentre, anchorPos, playerPos, finishedRegions, out baseRingDepth, excludedRegions);
            if (seedId < 0 || world == null || world.Regions == null)
            {
                return cluster;
            }

            var regions = world.Regions;
            float sphereRadius = Mathf.Max(100f, Vector3.Distance(anchorPos, worldCentre));
            Vector3 seedDir = regions.Centers[seedId].normalized;
            BuildTangentBasis(seedDir, out Vector3 e1, out Vector3 e2);

            // Fast local BFS from seedId (up to 48 valid candidates) to choose the longest unobstructed strip axis
            var localOffsets = new List<Vector2> { Vector2.zero };
            var bfsVisited = new HashSet<int> { seedId };
            var bfsQueue = new Queue<int>();
            bfsQueue.Enqueue(seedId);
            while (bfsQueue.Count > 0 && localOffsets.Count < 48)
            {
                int cur = bfsQueue.Dequeue();
                int nCount = regions.NeighbourCount(cur);
                for (int i = 0; i < nCount; i++)
                {
                    int nb = regions.Neighbour(cur, i);
                    if (nb < 0 || nb >= regions.Count || !bfsVisited.Add(nb)) continue;
                    if (!IsRegionCandidate(world, nb, finishedRegions, excludedRegions)) continue;

                    Vector3 nbDir = regions.Centers[nb].normalized;
                    Vector3 off = (nbDir - seedDir * Vector3.Dot(nbDir, seedDir)) * sphereRadius;
                    localOffsets.Add(new Vector2(Vector3.Dot(off, e1), Vector3.Dot(off, e2)));
                    bfsQueue.Enqueue(nb);
                    if (localOffsets.Count >= 48) break;
                }
            }

            Vector2 bestAxis2D = new Vector2(1f, 0f);
            Vector2 bestPerp2D = new Vector2(0f, 1f);
            int bestCorridorCount = -1;
            float bestSpan = -1f;

            int[] latticeAngles = { 0, 60, 120 };
            for (int a = 0; a < latticeAngles.Length; a++)
            {
                float rad = latticeAngles[a] * Mathf.Deg2Rad;
                Vector2 axis = new Vector2(Mathf.Cos(rad), Mathf.Sin(rad));
                Vector2 perpAxis = new Vector2(-axis.y, axis.x);

                int count = 0;
                float minAlong = float.MaxValue;
                float maxAlong = float.MinValue;
                for (int i = 0; i < localOffsets.Count; i++)
                {
                    Vector2 uv = localOffsets[i];
                    float pDist = Mathf.Abs(Vector2.Dot(uv, perpAxis));
                    if (pDist <= stripHalfWidthMeters)
                    {
                        count++;
                        float along = Vector2.Dot(uv, axis);
                        if (along < minAlong) minAlong = along;
                        if (along > maxAlong) maxAlong = along;
                    }
                }

                float span = count > 0 ? (maxAlong - minAlong) : 0f;
                if (count > bestCorridorCount || (count == bestCorridorCount && span > bestSpan))
                {
                    bestCorridorCount = count;
                    bestSpan = span;
                    bestAxis2D = axis;
                    bestPerp2D = perpAxis;
                }
            }

            Vector3 bestAxisDir = (e1 * bestAxis2D.x + e2 * bestAxis2D.y).normalized;
            Vector3 bestPerpDir = (e1 * bestPerp2D.x + e2 * bestPerp2D.y).normalized;

            cluster.Add(seedId);
            var inCluster = new HashSet<int> { seedId };
            int targetCount = Mathf.Max(1, maxCount);

            while (cluster.Count < targetCount)
            {
                int bestNb = -1;
                float bestScore = float.MaxValue;
                var checkedCandidates = new HashSet<int>();

                for (int c = 0; c < cluster.Count; c++)
                {
                    int cid = cluster[c];
                    int nCount = regions.NeighbourCount(cid);
                    for (int i = 0; i < nCount; i++)
                    {
                        int nb = regions.Neighbour(cid, i);
                        if (nb < 0 || nb >= regions.Count || inCluster.Contains(nb) || !checkedCandidates.Add(nb))
                            continue;
                        if (!IsRegionCandidate(world, nb, finishedRegions, excludedRegions))
                            continue;

                        int shared = 0;
                        int nbN = regions.NeighbourCount(nb);
                        for (int j = 0; j < nbN; j++)
                        {
                            if (inCluster.Contains(regions.Neighbour(nb, j))) shared++;
                        }

                        Vector3 nbDir = regions.Centers[nb].normalized;
                        Vector3 off = (nbDir - seedDir * Vector3.Dot(nbDir, seedDir)) * sphereRadius;
                        Vector3 nbPos = worldCentre + nbDir * sphereRadius;

                        float along = Vector3.Dot(off, bestAxisDir);
                        float perp = Mathf.Abs(Vector3.Dot(off, bestPerpDir));
                        float perpCost = perp > stripHalfWidthMeters
                            ? (stripHalfWidthMeters * 1.4f + (perp - stripHalfWidthMeters) * 8.0f)
                            : perp * 1.4f;
                        float score = perpCost + Mathf.Abs(along) * 0.40f + Vector3.Distance(nbPos, anchorPos) * 0.20f - shared * 3.5f;

                        if (score < bestScore)
                        {
                            bestScore = score;
                            bestNb = nb;
                        }
                    }
                }

                if (bestNb < 0) break;
                cluster.Add(bestNb);
                inCluster.Add(bestNb);
            }

            return cluster;
        }

        private static bool IsRegionCandidate(MoonWorld world, int id, HashSet<int> finishedRegions, HashSet<int> excludedRegions)
        {
            if (finishedRegions != null && finishedRegions.Contains(id)) return false;
            if (excludedRegions != null && excludedRegions.Contains(id)) return false;
            bool complete = false;
            bool stationGround = false;
            try { complete = world.IsRegionComplete(id); } catch { }
            try { stationGround = world.IsStationGround(id); } catch { }
            return !complete && !stationGround;
        }

        public bool IsPointDirty(
            MoonWorld world,
            MoonBrush brush,
            int regionId,
            Vector3 worldPos,
            Vector3 unitDir,
            out string source)
        {
            source = "unverified";
            if (world == null) return true;

            float rgn = 1f;
            float rem = 1f;
            float visH = 0f;

            try { if (regionId >= 0) rgn = world.RegionRemainingAt(regionId, unitDir); } catch { rgn = 1f; }
            try { rem = world.RemainingAt(unitDir); } catch { rem = 1f; }
            try { visH = world.VisibleDustHeight(worldPos); } catch { visH = 0f; }

            _pointApiSamples++;
            if (rgn < 0.99f || rem < 0.99f)
            {
                _pointApiInformative = true;
            }

            if (_pointApiInformative)
            {
                if (rgn > 0.03f) { source = $"rgnAt={rgn:F2}"; return true; }
                if (rem > 0.03f) { source = $"remAt={rem:F2}"; return true; }
                if (visH > 0.002f) { source = $"visH={visH:F3}"; return true; }
                source = "clean";
                return false;
            }

            if (visH > 0.002f)
            {
                source = $"visH={visH:F3}";
                return true;
            }

            return true;
        }

        public List<SweepWaypoint> BuildDirtyCleanupWaypoints(
            MoonWorld world,
            Vector3 worldCentre,
            float sphereRadius,
            int regionId,
            float effectiveBrushWidth,
            Vector3 playerPos,
            out int totalSamples,
            out int dirtySamples)
        {
            totalSamples = 0;
            dirtySamples = 0;
            var ordered = new List<SweepWaypoint>();

            var regions = world != null ? world.Regions : null;
            if (regions == null || regionId < 0 || regionId >= regions.Count)
            {
                return ordered;
            }

            Vector3 centerDir = regions.Centers[regionId].normalized;
            var verts = BuildPolygon2D(regions, regionId, centerDir, sphereRadius, out Vector3 e1, out Vector3 e2);
            if (verts == null || verts.Count < 3)
            {
                return ordered;
            }

            float minX = float.MaxValue, maxX = float.MinValue;
            float minY = float.MaxValue, maxY = float.MinValue;
            for (int i = 0; i < verts.Count; i++)
            {
                if (verts[i].x < minX) minX = verts[i].x;
                if (verts[i].x > maxX) maxX = verts[i].x;
                if (verts[i].y < minY) minY = verts[i].y;
                if (verts[i].y > maxY) maxY = verts[i].y;
            }

            float gridStep = Mathf.Clamp(effectiveBrushWidth * 0.70f, 0.25f, 1.8f);
            var dirtyPoints = new List<SweepWaypoint>();

            for (float u = minX + gridStep * 0.25f; u <= maxX; u += gridStep)
            {
                for (float v = minY + gridStep * 0.25f; v <= maxY; v += gridStep)
                {
                    if (!IsInsideConvexPolygon(verts, new Vector2(u, v))) continue;

                    Vector3 dir = (centerDir * sphereRadius + e1 * u + e2 * v).normalized;
                    Vector3 worldPos = SurfacePoint(world, worldCentre, sphereRadius, dir);
                    totalSamples++;

                    float visH = 0f;
                    float rgnAt = 1f;
                    float remAt = 1f;
                    try { visH = world.VisibleDustHeight(worldPos); } catch { }
                    try { rgnAt = world.RegionRemainingAt(regionId, dir); } catch { }
                    try { remAt = world.RemainingAt(dir); } catch { }

                    if (rgnAt < 0.99f || remAt < 0.99f)
                    {
                        _pointApiInformative = true;
                    }

                    bool isDirty = visH > 0.003f || (_pointApiInformative && (rgnAt > 0.03f || remAt > 0.03f));
                    if (isDirty)
                    {
                        dirtyPoints.Add(new SweepWaypoint { WorldPos = worldPos, Dir = dir, RingIndex = 0 });
                    }
                }
            }

            dirtySamples = dirtyPoints.Count;
            if (dirtyPoints.Count == 0) return ordered;

            // Nearest-neighbor ordering from playerPos to minimize backtracking
            var used = new bool[dirtyPoints.Count];
            Vector3 current = playerPos;
            for (int step = 0; step < dirtyPoints.Count; step++)
            {
                int bestIdx = -1;
                float bestDistSq = float.MaxValue;
                for (int i = 0; i < dirtyPoints.Count; i++)
                {
                    if (used[i]) continue;
                    float dSq = (dirtyPoints[i].WorldPos - current).sqrMagnitude;
                    if (dSq < bestDistSq)
                    {
                        bestDistSq = dSq;
                        bestIdx = i;
                    }
                }
                if (bestIdx < 0) break;
                used[bestIdx] = true;
                var wp = dirtyPoints[bestIdx];
                ordered.Add(wp);
                current = wp.WorldPos;
            }

            return ordered;
        }

        public List<HexDustCell> BuildHexDustGrid(
            MoonWorld world,
            Vector3 worldCentre,
            float sphereRadius,
            int regionId,
            float effectiveBrushWidth,
            out int totalCells,
            out int initialDirtyCells,
            out bool hasVisibleDustData)
        {
            totalCells = 0;
            initialDirtyCells = 0;
            hasVisibleDustData = false;
            var cells = new List<HexDustCell>();

            var regions = world != null ? world.Regions : null;
            if (regions == null || regionId < 0 || regionId >= regions.Count)
            {
                return cells;
            }

            Vector3 centerDir = regions.Centers[regionId].normalized;
            var verts = BuildPolygon2D(regions, regionId, centerDir, sphereRadius, out Vector3 e1, out Vector3 e2);
            if (verts == null || verts.Count < 3)
            {
                TrySurfacePoint(world, worldCentre, sphereRadius, centerDir, out Vector3 pos, out bool onStructure);
                if (!onStructure)
                {
                    cells.Add(new HexDustCell { WorldPos = pos, Dir = centerDir });
                    totalCells = 1;
                    float visH = 0f;
                    try { visH = world.VisibleDustHeight(pos); } catch { }
                    if (visH > 0.003f)
                    {
                        hasVisibleDustData = true;
                        initialDirtyCells = 1;
                    }
                }
                return cells;
            }

            float minX = float.MaxValue, maxX = float.MinValue;
            float minY = float.MaxValue, maxY = float.MinValue;
            for (int i = 0; i < verts.Count; i++)
            {
                if (verts[i].x < minX) minX = verts[i].x;
                if (verts[i].x > maxX) maxX = verts[i].x;
                if (verts[i].y < minY) minY = verts[i].y;
                if (verts[i].y > maxY) maxY = verts[i].y;
            }

            float gridStep = Mathf.Clamp(effectiveBrushWidth * 0.65f, 0.25f, 1.8f);
            for (float u = minX + gridStep * 0.25f; u <= maxX; u += gridStep)
            {
                for (float v = minY + gridStep * 0.25f; v <= maxY; v += gridStep)
                {
                    if (!IsInsideConvexPolygon(verts, new Vector2(u, v))) continue;

                    Vector3 dir = (centerDir * sphereRadius + e1 * u + e2 * v).normalized;
                    TrySurfacePoint(world, worldCentre, sphereRadius, dir, out Vector3 worldPos, out bool onStructure);
                    if (onStructure) continue;

                    float visH = 0f;
                    try { visH = world.VisibleDustHeight(worldPos); } catch { }
                    if (visH > 0.003f)
                    {
                        hasVisibleDustData = true;
                        initialDirtyCells++;
                    }

                    cells.Add(new HexDustCell
                    {
                        WorldPos = worldPos,
                        Dir = dir,
                        Visited = false,
                        Blocked = false
                    });
                }
            }

            totalCells = cells.Count;
            return cells;
        }

        public bool IsCellDirtyNow(MoonWorld world, int regionId, HexDustCell cell, bool hasVisibleDustData)
        {
            if (cell == null || cell.Blocked) return false;
            if (hasVisibleDustData && world != null)
            {
                float visH = 0f;
                try { visH = world.VisibleDustHeight(cell.WorldPos); } catch { visH = 0f; }
                return visH > 0.003f;
            }
            return !cell.Visited;
        }

        public HexDustCell PickNearestDirtyCell(
            MoonWorld world,
            int regionId,
            List<HexDustCell> cells,
            bool hasVisibleDustData,
            Vector3 playerPos,
            Vector3 lastMoveDir,
            out int remainingDirtyCount)
        {
            remainingDirtyCount = 0;
            if (cells == null || cells.Count == 0) return null;

            HexDustCell best = null;
            float bestScore = float.MaxValue;
            bool hasForward = lastMoveDir.sqrMagnitude > 0.01f;
            Vector3 fwd = hasForward ? lastMoveDir.normalized : Vector3.zero;

            for (int i = 0; i < cells.Count; i++)
            {
                var c = cells[i];
                if (!IsCellDirtyNow(world, regionId, c, hasVisibleDustData)) continue;
                remainingDirtyCount++;

                Vector3 toCell = c.WorldPos - playerPos;
                float dist = toCell.magnitude;
                float alignBonus = (hasForward && dist > 0.01f) ? 0.35f * Vector3.Dot(toCell / dist, fwd) : 0f;
                float score = dist - alignBonus;

                if (score < bestScore)
                {
                    bestScore = score;
                    best = c;
                }
            }

            return best;
        }

        public HexDustCell PickNearestDirtyFast(
            MoonWorld world,
            List<HexDustCell> dirtyCells,
            bool hasVisibleDustData,
            Vector3 playerPos,
            Vector3 lastMoveDir,
            float turnRadiusPenalty = 0f)
        {
            if (dirtyCells == null) return null;

            bool hasForward = lastMoveDir.sqrMagnitude > 0.01f;
            Vector3 fwd = hasForward ? lastMoveDir.normalized : Vector3.zero;

            while (dirtyCells.Count > 0)
            {
                int bestIdx = -1;
                float bestScore = float.MaxValue;

                for (int i = 0; i < dirtyCells.Count; i++)
                {
                    var c = dirtyCells[i];
                    if (c == null || c.Blocked)
                    {
                        dirtyCells[i] = dirtyCells[dirtyCells.Count - 1];
                        dirtyCells.RemoveAt(dirtyCells.Count - 1);
                        i--;
                        continue;
                    }

                    Vector3 toCell = c.WorldPos - playerPos;
                    float dist = toCell.magnitude;
                    float score;
                    if (turnRadiusPenalty > 0f && hasForward && dist > 0.01f)
                    {
                        float dot = Vector3.Dot(toCell / dist, fwd);
                        float penalty = (dot < 0.45f && dist < turnRadiusPenalty * 1.4f)
                            ? turnRadiusPenalty * (1f - dot)
                            : 0f;
                        score = dist - 1.2f * dot + penalty;
                    }
                    else
                    {
                        float alignBonus = (hasForward && dist > 0.01f) ? 0.35f * Vector3.Dot(toCell / dist, fwd) : 0f;
                        score = dist - alignBonus;
                    }

                    if (score < bestScore)
                    {
                        bestScore = score;
                        bestIdx = i;
                    }
                }

                if (bestIdx < 0) return null;

                var candidate = dirtyCells[bestIdx];
                if (IsCellDirtyNow(world, -1, candidate, hasVisibleDustData))
                {
                    return candidate;
                }

                dirtyCells[bestIdx] = dirtyCells[dirtyCells.Count - 1];
                dirtyCells.RemoveAt(dirtyCells.Count - 1);
            }

            return null;
        }

        public List<SweepLane> BuildLanesForRegion(
            MoonWorld world,
            Vector3 worldCentre,
            float sphereRadius,
            int regionId,
            float coreBrushWidth,
            Vector3 playerPos)
        {
            var lanes = new List<SweepLane>();
            var regions = world != null ? world.Regions : null;
            if (regions == null || regionId < 0 || regionId >= regions.Count)
            {
                return lanes;
            }

            Vector3 centerDir = regions.Centers[regionId].normalized;
            var verts = BuildPolygon2D(regions, regionId, centerDir, sphereRadius, out Vector3 e1, out Vector3 e2);
            if (verts == null || verts.Count < 3)
            {
                return lanes;
            }

            float minY = float.MaxValue, maxY = float.MinValue;
            for (int i = 0; i < verts.Count; i++)
            {
                if (verts[i].y < minY) minY = verts[i].y;
                if (verts[i].y > maxY) maxY = verts[i].y;
            }

            float laneStep = Mathf.Clamp(coreBrushWidth * 0.94f, 0.25f, 3.0f);
            int laneIdx = 0;

            for (float v = minY + laneStep * 0.5f; v <= maxY; v += laneStep)
            {
                if (!RowSpan(verts, v, out float u0, out float u1)) continue;
                float span = u1 - u0;
                if (span < 0.25f) continue;

                bool reverse = (laneIdx % 2) == 1;
                float startU = reverse ? u1 : u0;
                float endU = reverse ? u0 : u1;
                int steps = Mathf.Max(2, Mathf.CeilToInt(span / 0.5f));
                var samples = new List<Vector3>(steps + 1);

                for (int k = 0; k <= steps; k++)
                {
                    float u = Mathf.Lerp(startU, endU, (float)k / steps);
                    Vector3 dir = (centerDir * sphereRadius + e1 * u + e2 * v).normalized;
                    TrySurfacePoint(world, worldCentre, sphereRadius, dir, out Vector3 worldPos, out bool onStructure);
                    if (!onStructure)
                    {
                        samples.Add(worldPos);
                    }
                }

                if (samples.Count >= 2)
                {
                    Vector3 s = samples[0];
                    Vector3 e = samples[samples.Count - 1];
                    Vector3 d = e - s;
                    float len = d.magnitude;
                    if (len > 0.2f)
                    {
                        lanes.Add(new SweepLane
                        {
                            StartPos = s,
                            EndPos = e,
                            LaneDir = d / len,
                            Length = len,
                            Samples = samples
                        });
                        laneIdx++;
                    }
                }
            }

            if (lanes.Count > 1)
            {
                float dFirst = Mathf.Min(
                    Vector3.Distance(playerPos, lanes[0].StartPos),
                    Vector3.Distance(playerPos, lanes[0].EndPos));
                float dLast = Mathf.Min(
                    Vector3.Distance(playerPos, lanes[lanes.Count - 1].StartPos),
                    Vector3.Distance(playerPos, lanes[lanes.Count - 1].EndPos));
                if (dLast + 1.0f < dFirst)
                {
                    lanes.Reverse();
                }

                if (Vector3.Distance(playerPos, lanes[0].EndPos) + 1.0f < Vector3.Distance(playerPos, lanes[0].StartPos))
                {
                    for (int i = 0; i < lanes.Count; i++)
                    {
                        var l = lanes[i];
                        l.Samples.Reverse();
                        Vector3 tmp = l.StartPos;
                        l.StartPos = l.EndPos;
                        l.EndPos = tmp;
                        l.LaneDir = -l.LaneDir;
                    }
                }
            }

            return lanes;
        }

        public List<SweepLane> BuildBorderLanesForRegion(
            MoonWorld world,
            Vector3 worldCentre,
            float sphereRadius,
            int regionId,
            float coreBrushWidth)
        {
            var lanes = new List<SweepLane>();
            var regions = world != null ? world.Regions : null;
            if (regions == null || regionId < 0 || regionId >= regions.Count)
            {
                return lanes;
            }

            Vector3 centerDir = regions.Centers[regionId].normalized;
            var verts = BuildPolygon2D(regions, regionId, centerDir, sphereRadius, out Vector3 e1, out Vector3 e2);
            if (verts == null || verts.Count < 3)
            {
                return lanes;
            }

            float apothem = float.MaxValue;
            int n = verts.Count;
            for (int i = 0; i < n; i++)
            {
                Vector2 a = verts[i];
                Vector2 b = verts[(i + 1) % n];
                Vector2 edge = b - a;
                float len = edge.magnitude;
                if (len < 0.001f) continue;
                float dOrigin = Mathf.Abs(a.x * edge.y - a.y * edge.x) / len;
                if (dOrigin < apothem) apothem = dOrigin;
            }
            if (apothem == float.MaxValue || apothem < 0.5f)
            {
                apothem = regions.ActualDiameter > 1f ? regions.ActualDiameter * 0.45f : 6f;
            }

            float scale = Mathf.Clamp(1.0f - (coreBrushWidth * 0.35f) / Mathf.Max(apothem, 1f), 0.85f, 0.98f);
            for (int i = 0; i < n; i++)
            {
                Vector2 p0 = verts[i] * scale;
                Vector2 p1 = verts[(i + 1) % n] * scale;
                float edgeLen = Vector2.Distance(p0, p1);
                if (edgeLen < 0.25f) continue;

                int steps = Mathf.Max(2, Mathf.CeilToInt(edgeLen / 0.5f));
                var samples = new List<Vector3>(steps + 1);
                for (int k = 0; k <= steps; k++)
                {
                    Vector2 uv = Vector2.Lerp(p0, p1, (float)k / steps);
                    Vector3 dir = (centerDir * sphereRadius + e1 * uv.x + e2 * uv.y).normalized;
                    TrySurfacePoint(world, worldCentre, sphereRadius, dir, out Vector3 worldPos, out bool onStructure);
                    if (!onStructure)
                    {
                        samples.Add(worldPos);
                    }
                }

                if (samples.Count >= 2)
                {
                    Vector3 s = samples[0];
                    Vector3 e = samples[samples.Count - 1];
                    Vector3 d = e - s;
                    float len = d.magnitude;
                    if (len > 0.2f)
                    {
                        lanes.Add(new SweepLane
                        {
                            StartPos = s,
                            EndPos = e,
                            LaneDir = d / len,
                            Length = len,
                            Samples = samples
                        });
                    }
                }
            }

            return lanes;
        }

        public bool TrimLaneToDirtySegment(MoonWorld world, SweepLane lane, out Vector3 dirtyStart, out Vector3 dirtyEnd)
        {
            dirtyStart = Vector3.zero;
            dirtyEnd = Vector3.zero;
            if (lane == null || lane.Samples == null || lane.Samples.Count < 2) return false;
            if (world == null)
            {
                dirtyStart = lane.StartPos;
                dirtyEnd = lane.EndPos;
                return true;
            }

            int firstDirty = -1;
            int lastDirty = -1;
            for (int i = 0; i < lane.Samples.Count; i++)
            {
                float visH = 0f;
                try { visH = world.VisibleDustHeight(lane.Samples[i]); } catch { visH = 0f; }
                if (visH > 0.003f)
                {
                    if (firstDirty < 0) firstDirty = i;
                    lastDirty = i;
                }
            }

            if (firstDirty < 0) return false;

            dirtyStart = lane.Samples[firstDirty];
            dirtyEnd = lane.Samples[lastDirty];
            if (Vector3.Distance(dirtyStart, dirtyEnd) < 0.25f)
            {
                int i0 = Mathf.Max(0, firstDirty - 1);
                int i1 = Mathf.Min(lane.Samples.Count - 1, lastDirty + 1);
                dirtyStart = lane.Samples[i0];
                dirtyEnd = lane.Samples[i1];
            }
            return true;
        }

        private static bool RowSpan(List<Vector2> poly, float v, out float u0, out float u1)
        {
            u0 = float.MaxValue;
            u1 = float.MinValue;
            int hits = 0;
            int n = poly.Count;
            for (int i = 0; i < n; i++)
            {
                Vector2 a = poly[i];
                Vector2 b = poly[(i + 1) % n];
                if ((a.y <= v && b.y > v) || (b.y <= v && a.y > v))
                {
                    float u = a.x + (v - a.y) * (b.x - a.x) / (b.y - a.y);
                    if (u < u0) u0 = u;
                    if (u > u1) u1 = u;
                    hits++;
                }
            }
            return hits >= 2 && u1 > u0;
        }

        private static bool TrySurfacePoint(MoonWorld world, Vector3 worldCentre, float sphereRadius, Vector3 unitDir, out Vector3 worldPos, out bool onStructure)
        {
            onStructure = false;
            if (world != null)
            {
                try
                {
                    Vector3 surf = world.SurfaceAt(unitDir, out _, out onStructure);
                    if (surf.sqrMagnitude > 1f)
                    {
                        float distFromCentre = Vector3.Distance(surf, worldCentre);
                        if (distFromCentre > sphereRadius * 0.5f && distFromCentre < sphereRadius * 1.5f)
                        {
                            worldPos = surf;
                            return true;
                        }
                    }
                }
                catch { }
            }
            worldPos = worldCentre + unitDir * sphereRadius;
            return false;
        }

        private static List<Vector2> BuildPolygon2D(
            MoonRegions regions,
            int regionId,
            Vector3 centerDir,
            float sphereRadius,
            out Vector3 e1,
            out Vector3 e2)
        {
            e1 = Vector3.right;
            e2 = Vector3.forward;
            var corners = regions.Corners(regionId);
            if (corners == null || corners.Length < 3) return null;

            BuildTangentBasis(centerDir, out e1, out e2);
            var verts = new List<Vector2>(corners.Length);
            for (int i = 0; i < corners.Length; i++)
            {
                Vector3 cDir = corners[i].normalized;
                Vector3 offset = (cDir - centerDir * Vector3.Dot(cDir, centerDir)) * sphereRadius;
                verts.Add(new Vector2(Vector3.Dot(offset, e1), Vector3.Dot(offset, e2)));
            }
            verts.Sort((a, b) => Mathf.Atan2(a.y, a.x).CompareTo(Mathf.Atan2(b.y, b.x)));
            return verts;
        }

        private static bool IsInsideConvexPolygon(List<Vector2> verts, Vector2 p)
        {
            int n = verts.Count;
            bool hasPos = false;
            bool hasNeg = false;
            for (int i = 0; i < n; i++)
            {
                Vector2 a = verts[i];
                Vector2 b = verts[(i + 1) % n];
                float cross = (b.x - a.x) * (p.y - a.y) - (b.y - a.y) * (p.x - a.x);
                if (cross > 1e-4f) hasPos = true;
                else if (cross < -1e-4f) hasNeg = true;
                if (hasPos && hasNeg) return false;
            }
            return true;
        }

        private static void AddWaypoint(
            List<SweepWaypoint> waypoints,
            MoonWorld world,
            Vector3 worldCentre,
            float sphereRadius,
            Vector3 centerDir,
            Vector3 e1,
            Vector3 e2,
            Vector2 uv,
            int ringIdx)
        {
            Vector3 dir = (centerDir * sphereRadius + e1 * uv.x + e2 * uv.y).normalized;
            Vector3 pos = SurfacePoint(world, worldCentre, sphereRadius, dir);
            waypoints.Add(new SweepWaypoint { WorldPos = pos, Dir = dir, RingIndex = ringIdx });
        }

        private static Vector3 SurfacePoint(MoonWorld world, Vector3 worldCentre, float sphereRadius, Vector3 unitDir)
        {
            if (world != null)
            {
                try
                {
                    Vector3 surf = world.SurfaceAt(unitDir, out _, out _);
                    if (surf.sqrMagnitude > 1f)
                    {
                        float distFromCentre = Vector3.Distance(surf, worldCentre);
                        if (distFromCentre > sphereRadius * 0.5f && distFromCentre < sphereRadius * 1.5f)
                        {
                            return surf;
                        }
                    }
                }
                catch { }
            }
            return worldCentre + unitDir * sphereRadius;
        }

        private static void BuildTangentBasis(Vector3 up, out Vector3 e1, out Vector3 e2)
        {
            Vector3 refAxis = Mathf.Abs(Vector3.Dot(up, Vector3.up)) < 0.9f ? Vector3.up : Vector3.right;
            e1 = Vector3.Cross(refAxis, up).normalized;
            e2 = Vector3.Cross(up, e1).normalized;
        }

        public List<SweepLane> BuildAdaptiveRunsForRegion(
            MoonWorld world,
            Vector3 worldCentre,
            float sphereRadius,
            int regionId,
            float coreBrushWidth,
            Vector3 playerPos,
            out int bestAngleDeg,
            out int dirtyPointCount,
            bool skipRowTurn = false)
        {
            bestAngleDeg = 0;
            dirtyPointCount = 0;
            var result = new List<SweepLane>();
            var regions = world != null ? world.Regions : null;
            if (regions == null || regionId < 0 || regionId >= regions.Count)
            {
                return result;
            }

            Vector3 centerDir = regions.Centers[regionId].normalized;
            var verts = BuildPolygon2D(regions, regionId, centerDir, sphereRadius, out Vector3 e1, out Vector3 e2);
            if (verts == null || verts.Count < 3)
            {
                return result;
            }

            float minX = float.MaxValue, maxX = float.MinValue;
            float minY = float.MaxValue, maxY = float.MinValue;
            for (int i = 0; i < verts.Count; i++)
            {
                if (verts[i].x < minX) minX = verts[i].x;
                if (verts[i].x > maxX) maxX = verts[i].x;
                if (verts[i].y < minY) minY = verts[i].y;
                if (verts[i].y > maxY) maxY = verts[i].y;
            }

            // 1. Fast coarse probe to detect remaining dust shape & principal axis without Moire aliasing
            const float coarseStep = 1.1f;
            var coarseDirty = new List<Vector2>();
            for (float v = minY + coarseStep * 0.5f; v <= maxY; v += coarseStep)
            {
                for (float u = minX + coarseStep * 0.5f; u <= maxX; u += coarseStep)
                {
                    Vector2 uv = new Vector2(u, v);
                    if (!IsInsideConvexPolygon(verts, uv)) continue;

                    Vector3 dir = (centerDir * sphereRadius + e1 * u + e2 * v).normalized;
                    TrySurfacePoint(world, worldCentre, sphereRadius, dir, out Vector3 worldPos, out bool onStructure);
                    if (onStructure) continue;

                    bool isDirty = false;
                    if (world != null)
                    {
                        try { isDirty = world.VisibleDustHeight(worldPos) > 0.003f; }
                        catch { try { isDirty = world.RegionRemainingAt(regionId, dir) > 0.03f; } catch { isDirty = true; } }
                    }
                    if (isDirty) coarseDirty.Add(uv);
                }
            }

            if (coarseDirty.Count > 0)
            {
                Vector2 mean = Vector2.zero;
                for (int i = 0; i < coarseDirty.Count; i++) mean += coarseDirty[i];
                mean /= coarseDirty.Count;

                float sxx = 0f, syy = 0f, sxy = 0f;
                for (int i = 0; i < coarseDirty.Count; i++)
                {
                    float dx = coarseDirty[i].x - mean.x;
                    float dy = coarseDirty[i].y - mean.y;
                    sxx += dx * dx;
                    syy += dy * dy;
                    sxy += dx * dy;
                }

                float principalDeg = 0.5f * Mathf.Atan2(2f * sxy, sxx - syy) * Mathf.Rad2Deg;
                while (principalDeg < 0f) principalDeg += 180f;
                while (principalDeg >= 180f) principalDeg -= 180f;

                int[] candidateAngles = { 0, 60, 120 };
                float bestDiff = float.MaxValue;
                for (int a = 0; a < candidateAngles.Length; a++)
                {
                    float diff = Mathf.Abs(principalDeg - candidateAngles[a]);
                    diff = Mathf.Min(diff, 180f - diff);
                    if (diff < bestDiff)
                    {
                        bestDiff = diff;
                        bestAngleDeg = candidateAngles[a];
                    }
                }
            }

            // 2. Sample directly along exact rotated rows of bestAngleDeg (zero Moire aliasing)
            float rad = bestAngleDeg * Mathf.Deg2Rad;
            float cosA = Mathf.Cos(rad);
            float sinA = Mathf.Sin(rad);

            var rotVerts = new List<Vector2>(verts.Count);
            float minRv = float.MaxValue, maxRv = float.MinValue;
            for (int i = 0; i < verts.Count; i++)
            {
                Vector2 p = verts[i];
                float ru = p.x * cosA + p.y * sinA;
                float rv = -p.x * sinA + p.y * cosA;
                rotVerts.Add(new Vector2(ru, rv));
                if (rv < minRv) minRv = rv;
                if (rv > maxRv) maxRv = rv;
            }

            float rowStep = Mathf.Clamp(coreBrushWidth * 0.90f, 0.25f, 4.0f);
            float colStep = Mathf.Clamp(coreBrushWidth * 0.65f, 0.35f, 0.75f);

            var rowRuns = new List<(SweepLane lane, int rowIdx)>();
            int rowIdx = 0;

            for (float rv = minRv + rowStep * 0.5f; rv <= maxRv; rv += rowStep, rowIdx++)
            {
                if (!RowSpan(rotVerts, rv, out float ru0, out float ru1)) continue;
                float span = ru1 - ru0;
                if (span < 0.3f) continue;

                int steps = Mathf.Max(2, Mathf.CeilToInt(span / colStep));
                var currentSamples = new List<Vector3>();
                float lastDirtyRu = float.MinValue;
                float runStartRu = 0f;

                void FlushRun()
                {
                    if (currentSamples.Count >= 2 && lastDirtyRu - runStartRu >= 1.0f)
                    {
                        Vector3 startPos = currentSamples[0];
                        Vector3 endPos = currentSamples[currentSamples.Count - 1];
                        Vector3 diff = endPos - startPos;
                        float worldLen = diff.magnitude;
                        if (worldLen >= 1.0f)
                        {
                            rowRuns.Add((new SweepLane
                            {
                                StartPos = startPos,
                                EndPos = endPos,
                                LaneDir = diff / worldLen,
                                Length = worldLen,
                                Samples = new List<Vector3>(currentSamples)
                            }, rowIdx));
                        }
                    }
                    currentSamples.Clear();
                }

                for (int k = 0; k <= steps; k++)
                {
                    float ru = Mathf.Lerp(ru0, ru1, (float)k / steps);
                    float u = ru * cosA - rv * sinA;
                    float v = ru * sinA + rv * cosA;

                    Vector3 dir = (centerDir * sphereRadius + e1 * u + e2 * v).normalized;
                    TrySurfacePoint(world, worldCentre, sphereRadius, dir, out Vector3 worldPos, out bool onStructure);
                    if (onStructure)
                    {
                        FlushRun();
                        continue;
                    }

                    bool isDirty = false;
                    if (world != null)
                    {
                        try { isDirty = world.VisibleDustHeight(worldPos) > 0.003f; }
                        catch { try { isDirty = world.RegionRemainingAt(regionId, dir) > 0.03f; } catch { isDirty = true; } }
                    }

                    if (!isDirty) continue;

                    dirtyPointCount++;
                    if (currentSamples.Count == 0)
                    {
                        runStartRu = ru;
                        lastDirtyRu = ru;
                        currentSamples.Add(worldPos);
                    }
                    else if (ru - lastDirtyRu > 2.0f)
                    {
                        FlushRun();
                        runStartRu = ru;
                        lastDirtyRu = ru;
                        currentSamples.Add(worldPos);
                    }
                    else
                    {
                        lastDirtyRu = ru;
                        currentSamples.Add(worldPos);
                    }
                }

                FlushRun();
            }

            if (rowRuns.Count == 0)
            {
                return result;
            }

            // 3. Edge-first monotonic row sweeping (True Even/Odd tractor pass for vehicles, row-by-row for foot)
            var rowsDict = new SortedDictionary<int, List<SweepLane>>();
            for (int i = 0; i < rowRuns.Count; i++)
            {
                int rIdx = rowRuns[i].rowIdx;
                if (!rowsDict.TryGetValue(rIdx, out var list))
                {
                    list = new List<SweepLane>();
                    rowsDict[rIdx] = list;
                }
                list.Add(rowRuns[i].lane);
            }

            var orderedRowKeys = new List<int>(rowsDict.Keys);
            if (orderedRowKeys.Count == 0)
            {
                return result;
            }

            int firstKey = orderedRowKeys[0];
            int lastKey = orderedRowKeys[orderedRowKeys.Count - 1];
            float minEdgeDist = float.MaxValue;
            float maxEdgeDist = float.MaxValue;
            foreach (var l in rowsDict[firstKey])
            {
                minEdgeDist = Mathf.Min(minEdgeDist, Mathf.Min(Vector3.Distance(playerPos, l.StartPos), Vector3.Distance(playerPos, l.EndPos)));
            }
            foreach (var l in rowsDict[lastKey])
            {
                maxEdgeDist = Mathf.Min(maxEdgeDist, Mathf.Min(Vector3.Distance(playerPos, l.StartPos), Vector3.Distance(playerPos, l.EndPos)));
            }

            bool startFromMin = minEdgeDist <= maxEdgeDist;
            if (!startFromMin)
            {
                orderedRowKeys.Reverse();
            }

            var finalRowSequence = new List<int>(orderedRowKeys.Count);
            if (skipRowTurn && orderedRowKeys.Count >= 4)
            {
                // Pass 1: Nearest outer edge -> opposite edge on even indices (Δrow = 2)
                for (int i = 0; i < orderedRowKeys.Count; i += 2)
                {
                    finalRowSequence.Add(orderedRowKeys[i]);
                }
                // Pass 2: Opposite edge -> back toward start edge on odd indices (Δrow = 2)
                int lastOdd = (orderedRowKeys.Count - 1);
                if (lastOdd % 2 == 0) lastOdd--;
                for (int i = lastOdd; i >= 1; i -= 2)
                {
                    finalRowSequence.Add(orderedRowKeys[i]);
                }
            }
            else
            {
                finalRowSequence.AddRange(orderedRowKeys);
            }

            Vector3 curPos = playerPos;
            for (int r = 0; r < finalRowSequence.Count; r++)
            {
                var rowList = new List<SweepLane>(rowsDict[finalRowSequence[r]]);
                while (rowList.Count > 0)
                {
                    int bestIdx = 0;
                    float bestDist = float.MaxValue;
                    bool reverseBest = false;

                    for (int i = 0; i < rowList.Count; i++)
                    {
                        var lane = rowList[i];
                        float dStart = Vector3.Distance(curPos, lane.StartPos);
                        float dEnd = Vector3.Distance(curPos, lane.EndPos);
                        if (dStart < bestDist)
                        {
                            bestDist = dStart;
                            bestIdx = i;
                            reverseBest = false;
                        }
                        if (dEnd < bestDist)
                        {
                            bestDist = dEnd;
                            bestIdx = i;
                            reverseBest = true;
                        }
                    }

                    var chosen = rowList[bestIdx];
                    rowList.RemoveAt(bestIdx);

                    if (reverseBest)
                    {
                        chosen.Samples.Reverse();
                        Vector3 tmp = chosen.StartPos;
                        chosen.StartPos = chosen.EndPos;
                        chosen.EndPos = tmp;
                        chosen.LaneDir = -chosen.LaneDir;
                    }

                    result.Add(chosen);
                    curPos = chosen.EndPos;
                }
            }

            return result;
        }

        public List<SweepLane> BuildAdaptiveRunsForCluster(
            MoonWorld world,
            Vector3 worldCentre,
            float sphereRadius,
            List<int> clusterIds,
            float coreBrushWidth,
            Vector3 playerPos,
            out int bestAngleDeg,
            out int dirtyPointCount,
            int skipStep = 2,
            int forcedAngleDeg = -1,
            float rowPhaseOffset = 0f,
            float gapBridgeMeters = 7.0f,
            float overshootMeters = 3.0f)
        {
            bestAngleDeg = 0;
            dirtyPointCount = 0;
            var result = new List<SweepLane>();
            var regions = world != null ? world.Regions : null;
            if (regions == null || clusterIds == null || clusterIds.Count == 0)
            {
                return result;
            }

            Vector3 sumDir = Vector3.zero;
            var clusterSet = new HashSet<int>();
            for (int i = 0; i < clusterIds.Count; i++)
            {
                int rid = clusterIds[i];
                if (rid < 0 || rid >= regions.Count) continue;
                if (clusterSet.Add(rid))
                {
                    sumDir += regions.Centers[rid].normalized;
                }
            }
            if (clusterSet.Count == 0 || sumDir.sqrMagnitude < 0.0001f)
            {
                return result;
            }

            Vector3 clusterCenterDir = sumDir.normalized;
            BuildTangentBasis(clusterCenterDir, out Vector3 e1, out Vector3 e2);

            var polyList = new List<List<Vector2>>(clusterSet.Count);
            float minU = float.MaxValue, maxU = float.MinValue;
            float minV = float.MaxValue, maxV = float.MinValue;

            foreach (int rid in clusterSet)
            {
                var corners = regions.Corners(rid);
                if (corners == null || corners.Length < 3) continue;

                var verts = new List<Vector2>(corners.Length);
                Vector2 polyMean = Vector2.zero;
                for (int i = 0; i < corners.Length; i++)
                {
                    Vector3 cDir = corners[i].normalized;
                    Vector3 offset = (cDir - clusterCenterDir * Vector3.Dot(cDir, clusterCenterDir)) * sphereRadius;
                    Vector2 uv = new Vector2(Vector3.Dot(offset, e1), Vector3.Dot(offset, e2));
                    verts.Add(uv);
                    polyMean += uv;
                    if (uv.x < minU) minU = uv.x;
                    if (uv.x > maxU) maxU = uv.x;
                    if (uv.y < minV) minV = uv.y;
                    if (uv.y > maxV) maxV = uv.y;
                }
                polyMean /= verts.Count;
                verts.Sort((a, b) => Mathf.Atan2(a.y - polyMean.y, a.x - polyMean.x)
                    .CompareTo(Mathf.Atan2(b.y - polyMean.y, b.x - polyMean.x)));
                polyList.Add(verts);
            }

            if (polyList.Count == 0)
            {
                return result;
            }

            // 1. Coarse probe across cluster union to detect dominant dust axis (unless forcedAngleDeg is set)
            if (forcedAngleDeg >= 0)
            {
                bestAngleDeg = ((forcedAngleDeg % 180) + 180) % 180;
            }
            else
            {
                const float coarseStep = 1.5f;
                var coarseDirty = new List<Vector2>();
                for (float v = minV + coarseStep * 0.5f; v <= maxV; v += coarseStep)
                {
                    for (float u = minU + coarseStep * 0.5f; u <= maxU; u += coarseStep)
                    {
                        Vector2 uv = new Vector2(u, v);
                        bool insideAny = false;
                        for (int p = 0; p < polyList.Count; p++)
                        {
                            if (IsInsideConvexPolygon(polyList[p], uv))
                            {
                                insideAny = true;
                                break;
                            }
                        }
                        if (!insideAny) continue;

                        Vector3 dir = (clusterCenterDir * sphereRadius + e1 * u + e2 * v).normalized;
                        int hitRid = regions.Find(dir);
                        if (!clusterSet.Contains(hitRid)) continue;

                        TrySurfacePoint(world, worldCentre, sphereRadius, dir, out Vector3 worldPos, out bool onStructure);
                        if (onStructure) continue;

                        bool isDirty = false;
                        if (world != null)
                        {
                            try { isDirty = world.VisibleDustHeight(worldPos) > 0.003f; }
                            catch { try { isDirty = world.RegionRemainingAt(hitRid, dir) > 0.03f; } catch { isDirty = true; } }
                        }
                        if (isDirty) coarseDirty.Add(uv);
                    }
                }

                if (coarseDirty.Count > 0)
                {
                    Vector2 mean = Vector2.zero;
                    for (int i = 0; i < coarseDirty.Count; i++) mean += coarseDirty[i];
                    mean /= coarseDirty.Count;

                    float sxx = 0f, syy = 0f, sxy = 0f;
                    for (int i = 0; i < coarseDirty.Count; i++)
                    {
                        float dx = coarseDirty[i].x - mean.x;
                        float dy = coarseDirty[i].y - mean.y;
                        sxx += dx * dx;
                        syy += dy * dy;
                        sxy += dx * dy;
                    }

                    float principalDeg = 0.5f * Mathf.Atan2(2f * sxy, sxx - syy) * Mathf.Rad2Deg;
                    while (principalDeg < 0f) principalDeg += 180f;
                    while (principalDeg >= 180f) principalDeg -= 180f;

                    int[] candidateAngles = { 0, 60, 120 };
                    float bestDiff = float.MaxValue;
                    for (int a = 0; a < candidateAngles.Length; a++)
                    {
                        float diff = Mathf.Abs(principalDeg - candidateAngles[a]);
                        diff = Mathf.Min(diff, 180f - diff);
                        if (diff < bestDiff)
                        {
                            bestDiff = diff;
                            bestAngleDeg = candidateAngles[a];
                        }
                    }
                }
            }

            // 2. Rotate all hex polygons by bestAngleDeg and sample long continuous cluster rows
            float rad = bestAngleDeg * Mathf.Deg2Rad;
            float cosA = Mathf.Cos(rad);
            float sinA = Mathf.Sin(rad);

            var rotPolys = new List<List<Vector2>>(polyList.Count);
            float minRv = float.MaxValue, maxRv = float.MinValue;
            for (int p = 0; p < polyList.Count; p++)
            {
                var src = polyList[p];
                var rot = new List<Vector2>(src.Count);
                for (int i = 0; i < src.Count; i++)
                {
                    Vector2 pt = src[i];
                    float ru = pt.x * cosA + pt.y * sinA;
                    float rv = -pt.x * sinA + pt.y * cosA;
                    rot.Add(new Vector2(ru, rv));
                    if (rv < minRv) minRv = rv;
                    if (rv > maxRv) maxRv = rv;
                }
                rotPolys.Add(rot);
            }

            float rowStep = Mathf.Clamp(coreBrushWidth * 0.90f, 0.25f, 4.0f);
            float colStep = Mathf.Clamp(coreBrushWidth * 0.60f, 0.45f, 1.0f);

            var rowRuns = new List<(SweepLane lane, int rowIdx)>();
            int rowIdx = 0;

            for (float rv = minRv + rowStep * (0.5f + rowPhaseOffset); rv <= maxRv; rv += rowStep, rowIdx++)
            {
                bool anyHit = false;
                float rowRu0 = float.MaxValue;
                float rowRu1 = float.MinValue;
                for (int p = 0; p < rotPolys.Count; p++)
                {
                    if (RowSpan(rotPolys[p], rv, out float pu0, out float pu1))
                    {
                        anyHit = true;
                        if (pu0 < rowRu0) rowRu0 = pu0;
                        if (pu1 > rowRu1) rowRu1 = pu1;
                    }
                }
                if (!anyHit) continue;
                float span = rowRu1 - rowRu0;
                if (span < 0.3f) continue;

                int steps = Mathf.Max(2, Mathf.CeilToInt(span / colStep));
                var currentSamples = new List<Vector3>();
                float lastDirtyRu = float.MinValue;
                float runStartRu = 0f;

                void FlushRun()
                {
                    if (currentSamples.Count >= 1)
                    {
                        float extStartRu = Mathf.Max(rowRu0, runStartRu - overshootMeters);
                        float extEndRu = Mathf.Min(rowRu1, lastDirtyRu + overshootMeters);
                        if (extEndRu - extStartRu >= 1.5f)
                        {
                            Vector3 SampleAtRu(float targetRu, Vector3 fallback)
                            {
                                float su = targetRu * cosA - rv * sinA;
                                float sv = targetRu * sinA + rv * cosA;
                                Vector3 sDir = (clusterCenterDir * sphereRadius + e1 * su + e2 * sv).normalized;
                                if (!clusterSet.Contains(regions.Find(sDir))) return fallback;
                                TrySurfacePoint(world, worldCentre, sphereRadius, sDir, out Vector3 sPos, out bool onStruct);
                                return onStruct ? fallback : sPos;
                            }

                            Vector3 startPos = SampleAtRu(extStartRu, currentSamples[0]);
                            Vector3 endPos = SampleAtRu(extEndRu, currentSamples[currentSamples.Count - 1]);
                            Vector3 diff = endPos - startPos;
                            float worldLen = diff.magnitude;
                            if (worldLen >= 1.5f)
                            {
                                var samples = new List<Vector3>(currentSamples.Count + 2);
                                if (Vector3.Distance(startPos, currentSamples[0]) > 0.2f)
                                    samples.Add(startPos);
                                samples.AddRange(currentSamples);
                                if (Vector3.Distance(endPos, currentSamples[currentSamples.Count - 1]) > 0.2f)
                                    samples.Add(endPos);

                                rowRuns.Add((new SweepLane
                                {
                                    StartPos = startPos,
                                    EndPos = endPos,
                                    LaneDir = diff / worldLen,
                                    Length = worldLen,
                                    Samples = samples
                                }, rowIdx));
                            }
                        }
                    }
                    currentSamples.Clear();
                }

                for (int k = 0; k <= steps; k++)
                {
                    float ru = Mathf.Lerp(rowRu0, rowRu1, (float)k / steps);
                    float u = ru * cosA - rv * sinA;
                    float v = ru * sinA + rv * cosA;

                    Vector3 dir = (clusterCenterDir * sphereRadius + e1 * u + e2 * v).normalized;
                    int hitRid = regions.Find(dir);
                    if (!clusterSet.Contains(hitRid))
                    {
                        FlushRun();
                        continue;
                    }

                    TrySurfacePoint(world, worldCentre, sphereRadius, dir, out Vector3 worldPos, out bool onStructure);
                    if (onStructure)
                    {
                        FlushRun();
                        continue;
                    }

                    bool isDirty = false;
                    if (world != null)
                    {
                        try { isDirty = world.VisibleDustHeight(worldPos) > 0.003f; }
                        catch { try { isDirty = world.RegionRemainingAt(hitRid, dir) > 0.03f; } catch { isDirty = true; } }
                    }

                    if (!isDirty) continue;

                    dirtyPointCount++;
                    if (currentSamples.Count == 0)
                    {
                        runStartRu = ru;
                        lastDirtyRu = ru;
                        currentSamples.Add(worldPos);
                    }
                    else if (ru - lastDirtyRu > gapBridgeMeters)
                    {
                        FlushRun();
                        runStartRu = ru;
                        lastDirtyRu = ru;
                        currentSamples.Add(worldPos);
                    }
                    else
                    {
                        lastDirtyRu = ru;
                        currentSamples.Add(worldPos);
                    }
                }

                FlushRun();
            }

            if (rowRuns.Count == 0)
            {
                return result;
            }

            // 3. Turn-radius-matched multi-pass row sequence starting from nearest outer edge
            var rowsDict = new SortedDictionary<int, List<SweepLane>>();
            for (int i = 0; i < rowRuns.Count; i++)
            {
                int rIdx = rowRuns[i].rowIdx;
                if (!rowsDict.TryGetValue(rIdx, out var list))
                {
                    list = new List<SweepLane>();
                    rowsDict[rIdx] = list;
                }
                list.Add(rowRuns[i].lane);
            }

            var orderedRowKeys = new List<int>(rowsDict.Keys);
            if (orderedRowKeys.Count == 0)
            {
                return result;
            }

            int firstKey = orderedRowKeys[0];
            int lastKey = orderedRowKeys[orderedRowKeys.Count - 1];
            float minEdgeDist = float.MaxValue;
            float maxEdgeDist = float.MaxValue;
            foreach (var l in rowsDict[firstKey])
            {
                minEdgeDist = Mathf.Min(minEdgeDist, Mathf.Min(Vector3.Distance(playerPos, l.StartPos), Vector3.Distance(playerPos, l.EndPos)));
            }
            foreach (var l in rowsDict[lastKey])
            {
                maxEdgeDist = Mathf.Min(maxEdgeDist, Mathf.Min(Vector3.Distance(playerPos, l.StartPos), Vector3.Distance(playerPos, l.EndPos)));
            }

            if (maxEdgeDist < minEdgeDist)
            {
                orderedRowKeys.Reverse();
            }

            int stride = Mathf.Clamp(skipStep, 1, Mathf.Max(1, orderedRowKeys.Count / 2));
            var finalRowSequence = new List<int>(orderedRowKeys.Count);
            for (int pass = 0; pass < stride; pass++)
            {
                if (pass >= orderedRowKeys.Count) break;
                if (pass % 2 == 0)
                {
                    for (int i = pass; i < orderedRowKeys.Count; i += stride)
                    {
                        finalRowSequence.Add(orderedRowKeys[i]);
                    }
                }
                else
                {
                    int lastIdx = pass + ((orderedRowKeys.Count - 1 - pass) / stride) * stride;
                    for (int i = lastIdx; i >= pass; i -= stride)
                    {
                        finalRowSequence.Add(orderedRowKeys[i]);
                    }
                }
            }

            Vector3 curPos = playerPos;
            for (int r = 0; r < finalRowSequence.Count; r++)
            {
                var rowList = new List<SweepLane>(rowsDict[finalRowSequence[r]]);
                while (rowList.Count > 0)
                {
                    int bestIdx = 0;
                    float bestDist = float.MaxValue;
                    bool reverseBest = false;

                    for (int i = 0; i < rowList.Count; i++)
                    {
                        var lane = rowList[i];
                        float dStart = Vector3.Distance(curPos, lane.StartPos);
                        float dEnd = Vector3.Distance(curPos, lane.EndPos);
                        if (dStart < bestDist)
                        {
                            bestDist = dStart;
                            bestIdx = i;
                            reverseBest = false;
                        }
                        if (dEnd < bestDist)
                        {
                            bestDist = dEnd;
                            bestIdx = i;
                            reverseBest = true;
                        }
                    }

                    var chosen = rowList[bestIdx];
                    rowList.RemoveAt(bestIdx);

                    if (reverseBest)
                    {
                        chosen.Samples.Reverse();
                        Vector3 tmp = chosen.StartPos;
                        chosen.StartPos = chosen.EndPos;
                        chosen.EndPos = tmp;
                        chosen.LaneDir = -chosen.LaneDir;
                    }

                    result.Add(chosen);
                    curPos = chosen.EndPos;
                }
            }

            return result;
        }

        public List<HexDustCell> BuildFineDirtyGridForCluster(
            MoonWorld world,
            Vector3 worldCentre,
            float sphereRadius,
            List<int> clusterIds,
            float coreBrushWidth,
            int passIndex,
            float maxStep = 0.40f)
        {
            var combined = new List<HexDustCell>();
            if (world == null || clusterIds == null) return combined;

            for (int i = 0; i < clusterIds.Count; i++)
            {
                int rid = clusterIds[i];
                if (rid < 0) continue;
                try { if (world.IsRegionComplete(rid)) continue; } catch { }
                var sub = BuildFineDirtyGrid(world, worldCentre, sphereRadius, rid, coreBrushWidth, passIndex, maxStep);
                if (sub != null && sub.Count > 0)
                {
                    combined.AddRange(sub);
                }
            }
            return combined;
        }

        public List<HexDustCell> BuildFineDirtyGrid(
            MoonWorld world,
            Vector3 worldCentre,
            float sphereRadius,
            int regionId,
            float coreBrushWidth,
            int passIndex,
            float maxStep = 0.40f)
        {
            var dirty = new List<HexDustCell>();
            var regions = world != null ? world.Regions : null;
            if (regions == null || regionId < 0 || regionId >= regions.Count)
            {
                return dirty;
            }

            Vector3 centerDir = regions.Centers[regionId].normalized;
            var verts = BuildPolygon2D(regions, regionId, centerDir, sphereRadius, out Vector3 e1, out Vector3 e2);
            if (verts == null || verts.Count < 3)
            {
                return dirty;
            }

            float minX = float.MaxValue, maxX = float.MinValue;
            float minY = float.MaxValue, maxY = float.MinValue;
            for (int i = 0; i < verts.Count; i++)
            {
                if (verts[i].x < minX) minX = verts[i].x;
                if (verts[i].x > maxX) maxX = verts[i].x;
                if (verts[i].y < minY) minY = verts[i].y;
                if (verts[i].y > maxY) maxY = verts[i].y;
            }

            float step = Mathf.Clamp(coreBrushWidth * 0.38f, 0.22f, maxStep);
            float offset = (passIndex % 2) == 1 ? step * 0.5f : 0f;

            void TryAddSample(Vector2 uv)
            {
                Vector3 dir = (centerDir * sphereRadius + e1 * uv.x + e2 * uv.y).normalized;
                TrySurfacePoint(world, worldCentre, sphereRadius, dir, out Vector3 worldPos, out bool onStructure);
                if (onStructure) return;

                bool isDirty = false;
                if (world != null)
                {
                    try { isDirty = world.VisibleDustHeight(worldPos) > 0.001f; } catch { }
                    if (!isDirty)
                    {
                        try { isDirty = world.RegionRemainingAt(regionId, dir) > 0.02f; } catch { }
                    }
                }

                if (isDirty)
                {
                    dirty.Add(new HexDustCell
                    {
                        WorldPos = worldPos,
                        Dir = dir,
                        Visited = false,
                        Blocked = false
                    });
                }
            }

            for (float v = minY + step * 0.25f + offset; v <= maxY; v += step)
            {
                for (float u = minX + step * 0.25f + offset; u <= maxX; u += step)
                {
                    Vector2 uv = new Vector2(u, v);
                    if (!IsInsideConvexPolygon(verts, uv)) continue;
                    TryAddSample(uv);
                }
            }

            // Sample along all 6 perimeter edges (inset 0.08m toward hex center) to catch thin edge slivers
            int edgeCount = verts.Count;
            for (int i = 0; i < edgeCount; i++)
            {
                Vector2 a = verts[i];
                Vector2 b = verts[(i + 1) % edgeCount];
                Vector2 mid = (a + b) * 0.5f;
                Vector2 inward = mid.sqrMagnitude > 1e-4f ? (-mid.normalized * 0.08f) : Vector2.zero;
                float edgeLen = Vector2.Distance(a, b);
                int edgeSteps = Mathf.Max(2, Mathf.CeilToInt(edgeLen / 0.35f));
                for (int k = 0; k <= edgeSteps; k++)
                {
                    Vector2 uv = Vector2.Lerp(a, b, (float)k / edgeSteps) + inward;
                    TryAddSample(uv);
                }
            }

            return dirty;
        }
    }
}
