using System;
using System.Collections.Generic;
using BepInEx.Logging;
using Il2CppInterop.Runtime;
using MoonCleaners;
using UnityEngine;

namespace MoonAutoSweep
{
    public struct ToolMetrics
    {
        public string ToolName;
        public float EffectiveWidth;
        public float DefWidth;
        public float BrushWidth;
        public float ReticleWidth;
        public float WidthMult;
        public float EffectiveDepth;
        public float DefDepth;
        public float BrushDepth;
        public float ReticleDepth;
        public float DepthMult;
        public float EdgeWidth;
        public float CoreWidth;
        public bool ClearInOnePass;
        public float RemovalRate;
        public float Reach;
    }

    public sealed class SweepController
    {
        private enum SweepMode { Lanes, AimCleanup }

        private static bool _loggedPropertyFallback;
        private static bool _savedRotLockKnown;
        private static bool _savedRotLock;
        private static float _savedSweepAngle;
        private static readonly float[] AvoidAngles = { 30f, -30f, 60f, -60f, 90f, -90f, 120f, -120f, 150f, -150f, 180f };
        private static readonly float[] StuckTurnAngles = { 90f, -90f, 120f, -120f, 150f, -150f, 180f };

        private readonly HexPlanner _planner;
        private readonly ManualLogSource _log;

        private readonly HashSet<int> _finishedRegions = new HashSet<int>();
        private SweepMode _mode = SweepMode.Lanes;

        // Phase 1: Boustrophedon lanes
        private List<SweepLane> _lanes = new List<SweepLane>();
        private int _laneIndex;
        private Vector3 _activeLaneStart;
        private Vector3 _activeLaneEnd;
        private float _laneBestAlong;
        private float _laneBrushSweptTo;
        private float _laneProgressAt;
        private float _approachStartedAt;
        private float _approachBestDist = float.MaxValue;
        private float _approachProgressAt;
        private bool _needAdaptiveReplan;
        private int _fineRescanCount;
        private int _emptyFineRescans;
        private float _nextFineRescanAt;

        // Phase 2: In-reach aim cleanup grid
        private List<HexDustCell> _dustGrid = new List<HexDustCell>();
        private HexDustCell _currentCell;
        private bool _hasVisibleDustData;
        private int _remainingDirtyCount;
        private float _aimSpotStartedAt;
        private Vector3 _lastMoveDir;
        private float _avoidSign = 1f;

        private int _currentRegionId = -1;
        private string _plannedToolName = "unknown";
        private float _plannedBrushWidth = 1.5f;
        private float _plannedCoreWidth = 1.2f;
        private int _baseRingDepth;
        private Vector3 _startAnchorPos;
        private bool _hasStartAnchor;
        private HashSet<int> _beltRegions;
        private float _beltRegionsAt;

        // Terrain-following dynamic aiming
        private float _lookAheadDist = 3.0f;
        private float _pitchBias;
        private float _noTargetTimer;
        private float _currentLockedAngle;

        // Stuck detection & recovery
        private Vector3 _stuckCheckPos;
        private float _stuckCheckAt;
        private float _waypointEnteredAt;
        private float _jumpUntil;
        private float _strafeUntil;
        private float _strafeDir = 1f;
        private Vector3 _detourDir;
        private float _detourUntil;
        private float _detourStartedAt;
        private int _consecutiveStucks;

        // Progress tracking
        private float _nextRegionCheckAt;
        private double _lastObservedKg;
        private double _passCollectedKg;
        private float _bestWaypointDist = float.MaxValue;

        public int CurrentRegionId => _currentRegionId;
        public int RemainingDirtyCount => _remainingDirtyCount;
        public int GridCellCount => _dustGrid.Count;
        public int LaneIndex => _laneIndex;
        public int LaneCount => _lanes.Count;
        public int FinishedCount => _finishedRegions.Count;
        public float PlannedBrushWidth => _plannedBrushWidth;
        public float PlannedCoreWidth => _plannedCoreWidth;
        public string PlannedToolName => _plannedToolName;
        public int BaseRingDepth => _baseRingDepth;
        public float LookAheadDist => _lookAheadDist;
        public float PitchBias => _pitchBias;
        public float LockedAngleDeg => _currentLockedAngle;
        public ToolMetrics LastToolMetrics { get; private set; }
        public string ModeLabel => _mode == SweepMode.Lanes
            ? $"Lanes {Mathf.Min(_laneIndex + 1, Mathf.Max(1, _lanes.Count))}/{_lanes.Count}"
            : $"Cleanup {_remainingDirtyCount}";

        public SweepController(HexPlanner planner, ManualLogSource log)
        {
            _planner = planner;
            _log = log;
        }

        public static void SetTestMode(MoonWalker walker, bool on, ManualLogSource log = null)
        {
            if (walker == null) return;
            try
            {
                walker._TestControlsActive_k__BackingField = on;
            }
            catch (Exception ex)
            {
                if (!_loggedPropertyFallback)
                {
                    _loggedPropertyFallback = true;
                    log?.LogWarning($"_TestControlsActive_k__BackingField failed ({ex.Message}), falling back to 0xA9 offset");
                }
                try
                {
                    var ptr = IL2CPP.Il2CppObjectBaseToPtr(walker);
                    unsafe { *(byte*)((IntPtr)ptr + 0xA9) = on ? (byte)1 : (byte)0; }
                }
                catch { }
            }
        }

        public static void ReleaseControls(MoonWalker walker, MoonBrush brush, ManualLogSource log = null)
        {
            if (walker != null)
            {
                try
                {
                    SetTestMode(walker, false, log);
                    walker.TestMove = Vector2.zero;
                    walker.TestJump = false;
                }
                catch { }
            }
            if (brush != null)
            {
                try
                {
                    brush.TestSweep = false;
                    if (_savedRotLockKnown)
                    {
                        brush.toolRotationLocked = _savedRotLock;
                        brush.lockedSweepAngle = _savedSweepAngle;
                        _savedRotLockKnown = false;
                    }
                }
                catch { }
            }
        }

        private static void LockBrushAngle(MoonBrush brush, float angleDeg = 0f)
        {
            if (brush == null) return;
            try
            {
                if (!_savedRotLockKnown)
                {
                    _savedRotLock = brush.toolRotationLocked;
                    _savedSweepAngle = brush.lockedSweepAngle;
                    _savedRotLockKnown = true;
                }
                brush.toolRotationLocked = true;
                brush.lockedSweepAngle = angleDeg;
            }
            catch { }
        }

        public void SetStartAnchor(Vector3 pos)
        {
            _startAnchorPos = pos;
            _hasStartAnchor = true;
        }

        public void ResetPlan()
        {
            _mode = SweepMode.Lanes;
            _lanes.Clear();
            _laneIndex = 0;
            _dustGrid.Clear();
            _currentCell = null;
            _hasVisibleDustData = false;
            _remainingDirtyCount = 0;
            _lastMoveDir = Vector3.zero;
            _avoidSign = 1f;
            _detourDir = Vector3.zero;
            _detourUntil = 0f;
            _detourStartedAt = 0f;
            _consecutiveStucks = 0;
            _currentRegionId = -1;
            _hasStartAnchor = false;
            _lookAheadDist = 3.0f;
            _pitchBias = 0f;
            _noTargetTimer = 0f;
            _currentLockedAngle = 0f;
            _approachBestDist = float.MaxValue;
            _approachProgressAt = Time.unscaledTime;
            _needAdaptiveReplan = false;
            _fineRescanCount = 0;
            _emptyFineRescans = 0;
            _nextFineRescanAt = 0f;
            ResetStuckState(Vector3.zero);
        }

        public static ToolMetrics ResolveToolMetrics(
            MoonWorld world,
            MoonBrush brush,
            MoonDustInventory inventory)
        {
            var m = new ToolMetrics
            {
                ToolName = "unknown",
                WidthMult = 1f,
                DepthMult = 1f
            };

            float defEdge = 0f;
            float brushEdge = 0f;

            if (brush != null)
            {
                try
                {
                    var def = brush.EquippedDefinition;
                    if (def != null)
                    {
                        if (!string.IsNullOrEmpty(def.displayName)) m.ToolName = def.displayName;
                        else if (!string.IsNullOrEmpty(def.toolId)) m.ToolName = def.toolId;
                        m.DefWidth = def.cleaningWidth;
                        m.DefDepth = def.cleaningDepth;
                        defEdge = def.edgeWidth;
                        m.ClearInOnePass = def.clearInOnePass;
                        m.RemovalRate = def.removalRate;
                        m.Reach = def.reach;
                    }
                }
                catch { }

                if (m.ToolName == "unknown")
                {
                    try { if (!string.IsNullOrEmpty(brush.toolName)) m.ToolName = brush.toolName; } catch { }
                }

                try { m.BrushWidth = brush.cleaningWidth; } catch { }
                try { m.BrushDepth = brush.cleaningDepth; } catch { }
                try { brushEdge = brush.cleaningEdgeWidth; } catch { }
                try { m.ClearInOnePass = brush.clearInOnePass; } catch { }
                try { if (brush.removalRate > 0f) m.RemovalRate = brush.removalRate; } catch { }
                try { if (brush.reach > 0f) m.Reach = brush.reach; } catch { }
                try
                {
                    var rf = brush.ReticleFootprint;
                    m.ReticleWidth = rf.x;
                    m.ReticleDepth = rf.y;
                }
                catch { }
            }

            if (world != null)
            {
                string pid = inventory != null ? inventory.playerId : null;
                try { m.WidthMult = world.CleaningWidthMultiplier(pid); } catch { m.WidthMult = 1f; }
                try { m.DepthMult = world.CleaningDepthMultiplier(pid); } catch { m.DepthMult = 1f; }
            }

            m.EffectiveWidth = Mathf.Max(m.BrushWidth, m.DefWidth * Mathf.Max(m.WidthMult, 1f));
            if (m.EffectiveWidth <= 0.05f && m.ReticleWidth > 0.05f) m.EffectiveWidth = m.ReticleWidth;
            if (m.EffectiveWidth <= 0.05f) m.EffectiveWidth = 1.5f;

            m.EffectiveDepth = Mathf.Max(m.BrushDepth, m.DefDepth * Mathf.Max(m.DepthMult, 1f));
            if (m.EffectiveDepth <= 0.05f && m.ReticleDepth > 0.05f) m.EffectiveDepth = m.ReticleDepth;

            m.EdgeWidth = Mathf.Max(brushEdge, defEdge);
            m.CoreWidth = Mathf.Max(0.20f, m.EffectiveWidth - m.EdgeWidth * 0.35f);
            if (m.Reach <= 0.5f) m.Reach = 4.0f;
            return m;
        }

        public void EnsurePlan(MoonWorld world, MoonWalker walker, MoonBrush brush, MoonDustInventory inventory, bool keepExistingIfClose)
        {
            if (world == null || walker == null) return;
            Vector3 playerPos = walker.transform.position;
            Vector3 centre = world.transform.position;
            float radius = Vector3.Distance(playerPos, centre);

            bool hasActivePlan = _mode == SweepMode.Lanes ? _lanes.Count > 0 : _dustGrid.Count > 0;
            if (keepExistingIfClose && _currentRegionId >= 0 && hasActivePlan && !IsAuthoritativelyComplete(world, _currentRegionId))
            {
                if (world.Regions != null && _currentRegionId < world.Regions.Count)
                {
                    Vector3 centerDir = world.Regions.Centers[_currentRegionId].normalized;
                    Vector3 hexPos = centre + centerDir * radius;
                    if (Vector3.Distance(playerPos, hexPos) < 40f)
                    {
                        ResetStuckState(playerPos);
                        _lastObservedKg = inventory != null ? inventory.Kilograms : 0.0;
                        _bestWaypointDist = float.MaxValue;
                        _laneProgressAt = Time.unscaledTime;
                        _approachStartedAt = Time.unscaledTime;
                        _approachBestDist = float.MaxValue;
                        _approachProgressAt = Time.unscaledTime;
                        return;
                    }
                }
            }

            if (!_hasStartAnchor)
            {
                SetStartAnchor(playerPos);
            }
            var excluded = BeltExclusion(world, centre);
            int regionId = _planner.PickNextRegion(world, centre, _startAnchorPos, playerPos, _finishedRegions, out _baseRingDepth, excluded);
            StartRegion(world, walker, brush, inventory, regionId);
        }

        // Regions crossed by conveyors are skipped while planning, so the bot does not
        // wander into belt-dense areas. The F8 anchor region is always allowed.
        private HashSet<int> BeltExclusion(MoonWorld world, Vector3 centre)
        {
            if (_beltRegions == null || Time.unscaledTime - _beltRegionsAt > 30f)
            {
                _beltRegions = HexPlanner.CollectConveyorRegions(world);
                _beltRegionsAt = Time.unscaledTime;
                _log.LogInfo($"belt exclusion refreshed: {_beltRegions.Count} conveyor region(s)");
            }
            if (_beltRegions.Count == 0) return null;
            var copy = new HashSet<int>(_beltRegions);
            try
            {
                int anchor = world.Regions.Find((_startAnchorPos - centre).normalized);
                if (anchor >= 0) copy.Remove(anchor);
            }
            catch { }
            return copy.Count > 0 ? copy : null;
        }

        public void OnResumedFromDelivery(MoonWalker walker, MoonDustInventory inventory)
        {
            float now = Time.unscaledTime;
            if (walker != null) ResetStuckState(walker.transform.position);
            _lastObservedKg = inventory != null ? inventory.Kilograms : 0.0;
            _bestWaypointDist = float.MaxValue;
            _laneProgressAt = now;
            _approachStartedAt = now;
            _approachBestDist = float.MaxValue;
            _approachProgressAt = now;
            _aimSpotStartedAt = 0f;
            _needAdaptiveReplan = true;
        }

        public void Tick(MoonWorld world, MoonWalker walker, MoonBrush brush, MoonDustInventory inventory, float dt)
        {
            if (world == null || walker == null) return;

            if (_currentRegionId < 0 || (_mode == SweepMode.Lanes && _lanes.Count == 0 && _dustGrid.Count == 0))
            {
                EnsurePlan(world, walker, brush, inventory, keepExistingIfClose: false);
                if (_lanes.Count == 0 && _dustGrid.Count == 0) return;
            }

            var liveMetrics = ResolveToolMetrics(world, brush, inventory);
            LastToolMetrics = liveMetrics;
            if (liveMetrics.ToolName != _plannedToolName || Mathf.Abs(liveMetrics.EffectiveWidth - _plannedBrushWidth) > 0.08f)
            {
                _log.LogInfo($"Tool/width changed: {_plannedToolName}({_plannedBrushWidth:F2}m) -> {liveMetrics.ToolName}({liveMetrics.EffectiveWidth:F2}m, core={liveMetrics.CoreWidth:F2}m), replanning hex #{_currentRegionId}");
                StartRegion(world, walker, brush, inventory, _currentRegionId);
                return;
            }

            float now = Time.unscaledTime;
            if (now >= _nextRegionCheckAt && _currentRegionId >= 0)
            {
                _nextRegionCheckAt = now + 4.0f;
                try { world.QueueRegionCheck(_currentRegionId); } catch { }
            }

            if (inventory != null)
            {
                double curKg = inventory.Kilograms;
                double delta = curKg - _lastObservedKg;
                if (delta > 0.0) _passCollectedKg += delta;
                _lastObservedKg = curKg;
            }

            if (IsAuthoritativelyComplete(world, _currentRegionId))
            {
                _log.LogInfo($"Hex #{_currentRegionId} complete (100% authoritative), advancing");
                AdvanceToNextRegion(world, walker, brush, inventory);
                return;
            }

            if (_needAdaptiveReplan && _mode == SweepMode.Lanes)
            {
                _needAdaptiveReplan = false;
                RebuildAdaptiveLanesForCurrentRegion(world, walker, brush, inventory);
                return;
            }

            if (_mode == SweepMode.Lanes)
            {
                TickLane(world, walker, brush, inventory, dt, now);
            }
            else
            {
                TickAimCleanup(world, walker, brush, inventory, dt, now);
            }
        }

        private void TickLane(MoonWorld world, MoonWalker walker, MoonBrush brush, MoonDustInventory inventory, float dt, float now)
        {
            if (_laneIndex >= _lanes.Count)
            {
                FinishLanesPhase(world, walker, brush, inventory);
                return;
            }

            Vector3 up = walker.transform.up;
            Vector3 playerPos = walker.transform.position;
            Vector3 rawDir = _activeLaneEnd - _activeLaneStart;
            Vector3 laneDir = rawDir - up * Vector3.Dot(rawDir, up);
            float laneLen = laneDir.magnitude;
            if (laneLen < 0.2f)
            {
                _laneIndex++;
                AdvanceToNextDirtyLane(world, walker, brush, inventory);
                return;
            }
            laneDir /= laneLen;

            float along = Vector3.Dot(playerPos - _activeLaneStart, laneDir);
            float idealAhead = Mathf.Clamp(LastToolMetrics.Reach * 0.55f, 1.8f, 3.5f);
            float distToStart = Vector3.Distance(playerPos, _activeLaneStart);

            Vector3 projOnLine = _activeLaneStart + laneDir * along;
            Vector3 perpVec = projOnLine - playerPos;
            perpVec -= up * Vector3.Dot(perpVec, up);
            float perpDist = perpVec.magnitude;

            // Approach active lane at full walking speed only when genuinely far off-track or far from segment ends
            bool farLaterally = perpDist > 3.5f;
            bool farBehind = along < -(idealAhead + 2.0f);
            bool farPast = along > laneLen + 2.5f;
            if (farLaterally || farBehind || farPast)
            {
                Vector3 approachPt = along < -1.0f
                    ? _activeLaneStart - laneDir * (idealAhead * 0.45f)
                    : _activeLaneStart + laneDir * Mathf.Clamp(along, 0f, laneLen);
                float distToApproach = Vector3.Distance(playerPos, approachPt);
                if (distToApproach < _approachBestDist - 1.0f)
                {
                    _approachBestDist = distToApproach;
                    _approachProgressAt = now;
                }
                else if (now - _approachProgressAt > 10.0f)
                {
                    _log.LogInfo($"Lane {_laneIndex + 1}/{_lanes.Count} approach stalled (perp={perpDist:F1}m along={along:F1}/{laneLen:F1}m), advancing");
                    _laneIndex++;
                    AdvanceToNextDirtyLane(world, walker, brush, inventory);
                    return;
                }
                UpdateStuckRecovery(walker, playerPos, now);
                DriveTowards(world, walker, brush, approachPt, sweep: false, dt: dt);
                _laneProgressAt = now;
                _laneBestAlong = along;
                return;
            }

            // Sweeping along the lane centerline
            SetTestMode(walker, true, _log);

            if (brush != null && brush.Sweeping && brush.HasTarget)
            {
                float brushAlong = Vector3.Dot(brush.TargetPoint - _activeLaneStart, laneDir);
                if (brushAlong > _laneBrushSweptTo) _laneBrushSweptTo = brushAlong;
            }
            if (along - 0.2f > _laneBrushSweptTo) _laneBrushSweptTo = along - 0.2f;

            if ((along >= laneLen - idealAhead && _laneBrushSweptTo >= laneLen - 0.15f) || along >= laneLen + 0.1f)
            {
                _laneIndex++;
                AdvanceToNextDirtyLane(world, walker, brush, inventory);
                return;
            }

            if (along > _laneBestAlong + 0.5f)
            {
                _laneBestAlong = along;
                _laneProgressAt = now;
            }
            else if (now - _laneProgressAt > 5.0f)
            {
                _log.LogInfo($"Lane {_laneIndex + 1}/{_lanes.Count} stalled at along={along:F1}/{laneLen:F1}m, advancing");
                _laneIndex++;
                AdvanceToNextDirtyLane(world, walker, brush, inventory);
                return;
            }

            Vector3 steerPoint = _activeLaneStart + laneDir * Mathf.Clamp(along + 2.5f, 0f, laneLen + 0.5f);
            Vector3 toSteer = steerPoint - playerPos;
            float distToSteer = toSteer.magnitude;
            Vector3 flatToSteer = toSteer - up * Vector3.Dot(toSteer, up);
            if (flatToSteer.sqrMagnitude < 0.0001f) flatToSteer = laneDir;
            else flatToSteer.Normalize();

            Vector3 moveDir = ComputeAvoidanceDirection(walker, flatToSteer, up, Mathf.Max(2.8f, distToSteer), out bool obstacleHit, out bool needJump);

            bool contact = brush != null && brush.HasTarget && (brush.BrushInContact || brush.Sweeping);
            if (!contact)
            {
                _noTargetTimer += dt;
                if (_noTargetTimer > 0.15f)
                {
                    _lookAheadDist = Mathf.Max(0.65f, _lookAheadDist - dt * 2.2f);
                    _pitchBias = Mathf.Min(0.85f, _pitchBias + dt * 1.2f);
                }
            }
            else
            {
                _noTargetTimer = 0f;
                _lookAheadDist = Mathf.MoveTowards(_lookAheadDist, idealAhead, dt * 1.2f);
                _pitchBias = Mathf.MoveTowards(_pitchBias, 0.0f, dt * 1.2f);
            }

            Vector3 eye = walker.viewCamera != null
                ? walker.viewCamera.transform.position
                : playerPos + up * walker.eyeOffset;
            Vector3 worldCentre = world != null ? world.transform.position : Vector3.zero;

            Vector3 groundAim;
            if (!obstacleHit)
            {
                float aimAlong = Mathf.Clamp(Mathf.Min(_laneBrushSweptTo + 1.6f, along + _lookAheadDist), 0f, laneLen);
                Vector3 laneAim = _activeLaneStart + laneDir * aimAlong;
                groundAim = ProbeSurfaceAt(world, worldCentre, laneAim, playerPos);
            }
            else
            {
                groundAim = ProbeSurfaceAhead(world, worldCentre, playerPos, moveDir, _lookAheadDist);
            }

            Vector3 aimVec = groundAim - eye;
            if (aimVec.sqrMagnitude < 0.0001f) aimVec = moveDir - up * 0.7f;
            else aimVec.Normalize();

            _currentLockedAngle = 0f;
            Vector3 look = _pitchBias > 0.001f ? (aimVec - up * _pitchBias).normalized : aimVec;
            walker.TestLook(look);
            if (brush != null) { LockBrushAngle(brush, 0f); try { brush.TestSweep = true; } catch { } }

            UpdateStuckRecovery(walker, playerPos, now);

            if (!obstacleHit && now < _strafeUntil)
            {
                walker.TestMove = new Vector2(0.7f * _strafeDir, 0.7f);
            }
            else
            {
                walker.TestMove = new Vector2(0f, 1f);
            }
            walker.TestJump = needJump || (now < _jumpUntil);
        }

        private static bool EstimateDustOrientationAngle(
            MoonWorld world,
            Vector3 centerPos,
            Vector3 up,
            Vector3 viewFwd,
            float sampleRadius,
            out float angleDeg,
            out Vector3 dustAxisWorld)
        {
            angleDeg = 0f;
            dustAxisWorld = Vector3.zero;
            if (world == null) return false;

            Vector3 fwd = viewFwd - up * Vector3.Dot(viewFwd, up);
            if (fwd.sqrMagnitude < 0.0001f) return false;
            fwd.Normalize();

            Vector3 right = Vector3.Cross(up, fwd);
            if (right.sqrMagnitude < 0.0001f) return false;
            right.Normalize();

            int dirtyCount = 0;
            float sxx = 0f, syy = 0f, sxy = 0f;
            const int N = 12;
            float step = Mathf.PI * 2f / N;

            for (int k = 0; k < N; k++)
            {
                float a = k * step;
                float dx = Mathf.Cos(a);
                float dy = Mathf.Sin(a);
                Vector3 samplePos = centerPos + (right * dx + fwd * dy) * sampleRadius;

                float h = 0f;
                try { h = world.VisibleDustHeight(samplePos); } catch { h = 0f; }
                if (h > 0.003f)
                {
                    dirtyCount++;
                    sxx += dx * dx;
                    syy += dy * dy;
                    sxy += dx * dy;
                }
            }

            if (dirtyCount >= 2 && dirtyCount <= 10)
            {
                float trace = sxx + syy;
                float disc = Mathf.Sqrt((sxx - syy) * (sxx - syy) + 4f * sxy * sxy);
                float aniso = trace > 1e-5f ? disc / trace : 0f;
                if (aniso >= 0.22f)
                {
                    float thetaRad = 0.5f * Mathf.Atan2(2f * sxy, sxx - syy);
                    angleDeg = Mathf.Clamp(thetaRad * Mathf.Rad2Deg, -90f, 90f);
                    dustAxisWorld = (right * Mathf.Cos(thetaRad) + fwd * Mathf.Sin(thetaRad)).normalized;
                    return true;
                }
            }

            dustAxisWorld = right;
            return false;
        }

        private void AdvanceToNextDirtyLane(MoonWorld world, MoonWalker walker, MoonBrush brush, MoonDustInventory inventory)
        {
            while (_laneIndex < _lanes.Count)
            {
                if (_planner.TrimLaneToDirtySegment(world, _lanes[_laneIndex], out _activeLaneStart, out _activeLaneEnd))
                {
                    Vector3 up = walker.transform.up;
                    Vector3 d = _activeLaneEnd - _activeLaneStart;
                    d -= up * Vector3.Dot(d, up);
                    float along = d.sqrMagnitude > 0.01f
                        ? Vector3.Dot(walker.transform.position - _activeLaneStart, d.normalized)
                        : 0f;
                    _laneBestAlong = along;
                    _laneBrushSweptTo = 0f;
                    _laneProgressAt = Time.unscaledTime;
                    _approachStartedAt = Time.unscaledTime;
                    _approachBestDist = float.MaxValue;
                    _approachProgressAt = Time.unscaledTime;
                    return;
                }
                _laneIndex++;
            }

            FinishLanesPhase(world, walker, brush, inventory);
        }

        private void FinishLanesPhase(MoonWorld world, MoonWalker walker, MoonBrush brush, MoonDustInventory inventory)
        {
            try { world.EvaluateRegion(_currentRegionId); } catch { }
            try { world.QueueRegionCheck(_currentRegionId); } catch { }

            if (IsAuthoritativelyComplete(world, _currentRegionId))
            {
                _log.LogInfo($"Hex #{_currentRegionId} complete after lanes (collected={_passCollectedKg:F3} kg), advancing");
                AdvanceToNextRegion(world, walker, brush, inventory);
                return;
            }

            Vector3 playerPos = walker.transform.position;
            Vector3 centre = world.transform.position;
            float radius = Mathf.Max(100f, Vector3.Distance(playerPos, centre));

            var allCells = _planner.BuildHexDustGrid(
                world, centre, radius, _currentRegionId, _plannedCoreWidth,
                out int totalCells, out int initialDirty, out _hasVisibleDustData);

            _dustGrid = new List<HexDustCell>(Mathf.Max(16, initialDirty));
            for (int i = 0; i < allCells.Count; i++)
            {
                if (_planner.IsCellDirtyNow(world, _currentRegionId, allCells[i], _hasVisibleDustData))
                {
                    _dustGrid.Add(allCells[i]);
                }
            }

            _currentCell = _planner.PickNearestDirtyFast(
                world, _dustGrid, _hasVisibleDustData, playerPos, _lastMoveDir);
            _remainingDirtyCount = _dustGrid.Count;

            if (_currentCell == null)
            {
                TryFineRescanOrAdvance(world, walker, brush, inventory);
                return;
            }

            _mode = SweepMode.AimCleanup;
            _aimSpotStartedAt = 0f;
            _bestWaypointDist = float.MaxValue;
            _waypointEnteredAt = Time.unscaledTime;
            _log.LogInfo($"Hex #{_currentRegionId} entering AimCleanup: {_remainingDirtyCount}/{totalCells} leftover spots");
        }

        private void TickAimCleanup(MoonWorld world, MoonWalker walker, MoonBrush brush, MoonDustInventory inventory, float dt, float now)
        {
            Vector3 playerPos = walker.transform.position;
            Vector3 up = walker.transform.up;
            Vector3 eye = walker.viewCamera != null ? walker.viewCamera.transform.position : playerPos + up * walker.eyeOffset;

            if (_currentCell != null && !_currentCell.Blocked && _hasVisibleDustData && world != null)
            {
                float visH = 0f;
                try { visH = world.VisibleDustHeight(_currentCell.WorldPos); } catch { visH = 0f; }
                if (visH <= 0.003f)
                {
                    _currentCell.Visited = true;
                    _currentCell.Blocked = true;
                    _currentCell = null;
                }
            }

            if (_currentCell == null || _currentCell.Blocked || _currentCell.Visited)
            {
                _currentCell = _planner.PickNearestDirtyFast(
                    world, _dustGrid, _hasVisibleDustData, playerPos, _lastMoveDir);
                _remainingDirtyCount = _dustGrid.Count;
                _aimSpotStartedAt = 0f;
                _bestWaypointDist = float.MaxValue;
                _waypointEnteredAt = now;

                if (_currentCell == null)
                {
                    if (now < _nextFineRescanAt)
                    {
                        SetTestMode(walker, true, _log);
                        walker.TestMove = Vector2.zero;
                        walker.TestJump = false;
                        if (brush != null) { try { brush.TestSweep = false; } catch { } }
                        return;
                    }
                    TryFineRescanOrAdvance(world, walker, brush, inventory);
                    return;
                }
            }

            float maxAimReach = Mathf.Clamp(LastToolMetrics.Reach * 0.72f, 2.2f, 4.4f);
            float distToCell = Vector3.Distance(eye, _currentCell.WorldPos);

            // In reach: stand still and sweep aim with small lateral stroke across leftover spots
            if (distToCell <= maxAimReach)
            {
                if (_aimSpotStartedAt <= 0f) _aimSpotStartedAt = now;

                SetTestMode(walker, true, _log);
                walker.TestMove = Vector2.zero;
                walker.TestJump = false;

                Vector3 toCell = _currentCell.WorldPos - eye;
                Vector3 fwdDir = toCell.sqrMagnitude > 0.0001f ? toCell.normalized : walker.transform.forward;
                Vector3 side = Vector3.Cross(up, fwdDir);
                if (side.sqrMagnitude > 0.0001f) side.Normalize();

                float sampleRadius = Mathf.Clamp(LastToolMetrics.EffectiveWidth * 0.6f, 0.35f, 0.60f);
                EstimateDustOrientationAngle(world, _currentCell.WorldPos, up, fwdDir, sampleRadius, out float targetAngle, out Vector3 dustAxis);
                _currentLockedAngle = Mathf.MoveTowards(_currentLockedAngle, targetAngle, dt * 360f);

                Vector3 strokeDir = dustAxis.sqrMagnitude > 0.01f
                    ? Vector3.Cross(up, dustAxis).normalized
                    : side;
                if (strokeDir.sqrMagnitude < 0.0001f) strokeDir = side;

                Vector3 wigglePos = _currentCell.WorldPos + strokeDir * (Mathf.Sin((now - _aimSpotStartedAt) * 24f) * 0.28f);
                Vector3 aimDir = wigglePos - eye;
                if (aimDir.sqrMagnitude > 0.0001f) walker.TestLook(aimDir.normalized);
                if (brush != null) { LockBrushAngle(brush, _currentLockedAngle); try { brush.TestSweep = true; } catch { } }

                if (!_hasVisibleDustData && now - _aimSpotStartedAt > 0.25f)
                {
                    _currentCell.Visited = true;
                    _currentCell = null;
                }
                else if (now - _aimSpotStartedAt > (LastToolMetrics.ClearInOnePass ? 0.30f : 0.55f))
                {
                    _currentCell.Visited = true;
                    _currentCell.Blocked = true;
                    _currentCell = null;
                }
                return;
            }

            // Out of reach: walk rapidly toward the spot until inside 85% reach
            _aimSpotStartedAt = 0f;
            if (distToCell < _bestWaypointDist - 0.5f)
            {
                _bestWaypointDist = distToCell;
                _waypointEnteredAt = now;
            }

            if (now - _waypointEnteredAt > 12.0f)
            {
                _currentCell.Blocked = true;
                _currentCell = null;
                return;
            }

            Vector3 flatToCell = _currentCell.WorldPos - playerPos;
            flatToCell -= up * Vector3.Dot(flatToCell, up);
            if (flatToCell.sqrMagnitude > 0.01f) _lastMoveDir = flatToCell.normalized;

            UpdateStuckRecovery(walker, playerPos, now);
            DriveTowards(world, walker, brush, _currentCell.WorldPos, sweep: false, dt: dt);
        }

        public void DriveTowards(MoonWorld world, MoonWalker walker, MoonBrush brush, Vector3 targetPos, bool sweep, float dt)
        {
            SetTestMode(walker, true, _log);

            Vector3 up = walker.transform.up;
            Vector3 toTarget = targetPos - walker.transform.position;
            float distToTarget = toTarget.magnitude;
            Vector3 flat = toTarget - up * Vector3.Dot(toTarget, up);
            if (flat.sqrMagnitude < 0.0001f) flat = walker.transform.forward;
            else flat.Normalize();

            Vector3 moveDir = ComputeAvoidanceDirection(walker, flat, up, distToTarget, out bool obstacleHit, out bool needJump);

            Vector3 eye = walker.viewCamera != null
                ? walker.viewCamera.transform.position
                : walker.transform.position + up * walker.eyeOffset;
            Vector3 worldCentre = world != null ? world.transform.position : Vector3.zero;

            if (sweep)
            {
                bool contact = brush != null && brush.HasTarget && (brush.BrushInContact || brush.Sweeping);
                if (!contact)
                {
                    _noTargetTimer += dt;
                    if (_noTargetTimer > 0.15f)
                    {
                        _lookAheadDist = Mathf.Max(0.65f, _lookAheadDist - dt * 2.2f);
                        _pitchBias = Mathf.Min(0.85f, _pitchBias + dt * 1.2f);
                    }
                }
                else
                {
                    _noTargetTimer = 0f;
                    _lookAheadDist = Mathf.MoveTowards(_lookAheadDist, 3.0f, dt * 1.0f);
                    _pitchBias = Mathf.MoveTowards(_pitchBias, 0.0f, dt * 1.0f);
                }

                float probeDist = Mathf.Min(_lookAheadDist, Mathf.Max(0.75f, distToTarget));
                Vector3 groundAhead = ProbeSurfaceAhead(world, worldCentre, walker.transform.position, moveDir, probeDist);
                Vector3 aimVec = groundAhead - eye;
                if (aimVec.sqrMagnitude < 0.0001f) aimVec = moveDir - up * 0.8f;
                else aimVec.Normalize();

                Vector3 look = _pitchBias > 0.001f ? (aimVec - up * _pitchBias).normalized : aimVec;
                walker.TestLook(look);
                if (brush != null) { try { brush.TestSweep = true; } catch { } }
            }
            else
            {
                _noTargetTimer = 0f;
                Vector3 groundAhead = ProbeSurfaceAhead(world, worldCentre, walker.transform.position, moveDir, 4.0f);
                Vector3 travelAim = (groundAhead + up * (walker.eyeOffset * 0.65f)) - eye;
                Vector3 look = travelAim.sqrMagnitude > 0.001f ? travelAim.normalized : (moveDir - up * 0.20f).normalized;
                walker.TestLook(look);
                if (brush != null) { try { brush.TestSweep = false; } catch { } }
            }

            float now = Time.unscaledTime;
            if (!obstacleHit && now < _strafeUntil)
            {
                walker.TestMove = new Vector2(0.7f * _strafeDir, 0.7f);
            }
            else
            {
                walker.TestMove = new Vector2(0f, 1f);
            }
            walker.TestJump = needJump || (now < _jumpUntil);
        }

        private Vector3 ComputeAvoidanceDirection(
            MoonWalker walker,
            Vector3 flatDir,
            Vector3 up,
            float distToTarget,
            out bool obstacleHit,
            out bool needJump)
        {
            obstacleHit = false;
            needJump = false;

            if (walker == null) return flatDir;

            float now = Time.unscaledTime;
            Vector3 origin = walker.transform.position + up * 0.85f;
            Vector3 originHigh = walker.transform.position + up * 1.85f;
            float probeDist = Mathf.Min(2.8f, Mathf.Max(1.0f, distToTarget));

            if (now < _detourUntil && _detourDir.sqrMagnitude > 0.01f)
            {
                Vector3 activeDetour = _detourDir - up * Vector3.Dot(_detourDir, up);
                if (activeDetour.sqrMagnitude > 0.01f)
                {
                    activeDetour.Normalize();
                    if (now - _detourStartedAt >= 0.6f &&
                        !IsDirectionBlocked(walker, origin, flatDir, up, 3.2f, out _, out _))
                    {
                        _detourUntil = 0f;
                        _detourDir = Vector3.zero;
                        return flatDir;
                    }
                    if (!IsDirectionBlocked(walker, origin, activeDetour, up, 2.0f, out _, out _))
                    {
                        obstacleHit = true;
                        return activeDetour;
                    }
                }
                _detourUntil = 0f;
                _detourDir = Vector3.zero;
            }

            if (!IsDirectionBlocked(walker, origin, flatDir, up, probeDist, out _, out Vector3 hitNormal))
            {
                return flatDir;
            }

            obstacleHit = true;
            bool isTall = IsDirectionBlocked(walker, originHigh, flatDir, up, probeDist, out _, out _);

            Vector3 wallN = hitNormal - up * Vector3.Dot(hitNormal, up);
            if (wallN.sqrMagnitude > 0.001f)
            {
                wallN.Normalize();
                Vector3 tangL = Vector3.Cross(up, wallN).normalized;
                Vector3 tangR = -tangL;
                float dotL = Vector3.Dot(tangL, flatDir);
                float dotR = Vector3.Dot(tangR, flatDir);
                bool preferL = _avoidSign > 0f ? (dotL >= dotR - 0.25f) : (dotL > dotR + 0.25f);
                Vector3 firstTang = preferL ? tangL : tangR;
                Vector3 secondTang = preferL ? tangR : tangL;

                if (!IsDirectionBlocked(walker, origin, firstTang, up, 3.5f, out _, out _))
                {
                    CommitDetour(firstTang, flatDir, up, isTall, now);
                    return firstTang;
                }
                if (!IsDirectionBlocked(walker, origin, secondTang, up, 3.5f, out _, out _))
                {
                    CommitDetour(secondTang, flatDir, up, isTall, now);
                    return secondTang;
                }
            }

            Vector3 bestDir = flatDir;
            float bestHitDist = -1f;

            for (int i = 0; i < AvoidAngles.Length; i++)
            {
                float angle = AvoidAngles[i] * _avoidSign;
                Vector3 candidate = (Quaternion.AngleAxis(angle, up) * flatDir).normalized;
                if (!IsDirectionBlocked(walker, origin, candidate, up, probeDist, out float hitDist, out _))
                {
                    CommitDetour(candidate, flatDir, up, isTall, now);
                    return candidate;
                }
                if (hitDist > bestHitDist)
                {
                    bestHitDist = hitDist;
                    bestDir = candidate;
                }
            }

            CommitDetour(bestDir, flatDir, up, isTall, now);
            needJump = !isTall && bestHitDist < 1.1f;
            return bestDir;
        }

        private void CommitDetour(Vector3 dir, Vector3 flatDir, Vector3 up, bool isTall, float now)
        {
            _detourDir = dir;
            _detourStartedAt = now;
            _detourUntil = now + (isTall ? 1.8f : 0.9f);
            _avoidSign = Vector3.Dot(Vector3.Cross(up, flatDir), dir) >= 0f ? 1f : -1f;
        }

        private static bool IsDirectionBlocked(
            MoonWalker walker,
            Vector3 origin,
            Vector3 dir,
            Vector3 up,
            float probeDist,
            out float hitDist,
            out Vector3 hitNormal)
        {
            hitDist = probeDist;
            hitNormal = -dir;
            try
            {
                if (!Physics.SphereCast(origin, 0.35f, dir, out RaycastHit hit, probeDist))
                {
                    return false;
                }

                if (hit.collider == null) return false;
                if (hit.collider.transform != null && hit.collider.transform.IsChildOf(walker.transform))
                {
                    return false;
                }

                if (Vector3.Dot(hit.normal, up) > 0.65f)
                {
                    return false;
                }

                hitDist = hit.distance;
                hitNormal = hit.normal;
                return true;
            }
            catch
            {
                return false;
            }
        }

        private static Vector3 ProbeSurfaceAhead(MoonWorld world, Vector3 worldCentre, Vector3 playerPos, Vector3 flatDir, float probeDist)
        {
            Vector3 approx = playerPos + flatDir * probeDist;
            return ProbeSurfaceAt(world, worldCentre, approx, playerPos);
        }

        private static Vector3 ProbeSurfaceAt(MoonWorld world, Vector3 worldCentre, Vector3 approxWorldPos, Vector3 refPlayerPos)
        {
            if (world == null) return approxWorldPos;
            try
            {
                Vector3 probeDir = (approxWorldPos - worldCentre).normalized;
                Vector3 surf = world.SurfaceAt(probeDir, out _, out _);
                if (surf.sqrMagnitude > 1f)
                {
                    float playerR = Vector3.Distance(refPlayerPos, worldCentre);
                    float surfR = Vector3.Distance(surf, worldCentre);
                    if (surfR > playerR * 0.5f && surfR < playerR * 1.5f)
                    {
                        return surf;
                    }
                }
            }
            catch { }
            return approxWorldPos;
        }

        public void UpdateStuckRecovery(MoonWalker walker, Vector3 playerPos, float now)
        {
            if (now < _stuckCheckAt) return;
            _stuckCheckAt = now + 1.5f;
            float moved = Vector3.Distance(playerPos, _stuckCheckPos);
            _stuckCheckPos = playerPos;

            if (moved >= 0.35f)
            {
                _consecutiveStucks = 0;
                return;
            }

            _consecutiveStucks++;
            Vector3 up = walker != null ? walker.transform.up : Vector3.up;
            Vector3 fwd = walker != null ? walker.transform.forward : Vector3.forward;
            fwd -= up * Vector3.Dot(fwd, up);
            fwd = fwd.sqrMagnitude > 0.001f ? fwd.normalized : Vector3.forward;

            bool isTallAhead = walker != null &&
                IsDirectionBlocked(walker, playerPos + up * 1.85f, fwd, up, 2.2f, out _, out _);

            if (isTallAhead || _consecutiveStucks >= 2)
            {
                _avoidSign = -_avoidSign;
                _jumpUntil = 0f;

                Vector3 origin = playerPos + up * 0.85f;
                Vector3 bestDir = -fwd;
                float bestDist = -1f;
                for (int i = 0; i < StuckTurnAngles.Length; i++)
                {
                    Vector3 cand = (Quaternion.AngleAxis(StuckTurnAngles[i] * _avoidSign, up) * fwd).normalized;
                    if (walker == null || !IsDirectionBlocked(walker, origin, cand, up, 3.0f, out float hd, out _))
                    {
                        bestDir = cand;
                        break;
                    }
                    if (hd > bestDist)
                    {
                        bestDist = hd;
                        bestDir = cand;
                    }
                }

                _detourDir = bestDir;
                _detourStartedAt = now;
                _detourUntil = now + 2.2f;
            }
            else
            {
                _jumpUntil = now + 0.15f;
                _strafeUntil = now + 0.6f;
                _strafeDir = -_strafeDir;
            }
        }

        public void ResetStuckState(Vector3 playerPos)
        {
            float now = Time.unscaledTime;
            _stuckCheckPos = playerPos;
            _stuckCheckAt = now + 1.5f;
            _waypointEnteredAt = now;
            _jumpUntil = 0f;
            _strafeUntil = 0f;
            _detourDir = Vector3.zero;
            _detourUntil = 0f;
            _detourStartedAt = 0f;
            _consecutiveStucks = 0;
        }

        private bool IsAuthoritativelyComplete(MoonWorld world, int regionId)
        {
            if (world == null || regionId < 0) return false;
            try
            {
                if (world.IsRegionComplete(regionId)) return true;
                if (world.RegionMeasured(regionId) && world.RegionProgress(regionId) >= 0.9995f) return true;
            }
            catch { }
            return false;
        }

        private void RebuildAdaptiveLanesForCurrentRegion(MoonWorld world, MoonWalker walker, MoonBrush brush, MoonDustInventory inventory)
        {
            if (world == null || walker == null || _currentRegionId < 0) return;
            Vector3 playerPos = walker.transform.position;
            Vector3 centre = world.transform.position;
            float radius = Mathf.Max(100f, Vector3.Distance(playerPos, centre));

            _lanes = _planner.BuildAdaptiveRunsForRegion(
                world, centre, radius, _currentRegionId, _plannedCoreWidth, playerPos,
                out int bestDeg, out int dirtyPts);
            _laneIndex = 0;

            float prog = -1f;
            try { prog = world.RegionProgress(_currentRegionId); } catch { }
            _log.LogInfo($"Adaptive replan hex #{_currentRegionId} (prog={prog:F3}): runs={_lanes.Count} angle={bestDeg}deg dirtyPts={dirtyPts}");

            if (_lanes.Count == 0)
            {
                FinishLanesPhase(world, walker, brush, inventory);
                return;
            }

            _mode = SweepMode.Lanes;
            AdvanceToNextDirtyLane(world, walker, brush, inventory);
        }

        private void TryFineRescanOrAdvance(MoonWorld world, MoonWalker walker, MoonBrush brush, MoonDustInventory inventory)
        {
            try { world.EvaluateRegion(_currentRegionId); } catch { }
            try { world.QueueRegionCheck(_currentRegionId); } catch { }

            if (IsAuthoritativelyComplete(world, _currentRegionId))
            {
                _log.LogInfo($"Hex #{_currentRegionId} complete (100% authoritative), advancing");
                AdvanceToNextRegion(world, walker, brush, inventory);
                return;
            }

            float prog = -1f;
            try { prog = world.RegionProgress(_currentRegionId); } catch { }

            if (_fineRescanCount < 6)
            {
                _fineRescanCount++;
                Vector3 playerPos = walker.transform.position;
                Vector3 centre = world.transform.position;
                float radius = Mathf.Max(100f, Vector3.Distance(playerPos, centre));

                _dustGrid = _planner.BuildFineDirtyGrid(
                    world, centre, radius, _currentRegionId, _plannedCoreWidth, _fineRescanCount);
                _currentCell = _planner.PickNearestDirtyFast(
                    world, _dustGrid, true, playerPos, _lastMoveDir);
                _remainingDirtyCount = _dustGrid.Count;

                if (_currentCell != null)
                {
                    _emptyFineRescans = 0;
                    _mode = SweepMode.AimCleanup;
                    _hasVisibleDustData = true;
                    _aimSpotStartedAt = 0f;
                    _bestWaypointDist = float.MaxValue;
                    _waypointEnteredAt = Time.unscaledTime;
                    _nextFineRescanAt = 0f;
                    _log.LogInfo($"Hex #{_currentRegionId} fine rescan #{_fineRescanCount} (prog={prog:F3}): {_remainingDirtyCount} remaining spots");
                    return;
                }

                _emptyFineRescans++;
                if (_emptyFineRescans >= 2)
                {
                    _log.LogInfo($"Hex #{_currentRegionId} no reachable dust left after fine rescans (prog={prog:F3}), advancing");
                    AdvanceToNextRegion(world, walker, brush, inventory);
                    return;
                }

                _mode = SweepMode.AimCleanup;
                _hasVisibleDustData = true;
                _remainingDirtyCount = 0;
                _nextFineRescanAt = Time.unscaledTime + 1.5f;
                return;
            }

            _log.LogInfo($"Hex #{_currentRegionId} max fine rescans reached (prog={prog:F3}), advancing");
            AdvanceToNextRegion(world, walker, brush, inventory);
        }

        private void AdvanceToNextRegion(MoonWorld world, MoonWalker walker, MoonBrush brush, MoonDustInventory inventory)
        {
            if (_currentRegionId >= 0) _finishedRegions.Add(_currentRegionId);
            Vector3 playerPos = walker.transform.position;
            if (!_hasStartAnchor)
            {
                SetStartAnchor(playerPos);
            }
            var excluded = BeltExclusion(world, world.transform.position);
            int next = _planner.PickNextRegion(world, world.transform.position, _startAnchorPos, playerPos, _finishedRegions, out _baseRingDepth, excluded);
            if (next < 0)
            {
                _finishedRegions.Clear();
                if (_currentRegionId >= 0) _finishedRegions.Add(_currentRegionId);
                next = _planner.PickNextRegion(world, world.transform.position, _startAnchorPos, playerPos, _finishedRegions, out _baseRingDepth, excluded);
            }
            StartRegion(world, walker, brush, inventory, next);
        }

        private void StartRegion(MoonWorld world, MoonWalker walker, MoonBrush brush, MoonDustInventory inventory, int regionId)
        {
            Vector3 playerPos = walker.transform.position;
            Vector3 centre = world.transform.position;
            float radius = Mathf.Max(100f, Vector3.Distance(playerPos, centre));

            var m = ResolveToolMetrics(world, brush, inventory);
            LastToolMetrics = m;
            _plannedToolName = m.ToolName;
            _plannedBrushWidth = m.EffectiveWidth;
            _plannedCoreWidth = m.CoreWidth;

            _currentRegionId = regionId;
            _fineRescanCount = 0;
            _emptyFineRescans = 0;
            _nextFineRescanAt = 0f;
            _needAdaptiveReplan = false;
            _lanes = _planner.BuildAdaptiveRunsForRegion(
                world, centre, radius, regionId, _plannedCoreWidth, playerPos,
                out int bestDeg, out int dirtyPts);
            _laneIndex = 0;
            _dustGrid.Clear();
            _currentCell = null;
            _remainingDirtyCount = 0;
            _lookAheadDist = Mathf.Clamp(m.Reach * 0.55f, 1.8f, 3.5f);
            _pitchBias = 0f;

            double kg = inventory != null ? inventory.Kilograms : 0.0;
            _lastObservedKg = kg;
            _passCollectedKg = 0.0;
            _bestWaypointDist = float.MaxValue;
            _nextRegionCheckAt = Time.unscaledTime + 1.0f;
            ResetStuckState(playerPos);

            Vector3 basePos = HexPlanner.GetBaseAnchor(world, playerPos);
            float distToBase = (regionId >= 0 && world.Regions != null && regionId < world.Regions.Count)
                ? Vector3.Distance(centre + world.Regions.Centers[regionId].normalized * radius, basePos)
                : 0f;

            _log.LogInfo($"Built hex #{regionId} (baseRing={_baseRingDepth}, distToBase={distToBase:F1}m): adaptiveRuns={_lanes.Count} angle={bestDeg}deg dirtyPts={dirtyPts} tool={m.ToolName} effW={m.EffectiveWidth:F2}m coreW={m.CoreWidth:F2}m effD={m.EffectiveDepth:F2}m edgeW={m.EdgeWidth:F2}m ret=({m.ReticleWidth:F2},{m.ReticleDepth:F2}) onePass={m.ClearInOnePass} rate={m.RemovalRate:F2} reach={m.Reach:F2} idealAhead={_lookAheadDist:F2}m");

            if (_lanes.Count == 0)
            {
                FinishLanesPhase(world, walker, brush, inventory);
                return;
            }

            _mode = SweepMode.Lanes;
            AdvanceToNextDirtyLane(world, walker, brush, inventory);
        }
    }
}
