using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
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
        private enum SweepMode { Spiral, Lanes, AimCleanup }

        private static bool _loggedPropertyFallback;
        private static bool _savedRotLockKnown;
        private static bool _savedRotLock;
        private static float _savedSweepAngle;
        private static readonly float[] AvoidAngles = { 30f, -30f, 60f, -60f, 90f, -90f, 120f, -120f, 150f, -150f, 180f };
        private static readonly float[] StuckTurnAngles = { 90f, -90f, 120f, -120f, 150f, -150f, 180f };

        private readonly HexPlanner _planner;
        private readonly ManualLogSource _log;

        private readonly HashSet<int> _finishedRegions = new HashSet<int>();
        private SweepMode _mode = SweepMode.Spiral;
        private bool _hexCleanupMode;

        // Phase 0: On-foot outward spiral
        private bool _spiralInitialized;
        private Vector3 _spiralCenterDir;
        private Vector3 _spiralE1;
        private Vector3 _spiralE2;
        private float _spiralSphereRadius = 2000f;
        private float _spiralR0 = 1.5f;
        private float _spiralRowStep = 2.0f;
        private float _spiralStartAngle;
        private float _spiralProgressRad;
        private float _spiralBestProgressRad;
        private float _spiralDirSign = 1f;
        private bool _spiralEntered;
        private float _spiralCurrentR;
        private int _spiralLoopCount = 1;
        private float _spiralProgressAt;
        private static readonly string FootCheckpointPath = Path.Combine(BepInEx.Paths.ConfigPath, "MoonAutoSweep_foot_spiral.txt");
        private float _nextCheckpointSaveAt;
        private float _lastSavedProgressRad = -1f;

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
        private string _anchorLabel = "F8";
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
        public string AnchorShortTag => _anchorLabel;
        public float PlannedCoreWidth => _plannedCoreWidth;
        public string PlannedToolName => _plannedToolName;
        public int BaseRingDepth => _baseRingDepth;
        public float LookAheadDist => _lookAheadDist;
        public float PitchBias => _pitchBias;
        public float LockedAngleDeg => _currentLockedAngle;
        public bool IsHexCleanupMode => _hexCleanupMode;
        public ToolMetrics LastToolMetrics { get; private set; }
        public string ModeLabel => _mode == SweepMode.Spiral
            ? $"Spiral R={_spiralCurrentR:F1}m L{_spiralLoopCount}"
            : (_mode == SweepMode.Lanes
                ? $"查漏 Lanes {Mathf.Min(_laneIndex + 1, Mathf.Max(1, _lanes.Count))}/{_lanes.Count}"
                : $"查漏 Cleanup {_remainingDirtyCount}");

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
                        if (brush.toolRotationLocked != _savedRotLock)
                        {
                            try { brush.ToggleToolRotationLock(); } catch { }
                        }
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
                if (!brush.toolRotationLocked)
                {
                    try { brush.ToggleToolRotationLock(); } catch { }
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
            _anchorLabel = "F8";
        }

        public bool JumpToBestOpenSpiral(MoonWorld world, MoonWalker walker, MoonBrush brush, MoonDustInventory inventory)
        {
            if (world == null || walker == null) return false;
            if (VehicleController.PickBestOpenSpiralCenter(world, walker.transform.position, targetRings: 3, out Vector3 bestCenter, out int openCount, out int totalCount, out float dirtyRatio, out int chosenRings))
            {
                SetStartAnchor(bestCenter);
                _anchorLabel = "F7";
                StartFootSpiral(world, walker, brush, inventory);
                _log.LogInfo($"F7 foot jump to 90%+ dirty open zone: pos=({bestCenter.x:F1},{bestCenter.z:F1}) rings={chosenRings} openDirty={openCount}/{totalCount} ({dirtyRatio * 100f:F0}%) dist={Vector3.Distance(walker.transform.position, bestCenter):F1}m");
                return true;
            }
            _log.LogWarning("F7 foot: no suitable open dirty zone found");
            return false;
        }

        public void ResetPlan()
        {
            _mode = SweepMode.Spiral;
            _hexCleanupMode = false;
            _spiralInitialized = false;
            _spiralEntered = false;
            _spiralProgressRad = 0f;
            _spiralBestProgressRad = 0f;
            _spiralCurrentR = 0f;
            _spiralLoopCount = 1;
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

        private static float GetFootSpiralRowStep(float effWidth) => Mathf.Clamp(effWidth * 0.92f, 0.35f, 5.5f);

        private static float GetFootSpiralStartRadius(float rowStep) => Mathf.Clamp(rowStep * 0.55f, 0.8f, 3.0f);

        private static void BuildSpiralBasis(Vector3 up, out Vector3 e1, out Vector3 e2)
        {
            Vector3 refAxis = Mathf.Abs(Vector3.Dot(up, Vector3.up)) < 0.9f ? Vector3.up : Vector3.right;
            e1 = Vector3.Cross(refAxis, up).normalized;
            e2 = Vector3.Cross(up, e1).normalized;
        }

        private Vector3 SpiralWorldPos(MoonWorld world, float r, float theta, out Vector3 dir, out bool onStructure)
        {
            onStructure = false;
            float u = r * Mathf.Cos(theta);
            float v = r * Mathf.Sin(theta);
            dir = (_spiralCenterDir * _spiralSphereRadius + _spiralE1 * u + _spiralE2 * v).normalized;
            Vector3 worldCentre = world != null ? world.transform.position : Vector3.zero;
            if (world != null)
            {
                try
                {
                    Vector3 surf = world.SurfaceAt(dir, out _, out onStructure);
                    if (surf.sqrMagnitude > 1f)
                    {
                        float distFromCentre = Vector3.Distance(surf, worldCentre);
                        if (distFromCentre > _spiralSphereRadius * 0.5f && distFromCentre < _spiralSphereRadius * 1.5f)
                        {
                            return surf;
                        }
                    }
                }
                catch { }
            }
            return worldCentre + dir * _spiralSphereRadius;
        }

        public void StartFootSpiral(MoonWorld world, MoonWalker walker, MoonBrush brush, MoonDustInventory inventory)
        {
            if (world == null || walker == null) return;

            _hexCleanupMode = false;
            _mode = SweepMode.Spiral;
            Vector3 playerPos = walker.transform.position;
            Vector3 centre = world.transform.position;
            _spiralSphereRadius = Mathf.Max(100f, Vector3.Distance(playerPos, centre));

            var m = ResolveToolMetrics(world, brush, inventory);
            LastToolMetrics = m;
            _plannedToolName = m.ToolName;
            _plannedBrushWidth = m.EffectiveWidth;
            _plannedCoreWidth = m.CoreWidth;
            _lookAheadDist = Mathf.Clamp(m.Reach * 0.55f, 1.8f, 3.5f);
            _pitchBias = 0f;

            if (!_hasStartAnchor)
            {
                SetStartAnchor(playerPos);
            }

            if (_anchorLabel != "F7") _anchorLabel = "F8";

            _spiralRowStep = GetFootSpiralRowStep(m.EffectiveWidth);
            _spiralR0 = GetFootSpiralStartRadius(_spiralRowStep);
            _spiralCenterDir = (_startAnchorPos - centre).normalized;
            BuildSpiralBasis(_spiralCenterDir, out _spiralE1, out _spiralE2);

            Vector3 pDir = (playerPos - centre).normalized;
            Vector3 off = (pDir - _spiralCenterDir * Vector3.Dot(pDir, _spiralCenterDir)) * _spiralSphereRadius;
            float u = Vector3.Dot(off, _spiralE1);
            float v = Vector3.Dot(off, _spiralE2);
            if (u * u + v * v > 1.0f)
            {
                _spiralStartAngle = Mathf.Atan2(v, u);
            }
            else
            {
                Vector3 fwd = walker.transform.forward;
                float fu = Vector3.Dot(fwd, _spiralE1);
                float fv = Vector3.Dot(fwd, _spiralE2);
                _spiralStartAngle = (fu * fu + fv * fv > 0.001f) ? Mathf.Atan2(fv, fu) : 0f;
            }

            _spiralDirSign = 1f;
            _spiralProgressRad = 0f;
            _spiralBestProgressRad = 0f;
            _spiralEntered = false;
            _spiralCurrentR = _spiralR0;
            _spiralLoopCount = 1;
            _baseRingDepth = 1;

            var excluded = BeltExclusion(world, centre);

            // Pre-skip already-clean or belt/structure inner arc up to 250m
            float b = _spiralRowStep / (2f * Mathf.PI);
            float scanRad = 0f;
            float scannedArc = 0f;
            while (scannedArc < 250.0f)
            {
                float rr = _spiralR0 + b * scanRad;
                float th = _spiralStartAngle + _spiralDirSign * scanRad;
                Vector3 wp = SpiralWorldPos(world, rr, th, out Vector3 sDir, out bool onStruct);
                bool usable = !onStruct;
                if (usable && world.Regions != null)
                {
                    try
                    {
                        int rid = world.Regions.Find(sDir);
                        if (rid >= 0 && ((excluded != null && excluded.Contains(rid)) || IsAuthoritativelyComplete(world, rid)))
                        {
                            usable = false;
                        }
                    }
                    catch { }
                }
                if (usable)
                {
                    try { usable = world.VisibleDustHeight(wp) > 0.003f; } catch { }
                }
                if (usable) break;

                scanRad += 1.5f / Mathf.Max(rr, 1.0f);
                scannedArc += 1.5f;
            }
            if (scanRad > 0.5f && scannedArc < 250.0f)
            {
                _spiralProgressRad = scanRad;
                _spiralBestProgressRad = scanRad;
                _spiralEntered = true;
                _spiralCurrentR = _spiralR0 + b * scanRad;
                _spiralLoopCount = Mathf.FloorToInt(scanRad / (2f * Mathf.PI)) + 1;
                _baseRingDepth = _spiralLoopCount;
            }

            try
            {
                if (world.Regions != null)
                {
                    _currentRegionId = world.Regions.Find((playerPos - centre).normalized);
                }
            }
            catch { }

            _spiralInitialized = true;
            _spiralProgressAt = Time.unscaledTime;
            ResetStuckState(playerPos);
            _log.LogInfo($"Built foot outward spiral: r0={_spiralR0:F1}m step={_spiralRowStep:F2}m (2% overlap) tool={m.ToolName} effW={m.EffectiveWidth:F2}m");
            SaveFootSpiralCheckpoint(force: true);
        }

        public void SaveFootSpiralCheckpoint(bool force = false)
        {
            if (!_spiralInitialized || _hexCleanupMode) return;
            float now = Time.unscaledTime;
            if (!force && (now < _nextCheckpointSaveAt || Mathf.Abs(_spiralProgressRad - _lastSavedProgressRad) < 0.05f))
                return;

            try
            {
                string dir = Path.GetDirectoryName(FootCheckpointPath);
                if (!string.IsNullOrEmpty(dir) && !Directory.Exists(dir)) Directory.CreateDirectory(dir);

                var ic = CultureInfo.InvariantCulture;
                string F3(Vector3 v) => string.Create(ic, $"{v.x:G9},{v.y:G9},{v.z:G9}");
                string[] lines =
                {
                    "active=1",
                    $"anchorPos={F3(_startAnchorPos)}",
                    $"centerDir={F3(_spiralCenterDir)}",
                    $"e1={F3(_spiralE1)}",
                    $"e2={F3(_spiralE2)}",
                    string.Create(ic, $"sphereRadius={_spiralSphereRadius:G9}"),
                    string.Create(ic, $"r0={_spiralR0:G9}"),
                    string.Create(ic, $"rowStep={_spiralRowStep:G9}"),
                    string.Create(ic, $"startAngle={_spiralStartAngle:G9}"),
                    string.Create(ic, $"progressRad={_spiralProgressRad:G9}"),
                    string.Create(ic, $"dirSign={_spiralDirSign:G9}"),
                    string.Create(ic, $"lastPlanWidth={_plannedBrushWidth:G9}")
                };
                File.WriteAllLines(FootCheckpointPath, lines);
                _lastSavedProgressRad = _spiralProgressRad;
                _nextCheckpointSaveAt = now + 5.0f;
            }
            catch { }
        }

        public bool TryResumeFootSpiralCheckpoint(MoonWorld world, MoonWalker walker, MoonBrush brush, MoonDustInventory inventory)
        {
            if (world == null || walker == null) return false;
            Vector3 playerPos = walker.transform.position;
            float now = Time.unscaledTime;

            if (_spiralInitialized)
            {
                Vector3 spiralAnchor = world.transform.position + _spiralCenterDir * _spiralSphereRadius;
                float maxRange = Mathf.Max(300f, _spiralCurrentR + 150f);
                if (Vector3.Distance(playerPos, spiralAnchor) <= maxRange)
                {
                    _startAnchorPos = spiralAnchor;
                    _hasStartAnchor = true;
                    _hexCleanupMode = false;
                    _mode = SweepMode.Spiral;
                    ResetStuckState(playerPos);
                    _spiralProgressAt = now;
                    _log.LogInfo($"Resumed in-memory foot spiral: R={_spiralCurrentR:F1}m L{_spiralLoopCount} progress={_spiralProgressRad:F2}rad");
                    return true;
                }
                return false;
            }

            if (!File.Exists(FootCheckpointPath)) return false;

            try
            {
                var ic = CultureInfo.InvariantCulture;
                var map = new Dictionary<string, string>(StringComparer.OrdinalIgnoreCase);
                foreach (string rawLine in File.ReadAllLines(FootCheckpointPath))
                {
                    if (string.IsNullOrWhiteSpace(rawLine)) continue;
                    int eq = rawLine.IndexOf('=');
                    if (eq <= 0) continue;
                    map[rawLine.Substring(0, eq).Trim()] = rawLine.Substring(eq + 1).Trim();
                }

                if (!map.TryGetValue("active", out string act) || act != "1") return false;

                bool ParseV3(string key, out Vector3 v)
                {
                    v = Vector3.zero;
                    if (!map.TryGetValue(key, out string s)) return false;
                    string[] p = s.Split(',');
                    if (p.Length != 3) return false;
                    return float.TryParse(p[0], NumberStyles.Float, ic, out v.x)
                        && float.TryParse(p[1], NumberStyles.Float, ic, out v.y)
                        && float.TryParse(p[2], NumberStyles.Float, ic, out v.z);
                }

                bool ParseF(string key, out float f)
                {
                    f = 0f;
                    return map.TryGetValue(key, out string s) && float.TryParse(s, NumberStyles.Float, ic, out f);
                }

                if (!ParseV3("anchorPos", out Vector3 anchorPos) ||
                    !ParseV3("centerDir", out Vector3 centerDir) ||
                    !ParseV3("e1", out Vector3 e1) ||
                    !ParseV3("e2", out Vector3 e2) ||
                    !ParseF("sphereRadius", out float sphereRadius) ||
                    !ParseF("r0", out float r0) ||
                    !ParseF("rowStep", out float rowStep) ||
                    !ParseF("startAngle", out float startAngle) ||
                    !ParseF("progressRad", out float progressRad) ||
                    !ParseF("dirSign", out float dirSign))
                {
                    return false;
                }

                if (centerDir.sqrMagnitude < 0.1f || e1.sqrMagnitude < 0.1f || e2.sqrMagnitude < 0.1f ||
                    sphereRadius <= 100f || r0 <= 0.3f || rowStep <= 0.2f || progressRad < 0f)
                {
                    return false;
                }

                float b = rowStep / (2f * Mathf.PI);
                float currentR = r0 + b * progressRad;
                if (Vector3.Distance(playerPos, anchorPos) > Mathf.Max(300f, currentR + 150f))
                {
                    return false;
                }

                var m = ResolveToolMetrics(world, brush, inventory);
                LastToolMetrics = m;
                _plannedToolName = m.ToolName;
                _plannedBrushWidth = m.EffectiveWidth;
                _plannedCoreWidth = m.CoreWidth;
                _lookAheadDist = Mathf.Clamp(m.Reach * 0.55f, 1.8f, 3.5f);
                _pitchBias = 0f;

                _hexCleanupMode = false;
                _mode = SweepMode.Spiral;
                _startAnchorPos = anchorPos;
                _hasStartAnchor = true;
                _spiralCenterDir = centerDir.normalized;
                _spiralE1 = e1.normalized;
                _spiralE2 = e2.normalized;
                _spiralSphereRadius = sphereRadius;
                _spiralR0 = r0;
                if (_anchorLabel != "F7") _anchorLabel = "F8";

            _spiralRowStep = GetFootSpiralRowStep(m.EffectiveWidth);
                _spiralStartAngle = startAngle;
                _spiralProgressRad = progressRad;
                _spiralBestProgressRad = progressRad;
                _spiralDirSign = dirSign >= 0f ? 1f : -1f;
                _spiralEntered = true;

                float bCur = _spiralRowStep / (2f * Mathf.PI);
                _spiralCurrentR = _spiralR0 + bCur * _spiralProgressRad;
                _spiralLoopCount = Mathf.FloorToInt(_spiralProgressRad / (2f * Mathf.PI)) + 1;
                _baseRingDepth = _spiralLoopCount;

                _spiralInitialized = true;
                _spiralProgressAt = now;
                _lastSavedProgressRad = _spiralProgressRad;
                ResetStuckState(playerPos);

                Vector3 targetPt = SpiralWorldPos(world, _spiralCurrentR, _spiralStartAngle + _spiralDirSign * _spiralProgressRad, out _, out _);
                float distToPt = Vector3.Distance(playerPos, targetPt);
                _log.LogInfo($"Resumed disk foot spiral checkpoint: R={_spiralCurrentR:F1}m L{_spiralLoopCount} progress={_spiralProgressRad:F2}rad dist={distToPt:F1}m");
                return true;
            }
            catch
            {
                return false;
            }
        }

        public void StartHexCleanupMode(MoonWorld world, MoonWalker walker, MoonBrush brush, MoonDustInventory inventory)
        {
            if (world == null || walker == null) return;

            SaveFootSpiralCheckpoint(force: true);
            _hexCleanupMode = true;
            Vector3 playerPos = walker.transform.position;
            Vector3 centre = world.transform.position;
            SetStartAnchor(playerPos);
            _finishedRegions.Clear();

            var excluded = BeltExclusion(world, centre);
            int regionId = -1;
            try
            {
                if (world.Regions != null)
                {
                    int curRid = world.Regions.Find((playerPos - centre).normalized);
                    if (curRid >= 0 && curRid < world.Regions.Count)
                    {
                        bool stationGround = false;
                        try { stationGround = world.IsStationGround(curRid); } catch { }
                        bool inBelt = excluded != null && excluded.Contains(curRid);
                        if (!stationGround && !inBelt && !IsAuthoritativelyComplete(world, curRid))
                        {
                            regionId = curRid;
                            _baseRingDepth = 1;
                        }
                    }
                }
            }
            catch { }

            if (regionId < 0)
            {
                regionId = _planner.PickNextRegion(world, centre, _startAnchorPos, playerPos, _finishedRegions, out _baseRingDepth, excluded);
            }

            StartRegion(world, walker, brush, inventory, regionId);
            _log.LogInfo($"Started on-foot Hex Cleanup mode (F6) at hex #{regionId}");
        }

        public void EnsurePlan(MoonWorld world, MoonWalker walker, MoonBrush brush, MoonDustInventory inventory, bool keepExistingIfClose)
        {
            if (world == null || walker == null) return;
            Vector3 playerPos = walker.transform.position;
            Vector3 centre = world.transform.position;
            float radius = Vector3.Distance(playerPos, centre);

            if (!_hexCleanupMode)
            {
                if (keepExistingIfClose && _spiralInitialized)
                {
                    ResetStuckState(playerPos);
                    _spiralProgressAt = Time.unscaledTime;
                    return;
                }
                StartFootSpiral(world, walker, brush, inventory);
                return;
            }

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
            if (_anchorLabel != "F7")
            {
                try
                {
                    int anchor = world.Regions.Find((_startAnchorPos - centre).normalized);
                    if (anchor >= 0) copy.Remove(anchor);
                }
                catch { }
            }
            return copy.Count > 0 ? copy : null;
        }

        public void OnResumedFromDelivery(MoonWalker walker, MoonDustInventory inventory)
        {
            float now = Time.unscaledTime;
            if (walker != null) ResetStuckState(walker.transform.position);
            _lastObservedKg = inventory != null ? inventory.Kilograms : 0.0;
            if (!_hexCleanupMode && _mode == SweepMode.Spiral)
            {
                _spiralProgressAt = now;
                return;
            }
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

            float now = Time.unscaledTime;
            var liveMetrics = ResolveToolMetrics(world, brush, inventory);
            LastToolMetrics = liveMetrics;

            if (!_hexCleanupMode)
            {
                if (!_spiralInitialized)
                {
                    StartFootSpiral(world, walker, brush, inventory);
                    if (!_spiralInitialized) return;
                }

                if (liveMetrics.ToolName != _plannedToolName || Mathf.Abs(liveMetrics.EffectiveWidth - _plannedBrushWidth) > 0.08f)
                {
                    _log.LogInfo($"Foot tool/width changed: {_plannedToolName}({_plannedBrushWidth:F2}m) -> {liveMetrics.ToolName}({liveMetrics.EffectiveWidth:F2}m), updating foot spiral");
                    _plannedToolName = liveMetrics.ToolName;
                    _plannedBrushWidth = liveMetrics.EffectiveWidth;
                    _plannedCoreWidth = liveMetrics.CoreWidth;
                    _lookAheadDist = Mathf.Clamp(liveMetrics.Reach * 0.55f, 1.8f, 3.5f);
                    _spiralRowStep = GetFootSpiralRowStep(liveMetrics.EffectiveWidth);
                    _spiralR0 = Mathf.Max(GetFootSpiralStartRadius(_spiralRowStep), _spiralCurrentR);
                    _spiralStartAngle = _spiralStartAngle + _spiralDirSign * _spiralProgressRad;
                    _spiralProgressRad = 0f;
                    _spiralBestProgressRad = 0f;
                    _spiralProgressAt = now;
                }

                try
                {
                    if (world.Regions != null)
                    {
                        int rid = world.Regions.Find((walker.transform.position - world.transform.position).normalized);
                        if (rid >= 0) _currentRegionId = rid;
                    }
                }
                catch { }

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

                TickFootSpiral(world, walker, brush, inventory, dt, now);
                return;
            }

            if (_currentRegionId < 0 || (_mode == SweepMode.Lanes && _lanes.Count == 0 && _dustGrid.Count == 0))
            {
                EnsurePlan(world, walker, brush, inventory, keepExistingIfClose: false);
                if (_lanes.Count == 0 && _dustGrid.Count == 0) return;
            }

            if (liveMetrics.ToolName != _plannedToolName || Mathf.Abs(liveMetrics.EffectiveWidth - _plannedBrushWidth) > 0.08f)
            {
                _log.LogInfo($"Tool/width changed: {_plannedToolName}({_plannedBrushWidth:F2}m) -> {liveMetrics.ToolName}({liveMetrics.EffectiveWidth:F2}m, core={liveMetrics.CoreWidth:F2}m), replanning hex #{_currentRegionId}");
                StartRegion(world, walker, brush, inventory, _currentRegionId);
                return;
            }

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

        private void TickFootSpiral(MoonWorld world, MoonWalker walker, MoonBrush brush, MoonDustInventory inventory, float dt, float now)
        {
            Vector3 playerPos = walker.transform.position;
            Vector3 centre = world.transform.position;
            Vector3 pDir = (playerPos - centre).normalized;
            Vector3 off = (pDir - _spiralCenterDir * Vector3.Dot(pDir, _spiralCenterDir)) * _spiralSphereRadius;
            float u = Vector3.Dot(off, _spiralE1);
            float v = Vector3.Dot(off, _spiralE2);
            float rVeh = Mathf.Sqrt(u * u + v * v);
            float phi = Mathf.Atan2(v, u);

            if (!_spiralEntered)
            {
                if (rVeh < _spiralR0 - 0.5f)
                {
                    Vector3 entryTarget = SpiralWorldPos(world, _spiralR0, _spiralStartAngle, out _, out _);
                    UpdateStuckRecovery(walker, playerPos, now);
                    DriveTowards(world, walker, brush, entryTarget, sweep: true, dt: dt);
                    return;
                }

                _spiralEntered = true;
                _spiralStartAngle = phi;
                _spiralProgressRad = 0f;
                _spiralBestProgressRad = 0f;
                _spiralProgressAt = now;

                Vector3 tCCW = (-_spiralE1 * Mathf.Sin(phi) + _spiralE2 * Mathf.Cos(phi)).normalized;
                _spiralDirSign = Vector3.Dot(walker.transform.forward, tCCW) >= 0f ? 1f : -1f;
            }

            float b = _spiralRowStep / (2f * Mathf.PI);
            float curTheta = _spiralStartAngle + _spiralDirSign * _spiralProgressRad;
            float rTarget = _spiralR0 + b * _spiralProgressRad;
            Vector3 spiralPt = SpiralWorldPos(world, rTarget, curTheta, out _, out _);
            float distToSpiralPt = Vector3.Distance(playerPos, spiralPt);

            if (distToSpiralPt <= 8.0f && Mathf.Abs(rVeh - rTarget) <= 6.0f)
            {
                float delta = Mathf.DeltaAngle(curTheta * Mathf.Rad2Deg, phi * Mathf.Rad2Deg) * Mathf.Deg2Rad;
                float fwdDelta = delta * _spiralDirSign;
                if (fwdDelta > 0f && fwdDelta < 1.4f)
                {
                    _spiralProgressRad += fwdDelta;
                    curTheta = _spiralStartAngle + _spiralDirSign * _spiralProgressRad;
                    rTarget = _spiralR0 + b * _spiralProgressRad;
                }
            }

            var excluded = BeltExclusion(world, centre);

            bool IsArcSampleBlocked(float progressRad, out bool dirty)
            {
                dirty = false;
                float th = _spiralStartAngle + _spiralDirSign * progressRad;
                float rr = _spiralR0 + b * progressRad;
                Vector3 wp = SpiralWorldPos(world, rr, th, out Vector3 sDir, out bool onStruct);
                if (onStruct) return true;
                try
                {
                    if (world.Regions != null)
                    {
                        int rid = world.Regions.Find(sDir);
                        if (rid >= 0 && excluded != null && excluded.Contains(rid)) return true;
                        if (rid >= 0 && IsAuthoritativelyComplete(world, rid))
                        {
                            dirty = false;
                            return false;
                        }
                    }
                }
                catch { }
                try { dirty = world.VisibleDustHeight(wp) > 0.003f; } catch { dirty = true; }
                return false;
            }

            bool NeedSkipAhead(float baseProgRad)
            {
                float rr0 = _spiralR0 + b * baseProgRad;
                float rad3m = 3.0f / Mathf.Max(rr0, 1.5f);
                if (IsArcSampleBlocked(baseProgRad, out bool d0) || IsArcSampleBlocked(baseProgRad + rad3m, out _))
                    return true;
                if (d0) return false;
                for (int s = 1; s <= 4; s++)
                {
                    float sRad = (s * 3.0f) / Mathf.Max(rr0, 1.5f);
                    if (!IsArcSampleBlocked(baseProgRad + sRad, out bool ds) && ds)
                        return false;
                }
                return true;
            }

            if (NeedSkipAhead(_spiralProgressRad))
            {
                float scanRad = _spiralProgressRad;
                float scannedArc = 0f;
                while (scannedArc < 160.0f)
                {
                    float rrScan = _spiralR0 + b * scanRad;
                    float stepRad = 1.5f / Mathf.Max(rrScan, 1.5f);
                    scanRad += stepRad;
                    scannedArc += 1.5f;
                    if (!IsArcSampleBlocked(scanRad, out bool dirtySample) && dirtySample)
                    {
                        _spiralProgressRad = scanRad;
                        _spiralBestProgressRad = Mathf.Max(_spiralBestProgressRad, _spiralProgressRad);
                        _spiralProgressAt = now;
                        break;
                    }
                }
                if (scannedArc >= 160.0f)
                {
                    _spiralProgressRad = scanRad;
                }
                curTheta = _spiralStartAngle + _spiralDirSign * _spiralProgressRad;
                rTarget = _spiralR0 + b * _spiralProgressRad;
            }

            if (_spiralProgressRad > _spiralBestProgressRad + 0.05f)
            {
                _spiralBestProgressRad = _spiralProgressRad;
                _spiralProgressAt = now;
            }
            else if (now - _spiralProgressAt > 7.0f)
            {
                _spiralProgressRad += Mathf.Clamp(3.0f / Mathf.Max(rTarget, 1.5f), 0.2f, 0.9f);
                _spiralProgressAt = now;
                curTheta = _spiralStartAngle + _spiralDirSign * _spiralProgressRad;
                rTarget = _spiralR0 + b * _spiralProgressRad;
            }

            _spiralCurrentR = rTarget;
            _spiralLoopCount = Mathf.FloorToInt(_spiralProgressRad / (2f * Mathf.PI)) + 1;
            _baseRingDepth = _spiralLoopCount;
            SaveFootSpiralCheckpoint(force: false);

            spiralPt = SpiralWorldPos(world, rTarget, curTheta, out _, out _);
            distToSpiralPt = Vector3.Distance(playerPos, spiralPt);

            if (distToSpiralPt > 6.0f)
            {
                UpdateStuckRecovery(walker, playerPos, now);
                DriveTowards(world, walker, brush, spiralPt, sweep: false, dt: dt);
                return;
            }

            SetTestMode(walker, true, _log);

            Vector3 sphereOff = playerPos - centre;
            Vector3 sphereUp = sphereOff.sqrMagnitude > 1f ? sphereOff.normalized : walker.transform.up;
            float cosT = Mathf.Cos(curTheta);
            float sinT = Mathf.Sin(curTheta);
            Vector3 rVec = _spiralE1 * cosT + _spiralE2 * sinT;
            rVec -= sphereUp * Vector3.Dot(rVec, sphereUp);
            rVec = rVec.sqrMagnitude > 0.0001f ? rVec.normalized : _spiralE1;

            Vector3 tVec = (_spiralE1 * (-sinT) + _spiralE2 * cosT) * _spiralDirSign;
            tVec -= sphereUp * Vector3.Dot(tVec, sphereUp);
            tVec = tVec.sqrMagnitude > 0.0001f ? tVec.normalized : _spiralE2;

            Vector3 spiralTangent = (rTarget * tVec + b * rVec).normalized;
            float radialErr = rTarget - rVeh;
            float radialCorrRad = Mathf.Clamp(Mathf.Atan2(2.2f * radialErr, 3.0f), -0.85f, 0.85f);
            Vector3 desiredDir = (Mathf.Cos(radialCorrRad) * spiralTangent + Mathf.Sin(radialCorrRad) * rVec).normalized;

            Vector3 moveDir = ComputeAvoidanceDirection(walker, desiredDir, sphereUp, 2.8f, out bool obstacleHit, out bool needJump);

            float idealAhead = Mathf.Clamp(rTarget * 0.30f, 1.35f, 2.30f);
            bool contact = brush != null && brush.HasTarget && (brush.BrushInContact || brush.Sweeping);
            Vector3 eye = walker.viewCamera != null
                ? walker.viewCamera.transform.position
                : playerPos + sphereUp * walker.eyeOffset;
            float curveLook = Mathf.Clamp(_lookAheadDist, 1.05f, Mathf.Max(1.05f, idealAhead));
            float aimArcRad = _spiralProgressRad + curveLook / Mathf.Max(rTarget, 1.5f);
            Vector3 aimCurvePt = SpiralWorldPos(world, _spiralR0 + b * aimArcRad, _spiralStartAngle + _spiralDirSign * aimArcRad, out _, out _);
            Vector3 rawGroundTarget = !obstacleHit
                ? aimCurvePt
                : (playerPos + moveDir * _lookAheadDist);

            _currentLockedAngle = 0f;
            Vector3 look = ComputeSlopeAwareAim(world, centre, playerPos, eye, sphereUp, rawGroundTarget, moveDir, idealAhead, contact, dt);
            walker.TestLook(look);
            if (brush != null) { LockBrushAngle(brush, 0f); try { brush.TestSweep = true; } catch { } }

            UpdateStuckRecovery(walker, playerPos, now);

            if (!obstacleHit && now < _strafeUntil)
            {
                walker.TestMove = new Vector2(0.7f * _strafeDir, 0.7f);
            }
            else if (!contact && _noTargetTimer > 0.06f && !obstacleHit)
            {
                walker.TestMove = new Vector2(0f, 0.30f);
            }
            else
            {
                walker.TestMove = new Vector2(0f, 1f);
            }
            walker.TestJump = needJump || (now < _jumpUntil);
        }

        private Vector3 ComputeSlopeAwareAim(
            MoonWorld world,
            Vector3 worldCentre,
            Vector3 playerPos,
            Vector3 eye,
            Vector3 sphereUp,
            Vector3 targetGroundPt,
            Vector3 moveDir,
            float idealAhead,
            bool contact,
            float dt)
        {
            if (contact)
            {
                _noTargetTimer = 0f;
                _lookAheadDist = Mathf.MoveTowards(_lookAheadDist, idealAhead, dt * 3.0f);
                _pitchBias = Mathf.MoveTowards(_pitchBias, 0.0f, dt * 3.0f);
            }
            else
            {
                _noTargetTimer += dt;
                float scanT = Mathf.PingPong(_noTargetTimer * 3.2f, 1.0f);
                _lookAheadDist = Mathf.Lerp(1.05f, Mathf.Max(2.4f, idealAhead + 0.5f), scanT);
                _pitchBias = Mathf.Lerp(0.0f, 0.38f, scanT);
            }

            Vector3 groundAim = ProbeSurfaceAt(world, worldCentre, targetGroundPt, playerPos);
            float slopeDy = Vector3.Dot(groundAim - playerPos, sphereUp);
            if (slopeDy < -0.20f)
            {
                float pullAhead = Mathf.Clamp(idealAhead + slopeDy * 0.75f, 1.05f, idealAhead);
                groundAim = ProbeSurfaceAhead(world, worldCentre, playerPos, moveDir, pullAhead);
            }

            float maxAimDist = Mathf.Max(2.5f, LastToolMetrics.Reach * 0.82f);
            if (Vector3.Distance(eye, groundAim) > maxAimDist)
            {
                float safePull = Mathf.Clamp(LastToolMetrics.Reach * 0.50f, 1.1f, idealAhead);
                groundAim = ProbeSurfaceAhead(world, worldCentre, playerPos, moveDir, safePull);
            }

            if (!contact && _noTargetTimer > 0.05f)
            {
                groundAim = ProbeSurfaceAhead(world, worldCentre, playerPos, moveDir, _lookAheadDist);
            }

            Vector3 aimVec = groundAim - eye;
            if (aimVec.sqrMagnitude < 0.0001f) aimVec = moveDir - sphereUp * 0.7f;
            else aimVec.Normalize();

            return _pitchBias > 0.001f ? (aimVec - sphereUp * _pitchBias).normalized : aimVec;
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
            Vector3 eye = walker.viewCamera != null
                ? walker.viewCamera.transform.position
                : playerPos + up * walker.eyeOffset;
            Vector3 worldCentre = world != null ? world.transform.position : Vector3.zero;

            float aimAlong = Mathf.Clamp(Mathf.Min(_laneBrushSweptTo + 1.6f, along + Mathf.Clamp(_lookAheadDist, 1.05f, idealAhead)), 0f, laneLen);
            Vector3 rawLaneTarget = !obstacleHit
                ? (_activeLaneStart + laneDir * aimAlong)
                : (playerPos + moveDir * _lookAheadDist);

            _currentLockedAngle = 0f;
            Vector3 look = ComputeSlopeAwareAim(world, worldCentre, playerPos, eye, up, rawLaneTarget, moveDir, idealAhead, contact, dt);
            walker.TestLook(look);
            if (brush != null) { LockBrushAngle(brush, 0f); try { brush.TestSweep = true; } catch { } }

            UpdateStuckRecovery(walker, playerPos, now);

            if (!obstacleHit && now < _strafeUntil)
            {
                walker.TestMove = new Vector2(0.7f * _strafeDir, 0.7f);
            }
            else if (!contact && _noTargetTimer > 0.06f && !obstacleHit)
            {
                walker.TestMove = new Vector2(0f, 0.30f);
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
                if (brush != null) { LockBrushAngle(brush, 0f); try { brush.TestSweep = true; } catch { } }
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
