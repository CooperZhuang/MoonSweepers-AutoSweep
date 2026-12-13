using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using BepInEx.Logging;
using MoonCleaners;
using UnityEngine;

namespace MoonAutoSweep
{
    public sealed class VehicleController
    {
        private static readonly float[] AvoidAngles = { 30f, -30f, 60f, -60f, 90f, -90f, 120f, -120f };

        private enum VehMode
        {
            Spiral,
            MopUp
        }

        private readonly HexPlanner _planner;
        private readonly ManualLogSource _log;

        private VehMode _mode = VehMode.Spiral;
        private int _currentRegionId = -1;
        private int _baseRingDepth = 1;
        private Vector3 _startAnchorPos;
        private bool _hasStartAnchor;
        private string _anchorLabel = "F8";
        private float _lastPlanWidth = 2.5f;

        private bool _spiralInitialized;
        private Vector3 _spiralCenterDir;
        private Vector3 _spiralE1;
        private Vector3 _spiralE2;
        private float _spiralSphereRadius = 2000f;
        private float _spiralR0 = 9.0f;
        private float _spiralRowStep = 2.4f;
        private float _spiralStartAngle;
        private float _spiralProgressRad;
        private float _spiralDirSign = 1f;
        private bool _spiralEntered;
        private float _spiralCurrentR;
        private int _spiralLoopCount = 1;
        private HashSet<int> _spiralBeltRegions = new HashSet<int>();
        private float _spiralBeltRefreshAt;
        private float _spiralProgressAt;
        private float _spiralBestProgressRad;
        private static readonly string CheckpointPath = Path.Combine(BepInEx.Paths.ConfigPath, "MoonAutoSweep_spiral.txt");
        private float _nextCheckpointSaveAt;
        private float _lastSavedProgressRad = -1f;
        private float _nextCrestLogAt;

        private readonly HashSet<int> _spiralVisitedRegions = new HashSet<int>();
        private readonly List<Vector3> _airborneMissedSpots = new List<Vector3>();
        private List<SweepLane> _mopLanes = new List<SweepLane>();
        private int _mopLaneIndex;
        private Vector3 _mopStart;
        private Vector3 _mopEnd;
        private float _mopBestAlong;
        private float _mopProgressAt;
        private float _mopApproachBestDist = float.MaxValue;
        private bool _findNewOpenCenterAfterUnload;

        private bool _unloading;
        private Vector3 _unloadTargetPos;
        private Vector3 _unloadApproachPos;
        private Vector3 _unloadRampOutDir;
        private bool _reachedUnloadApproach;
        private bool _unloadRampRefinedNear;
        private string _unloadTargetLabel = "None";
        private int _unloadGarageId = -1;
        private MoonGarage _unloadGarage;
        private float _unloadPadEnteredAt;
        private float _unloadBestDist = float.MaxValue;
        private float _unloadProgressAt;

        private Vector3 _stuckCheckPos;
        private float _stuckCheckAt;
        private float _reverseUntil;
        private float _reverseSign = 1f;
        private bool _needReplan;
        private float _avoidSign = 1f;
        private float _nextCleanToggleAt;

        private List<Vector3> _navPath = new List<Vector3>();
        private int _navIndex;
        private Vector3 _navGoal;
        private float _navBuiltAt;
        private int _consecutiveReverses;
        private float _navWpBestDist = float.MaxValue;
        private float _navWpProgressAt;

        public int CurrentRegionId => _currentRegionId;
        public int ClusterCount => 0;
        public int BaseRingDepth => _baseRingDepth;
        public string AnchorShortTag => _anchorLabel == "F7" ? "F7" : (_anchorLabel == "Auto" ? "A" : (_hasStartAnchor ? "F8" : (_anchorLabel.StartsWith("Garage") ? "G" : "B")));
        public bool IsUnloading => _unloading;
        public string UnloadLabel => _unloadTargetLabel;
        public float CleaningWidth => _lastPlanWidth;
        public bool Boosting { get; private set; }
        public string ModeLabel
        {
            get
            {
                if (_unloading) return $"Unload({_unloadTargetLabel})";
                if (_mode == VehMode.MopUp) return $"MopUp {Mathf.Min(_mopLaneIndex + 1, Mathf.Max(1, _mopLanes.Count))}/{_mopLanes.Count}";
                return $"Spiral R={_spiralCurrentR:F1}m L{_spiralLoopCount}";
            }
        }

        public VehicleController(HexPlanner planner, ManualLogSource log)
        {
            _planner = planner;
            _log = log;
        }

        public static void ReleaseControls(MoonPrototypeVehicle veh)
        {
            if (veh == null) return;
            try { veh.TestDrive(0f, 0f, false, false); } catch { }
            try { veh._Autopilot_k__BackingField = false; } catch { }
        }

        public void SetStartAnchor(Vector3 pos)
        {
            _startAnchorPos = pos;
            _hasStartAnchor = true;
            _anchorLabel = "F8";
        }

        public void ResetPlan()
        {
            _mode = VehMode.Spiral;
            _currentRegionId = -1;
            _baseRingDepth = 1;
            _hasStartAnchor = false;
            _spiralInitialized = false;
            _spiralEntered = false;
            _spiralProgressRad = 0f;
            _spiralBestProgressRad = 0f;
            _spiralCurrentR = 0f;
            _spiralLoopCount = 1;
            _spiralBeltRegions.Clear();
            _spiralVisitedRegions.Clear();
            _airborneMissedSpots.Clear();
            _mopLanes.Clear();
            _mopLaneIndex = 0;
            _findNewOpenCenterAfterUnload = false;
            _unloading = false;
            _reachedUnloadApproach = false;
            _unloadGarageId = -1;
            _unloadGarage = null;
            _unloadPadEnteredAt = 0f;
            _needReplan = false;
            Boosting = false;
            _reverseUntil = 0f;
            _stuckCheckAt = 0f;
            _navPath.Clear();
            _navIndex = 0;
            _consecutiveReverses = 0;
        }

        private static float GetSpiralStartRadius(float cleanW) => cleanW >= 2.4f ? 9.0f : (cleanW >= 1.7f ? 7.0f : 4.5f);

        private static float GetSpiralRowStep(float cleanW) => Mathf.Clamp(cleanW * 0.98f, 0.35f, 5.5f);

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

        private static HashSet<int> BuildExpandedBeltRegions(MoonWorld world, Vector3 anchorPos, bool keepAnchorHex = true)
        {
            var beltRegions = HexPlanner.CollectConveyorRegions(world);
            var expandedBelt = new HashSet<int>(beltRegions);
            try
            {
                if (world != null && world.Regions != null)
                {
                    foreach (var id in beltRegions)
                    {
                        if (id < 0 || id >= world.Regions.Count) continue;
                        int n = world.Regions.NeighbourCount(id);
                        for (int k = 0; k < n; k++)
                        {
                            int nb = world.Regions.Neighbour(id, k);
                            if (nb >= 0 && nb < world.Regions.Count) expandedBelt.Add(nb);
                        }
                    }
                    if (keepAnchorHex)
                    {
                        var anchorDir = (anchorPos - world.transform.position).normalized;
                        int anchorRegion = world.Regions.Find(anchorDir);
                        if (anchorRegion >= 0) expandedBelt.Remove(anchorRegion);
                    }
                }
            }
            catch { }
            return expandedBelt;
        }

        public void EnsurePlan(MoonWorld world, MoonPrototypeVehicle veh, bool keepExistingIfClose)
        {
            if (world == null || veh == null) return;

            float curW = _lastPlanWidth;
            try { if (veh.CleaningWidth > 0.2f) curW = veh.CleaningWidth; } catch { }

            if (keepExistingIfClose && _spiralInitialized && Mathf.Abs(curW - _lastPlanWidth) <= 0.15f)
            {
                _stuckCheckPos = veh.transform.position;
                _stuckCheckAt = Time.unscaledTime + 1.5f;
                _spiralProgressAt = Time.unscaledTime;
                return;
            }

            StartSpiral(world, veh);
        }

        // F7: jump directly to an open 3-ring area where >=90% of hexes have dust and no belt obstruction.
        public bool JumpToBestOpenSpiral(MoonWorld world, MoonPrototypeVehicle veh)
        {
            if (world == null || veh == null) return false;
            _unloading = false;
            _mode = VehMode.Spiral;
            _findNewOpenCenterAfterUnload = false;
            _navPath.Clear();
            _navIndex = 0;

            if (PickBestOpenSpiralCenter(world, veh.transform.position, GetTargetMegaRings(veh), out Vector3 bestCenter, out int openCount, out int totalCount, out float dirtyRatio, out int chosenRings))
            {
                SetStartAnchor(bestCenter);
                _anchorLabel = "F7";
                StartSpiral(world, veh);
                _log.LogInfo($"F7 jump to 90%+ dirty open zone: pos=({bestCenter.x:F1},{bestCenter.z:F1}) rings={chosenRings} openDirty={openCount}/{totalCount} ({dirtyRatio * 100f:F0}%) dist={Vector3.Distance(veh.transform.position, bestCenter):F1}m");
                return true;
            }

            _log.LogWarning("F7: no suitable open dirty zone found");
            return false;
        }

        // F9 (mounted): drive to the garage, unload, then return to the saved spot.
        public void BeginUnloadTrip(MoonWorld world, MoonPrototypeVehicle veh)
        {
            if (world == null || veh == null) return;
            BeginUnload(world, veh);
        }

        public bool IsUnloadTripActive => _unloading;

        public Vector3 UnloadTargetPos => _unloadTargetPos;

        public void DriveToward(MoonWorld world, MoonPrototypeVehicle veh, Vector3 target, float dt)
        {
            if (world == null || veh == null) return;
            DriveAlongNavPath(world, veh, target, working: false, allowBoost: true, dt: dt);
        }

        public void DriveToPoint(MoonPrototypeVehicle veh, Vector3 target, float dt)
        {
            if (veh == null) return;
            DriveVehicleTo(veh, target, working: false, allowBoost: false, dt: dt);
        }

        private static int CountLocalDirtyOpenHexes(MoonWorld world, Vector3 centerPos, HashSet<int> beltRegions)
        {
            if (world == null || world.Regions == null) return 1;
            var regions = world.Regions;
            Vector3 centre = world.transform.position;
            float sphereRadius = Mathf.Max(100f, Vector3.Distance(centerPos, centre));

            int cid = regions.Find((centerPos - centre).normalized);
            if (cid < 0 || cid >= regions.Count) return 0;

            var neighborhood = new HashSet<int> { cid };
            int n0 = regions.NeighbourCount(cid);
            for (int i = 0; i < n0; i++)
            {
                int nb1 = regions.Neighbour(cid, i);
                if (nb1 < 0 || nb1 >= regions.Count) continue;
                neighborhood.Add(nb1);
                int n1 = regions.NeighbourCount(nb1);
                for (int j = 0; j < n1; j++)
                {
                    int nb2 = regions.Neighbour(nb1, j);
                    if (nb2 >= 0 && nb2 < regions.Count) neighborhood.Add(nb2);
                }
            }

            int count = 0;
            foreach (int h in neighborhood)
            {
                if (beltRegions != null && beltRegions.Contains(h)) continue;
                bool complete = false;
                bool station = false;
                try { complete = world.IsRegionComplete(h); } catch { }
                try { station = world.IsStationGround(h); } catch { }
                if (complete || station) continue;

                Vector3 hDir = regions.Centers[h].normalized;
                Vector3 hPos = centre + hDir * sphereRadius;
                bool onStruct = false;
                try
                {
                    Vector3 surf = world.SurfaceAt(hDir, out _, out onStruct);
                    if (surf.sqrMagnitude > 1f) hPos = surf;
                }
                catch { }
                if (onStruct) continue;

                float visH = 0f;
                float prog = 0f;
                try { visH = world.VisibleDustHeight(hPos); } catch { }
                try { prog = world.RegionProgress(h); } catch { }
                if (visH > 0.003f || prog < 0.99f)
                {
                    count++;
                }
            }
            return count;
        }

        private void StartSpiral(MoonWorld world, MoonPrototypeVehicle veh)
        {
            if (world == null || veh == null) return;

            Vector3 vehPos = veh.transform.position;
            Vector3 centre = world.transform.position;
            _spiralSphereRadius = Mathf.Max(100f, Vector3.Distance(vehPos, centre));

            float w = 2.5f;
            try { if (veh.CleaningWidth > 0.2f) w = veh.CleaningWidth; } catch { }
            _lastPlanWidth = w;

            if (!_hasStartAnchor)
            {
                SetStartAnchor(vehPos);
            }

            _spiralR0 = GetSpiralStartRadius(w);
            _spiralRowStep = GetSpiralRowStep(w);
            bool fromF7 = _anchorLabel == "F7";
            _spiralBeltRegions = BuildExpandedBeltRegions(world, _startAnchorPos, keepAnchorHex: !fromF7);
            _spiralBeltRefreshAt = Time.unscaledTime + 20.0f;

            int localDirty = fromF7 ? 1 : CountLocalDirtyOpenHexes(world, _startAnchorPos, _spiralBeltRegions);
            if (!fromF7 && localDirty == 0 && PickBestOpenSpiralCenter(world, vehPos, GetTargetMegaRings(veh), out Vector3 bestCenter, out int openCount, out int totalCount, out float dirtyRatio, out int chosenRings))
            {
                SetStartAnchor(bestCenter);
                _anchorLabel = "Auto";
                _spiralBeltRegions = BuildExpandedBeltRegions(world, _startAnchorPos, keepAnchorHex: false);
                _log.LogInfo($"F8 area clean/blocked (localDirty=0), auto-selected open dirty center pos=({bestCenter.x:F1},{bestCenter.z:F1}) rings={chosenRings} openDirty={openCount}/{totalCount} ({dirtyRatio * 100f:F0}%)");
            }

            _spiralCenterDir = (_startAnchorPos - centre).normalized;
            BuildSpiralBasis(_spiralCenterDir, out _spiralE1, out _spiralE2);

            Vector3 vehDir = (vehPos - centre).normalized;
            Vector3 off = (vehDir - _spiralCenterDir * Vector3.Dot(vehDir, _spiralCenterDir)) * _spiralSphereRadius;
            float u = Vector3.Dot(off, _spiralE1);
            float v = Vector3.Dot(off, _spiralE2);
            if (u * u + v * v > 4.0f)
            {
                _spiralStartAngle = Mathf.Atan2(v, u);
            }
            else
            {
                Vector3 fwd = veh.transform.forward;
                float fu = Vector3.Dot(fwd, _spiralE1);
                float fv = Vector3.Dot(fwd, _spiralE2);
                _spiralStartAngle = (fu * fu + fv * fv > 0.001f) ? Mathf.Atan2(fv, fu) : 0f;
            }

            _spiralProgressRad = 0f;
            _spiralBestProgressRad = 0f;
            _spiralDirSign = 1f;
            _spiralEntered = false;
            _spiralCurrentR = _spiralR0;
            _spiralLoopCount = 1;
            _baseRingDepth = 1;

            // Pre-skip already-clean or belt-covered inner rings so F8 starts directly on real dust
            float b = _spiralRowStep / (2f * Mathf.PI);
            float scanRad = 0f;
            float scannedArc = 0f;
            while (scannedArc < 500.0f)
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
                        if (rid >= 0 && (_spiralBeltRegions.Contains(rid) || world.IsRegionComplete(rid)))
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
                if (usable)
                {
                    break;
                }
                scanRad += 3.0f / Mathf.Max(rr, 4.0f);
                scannedArc += 3.0f;
            }
            if (scanRad > 0.5f && scannedArc < 500.0f)
            {
                _spiralProgressRad = scanRad;
                _spiralBestProgressRad = scanRad;
                _spiralEntered = true;
                _spiralCurrentR = _spiralR0 + b * scanRad;
                _spiralLoopCount = Mathf.FloorToInt(scanRad / (2f * Mathf.PI)) + 1;
                _baseRingDepth = _spiralLoopCount;
                _log.LogInfo($"Skipped clean inner spiral to R={_spiralCurrentR:F1}m L{_spiralLoopCount}");
            }

            _mode = VehMode.Spiral;
            _spiralVisitedRegions.Clear();
            _airborneMissedSpots.Clear();
            _mopLanes.Clear();
            _mopLaneIndex = 0;
            _findNewOpenCenterAfterUnload = false;
            _spiralInitialized = true;
            _spiralProgressAt = Time.unscaledTime;
            _needReplan = false;
            _stuckCheckPos = vehPos;
            _stuckCheckAt = Time.unscaledTime + 1.5f;
            _navPath.Clear();
            _navIndex = 0;
            _consecutiveReverses = 0;

            try
            {
                if (world.Regions != null)
                {
                    _currentRegionId = world.Regions.Find((vehPos - centre).normalized);
                    if (_currentRegionId >= 0) _spiralVisitedRegions.Add(_currentRegionId);
                }
            }
            catch { }

            _log.LogInfo($"Built vehicle outward spiral at anchor={_anchorLabel} r0={_spiralR0:F1}m step={_spiralRowStep:F2}m (2% overlap) cleanW={w:F2}m skipBeltHex={_spiralBeltRegions.Count} localDirty={localDirty}");
            SaveSpiralCheckpoint(force: true);
        }

        public void SaveSpiralCheckpoint(bool force = false)
        {
            if (!_spiralInitialized) return;
            float now = Time.unscaledTime;
            if (!force && (now < _nextCheckpointSaveAt || Mathf.Abs(_spiralProgressRad - _lastSavedProgressRad) < 0.05f))
                return;

            try
            {
                string dir = Path.GetDirectoryName(CheckpointPath);
                if (!string.IsNullOrEmpty(dir) && !Directory.Exists(dir)) Directory.CreateDirectory(dir);

                var ic = CultureInfo.InvariantCulture;
                string F3(Vector3 v) => string.Create(ic, $"{v.x:G9},{v.y:G9},{v.z:G9}");
                string[] lines =
                {
                    "active=1",
                    $"anchorLabel={_anchorLabel}",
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
                    string.Create(ic, $"lastPlanWidth={_lastPlanWidth:G9}")
                };
                File.WriteAllLines(CheckpointPath, lines);
                _lastSavedProgressRad = _spiralProgressRad;
                _nextCheckpointSaveAt = now + 5.0f;
            }
            catch { }
        }

        public bool TryResumeSpiralCheckpoint(MoonWorld world, MoonPrototypeVehicle veh)
        {
            if (world == null || veh == null) return false;
            Vector3 vehPos = veh.transform.position;
            float now = Time.unscaledTime;

            if (_spiralInitialized)
            {
                float maxRange = Mathf.Max(500f, _spiralCurrentR + 250f);
                if (Vector3.Distance(vehPos, _startAnchorPos) <= maxRange)
                {
                    _unloading = false;
                    Boosting = false;
                    _stuckCheckPos = vehPos;
                    _stuckCheckAt = now + 1.5f;
                    _spiralProgressAt = now;
                    _navPath.Clear();
                    _navIndex = 0;
                    _consecutiveReverses = 0;
                    _log.LogInfo($"Resumed in-memory spiral: anchor={_anchorLabel} R={_spiralCurrentR:F1}m L{_spiralLoopCount} progress={_spiralProgressRad:F2}rad");
                    return true;
                }
                return false;
            }

            if (!File.Exists(CheckpointPath)) return false;

            try
            {
                var ic = CultureInfo.InvariantCulture;
                var map = new Dictionary<string, string>(StringComparer.OrdinalIgnoreCase);
                foreach (string rawLine in File.ReadAllLines(CheckpointPath))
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
                    sphereRadius <= 100f || r0 <= 1f || rowStep <= 0.2f || progressRad < 0f)
                {
                    return false;
                }

                float b = rowStep / (2f * Mathf.PI);
                float currentR = r0 + b * progressRad;
                if (Vector3.Distance(vehPos, anchorPos) > Mathf.Max(500f, currentR + 250f))
                {
                    return false;
                }

                float savedWidth = _lastPlanWidth;
                if (ParseF("lastPlanWidth", out float pw) && pw > 0.2f) savedWidth = pw;
                try { if (veh.CleaningWidth > 0.2f) savedWidth = veh.CleaningWidth; } catch { }

                _anchorLabel = map.TryGetValue("anchorLabel", out string lbl) && !string.IsNullOrEmpty(lbl) ? lbl : "F8";
                _startAnchorPos = anchorPos;
                _hasStartAnchor = true;
                _spiralCenterDir = centerDir.normalized;
                _spiralE1 = e1.normalized;
                _spiralE2 = e2.normalized;
                _spiralSphereRadius = sphereRadius;
                _spiralR0 = r0;
                _lastPlanWidth = savedWidth;
                _spiralRowStep = GetSpiralRowStep(savedWidth);
                _spiralStartAngle = startAngle;
                _spiralProgressRad = progressRad;
                _spiralBestProgressRad = progressRad;
                _spiralDirSign = dirSign >= 0f ? 1f : -1f;
                _spiralEntered = true;

                float bCur = _spiralRowStep / (2f * Mathf.PI);
                _spiralCurrentR = _spiralR0 + bCur * _spiralProgressRad;
                _spiralLoopCount = Mathf.FloorToInt(_spiralProgressRad / (2f * Mathf.PI)) + 1;
                _baseRingDepth = _spiralLoopCount;

                _spiralBeltRegions = BuildExpandedBeltRegions(world, _startAnchorPos, keepAnchorHex: _anchorLabel != "F7");
                _spiralBeltRefreshAt = now + 20.0f;
                _spiralVisitedRegions.Clear();
                _airborneMissedSpots.Clear();
                _mopLanes.Clear();
                _mopLaneIndex = 0;
                _findNewOpenCenterAfterUnload = false;
                _mode = VehMode.Spiral;
                _spiralInitialized = true;
                _unloading = false;
                Boosting = false;
                _needReplan = false;
                _navPath.Clear();
                _navIndex = 0;
                _consecutiveReverses = 0;
                _spiralProgressAt = now;
                _stuckCheckPos = vehPos;
                _stuckCheckAt = now + 1.5f;
                _lastSavedProgressRad = _spiralProgressRad;

                Vector3 targetPt = SpiralWorldPos(world, _spiralCurrentR, _spiralStartAngle + _spiralDirSign * _spiralProgressRad, out _, out _);
                float distToPt = Vector3.Distance(vehPos, targetPt);
                _log.LogInfo($"Resumed disk spiral checkpoint: anchor={_anchorLabel} R={_spiralCurrentR:F1}m L{_spiralLoopCount} progress={_spiralProgressRad:F2}rad dist={distToPt:F1}m");
                return true;
            }
            catch
            {
                return false;
            }
        }

        public void Tick(MoonWorld world, MoonWalker walker, MoonPrototypeVehicle veh, MoonDustInventory inventory, float dt)
        {
            if (world == null || veh == null) return;

            float now = Time.unscaledTime;

            try
            {
                if (veh.Flipped)
                {
                    Boosting = false;
                    veh.FlipUpright();
                    return;
                }
            }
            catch { }

            if (!_spiralInitialized)
            {
                StartSpiral(world, veh);
                if (!_spiralInitialized) return;
            }

            double dustKg = 0.0;
            double dustCap = 0.0;
            bool dustFull = false;
            try { dustKg = veh.DustKilograms; } catch { }
            try { dustCap = veh.DustCapacityKg; } catch { }
            try { dustFull = veh.DustFull; } catch { }

            if (!_unloading)
            {
                if (dustFull || (dustCap > 0.5 && dustKg >= dustCap - 0.05))
                {
                    _findNewOpenCenterAfterUnload = true;
                    BeginUnload(world, veh);
                }
                else if (_mode == VehMode.Spiral && dustCap > 0.5 && dustKg >= dustCap * 0.90)
                {
                    BeginMopUp(world, veh, dustKg, dustCap);
                }
            }

            if (_unloading)
            {
                TickUnload(world, inventory, veh, dustKg, dustFull, now, dt);
                return;
            }

            try
            {
                float curW = veh.CleaningWidth;
                if (curW > 0.2f && Mathf.Abs(curW - _lastPlanWidth) > 0.15f)
                {
                    _log.LogInfo($"Vehicle width changed {_lastPlanWidth:F2}m -> {curW:F2}m, updating spiral step");
                    _lastPlanWidth = curW;
                    _spiralRowStep = GetSpiralRowStep(curW);
                    _spiralR0 = Mathf.Max(GetSpiralStartRadius(curW), _spiralCurrentR);
                    _spiralStartAngle = _spiralStartAngle + _spiralDirSign * _spiralProgressRad;
                    _spiralProgressRad = 0f;
                    _spiralBestProgressRad = 0f;
                    _spiralProgressAt = now;
                }
            }
            catch { }

            if (_needReplan)
            {
                _needReplan = false;
                _navPath.Clear();
                _navIndex = 0;
                _consecutiveReverses = 0;
                _spiralProgressAt = now;
                _mopProgressAt = now;
            }

            if (now >= _spiralBeltRefreshAt)
            {
                _spiralBeltRefreshAt = now + 20.0f;
                _spiralBeltRegions = BuildExpandedBeltRegions(world, _startAnchorPos);
            }

            try
            {
                if (world.Regions != null)
                {
                    int curRid = world.Regions.Find((veh.transform.position - world.transform.position).normalized);
                    if (curRid >= 0)
                    {
                        _currentRegionId = curRid;
                        if (_mode == VehMode.Spiral && _spiralEntered)
                        {
                            _spiralVisitedRegions.Add(curRid);
                        }
                    }
                }
            }
            catch { }

            if (_mode == VehMode.MopUp)
            {
                TickVehicleMopUp(world, veh, now, dt);
            }
            else
            {
                TickVehicleSpiral(world, veh, now, dt);
            }
        }

        private void BeginUnload(MoonWorld world, MoonPrototypeVehicle veh)
        {
            SaveSpiralCheckpoint(force: true);
            _unloading = true;
            _unloadGarageId = -1;
            _unloadGarage = null;
            _unloadTargetLabel = "Station";
            _unloadTargetPos = veh.transform.position;
            _unloadApproachPos = veh.transform.position;
            _unloadRampOutDir = veh.transform.forward;
            _reachedUnloadApproach = false;
            _unloadRampRefinedNear = false;
            _unloadPadEnteredAt = 0f;
            _unloadBestDist = float.MaxValue;
            _unloadProgressAt = Time.unscaledTime;
            _navPath.Clear();
            _navIndex = 0;
            _consecutiveReverses = 0;

            Vector3 vehPos = veh.transform.position;
            Vector3 centre = world.transform.position;
            float bestDist = float.MaxValue;

            if (world.depots != null)
            {
                try
                {
                    foreach (var kv in world.depots)
                    {
                        var dep = kv.Value;
                        if (dep == null) continue;
                        bool isGarage = false;
                        try { isGarage = world.IsGarage(dep.id); } catch { isGarage = dep.kind == MoonWorld.GarageKind; }
                        if (!isGarage) continue;

                        try
                        {
                            if (world.GarageSiloKilograms(dep.id) >= MoonWorld.GarageSiloCapacityKg - 5.0)
                                continue;
                        }
                        catch { }

                        MoonGarage garage = null;
                        try { garage = MoonGarage.Find(world, dep.id); } catch { }

                        Vector3 gPos;
                        if (garage != null && garage.unloadPoint != null)
                        {
                            gPos = garage.unloadPoint.position;
                        }
                        else
                        {
                            try
                            {
                                if (!world.GaragePosition(dep.id, out gPos))
                                    gPos = centre + new Vector3(dep.x, dep.y, dep.z);
                            }
                            catch
                            {
                                gPos = centre + new Vector3(dep.x, dep.y, dep.z);
                            }
                        }

                        float d = Vector3.Distance(vehPos, gPos);
                        if (d < bestDist)
                        {
                            bestDist = d;
                            _unloadGarageId = dep.id;
                            _unloadGarage = garage;
                            _unloadTargetPos = gPos;
                            _unloadTargetLabel = $"Garage #{dep.id}";
                        }
                    }
                }
                catch { }
            }

            if (_unloadGarageId < 0)
            {
                try
                {
                    var garages = UnityEngine.Object.FindObjectsOfType<MoonGarage>();
                    if (garages != null)
                    {
                        foreach (var g in garages)
                        {
                            if (g == null) continue;
                            try
                            {
                                if (world.GarageSiloKilograms(g.Id) >= MoonWorld.GarageSiloCapacityKg - 5.0)
                                    continue;
                            }
                            catch { }

                            Vector3 gPos = g.unloadPoint != null ? g.unloadPoint.position : g.transform.position;
                            float d = Vector3.Distance(vehPos, gPos);
                            if (d < bestDist)
                            {
                                bestDist = d;
                                _unloadGarageId = g.Id;
                                _unloadGarage = g;
                                _unloadTargetPos = gPos;
                                _unloadTargetLabel = $"Garage #{g.Id}";
                            }
                        }
                    }
                }
                catch { }
            }

            if (_unloadGarageId < 0)
            {
                MoonDustStation bestStation = null;
                try
                {
                    var st = world.NearestStation(vehPos);
                    if (st != null && st.receiver != null) bestStation = st.receiver;
                }
                catch { }

                if (bestStation == null)
                {
                    try
                    {
                        var stations = UnityEngine.Object.FindObjectsOfType<MoonDustStation>();
                        if (stations != null)
                        {
                            float dMin = float.MaxValue;
                            foreach (var s in stations)
                            {
                                if (s == null) continue;
                                float d = Vector3.Distance(vehPos, s.transform.position);
                                if (d < dMin)
                                {
                                    dMin = d;
                                    bestStation = s;
                                }
                            }
                        }
                    }
                    catch { }
                }

                if (bestStation != null)
                {
                    _unloadTargetPos = bestStation.Intake != null ? bestStation.Intake.MouthPoint : bestStation.transform.position;
                    _unloadTargetLabel = "Station";
                }
            }

            if (_unloadGarage != null)
            {
                DetectGarageRamp(world, veh, centre, resetApproach: true);
            }
            else
            {
                _unloadRampOutDir = (vehPos - _unloadTargetPos).normalized;
                _unloadApproachPos = _unloadTargetPos;
                _reachedUnloadApproach = true;
                _log.LogInfo($"Vehicle unload started: target={_unloadTargetLabel} dist={Vector3.Distance(vehPos, _unloadTargetPos):F1}m");
            }
        }

        private void DetectGarageRamp(MoonWorld world, MoonPrototypeVehicle veh, Vector3 centre, bool resetApproach)
        {
            if (_unloadGarage == null) return;

            Transform refTf = _unloadGarage.unloadPoint != null ? _unloadGarage.unloadPoint : _unloadGarage.transform;
            Vector3 garageUp = (_unloadTargetPos - centre).normalized;
            if (garageUp.sqrMagnitude < 0.001f) garageUp = refTf.up;
            else if (refTf.up.sqrMagnitude > 0.001f && Vector3.Dot(refTf.up, garageUp) > 0.85f)
                garageUp = refTf.up.normalized;

            Vector3 gFwd = refTf.forward;
            gFwd -= garageUp * Vector3.Dot(gFwd, garageUp);
            if (gFwd.sqrMagnitude < 0.001f)
            {
                gFwd = Vector3.Cross(garageUp, Vector3.right);
                if (gFwd.sqrMagnitude < 0.001f) gFwd = Vector3.Cross(garageUp, Vector3.forward);
            }
            gFwd.Normalize();
            Vector3 gRight = Vector3.Cross(garageUp, gFwd).normalized;

            var nearBeltPts = new List<Vector3>();
            if (world != null && world.conveyors != null)
            {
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
                        for (int sIdx = 0; sIdx <= samples; sIdx++)
                        {
                            float s = (sIdx == samples) ? len : (sIdx * 1.0f);
                            Vector3 pt = path.Point(s);
                            if (Vector3.Distance(pt, _unloadTargetPos) <= 22.0f)
                            {
                                nearBeltPts.Add(pt);
                            }
                        }
                    }
                }
                catch { }
            }

            Vector3[] dirs = { gFwd, -gFwd, gRight, -gRight };
            string[] dirNames = { "+F", "-F", "+R", "-R" };
            Vector3[] wallOrigins = { _unloadTargetPos + garageUp * 0.55f, _unloadTargetPos + garageUp * 1.45f };
            Vector3 vehPos = veh.transform.position;
            Vector3 prevDir = _unloadRampOutDir;

            Vector3 bestDir = gFwd;
            float bestScore = float.MaxValue;
            float bestMaxStep = 0f;
            int bestRampHits = 0;
            float bestWallClear = 14.0f;
            float bestBeltClear = 99.0f;
            var diagParts = new List<string>(4);

            for (int i = 0; i < dirs.Length; i++)
            {
                Vector3 d = dirs[i];
                float wallClear = 14.0f;
                for (int w = 0; w < wallOrigins.Length; w++)
                {
                    try
                    {
                        var wHits = Physics.RaycastAll(wallOrigins[w], d, 14.0f);
                        if (wHits != null)
                        {
                            for (int h = 0; h < wHits.Length; h++)
                            {
                                var hc = wHits[h].collider;
                                if (hc == null || hc.isTrigger) continue;
                                if (hc.transform != null && hc.transform.IsChildOf(veh.transform)) continue;
                                if (hc.bounds.size.magnitude > 60f) continue;
                                if (Vector3.Dot(wHits[h].normal, garageUp) > 0.55f) continue;
                                if (wHits[h].distance < wallClear) wallClear = wHits[h].distance;
                            }
                        }
                    }
                    catch { }
                }

                float prevH = 0f;
                bool hasPrev = false;
                float maxStep = 0f;
                int rampHits = 0;

                for (int stepIdx = 0; stepIdx <= 26; stepIdx++)
                {
                    float s = stepIdx * 0.5f;
                    Vector3 rayOrigin = _unloadTargetPos + d * s + garageUp * 2.5f;
                    float bestDownHitY = float.MinValue;
                    bool foundHit = false;
                    Vector3 bestHitNormal = garageUp;

                    try
                    {
                        var dHits = Physics.RaycastAll(rayOrigin, -garageUp, 6.0f);
                        if (dHits != null)
                        {
                            for (int h = 0; h < dHits.Length; h++)
                            {
                                var hc = dHits[h].collider;
                                if (hc == null || hc.isTrigger) continue;
                                if (hc.transform != null && hc.transform.IsChildOf(veh.transform)) continue;
                                float relY = Vector3.Dot(dHits[h].point - _unloadTargetPos, garageUp);
                                if (relY > 2.2f) continue;
                                if (!foundHit || relY > bestDownHitY)
                                {
                                    foundHit = true;
                                    bestDownHitY = relY;
                                    bestHitNormal = dHits[h].normal;
                                }
                            }
                        }
                    }
                    catch { }

                    if (!foundHit)
                    {
                        maxStep = Mathf.Max(maxStep, 2.0f);
                        hasPrev = false;
                        continue;
                    }

                    float nd = Vector3.Dot(bestHitNormal, garageUp);
                    float outSlope = Vector3.Dot(bestHitNormal, d);
                    if (nd > 0.70f && nd < 0.985f && outSlope > 0.12f)
                    {
                        rampHits++;
                    }

                    if (hasPrev)
                    {
                        float step = Mathf.Abs(bestDownHitY - prevH);
                        if (step > maxStep) maxStep = step;
                    }
                    prevH = bestDownHitY;
                    hasPrev = true;
                }

                float minBeltClear = 99.0f;
                for (int b = 0; b < nearBeltPts.Count; b++)
                {
                    Vector3 rel = nearBeltPts[b] - _unloadTargetPos;
                    rel -= garageUp * Vector3.Dot(rel, garageUp);
                    float along = Vector3.Dot(rel, d);
                    if (along >= 2.5f && along <= 15.0f)
                    {
                        float lat = Vector3.Distance(rel, d * along);
                        if (lat < minBeltClear) minBeltClear = lat;
                    }
                }

                float score = maxStep * 18f;
                if (rampHits >= 2) score -= rampHits * 12f;
                else if (rampHits == 1) score -= 4f;
                else score += 200f;
                if (wallClear < 10.5f) score += 150f;
                if (minBeltClear < 3.6f) score += 90f;
                else if (minBeltClear < 5.0f) score += 25f;
                Vector3 candEnd = _unloadTargetPos + d * 14.0f;
                score += Vector3.Distance(vehPos, candEnd) * 0.04f;

                diagParts.Add($"{dirNames[i]}:r={rampHits}/s={maxStep:F2}/w={wallClear:F1}/b={minBeltClear:F1}");

                if (score < bestScore)
                {
                    bestScore = score;
                    bestDir = d;
                    bestMaxStep = maxStep;
                    bestRampHits = rampHits;
                    bestWallClear = wallClear;
                    bestBeltClear = minBeltClear;
                }
            }

            _unloadRampOutDir = bestDir;
            Vector3 candApproach = _unloadTargetPos + bestDir * 14.5f;
            try
            {
                Vector3 aDir = (candApproach - centre).normalized;
                Vector3 aSurf = world.SurfaceAt(aDir, out _, out _);
                if (aSurf.sqrMagnitude > 1f) candApproach = aSurf;
            }
            catch { }
            _unloadApproachPos = candApproach;

            if (resetApproach || Vector3.Dot(prevDir, bestDir) < 0.7f)
            {
                _reachedUnloadApproach = false;
            }

            string phaseTag = resetApproach ? "started" : "refined";
            _log.LogInfo($"Vehicle unload {phaseTag}: target={_unloadTargetLabel} dist={Vector3.Distance(vehPos, _unloadTargetPos):F1}m approachDist={Vector3.Distance(vehPos, _unloadApproachPos):F1}m chosen=(r={bestRampHits},s={bestMaxStep:F2}m,w={bestWallClear:F1}m,b={bestBeltClear:F1}m) probes=[{string.Join(" ", diagParts)}]");
        }

        private void CompleteUnload(MoonWorld world, MoonPrototypeVehicle veh)
        {
            _log.LogInfo("Vehicle unload complete");
            _unloading = false;
            Boosting = false;
            if (_findNewOpenCenterAfterUnload)
            {
                _findNewOpenCenterAfterUnload = false;
                if (PickBestOpenSpiralCenter(world, veh.transform.position, GetTargetMegaRings(veh), out Vector3 newCenter, out int openCount, out int totalCount, out float dirtyRatio, out int chosenRings))
                {
                    SetStartAnchor(newCenter);
                    _anchorLabel = "Auto";
                    StartSpiral(world, veh);
                    _log.LogInfo($"Auto-selected next open spiral center: pos=({newCenter.x:F1},{newCenter.z:F1}) rings={chosenRings} openDirty={openCount}/{totalCount} ({dirtyRatio * 100f:F0}%)");
                    return;
                }
            }
            _mode = VehMode.Spiral;
            _needReplan = true;
        }

        private void TickUnload(MoonWorld world, MoonDustInventory inventory, MoonPrototypeVehicle veh, double dustKg, bool dustFull, float now, float dt)
        {
            if (dustKg < 1.0 && !dustFull)
            {
                CompleteUnload(world, veh);
                return;
            }

            Vector3 vehPos = veh.transform.position;
            float dist = Vector3.Distance(vehPos, _unloadTargetPos);

            MoonGarage activeCollector = null;
            try { activeCollector = MoonGarage.CollectorFor(veh); } catch { }
            bool onPad = activeCollector != null || dist <= 2.4f;

            if (onPad)
            {
                if (_unloadPadEnteredAt <= 0f) _unloadPadEnteredAt = now;
                Boosting = false;
                try { veh.TestDrive(0f, 0f, false, false); } catch { }

                try { veh.UnloadOnPad(); } catch { }

                MoonGarage collector = activeCollector ?? _unloadGarage;
                if (collector != null)
                {
                    try
                    {
                        double collected = collector.Collect(veh, dt, out _, out _);
                        if (collected > 0.001) return;
                    }
                    catch { }
                }

                if (_unloadGarageId >= 0)
                {
                    try
                    {
                        double afterKg = veh.DustKilograms;
                        if (afterKg >= dustKg - 0.001)
                        {
                            string pid = veh.DriverId ?? (inventory != null ? inventory.playerId : null);
                            string sid = veh.StorageId;
                            if (!string.IsNullOrEmpty(sid))
                            {
                                double unloaded = world.UnloadIntoGarage(sid, pid, _unloadGarageId, afterKg, out string msg);
                                if (unloaded > 0.001)
                                {
                                    _log.LogInfo($"Vehicle UnloadIntoGarage ({_unloadTargetLabel}) unloaded={unloaded:F2}kg msg={msg}");
                                }
                            }
                        }
                    }
                    catch { }
                }

                try
                {
                    if (veh.DustKilograms < 1.0 && !veh.DustFull)
                    {
                        CompleteUnload(world, veh);
                        return;
                    }
                }
                catch { }

                if (now - _unloadPadEnteredAt > 25.0f && !dustFull)
                {
                    _log.LogInfo($"Vehicle unload pad timeout at {dustKg:F2}kg, resuming");
                    _unloading = false;
                    _findNewOpenCenterAfterUnload = false;
                    _mode = VehMode.Spiral;
                    _needReplan = true;
                }
                return;
            }

            if (_unloadGarage != null && !_unloadRampRefinedNear && !_reachedUnloadApproach && dist < 38.0f)
            {
                _unloadRampRefinedNear = true;
                DetectGarageRamp(world, veh, world.transform.position, resetApproach: false);
            }

            if (!_reachedUnloadApproach)
            {
                float appDist = Vector3.Distance(vehPos, _unloadApproachPos);
                if (appDist <= 3.5f || dist <= 2.4f)
                {
                    _reachedUnloadApproach = true;
                    _navPath.Clear();
                    _navIndex = 0;
                    _unloadBestDist = float.MaxValue;
                    _unloadProgressAt = now;
                }
                else
                {
                    if (appDist < _unloadBestDist - 1.0f)
                    {
                        _unloadBestDist = appDist;
                        _unloadProgressAt = now;
                    }
                    else if (now - _unloadProgressAt > 12.0f)
                    {
                        _log.LogInfo($"Vehicle unload approach stalled ({appDist:F1}m), reversing and replanning");
                        _reverseSign = -_reverseSign;
                        _reverseUntil = now + 1.4f;
                        _navPath.Clear();
                        _unloadBestDist = float.MaxValue;
                        _unloadProgressAt = now;
                        return;
                    }

                    bool canBoost = appDist > 7.0f;
                    if (appDist > 5.0f)
                    {
                        DriveAlongNavPath(world, veh, _unloadApproachPos, working: false, allowBoost: canBoost, dt: dt);
                    }
                    else
                    {
                        DriveVehicleTo(veh, _unloadApproachPos, working: false, allowBoost: false, dt: dt);
                    }
                    return;
                }
            }

            if (dist < _unloadBestDist - 0.8f)
            {
                _unloadBestDist = dist;
                _unloadProgressAt = now;
            }
            else if (now - _unloadProgressAt > 10.0f)
            {
                _log.LogInfo($"Vehicle unload doorway stalled ({dist:F1}m), resetting approach");
                _reverseSign = -_reverseSign;
                _reverseUntil = now + 1.4f;
                _reachedUnloadApproach = false;
                _navPath.Clear();
                _unloadBestDist = float.MaxValue;
                _unloadProgressAt = now;
                return;
            }

            Vector3 rampClimbPt = _unloadTargetPos;
            if (_unloadRampOutDir.sqrMagnitude > 0.1f)
            {
                Vector3 up = veh.transform.up;
                Vector3 climbDir = -_unloadRampOutDir;
                climbDir -= up * Vector3.Dot(climbDir, up);
                if (climbDir.sqrMagnitude > 0.001f)
                {
                    climbDir.Normalize();
                    Vector3 rightAxis = Vector3.Cross(up, climbDir).normalized;
                    Vector3 delta = vehPos - _unloadTargetPos;
                    delta -= up * Vector3.Dot(delta, up);

                    float alongRamp = Mathf.Max(0f, Vector3.Dot(delta, _unloadRampOutDir));
                    float lateralErr = Vector3.Dot(delta, rightAxis);
                    Vector3 vehFwd = veh.transform.forward;
                    vehFwd -= up * Vector3.Dot(vehFwd, up);
                    float alignDot = vehFwd.sqrMagnitude > 0.001f ? Vector3.Dot(vehFwd.normalized, climbDir) : 1f;

                    if (alongRamp < 9.5f && alongRamp > 2.0f && (Mathf.Abs(lateralErr) > 2.0f || alignDot < 0.65f))
                    {
                        _log.LogInfo($"Vehicle unload misaligned on ramp (along={alongRamp:F1}m, lat={lateralErr:F2}m, align={alignDot:F2}), backing to approach");
                        _reverseSign = -_reverseSign;
                        _reverseUntil = now + 1.5f;
                        _reachedUnloadApproach = false;
                        _navPath.Clear();
                        _unloadBestDist = float.MaxValue;
                        _unloadProgressAt = now;
                        return;
                    }

                    if (alongRamp > 7.5f && Mathf.Abs(lateralErr) > 0.7f)
                    {
                        rampClimbPt = _unloadTargetPos + _unloadRampOutDir * Mathf.Max(0f, alongRamp - 2.2f);
                    }
                    else
                    {
                        float lookAhead = Mathf.Clamp(alongRamp * 0.45f, 1.5f, 4.2f);
                        rampClimbPt = _unloadTargetPos + _unloadRampOutDir * Mathf.Max(0f, alongRamp - lookAhead);
                    }
                }
                else
                {
                    float alongRamp = Mathf.Max(0f, Vector3.Dot(vehPos - _unloadTargetPos, _unloadRampOutDir));
                    rampClimbPt = _unloadTargetPos + _unloadRampOutDir * Mathf.Max(0f, alongRamp - 2.8f);
                }
            }
            DriveVehicleTo(veh, rampClimbPt, working: false, allowBoost: false, dt: dt, ignoreLowObstacle: true);
        }

        private void TickVehicleSpiral(MoonWorld world, MoonPrototypeVehicle veh, float now, float dt)
        {
            Vector3 vehPos = veh.transform.position;
            Vector3 centre = world.transform.position;
            Vector3 vehDir = (vehPos - centre).normalized;
            Vector3 off = (vehDir - _spiralCenterDir * Vector3.Dot(vehDir, _spiralCenterDir)) * _spiralSphereRadius;
            float u = Vector3.Dot(off, _spiralE1);
            float v = Vector3.Dot(off, _spiralE2);
            float rVeh = Mathf.Sqrt(u * u + v * v);
            float phi = Mathf.Atan2(v, u);

            if (!_spiralEntered)
            {
                if (rVeh < _spiralR0 - 1.5f)
                {
                    Vector3 entryTarget = SpiralWorldPos(world, _spiralR0, _spiralStartAngle, out _, out _);
                    DriveVehicleTo(veh, entryTarget, working: true, allowBoost: true, dt: dt);
                    return;
                }

                _spiralEntered = true;
                _spiralStartAngle = phi;
                _spiralProgressRad = 0f;
                _spiralBestProgressRad = 0f;
                _spiralProgressAt = now;

                Vector3 tCCW = (-_spiralE1 * Mathf.Sin(phi) + _spiralE2 * Mathf.Cos(phi)).normalized;
                _spiralDirSign = Vector3.Dot(veh.transform.forward, tCCW) >= 0f ? 1f : -1f;
            }

            float b = _spiralRowStep / (2f * Mathf.PI);
            float curTheta = _spiralStartAngle + _spiralDirSign * _spiralProgressRad;
            float rTarget = _spiralR0 + b * _spiralProgressRad;
            Vector3 spiralPt = SpiralWorldPos(world, rTarget, curTheta, out _, out _);
            float distToSpiralPt = Vector3.Distance(vehPos, spiralPt);

            if (distToSpiralPt <= 14.0f && Mathf.Abs(rVeh - rTarget) <= 10.0f)
            {
                float delta = Mathf.DeltaAngle(curTheta * Mathf.Rad2Deg, phi * Mathf.Rad2Deg) * Mathf.Deg2Rad;
                float fwdDelta = delta * _spiralDirSign;
                if (fwdDelta > 0f && fwdDelta < 1.2f)
                {
                    _spiralProgressRad += fwdDelta;
                    curTheta = _spiralStartAngle + _spiralDirSign * _spiralProgressRad;
                    rTarget = _spiralR0 + b * _spiralProgressRad;
                }
            }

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
                        if (_spiralBeltRegions.Contains(rid)) return true;
                        if (rid >= 0 && world.IsRegionComplete(rid))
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
                float rad4m = 4.0f / Mathf.Max(rr0, 4.0f);
                if (IsArcSampleBlocked(baseProgRad, out bool d0) || IsArcSampleBlocked(baseProgRad + rad4m, out _))
                    return true;
                if (d0) return false;
                for (int s = 1; s <= 4; s++)
                {
                    float sRad = (s * 4.0f) / Mathf.Max(rr0, 4.0f);
                    if (!IsArcSampleBlocked(baseProgRad + sRad, out bool ds) && ds)
                        return false;
                }
                return true;
            }

            if (NeedSkipAhead(_spiralProgressRad))
            {
                float scanRad = _spiralProgressRad;
                float scannedArc = 0f;
                while (scannedArc < 240.0f)
                {
                    float rrScan = _spiralR0 + b * scanRad;
                    float stepRad = 3.0f / Mathf.Max(rrScan, 4.0f);
                    scanRad += stepRad;
                    scannedArc += 3.0f;
                    if (!IsArcSampleBlocked(scanRad, out bool dirtySample) && dirtySample)
                    {
                        _spiralProgressRad = scanRad;
                        _spiralBestProgressRad = Mathf.Max(_spiralBestProgressRad, _spiralProgressRad);
                        _spiralProgressAt = now;
                        break;
                    }
                }
                if (scannedArc >= 240.0f)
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
            else if (now - _spiralProgressAt > 9.0f)
            {
                _spiralProgressRad += Mathf.Clamp(6.0f / Mathf.Max(rTarget, 4.0f), 0.15f, 0.7f);
                _spiralProgressAt = now;
                curTheta = _spiralStartAngle + _spiralDirSign * _spiralProgressRad;
                rTarget = _spiralR0 + b * _spiralProgressRad;
            }

            _spiralCurrentR = rTarget;
            _spiralLoopCount = Mathf.FloorToInt(_spiralProgressRad / (2f * Mathf.PI)) + 1;
            _baseRingDepth = _spiralLoopCount;
            SaveSpiralCheckpoint(force: false);

            spiralPt = SpiralWorldPos(world, rTarget, curTheta, out _, out _);
            distToSpiralPt = Vector3.Distance(vehPos, spiralPt);

            if (distToSpiralPt > 16.0f)
            {
                DriveAlongNavPath(world, veh, spiralPt, working: distToSpiralPt <= 40.0f, allowBoost: true, dt: dt);
                return;
            }

            Vector3 sphereOff = vehPos - centre;
            Vector3 sphereUp = sphereOff.sqrMagnitude > 1f ? sphereOff.normalized : veh.transform.up;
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
            float spd = 0f;
            try { spd = veh.Speed; } catch { }
            float vEff = Mathf.Max(spd, 2.5f);
            float radialCorrRad = Mathf.Clamp(Mathf.Atan2(1.8f * radialErr, vEff), -0.78f, 0.78f);
            Vector3 desiredDir = (Mathf.Cos(radialCorrRad) * spiralTangent + Mathf.Sin(radialCorrRad) * rVec).normalized;

            if (HandleStuckAndAvoidance(veh, vehPos, sphereUp, desiredDir, 4.5f, working: true, ignoreLowObstacle: false, out Vector3 moveDir, out bool obstacleHit))
            {
                return;
            }

            Vector3 fwd = veh.transform.forward;
            fwd -= sphereUp * Vector3.Dot(fwd, sphereUp);
            fwd = fwd.sqrMagnitude > 0.0001f ? fwd.normalized : spiralTangent;

            float errDeg = Vector3.SignedAngle(fwd, moveDir, sphereUp);
            float turn = Mathf.Clamp(errDeg / 20f, -1f, 1f);
            float absErr = Mathf.Abs(errDeg);
            float drive = absErr > 70f ? 0.55f : (absErr > 45f ? 0.80f : 1.0f);
            bool faster = !obstacleHit && absErr < 28f && rTarget >= _spiralR0 + 1.0f;

            // Low-gravity ground-contact protection: only ease off Boost at sharp convex crests
            int crestLevel = EvaluateTerrainCrestLevel(world, vehPos, moveDir, out float cNear, out float cFar, out float cDrop);
            bool isCleaningNow = true;
            try { isCleaningNow = !veh.CleaningEnabled || veh.Cleaning; } catch { }
            if (!isCleaningNow && spd > 3.0f)
            {
                faster = false;
                drive = Mathf.Min(drive, 0.60f);
                if (_airborneMissedSpots.Count < 60)
                {
                    bool tooClose = false;
                    for (int i = 0; i < _airborneMissedSpots.Count; i++)
                    {
                        if (Vector3.Distance(_airborneMissedSpots[i], vehPos) < 4.0f) { tooClose = true; break; }
                    }
                    if (!tooClose) _airborneMissedSpots.Add(vehPos);
                }
            }
            else if (crestLevel >= 2)
            {
                faster = false;
                drive = spd > 7.8f ? 0.55f : Mathf.Min(drive, 0.85f);
                if (spd > 6.5f && now >= _nextCrestLogAt)
                {
                    _nextCrestLogAt = now + 6.0f;
                    _log.LogInfo($"Crest slow: spd={spd:F1}m/s level={crestLevel} cNear={cNear:F2} cFar={cFar:F2} drop={cDrop:F2} drive={drive:F2}");
                }
            }
            else if (crestLevel == 1)
            {
                faster = false;
            }

            Boosting = faster;

            try { veh.TestDrive(drive, turn, true, faster); } catch { }
        }

        private static int EvaluateTerrainCrestLevel(MoonWorld world, Vector3 vehPos, Vector3 moveDir, out float crestNear, out float crestFar, out float drop)
        {
            crestNear = 0f;
            crestFar = 0f;
            drop = 0f;
            if (world == null || moveDir.sqrMagnitude < 0.001f) return 0;

            try
            {
                Vector3 centre = world.transform.position;
                Vector3 d0 = (vehPos - centre).normalized;
                Vector3 d1 = (vehPos + moveDir * 3.5f - centre).normalized;
                Vector3 d2 = (vehPos + moveDir * 7.5f - centre).normalized;
                Vector3 d3 = (vehPos + moveDir * 12.5f - centre).normalized;

                Vector3 s0 = world.SurfaceAt(d0, out _, out _);
                Vector3 s1 = world.SurfaceAt(d1, out _, out _);
                Vector3 s2 = world.SurfaceAt(d2, out _, out _);
                Vector3 s3 = world.SurfaceAt(d3, out _, out _);
                if (s0.sqrMagnitude < 1f || s1.sqrMagnitude < 1f || s2.sqrMagnitude < 1f || s3.sqrMagnitude < 1f)
                    return 0;

                float h0 = Vector3.Distance(s0, centre);
                float h1 = Vector3.Distance(s1, centre);
                float h2 = Vector3.Distance(s2, centre);
                float h3 = Vector3.Distance(s3, centre);

                crestNear = h1 - 0.5f * (h0 + h2);
                crestFar = h2 - 0.5f * (h1 + h3);
                float slope01 = (h1 - h0) / 3.5f;
                float slope12 = (h2 - h1) / 4.0f;
                float slope23 = (h3 - h2) / 5.0f;
                float breakNear = slope01 - slope12;
                float breakFar = slope12 - slope23;
                drop = Mathf.Max(h0 - h2, (h0 - h3) * 0.65f);

                if (crestNear > 0.28f || breakNear > 0.18f || (h0 - h2) > 1.40f)
                    return 2;
                if (crestFar > 0.30f || breakFar > 0.18f)
                    return 1;
                return 0;
            }
            catch
            {
                return 0;
            }
        }

        private void BeginMopUp(MoonWorld world, MoonPrototypeVehicle veh, double dustKg, double dustCap)
        {
            Vector3 vehPos = veh.transform.position;
            Vector3 centre = world.transform.position;
            float radius = Mathf.Max(100f, Vector3.Distance(vehPos, centre));

            var mopHexes = new List<int>();
            var regions = world.Regions;
            if (regions != null)
            {
                float innerBound = Mathf.Max(0f, _spiralCurrentR - 4.0f);
                foreach (int rid in _spiralVisitedRegions)
                {
                    if (rid < 0 || rid >= regions.Count || _spiralBeltRegions.Contains(rid)) continue;
                    bool complete = false;
                    try { complete = world.IsRegionComplete(rid); } catch { }
                    if (complete) continue;

                    float prog = 0f;
                    try { prog = world.RegionProgress(rid); } catch { }
                    Vector3 hexPos = centre + regions.Centers[rid].normalized * radius;
                    float dAnchor = Vector3.Distance(hexPos, _startAnchorPos);
                    if (dAnchor <= innerBound || (prog >= 0.40f && prog < 0.995f))
                    {
                        mopHexes.Add(rid);
                        if (mopHexes.Count >= 24) break;
                    }
                }
            }

            _mopLanes.Clear();
            if (mopHexes.Count > 0)
            {
                _mopLanes = _planner.BuildAdaptiveRunsForCluster(
                    world, centre, radius, mopHexes, _lastPlanWidth, vehPos,
                    out _, out _, skipStep: 3, forcedAngleDeg: -1, rowPhaseOffset: 0f,
                    gapBridgeMeters: 6.0f, overshootMeters: 3.0f);
            }

            Vector3 sphereUp = (vehPos - centre).sqrMagnitude > 1f ? (vehPos - centre).normalized : veh.transform.up;
            for (int i = 0; i < _airborneMissedSpots.Count; i++)
            {
                Vector3 spot = _airborneMissedSpots[i];
                float visH = 0f;
                try { visH = world.VisibleDustHeight(spot); } catch { }
                if (visH <= 0.003f) continue;

                try
                {
                    if (regions != null && _spiralBeltRegions.Contains(regions.Find((spot - centre).normalized)))
                        continue;
                }
                catch { }

                bool covered = false;
                for (int l = 0; l < _mopLanes.Count && !covered; l++)
                {
                    var samples = _mopLanes[l].Samples;
                    if (samples == null) continue;
                    for (int s = 0; s < samples.Count; s++)
                    {
                        if (Vector3.Distance(samples[s], spot) < 3.5f)
                        {
                            covered = true;
                            break;
                        }
                    }
                }
                if (covered) continue;

                Vector3 radFlat = spot - _startAnchorPos;
                radFlat -= sphereUp * Vector3.Dot(radFlat, sphereUp);
                Vector3 tang = Vector3.Cross(sphereUp, radFlat.sqrMagnitude > 0.1f ? radFlat.normalized : veh.transform.forward).normalized;
                if (tang.sqrMagnitude < 0.1f) tang = veh.transform.forward;
                Vector3 sPt = spot - tang * 4.0f;
                Vector3 ePt = spot + tang * 4.0f;
                _mopLanes.Add(new SweepLane
                {
                    StartPos = sPt,
                    EndPos = ePt,
                    LaneDir = tang,
                    Length = 8.0f,
                    Samples = new List<Vector3> { sPt, spot, ePt }
                });
            }

            if (_mopLanes.Count == 0)
            {
                _log.LogInfo($"MopUp at {dustKg:F0}/{dustCap:F0}kg: no missed dust in {mopHexes.Count} swept hexes / {_airborneMissedSpots.Count} spots, heading to unload");
                _findNewOpenCenterAfterUnload = true;
                BeginUnload(world, veh);
                return;
            }

            SaveSpiralCheckpoint(force: true);
            _mode = VehMode.MopUp;
            _mopLaneIndex = 0;
            _log.LogInfo($"Entered MopUp at {dustKg:F0}/{dustCap:F0}kg: hexes={mopHexes.Count} airSpots={_airborneMissedSpots.Count} lanes={_mopLanes.Count}");
            AdvanceMopLane(world, veh);
        }

        private void AdvanceMopLane(MoonWorld world, MoonPrototypeVehicle veh)
        {
            while (_mopLaneIndex < _mopLanes.Count)
            {
                if (_planner.TrimLaneToDirtySegment(world, _mopLanes[_mopLaneIndex], out Vector3 dStart, out Vector3 dEnd))
                {
                    Vector3 up = veh.transform.up;
                    Vector3 flatDir = _mopLanes[_mopLaneIndex].LaneDir;
                    flatDir -= up * Vector3.Dot(flatDir, up);
                    if (flatDir.sqrMagnitude > 0.001f) flatDir.Normalize();
                    else
                    {
                        Vector3 dd = dEnd - dStart;
                        dd -= up * Vector3.Dot(dd, up);
                        flatDir = dd.sqrMagnitude > 0.001f ? dd.normalized : veh.transform.forward;
                    }

                    _mopStart = dStart - flatDir * 3.0f;
                    _mopEnd = dEnd + flatDir * 3.0f;
                    Vector3 d = _mopEnd - _mopStart;
                    d -= up * Vector3.Dot(d, up);
                    _mopBestAlong = d.sqrMagnitude > 0.01f
                        ? Vector3.Dot(veh.transform.position - _mopStart, d.normalized)
                        : 0f;
                    _mopProgressAt = Time.unscaledTime;
                    _mopApproachBestDist = float.MaxValue;
                    _navPath.Clear();
                    _navIndex = 0;
                    _consecutiveReverses = 0;
                    return;
                }
                _mopLaneIndex++;
            }

            _log.LogInfo("MopUp complete, heading to unload");
            _mode = VehMode.Spiral;
            _findNewOpenCenterAfterUnload = true;
            BeginUnload(world, veh);
        }

        private void TickVehicleMopUp(MoonWorld world, MoonPrototypeVehicle veh, float now, float dt)
        {
            if (_mopLaneIndex >= _mopLanes.Count)
            {
                _log.LogInfo("MopUp complete, heading to unload");
                _mode = VehMode.Spiral;
                _findNewOpenCenterAfterUnload = true;
                BeginUnload(world, veh);
                return;
            }

            Vector3 vehPos = veh.transform.position;
            Vector3 sphereOff = vehPos - world.transform.position;
            Vector3 sphereUp = sphereOff.sqrMagnitude > 1f ? sphereOff.normalized : veh.transform.up;
            Vector3 rawDir = _mopEnd - _mopStart;
            Vector3 laneDir = rawDir - sphereUp * Vector3.Dot(rawDir, sphereUp);
            float laneLen = laneDir.magnitude;
            if (laneLen < 0.3f)
            {
                _mopLaneIndex++;
                AdvanceMopLane(world, veh);
                return;
            }
            laneDir /= laneLen;

            float along = Vector3.Dot(vehPos - _mopStart, laneDir);
            if (along >= laneLen - 0.8f)
            {
                _mopLaneIndex++;
                AdvanceMopLane(world, veh);
                return;
            }

            Vector3 projOnLine = _mopStart + laneDir * along;
            Vector3 perp = projOnLine - vehPos;
            perp -= sphereUp * Vector3.Dot(perp, sphereUp);
            float perpDist = perp.magnitude;

            if (along < -2.0f || perpDist > 5.0f)
            {
                float distToStart = Vector3.Distance(vehPos, _mopStart);
                if (distToStart < _mopApproachBestDist - 1.0f)
                {
                    _mopApproachBestDist = distToStart;
                    _mopProgressAt = now;
                }
                else if (now - _mopProgressAt > 12.0f)
                {
                    _log.LogInfo($"MopUp lane {_mopLaneIndex + 1}/{_mopLanes.Count} approach stalled at dist={distToStart:F1}m, skipping");
                    _mopLaneIndex++;
                    AdvanceMopLane(world, veh);
                    return;
                }

                if (distToStart > 18.0f)
                {
                    DriveAlongNavPath(world, veh, _mopStart, working: distToStart <= 40.0f, allowBoost: false, dt: dt);
                }
                else
                {
                    DriveVehicleTo(veh, _mopStart, working: true, allowBoost: false, dt: dt);
                }
                return;
            }

            if (along > _mopBestAlong + 0.5f)
            {
                _mopBestAlong = along;
                _mopProgressAt = now;
            }
            else if (now - _mopProgressAt > 8.0f)
            {
                _log.LogInfo($"MopUp lane {_mopLaneIndex + 1}/{_mopLanes.Count} stalled, skipping");
                _mopLaneIndex++;
                AdvanceMopLane(world, veh);
                return;
            }

            Vector3 targetPt = _mopStart + laneDir * Mathf.Clamp(along + 5.5f, 0f, laneLen);
            DriveVehicleTo(veh, targetPt, working: true, allowBoost: false, dt: dt);
        }

        private static int GetTargetMegaRings(MoonPrototypeVehicle veh)
        {
            double cap = 0.0;
            try { if (veh != null) cap = veh.DustCapacityKg; } catch { }
            if (cap >= 1500.0) return 6;
            if (cap >= 400.0) return 4;
            return 3;
        }

        internal static bool PickBestOpenSpiralCenter(MoonWorld world, Vector3 refPos, int targetRings, out Vector3 bestCenter, out int bestOpenCount, out int bestTotalCount, out float bestDirtyRatio, out int chosenRings)
        {
            bestCenter = refPos;
            bestOpenCount = 0;
            chosenRings = Mathf.Clamp(targetRings, 3, 6);
            bestTotalCount = 1 + 3 * chosenRings * (chosenRings + 1);
            bestDirtyRatio = 0f;
            if (world == null || world.Regions == null) return false;

            var regions = world.Regions;
            Vector3 centre = world.transform.position;
            float sphereRadius = Mathf.Max(100f, Vector3.Distance(refPos, centre));
            var beltRegions = BuildExpandedBeltRegions(world, refPos, keepAnchorHex: false);

            var hexOpenDirtyCache = new Dictionary<int, bool>(4096);
            bool IsHexOpenDirty(int h)
            {
                if (hexOpenDirtyCache.TryGetValue(h, out bool cached)) return cached;
                bool ok = false;
                if (!beltRegions.Contains(h))
                {
                    bool hc = false;
                    bool hs = false;
                    try { hc = world.IsRegionComplete(h); } catch { }
                    try { hs = world.IsStationGround(h); } catch { }
                    if (!hc && !hs)
                    {
                        float hProg = 0f;
                        try { hProg = world.RegionProgress(h); } catch { }
                        ok = hProg < 0.25f;
                    }
                }
                hexOpenDirtyCache[h] = ok;
                return ok;
            }

            int startRid = regions.Find((refPos - centre).normalized);
            if (startRid < 0 || startRid >= regions.Count) return false;

            var visited = new HashSet<int> { startRid };
            var queue = new Queue<int>();
            queue.Enqueue(startRid);
            var neighborhood = new HashSet<int>();
            var ringFrontier = new List<int>(64);

            float bestScore = float.MinValue;
            bool found = false;

            while (queue.Count > 0 && visited.Count < 3500)
            {
                int cid = queue.Dequeue();
                int nCount = regions.NeighbourCount(cid);
                for (int i = 0; i < nCount; i++)
                {
                    int nb = regions.Neighbour(cid, i);
                    if (nb >= 0 && nb < regions.Count && visited.Add(nb))
                    {
                        queue.Enqueue(nb);
                    }
                }

                if (!IsHexOpenDirty(cid)) continue;

                // Fast 1-ring prefilter before expanding full 6-ring mega-circle
                int localOpen = 0;
                for (int i = 0; i < nCount; i++)
                {
                    int nb = regions.Neighbour(cid, i);
                    if (nb >= 0 && nb < regions.Count && IsHexOpenDirty(nb)) localOpen++;
                }
                if (localOpen < 5) continue;

                // Inspect full targetRings mega-circle (6 rings ~115m radius, 127 hexes)
                neighborhood.Clear();
                ringFrontier.Clear();
                neighborhood.Add(cid);
                ringFrontier.Add(cid);
                for (int depth = 0; depth < chosenRings; depth++)
                {
                    int fCount = ringFrontier.Count;
                    var nextFrontier = new List<int>(fCount * 2 + 6);
                    for (int f = 0; f < fCount; f++)
                    {
                        int hCur = ringFrontier[f];
                        int hn = regions.NeighbourCount(hCur);
                        for (int j = 0; j < hn; j++)
                        {
                            int nb = regions.Neighbour(hCur, j);
                            if (nb >= 0 && nb < regions.Count && neighborhood.Add(nb))
                            {
                                nextFrontier.Add(nb);
                            }
                        }
                    }
                    ringFrontier = nextFrontier;
                }

                int openDirtyCount = 0;
                foreach (int h in neighborhood)
                {
                    if (IsHexOpenDirty(h)) openDirtyCount++;
                }

                int totalCount = neighborhood.Count;
                if (totalCount == 0 || openDirtyCount < 10) continue;

                float dirtyRatio = (float)openDirtyCount / totalCount;
                Vector3 cDir = regions.Centers[cid].normalized;
                Vector3 cPosApprox = centre + cDir * sphereRadius;
                float distToRef = Vector3.Distance(cPosApprox, refPos);
                float score = dirtyRatio >= 0.90f
                    ? (10000f + dirtyRatio * 2000f + openDirtyCount * 15f - distToRef * 0.20f)
                    : (dirtyRatio * 5000f - distToRef * 0.15f);

                if (score <= bestScore) continue;

                Vector3 cPos = cPosApprox;
                bool onStruct = false;
                try
                {
                    Vector3 surf = world.SurfaceAt(cDir, out _, out onStruct);
                    if (surf.sqrMagnitude > 1f) cPos = surf;
                }
                catch { }
                if (onStruct) continue;

                float visH = 0f;
                try { visH = world.VisibleDustHeight(cPos); } catch { }
                if (visH <= 0.003f) continue;

                bestScore = score;
                bestCenter = cPos;
                bestOpenCount = openDirtyCount;
                bestTotalCount = totalCount;
                bestDirtyRatio = dirtyRatio;
                found = true;
            }

            return found;
        }

        private void DriveAlongNavPath(MoonWorld world, MoonPrototypeVehicle veh, Vector3 goalPos, bool working, bool allowBoost, float dt)
        {
            float now = Time.unscaledTime;
            bool needRebuild = _navPath.Count == 0 ||
                Vector3.Distance(_navGoal, goalPos) > 4.0f ||
                (now - _navBuiltAt > 10.0f && _consecutiveReverses >= 2);

            if (!needRebuild && _navIndex < _navPath.Count)
            {
                float dWp = Vector3.Distance(veh.transform.position, _navPath[_navIndex]);
                if (dWp < _navWpBestDist - 1.0f)
                {
                    _navWpBestDist = dWp;
                    _navWpProgressAt = now;
                }
                else if (now - _navWpProgressAt > 5.0f)
                {
                    needRebuild = true;
                }
            }

            if (needRebuild)
            {
                _navPath = VehicleNav.ComputePath(world, veh.transform.position, goalPos, veh.transform);
                _navIndex = 0;
                _navGoal = goalPos;
                _navBuiltAt = now;
                _consecutiveReverses = 0;
                _navWpBestDist = float.MaxValue;
                _navWpProgressAt = now;
                _log.LogInfo($"Vehicle A* path: {_navPath.Count} waypoints to dist={Vector3.Distance(veh.transform.position, goalPos):F1}m");
            }

            while (_navIndex < _navPath.Count - 1 && Vector3.Distance(veh.transform.position, _navPath[_navIndex]) < 3.5f)
            {
                _navIndex++;
                _navWpBestDist = float.MaxValue;
                _navWpProgressAt = now;
            }

            Vector3 wp = _navIndex < _navPath.Count ? _navPath[_navIndex] : goalPos;
            DriveVehicleTo(veh, wp, working, allowBoost, dt);
        }

        private bool HandleStuckAndAvoidance(
            MoonPrototypeVehicle veh,
            Vector3 vehPos,
            Vector3 up,
            Vector3 desiredDir,
            float probeDist,
            bool working,
            bool ignoreLowObstacle,
            out Vector3 moveDir,
            out bool obstacleHit)
        {
            float now = Time.unscaledTime;
            moveDir = desiredDir;
            obstacleHit = false;

            if (now >= _stuckCheckAt)
            {
                _stuckCheckAt = now + 1.5f;
                float moved = Vector3.Distance(vehPos, _stuckCheckPos);
                _stuckCheckPos = vehPos;
                if (moved >= 1.5f)
                {
                    _consecutiveReverses = 0;
                }
                else if (moved < 0.5f && now >= _reverseUntil)
                {
                    _consecutiveReverses++;
                    _reverseSign = -_reverseSign;
                    _reverseUntil = now + 1.1f;
                }
            }

            if (now < _reverseUntil)
            {
                Boosting = false;
                try { veh.TestDrive(-0.85f, _reverseSign, working, false); } catch { }
                return true;
            }

            obstacleHit = IsVehiclePathBlocked(veh, vehPos, desiredDir, up, probeDist, out Vector3 hitNormal, ignoreLowObstacle);
            if (obstacleHit)
            {
                Vector3 wallN = hitNormal - up * Vector3.Dot(hitNormal, up);
                if (wallN.sqrMagnitude > 0.001f)
                {
                    wallN.Normalize();
                    Vector3 tangL = Vector3.Cross(up, wallN).normalized;
                    Vector3 tangR = -tangL;
                    float dotL = Vector3.Dot(tangL, desiredDir);
                    float dotR = Vector3.Dot(tangR, desiredDir);
                    Vector3 cand = (_avoidSign > 0f ? (dotL >= dotR - 0.2f) : (dotL > dotR + 0.2f)) ? tangL : tangR;
                    if (!IsVehiclePathBlocked(veh, vehPos, cand, up, 3.5f, out _, ignoreLowObstacle))
                    {
                        moveDir = cand;
                    }
                    else
                    {
                        _avoidSign = -_avoidSign;
                        for (int i = 0; i < AvoidAngles.Length; i++)
                        {
                            Vector3 rot = (Quaternion.AngleAxis(AvoidAngles[i] * _avoidSign, up) * desiredDir).normalized;
                            if (!IsVehiclePathBlocked(veh, vehPos, rot, up, 3.5f, out _, ignoreLowObstacle))
                            {
                                moveDir = rot;
                                break;
                            }
                        }
                    }
                }
            }

            try
            {
                if (veh.CleaningEnabled != working && now >= _nextCleanToggleAt)
                {
                    _nextCleanToggleAt = now + 0.4f;
                    veh.ToggleCleaning();
                }
            }
            catch { }

            return false;
        }

        private void DriveVehicleTo(MoonPrototypeVehicle veh, Vector3 targetPos, bool working, bool allowBoost, float dt, bool ignoreLowObstacle = false)
        {
            Vector3 vehPos = veh.transform.position;
            Vector3 up = veh.transform.up;

            Vector3 fwd = veh.transform.forward;
            fwd -= up * Vector3.Dot(fwd, up);
            fwd = fwd.sqrMagnitude > 0.0001f ? fwd.normalized : Vector3.forward;

            Vector3 toTarget = targetPos - vehPos;
            Vector3 flatToTarget = toTarget - up * Vector3.Dot(toTarget, up);
            float dist = flatToTarget.magnitude;
            if (dist < 0.05f)
            {
                Boosting = false;
                try { veh.TestDrive(0f, 0f, working, false); } catch { }
                return;
            }
            Vector3 desiredDir = flatToTarget / dist;

            if (HandleStuckAndAvoidance(veh, vehPos, up, desiredDir, Mathf.Min(4.5f, dist), working, ignoreLowObstacle, out Vector3 moveDir, out bool obstacleHit))
            {
                return;
            }

            float errDeg = Vector3.SignedAngle(fwd, moveDir, up);
            if (!ignoreLowObstacle && Mathf.Abs(errDeg) > 88f && dist < 7.5f)
            {
                Boosting = false;
                try { veh.TestDrive(-0.80f, -Mathf.Sign(errDeg), working, false); } catch { }
                return;
            }

            // Wide turning circle: come in slow and start steering early instead of
            // overshooting the lane end at full speed.
            if (!ignoreLowObstacle && Mathf.Abs(errDeg) > 50f && dist > 7.5f && dist < 14f)
            {
                Boosting = false;
                try { veh.TestDrive(0.30f, Mathf.Clamp(errDeg / 38f, -1f, 1f), working, false); } catch { }
                return;
            }

            float turn = Mathf.Clamp(errDeg / 38f, -1f, 1f);
            float drive;
            if (ignoreLowObstacle)
            {
                drive = Mathf.Abs(errDeg) > 45f ? 0.65f : 0.90f;
            }
            else
            {
                float absErr = Mathf.Abs(errDeg);
                drive = absErr > 70f ? 0.35f : (absErr > 40f ? 0.65f : 1.0f);
            }
            bool faster = allowBoost && !obstacleHit && Mathf.Abs(errDeg) < 22f && dist > 4.0f;
            Boosting = faster;

            try { veh.TestDrive(drive, turn, working, faster); } catch { }
        }

        private static bool IsVehiclePathBlocked(MoonPrototypeVehicle veh, Vector3 vehPos, Vector3 dir, Vector3 up, float probeDist, out Vector3 hitNormal, bool ignoreLowObstacle = false)
        {
            hitNormal = Vector3.zero;
            if (probeDist < 0.3f) return false;
            try
            {
                bool CheckHeight(float hOffset, out RaycastHit bestHit)
                {
                    bestHit = default;
                    if (!Physics.SphereCast(vehPos + up * hOffset, 0.65f, dir, out RaycastHit hit, probeDist))
                        return false;
                    if (hit.collider == null) return false;
                    if (hit.collider.transform != null && hit.collider.transform.IsChildOf(veh.transform))
                        return false;
                    if (Vector3.Dot(hit.normal, up) > 0.55f)
                        return false;
                    bestHit = hit;
                    return true;
                }

                RaycastHit hLow = default;
                bool hitLow = !ignoreLowObstacle && CheckHeight(0.45f, out hLow);
                bool hitHigh = CheckHeight(1.25f, out RaycastHit hHigh);
                if (!hitLow && !hitHigh) return false;

                if (hitLow && (!hitHigh || hLow.distance <= hHigh.distance))
                {
                    hitNormal = hLow.normal;
                }
                else
                {
                    hitNormal = hHigh.normal;
                }
                return true;
            }
            catch
            {
                return false;
            }
        }

        private static bool IsAuthoritativelyComplete(MoonWorld world, int regionId)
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

        private static Vector3 GetVehicleUnloadAnchor(MoonWorld world, Vector3 vehPos, out string label)
        {
            label = "Base";
            if (world == null) return vehPos;

            Vector3 centre = world.transform.position;
            float bestAvailDist = float.MaxValue;
            Vector3 bestAvailPos = Vector3.zero;
            int bestAvailId = -1;

            float bestAnyDist = float.MaxValue;
            Vector3 bestAnyPos = Vector3.zero;
            int bestAnyId = -1;

            if (world.depots != null)
            {
                try
                {
                    foreach (var kv in world.depots)
                    {
                        var dep = kv.Value;
                        if (dep == null) continue;
                        bool isGarage = false;
                        try { isGarage = world.IsGarage(dep.id); } catch { isGarage = dep.kind == MoonWorld.GarageKind; }
                        if (!isGarage) continue;

                        bool hasSpace = true;
                        try
                        {
                            hasSpace = world.GarageSiloKilograms(dep.id) < MoonWorld.GarageSiloCapacityKg - 5.0;
                        }
                        catch { }

                        MoonGarage garage = null;
                        try { garage = MoonGarage.Find(world, dep.id); } catch { }

                        Vector3 gPos;
                        if (garage != null && garage.unloadPoint != null)
                        {
                            gPos = garage.unloadPoint.position;
                        }
                        else
                        {
                            try
                            {
                                if (!world.GaragePosition(dep.id, out gPos))
                                    gPos = centre + new Vector3(dep.x, dep.y, dep.z);
                            }
                            catch
                            {
                                gPos = centre + new Vector3(dep.x, dep.y, dep.z);
                            }
                        }

                        float d = Vector3.Distance(vehPos, gPos);
                        if (d < bestAnyDist)
                        {
                            bestAnyDist = d;
                            bestAnyPos = gPos;
                            bestAnyId = dep.id;
                        }
                        if (hasSpace && d < bestAvailDist)
                        {
                            bestAvailDist = d;
                            bestAvailPos = gPos;
                            bestAvailId = dep.id;
                        }
                    }
                }
                catch { }
            }

            if (bestAnyId < 0)
            {
                try
                {
                    var garages = UnityEngine.Object.FindObjectsOfType<MoonGarage>();
                    if (garages != null)
                    {
                        foreach (var g in garages)
                        {
                            if (g == null) continue;
                            bool hasSpace = true;
                            try
                            {
                                hasSpace = world.GarageSiloKilograms(g.Id) < MoonWorld.GarageSiloCapacityKg - 5.0;
                            }
                            catch { }

                            Vector3 gPos = g.unloadPoint != null ? g.unloadPoint.position : g.transform.position;
                            float d = Vector3.Distance(vehPos, gPos);
                            if (d < bestAnyDist)
                            {
                                bestAnyDist = d;
                                bestAnyPos = gPos;
                                bestAnyId = g.Id;
                            }
                            if (hasSpace && d < bestAvailDist)
                            {
                                bestAvailDist = d;
                                bestAvailPos = gPos;
                                bestAvailId = g.Id;
                            }
                        }
                    }
                }
                catch { }
            }

            if (bestAvailId >= 0)
            {
                label = $"Garage #{bestAvailId}";
                return bestAvailPos;
            }
            if (bestAnyId >= 0)
            {
                label = $"Garage #{bestAnyId}(full)";
                return bestAnyPos;
            }

            label = "Base";
            return HexPlanner.GetBaseAnchor(world, vehPos);
        }

    }
}
