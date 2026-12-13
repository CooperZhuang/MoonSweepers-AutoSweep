using System;
using System.Linq;
using BepInEx;
using BepInEx.Logging;
using BepInEx.Unity.IL2CPP;
using Il2CppInterop.Runtime.Injection;
using MoonCleaners;
using UnityEngine;
using UnityEngine.InputSystem;
using UnityEngine.InputSystem.Controls;

namespace MoonAutoSweep
{
    [BepInPlugin("cooper.moon.autosweep", "Moon Auto Sweep", "0.26.3")]
    public class Plugin : BasePlugin
    {
        internal static ManualLogSource LogS;

        public override void Load()
        {
            LogS = Log;
            LogS.LogInfo("Moon Auto Sweep 0.26.3 loading");
            var go = new GameObject("MoonAutoSweep");
            GameObject.DontDestroyOnLoad(go);
            try { ClassInjector.RegisterTypeInIl2Cpp<AutoSweeper>(); }
            catch (Exception e) { LogS.LogError("ClassInjector: " + e); }
            go.AddComponent<AutoSweeper>();
            LogS.LogInfo("Moon Auto Sweep 0.26.3 loaded");
        }
    }

    public class AutoSweeper : MonoBehaviour
    {
        private enum TripPhase { Deposit, Return }

        private MoonWalker _walker;
        private MoonWorld _world;
        private MoonBrush _brush;
        private MoonDustInventory _inventory;
        private MoonDustCanisterInteraction _canister;

        private HexPlanner _planner;
        private SweepController _sweep;
        private DeliveryController _delivery;
        private VehicleController _vehicle;

        private bool _wasMounted;
        private bool _tripActive;
        private TripPhase _tripPhase;
        private Vector3 _tripReturnPos;
        private MoonDustStation _tripStation;
        private float _tripStartedAt;
        private float _tripReturnAt;
        private bool _vehTripActive;
        private int _vehTripPhase;
        private Vector3 _vehTripReturn;
        private float _vehTripStartedAt;

        private bool _running = false;
        private bool _initialDiagLogged;
        private float _interruptGraceUntil;
        private float _nextDbgAt;
        private Vector3 _lastDbgPos;
        private int _frame;

        private const string IdleHudText = "AutoSweep [F8]: OFF (F8续扫 / Shift+F8重开)  |  F6: 步行逐格查漏  |  F7: 寻大区  |  F9: 卸灰";
        private string _hudStatus = IdleHudText;
        private GUIStyle _hudStyle;
        private GUIStyle _hudBgStyle;
        private const bool AutoTestTrip = false;
        private float _autoTripAt = -1f;
        private bool _autoTripDone;
        private bool _pendingMapToggleCheck;
        private int _mapStateBeforeM;
        private MoonMapScreen _cachedMapScreen;

        private static ManualLogSource L => Plugin.LogS;

        private MoonPrototypeVehicle ActiveVehicle => (_walker != null && _walker.Mounted) ? _walker.mountedVehicle : null;

        private void Awake()
        {
            _planner = new HexPlanner();
            _sweep = new SweepController(_planner, L);
            _delivery = new DeliveryController(_sweep, L);
            _vehicle = new VehicleController(_planner, L);
        }

        private void OnDisable()
        {
            _vehicle?.SaveSpiralCheckpoint(force: true);
            _sweep?.SaveFootSpiralCheckpoint(force: true);
            _running = false;
            SweepController.ReleaseControls(_walker, _brush, L);
            VehicleController.ReleaseControls(ActiveVehicle);
        }

        private void OnDestroy()
        {
            _vehicle?.SaveSpiralCheckpoint(force: true);
            _sweep?.SaveFootSpiralCheckpoint(force: true);
            _running = false;
            SweepController.ReleaseControls(_walker, _brush, L);
            VehicleController.ReleaseControls(ActiveVehicle);
        }

        private int GetMapViewState()
        {
            try
            {
                if (_cachedMapScreen == null)
                {
                    _cachedMapScreen = UnityEngine.Object.FindObjectOfType<MoonMapScreen>();
                }
                if (_cachedMapScreen != null && (_cachedMapScreen.IsOpen || _cachedMapScreen.opening))
                {
                    return 3;
                }
            }
            catch { }

            try
            {
                if (_walker != null)
                {
                    if (_walker.Survey) return 2;
                    if (_walker.Overview) return 1;
                }
            }
            catch { }

            return 0;
        }

        private void Update()
        {
            _frame++;
            try
            {
                EnsureControllers();
                if (_pendingMapToggleCheck)
                {
                    _pendingMapToggleCheck = false;
                    if (GetMapViewState() == _mapStateBeforeM && _walker != null)
                    {
                        try
                        {
                            _walker.CycleMapView();
                            L.LogInfo($"Forwarded M key to CycleMapView (state {_mapStateBeforeM} -> {GetMapViewState()})");
                        }
                        catch { }
                    }
                }
                HandleHotkeys();

                if (!ResolveWorldRefs())
                {
                    return;
                }

                if (_tripActive)
                {
                    float tripDt = Mathf.Min(Time.unscaledDeltaTime, 0.1f);
                    TickTrip(tripDt);
                    UpdateActiveHud();
                    return;
                }

                if (!_running)
                {
                    UpdateIdleHud();
                    return;
                }

                float dt = Mathf.Min(Time.unscaledDeltaTime, 0.1f);
                var veh = ActiveVehicle;
                bool isMounted = veh != null;
                if (isMounted != _wasMounted)
                {
                    _wasMounted = isMounted;
                    if (isMounted)
                    {
                        SweepController.ReleaseControls(_walker, _brush, L);
                        _delivery.Reset();
                        _vehicle.EnsurePlan(_world, veh, keepExistingIfClose: true);
                    }
                    else
                    {
                        VehicleController.ReleaseControls(null);
                        if (!DeliveryController.ShouldEnter(_inventory, _canister))
                        {
                            _sweep.EnsurePlan(_world, _walker, _brush, _inventory, keepExistingIfClose: true);
                        }
                    }
                }

                if (veh != null)
                {
                    if (_vehTripActive) TickVehTrip(veh, dt);
                    else _vehicle.Tick(_world, _walker, veh, _inventory, dt);
                }
                else
                {
                    if (AutoTestTrip && !_autoTripDone && !_tripActive && _autoTripAt < 0f)
                    {
                        _autoTripAt = Time.unscaledTime + 45f;
                    }
                    if (AutoTestTrip && !_autoTripDone && !_tripActive && _autoTripAt > 0f && Time.unscaledTime >= _autoTripAt
                        && _inventory != null && _inventory.Kilograms > 0.5)
                    {
                        _autoTripAt = -1f;
                        _autoTripDone = true;
                        L.LogInfo("AUTO TEST: triggering F9 trip");
                        StartTrip();
                    }

                    if (!_delivery.IsActive && DeliveryController.ShouldEnter(_inventory, _canister))
                    {
                        _delivery.Begin(_world, _walker, _brush, _inventory, _canister);
                    }

                    if (_delivery.IsActive)
                    {
                        bool stillDelivering = _delivery.Tick(_world, _walker, _brush, _inventory, _canister, dt);
                        if (!stillDelivering)
                        {
                            if (_delivery.ShouldPauseAfterFailure)
                            {
                                L.LogWarning("delivery blocked; resetting delivery controller while keeping AutoSweep ON");
                                _delivery.Reset();
                                return;
                            }
                            _sweep.OnResumedFromDelivery(_walker, _inventory);
                        }
                    }
                    else
                    {
                        _sweep.Tick(_world, _walker, _brush, _inventory, dt);
                    }
                }

                UpdateActiveHud();

                if (Time.unscaledTime >= _nextDbgAt)
                {
                    _nextDbgAt = Time.unscaledTime + 2.0f;
                    LogPeriodicStatus();
                }
            }
            catch (Exception e)
            {
                if (_frame % 300 == 0) L.LogError("autosweep: " + e);
            }
        }

        private void OnGUI()
        {
            if (_walker == null) return;
            try
            {
                if (_hudStyle == null)
                {
                    _hudStyle = new GUIStyle(GUI.skin.label);
                    _hudStyle.fontSize = 14;
                    _hudStyle.normal.textColor = Color.white;
                    _hudStyle.alignment = TextAnchor.MiddleLeft;
                }
                if (_hudBgStyle == null)
                {
                    _hudBgStyle = new GUIStyle(GUI.skin.box);
                }

                var rect = new Rect(14f, 14f, 680f, 28f);
                GUI.Box(rect, GUIContent.none, _hudBgStyle);
                GUI.Label(new Rect(22f, 14f, 664f, 28f), _hudStatus, _hudStyle);
            }
            catch { }
        }

        private void EnsureControllers()
        {
            if (_planner == null) _planner = new HexPlanner();
            if (_sweep == null) _sweep = new SweepController(_planner, L);
            if (_delivery == null) _delivery = new DeliveryController(_sweep, L);
            if (_vehicle == null) _vehicle = new VehicleController(_planner, L);
        }

        private void HandleHotkeys()
        {
            var kb = Keyboard.current;
            if (kb == null) return;

            if (kb.f8Key.wasPressedThisFrame)
            {
                if (_running)
                {
                    _vehicle?.SaveSpiralCheckpoint(force: true);
                    _sweep?.SaveFootSpiralCheckpoint(force: true);
                    _running = false;
                    _tripActive = false;
                    _vehTripActive = false;
                    _delivery.Reset();
                    SweepController.ReleaseControls(_walker, _brush, L);
                    VehicleController.ReleaseControls(ActiveVehicle);
                    _hudStatus = IdleHudText;
                    L.LogInfo("auto-run=False (F8)");
                }
                else
                {
                    if (!ResolveWorldRefs())
                    {
                        L.LogWarning("F8 pressed but player walker not resolved yet");
                        return;
                    }
                    _running = true;
                    _interruptGraceUntil = Time.unscaledTime + 0.30f;
                    _nextDbgAt = Time.unscaledTime + 2.0f;
                    _lastDbgPos = _walker.transform.position;
                    var veh = ActiveVehicle;
                    _wasMounted = veh != null;
                    Vector3 startPos = veh != null ? veh.transform.position : _walker.transform.position;
                    bool forceFresh = (kb.leftShiftKey != null && kb.leftShiftKey.isPressed) || (kb.rightShiftKey != null && kb.rightShiftKey.isPressed);
                    if (veh != null)
                    {
                        if (!forceFresh && _vehicle.TryResumeSpiralCheckpoint(_world, veh))
                        {
                            L.LogInfo("auto-run=True (F8 resume)");
                        }
                        else
                        {
                            _vehicle.SetStartAnchor(startPos);
                            _vehicle.EnsurePlan(_world, veh, keepExistingIfClose: false);
                            L.LogInfo($"auto-run=True (F8 fresh) anchor=({startPos.x:F1},{startPos.y:F1},{startPos.z:F1})");
                        }
                    }
                    else
                    {
                        if (!forceFresh && _sweep.TryResumeFootSpiralCheckpoint(_world, _walker, _brush, _inventory))
                        {
                            L.LogInfo("auto-run=True (F8 foot spiral resume)");
                        }
                        else
                        {
                            _sweep.SetStartAnchor(startPos);
                            if (!DeliveryController.ShouldEnter(_inventory, _canister))
                            {
                                _sweep.StartFootSpiral(_world, _walker, _brush, _inventory);
                            }
                            L.LogInfo($"auto-run=True (F8 foot spiral fresh) anchor=({startPos.x:F1},{startPos.y:F1},{startPos.z:F1})");
                        }
                    }
                }
            }

            if (kb.f6Key.wasPressedThisFrame)
            {
                if (!ResolveWorldRefs())
                {
                    L.LogWarning("F6 pressed but player walker not resolved yet");
                    return;
                }
                var veh = ActiveVehicle;
                if (veh != null)
                {
                    L.LogWarning("F6 is for on-foot hex cleanup; dismount vehicle first");
                }
                else if (_running && _sweep.IsHexCleanupMode)
                {
                    _running = false;
                    _tripActive = false;
                    _vehTripActive = false;
                    _delivery.Reset();
                    SweepController.ReleaseControls(_walker, _brush, L);
                    _hudStatus = IdleHudText;
                    L.LogInfo("auto-run=False (F6)");
                }
                else
                {
                    _running = true;
                    _tripActive = false;
                    _vehTripActive = false;
                    _delivery.Reset();
                    _wasMounted = false;
                    _interruptGraceUntil = Time.unscaledTime + 0.30f;
                    _nextDbgAt = Time.unscaledTime + 2.0f;
                    _lastDbgPos = _walker.transform.position;
                    _sweep.StartHexCleanupMode(_world, _walker, _brush, _inventory);
                    L.LogInfo("F6: on-foot Hex Cleanup mode started");
                }
            }

            if (kb.f7Key.wasPressedThisFrame)
            {
                if (!ResolveWorldRefs())
                {
                    L.LogWarning("F7 pressed but player walker not resolved yet");
                    return;
                }
                _running = true;
                _tripActive = false;
                _vehTripActive = false;
                _delivery.Reset();
                _interruptGraceUntil = Time.unscaledTime + 0.30f;
                _nextDbgAt = Time.unscaledTime + 2.0f;
                var veh = ActiveVehicle;
                if (veh != null)
                {
                    _wasMounted = true;
                    _lastDbgPos = veh.transform.position;
                    _vehicle.JumpToBestOpenSpiral(_world, veh);
                }
                else
                {
                    _wasMounted = false;
                    _lastDbgPos = _walker.transform.position;
                    if (!DeliveryController.ShouldEnter(_inventory, _canister))
                    {
                        _sweep.JumpToBestOpenSpiral(_world, _walker, _brush, _inventory);
                    }
                    else
                    {
                        _sweep.SetStartAnchor(_walker.transform.position);
                        L.LogInfo("F7 on foot: delivering full inventory first");
                    }
                }
            }

            if (_running && ActiveVehicle == null && kb.mKey.wasPressedThisFrame)
            {
                _mapStateBeforeM = GetMapViewState();
                _pendingMapToggleCheck = true;
            }

            if (kb.f9Key.wasPressedThisFrame)
            {
                if (!ResolveWorldRefs())
                {
                    L.LogWarning("F9 pressed but player walker not resolved yet");
                    return;
                }
                if (ActiveVehicle != null)
                {
                    if (_vehTripActive) EndVehTrip("cancelled by F9");
                    else StartVehicleTrip(ActiveVehicle);
                }
                else if (_tripActive)
                {
                    EndTrip("cancelled by F9");
                }
                else
                {
                    StartTrip();
                }
            }

            if (kb.f12Key.wasPressedThisFrame)
            {
                LogDiagnostics();
            }
        }

        private void StartVehicleTrip(MoonPrototypeVehicle veh)
        {
            double dust = 0.0;
            try { dust = veh.DustKilograms; } catch { }
            if (dust < 0.5)
            {
                L.LogInfo("F9: vehicle dust is empty, nothing to unload");
                return;
            }
            _vehTripReturn = veh.transform.position;
            _vehTripActive = true;
            _vehTripPhase = 0;
            _vehTripStartedAt = Time.unscaledTime;
            _running = true;
            _vehicle.BeginUnloadTrip(_world, veh);
            L.LogInfo($"F9 vehicle trip: dust={dust:F1}kg -> garage, return=({_vehTripReturn.x:F1},{_vehTripReturn.z:F1})");
        }

        private void TickVehTrip(MoonPrototypeVehicle veh, float dt)
        {
            if (veh == null || _world == null)
            {
                _vehTripActive = false;
                return;
            }
            float now = Time.unscaledTime;

            if (_vehTripPhase == 0)
            {
                _vehicle.Tick(_world, _walker, veh, _inventory, dt);
                if (!_vehicle.IsUnloading)
                {
                    _vehTripPhase = 1;
                    _vehTripStartedAt = now;
                    L.LogInfo("vehicle unload done; returning to saved spot");
                }
                else if (now - _vehTripStartedAt > 90f)
                {
                    EndVehTrip("unload timeout");
                }
                return;
            }

            float dist = Vector3.Distance(veh.transform.position, _vehTripReturn);
            if (dist <= 5f)
            {
                EndVehTrip("arrived");
                return;
            }
            if (now - _vehTripStartedAt > 150f)
            {
                EndVehTrip("return timeout");
                return;
            }
            _vehicle.DriveToward(_world, veh, _vehTripReturn, dt);
        }

        private void EndVehTrip(string why)
        {
            _vehTripActive = false;
            var veh = ActiveVehicle;
            if (veh != null && _world != null)
            {
                _vehicle.EnsurePlan(_world, veh, keepExistingIfClose: true);
            }
            L.LogInfo("vehicle trip end (" + why + ")" + (veh != null ? $" pos=({veh.transform.position.x:F1},{veh.transform.position.z:F1})" : ""));
        }

        private void StartTrip()
        {
            if (_walker == null || _world == null) return;
            if (ActiveVehicle != null)
            {
                L.LogWarning("F9 ignored while mounted in a vehicle");
                return;
            }
            var station = FindNearestDustStation();
            if (station == null)
            {
                L.LogWarning("F9: no dust station found");
                return;
            }
            _tripReturnPos = _walker.transform.position;
            _tripStation = station;
            _tripActive = true;
            _tripPhase = TripPhase.Deposit;
            _tripStartedAt = Time.unscaledTime;
            _tripReturnAt = 0f;
            _delivery.BeginStationTrip(_world, _walker, station);
            L.LogInfo($"F9 trip -> station ({station.transform.position.x:F1},{station.transform.position.z:F1}) dist={Vector3.Distance(_walker.transform.position, station.transform.position):F1}m return=({_tripReturnPos.x:F1},{_tripReturnPos.z:F1})");
        }

        private MoonDustStation FindNearestDustStation()
        {
            try
            {
                var collector = _world.NearestStation(_walker.transform.position);
                if (collector != null && collector.receiver != null) return collector.receiver;
            }
            catch { }

            MoonDustStation best = null;
            float bestDist = float.MaxValue;
            try
            {
                var stations = UnityEngine.Object.FindObjectsOfType<MoonDustStation>();
                if (stations != null)
                {
                    foreach (var s in stations)
                    {
                        if (s == null) continue;
                        float d = Vector3.Distance(_walker.transform.position, s.transform.position);
                        if (d < bestDist) { bestDist = d; best = s; }
                    }
                }
            }
            catch { }
            return best;
        }

        private void TickTrip(float dt)
        {
            if (_walker == null || _world == null)
            {
                _tripActive = false;
                _delivery.Reset();
                return;
            }
            if (Time.unscaledTime - _tripStartedAt > 240f)
            {
                EndTrip("timeout");
                return;
            }

            if (_tripPhase == TripPhase.Deposit)
            {
                bool active = _delivery.Tick(_world, _walker, _brush, _inventory, _canister, dt);
                if (!active)
                {
                    _delivery.Reset();
                    _tripPhase = TripPhase.Return;
                    _tripReturnAt = Time.unscaledTime;
                    double kg = _inventory != null ? _inventory.Kilograms : 0.0;
                    L.LogInfo($"trip deposit done kg={kg:F2}; returning to ({_tripReturnPos.x:F1},{_tripReturnPos.z:F1})");
                }
                return;
            }

            float dist = Vector3.Distance(_walker.transform.position, _tripReturnPos);
            if (dist <= 2.5f)
            {
                EndTrip("arrived");
                return;
            }
            if (Time.unscaledTime - _tripReturnAt > 120f)
            {
                EndTrip("return timeout");
                return;
            }
            _sweep.DriveTowards(_world, _walker, _brush, _tripReturnPos, sweep: false, dt: dt);
        }

        private void EndTrip(string why)
        {
            _tripActive = false;
            _delivery.Reset();
            SweepController.ReleaseControls(_walker, _brush, L);
            if (_running && _walker != null && _world != null)
            {
                _sweep.EnsurePlan(_world, _walker, _brush, _inventory, keepExistingIfClose: true);
            }
            double kg = _inventory != null ? _inventory.Kilograms : 0.0;
            L.LogInfo($"trip end ({why}) kg={kg:F2} pos=({(_walker != null ? _walker.transform.position.x : 0f):F1},{(_walker != null ? _walker.transform.position.z : 0f):F1})");
        }

        private bool ResolveWorldRefs()
        {
            if (_walker != null && _world != null)
            {
                if (_brush == null) _brush = ResolveBrush(_walker);
                if (!_initialDiagLogged)
                {
                    _initialDiagLogged = true;
                    LogDiagnostics();
                }
                return true;
            }

            if (_walker != null || _world != null)
            {
                // World/scene transitioned; reset state cleanly
                _walker = null;
                _world = null;
                _brush = null;
                _inventory = null;
                _canister = null;
                _initialDiagLogged = false;
                _delivery.Reset();
                _sweep.ResetPlan();
                _vehicle.ResetPlan();
                _wasMounted = false;
                _hudStatus = _running ? "AutoSweep [F8]: ON" : IdleHudText;
            }

            var walkers = UnityEngine.Object.FindObjectsOfType<MoonWalker>();
            if (walkers == null || walkers.Length == 0) return false;

            _walker = walkers.FirstOrDefault(w => w != null && w.viewCamera != null && w.viewCamera.enabled) ?? walkers[0];
            if (_walker == null) return false;

            _world = _walker.world;
            if (_world == null) return false;

            _inventory = _walker.GetComponentInChildren<MoonDustInventory>();
            _canister = _walker.GetComponentInChildren<MoonDustCanisterInteraction>();
            _brush = ResolveBrush(_walker);
            _lastDbgPos = _walker.transform.position;

            L.LogInfo($"resolved walker={_walker.name} world=True inv={(_inventory != null)} canister={(_canister != null)} brush={(_brush != null)}");
            if (!_initialDiagLogged)
            {
                _initialDiagLogged = true;
                LogDiagnostics();
            }
            if (_running)
            {
                var veh = ActiveVehicle;
                _wasMounted = veh != null;
                Vector3 startPos = veh != null ? veh.transform.position : _walker.transform.position;
                _vehicle.SetStartAnchor(startPos);
                _sweep.SetStartAnchor(startPos);
                if (veh != null)
                {
                    _vehicle.EnsurePlan(_world, veh, keepExistingIfClose: true);
                }
                else if (!DeliveryController.ShouldEnter(_inventory, _canister))
                {
                    _sweep.EnsurePlan(_world, _walker, _brush, _inventory, keepExistingIfClose: true);
                }
                _nextDbgAt = Time.unscaledTime + 2.0f;
            }
            return true;
        }

        private static MoonBrush ResolveBrush(MoonWalker walker)
        {
            if (walker == null) return null;

            var childBrush = walker.GetComponentInChildren<MoonBrush>();
            if (childBrush != null) return childBrush;

            var brushes = UnityEngine.Object.FindObjectsOfType<MoonBrush>();
            if (brushes == null || brushes.Length == 0) return null;

            foreach (var b in brushes)
            {
                if (b != null && b.walker == walker) return b;
            }

            return brushes
                .Where(b => b != null)
                .OrderBy(b => Vector3.Distance(b.transform.position, walker.transform.position))
                .FirstOrDefault();
        }

        private bool CheckManualInterrupt(out string reason)
        {
            reason = null;

            if (_walker != null)
            {
                try
                {
                    if (_walker.UIBlocked || _walker.ScreenBlocked || _walker.MenuBlocked ||
                        _walker.Climbing || _walker.Resting ||
                        _walker.Knocked || _walker.Travelling)
                    {
                        reason = "UI/state active";
                        return true;
                    }
                }
                catch { }
            }

            var kb = Keyboard.current;
            if (kb != null)
            {
                if (KeyActive(kb.wKey) || KeyActive(kb.aKey) || KeyActive(kb.sKey) || KeyActive(kb.dKey) ||
                    KeyActive(kb.spaceKey) || KeyActive(kb.leftShiftKey) || KeyActive(kb.leftCtrlKey) ||
                    KeyActive(kb.eKey) || KeyActive(kb.fKey) || KeyActive(kb.qKey) || KeyActive(kb.rKey) ||
                    KeyActive(kb.tabKey) || KeyActive(kb.escapeKey) ||
                    KeyActive(kb.upArrowKey) || KeyActive(kb.downArrowKey) ||
                    KeyActive(kb.leftArrowKey) || KeyActive(kb.rightArrowKey) ||
                    KeyActive(kb.bKey) || KeyActive(kb.mKey) || KeyActive(kb.cKey) ||
                    KeyActive(kb.vKey) || KeyActive(kb.gKey) || KeyActive(kb.xKey) ||
                    KeyActive(kb.digit1Key) || KeyActive(kb.digit2Key) || KeyActive(kb.digit3Key) ||
                    KeyActive(kb.digit4Key) || KeyActive(kb.digit5Key) || KeyActive(kb.digit6Key) ||
                    KeyActive(kb.digit7Key) || KeyActive(kb.digit8Key) || KeyActive(kb.digit9Key))
                {
                    reason = "keyboard";
                    return true;
                }
            }

            var mouse = Mouse.current;
            if (mouse != null)
            {
                if (ButtonActive(mouse.leftButton) || ButtonActive(mouse.rightButton) || ButtonActive(mouse.middleButton))
                {
                    reason = "mouse click";
                    return true;
                }
                if (ActiveVehicle == null)
                {
                    Vector2 delta = mouse.delta.ReadValue();
                    if (delta.sqrMagnitude > 36f)
                    {
                        reason = "mouse move";
                        return true;
                    }
                }
            }

            return false;
        }

        private static bool KeyActive(KeyControl key)
        {
            return key != null && (key.wasPressedThisFrame || key.isPressed);
        }

        private static bool ButtonActive(ButtonControl btn)
        {
            return btn != null && (btn.wasPressedThisFrame || btn.isPressed);
        }

        private void PauseByInterrupt(string reason)
        {
            _running = false;
            SweepController.ReleaseControls(_walker, _brush, L);
            VehicleController.ReleaseControls(ActiveVehicle);
            _hudStatus = $"AutoSweep [F8]: PAUSED ({reason}) - press F8";
            L.LogInfo($"auto-run paused by interrupt: {reason}");
        }

        private void UpdateIdleHud()
        {
            if (!_hudStatus.StartsWith("AutoSweep [F8]: PAUSED"))
            {
                _hudStatus = IdleHudText;
            }
        }

        private void OnApplicationQuit()
        {
            _vehicle?.SaveSpiralCheckpoint(force: true);
            _sweep?.SaveFootSpiralCheckpoint(force: true);
        }

        private void UpdateActiveHud()
        {
            if (_vehTripActive)
            {
                var v = ActiveVehicle;
                if (v != null)
                {
                    double dkg = 0.0;
                    try { dkg = v.DustKilograms; } catch { }
                    _hudStatus = _vehTripPhase == 0
                        ? $"AutoSweep [F9]: VEH unloading at garage | {dkg:F0}kg"
                        : $"AutoSweep [F9]: VEH return ({Vector3.Distance(v.transform.position, _vehTripReturn):F0}m)";
                    return;
                }
            }

            if (_tripActive && _walker != null)
            {
                double tkg = _inventory != null ? _inventory.Kilograms : 0.0;
                if (_tripPhase == TripPhase.Deposit)
                {
                    float d = _tripStation != null ? Vector3.Distance(_walker.transform.position, _tripStation.transform.position) : 0f;
                    _hudStatus = $"AutoSweep [F9]: TRIP deposit -> station ({d:F0}m) | {tkg:F2}kg";
                }
                else
                {
                    float d = Vector3.Distance(_walker.transform.position, _tripReturnPos);
                    _hudStatus = $"AutoSweep [F9]: TRIP return ({d:F0}m) | {tkg:F2}kg";
                }
                return;
            }

            var veh = ActiveVehicle;
            if (veh != null)
            {
                double vKg = 0.0;
                double vCap = 0.0;
                float spd = 0f;
                try { vKg = veh.DustKilograms; } catch { }
                try { vCap = veh.DustCapacityKg; } catch { }
                try { spd = veh.Speed; } catch { }
                string boostTag = _vehicle.Boosting ? " [BOOST]" : "";
                string clusterTag = _vehicle.ClusterCount > 1 ? $"(+{_vehicle.ClusterCount - 1})" : "";
                _hudStatus = $"AutoSweep [F8]: VEH Hex #{_vehicle.CurrentRegionId}{clusterTag} ({_vehicle.AnchorShortTag}+{_vehicle.BaseRingDepth}) {_vehicle.ModeLabel}{boostTag} | W={_vehicle.CleaningWidth:F1}m | {spd:F1}m/s | {vKg:F1}/{vCap:F0}kg";
                return;
            }

            double kg = _inventory != null ? _inventory.Kilograms : 0.0;
            double cap = _inventory != null ? _inventory.CapacityKg : 0.0;

            if (_delivery.IsActive)
            {
                float dist = _walker != null ? Vector3.Distance(_walker.transform.position, _delivery.TargetWalkPoint) : 0f;
                _hudStatus = $"AutoSweep [F8]: DELIVER -> {_delivery.CurrentTargetLabel} ({dist:F1}m) | {kg:F2}/{cap:F1}kg";
            }
            else
            {
                string keyTag = _sweep.IsHexCleanupMode ? "F6" : "F8";
                _hudStatus = $"AutoSweep [{keyTag}]: FOOT Hex #{_sweep.CurrentRegionId} ({_sweep.AnchorShortTag} {_sweep.ModeLabel}) | W={_sweep.PlannedBrushWidth:F1}m | {kg:F2}/{cap:F1}kg";
            }
        }

        private void LogPeriodicStatus()
        {
            if (_walker == null || _world == null) return;
            var veh = ActiveVehicle;
            if (veh != null)
            {
                Vector3 vp = veh.transform.position;
                float vmoved = Vector3.Distance(vp, _lastDbgPos);
                _lastDbgPos = vp;
                double vKg = 0.0;
                double vCap = 0.0;
                float vSpd = 0f;
                float vWidth = 0f;
                bool vClean = false;
                bool vBoost = false;
                try { vKg = veh.DustKilograms; } catch { }
                try { vCap = veh.DustCapacityKg; } catch { }
                try { vSpd = veh.Speed; } catch { }
                try { vWidth = veh.CleaningWidth; } catch { }
                try { vClean = veh.Cleaning; } catch { }
                try { vBoost = veh.Boosting || veh.BoostOn; } catch { }
                float vrgnProg = -1f;
                try { if (_vehicle.CurrentRegionId >= 0) vrgnProg = _world.RegionProgress(_vehicle.CurrentRegionId); } catch { }
                string cTag = _vehicle.ClusterCount > 1 ? $"[{_vehicle.ClusterCount}]" : "";
                L.LogInfo($"[dbg] Veh(hex#{_vehicle.CurrentRegionId}{cTag} {_vehicle.AnchorShortTag}+{_vehicle.BaseRingDepth} {_vehicle.ModeLabel}) moved={vmoved:F2} pos=({vp.x:F1},{vp.y:F1},{vp.z:F1}) dust={vKg:F1}/{vCap:F0} spd={vSpd:F1} clean={vClean} boost={vBoost} cleanW={vWidth:F2} rgnProg={vrgnProg:F3}");
                return;
            }

            Vector3 p = _walker.transform.position;
            Vector3 unitDir = (p - _world.transform.position).normalized;
            float moved = Vector3.Distance(p, _lastDbgPos);
            _lastDbgPos = p;
            double kg = _inventory != null ? _inventory.Kilograms : 0.0;
            bool sweeping = _brush != null && _brush.Sweeping;
            bool hasTarget = _brush != null && _brush.HasTarget;
            bool inContact = _brush != null && _brush.BrushInContact;
            float lockAng = _brush != null ? _brush.lockedSweepAngle : 0f;
            float rgnProg = -1f;
            float remAt = -1f;
            float visH = -1f;
            try { if (_sweep.CurrentRegionId >= 0) rgnProg = _world.RegionProgress(_sweep.CurrentRegionId); } catch { }
            try { remAt = _world.RemainingAt(unitDir); } catch { }
            try { visH = _world.VisibleDustHeight(p); } catch { }

            var tm = SweepController.ResolveToolMetrics(_world, _brush, _inventory);
            string mode = _delivery.IsActive
                ? $"Deliver({_delivery.CurrentTargetLabel})"
                : $"Sweep(hex#{_sweep.CurrentRegionId} F8+{_sweep.BaseRingDepth} {_sweep.ModeLabel})";
            L.LogInfo($"[dbg] {mode} moved={moved:F2} pos=({p.x:F1},{p.y:F1},{p.z:F1}) kg={kg:F2} sweep={sweeping} target={hasTarget} contact={inContact} lockAng={lockAng:F1} ahead={_sweep.LookAheadDist:F2}m bias={_sweep.PitchBias:F2} tool={tm.ToolName}(effW={tm.EffectiveWidth:F2},coreW={tm.CoreWidth:F2},effD={tm.EffectiveDepth:F2}) rgnProg={rgnProg:F3} remAt={remAt:F3} visH={visH:F4}");
        }

        private void LogDiagnostics()
        {
            if (!ResolveWorldRefs())
            {
                L.LogInfo("[diag] walker/world not resolved");
                return;
            }

            Vector3 p = _walker.transform.position;
            Vector3 centre = _world.transform.position;
            Vector3 unitDir = (p - centre).normalized;
            Vector3 basePos = HexPlanner.GetBaseAnchor(_world, p);
            float distToBase = Vector3.Distance(p, basePos);

            var tm = SweepController.ResolveToolMetrics(_world, _brush, _inventory);
            float effW = tm.EffectiveWidth;

            string invStr = _inventory != null ? $"kg={_inventory.Kilograms:F2}/{_inventory.CapacityKg:F2} full={_inventory.IsFull}" : "inv=none";
            string canStr = _canister != null ? $"carry={_canister.IsCarrying}(id={_canister.carriedId}) aimedBelt={_canister.aimedBelt} beltRoom={_canister.beltRoom}" : "canister=none";
            string brushStr = _brush != null
                ? $"tool={tm.ToolName} effW={tm.EffectiveWidth:F2}(def={tm.DefWidth:F2},brush={tm.BrushWidth:F2},mult={tm.WidthMult:F2}) coreW={tm.CoreWidth:F2} effD={tm.EffectiveDepth:F2}(def={tm.DefDepth:F2},brush={tm.BrushDepth:F2},mult={tm.DepthMult:F2}) edgeW={tm.EdgeWidth:F2} ret=({tm.ReticleWidth:F2},{tm.ReticleDepth:F2}) onePass={tm.ClearInOnePass} rate={tm.RemovalRate:F2} reach={tm.Reach:F2} sweep={_brush.Sweeping} target={_brush.HasTarget}"
                : "brush=none";

            int hexCell = -1;
            int regionId = -1;
            int baseRegionId = -1;
            float diameter = 0f;
            int cornerCount = 0;
            bool rgnComplete = false;
            float rgnProgress = 0f;
            float rgnRem = 0f;
            float rgnInit = 0f;
            float remAt = -1f;
            float rgnRemAt = -1f;
            float visH = -1f;
            float dustAround = -1f;

            try { hexCell = _world.WorldHexCell(p); } catch { }
            try
            {
                if (_world.Regions != null)
                {
                    regionId = _world.Regions.Find(unitDir);
                    baseRegionId = _world.Regions.Find((basePos - centre).normalized);
                    diameter = _world.Regions.ActualDiameter;
                    var corners = _world.Regions.Corners(regionId);
                    cornerCount = corners != null ? corners.Length : 0;
                }
            }
            catch { }
            try { if (regionId >= 0) rgnComplete = _world.IsRegionComplete(regionId); } catch { }
            try { if (regionId >= 0) rgnProgress = _world.RegionProgress(regionId); } catch { }
            try { if (regionId >= 0) rgnRem = _world.RegionRemainingDust(regionId); } catch { }
            try { if (regionId >= 0) rgnInit = _world.RegionInitialDust(regionId); } catch { }
            try { remAt = _world.RemainingAt(unitDir); } catch { }
            try { if (regionId >= 0) rgnRemAt = _world.RegionRemainingAt(regionId, unitDir); } catch { }
            try { visH = _world.VisibleDustHeight(p); } catch { }
            try { if (_brush != null) dustAround = _brush.DustAround(p, _walker.transform.up, effW); } catch { }

            float nearestBelt = float.MaxValue;
            float nearestProcBelt = float.MaxValue;
            int beltCount = 0;
            int procBelts = 0;
            int chambers = 0;
            int presses = 0;

            try
            {
                if (_world.depots != null)
                {
                    foreach (var kv in _world.depots)
                    {
                        var dep = kv.Value;
                        if (dep == null) continue;
                        if (dep.kind == MoonWorld.PressureChamberKind) chambers++;
                        else if (dep.kind == MoonWorld.StonePressKind) presses++;
                    }
                }
            }
            catch { }

            try
            {
                beltCount = _world.BuiltConveyorCount;
                if (_world.conveyors != null)
                {
                    foreach (var kv in _world.conveyors)
                    {
                        var b = kv.Value;
                        if (b == null || b.kind != MoonConveyorSnapshot.Belt) continue;
                        var role = DeliveryController.ClassifyBelt(_world, b);
                        bool isProc = role == DeliveryController.BeltRole.ChamberDustFeeder
                            || role == DeliveryController.BeltRole.PressDustFeeder;
                        if (isProc) procBelts++;

                        var path = _world.ConveyorPath(b);
                        if (path == null) continue;
                        float d = MoonWorld.NearestDistance(path, p);
                        float dist = Vector3.Distance(p, path.Point(d));
                        if (dist < nearestBelt) nearestBelt = dist;
                        if (isProc && dist < nearestProcBelt) nearestProcBelt = dist;
                    }
                }
            }
            catch { }

            float nearestStation = float.MaxValue;
            try
            {
                var st = _world.NearestStation(p);
                if (st != null && st.receiver != null)
                {
                    Vector3 mouth = st.receiver.Intake != null ? st.receiver.Intake.MouthPoint : st.receiver.transform.position;
                    nearestStation = Vector3.Distance(p, mouth);
                }
            }
            catch { }

            L.LogInfo($"[diag] running={_running} pos=({p.x:F1},{p.y:F1},{p.z:F1}) base=({basePos.x:F1},{basePos.y:F1},{basePos.z:F1}) distBase={distToBase:F1}m {invStr} | {canStr}");
            L.LogInfo($"[diag] {brushStr}");
            L.LogInfo($"[diag] hexCell={hexCell} regionId={regionId} baseRegionId={baseRegionId} diam={diameter:F2} corners={cornerCount} complete={rgnComplete} prog={rgnProgress:F3} rem={rgnRem:F2}/{rgnInit:F2}");
            L.LogInfo($"[diag] remAt(dir)={remAt:F3} rgnRemAt={rgnRemAt:F3} visH={visH:F4} dustAround={dustAround:F3} conveyors={beltCount} chambers={chambers} presses={presses} procBelts={procBelts} nearProcBelt={(nearestProcBelt < 1e6f ? nearestProcBelt.ToString("F1") + "m" : "none")} nearBelt={(nearestBelt < 1e6f ? nearestBelt.ToString("F1") + "m" : "none")} nearStation={(nearestStation < 1e6f ? nearestStation.ToString("F1") + "m" : "none")}");
            var veh = ActiveVehicle;
            if (veh != null)
            {
                try
                {
                    L.LogInfo($"[diag] vehicle={veh.name} cleanW={veh.CleaningWidth:F2} dust={veh.DustKilograms:F1}/{veh.DustCapacityKg:F0} spd={veh.Speed:F1}/{veh.MaximumSpeed:F1} boost={veh.Boosting}/{veh.BoostOn} storage={veh.StorageId}");
                }
                catch { }
            }
        }
    }
}
