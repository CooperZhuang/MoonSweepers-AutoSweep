using System;
using System.Collections.Generic;
using BepInEx.Logging;
using MoonCleaners;
using UnityEngine;

namespace MoonAutoSweep
{
    public sealed class DeliveryController
    {
        public enum TargetKind { None, Belt, Machine, Station }
        public enum BeltRole { Regular, ChamberDustFeeder, PressDustFeeder, SandOnlySkip }
        private enum SubState { WalkToTarget, AimAndDeposit }

        private readonly SweepController _sweep;
        private readonly ManualLogSource _log;

        private SubState _subState = SubState.WalkToTarget;
        private TargetKind _targetKind = TargetKind.None;
        private BeltRole _targetBeltRole = BeltRole.Regular;
        private int _targetBeltId = -1;
        private int _targetMachineId = -1;
        private int _targetMachineKind = -1;
        private MoonDustStation _targetStation;
        private Vector3 _targetWalkPoint;
        private Vector3 _targetAimPoint;
        private float _startedAt;
        private float _aimEnteredAt;
        private float _nextActionAt;
        private float _walkBestDist = float.MaxValue;
        private float _walkProgressAt;
        private int _actionFailures;
        private int _beltRoomWaits;
        private bool _needLookDownForPack;
        private bool _skipBeltsThisTrip;
        private bool _machineTriedClose;
        private readonly HashSet<int> _fullBelts = new HashSet<int>();
        private readonly HashSet<int> _fullMachines = new HashSet<int>();
        private readonly Dictionary<int, float> _machineFullUntil = new Dictionary<int, float>();

        public bool IsActive { get; private set; }
        public bool ShouldPauseAfterFailure { get; private set; }
        public TargetKind CurrentTargetKind => _targetKind;
        public BeltRole CurrentBeltRole => _targetBeltRole;
        public string CurrentTargetLabel
        {
            get
            {
                if (_targetKind == TargetKind.Station) return "Station";
                if (_targetKind == TargetKind.Machine)
                {
                    if (_targetMachineKind == MoonWorld.PressureChamberKind) return $"Chamber #{_targetMachineId}";
                    if (_targetMachineKind == MoonWorld.StonePressKind) return $"Press #{_targetMachineId}";
                    if (_targetMachineKind == MoonWorld.PackagerKind) return $"Packager #{_targetMachineId}";
                    return $"Machine #{_targetMachineId}";
                }
                if (_targetKind != TargetKind.Belt) return "None";
                return _targetBeltRole switch
                {
                    BeltRole.ChamberDustFeeder => $"Chamber Belt #{_targetBeltId}",
                    BeltRole.PressDustFeeder => $"Press Belt #{_targetBeltId}",
                    _ => $"Belt #{_targetBeltId}"
                };
            }
        }
        public Vector3 TargetWalkPoint => _targetWalkPoint;

        public DeliveryController(SweepController sweep, ManualLogSource log)
        {
            _sweep = sweep;
            _log = log;
        }

        public static bool ShouldEnter(MoonDustInventory inventory, MoonDustCanisterInteraction canister)
        {
            if (canister != null && canister.IsCarrying) return true;
            if (inventory != null && inventory.IsFull) return true;
            return false;
        }

        public void Begin(MoonWorld world, MoonWalker walker, MoonBrush brush, MoonDustInventory inventory, MoonDustCanisterInteraction canister)
        {
            IsActive = true;
            ShouldPauseAfterFailure = false;
            _subState = SubState.WalkToTarget;
            _startedAt = Time.unscaledTime;
            _aimEnteredAt = 0f;
            _nextActionAt = 0f;
            _walkBestDist = float.MaxValue;
            _walkProgressAt = Time.unscaledTime;
            _actionFailures = 0;
            _beltRoomWaits = 0;
            _needLookDownForPack = false;
            _skipBeltsThisTrip = false;
            _machineTriedClose = false;
            _fullBelts.Clear();
            _fullMachines.Clear();

            if (brush != null) { try { brush.TestSweep = false; } catch { } }
            _sweep.ResetStuckState(walker.transform.position);

            FindDeliveryTarget(world, walker.transform.position);
            double kg = inventory != null ? inventory.Kilograms : 0.0;
            bool carrying = canister != null && canister.IsCarrying;
            _log.LogInfo($"Delivery started: kg={kg:F2} carrying={carrying} target={CurrentTargetLabel} dist={Vector3.Distance(walker.transform.position, _targetWalkPoint):F1}m");
        }

        // F9: explicit trip to the base dust station, regardless of fill level.
        public void BeginStationTrip(MoonWorld world, MoonWalker walker, MoonDustStation station)
        {
            if (station == null || walker == null) return;
            Reset();
            IsActive = true;
            ShouldPauseAfterFailure = false;
            _subState = SubState.WalkToTarget;
            _startedAt = Time.unscaledTime;
            _aimEnteredAt = 0f;
            _nextActionAt = 0f;
            _actionFailures = 0;
            _beltRoomWaits = 0;
            _needLookDownForPack = false;
            _machineTriedClose = false;
            _targetKind = TargetKind.Station;
            _targetStation = station;
            Vector3 mouth = station.Intake != null ? station.Intake.MouthPoint : station.transform.position;
            _targetWalkPoint = mouth;
            _targetAimPoint = mouth;
            _walkBestDist = Vector3.Distance(walker.transform.position, mouth);
            _walkProgressAt = Time.unscaledTime;
            _sweep.ResetStuckState(walker.transform.position);
            _log.LogInfo($"Station trip started: dist={_walkBestDist:F1}m station=({mouth.x:F1},{mouth.y:F1},{mouth.z:F1})");
        }

        public void Reset()
        {
            IsActive = false;
            ShouldPauseAfterFailure = false;
            _targetKind = TargetKind.None;
            _targetBeltRole = BeltRole.Regular;
            _targetBeltId = -1;
            _targetMachineId = -1;
            _targetMachineKind = -1;
            _targetStation = null;
            _needLookDownForPack = false;
            _machineTriedClose = false;
        }

        public bool Tick(MoonWorld world, MoonWalker walker, MoonBrush brush, MoonDustInventory inventory, MoonDustCanisterInteraction canister, float dt)
        {
            if (!IsActive || world == null || walker == null)
            {
                IsActive = false;
                return false;
            }

            bool carrying = canister != null && canister.IsCarrying;
            double kg = inventory != null ? inventory.Kilograms : 0.0;
            bool isFull = inventory != null && inventory.IsFull;

            // Exit invariant: never leave delivery while carrying a canister, and empty down to < 0.05 kg when possible
            if (!carrying && kg < 0.05 && !isFull)
            {
                _log.LogInfo($"Delivery complete: kg={kg:F2}");
                IsActive = false;
                return false;
            }

            float now = Time.unscaledTime;

            if (_targetKind == TargetKind.None)
            {
                FindDeliveryTarget(world, walker.transform.position);
                if (_targetKind == TargetKind.None)
                {
                    _log.LogWarning("No delivery belt, machine, or station found");
                    if (carrying && canister != null) { try { canister.TryDrop(out _); } catch { } }
                    if (isFull) ShouldPauseAfterFailure = true;
                    IsActive = false;
                    return false;
                }
            }

            if (_subState == SubState.WalkToTarget)
            {
                float dist = Vector3.Distance(walker.transform.position, _targetWalkPoint);
                float arriveRadius = _targetKind == TargetKind.Belt
                    ? 2.4f
                    : (_targetKind == TargetKind.Machine ? (_machineTriedClose ? 3.6f : 5.5f) : 4.5f);

                if (dist <= arriveRadius)
                {
                    _subState = SubState.AimAndDeposit;
                    _aimEnteredAt = now;
                    _nextActionAt = now + 0.10f;
                    _needLookDownForPack = false;
                    _actionFailures = 0;
                    _beltRoomWaits = 0;
                    SweepController.SetTestMode(walker, true, _log);
                    walker.TestMove = Vector2.zero;
                    walker.TestJump = false;
                    return true;
                }

                if (now - _startedAt > 45.0f)
                {
                    _log.LogWarning($"Delivery walk timeout ({dist:F1}m from {CurrentTargetLabel})");
                    if (_targetKind == TargetKind.Machine && _targetMachineId >= 0)
                    {
                        _machineFullUntil[_targetMachineId] = now + 60.0f;
                    }
                    else if (_targetKind == TargetKind.Belt && _targetBeltId >= 0)
                    {
                        _fullBelts.Add(_targetBeltId);
                    }
                    if (carrying && canister != null) { try { canister.TryDrop(out _); } catch { } }
                    if (isFull) ShouldPauseAfterFailure = true;
                    IsActive = false;
                    return false;
                }

                if (dist < _walkBestDist - 1.0f)
                {
                    _walkBestDist = dist;
                    _walkProgressAt = now;
                }
                else if (now - _walkProgressAt > 8.0f)
                {
                    _log.LogInfo($"Delivery target unreachable/stalled ({CurrentTargetLabel}, dist={dist:F1}m), rerouting");
                    if (_targetKind == TargetKind.Belt)
                    {
                        _fullBelts.Add(_targetBeltId);
                    }
                    else if (_targetKind == TargetKind.Machine)
                    {
                        _fullMachines.Add(_targetMachineId);
                        _machineFullUntil[_targetMachineId] = now + 30.0f;
                    }
                    SwitchToFallbackOrFinish(world, walker, isFull);
                    return IsActive;
                }

                _sweep.UpdateStuckRecovery(walker, walker.transform.position, now);
                _sweep.DriveTowards(world, walker, brush, _targetWalkPoint, sweep: false, dt: dt);
                return true;
            }

            // SubState.AimAndDeposit
            SweepController.SetTestMode(walker, true, _log);
            walker.TestMove = Vector2.zero;
            walker.TestJump = false;
            if (brush != null) { try { brush.TestSweep = false; } catch { } }

            if (now - _aimEnteredAt > 25.0f)
            {
                _log.LogWarning($"Delivery aim/deposit timeout at {CurrentTargetLabel} (carrying={carrying}, kg={kg:F2}, failures={_actionFailures})");
                if (carrying && canister != null) { try { canister.TryDrop(out _); } catch { } }
                if (inventory != null && inventory.IsFull) ShouldPauseAfterFailure = true;
                IsActive = false;
                return false;
            }

            if (_needLookDownForPack)
            {
                Vector3 downLook = (walker.transform.forward * 1.2f - walker.transform.up * 3.0f).normalized;
                walker.TestLook(downLook);
            }
            else
            {
                Vector3 eye = walker.viewCamera != null
                    ? walker.viewCamera.transform.position
                    : walker.transform.position + walker.transform.up * walker.eyeOffset;
                Vector3 aimDir = (_targetAimPoint - eye);
                if (aimDir.sqrMagnitude > 0.0001f)
                {
                    walker.TestLook(aimDir.normalized);
                }
            }

            if (now < _nextActionAt) return true;
            _nextActionAt = now + 0.15f;

            if (_needLookDownForPack)
            {
                _needLookDownForPack = false;
                if (canister != null)
                {
                    try
                    {
                        bool packed = canister.TryPackToHands(out string packMsg);
                        _log.LogInfo($"TryPackToHands={packed} msg={packMsg} carrying={canister.IsCarrying}");
                        if (!packed) _actionFailures++;
                    }
                    catch (Exception ex)
                    {
                        _log.LogError("TryPackToHands: " + ex.Message);
                        _actionFailures++;
                    }
                }
                return true;
            }

            if (_targetKind == TargetKind.Belt)
            {
                HandleBeltDeposit(world, walker, inventory, canister, carrying, kg, isFull, now);
            }
            else if (_targetKind == TargetKind.Machine)
            {
                HandleMachineDeposit(world, walker, inventory, canister, carrying, kg, isFull, now);
            }
            else if (_targetKind == TargetKind.Station)
            {
                HandleStationDeposit(walker, inventory, canister, carrying, kg, isFull, now);
            }

            return IsActive;
        }

        private bool TryShiftOrWalkToEmptyBeltSpot(MoonWorld world, MoonWalker walker)
        {
            if (world == null || walker == null || _targetBeltId < 0) return false;
            try
            {
                if (!world.TryGetConveyor(_targetBeltId, out var belt) || belt == null) return false;
                Vector3 playerPos = walker.transform.position;

                if (FindBestEmptyBeltSpot(world, belt, playerPos, 4.8f, out Vector3 nearEmpty, out _) &&
                    Vector3.Distance(nearEmpty, _targetAimPoint) > 0.25f)
                {
                    _targetAimPoint = nearEmpty;
                    _nextActionAt = Time.unscaledTime + 0.14f;
                    return true;
                }

                if (FindBestEmptyBeltSpot(world, belt, playerPos, 24.0f, out Vector3 farEmpty, out _))
                {
                    float walkDist = Vector3.Distance(playerPos, farEmpty);
                    _targetWalkPoint = farEmpty;
                    _targetAimPoint = farEmpty;
                    _subState = SubState.WalkToTarget;
                    _walkBestDist = walkDist;
                    _walkProgressAt = Time.unscaledTime;
                    _beltRoomWaits = 0;
                    _sweep.ResetStuckState(playerPos);
                    _log.LogInfo($"Belt #{_targetBeltId} spot full, walking {walkDist:F1}m to empty slot");
                    return true;
                }
            }
            catch { }
            return false;
        }

        private void HandleBeltDeposit(
            MoonWorld world,
            MoonWalker walker,
            MoonDustInventory inventory,
            MoonDustCanisterInteraction canister,
            bool carrying,
            double kg,
            bool isFull,
            float now)
        {
            if (canister == null)
            {
                IsActive = false;
                return;
            }

            try { canister.AimBelt(); } catch { }

            if (carrying)
            {
                // Never call TryPlaceCarried unless aimed at an open belt slot (prevents dropping onto ground!)
                if (canister.aimedBelt > 0 && canister.beltRoom)
                {
                    string msg = "";
                    bool ok = false;
                    try { ok = canister.TryPlaceCarried(out msg); } catch (Exception ex) { msg = ex.Message; }
                    _log.LogInfo($"Belt place (belt #{_targetBeltId}, aimed={canister.aimedBelt}, room={canister.beltRoom}) ok={ok} msg={msg}");
                    if (ok || !canister.IsCarrying)
                    {
                        _actionFailures = 0;
                        _beltRoomWaits = 0;
                        _aimEnteredAt = now;
                        return;
                    }
                }

                if (TryShiftOrWalkToEmptyBeltSpot(world, walker))
                {
                    return;
                }

                if (_beltRoomWaits < 6)
                {
                    _beltRoomWaits++;
                    _nextActionAt = now + 0.40f;
                    return;
                }

                _fullBelts.Add(_targetBeltId);
                SwitchToFallbackOrFinish(world, walker, isFull);
                return;
            }

            if (kg < 1.0 && !isFull)
            {
                // Partial remainder (< 1 kg) cannot form a 1kg belt capsule; finish cleanly
                _log.LogInfo($"Delivery complete (belt min 1kg): kg={kg:F2}");
                IsActive = false;
                return;
            }

            // Re-target an empty spot if current aim lost room; wait one tick for TestLook rotation
            if (!canister.beltRoom || canister.aimedBelt <= 0)
            {
                if (TryShiftOrWalkToEmptyBeltSpot(world, walker))
                {
                    return;
                }
            }

            string beltMsg = "";
            bool packedOnBelt = false;
            try { packedOnBelt = canister.TryPackOnBelt(out beltMsg); } catch (Exception ex) { beltMsg = ex.Message; }
            _log.LogInfo($"TryPackOnBelt (belt #{_targetBeltId}, aimed={canister.aimedBelt}, room={canister.beltRoom}) ok={packedOnBelt} msg={beltMsg}");

            if (packedOnBelt)
            {
                _actionFailures = 0;
                _beltRoomWaits = 0;
                _aimEnteredAt = now;
                return;
            }

            if (!canister.beltRoom || (beltMsg != null && beltMsg.Contains("没有空位")))
            {
                if (TryShiftOrWalkToEmptyBeltSpot(world, walker))
                {
                    return;
                }
                if (_beltRoomWaits < 6)
                {
                    _beltRoomWaits++;
                    _nextActionAt = now + 0.40f;
                    return;
                }
            }

            _actionFailures++;
            if (canister.beltRoom && (_actionFailures == 1 || _actionFailures == 3))
            {
                _needLookDownForPack = true;
                return;
            }

            _fullBelts.Add(_targetBeltId);
            SwitchToFallbackOrFinish(world, walker, isFull);
        }

        private void HandleMachineDeposit(
            MoonWorld world,
            MoonWalker walker,
            MoonDustInventory inventory,
            MoonDustCanisterInteraction canister,
            bool carrying,
            double kg,
            bool isFull,
            float now)
        {
            if (carrying && canister != null)
            {
                string cMsg = "";
                bool ok = false;
                try { ok = canister.UseCarriedAt(out cMsg); } catch { }
                _log.LogInfo($"Machine UseCarriedAt ({CurrentTargetLabel}) ok={ok} msg={cMsg}");
                if (ok || !canister.IsCarrying)
                {
                    _actionFailures = 0;
                    _aimEnteredAt = now;
                    return;
                }
                _fullMachines.Add(_targetMachineId);
                SwitchToFallbackOrFinish(world, walker, isFull);
                return;
            }

            if (kg >= 0.05)
            {
                string pid = inventory != null ? inventory.playerId : null;
                string msg = "";
                double loaded = 0.0;
                try
                {
                    loaded = world.IsPackager(_targetMachineId)
                        ? world.LoadPackager(pid, _targetMachineId, out msg)
                        : world.LoadProcessor(pid, _targetMachineId, out msg);
                }
                catch (Exception ex)
                {
                    msg = ex.Message;
                }

                _log.LogInfo($"Machine load ({CurrentTargetLabel}) loaded={loaded:F2}kg msg={msg}");
                if (loaded > 0.001)
                {
                    _machineTriedClose = false;
                    _actionFailures = 0;
                    _aimEnteredAt = now;
                    return;
                }

                bool msgFull = !string.IsNullOrEmpty(msg)
                    && (msg.Contains("满") || msg.IndexOf("full", StringComparison.OrdinalIgnoreCase) >= 0);
                if (msgFull)
                {
                    _machineFullUntil[_targetMachineId] = now + 120.0f;
                    _fullMachines.Add(_targetMachineId);
                    SwitchToFallbackOrFinish(world, walker, isFull);
                    return;
                }

                if (!_machineTriedClose && Vector3.Distance(walker.transform.position, _targetWalkPoint) > 3.8f)
                {
                    _machineTriedClose = true;
                    _subState = SubState.WalkToTarget;
                    return;
                }
            }

            _machineFullUntil[_targetMachineId] = now + 20.0f;
            _fullMachines.Add(_targetMachineId);
            SwitchToFallbackOrFinish(world, walker, isFull);
        }

        private void HandleStationDeposit(
            MoonWalker walker,
            MoonDustInventory inventory,
            MoonDustCanisterInteraction canister,
            bool carrying,
            double kg,
            bool isFull,
            float now)
        {
            if (carrying && canister != null)
            {
                string msg = "";
                bool ok = false;
                try { ok = canister.UseCarriedAt(out msg); } catch { }
                if (!ok && _targetStation != null)
                {
                    try
                    {
                        double delivered = _targetStation.DeliverCapsule(walker, canister.carriedId, out msg);
                        ok = delivered > 0.001 || !canister.IsCarrying;
                    }
                    catch { }
                }
                if (!ok)
                {
                    try { ok = canister.TryThrowCarried(0.5f, out msg); } catch { }
                }

                _log.LogInfo($"Station capsule deliver ok={ok} msg={msg} carrying={canister.IsCarrying}");
                if (ok || !canister.IsCarrying)
                {
                    _actionFailures = 0;
                    _aimEnteredAt = now;
                    return;
                }

                _actionFailures++;
                if (_actionFailures >= 3)
                {
                    try { canister.TryDrop(out _); } catch { }
                    if (isFull) ShouldPauseAfterFailure = true;
                    IsActive = false;
                }
                return;
            }

            if (_targetStation != null && kg >= 0.05)
            {
                double deposited = 0.0;
                try { deposited = _targetStation.Deposit(walker); } catch (Exception ex) { _log.LogError("Station.Deposit: " + ex.Message); }
                if (deposited > 0.001)
                {
                    _log.LogInfo($"Station.Deposit={deposited:F2}kg");
                    _actionFailures = 0;
                    _aimEnteredAt = now;
                    return;
                }
            }

            _actionFailures++;
            if (kg >= 1.0 && _actionFailures <= 2)
            {
                _needLookDownForPack = true;
                return;
            }

            if (!isFull)
            {
                IsActive = false;
            }
            else if (_actionFailures >= 4)
            {
                ShouldPauseAfterFailure = true;
                IsActive = false;
            }
        }

        private void SwitchToFallbackOrFinish(MoonWorld world, MoonWalker walker, bool isFull)
        {
            _targetKind = TargetKind.None;
            _machineTriedClose = false;
            FindDeliveryTarget(world, walker.transform.position);
            if (_targetKind != TargetKind.None)
            {
                _subState = SubState.WalkToTarget;
                _walkBestDist = float.MaxValue;
                _walkProgressAt = Time.unscaledTime;
                _actionFailures = 0;
                _beltRoomWaits = 0;
                _sweep.ResetStuckState(walker.transform.position);
                return;
            }

            if (!isFull)
            {
                IsActive = false;
                return;
            }

            _skipBeltsThisTrip = true;
            FindDeliveryTarget(world, walker.transform.position);
            if (_targetKind == TargetKind.Station)
            {
                _subState = SubState.WalkToTarget;
                _actionFailures = 0;
                _beltRoomWaits = 0;
                _sweep.ResetStuckState(walker.transform.position);
            }
            else
            {
                ShouldPauseAfterFailure = true;
                IsActive = false;
            }
        }

        private void ShiftBeltAimToEmptySpot(MoonWorld world, Vector3 playerPos)
        {
            if (world == null || _targetBeltId < 0) return;
            try
            {
                if (world.TryGetConveyor(_targetBeltId, out var belt))
                {
                    if (FindBestEmptyBeltSpot(world, belt, playerPos, 4.8f, out Vector3 emptyPos, out _))
                    {
                        _targetAimPoint = emptyPos;
                    }
                }
            }
            catch { }
        }

        public static bool FindBestEmptyBeltSpot(
            MoonWorld world,
            MoonConveyorSnapshot belt,
            Vector3 refPos,
            float maxDistFromRef,
            out Vector3 bestPlacePos,
            out float bestDist)
        {
            bestPlacePos = Vector3.zero;
            bestDist = maxDistFromRef;
            bool found = false;

            if (world == null || belt == null) return false;
            var path = world.ConveyorPath(belt);
            if (path == null) return false;

            float nearD = MoonWorld.NearestDistance(path, refPos);
            Vector3 nearPt = path.Point(nearD);
            float nearDist = Vector3.Distance(refPos, nearPt);
            if (nearDist < bestDist && world.BeltPlacement(belt.id, nearPt, out Vector3 nearPlace, out _, out _))
            {
                bestDist = nearDist;
                bestPlacePos = nearPlace;
                found = true;
            }

            float len = path.Length;
            for (float s = 0.4f; s <= len - 0.4f; s += 0.6f)
            {
                Vector3 pt = path.Point(s);
                float d = Vector3.Distance(refPos, pt);
                if (d < bestDist && world.BeltPlacement(belt.id, pt, out Vector3 placePos, out _, out _))
                {
                    bestDist = d;
                    bestPlacePos = placePos;
                    found = true;
                }
            }

            return found;
        }

        public static BeltRole ClassifyBelt(MoonWorld world, MoonConveyorSnapshot startBelt)
        {
            if (world == null || startBelt == null) return BeltRole.Regular;

            try
            {
                var visited = new HashSet<int> { startBelt.id };
                MoonConveyorSnapshot cur = startBelt;

                for (int hop = 0; hop < 32 && cur != null; hop++)
                {
                    MoonDepotSnapshot machine = null;
                    int input = -1;
                    bool hitMachine = false;

                    try { hitMachine = world.MachineInputAt(cur.end, out machine, out input); } catch { hitMachine = false; }
                    if (!hitMachine)
                    {
                        try { hitMachine = world.FindMachineInput(cur.end, out machine, out input); } catch { hitMachine = false; }
                    }

                    if (hitMachine && machine != null)
                    {
                        if (machine.kind == MoonWorld.PressureChamberKind && input == MoonWorld.ChamberDustIn)
                            return BeltRole.ChamberDustFeeder;
                        if (machine.kind == MoonWorld.StonePressKind && input == MoonWorld.PressDustIn)
                            return BeltRole.PressDustFeeder;
                        if (machine.kind == MoonWorld.StonePressKind && input == MoonWorld.PressSandIn)
                            return BeltRole.SandOnlySkip;
                        return BeltRole.Regular;
                    }

                    MoonConveyorSnapshot next = null;
                    try { next = world.BeltStartingAt(cur.end); } catch { next = null; }
                    if (next == null || !visited.Add(next.id)) break;
                    cur = next;
                }
            }
            catch { }

            return BeltRole.Regular;
        }

        private void FindDeliveryTarget(MoonWorld world, Vector3 playerPos)
        {
            _targetKind = TargetKind.None;
            _targetBeltRole = BeltRole.Regular;
            _targetBeltId = -1;
            _targetMachineId = -1;
            _targetMachineKind = -1;
            _targetStation = null;

            if (world == null) return;

            const float MachineBonusMeters = 35f;
            float bestTier1Score = 180f;
            TargetKind bestTier1Kind = TargetKind.None;
            int bestTier1Id = -1;
            int bestTier1MachineKind = -1;
            BeltRole bestTier1Role = BeltRole.Regular;
            Vector3 bestTier1Point = Vector3.zero;

            float bestRegDist = 60f;
            int bestRegId = -1;
            Vector3 bestRegPoint = Vector3.zero;

            // Scan conveyors (Tier 1 processing feeders vs Tier 2 regular belts)
            if (!_skipBeltsThisTrip && world.conveyors != null)
            {
                try
                {
                    foreach (var kv in world.conveyors)
                    {
                        var belt = kv.Value;
                        if (belt == null || belt.kind != MoonConveyorSnapshot.Belt) continue;
                        if (_fullBelts.Contains(belt.id)) continue;

                        BeltRole role = ClassifyBelt(world, belt);
                        if (role == BeltRole.SandOnlySkip) continue;

                        bool isProc = role == BeltRole.ChamberDustFeeder || role == BeltRole.PressDustFeeder;
                        float maxRange = isProc ? Mathf.Min(100f, bestTier1Score) : bestRegDist;

                        if (FindBestEmptyBeltSpot(world, belt, playerPos, maxRange, out Vector3 placePos, out float spotDist))
                        {
                            if (isProc)
                            {
                                bestTier1Score = spotDist;
                                bestTier1Kind = TargetKind.Belt;
                                bestTier1Id = belt.id;
                                bestTier1Role = role;
                                bestTier1Point = placePos;
                            }
                            else
                            {
                                bestRegDist = spotDist;
                                bestRegId = belt.id;
                                bestRegPoint = placePos;
                            }
                        }
                    }
                }
                catch (Exception ex)
                {
                    _log.LogWarning("Belt scan error: " + ex.Message);
                }
            }

            // Scan direct processing machines & packagers (Tier 1, prioritized with a 35m bonus over belts)
            if (!_skipBeltsThisTrip && world.depots != null)
            {
                try
                {
                    float now = Time.unscaledTime;
                    Vector3 worldCentre = world.transform.position;
                    foreach (var kv in world.depots)
                    {
                        var dep = kv.Value;
                        if (dep == null || _fullMachines.Contains(dep.id)) continue;
                        if (_machineFullUntil.TryGetValue(dep.id, out float fullUntil) && now < fullUntil) continue;

                        bool isPackager = dep.kind == MoonWorld.PackagerKind;
                        try { if (!isPackager) isPackager = world.IsPackager(dep.id); } catch { }
                        bool isProc = false;
                        try { isProc = MoonWorld.IsProcessor(dep.kind); } catch { isProc = false; }
                        bool isProcMachine = isProc
                            || dep.kind == MoonWorld.PressureChamberKind
                            || dep.kind == MoonWorld.StonePressKind
                            || isPackager;
                        if (!isProcMachine) continue;

                        if (isPackager)
                        {
                            try
                            {
                                if (world.PackagerKilograms(dep.id) >= MoonWorld.PackagerCapacityKg - 1.0)
                                    continue;
                            }
                            catch { }
                        }

                        Vector3 mPos = worldCentre + new Vector3(dep.x, dep.y, dep.z);
                        float d = Vector3.Distance(playerPos, mPos);
                        if (d <= 180f)
                        {
                            float score = d - MachineBonusMeters;
                            if (score < bestTier1Score)
                            {
                                bestTier1Score = score;
                                bestTier1Kind = TargetKind.Machine;
                                bestTier1Id = dep.id;
                                bestTier1MachineKind = dep.kind;
                                bestTier1Point = mPos;
                            }
                        }
                    }
                }
                catch (Exception ex)
                {
                    _log.LogWarning("Machine scan error: " + ex.Message);
                }
            }

            if (bestTier1Kind == TargetKind.Belt)
            {
                _targetKind = TargetKind.Belt;
                _targetBeltRole = bestTier1Role;
                _targetBeltId = bestTier1Id;
                _targetWalkPoint = bestTier1Point;
                _targetAimPoint = bestTier1Point;
                return;
            }

            if (bestTier1Kind == TargetKind.Machine)
            {
                _targetKind = TargetKind.Machine;
                _targetMachineId = bestTier1Id;
                _targetMachineKind = bestTier1MachineKind;
                _targetWalkPoint = bestTier1Point;
                _targetAimPoint = bestTier1Point;
                return;
            }

            if (bestRegId >= 0)
            {
                _targetKind = TargetKind.Belt;
                _targetBeltRole = BeltRole.Regular;
                _targetBeltId = bestRegId;
                _targetWalkPoint = bestRegPoint;
                _targetAimPoint = bestRegPoint;
                return;
            }

            // Fallback to nearest MoonDustStation
            MoonDustStation bestStation = null;
            float bestStationDist = float.MaxValue;

            try
            {
                var collector = world.NearestStation(playerPos);
                if (collector != null && collector.receiver != null)
                {
                    bestStation = collector.receiver;
                }
            }
            catch { }

            if (bestStation == null)
            {
                try
                {
                    var stations = UnityEngine.Object.FindObjectsOfType<MoonDustStation>();
                    if (stations != null)
                    {
                        foreach (var s in stations)
                        {
                            if (s == null) continue;
                            float d = Vector3.Distance(playerPos, s.transform.position);
                            if (d < bestStationDist)
                            {
                                bestStationDist = d;
                                bestStation = s;
                            }
                        }
                    }
                }
                catch { }
            }

            if (bestStation != null)
            {
                _targetKind = TargetKind.Station;
                _targetStation = bestStation;
                Vector3 mouth = bestStation.Intake != null ? bestStation.Intake.MouthPoint : bestStation.transform.position;
                _targetWalkPoint = mouth;
                _targetAimPoint = mouth;
            }
        }
    }
}
