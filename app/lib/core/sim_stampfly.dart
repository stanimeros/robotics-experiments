// A fake StampFly for testing the UI without hardware (works in the iOS Simulator).
// Mirrors the firmware's mission logic (experiments/2026-12-stampfly/src/mission.cpp):
// CAL -> PARK; takeoff -> FLY, climb to 0.30 m, hover 5 s -> LAND -> PARK; kill -> PARK at once.
import 'dart:async';
import 'dart:math' as math;

import 'protocol.dart';
import 'robolink_device.dart';

class SimulatedStampFly extends RoboLinkDevice {
  SimulatedStampFly() : super(name: 'SIM-StampFly');

  static const _target = 0.30, _climbS = 3.0, _hoverS = 5.0, _rate = 0.15;

  Timer? _loop;
  final _rnd = math.Random();
  String _mode = 'CAL';
  double _alt = 0.02, _bat = 4.10, _yaw = 0, _modeTime = 0, _flightTime = 0;

  @override
  Future<void> connect() async {
    setState(LinkState.connecting);
    await Future<void>.delayed(const Duration(milliseconds: 600));
    manifest = const Manifest(type: 'stampfly', name: 'StampFly (sim)', firmware: 'sim', heartbeatMs: 0);
    setState(LinkState.connected);
    appEvent('connected to simulator');
    _loop = Timer.periodic(const Duration(milliseconds: 100), (_) => _step(0.1));
  }

  void _setMode(String m) {
    _log('I', 'mode $_mode -> $m');
    _mode = m;
    _modeTime = 0;
  }

  void _log(String level, String text) =>
      receiveEvent(DeviceEvent.parse('$level|$text'.codeUnits));

  void _step(double dt) {
    _modeTime += dt;
    switch (_mode) {
      case 'CAL':
        if (_modeTime > 2) _setMode('PARK');
      case 'FLY':
        _flightTime += dt;
        _alt += (_target - _alt) * 0.08;
        _bat -= 0.002;
        if (_flightTime > _climbS + _hoverS) {
          _log('W', 'auto land: hop complete');
          _setMode('LAND');
        }
      case 'LAND':
        _flightTime += dt;
        _alt = math.max(0.02, _alt - _rate * dt);
        if (_alt < 0.1) _setMode('PARK');
      default:
        _alt = math.max(0.02, _alt - 1.0 * dt); // falls if killed mid-air
        _flightTime = 0;
    }
    final airborne = _mode == 'FLY' || _mode == 'LAND';
    double noise(double a) => (_rnd.nextDouble() - 0.5) * 2 * a;
    _yaw += airborne ? noise(0.5) : 0;
    receiveTelemetry({
      'mode': _mode,
      'alt': (_alt + noise(airborne ? 0.01 : 0.002)).toStringAsFixed(3),
      'ref': _target.toStringAsFixed(2),
      'bat': _bat.toStringAsFixed(2),
      'roll': noise(airborne ? 2 : 0.2).toStringAsFixed(1),
      'pitch': noise(airborne ? 2 : 0.2).toStringAsFixed(1),
      'yaw': _yaw.toStringAsFixed(1),
      'front': '8190',
      'ft': _flightTime.toStringAsFixed(1),
      'link': '1',
    });
  }

  @override
  Future<void> send(String text) async {
    switch (text) {
      case 'c:takeoff' when _mode == 'PARK':
        _log('I', 'takeoff: hop to 0.30 m, hover 5 s');
        _flightTime = 0;
        _setMode('FLY');
      case 'c:land' when _mode == 'FLY':
        _log('W', 'auto land: land command');
        _setMode('LAND');
      case 'c:kill':
        if (_mode == 'PARK' && _modeTime < 0.5) return; // repeats of the same kill
        _log('E', 'KILL: kill command');
        _setMode('PARK');
    }
  }

  @override
  Future<void> close() async {
    _loop?.cancel();
    setState(LinkState.disconnected);
  }
}
