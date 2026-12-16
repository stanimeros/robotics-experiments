import 'package:flutter_test/flutter_test.dart';
import 'package:mission_control/core/protocol.dart';
import 'package:mission_control/core/sim_drone.dart';

void main() {
  test('parses telemetry and events', () {
    expect(parseTelemetry('mode=FLY;alt=0.312'.codeUnits), {'mode': 'FLY', 'alt': '0.312'});
    final e = DeviceEvent.parse('W|auto land: link lost'.codeUnits);
    expect(e.level, LogLevel.warning);
    expect(e.text, 'auto land: link lost');
  });

  testWidgets('simulated drone runs a full hop and obeys kill', (tester) async {
    final sim = SimulatedDrone();
    final connecting = sim.connect();
    await tester.pump(const Duration(seconds: 1));
    await connecting;
    await tester.pump(const Duration(seconds: 3));
    expect(sim.telemetry['mode'], 'PARK');

    expect(sim.telemetry['nn'], '0'); // PID at power-on
    await sim.setParam('nn', 1);
    await tester.pump(const Duration(milliseconds: 200));
    expect(sim.telemetry['nn'], '1');

    await sim.control('takeoff');
    await tester.pump(const Duration(seconds: 1));
    expect(sim.telemetry['mode'], 'PREP'); // calibrates first
    await sim.setParam('nn', 0); // locked once it is taking off
    await tester.pump(const Duration(milliseconds: 200));
    expect(sim.telemetry['nn'], '1');
    await tester.pump(const Duration(seconds: 5));
    expect(sim.telemetry['mode'], 'FLY');
    expect(sim.num('alt')!, greaterThan(0.2));

    await tester.pump(const Duration(seconds: 10)); // hover ends, lands by itself
    expect(sim.telemetry['mode'], 'PARK');

    await sim.control('takeoff');
    await tester.pump(const Duration(seconds: 5));
    await sim.control('kill');
    await tester.pump(const Duration(milliseconds: 200));
    expect(sim.telemetry['mode'], 'PARK');
    expect(sim.events.where((e) => e.text.startsWith('KILL')).length, 1);

    await sim.close();
    sim.dispose();
  });

  testWidgets('sticks turn off the hop timer and move the target height', (tester) async {
    final sim = SimulatedDrone();
    final connecting = sim.connect();
    await tester.pump(const Duration(seconds: 1));
    await connecting;
    await tester.pump(const Duration(seconds: 3));

    await sim.control('takeoff');
    await tester.pump(const Duration(seconds: 5));
    sim.setSticks(z: 1);
    await tester.pump(const Duration(seconds: 1));
    sim.setSticks(z: 0);
    expect(sim.num('ref')!, greaterThan(0.40));

    await tester.pump(const Duration(seconds: 10)); // past the hop time: still flying
    expect(sim.telemetry['mode'], 'FLY');

    // Full forward toward the wall 1.5 m ahead: it must stop short of it
    sim.setSticks(y: 1);
    await tester.pump(const Duration(seconds: 15));
    expect(sim.num('front')!, greaterThan(200));
    expect(sim.events.any((e) => e.text.startsWith('obstacle ahead')), isTrue);
    sim.setSticks(y: 0);

    await sim.close();
    sim.dispose();
  });
}
