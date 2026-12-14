import 'package:flutter_test/flutter_test.dart';
import 'package:mission_control/core/protocol.dart';
import 'package:mission_control/core/sim_stampfly.dart';

void main() {
  test('parses telemetry and events', () {
    expect(parseTelemetry('mode=FLY;alt=0.312'.codeUnits), {'mode': 'FLY', 'alt': '0.312'});
    final e = DeviceEvent.parse('W|auto land: link lost'.codeUnits);
    expect(e.level, LogLevel.warning);
    expect(e.text, 'auto land: link lost');
  });

  testWidgets('simulated drone runs a full hop and obeys kill', (tester) async {
    final sim = SimulatedStampFly();
    final connecting = sim.connect();
    await tester.pump(const Duration(seconds: 1));
    await connecting;
    await tester.pump(const Duration(seconds: 3));
    expect(sim.telemetry['mode'], 'PARK');

    await sim.control('takeoff');
    await tester.pump(const Duration(seconds: 2));
    expect(sim.telemetry['mode'], 'FLY');
    expect(sim.num('alt')!, greaterThan(0.2));

    await tester.pump(const Duration(seconds: 10)); // hover ends, lands by itself
    expect(sim.telemetry['mode'], 'PARK');

    await sim.control('takeoff');
    await tester.pump(const Duration(seconds: 1));
    await sim.control('kill');
    await tester.pump(const Duration(milliseconds: 200));
    expect(sim.telemetry['mode'], 'PARK');
    expect(sim.events.where((e) => e.text.startsWith('KILL')).length, 1);

    await sim.close();
    sim.dispose();
  });
}
