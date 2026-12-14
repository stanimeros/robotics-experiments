// Controller for the M5Stamp Fly: status, altitude, battery, hop / land / kill.
import 'package:material_ui/material_ui.dart';

import '../core/robolink_device.dart';
import '../ui/theme.dart';
import '../ui/widgets.dart';
import 'common.dart';

class StampFlyView extends StatelessWidget {
  const StampFlyView({super.key, required this.device});
  final RoboLinkDevice device;

  @override
  Widget build(BuildContext context) {
    final d = device;
    final connected = d.state == LinkState.connected && d.live;
    final mode = d.telemetry['mode'] ?? '';
    final killed = d.events.firstOrNull?.text.startsWith('KILL') == true &&
        DateTime.now().difference(d.events.first.time) < const Duration(seconds: 3);
    final (status, color) = _status(mode, killed, connected);

    return Column(
      crossAxisAlignment: CrossAxisAlignment.stretch,
      children: [
        HudPanel(
          accent: color,
          padding: const EdgeInsets.symmetric(vertical: 22, horizontal: 18),
          child: Column(
            children: [
              Text('STATUS', style: Hud.label()),
              const SizedBox(height: 6),
              Text(status, style: Hud.value(size: 34, color: color).copyWith(letterSpacing: 6)),
            ],
          ),
        ),
        const SizedBox(height: 12),
        HudPanel(
          child: Row(
            mainAxisAlignment: MainAxisAlignment.spaceBetween,
            children: [
              Readout(label: 'Altitude', value: d.num('alt')?.toStringAsFixed(2) ?? '—', unit: 'm'),
              Readout(label: 'Target', value: d.num('ref')?.toStringAsFixed(2) ?? '—', unit: 'm'),
              Readout(label: 'Battery', value: d.num('bat')?.toStringAsFixed(2) ?? '—', unit: 'V'),
              Readout(label: 'Time', value: d.num('ft')?.toStringAsFixed(1) ?? '—', unit: 's'),
            ],
          ),
        ),
        const Spacer(),
        EventTicker(device: d),
        const SizedBox(height: 12),
        Row(
          children: [
            Expanded(
              child: Column(
                children: [
                  GlowButton(
                    label: 'Hop',
                    icon: Icons.flight_takeoff,
                    color: Hud.cyan,
                    onPressed: connected && mode == 'PARK' ? () => d.control('takeoff') : null,
                  ),
                  const SizedBox(height: 12),
                  GlowButton(
                    label: 'Land',
                    icon: Icons.flight_land,
                    color: Hud.amber,
                    onPressed: connected && mode == 'FLY' ? () => d.control('land') : null,
                  ),
                ],
              ),
            ),
            const SizedBox(width: 16),
            HoldButton(
              label: 'Kill',
              color: Hud.red,
              size: 140,
              onConfirmed: d.state == LinkState.connected ? () => d.control('kill') : null,
            ),
          ],
        ),
      ],
    );
  }

  (String, Color) _status(String mode, bool killed, bool connected) {
    if (!connected) return ('NO LINK', Hud.dim);
    if (killed) return ('KILLED', Hud.red);
    return switch (mode) {
      'PARK' => ('READY', Hud.green),
      'FLY' => ('FLYING', Hud.cyan),
      'LAND' => ('LANDING', Hud.amber),
      'CAL' || 'INIT' => ('CALIBRATING', Hud.violet),
      _ => (mode, Hud.text),
    };
  }
}
