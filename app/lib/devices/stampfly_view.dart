// Controller for the M5Stamp Fly: status, altitude, battery, drag pad + up/down, hop / land / kill.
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
    // Hop spins up for about 2.5 s before it leaves the ground
    final takingOff = mode == 'FLY' && (d.num('alt') ?? 0) < 0.1 && (d.num('ft') ?? 0) < 4;
    final (status, color) = takingOff ? ('TAKING OFF', Hud.cyan) : _status(mode, killed, connected);
    final flying = connected && mode == 'FLY';

    return Column(
      crossAxisAlignment: CrossAxisAlignment.stretch,
      children: [
        HudPanel(
          accent: color,
          padding: const EdgeInsets.symmetric(vertical: 14, horizontal: 18),
          child: Column(
            children: [
              Text('STATUS', style: Hud.label()),
              const SizedBox(height: 6),
              Text(status, style: Hud.value(size: 28, color: color).copyWith(letterSpacing: 6)),
              if (mode == 'FLY' || mode == 'LAND')
                Text('${d.num('ft')?.toStringAsFixed(1) ?? '0.0'} s', style: Hud.value(size: 13, color: Hud.dim)),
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
              _front(d.num('front')),
            ],
          ),
        ),
        const SizedBox(height: 12),
        // Re-runs the gyro calibration and measures the level trim (parked, on a flat surface)
        GlowButton(
          label: mode == 'CAL' ? 'Calibrating…' : 'Calibrate level',
          icon: Icons.straighten,
          color: Hud.violet,
          height: 44,
          onPressed: connected && mode == 'PARK' ? () => d.control('calibrate') : null,
        ),
        const Spacer(),
        EventTicker(device: d),
        const SizedBox(height: 8),

        // Manual control: drag pad steers, up/down moves the target height
        Row(
          children: [
            DragPad(enabled: flying, onChanged: (x, y) => d.setSticks(x: x, y: y)),
            const Spacer(),
            Column(
              children: [
                PressButton(
                  icon: Icons.keyboard_arrow_up,
                  enabled: flying,
                  onChanged: (on) => d.setSticks(z: on ? 1 : 0),
                ),
                const SizedBox(height: 12),
                PressButton(
                  icon: Icons.keyboard_arrow_down,
                  enabled: flying,
                  onChanged: (on) => d.setSticks(z: on ? -1 : 0),
                ),
              ],
            ),
          ],
        ),
        const SizedBox(height: 16),

        Row(
          children: [
            Expanded(
              child: GlowButton(
                label: 'Hop',
                icon: Icons.flight_takeoff,
                color: Hud.cyan,
                onPressed: connected && mode == 'PARK' ? () => d.control('takeoff') : null,
              ),
            ),
            const SizedBox(width: 12),
            Expanded(
              child: GlowButton(
                label: 'Land',
                icon: Icons.flight_land,
                color: Hud.amber,
                onPressed: flying ? () => d.control('land') : null,
              ),
            ),
            const SizedBox(width: 12),
            HoldButton(
              label: 'Kill',
              color: Hud.red,
              size: 100,
              onConfirmed: d.state == LinkState.connected ? () => d.control('kill') : null,
            ),
          ],
        ),
      ],
    );
  }

  /// Front distance; 9999 or anything past 2 m means nothing in range.
  Widget _front(double? mm) {
    if (mm == null || mm <= 0 || mm >= 2000) return const Readout(label: 'Front', value: 'clear');
    final color = mm < 400 ? Hud.red : (mm < 800 ? Hud.amber : Hud.text);
    return Readout(label: 'Front', value: (mm / 1000).toStringAsFixed(2), unit: 'm', color: color);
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
