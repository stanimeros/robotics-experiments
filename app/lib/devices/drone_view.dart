// Controller for drones, in landscape: status + numbers across the top; drag pad | hop / land / kill | turn, up/down.
import 'package:flutter/services.dart';
import 'package:material_ui/material_ui.dart';

import '../core/robolink_device.dart';
import '../ui/theme.dart';
import '../ui/widgets.dart';
import 'common.dart';

class DroneView extends StatefulWidget {
  const DroneView({super.key, required this.device});
  final RoboLinkDevice device;

  @override
  State<DroneView> createState() => _DroneViewState();
}

class _DroneViewState extends State<DroneView> {
  // Flying is landscape, like a game controller: drag pad under the left thumb, turn and up/down under the right.
  // The rest of the app stays portrait (main.dart).
  @override
  void initState() {
    super.initState();
    SystemChrome.setPreferredOrientations([DeviceOrientation.landscapeLeft, DeviceOrientation.landscapeRight]);
  }

  @override
  void dispose() {
    SystemChrome.setPreferredOrientations([DeviceOrientation.portraitUp]);
    super.dispose();
  }

  @override
  Widget build(BuildContext context) {
    final d = widget.device;
    final connected = d.state == LinkState.connected && d.live;
    final mode = d.telemetry['mode'] ?? '';
    final killed =
        d.events.firstOrNull?.text.startsWith('KILL') == true &&
        DateTime.now().difference(d.events.first.time) < const Duration(seconds: 3);
    // Hop spins up for about 2.5 s before it leaves the ground
    final takingOff = mode == 'FLY' && (d.num('alt') ?? 0) < 0.1 && (d.num('ft') ?? 0) < 4;
    final (status, color) = takingOff ? ('TAKING OFF', Hud.cyan) : _status(mode, killed, connected);
    final flying = connected && mode == 'FLY';

    // Top bar, full width: back to the device list, status, then the numbers
    final topBar = HudPanel(
      accent: color,
      padding: const EdgeInsets.fromLTRB(4, 6, 18, 6),
      child: Row(
        children: [
          // Back to the device list: a framed HUD button like the others, so it reads as a button
          Padding(
            padding: const EdgeInsets.only(left: 8, right: 12),
            child: Material(
              color: Colors.transparent,
              child: InkWell(
                onTap: () => Navigator.of(context).pop(),
                borderRadius: BorderRadius.circular(10),
                child: Container(
                  width: 44,
                  height: 44,
                  decoration: BoxDecoration(
                    color: Hud.cyan.withValues(alpha: 0.08),
                    borderRadius: BorderRadius.circular(10),
                    border: Border.all(color: Hud.cyan.withValues(alpha: 0.7), width: 1.4),
                  ),
                  child: const Icon(Icons.arrow_back, color: Hud.cyan, size: 22),
                ),
              ),
            ),
          ),
          SizedBox(
            width: 170,
            child: Column(
              crossAxisAlignment: CrossAxisAlignment.start,
              children: [
                Text(status, style: Hud.value(size: 20, color: color).copyWith(letterSpacing: 4)),
                if (mode == 'FLY' || mode == 'LAND')
                  Text('${d.num('ft')?.toStringAsFixed(1) ?? '0.0'} s', style: Hud.value(size: 12, color: Hud.dim)),
              ],
            ),
          ),
          Expanded(
            child: Row(
              mainAxisAlignment: MainAxisAlignment.spaceAround,
              children: [
                Readout(label: 'Altitude', value: d.num('alt')?.toStringAsFixed(2) ?? '—', unit: 'm'),
                Readout(label: 'Target', value: d.num('ref')?.toStringAsFixed(2) ?? '—', unit: 'm'),
                Readout(label: 'Battery', value: d.num('bat')?.toStringAsFixed(2) ?? '—', unit: 'V'),
                _front(d.num('front')),
              ],
            ),
          ),
        ],
      ),
    );
    final buttons = Column(
      children: [
        Row(
          children: [
            Expanded(
              child: GlowButton(
                label: 'Hop',
                icon: Icons.flight_takeoff,
                color: Hud.cyan,
                height: 48,
                onPressed: connected && mode == 'PARK' ? () => d.control('takeoff') : null,
              ),
            ),
            const SizedBox(width: 10),
            Expanded(
              child: GlowButton(
                label: 'Land',
                icon: Icons.flight_land,
                color: Hud.amber,
                height: 48,
                onPressed: flying ? () => d.control('land') : null,
              ),
            ),
          ],
        ),
        const SizedBox(height: 8),
        HoldButton(
          label: 'Kill',
          color: Hud.red,
          height: 48,
          onConfirmed: d.state == LinkState.connected ? () => d.control('kill') : null,
        ),
      ],
    );
    Widget pair(IconData a, IconData b, void Function(double) set) => Column(
      mainAxisAlignment: MainAxisAlignment.center,
      children: [
        PressButton(icon: a, enabled: flying, onChanged: (on) => set(on ? 1 : 0)),
        const SizedBox(height: 12),
        PressButton(icon: b, enabled: flying, onChanged: (on) => set(on ? -1 : 0)),
      ],
    );

    return LayoutBuilder(
      // While the phone is still turning the screen is briefly portrait: draw nothing instead of an overflow
      builder: (context, box) => box.maxWidth < box.maxHeight
          ? const SizedBox.shrink()
          : Column(
              crossAxisAlignment: CrossAxisAlignment.stretch,
              children: [
                topBar,
                const SizedBox(height: 6),
                // Latest message, full width so it is not cut off
                EventTicker(device: d),
                const SizedBox(height: 6),
                Expanded(
                  child: Row(
                    children: [
                      // Left thumb: drag pad
                      Center(
                        child: DragPad(
                          size: 170,
                          enabled: flying,
                          onChanged: (x, y) => d.setSticks(x: x, y: y),
                        ),
                      ),
                      const SizedBox(width: 24),
                      // Middle: hop / land / kill
                      Expanded(
                        child: Column(
                          mainAxisAlignment: MainAxisAlignment.center,
                          children: [buttons],
                        ),
                      ),
                      const SizedBox(width: 24),
                      // Right thumb: turn (top right, bottom left), up/down moves the target height
                      pair(Icons.rotate_right, Icons.rotate_left, (v) => d.setSticks(r: v)),
                      const SizedBox(width: 12),
                      pair(Icons.keyboard_arrow_up, Icons.keyboard_arrow_down, (v) => d.setSticks(z: v)),
                    ],
                  ),
                ),
              ],
            ),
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
      'PREP' => ('PREPARING', Hud.violet), // calibrating on the ground before a hop
      _ => (mode, Hud.text),
    };
  }
}
