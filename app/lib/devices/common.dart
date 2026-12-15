// Pieces shared by device screens.
import 'package:material_ui/material_ui.dart';

import '../core/protocol.dart';
import '../core/robolink_device.dart';
import '../ui/theme.dart';

/// The most recent device event, fading out after a few seconds.
class EventTicker extends StatelessWidget {
  const EventTicker({super.key, required this.device});
  final RoboLinkDevice device;

  @override
  Widget build(BuildContext context) {
    // "mode PARK -> FLY (alt .., bat ..)" lines are for the black box; the status bar already shows the mode
    final e = device.events.where((e) => !e.text.startsWith('mode ')).firstOrNull;
    final fresh = e != null && DateTime.now().difference(e.time) < const Duration(seconds: 6);
    final color = switch (e?.level) {
      LogLevel.error => Hud.red,
      LogLevel.warning => Hud.amber,
      _ => Hud.cyan,
    };
    return AnimatedOpacity(
      opacity: fresh ? 1 : 0,
      duration: const Duration(milliseconds: 400),
      // Two lines, tighter spacing: long messages ("takeoff refused: ...") were cut off with "..."
      child: SizedBox(
        height: 30,
        child: Center(
          child: Text(
            (e?.text ?? '').toUpperCase(),
            textAlign: TextAlign.center,
            maxLines: 2,
            overflow: TextOverflow.ellipsis,
            style: Hud.label(color).copyWith(fontSize: 11, letterSpacing: 1, height: 1.25),
          ),
        ),
      ),
    );
  }
}
