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
    final e = device.events.firstOrNull;
    final fresh = e != null && DateTime.now().difference(e.time) < const Duration(seconds: 6);
    final color = switch (e?.level) {
      LogLevel.error => Hud.red,
      LogLevel.warning => Hud.amber,
      _ => Hud.cyan,
    };
    return AnimatedOpacity(
      opacity: fresh ? 1 : 0,
      duration: const Duration(milliseconds: 400),
      child: SizedBox(
        height: 22,
        child: Text(
          (e?.text ?? '').toUpperCase(),
          textAlign: TextAlign.center,
          overflow: TextOverflow.ellipsis,
          style: Hud.label(color).copyWith(fontSize: 11),
        ),
      ),
    );
  }
}
