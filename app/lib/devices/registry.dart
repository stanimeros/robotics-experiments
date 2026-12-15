// Picks the controller screen for a device from its manifest `type`.
// A new device = one view file + one line here.
import 'package:material_ui/material_ui.dart';

import '../core/robolink_device.dart';
import '../ui/theme.dart';
import 'drone_view.dart';

final Map<String, Widget Function(RoboLinkDevice)> deviceViews = {
  'stampfly': (d) => DroneView(device: d), // another drone with the same telemetry = another line here
};

Widget buildDeviceView(RoboLinkDevice device) {
  final builder = deviceViews[device.manifest?.type];
  if (builder != null) return builder(device);
  return Center(child: Text('No controller for "${device.manifest?.type}"', style: Hud.label()));
}
