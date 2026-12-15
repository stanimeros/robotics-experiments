# Mission Control (Flutter app)

Finds RoboLink devices over BLE ([protocol](../docs/robolink-protocol.md)), reads what they can do, and draws their
controls. For the StampFly: drag pad (tilt), turn and up/down buttons, Hop / Land / Kill, live telemetry and the
drone's messages, in landscape. The scan list also has a **Simulated StampFly** for testing the UI without hardware.

Run: `flutter run` on an iPhone or Android phone (iOS signing team in a gitignored `ios/Flutter/Team.xcconfig`).
