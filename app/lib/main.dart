import 'dart:async';

import 'package:flutter/foundation.dart';
import 'package:flutter/services.dart';
import 'package:material_ui/material_ui.dart';
import 'package:universal_ble/universal_ble.dart';

import 'core/protocol.dart';
import 'core/robolink_device.dart';
import 'core/sim_drone.dart';
import 'devices/registry.dart';
import 'ui/theme.dart';
import 'ui/widgets.dart';

void main() {
  WidgetsFlutterBinding.ensureInitialized();
  SystemChrome.setPreferredOrientations([DeviceOrientation.portraitUp]);
  runApp(const MissionControlApp());
}

class MissionControlApp extends StatelessWidget {
  const MissionControlApp({super.key});

  @override
  Widget build(BuildContext context) => MaterialApp(
        title: 'Mission Control',
        debugShowCheckedModeBanner: false,
        theme: Hud.theme(),
        home: const ScanScreen(),
      );
}

/// Top bar shared by both screens: back button and title.
class _TopBar extends StatelessWidget {
  const _TopBar({required this.title, this.onBack});
  final String title;
  final VoidCallback? onBack;

  @override
  Widget build(BuildContext context) {
    return Row(
      children: [
        if (onBack != null)
          IconButton(onPressed: onBack, icon: const Icon(Icons.arrow_back, color: Hud.text)),
        Expanded(child: Text(title, style: Hud.value(size: 22))),
      ],
    );
  }
}

// ---------------------------------------------------------------------------
// Scan

class ScanScreen extends StatefulWidget {
  const ScanScreen({super.key});

  @override
  State<ScanScreen> createState() => _ScanScreenState();
}

class _ScanScreenState extends State<ScanScreen> {
  final Map<String, BleDevice> _found = {};
  StreamSubscription<BleDevice>? _scanSub;
  AvailabilityState _ble = AvailabilityState.unknown;
  StreamSubscription<AvailabilityState>? _bleSub;

  @override
  void initState() {
    super.initState();
    _bleSub = UniversalBle.availabilityStream.listen((s) {
      setState(() => _ble = s);
      if (s == AvailabilityState.poweredOn) _startScan();
    });
    UniversalBle.getBluetoothAvailabilityState().then((s) {
      if (!mounted) return;
      setState(() => _ble = s);
      if (s == AvailabilityState.poweredOn) _startScan();
    });
  }

  Future<void> _startScan() async {
    _scanSub ??= UniversalBle.scanStream.listen((d) {
      if (mounted) setState(() => _found[d.deviceId] = d);
    });
    try {
      await UniversalBle.requestPermissions(); // Android asks for Bluetooth here; iOS already asked
      await UniversalBle.startScan(
        scanFilter: ScanFilter(withServices: [RoboLinkUuids.service]),
        // The ESP32 boards advertise legacy BLE 4; Android scans BLE 5 extended by default
        platformConfig: PlatformConfig(android: AndroidOptions(legacy: true, scanMode: AndroidScanMode.lowLatency)),
      );
    } catch (e) {
      debugPrint('scan failed: $e');
    }
  }

  Future<void> _open(RoboLinkDevice Function() create) async {
    await UniversalBle.stopScan();
    if (!mounted) return;
    await Navigator.of(context).push(HudRoute<void>(builder: (_) => DeviceScreen(create: create)));
    _found.clear();
    _startScan();
  }

  @override
  void dispose() {
    _scanSub?.cancel();
    _bleSub?.cancel();
    UniversalBle.stopScan();
    super.dispose();
  }

  @override
  Widget build(BuildContext context) {
    final devices = _found.values.toList()..sort((a, b) => (b.rssi ?? -999).compareTo(a.rssi ?? -999));
    return Scaffold(
      body: HudBackground(
        child: SafeArea(
          child: Padding(
            padding: const EdgeInsets.all(16),
            child: Column(
              crossAxisAlignment: CrossAxisAlignment.stretch,
              children: [
                const _TopBar(title: 'Mission Control'),
                const SizedBox(height: 20),
                Text('Nearby devices', style: Hud.label()),
                const SizedBox(height: 12),
                Expanded(
                  child: devices.isEmpty
                      ? Center(child: _emptyState())
                      : ListView.separated(
                          itemCount: devices.length,
                          separatorBuilder: (_, _) => const SizedBox(height: 10),
                          itemBuilder: (_, i) {
                            final d = devices[i];
                            return _DeviceCard(
                              name: d.name ?? 'Unknown',
                              detail: '${d.rssi ?? '—'} dBm',
                              onTap: () => _open(() => BleRoboLinkDevice(id: d.deviceId, name: d.name ?? 'Device')),
                            );
                          },
                        ),
                ),
                _DeviceCard(name: 'Simulated Drone', detail: 'Sim', color: Hud.violet, onTap: () => _open(SimulatedDrone.new)),
              ],
            ),
          ),
        ),
      ),
    );
  }
}

/// Shown when the list is empty: a spinner only while there is really something to wait for,
/// otherwise say what is wrong and offer the fix.
extension on _ScanScreenState {
  Widget _emptyState() {
    final android = defaultTargetPlatform == TargetPlatform.android;
    return switch (_ble) {
      AvailabilityState.poweredOn => const RadarLoader(label: 'Looking for devices…'),
      AvailabilityState.unknown || AvailabilityState.resetting => const RadarLoader(label: 'Checking Bluetooth…'),
      AvailabilityState.poweredOff => _BluetoothNotice(
          icon: Icons.bluetooth_disabled,
          title: 'Bluetooth is off',
          // iOS does not let apps switch Bluetooth on
          detail: android ? 'Turn it on to find your devices.' : 'Turn it on in Control Center or Settings.',
          action: android ? 'Turn on' : null,
          onAction: () => UniversalBle.enableBluetooth().catchError((_) => false),
        ),
      AvailabilityState.unauthorized => _BluetoothNotice(
          icon: Icons.bluetooth_disabled,
          title: 'Bluetooth permission needed',
          detail: android ? 'Allow it to find your devices.' : 'Allow it in Settings > Mission Control.',
          action: android ? 'Allow' : null,
          onAction: () => _startScan(),
        ),
      AvailabilityState.unsupported => const _BluetoothNotice(
          icon: Icons.bluetooth_disabled,
          title: 'No Bluetooth on this device',
          detail: 'You can still try the simulated drone below.',
        ),
    };
  }
}

class _BluetoothNotice extends StatelessWidget {
  const _BluetoothNotice({required this.icon, required this.title, required this.detail, this.action, this.onAction});
  final IconData icon;
  final String title;
  final String detail;
  final String? action;
  final VoidCallback? onAction;

  @override
  Widget build(BuildContext context) {
    return Column(
      mainAxisSize: MainAxisSize.min,
      children: [
        Icon(icon, color: Hud.amber, size: 40),
        const SizedBox(height: 16),
        Text(title.toUpperCase(), style: Hud.value(size: 18).copyWith(letterSpacing: 1.5)),
        const SizedBox(height: 6),
        Text(detail.toUpperCase(), textAlign: TextAlign.center, style: Hud.label().copyWith(letterSpacing: 1)),
        if (action != null) ...[
          const SizedBox(height: 20),
          SizedBox(width: 180, child: GlowButton(label: action!, color: Hud.cyan, height: 48, onPressed: onAction)),
        ],
      ],
    );
  }
}

class _DeviceCard extends StatelessWidget {
  const _DeviceCard({required this.name, required this.detail, required this.onTap, this.color = Hud.cyan});
  final String name;
  final String detail;
  final VoidCallback onTap;
  final Color color;

  @override
  Widget build(BuildContext context) {
    return GestureDetector(
      onTap: onTap,
      child: HudPanel(
        accent: color,
        child: Row(
          children: [
            Expanded(child: Text(name, style: Hud.value(size: 17))),
            Text(detail, style: Hud.label()),
            const SizedBox(width: 8),
            Icon(Icons.chevron_right, color: Hud.dim),
          ],
        ),
      ),
    );
  }
}

// ---------------------------------------------------------------------------
// Device

class DeviceScreen extends StatefulWidget {
  const DeviceScreen({super.key, required this.create});
  final RoboLinkDevice Function() create;

  @override
  State<DeviceScreen> createState() => _DeviceScreenState();
}

class _DeviceScreenState extends State<DeviceScreen> {
  late final RoboLinkDevice _device = widget.create();
  late final Timer _tick;

  @override
  void initState() {
    super.initState();
    _device.connect();
    // Repaint once a second so "live" and the event ticker age out even without new data
    _tick = Timer.periodic(const Duration(seconds: 1), (_) => setState(() {}));
  }

  @override
  void dispose() {
    _tick.cancel();
    _device.close().whenComplete(_device.dispose);
    super.dispose();
  }

  @override
  Widget build(BuildContext context) {
    return Scaffold(
      body: HudBackground(
        child: SafeArea(
          child: Padding(
            padding: const EdgeInsets.fromLTRB(16, 8, 16, 16),
            child: ListenableBuilder(
              listenable: _device,
              builder: (context, _) => Column(
                crossAxisAlignment: CrossAxisAlignment.stretch,
                children: [
                  // Landscape (the drone screen) has its own back button in its status bar: no room for this one
                  if (MediaQuery.sizeOf(context).width < MediaQuery.sizeOf(context).height) ...[
                    _TopBar(title: _device.name, onBack: () => Navigator.of(context).pop()),
                    const SizedBox(height: 16),
                  ],
                  Expanded(
                    child: AnimatedSwitcher(
                      duration: const Duration(milliseconds: 400),
                      switchInCurve: Curves.easeOutCubic,
                      switchOutCurve: Curves.easeInCubic,
                      transitionBuilder: (child, anim) => FadeTransition(
                        opacity: anim,
                        child: SlideTransition(
                          position: Tween(begin: const Offset(0, 0.03), end: Offset.zero).animate(anim),
                          child: child,
                        ),
                      ),
                      child: _device.manifest == null
                          ? Center(
                              key: const ValueKey('loading'),
                              child: RadarLoader(
                                label: _device.state == LinkState.reconnecting ? 'Retrying…' : 'Connecting…',
                                color: _device.state == LinkState.reconnecting ? Hud.amber : Hud.cyan,
                              ),
                            )
                          : KeyedSubtree(key: const ValueKey('device'), child: buildDeviceView(_device)),
                    ),
                  ),
                ],
              ),
            ),
          ),
        ),
      ),
    );
  }
}
