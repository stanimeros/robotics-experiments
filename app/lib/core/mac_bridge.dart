// Forwards everything the app sees to the Mac bridge (tools/robolink_bridge.py) over UDP.
// The bridge is found over Bonjour; if there is none, messages are dropped silently.
import 'dart:convert';
import 'dart:io';

import 'package:flutter/foundation.dart';
import 'package:nsd/nsd.dart' as nsd;

class MacBridge {
  MacBridge._();
  static final MacBridge instance = MacBridge._();

  static const serviceType = '_robolink._udp';

  /// Address of the Mac bridge when one is found, else null.
  final ValueNotifier<String?> connectedTo = ValueNotifier(null);

  nsd.Discovery? _discovery;
  RawDatagramSocket? _socket;
  InternetAddress? _address;
  int? _port;

  Future<void> start() async {
    if (_discovery != null) return;
    await _bind();
    try {
      _discovery = await nsd.startDiscovery(serviceType, ipLookupType: nsd.IpLookupType.v4);
      _discovery!.addServiceListener((service, status) {
        if (status == nsd.ServiceStatus.found) {
          // macOS also advertises on peer-to-peer WiFi (AWDL) and loopback; those addresses
          // are unreachable over normal WiFi, so only accept a regular LAN address.
          final addr = _lanAddress(service.addresses);
          if (addr == null || service.port == null) return;
          _address = addr;
          _port = service.port;
          connectedTo.value = addr.address;
          send('app', 'event', {'text': 'bridge found at ${addr.address}:${service.port}'});
        } else if (status == nsd.ServiceStatus.lost && _discovery!.services.isEmpty) {
          _address = null;
          connectedTo.value = null;
        }
      });
    } catch (e) {
      debugPrint('MacBridge: discovery failed: $e');
    }
  }

  /// iOS closes sockets of suspended apps; call when the app comes back to the foreground.
  Future<void> resume() => _bind();

  Future<void> _bind() async {
    _socket?.close();
    try {
      _socket = await RawDatagramSocket.bind(InternetAddress.anyIPv4, 0);
    } catch (e) {
      _socket = null;
      debugPrint('MacBridge: bind failed: $e');
    }
  }

  static InternetAddress? _lanAddress(List<InternetAddress>? addrs) {
    for (final a in addrs ?? const <InternetAddress>[]) {
      if (a.type == InternetAddressType.IPv4 && !a.isLoopback && !a.isLinkLocal) return a;
    }
    return null;
  }

  void send(String device, String type, Map<String, Object?> body) {
    final addr = _address, port = _port, socket = _socket;
    if (addr == null || port == null || socket == null) return;
    final msg = {'ts': DateTime.now().millisecondsSinceEpoch, 'dev': device, 'type': type, ...body};
    try {
      socket.send(utf8.encode(jsonEncode(msg)), addr, port);
    } catch (e) {
      debugPrint('MacBridge: send failed, rebinding: $e');
      _bind();
    }
  }
}
