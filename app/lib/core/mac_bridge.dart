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

  /// Name of the Mac bridge when one is found, else null.
  final ValueNotifier<String?> connectedTo = ValueNotifier(null);

  nsd.Discovery? _discovery;
  RawDatagramSocket? _socket;
  InternetAddress? _address;
  int? _port;

  Future<void> start() async {
    if (_discovery != null) return;
    try {
      _socket = await RawDatagramSocket.bind(InternetAddress.anyIPv4, 0);
      _discovery = await nsd.startDiscovery(serviceType, ipLookupType: nsd.IpLookupType.v4);
      _discovery!.addServiceListener((service, status) {
        if (status == nsd.ServiceStatus.found) {
          final addr = service.addresses?.firstOrNull;
          if (addr == null || service.port == null) return;
          _address = addr;
          _port = service.port;
          connectedTo.value = service.host ?? addr.address;
        } else if (status == nsd.ServiceStatus.lost && service.port == _port) {
          _address = null;
          connectedTo.value = null;
        }
      });
    } catch (e) {
      debugPrint('MacBridge: discovery failed: $e');
    }
  }

  void send(String device, String type, Map<String, Object?> body) {
    final addr = _address, port = _port, socket = _socket;
    if (addr == null || port == null || socket == null) return;
    final msg = {'ts': DateTime.now().millisecondsSinceEpoch, 'dev': device, 'type': type, ...body};
    socket.send(utf8.encode(jsonEncode(msg)), addr, port);
  }
}
