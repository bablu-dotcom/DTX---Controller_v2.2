import 'dart:async';
import 'dart:collection';
import 'dart:convert';
import 'dart:math' as math;
import 'dart:typed_data';

import 'package:flutter/foundation.dart' show kIsWeb;
import 'package:flutter/services.dart';
import 'package:material_ui/material_ui.dart';
import 'package:shared_preferences/shared_preferences.dart';
import 'package:web_socket_channel/web_socket_channel.dart';

void main() async {
  WidgetsFlutterBinding.ensureInitialized();
  await SystemChrome.setPreferredOrientations([
    DeviceOrientation.landscapeLeft,
    DeviceOrientation.landscapeRight,
  ]);
  await SystemChrome.setEnabledSystemUIMode(SystemUiMode.immersiveSticky);
  runApp(const DtxControllerApp());
}

class DtxControllerApp extends StatelessWidget {
  const DtxControllerApp({super.key});

  @override
  Widget build(BuildContext context) {
    return MaterialApp(
      title: 'DTX Controller — Dronacharya',
      debugShowCheckedModeBanner: false,
      theme: ThemeData(
        useMaterial3: true,
        scaffoldBackgroundColor: const Color(0xFFFFFFFF),
        colorScheme: ColorScheme.fromSeed(
          seedColor: const Color(0xFFF97316),
          surface: const Color(0xFFFFFFFF),
        ),
      ),
      home: const FlightDeckPage(),
    );
  }
}

// ============================================================================
// MODELS & CONSTANTS
// ============================================================================

class HudItemConfig {
  double x;
  double y;
  double scale;
  double opacity;

  HudItemConfig({
    required this.x,
    required this.y,
    this.scale = 1.0,
    this.opacity = 1.0,
  });

  Map<String, dynamic> toJson() => {
        'x': x,
        'y': y,
        'scale': scale,
        'opacity': opacity,
      };

  factory HudItemConfig.fromJson(Map<String, dynamic> m, HudItemConfig d) {
    return HudItemConfig(
      x: ((m['x'] as num?)?.toDouble() ?? d.x).clamp(4.0, 96.0),
      y: ((m['y'] as num?)?.toDouble() ?? d.y).clamp(5.0, 95.0),
      scale: ((m['scale'] as num?)?.toDouble() ?? d.scale).clamp(0.75, 1.40),
      opacity:
          ((m['opacity'] as num?)?.toDouble() ?? d.opacity).clamp(0.40, 1.00),
    );
  }
}

class FcLogEntry {
  final String time;
  final int severity;
  final String text;

  const FcLogEntry({
    required this.time,
    required this.severity,
    required this.text,
  });

  bool get isError => severity <= 3;
  bool get isWarn => severity == 4;
  String get tag => severity <= 2
      ? 'CRIT'
      : severity == 3
          ? 'ERR'
          : severity == 4
              ? 'WARN'
              : 'INFO';
}

enum LinkStatus { disconnected, connecting, connected }

enum SpeedMode {
  slow('SLOW', '2.0 m/s', 0.40, Color(0xFF0EA5E9)),
  normal('NORMAL', '3.5 m/s', 0.70, Color(0xFF0F172A)),
  sport('SPORT', '5.0 m/s', 1.00, Color(0xFFF97316));

  final String label;
  final String speedLabel;
  final double scale;
  final Color color;
  const SpeedMode(this.label, this.speedLabel, this.scale, this.color);
}

const Map<int, String> kArduCopterModes = {
  0: 'STAB',
  1: 'ACRO',
  2: 'ALT HOLD',
  3: 'AUTO',
  4: 'GUIDED',
  5: 'LOITER',
  6: 'RTL',
  7: 'CIRCLE',
  9: 'LAND',
  11: 'DRIFT',
  16: 'POS HOLD',
};

const List<String> kGpsFixLabels = [
  'NO GPS',
  'NO FIX',
  '2D FIX',
  '3D FIX',
  'DGPS',
  'RTK FLT',
  'RTK FIX',
];

Map<String, HudItemConfig> buildDefaultLayout() => {
      'btn-arm': HudItemConfig(x: 15, y: 12),
      'btn-disarm': HudItemConfig(x: 29, y: 12),
      'btn-takeoff': HudItemConfig(x: 43, y: 12),
      'btn-land': HudItemConfig(x: 57, y: 12),
      'btn-loiter': HudItemConfig(x: 71, y: 12),
      'btn-rtl': HudItemConfig(x: 85, y: 12),
      'stick-left': HudItemConfig(x: 17, y: 58),
      'center-logo': HudItemConfig(x: 50, y: 44),
      'speed-control': HudItemConfig(x: 50, y: 70),
      'stick-right': HudItemConfig(x: 83, y: 58),
      'btn-servo-open': HudItemConfig(x: 41, y: 87),
      'btn-servo-close': HudItemConfig(x: 59, y: 87),
    };

// ============================================================================
// MAIN FLIGHT DECK PAGE
// ============================================================================

class FlightDeckPage extends StatefulWidget {
  const FlightDeckPage({super.key});

  @override
  State<FlightDeckPage> createState() => _FlightDeckPageState();
}

class _FlightDeckPageState extends State<FlightDeckPage> {
  static const String _layoutKey = 'dtx_hud_layout_v4';
  static const String _txConfigKey = 'dtx_tx_cfg_v1';
  static const String _defaultWsUrl = 'ws://192.168.4.1/ws';
  static const MethodChannel _netChannel = MethodChannel('dtx/network');

  // WebSocket & Timing
  WebSocketChannel? _channel;
  StreamSubscription? _wsSub;
  LinkStatus _linkStatus = LinkStatus.disconnected;
  bool _userDisconnected = false;
  Timer? _txTimer;
  Timer? _pingTimer;
  Timer? _reconnectTimer;
  DateTime? _lastWsRxAt;
  DateTime? _lastDisarmTapAt;
  int? _pingMs;
  int _pingSeq = 1;
  final Stopwatch _pingWatch = Stopwatch();

  final ByteData _rcBytes = ByteData(11);
  final ByteData _pingBytes = ByteData(5);

  // Raw Normalized Stick Positions (-1.0 .. +1.0)
  double _rawRoll = 0.0;
  double _rawPitch = 0.0;
  double _rawThrottle = -1.0;
  double _rawYaw = 0.0;

  // Effective PWM Channels (1000..2000)
  int _roll = 1500;
  int _pitch = 1500;
  int _throttle = 1000;
  int _yaw = 1500;
  int _auxPwm = 1000;
  bool _servoOpen = false;
  final Queue<int> _cmdQueue = Queue<int>();

  // Speed Mode, Control Trims (-100..+100 us), and QGC/MP Calibration Mode
  SpeedMode _speedMode = SpeedMode.normal;
  bool _calibrationMode = false;
  int _trimRoll = 0;
  int _trimPitch = 0;
  int _trimThrottle = 0;
  int _trimYaw = 0;
  bool _settingsOpen = false;

  // Flight Mode & Active Tap States: GUIDED (4) default unless LOITER (5) toggled on
  bool _loiterEnabled = false;
  bool _takeoffActive = false;
  bool _landActive = false;
  bool _rtlActive = false;
  DateTime? _modeTapHoldUntil;

  // Downlink Telemetry
  int _voltageMv = 0;
  int _sats = 0;
  int _fixType = 0;
  bool _armed = false;
  bool _fcAlive = false;
  bool _failsafe = false;
  int _customMode = 4;

  // FC Messages & Error Log
  final List<FcLogEntry> _messages = [];
  int _unreadCount = 0;
  bool _unreadHasError = false;
  bool _unreadHasWarn = false;
  bool _msgFilterErrorsOnly = false;
  bool _msgDrawerOpen = false;

  // HUD Customizer
  late Map<String, HudItemConfig> _layout;
  bool _editMode = false;
  String? _selectedHudId;

  @override
  void initState() {
    super.initState();
    _layout = buildDefaultLayout();
    _recomputeEffectivePwm();
    _loadSavedState();

    _txTimer = Timer.periodic(const Duration(milliseconds: 20), (_) {
      _sendRcPacket();
    });
    _pingTimer = Timer.periodic(const Duration(seconds: 1), (_) {
      _sendPingPacket();
    });
    _connect();
  }

  @override
  void dispose() {
    _txTimer?.cancel();
    _pingTimer?.cancel();
    _reconnectTimer?.cancel();
    _wsSub?.cancel();
    _channel?.sink.close();
    super.dispose();
  }

  // --------------------------------------------------------------------------
  // PERSISTENCE & PWM / TRIM / SPEED COMPUTATION
  // --------------------------------------------------------------------------
  Future<void> _loadSavedState() async {
    final prefs = await SharedPreferences.getInstance();

    final rawLayout = prefs.getString(_layoutKey);
    if (rawLayout != null) {
      try {
        final decoded = jsonDecode(rawLayout) as Map<String, dynamic>;
        final next = buildDefaultLayout();
        for (final entry in next.entries) {
          final itemJson = decoded[entry.key];
          if (itemJson is Map<String, dynamic>) {
            next[entry.key] = HudItemConfig.fromJson(itemJson, entry.value);
          }
        }
        if (mounted) setState(() => _layout = next);
      } catch (_) {}
    }

    final rawCfg = prefs.getString(_txConfigKey);
    if (rawCfg != null) {
      try {
        final cfg = jsonDecode(rawCfg) as Map<String, dynamic>;
        final modeStr = cfg['speedMode'] as String?;
        final speed = SpeedMode.values.firstWhere(
          (e) => e.name == modeStr,
          orElse: () => SpeedMode.normal,
        );
        if (mounted) {
          setState(() {
            _speedMode = speed;
            _trimRoll = ((cfg['trimRoll'] as num?)?.toInt() ?? 0).clamp(-100, 100);
            _trimPitch = ((cfg['trimPitch'] as num?)?.toInt() ?? 0).clamp(-100, 100);
            _trimThrottle =
                ((cfg['trimThrottle'] as num?)?.toInt() ?? 0).clamp(-100, 100);
            _trimYaw = ((cfg['trimYaw'] as num?)?.toInt() ?? 0).clamp(-100, 100);
            _recomputeEffectivePwm();
          });
        }
      } catch (_) {}
    }
  }

  Future<void> _saveLayout() async {
    final prefs = await SharedPreferences.getInstance();
    await prefs.setString(
      _layoutKey,
      jsonEncode(_layout.map((k, v) => MapEntry(k, v.toJson()))),
    );
  }

  Future<void> _saveTxConfig() async {
    final prefs = await SharedPreferences.getInstance();
    await prefs.setString(
      _txConfigKey,
      jsonEncode({
        'speedMode': _speedMode.name,
        'trimRoll': _trimRoll,
        'trimPitch': _trimPitch,
        'trimThrottle': _trimThrottle,
        'trimYaw': _trimYaw,
      }),
    );
  }

  void _recomputeEffectivePwm() {
    final scale = _calibrationMode ? 1.0 : _speedMode.scale;
    final tRoll = _calibrationMode ? 0 : _trimRoll;
    final tPitch = _calibrationMode ? 0 : _trimPitch;
    final tThr = _calibrationMode ? 0 : _trimThrottle;
    final tYaw = _calibrationMode ? 0 : _trimYaw;

    _roll = (1500 + _rawRoll * 500 * scale + tRoll).round().clamp(1000, 2000);
    _pitch =
        (1500 + _rawPitch * 500 * scale + tPitch).round().clamp(1000, 2000);

    // Allow full Yaw 1000/2000 in bottom corner for FS-i6 stick arm/disarm even in Slow/Normal
    final bool inBottomArmZone =
        !_calibrationMode && _rawThrottle <= -0.82 && _rawYaw.abs() >= 0.72;
    final double yawScale = inBottomArmZone ? 1.0 : scale;
    _yaw = (1500 + _rawYaw * 500 * yawScale + tYaw).round().clamp(1000, 2000);

    double thrPwm;
    if (_calibrationMode || scale >= 0.99) {
      thrPwm = 1500 + _rawThrottle * 500;
    } else if (_rawThrottle <= -0.88) {
      final t = (_rawThrottle + 1.0) / 0.12;
      final scaledEdge = 1500 - 500 * scale * 0.88;
      thrPwm = 1000 + t * (scaledEdge - 1000);
    } else {
      thrPwm = 1500 + _rawThrottle * 500 * scale;
    }
    _throttle = (thrPwm + tThr).round().clamp(1000, 2000);
  }

  void _toggleEditMode() {
    final next = !_editMode;
    setState(() {
      _editMode = next;
      if (next) {
        _rawRoll = 0;
        _rawPitch = 0;
        _rawYaw = 0;
        _recomputeEffectivePwm();
        _selectedHudId = 'stick-left';
      } else {
        _selectedHudId = null;
      }
    });
    if (!next) {
      _saveLayout();
      _showSnack('Custom HUD layout saved');
    } else {
      _showSnack('HUD Edit Mode: Drag items & adjust scale/opacity');
    }
  }

  void _resetLayout() {
    setState(() => _layout = buildDefaultLayout());
    _saveLayout();
    _showSnack('Layout reset to default');
  }

  void _showSnack(String msg, {bool isError = false}) {
    if (!mounted) return;
    ScaffoldMessenger.of(context)
      ..hideCurrentSnackBar()
      ..showSnackBar(
        SnackBar(
          content: Text(msg, style: const TextStyle(fontWeight: FontWeight.w600)),
          backgroundColor:
              isError ? const Color(0xFFDC2626) : const Color(0xFF0F172A),
          duration: Duration(milliseconds: isError ? 2600 : 1700),
          behavior: SnackBarBehavior.floating,
        ),
      );
  }

  // --------------------------------------------------------------------------
  // ANDROID WIFI HOTSPOT & WEBSOCKET LINK
  // --------------------------------------------------------------------------
  Future<void> _connectEspWifiHotspot() async {
    if (kIsWeb) return;
    _showSnack('Connecting to DTX_CONTROLLER_LINK...');
    try {
      final res = await _netChannel.invokeMethod<String>('connectEspHotspot');
      if (!mounted) return;
      if (res == 'connected') {
        _showSnack('Wi-Fi bound to DTX_CONTROLLER_LINK');
        _disconnect();
        _connect();
      } else if (res == 'unavailable') {
        _showSnack('DTX_CONTROLLER_LINK not found — check ESP32 power',
            isError: true);
      }
    } catch (_) {
      try {
        await _netChannel.invokeMethod('openWifiSettings');
      } catch (_) {}
    }
  }

  Future<void> _connect() async {
    if (_linkStatus == LinkStatus.connected ||
        _linkStatus == LinkStatus.connecting) {
      return;
    }
    _reconnectTimer?.cancel();
    _cmdQueue.clear();
    _userDisconnected = false;
    setState(() {
      _linkStatus = LinkStatus.connecting;
      _pingMs = null;
    });

    if (!kIsWeb) {
      try {
        await _netChannel.invokeMethod('bindCurrentWifi');
      } catch (_) {}
    }
    if (!mounted || _userDisconnected) return;

    try {
      final channel = WebSocketChannel.connect(Uri.parse(_defaultWsUrl));
      _channel = channel;
      _wsSub = channel.stream.listen(
        (dynamic data) {
          _lastWsRxAt = DateTime.now();
          if (_linkStatus != LinkStatus.connected && mounted) {
            _cmdQueue.clear();
            setState(() => _linkStatus = LinkStatus.connected);
            if (_calibrationMode) {
              _cmdQueue.add(13);
            }
            _sendPingPacket();
          }
          if (data is Uint8List) {
            _handleBinaryFrame(data);
          } else if (data is List<int>) {
            _handleBinaryFrame(Uint8List.fromList(data));
          }
        },
        onError: (_) => _onDisconnected(),
        onDone: _onDisconnected,
        cancelOnError: true,
      );

      channel.ready.then((_) {
        if (!mounted || _channel != channel) return;
        _lastWsRxAt = DateTime.now();
        _cmdQueue.clear();
        setState(() => _linkStatus = LinkStatus.connected);
        if (_calibrationMode) {
          _cmdQueue.add(13);
        }
        _sendPingPacket();
      }).catchError((_) => _onDisconnected());
    } catch (_) {
      _onDisconnected();
    }
  }

  void _disconnect() {
    _userDisconnected = true;
    _reconnectTimer?.cancel();
    _cmdQueue.clear();
    _lastWsRxAt = null;
    _wsSub?.cancel();
    _wsSub = null;
    _channel?.sink.close();
    _channel = null;
    setState(() {
      _linkStatus = LinkStatus.disconnected;
      _pingMs = null;
      _takeoffActive = false;
      _landActive = false;
      _rtlActive = false;
    });
  }

  void _onDisconnected() {
    _cmdQueue.clear();
    _lastWsRxAt = null;
    _wsSub?.cancel();
    _wsSub = null;
    _channel = null;
    if (!mounted) return;
    setState(() {
      _linkStatus = LinkStatus.disconnected;
      _pingMs = null;
      _takeoffActive = false;
      _landActive = false;
      _rtlActive = false;
    });
    if (!_userDisconnected) {
      _reconnectTimer?.cancel();
      _reconnectTimer = Timer(const Duration(milliseconds: 600), _connect);
    }
  }

  void _sendRcPacket() {
    if (_editMode || _linkStatus != LinkStatus.connected || _channel == null) {
      return;
    }
    final cmdId = _cmdQueue.isNotEmpty ? _cmdQueue.removeFirst() : 0;
    _rcBytes.setUint16(0, _roll, Endian.little);
    _rcBytes.setUint16(2, _pitch, Endian.little);
    _rcBytes.setUint16(4, _throttle, Endian.little);
    _rcBytes.setUint16(6, _yaw, Endian.little);
    _rcBytes.setUint16(8, _auxPwm, Endian.little);
    _rcBytes.setUint8(10, cmdId);

    try {
      _channel!.sink.add(_rcBytes.buffer.asUint8List().toList());
    } catch (_) {
      _onDisconnected();
    }
  }

  void _sendPingPacket() {
    if (_linkStatus != LinkStatus.connected || _channel == null) return;
    // Detect silent half-open Wi-Fi drops within ~1.5 s instead of stalling for 10+ s
    if (_lastWsRxAt != null &&
        DateTime.now().difference(_lastWsRxAt!).inMilliseconds > 1500) {
      try {
        _channel?.sink.close();
      } catch (_) {}
      _onDisconnected();
      return;
    }
    _pingBytes.setUint8(0, 0xAA);
    _pingBytes.setUint32(1, _pingSeq++, Endian.little);
    _pingWatch
      ..reset()
      ..start();
    try {
      _channel!.sink.add(_pingBytes.buffer.asUint8List().toList());
    } catch (_) {}
  }

  void _handleBinaryFrame(Uint8List bytes) {
    final bd = ByteData.sublistView(bytes);
    if (bytes.length == 14) {
      final flags = bd.getUint8(10);
      final wasArmed = _armed;
      final armedNow = (flags & 0x01) != 0;
      final fcAliveNow = (flags & 0x02) != 0;
      final modeNow = bd.getUint16(11, Endian.little);
      final holdExpired = _modeTapHoldUntil == null ||
          DateTime.now().isAfter(_modeTapHoldUntil!);
      setState(() {
        _voltageMv = bd.getUint16(6, Endian.little);
        _sats = bd.getUint8(8);
        _fixType = bd.getUint8(9);
        _armed = armedNow;
        _fcAlive = fcAliveNow;
        _failsafe = (flags & 0x04) != 0;
        _customMode = modeNow;
        if (fcAliveNow && holdExpired) {
          _loiterEnabled = (modeNow == 5);
          _rtlActive = (modeNow == 6);
          _landActive = (modeNow == 9);
          if (modeNow != 4 || !armedNow) {
            _takeoffActive = false;
          }
        }
        if (wasArmed && !armedNow && !_calibrationMode) {
          _takeoffActive = false;
          _rawThrottle = -1.0;
          _recomputeEffectivePwm();
        }
      });
    } else if (bytes.length == 5 && bd.getUint8(0) == 0xAA) {
      _pingWatch.stop();
      setState(() {
        _pingMs = math.max(1, _pingWatch.elapsedMilliseconds);
      });
    } else if (bytes.length >= 16 &&
        bd.getUint8(0) == 0xBB &&
        bd.getUint8(1) == 0x55) {
      final severity = bd.getUint8(2);
      final text = utf8.decode(bytes.sublist(3), allowMalformed: true).trim();
      if (text.isNotEmpty) _pushFcMessage(severity, text);
    }
  }

  void _pushFcMessage(int severity, String text) {
    final now = DateTime.now();
    final ts =
        '${now.hour.toString().padLeft(2, '0')}:${now.minute.toString().padLeft(2, '0')}:${now.second.toString().padLeft(2, '0')}';
    final entry = FcLogEntry(time: ts, severity: severity, text: text);
    setState(() {
      _messages.insert(0, entry);
      if (_messages.length > 80) _messages.removeLast();
      if (!_msgDrawerOpen) {
        _unreadCount++;
        if (entry.isError) _unreadHasError = true;
        if (entry.isWarn) _unreadHasWarn = true;
      }
    });
    if (entry.isError) _showSnack('FC ERROR: $text', isError: true);
  }

  void _triggerCommand(int cmdId) {
    if (_editMode) return;
    // Link Gate: NEVER save or queue button taps while Wi-Fi is disconnected
    if (_linkStatus != LinkStatus.connected || _channel == null) {
      _cmdQueue.clear();
      _showSnack('Wi-Fi not LIVE — command ignored', isError: true);
      return;
    }

    int effectiveCmd = cmdId;
    String? toastMsg;
    bool toastIsError = false;
    final now = DateTime.now();

    setState(() {
      if (cmdId == 7) {
        // 2-way LOITER toggle: ON -> LOITER (7), OFF -> GUIDED (11)
        _loiterEnabled = !_loiterEnabled;
        _takeoffActive = false;
        _landActive = false;
        _rtlActive = false;
        _modeTapHoldUntil = now.add(const Duration(milliseconds: 1500));
        effectiveCmd = _loiterEnabled ? 7 : 11;
        if (!_loiterEnabled && _armed && !_calibrationMode) {
          _rawThrottle = 0.0;
          _recomputeEffectivePwm();
        }
        toastMsg =
            _loiterEnabled ? 'Mode: LOITER (Manual RC)' : 'Mode: GUIDED (Velocity)';
      } else if (cmdId == 3) {
        // 2-way TAKEOFF toggle: Tap 1 -> Climb 2.0m; Tap 2 -> Cancel climb & hover
        if (_takeoffActive) {
          _takeoffActive = false;
          _landActive = false;
          _rtlActive = false;
          _modeTapHoldUntil = now.add(const Duration(milliseconds: 1200));
          effectiveCmd = 11; // Cancel climb -> hold hover in GUIDED
          if (!_calibrationMode) {
            _rawThrottle = 0.0;
            _recomputeEffectivePwm();
          }
          toastMsg = 'Takeoff stopped — Hovering on sticks';
        } else {
          _loiterEnabled = false;
          _takeoffActive = true;
          _landActive = false;
          _rtlActive = false;
          _modeTapHoldUntil = now.add(const Duration(milliseconds: 1500));
          if (!_calibrationMode) {
            _rawThrottle = 0.0;
            _recomputeEffectivePwm();
          }
          toastMsg = 'GUIDED Takeoff (2.0m) — tap again to hold';
        }
      } else if (cmdId == 4) {
        // 2-way LAND toggle: Tap 1 -> Land; Tap 2 -> Reject landing & hover on sticks
        final currentlyLanding = _landActive || (_fcAlive && _customMode == 9);
        if (currentlyLanding) {
          _landActive = false;
          _takeoffActive = false;
          _rtlActive = false;
          _modeTapHoldUntil = now.add(const Duration(milliseconds: 1500));
          effectiveCmd = _loiterEnabled ? 7 : 11;
          if (!_calibrationMode) {
            _rawThrottle = 0.0;
            _recomputeEffectivePwm();
          }
          toastMsg = _loiterEnabled
              ? 'Landing cancelled — Hovering in LOITER'
              : 'Landing cancelled — Hovering in GUIDED';
        } else {
          _loiterEnabled = false;
          _takeoffActive = false;
          _landActive = true;
          _rtlActive = false;
          _modeTapHoldUntil = now.add(const Duration(milliseconds: 1500));
          toastMsg = 'Mode: LAND (tap again to cancel & hover)';
        }
      } else if (cmdId == 8) {
        // 2-way RTL toggle: Tap 1 -> RTL; Tap 2 -> Cancel RTL & hover on sticks
        final currentlyRtl = _rtlActive || (_fcAlive && _customMode == 6);
        if (currentlyRtl) {
          _rtlActive = false;
          _takeoffActive = false;
          _landActive = false;
          _modeTapHoldUntil = now.add(const Duration(milliseconds: 1500));
          effectiveCmd = _loiterEnabled ? 7 : 11;
          if (!_calibrationMode) {
            _rawThrottle = 0.0;
            _recomputeEffectivePwm();
          }
          toastMsg = 'RTL cancelled — Hovering on sticks';
        } else {
          _loiterEnabled = false;
          _takeoffActive = false;
          _landActive = false;
          _rtlActive = true;
          _modeTapHoldUntil = now.add(const Duration(milliseconds: 1500));
          toastMsg = 'Mode: RTL (tap again to cancel)';
        }
      } else if (cmdId == 1 || cmdId == 2) {
        // 2-way ARM/DISARM: tapping ARM while armed disarms; 2nd DISARM within 3s or low throttle forces cut
        final wantDisarm = (cmdId == 2) || _armed;
        if (!wantDisarm) {
          effectiveCmd = 1;
          _armed = true;
          _landActive = false;
          _rtlActive = false;
          _lastDisarmTapAt = null;
          if (!_loiterEnabled) {
            _cmdQueue.add(11);
          }
        } else {
          final isDoubleTap = _lastDisarmTapAt != null &&
              now.difference(_lastDisarmTapAt!).inMilliseconds <= 3000;
          final stickAtBottom = _throttle <= 1100;
          if (isDoubleTap || stickAtBottom) {
            effectiveCmd = 12; // CMD_FORCE_DISARM (21196)
            _lastDisarmTapAt = null;
            toastMsg = 'FORCE DISARM sent';
          } else {
            effectiveCmd = 2; // CMD_DISARM (soft)
            _lastDisarmTapAt = now;
            toastMsg = 'DISARM sent (tap again within 3s to FORCE)';
          }
          _takeoffActive = false;
          _landActive = false;
          _rtlActive = false;
          if (!_calibrationMode && stickAtBottom) {
            _rawThrottle = -1.0;
            _recomputeEffectivePwm();
          }
        }
      } else if (cmdId == 9) {
        _auxPwm = 2000;
        _servoOpen = true;
      } else if (cmdId == 10) {
        _auxPwm = 1000;
        _servoOpen = false;
      }
    });
    if (toastMsg != null) {
      _showSnack(toastMsg!, isError: toastIsError);
    }
    _cmdQueue.add(effectiveCmd);
    _sendRcPacket();
  }

  // --------------------------------------------------------------------------
  // UI BUILD
  // --------------------------------------------------------------------------
  @override
  Widget build(BuildContext context) {
    return Scaffold(
      backgroundColor: const Color(0xFFFFFFFF),
      body: SafeArea(
        child: Column(
          children: [
            _buildTopStatusBar(),
            Expanded(
              child: LayoutBuilder(
                builder: (context, constraints) {
                  return Stack(
                    clipBehavior: Clip.none,
                    children: [
                      Positioned.fill(
                        child: CustomPaint(
                          painter: _DeckBackgroundPainter(editMode: _editMode),
                        ),
                      ),

                      // LEFT STICK: Mode-2 Throttle & Yaw
                      _buildPositionedItem(
                        id: 'stick-left',
                        constraints: constraints,
                        child: _VirtualJoystick(
                          label: 'THR $_throttle • YAW $_yaw',
                          normX: _rawYaw,
                          normY: _rawThrottle,
                          enabled: !_editMode,
                          onChanged: (nx, ny) {
                            setState(() {
                              _rawYaw = nx;
                              _rawThrottle = ny.abs() <= 0.03 ? 0.0 : ny;
                              _recomputeEffectivePwm();
                            });
                          },
                          onRelease: () {
                            setState(() {
                              _rawYaw = 0.0;
                              // In active GUIDED flight, release centers vertical velocity stick to 1500
                              if (!_loiterEnabled &&
                                  !_calibrationMode &&
                                  _armed) {
                                _rawThrottle = 0.0;
                              }
                              _recomputeEffectivePwm();
                            });
                          },
                        ),
                      ),

                      // RIGHT STICK: Mode-2 Pitch & Roll
                      _buildPositionedItem(
                        id: 'stick-right',
                        constraints: constraints,
                        child: _VirtualJoystick(
                          label: 'PIT $_pitch • ROL $_roll',
                          normX: _rawRoll,
                          normY: _rawPitch,
                          enabled: !_editMode,
                          onChanged: (nx, ny) {
                            setState(() {
                              _rawRoll = nx;
                              _rawPitch = ny;
                              _recomputeEffectivePwm();
                            });
                          },
                          onRelease: () {
                            setState(() {
                              _rawRoll = 0.0;
                              _rawPitch = 0.0;
                              _recomputeEffectivePwm();
                            });
                          },
                        ),
                      ),

                      // CENTER OFFICIAL LOGO (DRONACHARYA BY OPTRONICS GROUP)
                      _buildPositionedItem(
                        id: 'center-logo',
                        constraints: constraints,
                        child: Container(
                          padding: const EdgeInsets.symmetric(
                              horizontal: 18, vertical: 12),
                          decoration: BoxDecoration(
                            color: Colors.white,
                            borderRadius: BorderRadius.circular(16),
                            border: Border.all(color: const Color(0xFFE2E8F0)),
                            boxShadow: const [
                              BoxShadow(
                                color: Color(0x120F172A),
                                blurRadius: 20,
                                offset: Offset(0, 6),
                              ),
                            ],
                          ),
                          child: Image.asset(
                            'assets/logo.png',
                            width: 210,
                            fit: BoxFit.contain,
                          ),
                        ),
                      ),

                      // SPEED MODE SELECTOR (SPEED: SLOW 2.0 m/s | NORMAL 3.5 m/s | SPORT 5.0 m/s)
                      _buildPositionedItem(
                        id: 'speed-control',
                        constraints: constraints,
                        child: Container(
                          padding: const EdgeInsets.all(3),
                          decoration: BoxDecoration(
                            color: const Color(0xFFF8FAFC),
                            borderRadius: BorderRadius.circular(10),
                            border: Border.all(color: const Color(0xFFE2E8F0)),
                            boxShadow: const [
                              BoxShadow(
                                color: Color(0x0D0F172A),
                                blurRadius: 10,
                                offset: Offset(0, 3),
                              ),
                            ],
                          ),
                          child: Row(
                            mainAxisSize: MainAxisSize.min,
                            children: [
                              Container(
                                height: 28,
                                padding:
                                    const EdgeInsets.symmetric(horizontal: 8),
                                decoration: const BoxDecoration(
                                  border: Border(
                                    right: BorderSide(color: Color(0xFFE2E8F0)),
                                  ),
                                ),
                                alignment: Alignment.center,
                                child: const Text(
                                  'SPEED',
                                  style: TextStyle(
                                    fontSize: 9,
                                    fontWeight: FontWeight.w900,
                                    letterSpacing: 0.6,
                                    color: Color(0xFF0F172A),
                                  ),
                                ),
                              ),
                              const SizedBox(width: 3),
                              ...SpeedMode.values.map((m) {
                                final active =
                                    !_calibrationMode && _speedMode == m;
                                return InkWell(
                                  onTap: () {
                                    if (_editMode) return;
                                    setState(() {
                                      _calibrationMode = false;
                                      _speedMode = m;
                                      _recomputeEffectivePwm();
                                    });
                                    _saveTxConfig();
                                    _showSnack(
                                        'Speed: ${m.label} (${m.speedLabel})');
                                  },
                                  borderRadius: BorderRadius.circular(7),
                                  child: Container(
                                    height: 34,
                                    padding: const EdgeInsets.symmetric(
                                        horizontal: 10, vertical: 2),
                                    decoration: BoxDecoration(
                                      color:
                                          active ? m.color : Colors.transparent,
                                      borderRadius: BorderRadius.circular(7),
                                    ),
                                    child: Column(
                                      mainAxisAlignment:
                                          MainAxisAlignment.center,
                                      mainAxisSize: MainAxisSize.min,
                                      children: [
                                        Text(
                                          m.label,
                                          style: TextStyle(
                                            fontSize: 10,
                                            height: 1.1,
                                            fontWeight: FontWeight.w800,
                                            letterSpacing: 0.4,
                                            color: active
                                                ? Colors.white
                                                : const Color(0xFF475569),
                                          ),
                                        ),
                                        Text(
                                          m.speedLabel,
                                          style: TextStyle(
                                            fontSize: 8,
                                            height: 1.15,
                                            fontWeight: FontWeight.w700,
                                            color: active
                                                ? const Color(0xE6FFFFFF)
                                                : const Color(0xFF64748B),
                                          ),
                                        ),
                                      ],
                                    ),
                                  ),
                                );
                              }),
                            ],
                          ),
                        ),
                      ),

                      // TACTICAL COMMAND BUTTONS (ARM, DISARM, TAKEOFF, LAND, LOITER, RTL + SERVO)
                      _buildCmdItem('btn-arm', 'ARM', 1, constraints,
                          isArm: true, isActive: _armed),
                      _buildCmdItem('btn-disarm', 'DISARM', 2, constraints),
                      _buildCmdItem('btn-takeoff', 'TAKEOFF', 3, constraints,
                          isTakeoff: true, isActive: _takeoffActive),
                      _buildCmdItem('btn-land', 'LAND', 4, constraints,
                          isRtl: true,
                          isActive:
                              _landActive || (_fcAlive && _customMode == 9)),
                      _buildCmdItem(
                          'btn-loiter',
                          _loiterEnabled ? 'LOITER • ON' : 'LOITER',
                          7,
                          constraints,
                          isActive: _loiterEnabled),
                      _buildCmdItem('btn-rtl', 'RTL', 8, constraints,
                          isRtl: true,
                          isActive:
                              _rtlActive || (_fcAlive && _customMode == 6)),
                      _buildCmdItem(
                          'btn-servo-open', 'SERVO OPEN', 9, constraints,
                          isServoActive: _servoOpen),
                      _buildCmdItem(
                          'btn-servo-close', 'SERVO CLOSE', 10, constraints,
                          isServoActive: !_servoOpen),

                      // LEFT-CORNER SETTINGS & TRIM DRAWER
                      if (_settingsOpen) _buildSettingsDrawer(),

                      // FLOATING HUD CUSTOMIZER TOOLBAR
                      if (_editMode) _buildCustomizerToolbar(),

                      // CLICKABLE MESSAGES & ERROR CONSOLE
                      if (_msgDrawerOpen) _buildMessagesDrawer(),
                    ],
                  );
                },
              ),
            ),
          ],
        ),
      ),
    );
  }

  Widget _buildTopStatusBar() {
    final fixLabel = _fixType >= 0 && _fixType < kGpsFixLabels.length
        ? kGpsFixLabels[_fixType]
        : 'FIX $_fixType';
    final volts =
        _voltageMv > 0 ? (_voltageMv / 1000.0).toStringAsFixed(1) : '00.0';
    final modeName = kArduCopterModes[_customMode] ?? 'M$_customMode';
    final hasTrim =
        _trimRoll != 0 || _trimPitch != 0 || _trimThrottle != 0 || _trimYaw != 0;

    return Container(
      height: 46,
      padding: const EdgeInsets.symmetric(horizontal: 8),
      decoration: const BoxDecoration(
        color: Color(0xFFF8FAFC),
        border: Border(bottom: BorderSide(color: Color(0xFFE2E8F0))),
      ),
      child: Row(
        children: [
          // Left-corner Settings Gear (Trims & QGC/MP Calibration)
          InkWell(
            onTap: () => setState(() => _settingsOpen = !_settingsOpen),
            borderRadius: BorderRadius.circular(8),
            child: Container(
              width: 30,
              height: 30,
              decoration: BoxDecoration(
                color: _settingsOpen
                    ? const Color(0xFF0F172A)
                    : Colors.white,
                borderRadius: BorderRadius.circular(8),
                border: Border.all(
                  color: hasTrim
                      ? const Color(0xFFF97316)
                      : const Color(0xFFE2E8F0),
                  width: hasTrim ? 1.5 : 1.0,
                ),
              ),
              alignment: Alignment.center,
              child: Icon(
                Icons.settings,
                size: 17,
                color: _settingsOpen ? Colors.white : const Color(0xFF0F172A),
              ),
            ),
          ),
          const SizedBox(width: 6),

          // Scrollable center strip prevents any yellow/black RenderFlex overflow on phones
          Expanded(
            child: SingleChildScrollView(
              scrollDirection: Axis.horizontal,
              child: Row(
                children: [
                  const Text(
                    'DTX ',
                    style: TextStyle(
                      fontWeight: FontWeight.w900,
                      fontSize: 12,
                      letterSpacing: 0.6,
                      color: Color(0xFF0F172A),
                    ),
                  ),
                  const Text(
                    'CONTROLLER',
                    style: TextStyle(
                      fontWeight: FontWeight.w900,
                      fontSize: 12,
                      letterSpacing: 0.6,
                      color: Color(0xFFF97316),
                    ),
                  ),
                  const SizedBox(width: 6),
                  _TopLinkButton(
                    status: _linkStatus,
                    pingMs: _pingMs,
                    onTap: () {
                      if (_linkStatus == LinkStatus.disconnected) {
                        _connect();
                      } else {
                        _disconnect();
                      }
                    },
                  ),
                  if (!kIsWeb) ...[
                    const SizedBox(width: 5),
                    InkWell(
                      onTap: _connectEspWifiHotspot,
                      borderRadius: BorderRadius.circular(7),
                      child: Container(
                        height: 28,
                        padding: const EdgeInsets.symmetric(horizontal: 8),
                        decoration: BoxDecoration(
                          color: const Color(0xFF0F172A),
                          borderRadius: BorderRadius.circular(7),
                        ),
                        alignment: Alignment.center,
                        child: const Text(
                          '📶 ESP WIFI',
                          style: TextStyle(
                            fontSize: 10,
                            fontWeight: FontWeight.w800,
                            color: Colors.white,
                          ),
                        ),
                      ),
                    ),
                  ],
                  const SizedBox(width: 8),

                  // Telemetry Badges
                  _StatusBadge(
                    child: Row(
                      mainAxisSize: MainAxisSize.min,
                      children: [
                        Text(
                          '🛰️ SAT:${_sats.toString().padLeft(2, '0')} ',
                          style: const TextStyle(
                            fontFamily: 'monospace',
                            fontSize: 10,
                            fontWeight: FontWeight.w700,
                            color: Color(0xFF0F172A),
                          ),
                        ),
                        Container(
                          padding: const EdgeInsets.symmetric(
                              horizontal: 4, vertical: 1),
                          decoration: BoxDecoration(
                            color: _fixType >= 3
                                ? const Color(0x2216A34A)
                                : _fixType == 2
                                    ? const Color(0x24D97706)
                                    : const Color(0xFFE2E8F0),
                            borderRadius: BorderRadius.circular(4),
                          ),
                          child: Text(
                            fixLabel,
                            style: TextStyle(
                              fontSize: 9,
                              fontWeight: FontWeight.w800,
                              color: _fixType >= 3
                                  ? const Color(0xFF15803D)
                                  : _fixType == 2
                                      ? const Color(0xFFB45309)
                                      : const Color(0xFF475569),
                            ),
                          ),
                        ),
                      ],
                    ),
                  ),
                  const SizedBox(width: 5),
                  _StatusBadge(
                    child: Text(
                      '${volts}V',
                      style: const TextStyle(
                        fontFamily: 'monospace',
                        fontSize: 10,
                        fontWeight: FontWeight.w700,
                        color: Color(0xFF0F172A),
                      ),
                    ),
                  ),
                  const SizedBox(width: 5),
                  Container(
                    height: 28,
                    padding: const EdgeInsets.symmetric(horizontal: 7),
                    decoration: BoxDecoration(
                      color: _armed
                          ? const Color(0x2816A34A)
                          : const Color(0xFFE2E8F0),
                      borderRadius: BorderRadius.circular(6),
                      border: _armed
                          ? Border.all(color: const Color(0x5516A34A))
                          : null,
                    ),
                    alignment: Alignment.center,
                    child: Text(
                      '${_armed ? "ARMED" : "DISARMED"} • $modeName${_failsafe ? " • FS" : ""}',
                      style: TextStyle(
                        fontSize: 10,
                        fontWeight: FontWeight.w800,
                        color: _armed
                            ? const Color(0xFF15803D)
                            : const Color(0xFF334155),
                      ),
                    ),
                  ),
                  const SizedBox(width: 5),

                  // Clickable Messages & Error Block
                  InkWell(
                    onTap: () {
                      setState(() {
                        _msgDrawerOpen = !_msgDrawerOpen;
                        if (_msgDrawerOpen) {
                          _unreadCount = 0;
                          _unreadHasError = false;
                          _unreadHasWarn = false;
                        }
                      });
                    },
                    borderRadius: BorderRadius.circular(7),
                    child: Container(
                      height: 28,
                      padding: const EdgeInsets.symmetric(horizontal: 8),
                      decoration: BoxDecoration(
                        color: _unreadHasError
                            ? const Color(0x1EDC2626)
                            : _unreadHasWarn
                                ? const Color(0x1ED97706)
                                : Colors.white,
                        borderRadius: BorderRadius.circular(7),
                        border: Border.all(
                          color: _unreadHasError
                              ? const Color(0x80DC2626)
                              : _unreadHasWarn
                                  ? const Color(0x73D97706)
                                  : const Color(0xFFE2E8F0),
                        ),
                      ),
                      child: Row(
                        mainAxisSize: MainAxisSize.min,
                        children: [
                          Text(
                            _unreadHasError
                                ? '⚠ ERR '
                                : _unreadHasWarn
                                    ? '⚠ MSG '
                                    : '💬 MSG ',
                            style: TextStyle(
                              fontSize: 10,
                              fontWeight: FontWeight.w800,
                              color: _unreadHasError
                                  ? const Color(0xFFB91C1C)
                                  : _unreadHasWarn
                                      ? const Color(0xFFB45309)
                                      : const Color(0xFF0F172A),
                            ),
                          ),
                          Container(
                            padding: const EdgeInsets.symmetric(
                                horizontal: 5, vertical: 1),
                            decoration: BoxDecoration(
                              color: _unreadHasError
                                  ? const Color(0xFFDC2626)
                                  : _unreadHasWarn
                                      ? const Color(0xFFD97706)
                                      : const Color(0xFFE2E8F0),
                              borderRadius: BorderRadius.circular(10),
                            ),
                            child: Text(
                              '${_msgDrawerOpen ? _messages.length : _unreadCount}',
                              style: TextStyle(
                                fontSize: 10,
                                fontWeight: FontWeight.w800,
                                color: (_unreadHasError || _unreadHasWarn)
                                    ? Colors.white
                                    : const Color(0xFF0F172A),
                              ),
                            ),
                          ),
                        ],
                      ),
                    ),
                  ),
                ],
              ),
            ),
          ),

          const SizedBox(width: 6),
          InkWell(
            onTap: _toggleEditMode,
            borderRadius: BorderRadius.circular(7),
            child: Container(
              height: 28,
              padding: const EdgeInsets.symmetric(horizontal: 8),
              decoration: BoxDecoration(
                color: _editMode ? const Color(0xFFF97316) : Colors.white,
                borderRadius: BorderRadius.circular(7),
                border: Border.all(
                  color: _editMode
                      ? const Color(0xFFF97316)
                      : const Color(0xFFE2E8F0),
                ),
              ),
              alignment: Alignment.center,
              child: Text(
                _editMode ? '💾 SAVE' : '🎛 HUD',
                style: TextStyle(
                  fontSize: 10,
                  fontWeight: FontWeight.w800,
                  color: _editMode ? Colors.white : const Color(0xFF0F172A),
                ),
              ),
            ),
          ),
          const SizedBox(width: 5),
          InkWell(
            onTap: _resetLayout,
            borderRadius: BorderRadius.circular(7),
            child: Container(
              height: 28,
              padding: const EdgeInsets.symmetric(horizontal: 8),
              decoration: BoxDecoration(
                color: Colors.white,
                borderRadius: BorderRadius.circular(7),
                border: Border.all(color: const Color(0xFFE2E8F0)),
              ),
              alignment: Alignment.center,
              child: const Text(
                'RESET',
                style: TextStyle(
                  fontSize: 10,
                  fontWeight: FontWeight.w800,
                  color: Color(0xFF0F172A),
                ),
              ),
            ),
          ),
        ],
      ),
    );
  }

  Widget _buildPositionedItem({
    required String id,
    required BoxConstraints constraints,
    required Widget child,
  }) {
    final cfg = _layout[id]!;
    final w = constraints.maxWidth;
    final h = constraints.maxHeight;
    return Positioned(
      left: (cfg.x / 100.0) * w,
      top: (cfg.y / 100.0) * h,
      child: FractionalTranslation(
        translation: const Offset(-0.5, -0.5),
        child: Transform.scale(
          scale: cfg.scale,
          child: Opacity(
            opacity: cfg.opacity,
            child: GestureDetector(
              behavior: HitTestBehavior.translucent,
              onTap: _editMode
                  ? () => setState(() => _selectedHudId = id)
                  : null,
              onPanStart: _editMode
                  ? (_) => setState(() => _selectedHudId = id)
                  : null,
              onPanUpdate: _editMode
                  ? (details) {
                      setState(() {
                        cfg.x = (cfg.x + (details.delta.dx / w) * 100.0)
                            .clamp(4.0, 96.0);
                        cfg.y = (cfg.y + (details.delta.dy / h) * 100.0)
                            .clamp(5.0, 95.0);
                      });
                    }
                  : null,
              child: Container(
                decoration: _editMode
                    ? BoxDecoration(
                        borderRadius: BorderRadius.circular(14),
                        border: Border.all(
                          color: _selectedHudId == id
                              ? const Color(0xFFF97316)
                              : const Color(0x480F172A),
                          width: _selectedHudId == id ? 2.5 : 1.5,
                        ),
                      )
                    : null,
                child: AbsorbPointer(absorbing: _editMode, child: child),
              ),
            ),
          ),
        ),
      ),
    );
  }

  Widget _buildCmdItem(
    String id,
    String title,
    int cmdId,
    BoxConstraints constraints, {
    bool isArm = false,
    bool isRtl = false,
    bool isTakeoff = false,
    bool isActive = false,
    bool isServoActive = false,
  }) {
    Color bg = Colors.white;
    Color fg = const Color(0xFF0F172A);
    Color border = const Color(0xFFE2E8F0);
    List<BoxShadow> shadow = const [
      BoxShadow(color: Color(0x100F172A), blurRadius: 8, offset: Offset(0, 3)),
    ];

    if (isArm && isActive) {
      bg = const Color(0xFF16A34A);
      fg = Colors.white;
      border = const Color(0xFF15803D);
      shadow = const [BoxShadow(color: Color(0x7016A34A), blurRadius: 14)];
    } else if (isTakeoff && isActive) {
      bg = const Color(0xFF0284C7);
      fg = Colors.white;
      border = const Color(0xFF0369A1);
      shadow = const [BoxShadow(color: Color(0x700284C7), blurRadius: 14)];
    } else if (isTakeoff) {
      fg = const Color(0xFF0369A1);
      border = const Color(0x730284C7);
    } else if (isRtl && isActive) {
      bg = const Color(0xFFDC2626);
      fg = Colors.white;
      border = const Color(0xFFB91C1C);
      shadow = const [BoxShadow(color: Color(0x70DC2626), blurRadius: 14)];
    } else if (isRtl) {
      fg = const Color(0xFFB91C1C);
      border = const Color(0x55DC2626);
    } else if (isServoActive) {
      bg = const Color(0xFFF97316);
      fg = Colors.white;
      border = const Color(0xFFEA580C);
    } else if (isActive) {
      bg = const Color(0xFF0F172A);
      fg = Colors.white;
      border = const Color(0xFFF97316);
    }

    return _buildPositionedItem(
      id: id,
      constraints: constraints,
      child: Material(
        color: Colors.transparent,
        child: InkWell(
          onTap: () => _triggerCommand(cmdId),
          borderRadius: BorderRadius.circular(9),
          child: Container(
            constraints: const BoxConstraints(minWidth: 76),
            height: 36,
            padding: const EdgeInsets.symmetric(horizontal: 11),
            decoration: BoxDecoration(
              color: bg,
              borderRadius: BorderRadius.circular(9),
              border: Border.all(color: border, width: isActive ? 1.6 : 1.0),
              boxShadow: shadow,
            ),
            alignment: Alignment.center,
            child: Text(
              title,
              style: TextStyle(
                color: fg,
                fontSize: 11,
                fontWeight: FontWeight.w800,
                letterSpacing: 0.4,
              ),
            ),
          ),
        ),
      ),
    );
  }

  Widget _buildSettingsDrawer() {
    return Positioned(
      top: 8,
      left: 10,
      bottom: 8,
      child: Container(
        width: 345,
        decoration: BoxDecoration(
          color: Colors.white,
          borderRadius: BorderRadius.circular(14),
          border: Border.all(color: const Color(0xFFE2E8F0)),
          boxShadow: const [
            BoxShadow(
                color: Color(0x3D0F172A),
                blurRadius: 28,
                offset: Offset(0, 12)),
          ],
        ),
        child: Column(
          children: [
            Container(
              padding: const EdgeInsets.symmetric(horizontal: 12, vertical: 9),
              decoration: const BoxDecoration(
                color: Color(0xFFF8FAFC),
                borderRadius: BorderRadius.vertical(top: Radius.circular(14)),
                border: Border(bottom: BorderSide(color: Color(0xFFE2E8F0))),
              ),
              child: Row(
                children: [
                  const Text(
                    '⚙ CONTROL TRIM & CALIBRATION',
                    style: TextStyle(
                      fontSize: 11,
                      fontWeight: FontWeight.w800,
                      color: Color(0xFF0F172A),
                    ),
                  ),
                  const Spacer(),
                  _FilterChipBtn(
                    label: 'CLOSE',
                    active: false,
                    onTap: () => setState(() => _settingsOpen = false),
                  ),
                ],
              ),
            ),
            Expanded(
              child: SingleChildScrollView(
                padding: const EdgeInsets.all(10),
                child: Column(
                  children: [
                    // QGC / Mission Planner Calibration Helper
                    Container(
                      padding: const EdgeInsets.all(9),
                      decoration: BoxDecoration(
                        color: const Color(0xFFFFF7ED),
                        borderRadius: BorderRadius.circular(9),
                        border: Border.all(color: const Color(0x55F97316)),
                      ),
                      child: Column(
                        crossAxisAlignment: CrossAxisAlignment.start,
                        children: [
                          Row(
                            children: [
                              const Expanded(
                                child: Text(
                                  'QGC / MP CALIBRATION (100% RAW)',
                                  style: TextStyle(
                                    fontSize: 11,
                                    fontWeight: FontWeight.w800,
                                    color: Color(0xFF0F172A),
                                  ),
                                ),
                              ),
                              Switch(
                                value: _calibrationMode,
                                activeThumbColor: const Color(0xFFF97316),
                                onChanged: (v) {
                                  setState(() {
                                    _calibrationMode = v;
                                    _recomputeEffectivePwm();
                                  });
                                  if (_linkStatus == LinkStatus.connected) {
                                    _cmdQueue.add(v ? 13 : 14);
                                    _sendRcPacket();
                                  }
                                },
                              ),
                            ],
                          ),
                          const Text(
                            'Turn ON during QGroundControl / Mission Planner Radio Calibration to send exact 1000–2000 µs without speed limits or trims.',
                            style: TextStyle(
                                fontSize: 10, color: Color(0xFF9A3412)),
                          ),
                          const SizedBox(height: 6),
                          Text(
                            'CH1 ROL: $_roll   CH2 PIT: $_pitch\nCH3 THR: $_throttle   CH4 YAW: $_yaw',
                            style: const TextStyle(
                              fontFamily: 'monospace',
                              fontSize: 10,
                              fontWeight: FontWeight.w700,
                              color: Color(0xFF0F172A),
                            ),
                          ),
                        ],
                      ),
                    ),
                    const SizedBox(height: 8),
                    _buildTrimControl('ROLL TRIM (CH1)', _trimRoll, (v) {
                      setState(() {
                        _trimRoll = v.clamp(-100, 100);
                        _recomputeEffectivePwm();
                      });
                      _saveTxConfig();
                    }),
                    const SizedBox(height: 6),
                    _buildTrimControl('PITCH TRIM (CH2)', _trimPitch, (v) {
                      setState(() {
                        _trimPitch = v.clamp(-100, 100);
                        _recomputeEffectivePwm();
                      });
                      _saveTxConfig();
                    }),
                    const SizedBox(height: 6),
                    _buildTrimControl('THROTTLE TRIM (CH3)', _trimThrottle,
                        (v) {
                      setState(() {
                        _trimThrottle = v.clamp(-100, 100);
                        _recomputeEffectivePwm();
                      });
                      _saveTxConfig();
                    }),
                    const SizedBox(height: 6),
                    _buildTrimControl('YAW TRIM (CH4)', _trimYaw, (v) {
                      setState(() {
                        _trimYaw = v.clamp(-100, 100);
                        _recomputeEffectivePwm();
                      });
                      _saveTxConfig();
                    }),
                    const SizedBox(height: 8),
                    SizedBox(
                      width: double.infinity,
                      child: OutlinedButton(
                        onPressed: () {
                          setState(() {
                            _trimRoll = 0;
                            _trimPitch = 0;
                            _trimThrottle = 0;
                            _trimYaw = 0;
                            _recomputeEffectivePwm();
                          });
                          _saveTxConfig();
                          _showSnack('All control trims reset to 0 µs');
                        },
                        child: const Text(
                          'RESET ALL TRIMS TO 0',
                          style: TextStyle(
                              fontSize: 11, fontWeight: FontWeight.w800),
                        ),
                      ),
                    ),
                  ],
                ),
              ),
            ),
          ],
        ),
      ),
    );
  }

  Widget _buildTrimControl(
      String title, int value, void Function(int nextVal) onChanged) {
    return Container(
      padding: const EdgeInsets.symmetric(horizontal: 9, vertical: 6),
      decoration: BoxDecoration(
        color: const Color(0xFFF8FAFC),
        borderRadius: BorderRadius.circular(9),
        border: Border.all(color: const Color(0xFFE2E8F0)),
      ),
      child: Column(
        children: [
          Row(
            mainAxisAlignment: MainAxisAlignment.spaceBetween,
            children: [
              Text(title,
                  style: const TextStyle(
                      fontSize: 10, fontWeight: FontWeight.w800)),
              Text('${value > 0 ? "+" : ""}$value µs',
                  style: const TextStyle(
                      fontFamily: 'monospace',
                      fontSize: 10,
                      fontWeight: FontWeight.w800,
                      color: Color(0xFFF97316))),
            ],
          ),
          Row(
            children: [
              _StepBtn(label: '-', onTap: () => onChanged(value - 1)),
              Expanded(
                child: Slider(
                  value: value.toDouble(),
                  min: -100,
                  max: 100,
                  divisions: 200,
                  activeColor: const Color(0xFFF97316),
                  onChanged: (v) => onChanged(v.round()),
                ),
              ),
              _StepBtn(label: '+', onTap: () => onChanged(value + 1)),
            ],
          ),
        ],
      ),
    );
  }

  Widget _buildCustomizerToolbar() {
    final selId = _selectedHudId;
    final cfg = selId != null ? _layout[selId] : null;
    final scalePct = ((cfg?.scale ?? 1.0) * 100).round();
    final opPct = ((cfg?.opacity ?? 1.0) * 100).round();

    return Positioned(
      left: 0,
      right: 0,
      bottom: 10,
      child: Center(
        child: Container(
          padding: const EdgeInsets.symmetric(horizontal: 12, vertical: 6),
          decoration: BoxDecoration(
            color: const Color(0xF20F172A),
            borderRadius: BorderRadius.circular(12),
            boxShadow: const [
              BoxShadow(
                  color: Color(0x550F172A),
                  blurRadius: 24,
                  offset: Offset(0, 10))
            ],
          ),
          child: Row(
            mainAxisSize: MainAxisSize.min,
            children: [
              Container(
                padding:
                    const EdgeInsets.symmetric(horizontal: 7, vertical: 3),
                decoration: BoxDecoration(
                  color: const Color(0x38F97316),
                  borderRadius: BorderRadius.circular(5),
                ),
                child: const Text(
                  'EDIT MODE • TX PAUSED',
                  style: TextStyle(
                    fontSize: 10,
                    fontWeight: FontWeight.w800,
                    color: Color(0xFFFDBA74),
                  ),
                ),
              ),
              const SizedBox(width: 10),
              Text(
                selId?.toUpperCase() ?? 'TAP ELEMENT',
                style: const TextStyle(
                  fontSize: 11,
                  fontWeight: FontWeight.w700,
                  color: Color(0xFFE2E8F0),
                ),
              ),
              const SizedBox(width: 10),
              const Text('SCALE',
                  style: TextStyle(fontSize: 10, color: Color(0xFFCBD5E1))),
              SizedBox(
                width: 110,
                child: Slider(
                  value: scalePct.toDouble().clamp(75, 140),
                  min: 75,
                  max: 140,
                  divisions: 13,
                  activeColor: const Color(0xFFF97316),
                  onChanged: cfg == null
                      ? null
                      : (v) => setState(() => cfg.scale = v / 100.0),
                ),
              ),
              Text('$scalePct%',
                  style: const TextStyle(fontSize: 11, color: Colors.white)),
              const SizedBox(width: 8),
              const Text('OPACITY',
                  style: TextStyle(fontSize: 10, color: Color(0xFFCBD5E1))),
              SizedBox(
                width: 100,
                child: Slider(
                  value: opPct.toDouble().clamp(40, 100),
                  min: 40,
                  max: 100,
                  divisions: 12,
                  activeColor: const Color(0xFFF97316),
                  onChanged: cfg == null
                      ? null
                      : (v) => setState(() => cfg.opacity = v / 100.0),
                ),
              ),
              Text('$opPct%',
                  style: const TextStyle(fontSize: 11, color: Colors.white)),
              const SizedBox(width: 10),
              ElevatedButton(
                onPressed: _toggleEditMode,
                style: ElevatedButton.styleFrom(
                  backgroundColor: const Color(0xFFF97316),
                  foregroundColor: Colors.white,
                  padding: const EdgeInsets.symmetric(horizontal: 12),
                  minimumSize: const Size(0, 30),
                ),
                child: const Text('💾 SAVE LAYOUT',
                    style:
                        TextStyle(fontSize: 11, fontWeight: FontWeight.w800)),
              ),
            ],
          ),
        ),
      ),
    );
  }

  Widget _buildMessagesDrawer() {
    final filtered = _msgFilterErrorsOnly
        ? _messages.where((m) => m.isError || m.isWarn).toList()
        : _messages;

    return Positioned(
      top: 8,
      left: 0,
      right: 0,
      child: Center(
        child: Container(
          width: 540,
          constraints: const BoxConstraints(maxHeight: 280),
          decoration: BoxDecoration(
            color: Colors.white,
            borderRadius: BorderRadius.circular(12),
            border: Border.all(color: const Color(0xFFE2E8F0)),
            boxShadow: const [
              BoxShadow(
                  color: Color(0x3D0F172A),
                  blurRadius: 30,
                  offset: Offset(0, 14)),
            ],
          ),
          child: Column(
            mainAxisSize: MainAxisSize.min,
            children: [
              Container(
                padding:
                    const EdgeInsets.symmetric(horizontal: 12, vertical: 8),
                decoration: const BoxDecoration(
                  color: Color(0xFFF8FAFC),
                  borderRadius:
                      BorderRadius.vertical(top: Radius.circular(12)),
                  border:
                      Border(bottom: BorderSide(color: Color(0xFFE2E8F0))),
                ),
                child: Row(
                  children: [
                    const Text(
                      'FC MESSAGES & ERROR LOG',
                      style: TextStyle(
                        fontSize: 12,
                        fontWeight: FontWeight.w800,
                        color: Color(0xFF0F172A),
                      ),
                    ),
                    const Spacer(),
                    _FilterChipBtn(
                      label: 'ALL',
                      active: !_msgFilterErrorsOnly,
                      onTap: () =>
                          setState(() => _msgFilterErrorsOnly = false),
                    ),
                    const SizedBox(width: 6),
                    _FilterChipBtn(
                      label: 'ERRORS',
                      active: _msgFilterErrorsOnly,
                      onTap: () => setState(() => _msgFilterErrorsOnly = true),
                    ),
                    const SizedBox(width: 6),
                    _FilterChipBtn(
                      label: 'CLEAR',
                      active: false,
                      onTap: () => setState(() => _messages.clear()),
                    ),
                    const SizedBox(width: 6),
                    _FilterChipBtn(
                      label: 'CLOSE',
                      active: false,
                      onTap: () => setState(() => _msgDrawerOpen = false),
                    ),
                  ],
                ),
              ),
              Flexible(
                child: filtered.isEmpty
                    ? Padding(
                        padding: const EdgeInsets.all(20),
                        child: Text(
                          _msgFilterErrorsOnly
                              ? 'No errors or warnings logged.'
                              : 'No flight controller messages yet.',
                          style: const TextStyle(
                              fontSize: 12, color: Color(0xFF64748B)),
                        ),
                      )
                    : ListView.separated(
                        shrinkWrap: true,
                        padding: const EdgeInsets.all(10),
                        itemCount: filtered.length,
                        separatorBuilder: (_, _) => const SizedBox(height: 6),
                        itemBuilder: (_, i) {
                          final m = filtered[i];
                          return Container(
                            padding: const EdgeInsets.symmetric(
                                horizontal: 9, vertical: 7),
                            decoration: BoxDecoration(
                              color: m.isError
                                  ? const Color(0x0FDC2626)
                                  : m.isWarn
                                      ? const Color(0x12D97706)
                                      : const Color(0xFFF8FAFC),
                              borderRadius: BorderRadius.circular(8),
                              border: Border.all(
                                color: m.isError
                                    ? const Color(0x4DDC2626)
                                    : m.isWarn
                                        ? const Color(0x52D97706)
                                        : const Color(0xFFE2E8F0),
                              ),
                            ),
                            child: Row(
                              crossAxisAlignment: CrossAxisAlignment.start,
                              children: [
                                Container(
                                  padding: const EdgeInsets.symmetric(
                                      horizontal: 5, vertical: 2),
                                  decoration: BoxDecoration(
                                    color: m.isError
                                        ? const Color(0xFFDC2626)
                                        : m.isWarn
                                            ? const Color(0xFFD97706)
                                            : const Color(0xFFE2E8F0),
                                    borderRadius: BorderRadius.circular(4),
                                  ),
                                  child: Text(
                                    m.tag,
                                    style: TextStyle(
                                      fontSize: 9,
                                      fontWeight: FontWeight.w800,
                                      color: (m.isError || m.isWarn)
                                          ? Colors.white
                                          : const Color(0xFF334155),
                                    ),
                                  ),
                                ),
                                const SizedBox(width: 8),
                                Text(
                                  m.time,
                                  style: const TextStyle(
                                      fontFamily: 'monospace',
                                      fontSize: 10,
                                      color: Color(0xFF64748B)),
                                ),
                                const SizedBox(width: 8),
                                Expanded(
                                  child: SelectableText(
                                    m.text,
                                    style: const TextStyle(
                                      fontSize: 12,
                                      fontWeight: FontWeight.w600,
                                      color: Color(0xFF0F172A),
                                    ),
                                  ),
                                ),
                              ],
                            ),
                          );
                        },
                      ),
              ),
            ],
          ),
        ),
      ),
    );
  }
}

// ============================================================================
// SUBWIDGETS & PAINTERS
// ============================================================================

class _StepBtn extends StatelessWidget {
  final String label;
  final VoidCallback onTap;
  const _StepBtn({required this.label, required this.onTap});

  @override
  Widget build(BuildContext context) {
    return InkWell(
      onTap: onTap,
      borderRadius: BorderRadius.circular(6),
      child: Container(
        width: 26,
        height: 24,
        decoration: BoxDecoration(
          color: Colors.white,
          borderRadius: BorderRadius.circular(6),
          border: Border.all(color: const Color(0xFFE2E8F0)),
        ),
        alignment: Alignment.center,
        child: Text(label,
            style: const TextStyle(fontSize: 13, fontWeight: FontWeight.w900)),
      ),
    );
  }
}

class _TopLinkButton extends StatelessWidget {
  final LinkStatus status;
  final int? pingMs;
  final VoidCallback onTap;

  const _TopLinkButton({
    required this.status,
    required this.pingMs,
    required this.onTap,
  });

  @override
  Widget build(BuildContext context) {
    final isConn = status == LinkStatus.connected;
    final isBusy = status == LinkStatus.connecting;
    final label = isConn
        ? 'LIVE • ${pingMs ?? "--"}ms'
        : isBusy
            ? 'CONNECTING...'
            : 'CONNECT';

    return InkWell(
      onTap: onTap,
      borderRadius: BorderRadius.circular(7),
      child: Container(
        height: 28,
        padding: const EdgeInsets.symmetric(horizontal: 8),
        decoration: BoxDecoration(
          color: isConn
              ? const Color(0x1416A34A)
              : isBusy
                  ? const Color(0x14D97706)
                  : Colors.white,
          borderRadius: BorderRadius.circular(7),
          border: Border.all(
            color: isConn
                ? const Color(0x6616A34A)
                : isBusy
                    ? const Color(0x73D97706)
                    : const Color(0xFFE2E8F0),
          ),
        ),
        child: Row(
          mainAxisSize: MainAxisSize.min,
          children: [
            Container(
              width: 7,
              height: 7,
              decoration: BoxDecoration(
                shape: BoxShape.circle,
                color: isConn
                    ? const Color(0xFF16A34A)
                    : isBusy
                        ? const Color(0xFFD97706)
                        : const Color(0xFF94A3B8),
              ),
            ),
            const SizedBox(width: 6),
            Text(
              label,
              style: TextStyle(
                fontSize: 10,
                fontWeight: FontWeight.w800,
                color: isConn
                    ? const Color(0xFF15803D)
                    : isBusy
                        ? const Color(0xFFB45309)
                        : const Color(0xFF0F172A),
              ),
            ),
          ],
        ),
      ),
    );
  }
}

class _StatusBadge extends StatelessWidget {
  final Widget child;
  const _StatusBadge({required this.child});

  @override
  Widget build(BuildContext context) {
    return Container(
      height: 28,
      padding: const EdgeInsets.symmetric(horizontal: 9),
      decoration: BoxDecoration(
        color: Colors.white,
        borderRadius: BorderRadius.circular(7),
        border: Border.all(color: const Color(0xFFE2E8F0)),
      ),
      alignment: Alignment.center,
      child: child,
    );
  }
}

class _FilterChipBtn extends StatelessWidget {
  final String label;
  final bool active;
  final VoidCallback onTap;

  const _FilterChipBtn({
    required this.label,
    required this.active,
    required this.onTap,
  });

  @override
  Widget build(BuildContext context) {
    return InkWell(
      onTap: onTap,
      borderRadius: BorderRadius.circular(6),
      child: Container(
        height: 25,
        padding: const EdgeInsets.symmetric(horizontal: 9),
        decoration: BoxDecoration(
          color: active ? const Color(0xFF0F172A) : Colors.white,
          borderRadius: BorderRadius.circular(6),
          border: Border.all(
            color:
                active ? const Color(0xFF0F172A) : const Color(0xFFE2E8F0),
          ),
        ),
        alignment: Alignment.center,
        child: Text(
          label,
          style: TextStyle(
            fontSize: 10,
            fontWeight: FontWeight.w800,
            color: active ? Colors.white : const Color(0xFF64748B),
          ),
        ),
      ),
    );
  }
}

class _VirtualJoystick extends StatefulWidget {
  final String label;
  final double normX;
  final double normY;
  final bool enabled;
  final void Function(double nx, double ny) onChanged;
  final VoidCallback onRelease;

  const _VirtualJoystick({
    required this.label,
    required this.normX,
    required this.normY,
    required this.enabled,
    required this.onChanged,
    required this.onRelease,
  });

  @override
  State<_VirtualJoystick> createState() => _VirtualJoystickState();
}

class _VirtualJoystickState extends State<_VirtualJoystick> {
  static const double _baseSize = 170;
  static const double _knobSize = 56;
  static const double _maxTravel = (_baseSize - _knobSize) / 2;
  int? _activePointerId;

  void _handleLocalPos(Offset localPos) {
    if (!widget.enabled) return;
    double vx = (localPos.dx - _baseSize / 2) / _maxTravel;
    double vy = -((localPos.dy - _baseSize / 2) / _maxTravel);
    double r = math.sqrt(vx * vx + vy * vy);
    if (r > 1.0 && r > 0) {
      vx /= r;
      vy /= r;
      r = 1.0;
    }
    // Disc-to-square mapping so 45-deg corners reach full (-1,-1)..(+1,+1)
    final m = math.max(vx.abs(), vy.abs());
    final sx = m > 1e-6 ? (vx * r / m).clamp(-1.0, 1.0) : 0.0;
    final sy = m > 1e-6 ? (vy * r / m).clamp(-1.0, 1.0) : 0.0;
    widget.onChanged(sx, sy);
  }

  @override
  Widget build(BuildContext context) {
    final sx = widget.normX;
    final sy = widget.normY;
    final rSq = math.sqrt(sx * sx + sy * sy);
    final mSq = math.max(sx.abs(), sy.abs());
    final vx = rSq > 1e-6 ? sx * (mSq / rSq) : 0.0;
    final vy = rSq > 1e-6 ? sy * (mSq / rSq) : 0.0;
    final kx = vx * _maxTravel;
    final ky = -vy * _maxTravel;
    final bool isActive = _activePointerId != null;

    return Column(
      mainAxisSize: MainAxisSize.min,
      children: [
        Listener(
          behavior: HitTestBehavior.opaque,
          onPointerDown: (e) {
            if (!widget.enabled || _activePointerId != null) return;
            setState(() => _activePointerId = e.pointer);
            _handleLocalPos(e.localPosition);
          },
          onPointerMove: (e) {
            if (e.pointer != _activePointerId) return;
            _handleLocalPos(e.localPosition);
          },
          onPointerUp: (e) {
            if (e.pointer != _activePointerId) return;
            setState(() => _activePointerId = null);
            widget.onRelease();
          },
          onPointerCancel: (e) {
            if (e.pointer != _activePointerId) return;
            setState(() => _activePointerId = null);
            widget.onRelease();
          },
          child: SizedBox(
            width: _baseSize,
            height: _baseSize,
            child: Stack(
              alignment: Alignment.center,
              children: [
                Container(
                  width: _baseSize,
                  height: _baseSize,
                  decoration: BoxDecoration(
                    shape: BoxShape.circle,
                    color: const Color(0xFF0F172A),
                    border:
                        Border.all(color: const Color(0xFF1E293B), width: 3),
                    boxShadow: const [
                      BoxShadow(
                        color: Color(0x280F172A),
                        blurRadius: 20,
                        offset: Offset(0, 8),
                      ),
                    ],
                  ),
                  child: CustomPaint(painter: _CrosshairPainter()),
                ),
                Transform.translate(
                  offset: Offset(kx, ky),
                  child: Container(
                    width: _knobSize,
                    height: _knobSize,
                    decoration: BoxDecoration(
                      shape: BoxShape.circle,
                      gradient: const RadialGradient(
                        center: Alignment(-0.3, -0.35),
                        colors: [
                          Color(0xFFFB923C),
                          Color(0xFFF97316),
                          Color(0xFFEA580C),
                        ],
                      ),
                      border:
                          Border.all(color: const Color(0xFFFFF7ED), width: 2),
                      boxShadow: [
                        BoxShadow(
                          color: isActive
                              ? const Color(0x88F97316)
                              : const Color(0x55000000),
                          blurRadius: isActive ? 18 : 12,
                          spreadRadius: isActive ? 4 : 0,
                        ),
                      ],
                    ),
                  ),
                ),
              ],
            ),
          ),
        ),
        const SizedBox(height: 4),
        Container(
          padding: const EdgeInsets.symmetric(horizontal: 7, vertical: 2),
          decoration: BoxDecoration(
            color: Colors.white,
            borderRadius: BorderRadius.circular(6),
            border: Border.all(color: const Color(0xFFE2E8F0)),
          ),
          child: Text(
            widget.label,
            style: const TextStyle(
              fontFamily: 'monospace',
              fontSize: 10,
              fontWeight: FontWeight.w700,
              color: Color(0xFF64748B),
            ),
          ),
        ),
      ],
    );
  }
}

class _CrosshairPainter extends CustomPainter {
  @override
  void paint(Canvas canvas, Size size) {
    final c = Offset(size.width / 2, size.height / 2);
    final ringPaint = Paint()
      ..color = const Color(0x38FFFFFF)
      ..style = PaintingStyle.stroke
      ..strokeWidth = 1;
    canvas.drawCircle(c, 56, ringPaint);
    canvas.drawCircle(c, 22, ringPaint);

    final linePaint = Paint()
      ..color = const Color(0x29FFFFFF)
      ..strokeWidth = 1;
    canvas.drawLine(
        Offset(c.dx - 70, c.dy), Offset(c.dx + 70, c.dy), linePaint);
    canvas.drawLine(
        Offset(c.dx, c.dy - 70), Offset(c.dx, c.dy + 70), linePaint);
  }

  @override
  bool shouldRepaint(covariant CustomPainter oldDelegate) => false;
}

class _DeckBackgroundPainter extends CustomPainter {
  final bool editMode;
  _DeckBackgroundPainter({required this.editMode});

  @override
  void paint(Canvas canvas, Size size) {
    final grid = Paint()
      ..color = editMode ? const Color(0xB8CBD5E1) : const Color(0x6CE2E8F0)
      ..strokeWidth = 1;
    const double step = 26;
    for (double x = 0; x < size.width; x += step) {
      canvas.drawLine(Offset(x, 0), Offset(x, size.height), grid);
    }
    for (double y = 0; y < size.height; y += step) {
      canvas.drawLine(Offset(0, y), Offset(size.width, y), grid);
    }
  }

  @override
  bool shouldRepaint(covariant _DeckBackgroundPainter old) =>
      old.editMode != editMode;
}
