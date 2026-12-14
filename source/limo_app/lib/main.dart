// LIMO-NAV app: see the robot's map, pick an object (or a point), the robot goes there.
import 'dart:async';

import 'package:flutter/foundation.dart';
import 'package:flutter/material.dart';
import 'package:shared_preferences/shared_preferences.dart';

import 'api.dart';
import 'jobs.dart';
import 'map_view.dart';
import 'model.dart';

void main() => runApp(const LimoApp());

class LimoApp extends StatelessWidget {
  const LimoApp({super.key});

  @override
  Widget build(BuildContext context) => MaterialApp(
        title: 'LIMO-NAV',
        debugShowCheckedModeBanner: false,
        theme: ThemeData(colorSchemeSeed: const Color(0xFFE8A317), useMaterial3: true),
        home: const ConnectScreen(),
      );
}

/// Served by the robot itself (`http://ROBOT:8000/app/`): the robot is the page's own address.
String defaultUrl() =>
    kIsWeb && Uri.base.scheme.startsWith('http') ? Uri.base.origin : 'http://limo.local:8000';

class ConnectScreen extends StatefulWidget {
  const ConnectScreen({super.key});

  @override
  State<ConnectScreen> createState() => _ConnectScreenState();
}

class _ConnectScreenState extends State<ConnectScreen> {
  final _url = TextEditingController();
  final _token = TextEditingController();
  String? _error;
  bool _busy = false;

  @override
  void initState() {
    super.initState();
    SharedPreferences.getInstance().then((p) {
      _url.text = p.getString('url') ?? defaultUrl();
      _token.text = p.getString('token') ?? '';
      // a link such as http://ROBOT:8000/app/?token=... (e.g. from a QR code) connects straight away
      final linked = kIsWeb ? Uri.base.queryParameters['token'] : null;
      if (linked != null) {
        _url.text = defaultUrl();
        _token.text = linked;
      }
      if (_token.text.isNotEmpty || linked != null) _connect();
    });
  }

  Future<void> _connect() async {
    setState(() {
      _busy = true;
      _error = null;
    });
    final api = LimoApi(Uri.parse(_url.text.trim()), _token.text.trim());
    try {
      final health = await api.health();
      await api.call('info'); // checks the token
      final p = await SharedPreferences.getInstance();
      await p.setString('url', _url.text.trim());
      await p.setString('token', _token.text.trim());
      if (!mounted) return;
      Navigator.of(context).pushReplacement(
          MaterialPageRoute(builder: (_) => HomeScreen(api: api, name: '${health['name'] ?? 'LIMO'}')));
    } on ApiError catch (e) {
      setState(() => _error = e.status == 401 ? 'Wrong token' : e.message);
    } catch (e) {
      setState(() => _error = 'Cannot reach the robot: $e');
    } finally {
      if (mounted) setState(() => _busy = false);
    }
  }

  @override
  Widget build(BuildContext context) => Scaffold(
        body: Center(
          child: ConstrainedBox(
            constraints: const BoxConstraints(maxWidth: 420),
            child: Padding(
              padding: const EdgeInsets.all(24),
              child: Column(mainAxisSize: MainAxisSize.min, crossAxisAlignment: CrossAxisAlignment.stretch, children: [
                Text('LIMO-NAV', style: Theme.of(context).textTheme.headlineMedium, textAlign: TextAlign.center),
                const SizedBox(height: 24),
                TextField(controller: _url, decoration: const InputDecoration(labelText: 'Robot address')),
                TextField(
                  controller: _token,
                  obscureText: true,
                  decoration: const InputDecoration(labelText: 'Token'),
                  onSubmitted: (_) => _connect(),
                ),
                const SizedBox(height: 16),
                FilledButton(onPressed: _busy ? null : _connect, child: Text(_busy ? 'Connecting…' : 'Connect')),
                if (_error != null)
                  Padding(
                    padding: const EdgeInsets.only(top: 12),
                    child: Text(_error!, style: TextStyle(color: Theme.of(context).colorScheme.error)),
                  ),
              ]),
            ),
          ),
        ),
      );
}

class HomeScreen extends StatefulWidget {
  const HomeScreen({super.key, required this.api, required this.name});
  final LimoApi api;
  final String name;

  @override
  State<HomeScreen> createState() => _HomeScreenState();
}

class _HomeScreenState extends State<HomeScreen> {
  final _status = Status();
  final _find = TextEditingController();
  MapGrid? _grid;
  List<Wall> _walls = [];
  List<MapObject> _objects = [];
  RobotPose? _pose;
  MapObject? _selected;
  (double, double)? _point;
  bool _online = true;
  bool _canStart = false; // the robot has the job "robot" (the whole stack for the app)
  final _map = TextEditingController(text: 'test_area');
  Timer? _fast, _slow;
  // polls monitor every second: the jobs' log for the Tests page, and the connector's watchdog
  // signal that a client is watching (without it a running task is halted and the e-stop goes on)
  late final JobsFeed _feed = JobsFeed(widget.api);

  LimoApi get api => widget.api;

  @override
  void initState() {
    super.initState();
    _feed.start();
    // a link with ?page=tests (e.g. the Tests page bookmarked on a laptop) opens it straight away
    if (kIsWeb && Uri.base.queryParameters['page'] == 'tests') {
      WidgetsBinding.instance.addPostFrameCallback((_) => _openTests());
    }
    _pollFast();
    _pollSlow();
    _fast = Timer.periodic(const Duration(seconds: 1), (_) => _pollFast());
    _slow = Timer.periodic(const Duration(seconds: 3), (_) => _pollSlow());
  }

  @override
  void dispose() {
    _fast?.cancel();
    _slow?.cancel();
    _feed.dispose();
    api.close();
    super.dispose();
  }

  void _openTests() =>
      Navigator.of(context).push(MaterialPageRoute(builder: (_) => TestsScreen(feed: _feed)));

  /// A readonly call; null when that part of the stack is not running.
  Future<dynamic> _get(String name, [Map<String, dynamic> args = const {}]) async {
    try {
      return await api.call(name, args);
    } on ApiError catch (e) {
      if (e.notRunning) return null;
      rethrow;
    }
  }

  Future<void> _pollFast() async {
    try {
      final results = await Future.wait([_get('info'), _get('pose'), _get('mission'), _get('localization')]);
      final info = results[0] as Map?, mission = results[2] as Map?, loc = results[3] as Map?;
      if (!mounted) return;
      setState(() {
        _online = true;
        _status.estop = info?['estop'] == true;
        _pose = RobotPose.fromJson(results[1]);
        _status.mission = mission?['state'] as String?;
        _status.result = mission?['result'] as Map?;
        final heard = mission?['heard'];
        _status.heard = heard is Map ? '${heard['text'] ?? ''}' : null;
        _status.localization = loc?['state'] as String?;
        _status.locText = '${loc?['text'] ?? ''}';
      });
    } catch (_) {
      if (mounted) setState(() => _online = false);
    }
  }

  Future<void> _pollSlow() async {
    try {
      _canStart = _feed.jobs.any((j) => j.name == 'robot');
      final results = await Future.wait([
        _get('map', {'since': _grid?.version ?? 0}),
        _get('walls'),
        _get('objects'),
      ]);
      if (!mounted) return;
      setState(() {
        final m = results[0] as Map?;
        if (m != null && m['unchanged'] != true) _grid = MapGrid.fromJson(m);
        final w = results[1] as Map?;
        _walls = [
          for (final s in (w?['walls'] as List? ?? const []))
            Wall((s[0] as num).toDouble(), (s[1] as num).toDouble(), (s[2] as num).toDouble(), (s[3] as num).toDouble())
        ];
        final o = results[2] as Map?;
        _objects = [for (final j in (o?['objects'] as List? ?? const [])) MapObject.fromJson(j as Map)];
        if (_selected != null) {
          _selected = _objects.where((x) => x.id == _selected!.id).firstOrNull;
        }
      });
    } catch (_) {
      if (mounted) setState(() => _online = false);
    }
  }

  Future<void> _act(String name, Map<String, dynamic> args, String done) async {
    try {
      await api.call(name, args);
      _toast(done);
      _pollFast();
    } on ApiError catch (e) {
      _toast(e.message);
    } catch (e) {
      _toast('Robot not reachable: $e');
    }
  }

  void _toast(String text) =>
      ScaffoldMessenger.of(context).showSnackBar(SnackBar(content: Text(text), duration: const Duration(seconds: 3)));

  void _goSelected() {
    if (_selected != null) {
      _act('goto', {'object_id': _selected!.id}, 'Going to the ${_selected!.cls}');
    } else if (_point != null) {
      _act('goto_point', {'x': _point!.$1, 'y': _point!.$2}, 'Going to the point');
    }
  }

  void _findTyped() {
    final t = _find.text.trim();
    if (t.isEmpty) return;
    // "find the red chair" goes through the same parser as speech; a bare class name starts a search
    if (t.contains(' ')) {
      _act('say', {'text': t}, 'Sent "$t"');
    } else {
      _act('find', {'target': t}, 'Looking for $t');
    }
    _find.clear();
  }

  /// Record an approach for LightNav-0 training (job collect): the robot drives to the typed object
  /// and saves camera frames and positions on the way.
  void _record() {
    final t = _find.text.trim().toLowerCase();
    if (t.isEmpty) {
      _toast('Type the object to record an approach to (e.g. chair)');
      return;
    }
    _act('run', {'name': 'collect', 'params': 'target=${t.replaceAll(RegExp(r'\s+'), '_')}'},
        'Recording an approach to the $t');
    _find.clear();
  }

  bool get _canRecord => _feed.jobs.any((j) => j.name == 'collect');
  bool get _recording => _feed.running('collect');

  bool get _busy => _status.mission != null && !const {'IDLE', 'ARRIVED', 'FAILED'}.contains(_status.mission);

  @override
  Widget build(BuildContext context) {
    final scheme = Theme.of(context).colorScheme;
    return Scaffold(
      appBar: AppBar(
        title: Text(widget.name),
        actions: [
          _chip(_online ? 'online' : 'offline', _online ? Colors.green : Colors.red),
          _chip(_locLabel(), _locColor(), tooltip: _status.locText),
          _chip(_status.mission ?? 'no mission', _busy ? Colors.blue : Colors.grey),
          IconButton(
            tooltip: 'Tests and jobs',
            icon: const Icon(Icons.science_outlined),
            onPressed: _openTests,
          ),
          if (_busy)
            IconButton(
              tooltip: 'Cancel mission',
              icon: const Icon(Icons.cancel_outlined),
              onPressed: () => _act('cancel', {}, 'Mission cancelled'),
            ),
          const SizedBox(width: 8),
        ],
      ),
      body: Stack(children: [
        Positioned.fill(
          child: MapView(
            grid: _grid,
            walls: _walls,
            objects: _objects,
            pose: _pose,
            selected: _selected?.id,
            goal: _selected == null ? _point : null,
            bottomInset: 170,
            onObject: (o) => setState(() {
              _selected = o;
              if (o != null) _point = null;
            }),
            onPoint: (x, y) => setState(() {
              _selected = null;
              _point = (x, y);
            }),
          ),
        ),
        if (_grid == null && _walls.isEmpty)
          const Center(child: Text('No map yet: start mapping or localization on the robot')),
        Positioned(left: 12, right: 12, bottom: 12, child: _panel(scheme)),
        Positioned(top: 12, right: 12, child: _stopButton()),
      ]),
    );
  }

  Widget _stopButton() => _status.estop
      ? FloatingActionButton.extended(
          heroTag: 'release',
          backgroundColor: Colors.grey.shade800,
          foregroundColor: Colors.white,
          onPressed: () => _act('estop', {'on': false}, 'E-stop released'),
          label: const Text('Release e-stop'),
          icon: const Icon(Icons.lock_open),
        )
      : FloatingActionButton.large(
          heroTag: 'stop',
          backgroundColor: const Color(0xFFD00000),
          foregroundColor: Colors.white,
          onPressed: () => _act('estop', {'on': true}, 'STOPPED'),
          child: const Text('STOP', style: TextStyle(fontWeight: FontWeight.bold, fontSize: 20)),
        );

  /// No mission node answers: offer to start the whole stack on a saved map.
  Widget _startRow() => Row(children: [
        const Expanded(child: Text('The robot stack is not running.')),
        SizedBox(
          width: 140,
          child: TextField(
            controller: _map,
            decoration: const InputDecoration(isDense: true, labelText: 'map'),
          ),
        ),
        const SizedBox(width: 8),
        FilledButton(
          onPressed: () => _act('run', {'name': 'robot', 'params': 'map=${_map.text.trim()}'},
              'Starting on map ${_map.text.trim()}: localizing…'),
          child: const Text('Start'),
        ),
      ]);

  Widget _panel(ColorScheme scheme) {
    final target = _selected != null
        ? '${_selected!.cls} (${_selected!.id})'
        : _point != null
            ? 'point (${_point!.$1.toStringAsFixed(2)}, ${_point!.$2.toStringAsFixed(2)})'
            : null;
    final result = _status.result;
    return Card(
      elevation: 4,
      child: Padding(
        padding: const EdgeInsets.all(12),
        child: Column(mainAxisSize: MainAxisSize.min, crossAxisAlignment: CrossAxisAlignment.stretch, children: [
          if (_status.mission == null && _canStart) ...[_startRow(), const Divider()],
          if (_objects.isNotEmpty)
            SizedBox(
              height: 40,
              child: ListView(scrollDirection: Axis.horizontal, children: [
                for (final o in _objects)
                  Padding(
                    padding: const EdgeInsets.only(right: 6),
                    child: ChoiceChip(
                      avatar: CircleAvatar(backgroundColor: classColor(o.cls), radius: 6),
                      label: Text(o.cls),
                      selected: _selected?.id == o.id,
                      onSelected: (on) => setState(() {
                        _selected = on ? o : null;
                        _point = null;
                      }),
                    ),
                  ),
              ]),
            ),
          const SizedBox(height: 8),
          Row(children: [
            Expanded(
              child: Text(
                target == null ? 'Tap an object on the map (or long-press a spot)' : 'Selected: $target',
                overflow: TextOverflow.ellipsis,
              ),
            ),
            FilledButton.icon(
              onPressed: target == null || _status.estop || _busy ? null : _goSelected,
              icon: const Icon(Icons.navigation),
              label: const Text('Go'),
            ),
          ]),
          const SizedBox(height: 8),
          Row(children: [
            Expanded(
              child: TextField(
                controller: _find,
                decoration: const InputDecoration(
                  isDense: true,
                  hintText: 'Find or record… (chair, "find the bottle")',
                  border: OutlineInputBorder(),
                ),
                onSubmitted: (_) => _findTyped(),
              ),
            ),
            const SizedBox(width: 8),
            OutlinedButton(onPressed: _status.estop || _busy ? null : _findTyped, child: const Text('Find')),
            if (_canRecord) ...[
              const SizedBox(width: 8),
              _recording
                  ? OutlinedButton.icon(
                      onPressed: () => _act('halt', {'name': 'collect'}, 'Recording stopped'),
                      icon: const Icon(Icons.stop, color: Colors.red),
                      label: const Text('Stop rec'),
                    )
                  : OutlinedButton.icon(
                      onPressed: _status.estop || _busy ? null : _record,
                      icon: const Icon(Icons.fiber_manual_record, color: Colors.red),
                      label: const Text('Record'),
                    ),
            ],
          ]),
          if (result != null || _status.heard != null)
            Padding(
              padding: const EdgeInsets.only(top: 6),
              child: Text(
                [
                  if (result != null) 'Last mission: ${result['target']} → ${result['result']}',
                  if (_status.heard != null && _status.heard!.isNotEmpty) 'Heard: "${_status.heard}"',
                ].join('   '),
                style: Theme.of(context).textTheme.bodySmall,
              ),
            ),
        ]),
      ),
    );
  }

  String _locLabel() => switch (_status.localization) {
        null => 'no localization',
        'localized' => 'localized',
        'turning' => 'looking around',
        final s => s,
      };

  Color _locColor() => switch (_status.localization) {
        'localized' => Colors.green,
        'lost' || 'ambiguous' => Colors.orange,
        null => Colors.grey,
        _ => Colors.blue,
      };

  Widget _chip(String text, Color colour, {String? tooltip}) {
    final chip = Padding(
      padding: const EdgeInsets.symmetric(horizontal: 3),
      child: Chip(
        visualDensity: VisualDensity.compact,
        avatar: CircleAvatar(backgroundColor: colour, radius: 5),
        label: Text(text, style: const TextStyle(fontSize: 12)),
      ),
    );
    return tooltip == null || tooltip.isEmpty ? chip : Tooltip(message: tooltip, child: chip);
  }
}
