// LIMO-NAV app: see the robot's map, pick an object (or a point), the robot goes there.
import 'dart:async';
import 'dart:math' as math;

import 'package:flutter/foundation.dart';
import 'package:flutter/material.dart';
import 'package:shared_preferences/shared_preferences.dart';

import 'api.dart';
import 'camera_view.dart';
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

enum Task { map, find, go }

class HomeScreen extends StatefulWidget {
  const HomeScreen({super.key, required this.api, required this.name});
  final LimoApi api;
  final String name;

  @override
  State<HomeScreen> createState() => _HomeScreenState();
}

class _HomeScreenState extends State<HomeScreen> {
  final _status = Status();
  final _findText = TextEditingController();
  final _mapName = TextEditingController(text: 'room');
  MapGrid? _grid;
  List<Wall> _walls = [];
  List<MapObject> _objects = [];
  List<(double, double)> _scan = [];
  List<Map> _maps = [];
  RobotPose? _pose;
  MapObject? _selected;
  (double, double)? _point;
  bool _online = true;
  bool _record = false; // Find also records the drive as LightNav-0 training data (job collect)
  String? _target; // the class the last find looks for (drawn thicker on the camera)
  String? _usingMap; // the map the robot stack was started on from here
  Task _task = Task.find;
  bool _bigCamera = false;
  Timer? _fast, _slow;
  // polls monitor every second: the jobs' states and log, and the connector's watchdog signal that a
  // client is watching (without it a running task is halted and the e-stop goes on)
  late final JobsFeed _feed = JobsFeed(widget.api);

  LimoApi get api => widget.api;

  @override
  void initState() {
    super.initState();
    _feed.start();
    _feed.addListener(_onFeed);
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
    _feed.removeListener(_onFeed);
    _feed.dispose();
    api.close();
    super.dispose();
  }

  bool _firstFeed = true;
  void _onFeed() {
    if (!mounted) return;
    // open on the task that fits what runs: mapping -> Map; nothing at all -> Map
    if (_firstFeed && _feed.jobs.isNotEmpty) {
      _firstFeed = false;
      if (_feed.running('mapping') || !_feed.running('robot')) _task = Task.map;
    }
    setState(() {});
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
      final results = await Future.wait([_get('info'), _get('live', {'step': 2}), _get('mission'), _get('localization')]);
      final info = results[0] as Map?, live = results[1] as Map?, mission = results[2] as Map?, loc = results[3] as Map?;
      if (!mounted) return;
      setState(() {
        _online = true;
        _status.estop = info?['estop'] == true;
        _pose = RobotPose.fromJson(live?['pose']);
        _scan = scanInMap(live?['scan'] as Map?);
        final objs = live?['objects'];
        _objects = [for (final j in (objs as List? ?? const [])) MapObject.fromJson(j as Map)];
        if (_selected != null) _selected = _objects.where((x) => x.id == _selected!.id).firstOrNull;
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
      final results = await Future.wait([_get('map', {'since': _grid?.version ?? 0}), _get('walls'), _get('maps')]);
      if (!mounted) return;
      setState(() {
        final m = results[0] as Map?;
        if (m != null && m['unchanged'] != true) _grid = MapGrid.fromJson(m);
        if (m == null) _grid = null;
        final w = results[1] as Map?;
        _walls = [
          for (final s in (w?['walls'] as List? ?? const []))
            Wall((s[0] as num).toDouble(), (s[1] as num).toDouble(), (s[2] as num).toDouble(), (s[3] as num).toDouble())
        ];
        _maps = [for (final x in ((results[2] as Map?)?['maps'] as List? ?? const [])) x as Map];
      });
    } catch (_) {
      if (mounted) setState(() => _online = false);
    }
  }

  /// A call that changes something; a toast with done (or the error). True when it went through.
  Future<bool> _act(String name, Map<String, dynamic> args, String? done) async {
    try {
      await api.call(name, args);
      if (done != null) _toast(done);
      _pollFast();
      return true;
    } on ApiError catch (e) {
      _toast(e.message);
    } catch (e) {
      _toast('Robot not reachable: $e');
    }
    return false;
  }

  void _toast(String text) {
    if (!mounted) return;
    ScaffoldMessenger.of(context)
      ..hideCurrentSnackBar()
      ..showSnackBar(SnackBar(content: Text(text), duration: const Duration(seconds: 4)));
  }

  /// Wait (up to timeout) until job is in one of states; its state then, or null on timeout.
  Future<String?> _waitJob(String job, bool Function(String state) ok, {int seconds = 60}) async {
    for (var i = 0; i < seconds * 2; i++) {
      final s = _feed.stateOf(job);
      if (ok(s)) return s;
      await Future<void>.delayed(const Duration(milliseconds: 500));
    }
    return null;
  }

  static String _param(String text) => text.trim().replaceAll(RegExp(r'[^A-Za-z0-9_.-]+'), '_');

  // ------------------------------------------------------------------ tasks

  Future<void> _startMapping() async {
    if (_feed.running('robot')) {
      _toast('Stopping the robot stack first…');
      await _act('halt', {'name': 'robot'}, null);
      // safety comes back by itself once the robot stack has ended; mapping needs it
      if (await _waitJob('safety', (s) => s == 'running', seconds: 40) == null) {
        _toast('The safety layer did not come back: see the Tests page log');
        return;
      }
    }
    if (await _act('run', {'name': 'mapping'}, 'Mapping: drive around, or press Explore')) {
      setState(() => _usingMap = null);
    }
  }

  Future<bool> _saveMap() async {
    final name = _param(_mapName.text);
    if (name.isEmpty) {
      _toast('Give the map a name');
      return false;
    }
    if (!await _act('run', {'name': 'save_map', 'params': 'map=$name'}, 'Saving the map as $name…')) return false;
    final end = await _waitJob('save_map', (s) => s == 'done' || s.startsWith('failed') || s == 'stopped', seconds: 90);
    if (end == 'done') {
      _toast('Map $name saved');
      _pollSlow();
      return true;
    }
    _toast('Saving failed ($end): see the Tests page log');
    return false;
  }

  Future<void> _useMap(String name) async {
    if (await _act('run', {'name': 'robot', 'params': 'map=${_param(name)}'}, 'Starting on map $name: finding where it is…')) {
      setState(() {
        _usingMap = name;
        _task = Task.find;
      });
    }
  }

  Future<void> _find(String text) async {
    final t = text.trim();
    if (t.isEmpty) return;
    if (_record) {
      try {
        final cls = (await api.call('target', {'text': t}) as Map)['class'] as String;
        if (await _act('run', {'name': 'collect', 'params': 'target=${_param(cls)}'},
            'Going to the $cls and recording the way')) {
          setState(() => _target = cls);
        }
      } on ApiError catch (e) {
        _toast(e.message);
      }
    } else {
      try {
        final r = await api.call('find', {'target': t}) as Map;
        setState(() => _target = '${r['sent']}');
        _toast('Looking for the ${r['sent']}');
        _pollFast();
      } on ApiError catch (e) {
        _toast(e.message);
      } catch (e) {
        _toast('Robot not reachable: $e');
      }
    }
    _findText.clear();
  }

  void _goSelected() {
    if (_selected != null) {
      _target = _selected!.cls;
      _act('goto', {'object_id': _selected!.id}, 'Going to the ${_selected!.cls}');
    } else if (_point != null) {
      _act('goto_point', {'x': _point!.$1, 'y': _point!.$2}, 'Going to the point');
    }
  }

  void _cancel() {
    if (_feed.running('collect')) _act('halt', {'name': 'collect'}, null);
    _act('cancel', {}, 'Cancelled: the robot stops');
  }

  // ------------------------------------------------------------------ what is going on

  bool get _busy => _status.mission != null && !const {'IDLE', 'ARRIVED', 'FAILED'}.contains(_status.mission);
  bool get _stackUp => _status.mission != null;
  bool get _localized => _status.localization == 'localized';

  /// The last message of mission_control in the jobs' log (e.g. why it failed).
  String? _missionSays() {
    for (final l in _feed.lines.reversed) {
      final i = l.indexOf('[mission_control]: ');
      if (i >= 0) return l.substring(i + 19);
    }
    return null;
  }

  /// The running mission's target, from its log line `target "chair", start pose …` (any client
  /// may have started it: the app, a spoken command, the Tests page).
  String? _missionTarget() {
    final re = RegExp(r'\[mission_control\]: target "([^"]+)"');
    for (final l in _feed.lines.reversed) {
      final m = re.firstMatch(l);
      if (m != null) return m.group(1);
    }
    return null;
  }

  String _doing() {
    final t = _missionTarget() ?? _target ?? (_status.result?['target'] as String?) ?? 'object';
    if (_status.estop) return 'E-stop is on: nothing moves. Release it (top right) to drive again.';
    if (_feed.running('save_map')) return 'Saving the map…';
    if (_feed.running('explore')) return 'Exploring by itself to map the room…';
    if (_feed.running('mapping')) {
      return 'Mapping: drive around (gamepad, hold the deadman) or press Explore. Save the map when the room is complete.';
    }
    final m = _status.mission;
    if (m == null) {
      if (_feed.running('robot')) return 'Starting the robot on map ${_usingMap ?? ''}…';
      return 'Nothing running. Map a new room, or use a saved map (Map).';
    }
    if (!_localized && !_busy) {
      return 'Finding where it is on the map: ${_status.locText.isEmpty ? (_status.localization ?? '') : _status.locText}';
    }
    return switch (m) {
      'IDLE' => 'Ready. Find an object, or pick one on the map and press Go.',
      'COMMAND' => 'Starting: $t',
      'DRIVE' => 'Driving to the $t',
      'CHECK' => 'Checking with the camera that the $t is still there',
      'SEARCH' => 'Searching for the $t (the detector is more sensitive to it now)',
      'LOCALIZE' => 'Saw the $t: working out where it is',
      'RETURN' || 'ALERT' || 'GUIDE' => 'Guiding to the $t',
      'APPROACH' => 'Getting close to the $t',
      'ARRIVED' => 'Arrived at the $t',
      'FAILED' => 'Did not make it: ${_missionSays()?.replaceFirst('mission failed: ', '') ?? 'see the log'}',
      _ => m,
    };
  }

  // ------------------------------------------------------------------ layout

  @override
  Widget build(BuildContext context) {
    return Scaffold(
      appBar: AppBar(
        title: Text(widget.name),
        actions: [
          _chip(_online ? 'online' : 'offline', _online ? Colors.green : Colors.red),
          _chip(_locLabel(), _locColor(), tooltip: _status.locText),
          if (_status.mission != null) _chip(_status.mission!, _busy ? Colors.blue : Colors.grey),
          IconButton(tooltip: 'Tests, jobs and logs', icon: const Icon(Icons.science_outlined), onPressed: _openTests),
          const SizedBox(width: 8),
        ],
      ),
      body: LayoutBuilder(builder: (context, box) {
        final wide = box.maxWidth >= 900;
        final map = MapView(
          grid: _grid,
          walls: _walls,
          objects: _objects,
          pose: _pose,
          scan: _scan,
          selected: _selected?.id,
          goal: _selected == null ? _point : null,
          bottomInset: wide ? 0 : 330,
          onObject: (o) => setState(() {
            _selected = o;
            if (o != null) {
              _point = null;
              _task = Task.go;
            }
          }),
          onPoint: (x, y) => setState(() {
            _selected = null;
            _point = (x, y);
            _task = Task.go;
          }),
        );
        final noMap = _grid == null && _walls.isEmpty
            ? const Center(
                child: Card(
                  child: Padding(
                    padding: EdgeInsets.all(12),
                    child: Text('No map yet: map a new room, or use a saved map (Map)'),
                  ),
                ),
              )
            : null;
        if (wide) {
          return Row(crossAxisAlignment: CrossAxisAlignment.stretch, children: [
            Expanded(
              child: Stack(children: [
                Positioned.fill(child: map),
                ?noMap,
                Positioned(top: 12, right: 12, child: _stopButton()),
              ]),
            ),
            SizedBox(
              width: 400,
              child: Material(
                elevation: 2,
                child: ListView(padding: const EdgeInsets.all(12), children: [
                  CameraView(api: api, target: _busy ? (_missionTarget() ?? _target) : null),
                  const SizedBox(height: 12),
                  _statusLine(),
                  const SizedBox(height: 12),
                  _taskCard(),
                ]),
              ),
            ),
          ]);
        }
        return Stack(children: [
          Positioned.fill(child: map),
          ?noMap,
          Positioned(top: 12, right: 12, child: _stopButton()),
          Positioned(
            top: 100,
            right: 12,
            width: _bigCamera ? math.min(box.maxWidth - 24, 420) : 170,
            child: GestureDetector(
              onTap: () => setState(() => _bigCamera = !_bigCamera),
              child: Card(
                elevation: 4,
                child: Padding(
                  padding: const EdgeInsets.all(4),
                  child: CameraView(api: api, target: _busy ? (_missionTarget() ?? _target) : null),
                ),
              ),
            ),
          ),
          Positioned(
            left: 8,
            right: 8,
            bottom: 8,
            child: ConstrainedBox(
              constraints: BoxConstraints(maxHeight: box.maxHeight * 0.55),
              child: Card(
                elevation: 4,
                child: SingleChildScrollView(
                  padding: const EdgeInsets.all(10),
                  child: Column(mainAxisSize: MainAxisSize.min, crossAxisAlignment: CrossAxisAlignment.stretch, children: [
                    _statusLine(),
                    const SizedBox(height: 8),
                    _taskBody(),
                  ]),
                ),
              ),
            ),
          ),
        ]);
      }),
    );
  }

  Widget _statusLine() {
    final colour = _status.estop
        ? Colors.red
        : _status.mission == 'FAILED'
            ? Colors.orange
            : _busy || _feed.running('mapping')
                ? Colors.blue
                : Colors.green;
    final says = _busy ? _missionSays() : null;
    return Container(
      padding: const EdgeInsets.all(10),
      decoration: BoxDecoration(
        color: colour.withValues(alpha: 0.10),
        border: Border(left: BorderSide(color: colour, width: 4)),
        borderRadius: BorderRadius.circular(6),
      ),
      child: Column(crossAxisAlignment: CrossAxisAlignment.start, children: [
        Row(children: [
          Expanded(child: Text(_doing(), style: const TextStyle(fontWeight: FontWeight.w600))),
          if (_busy || _feed.running('collect'))
            TextButton.icon(onPressed: _cancel, icon: const Icon(Icons.cancel_outlined), label: const Text('Cancel')),
        ]),
        if (says != null) Text(says, style: Theme.of(context).textTheme.bodySmall, maxLines: 2, overflow: TextOverflow.ellipsis),
      ]),
    );
  }

  Widget _taskCard() => Card(
        elevation: 0,
        shape: RoundedRectangleBorder(
            side: BorderSide(color: Theme.of(context).colorScheme.outlineVariant), borderRadius: BorderRadius.circular(8)),
        child: Padding(padding: const EdgeInsets.all(10), child: _taskBody()),
      );

  Widget _taskBody() => Column(crossAxisAlignment: CrossAxisAlignment.stretch, mainAxisSize: MainAxisSize.min, children: [
        SegmentedButton<Task>(
          segments: const [
            ButtonSegment(value: Task.map, icon: Icon(Icons.map_outlined), label: Text('Map')),
            ButtonSegment(value: Task.find, icon: Icon(Icons.search), label: Text('Find')),
            ButtonSegment(value: Task.go, icon: Icon(Icons.navigation_outlined), label: Text('Go')),
          ],
          selected: {_task},
          onSelectionChanged: (s) => setState(() => _task = s.first),
        ),
        const SizedBox(height: 10),
        switch (_task) {
          Task.map => _mapTask(),
          Task.find => _findTask(),
          Task.go => _goTask(),
        },
      ]);

  Widget _hint(String text) => Padding(
        padding: const EdgeInsets.only(top: 6),
        child: Text(text, style: Theme.of(context).textTheme.bodySmall),
      );

  Widget _mapTask() {
    final mapping = _feed.running('mapping');
    if (mapping) {
      final exploring = _feed.running('explore');
      final saving = _feed.running('save_map');
      return Column(crossAxisAlignment: CrossAxisAlignment.stretch, mainAxisSize: MainAxisSize.min, children: [
        exploring
            ? OutlinedButton.icon(
                onPressed: () => _act('halt', {'name': 'explore'}, 'Exploring stopped'),
                icon: const Icon(Icons.stop),
                label: const Text('Stop exploring'))
            : FilledButton.tonalIcon(
                onPressed: _status.estop ? null : () => _act('run', {'name': 'explore', 'params': 'mode=fast'}, 'Exploring by itself'),
                icon: const Icon(Icons.explore_outlined),
                label: const Text('Explore by itself')),
        const SizedBox(height: 8),
        Row(children: [
          Expanded(
            child: TextField(
              controller: _mapName,
              decoration: const InputDecoration(isDense: true, labelText: 'Map name', border: OutlineInputBorder()),
            ),
          ),
          const SizedBox(width: 8),
          OutlinedButton(onPressed: saving ? null : _saveMap, child: const Text('Save')),
        ]),
        const SizedBox(height: 8),
        FilledButton.icon(
          onPressed: saving
              ? null
              : () async {
                  if (await _saveMap()) await _useMap(_param(_mapName.text));
                },
          icon: const Icon(Icons.check),
          label: const Text('Done: save and use this map'),
        ),
        _hint('The map grows as the LiDAR (red dots) sees the room. Objects it recognises are put on the map too.'),
      ]);
    }
    return Column(crossAxisAlignment: CrossAxisAlignment.stretch, mainAxisSize: MainAxisSize.min, children: [
      if (_maps.isEmpty) _hint('No saved maps yet.'),
      for (final m in _maps)
        ListTile(
          dense: true,
          contentPadding: EdgeInsets.zero,
          leading: Icon(m['name'] == _usingMap && _stackUp ? Icons.radio_button_checked : Icons.map_outlined),
          title: Text('${m['name']}'),
          subtitle: Text('${m['objects']} objects · saved ${_ago(m['saved'] as num)}'),
          trailing: FilledButton.tonal(onPressed: () => _useMap('${m['name']}'), child: const Text('Use')),
        ),
      const Divider(),
      Row(children: [
        Expanded(
          child: TextField(
            controller: _mapName,
            decoration: const InputDecoration(isDense: true, labelText: 'New map name', border: OutlineInputBorder()),
          ),
        ),
        const SizedBox(width: 8),
        FilledButton.icon(
          onPressed: _status.estop ? null : _startMapping,
          icon: const Icon(Icons.add_location_alt_outlined),
          label: const Text('Map a new room'),
        ),
      ]),
      _hint('A new room: map it once (drive around or Explore), save it, then use it. The robot then finds '
          'where it is on that map by itself.'),
    ]);
  }

  static String _ago(num unix) {
    final d = DateTime.now().difference(DateTime.fromMillisecondsSinceEpoch((unix * 1000).round()));
    if (d.inMinutes < 1) return 'just now';
    if (d.inHours < 1) return '${d.inMinutes} min ago';
    if (d.inDays < 1) return '${d.inHours} h ago';
    return '${d.inDays} days ago';
  }

  Widget _findTask() {
    final ready = _stackUp && !_busy && !_status.estop;
    final counts = <String, int>{};
    for (final o in _objects) {
      counts[o.cls] = (counts[o.cls] ?? 0) + 1;
    }
    return Column(crossAxisAlignment: CrossAxisAlignment.stretch, mainAxisSize: MainAxisSize.min, children: [
      Row(children: [
        Expanded(
          child: TextField(
            controller: _findText,
            enabled: ready,
            decoration: const InputDecoration(
                isDense: true, hintText: 'What to find? chair, bottle, the black box…', border: OutlineInputBorder()),
            onSubmitted: _find,
          ),
        ),
        const SizedBox(width: 8),
        FilledButton.icon(
          onPressed: ready ? () => _find(_findText.text) : null,
          icon: Icon(_record ? Icons.fiber_manual_record : Icons.search),
          label: Text(_record ? 'Find + record' : 'Find'),
        ),
      ]),
      if (counts.isNotEmpty) ...[
        const SizedBox(height: 8),
        Wrap(spacing: 6, runSpacing: 6, children: [
          for (final e in counts.entries)
            ActionChip(
              avatar: CircleAvatar(backgroundColor: classColor(e.key), radius: 6),
              label: Text(e.value > 1 ? '${e.key} ×${e.value}' : e.key),
              onPressed: ready ? () => _find(e.key) : null,
            ),
        ]),
      ],
      if (_feed.jobs.any((j) => j.name == 'collect'))
        SwitchListTile(
          dense: true,
          contentPadding: EdgeInsets.zero,
          value: _record,
          onChanged: (v) => setState(() => _record = v),
          title: const Text('Record the drive (camera + positions) as training data'),
        ),
      _hint(!_stackUp
          ? 'Start the robot on a map first (Map).'
          : 'It first goes to the ones it has seen before and checks them with the camera. If none is there, '
              'it searches the map for it, with the detector more sensitive to that object.'),
    ]);
  }

  Widget _goTask() {
    final target = _selected != null
        ? '${_selected!.cls} (${_selected!.id})'
        : _point != null
            ? 'the spot (${_point!.$1.toStringAsFixed(2)}, ${_point!.$2.toStringAsFixed(2)})'
            : null;
    final ready = _stackUp && !_busy && !_status.estop && target != null;
    return Column(crossAxisAlignment: CrossAxisAlignment.stretch, mainAxisSize: MainAxisSize.min, children: [
      if (_objects.isNotEmpty)
        Wrap(spacing: 6, runSpacing: 6, children: [
          for (final o in _objects)
            ChoiceChip(
              avatar: CircleAvatar(backgroundColor: classColor(o.cls), radius: 6),
              label: Text(o.id),
              selected: _selected?.id == o.id,
              onSelected: (on) => setState(() {
                _selected = on ? o : null;
                _point = null;
              }),
            ),
        ]),
      const SizedBox(height: 8),
      Row(children: [
        Expanded(child: Text(target == null ? 'Tap an object on the map, or long-press a spot' : 'Go to $target')),
        FilledButton.icon(onPressed: ready ? _goSelected : null, icon: const Icon(Icons.navigation), label: const Text('Go')),
      ]),
      _hint(!_stackUp
          ? 'Start the robot on a map first (Map).'
          : 'It drives next to it, as close as is safe, facing it.'),
    ]);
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

  String _locLabel() => switch (_status.localization) {
        null when _feed.running('mapping') => 'mapping',
        null => 'no localization',
        'localized' => 'localized',
        'turning' => 'looking around',
        final s => s,
      };

  Color _locColor() => switch (_status.localization) {
        null when _feed.running('mapping') => Colors.blue,
        'localized' => Colors.green,
        'lost' || 'ambiguous' => Colors.orange,
        null => Colors.grey,
        _ => Colors.blue,
      };

  Widget _chip(String text, Color colour, {String? tooltip}) {
    // a phone: only the coloured dot (the text in the tooltip), so the title still fits
    final narrow = MediaQuery.sizeOf(context).width < 600;
    final chip = Padding(
      padding: const EdgeInsets.symmetric(horizontal: 3),
      child: narrow
          ? CircleAvatar(backgroundColor: colour, radius: 6)
          : Chip(
              visualDensity: VisualDensity.compact,
              avatar: CircleAvatar(backgroundColor: colour, radius: 5),
              label: Text(text, style: const TextStyle(fontSize: 12)),
            ),
    );
    final tip = [text, if (tooltip != null && tooltip.isNotEmpty) tooltip].join(': ');
    return Tooltip(message: tip, child: chip);
  }
}
