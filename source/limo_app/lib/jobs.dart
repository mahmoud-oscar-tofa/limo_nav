// The robot's jobs (stacks and tests from jobs.yaml / sim_jobs.yaml) and their live log.
//
// JobsFeed polls monitor(since) every second while the app is open. That call is also the
// connector's watchdog signal: a task (a test, find, ...) started from here keeps running only while
// some client watches; if the app goes away for 3 s the robot's e-stop goes on and tasks are halted.
import 'dart:async';

import 'package:flutter/material.dart';

import 'api.dart';

class Job {
  Job.fromJson(Map j)
      : name = '${j['name']}',
        kind = '${j['kind']}',
        doc = '${j['doc'] ?? ''}',
        params = {for (final e in ((j['params'] as Map?) ?? const {}).entries) '${e.key}': '${e.value}'},
        needs = [for (final n in (j['needs'] as List? ?? const [])) '$n'];

  final String name, kind, doc;
  final Map<String, String> params;
  final List<String> needs;

  bool get isTest => name.startsWith('test_');
  bool get isData => name.startsWith('collect');
}

/// The verdict a finished job printed: its last "PASS..." / "FAIL..." line (run_suites.py, the
/// test scripts), else its state (done / failed (code) / stopped).
String? verdictOf(List<String> lines) {
  for (final l in lines.reversed) {
    final text = l.replaceFirst(RegExp(r'^\S+ \[[^\]]+\] '), '');
    if (RegExp(r'^(PASS|FAIL)\b').hasMatch(text)) return text;
  }
  return null;
}

class JobsFeed extends ChangeNotifier {
  JobsFeed(this.api);

  final LimoApi api;
  static const keep = 4000; // log lines kept in the app

  final List<String> lines = [];
  List<Job> jobs = [];
  Map<String, String> states = {};
  bool available = true; // false: this connector has no jobs file
  int _next = 0, _tick = 0;
  bool _busy = false;
  Timer? _timer;

  void start() {
    _poll();
    _timer = Timer.periodic(const Duration(seconds: 1), (_) => _poll());
  }

  Future<void> _poll() async {
    if (_busy) return;
    _busy = true;
    try {
      if (jobs.isEmpty || _tick++ % 10 == 0) {
        jobs = [for (final j in await api.call('jobs') as List) Job.fromJson(j as Map)];
      }
      final m = await api.call('monitor', {'since': _next}) as Map;
      final next = m['next'] as int;
      if (next < _next) lines.clear(); // the server restarted: its numbering starts again
      _next = next;
      lines.addAll([for (final l in m['lines'] as List) '$l']);
      if (lines.length > keep) lines.removeRange(0, lines.length - keep);
      states = {for (final e in (m['jobs'] as Map).entries) '${e.key}': '${e.value}'};
      available = true;
    } on ApiError catch (e) {
      if (e.status == 404) available = false;
    } catch (_) {
      // offline: the home screen shows it
    } finally {
      _busy = false;
      notifyListeners();
    }
  }

  String stateOf(String name) => states[name] ?? 'idle';
  bool running(String name) => const {'running', 'stopping'}.contains(stateOf(name));

  /// This job's lines (and the watchdog's, which can halt it).
  List<String> linesOf(String name) =>
      [for (final l in lines) if (l.contains('[$name] ') || l.contains('[watchdog] ')) l];

  Future<void> refresh() => _poll();

  @override
  void dispose() {
    _timer?.cancel();
    super.dispose();
  }
}

class TestsScreen extends StatefulWidget {
  const TestsScreen({super.key, required this.feed});
  final JobsFeed feed;

  @override
  State<TestsScreen> createState() => _TestsScreenState();
}

class _TestsScreenState extends State<TestsScreen> {
  final Map<String, Map<String, TextEditingController>> _params = {};
  String? _shown; // the job whose log is shown
  final _scroll = ScrollController();

  JobsFeed get feed => widget.feed;

  @override
  void initState() {
    super.initState();
    feed.addListener(_changed);
  }

  @override
  void dispose() {
    feed.removeListener(_changed);
    for (final m in _params.values) {
      for (final c in m.values) {
        c.dispose();
      }
    }
    super.dispose();
  }

  void _changed() {
    if (!mounted) return;
    setState(() {});
    // follow the log while it is scrolled to the end
    WidgetsBinding.instance.addPostFrameCallback((_) {
      if (_scroll.hasClients && _scroll.position.maxScrollExtent - _scroll.offset < 80) {
        _scroll.jumpTo(_scroll.position.maxScrollExtent);
      }
    });
  }

  Map<String, TextEditingController> _fields(Job j) => _params.putIfAbsent(
      j.name, () => {for (final e in j.params.entries) e.key: TextEditingController(text: e.value)});

  Future<void> _call(String name, Map<String, dynamic> args, String done) async {
    final messenger = ScaffoldMessenger.of(context);
    try {
      await feed.api.call(name, args);
      messenger.showSnackBar(SnackBar(content: Text(done), duration: const Duration(seconds: 2)));
      await feed.refresh();
    } on ApiError catch (e) {
      messenger.showSnackBar(SnackBar(content: Text(e.message), duration: const Duration(seconds: 4)));
    } catch (e) {
      messenger.showSnackBar(SnackBar(content: Text('Robot not reachable: $e')));
    }
  }

  void _run(Job j) {
    final params = paramsString({for (final e in _fields(j).entries) e.key: e.value.text});
    setState(() => _shown = j.name);
    _call('run', {'name': j.name, 'params': params}, 'Started ${j.name}');
  }

  @override
  Widget build(BuildContext context) {
    final wide = MediaQuery.sizeOf(context).width > 900;
    final list = _jobList();
    final log = _logPane();
    return Scaffold(
      appBar: AppBar(
        title: const Text('Tests and jobs'),
        actions: [
          TextButton.icon(
            onPressed: () => _call('halt', {'kind': 'task'}, 'Halting every task'),
            icon: const Icon(Icons.stop_circle_outlined),
            label: const Text('Halt all tasks'),
          ),
          const SizedBox(width: 8),
        ],
      ),
      body: !feed.available
          ? const Center(child: Text('This robot\'s connector runs without a jobs file: no tests to start.'))
          : wide
              ? Row(crossAxisAlignment: CrossAxisAlignment.stretch, children: [
                  SizedBox(width: 460, child: list),
                  const VerticalDivider(width: 1),
                  Expanded(child: log),
                ])
              : Column(children: [Expanded(flex: 3, child: list), const Divider(height: 1), Expanded(flex: 2, child: log)]),
    );
  }

  Widget _jobList() {
    final tests = feed.jobs.where((j) => j.isTest).toList();
    final data = feed.jobs.where((j) => j.isData).toList();
    final stacks = feed.jobs.where((j) => !j.isTest && !j.isData && j.kind == 'stack').toList();
    final tasks = feed.jobs.where((j) => !j.isTest && !j.isData && j.kind != 'stack').toList();
    return ListView(padding: const EdgeInsets.all(8), children: [
      if (feed.jobs.isEmpty) const Padding(padding: EdgeInsets.all(16), child: Text('Loading jobs…')),
      if (tests.isNotEmpty) _header('Tests', 'start what a test needs first (its "needs" line)'),
      for (final j in tests) _jobCard(j),
      if (data.isNotEmpty) _header('Data collection', 'frames + positions for LightNav-0 training'),
      for (final j in data) _jobCard(j),
      if (stacks.isNotEmpty) _header('Stacks', 'keep running until halted'),
      for (final j in stacks) _jobCard(j),
      if (tasks.isNotEmpty) _header('Other tasks', null),
      for (final j in tasks) _jobCard(j),
    ]);
  }

  Widget _header(String title, String? note) => Padding(
        padding: const EdgeInsets.fromLTRB(8, 12, 8, 4),
        child: Text.rich(TextSpan(children: [
          TextSpan(text: title, style: Theme.of(context).textTheme.titleMedium),
          if (note != null) TextSpan(text: '   $note', style: Theme.of(context).textTheme.bodySmall),
        ])),
      );

  Widget _jobCard(Job j) {
    final state = feed.stateOf(j.name);
    final running = feed.running(j.name);
    final missing = [for (final n in j.needs) if (!feed.running(n)) n];
    final verdict = running ? null : verdictOf(feed.linesOf(j.name));
    final fields = _fields(j);
    return Card(
      color: _shown == j.name ? Theme.of(context).colorScheme.secondaryContainer : null,
      child: InkWell(
        onTap: () => setState(() => _shown = j.name),
        child: Padding(
          padding: const EdgeInsets.all(10),
          child: Column(crossAxisAlignment: CrossAxisAlignment.start, children: [
            Row(children: [
              Expanded(child: Text(j.name, style: const TextStyle(fontWeight: FontWeight.bold))),
              _stateChip(state),
            ]),
            if (j.doc.isNotEmpty) Text(j.doc, style: Theme.of(context).textTheme.bodySmall),
            if (j.needs.isNotEmpty)
              Text(
                'needs ${j.needs.map((n) => feed.running(n) ? '$n ✓' : n).join(', ')}',
                style: TextStyle(fontSize: 12, color: missing.isEmpty ? Colors.green.shade700 : Colors.orange.shade800),
              ),
            if (fields.isNotEmpty)
              Wrap(spacing: 8, runSpacing: 4, children: [
                for (final e in fields.entries)
                  SizedBox(
                    width: 130,
                    child: TextField(
                      controller: e.value,
                      enabled: !running,
                      decoration: InputDecoration(isDense: true, labelText: e.key),
                    ),
                  ),
              ]),
            if (verdict != null)
              Padding(
                padding: const EdgeInsets.only(top: 4),
                child: Text(verdict,
                    style: TextStyle(
                        fontWeight: FontWeight.bold, color: verdict.startsWith('PASS') ? Colors.green.shade700 : Colors.red)),
              ),
            const SizedBox(height: 6),
            Row(mainAxisAlignment: MainAxisAlignment.end, children: [
              if (running)
                OutlinedButton.icon(
                  onPressed: () => _call('halt', {'name': j.name}, 'Halting ${j.name}'),
                  icon: const Icon(Icons.stop),
                  label: const Text('Halt'),
                )
              else
                FilledButton.icon(
                  onPressed: missing.isEmpty ? () => _run(j) : null,
                  icon: const Icon(Icons.play_arrow),
                  label: Text(missing.isEmpty ? 'Run' : 'Start ${missing.join(', ')} first'),
                ),
            ]),
          ]),
        ),
      ),
    );
  }

  Widget _stateChip(String state) {
    final colour = switch (state) {
      'running' || 'stopping' => Colors.blue,
      'done' => Colors.green,
      'stopped' => Colors.grey,
      'idle' => Colors.grey.shade400,
      _ => Colors.red, // failed (code)
    };
    return Chip(
      visualDensity: VisualDensity.compact,
      avatar: CircleAvatar(backgroundColor: colour, radius: 5),
      label: Text(state, style: const TextStyle(fontSize: 12)),
    );
  }

  Widget _logPane() {
    final name = _shown;
    final lines = name == null ? feed.lines : feed.linesOf(name);
    return Column(crossAxisAlignment: CrossAxisAlignment.stretch, children: [
      Padding(
        padding: const EdgeInsets.fromLTRB(12, 8, 8, 4),
        child: Row(children: [
          Expanded(child: Text(name == null ? 'Log: every job' : 'Log: $name', style: Theme.of(context).textTheme.titleSmall)),
          if (name != null) TextButton(onPressed: () => setState(() => _shown = null), child: const Text('show all')),
        ]),
      ),
      Expanded(
        child: Container(
          color: const Color(0xFF1E1E1E),
          child: SelectionArea(
            child: ListView.builder(
              controller: _scroll,
              padding: const EdgeInsets.all(8),
              itemCount: lines.length,
              itemBuilder: (_, i) => Text(lines[i],
                  style: TextStyle(fontFamily: 'monospace', fontSize: 12, height: 1.3, color: _lineColour(lines[i]))),
            ),
          ),
        ),
      ),
    ]);
  }

  Color _lineColour(String line) {
    final text = line.replaceFirst(RegExp(r'^\S+ \[[^\]]+\] '), '');
    if (text.startsWith('PASS')) return Colors.lightGreenAccent;
    if (text.startsWith('FAIL') || line.contains('[watchdog]') || text.contains('Traceback')) return Colors.redAccent;
    if (text.startsWith('SKIP') || text.startsWith('WARN')) return Colors.amberAccent;
    return Colors.grey.shade300;
  }
}

/// The run call's params: "key=value key=value", empty fields left out (the job's default is used).
String paramsString(Map<String, String> values) =>
    [for (final e in values.entries) if (e.value.trim().isNotEmpty) '${e.key}=${e.value.trim()}'].join(' ');
