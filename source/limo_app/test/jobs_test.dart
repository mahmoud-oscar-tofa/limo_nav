import 'package:flutter_test/flutter_test.dart';
import 'package:limo_app/jobs.dart';

void main() {
  test('a job from the connector', () {
    final j = Job.fromJson({
      'name': 'test_units',
      'kind': 'task',
      'doc': 'every unit suite',
      'params': {'suite': 'all'},
      'needs': [],
      'state': 'idle',
    });
    expect(j.isTest, isTrue);
    expect(j.params, {'suite': 'all'});
  });

  test('the verdict is the last PASS / FAIL line', () {
    final lines = [
      '10:00:00 [test_units] started: python3 run_suites.py all',
      '10:00:01 [test_units] PASS  ours     limo_nav2   27 passed in 3.0 s',
      '10:00:02 [test_units] FAIL: vln_mpc',
      '10:00:02 [test_units] ended with code 1',
    ];
    expect(verdictOf(lines), 'FAIL: vln_mpc');
    expect(verdictOf(lines.sublist(0, 1)), isNull);
  });

  test('empty params are left out (the default is used)', () {
    expect(paramsString({'map': 'house', 'runs': ' ', 'speeds': '0.2,0.35'}), 'map=house speeds=0.2,0.35');
  });
}
