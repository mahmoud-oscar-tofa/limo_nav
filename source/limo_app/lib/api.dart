// The robot's connector (limo_server): POST /call/<name> with the token, GET /health without.
import 'dart:convert';

import 'package:http/http.dart' as http;

class ApiError implements Exception {
  ApiError(this.status, this.message);
  final int status;
  final String message;

  /// 503: the part of the stack that answers this is not running (not a failure of the app).
  bool get notRunning => status == 503;

  @override
  String toString() => message;
}

class LimoApi {
  LimoApi(this.base, this.token);

  final Uri base;
  final String token;
  final http.Client _http = http.Client();

  Map<String, String> get _headers => {
        'Content-Type': 'application/json',
        if (token.isNotEmpty) 'Authorization': 'Bearer $token',
      };

  Future<Map<String, dynamic>> health() async {
    final r = await _http.get(base.resolve('/health')).timeout(const Duration(seconds: 4));
    return jsonDecode(r.body) as Map<String, dynamic>;
  }

  /// Calls a server function; its result, or ApiError (401 wrong token, 422 refused, 503 not running).
  Future<dynamic> call(String name, [Map<String, dynamic> args = const {}]) async {
    final r = await _http
        .post(base.resolve('/call/$name'), headers: _headers, body: jsonEncode(args))
        .timeout(const Duration(seconds: 6));
    dynamic body;
    try {
      body = jsonDecode(r.body);
    } on FormatException {
      body = r.body;
    }
    if (r.statusCode != 200) {
      throw ApiError(r.statusCode, body is Map ? '${body['detail']}' : '$body');
    }
    return (body as Map)['result'];
  }

  void close() => _http.close();
}
