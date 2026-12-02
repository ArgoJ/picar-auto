import 'package:flutter_test/flutter_test.dart';
import 'package:shared_preferences/shared_preferences.dart';

import 'package:picar_app/main.dart';

void main() {
  testWidgets('PicarApp baut CockpitScreen fehlerfrei auf', (tester) async {
    SharedPreferences.setMockInitialValues({});
    await tester.pumpWidget(const PicarApp());
    expect(find.text('FAHREN'), findsOneWidget);
    expect(find.text('ABS\nBREMSE'), findsOneWidget);
  });
}
