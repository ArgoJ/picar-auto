import 'package:flutter_test/flutter_test.dart';
import 'package:shared_preferences/shared_preferences.dart';

import 'package:picar_app/main.dart';

void main() {
  testWidgets('PicarApp baut CockpitScreen fehlerfrei auf', (tester) async {
    SharedPreferences.setMockInitialValues({});
    await tester.pumpWidget(const PicarApp());
    expect(find.text('FAHREN'), findsOneWidget);
    expect(find.text('ABS\nBREMSE'), findsOneWidget);
    expect(find.text('ARM r / φ'), findsOneWidget);
    expect(find.text('90°'), findsOneWidget);
    await tester.tap(find.text('90°'));
    await tester.pump();
    expect(find.text('180°'), findsOneWidget);
    await tester.pump(const Duration(milliseconds: 220));
    await tester.tap(find.text('180°'));
    await tester.pump();
    expect(find.text('270°'), findsOneWidget);
    await tester.pump(const Duration(milliseconds: 220));
    await tester.tap(find.text('270°'));
    await tester.pump();
    expect(find.text('0°'), findsOneWidget);
  });
}
