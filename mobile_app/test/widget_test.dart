import 'package:flutter_test/flutter_test.dart';
import 'package:dtx_controller/main.dart';

void main() {
  testWidgets('DTX Controller renders flight deck', (WidgetTester tester) async {
    await tester.pumpWidget(const DtxControllerApp());
    expect(find.text('DTX '), findsOneWidget);
    expect(find.text('CONTROLLER'), findsOneWidget);
  });
}
