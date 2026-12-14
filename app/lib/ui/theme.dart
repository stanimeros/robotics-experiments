import 'package:material_ui/material_ui.dart';

/// Colours and text styles for the HUD look.
class Hud {
  static const bg = Color(0xFF04060C);
  static const bgRaised = Color(0xFF0A1020);
  static const line = Color(0x332EE6FF);
  static const cyan = Color(0xFF2EE6FF);
  static const violet = Color(0xFF8A5CFF);
  static const green = Color(0xFF3DFFA2);
  static const amber = Color(0xFFFFB020);
  static const red = Color(0xFFFF3B5C);
  static const text = Color(0xFFE6F7FF);
  static const dim = Color(0xFF6B7D99);

  static const mono = 'Menlo';

  static TextStyle label([Color color = dim]) =>
      TextStyle(color: color, fontSize: 11, letterSpacing: 2.2, fontWeight: FontWeight.w600);

  static TextStyle value({double size = 22, Color color = text}) => TextStyle(
        color: color,
        fontSize: size,
        fontFamily: mono,
        fontWeight: FontWeight.w600,
        fontFeatures: const [FontFeature.tabularFigures()],
      );

  static ThemeData theme() => ThemeData(
        brightness: Brightness.dark,
        scaffoldBackgroundColor: bg,
        colorScheme: const ColorScheme.dark(primary: cyan, secondary: violet, surface: bgRaised, error: red),
        sliderTheme: SliderThemeData(
          activeTrackColor: cyan,
          inactiveTrackColor: cyan.withValues(alpha: 0.15),
          thumbColor: cyan,
          overlayColor: cyan.withValues(alpha: 0.12),
          trackHeight: 3,
          valueIndicatorColor: bgRaised,
          valueIndicatorTextStyle: value(size: 14, color: cyan),
        ),
      );
}
