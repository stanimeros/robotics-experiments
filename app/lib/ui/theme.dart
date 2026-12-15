import 'package:material_ui/material_ui.dart';

/// Colours and text styles: a calm, flat dark theme.
class Hud {
  static const bg = Color(0xFF0F1115);
  static const bgRaised = Color(0xFF1A1D23);
  static const line = Color(0xFF2A2E36);
  static const cyan = Color(0xFF5AB4FF);
  static const violet = Color(0xFFA78BFA);
  static const green = Color(0xFF4ADE80);
  static const amber = Color(0xFFFBBF24);
  static const red = Color(0xFFF87171);
  static const text = Color(0xFFECEFF4);
  static const dim = Color(0xFF8B93A1);

  static TextStyle label([Color color = dim]) =>
      TextStyle(color: color, fontSize: 12, fontWeight: FontWeight.w500);

  static TextStyle value({double size = 22, Color color = text}) => TextStyle(
        color: color,
        fontSize: size,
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
