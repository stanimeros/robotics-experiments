// Shared HUD widgets: background grid, panels, buttons, readouts.
import 'dart:math' as math;

import 'package:flutter/services.dart';
import 'package:material_ui/material_ui.dart';

import 'theme.dart';

/// Dark background with a faint perspective grid and a glow at the top.
class HudBackground extends StatelessWidget {
  const HudBackground({super.key, required this.child});
  final Widget child;

  @override
  Widget build(BuildContext context) => CustomPaint(painter: _GridPainter(), child: child);
}

class _GridPainter extends CustomPainter {
  @override
  void paint(Canvas canvas, Size size) {
    final rect = Offset.zero & size;
    canvas.drawRect(rect, Paint()..color = Hud.bg);
    canvas.drawRect(
      rect,
      Paint()
        ..shader = RadialGradient(
          center: const Alignment(0, -1.1),
          radius: 1.2,
          colors: [Hud.violet.withValues(alpha: 0.22), Hud.cyan.withValues(alpha: 0.05), Colors.transparent],
          stops: const [0, 0.45, 1],
        ).createShader(rect),
    );
    final grid = Paint()
      ..color = Hud.cyan.withValues(alpha: 0.05)
      ..strokeWidth = 1;
    const step = 28.0;
    for (var x = 0.0; x < size.width; x += step) {
      canvas.drawLine(Offset(x, 0), Offset(x, size.height), grid);
    }
    for (var y = 0.0; y < size.height; y += step) {
      canvas.drawLine(Offset(0, y), Offset(size.width, y), grid);
    }
  }

  @override
  bool shouldRepaint(covariant CustomPainter oldDelegate) => false;
}

/// Glass panel with corner brackets.
class HudPanel extends StatelessWidget {
  const HudPanel({super.key, required this.child, this.padding = const EdgeInsets.all(14), this.accent = Hud.cyan});
  final Widget child;
  final EdgeInsets padding;
  final Color accent;

  @override
  Widget build(BuildContext context) {
    return CustomPaint(
      foregroundPainter: _BracketPainter(accent),
      child: Container(
        padding: padding,
        decoration: BoxDecoration(
          color: Hud.bgRaised.withValues(alpha: 0.72),
          border: Border.all(color: accent.withValues(alpha: 0.18)),
          borderRadius: BorderRadius.circular(6),
        ),
        child: child,
      ),
    );
  }
}

class _BracketPainter extends CustomPainter {
  _BracketPainter(this.color);
  final Color color;

  @override
  void paint(Canvas canvas, Size size) {
    final p = Paint()
      ..color = color.withValues(alpha: 0.8)
      ..strokeWidth = 1.6
      ..style = PaintingStyle.stroke;
    const l = 10.0;
    final w = size.width, h = size.height;
    for (final (o, dx, dy) in [
      (Offset.zero, 1.0, 1.0),
      (Offset(w, 0), -1.0, 1.0),
      (Offset(0, h), 1.0, -1.0),
      (Offset(w, h), -1.0, -1.0),
    ]) {
      canvas.drawLine(o, o + Offset(l * dx, 0), p);
      canvas.drawLine(o, o + Offset(0, l * dy), p);
    }
  }

  @override
  bool shouldRepaint(covariant _BracketPainter old) => old.color != color;
}

/// Label over a big monospaced value.
class Readout extends StatelessWidget {
  const Readout({super.key, required this.label, required this.value, this.unit, this.color = Hud.text});
  final String label;
  final String value;
  final String? unit;
  final Color color;

  @override
  Widget build(BuildContext context) {
    return Column(
      crossAxisAlignment: CrossAxisAlignment.start,
      mainAxisSize: MainAxisSize.min,
      children: [
        Text(label.toUpperCase(), style: Hud.label()),
        const SizedBox(height: 4),
        Row(
          crossAxisAlignment: CrossAxisAlignment.baseline,
          textBaseline: TextBaseline.alphabetic,
          children: [
            Text(value, style: Hud.value(color: color)),
            if (unit != null) ...[
              const SizedBox(width: 3),
              Text(unit!, style: Hud.value(size: 12, color: Hud.dim)),
            ],
          ],
        ),
      ],
    );
  }
}

/// Glowing outlined button.
class GlowButton extends StatefulWidget {
  const GlowButton({
    super.key,
    required this.label,
    required this.color,
    required this.onPressed,
    this.icon,
    this.height = 64,
  });
  final String label;
  final Color color;
  final VoidCallback? onPressed;
  final IconData? icon;
  final double height;

  @override
  State<GlowButton> createState() => _GlowButtonState();
}

class _GlowButtonState extends State<GlowButton> {
  bool _down = false;

  @override
  Widget build(BuildContext context) {
    final enabled = widget.onPressed != null;
    final c = enabled ? widget.color : Hud.dim;
    return GestureDetector(
      onTapDown: enabled ? (_) => setState(() => _down = true) : null,
      onTapCancel: () => setState(() => _down = false),
      onTapUp: enabled
          ? (_) {
              setState(() => _down = false);
              HapticFeedback.mediumImpact();
              widget.onPressed!();
            }
          : null,
      child: AnimatedContainer(
        duration: const Duration(milliseconds: 120),
        height: widget.height,
        decoration: BoxDecoration(
          color: c.withValues(alpha: _down ? 0.28 : 0.1),
          borderRadius: BorderRadius.circular(10),
          border: Border.all(color: c.withValues(alpha: enabled ? 0.9 : 0.3), width: 1.4),
          boxShadow: enabled ? [BoxShadow(color: c.withValues(alpha: _down ? 0.55 : 0.25), blurRadius: 18)] : null,
        ),
        child: Row(
          mainAxisAlignment: MainAxisAlignment.center,
          children: [
            if (widget.icon != null) ...[Icon(widget.icon, color: c, size: 20), const SizedBox(width: 8)],
            Text(widget.label.toUpperCase(), style: Hud.label(c).copyWith(fontSize: 15, letterSpacing: 3)),
          ],
        ),
      ),
    );
  }
}

/// Round button that fires only after being held for [hold]. A ring fills while holding.
class HoldButton extends StatefulWidget {
  const HoldButton({
    super.key,
    required this.label,
    required this.color,
    required this.onConfirmed,
    this.hold = const Duration(milliseconds: 500),
    this.size = 112,
  });
  final String label;
  final Color color;
  final VoidCallback? onConfirmed;
  final Duration hold;
  final double size;

  @override
  State<HoldButton> createState() => _HoldButtonState();
}

class _HoldButtonState extends State<HoldButton> with SingleTickerProviderStateMixin {
  late final AnimationController _c = AnimationController(vsync: this, duration: widget.hold)
    ..addStatusListener((s) {
      if (s == AnimationStatus.completed) {
        HapticFeedback.heavyImpact();
        widget.onConfirmed?.call();
        _c.value = 0;
      }
    });

  @override
  void dispose() {
    _c.dispose();
    super.dispose();
  }

  @override
  Widget build(BuildContext context) {
    final enabled = widget.onConfirmed != null;
    final c = enabled ? widget.color : Hud.dim;
    return GestureDetector(
      onTapDown: enabled
          ? (_) {
              HapticFeedback.selectionClick();
              _c.forward(from: 0);
            }
          : null,
      onTapUp: (_) => _c.reverse(),
      onTapCancel: () => _c.reverse(),
      child: AnimatedBuilder(
        animation: _c,
        builder: (context, _) => CustomPaint(
          painter: _RingPainter(_c.value, c),
          child: SizedBox.square(
            dimension: widget.size,
            child: Center(
              child: Column(
                mainAxisSize: MainAxisSize.min,
                children: [
                  Icon(Icons.power_settings_new, color: c, size: 30),
                  const SizedBox(height: 4),
                  Text(widget.label.toUpperCase(), style: Hud.label(c).copyWith(fontSize: 13)),
                  Text('HOLD', style: Hud.label(c.withValues(alpha: 0.6)).copyWith(fontSize: 9)),
                ],
              ),
            ),
          ),
        ),
      ),
    );
  }
}

class _RingPainter extends CustomPainter {
  _RingPainter(this.progress, this.color);
  final double progress;
  final Color color;

  @override
  void paint(Canvas canvas, Size size) {
    final center = size.center(Offset.zero);
    final r = size.shortestSide / 2 - 4;
    canvas.drawCircle(
      center,
      r,
      Paint()
        ..color = color.withValues(alpha: 0.08 + 0.25 * progress)
        ..maskFilter = MaskFilter.blur(BlurStyle.normal, 6 + 14 * progress),
    );
    canvas.drawCircle(
      center,
      r,
      Paint()
        ..color = color.withValues(alpha: 0.35)
        ..style = PaintingStyle.stroke
        ..strokeWidth = 1.5,
    );
    canvas.drawArc(
      Rect.fromCircle(center: center, radius: r),
      -math.pi / 2,
      2 * math.pi * progress,
      false,
      Paint()
        ..color = color
        ..style = PaintingStyle.stroke
        ..strokeCap = StrokeCap.round
        ..strokeWidth = 5,
    );
  }

  @override
  bool shouldRepaint(covariant _RingPainter old) => old.progress != progress || old.color != color;
}

/// Small pill with a pulsing dot.
class StatusPill extends StatefulWidget {
  const StatusPill({super.key, required this.label, required this.color, this.pulse = true});
  final String label;
  final Color color;
  final bool pulse;

  @override
  State<StatusPill> createState() => _StatusPillState();
}

class _StatusPillState extends State<StatusPill> with SingleTickerProviderStateMixin {
  late final AnimationController _c =
      AnimationController(vsync: this, duration: const Duration(milliseconds: 1200))..repeat(reverse: true);

  @override
  void dispose() {
    _c.dispose();
    super.dispose();
  }

  @override
  Widget build(BuildContext context) {
    return Container(
      padding: const EdgeInsets.symmetric(horizontal: 10, vertical: 5),
      decoration: BoxDecoration(
        color: widget.color.withValues(alpha: 0.1),
        borderRadius: BorderRadius.circular(20),
        border: Border.all(color: widget.color.withValues(alpha: 0.5)),
      ),
      child: Row(
        mainAxisSize: MainAxisSize.min,
        children: [
          FadeTransition(
            opacity: widget.pulse ? Tween(begin: 0.3, end: 1.0).animate(_c) : const AlwaysStoppedAnimation(1),
            child: Container(
              width: 7,
              height: 7,
              decoration: BoxDecoration(
                color: widget.color,
                shape: BoxShape.circle,
                boxShadow: [BoxShadow(color: widget.color, blurRadius: 6)],
              ),
            ),
          ),
          const SizedBox(width: 7),
          Text(widget.label.toUpperCase(), style: Hud.label(widget.color).copyWith(fontSize: 10)),
        ],
      ),
    );
  }
}
