// Shared HUD widgets: background grid, panels, buttons, readouts.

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

/// Full-width button that fires only after being held for [hold]. A fill sweeps across while holding.
class HoldButton extends StatefulWidget {
  const HoldButton({
    super.key,
    required this.label,
    required this.color,
    required this.onConfirmed,
    this.hold = const Duration(milliseconds: 500),
    this.height = 64,
  });
  final String label;
  final Color color;
  final VoidCallback? onConfirmed;
  final Duration hold;
  final double height;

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
        builder: (context, _) {
          final p = _c.value;
          return Container(
            height: widget.height,
            clipBehavior: Clip.antiAlias,
            decoration: BoxDecoration(
              color: c.withValues(alpha: 0.1),
              borderRadius: BorderRadius.circular(10),
              border: Border.all(color: c.withValues(alpha: enabled ? 0.9 : 0.3), width: 1.4),
              boxShadow: enabled ? [BoxShadow(color: c.withValues(alpha: 0.25 + 0.4 * p), blurRadius: 18 + 12 * p)] : null,
            ),
            child: Stack(
              children: [
                FractionallySizedBox(
                  widthFactor: p,
                  heightFactor: 1,
                  child: ColoredBox(color: c.withValues(alpha: 0.35)),
                ),
                Center(
                  child: Row(
                    mainAxisSize: MainAxisSize.min,
                    children: [
                      Icon(Icons.power_settings_new, color: c, size: 20),
                      const SizedBox(width: 8),
                      Text(widget.label.toUpperCase(), style: Hud.label(c).copyWith(fontSize: 15, letterSpacing: 3)),
                      const SizedBox(width: 10),
                      Text('HOLD', style: Hud.label(c.withValues(alpha: 0.6)).copyWith(fontSize: 10)),
                    ],
                  ),
                ),
              ],
            ),
          );
        },
      ),
    );
  }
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

/// Round drag pad. Reports the knob offset as x (right) and y (forward = up on screen), each -1..1.
/// Springs back to the centre and reports (0, 0) on release.
class DragPad extends StatefulWidget {
  const DragPad({super.key, required this.onChanged, this.enabled = true, this.size = 190});
  final void Function(double x, double y) onChanged;
  final bool enabled;
  final double size;

  @override
  State<DragPad> createState() => _DragPadState();
}

class _DragPadState extends State<DragPad> {
  Offset _knob = Offset.zero; // -1..1 in both axes, screen coordinates

  void _update(Offset local) {
    final r = widget.size / 2;
    var v = (local - Offset(r, r)) / r;
    if (v.distance > 1) v = v / v.distance;
    setState(() => _knob = v);
    widget.onChanged(v.dx, -v.dy);
  }

  void _release() {
    setState(() => _knob = Offset.zero);
    widget.onChanged(0, 0);
  }

  @override
  void didUpdateWidget(DragPad old) {
    super.didUpdateWidget(old);
    if (!widget.enabled && _knob != Offset.zero) {
      _knob = Offset.zero; // build follows, no setState needed
      widget.onChanged(0, 0);
    }
  }

  @override
  Widget build(BuildContext context) {
    final c = widget.enabled ? Hud.cyan : Hud.dim;
    return GestureDetector(
      onPanStart: widget.enabled
          ? (d) {
              HapticFeedback.selectionClick();
              _update(d.localPosition);
            }
          : null,
      onPanUpdate: widget.enabled ? (d) => _update(d.localPosition) : null,
      onPanEnd: (_) => _release(),
      onPanCancel: _release,
      child: CustomPaint(
        size: Size.square(widget.size),
        painter: _PadPainter(_knob, c),
      ),
    );
  }
}

class _PadPainter extends CustomPainter {
  _PadPainter(this.knob, this.color);
  final Offset knob;
  final Color color;

  @override
  void paint(Canvas canvas, Size size) {
    final c = size.center(Offset.zero);
    final r = size.shortestSide / 2;
    canvas.drawCircle(c, r - 2, Paint()..color = color.withValues(alpha: 0.06));
    final ring = Paint()
      ..color = color.withValues(alpha: 0.35)
      ..style = PaintingStyle.stroke
      ..strokeWidth = 1.4;
    canvas.drawCircle(c, r - 2, ring);
    canvas.drawCircle(c, r * 0.5, ring..color = color.withValues(alpha: 0.15));
    canvas.drawLine(c - Offset(r - 10, 0), c + Offset(r - 10, 0), ring);
    canvas.drawLine(c - Offset(0, r - 10), c + Offset(0, r - 10), ring);
    final k = c + knob * (r - 30);
    canvas.drawCircle(
      k,
      28,
      Paint()
        ..color = color.withValues(alpha: 0.35)
        ..maskFilter = const MaskFilter.blur(BlurStyle.normal, 12),
    );
    canvas.drawCircle(k, 26, Paint()..color = Hud.bgRaised);
    canvas.drawCircle(
      k,
      26,
      Paint()
        ..color = color
        ..style = PaintingStyle.stroke
        ..strokeWidth = 2,
    );
  }

  @override
  bool shouldRepaint(covariant _PadPainter old) => old.knob != knob || old.color != color;
}

/// Button that is "on" only while pressed (for climb / descend).
class PressButton extends StatefulWidget {
  const PressButton({super.key, required this.icon, required this.onChanged, this.enabled = true});
  final IconData icon;
  final ValueChanged<bool> onChanged;
  final bool enabled;

  @override
  State<PressButton> createState() => _PressButtonState();
}

class _PressButtonState extends State<PressButton> {
  bool _down = false;

  void _set(bool v) {
    if (_down == v) return;
    if (v) HapticFeedback.selectionClick();
    setState(() => _down = v);
    widget.onChanged(v);
  }

  @override
  void didUpdateWidget(PressButton old) {
    super.didUpdateWidget(old);
    if (!widget.enabled && _down) {
      _down = false; // build follows, no setState needed
      widget.onChanged(false);
    }
  }

  @override
  Widget build(BuildContext context) {
    final c = widget.enabled ? Hud.cyan : Hud.dim;
    return Listener(
      onPointerDown: widget.enabled ? (_) => _set(true) : null,
      onPointerUp: (_) => _set(false),
      onPointerCancel: (_) => _set(false),
      child: AnimatedContainer(
        duration: const Duration(milliseconds: 100),
        width: 72,
        height: 84,
        decoration: BoxDecoration(
          color: c.withValues(alpha: _down ? 0.3 : 0.08),
          borderRadius: BorderRadius.circular(10),
          border: Border.all(color: c.withValues(alpha: 0.7), width: 1.4),
          boxShadow: _down ? [BoxShadow(color: c.withValues(alpha: 0.5), blurRadius: 16)] : null,
        ),
        child: Icon(widget.icon, color: c, size: 34),
      ),
    );
  }
}

/// Radar sweep with a caption. Used while scanning and while connecting.
class RadarLoader extends StatefulWidget {
  const RadarLoader({super.key, required this.label, this.color = Hud.cyan, this.size = 140});
  final String label;
  final Color color;
  final double size;

  @override
  State<RadarLoader> createState() => _RadarLoaderState();
}

class _RadarLoaderState extends State<RadarLoader> with SingleTickerProviderStateMixin {
  late final AnimationController _c = AnimationController(vsync: this, duration: const Duration(milliseconds: 1800))
    ..repeat();

  @override
  void dispose() {
    _c.dispose();
    super.dispose();
  }

  @override
  Widget build(BuildContext context) {
    return Column(
      mainAxisSize: MainAxisSize.min,
      children: [
        RepaintBoundary(
          child: CustomPaint(
            size: Size.square(widget.size),
            painter: _RadarPainter(_c, widget.color),
          ),
        ),
        const SizedBox(height: 20),
        FadeTransition(
          opacity: Tween(begin: 0.4, end: 1.0).animate(CurvedAnimation(parent: _c, curve: const _Pulse())),
          child: Text(widget.label, style: Hud.label(widget.color).copyWith(letterSpacing: 3)),
        ),
      ],
    );
  }
}

/// 0 → 1 → 0 over one cycle.
class _Pulse extends Curve {
  const _Pulse();
  @override
  double transformInternal(double t) => 1 - (2 * t - 1).abs();
}

class _RadarPainter extends CustomPainter {
  _RadarPainter(this.anim, this.color) : super(repaint: anim);
  final Animation<double> anim;
  final Color color;

  @override
  void paint(Canvas canvas, Size size) {
    final c = size.center(Offset.zero);
    final r = size.shortestSide / 2;
    final t = anim.value;
    final stroke = Paint()
      ..style = PaintingStyle.stroke
      ..strokeWidth = 1;

    // Static rings and crosshair
    for (final f in [1.0, 0.66, 0.33]) {
      canvas.drawCircle(c, r * f, stroke..color = color.withValues(alpha: 0.18));
    }
    canvas.drawLine(c.translate(-r, 0), c.translate(r, 0), stroke..color = color.withValues(alpha: 0.12));
    canvas.drawLine(c.translate(0, -r), c.translate(0, r), stroke);

    // Expanding ping
    canvas.drawCircle(c, r * t, stroke..color = color.withValues(alpha: 0.5 * (1 - t))..strokeWidth = 2);

    // Rotating sweep with a fading tail
    final angle = 2 * 3.141592653589793 * t;
    final rect = Rect.fromCircle(center: c, radius: r);
    canvas.drawCircle(
      c,
      r,
      Paint()
        ..shader = SweepGradient(
          colors: [color.withValues(alpha: 0), color.withValues(alpha: 0.35)],
          stops: const [0.75, 1.0],
          transform: GradientRotation(angle - 3.141592653589793 / 2),
        ).createShader(rect),
    );
    final tip = c + Offset.fromDirection(angle - 3.141592653589793 / 2, r);
    canvas.drawLine(c, tip, Paint()..color = color..strokeWidth = 2..strokeCap = StrokeCap.round);
    canvas.drawCircle(c, 3, Paint()..color = color);
  }

  @override
  bool shouldRepaint(covariant _RadarPainter old) => old.color != color;
}

/// Page route that fades in with a slight zoom, in keeping with the HUD look.
class HudRoute<T> extends PageRouteBuilder<T> {
  HudRoute({required WidgetBuilder builder})
      : super(
          transitionDuration: const Duration(milliseconds: 350),
          reverseTransitionDuration: const Duration(milliseconds: 250),
          pageBuilder: (context, _, _) => builder(context),
          transitionsBuilder: (context, anim, _, child) {
            final a = CurvedAnimation(parent: anim, curve: Curves.easeOutCubic, reverseCurve: Curves.easeInCubic);
            return FadeTransition(
              opacity: a,
              child: ScaleTransition(scale: Tween(begin: 0.96, end: 1.0).animate(a), child: child),
            );
          },
        );
}
