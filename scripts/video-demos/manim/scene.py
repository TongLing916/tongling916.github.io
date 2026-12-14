"""3Blue1Brown-style easing-curve demo, rendered with Manim Community Edition.

Text-only: every label uses ``Text`` (manimpango), so no LaTeX / MacTeX
installation is required.

Render:
    manim -qh scene.py EasingCurves     # 1920x1080 @ 60 fps
"""

from manim import *

# 3b1b-inspired palette
BLACK_BG = "#000000"
BLUE_C = "#58C4DD"
YELLOW_C = "#F7D96F"
GRAY_C = "#9A9A9A"
WHITE_C = "#EDEDED"

# CMU-Serif-like serif preinstalled on macOS. Hoefler Text was tried first,
# but its upright face resolves to a sans fallback under Pango, so Times
# New Roman is the reliable choice; change this to "CMU Serif" if installed.
SERIF = "Times New Roman"


def smoothstep(t: float) -> float:
    """Classic smoothstep easing: 3t^2 - 2t^3."""
    return 3 * t**2 - 2 * t**3


def smootherstep(t: float) -> float:
    """Ken Perlin's smootherstep easing: 6t^5 - 15t^4 + 10t^3."""
    return 6 * t**5 - 15 * t**4 + 10 * t**3


def label(text: str, size: int, color: str = WHITE_C, slant=ITALIC) -> Text:
    return Text(text, font=SERIF, font_size=size, color=color, slant=slant)


class EasingCurves(Scene):
    def construct(self) -> None:
        self.camera.background_color = BLACK_BG

        # ---------- title ----------
        title = Text("Easing curves", font=SERIF, font_size=52, color=WHITE_C)
        title.to_edge(UP, buff=0.46)
        subtitle = label(
            "same start, same end — different feel", 26, GRAY_C, slant=NORMAL
        )
        subtitle.next_to(title, DOWN, buff=0.16)

        # ---------- axes ----------
        axes = Axes(
            x_range=[0, 1, 0.25],
            y_range=[0, 1, 0.25],
            x_length=9.4,
            y_length=5.1,
            axis_config={
                "color": GRAY_C,
                "stroke_width": 2.0,
                "tick_size": 0.05,
                "include_tip": False,
            },
        )
        axes.move_to([0.35, -0.55, 0])

        x_label = axes.get_x_axis_label(
            label("time", 26, GRAY_C, slant=ITALIC),
            edge=RIGHT,
            direction=DOWN,
            buff=0.30,
        )
        y_label = axes.get_y_axis_label(
            label("progress", 26, GRAY_C, slant=ITALIC),
            edge=UP,
            direction=LEFT,
            buff=0.22,
        )

        # ---------- curves ----------
        curve_smooth = axes.plot(
            smoothstep, x_range=[0, 1], color=BLUE_C, stroke_width=6
        )
        curve_smoother = axes.plot(
            smootherstep, x_range=[0, 1], color=YELLOW_C, stroke_width=6
        )

        # ---------- legend (upper-left of the plot) ----------
        def legend_entry(color: str, name: str, formula: str) -> VGroup:
            swatch = Line(ORIGIN, RIGHT * 0.55, color=color, stroke_width=6)
            name_t = label(name, 30, WHITE_C, slant=ITALIC)
            formula_t = Text(
                formula, font=SERIF, font_size=23, color=GRAY_C, slant=ITALIC
            )
            text_block = VGroup(name_t, formula_t).arrange(
                DOWN, aligned_edge=LEFT, buff=0.08
            )
            return VGroup(swatch, text_block).arrange(RIGHT, buff=0.22)

        legend = VGroup(
            legend_entry(BLUE_C, "smooth", "3t² − 2t³"),
            legend_entry(YELLOW_C, "smootherstep", "6t⁵ − 15t⁴ + 10t³"),
        ).arrange(DOWN, aligned_edge=LEFT, buff=0.30)
        legend.move_to(axes.c2p(0.32, 0.70))

        # ---------- traveling dots ----------
        def make_runner(color: str) -> VGroup:
            halo = Circle(
                radius=0.15, stroke_width=0, fill_color=color, fill_opacity=0.14
            )
            dot = Dot(radius=0.08, color=color)
            return VGroup(halo, dot)

        runner_smooth = make_runner(BLUE_C).move_to(curve_smooth.get_start())
        runner_smoother = make_runner(YELLOW_C).move_to(curve_smoother.get_start())

        # ---------- animation ----------
        self.play(
            FadeIn(title, shift=DOWN * 0.15),
            FadeIn(subtitle),
            FadeIn(axes),
            FadeIn(x_label),
            FadeIn(y_label),
            run_time=0.7,
        )
        self.play(FadeIn(legend, shift=RIGHT * 0.15), run_time=0.5)
        self.wait(0.1)

        # Curves reveal left -> right.
        self.play(
            Create(curve_smooth),
            Create(curve_smoother),
            run_time=1.8,
            rate_func=smooth,
        )

        # Dots race along the curves at constant time (the "feel" reveal).
        self.play(
            GrowFromCenter(runner_smooth, rate_func=rush_into),
            GrowFromCenter(runner_smoother, rate_func=rush_into),
            run_time=0.25,
        )
        self.play(
            MoveAlongPath(runner_smooth, curve_smooth, rate_func=linear),
            MoveAlongPath(runner_smoother, curve_smoother, rate_func=linear),
            run_time=2.0,
        )

        # Closing hold.
        self.wait(2.0)
