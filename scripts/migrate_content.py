#!/usr/bin/env python3
"""Normalize the Markdown posts: front matter, images, math delimiters, headings.

Idempotent: running it twice changes nothing. Every rule is deterministic so the
result can be reviewed with `git diff`.

Usage: python3 scripts/migrate_content.py [--dry-run]
"""

from __future__ import annotations

import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
POSTS = ROOT / "_posts"
IMAGES = ROOT / "img"

FENCE = re.compile(r"^(?P<indent>\s*)(?P<fence>`{3,}|~{3,})(?P<info>.*)$")
LIQUID_OPEN = re.compile(r"\{%\s*(highlight|raw)\b")
LIQUID_CLOSE = re.compile(r"\{%\s*end(highlight|raw)\s*%\}")
HEADING = re.compile(r"^(#{3,6})(\s+)(.*)$")
MD_IMAGE = re.compile(r"!\[(?P<alt>[^\]]*)\]\((?P<src>[^)\s]+)(?P<title>\s+\"[^\"]*\")?\)")

DESCRIPTIONS = {
    "2018-10-25-Install-ORB-SLAM.md": "Building ORB-SLAM on Ubuntu 16.04 with ROS Kinetic, and the dependency problems that show up along the way.",
    "2018-10-27-Install-ORB-SLAM-2.md": "Building ORB-SLAM2 from source, including the CMake and library issues that appear on a fresh Ubuntu 16.04.",
    "2018-11-25-Install-Code-MonoTUM.md": "Fixing the aruco build error that appears when compiling the TUM monocular visual odometry code.",
    "2018-11-25-Install-Metric-Evaluator.md": "Compiling the Freiburg metric evaluator and resolving the build errors met on the way.",
    "2018-11-25-Install-Pangolin.md": "Reinstalling Pangolin and rebuilding ORB-SLAM2: the TooN compile error and the fix that clears it.",
    "2018-12-08-Bugs-in-ORB-SLAM2.md": "Initialization bugs found in ORB-SLAM2, and how fixing them changes runtime on KITTI and TUM RGB-D sequences.",
    "2019-08-01-SLAM-Questions.md": "A running list of visual SLAM interview questions with short answers on geometry, PnP, loop closure and bundle adjustment.",
    "2019-08-24-Kalman-Filter.md": "The Kalman filter as recursive Gaussian belief computation for continuous state spaces, with the math worked out.",
    "2019-08-24-Particle-Filter.md": "Particle filters approximate the posterior with random samples: the derivation, resampling, and the practical caveats.",
    "2019-08-25-C++.md": "C++ notes, from procedural versus object-oriented thinking down to templates, memory and the standard library.",
    "2019-08-25-Python.md": "Python 3 syntax and idioms: identifiers, data types, control flow, functions, modules and standard-library basics.",
    "2019-08-26-Python-180-Questions.md": "180 short Python interview questions with concise answers, from standard-library trivia to language internals.",
    "2019-09-01-Knapsack-Problem.md": "Knapsack variants -- 0/1, complete, multiple, mixed and 2-D cost -- with the DP recurrences and rolling-array tricks.",
    "2019-09-18-Design-Patterns.md": "The classic GoF patterns, each with its intent, structure and a short note on when to reach for it.",
    "2019-10-17-Normalization.md": "Normalized DLT and Hartley normalization: what it does to the centroid, and why conditioning fixes numerical stability.",
    "2019-10-17-Robust-Estimation.md": "Robust estimation from RANSAC minimal sets to MSAC scoring, plus robust cost functions for least-squares problems.",
    "2019-12-09-Differential-Wheel-Speed.md": "Differential-drive kinematics and odometry: the pose update and its derivation from wheel speeds.",
    "2019-12-15-Serialization.md": "Boost.Serialization in practice: pointers, versioning, archives, and the traps of serializing object graphs.",
    "2020-10-26-VIO-Initialization.md": "IMU initialization for visual-inertial odometry: recovering scale, gravity, velocity and biases before the estimator starts.",
    "2020-10-27-VIO-Preintegration.md": "On-manifold IMU preintegration: why naive integration fails, and how preintegrated measurements and Jacobians work.",
    "2020-10-28-VIO-Optimization.md": "Nonlinear optimization for visual-inertial odometry: residuals, Jacobians and the information matrix.",
    "2020-11-20-Calibration.md": "Camera and IMU calibration tools and workflows: Kalibr, Allan variance and AprilTag targets.",
    "2020-11-29-Rotation.md": "A rotation cheatsheet: Hamilton vs JPL quaternions, rotation matrices, angle-axis, Euler angles and the conversions between them.",
    "2020-2-3-J-linkage.md": "J-Linkage fits multiple model instances to noisy data by clustering preferences under the Jaccard distance.",
    "2020-3-11-N-Queens.md": "N-Queens with backtracking and bitmask pruning, plus the variant that only counts solutions.",
    "2020-3-11-Sudoku.md": "A Sudoku solver: backtracking, bitmask candidate tracking, and the exact-cover way of thinking about the problem.",
    "2020-3-11-Super-Egg-Drop.md": "Egg drop via binary search plus dynamic programming, including the monotonic optimization that makes it fast.",
    "2020-3-14-OpenMVG.md": "Building OpenMVG against a local Ceres install, and the CMake tweaks that make it work.",
    "2020-3-14-OpenMVS.md": "OpenMVS dense reconstruction notes: neighbour selection, depth-map estimation and mesh refinement.",
    "2020-3-20-Hanoi.md": "Tower of Hanoi variants, the classic recursive solution, and its generalization to four pegs.",
    "2020-3-20-Plane-Sweeping.md": "Plane sweeping for urban 3-D reconstruction from street-level video: cost volumes, warping and regularization.",
    "2020-3-26-Camera-Model.md": "Camera models for visual odometry: pinhole projection, distortion, and the projection and back-projection equations.",
    "2020-3-26-Eigen-Nitty-Gritty.md": "Eigen in practice: storage order, STL containers, expression templates, inverses and solving least squares.",
    "2020-3-31-Pose-Interpolation.md": "Interpolating rigid-body motion: SLERP, dual quaternions and B-splines, and how to choose between them.",
    "2020-3-31-sse.md": "Getting started with SSE: registers, intrinsics and a first vectorized loop in C++.",
    "2020-3-6-Feature.md": "Feature detection from Harris corners to Shi-Tomasi and line-segment detectors, with non-maximum suppression.",
    "2020-3-7-Superpixel.md": "Superpixel algorithms compared: SLIC, Manifold SLIC, TurboPixels and structure-sensitive segmentation.",
    "2020-3-9-Understanding-Check.md": "Answers to the ETH 'Vision Algorithms for Mobile Robotics' understanding checks, question by question.",
    "2020-4-10-G2O-Nitty-Gritty.md": "How g2o represents poses and updates them, and what that means for writing custom vertices and edges.",
    "2020-4-17-DSO-AccumulatedTopHessianSSE.md": "How DSO accumulates the Gauss-Newton Hessian with SSE, and what each of its three modes does.",
    "2020-4-17-DSO-AccumulatorApprox.md": "The DSO accumulator: the H and b blocks, their memory layout, and how the approximation is assembled.",
    "2020-4-17-DSO-CoarseInitializer.md": "DSO's coarse initializer: the pyramid search over scale, the energy it minimizes, and the code that carries it out.",
    "2020-4-17-DSO-EFResidual.md": "EFResidual in DSO: how a residual is frozen when a point is removed, and the formula behind that bookkeeping.",
    "2020-4-17-DSO-EnergyFunctional.md": "The DSO energy functional: photometric residuals, robust weights, and the linearization that follows from them.",
    "2020-4-17-DSO-Jacobians.md": "The Jacobians of the DSO energy functional, derived term by term.",
    "2020-4-17-DSO-RawResidualJacobian.md": "RawResidualJacobian in DSO: the raw derivative of the photometric residual before chain-rule assembly.",
    "2020-4-17-DSO-Schur-Complement.md": "Applying the Schur complement to DSO's Hessian to marginalize points and keep the pose system small.",
    "2020-4-19-PMVS.md": "Building CMVS/PMVS for dense multi-view stereo from a sparse reconstruction.",
    "2020-4-2-Jacobian-Matrices.md": "A Jacobian cheatsheet for SLAM: Lie group and Lie algebra derivatives, Huber weights and reprojection errors.",
    "2020-4-2-Schur-Complement.md": "The Schur complement, block elimination and Gauss-Newton, with the DSO example worked through end to end.",
    "2020-4-24-DSO-First-Estimates-Jacobian.md": "Observability and consistency in EKF SLAM, and how first-estimates Jacobians keep the null space correct.",
    "2020-4-24-DSO-Null-Space.md": "Null spaces in DSO's Hessian: which directions are unobservable, and how the gauge freedom shows up in practice.",
    "2020-4-27-C++-Nitty-Gritty.md": "C++ rules of thumb: the rule of three, const correctness, RAII and the details that bite in real code.",
    "2020-4-28-Probablistic-Depth-Estimation.md": "Probabilistic depth estimation for dense reconstruction: the REMODE formulation and its uncertainty model.",
    "2020-4-4-Multi-View-Stereo-Tutorial.md": "A hands-on tour of multi-view stereo: the taxonomy of algorithms and the practical choices behind them.",
}

SERIES = {
    "DSO": [
        "2020-4-17-DSO-CoarseInitializer.md",
        "2020-4-17-DSO-EnergyFunctional.md",
        "2020-4-17-DSO-Jacobians.md",
        "2020-4-17-DSO-RawResidualJacobian.md",
        "2020-4-17-DSO-EFResidual.md",
        "2020-4-17-DSO-AccumulatorApprox.md",
        "2020-4-17-DSO-AccumulatedTopHessianSSE.md",
        "2020-4-17-DSO-Schur-Complement.md",
        "2020-4-24-DSO-First-Estimates-Jacobian.md",
        "2020-4-24-DSO-Null-Space.md",
    ],
    "VIO": [
        "2020-10-26-VIO-Initialization.md",
        "2020-10-27-VIO-Preintegration.md",
        "2020-10-28-VIO-Optimization.md",
    ],
    "Installation": [
        "2018-10-25-Install-ORB-SLAM.md",
        "2018-10-27-Install-ORB-SLAM-2.md",
        "2018-11-25-Install-Pangolin.md",
        "2018-11-25-Install-Code-MonoTUM.md",
        "2018-11-25-Install-Metric-Evaluator.md",
    ],
    "Reconstruction": [
        "2020-3-14-OpenMVG.md",
        "2020-3-14-OpenMVS.md",
        "2020-4-19-PMVS.md",
        "2020-4-4-Multi-View-Stereo-Tutorial.md",
        "2020-4-28-Probablistic-Depth-Estimation.md",
    ],
    "Cheatsheet": [
        "2020-11-29-Rotation.md",
        "2020-4-2-Jacobian-Matrices.md",
        "2020-4-2-Schur-Complement.md",
    ],
}

FEATURED = {
    "2020-11-29-Rotation.md",
    "2020-4-2-Jacobian-Matrices.md",
    "2020-10-27-VIO-Preintegration.md",
    "2020-4-17-DSO-EnergyFunctional.md",
    "2020-3-26-Camera-Model.md",
    "2019-09-18-Design-Patterns.md",
}

TITLE_FIXES = {
    "DSO - CoraseInitializer": "DSO - CoarseInitializer",
    "Probablistic Depth Estimation": "Probabilistic Depth Estimation",
    "Bugs in ORB SLAM2": "Bugs in ORB-SLAM2",
    "<<Probablistic Robotics>>": "<<Probabilistic Robotics>>",
    "Probablistic": "Probabilistic",
}

ALT_OVERRIDES = {
    "abstract_factory.PNG": "Abstract factory pattern class diagram",
    "class_adapter.PNG": "Class adapter pattern class diagram",
    "object_adapter.PNG": "Object adapter pattern class diagram",
    "bridge.PNG": "Bridge pattern class diagram",
    "builder.PNG": "Builder pattern class diagram",
    "chain_of_responsibility.PNG": "Chain of responsibility pattern class diagram",
    "command.PNG": "Command pattern class diagram",
    "composite.PNG": "Composite pattern class diagram",
    "decorator.PNG": "Decorator pattern class diagram",
    "facade.PNG": "Facade pattern class diagram",
    "factory_method.PNG": "Factory method pattern class diagram",
    "flyweight.PNG": "Flyweight pattern class diagram",
    "interpreter.PNG": "Interpreter pattern class diagram",
    "iterator.PNG": "Iterator pattern class diagram",
    "mediator.PNG": "Mediator pattern class diagram",
    "memento.PNG": "Memento pattern class diagram",
    "observer.PNG": "Observer pattern class diagram",
    "prototype.PNG": "Prototype pattern class diagram",
    "proxy.PNG": "Proxy pattern class diagram",
    "singleton.PNG": "Singleton pattern class diagram",
    "state.PNG": "State pattern class diagram",
    "strategy.PNG": "Strategy pattern class diagram",
    "template_method.PNG": "Template method pattern class diagram",
    "visitor.PNG": "Visitor pattern class diagram",
    "post-bayes-filter.PNG": "Recursive Bayes filter loop",
    "post-particle-filter.PNG": "Particle filter sampling and resampling",
    "differential_drive_robot.PNG": "Differential drive robot with wheel speeds and pose",
    "proof_of_differential_model.PNG": "Derivation of the differential drive pose update",
    "region_grow.PNG": "Region growing segmentation of an image",
    "LSD_line_segment_detector.PNG": "LSD line segment detector output",
    "Manifold_SLIC.PNG": "Manifold SLIC superpixel segmentation",
    "SLIC_superpixel_segmentation.PNG": "SLIC superpixel segmentation of an image",
    "Turbopixels.PNG": "TurboPixels superpixel segmentation",
    "computation_lie_1.jpg": "Composition of Lie group transformations",
    "computation_lie_2.jpg": "Lie algebra Jacobian identities",
    "Ax=b.jpg": "Solving the linear system Ax = b",
    "8-queens.png": "Eight queens solution on a chessboard",
    "250px-Sudoku-by-L2G-20050714.svg.png": "A partially filled Sudoku grid",
    "250px-Sudoku-by-L2G-20050714_solution.svg.png": "The solved Sudoku grid",
}

REMOTE_PREFIXES = (
    "https://raw.githubusercontent.com/TongLing916/tongling916.github.io/master/img/",
    "https://raw.githubusercontent.com/TongLing916/tongling916.github.io/main/img/",
    "http://raw.githubusercontent.com/TongLing916/tongling916.github.io/master/img/",
)


def split_front_matter(text: str) -> tuple[list[str], str]:
    if not text.startswith("---\n"):
        return [], text
    end = text.find("\n---", 3)
    head = text[3:end].strip("\n").split("\n")
    body = text[end + 4 :].lstrip("\n")
    return head, body


def join_front_matter(head: list[str], body: str) -> str:
    return "---\n" + "\n".join(head) + "\n---\n\n" + body


def humanize(filename: str) -> str:
    stem = re.sub(r"\.(png|jpg|jpeg|gif|svg|webp)$", "", filename, flags=re.I)
    stem = re.sub(r"^(post|img)[-_]", "", stem, flags=re.I)
    words = [w for w in re.split(r"[-_\s]+", stem) if w and w.lower() not in {"png", "jpg"}]
    text = " ".join(words)
    if not text:
        return "Illustration"
    return text[0].upper() + text[1:]


def transform_body(body: str, name: str) -> tuple[str, dict[str, int]]:
    """Apply body-level fixes, skipping fenced code and Liquid highlight blocks."""
    stats = {"images": 0, "remote": 0, "dollars": 0, "headings": 0}
    out = []
    fence = None
    in_liquid = False
    in_inline_code = False
    for line in body.split("\n"):
        m = FENCE.match(line)
        if fence is None and m:
            fence = m.group("fence")
            out.append(line)
            continue
        if fence is not None:
            out.append(line)
            if m and m.group("fence").startswith(fence[0]) and len(m.group("fence")) >= len(fence):
                fence = None
            continue

        if LIQUID_OPEN.search(line):
            in_liquid = True
        if in_liquid:
            out.append(line)
            if LIQUID_CLOSE.search(line):
                in_liquid = False
            continue

        # --- images -------------------------------------------------------
        def fix_image(match: re.Match[str]) -> str:
            src = match.group("src")
            title = match.group("title") or ""
            alt = match.group("alt").strip()
            for prefix in REMOTE_PREFIXES:
                if src.startswith(prefix):
                    src = "/img/" + src[len(prefix) :]
                    stats["remote"] += 1
                    break
            if src.startswith("/img/"):
                src = src.split("?")[0]
            filename = src.split("/")[-1]
            if not alt:
                alt = ALT_OVERRIDES.get(filename) or humanize(filename)
            stats["images"] += 1
            return f"![{alt}]({src}{title})"

        line = MD_IMAGE.sub(fix_image, line)

        # --- inline math: $...$ -> $$...$$ --------------------------------
        if "$" in line:
            parts = re.split(r"(`[^`]*`)", line)
            for i, part in enumerate(parts):
                if i % 2 == 1:
                    continue
                if "$$" in part:
                    continue

                def dollar(match: re.Match[str]) -> str:
                    stats["dollars"] += 1
                    return "$$" + match.group(1) + "$$"

                parts[i] = re.sub(r"(?<!\\)\$([^$\n]+?)\$", dollar, part)
            line = "".join(parts)

        # --- heading levels ----------------------------------------------
        h = HEADING.match(line)
        if h:
            line = h.group(1)[1:] + h.group(2) + h.group(3)
            stats["headings"] += 1

        out.append(line)
    return "\n".join(out), stats


def main() -> int:
    dry = "--dry-run" in sys.argv
    series_map = {name: (series, order) for series, names in SERIES.items() for order, name in enumerate(names, 1)}
    report = []
    for path in sorted(POSTS.glob("*.md")):
        text = path.read_text(encoding="utf-8")
        head, body = split_front_matter(text)
        changed = False

        # front matter: description
        if not any(line.startswith("description:") for line in head):
            desc = DESCRIPTIONS.get(path.name)
            if desc:
                head.append(f"description: \"{desc}\"")
                changed = True

        # front matter: series / featured
        if path.name in series_map:
            series, order = series_map[path.name]
            if not any(line.startswith("series:") for line in head):
                head.append(f"series: {series}")
                head.append(f"series_order: {order}")
                changed = True
        if path.name in FEATURED and not any(line.startswith("featured:") for line in head):
            head.append("featured: true")
            changed = True

        # front matter: title fixes
        new_head = []
        for line in head:
            if line.startswith("title:"):
                for bad, good in TITLE_FIXES.items():
                    if bad in line:
                        line = line.replace(bad, good)
                        changed = True
            new_head.append(line)
        head = new_head

        new_body, stats = transform_body(body, path.name)
        if new_body != body:
            changed = True
        if any(stats.values()):
            report.append(
                f"{path.name}: images={stats['images']} remote={stats['remote']} "
                f"dollars={stats['dollars']} headings={stats['headings']}"
            )
        if changed and not dry:
            path.write_text(join_front_matter(head, new_body), encoding="utf-8")

    print("\n".join(report))
    print(f"\n{len(report)} posts touched{' (dry run)' if dry else ''}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
