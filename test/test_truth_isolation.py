"""Static isolation check (E-04): zero ground-truth references in tracker/critic/nav."""
import ast
from pathlib import Path
import re

PKG_ROOT = Path(__file__).resolve().parents[1]

PYTHON_ONLINE_FILES = (
    'scripts/scan_obstacle_tracker.py',
    'scripts/scan_tracker_core.py',
    'launch/simulation_navigation.launch.py',
)
CPP_ONLINE_FILES = (
    'src/tracked_obstacle_critic.cpp',
    'include/oit_deliverybot_sim/tracked_obstacle_cost.hpp',
)
FORBIDDEN_PATTERNS = (
    '/evaluation',
    'ground_truth',
    'obstacle_truth',
    'tracking_errors',
    'truth_x_m',
    'truth_y_m',
    'truth_vx_mps',
    'truth_vy_mps',
)


def strip_cpp_comments(source):
    """Remove C/C++ block and line comments while preserving code tokens and literals."""
    no_block = re.sub(r'/\*.*?\*/', '', source, flags=re.DOTALL)
    return re.sub(r'//.*', '', no_block)


def python_code_tokens(path):
    """Yield non-docstring string literals, identifiers, and import names from a Python file."""
    tree = ast.parse(path.read_text(encoding='utf-8'), filename=str(path))
    doc_nodes = set()
    for node in ast.walk(tree):
        if isinstance(node, (ast.Module, ast.FunctionDef, ast.AsyncFunctionDef, ast.ClassDef)):
            if (node.body and isinstance(node.body[0], ast.Expr)
                    and isinstance(node.body[0].value, ast.Constant)
                    and isinstance(node.body[0].value.value, str)):
                doc_nodes.add(node.body[0].value)

    for node in ast.walk(tree):
        if isinstance(node, ast.Constant) and isinstance(node.value, str):
            if node not in doc_nodes:
                yield node.lineno, node.value
        elif isinstance(node, ast.Name):
            yield node.lineno, node.id
        elif isinstance(node, ast.Attribute):
            yield node.lineno, node.attr
        elif isinstance(node, ast.Import):
            for alias in node.names:
                yield node.lineno, alias.name
        elif isinstance(node, ast.ImportFrom) and node.module:
            yield node.lineno, node.module


def test_python_online_modules_have_no_truth_references():
    """Ensure online tracker and navigation launch never reference evaluation/truth inputs."""
    violations = []
    for rel in PYTHON_ONLINE_FILES:
        path = PKG_ROOT / rel
        assert path.is_file(), f'Missing expected online module: {rel}'
        for lineno, token in python_code_tokens(path):
            lower = token.lower()
            for pat in FORBIDDEN_PATTERNS:
                if pat in lower:
                    violations.append(f'{rel}:{lineno} matched "{pat}" in {token!r}')
    assert not violations, 'Truth leakage detected:\n' + '\n'.join(violations)


def test_cpp_critic_sources_have_no_truth_references():
    """Ensure C++ MPPI critic and cost headers never reference evaluation/truth inputs."""
    violations = []
    for rel in CPP_ONLINE_FILES:
        path = PKG_ROOT / rel
        assert path.is_file(), f'Missing expected C++ source: {rel}'
        code = strip_cpp_comments(path.read_text(encoding='utf-8')).lower()
        for pat in FORBIDDEN_PATTERNS:
            if pat in code:
                violations.append(f'{rel} matched "{pat}"')
    assert not violations, 'Truth leakage detected:\n' + '\n'.join(violations)
