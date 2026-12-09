"""Static integrity check (E-08): compile scripts/launch and verify static config paths."""
import ast
from pathlib import Path
import py_compile

PKG_ROOT = Path(__file__).resolve().parents[1]
CONFIG_SUFFIXES = ('.yaml', '.yml', '.sdf', '.rviz', '.xml', '.bt', '.pgm')


def extract_static_config_refs(launch_path):
    """Collect static config file paths joined via os.path.join or Path '/' in launch files."""
    tree = ast.parse(launch_path.read_text(encoding='utf-8'), filename=str(launch_path))
    refs = []

    for node in ast.walk(tree):
        # Pattern 1: os.path.join(..., 'config', 'foo.yaml')
        if (isinstance(node, ast.Call)
                and isinstance(node.func, ast.Attribute)
                and node.func.attr == 'join'):
            parts = [
                arg.value for arg in node.args
                if isinstance(arg, ast.Constant) and isinstance(arg.value, str)
            ]
            if parts and parts[-1].endswith(CONFIG_SUFFIXES):
                refs.append(Path(*parts))

        # Pattern 2: expr / 'config/simulation/corridor.yaml' or config / 'nav2.yaml'
        if (isinstance(node, ast.BinOp)
                and isinstance(node.op, ast.Div)
                and isinstance(node.right, ast.Constant)
                and isinstance(node.right.value, str)):
            rhs = node.right.value
            if rhs.endswith(CONFIG_SUFFIXES):
                if rhs.startswith('config/'):
                    refs.append(Path(rhs))
                elif isinstance(node.left, ast.Name) and node.left.id == 'config':
                    refs.append(Path('config/simulation') / rhs)
    return refs


def test_all_scripts_and_launch_files_compile_cleanly(tmp_path):
    """Verify every Python script and launch file parses and compiles without syntax errors."""
    targets = sorted((PKG_ROOT / 'scripts').glob('*.py')) + sorted(
        (PKG_ROOT / 'launch').glob('*.py'))
    assert targets, 'Expected scripts/*.py and launch/*.py files'
    for path in targets:
        ast.parse(path.read_text(encoding='utf-8'), filename=str(path))
        cfile = tmp_path / (path.name + 'c')
        py_compile.compile(str(path), cfile=str(cfile), doraise=True)


def test_launch_static_config_references_exist():
    """Verify every static config/yaml/sdf/xml path referenced by launch/*.py exists."""
    launch_files = sorted((PKG_ROOT / 'launch').glob('*.py'))
    assert launch_files, 'Expected launch/*.py files'
    checked = 0
    missing = []
    for launch_path in launch_files:
        for rel in extract_static_config_refs(launch_path):
            checked += 1
            if not (PKG_ROOT / rel).is_file():
                missing.append(f'{launch_path.name} -> {rel}')
    assert checked > 0, 'Expected at least one static config reference in launch/*.py'
    assert not missing, 'Missing config files referenced by launch:\n' + '\n'.join(missing)
