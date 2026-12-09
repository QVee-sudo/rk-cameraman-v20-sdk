"""Read-only source syntax/literal Node import checks; no milestone SHA manifest."""
from pathlib import Path
import ast
import json
import re

ROOT = Path(__file__).resolve().parents[2]
sources = sorted(p for folder in [ROOT / 'src', ROOT / 'examples']
                 for p in folder.rglob('*') if p.suffix in ['.py', '.mjs'])
python_count = node_count = imports = 0
for path in sources:
    raw = path.read_bytes()
    if path.suffix == '.py':
        ast.parse(raw, filename=str(path))
        python_count += 1
    else:
        node_count += 1
        for rel in re.findall(r"(?:from\s*|import\s*\(|import\s*)['\"]([^'\"]+)['\"]", raw.decode('utf8')):
            if rel.startswith('.'):
                dependency = (path.parent / rel).resolve()
                if not dependency.is_relative_to(ROOT) or not dependency.is_file():
                    raise ValueError(f'Missing/outside literal Node dependency: {path}: {rel}')
                imports += 1
print(json.dumps(dict(passed=True, pythonSources=python_count, nodeSources=node_count,
                      literalRelativeImports=imports, physics=0, NN=0,
                      checks='Python AST and literal Node relative files; not runtime or deployment verification')))
