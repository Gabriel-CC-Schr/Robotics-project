"""Extend Clearpath spawner timeouts inside a disposable simulation container.

Only controller_manager/spawner argument lists change. Controller names,
conditions, remappings, and hardware configuration remain with Clearpath.
"""
import ast
from pathlib import Path


def configure(source):
    tree = ast.parse(source)
    lines = source.splitlines(keepends=True)
    offsets = [0]
    for line in lines:
        offsets.append(offsets[-1] + len(line))
    replacements = []
    found = 0
    for node in ast.walk(tree):
        if not isinstance(node, ast.Call):
            continue
        values = {kw.arg: kw.value for kw in node.keywords}
        if not all(isinstance(values.get(key), ast.Constant) and values[key].value == value
                   for key, value in (('package', 'controller_manager'), ('executable', 'spawner'))):
            continue
        found += 1
        args = values.get('arguments')
        if args is None:
            raise ValueError('Spawner has no explicit arguments; inspect this Clearpath version')
        flags = {n.value for n in ast.walk(args) if isinstance(n, ast.Constant)
                 and isinstance(n.value, str)}
        if '--switch-timeout' in flags or '--service-call-timeout' in flags:
            if not (isinstance(args, ast.BinOp) and isinstance(args.op, ast.Add)
                    and isinstance(args.left, ast.List)
                    and ast.literal_eval(args.left) ==
                    ['--switch-timeout', '60', '--service-call-timeout', '90']):
                raise ValueError('Spawner already has different timeout settings; inspect before changing')
            continue
        start = offsets[args.lineno - 1] + args.col_offset
        end = offsets[args.end_lineno - 1] + args.end_col_offset
        replacement = "['--switch-timeout', '60', '--service-call-timeout', '90'] + (" + source[start:end] + ')'
        replacements.append((start, end, replacement))
    if not found:
        raise ValueError('No Clearpath spawner calls found; refusing an unverified launch change')
    for start, end, replacement in sorted(replacements, reverse=True):
        source = source[:start] + replacement + source[end:]
    ast.parse(source)
    return source


def main():
    if not Path('/.dockerenv').exists():
        raise SystemExit('Run only inside the disposable Docker simulation container')
    from ament_index_python.packages import get_package_share_directory
    path = Path(get_package_share_directory('clearpath_control')) / 'launch/control.launch.py'
    original = path.read_text()
    updated = configure(original)
    if updated != original:
        backup = path.with_suffix('.py.checkpoint-original')
        if not backup.exists():
            backup.write_text(original)
        path.write_text(updated)
    print('Clearpath controller activation timeout: 60s; service timeout: 90s', flush=True)


if __name__ == '__main__':
    main()
