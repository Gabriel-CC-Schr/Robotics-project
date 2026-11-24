"""Prepare the selected world's Fuel models before any simulator/ROS launch.

The runners mount a persistent /root/.gz/fuel volume. Only models with a checked
receipt are reused. Failed/incomplete versions are moved aside, never deleted.
"""
import argparse
from dataclasses import dataclass
import json
from pathlib import Path
import shutil
import subprocess
import time
from urllib.parse import unquote, urlsplit
import xml.etree.ElementTree as ET

RECEIPT = '.checkpoint-ready.json'


@dataclass(frozen=True)
class Asset:
    url: str
    owner: str
    name: str
    version: str = ''

    @property
    def key(self):
        return f'{self.owner.lower()}/{self.name.lower()}/{self.version}'


def world_assets(world):
    found = {}
    for element in ET.parse(world).getroot().findall('.//include/uri'):
        url = (element.text or '').strip()
        parsed = urlsplit(url)
        if parsed.hostname != 'fuel.gazebosim.org':
            continue
        parts = unquote(parsed.path).strip('/').split('/')
        if (len(parts) not in (4, 5) or parts[0] != '1.0' or parts[2] != 'models'
                or any(part in ('', '.', '..') for part in parts)
                or (len(parts) == 5 and not parts[4].isdigit())):
            raise ValueError('Unsupported Fuel include: ' + url)
        # Fuel's model parser retains percent escapes in the model/cache name.
        # Preserve spaces in one subprocess argument; Fuel handles HTTP escaping.
        download_url = parsed._replace(path=unquote(parsed.path)).geturl()
        asset = Asset(download_url, parts[1], parts[3], parts[4] if len(parts) == 5 else '')
        found[asset.key] = asset
    return list(found.values())


def versions(cache, asset):
    base = cache / 'fuel.gazebosim.org' / asset.owner.lower() / 'models' / asset.name.lower()
    if not base.exists():
        return []
    return sorted((p for p in base.iterdir() if p.is_dir() and p.name.isdigit()
                   and (not asset.version or p.name == asset.version)),
                  key=lambda p: int(p.name), reverse=True)


def inventory(directory):
    return {str(p.relative_to(directory)): p.stat().st_size for p in directory.rglob('*')
            if p.is_file() and p.name != RECEIPT and p.suffix != '.zip'}


def validate_model(directory, asset):
    config = ET.parse(directory / 'model.config').getroot()
    sdf_files = [(entry.text or '').strip() for entry in config.findall('sdf')]
    if not sdf_files:
        raise ValueError('model.config has no SDF file')
    for name in sdf_files:
        sdf = directory / name
        tree = ET.parse(sdf).getroot()
        own_names = {asset.name.lower()} | {m.get('name', '').lower() for m in tree.findall('model')}
        for element in tree.findall('.//uri'):
            uri = (element.text or '').strip()
            if uri.startswith('model://'):
                model, _, relative = uri[len('model://'):].partition('/')
                if model.lower() not in own_names:
                    continue
                path = directory / unquote(relative)
            elif '://' not in uri:
                path = sdf.parent / unquote(uri)
            else:
                continue
            if not path.exists():
                raise ValueError('Missing referenced model file: ' + str(path.relative_to(directory)))
    return inventory(directory)


def ready(directory, asset):
    try:
        receipt = json.loads((directory / RECEIPT).read_text())
        return receipt['asset'] == asset.key and receipt['files'] == validate_model(directory, asset)
    except (OSError, ValueError, KeyError, ET.ParseError):
        return False


def prepare_asset(asset, cache, download, attempts=2):
    candidates = versions(cache, asset)
    for path in candidates:
        if ready(path, asset):
            return path, True
    for attempt in range(1, attempts + 1):
        for path in versions(cache, asset):
            # Isolate failed partial extraction before asking Fuel to download.
            destination = cache / '.checkpoint-incomplete' / str(time.time_ns())
            destination.parent.mkdir(parents=True, exist_ok=True)
            shutil.move(str(path), str(destination))
        print(f'  Download {asset.owner}/{asset.name}, attempt {attempt}/{attempts}', flush=True)
        try:
            download(asset.url)
            candidates = versions(cache, asset)
            if not candidates:
                raise ValueError('Fuel returned without creating a cached model version')
            path = candidates[0]
            files = validate_model(path, asset)
            (path / RECEIPT).write_text(json.dumps({'asset': asset.key, 'files': files}, indent=2) + '\n')
            return path, False
        except (OSError, ValueError, RuntimeError, ET.ParseError, subprocess.SubprocessError) as error:
            print(f'  Asset not ready: {error}', flush=True)
    raise RuntimeError(f'Could not prepare {asset.owner}/{asset.name}. '
                       'No simulation started. Inspect the asset error above; verified models remain cached.')


def resolve_world(stem):
    candidate = Path(stem + '.sdf')
    if candidate.is_file():
        return candidate
    if not candidate.is_absolute():
        from ament_index_python.packages import get_package_share_directory
        candidate = Path(get_package_share_directory('clearpath_gz')) / 'worlds' / candidate
        if candidate.is_file():
            return candidate
    raise ValueError(f'Cannot prepare world {stem!r}; use a valid world file stem')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('launch_arguments', nargs='*')
    args = parser.parse_args()
    stem = '/warehouse_sim/worlds/clearpath_warehouse'
    for argument in args.launch_arguments:
        if argument.startswith('world:='):
            stem = argument[len('world:='):]
    try:
        assets = world_assets(resolve_world(stem))
        cache = Path.home() / '.gz/fuel'
        cache.mkdir(parents=True, exist_ok=True)
        print(f'Preparing {len(assets)} world Fuel models before starting Gazebo; cache: {cache}', flush=True)
        def download(url):
            result = subprocess.run(['gz', 'fuel', 'download', '--url', url, '--jobs', '1'],
                                    capture_output=True, text=True, timeout=90)
            if result.returncode:
                # Avoid dumping referral/signed download URLs into the terminal.
                raise RuntimeError(f'Fuel download exited with status {result.returncode}')
        for index, asset in enumerate(assets, 1):
            print(f'[{index}/{len(assets)}] {asset.owner}/{asset.name}', flush=True)
            _, cached = prepare_asset(asset, cache, download)
            print('  Verified cache' if cached else '  Download verified and saved', flush=True)
        print('World Fuel models ready. Starting robot preparation next.', flush=True)
    except (OSError, ValueError, RuntimeError, ET.ParseError, subprocess.SubprocessError) as error:
        raise SystemExit(str(error))


if __name__ == '__main__':
    main()
