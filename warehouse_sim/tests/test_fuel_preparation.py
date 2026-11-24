"""Exercise asset preparation with fake downloads; no network, Docker or Gazebo."""
import importlib.util
from pathlib import Path
import tempfile
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock, patch

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location('fuel_preparation', ROOT / 'docker/prepare_fuel.py')
fuel = importlib.util.module_from_spec(spec)
spec.loader.exec_module(fuel)


class FuelPreparationTests(unittest.TestCase):
    def model(self, cache, asset):
        folder = cache / 'fuel.gazebosim.org' / asset.owner.lower() / 'models' / asset.name.lower() / '1'
        folder.mkdir(parents=True, exist_ok=True)
        (folder / 'model.config').write_text('<model><sdf version="1.7">model.sdf</sdf></model>')
        (folder / 'model.sdf').write_text('<sdf version="1.7"><model name="widget"><link name="base">'
            '<visual name="box"><geometry><mesh><uri>model://widget/meshes/box.dae</uri></mesh>'
            '</geometry></visual></link></model></sdf>')
        (folder / 'meshes').mkdir(exist_ok=True)
        (folder / 'meshes/box.dae').write_text('test mesh payload')
        return folder

    def test_world_deduplicates_nine_models_and_ignores_commented_scenery(self):
        assets = fuel.world_assets(ROOT / 'worlds/clearpath_warehouse.sdf')
        self.assertEqual(len(assets), 9)
        self.assertEqual(len({a.key for a in assets}), 9)
        self.assertNotIn('pallet_box_mobile', [a.name for a in assets])
        female = next(a for a in assets if a.name == 'Casual female')
        self.assertIn('Casual female', female.url)
        self.assertNotIn('%20', female.url)

    def test_main_passes_spaced_model_name_intact_to_fuel(self):
        for name in ('Jersey Barrier', 'Jersey%20Barrier'):
            with self.subTest(uri_name=name), tempfile.TemporaryDirectory() as output:
                home = Path(output)
                world = home / 'world.sdf'
                world.write_text('<sdf version="1.7"><world name="test"><include><uri>'
                    f'https://fuel.gazebosim.org/1.0/OpenRobotics/models/{name}'
                    '</uri></include></world></sdf>')
                asset = fuel.world_assets(world)[0]
                def download(command, **kwargs):
                    self.assertEqual(command, ['gz', 'fuel', 'download', '--url',
                        'https://fuel.gazebosim.org/1.0/OpenRobotics/models/Jersey Barrier', '--jobs', '1'])
                    self.model(home / '.gz/fuel', asset)
                    return NS(returncode=0)
                with patch('sys.argv', ['prepare_fuel.py', 'world:=' + str(world.with_suffix(''))]), \
                     patch.object(fuel.Path, 'home', return_value=home), \
                     patch.object(fuel.subprocess, 'run', side_effect=download) as run:
                    fuel.main()
                    fuel.main()
                run.assert_called_once()

    def test_main_prepares_last_world_override_and_preserves_other_arguments(self):
        with tempfile.TemporaryDirectory() as output, \
             patch('sys.argv', ['prepare_fuel.py', 'world:=/tmp/first', 'x2:=4.0', 'world:=/tmp/last']), \
             patch.object(fuel.Path, 'home', return_value=Path(output)), \
             patch.object(fuel, 'resolve_world', return_value=Path('/tmp/last.sdf')) as resolve, \
             patch.object(fuel, 'world_assets', return_value=[]) as assets, \
             patch.object(fuel.subprocess, 'run') as download:
            fuel.main()
            resolve.assert_called_once_with('/tmp/last')
            assets.assert_called_once_with(Path('/tmp/last.sdf'))
            download.assert_not_called()

    def test_prepared_model_is_reused_without_network_download(self):
        asset = fuel.Asset('https://fuel.gazebosim.org/1.0/Owner/models/Widget', 'Owner', 'Widget')
        with tempfile.TemporaryDirectory() as output:
            cache = Path(output)
            download = Mock(side_effect=lambda url: self.model(cache, asset))
            folder, cached = fuel.prepare_asset(asset, cache, download)
            self.assertFalse(cached)
            folder_again, cached = fuel.prepare_asset(asset, cache, download)
            self.assertTrue(cached)
            self.assertEqual(folder, folder_again)
            download.assert_called_once()

    def test_missing_cached_mesh_is_preserved_then_downloaded_again(self):
        asset = fuel.Asset('https://fuel.gazebosim.org/1.0/Owner/models/Widget', 'Owner', 'Widget')
        with tempfile.TemporaryDirectory() as output:
            cache = Path(output)
            download = Mock(side_effect=lambda url: self.model(cache, asset))
            folder, _ = fuel.prepare_asset(asset, cache, download)
            (folder / 'meshes/box.dae').unlink()
            new_folder, cached = fuel.prepare_asset(asset, cache, download)
            self.assertFalse(cached)
            self.assertTrue((new_folder / 'meshes/box.dae').exists())
            self.assertEqual(download.call_count, 2)
            self.assertTrue(list((cache / '.checkpoint-incomplete').glob('*/model.config')))

    def test_failed_partial_download_is_preserved_before_retry(self):
        asset = fuel.Asset('https://fuel.gazebosim.org/1.0/Owner/models/Widget', 'Owner', 'Widget')
        with tempfile.TemporaryDirectory() as output:
            cache = Path(output)
            calls = []
            def download(url):
                calls.append(url)
                folder = self.model(cache, asset)
                if len(calls) == 1:
                    (folder / 'model.sdf').write_text('broken partial extraction')
                    raise RuntimeError('connection reset')
            folder, cached = fuel.prepare_asset(asset, cache, download)
            self.assertFalse(cached)
            self.assertEqual(len(calls), 2)
            self.assertTrue(fuel.ready(folder, asset))
            partial = next((cache / '.checkpoint-incomplete').glob('*/model.sdf'))
            self.assertEqual(partial.read_text(), 'broken partial extraction')

    def test_repeated_download_failure_stops_with_clear_error(self):
        asset = fuel.Asset('https://fuel.gazebosim.org/1.0/Owner/models/Widget', 'Owner', 'Widget')
        with tempfile.TemporaryDirectory() as output:
            download = Mock(side_effect=RuntimeError('network unavailable'))
            with self.assertRaisesRegex(RuntimeError, 'No simulation started'):
                fuel.prepare_asset(asset, Path(output), download)
            self.assertEqual(download.call_count, 2)

    def test_download_with_missing_referenced_file_cannot_be_marked_ready(self):
        asset = fuel.Asset('https://fuel.gazebosim.org/1.0/Owner/models/Widget', 'Owner', 'Widget')
        with tempfile.TemporaryDirectory() as output:
            cache = Path(output)
            def download(url):
                folder = self.model(cache, asset)
                (folder / 'meshes/box.dae').unlink()
            with self.assertRaisesRegex(RuntimeError, 'No simulation started'):
                fuel.prepare_asset(asset, cache, download)
            self.assertFalse(any(cache.rglob(fuel.RECEIPT)))
