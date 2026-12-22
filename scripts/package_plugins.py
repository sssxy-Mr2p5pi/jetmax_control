"""Build standalone EX archives from the JetMax plugin source directories."""
from pathlib import Path
from zipfile import ZIP_DEFLATED, ZipFile


ROOT = Path(__file__).resolve().parents[1]
PLUGINS = ('control/jetmax_joint', 'control/jetmax_basic_actions', 'control/jetmax_navigation')


def package_plugins(destination, *, include_legacy_worldstate=False):
    destination.mkdir(parents=True, exist_ok=True)
    folders = PLUGINS + (("perception/worldstate",) if include_legacy_worldstate else ())
    for folder in folders:
        source = ROOT / 'plugins' / folder
        target = destination / (source.name + '.zip')
        with ZipFile(target, 'w', compression=ZIP_DEFLATED) as archive:
            # Runtime modules, declarative resources and guides only. Never
            # package an installed instance's modified credentials or settings.
            files = [*source.rglob('*.py'), source / 'plugin.json']
            for name in ('config.json', 'guide.md', 'primitives.json', 'primitives.md', 'bindings.example.json'):
                if (source / name).is_file():
                    files.append(source / name)
            for file in sorted(files):
                archive.write(file, str(file.relative_to(source)))
        yield target


if __name__ == '__main__':
    for path in package_plugins(ROOT / 'dist'):
        print(path)
