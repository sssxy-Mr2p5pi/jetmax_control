"""Package the AstrBot host tool separately from EX control and perception plugins."""
from pathlib import Path
from zipfile import ZipFile, ZIP_DEFLATED

ROOT=Path(__file__).resolve().parents[1]
PLUGIN='astrbot_plugin_jetmax_tools'

def package_upper(destination):
    source=ROOT/'plugins'/'astrbot'/PLUGIN
    destination.mkdir(parents=True,exist_ok=True)
    target=destination/(PLUGIN+'.zip')
    with ZipFile(target,'w',compression=ZIP_DEFLATED) as archive:
        for name in ('main.py','camera.py','upper_tools.py','trial_channel.py','metadata.yaml'):
            archive.write(source/name,PLUGIN+'/'+name)
    return target

if __name__=='__main__':
    print(package_upper(ROOT/'dist'))
