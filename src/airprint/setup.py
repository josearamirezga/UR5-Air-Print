from pathlib import Path
from setuptools import setup
files = [("share/ament_index/resource_index/packages", ["resource/airprint"]), ("share/airprint", ["package.xml"])]
for folder in ("assets", "launch", "config"):
    for d in [Path(folder), *Path(folder).rglob("*")]:
        if d.is_dir():
            items = [str(p) for p in d.iterdir() if p.is_file() and p.suffix != ".pyc"]
            if items: files.append((f"share/airprint/{d}", items))
setup(name="airprint",version="0.2.0",packages=["airprint"],data_files=files,entry_points={"console_scripts":["server=airprint.server:main","operator=airprint.operator:main","submit=airprint.submit:main"]})
