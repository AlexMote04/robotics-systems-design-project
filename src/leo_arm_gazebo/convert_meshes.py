"""Bake COLLADA instance nodes and unit transforms into interoperable OBJ files."""
from pathlib import Path
import subprocess
import shutil

def convert(source,dest):
    dest.parent.mkdir(parents=True,exist_ok=True)
    if not dest.exists() or dest.stat().st_mtime<max(source.stat().st_mtime,(Path(__file__).parent/'flatten_mesh').stat().st_mtime):
        subprocess.run([str(Path(__file__).parent/'flatten_mesh'),str(source),str(dest)],check=True)
    for texture in source.parent.glob('*.png'):
        shutil.copy2(texture,dest.parent/texture.name)
    return dest
