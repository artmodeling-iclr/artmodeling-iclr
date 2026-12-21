"""Runs with Blender's bundled pxr to check whether an asset folder is portable."""
from pathlib import Path
import re
import sys
from pxr import Sdf, Usd, UsdUtils


def check(path):
    root=path.resolve().parent
    layers,assets,unresolved=UsdUtils.ComputeAllDependencies(Sdf.AssetPath(str(path.resolve())))
    errors=[]
    builtin={'OmniGlass.mdl','OmniPBR.mdl','OmniSurface.mdl'}
    for missing in unresolved:
        if str(missing) not in builtin:
            errors.append('unresolved: '+str(missing))
    for item in list(assets)+[layer.realPath for layer in layers if layer.realPath]:
        p=Path(str(item)).resolve()
        if not p.is_relative_to(root):
            errors.append('dependency outside usd/: '+str(item))
    stage=Usd.Stage.Open(str(path.resolve()))
    if not stage:
        raise ValueError('Cannot open USD')
    def is_absolute(value):
        return value.startswith(('/', '\\')) or re.match(r'^[A-Za-z]:|^[A-Za-z]+://',value)
    for layer in layers:
        for reference in list(layer.subLayerPaths)+list(layer.GetExternalReferences()):
            if is_absolute(str(reference)):
                errors.append('absolute reference: '+str(reference))
    for prim in stage.Traverse():
        for attr in prim.GetAttributes():
            if attr.GetTypeName()==Sdf.ValueTypeNames.Asset:
                asset=attr.Get()
                if asset and is_absolute(asset.path):
                    errors.append(f'absolute asset on {prim.GetPath()}: {asset.path}')
    if errors:
        raise ValueError('USD is not self-contained:\n'+'\n'.join(sorted(set(errors))))
    print(f'PASS: {len(layers)} layers and {len(assets)} assets resolve inside usd/; no absolute asset references')


if __name__=='__main__':
    check(Path(sys.argv[sys.argv.index('--')+1]))
