"""Blender-native USD textures plus common constant MDL material parameters.

This does not execute arbitrary MDL graphs. Unsupported MDL is reported.
"""
from pathlib import Path
import hashlib
import re
import shutil

import bpy
from pxr import Usd, UsdShade


def prepare_materials(usd, imported, output):
    stage=Usd.Stage.Open(str(usd))
    for prim in stage.Traverse():
        if not prim.IsA(UsdShade.Material):
            continue
        material=bpy.data.materials.get(prim.GetName())
        if material is None:
            continue
        mdl=next((p for p in Usd.PrimRange(prim) if p.GetAttribute('info:mdl:sourceAsset').Get()),None)
        if mdl is None:
            continue
        asset=mdl.GetAttribute('info:mdl:sourceAsset').Get()
        identifier=mdl.GetAttribute('info:mdl:sourceAsset:subIdentifier').Get()
        family=str(identifier or Path(asset.path).stem).lower()
        if family not in ('omnipbr','omniglass','clear_glass'):
            print(f'[materials] Unsupported MDL {family}; Blender imported preview is retained: {prim.GetPath()}',flush=True)
            continue
        material.use_nodes=True
        nodes,links=material.node_tree.nodes,material.node_tree.links
        shader=next((n for n in nodes if n.type=='BSDF_PRINCIPLED'),None)
        if shader is None:
            shader=nodes.new('ShaderNodeBsdfPrincipled')
            out=next((n for n in nodes if n.type=='OUTPUT_MATERIAL'),None) or nodes.new('ShaderNodeOutputMaterial')
            links.new(shader.outputs['BSDF'],out.inputs['Surface'])
        values={a.GetBaseName():a.Get() for a in mdl.GetAttributes() if a.GetName().startswith('inputs:')}
        if asset.resolvedPath and Path(asset.resolvedPath).is_file():
            text=Path(asset.resolvedPath).read_text(encoding='utf-8',errors='replace')
            text=re.sub(r'/\*.*?\*/|//[^\n]*','',text,flags=re.S)
            for key in ('glass_ior','frosting_roughness','roughness_constant','metallic_constant'):
                match=re.search(r'\b'+key+r'\s*:\s*([\d.eE+-]+)f?',text)
                if match and key not in values:
                    values[key]=float(match.group(1))
        for key,socket in (('roughness_constant','Roughness'),('metallic_constant','Metallic'),
                           ('glass_ior','IOR'),('frosting_roughness','Roughness')):
            if key in values and values[key] is not None:
                shader.inputs[socket].default_value=float(values[key])
        color=values.get('diffuse_color_constant',values.get('glass_color'))
        if color is not None:
            shader.inputs['Base Color'].default_value=(*tuple(color)[:3],1.)
        if family in ('clear_glass','omniglass'):
            transmission=shader.inputs.get('Transmission Weight') or shader.inputs.get('Transmission')
            if transmission is not None:
                transmission.default_value=1.
            print('[materials] Blender approximation of MDL glass; use Cycles for transmission.',flush=True)
    # Copy every image used by the imported materials. The source USD and
    # original images remain read-only; exported MTLs can now be relative.
    texture_root=Path(output)/'images'/'textures'
    texture_root.mkdir(parents=True,exist_ok=True)
    images={n.image for obj in imported if obj.type=='MESH' for slot in obj.material_slots if slot.material and slot.material.use_nodes
            for n in slot.material.node_tree.nodes if n.type=='TEX_IMAGE' and n.image is not None}
    for image in images:
        source=Path(bpy.path.abspath(image.filepath))
        digest=hashlib.sha256(str(source).encode('utf-8')).hexdigest()[:12]
        destination=texture_root/(digest+'_'+(source.name or image.name+'.png'))
        if source.is_file():
            shutil.copy2(source,destination)
        elif image.packed_file:
            image.filepath_raw=str(destination)
            image.save()
        else:
            raise FileNotFoundError(f'USD texture does not resolve: {source}')
        image.filepath=str(destination)


def fix_relative_textures(root, images):
    """Normalize MTL maps after temporary GT assets are moved to final paths."""
    import os
    lookup={p.name:p for p in Path(images).rglob('*') if p.is_file()}
    for path in Path(root).rglob('*.mtl'):
        lines=[]
        for line in path.read_text(encoding='utf-8',errors='replace').splitlines():
            fields=line.strip().split(maxsplit=1)
            if len(fields)==2 and fields[0].lower().startswith(('map_','bump','norm','disp')):
                # Blender exports image filenames without map options here.
                raw=fields[1].strip('"').replace('\\','/')
                name=Path(raw).name
                if name in lookup:
                    line=fields[0]+' '+Path(os.path.relpath(lookup[name],path.parent)).as_posix()
            lines.append(line)
        path.write_text('\n'.join(lines)+'\n',encoding='utf-8')
