"""Generate an original two-body USD for integration tests (no third-party assets)."""
from pathlib import Path
import sys
import bpy
from pxr import Usd, UsdGeom, UsdShade, UsdPhysics, Sdf, Gf


def main(folder):
    folder.mkdir(parents=True)
    stage=Usd.Stage.CreateNew(str(folder/'model.usda'))
    UsdGeom.SetStageUpAxis(stage,'Z'); UsdGeom.SetStageMetersPerUnit(stage,1.)
    root=UsdGeom.Xform.Define(stage,'/root');stage.SetDefaultPrim(root.GetPrim())
    faces=[0,1,2,3, 4,7,6,5, 0,4,5,1, 1,5,6,2, 2,6,7,3, 4,0,3,7]
    def box(name,center,scale,color):
        body=UsdGeom.Xform.Define(stage,'/root/'+name)
        UsdPhysics.RigidBodyAPI.Apply(body.GetPrim())
        mesh=UsdGeom.Mesh.Define(stage,body.GetPath().AppendChild('Mesh'))
        mesh.CreatePointsAttr([Gf.Vec3f(*(center[i]+scale[i]*v[i]/2 for i in range(3)))
                              for v in [(-1,-1,-1),(1,-1,-1),(1,1,-1),(-1,1,-1),(-1,-1,1),(1,-1,1),(1,1,1),(-1,1,1)]])
        mesh.CreateFaceVertexCountsAttr([4]*6);mesh.CreateFaceVertexIndicesAttr(faces)
        mesh.CreateSubdivisionSchemeAttr('none')
        UsdGeom.PrimvarsAPI(mesh).CreatePrimvar(
            'st',Sdf.ValueTypeNames.TexCoord2fArray,UsdGeom.Tokens.faceVarying
        ).Set([(0.,0.),(1.,0.),(1.,1.),(0.,1.)]*6)
        material=UsdShade.Material.Define(stage,'/root/Materials/'+name)
        shader=UsdShade.Shader.Define(stage,material.GetPath().AppendChild('Shader'))
        shader.CreateIdAttr('UsdPreviewSurface')
        shader.CreateInput('diffuseColor',Sdf.ValueTypeNames.Color3f).Set(color)
        shader.CreateInput('roughness',Sdf.ValueTypeNames.Float).Set(.6)
        # Keep the fixture self-contained while exercising the real texture
        # export pipeline. Both bodies still have the same solid colors.
        image=bpy.data.images.new('fixture_'+name,width=2,height=2,alpha=False)
        image.pixels=list((*color,1.))*4
        image.filepath_raw=str(folder/(name+'.png'));image.file_format='PNG';image.save()
        bpy.data.images.remove(image)
        uv=UsdShade.Shader.Define(stage,material.GetPath().AppendChild('UV'))
        uv.CreateIdAttr('UsdPrimvarReader_float2')
        uv.CreateInput('varname',Sdf.ValueTypeNames.Token).Set('st')
        uv.CreateOutput('result',Sdf.ValueTypeNames.Float2)
        texture=UsdShade.Shader.Define(stage,material.GetPath().AppendChild('Texture'))
        texture.CreateIdAttr('UsdUVTexture')
        texture.CreateInput('file',Sdf.ValueTypeNames.Asset).Set(Sdf.AssetPath(name+'.png'))
        texture.CreateInput('st',Sdf.ValueTypeNames.Float2).ConnectToSource(uv.ConnectableAPI(),'result')
        texture.CreateOutput('rgb',Sdf.ValueTypeNames.Float3)
        shader.GetInput('diffuseColor').ConnectToSource(texture.ConnectableAPI(),'rgb')
        material.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(),'surface')
        UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(material)
    box('Base',(0,.18,.45),(.9,.25,.9),(.1,.25,.7))
    box('Door',(.4,-.05,.5),(.8,.06,.75),(.7,.12,.08))
    joint=UsdPhysics.RevoluteJoint.Define(stage,'/root/Hinge')
    joint.CreateBody0Rel().SetTargets(['/root/Base']);joint.CreateBody1Rel().SetTargets(['/root/Door'])
    joint.CreateAxisAttr('Z');joint.CreateLowerLimitAttr(0.);joint.CreateUpperLimitAttr(55.)
    joint.CreateLocalPos0Attr((0,-.05,.5));joint.CreateLocalPos1Attr((0,-.05,.5))
    stage.GetRootLayer().Save()


if __name__=='__main__':
    main(Path(sys.argv[sys.argv.index('--')+1]))
