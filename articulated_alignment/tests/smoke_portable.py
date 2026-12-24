"""Relocation + Blender integration test. Run with --blender /path/to/blender."""
from pathlib import Path
import argparse
import json
import os
import shutil
import subprocess
import sys
import tempfile


def worker(project, blender):
    import numpy as np
    sys.path.insert(0,str(project/'src'))
    import project_config as config
    import gt_refine_core as core
    import gt_export_core as exporter
    root=project/'data'/'fixture'; root.mkdir(parents=True)
    config_path=project/'config.json'
    config_path.write_text(json.dumps({'data_root':'data','blender':blender,'frames_per_state':2}),encoding='utf-8')
    config.configure(config_path)
    def run(script,*args):
        result=subprocess.run([blender,'--background','--factory-startup','--python-exit-code','1',
                               '--python',str(script),'--',*map(str,args)],stdout=subprocess.PIPE,stderr=subprocess.STDOUT,
                              text=True,encoding='utf-8',errors='replace')
        if result.returncode:
            print(result.stdout,flush=True)
            raise RuntimeError('Blender integration command failed')
        return result.stdout
    run(project/'tests/build_fixture_blender.py',root/'usd')
    source=root/'usd/model.usda'
    joint=dict(joint_index=1,joint_name='Hinge',joint_type='r',moving_body='body1',low=0.,up=55.)
    params=core.RefineParams(q_start=0.,q_end=55.)
    cfg=root/'seed.json'; cfg.write_text(json.dumps(params.to_config(joint)),encoding='utf-8')
    run(project/'src/usd_finalize_v7.py','--usd',source,'--output-root',root/'seed_gt','--config',cfg)
    real=root/'real'; meshes=real/'meshes'; meshes.mkdir(parents=True)
    frames=[]
    for i,origin in enumerate(([2.,-3.,2.],[-2.,-3.,1.6])):
        z=np.asarray(origin)-[.1,.1,.45];z/=np.linalg.norm(z)
        x=np.cross([0,0,1],z);x/=np.linalg.norm(x);y=np.cross(z,x)
        pose=np.eye(4);pose[:3,:3]=np.column_stack((x,y,z));pose[:3,3]=origin
        frames.append(dict(file_name=f'{i:04d}.png',transform_matrix=pose.tolist(),camera=dict(w=320,h=240,fx=330.,fy=310.,cx=153.,cy=124.)))
    for state in ('start','end'):
        for subset,suffix in (('rotate','-1'),('static_rotate','0'),('dynamic_rotate','1')):
            shutil.copy2(root/'seed_gt'/state/f'{state}_{subset}.ply',meshes/f'{state}_{suffix}.ply')
        payload={'w':320,'h':240,'fl_x':330.,'fl_y':310.,'cx':153.,'cy':124.,'frames':[
            {'file_path':f'{state}/rgba/{i:04d}','transform_matrix':f['transform_matrix']} for i,f in enumerate(frames)]}
        (real/f'transforms_train_{state}.json').write_text(json.dumps(payload),encoding='utf-8')
    from validate_data import check_model
    assert not check_model(root,2),check_model(root,2)
    model=core.scan_models()[0]
    log=[]
    # Exercise probes and the geometry used by the GUI; no dependency on the
    # old project tools is allowed in this relocated process.
    probe,meta=core.probe_selected_joint(source,joint,log_cb=log.append)
    geom=core.load_scene_geometry(model,probe,meta)
    assert len(geom.source_static.vertices)>0 and len(geom.source_dynamic.vertices)>0
    core.generate_joint_preview(source,log_cb=log.append)
    assert core.load_joint_legend(source)
    params.q_start=55.;params.q_end=0.;params.swapped=True
    try:
        exporter.save_refined_gt(model,source,joint,params,{},frames=2,log_cb=log.append)
        output=exporter.render_refined_gt(model,frames=2,log_cb=log.append)
        retained={
            (state,channel):(output/state/'train'/channel/'0001.png').read_bytes()
            for state in ('start','end') for channel in ('rgba','depth')
        }
        exporter.render_refined_gt(model,frames=1,log_cb=log.append)
    except Exception:
        print('\n'.join(log[-50:]),flush=True);raise
    assert not (root/'sim/alignment_session.json').exists()
    saved=json.loads((root/'sim/gt/trans.json').read_text())['input']
    assert saved['usd']=='usd/model.usda' and saved['swapped']
    assert exporter.saved_alignment(model,source)['swapped']
    for state in ('start', 'end'):
        assert (output/state/'train/rgba/0000.png').is_file()
        assert (output/state/'train/depth/0000.png').is_file()
        for channel in ('rgba','depth'):
            folder=output/state/'train'/channel
            assert {path.name for path in folder.glob('*.png')}=={'0000.png','0001.png'}
            assert (folder/'0001.png').read_bytes()==retained[state,channel]
    # Fresh process from a different cwd with only the exported geometry.
    env={**os.environ,'QT_QPA_PLATFORM':'offscreen','PYTHONPATH':''}
    result=subprocess.run([sys.executable,str(project/'run.py'),'--config',str(config_path),'--check-data','--model','fixture'],
                           cwd=project.parent,env=env,capture_output=True,text=True)
    assert result.returncode==0,result.stdout+result.stderr
    from PySide6 import QtWidgets
    import gt_refine_gui as gui
    app=QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
    window=gui.MainWindow()
    try:
        assert window.saved_ok and window.params.swapped and window.render_one_btn.isEnabled()
    finally:
        window.plotter.close();window.close()
    run(project/'src/check_usd_assets.py',source)
    print('PASS: relocated package, USD, preview, GT export, render, swap, intrinsics, GUI and asset checks',flush=True)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--blender',required=True)
    parser.add_argument('--worker',type=Path)
    args=parser.parse_args()
    if args.worker:
        worker(args.worker.resolve(),str(Path(args.blender).resolve()))
    else:
        source=Path(__file__).resolve().parent.parent
        with tempfile.TemporaryDirectory(prefix='articulated portable ') as tmp:
            project=Path(tmp)/'relocated project'
            shutil.copytree(source,project,ignore=shutil.ignore_patterns('data','__pycache__','*.pyc','config.json'))
            env={**os.environ,'PYTHONPATH':'','PYTHONDONTWRITEBYTECODE':'1'}
            env.setdefault('QT_QPA_PLATFORM','offscreen')
            subprocess.run([sys.executable,str(project/'tests/smoke_portable.py'),'--blender',args.blender,'--worker',str(project)],
                           cwd=tmp,env=env,check=True)
