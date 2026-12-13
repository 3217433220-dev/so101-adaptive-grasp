"""无窗口运行、原生 Viewer 或按物理时间录制 MP4。"""
import argparse
import time
from contextlib import ExitStack
from src.robot_model import ROOT, mj, save
from src.evaluation import sample
from src.simulation import scene
from src.grasp_fsm import Task


def run(kind,video=False,viewer=False):
    fail=kind=='failure'
    multi=kind=='sort'
    r=scene(*sample(922068,'base'),mu=.08) if fail else scene(multi=multi)
    m,d=r.m,r.d
    rows,objects=[],[]
    with ExitStack() as stack:
        if viewer:
            import mujoco.viewer as mv
            view=stack.enter_context(mv.launch_passive(m,d))
            view.cam.type=mj.mjtCamera.mjCAMERA_FIXED
            view.cam.fixedcamid=m.camera('overview').id
        if video:
            (ROOT/'videos').mkdir(exist_ok=True)
            import imageio_ffmpeg as ff
            from PIL import Image,ImageDraw,ImageFont
            renderer=stack.enter_context(mj.Renderer(m,544,960))
            out=ff.write_frames(str(ROOT/f'videos/{kind}.mp4'),(960,544),fps=25,
                                codec='libx264',quality=8,output_params=['-movflags','+faststart'])
            next(out)
            stack.callback(out.close)
            try:
                font=ImageFont.truetype('arialbd.ttf',19)
                small=ImageFont.truetype('arial.ttf',17)
            except OSError:
                font=small=ImageFont.load_default()
        start=time.perf_counter()
        tick=0
        def observe(robot,state):
            nonlocal tick
            tick+=1
            pos=d.body(task.name).xpos
            objects.append(dict(t_s=d.time,state=state,body=task.name,x=pos[0],y=pos[1],z=pos[2],
                                both=int(task.both),touch=int(task.touch)))
            if viewer and view.is_running():
                view.sync()
                time.sleep(max(0,start+d.time-time.perf_counter()))
            if video and tick%4==1:
                renderer.update_scene(d,camera='overview')
                im=Image.fromarray(renderer.render())
                draw=ImageDraw.Draw(im)
                draw.rectangle((0,0,960,48),fill='#112030')
                draw.text((22,12),'SO-101    /    '+{'single':'PICK AND PLACE','sort':'COLOR SORTING','failure':'LOW FRICTION    /    seed 922068'}[kind],font=font,fill='white')
                draw.text((760,13),f'MuJoCo     {d.time:05.2f} s',font=small,fill='#cbdde9')
                draw.rectangle((0,495,960,543),fill='#112030')
                draw.ellipse((24,512,38,526),fill='#ff644a' if task.name=='red' else '#46bcff')
                draw.text((52,507),state.upper().replace('_',' '),font=font,fill='white')
                draw.text((590,509),f'Object z   {1000*pos[2]:5.1f} mm       Finger friction   {(.08 if fail else 1):.2f}',font=small,fill='#cbdde9')
                if multi and tick==1:
                    im.save(ROOT/'figures/scene.png')
                out.send(im.tobytes())
        task=Task(r,callback=observe,trace=True)
        for name in (['red','blue'] if multi else ['red']):
            row=task.run(name)
            print(row)
            rows.append(row)
            if not row['success']:
                # 失败后原地保持控制量，继续正常物理计算 1 秒，只为观察后果。
                for _ in range(100):
                    mj.mj_step(m,d,nstep=2)
                    task.monitor('aftermath')
                    observe(r,'failed / '+row['reason'])
                break
        if multi:
            assert len(rows)==2 and all(x['success'] for x in rows)
            for name in ('red','blue'):
                task.obj=m.body(name).id
                task.name=name
                task.dest=m.geom(name+'_zone').pos[:2]
                assert task.at_goal()
        if fail:
            assert rows[0]['reason']=='lost_height'
    save(f'results/{kind}_summary.csv',rows)
    save(f'results/{kind}_trace.csv',task.c.logs)
    save(f'results/{kind}_objects.csv',objects)


if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('kind',choices=['single','sort','failure','all'])
    p.add_argument('--video',action='store_true')
    p.add_argument('--viewer',action='store_true')
    a=p.parse_args()
    for kind in (['single','sort','failure'] if a.kind=='all' else [a.kind]):
        run(kind,a.video,a.viewer)
