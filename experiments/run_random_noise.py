"""Paired Monte Carlo sensor-noise experiment; model-matched initial study."""
import json,math,sys,time
from pathlib import Path
from collections import Counter
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import mobile_manipulator as m
from controllers.estimation import SensorEstimator
from controllers.control_manager import execute
from controllers.metrics import summary
ROOT=Path(__file__).resolve().parents[1]

def main():
 out=ROOT/'results_random';out.mkdir(exist_ok=True)
 planning=json.loads((ROOT/'results_phase_margin/experiment.json').read_text(encoding='utf-8'))
 rows=[]; demos=[]
 for scene in m.SCENES:
  source=next(s for s in planning['scenarios'] if s['id']==scene.id)
  for method in ('coupled','overlap'):
   frames=source['methods'][method]['frames']
   if not frames:continue
   for seed in range(30):
    for mode in ('raw','kf'):
     start=time.perf_counter()
     r=execute(scene,frames,'full_pi',smooth_approach=True,braking_check=True,sensor=SensorEstimator(seed,mode))
     records=r.pop('records')
     r.update(scene=scene.id,method=method,seed=seed,mode=mode,wall_s=time.perf_counter()-start,estimation=summary([p['estimation_error'] for p in records]))
     rows.append(r)
     if seed==0:
      for i,p in enumerate(records):
       b,e,tip=m.forward(p['base'],p['joints']);p['pose_clearance']=min(scene.point_clearance(b,m.BASE_RADIUS),scene.segment_clearance(b,e,m.LINK_RADIUS),scene.segment_clearance(e,tip,m.LINK_RADIUS),scene.point_clearance(tip,m.CARGO_RADIUS));p['speed_scale']=min(1.,max(0.,(records[i+1]['reference_t']-p['reference_t'])/.02)) if i+1<len(records) else 0.;p['waiting']=p['speed_scale']==0
      for event in r['events'].values():
       p=min(records,key=lambda p:abs(p['t']-event['t']));event['tip']=m.forward(p['base'],p['joints'])[-1]
      demos.append(dict(**r,records=records,robust=False,reference_path=[f['base'] for f in frames]))
   print(scene.id,method,Counter((r['mode'],r['status']) for r in rows if r['scene']==scene.id and r['method']==method),flush=True)
   (out/'summary.json').write_text(json.dumps(rows,ensure_ascii=False,allow_nan=False),encoding='utf-8')
 data=dict(runs=demos,scenes=[{k:v for k,v in s.items() if k!='methods'} for s in planning['scenarios'] if s['id']!='blocked_passage'],model=planning['model'])
 template=(ROOT/'viz/random_replay_template.html').read_text(encoding='utf-8')
 template=template.replace("['feedforward','full_pi']","['raw','kf']").replace('仅前馈与完整闭环','随机测量与 KF 估计').replace('仅前馈执行 · 不进行 PI 纠偏','带噪声测量直接反馈').replace('完整闭环执行 · 前馈 + PI 纠偏','KF 状态估计 + PI').replace('<option value="false">普通</option><option value="true">较强扰动</option>','<option value="false">随机种子 0（固定展示）</option>').replace('两组共用规划、扰动、执行器及减速/安全规则，区别是是否进行 PI 纠偏。','两组均为 PI；左侧直接使用测量，右侧使用 KF。底盘测量 σ=5 mm，关节 σ=0.2°。展示种子0，统计覆盖30个种子。真实状态安全审计保留，不是仅靠估计的安全保证。').replace('href="demo.html"','href="report.txt"').replace('查看误差曲线和完整指标','查看随机实验报告')
 template=template.replace("const actual=fk(p.base,p.joints)","circle(p.measured.slice(0,2),.06,'#f08aff');circle(p.observed.slice(0,2),.09,'#73e0ac');const actual=fk(p.base,p.joints)").replace('灰色：障碍物；P：取货点；D：放置点','粉色小圆：底盘测量；绿色小圆：反馈位置（右侧为KF估计）；灰色：障碍物；P：取货点；D：放置点').replace("const statusNames={","const statusNames={estimated_safety_stop:'估计状态安全停止',").replace('底盘误差 ${fmt(p.base_error*100)} cm','估计误差 ${fmt(p.estimation_error*100)} cm · 底盘真实误差 ${fmt(p.base_error*100)} cm')
 (out/'replay.html').write_text(template.replace('/*DATA*/',json.dumps(data,ensure_ascii=False).replace('<',chr(92)+'u003c')),encoding='utf-8')
 lines=['随机测量噪声 + 线性卡尔曼滤波初步实验','每轴独立零均值高斯测量噪声：底盘 σ=0.005 m，关节 σ=0.2°；50 Hz。相同种子按实际控制步配对。','新实验不再注入固定初始偏差或0.9速度增益：初始真值等于参考，执行器增益1；一阶滞后仍为0.08/0.06 s。未加入随机执行器过程扰动。','KF 每轴状态为位置/速度，使用与执行器一致的线性模型。R=测量方差；Q 为0.02²乘离散加速度噪声矩阵，属于初始假设，不是辨识结果。','两组都用 PI、平滑减速和相同门控。raw速度由测量差分，KF估计速度；差分放大噪声会影响停止判定。','在线增加基于观测/估计状态的一步检查；原真值轨迹与制动检查仍保留为仿真保护。没有实现概率安全保证，不能把成功率当成实际机器人安全性。','成功要求完成事件且真实抓放误差≤0.03 m。失败前缀RMSE不与成功完整任务直接比较。','']
 for mode in ('raw','kf'):
  rr=[r for r in rows if r['mode']==mode];ok=[r for r in rr if r['success']]
  lines.append(f"{mode}: 成功 {len(ok)}/{len(rr)}；状态 {dict(Counter(r['status'] for r in rr))}")
  lines.append(f"每次运行底盘状态估计RMSE的平均值 {sum(r['estimation']['rmse'] for r in rr)/len(rr):.6f} m（执行区间可能不同）")
  if ok:lines.append(f"仅成功任务平均真实底盘RMSE {sum(r['base']['rmse'] for r in ok)/len(ok):.6f} m；平均完成时间 {sum(r['completion_s'] for r in ok)/len(ok):.3f} s")
 lines+=['','复现：python experiments/run_random_noise.py；动画展示种子0，非最佳样本筛选。','后续需增加无噪声/模型失配对照、不同噪声强度和不确定性安全裕量。']
 (out/'report.txt').write_text('\n'.join(lines),encoding='utf-8')
if __name__=='__main__':main()
