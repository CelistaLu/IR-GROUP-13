from pathlib import Path
import csv,json,math,re,shutil,hashlib,zipfile,html
from PIL import Image,ImageDraw,ImageFont

ROOT=Path(__file__).parent
E=ROOT/'evidence'
OUT=ROOT/'G13_Test_Results_2026-11-14'
OUT.mkdir(exist_ok=True)
(OUT/'figures').mkdir(exist_ok=True)
R=E/'members/yuxuan_lu/localization/results/nav_01'
def rows(p):
    with p.open(newline='') as f:return list(csv.DictReader(f))
p=rows(R/'poses.csv'); a=rows(R/'map_area.csv')
valid=[r for r in p if r['map_valid']=='True']
path=sum(math.hypot(float(y['odom_x'])-float(x['odom_x']),float(y['odom_y'])-float(x['odom_y'])) for x,y in zip(p,p[1:]))
duration=float(p[-1]['stamp'])-float(p[0]['stamp'])
metrics={'pose_rows':len(p),'map_valid_rows':len(valid),'map_valid_percent':100*len(valid)/len(p),'sim_start_s':float(p[0]['stamp']),'sim_end_s':float(p[-1]['stamp']),'recording_duration_sim_s':duration,'odom_path_length_m':path,'final_odom_x_m':float(p[-1]['odom_x']),'final_odom_y_m':float(p[-1]['odom_y']),'map_rows':len(a),'initial_known_area_m2':float(a[0]['known_area_m2']),'final_known_area_m2':float(a[-1]['known_area_m2']),'final_known_free_area_m2':float(a[-1]['known_free_area_m2']),'max_abs_linear_m_s':max(abs(float(r['linear'])) for r in p)}
metrics['clock_reversals']=sum(float(y['stamp'])<float(x['stamp']) for x,y in zip(p,p[1:]))
if valid:
    metrics['final_map_x_m']=float(valid[-1]['map_x']);metrics['final_map_y_m']=float(valid[-1]['map_y'])
    metrics['last_valid_map_distance_to_goal_m']=math.hypot(metrics['final_map_x_m']-.5,metrics['final_map_y_m'])
(OUT/'metrics.json').write_text(json.dumps(metrics,indent=2),encoding='utf-8')
fontpath=Path('C:/Windows/Fonts/arial.ttf')
def font(s):return ImageFont.truetype(str(fontpath),s)
def plot(filename,title,series,xlabel,ylabel):
    im=Image.new('RGB',(1400,760),'white');d=ImageDraw.Draw(im)
    x0,y0,x1,y1=125,100,1310,625
    allpts=[q for _,pts,_ in series for q in pts]
    xmin=min(x for x,y in allpts);xmax=max(x for x,y in allpts);ymin=min(y for x,y in allpts);ymax=max(y for x,y in allpts)
    if xmax==xmin:xmax=xmin+1
    if ymax-ymin<.02:ymin-=.01;ymax+=.01
    pad=(ymax-ymin)*.08;ymin-=pad;ymax+=pad
    def tr(q):return (x0+(q[0]-xmin)/(xmax-xmin)*(x1-x0),y1-(q[1]-ymin)/(ymax-ymin)*(y1-y0))
    d.text((60,25),title,font=font(30),fill='#142f46')
    for i in range(6):
        x=x0+(x1-x0)*i/5;y=y1-(y1-y0)*i/5
        d.line((x,y0,x,y1),fill='#e6ebef');d.line((x0,y,x1,y),fill='#e6ebef')
        d.text((x-25,y1+12),f'{xmin+(xmax-xmin)*i/5:.2f}',font=font(18),fill='black')
        d.text((20,y-10),f'{ymin+(ymax-ymin)*i/5:.3f}',font=font(18),fill='black')
    d.text((x0,72),ylabel,font=font(19),fill='black');d.text((600,675),xlabel,font=font(21),fill='black')
    for idx,(name,pts,color) in enumerate(series):
        if len(pts)>1:d.line([tr(q) for q in pts],fill=color,width=3)
        d.text((x0+idx*380,715),name,font=font(19),fill=color)
    im.save(OUT/'figures'/filename)
plot('01_motion.png','Recorded motion during nav_01', [('Odometry x',[(float(r['stamp']),float(r['odom_x'])) for r in p],'#1266a6'),('Odometry y',[(float(r['stamp']),float(r['odom_y'])) for r in p],'#c46618')],'Simulation timestamp (s)','Position (m)')
plot('02_map_area.png','Known occupancy-grid area during nav_01',[('Known area',[(float(r['stamp']),float(r['known_area_m2'])) for r in a],'#1266a6'),('Known free area',[(float(r['stamp']),float(r['known_free_area_m2'])) for r in a],'#1c8760')],'Simulation timestamp (s)','Area (m2); not ground-truth coverage')
plot('03_speed.png','Measured wheel-odometry speed',[('Linear velocity',[(float(r['stamp']),float(r['linear'])) for r in p],'#1266a6')],'Simulation timestamp (s)','Linear velocity (m/s)')
img=Image.open(E/'checks/maps/nav_01.pgm').convert('RGB');img.resize((1112,704),Image.Resampling.NEAREST).save(OUT/'figures/04_saved_map.png')

tests=[
('T01','Build and offline tests','PASS','2 packages built; 39 tests passed','checks/build.log; checks/environment_20261114_191736.log'),
('T02','Synthetic ROS interface tests','PASS','2 tests passed in 2.282 s; synthetic data, isolated domain 113','checks/ros_smoke.log'),
('T03','Startup and sensor availability','PASS after refresh','One /odom publisher; joint states, camera info/image header received; SLAM active','checks/runtime_check_after_refresh.log'),
('T04','Mapping, TF and display','PARTIAL','TF matrices and map updates observed; map saved. RViz shader error remains; full-route mapping not tested','checks/runtime_check_after_refresh.log; checks/simulation.log; checks/maps/'),
('T05a','Reachable navigation (0.5,0)','PASS (action-level)','SUCCEEDED / 0; not exact arrival or formal stop validation','checks/nav_goal_01.log'),
('T05b','Repeat same navigation goal','PASS (action-level)','SUCCEEDED / 0; already within goal tolerance','checks/nav_goal_repeat.log'),
('T12a','Out-of-map target (100,100)','PASS (action-level)','ABORTED / 204; launch log says outside bounds','checks/nav_goal_unreachable.log; checks/navigation_01.log'),
('T12b','Navigation after failed target','PASS (action-level)','SUCCEEDED / 0; recovery of request handling, not a new long route','checks/nav_after_failure.log'),
('T06','Cancel moving goal and verify stop','NOT RUN','Requires cancellation and measured stopping latency',''),
('T07','Real sign detection to confirmed record','BLOCKED','Real perception and C confirmation pipeline not integrated in this test',''),
('T08','Repeated physical sign / revisit deduplication','BLOCKED','Repeat navigation is not target association/deduplication',''),
('T09','Two instances of same class','NOT RUN','Confirm world inventory and instance IDs before testing',''),
('T10','Image-time TF missing','PARTIAL','Synthetic B mapper rejection passed; C ignoring invalid observations not tested','checks/ros_smoke.log'),
('T11','Stale image end-to-end rejection','NOT RUN','Freeze age gate and verify C confirmed count unchanged',''),
('T12c','In-map obstacle-separated goal','NOT RUN','Out-of-bounds test does not establish this case',''),
('T13','No frontier / missing required sign','BLOCKED','Requires C mission integration',''),
('T14','Mission timeout, cancellation and stop','BLOCKED','Requires simulation-time mission budget and C stopping rules',''),
('T15','Pause/unpause mission timing','NOT RUN','Requires integrated mission timer',''),
('T16','Stale wheel feedback end-to-end stop','NOT RUN','Fault injection and C/arbiter behaviour untested',''),
('T17','Clock/encoder discontinuity','NOT RUN live','No reversal in this telemetry; controlled fault test not run',''),
('T18','Confirmed-target display','BLOCKED','Confirmed-marker publisher not integrated',''),
('T19','Final record validation','NOT RUN','No final real-sign records collected',''),
('T20','Multiple maps / two exploration strategies','NOT RUN','Single startup/navigation session only','')]
with (OUT/'test_matrix.csv').open('w',newline='',encoding='utf-8-sig') as f:
    w=csv.writer(f);w.writerow(['ID','Test','Status','Result / limitation','Evidence']);w.writerows(tests)

issues=[
('I01','runtime_check.sh exits before diagnostics','Confirmed; workaround verified','set -u precedes ROS setup; AMENT_TRACE_SETUP_FILES unset','Disable nounset while sourcing, then restore it; patched script supplied.'),
('I02','CLI initially reports missing topics','Recovered; root cause unconfirmed','First log unknown /odom and camera/joint topics; after daemon restart and discovery time, data received','Keep both logs. Consider discovery warm-up/retry; do not classify as proven simulator failure.'),
('I03','TF timeout labelled CHECK FAILED','Confirmed diagnostic ambiguity','tf2_echo streams continuously; transforms printed before timeout','Treat timeout with valid matrices separately from absent/invalid TF; retain full output.'),
('I04','RViz shader/rendering error','Open, non-blocking for tested navigation','indexed_8bit_image.vert error; RViz map visible and action tests completed','Reproduce rendering issue and capture full shader message; do not claim fully clean display.'),
('I05','Metadata remains recording after stop','Confirmed source limitation','metadata.json status recording; recorder writes it only at creation','Add finalization status/time and distinguish interrupted runs; preserve raw metadata.'),
('I06','Exact-stamp map-pose availability','Measured; review before analysis','See map_valid fraction in metrics.json','Missing values are not zeros. Audit TF timing and latency; do not substitute latest TF silently.'),
('I07','Short goal succeeds within tolerance','Observed limitation','Goal 0.5 m; subsequent launch positions about 0.31 m','Freeze position/yaw tolerance and stop dwell before formal scoring. Repeat/recovery do not prove additional movement.')]
with (OUT/'issue_register.csv').open('w',newline='',encoding='utf-8-sig') as f:
    w=csv.writer(f);w.writerow(['ID','Issue','Status','Evidence','Recommended action']);w.writerows(issues)

sections=[]
def sec(t,s):sections.append((t,s))
sec('1. Assignment and scope','The assigned work was to run the localization branch README in the available environment, verify startup, mapping, navigation and display, record problems, and prepare follow-up tests for repeated observations of one sign, unreachable targets and mission timeout. This report documents one A/B integration session on 14 November 2026. It is not a completed autonomous inspection mission or a strategy-comparison experiment.')
sec('2. Environment and source','Ubuntu 24.04.5 LTS in VMware; ROS 2 Jazzy. B: feature/b-localization, observed branch commit 92d9b05acce593fdc15b9d9184505b5247b2b4a4. A: downloaded features/A_simulation archive; exact A commit not captured. The working tree combined the two members directories. A’s utm_nav.rviz differed from B’s reference hash inventory; this limits exact reproduction. colcon built g13_interfaces and g13_localization. rosdep installation was confirmed on screen. Source archives were downloaded manually; no changes were pushed to GitHub.')
sec('3. Verified results','39 offline tests passed; two packages built. The isolated ROS smoke suite passed both tests (2.282 s), using synthetic wheel states/detections. After a diagnostic-script fix and CLI discovery refresh, /odom had one wheel_odometry publisher; joint states, 320 × 240 camera parameters, image headers and map-to-camera TF were received. SLAM was active. Navigation activated and all four action-level expectations were met: reachable goal succeeded, repeat succeeded, outside-map goal aborted with code 204, and a subsequent reachable request succeeded. See test_matrix.csv for the exact boundary of each result.')
sec('4. Navigation interpretation','The first request targeted map (0.5, 0). Navigation logs subsequently show the robot at approximately (0.31, 0), consistent with tolerance-based arrival; no independent ground-truth localization error was measured. The repeated request and post-failure request started within the same goal neighbourhood, so their rapid success demonstrates request handling, not two further substantial traversals. The (100,100) test establishes rejection of a goal outside the current map, not all obstacle-blocked or unreachable in-map cases. These four deliberately selected cases must not be reported as an unbiased navigation success rate.')
sec('5. Recorded telemetry',f"Run nav_01 contains {len(p):,} pose rows and {len(a):,} map-area rows. Simulation timestamps span {metrics['sim_start_s']:.3f}–{metrics['sim_end_s']:.3f} s ({duration:.3f} s recorded); this includes idle time and is not mission completion time. Sum of odometry increments is {path:.4f} m, without noise filtering. {len(valid):,} pose rows ({metrics['map_valid_percent']:.2f}%) have image-time-independent, same-odometry-stamp map TF available to the recorder. Missing map fields are kept missing. Known grid area changed from {metrics['initial_known_area_m2']:.4f} to {metrics['final_known_area_m2']:.4f} m²; final known free area is {metrics['final_known_free_area_m2']:.4f} m². These are observed occupancy-grid areas, not ground-truth coverage. No backward odometry timestamps were found ({metrics['clock_reversals']} reversals).")
sec('6. Saved map and figures','Saved map: 139 × 88 cells, 0.05 m/cell; YAML origin (-1.45, -0.95, 0). Extent is 6.95 × 4.40 m, not a measure of fully explored free space. Figures show odometry x/y, known-grid area, measured linear velocity, and the saved occupancy image. The image is a partial local map from a short navigation test, not the complete underground layout. Raw CSVs and PGM/YAML are included for independent reproduction.')
sec('7. Issues and changes','Seven findings are recorded in issue_register.csv. The immediate runtime_check failure came from nounset before ROS setup; the supplied minimal patch disables it around environment setup. Initial topic absence recovered after restarting ROS CLI discovery, but the root cause is not proven. TF stream timeouts are misleadingly labelled failures. RViz emitted a shader error despite visible map display. Recorder metadata remains recording after shutdown because the source does not finalize it. The original metadata and all failed checks are retained, not rewritten as success.')
sec('8. Follow-up tests and dependencies','Priority 1: integrate real detector output with the B mapper and C confirmation/association; test one sign across frames and a leave/revisit sequence, checking final unique count remains one. Priority 2: choose an in-map inaccessible target, predeclare retry/deadline rules, and verify terminal failure plus fresh measured stopping. Priority 3: trigger C mission timeout using a short predeclared simulation-time budget, cancel the active goal, verify velocity thresholds and dwell, and retain missing targets. Also test pause/unpause, missing/stale image TF, no-frontier with missing sign, stale wheel feedback and confirmed-marker display. Numeric tolerances, time budgets, association rules and stop thresholds must be agreed before experiments. Detailed procedures are in followup_test_plan.md.')
sec('9. Evidence limits and handover','No real sign detection, unique-sign confirmation, full autonomous mission, mission-timeout validation, independent truth alignment, multi-map comparison or two-strategy experiment was completed. The synthetic mapper test is interface evidence only. No full RViz screenshot sequence was retained in the exported evidence; the saved map and logs are supplied instead. Raw metadata is not a mission certificate. Use this package as a preliminary environment/integration validation deliverable and a concrete plan for the next group integration session.')
md='# Localization integration validation report\n\nDate: 14 November 2026 · Group 13 · Run nav_01\n\n'+'\n\n'.join('## '+t+'\n\n'+s for t,s in sections)
(OUT/'report_en.md').write_text(md,encoding='utf-8')
body=''.join('<h2>'+html.escape(t)+'</h2><p>'+html.escape(s)+'</p>' for t,s in sections)
figs=''.join('<figure><img src="figures/'+n+'"><figcaption>'+c+'</figcaption></figure>' for n,c in [('01_motion.png','Figure 1. Wheel-odometry position; whole run includes idle periods.'),('02_map_area.png','Figure 2. Known grid area, not ground-truth coverage.'),('03_speed.png','Figure 3. Measured linear speed; no formal stop-dwell threshold was predeclared.'),('04_saved_map.png','Figure 4. Partial saved occupancy map, nearest-neighbour enlargement.')])
table='<table><tr><th>ID</th><th>Test</th><th>Status</th><th>Evidence / limitation</th></tr>'+''.join('<tr>'+''.join('<td>'+html.escape(v)+'</td>' for v in (r[0],r[1],r[2],r[3]))+'</tr>' for r in tests)+'</table>'
(OUT/'report_en.html').write_text('<!doctype html><meta charset="utf-8"><title>Group 13 validation report</title><style>body{font:16px/1.65 Arial,sans-serif;max-width:1000px;margin:48px auto;color:#1b2c3b;padding:0 24px}h1,h2{color:#174c70}h2{margin-top:32px}img{width:100%;height:auto}table{border-collapse:collapse;width:100%;font-size:13px}td,th{padding:9px;border:1px solid #cbd6df;text-align:left}th{background:#eaf1f6}figure{margin:28px 0;break-inside:avoid}figcaption{font-size:13px;color:#536373}@media print{body{margin:10mm;font-size:11pt}h2{break-after:avoid}table{font-size:9pt}}</style><h1>Localization integration validation</h1><p>Group 13 · 14 November 2026 · Run nav_01</p>'+body+'<h2>Result matrix</h2>'+table+'<h2>Figures</h2>'+figs,encoding='utf-8')
print(json.dumps(metrics,indent=2))
