"""Render EXISTING actual Nav2 simulation log into an explicitly labelled replay. No ROS/robot calls."""
from pathlib import Path
import bisect,json,math,subprocess
from PIL import Image,ImageDraw,ImageFont
HERE=Path(__file__).resolve().parent
run=HERE/'runs/20261207-144004_231e7f82'
report=json.loads((run/'mission_result.json').read_text());rows=[json.loads(x) for x in (run/'truth.jsonl').read_text().splitlines()]
start=report['events'][0]['t'];end=report['events'][-1]['t'];times=[x['t'] for x in rows]
fontpath='/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc'
f=ImageFont.truetype(fontpath,22);small=ImageFont.truetype(fontpath,17);big=ImageFont.truetype(fontpath,30)
base=Image.new('RGB',(1280,720),'#101827');draw=ImageDraw.Draw(base)
draw.text((32,20),'텍스트 지시 → 실제 LLM → 실제 Nav2 · 모의 로봇',font=big,fill='white')
draw.rectangle((30,75,1250,115),fill='#9b3c13');draw.text((45,79),'기존 실행 로그 재생 | 실물 주행·팔 구동 없음 | 물품 위치·집기 결과는 합성 입력',font=f,fill='white')
mp=Image.open(run/'map/rooms.pgm').convert('RGB').resize((600,500),Image.Resampling.NEAREST);base.paste(mp,(30,145))
def pt(x,y):return (30+int(x*100),645-int(y*100))
def text(d,xy,s):d.text(xy,s,font=f,fill='white')
text(draw,(665,150),'지시: 입구부터 먼 쪽까지 탐색해')
text(draw,(665,184),'초코에몽을 찾아 이동하고 집기 시도')
text(draw,(665,240),'LLM: gemma4:e4b · 실제 호출 5.01초')
text(draw,(665,278),'선택: pack / entrance → far_side')
text(draw,(665,335),'Nav2: Rotation Shim + RPP')
text(draw,(665,373),'탐색 3.13m + 접근 0.43m')
text(draw,(665,411),'Nav2 목표 3개 성공 · 모의 위치 추정')
text(draw,(665,485),'집기: 합성 ACK missed · 실제 팔 미실행')
text(draw,(665,535),'구현: LLM 계획 + Nav2 + IK 후보')
text(draw,(665,573),'학습 VLA 동작이나 실물 성공을 뜻하지 않음')
out=HERE/'SIMULATION_REPLAY_NOT_PHYSICAL.mp4'
cmd=['ffmpeg','-v','error','-y','-f','rawvideo','-pixel_format','rgb24','-video_size','1280x720','-framerate','20','-i','-','-an','-c:v','libx264','-preset','veryfast','-crf','22','-pix_fmt','yuv420p',str(out)]
p=subprocess.Popen(cmd,stdin=subprocess.PIPE)
(HERE/'video_render_pid.json').write_text(json.dumps(dict(pid=p.pid,source=str(run),simulation_only=True)))
try:
 for i in range(600):
  t=start+(end-start)*min(i/560,1.);j=min(len(rows)-1,max(0,bisect.bisect_right(times,t)-1));r=rows[j]
  im=base.copy();d=ImageDraw.Draw(im)
  trail=[pt(x['x'],x['y']) for x in rows if start<=x['t']<=t]
  if len(trail)>1:d.line(trail,fill='#1983ff',width=5)
  x,y=pt(r['x'],r['y']);yaw=r['yaw'];tri=[(x+18*math.cos(yaw),y-18*math.sin(yaw)),(x+14*math.cos(yaw+2.5),y-14*math.sin(yaw+2.5)),(x+14*math.cos(yaw-2.5),y-14*math.sin(yaw-2.5))]
  d.polygon(tri,fill='#e22e37',outline='black')
  stage=next((x['stage'] for x in reversed(report['events']) if x['t']<=t),'plan')
  d.text((35,665),f'모의 로그 {t-start:4.1f}s / {end-start:.1f}s · 단계 {stage} · 실물 미실행',font=f,fill='white')
  p.stdin.write(im.tobytes())
 p.stdin.close();rc=p.wait(timeout=90.)
 if rc:raise RuntimeError('ffmpeg failed '+str(rc))
except BaseException:
 if p.poll() is None:p.terminate();p.wait(timeout=5.)
 raise
print(out)
