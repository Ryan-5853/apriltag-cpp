(() => {
'use strict';
const $=id=>document.getElementById(id), finite=Number.isFinite, clamp=(v,a,b)=>Math.max(a,Math.min(b,v));
const num=(v,d=1,suffix='')=>finite(v)?v.toFixed(d)+suffix:'—';
const text=(id,value,tone='')=>{
  const el=$(id),v=String(value??'—');
  if(el.textContent!==v) el.textContent=v;
  if((el.dataset.tone||'')!==tone)el.dataset.tone=tone;
};
const now=()=>performance.now(),map=window.createDemoMap($('map'));
const mint='#55dfc5', blue='#88bdf9',amber='#ffba71',mute='#8298a6';
const pi=Math.PI,angle=d=>d*pi/180;
const sizes=new Map();
let layoutVersion=0;
const observeSize=new ResizeObserver(entries=>{
  for(const e of entries)sizes.set(e.target,e.contentRect);
  layoutVersion++;queue();
});
for(const id of ['alignment','horizon','fpsPlot','latencyPlot'])observeSize.observe($(id));
function surface(id){
  const c=$(id),size=sizes.get(c);
  if(!size)return;
  const w=size.width,h=size.height,r=Math.min(devicePixelRatio||1,2.5);
  if(!w||!h)return;
  if(c.width!==Math.round(w*r)||c.height!==Math.round(h*r)){
    c.width=Math.round(w*r);c.height=Math.round(h*r);
  }
  // These small instruments also serve as frequently read recording layers.
  const x=c.getContext('2d',{willReadFrequently:true});
  x.setTransform(r,0,0,r,0,0);x.clearRect(0,0,w,h);
  return {x,w,h};
}
function stroke(x,color,width=1){x.strokeStyle=color;x.lineWidth=width;x.stroke();}
function line(x,a,b,c,d,color,width){x.beginPath();x.moveTo(a,b);x.lineTo(c,d);stroke(x,color,width);}
function circle(x,r,color,lw=1,start=0,end=2*pi){
  x.beginPath();x.arc(0,0,r,start,end);stroke(x,color,lw);
}
function label(x,s,a,b,color,size=10){
  x.fillStyle=color;x.textAlign='center';x.textBaseline='middle';x.font=size+'px Consolas,monospace';x.fillText(s,a,b);
}
// The alignment plane uses pad-space errors. The gate is a square, not a radius.
let path=[],previousFrame=null;
function alignment(xy,limit,observed){
  const g=surface('alignment');if(!g)return;
  const {x,w,h}=g,t=finite(limit)?limit:0;
  const r=Math.min(w,h)*.405, max=Math.max(1,t*2.5,Math.abs(xy?.[0]||0)*1.1,Math.abs(xy?.[1]||0)*1.1);
  const span=Math.ceil(max/10)*10,s=r/span;
  const box=t*s, valid=xy?.every(finite)&&xy.length===2;
  const font=clamp(r*.145,9,13);
  x.save();x.translate(w*.5,h*.5);
  for(let n=-5;n<=5;n++){
    const k=n*r/5,c=n?'#283741':'#647c88';
    line(x,k,-r,k,r,c);line(x,-r,k,r,k,c);
  }
  for(let n=0;n<4;n++){
    x.rotate(pi/2);
    line(x,-r,-r,-r+9,-r,'#75909f');line(x,-r,-r,-r,-r+9,'#75909f');
    for(let i=-9;i<=9;i++)line(x,i*r/10,r,i*r/10,r-(i%2?2:4),'#52636e');
  }
  label(x,'+Y',0,-r-9,mute,font);label(x,'+X',r+10,0,mute,font);
  label(x,'±'+span+' mm',0,r+10,mute,font);
  x.fillStyle='#47d7b613';x.fillRect(-box,-box,box*2,box*2);
  x.setLineDash([4,3]);x.strokeStyle='#53d6bda6';x.strokeRect(-box,-box,box*2,box*2);x.setLineDash([]);
  line(x,-6,0,6,0,mint,1.7);line(x,0,-6,0,6,mint,1.7);
  if(valid){
    x.save();x.beginPath();x.rect(-r,-r,r*2,r*2);x.clip();
    for(let i=1;i<path.length;i++){
      const a=path[i-1],b=i===path.length-1?xy:path[i];x.globalAlpha=.7*i/path.length;
      line(x,a[0]*s,-a[1]*s,b[0]*s,-b[1]*s,blue,1.6);
    }
    x.restore();
    const dx=xy[0]*s,dy=-xy[1]*s,c=observed.every(v=>Math.abs(v)<=t)?mint:amber;
    line(x,0,0,dx,dy,c,1.3);x.translate(dx,dy);
    circle(x,7,'#08151c',4);circle(x,7,c,1.5);circle(x,2,c,4);
  }
  x.restore();
}
// Only show an attitude horizon when a real, unambiguous R/P sample is available.
function horizon(att){
  const g=surface('horizon');if(!g)return;
  const {x,w,h}=g, R=Math.min(w,h)*.477, r=R*.81;
  const ok=finite(att?.pitch_deg)&&finite(att?.roll_deg)&&!att.euler_singular;
  x.save();x.translate(w/2,h/2);
  circle(x,R,'#344752');circle(x,r+2,'#41555e');
  for(let i=0;i<72;i++){
    x.rotate(pi/36);
    line(x,0,-R+1,0,-R*(i%6===0?.87:.937),i%6===0?'#93a8b3':'#465c68',i%6===0?1.6:1);
  }
  x.save();x.beginPath();x.arc(0,0,r,0,2*pi);x.clip();
  x.fillStyle='#0c151d';x.fillRect(-r,-r,2*r,2*r);
  if(ok){
    x.rotate(-angle(att.roll_deg));x.translate(0,r*att.pitch_deg/45);
    const sky=x.createLinearGradient(0,-r*2,0,r*2);
    sky.addColorStop(0,'#173347');sky.addColorStop(.499,'#326982');sky.addColorStop(.5,'#4c4534');sky.addColorStop(1,'#271f20');
    x.fillStyle=sky;x.fillRect(-2*r,-4*r,4*r,8*r);
    line(x,-r,0,r,0,'#dce9ed',1.5);
  }
  for(let i=-8;i<=8;i++)if(i){
    const y=i*r/4.5,dx=r*(i%2?.15:.29);
    line(x,-dx,y,dx,y,ok?'#e7f6f8b5':'#394b55');
    if(ok&&!(i%2)&&R>66)label(x,String(-10*i),dx+10,y,'#eaf9fb',9);
  }
  x.restore();
  x.beginPath();x.moveTo(-r*.77,0);x.lineTo(-r*.3,0);x.lineTo(-r*.19,r*.12);x.lineTo(0,-r*.06);x.lineTo(r*.19,r*.12);x.lineTo(r*.3,0);x.lineTo(r*.77,0);
  stroke(x,'#10171d',4);stroke(x,ok?amber:'#9eb3c1',2);
  if(!ok)label(x,'ATT',0,r*.63,mute,10);
  x.restore();
}
// Only move visual marks between consecutive samples. Gate verdicts, numbers,
// availability of actions and command payloads always use the unmodified data.
const reduced=matchMedia('(prefers-reduced-motion: reduce)');
function instrument(draw,attitude=false){
  let from=null,to=null,last=0,started=0,ms=0,frame=0,layout=-1,limit;
  function at(time){
    if(!ms||time-started>=ms)return to;
    const k=clamp((time-started)/ms,0,1);
    return from.map((v,i)=>v+(to[i]-v)*k);
  }
  function paint(){
    frame=0;
    if(document.hidden)return;
    const pt=at(now());
    draw(pt,limit,to);
    if(pt!==to)frame=requestAnimationFrame(paint);
  }
  return (v,bound)=>{
    if(v?.length!==2||!v.every(finite))v=null;
    const changed=!!v!==!!to||v?.some((n,i)=>n!==to[i]);
    if(!changed&&limit===bound&&layout===layoutVersion)return;
    layout=layoutVersion;limit=bound;
    if(changed){
      const time=now(),dt=time-last;
      from=at(time);last=started=time;to=v;ms=0;
      if(from&&to&&dt<=240&&!reduced.matches){
        if(attitude)from[0]=to[0]+((from[0]-to[0]+540)%360)-180;
        const delta=Math.hypot(...to.map((n,i)=>n-from[i]));
        if(delta>(attitude ? .05 : .3)&&delta<(attitude?50:90))ms=clamp(dt*.85,26,80);
      }
    }
    cancelAnimationFrame(frame);
    if(ms&&changed)frame=requestAnimationFrame(paint);else paint();
  };
}
const drawPoint=instrument(alignment);
const drawPose=instrument(v=>horizon(v&&{roll_deg:v[0],pitch_deg:v[1]}),true);
let history=[],historyVersion=0,paintedHistory=-1,paintedLayout=-1;
function trend(name,key,c,floor){
  const g=surface(name);if(!g)return;
  const {x,w,h}=g;const data=history.filter(d=>finite(d[key]));
  const low=Math.min(...data.map(d=>d[key])),hi=Math.max(...data.map(d=>d[key]));
  const range=Math.max(hi-low,floor),mid=(hi+low)/2;
  const end=history.at(-1)?.time;
  for(let j=0;j<3;j++)line(x,0,(j+.5)*h/3,w,(j+.5)*h/3,'#26323a');
  if(!data.length)return;
  const windowMs=20000;
  const px=d=>w-4-(end-d.time)*(w-5)/windowMs;
  const py=d=>h*.5-(d[key]-mid)*h*.75/range;
  const grad=x.createLinearGradient(0,0,0,h);
  grad.addColorStop(0,c+'47');grad.addColorStop(1,c+'00');
  let start=0;
  for(let j=0;j<data.length;j++){
    const d=data[j];
    if(j===start){x.beginPath();x.moveTo(px(d),py(d));}else x.lineTo(px(d),py(d));
    if(!data[j+1]||data[j+1].time-d.time>1200){
      stroke(x,c,1.45);x.lineTo(px(d),h);x.lineTo(px(data[start]),h);x.closePath();x.fillStyle=grad;x.fill();start=j+1;
    }
  }
  const last=data.at(-1);
  x.beginPath();x.arc(px(last),py(last),2.4,0,pi*2);x.fillStyle=c;x.fill();
}
const specs=[
  ['X 偏差','mm','xy_tolerance_mm','symmetric'],['Y 偏差','mm','xy_tolerance_mm','symmetric'],
  ['航向差','°','yaw_tolerance_deg','symmetric'],['水平速度','mm/s','horizontal_mm_s','max'],
  ['垂直速度','mm/s','vertical_mm_s','max'],['查表高度','mm','min_height_mm','range'],
  ['决策裕量','','min_margin','min']
];
const gates=specs.map(([name,unit,key,kind])=>{
  const row=document.createElement('div');row.className='gate';
  row.innerHTML='<div class="name">'+name+' <small>'+unit+'</small><div class="rail"><div class="zone"></div><i hidden></i></div></div><span>—</span><span>—</span>';
  $('gates').append(row);
  const zone=row.querySelector('.zone'),marker=row.querySelector('i');
  let oldLimit,oldMax,oldValue,oldReject;
  return (cfg,v,reject)=>{
    const limit=cfg?.[key],known=finite(limit);
    if(oldLimit===limit&&oldMax===cfg?.max_height_mm&&oldValue===v&&oldReject===reject)return;
    oldLimit=limit;oldMax=cfg?.max_height_mm;oldValue=v;oldReject=reject;
    const [lo,hi,from,to,legend]=kind==='symmetric'?[-limit,limit,-2*limit,2*limit,'±'+limit]:
      kind==='range'?[limit,cfg?.max_height_mm,0,cfg?.max_height_mm*1.18,limit+'–'+cfg?.max_height_mm]:
      kind==='max'?[0,limit,0,limit*1.55,'≤ '+limit]:[limit,Infinity,0,Math.max(100,limit*1.6),'≥ '+limit];
    const pos=n=>100*clamp((n-from)/(to-from||1),0,1);
    if(zone.hidden===known)zone.hidden=!known;
    const hide=!known||!finite(v);
    if(marker.hidden!==hide)marker.hidden=hide;
    if(known){
      zone.style.left=pos(lo)+'%';zone.style.width=Math.max(1,pos(hi)-pos(lo))+'%';
      if(!hide)marker.style.transform='translateX('+pos(v).toFixed(2)+'%)';
    }
    const good=!reject&&v>=lo&&v<=hi;
    const tone=hide?'':good?'good':'warn';
    if(row.dataset.tone!==tone){
      row.dataset.tone=tone;
      row.title=!hide?(good?'在门限内':'未达标'):'等待有效观测';
    }
    const value=num(v,kind==='symmetric'&&unit==='°'?2:1),threshold=known?legend:'—';
    if(row.children[1].textContent!==value)row.children[1].textContent=value;
    if(row.children[2].textContent!==threshold)row.children[2].textContent=threshold;
  };
});

// Read-only telemetry is independent of button commands. Never retry a motion.
const store={},ttl={camera:1600,arm:1000,pair:1800,cal:5200};
function live(k){
  const item=store[k];
  return item&&now()-item.time<ttl[k]?item.data:null;
}
async function request(url,body,timeout=1800){
  const opts={cache:'no-store',signal:AbortSignal.timeout(timeout)};
  if(body!==undefined)Object.assign(opts,{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(body)});
  const res=await fetch(url,opts);
  const data=await res.json().catch(()=>null);
  if(!res.ok||!data||data.error)throw new Error(data?.error||'板卡响应异常 '+res.status);
  return data;
}
const rec=(op,launch,params={})=>({op,launch,...params});
const api='/api/arm/recovery';
const readers={
  camera:()=>request('/api/status'),
  arm:()=>request('/api/arm'),
  pair:async()=>[await request(api,rec('status',false)),await request(api,rec('status',true))],
  cal:()=>request('/api/arm/calibration')
};
let epoch=0,version=0,rev=0,feedRetry=0,retryAt=0,lastFrameTime=0,lastFrameKey='',lastPreview=0,previewTime=0,currentTask=null;
const feed=$('feed');
let previewSample=null,rate=null;
function detach(){
  if(feed.hasAttribute('src'))feed.removeAttribute('src');
  if(!feed.hidden)feed.hidden=true;lastPreview=0;previewTime=0;previewSample=null;rate=null;
}
function preview(s){
  const streaming=s?.running&&!document.hidden;
  if(!streaming)detach();
  if(streaming&&feed.hasAttribute('src')&&s.preview_frame_id!==lastPreview){
    lastPreview=s.preview_frame_id;previewTime=now();
  }
  if(streaming&&previewTime&&now()-previewTime>3800){detach();retryAt=now()+1000;}
  if(streaming&&!feed.hasAttribute('src')&&now()>=retryAt){
    previewTime=now();feed.src='/video_feed?demo='+(++feedRetry);
  }
  const visible=streaming&&!feed.hidden;
  if($('emptyFeed').hidden!==!!visible)$('emptyFeed').hidden=!!visible;
  text('emptyFeed',!s?'正在连接相机':!s.running?'相机未启动':now()<retryAt?'预览暂不可用，正在重连':'正在加载实时画面');
  if(visible&&finite(s.preview_frames)){
    const time=store.camera.time;
    if(!previewSample||s.preview_frames<previewSample.count){
      previewSample={time,count:s.preview_frames};rate=null;
    }else if(time-previewSample.time>1000){
      rate=(s.preview_frames-previewSample.count)*1000/(time-previewSample.time);
      previewSample={time,count:s.preview_frames};
    }
  }
  text('previewRate',visible&&finite(rate)?'预览 '+num(rate,0,' FPS'):'');
  text('previewTags',visible&&finite(s?.preview_tag_count)?s.preview_tag_count+' 个标注':'');
}
feed.onload=()=>{if(feed.hidden&&feed.hasAttribute('src')&&feed.naturalWidth){feed.hidden=false;$('emptyFeed').hidden=true;}};
feed.onerror=()=>{if(feed.hasAttribute('src')){detach();retryAt=now()+2300;preview(live('camera'));}};
const tasks={};
function period(key){
  const a=live('arm'),s=live('camera'),l=live('pair')?.[1];
  const moving=a?.enabled||s?.tags?.length||a?.target_uvh_mm;
  if(key==='camera')return !s?.running?350:moving?65:110;
  if(key==='arm')return moving?76:145;
  if(key==='pair')return l?.teaching||a?.post_state==='recovery'?360:620;
  return 3000;
}
function poll(key){
  let timer,ticket=0;
  const run=async()=>{
    clearTimeout(timer);if(document.hidden)return;
    const id=++ticket,e=epoch,v=version,began=now();
    try{
      const data=await readers[key]();
      if(id!==ticket||e!==epoch||document.hidden)return;
      if(v===version||key==='camera'||key==='cal'){
        const time=now();
        store[key]={data,time};
        if(key==='camera'){
          const frame=data.stream_id+'-'+data.frame_id;
          const fresh=frame!==lastFrameKey;
          if(fresh){lastFrameKey=frame;lastFrameTime=time;}
          if(data.running&&fresh&&!data.deadline_starved){
            history.push({time,fps:data.fps,ms:data.driver_to_coordinates_ms});
            while(time-history[0].time>20000)history.shift();
            historyVersion++;
          }else if(!data.running||time-lastFrameTime>=1300||data.deadline_starved){history=[];historyVersion++;}
        }
      }
    }catch{
      if(id===ticket&&e===epoch){delete store[key];if(key==='camera'){history=[];historyVersion++;}}
    }finally{
      if(id===ticket&&!document.hidden){
        const interval=period(key);
        queue();timer=setTimeout(run,live(key)?Math.max(interval*.35,interval-(now()-began)):Math.max(650,interval));
      }
    }
  };
  tasks[key]=run;run();
}
let raf=0,progressValue=0;
function queue(){if(!raf&&!document.hidden)raf=requestAnimationFrame(render);}
function render(){
  raf=0;
  const s=live('camera'),a=live('arm'),[r,l]=live('pair')||[];
  const cfg=a?.config||s?.config?.arm;
  const video=s?.running,flow=video&&now()-lastFrameTime<1300&&!s.deadline_starved;
  const id=cfg?.target_tag_id;
  const found=flow?s.tags?.filter(t=>t.id===id)||[]:[];
  const tag=found.length===1?found[0]:null,p=tag?.pose,att=p?.aircraft_attitude;
  const active=flow&&a&&found.length<2&&(finite(a.yaw_error_deg)||a.tag_xyz_mm||a.xy_error_mm);
  const motion=active?a:{},xy=motion.xy_error_mm;
  const uvh=motion.target_uvh_mm,margin=motion.margin??tag?.decision_margin;
  const target=active||!!tag,err=found.length>1;
  const armMode=l?.teaching?'放飞控制':r?.teaching?'示教控制':a?.emergency?'急停锁定':a?.motion_paused?'保护暂停':
    a?.post_state==='recovery'?'回收控制':a?.enabled?a.serial_verified?'跟踪启用':'串口核对中':a?.serial_error?'舵机异常':'机械臂待机';
  text('cameraState',!s?'相机失联':!video?'相机已停止':flow?'相机在线':'视觉帧异常',flow?'good':video||!s?'bad':'');
  text('armState',a?armMode:'控制失联',!a||a.emergency||a.serial_error?'bad':a.motion_paused?'warn':a.enabled?'good':'');
  text('mode',!cfg?'模式未知':a?.auto_armed?'自动抓取待命':cfg.auto_grasp?'自动模式':'手动抓取',a?.auto_armed?'good':'');
  text('resolution',s?.resolution?s.resolution.join(' × ')+' · '+(s.capture_format||''):'—');
  text('tagState',!cfg?'等待目标':err?'同 ID 冲突':!flow?'无有效帧':tag?'Tag '+id+(p?' 已定位':' 已检出'):'等待 Tag '+id,err?'warn':p?'good':'');
  text('frame',video&&s.preview_frame_id&&!feed.hidden?'F '+String(s.preview_frame_id).padStart(6,'0'):'F —');
  preview(s);
  const layer=map.update(a?{...a,target_uvh_mm:uvh,tag_xyz_mm:motion.tag_xyz_mm}:null);
  text('sliceHeight',finite(layer?.height)?'H '+num(layer.height)+' mm · '+(uvh?'跟随':'参考'):'无查表数据');
  text('reach',!a?.workspace?'未载入':a.height_blocked?'高度受限':motion.boundary?'边界跟踪':motion.exact_reachable?'精确点可达':!target?'待查表':motion.in_range===false?'超出范围':'精确点未确认',
       a?.height_blocked||motion.boundary||motion.in_range===false?'warn':motion.exact_reachable?'good':'');
  ['U','V','H'].forEach((k,i)=>text(k,num(uvh?.[i])));
  text('aim',s?.config?.landing?.target_pad_mm?.map(n=>num(n,0)).join(' / ')||'—');
  text('bearing',num(motion.arm_yaw_deg,1,'°'));text('heading',num(motion.aircraft_yaw_deg,1,'°'));
  const ph=a?.post_state;
  const starting=currentTask?.id==='track';
  const guard=a?.auto_grasp_guard_remaining_ms;
  text('gateState',!s||!a?'等待数据':err?'目标冲突':l?.teaching||r?.teaching?'人工控制':
    ph==='recovery'?'回收阶段':a.close_confirmed?(a.grip?.position_ok?'J6 位置达标':'夹紧待核对'):a.grabbing?'抓取中':
    starting?'正在启动':a.auto_grasp_guard_waiting?'等待首次跟随':guard>0?'启动保护 '+guard+' ms':!target?'等待目标':
    !cfg.auto_grasp?'手动模式':!a.auto_armed?'自动未启用':!motion.exact_reachable?'精确点受限':motion.stable_ms>0?'稳定计时':'等待达标',
    a?.close_confirmed||a?.grabbing||motion.stable_ms>0?'good':err?'warn':'');
  const values=[xy?.[0],xy?.[1],motion.yaw_error_deg,motion.horizontal_mm_s,motion.vertical_mm_s,uvh?.[2],margin];
  gates.forEach((f,i)=>f(cfg,values[i],i===5&&motion.height_blocked));
  const stable=!a?undefined:starting||!a.enabled||guard>0||a.auto_grasp_guard_waiting?0:motion.stable_ms??0;
  text('duration',num(stable,0));text('durationLimit',num(cfg?.stable_ms,0));
  const fraction=finite(stable)&&cfg?.stable_ms>0?clamp(stable/cfg.stable_ms,0,1):0;
  if(progressValue!==fraction){
    $('progress').toggleAttribute('data-advance',fraction>progressValue);
    $('progress').style.transform='scaleX('+fraction+')';progressValue=fraction;
  }
  if(xy?.length!==2||!xy.every(finite)){path=[];previousFrame=null;}
  else if(previousFrame!==motion.frame_id){previousFrame=motion.frame_id;path.push(xy);if(path.length>22)path.shift();}
  drawPoint(xy,cfg?.xy_tolerance_mm);
  text('tagMeta','ID '+(id??'—')+' · '+(p?.approximate?'估算':s?.config?.calibrated?'内参已标定':s?'未标定':'待同步'));
  for(const k of ['x','y','z'])text(k,num(p?.[k+'_mm']??p?.[k]??motion.tag_xyz_mm?.['xyz'.indexOf(k)]));
  for(const k of ['roll','pitch','yaw'])text(k,num(att?.[k+'_deg']));
  text('error',num(p?.reprojection_error_px??motion.reprojection_error_px,2,' px'));
  text('lookup',num(motion.lookup_ms,2,' ms'));
  drawPose(att&&!att.euler_singular?[att.roll_deg,att.pitch_deg]:null);
  text('fps',num(flow?s.fps:null));text('latency',num(flow?s.driver_to_coordinates_ms:null,2));
  if(paintedHistory!==historyVersion||paintedLayout!==layoutVersion){
    trend('fpsPlot','fps',mint,1);trend('latencyPlot','ms',blue,1);
    paintedHistory=historyVersion;paintedLayout=layoutVersion;
  }
  const ctrl=s?.camera_controls;
  text('camMeta',video?'Tag 36h11 · '+num(s.config?.tag_size_m*1000,0,' mm'):'—');
  text('capture',num(video?s.capture_fps:null,0,' FPS'));
  text('exposure',!video||!ctrl?'—':ctrl.exposure_value_is_manual?num(ctrl.exposure_absolute_100us/10,2,' ms'):'自动');
  text('scan',flow?(s.roi_skip_reason==='no_tracks'&&s.runtime?.background_discovery?'全图搜索':s.scan_mode==='roi'?'ROI':'全图'):'—');
  text('decode',num(flow?s.capture_timing?.decode_ms:null,2,' ms'));
  text('detect',num(flow?s.detector_ms:null,2,' ms'));
  text('solve',num(flow?s.pose_ms:null,2,' ms'));
  buttons(s,a,r,l,armMode,flow,active);
}

let feedback=null;
const all=['cameraBtn','pickup','launch','track','grasp','release','recover','powerOff','reset','emergency'];
let actions=new Map();
function buttons(s,a,r,l,armMode,flow,active){
  const state=!!(a&&r&&l),same=state&&a.enabled===r.enabled&&a.enabled===l.enabled;
  const off=same&&!a.enabled,launchMode=l?.teaching,teaching=launchMode||r?.teaching;
  const track=same&&a.enabled&&!teaching&&!r.launch_active&&!a.emergency;
  const port=a?.serial_ports?.includes(a.config.serial_device);
  const calibration=live('cal');
  const usable=off&&port&&calibration?.running===false&&a.workspace&&!a.gripper_error;
  const slotNames=Object.keys(l?.library?.paths||{});
  const slot=l?.slot||(slotNames.length===1?slotNames[0]:slotNames.length?'选择轨迹':'无取机轨迹');
  const idle=l?.phase==='idle'&&!l?.running;
  const recovery=r?.library?.mode==='semi';
  const next=new Map();
  function allow(id,yes,name,url,data={},priority=false){
    const b=$(id);
    if(name&&b.querySelector('span').textContent!==name)b.querySelector('span').textContent=name;
    const enabled=!b.hidden&&!!yes&&(!currentTask||priority&&currentTask.id!==id);
    if(b.disabled===enabled)b.disabled=!enabled;
    if(enabled)next.set(id,{id,url,data,name,priority});
  }
  const taking=launchMode&&!idle;
  const pending=currentTask?.id;
  // Keep the emergency surface available while a command or a status refresh is in flight.
  const pickupPending=pending==='pickup';
  const trackPending=pending==='track';
  const holding=pickupPending||!!teaching||!!r?.launch_active;
  const stopping=pending==='emergency'||pending==='reset';
  const busyArm=!!(a?.enabled||r?.enabled||l?.enabled||pickupPending||trackPending||stopping);
  const resetReady=!!(a?.enabled&&a.emergency&&a.home_target_sent&&!holding&&!stopping);
  const left=resetReady?'reset':busyArm?'emergency':'track';
  const right=pickupPending||taking||pending==='launch'?'launch':
    trackPending||(!holding&&busyArm)?'powerOff':'pickup';
  for(const id of ['track','emergency','reset'])$(id).hidden=id!==left;
  for(const id of ['pickup','launch','powerOff'])$(id).hidden=id!==right;
  const canBrake=left==='emergency'&&!stopping&&!a?.emergency;
  // The launch controller rejects emergencyHome. Disabling control clears its queue
  // and pending release delay without changing the gripper or commanding a home move.
  const brakeIsHold=holding||(!trackPending&&busyArm&&(!a||(!l&&a.post_state==='recovery')));
  text('stopMode',a?.emergency?'正在回程':brakeIsHold?'保持目标':'开爪回原点');
  $('emergency').title=brakeIsHold?'立即退出控制，停止后续指令，保持最后目标和扭矩，不开爪':'急停将立即开爪并回原点';
  const launchCanStart=idle&&same&&l?.release_pose_ready&&(usable||launchMode&&l.ready)&&a.workspace&&
    l.library?.key===a.workspace.key&&l.jaw_settings&&!l.jaw_settings.error&&slotNames.length;
  allow('pickup',launchCanStart,'取机',api,rec('overviewPickup',true,{name:slotNames.length===1?slot:null}));
  allow('launch',same&&launchMode&&l.overview&&l.ready&&l.release_pose_ready&&l.phase==='waiting'&&l.cycle&&!l.running,
    '释放',api,rec('releaseHome',true,{cycle:l?.cycle}));
  allow('track',usable&&flow&&a.level_available&&a.home_available,'开始跟踪','/api/arm/start');
  allow('grasp',track&&active&&a.gripper_ready&&a.exact_reachable&&a.yaw_ok&&!a.grabbing&&!a.close_confirmed&&!a.motion_paused,
    '手动抓取','/api/arm/grasp');
  allow('release',track&&a.gripper_release_ready,'快速松开','/api/arm/release');
  allow('powerOff',track&&recovery&&r.can_power_off&&a.grip?.position_ok&&a.grip.cycle&&a.grip.cycle===r.grip?.cycle&&!r.child_power_off,r?.child_power_off?'已允许断电':'子机断电',api,rec('childPowerOff',false,{grip_cycle:r?.grip?.cycle}));
  allow('recover',track&&recovery&&r.can_recover&&r.semi_path,'回收',api,rec('recover',false,{name:r?.semi_path}));
  allow('cameraBtn',off&&!!s,s?.running?'停用':'启动相机','/api/camera/'+(s?.running?'stop':'start'));
  allow('emergency',canBrake,'急停',brakeIsHold?'/api/arm/stop':'/api/arm/emergency',{},true);
  allow('reset',resetReady&&same,'解除急停','/api/arm/stop');
  actions=next;
  if($('slots').open&&(!next.has('pickup')||currentTask))$('slots').close();
  const phase={connecting:'核对舵机',picking:'正在取机',waiting:'等待释放',opening:'开爪后延时中',returning:'正在收回',ready:'等待放飞'};
  const post={extending:'抓取伸出',holding:'夹持停留',returning:'回程中',done:'回程已下发',recovery:'回收控制'};
  const issue=a?.serial_error||a?.import_error||a?.gripper_error||l?.delay_warning;
  const task=!state?'状态同步':a.emergency?'急停锁定':a.motion_paused?'保护暂停':taking?(phase[l.phase]||'轨迹执行中'):
      teaching?'示教控制':a.startup_home?'启动归位':post[a.post_state]||(!a.enabled?'系统待机':armMode);
  text('task',task,issue||a?.emergency?'bad':a?.enabled?'good':'');
  const route=recovery&&a?.post_state==='recovery'?r.semi_path+' · 半自动回收':slot+(l?.jaw_settings&&!l.jaw_settings.error?'　·　J6 夹紧 '+l.jaw_settings.close_ticks+' / 张开 '+l.jaw_settings.open_ticks:'')+'　·　释放延时 '+num(l?.release_delay_ms,0,' ms');
  text('route',l?route:'—');
  let msg=!state?'正在连接板卡，等待同步控制状态':issue||(
    taking?(!l.overview&&l.phase!=='idle'?'请在子机释放页继续原流程':l.phase==='waiting'?'保持夹紧，请目视确认夹持、就位和回程净空后释放':l.message):
    teaching?'示教中，请使用原控制页或退出控制':calibration?.running?'标定服务已启用，取机和跟踪暂停':
    !port?'机械臂串口不可用':r.can_recover?(a.grip?.message||'等待 J6 回读'):
    !a.enabled&&!l?.release_pose_ready?'取机前请在子机释放页采集释放后姿态':
    !a.enabled?(s?.running?'取机会执行轨迹，开始跟踪会先回原点':'相机已停止，取机可独立使用'):a.message);
  let tone=issue?'bad':'';
  if(feedback&&feedback.until>now()&&!issue){msg=feedback.msg;tone=feedback.tone;}
  if(currentTask){msg='正在请求'+currentTask.name+'…';tone='warn';}
  if(r?.can_power_off&&track&&!r.child_power_off&&!issue&&!currentTask)msg='请目视确认夹稳，再点右侧子机断电';
  if(a?.emergency){msg=resetReady?'已发送原点指令，确认停稳后点左侧解除急停':a.message;msg+=a.gripper_error||'';tone='bad';}
  if(a?.grip?.log_error)msg+=' · 日志写入异常';
  if(r?.can_recover&&!r?.can_power_off&&!r?.child_power_off&&!tone)tone='warn';
  text('info',msg,tone);
  const hint=slot+' · 立即执行已保存轨迹，结束后保持夹紧';
  if($('pickup').title!==hint)$('pickup').title=hint;
}
$('launch').title='立即开爪，按板卡默认延时移至示教的释放后姿态。请先确认路径净空。';
$('track').title='开始时五轴直接回标定原点，请确保路径无障碍';

function sync(){
  version++;
  for(const fn of Object.values(tasks))fn();
}
async function perform(action){
  const id=action.id;
  if(currentTask&&!action.priority)return;
  if(id==='powerOff')action.data.visual_confirmed=true; // “已夹稳，断电”即本轮人工确认
  currentTask=action;version++;const own=++rev;render();
  try{
    const reply=await request(action.url,action.data,12000);
    if(own!==rev)return;
    // Use the command acknowledgement immediately, without waiting for the next poll.
    if(action.url.startsWith('/api/arm/')&&action.url!==api&&typeof reply.enabled==='boolean')
      store.arm={data:reply,time:now()};
    if(action.url===api&&typeof reply.teaching==='boolean'&&store.pair){
      store.pair.data[action.data.launch?1:0]=reply;
    }
    const notes={
      pickup:'已请求取机，请观察夹持和到位情况',launch:'已请求开爪，延时后移至释放后姿态，请确认子机脱离',
      track:'跟踪已启动，五轴将先回原点',release:'已确认松开指令，请检查实际开度',
      powerOff:'已允许子机断电',reset:'已解除急停，系统待机',
      emergency:action.url==='/api/arm/stop'?'已停止后续指令，保持最后目标和夹爪状态':'已请求急停开爪并回原点',grasp:'已请求精确抓取，请确认实际夹持情况',recover:'已请求执行回收轨迹'
    };
    feedback={msg:notes[id]||action.name+'指令已确认',tone:'good',until:now()+1600};
  }catch(e){
    if(own!==rev)return;
    feedback={msg:e.name==='TimeoutError'||e instanceof TypeError?'操作结果未确认，请检查实机与连接':e.message,tone:'bad',until:now()+7500};
  }finally{
    if(own===rev){
      currentTask=null;sync();queue();
    }
  }
}
function invoke(id){
  render();
  const item=actions.get(id);
  if(!item)return;
  if(id==='pickup'&&!item.data.name){
    const panel=$('slots');$('choices').replaceChildren();
    for(const name of Object.keys(live('pair')[1].library.paths)){
      const b=document.createElement('button');b.textContent='取机 · '+name;
      b.onclick=()=>{
        panel.close();render();
        const pick=actions.get('pickup');
        if(pick&&Object.hasOwn(live('pair')[1].library.paths,name))perform({...pick,data:{...pick.data,name}});
      };
      $('choices').append(b);
    }
    panel.showModal();return;
  }
  perform(item);
}
for(const id of all)$(id).onclick=()=>invoke(id);
$('dismiss').onclick=()=>$('slots').close();
$('fullscreen').onclick=async()=>{
  try{
    if(document.fullscreenElement)await document.exitFullscreen();
    else await document.documentElement.requestFullscreen();
  }catch{feedback={msg:'当前浏览器不支持页面全屏',tone:'warn',until:now()+4000};queue();}
};
function tick(){
  text('clock',new Date().toLocaleTimeString('zh-CN',{hour12:false,hour:'2-digit',minute:'2-digit',second:'2-digit'}));queue();
}
for(const key of Object.keys(readers))poll(key);
tick();setInterval(tick,500);
function suspend(){
  epoch++;detach();history=[];historyVersion++;path=[];drawPose(null);drawPoint(null);
  for(const k of Object.keys(store))delete store[k];
  for(const k of all)$(k).disabled=true;
}
function restart(){if(!document.hidden){sync();queue();}}
document.addEventListener('visibilitychange',()=>document.hidden?suspend():restart());
window.addEventListener('pagehide',suspend);
window.addEventListener('pageshow',e=>{if(e.persisted)restart();});
window.addEventListener('resize',()=>{layoutVersion++;queue();});
})();
