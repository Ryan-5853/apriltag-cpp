// Browser-only capture for the board's plain HTTP origin. The same MJPEG
// image and instruments are composited locally. No screen access or upload.
(() => {
'use strict';
const $=id=>document.getElementById(id);
const button=$('record'),label=button.querySelector('span'),notice=$('recordNotice');
const link=notice.querySelector('a'),feed=$('feed'),dialog=$('slots');
const clock=n=>String(n).padStart(2,'0');
const elapsed=t=>clock(Math.floor(t/60))+':'+clock(Math.floor(t%60));
const stamp=d=>d.getFullYear()+clock(d.getMonth()+1)+clock(d.getDate())+'-'+
  clock(d.getHours())+clock(d.getMinutes())+clock(d.getSeconds());
let current=null,noticeTimer=0,downloadUrl='';
function message(s,download=false){
  clearTimeout(noticeTimer);
  notice.querySelector('span').textContent=s;
  link.hidden=!download;notice.hidden=false;
  noticeTimer=setTimeout(()=>{notice.hidden=true;},download?14000:7600);
}
notice.querySelector('button').onclick=()=>{notice.hidden=true;};
function mode(state){
  const recording=state==='recording';
  button.disabled=state==='loading'||state==='saving';
  button.setAttribute('aria-pressed',String(recording));
  button.title=recording?'停止录制并下载到本机':'在本机录制整个演示页（无声）';
  button.setAttribute('aria-label',recording?'停止录制并下载':'开始录制整个演示页');
  label.textContent=recording?'停止 00:00':state==='loading'?'准备中':state==='saving'?'保存中':'录制';
}

// Use the browser's own CSS layout for the text layer. Keep live image and
// canvas pixels out of the XML, so snapshots never create a second MJPEG client.
const serializer=new XMLSerializer();
const instruments=['map','alignment','horizon','fpsPlot','latencyPlot'].map($);
const xml=el=>serializer.serializeToString(el);
const dimensions=()=>[document.documentElement.clientWidth,Math.max(document.body.scrollHeight,
  document.body.offsetHeight,document.documentElement.clientHeight)];
function pageStyle(){
  const active=rules=>Array.from(rules,r=>r.type===CSSRule.MEDIA_RULE?
    (matchMedia(r.conditionText).matches?active(r.cssRules):''):r.cssText).join('\n');
  const css=Array.from(document.styleSheets,s=>active(s.cssRules)).join('\n');
  const root=getComputedStyle(document.documentElement);
  // A narrow device may have several screenfuls of content. Keep its original
  // viewport units and capture the action bar once, at the end of the page.
  return css.replace(/([\d.]+)s?v([wh])\b/g,(_,v,axis)=>Number(v)*(axis==='w'?innerWidth:innerHeight)/100+'px')+
    '\nhtml,body{font:'+root.fontSize+'/1.4 '+root.fontFamily+';font-variant-numeric:tabular-nums}'+
    '\n.console{position:static} #recordNotice,.finder{display:none!important} *{transition:none!important}';
}
function box(el){
  const r=el.getBoundingClientRect();
  return [r.left+scrollX,r.top+scrollY,r.width,r.height];
}
async function snapshot(job){
  const [w,h]=dimensions();
  const rects=instruments.map(box),cam=box(feed),slot=dialog.open?box(dialog):null;
  if(!job.css)job.css=pageStyle();
  const grid=getComputedStyle(document.body).gridTemplateRows;
  const style=job.css+'body{grid-template-rows:'+grid+'}.deck{grid-template-rows:'+
    getComputedStyle(document.querySelector('.deck')).gridTemplateRows+'}'+
    (slot?'dialog[open]{position:absolute;inset:auto;margin:0;left:'+slot[0]+'px;top:'+slot[1]+'px}':'');
  const body=xml(document.body).replace(/<img\b[^>]*>/gi,'').replace(/<a\b[^>]*\bdownload=[^>]*>[^<]*<\/a>/gi,'');
  const svg='<svg xmlns="http://www.w3.org/2000/svg" width="'+w+'" height="'+h+'">'+
    '<foreignObject width="100%" height="100%"><html xmlns="http://www.w3.org/1999/xhtml">'+
    '<head><style><![CDATA['+style+']]></style></head>'+body+'</html></foreignObject></svg>';
  const img=new Image();
  img.src='data:image/svg+xml;charset=utf-8,'+encodeURIComponent(svg);
  await img.decode();
  if(current!==job||job.stopped)return;
  const bg=job.bg;
  if(bg.width!==w||bg.height!==h){bg.width=w;bg.height=h;}
  const ctx=bg.getContext('2d',{alpha:false,willReadFrequently:true});
  ctx.fillStyle='#090e13';ctx.fillRect(0,0,w,h);ctx.drawImage(img,0,0);
  job.layout={w,h,rects,cam,slot};
}
function preview(ctx,[x,y,w,h]){
  if(!feed.naturalWidth||feed.hidden||!w||!h)return;
  ctx.save();ctx.translate(x,y);
  const s=Math.min(w/feed.naturalWidth,h/feed.naturalHeight);
  const iw=feed.naturalWidth*s,ih=feed.naturalHeight*s;
  ctx.drawImage(feed,(w-iw)*.5,(h-ih)*.5,iw,ih);
  ctx.globalAlpha=.72;ctx.strokeStyle='#b3d6d4';ctx.lineWidth=2;
  for(const [a,b] of [[1,1],[1,-1],[-1,1],[-1,-1]]){
    const px=a===1?9:w-9,py=b===1?9:h-9;
    ctx.beginPath();ctx.moveTo(px,py+15*b);ctx.lineTo(px,py);ctx.lineTo(px+15*a,py);ctx.stroke();
  }
  ctx.translate(w/2,h/2);ctx.strokeStyle='#d7eeec';ctx.lineWidth=1;
  for(let i=0;i<4;i++){ctx.rotate(Math.PI/2);ctx.beginPath();ctx.moveTo(4,0);ctx.lineTo(13,0);ctx.stroke();}
  ctx.restore();
}
function composite(job){
  const {w,h,rects,cam,slot}=job.layout,{canvas,ctx,bg}=job;
  const scale=Math.min(canvas.width/w,canvas.height/h);
  ctx.setTransform(1,0,0,1,0,0);
  ctx.fillStyle='#090e13';ctx.fillRect(0,0,canvas.width,canvas.height);
  ctx.setTransform(scale,0,0,scale,(canvas.width-w*scale)/2,(canvas.height-h*scale)/2);
  ctx.drawImage(bg,0,0);
  preview(ctx,cam);
  instruments.forEach((el,i)=>{if(el.width&&el.height)ctx.drawImage(el,...rects[i]);});
  if(slot){
    ctx.fillStyle='#03070bcc';ctx.fillRect(0,0,w,h);
    ctx.drawImage(bg,...slot,...slot);
  }
}
function loop(job,ts){
  if(current!==job||job.stopped)return;
  const seconds=Math.floor((ts-job.start)/1000);
  if(seconds>job.seconds){job.seconds=seconds;label.textContent='停止 '+elapsed(seconds);}
  // Text only changes on telemetry updates. The video and moving marks follow
  // the faster frame clock. At most one CSS rasterization may be in flight.
  if(!job.busy&&ts-job.lastLayer>=100){
    job.lastLayer=ts;job.busy=true;
    snapshot(job).catch(()=>stop(job,'页面合成中断')).finally(()=>{job.busy=false;});
  }
  if(ts>=job.due){
    try{composite(job);}catch{stop(job,'图像合成中断');return;}
    job.due=Math.max(job.due,ts-16)+1000/30;
  }
  job.frame=requestAnimationFrame(t=>loop(job,t));
}
function stop(job,reason=''){
  if(!job||current!==job||job.stopped)return;
  job.stopped=true;job.reason=reason;
  cancelAnimationFrame(job.frame);mode('saving');
  if(job.recorder&&job.recorder.state!=='inactive')job.recorder.stop();
  else if(!job.recorder)finish(job);
}
function finish(job){
  if(current!==job)return;
  cancelAnimationFrame(job.frame);
  job.stream?.getTracks().forEach(t=>t.stop());
  current=null;mode('idle');
  if(!job.parts.length){
    message(job.reason||'未生成有效视频，请使用桌面版 Edge 或 Chrome 重试');return;
  }
  const type=job.recorder.mimeType||job.parts[0].type||'video/webm';
  const blob=new Blob(job.parts,{type});
  job.parts.length=0;
  if(downloadUrl)URL.revokeObjectURL(downloadUrl);
  downloadUrl=URL.createObjectURL(blob);link.href=downloadUrl;
  link.download='视觉对接-'+job.name+(type.includes('mp4')?'.mp4':'.webm');
  message((job.reason?job.reason+' · ':'')+'录像已生成　'+(blob.size/1048576).toFixed(1)+' MB',true);
  link.click();
  const url=downloadUrl;
  setTimeout(()=>{
    if(downloadUrl!==url)return;
    URL.revokeObjectURL(url);downloadUrl='';link.removeAttribute('href');link.hidden=true;
  },120000);
}
async function start(){
  if(current)return;
  if(!window.MediaRecorder||!HTMLCanvasElement.prototype.captureStream){
    message('浏览器不支持本地录制，请使用桌面版 Edge 或 Chrome');return;
  }
  const job={name:stamp(new Date()),parts:[],size:0,seconds:0,bg:document.createElement('canvas'),
    canvas:document.createElement('canvas'),lastLayer:0,due:0};
  current=job;notice.hidden=true;mode('loading');
  try{
    const [w,h]=dimensions(),scale=Math.min(1,1920/w,2160/h,Math.sqrt(2073600/(w*h)));
    job.canvas.width=2*Math.round(w*scale/2);job.canvas.height=2*Math.round(h*scale/2);
    job.ctx=job.canvas.getContext('2d',{alpha:false,willReadFrequently:true});
    mode('recording');await snapshot(job);
    if(current!==job||job.stopped)return;
    composite(job);
    // The compositor already limits drawing to 30 Hz. A second sampling timer
    // at the same frequency can miss frames when the two clocks drift.
    job.stream=job.canvas.captureStream();
    for(const mimeType of ['video/mp4;codecs=avc1.42002a','video/webm;codecs=vp8','video/webm','video/mp4','']){
      if(mimeType&&!MediaRecorder.isTypeSupported(mimeType))continue;
      try{
        job.recorder=new MediaRecorder(job.stream,{...(mimeType?{mimeType}:{}),videoBitsPerSecond:6500000});
        job.recorder.start(1000);
        break;
      }catch{job.recorder=null;}
    }
    const recorder=job.recorder;
    if(!recorder)throw Error('No video encoder');
    recorder.ondataavailable=e=>{
      if(!e.data.size)return;
      job.parts.push(e.data);job.size+=e.data.size;
      if(job.size>=512*1024*1024)stop(job,'已达到单段大小上限');
    };
    recorder.onerror=()=>{job.reason='编码中断，请检查浏览器的视频编码支持';};
    recorder.onstop=()=>finish(job);
    job.start=job.lastLayer=performance.now();
    loop(job,job.start);
  }catch(e){
    job.reason='无法启动本地录制，请使用桌面版 Edge 或 Chrome';
    finish(job);
  }
}
button.addEventListener('click',()=>current?stop(current):start());
window.addEventListener('resize',()=>{if(current){current.css=null;current.lastLayer=0;}});
document.addEventListener('visibilitychange',()=>{
  if(document.hidden)stop(current,'页面已转入后台，录制结束');
});
window.addEventListener('beforeunload',e=>{
  if(current){e.preventDefault();e.returnValue='';}
});
})();
