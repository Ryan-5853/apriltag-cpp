/* Top view of ArmLookup::slice. U points up, V right. Cell centres, the
   projected Tag and the arm's true pivot share one millimetre scale. */
(() => {
  'use strict';
  const TAU = 2 * Math.PI;
  const rad = a => a * Math.PI / 180;
  const clamp = (v, a, b) => Math.min(b, Math.max(a, v));
  const vector = (v,n=3) => Array.isArray(v) && v.length===n && v.every(Number.isFinite);
  const ink = '#dbe8ec', muted = '#849ca8', teal = '#54dec5', amber = '#ffba71';
  const mono = 'ui-monospace, Consolas, monospace';
  const project = (ws,p) => vector(p) && ws.axes_camera?.length===3 &&
    ws.axes_camera.every(a => vector(a)) ?
    ws.axes_camera.map(a => a[0]*p[0] + a[1]*p[1] + a[2]*p[2]) : null;
  function layout(ws,w,h) {
    const [nu,nv]=ws.size, [u0,v0]=ws.low_uv_mm, step=ws.step_mm;
    const pivot=project(ws,ws.center_camera_mm);
    const u1=u0+nu*step, v1=v0+nv*step;
    const mid=pivot?.[1]??(v1+v0)/2, bottom=Math.min(pivot?.[0]??u0,u0);
    const margin=w<390?17:25, top=25, foot=26;
    const s=Math.min((w/2-margin)/Math.max(v1-mid,mid-v0),
      (h-top-foot)/(Math.max(u1,pivot?.[0]??u1)-bottom));
    const x=v=>w/2+(v-mid)*s, y=u=>h-foot-(u-bottom)*s;
    return {w,h,x,y,s,nu,nv,u0,v0,step,pivot,ox:x(mid),oy:y(pivot?.[0]??bottom)};
  }
  function line(ctx,x,y,a,b,color,width=1) {
    ctx.strokeStyle=color;
    ctx.lineWidth=width;
    ctx.beginPath();ctx.moveTo(x,y);ctx.lineTo(a,b);ctx.stroke();
  }
  function ring(ctx,x,y,r,color,width=1) {
    ctx.strokeStyle=color;ctx.lineWidth=width;
    ctx.beginPath();ctx.arc(x,y,r,0,TAU);ctx.stroke();
  }
  function label(ctx,text,x,y,color=muted,anchor='center',font='11px '+mono) {
    ctx.fillStyle=color;ctx.font=font;ctx.textAlign=anchor;
    ctx.textBaseline='middle';ctx.fillText(text,x,y);
  }
  function fan(ctx,g,mask) {
    const {w,h,x,y,s,nu,nv,step,u0,v0,pivot,ox,oy}=g;
    const dense=h<260||w<410;
    const px=step*s;
    const pt=(r,angle)=>[ox+r*Math.sin(rad(angle)),oy-r*Math.cos(rad(angle))];
    const extent=Math.hypot(ox,oy);
    const arc=(radius,span,color,lw=1)=>{
      ctx.strokeStyle=color;ctx.lineWidth=lw;
      ctx.beginPath();ctx.arc(ox,oy,radius,-Math.PI/2-rad(span),-Math.PI/2+rad(span));ctx.stroke();
    };
    if(pivot) {
      ctx.save();
      ctx.beginPath();ctx.rect(0,0,w,h);ctx.clip();
      for(let r=50;r*s<extent;r+=50)
        arc(r*s,88,r%100?'rgba(130,163,177,.075)':'rgba(130,163,177,.21)');
      for(let a=-75;a<=75;a+=15)
        line(ctx,...pt(6,a),...pt(extent,a),a===0?'rgba(164,196,208,.32)':'rgba(130,163,177,.15)');
      const outer=oy-23;
      const span=Math.min(60,Math.floor(Math.asin(Math.min(1,(ox-17)/(outer+13)))*180/Math.PI/15)*15);
      arc(outer,span,'rgba(139,169,182,.32)');
      for(let a=-span;a<=span;a+=3) {
        const main=a%15===0;
        line(ctx,...pt(outer,a),...pt(outer+(main?5:2),a),main?'#7997a6':'#415361');
        if(main&&(!dense||a%30===0))
          label(ctx,(a>0?'+':'')+a+'°',...pt(outer+13,a),muted,'center','10px '+mono);
      }
      ctx.restore();
    }
    // The 1-bit samples are retained verbatim. The fine edge runs only
    // along exposed cell borders, including any holes in the calibration.
    if(mask) {
      const on=(u,v)=>u>=0&&u<nu&&v>=0&&v<nv&&mask[v*nu+u]==='1';
      const fill=ctx.createLinearGradient(0,y(u0+nu*step),0,y(u0));
      fill.addColorStop(0,'#56dfc692');fill.addColorStop(.6,'#30cbb879');fill.addColorStop(1,'#18928755');
      ctx.fillStyle=fill;
      const gap=clamp(px*.12,.4,1.1);
      ctx.beginPath();
      for(let v=0;v<nv;v++)for(let u=0;u<nu;u++) {
        if(!on(u,v))continue;
        const l=x(v0+v*step), t=y(u0+(u+1)*step), r=l+px, b=t+px;
        ctx.fillRect(l+gap/2,t+gap/2,px-gap,px-gap);
        if(!on(u+1,v)){ctx.moveTo(l,t);ctx.lineTo(r,t);}
        if(!on(u-1,v)){ctx.moveTo(l,b);ctx.lineTo(r,b);}
        if(!on(u,v-1)){ctx.moveTo(l,t);ctx.lineTo(l,b);}
        if(!on(u,v+1)){ctx.moveTo(r,t);ctx.lineTo(r,b);}
      }
      ctx.lineWidth=1.15;ctx.strokeStyle='#67dfc7dc';ctx.stroke();
    }
    if(pivot) {
      // Quiet radial labels on the negative side, clear of the workspace.
      for(let r=100;r*s<oy-25;r+=100){
        const [rx,ry]=pt(r*s,-64);
        if(rx<17||ry<16||ry>oy-9)continue;
        ctx.save();ctx.lineWidth=4;ctx.strokeStyle='#10171d';ctx.font='10px '+mono;
        ctx.textAlign='center';ctx.textBaseline='middle';
        ctx.strokeText(String(r),rx,ry);
        label(ctx,String(r),rx,ry,muted,'center',ctx.font);ctx.restore();
      }
      ctx.fillStyle='#10171d';ctx.beginPath();ctx.arc(ox,oy,7,0,TAU);ctx.fill();
      ring(ctx,ox,oy,6,'#9db6c1');
      line(ctx,ox-10,oy,ox+10,oy,ink);
      line(ctx,ox,oy-10,ox,oy+5,ink);
      label(ctx,'旋转中心',ox,oy+15,'#aebfca','center','11px system-ui');
    }
    const length=s*100, bx=14, by=h-14;
    if(length<w*.35) {
      line(ctx,bx,by,bx+length,by,muted);
      for(const f of [0,.5,1])line(ctx,bx+length*f,by-4,bx+length*f,by+2,muted);
      label(ctx,'100 mm',bx,by-14,muted,'left');
    }
    const ax=w-47,ay=h-14;
    line(ctx,ax,ay,ax,ay-21,muted);line(ctx,ax,ay,ax+21,ay,muted);
    line(ctx,ax-3,ay-17,ax,ay-21,muted);line(ctx,ax+3,ay-17,ax,ay-21,muted);
    line(ctx,ax+17,ay-3,ax+21,ay,muted);line(ctx,ax+17,ay+3,ax+21,ay,muted);
    label(ctx,'U',ax,ay-30,ink);label(ctx,'V',ax+30,ay,ink);
  }
  function overlay(ctx,g,target,tag) {
    const {w,h,x,y,ox,oy,pivot}=g;
    const point=p=>{
      if(!p)return null;
      const a=x(p[1]),b=y(p[0]);
      // A boundary chevron retains direction without pretending to be a cell.
      const f=Math.max(1,Math.abs(a-ox)/(w/2-12),(oy-b)/(oy-12),(b-oy)/(h-oy-12));
      return {x:ox+(a-ox)/f,y:oy+(b-oy)/f,angle:Math.atan2(b-oy,a-ox),out:f>1};
    };
    const t=point(target),p=point(tag);
    if(t&&pivot)line(ctx,ox,oy,t.x,t.y,'#7af6df90',1.2);
    if(t&&p){
      ctx.setLineDash([4,4]);line(ctx,t.x,t.y,p.x,p.y,'#ffca8fbe',1.3);ctx.setLineDash([]);
    }
    for(const v of [t,p]){
      if(!v)continue;
      const color=v===p?amber:teal;
      ctx.save();ctx.translate(v.x,v.y);ctx.fillStyle=color;
      if(v.out){
        ctx.rotate(v.angle);ctx.beginPath();
        ctx.moveTo(8,0);ctx.lineTo(-6,6);ctx.lineTo(-3,0);ctx.lineTo(-6,-6);ctx.closePath();
        ctx.strokeStyle='#10171d';ctx.lineWidth=3;ctx.stroke();ctx.fill();
      }else if(v===p){
        ctx.rotate(Math.PI/4);ctx.fillStyle='#161d23';
        ctx.fillRect(-5,-5,10,10);ctx.strokeStyle=color;ctx.lineWidth=2;ctx.strokeRect(-5,-5,10,10);
        ctx.fillStyle=color;ctx.fillRect(-2,-2,4,4);
      }else{
        ring(ctx,0,0,10,'#0b191e',3);ring(ctx,0,0,10,teal,1.5);
        ctx.beginPath();ctx.arc(0,0,5,0,TAU);ctx.fill();ring(ctx,0,0,5,'#10171d',1.2);
        for(let i=0;i<4;i++){line(ctx,8,0,14,0,ink);ctx.rotate(Math.PI/2);}
      }
      ctx.restore();
    }
    // The next frame only has to restore the previous marks and their lines.
    const a=t||p,b=p||t,c=t&&pivot?{x:ox,y:oy}:a;
    return [Math.min(a.x,b.x,c.x)-16,Math.min(a.y,b.y,c.y)-16,
      Math.max(a.x,b.x,c.x)+16,Math.max(a.y,b.y,c.y)+16];
  }
  window.createDemoMap = canvas => {
    const ctx=canvas.getContext('2d',{willReadFrequently:true}),slices=new Map(),layers=new Map();
    const reduce=window.matchMedia?.('(prefers-reduced-motion: reduce)');
    let ws=null,target=null,tag=null,index=26,dead=false,pending=null,frame=0,retry=0;
    let w=0,h=0,ratio=0,base=null,failed=false,g=null,dirty=null,measure=true;
    let lastSample=0,fromTarget=null,fromTag=null,start=0,duration=0;
    const queue=()=>{if(!dead&&!frame&&!document.hidden)frame=requestAnimationFrame(draw);};
    const resize=()=>{measure=true;queue();};
    const same=(a,b)=>a===b||!!(a&&b&&a[0]===b[0]&&a[1]===b[1]);
    const progress=now=>duration?clamp((now-start)/duration,0,1):1;
    function interpolate(from,to,t){
      if(!to||!from||t===1)return to;
      return [from[0]+(to[0]-from[0])*t,from[1]+(to[1]-from[1])*t];
    }
    // An immutable raster per recent height avoids rebuilding the cell grid
    // when measurements alternate between neighbouring slices.
    function layer(){
      const mask=slices.get(index);
      const key=!ws?'empty':mask?index:failed?'failed':'loading';
      if(base?.key===key)return base;
      if(layers.has(key)){
        const cached=layers.get(key);
        layers.delete(key);layers.set(key,cached);
        return cached;
      }
      const bg=document.createElement('canvas');
      bg.width=canvas.width;bg.height=canvas.height;
      const c=bg.getContext('2d',{willReadFrequently:true});
      c.setTransform(ratio,0,0,ratio,0,0);
      if(g)fan(c,g,mask);
      const note=!ws?'等待工作区数据':failed&&!mask?'切片读取失败，正在重试':
        mask&&!mask.includes('1')?'本高度无可查网格':!mask?'正在读取切片':'';
      if(note){
        c.fillStyle='#10171dea';c.fillRect(w/2-84,h/2-14,168,28);
        label(c,note,w/2,h/2,ink,'center','12px system-ui');
      }
      const result={key,bg};
      // Keep raw masks for all 49 heights but bound high-DPI backing stores.
      const count=clamp(Math.floor(4e6/(bg.width*bg.height)),1,5);
      while(layers.size>=count)layers.delete(layers.keys().next().value);
      layers.set(key,result);
      return result;
    }
    function draw(){
      frame=0;
      if(dead||document.hidden)return;
      if(measure){
        measure=false;
        const W=canvas.clientWidth,H=canvas.clientHeight,R=window.devicePixelRatio||1;
        if(w!==W||h!==H||ratio!==R){
          w=W;h=H;ratio=R;g=base=dirty=null;layers.clear();
          canvas.width=Math.round(w*ratio);canvas.height=Math.round(h*ratio);
        }
      }
      if(w<90||h<80)return;
      if(ws&&!g)g=layout(ws,w,h);
      const next=layer();
      ctx.setTransform(1,0,0,1,0,0);
      if(next!==base){
        base=next;
        ctx.clearRect(0,0,canvas.width,canvas.height);
        ctx.drawImage(base.bg,0,0);
      }else if(dirty){
        const x=Math.max(0,Math.floor(dirty[0]*ratio)),y=Math.max(0,Math.floor(dirty[1]*ratio));
        const dx=Math.min(canvas.width,Math.ceil(dirty[2]*ratio))-x;
        const dy=Math.min(canvas.height,Math.ceil(dirty[3]*ratio))-y;
        if(dx>0&&dy>0){
          ctx.clearRect(x,y,dx,dy);
          ctx.drawImage(base.bg,x,y,dx,dy,x,y,dx,dy);
        }
      }
      dirty=null;
      if(!g||(!target&&!tag))return;
      const t=progress(performance.now());
      ctx.setTransform(ratio,0,0,ratio,0,0);
      dirty=overlay(ctx,g,interpolate(fromTarget,target,t),interpolate(fromTag,tag,t));
      if(t<1)queue();
    }
    function paintNow(){
      cancelAnimationFrame(frame);
      draw();
    }
    async function request(){
      if(dead||pending||retry||!ws||slices.has(index)||document.hidden)return;
      const current=index,key=ws.key,ctrl=new AbortController();
      pending=ctrl;
      const timer=setTimeout(()=>ctrl.abort(),3000);
      try {
        const res=await fetch('/api/arm/slice/'+current,{cache:'no-store',signal:ctrl.signal});
        if(!res.ok)throw Error();
        const data=await res.json();
        if(pending!==ctrl)return;
        if(data.key!==key||data.index!==current||typeof data.mask!=='string'||
            data.mask.length!==ws.size[0]*ws.size[1]||/[^01]/.test(data.mask))throw Error();
        slices.set(current,data.mask);
        if(current===index)failed=false;
      }catch{
        if(pending!==ctrl||dead||current!==index)return;
        failed=true;retry=setTimeout(()=>{retry=0;request();},1800);
      }finally{
        clearTimeout(timer);
        if(pending===ctrl){
          pending=null;
          if(current===index)queue();
          else request();
        }
      }
    }
    const observer=new ResizeObserver(resize);
    observer.observe(canvas);
    function cancel(){
      pending?.abort();pending=null;clearTimeout(retry);retry=0;failed=false;
      cancelAnimationFrame(frame);frame=0;
      target=tag=fromTarget=fromTag=dirty=base=null;
      lastSample=duration=0;
    }
    function visibility(){
      if(!document.hidden){resize();return;}
      cancel();index=26;
      ctx.setTransform(1,0,0,1,0,0);
      ctx.clearRect(0,0,canvas.width,canvas.height);
    }
    document.addEventListener('visibilitychange',visibility);
    window.addEventListener('resize',resize);
    return {
      update(state){
        if(dead)return null;
        const next=state?.workspace;
        const valid=next?.key&&vector(next.size,2)&&next.size.every(n=>n>0&&n<=70)&&
          vector(next.low_uv_mm,2)&&vector(next.heights_mm,2)&&Number.isFinite(next.step_mm)&&next.step_mm>0;
        if(ws?.key!==(valid?next.key:undefined)){
          cancel();slices.clear();layers.clear();g=null;ws=valid?next:null;index=26;
        }
        if(ratio!==(window.devicePixelRatio||1))measure=true;
        if(!ws){
          if(!base||measure)paintNow();
          return {height:null,index:null};
        }
        const [lo,hi]=ws.heights_mm;
        const t=vector(state.target_uvh_mm)?state.target_uvh_mm:null;
        const p=project(ws,state.tag_xyz_mm);
        const old=index;
        index=t&&hi>lo?clamp(Math.round(48*(t[2]-lo)/(hi-lo)),0,48):26;
        if(index!==old){
          clearTimeout(retry);retry=0;failed=false;
        }
        if(!same(target,t)||!same(tag,p)){
          const now=performance.now(),dt=now-lastSample,f=progress(now);
          fromTarget=interpolate(fromTarget,target,f);
          fromTag=interpolate(fromTag,tag,f);
          // Never tween from missing telemetry, across jumps or to a lost point.
          const distance=(a,b)=>a&&b?Math.hypot(a[0]-b[0],a[1]-b[1]):0;
          const move=Math.max(distance(fromTarget,t),distance(fromTag,p));
          const continuous=!!target===!!t&&!!tag===!!p&&dt<250&&move<ws.step_mm*10;
          duration=continuous&&!reduce?.matches&&move*(g?.s||1)>.4?clamp(dt*.8,25,85):0;
          lastSample=start=now;
          target=t;tag=p;
          if(duration&&index===old)queue();
          else paintNow();
        }else if(!base||measure||index!==old)paintNow();
        request();
        return {height:lo+(hi-lo)*index/48,index};
      },
      destroy(){
        dead=true;cancel();observer.disconnect();
        document.removeEventListener('visibilitychange',visibility);
        window.removeEventListener('resize',resize);
        slices.clear();layers.clear();
      }
    };
  };
})();
