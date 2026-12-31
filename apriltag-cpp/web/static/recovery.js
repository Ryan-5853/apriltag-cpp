// Share editor controls, keeping draft, polling and point libraries separate.
function setupTrajectoryEditor(launch) {
  const prefix=launch?'lf':'rc';
  let cycle='',gripCycle='';
  const overview = id => document.getElementById('overview'+id);
  function disableOverview(){
    for(const id of ['Pickup','Release','Slot','Delay','SaveDelay'])overview(id).disabled=true;
  }
  let launchState=null, delayEdited=false;
  function refreshDelay(){
    const s=launchState;
    if(!s)return;
    const input=overview('Delay'), save=overview('SaveDelay');
    const waiting=s.overview&&s.ready&&s.teaching&&s.phase==='waiting'&&s.cycle&&!s.running;
    const idle=s.phase==='idle'&&!s.running&&(!s.enabled||s.teaching&&s.ready);
    if(!delayEdited&&s.phase!=='opening')input.value=s.release_delay_ms;
    const valid=input.validity.valid;
    const changed=input.valueAsNumber!==s.release_delay_ms;
    input.disabled=!(idle||waiting);
    save.disabled=input.disabled||!valid||(!changed&&!s.delay_warning);
    overview('Release').disabled=!waiting||!valid||!s.release_pose_ready;
    const note=overview('DelayNote');
    note.dataset.invalid=String(!valid||!!s.delay_warning);
    note.textContent=!valid?'请输入 0–5000 的整数毫秒值。':
      (s.delay_warning||'默认 '+s.release_delay_ms+' ms')+
      (changed?' · 本次使用 '+input.value+' ms':'')+
      '　移至释放后姿态 · 最大速度 '+s.home_speed+' ticks/s · 加速度 '+s.home_acceleration;
  }
  function showOverview(s,labels){
    const idle=s.phase==='idle'&&!s.running;
    const available=!s.enabled||s.teaching&&s.ready;
    const other=s.enabled&&!s.teaching;
    const slot=overview('Slot');
    slot.value=el('Slot').value;
    slot.disabled=!idle||!available;
    overview('Pickup').disabled=!idle||!available||!slot.value||!s.release_pose_ready;
    const pose=s.release_pose_ready?'释放后姿态 · '+s.library.release_pose.map((q,i)=>'J'+(i+1)+' '+q).join(' / ')+' ticks':
      s.library_mismatch?'释放姿态库与当前工作流不匹配':'请先采集有效的释放后姿态，才能在总览或演示页取机';
    el('ReleasePose').textContent=overview('ReleasePose').textContent=pose;
    el('CaptureReleasePose').disabled=!idle||!s.ready||!s.teaching||s.library_mismatch;
    launchState=s;
    refreshDelay();
    overview('Cancel').disabled=!s.teaching;
    overview('Cancel').textContent=idle?'退出控制':'停止下发';
    overview('LaunchPhase').textContent=other?'机械臂占用':s.running&&idle===false&&s.phase==='idle'?'轨迹执行中':labels[s.phase]||'待机';
    overview('LaunchStatus').textContent=other?'请先停止跟踪或退出示教':
      !slot.value?'请在子机释放页保存取机轨迹':
      !s.overview&&s.phase!=='idle'?'请在子机释放页继续当前流程':
      !s.release_pose_ready?'等待示教释放后姿态':
      s.phase==='waiting'?'取机轨迹已下发，保持夹紧。请目视确认夹持和就位后再释放。':
      s.phase==='returning'?'已开爪，正在收回':
      s.phase==='idle'&&s.message==='待机'?'已选择 '+slot.value+'，点击取机将立即执行轨迹。':s.message;
  }
  if(launch){
    const editor=document.getElementById('launchEditor');
    const source=document.getElementById('recovery');
    for(let n=source.querySelector('#rcTeach').parentElement.nextElementSibling;n;n=n.nextElementSibling){
      if(n.id==='jawLimits')continue;
      if(n.tagName==='P'&&n.textContent.includes('半自动'))continue;
      const copy=n.cloneNode(true);
      for(const item of [copy,...copy.querySelectorAll('[id]')])if(item.id)item.id=item.id.replace(/^rc/,'lf');
      if(copy.tagName==='STYLE')copy.textContent=copy.textContent.replaceAll('#rc','#lf').replaceAll('#recovery','#launchEditor');
      editor.append(copy);
    }
    const tools=source.querySelector('#rcTeach').parentElement.cloneNode(true);
    tools.firstElementChild.remove();
    for(const b of tools.querySelectorAll('[id]'))b.id=b.id.replace(/^rc/,'lf');
    editor.prepend(tools);
  }
  const el = key => document.getElementById(prefix+key);
  const point = () => el('Point').value, path = () => el('Path').value;
  let activePath='',db, rows=[], busy=false, serial=0, mismatch=false, workspace=null;
  const note = msg => el('Note').textContent=msg;
  const eventName={wait:'等待',release:'释放夹爪',clamp:'夹紧夹爪'};
  const motionDefaults = r => r.event ? {speed:2400,acceleration:254} : {speed:300,acceleration:10};
  const motionText = r => r.event==='wait'||(r.speed===undefined&&r.acceleration===undefined)?'':
    ' · '+(r.speed??motionDefaults(r).speed)+' ticks/s · 加速度 '+(r.acceleration??motionDefaults(r).acceleration);
  const fmt = row => (row.event?eventName[row.event]:row.point+' · '+(row.loaded?'带载':'空载')+(row.ticks?' · 自定义':''))+' · '+row.wait+' ms'+motionText(row);
  function preview() {
    el('Preview').textContent=(db?.paths[path()]||[]).map(fmt).join(' → ');
    const p=db?.points[point()];
    el('Selected').textContent=point()||'暂无姿态';
    const list=Object.values(db.points);
    el('Progress').textContent='已补偿 '+list.filter(v=>v.loaded).length+' / '+list.length;
    el('Pending').disabled=!list.some(v=>!v.loaded);
    el('Loaded').textContent=p?.loaded?'更新所选点补偿':'保存所选点补偿';
    el('Values').textContent=p ? ['空载　'+p.empty.join(' / '),...(p.loaded?
      ['补偿　'+p.loaded.join(' / '),'实测　'+p.measured.join(' / '),
       '增量　'+p.loaded.map((q,i)=>q-p.empty[i]).join(' / ')]:[])].join('\n'):'尚无姿态';
  }
  function options(id,obj) {
    const s=el(id), old=s.value;
    s.replaceChildren(...Object.keys(obj).map(k=>new Option(id==='Point'?k+(obj[k].loaded?' · 已补偿':' · 待补偿'):k,k)));
    if(Object.hasOwn(obj,old)) s.value=old;
  }
  function show(s) {

    const emergency=document.getElementById("armEmergency");
    if(!launch){
    emergency.disabled=s.teaching||s.launch_active;
    emergency.textContent=emergency.disabled?"示教中 · 请用停止下发":"急停 · 开爪并回原点";
    }
    limits=s.limits||[];
    mismatch=!!s.library_mismatch;
    workspace=s.workspace_key;
    el('Mismatch').hidden=!mismatch;
    el('NewLibrary').disabled=!mismatch||s.enabled||s.running||s.phase!=='idle';
    if(JSON.stringify(db)!==JSON.stringify(s.library)) {
      if(db?.key && db.key!==s.library.key){
        rows=[];history.length=0;dirty=false;el('Title').value='';
      }
      db=s.library;
      options('EditorPoint',db.points);options('Point',db.points);options('Path',db.paths);
      if(launch){
        options('Slot',db.paths);
        const selector=overview('Slot');
        selector.replaceChildren(...Object.keys(db.paths).map(name=>new Option(name,name)));options('Park',db.points);
        if(db.park)el('Park').value=db.park;
      }else{
      options('Auto',db.paths);
      el('Mode').value=db.mode;
      if(db.mode==='semi'&&s.semi_path)el('Auto').value=s.semi_path;
      else if(db.auto)el('Auto').value=db.auto;
      }
      preview();draft();
    }
    if(launch){
      cycle=s.cycle;
      const idle=s.phase==='idle', live=s.ready&&s.teaching;
      const labels={idle:'待机',connecting:'核对舵机',opening:'开爪后延时中',picking:'取机中',waiting:'等待目视确认',ready:'就位信号已发送',returning:'收回中'};
      if(s.slot)el('Slot').value=s.slot;
      showOverview(s,labels);
      el('Slot').disabled=!idle;
      el('Saved').textContent='当前收回点 · '+(db.park||'未设置');
      el('SetPark').disabled=!idle||!el('Park').value||s.running;
      el('State').textContent=(s.slot?s.slot+' ｜ ':'')+(live?labels[s.phase]:s.enabled?'等待控制权或串口校验':'未进入控制')+' ｜ '+s.message;
      el('Route').textContent=(db.paths[el('Slot').value]||[]).map(fmt).join(' → ');
      el('Pickup').disabled=!live||!idle||s.running||!db.park||!el('Slot').value;
      el('Positioned').disabled=s.overview||!live||s.phase!=='waiting';
      el('Fly').disabled=s.overview||!live||s.phase!=='ready';
      el('Cancel').disabled=el('Stop').disabled=!s.teaching;
      document.getElementById('launchEditor').inert=!idle||s.running;
    }else{
    const homeButton=el('Recover'),info=el('RecoverInfo');
    activePath=s.semi_path||'';
    homeButton.hidden=info.hidden=db.mode!=='semi';
    homeButton.style.display=homeButton.hidden?'none':'';
    homeButton.disabled=!s.can_recover;
    const power=el('ChildPowerOff');
    power.hidden=homeButton.hidden;
    power.style.display=homeButton.style.display;
    gripCycle=s.grip?.cycle||'';
    power.disabled=!s.can_power_off||!gripCycle||s.child_power_off;
    power.textContent=s.child_power_off?'已允许子机断电':'已夹稳，断电';
    const detail=!s.semi_path?'请在抓取后行为中选择轨迹并保存模式':
      s.teaching?'示教中':!s.enabled?'等待开始跟踪':!s.ready?'等待抓取及停留结束':
      s.running?'回收中 · '+s.message:s.message;
    info.textContent='半自动回收 · '+(s.semi_path||'未选择轨迹')+' ｜ '+detail+(gripCycle?' ｜ '+s.grip.message:'');
    homeButton.textContent=s.running&&!s.teaching?'回收中…':'回收';
    el('State').textContent=({home:'默认',manual:'手动',semi:'半自动',auto:'全自动 · '+db.auto})[db.mode]+
      (s.teaching?' · 示教':s.enabled?' · 已启动':' · 未启动')+' ｜ '+s.message;
    }
    for(let i=0;i<5;i++) {
      const q=s.actual?.[i];
      el('Q'+i).textContent='J'+(i+1)+'　实测 '+(q==null?'—':q+' ('+(q*360/4096).toFixed(2)+'°)')+'　目标 '+(s.goal?.[i]??'—');
    }
    el('Feedback').textContent=Array.from({length:5},(_,i)=>{
      const q=s.actual?.[i], axis=s.limits?.[i], range=axis&&[axis.min_ticks,axis.max_ticks];
      const warn=q!=null&&range&&(q<range[0]||q>range[1])?' 超硬限位 '+range.join('～'):'';
      return 'J'+(i+1)+' '+(q??'—')+' '+({1:'已上力',0:'已卸力'}[s.torque?.[i]]||'扭矩待读取')+warn;
    }).join(' ｜ ');
    if(!launch)el('Stop').textContent=s.teaching?'停止示教':'停止跟踪';
    const teach=s.ready&&s.teaching&&!s.running;
    for(const b of document.querySelectorAll('#rcAxes button,#rcRelax,#rcLock,#rcRecenter,#rcRead,#rcEmpty,#rcLoaded,#rcLocate'.replaceAll('#rc','#'+prefix))) b.disabled=!teach;
    if(!launch)el('Cancel').disabled=!s.enabled;
    if(!point()||mismatch) el('Loaded').disabled=el('Locate').disabled=true;
    el('Empty').disabled=!teach||mismatch;
    el('Delete').disabled=mismatch||!point();
    el('Drop').disabled=el('Edit').disabled=mismatch||!path();
    el('SaveBottom').disabled=el('Save').disabled=mismatch||!rows.length;
    if(launch&&mismatch) el('SetPark').disabled=el('Pickup').disabled=overview('Pickup').disabled=true;
    const relaxed=s.torque?.some(t=>t!==1);
    if(relaxed){
      for(const b of document.querySelectorAll('#rcAxes button,#rcLoaded,#rcLocate,#rcRecenter'.replaceAll('#rc','#'+prefix))) b.disabled=true;
    }
    const playable=!mismatch&&(teach||s.ready&&!s.running&&db.mode==='semi');
    el('Go').disabled=!!relaxed||!playable||!point();
    el('Run').disabled=!playable||!path()||!!relaxed&&db.paths[path()]?.some(r=>!r.event);
    el('Teach').disabled=s.enabled;
    if(!launch)el('SaveMode').disabled=s.enabled&&!teach;
    if(!launch) jawLimits.update(s);
    const jawReady=!s.running&&(!s.enabled||s.teaching&&s.ready);
    el('Close').disabled=el('Open').disabled=el('JawRead').disabled=!jawReady;
    el('JawState').textContent=!jawReady&&!s.jaw?(s.teaching?'等待串口就绪':'跟踪中，请先停止跟踪'):
      s.jaw?'上次实测 '+s.jaw.actual+' ｜ 目标 '+s.jaw.goal+' ｜ '+(s.jaw.torque===1?'已上力':'已卸力'):'待读取';
    if(!launch)el('Stop').disabled=!s.enabled;
  }
  async function send(op,body={},warning='') {
    if(busy&&!['cancel','stop'].includes(op)||warning&&!confirm(warning)) return;
    const ticket=++serial;
    busy=op!=='status';
    try {
      const r=await fetch('/api/arm/'+(op==='stop'?'stop':'recovery'),{
        method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({op,launch,...body})});
      const s=await r.json();
      if(ticket!==serial) return;
      if(!r.ok||s.error) throw Error(s.error||'操作失败');
      if(launch&&(op!=='status'||overview('LaunchError').dataset.network==='true')){
        overview('LaunchError').textContent='';
        overview('LaunchError').dataset.network='false';
      }
      if(launch&&(op==='saveReleaseDelay'||op==='releaseHome'))delayEdited=false;
      if(op!=='stop') show(s);
      if(op!=='status') note(op==='stop'?'已停止发送':s.message);
      if(op==='stop'){
        note('已停止控制，扭矩状态未改变');
        el('State').textContent='已停止';
        busy=false;
        return send('status');
      }
      if(op==='empty'){el('Point').value=el('EditorPoint').value=body.name;el('Name').value='';preview();note('空载点已保存 · '+body.name);}
      if(op==='path'){el('Path').value=body.name;preview();}
      return s;
    } catch(e){
      if(ticket===serial){
        note(e.message);
        if(launch){
          disableOverview();
          overview('LaunchError').textContent=e.message;
          overview('LaunchError').dataset.network=String(op==='status');
          if(op==='status')overview('LaunchPhase').textContent='状态不可用';
          el('Pickup').disabled=el('Positioned').disabled=el('Fly').disabled=true;}else if(op==='recover'||op==='childPowerOff'||op==='status'){
          el('ChildPowerOff').disabled=true;
          el('Recover').disabled=true;
          el('RecoverInfo').textContent=e.message;
        }
      }
    }
    finally {if(ticket===serial)busy=false;}
  }
  function button(parent,label,fn) {
    const b=document.createElement('button');b.textContent=label;b.onclick=fn;parent.append(b);
  }
  for(let i=0;i<5;i++) {
    const line=document.createElement('div');line.className='arm-import';
    const q=document.createElement('span');q.id=prefix+'Q'+i;q.style.flex='1';line.append(q);
    for(const sign of [-1,1]) button(line,sign<0?'−':'+',()=>send('jog',{axis:i+1,delta:sign*Number(el('Step').value)}));
    el('Axes').append(line);
  }
  const copy=value=>JSON.parse(JSON.stringify(value));
  const history=[];
  let dirty=false,limits=[];
  function snapshot(){
    history.push({rows:copy(rows),name:el('Title').value});
    if(history.length>40)history.shift();
    dirty=true;
  }
  function summary(){
    const wait=rows.reduce((sum,r)=>sum+(Number(r.wait)||0),0);
    el('Summary').textContent=(dirty?'未保存 · ':'')+rows.length+' 步 · 等待合计 '+wait+' ms'+(rows.length?'':' · 选择已有轨迹编辑，或插入新步骤');
    el('Footer').hidden=!rows.length;
    el('BottomStatus').textContent=el('Summary').textContent;
    el('UndoBottom').disabled=el('Undo').disabled=!history.length;
    el('SaveBottom').disabled=el('Save').disabled=mismatch||!rows.length;
    const pos=el('Insert').value;
    el('Insert').replaceChildren(new Option('末尾','end'),...rows.map((r,i)=>new Option('第 '+(i+1)+' 步前 · '+fmt(r),String(i))));
    if(pos&&Number(pos)<rows.length)el('Insert').value=pos;
  }
  function node(tag,parent,label='',cls=''){
    const x=document.createElement(tag);x.className=cls;x.textContent=label;parent.append(x);return x;
  }
  function action(parent,label,fn,cls=''){
    const b=node('button',parent,label,'secondary '+cls);
    b.type='button';b.onclick=fn;return b;
  }
  function choose(parent,title,items,value,change){
    const sel=node('select',node('label',parent,title));
    sel.replaceChildren(...items.map(([key,text])=>new Option(text,key)));sel.value=value;
    sel.onchange=()=>{snapshot();change(sel.value);draft();};
  }
  function numeric(parent,title,value,min,max,change){
    const field=node('input',node('label',parent,title));
    Object.assign(field,{type:'number',min,max,step:1,required:true,value});
    let started=false;
    field.oninput=()=>{
      if(!started){snapshot();started=true;}
      change(field.value===''?null:Number(field.value));summary();
    };
    field.onblur=()=>{started=false;};
    return field;
  }
  function draft(){
    summary();el('Rows').replaceChildren();
    rows.forEach((r,i)=>{
      const li=node('li',el('Rows'),'',r.event||'pose');
      const top=node('div',li,'','step-line');
      node('strong',top,String(i+1).padStart(2,'0')+'　'+(r.event?eventName[r.event]:'关节姿态'));
      const modify=fn=>()=>{snapshot();fn();draft();};
      for(const d of [-1,1])action(top,d<0?'上移':'下移',modify(()=>{
        [rows[i],rows[i+d]]=[rows[i+d],rows[i]];
      })).disabled=!rows[i+d];
      action(top,'复制',modify(()=>rows.splice(i+1,0,copy(r)))).disabled=rows.length>=100;
      action(top,'移除',modify(()=>rows.splice(i,1)),'remove');
      const fields=node('div',li,'','arm-import');
      if(!r.event){
        choose(fields,'姿态',Object.keys(db.points).map(k=>[k,k]),r.point,k=>{
          r.point=k;r.loaded=!!(r.loaded&&db.points[k].loaded);delete r.ticks;
        });
        const versions=[['empty','空载']];
        if(db.points[r.point]?.loaded)versions.push(['loaded','带载补偿']);
        choose(fields,'版本',versions,r.loaded?'loaded':'empty',v=>{r.loaded=v==='loaded';delete r.ticks;});
      }else if(r.event!=='wait'){
        choose(fields,'夹爪动作',[['release','释放'],['clamp','夹紧']],r.event,v=>r.event=v);
      }
      const pause=r.event==='wait';
      const field=numeric(fields,pause?'等待时间 / ms':'下发后停留 / ms',r.wait,pause?1:0,60000,v=>r.wait=v);
      if(pause){
        for(const ms of [200,500,1000])action(fields,ms+' ms',modify(()=>r.wait=ms));
      }else{
        action(fields,'拆出等待',()=>{
          if(!field.reportValidity()||!r.wait)return note('请先填写大于 0 的停留时间');
          if(rows.length>=100)return note('轨迹最多 100 步');
          snapshot();rows.splice(i+1,0,{event:'wait',wait:r.wait});r.wait=0;draft();
        });
      }
      if(!pause){
        const defaults=motionDefaults(r);
        const motion=node('div',li,'','arm-import step-motion');
        node('strong',motion,'本步速度');
        for(const [key,title,min,max] of [['speed','最大速度 / ticks/s',100,2400],['acceleration','加速度',1,254]]){
          const input=numeric(motion,title,r[key]===undefined?defaults[key]:r[key],min,max,v=>r[key]=v);
          input.dataset.motion=key;
          input.title=title+'（'+min+'–'+max+'）';
        }
        action(motion,'恢复默认',modify(()=>{delete r.speed;delete r.acceleration;}));
        action(fields,'＋ 等待',modify(()=>{
          const ms=Number(el('Delay').value);
          rows.splice(i+1,0,{event:'wait',wait:Number.isInteger(ms)&&ms>0&&ms<=60000?ms:500});
        })).disabled=rows.length>=100;
      }
      if(!r.event){
        const base=db.points[r.point]?.[r.loaded?'loaded':'empty'];
        if(!base){node('div',li,'姿态已失效，请重新选择');return;}
        const details=node('details',li), heading=node('summary',details);
        const caption=()=>heading.textContent=(r.ticks?'本步自定义':'调整本步 ticks')+'　'+(r.ticks||base).join(' / ');
        caption();
        const grid=node('div',details,'','arm-import ticks');
        (r.ticks||base).forEach((q,j)=>{
          const axis=limits[j];
          numeric(grid,'J'+(j+1),q,axis?.min_ticks??0,axis?.max_ticks??4095,v=>{
            if(!r.ticks)r.ticks=base.slice();
            r.ticks[j]=v;caption();
          });
        });
        action(details,'恢复姿态库原值',modify(()=>delete r.ticks));
      }
    });
  }
  function insert(step){
    const pos=el('Insert').value;
    if(rows.length>=100)return note('轨迹最多 100 步');
    if(!Number.isInteger(step.wait)||step.wait<(step.event==='wait'?1:0)||step.wait>60000)return note('请填写 1～60000 毫秒的整数');
    const i=pos==='end'||!pos?rows.length:Number(pos);
    snapshot();rows.splice(i,0,step);draft();
    el('Insert').value=i+1<rows.length?String(i+1):'end';
    note('已插入草稿第 '+(i+1)+' 步 · '+fmt(step));
  }
  async function saveDraft(){
    const name=el('Title').value.trim();
    const fail=msg=>el('BottomStatus').textContent=el('Summary').textContent=msg;
    if(!name)return fail('请输入轨迹名称');
    if(!rows.length)return fail('请先插入步骤');
    for(const [i,r] of rows.entries()){
      if(!Number.isInteger(r.wait)||r.wait<(r.event==='wait'?1:0)||r.wait>60000)return fail('第 '+(i+1)+' 步等待时间无效');
      if(r.speed!==undefined&&(!Number.isInteger(r.speed)||r.speed<100||r.speed>2400))return fail('第 '+(i+1)+' 步最大速度须为 100–2400 的整数');
      if(r.acceleration!==undefined&&(!Number.isInteger(r.acceleration)||r.acceleration<1||r.acceleration>254))return fail('第 '+(i+1)+' 步加速度须为 1–254 的整数');
      if(!r.event&&!db.points[r.point]?.[r.loaded?'loaded':'empty'])return fail('第 '+(i+1)+' 步需要重新选择姿态');
      if(r.ticks?.some((v,j)=>!Number.isInteger(v)||v<(limits[j]?.min_ticks??0)||v>(limits[j]?.max_ticks??4095)))return fail('第 '+(i+1)+' 步 ticks 超出舵机范围');
    }
    const saved=JSON.stringify(rows);
    const s=await send('path',{name,rows},Object.hasOwn(db.paths,name)?'覆盖「'+name+'」？':'');
    if(s&&JSON.stringify(rows)===saved){
      dirty=false;summary();fail('已保存「'+name+'」 · '+el('Summary').textContent);
    }
  }
  const row=()=>({point:point(),loaded:el('SingleVersion').value==='loaded',wait:Number(el('Wait').value)});
  let jawQueue=Promise.resolve(),jawEpoch=0;
  function jaw(close){
    const epoch=jawEpoch;
    const action=close===undefined?'读取':close?'夹紧':'张开';
    const run=async()=>{
      try{
        el('JawState').textContent=action+'中…';
        const resp=await fetch('/api/arm/recovery',{method:'POST',headers:{'Content-Type':'application/json'},
          body:JSON.stringify(close===undefined?{op:'jawRead',launch}:{op:'jaw',close,launch})});
        const s=await resp.json();
        if(!resp.ok||s.error)throw Error(s.error||'夹爪指令失败');
        if(epoch!==jawEpoch)return;
        const j=s.jaw;
        el('JawState').textContent='上次实测 '+j.actual+' ｜ 目标 '+j.goal+' ｜ '+(j.torque===1?'已上力':'已卸力');
        note(close===undefined?'已读取夹爪':'已发送'+action+'指令，目标 '+j.goal+' ticks');
      }catch(e){if(epoch===jawEpoch){el('JawState').textContent=e.message;note('J6 '+action+' · '+e.message);}}
    };
    jawQueue=jawQueue.then(()=>epoch===jawEpoch?run():undefined);
    return jawQueue;
  }
  function selectPoint(step,pending=false){
    const s=el('Point'),n=s.options.length;
    for(let i=1;i<=n;i++){
      const j=(s.selectedIndex+i*step+n)%n;
      if(!pending||!db.points[s.options[j].value].loaded){s.selectedIndex=j;preview();return;}
    }
  }
  const actions={
    Prev:()=>selectPoint(-1),Next:()=>selectPoint(1),Pending:()=>selectPoint(1,true),
    Locate:()=>send('goto',{row:{point:point(),loaded:false,wait:0}}),
    ChildPowerOff:()=>{
      if(busy||el('ChildPowerOff').disabled)return;
      el('ChildPowerOff').disabled=true;
      return send('childPowerOff',{grip_cycle:gripCycle,visual_confirmed:true});
    },
    Recover:()=>{
      if(busy||el('Recover').disabled)return;
      el('Recover').disabled=true;
      el('RecoverInfo').textContent='正在启动回收…';
      return send('recover',{name:activePath});
    },
    SaveMode:()=>send('mode',{mode:el('Mode').value,name:el('Auto').value},el('Mode').value==='auto'?'确认已试跑该轨迹，下一次抓取后将自动执行？':''),
    Cancel:()=>{++jawEpoch;return send('cancel')},Stop:()=>{++jawEpoch;return send('stop')},Teach:()=>send('teach'),
    Relax:()=>send('relax',{unloaded:true},'确认已空载并托稳机械臂？五轴将失去支撑力。'),
    Recenter:()=>send('recenter'),
    Lock:()=>send('lock'), Read:()=>send('read'),
    NewLibrary:()=>send('newLibrary',{previous:db.key,workspace},
      '备份旧姿态库并为当前工作流新建空库？未保存的草稿将清空，回程模式恢复默认。'),
    Empty:()=>send('empty',{name:el('Name').value.trim()}),
    Loaded:async()=>{
      const name=point(),p=db.points[name];
      if(!p||busy)return;
      return send('loaded',{name},p.loaded?'覆盖「'+name+'」的原补偿？':'');
    },
    Close:()=>jaw(true), Open:()=>jaw(false), JawRead:()=>jaw(),
    Delete:()=>send('deletePoint',{name:point()},'删除所选姿态？'),
    Go:()=>send('goto',{row:row()}),Run:()=>send('run',{name:path()}),
    Add:()=>{
      const name=el('EditorPoint').value,loaded=el('Version').value==='loaded';
      if(!db.points[name]?.[loaded?'loaded':'empty'])return note('请先采集对应姿态');
      insert({point:name,loaded,wait:0});
    },
    AddWait:()=>insert({event:'wait',wait:Number(el('Delay').value)}),
    AddRelease:()=>insert({event:'release',wait:0}),
    AddClamp:()=>insert({event:'clamp',wait:0}),
    Edit:()=>{
      if(!path())return note('请先选择已保存轨迹');
      snapshot();rows=copy(db.paths[path()]);el('Title').value=path();dirty=false;draft();
    },
    Undo:()=>{const prior=history.pop();if(!prior)return;rows=prior.rows;el('Title').value=prior.name;dirty=true;draft();},
    Drop:()=>send('deletePath',{name:path()},'删除所选轨迹？'),
    Clear:()=>{snapshot();rows=[];el('Title').value='';dirty=false;draft();},
    Save:saveDraft,SaveBottom:saveDraft,UndoBottom:()=>actions.Undo()
  };
  if(launch){
    delete actions.ChildPowerOff;delete actions.Recover;delete actions.SaveMode;
    actions.CaptureReleasePose=()=>send('captureReleasePose',{},db.release_pose?
      '用当前五轴实测位置覆盖所有槽位共用的释放后姿态？请确认机械臂已空载并停稳。':
      '确认机械臂已空载并停稳，采集当前五轴实测位置作为释放后姿态？');
    actions.SetPark=()=>send('park',{name:el('Park').value});
    actions.Pickup=()=>send('pickup',{name:el('Slot').value});
    actions.Positioned=()=>send('positioned',{cycle});
    actions.Fly=()=>send('fly',{cycle});
    overview('Slot').onchange=()=>{
      el('Slot').value=overview('Slot').value;
      el('Slot').onchange();
    };
    overview('Delay').oninput=()=>{
      delayEdited=true;
      refreshDelay();
    };
    overview('SaveDelay').onclick=()=>{
      if(busy||overview('SaveDelay').disabled)return;
      const delay_ms=overview('Delay').valueAsNumber;
      disableOverview();
      return send('saveReleaseDelay',{delay_ms});
    };
    overview('Pickup').onclick=()=>{
      if(busy||overview('Pickup').disabled)return;
      disableOverview();
      overview('LaunchStatus').textContent='正在请求取机…';
      return send('overviewPickup',{name:overview('Slot').value});
    };
    overview('Release').onclick=()=>{
      if(busy||overview('Release').disabled||!cycle)return;
      disableOverview();
      overview('LaunchStatus').textContent='正在请求开爪…';
      return send('releaseHome',{cycle,delay_ms:overview('Delay').valueAsNumber});
    };
    overview('Cancel').onclick=()=>{
      disableOverview();
      return overview('Cancel').textContent==='退出控制'?actions.Stop():actions.Cancel();
    };
    el('Slot').onchange=()=>{
      overview('Slot').value=el('Slot').value;
      el('Route').textContent=(db.paths[el('Slot').value]||[]).map(fmt).join(' → ');};
  }
  for(const [id,fn] of Object.entries(actions)) el(id).onclick=fn;
  el('Title').oninput=()=>{dirty=true;summary();};
  el('Point').onchange=()=>{el('EditorPoint').value=point();preview();};
  el('Path').onchange=preview;
  setInterval(()=>{if(!document.hidden&&(launch?(!document.getElementById('panel-launch').hidden||!document.getElementById('panel-overview').hidden):!document.getElementById('panel-overview').hidden||!document.getElementById('panel-post-grasp').hidden||document.getElementById('armEmergency').disabled))send('status');},600);
  send('status');
}
const jawLimits = (() => {
  const by = id => document.getElementById('jaw'+id);
  const inputs = {};
  let saved=null, active=true, pending=false, dirty=false;
  const names={close:'夹紧',open:'松开'};
  function feedback(text,error=false) {
    by('Feedback').textContent=text;
    by('Feedback').dataset.error=String(error);
  }
  function draft() {
    return {close_ticks:inputs.close.valueAsNumber,open_ticks:inputs.open.valueAsNumber};
  }
  function validate() {
    if(!saved) return '请先导入含 J6 端点的工作流';
    const {close_ticks:c,open_ticks:o}=draft();
    if(![c,o].every(n=>Number.isInteger(n)&&n>=saved.min&&n<=saved.max))return '请输入硬限位范围内的整数';
    if(c===o||(c<o)!==(saved.default_close<saved.default_open))
      return saved.default_close<saved.default_open?'夹紧值必须小于松开值':'夹紧值必须大于松开值';
    return '';
  }
  function refresh() {
    const invalid=validate();
    by('Fields').disabled=active||pending||!saved;
    by('Save').disabled=!!invalid||(!dirty&&!saved?.error);
    by('Reset').disabled=!saved?.custom&&!saved?.error;
    by('Undo').disabled=!dirty;
    for(const b of by('Rows').querySelectorAll('.jawTest')) b.disabled=!!invalid;
    by('Hint').textContent=saved?.error||(active?'控制中，请先停止跟踪、示教或放飞':invalid||(dirty?'尚未保存。测试使用输入值，运行仍使用已保存值。':''));
  }
  function fill() {
    for(const side in inputs) {
      const input=inputs[side];
      input.value=saved?.[side+'_ticks']??'';
      input.min=saved?.min??0;
      input.max=saved?.max??4095;
    }
    dirty=false;
  }
  function update(s) {
    if(pending)return;
    active=!!(s.enabled||s.running||s.launch_active||s.teaching);
    const next=s.jaw_settings||null;
    if(JSON.stringify(saved)!==JSON.stringify(next)) {
      if(dirty)feedback('工作流或夹爪设置已变化，已重新读取，请核对。',true);
      saved=next;
      fill();
    }
    by('Saved').textContent=!saved?'暂无端点':saved.error?'设置无效':(saved.custom?'独立设置':'标定默认')+' · 夹紧 '+saved.close_ticks+' / 松开 '+saved.open_ticks+' ticks';
    by('Range').textContent=saved?'硬限位 '+saved.min+' – '+saved.max+' ticks　·　标定默认 '+saved.default_close+' / '+saved.default_open:'';
    refresh();
  }
  function edit() {
    dirty=true;
    feedback('');
    refresh();
  }
  async function command(op,side) {
    if(pending||active||!saved)return;
    const body={op};
    if(op!=='jawRead')body.expected=saved;
    if(op==='jawSave'||op==='jawTest') {
      if(validate())return;
      Object.assign(body,draft());
    }
    if(op==='jawTest'){
      body.close=side==='close';
      if(!confirm('将立即驱动 J6 测试'+names[side]+'至 '+body[side+'_ticks']+' ticks。请先卸下负载，确认夹爪周围无人和障碍物。继续？'))return;
    }
    if(op==='jawReset'&&!confirm('恢复夹紧 '+saved.default_close+'、松开 '+saved.default_open+' ticks？立即生效，不移动夹爪。'))return;
    pending=true;
    feedback('处理中…');
    refresh();
    try{
      const r=await fetch('/api/arm/recovery',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(body)});
      const result=await r.json();
      if(!r.ok||result.error)throw Error(result.error||'操作失败');
      if(op==='jawRead'){
        inputs[side].value=result.jaw.actual;
        edit();
        feedback('已将实测位置 '+result.jaw.actual+' ticks 填入'+names[side]+'。');
      }else if(op==='jawTest'){
        feedback('舵机已确认目标 '+result.jaw.goal+' ticks。请观察实际到位情况。');
      }else{
        saved=result.jaw_settings;
        fill();
        feedback((op==='jawReset'?'已恢复默认值':'已保存')+'，下次夹爪动作生效。');
      }
    }catch(e){feedback(e.message,true);}
    finally{pending=false;update({jaw_settings:saved,enabled:active});}
  }
  for(const [side,label] of Object.entries(names)){
    const row=document.createElement('div');
    row.className='jawRow';
    const title=document.createElement('strong');
    title.textContent=label;
    const steps=document.createElement('div');
    steps.className='jawSteps';
    row.append(title,steps);
    function button(parent,text,fn,cls='') {
      const b=document.createElement('button');
      b.type='button';b.textContent=text;b.className='secondary '+cls;b.onclick=fn;
      b.setAttribute('aria-label',label+' '+text);
      parent.append(b);
    }
    const input=inputs[side]=document.createElement('input');
    input.type='number';input.step='1';input.required=true;
    input.setAttribute('aria-label',label+'位置 ticks');
    input.oninput=edit;
    for(const n of [-10,-1,0,1,10]){
      if(!n){steps.append(input);continue;}
      button(steps,(n>0?'+':'')+n,()=>{
        if(!Number.isInteger(input.valueAsNumber))return;
        input.value=Math.min(saved.max,Math.max(saved.min,input.valueAsNumber+n));
        edit();
      });
    }
    button(row,'使用当前位置',()=>command('jawRead',side));
    button(row,'测试'+label,()=>command('jawTest',side),'jawTest');
    by('Rows').append(row);
  }
  by('Save').onclick=()=>command('jawSave');
  by('Reset').onclick=()=>command('jawReset');
  by('Undo').onclick=()=>{fill();feedback('');refresh();};
  return {update};
})();

setupTrajectoryEditor(true);
setupTrajectoryEditor(false);
