(() => {
  const el = n => document.getElementById('sh'+n), form=el('Form');
  const key='aptag.health.v1', saved=el('Saved'), note=el('Note'), exp=el('Export');
  let sample, prefs={};
  try {
    prefs=JSON.parse(localStorage.getItem(key)||'{}')||{};
    for(const input of form.querySelectorAll('input')) input.value=prefs[input.name]??'';
  } catch { saved.textContent='无法加载本机预警值'; }
  const flags = n => [[1,'电压'],[2,'编码器'],[4,'过热'],[8,'过流'],[32,'过载']]
    .filter(([b])=>n&b).map(([,s])=>s).join('、') || (n?'其他':'无');
  const css=document.createElement('style');
  css.textContent='#servoHealth{margin:14px 0;padding:14px;border:1px solid #899ca966;border-radius:12px}#servoHealth summary{cursor:pointer}#servoHealth p{font-size:13px;line-height:1.6}#shTable{overflow:auto;margin:14px 0}#shTable table{width:100%;border-collapse:collapse;font-size:13px;font-variant-numeric:tabular-nums}#shTable td,#shTable th{padding:7px 10px;border-bottom:1px solid #899ca944;text-align:right;white-space:nowrap}#shTable th:first-child{text-align:left}#shTable .warn{background:#ffdfb3;color:#772d08;font-weight:bold}#shForm input{width:100px;display:block}#shForm{flex-wrap:wrap}';
  document.head.append(css);
  function render(){
    const box=el('Table'); box.replaceChildren();
    if(!sample)return;
    const table=document.createElement('table');box.append(table);
    const add=(title,fn,alert=()=>false)=>{
      const row=table.insertRow();const label=document.createElement('th');
      label.textContent=title;row.append(label);
      for(const a of sample.axes){
        const cell=row.insertCell();cell.textContent=fn(a)??'—';
        if(alert(a))cell.className='warn';
      }
    };
    add('采样结果',a=>'J'+a.axis);
    add('报警状态',a=>a.error?'读取异常':flags(a.live.status)+' ('+a.live.status+')',a=>a.error||a.live.status);
    add('扭矩',a=>['关闭','开启'][a.torque]??a.torque);
    for(const [k,title] of [['temp','温度 °C'],['voltage','电压 V'],['current','电流 mA'],['load','负载 %']]){
      add(title,a=>a.live?.[k],a=>{
        if(!a.live)return false;
        const lim=t=>prefs[t]??a.limits[t], v=a.live[k];
        return k==='voltage'?v<=lim('low')||v>=lim('high'):v>=lim(k);
      });
    }
    for(const [k,title] of Object.entries({temp:'温度上限 °C',low:'最低电压 V',high:'最高电压 V',current:'保护电流 mA',currentMs:'过流时间 ms',load:'过载扭矩 %',overloadMs:'过载时间 ms',hold:'保护后保持扭矩 %',unload:'卸载条件'}))
      add('固件 · '+title,a=>k==='unload'&&a.limits?flags(a.limits[k])+' ('+a.limits[k]+')':a.limits?.[k]);
    for(const a of sample.axes)if(a.error){
      const p=document.createElement('p');p.textContent='J'+a.axis+' · '+a.error;box.append(p);
    }
  }
  const save=data=>{
    try{localStorage.setItem(key,JSON.stringify(data));prefs=data;render();saved.textContent='已保存到本浏览器';}
    catch{saved.textContent='保存失败，请检查浏览器存储权限';}
  };
  form.onsubmit=e=>{
    e.preventDefault();
    const v={};for(const [k,n] of new FormData(form))if(n!=='')v[k]=Number(n);
    if(v.low>=v.high){saved.textContent='电压下限须小于上限';return;}
    save(v);
  };
  form.onreset=()=>save({});
  const fields={
    temp:['温度上限 °C',1,100,1],low:['最低电压 V',0.1,25.5,0.1],high:['最高电压 V',0.1,25.5,0.1],
    current:['保护电流 mA',6.5,6500,6.5],currentMs:['过流时间 ms',10,2550,10],
    load:['过载扭矩 %',1,100,1],overloadMs:['过载时间 ms',10,2550,10],hold:['保护后保持扭矩 %',0,100,1]
  };
  const editor=document.createElement('form');
  editor.hidden=true;
  editor.innerHTML=`<h3>写入舵机保护参数</h3>
    <p>先支撑机械臂并关闭目标轴扭矩。修改会断电保存，请按舵机额定值设置，避免频繁写入。切换轴会重置未写入的修改。</p>
    <label>目标轴 <select name="axis"></select></label>
    <div class="arm-import" style="flex-wrap:wrap;margin:12px 0">${Object.entries(fields).map(([k,[label,min,max,step]])=>
      `<label>${label}<input style="display:block;width:120px" required type="number" name="${k}" min="${min}" max="${max}" step="${step}"><small>${min}–${max} · 步长 ${step}</small></label>`).join('')}</div>
    <div>触发卸载的报警（至少选一项）</div>
    <div class="arm-import" style="flex-wrap:wrap;margin:10px 0">${[1,2,4,8,32].map(bit=>`<label><input type="checkbox" style="width:auto" value="${bit}"> ${flags(bit)}</label>`).join('')}</div>
    <button type="submit">确认并写入当前轴</button> <button type="button">恢复表中读数</button>
    <p role="status"></p>`;
  el('Table').after(editor);
  const axis=editor.elements.axis, checks=[...editor.querySelectorAll('[type=checkbox]')], message=editor.querySelector('[role=status]');
  const selected=()=>sample.axes.find(a=>a.axis===Number(axis.value));
  function fill(){
    const a=selected();
    for(const k in fields)editor.elements[k].value=a.limits[k];
    for(const c of checks)c.checked=!!(a.limits.unload&Number(c.value));
    message.textContent=a.torque||a.live.status?'扭矩已开启或存在报警，请处理后重新读取。':'';
    editor.querySelector('[type=submit]').disabled=!!(a.torque||a.live.status);
  }
  axis.onchange=editor.querySelector('[type=button]').onclick=fill;
  function refresh(){
    const previous=axis.value;
    axis.replaceChildren();
    for(const a of sample.axes)if(!a.error)axis.add(new Option('J'+a.axis,a.axis));
    editor.hidden=!axis.length;
    if(axis.length){
      if([...axis.options].some(o=>o.value===previous))axis.value=previous;
      fill();
    }
  }
  editor.onsubmit=async e=>{
    e.preventDefault();
    const a=selected(), changes={}, lines=[];
    const unload=checks.reduce((n,c)=>c.checked?n|Number(c.value):n,0);
    if(!unload){message.textContent='请至少选择一个卸载条件';return;}
    for(const k of [...Object.keys(fields),'unload']){
      const v=k==='unload'?unload:editor.elements[k].valueAsNumber, old=a.limits[k];
      if(v===old)continue;
      changes[k]=v;
      lines.push(k==='unload'?'卸载条件 '+flags(old)+' → '+flags(v):fields[k][0]+' '+old+' → '+v);
    }
    if(!lines.length){message.textContent='参数未改变';return;}
    if(!confirm('将写入 J'+a.axis+' 的非易失存储器，保护设置将立即生效。请核对额定值和卸载条件。\n\n'+lines.join('\n')))return;
    el('Read').disabled=exp.disabled=true;
    editor.hidden=true;
    note.textContent='正在写入并校验 J'+a.axis+'…';
    try{
      const r=await fetch('/api/arm/recovery',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({op:'writeProtection',axis:a.axis,expected:a.limits,changes})});
      const data=await r.json();
      if(!r.ok||!data.verified||data.axes?.[0]?.axis!==a.axis)throw Error(data.error||'未收到写入确认');
      await readAll('J'+a.axis+' 已写入并回读一致。');
    }catch(err){sample=null;render();note.textContent=err.message+'。请重新读取六轴，核对后再操作。';}
    finally{el('Read').disabled=false;}
  };

  el('Read').onclick=()=>readAll();
  async function readAll(prefix=''){
    editor.hidden=true;const b=el('Read');b.disabled=exp.disabled=true;sample=null;render();note.textContent='正在读取…';
    try{
      const r=await fetch('/api/arm/recovery',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({op:'protectionSnapshot'})});
      const data=await r.json();
      if(!r.ok||data.axes?.length!==6)throw Error(data.error||'读取失败，请检查服务版本');
      sample={time:new Date().toISOString(),axes:data.axes};
      render();refresh();exp.disabled=false;
      note.textContent=prefix+new Date().toLocaleTimeString()+' · 完整读取 '+data.axes.filter(a=>!a.error).length+'/6 · 橙色为报警或达到预警值';
    }catch(err){note.textContent=prefix+err.message;}finally{b.disabled=false;}
  };
  exp.onclick=()=>{
    if(!sample)return;
    const a=document.createElement('a');
    a.href=URL.createObjectURL(new Blob([JSON.stringify({...sample,warnings:prefs},null,2)],{type:'application/json'}));
    a.download='servo-'+sample.time.replace(/:/g,'-')+'.json';a.click();setTimeout(()=>URL.revokeObjectURL(a.href),3000);
  };
})();
