const $ = id => document.getElementById(id);
const data = JSON.parse($('architecture').textContent);
const {nodes, views, stack, base, changes, pending, errors} = data;
// Link changed files to their readers, without inferring a new algorithm from a diff.
const affected = new Set();
for(const [id,n] of Object.entries(nodes)){
  const inputs=[...n.refs.map(r=>r[0]),...n.params.map(k=>data.params[k][2])];
  if(inputs.some(path=>pending.includes(path))) affected.add(id);
}
const extra = {stack:{title:'技术栈'}, history:{title:'版本记录'}};
const mobile = matchMedia('(max-width:920px)');
const esc = str => String(str).replaceAll('&','&amp;').replaceAll('<','&lt;').replaceAll('>','&gt;').replaceAll('"','&quot;');
const mapHTML = (items, fn) => items.map(fn).join('');
const entries = obj => Object.entries(obj);
const tile = n => `<span class="tile">${icon(n.icon,22)}</span>`;
const body = document.body;
const modal = $('modal');
let page, selected, view, tour = false;
let zoom=1, fit=1, panX=0, panY=0, graphW=1, graphH=1, positions={};

document.querySelectorAll('[data-icon]').forEach(el => el.innerHTML=icon(el.dataset.icon));
body.insertAdjacentHTML('afterbegin',materials());
$('chapters').innerHTML=mapHTML(entries(views),([key,entry])=>
   `<a href="#${key}" data-page="${key}">${entry.title}</a>`);
$('current').innerHTML=`<span>${esc(changes[0][0])}</span>${icon('down',15)}`;
if (pending.length || errors.length) {
  $('warning').hidden=false;
  $('warning').textContent=`工作区有 ${pending.length} 个相关文件已变化，解读待复核。查看变化`;
}

// Arrow paths are routed in the gaps between adjacent rows, or outside for feedback.
const colors={feedback:'#809999',branch:'#ce702c',highlight:'#008a74',normal:'#849696'};
function wire(link, width, height, gap, small) {
  const [from,to]=link.split(/[>~?]/), a=positions[from], b=positions[to];
  const feedback=link.includes('~'), conditional=link.includes('?');
  const active=from===selected || to===selected;
  const kind=feedback?'feedback':conditional?'branch':active?'highlight':'normal';
  const stroke=colors[kind], pen=active?2.3:1.55;
  let x=a.x, y=a.y, endX=b.x, endY=b.y, path;
  const dx=Math.sign(b.x-a.x), dy=Math.sign(b.y-a.y);
  if (feedback) {
    const turn=small?9:13, left=small?9:26;
    x-=width/2; endX-=width/2+3;
    path=`M${x} ${y} H${left+turn} Q${left} ${y} ${left} ${y-turn} V${endY+turn} Q${left} ${endY} ${left+turn} ${endY} H${endX}`;
  } else if (!dy) {
    x+=dx*width/2; endX-=dx*(width/2+3);
    path=`M${x} ${y} H${endX}`;
  } else {
    y+=dy*height/2; endY-=dy*(height/2+3);
    if (!dx) path=`M${x} ${y} V${endY}`;
    else {
      x+=dx*width*.28; endX-=dx*width*.28;
      const r=Math.min(gap*.18,14), center=(y+endY)/2;
      path=`M${x} ${y} V${center-r*dy} Q${x} ${center} ${x+r*dx} ${center} H${endX-r*dx} Q${endX} ${center} ${endX} ${center+r*dy} V${endY}`;
    }
  }
  const label = view.labels[link];
  let caption='';
  if (label && !small && Math.abs(y-endY)>46) {
    const w=label.length*13+18;
    caption=`<g transform="translate(${(x+endX)/2} ${(y+endY)/2})">
      <rect x="${-w/2}" y="-11" width="${w}" height="22" rx="5" fill="var(--paper)"/>
      <text text-anchor="middle" font-size="12.5" fill="${active?'#006d5d':'#566b6d'}" y="4.5">${label}</text></g>`;
  }
  return `<path class="${active?'active-wire':''}" d="${path}" fill="none" stroke="${stroke}" stroke-width="${pen}" ${feedback||conditional?'stroke-dasharray="6 5"':''} marker-end="url(#${kind})"/>
    <circle cx="${x}" cy="${y}" r="3" fill="white" stroke="${stroke}" stroke-width="1.7"/>${caption}`;
}
function place() {
  const area=$('viewport'), scale=fit*zoom;
  const maxX=Math.max(0,(graphW*scale-area.clientWidth)/2+50);
  const maxY=Math.max(0,(graphH*scale-area.clientHeight)/2+50);
  panX=Math.min(maxX,Math.max(-maxX,panX));
  panY=Math.min(maxY,Math.max(-maxY,panY));
  const startX=(area.clientWidth-graphW*scale)/2+panX;
  const startY=(area.clientHeight-graphH*scale)/2+panY;
  $('diagram').style.transform=`translate(${startX}px,${startY}px) scale(${scale})`;
  $('percent').textContent=Math.round(zoom*100)+'%';
  $('minus').disabled=zoom<=.6;
  $('plus').disabled=zoom>=2;
}
function resizeZoom(amount) {
  zoom=Math.max(.6,Math.min(2,Math.round((zoom+amount)*10)/10));
  place();
}
function resetZoom() { zoom=1; panX=panY=0; place(); }
function draw() {
  if(!view) return;
  const area=$('viewport'), W=area.clientWidth, H=area.clientHeight;
  if(!W || !H) return;
  const small=W<700;
  const width=small?111:190, height=small?112:158;
  const margin=small?29:72;
  const across=Math.max(small?28:86,Math.min(small?68:190,(W-3*width-2*margin)/2));
  const available=Math.min(1.2,W/(3*width+2*across+2*margin));
  const gap=Math.max(56,Math.min(small?116:136,(H/available-height*3-50)/2));
  graphW=3*width+2*across+2*margin;
  graphH=height*3+2*gap+36;
  fit=Math.min(available,H/graphH);
  const focused=document.activeElement?.dataset?.node;
  positions={};
  const cards=view.rows.map((row,r)=>mapHTML(row,(key,c)=>{
    const node=nodes[key], left=margin+c*(width+across), top=18+r*(height+gap);
    positions[key]={x:left+width/2,y:top+height/2};
    return `<button class="node ${key===selected?'chosen':''}" aria-pressed="${key===selected}" data-node="${key}" style="left:${left}px;top:${top}px;width:${width}px;height:${height}px;">
      ${model(node,key)}<span class="name"><b>${node.name}</b><small>${node.sub}</small></span>
      ${affected.has(key)?'<span class="pending" title="相关源码待复核" aria-label="相关源码待复核"></span>':''}
      ${tour?`<span class="number">${view.order.indexOf(key)+1}</span>`:''}</button>`;
  })).join('');
  $('cards').classList.toggle('small',small);
  $('cards').innerHTML=cards;
  if(focused) $('cards').querySelector(`[data-node="${focused}"]`)?.focus({preventScroll:true});
  $('wires').setAttribute('width',graphW);
  $('wires').setAttribute('height',graphH);
  $('wires').innerHTML=`<defs>${mapHTML(entries(colors),([key,color])=>
    `<marker id="${key}" viewBox="0 0 10 10" markerWidth="9" markerHeight="9" refX="9" refY="5" markerUnits="userSpaceOnUse" orient="auto"><path d="M0 0L10 5 0 10 2 5Z" fill="${color}"/></marker>`)}</defs>`+
    mapHTML(view.links,link=>wire(link,width,height,gap,small));
  place();
}
function showDetail() {
  const n=nodes[selected], index=view.order.indexOf(selected);
  $('count').innerHTML=`<b>${index+1}</b> / ${view.order.length}`;
  $('prev').disabled=index===0;
  $('next').disabled=index===view.order.length-1;
  $('tour').innerHTML=tour?icon('close',16)+'退出讲解':icon('play',16)+'逐步讲解';
  $('moduleTitle').textContent=n.name;
  const refs=mapHTML(n.refs,([file,anchor,line])=>
    `<li><b>${esc(file.split('/').at(-1))}</b> <em>${line?'L'+line:'待核对'}</em>
      <code>${esc(anchor)}</code><small>${esc(file)}</small></li>`);
  const more=n.more && n.more!==page ? `<button class="more" data-page="${n.more}">查看${views[n.more].title}${icon('right',16)}</button>`:'';
  const params=mapHTML(n.params,key=>{
    const [label,value,file]=data.params[key];
    return `<div><dt>${label}</dt><dd>${esc(value)}<small>${esc(file)}</small></dd></div>`;
  });
  const tabs=[['how','工作原理'],['io','输入输出'],['refs','源码位置']];
  const links=(incoming)=>mapHTML(view.links.flatMap(edge=>{
    const [from,to]=edge.split(/[>~?]/);
    return (incoming?to:from)===selected?[incoming?from:to]:[];
  }),key=>`<button data-node="${key}">${nodes[key].name}${icon('right',13)}</button>`);
  $('detail').innerHTML=`
    ${affected.has(selected)?'<p class="pending-note">相关文件有变化，以下解读待复核。</p>':''}
    ${fieldView(selected)}
    <p class="intro">${n.intro}</p>
    <div id="tabs" role="group" aria-label="解读内容">${mapHTML(tabs,([key,text])=>
       `<button data-tab="${key}" aria-controls="${key}" aria-pressed="${key==='how'}">${text}</button>`)}</div>
    <section id="how" class="section">
      <ol>${mapHTML(n.steps,t=>`<li>${t}</li>`)}</ol>
      <h3>核心技术</h3>
      <div class="badges">${mapHTML(n.methods,t=>
       `<button data-term="${esc(t)}" aria-expanded="false" aria-controls="explain">${esc(t)}${icon('down',14)}</button>`)}</div>
      <p id="explain" hidden></p>
    </section>
    <section id="io" class="section" hidden><dl><div><dt>输入</dt><dd>${n.inputs}<div class="neighbors">${links(true)}</div></dd></div>
      <div><dt>输出</dt><dd>${n.outputs}<div class="neighbors">${links(false)}</div></dd></div>${params}</dl></section>
    <section id="refs" class="section" hidden><ul>${refs}</ul></section>
    ${more}`;
  drawField($('detail'),selected);
  $('detail').scrollTop=0;
  $('walk').innerHTML=tour?`<button data-step="-1" ${index===0?'disabled':''}>${icon('left',15)}上一步</button>
    <button class="primary" data-step="1">${index===view.order.length-1?'完成讲解':'下一步　'+nodes[view.order[index+1]].name}${icon('right',16)}</button>`:'';
}
$('detail').onclick=e=>{
  if(e.target.closest('[data-enlarge]')) {
    modal.className='map-view';
    modal.innerHTML=`<div class="row"><h2>${nodes[selected].name}</h2><button data-dismiss aria-label="关闭">${icon('close')}</button></div>
      ${fieldView(selected)}<p>地形来自 RMUC 2027 示例训练地图。路线与扫描仅供讲解，未接入车辆实测数据。</p>`;
    modal.showModal();
    drawField(modal,selected);
    return;
  }
  const tab=e.target.closest('[data-tab]');
  if(tab){
    for(const button of document.querySelectorAll('[data-tab]')){
      const active=button===tab;
      button.setAttribute('aria-pressed',String(active));
      $(button.dataset.tab).hidden=!active;
    }
    return;
  }
  const term=e.target.closest('[data-term]');
  if(!term) return;
  const opened=term.getAttribute('aria-expanded')==='true';
  for(const el of document.querySelectorAll('[data-term]')) el.setAttribute('aria-expanded','false');
  term.setAttribute('aria-expanded',String(!opened));
  $('explain').textContent=data.glossary[term.dataset.term];
  $('explain').hidden=opened;
  if(!opened) $('explain').scrollIntoView({block:'nearest'});
};
modal.addEventListener('close',()=>{
  if(!modal.open) {modal.className='';modal.replaceChildren();}
});
$('catalog').onclick=()=>{
  modal.innerHTML=`<div class="row"><h2>选择流程图</h2><button class="icon" data-dismiss aria-label="关闭">${icon('close')}</button></div>
    <div id="results">${mapHTML(entries(views),([key,v])=>
      `<button data-page="${key}">${tile(v)}<span>${v.title}<small>${v.description}</small></span>${icon(key===page?'check':'right',17)}</button>`)}</div>`;
  modal.showModal();
};
function legend() {
  const parts=[['数据流',colors.normal,''],['当前关联',colors.highlight,'']];
  if(view.links.some(l=>l.includes('~'))) parts.push(['反馈',colors.feedback,'5 3']);
  if(view.links.some(l=>l.includes('?'))) parts.push(['条件分支',colors.branch,'5 3']);
  $('legend').innerHTML=mapHTML(parts,([title,stroke,dash])=>
    `<span><svg width="27" height="12" viewBox="0 0 27 12" aria-hidden="true"><path d="M0 6h22" stroke="${stroke}" stroke-width="1.7" stroke-dasharray="${dash}"/><path d="m20 2 7 4-7 4z" fill="${stroke}"/></svg>${title}</span>`);
}
function select(key,reveal=true) {
  if (!view?.order.includes(key)) return;
  selected=key;
  if(reveal) body.classList.remove('focus');
  if(reveal && mobile.matches) body.classList.add('reading');
  history.replaceState(null,'',`#${page}/${selected}`);
  showDetail();
  draw();
  if(zoom>1 && reveal) {
    panX=(graphW/2-positions[key].x)*fit*zoom;
    panY=(graphH/2-positions[key].y)*fit*zoom;
    place();
  }
}
function step(by) {
  const target=view.order[view.order.indexOf(selected)+by];
  if(target) select(target);
  else if(by>0 && tour) toggleTour();
}
function toggleTour() {
  tour=!tour;
  if(tour) {
    body.classList.remove('focus');
    select(view.order[0]);
  } else {
    body.classList.remove('reading');
    select(selected,false);
  }
}
function targetPage(id) {
  return Object.keys(views).find(key=>views[key].order.includes(id));
}
function renderOther() {
  if(page==='stack') {
    $('other').innerHTML=`<h1>技术栈</h1><p>选择一项技术，查看它在流程中的作用。</p>`+
      mapHTML(entries(stack),([title,items])=>`<h2>${title}</h2><div class="grid">${mapHTML(items,([name,description,id])=>
        `<button data-jump="${id}" class="info"><strong>${tile(nodes[id])}${name}</strong><p>${description}</p><small>${views[targetPage(id)].title} · ${nodes[id].name}${icon('arrow',16)}</small></button>`)}</div>`);
  } else {
    $('other').innerHTML=`<h1>版本记录</h1><p>当前图谱解读到 ${esc(changes[0][0])}。版本记录只描述代码变化，独立评测另行验收。</p>
      ${pending.length || errors.length?`<h2>工作区待复核</h2><div class="revision"><p>配置值来自工作区，以下文件的变化尚未同步到离线图谱。</p>
      <div class="review-links">${mapHTML([...affected],id=>`<button data-jump="${id}">${nodes[id].name}${icon('arrow',14)}</button>`)}</div>${mapHTML([...pending,...errors],v=>`<code>${esc(v)}</code><br>`)}</div>`:''}
      <h2>冻结基线</h2><div class="revision"><strong>RMUC 2027　${esc(base.version)}</strong>
        <p>标签 <code>${base.tag}</code><br>快照 <code>${base.commit}</code><br>算法提交 <code>${base.algorithm}</code></p>
        <p>此快照保留在实验分支。当前交付采用 V313 的导航源码和单独的实车适配，未合入更新的实验策略。</p></div>
      <h2>迭代解读</h2><div class="history">${mapHTML(changes,([version,title,summary,id])=>
        `<div class="revision"><b>${esc(version)}</b><strong>${title}</strong><p>${summary}</p><button data-jump="${id}">查看${nodes[id].name}${icon('arrow',16)}</button></div>`)}</div>`;
  }
  $('other').scrollTop=0;
}
function navigate(key,id,record=true) {
  if(!Object.hasOwn(views,key) && !Object.hasOwn(extra,key)) key='overview';
  view=Object.hasOwn(views,key)?views[key]:null;
  if(!view?.order.includes(id)) id=null;
  if(record && location.hash!=='#'+key+(id?'/'+id:'')) history.pushState(null,'','#'+key+(id?'/'+id:''));
  page=key; tour=false;
  body.classList.remove('menu','reading','focus');
  $('toggle').setAttribute('aria-expanded','false');
  document.title=(view || extra[key]).title+' · RM27 导航算法图谱';
  document.querySelectorAll('nav a').forEach(a=>{
    const match=a.closest('#nav') && view ? a.dataset.page==='overview' : a.dataset.page===key;
    a.classList.toggle('active',match);
    if(match) a.setAttribute('aria-current','page'); else a.removeAttribute('aria-current');
  });
  $('workspace').hidden=!view;
  $('other').hidden=!!view;
  if (!view) { renderOther(); return; }
  const currentTab=$('chapters').querySelector('.active');
  $('chapters').scrollLeft=currentTab.offsetLeft-$('chapters').offsetLeft-6;
  $('summary').textContent=view.description;
  $('catalog').innerHTML=`${view.title}${icon('down',16)}`;
  legend();
  resetZoom();
  selected=id||view.start;
  if(id && mobile.matches) body.classList.add('reading');
  showDetail();
  draw();
}
function fromHash() {
  const [key,id]=location.hash.slice(1).split('/');
  navigate(key,id,false);
}
window.addEventListener('hashchange',fromHash);


function search() {
  modal.innerHTML=`<div class="row">${icon('search')}<input id="query" aria-label="搜索" placeholder="搜索模块、算法、话题或文件名" autocomplete="off"><button class="icon" data-dismiss aria-label="关闭">${icon('close')}</button></div><div id="results"></div>`;
  const query=$('query');
  function update() {
    const q=query.value.trim().toLowerCase();
    const hits=entries(nodes).map(([id,n])=>{
      const tech=Object.values(stack).flat().filter(row=>row[2]===id);
      const text=[n.name,n.sub,...n.methods,n.intro,n.inputs,n.outputs,...n.steps,...n.refs.flat(),...tech.flat(),...n.params,...n.methods.map(m=>data.glossary[m])].join(' ').toLowerCase();
      return {id,n,score:text.indexOf(q)};
    }).filter(hit=>hit.score>=0).sort((a,b)=>a.score-b.score);
    $('results').innerHTML=mapHTML(hits,({id,n})=>
      `<button data-jump="${id}">${tile(n)}<span>${n.name}<small>${views[targetPage(id)].title} · ${n.methods.join(' / ')}</small></span>${icon('right',16)}</button>`)
      || '<p>没有匹配的模块。试试“过洞”“A*”或“IMU”。</p>';
    $('results').scrollTop=0;
  }
  query.oninput=update;
  query.onkeydown=e=>{if(e.key==='Enter'&&!e.isComposing) $('results').querySelector('button')?.click();};
  update(); modal.showModal(); query.focus();
}
$('help').onclick=()=>{
  modal.innerHTML=`<div class="row"><h2>阅读指南</h2><button class="icon" data-dismiss aria-label="关闭">${icon('close')}</button></div>
   <div class="guide">
   <p><b>从总览开始。</b> 点选模块查看通俗解释、核心技术和输入输出。想顺着读，可以选择“逐步讲解”，再用左右方向键切换。</p>
   <p><b>沿着箭头读。</b> 实线表示主要数据或动作的去向，青绿色突出与所选模块直接相连的路径。虚线表示反馈或条件分支。讲解顺序方便阅读，不代表线程调度顺序。</p>
   <p><b>按需深入。</b> 点开核心技术标签可以查看名词解释。拖动画布，使用底部工具缩放，按 / 搜索。「输入输出」里可以跟随数据跳到相邻模块。「源码位置」列出实现依据。</p>
   <p><b>注意范围。</b> 前五张图讲仿真与训练，实车采用独立前端和控制。场地图为示意，页面不连接机器人。</p>
   <p>${document.documentElement.dataset.revision?'当前预览本地工作区，源码变化会触发复核提示。':'当前是离线快照。运行 ./tools/nav architecture 可查看工作区变化。'}</p>
   <button class="primary" data-dismiss>知道了</button></div>`;
  modal.showModal();
};
$('find').onclick=search;
modal.addEventListener('click',e=>{if(e.target===modal) {
  const box=modal.getBoundingClientRect();
  if(e.clientX<box.left || e.clientX>box.right || e.clientY<box.top || e.clientY>box.bottom) modal.close();
}});
document.addEventListener('click',e=>{
  const el=e.target.closest('[data-page],[data-node],[data-step],[data-jump],[data-dismiss]');
  if(!el || (el.tagName==='A' && (e.ctrlKey || e.metaKey))) return;
  e.preventDefault();
  const d=el.dataset;
  if(modal.open) modal.close();
  if(d.page) navigate(d.page);
  if(d.node) {
    const follow=el.closest('.neighbors');
    select(d.node);
    if(follow) $('detail').querySelector('[data-tab="io"]').click();
  }
  if(d.jump) navigate(targetPage(d.jump),d.jump);
  if(d.step) {
    step(Number(d.step));
    if(tour) $('walk').querySelector('[data-step="1"]').focus({preventScroll:true});
  }
});
function menu(open){
  body.classList.toggle('menu',open);
  $('toggle').setAttribute('aria-expanded',String(open));
}
$('toggle').onclick=()=>menu(!body.classList.contains('menu'));
$('veil').onclick=()=>menu(false);
$('shade').onclick=()=>body.classList.remove('reading');
$('tour').onclick=toggleTour;
$('prev').onclick=()=>step(-1);
$('next').onclick=()=>step(1);
$('closeRead').onclick=()=>body.classList.remove('reading');
$('expand').onclick=()=>{body.classList.toggle('focus');resetZoom();};
$('plus').onclick=()=>resizeZoom(.1);
$('minus').onclick=()=>resizeZoom(-.1);
$('fit').onclick=$('percent').onclick=resetZoom;
document.addEventListener('keydown',e=>{
  if(modal.open||e.ctrlKey||e.metaKey||e.altKey) return;
  if(e.key==='/'){e.preventDefault();search();return;}
  if(e.key==='Escape'){
    if(tour) toggleTour();
    menu(false);body.classList.remove('focus','reading');
  }
  if(!view || body.classList.contains('menu')) return;
  if(e.key==='ArrowRight') step(1);
  if(e.key==='ArrowLeft') step(-1);
});
const viewport=$('viewport');
let drag;
viewport.onpointerdown=e=>{
  if(e.button!==0 || e.target.closest('button')) return;
  drag=[e.clientX-panX,e.clientY-panY];
  viewport.setPointerCapture(e.pointerId);
  viewport.classList.add('dragging');
};
viewport.onpointermove=e=>{
  if(!drag) return;
  panX=e.clientX-drag[0]; panY=e.clientY-drag[1]; place();
};
viewport.onlostpointercapture=()=>{drag=null;viewport.classList.remove('dragging');};
new ResizeObserver(draw).observe(viewport);
fromHash();
const revision=document.documentElement.dataset.revision;
if(revision) setInterval(async()=>{
  if(document.hidden) return;
  try {
    const r=await fetch('/revision',{cache:'no-store'});
    if(r.ok && (await r.text())!==revision) location.reload();
    else if(!r.ok) {
      $('warning').hidden=false;
      $('warning').textContent='工作区结构或参数已改变，当前解读待核对。';
    }
  } catch {
    $('warning').hidden=false;
    $('warning').textContent='本地预览已断开，当前保留最后一次读取的图谱。';
  }
},5000);
