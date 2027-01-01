// Illustration only. The floor comes from the packaged training map. The
// hand-picked trace is a teaching example, not vehicle telemetry or an A* run.
const demoTrace = [[15,12],[15,21],[20,26],[36,28],[43,34],[43,43],[52,57],
  [58,65.5],[62,67.28],[68.25,67.28],[80,67.28],[92,68],[96.18,67],
  [96.18,64.25],[96.18,58],[101,51],[119,48],[129,51],[131,62]];
const fieldType = id => {
  if (page==='passage' || id==='opening') return 'gate';
  if (['world','frames','online','save','register','fuse','reuse','refresh','realmap','slam'].includes(id)) return 'map';
  if (['sensor','scene','pose','clean','cluster','refine','search','trust','track','mid','lio','locate'].includes(id)) return 'scan';
  return 'route';
};
const modes = {gate:'通道位置',map:'地形示意',scan:'扫描示意',route:'路径示意'};
function fieldView(id) {
  const mode=fieldType(id);
  return `<figure class="field"><canvas width="900" height="452" aria-label="RMUC 2027 训练地图上的${modes[mode]}"></canvas>
    <figcaption>${modes[mode]}</figcaption>
    <button data-enlarge title="放大示意图" aria-label="放大示意图">${icon('expand',16)}</button>
    ${['route','scan'].includes(mode)?`<button data-run aria-label="播放${modes[mode]}" title="播放${modes[mode]}">${icon('play',17)}</button>`:''}</figure>`;
}
function drawField(container,id) {
  const cv=container.querySelector('canvas'), ctx=cv.getContext('2d');
  const {width:w,height:h,cells,gates}=data.terrain;
  const mode=fieldType(id);
  const at=(x,y)=>parseInt(cells[Math.floor(y)*w+Math.floor(x)],36);
  const point=(x,y,z=0)=>[450+4.76*(x-w/2)+1.23*(y-h/2),229+.86*(x-w/2)-2.9*(y-h/2)-z];
  const ground=([x,y])=>point(x,y,(at(x,y)&15)*1.7+6);
  function line(coords,c,width=1) {
    ctx.beginPath(); coords.forEach(([x,y])=>ctx.lineTo(x,y));
    ctx.strokeStyle=c;ctx.lineWidth=width;ctx.stroke();
  }
  function dot([x,y],r,col) {
    ctx.beginPath();ctx.arc(x,y,r,0,2*Math.PI);ctx.fillStyle=col;ctx.fill();
  }
  ctx.lineCap='round';ctx.lineJoin='round';
  // Use one projection for the measuring grid, the floor samples and the trace.
  for(let i=-45;i<200;i+=5){
    line([point(i,-50),point(i,130)],'#365154',.75);
    line([point(-70,i),point(216,i)],'#365154',.75);
  }
  for(let y=h-1;y>=0;y--) {
    for(let x=0;x<w;x++){
      const cell=at(x,y), z=cell&15, wall=cell>=16;
      const [u,v]=point(x+.5,y+.5,z*1.7);
      const noise=(x*211+y*137+x*y*31)%101/100;
      if(wall){
        ctx.fillStyle='#4681829c';
        ctx.fillRect(u-2.5,v-18,5,19);
        ctx.fillStyle=noise>.42?'#b1d3cd':'#7aaaa6';
        ctx.fillRect(u-2.5,v-21,5,3.6);
        for(let j=0;j<4;j++){
          ctx.fillStyle='rgba(160,237,221,'+(.16+noise*.47)+')';
          ctx.fillRect(u-1,v-j*5,2,1.8);
        }
      }else{
        ctx.fillStyle=z>4?'#2d5355':'#1d383c';
        ctx.fillRect(u-2.5,v-1.8,5.1,3.7);
        ctx.fillStyle=`rgba(147,220,210,${.1+noise*.34+z*.012})`;
        ctx.fillRect(u-1,v-1,2,2);
      }
    }
  }
  if(mode==='map'||mode==='gate'){
    for(const [index,gate] of gates.entries()){
      const p=point(gate.x,gate.y,gate.floor*68);
      dot(p,mode==='gate'?12:7,'#ffd885');
      dot(p,mode==='gate'?6:3,'#103438');
      if(mode==='gate') {
        const label=[p[0]+[-29,29,0,0,-24,24][index],p[1]+(gate.y>37?-46:46)];
        line([p,label],'#ffd885',2);
        dot(label,20,'#fee8be');ctx.fillStyle='#143130';ctx.font='bold 27px sans-serif';ctx.textAlign='center';
        ctx.fillText(index,label[0],label[1]+9);
      }
    }
    return;
  }
  const trail=demoTrace.map(ground);
  const baseLayer=ctx.getImageData(0,0,cv.width,cv.height);
  function frame(progress) {
    ctx.putImageData(baseLayer,0,0);
    if(mode==='scan'){
      const [x,y]=trail[4];
      ctx.save();ctx.translate(x,y);ctx.scale(1,.63);
      for(let r=60;r<=250;r+=60) {
        ctx.beginPath();ctx.arc(0,0,r,0,Math.PI*2);
        ctx.strokeStyle='#7ef8d8ab';ctx.lineWidth=2;ctx.stroke();
      }
      ctx.rotate(-.52+Math.PI*2*progress);
      ctx.beginPath();ctx.moveTo(0,0);ctx.arc(0,0,255,-1.4,0);ctx.closePath();
      ctx.fillStyle='#46eaca52'; ctx.fill();line([[0,0],[255,0]],'#7fffe2',3);
      ctx.restore();dot([x,y],14,'#fff');dot([x,y],8,'#12af96');
    }else{
      ctx.setLineDash([9,12]);line(trail,'#dceee8ab',4);ctx.setLineDash([]);
      const f=progress*(trail.length-1),i=Math.min(Math.floor(f),trail.length-2);
      const cursor=trail[i].map((val,j)=>val+(trail[i+1][j]-val)*(f-i));
      const visible=[...trail.slice(0,i+1),cursor];
      line(visible,'#093f3d',12);
      ctx.shadowColor='#00eaba';ctx.shadowBlur=16;line(visible,'#36ffd1',6);ctx.shadowBlur=0;
      for(const [a,b] of [[2,3],[5,6],[9,10],[15,16]]) {
        if(b>f) continue;
        const [x1,y1]=trail[a], [x2,y2]=trail[b];
        ctx.save();ctx.translate((x1+x2)/2,(y1+y2)/2);ctx.rotate(Math.atan2(y2-y1,x2-x1));
        line([[-6,-8],[4,0],[-6,8]],'#fff',4.5);ctx.restore();
      }
      dot(trail[0],12,'white');dot(trail[0],7,'#008772');
      if(progress<1) {dot(cursor,25,'#33efc450');dot(cursor,12,'white');}
      const [x,y]=trail.at(-1);
      dot([x,y],12,'#fff');dot([x,y],8,'#ff9046');
      line([[x,y],[x,y-49]],'#ff9946',5);
      ctx.fillStyle='#ff984c';ctx.beginPath();ctx.moveTo(x,y-52);ctx.lineTo(x+33,y-40);ctx.lineTo(x,y-27);ctx.fill();
    }
  }
  frame(1);
  const button=container.querySelector('[data-run]');
  let request, start, time=0;
  function playIcon(playing) {
    button.innerHTML=icon(playing?'pause':'play',17);
    button.title=(playing?'暂停':'播放')+modes[mode];
    button.setAttribute('aria-label',button.title);
  }
  function tick(now){
    if(!cv.isConnected) return;
    time=Math.max(0,Math.min(1,(now-start)/4500));frame(time);
    if(time<1) request=requestAnimationFrame(tick);
    else {request=null;time=0;playIcon(false);}
  }
  button.onclick=()=>{
    if(request) {cancelAnimationFrame(request);request=null;playIcon(false);}
    else {start=performance.now()-time*4500;playIcon(true);request=requestAnimationFrame(tick);}
  };
}
