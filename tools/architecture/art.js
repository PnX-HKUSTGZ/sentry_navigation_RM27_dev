const strokes = {
  down: '<path d="m6 9 6 6 6-6"/>', replay: '<path d="M4 10a8 8 0 1 1 1 7M4 4v6h6"/>', menu: '<path d="M3 6h18M3 12h18M3 18h18"/>',
  pause: '<path d="M7 4v16M17 4v16" stroke-width="4"/>',
  list: '<path d="M9 6h12M9 12h12M9 18h12M3 6h1M3 12h1M3 18h1"/>',
  network: '<rect x="8" y="2" width="8" height="6" rx="1.5"/><path d="M12 8v4M5 16v-4h14v4"/><rect x="2" y="16" width="6" height="5" rx="1"/><rect x="16" y="16" width="6" height="5" rx="1"/>',
  scan: '<path d="M8 3H5a2 2 0 0 0-2 2v3m13-5h3a2 2 0 0 1 2 2v3M3 16v3a2 2 0 0 0 2 2h3m13-5v3a2 2 0 0 1-2 2h-3M3 12h18"/><circle cx="12" cy="12" r="4"/>',
  route: '<circle cx="6" cy="18" r="3"/><circle cx="18" cy="6" r="3"/><path d="M9 18h8a3 3 0 1 0 0-6H7a3 3 0 1 1 0-6h8"/>',
  gate: '<path d="M2 20h20M4 20V5h16v15M8 20V9h8v11M5 5l3 4m11-4-3 4"/>',
  layers: '<path d="m12 3 10 5-10 5L2 8zM2 12l10 5 10-5M2 16l10 5 10-5"/>',
  robot: '<rect x="3" y="7" width="18" height="13" rx="4"/><path d="M12 7V3H9M1 12v3m22-3v3M8 12v2m8-2v2m-6 3h4"/>',
  stack: '<path d="M12 2 3 7v10l9 5 9-5V7zM3 7l9 5 9-5M12 12v10M7.5 4.5l9 5"/>',
  history: '<path d="M3 11a9 9 0 1 1 2 7M3 5v6h6M12 7v5l3 2"/>',
  snow: '<path d="M12 2v20M3.34 7l17.32 10m0-10L3.34 17M9 4l3 2 3-2M9 20l3-2 3 2M4 10l3.2-1.1L7 5M17 19l-.2-3.9L20 14M4 14l3.2 1.1L7 19M17 5l-.2 3.9L20 10"/>',
  panel: '<rect width="18" height="16" x="3" y="4" rx="2"/><path d="M9 4v16"/>',
  search: '<circle cx="10" cy="10" r="7"/><path d="m15 15 6 6"/>',
  help: '<circle cx="12" cy="12" r="9"/><path d="M9.5 9a2.5 2.5 0 1 1 4.1 1.95c-.9.6-1.6.8-1.6 2.3M12 16.5v.1"/>',
  play: '<path d="M6 4a1 1 0 0 1 1.5-.86L20 11.1a1 1 0 0 1 0 1.8L7.5 20.86A1 1 0 0 1 6 20z" fill="currentColor" stroke="none"/>',
  right: '<path d="m9 6 6 6-6 6"/>', left: '<path d="m15 6-6 6 6 6"/>',
  arrow: '<path d="M3 12h17m-6-6 6 6-6 6"/>', up: '<path d="M6 18 18 6M6 6h12v12"/>',
  close: '<path d="m6 6 12 12M18 6 6 18"/>', minus: '<path d="M5 12h14"/>', plus: '<path d="M5 12h14M12 5v14"/>',
  fit: '<path d="M3 9V4h5m8 0h5v5M3 15v5h5m8 0h5v-5"/><rect x="8" y="9" width="8" height="6" rx="1"/>',
  expand: '<path d="M3 9V4h5m8 0h5v5M3 15v5h5m8 0h5v-5M3 4l6 6m12-6-6 6M3 20l6-6m12 6-6-6"/>',
  book: '<path d="M12 6C9 4 6 4 2 5v14c4-1 7-1 10 1 3-2 6-2 10-1V5c-4-1-7-1-10 1v14"/>',
  radar: '<circle cx="12" cy="12" r="2"/><path d="M11 2a10 10 0 1 0 11 11M11 6a6 6 0 1 0 7 7M14 10l6-6"/>',
  map: '<path d="m3 5 6-2 6 2 6-2v16l-6 2-6-2-6 2zM9 3v16M15 5v16"/>',
  locate: '<circle cx="12" cy="12" r="7.5"/><circle cx="12" cy="12" r="2.5"/><path d="M12 2v4m0 12v4M2 12h4m12 0h4"/>',
  flag: '<path d="M5 22V4c6-5 9 5 16 0v10c-7 5-10-5-16 0"/>',
  steer: '<circle cx="12" cy="12" r="9"/><circle cx="12" cy="12" r="2.5"/><path d="M3 10h7m4 0h7m-9 5v6"/>',
  shield: '<path d="M12 2c3 2 6 3 8 3v6c0 5-3 8-8 11-5-3-8-6-8-11V5c2 0 5-1 8-3Z"/><path d="m8.5 12 2.5 2.5 4.7-5"/>',
  filter: '<path d="M3 4h18l-7 9v6l-4 2v-8z"/>',
  compass: '<circle cx="12" cy="12" r="9"/><path d="m16 8-2 6-6 2 2-6z"/>',
  boxes: '<rect x="3" y="3" width="7" height="7" rx="1"/><rect x="14" y="3" width="7" height="7" rx="1"/><rect x="3" y="14" width="7" height="7" rx="1"/><rect x="14" y="14" width="7" height="7" rx="1"/>',
  split: '<path d="M12 21v-6L5 8V3m-3 4 3-4 3 4m7 5 4-4V3m-3 4 3-4 3 4"/>',
  slope: '<path d="M2 19h20V6zM3 13l10-7m-5-1 5 1-1 5"/>',
  lift: '<path d="M4 20h16M12 4v12M6 10l6-6 6 6"/>',
  fold: '<path d="M4 20h16M12 4v12M6 10l6 6 6-6"/>',
  lock: '<rect x="4" y="10" width="16" height="11" rx="2"/><path d="M7 10V7a5 5 0 0 1 10 0v3M12 14v3"/>',
  save: '<path d="M4 3h12l5 5v13H3V3zM8 3v6h8V3M7 21v-7h10v7"/>',
  code: '<path d="m7 7-5 5 5 5m10-10 5 5-5 5M14 4l-4 16"/>',
  check: '<path d="m5 12 4 4L19 6"/>',
};
function icon(name, size = 20) {
  return `<svg width="${size}" height="${size}" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="1.8" stroke-linecap="round" stroke-linejoin="round" aria-hidden="true">${strokes[name]}</svg>`;
}


// Small mechanical studies share the same light source and oblique projection.
function materials() {
  const ramps = {
    nickel:['#8d9c9e','#f7fbfb','#ced8d9','#9caaaf','#748080','#aebbbd'],
    steel:['#172328','#637275','#38464c','#162529','#101b1d','#344648'],
    glass:['#132d30','#277575','#0c4445','#152a2f','#081e21','#124542'],
    white:['#fff','#dce6e8'], edge:['#c2ced0','#839699'],
    face:['#536166','#1d2c30'], mint:['#52d9bf','#009c86','#006c62'],
    rim:['#cfffee','#00b399','#006959'], ember:['#ffb34d','#ec6532','#c04215']
  };
  return `<svg width="0" height="0" style="position:absolute" aria-hidden="true"><defs>
    ${Object.entries(ramps).map(([k,stops])=>`<linearGradient id="metal-${k}" y2="${['white','face','edge','mint','ember'].includes(k)?'100%':'0%'}">
      ${stops.map((v,i)=>`<stop offset="${i/(stops.length-1)}" stop-color="${v}"/>`).join('')}</linearGradient>`).join('')}
    <radialGradient id="shade"><stop stop-color="#19343d" stop-opacity=".42"/><stop offset="1" stop-color="#345553" stop-opacity="0"/></radialGradient>
    <pattern id="mesh" width="14" height="7" patternUnits="userSpaceOnUse">
      <path d="m0 0 14 7m0-7L0 7" stroke="#819c9d" stroke-width=".55" opacity=".7"/></pattern>
  </defs></svg>`;
}
const repeat = (count,fn) => Array.from({length:count},(_,i)=>fn(i)).join('');
const paints = {
  porcelain:['url(#metal-white)','#bccacc','url(#metal-edge)'],
  graphite:['url(#metal-face)','#304044','#1a292d'],
  iron:['#849497','#556568','#3d5053'],
  jade:['#5cdbc3','#1ca88f','#077f72'],
  gold:['#ffc368','#f69035','#ce511e'],
};
// x,y is the centre on the bottom face.
function prism(x,y,w,d,h,material='porcelain') {
  const [top,l,r]=paints[material], a=(w+d)/2, b=(w-d)/2;
  return `<g transform="translate(${x} ${y})">
    <path fill="${l}" d="M-${a} ${-b/2}l${w} ${w/2}v-${h}l-${w} -${w/2}z"/>
    <path fill="${r}" d="M${b} ${a/2}l${d} -${d/2}v-${h}l-${d} ${d/2}z"/>
    <path fill="${top}" stroke="#fff" stroke-opacity=".6" stroke-width=".7" d="M-${a} ${-b/2-h}l${d} -${d/2} ${w} ${w/2} -${d} ${d/2}z"/></g>`;
}
function disk(y,r,h,side='nickel',top='white',pitch=.375) {
  const t=r*pitch;
  return `<path d="M${80-r} ${y-h}v${h}a${r} ${t} 0 0 0 ${r*2} 0v-${h}" fill="url(#metal-${side})"/>
    <ellipse cx="80" cy="${y-h}" rx="${r}" ry="${t}" fill="url(#metal-${top})" stroke="#fff" stroke-opacity=".53" stroke-width=".7"/>`;
}
function rings(y,rs,color='#659490',pitch=.4) {
  return `<g fill="none" stroke="${color}" transform="translate(80 ${y})">
    ${rs.map((r,i)=>`<ellipse rx="${r}" ry="${r*pitch}" stroke-width="${i===0?1.6:1.1}" stroke-dasharray="${i===rs.length-1?'3 4':'none'}"/>`).join('')}</g>`;
}
function scanner() {
  return rings(67,[54,69]) + disk(73,38,6,'steel','face') + disk(68,40,5) +
    disk(61,34,6,'steel','face') + disk(56,34,3,'rim','mint') + disk(53,34,19,'glass','face') +
    `<path d="M51 40v16m4-14v16m40-12v15" stroke="#c1fff4" stroke-width="2" opacity=".42"/>
    <path d="M47 40L13 27v22l34 4m66-6 31-14v17l-31 6" fill="#13d1b0" opacity=".16"/>`+
    disk(34,35,4,'steel','face')+disk(30,36,5)+disk(25,30,2,'nickel','white')+
    `<ellipse cx="80" cy="23" rx="18" ry="6.8" stroke="#aabbbc" fill="#d6dedf"/>
    <ellipse cx="80" cy="23" rx="14" ry="5.3" fill="url(#metal-white)"/>
    ${repeat(4,i=>`<circle cx="${[54,105,80,80][i]}" cy="${[23,23,14,32][i]}" r="1.45" fill="#52696c"/>`)}
    <path d="M65 74l12 2m6 0 4-.3" stroke="#43575b" stroke-width="2"/>`;
}
function pin() {
  const shape='M80 70C75 62 58 45 58 31a22 22 0 1 1 44 0c0 14-17 31-22 39Z M80 42a11 11 0 1 0 0-22 11 11 0 1 0 0 22Z';
  return rings(72,[17,37,62],'#599c97')+
    `<path d="M10 72h48m44 0h48M80 83v17M30 53l12 5m76 28 12 5M30 91l12-5m76-28 12-5" stroke="#43656a" stroke-width="1.8"/>
    <ellipse cx="80" cy="72" rx="8" ry="3.4" fill="#008b78"/>
    <path d="${shape}" transform="translate(5 -1)" fill-rule="evenodd" fill="#116861"/>
    <path d="${shape}" fill-rule="evenodd" fill="url(#metal-mint)" stroke="#008775" stroke-width="1.15"/>
    <path d="M62 40a20 20 0 0 1 23-28" fill="none" stroke="#c1fff5" opacity=".8" stroke-width="1.6"/>`;
}
function flag(x,y) {
  return `<g transform="translate(${x} ${y})"><ellipse rx="7" ry="3" fill="#21353a"/>
    <path d="M0 0v-60" stroke="#253439" stroke-width="3" stroke-linecap="round"/>
    <path d="M1-58C14-65 23-47 43-56l-9 14 8 9C24-25 15-42 1-34z" fill="url(#metal-ember)"/>
    <path d="M1-58c14-6 23 11 42 2" stroke="#ffcd7b" stroke-width="1.3" fill="none"/></g>`;
}
function goal() {
  return disk(74,51,5,'steel','face')+disk(69,53,5)+
    `<g transform="translate(80 64) scale(1 .375)" stroke="#486168" fill="none">
      <circle r="42" stroke-width="3"/><circle r="25" stroke-width="5" stroke="#0aab91"/>
      <path d="M-59 0h22m74 0h22M0 37v22" stroke-width="3"/></g>`+flag(80,64);
}
function field(route=false) {
  return prism(80,65,64,64,6,'graphite')+prism(80,59,64,64,3,'iron')+
    prism(80,55,65,65,5)+`<path d="M15 50 80 17.5 145 50 80 82.5Z" fill="url(#mesh)"/>`+
    prism(74,34,11,27,10,'iron')+prism(56,45,12,10,9)+prism(95,59,24,10,10,'iron')+
    (route?`<path d="M53 63l15-8 10 5 10-5-17-9 12-6 13 6 17-9" fill="none" stroke="#00a689" stroke-width="4" stroke-linejoin="round"/>
       <ellipse cx="53" cy="63" rx="5" ry="3.4" fill="#13baa2" stroke="#fff" stroke-width="1.5"/>
       <ellipse cx="113" cy="37" rx="5.5" ry="3.5" fill="#fa7d29" stroke="white" stroke-width="1.4"/>
       <path d="M113 35V13l19 5-19 8" fill="#f78130" stroke="#e77324" stroke-width="1.5"/>`:
       prism(98,38,17,13,20)+prism(47,56,17,11,14,'jade')+prism(120,50,10,16,22)+prism(74,65,10,10,9));
}
function scan() {
  return rings(65,[27,46,69],'#88a9a9')+
    `<path d="M80 67L21 41Q50 26 85 34Z" fill="#41dcc4" opacity=".25"/>`+
    prism(51,60,22,22,32,'jade')+prism(98,50,16,16,22,'iron')+prism(108,76,23,23,39)+
    `<g fill="none" stroke="#009d88" stroke-width="1.9">
      <path d="M24 44V26l17-8m75-2 19 10v15M24 62v12l17 8m76 7 18-9V62"/>
      <path d="M18 49l123-1" stroke="#11bf9e" stroke-dasharray="3 2"/></g>
      ${repeat(31,i=>`<circle cx="${25+(i*37)%110}" cy="${32+(i*17)%43}" r="1.1" fill="#157e71"/>`)}`;
}
function rover() {
  function wheel(x,y) {
    return `<g transform="translate(${x} ${y}) rotate(-15)">
      <path d="M-12 1A11 17 0 0 1 0-16l8 5L4 20l-10-5Q-12 12-12 1" fill="#304047"/>
      <ellipse cx="5" cy="4" rx="11" ry="16" fill="#19272d" stroke="#52696c" stroke-width="3" stroke-dasharray="4 2"/>
      <ellipse cx="5" cy="4" rx="6.5" ry="10" fill="url(#metal-nickel)"/>
      <ellipse cx="6" cy="4" rx="3.6" ry="6" fill="#23393c"/></g>`;
  }
  return wheel(37,57)+wheel(74,72)+prism(80,67,54,40,15,'graphite')+
    wheel(99,73)+wheel(121,61)+prism(80,57,54,39,8,'iron')+prism(81,49,56,40,8)+
    `<path fill="#038975" d="m39 40 32 16v10L39 50z"/><path d="m45 45 19 9" stroke="#a7ffdf" stroke-width="2"/>`+
    disk(38,26,6,'steel','face')+prism(80,34,25,23,13,'graphite')+prism(80,21,27,24,4)+
    disk(16,11,8,'glass','white')+`<path d="m71 12q9 5 18 0" stroke="#13d6b6" stroke-width="2" fill="none"/>
    <path d="M64 22l9 4v5l-9-4z" fill="#65efd1"/>`;
}
function shield() {
  const d='M80 7Q99 18 116 19v24Q116 70 80 88Q44 70 44 43V19Q61 18 80 7';
  return `<g transform="translate(9 1) skewX(-6)">
    <path d="${d}" fill="#506766" transform="translate(4 3)"/><path d="${d}" fill="url(#metal-nickel)" stroke="#778985"/>
    <path d="${d}" transform="translate(9.6 6) scale(.88)" fill="url(#metal-mint)" stroke="white" stroke-width="1.9"/>
    <path d="M80 15v65C51 62 50 55 50 24Q66 22 80 15" fill="#70ffce" opacity=".17"/>
    <path d="M64 44l12 12 21-23" stroke="#006957" stroke-width="8" fill="none"/>
    <path d="M64 42l12 12 21-23" stroke="#fff" stroke-width="7" stroke-linejoin="round" fill="none"/></g>`;
}
function gauge() {
  return prism(80,82,35,29,9,'graphite')+`<g transform="translate(81 46) skewY(-8)">
    <ellipse cx="6" cy="0" rx="40" ry="39" fill="#536366"/>
    <circle r="41" fill="url(#metal-nickel)" stroke="#77898b"/>
    <circle r="36" fill="url(#metal-face)" stroke="#f3ffff" stroke-width="2"/>
    <path d="M-25 17A30 30 0 0 1 9-29" stroke="#47d9b9" stroke-width="4" fill="none"/>
    <path d="M17-25A30 30 0 0 1 28-11" stroke="#ff9252" stroke-width="4" fill="none"/>
    ${repeat(15,i=>`<path d="M0-22v-4" transform="rotate(${-123+i*17.5})" stroke="white" stroke-width="1.45"/>`)}
    <path d="M-4-3L23-21 2 4Z" fill="#ff8b44"/><circle r="5" fill="white"/><path d="M-10 17h20" stroke-width="4" stroke="#23b999"/></g>`;
}
function passage() {
  return prism(80,69,68,49,5)+prism(48,51,13,29,36,'iron')+prism(106,79,13,29,36,'iron')+
    prism(77,33,76,34,10)+`<path d="M30 16l76 38v7L30 23Z" fill="#ef994d"/>
     ${repeat(8,i=>`<path d="M${35+i*9} ${19+i*4.5}l-4 5" stroke="#354244" stroke-width="4"/>`)}`;
}
function planes() {
  return [74,57,40].map((y,i)=>prism(80,y,51,51,5,i===1?'jade':'porcelain')).join('')+
    `<path d="m29 35 51-25 51 25-51 26Z" fill="url(#mesh)"/>`;
}
function mini(body,x,y,s) {
  return `<g transform="translate(${x} ${y}) scale(${s}) translate(-80 -50)">${body}</g>`;
}
function radarSweep() {
  return rings(61,[18,42,65],'#478780',.53)+
   `<path d="M80 61 24 44Q60 11 124 33Z" fill="#09bf9a" opacity=".32"/>
    <path d="M80 61l44-28" stroke="#009079" stroke-width="3"/>
    ${[[57,43],[99,58],[87,72],[45,69]].map(([x,y])=>
      `<circle cx="${x}" cy="${y}" r="4" fill="#099479" stroke="#fff" stroke-width="1.5"/>`).join('')}`+
    mini(pin(),108,29,.65);
}
function foldHead(up) {
  return mini(rover(),68,62,.8)+`<path d="M100 15v43m-11 ${up?'-32':'-11'} 11 ${up?'-12':'11'} 11 ${up?'12':'-11'}"
    transform="translate(17 0)" fill="none" stroke="#009478" stroke-width="6" stroke-linejoin="round" stroke-linecap="round"/>`;
}
function brake() {
  return disk(76,44,6,'steel','face') + disk(70,45,5) +
    `<path d="M64 4h32l20 21v30L96 75H64L44 55V25z" fill="url(#metal-ember)" stroke="#cf632d" stroke-width="1.5"/>
      <path d="M66 9h28l17 18v26L94 70H66L49 53V27z" fill="none" stroke="white" stroke-width="2.4"/>
      <path d="M62 39h36" stroke="white" stroke-width="10"/>`;
}
function ramp() {
  return prism(80,64,62,50,6,'iron')+`<path d="M24 55 86 86 136 61V29L74 55Z" fill="#9ba9a8"/>
    <path d="M24 55 86 86 136 29 74 1Z" fill="url(#metal-white)" stroke="#bccccc"/>
    <path d="M54 66 98 16M77 20l22-4-2 20" fill="none" stroke="#00a88c" stroke-width="4"/>`;
}
function storage() {
  return repeat(3,i=>disk(78-i*20,41,15,'steel','edge')+disk(64-i*20,41,3,'nickel','white')+
    `<path d="M61 ${73-i*20}l12 2" stroke="#51facb" stroke-width="3"/>`);
}
function loosePoints() {
  return `<path d="M18 60 80 28 143 60 80 93Z" fill="url(#mesh)"/>
    ${repeat(3,i=>{
      const [x,y]=[[51,47],[92,28],[108,64]][i];
      return `<g transform="translate(${x} ${y})">
       <rect x="-20" y="-16" width="40" height="32" rx="7" fill="#bfe2db66" stroke="#478a87" stroke-dasharray="4 2"/>
       ${repeat(21,n=>`<circle cx="${Math.sin(n*5)*n*.72}" cy="${Math.cos(n*7)*n*.58}" r="1.9" fill="${i===1?'#e67e3e':'#008e7b'}"/>`)}</g>`;
    })}`;
}
function cloudFilter() {
  return `<path d="M31 32H129L87 69V86L73 92V69z" fill="url(#metal-nickel)"/>
    <ellipse cx="80" cy="32" rx="49" ry="10" fill="url(#metal-face)" stroke="#91a6a3" stroke-width="2"/>
    ${repeat(27,i=>`<circle cx="${80+Math.sin(i*13)*31}" cy="${6+(i*11)%32}" r="2.8" fill="${i%6?'#14be9e':'#e58343'}"/>`)}`;
}
function waiting() {
  return prism(80,65,65,65,7,'graphite')+prism(80,58,65,65,3,'iron')+
    `<path d="M35 76l85-42M36 33l85 43" stroke="#fcfffd" stroke-dasharray="5 4" stroke-width="1.5"/>`+
    prism(58,44,22,12,12,'gold')+prism(56,36,14,11,6)+
    prism(61,65,13,21,12,'jade')+prism(61,55,12,14,6)+
    `<path d="m70 54 10 6" stroke="#fff4a9" stroke-width="3"/>`;
}
function latch(){
  return `<path d="M57 41V30a23 23 0 1 1 46 0v13" stroke="#567476" fill="none" stroke-width="10"/>
    <path d="M55 42V30a23 23 0 1 1 46 0v13" stroke="#bfcac9" fill="none" stroke-width="6"/>
    <rect x="49" y="39" width="71" height="51" rx="8" fill="#05685d"/>
    <rect x="42" y="35" width="71" height="51" rx="8" fill="url(#metal-mint)" stroke="#208278"/>
    <circle cx="77" cy="56" r="7" fill="white"/><path d="M77 56V72" stroke="white" stroke-width="6"/>`;
}
const variants={
  clean:cloudFilter, search:radarSweep, cluster:loosePoints, grade:ramp, yield:waiting,
  arrive:()=>goal()+mini(rover(),57,67,.52), lock:latch, fold:()=>foldHead(false), raise:()=>foldHead(true),
  cross:()=>passage()+mini(rover(),76,66,.4), interlock:brake, save:storage,
  track:()=>`<path d="M15 44h26m-18 9h34M14 62h21" stroke="#00997d" stroke-width="3" stroke-linecap="round"/>`+mini(rover(),93,49,.9),
  register:()=>mini(planes(),65,49,.93)+mini(pin(),109,52,.75),
  reuse:()=>mini(field(),68,50,.9)+mini(pin(),109,32,.62),
  fuse:()=>mini(planes(),52,47,.69)+mini(planes(),106,54,.73),
  locate:radarSweep, near:()=>rings(61,[41,64])+mini(rover(),80,51,.69)
};


const studies = {radar:scanner, locate:pin, map:field, scan, route:()=>field(true), flag:goal,
  steer:gauge, shield, robot:rover, gate:passage, layers:planes};
function model(n,key) {
  const illustration = variants[key] || studies[n.icon] || field;
  return `<svg class="model" viewBox="0 0 160 104" aria-hidden="true"><ellipse cx="80" cy="82" rx="68" ry="20" fill="url(#shade)"/>${illustration()}</svg>`;
}
