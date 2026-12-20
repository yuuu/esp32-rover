# frozen_string_literal: true

# The page Web serves at /: arrows that drive the rover while held, four
# buttons (move the start here, set the goal here, start or stop auto
# driving, calibrate for the floor with what Calibrator is doing below) and
# a sketch of SLAM's map (/api/map: walls and the floor seen), the start,
# the goal and the rover. Reset, Set goal and Calibrate ask for a second tap
# rather than confirm(): a phone's captive-portal sheet may not show dialogs
# at all. It talks to Controller#api (/api/cmd?d=f|b|l|r|s, /api/state, goal,
# start, stop, reset, calibrate), each answering the state.
# Kept small: Web writes it in one go into lwIP's send buffer.
PAGE = <<~'HTML'
  <!doctype html><html lang="en"><head><meta charset="utf-8">
  <meta name="viewport" content="width=device-width,initial-scale=1,user-scalable=no">
  <title>rover</title><style>
  body{font-family:system-ui,sans-serif;margin:0;padding:12px;background:#f4f4f1;color:#222;
  -webkit-user-select:none;user-select:none;touch-action:manipulation;max-width:420px;margin:auto}
  #st{font-size:15px;line-height:1.5}#pos{display:flex;gap:16px;font-size:15px;line-height:1.5;margin-bottom:6px}
  canvas{display:block;margin:auto;width:min(100%,40vh);aspect-ratio:1;background:#fff;border:1px solid #ccc;border-radius:8px}
  .pad{display:grid;grid-template-columns:repeat(3,1fr);gap:8px;margin:12px 0}
  .pad button{font-size:28px;height:62px}
  button{border:0;border-radius:10px;background:#dfe3e8;font-size:16px;padding:12px 6px;touch-action:none}
  button:active,button.on{background:#9cc3ff}button:disabled{opacity:.4}
  .row{display:grid;grid-template-columns:1fr 1fr;gap:8px;margin-top:8px}.row .wide{grid-column:span 2}
  #cm{font-size:13px;color:#555;text-align:center}#msg{min-height:1.4em;margin-top:6px;text-align:center;font-size:15px;color:#2a7a4b}
  .warn{background:#f6d6d2}
  </style></head><body>
  <div id="st">Connecting…</div><div id="pos"><span id="at"></span><span id="gl"></span></div>
  <canvas id="map" width="400" height="400"></canvas>
  <div class="pad"><span></span><button data-d="f">▲</button><span></span>
  <button data-d="l">◀</button><button data-d="s">■</button><button data-d="r">▶</button>
  <span></span><button data-d="b">▼</button><span></span></div>
  <div class="row"><button id="reset" class="warn">Reset start position</button><button id="goal">Set goal position</button>
  <button id="auto" class="wide">Start auto driving</button><button id="cal" class="wide">Calibrate for this floor</button></div>
  <div id="msg"></div><div id="cm"></div>
  <script>
  const $=i=>document.getElementById(i),M={manual:'Manual',shuttle:'Auto driving',home:'Returning to the start'},
  N={idle:'',planning:'planning a path',driving:'driving',blocked:'stopped for an obstacle',no_path:'no path',arrived:'arrived',aligning:'turning to face as at the start'};
  let s=null,held=null,busy=0,trail=[],mp=null;
  function getmap(){fetch('/api/map',{cache:'no-store'}).then(r=>r.json()).then(j=>{if(j.w){mp=j;draw()}}).catch(()=>{})}
  function api(n,q){busy++;return fetch('/api/'+n+(q?'?'+q:''),{cache:'no-store'}).then(r=>r.json()).then(show)
  .catch(()=>{$('st').textContent='Cannot reach the rover'}).finally(()=>busy--)}
  function auto(){return s&&(s.mode!='manual'||s.autostart>=0||s.cal)}
  function show(j){s=j;let t=M[j.mode]+(j.mode!='manual'&&N[j.nav]?': '+N[j.nav]:'');
  if(j.autostart>=0)t+=` (auto driving starts in ${Math.ceil(j.autostart)} s)`;
  if(j.mode=='shuttle')t+=`, ${j.legs} legs`;
  if(!j.link)t+=' <b>No answer from SLAM</b>';
  $('at').textContent=j.slam?`At (${j.x.toFixed(2)}, ${j.y.toFixed(2)}) m`:'Preparing the map…';
  $('gl').textContent=j.goal?`Goal (${j.gx.toFixed(2)}, ${j.gy.toFixed(2)}) m`:'No goal yet';
  $('st').innerHTML=t;$('goal').disabled=$('reset').disabled=!j.slam;$('auto').textContent=s.cal?'Stop calibrating':auto()?'Stop auto driving':'Start auto driving';
  $('cm').textContent=j.calmsg;$('cal').disabled=!j.slam||j.cal;
  $('auto').disabled=!auto()&&!j.goal;
  if(j.slam){let l=trail[trail.length-1];if(!l||Math.hypot(l[0]-j.x,l[1]-j.y)>.03)trail.push([j.x,j.y]);if(trail.length>500)trail.shift()}
  draw()}
  function draw(){const c=$('map'),g=c.getContext('2d'),W=c.width;g.clearRect(0,0,W,W);if(!s)return;
  let p=[[s.sx,s.sy],[s.x,s.y]].concat(trail);if(s.goal)p.push([s.gx,s.gy]);
  if(mp)p.push([mp.x0,mp.y0],[mp.x0+mp.w*mp.res,mp.y0+mp.h*mp.res]);
  let xs=p.map(a=>a[0]),ys=p.map(a=>a[1]),cx=(Math.min(...xs)+Math.max(...xs))/2,cy=(Math.min(...ys)+Math.max(...ys))/2,
  r=Math.max(1,Math.max(...xs)-Math.min(...xs),Math.max(...ys)-Math.min(...ys))*.65,k=W/2/r;
  const P=(x,y)=>[W/2-(y-cy)*k,W/2-(x-cx)*k];
  if(mp){const e=mp.res*k+.6;for(let q=0;q<mp.w*mp.h;q++){let v=parseInt(mp.d[q>>1],16),c=q&1?v&3:v>>2;if(!c)continue;
  let [u,w]=P(mp.x0+(q%mp.w+.5)*mp.res,mp.y0+((q/mp.w|0)+.5)*mp.res);g.fillStyle=c==2?'#555':'#eef2f6';g.fillRect(u-e/2,w-e/2,e,e)}}
  g.strokeStyle='rgba(0,0,0,.07)';g.beginPath();for(let m=Math.floor(cx-r);m<=cx+r;m++){let a=P(m,cy-r),b=P(m,cy+r);g.moveTo(...a);g.lineTo(...b)}
  for(let m=Math.floor(cy-r);m<=cy+r;m++){let a=P(cx-r,m),b=P(cx+r,m);g.moveTo(...a);g.lineTo(...b)}g.stroke();
  g.strokeStyle='#9bb';g.beginPath();trail.forEach((a,i)=>{let q=P(...a);i?g.lineTo(...q):g.moveTo(...q)});g.stroke();
  const mark=(x,y,th,col,lbl)=>{let [u,v]=P(x,y);g.fillStyle=col;g.beginPath();g.arc(u,v,9,0,7);g.fill();
  g.strokeStyle=col;g.lineWidth=3;g.beginPath();g.moveTo(u,v);g.lineTo(u-Math.sin(th)*20,v-Math.cos(th)*20);g.stroke();g.lineWidth=1;
  if(lbl){g.font='14px sans-serif';g.fillText(lbl,u+12,v-10)}};
  mark(s.sx,s.sy,s.stheta,'#2a9d5c','Start');if(s.goal)mark(s.gx,s.gy,s.gtheta,'#d1495b','Goal');mark(s.x,s.y,s.theta,'#2364aa')}
  document.querySelectorAll('.pad button').forEach(b=>{const d=b.dataset.d;
  b.addEventListener('pointerdown',e=>{e.preventDefault();b.setPointerCapture(e.pointerId);held=d=='s'?null:d;b.classList.add('on');api('cmd','d='+d)});
  ['pointerup','pointercancel','lostpointercapture'].forEach(n=>b.addEventListener(n,()=>{if(held==d){held=null;api('cmd','d=s')}b.classList.remove('on')}))});
  let nt;function note(t){$('msg').textContent=t;clearTimeout(nt);nt=setTimeout(()=>$('msg').textContent='',4000)}
  function twice(id,need,go){const b=$(id),l=b.textContent;let tm;b.onclick=()=>{clearTimeout(tm);
  if(need()&&!b.armed){b.armed=1;b.textContent='Tap again to confirm';tm=setTimeout(()=>{b.armed=0;b.textContent=l},3000);return}
  b.armed=0;b.textContent=l;go()}}
  twice('reset',()=>true,()=>api('reset').then(()=>{if(s&&!s.goal){trail=[];draw();note('The start is here now (the goal was cleared)')}}));
  twice('goal',()=>s&&s.goal,()=>api('goal').then(()=>{if(s&&s.goal)note('The goal is here now')}));
  twice('cal',()=>true,()=>api('calibrate').then(()=>note('Calibrating: keep 30 cm clear ahead and behind')));
  $('auto').onclick=()=>api(auto()?'stop':'start');
  let tick=0;setInterval(()=>{tick++;if(held)api('cmd','d='+held);else if(!busy&&tick%3==0)api('state');if(tick%14==1)getmap()},150);
  </script></body></html>
HTML
