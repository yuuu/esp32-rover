# frozen_string_literal: true

# The page Web serves at /: arrows that drive the rover while held, the
# goal and the shuttle's buttons, and a sketch of the start, the goal and
# the rover. It talks to Controller#api (/api/cmd?d=f|b|l|r|s, /api/state,
# goal, home, start, stop, forget, restart), each answering the state.
# Kept small: Web writes it in one go into lwIP's send buffer.
PAGE = <<~'HTML'
  <!doctype html><html lang="ja"><head><meta charset="utf-8">
  <meta name="viewport" content="width=device-width,initial-scale=1,user-scalable=no">
  <title>rover</title><style>
  body{font-family:system-ui,sans-serif;margin:0;padding:12px;background:#f4f4f1;color:#222;
  -webkit-user-select:none;user-select:none;touch-action:manipulation;max-width:420px;margin:auto}
  #st{font-size:15px;min-height:3em;line-height:1.5}
  canvas{display:block;margin:auto;width:min(100%,40vh);aspect-ratio:1;background:#fff;border:1px solid #ccc;border-radius:8px}
  .pad{display:grid;grid-template-columns:repeat(3,1fr);gap:8px;margin:12px 0}
  .pad button{font-size:28px;height:62px}
  button{border:0;border-radius:10px;background:#dfe3e8;font-size:16px;padding:12px 6px;touch-action:none}
  button:active,button.on{background:#9cc3ff}button:disabled{opacity:.4}
  .row{display:grid;grid-template-columns:1fr 1fr;gap:8px;margin-top:8px}
  .warn{background:#f6d6d2}
  </style></head><body>
  <div id="st">接続中…</div>
  <canvas id="map" width="400" height="400"></canvas>
  <div class="pad"><span></span><button data-d="f">▲</button><span></span>
  <button data-d="l">◀</button><button data-d="s">■</button><button data-d="r">▶</button>
  <span></span><button data-d="b">▼</button><span></span></div>
  <div class="row"><button id="goal">ゴールをここに設定</button><button id="home">スタートへ戻る</button>
  <button id="start">往復開始</button><button id="stop">停止</button>
  <button id="forget" class="warn">ルートを消す</button><button id="restart" class="warn">再起動</button></div>
  <script>
  const $=i=>document.getElementById(i),M={manual:'手動',shuttle:'往復中',home:'スタートへ戻り中'},
  N={idle:'',planning:'経路計画中',driving:'走行中',blocked:'障害物で停止中',no_path:'経路なし',arrived:'到着',aligning:'向きを合わせ中'};
  let s=null,held=null,busy=0,trail=[];
  function api(n,q){busy++;return fetch('/api/'+n+(q?'?'+q:''),{cache:'no-store'}).then(r=>r.json()).then(show)
  .catch(()=>{$('st').textContent='ローバーに接続できません'}).finally(()=>busy--)}
  function show(j){s=j;let t=M[j.mode]+(j.mode!='manual'&&N[j.nav]?'：'+N[j.nav]:'');
  if(j.autostart>=0)t+=`（あと${Math.ceil(j.autostart)}秒で往復開始）`;
  if(j.mode=='shuttle')t+=`　${j.legs}区間`;
  t+='<br>'+(j.slam?`位置 (${j.x.toFixed(2)}, ${j.y.toFixed(2)}) m`:'地図を準備中…')+(j.link?'':'　<b>SLAM応答なし</b>');
  t+='<br>'+(j.goal?`ゴール (${j.gx.toFixed(2)}, ${j.gy.toFixed(2)}) m`:'ゴール未設定：走らせて「ゴールをここに設定」');
  $('st').innerHTML=t;$('goal').disabled=!j.slam;$('start').disabled=!j.goal||j.mode=='shuttle';
  if(j.slam){let l=trail[trail.length-1];if(!l||Math.hypot(l[0]-j.x,l[1]-j.y)>.03)trail.push([j.x,j.y]);if(trail.length>500)trail.shift()}
  draw()}
  function draw(){const c=$('map'),g=c.getContext('2d'),W=c.width;g.clearRect(0,0,W,W);if(!s)return;
  let p=[[0,0],[s.x,s.y]].concat(trail);if(s.goal)p.push([s.gx,s.gy]);
  let xs=p.map(a=>a[0]),ys=p.map(a=>a[1]),cx=(Math.min(...xs)+Math.max(...xs))/2,cy=(Math.min(...ys)+Math.max(...ys))/2,
  r=Math.max(1,Math.max(...xs)-Math.min(...xs),Math.max(...ys)-Math.min(...ys))*.65,k=W/2/r;
  const P=(x,y)=>[W/2-(y-cy)*k,W/2-(x-cx)*k];
  g.strokeStyle='#eee';g.beginPath();for(let m=Math.floor(cx-r);m<=cx+r;m++){let a=P(m,cy-r),b=P(m,cy+r);g.moveTo(...a);g.lineTo(...b)}
  for(let m=Math.floor(cy-r);m<=cy+r;m++){let a=P(cx-r,m),b=P(cx+r,m);g.moveTo(...a);g.lineTo(...b)}g.stroke();
  g.strokeStyle='#9bb';g.beginPath();trail.forEach((a,i)=>{let q=P(...a);i?g.lineTo(...q):g.moveTo(...q)});g.stroke();
  const mark=(x,y,th,col,lbl)=>{let [u,v]=P(x,y);g.fillStyle=col;g.beginPath();g.arc(u,v,9,0,7);g.fill();
  g.strokeStyle=col;g.lineWidth=3;g.beginPath();g.moveTo(u,v);g.lineTo(u-Math.sin(th)*20,v-Math.cos(th)*20);g.stroke();g.lineWidth=1;
  if(lbl){g.font='14px sans-serif';g.fillText(lbl,u+12,v-10)}};
  mark(0,0,0,'#2a9d5c','スタート');if(s.goal)mark(s.gx,s.gy,s.gtheta,'#d1495b','ゴール');mark(s.x,s.y,s.theta,'#2364aa')}
  document.querySelectorAll('.pad button').forEach(b=>{const d=b.dataset.d;
  b.addEventListener('pointerdown',e=>{e.preventDefault();b.setPointerCapture(e.pointerId);held=d=='s'?null:d;b.classList.add('on');api('cmd','d='+d)});
  ['pointerup','pointercancel','lostpointercapture'].forEach(n=>b.addEventListener(n,()=>{if(held==d){held=null;api('cmd','d=s')}b.classList.remove('on')}))});
  const ask={goal:()=>!s.goal||confirm('今の位置をゴールにしますか？（前のゴールは上書き）'),
  forget:()=>confirm('記憶したルートを消しますか？'),restart:()=>confirm('再起動します。ローバーをスタート地点に、教えたときと同じ向きで置いてください。')};
  ['goal','home','start','stop','forget','restart'].forEach(n=>$(n).onclick=()=>{if(!ask[n]||ask[n]())api(n)});
  let tick=0;setInterval(()=>{tick++;if(held)api('cmd','d='+held);else if(!busy&&tick%3==0)api('state')},150);
  </script></body></html>
HTML
