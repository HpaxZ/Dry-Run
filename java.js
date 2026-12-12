"use strict";
/* Dry-Run · Alangilan, Batangas City
   Road network: OpenStreetMap (MAP, from data.js). Routing: Dijkstra with flood-depth penalties. */

// ---------- map data ----------
const TN=["Diversion Road (highway)","National highway","Secondary road","Main road","Minor road","Residential street","Living street","Service road","Dirt track","Footpath","Path","Steps"];
const UN=["Highway","Highway","Road","Road","Road","Unnamed street","Unnamed street","Service road","Dirt track","Footpath","Footpath","Steps"];
const WPX=[7,7,6,5.5,4.5,3.4,3.4,2.4,2.2,1.6,1.6,1.6];
const SPD=[45,40,35,30,25,20,15,15,10,4.5,4.5,3];
const dec=s=>{const p=s.split(" ");let[x,y]=p[0].split(",").map(Number);const o=[[x,y]];for(let k=1;k<p.length;k++){const[a,b]=p[k].split(",").map(Number);x+=a;y+=b;o.push([x,y])}return o};
const NN=MAP.nodes.length/2,NX=i=>MAP.nodes[2*i],NY=i=>MAP.nodes[2*i+1];
const E=MAP.edges.map(([u,v,t,ni,f,sus,g])=>{const pts=dec(g);let len=0;for(let k=1;k<pts.length;k++)len+=Math.hypot(pts[k][0]-pts[k-1][0],pts[k][1]-pts[k-1][1]);
return{u,v,t,named:ni>=0,name:ni>=0?MAP.names[ni]:UN[t],f,sus,pts,len}});
const P=MAP.places;// [name,kind,x,y,node]
E.forEach(e=>{if(e.named)return;const m=e.pts[Math.floor(e.pts.length/2)];let b=null,bd=350;P.forEach(p=>{const d=Math.hypot(p[2]-m[0],p[3]-m[1]);if(d<bd){bd=d;b=p[0]}});if(b)e.name+=" near "+b});
const ADJ=Array.from({length:NN},()=>[]);E.forEach((e,i)=>{if(e.u!==e.v){ADJ[e.u].push([e.v,i,0]);ADJ[e.v].push([e.u,i,1])}});
const CAR=new Set();E.forEach(e=>{if(e.t<=8){CAR.add(e.u);CAR.add(e.v)}});
const [CX0,CY0,CX1,CY1]=MAP.crop;

// ---------- vehicles, depths ----------
// [label, top speed km/h, cost multiplier per depth: clear, ankle, knee, waist, impassable]
const V={walk:["Walking",4.5,[1,1.2,3,Infinity,Infinity]],motorcycle:["Motorcycle",45,[1,1.2,Infinity,Infinity,Infinity]],tricycle:["Tricycle",25,[1,1.2,2.2,Infinity,Infinity]],car:["Car",45,[1,1.1,2.5,Infinity,Infinity]],truck:["Jeep / truck",35,[1,1,1.4,3,Infinity]]};
const DN=["Clear","Ankle-deep","Knee-deep","Waist-deep","Impassable"];
const DC=["var(--road)","var(--d1)","var(--d2)","var(--d3)","var(--d4)"];
const SUSN=["Not flood-prone","Slightly flood-prone","Flood-prone","Highly flood-prone"];
const RAIN=[["None",[0,0,0,0]],["Heavy rain",[0,0,1,2]],["Typhoon",[0,0,2,3]]];// predicted depth by susceptibility
let veh="tricycle",sel=null,mode="resident",rep={},rain=0,showSus=true,pick=null;
const placeIdx=n=>P.findIndex(p=>p[0]===n);
let from={node:P[placeIdx("Madonna Homes")][4],label:"Madonna Homes",p:placeIdx("Madonna Homes")},
    to={node:P[placeIdx("BatStateU Alangilan (Sparta Gym)")][4],label:"BatStateU Alangilan (Sparta Gym)",p:placeIdx("BatStateU Alangilan (Sparta Gym)")};

const access=e=>e.t>=9?veh==="walk":e.t===8?veh!=="car"&&veh!=="truck":true;
const conf=r=>r.trusted||r.c>=2;
function state(i){const r=rep[i];if(r)return{d:r.d,kind:conf(r)?"conf":"unconf"};const d=RAIN[rain][1][E[i].sus];return d?{d,kind:"pred"}:null}
function speed(e){return veh==="walk"?(e.t===11?3:4.5):Math.min(V[veh][1],SPD[e.t])}
function cost(i,rev,ignore){const e=E[i];if(!access(e))return Infinity;if(rev&&(e.f&1)&&veh!=="walk")return Infinity;
const b=e.len/1000/speed(e)*60;if(ignore)return b;const s=state(i);if(!s)return b;
let p=V[veh][2][s.d];if(s.kind!=="conf"){p=isFinite(p)?p:3;p*=1.3}return b*p}

// ---------- routing (Dijkstra, binary heap) ----------
function dijkstra(src,ignore){const dist=new Float64Array(NN).fill(Infinity),prev=new Int32Array(NN).fill(-1),pe=new Int32Array(NN).fill(-1),pr=new Uint8Array(NN);
const h=[[0,src]];dist[src]=0;
const push=x=>{h.push(x);let k=h.length-1;while(k>0){const q=(k-1)>>1;if(h[q][0]<=h[k][0])break;[h[q],h[k]]=[h[k],h[q]];k=q}};
const pop=()=>{const t=h[0],l=h.pop();if(h.length){h[0]=l;let k=0;for(;;){const a=2*k+1,b=a+1;let m=k;if(a<h.length&&h[a][0]<h[m][0])m=a;if(b<h.length&&h[b][0]<h[m][0])m=b;if(m===k)break;[h[m],h[k]]=[h[k],h[m]];k=m}}return t};
while(h.length){const[d,u]=pop();if(d>dist[u])continue;for(const[v,i,rv]of ADJ[u]){const c=cost(i,rv,ignore);if(!isFinite(c))continue;if(d+c<dist[v]){dist[v]=d+c;prev[v]=u;pe[v]=i;pr[v]=rv;push([d+c,v])}}}
return{dist,prev,pe,pr}}
function pathTo(D,t){if(!isFinite(D.dist[t]))return null;const edges=[],dirs=[];let x=t;while(D.prev[x]>=0){edges.unshift(D.pe[x]);dirs.unshift(D.pr[x]);x=D.prev[x]}
let m=0;edges.forEach(i=>m+=E[i].len);return{t:D.dist[t],edges,dirs,m}}

// ---------- SVG map ----------
const svg=document.getElementById("map"),NS="http://www.w3.org/2000/svg";
const el=(tag,at,parent)=>{const n=document.createElementNS(NS,tag);for(const k in at)n.setAttribute(k,at[k]);if(parent)parent.appendChild(n);return n};
const pathD=pts=>"M"+pts.map(p=>p[0]+" "+p[1]).join("L");
let vb={x:CX0,y:CY0,w:CX1-CX0,h:CY1-CY0};const VB0={...vb};
function aspect(){const r=svg.getBoundingClientRect();return r.width>0?r.height/r.width:VB0.h/VB0.w}
let L={},roadEls=[],hitEls=[],susEls=[];
function buildMap(){svg.innerHTML="";svg.setAttribute("viewBox",`${vb.x} ${vb.y} ${vb.w} ${vb.h}`);
const defs=el("defs",{},svg);const cp=el("clipPath",{id:"bclip"},defs);el("path",{d:pathD(dec(MAP.boundary))+"Z"},cp);
el("rect",{x:-2000,y:-2000,width:8000,height:8000,fill:"var(--outside)"},svg);
el("path",{d:pathD(dec(MAP.boundary))+"Z",fill:"var(--bg)",stroke:"none"},svg);
L.water=el("g",{},svg);L.sus=el("g",{},svg);L.case=el("g",{},svg);L.road=el("g",{},svg);L.bnd=el("g",{},svg);L.route=el("g",{"pointer-events":"none"},svg);L.lab=el("g",{"pointer-events":"none"},svg);L.hit=el("g",{},svg);L.mark=el("g",{"pointer-events":"none"},svg);
MAP.water.forEach(([k,n,g])=>el("path",{d:pathD(dec(g)),fill:"none",stroke:"var(--water)","stroke-width":k==="river"?9:4,"vector-effect":"non-scaling-stroke","stroke-linecap":"round","stroke-linejoin":"round"},L.water));
el("path",{d:pathD(dec(MAP.boundary))+"Z",fill:"none",stroke:"var(--muted)","stroke-width":1.5,"stroke-dasharray":"7 5","vector-effect":"non-scaling-stroke"},L.bnd);
const order=E.map((e,i)=>i).sort((a,b)=>E[b].t-E[a].t);
order.forEach(i=>{const e=E[i],d=pathD(e.pts),w=WPX[e.t];
susEls[i]=el("path",{d,fill:"none",stroke:"var(--sus)","stroke-width":0,"stroke-linecap":"round","vector-effect":"non-scaling-stroke",opacity:0},L.sus);
if(e.t<9)el("path",{d,fill:"none",stroke:"var(--casing)","stroke-width":w+2.5,"stroke-linecap":"round","stroke-linejoin":"round","vector-effect":"non-scaling-stroke"},L.case);
roadEls[i]=el("path",{d,fill:"none",stroke:"var(--road)","stroke-width":w,"stroke-linecap":"round","stroke-linejoin":"round","vector-effect":"non-scaling-stroke"},L.road);
hitEls[i]=el("path",{d,fill:"none",stroke:"transparent","stroke-width":16,"vector-effect":"non-scaling-stroke","data-i":i,class:"seg"},L.hit)});
// street labels: longest piece of each bigger street
const best={};E.forEach((e,i)=>{if(!e.named||e.t>7)return;const tot=(best[e.name]?.tot||0)+e.len;if(!best[e.name]||e.len>E[best[e.name].i].len)best[e.name]={i,tot};else best[e.name].tot=tot});
let k=0;for(const nm in best){const{i,tot}=best[nm],e=E[i];if(e.len<160||(e.t>3&&tot<300))continue;
let pts=e.pts;if(pts[pts.length-1][0]<pts[0][0])pts=[...pts].reverse();const id="lp"+(k++);el("path",{id,d:pathD(pts)},defs);
const t=el("text",{class:"slab","text-anchor":"middle",dy:"0.35em"},L.lab);const tp=el("textPath",{href:"#"+id,startOffset:"50%"},t);tp.textContent=nm}
// places
P.forEach((p,j)=>{if(p[1]!=="s"&&p[1]!=="h"&&p[1]!=="g")return;const left=p[2]>2150||p[0]==="Alangilan Senior High School";const g=el("g",{class:"pl","data-k":p[1],transform:`translate(${p[2]},${p[3]})`},L.mark);if(left)g.dataset.left=1;
el("circle",{r:1,class:"pic"},g);const t=el("text",{class:"plab","text-anchor":left?"end":"start"},g);t.textContent=p[1]==="h"?"✚ "+p[0]:p[1]==="s"?"⌂ "+p[0]:p[0]})}
function upp(){const r=svg.getBoundingClientRect();return vb.w/Math.max(1,r.width)}
function applyView(){vb.h=vb.w*aspect();svg.setAttribute("viewBox",`${vb.x} ${vb.y} ${vb.w} ${vb.h}`);const u=upp(),pk=1000/u;/* screen px per km */
svg.style.setProperty("--u",u);L.lab.setAttribute("font-size",11*u);L.lab.setAttribute("stroke-width",3.2*u);L.lab.style.display=pk<420?"none":"";
L.mark.querySelectorAll(".pl").forEach(g=>{g.querySelector("circle").setAttribute("r",(g.dataset.k==="s"?6:5)*u);const t=g.querySelector("text");t.setAttribute("font-size",11.5*u);t.setAttribute("x",(g.dataset.left?-9:9)*u);t.setAttribute("y",4*u);t.setAttribute("stroke-width",3.2*u);t.style.display=pk<(g.dataset.k==="s"?230:380)?"none":""});
L.mark.querySelectorAll(".pin").forEach(g=>{const[x,y]=g.dataset.xy.split(",");g.setAttribute("transform",`translate(${x},${y}) scale(${u})`)})}
function updateMap(r0,r1){E.forEach((e,i)=>{const s=state(i),r=roadEls[i],w=WPX[e.t];
if(s){r.setAttribute("stroke",DC[s.d]);r.setAttribute("stroke-width",s.kind==="pred"?Math.max(w,3):Math.max(w,5.5));r.setAttribute("stroke-dasharray",s.kind==="unconf"?"9 6":s.kind==="pred"?"3 4":"");r.setAttribute("opacity",s.kind==="pred"?.8:1)}
else{r.setAttribute("opacity",1);r.setAttribute("stroke",e.t>=9?"var(--foot)":"var(--road)");r.setAttribute("stroke-width",w);r.setAttribute("stroke-dasharray",e.t>=9?"2 4":"")}
const sh=showSus&&e.sus>=2;susEls[i].setAttribute("stroke-width",sh?(e.sus===3?16:11):0);susEls[i].setAttribute("opacity",sh?(e.sus===3?.5:.3):0)});
L.route.innerHTML="";
const line=r=>r.edges.map((i,k)=>{const p=r.dirs[k]?[...E[i].pts].reverse():E[i].pts;return pathD(p)}).join("");
if(r0&&r1&&r0.edges.join()!==r1.edges.join())el("path",{d:line(r0),fill:"none",stroke:"var(--ghost)","stroke-width":3,"stroke-dasharray":"2 7","stroke-linecap":"round","vector-effect":"non-scaling-stroke"},L.route);
if(r1){el("path",{d:line(r1),fill:"none",stroke:"var(--accent)","stroke-width":9,"stroke-linecap":"round","stroke-linejoin":"round",opacity:.3,"vector-effect":"non-scaling-stroke"},L.route);
el("path",{d:line(r1),fill:"none",stroke:"var(--accent)","stroke-width":4.5,"stroke-dasharray":"12 12","stroke-linecap":"round","stroke-linejoin":"round",class:"flow","vector-effect":"non-scaling-stroke"},L.route)}
if(sel!==null)el("path",{d:pathD(E[sel].pts),fill:"none",stroke:"var(--text)","stroke-opacity":".35","stroke-width":18,"stroke-linecap":"round","vector-effect":"non-scaling-stroke"},L.route);
L.mark.querySelectorAll(".pin").forEach(n=>n.remove());
[[from,"A","var(--accent)"],[to,"B","var(--text)"]].forEach(([s,t,c])=>{const x=NX(s.node),y=NY(s.node);const g=el("g",{class:"pin","data-xy":x+","+y},L.mark);
el("path",{d:"M0 0C-3-6-11-10-11-18A11 11 0 1 1 11-18C11-10 3-6 0 0Z",fill:c,stroke:"var(--panel)","stroke-width":2},g);const tx=el("text",{y:-14,"text-anchor":"middle","font-size":12,"font-weight":700,fill:"var(--panel)"},g);tx.textContent=t});
applyView()}

// ---------- pan / zoom / tap ----------
function toMap(cx,cy){const r=svg.getBoundingClientRect();return[vb.x+(cx-r.left)/r.width*vb.w,vb.y+(cy-r.top)/r.height*vb.h]}
function zoomAt(f,cx,cy){const[mx,my]=toMap(cx,cy);let w=Math.min(VB0.w*1.3,Math.max(180,vb.w/f));const s=w/vb.w;vb={x:mx-(mx-vb.x)*s,y:my-(my-vb.y)*s,w,h:vb.h*s};clampView();applyView()}
function clampView(){vb.x=Math.min(Math.max(vb.x,CX0-vb.w*.5),CX1-vb.w*.5);vb.y=Math.min(Math.max(vb.y,CY0-vb.h*.5),CY1-vb.h*.5)}
function zoomBtn(f){const r=svg.getBoundingClientRect();zoomAt(f,r.left+r.width/2,r.top+r.height/2)}
function resetView(){const A=aspect(),cw=VB0.w,ch=VB0.h;let w=cw;if(w*A<ch)w=ch/A;vb={x:CX0+cw/2-w/2,y:CY0+ch/2-w*A/2,w,h:w*A};applyView()}
function fitTo(xs,ys,pad=120){const x0=Math.min(...xs)-pad,x1=Math.max(...xs)+pad,y0=Math.min(...ys)-pad,y1=Math.max(...ys)+pad;const ar=aspect();let w=Math.max(x1-x0,(y1-y0)/ar,300);vb={x:(x0+x1)/2-w/2,y:(y0+y1)/2-w*ar/2,w,h:w*ar};applyView()}
svg.addEventListener("wheel",ev=>{ev.preventDefault();zoomAt(Math.exp(-ev.deltaY*.0015),ev.clientX,ev.clientY)},{passive:false});
const ptr=new Map();let drag=null;
svg.addEventListener("pointerdown",ev=>{ptr.set(ev.pointerId,[ev.clientX,ev.clientY]);svg.setPointerCapture(ev.pointerId);
if(ptr.size===1)drag={x:ev.clientX,y:ev.clientY,vb:{...vb},moved:false,target:ev.target};else if(drag){drag.moved=true;const[a,b]=[...ptr.values()];drag.pinch={d:Math.hypot(a[0]-b[0],a[1]-b[1]),vb:{...vb},c:[(a[0]+b[0])/2,(a[1]+b[1])/2]}}});
svg.addEventListener("pointermove",ev=>{if(!ptr.has(ev.pointerId)||!drag)return;ptr.set(ev.pointerId,[ev.clientX,ev.clientY]);const r=svg.getBoundingClientRect();
if(ptr.size===2&&drag.pinch){const[a,b]=[...ptr.values()],d=Math.hypot(a[0]-b[0],a[1]-b[1]);vb={...drag.pinch.vb};zoomAt(d/drag.pinch.d,drag.pinch.c[0],drag.pinch.c[1]);return}
const dx=ev.clientX-drag.x,dy=ev.clientY-drag.y;if(Math.hypot(dx,dy)>6)drag.moved=true;if(drag.moved){vb.x=drag.vb.x-dx/r.width*vb.w;vb.y=drag.vb.y-dy/r.height*vb.h;clampView();applyView()}});
const endPtr=ev=>{if(!ptr.has(ev.pointerId))return;ptr.delete(ev.pointerId);if(ptr.size===0&&drag){if(!drag.moved)tap(drag.target,ev.clientX,ev.clientY);drag=null}else if(drag)drag.pinch=null};
svg.addEventListener("pointerup",endPtr);svg.addEventListener("pointercancel",ev=>{ptr.delete(ev.pointerId);drag=null});
function nearestNode(x,y,carOnly){let b=-1,bd=Infinity;for(let i=0;i<NN;i++){if(carOnly&&!CAR.has(i))continue;const d=(NX(i)-x)**2+(NY(i)-y)**2;if(d<bd){bd=d;b=i}}return b}
function tap(target,cx,cy){const[x,y]=toMap(cx,cy);
if(pick){const n=nearestNode(x,y,veh!=="walk");const s={node:n,label:"Point on map",p:-1};const near=E.find(e=>e.u===n||e.v===n);if(near)s.label="Point on "+near.name;if(pick==="from")from=s;else to=s;pick=null;render();return}
const i=target&&target.dataset&&target.dataset.i;if(i!==undefined){sel=+i;render();if(innerWidth<860)document.getElementById("seg").scrollIntoView({behavior:"smooth",block:"nearest"})}}

// ---------- panels ----------
function groups(r){const out=[];r.edges.forEach(i=>{const e=E[i],key=e.named?e.name:UN[e.t];const last=out[out.length-1];if(last&&last.k===key)last.m+=e.len;else out.push({k:key,n:e.name,m:e.len})});return out.filter((g,k)=>g.m>=15||k===0||k===out.length-1)}
const fmtM=m=>m<1000?Math.round(m/10)*10+" m":(m/1000).toFixed(1)+" km";
function placeOpts(cur){const grp=[["s","Possible safe places"],["h","Hospitals"],["g","Police / fire"],["l","Landmarks"],["r","Subdivisions & compounds"]];
return (cur.p<0?`<option value="-1">${esc(cur.label)}</option>`:"")+grp.map(([k,t])=>`<optgroup label="${t}">${P.map((p,j)=>p[1]===k?`<option value="${j}">${esc(p[0])}</option>`:"").join("")}</optgroup>`).join("")}
function setPlace(which,j){j=+j;if(j<0)return;const s={node:P[j][4],label:P[j][0],p:j};if(which==="from")from=s;else to=s;render()}
function nearestSafe(){const D=dijkstra(from.node,false);let b=-1,bt=Infinity;P.forEach((p,j)=>{if(p[1]==="s"&&p[4]!==from.node&&D.dist[p[4]]<bt){bt=D.dist[p[4]];b=j}});
if(b<0){sysMsg("No reachable safe place for "+V[veh][0].toLowerCase()+" right now. Stay where you are if it is safe and call the CDRRMO.");drawMsg();return}to={node:P[b][4],label:P[b][0],p:b};render();fitRoute()}
function fitRoute(){const r=route(false);if(!r)return;const xs=[],ys=[];r.edges.forEach(i=>E[i].pts.forEach(p=>{xs.push(p[0]);ys.push(p[1])}));fitTo(xs,ys)}
function swapTrip(){[from,to]=[to,from];render()}
function route(ignore){if(from.node===to.node)return null;return pathTo(dijkstra(from.node,ignore),to.node)}
function drawTrip(r0,r1){
let h=`<h2>Trip</h2><div class="row" id="veh"></div><div class="grid2"><div><label for="f">From <b style="color:var(--accent)">A</b></label><select id="f" onchange="setPlace('from',this.value)">${placeOpts(from)}</select></div><div><label for="t">To <b>B</b></label><select id="t" onchange="setPlace('to',this.value)">${placeOpts(to)}</select></div></div>
<div class="row" style="margin-top:8px"><button class="dz" aria-pressed="${pick==="from"}" onclick="pick=pick==='from'?null:'from';render()">Pick A on map</button><button class="dz" aria-pressed="${pick==="to"}" onclick="pick=pick==='to'?null:'to';render()">Pick B on map</button><button class="dz" onclick="swapTrip()" aria-label="Swap start and destination">⇅</button><button class="dz" onclick="nearestSafe()">Nearest safe place</button></div>`;
if(pick)h+=`<div class="warn" style="border-left-color:var(--accent);background:color-mix(in srgb,var(--accent) 12%,transparent)">Tap the map to set ${pick==="from"?"the start (A)":"the destination (B)"}.</div>`;
if(from.node===to.node)h+=`<p class="muted">Pick two different places.</p>`;
else if(!r1)h+=`<div class="warn bad"><b>No passable route for ${V[veh][0].toLowerCase()}.</b> Every path is blocked or not allowed. Stay where you are if it is safe and contact the BDRRMC or CDRRMO.</div>`;
else{h+=`<p style="margin:12px 0 2px"><span class="big">${r1.t<1?"<1":Math.round(r1.t)}</span> <b>min</b> <span class="muted">${V[veh][0]} · ${fmtM(r1.m)}</span></p>`;
const g=groups(r1);h+=`<ol class="steps">${g.map(s=>`<li>${esc(s.n)} <span class="muted">${fmtM(s.m)}</span></li>`).join("")}</ol>`;
if(r0&&r0.edges.join()!==r1.edges.join()){const bl=[...new Set(r0.edges.filter(i=>state(i)).map(i=>E[i].name+" ("+DN[state(i).d].toLowerCase()+(state(i).kind==="pred"?", predicted":"")+")"))].slice(0,5);
const dt=Math.round(r1.t-r0.t);h+=`<div class="warn"><b>Rerouted</b>, ${dt>=1?"+"+dt+" min versus":"about the same time as"} the usual route.${bl.length?` Avoiding ${esc(bl.join(", "))}.`:""}</div>`}
const deep=[...new Set(r1.edges.filter(i=>{const s=state(i);return s&&!isFinite(V[veh][2][s.d])}).map(i=>E[i].name+" ("+DN[state(i).d].toLowerCase()+(state(i).kind==="pred"?", predicted":", unconfirmed")+")"))];
if(deep.length)h+=`<div class="warn bad"><b>Possibly too deep for ${V[veh][0].toLowerCase()}:</b> ${esc(deep.slice(0,4).join("; "))}. This is the least risky way through, but check the water before you go, or wait it out somewhere safe.</div>`;
const risky=[...new Set(r1.edges.filter(i=>{const s=state(i);return s&&isFinite(V[veh][2][s.d])}).map(i=>{const s=state(i);return E[i].name+": "+DN[s.d].toLowerCase()+(s.kind==="pred"?" (predicted)":s.kind==="unconf"?" (unconfirmed)":"")}))];
if(risky.length)h+=`<div class="warn">Passable but may be flooded: ${esc(risky.slice(0,6).join("; "))}${risky.length>6?"; …":""}. Go slowly and turn back if water is higher than expected.</div>`}
document.getElementById("trip").innerHTML=h;
document.getElementById("f").value=from.p;document.getElementById("t").value=to.p;
document.getElementById("veh").innerHTML=Object.keys(V).map(k=>`<button aria-pressed="${k===veh}" onclick="veh='${k}';render()">${V[k][0]}</button>`).join("")}
function drawSeg(){const el=document.getElementById("seg");
if(sel===null){el.innerHTML=`<h2>Report a flooded road</h2><p class="muted" style="margin:0">Tap any road on the map, or find a street:</p>${streetPicker()}`;return}
const e=E[sel],r=rep[sel],s=state(sel),eu=MAP.elev[e.u],ev=MAP.elev[e.v];
el.innerHTML=`<h2>${esc(e.name)}</h2><div class="muted">${TN[e.t]} · ${fmtM(e.len)}${e.f&1?" · one-way":""}${e.f&2?" · bridge":""}${e.t>=9?" · walking only":e.t===8?" · no cars or trucks":""}</div>
<div class="muted">Ground ≈ ${Math.min(eu,ev)}–${Math.max(eu,ev)} m above sea level · <span style="color:${e.sus>=2?"var(--d3)":"inherit"}">${SUSN[e.sus]}</span> (terrain estimate)</div>
<p style="margin:8px 0"><b>${r?DN[r.d]:s?DN[s.d]+" (predicted for "+RAIN[rain][0].toLowerCase()+")":"No flood reported"}</b>${r?` <span class="muted">${r.trusted?"verified by official":r.c>=2?"confirmed by "+r.c+" residents":r.c+" of 2 confirmations"}</span>`:""}</p>
<div class="row">${DN.map((n,d)=>`<button class="dz" aria-pressed="${r?r.d===d:d===0&&!s}" onclick="report(${d})">${n}</button>`).join("")}</div>
${r&&!conf(r)?`<div class="row" style="margin-top:8px"><button class="dz" onclick="rep[${sel}].c++;render()">I see it too (+1)</button></div>`:""}
${e.named&&r?`<div class="row" style="margin-top:8px"><button class="dz" onclick="report(${r.d},true)">Apply to all of ${esc(e.name)}</button></div>`:""}
<div class="row" style="margin-top:8px"><button class="dz" onclick="sel=null;render()">Done</button></div>${streetPicker()}`}
function streetPicker(){return `<label for="sp">Find a street</label><select id="sp" onchange="findStreet(this.value)"><option value="">Choose a street…</option>${MAP.names.map(n=>`<option>${esc(n)}</option>`).join("")}</select>`}
function findStreet(n){if(!n)return;const ids=E.map((e,i)=>e.name===n?i:-1).filter(i=>i>=0);if(!ids.length)return;
sel=ids.reduce((a,b)=>E[b].len>E[a].len?b:a);const xs=[],ys=[];ids.forEach(i=>E[i].pts.forEach(p=>{xs.push(p[0]);ys.push(p[1])}));render();fitTo(xs,ys)}
function report(d,all){const ids=all?E.map((e,i)=>e.name===E[sel].name?i:-1).filter(i=>i>=0):[sel];
ids.forEach(i=>{if(d===0){delete rep[i]}else{const r=rep[i];if(!all&&r&&r.d===d&&mode==="resident")r.c++;else rep[i]={d,c:1,trusted:mode==="official"}}});
sysMsg(E[sel].name+(all?" (whole street)":"")+": "+(d?DN[d].toLowerCase():"cleared")+", reported by "+(mode==="official"?"official":"resident"));render()}
function drawRain(){document.getElementById("rain").innerHTML=`<h2>Rain level</h2><div class="row">${RAIN.map((r,k)=>`<button aria-pressed="${rain===k}" onclick="rain=${k};render()">${r[0]}</button>`).join("")}</div>
<p class="muted" style="margin:8px 0 0">${rain?`Low-lying roads near the Balagtas River and creeks are treated as <b>possibly flooded</b> (dotted) until someone reports the real depth.`:"Choose a rain level to predict which low-lying roads are likely to flood."}</p>
<label style="display:flex;gap:8px;align-items:center;margin-top:10px;color:var(--text);font-size:.92rem"><input type="checkbox" style="width:auto" ${showSus?"checked":""} onchange="showSus=this.checked;render()"> Shade flood-prone roads</label>`}

// ---------- messages & CDRRMO report (unchanged features) ----------
const esc=s=>String(s).replace(/[&<>"]/g,c=>({"&":"&amp;","<":"&lt;",">":"&gt;",'"':"&quot;"}[c]));
const tm=()=>new Date().toLocaleTimeString([],{hour:"2-digit",minute:"2-digit"});
let msgs=[{w:"Barangay tanod",role:"official",x:"Sample message: Mag-ingat po sa mga daan malapit sa Balagtas River kapag malakas ang ulan.",t:"06:10"}],ch="chat",tix=[],tn=1001;
const ADV=[{w:"CDRRMO (sample)",x:"Sample advisory: Monitor PAGASA bulletins. Prepare go-bags and know your nearest evacuation center.",t:"05:30"},{w:"CDRRMO (sample)",x:"Sample advisory: Avoid crossing flooded roads. Turn around, don’t drown.",t:"05:45"}];
function sysMsg(x){msgs.push({w:"Daang Ligtas",sys:1,x,t:tm()})}
function drawMsg(){document.getElementById("tabs").innerHTML=[["chat","Barangay chat"],["adv","CDRRMO advisories"]].map(c=>`<button aria-pressed="${ch===c[0]}" onclick="ch='${c[0]}';drawMsg()">${c[1]}</button>`).join("");
const Lm=ch==="chat"?msgs:ADV,m=document.getElementById("msgs");m.innerHTML=Lm.map(x=>`<div class="m ${x.sys?"sys":""}"><b>${esc(x.w)}</b>${x.role==="official"?' <span class="tag">official</span>':""} <span class="muted">${x.t}</span><div>${esc(x.x)}</div></div>`).join("");m.scrollTop=m.scrollHeight;document.getElementById("cin").style.display=ch==="chat"?"flex":"none"}
function send(){const i=document.getElementById("mi"),v=i.value.trim();if(!v)return;msgs.push({w:mode==="official"?"Barangay official":"You (resident)",role:mode,x:v,t:tm()});i.value="";drawMsg()}
const gv=id=>document.getElementById(id).value.trim();
function fillLoc(){if(sel===null)return;const e=E[sel];document.getElementById("rl").value=e.name+", Alangilan";const r=rep[sel];if(r&&!gv("rd"))document.getElementById("rd").value="Road is "+DN[r.d].toLowerCase()+"."}
function buildText(id){const fl=[...new Set(Object.keys(rep).map(i=>E[i].name+" ("+DN[rep[i].d].toLowerCase()+")"))];
return ["DAANG LIGTAS REPORT "+id,"Type: "+gv("rt"),"Location: "+gv("rl")+", Brgy. Alangilan, Batangas City","People affected: "+(gv("rn")||"unknown"),"Details: "+(gv("rd")||"none"),fl.length?"Flooded roads on map: "+fl.join(", "):"","Reporter: "+(gv("rm")||"unnamed")+" "+gv("rp"),"Time: "+new Date().toLocaleString()].filter(Boolean).join("\n")}
function submitRep(){if(!gv("rl")){document.getElementById("tickets").innerHTML=`<div class="warn">Add where it happened first.</div>`+tixHtml();document.getElementById("rl").focus();return}
const id="DL-"+tn++,tx=buildText(id);tix.unshift({id,tx,t:tm(),type:gv("rt")});sysMsg("Report "+id+" logged for CDRRMO: "+gv("rt")+" at "+gv("rl"));drawRep();drawMsg()}
function copyRep(){const tx=buildText("DRAFT"),ta=document.createElement("textarea");ta.value=tx;ta.setAttribute("readonly","");ta.style.cssText="position:fixed;opacity:0";document.body.appendChild(ta);ta.select();let ok=false;try{ok=document.execCommand("copy")}catch(e){}ta.remove();
document.getElementById("tickets").innerHTML=`<div class="tk">${ok?"Copied. Paste it into SMS or Messenger.":"Copy blocked here. Select the text below:"}<pre style="white-space:pre-wrap;margin:6px 0 0;font:inherit">${esc(tx)}</pre></div>`+tixHtml()}
function tixHtml(){return tix.map(t=>`<div class="tk"><b>${t.id}</b> · ${esc(t.type)} · ${t.t}<div class="muted">Status: logged on this device. This demo does not transmit it. Call the CDRRMO or send the copied text.</div></div>`).join("")}
function drawRep(){document.getElementById("tickets").innerHTML=tixHtml()}
function drawModes(){document.getElementById("modes").innerHTML=[["resident","Resident"],["official","Barangay official"]].map(m=>`<button aria-pressed="${mode===m[0]}" onclick="mode='${m[0]}';render()">${m[1]}</button>`).join("")}

// ---------- scenario ----------
function scenario(){rep={};rain=2;veh="tricycle";
const s=placeIdx("Camella Batangas"),t=placeIdx("Alangilan Barangay Hall");from={node:P[s][4],label:P[s][0],p:s};to={node:P[t][4],label:P[t][0],p:t};
// put verified reports on the two most flood-prone stretches of today's usual route, plus resident reports nearby
const r=route(true);if(r){const cand=r.edges.filter(i=>E[i].t<9&&E[i].sus>=1).sort((a,b)=>E[b].sus-E[a].sus||E[b].len-E[a].len);
const add=[[3,true],[2,false]];for(const i of cand){if(!add.length)break;const[d,tr]=add[0];rep[i]={d,c:1,trusted:tr};
if(route(false))add.shift();else delete rep[i]}}// only flood stretches that still leave a way through
sysMsg("Typhoon scenario loaded (simulated): rain set to typhoon, sample flood reports added.");sel=null;render();fitRoute()}
function resetAll(){rep={};sel=null;rain=0;render()}

function render(){const r1=route(false),r0=route(true);updateMap(r0,r1);drawTrip(r0,r1);drawSeg();drawRain();drawModes();drawMsg()}
buildMap();render();resetView();addEventListener("resize",()=>{const cx=vb.x+vb.w/2,cy=vb.y+vb.h/2;vb.h=vb.w*aspect();vb.x=cx-vb.w/2;vb.y=cy-vb.h/2;applyView()});
