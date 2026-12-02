/* Apex Detailing: site script.
   Settings the owner fills in are at the top. Everything else is the live wrap
   preview, the quote form and the "Our work" gallery. */

/* Quote form. Paste your form service URL here, for example a Formspree
   endpoint like "https://formspree.io/f/abcdwxyz", or "/" for Netlify Forms.
   Leave it empty and the form tells visitors to call or text instead.
   TODO(owner): choose a form service and set this (see DEPLOY.md). */
const FORM_ENDPOINT = "";

/* Instagram. TODO(owner): set both once the account exists,
   e.g. "https://www.instagram.com/yourhandle/" and "@yourhandle". */
const INSTAGRAM_URL = "";
const INSTAGRAM_HANDLE = "";

/* "Our work" gallery. Add one entry per job, newest first. Each entry shows a
   before/after slider. Put the photos in img/work/ (about 1200 x 800, JPEG or WebP).
   Example:
   { title: "Full detail, 2019 Honda Civic",
     before: "img/work/civic-before.jpg", after: "img/work/civic-after.jpg",
     alt: "Grey Honda Civic hood" }
   Leave it empty until you have real photos of your own work. */
const WORK = [];

{
const $=id=>document.getElementById(id);
const PHONE="(681) 297-7706",SMS="+16812977706";
const colours=[["Kerb red","#c8102e"],["Satin black","#1c1d20"],["Nardo grey","#878b8e"],["Ocean blue","#1f5fa8"],["British racing green","#1e4a37"],["Sunburst yellow","#f2b705"],["Pearl white","#eef0f2"],["Gunmetal","#33383d"],["Chalk","#cfccc2"],["Battleship grey","#5d6469"],["Burgundy","#6b1427"],["Candy orange","#e2561b"],["Miami blue","#00a3d9"],["Midnight purple","#3b1f55"],["Teal","#0e7c80"],["Army green","#4b5323"],["Lime green","#8cc63f"],["Bronze","#8a6236"],["Rose gold","#c98f7f"],["Hot pink","#e0457b"],["Baby blue","#9cc7e8"],["Silver","#b9bec4"]];
/* id, label, contrast, highlight, reflection on dark paint, price factor, hint */
const films=[["gloss","Gloss",1,.9,.4,1,"Deep shine, like fresh paint"],["satin","Satin",.8,.35,.2,1.07,"Soft sheen that hides small marks"],["matte","Matte",.55,.05,.05,1.14,"Flat, no reflections at all"],["metallic","Metallic",1.05,.8,.35,1.1,"Fine metal flake that sparkles in the sun"],["shift","Colour shift",1,.85,.35,1.4,"Changes colour as you walk around the car"],["chrome","Chrome",1,.9,0,2.2,"Mirror finish. Often used on accents"],["carbon","Carbon fibre",1,.5,.2,1.25,"Woven carbon look, mostly for roofs, hoods and mirrors"]];
const covers=[["full","Full wrap",2800,0],["roof","Roof",350,1],["hood","Hood",350,2],["stripes","Racing stripes",450,4],["mirrors","Mirrors",150,3],["delete","Chrome delete",395,-1]];
const bases=[["White","#ffffff"],["Silver","#b9bec4"],["Black","#151618"],["Grey","#6b7075"],["Red","#a3121e"],["Blue","#1d4f91"]];
const tints=[["5%","Limo",-.68],["20%","Dark",-.42],["35%","Medium",0],["50%","Light",.28],["None","Factory glass",.55]];
const st={c:0,f:"satin",cov:new Set(["full"]),b:0,t:2};
const money=n=>"$"+n.toLocaleString("en-US");
const rgb=h=>[1,3,5].map(i=>parseInt(h.slice(i,i+2),16)/255);
const hue=(h,deg)=>{let [r,g,b]=rgb(h);const mx=Math.max(r,g,b),mn=Math.min(r,g,b),l=(mx+mn)/2,d=mx-mn;let H=0,S=d?d/(1-Math.abs(2*l-1)):0;if(d){H=mx===r?((g-b)/d)%6:mx===g?(b-r)/d+2:(r-g)/d+4;H*=60}H=(H+deg+360)%360;S=Math.max(S,.55);const L=Math.min(Math.max(l,.3),.6);const C=(1-Math.abs(2*L-1))*S,X=C*(1-Math.abs((H/60)%2-1)),m=L-C/2;const [a,b2,c]=H<60?[C,X,0]:H<120?[X,C,0]:H<180?[0,C,X]:H<240?[0,X,C]:H<300?[X,0,C]:[C,0,X];return [a+m,b2+m,c+m]};

$("sw").innerHTML=colours.map((c,i)=>`<button type="button" data-i="${i}" title="${c[0]}" aria-label="${c[0]}" style="background:${c[1]}"></button>`).join("");
$("fin").innerHTML=films.map(f=>`<button type="button" data-f="${f[0]}">${f[1]}</button>`).join("");
$("cov").innerHTML=covers.map(c=>`<button type="button" data-c="${c[0]}">${c[1]}</button>`).join("");
$("base").innerHTML=bases.map((b,i)=>`<option value="${i}">${b[0]}</option>`).join("");

/* ---- live wrap preview ---- */
const cv=$("cv"),ctx=cv.getContext("2d",{willReadFrequently:true});
let D=null;
const load=src=>new Promise((ok,no)=>{const i=new Image();i.onload=()=>ok(i);i.onerror=no;i.src=src});
/* throws a SecurityError if the browser treats the image as cross-origin */
const pixels=img=>{const c=document.createElement("canvas");c.width=img.width;c.height=img.height;const x=c.getContext("2d");x.drawImage(img,0,0);return x.getImageData(0,0,c.width,c.height).data};
const ss=(a,b,x)=>{const t=Math.min(1,Math.max(0,(x-a)/(b-a)));return t*t*(3-2*t)};
/* Shade one paint pixel into O: c0,c1,c2 colour, s shade (1 = mid body), L original lightness.
   Written with scalars (no per-pixel arrays) so a full recolour stays well under 50 ms. */
const O=new Float64Array(3);
const shade=(c0,c1,c2,f,s,L,i,x,y)=>{
  const id=f[0];let a,b,c;
  if(id==="chrome"){const t=ss(.7,1.12,s);a=c0*.1+(c0+(1-c0)*.6-c0*.1)*t;b=c1*.1+(c1+(1-c1)*.6-c1*.1)*t;c=c2*.1+(c2+(1-c2)*.6-c2*.1)*t}
  else if(id==="carbon"){const w=((Math.floor((x+y)/4)+Math.floor((x-y)/4))&1)?.15:.075;a=w*s;b=w*s;c=w*1.05*s}
  else{const s2=1+(s-1)*f[2];const r=Math.pow(Math.max(0,s2-.72)/.4,2)*f[4];a=c0*s2+(1-c0)*r;b=c1*s2+(1-c1)*r;c=c2*s2+(1-c2)*r}
  if(id==="metallic"&&D.noise[i]>.982){a=a+.35*s;b=b+.35*s;c=c+.35*s}
  const h=ss(.86,.985,L)*f[3];
  O[0]=a+(1-a)*h;O[1]=b+(1-b)*h;O[2]=c+(1-c)*h;
};
/* Only pixels with paint or glass (D.act) change; the rest were copied once at load. */
const draw=()=>{
  if(!D)return;
  const t0=performance.now();
  const f=films.find(x=>x[0]===st.f),cov=st.cov,full=cov.has("full");
  const on=[full,false,false,false,false,false];for(const x of covers)if(cov.has(x[0])&&x[3]>0)on[x[3]]=true;
  const c=rgb(colours[st.c][1]),c2=hue(colours[st.c][1],80),base=rgb(bases[st.b][1]),baseOn=st.b>0,glossF=films[0],shift=f[0]==="shift";
  const tf=tints[st.t][2],W=D.w,H=D.h,o=D.out,src=D.src,mp=D.map,act=D.act,Ls=D.L;
  for(let n=0;n<act.length;n++){
    const i=act[n],p=i*4,x=i%W,y=(i-x)/W;
    let r=src[p]/255,g=src[p+1]/255,b=src[p+2]/255;
    const w=mp[p]/255,gl=mp[p+2]/255;
    if(w>0){
      const L=Ls[i],s=Math.min(1.3,Math.max(.2,1+(L-.8)*2.6)),reg=Math.round(mp[p+1]/40);
      let col=false;
      if(full||on[reg]){
        if(shift){const k=ss(.1,.95,x/W+(y/H)*.25);shade(c[0]+(c2[0]-c[0])*k,c[1]+(c2[1]-c[1])*k,c[2]+(c2[2]-c[2])*k,f,s,L,i,x,y)}
        else shade(c[0],c[1],c[2],f,s,L,i,x,y);
        col=true}
      else if(baseOn){shade(base[0],base[1],base[2],glossF,s,L,i,x,y);col=true}
      if(col){r+=(O[0]-r)*w;g+=(O[1]-g)*w;b+=(O[2]-b)*w}
    }
    if(gl>0&&tf){if(tf<0){const k=1+tf*gl;r*=k;g*=k;b*=k}else{const k=tf*gl,L=Ls[i];r+=(.62+.3*L-r)*k;g+=(.68+.3*L-g)*k;b+=(.74+.3*L-b)*k}}
    o[p]=r*255;o[p+1]=g*255;o[p+2]=b*255;
  }
  ctx.putImageData(D.img,0,0);
  /* render time, readable with performance.getEntriesByName("apex-recolour") */
  performance.measure("apex-recolour",{start:t0,end:performance.now()});
};
let raf=0;const queue=()=>{if(!raf)raf=requestAnimationFrame(()=>{raf=0;draw()})};
/* Fallback: if the photo can't be read (no canvas, cross-origin taint, failed load),
   hide the canvas and leave the plain photo showing. Prices still update. */
const fallback=()=>{D=null;cv.hidden=true;cv.classList.remove("ready")};
const carImg=$("carSrc");
Promise.all([load(carImg.currentSrc||carImg.src),load("img/maps.png")]).then(([a,m])=>{
  const src=pixels(a),map=pixels(m),n=a.width*a.height,L=new Float32Array(n),noise=new Float32Array(n);
  let seed=7;for(let i=0;i<n;i++){L[i]=(src[i*4]*.299+src[i*4+1]*.587+src[i*4+2]*.114)/255;seed=seed*16807%2147483647;noise[i]=seed/2147483647}
  const img=ctx.createImageData(a.width,a.height),out=img.data,act=[];
  for(let i=0;i<n;i++){const p=i*4;if(!src[p+3])continue;out[p]=src[p];out[p+1]=src[p+1];out[p+2]=src[p+2];out[p+3]=src[p+3];if(map[p]>0||map[p+2]>0)act.push(i)}
  D={w:a.width,h:a.height,src,map,L,noise,img,out,act:Int32Array.from(act)};
  cv.classList.add("ready");draw();
}).catch(fallback);

const render=()=>{
  const f=films.find(x=>x[0]===st.f),t=tints[st.t],cov=st.cov,full=cov.has("full");
  document.querySelectorAll("#sw button").forEach(b=>b.setAttribute("aria-pressed",+b.dataset.i===st.c));
  document.querySelectorAll("#fin button").forEach(b=>b.setAttribute("aria-pressed",b.dataset.f===st.f));
  document.querySelectorAll("#cov button").forEach(b=>b.setAttribute("aria-pressed",cov.has(b.dataset.c)));
  $("picked").textContent=f[0]==="carbon"?"Carbon fibre":`${colours[st.c][0]}, ${f[1].toLowerCase()}`;
  $("finHint").textContent=f[6];
  $("vltT").textContent=t[0]==="None"?"No tint":t[0]+" VLT";
  $("vltN").textContent=t[1];
  $("vlt").setAttribute("aria-valuetext",t[0]==="None"?"No tint":`${t[0]} VLT, ${t[1].toLowerCase()}`);
  const lines=[];let sum=0;
  for(const x of covers)if(cov.has(x[0])){const p=x[0]==="delete"?x[2]:Math.round(x[2]*f[5]/10)*10;sum+=p;lines.push(`${x[0]==="delete"?"Chrome delete":f[1]+" "+x[1].toLowerCase()} ${money(p)}`)}
  if(t[0]!=="None"){const tp=full?149:299;sum+=tp;lines.push(`Ceramic tint ${money(tp)}`)}
  if(!sum){sum=249;lines.push("Full detail $249")}
  $("total").textContent=money(sum);
  $("lines").innerHTML="";$("lines").append(lines.join(" + "));
  if(full&&t[0]!=="None"){const b=document.createElement("span");b.className="save";b.textContent="Bundle saves $150";$("lines").append(document.createElement("br"),b)}
  queue();
};
$("sw").addEventListener("click",e=>{const b=e.target.closest("button");if(b){st.c=+b.dataset.i;if(st.f==="carbon")st.f="gloss";render()}});
$("fin").addEventListener("click",e=>{const b=e.target.closest("button");if(b){st.f=b.dataset.f;render()}});
$("cov").addEventListener("click",e=>{const b=e.target.closest("button");if(!b)return;const k=b.dataset.c,s=st.cov;
  if(s.has(k))s.delete(k);else{s.add(k);if(k==="full")["roof","hood","stripes","mirrors"].forEach(x=>s.delete(x));else if(k!=="delete")s.delete("full")}
  render()});
$("base").addEventListener("change",e=>{st.b=+e.target.value;render()});
$("vlt").addEventListener("input",e=>{st.t=+e.target.value;render()});

/* ---- phone menu ---- */
const nav=document.querySelector("nav"),menu=nav.querySelector(".menu");
const setMenu=open=>{nav.classList.toggle("open",open);menu.setAttribute("aria-expanded",open);menu.textContent=open?"Close":"Menu"};
menu.addEventListener("click",()=>setMenu(!nav.classList.contains("open")));
$("links").addEventListener("click",e=>{if(e.target.closest("a"))setMenu(false)});
document.addEventListener("keydown",e=>{if(e.key==="Escape"&&nav.classList.contains("open")){setMenu(false);menu.focus()}});

/* ---- services and offers (markup is in index.html) ---- */
$("svc").addEventListener("click",e=>{const a=e.target.closest("[data-pre]");if(a){const m={det:"f-det",wrap:"f-wrap",tint:"f-tint"};$(m[a.dataset.pre]).checked=true;smsHref()}});
$("offerList").addEventListener("click",e=>{const a=e.target.closest("[data-code]");if(a){$("f-code").value=a.dataset.code;smsHref()}});

/* ---- "Our work" gallery ---- */
const esc=s=>String(s).replace(/[&<>"']/g,ch=>({"&":"&amp;","<":"&lt;",">":"&gt;",'"':"&quot;","'":"&#39;"})[ch]);
if(WORK.length){
  const g=$("gallery");
  g.innerHTML=WORK.map((w,i)=>`<figure><div class="ba"><img src="${esc(w.after)}" alt="${esc(w.alt||w.title)}, after" loading="lazy" decoding="async"><img class="before" src="${esc(w.before)}" alt="${esc(w.alt||w.title)}, before" loading="lazy" decoding="async"><span class="bar"></span><span class="tag b">Before</span><span class="tag a">After</span><input type="range" min="0" max="100" value="50" aria-label="Before and after: ${esc(w.title)}" aria-valuetext="50% before"></div><figcaption>${esc(w.title)}</figcaption></figure>`).join("");
  g.addEventListener("input",e=>{const r=e.target;if(r.type==="range"){r.parentNode.style.setProperty("--x",r.value+"%");r.setAttribute("aria-valuetext",r.value+"% before")}});
  g.hidden=false;$("workIntro").hidden=false;$("workEmpty").hidden=true;
}else if(INSTAGRAM_URL){
  const a=document.createElement("a");a.href=INSTAGRAM_URL;a.rel="me noopener";a.textContent=INSTAGRAM_HANDLE||"Instagram";
  $("workMsg").textContent="Photos of our first jobs are coming soon. Follow along on Instagram: ";$("workMsg").append(a,".");
}

/* ---- quote form ---- */
const form=$("q"),ok=$("ok"),btn=form.querySelector("button[type=submit]");
if(FORM_ENDPOINT)form.action=FORM_ENDPOINT;
const fields=()=>({n:$("f-name").value.trim(),p:$("f-phone").value.trim(),e:$("f-email").value.trim(),car:$("f-car").value.trim(),
  svc:[...form.querySelectorAll("input[name=svc]:checked")].map(x=>x.parentNode.textContent.trim()),code:$("f-code").value.trim(),msg:$("f-msg").value.trim()});
/* "Text us instead": prefill the text message with whatever is filled in */
const smsHref=()=>{
  const v=fields(),parts=["Hi Apex Detailing, I'd like a quote."];
  if(v.n)parts.push(`Name: ${v.n}.`);
  if(v.car)parts.push(`Vehicle: ${v.car}.`);
  if(v.svc.length)parts.push(`Interested in: ${v.svc.join(", ")}.`);
  if(v.code)parts.push(`Promo code: ${v.code}.`);
  if(v.msg)parts.push(v.msg);
  $("smsLink").href=`sms:${SMS}?&body=${encodeURIComponent(parts.join(" "))}`;
};
form.addEventListener("input",smsHref);form.addEventListener("change",smsHref);smsHref();
const say=(text,bad)=>{ok.style.display="block";ok.classList.toggle("bad",!!bad);ok.textContent=text};
form.addEventListener("submit",async e=>{
  e.preventDefault();
  const v=fields();
  if(!v.n||!v.p){say("Please add your name and phone number so we can reach you.",true);(v.n?$("f-phone"):$("f-name")).focus();return}
  if(!FORM_ENDPOINT){say(`Thanks, ${v.n}. This form isn't connected to an inbox yet, so nothing was sent. Please call or text ${PHONE} and we'll get you booked.`);return}
  btn.disabled=true;const label=btn.textContent;btn.textContent="Sending...";
  try{
    const res=await fetch(FORM_ENDPOINT,{method:"POST",headers:{"Accept":"application/json","Content-Type":"application/x-www-form-urlencoded"},body:new URLSearchParams(new FormData(form)).toString()});
    if(!res.ok)throw new Error(res.status);
    form.reset();smsHref();
    say(`Thanks, ${v.n}. Your request was sent. We'll reply the same day with a price and a time.`);
  }catch(err){
    say(`Sorry, ${v.n}, your request didn't go through. Please try again, or call or text ${PHONE}.`,true);
  }finally{btn.disabled=false;btn.textContent=label}
});

render();
}
