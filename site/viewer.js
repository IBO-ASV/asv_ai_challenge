const {track, scores} = window.asvDemo;
const row = document.querySelector("#scores").insertRow();
for (const value of ["IBO-reference", ...scores, scores.reduce((a,b)=>a+b,0)/scores.length]) {
  row.insertCell().textContent = typeof value === "number" ? value.toFixed(3) : value;
}
const canvas = document.querySelector("#plot"), ctx = canvas.getContext("2d");
const slider = document.querySelector("#position"), button = document.querySelector("#play");
slider.max = track.length-1;
slider.value = slider.max;
let timer;
const xs = track.map(p=>p[1]), ys = track.map(p=>p[2]);
const radius = Math.ceil(Math.max(1,...xs.map(Math.abs),...ys.map(Math.abs)));
const scale = 162/radius;
const xy = ([t,x,y]) => [360+x*scale,205-y*scale];
function draw(){
  const n=Number(slider.value);
  ctx.fillStyle="#183f40";ctx.fillRect(0,0,720,410);
  ctx.strokeStyle="#355e59";ctx.lineWidth=1;
  for(let i=-radius;i<=radius;i++){
    const x=360+i*scale,y=205-i*scale;ctx.beginPath();ctx.moveTo(x,22);ctx.lineTo(x,388);
    ctx.moveTo(24,y);ctx.lineTo(696,y);ctx.stroke();
  }
  ctx.strokeStyle="#c9ddca";ctx.beginPath();ctx.moveTo(350,205);ctx.lineTo(370,205);
  ctx.moveTo(360,195);ctx.lineTo(360,215);ctx.stroke();
  ctx.strokeStyle="#92d2ac";ctx.lineWidth=3;ctx.beginPath();
  for(let i=0;i<=n;i++)ctx.lineTo(...xy(track[i]));ctx.stroke();
  const [x,y]=xy(track[n]);ctx.beginPath();ctx.arc(x,y,7,0,Math.PI*2);
  ctx.fillStyle="#f4a868";ctx.fill();
  ctx.fillStyle="#dce9df";ctx.font="16px monospace";ctx.fillText("N ↑",22,27);
  ctx.fillText("1 grid = 1 m",22,395);
  document.querySelector("#time").textContent=track[n][0].toFixed(0)+" s";
}
function stop(){clearInterval(timer);timer=null;button.textContent="再生";}
button.onclick=()=>{if(timer){stop();return}if(+slider.value===+slider.max)slider.value=0;
  button.textContent="一時停止";timer=setInterval(()=>{slider.value=+slider.value+1;draw();
  if(+slider.value===+slider.max)stop()},55);draw()};
slider.oninput=()=>{stop();draw()};draw();
